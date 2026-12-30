// NVIDIA Tegra 2/3 HAL (Cortex-A9 MPCore uniprocessor, GIC + legacy ictlr, TIMERUS/TMR1, 8250 UART, PMC)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "abi/endian.h"
#include "abi/ring.h"
#include "hal/hal.h"
#include "hal/fdt.h"
#include "platform.h"
#include "../common/arm_hal.h"
#include "../../common/arm_gic.h"
#include "../../common/boot_mods.h"

extern "C" {
extern char _kernel_end[];
extern uint32_t _boot_l1[];
void hal_trap_handler(hal::arm::TrapFrame32* frame) { hal::arm::trap_dispatch(frame); }
}

namespace {

using namespace hal::tegra;

struct Mmio {
    uint32_t r32(uintptr_t a) const { return *reinterpret_cast<const volatile uint32_t*>(a); }
    void w32(uintptr_t a, uint32_t v) const { *reinterpret_cast<volatile uint32_t*>(a) = v; }
};

constexpr uint32_t kBlobFdt = 1, kBlobAtags = 2;
constexpr uint32_t kDirectMapMax = kHostVirt - hal::arm::kKernVirtBase, kDirectMapBoot = 768u << 20;

Config g_cfg{};
Chip g_chip = Chip::kUnknown;
Timer<Mmio> g_timer{};
Ictlr<Mmio> g_ictlr{};
Uart<Mmio> g_uart{};
hal::arm::Gic g_gic;
hal::arm::GicCpu g_gic_cpu{};
uint32_t g_timer_gic = 0;

hal::MemRegion g_mem_regions[1];
hal::BootModule g_boot_modules[hal::kMaxBootModules];
hal::PlatformDevice g_devs[24]{};
size_t g_dev_count = 0;
char g_cmdline[512]{};

void console_putc(char c) {
    if (c == '\n') g_uart.putc('\r');
    g_uart.putc(c);
}
void console_write(const char* s, size_t n) {
    for (size_t i = 0; i < n; ++i) console_putc(s[i]);
}
void puts(const char* s) {
    while (*s) console_putc(*s++);
}
void puthex(uint32_t v) {
    char b[11] = {'0', 'x'};
    for (int i = 0; i < 8; ++i) b[2 + i] = "0123456789abcdef"[(v >> (28 - 4 * i)) & 0xFu];
    b[10] = 0;
    puts(b);
}

uint64_t timer_now() { return g_timer.now(); }
void timer_set_next(uint64_t deadline) { g_timer.set_next(deadline); }

bool irq_enable(hal::IrqId irq) {
    if (irq < 32u || irq >= g_gic.lines()) return false;
    (void)g_ictlr.enable(irq - 32u);
    g_gic.enable(irq, g_gic_cpu);
    return true;
}

void on_irq() {
    const uint32_t iar = g_gic.ack();
    const uint32_t irq = g_gic.irq_id(iar);
    if (irq >= hal::arm::Gic::kSpurious) return;
    if (irq == g_timer_gic) g_timer.ack();
    else if (irq >= 32u) g_gic.mask(irq, g_gic_cpu); // level SPI stays masked until the driver's kIrqWait
    g_gic.eoi(iar);
    const hal::KernelCallbacks* cb = hal::arm::g_state.callbacks;
    if (!cb) return;
    if (irq == g_timer_gic) {
        if (cb->on_timer_tick) cb->on_timer_tick();
    } else if (cb->on_irq) {
        cb->on_irq(irq);
    }
}

void reboot() {
    hal::tegra::reboot(Mmio{}, dev_va(kPmcPhys));
    hal::arm::halt();
}

// Clean and invalidate the L1 data cache by set/way (CLIDR/CCSIDR walk of level 1)
void l1_clean_inv_all() {
    uint32_t ccsidr = 0;
    asm volatile("mcr p15, 2, %0, c0, c0, 0" : : "r"(0u) : "memory"); // CSSELR: level 1 data
    hal::arm::isb();
    asm volatile("mrc p15, 1, %0, c0, c0, 0" : "=r"(ccsidr));
    const uint32_t line_shift = (ccsidr & 7u) + 4u;
    const uint32_t ways = ((ccsidr >> 3) & 0x3FFu) + 1u;
    const uint32_t sets = ((ccsidr >> 13) & 0x7FFFu) + 1u;
    const uint32_t way_shift = static_cast<uint32_t>(__builtin_clz(ways - 1u | 1u)) & 31u;
    for (uint32_t w = 0; w < ways; ++w)
        for (uint32_t s = 0; s < sets; ++s)
            asm volatile("mcr p15, 0, %0, c7, c14, 2" : : "r"((ways > 1 ? w << way_shift : 0) | (s << line_shift)) : "memory");
    hal::arm::dsb();
}

void smc(uint32_t type, uint32_t a1, uint32_t a2) {
    register uint32_t r0 asm("r0") = type;
    register uint32_t r1 asm("r1") = a1;
    register uint32_t r2 asm("r2") = a2;
    asm volatile(".arch_extension sec\n"
                 "push {r4-r11}\n"
                 "mov r3, #0\n"
                 "mov r4, #0\n"
                 "smc #0\n"
                 "pop {r4-r11}\n"
                 : "+r"(r0), "+r"(r1), "+r"(r2) : : "r3", "r12", "lr", "memory");
}

// The user drivers clean to DRAM with CP15 operations only, so the outer cache must stay off
void l2_off() {
    const uintptr_t pl310 = dev_va(kPl310Phys);
    if (!l2::enabled(Mmio{}, pl310)) return;
    l1_clean_inv_all();
    l2::disable(Mmio{}, pl310, g_cfg.trusted_foundations, smc);
    l1_clean_inv_all();
    puts(l2::enabled(Mmio{}, pl310) ? "tegra: PL310 still enabled\n" : "tegra: PL310 was enabled, switched off\n");
}

// ATAG_MEM and ATAG_CMDLINE of a bootloader without device tree
void parse_atags(uintptr_t va) {
    for (uint32_t guard = 0; guard < 1024; ++guard) {
        const auto* t = reinterpret_cast<const uint32_t*>(va);
        if (t[0] == 0) break;
        if (t[1] == 0x54410002u && !g_cfg.ram_size) g_cfg.ram_size = t[2], g_cfg.ram_base = t[3];
        if (t[1] == 0x54410009u) {
            const char* s = reinterpret_cast<const char*>(&t[2]);
            size_t i = 0;
            for (; i + 1 < sizeof(g_cmdline) && i < (t[0] - 2u) * 4u && s[i]; ++i) g_cmdline[i] = s[i];
            g_cmdline[i] = 0;
        }
        va += t[0] * 4u;
    }
}

// console=ttyS<n> names UART A..E (Linux tegra20/30 dtsi serial@70006000, 6040, 6200, 6300, 6400)
uint64_t uart_of_cmdline() {
    constexpr uint32_t kUarts[5] = {0x70006000u, 0x70006040u, 0x70006200u, 0x70006300u, 0x70006400u};
    for (const char* p = g_cmdline; *p; ++p) {
        const char* k = "console=ttyS";
        size_t i = 0;
        while (k[i] && p[i] == k[i]) ++i;
        if (!k[i] && p[i] >= '0' && p[i] <= '4') return kUarts[p[i] - '0'];
    }
    return 0;
}

// The RAM beyond the direct map of start.S
void extend_direct_map(uint32_t ram_base, uint64_t bytes) {
    for (uint32_t off = kDirectMapBoot; off < bytes; off += kSection) {
        uint32_t* entry = &_boot_l1[(hal::arm::kKernVirtBase + off) >> 20];
        *entry = (ram_base + off) | 0x40Eu; // as in start.S
        hal::arm::dccmvac(reinterpret_cast<uintptr_t>(entry));
    }
    hal::arm::dsb();
    hal::arm::isb();
}

} // namespace

extern "C" [[noreturn]] void hal_main(uintptr_t blob_pa, uint32_t ram_base, uint32_t blob_kind, uint32_t machine) {
    hal::arm::g_state.hooks = {ram_base, on_irq};
    hal::arm::init_cpu(0);

    uint32_t blob_bytes = 0;
    bool have_fdt = false;
    if (blob_kind == kBlobFdt) {
        hal::fdt::FdtView fdt;
        if (hal::fdt::FdtView::parse(hal::arm::phys_to_virt(blob_pa), fdt)) {
            blob_bytes = abi::rd_be32(reinterpret_cast<const uint8_t*>(hal::arm::phys_to_virt(blob_pa)) + 4);
            hal::fdt::copy_bootargs(fdt, g_cmdline, sizeof(g_cmdline));
            have_fdt = parse_fdt(fdt, g_cfg, g_devs, sizeof(g_devs) / sizeof(g_devs[0]), g_dev_count);
        }
    } else if (blob_kind == kBlobAtags) {
        parse_atags(hal::arm::phys_to_virt(blob_pa));
        for (uintptr_t va = hal::arm::phys_to_virt(blob_pa);; va += *reinterpret_cast<const uint32_t*>(va) * 4u) {
            if (*reinterpret_cast<const uint32_t*>(va) == 0) {
                blob_bytes = static_cast<uint32_t>(va + 8u - hal::arm::phys_to_virt(blob_pa));
                break;
            }
        }
    }
    if (!have_fdt) {
        // Without a device tree: the fixed blocks of the chip (TRM), console only from the command line
        g_cfg.gicd = kA9Phys + 0x1000u, g_cfg.gicc = kA9Phys + 0x100u;
        g_cfg.timer_irq = 32u;
        g_cfg.uart = uart_of_cmdline();
        g_cfg.uart_irq = 0;
    }
    g_uart.base = dev_va(g_cfg.uart);

    g_chip = chip_of_hidrev(Mmio{}.r32(dev_va(kApbMiscPhys + 4u)));
    if (!have_fdt) g_cfg.ictlr_banks = g_chip == Chip::kTegra30 ? 5u : 4u;
    puts("\nkrnl tegra: chip ");
    puthex(static_cast<uint32_t>(g_chip));
    puts(have_fdt ? " fdt " : blob_kind == kBlobAtags ? " atags " : " no boot data ");
    puthex(static_cast<uint32_t>(blob_pa));
    puts(" machine ");
    puthex(machine);
    puts(g_cfg.trusted_foundations ? " non-secure\n" : "\n");

    l2_off();

    g_ictlr.base = dev_va(kIctlrPhys), g_ictlr.banks = g_cfg.ictlr_banks;
    g_ictlr.init();
    g_gic.set_v2(dev_va(g_cfg.gicd), dev_va(g_cfg.gicc));
    (void)g_gic.init_cpu(g_gic_cpu, 0);
    g_gic.init_distributor(g_gic_cpu);
    hal::arm::dsb();

    const uint32_t osc_ctrl = Mmio{}.r32(dev_va(kCarPhys + 0x50u));
    const uint32_t osc = osc_hz(g_chip, osc_ctrl);
    g_timer.base = dev_va(kTimerPhys);
    const uint32_t old_cfg = Mmio{}.r32(g_timer.base + 0x14u);
    g_timer.init(usec_cfg(osc));
    puts("tegra: osc ");
    puthex(osc);
    puts(" usec_cfg ");
    puthex(old_cfg);
    puts(" -> ");
    puthex(usec_cfg(osc) ? usec_cfg(osc) : old_cfg);
    puts("\n");
    g_timer_gic = g_cfg.timer_irq;
    if (g_timer_gic >= 32u) (void)irq_enable(g_timer_gic);

    // RAM from the device tree or ATAG_MEM, all but 4 MiB of the 2 GiB a Tegra 3 can have
    uint64_t ram_end = g_cfg.ram_size ? g_cfg.ram_base + g_cfg.ram_size : ram_base + (256u << 20);
    if (ram_end > uint64_t{ram_base} + kDirectMapMax) ram_end = uint64_t{ram_base} + kDirectMapMax;
    uint64_t used_end = hal::arm::virt_to_phys(reinterpret_cast<uintptr_t>(_kernel_end));
    if (blob_pa && blob_pa + blob_bytes > used_end) used_end = blob_pa + blob_bytes;
    used_end = (used_end + 0xFFFFFu) & ~uint64_t{0xFFFFF};
    uint64_t usable = used_end > ram_base + (2u << 20) ? used_end : ram_base + (2u << 20);
    if (have_fdt) {
        hal::fdt::FdtView fdt;
        if (hal::fdt::FdtView::parse(hal::arm::phys_to_virt(blob_pa), fdt)) clip_reserved(fdt, usable, ram_end);
    }
    ram_end &= ~uint64_t{kSection - 1u};
    if (ram_end > ram_base) extend_direct_map(ram_base, ram_end - ram_base); // not what is reserved at the end, as for the secure world
    g_mem_regions[0] = hal::MemRegion{
        .base = static_cast<hal::PhysAddr>(usable),
        .size = ram_end > usable ? (ram_end - usable) : 0u,
        .kind = hal::kMemUsable,
        .reserved = 0,
    };
    if (hal::fdt::g_platform_dropped) puts("tegra: platform device table full\n");

    const uint32_t mod_count = hal::fill_boot_modules(g_boot_modules);

    const hal::HalOps ops{
        .console_putc = console_putc,
        .console_write = console_write,
        .console_write_screen = nullptr,
        .timer_now = timer_now,
        .timer_set_next = timer_set_next,
        .register_callbacks = hal::arm::register_callbacks,
        .irq_enable = irq_enable,
        .aspace_create = hal::arm::aspace_create,
        .aspace_destroy = hal::arm::aspace_destroy,
        .aspace_map_page = hal::arm::aspace_map_page,
        .aspace_switch = hal::arm::aspace_switch,
        .phys_write = hal::arm::phys_write,
        .phys_zero = hal::arm::phys_zero,
        .icache_sync = hal::arm::icache_sync,
        .cache_clean = hal::arm::cache_clean,
        .copy_from_user = hal::arm::copy_from_user,
        .copy_to_user = hal::arm::copy_to_user,
        .task_init_context = hal::arm::task_init_context,
        .ctx_get_retval = hal::arm::ctx_get_retval,
        .ctx_set_retval = hal::arm::ctx_set_retval,
        .ctx_set_tls = hal::arm::ctx_set_tls,
        .ctx_get_tls = hal::arm::ctx_get_tls,
        .ctx_store = hal::arm::ctx_store,
        .ctx_load = hal::arm::ctx_load,
        .ctx_reg = hal::arm::ctx_reg,
        .ctx_set_reg = hal::arm::ctx_set_reg,
        .ctx_set_step = hal::arm::ctx_set_step,
        .task_grant_io = hal::arm::task_grant_io,
        .task_set_current = hal::arm::task_set_current,
        .task_run_current = hal::arm::task_run_current,
        .pci_read32 = hal::arm::pci_read32,
        .pci_write32 = hal::arm::pci_write32,
        .cpu_id = hal::arm::current_cpu_id,
        .cpu_start = hal::arm::cpu_start,
        .ipi_send = hal::arm::ipi_send,
        .cpu_idle = hal::arm::cpu_idle,
        .halt = hal::arm::halt,
        .shutdown = hal::arm::halt, // power off needs the PMIC on I2C
        .reboot = reboot,
        .aspace_query_page = hal::arm::aspace_query_page,
        // no rtc_unix_secs: the Tegra RTC counts from power on, the PMIC RTC needs I2C
        .wait_for_interrupt = hal::arm::wait_for_interrupt,
    };

    const hal::BootInfo boot{
        .abi_version = hal::kAbiVersion,
        .word_bits = 32,
        .boot_cpu_id = 0,
        .page_size = 4096,
        .platform_blob = have_fdt ? blob_pa : 0,
        .timer_freq_hz = 1'000'000ULL,
        .user_vbase = hal::arm::kUserVirtBase,
        .user_vsize = hal::arm::kUserVirtSize,
        .mem_regions = g_mem_regions,
        .mem_region_count = 1,
        .modules = g_boot_modules,
        .module_count = mod_count,
        .cpu_count = 1,
        .idle_ticks = true,
        .console_kind = g_cfg.uart ? abi::kConsoleDwApbMmio : 0u,
        .console_io_port = 0,
        .console_irq = g_cfg.uart_irq,
        .reserved_pad = 0,
        .console_phys = g_cfg.uart,
        .blk_mmio_phys = 0,
        .net_mmio_phys = 0,
        .blk_io_port = 0,
        .net_io_port = 0,
        .blk_irq = 0,
        .net_irq = 0,
        .arch_name = "arm",
        .platform_name = g_chip == Chip::kTegra30 ? "tegra30" : g_chip == Chip::kTegra20 ? "tegra20" : "tegra",
        .pci_io_phys = 0,
        .call_frame = 0,
        .phys_map_base = hal::arm::kKernVirtBase - ram_base,
        .cmdline = g_cmdline,
        .platform_devices = g_dev_count ? g_devs : nullptr,
        .platform_device_count = static_cast<uint32_t>(g_dev_count),
    };

    kern_main(ops, boot);
}
