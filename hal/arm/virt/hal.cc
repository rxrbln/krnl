// ARMv7-A QEMU virt HAL (GICv2, PL011 UART, ARMv7 Generic Timer, PL031 RTC)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "abi/ring.h"
#include "hal/hal.h"
#include "hal/fdt.h"
#include "../common/arm_hal.h"
#include "../../common/arm_gic.h"
#include "../../common/boot_mods.h"
#include "../../common/fdt_platform.h"
#include "../../common/pl011.h"
#include "../../common/virtio_mmio.h"

extern "C" {
extern char _kernel_end[];
void hal_trap_handler(hal::arm::TrapFrame32* frame) { hal::arm::trap_dispatch(frame); }
}

namespace {

constexpr uint32_t kRamPhysBase   = 0x40000000u;
constexpr uint32_t kRamPhysEnd    = 0xFFC00000u; // start.S maps the RAM up to here
constexpr uintptr_t kVirtioVirt    = 0xFFC00000u; // of the slots
constexpr hal::VirtioSlots kVirtio{.first = 0x0A000000u, .count = 32, .stride = 0x200, .irq = 48};
constexpr uint32_t kGicdBase      = 0xFFD00000u; // PA 0x08000000
constexpr uint32_t kGiccBase      = 0xFFD10000u; // PA 0x08010000
constexpr uint32_t kUartBase      = 0xFFE00000u; // PA 0x09000000 (PL011)
constexpr uint32_t kRtcBase       = 0xFFE10000u; // PA 0x09010000 (PL031)
constexpr uint32_t kUartPhys      = 0x09000000u;
constexpr uint32_t kTimerIrq      = 30u; // Non-secure EL1 physical timer PPI
constexpr uint32_t kUartIrq       = 33u; // PL011 SPI 1 (32 + 1)

inline uint32_t mmio_r32(uintptr_t addr) {
    return *reinterpret_cast<const volatile uint32_t*>(addr);
}

void console_putc(char c) { hal::pl011::putc_raw(kUartBase, c); }
void console_write(const char* s, size_t n) { hal::pl011::write(kUartBase, s, n); }

uint64_t g_timer_freq = 62'500'000ULL;

uint64_t timer_now() {
    uint32_t lo = 0, hi = 0;
    asm volatile("mrrc p15, 0, %0, %1, c14" : "=r"(lo), "=r"(hi)); // CNTPCT
    return (static_cast<uint64_t>(hi) << 32) | lo;
}

void timer_set_next(uint64_t deadline_ticks) {
    const uint32_t lo = static_cast<uint32_t>(deadline_ticks);
    const uint32_t hi = static_cast<uint32_t>(deadline_ticks >> 32);
    asm volatile("mcrr p15, 2, %0, %1, c14" : : "r"(lo), "r"(hi)); // CNTP_CVAL
    const uint32_t ctl = 1u; // ENABLE=1, IMASK=0
    asm volatile("mcr p15, 0, %0, c14, c2, 1" : : "r"(ctl)); // CNTP_CTL
    hal::arm::isb();
}

void timer_mask() {
    const uint32_t ctl = 2u; // ENABLE=0, IMASK=1
    asm volatile("mcr p15, 0, %0, c14, c2, 1" : : "r"(ctl));
    hal::arm::isb();
}

uint64_t rtc_read_epoch() {
    return mmio_r32(kRtcBase + 0x00u);
}

void rtc_set_unix_secs(uint64_t secs) {
    if (secs > 0xFFFFFFFFULL) return;
    *reinterpret_cast<volatile uint32_t*>(kRtcBase + 0x08u) = static_cast<uint32_t>(secs); // RTCLR
}

hal::arm::Gic g_gic;
hal::arm::GicCpu g_gic_cpu{};

void gic_init() {
    g_gic.set_v2(kGicdBase, kGiccBase);
    (void)g_gic.init_cpu(g_gic_cpu, 1u << kTimerIrq);
    g_gic.init_distributor(g_gic_cpu);
    hal::arm::dsb();
}

bool irq_enable(hal::IrqId irq) {
    if (irq >= g_gic.lines()) return false;
    g_gic.enable(irq, g_gic_cpu);
    return true;
}

void on_irq() {
    const uint32_t iar = g_gic.ack();
    const uint32_t irq = g_gic.irq_id(iar);
    if (irq >= hal::arm::Gic::kSpurious) return;
    if (irq == kTimerIrq) {
        timer_mask();
    } else if (irq >= 32u) {
        // Mask level-triggered SPI in GICD until user driver clears device & calls kIrqWait.
        g_gic.mask(irq, g_gic_cpu);
    }
    g_gic.eoi(iar);
    if (irq == kTimerIrq) {
        if (hal::arm::g_state.callbacks && hal::arm::g_state.callbacks->on_timer_tick) {
            hal::arm::g_state.callbacks->on_timer_tick();
        }
    } else if (hal::arm::g_state.callbacks && hal::arm::g_state.callbacks->on_irq) {
        hal::arm::g_state.callbacks->on_irq(irq);
    }
}

hal::MemRegion  g_mem_regions[1];
hal::BootModule g_boot_modules[hal::kMaxBootModules];
hal::PlatformDevice g_fdt_devs[16]{};
size_t          g_fdt_dev_count = 0;
hal::fdt::DiscoveredSimpleFb g_fdt_fb{};
char            g_cmdline[256]{};

void reboot() { hal::arm::halt(); }

} // namespace

extern "C" [[noreturn]] void hal_main(uintptr_t dtb_pa) {
    hal::arm::g_state.hooks = {kRamPhysBase, on_irq};
    hal::arm::init_cpu(0);
    gic_init();

    uint32_t cntfrq = 0;
    asm volatile("mrc p15, 0, %0, c14, c0, 0" : "=r"(cntfrq));
    if (cntfrq != 0) g_timer_freq = cntfrq;

    if (!dtb_pa) dtb_pa = kRamPhysBase; // where QEMU leaves it for a kernel that is an ELF file
    uint32_t ram_size = 256u << 20;
    if (dtb_pa >= kRamPhysBase && dtb_pa < kRamPhysEnd) {
        hal::fdt::FdtView fdt;
        if (hal::fdt::FdtView::parse(hal::arm::phys_to_virt(dtb_pa), fdt)) {
            hal::fdt::copy_bootargs(fdt, g_cmdline, sizeof(g_cmdline));
            uint64_t sz = 0;
            if (hal::fdt::find_memory(fdt, kRamPhysBase, 64ULL << 20, sz)) {
                ram_size = sz > kRamPhysEnd - kRamPhysBase ? kRamPhysEnd - kRamPhysBase : static_cast<uint32_t>(sz);
            }
            (void)hal::fdt::discover_simple_fb(fdt, g_fdt_fb);
            (void)hal::fdt::discover_platform_devices(fdt, g_fdt_devs, 16u, g_fdt_dev_count);
        }
    }

    const uint32_t kern_end_pa = (hal::arm::virt_to_phys(reinterpret_cast<uintptr_t>(_kernel_end)) + 0xFFFFFu) & ~0xFFFFFu;
    const uint32_t usable_base = (kern_end_pa > kRamPhysBase + (2u << 20)) ? kern_end_pa : (kRamPhysBase + (2u << 20));
    const uint32_t usable_end = kRamPhysBase + ram_size;
    g_mem_regions[0] = hal::MemRegion{
        .base = usable_base,
        .size = usable_end - usable_base,
        .kind = hal::kMemUsable,
        .reserved = 0,
    };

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
        .shutdown = hal::arm::shutdown,
        .reboot = reboot,
        .aspace_query_page = hal::arm::aspace_query_page,
        .rtc_unix_secs = rtc_read_epoch,
        .rtc_set_unix_secs = rtc_set_unix_secs,
        .wait_for_interrupt = hal::arm::wait_for_interrupt,
    };

    const auto virtio_read = [](hal::PhysAddr pa) { return *reinterpret_cast<const volatile uint32_t*>(kVirtioVirt + static_cast<uintptr_t>(pa - kVirtio.first)); };
    const hal::PhysAddr blk_phys = kVirtio.find(kVirtio.kBlk, virtio_read), net_phys = kVirtio.find(kVirtio.kNet, virtio_read);
    const hal::BootInfo boot{
        .abi_version = hal::kAbiVersion,
        .word_bits = 32,
        .boot_cpu_id = 0,
        .page_size = 4096,
        .platform_blob = dtb_pa,
        .timer_freq_hz = g_timer_freq,
        .user_vbase = hal::arm::kUserVirtBase,
        .user_vsize = hal::arm::kUserVirtSize,
        .mem_regions = g_mem_regions,
        .mem_region_count = 1,
        .modules = g_boot_modules,
        .module_count = mod_count,
        .cpu_count = 1,
        .idle_ticks = true,
        .console_kind = abi::kConsolePl011Mmio,
        .console_io_port = 0,
        .console_irq = kUartIrq,
        .reserved_pad = 0,
        .console_phys = kUartPhys,
        .blk_mmio_phys = blk_phys,
        .net_mmio_phys = net_phys,
        .blk_io_port = 0,
        .net_io_port = 0,
        .blk_irq = kVirtio.irq_of(blk_phys),
        .net_irq = kVirtio.irq_of(net_phys),
        .arch_name = "arm",
        .platform_name = "virt",
        .fb_phys = g_fdt_fb.found ? static_cast<hal::PhysAddr>(g_fdt_fb.base) : 0,
        .fb_width = g_fdt_fb.width,
        .fb_height = g_fdt_fb.height,
        .fb_pitch = g_fdt_fb.stride,
        .fb_bpp = g_fdt_fb.bpp,
        .pci_io_phys = 0,
        .call_frame = 0,
        .phys_map_base = hal::arm::kKernVirtBase - kRamPhysBase,
        .cmdline = g_cmdline,
        .platform_devices = g_fdt_dev_count ? g_fdt_devs : nullptr,
        .platform_device_count = static_cast<uint32_t>(g_fdt_dev_count),
    };

    kern_main(ops, boot);
}
