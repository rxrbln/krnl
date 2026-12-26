// Raspberry Pi 0 to 3 in 32-bit mode: one image for BCM2835 (ARM1176), BCM2836 (Cortex-A7) and BCM2837 (Cortex-A53)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "abi/platform.h"
#include "abi/ring.h"
#include "hal/bcm_aux_uart.h"
#include "hal/bcm_mbox.h"
#include "hal/hal.h"
#include "hal/fdt.h"
#include "../common/arm_hal.h"
#include "../../common/bcm2835_audio.h"
#include "../../common/bcm2835_intc.h"
#include "../../common/bcm2835_rng.h"
#include "../../common/bcm_pm.h"
#include "../../common/boot_mods.h"
#include "../../common/fdt_platform.h"
#include "../../common/pl011.h"

extern "C" {
extern char _kernel_end[];
extern uint32_t _boot_l1[];
void hal_secondary_start();
struct SecondaryBoot { uint32_t stack, scratch; };
SecondaryBoot* hal_secondary_boot = nullptr; // of each core, for start.S
void hal_trap_handler(hal::arm::TrapFrame32* frame) { hal::arm::trap_dispatch(frame); }
}

namespace {

constexpr uint32_t kRamPhysBase   = 0x00000000u;
constexpr uint32_t kPeriVirtBase  = 0xF0000000u; // PA 0x20000000 or 0x3F000000
constexpr uint32_t kSysTimerBase  = kPeriVirtBase + 0x00003000u; // BCM2835 System Timer (1 MHz)
constexpr uint32_t kIntcBase      = kPeriVirtBase + 0x0000B200u;
constexpr uint32_t kLocalBase     = 0xF1000000u; // PA 0x40000000, BCM2836 and BCM2837
constexpr uint32_t kMboxBase      = kPeriVirtBase + 0x0000B880u; // VideoCore Property Mailbox
constexpr uint32_t kPmBase        = kPeriVirtBase + 0x00100000u; // BCM2835 Power Manager / Watchdog
constexpr uint32_t kUartBase      = kPeriVirtBase + 0x00201000u; // PL011 UART0
constexpr uint32_t kUartOffset    = 0x00201000u; // in the peripherals
constexpr uint32_t kMboxOffset    = 0x0000B880u;
constexpr uint32_t kSdhciOffset   = 0x00300000u;
constexpr uint32_t kDwc2Offset    = 0x00980000u;
constexpr uint32_t kCpuStack      = 32768u;
constexpr uint32_t kTimerIrq      = 1u;  // System Timer Compare 1 (GPU IRQ 1)
constexpr uint32_t kDwc2Irq       = 9u;  // Synopsys DWC2 USB OTG (GPU IRQ 9)
constexpr uint32_t kUartIrq       = 57u; // PL011 UART0 (GPU IRQ 57 -> pending2 bit 25)
constexpr uint32_t kSdhciIrq      = 62u; // Arasan SDHCI (GPU IRQ 62 -> pending2 bit 30)
constexpr uint64_t kSysTimerHz    = 1'000'000ULL;
constexpr uint32_t kCrystalHz     = 19'200'000u;

struct Chip {
    const char* name;
    uint32_t peri;     // peripherals, ARM physical
    uint32_t vc_alias; // of RAM as the peripherals see it, past the caches of the ARM cores
    uint32_t cpus;     // more than one: with the controller of the cores and their timers
};
constexpr Chip kBcm2835{"raspi0", 0x20000000u, hal::bcm::kVcBusAliasL2, 1u};
constexpr Chip kBcm2836{"raspi2", 0x3F000000u, hal::bcm::kVcBusAliasUncached, 4u};
constexpr Chip kBcm2837{"raspi3", 0x3F000000u, hal::bcm::kVcBusAliasUncached, 4u};

const Chip& detect_chip() {
    uint32_t midr = 0;
    asm volatile("mrc p15, 0, %0, c0, c0, 0" : "=r"(midr));
    const uint32_t part = midr >> 4 & 0xFFFu;
    return part == 0xB76u ? kBcm2835 : part == 0xC07u ? kBcm2836 : kBcm2837;
}

const Chip* g_chip = &kBcm2835;
constexpr hal::bcm::Bcm2835Intc g_intc{kIntcBase};
constexpr hal::bcm::Bcm2836Local g_local{kLocalBase};
constexpr hal::bcm::Rng g_rng{kPeriVirtBase + hal::bcm::kRngOffset};
uint64_t g_timer_freq = kSysTimerHz;

inline uint32_t mmio_r32(uintptr_t addr) {
    return *reinterpret_cast<const volatile uint32_t*>(addr);
}
inline void mmio_w32(uintptr_t addr, uint32_t val) {
    *reinterpret_cast<volatile uint32_t*>(addr) = val;
}

constexpr hal::bcm::Gpio g_gpio{.base = kPeriVirtBase + 0x00200000u};
constexpr uint32_t kMiniUartBase = kPeriVirtBase + hal::bcm::kAuxUartOffset;
bool g_mini_uart = false; // on GPIO 14 and 15, where the firmware gave the PL011 to Bluetooth

void console_putc(char c) {
    if (g_mini_uart) hal::bcm::mini_uart_putc(kMiniUartBase, c);
    else hal::pl011::putc_raw(kUartBase, c);
}
void console_write(const char* s, size_t n) {
    for (size_t i = 0; i < n; ++i) {
        if (s[i] == '\n') console_putc('\r');
        console_putc(s[i]);
    }
}

uint64_t systimer_now() {
    uint32_t hi1 = 0, lo = 0, hi2 = 0;
    do {
        hi1 = mmio_r32(kSysTimerBase + 0x08u);
        lo  = mmio_r32(kSysTimerBase + 0x04u);
        hi2 = mmio_r32(kSysTimerBase + 0x08u);
    } while (hi1 != hi2);
    return (static_cast<uint64_t>(hi1) << 32) | lo;
}

void systimer_set_next(uint64_t deadline_ticks) {
    const uint64_t now = systimer_now();
    uint64_t delta = (deadline_ticks > now) ? (deadline_ticks - now) : 10u;
    if (delta < 10u) delta = 10u;
    if (delta > 0x7FFFFFFFu) delta = 0x7FFFFFFFu;
    const uint32_t target = static_cast<uint32_t>(now) + static_cast<uint32_t>(delta);
    mmio_w32(kSysTimerBase + 0x00u, 1u << 1); // CS: clear M1
    mmio_w32(kSysTimerBase + 0x10u, target);  // C1
    (void)g_intc.enable(kTimerIrq);
}

// The timer of each Cortex-A core: CNTPCT, CNTP_CVAL, CNTP_CTL
uint64_t core_timer_now() {
    uint32_t lo = 0, hi = 0;
    hal::arm::isb();
    asm volatile("mrrc p15, 0, %0, %1, c14" : "=r"(lo), "=r"(hi));
    return static_cast<uint64_t>(hi) << 32 | lo;
}
void core_timer_control(uint32_t ctl) {
    asm volatile("mcr p15, 0, %0, c14, c2, 1" : : "r"(ctl));
    hal::arm::isb();
}
void core_timer_set_next(uint64_t deadline_ticks) {
    asm volatile("mcrr p15, 2, %0, %1, c14" : : "r"(static_cast<uint32_t>(deadline_ticks)), "r"(static_cast<uint32_t>(deadline_ticks >> 32)));
    core_timer_control(1u);
}

uint64_t timer_now() { return g_chip->cpus > 1u ? core_timer_now() : systimer_now(); }
void timer_set_next(uint64_t deadline_ticks) { g_chip->cpus > 1u ? core_timer_set_next(deadline_ticks) : systimer_set_next(deadline_ticks); }

bool irq_enable(hal::IrqId irq) { return g_intc.enable(irq); }

void timer_tick() {
    const hal::KernelCallbacks* cb = hal::arm::g_state.callbacks;
    if (cb && cb->on_timer_tick) cb->on_timer_tick();
}

void peripheral_irqs() {
    g_intc.take([](uint32_t irq) {
        const hal::KernelCallbacks* cb = hal::arm::g_state.callbacks;
        if (irq == kTimerIrq && g_chip->cpus == 1u) {
            mmio_w32(kSysTimerBase + 0x00u, 1u << 1);
            timer_tick();
        } else if (cb && cb->on_irq) {
            cb->on_irq(irq);
        }
    });
}

void on_irq() {
    if (g_chip->cpus == 1u) return peripheral_irqs();
    using Local = hal::bcm::Bcm2836Local;
    const hal::CpuId cpu = hal::arm::current_cpu_id();
    const uint32_t src = g_local.pending(cpu);
    if (src & Local::kMailbox0) {
        g_local.ack_ipi(cpu);
        hal::arm::dsb();
        const hal::KernelCallbacks* cb = hal::arm::g_state.callbacks;
        if (cb && cb->on_ipi) cb->on_ipi(cpu);
    }
    if (src & (Local::kTimer | Local::kTimerSecure)) {
        core_timer_control(2u);
        timer_tick();
    }
    if (src & Local::kGpu) peripheral_irqs();
}

void ipi_send(hal::CpuId cpu) {
    if (g_chip->cpus == 1u || !hal::arm::g_cpus.has(cpu)) return;
    hal::arm::dsb(); // what the other core shall see comes first
    g_local.send_ipi(cpu);
}

void (*g_secondary_entry)(hal::CpuId) = nullptr;

const char* cpu_start(hal::CpuId cpu, void (*entry)(hal::CpuId)) {
    if (cpu == 0 || !hal::arm::g_cpus.has(cpu)) return "no such core";
    g_secondary_entry = entry;
    hal::arm::dsb();
    g_local.start_cpu(cpu, hal::arm::virt_to_phys(reinterpret_cast<uintptr_t>(hal_secondary_start)));
    hal::arm::dsb();
    asm volatile("sev");
    return nullptr;
}

alignas(64) volatile uint32_t g_mbox_buf[48]{}; // whole cache lines

bool mbox_call() {
    const uintptr_t va = reinterpret_cast<uintptr_t>(g_mbox_buf);
    const uint32_t pa = hal::arm::virt_to_phys(va);
    return hal::bcm::mbox_call(
        kMboxBase, g_mbox_buf, pa, g_chip->vc_alias, hal::bcm::kMboxPropCh, mmio_r32, mmio_w32,
        [pa] { hal::arm::cache_clean(pa, sizeof(g_mbox_buf)); }, [pa] { hal::arm::cache_clean(pa, sizeof(g_mbox_buf)); },
        100000u, 200000u);
}

bool mbox_tag(uint32_t tag, uint32_t (&values)[2]) { return hal::bcm::mbox_tag(g_mbox_buf, tag, values, 2u, mbox_call); }

// In the size of the display that the firmware found
hal::bcm::MboxFb init_mbox_fb() {
    uint32_t size[2] = {};
    if (!mbox_tag(hal::bcm::kTagGetPhysWh, size) || !size[0] || !size[1]) size[0] = 640u, size[1] = 480u;
    hal::bcm::MboxFb fb{};
    (void)hal::bcm::mbox_init_fb(g_mbox_buf, size[0], size[1], size[1], 32u, mbox_call, fb);
    return fb;
}

// 115200 baud from the clock that the firmware set, 3 MHz before 2016 and 48 MHz since
void uart_init() {
    g_mini_uart = g_gpio.function(14u) == hal::bcm::Gpio::kAlt5;
    uint32_t clock[2] = {g_mini_uart ? hal::bcm::kClockCore : hal::bcm::kClockUart, 0};
    const bool known = mbox_tag(hal::bcm::kTagGetClockRate, clock) && clock[1];
    if (g_mini_uart) return hal::bcm::mini_uart_init(kMiniUartBase, known ? clock[1] : 250'000'000u);
    if (!known) clock[1] = 48'000'000u;
    const uint32_t div = (clock[1] * 4u + 57600u) / 115200u; // in 1/64
    hal::pl011::init(kUartBase, div >> 6, div & 63u);
}

hal::MemMap g_mem{hal::arm::kKernVirtBase >> 1, hal::arm::kKernVirtBase};

uint64_t rtc_read_epoch() { return 0; }

hal::BootModule g_boot_modules[hal::kMaxBootModules];

constexpr uint32_t kAtagCore = 0x54410001u, kAtagMem = 0x54410002u, kAtagCmdline = 0x54410009u;

// What the firmware left at blob_pa: a device tree, or ATAGs without one
struct BootData {
    hal::fdt::FdtView fdt;
    bool has_fdt = false;
    const char* cmdline = "";

    template <typename OnMemory>
    BootData(uint32_t blob_pa, uint32_t reach, OnMemory&& on_memory) {
        if (!blob_pa || (blob_pa & 3u) || blob_pa >= reach) return;
        const uintptr_t va = hal::arm::phys_to_virt(blob_pa);
        has_fdt = hal::fdt::FdtView::parse(va, fdt);
        if (has_fdt) {
            (void)hal::fdt::discover_memory(fdt, 0, on_memory);
            fdt.walk([&](const hal::fdt::Node& n) {
                uint32_t len = 0;
                if (n.depth != 1 || !hal::fdt::detail::str_eq(n.name, "chosen")) return;
                if (const auto* s = n.prop("bootargs", &len); s && len && !s[len - 1u]) cmdline = reinterpret_cast<const char*>(s);
            });
            return;
        }
        const auto* t = reinterpret_cast<const uint32_t*>(va);
        if (t[1] != kAtagCore) return;
        for (; t[0] >= 2u && t[1]; t += t[0]) {
            if (t[1] == kAtagMem) on_memory(uint64_t{t[3]}, uint64_t{t[2]});
            if (t[1] == kAtagCmdline) cmdline = reinterpret_cast<const char*>(t + 2);
        }
    }
};

// From the map: the command line and the devices outlive the memory of the firmware
const char* keep_string(const char* s) {
    size_t n = 0;
    while (s[n]) ++n;
    auto* to = static_cast<char*>(g_mem.alloc(n + 1u, ~0u));
    for (size_t i = 0; to && i < n; ++i) to[i] = s[i];
    return to ? to : "";
}

hal::PlatformDevice* g_platform_devs = nullptr;
size_t g_platform_dev_count = 0;

void add_device(const hal::PlatformDevice& dev) {
    for (size_t i = 0; i < g_platform_dev_count; ++i)
        if (g_platform_devs[i].kind == dev.kind) return;
    g_platform_devs[g_platform_dev_count++] = dev;
}

void find_devices(const hal::fdt::FdtView* fdt) {
    size_t nodes = 10; // those added below
    if (fdt) fdt->walk([&](const hal::fdt::Node& n) { nodes += hal::fdt::match_platform_kind(n, nullptr) != 0u; });
    g_platform_devs = static_cast<hal::PlatformDevice*>(g_mem.alloc(nodes * sizeof(hal::PlatformDevice), ~0u));
    if (!g_platform_devs) return;
    // The firmware changes the core clock with the load, so the drivers get the divider for its maximum.
    uint32_t clock[2] = {hal::bcm::kClockCore, 0};
    const uint32_t core_khz = mbox_tag(hal::bcm::kTagGetMaxClockRate, clock) ? clock[1] / 1000u : 0u;
    uint32_t emmc[2] = {hal::bcm::kClockEmmc, 0};
    const uint32_t emmc_khz = mbox_tag(hal::bcm::kTagGetClockRate, emmc) ? emmc[1] / 1000u : 0u;
    if (fdt) (void)hal::fdt::discover_platform_devices(*fdt, g_platform_devs, nodes, g_platform_dev_count, [=](const hal::fdt::Node&, hal::PlatformDevice& dev) {
        if (dev.kind == abi::kPlatformSdhci) dev.clock_khz = emmc_khz;
        if (dev.kind == abi::kPlatformBcmSdhost || dev.kind == abi::kPlatformBcmI2c || dev.kind == abi::kPlatformBcmSpi) dev.clock_khz = core_khz;
        return true;
    });
    if (!g_platform_dev_count) {
        add_device({.phys = g_chip->peri + kSdhciOffset, .size = 0x1000u, .irq = kSdhciIrq, .kind = abi::kPlatformSdhci,
                    .clock_khz = emmc_khz, .compat = "brcm,bcm2835-sdhci"});
        add_device({.phys = g_chip->peri + kDwc2Offset, .size = 0x10000u, .irq = kDwc2Irq, .kind = abi::kPlatformDwc2,
                    .compat = "brcm,bcm2835-usb", .dma_offset = g_chip->vc_alias});
    }
    add_device({.phys = g_chip->peri + kMboxOffset, .size = 0x40u, .irq = 0u, .kind = abi::kPlatformBcmVc4Disp});
    add_device({.phys = g_chip->peri + kMboxOffset, .size = 0x40u, .irq = 0u, .kind = abi::kPlatformBcmThermal});
    // Its driver powers it up. Linux arch/arm/boot/dts/broadcom/bcm2835-common.dtsi:138
    add_device({.phys = g_chip->peri + 0xC00000u, .size = 0x1000u, .irq = 10u, .kind = abi::kPlatformBcmV3d, .compat = "brcm,bcm2835-v3d"});
    // I2C on pins 3 and 5 of the header, on the first boards the other controller. Then SPI 0.
    uint32_t revision[2] = {};
    const bool first = mbox_tag(hal::bcm::kTagGetBoardRevision, revision) && hal::bcm::first_header(revision[0]);
    const uint8_t pins[] = {uint8_t(first ? 0u : 2u), uint8_t(first ? 1u : 3u), 7, 8, 9, 10, 11};
    for (const uint32_t pin : pins) g_gpio.function(pin, hal::bcm::Gpio::kAlt0);
    add_device({.phys = g_chip->peri + (first ? 0x205000u : 0x804000u), .size = 0x1000u, .irq = 53u, .kind = abi::kPlatformBcmI2c, .clock_khz = core_khz});
    add_device({.phys = g_chip->peri + 0x204000u, .size = 0x1000u, .irq = 54u, .kind = abi::kPlatformBcmSpi, .clock_khz = core_khz});
    hal::bcm::setup_audio(g_chip->peri, g_gpio, kPeriVirtBase, kCrystalHz, false, mbox_tag, add_device, mmio_r32, mmio_w32);
}

// Records and stacks of the other cores, before the kernel gets the memory. How many there are.
uint32_t prepare_cpus() {
    const uint32_t n = g_chip->cpus;
    if (n < 2u) return 1u;
    hal_secondary_boot = static_cast<SecondaryBoot*>(g_mem.alloc(n * sizeof(SecondaryBoot), ~0u));
    auto* stacks = static_cast<uint8_t*>(g_mem.alloc((n - 1u) * size_t{kCpuStack}, ~0u));
    if (!hal_secondary_boot || !stacks || !hal::arm::g_cpus.grow(n, g_mem, ~0u, [](hal::CpuId, hal::arm::Cpu&) {})) return 1u;
    for (uint32_t c = 1; c < n; ++c) {
        hal_secondary_boot[c] = {static_cast<uint32_t>(reinterpret_cast<uintptr_t>(stacks + c * kCpuStack)),
                                 static_cast<uint32_t>(reinterpret_cast<uintptr_t>(hal::arm::g_cpus[c].scratch))};
    }
    return n;
}

// The direct map ends with the RAM of the ARM cores: the VideoCore changes the rest behind the caches.
void trim_direct_map(uint32_t ram_end) {
    const uint32_t mib = (ram_end + 0xFFFFFu) >> 20, first = hal::arm::kKernVirtBase >> 20;
    for (uint32_t i = first + mib; i < 0xF00u; ++i) {
        _boot_l1[i] = 0;
        hal::arm::dccmvac(reinterpret_cast<uintptr_t>(&_boot_l1[i]));
    }
    hal::arm::tlbiall();
}

void reboot() {
    hal::bcm::pm_watchdog_reset(kPmBase, 16u);
    hal::arm::halt();
}

} // namespace

extern "C" [[noreturn]] void hal_secondary_main(uint32_t cpu) {
    hal::arm::init_cpu(cpu);
    hal::arm::aspace_unload();
    hal::arm::tlbiall(); // the identity map of start.S
    g_local.init_cpu(cpu);
    g_secondary_entry(cpu);
    hal::arm::halt();
}

extern "C" [[noreturn]] void hal_main(uint32_t blob_pa) {
    hal::arm::g_state.hooks = {kRamPhysBase, on_irq};
    hal::arm::init_cpu(0);
    hal::arm::aspace_unload();
    hal::arm::tlbiall();
    g_chip = &detect_chip();
    if (g_chip->cpus > 1u) {
        hal::arm::g_state.page_share = 1u << 10;
        uint32_t freq = 0;
        asm volatile("mrc p15, 0, %0, c14, c0, 0" : "=r"(freq)); // CNTFRQ
        g_timer_freq = freq ? freq : kCrystalHz;
        core_timer_control(2u);
        g_local.init();
        g_local.init_cpu(0);
    } else {
        mmio_w32(kSysTimerBase + 0x00u, 0xFu); // clear all matches
    }
    g_intc.init();
    g_rng.init();
    uart_init();

    // The firmware says which RAM is not the VideoCore's.
    uint32_t arm_mem[2] = {};
    if (!mbox_tag(hal::bcm::kTagGetArmMemory, arm_mem)) arm_mem[1] = 0;
    const uint32_t mapped = g_chip->cpus > 1u ? g_chip->peri : 512u << 20;
    const uint32_t reach = arm_mem[1] && arm_mem[1] < mapped ? arm_mem[1] : mapped;
    const BootData data(blob_pa, reach, [](uint64_t base, uint64_t size) { g_mem.add(base, size); });
    if (!g_mem.count()) g_mem.add(0, arm_mem[1] ? reach : 192u << 20);
    g_mem.clip(reach);
    uint64_t ram_end = 0;
    for (const hal::MemRegion& r : g_mem) ram_end = r.base + r.size > ram_end ? r.base + r.size : ram_end;
    // Below the kernel are the vectors and waiting cores of the firmware, and the ATAGs.
    g_mem.reserve(0, hal::arm::virt_to_phys(reinterpret_cast<uintptr_t>(_kernel_end)));
    if (data.has_fdt) {
        g_mem.reserve(blob_pa, data.fdt.header().totalsize);
        data.fdt.for_each_reserved([](uint64_t base, uint64_t size) { g_mem.reserve(base, size); });
    }
    const char* cmdline = keep_string(data.cmdline);
    find_devices(data.has_fdt ? &data.fdt : nullptr);
    const uint32_t cpus = prepare_cpus();
    trim_direct_map(static_cast<uint32_t>(ram_end));

    uint32_t usb_power[2] = {hal::bcm::kPowerUsb, 3u}; // on, and wait for it
    (void)mbox_tag(hal::bcm::kTagSetPowerState, usb_power);
    const hal::bcm::MboxFb fb = init_mbox_fb();
    const uint32_t mod_count = hal::fill_boot_modules(g_boot_modules);

    const hal::HalOps ops{
        .console_putc = console_putc,
        .console_write = console_write,
        .console_write_screen = nullptr,
        .timer_now = timer_now,
        .timer_set_next = timer_set_next,
        .rtc_read_epoch = rtc_read_epoch,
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
        .cpu_start = cpu_start,
        .ipi_send = ipi_send,
        .cpu_idle = hal::arm::cpu_idle,
        .halt = hal::arm::halt,
        .shutdown = hal::arm::shutdown,
        .reboot = reboot,
        .aspace_query_page = hal::arm::aspace_query_page,
        .rtc_unix_secs = rtc_read_epoch,
        .wait_for_interrupt = hal::arm::wait_for_interrupt,
        .random = [](uint64_t* out) { return g_rng.get(out); },
    };

    const hal::BootInfo boot{
        .abi_version = hal::kAbiVersion,
        .word_bits = 32,
        .boot_cpu_id = 0,
        .page_size = 4096,
        .platform_blob = data.has_fdt ? blob_pa : 0u,
        .timer_freq_hz = g_timer_freq,
        .user_vbase = hal::arm::kUserVirtBase,
        .user_vsize = hal::arm::kUserVirtSize,
        .mem_regions = g_mem.begin(),
        .mem_region_count = g_mem.count(),
        .modules = g_boot_modules,
        .module_count = mod_count,
        .cpu_count = cpus,
        .idle_ticks = true,
        .console_kind = g_mini_uart ? abi::kConsoleBcmAuxMmio : abi::kConsolePl011Mmio,
        .console_io_port = 0,
        .console_irq = g_mini_uart ? hal::bcm::kAuxIrq : kUartIrq,
        .reserved_pad = 0,
        .console_phys = g_chip->peri + (g_mini_uart ? hal::bcm::kAuxUartOffset : kUartOffset),
        .blk_mmio_phys = 0,
        .net_mmio_phys = 0,
        .blk_io_port = 0,
        .net_io_port = 0,
        .blk_irq = 0,
        .net_irq = 0,
        .arch_name = "arm",
        .platform_name = g_chip->name,
        .fb_phys = fb.phys,
        .fb_width = fb.width,
        .fb_height = fb.height,
        .fb_pitch = fb.pitch,
        .fb_bpp = fb.bpp,
        .pci_io_phys = 0,
        .call_frame = 0,
        .phys_map_base = hal::arm::kKernVirtBase - kRamPhysBase,
        .cmdline = cmdline,
        .platform_devices = g_platform_devs,
        .platform_device_count = static_cast<uint32_t>(g_platform_dev_count),
    };

    kern_main(ops, boot);
}
