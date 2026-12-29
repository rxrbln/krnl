// MIPS64 SGI Octane (IP30) HAL (HEART, Crossbow XIO bus, Bridge/XBridge PCI, IOC3 UART)
// Shares MIPS64 CPU/TLB/FPU/trap/ARCS core with SGI O2 (IP32) via hal/mips64/common/mips64_hal.h.
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "abi/platform.h"
#include "hw/uart16550.h"
#include "xtalk.h"

namespace {

using namespace mips64_hal;

// SGI Octane (IP30) physical RAM starts at 0x20000000 (512 MiB), mapped via XKPHYS cached.
constexpr uint64_t  kIp30RamBase     = 0x20000000ULL;
constexpr uintptr_t kIp30ArcsSpb     = 0xA800000020001000ULL;
constexpr uint64_t  kIp30TimerFreqHz = 125'000'000ULL; // Typical R10000/R12000 CP0_Count (250 MHz / 2)

// IOC3 NS16550A UARTA register offsets (big-endian reverse-byte order within 64-bit word).
constexpr uint32_t  kIoc3UartThr     = 7u;
constexpr uint32_t  kIoc3UartLsr     = 2u;

hal::MemMap     g_mem{2048ULL << 20, kXkphysCached};
hal::BootModule g_boot_modules[hal::kMaxBootModules];
hal::PlatformDevice g_platform_devs[ip30::kXbowMaxWidget - ip30::kXbowMinWidget + 1];
uint32_t g_platform_dev_count = 0;

// XIO graphics widgets for their drivers: the uncached 16 MiB small window; they poll, no interrupt is routed yet
void register_xio_graphics() {
    for (size_t i = 0; i < ip30::g_xbow.widget_count; ++i) {
        const auto& w = ip30::g_xbow.widgets[i];
        const bool impact = w.part == ip30::kPartImpact, odyssey = w.part == ip30::kPartOdyssey;
        if ((!impact && !odyssey) || g_platform_dev_count >= sizeof(g_platform_devs) / sizeof(g_platform_devs[0])) continue;
        hal::PlatformDevice& d = g_platform_devs[g_platform_dev_count++];
        d.phys = ip30::swin_phys(w.wid), d.size = 16u << 20, d.irq = 0;
        d.kind = impact ? abi::kPlatformSgiImpact : abi::kPlatformSgiOdyssey;
        const char* compat = impact ? "sgi,impact" : "sgi,odyssey";
        for (size_t k = 0; compat[k] && k + 1 < sizeof(d.compat); ++k) d.compat[k] = compat[k];
    }
}

void console_putc_raw(char c) {
    const uintptr_t uart = ip30::ioc3_uarta_virt();
    if (!uart) return; // Drop output rather than hanging if no DevIO window decodes IOC3.
    for (uint32_t i = 0; i < 100000u; ++i) {
        if ((ip30::xtalk_r8(uart + kIoc3UartLsr) & hw::kUartLsrThre) != 0u) break;
    }
    ip30::xtalk_w8(uart + kIoc3UartThr, static_cast<uint8_t>(c));
}

void console_putc(char c) {
    if (c == '\n') console_putc_raw('\r');
    console_putc_raw(c);
}

void console_write(const char* str, size_t len) {
    for (size_t i = 0; i < len; ++i) console_putc(str[i]);
}

void print_hex(uint64_t v, int nibbles) {
    static constexpr char hex[] = "0123456789abcdef";
    for (int i = nibbles - 1; i >= 0; --i) console_putc(hex[(v >> (i * 4)) & 0xFu]);
}

void log_xbow_topology() {
    for (size_t i = 0; i < ip30::g_xbow.widget_count; ++i) {
        const auto& w = ip30::g_xbow.widgets[i];
        console_write("[ip30] xbow widget 0x", 21);
        print_hex(w.wid, 1);
        console_write(": ", 2);
        const char* nm = ip30::widget_name(w.part, w.gio_mode);
        size_t nl = 0;
        while (nm[nl]) ++nl;
        console_write(nm, nl);
        console_write(" part=0x", 8);
        print_hex(w.part, 4);
        console_write(" rev=", 5);
        print_hex(w.rev, 1);
        console_write(" swin=0x", 8);
        print_hex(w.swin_pa, 8);
        if (w.is_pci_bridge) {
            console_write(" -> pci bus ", 12);
            print_hex(w.pci_bus_base, 1);
        }
        console_putc('\n');
    }
}

uint32_t pci_read32(uint8_t bus, uint8_t slot, uint8_t func, uint16_t offset) {
    const ip30::BridgeHost* b = ip30::find_bridge_for_bus(bus);
    return b ? ip30::bridge_cfg_read32(*b, bus, slot, func, offset) : 0xFFFFFFFFu;
}

void pci_write32(uint8_t bus, uint8_t slot, uint8_t func, uint16_t offset, uint32_t val) {
    const ip30::BridgeHost* b = ip30::find_bridge_for_bus(bus);
    if (b) ip30::bridge_cfg_write32(*b, bus, slot, func, offset, val);
}

bool irq_enable(hal::IrqId irq) {
    if (irq >= 50u) return false;
    ip30::g_xbow.heart_imr0 |= (1ULL << irq);
    ip30::heart_w64(ip30::kHeartImr0, ip30::g_xbow.heart_imr0);
    // Also unmask matching Bridge interrupt pin if owned by a Bridge host.
    for (size_t i = 0; i < ip30::g_xbow.bridge_count; ++i) {
        const auto& b = ip30::g_xbow.bridges[i];
        if (irq >= b.irq_base && irq < static_cast<hal::IrqId>(b.irq_base + 8u)) {
            const uint32_t pin = static_cast<uint32_t>(irq - b.irq_base);
            const uint32_t en = ip30::xtalk_r32(b.base + ip30::kBridgeIntEnable);
            ip30::xtalk_w32(b.base + ip30::kBridgeIntEnable, en | (1u << pin));
        }
    }
    return true;
}

void on_heart_irq(uint64_t cause) {
    // IP2..IP4 (bits 10..12 in CP0_Cause) carry HEART device interrupts.
    if ((cause & (0x7ULL << 10)) == 0) return;
    uint64_t pending = ip30::heart_r64(ip30::kHeartIms) & ip30::g_xbow.heart_imr0;
    if (pending == 0) return;
    ip30::heart_w64(ip30::kHeartClrIsr, pending);
    while (pending) {
        const uint32_t irq = static_cast<uint32_t>(__builtin_ctzll(pending));
        pending &= pending - 1ULL;
        if (g_state.callbacks && g_state.callbacks->on_irq) g_state.callbacks->on_irq(irq);
    }
}

// Discover usable physical RAM via ARCS SPB, falling back to HEART MEMCFG0..3 DIMM registers.
void discover_ip30_memory() {
    const uint64_t kern_end_pa =
        (static_cast<uint64_t>(reinterpret_cast<uintptr_t>(_kernel_end)) - kXkphysCached + 0xFFFULL) & ~0xFFFULL;

    arcs_discover_memory(g_mem, kern_end_pa);
    if (g_mem.count() > 0) return;

    // Fallback: decode HEART MEMCFG0..3 (each 64-bit reg holds two 32-bit bank descriptors).
    for (uint32_t i = 0; i < 4u; ++i) {
        const uint64_t reg = ip30::heart_r64(ip30::kHeartMemCfg0 + i * 8u);
        for (int half = 0; half < 2; ++half) {
            const uint32_t bank = static_cast<uint32_t>((reg >> (half * 32)) & 0xFFFFFFFFu);
            if ((bank & (1u << 31)) == 0u) continue; // Not valid
            const uint64_t size = (static_cast<uint64_t>((bank >> 16) & 0x3Fu) + 1ULL) << 25; // 32 MiB units
            uint64_t base = kIp30RamBase + (static_cast<uint64_t>(bank & 0x1FFu) << 25);
            const uint64_t end = base + size;
            if (end <= kern_end_pa) continue;
            if (base < kern_end_pa) base = kern_end_pa;
            if (end > base) g_mem.add(base, end - base);
        }
    }

    if (g_mem.count() == 0) {
        // Conservative fallback: 240 MiB starting at kern_end_pa.
        g_mem.add(kern_end_pa, 240ULL * 1024 * 1024);
    }
}

uint64_t rtc_read_epoch() {
    // M48T35 Timekeeper RTC on BaseIO IOC3 ByteBus (clock regs at +0x7FF8..0x7FFF).
    const uintptr_t rtc = ip30::ioc3_virt(ip30::kIoc3M48t35Off + 0x7FF8u);
    if (!rtc) return 0ULL;
    const uint8_t ctrl = ip30::xtalk_r8(rtc + 0u);
    ip30::xtalk_w8(rtc + 0u, static_cast<uint8_t>(ctrl | 0x40u)); // Freeze clock registers (READ=1)
    const uint32_t sec  = hal::bcd_to_bin(ip30::xtalk_r8(rtc + 1u) & 0x7Fu);
    const uint32_t min  = hal::bcd_to_bin(ip30::xtalk_r8(rtc + 2u) & 0x7Fu);
    const uint32_t hour = hal::bcd_to_bin(ip30::xtalk_r8(rtc + 3u) & 0x3Fu);
    const uint32_t day  = hal::bcd_to_bin(ip30::xtalk_r8(rtc + 5u) & 0x3Fu);
    const uint32_t mon  = hal::bcd_to_bin(ip30::xtalk_r8(rtc + 6u) & 0x1Fu);
    const uint32_t yr   = hal::bcd_to_bin(ip30::xtalk_r8(rtc + 7u));
    ip30::xtalk_w8(rtc + 0u, static_cast<uint8_t>(ctrl & ~0x40u)); // Unfreeze
    const uint32_t year = (yr >= 70u ? 1900u : 2000u) + yr;
    return hal::civil_to_unix(year, mon, day, hour, min, sec);
}

} // namespace

extern "C" [[noreturn]] void hal_main() {
    // Clear HEART interrupt masks before probing XBow/Bridge.
    ip30::heart_w64(ip30::kHeartImr0, 0ULL);
    ip30::heart_w64(ip30::kHeartClrIsr, ~0ULL);

    // Probe Crossbow (XBow) XIO widgets and initialize all PCI-mode Bridge/XBridge hosts.
    ip30::xbow_probe();
    log_xbow_topology();
    register_xio_graphics();

    // Initialize shared MIPS64 TLB, exception vectors (via HEART low-16 MiB alias), and hooks.
    init_common(PlatformHooks{
        .phys_direct_base  = kXkphysCached,
        .phys_direct_limit = 0x100000000ULL, // 4 GiB XKPHYS direct map
        .user_status_im    = (1ULL << 15) | (0x7ULL << 10), // IM7 (timer) | IP2..IP4 (HEART)
        .arcs_spb_addr     = kIp30ArcsSpb,
        .on_timer_poll     = nullptr,
        .on_platform_irq   = on_heart_irq,
    });

    discover_ip30_memory();

    const uint32_t mod_count = hal::fill_boot_modules(g_boot_modules);
    const uint64_t baseio_pci_mem = ip30::swin_phys(ip30::kBaseIoWidget);

    static const hal::HalOps ops{
        .console_putc       = console_putc,
        .console_write      = console_write,
        .console_write_screen = nullptr,
        .timer_now          = timer_now,
        .timer_set_next     = timer_set_next,
        .register_callbacks = register_callbacks,
        .irq_enable         = irq_enable,
        .aspace_create      = aspace_create,
        .aspace_destroy     = aspace_destroy,
        .aspace_map_page    = aspace_map_page,
        .aspace_switch      = aspace_switch,
        .phys_write         = phys_write,
        .phys_zero          = phys_zero,
        .icache_sync        = icache_sync,
        .copy_from_user     = copy_from_user,
        .copy_to_user       = copy_to_user,
        .task_init_context  = task_init_context,
        .ctx_get_retval     = ctx_get_retval,
        .ctx_set_retval     = ctx_set_retval,
        .ctx_set_tls        = ctx_set_tls,
        .ctx_get_tls        = ctx_get_tls,
        .ctx_store          = ctx_store,
        .ctx_load           = ctx_load,
        .ctx_reg            = ctx_reg,
        .ctx_set_reg        = ctx_set_reg,
        .task_grant_io      = task_grant_io,
        .task_set_current   = task_set_current,
        .task_run_current   = task_run_current,
        .pci_read32         = pci_read32,
        .pci_write32        = pci_write32,
        .cpu_id             = current_cpu_id,
        .cpu_start          = cpu_start,
        .ipi_send           = ipi_send,
        .cpu_idle           = cpu_idle,
        .halt               = halt,
        .shutdown           = arcs_shutdown,
        .aspace_query_page  = aspace_query_page,
        .rtc_unix_secs      = rtc_read_epoch,
        .wait_for_interrupt = wait_for_interrupt,
    };

    static const hal::BootInfo boot{
        .abi_version      = hal::kAbiVersion,
        .word_bits        = 64,
        .boot_cpu_id      = 0,
        .page_size        = 4096,
        .platform_blob    = kIp30ArcsSpb - kXkphysCached,
        .timer_freq_hz    = kIp30TimerFreqHz,
        .user_vbase       = kUserVirtBase,
        .user_vsize       = kUserVirtSize,
        .mem_regions      = g_mem.begin(),
        .mem_region_count = g_mem.count(),
        .modules          = g_boot_modules,
        .module_count     = mod_count,
        .cpu_count        = 1,
        .idle_ticks       = true,
        .console_kind     = abi::kConsole16550Mmio,
        .console_io_port  = 0,
        .console_irq      = 0,
        .reserved_pad     = 0,
        .console_phys     = ip30::ioc3_uarta_phys(),
        .blk_mmio_phys    = 0,
        .net_mmio_phys    = 0,
        .blk_io_port      = 0,
        .net_io_port      = 0,
        .blk_irq          = 0,
        .net_irq          = 0,
        .arch_name        = "mips64",
        .platform_name    = "sgi-ip30-octane",
        .pci_io_phys      = baseio_pci_mem,
        .pci_mem_phys     = baseio_pci_mem,
        .call_frame       = 0,
        .phys_map_base    = kXkphysCached,
        .platform_devices = g_platform_dev_count ? g_platform_devs : nullptr,
        .platform_device_count = g_platform_dev_count,
    };

    kern_main(ops, boot);
}
