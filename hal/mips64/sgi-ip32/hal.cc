// MIPS64 SGI O2 (IP32) HAL (CRIME/MACE, 16550 UART, DS17287 RTC)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "../common/mips64_hal.h"
#include "abi/platform.h"

namespace {

using namespace mips64_hal;

// SGI O2 (IP32) CRIME, MACE PCI, MACE ISA 16550A UART (tty0), and DS17287 RTC
constexpr hal::IrqId    kConsoleIrq    = 1;
constexpr hal::PhysAddr kCrimePhys     = 0x14000000ULL;
constexpr uintptr_t     kCrimeBase     = static_cast<uintptr_t>(kKseg1Base + kCrimePhys);
constexpr uint32_t      kCrimeIntStat  = 0x0010u;
constexpr uint32_t      kCrimeIntMask  = 0x0018u;
// CRIME rendering engine at 0x15000000, GBE display at 0x16000000: one window for the graphics driver
constexpr hal::PhysAddr kCrimeRePhys   = 0x15000000ULL;
constexpr uint64_t      kCrimeGfxSize  = 0x01100000ULL;

constexpr hal::PhysAddr kMacePciPhys   = 0x1F080000ULL;
constexpr uintptr_t     kMacePciBase   = static_cast<uintptr_t>(kKseg1Base + kMacePciPhys);
constexpr uint32_t      kMacePciErrFlg = 0x0004u;
constexpr uint32_t      kMacePciCtrl   = 0x0008u;
constexpr uint32_t      kMacePciCfgAdr = 0x0CF8u;
constexpr uint32_t      kMacePciCfgDat = 0x0CFCu;
constexpr uint32_t      kMaceErrMasterAbort = 1u << 4;

constexpr hal::PhysAddr kMacePciMemPhys = 0x80000000ULL;
constexpr hal::PhysAddr kMacePciIoPhys  = 0x180000000ULL;

constexpr hal::PhysAddr kMaceUartPhys  = 0x1F390000ULL;
constexpr uintptr_t     kMaceUartBase  = static_cast<uintptr_t>(kKseg1Base + kMaceUartPhys);
constexpr uintptr_t     kMaceRtcBase   = static_cast<uintptr_t>(kKseg1Base + 0x1F3A0000ULL);
constexpr uintptr_t     kArcsSpbAddr   = 0xFFFFFFFF80001000ULL;
constexpr uint64_t      kMipsTimerHz   = 50'000'000ULL;

hal::MemMap     g_mem{512ULL << 20, kKseg0Base};
hal::BootModule g_boot_modules[hal::kMaxBootModules];
uint64_t        g_crime_imr = 0;
hal::PlatformDevice g_platform_devs[1];

inline uint8_t  mmio_r8(uintptr_t addr)  { return *reinterpret_cast<const volatile uint8_t*>(addr); }
inline void     mmio_w8(uintptr_t addr, uint8_t val) { *reinterpret_cast<volatile uint8_t*>(addr) = val; }
inline uint32_t mmio_r32(uintptr_t addr) { return *reinterpret_cast<const volatile uint32_t*>(addr); }
inline void     mmio_w32(uintptr_t addr, uint32_t val) { *reinterpret_cast<volatile uint32_t*>(addr) = val; }
inline uint64_t mmio_r64(uintptr_t addr) { return *reinterpret_cast<const volatile uint64_t*>(addr); }
inline void     mmio_w64(uintptr_t addr, uint64_t val) { *reinterpret_cast<volatile uint64_t*>(addr) = val; }

void uart_init() {
    mmio_w8(kMaceUartBase + 0x100, 0x00); // IER = 0
    mmio_w8(kMaceUartBase + 0x300, 0x03); // LCR = 8N1, DLAB = 0
}

void uart_putc_raw(char c) {
    while ((mmio_r8(kMaceUartBase + 0x500) & (1u << 5)) == 0) {}
    mmio_w8(kMaceUartBase + 0x000, static_cast<uint8_t>(c));
}

void console_putc(char c) {
    if (c == '\n') uart_putc_raw('\r');
    uart_putc_raw(c);
}

void console_write(const char* str, size_t len) {
    for (size_t i = 0; i < len; ++i) console_putc(str[i]);
}

uint64_t rtc_read_epoch() {
    return hal::mc146818_unix_secs([](uint8_t reg) { return mmio_r8(kMaceRtcBase + static_cast<uintptr_t>(reg) * 0x100u); });
}

void mace_pci_init() {
    // Clear any latched MACE PCI errors and enable PCI slot/SCSI interrupts + MRMRA.
    mmio_w32(kMacePciBase + kMacePciErrFlg, 0u);
    const uint32_t ctrl = mmio_r32(kMacePciBase + kMacePciCtrl);
    mmio_w32(kMacePciBase + kMacePciCtrl, ctrl | 0x000000FFu);
    // Clear CRIME interrupt mask until drivers enable their IRQs.
    g_crime_imr = 0;
    mmio_w64(kCrimeBase + kCrimeIntMask, 0ULL);
}

bool irq_enable(hal::IrqId irq) {
    if (irq >= 32u) return false;
    g_crime_imr |= (1ULL << irq);
    mmio_w64(kCrimeBase + kCrimeIntMask, g_crime_imr);
    return true;
}

void on_crime_irq(uint64_t cause) {
    // CRIME feeds MIPS CP0 IP2 (bit 10 in CP0_Cause).
    if ((cause & (1ULL << 10)) == 0) return;
    uint64_t pending = mmio_r64(kCrimeBase + kCrimeIntStat) & g_crime_imr;
    while (pending) {
        const uint32_t irq = static_cast<uint32_t>(__builtin_ctzll(pending));
        pending &= pending - 1ULL;
        if (g_state.callbacks && g_state.callbacks->on_irq) g_state.callbacks->on_irq(irq);
    }
}

uint32_t pci_read32(uint8_t bus, uint8_t slot, uint8_t func, uint16_t offset) {
    // MACE PCI bus 0 has slots 1-2 (on-board AIC-7880 #0/#1) and slot 3 (expansion slot).
    if ((bus == 0 && (slot < 1u || slot > 3u)) || slot >= 32u || func >= 8u) return 0xFFFFFFFFu;
    const uint32_t addr = 0x80000000u | (static_cast<uint32_t>(bus) << 16) |
                          (static_cast<uint32_t>(slot) << 11) |
                          (static_cast<uint32_t>(func) << 8) | (offset & 0xFCu);
    mmio_w32(kMacePciBase + kMacePciErrFlg, 0u);
    mmio_w32(kMacePciBase + kMacePciCfgAdr, addr);
    const uint32_t val = mmio_r32(kMacePciBase + kMacePciCfgDat);
    const uint32_t err = mmio_r32(kMacePciBase + kMacePciErrFlg);
    if ((err & kMaceErrMasterAbort) != 0u) {
        mmio_w32(kMacePciBase + kMacePciErrFlg, 0u);
        return 0xFFFFFFFFu;
    }
    return val;
}

void pci_write32(uint8_t bus, uint8_t slot, uint8_t func, uint16_t offset, uint32_t val) {
    if ((bus == 0 && (slot < 1u || slot > 3u)) || slot >= 32u || func >= 8u) return;
    const uint32_t addr = 0x80000000u | (static_cast<uint32_t>(bus) << 16) |
                          (static_cast<uint32_t>(slot) << 11) |
                          (static_cast<uint32_t>(func) << 8) | (offset & 0xFCu);
    mmio_w32(kMacePciBase + kMacePciCfgAdr, addr);
    mmio_w32(kMacePciBase + kMacePciCfgDat, val);
}

// IP32 RAM: the first 256 MiB mirrored at 0, all of it (up to 1 GiB) at 0x40000000
constexpr hal::PhysAddr kRamLowEnd    = 0x10000000ULL;
constexpr hal::PhysAddr kRamHighBase  = 0x40000000ULL;
constexpr hal::PhysAddr kRamHighEnd   = 0x80000000ULL;
// XKPHYS with the attribute RAM is mapped with (aspace_map_page: CCA 3, cacheable noncoherent)
constexpr uint64_t      kXkphysNoncoherent = 0x9800000000000000ULL;

// Cached address of RAM range [pa, pa + len) for hit cache ops, 0 outside RAM
constexpr uint64_t ram_cached_va(hal::PhysAddr pa, size_t len) {
    const hal::PhysAddr end = pa + len;
    if (end < pa) return 0;
    if (end <= kRamLowEnd || (pa >= kRamHighBase && end <= kRamHighEnd)) return kXkphysNoncoherent | pa;
    return 0;
}
static_assert(ram_cached_va(0x40001000ULL, 4096) == 0x9800000040001000ULL);
static_assert(ram_cached_va(0x00002000ULL, 4096) == 0x9800000000002000ULL);
static_assert(ram_cached_va(0x0FFFF000ULL, 0x2000) == 0 && ram_cached_va(0x7FFFF000ULL, 0x2000) == 0);

// IP32 does not snoop: write back and invalidate the lines of a range. The write-back secondary caches of
// R10000/R12000/R14000/R16000 and RM7000 take Hit_Writeback_Invalidate_S; R5000/RM52xx secondary caches write through.
void cache_clean(hal::PhysAddr pa, size_t len) {
    const uint64_t va = ram_cached_va(pa, len);
    if (!len || !va) return;
    uint32_t prid = 0;
    asm volatile("mfc0 %0, $15" : "=r"(prid));
    const uint32_t imp = prid >> 8 & 0xFFu;
    const bool sc_wb = imp == 0x09 || imp == 0x0E || imp == 0x0F || imp == 0x10 || imp == 0x27;
    const uintptr_t start = static_cast<uintptr_t>(va & ~uint64_t{15});
    const uintptr_t end = static_cast<uintptr_t>(va + len);
    for (uintptr_t a = start; a < end; a += 16)
        asm volatile(".set push; .set mips3; cache 0x15, 0(%0); .set pop" : : "r"(a) : "memory");
    if (sc_wb) {
        for (uintptr_t a = start & ~uintptr_t{31}; a < end; a += 32)
            asm volatile(".set push; .set mips3; cache 0x17, 0(%0); .set pop" : : "r"(a) : "memory");
    }
    asm volatile("sync" ::: "memory");
}

void poll_mace_rx() {
    if (g_state.callbacks && g_state.callbacks->on_irq && (mmio_r8(kMaceUartBase + 0x500) & 1u)) {
        g_state.callbacks->on_irq(kConsoleIrq);
    }
}

} // namespace

extern "C" [[noreturn]] void hal_main() {
    uart_init();
    mace_pci_init();

    init_common(PlatformHooks{
        .phys_direct_base  = kKseg0Base,
        .phys_direct_limit = kKseg0Size,
        .user_status_im    = (1ULL << 15) | (1ULL << 10), // IM7 (CP0_Compare) | IP2 (CRIME)
        .arcs_spb_addr     = kArcsSpbAddr,
        .on_timer_poll     = poll_mace_rx,
        .on_platform_irq   = on_crime_irq,
    });

    const uint64_t kern_end_pa =
        (static_cast<uint64_t>(reinterpret_cast<uintptr_t>(_kernel_end)) - kKseg0Base + 0xFFFULL) & ~0xFFFULL;
    arcs_discover_memory(g_mem, kern_end_pa);
    if (g_mem.count() == 0) {
        g_mem.add(0x00C00000ULL, 52ULL * 1024 * 1024);
    }

    const uint32_t mod_count = hal::fill_boot_modules(g_boot_modules);

    hal::PlatformDevice& gfx = g_platform_devs[0];
    gfx.phys = kCrimeRePhys, gfx.size = kCrimeGfxSize, gfx.irq = 0, gfx.kind = abi::kPlatformSgiCrime;
    const char compat[] = "sgi,crime";
    for (size_t k = 0; k < sizeof(compat); ++k) gfx.compat[k] = compat[k];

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
        .cache_clean        = cache_clean,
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
        .platform_blob    = kArcsSpbAddr - kKseg0Base,
        .timer_freq_hz    = kMipsTimerHz,
        .user_vbase       = kUserVirtBase,
        .user_vsize       = kUserVirtSize,
        .mem_regions      = g_mem.begin(),
        .mem_region_count = g_mem.count(),
        .modules          = g_boot_modules,
        .module_count     = mod_count,
        .cpu_count        = 1,
        .idle_ticks       = true,
        .console_kind     = abi::kConsole16550Stride256,
        .console_io_port  = 0,
        .console_irq      = kConsoleIrq,
        .reserved_pad     = 0,
        .console_phys     = kMaceUartPhys,
        .blk_mmio_phys    = 0,
        .net_mmio_phys    = 0,
        .blk_io_port      = 0,
        .net_io_port      = 0,
        .blk_irq          = 0,
        .net_irq          = 0,
        .arch_name        = "mips64",
        .platform_name    = "sgi-ip32-arcs",
        .pci_io_phys      = kMacePciIoPhys,
        .pci_mem_phys     = kMacePciMemPhys,
        .call_frame       = 0,
        .phys_map_base    = kKseg0Base,
        .platform_devices = g_platform_devs,
        .platform_device_count = 1,
    };

    kern_main(ops, boot);
}
