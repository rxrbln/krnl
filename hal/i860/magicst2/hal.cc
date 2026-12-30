// Samsung MAGIC Station II (Intel i860) HAL
// Ported from René Rebe's Linux arch/i860: traps, MMU, caches, 82380 interrupts and timers, UART, RTC.
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "hal/hal.h"
#include "abi/platform.h"
#include "abi/ring.h"
#include "i860.h"
#include "frame.h"
#include "../../common/aspace_registry.h"
#include "../../common/usercopy.h"
#include "../../common/boot_mods.h"
#include "../../common/rtc.h"

extern "C" {


extern char _kernel_start[], _kernel_end[], _trap_stack_top[];
extern char i860_trap_vector[], i860_trap_vector_end[];

[[noreturn]] void i860_enter_frame(I860Frame* frame);
void i860_set_pgd(uint32_t* pgd);
void i860_flush_tlb();
void i860_flush_dcache_all();

uint32_t* i860_current_pgd = nullptr;

} // extern "C"

#define i860_ld_c(reg) ({ uint32_t v_; asm volatile("ld.c %%" #reg ",%0" : "=r"(v_)); v_; })
#define i860_st_c(reg, v) asm volatile("st.c %0,%%" #reg : : "r"(static_cast<uint32_t>(v)) : "memory")

namespace {

constexpr uint32_t kPageSize     = 4096u;
constexpr uint32_t kUserVirtBase = 0x10000000u;
constexpr size_t   kUserVirtSize = 224u * 1024u * 1024u;
constexpr uint32_t kUserPdeFirst = kUserVirtBase >> 22;
constexpr uint32_t kUserPdeEnd   = (kUserVirtBase + kUserVirtSize) >> 22;
constexpr uint32_t kKernPdeFirst = I860_IO_VIRT >> 22;

constexpr uint32_t kNvramMemSize = 0x1f000000u; // reset code: 1/2/4/8 = 8/16/32/64 MB
constexpr uint32_t kNvramMac     = 0x1f008000u; // one byte per 8-byte location
constexpr uint32_t kIspBase      = 0x1c000000u; // 82380
constexpr uint32_t kIspInta      = 0x800u;
constexpr uint32_t kRtcBase      = 0x1e000000u; // MSM6242-type, one nibble register per 8 bytes
constexpr uint32_t kUartA        = 0x1e000600u; // 16450, registers at stride 8
constexpr uint32_t kPostReg      = 0x1e000e00u;

// 82380 interrupt controller: three 8259A-style banks, cascaded C -> B IR2 -> A IR2 -> CPU INT, level triggered.
constexpr uint32_t kIrqCount   = 24u;
constexpr uint32_t kCascade    = 2u;
constexpr uint32_t kBanks      = 3u;
constexpr uint16_t kCmdPort[kBanks]  = {0x060, 0x040, 0x140};
constexpr uint16_t kImrPort[kBanks]  = {0x260, 0x240, 0x340};
constexpr uint16_t kIcw2Port[kBanks] = {0x460, 0x440, 0x540};
// vector register offsets; slot 2 is IRQ1.5 ("ICW2 written")
constexpr int16_t kVectorPort[kIrqCount] = {
    0x070, 0x270, 0x470, 0x670, 0x078,    -1,    -1, 0x678,
    0x050, 0x250,    -1, 0x650, 0x058, 0x258, 0x458, 0x658,
    0x150, 0x350, 0x550, 0x750, 0x158, 0x358, 0x558, 0x758,
};

// 82380 counter 0 (499.2 kHz) drives IRQ8 through an edge-detect flip-flop, for timer events. Counter 3 runs
// free as the clock: its 16 bits wrap every 131 ms, the count is extended in software on every read.
constexpr uint32_t kPitCounter0 = 0x080u;
constexpr uint32_t kPitCounter3 = 0x088u;
constexpr uint32_t kPitControl  = 0x680u;
constexpr uint32_t kPitControl2 = 0x688u;
constexpr uint32_t kPitPort61   = 0x2c0u; // write only: D0 gates counter 2, D6 counter 3
constexpr uint32_t kPitIrq      = 8u;
constexpr uint64_t kPitClock    = 499200u;
// half a wrap at most, so that a wait cannot hide one from the extension
constexpr uint64_t kPitMinDelta = 0x10u, kPitMaxDelta = 0x7fffu;

constexpr uint32_t kUartIrq  = 19u;
constexpr uint32_t kUartThr  = 0u << 3, kUartDll = 0u << 3, kUartDlm = 1u << 3, kUartIer = 1u << 3;
constexpr uint32_t kUartLcr  = 3u << 3, kUartMcr = 4u << 3, kUartLsr = 5u << 3;
constexpr uint8_t  kUartLsrThre = 0x20u;

constexpr uint32_t kInsnLock   = 0x4c000001u; // core escape 1
constexpr uint32_t kInsnFnop   = 0xb0000000u; // shrd r0,r0,r0, in the FP half of a pair
constexpr uint32_t kInsnBreak  = 0x44010000u; // trap r0,r0,r1
constexpr int      kLockMax    = 32;          // instructions inside lock/unlock
constexpr uint32_t kSyscallNrReg = 28u;

// fault causes reported to the kernel
constexpr hal::Word kCauseFetch = PSR_IAT, kCauseData = PSR_DAT, kCauseFp = PSR_FT, kCauseInsn = PSR_IT;
constexpr hal::Word kCauseAlign = PSR_DAT | 1u, kCauseLock = PSR_DAT | 2u;
// no page of a task: a fault there is never resolved
constexpr uint32_t kNoUserAddr = I860_TRAP_PAGE;

struct AspaceRec {
    uint32_t pgd_pa = 0;
    uint32_t frames_pa = 0; // cached mappings by frame: 1024 tables of 1024 entries, see frame_entry()
};

const hal::KernelCallbacks* g_callbacks = nullptr;
hal::AspaceRegistry<AspaceRec> g_aspaces;
I860Frame* g_current_task = nullptr;
hal::AspaceId g_current_aspace = 0;
uint32_t* g_kernel_pgd = nullptr;
bool g_tlb_stale = false;
volatile uint32_t g_irq_seq = 0;

uint32_t g_io_delta = 0; // 0 on the firmware's identity mapping, then the kernel I/O window
uint8_t g_imr[kBanks] = {0xff & ~(1u << kCascade), 0xff & ~(1u << kCascade), 0xff};
hal::BootClock g_boot_clock;

hal::MemRegion g_mem_regions[8];
uint32_t g_mem_region_count = 0;
hal::BootModule g_boot_modules[hal::kMaxBootModules];
struct PdevDesc {
    uint32_t phys, size;
    hal::IrqId irq;
    uint32_t kind;
    const char* compat;
};
constexpr PdevDesc kPdevs[] = {
    {kRtcBase, 0x80u, 0u, 0u, "oki,msm6242"},
    {0x1c000a00u, 0x10u, 13u, abi::kPlatformMagicst2Scsi, "wdc,wd33c93"},
    {0x1c000000u, 0x800u, 0u, abi::kPlatformMagicst2Dma, "intel,82380-dma"},
    {0x18000000u, 0x80000u, 0u, abi::kPlatformMagicst2Dma, "samsung,magicst2-dma-sram"},
    {0x1c000c00u, 0x40u, 15u, abi::kPlatformMagicst2Fdc, "intel,82077"},
    {0x1c000e00u, 0x20u, 14u, abi::kPlatformMagicst2Lan, "intel,82596"},
    {0x00000000u, 0x00800000u, 17u, abi::kPlatformMagicst2Fb, "samsung,magicst2-fb"},
    {0x04000000u, 0x40u, 0u, abi::kPlatformMagicst2Fb, "brooktree,bt459"},
    {0x08000000u, 0x80u, 0u, abi::kPlatformMagicst2Fb, "ti,tms34020"},
    {0x1e000a00u, 0x10u, 18u, abi::kPlatformMagicst2Kbd, "intel,8042"},
};
hal::PlatformDevice g_platform_devs[sizeof(kPdevs) / sizeof(kPdevs[0])];
uint32_t g_platform_dev_count = 0;
uint32_t g_early_bump = 0;

inline uint8_t io_r8(uint32_t pa) { return *reinterpret_cast<const volatile uint8_t*>(pa + g_io_delta); }
inline void io_w8(uint32_t pa, uint8_t v) { *reinterpret_cast<volatile uint8_t*>(pa + g_io_delta) = v; }
inline uint32_t io_r32(uint32_t pa) { return *reinterpret_cast<const volatile uint32_t*>(pa + g_io_delta); }

inline uintptr_t id_to_virt(hal::PhysAddr pa) { return static_cast<uintptr_t>(pa); }
inline uint32_t* table_of(uint32_t entry) { return reinterpret_cast<uint32_t*>(entry & ~(kPageSize - 1u)); }

// =========================================================================
// Polled console on UART A, 9600 8N1 (the firmware leaves 7N1 for its host link)
// =========================================================================
void uart_init() {
    io_w8(kUartA + kUartIer, 0x00);
    io_w8(kUartA + kUartLcr, 0x83);
    io_w8(kUartA + kUartDll, 12);
    io_w8(kUartA + kUartDlm, 0);
    io_w8(kUartA + kUartLcr, 0x03);
    io_w8(kUartA + kUartMcr, 0x03);
}

void console_putc(char c) {
    while (!(io_r8(kUartA + kUartLsr) & kUartLsrThre)) {}
    io_w8(kUartA + kUartThr, static_cast<uint8_t>(c));
}

void console_write(const char* s, size_t len) {
    for (size_t i = 0; i < len; ++i) {
        if (s[i] == '\n') console_putc('\r');
        console_putc(s[i]);
    }
}

void print(const char* s) {
    size_t n = 0;
    while (s[n]) ++n;
    console_write(s, n);
}

void print_hex(uint32_t v) {
    static constexpr char hex[] = "0123456789abcdef";
    for (int s = 28; s >= 0; s -= 4) console_putc(hex[(v >> s) & 0xFu]);
}

[[noreturn]] void halt() {
    i860_st_c(psr, i860_ld_c(psr) & ~PSR_IM);
    for (;;) {}
}

[[noreturn]] void reboot() {
    i860_st_c(psr, i860_ld_c(psr) & ~PSR_IM);
    for (uint32_t bank = 0; bank < kBanks; ++bank) io_w8(kIspBase + kImrPort[bank], 0xff);
    i860_flush_dcache_all();
    (*reinterpret_cast<void (**)()>(I860_FW_RESTART))();
    for (;;) {}
}

[[noreturn]] void die(const char* what, const I860Frame* f, uint32_t info) {
    print("[i860] ");
    print(what);
    print(" ");
    print_hex(info);
    print("\nfir ");
    print_hex(f->fir);
    print(" psr ");
    print_hex(f->psr);
    print(" epsr ");
    print_hex(f->epsr);
    print(" fsr ");
    print_hex(f->fsr);
    for (uint32_t i = 0; i < 32; ++i) {
        print(i % 4 ? " " : "\n");
        print_hex(i ? f->gpr[i] : 0);
    }
    print("\n");
    halt();
}

// =========================================================================
// 82380 interrupt controller
// =========================================================================
void pic_write_imr(uint32_t bank) { io_w8(kIspBase + kImrPort[bank], g_imr[bank]); }

void pic_mask(uint32_t irq) {
    g_imr[irq >> 3] |= static_cast<uint8_t>(1u << (irq & 7));
    pic_write_imr(irq >> 3);
}

void pic_unmask(uint32_t irq) {
    g_imr[irq >> 3] &= static_cast<uint8_t>(~(1u << (irq & 7)));
    pic_write_imr(irq >> 3);
}

// Specific EOI for the level, then for the cascade lines above it.
void pic_eoi(uint32_t irq) {
    uint32_t bank = irq >> 3;
    io_w8(kIspBase + kCmdPort[bank], static_cast<uint8_t>(0x60 | (irq & 7)));
    while (bank-- > 0) io_w8(kIspBase + kCmdPort[bank], 0x60 | kCascade);
}

// The lowest priority level reads as 7 when no request is in service.
bool pic_spurious(uint32_t irq) {
    uint32_t bank = irq >> 3;
    if ((irq & 7) != 7) return false;
    if (io_r8(kIspBase + kCmdPort[bank]) & 0x80) return false; // ISR (OCW3 0x0b)
    while (bank-- > 0) io_w8(kIspBase + kCmdPort[bank], 0x20);
    return true;
}

void pic_init() {
    for (uint32_t bank = 0; bank < kBanks; ++bank) io_w8(kIspBase + kImrPort[bank], 0xff);
    for (uint32_t irq = 0; irq < kIrqCount; ++irq)
        if (kVectorPort[irq] >= 0) io_w8(kIspBase + static_cast<uint32_t>(kVectorPort[irq]), static_cast<uint8_t>(irq));
    for (uint32_t bank = 0; bank < kBanks; ++bank) {
        io_w8(kIspBase + kCmdPort[bank], 0x1a); // ICW1: level, single, no ICW4
        io_w8(kIspBase + kImrPort[bank], 0x08); // ICW2
        (void)io_r8(kIspBase + kIcw2Port[bank]); // clears the IRQ1.5 request
        io_w8(kIspBase + kCmdPort[bank], 0x0b); // OCW3: read ISR
        pic_write_imr(bank);
    }
}

bool irq_enable(hal::IrqId irq) {
    if (irq >= kIrqCount || irq == kCascade || irq == 8u + kCascade || kVectorPort[irq] < 0) return false;
    pic_unmask(irq);
    return true;
}

// =========================================================================
// 82380 timers
// =========================================================================
// Two byte reads and the extension: nothing may read the counter in between.
uint64_t timer_now() {
    static uint64_t total;
    static uint16_t last;
    const uint32_t psr = i860_ld_c(psr);
    i860_st_c(psr, psr & ~PSR_IM);
    io_w8(kIspBase + kPitControl2, 0x00); // latch counter 3
    uint32_t count = io_r8(kIspBase + kPitCounter3);
    count |= static_cast<uint32_t>(io_r8(kIspBase + kPitCounter3)) << 8;
    const uint16_t now = static_cast<uint16_t>(-count);
    total += static_cast<uint16_t>(now - last);
    last = now;
    const uint64_t t = total;
    i860_st_c(psr, psr);
    return t;
}

void timer_set_next(uint64_t deadline_ticks) {
    const uint64_t now = timer_now();
    uint64_t delta = deadline_ticks > now ? deadline_ticks - now : kPitMinDelta;
    if (delta < kPitMinDelta) delta = kPitMinDelta;
    if (delta > kPitMaxDelta) delta = kPitMaxDelta;
    io_w8(kIspBase + kPitCounter0, static_cast<uint8_t>(delta));
    io_w8(kIspBase + kPitCounter0, static_cast<uint8_t>(delta >> 8));
}

void timer_init() {
    io_w8(kIspBase + kPitControl2, 0x34); // counter 3: LSB/MSB, mode 2
    io_w8(kIspBase + kPitCounter3, 0);    // the full 16 bits
    io_w8(kIspBase + kPitCounter3, 0);
    io_w8(kIspBase + kPitPort61, 0x40);   // gate it, leave the speaker off
    // counter 0, mode 4: a pulse, so every expiry gives the edge that IRQ8 detects
    io_w8(kIspBase + kPitControl, 0x38);
    pic_unmask(kPitIrq);
}

// =========================================================================
// MSM6242-type RTC
// =========================================================================
inline uint8_t rtc_r(uint32_t reg) { return io_r8(kRtcBase + reg * 8u) & 0x0fu; }
inline void rtc_w(uint32_t reg, uint8_t v) { io_w8(kRtcBase + reg * 8u, v); }

uint64_t rtc_read_chip() {
    constexpr uint32_t kCd = 13u, kCf = 15u;
    constexpr uint8_t kHold = 1u, kBusy = 2u, k24h = 4u;
    bool held = false;
    for (int tries = 0; tries < 100 && !held; ++tries) {
        rtc_w(kCd, rtc_r(kCd) | kHold);
        held = !(rtc_r(kCd) & kBusy);
        if (!held) rtc_w(kCd, rtc_r(kCd) & ~kHold);
    }
    if (!held) return 0;
    const uint32_t sec = rtc_r(0) + rtc_r(1) * 10u, min = rtc_r(2) + rtc_r(3) * 10u;
    const uint8_t h10 = rtc_r(5);
    uint32_t hour = rtc_r(4) + (h10 & 3u) * 10u;
    if (!(rtc_r(kCf) & k24h)) hour = hour % 12u + ((h10 & 4u) ? 12u : 0u);
    const uint32_t day = rtc_r(6) + rtc_r(7) * 10u, mon = rtc_r(8) + rtc_r(9) * 10u;
    uint32_t year = rtc_r(10) + rtc_r(11) * 10u;
    rtc_w(kCd, rtc_r(kCd) & ~kHold);
    year += year < 70u ? 2000u : 1900u;
    if (mon < 1u || mon > 12u || day < 1u || day > 31u || hour > 23u || min > 59u || sec > 59u) return 0;
    return hal::civil_to_unix(year, mon, day, hour, min, sec);
}

uint64_t rtc_read_epoch() { return g_boot_clock.now(rtc_read_chip, timer_now(), kPitClock); }

// =========================================================================
// MMU: two levels, 4 KiB pages. DRAM is identity mapped, the on-board I/O sits in a window below it.
// =========================================================================
uint32_t early_page() {
    const uint32_t pa = g_early_bump;
    g_early_bump += kPageSize;
    auto* p = reinterpret_cast<uint32_t*>(pa);
    for (uint32_t i = 0; i < kPageSize / 4u; ++i) p[i] = 0;
    return pa;
}

void kernel_map(uint32_t va, uint32_t pa, uint32_t size, uint32_t flags) {
    for (uint32_t off = 0; off < size; off += kPageSize) {
        uint32_t& pde = g_kernel_pgd[(va + off) >> 22];
        if (!pde) pde = early_page() | PTE_P | PTE_W | PTE_A | PTE_D;
        table_of(pde)[((va + off) >> 12) & 0x3ffu] = (pa + off) | flags;
    }
}

void add_bank(uint32_t base, uint32_t size) {
    kernel_map(base, base, size, PTE_P | PTE_W | PTE_A | PTE_D);
    g_mem_regions[g_mem_region_count++] = hal::MemRegion{base, size, hal::kMemUsable, 0};
}

// Takes [from, to) out of the usable regions.
void reserve_range(uint32_t from, uint64_t to) {
    const uint32_t count = g_mem_region_count;
    for (uint32_t i = 0; i < count; ++i) {
        hal::MemRegion& r = g_mem_regions[i];
        const uint64_t end = r.base + r.size;
        if (to <= r.base || from >= end) continue;
        if (from <= r.base) {
            const uint64_t cut = to < end ? to : end;
            r.size = end - cut;
            r.base = cut;
        } else {
            r.size = from - r.base;
            // the part above the range stays usable; the banks leave room for it
            if (to < end && g_mem_region_count < sizeof(g_mem_regions) / sizeof(g_mem_regions[0]))
                g_mem_regions[g_mem_region_count++] = hal::MemRegion{static_cast<hal::PhysAddr>(to), end - to, hal::kMemUsable, 0};
        }
    }
}

void memory_init() {
    g_early_bump = (reinterpret_cast<uint32_t>(_kernel_end) + kPageSize - 1u) & ~(kPageSize - 1u);
    g_kernel_pgd = reinterpret_cast<uint32_t*>(early_page());

    constexpr uint32_t k8M = 8u << 20;
    switch (io_r8(kNvramMemSize) & 0x0fu) {
    case 2:
        add_bank(0xff000000u, 2u * k8M);
        break;
    case 4:
        // large modules in bank H only: A23 = 1
        for (uint32_t i = 0; i < 4u; ++i) add_bank(0xfc800000u + i * 2u * k8M, k8M);
        break;
    case 8:
        add_bank(0xfc000000u, 4u * k8M);
        add_bank(0xfe000000u, 4u * k8M);
        break;
    default:
        add_bank(0xff800000u, k8M);
        break;
    }
    constexpr uint32_t kIo = PTE_P | PTE_W | PTE_CD | PTE_A | PTE_D;
    kernel_map(0x1c000000u - I860_IO_PHYS + I860_IO_VIRT, 0x1c000000u, 0x1000u, kIo);  // 82380, SCSI, FDC, LAN
    kernel_map(0x1e000000u - I860_IO_PHYS + I860_IO_VIRT, 0x1e000000u, 0x1000u, kIo);  // RTC, UARTs, keyboard, POST
    kernel_map(0x1f000000u - I860_IO_PHYS + I860_IO_VIRT, 0x1f000000u, 0x10000u, kIo); // NVRAM

    // The kernel with its early pages, and the firmware up to the trap page: kept for the restart through it.
    reserve_range(reinterpret_cast<uint32_t>(_kernel_start), g_early_bump);
    reserve_range(I860_FW_START, 1ull << 32);

    // The tables were written through the uncached firmware mapping; its own cached data goes back first.
    i860_flush_dcache_all();
    i860_set_pgd(g_kernel_pgd);
    g_io_delta = I860_IO_VIRT - I860_IO_PHYS;
}

void register_callbacks(const hal::KernelCallbacks* cb) {
    g_callbacks = cb;
    g_aspaces.init(cb, id_to_virt, 0u);
}

uint32_t alloc_table() {
    if (!g_callbacks || !g_callbacks->alloc_pt_page) return 0;
    const uint32_t pa = static_cast<uint32_t>(g_callbacks->alloc_pt_page());
    if (!pa) return 0;
    auto* p = reinterpret_cast<uint32_t*>(pa);
    for (uint32_t i = 0; i < kPageSize / 4u; ++i) p[i] = 0;
    return pa;
}

hal::AspaceId aspace_create() {
    const hal::AspaceId id = g_aspaces.alloc();
    if (id == hal::kInvalidAspace) return hal::kInvalidAspace;
    const uint32_t pgd_pa = alloc_table();
    if (!pgd_pa) {
        g_aspaces.release(id);
        return hal::kInvalidAspace;
    }
    auto* pgd = reinterpret_cast<uint32_t*>(pgd_pa);
    for (uint32_t i = kKernPdeFirst; i < 1024u; ++i) pgd[i] = g_kernel_pgd[i];
    g_aspaces.get(id)->pgd_pa = pgd_pa;
    return id;
}

void aspace_switch(hal::AspaceId id) { g_current_aspace = id; }

void aspace_destroy(hal::AspaceId id) {
    AspaceRec* rec = g_aspaces.get(id);
    if (!rec) return;
    if (g_current_aspace == id) g_current_aspace = 0;
    auto* pgd = reinterpret_cast<uint32_t*>(rec->pgd_pa);
    if (i860_current_pgd == pgd) i860_set_pgd(g_kernel_pgd);
    if (pgd && g_callbacks && g_callbacks->free_pt_page) {
        for (uint32_t i = kUserPdeFirst; i < kUserPdeEnd; ++i)
            if (pgd[i] & PTE_P) g_callbacks->free_pt_page(pgd[i] & ~(kPageSize - 1u));
        g_callbacks->free_pt_page(rec->pgd_pa);
        if (auto* frames = reinterpret_cast<uint32_t*>(rec->frames_pa)) {
            for (uint32_t i = 0; i < 1024u; ++i)
                if (frames[i]) g_callbacks->free_pt_page(frames[i]);
            g_callbacks->free_pt_page(rec->frames_pa);
        }
    }
    rec->pgd_pa = rec->frames_pa = 0;
    g_aspaces.release(id);
}

bool user_va(uint32_t v) { return v >= kUserVirtBase && v - kUserVirtBase < kUserVirtSize; }

// The data cache has virtual tags: a frame mapped at two addresses of one address space would be cached twice.
// Per frame: the page of its first mapping and the number of mappings (kFrameCount saturates and then stays).
constexpr uint32_t kFrameCount = kPageSize - 1u;

uint32_t* frame_entry(AspaceRec& rec, uint32_t pa, bool create) {
    if (!rec.frames_pa && (!create || !(rec.frames_pa = alloc_table()))) return nullptr;
    uint32_t& leaf = reinterpret_cast<uint32_t*>(rec.frames_pa)[pa >> 22];
    if (!leaf && (!create || !(leaf = alloc_table()))) return nullptr;
    return &reinterpret_cast<uint32_t*>(leaf)[(pa >> 12) & 0x3ffu];
}

uint32_t* pte_of(const AspaceRec& rec, uint32_t va) {
    const uint32_t pde = reinterpret_cast<const uint32_t*>(rec.pgd_pa)[va >> 22];
    return (pde & PTE_P) ? &table_of(pde)[(va >> 12) & 0x3ffu] : nullptr;
}

bool tracked(uint32_t pte) { return (pte & PTE_P) && (!(pte & PTE_CD) || (pte & PTE_ALIAS)); }

void frame_unmapped(AspaceRec& rec, uint32_t pa) {
    uint32_t* e = frame_entry(rec, pa, false);
    if (!e || !(*e & kFrameCount) || (*e & kFrameCount) == kFrameCount) return;
    *e = (*e & kFrameCount) == 1u ? 0u : *e - 1u;
}

// Returns the PTE bits of the new mapping at va; the first mapping loses its cached state with the second one.
bool frame_mapped(AspaceRec& rec, uint32_t pa, uint32_t va, uint32_t* bits) {
    uint32_t* e = frame_entry(rec, pa, true);
    if (!e) return false;
    if (!(*e & kFrameCount)) {
        *e = (va & ~kFrameCount) | 1u;
        *bits = 0;
        return true;
    }
    if ((*e & kFrameCount) != kFrameCount) ++*e;
    uint32_t* first = pte_of(rec, *e & ~kFrameCount);
    if (first && tracked(*first) && !(*first & PTE_CD) && ((*first ^ pa) & ~(kPageSize - 1u)) == 0u) {
        i860_flush_dcache_all();
        *first |= PTE_CD | PTE_ALIAS;
    }
    *bits = PTE_CD | PTE_ALIAS;
    return true;
}

bool aspace_map_page(hal::AspaceId id, hal::VirtAddr va, hal::PhysAddr pa, uint32_t flags) {
    AspaceRec* rec = g_aspaces.get(id);
    if (!rec || !rec->pgd_pa || !user_va(va)) return false;
    auto* pgd = reinterpret_cast<uint32_t*>(rec->pgd_pa);
    uint32_t& pde = pgd[va >> 22];
    if (!(pde & PTE_P)) {
        if (flags == 0u) return true;
        const uint32_t table = alloc_table();
        if (!table) return false;
        pde = table | PTE_P | PTE_W | PTE_U | PTE_A | PTE_D;
    }
    uint32_t& pte = table_of(pde)[(va >> 12) & 0x3ffu];
    if (tracked(pte)) frame_unmapped(*rec, pte);
    if (flags == 0u) {
        pte = 0;
    } else {
        // A and D are preset: the CPU traps to have D set
        uint32_t e = (static_cast<uint32_t>(pa) & ~(kPageSize - 1u)) | PTE_P | PTE_U | PTE_A;
        if (flags & hal::kMapWrite) e |= PTE_W | PTE_D;
        uint32_t alias = 0;
        pte = 0;
        if (flags & hal::kMapDevice) e |= PTE_CD;
        else if (!frame_mapped(*rec, static_cast<uint32_t>(pa), static_cast<uint32_t>(va), &alias)) return false;
        pte = e | alias;
    }
    g_tlb_stale = true;
    return true;
}

bool aspace_query_page(hal::AspaceId id, hal::VirtAddr va, hal::PhysAddr* out_pa, uint32_t* out_flags) {
    const AspaceRec* rec = g_aspaces.get(id);
    if (!rec || !rec->pgd_pa || !user_va(va)) return false;
    const uint32_t pde = reinterpret_cast<const uint32_t*>(rec->pgd_pa)[va >> 22];
    if (!(pde & PTE_P)) return false;
    const uint32_t pte = table_of(pde)[(va >> 12) & 0x3ffu];
    if (!(pte & PTE_P)) return false;
    if (out_pa) *out_pa = pte & ~(kPageSize - 1u);
    if (out_flags) {
        uint32_t fl = hal::kMapRead | hal::kMapExec;
        if (pte & PTE_W) fl |= hal::kMapWrite;
        if ((pte & PTE_CD) && !(pte & PTE_ALIAS)) fl |= hal::kMapDevice;
        *out_flags = fl;
    }
    return true;
}

void phys_write(hal::PhysAddr dst, const void* src, size_t len) { hal::phys_write_bytes(dst, src, len, id_to_virt); }
void phys_zero(hal::PhysAddr dst, size_t len) { hal::phys_zero_bytes(dst, len, id_to_virt); }

// Fetches read memory, and the instruction cache goes with the TLB: both happen on the way back to the task.
void icache_sync(hal::PhysAddr, size_t) { g_tlb_stale = true; }
void cache_clean(hal::PhysAddr, size_t) { i860_flush_dcache_all(); }

bool translate_user(hal::VirtAddr va, bool write, hal::PhysAddr* out_pa) {
    hal::PhysAddr pa = 0;
    uint32_t fl = 0;
    if (!aspace_query_page(g_current_aspace, va, &pa, &fl)) return false;
    if ((fl & hal::kMapDevice) != 0) return false;
    if (write && !(fl & hal::kMapWrite)) return false;
    *out_pa = pa;
    return true;
}

bool copy_from_user(void* dst, hal::VirtAddr src, size_t len) {
    return hal::user_range_valid(src, len, kUserVirtBase, kUserVirtSize) &&
           hal::copy_from_user_pages<kPageSize>(dst, src, len, translate_user, id_to_virt);
}

bool copy_to_user(hal::VirtAddr dst, const void* src, size_t len) {
    return hal::user_range_valid(dst, len, kUserVirtBase, kUserVirtSize) &&
           hal::copy_to_user_pages<kPageSize>(dst, src, len, translate_user, id_to_virt);
}

// =========================================================================
// Task contexts
// =========================================================================
I860Frame* frame_of(hal::TaskContext* ctx) { return reinterpret_cast<I860Frame*>(ctx); }
const I860Frame* frame_of(const hal::TaskContext* ctx) { return reinterpret_cast<const I860Frame*>(ctx); }

void task_init_context(hal::TaskContext* ctx, hal::VirtAddr entry, hal::VirtAddr user_sp, hal::Word arg0) {
    I860Frame* f = frame_of(ctx);
    for (size_t i = 0; i < sizeof(*f); ++i) reinterpret_cast<uint8_t*>(f)[i] = 0;
    f->gpr[2] = (user_sp - 16u) & ~15u;
    f->gpr[16] = arg0;
    f->fir = entry;
    // the state the trap return sets: user mode, interrupts on
    f->psr = PSR_PU | PSR_PIM;
    // FP traps on: the cases the hardware leaves to software get their IEEE result in fpemu.cc
    f->fsr = FSR_FTE;
    ctx->fpu_valid = 0;
    ctx->step = false;
    ctx->tls = 0;
}

hal::Word ctx_get_retval(const hal::TaskContext* ctx) { return frame_of(ctx)->gpr[16]; }
void ctx_set_retval(hal::TaskContext* ctx, hal::Word value) { frame_of(ctx)->gpr[16] = value; }

// r30 is the thread pointer of the ABI, fixed in the compiler
void ctx_set_tls(hal::TaskContext* ctx, hal::Word tp) {
    ctx->tls = tp;
    frame_of(ctx)->gpr[30] = tp;
}
hal::Word ctx_get_tls(const hal::TaskContext* ctx) { return frame_of(ctx)->gpr[30]; }

#define GP(n) {"r" #n, offsetof(I860Frame, gpr[n]), 4, hal::RegRole::kGp}
#define FP(n) {"f" #n, offsetof(I860Frame, fpr[n]), 4, hal::RegRole::kGp}
constexpr hal::RegDesc kRegs[] = {
    {"fir", offsetof(I860Frame, fir), 4, hal::RegRole::kPc},
    {"sp", offsetof(I860Frame, gpr[2]), 4, hal::RegRole::kSp},
    {"fp", offsetof(I860Frame, gpr[3]), 4, hal::RegRole::kFp},
    {"r1", offsetof(I860Frame, gpr[1]), 4, hal::RegRole::kRa},
    {"psr", offsetof(I860Frame, psr), 4, hal::RegRole::kStatus, PSR_USER},
    GP(4), GP(5), GP(6), GP(7), GP(8), GP(9), GP(10), GP(11), GP(12), GP(13), GP(14), GP(15), GP(16), GP(17),
    GP(18), GP(19), GP(20), GP(21), GP(22), GP(23), GP(24), GP(25), GP(26), GP(27), GP(28), GP(29), GP(30), GP(31),
    {"epsr", offsetof(I860Frame, epsr), 4, hal::RegRole::kStatus, 0},
    {"fsr", offsetof(I860Frame, fsr), 4, hal::RegRole::kStatus, FSR_FZ | FSR_RM},
    FP(2), FP(3), FP(4), FP(5), FP(6), FP(7), FP(8), FP(9), FP(10), FP(11), FP(12), FP(13), FP(14), FP(15), FP(16),
    FP(17), FP(18), FP(19), FP(20), FP(21), FP(22), FP(23), FP(24), FP(25), FP(26), FP(27), FP(28), FP(29), FP(30),
    FP(31),
};
#undef GP
#undef FP

bool ctx_reg(const hal::TaskContext* ctx, uint32_t idx, hal::CtxReg& out) {
    return hal::ctx_reg_from_table(kRegs, sizeof(kRegs) / sizeof(kRegs[0]), ctx, idx, out);
}

bool ctx_set_reg(hal::TaskContext* ctx, uint32_t idx, hal::Word value) {
    return hal::ctx_set_reg_from_table(kRegs, sizeof(kRegs) / sizeof(kRegs[0]), ctx, idx, value);
}

void task_grant_io(hal::TaskContext*) {}

void task_set_current(hal::TaskContext* ctx, hal::AspaceId aspace) {
    g_current_task = ctx ? frame_of(ctx) : nullptr;
    if (aspace != hal::kInvalidAspace) aspace_switch(aspace);
}

// The frame the trap return runs: the next trap from user mode saves into it again. The data cache has virtual
// tags and no address space IDs, and the kernel reaches the pages of tasks through its own mapping: what it
// wrote there goes to memory, and no line of it stays, before the task runs.
I860Frame* user_return() {
    I860Frame* f = g_current_task;
    if (!f) {
        print("[i860] no task to return to\n");
        halt();
    }
    *reinterpret_cast<volatile uint32_t*>(I860_TRAP_PAGE + kPageSize + SCR_KSP) = reinterpret_cast<uint32_t>(f) + FR_SIZE;
    const AspaceRec* rec = g_aspaces.get(g_current_aspace);
    uint32_t* pgd = rec && rec->pgd_pa ? reinterpret_cast<uint32_t*>(rec->pgd_pa) : g_kernel_pgd;
    i860_flush_dcache_all();
    if (pgd != i860_current_pgd || g_tlb_stale) {
        g_tlb_stale = false;
        i860_set_pgd(pgd);
    }
    return f;
}

[[noreturn]] void task_run_current() { i860_enter_frame(user_return()); }

// The i860 has no halt: spin with interrupts on until one was taken.
void wait_for_interrupt() {
    const uint32_t seq = g_irq_seq;
    const uint32_t psr = i860_ld_c(psr);
    i860_st_c(psr, psr | PSR_IM);
    while (g_irq_seq == seq) {}
    i860_st_c(psr, psr & ~PSR_IM);
}

// =========================================================================
// Traps. The CPU has a single trap vector; the cause is in the saved psr. The i860 reports no fault
// address, so data access traps decode the faulting load or store.
// =========================================================================
inline bool user_mode(const I860Frame* f) { return (f->psr & PSR_PU) != 0; }
inline uint32_t reg(const I860Frame* f, uint32_t n) { return n ? f->gpr[n] : 0; }

// Effective address and direction of the faulting load/store. An FP access has
// already updated its autoincrement base, undo that for the rerun: SVR4 d0401e08.
bool decode_access(I860Frame* f, uint32_t insn, uint32_t* addr, uint32_t* size, bool* write) {
    const uint32_t op = insn >> 26, src1 = (insn >> 11) & 31u, src2 = (insn >> 21) & 31u;
    const bool imm = insn & 0x04000000u;
    bool inc = false;
    int32_t off = static_cast<int16_t>(insn);
    static constexpr uint8_t fsizes[4] = {8, 4, 16, 4};

    switch (op) {
    case 0x00: case 0x01: case 0x04: case 0x05: // ld.{b,s,l}
        *size = (op & 4u) ? ((insn & 1u) ? 4u : 2u) : 1u;
        *write = false;
        break;
    case 0x03: case 0x07: // st.{b,s,l}
        *size = (op & 4u) ? ((insn & 1u) ? 4u : 2u) : 1u;
        off = static_cast<int16_t>(((insn >> 5) & 0xf800u) | (insn & 0x7ffu));
        *write = true;
        break;
    case 0x08: case 0x09: case 0x18: case 0x19: // fld, pfld
        *size = fsizes[(insn >> 1) & 3u];
        *write = false;
        inc = insn & 1u;
        break;
    case 0x0a: case 0x0b: // fst
        *size = fsizes[(insn >> 1) & 3u];
        *write = true;
        inc = insn & 1u;
        break;
    case 0x0f: // pst.d
        *size = 8;
        *write = true;
        inc = insn & 1u;
        break;
    case 0x0d: // flush
        *size = 32;
        *write = false;
        break;
    default:
        return false;
    }

    if (imm || op == 0x03 || op == 0x07 || op == 0x0f || op == 0x0d) off &= ~static_cast<int32_t>(*size - 1u);
    else off = static_cast<int32_t>(reg(f, src1));
    if (inc && src2) f->gpr[src2] -= static_cast<uint32_t>(off);
    *addr = static_cast<uint32_t>(off) + reg(f, src2);
    return true;
}

bool get_insn(const I860Frame* f, uint32_t pc, uint32_t* insn) {
    if (user_mode(f)) return copy_from_user(insn, pc, 4u);
    if (pc < I860_LOWMEM_BASE || (pc & 3u)) return false;
    *insn = *reinterpret_cast<const uint32_t*>(pc);
    return true;
}

bool delayed_branch(uint32_t insn) {
    switch (insn >> 26) {
    case 0x10: case 0x1a: case 0x1b: case 0x1d: case 0x1f: case 0x2d:
        return true;
    case 0x13: // core escape
        return (insn & 0x1fu) == 2u; // calli
    }
    return false;
}

// A faulting instruction in a branch delay slot leaves fir at the slot; resume at the branch so that it is
// taken again. bla must also have its increment undone. Dual mode as SVR4 fixes() d042eb84: run the core half
// of the branch alone, with DS set, to get the slot as a pair again.
bool fixup_delay_slot(I860Frame* f) {
    uint32_t pc = f->fir - 4u, psr = f->psr, insn;

    if (!get_insn(f, pc, &insn) || !delayed_branch(insn)) return true;

    if (psr & PSR_DS) {
        uint32_t fp;
        // DS would not survive that: rerun the branch's pair, KNF is then taken
        if ((psr & PSR_KNF) && (!get_insn(f, f->fir, &fp) || (fp & ~0x200u) != kInsnFnop)) return false;
        psr = ((psr & PSR_DIM) ? psr & ~PSR_DS : psr | PSR_DIM | PSR_DS) | PSR_KNF;
        pc -= 4u;
    } else if (psr & PSR_DIM) {
        psr = (psr & ~PSR_DIM) | PSR_DS;
    }

    if (insn >> 26 == 0x2d) { // bla
        const uint32_t src1 = (insn >> 11) & 31u, src2 = (insn >> 21) & 31u;
        if (src2) f->gpr[src2] -= reg(f, src1);
    }
    f->fir = pc;
    f->psr = psr;
    return true;
}

// A trap inside a lock/unlock sequence (EPSR.IL) broke the bus lock: resume at the lock instruction so that
// the sequence runs again as a whole, e.g. the load and store of a compare-and-swap.
bool lock_restart(I860Frame* f) {
    uint32_t pc = f->fir, insn;
    const bool dim = f->psr & PSR_DIM;

    if (!(f->epsr & EPSR_IL) || (f->psr & PSR_DS)) return false;
    if (dim) pc += 4u;
    // the sequence, its lock and unlock and the access after the unlock
    for (int i = 0; i < kLockMax + 3; i++, pc -= 4u) {
        if (!get_insn(f, pc, &insn)) break;
        if (insn == kInsnLock) {
            if (dim) {
                // only the core half of its pair runs again
                if (!(pc & 4u)) return false;
                f->psr = (f->psr & ~(PSR_DIM | PSR_KNF)) | PSR_DS;
            }
            f->fir = pc;
            return true;
        }
        // FP halves after it would run a second time
        if (dim && !(pc & 4u) && (insn & ~0x200u) != kInsnFnop) return false;
    }
    return false;
}

// Past the trap in dual mode: fir, and the mode from the state and the D bit.
void syscall_dim(I860Frame* f) {
    uint32_t psr = f->psr, fp;
    const bool next = !(psr & PSR_DIM) != !(psr & PSR_DS);
    bool ds = false;

    if (psr & PSR_DIM) {
        f->fir += 4u;
        ds = get_insn(f, f->orig_fir, &fp) && !!(fp & 0x200u) != next;
    }
    psr &= ~(PSR_DIM | PSR_DS);
    f->psr = psr | (next ? PSR_DIM : 0u) | (ds ? PSR_DS : 0u);
}

void user_fault(I860Frame* f, hal::Word cause, uint32_t addr) {
    if (!g_callbacks || !g_callbacks->on_user_fault) die("user fault without a kernel", f, addr);
    g_callbacks->on_user_fault(cause, f->fir, addr);
}

// System call: "trap r0,r0,r0", number in r28, arguments in r16-r18, result in r16.
void trap_insn(I860Frame* f) {
    uint32_t insn = 0;
    if (!user_mode(f)) {
        get_insn(f, f->fir, &insn);
        die("kernel trap instruction", f, insn);
    }
    // IT with EPSR.IL: a lock sequence ran past its 32 instructions
    if (f->epsr & EPSR_IL) return user_fault(f, kCauseLock, kNoUserAddr);
    if (get_insn(f, f->fir, &insn) && insn == kInsnBreak && g_callbacks->on_debug_trap &&
        g_callbacks->on_debug_trap(hal::DebugTrap::kBreakpoint))
        return;
    if (insn != 0x44000000u) return user_fault(f, kCauseInsn, kNoUserAddr);

    f->orig_psr = f->psr;
    f->orig_fir = f->fir;
    f->fir += 4u;
    if (f->psr & (PSR_DIM | PSR_DS)) syscall_dim(f);
    const intptr_t res = g_callbacks->on_syscall(f->gpr[kSyscallNrReg], f->gpr[16], f->gpr[17], f->gpr[18]);
    if (g_current_task == f) f->gpr[16] = static_cast<uint32_t>(res);
}

// A source exception, or only a result exception that is already handled. A compare in the delay slot of bc.t
// or bnc.t would change the CC that the branch tests when rerun: it was taken, so go to its target.
void fp_trap(I860Frame* f) {
    const uint32_t fir = f->fir;
    uint32_t insn, prev = 0;

    if (!user_mode(f)) die("kernel floating point trap", f, f->fsr);
    if (!(f->fsr & FSR_SE)) {
        // the result exception was handled on entry, the trap may be in a slot
        (void)fixup_delay_slot(f);
        return;
    }
    if (!get_insn(f, fir, &insn)) return user_fault(f, kCauseFp, kNoUserAddr);
    if (insn >> 26 != 0x12u) {
        f->fsr &= ~FSR_SE; // stale
        return;
    }
    if (i860_fp_source(f, insn)) return user_fault(f, kCauseFp, kNoUserAddr);
    const uint32_t op = insn & 0x7fu;
    f->fsr &= ~FSR_SE;
    (void)get_insn(f, fir - 4u, &prev);
    if ((op == 0x34u || op == 0x35u) && (prev >> 26 == 0x1du || prev >> 26 == 0x1fu)) {
        f->fir = fir + static_cast<uint32_t>((static_cast<int32_t>(prev << 6) >> 6) << 2);
    } else {
        f->psr |= PSR_KNF;
        fixup_delay_slot(f);
    }
}

void access_trap(I860Frame* f, bool fetch) {
    const uint32_t fault_pc_fir = f->fir;
    uint32_t fault_pc = fault_pc_fir, addr = fault_pc_fir, size = 4, insn;
    bool write = false;
    const bool dim = f->psr & PSR_DIM;
    const bool user = user_mode(f);
    const bool restart = user && lock_restart(f);

    // no lock to go back to: continuing would silently lose atomicity
    if (user && (f->epsr & EPSR_IL) && !restart) return user_fault(f, kCauseLock, kNoUserAddr);
    if (!fetch) {
        // in the core half; the FP half is done, as SVR4 d042ec08
        if (dim) {
            fault_pc += 4u;
            if (!restart && !(f->psr & (PSR_IT | PSR_IN | PSR_IAT | PSR_FT))) f->psr |= PSR_KNF;
        }
        if (!get_insn(f, fault_pc, &insn) || !decode_access(f, insn, &addr, &size, &write)) {
            if (!user) die("data access trap at unknown instruction", f, 0);
            return user_fault(f, kCauseInsn, kNoUserAddr);
        }
        if (!user) die(write ? "kernel write fault" : "kernel read fault", f, addr);
        if (addr & (size - 1u)) {
            if (!restart) fixup_delay_slot(f);
            return user_fault(f, kCauseAlign, kNoUserAddr);
        }
    } else if (!user) {
        die("kernel fetch fault", f, addr);
    }
    // also for a fetch: the page of the slot may be the one that faulted
    if (!restart && !fixup_delay_slot(f)) return user_fault(f, kCauseInsn, kNoUserAddr);
    user_fault(f, fetch ? kCauseFetch : kCauseData, addr);
}

void interrupt(I860Frame* f) {
    g_irq_seq = g_irq_seq + 1u;
    // in case hardware interrupts on a slot; SVR4 fixes up after every user trap
    fixup_delay_slot(f);

    const uint32_t irq = io_r32(kIspBase + kIspInta) & 0xffu;
    if (irq >= kIrqCount || pic_spurious(irq)) return;
    pic_mask(irq);
    pic_eoi(irq);
    if (irq == kPitIrq) {
        pic_unmask(irq);
        if (g_callbacks && g_callbacks->on_timer_tick) g_callbacks->on_timer_tick();
    } else if (g_callbacks && g_callbacks->on_irq) {
        // stays masked until the kernel enables it again, after its owner serviced the device
        g_callbacks->on_irq(irq);
    }
}

uint32_t pci_read32(uint8_t, uint8_t, uint8_t, uint16_t) { return 0xFFFFFFFFu; }
void pci_write32(uint8_t, uint8_t, uint8_t, uint16_t, uint32_t) {}
hal::CpuId current_cpu_id() { return 0; }
const char* cpu_start(hal::CpuId, void (*)(hal::CpuId)) { return "unsupported"; }
void ipi_send(hal::CpuId) {}
void cpu_idle() {}

void add_platform_devs() {
    for (const PdevDesc& d : kPdevs) {
        hal::PlatformDevice& dev = g_platform_devs[g_platform_dev_count++];
        dev = hal::PlatformDevice{};
        dev.phys = d.phys;
        dev.size = d.size;
        dev.irq = d.irq;
        dev.kind = d.kind;
        for (size_t i = 0; d.compat[i] && i + 1u < sizeof(dev.compat); ++i) dev.compat[i] = d.compat[i];
        if (d.kind == abi::kPlatformMagicst2Lan)
            for (uint32_t i = 0; i < sizeof(dev.mac); ++i) dev.mac[i] = io_r8(kNvramMac + i * 8u);
    }
}

} // namespace

extern "C" {

// Several trap bits can be set at once. The interrupt line is level triggered, so a pending IN traps again
// after the other cause is handled. Returns the frame to resume.
I860Frame* i860_trap_dispatch(I860Frame* f) {
    const uint32_t psr = f->psr;
    const bool user = user_mode(f);

    // a watchpoint is for user code: the frame keeps the bits for the return
    if (psr & (PSR_BR | PSR_BW)) i860_st_c(psr, i860_ld_c(psr) & ~(PSR_BR | PSR_BW));
    // the saved epsr keeps IL for the handlers; clear the live bit
    if (f->epsr & EPSR_IL) i860_st_c(epsr, i860_ld_c(epsr) & ~EPSR_IL);
    // what the task wrote reaches memory before the kernel reads its pages through its own mapping
    if (user) i860_flush_dcache_all();

    // before any other cause: it stays pending and its status is popped
    if (user && i860_fp_result_pending(f->fsr)) i860_fp_result(f);

    if (psr & PSR_IT) trap_insn(f);
    else if (psr & PSR_IAT) access_trap(f, true);
    else if (psr & PSR_DAT) access_trap(f, false);
    else if (psr & PSR_FT) fp_trap(f); else if (psr & PSR_IN) interrupt(f);
    else die("trap without cause", f, psr);

    return user ? user_return() : f;
}

[[noreturn]] void hal_main() {
    // the trap vector first, before anything can fault; the firmware's mapping of it is uncached
    const size_t vec_len = static_cast<size_t>(i860_trap_vector_end - i860_trap_vector);
    for (size_t i = 0; i < vec_len && i < I860_TRAP_VECTOR_MAX; ++i)
        reinterpret_cast<volatile char*>(I860_TRAP_VECTOR)[i] = i860_trap_vector[i];

    uart_init();
    memory_init();
    pic_init();
    timer_init();

    add_platform_devs();

    const uint32_t mod_count = hal::fill_boot_modules(g_boot_modules);

    const hal::HalOps ops{
        .console_putc = console_putc,
        .console_write = console_write,
        .console_write_screen = nullptr,
        .timer_now = timer_now,
        .clock_source = []() -> const char* { return "82380-counter3"; },
        .timer_set_next = timer_set_next,
        .rtc_read_epoch = rtc_read_epoch,
        .register_callbacks = register_callbacks,
        .irq_enable = irq_enable,
        .aspace_create = aspace_create,
        .aspace_destroy = aspace_destroy,
        .aspace_map_page = aspace_map_page,
        .aspace_switch = aspace_switch,
        .phys_write = phys_write,
        .phys_zero = phys_zero,
        .icache_sync = icache_sync,
        .cache_clean = cache_clean,
        .copy_from_user = copy_from_user,
        .copy_to_user = copy_to_user,
        .task_init_context = task_init_context,
        .ctx_get_retval = ctx_get_retval,
        .ctx_set_retval = ctx_set_retval,
        .ctx_set_tls = ctx_set_tls,
        .ctx_get_tls = ctx_get_tls,
        .ctx_reg = ctx_reg,
        .ctx_set_reg = ctx_set_reg,
        .task_grant_io = task_grant_io,
        .task_set_current = task_set_current,
        .task_run_current = task_run_current,
        .pci_read32 = pci_read32,
        .pci_write32 = pci_write32,
        .cpu_id = current_cpu_id,
        .cpu_start = cpu_start,
        .ipi_send = ipi_send,
        .cpu_idle = cpu_idle,
        .halt = halt,
        .shutdown = halt,
        .reboot = reboot,
        .aspace_query_page = aspace_query_page,
        .rtc_unix_secs = rtc_read_epoch,
        .wait_for_interrupt = wait_for_interrupt,
    };

    const hal::BootInfo boot{
        .abi_version = hal::kAbiVersion,
        .word_bits = 32,
        .boot_cpu_id = 0,
        .page_size = kPageSize,
        .platform_blob = 0,
        .timer_freq_hz = kPitClock,
        .user_vbase = kUserVirtBase,
        .user_vsize = kUserVirtSize,
        .mem_regions = g_mem_regions,
        .mem_region_count = g_mem_region_count,
        .modules = g_boot_modules,
        .module_count = mod_count,
        .cpu_count = 1,
        .idle_ticks = true,
        .console_kind = abi::kConsole16550Stride8,
        .console_io_port = 0,
        .console_irq = kUartIrq,
        .reserved_pad = 0,
        .console_phys = kUartA,
        .blk_mmio_phys = 0,
        .net_mmio_phys = 0,
        .blk_io_port = 0,
        .net_io_port = 0,
        .blk_irq = 0,
        .net_irq = 0,
        .arch_name = "i860",
        .platform_name = "samsung-magicst2",
        .call_frame = 16,
#ifdef KRNL_CMDLINE
        .cmdline = KRNL_CMDLINE[0] ? KRNL_CMDLINE : nullptr,
#endif
        .platform_devices = g_platform_devs,
        .platform_device_count = g_platform_dev_count,
    };

    kern_main(ops, boot);
}

} // extern "C"
