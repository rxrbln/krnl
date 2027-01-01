// SPARC32 Sun4m (SPARCstation 5/10/20/LX) HAL: SRMMU, Slavio timer/IRQ, Zilog Z8530 console
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "hal/hal.h"
#include "abi/endian.h"
#include "abi/platform.h"
#include "abi/ring.h"
#include "../../common/aspace_registry.h"
#include "../../common/boot_mods.h"
#include "../../common/boot_zstd.h"
#include "../../common/fdt_platform.h"
#include "../../common/ofw_fdt.h"
#include "../../common/rtc.h"
#include "../../common/usercopy.h"

extern "C" {
extern char _kernel_end[];
struct TrapFrame32 {
    uint32_t g[8];
    uint32_t o[8];
    uint32_t psr;
    uint32_t pc;
    uint32_t npc;
    uint32_t y;
    uint32_t tt;
    uint32_t sfsr;
    uint32_t sfar;
    uint32_t pad;
};
static_assert(sizeof(TrapFrame32) == 96);
static_assert(sizeof(TrapFrame32) <= sizeof(hal::TaskContext::storage));
[[noreturn]] void hal_enter_user_mode_asm(const TrapFrame32* frame);
// trap.S: user windows the trap entry could not spill (count, then 17 words each), and the
// user stack address a window handler could not reach
uint32_t g_sparc32_win_stash[1 + 7 * 17];
uint32_t g_sparc32_win_fault_va;
}

namespace {

// Sun4m Slavio physical MMIO bases (QEMU -M SS-5 / SPARCstation 5)
constexpr uint32_t kZs0Base       = 0x71100000u; // Zilog Z8530 SCC (Ch A ctrl=+4, data=+6)
constexpr uint32_t kNvramRtcBase  = 0x71201FF8u; // Mostek M48T08 NVRAM RTC
constexpr uint32_t kPowerBase     = 0x71910000u; // Slavio poweroff
constexpr uint32_t kSysTimerBase  = 0x71D10000u; // Slavio System Counter/Timer (IRL 10, 2 MHz)
constexpr uint32_t kSysIntBase    = 0x71E10000u; // Slavio System Interrupt Controller
constexpr uint32_t kSysCtrlBase   = 0x71F00000u; // Slavio System Control (reset)

// Slavio System Interrupt Controller mask bits
constexpr uint32_t kIntTimer10Bit = 1u << 19;    // Level 10 system timer
constexpr uint32_t kIntSerialBit  = 1u << 15;    // Level 12 Z8530 serial
constexpr uint32_t kIntMaskAllBit = 1u << 31;    // Master interrupt disable

constexpr uint64_t kTimerFreqHz   = 2'000'000ULL; // the system counter counts 500 ns in bits 30:9
constexpr uint32_t kTimerReached  = 1u << 31;     // it has reached the limit and started again; reading the limit clears this
constexpr uint32_t kUserVirtBase  = 0x10000000u;
constexpr uint32_t kKernEnd       = 0x01000000u; // OpenBIOS, the kernel and its unpacked modules are below
constexpr size_t   kUserVirtSize  = 0x70000000u - kUserVirtBase; // up to the devices
constexpr size_t   kPageSize      = 4096u;
constexpr uint32_t kMaxContexts   = 255u;

// SRMMU ASI constants
constexpr uint32_t kSrmmuRegCtrl  = 0x000u;
constexpr uint32_t kSrmmuRegCtp   = 0x100u;
constexpr uint32_t kSrmmuRegCtx   = 0x200u;

inline uint32_t srmmu_rd(uint32_t reg) {
    uint32_t v = 0;
    asm volatile("lda [%1] 0x04, %0" : "=r"(v) : "r"(reg) : "memory");
    return v;
}

inline void srmmu_wr(uint32_t reg, uint32_t val) {
    asm volatile("sta %0, [%1] 0x04" : : "r"(val), "r"(reg) : "memory");
}

inline void srmmu_flush_all() {
    // SRMMU ASI 0x03: type 4 (addr 0x400) = flush entire TLB.
    asm volatile("sta %%g0, [%0] 0x03" : : "r"(0x400u) : "memory");
}

inline void srmmu_flush_page(uint32_t va) {
    // SRMMU ASI 0x03: type 0 (bits [11:8] = 0) = flush single 4 KiB page.
    asm volatile("sta %%g0, [%0] 0x03" : : "r"(va & ~0xFFFu) : "memory");
}

inline uint32_t srmmu_pte(uint32_t pa, uint32_t acc, bool cacheable) {
    return ((pa >> 12) << 8) | (cacheable ? (1u << 7) : 0u) | ((acc & 7u) << 2) | 2u;
}

inline uint32_t srmmu_ptd(uint32_t pt_pa) {
    return (pt_pa >> 4) | 1u;
}

inline uint32_t mmio_r32(uint32_t addr) {
    return *reinterpret_cast<const volatile uint32_t*>(static_cast<uintptr_t>(addr));
}

inline void mmio_w32(uint32_t addr, uint32_t v) {
    *reinterpret_cast<volatile uint32_t*>(static_cast<uintptr_t>(addr)) = v;
}

inline uint8_t mmio_r8(uint32_t addr) {
    return *reinterpret_cast<const volatile uint8_t*>(static_cast<uintptr_t>(addr));
}

inline void mmio_w8(uint32_t addr, uint8_t v) {
    *reinterpret_cast<volatile uint8_t*>(static_cast<uintptr_t>(addr)) = v;
}

alignas(1024) uint32_t g_ctx_table[256];
alignas(1024) uint32_t g_kern_l1[256];

struct AspaceRec {
    uint32_t l1_pa = 0;
};

hal::AspaceRegistry<AspaceRec> g_aspaces;
hal::MemRegion  g_mem_regions[8]; // a SPARCstation 5 has 8 slots, with holes behind small modules
uint32_t        g_mem_region_count = 0;
hal::BootModule g_boot_modules[hal::kMaxBootModules];
hal::BootModule g_unpacked[hal::kMaxBootModules];
char g_cmdline[256];
alignas(8) uint8_t g_ofw_fdt[32768];
uint32_t g_ofw_fdt_size = 0;
hal::PlatformDevice g_platform_devs[16];
size_t g_platform_dev_count = 0;

const hal::KernelCallbacks* g_callbacks = nullptr;
TrapFrame32* g_current_task = nullptr;
hal::TaskContext* g_current_ctx = nullptr;
hal::AspaceId g_current_aspace = 0;
uint64_t g_timer_base = 0; // timer_now() at the start of the counter's period
uint32_t g_timer_period = kTimerFreqHz / 4u;

void console_putc(char c) {
    for (uint32_t i = 0; i < 100000u; ++i) {
        if ((mmio_r8(kZs0Base + 4u) & 0x04u) != 0) break;
    }
    mmio_w8(kZs0Base + 6u, static_cast<uint8_t>(c));
}

void console_write(const char* s, size_t len) {
    for (size_t i = 0; i < len; ++i) {
        if (s[i] == '\n') console_putc('\r');
        console_putc(s[i]);
    }
}

uint64_t timer_now() {
    const uint32_t ctr = mmio_r32(kSysTimerBase + 4u);
    return g_timer_base + ((ctr & kTimerReached) != 0u ? g_timer_period : 0u) + ((ctr >> 9) & 0x003FFFFFu);
}

// The counter starts at 0 with a new limit. The end of the last period may not have been taken by its interrupt yet.
void timer_start(uint32_t period) {
    g_timer_base = timer_now();
    g_timer_period = period;
    (void)mmio_r32(kSysTimerBase + 0u);
    mmio_w32(kSysTimerBase + 0u, period << 9);
}

void timer_set_next(uint64_t deadline_ticks) {
    constexpr uint64_t kLongest = kTimerFreqHz / 2u, kShortest = kTimerFreqHz / 1000u;
    const uint64_t now = timer_now(), wait = deadline_ticks > now ? deadline_ticks - now : 0u;
    timer_start(static_cast<uint32_t>(wait > kLongest ? kLongest : wait < kShortest ? kShortest : wait));
    // Unmask Level 10 system timer and clear master interrupt disable.
    mmio_w32(kSysIntBase + 0x08u, kIntTimer10Bit | kIntMaskAllBit);
}

uint64_t rtc_read_epoch() {
    auto r = [](uint32_t off) -> uint8_t { return mmio_r8(kNvramRtcBase + off); };
    auto w = [](uint32_t off, uint8_t v) { mmio_w8(kNvramRtcBase + off, v); };
    // Freeze M48T08 clock (bit 6 of control reg at +0), read BCD, unfreeze.
    const uint8_t ctrl = r(0);
    w(0, static_cast<uint8_t>(ctrl | 0x40u));
    const uint8_t sec  = r(1) & 0x7Fu;
    const uint8_t min  = r(2) & 0x7Fu;
    const uint8_t hour = r(3) & 0x3Fu;
    const uint8_t day  = r(5) & 0x3Fu;
    const uint8_t mon  = r(6) & 0x1Fu;
    const uint8_t yr   = r(7);
    w(0, static_cast<uint8_t>(ctrl & ~0x40u));
    const uint32_t year = 1900u + hal::bcd_to_bin(yr) + (hal::bcd_to_bin(yr) < 70u ? 100u : 0u);
    return hal::civil_to_unix(year, hal::bcd_to_bin(mon), hal::bcd_to_bin(day),
                              hal::bcd_to_bin(hour), hal::bcd_to_bin(min), hal::bcd_to_bin(sec));
}

void register_callbacks(const hal::KernelCallbacks* cb) {
    g_callbacks = cb;
    g_aspaces.init(cb, [](hal::PhysAddr pa) -> uintptr_t { return static_cast<uintptr_t>(pa); }, kMaxContexts);
}

bool irq_enable(hal::IrqId irq) {
    if (irq == 12u) {
        mmio_w32(kSysIntBase + 0x08u, kIntSerialBit | kIntMaskAllBit);
        return true;
    }
    return false;
}

void init_srmmu() {
    for (uint32_t i = 0; i < 256u; ++i) g_kern_l1[i] = 0;
    // Identity-map [0, 16 MiB), OpenBIOS and the kernel, as a cacheable supervisor superpage; add_ram maps the rest.
    g_kern_l1[0] = srmmu_pte(0u, 7u, true);
    // Identity-map Slavio MMIO (0x70000000 .. 0x71FFFFFF) as uncached supervisor superpages.
    g_kern_l1[0x70] = srmmu_pte(0x70000000u, 7u, false);
    g_kern_l1[0x71] = srmmu_pte(0x71000000u, 7u, false);

    const uint32_t k_ptd = srmmu_ptd(static_cast<uint32_t>(reinterpret_cast<uintptr_t>(g_kern_l1)));
    for (uint32_t i = 0; i < 256u; ++i) g_ctx_table[i] = k_ptd;

    const uint32_t ctp = static_cast<uint32_t>(reinterpret_cast<uintptr_t>(g_ctx_table)) >> 4;
    srmmu_wr(kSrmmuRegCtp, ctp);
    srmmu_wr(kSrmmuRegCtx, 0u);
    srmmu_wr(kSrmmuRegCtrl, srmmu_rd(kSrmmuRegCtrl) | 1u); // Enable SRMMU
    srmmu_flush_all();
    // Mask all Slavio IRQs and stop/ack CPU0 timer left active by OpenBIOS.
    mmio_w32(kSysIntBase + 0x0Cu, 0xFFFFFFFFu);
    mmio_w32(0x71D00000u, 0u);
    (void)mmio_r32(0x71D00000u);
    mmio_w32(0x71E00004u, 0xFFFFFFFFu);
    timer_start(g_timer_period);
}

// RAM above the kernel, at its own addresses below the user's: 256 MiB, all that a SPARCstation 5 can have
void add_ram(uint64_t base, uint64_t size) {
    const uint64_t end = base + size < kUserVirtBase ? base + size : kUserVirtBase;
    if (base >= end || g_mem_region_count == sizeof(g_mem_regions) / sizeof(g_mem_regions[0])) return;
    g_mem_regions[g_mem_region_count++] = {.base = base, .size = end - base, .kind = hal::kMemUsable, .reserved = 0};
    for (uint32_t i = static_cast<uint32_t>(base >> 24); i <= (end - 1u) >> 24; ++i) g_kern_l1[i] = srmmu_pte(i << 24, 7u, true);
    srmmu_flush_all();
}

hal::AspaceId aspace_create() {
    if (!g_callbacks || !g_callbacks->alloc_pt_page) return hal::kInvalidAspace;
    const hal::AspaceId id = g_aspaces.alloc();
    if (id == hal::kInvalidAspace || id > kMaxContexts) {
        if (id != hal::kInvalidAspace) g_aspaces.release(id);
        return hal::kInvalidAspace;
    }
    const hal::PhysAddr pa = g_callbacks->alloc_pt_page();
    if (!pa) {
        g_aspaces.release(id);
        return hal::kInvalidAspace;
    }
    auto* l1 = reinterpret_cast<uint32_t*>(static_cast<uintptr_t>(pa));
    for (uint32_t i = 0; i < 256u; ++i) l1[i] = g_kern_l1[i];
    g_aspaces.get(id)->l1_pa = static_cast<uint32_t>(pa);
    g_ctx_table[id] = srmmu_ptd(static_cast<uint32_t>(pa));
    return id;
}

void aspace_destroy(hal::AspaceId id) {
    AspaceRec* rec = g_aspaces.get(id);
    if (!rec) return;
    if (g_current_aspace == id) {
        g_current_aspace = 0;
        srmmu_wr(kSrmmuRegCtx, 0u);
        srmmu_flush_all();
    }
    g_ctx_table[id] = srmmu_ptd(static_cast<uint32_t>(reinterpret_cast<uintptr_t>(g_kern_l1)));
    if (rec->l1_pa && g_callbacks && g_callbacks->free_pt_page) {
        auto* l1 = reinterpret_cast<uint32_t*>(static_cast<uintptr_t>(rec->l1_pa));
        for (uint32_t i = kUserVirtBase >> 24; i < (kUserVirtBase + kUserVirtSize) >> 24; ++i) {
            if ((l1[i] & 3u) != 1u) continue;
            const uint32_t l2_pa = (l1[i] & ~3u) << 4;
            auto* l2 = reinterpret_cast<uint32_t*>(static_cast<uintptr_t>(l2_pa));
            for (uint32_t j = 0; j < 64u; ++j) {
                if ((l2[j] & 3u) != 1u) continue;
                const uint32_t l3_pa = (l2[j] & ~3u) << 4;
                g_callbacks->free_pt_page(l3_pa);
            }
            g_callbacks->free_pt_page(l2_pa);
        }
        g_callbacks->free_pt_page(rec->l1_pa);
    }
    rec->l1_pa = 0;
    g_aspaces.release(id);
}

bool aspace_map_page(hal::AspaceId id, hal::VirtAddr va, hal::PhysAddr pa, uint32_t flags) {
    AspaceRec* rec = g_aspaces.get(id);
    if (!rec || !rec->l1_pa || !g_callbacks || !g_callbacks->alloc_pt_page) return false;
    const uint32_t v = static_cast<uint32_t>(va);
    if (v < kUserVirtBase || v >= kUserVirtBase + kUserVirtSize) return false;

    auto* l1 = reinterpret_cast<uint32_t*>(static_cast<uintptr_t>(rec->l1_pa));
    const uint32_t i1 = (v >> 24) & 0xFFu;
    if ((l1[i1] & 3u) != 1u) {
        if (flags == 0u) return true;
        const hal::PhysAddr l2p = g_callbacks->alloc_pt_page();
        if (!l2p) return false;
        auto* l2z = reinterpret_cast<uint32_t*>(static_cast<uintptr_t>(l2p));
        for (uint32_t k = 0; k < 1024u; ++k) l2z[k] = 0;
        l1[i1] = srmmu_ptd(static_cast<uint32_t>(l2p));
    }
    auto* l2 = reinterpret_cast<uint32_t*>(static_cast<uintptr_t>((l1[i1] & ~3u) << 4));
    const uint32_t i2 = (v >> 18) & 0x3Fu;
    if ((l2[i2] & 3u) != 1u) {
        if (flags == 0u) return true;
        const hal::PhysAddr l3p = g_callbacks->alloc_pt_page();
        if (!l3p) return false;
        auto* l3z = reinterpret_cast<uint32_t*>(static_cast<uintptr_t>(l3p));
        for (uint32_t k = 0; k < 1024u; ++k) l3z[k] = 0;
        l2[i2] = srmmu_ptd(static_cast<uint32_t>(l3p));
    }
    auto* l3 = reinterpret_cast<uint32_t*>(static_cast<uintptr_t>((l2[i2] & ~3u) << 4));
    const uint32_t i3 = (v >> 12) & 0x3Fu;
    if (flags == 0u) {
        l3[i3] = 0u;
    } else {
        uint32_t acc = 0u; // User RO
        const bool w = (flags & hal::kMapWrite) != 0;
        const bool x = (flags & hal::kMapExec) != 0;
        if (w && x) acc = 3u;
        else if (w) acc = 1u;
        else if (x) acc = 2u;
        l3[i3] = srmmu_pte(static_cast<uint32_t>(pa), acc, (flags & hal::kMapDevice) == 0);
    }
    // The page flush acts on the current context; the TLB is tagged by context, so another aspace needs a full flush
    if (g_current_aspace == id) srmmu_flush_page(v);
    else srmmu_flush_all();
    return true;
}

bool aspace_query_page(hal::AspaceId id, hal::VirtAddr va, hal::PhysAddr* out_pa, uint32_t* out_flags) {
    AspaceRec* rec = g_aspaces.get(id);
    if (!rec || !rec->l1_pa) return false;
    const uint32_t v = static_cast<uint32_t>(va);
    auto* l1 = reinterpret_cast<const uint32_t*>(static_cast<uintptr_t>(rec->l1_pa));
    const uint32_t e1 = l1[(v >> 24) & 0xFFu];
    if ((e1 & 3u) != 1u) return false;
    auto* l2 = reinterpret_cast<const uint32_t*>(static_cast<uintptr_t>((e1 & ~3u) << 4));
    const uint32_t e2 = l2[(v >> 18) & 0x3Fu];
    if ((e2 & 3u) != 1u) return false;
    auto* l3 = reinterpret_cast<const uint32_t*>(static_cast<uintptr_t>((e2 & ~3u) << 4));
    const uint32_t pte = l3[(v >> 12) & 0x3Fu];
    if ((pte & 3u) != 2u) return false;
    if (out_pa) *out_pa = static_cast<hal::PhysAddr>((pte >> 8) << 12);
    if (out_flags) {
        const uint32_t acc = (pte >> 2) & 7u;
        uint32_t fl = hal::kMapRead;
        if (acc == 1u || acc == 3u) fl |= hal::kMapWrite;
        if (acc == 2u || acc == 3u || acc == 4u) fl |= hal::kMapExec;
        if ((pte & (1u << 7)) == 0) fl |= hal::kMapDevice;
        *out_flags = fl;
    }
    return true;
}

void aspace_switch(hal::AspaceId id) {
    if (id != 0 && !g_aspaces.get(id)) return;
    g_current_aspace = id;
    srmmu_wr(kSrmmuRegCtx, id);
}

void phys_write(hal::PhysAddr pa, const void* src, size_t len) {
    memcpy(reinterpret_cast<void*>(static_cast<uintptr_t>(pa)), src, len);
}

void phys_zero(hal::PhysAddr pa, size_t len) {
    memset(reinterpret_cast<void*>(static_cast<uintptr_t>(pa)), 0, len);
}

void icache_sync(hal::PhysAddr pa, size_t len) {
    const uintptr_t end = static_cast<uintptr_t>(pa + len);
    for (uintptr_t a = static_cast<uintptr_t>(pa) & ~7u; a < end; a += 8u) {
        asm volatile("flush %0" : : "r"(a) : "memory");
    }
}

bool translate_user(hal::VirtAddr va, bool write, hal::PhysAddr* out_pa) {
    hal::PhysAddr pa = 0;
    uint32_t fl = 0;
    if (!aspace_query_page(g_current_aspace, va, &pa, &fl)) return false;
    if ((fl & hal::kMapDevice) != 0) return false;
    if (write && (fl & hal::kMapWrite) == 0) return false;
    *out_pa = pa;
    return true;
}

bool copy_from_user(void* dst, hal::VirtAddr src, size_t len) {
    return hal::user_range_valid(src, len, kUserVirtBase, kUserVirtSize) &&
           hal::copy_from_user_pages<kPageSize>(dst, src, len, translate_user,
                                                [](hal::PhysAddr pa) { return static_cast<uintptr_t>(pa); });
}

bool copy_to_user(hal::VirtAddr dst, const void* src, size_t len) {
    return hal::user_range_valid(dst, len, kUserVirtBase, kUserVirtSize) &&
           hal::copy_to_user_pages<kPageSize>(dst, src, len, translate_user,
                                              [](hal::PhysAddr pa) { return static_cast<uintptr_t>(pa); });
}

[[noreturn]] void halt();

// Moves the windows the trap entry stashed (trap.S) into the current task.
void take_stashed_windows() {
    const uint32_t n = g_sparc32_win_stash[0];
    g_sparc32_win_stash[0] = 0;
    if (!g_current_ctx) return;
    auto& b = g_current_ctx->wbuf;
    for (uint32_t i = 0; i < n && b.count < 7u; ++i) memcpy(b.win[b.count++], &g_sparc32_win_stash[1u + i * 17u], 68u);
}

// A window's place on the stack may lie on two pages: an address on the first of them that does not take it
hal::VirtAddr window_fault_va(uint32_t sp, bool first_ok) { return first_ok ? sp + 60u : sp; }

// Writes the current task's stashed windows to its stack, faulting the pages in; false
// when the task was killed or blocked and another one is current now.
bool flush_windows() {
    while (g_current_ctx && g_current_ctx->wbuf.count > 0) {
        auto& b = g_current_ctx->wbuf;
        const uint32_t* w = b.win[b.count - 1u];
        if ((w[0] & 7u) == 0 && copy_to_user(w[0], w + 1, 64u)) {
            --b.count;
            continue;
        }
        if (!g_callbacks || !g_callbacks->on_user_fault) halt();
        const hal::TaskContext* ctx = g_current_ctx;
        hal::PhysAddr pa = 0;
        const bool first_ok = (w[0] & 7u) == 0 && translate_user(w[0], true, &pa);
        g_callbacks->on_user_fault(0x09u, g_current_task->pc, window_fault_va(w[0], first_ok));
        if (g_current_ctx != ctx) return false;
    }
    return true;
}

// The return to the current task loads the window on its stack, which may have been swapped out: faults it in, false as above
bool fetch_window() {
    while (g_current_task) {
        const uint32_t sp = g_current_task->o[6];
        hal::PhysAddr pa = 0;
        const bool first = translate_user(sp, false, &pa);
        if ((sp & 7u) == 0 && first && translate_user(sp + 60u, false, &pa)) break;
        if (!g_callbacks || !g_callbacks->on_user_fault) halt();
        const hal::TaskContext* ctx = g_current_ctx;
        g_callbacks->on_user_fault(0x09u, g_current_task->pc, window_fault_va(sp, (sp & 7u) == 0 && first));
        if (g_current_ctx != ctx) return false;
    }
    return true;
}

void settle_windows() {
    while (!flush_windows() || !fetch_window()) {}
}

void task_init_context(hal::TaskContext* ctx, hal::VirtAddr entry, hal::VirtAddr user_sp, hal::Word arg0) {
    auto* f = reinterpret_cast<TrapFrame32*>(ctx->storage);
    memset(f, 0, sizeof(*f));
    uint32_t cur_psr = 0;
    asm volatile("rd %%psr, %0" : "=r"(cur_psr));
    // User PSR: preserve IMPL/VER, EF=1, S=1 (before rett), PS=0 (user), PIL=0, ET=0.
    f->psr  = (cur_psr & 0xFF000000u) | 0x00001080u;
    f->pc   = static_cast<uint32_t>(entry);
    f->npc  = static_cast<uint32_t>(entry + 4u);
    f->o[0] = static_cast<uint32_t>(arg0);
    // SPARCv8 Linux ABI: 64-byte register window save area below argc at [sp + 64].
    f->o[6] = static_cast<uint32_t>((user_sp - 64u) & ~7u);
    ctx->fpu_valid = 0;
    ctx->wbuf.count = 0;
    ctx->step = false;
    ctx->tls = 0;
}

hal::Word ctx_get_retval(const hal::TaskContext* ctx) {
    return reinterpret_cast<const TrapFrame32*>(ctx->storage)->o[0];
}

void ctx_set_tls(hal::TaskContext* ctx, hal::Word tp) {
    ctx->tls = tp;
    reinterpret_cast<TrapFrame32*>(ctx->storage)->g[7] = static_cast<uint32_t>(tp);
}

hal::Word ctx_get_tls(const hal::TaskContext* ctx) {
    return reinterpret_cast<const TrapFrame32*>(ctx->storage)->g[7];
}

// %f0..%f31 and %fsr (132 bytes). User tasks run with PSR.EF, the kernel's own code need not.
constexpr uint32_t kPsrEf = 0x1000u;
alignas(16) const uint8_t g_zero_fpu[136]{};

void fpu_save(uint8_t* p) {
    uint32_t psr = 0, ef = 0;
    asm volatile(
        "rd %%psr, %[psr]\n"
        "or %[psr], %[bit], %[ef]\n"
        "wr %[ef], 0, %%psr\n"
        "nop\n nop\n nop\n"
        "std %%f0, [%[p] + 0]\n"
        "std %%f2, [%[p] + 8]\n"
        "std %%f4, [%[p] + 16]\n"
        "std %%f6, [%[p] + 24]\n"
        "std %%f8, [%[p] + 32]\n"
        "std %%f10, [%[p] + 40]\n"
        "std %%f12, [%[p] + 48]\n"
        "std %%f14, [%[p] + 56]\n"
        "std %%f16, [%[p] + 64]\n"
        "std %%f18, [%[p] + 72]\n"
        "std %%f20, [%[p] + 80]\n"
        "std %%f22, [%[p] + 88]\n"
        "std %%f24, [%[p] + 96]\n"
        "std %%f26, [%[p] + 104]\n"
        "std %%f28, [%[p] + 112]\n"
        "std %%f30, [%[p] + 120]\n"
        "st %%fsr, [%[p] + 128]\n"
        "wr %[psr], 0, %%psr\n"
        "nop\n nop\n nop\n"
        : [psr] "=&r"(psr), [ef] "=&r"(ef)
        : [p] "r"(p), [bit] "r"(kPsrEf)
        : "memory");
}

void fpu_restore(const uint8_t* p) {
    uint32_t psr = 0, ef = 0;
    asm volatile(
        "rd %%psr, %[psr]\n"
        "or %[psr], %[bit], %[ef]\n"
        "wr %[ef], 0, %%psr\n"
        "nop\n nop\n nop\n"
        "ldd [%[p] + 0], %%f0\n"
        "ldd [%[p] + 8], %%f2\n"
        "ldd [%[p] + 16], %%f4\n"
        "ldd [%[p] + 24], %%f6\n"
        "ldd [%[p] + 32], %%f8\n"
        "ldd [%[p] + 40], %%f10\n"
        "ldd [%[p] + 48], %%f12\n"
        "ldd [%[p] + 56], %%f14\n"
        "ldd [%[p] + 64], %%f16\n"
        "ldd [%[p] + 72], %%f18\n"
        "ldd [%[p] + 80], %%f20\n"
        "ldd [%[p] + 88], %%f22\n"
        "ldd [%[p] + 96], %%f24\n"
        "ldd [%[p] + 104], %%f26\n"
        "ldd [%[p] + 112], %%f28\n"
        "ldd [%[p] + 120], %%f30\n"
        "ld [%[p] + 128], %%fsr\n"
        "wr %[psr], 0, %%psr\n"
        "nop\n nop\n nop\n"
        : [psr] "=&r"(psr), [ef] "=&r"(ef)
        : [p] "r"(p), [bit] "r"(kPsrEf)
        : "memory");
}

void ctx_store(hal::TaskContext* ctx) {
    if (!ctx || g_current_ctx != ctx) return;
    fpu_save(ctx->fpu);
    ctx->fpu_valid = 1;
}

void ctx_load(const hal::TaskContext* ctx) {
    if (!ctx || g_current_ctx != ctx) return;
    fpu_restore(ctx->fpu_valid ? ctx->fpu : g_zero_fpu);
}

constexpr hal::RegDesc kRegs[] = {
    {"npc",  offsetof(TrapFrame32, npc),  4, hal::RegRole::kGp, ~3ULL},
    {"pc",   offsetof(TrapFrame32, pc),   4, hal::RegRole::kPc, ~3ULL},
    {"sp",   offsetof(TrapFrame32, o[6]), 4, hal::RegRole::kSp},
    {"o7",   offsetof(TrapFrame32, o[7]), 4, hal::RegRole::kRa},
    {"psr",  offsetof(TrapFrame32, psr),  4, hal::RegRole::kStatus, 0x00F00000u}, // ICC only
    {"g1",   offsetof(TrapFrame32, g[1]), 4, hal::RegRole::kGp},
    {"g2",   offsetof(TrapFrame32, g[2]), 4, hal::RegRole::kGp},
    {"g3",   offsetof(TrapFrame32, g[3]), 4, hal::RegRole::kGp},
    {"g4",   offsetof(TrapFrame32, g[4]), 4, hal::RegRole::kGp},
    {"g5",   offsetof(TrapFrame32, g[5]), 4, hal::RegRole::kGp},
    {"g6",   offsetof(TrapFrame32, g[6]), 4, hal::RegRole::kGp},
    {"g7",   offsetof(TrapFrame32, g[7]), 4, hal::RegRole::kGp},
    {"o0",   offsetof(TrapFrame32, o[0]), 4, hal::RegRole::kGp},
    {"o1",   offsetof(TrapFrame32, o[1]), 4, hal::RegRole::kGp},
    {"o2",   offsetof(TrapFrame32, o[2]), 4, hal::RegRole::kGp},
    {"o3",   offsetof(TrapFrame32, o[3]), 4, hal::RegRole::kGp},
    {"o4",   offsetof(TrapFrame32, o[4]), 4, hal::RegRole::kGp},
    {"o5",   offsetof(TrapFrame32, o[5]), 4, hal::RegRole::kGp},
    {"y",    offsetof(TrapFrame32, y),    4, hal::RegRole::kGp},
};

bool ctx_reg(const hal::TaskContext* ctx, uint32_t idx, hal::CtxReg& out) {
    return hal::ctx_reg_from_table(kRegs, sizeof(kRegs) / sizeof(kRegs[0]), ctx, idx, out);
}

bool ctx_set_reg(hal::TaskContext* ctx, uint32_t idx, hal::Word value) {
    return hal::ctx_set_reg_from_table(kRegs, sizeof(kRegs) / sizeof(kRegs[0]), ctx, idx, value);
}

void task_grant_io(hal::TaskContext*) {}
void task_set_current(hal::TaskContext* ctx, hal::AspaceId aspace) {
    const bool changed = g_current_ctx != ctx;
    if (changed) ctx_store(g_current_ctx);
    g_current_ctx = ctx;
    if (changed) ctx_load(ctx);
    g_current_task = ctx ? reinterpret_cast<TrapFrame32*>(ctx->storage) : nullptr;
    if (aspace != hal::kInvalidAspace) aspace_switch(aspace);
}

[[noreturn]] void task_run_current() {
    settle_windows();
    hal_enter_user_mode_asm(g_current_task);
}

uint32_t pci_read32(uint8_t, uint8_t, uint8_t, uint16_t) { return 0xFFFFFFFFu; }
void pci_write32(uint8_t, uint8_t, uint8_t, uint16_t, uint32_t) {}
hal::CpuId current_cpu_id() { return 0; }
const char* cpu_start(hal::CpuId, void (*)(hal::CpuId)) { return "unsupported"; }
void ipi_send(hal::CpuId) {}
void cpu_idle() { asm volatile("nop"); }

void wait_for_interrupt() {
    uint32_t psr = 0;
    asm volatile("rd %%psr, %0" : "=r"(psr));
    // Lower PIL to 0 briefly so pending Level 10/12 IRQs fire.
    asm volatile("wr %0, %%g0, %%psr\n\tnop\n\tnop\n\tnop" : : "r"(psr & ~0x0F00u) : "memory");
    for (int i = 0; i < 64; ++i) asm volatile("" ::: "memory");
    asm volatile("wr %0, %%g0, %%psr\n\tnop\n\tnop\n\tnop" : : "r"(psr) : "memory");
}

[[noreturn]] void halt() {
    uint32_t psr = 0;
    asm volatile("rd %%psr, %0" : "=r"(psr));
    asm volatile("wr %0, %%g0, %%psr" : : "r"(psr | 0x0F00u));
    for (;;) {}
}

[[noreturn]] void shutdown() {
    mmio_w8(kPowerBase, 0x01u);
    halt();
}

[[noreturn]] void reboot() {
    mmio_w8(kSysCtrlBase, 0x01u);
    halt();
}

} // namespace

namespace {

void trap_dispatch(TrapFrame32* frame) {
    const bool from_user = (frame->psr & 0x40u) == 0u;
    TrapFrame32* caller = (from_user && g_current_task) ? g_current_task : nullptr;
    if (caller) *caller = *frame;

    // Software window flush trap (ta 3) from user longjmp: windows were already spilled on entry.
    if (frame->tt == 0x83u) {
        frame->pc = frame->npc;
        frame->npc += 4u;
        if (caller) *caller = *frame;
        return;
    }

    // Level 10 System Timer IRQ (tt = 0x1A).
    if (frame->tt == 0x1Au) {
        if ((mmio_r32(kSysTimerBase + 4u) & kTimerReached) != 0u) g_timer_base += g_timer_period;
        (void)mmio_r32(kSysTimerBase + 0u); // clears the interrupt
        if (g_callbacks && g_callbacks->on_timer_tick) g_callbacks->on_timer_tick();
        if (from_user && g_current_task) *frame = *g_current_task;
        return;
    }

    // Level 12 Serial ZS0 IRQ (tt = 0x1C).
    if (frame->tt == 0x1Cu) {
        if (g_callbacks && g_callbacks->on_irq) g_callbacks->on_irq(12u);
        if (from_user && g_current_task) *frame = *g_current_task;
        return;
    }

    // Level 14 CPU0 Timer IRQ (tt = 0x1E): acknowledge and ignore.
    if (frame->tt == 0x1Eu) {
        (void)mmio_r32(0x71D00000u);
        if (from_user && g_current_task) *frame = *g_current_task;
        return;
    }

    // Other external IRQs (0x11..0x1F).
    if (frame->tt >= 0x11u && frame->tt <= 0x1Fu) {
        if (g_callbacks && g_callbacks->on_irq) g_callbacks->on_irq(frame->tt - 0x10u);
        if (from_user && g_current_task) *frame = *g_current_task;
        return;
    }

    // Syscall trap: ta 0x6d (tt = 0x80 + 0x6d = 0xED).
    if (frame->tt == 0xEDu) {
        frame->pc = frame->npc;
        frame->npc += 4u;
        if (caller) *caller = *frame;
        if (g_callbacks && g_callbacks->on_syscall) {
            const intptr_t res = g_callbacks->on_syscall(frame->g[1], frame->o[0], frame->o[1], frame->o[2]);
            if (caller && g_current_task == caller) caller->o[0] = static_cast<uint32_t>(res);
            else if (!caller) frame->o[0] = static_cast<uint32_t>(res);
        } else if (caller && g_current_task == caller) {
            caller->o[0] = static_cast<uint32_t>(-1);
        }
        if (from_user && g_current_task) *frame = *g_current_task;
        return;
    }

    // The window handlers could not reach the user stack at sfar: the entry flush wrote an
    // overflowing window, an underflowing one needs its page before the restore is retried
    if (from_user && (frame->tt == 0x05u || frame->tt == 0x06u)) {
        uint32_t w[16];
        if (frame->tt == 0x05u || ((frame->sfar & 7u) == 0 && copy_from_user(w, frame->sfar, sizeof(w)))) return;
        const bool first_ok = (frame->sfar & 7u) == 0 && copy_from_user(w, frame->sfar, 4u);
        const hal::VirtAddr va = window_fault_va(frame->sfar, first_ok);
        if (g_callbacks && g_callbacks->on_user_fault) g_callbacks->on_user_fault(0x09u, frame->pc, va);
        if (g_current_task) *frame = *g_current_task;
        return;
    }

    // A compare and exchange that could not write at sfar: it runs again, or its program ends
    if (from_user && frame->tt == 0xEEu) {
        if (g_callbacks && g_callbacks->on_user_fault) g_callbacks->on_user_fault(0x09u, frame->pc, frame->sfar);
        if (g_current_task) *frame = *g_current_task;
        return;
    }

    if (!from_user) {
        console_write("[sparc32] KERNEL TRAP tt=0x", 27);
        const char* hex = "0123456789abcdef";
        for (int s = 4; s >= 0; s -= 4) console_putc(hex[(frame->tt >> s) & 0xF]);
        console_write(" pc=0x", 6);
        for (int s = 28; s >= 0; s -= 4) console_putc(hex[(frame->pc >> s) & 0xF]);
        console_write(" sfar=0x", 8);
        for (int s = 28; s >= 0; s -= 4) console_putc(hex[(frame->sfar >> s) & 0xF]);
        console_write(" sfsr=0x", 8);
        for (int s = 28; s >= 0; s -= 4) console_putc(hex[(frame->sfsr >> s) & 0xF]);
        console_putc('\n');
        halt();
    }

    if (frame->tt == 0x81u && caller && g_callbacks && g_callbacks->on_debug_trap(hal::DebugTrap::kBreakpoint)) {
        *frame = *g_current_task;
        return;
    }

    if (g_callbacks && g_callbacks->on_user_fault) {
        const uint32_t va = frame->tt == 0x01u ? frame->pc : frame->sfar; // a fetch need not set sfar
        g_callbacks->on_user_fault(frame->tt, frame->pc, va & ~0xFFFu);
        if (g_current_task) {
            *frame = *g_current_task;
            return;
        }
    }
    halt();
}

// Pages between the kernel and the memory for programs. The firmware has done its work by then.
struct BehindKernel {
    uintptr_t next = (reinterpret_cast<uintptr_t>(_kernel_end) + kPageSize - 1u) & ~uintptr_t{kPageSize - 1u};

    uintptr_t take(uint64_t size) {
        if (size > kKernEnd - next) return 0;
        const uintptr_t at = next;
        next += (static_cast<uintptr_t>(size) + kPageSize - 1u) & ~uintptr_t{kPageSize - 1u};
        return at;
    }
    void give(uintptr_t at, uint64_t) { next = at; }
};

} // namespace

extern "C" void hal_trap_dispatch(TrapFrame32* frame) {
    const bool from_user = (frame->psr & 0x40u) == 0u;
    if (!from_user) {
        trap_dispatch(frame);
        return;
    }
    // Stashed windows first: the trap is retried from its saved state if their task cannot go on
    take_stashed_windows();
    if (g_current_task) *g_current_task = *frame;
    if (flush_windows()) trap_dispatch(frame);
    settle_windows();
    if (!g_current_task) halt();
    *frame = *g_current_task;
}

extern "C" [[noreturn]] void hal_main(uint32_t prom_vec) {
    // Capture OpenBIOS/PROM v2+ bootargs (-append) and device tree while firmware mappings are active.
    if (prom_vec) {
        const auto* rv = reinterpret_cast<const uint32_t*>(static_cast<uintptr_t>(prom_vec));
        if (rv[0] == 0x10010407u) {
            if (rv[1] >= 2u) {
                const uint32_t bootargs_pp = rv[0x8Cu / 4u]; // pv_v2bootargs.bootargs
                if (bootargs_pp) {
                    const uint32_t bootargs_p = *reinterpret_cast<const uint32_t*>(static_cast<uintptr_t>(bootargs_pp));
                    if (bootargs_p) {
                        const char* s = reinterpret_cast<const char*>(static_cast<uintptr_t>(bootargs_p));
                        size_t i = 0;
                        while (i + 1 < sizeof(g_cmdline) && s[i]) {
                            g_cmdline[i] = s[i];
                            ++i;
                        }
                        g_cmdline[i] = '\0';
                    }
                }
            }
            const auto* nops = reinterpret_cast<const hal::ofw::SunPromNodeOps*>(
                static_cast<uintptr_t>(rv[0x1Cu / 4u])); // pv_nodeops
            g_ofw_fdt_size = hal::ofw::flatten_prom_v2_to_fdt(g_ofw_fdt, sizeof(g_ofw_fdt), nops);
        }
    }

    init_srmmu();

    // Discover platform devices (including SBus ESP SCSI) from the flattened OpenBIOS device tree.
    if (g_ofw_fdt_size != 0) {
        hal::fdt::FdtView fdt{};
        if (hal::fdt::FdtView::parse(reinterpret_cast<uintptr_t>(g_ofw_fdt), fdt)) {
            (void)hal::fdt::discover_memory(fdt, kKernEnd, add_ram);
            (void)hal::fdt::discover_platform_devices(fdt, g_platform_devs, 16u, g_platform_dev_count);
            // OpenBOOT PROM v2 ESP nodes may carry only `name = "esp"` without a `compatible` property.
            fdt.walk([&](const hal::fdt::Node& n) {
                if (g_platform_dev_count >= 16u || !n.is_okay()) return;
                if (!hal::fdt::detail::str_eq(n.name, "esp") &&
                    !hal::fdt::detail::str_starts_with(n.name, "esp@") &&
                    !hal::fdt::detail::str_eq(n.name, "SUNW,esp") &&
                    !hal::fdt::detail::str_starts_with(n.name, "SUNW,esp@")) {
                    return;
                }
                uint64_t base = 0, size = 0;
                if (!n.get_reg_phys(0, base, size) || !base) return;
                if (size == 0) size = 0x1000u;
                for (size_t i = 0; i < g_platform_dev_count; ++i) {
                    if (g_platform_devs[i].kind == abi::kPlatformEspScsi &&
                        g_platform_devs[i].phys == static_cast<hal::PhysAddr>(base)) {
                        return;
                    }
                }
                uint32_t irq = 0;
                (void)n.first_irq(irq);
                hal::PlatformDevice dev{};
                dev.phys = static_cast<hal::PhysAddr>(base);
                dev.size = static_cast<uint32_t>(size > 0xFFFFFFFFu ? 0xFFFFFFFFu : size);
                dev.irq = irq;
                dev.kind = abi::kPlatformEspScsi;
                hal::fdt::copy_compat_str(dev.compat, "SUNW,esp");
                dev.fdt_node = n.offset + 1u;
                g_platform_devs[g_platform_dev_count++] = dev;
            });
        }
    }

    if (g_mem_region_count == 0) add_ram(kKernEnd, 112u << 20); // no device tree: 128 MiB

    const uint32_t mod_count = hal::fill_boot_modules(g_boot_modules);
    hal::unpack_boot_modules(g_boot_modules, g_unpacked, mod_count, BehindKernel{}, [](const char* text) {
        while (*text) console_putc(*text++);
    });
    for (uint32_t i = 0; i < mod_count; ++i)
        if (g_unpacked[i].name) g_boot_modules[i] = g_unpacked[i];

    const hal::HalOps ops{
        .console_putc = console_putc,
        .console_write = console_write,
        .console_write_screen = nullptr,
        .timer_now = timer_now,
        .timer_set_next = timer_set_next,
        .register_callbacks = register_callbacks,
        .irq_enable = irq_enable,
        .aspace_create = aspace_create,
        .aspace_destroy = aspace_destroy,
        .aspace_map_page = aspace_map_page,
        .aspace_switch = aspace_switch,
        .phys_write = phys_write,
        .phys_zero = phys_zero,
        .icache_sync = icache_sync,
        .copy_from_user = copy_from_user,
        .copy_to_user = copy_to_user,
        .task_init_context = task_init_context,
        .ctx_get_retval = ctx_get_retval,
        .ctx_set_retval = [](hal::TaskContext* ctx, hal::Word value) {
            reinterpret_cast<TrapFrame32*>(ctx->storage)->o[0] = static_cast<uint32_t>(value);
        },
        .ctx_set_tls = ctx_set_tls,
        .ctx_get_tls = ctx_get_tls,
        .ctx_store = ctx_store,
        .ctx_load = ctx_load,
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
        .shutdown = shutdown,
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
        .platform_blob = g_ofw_fdt_size ? reinterpret_cast<uintptr_t>(g_ofw_fdt) : 0u,
        .timer_freq_hz = kTimerFreqHz,
        .user_vbase = kUserVirtBase,
        .user_vsize = kUserVirtSize,
        .mem_regions = g_mem_regions,
        .mem_region_count = g_mem_region_count,
        .modules = g_boot_modules,
        .module_count = mod_count,
        .cpu_count = 1,
        .idle_ticks = true,
        .console_kind = abi::kConsoleZ8530Sun4m,
        .console_io_port = 0,
        .console_irq = 12u,
        .reserved_pad = 0,
        .console_phys = kZs0Base,
        .blk_mmio_phys = 0,
        .net_mmio_phys = 0,
        .blk_io_port = 0,
        .net_io_port = 0,
        .blk_irq = 0,
        .net_irq = 0,
        .arch_name = "sparc",
        .platform_name = "sun4m",
        .call_frame = 32, // struct-return + 6 register arg slots above the 64-byte save area
        .cmdline = g_cmdline[0] ? g_cmdline : nullptr,
        .platform_devices = g_platform_dev_count ? g_platform_devs : nullptr,
        .platform_device_count = static_cast<uint32_t>(g_platform_dev_count),
    };

    kern_main(ops, boot);
}
