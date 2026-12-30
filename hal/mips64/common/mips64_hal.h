// Shared MIPS64 SGI HAL core (TLB, CP0 timer, FPU, traps, ARCS SPB, usercopy)
// Shared by SGI O2 (IP32) and SGI Octane (IP30).
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#pragma once

#include "abi/ring.h"
#include "hal/hal.h"
#include "../../common/aspace_registry.h"
#include "../../common/boot_mods.h"
#include "../../common/percpu.h"
#include "../../common/rtc.h"
#include "../../common/usercopy.h"

extern "C" {
extern char _kernel_end[];

void hal_xtlb_refill();
void hal_vec_general();
void hal_wait_for_interrupt();

struct TrapFrame {
    uint64_t gpr[32];
    uint64_t lo;
    uint64_t hi;
    uint64_t epc;
    uint64_t status;
    uint64_t cause;
    uint64_t badvaddr;
};

static_assert(sizeof(TrapFrame) <= sizeof(hal::TaskContext), "TaskContext too small");

// Software page table chunks of the loaded address space, read by the refill handler
// in trap.S: each 4 KiB chunk holds the EntryLo values of 2 MiB of the user window.
uint64_t* g_cur_pt[2];

[[noreturn]] void hal_enter_user_mode_asm(const TrapFrame* frame);
}

namespace mips64_hal {

constexpr uint64_t kKseg0Base       = 0xFFFFFFFF80000000ULL;
constexpr uint64_t kKseg1Base       = 0xFFFFFFFFA0000000ULL;
constexpr uint64_t kKseg0Size       = 0x20000000ULL;
constexpr uint64_t kXkphysUncached  = 0x9000000000000000ULL;
constexpr uint64_t kXkphysCached    = 0xA800000000000000ULL;

constexpr uint32_t kArcsSpbMagic    = 0x53435241u; // "ARCS"

// 64-bit XUSEG user window (matches user/user64.ld).
constexpr uintptr_t kUserVirtBase   = 0x0000001000000000ULL;
constexpr size_t    kUserVirtSize   = 4 * 1024 * 1024;
constexpr size_t    kPtPerChunk     = 4096 / sizeof(uint64_t);
constexpr size_t    kPtChunks       = (kUserVirtSize >> 12) / kPtPerChunk;
static_assert(kPtChunks == sizeof(g_cur_pt) / sizeof(g_cur_pt[0]), "trap.S refill chunk layout");

constexpr uint64_t kAsidMask        = 0xFF;

// Platform hooks supplied by IP32 / IP30 before calling init_common().
struct PlatformHooks {
    uint64_t phys_direct_base = kKseg0Base;
    uint64_t phys_direct_limit = kKseg0Size;
    uint64_t user_status_im = (1ULL << 15); // Default: IM7 (CP0_Compare)
    uintptr_t arcs_spb_addr = 0xFFFFFFFF80001000ULL;
    void (*on_timer_poll)() = nullptr;
    void (*on_platform_irq)(uint64_t cause) = nullptr;
};

struct AspaceRec {
    uint64_t* pt[kPtChunks];
    uint64_t asid;
};

struct State {
    PlatformHooks plat{};
    bool rm5200 = false;
    uint32_t last_count = 0;
    uint64_t count_hi = 0;
    uint32_t compare_target = 0;

    hal::AspaceRegistry<AspaceRec> aspaces;
    uint64_t asid_gen = kAsidMask + 1;
    uint64_t asid_next = 1;
    hal::AspaceId loaded_aspace = hal::kInvalidAspace;

    const hal::KernelCallbacks* callbacks = nullptr;
    TrapFrame* current_task = nullptr;
    hal::TaskContext* current_ctx = nullptr;
    hal::AspaceId current_aspace = hal::kInvalidAspace;
};

inline State g_state;
alignas(16) inline const uint8_t g_zero_fpu[544]{};

constexpr hal::RegDesc kCtxRegs[] = {
    {"pc",     static_cast<uint16_t>(__builtin_offsetof(TrapFrame, epc)),      8, hal::RegRole::kPc},
    {"sp",     static_cast<uint16_t>(__builtin_offsetof(TrapFrame, gpr[29])),  8, hal::RegRole::kSp},
    {"s8",     static_cast<uint16_t>(__builtin_offsetof(TrapFrame, gpr[30])),  8, hal::RegRole::kFp},
    {"ra",     static_cast<uint16_t>(__builtin_offsetof(TrapFrame, gpr[31])),  8, hal::RegRole::kRa},
    {"at",     static_cast<uint16_t>(__builtin_offsetof(TrapFrame, gpr[1])),   8, hal::RegRole::kGp},
    {"v0",     static_cast<uint16_t>(__builtin_offsetof(TrapFrame, gpr[2])),   8, hal::RegRole::kGp},
    {"v1",     static_cast<uint16_t>(__builtin_offsetof(TrapFrame, gpr[3])),   8, hal::RegRole::kGp},
    {"a0",     static_cast<uint16_t>(__builtin_offsetof(TrapFrame, gpr[4])),   8, hal::RegRole::kGp},
    {"a1",     static_cast<uint16_t>(__builtin_offsetof(TrapFrame, gpr[5])),   8, hal::RegRole::kGp},
    {"a2",     static_cast<uint16_t>(__builtin_offsetof(TrapFrame, gpr[6])),   8, hal::RegRole::kGp},
    {"a3",     static_cast<uint16_t>(__builtin_offsetof(TrapFrame, gpr[7])),   8, hal::RegRole::kGp},
    {"a4",     static_cast<uint16_t>(__builtin_offsetof(TrapFrame, gpr[8])),   8, hal::RegRole::kGp},
    {"a5",     static_cast<uint16_t>(__builtin_offsetof(TrapFrame, gpr[9])),   8, hal::RegRole::kGp},
    {"a6",     static_cast<uint16_t>(__builtin_offsetof(TrapFrame, gpr[10])),  8, hal::RegRole::kGp},
    {"a7",     static_cast<uint16_t>(__builtin_offsetof(TrapFrame, gpr[11])),  8, hal::RegRole::kGp},
    {"t0",     static_cast<uint16_t>(__builtin_offsetof(TrapFrame, gpr[12])),  8, hal::RegRole::kGp},
    {"t1",     static_cast<uint16_t>(__builtin_offsetof(TrapFrame, gpr[13])),  8, hal::RegRole::kGp},
    {"t2",     static_cast<uint16_t>(__builtin_offsetof(TrapFrame, gpr[14])),  8, hal::RegRole::kGp},
    {"t3",     static_cast<uint16_t>(__builtin_offsetof(TrapFrame, gpr[15])),  8, hal::RegRole::kGp},
    {"s0",     static_cast<uint16_t>(__builtin_offsetof(TrapFrame, gpr[16])),  8, hal::RegRole::kGp},
    {"s1",     static_cast<uint16_t>(__builtin_offsetof(TrapFrame, gpr[17])),  8, hal::RegRole::kGp},
    {"s2",     static_cast<uint16_t>(__builtin_offsetof(TrapFrame, gpr[18])),  8, hal::RegRole::kGp},
    {"s3",     static_cast<uint16_t>(__builtin_offsetof(TrapFrame, gpr[19])),  8, hal::RegRole::kGp},
    {"s4",     static_cast<uint16_t>(__builtin_offsetof(TrapFrame, gpr[20])),  8, hal::RegRole::kGp},
    {"s5",     static_cast<uint16_t>(__builtin_offsetof(TrapFrame, gpr[21])),  8, hal::RegRole::kGp},
    {"s6",     static_cast<uint16_t>(__builtin_offsetof(TrapFrame, gpr[22])),  8, hal::RegRole::kGp},
    {"s7",     static_cast<uint16_t>(__builtin_offsetof(TrapFrame, gpr[23])),  8, hal::RegRole::kGp},
    {"t8",     static_cast<uint16_t>(__builtin_offsetof(TrapFrame, gpr[24])),  8, hal::RegRole::kGp},
    {"t9",     static_cast<uint16_t>(__builtin_offsetof(TrapFrame, gpr[25])),  8, hal::RegRole::kGp},
    {"k0",     static_cast<uint16_t>(__builtin_offsetof(TrapFrame, gpr[26])),  8, hal::RegRole::kGp},
    {"k1",     static_cast<uint16_t>(__builtin_offsetof(TrapFrame, gpr[27])),  8, hal::RegRole::kGp},
    {"gp",     static_cast<uint16_t>(__builtin_offsetof(TrapFrame, gpr[28])),  8, hal::RegRole::kGp},
    {"lo",     static_cast<uint16_t>(__builtin_offsetof(TrapFrame, lo)),       8, hal::RegRole::kGp},
    {"hi",     static_cast<uint16_t>(__builtin_offsetof(TrapFrame, hi)),       8, hal::RegRole::kGp},
    {"status", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, status)),   8, hal::RegRole::kStatus, 0},
    {"cause",  static_cast<uint16_t>(__builtin_offsetof(TrapFrame, cause)),    8, hal::RegRole::kStatus, 0},
    {"badva",  static_cast<uint16_t>(__builtin_offsetof(TrapFrame, badvaddr)), 8, hal::RegRole::kStatus, 0},
};

inline bool ctx_reg(const hal::TaskContext* ctx, uint32_t idx, hal::CtxReg& out) {
    return hal::ctx_reg_from_table(kCtxRegs, sizeof(kCtxRegs) / sizeof(kCtxRegs[0]), ctx, idx, out);
}
inline bool ctx_set_reg(hal::TaskContext* ctx, uint32_t idx, hal::Word value) {
    return hal::ctx_set_reg_from_table(kCtxRegs, sizeof(kCtxRegs) / sizeof(kCtxRegs[0]), ctx, idx, value);
}

inline uintptr_t direct_ptr(hal::PhysAddr pa) {
    return pa < g_state.plat.phys_direct_limit ? static_cast<uintptr_t>(g_state.plat.phys_direct_base + pa) : 0;
}

inline hal::PhysAddr virt_to_phys(uintptr_t va) {
    return static_cast<hal::PhysAddr>(va - g_state.plat.phys_direct_base);
}

inline uint32_t cp0_read_count() {
    uint32_t v;
    asm volatile("mfc0 %0, $9" : "=r"(v));
    return v;
}

inline void cp0_write_compare(uint32_t v) {
    g_state.compare_target = v;
    asm volatile("mtc0 %0, $11; nop; nop" : : "r"(v));
}

inline uint64_t timer_now() {
    const uint32_t cur = cp0_read_count();
    if (cur < g_state.last_count) g_state.count_hi += (1ULL << 32);
    g_state.last_count = cur;
    return g_state.count_hi | cur;
}

inline void timer_set_next(uint64_t deadline_ticks) {
    const uint64_t now = timer_now();
    constexpr uint64_t kMinDelta = 500'000ULL;
    uint64_t delta = (deadline_ticks > now) ? (deadline_ticks - now) : kMinDelta;
    if (delta < kMinDelta) delta = kMinDelta;
    if (delta > 0x7FFFFFFFULL) delta = 0x7FFFFFFFULL;
    cp0_write_compare(static_cast<uint32_t>(now + delta));
}

// Install a 64-bit jump trampoline at an exception vector (supports both KSEG0 and XKPHYS handlers).
inline void install_vector(uintptr_t vec_addr, void (*handler)()) {
    const uint64_t addr = static_cast<uint64_t>(reinterpret_cast<uintptr_t>(handler));
    auto* dst = reinterpret_cast<volatile uint32_t*>(vec_addr);
    if ((addr >> 32) == 0xFFFFFFFFULL && (addr & 0x80000000ULL) != 0) {
        // Sign-extended 32-bit KSEG0 address: 4-instruction trampoline.
        dst[0] = 0x3C1A0000u | static_cast<uint32_t>((addr >> 16) & 0xFFFFu); // lui $k0, hi
        dst[1] = 0x375A0000u | static_cast<uint32_t>(addr & 0xFFFFu);         // ori $k0, $k0, lo
        dst[2] = 0x03400008u;                                                 // jr $k0
        dst[3] = 0x00000000u;                                                 // nop
    } else {
        // Full 64-bit XKPHYS address: 8-instruction trampoline (fits in 0x80-byte vector slot).
        dst[0] = 0x3C1A0000u | static_cast<uint32_t>((addr >> 48) & 0xFFFFu); // lui   $k0, bits[63:48]
        dst[1] = 0x375A0000u | static_cast<uint32_t>((addr >> 32) & 0xFFFFu); // ori   $k0, $k0, bits[47:32]
        dst[2] = 0x001AD438u;                                                 // dsll  $k0, $k0, 16
        dst[3] = 0x375A0000u | static_cast<uint32_t>((addr >> 16) & 0xFFFFu); // ori   $k0, $k0, bits[31:16]
        dst[4] = 0x001AD438u;                                                 // dsll  $k0, $k0, 16
        dst[5] = 0x375A0000u | static_cast<uint32_t>(addr & 0xFFFFu);         // ori   $k0, $k0, bits[15:0]
        dst[6] = 0x03400008u;                                                 // jr    $k0
        dst[7] = 0x00000000u;                                                 // nop
    }
    asm volatile("sync" ::: "memory");
}

inline uint32_t tlb_entries() { return g_state.rm5200 ? 48 : 64; }

inline void tlb_flush_all() {
    for (uint32_t i = 0; i < tlb_entries(); ++i) {
        const uint64_t dummy_hi = kKseg0Base + (static_cast<uint64_t>(i) << 13);
        asm volatile(
            "dmtc0 %0, $10\n"
            "dmtc0 $zero, $2\n"
            "dmtc0 $zero, $3\n"
            "mtc0  %1, $0\n"
            "nop; nop\n"
            "tlbwi\n"
            "nop; nop\n"
            :
            : "r"(dummy_hi), "r"(i)
            : "memory");
    }
}

inline void tlb_init() {
    uint32_t prid;
    asm volatile("mfc0 %0, $15" : "=r"(prid));
    g_state.rm5200 = ((prid >> 8) & 0xffu) == 0x28;
    asm volatile("mtc0 $zero, $5" ::: "memory"); // CP0_PageMask = 0 (4 KiB pages)
    asm volatile("mtc0 $zero, $6" ::: "memory"); // CP0_Wired = 0
    tlb_flush_all();
}

inline bool asid_live(const AspaceRec* r) { return r->asid != 0 && (r->asid & ~kAsidMask) == g_state.asid_gen; }

inline uint64_t asid_get(AspaceRec* r) {
    if (!asid_live(r)) {
        if (g_state.asid_next > kAsidMask) {
            g_state.asid_gen += kAsidMask + 1;
            g_state.asid_next = 1;
            tlb_flush_all();
        }
        r->asid = g_state.asid_gen | g_state.asid_next++;
    }
    return r->asid & kAsidMask;
}

inline uint64_t& pte(AspaceRec* r, size_t idx) { return r->pt[idx / kPtPerChunk][idx % kPtPerChunk]; }

inline void free_pt(AspaceRec* r) {
    for (size_t i = 0; i < kPtChunks; ++i) {
        if (r->pt[i] && g_state.callbacks && g_state.callbacks->free_pt_page)
            g_state.callbacks->free_pt_page(virt_to_phys(reinterpret_cast<uintptr_t>(r->pt[i])));
        r->pt[i] = nullptr;
    }
}

inline hal::AspaceId aspace_create() {
    const hal::AspaceId id = g_state.aspaces.alloc();
    if (id == hal::kInvalidAspace) return id;
    AspaceRec* r = g_state.aspaces.get(id);
    for (size_t i = 0; i < kPtChunks; ++i) {
        const hal::PhysAddr pa = g_state.callbacks && g_state.callbacks->alloc_pt_page ? g_state.callbacks->alloc_pt_page() : 0;
        r->pt[i] = reinterpret_cast<uint64_t*>(pa ? direct_ptr(pa) : 0);
        if (!r->pt[i]) {
            if (pa && g_state.callbacks->free_pt_page) g_state.callbacks->free_pt_page(pa);
            free_pt(r);
            g_state.aspaces.release(id);
            return hal::kInvalidAspace;
        }
        for (size_t p = 0; p < kPtPerChunk; ++p) r->pt[i][p] = 0;
    }
    return id;
}

inline void tlb_flush_asid(uint64_t asid) {
    uint64_t saved_hi = 0;
    asm volatile("dmfc0 %0, $10" : "=r"(saved_hi));
    for (uint32_t idx = 0; idx < tlb_entries(); ++idx) {
        uint64_t ehi = 0;
        asm volatile(
            "mtc0 %1, $0\n"
            "nop; nop\n"
            "tlbr\n"
            "nop; nop\n"
            "dmfc0 %0, $10\n"
            : "=r"(ehi)
            : "r"(idx)
            : "memory");
        if ((ehi & kAsidMask) == asid) {
            const uint64_t dummy_hi = kKseg0Base + (static_cast<uint64_t>(idx) << 13);
            asm volatile(
                "dmtc0 %0, $10\n"
                "dmtc0 $zero, $2\n"
                "dmtc0 $zero, $3\n"
                "nop; nop\n"
                "tlbwi\n"
                "nop; nop\n"
                :
                : "r"(dummy_hi)
                : "memory");
        }
    }
    asm volatile("dmtc0 %0, $10; nop; nop" : : "r"(saved_hi) : "memory");
}

inline void aspace_destroy(hal::AspaceId aspace) {
    AspaceRec* r = g_state.aspaces.get(aspace);
    if (!r) return;
    if (g_state.loaded_aspace == aspace) {
        g_state.loaded_aspace = hal::kInvalidAspace;
        for (size_t i = 0; i < kPtChunks; ++i) g_cur_pt[i] = nullptr;
    }
    if (g_state.current_aspace == aspace) g_state.current_aspace = hal::kInvalidAspace;
    if (asid_live(r)) tlb_flush_asid(r->asid & kAsidMask);
    free_pt(r);
    g_state.aspaces.release(aspace);
}

inline bool aspace_query_page(hal::AspaceId aspace, hal::VirtAddr va, hal::PhysAddr* out_pa, uint32_t* out_flags) {
    AspaceRec* r = g_state.aspaces.get(aspace);
    if (!r) return false;
    if ((va & 0xFFF) != 0 || va < kUserVirtBase || va >= kUserVirtBase + kUserVirtSize) return false;
    const uint64_t lo = pte(r, static_cast<size_t>((va - kUserVirtBase) >> 12));
    if ((lo & (1ULL << 1)) == 0) return false;
    if (out_pa) *out_pa = static_cast<hal::PhysAddr>((lo >> 6) << 12);
    if (out_flags) {
        *out_flags = hal::kMapRead | hal::kMapExec | ((lo & (1ULL << 2)) ? hal::kMapWrite : 0u) |
                     (((lo >> 3) & 7ULL) == 2ULL ? hal::kMapDevice : 0u);
    }
    return true;
}

inline bool aspace_map_page(hal::AspaceId aspace, hal::VirtAddr va, hal::PhysAddr pa, uint32_t flags) {
    AspaceRec* r = g_state.aspaces.get(aspace);
    if (!r) return false;
    if (va < kUserVirtBase || va >= kUserVirtBase + kUserVirtSize) return false;
    const size_t idx = static_cast<size_t>((va - kUserVirtBase) >> 12);

    if (flags == 0 || (flags & hal::kMapProtNone) != 0) {
        pte(r, idx) = 0;
    } else {
        const uint64_t cca = (flags & hal::kMapDevice) ? 2ULL : 3ULL;
        const uint64_t dirty = (flags & hal::kMapWrite) ? (1ULL << 2) : 0ULL;
        pte(r, idx) = ((pa >> 12) << 6) | (cca << 3) | dirty | (1ULL << 1);
    }
    if (!asid_live(r)) return true;

    const uint64_t entry_hi = (static_cast<uint64_t>(va) & ~0x1FFFULL) | (r->asid & kAsidMask);
    const size_t even_idx = idx & ~static_cast<size_t>(1);
    const uint64_t lo0 = pte(r, even_idx), lo1 = pte(r, even_idx + 1);

    uint64_t saved_hi = 0;
    int32_t probe_idx = -1;
    asm volatile(
        "dmfc0 %0, $10\n"
        "dmtc0 %2, $10\n"
        "nop; nop\n"
        "tlbp\n"
        "nop; nop\n"
        "mfc0  %1, $0\n"
        : "=&r"(saved_hi), "=&r"(probe_idx)
        : "r"(entry_hi)
        : "memory");
    if (probe_idx >= 0) {
        asm volatile(
            "dmtc0 %0, $2\n"
            "dmtc0 %1, $3\n"
            "nop; nop\n"
            "tlbwi\n"
            "nop; nop\n"
            :
            : "r"(lo0), "r"(lo1)
            : "memory");
    }
    asm volatile("dmtc0 %0, $10; nop; nop" : : "r"(saved_hi) : "memory");
    return true;
}

inline void aspace_switch(hal::AspaceId aspace) {
    AspaceRec* r = g_state.aspaces.get(aspace);
    if (!r) return;
    g_state.current_aspace = aspace;
    if (g_state.loaded_aspace == aspace) return;
    g_state.loaded_aspace = aspace;
    const uint64_t entry_hi = asid_get(r);
    for (size_t i = 0; i < kPtChunks; ++i) g_cur_pt[i] = r->pt[i];
    asm volatile("dmtc0 %0, $10; nop; nop" : : "r"(entry_hi) : "memory");
}

inline void phys_write(hal::PhysAddr pa, const void* src, size_t len) {
    hal::phys_write_bytes(pa, src, len, direct_ptr);
    asm volatile("sync" ::: "memory");
}

inline void phys_zero(hal::PhysAddr pa, size_t len) {
    hal::phys_zero_bytes(pa, len, direct_ptr);
}

inline void icache_sync(hal::PhysAddr pa, size_t len) {
    uint32_t config = 0, prid = 0;
    asm volatile("mfc0 %0, $16; mfc0 %1, $15" : "=r"(config), "=r"(prid));
    const bool r10000 = (prid >> 8 & 0xFFu) < 0x10;
    const uint32_t size = 4096u << (config >> (r10000 ? 29 : 9) & 7u);
    const uintptr_t base = g_state.plat.phys_direct_base;
    const uintptr_t start = base + (pa & ~hal::PhysAddr{15}), end = base + pa + len;
    for (uintptr_t a = start; a < end; a += 16)
        asm volatile(".set push; .set mips3; cache 0x15, 0(%0); .set pop" : : "r"(a) : "memory");
    for (uintptr_t a = base; a < base + size; a += 16)
        asm volatile(".set push; .set mips3; cache 0, 0(%0); cache 0, 1(%0); .set pop" : : "r"(a) : "memory");
    asm volatile("sync" ::: "memory");
}

inline bool translate_user_page(hal::VirtAddr va, bool write, hal::PhysAddr* pa_out) {
    AspaceRec* r = g_state.aspaces.get(g_state.current_aspace);
    if (!r) return false;
    if (va < kUserVirtBase || va >= kUserVirtBase + kUserVirtSize) return false;
    const uint64_t entry_lo = pte(r, static_cast<size_t>((va - kUserVirtBase) >> 12));
    if ((entry_lo & 2ULL) == 0) return false;
    if (((entry_lo >> 3) & 7ULL) == 2ULL) return false; // reject uncached device MMIO
    if (write && (entry_lo & 4ULL) == 0) return false;
    *pa_out = (entry_lo >> 6) << 12;
    return true;
}

inline bool copy_from_user(void* dst, hal::VirtAddr src_user, size_t len) {
    return hal::user_range_valid(src_user, len, kUserVirtBase, kUserVirtSize) &&
           hal::copy_from_user_pages<4096u>(dst, src_user, len, translate_user_page, direct_ptr);
}

inline bool copy_to_user(hal::VirtAddr dst_user, const void* src, size_t len) {
    return hal::user_range_valid(dst_user, len, kUserVirtBase, kUserVirtSize) &&
           hal::copy_to_user_pages<4096u>(dst_user, src, len, translate_user_page, direct_ptr);
}

inline void register_callbacks(const hal::KernelCallbacks* callbacks) {
    g_state.callbacks = callbacks;
    g_state.aspaces.init(callbacks, direct_ptr, 0);
}

inline void task_init_context(hal::TaskContext* ctx, hal::VirtAddr entry, hal::VirtAddr user_sp, hal::Word arg0) {
    auto* f = reinterpret_cast<TrapFrame*>(ctx->storage);
    auto* bytes = reinterpret_cast<uint8_t*>(f);
    for (size_t i = 0; i < sizeof(TrapFrame); ++i) bytes[i] = 0;
    ctx->fpu_valid = 0;
    ctx->tls = 0;
    const uint64_t user_status = (1ULL << 29) | (1ULL << 26) | g_state.plat.user_status_im |
                                 (1ULL << 7) | (1ULL << 5) | (2ULL << 3) | (1ULL << 1) | (1ULL << 0);
    f->gpr[4]  = static_cast<uint64_t>(arg0);
    f->gpr[25] = static_cast<uint64_t>(entry);
    f->gpr[29] = static_cast<uint64_t>(user_sp);
    f->epc     = static_cast<uint64_t>(entry);
    f->status  = user_status;
}

inline hal::Word ctx_get_retval(const hal::TaskContext* ctx) {
    return static_cast<hal::Word>(reinterpret_cast<const TrapFrame*>(ctx)->gpr[2]);
}
inline void ctx_set_retval(hal::TaskContext* ctx, hal::Word value) {
    reinterpret_cast<TrapFrame*>(ctx)->gpr[2] = value;
}
inline void task_grant_io(hal::TaskContext*) {}

inline void fpu_save(uint8_t* p) {
    uint32_t st = 0, st_fp = 0, fcsr = 0;
    asm volatile(
        ".set push\n.set hardfloat\n.set fp=64\n"
        "mfc0 %[st], $12\nor %[st_fp], %[st], %[mask]\nmtc0 %[st_fp], $12\nnop; nop; nop; nop\n"
        "sdc1 $f0,   0(%[p])\n"  "sdc1 $f1,   8(%[p])\n"  "sdc1 $f2,  16(%[p])\n"  "sdc1 $f3,  24(%[p])\n"
        "sdc1 $f4,  32(%[p])\n"  "sdc1 $f5,  40(%[p])\n"  "sdc1 $f6,  48(%[p])\n"  "sdc1 $f7,  56(%[p])\n"
        "sdc1 $f8,  64(%[p])\n"  "sdc1 $f9,  72(%[p])\n"  "sdc1 $f10, 80(%[p])\n"  "sdc1 $f11, 88(%[p])\n"
        "sdc1 $f12, 96(%[p])\n"  "sdc1 $f13,104(%[p])\n"  "sdc1 $f14,112(%[p])\n"  "sdc1 $f15,120(%[p])\n"
        "sdc1 $f16,128(%[p])\n"  "sdc1 $f17,136(%[p])\n"  "sdc1 $f18,144(%[p])\n"  "sdc1 $f19,152(%[p])\n"
        "sdc1 $f20,160(%[p])\n"  "sdc1 $f21,168(%[p])\n"  "sdc1 $f22,176(%[p])\n"  "sdc1 $f23,184(%[p])\n"
        "sdc1 $f24,192(%[p])\n"  "sdc1 $f25,200(%[p])\n"  "sdc1 $f26,208(%[p])\n"  "sdc1 $f27,216(%[p])\n"
        "sdc1 $f28,224(%[p])\n"  "sdc1 $f29,232(%[p])\n"  "sdc1 $f30,240(%[p])\n"  "sdc1 $f31,248(%[p])\n"
        "cfc1 %[fcsr], $31\nsw %[fcsr], 256(%[p])\n"
        "mtc0 %[st], $12\nnop; nop; nop; nop\n.set pop\n"
        : [st] "=&r"(st), [st_fp] "=&r"(st_fp), [fcsr] "=&r"(fcsr)
        : [p] "r"(p), [mask] "r"((1u << 29) | (1u << 26))
        : "memory");
}

inline void fpu_restore(const uint8_t* p) {
    uint32_t st = 0, st_fp = 0, fcsr = 0;
    asm volatile(
        ".set push\n.set hardfloat\n.set fp=64\n"
        "mfc0 %[st], $12\nor %[st_fp], %[st], %[mask]\nmtc0 %[st_fp], $12\nnop; nop; nop; nop\n"
        "ldc1 $f0,   0(%[p])\n"  "ldc1 $f1,   8(%[p])\n"  "ldc1 $f2,  16(%[p])\n"  "ldc1 $f3,  24(%[p])\n"
        "ldc1 $f4,  32(%[p])\n"  "ldc1 $f5,  40(%[p])\n"  "ldc1 $f6,  48(%[p])\n"  "ldc1 $f7,  56(%[p])\n"
        "ldc1 $f8,  64(%[p])\n"  "ldc1 $f9,  72(%[p])\n"  "ldc1 $f10, 80(%[p])\n"  "ldc1 $f11, 88(%[p])\n"
        "ldc1 $f12, 96(%[p])\n"  "ldc1 $f13,104(%[p])\n"  "ldc1 $f14,112(%[p])\n"  "ldc1 $f15,120(%[p])\n"
        "ldc1 $f16,128(%[p])\n"  "ldc1 $f17,136(%[p])\n"  "ldc1 $f18,144(%[p])\n"  "ldc1 $f19,152(%[p])\n"
        "ldc1 $f20,160(%[p])\n"  "ldc1 $f21,168(%[p])\n"  "ldc1 $f22,176(%[p])\n"  "ldc1 $f23,184(%[p])\n"
        "ldc1 $f24,192(%[p])\n"  "ldc1 $f25,200(%[p])\n"  "ldc1 $f26,208(%[p])\n"  "ldc1 $f27,216(%[p])\n"
        "ldc1 $f28,224(%[p])\n"  "ldc1 $f29,232(%[p])\n"  "ldc1 $f30,240(%[p])\n"  "ldc1 $f31,248(%[p])\n"
        "lw %[fcsr], 256(%[p])\nctc1 %[fcsr], $31\n"
        "mtc0 %[st], $12\nnop; nop; nop; nop\n.set pop\n"
        : [st] "=&r"(st), [st_fp] "=&r"(st_fp), [fcsr] "=&r"(fcsr)
        : [p] "r"(p), [mask] "r"((1u << 29) | (1u << 26))
        : "memory");
}

inline void ctx_store(hal::TaskContext* ctx) {
    if (!ctx || g_state.current_ctx != ctx) return;
    fpu_save(ctx->fpu);
    ctx->fpu_valid = 1;
}
inline void ctx_load(const hal::TaskContext* ctx) {
    if (!ctx || g_state.current_ctx != ctx) return;
    fpu_restore(ctx->fpu_valid ? ctx->fpu : g_zero_fpu);
}
inline void ctx_set_tls(hal::TaskContext* ctx, hal::Word tls) {
    ctx_store(ctx);
    ctx->tls = tls;
    ctx_load(ctx);
}
inline hal::Word ctx_get_tls(const hal::TaskContext* ctx) { return ctx->tls; }

inline void task_set_current(hal::TaskContext* ctx, hal::AspaceId aspace) {
    const bool changed = g_state.current_ctx != ctx;
    if (changed) ctx_store(g_state.current_ctx);
    g_state.current_ctx = ctx;
    if (changed) ctx_load(ctx);
    g_state.current_task = ctx ? reinterpret_cast<TrapFrame*>(ctx->storage) : nullptr;
    g_state.current_aspace = aspace;
    aspace_switch(aspace);
}

[[noreturn]] inline void task_run_current() {
    aspace_switch(g_state.current_aspace);
    hal_enter_user_mode_asm(g_state.current_task);
}

inline hal::CpuId current_cpu_id() { return 0; }
inline const char* cpu_start(hal::CpuId, void (*)(hal::CpuId)) { return "single CPU platform"; }
inline void ipi_send(hal::CpuId) {}
[[noreturn]] inline void halt() { for (;;) {} }
[[noreturn]] inline void cpu_idle() { halt(); }

inline void timer_tick() {
    if (g_state.plat.on_timer_poll) g_state.plat.on_timer_poll();
    if (g_state.callbacks && g_state.callbacks->on_timer_tick) g_state.callbacks->on_timer_tick();
}

inline void wait_for_interrupt() {
    if (g_state.rm5200) {
        hal_wait_for_interrupt();
    } else {
        while (static_cast<int32_t>(cp0_read_count() - g_state.compare_target) < 0) {}
    }
    timer_tick();
}

[[noreturn]] inline void arcs_shutdown() {
    const auto* spb = reinterpret_cast<const volatile uint32_t*>(g_state.plat.arcs_spb_addr);
    if (spb[0] == kArcsSpbMagic) {
        const uint32_t fw_vec_32 = spb[8];
        const uintptr_t fw_vec = static_cast<uintptr_t>(static_cast<int32_t>(fw_vec_32));
        const uint32_t powerdown_32 = reinterpret_cast<const volatile uint32_t*>(fw_vec)[4];
        const uintptr_t powerdown_addr = static_cast<uintptr_t>(static_cast<int32_t>(powerdown_32));
        reinterpret_cast<void (*)()>(powerdown_addr)();
    }
    halt();
}

struct ArcsMemDesc {
    uint32_t type;
    uint32_t base_page;
    uint32_t page_count;
};

inline void arcs_discover_memory(hal::MemMap& mem, uint64_t kern_end_pa) {
    const auto* spb = reinterpret_cast<const volatile uint32_t*>(g_state.plat.arcs_spb_addr);
    if (spb[0] == kArcsSpbMagic) {
        const uint32_t fw_vec_32 = spb[8];
        const uintptr_t fw_vec = static_cast<uintptr_t>(static_cast<int32_t>(fw_vec_32));
        const uint32_t get_mem_32 = reinterpret_cast<const volatile uint32_t*>(fw_vec)[0x48 / 4];
        const uintptr_t get_mem_addr = static_cast<uintptr_t>(static_cast<int32_t>(get_mem_32));
        using GetMemFn = const ArcsMemDesc* (*)(const ArcsMemDesc*);
        auto get_mem_desc = reinterpret_cast<GetMemFn>(get_mem_addr);

        const ArcsMemDesc* desc = nullptr;
        while ((desc = get_mem_desc(desc)) != nullptr) {
            if (desc->type == 2 && desc->page_count > 0) {
                uint64_t base = static_cast<uint64_t>(desc->base_page) * 4096ULL;
                uint64_t end  = base + static_cast<uint64_t>(desc->page_count) * 4096ULL;
                if (end <= kern_end_pa) continue;
                if (base < kern_end_pa) base = kern_end_pa;
                if (end > base) mem.add(base, end - base);
            }
        }
    }
}

inline void init_common(const PlatformHooks& hooks) {
    g_state.plat = hooks;
    tlb_init();
    install_vector(kKseg0Base + 0x0000, hal_xtlb_refill);
    install_vector(kKseg0Base + 0x0080, hal_xtlb_refill);
    install_vector(kKseg0Base + 0x0180, hal_vec_general);
}

} // namespace mips64_hal

extern "C" void hal_trap_handler(TrapFrame* frame) {
    using namespace mips64_hal;
    const bool from_user = ((frame->status >> 3) & 3u) == 2u;
    if (from_user && g_state.current_task) *g_state.current_task = *frame;
    TrapFrame* caller = from_user ? g_state.current_task : nullptr;

    const uint32_t exc_code = static_cast<uint32_t>((frame->cause >> 2) & 0x1Fu);

    if (exc_code == 0) { // Hardware Interrupt
        if ((frame->cause & (1ULL << 15)) != 0) {
            timer_tick();
        }
        if (g_state.plat.on_platform_irq) {
            g_state.plat.on_platform_irq(frame->cause);
        }
        if (from_user && g_state.current_task) *frame = *g_state.current_task;
        return;
    }

    if (exc_code == 8 && (frame->cause >> 31 & 1u) == 0) { // Syscall (not in branch delay slot)
        frame->epc += 4;
        if (caller) caller->epc = frame->epc;
        if (g_state.callbacks && g_state.callbacks->on_syscall) {
            const intptr_t res = g_state.callbacks->on_syscall(
                static_cast<hal::Word>(frame->gpr[2]),
                static_cast<hal::Word>(frame->gpr[4]),
                static_cast<hal::Word>(frame->gpr[5]),
                static_cast<hal::Word>(frame->gpr[6]));
            if (caller && g_state.current_task == caller) caller->gpr[2] = static_cast<uint64_t>(res);
            else if (!caller) frame->gpr[2] = static_cast<uint64_t>(res);
        } else if (caller && g_state.current_task == caller) {
            caller->gpr[2] = static_cast<uint64_t>(-1);
        }
        if (from_user && g_state.current_task) *frame = *g_state.current_task;
        if (static_cast<int32_t>(cp0_read_count() - g_state.compare_target) >= 0) {
            timer_tick();
            if (from_user && g_state.current_task) *frame = *g_state.current_task;
        }
        return;
    }

    if (!from_user) halt();

    if (exc_code == 10 && g_state.current_ctx && (frame->cause >> 31 & 1u) == 0) {
        uint32_t insn = 0;
        if (copy_from_user(&insn, static_cast<hal::VirtAddr>(frame->epc), sizeof(insn)) && (insn & 0xFFE0FFFFu) == 0x7C00E83Bu) {
            if (const uint32_t rt = insn >> 16 & 31u) frame->gpr[rt] = static_cast<uint64_t>(g_state.current_ctx->tls);
            frame->epc += 4;
            *g_state.current_task = *frame;
            return;
        }
    }

    if (exc_code == 9 && caller && g_state.callbacks && g_state.callbacks->on_debug_trap &&
        g_state.callbacks->on_debug_trap(hal::DebugTrap::kBreakpoint)) {
        *frame = *g_state.current_task;
        return;
    }

    if (g_state.callbacks && g_state.callbacks->on_user_fault) {
        g_state.callbacks->on_user_fault(
            static_cast<hal::Word>(exc_code),
            static_cast<hal::VirtAddr>(frame->epc),
            static_cast<hal::VirtAddr>(frame->badvaddr));
        if (g_state.current_task) {
            *frame = *g_state.current_task;
            return;
        }
    }
    halt();
}
