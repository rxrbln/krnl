// Shared Motorola 68030/68040 MMU, trap dispatch, and task context layer
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "hal/hal.h"
#include "abi/ring.h"
#include "../../common/aspace_registry.h"
#include "../../common/usercopy.h"

extern "C" {

struct TrapFrame32 {
    uint32_t d[8];       // d0..d7
    uint32_t a[7];       // a0..a6
    uint32_t usp;        // user stack pointer
    uint32_t pc;         // saved PC
    uint16_t sr;         // saved SR
    uint16_t fmt_vec;    // hardware (format << 12) | (vector * 4)
    uint32_t fault_addr; // fault VA for bus/access error
    uint32_t ssw;        // Special Status Word
    uint32_t tls;        // user TLS pointer
    uint32_t is_write;   // 1 if write fault
    uint32_t pad[2];
};
static_assert(sizeof(TrapFrame32) == 96);
static_assert(sizeof(TrapFrame32) <= sizeof(hal::TaskContext::storage));

extern const uint32_t m68k_vbr[256];
extern char m68k_vec_tls[], m68k_trap_entry[];
extern uint32_t g_m68k_current_tls;
extern TrapFrame32* g_m68k_resume_frame;

[[noreturn]] void hal_enter_user_mode_asm(const TrapFrame32* frame);
void m68k_load_vbr(const void* vbr);
void m68k_mmu_init_030(uint32_t srp_pa, uint32_t crp_pa);
void m68k_mmu_switch_030(uint32_t crp_pa);
void m68k_pflusha_030();
void m68k_cache_sync_030();
void m68k_mmu_init_040(uint32_t srp_pa, uint32_t urp_pa);
void m68k_mmu_switch_040(uint32_t urp_pa);
void m68k_pflusha_040();
void m68k_cache_sync_040();

} // extern "C"

namespace m68k {

constexpr uint32_t kPageSize      = 4096u;
constexpr uint32_t kPageShift     = 12u;
constexpr uint32_t kUserVirtBase  = 0x10000000u;
constexpr size_t   kUserVirtSize  = 224u * 1024u * 1024u; // 0x10000000..0x1E000000 (7 × 32 MiB root slots)
constexpr uint32_t kUserRootFirst = kUserVirtBase >> 25;  // 8
constexpr uint32_t kUserRootSlots = 7u;                   // slots 8..14 -> 7 × 512 B = 3584 B (+ 512 B root = 4096 B)

// Identical MC68030 short-format & MC68040 4 KiB descriptor bits:
constexpr uint32_t kDescTable     = 0x00000002u; // UDT/DT = 10 (resident table pointer)
constexpr uint32_t kDescPage      = 0x00000001u; // PDT/DT = 01 (resident 4 KiB page)
constexpr uint32_t kDescWP        = 0x00000004u; // Write-protect (read-only)
constexpr uint32_t kDescUsed      = 0x00000008u; // Referenced (pre-set to avoid HW table-write stalls)
constexpr uint32_t kDescMod       = 0x00000010u; // Modified
constexpr uint32_t kDescCI        = 0x00000040u; // Cache-inhibited (030 CI / 040 CM=10 serialized)

// Board hooks implemented by each platform (hal/m68k/next/hal.cc, hal/m68k/x68030/hal.cc).
struct BoardOps {
    bool (*is_mmio)(uint32_t pa) = nullptr;
    void (*handle_irq)(uint32_t vector) = nullptr;
    void (*console_write)(const char* s, size_t len) = nullptr;
    void (*console_putc)(char c) = nullptr;
    [[noreturn]] void (*halt)() = nullptr;
};

struct AspaceRec {
    uint32_t root_pa = 0; // 4 KiB page: [+0x000] 512B Root Table, [+0x200..+0xFFF] 7 × 512B Pointer Tables
};

inline bool g_is_040 = false;
inline BoardOps g_board{};
inline const hal::KernelCallbacks* g_callbacks = nullptr;
inline hal::AspaceRegistry<AspaceRec> g_aspaces;
inline TrapFrame32* g_current_task = nullptr;
inline hal::AspaceId g_current_aspace = 0;
inline uint32_t g_srp_pa = 0;
inline uint32_t g_empty_urp_pa = 0;
inline uint32_t g_pt_bump = 0;
inline uint32_t g_pt_limit = 0;

inline uintptr_t id_to_virt(hal::PhysAddr pa) { return static_cast<uintptr_t>(pa); }

inline void pflusha() {
    if (g_is_040) m68k_pflusha_040();
    else m68k_pflusha_030();
}

inline void cache_sync() {
    if (g_is_040) m68k_cache_sync_040();
    else m68k_cache_sync_030();
}

inline void mmu_switch_pa(uint32_t root_pa) {
    if (g_is_040) m68k_mmu_switch_040(root_pa);
    else m68k_mmu_switch_030(root_pa);
}

inline uint32_t early_alloc_aligned(uint32_t bytes, uint32_t align) {
    g_pt_bump = (g_pt_bump + align - 1u) & ~(align - 1u);
    const uint32_t pa = g_pt_bump;
    if (pa + bytes > g_pt_limit) return 0u;
    g_pt_bump += bytes;
    auto* p = reinterpret_cast<uint32_t*>(pa);
    for (uint32_t i = 0; i < bytes / 4u; ++i) p[i] = 0u;
    return pa;
}

// Identity-map a physical range [base, base + size) into the Supervisor Root Table (SRP).
inline bool srp_map_range(uint32_t base, uint32_t size, bool uncached) {
    auto* root = reinterpret_cast<uint32_t*>(g_srp_pa);
    const uint32_t start = base & ~0xFFFu;
    const uint32_t end = (base + size + 0xFFFu) & ~0xFFFu;
    const uint32_t flags = kDescPage | kDescUsed | kDescMod | (uncached ? kDescCI : 0u);
    for (uint32_t pa = start; pa < end; pa += kPageSize) {
        const uint32_t ri = (pa >> 25) & 0x7Fu;
        const uint32_t pi = (pa >> 18) & 0x7Fu;
        const uint32_t li = (pa >> 12) & 0x3Fu;
        if ((root[ri] & 3u) != kDescTable) {
            const uint32_t pt_pa = early_alloc_aligned(512u, 512u);
            if (!pt_pa) return false;
            root[ri] = pt_pa | kDescTable | kDescUsed;
        }
        auto* ptab = reinterpret_cast<uint32_t*>(root[ri] & ~0x1FFu);
        if ((ptab[pi] & 3u) != kDescTable) {
            const uint32_t lt_pa = early_alloc_aligned(256u, 256u);
            if (!lt_pa) return false;
            ptab[pi] = lt_pa | kDescTable | kDescUsed;
        }
        auto* ltab = reinterpret_cast<uint32_t*>(ptab[pi] & ~0xFFu);
        ltab[li] = pa | flags;
    }
    return true;
}

inline void mmu_begin_srp(uint32_t bump_start, uint32_t bump_limit, bool is_040) {
    g_is_040 = is_040;
    g_pt_bump = (bump_start + 4095u) & ~4095u;
    g_pt_limit = bump_limit;
    g_srp_pa = early_alloc_aligned(512u, 512u);
    g_empty_urp_pa = early_alloc_aligned(512u, 512u);
}

inline uint32_t mmu_enable() {
    if (g_is_040) m68k_mmu_init_040(g_srp_pa, g_empty_urp_pa);
    else m68k_mmu_init_030(g_srp_pa, g_empty_urp_pa);
    return (g_pt_bump + 4095u) & ~4095u;
}

inline void register_callbacks(const hal::KernelCallbacks* cb) {
    g_callbacks = cb;
    g_aspaces.init(cb, id_to_virt, 256u);
}

inline hal::AspaceId aspace_create() {
    if (!g_callbacks || !g_callbacks->alloc_pt_page) return hal::kInvalidAspace;
    const hal::AspaceId id = g_aspaces.alloc();
    if (id == hal::kInvalidAspace) return hal::kInvalidAspace;
    const hal::PhysAddr root_pa = g_callbacks->alloc_pt_page();
    if (!root_pa) {
        g_aspaces.release(id);
        return hal::kInvalidAspace;
    }
    auto* page = reinterpret_cast<uint32_t*>(static_cast<uintptr_t>(root_pa));
    for (uint32_t i = 0; i < 1024u; ++i) page[i] = 0u;
    // Wire the 7 fixed 512B Pointer Tables at +0x200..+0xE00 into Root entries 8..14.
    for (uint32_t s = 0; s < kUserRootSlots; ++s) {
        const uint32_t pt_pa = static_cast<uint32_t>(root_pa) + 512u * (s + 1u);
        page[kUserRootFirst + s] = pt_pa | kDescTable | kDescUsed;
    }
    AspaceRec* rec = g_aspaces.get(id);
    rec->root_pa = static_cast<uint32_t>(root_pa);
    return id;
}

inline void aspace_switch(hal::AspaceId id) {
    g_current_aspace = id;
    const AspaceRec* rec = g_aspaces.get(id);
    mmu_switch_pa(rec && rec->root_pa ? rec->root_pa : g_empty_urp_pa);
}

inline void aspace_destroy(hal::AspaceId id) {
    AspaceRec* rec = g_aspaces.get(id);
    if (!rec) return;
    if (g_current_aspace == id) {
        g_current_aspace = 0;
        mmu_switch_pa(g_empty_urp_pa);
    }
    if (rec->root_pa && g_callbacks && g_callbacks->free_pt_page) {
        // Free each 4 KiB leaf slab (16 contiguous 256B leaf tables per slab).
        for (uint32_t s = 0; s < kUserRootSlots; ++s) {
            auto* ptab = reinterpret_cast<uint32_t*>(rec->root_pa + 512u * (s + 1u));
            for (uint32_t pi = 0; pi < 128u; pi += 16u) {
                if ((ptab[pi] & 3u) == kDescTable) {
                    g_callbacks->free_pt_page(ptab[pi] & ~0xFFFu);
                }
            }
        }
        g_callbacks->free_pt_page(rec->root_pa);
    }
    rec->root_pa = 0;
    g_aspaces.release(id);
}

inline bool aspace_map_page(hal::AspaceId id, hal::VirtAddr va, hal::PhysAddr pa, uint32_t flags) {
    AspaceRec* rec = g_aspaces.get(id);
    if (!rec || !rec->root_pa) return false;
    const uint32_t v = static_cast<uint32_t>(va);
    if (v < kUserVirtBase || v >= kUserVirtBase + kUserVirtSize) return false;
    const uint32_t slot = (v >> 25) - kUserRootFirst;
    const uint32_t pi = (v >> 18) & 0x7Fu;
    const uint32_t li = (v >> 12) & 0x3Fu;
    auto* ptab = reinterpret_cast<uint32_t*>(rec->root_pa + 512u * (slot + 1u));
    if ((ptab[pi] & 3u) != kDescTable) {
        if (flags == 0u) return true;
        if (!g_callbacks || !g_callbacks->alloc_pt_page) return false;
        const hal::PhysAddr slab_pa = g_callbacks->alloc_pt_page();
        if (!slab_pa) return false;
        auto* sp = reinterpret_cast<uint32_t*>(static_cast<uintptr_t>(slab_pa));
        for (uint32_t i = 0; i < 1024u; ++i) sp[i] = 0u;
        const uint32_t base_pi = pi & ~15u;
        for (uint32_t k = 0; k < 16u; ++k) {
            ptab[base_pi + k] = (static_cast<uint32_t>(slab_pa) + k * 256u) | kDescTable | kDescUsed;
        }
    }
    auto* ltab = reinterpret_cast<uint32_t*>(ptab[pi] & ~0xFFu);
    if (flags == 0u) {
        ltab[li] = 0u;
    } else {
        const uint32_t p32 = static_cast<uint32_t>(pa) & ~0xFFFu;
        uint32_t desc = p32 | kDescPage | kDescUsed;
        if ((flags & hal::kMapWrite) == 0u) desc |= kDescWP;
        else desc |= kDescMod;
        if ((flags & hal::kMapDevice) != 0u || (g_board.is_mmio && g_board.is_mmio(p32))) desc |= kDescCI;
        ltab[li] = desc;
    }
    if (id == g_current_aspace) pflusha();
    return true;
}

inline bool aspace_query_page(hal::AspaceId id, hal::VirtAddr va, hal::PhysAddr* out_pa, uint32_t* out_flags) {
    const AspaceRec* rec = g_aspaces.get(id);
    if (!rec || !rec->root_pa) return false;
    const uint32_t v = static_cast<uint32_t>(va);
    if (v < kUserVirtBase || v >= kUserVirtBase + kUserVirtSize) return false;
    const uint32_t slot = (v >> 25) - kUserRootFirst;
    const uint32_t pi = (v >> 18) & 0x7Fu;
    const uint32_t li = (v >> 12) & 0x3Fu;
    const auto* ptab = reinterpret_cast<const uint32_t*>(rec->root_pa + 512u * (slot + 1u));
    if ((ptab[pi] & 3u) != kDescTable) return false;
    const auto* ltab = reinterpret_cast<const uint32_t*>(ptab[pi] & ~0xFFu);
    const uint32_t desc = ltab[li];
    if ((desc & 3u) != kDescPage) return false;
    if (out_pa) *out_pa = desc & ~0xFFFu;
    if (out_flags) {
        uint32_t fl = hal::kMapRead | hal::kMapExec;
        if ((desc & kDescWP) == 0u) fl |= hal::kMapWrite;
        if ((desc & kDescCI) != 0u) fl |= hal::kMapDevice;
        *out_flags = fl;
    }
    return true;
}

inline void phys_write(hal::PhysAddr dst, const void* src, size_t len) { hal::phys_write_bytes(dst, src, len, id_to_virt); }
inline void phys_zero(hal::PhysAddr dst, size_t len) { hal::phys_zero_bytes(dst, len, id_to_virt); }

inline void icache_sync(hal::PhysAddr, size_t) {
    cache_sync();
}

inline void cache_clean(hal::PhysAddr, size_t) {
    cache_sync();
}

inline bool translate_user(hal::VirtAddr va, bool write, hal::PhysAddr* out_pa) {
    hal::PhysAddr pa = 0;
    uint32_t fl = 0;
    if (!aspace_query_page(g_current_aspace, va, &pa, &fl)) return false;
    if ((fl & hal::kMapDevice) != 0u) return false;
    if (write && (fl & hal::kMapWrite) == 0u) return false;
    *out_pa = pa;
    return true;
}

inline bool copy_from_user(void* dst, hal::VirtAddr src, size_t len) {
    return hal::user_range_valid(src, len, kUserVirtBase, kUserVirtSize) &&
           hal::copy_from_user_pages<kPageSize>(dst, src, len, translate_user, id_to_virt);
}

inline bool copy_to_user(hal::VirtAddr dst, const void* src, size_t len) {
    return hal::user_range_valid(dst, len, kUserVirtBase, kUserVirtSize) &&
           hal::copy_to_user_pages<kPageSize>(dst, src, len, translate_user, id_to_virt);
}

inline void task_init_context(hal::TaskContext* ctx, hal::VirtAddr entry, hal::VirtAddr user_sp, hal::Word arg0) {
    auto* f = reinterpret_cast<TrapFrame32*>(ctx->storage);
    for (size_t i = 0; i < sizeof(*f); ++i) reinterpret_cast<uint8_t*>(f)[i] = 0;
    for (size_t i = 0; i < sizeof(ctx->fpu); ++i) ctx->fpu[i] = 0;
    // m68k C ABI passes first argument at 4(%sp) on stack (0(%sp) = dummy return address).
    const uint32_t sp = (static_cast<uint32_t>(user_sp) - 8u) & ~3u;
    const uint32_t zero_ret = 0u;
    const uint32_t a0 = static_cast<uint32_t>(arg0);
    (void)copy_to_user(sp, &zero_ret, 4u);
    (void)copy_to_user(sp + 4u, &a0, 4u);
    f->d[0] = a0;
    f->usp  = sp;
    f->pc   = static_cast<uint32_t>(entry);
    f->sr   = 0x0000u; // User mode (S=0), IPL=0 (all interrupts enabled)
    f->tls  = 0u;
    ctx->fpu_valid = 0;
    ctx->step = false;
    ctx->tls = 0;
}

inline hal::Word ctx_get_retval(const hal::TaskContext* ctx) {
    return reinterpret_cast<const TrapFrame32*>(ctx->storage)->d[0];
}

inline void ctx_set_retval(hal::TaskContext* ctx, hal::Word value) {
    reinterpret_cast<TrapFrame32*>(ctx->storage)->d[0] = static_cast<uint32_t>(value);
}

inline void ctx_set_tls(hal::TaskContext* ctx, hal::Word tp) {
    ctx->tls = tp;
    auto* f = reinterpret_cast<TrapFrame32*>(ctx->storage);
    f->tls = static_cast<uint32_t>(tp);
    if (f == g_current_task) g_m68k_current_tls = static_cast<uint32_t>(tp);
}

inline hal::Word ctx_get_tls(const hal::TaskContext* ctx) {
    return reinterpret_cast<const TrapFrame32*>(ctx->storage)->tls;
}

inline void ctx_store(hal::TaskContext*) {}
inline void ctx_load(const hal::TaskContext*) {}

constexpr hal::RegDesc kRegs[] = {
    {"pc",  offsetof(TrapFrame32, pc),   4, hal::RegRole::kPc},
    {"sp",  offsetof(TrapFrame32, usp),  4, hal::RegRole::kSp},
    {"fp",  offsetof(TrapFrame32, a[6]), 4, hal::RegRole::kFp},
    {"sr",  offsetof(TrapFrame32, sr),   2, hal::RegRole::kStatus, 0x001FULL},
    {"d0",  offsetof(TrapFrame32, d[0]), 4, hal::RegRole::kGp},
    {"d1",  offsetof(TrapFrame32, d[1]), 4, hal::RegRole::kGp},
    {"d2",  offsetof(TrapFrame32, d[2]), 4, hal::RegRole::kGp},
    {"d3",  offsetof(TrapFrame32, d[3]), 4, hal::RegRole::kGp},
    {"d4",  offsetof(TrapFrame32, d[4]), 4, hal::RegRole::kGp},
    {"d5",  offsetof(TrapFrame32, d[5]), 4, hal::RegRole::kGp},
    {"d6",  offsetof(TrapFrame32, d[6]), 4, hal::RegRole::kGp},
    {"d7",  offsetof(TrapFrame32, d[7]), 4, hal::RegRole::kGp},
    {"a0",  offsetof(TrapFrame32, a[0]), 4, hal::RegRole::kGp},
    {"a1",  offsetof(TrapFrame32, a[1]), 4, hal::RegRole::kGp},
    {"a2",  offsetof(TrapFrame32, a[2]), 4, hal::RegRole::kGp},
    {"a3",  offsetof(TrapFrame32, a[3]), 4, hal::RegRole::kGp},
    {"a4",  offsetof(TrapFrame32, a[4]), 4, hal::RegRole::kGp},
    {"a5",  offsetof(TrapFrame32, a[5]), 4, hal::RegRole::kGp},
};

inline bool ctx_reg(const hal::TaskContext* ctx, uint32_t idx, hal::CtxReg& out) {
    return hal::ctx_reg_from_table(kRegs, sizeof(kRegs) / sizeof(kRegs[0]), ctx, idx, out);
}

inline bool ctx_set_reg(hal::TaskContext* ctx, uint32_t idx, hal::Word value) {
    return hal::ctx_set_reg_from_table(kRegs, sizeof(kRegs) / sizeof(kRegs[0]), ctx, idx, value);
}

inline void task_grant_io(hal::TaskContext*) {}

inline void task_set_current(hal::TaskContext* ctx, hal::AspaceId aspace) {
    g_current_task = ctx ? reinterpret_cast<TrapFrame32*>(ctx->storage) : nullptr;
    if (aspace != hal::kInvalidAspace) aspace_switch(aspace);
    if (g_current_task) {
        g_m68k_current_tls = g_current_task->tls;
        if (ctx->step) g_current_task->sr |= 0x8000u; // T1 single-step trace
        else g_current_task->sr &= static_cast<uint16_t>(~0xC000u);
    }
}

[[noreturn]] inline void task_run_current() {
    g_m68k_current_tls = g_current_task->tls;
    hal_enter_user_mode_asm(g_current_task);
}

inline void print_hex(uint32_t v) {
    if (!g_board.console_putc) return;
    static constexpr char hex[] = "0123456789abcdef";
    for (int s = 28; s >= 0; s -= 4) g_board.console_putc(hex[(v >> s) & 0xFu]);
}

// The vector of an interrupt that came inside the entry of a trap, see hal_trap_dispatch()
inline uint32_t g_held_vec = 0;
inline uint32_t g_held_vec2 = 0;
inline bool handle_held() {
    bool any = false;
    for (;;) {
        uint32_t vec = g_held_vec;
        if (vec != 0u) {
            g_held_vec = g_held_vec2;
            g_held_vec2 = 0u;
        } else if (g_held_vec2 != 0u) {
            vec = g_held_vec2;
            g_held_vec2 = 0u;
        } else {
            break;
        }
        any = true;
        if (g_board.handle_irq) g_board.handle_irq(vec);
    }
    return any;
}

inline void wait_for_interrupt() {
    if (handle_held()) return;
    // Enable interrupts atomically and halt CPU until next interrupt arrives.
    asm volatile("stop #0x2000\n\tori.w #0x0700, %%sr" ::: "memory");
}

// Hardware interrupts: autovectors 24..31 (NeXT) and user vectors 64..255 (X68030).
inline bool is_irq(uint32_t vec) { return (vec >= 24u && vec <= 31u) || vec >= 64u; }

inline int32_t handle_trap(TrapFrame32* frame) {
    const bool from_user = (frame->sr & 0x2000u) == 0u;
    const uint32_t vec = (frame->fmt_vec & 0x0FFFu) >> 2;
    TrapFrame32* caller = (from_user && g_current_task) ? g_current_task : nullptr;
    if (caller) *caller = *frame;

    if (is_irq(vec)) {
        if (g_board.handle_irq) g_board.handle_irq(vec);
        if (!from_user) return 1;
        if (g_current_task == caller) {
            *frame = *caller;
            return 1;
        }
        g_m68k_resume_frame = g_current_task;
        return 0;
    }

    // Vector 32: trap #0 syscall (d0 = num/ret, d1 = arg0, d2 = arg1, d3 = arg2).
    if (from_user && vec == 32u) {
        if (g_callbacks && g_callbacks->on_syscall) {
            const intptr_t res = g_callbacks->on_syscall(frame->d[0], frame->d[1], frame->d[2], frame->d[3]);
            if (caller && g_current_task == caller) caller->d[0] = static_cast<uint32_t>(res);
        } else if (caller && g_current_task == caller) {
            caller->d[0] = static_cast<uint32_t>(-1);
        }
        if (g_current_task == caller) {
            *frame = *caller;
            return 1;
        }
        g_m68k_resume_frame = g_current_task;
        return 0;
    }

    // Vector 33: trap #1 software breakpoint (PC already advanced past 2-byte trap #1).
    if (from_user && vec == 33u && caller && g_callbacks && g_callbacks->on_debug_trap) {
        caller->pc -= 2u;
        if (g_callbacks->on_debug_trap(hal::DebugTrap::kBreakpoint)) {
            if (g_current_task == caller) {
                *frame = *caller;
                return 1;
            }
            g_m68k_resume_frame = g_current_task;
            return 0;
        }
    }

    // Vector 34: trap #2, only when an interrupt came in m68k_vec_tls.
    if (from_user && vec == 34u && caller) {
        caller->a[0] = caller->tls;
        *frame = *caller;
        return 1;
    }

    // Vector 9: Trace single-step trap.
    if (from_user && vec == 9u && caller && g_callbacks && g_callbacks->on_debug_trap) {
        caller->sr &= static_cast<uint16_t>(~0xC000u);
        if (g_callbacks->on_debug_trap(hal::DebugTrap::kStep)) {
            if (g_current_task == caller) {
                *frame = *caller;
                return 1;
            }
            g_m68k_resume_frame = g_current_task;
            return 0;
        }
    }

    if (!from_user) {
        if (g_board.console_write) {
            g_board.console_write("[m68k] KERNEL TRAP vec=0x", 25);
            print_hex(vec);
            g_board.console_write(" pc=0x", 6);
            print_hex(frame->pc);
            g_board.console_write(" addr=0x", 8);
            print_hex(frame->fault_addr);
            g_board.console_write(" ssw=0x", 7);
            print_hex(frame->ssw);
            g_board.console_write(" sr=0x", 6);
            print_hex(frame->sr);
            g_board.console_putc('\n');
        }
        if (g_board.halt) g_board.halt();
        for (;;) asm volatile("stop #0x2700");
    }

    // User fault (bus/access error vec 2 -> demand paging / CoW / SIGSEGV).
    if (g_callbacks && g_callbacks->on_user_fault) {
        const uint32_t orig_pc = frame->pc;
        const uint32_t fva = (vec == 2u) ? (frame->fault_addr & ~0xFFFu) : (frame->pc & ~0xFFFu);
        g_callbacks->on_user_fault(vec, frame->pc, fva);
        if (caller && g_current_task == caller && caller->pc == orig_pc) {
            *frame = *caller;
            return 1;
        }
        if (g_current_task) {
            g_m68k_resume_frame = g_current_task;
            return 0;
        }
    }
    if (g_board.halt) g_board.halt();
    for (;;) asm volatile("stop #0x2700");
}

} // namespace m68k

extern "C" {

uint32_t g_m68k_current_tls = 0;
TrapFrame32* g_m68k_resume_frame = nullptr;

int32_t hal_trap_dispatch(TrapFrame32* frame) {
    using namespace m68k;
    const bool from_user = (frame->sr & 0x2000u) == 0u;
    const uint32_t vec = (frame->fmt_vec & 0x0FFFu) >> 2;
    // A trap of a program leaves the interrupt mask as it is. An interrupt before the first instruction of m68k_trap_entry
    // must not switch tasks, the registers are not saved yet: it is handled at the end of that trap or when that waits.
    if (!from_user && is_irq(vec) && frame->pc >= reinterpret_cast<uintptr_t>(m68k_vec_tls) &&
        frame->pc <= reinterpret_cast<uintptr_t>(m68k_trap_entry)) {
        if (g_held_vec == 0u) g_held_vec = vec;
        else if (g_held_vec != vec && g_held_vec2 == 0u) g_held_vec2 = vec;
        frame->pc = reinterpret_cast<uintptr_t>(m68k_trap_entry); // m68k_vec_tls has no end to handle it at
        frame->sr |= 0x0700u;
        return 1;
    }
    TrapFrame32* const caller = g_current_task;
    const int32_t resume = handle_trap(frame);
    if (!handle_held() || !from_user) return resume;
    if (resume == 1 && caller && g_current_task == caller && caller->pc == frame->pc) {
        *frame = *caller;
        return 1;
    }
    g_m68k_resume_frame = g_current_task;
    return 0;
}

} // extern "C"
