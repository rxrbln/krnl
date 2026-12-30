// Shared PowerPC 64-bit (PPC64 / PPC64LE) HAL core: timebase, vectors, SLB, TrapFrame64, FPU/AltiVec
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "hal/hal.h"
#include "../../common/ppc_fpu.h"
#include "../../common/usercopy.h"

extern "C" {
extern char _trap_stack_top[];

void hal_vec_dsi();
void hal_vec_dslb();
void hal_vec_isi();
void hal_vec_islb();
void hal_vec_prog();
void hal_vec_ext();
void hal_vec_dec();
void hal_vec_sc();
void hal_vec_trace();
[[noreturn]] void hal_enter_user_mode_asm(uint64_t entry, uint64_t user_sp, uint64_t arg0, uint64_t srr1);
}

namespace hal::ppc64 {

inline constexpr uint64_t kUserVirtBase = 0x0000001000000000ULL; // ESID = 0x100
inline constexpr size_t   kUserVirtSize = 1024ULL * 1024 * 1024; // 1 GiB (4 x 256 MiB SLB segments)
inline constexpr size_t   kUserSlbSegs  = 4u;

inline constexpr uint64_t kMsrVec = 1ULL << 25;
inline constexpr uint64_t kMsrPow = 1ULL << 18;
inline constexpr uint64_t kMsrEe  = 1ULL << 15;
inline constexpr uint64_t kMsrSe  = 0x400ULL;
#ifdef __LITTLE_ENDIAN__
inline constexpr uint64_t kMsrLe  = 1ULL << 0;
#else
inline constexpr uint64_t kMsrLe  = 0ULL;
#endif

struct TrapFrame64 {
    uint64_t r[32];
    uint64_t lr;
    uint64_t ctr;
    uint64_t cr;
    uint64_t xer;
    uint64_t srr0;
    uint64_t srr1;
    uint64_t vector;
    uint64_t pad;
};
static_assert(sizeof(TrapFrame64) == 320, "TrapFrame64 must be 320 bytes");
static_assert(sizeof(TrapFrame64) <= sizeof(hal::TaskContext), "TaskContext too small for PPC64");

struct PlatformHooks {
    uint64_t (*vsid_base_for)(hal::AspaceId id) = nullptr;
    bool (*aspace_query_page)(hal::AspaceId id, hal::VirtAddr va, hal::PhysAddr* out_pa, uint32_t* out_flags) = nullptr;
    bool (*htab_refill)(uint64_t dar, uint64_t status, bool is_dsi) = nullptr;
    void (*on_dec_poll)() = nullptr;
    void (*halt)() = nullptr;
    uint64_t dec_clear_msr_mask = kMsrEe;
    size_t cache_line_size = 32u;
    void (*on_external)() = nullptr; // external interrupts at 0x500 (install hal_vec_ext there)
};

struct State {
    PlatformHooks hooks{};
    const hal::KernelCallbacks* callbacks = nullptr;
    TrapFrame64*      current_task   = nullptr;
    hal::TaskContext* current_ctx    = nullptr;
    hal::AspaceId     current_aspace = 0;
    bool              has_altivec    = false;
    alignas(16) uint8_t zero_fpu[544]{};
    alignas(16) hal::TaskContext::AltiVecState zero_altivec{};
};

inline State g_state{};

// The kernel runs in real mode, so physical addresses are kernel pointers.
inline uintptr_t phys_ptr(hal::PhysAddr pa) { return static_cast<uintptr_t>(pa); }

inline uint64_t timer_now() {
    uint64_t tb = 0;
    asm volatile("mftb %0" : "=r"(tb));
    return tb;
}

inline void timer_set_next(uint64_t deadline_ticks) {
    const uint64_t now = timer_now();
    uint64_t delta = (deadline_ticks > now) ? (deadline_ticks - now) : 1u;
    if (delta > 0x7FFFFFFFULL) delta = 0x7FFFFFFFULL;
    const uint32_t dec = static_cast<uint32_t>(delta);
    asm volatile("mtdec %0" : : "r"(dec));
}

inline void install_vector(uintptr_t vec_addr, void (*handler)()) {
    const uint64_t addr = reinterpret_cast<uint64_t>(handler);
    auto* dst = reinterpret_cast<volatile uint32_t*>(vec_addr);
    dst[0] = 0x7C1043A6u;                             // mtsprg 0, r0
    dst[1] = 0x7C0902A6u;                             // mfctr  r0
    dst[2] = 0x7C1143A6u;                             // mtsprg 1, r0
    dst[3] = 0x3C000000u | ((addr >> 16) & 0xFFFFu);  // lis    r0, addr@h
    dst[4] = 0x60000000u | (addr & 0xFFFFu);          // ori    r0, r0, addr@l
    dst[5] = 0x7C0903A6u;                             // mtctr  r0
    dst[6] = 0x4E800420u;                             // bctr

    for (size_t i = 0; i < 32; i += 4) {
        asm volatile("dcbf 0, %0; sync; icbi 0, %0" : : "r"(vec_addr + i) : "memory");
    }
    asm volatile("isync" ::: "memory");
}

inline void install_vectors() {
    const uint64_t trap_sp = reinterpret_cast<uint64_t>(_trap_stack_top);
    asm volatile("mtsprg 2, %0" : : "r"(trap_sp));

    install_vector(0x300, hal_vec_dsi);
    install_vector(0x380, hal_vec_dslb);
    install_vector(0x400, hal_vec_isi);
    install_vector(0x480, hal_vec_islb);
    install_vector(0x500, hal_vec_prog);
    install_vector(0x600, hal_vec_prog);
    install_vector(0x700, hal_vec_prog);
    install_vector(0x800, hal_vec_prog);
    install_vector(0x900, hal_vec_dec);
    install_vector(0xC00, hal_vec_sc);
    install_vector(0xD00, hal_vec_trace);
}

inline void load_user_slb(hal::AspaceId id) {
    asm volatile("isync; slbia; isync" ::: "memory");
    const uint64_t vsid_base = g_state.hooks.vsid_base_for ? g_state.hooks.vsid_base_for(id) : 0ULL;
    if (!vsid_base) return;
    for (uint64_t seg = 0; seg < kUserSlbSegs; ++seg) {
        const uint64_t seg_va = kUserVirtBase + (seg << 28);
        const uint64_t vsid = vsid_base + (seg & 3ULL);
        const uint64_t slb_rs = (vsid << 12) | (1ULL << 10);
        const uint64_t slb_rb = (seg_va & ~0xFFFFFFFULL) | (1ULL << 27) | seg;
        asm volatile("slbmte %0, %1" : : "r"(slb_rs), "r"(slb_rb) : "memory");
    }
    asm volatile("isync" ::: "memory");
}

inline void aspace_switch(hal::AspaceId id) {
    g_state.current_aspace = id;
    load_user_slb(id);
}

inline void phys_write(hal::PhysAddr pa, const void* src, size_t len) {
    hal::phys_write_bytes(pa, src, len, phys_ptr);
}

inline void phys_zero(hal::PhysAddr pa, size_t len) {
    hal::phys_zero_bytes(pa, len, phys_ptr);
}

inline void icache_sync(hal::PhysAddr pa, size_t len) {
    const size_t line = g_state.hooks.cache_line_size ? g_state.hooks.cache_line_size : 32u;
    const uintptr_t start = static_cast<uintptr_t>(pa) & ~(line - 1u);
    const uintptr_t end = static_cast<uintptr_t>(pa) + len;
    for (uintptr_t a = start; a < end; a += line) asm volatile("dcbst 0, %0" : : "r"(a) : "memory");
    asm volatile("sync" ::: "memory");
    for (uintptr_t a = start; a < end; a += line) asm volatile("icbi 0, %0" : : "r"(a) : "memory");
    asm volatile("sync; isync" ::: "memory");
}

inline bool translate_user(hal::VirtAddr va, bool write, hal::PhysAddr* out_pa) {
    if (!g_state.hooks.aspace_query_page) return false;
    uint32_t flags = 0;
    return g_state.hooks.aspace_query_page(g_state.current_aspace, va & ~0xFFFULL, out_pa, &flags) &&
           *out_pa != 0 && (flags & (hal::kMapDevice | hal::kMapProtNone)) == 0 && (!write || (flags & hal::kMapWrite));
}

inline bool copy_from_user(void* dst, hal::VirtAddr src_va, size_t len) {
    if (len == 0) return true;
    return hal::user_range_valid(src_va, len, kUserVirtBase, kUserVirtSize) &&
           hal::copy_from_user_pages<4096u>(dst, src_va, len, translate_user, phys_ptr);
}

inline bool copy_to_user(hal::VirtAddr dst_va, const void* src, size_t len) {
    if (len == 0) return true;
    return hal::user_range_valid(dst_va, len, kUserVirtBase, kUserVirtSize) &&
           hal::copy_to_user_pages<4096u>(dst_va, src, len, translate_user, phys_ptr);
}

inline bool detect_altivec() {
    uint32_t pvr = 0;
    asm volatile("mfspr %0, 287" : "=r"(pvr));
    const uint16_t ver = static_cast<uint16_t>(pvr >> 16);
    return ver == 0x0039u || ver == 0x003Cu || ver == 0x0044u || ver == 0x0045u ||
           ver == 0x003Eu || ver == 0x003Fu || ver == 0x004Bu || ver == 0x004Du ||
           ver == 0x004Eu || ver == 0x0080u;
}

inline void task_init_context(hal::TaskContext* ctx, hal::VirtAddr entry, hal::VirtAddr user_sp, hal::Word arg0) {
    auto* f = reinterpret_cast<TrapFrame64*>(ctx);
    *f = TrapFrame64{};
    ctx->fpu_valid = 0;
    ctx->altivec.valid = 0;
    ctx->step = false;
    f->r[1]  = user_sp; // argc is at 0(r1), as on Linux
    f->r[3]  = arg0;
    f->r[12] = entry;   // ELFv2 global entry point address for TOC (r2) setup
    f->srr0  = entry;
    f->srr1  = (1ULL << 63) | 0xF030ULL | (g_state.has_altivec ? kMsrVec : 0ULL) | kMsrLe;
}

// Saved user registers in report order for kernel fault logs.
inline constexpr hal::RegDesc kCtxRegs[] = {
    {"pc", static_cast<uint16_t>(__builtin_offsetof(TrapFrame64, srr0)), 8, hal::RegRole::kPc},
    {"sp", static_cast<uint16_t>(__builtin_offsetof(TrapFrame64, r[1])), 8, hal::RegRole::kSp},
    {"lr", static_cast<uint16_t>(__builtin_offsetof(TrapFrame64, lr)), 8, hal::RegRole::kRa},
    {"r0", static_cast<uint16_t>(__builtin_offsetof(TrapFrame64, r[0])), 8, hal::RegRole::kGp},
    {"r2", static_cast<uint16_t>(__builtin_offsetof(TrapFrame64, r[2])), 8, hal::RegRole::kGp},
    {"r3", static_cast<uint16_t>(__builtin_offsetof(TrapFrame64, r[3])), 8, hal::RegRole::kGp},
    {"r4", static_cast<uint16_t>(__builtin_offsetof(TrapFrame64, r[4])), 8, hal::RegRole::kGp},
    {"r5", static_cast<uint16_t>(__builtin_offsetof(TrapFrame64, r[5])), 8, hal::RegRole::kGp},
    {"r6", static_cast<uint16_t>(__builtin_offsetof(TrapFrame64, r[6])), 8, hal::RegRole::kGp},
    {"r7", static_cast<uint16_t>(__builtin_offsetof(TrapFrame64, r[7])), 8, hal::RegRole::kGp},
    {"r8", static_cast<uint16_t>(__builtin_offsetof(TrapFrame64, r[8])), 8, hal::RegRole::kGp},
    {"r9", static_cast<uint16_t>(__builtin_offsetof(TrapFrame64, r[9])), 8, hal::RegRole::kGp},
    {"r10", static_cast<uint16_t>(__builtin_offsetof(TrapFrame64, r[10])), 8, hal::RegRole::kGp},
    {"r11", static_cast<uint16_t>(__builtin_offsetof(TrapFrame64, r[11])), 8, hal::RegRole::kGp},
    {"r12", static_cast<uint16_t>(__builtin_offsetof(TrapFrame64, r[12])), 8, hal::RegRole::kGp},
    {"r13", static_cast<uint16_t>(__builtin_offsetof(TrapFrame64, r[13])), 8, hal::RegRole::kGp},
    {"r14", static_cast<uint16_t>(__builtin_offsetof(TrapFrame64, r[14])), 8, hal::RegRole::kGp},
    {"r15", static_cast<uint16_t>(__builtin_offsetof(TrapFrame64, r[15])), 8, hal::RegRole::kGp},
    {"r16", static_cast<uint16_t>(__builtin_offsetof(TrapFrame64, r[16])), 8, hal::RegRole::kGp},
    {"r17", static_cast<uint16_t>(__builtin_offsetof(TrapFrame64, r[17])), 8, hal::RegRole::kGp},
    {"r18", static_cast<uint16_t>(__builtin_offsetof(TrapFrame64, r[18])), 8, hal::RegRole::kGp},
    {"r19", static_cast<uint16_t>(__builtin_offsetof(TrapFrame64, r[19])), 8, hal::RegRole::kGp},
    {"r20", static_cast<uint16_t>(__builtin_offsetof(TrapFrame64, r[20])), 8, hal::RegRole::kGp},
    {"r21", static_cast<uint16_t>(__builtin_offsetof(TrapFrame64, r[21])), 8, hal::RegRole::kGp},
    {"r22", static_cast<uint16_t>(__builtin_offsetof(TrapFrame64, r[22])), 8, hal::RegRole::kGp},
    {"r23", static_cast<uint16_t>(__builtin_offsetof(TrapFrame64, r[23])), 8, hal::RegRole::kGp},
    {"r24", static_cast<uint16_t>(__builtin_offsetof(TrapFrame64, r[24])), 8, hal::RegRole::kGp},
    {"r25", static_cast<uint16_t>(__builtin_offsetof(TrapFrame64, r[25])), 8, hal::RegRole::kGp},
    {"r26", static_cast<uint16_t>(__builtin_offsetof(TrapFrame64, r[26])), 8, hal::RegRole::kGp},
    {"r27", static_cast<uint16_t>(__builtin_offsetof(TrapFrame64, r[27])), 8, hal::RegRole::kGp},
    {"r28", static_cast<uint16_t>(__builtin_offsetof(TrapFrame64, r[28])), 8, hal::RegRole::kGp},
    {"r29", static_cast<uint16_t>(__builtin_offsetof(TrapFrame64, r[29])), 8, hal::RegRole::kGp},
    {"r30", static_cast<uint16_t>(__builtin_offsetof(TrapFrame64, r[30])), 8, hal::RegRole::kGp},
    {"r31", static_cast<uint16_t>(__builtin_offsetof(TrapFrame64, r[31])), 8, hal::RegRole::kGp},
    {"ctr", static_cast<uint16_t>(__builtin_offsetof(TrapFrame64, ctr)), 8, hal::RegRole::kGp},
    {"cr", static_cast<uint16_t>(__builtin_offsetof(TrapFrame64, cr)), 8, hal::RegRole::kStatus, 0xFFFFFFFF},
    {"xer", static_cast<uint16_t>(__builtin_offsetof(TrapFrame64, xer)), 8, hal::RegRole::kStatus, 0xFFFFFFFF},
    {"msr", static_cast<uint16_t>(__builtin_offsetof(TrapFrame64, srr1)), 8, hal::RegRole::kStatus, 0},
};

inline bool ctx_reg(const hal::TaskContext* ctx, uint32_t idx, hal::CtxReg& out) {
    return hal::ctx_reg_from_table(kCtxRegs, sizeof(kCtxRegs) / sizeof(kCtxRegs[0]), ctx, idx, out);
}

inline bool ctx_set_reg(hal::TaskContext* ctx, uint32_t idx, hal::Word value) {
    return hal::ctx_set_reg_from_table(kCtxRegs, sizeof(kCtxRegs) / sizeof(kCtxRegs[0]), ctx, idx, value);
}

inline void ctx_set_step(hal::TaskContext* ctx, bool on) {
    auto* f = reinterpret_cast<TrapFrame64*>(ctx);
    f->srr1 = on ? (f->srr1 | kMsrSe) : (f->srr1 & ~kMsrSe);
    ctx->step = on;
}

inline hal::Word ctx_get_retval(const hal::TaskContext* ctx) {
    return reinterpret_cast<const TrapFrame64*>(ctx)->r[3];
}

inline void ctx_set_retval(hal::TaskContext* ctx, hal::Word value) {
    reinterpret_cast<TrapFrame64*>(ctx)->r[3] = value;
}

inline void task_grant_io(hal::TaskContext*) {}

inline void ctx_set_tls(hal::TaskContext* ctx, hal::Word tls) {
    reinterpret_cast<TrapFrame64*>(ctx->storage)->r[13] = tls;
}

inline hal::Word ctx_get_tls(const hal::TaskContext* ctx) {
    return static_cast<hal::Word>(reinterpret_cast<const TrapFrame64*>(ctx->storage)->r[13]);
}

inline void ctx_store(hal::TaskContext* ctx) {
    if (!ctx || g_state.current_ctx != ctx) return;
    hal::ppc::fpu_save(ctx->fpu);
    ctx->fpu_valid = 1;
    if (g_state.has_altivec) hal::ppc::altivec_save(ctx->altivec);
}

inline void ctx_load(const hal::TaskContext* ctx) {
    if (!ctx || g_state.current_ctx != ctx) return;
    hal::ppc::fpu_restore(ctx->fpu_valid ? ctx->fpu : g_state.zero_fpu);
    if (g_state.has_altivec) {
        hal::ppc::altivec_restore(ctx->altivec.valid ? ctx->altivec : g_state.zero_altivec);
    }
}

inline void task_set_current(hal::TaskContext* ctx, hal::AspaceId aspace) {
    const bool changed = g_state.current_ctx != ctx;
    if (changed) ctx_store(g_state.current_ctx);
    g_state.current_ctx = ctx;
    if (changed) ctx_load(ctx);
    g_state.current_task = ctx ? reinterpret_cast<TrapFrame64*>(ctx) : nullptr;
    g_state.current_aspace = aspace;
    aspace_switch(aspace);
}

[[noreturn]] inline void task_run_current() {
    aspace_switch(g_state.current_aspace);
    hal_enter_user_mode_asm(g_state.current_task->srr0, g_state.current_task->r[1],
                            g_state.current_task->r[3], g_state.current_task->srr1);
}

inline hal::CpuId cpu_id() { return 0; }
inline const char* cpu_start(hal::CpuId, void (*)(hal::CpuId)) { return "single CPU platform"; }
inline void ipi_send(hal::CpuId) {}

[[noreturn]] inline void halt() {
    if (g_state.hooks.halt) g_state.hooks.halt();
    for (;;) {}
}

[[noreturn]] inline void cpu_idle() { halt(); }

inline void trap_dispatch(TrapFrame64* frame) {
    const bool from_user = (frame->srr1 & (1ULL << 14)) != 0; // MSR.PR
    if (from_user && g_state.current_task) *g_state.current_task = *frame;
    TrapFrame64* caller = from_user ? g_state.current_task : nullptr;

    if (frame->vector == 0x900) { // Decrementer timer interrupt
        if (!from_user) frame->srr1 &= ~g_state.hooks.dec_clear_msr_mask;
        if (g_state.hooks.on_dec_poll) g_state.hooks.on_dec_poll();
        if (g_state.callbacks && g_state.callbacks->on_timer_tick) g_state.callbacks->on_timer_tick();
        if (from_user && g_state.current_task) *frame = *g_state.current_task;
        return;
    }

    if (frame->vector == 0x500 && g_state.hooks.on_external) {
        if (!from_user) frame->srr1 &= ~kMsrEe;
        g_state.hooks.on_external();
        if (from_user && g_state.current_task) *frame = *g_state.current_task;
        return;
    }

    if (frame->vector == 0xC00) { // System Call (sc)
        if (g_state.callbacks && g_state.callbacks->on_syscall) {
            const intptr_t res = g_state.callbacks->on_syscall(frame->r[0], frame->r[3], frame->r[4], frame->r[5]);
            if (caller && g_state.current_task == caller) caller->r[3] = static_cast<uint64_t>(res);
            else if (!caller) frame->r[3] = static_cast<uint64_t>(res);
        } else if (caller && g_state.current_task == caller) {
            caller->r[3] = static_cast<uint64_t>(-1);
        }
        if (from_user && g_state.current_task) *frame = *g_state.current_task;
        return;
    }

    if (!from_user) halt();

    const bool step = frame->vector == 0xD00;
    const bool brk = frame->vector == 0x700 && (frame->srr1 & 0x20000u) != 0; // trap instruction
    if ((step || brk) && caller && g_state.callbacks &&
        g_state.callbacks->on_debug_trap(step ? hal::DebugTrap::kStep : hal::DebugTrap::kBreakpoint)) {
        *frame = *g_state.current_task;
        return;
    }

    uint64_t dar = 0, status = 0;
    asm volatile("mfdar %0; mfdsisr %1" : "=r"(dar), "=r"(status));
    if (frame->vector == 0x400) dar = frame->srr0, status = frame->srr1;
    if ((frame->vector == 0x300 || frame->vector == 0x400) && g_state.hooks.htab_refill &&
        g_state.hooks.htab_refill(dar, status, frame->vector == 0x300)) {
        return;
    }
    if (g_state.callbacks && g_state.callbacks->on_user_fault) {
        g_state.callbacks->on_user_fault(frame->vector, frame->srr0, dar);
        if (g_state.current_task) {
            *frame = *g_state.current_task;
            return;
        }
    }
    halt();
}

} // namespace hal::ppc64
