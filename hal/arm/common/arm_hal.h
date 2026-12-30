// Shared ARMv6/v7 (32-bit ARM) HAL core: MMU (TTBCR.N=2), VFP, TLS, TrapFrame32
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "hal/hal.h"
#include "../../common/aspace_registry.h"
#include "../../common/percpu.h"
#include "../../common/usercopy.h"

namespace hal::arm { struct TrapFrame32; }

extern "C" {
extern char hal_vectors[];
extern char hal_mode_scratch[];
[[noreturn]] void hal_enter_user_mode_asm(const hal::arm::TrapFrame32* frame);
}

namespace hal::arm {

#ifndef KRNL_KERN_VIRT_BASE
#define KRNL_KERN_VIRT_BASE 0xC0000000
#endif
constexpr uint32_t kKernVirtBase = KRNL_KERN_VIRT_BASE;
constexpr uint32_t kMmioVirtBase = 0xF0000000u;
constexpr uint32_t kUserVirtBase = 0x10000000u;
constexpr size_t   kUserVirtSize = 0x30000000u; // 768 MiB ([0x10000000, 0x40000000) in TTBR0)

constexpr uint32_t kCpsrUser     = 0x00000010u; // USR mode, IRQ/FIQ enabled
constexpr uint32_t kCpsrIrqMask  = 0x00000080u;

struct TrapFrame32 {
    uint32_t r[13];
    uint32_t sp;
    uint32_t lr;
    uint32_t pc;
    uint32_t cpsr;
    uint32_t vector; // 0=und, 1=svc, 2=pabt, 3=dabt, 4=irq
    uint32_t fsr;
    uint32_t far;
};
static_assert(sizeof(TrapFrame32) == 80, "TrapFrame32 must be 80 bytes");
static_assert(sizeof(TrapFrame32) <= sizeof(hal::TaskContext::storage), "TaskContext too small for ARM32");

// Portable ARMv6 + ARMv7 CP15 barriers & cache/TLB maintenance.
#if __ARM_ARCH >= 7
inline void dsb() { asm volatile("dsb" ::: "memory"); }
inline void dmb() { asm volatile("dmb" ::: "memory"); }
inline void isb() { asm volatile("isb" ::: "memory"); }
#else
inline void dsb() {
    uint32_t zero = 0;
    asm volatile("mcr p15, 0, %0, c7, c10, 4" : : "r"(zero) : "memory");
}

inline void dmb() {
    uint32_t zero = 0;
    asm volatile("mcr p15, 0, %0, c7, c10, 5" : : "r"(zero) : "memory");
}

inline void isb() {
    uint32_t zero = 0;
    asm volatile("mcr p15, 0, %0, c7, c5, 4" : : "r"(zero) : "memory");
}
#endif

inline void dccmvac(uintptr_t va) {
    asm volatile("mcr p15, 0, %0, c7, c10, 1" : : "r"(va) : "memory");
}

// Clean and invalidate to memory
inline void dccimvac(uintptr_t va) {
    asm volatile("mcr p15, 0, %0, c7, c14, 1" : : "r"(va) : "memory");
}

inline void iciallu() {
    uint32_t zero = 0;
    asm volatile("mcr p15, 0, %0, c7, c5, 0" : : "r"(zero) : "memory");
}

inline void tlbiall() {
    asm volatile("mcr p15, 0, %0, c8, c7, 0" : : "r"(0) : "memory");
    dsb();
    isb();
}

inline void tlbiasid(uint32_t asid, bool smp = false) {
#if __ARM_ARCH >= 7
    if (smp) asm volatile("mcr p15, 0, %0, c8, c3, 2" : : "r"(asid & 0xFFu) : "memory"); // TLBIASIDIS
    else asm volatile("mcr p15, 0, %0, c8, c7, 2" : : "r"(asid & 0xFFu) : "memory");
#else
    (void)smp;
    asm volatile("mcr p15, 0, %0, c8, c7, 2" : : "r"(asid & 0xFFu) : "memory");
#endif
    dsb();
    isb();
}

inline void tlbimva(uint32_t va, uint32_t asid, bool smp = false) {
    const uint32_t val = (va & ~0xFFFu) | (asid & 0xFFu);
#if __ARM_ARCH >= 7
    if (smp) asm volatile("mcr p15, 0, %0, c8, c3, 1" : : "r"(val) : "memory"); // TLBIMVAIS
    else asm volatile("mcr p15, 0, %0, c8, c7, 1" : : "r"(val) : "memory");
#else
    (void)smp;
    asm volatile("mcr p15, 0, %0, c8, c7, 1" : : "r"(val) : "memory");
#endif
    dsb();
    isb();
}

inline void set_tpidruro(uint32_t tp) {
    asm volatile("mcr p15, 0, %0, c13, c0, 3" : : "r"(tp) : "memory");
}

// Board-provided physical RAM base and IRQ handler hook.
struct PlatformHooks {
    uint32_t ram_phys_base;
    void (*on_irq)();
};

constexpr uint32_t kMaxAsid = 255u; // 0 is used while TTBR0 changes

struct AspaceRec {
    hal::PhysAddr l1_pa; // 4 KiB (1024 entries covering [0, 1 GiB))
    uint32_t birth;      // unique number of this address space
    uint32_t gen;        // unique number of the last change that can leave stale TLB entries
};

// What a CPU has in its TLB under an ASID
struct AsidUse {
    uint32_t birth, gen;
};

struct alignas(64) Cpu {
    AsidUse asids[kMaxAsid + 1u];
    TrapFrame32* current_task;
    hal::TaskContext* current_ctx;
    hal::AspaceId aspace;
    uint32_t scratch[4]; // hal_mode_scratch of the CPUs after the first
};

struct State {
    PlatformHooks hooks{};
    const hal::KernelCallbacks* callbacks = nullptr;
    hal::AspaceRegistry<AspaceRec> aspaces;
    uint32_t last_change = 0; // of the numbers in AspaceRec
    uint32_t page_share = 0;  // S bit of small pages, with more than one CPU
    bool has_vfp = false;
    alignas(16) uint8_t zero_fpu[544]{};
};

inline State g_state{};
inline hal::PerCpu<Cpu> g_cpus;
alignas(4096) inline uint32_t g_no_l1[1024]{}; // no user addresses

// TPIDRPRW has the CPU number.
inline hal::CpuId current_cpu_id() {
    uint32_t id = 0;
    asm volatile("mrc p15, 0, %0, c13, c0, 4" : "=r"(id));
    return id;
}
inline Cpu& this_cpu() { return g_cpus[current_cpu_id()]; }

inline uintptr_t phys_to_virt(hal::PhysAddr pa) {
    return static_cast<uintptr_t>(kKernVirtBase + (static_cast<uint32_t>(pa) - g_state.hooks.ram_phys_base));
}

inline uint32_t virt_to_phys(uintptr_t va) {
    return g_state.hooks.ram_phys_base + (static_cast<uint32_t>(va) - kKernVirtBase);
}

// Registers that every CPU has for itself
inline void init_cpu(hal::CpuId cpu) {
    asm volatile("mcr p15, 0, %0, c13, c0, 4" : : "r"(cpu));
    uint32_t cpacr = 0;
    asm volatile("mrc p15, 0, %0, c1, c0, 2" : "=r"(cpacr));
    cpacr |= (0xFu << 20); // CP10 & CP11 full access (EL0 + EL1)
    asm volatile("mcr p15, 0, %0, c1, c0, 2" : : "r"(cpacr));
    isb();
    asm volatile("mrc p15, 0, %0, c1, c0, 2" : "=r"(cpacr));
    if ((cpacr & (0xFu << 20)) == (0xFu << 20)) {
        const uint32_t fpexc = 0x40000000u; // EN=1
        asm volatile(".fpu vfpv2\n vmsr fpexc, %0" : : "r"(fpexc));
        isb();
        g_state.has_vfp = true;
    }
}

inline void fpu_save(uint8_t* buf) {
    if (!g_state.has_vfp) return;
    uint32_t fpscr = 0;
    asm volatile(
        ".fpu vfpv2\n"
        "vstmia %[p], {d0-d15}\n"
        "vmrs %[fpscr], fpscr\n"
        : [fpscr] "=r"(fpscr)
        : [p] "r"(buf)
        : "memory");
    *reinterpret_cast<uint32_t*>(buf + 128) = fpscr;
}

inline void fpu_restore(const uint8_t* buf) {
    if (!g_state.has_vfp) return;
    const uint32_t fpscr = *reinterpret_cast<const uint32_t*>(buf + 128);
    asm volatile(
        ".fpu vfpv2\n"
        "vldmia %[p], {d0-d15}\n"
        "vmsr fpscr, %[fpscr]\n"
        :
        : [p] "r"(buf), [fpscr] "r"(fpscr)
        : "memory");
}

inline void register_callbacks(const hal::KernelCallbacks* cb) {
    g_state.callbacks = cb;
    g_state.aspaces.init(cb, phys_to_virt, kMaxAsid);
}

inline uint32_t next_change() { return __atomic_add_fetch(&g_state.last_change, 1u, __ATOMIC_ACQ_REL); }
inline uint32_t asid_of(hal::AspaceId id) { return (id - 1u) % kMaxAsid + 1u; }

inline void set_ttbr0(hal::PhysAddr l1_pa) {
    const uint32_t zero = 0;
    dsb();
    asm volatile("mcr p15, 0, %0, c13, c0, 1" : : "r"(zero) : "memory"); // no walk may mix the old ASID and the new table
    isb();
    asm volatile("mcr p15, 0, %0, c2, c0, 0" : : "r"(static_cast<uint32_t>(l1_pa)) : "memory");
    isb();
}

inline void aspace_unload() {
    this_cpu().aspace = hal::kInvalidAspace;
    set_ttbr0(virt_to_phys(reinterpret_cast<uintptr_t>(g_no_l1)));
}

inline hal::AspaceId aspace_create() {
    if (!g_state.callbacks || !g_state.callbacks->alloc_pt_page) return hal::kInvalidAspace;
    const hal::AspaceId id = g_state.aspaces.alloc();
    if (id == hal::kInvalidAspace) return hal::kInvalidAspace;
    const hal::PhysAddr l1_pa = g_state.callbacks->alloc_pt_page();
    if (!l1_pa) {
        g_state.aspaces.release(id);
        return hal::kInvalidAspace;
    }
    auto* l1 = reinterpret_cast<uint32_t*>(phys_to_virt(l1_pa));
    for (size_t i = 0; i < 1024; ++i) l1[i] = 0;
    for (size_t off = 0; off < 4096; off += 32) dccmvac(reinterpret_cast<uintptr_t>(l1) + off);
    dsb();

    const uint32_t birth = next_change();
    *g_state.aspaces.get(id) = AspaceRec{l1_pa, birth, birth};
    return id;
}

inline void aspace_destroy(hal::AspaceId id) {
    AspaceRec* r = g_state.aspaces.get(id);
    if (!r || !r->l1_pa) return;
    const hal::PhysAddr l1_pa = r->l1_pa;
    r->l1_pa = 0;
    if (this_cpu().aspace == id) aspace_unload();
    if (g_state.callbacks && g_state.callbacks->tlb_shootdown_all) g_state.callbacks->tlb_shootdown_all();
    tlbiasid(asid_of(id), g_state.page_share != 0);
    auto* l1 = reinterpret_cast<uint32_t*>(phys_to_virt(l1_pa));
    for (size_t i = 0; i < 1024; ++i) {
        if ((l1[i] & 0x3u) == 0x1u) {
            const hal::PhysAddr l2_pa = l1[i] & ~0xFFFu;
            if (g_state.callbacks && g_state.callbacks->free_pt_page) g_state.callbacks->free_pt_page(l2_pa);
        }
    }
    if (g_state.callbacks && g_state.callbacks->free_pt_page) g_state.callbacks->free_pt_page(l1_pa);
    g_state.aspaces.release(id);
}

inline bool aspace_map_page(hal::AspaceId id, hal::VirtAddr va, hal::PhysAddr pa, uint32_t flags) {
    AspaceRec* r = g_state.aspaces.get(id);
    if (!r || !r->l1_pa) return false;
    const uint32_t v = static_cast<uint32_t>(va);
    if (v >= 0x40000000u) return false; // Must live in TTBR0 [0, 1 GiB)

    auto* l1 = reinterpret_cast<uint32_t*>(phys_to_virt(r->l1_pa));
    const uint32_t l1_idx = v >> 20;
    const uint32_t l2_idx = (v >> 12) & 0xFFu;

    uint32_t l1e = __atomic_load_n(&l1[l1_idx], __ATOMIC_ACQUIRE);
    if ((l1e & 0x3u) != 0x1u) {
        if (flags == 0) return true;
        if (!g_state.callbacks || !g_state.callbacks->alloc_pt_page) return false;
        const hal::PhysAddr l2_pa = g_state.callbacks->alloc_pt_page();
        if (!l2_pa) return false;
        auto* fresh = reinterpret_cast<uint32_t*>(phys_to_virt(l2_pa));
        for (size_t i = 0; i < 256; ++i) fresh[i] = 0;
        for (size_t off = 0; off < 1024; off += 32) dccmvac(reinterpret_cast<uintptr_t>(fresh) + off);
        dsb();
        const uint32_t entry = (static_cast<uint32_t>(l2_pa) & ~0x3FFu) | 0x1u;
        if (__atomic_compare_exchange_n(&l1[l1_idx], &l1e, entry, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
            l1e = entry;
            dccmvac(reinterpret_cast<uintptr_t>(&l1[l1_idx]));
            dsb();
        } else {
            g_state.callbacks->free_pt_page(l2_pa); // another CPU was first
        }
    }
    auto* l2 = reinterpret_cast<uint32_t*>(phys_to_virt(l1e & ~0xFFFu));

    uint32_t desc = 0;
    if (flags != 0) {
        // ARMv6/v7 small page with SCTLR.XP=1:
        // bit 0: XN, bit 1: 1, bits 3:2: C,B, bits 5:4: AP[1:0], bits 8:6: TEX, bit 10: S, bit 11: nG
        desc = (static_cast<uint32_t>(pa) & ~0xFFFu) | 0x2u | (1u << 11);
        if (!(flags & hal::kMapDevice)) desc |= 0xCu | g_state.page_share;       // write back
        else desc |= flags & hal::kMapWriteCombine ? 0x40u : 0x4u;              // Normal uncached or Device
        if (flags & hal::kMapProtNone) {
            desc |= (1u << 4) | 1u; // AP=001 (privileged only, user no-access), XN=1
        } else {
            desc |= (flags & hal::kMapWrite) ? (3u << 4) : (2u << 4);            // AP=011 (URW) vs AP=010 (URO)
            if (!(flags & hal::kMapExec)) desc |= 1u;                            // XN=1
        }
    }
    const uint32_t old = __atomic_exchange_n(&l2[l2_idx], desc, __ATOMIC_ACQ_REL), asid = asid_of(id);
    dccmvac(reinterpret_cast<uintptr_t>(&l2[l2_idx]));
    dsb();
    if (!(old & 0x2u)) return true; // the TLB keeps no entries that fault
    AsidUse& use = this_cpu().asids[asid];
    const uint32_t gen = next_change(), prev = __atomic_exchange_n(&r->gen, gen, __ATOMIC_ACQ_REL);
    if (g_state.page_share != 0 || use.birth == r->birth) tlbimva(v, asid, g_state.page_share != 0);
    if (use.birth == r->birth && use.gen == prev) use.gen = gen;
    return true;
}

inline bool aspace_query_page(hal::AspaceId id, hal::VirtAddr va, hal::PhysAddr* out_pa, uint32_t* out_flags) {
    const AspaceRec* r = g_state.aspaces.get(id);
    if (!r || !r->l1_pa || va >= 0x40000000u) return false;
    const auto* l1 = reinterpret_cast<const uint32_t*>(phys_to_virt(r->l1_pa));
    const uint32_t l1e = l1[va >> 20];
    if ((l1e & 0x3u) != 0x1u) return false;
    const auto* l2 = reinterpret_cast<const uint32_t*>(phys_to_virt(l1e & ~0xFFFu));
    const uint32_t l2e = l2[(va >> 12) & 0xFFu];
    if ((l2e & 0x2u) == 0) return false;
    if (out_pa) *out_pa = l2e & ~0xFFFu;
    if (out_flags) {
        const uint32_t ap = (l2e >> 4) & 3u;
        uint32_t f = (ap == 1u) ? hal::kMapProtNone : hal::kMapRead;
        if (ap == 3u) f |= hal::kMapWrite;
        if (ap != 1u && (l2e & 1u) == 0) f |= hal::kMapExec;
        if ((l2e & 0xCu) != 0xCu) f |= hal::kMapDevice;
        *out_flags = f;
    }
    return true;
}

inline void aspace_switch(hal::AspaceId id) {
    const AspaceRec* r = g_state.aspaces.get(id);
    if (!r || !r->l1_pa) return aspace_unload();
    const uint32_t asid = asid_of(id), gen = __atomic_load_n(&r->gen, __ATOMIC_ACQUIRE);
    Cpu& me = this_cpu();
    AsidUse& use = me.asids[asid];
    if (me.aspace == id && use.gen == gen) return;
    me.aspace = id;
    set_ttbr0(r->l1_pa);
    if (use.gen != gen) {
        tlbiasid(asid);
        use = AsidUse{r->birth, gen};
    }
    asm volatile("mcr p15, 0, %0, c13, c0, 1" : : "r"(asid) : "memory");
    isb();
}

inline void phys_write(hal::PhysAddr pa, const void* src, size_t len) {
    hal::phys_write_bytes(pa, src, len, phys_to_virt);
}

inline void phys_zero(hal::PhysAddr pa, size_t len) {
    hal::phys_zero_bytes(pa, len, phys_to_virt);
}

inline void icache_sync(hal::PhysAddr pa, size_t len) {
    const uintptr_t start = phys_to_virt(pa) & ~uintptr_t{31};
    const uintptr_t end = phys_to_virt(pa) + len;
    for (uintptr_t p = start; p < end; p += 32) dccmvac(p);
    dsb();
    if (g_state.page_share) asm volatile("mcr p15, 0, %0, c7, c1, 0" : : "r"(0) : "memory"); // ICIALLUIS
    else iciallu();
    dsb();
    isb();
}

// For devices that do not see the caches: the lines go to memory and are dropped.
inline void cache_clean(hal::PhysAddr pa, size_t len) {
    const uintptr_t start = phys_to_virt(pa) & ~uintptr_t{31}, end = phys_to_virt(pa) + len;
    for (uintptr_t p = start; p < end; p += 32) dccimvac(p);
    dsb();
}

inline bool translate_user(hal::VirtAddr va, bool write, hal::PhysAddr* out_pa) {
    uint32_t flags = 0;
    if (!aspace_query_page(this_cpu().aspace, va, out_pa, &flags)) return false;
    if ((flags & (hal::kMapDevice | hal::kMapProtNone)) != 0) return false;
    return !write || (flags & hal::kMapWrite) != 0;
}

inline bool copy_from_user(void* dst, hal::VirtAddr src_va, size_t len) {
    return hal::user_range_valid(src_va, len, kUserVirtBase, kUserVirtSize) &&
           hal::copy_from_user_pages<4096u>(dst, src_va, len, translate_user, phys_to_virt);
}

inline bool copy_to_user(hal::VirtAddr dst_va, const void* src, size_t len) {
    return hal::user_range_valid(dst_va, len, kUserVirtBase, kUserVirtSize) &&
           hal::copy_to_user_pages<4096u>(dst_va, src, len, translate_user, phys_to_virt);
}

inline void task_init_context(hal::TaskContext* ctx, hal::VirtAddr entry, hal::VirtAddr user_sp, hal::Word arg0) {
    auto* tf = reinterpret_cast<TrapFrame32*>(ctx);
    *tf = TrapFrame32{};
    tf->r[0] = static_cast<uint32_t>(arg0);
    tf->sp = static_cast<uint32_t>(user_sp);
    tf->pc = static_cast<uint32_t>(entry);
    tf->cpsr = kCpsrUser;
    ctx->fpu_valid = 0;
    ctx->step = false;
    ctx->tls = 0;
}

inline hal::Word ctx_get_retval(const hal::TaskContext* ctx) {
    return reinterpret_cast<const TrapFrame32*>(ctx)->r[0];
}
inline void ctx_set_retval(hal::TaskContext* ctx, hal::Word val) {
    reinterpret_cast<TrapFrame32*>(ctx)->r[0] = static_cast<uint32_t>(val);
}
inline void ctx_set_tls(hal::TaskContext* ctx, hal::Word tp) {
    ctx->tls = tp;
    if (ctx == this_cpu().current_ctx) set_tpidruro(static_cast<uint32_t>(tp));
}
inline hal::Word ctx_get_tls(const hal::TaskContext* ctx) { return ctx->tls; }

constexpr hal::RegDesc kRegs[] = {
    {"pc",   offsetof(TrapFrame32, pc),    4, hal::RegRole::kPc},
    {"sp",   offsetof(TrapFrame32, sp),    4, hal::RegRole::kSp},
    {"lr",   offsetof(TrapFrame32, lr),    4, hal::RegRole::kRa},
    {"fp",   offsetof(TrapFrame32, r[11]), 4, hal::RegRole::kFp},
    {"r0",   offsetof(TrapFrame32, r[0]),  4, hal::RegRole::kGp},
    {"r1",   offsetof(TrapFrame32, r[1]),  4, hal::RegRole::kGp},
    {"r2",   offsetof(TrapFrame32, r[2]),  4, hal::RegRole::kGp},
    {"r3",   offsetof(TrapFrame32, r[3]),  4, hal::RegRole::kGp},
    {"r4",   offsetof(TrapFrame32, r[4]),  4, hal::RegRole::kGp},
    {"r5",   offsetof(TrapFrame32, r[5]),  4, hal::RegRole::kGp},
    {"r6",   offsetof(TrapFrame32, r[6]),  4, hal::RegRole::kGp},
    {"r7",   offsetof(TrapFrame32, r[7]),  4, hal::RegRole::kGp},
    {"r8",   offsetof(TrapFrame32, r[8]),  4, hal::RegRole::kGp},
    {"r9",   offsetof(TrapFrame32, r[9]),  4, hal::RegRole::kGp},
    {"r10",  offsetof(TrapFrame32, r[10]), 4, hal::RegRole::kGp},
    {"r12",  offsetof(TrapFrame32, r[12]), 4, hal::RegRole::kGp},
    {"cpsr", offsetof(TrapFrame32, cpsr),  4, hal::RegRole::kStatus, 0xF0000000ULL},
};

inline bool ctx_reg(const hal::TaskContext* ctx, uint32_t idx, hal::CtxReg& out) {
    return hal::ctx_reg_from_table(kRegs, sizeof(kRegs) / sizeof(kRegs[0]), ctx, idx, out);
}
inline bool ctx_set_reg(hal::TaskContext* ctx, uint32_t idx, hal::Word val) {
    return hal::ctx_set_reg_from_table(kRegs, sizeof(kRegs) / sizeof(kRegs[0]), ctx, idx, val);
}
inline void ctx_set_step(hal::TaskContext* ctx, bool on) { ctx->step = on; }
inline void task_grant_io(hal::TaskContext*) {}

inline void ctx_store(hal::TaskContext* ctx) {
    if (!ctx || this_cpu().current_ctx != ctx) return;
    fpu_save(ctx->fpu);
    ctx->fpu_valid = 1;
}

inline void ctx_load(const hal::TaskContext* ctx) {
    if (!ctx || this_cpu().current_ctx != ctx) return;
    fpu_restore(ctx->fpu_valid ? ctx->fpu : g_state.zero_fpu);
    set_tpidruro(static_cast<uint32_t>(ctx->tls));
}

inline void task_set_current(hal::TaskContext* ctx, hal::AspaceId aspace) {
    Cpu& me = this_cpu();
    if (me.current_ctx != ctx) {
        ctx_store(me.current_ctx);
        me.current_ctx = ctx;
        ctx_load(ctx);
    }
    me.current_task = ctx ? reinterpret_cast<TrapFrame32*>(ctx) : nullptr;
    aspace_switch(aspace);
}

[[noreturn]] inline void task_run_current() {
    hal_enter_user_mode_asm(this_cpu().current_task);
}

// ARMv7 has only the WFI instruction, ARMv6 the CP15 operation and takes the instruction as a no-op.
inline void wfi() {
    dsb();
#if __ARM_ARCH < 7
    asm volatile("mcr p15, 0, %0, c7, c0, 4" : : "r"(0) : "memory");
#endif
    asm volatile("wfi" ::: "memory");
}

// A pending interrupt ends the wait also while masked, so none is missed before it.
inline void wait_for_interrupt() {
    wfi();
    asm volatile("cpsie i\n nop" ::: "memory");
    isb();
    asm volatile("cpsid i" ::: "memory");
}

[[noreturn]] inline void halt() {
    asm volatile("cpsid if" ::: "memory");
    for (;;) wfi();
}

[[noreturn]] inline void cpu_idle() {
    for (;;) wait_for_interrupt();
}

// For platforms with one CPU
inline const char* cpu_start(hal::CpuId, void (*)(hal::CpuId)) { return "single CPU platform"; }
inline void ipi_send(hal::CpuId) {}
inline void shutdown() { halt(); }
inline uint32_t pci_read32(uint8_t, uint8_t, uint8_t, uint16_t) { return 0xFFFFFFFFu; }
inline void pci_write32(uint8_t, uint8_t, uint8_t, uint16_t, uint32_t) {}

inline void trap_dispatch(TrapFrame32* frame) {
    const bool from_user = (frame->cpsr & 0x1Fu) == 0x10u;
    Cpu& me = this_cpu();
    if (from_user && me.current_task) *me.current_task = *frame;
    TrapFrame32* caller = from_user ? me.current_task : nullptr;

    if (frame->vector == 4u) { // IRQ
        if (g_state.hooks.on_irq) g_state.hooks.on_irq();
        if (from_user && me.current_task) *frame = *me.current_task;
        return;
    }

    if (frame->vector == 1u) { // SVC (syscall)
        if (g_state.callbacks && g_state.callbacks->on_syscall) {
            const intptr_t res = g_state.callbacks->on_syscall(frame->r[7], frame->r[0], frame->r[1], frame->r[2]);
            if (caller && me.current_task == caller) caller->r[0] = static_cast<uint32_t>(res);
            else if (!caller) frame->r[0] = static_cast<uint32_t>(res);
        } else if (caller && me.current_task == caller) {
            caller->r[0] = static_cast<uint32_t>(-1);
        }
        if (from_user && me.current_task) *frame = *me.current_task;
        return;
    }

    if (!from_user) halt();

    // Prefetch abort with IFSR status == 0x2 (debug event / bkpt #0)
    if (frame->vector == 2u && (frame->fsr & 0x40Fu) == 2u && caller && g_state.callbacks &&
        g_state.callbacks->on_debug_trap(hal::DebugTrap::kBreakpoint)) {
        *frame = *me.current_task;
        return;
    }

    if (g_state.callbacks && g_state.callbacks->on_user_fault) {
        const hal::VirtAddr fault_addr = (frame->vector == 2u) ? frame->pc : frame->far;
        g_state.callbacks->on_user_fault(frame->vector, frame->pc, fault_addr);
        if (me.current_task) {
            *frame = *me.current_task;
            return;
        }
    }
    halt();
}

} // namespace hal::arm
