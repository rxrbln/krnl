// PowerPC 64-bit Mac99 (970) HAL (OpenPIC, SLB/HTAB MMU, UniNorth PCI)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "hal/hal.h"
#include "abi/endian.h"
#include "../../common/aspace_registry.h"
#include "../../common/boot_mods.h"
#include "../../common/ieee1275.h"
#include "../../common/rtc.h"
#include "../../common/soft_page_table.h"

extern "C" {
extern char _trap_stack_top[];

void hal_vec_dsi();
void hal_vec_dslb();
void hal_vec_isi();
void hal_vec_islb();
void hal_vec_prog();
void hal_vec_dec();
void hal_vec_sc();
void hal_vec_trace();
[[noreturn]] void hal_enter_user_mode_asm(uint64_t entry, uint64_t user_sp, uint64_t arg0, uint64_t srr1);
}

namespace {

using hal::ieee1275::kEsccCtrl;
using hal::ieee1275::kEsccPage;
using hal::ieee1275::mmio_r8;
constexpr hal::IrqId kConsoleIrq = 1;
using hal::ieee1275::console_putc;
using hal::ieee1275::console_write;
using hal::ieee1275::pci_read32;
using hal::ieee1275::pci_write32;
using hal::ieee1275::shutdown;
using hal::ieee1275::reboot;

// QEMU mac99 PowerPC 970 timebase/decrementer frequency (~33 MHz on G5 / 25 MHz on mac99).
constexpr uint64_t kPpc64TimebaseHz = 25'000'000ULL;

constexpr uint64_t kUserVirtBase = 0x0000001000000000ULL; // ESID = 0x100
constexpr size_t   kUserVirtSize = 1024ULL * 1024 * 1024; // 1 GiB (4 x 256 MiB SLB segments)
constexpr size_t   kUserSlbSegs  = 4u;

// Each address space owns kUserSlbSegs consecutive VSIDs from kUserVsidBase; the kernel runs
// in real mode without VSIDs. The 970 implements a 65-bit virtual address (37-bit VSID).
constexpr uint64_t kUserVsidBase = 0x1000ULL, kVsidLimit = 1ULL << 37;
constexpr uint64_t kVsidIds = (kVsidLimit - kUserVsidBase) / kUserSlbSegs - 1u;
constexpr uint32_t kMaxAspaces = kVsidIds < 0xFFFFFFFFULL ? static_cast<uint32_t>(kVsidIds) : 0xFFFFFFFFu;

// Hashed page table, 2048 groups of 8 entries: a cache of the page tables of the address spaces, refilled on a miss.
alignas(262144) uint64_t g_htab[32768];

struct AspaceRec {
    hal::SoftPageTable pt;
};
static_assert(kUserVirtSize / 4096 <= hal::SoftPageTable::kMaxPages);
hal::AspaceRegistry<AspaceRec> g_aspaces;

hal::MemRegion  g_mem_regions[1];
hal::BootModule g_boot_modules[hal::kMaxBootModules];

uint64_t timer_now() {
    uint64_t tb = 0;
    asm volatile("mftb %0" : "=r"(tb));
    return tb;
}

void timer_set_next(uint64_t deadline_ticks) {
    const uint64_t now = timer_now();
    uint64_t delta = (deadline_ticks > now) ? (deadline_ticks - now) : 1u;
    if (delta > 0x7FFFFFFFULL) delta = 0x7FFFFFFFULL;
    const uint32_t dec = static_cast<uint32_t>(delta);
    asm volatile("mtdec %0" : : "r"(dec));
}

void install_vector(uintptr_t vec_addr, void (*handler)()) {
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

void init_ppc64_mmu() {
    for (size_t i = 0; i < 32768; ++i) g_htab[i] = 0;
    const uint64_t sdr1 = reinterpret_cast<uint64_t>(&g_htab[0]) & ~0x3FFFFULL; // HTABSIZE=0 (256 KiB)
    asm volatile("sync; mtsdr1 %0; isync; slbia; isync" : : "r"(sdr1) : "memory");
}

const hal::KernelCallbacks* g_callbacks = nullptr;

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

TrapFrame64*  g_current_task   = nullptr;
hal::AspaceId g_current_aspace = 0;

// The kernel runs in real mode, so physical addresses are kernel pointers.
uintptr_t phys_ptr(hal::PhysAddr pa) { return static_cast<uintptr_t>(pa); }

void register_callbacks(const hal::KernelCallbacks* cb) {
    g_callbacks = cb;
    g_aspaces.init(cb, phys_ptr, kMaxAspaces);
}
// No driver for the interrupt controller yet: drivers of PCI devices poll.
bool irq_enable(hal::IrqId irq) { return irq == kConsoleIrq; }
hal::BootClock g_clock;
uint64_t rtc_read_epoch() {
    return g_clock.now(hal::ieee1275::cuda_get_time, timer_now(), static_cast<uint32_t>(kPpc64TimebaseHz));
}

hal::AspaceId aspace_create() {
    const hal::AspaceId id = g_aspaces.alloc();
    if (id == hal::kInvalidAspace || g_aspaces.get(id)->pt.init(g_callbacks, phys_ptr)) return id;
    g_aspaces.release(id);
    return hal::kInvalidAspace;
}

inline uint64_t make_vsid(hal::AspaceId id, uint64_t va) {
    const uint64_t seg = (va - kUserVirtBase) >> 28; // 0..3 (256 MiB segments)
    return kUserVsidBase + static_cast<uint64_t>(id) * kUserSlbSegs + (seg & 3ULL);
}

void load_user_slb(hal::AspaceId id) {
    asm volatile("isync; slbia; isync" ::: "memory");
    if (!g_aspaces.get(id)) return;
    for (uint64_t seg = 0; seg < kUserSlbSegs; ++seg) {
        const uint64_t seg_va = kUserVirtBase + (seg << 28);
        const uint64_t vsid = make_vsid(id, seg_va);
        const uint64_t slb_rs = (vsid << 12) | (1ULL << 10);
        const uint64_t slb_rb = (seg_va & ~0xFFFFFFFULL) | (1ULL << 27) | seg;
        asm volatile("slbmte %0, %1" : : "r"(slb_rs), "r"(slb_rb) : "memory");
    }
    asm volatile("isync" ::: "memory");
}

void aspace_destroy(hal::AspaceId id) {
    AspaceRec* r = g_aspaces.get(id);
    if (!r) return;
    const uint64_t vsid_base = make_vsid(id, kUserVirtBase);
    asm volatile("ptesync" ::: "memory");
    for (size_t i = 0; i < 32768; i += 2) {
        if ((g_htab[i] & 1ULL) == 0) continue;
        const uint64_t vsid = g_htab[i] >> 12;
        if (vsid < vsid_base || vsid >= vsid_base + kUserSlbSegs) continue;
        // Page index: low 11 bits from the PTEG hash, high 5 bits from the AVPN.
        const uint64_t pteg = (i / 16u) ^ (((g_htab[i] & 2ULL) != 0) ? 0x7FFULL : 0ULL);
        const uint64_t pidx = ((pteg ^ vsid) & 0x7FFULL) | (((g_htab[i] >> 7) & 0x1FULL) << 11);
        const uint64_t va = kUserVirtBase + ((vsid - vsid_base) << 28) + (pidx << 12);
        g_htab[i] = 0; // word 1 stays: once V drops, a concurrent insert may take the slot
        asm volatile("ptesync; tlbie %0" : : "r"(va) : "memory");
    }
    // The ID, and with it the VSIDs, becomes reusable only after the TLB is clean.
    asm volatile("eieio; tlbsync; ptesync" ::: "memory");
    r->pt.release(g_callbacks, phys_ptr);
    g_aspaces.release(id);
    load_user_slb(g_current_aspace); // drops the segments of id, the running task keeps its own
}

size_t page_index(hal::VirtAddr va) { return static_cast<size_t>(va - kUserVirtBase) >> 12; }

bool aspace_query_page(hal::AspaceId aspace, hal::VirtAddr va, hal::PhysAddr* out_pa, uint32_t* out_flags) {
    const AspaceRec* r = g_aspaces.get(aspace);
    if (!r || (va & 0xFFF) != 0 || va < kUserVirtBase || va >= kUserVirtBase + kUserVirtSize) return false;
    const uint64_t e = r->pt.get(page_index(va), phys_ptr);
    if (!e) return false;
    if (out_pa) *out_pa = static_cast<hal::PhysAddr>(e & ~0xFFFULL);
    if (out_flags) *out_flags = hal::kMapRead | hal::kMapExec | (static_cast<uint32_t>(e) & hal::kMapWrite);
    return true;
}

void tlb_invalidate(uint64_t va) {
    asm volatile("ptesync; tlbie %0; eieio; tlbsync; ptesync" : : "r"(va) : "memory");
}

// Puts page table entry e of va into the hashed table, or takes va out of it if e is 0.
void htab_set(hal::AspaceId aspace, uint64_t va, uint64_t e) {
    const uint64_t vsid = make_vsid(aspace, va), page = (va >> 12) & 0xFFFFULL;
    const uint64_t avpn = (((vsid << 16) | page) >> 11) << 7;
    uint64_t* const group = &g_htab[static_cast<size_t>((vsid ^ page) & 0x7FFu) * 16u];
    uint64_t* at = nullptr;
    for (size_t i = 0; i < 8; ++i) {
        uint64_t* const p = &group[i * 2];
        if ((*p & 1ULL) != 0 && (*p & ~0x7FULL) == avpn) {
            *p = 0;
            tlb_invalidate(va);
        }
        if ((*p & 1ULL) == 0 && !at) at = p;
    }
    if (!e) return;
    if (!at) {
        static uint32_t next = 0;
        at = &group[(next++ & 7u) * 2];
        // Segment and page of the old entry: the group gives the low 11 bits of the page, the tag the others.
        const uint64_t old_vsid = *at >> 12;
        const uint64_t old_page = ((vsid ^ page ^ old_vsid) & 0x7FFULL) | (((*at >> 7) & 0x1FULL) << 11);
        *at = 0;
        tlb_invalidate(kUserVirtBase + (((old_vsid - kUserVsidBase) % kUserSlbSegs) << 28) + (old_page << 12));
    }
    const uint32_t flags = static_cast<uint32_t>(e) & 0xFFFu;
    // MMIO: I|G; write-combining: I only (unguarded, stores may be gathered); memory: M.
    const uint64_t wimg = (flags & hal::kMapDevice) ? ((flags & hal::kMapWriteCombine) ? 0x20ULL : 0x28ULL) : 0x10ULL;
    const uint64_t pp = (flags & hal::kMapWrite) ? 2ULL : 3ULL;
    at[1] = (e & ~0xFFFULL) | (1ULL << 8) | (1ULL << 7) | wimg | pp; // R and C are set already
    asm volatile("eieio" ::: "memory");
    at[0] = avpn | 1ULL; // V=1, H=0, L=0 (4 KiB)
    asm volatile("ptesync" ::: "memory");
}

bool aspace_map_page(hal::AspaceId aspace, hal::VirtAddr va, hal::PhysAddr pa, uint32_t flags) {
    AspaceRec* r = g_aspaces.get(aspace);
    if (!r || va < kUserVirtBase || va >= kUserVirtBase + kUserVirtSize) return false;
    const uint64_t e = flags ? (static_cast<uint64_t>(pa) & ~0xFFFULL) | flags : 0;
    if (!r->pt.set(page_index(va), e, g_callbacks, phys_ptr)) return false;
    htab_set(aspace, va & ~0xFFFULL, e);
    return true;
}

// A miss of the hashed table (status: DSISR or SRR1) for a page that is mapped.
bool htab_refill(uint64_t va, uint64_t status) {
    const AspaceRec* r = g_aspaces.get(g_current_aspace);
    if (!r || (status & 0x40000000ULL) == 0 || va < kUserVirtBase || va >= kUserVirtBase + kUserVirtSize) return false;
    const uint64_t e = r->pt.get(page_index(va), phys_ptr);
    if (e) htab_set(g_current_aspace, va & ~0xFFFULL, e);
    return e != 0;
}

void aspace_switch(hal::AspaceId aspace) {
    g_current_aspace = aspace;
    load_user_slb(aspace);
}

void phys_write(hal::PhysAddr dst, const void* src, size_t len) {
    auto* d = reinterpret_cast<uint8_t*>(dst);
    const auto* s = static_cast<const uint8_t*>(src);
    for (size_t i = 0; i < len; ++i) d[i] = s[i];
}

void icache_sync(hal::PhysAddr pa, size_t len) {
    const uintptr_t start = static_cast<uintptr_t>(pa) & ~uintptr_t{31}, end = static_cast<uintptr_t>(pa) + len;
    for (uintptr_t a = start; a < end; a += 32) asm volatile("dcbst 0, %0" : : "r"(a) : "memory");
    asm volatile("sync" ::: "memory");
    for (uintptr_t a = start; a < end; a += 32) asm volatile("icbi 0, %0" : : "r"(a) : "memory");
    asm volatile("sync; isync" ::: "memory");
}

void phys_zero(hal::PhysAddr dst, size_t len) {
    auto* d = reinterpret_cast<uint8_t*>(dst);
    for (size_t i = 0; i < len; ++i) d[i] = 0;
}

bool copy_from_user(void* dst, hal::VirtAddr src_va, size_t len) {
    if (len == 0) return true;
    if (src_va < kUserVirtBase || src_va >= kUserVirtBase + kUserVirtSize ||
        len > (kUserVirtBase + kUserVirtSize) - src_va) {
        return false;
    }
    auto* out = static_cast<uint8_t*>(dst);
    size_t done = 0;
    while (done < len) {
        const uint64_t va = src_va + done;
        const size_t off = static_cast<size_t>(va & 0xFFFULL);
        hal::PhysAddr pa = 0;
        if (!aspace_query_page(g_current_aspace, va & ~0xFFFULL, &pa, nullptr) || pa == 0) return false;
        size_t chunk = 4096u - off;
        if (chunk > len - done) chunk = len - done;
        const auto* src = reinterpret_cast<const uint8_t*>(pa + off);
        for (size_t i = 0; i < chunk; ++i) out[done + i] = src[i];
        done += chunk;
    }
    return true;
}

bool copy_to_user(hal::VirtAddr dst_va, const void* src, size_t len) {
    if (len == 0) return true;
    if (dst_va < kUserVirtBase || dst_va >= kUserVirtBase + kUserVirtSize ||
        len > (kUserVirtBase + kUserVirtSize) - dst_va) {
        return false;
    }
    const auto* in = static_cast<const uint8_t*>(src);
    size_t done = 0;
    while (done < len) {
        const uint64_t va = dst_va + done;
        const size_t off = static_cast<size_t>(va & 0xFFFULL);
        hal::PhysAddr pa = 0;
        uint32_t flags = 0;
        if (!aspace_query_page(g_current_aspace, va & ~0xFFFULL, &pa, &flags) || pa == 0) return false;
        if ((flags & hal::kMapWrite) == 0) return false;
        size_t chunk = 4096u - off;
        if (chunk > len - done) chunk = len - done;
        auto* dst = reinterpret_cast<uint8_t*>(pa + off);
        for (size_t i = 0; i < chunk; ++i) dst[i] = in[done + i];
        done += chunk;
    }
    return true;
}

constexpr uint64_t kMsrVec = 1ULL << 25;
bool g_has_altivec = false;

bool detect_altivec() {
    uint32_t pvr = 0;
    asm volatile("mfspr %0, 287" : "=r"(pvr));
    const uint16_t ver = static_cast<uint16_t>(pvr >> 16);
    return ver == 0x0039u || ver == 0x003Cu || ver == 0x0044u || ver == 0x0045u ||
           ver == 0x003Eu || ver == 0x003Fu || ver == 0x004Bu || ver == 0x004Du ||
           ver == 0x004Eu || ver == 0x0080u;
}

void task_init_context(hal::TaskContext* ctx, hal::VirtAddr entry, hal::VirtAddr user_sp, hal::Word arg0) {
    auto* f = reinterpret_cast<TrapFrame64*>(ctx);
    *f = TrapFrame64{};
    ctx->fpu_valid = 0;
    ctx->altivec.valid = 0;
    ctx->step = false;
    f->r[1]  = user_sp;                  // argc is at 0(r1), as on Linux
    f->r[3]  = arg0;
    f->r[12] = entry;                    // ELFv2 global entry point address for TOC (r2) setup
    f->srr0  = entry;
    f->srr1  = (1ULL << 63) | 0xF030ULL | (g_has_altivec ? kMsrVec : 0ULL); // SF | EE | PR | FP | ME | IR | DR | (VEC)
}

// Saved user registers in report order for kernel fault logs.
constexpr uint32_t kMsrSe = 0x400; // trap after the next instruction

constexpr hal::RegDesc kCtxRegs[] = {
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
bool ctx_reg(const hal::TaskContext* ctx, uint32_t idx, hal::CtxReg& out) {
    return hal::ctx_reg_from_table(kCtxRegs, sizeof(kCtxRegs) / sizeof(kCtxRegs[0]), ctx, idx, out);
}
bool ctx_set_reg(hal::TaskContext* ctx, uint32_t idx, hal::Word value) {
    return hal::ctx_set_reg_from_table(kCtxRegs, sizeof(kCtxRegs) / sizeof(kCtxRegs[0]), ctx, idx, value);
}

void ctx_set_step(hal::TaskContext* ctx, bool on) {
    auto* f = reinterpret_cast<TrapFrame64*>(ctx);
    f->srr1 = on ? f->srr1 | kMsrSe : f->srr1 & ~static_cast<uint64_t>(kMsrSe);
    ctx->step = on;
}

hal::Word ctx_get_retval(const hal::TaskContext* ctx) {
    return reinterpret_cast<const TrapFrame64*>(ctx)->r[3];
}

void ctx_set_retval(hal::TaskContext* ctx, hal::Word value) {
    reinterpret_cast<TrapFrame64*>(ctx)->r[3] = value;
}

void task_grant_io(hal::TaskContext*) {}

void ctx_set_tls(hal::TaskContext* ctx, hal::Word tls) { reinterpret_cast<TrapFrame64*>(ctx->storage)->r[13] = tls; }
hal::Word ctx_get_tls(const hal::TaskContext* ctx) {
    return static_cast<hal::Word>(reinterpret_cast<const TrapFrame64*>(ctx->storage)->r[13]);
}

hal::TaskContext* g_current_ctx = nullptr;
alignas(16) const uint8_t g_zero_fpu[544]{};
alignas(16) const hal::TaskContext::AltiVecState g_zero_altivec{};

void fpu_save(uint8_t* p) {
    uint64_t msr = 0, msr_fp = 0;
    asm volatile(
        "mfmsr %[msr]\n"
        "ori %[msr_fp], %[msr], 0x2000\n"
        "mtmsrd %[msr_fp]\nisync\n"
        "stfd 0,   0(%[p])\n"  "stfd 1,   8(%[p])\n"  "stfd 2,  16(%[p])\n"  "stfd 3,  24(%[p])\n"
        "stfd 4,  32(%[p])\n"  "stfd 5,  40(%[p])\n"  "stfd 6,  48(%[p])\n"  "stfd 7,  56(%[p])\n"
        "stfd 8,  64(%[p])\n"  "stfd 9,  72(%[p])\n"  "stfd 10, 80(%[p])\n"  "stfd 11, 88(%[p])\n"
        "stfd 12, 96(%[p])\n"  "stfd 13,104(%[p])\n"  "stfd 14,112(%[p])\n"  "stfd 15,120(%[p])\n"
        "stfd 16,128(%[p])\n"  "stfd 17,136(%[p])\n"  "stfd 18,144(%[p])\n"  "stfd 19,152(%[p])\n"
        "stfd 20,160(%[p])\n"  "stfd 21,168(%[p])\n"  "stfd 22,176(%[p])\n"  "stfd 23,184(%[p])\n"
        "stfd 24,192(%[p])\n"  "stfd 25,200(%[p])\n"  "stfd 26,208(%[p])\n"  "stfd 27,216(%[p])\n"
        "stfd 28,224(%[p])\n"  "stfd 29,232(%[p])\n"  "stfd 30,240(%[p])\n"  "stfd 31,248(%[p])\n"
        "mffs 0\nstfd 0, 256(%[p])\nlfd 0, 0(%[p])\n"
        "mtmsrd %[msr]\nisync\n"
        : [msr] "=&r"(msr), [msr_fp] "=&r"(msr_fp)
        : [p] "b"(p)
        : "memory");
}

void fpu_restore(const uint8_t* p) {
    uint64_t msr = 0, msr_fp = 0;
    asm volatile(
        "mfmsr %[msr]\n"
        "ori %[msr_fp], %[msr], 0x2000\n"
        "mtmsrd %[msr_fp]\nisync\n"
        "lfd 0, 256(%[p])\nmtfsf 0xFF, 0\n"
        "lfd 0,   0(%[p])\n"  "lfd 1,   8(%[p])\n"  "lfd 2,  16(%[p])\n"  "lfd 3,  24(%[p])\n"
        "lfd 4,  32(%[p])\n"  "lfd 5,  40(%[p])\n"  "lfd 6,  48(%[p])\n"  "lfd 7,  56(%[p])\n"
        "lfd 8,  64(%[p])\n"  "lfd 9,  72(%[p])\n"  "lfd 10, 80(%[p])\n"  "lfd 11, 88(%[p])\n"
        "lfd 12, 96(%[p])\n"  "lfd 13,104(%[p])\n"  "lfd 14,112(%[p])\n"  "lfd 15,120(%[p])\n"
        "lfd 16,128(%[p])\n"  "lfd 17,136(%[p])\n"  "lfd 18,144(%[p])\n"  "lfd 19,152(%[p])\n"
        "lfd 20,160(%[p])\n"  "lfd 21,168(%[p])\n"  "lfd 22,176(%[p])\n"  "lfd 23,184(%[p])\n"
        "lfd 24,192(%[p])\n"  "lfd 25,200(%[p])\n"  "lfd 26,208(%[p])\n"  "lfd 27,216(%[p])\n"
        "lfd 28,224(%[p])\n"  "lfd 29,232(%[p])\n"  "lfd 30,240(%[p])\n"  "lfd 31,248(%[p])\n"
        "mtmsrd %[msr]\nisync\n"
        : [msr] "=&r"(msr), [msr_fp] "=&r"(msr_fp)
        : [p] "b"(p)
        : "memory");
}

void altivec_save(hal::TaskContext::AltiVecState& v) {
    uint64_t msr = 0, msr_v = 0;
    uint32_t vrsave = 0;
    uint8_t* p = v.regs;
    asm volatile(
        ".machine push\n.machine altivec\n"
        "mfmsr %[msr]\n"
        "oris %[msr_v], %[msr], 0x0200\n"
        "mtmsrd %[msr_v]\nisync\n"
        "stvx 0, 0, %[p]\naddi %[p], %[p], 16\n"  "stvx 1, 0, %[p]\naddi %[p], %[p], 16\n"
        "stvx 2, 0, %[p]\naddi %[p], %[p], 16\n"  "stvx 3, 0, %[p]\naddi %[p], %[p], 16\n"
        "stvx 4, 0, %[p]\naddi %[p], %[p], 16\n"  "stvx 5, 0, %[p]\naddi %[p], %[p], 16\n"
        "stvx 6, 0, %[p]\naddi %[p], %[p], 16\n"  "stvx 7, 0, %[p]\naddi %[p], %[p], 16\n"
        "stvx 8, 0, %[p]\naddi %[p], %[p], 16\n"  "stvx 9, 0, %[p]\naddi %[p], %[p], 16\n"
        "stvx 10, 0, %[p]\naddi %[p], %[p], 16\n" "stvx 11, 0, %[p]\naddi %[p], %[p], 16\n"
        "stvx 12, 0, %[p]\naddi %[p], %[p], 16\n" "stvx 13, 0, %[p]\naddi %[p], %[p], 16\n"
        "stvx 14, 0, %[p]\naddi %[p], %[p], 16\n" "stvx 15, 0, %[p]\naddi %[p], %[p], 16\n"
        "stvx 16, 0, %[p]\naddi %[p], %[p], 16\n" "stvx 17, 0, %[p]\naddi %[p], %[p], 16\n"
        "stvx 18, 0, %[p]\naddi %[p], %[p], 16\n" "stvx 19, 0, %[p]\naddi %[p], %[p], 16\n"
        "stvx 20, 0, %[p]\naddi %[p], %[p], 16\n" "stvx 21, 0, %[p]\naddi %[p], %[p], 16\n"
        "stvx 22, 0, %[p]\naddi %[p], %[p], 16\n" "stvx 23, 0, %[p]\naddi %[p], %[p], 16\n"
        "stvx 24, 0, %[p]\naddi %[p], %[p], 16\n" "stvx 25, 0, %[p]\naddi %[p], %[p], 16\n"
        "stvx 26, 0, %[p]\naddi %[p], %[p], 16\n" "stvx 27, 0, %[p]\naddi %[p], %[p], 16\n"
        "stvx 28, 0, %[p]\naddi %[p], %[p], 16\n" "stvx 29, 0, %[p]\naddi %[p], %[p], 16\n"
        "stvx 30, 0, %[p]\naddi %[p], %[p], 16\n" "stvx 31, 0, %[p]\n"
        "mfvscr 0\nstvx 0, 0, %[vscr]\n"
        "lvx 0, 0, %[v0]\n"
        "mfspr %[vrsave], 256\n"
        "mtmsrd %[msr]\nisync\n.machine pop\n"
        : [p] "+&b"(p), [msr] "=&r"(msr), [msr_v] "=&r"(msr_v), [vrsave] "=&r"(vrsave)
        : [vscr] "b"(v.vscr), [v0] "b"(v.regs)
        : "memory");
    v.vrsave = vrsave;
    v.valid = 1;
}

void altivec_restore(const hal::TaskContext::AltiVecState& v) {
    uint64_t msr = 0, msr_v = 0;
    const uint8_t* p = v.regs;
    asm volatile(
        ".machine push\n.machine altivec\n"
        "mfmsr %[msr]\n"
        "oris %[msr_v], %[msr], 0x0200\n"
        "mtmsrd %[msr_v]\nisync\n"
        "mtspr 256, %[vrsave]\n"
        "lvx 0, 0, %[vscr]\nmtvscr 0\n"
        "lvx 0, 0, %[p]\naddi %[p], %[p], 16\n"  "lvx 1, 0, %[p]\naddi %[p], %[p], 16\n"
        "lvx 2, 0, %[p]\naddi %[p], %[p], 16\n"  "lvx 3, 0, %[p]\naddi %[p], %[p], 16\n"
        "lvx 4, 0, %[p]\naddi %[p], %[p], 16\n"  "lvx 5, 0, %[p]\naddi %[p], %[p], 16\n"
        "lvx 6, 0, %[p]\naddi %[p], %[p], 16\n"  "lvx 7, 0, %[p]\naddi %[p], %[p], 16\n"
        "lvx 8, 0, %[p]\naddi %[p], %[p], 16\n"  "lvx 9, 0, %[p]\naddi %[p], %[p], 16\n"
        "lvx 10, 0, %[p]\naddi %[p], %[p], 16\n" "lvx 11, 0, %[p]\naddi %[p], %[p], 16\n"
        "lvx 12, 0, %[p]\naddi %[p], %[p], 16\n" "lvx 13, 0, %[p]\naddi %[p], %[p], 16\n"
        "lvx 14, 0, %[p]\naddi %[p], %[p], 16\n" "lvx 15, 0, %[p]\naddi %[p], %[p], 16\n"
        "lvx 16, 0, %[p]\naddi %[p], %[p], 16\n" "lvx 17, 0, %[p]\naddi %[p], %[p], 16\n"
        "lvx 18, 0, %[p]\naddi %[p], %[p], 16\n" "lvx 19, 0, %[p]\naddi %[p], %[p], 16\n"
        "lvx 20, 0, %[p]\naddi %[p], %[p], 16\n" "lvx 21, 0, %[p]\naddi %[p], %[p], 16\n"
        "lvx 22, 0, %[p]\naddi %[p], %[p], 16\n" "lvx 23, 0, %[p]\naddi %[p], %[p], 16\n"
        "lvx 24, 0, %[p]\naddi %[p], %[p], 16\n" "lvx 25, 0, %[p]\naddi %[p], %[p], 16\n"
        "lvx 26, 0, %[p]\naddi %[p], %[p], 16\n" "lvx 27, 0, %[p]\naddi %[p], %[p], 16\n"
        "lvx 28, 0, %[p]\naddi %[p], %[p], 16\n" "lvx 29, 0, %[p]\naddi %[p], %[p], 16\n"
        "lvx 30, 0, %[p]\naddi %[p], %[p], 16\n" "lvx 31, 0, %[p]\n"
        "mtmsrd %[msr]\nisync\n.machine pop\n"
        : [p] "+&b"(p), [msr] "=&r"(msr), [msr_v] "=&r"(msr_v)
        : [vscr] "b"(v.vscr), [vrsave] "r"(v.vrsave)
        : "memory");
}

void ctx_store(hal::TaskContext* ctx) {
    if (!ctx || g_current_ctx != ctx) return;
    fpu_save(ctx->fpu);
    ctx->fpu_valid = 1;
    if (g_has_altivec) altivec_save(ctx->altivec);
}

void ctx_load(const hal::TaskContext* ctx) {
    if (!ctx || g_current_ctx != ctx) return;
    fpu_restore(ctx->fpu_valid ? ctx->fpu : g_zero_fpu);
    if (g_has_altivec) altivec_restore(ctx->altivec.valid ? ctx->altivec : g_zero_altivec);
}

void task_set_current(hal::TaskContext* ctx, hal::AspaceId aspace) {
    const bool changed = g_current_ctx != ctx;
    if (changed) ctx_store(g_current_ctx);
    g_current_ctx = ctx;
    if (changed) ctx_load(ctx);
    g_current_task = ctx ? reinterpret_cast<TrapFrame64*>(ctx) : nullptr;
    g_current_aspace = aspace;
    aspace_switch(aspace);
}

[[noreturn]] void task_run_current() {
    aspace_switch(g_current_aspace);
    hal_enter_user_mode_asm(g_current_task->srr0, g_current_task->r[1], g_current_task->r[3], g_current_task->srr1);
}

hal::CpuId current_cpu_id() { return 0; }
const char* cpu_start(hal::CpuId, void (*)(hal::CpuId)) { return "single CPU platform"; }
void ipi_send(hal::CpuId) {}
[[noreturn]] void halt() { for (;;) {} }
[[noreturn]] void cpu_idle() { halt(); }

constexpr uint64_t kMsrPow = 1u << 18, kMsrEe = 1u << 15;

void wait_for_interrupt() {
    // The interrupt handler puts its frame below r1, past the red zone.
    uint64_t msr;
    asm volatile("mfmsr %0" : "=r"(msr));
    // It may also wake up without one, so interrupts are masked again here.
    asm volatile("addi 1, 1, -512; sync; mtmsrd %0; isync; mtmsrd %1; isync; addi 1, 1, 512"
                 : : "r"(msr | kMsrPow | kMsrEe), "r"(msr & ~(kMsrPow | kMsrEe)) : "memory");
}

} // namespace

extern "C" void hal_trap_handler(TrapFrame64* frame) {
    const bool from_user = (frame->srr1 & (1ULL << 14)) != 0; // MSR.PR
    if (from_user && g_current_task) *g_current_task = *frame;
    TrapFrame64* caller = from_user ? g_current_task : nullptr;

    if (frame->vector == 0x900) { // Decrementer timer interrupt
        if (!from_user) frame->srr1 &= ~(kMsrPow | kMsrEe); // ends the wait
        // The ESCC has no routed interrupt here. Sample RR0 without consuming data.
        if (g_callbacks && g_callbacks->on_irq && (mmio_r8(kEsccCtrl) & 1u)) g_callbacks->on_irq(kConsoleIrq);
        if (g_callbacks && g_callbacks->on_timer_tick) g_callbacks->on_timer_tick();
        if (from_user && g_current_task) *frame = *g_current_task;
        return;
    }

    if (frame->vector == 0xC00) { // System Call (sc)
        if (g_callbacks && g_callbacks->on_syscall) {
            intptr_t res = g_callbacks->on_syscall(frame->r[0], frame->r[3], frame->r[4], frame->r[5]);
            if (caller && g_current_task == caller) caller->r[3] = static_cast<uint64_t>(res);
            else if (!caller) frame->r[3] = static_cast<uint64_t>(res);
        } else if (caller && g_current_task == caller) {
            caller->r[3] = static_cast<uint64_t>(-1);
        }
        if (from_user && g_current_task) *frame = *g_current_task;
        return;
    }

    if (!from_user) halt();

    const bool step = frame->vector == 0xD00, brk = frame->vector == 0x700 && (frame->srr1 & 0x20000u) != 0; // trap instruction
    if ((step || brk) && caller && g_callbacks &&
        g_callbacks->on_debug_trap(step ? hal::DebugTrap::kStep : hal::DebugTrap::kBreakpoint)) {
        *frame = *g_current_task;
        return;
    }

    uint64_t dar = 0, status = 0;
    asm volatile("mfdar %0; mfdsisr %1" : "=r"(dar), "=r"(status));
    if (frame->vector == 0x400) dar = frame->srr0, status = frame->srr1;
    if ((frame->vector == 0x300 || frame->vector == 0x400) && htab_refill(dar, status)) return;
    if (g_callbacks && g_callbacks->on_user_fault) {
        g_callbacks->on_user_fault(frame->vector, frame->srr0, dar);
        if (g_current_task) {
            *frame = *g_current_task;
            return;
        }
    }
    halt();
}

extern "C" char hal_bootargs[]; // filled by start.S

extern "C" [[noreturn]] void hal_main(uint64_t of_entry) {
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

    // Nap, not doze, when MSR.POW is set: the 970 keeps the decrementer running.
    uint64_t hid0;
    asm volatile("mfspr %0, 1008" : "=r"(hid0));
    hid0 = (hid0 & ~(5ULL << 54)) | (1ULL << 54);
    asm volatile("sync; mtspr 1008, %0; mfspr %0, 1008; mfspr %0, 1008; mfspr %0, 1008; isync" : "+r"(hid0) : : "memory");

    init_ppc64_mmu();

    // 128 MiB RAM: reserve [0x00000000, 0x02000000) (32 MiB for vectors + kernel), usable = 96 MiB.
    g_mem_regions[0] = hal::MemRegion{
        .base = 0x02000000ULL,
        .size = 96ULL * 1024 * 1024,
        .kind = hal::kMemUsable,
        .reserved = 0,
    };

    g_has_altivec = detect_altivec();
    const uint32_t mod_count = hal::fill_boot_modules(g_boot_modules);

    const hal::HalOps ops{
        .console_putc = console_putc,
        .console_write = console_write,
        .console_write_screen = nullptr,
        .timer_now = timer_now,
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
        .copy_from_user = copy_from_user,
        .copy_to_user = copy_to_user,
        .task_init_context = task_init_context,
        .ctx_get_retval = ctx_get_retval,
        .ctx_set_retval = ctx_set_retval,
        .ctx_set_tls = ctx_set_tls,
        .ctx_get_tls = ctx_get_tls,
        .ctx_store = ctx_store,
        .ctx_load = ctx_load,
        .ctx_reg = ctx_reg,
        .ctx_set_reg = ctx_set_reg,
        .ctx_set_step = ctx_set_step,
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

    hal::PhysAddr blk_mmio_phys = 0, net_mmio_phys = 0;
    hal::ieee1275::probe_uninorth_virtio(&blk_mmio_phys, &net_mmio_phys);

    const hal::BootInfo boot{
        .abi_version = hal::kAbiVersion,
        .word_bits = 64,
        .boot_cpu_id = 0,
        .page_size = 4096,
        .platform_blob = static_cast<hal::PhysAddr>(of_entry),
        .timer_freq_hz = kPpc64TimebaseHz,
        .user_vbase = kUserVirtBase,
        .user_vsize = kUserVirtSize,
        .mem_regions = g_mem_regions,
        .mem_region_count = 1,
        .modules = g_boot_modules,
        .module_count = mod_count,
        .cpu_count = 1,
        .idle_ticks = true,
        .console_kind = 4, // kConsoleEsccMmio
        .console_io_port = 0,
        .console_irq = kConsoleIrq,
        .reserved_pad = 0,
        .console_phys = kEsccPage,
        .blk_mmio_phys = blk_mmio_phys,
        .net_mmio_phys = net_mmio_phys,
        .blk_io_port = 0,
        .net_io_port = 0,
        .blk_irq = 0,
        .net_irq = 0,
        .arch_name = "ppc64",
        .platform_name = "mac99",
        .pci_io_phys = hal::ieee1275::kUniNorthPciIo,
        .call_frame = 32, // back chain, CR, link register and TOC
        .cmdline = hal_bootargs,
    };

    kern_main(ops, boot);
}
