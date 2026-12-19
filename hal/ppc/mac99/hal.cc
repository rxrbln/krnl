// PowerPC 32-bit Mac99 HAL (OpenPIC, Zilog SCC, BAT/hash MMU, UniNorth PCI)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "hal/hal.h"
#include "abi/endian.h"
#include "abi/syscall.h"
#include "../../common/aspace_registry.h"
#include "../../common/boot_mods.h"
#include "../../common/ieee1275.h"
#include "../../common/rtc.h"

extern "C" {
extern uint8_t _kernel_end[];
extern char _trap_stack_top[];

void hal_vec_dsi();
void hal_vec_isi();
void hal_vec_prog();
void hal_vec_dec();
void hal_vec_sc();
void hal_vec_trace();
[[noreturn]] void hal_enter_user_mode_asm(uint32_t entry, uint32_t user_sp, uint32_t arg0, uint32_t srr1);
}

namespace {

using hal::ieee1275::kEsccPage;
constexpr hal::IrqId kConsoleIrq = 1;
constexpr uintptr_t kEsccCtrl = kEsccPage + 0x20;
inline uint8_t mmio_r8(uintptr_t addr) { return *reinterpret_cast<const volatile uint8_t*>(addr); }
using hal::ieee1275::console_putc;
using hal::ieee1275::console_write;
using hal::ieee1275::pci_read32;
using hal::ieee1275::pci_write32;
using hal::ieee1275::shutdown;
using hal::ieee1275::reboot;

// QEMU mac99 PowerPC timebase/decrementer frequency (~25 MHz on G4/7400).
constexpr uint64_t kPpcTimebaseHz = 25'000'000ULL;

constexpr uintptr_t kPhysMapBase  = 0xC0000000u; // Higher-half direct map via IBAT0/DBAT0
constexpr uintptr_t kUserVirtBase = 0x10000000;  // Segment 1 (SR1)
constexpr size_t    kFbApertureSize = 32 * 1024 * 1024; // 32 MiB for SunGEM (2 MiB BAR0) + GPU/USB MMIO
constexpr size_t    kUserVirtSize = 256 * 1024 * 1024 - kFbApertureSize; // together the whole segment
constexpr uintptr_t kApertureEnd = kUserVirtBase + kUserVirtSize + kFbApertureSize;

// User VSID = aspace * 31 within the 24-bit VSID; kernel segments use 0x1000 + sr.
constexpr uint32_t kVsidMul = 31u, kKernVsidBase = 0x1000u, kVsidMask = 0xFFFFFFu;
constexpr uint32_t kMaxAspaces = kVsidMask / kVsidMul;
static_assert((kKernVsidBase + kVsidMul - 1u) / kVsidMul * kVsidMul > kKernVsidBase + 15u,
              "user VSIDs must not alias kernel segment VSIDs");

constexpr uint32_t kRamSize = 128u * 1024 * 1024;

// Hashed page table at the top of RAM: groups of 8 PTEs of two words. It holds the mappings of all address spaces.
uint32_t* g_htab = nullptr;
uint32_t g_pteg_mask = 0;

constexpr uint32_t kPteValid = 1u << 31, kPteSecond = 1u << 6;
constexpr uint32_t kPtegWords = 16;

// The VSID is derived from the ID.
struct AspaceRec {
    uint64_t blocks = 0; // of 4 MiB in the segment that have had pages
    uint32_t ptes = 0;
};
hal::AspaceRegistry<AspaceRec> g_aspaces;

hal::MemRegion g_mem_regions[1];
hal::BootModule g_boot_modules[hal::kMaxBootModules];

uint64_t timer_now() {
    uint32_t hi1, lo, hi2;
    do {
        asm volatile("mftbu %0" : "=r"(hi1));
        asm volatile("mftb  %0" : "=r"(lo));
        asm volatile("mftbu %0" : "=r"(hi2));
    } while (hi1 != hi2);
    return (static_cast<uint64_t>(hi1) << 32) | lo;
}

void timer_set_next(uint64_t deadline_ticks) {
    const uint64_t now = timer_now();
    uint64_t delta = (deadline_ticks > now) ? (deadline_ticks - now) : 1;
    if (delta > 0x7FFFFFFFULL) delta = 0x7FFFFFFFULL;
    const uint32_t dec = static_cast<uint32_t>(delta);
    asm volatile("mtdec %0" : : "r"(dec));
}

void install_vector(uintptr_t vec_addr, void (*handler)()) {
    const uint32_t addr = reinterpret_cast<uint32_t>(handler) - kPhysMapBase; // real-mode physical target
    const uintptr_t va = kPhysMapBase + vec_addr;
    auto* dst = reinterpret_cast<volatile uint32_t*>(va);
    dst[0] = 0x7C1043A6u;                         // mtsprg 0, r0
    dst[1] = 0x7C0902A6u;                         // mfctr  r0
    dst[2] = 0x7C1143A6u;                         // mtsprg 1, r0
    dst[3] = 0x3C000000u | ((addr >> 16) & 0xFFFFu); // lis r0, addr@h
    dst[4] = 0x60000000u | (addr & 0xFFFFu);      // ori r0, r0, addr@l
    dst[5] = 0x7C0903A6u;                         // mtctr  r0
    dst[6] = 0x4E800420u;                         // bctr

    for (size_t i = 0; i < 32; i += 4) {
        asm volatile("dcbf 0, %0; sync; icbi 0, %0" : : "r"(va + i) : "memory");
    }
    asm volatile("isync" ::: "memory");
}

void init_ppc_mmu() {
    // Keep IBAT0/DBAT0 (set by start.S for 0xC0000000..0xC8000000) active; configure DBAT1/DBAT2.
    const uint32_t zero = 0;
    asm volatile(
        "mtibatu 1, %0; mtibatl 1, %0\n"
        "mtibatu 2, %0; mtibatl 2, %0\n"
        "mtibatu 3, %0; mtibatl 3, %0\n"
        "mtdbatu 1, %0; mtdbatl 1, %0\n"
        "mtdbatu 2, %0; mtdbatl 2, %0\n"
        "mtdbatu 3, %0; mtdbatl 3, %0\n"
        "isync\n"
        : : "r"(zero));

    // IBAT0/DBAT0: [0xC0000000, 0xC8000000) -> [0, 128 MiB) RAM, Supervisor-only (Vs=1, Vp=0), RW.
    const uint32_t bat0u = 0xC0000FFEu; // BEPI=0xC0000000, BL=128M (0x3FF << 2), Vs=1, Vp=0
    const uint32_t bat0l = 0x00000002u; // BRPN=0, WIMG=0000, PP=2 (RW)
    // DBAT1: [0x80000000, 0x90000000) 256 MiB KeyLargo MMIO, Supervisor-only, CI+G, RW.
    const uint32_t bat1u = 0x80001FFEu;
    const uint32_t bat1l = 0x8000002Au; // WIMG=0101 (I|G), PP=2
    // DBAT2: [0xF0000000, 0x100000000) 256 MiB UniNorth PCI config space, Supervisor-only, CI+G, RW.
    const uint32_t bat2u = 0xF0001FFEu, bat2l = 0xF000002Au;

    asm volatile(
        "mtibatl 0, %0; mtibatu 0, %1\n"
        "mtdbatl 0, %0; mtdbatu 0, %1\n"
        "mtdbatl 1, %2; mtdbatu 1, %3\n"
        "mtdbatl 2, %4; mtdbatu 2, %5\n"
        "isync\n"
        : : "r"(bat0l), "r"(bat0u), "r"(bat1l), "r"(bat1u), "r"(bat2l), "r"(bat2u));

    // One group for two pages of RAM, as the architecture recommends: a power of two of at least 64 KiB.
    uint32_t size = 64u * 1024;
    while (size < kRamSize / 128u) size *= 2u;
    const uint32_t htab_pa = kRamSize - size;
    g_htab = reinterpret_cast<uint32_t*>(kPhysMapBase + htab_pa);
    g_pteg_mask = size / (kPtegWords * 4u) - 1u;
    __builtin_memset(g_htab, 0, size);
    const uint32_t sdr1 = htab_pa | ((size >> 16) - 1u);
    asm volatile("sync; mtsdr1 %0; isync" : : "r"(sdr1) : "memory");

    // Initialize Segment Registers SR0..SR15 (Ks=0, Kp=1, N=0, VSID = 0x1000 + sr).
    for (uint32_t sr = 0; sr < 16; ++sr) {
        const uint32_t val = (1u << 29) | (0x1000u + sr);
        asm volatile("mtsrin %0, %1" : : "r"(val), "r"(sr << 28));
    }
    asm volatile("isync; tlbia; sync; isync" ::: "memory");

    // Enable IR | DR (MMU on in supervisor mode).
    uint32_t msr;
    asm volatile("mfmsr %0" : "=r"(msr));
    msr |= 0x0030u; // IR | DR
    asm volatile("mtmsr %0; isync" : : "r"(msr) : "memory");
}

// IBAT0/DBAT0 map the first 128 MiB of RAM 1:1 for the kernel.
constexpr hal::PhysAddr kBat0Size = 128u * 1024 * 1024;
static_assert(kRamSize <= kBat0Size);

uintptr_t phys_ptr(hal::PhysAddr pa) { return pa < kBat0Size ? (kPhysMapBase + static_cast<uintptr_t>(pa)) : 0u; }

uint32_t vsid_of(hal::AspaceId aspace) { return aspace * kVsidMul; }

hal::AspaceId aspace_create() { return g_aspaces.alloc(); }

// First word of a page's entry, valid and in the first or second group.
uint32_t pte_tag(uint32_t vsid, hal::VirtAddr va, bool second) {
    return kPteValid | (vsid << 7) | (second ? kPteSecond : 0u) | ((static_cast<uint32_t>(va) >> 22) & 0x3Fu);
}

uint32_t* pte_group(uint32_t vsid, hal::VirtAddr va, bool second) {
    const uint32_t hash = vsid ^ ((static_cast<uint32_t>(va) >> 12) & 0xFFFFu);
    return g_htab + ((second ? ~hash : hash) & g_pteg_mask) * kPtegWords;
}

uint32_t* find_pte(uint32_t vsid, hal::VirtAddr va) {
    for (bool second = false;; second = true) {
        uint32_t* g = pte_group(vsid, va, second);
        const uint32_t tag = pte_tag(vsid, va, second);
        for (uint32_t i = 0; i < kPtegWords; i += 2) if (g[i] == tag) return &g[i];
        if (second) return nullptr;
    }
}

void aspace_destroy(hal::AspaceId aspace) {
    AspaceRec* rec = g_aspaces.get(aspace);
    if (!rec) return;
    // Only word 0 is cleared: once V drops, a concurrent insert may take the slot.
    for (uint64_t b = rec->blocks; b && rec->ptes; b &= b - 1u) {
        const uint32_t base = kUserVirtBase + (static_cast<uint32_t>(__builtin_ctzll(b)) << 22);
        for (uint32_t i = 0; i < 1024u && rec->ptes; ++i) {
            uint32_t* pte = find_pte(vsid_of(aspace), base + i * 4096u);
            if (!pte) continue;
            *pte = 0;
            --rec->ptes;
        }
    }
    // The ID, and with it the VSID, becomes reusable only after the TLB is clean.
    asm volatile("sync" ::: "memory");
    // tlbie clears the whole set an address selects: 128 of them on the 601, 64 on later CPUs.
    for (uint32_t set = 0; set < 128u; ++set) {
        asm volatile("tlbie %0" : : "r"(kUserVirtBase + set * 4096u) : "memory");
    }
    asm volatile("eieio; tlbsync; sync" ::: "memory");
    g_aspaces.release(aspace);
}

// Reports a resident user page from its primary or secondary PTEG.
bool aspace_query_page(hal::AspaceId aspace, hal::VirtAddr va, hal::PhysAddr* out_pa, uint32_t* out_flags) {
    if (!g_aspaces.get(aspace)) return false;
    if ((va & 0xFFF) != 0 || va < kUserVirtBase || va >= kApertureEnd) return false;
    const uint32_t* pte = find_pte(vsid_of(aspace), va);
    if (!pte) return false;
    if (out_pa) *out_pa = static_cast<hal::PhysAddr>(pte[1] & ~0xFFFu);
    if (out_flags) *out_flags = hal::kMapRead | hal::kMapExec | ((pte[1] & 3u) == 2u ? hal::kMapWrite : 0u);
    return true;
}

bool aspace_map_page(hal::AspaceId aspace, hal::VirtAddr va, hal::PhysAddr pa, uint32_t flags) {
    AspaceRec* rec = g_aspaces.get(aspace);
    if (!rec) return false;
    if ((va & 0xFFF) != 0 || (pa & 0xFFF) != 0) return false;
    if (va < kUserVirtBase || va >= kApertureEnd) return false;
    if (va >= kUserVirtBase + kUserVirtSize && flags != 0 && !(flags & hal::kMapDevice)) return false;

    const uint32_t vsid = vsid_of(aspace);
    uint32_t* pte = find_pte(vsid, va);
    if (flags == 0) {
        if (!pte) return true;
        *pte = 0;
        --rec->ptes;
        asm volatile("sync; tlbie %0; sync; isync" : : "r"(va) : "memory");
        return true;
    }

    // MMIO: I|G; write-combining: I only (unguarded, stores may be gathered).
    const uint32_t wimg = (flags & hal::kMapDevice) ? ((flags & hal::kMapWriteCombine) ? 0x20u : 0x28u) : 0x00u;
    const uint32_t pp = (flags & hal::kMapWrite) ? 2u : 3u; // With Kp=1: PP=2 is RW, PP=3 is RO
    const uint32_t pte1 = (static_cast<uint32_t>(pa) & ~0xFFFu) | (1u << 8) | (1u << 7) | wimg | pp;

    if (pte) {
        pte[1] = pte1;
        asm volatile("sync; tlbie %0; sync; isync" : : "r"(va) : "memory");
        return true;
    }
    // Fresh PTE inserts never had a cached valid TLB entry, so eieio+sync suffices (no tlbie).
    for (bool second = false;; second = true) {
        uint32_t* g = pte_group(vsid, va, second);
        for (uint32_t i = 0; i < kPtegWords; i += 2) {
            if (g[i] & kPteValid) continue;
            g[i + 1] = pte1;
            asm volatile("eieio" ::: "memory");
            g[i] = pte_tag(vsid, va, second);
            asm volatile("sync" ::: "memory");
            rec->blocks |= 1ull << ((static_cast<uint32_t>(va) - kUserVirtBase) >> 22);
            ++rec->ptes;
            return true;
        }
        if (second) return false;
    }
}

hal::AspaceId g_loaded_aspace = 0xFFFFFFFFu;

void aspace_switch(hal::AspaceId aspace) {
    if (g_loaded_aspace == aspace) return;
    g_loaded_aspace = aspace;
    // Switch Segment Register 1 (0x10000000..0x1FFFFFFF) to the address space's VSID.
    const uint32_t sr1 = (1u << 29) | (g_aspaces.get(aspace) ? vsid_of(aspace) : 0u); // Kp=1 (user via PP=2)
    asm volatile("mtsr 1, %0; isync" : : "r"(sr1) : "memory");
}

void phys_write(hal::PhysAddr pa, const void* src, size_t len) {
    auto* d = reinterpret_cast<uint8_t*>(kPhysMapBase + static_cast<uintptr_t>(pa));
    const auto* s = static_cast<const uint8_t*>(src);
    for (size_t i = 0; i < len; ++i) d[i] = s[i];
}

void icache_sync(hal::PhysAddr pa, size_t len) {
    const uintptr_t base = kPhysMapBase + static_cast<uintptr_t>(pa);
    const uintptr_t start = base & ~31u, end = base + len;
    for (uintptr_t a = start; a < end; a += 32) asm volatile("dcbst 0, %0" : : "r"(a) : "memory");
    asm volatile("sync" ::: "memory");
    for (uintptr_t a = start; a < end; a += 32) asm volatile("icbi 0, %0" : : "r"(a) : "memory");
    asm volatile("sync; isync" ::: "memory");
}

void phys_zero(hal::PhysAddr pa, size_t len) {
    auto* d = reinterpret_cast<uint8_t*>(kPhysMapBase + static_cast<uintptr_t>(pa));
    for (size_t i = 0; i < len; ++i) d[i] = 0;
}

bool user_range_valid(hal::VirtAddr addr, size_t len) {
    const uintptr_t end = kUserVirtBase + kUserVirtSize;
    return addr >= kUserVirtBase && addr <= end && len <= end - addr;
}

bool translate_user_page(hal::VirtAddr va, bool write, hal::PhysAddr* out_pa) {
    if (!g_aspaces.get(g_loaded_aspace)) return false;
    if (va < kUserVirtBase || va >= kUserVirtBase + kUserVirtSize) return false;
    const uint32_t* pte = find_pte(vsid_of(g_loaded_aspace), va);
    if (!pte) return false;
    const uint32_t pte1 = pte[1];
    const uint32_t pp = pte1 & 3u;
    if (write && pp != 2u) return false;
    *out_pa = (pte1 & ~0xFFFu) | (static_cast<uint32_t>(va) & 0xFFFu);
    return true;
}

bool copy_from_user(void* dst, hal::VirtAddr src_user, size_t len) {
    if (!user_range_valid(src_user, len)) return false;
    auto* d = static_cast<uint8_t*>(dst);
    size_t done = 0;
    while (done < len) {
        const hal::VirtAddr va = src_user + done;
        hal::PhysAddr pa = 0;
        if (!translate_user_page(va, false, &pa)) return false;
        size_t chunk = 4096u - static_cast<size_t>(va & 0xFFFu);
        if (chunk > len - done) chunk = len - done;
        const auto* s = reinterpret_cast<const uint8_t*>(kPhysMapBase + static_cast<uintptr_t>(pa));
        for (size_t i = 0; i < chunk; ++i) d[done + i] = s[i];
        done += chunk;
    }
    return true;
}

bool copy_to_user(hal::VirtAddr dst_user, const void* src, size_t len) {
    if (!user_range_valid(dst_user, len)) return false;
    const auto* s = static_cast<const uint8_t*>(src);
    size_t done = 0;
    while (done < len) {
        const hal::VirtAddr va = dst_user + done;
        hal::PhysAddr pa = 0;
        if (!translate_user_page(va, true, &pa)) return false;
        size_t chunk = 4096u - static_cast<size_t>(va & 0xFFFu);
        if (chunk > len - done) chunk = len - done;
        auto* d = reinterpret_cast<uint8_t*>(kPhysMapBase + static_cast<uintptr_t>(pa));
        for (size_t i = 0; i < chunk; ++i) d[i] = s[done + i];
        done += chunk;
    }
    return true;
}

struct TrapFrame {
    uint32_t r[32];
    uint32_t lr, ctr, cr, xer, srr0, srr1, vector, pad;
};

static_assert(sizeof(TrapFrame) <= sizeof(hal::TaskContext), "TaskContext too small");
const hal::KernelCallbacks* g_callbacks = nullptr;
TrapFrame* g_current_task = nullptr;
hal::AspaceId g_current_aspace = hal::kInvalidAspace;

hal::BootClock g_clock;
uint64_t rtc_read_epoch() {
    return g_clock.now(hal::ieee1275::cuda_get_time, timer_now(), static_cast<uint32_t>(kPpcTimebaseHz));
}

void register_callbacks(const hal::KernelCallbacks* callbacks) {
    g_callbacks = callbacks;
    g_aspaces.init(callbacks, phys_ptr, kMaxAspaces);
}
// No driver for the interrupt controller yet: drivers of PCI devices poll.
bool irq_enable(hal::IrqId irq) { return irq == kConsoleIrq; }

constexpr uint32_t kMsrVec = 1u << 25;
bool g_has_altivec = false;

bool detect_altivec() {
    uint32_t pvr = 0;
    asm volatile("mfspr %0, 287" : "=r"(pvr));
    const uint16_t ver = static_cast<uint16_t>(pvr >> 16);
    return ver == 0x000Cu || ver == 0x800Cu || (ver >= 0x8000u && ver <= 0x8004u) ||
           ver == 0x0039u || ver == 0x003Cu || ver == 0x0044u || ver == 0x0045u;
}

void task_init_context(hal::TaskContext* ctx, hal::VirtAddr entry, hal::VirtAddr user_sp, hal::Word arg0) {
    auto* f = reinterpret_cast<TrapFrame*>(ctx->storage);
    auto* bytes = reinterpret_cast<uint8_t*>(f);
    for (size_t i = 0; i < sizeof(TrapFrame); ++i) bytes[i] = 0;
    ctx->fpu_valid = 0;
    ctx->altivec.valid = 0;
    ctx->step = false;
    f->r[1] = static_cast<uint32_t>(user_sp);
    f->r[3] = static_cast<uint32_t>(arg0);
    f->srr0 = static_cast<uint32_t>(entry);
    f->srr1 = 0x0000F030u | (g_has_altivec ? kMsrVec : 0u); // EE | PR | FP | ME | IR | DR | (VEC)
}

// Saved user registers in report order for kernel fault logs.
constexpr uint32_t kMsrSe = 0x400; // trap after the next instruction

constexpr hal::RegDesc kCtxRegs[] = {
    {"pc", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, srr0)), 4, hal::RegRole::kPc},
    {"sp", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, r[1])), 4, hal::RegRole::kSp},
    {"lr", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, lr)), 4, hal::RegRole::kRa},
    {"r0", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, r[0])), 4, hal::RegRole::kGp},
    {"r2", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, r[2])), 4, hal::RegRole::kGp},
    {"r3", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, r[3])), 4, hal::RegRole::kGp},
    {"r4", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, r[4])), 4, hal::RegRole::kGp},
    {"r5", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, r[5])), 4, hal::RegRole::kGp},
    {"r6", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, r[6])), 4, hal::RegRole::kGp},
    {"r7", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, r[7])), 4, hal::RegRole::kGp},
    {"r8", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, r[8])), 4, hal::RegRole::kGp},
    {"r9", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, r[9])), 4, hal::RegRole::kGp},
    {"r10", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, r[10])), 4, hal::RegRole::kGp},
    {"r11", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, r[11])), 4, hal::RegRole::kGp},
    {"r12", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, r[12])), 4, hal::RegRole::kGp},
    {"r13", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, r[13])), 4, hal::RegRole::kGp},
    {"r14", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, r[14])), 4, hal::RegRole::kGp},
    {"r15", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, r[15])), 4, hal::RegRole::kGp},
    {"r16", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, r[16])), 4, hal::RegRole::kGp},
    {"r17", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, r[17])), 4, hal::RegRole::kGp},
    {"r18", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, r[18])), 4, hal::RegRole::kGp},
    {"r19", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, r[19])), 4, hal::RegRole::kGp},
    {"r20", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, r[20])), 4, hal::RegRole::kGp},
    {"r21", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, r[21])), 4, hal::RegRole::kGp},
    {"r22", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, r[22])), 4, hal::RegRole::kGp},
    {"r23", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, r[23])), 4, hal::RegRole::kGp},
    {"r24", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, r[24])), 4, hal::RegRole::kGp},
    {"r25", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, r[25])), 4, hal::RegRole::kGp},
    {"r26", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, r[26])), 4, hal::RegRole::kGp},
    {"r27", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, r[27])), 4, hal::RegRole::kGp},
    {"r28", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, r[28])), 4, hal::RegRole::kGp},
    {"r29", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, r[29])), 4, hal::RegRole::kGp},
    {"r30", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, r[30])), 4, hal::RegRole::kGp},
    {"r31", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, r[31])), 4, hal::RegRole::kGp},
    {"ctr", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, ctr)), 4, hal::RegRole::kGp},
    {"cr", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, cr)), 4, hal::RegRole::kStatus},
    {"xer", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, xer)), 4, hal::RegRole::kStatus},
    {"msr", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, srr1)), 4, hal::RegRole::kStatus, 0},
};
bool ctx_reg(const hal::TaskContext* ctx, uint32_t idx, hal::CtxReg& out) {
    return hal::ctx_reg_from_table(kCtxRegs, sizeof(kCtxRegs) / sizeof(kCtxRegs[0]), ctx, idx, out);
}
bool ctx_set_reg(hal::TaskContext* ctx, uint32_t idx, hal::Word value) {
    return hal::ctx_set_reg_from_table(kCtxRegs, sizeof(kCtxRegs) / sizeof(kCtxRegs[0]), ctx, idx, value);
}

void ctx_set_step(hal::TaskContext* ctx, bool on) {
    auto* f = reinterpret_cast<TrapFrame*>(ctx);
    f->srr1 = on ? f->srr1 | kMsrSe : f->srr1 & ~static_cast<uint32_t>(kMsrSe);
    ctx->step = on;
}

hal::Word ctx_get_retval(const hal::TaskContext* ctx) {
    return reinterpret_cast<const TrapFrame*>(ctx)->r[3];
}

void ctx_set_retval(hal::TaskContext* ctx, hal::Word value) {
    reinterpret_cast<TrapFrame*>(ctx)->r[3] = value;
}

void task_grant_io(hal::TaskContext*) {}

hal::TaskContext* g_current_ctx = nullptr;
alignas(16) const uint8_t g_zero_fpu[544]{};

void fpu_save(uint8_t* p) {
    uint32_t msr = 0, msr_fp = 0;
    asm volatile(
        "mfmsr %[msr]\n"
        "ori %[msr_fp], %[msr], 0x2000\n"
        "mtmsr %[msr_fp]\n"
        "isync\n"
        "stfd 0,   0(%[p])\n"  "stfd 1,   8(%[p])\n"  "stfd 2,  16(%[p])\n"  "stfd 3,  24(%[p])\n"
        "stfd 4,  32(%[p])\n"  "stfd 5,  40(%[p])\n"  "stfd 6,  48(%[p])\n"  "stfd 7,  56(%[p])\n"
        "stfd 8,  64(%[p])\n"  "stfd 9,  72(%[p])\n"  "stfd 10, 80(%[p])\n"  "stfd 11, 88(%[p])\n"
        "stfd 12, 96(%[p])\n"  "stfd 13,104(%[p])\n"  "stfd 14,112(%[p])\n"  "stfd 15,120(%[p])\n"
        "stfd 16,128(%[p])\n"  "stfd 17,136(%[p])\n"  "stfd 18,144(%[p])\n"  "stfd 19,152(%[p])\n"
        "stfd 20,160(%[p])\n"  "stfd 21,168(%[p])\n"  "stfd 22,176(%[p])\n"  "stfd 23,184(%[p])\n"
        "stfd 24,192(%[p])\n"  "stfd 25,200(%[p])\n"  "stfd 26,208(%[p])\n"  "stfd 27,216(%[p])\n"
        "stfd 28,224(%[p])\n"  "stfd 29,232(%[p])\n"  "stfd 30,240(%[p])\n"  "stfd 31,248(%[p])\n"
        "mffs 0\n"
        "stfd 0, 256(%[p])\n"
        "lfd 0, 0(%[p])\n"
        "mtmsr %[msr]\n"
        "isync\n"
        : [msr] "=&r"(msr), [msr_fp] "=&r"(msr_fp)
        : [p] "b"(p)
        : "memory");
}

void fpu_restore(const uint8_t* p) {
    uint32_t msr = 0, msr_fp = 0;
    asm volatile(
        "mfmsr %[msr]\n"
        "ori %[msr_fp], %[msr], 0x2000\n"
        "mtmsr %[msr_fp]\n"
        "isync\n"
        "lfd 0, 256(%[p])\n"
        "mtfsf 0xFF, 0\n"
        "lfd 0,   0(%[p])\n"  "lfd 1,   8(%[p])\n"  "lfd 2,  16(%[p])\n"  "lfd 3,  24(%[p])\n"
        "lfd 4,  32(%[p])\n"  "lfd 5,  40(%[p])\n"  "lfd 6,  48(%[p])\n"  "lfd 7,  56(%[p])\n"
        "lfd 8,  64(%[p])\n"  "lfd 9,  72(%[p])\n"  "lfd 10, 80(%[p])\n"  "lfd 11, 88(%[p])\n"
        "lfd 12, 96(%[p])\n"  "lfd 13,104(%[p])\n"  "lfd 14,112(%[p])\n"  "lfd 15,120(%[p])\n"
        "lfd 16,128(%[p])\n"  "lfd 17,136(%[p])\n"  "lfd 18,144(%[p])\n"  "lfd 19,152(%[p])\n"
        "lfd 20,160(%[p])\n"  "lfd 21,168(%[p])\n"  "lfd 22,176(%[p])\n"  "lfd 23,184(%[p])\n"
        "lfd 24,192(%[p])\n"  "lfd 25,200(%[p])\n"  "lfd 26,208(%[p])\n"  "lfd 27,216(%[p])\n"
        "lfd 28,224(%[p])\n"  "lfd 29,232(%[p])\n"  "lfd 30,240(%[p])\n"  "lfd 31,248(%[p])\n"
        "mtmsr %[msr]\n"
        "isync\n"
        : [msr] "=&r"(msr), [msr_fp] "=&r"(msr_fp)
        : [p] "b"(p)
        : "memory");
}

alignas(16) const hal::TaskContext::AltiVecState g_zero_altivec{};

void altivec_save(hal::TaskContext::AltiVecState& v) {
    uint32_t msr = 0, msr_v = 0, vrsave = 0;
    uint8_t* p = v.regs;
    asm volatile(
        ".machine push\n.machine altivec\n"
        "mfmsr %[msr]\n"
        "oris %[msr_v], %[msr], 0x0200\n"
        "mtmsr %[msr_v]\nisync\n"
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
        "mtmsr %[msr]\nisync\n.machine pop\n"
        : [p] "+&b"(p), [msr] "=&r"(msr), [msr_v] "=&r"(msr_v), [vrsave] "=&r"(vrsave)
        : [vscr] "b"(v.vscr), [v0] "b"(v.regs)
        : "memory");
    v.vrsave = vrsave;
    v.valid = 1;
}

void altivec_restore(const hal::TaskContext::AltiVecState& v) {
    uint32_t msr = 0, msr_v = 0;
    const uint8_t* p = v.regs;
    asm volatile(
        ".machine push\n.machine altivec\n"
        "mfmsr %[msr]\n"
        "oris %[msr_v], %[msr], 0x0200\n"
        "mtmsr %[msr_v]\nisync\n"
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
        "mtmsr %[msr]\nisync\n.machine pop\n"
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

void ctx_set_tls(hal::TaskContext* ctx, hal::Word tls) { reinterpret_cast<TrapFrame*>(ctx->storage)->r[2] = tls; }
hal::Word ctx_get_tls(const hal::TaskContext* ctx) {
    return static_cast<hal::Word>(reinterpret_cast<const TrapFrame*>(ctx->storage)->r[2]);
}

void task_set_current(hal::TaskContext* ctx, hal::AspaceId aspace) {
    const bool changed = g_current_ctx != ctx;
    if (changed) ctx_store(g_current_ctx);
    g_current_ctx = ctx; // none while the scheduler waits for an interrupt
    if (changed) ctx_load(ctx);
    g_current_task = ctx ? reinterpret_cast<TrapFrame*>(ctx->storage) : nullptr;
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

constexpr uint32_t kMsrPow = 1u << 18;
constexpr uint32_t kMsrEe = 1u << 15;

void wait_for_interrupt() {
    // A decrementer interrupt here nests inside a user trap. Put its
    // frame below the live kernel stack, then restore the user trap top.
    uint32_t msr, trap_top;
    asm volatile("mfmsr %0" : "=r"(msr));
    // It may also wake up without one, so interrupts are masked again here.
    asm volatile("mfsprg %0, 2; mtsprg 2, 1; sync; mtmsr %1; isync; mtmsr %2; isync; mtsprg 2, %0"
                 : "=&r"(trap_top) : "r"(msr | kMsrPow | kMsrEe), "r"(msr & ~(kMsrPow | kMsrEe)) : "memory");
}

} // namespace

extern "C" void hal_trap_handler(TrapFrame* frame) {
    const bool from_user = (frame->srr1 & (1u << 14)) != 0; // MSR.PR
    if (from_user && g_current_task) *g_current_task = *frame;
    TrapFrame* caller = from_user ? g_current_task : nullptr;

    if (frame->vector == 0x900) { // Decrementer timer interrupt
        if (!from_user) frame->srr1 &= ~(kMsrPow | kMsrEe);
        // The ESCC has no routed interrupt here. Sample RR0 without consuming data.
        if (g_callbacks && g_callbacks->on_irq && (mmio_r8(kEsccCtrl) & 1u)) {
            g_callbacks->on_irq(kConsoleIrq);
        }
        if (g_callbacks && g_callbacks->on_timer_tick) g_callbacks->on_timer_tick();
        if (from_user && g_current_task) *frame = *g_current_task;
        return;
    }

    if (frame->vector == 0xC00) { // System Call (sc)
        if (g_callbacks && g_callbacks->on_syscall) {
            intptr_t res = g_callbacks->on_syscall(frame->r[0], frame->r[3], frame->r[4], frame->r[5]);
            if (caller && g_current_task == caller) caller->r[3] = static_cast<uint32_t>(res);
            else if (!caller) frame->r[3] = static_cast<uint32_t>(res);
        } else if (caller && g_current_task == caller) {
            caller->r[3] = static_cast<uint32_t>(-1);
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

    uint32_t dar = 0;
    asm volatile("mfdar %0" : "=r"(dar));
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

extern "C" [[noreturn]] void hal_main(uint32_t /*of_entry*/) {
    // Store physical kernel trap stack in SPRG2 (used in real mode by hal_trap_common).
    const uint32_t trap_sp = reinterpret_cast<uint32_t>(_trap_stack_top) - kPhysMapBase;
    asm volatile("mtsprg 2, %0" : : "r"(trap_sp));

    install_vector(0x300, hal_vec_dsi);
    install_vector(0x400, hal_vec_isi);
    install_vector(0x500, hal_vec_prog);
    install_vector(0x600, hal_vec_prog);
    install_vector(0x700, hal_vec_prog);
    install_vector(0x800, hal_vec_prog);
    install_vector(0x900, hal_vec_dec);
    install_vector(0xC00, hal_vec_sc);
    install_vector(0xD00, hal_vec_trace);

    // Select 7400 doze mode (HID0.DOZE), keeping the decrementer running.
    uint32_t hid0;
    asm volatile("mfspr %0, 1008" : "=r"(hid0));
    hid0 = (hid0 & ~(3u << 21)) | (1u << 23);
    asm volatile("sync; mtspr 1008, %0; isync" : : "r"(hid0) : "memory");

    init_ppc_mmu();

    // Below are the vectors and the kernel, above is the page table.
    const uintptr_t kern_end_pa = reinterpret_cast<uintptr_t>(_kernel_end) - kPhysMapBase;
    const uintptr_t htab_pa = reinterpret_cast<uintptr_t>(g_htab) - kPhysMapBase;
    g_mem_regions[0] = hal::MemRegion{
        .base = kern_end_pa,
        .size = htab_pa - kern_end_pa,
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
        .word_bits = 32,
        .boot_cpu_id = 0,
        .page_size = 4096,
        .platform_blob = 0, // of_entry is Open Firmware ROM, not an FDT
        .timer_freq_hz = kPpcTimebaseHz,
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
        .arch_name = "ppc",
        .platform_name = "mac99",
        .dev_vbase = kUserVirtBase + kUserVirtSize,
        .dev_vsize = kFbApertureSize,
        .pci_io_phys = hal::ieee1275::kUniNorthPciIo,
        .call_frame = 8, // back chain and link register
        .phys_map_base = kPhysMapBase,
        .cmdline = hal_bootargs,
    };

    kern_main(ops, boot);
}
