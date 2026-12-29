// IA-64 QEMU ia64-vpc HAL (SMP up to 4 CPUs, physical kernel, software-refilled 4 KiB Region-0 TLB)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "abi/ring.h"
#include "abi/vm.h"
#include "hal/hal.h"
#include "hw/uart16550.h"
#include "../../common/acpi.h"
#include "../../common/aspace_registry.h"
#include "../../common/boot_mods.h"
#include "../../common/ia64_vti_guest.h"
#include "../../common/usercopy.h"

#include <stddef.h>
#include <stdint.h>

extern "C" char _kernel_end[];

constexpr uint32_t kMaxCpus = 16u;

struct alignas(512) TrapFrame64 {
    uint64_t r[32];           // 0x000..0x0F8 (r[16..31] = bank-1)
    uint64_t b[8];            // 0x100..0x138
    uint64_t pr;              // 0x140
    uint64_t ipsr;            // 0x148
    uint64_t iip;             // 0x150
    uint64_t ifs;             // 0x158
    uint64_t ifa;             // 0x160
    uint64_t isr;             // 0x168
    uint64_t iim;             // 0x170
    uint64_t pfs;             // 0x178
    uint64_t unat;            // 0x180
    uint64_t ccv;             // 0x188
    uint64_t lc;              // 0x190
    uint64_t ec;              // 0x198
    uint64_t fpsr;            // 0x1A0
    uint64_t user_rsc;        // 0x1A8
    uint64_t user_bsp;        // 0x1B0
    uint64_t user_bspstore;   // 0x1B8
    uint64_t user_rnat;       // 0x1C0
    uint64_t ndirty;          // 0x1C8
    uint64_t k_bsp_end;       // 0x1D0
    uint64_t k_rnat;          // 0x1D8
    uint64_t rse_buf_pa;      // 0x1E0
    uint64_t fpu_pa;          // 0x1E8 (points to TaskContext::fpu, 480-byte low FP save area)
};

static_assert(sizeof(TrapFrame64) == 512, "TrapFrame64 must be 512 bytes for trap.S shift indexing");
static_assert(sizeof(TrapFrame64) <= sizeof(hal::TaskContext::storage),
              "TrapFrame64 must fit in hal::TaskContext::storage");
static_assert(offsetof(TrapFrame64, rse_buf_pa) == 0x1E0);
static_assert(offsetof(TrapFrame64, fpu_pa) == 0x1E8);

extern "C" [[noreturn]] void hal_enter_user_mode_asm(TrapFrame64* frame);
extern "C" void ia64_fpu_save(uint8_t* dst);
extern "C" void ia64_fpu_load(const uint8_t* src);
extern "C" int64_t ia64_pal_call_static(uint64_t idx, uint64_t a1, uint64_t a2, uint64_t a3,
                                        uint64_t* out9, uint64_t* out10, uint64_t* out11);
extern "C" char ia64_vmm_ivt[];
extern "C" uint64_t ia64_vti_enter(hal::ia64_vti::VtiGuestState* guest, hal::ia64_vti::VtiHostState* host);
extern "C" void ia64_vti_fpu_hi_load(uint64_t fpu_hi_pa);
extern "C" void ia64_vti_fpu_hi_save(uint64_t fpu_hi_pa);

// Exposed to trap.S (per-CPU arrays indexed by cr.lid[25:24])
extern "C" {
TrapFrame64* g_current_task[kMaxCpus]{};
TrapFrame64  g_kern_trap_frame[kMaxCpus]{};
}
alignas(512) static uint8_t g_kern_rse_buf[kMaxCpus][1536];

namespace {

constexpr uint64_t kPageSize        = 4096ULL;
constexpr uint64_t kUserVirtBase    = 0x0000001000000000ULL; // 64 GiB (Region 0)
constexpr uint64_t kUserVirtSize    = 0x0000000100000000ULL; // 4 GiB
constexpr uint64_t kUserStackLow    = kUserVirtBase + kUserVirtSize - (8ULL * 1024 * 1024);

// QEMU ia64-vpc physical MMIO defaults (overridden by ACPI SPCR/MADT/MCFG on UEFI boot)
constexpr uint64_t kDefaultUartBase       = 0x00000047f0000000ULL; // 16550 MMIO, 1-byte stride, IOSAPIC pin 4
constexpr uint64_t kDefaultIosapicBase    = 0x0000000080110000ULL;
constexpr uint64_t kDefaultLocalSapicBase = 0x00000000fee00000ULL;
constexpr uint64_t kRtcBase               = 0x00000000ffef0000ULL; // 64-bit Unix epoch seconds
constexpr uint64_t kDefaultPciConfigBase  = 0x0000007ff0000000ULL; // ECAM
constexpr uint64_t kPciIoBase             = 0x0000800010000000ULL; // Dense fallback PCI I/O
constexpr uint64_t kAcpiPmIoBase          = 0x2000ULL;
constexpr uint64_t kFwHandoffAddr         = 0x00000000000ff000ULL;
constexpr uint64_t kFwHandoffMagic        = 0x4d41523436414951ULL; // "QIA64RAM"

uint64_t g_uart_base        = kDefaultUartBase;
uint32_t g_uart_irq         = 4u;
uint64_t g_iosapic_base     = kDefaultIosapicBase;
uint64_t g_local_sapic_base = kDefaultLocalSapicBase;
uint64_t g_pci_config_base  = kDefaultPciConfigBase;

// Local SAPIC / ITC interrupt vectors
constexpr uint8_t  kIpiVec          = 0xEEu;
constexpr uint8_t  kTimerVec        = 0xEFu;
constexpr uint8_t  kIrqVecBase      = 0x40u;

// IA-64 PSR bits
constexpr uint64_t kPsrIc           = 1ULL << 13;
constexpr uint64_t kPsrI            = 1ULL << 14;
constexpr uint64_t kPsrDt           = 1ULL << 17;
constexpr uint64_t kPsrRt           = 1ULL << 27;
constexpr uint64_t kPsrCpl3         = 3ULL << 32;
constexpr uint64_t kPsrIt           = 1ULL << 36;
constexpr uint64_t kPsrSs           = 1ULL << 40;
constexpr uint64_t kPsrBn           = 1ULL << 44;
constexpr uint64_t kFpsrDefault     = 0x0009804c0270033fULL;

// IA-64 PTE bits (4 KiB page)
constexpr uint64_t kPtePresent      = 1ULL << 0;
constexpr uint64_t kPteMaWb         = 0ULL << 2;
constexpr uint64_t kPteMaUc         = 4ULL << 2;
constexpr uint64_t kPteAccessed     = 1ULL << 5;
constexpr uint64_t kPteDirty        = 1ULL << 6;
constexpr uint64_t kPtePlUser       = 3ULL << 7;
constexpr uint64_t kPteArR          = 0ULL << 9;
constexpr uint64_t kPteArRx         = 1ULL << 9;
constexpr uint64_t kPteArRw         = 2ULL << 9;
constexpr uint64_t kPteArRwx        = 3ULL << 9;

inline uint8_t mmio_r8(uint64_t addr) {
    return *reinterpret_cast<volatile uint8_t*>(addr);
}
inline void mmio_w8(uint64_t addr, uint8_t v) {
    *reinterpret_cast<volatile uint8_t*>(addr) = v;
}
inline void mmio_w16(uint64_t addr, uint16_t v) {
    *reinterpret_cast<volatile uint16_t*>(addr) = v;
}
inline uint32_t mmio_r32(uint64_t addr) {
    return *reinterpret_cast<volatile uint32_t*>(addr);
}
inline void mmio_w32(uint64_t addr, uint32_t v) {
    *reinterpret_cast<volatile uint32_t*>(addr) = v;
}
inline uint64_t mmio_r64(uint64_t addr) {
    return *reinterpret_cast<volatile uint64_t*>(addr);
}
inline void mmio_w64(uint64_t addr, uint64_t v) {
    *reinterpret_cast<volatile uint64_t*>(addr) = v;
}

inline uint32_t hw_cpu_id() {
    uint64_t lid;
    asm volatile("mov %0 = cr.lid" : "=r"(lid));
    return static_cast<uint32_t>((lid >> 24) & 15ULL);
}

inline uint64_t read_itc() {
    uint64_t v;
    asm volatile("mov %0 = ar.itc" : "=r"(v));
    return v;
}

inline void write_itm(uint64_t v) {
    asm volatile("mov cr.itm = %0;; srlz.d" : : "r"(v) : "memory");
}

inline void write_itv(uint64_t v) {
    asm volatile("mov cr.itv = %0;; srlz.d" : : "r"(v) : "memory");
}

inline void write_tpr(uint64_t v) {
    asm volatile("mov cr.tpr = %0;; srlz.d" : : "r"(v) : "memory");
}

inline uint64_t read_ivr() {
    uint64_t v;
    asm volatile("srlz.d;; mov %0 = cr.ivr;; srlz.d" : "=r"(v) : : "memory");
    return v;
}

inline void write_eoi() {
    asm volatile("mov cr.eoi = r0;; srlz.d" : : : "memory");
}

inline void write_rr0(uint64_t rid) {
    const uint64_t val = ((rid & 0xFFFFFFULL) << 8) | (12ULL << 2);
    asm volatile("mov rr[r0] = %0;; srlz.d;; srlz.i" : : "r"(val) : "memory");
}

inline void tlb_insert_i(uint64_t va, uint64_t pte) {
    const uint64_t itir = 12ULL << 2;
    asm volatile(
        "rsm psr.ic;; srlz.d;;\n"
        "mov cr.ifa = %0;;\n"
        "mov cr.itir = %1;;\n"
        "srlz.d;;\n"
        "itc.i %2;;\n"
        "ssm psr.ic;; srlz.d;; srlz.i;;\n"
        : : "r"(va & ~0xFFFULL), "r"(itir), "r"(pte) : "memory");
}

inline void tlb_insert_d(uint64_t va, uint64_t pte) {
    const uint64_t itir = 12ULL << 2;
    asm volatile(
        "rsm psr.ic;; srlz.d;;\n"
        "mov cr.ifa = %0;;\n"
        "mov cr.itir = %1;;\n"
        "srlz.d;;\n"
        "itc.d %2;;\n"
        "ssm psr.ic;; srlz.d;; srlz.i;;\n"
        : : "r"(va & ~0xFFFULL), "r"(itir), "r"(pte) : "memory");
}

inline void tlb_purge_page(uint64_t va) {
    const uint64_t ps = 12ULL << 2;
    // ptc.ga broadcasts the purge to all CPUs in SMP mode.
    asm volatile("ptc.ga %0, %1;; srlz.d;; srlz.i" : : "r"(va & ~0xFFFULL), "r"(ps) : "memory");
}

// 16550 MMIO UART console
void console_putc(char c) {
    if (c == '\n') console_putc('\r');
    while ((mmio_r8(g_uart_base + hw::kUartLsr) & hw::kUartLsrThre) == 0) {}
    mmio_w8(g_uart_base + 0u, static_cast<uint8_t>(c));
}

void console_write(const char* s, size_t n) {
    for (size_t i = 0; i < n; ++i) console_putc(s[i]);
}

void init_uart() {
    mmio_w8(g_uart_base + hw::kUartIer, 0);
    mmio_w8(g_uart_base + hw::kUartLcr, hw::kUartLcrDlab);
    mmio_w8(g_uart_base + hw::kUartDll, 1);
    mmio_w8(g_uart_base + hw::kUartDlm, 0);
    mmio_w8(g_uart_base + hw::kUartLcr, hw::kUartLcr8);
    mmio_w8(g_uart_base + hw::kUartFcr, hw::kUartFcrStart);
    mmio_w8(g_uart_base + hw::kUartMcr, hw::kUartMcrStart);
}

// Software 3-level page tables for Region 0 user space [0x10_0000_0000, 0x11_0000_0000)
struct AspaceRec {
    uint64_t l1_pa;
    uint32_t rid;
};

hal::AspaceRegistry<AspaceRec> g_aspaces;
hal::AspaceId g_current_aspace[kMaxCpus]{};
uint32_t g_next_rid = 1u;
const hal::KernelCallbacks* g_callbacks = nullptr;
hal::MemRegion g_mem_regions[4];
hal::BootModule g_boot_modules[hal::kMaxBootModules];
uint32_t g_cpu_count = 1u;
void (*volatile g_ap_entry[kMaxCpus])(hal::CpuId){};

uint64_t timer_now() {
    return read_itc(); // 1 GHz raw ar.itc ticks (matches timer_freq_hz = 1e9 for vDSO)
}

void timer_set_next(uint64_t deadline) {
    const uint64_t now = read_itc();
    write_itm(deadline <= now ? now + 1000ULL : deadline);
    write_itv(kTimerVec);
}

uint64_t rtc_read_epoch() {
    return mmio_r64(kRtcBase);
}

void register_callbacks(const hal::KernelCallbacks* cb) {
    g_callbacks = cb;
    g_aspaces.init(cb, [](hal::PhysAddr pa) -> uintptr_t { return static_cast<uintptr_t>(pa); }, 4096u);
}

void iosapic_write_reg(uint32_t reg, uint32_t val) {
    mmio_w32(g_iosapic_base + 0x00u, reg);
    mmio_w32(g_iosapic_base + 0x10u, val);
}

bool irq_enable(hal::IrqId irq) {
    if (irq >= 24u) return false;
    const uint8_t vec = static_cast<uint8_t>(kIrqVecBase + irq);
    const uint32_t rte_reg = 0x10u + irq * 2u;
    uint32_t lo = vec;
    if (irq >= 16u) lo |= (1u << 15); // level-triggered for PCI INTx
    iosapic_write_reg(rte_reg + 1u, 0u);
    iosapic_write_reg(rte_reg, lo);
    return true;
}

hal::AspaceId aspace_create() {
    if (!g_callbacks || !g_callbacks->alloc_pt_page) return hal::kInvalidAspace;
    const hal::AspaceId id = g_aspaces.alloc();
    if (id == hal::kInvalidAspace) return hal::kInvalidAspace;
    const hal::PhysAddr pa = g_callbacks->alloc_pt_page();
    if (!pa) {
        g_aspaces.release(id);
        return hal::kInvalidAspace;
    }
    memset(reinterpret_cast<void*>(pa), 0, kPageSize);
    uint32_t rid = __atomic_fetch_add(&g_next_rid, 1u, __ATOMIC_RELAXED) & 0xFFFFFFu;
    if (rid == 0u) rid = __atomic_fetch_add(&g_next_rid, 1u, __ATOMIC_RELAXED) & 0xFFFFFFu;
    g_aspaces.get(id)->l1_pa = pa;
    g_aspaces.get(id)->rid = rid;
    return id;
}

void aspace_destroy(hal::AspaceId id) {
    AspaceRec* rec = g_aspaces.get(id);
    if (!rec) return;
    const hal::PhysAddr l1_pa = rec->l1_pa;
    rec->l1_pa = 0;
    const uint32_t cpu = hw_cpu_id();
    if (g_current_aspace[cpu] == id) {
        g_current_aspace[cpu] = 0;
        write_rr0(0);
    }
    if (g_callbacks && g_callbacks->tlb_shootdown_all) g_callbacks->tlb_shootdown_all();
    if (l1_pa && g_callbacks && g_callbacks->free_pt_page) {
        auto* l1 = reinterpret_cast<uint64_t*>(l1_pa);
        for (uint32_t i = 0; i < 4u; ++i) {
            if (!l1[i]) continue;
            auto* l2 = reinterpret_cast<uint64_t*>(l1[i]);
            for (uint32_t j = 0; j < 512u; ++j) {
                if (l2[j]) g_callbacks->free_pt_page(l2[j]);
            }
            g_callbacks->free_pt_page(l1[i]);
        }
        g_callbacks->free_pt_page(l1_pa);
    }
    g_aspaces.release(id);
}

uint64_t make_ia64_pte(hal::PhysAddr pa, uint32_t flags) {
    if ((flags & hal::kMapProtNone) != 0) {
        return (pa & ~0xFFFULL) | kPtePresent | kPteMaWb | kPteAccessed | kPteArR; // kernel-only (PL=0), faults in user mode
    }
    uint64_t ar = kPteArR;
    const bool w = (flags & hal::kMapWrite) != 0;
    const bool x = (flags & hal::kMapExec) != 0;
    if (w && x) ar = kPteArRwx;
    else if (w) ar = kPteArRw;
    else if (x) ar = kPteArRx;
    const uint64_t ma = (flags & hal::kMapDevice) ? kPteMaUc : kPteMaWb;
    return (pa & ~0xFFFULL) | kPtePresent | ma | kPteAccessed | kPteDirty | kPtePlUser | ar;
}

bool aspace_map_page(hal::AspaceId id, hal::VirtAddr va, hal::PhysAddr pa, uint32_t flags) {
    AspaceRec* rec = g_aspaces.get(id);
    if (!rec || !rec->l1_pa || !g_callbacks || !g_callbacks->alloc_pt_page) return false;
    if (va < kUserVirtBase || va >= kUserVirtBase + kUserVirtSize) return false;

    const uint64_t off = va - kUserVirtBase;
    const uint32_t i1 = static_cast<uint32_t>((off >> 30) & 0x3u);
    const uint32_t i2 = static_cast<uint32_t>((off >> 21) & 0x1FFu);
    const uint32_t i3 = static_cast<uint32_t>((off >> 12) & 0x1FFu);

    auto* l1 = reinterpret_cast<uint64_t*>(rec->l1_pa);
    if (!l1[i1]) {
        if (flags == 0u) return true;
        const hal::PhysAddr p = g_callbacks->alloc_pt_page();
        if (!p) return false;
        memset(reinterpret_cast<void*>(p), 0, kPageSize);
        __atomic_store_n(&l1[i1], p, __ATOMIC_RELEASE);
    }
    auto* l2 = reinterpret_cast<uint64_t*>(l1[i1]);
    if (!l2[i2]) {
        if (flags == 0u) return true;
        const hal::PhysAddr p = g_callbacks->alloc_pt_page();
        if (!p) return false;
        memset(reinterpret_cast<void*>(p), 0, kPageSize);
        __atomic_store_n(&l2[i2], p, __ATOMIC_RELEASE);
    }
    auto* l3 = reinterpret_cast<uint64_t*>(l2[i2]);
    const uint64_t old = l3[i3];
    __atomic_store_n(&l3[i3], (flags == 0u) ? 0ULL : make_ia64_pte(pa, flags), __ATOMIC_RELEASE);
    // No TLB holds a page that was not mapped. First touches come without the kernel lock, which keeps purges apart.
    if (old == 0) return true;

    // ptc.ga purges the page under the region ID in rr0, on every CPU: an aspace not loaded here lends its ID
    const uint32_t cpu = hw_cpu_id();
    const hal::AspaceId cur = g_current_aspace[cpu];
    if (cur == id) {
        tlb_purge_page(va);
    } else {
        const AspaceRec* now = cur ? g_aspaces.get(cur) : nullptr;
        uint64_t psr;
        asm volatile("mov %0 = psr;; rsm psr.i;; srlz.d" : "=r"(psr) : : "memory");
        write_rr0(rec->rid);
        tlb_purge_page(va);
        write_rr0(now ? now->rid : 0u);
        if (psr & (1ULL << 14)) asm volatile("ssm psr.i;; srlz.d" : : : "memory");
    }
    return true;
}

bool lookup_pte(hal::AspaceId id, uint64_t va, uint64_t* out_pte) {
    AspaceRec* rec = g_aspaces.get(id);
    if (!rec || !rec->l1_pa) return false;
    if (va < kUserVirtBase || va >= kUserVirtBase + kUserVirtSize) return false;
    const uint64_t off = va - kUserVirtBase;
    auto* l1 = reinterpret_cast<const uint64_t*>(rec->l1_pa);
    const uint64_t e1 = l1[(off >> 30) & 0x3u];
    if (!e1) return false;
    auto* l2 = reinterpret_cast<const uint64_t*>(e1);
    const uint64_t e2 = l2[(off >> 21) & 0x1FFu];
    if (!e2) return false;
    auto* l3 = reinterpret_cast<const uint64_t*>(e2);
    const uint64_t pte = l3[(off >> 12) & 0x1FFu];
    if ((pte & kPtePresent) == 0) return false;
    *out_pte = pte;
    return true;
}

bool aspace_query_page(hal::AspaceId id, hal::VirtAddr va, hal::PhysAddr* out_pa, uint32_t* out_flags) {
    uint64_t pte = 0;
    if (!lookup_pte(id, va, &pte)) return false;
    if (out_pa) *out_pa = pte & ~0xFFFULL;
    if (out_flags) {
        if ((pte & kPtePlUser) == 0ULL) {
            *out_flags = hal::kMapProtNone;
        } else {
            const uint64_t ar = (pte >> 9) & 7ULL;
            uint32_t fl = hal::kMapRead;
            if (ar == 2ULL || ar == 3ULL) fl |= hal::kMapWrite;
            if (ar == 1ULL || ar == 3ULL) fl |= hal::kMapExec;
            if (((pte >> 2) & 7ULL) == 4ULL) fl |= hal::kMapDevice;
            *out_flags = fl;
        }
    }
    return true;
}

void aspace_switch(hal::AspaceId id) {
    AspaceRec* rec = (id != 0) ? g_aspaces.get(id) : nullptr;
    if (id != 0 && !rec) return;
    g_current_aspace[hw_cpu_id()] = id;
    write_rr0(rec ? rec->rid : 0u);
}

void phys_write(hal::PhysAddr pa, const void* src, size_t len) {
    memcpy(reinterpret_cast<void*>(pa), src, len);
}

void phys_zero(hal::PhysAddr pa, size_t len) {
    memset(reinterpret_cast<void*>(pa), 0, len);
}

void icache_sync(hal::PhysAddr pa, size_t len) {
    const uint64_t end = pa + len;
    for (uint64_t a = pa & ~31ULL; a < end; a += 32ULL) {
        asm volatile("fc %0" : : "r"(a) : "memory");
    }
    asm volatile("sync.i;; srlz.i" : : : "memory");
}

bool translate_user(hal::VirtAddr va, bool write, hal::PhysAddr* out_pa) {
    uint64_t pte = 0;
    if (!lookup_pte(g_current_aspace[hw_cpu_id()], va, &pte)) return false;
    if ((pte & kPtePlUser) == 0ULL) return false; // kMapProtNone
    if (((pte >> 2) & 7ULL) == 4ULL) return false; // kPteMaUc (device MMIO)
    const uint64_t ar = (pte >> 9) & 7ULL;
    if (write && ar != 2ULL && ar != 3ULL) return false;
    *out_pa = pte & ~0xFFFULL;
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

void task_init_context(hal::TaskContext* ctx, hal::VirtAddr entry, hal::VirtAddr user_sp, hal::Word arg0) {
    auto* f = reinterpret_cast<TrapFrame64*>(ctx->storage);
    memset(f, 0, sizeof(*f));
    memset(ctx->fpu, 0, sizeof(ctx->fpu));
    f->rse_buf_pa = reinterpret_cast<uintptr_t>(ctx->rse_buf);
    f->fpu_pa = reinterpret_cast<uintptr_t>(ctx->fpu);
    f->ipsr = kPsrIc | kPsrI | kPsrDt | kPsrRt | kPsrIt | kPsrCpl3 | kPsrBn;
    f->fpsr = kFpsrDefault;
    f->pr = 1; // p0 is always 1
    f->r[12] = (user_sp - 16ULL) & ~15ULL;
    // RSE backing store grows upward from the bottom of the mapped stack VMA (512-byte aligned).
    const uint64_t bsp = (user_sp >= kUserStackLow) ? kUserStackLow : ((user_sp - 0x4000ULL) & ~511ULL);
    f->user_bsp = bsp;
    f->user_bspstore = bsp;
    f->user_rnat = 0;
    f->user_rsc = 3ULL | (3ULL << 2); // enforced lazy, PL=3

    // Distinguish raw ELF entry (_ia64_start in executable .text) from C/C++ function pointers
    // (pthread_create / sigaction) which point to a 16-byte Official Procedure Descriptor in .data/.opd.
    hal::PhysAddr epa = 0;
    uint32_t efl = 0;
    const hal::AspaceId cur_as = g_current_aspace[hw_cpu_id()];
    if (cur_as != 0 && aspace_query_page(cur_as, entry, &epa, &efl) && (efl & hal::kMapExec) == 0) {
        uint64_t opd[2] = {0, 0};
        if (copy_from_user(opd, entry, sizeof(opd)) && opd[0] != 0) {
            f->iip = opd[0];
            f->r[1] = opd[1];
            // Pre-seed r32 = arg0 in the dirty RSE partition (IFS.v=1, CFM.sof=1).
            memcpy(ctx->rse_buf, &arg0, sizeof(arg0));
            f->ndirty = 8u;
            f->k_bsp_end = f->rse_buf_pa + 8u;
            f->k_rnat = 0;
            f->ifs = (1ULL << 63) | 1ULL;
            ctx->fpu_valid = 0;
            ctx->step = false;
            ctx->tls = 0;
            return;
        }
    }

    f->iip = entry;
    f->ifs = 0;
    f->r[8] = arg0;
    f->ndirty = 0;
    ctx->fpu_valid = 0;
    ctx->step = false;
    ctx->tls = 0;
}

hal::Word ctx_get_retval(const hal::TaskContext* ctx) {
    return reinterpret_cast<const TrapFrame64*>(ctx->storage)->r[8];
}

void ctx_set_tls(hal::TaskContext* ctx, hal::Word tp) {
    ctx->tls = tp;
    reinterpret_cast<TrapFrame64*>(ctx->storage)->r[13] = tp;
}

hal::Word ctx_get_tls(const hal::TaskContext* ctx) {
    return reinterpret_cast<const TrapFrame64*>(ctx->storage)->r[13];
}

void ctx_store(hal::TaskContext* ctx) {
    if (!ctx) return;
    ia64_fpu_save(ctx->fpu);
    ctx->fpu_valid = 1;
}

alignas(16) uint8_t g_zero_fpu[sizeof(hal::TaskContext::fpu)]{};

void ctx_load(const hal::TaskContext* ctx) {
    if (!ctx) return;
    ia64_fpu_load(ctx->fpu_valid ? ctx->fpu : g_zero_fpu);
}

constexpr hal::RegDesc kRegs[] = {
    {"ip",   offsetof(TrapFrame64, iip),   8, hal::RegRole::kPc},
    {"sp",   offsetof(TrapFrame64, r[12]), 8, hal::RegRole::kSp},
    {"gp",   offsetof(TrapFrame64, r[1]),  8, hal::RegRole::kGp},
    {"tp",   offsetof(TrapFrame64, r[13]), 8, hal::RegRole::kGp},
    {"b0",   offsetof(TrapFrame64, b[0]),  8, hal::RegRole::kRa},
    {"psr",  offsetof(TrapFrame64, ipsr),  8, hal::RegRole::kStatus, 0x3EULL},
    {"r8",   offsetof(TrapFrame64, r[8]),  8, hal::RegRole::kGp},
    {"r9",   offsetof(TrapFrame64, r[9]),  8, hal::RegRole::kGp},
    {"r10",  offsetof(TrapFrame64, r[10]), 8, hal::RegRole::kGp},
    {"r11",  offsetof(TrapFrame64, r[11]), 8, hal::RegRole::kGp},
    {"r15",  offsetof(TrapFrame64, r[15]), 8, hal::RegRole::kGp},
    {"r16",  offsetof(TrapFrame64, r[16]), 8, hal::RegRole::kGp},
    {"r17",  offsetof(TrapFrame64, r[17]), 8, hal::RegRole::kGp},
    {"bsp",  offsetof(TrapFrame64, user_bsp), 8, hal::RegRole::kGp},
};

bool ctx_reg(const hal::TaskContext* ctx, uint32_t idx, hal::CtxReg& out) {
    return hal::ctx_reg_from_table(kRegs, sizeof(kRegs) / sizeof(kRegs[0]), ctx, idx, out);
}

bool ctx_set_reg(hal::TaskContext* ctx, uint32_t idx, hal::Word value) {
    return hal::ctx_set_reg_from_table(kRegs, sizeof(kRegs) / sizeof(kRegs[0]), ctx, idx, value);
}

void ctx_set_step(hal::TaskContext* ctx, bool on) {
    auto* f = reinterpret_cast<TrapFrame64*>(ctx->storage);
    f->ipsr = on ? (f->ipsr | kPsrSs) : (f->ipsr & ~kPsrSs);
    ctx->step = on;
}

void task_grant_io(hal::TaskContext*) {}

void task_set_current(hal::TaskContext* ctx, hal::AspaceId aspace) {
    const uint32_t cpu = hw_cpu_id();
    if (ctx) {
        auto* f = reinterpret_cast<TrapFrame64*>(ctx->storage);
        // Keep rse_buf_pa pointing to this TaskContext's own rse_buf (handles fork copies).
        const uint64_t new_buf = reinterpret_cast<uintptr_t>(ctx->rse_buf);
        if (f->rse_buf_pa != new_buf) {
            if (f->ndirty != 0 && f->k_bsp_end >= f->rse_buf_pa) {
                f->k_bsp_end = new_buf + (f->k_bsp_end - f->rse_buf_pa);
            }
            f->rse_buf_pa = new_buf;
        }
        f->fpu_pa = reinterpret_cast<uintptr_t>(ctx->fpu);
        g_current_task[cpu] = f;
    } else {
        g_current_task[cpu] = nullptr;
    }
    if (aspace != hal::kInvalidAspace) aspace_switch(aspace);
}

[[noreturn]] void task_run_current() {
    hal_enter_user_mode_asm(g_current_task[hw_cpu_id()]);
}

uint32_t pci_read32(uint8_t bus, uint8_t dev, uint8_t fn, uint16_t reg) {
    const uint64_t addr = g_pci_config_base | (static_cast<uint64_t>(bus) << 20) |
                          (static_cast<uint64_t>(dev) << 15) | (static_cast<uint64_t>(fn) << 12) |
                          (reg & 0xFFCu);
    return mmio_r32(addr);
}

void pci_write32(uint8_t bus, uint8_t dev, uint8_t fn, uint16_t reg, uint32_t val) {
    const uint64_t addr = g_pci_config_base | (static_cast<uint64_t>(bus) << 20) |
                          (static_cast<uint64_t>(dev) << 15) | (static_cast<uint64_t>(fn) << 12) |
                          (reg & 0xFFCu);
    mmio_w32(addr, val);
}

hal::CpuId current_cpu_id() { return hw_cpu_id(); }

bool cpu_topology(hal::CpuTopology* out) {
    if (!out) return false;
    uint64_t r9 = 0, r10 = 0, r11 = 0;
    // PAL_LOGICAL_TO_PHYSICAL (42), arg1 = -1 queries the calling logical CPU (Montecito SMT).
    if (ia64_pal_call_static(42u, ~0ULL, 0u, 0u, &r9, &r10, &r11) != 0) return false;
    out->hw_id = static_cast<uint32_t>(r11);
    out->package = static_cast<uint32_t>((r9 >> 48) & 0xFFFFu);
    out->die = 0u;
    out->core = static_cast<uint32_t>((r10 >> 32) & 0xFFFFFFFFu);
    out->thread = static_cast<uint32_t>(r10 & 0xFFFFFFFFu);
    out->node = 0u;
    out->valid = 1u;
    return true;
}

void ipi_send(hal::CpuId target) {
    if (target >= g_cpu_count) return;
    // Local SAPIC IPI: target ID in bits[19:12], delivery=0 (INT), vector=kIpiVec.
    mmio_w64(g_local_sapic_base | (static_cast<uint64_t>(target) << 12), kIpiVec);
}

const char* cpu_start(hal::CpuId cpu, void (*entry)(hal::CpuId)) {
    if (cpu == 0 || cpu >= g_cpu_count || !entry) return "invalid cpu";
    __atomic_store_n(&g_ap_entry[cpu], entry, __ATOMIC_RELEASE);
    ipi_send(cpu);
    return nullptr;
}

void cpu_idle() {
    uint64_t r9 = 0, r10 = 0, r11 = 0;
    ia64_pal_call_static(0x1Du, 0u, 0u, 0u, &r9, &r10, &r11); // PAL_HALT_LIGHT
}

void wait_for_interrupt() {
    uint64_t r9 = 0, r10 = 0, r11 = 0;
    asm volatile("ssm psr.i;; srlz.d" : : : "memory");
    ia64_pal_call_static(0x1Du, 0u, 0u, 0u, &r9, &r10, &r11); // PAL_HALT_LIGHT
    asm volatile("rsm psr.i;; srlz.d" : : : "memory");
}

[[noreturn]] void halt() {
    asm volatile("rsm psr.i;; srlz.d" : : : "memory");
    for (;;) asm volatile("hint @pause");
}

[[noreturn]] void shutdown() {
    mmio_w16(kPciIoBase + kAcpiPmIoBase + 0x04u, 0x3400u);
    halt();
}

[[noreturn]] void reboot() {
    mmio_w8(kPciIoBase + kAcpiPmIoBase + 0x0Cu, 0x01u);
    halt();
}

void print_hex64(uint64_t v) {
    static constexpr char kHex[] = "0123456789abcdef";
    for (int s = 60; s >= 0; s -= 4) console_putc(kHex[(v >> s) & 0xFu]);
}

// ============================================================================
// Intel IA-64 VT-i Hardware Virtualization Backend
// ============================================================================
constexpr uint32_t kVtiVpdPoolCount = 16u;
alignas(65536) hw::ia64_vti::Vpd g_vti_vpd_pool[kVtiVpdPoolCount];
alignas(65536) uint8_t g_vti_vhpt_pool[kVtiVpdPoolCount][hw::ia64_vti::kShadowVhptSize];
alignas(4096) uint8_t g_vti_env_buf[kMaxCpus][4096];
hal::ia64_vti::Hypervisor g_vti;
uint64_t g_vti_ptce_base = 0;
uint32_t g_vti_ptce_c1 = 1u, g_vti_ptce_c2 = 1u, g_vti_ptce_s1 = 0u, g_vti_ptce_s2 = 0u;

void vti_vhpt_pin(uint64_t va, hal::PhysAddr pa, uint64_t rr_val) {
    const uint64_t reg_addr = va & (7ULL << 61);
    const uint64_t itir = static_cast<uint64_t>(hw::ia64_vti::kShadowVhptPs) << hw::ia64_vti::kItirPsShift;
    const uint64_t pte = (pa & ~0xFFFFULL) | hw::ia64_vti::kPtePresent | hw::ia64_vti::kPteMaWb |
                         hw::ia64_vti::kPteAccessed | hw::ia64_vti::kPteArR;
    const uint64_t slot = 7ULL; // dedicated VMM DTR7 for hardware shadow VHPT walker
    uint64_t old_rr = 0;
    asm volatile("mov %0 = rr[%1]" : "=r"(old_rr) : "r"(reg_addr));
    asm volatile("mov rr[%0] = %1;; srlz.d;; srlz.i" : : "r"(reg_addr), "r"(rr_val) : "memory");
    asm volatile(
        "rsm psr.ic;; srlz.d;;\n"
        "mov cr.ifa = %0;;\n"
        "mov cr.itir = %1;;\n"
        "srlz.d;;\n"
        "itr.d dtr[%2] = %3;;\n"
        "ssm psr.ic;; srlz.d;; srlz.i;;\n"
        : : "r"(va & ~0xFFFFULL), "r"(itir), "r"(slot), "r"(pte) : "memory");
    asm volatile("mov rr[%0] = %1;; srlz.d;; srlz.i" : : "r"(reg_addr), "r"(old_rr) : "memory");
}

void vti_vhpt_hash(uint64_t va, uint64_t pta, uint64_t rr_val, uint64_t* out_iha, uint64_t* out_tag) {
    const uint64_t reg_addr = va & (7ULL << 61);
    uint64_t old_rr = 0, old_pta = 0, iha = 0, tag = 0;
    asm volatile("mov %0 = rr[%1]" : "=r"(old_rr) : "r"(reg_addr));
    asm volatile("mov %0 = cr.pta" : "=r"(old_pta));
    asm volatile(
        "mov rr[%2] = %3;;\n"
        "mov cr.pta = %4;;\n"
        "srlz.d;;\n"
        "thash %0 = %5;;\n"
        "ttag  %1 = %5;;\n"
        : "=r"(iha), "=r"(tag)
        : "r"(reg_addr), "r"(rr_val), "r"(pta), "r"(va)
        : "memory");
    asm volatile("mov cr.pta = %0;; mov rr[%1] = %2;; srlz.d;; srlz.i" : : "r"(old_pta), "r"(reg_addr), "r"(old_rr) : "memory");
    if (out_iha) *out_iha = iha;
    if (out_tag) *out_tag = tag;
}

void vti_tlb_insert(bool is_inst, uint64_t va, uint64_t pte, uint64_t ps_log2, uint64_t rr_val) {
    const uint64_t reg_addr = va & (7ULL << 61);
    const uint64_t itir = (ps_log2 & 0x3FULL) << 2;
    uint64_t old_rr = 0;
    asm volatile("mov %0 = rr[%1]" : "=r"(old_rr) : "r"(reg_addr));
    asm volatile("mov rr[%0] = %1;; srlz.d;; srlz.i" : : "r"(reg_addr), "r"(rr_val) : "memory");
    if (is_inst) {
        asm volatile(
            "rsm psr.ic;; srlz.d;;\n"
            "mov cr.ifa = %0;;\n"
            "mov cr.itir = %1;;\n"
            "srlz.d;;\n"
            "itc.i %2;;\n"
            "ssm psr.ic;; srlz.d;; srlz.i;;\n"
            : : "r"(va & ~0xFFFULL), "r"(itir), "r"(pte) : "memory");
    } else {
        asm volatile(
            "rsm psr.ic;; srlz.d;;\n"
            "mov cr.ifa = %0;;\n"
            "mov cr.itir = %1;;\n"
            "srlz.d;;\n"
            "itc.d %2;;\n"
            "ssm psr.ic;; srlz.d;; srlz.i;;\n"
            : : "r"(va & ~0xFFFULL), "r"(itir), "r"(pte) : "memory");
    }
    asm volatile("mov rr[%0] = %1;; srlz.d;; srlz.i" : : "r"(reg_addr), "r"(old_rr) : "memory");
}

void vti_tlb_purge_page(uint64_t va, uint64_t ps_log2, uint64_t rr_val) {
    const uint64_t reg_addr = va & (7ULL << 61);
    const uint64_t ps = (ps_log2 & 0x3FULL) << 2;
    uint64_t old_rr = 0;
    asm volatile("mov %0 = rr[%1]" : "=r"(old_rr) : "r"(reg_addr));
    asm volatile("mov rr[%0] = %1;; srlz.d;; srlz.i" : : "r"(reg_addr), "r"(rr_val) : "memory");
    asm volatile("ptc.ga %0, %1;; srlz.d;; srlz.i" : : "r"(va & ~0xFFFULL), "r"(ps) : "memory");
    asm volatile("mov rr[%0] = %1;; srlz.d;; srlz.i" : : "r"(reg_addr), "r"(old_rr) : "memory");
}

void vti_tlb_purge_all() {
    uint64_t addr = g_vti_ptce_base;
    for (uint32_t i = 0; i < g_vti_ptce_c1; ++i) {
        for (uint32_t j = 0; j < g_vti_ptce_c2; ++j) {
            asm volatile("ptc.e %0;; srlz.d;; srlz.i" : : "r"(addr) : "memory");
            addr += g_vti_ptce_s2;
        }
        addr += g_vti_ptce_s1;
    }
}

void vti_service_host_irq() {
    const uint32_t cpu = hw_cpu_id();
    const uint64_t ivr = read_ivr() & 0xFFu;
    if (ivr == 0x0Fu) return;
    if (ivr == kTimerVec) {
        write_eoi();
        if (g_callbacks && g_callbacks->on_timer_tick) g_callbacks->on_timer_tick();
    } else if (ivr == kIpiVec) {
        write_eoi();
        if (g_callbacks && g_callbacks->on_ipi) g_callbacks->on_ipi(cpu);
    } else if (ivr >= kIrqVecBase && ivr < kIrqVecBase + 24u) {
        const uint32_t irq = static_cast<uint32_t>(ivr - kIrqVecBase);
        write_eoi();
        mmio_w32(g_iosapic_base + 0x40u, static_cast<uint32_t>(ivr));
        if (g_callbacks && g_callbacks->on_irq) g_callbacks->on_irq(irq);
    } else {
        write_eoi();
    }
}

int64_t vti_pal_vp_create(hal::PhysAddr vpd_pa, uint64_t vmm_iva, uint64_t features) {
    uint64_t r9 = 0, r10 = 0, r11 = 0;
    return ia64_pal_call_static(hw::ia64_vti::kPalVpCreate, vpd_pa, vmm_iva, features, &r9, &r10, &r11);
}

int64_t vti_pal_vp_save(hal::PhysAddr vpd_pa) {
    uint64_t r9 = 0, r10 = 0, r11 = 0;
    return ia64_pal_call_static(hw::ia64_vti::kPalVpSave, vpd_pa, 0u, 0u, &r9, &r10, &r11);
}

int64_t vti_pal_vp_restore(hal::PhysAddr vpd_pa) {
    uint64_t r9 = 0, r10 = 0, r11 = 0;
    return ia64_pal_call_static(hw::ia64_vti::kPalVpRestore, vpd_pa, 0u, 0u, &r9, &r10, &r11);
}

hal::PhysAddr vti_alloc_page() {
    return (g_callbacks && g_callbacks->alloc_pt_page) ? g_callbacks->alloc_pt_page() : 0;
}

void vti_free_page(hal::PhysAddr pa) {
    if (g_callbacks && g_callbacks->free_pt_page) g_callbacks->free_pt_page(pa);
}

void* vti_phys_ptr(hal::PhysAddr pa) { return reinterpret_cast<void*>(static_cast<uintptr_t>(pa)); }

void init_vti_cpu(uint32_t cpu) {
    if (!g_vti.available || cpu >= kMaxCpus) return;
    uint64_t r9 = 0, r10 = 0, r11 = 0;
    const uint64_t vmm_iva_pa = reinterpret_cast<uintptr_t>(ia64_vmm_ivt);
    const uint64_t env_pa = reinterpret_cast<uintptr_t>(g_vti_env_buf[cpu]);
    (void)ia64_pal_call_static(hw::ia64_vti::kPalVpInitEnv,
                               hw::ia64_vti::kVpInitEnable | hw::ia64_vti::kVpInitPhysVmm,
                               env_pa, vmm_iva_pa, &r9, &r10, &r11);
}

void init_vti_bsp() {
    uint64_t r9 = 0, r10 = 0, r11 = 0;
    if (ia64_pal_call_static(hw::ia64_vti::kPalPtceInfo, 0u, 0u, 0u, &r9, &r10, &r11) == 0) {
        g_vti_ptce_base = r9;
        g_vti_ptce_c1 = static_cast<uint32_t>(r10 >> 32) ? static_cast<uint32_t>(r10 >> 32) : 1u;
        g_vti_ptce_c2 = static_cast<uint32_t>(r10 & 0xFFFFFFFFu) ? static_cast<uint32_t>(r10 & 0xFFFFFFFFu) : 1u;
        g_vti_ptce_s1 = static_cast<uint32_t>(r11 >> 32);
        g_vti_ptce_s2 = static_cast<uint32_t>(r11 & 0xFFFFFFFFu);
    }

    r9 = r10 = r11 = 0;
    const int64_t vp_rc = ia64_pal_call_static(hw::ia64_vti::kPalVpInfo, 0u, 0u, 0u, &r9, &r10, &r11);
    const bool has_vti = (vp_rc == 0);
    const uint64_t vmm_iva_pa = reinterpret_cast<uintptr_t>(ia64_vmm_ivt);

    hal::ia64_vti::HwOps hw_ops{
        .alloc_page = vti_alloc_page,
        .free_page = vti_free_page,
        .phys_ptr = vti_phys_ptr,
        .timer_now = timer_now,
        .timer_set_next = timer_set_next,
        .cpu_id = current_cpu_id,
        .tlb_insert = vti_tlb_insert,
        .tlb_purge_page = vti_tlb_purge_page,
        .tlb_purge_all = vti_tlb_purge_all,
        .icache_sync = icache_sync,
        .pal_vp_create = vti_pal_vp_create,
        .pal_vp_save = vti_pal_vp_save,
        .pal_vp_restore = vti_pal_vp_restore,
        .vti_enter = ia64_vti_enter,
        .service_host_irq = vti_service_host_irq,
        .fpu_hi_load = ia64_vti_fpu_hi_load,
        .fpu_hi_save = ia64_vti_fpu_hi_save,
        .vhpt_pin = vti_vhpt_pin,
        .vhpt_hash = vti_vhpt_hash,
    };
    g_vti.init(hw_ops, vmm_iva_pa, has_vti, static_cast<uint32_t>(r11), r9, r10);
    g_vti.counter_hz = 1000000000ULL;
    if (ia64_pal_call_static(hw::ia64_vti::kPalFreqBase, 0u, 0u, 0u, &r9, &r10, &r11) == 0 && r9 != 0) {
        uint64_t base_hz = r9;
        uint64_t p_rat = 0, b_rat = 0, i_rat = 0;
        if (ia64_pal_call_static(hw::ia64_vti::kPalFreqRatios, 0u, 0u, 0u, &p_rat, &b_rat, &i_rat) == 0) {
            const uint64_t num = i_rat >> 32;
            const uint64_t den = i_rat & 0xFFFFFFFFULL;
            if (num != 0 && den != 0) base_hz = (base_hz * num) / den;
        }
        if (base_hz >= 1000000ULL) g_vti.counter_hz = base_hz;
    }
    g_vti.register_vpd_pool(g_vti_vpd_pool, reinterpret_cast<uintptr_t>(g_vti_vpd_pool), kVtiVpdPoolCount);
    g_vti.register_vhpt_pool(&g_vti_vhpt_pool[0][0], reinterpret_cast<uintptr_t>(g_vti_vhpt_pool), kVtiVpdPoolCount);
    if (has_vti) {
        init_vti_cpu(0u);
        static constexpr char msg[] = "[hal-ia64] Intel VT-i hardware virtualization enabled\n";
        console_write(msg, sizeof(msg) - 1);
    }
}

bool vm_query_op(abi::VmCaps* out) { return g_vti.query(out); }
hal::Vm* vm_create_op(uint32_t flags) { return g_vti.create_vm(flags); }
void vm_destroy_op(hal::Vm& vm) { g_vti.destroy_vm(static_cast<hal::ia64_vti::Hypervisor::Vm&>(vm)); }
bool vm_map_op(hal::Vm& vm, uint64_t gpa, hal::PhysAddr hpa, size_t pages, bool writable) {
    return g_vti.map(static_cast<hal::ia64_vti::Hypervisor::Vm&>(vm), gpa, hpa, pages, writable);
}
hal::Vcpu* vcpu_create_op(hal::Vm& vm) {
    return g_vti.create_vcpu(static_cast<hal::ia64_vti::Hypervisor::Vm&>(vm));
}
bool vcpu_get_regs_op(hal::Vcpu& v, abi::VmRegs* out) {
    return g_vti.get_regs(static_cast<hal::ia64_vti::Hypervisor::Vcpu&>(v), out);
}
bool vcpu_set_regs_op(hal::Vcpu& v, const abi::VmRegs& in) {
    return g_vti.set_regs(static_cast<hal::ia64_vti::Hypervisor::Vcpu&>(v), in);
}
bool vcpu_run_op(hal::Vcpu& v, abi::VmRun* run) {
    return g_vti.run(static_cast<hal::ia64_vti::Hypervisor::Vcpu&>(v), run);
}
bool vm_irqchip_op(hal::Vm& vm, uint64_t a0, uint64_t a1, uint64_t a2) {
    return g_vti.create_irqchip(static_cast<hal::ia64_vti::Hypervisor::Vm&>(vm), a0, a1, a2);
}
bool vm_set_irq_op(hal::Vm& vm, uint32_t vcpu, uint32_t irq, bool level) {
    return g_vti.set_irq(static_cast<hal::ia64_vti::Hypervisor::Vm&>(vm), vcpu, irq, level);
}
bool vm_msi_op(hal::Vm& vm, uint64_t addr, uint32_t data) {
    return g_vti.inject_msi(static_cast<hal::ia64_vti::Hypervisor::Vm&>(vm), addr, data);
}
bool vcpu_wait_op(hal::Vcpu& v, uint64_t* until) {
    return g_vti.vcpu_wait(static_cast<hal::ia64_vti::Hypervisor::Vcpu&>(v), until);
}
uint32_t vm_wake_op(hal::Vm& vm) {
    return g_vti.vm_wake(static_cast<hal::ia64_vti::Hypervisor::Vm&>(vm));
}
bool vcpu_mmio_write_info_op(hal::Vcpu& v, uint64_t* out_val, uint8_t* out_size, bool advance) {
    return g_vti.mmio_write_info(static_cast<hal::ia64_vti::Hypervisor::Vcpu&>(v), out_val, out_size, advance);
}

} // namespace

extern "C" [[noreturn]] void hal_ap_main(uint32_t cpu) {
    if (cpu < kMaxCpus) {
        g_kern_trap_frame[cpu].rse_buf_pa = reinterpret_cast<uintptr_t>(g_kern_rse_buf[cpu]);
    }
    write_tpr(0);
    write_itv(1ULL << 16);
    write_rr0(0);
    init_vti_cpu(cpu);
    for (;;) {
        auto fn = __atomic_load_n(&g_ap_entry[cpu], __ATOMIC_ACQUIRE);
        if (fn) fn(cpu);
        asm volatile("hint @pause");
    }
}

extern "C" TrapFrame64* hal_trap_dispatch(TrapFrame64* frame, uint64_t vec) {
    const uint32_t cpu = hw_cpu_id();
    const bool from_user = ((frame->ipsr >> 32) & 3u) == 3u;

    // Alternate ITLB / DTLB Miss: fast software refill from current aspace page table.
    if (from_user && (vec == 0x0C00u || vec == 0x1000u)) {
        uint64_t pte = 0;
        if (lookup_pte(g_current_aspace[cpu], frame->ifa, &pte)) {
            if (vec == 0x0C00u) tlb_insert_i(frame->ifa, pte);
            else tlb_insert_d(frame->ifa, pte);
            return g_current_task[cpu] ? g_current_task[cpu] : frame;
        }
        if (g_callbacks && g_callbacks->on_user_fault) {
            g_callbacks->on_user_fault(vec, frame->iip, frame->ifa & ~0xFFFULL);
            if (g_current_task[cpu]) return g_current_task[cpu];
        }
        halt();
    }

    // External Interrupt (ITC Timer, IPI, or IOSAPIC IRQ).
    if (vec == 0x3000u) {
        const uint64_t ivr = read_ivr() & 0xFFu;
        if (ivr != 0x0Fu) {
            if (ivr == kTimerVec) {
                write_eoi();
                if (g_callbacks && g_callbacks->on_timer_tick) g_callbacks->on_timer_tick();
            } else if (ivr == kIpiVec) {
                write_eoi();
                if (g_callbacks && g_callbacks->on_ipi) g_callbacks->on_ipi(cpu);
            } else if (ivr >= kIrqVecBase && ivr < kIrqVecBase + 24u) {
                const uint32_t irq = static_cast<uint32_t>(ivr - kIrqVecBase);
                write_eoi();
                mmio_w32(g_iosapic_base + 0x40u, static_cast<uint32_t>(ivr));
                if (g_callbacks && g_callbacks->on_irq) g_callbacks->on_irq(irq);
            } else {
                write_eoi();
            }
        }
        return (from_user && g_current_task[cpu]) ? g_current_task[cpu] : frame;
    }

    // Syscall: break 0x80000 (vec == 0x2C00 && iim == 0x80000).
    if (from_user && vec == 0x2C00u && frame->iim == 0x80000u) {
        const uint64_t ri = (frame->ipsr >> 41) & 3u;
        if (ri < 2u) {
            frame->ipsr = (frame->ipsr & ~(3ULL << 41)) | ((ri + 1u) << 41);
        } else {
            frame->ipsr &= ~(3ULL << 41);
            frame->iip += 16u;
        }
        if (g_callbacks && g_callbacks->on_syscall) {
            const intptr_t res = g_callbacks->on_syscall(frame->r[15], frame->r[16], frame->r[17], frame->r[18]);
            if (g_current_task[cpu] == frame) frame->r[8] = static_cast<uint64_t>(res);
        } else if (g_current_task[cpu] == frame) {
            frame->r[8] = static_cast<uint64_t>(-1);
        }
        return g_current_task[cpu] ? g_current_task[cpu] : frame;
    }

    // User debugger breakpoint (break 0) or hardware single-step trap (PSR.ss, vec == 0x6000).
    if (from_user && g_callbacks && g_callbacks->on_debug_trap) {
        if (vec == 0x2C00u && frame->iim == 0u) {
            if (g_callbacks->on_debug_trap(hal::DebugTrap::kBreakpoint)) {
                return g_current_task[cpu] ? g_current_task[cpu] : frame;
            }
        } else if (vec == 0x6000u) {
            if (g_callbacks->on_debug_trap(hal::DebugTrap::kStep)) {
                return g_current_task[cpu] ? g_current_task[cpu] : frame;
            }
        }
    }

    if (!from_user) {
        console_write("[ia64] KERNEL TRAP cpu=", 23);
        console_putc(static_cast<char>('0' + cpu));
        console_write(" vec=0x", 7);
        print_hex64(vec);
        console_write(" iip=0x", 7);
        print_hex64(frame->iip);
        console_write(" b0=0x", 6);
        print_hex64(frame->b[0]);
        console_write(" ifa=0x", 7);
        print_hex64(frame->ifa);
        console_write(" isr=0x", 7);
        print_hex64(frame->isr);
        console_write(" iim=0x", 7);
        print_hex64(frame->iim);
        console_putc('\n');
        halt();
    }

    if (g_callbacks && g_callbacks->on_user_fault) {
        g_callbacks->on_user_fault(vec, frame->iip, frame->ifa & ~0xFFFULL);
        if (g_current_task[cpu]) return g_current_task[cpu];
    }
    halt();
}

extern "C" [[noreturn]] void hal_main(uint64_t efi_rsdp, uint64_t efi_mem_top) {
    for (uint32_t i = 0; i < kMaxCpus; ++i) {
        g_kern_trap_frame[i].rse_buf_pa = reinterpret_cast<uintptr_t>(g_kern_rse_buf[i]);
    }
    init_uart();
    if (efi_rsdp != 0 || efi_mem_top != 0) {
        static constexpr char msg[] = "[hal-ia64] UEFI PE32+ handoff ok\n";
        console_write(msg, sizeof(msg) - 1);
    }
    write_tpr(0);
    write_itv(1ULL << 16);
    write_rr0(0);
    init_vti_bsp();

    // Read RAM size, ACPI RSDP, dynamic cmdline & CPU count from QEMU/vrtl ia64-vpc firmware handoff
    // struct at 0xFF000, or from UEFI EFI_MEMORY_DESCRIPTOR map + ACPI MADT/SPCR/MCFG on bare metal.
    uint64_t ram_size = 256ULL * 1024 * 1024;
    const char* fw_cmdline = nullptr;
    g_cpu_count = 1u;
    if (mmio_r64(kFwHandoffAddr) == kFwHandoffMagic) {
        const uint64_t reported = mmio_r64(kFwHandoffAddr + 16u);
        if (reported >= 64ULL * 1024 * 1024) ram_size = reported;
        const uint64_t ho_rsdp = mmio_r64(kFwHandoffAddr + 24u);
        if (efi_rsdp == 0 && ho_rsdp != 0 && ho_rsdp < ram_size) efi_rsdp = ho_rsdp;
        const uint64_t ho_cmd = mmio_r64(kFwHandoffAddr + 56u);
        if (ho_cmd != 0 && ho_cmd < ram_size) {
            const char* p = reinterpret_cast<const char*>(static_cast<uintptr_t>(ho_cmd));
            if (p[0] != '\0') fw_cmdline = p;
        }
        const uint64_t cpus = mmio_r64(kFwHandoffAddr + 64u);
        if (cpus >= 1u && cpus <= kMaxCpus) g_cpu_count = static_cast<uint32_t>(cpus);
    } else if (efi_mem_top >= 64ULL * 1024 * 1024) {
        ram_size = efi_mem_top;
    }
    if (ram_size > 0x80000000ULL) ram_size = 0x80000000ULL;

    if (efi_rsdp != 0) {
        hal::AcpiInfo acpi{};
        if (hal::acpi_parse_tables(efi_rsdp, ram_size, acpi)) {
            if (acpi.spcr_valid && acpi.spcr_space == 0 && acpi.spcr_base != 0) {
                g_uart_base = acpi.spcr_base;
                if (acpi.spcr_irq != 0) g_uart_irq = acpi.spcr_irq;
                init_uart();
            }
            if (acpi.ioapic_base != 0) g_iosapic_base = acpi.ioapic_base;
            if (acpi.lapic_base != 0) g_local_sapic_base = acpi.lapic_base;
            if (acpi.ecam_base != 0) g_pci_config_base = acpi.ecam_base;
            if (acpi.cpu_count >= 1u && acpi.cpu_count <= kMaxCpus && acpi.cpu_count > g_cpu_count) {
                g_cpu_count = acpi.cpu_count;
            }
        }
    }

    const uint64_t k_end = (reinterpret_cast<uint64_t>(_kernel_end) + 0xFFFFFULL) & ~0xFFFFFULL;
    g_mem_regions[0] = hal::MemRegion{
        .base = k_end,
        .size = ram_size - k_end,
        .kind = hal::kMemUsable,
        .reserved = 0,
    };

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
        .ctx_set_retval = [](hal::TaskContext* ctx, hal::Word value) {
            reinterpret_cast<TrapFrame64*>(ctx->storage)->r[8] = value;
        },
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
        .cpu_topology = cpu_topology,
        .vm_query = vm_query_op,
        .vm_create = vm_create_op,
        .vm_destroy = vm_destroy_op,
        .vm_map = vm_map_op,
        .vcpu_create = vcpu_create_op,
        .vcpu_get_regs = vcpu_get_regs_op,
        .vcpu_set_regs = vcpu_set_regs_op,
        .vcpu_run = vcpu_run_op,
        .vm_irqchip = vm_irqchip_op,
        .vm_set_irq = vm_set_irq_op,
        .vcpu_wait = vcpu_wait_op,
        .vm_wake = vm_wake_op,
        .vm_msi = vm_msi_op,
        .vcpu_mmio_write_info = vcpu_mmio_write_info_op,
    };

    const hal::BootInfo boot{
        .abi_version = hal::kAbiVersion,
        .word_bits = 64,
        .boot_cpu_id = 0,
        .page_size = kPageSize,
        .platform_blob = 0,
        .timer_freq_hz = 1000000000ULL, // 1 GHz ar.itc (enables lock-free vDSO clock)
        .user_vbase = kUserVirtBase,
        .user_vsize = kUserVirtSize,
        .mem_regions = g_mem_regions,
        .mem_region_count = 1,
        .modules = g_boot_modules,
        .module_count = mod_count,
        .cpu_count = g_cpu_count,
        .idle_ticks = true,
        .console_kind = abi::kConsole16550Mmio,
        .console_io_port = 0,
        .console_irq = g_uart_irq,
        .reserved_pad = 0,
        .console_phys = g_uart_base,
        .blk_mmio_phys = 0,
        .net_mmio_phys = 0,
        .blk_io_port = 0,
        .net_io_port = 0,
        .blk_irq = 0,
        .net_irq = 0,
        .arch_name = "ia64",
        .platform_name = "vpc",
        .call_frame = 16,
        .cmdline = fw_cmdline ? fw_cmdline :
#ifdef KRNL_CMDLINE
                   (KRNL_CMDLINE[0] ? KRNL_CMDLINE : nullptr),
#else
                   nullptr,
#endif
    };

    kern_main(ops, boot);
    halt();
}
