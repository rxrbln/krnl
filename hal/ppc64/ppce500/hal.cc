// PowerPC 64-bit Book-E HAL for Freescale/NXP e5500 & e6500 (ppce500 / QorIQ)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "hal/hal.h"
#include "hal/fdt.h"
#include "abi/endian.h"
#include "abi/platform.h"
#include "abi/ring.h"
#include "hw/uart16550.h"
#include "../../common/aspace_registry.h"
#include "../../common/boot_mods.h"
#include "../../common/fdt_platform.h"
#include "../../common/usercopy.h"

extern "C" {
extern char _kernel_end[];
extern char _trap_stack_top[];
extern char hal_booke_vectors[];

void hal_vec_mchk();
void hal_vec_dsi();
void hal_vec_isi();
void hal_vec_ext();
void hal_vec_align();
void hal_vec_prog();
void hal_vec_fpu();
void hal_vec_sc();
void hal_vec_dec();
void hal_vec_dtlb();
void hal_vec_itlb();
void hal_vec_debug();
void hal_vec_altivec();
[[noreturn]] void hal_enter_user_mode_asm(const void* frame);
}

namespace {

// Book-E 64-bit MSR bits (e5500 / e6500)
constexpr uint64_t kMsrCm  = 1ULL << 31; // 64-bit Computation Mode
constexpr uint64_t kMsrVec = 1ULL << 25; // AltiVec Enable (e6500)
constexpr uint64_t kMsrEe  = 1ULL << 15; // External Interrupt Enable
constexpr uint64_t kMsrPr  = 1ULL << 14; // Problem (User) State
constexpr uint64_t kMsrFp  = 1ULL << 13; // Floating-Point Available
constexpr uint64_t kMsrMe  = 1ULL << 12; // Machine Check Enable
constexpr uint64_t kMsrDe  = 1ULL << 9;  // Debug Interrupt Enable

// Book-E MMU MAS constants
constexpr uint32_t kMas0Tlb1    = 1u << 28;
constexpr uint32_t kMas1Valid   = 1u << 31;
constexpr uint32_t kMas1Iprot   = 1u << 30;
constexpr uint64_t kMas2WimgeM  = 0x04ULL; // Memory coherent (normal RAM)
constexpr uint64_t kMas2WimgeIG = 0x0AULL; // Cache-inhibited + Guarded (MMIO)
constexpr uint64_t kMas2WimgeI  = 0x08ULL; // Cache-inhibited (write-combining/DMA)
constexpr uint32_t kPermSr      = 1u << 0;
constexpr uint32_t kPermUr      = 1u << 1;
constexpr uint32_t kPermSw      = 1u << 2;
constexpr uint32_t kPermUw      = 1u << 3;
constexpr uint32_t kPermSx      = 1u << 4;
constexpr uint32_t kPermUx      = 1u << 5;

constexpr uintptr_t kUserVirtBase = 0x0000001000000000ULL; // 64 GiB
constexpr size_t    kUserVirtSize = 1024ULL * 1024 * 1024; // 1 GiB per-process user VA
constexpr uintptr_t kDevVirtBase  = kUserVirtBase + kUserVirtSize;
constexpr size_t    kDevVirtSize  = 16ULL * 1024 * 1024 * 1024; // 16 GiB device window
constexpr size_t    kTotalL2Slots = 17u; // 1 GiB user + 16 GiB device

// Default QEMU ppce500 CCSR & PCIe addresses (overridden from FDT when present)
uint64_t g_ccsr_base     = 0xFE0000000ULL;
uint64_t g_uart_base     = 0xFE0004500ULL;
uint32_t g_uart_irq      = 42u;
uint64_t g_mpic_base     = 0xFE0040000ULL;
uint64_t g_pci_cfg_base  = 0xFE0008000ULL;
uint64_t g_pci_mem_cpu   = 0xC00000000ULL;
uint64_t g_pci_mem_bus   = 0xE0000000ULL;
uint64_t g_pci_io_cpu    = 0xFE1000000ULL;
uint64_t g_guts_base     = 0xFE00E0000ULL;
uint64_t g_gpio_base     = 0xFE00FF000ULL;
uint64_t g_esdhc_base    = 0xFE002E000ULL;
uint32_t g_esdhc_irq     = 72u;
uint64_t g_timebase_hz   = 400'000'000ULL;
uint64_t g_ram_end       = 256ULL << 20;
bool     g_is_e6500      = false;

struct TrapFrame {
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
static_assert(sizeof(TrapFrame) == 320);

inline void write_tlb1(uint32_t esel, uint64_t va, uint64_t pa, uint32_t tsize, uint64_t wimge, uint32_t perms) {
    const uint32_t mas0 = kMas0Tlb1 | ((esel & 0x3Fu) << 16);
    const uint32_t mas1 = kMas1Valid | kMas1Iprot | ((tsize & 0xFu) << 8);
    const uint64_t mas2 = (va & ~0xFFFULL) | (wimge & 0x1FULL);
    const uint32_t mas3 = static_cast<uint32_t>(pa & 0xFFFFF000ULL) | (perms & 0x3Fu);
    const uint32_t mas7 = static_cast<uint32_t>(pa >> 32);
    asm volatile(
        "mtspr 624, %0\n"
        "mtspr 625, %1\n"
        "mtspr 626, %2\n"
        "mtspr 627, %3\n"
        "mtspr 944, %4\n"
        "isync\n"
        "tlbwe\n"
        "isync\n"
        :
        : "r"(mas0), "r"(mas1), "r"(mas2), "r"(mas3), "r"(mas7)
        : "memory");
}

inline void tlb0_invalidate_va(uint32_t pid, uint64_t va) {
    const uint32_t mas6 = (pid & 0xFFu) << 16;
    const uint64_t ea = va & ~0xFFFULL;
    asm volatile(
        "mtspr 630, %0\n"
        "isync\n"
        "tlbilx 3, 0, %1\n"
        "isync\n"
        :
        : "r"(mas6), "r"(ea)
        : "memory");
}

inline void tlb0_invalidate_pid(uint32_t pid) {
    const uint32_t mas6 = (pid & 0xFFu) << 16;
    asm volatile(
        "mtspr 630, %0\n"
        "isync\n"
        "tlbilx 1, 0, 0\n"
        "isync\n"
        :
        : "r"(mas6)
        : "memory");
}

inline uint8_t mmio_r8(uint64_t addr) { return *reinterpret_cast<const volatile uint8_t*>(static_cast<uintptr_t>(addr)); }
inline void mmio_w8(uint64_t addr, uint8_t v) { *reinterpret_cast<volatile uint8_t*>(static_cast<uintptr_t>(addr)) = v; }
inline uint32_t mmio_r32_be(uint64_t addr) { return *reinterpret_cast<const volatile uint32_t*>(static_cast<uintptr_t>(addr)); }
inline void mmio_w32_be(uint64_t addr, uint32_t v) { *reinterpret_cast<volatile uint32_t*>(static_cast<uintptr_t>(addr)) = v; }

// 16550 UART console
void uart_putc_raw(char c) {
    for (uint32_t i = 0; i < 100000u && !(mmio_r8(g_uart_base + hw::kUartLsr) & hw::kUartLsrThre); ++i) {}
    mmio_w8(g_uart_base + 0u, static_cast<uint8_t>(c));
}

void console_putc(char c) {
    if (c == '\n') uart_putc_raw('\r');
    uart_putc_raw(c);
}

void console_write(const char* str, size_t len) {
    for (size_t i = 0; i < len; ++i) console_putc(str[i]);
}

// Book-E 64-bit Timebase & Decrementer
uint64_t timer_now() {
    uint64_t tb;
    asm volatile("mfspr %0, 268" : "=r"(tb));
    return tb;
}

void timer_set_next(uint64_t deadline_ticks) {
    const uint64_t now = timer_now();
    uint64_t delta = (deadline_ticks > now) ? (deadline_ticks - now) : 1000u;
    if (delta > 0x7FFFFFFFULL) delta = 0x7FFFFFFFULL;
    if (delta < 100u) delta = 100u;
    const uint32_t d = static_cast<uint32_t>(delta);
    asm volatile(
        "mtspr 336, %1\n" // TSR: clear DIS
        "mtspr 22, %0\n"  // DEC
        "mfspr %%r11, 340\n" // TCR
        "oris %%r11, %%r11, 0x0400\n" // TCR.DIE = bit 26
        "mtspr 340, %%r11\n"
        "isync\n"
        :
        : "r"(d), "r"(0x08000000u)
        : "r11", "memory");
}

uint64_t rtc_read_epoch() { return 0; }

// MPIC (OpenPIC) at g_mpic_base
void mpic_init() {
    mmio_w32_be(g_mpic_base + 0x1020u, 0x20000000u); // GCR: Mixed Mode
    mmio_w32_be(g_mpic_base + 0x20080u, 0u);         // CPU0 CTPR = 0
}

bool irq_enable(hal::IrqId irq) {
    if (irq >= 256u) return false;
    const uint64_t vpr = g_mpic_base + 0x10000u + static_cast<uint64_t>(irq) * 0x20u;
    const uint64_t dr  = vpr + 0x10u;
    mmio_w32_be(dr, 1u); // route to CPU 0
    // Priority 8, vector = irq, unmasked (bit 31 = 0), active-low/level (bit 22 = 1)
    mmio_w32_be(vpr, (8u << 16) | (1u << 22) | (irq & 0xFFFFu));
    return true;
}

void irq_mask(uint32_t irq) {
    if (irq >= 256u) return;
    const uint64_t vpr = g_mpic_base + 0x10000u + static_cast<uint64_t>(irq) * 0x20u;
    mmio_w32_be(vpr, mmio_r32_be(vpr) | (1u << 31));
}

// Per-process 3-level software page table (L2[17] -> L1[512] -> L0[512] of 64-bit PTEs).
// PTE format: bits [63:12] = PA, bits [5:0] = hal::MapFlags, bit 8 = valid.
constexpr uint64_t kSwPteValid = 1ULL << 8;

struct AspaceRec {
    uint64_t* l2[kTotalL2Slots];
};
hal::AspaceRegistry<AspaceRec> g_aspaces;
hal::AspaceId g_current_aspace = hal::kInvalidAspace;
hal::AspaceId g_loaded_aspace  = hal::kInvalidAspace;

const hal::KernelCallbacks* g_callbacks = nullptr;
TrapFrame* g_current_task = nullptr;
hal::TaskContext* g_current_ctx = nullptr;
hal::MemRegion g_mem_regions[1];
hal::BootModule g_boot_modules[hal::kMaxBootModules];
hal::PlatformDevice g_platform_devs[8];
char g_cmdline[256]{};

uint64_t* zeroed_table() {
    const hal::PhysAddr pa = g_callbacks && g_callbacks->alloc_pt_page ? g_callbacks->alloc_pt_page() : 0;
    if (!pa) return nullptr;
    auto* t = reinterpret_cast<uint64_t*>(static_cast<uintptr_t>(pa));
    for (size_t i = 0; i < 512u; ++i) t[i] = 0;
    return t;
}

void free_table(uint64_t* t) {
    if (t && g_callbacks && g_callbacks->free_pt_page) {
        g_callbacks->free_pt_page(static_cast<hal::PhysAddr>(reinterpret_cast<uintptr_t>(t)));
    }
}

uint64_t* walk_pte(AspaceRec* r, hal::VirtAddr va, bool allocate) {
    if (!r || va < kUserVirtBase || va >= kDevVirtBase + kDevVirtSize) return nullptr;
    const uint64_t off = static_cast<uint64_t>(va - kUserVirtBase);
    const size_t l2i = static_cast<size_t>(off >> 30);
    const size_t l1i = static_cast<size_t>((off >> 21) & 0x1FFu);
    const size_t l0i = static_cast<size_t>((off >> 12) & 0x1FFu);
    if (l2i >= kTotalL2Slots) return nullptr;
    if (!r->l2[l2i]) {
        if (!allocate) return nullptr;
        r->l2[l2i] = zeroed_table();
        if (!r->l2[l2i]) return nullptr;
    }
    uint64_t* l1 = r->l2[l2i];
    if (!l1[l1i]) {
        if (!allocate) return nullptr;
        uint64_t* l0 = zeroed_table();
        if (!l0) return nullptr;
        l1[l1i] = reinterpret_cast<uint64_t>(l0);
    }
    auto* l0 = reinterpret_cast<uint64_t*>(static_cast<uintptr_t>(l1[l1i]));
    return &l0[l0i];
}

void register_callbacks(const hal::KernelCallbacks* callbacks) {
    g_callbacks = callbacks;
    g_aspaces.init(callbacks, [](hal::PhysAddr pa) { return static_cast<uintptr_t>(pa); }, 255u);
}

hal::AspaceId aspace_create() {
    const hal::AspaceId id = g_aspaces.alloc();
    if (id == hal::kInvalidAspace) return id;
    AspaceRec* r = g_aspaces.get(id);
    for (size_t i = 0; i < kTotalL2Slots; ++i) r->l2[i] = nullptr;
    tlb0_invalidate_pid(id);
    return id;
}

void aspace_destroy(hal::AspaceId aspace) {
    AspaceRec* r = g_aspaces.get(aspace);
    if (!r) return;
    for (size_t i = 0; i < kTotalL2Slots; ++i) {
        if (!r->l2[i]) continue;
        for (size_t j = 0; j < 512u; ++j) {
            if (r->l2[i][j]) free_table(reinterpret_cast<uint64_t*>(static_cast<uintptr_t>(r->l2[i][j])));
        }
        free_table(r->l2[i]);
        r->l2[i] = nullptr;
    }
    tlb0_invalidate_pid(aspace);
    if (g_loaded_aspace == aspace) g_loaded_aspace = hal::kInvalidAspace;
    g_aspaces.release(aspace);
}

bool aspace_map_page(hal::AspaceId aspace, hal::VirtAddr va, hal::PhysAddr pa, uint32_t flags) {
    if ((va & 0xFFF) != 0 || (pa & 0xFFF) != 0) return false;
    AspaceRec* r = g_aspaces.get(aspace);
    if (!r) return false;
    uint64_t* pte = walk_pte(r, va, flags != 0);
    if (!pte) return flags == 0;
    *pte = flags ? ((pa & ~0xFFFULL) | kSwPteValid | (flags & 0x7Fu)) : 0ULL;
    tlb0_invalidate_va(aspace, va);
    return true;
}

bool aspace_query_page(hal::AspaceId aspace, hal::VirtAddr va, hal::PhysAddr* out_pa, uint32_t* out_flags) {
    if ((va & 0xFFF) != 0) return false;
    AspaceRec* r = g_aspaces.get(aspace);
    const uint64_t* pte = walk_pte(r, va, false);
    if (!pte || !(*pte & kSwPteValid)) return false;
    if (out_pa) *out_pa = *pte & ~0xFFFULL;
    if (out_flags) *out_flags = static_cast<uint32_t>(*pte & 0x7Fu);
    return true;
}

void aspace_switch(hal::AspaceId aspace) {
    if (g_loaded_aspace == aspace) return;
    g_loaded_aspace = aspace;
    const uint32_t pid = (aspace != hal::kInvalidAspace) ? (aspace & 0xFFu) : 0u;
    asm volatile("mtspr 48, %0; isync" : : "r"(pid) : "memory");
}

bool tlb0_refill(uint64_t va, bool is_exec) {
    if (g_loaded_aspace == hal::kInvalidAspace) return false;
    AspaceRec* r = g_aspaces.get(g_loaded_aspace);
    const uint64_t* pte_ptr = walk_pte(r, static_cast<hal::VirtAddr>(va & ~0xFFFULL), false);
    if (!pte_ptr || !(*pte_ptr & kSwPteValid)) return false;
    const uint64_t pte = *pte_ptr;
    const uint32_t flags = static_cast<uint32_t>(pte & 0x7Fu);
    if ((flags & hal::kMapProtNone) != 0) return false;
    if (is_exec && !(flags & hal::kMapExec)) return false;

    const uint64_t pa = pte & ~0xFFFULL;
    uint32_t perms = kPermSr;
    if (flags & hal::kMapRead)  perms |= kPermUr;
    if (flags & hal::kMapWrite) perms |= kPermUw | kPermSw;
    if (flags & hal::kMapExec)  perms |= kPermUx | kPermSx;

    const uint64_t wimge = (flags & hal::kMapDevice)
        ? ((flags & hal::kMapWriteCombine) ? kMas2WimgeI : kMas2WimgeIG)
        : kMas2WimgeM;

    static uint32_t way = 0;
    const uint32_t mas0 = ((way++ & 3u) << 16); // TLB0 rotating 4-way ESEL
    const uint32_t mas1 = kMas1Valid | ((g_loaded_aspace & 0xFFu) << 16) | (1u << 8); // 4 KiB
    const uint64_t mas2 = (va & ~0xFFFULL) | wimge;
    const uint32_t mas3 = static_cast<uint32_t>(pa & 0xFFFFF000ULL) | perms;
    const uint32_t mas7 = static_cast<uint32_t>(pa >> 32);
    asm volatile(
        "mtspr 624, %0\n"
        "mtspr 625, %1\n"
        "mtspr 626, %2\n"
        "mtspr 627, %3\n"
        "mtspr 944, %4\n"
        "isync\n"
        "tlbwe\n"
        "isync\n"
        :
        : "r"(mas0), "r"(mas1), "r"(mas2), "r"(mas3), "r"(mas7)
        : "memory");
    return true;
}

void phys_write(hal::PhysAddr pa, const void* src, size_t len) {
    auto* d = reinterpret_cast<uint8_t*>(static_cast<uintptr_t>(pa));
    const auto* s = static_cast<const uint8_t*>(src);
    for (size_t i = 0; i < len; ++i) d[i] = s[i];
}

void phys_zero(hal::PhysAddr pa, size_t len) {
    auto* d = reinterpret_cast<uint8_t*>(static_cast<uintptr_t>(pa));
    for (size_t i = 0; i < len; ++i) d[i] = 0;
}

void icache_sync(hal::PhysAddr pa, size_t len) {
    const uintptr_t start = static_cast<uintptr_t>(pa) & ~uintptr_t{63};
    const uintptr_t end = static_cast<uintptr_t>(pa) + len;
    for (uintptr_t a = start; a < end; a += 64) asm volatile("dcbst 0, %0" : : "r"(a) : "memory");
    asm volatile("sync" ::: "memory");
    for (uintptr_t a = start; a < end; a += 64) asm volatile("icbi 0, %0" : : "r"(a) : "memory");
    asm volatile("sync; isync" ::: "memory");
}

bool translate_user(hal::VirtAddr va, bool write, hal::PhysAddr* out_pa) {
    if (va < kUserVirtBase || va >= kUserVirtBase + kUserVirtSize) return false;
    AspaceRec* r = g_aspaces.get(g_loaded_aspace);
    const uint64_t* pte = walk_pte(r, va & ~0xFFFULL, false);
    if (!pte || !(*pte & kSwPteValid)) return false;
    if ((*pte & (hal::kMapDevice | hal::kMapProtNone)) != 0) return false;
    if (write && !(*pte & hal::kMapWrite)) return false;
    *out_pa = (*pte & ~0xFFFULL) | (va & 0xFFFULL);
    return true;
}

bool copy_from_user(void* dst, hal::VirtAddr src_user, size_t len) {
    if (!hal::user_range_valid(src_user, len, kUserVirtBase, kUserVirtSize)) return false;
    auto* d = static_cast<uint8_t*>(dst);
    size_t done = 0;
    while (done < len) {
        hal::PhysAddr pa = 0;
        if (!translate_user(src_user + done, false, &pa)) return false;
        size_t chunk = 4096u - static_cast<size_t>((src_user + done) & 0xFFFu);
        if (chunk > len - done) chunk = len - done;
        const auto* s = reinterpret_cast<const uint8_t*>(static_cast<uintptr_t>(pa));
        for (size_t i = 0; i < chunk; ++i) d[done + i] = s[i];
        done += chunk;
    }
    return true;
}

bool copy_to_user(hal::VirtAddr dst_user, const void* src, size_t len) {
    if (!hal::user_range_valid(dst_user, len, kUserVirtBase, kUserVirtSize)) return false;
    const auto* s = static_cast<const uint8_t*>(src);
    size_t done = 0;
    while (done < len) {
        hal::PhysAddr pa = 0;
        if (!translate_user(dst_user + done, true, &pa)) return false;
        size_t chunk = 4096u - static_cast<size_t>((dst_user + done) & 0xFFFu);
        if (chunk > len - done) chunk = len - done;
        auto* d = reinterpret_cast<uint8_t*>(static_cast<uintptr_t>(pa));
        for (size_t i = 0; i < chunk; ++i) d[i] = s[done + i];
        done += chunk;
    }
    return true;
}

// FPU save/restore (64-bit FPR0..FPR31 + FPSCR)
alignas(16) const uint8_t g_zero_fpu[544]{};

void fpu_save(uint8_t* dst) {
    uint64_t msr;
    asm volatile("mfmsr %0; ori %0, %0, 0x2000; mtmsr %0; isync" : "=&r"(msr) :: "memory");
    asm volatile(
        "stfd 0,   0(%0)\n stfd 1,   8(%0)\n stfd 2,  16(%0)\n stfd 3,  24(%0)\n"
        "stfd 4,  32(%0)\n stfd 5,  40(%0)\n stfd 6,  48(%0)\n stfd 7,  56(%0)\n"
        "stfd 8,  64(%0)\n stfd 9,  72(%0)\n stfd 10, 80(%0)\n stfd 11, 88(%0)\n"
        "stfd 12, 96(%0)\n stfd 13,104(%0)\n stfd 14,112(%0)\n stfd 15,120(%0)\n"
        "stfd 16,128(%0)\n stfd 17,136(%0)\n stfd 18,144(%0)\n stfd 19,152(%0)\n"
        "stfd 20,160(%0)\n stfd 21,168(%0)\n stfd 22,176(%0)\n stfd 23,184(%0)\n"
        "stfd 24,192(%0)\n stfd 25,200(%0)\n stfd 26,208(%0)\n stfd 27,216(%0)\n"
        "stfd 28,224(%0)\n stfd 29,232(%0)\n stfd 30,240(%0)\n stfd 31,248(%0)\n"
        "mffs 0\n stfd 0, 256(%0)\n"
        : : "b"(dst) : "memory");
}

void fpu_restore(const uint8_t* src) {
    uint64_t msr;
    asm volatile("mfmsr %0; ori %0, %0, 0x2000; mtmsr %0; isync" : "=&r"(msr) :: "memory");
    asm volatile(
        "lfd 0, 256(%0)\n mtfsf 255, 0\n"
        "lfd 0,   0(%0)\n lfd 1,   8(%0)\n lfd 2,  16(%0)\n lfd 3,  24(%0)\n"
        "lfd 4,  32(%0)\n lfd 5,  40(%0)\n lfd 6,  48(%0)\n lfd 7,  56(%0)\n"
        "lfd 8,  64(%0)\n lfd 9,  72(%0)\n lfd 10, 80(%0)\n lfd 11, 88(%0)\n"
        "lfd 12, 96(%0)\n lfd 13,104(%0)\n lfd 14,112(%0)\n lfd 15,120(%0)\n"
        "lfd 16,128(%0)\n lfd 17,136(%0)\n lfd 18,144(%0)\n lfd 19,152(%0)\n"
        "lfd 20,160(%0)\n lfd 21,168(%0)\n lfd 22,176(%0)\n lfd 23,184(%0)\n"
        "lfd 24,192(%0)\n lfd 25,200(%0)\n lfd 26,208(%0)\n lfd 27,216(%0)\n"
        "lfd 28,224(%0)\n lfd 29,232(%0)\n lfd 30,240(%0)\n lfd 31,248(%0)\n"
        : : "b"(src) : "memory");
}

void task_init_context(hal::TaskContext* ctx, hal::VirtAddr entry, hal::VirtAddr user_sp, hal::Word arg0) {
    auto* f = reinterpret_cast<TrapFrame*>(ctx->storage);
    auto* bytes = reinterpret_cast<uint8_t*>(f);
    for (size_t i = 0; i < sizeof(TrapFrame); ++i) bytes[i] = 0;
    ctx->fpu_valid = 0;
    ctx->altivec.valid = 0;
    f->r[1] = user_sp;
    f->r[3] = arg0;
    f->r[12] = entry; // ELFv2 global entry convention
    f->srr0 = entry;
    f->srr1 = kMsrCm | kMsrEe | kMsrPr | kMsrFp | kMsrMe | (g_is_e6500 ? kMsrVec : 0ULL);
}

constexpr hal::RegDesc kCtxRegs[] = {
    {"pc",  static_cast<uint16_t>(__builtin_offsetof(TrapFrame, srr0)), 8, hal::RegRole::kPc},
    {"sp",  static_cast<uint16_t>(__builtin_offsetof(TrapFrame, r[1])), 8, hal::RegRole::kSp},
    {"lr",  static_cast<uint16_t>(__builtin_offsetof(TrapFrame, lr)),   8, hal::RegRole::kRa},
    {"msr", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, srr1)), 8, hal::RegRole::kStatus, 0},
    {"r3",  static_cast<uint16_t>(__builtin_offsetof(TrapFrame, r[3])), 8, hal::RegRole::kGp},
    {"r4",  static_cast<uint16_t>(__builtin_offsetof(TrapFrame, r[4])), 8, hal::RegRole::kGp},
    {"r5",  static_cast<uint16_t>(__builtin_offsetof(TrapFrame, r[5])), 8, hal::RegRole::kGp},
};
bool ctx_reg(const hal::TaskContext* ctx, uint32_t idx, hal::CtxReg& out) {
    return hal::ctx_reg_from_table(kCtxRegs, sizeof(kCtxRegs) / sizeof(kCtxRegs[0]), ctx, idx, out);
}
bool ctx_set_reg(hal::TaskContext* ctx, uint32_t idx, hal::Word value) {
    return hal::ctx_set_reg_from_table(kCtxRegs, sizeof(kCtxRegs) / sizeof(kCtxRegs[0]), ctx, idx, value);
}

hal::Word ctx_get_retval(const hal::TaskContext* ctx) { return reinterpret_cast<const TrapFrame*>(ctx)->r[3]; }
void ctx_set_retval(hal::TaskContext* ctx, hal::Word value) { reinterpret_cast<TrapFrame*>(ctx)->r[3] = value; }
void ctx_set_tls(hal::TaskContext* ctx, hal::Word tls) { reinterpret_cast<TrapFrame*>(ctx)->r[13] = tls; }
hal::Word ctx_get_tls(const hal::TaskContext* ctx) { return reinterpret_cast<const TrapFrame*>(ctx)->r[13]; }
void ctx_set_step(hal::TaskContext* ctx, bool on) {
    ctx->step = on;
    auto* f = reinterpret_cast<TrapFrame*>(ctx->storage);
    if (on) f->srr1 |= kMsrDe;
    else f->srr1 &= ~kMsrDe;
}
void task_grant_io(hal::TaskContext*) {}

void ctx_store(hal::TaskContext* ctx) {
    if (!ctx || g_current_ctx != ctx) return;
    fpu_save(ctx->fpu);
    ctx->fpu_valid = 1;
}

void ctx_load(const hal::TaskContext* ctx) {
    if (!ctx || g_current_ctx != ctx) return;
    fpu_restore(ctx->fpu_valid ? ctx->fpu : g_zero_fpu);
}

void task_set_current(hal::TaskContext* ctx, hal::AspaceId aspace) {
    const bool changed = g_current_ctx != ctx;
    if (changed) ctx_store(g_current_ctx);
    if (!ctx) {
        g_current_ctx = nullptr;
        g_current_task = nullptr;
        g_current_aspace = hal::kInvalidAspace;
        aspace_switch(hal::kInvalidAspace);
        return;
    }
    g_current_ctx = ctx;
    if (changed) ctx_load(ctx);
    g_current_task = reinterpret_cast<TrapFrame*>(ctx->storage);
    g_current_aspace = aspace;
    aspace_switch(aspace);
}

[[noreturn]] void task_run_current() {
    aspace_switch(g_current_aspace);
    alignas(16) TrapFrame frame = *g_current_task;
    hal_enter_user_mode_asm(&frame);
}

// Freescale MPC85xx/QorIQ indirect PCIe config space (CFG_ADDR +0x00, CFG_DATA +0x04)
uint32_t pci_read32(uint8_t bus, uint8_t slot, uint8_t func, uint16_t offset) {
    if (!g_pci_cfg_base || offset >= 0x100u) return 0xFFFFFFFFu;
    const uint32_t addr = 0x80000000u | (static_cast<uint32_t>(bus) << 16) |
                          (static_cast<uint32_t>(slot) << 11) | (static_cast<uint32_t>(func) << 8) |
                          (offset & 0xFCu);
    mmio_w32_be(g_pci_cfg_base + 0x00u, addr);
    asm volatile("sync" ::: "memory");
    return abi::le32_to_cpu(mmio_r32_be(g_pci_cfg_base + 0x04u));
}

void pci_write32(uint8_t bus, uint8_t slot, uint8_t func, uint16_t offset, uint32_t val) {
    if (!g_pci_cfg_base || offset >= 0x100u) return;
    const uint32_t addr = 0x80000000u | (static_cast<uint32_t>(bus) << 16) |
                          (static_cast<uint32_t>(slot) << 11) | (static_cast<uint32_t>(func) << 8) |
                          (offset & 0xFCu);
    mmio_w32_be(g_pci_cfg_base + 0x00u, addr);
    asm volatile("sync" ::: "memory");
    mmio_w32_be(g_pci_cfg_base + 0x04u, abi::cpu_to_le32(val));
    asm volatile("sync" ::: "memory");
}

hal::CpuId current_cpu_id() { return 0; }
const char* cpu_start(hal::CpuId, void (*)(hal::CpuId)) { return "single CPU"; }
void ipi_send(hal::CpuId) {}
[[noreturn]] void halt() { for (;;) asm volatile("nop"); }

[[noreturn]] void cpu_idle() {
    asm volatile("wrteei 1; isync" ::: "memory");
    for (;;) asm volatile("nop");
}

void wait_for_interrupt() {
    asm volatile("wrteei 1; isync; nop; wrteei 0; isync" ::: "memory");
}

[[noreturn]] void reboot() {
    mmio_w32_be(g_guts_base + 0xB0u, 0x00000002u); // GUTS RSTCR: HRESET_REQ
    halt();
}

[[noreturn]] void shutdown() {
    mmio_w32_be(g_gpio_base + 0x00u, 1u << 31); // GPIO0 output
    mmio_w32_be(g_gpio_base + 0x08u, 1u << 31); // trigger gpio-poweroff
    halt();
}

void install_booke_vectors() {
    // Enable 64-bit interrupt computation mode (EPCR.ICM = bit 38 = 1<<25 = 0x02000000, SPR 307).
    uint32_t epcr = 0;
    asm volatile("mfspr %0, 307" : "=r"(epcr));
    epcr |= 0x02000000u; // EPCR_ICM
    asm volatile("mtspr 307, %0; isync" : : "r"(epcr) : "memory");

    const uint64_t base = reinterpret_cast<uint64_t>(hal_booke_vectors);
    auto off = [base](void (*fn)()) { return static_cast<uint32_t>(reinterpret_cast<uint64_t>(fn) - base); };
    asm volatile("mtspr 63, %0" : : "r"(base)); // IVPR
    asm volatile("mtspr 401, %0" : : "r"(off(hal_vec_mchk)));
    asm volatile("mtspr 402, %0" : : "r"(off(hal_vec_dsi)));
    asm volatile("mtspr 403, %0" : : "r"(off(hal_vec_isi)));
    asm volatile("mtspr 404, %0" : : "r"(off(hal_vec_ext)));
    asm volatile("mtspr 405, %0" : : "r"(off(hal_vec_align)));
    asm volatile("mtspr 406, %0" : : "r"(off(hal_vec_prog)));
    asm volatile("mtspr 407, %0" : : "r"(off(hal_vec_fpu)));
    asm volatile("mtspr 408, %0" : : "r"(off(hal_vec_sc)));
    asm volatile("mtspr 410, %0" : : "r"(off(hal_vec_dec)));
    asm volatile("mtspr 413, %0" : : "r"(off(hal_vec_dtlb)));
    asm volatile("mtspr 414, %0" : : "r"(off(hal_vec_itlb)));
    asm volatile("mtspr 415, %0" : : "r"(off(hal_vec_debug)));
    if (g_is_e6500) asm volatile("mtspr 528, %0" : : "r"(off(hal_vec_altivec)));
    asm volatile("isync" ::: "memory");
}

} // namespace

extern "C" void hal_trap_handler(TrapFrame* frame) {
    const bool from_user = (frame->srr1 & kMsrPr) != 0;
    if (from_user && g_current_task) *g_current_task = *frame;
    TrapFrame* caller = from_user ? g_current_task : nullptr;

    if (frame->vector == 0x0A00) { // Book-E Decrementer (IVOR10)
        asm volatile("mtspr 336, %0" : : "r"(0x08000000u) : "memory"); // clear TSR.DIS
        if (g_callbacks && g_callbacks->on_timer_tick) g_callbacks->on_timer_tick();
        if (from_user && g_current_task) *frame = *g_current_task;
        return;
    }

    if (frame->vector == 0x0400) { // External Input (MPIC, IVOR4)
        const uint32_t irq = mmio_r32_be(g_mpic_base + 0x200A0u) & 0xFFFFu; // IACK
        if (irq != 0xFFFFu) {
            irq_mask(irq);
            mmio_w32_be(g_mpic_base + 0x200B0u, 0u); // EOI
            if (g_callbacks && g_callbacks->on_irq) g_callbacks->on_irq(irq);
        }
        if (from_user && g_current_task) *frame = *g_current_task;
        return;
    }

    if (frame->vector == 0x0800) { // System Call (IVOR8)
        if (g_callbacks && g_callbacks->on_syscall) {
            const intptr_t res = g_callbacks->on_syscall(frame->r[0], frame->r[3], frame->r[4], frame->r[5]);
            if (caller && g_current_task == caller) caller->r[3] = static_cast<uint64_t>(res);
            else if (!caller) frame->r[3] = static_cast<uint64_t>(res);
        }
        if (from_user && g_current_task) *frame = *g_current_task;
        return;
    }

    if (frame->vector == 0x0D00 || frame->vector == 0x0E00) { // DTLB / ITLB miss
        uint64_t addr = frame->srr0;
        if (frame->vector == 0x0D00) asm volatile("mfspr %0, 61" : "=r"(addr)); // DEAR
        if (tlb0_refill(addr, frame->vector == 0x0E00)) return;
        if (from_user && g_callbacks && g_callbacks->on_user_fault) {
            g_callbacks->on_user_fault(frame->vector, frame->srr0, addr);
            if (g_current_task) {
                *frame = *g_current_task;
                return;
            }
        }
        halt();
    }

    if (!from_user) halt();

    if (frame->vector == 0x0F00 || frame->vector == 0x0600) { // Debug / Program trap
        const bool step = frame->vector == 0x0F00;
        if (caller && g_callbacks &&
            g_callbacks->on_debug_trap(step ? hal::DebugTrap::kStep : hal::DebugTrap::kBreakpoint)) {
            *frame = *g_current_task;
            return;
        }
    }

    uint64_t dear = frame->srr0;
    if (frame->vector == 0x0200) asm volatile("mfspr %0, 61" : "=r"(dear)); // DEAR for DSI
    if (g_callbacks && g_callbacks->on_user_fault) {
        g_callbacks->on_user_fault(frame->vector, frame->srr0, dear);
        if (g_current_task) {
            *frame = *g_current_task;
            return;
        }
    }
    halt();
}

extern "C" [[noreturn]] void hal_main(uintptr_t dtb_pa, uint64_t /*ima_size*/) {
    uint32_t pvr = 0;
    asm volatile("mfspr %0, 287" : "=r"(pvr));
    g_is_e6500 = ((pvr >> 16) == 0x8040u);

    const uint64_t trap_sp = reinterpret_cast<uint64_t>(_trap_stack_top);
    asm volatile("mtsprg 2, %0" : : "r"(trap_sp));
    install_booke_vectors();

    // Parse FDT while still inside the firmware's IMA mapping.
    size_t fdt_dev_count = 0;
    if (dtb_pa) {
        hal::fdt::FdtView fdt;
        if (hal::fdt::FdtView::parse(dtb_pa, fdt)) {
            hal::fdt::copy_bootargs(fdt, g_cmdline, sizeof(g_cmdline));
            (void)hal::fdt::find_memory(fdt, 0, 64ULL << 20, g_ram_end);
            hal::fdt::DiscoveredUart uart{};
            if (hal::fdt::discover_stdout_uart(fdt, uart) && uart.base) {
                g_uart_base = uart.base;
                if (uart.irq) g_uart_irq = uart.irq;
            }
            hal::fdt::DiscoveredIntc intc{};
            if (hal::fdt::discover_intc(fdt, intc) && intc.kind == hal::fdt::IntcKind::kMpic && intc.base0) {
                g_mpic_base = intc.base0;
            }
            (void)hal::fdt::discover_platform_devices(fdt, g_platform_devs, 8u, fdt_dev_count);
            fdt.walk([&](const hal::fdt::Node& n) {
                uint64_t addr = 0, size = 0;
                if (n.has_compatible("fsl,mpc8544-immr") || (n.device_type && hal::fdt::detail::str_eq(n.device_type, "soc"))) {
                    uint64_t c = 0, p = 0, s = 0;
                    if (n.get_range(0, c, p, s) && p != 0) g_ccsr_base = p;
                } else if (n.device_type && hal::fdt::detail::str_eq(n.device_type, "cpu")) {
                    g_timebase_hz = n.prop_u32("timebase-frequency", static_cast<uint32_t>(g_timebase_hz));
                } else if (n.has_compatible("fsl,mpc8540-pci") && n.get_reg_phys(0, addr, size)) {
                    g_pci_cfg_base = addr;
                } else if (n.has_compatible("fsl,mpc8544-guts") && n.get_reg_phys(0, addr, size)) {
                    g_guts_base = addr;
                } else if (n.has_compatible("fsl,qoriq-gpio") && n.get_reg_phys(0, addr, size)) {
                    g_gpio_base = addr;
                }
            });
        }
    }

    // Set up TLB1 permanent supervisor mappings:
    //   TLB1[0..3]: identity-mapped RAM (up to 1 GiB in 256 MiB pages, TSIZE=9)
    //   TLB1[4]:    CCSRBAR (16 MiB, TSIZE=7, I|G)
    //   TLB1[5]:    PCI I/O (16 MiB, TSIZE=7, I|G)
    //   TLB1[6]:    PCI MMIO (256 MiB, TSIZE=9, I|G)
    if (g_ram_end > (1ULL << 30)) g_ram_end = 1ULL << 30;
    const uint32_t ram_blocks = static_cast<uint32_t>((g_ram_end + (256ULL << 20) - 1u) >> 28);
    for (uint32_t i = 0; i < ram_blocks && i < 4u; ++i) {
        write_tlb1(i, static_cast<uint64_t>(i) << 28, static_cast<uint64_t>(i) << 28,
                   9u, kMas2WimgeM, kPermSr | kPermSw | kPermSx);
    }
    write_tlb1(4u, g_ccsr_base & ~0xFFFFFFULL, g_ccsr_base & ~0xFFFFFFULL, 7u, kMas2WimgeIG, kPermSr | kPermSw);
    write_tlb1(5u, g_pci_io_cpu & ~0xFFFFFFULL, g_pci_io_cpu & ~0xFFFFFFULL, 7u, kMas2WimgeIG, kPermSr | kPermSw);
    write_tlb1(6u, g_pci_mem_cpu & ~0xFFFFFFFULL, g_pci_mem_cpu & ~0xFFFFFFFULL, 9u, kMas2WimgeIG, kPermSr | kPermSw);
    asm volatile("mtspr 48, %0; isync" : : "r"(0u) : "memory"); // PID0 = 0

    mpic_init();

    const uint64_t kern_end = (reinterpret_cast<uint64_t>(_kernel_end) + 0xFFFFFu) & ~0xFFFFFULL;
    const uint64_t usable_base = (kern_end > 0x02000000ULL) ? kern_end : 0x02000000ULL;
    const uint64_t usable_end = (g_ram_end > usable_base + (16ULL << 20)) ? (g_ram_end - (4ULL << 20)) : g_ram_end;
    g_mem_regions[0] = hal::MemRegion{
        .base = usable_base,
        .size = usable_end - usable_base,
        .kind = hal::kMemUsable,
        .reserved = 0,
    };

    if (fdt_dev_count == 0) {
        g_platform_devs[0] = {.phys = g_esdhc_base, .size = 0x1000u, .irq = g_esdhc_irq, .kind = abi::kPlatformSdhci};
        fdt_dev_count = 1u;
    }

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

    const hal::BootInfo boot{
        .abi_version = hal::kAbiVersion,
        .word_bits = 64,
        .boot_cpu_id = 0,
        .page_size = 4096,
        .platform_blob = static_cast<hal::PhysAddr>(dtb_pa),
        .timer_freq_hz = g_timebase_hz,
        .user_vbase = kUserVirtBase,
        .user_vsize = kUserVirtSize,
        .mem_regions = g_mem_regions,
        .mem_region_count = 1,
        .modules = g_boot_modules,
        .module_count = mod_count,
        .cpu_count = 1,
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
        .arch_name = "ppc64",
        .platform_name = g_is_e6500 ? "ppce500-e6500" : "ppce500-e5500",
        .dev_vbase = kDevVirtBase,
        .dev_vsize = kDevVirtSize,
        .pci_io_phys = g_pci_io_cpu,
        .pci_mem_phys = g_pci_mem_cpu - g_pci_mem_bus,
        .call_frame = 32,
        .cmdline = g_cmdline,
        .platform_devices = g_platform_devs,
        .platform_device_count = static_cast<uint32_t>(fdt_dev_count),
    };

    kern_main(ops, boot);
}
