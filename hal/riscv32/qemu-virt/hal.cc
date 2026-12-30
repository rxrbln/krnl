// RISC-V 32-bit (Sv32) HAL for QEMU virt (OpenSBI, PLIC, 16550 UART, Goldfish RTC, SMP)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "abi/endian.h"
#include "abi/platform.h"
#include "abi/ring.h"
#include "abi/vdso.h"
#include "hal/fdt.h"
#include "hal/hal.h"
#include "hw/uart16550.h"
#include "../../common/aspace_registry.h"
#include "../../common/boot_mods.h"
#include "../../common/cmdline.h"
#include "../../common/usercopy.h"
#include "../../common/fdt_cpus.h"
#include "../../common/fdt_platform.h"
#include "../../common/goldfish_rtc.h"
#include "../../common/percpu.h"
#include <stddef.h>
#include <stdint.h>

extern "C" {
extern char _kernel_phys_start[];
extern char _kernel_end[];
extern uint32_t boot_l1[]; // of start.S, at its physical address
extern uint32_t hal_secondary_start_pa;
void hal_trap_entry();
[[noreturn]] void hal_enter_user_mode_asm(void* trap_frame, uintptr_t trap_stack_top);
}

namespace {

constexpr uint32_t kPageSize = 4096u;
constexpr uint32_t kMegaPage = 4u << 20;
constexpr uint32_t kRamWindow = 384u << 20; // of the direct map

// Sv32 kernel virtual address layout:
//   0x00000000..0xBFFFFFFF: user space (L1[0..767], 3 GiB)
//   0xC0000000..0xD7FFFFFF: direct-mapped RAM (PA 0x80000000..0x97FFFFFF, 384 MiB)
//   0xD8000000..0xDFBFFFFF: dynamic MMIO window (e.g. PCIe ECAM, 124 MiB)
//   0xDFC00000..0xDFFFFFFF: two pages for each CPU, which show other RAM a page at a time
//   0xE0000000..0xFFFFFFFF: direct-mapped low MMIO (PA 0x00000000..0x1FFFFFFF, 512 MiB)
constexpr uint32_t kRamPhysBase = 0x80000000u;
constexpr uint32_t kRamVirtBase = 0xC0000000u;
constexpr uint32_t kKernelOff = kRamVirtBase - kRamPhysBase; // 0x40000000
constexpr uint32_t kDynMmioBase = 0xD8000000u;
constexpr uint32_t kWindowVirt = 0xDFC00000u;
constexpr uint32_t kLowMmioVirt = 0xE0000000u;
constexpr uint32_t kLowMmioLimit = 0x20000000u;

constexpr uint32_t kPteV = 1u << 0;
constexpr uint32_t kPteR = 1u << 1;
constexpr uint32_t kPteW = 1u << 2;
constexpr uint32_t kPteX = 1u << 3;
constexpr uint32_t kPteU = 1u << 4;
constexpr uint32_t kPteG = 1u << 5;
constexpr uint32_t kPteA = 1u << 6;
constexpr uint32_t kPteD = 1u << 7;

constexpr uint32_t kSstatusSpie = 1u << 5;
constexpr uint32_t kSstatusFsInitial = 1u << 13;
constexpr uint32_t kSstatusFsClean = 2u << 13;
constexpr uint32_t kSstatusFsDirty = 3u << 13;
constexpr uint32_t kSieSsie = 1u << 1;
constexpr uint32_t kSieStie = 1u << 5;
constexpr uint32_t kSieSeie = 1u << 9;

constexpr uint32_t kScauseSSoft = 0x80000001u;
constexpr uint32_t kScauseSTimer = 0x80000005u;
constexpr uint32_t kScauseSExt = 0x80000009u;
constexpr uint32_t kScauseUmodeEcall = 8u;

struct TrapFrame {
    uint32_t ra, sp, gp, tp;
    uint32_t t0, t1, t2;
    uint32_t s0, s1;
    uint32_t a0, a1, a2, a3, a4, a5, a6, a7;
    uint32_t s2, s3, s4, s5, s6, s7, s8, s9, s10, s11;
    uint32_t t3, t4, t5, t6;
    uint32_t sepc;
    uint32_t sstatus;
    uint32_t scause;
    uint32_t stval;
    uint32_t pad;
};
static_assert(sizeof(TrapFrame) == 144);
static_assert(sizeof(TrapFrame) <= sizeof(hal::TaskContext::storage));

constexpr hal::RegDesc kRegs[] = {
    {"pc", offsetof(TrapFrame, sepc), 4, hal::RegRole::kPc},
    {"ra", offsetof(TrapFrame, ra), 4, hal::RegRole::kRa},
    {"sp", offsetof(TrapFrame, sp), 4, hal::RegRole::kSp},
    {"gp", offsetof(TrapFrame, gp), 4, hal::RegRole::kGp},
    {"tp", offsetof(TrapFrame, tp), 4, hal::RegRole::kGp},
    {"t0", offsetof(TrapFrame, t0), 4, hal::RegRole::kGp},
    {"t1", offsetof(TrapFrame, t1), 4, hal::RegRole::kGp},
    {"t2", offsetof(TrapFrame, t2), 4, hal::RegRole::kGp},
    {"s0", offsetof(TrapFrame, s0), 4, hal::RegRole::kFp},
    {"s1", offsetof(TrapFrame, s1), 4, hal::RegRole::kGp},
    {"a0", offsetof(TrapFrame, a0), 4, hal::RegRole::kGp},
    {"a1", offsetof(TrapFrame, a1), 4, hal::RegRole::kGp},
    {"a2", offsetof(TrapFrame, a2), 4, hal::RegRole::kGp},
    {"a3", offsetof(TrapFrame, a3), 4, hal::RegRole::kGp},
    {"a4", offsetof(TrapFrame, a4), 4, hal::RegRole::kGp},
    {"a5", offsetof(TrapFrame, a5), 4, hal::RegRole::kGp},
    {"a6", offsetof(TrapFrame, a6), 4, hal::RegRole::kGp},
    {"a7", offsetof(TrapFrame, a7), 4, hal::RegRole::kGp},
    {"s2", offsetof(TrapFrame, s2), 4, hal::RegRole::kGp},
    {"s3", offsetof(TrapFrame, s3), 4, hal::RegRole::kGp},
    {"s4", offsetof(TrapFrame, s4), 4, hal::RegRole::kGp},
    {"s5", offsetof(TrapFrame, s5), 4, hal::RegRole::kGp},
    {"s6", offsetof(TrapFrame, s6), 4, hal::RegRole::kGp},
    {"s7", offsetof(TrapFrame, s7), 4, hal::RegRole::kGp},
    {"s8", offsetof(TrapFrame, s8), 4, hal::RegRole::kGp},
    {"s9", offsetof(TrapFrame, s9), 4, hal::RegRole::kGp},
    {"s10", offsetof(TrapFrame, s10), 4, hal::RegRole::kGp},
    {"s11", offsetof(TrapFrame, s11), 4, hal::RegRole::kGp},
    {"t3", offsetof(TrapFrame, t3), 4, hal::RegRole::kGp},
    {"t4", offsetof(TrapFrame, t4), 4, hal::RegRole::kGp},
    {"t5", offsetof(TrapFrame, t5), 4, hal::RegRole::kGp},
    {"t6", offsetof(TrapFrame, t6), 4, hal::RegRole::kGp},
    {"sstatus", offsetof(TrapFrame, sstatus), 4, hal::RegRole::kStatus, 0},
};

constexpr uint32_t kMaxCpus = 16u;

struct Cpu {
    uintptr_t stack_top; // first field: loaded by _secondary_hi
    uint32_t id;
    uint32_t hart_id;
    TrapFrame* task;
    hal::TaskContext* ctx; // whose floating-point registers are loaded
    void (*entry)(hal::CpuId);
    uint32_t cur_aspace;
    alignas(16) uint8_t stack[16384];
};

Cpu g_cpu[kMaxCpus]{};
uint32_t g_cpu_count = 1u;
const hal::KernelCallbacks* g_callbacks = nullptr;
hal::MemMap g_mem{kRamPhysBase + kRamWindow, kKernelOff};
hal::BootModule g_boot_modules[hal::kMaxBootModules];
hal::PlatformDevice g_fdt_devs[24]{};
size_t g_fdt_dev_count = 0;
hal::fdt::DiscoveredSimpleFb g_fdt_fb{};
hal::fdt::FdtView g_pci_tree{}; // with the generic PCI host

alignas(4096) uint32_t g_kern_l1[1024]{};
alignas(4096) uint32_t g_window_l0[1024]{};
uint32_t g_kernel_satp = 0;

struct AspaceRec {
    uint32_t* l1;
    hal::PhysAddr l1_pa;
};
hal::AspaceRegistry<AspaceRec> g_aspaces;

struct HwConfig {
    uint32_t ram_base = kRamPhysBase;
    uint64_t ram_end = kRamPhysBase + (128u << 20);
    uint64_t timer_hz = 10'000'000ULL;
    uint32_t uart_base = 0x10000000u;
    uint32_t uart_irq = 10u;
    uint32_t uart_shift = 0u;
    uint32_t uart_width = 1u;
    uint32_t plic_base = 0x0C000000u;
    uint32_t plic_irqs = 96u;
    uint32_t plic_context = 1u;
    uint32_t rtc_base = 0x00101000u;
    uint32_t virtio_base = 0u;
    uint32_t ecam_base = 0u;
    uint32_t ecam_buses = 0u;
    uintptr_t ecam_virt = 0u;
} g_hw{};

uint32_t virt_to_phys(const void* va) {
    return static_cast<uint32_t>(reinterpret_cast<uintptr_t>(va) - kKernelOff);
}

uint32_t sv32_pte(uint64_t pa, uint32_t flags) { // physical addresses have 34 bits
    return (static_cast<uint32_t>(pa >> 12) << 10) | flags;
}

uint32_t sv32_satp(uint32_t l1_pa) {
    return 0x80000000u | (l1_pa >> 12);
}

inline Cpu& this_cpu() {
    Cpu* p;
    asm volatile("mv %0, tp" : "=r"(p));
    return *p;
}

// A page beyond the direct map, until this CPU's next call: page 0 is for the HAL's own copies, 1 for the kernel.
void* window(uint64_t pa, uint32_t page) {
    const uint32_t i = this_cpu().id * 2u + page, pte = sv32_pte(pa, kPteV | kPteR | kPteW | kPteA | kPteD);
    const uintptr_t va = kWindowVirt + i * kPageSize;
    if (g_window_l0[i] != pte) {
        g_window_l0[i] = pte;
        asm volatile("sfence.vma %0, zero" :: "r"(va) : "memory");
    }
    return reinterpret_cast<void*>(va + static_cast<uint32_t>(pa) % kPageSize);
}

uintptr_t phys_ptr(uint64_t pa) {
    if (pa < kLowMmioLimit) return static_cast<uintptr_t>(kLowMmioVirt + pa);
    if (pa >= kRamPhysBase + kRamWindow) return reinterpret_cast<uintptr_t>(window(pa, 0));
    return static_cast<uintptr_t>(pa >= kRamPhysBase ? pa + kKernelOff : pa);
}

void init_cpu_record(Cpu& c, uint32_t id, uint32_t hart_id) {
    c.id = id;
    c.hart_id = hart_id;
    c.task = nullptr;
    c.entry = nullptr;
    c.cur_aspace = 0;
    const uintptr_t top = reinterpret_cast<uintptr_t>(c.stack + sizeof(c.stack)) - 16u;
    *reinterpret_cast<Cpu**>(top) = &c;
    c.stack_top = top;
}

struct SbiRet {
    int32_t error;
    int32_t value;
};

SbiRet sbi_call(uint32_t eid, uint32_t fid, uint32_t a0 = 0, uint32_t a1 = 0,
                uint32_t a2 = 0, uint32_t a3 = 0) {
    register uint32_t r0 asm("a0") = a0;
    register uint32_t r1 asm("a1") = a1;
    register uint32_t r2 asm("a2") = a2;
    register uint32_t r3 asm("a3") = a3;
    register uint32_t r6 asm("a6") = fid;
    register uint32_t r7 asm("a7") = eid;
    asm volatile("ecall"
                 : "+r"(r0), "+r"(r1)
                 : "r"(r2), "r"(r3), "r"(r6), "r"(r7)
                 : "memory");
    return {static_cast<int32_t>(r0), static_cast<int32_t>(r1)};
}

// 16550 UART console

uint32_t uart_read(uint32_t reg) {
    const uintptr_t at = phys_ptr(g_hw.uart_base + (reg << g_hw.uart_shift));
    return g_hw.uart_width == 4u ? *reinterpret_cast<volatile uint32_t*>(at)
                                 : *reinterpret_cast<volatile uint8_t*>(at);
}

void uart_write(uint32_t reg, uint8_t val) {
    const uintptr_t at = phys_ptr(g_hw.uart_base + (reg << g_hw.uart_shift));
    if (g_hw.uart_width == 4u) *reinterpret_cast<volatile uint32_t*>(at) = val;
    else *reinterpret_cast<volatile uint8_t*>(at) = val;
}

void console_putc(char c) {
    if (c == '\n') console_putc('\r');
    for (uint32_t i = 0; i < 1000000u && (uart_read(hw::kUartLsr) & hw::kUartLsrThre) == 0; ++i) {}
    uart_write(hw::kUartThr, static_cast<uint8_t>(c));
}

void console_write(const char* s, size_t n) {
    for (size_t i = 0; i < n; ++i) console_putc(s[i]);
}

// 64-bit monotonic timer via rdtimeh/rdtime
uint64_t rdtime64() {
    uint32_t hi1 = 0, lo = 0, hi2 = 0;
    do {
        asm volatile("rdtimeh %0" : "=r"(hi1));
        asm volatile("rdtime  %0" : "=r"(lo));
        asm volatile("rdtimeh %0" : "=r"(hi2));
    } while (hi1 != hi2);
    return (uint64_t{hi1} << 32) | lo;
}

uint64_t timer_now() { return rdtime64(); }

void timer_set_next(uint64_t deadline_ticks) {
    // SBI TIME extension (EID 0x54494D45, FID 0): on RV32, a0 = lo, a1 = hi.
    sbi_call(0x54494D45u, 0u, static_cast<uint32_t>(deadline_ticks), static_cast<uint32_t>(deadline_ticks >> 32));
    asm volatile("csrs sie, %0" :: "r"(kSieStie));
}

uint64_t rtc_read_epoch() {
    return g_hw.rtc_base ? hal::goldfish_unix_secs(phys_ptr(g_hw.rtc_base)) : 0;
}

void rtc_set(uint64_t secs) {
    if (g_hw.rtc_base) hal::goldfish_set_unix_secs(phys_ptr(g_hw.rtc_base), secs);
}

// PLIC helpers
uintptr_t plic_enable_word(uint32_t irq) {
    return phys_ptr(g_hw.plic_base + 0x2000u + g_hw.plic_context * 0x80u + (irq / 32u) * 4u);
}
uintptr_t plic_context_regs() {
    return phys_ptr(g_hw.plic_base + 0x200000u + g_hw.plic_context * 0x1000u);
}

bool irq_enable(hal::IrqId irq) {
    if (irq == 0 || irq > g_hw.plic_irqs) return false;
    *reinterpret_cast<volatile uint32_t*>(phys_ptr(g_hw.plic_base + irq * 4u)) = 1u;
    *reinterpret_cast<volatile uint32_t*>(plic_enable_word(irq)) |= (1u << (irq % 32u));
    *reinterpret_cast<volatile uint32_t*>(plic_context_regs()) = 0u;
    asm volatile("csrs sie, %0" :: "r"(kSieSeie));
    return true;
}

void register_callbacks(const hal::KernelCallbacks* cb) {
    g_callbacks = cb;
    g_aspaces.init(cb, phys_ptr, 0u);
}

// Sv32 MMU
void init_mmu() {
    for (uint32_t i = 0; i < 1024u; ++i) g_kern_l1[i] = 0u;
    // Direct-map up to 384 MiB RAM (PA 0x80000000..0x97FFFFFF -> VA 0xC0000000..0xD7FFFFFF)
    const uint64_t ram_size = g_hw.ram_end - g_hw.ram_base;
    const uint32_t nram = (ram_size < kRamWindow ? static_cast<uint32_t>(ram_size) + kMegaPage - 1u : kRamWindow) / kMegaPage;
    for (uint32_t i = 0; i < nram; ++i) {
        g_kern_l1[768u + i] = sv32_pte(kRamPhysBase + i * kMegaPage, kPteV | kPteR | kPteW | kPteX | kPteG | kPteA | kPteD);
    }
    // Direct-map low 512 MiB MMIO (PA 0x00000000..0x1FFFFFFF -> VA 0xE0000000..0xFFFFFFFF)
    for (uint32_t i = 0; i < 128u; ++i) {
        g_kern_l1[896u + i] = sv32_pte(i * kMegaPage, kPteV | kPteR | kPteW | kPteG | kPteA | kPteD);
    }
    g_kern_l1[kWindowVirt / kMegaPage] = sv32_pte(virt_to_phys(g_window_l0), kPteV);
    // Map PCIe ECAM into dynamic MMIO window (0xD8000000..) if discovered.
    if (g_hw.ecam_base != 0u && g_hw.ecam_buses != 0u) {
        const uint32_t ecam_bytes = g_hw.ecam_buses << 20;
        const uint32_t nm = (ecam_bytes + kMegaPage - 1u) / kMegaPage;
        const uint32_t cap = nm < 31u ? nm : 31u;
        for (uint32_t i = 0; i < cap; ++i) {
            g_kern_l1[864u + i] = sv32_pte((g_hw.ecam_base & ~(kMegaPage - 1u)) + i * kMegaPage,
                                           kPteV | kPteR | kPteW | kPteG | kPteA | kPteD);
        }
        g_hw.ecam_virt = kDynMmioBase + (g_hw.ecam_base & (kMegaPage - 1u));
    }
    g_kernel_satp = sv32_satp(virt_to_phys(g_kern_l1));
    asm volatile("sfence.vma\ncsrw satp, %0\nsfence.vma" :: "r"(g_kernel_satp) : "memory");
}

hal::AspaceId aspace_create() {
    if (!g_callbacks || !g_callbacks->alloc_pt_page) return hal::kInvalidAspace;
    const hal::PhysAddr l1_pa = g_callbacks->alloc_pt_page();
    if (!l1_pa) return hal::kInvalidAspace;
    auto* l1 = reinterpret_cast<uint32_t*>(phys_ptr(l1_pa));
    for (uint32_t i = 0; i < 768u; ++i) l1[i] = 0u;
    for (uint32_t i = 768u; i < 1024u; ++i) l1[i] = g_kern_l1[i];
    const hal::AspaceId id = g_aspaces.alloc();
    if (!id) {
        if (g_callbacks->free_pt_page) g_callbacks->free_pt_page(l1_pa);
        return hal::kInvalidAspace;
    }
    AspaceRec* rec = g_aspaces.get(id);
    rec->l1 = l1;
    rec->l1_pa = l1_pa;
    return id;
}

void aspace_destroy(hal::AspaceId id) {
    AspaceRec* rec = g_aspaces.get(id);
    if (!rec || !rec->l1) return;
    uint32_t* const l1 = rec->l1;
    const hal::PhysAddr l1_pa = rec->l1_pa;
    rec->l1 = nullptr;
    rec->l1_pa = 0;
    Cpu& me = this_cpu();
    if (me.cur_aspace == id) {
        me.cur_aspace = 0;
        asm volatile("sfence.vma\ncsrw satp, %0\nsfence.vma" :: "r"(g_kernel_satp) : "memory");
    }
    if (g_callbacks && g_callbacks->tlb_shootdown_all) g_callbacks->tlb_shootdown_all();
    asm volatile("sfence.vma" ::: "memory");
    if (g_callbacks && g_callbacks->free_pt_page) {
        for (uint32_t i = 0; i < 768u; ++i) {
            if (l1[i] & kPteV) {
                const hal::PhysAddr l0_pa = (l1[i] >> 10) << 12;
                g_callbacks->free_pt_page(l0_pa);
            }
        }
        g_callbacks->free_pt_page(l1_pa);
    }
    g_aspaces.release(id);
}

bool aspace_map_page(hal::AspaceId id, hal::VirtAddr va, hal::PhysAddr pa, uint32_t flags) {
    AspaceRec* rec = g_aspaces.get(id);
    if (!rec || !rec->l1 || (va & 0xFFFu) != 0u || (pa & 0xFFFu) != 0u ||
        pa >= (1ULL << 34) || va < 0x10000u || va >= kRamVirtBase) return false;
    const uint32_t vpn1 = static_cast<uint32_t>(va >> 22) & 0x3FFu;
    const uint32_t vpn0 = static_cast<uint32_t>(va >> 12) & 0x3FFu;
    uint32_t* l0 = nullptr;
    if ((rec->l1[vpn1] & kPteV) == 0u) {
        if (flags == 0u) return true;
        if (!g_callbacks || !g_callbacks->alloc_pt_page) return false;
        const hal::PhysAddr l0_pa = g_callbacks->alloc_pt_page();
        if (!l0_pa) return false;
        l0 = reinterpret_cast<uint32_t*>(phys_ptr(l0_pa));
        for (uint32_t i = 0; i < 1024u; ++i) l0[i] = 0u;
        __atomic_store_n(&rec->l1[vpn1], sv32_pte(l0_pa, kPteV), __ATOMIC_RELEASE);
    } else {
        const uint32_t l0_pa = (rec->l1[vpn1] >> 10) << 12;
        l0 = reinterpret_cast<uint32_t*>(phys_ptr(l0_pa));
    }
    if (flags == 0u) {
        l0[vpn0] = 0u;
    } else if ((flags & hal::kMapProtNone) != 0u) {
        l0[vpn0] = sv32_pte(pa, kPteV | kPteR | kPteA | kPteD);
    } else {
        uint32_t pte_flags = kPteV | kPteU | kPteA;
        if (flags & hal::kMapRead) pte_flags |= kPteR;
        if (flags & hal::kMapWrite) pte_flags |= kPteW | kPteD;
        if (flags & hal::kMapExec) pte_flags |= kPteX;
        __atomic_store_n(&l0[vpn0], sv32_pte(pa, pte_flags), __ATOMIC_RELEASE);
    }
    asm volatile("sfence.vma %0, zero" :: "r"(va) : "memory");
    return true;
}

bool aspace_query_page(hal::AspaceId id, hal::VirtAddr va, hal::PhysAddr* pa_out, uint32_t* flags_out) {
    AspaceRec* rec = g_aspaces.get(id);
    if (!rec || !rec->l1 || va >= kRamVirtBase) return false;
    const uint32_t vpn1 = static_cast<uint32_t>(va >> 22) & 0x3FFu;
    const uint32_t vpn0 = static_cast<uint32_t>(va >> 12) & 0x3FFu;
    if ((rec->l1[vpn1] & kPteV) == 0u) return false;
    const uint32_t l0_pa = (rec->l1[vpn1] >> 10) << 12;
    const uint32_t pte = reinterpret_cast<uint32_t*>(phys_ptr(l0_pa))[vpn0];
    if ((pte & kPteV) == 0u) return false;
    if (pa_out) *pa_out = static_cast<hal::PhysAddr>(pte >> 10) << 12;
    if (flags_out) {
        uint32_t f = 0;
        if ((pte & kPteU) == 0) {
            f = hal::kMapProtNone;
        } else {
            if (pte & kPteR) f |= hal::kMapRead;
            if (pte & kPteW) f |= hal::kMapWrite;
            if (pte & kPteX) f |= hal::kMapExec;
        }
        *flags_out = f;
    }
    return true;
}

void aspace_switch(hal::AspaceId id) {
    Cpu& me = this_cpu();
    if (id == 0) {
        me.cur_aspace = 0;
        asm volatile("sfence.vma\ncsrw satp, %0\nsfence.vma" :: "r"(g_kernel_satp) : "memory");
        return;
    }
    AspaceRec* rec = g_aspaces.get(id);
    if (!rec || !rec->l1) return;
    me.cur_aspace = id;
    const uint32_t satp = sv32_satp(virt_to_phys(rec->l1));
    asm volatile("sfence.vma\ncsrw satp, %0\nsfence.vma" :: "r"(satp) : "memory");
}

void phys_write(hal::PhysAddr dst, const void* src, size_t len) {
    constexpr uint64_t kLimit = static_cast<uint64_t>(kRamPhysBase) + kRamWindow;
    if (dst < kLimit && len <= kLimit - dst) return hal::phys_write_bytes(dst, src, len, phys_ptr);
    const auto* s = static_cast<const uint8_t*>(src);
    hal::each_phys_page(dst, len, phys_ptr, [&](uintptr_t at, size_t n) {
        memcpy(reinterpret_cast<void*>(at), s, n);
        s += n;
    });
}
void phys_zero(hal::PhysAddr dst, size_t len) {
    constexpr uint64_t kLimit = static_cast<uint64_t>(kRamPhysBase) + kRamWindow;
    if (dst < kLimit && len <= kLimit - dst) return hal::phys_zero_bytes(dst, len, phys_ptr);
    hal::each_phys_page(dst, len, phys_ptr, [](uintptr_t at, size_t n) { memset(reinterpret_cast<void*>(at), 0, n); });
}

void icache_sync(hal::PhysAddr, size_t) {
    register uintptr_t a0 asm("a0") = 0;
    register uintptr_t a1 asm("a1") = ~uintptr_t{0}; // all harts
    register uintptr_t a6 asm("a6") = 0;
    register uintptr_t a7 asm("a7") = 0x52464E43; // SBI RFNC remote_fence_i
    asm volatile("fence rw, rw; fence.i; ecall" : "+r"(a0), "+r"(a1) : "r"(a6), "r"(a7) : "memory");
}

// The page tables of the loaded address space decide: a page that is not there yet is reported, and the kernel
// faults it in and copies again. A direct access would trap in S-mode instead.
bool translate_user_page(hal::VirtAddr va, bool write, hal::PhysAddr* out_pa) {
    const AspaceRec* rec = g_aspaces.get(this_cpu().cur_aspace);
    if (!rec || !rec->l1 || va >= kRamVirtBase) return false;
    const uint32_t l1 = rec->l1[static_cast<uint32_t>(va >> 22) & 0x3FFu];
    // User memory has 4 KiB pages only: a megapage leaf at L1 is not a table.
    if ((l1 & kPteV) == 0u || (l1 & (kPteR | kPteW | kPteX)) != 0u) return false;
    const auto* l0 = reinterpret_cast<const uint32_t*>(phys_ptr(static_cast<hal::PhysAddr>(l1 >> 10) << 12));
    const uint32_t pte = l0[static_cast<uint32_t>(va >> 12) & 0x3FFu];
    if ((pte & (kPteV | kPteU)) != (kPteV | kPteU)) return false;
    if (write && (pte & (kPteW | kPteD)) != (kPteW | kPteD)) return false;
    const hal::PhysAddr pa = static_cast<hal::PhysAddr>(pte >> 10) << 12; // Sv32 physical addresses have 34 bits
    if (pa < kRamPhysBase || pa >= g_hw.ram_end) return false; // device memory
    *out_pa = pa;
    return true;
}

bool copy_from_user(void* dst, hal::VirtAddr src, size_t n) {
    return hal::user_range_valid(src, n, 0, kRamVirtBase) &&
           hal::copy_from_user_pages<4096u>(dst, src, n, translate_user_page, phys_ptr);
}

bool copy_to_user(hal::VirtAddr dst, const void* src, size_t n) {
    return hal::user_range_valid(dst, n, 0, kRamVirtBase) &&
           hal::copy_to_user_pages<4096u>(dst, src, n, translate_user_page, phys_ptr);
}

// Task context & FP (RV32D)
void task_init_context(hal::TaskContext* ctx, hal::VirtAddr entry, hal::VirtAddr sp, hal::Word arg) {
    auto* tf = reinterpret_cast<TrapFrame*>(ctx->storage);
    *tf = {};
    tf->sepc = static_cast<uint32_t>(entry);
    tf->sp = static_cast<uint32_t>(sp);
    tf->a0 = static_cast<uint32_t>(arg);
    tf->sstatus = kSstatusSpie | kSstatusFsInitial;
    for (uint8_t& b : ctx->fpu) b = 0;
    ctx->fpu_valid = 1;
    ctx->step = false;
    ctx->tls = 0;
}

hal::Word ctx_get_retval(const hal::TaskContext* ctx) {
    return reinterpret_cast<const TrapFrame*>(ctx->storage)->a0;
}
void ctx_set_retval(hal::TaskContext* ctx, hal::Word v) {
    reinterpret_cast<TrapFrame*>(ctx->storage)->a0 = v;
}
void ctx_set_tls(hal::TaskContext* ctx, hal::Word tp) {
    reinterpret_cast<TrapFrame*>(ctx->storage)->tp = tp;
    ctx->tls = tp;
}
hal::Word ctx_get_tls(const hal::TaskContext* ctx) {
    return reinterpret_cast<const TrapFrame*>(ctx->storage)->tp;
}

void fpu_save(uint8_t* buf) {
    asm volatile("csrs sstatus, %0" :: "r"(kSstatusFsInitial) : "memory");
    asm volatile(
        ".option push\n.option arch, +d\n"
        "fsd f0,   0(%0)\nfsd f1,   8(%0)\nfsd f2,  16(%0)\nfsd f3,  24(%0)\n"
        "fsd f4,  32(%0)\nfsd f5,  40(%0)\nfsd f6,  48(%0)\nfsd f7,  56(%0)\n"
        "fsd f8,  64(%0)\nfsd f9,  72(%0)\nfsd f10, 80(%0)\nfsd f11, 88(%0)\n"
        "fsd f12, 96(%0)\nfsd f13,104(%0)\nfsd f14,112(%0)\nfsd f15,120(%0)\n"
        "fsd f16,128(%0)\nfsd f17,136(%0)\nfsd f18,144(%0)\nfsd f19,152(%0)\n"
        "fsd f20,160(%0)\nfsd f21,168(%0)\nfsd f22,176(%0)\nfsd f23,184(%0)\n"
        "fsd f24,192(%0)\nfsd f25,200(%0)\nfsd f26,208(%0)\nfsd f27,216(%0)\n"
        "fsd f28,224(%0)\nfsd f29,232(%0)\nfsd f30,240(%0)\nfsd f31,248(%0)\n"
        "frcsr t0\nsw t0, 256(%0)\n"
        ".option pop\n"
        :: "r"(buf) : "t0", "memory");
}

void fpu_load(const uint8_t* buf) {
    asm volatile("csrs sstatus, %0" :: "r"(kSstatusFsInitial) : "memory");
    asm volatile(
        ".option push\n.option arch, +d\n"
        "fld f0,   0(%0)\nfld f1,   8(%0)\nfld f2,  16(%0)\nfld f3,  24(%0)\n"
        "fld f4,  32(%0)\nfld f5,  40(%0)\nfld f6,  48(%0)\nfld f7,  56(%0)\n"
        "fld f8,  64(%0)\nfld f9,  72(%0)\nfld f10, 80(%0)\nfld f11, 88(%0)\n"
        "fld f12, 96(%0)\nfld f13,104(%0)\nfld f14,112(%0)\nfld f15,120(%0)\n"
        "fld f16,128(%0)\nfld f17,136(%0)\nfld f18,144(%0)\nfld f19,152(%0)\n"
        "fld f20,160(%0)\nfld f21,168(%0)\nfld f22,176(%0)\nfld f23,184(%0)\n"
        "fld f24,192(%0)\nfld f25,200(%0)\nfld f26,208(%0)\nfld f27,216(%0)\n"
        "fld f28,224(%0)\nfld f29,232(%0)\nfld f30,240(%0)\nfld f31,248(%0)\n"
        "lw t0, 256(%0)\nfscsr t0\n"
        ".option pop\n"
        :: "r"(buf) : "t0", "memory");
}

void ctx_store(hal::TaskContext* ctx) {
    if (!ctx || this_cpu().ctx != ctx) return;
    auto* tf = reinterpret_cast<TrapFrame*>(ctx->storage);
    if ((tf->sstatus & kSstatusFsDirty) != kSstatusFsDirty) return;
    fpu_save(ctx->fpu);
    tf->sstatus = (tf->sstatus & ~kSstatusFsDirty) | kSstatusFsClean;
}

void ctx_load(const hal::TaskContext* ctx) {
    if (ctx && this_cpu().ctx == ctx) fpu_load(ctx->fpu);
}

bool ctx_reg(const hal::TaskContext* ctx, uint32_t index, hal::CtxReg& out) {
    return hal::ctx_reg_from_table(kRegs, sizeof(kRegs) / sizeof(kRegs[0]), ctx, index, out);
}
bool ctx_set_reg(hal::TaskContext* ctx, uint32_t index, hal::Word value) {
    return hal::ctx_set_reg_from_table(kRegs, sizeof(kRegs) / sizeof(kRegs[0]), ctx, index, value);
}

void task_grant_io(hal::TaskContext*) {}
void task_set_current(hal::TaskContext* ctx, hal::AspaceId aspace) {
    Cpu& me = this_cpu();
    const bool changed = me.ctx != ctx;
    if (changed) ctx_store(me.ctx);
    me.ctx = ctx;
    if (changed) ctx_load(ctx);
    me.task = ctx ? reinterpret_cast<TrapFrame*>(ctx->storage) : nullptr;
    if (aspace != me.cur_aspace) aspace_switch(aspace);
}
[[noreturn]] void task_run_current() {
    Cpu& me = this_cpu();
    hal_enter_user_mode_asm(me.task, me.stack_top);
}

// PCI ECAM
uint32_t pci_read32(uint8_t bus, uint8_t slot, uint8_t func, uint16_t offset) {
    if (!g_hw.ecam_virt || bus >= g_hw.ecam_buses) return 0xFFFFFFFFu;
    const uintptr_t addr = g_hw.ecam_virt + ((uint32_t{bus} << 20) | (uint32_t{slot} << 15) |
                                             (uint32_t{func} << 12) | (offset & 0xFFCu));
    return abi::le32_to_cpu(*reinterpret_cast<volatile uint32_t*>(addr));
}

void pci_write32(uint8_t bus, uint8_t slot, uint8_t func, uint16_t offset, uint32_t value) {
    if (!g_hw.ecam_virt || bus >= g_hw.ecam_buses) return;
    const uintptr_t addr = g_hw.ecam_virt + ((uint32_t{bus} << 20) | (uint32_t{slot} << 15) |
                                             (uint32_t{func} << 12) | (offset & 0xFFCu));
    *reinterpret_cast<volatile uint32_t*>(addr) = abi::cpu_to_le32(value);
}

// SMP & Power
uint32_t current_cpu_id() { return this_cpu().id; }

const char* cpu_start(hal::CpuId id, void (*entry)(hal::CpuId)) {
    if (id == 0 || id >= g_cpu_count) return "invalid cpu id";
    g_cpu[id].entry = entry;
    asm volatile("fence iorw, iorw" ::: "memory");
    // SBI HSM hart_start (EID 0x48534D, FID 0)
    const SbiRet r = sbi_call(0x48534Du, 0u, g_cpu[id].hart_id, hal_secondary_start_pa,
                              reinterpret_cast<uintptr_t>(&g_cpu[id]));
    return r.error == 0 ? nullptr : "sbi hart_start failed";
}

void ipi_send(uint32_t id) {
    if (id >= g_cpu_count) return;
    // SBI IPI send_ipi (EID 0x735049, FID 0): hart_mask=1, hart_mask_base=hart_id
    sbi_call(0x735049u, 0u, 1u, g_cpu[id].hart_id);
}

[[noreturn]] void cpu_idle() {
    asm volatile("csrs sstatus, %0" :: "r"(1u << 1)); // SIE
    for (;;) asm volatile("wfi");
}

[[noreturn]] void halt() {
    asm volatile("csrci sstatus, 2");
    for (;;) asm volatile("wfi");
}

[[noreturn]] void shutdown() {
    sbi_call(0x53525354u, 0u, 0u, 0u); // SBI SRST shutdown
    halt();
}

[[noreturn]] void reboot() {
    sbi_call(0x53525354u, 0u, 1u, 0u); // SBI SRST cold reboot
    halt();
}

void wait_for_interrupt() {
    // WFI observes individually enabled interrupts even with SIE clear.
    // Unmask only after waking so a pending IRQ cannot race the wait.
    asm volatile("wfi; csrsi sstatus, 2; csrci sstatus, 2" ::: "memory");
}

constexpr uint32_t kVirtioSlot0 = 0x10001000u;
constexpr uint32_t kVirtioStride = 0x1000u;

hal::PhysAddr probe_virtio(uint32_t want_dev_id) {
    const uint32_t first = g_hw.virtio_base ? g_hw.virtio_base : kVirtioSlot0;
    for (uint32_t i = 0; i < 8u; ++i) {
        const uint32_t base = first + i * kVirtioStride;
        const uint32_t magic = *reinterpret_cast<volatile uint32_t*>(phys_ptr(base + 0x00u));
        const uint32_t dev_id = *reinterpret_cast<volatile uint32_t*>(phys_ptr(base + 0x08u));
        if (magic == 0x74726976u && dev_id == want_dev_id) return static_cast<hal::PhysAddr>(base);
    }
    return 0;
}

uint32_t virtio_irq(hal::PhysAddr base) {
    return base ? static_cast<uint32_t>(1u + (static_cast<uint32_t>(base) - kVirtioSlot0) / kVirtioStride) : 0u;
}

bool cpu_topology(hal::CpuTopology* out) {
    if (!out) return false;
    Cpu& me = this_cpu();
    *out = {.hw_id = me.hart_id, .package = 0, .die = 0, .core = me.id, .thread = 0, .node = 0, .valid = 1};
    return true;
}

// A device tree above the direct map moves to the end of the kernel, before that memory is in use.
uint32_t reachable_dtb(uint32_t pa) {
    if (pa < kRamPhysBase + kRamWindow) return pa;
    const uint32_t mega = pa & ~(kMegaPage - 1u);
    for (uint32_t i = 0; i < 2u; ++i) boot_l1[(kDynMmioBase >> 22) + i] = sv32_pte(mega + i * kMegaPage, kPteV | kPteR | kPteG | kPteA);
    asm volatile("sfence.vma");
    const auto* const from = reinterpret_cast<const uint8_t*>(kDynMmioBase + (pa - mega));
    const uint32_t size = abi::rd_be32(from + 4u);
    if (abi::rd_be32(from) != 0xD00DFEEDu || size > kMegaPage) return 0;
    __builtin_memcpy(_kernel_end, from, size);
    return virt_to_phys(_kernel_end);
}

void discover(uint32_t boot_hart, uint32_t dtb_pa, char* cmdline, size_t cmdline_cap) {
    g_mem.clear();
    const uint32_t image_end = (virt_to_phys(_kernel_end) + 0x1FFFFFu) & ~0x1FFFFFu;
    hal::fdt::FdtView fdt;
    bool got_mem = false;
    if (dtb_pa && hal::fdt::FdtView::parse(phys_ptr(dtb_pa), fdt)) {
        using hal::fdt::detail::str_eq;
        using hal::fdt::detail::str_starts_with;
        uint32_t hart_intc = 0;
        uint64_t cur_cpu = ~0ULL;
        const uint8_t* plic_pairs = nullptr;
        uint32_t plic_len = 0;
        fdt.walk([&](const hal::fdt::Node& n) {
            uint64_t addr = 0, size = 0;
            if (n.depth == 2 && n.path_starts_with("/cpus/cpu@"))
                cur_cpu = n.get_reg(0, addr, size) ? addr : ~0ULL;
            if (n.depth == 3 && cur_cpu == boot_hart && n.path_starts_with("/cpus/cpu@") &&
                n.prop("interrupt-controller"))
                hart_intc = n.phandle;
            if (!n.is_okay()) return;
            if (n.depth == 1 && str_eq(n.name, "cpus")) {
                g_hw.timer_hz = n.prop_u32("timebase-frequency", static_cast<uint32_t>(g_hw.timer_hz));
            } else if ((n.device_type && str_eq(n.device_type, "memory")) ||
                       (n.depth == 1 && str_starts_with(n.name, "memory"))) {
                if (n.get_reg(0, addr, size) && size > 0 && addr == kRamPhysBase) {
                    constexpr uint64_t kSv32PhysLimit = 1ULL << 34;
                    uint64_t ram_end = kRamPhysBase + size;
                    if (ram_end < kRamPhysBase || ram_end > kSv32PhysLimit) ram_end = kSv32PhysLimit;
                    const uint64_t clamped_size = ram_end > kRamPhysBase ? (ram_end - kRamPhysBase) : 0ULL;
                    g_hw.ram_base = kRamPhysBase;
                    g_hw.ram_end = ram_end;
                    if (clamped_size > 0) {
                        g_mem.add(kRamPhysBase, clamped_size);
                        got_mem = true;
                    }
                }
            } else if (n.has_compatible("ns16550a") || n.has_compatible("ns16550")) {
                if (n.get_reg_phys(0, addr, size) && addr) {
                    g_hw.uart_base = static_cast<uint32_t>(addr);
                    g_hw.uart_shift = n.prop_u32("reg-shift", 0u);
                    g_hw.uart_width = n.prop_u32("reg-io-width", 1u);
                    uint32_t irq = 0;
                    if (n.first_irq(irq) && irq) g_hw.uart_irq = irq;
                }
            } else if (n.has_compatible("riscv,plic0") || n.has_compatible("sifive,plic-1.0.0")) {
                if (n.get_reg_phys(0, addr, size) && addr) g_hw.plic_base = static_cast<uint32_t>(addr);
                if (n.irq_count) g_hw.plic_irqs = n.irq_count < 1023u ? n.irq_count : 1023u;
                plic_pairs = n.prop("interrupts-extended", &plic_len);
            } else if (n.has_compatible("google,goldfish-rtc")) {
                if (n.get_reg_phys(0, addr, size) && addr) g_hw.rtc_base = static_cast<uint32_t>(addr);
            } else if (n.has_compatible("virtio,mmio")) {
                if (n.get_reg(0, addr, size) && addr) {
                    if (g_hw.virtio_base == 0u || static_cast<uint32_t>(addr) < g_hw.virtio_base)
                        g_hw.virtio_base = static_cast<uint32_t>(addr);
                }
            } else if (n.depth == 1 && str_eq(n.name, "chosen")) {
                uint32_t blen = 0;
                if (const uint8_t* ba = n.prop("bootargs", &blen); ba && blen) {
                    const size_t cp = blen < cmdline_cap ? blen : cmdline_cap - 1u;
                    for (size_t i = 0; i < cp; ++i) cmdline[i] = static_cast<char>(ba[i]);
                    cmdline[cp] = '\0';
                }
            }
        });
        g_hw.plic_context = 2u * boot_hart + 1u;
        for (uint32_t i = 0; hart_intc && (i + 1u) * 8u <= plic_len; ++i) {
            if (abi::rd_be32(plic_pairs + i * 8u) == hart_intc &&
                abi::rd_be32(plic_pairs + i * 8u + 4u) == 9u) {
                g_hw.plic_context = i;
                break;
            }
        }
        hal::fdt::DiscoveredEcam ecam{};
        if (hal::fdt::discover_ecam(fdt, ecam) && ecam.base < 0x100000000ULL) {
            g_hw.ecam_base = static_cast<uint32_t>(ecam.base);
            g_hw.ecam_buses = ecam.buses < 32u ? ecam.buses : 32u;
            g_pci_tree = fdt;
        }
        (void)hal::fdt::discover_simple_fb(fdt, g_fdt_fb);
        (void)hal::fdt::discover_platform_devices(fdt, g_fdt_devs, 24u, g_fdt_dev_count);
        hal::fdt::CpuNode nodes[kMaxCpus]{};
        const uint32_t n = hal::fdt::list_cpus(fdt, boot_hart, nodes, kMaxCpus);
        g_cpu_count = n ? n : 1u;
        for (uint32_t i = 1u; i < g_cpu_count; ++i)
            init_cpu_record(g_cpu[i], i, static_cast<uint32_t>(nodes[i].hw_id));
    }
    if (!got_mem) g_mem.add(kRamPhysBase, 128u << 20);
    g_mem.reserve(kRamPhysBase, image_end - kRamPhysBase);
    if (dtb_pa) g_mem.reserve(dtb_pa, fdt.valid() && fdt.header().totalsize ? fdt.header().totalsize : 65536u);
}

} // namespace

// A fault in the kernel is a bug: it is reported before the CPU stops, a silent halt looks like a hang.
[[noreturn]] void kernel_fault(const TrapFrame& f) {
    const auto hex = [](const char* name, uint32_t v) {
        while (*name) console_putc(*name++);
        for (int s = 28; s >= 0; s -= 4) console_putc("0123456789abcdef"[(v >> s) & 0xFu]);
    };
    hex("\n[hal] kernel fault scause=0x", f.scause);
    hex(" sepc=0x", f.sepc);
    hex(" stval=0x", f.stval);
    hex(" ra=0x", f.ra);
    console_putc('\n');
    halt();
}

extern "C" void hal_trap_handler(TrapFrame* frame) {
    Cpu& me = this_cpu();
    const bool from_user = (frame->sstatus & (1u << 8)) == 0;
    if (from_user && me.task) *me.task = *frame;
    TrapFrame* caller = from_user ? me.task : nullptr;

    if (frame->scause == kScauseSSoft) {
        asm volatile("csrc sip, %0" :: "r"(kSieSsie));
        if (g_callbacks && g_callbacks->on_ipi) g_callbacks->on_ipi(me.id);
        if (from_user && me.task) *frame = *me.task;
        return;
    }

    if (frame->scause == kScauseSExt) {
        auto* claim = reinterpret_cast<volatile uint32_t*>(plic_context_regs() + 4u);
        const uint32_t irq = *claim;
        *claim = irq;
        if (irq != 0) {
            *reinterpret_cast<volatile uint32_t*>(plic_enable_word(irq)) &= ~(1u << (irq % 32u));
            if (g_callbacks && g_callbacks->on_irq) g_callbacks->on_irq(irq);
        }
        if (from_user && me.task) *frame = *me.task;
        return;
    }

    if (frame->scause == kScauseSTimer) {
        if (g_callbacks && g_callbacks->on_timer_tick) g_callbacks->on_timer_tick();
        if (from_user && me.task) *frame = *me.task;
        return;
    }

    if (frame->scause == kScauseUmodeEcall) {
        if (caller) caller->sepc += 4u;
        else frame->sepc += 4u;
        if (g_callbacks && g_callbacks->on_syscall) {
            const intptr_t res = g_callbacks->on_syscall(frame->a7, frame->a0, frame->a1, frame->a2);
            if (caller && me.task == caller) caller->a0 = static_cast<uint32_t>(res);
            else if (!caller) frame->a0 = static_cast<uint32_t>(res);
        }
        if (from_user && me.task) *frame = *me.task;
        return;
    }

    if (!from_user) kernel_fault(*frame);

    if (frame->scause == 3u && caller && g_callbacks &&
        g_callbacks->on_debug_trap(hal::DebugTrap::kBreakpoint)) {
        *frame = *me.task;
        return;
    }

    if (g_callbacks && g_callbacks->on_user_fault) {
        g_callbacks->on_user_fault(frame->scause, frame->sepc, frame->stval);
        if (me.task) {
            *frame = *me.task;
            return;
        }
    }
    halt();
}

extern "C" [[noreturn]] void hal_secondary_main(Cpu* cpu) {
    asm volatile("mv tp, %0" :: "r"(cpu));
    asm volatile("sfence.vma\ncsrw satp, %0\nsfence.vma" :: "r"(g_kernel_satp) : "memory");
    asm volatile("csrw sscratch, zero");
    asm volatile("csrw stvec, %0" :: "r"(reinterpret_cast<uintptr_t>(hal_trap_entry)));
    asm volatile("csrs sie, %0" :: "r"(kSieSsie) : "memory");
    asm volatile("csrw scounteren, %0" :: "r"(2u));
    cpu->entry(cpu->id);
    cpu_idle();
}

extern "C" [[noreturn]] void hal_main(uint32_t hart_id, uint32_t dtb_pa) {
    init_cpu_record(g_cpu[0], 0u, hart_id);
    asm volatile("mv tp, %0" :: "r"(&g_cpu[0]));

    static char cmdline[512]{};
    dtb_pa = reachable_dtb(dtb_pa);
    discover(hart_id, dtb_pa, cmdline, sizeof(cmdline));
    init_mmu();

    asm volatile("csrw sscratch, zero");
    asm volatile("csrw stvec, %0" :: "r"(reinterpret_cast<uintptr_t>(hal_trap_entry)));
    asm volatile("csrs sie, %0" :: "r"(kSieSsie | kSieSeie) : "memory");
    asm volatile("csrw scounteren, %0" :: "r"(2u));

    const uint32_t mod_count = hal::fill_boot_modules(g_boot_modules);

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
        .high_page = [](hal::PhysAddr pa) { return window(pa, 1); },
        .icache_sync = icache_sync,
        .cache_clean = nullptr,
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
        .task_grant_io = task_grant_io,
        .task_set_current = task_set_current,
        .task_run_current = task_run_current,
        .pci_read32 = pci_read32,
        .pci_write32 = pci_write32,
        .pci_addr_valid = nullptr,
        .cpu_id = current_cpu_id,
        .cpu_start = cpu_start,
        .ipi_send = ipi_send,
        .cpu_idle = cpu_idle,
        .halt = halt,
        .shutdown = shutdown,
        .reboot = reboot,
        .aspace_query_page = aspace_query_page,
        .rtc_unix_secs = rtc_read_epoch,
        .rtc_set_unix_secs = rtc_set,
        .wait_for_interrupt = wait_for_interrupt,
        .cpu_topology = cpu_topology,
        .pci_host_window = [](uint32_t index, hal::PciHostWindow* out) { return hal::fdt::pci_memory_range(g_pci_tree, index, out); },
    };

    hal::BootInfo boot{};
    boot.abi_version = hal::kAbiVersion;
    boot.word_bits = 32u;
    boot.boot_cpu_id = 0u;
    boot.page_size = kPageSize;
    boot.platform_blob = dtb_pa;
    boot.timer_freq_hz = g_hw.timer_hz;
    boot.user_vbase = 0x00100000u;
    boot.user_vsize = kRamVirtBase - 0x00100000u;
    boot.mem_regions = g_mem.begin();
    boot.mem_region_count = g_mem.count();
    boot.modules = g_boot_modules;
    boot.module_count = mod_count;
    boot.cpu_count = g_cpu_count;
    boot.console_kind = g_hw.uart_width == 4u ? abi::kConsoleDwApbMmio : abi::kConsole16550Mmio;
    boot.console_phys = g_hw.uart_base;
    boot.console_irq = g_hw.uart_irq;
    boot.blk_mmio_phys = probe_virtio(2u);
    boot.net_mmio_phys = probe_virtio(1u);
    boot.blk_irq = virtio_irq(boot.blk_mmio_phys);
    boot.net_irq = virtio_irq(boot.net_mmio_phys);
    boot.arch_name = "riscv32";
    boot.platform_name = "qemu-virt";
    boot.phys_map_base = kKernelOff;
    boot.high_mem = g_hw.ram_end > kRamPhysBase + kRamWindow ? kRamPhysBase + kRamWindow : 0u;
    boot.cmdline = cmdline;
    boot.platform_devices = g_fdt_devs;
    boot.platform_device_count = static_cast<uint32_t>(g_fdt_dev_count);
    if (g_fdt_fb.found) {
        boot.fb_phys = g_fdt_fb.base;
        boot.fb_width = g_fdt_fb.width;
        boot.fb_height = g_fdt_fb.height;
        boot.fb_pitch = g_fdt_fb.stride;
        boot.fb_bpp = g_fdt_fb.bpp;
    }

    kern_main(ops, boot);
}
