// RISC-V 64-bit HAL for all boards (SBI, PLIC, 16550 UART, Sv39/Sv48, PCIe ECAM); see platform.h for the board
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "hal/hal.h"
#include "platform.h"
#include "../../common/aspace_registry.h"
#include "../../common/boot_mods.h"
#include "../../common/fdt_cpus.h"
#include "../../common/direct_map.h"
#include "../../common/percpu.h"

extern "C" {
extern char _kernel_end[];

void hal_trap_entry();
extern const uint64_t hal_secondary_start_pa;
extern const uint64_t hal_boot_satp_pa;
extern const uint64_t hal_kernel_phys_offset;
[[noreturn]] void hal_enter_user_mode_asm(const void* frame, uintptr_t trap_stack_top);
}

namespace {

constexpr uint64_t kPteV = 1ULL << 0;
constexpr uint64_t kPteR = 1ULL << 1;
constexpr uint64_t kPteW = 1ULL << 2;
constexpr uint64_t kPteX = 1ULL << 3;
constexpr uint64_t kPteU = 1ULL << 4;
constexpr uint64_t kPteA = 1ULL << 6;
constexpr uint64_t kPteD = 1ULL << 7;

constexpr uint64_t kSatpModeSv39 = 8ULL << 60;
constexpr uint64_t kSstatusSie = 1ULL << 1;
constexpr uint64_t kSieSsie = 1ULL << 1;
constexpr uint64_t kSieStie = 1ULL << 5;
constexpr uint64_t kSieSeie = 1ULL << 9;

constexpr uint64_t kScauseInterrupt = 1ULL << 63;
constexpr uint64_t kScauseSSoft = kScauseInterrupt | 1ULL;
constexpr uint64_t kScauseSTimer = kScauseInterrupt | 5ULL;
constexpr uint64_t kScauseSExt = kScauseInterrupt | 9ULL;
constexpr uint64_t kScauseUmodeEcall = 8ULL;

constexpr uintptr_t kUserVirtBase = 0x0000001000000000ULL; // L2[64] (64 GiB)
constexpr size_t    kUserVirtSize = 1024ULL * 1024 * 1024; // 1 GiB per-process VA space (dynamic Sv39 L0 PTs)
constexpr size_t    kDevL2First   = 65;                    // Device-mapping window (PCI BARs) after the user window
constexpr size_t    kDevL2Count   = 16;                    // 16 GiB, L1/L0 tables allocated on demand
constexpr uintptr_t kDevVirtBase  = kUserVirtBase + kUserVirtSize;
constexpr size_t    kDevVirtSize  = kDevL2Count * (1ULL << 30);

riscv::Platform g_hw;
uint64_t g_kernel_satp = 0;

struct TrapFrame;

struct alignas(64) Cpu {
    uint64_t stack_top; // read by hal_secondary_start
    uint64_t hw_id;     // hart id
    uint32_t id;
    hal::AspaceId aspace;        // address space of the current task
    hal::AspaceId loaded_aspace; // address space in satp
    TrapFrame* task;
    hal::TaskContext* ctx;
    hal::TlbGenerations tlb;
    hal::CpuTopology topo;
    void (*entry)(hal::CpuId);
    struct Stack {
        alignas(16) uint8_t bytes[16384 - 16];
        Cpu* self; // at stack_top: loaded into tp by hal_trap_entry
        uint64_t pad;
    } stack;       // secondary boot stack, then trap stack
};
static_assert(__builtin_offsetof(Cpu, stack_top) == 0 && __builtin_offsetof(Cpu::Stack, self) == 16384 - 16);
hal::PerCpu<Cpu> g_cpu;

void init_cpu_record(Cpu& c, uint32_t id, uint64_t hw_id) {
    c.stack_top = reinterpret_cast<uint64_t>(&c.stack.self);
    c.stack.self = &c;
    c.id = id;
    c.hw_id = hw_id;
    c.aspace = hal::kInvalidAspace;
    c.loaded_aspace = 0xFFFFFFFFu;
}

// tp holds the calling CPU's record while in the kernel.
inline Cpu& this_cpu() {
    Cpu* c;
    asm volatile("mv %0, tp" : "=r"(c));
    return *c;
}

hal::CpuId current_cpu_id() { return this_cpu().id; }

// Shared kernel L1 table (covers the first GiB of RAM with 2 MiB supervisor-only pages).
// All RAM is mapped from g_direct_base on; the identity map stays for the kernel image and devices.
constexpr uint64_t kIdentityMax = 64ULL << 30;
constexpr uint64_t kSatpModeSv48 = 9ULL << 60;
uint64_t g_satp_mode = kSatpModeSv39;
uint64_t g_direct_base = 0xFFFFFFC000000000ULL; // Sv39: 256 GiB, or 0xFFFF800000000000 and 128 TiB with Sv48

uintptr_t phys_ptr(hal::PhysAddr pa) { return static_cast<uintptr_t>(g_direct_base + pa); }
uint64_t ptr_phys(const void* p) { return reinterpret_cast<uint64_t>(p) - g_direct_base; } // of a phys_ptr()
uint64_t kern_phys(const void* p) {
    return reinterpret_cast<uint64_t>(p) - hal_kernel_phys_offset;
}

alignas(4096) uint64_t g_kern_l3[512]; // root with Sv48
alignas(4096) uint64_t g_direct_l2[512]; // the first 512 GiB
alignas(4096) uint64_t g_kern_l2_hi[512]; // Sv48 top 512 GiB (VPN[3]=511, kernel at VPN[2]=510)
alignas(4096) uint64_t g_kern_l2[512];
alignas(4096) uint64_t g_kern_l1[512];

// Per-process Sv39 root table; the user window's L1 and first L0 hang off root[64].
struct AspaceRec {
    uint64_t* root; // l2, or the table above it with Sv48
    uint64_t* l2;
    uint64_t tlb_gen; // tells a hart whether its cached entries for the ASID are stale
};
hal::AspaceRegistry<AspaceRec> g_aspaces;
uint32_t g_asid_bits = 0; // satp.ASID width; IDs double as ASIDs when non-zero

hal::MemMap g_mem{64ULL << 30, 0xFFFFFFC000000000ULL};
hal::BootModule g_boot_modules[hal::kMaxBootModules];

uintptr_t plic_enable_word(uint32_t irq) { return phys_ptr(g_hw.plic_base + 0x2000 + g_hw.plic_context * 0x80 + (irq / 32) * 4); }
uintptr_t plic_context_regs() { return phys_ptr(g_hw.plic_base + 0x200000 + g_hw.plic_context * 0x1000); } // threshold, claim

bool irq_enable(hal::IrqId irq) {
    if (irq == 0 || irq > g_hw.plic_irqs) return false;
    *reinterpret_cast<volatile uint32_t*>(phys_ptr(g_hw.plic_base + irq * 4)) = 1;
    *reinterpret_cast<volatile uint32_t*>(plic_enable_word(irq)) |= (1u << (irq % 32));
    *reinterpret_cast<volatile uint32_t*>(plic_context_regs()) = 0;
    return true;
}

// Finds the devices and the RAM, less what the firmware, the kernel image and the device tree take.
void discover(uint64_t hart_id, uintptr_t dtb_addr) {
    g_hw = riscv::kBoard.defaults;
    g_mem.clear();
    // Up to the image end, rounded to the 2 MiB kernel mapping granule.
    const uintptr_t image_end = (kern_phys(_kernel_end) + 0x1FFFFFu) & ~uintptr_t{0x1FFFFF};

    hal::fdt::FdtView fdt;
    const bool described = hal::fdt::FdtView::parse(phys_ptr(dtb_addr), fdt);
    if (described) {
        riscv::read_platform(fdt, hart_id, g_hw, riscv::kBoard.node,
                             [](uint64_t base, uint64_t size) { g_mem.add(base, size); });
    }
    if (g_mem.count() == 0) {
        g_hw.ram_end = image_end + 64 * 1024 * 1024;
        g_mem.add(image_end, 64 * 1024 * 1024);
    }
    g_mem.reserve(g_hw.ram_base, image_end - g_hw.ram_base);
    if (!described) return;
    g_mem.reserve(dtb_addr, fdt.header().totalsize); // the kernel keeps reading it
    fdt.for_each_reserved([](uint64_t base, uint64_t size) { g_mem.reserve(base, size); });
}

uint32_t uart_read(uint32_t reg) {
    const uintptr_t at = phys_ptr(g_hw.uart.base + (static_cast<uintptr_t>(reg) << g_hw.uart.shift));
    return g_hw.uart.width == 4 ? *reinterpret_cast<volatile uint32_t*>(at) : *reinterpret_cast<volatile uint8_t*>(at);
}

void uart_write(uint32_t reg, uint8_t val) {
    const uintptr_t at = phys_ptr(g_hw.uart.base + (static_cast<uintptr_t>(reg) << g_hw.uart.shift));
    if (g_hw.uart.width == 4) *reinterpret_cast<volatile uint32_t*>(at) = val;
    else *reinterpret_cast<volatile uint8_t*>(at) = val;
}

void uart_putc_raw(char c) {
    constexpr uint32_t kThr = 0, kLsr = 5, kLsrThre = 1u << 5;
    // Bounded, so that a UART that does not answer cannot stop the boot.
    for (uint32_t i = 0; i < 1000000u && (uart_read(kLsr) & kLsrThre) == 0; ++i) {
    }
    uart_write(kThr, static_cast<uint8_t>(c));
}

void console_putc(char c) {
    if (c == '\n') uart_putc_raw('\r');
    uart_putc_raw(c);
}

void console_write(const char* str, size_t len) {
    for (size_t i = 0; i < len; ++i) console_putc(str[i]);
}

uint64_t timer_now() {
    uint64_t t;
    asm volatile("rdtime %0" : "=r"(t));
    return t;
}

void timer_set_next(uint64_t deadline_ticks) {
    register uintptr_t a0 asm("a0") = static_cast<uintptr_t>(deadline_ticks);
    register uintptr_t a6 asm("a6") = 0;
    register uintptr_t a7 asm("a7") = 0x54494d45;
    asm volatile("ecall" : "+r"(a0) : "r"(a6), "r"(a7) : "memory");
}

uint64_t make_pte(uintptr_t phys, uint64_t flags) {
    return ((static_cast<uint64_t>(phys) >> 12) << 10) | flags;
}

constexpr uint64_t kPteG = 1ULL << 5; // Global mapping (preserved across ASID switches)
constexpr uint64_t kMega = 0x200000ULL, kGiga = 1ULL << 30;
constexpr uint64_t kRamPte = kPteV | kPteR | kPteW | kPteX | kPteG | kPteA | kPteD; // supervisor only
uint64_t g_ram_end = 0; // end of the identity-mapped RAM

// Populates g_direct_l2 for RAM up to 64 GiB (mapped in the upper half at g_direct_base + pa).
void map_ram() {
    const uint64_t end = g_hw.ram_end < kIdentityMax ? g_hw.ram_end : kIdentityMax;
    const uint64_t first = g_hw.ram_base & ~(kGiga - 1u), usable = g_hw.ram_base + riscv::kBoard.firmware_size;
    g_ram_end = end;
    g_direct_l2[first >> 30] = make_pte(kern_phys(g_kern_l1), kPteV);
    for (size_t i = 0; i < 512 && first + i * kMega < end; ++i) {
        if (first + i * kMega >= usable) g_kern_l1[i] = make_pte(first + i * kMega, kRamPte);
    }
    for (uint64_t pa = first + kGiga; pa < end; pa += kGiga) {
        if (end - pa >= kGiga) {
            g_direct_l2[pa >> 30] = make_pte(pa, kRamPte);
            continue;
        }
        auto* l1 = static_cast<uint64_t*>(g_mem.alloc(4096, end));
        if (!l1) break;
        for (size_t i = 0; i < 512 && pa + i * kMega < end; ++i) l1[i] = make_pte(pa + i * kMega, kRamPte);
        g_direct_l2[pa >> 30] = make_pte(ptr_phys(l1), kPteV);
    }
}

// Numbers the harts, the boot hart first, and allocates their records.
void init_cpu_records(uintptr_t dtb_addr) {
    hal::fdt::FdtView fdt;
    if (!hal::fdt::FdtView::parse(dtb_addr, fdt)) return;
    const uint32_t cap = hal::fdt::count_cpus(fdt) + 1u;
    auto* nodes = static_cast<hal::fdt::CpuNode*>(
        g_mem.alloc(cap * sizeof(hal::fdt::CpuNode), g_ram_end));
    if (!nodes) return;
    const uint32_t n = hal::fdt::list_cpus(fdt, g_cpu[0].hw_id, nodes, cap);
    g_cpu[0].topo = nodes[0].topo;
    (void)g_cpu.grow(n, g_mem, g_ram_end, [&](uint32_t c, Cpu& rec) {
        init_cpu_record(rec, c, nodes[c].hw_id);
        rec.topo = nodes[c].topo;
    });
}

bool cpu_topology(hal::CpuTopology* out) {
    const Cpu& me = this_cpu();
    *out = me.topo;
    if (!out->valid) {
        *out = hal::CpuTopology{.hw_id = static_cast<uint32_t>(me.hw_id), .package = 0, .die = 0,
                                .core = me.id, .thread = 0, .node = 0, .valid = 1};
    }
    return true;
}

struct PageFmt {
    static constexpr bool kGiant = true;
    uint64_t table(uint64_t pa) const { return make_pte(pa, kPteV); }
    uint64_t block(uint64_t pa) const { return make_pte(pa, kRamPte); }
    bool valid(uint64_t e) const { return (e & kPteV) != 0; }
    uint64_t* next(uint64_t e) const {
        return (e & (kPteV | kPteR | kPteX)) == kPteV ? reinterpret_cast<uint64_t*>(phys_ptr((e >> 10) << 12)) : nullptr;
    }
};

// Maps all RAM above g_direct_base and the kernel image at 0xFFFFFFFF80000000 (Sv48 if supported, else Sv39).
void map_all_ram() {
    const uint64_t kern_giga = g_hw.ram_base & ~(kGiga - 1u);
    const uint64_t kern_pte = make_pte(kern_giga, kRamPte);
    g_kern_l2_hi[510] = kern_pte; // 0xFFFFFFFF80000000..0xFFFFFFFFBFFFFFFF
    g_kern_l3[511] = make_pte(kern_phys(g_kern_l2_hi), kPteV);
    const uint64_t first = make_pte(kern_phys(g_direct_l2), kPteV);
    g_kern_l3[256] = first;

    const uint64_t sv48 = kSatpModeSv48 | (kern_phys(g_kern_l3) >> 12);
    uint64_t got = 0;
    asm volatile("sfence.vma; csrw satp, %1; csrr %0, satp; sfence.vma" : "=r"(got) : "r"(sv48) : "memory");
    if (got == sv48) { // an unsupported mode leaves satp as it was
        g_satp_mode = kSatpModeSv48;
        g_direct_base = 0xFFFF800000000000ULL;
        g_mem.set_direct(g_direct_base);
        g_kernel_satp = sv48;
        g_mem.clip(1ULL << 47);
        hal::map_direct(g_mem, &g_kern_l3[256], kIdentityMax >> 30, g_ram_end, PageFmt{});
    } else {
        uint64_t top = first;
        g_mem.clip(256ULL << 30);
        hal::map_direct(g_mem, &top, kIdentityMax >> 30, g_ram_end, PageFmt{});
        for (size_t g = 0; g < 254; ++g) g_kern_l2[256 + g] = g_direct_l2[g];
        g_kern_l2[510] = kern_pte;
    }
    asm volatile("csrw satp, %0; sfence.vma" : : "r"(g_kernel_satp) : "memory");
    *reinterpret_cast<volatile uint64_t*>(phys_ptr(hal_boot_satp_pa)) = g_kernel_satp;
}

void init_mmu() {
    // Direct map L2[0]: 1 GiB MMIO [0x00000000, 0x40000000), supervisor-only (U=0, G=1).
    g_direct_l2[0] = make_pte(0x00000000, kPteV | kPteR | kPteW | kPteG | kPteA | kPteD);
    map_ram();

    g_kernel_satp = kSatpModeSv39 | (kern_phys(g_kern_l2) >> 12);
    map_all_ram();
    // Unimplemented ASID bits read back as zero.
    uint64_t probe = g_kernel_satp | (0xFFFFULL << 44);
    asm volatile("csrw satp, %1; csrr %0, satp" : "=r"(probe) : "r"(probe) : "memory");
    asm volatile("csrw satp, %0" : : "r"(g_kernel_satp) : "memory");
    asm volatile("sfence.vma" ::: "memory");
    g_asid_bits = 0;
    for (uint64_t a = (probe >> 44) & 0xFFFFu; a & 1u; a >>= 1) ++g_asid_bits;
    g_cpu[0].loaded_aspace = 0;
}

const hal::KernelCallbacks* g_callbacks = nullptr;

uint64_t* table_of(uint64_t e) { return reinterpret_cast<uint64_t*>(phys_ptr((e >> 10) << 12)); }

uint64_t asid_of(hal::AspaceId aspace) { return g_asid_bits ? aspace : 0u; }

uint64_t* zeroed_table() {
    const hal::PhysAddr pa = g_callbacks && g_callbacks->alloc_pt_page ? g_callbacks->alloc_pt_page() : 0;
    if (!pa) return nullptr;
    auto* t = reinterpret_cast<uint64_t*>(phys_ptr(pa));
    for (size_t i = 0; i < 512; ++i) t[i] = 0;
    return t;
}

void free_table(hal::PhysAddr pa) {
    if (g_callbacks && g_callbacks->free_pt_page) g_callbacks->free_pt_page(pa);
}

hal::AspaceId aspace_create() {
    const hal::AspaceId id = g_aspaces.alloc();
    if (id == hal::kInvalidAspace) return id;
    uint64_t* l2 = zeroed_table();
    uint64_t* l1 = l2 ? zeroed_table() : nullptr;
    uint64_t* l0 = l1 ? zeroed_table() : nullptr;
    const bool sv48 = g_satp_mode == kSatpModeSv48;
    uint64_t* root = !sv48 ? l2 : l0 ? zeroed_table() : nullptr;
    if (!l0 || !root) {
        if (l0) free_table(ptr_phys(l0));
        if (l1) free_table(ptr_phys(l1));
        if (l2) free_table(ptr_phys(l2));
        g_aspaces.release(id);
        return hal::kInvalidAspace;
    }
    if (!sv48) {
        for (size_t i = 256; i < 512; ++i) l2[i] = g_kern_l2[i];
    }
    // L2[64] (0x1000000000) -> L1 -> L0 for the private 2 MiB at the start of user space.
    l2[64] = make_pte(ptr_phys(l1), kPteV);
    l1[0] = make_pte(ptr_phys(l0), kPteV);
    if (sv48) {
        for (size_t i = 256; i < 512; ++i) root[i] = g_kern_l3[i];
        root[0] = make_pte(ptr_phys(l2), kPteV);
    }
    g_aspaces.get(id)->root = root;
    g_aspaces.get(id)->l2 = l2;
    return id;
}


// Returns the table behind non-leaf PTE `e`, allocating a zeroed one if requested.
uint64_t* next_table(uint64_t& e, bool allocate) {
    if ((e & kPteV) == 0) {
        if (!allocate || !g_callbacks || !g_callbacks->alloc_pt_page) return nullptr;
        const hal::PhysAddr pt_pa = g_callbacks->alloc_pt_page();
        if (pt_pa == 0) return nullptr;
        auto* p = reinterpret_cast<uint64_t*>(phys_ptr(pt_pa));
        for (size_t i = 0; i < 512; ++i) p[i] = 0;
        e = make_pte(static_cast<uintptr_t>(pt_pa), kPteV);
    }
    return reinterpret_cast<uint64_t*>(phys_ptr((e >> 10) << 12));
}

uint64_t* walk_or_alloc_pte(hal::AspaceId aspace, hal::VirtAddr va, bool allocate) {
    const AspaceRec* r = g_aspaces.get(aspace);
    if (!r) return nullptr;
    const uint64_t off = static_cast<uint64_t>(va - kUserVirtBase);
    const size_t l2_off = static_cast<size_t>(off >> 30); // 0 = user window, 1.. = device window
    const size_t l1_idx = static_cast<size_t>((off >> 21) & 0x1FFu);
    const size_t l0_idx = static_cast<size_t>((off >> 12) & 0x1FFu);
    uint64_t* l1 = next_table(r->l2[64 + l2_off], allocate);
    if (!l1) return nullptr;
    uint64_t* l0 = next_table(l1[l1_idx], allocate);
    return l0 ? &l0[l0_idx] : nullptr;
}

void aspace_destroy(hal::AspaceId aspace) {
    AspaceRec* r = g_aspaces.get(aspace);
    if (!r) return;
    // User window (root[64]) and device window: free every L0 and L1 below the root.
    for (size_t e = 64; e < kDevL2First + kDevL2Count; ++e) {
        if ((r->l2[e] & kPteV) == 0 || (r->l2[e] & (kPteR | kPteW | kPteX)) != 0) continue;
        uint64_t* l1 = table_of(r->l2[e]);
        for (size_t d = 0; d < 512; ++d) {
            if ((l1[d] & kPteV) != 0) free_table(static_cast<hal::PhysAddr>((l1[d] >> 10) << 12));
        }
        free_table(ptr_phys(l1));
    }
    if (r->root != r->l2) free_table(ptr_phys(r->root));
    free_table(ptr_phys(r->l2));
    g_aspaces.release(aspace);
    for (uint32_t c = 0; c < g_cpu.count(); ++c) {
        if (g_cpu[c].loaded_aspace == aspace) g_cpu[c].loaded_aspace = 0xFFFFFFFFu;
    }
    const uint64_t asid = asid_of(aspace);
    if (asid) asm volatile("sfence.vma zero, %0" : : "r"(asid) : "memory");
    else asm volatile("sfence.vma" ::: "memory");
}

bool aspace_query_page(hal::AspaceId aspace, hal::VirtAddr va, hal::PhysAddr* out_pa, uint32_t* out_flags) {
    if ((va & 0xFFF) != 0 || va < kUserVirtBase || va >= kDevVirtBase + kDevVirtSize) return false;
    const uint64_t* pte_ptr = walk_or_alloc_pte(aspace, va, false);
    if (!pte_ptr || (*pte_ptr & (kPteV | kPteU)) != (kPteV | kPteU)) return false;
    const uint64_t pte = *pte_ptr;
    if (out_pa) *out_pa = static_cast<hal::PhysAddr>((pte >> 10) << 12);
    if (out_flags) {
        uint32_t f = 0;
        if (pte & kPteR) f |= hal::kMapRead;
        if (pte & kPteW) f |= hal::kMapWrite;
        if (pte & kPteX) f |= hal::kMapExec;
        *out_flags = f;
    }
    return true;
}

// Publishes a changed page of r: invalidated here, stale on every other hart until it flushes the ASID.
void tlb_page_changed(AspaceRec* r, hal::AspaceId aspace, hal::VirtAddr va) {
    const uint64_t gen = hal::TlbGenerations::next();
    const uint64_t prev = __atomic_exchange_n(&r->tlb_gen, gen, __ATOMIC_ACQ_REL);
    asm volatile("sfence.vma %0, %1" : : "r"(va), "r"(asid_of(aspace)) : "memory");
    this_cpu().tlb.advance(aspace, prev, gen);
}

bool aspace_map_page(hal::AspaceId aspace, hal::VirtAddr va, hal::PhysAddr pa, uint32_t flags) {
    if ((va & 0xFFF) != 0 || (pa & 0xFFF) != 0) return false;
    if (va < kUserVirtBase || va >= kDevVirtBase + kDevVirtSize) return false;
    AspaceRec* r = g_aspaces.get(aspace);
    if (!r) return false;

    uint64_t* pte_ptr = walk_or_alloc_pte(aspace, va, flags != 0);
    if (!pte_ptr) return (flags == 0);
    if (flags == 0) {
        *pte_ptr = 0;
        tlb_page_changed(r, aspace, va);
        return true;
    }

    uint64_t pte_flags = kPteV | kPteU | kPteA | kPteD;
    if (flags & hal::kMapRead)  pte_flags |= kPteR;
    if (flags & hal::kMapWrite) pte_flags |= kPteW;
    if (flags & hal::kMapExec)  pte_flags |= kPteX;

    *pte_ptr = make_pte(static_cast<uintptr_t>(pa), pte_flags);
    tlb_page_changed(r, aspace, va);
    return true;
}

void aspace_switch(hal::AspaceId aspace) {
    Cpu& me = this_cpu();
    if (me.loaded_aspace == aspace) return;
    me.loaded_aspace = aspace;
    uint64_t satp = g_kernel_satp;
    const AspaceRec* r = g_aspaces.get(aspace);
    if (r) satp = g_satp_mode | (asid_of(aspace) << 44) | (ptr_phys(r->root) >> 12);
    asm volatile("csrw satp, %0" : : "r"(satp) : "memory");
    if (r && !g_asid_bits) {
        asm volatile("sfence.vma" ::: "memory");
    } else if (r && me.tlb.take(aspace, __atomic_load_n(&r->tlb_gen, __ATOMIC_ACQUIRE))) {
        const uint64_t asid = aspace;
        asm volatile("sfence.vma zero, %0" : : "r"(asid) : "memory");
    }
}

void phys_write(hal::PhysAddr pa, const void* src, size_t len) {
    auto* d = reinterpret_cast<uint8_t*>(phys_ptr(pa));
    const auto* s = static_cast<const uint8_t*>(src);
    for (size_t i = 0; i < len; ++i) d[i] = s[i];
}

void icache_sync(hal::PhysAddr, size_t) {
    register uintptr_t a0 asm("a0") = 0;
    register uintptr_t a1 asm("a1") = ~uintptr_t{0}; // all harts
    register uintptr_t a6 asm("a6") = 0;
    register uintptr_t a7 asm("a7") = 0x52464E43;
    asm volatile("fence rw, rw; fence.i; ecall" : "+r"(a0), "+r"(a1) : "r"(a6), "r"(a7) : "memory");
}

void phys_zero(hal::PhysAddr pa, size_t len) {
    auto* d = reinterpret_cast<uint8_t*>(phys_ptr(pa));
    for (size_t i = 0; i < len; ++i) d[i] = 0;
}

bool user_range_valid(hal::VirtAddr addr, size_t len) {
    const uintptr_t end = kUserVirtBase + kUserVirtSize;
    return addr >= kUserVirtBase && addr <= end && len <= end - addr;
}

bool translate_user_page(hal::VirtAddr va, bool write, hal::PhysAddr* out_pa) {
    Cpu& me = this_cpu();
    const hal::AspaceId aspace = me.loaded_aspace;
    if (va < kUserVirtBase || va >= kUserVirtBase + kUserVirtSize) return false;
    const uint64_t* pte_ptr = walk_or_alloc_pte(aspace, va & ~0xFFFULL, false);
    if (!pte_ptr) return false;
    const uint64_t pte = *pte_ptr;
    constexpr uint64_t kReq = (1ULL << 0) | (1ULL << 4); // V | U
    if ((pte & kReq) != kReq) return false;
    if (write && (pte & (1ULL << 2)) == 0) return false; // W
    *out_pa = ((pte >> 10) << 12) | (va & 0xFFFULL);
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
        size_t chunk = 4096u - static_cast<size_t>(va & 0xFFFULL);
        if (chunk > len - done) chunk = len - done;
        const auto* s = reinterpret_cast<const uint8_t*>(phys_ptr(pa));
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
        size_t chunk = 4096u - static_cast<size_t>(va & 0xFFFULL);
        if (chunk > len - done) chunk = len - done;
        auto* d = reinterpret_cast<uint8_t*>(phys_ptr(pa));
        for (size_t i = 0; i < chunk; ++i) d[i] = s[done + i];
        done += chunk;
    }
    return true;
}

struct TrapFrame {
    uintptr_t ra, sp, gp, tp, t0, t1, t2, s0, s1;
    uintptr_t a0, a1, a2, a3, a4, a5, a6, a7;
    uintptr_t s2, s3, s4, s5, s6, s7, s8, s9, s10, s11;
    uintptr_t t3, t4, t5, t6;
    uintptr_t sepc, sstatus, scause, stval;
};

static_assert(sizeof(TrapFrame) <= sizeof(hal::TaskContext), "TaskContext too small");
// g_callbacks declared above for dynamic Sv39 PT allocation.
alignas(16) const uint8_t g_zero_fpu[544]{};

void fpu_save(uint8_t* p) {
    uintptr_t fs = (1ULL << 13), fcsr = 0;
    asm volatile(
        "csrs sstatus, %[fs]\n"
        ".option push\n"
        ".option arch, +d\n"
        "fsd f0,   0(%[p])\n"  "fsd f1,   8(%[p])\n"  "fsd f2,  16(%[p])\n"  "fsd f3,  24(%[p])\n"
        "fsd f4,  32(%[p])\n"  "fsd f5,  40(%[p])\n"  "fsd f6,  48(%[p])\n"  "fsd f7,  56(%[p])\n"
        "fsd f8,  64(%[p])\n"  "fsd f9,  72(%[p])\n"  "fsd f10, 80(%[p])\n"  "fsd f11, 88(%[p])\n"
        "fsd f12, 96(%[p])\n"  "fsd f13,104(%[p])\n"  "fsd f14,112(%[p])\n"  "fsd f15,120(%[p])\n"
        "fsd f16,128(%[p])\n"  "fsd f17,136(%[p])\n"  "fsd f18,144(%[p])\n"  "fsd f19,152(%[p])\n"
        "fsd f20,160(%[p])\n"  "fsd f21,168(%[p])\n"  "fsd f22,176(%[p])\n"  "fsd f23,184(%[p])\n"
        "fsd f24,192(%[p])\n"  "fsd f25,200(%[p])\n"  "fsd f26,208(%[p])\n"  "fsd f27,216(%[p])\n"
        "fsd f28,224(%[p])\n"  "fsd f29,232(%[p])\n"  "fsd f30,240(%[p])\n"  "fsd f31,248(%[p])\n"
        "frcsr %[fcsr]\n"
        "sd %[fcsr], 256(%[p])\n"
        ".option pop\n"
        : [fcsr] "=&r"(fcsr)
        : [p] "r"(p), [fs] "r"(fs)
        : "memory");
}

void fpu_restore(const uint8_t* p) {
    uintptr_t fs = (1ULL << 13), fcsr = 0;
    asm volatile(
        "csrs sstatus, %[fs]\n"
        ".option push\n"
        ".option arch, +d\n"
        "fld f0,   0(%[p])\n"  "fld f1,   8(%[p])\n"  "fld f2,  16(%[p])\n"  "fld f3,  24(%[p])\n"
        "fld f4,  32(%[p])\n"  "fld f5,  40(%[p])\n"  "fld f6,  48(%[p])\n"  "fld f7,  56(%[p])\n"
        "fld f8,  64(%[p])\n"  "fld f9,  72(%[p])\n"  "fld f10, 80(%[p])\n"  "fld f11, 88(%[p])\n"
        "fld f12, 96(%[p])\n"  "fld f13,104(%[p])\n"  "fld f14,112(%[p])\n"  "fld f15,120(%[p])\n"
        "fld f16,128(%[p])\n"  "fld f17,136(%[p])\n"  "fld f18,144(%[p])\n"  "fld f19,152(%[p])\n"
        "fld f20,160(%[p])\n"  "fld f21,168(%[p])\n"  "fld f22,176(%[p])\n"  "fld f23,184(%[p])\n"
        "fld f24,192(%[p])\n"  "fld f25,200(%[p])\n"  "fld f26,208(%[p])\n"  "fld f27,216(%[p])\n"
        "fld f28,224(%[p])\n"  "fld f29,232(%[p])\n"  "fld f30,240(%[p])\n"  "fld f31,248(%[p])\n"
        "ld %[fcsr], 256(%[p])\n"
        "fscsr %[fcsr]\n"
        ".option pop\n"
        : [fcsr] "=&r"(fcsr)
        : [p] "r"(p), [fs] "r"(fs)
        : "memory");
}

using VectorState = hal::TaskContext::VectorState;
constexpr uintptr_t kVsInitial = 1UL << 9;
constexpr uintptr_t kVsMask = 3UL << 9;
size_t g_vlenb;

size_t vector_width() {
    size_t bytes;
    asm volatile("csrs sstatus, %1\n"
                 "csrr %0, 0xc22\n" // vlenb
                 "csrc sstatus, %1"
                 : "=&r"(bytes) : "r"(kVsMask) : "memory");
    return bytes;
}

// Whole-register transfers ignore vl and vtype (including vill), but honor
// vstart. Save it first, clear it for the transfers and restore it last.
void vector_save(VectorState& v) {
    auto* p = v.regs;
    asm volatile(
        ".option push\n.option arch, +v\n"
        "csrs sstatus, %[vs]\n"
        "csrrw %[start], vstart, zero\n"
        "csrr %[vl], vl\ncsrr %[type], vtype\ncsrr %[csr], vcsr\n"
        "vs8r.v v0, (%[p])\nadd %[p], %[p], %[step]\n"
        "vs8r.v v8, (%[p])\nadd %[p], %[p], %[step]\n"
        "vs8r.v v16, (%[p])\nadd %[p], %[p], %[step]\n"
        "vs8r.v v24, (%[p])\n"
        "csrw vstart, %[start]\n.option pop"
        : [p] "+&r"(p), [start] "=&r"(v.vstart), [vl] "=&r"(v.vl),
          [type] "=&r"(v.vtype), [csr] "=&r"(v.vcsr)
        : [vs] "r"(kVsMask), [step] "r"(8 * g_vlenb) : "memory");
    v.valid = true;
}

void vector_restore(const VectorState& v) {
    static const VectorState zero{};
    const auto& state = v.valid ? v : zero;
    const auto* p = state.regs;
    asm volatile(
        ".option push\n.option arch, +v\n"
        "csrs sstatus, %[vs]\ncsrw vstart, zero\n"
        "vl8re8.v v0, (%[p])\nadd %[p], %[p], %[step]\n"
        "vl8re8.v v8, (%[p])\nadd %[p], %[p], %[step]\n"
        "vl8re8.v v16, (%[p])\nadd %[p], %[p], %[step]\n"
        "vl8re8.v v24, (%[p])\n"
        "vsetvl zero, %[vl], %[type]\n"
        "csrw vcsr, %[csr]\ncsrw vstart, %[start]\n.option pop"
        : [p] "+&r"(p)
        : [vs] "r"(kVsMask), [step] "r"(8 * g_vlenb), [start] "r"(state.vstart),
          [vl] "r"(state.vl), [type] "r"(state.vtype), [csr] "r"(state.vcsr) : "memory");
}

void register_callbacks(const hal::KernelCallbacks* callbacks) {
    g_callbacks = callbacks;
    // ASID 0 belongs to the kernel; without ASIDs every switch flushes.
    g_aspaces.init(callbacks, phys_ptr, g_asid_bits ? (1u << g_asid_bits) - 1u : 0u);
}

void task_init_context(hal::TaskContext* ctx, hal::VirtAddr entry, hal::VirtAddr user_sp, hal::Word arg0) {
    auto* f = reinterpret_cast<TrapFrame*>(ctx->storage);
    auto* bytes = reinterpret_cast<uint8_t*>(f);
    for (size_t i = 0; i < sizeof(TrapFrame); ++i) bytes[i] = 0;
    ctx->fpu_valid = 0;
    ctx->vector.valid = false;
    f->sepc = entry;
    f->sp = user_sp;
    f->a0 = arg0;
    f->sstatus = (1ULL << 5) | (1ULL << 13); // SPIE=1, SPP=0, FS=Initial (FPU enabled)
    if (g_vlenb) {
        f->sstatus |= kVsInitial;
        // A signal handler can start in place without a scheduler switch.
        if (this_cpu().ctx == ctx) vector_restore(ctx->vector);
    }
}

// Saved user registers in report order for kernel fault logs.
constexpr hal::RegDesc kCtxRegs[] = {
    {"pc", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, sepc)), 8, hal::RegRole::kPc},
    {"sp", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, sp)), 8, hal::RegRole::kSp},
    {"s0", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, s0)), 8, hal::RegRole::kFp},
    {"ra", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, ra)), 8, hal::RegRole::kRa},
    {"gp", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, gp)), 8, hal::RegRole::kGp},
    {"tp", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, tp)), 8, hal::RegRole::kGp},
    {"t0", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, t0)), 8, hal::RegRole::kGp},
    {"t1", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, t1)), 8, hal::RegRole::kGp},
    {"t2", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, t2)), 8, hal::RegRole::kGp},
    {"s1", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, s1)), 8, hal::RegRole::kGp},
    {"a0", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, a0)), 8, hal::RegRole::kGp},
    {"a1", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, a1)), 8, hal::RegRole::kGp},
    {"a2", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, a2)), 8, hal::RegRole::kGp},
    {"a3", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, a3)), 8, hal::RegRole::kGp},
    {"a4", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, a4)), 8, hal::RegRole::kGp},
    {"a5", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, a5)), 8, hal::RegRole::kGp},
    {"a6", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, a6)), 8, hal::RegRole::kGp},
    {"a7", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, a7)), 8, hal::RegRole::kGp},
    {"s2", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, s2)), 8, hal::RegRole::kGp},
    {"s3", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, s3)), 8, hal::RegRole::kGp},
    {"s4", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, s4)), 8, hal::RegRole::kGp},
    {"s5", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, s5)), 8, hal::RegRole::kGp},
    {"s6", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, s6)), 8, hal::RegRole::kGp},
    {"s7", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, s7)), 8, hal::RegRole::kGp},
    {"s8", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, s8)), 8, hal::RegRole::kGp},
    {"s9", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, s9)), 8, hal::RegRole::kGp},
    {"s10", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, s10)), 8, hal::RegRole::kGp},
    {"s11", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, s11)), 8, hal::RegRole::kGp},
    {"t3", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, t3)), 8, hal::RegRole::kGp},
    {"t4", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, t4)), 8, hal::RegRole::kGp},
    {"t5", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, t5)), 8, hal::RegRole::kGp},
    {"t6", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, t6)), 8, hal::RegRole::kGp},
    {"sstatus", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, sstatus)), 8, hal::RegRole::kStatus, 0},
};
bool ctx_reg(const hal::TaskContext* ctx, uint32_t idx, hal::CtxReg& out) {
    return hal::ctx_reg_from_table(kCtxRegs, sizeof(kCtxRegs) / sizeof(kCtxRegs[0]), ctx, idx, out);
}
bool ctx_set_reg(hal::TaskContext* ctx, uint32_t idx, hal::Word value) {
    return hal::ctx_set_reg_from_table(kCtxRegs, sizeof(kCtxRegs) / sizeof(kCtxRegs[0]), ctx, idx, value);
}

hal::Word ctx_get_retval(const hal::TaskContext* ctx) {
    return reinterpret_cast<const TrapFrame*>(ctx)->a0;
}

void ctx_set_retval(hal::TaskContext* ctx, hal::Word value) {
    reinterpret_cast<TrapFrame*>(ctx)->a0 = value;
}

void task_grant_io(hal::TaskContext* /*ctx*/) {}

void ctx_store(hal::TaskContext* ctx) {
    if (!ctx || this_cpu().ctx != ctx) return;
    fpu_save(ctx->fpu);
    ctx->fpu_valid = 1;
    auto* frame = reinterpret_cast<TrapFrame*>(ctx->storage);
    if (g_vlenb && (frame->sstatus & kVsMask) == kVsMask) {
        vector_save(ctx->vector);
        frame->sstatus &= ~kVsInitial; // Dirty -> Clean
    }
}

void ctx_load(const hal::TaskContext* ctx) {
    if (!ctx || this_cpu().ctx != ctx) return;
    fpu_restore(ctx->fpu_valid ? ctx->fpu : g_zero_fpu);
    if (g_vlenb) vector_restore(ctx->vector);
}

void ctx_set_tls(hal::TaskContext* ctx, hal::Word tls) { reinterpret_cast<TrapFrame*>(ctx->storage)->tp = tls; }
hal::Word ctx_get_tls(const hal::TaskContext* ctx) {
    return static_cast<hal::Word>(reinterpret_cast<const TrapFrame*>(ctx->storage)->tp);
}

void task_set_current(hal::TaskContext* ctx, hal::AspaceId aspace) {
    Cpu& me = this_cpu();
    const bool changed = me.ctx != ctx;
    if (changed) ctx_store(me.ctx);
    if (!ctx) {
        me.ctx = nullptr;
        me.task = nullptr;
        me.aspace = hal::kInvalidAspace;
        aspace_switch(hal::kInvalidAspace);
        return;
    }
    me.ctx = ctx;
    if (changed) ctx_load(ctx);
    me.task = reinterpret_cast<TrapFrame*>(ctx->storage);
    me.aspace = aspace;
    aspace_switch(aspace);
}

[[noreturn]] void task_run_current() {
    Cpu& me = this_cpu();
    aspace_switch(me.aspace);
    // irq_enable programs the boot hart's PLIC context even if the driver
    // runs on another hart. SEIE is local to the receiving hart.
    const uintptr_t external = me.id == 0 ? kSieSeie : 0;
    asm volatile("csrs sie, %0" : : "r"(kSieStie | kSieSsie | external));
    hal_enter_user_mode_asm(me.task, me.stack_top);
}

uint32_t pci_read32(uint8_t bus, uint8_t slot, uint8_t func, uint16_t offset) {
    if (bus >= g_hw.ecam_buses || slot >= 32 || func >= 8 || offset >= 0x1000u) return 0xFFFFFFFFu;
    const uintptr_t addr = phys_ptr(g_hw.ecam_base | (static_cast<uintptr_t>(bus) << 20) |
                           (static_cast<uintptr_t>(slot) << 15) |
                           (static_cast<uintptr_t>(func) << 12) |
                           (static_cast<uintptr_t>(offset) & 0xFFCu));
    return abi::le32_to_cpu(*reinterpret_cast<const volatile uint32_t*>(addr));
}

void pci_write32(uint8_t bus, uint8_t slot, uint8_t func, uint16_t offset, uint32_t val) {
    if (bus >= g_hw.ecam_buses || slot >= 32 || func >= 8 || offset >= 0x1000u) return;
    const uintptr_t addr = phys_ptr(g_hw.ecam_base | (static_cast<uintptr_t>(bus) << 20) |
                           (static_cast<uintptr_t>(slot) << 15) |
                           (static_cast<uintptr_t>(func) << 12) |
                           (static_cast<uintptr_t>(offset) & 0xFFCu));
    *reinterpret_cast<volatile uint32_t*>(addr) = abi::cpu_to_le32(val);
}

const char* cpu_start(hal::CpuId target_cpu, void (*entry)(hal::CpuId cpu_id)) {
    if (target_cpu == 0 || !g_cpu.has(target_cpu)) return "unknown CPU";
    Cpu& c = g_cpu[target_cpu];
    c.entry = entry;
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
    register uintptr_t a0 asm("a0") = c.hw_id;
    register uintptr_t a1 asm("a1") = hal_secondary_start_pa;
    register uintptr_t a2 asm("a2") = reinterpret_cast<uintptr_t>(&c);
    register uintptr_t a6 asm("a6") = 0;
    register uintptr_t a7 asm("a7") = 0x48534D;
    asm volatile("ecall" : "+r"(a0), "+r"(a1) : "r"(a2), "r"(a6), "r"(a7) : "memory");
    return a0 == 0 ? nullptr : "refused by SBI hart_start";
}

void ipi_send(hal::CpuId target_cpu) {
    if (!g_cpu.has(target_cpu)) return;
    register uintptr_t a0 asm("a0") = 1; // hart mask, relative to the base in a1
    register uintptr_t a1 asm("a1") = g_cpu[target_cpu].hw_id;
    register uintptr_t a6 asm("a6") = 0;
    register uintptr_t a7 asm("a7") = 0x735049;
    asm volatile("ecall" : "+r"(a0), "+r"(a1) : "r"(a6), "r"(a7) : "memory");
}

[[noreturn]] void halt() {
    for (;;) asm volatile("wfi");
}

[[noreturn]] void cpu_idle() {
    asm volatile("csrs sie, %0" : : "r"(kSieSsie));
    asm volatile("csrs sstatus, %0" : : "r"(kSstatusSie));
    for (;;) asm volatile("wfi");
}

void wait_for_interrupt() {
    // WFI observes individually enabled interrupts even with SIE clear.
    // Unmask only after waking so a pending IRQ cannot race the wait.
    asm volatile("wfi; csrs sstatus, %0; csrc sstatus, %0" : : "r"(kSstatusSie) : "memory");
}

[[noreturn]] void shutdown() {
    register uintptr_t a0 asm("a0") = 0;
    register uintptr_t a1 asm("a1") = 0;
    register uintptr_t a6 asm("a6") = 0;
    register uintptr_t a7 asm("a7") = 0x53525354;
    asm volatile("ecall" : "+r"(a0), "+r"(a1) : "r"(a6), "r"(a7) : "memory");
    halt();
}

} // namespace

extern "C" void hal_trap_handler(TrapFrame* frame) {
    Cpu& me = this_cpu();
    const bool from_user = (frame->sstatus & (1ULL << 8)) == 0;
    if (from_user && me.task) *me.task = *frame;
    TrapFrame* caller = from_user ? me.task : nullptr;

    if (frame->scause == kScauseSSoft) {
        asm volatile("csrc sip, %0" : : "r"(kSieSsie));
        if (g_callbacks && g_callbacks->on_ipi) {
            g_callbacks->on_ipi(me.id);
        }
        if (from_user && me.task) *frame = *me.task;
        return;
    }

    if (frame->scause == kScauseSExt) {
        auto* claim = reinterpret_cast<volatile uint32_t*>(plic_context_regs() + 4);
        const uint32_t irq = *claim;
        if (irq != 0) {
            // Mask level-triggered IRQ until user driver clears device & calls kIrqWait.
            *reinterpret_cast<volatile uint32_t*>(plic_enable_word(irq)) &= ~(1u << (irq % 32));
        }
        *claim = irq; // before the callback, which may switch to another task
        if (irq != 0 && g_callbacks && g_callbacks->on_irq) g_callbacks->on_irq(irq);
        if (from_user && me.task) *frame = *me.task;
        return;
    }

    if (frame->scause == kScauseSTimer) {
        if (g_callbacks && g_callbacks->on_timer_tick) g_callbacks->on_timer_tick();
        if (from_user && me.task) *frame = *me.task;
        return;
    }

    if (frame->scause == kScauseUmodeEcall) {
        if (caller) caller->sepc += 4;
        else frame->sepc += 4;
        if (g_callbacks && g_callbacks->on_syscall) {
            intptr_t res = g_callbacks->on_syscall(frame->a7, frame->a0, frame->a1, frame->a2);
            if (caller && me.task == caller) caller->a0 = static_cast<uintptr_t>(res);
            else if (!caller) frame->a0 = static_cast<uintptr_t>(res);
        } else if (caller && me.task == caller) {
            caller->a0 = static_cast<uintptr_t>(-1);
        }
        if (from_user && me.task) *frame = *me.task;
        return;
    }

    if (!from_user) halt();

    if (frame->scause == 3 && caller && g_callbacks && g_callbacks->on_debug_trap(hal::DebugTrap::kBreakpoint)) {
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
    asm volatile("mv tp, %0" : : "r"(cpu));
    asm volatile("sfence.vma" ::: "memory");
    asm volatile("csrw satp, %0" : : "r"(g_kernel_satp) : "memory");
    asm volatile("sfence.vma" ::: "memory");
    asm volatile("csrw sscratch, zero");
    asm volatile("csrw stvec, %0" : : "r"(reinterpret_cast<uintptr_t>(hal_trap_entry)));

    // Different VLENs cannot share a register image. Never schedule this hart.
    if (g_vlenb && vector_width() != g_vlenb) halt();

    // The secondary waits for the boot hart's ping before its first task.
    asm volatile("csrs sie, %0" : : "r"(kSieSsie) : "memory");
    asm volatile("csrw scounteren, %0" : : "r"(2UL));
    cpu->entry(cpu->id);
    cpu_idle();
}

extern "C" [[noreturn]] void hal_main(uintptr_t hart_id, uintptr_t dtb_addr) {
    init_cpu_record(g_cpu[0], 0, hart_id);
    asm volatile("mv tp, %0" : : "r"(&g_cpu[0]));

    discover(hart_id, dtb_addr);
    init_mmu();
    init_cpu_records(phys_ptr(dtb_addr)); // may be beyond the identity map

    asm volatile("csrw sscratch, zero");
    asm volatile("csrw stvec, %0" : : "r"(reinterpret_cast<uintptr_t>(hal_trap_entry)));

    if (g_hw.vector) {
        const size_t width = vector_width();
        if (width >= 16 && width <= VectorState::kMaxBytes) g_vlenb = width;
    }

    const uint32_t mod_count = hal::fill_boot_modules(g_boot_modules);

    const hal::HalOps ops{
        .console_putc = console_putc,
        .console_write = console_write,
        .console_write_screen = nullptr,
        .timer_now = timer_now,
        .timer_set_next = timer_set_next,
        .rtc_read_epoch = riscv::kBoard.rtc_secs,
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
        .aspace_query_page = aspace_query_page,
        .rtc_unix_secs = riscv::kBoard.rtc_secs,
        .wait_for_interrupt = wait_for_interrupt,
        .cpu_topology = cpu_topology,
    };

    hal::BootInfo boot{
        .abi_version = hal::kAbiVersion,
        .word_bits = static_cast<uint32_t>(sizeof(hal::Word) * 8),
        .boot_cpu_id = 0,
        .page_size = 4096,
        .platform_blob = static_cast<hal::PhysAddr>(dtb_addr),
        .timer_freq_hz = g_hw.timer_hz,
        .user_vbase = kUserVirtBase,
        .user_vsize = kUserVirtSize,
        .mem_regions = g_mem.begin(),
        .mem_region_count = g_mem.count(),
        .modules = g_boot_modules,
        .module_count = mod_count,
        .cpu_count = g_cpu.count(),
        .cpu_features = riscv::user_features(g_hw.cpu_features, g_vlenb),
        .console_kind = g_hw.uart.console_kind(),
        .console_io_port = 0,
        .console_irq = g_hw.uart.irq,
        .reserved_pad = 0,
        .console_phys = g_hw.uart.base,
        .blk_mmio_phys = 0,
        .net_mmio_phys = 0,
        .blk_io_port = 0,
        .net_io_port = 0,
        .blk_irq = 0,
        .net_irq = 0,
        .arch_name = "riscv64",
        .platform_name = riscv::kBoard.name,
        .dev_vbase = kDevVirtBase,
        .dev_vsize = kDevVirtSize,
        .phys_map_base = g_direct_base,
        .cmdline = hal::fdt::bootargs(phys_ptr(dtb_addr)),
    };

    if (riscv::kBoard.devices) riscv::kBoard.devices(boot);

    asm volatile("csrw scounteren, %0" : : "r"(2UL)); // programs may read the timer
    kern_main(ops, boot);
}

uintptr_t riscv::phys_ptr(uint64_t pa) { return ::phys_ptr(pa); }
