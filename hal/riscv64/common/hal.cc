// RISC-V 64-bit HAL for all boards (SBI, PLIC, 16550 UART, Sv39/Sv48, PCIe ECAM); see platform.h for the board
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "hal/hal.h"
#include "hw/uart16550.h"
#include "platform.h"
#include "../../common/aspace_registry.h"
#include "../../common/boot_mods.h"
#include "../../common/fdt_cpus.h"
#include "../../common/direct_map.h"
#include "../../common/percpu.h"
#include "../../common/riscv_hyp.h"
#include "../../common/sbi.h"
#include "../../common/usercopy.h"

extern "C" {
extern char _kernel_start[];
extern char _data_start[];
extern char _kernel_end[];

void hal_trap_entry();
extern const uint64_t hal_secondary_start_pa;
extern const uint64_t hal_boot_satp_pa;
extern const uint64_t hal_kernel_phys_offset;
extern const uint64_t hal_kernel_phys_start_pa;
extern const uint64_t hal_boot_data_start_pa;
extern const uint64_t hal_boot_data_end_pa;
intptr_t hal_s3_sbi_enter(void* ctx, uint64_t ctx_pa, uintptr_t eid, uintptr_t fid, uint32_t type);
int32_t hal_s4_snapshot_enter(void* ctx);
void hal_s4_resume_entry();
extern const uint8_t hal_s4_restore_trampoline_start[];
extern const uint8_t hal_s4_restore_trampoline_end[];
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
constexpr size_t    kUserL2First  = kUserVirtBase >> 30;
constexpr size_t    kUserL2Count  = 128;                   // 128 GiB per process, L1/L0 tables allocated on demand
constexpr size_t    kUserVirtSize = kUserL2Count << 30;
constexpr size_t    kDevL2First   = kUserL2First + kUserL2Count; // Device-mapping window (PCI BARs) after the user window
constexpr size_t    kDevL2Count   = 16;                    // 16 GiB, L1/L0 tables allocated on demand
constexpr uintptr_t kDevVirtBase  = kUserVirtBase + kUserVirtSize;
constexpr size_t    kDevVirtSize  = kDevL2Count << 30;
static_assert(kDevL2First + kDevL2Count <= 256, "the lower half of Sv39 ends at 256 GiB");
static_assert(kDevVirtBase - 4096 == abi::kVdsoClockAddr, "programs read the vDSO page at the top of the user window");

riscv::Platform g_hw;
uint64_t g_kernel_satp = 0;
hal::PlatformDevice g_fdt_devs[24]{};
size_t g_fdt_dev_count = 0;
hal::fdt::DiscoveredSimpleFb g_fdt_fb{};
hal::AcpiInfo g_acpi{};
bool g_have_acpi = false;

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
    bool started = false;
    volatile uint32_t ap_entered = 0;
    void* guest = nullptr; // the vCPU whose translations the TLB holds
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

// Per-process Sv39 root table; the user window's first L1 and L0 hang off l2[kUserL2First].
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

// RISC-V AIA (APLIC + S-mode IMSIC) support (SpacemiT K3, etc.).
inline void imsic_csr_write(uint64_t sel, uint64_t val) {
    asm volatile("csrw 0x150, %0\ncsrw 0x151, %1" :: "r"(sel), "r"(val) : "memory");
}
inline uint64_t imsic_csr_read(uint64_t sel) {
    uint64_t val = 0;
    asm volatile("csrw 0x150, %1\ncsrr %0, 0x151" : "=r"(val) : "r"(sel) : "memory");
    return val;
}
void imsic_init_hart() {
    if (!g_hw.aplic_base || !g_hw.aplic_msi) return;
    imsic_csr_write(0x70u, 1u); // EIDELIVERY = 1 (enable delivery)
    imsic_csr_write(0x72u, 0u); // EITHRESHOLD = 0 (accept all priorities)
}
void aplic_init() {
    if (!g_hw.aplic_base) return;
    auto* const aplic = reinterpret_cast<volatile uint32_t*>(phys_ptr(g_hw.aplic_base));
    if (g_hw.aplic_msi) {
        aplic[0] = (1u << 8u) | (1u << 2u); // domaincfg: IE=1, DM=1 (MSI mode)
        imsic_init_hart();
    } else {
        aplic[0] = (1u << 8u); // domaincfg: IE=1, DM=0 (direct mode)
        auto* const idc = reinterpret_cast<volatile uint32_t*>(phys_ptr(g_hw.aplic_base + 0x4000u + g_hw.boot_hart_idx * 0x20u));
        idc[0] = 1u; // idelivery = 1
        idc[2] = 0u; // ithreshold = 0
    }
    asm volatile("fence iorw, iorw" ::: "memory");
}

bool irq_enable(hal::IrqId irq) {
    if (g_hw.aplic_base) {
        if (irq == 0 || irq > g_hw.aplic_irqs) return false;
        auto* const aplic = reinterpret_cast<volatile uint32_t*>(phys_ptr(g_hw.aplic_base));
        aplic[irq] = 4u; // sourcecfg[irq] = LEVEL1 (active-high level)
        if (g_hw.aplic_msi) {
            // target[irq]: hart_index in bits 31:18, EIID in bits 10:0.
            aplic[(0x3000u / 4u) + irq] = (g_hw.boot_hart_idx << 18u) | (irq & 0x7ffu);
            const uint64_t eie_sel = 0xC0u + (irq / 64u) * 2u; // RV64 EIE[2*k]
            imsic_csr_write(eie_sel, imsic_csr_read(eie_sel) | (1ULL << (irq % 64u)));
        } else {
            aplic[(0x3000u / 4u) + irq] = (g_hw.boot_hart_idx << 18u) | 1u; // IPRIO = 1
        }
        aplic[0x1EDCu / 4u] = irq; // setienum
        asm volatile("fence iorw, iorw" ::: "memory");
        return true;
    }
    if (irq == 0 || irq > g_hw.plic_irqs) return false;
    *reinterpret_cast<volatile uint32_t*>(phys_ptr(g_hw.plic_base + irq * 4)) = 1;
    *reinterpret_cast<volatile uint32_t*>(plic_enable_word(irq)) |= (1u << (irq % 32));
    *reinterpret_cast<volatile uint32_t*>(plic_context_regs()) = 0;
    return true;
}

uintptr_t g_dtb = 0; // physical

// Finds the devices and the RAM, less what the firmware, the kernel image and the device tree take.
void discover(uint64_t hart_id, uintptr_t dtb_addr) {
    g_hw = riscv::kBoard.defaults;
    g_mem.clear();
    // Up to the image end, rounded to the 2 MiB kernel mapping granule.
    const uintptr_t image_end = (kern_phys(_kernel_end) + 0x1FFFFFu) & ~uintptr_t{0x1FFFFF};

    hal::fdt::FdtView fdt;
    const bool described = hal::fdt::FdtView::parse(phys_ptr(dtb_addr), fdt);
    if (described) {
        g_dtb = dtb_addr;
        riscv::read_platform(fdt, hart_id, g_hw, riscv::kBoard.node,
                             [](uint64_t base, uint64_t size) { g_mem.add(base, size); });
    }
    // Check for direct ACPI RSDP in dtb_addr ("RSD PTR ") or UEFI /chosen properties.
    uint64_t rsdp_pa = 0;
    if (!described && dtb_addr != 0) {
        const auto* p = reinterpret_cast<const uint8_t*>(phys_ptr(dtb_addr));
        if (memcmp(p, "RSD PTR ", 8) == 0) {
            rsdp_pa = dtb_addr;
        }
    } else if (described) {
        uint64_t systab_pa = 0;
        fdt.walk([&](const hal::fdt::Node& n) {
            if (n.depth == 1 && hal::fdt::detail::str_eq(n.name, "chosen")) {
                if (!rsdp_pa) rsdp_pa = n.prop_u64("acpi-rsdp", 0u);
                if (!systab_pa) systab_pa = n.prop_u64("linux,uefi-system-table", 0u);
            }
        });
        if (!rsdp_pa && systab_pa) rsdp_pa = hal::acpi_find_rsdp_efi(systab_pa, static_cast<uintptr_t>(g_direct_base));
    }
    if (rsdp_pa) {
        g_have_acpi = riscv::read_platform_acpi(rsdp_pa, static_cast<uintptr_t>(g_direct_base), hart_id, g_hw, g_acpi);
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
    using namespace hw;
    // Bounded, so that a UART that does not answer cannot stop the boot.
    for (uint32_t i = 0; i < 1000000u && (uart_read(kUartLsr) & kUartLsrThre) == 0; ++i) {
    }
    uart_write(kUartThr, static_cast<uint8_t>(c));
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
constexpr uint64_t kPtePpnMask = (1ULL << 44) - 1u; // Sv39/Sv48 PPN bits [53:10]
// T-Head XTheadMae leaf PTE attributes (bits 63:59): SO=63, C=62, B=61, SH=60.
constexpr uint64_t kTheadSo = 1ULL << 63; // Strongly Ordered (MMIO)
constexpr uint64_t kTheadNc = (1ULL << 61) | (1ULL << 60); // Non-cacheable, Bufferable, Shareable (DMA / WC)
constexpr uint64_t kTheadCache = (1ULL << 62) | (1ULL << 61) | (1ULL << 60); // Cacheable, Bufferable, Shareable
constexpr uint64_t kTheadMask = 0x1FULL << 59;

constexpr uint64_t kMega = 0x200000ULL, kGiga = 1ULL << 30;
constexpr uint64_t kRamPteBase = kPteV | kPteR | kPteW | kPteX | kPteG | kPteA | kPteD; // supervisor only

uint64_t pte_phys(uint64_t pte) { return ((pte >> 10) & kPtePpnMask) << 12; }
uint64_t ram_pte_flags() { return kRamPteBase | (g_hw.thead_mae ? kTheadCache : 0ULL); }
uint64_t mmio_pte_flags() { return kPteV | kPteR | kPteW | kPteG | kPteA | kPteD | (g_hw.thead_mae ? kTheadSo : 0ULL); }
uint64_t g_ram_end = 0; // end of the identity-mapped RAM

// Populates g_direct_l2 for RAM up to 64 GiB (mapped in the upper half at g_direct_base + pa).
void map_ram() {
    const uint64_t end = g_hw.ram_end < kIdentityMax ? g_hw.ram_end : kIdentityMax;
    const uint64_t first = g_hw.ram_base & ~(kGiga - 1u), usable = g_hw.ram_base + riscv::kBoard.firmware_size;
    const uint64_t ram_flags = ram_pte_flags();
    g_ram_end = end;
    g_direct_l2[first >> 30] = make_pte(kern_phys(g_kern_l1), kPteV);
    for (size_t i = 0; i < 512 && first + i * kMega < end; ++i) {
        if (first + i * kMega >= usable) g_kern_l1[i] = make_pte(first + i * kMega, ram_flags);
    }
    for (uint64_t pa = first + kGiga; pa < end; pa += kGiga) {
        if (end - pa >= kGiga) {
            g_direct_l2[pa >> 30] = make_pte(pa, ram_flags);
            continue;
        }
        auto* l1 = static_cast<uint64_t*>(g_mem.alloc(4096, end));
        if (!l1) break;
        for (size_t i = 0; i < 512 && pa + i * kMega < end; ++i) l1[i] = make_pte(pa + i * kMega, ram_flags);
        g_direct_l2[pa >> 30] = make_pte(ptr_phys(l1), kPteV);
    }
    // Some SoCs (JH7110) expose an uncached alias of DRAM at pa + offset.
    // Map it into the kernel identity/direct maps so copy_to/from_user and
    // device DMA share the same uncached view of kMapWc pages.
    const uint64_t uoff = riscv::kBoard.uncached_dram_offset;
    if (uoff && (uoff & (kGiga - 1u)) == 0 && (first & (kGiga - 1u)) == 0) {
        const uint64_t alias_end = (end + kGiga - 1u) & ~(kGiga - 1u);
        for (uint64_t pa = first; pa < alias_end; pa += kGiga) {
            const uint64_t alias = pa + uoff;
            if (alias < kIdentityMax && (alias >> 30) < 512 && !g_direct_l2[alias >> 30])
                g_direct_l2[alias >> 30] = make_pte(alias, ram_flags);
        }
    }
}

// Numbers the harts, the boot hart first, and allocates their records.
void init_cpu_records(uintptr_t dtb_addr) {
    hal::fdt::FdtView fdt;
    if (hal::fdt::FdtView::parse(dtb_addr, fdt)) {
        const uint32_t cap = hal::fdt::count_cpus(fdt) + 1u;
        auto* nodes = static_cast<hal::fdt::CpuNode*>(
            g_mem.alloc(cap * sizeof(hal::fdt::CpuNode), g_ram_end));
        if (nodes) {
            const uint32_t n = hal::fdt::list_cpus(fdt, g_cpu[0].hw_id, nodes, cap);
            g_cpu[0].topo = nodes[0].topo;
            (void)g_cpu.grow(n, g_mem, g_ram_end, [&](uint32_t c, Cpu& rec) {
                init_cpu_record(rec, c, nodes[c].hw_id);
                rec.topo = nodes[c].topo;
            });
        }
    }
    if (g_have_acpi && g_cpu.count() <= 1u && g_acpi.arch_cpu_count > 1u) {
        const uint64_t boot_hart = g_cpu[0].hw_id;
        uint64_t ordered[hal::AcpiInfo::kMaxArchCpus]{};
        ordered[0] = boot_hart;
        uint32_t next_idx = 1u;
        for (uint32_t i = 0; i < g_acpi.arch_cpu_count && next_idx < hal::AcpiInfo::kMaxArchCpus; ++i) {
            if (g_acpi.arch_cpu_ids[i] != boot_hart) ordered[next_idx++] = g_acpi.arch_cpu_ids[i];
        }
        (void)g_cpu.grow(next_idx, g_mem, g_ram_end, [&](uint32_t c, Cpu& rec) {
            init_cpu_record(rec, c, ordered[c]);
            rec.topo = hal::CpuTopology{.hw_id = ordered[c], .package = 0, .die = 0, .core = c, .thread = 0, .node = 0, .valid = 1};
        });
    }
}

bool cpu_topology(hal::CpuTopology* out) {
    const Cpu& me = this_cpu();
    *out = me.topo;
    if (!out->valid) {
        *out = hal::CpuTopology{.hw_id = me.hw_id, .package = 0, .die = 0,
                                .core = me.id, .thread = 0, .node = 0, .valid = 1};
    }
    return true;
}

struct PageFmt {
    static constexpr bool kGiant = true;
    uint64_t table(uint64_t pa) const { return make_pte(pa, kPteV); }
    uint64_t phys(const uint64_t* t) const { return ptr_phys(t); }
    uint64_t block(uint64_t pa) const { return make_pte(pa, ram_pte_flags()); }
    bool valid(uint64_t e) const { return (e & kPteV) != 0; }
    uint64_t* next(uint64_t e) const {
        return (e & (kPteV | kPteR | kPteX)) == kPteV ? reinterpret_cast<uint64_t*>(phys_ptr(pte_phys(e))) : nullptr;
    }
};

// Maps all RAM above g_direct_base and the kernel image at 0xFFFFFFFF80000000 (Sv48 if supported, else Sv39).
void map_all_ram() {
    const uint64_t kern_giga = g_hw.ram_base & ~(kGiga - 1u);
    const uint64_t kern_pte = make_pte(kern_giga, ram_pte_flags());
    g_kern_l2_hi[510] = kern_pte; // 0xFFFFFFFF80000000..0xFFFFFFFFBFFFFFFF
    g_kern_l3[511] = make_pte(kern_phys(g_kern_l2_hi), kPteV);
    const uint64_t first = make_pte(kern_phys(g_direct_l2), kPteV);
    g_kern_l3[256] = first;

    if (riscv::kBoard.sv39_only) {
        for (size_t g = 0; g < 254; ++g) g_kern_l2[256 + g] = g_direct_l2[g];
        g_kern_l2[510] = kern_pte;
        asm volatile("csrw satp, %0; sfence.vma" : : "r"(g_kernel_satp) : "memory");
        *reinterpret_cast<volatile uint64_t*>(phys_ptr(hal_boot_satp_pa)) = g_kernel_satp;
        return;
    }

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
    // All 1 GiB slots below RAM are supervisor-only identity MMIO (UARTs, PLIC, ...).
    const uint64_t mmio_flags = mmio_pte_flags();
    const uint64_t mmio_gibs = g_hw.ram_base >> 30;
    for (uint64_t slot = 0; slot < mmio_gibs && slot < 512; ++slot)
        g_direct_l2[slot] = make_pte(slot << 30, mmio_flags);
    // A PCIe ECAM above the first GiB (VisionFive 2 pcie0 at 0x9_40000000) gets its own slot.
    if (g_hw.ecam_buses != 0 && g_hw.ecam_base >= kGiga) {
        const uint64_t slot = g_hw.ecam_base >> 30;
        if (slot < 512u) g_direct_l2[slot] = make_pte(g_hw.ecam_base & ~(kGiga - 1u), mmio_flags);
    }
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

uint64_t* table_of(uint64_t e) { return reinterpret_cast<uint64_t*>(phys_ptr(pte_phys(e))); }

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
    // L2 -> L1 -> L0 for the private 2 MiB at the start of user space.
    l2[kUserL2First] = make_pte(ptr_phys(l1), kPteV);
    l1[0] = make_pte(ptr_phys(l0), kPteV);
    if (sv48) {
        for (size_t i = 256; i < 512; ++i) root[i] = g_kern_l3[i];
        root[0] = make_pte(ptr_phys(l2), kPteV);
    }
    AspaceRec* rec = g_aspaces.get(id);
    rec->root = root;
    rec->l2 = l2;
    __atomic_store_n(&rec->tlb_gen, hal::TlbGenerations::next(), __ATOMIC_RELEASE);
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
        __atomic_store_n(&e, make_pte(static_cast<uintptr_t>(pt_pa), kPteV), __ATOMIC_RELEASE);
    }
    return reinterpret_cast<uint64_t*>(phys_ptr(pte_phys(e)));
}

// Publishes a changed page of r: invalidated here, stale on every other hart until it flushes the ASID.
void tlb_page_changed(AspaceRec* r, hal::AspaceId aspace, hal::VirtAddr va) {
    const uint64_t gen = hal::TlbGenerations::next();
    const uint64_t prev = __atomic_exchange_n(&r->tlb_gen, gen, __ATOMIC_ACQ_REL);
    asm volatile("sfence.vma %0, %1" : : "r"(va), "r"(asid_of(aspace)) : "memory");
    this_cpu().tlb.advance(aspace, prev, gen);
}

uint64_t* walk_or_alloc_l1_entry(hal::AspaceId aspace, hal::VirtAddr va, bool allocate) {
    const AspaceRec* r = g_aspaces.get(aspace);
    if (!r) return nullptr;
    const uint64_t off = static_cast<uint64_t>(va - kUserVirtBase);
    const size_t l2_off = static_cast<size_t>(off >> 30); // user window, then device window
    const size_t l1_idx = static_cast<size_t>((off >> 21) & 0x1FFu);
    uint64_t* l1 = next_table(r->l2[kUserL2First + l2_off], allocate);
    return l1 ? &l1[l1_idx] : nullptr;
}

bool split_huge_l1(AspaceRec* r, hal::AspaceId aspace, uint64_t& l1e, hal::VirtAddr va) {
    if (!g_callbacks || !g_callbacks->alloc_pt_page) return false;
    const hal::PhysAddr pt_pa = g_callbacks->alloc_pt_page();
    if (pt_pa == 0) return false;
    const uint64_t base_pa = pte_phys(l1e);
    const uint64_t leaf_flags = l1e & ~(((1ULL << 44) - 1u) << 10);
    auto* l0 = reinterpret_cast<uint64_t*>(phys_ptr(pt_pa));
    for (size_t i = 0; i < 512; ++i) {
        l0[i] = make_pte(static_cast<uintptr_t>(base_pa + static_cast<uint64_t>(i) * 4096ULL), leaf_flags);
    }
    l1e = make_pte(static_cast<uintptr_t>(pt_pa), kPteV);
    tlb_page_changed(r, aspace, va & ~0x1FFFFFULL);
    return true;
}

uint64_t* walk_or_alloc_pte(hal::AspaceId aspace, hal::VirtAddr va, bool allocate) {
    AspaceRec* r = g_aspaces.get(aspace);
    if (!r) return nullptr;
    uint64_t* l1e = walk_or_alloc_l1_entry(aspace, va, allocate);
    if (!l1e) return nullptr;
    if ((*l1e & kPteV) != 0 && (*l1e & (kPteR | kPteW | kPteX)) != 0) {
        if (!allocate || !split_huge_l1(r, aspace, *l1e, va)) return nullptr;
    }
    uint64_t* l0 = next_table(*l1e, allocate);
    return l0 ? &l0[static_cast<size_t>((static_cast<uint64_t>(va - kUserVirtBase) >> 12) & 0x1FFu)] : nullptr;
}

void aspace_destroy(hal::AspaceId aspace) {
    AspaceRec* r = g_aspaces.get(aspace);
    if (!r || !r->l2) return;
    uint64_t* const root = r->root;
    uint64_t* const l2 = r->l2;
    __atomic_store_n(&r->root, nullptr, __ATOMIC_RELEASE);
    r->l2 = nullptr;
    Cpu& me = this_cpu();
    if (me.loaded_aspace == aspace) {
        me.loaded_aspace = 0;
        asm volatile("csrw satp, %0" : : "r"(g_kernel_satp) : "memory");
    }
    for (uint32_t c = 0; c < g_cpu.count(); ++c) {
        if (g_cpu[c].loaded_aspace == aspace) g_cpu[c].loaded_aspace = 0xFFFFFFFFu;
    }
    if (g_callbacks && g_callbacks->tlb_shootdown_all) g_callbacks->tlb_shootdown_all();
    const uint64_t asid = asid_of(aspace);
    if (asid) asm volatile("sfence.vma zero, %0" : : "r"(asid) : "memory");
    else asm volatile("sfence.vma" ::: "memory");
    // User and device window: free every L0 and L1 below the root (skipping 2 MiB L1 leaf megapages).
    for (size_t e = kUserL2First; e < kDevL2First + kDevL2Count; ++e) {
        if ((l2[e] & kPteV) == 0 || (l2[e] & (kPteR | kPteW | kPteX)) != 0) continue;
        uint64_t* l1 = table_of(l2[e]);
        for (size_t d = 0; d < 512; ++d) {
            if ((l1[d] & kPteV) != 0 && (l1[d] & (kPteR | kPteW | kPteX)) == 0) {
                free_table(static_cast<hal::PhysAddr>(pte_phys(l1[d])));
            }
        }
        free_table(ptr_phys(l1));
    }
    if (root != l2) free_table(ptr_phys(root));
    free_table(ptr_phys(l2));
    g_aspaces.release(aspace);
}

uint64_t encode_user_pte(hal::PhysAddr pa, uint32_t flags) {
    if ((flags & hal::kMapProtNone) != 0) {
        // Supervisor-only leaf (V|R|A|D without U): preserves PA while trapping all U-mode accesses.
        return make_pte(static_cast<uintptr_t>(pa), kPteV | kPteR | kPteA | kPteD);
    }
    uint64_t pte_flags = kPteV | kPteU | kPteA | kPteD;
    if (flags & hal::kMapRead)  pte_flags |= kPteR;
    if (flags & hal::kMapWrite) pte_flags |= kPteW;
    if (flags & hal::kMapExec)  pte_flags |= kPteX;
    if (g_hw.thead_mae) {
        pte_flags |= (flags & hal::kMapDevice)
            ? ((flags & hal::kMapWriteCombine) ? kTheadNc : kTheadSo)
            : kTheadCache;
    } else if ((flags & hal::kMapWriteCombine) && riscv::kBoard.uncached_dram_offset &&
               pa >= g_hw.ram_base && pa < g_hw.ram_end)
        pa += riscv::kBoard.uncached_dram_offset; // uncached DRAM alias for DMA buffers
    return make_pte(static_cast<uintptr_t>(pa), pte_flags);
}

uint32_t decode_user_pte_flags(uint64_t pte, bool huge) {
    uint32_t f = huge ? hal::kMapHuge : 0u;
    if ((pte & kPteU) == 0) return f | hal::kMapProtNone;
    if (pte & kPteR) f |= hal::kMapRead;
    if (pte & kPteW) f |= hal::kMapWrite;
    if (pte & kPteX) f |= hal::kMapExec;
    if (g_hw.thead_mae) {
        const uint64_t attr = pte & kTheadMask;
        if (attr == kTheadSo) f |= hal::kMapDevice;
        else if (attr == kTheadNc) f |= hal::kMapDevice | hal::kMapWriteCombine;
    }
    return f;
}

hal::PhysAddr decode_user_pte_pa(uint64_t pte) {
    uint64_t pa = pte_phys(pte);
    const uint64_t uoff = riscv::kBoard.uncached_dram_offset;
    if (uoff && pa >= g_hw.ram_base + uoff && pa < g_hw.ram_end + uoff) pa -= uoff;
    return static_cast<hal::PhysAddr>(pa);
}

bool aspace_query_page(hal::AspaceId aspace, hal::VirtAddr va, hal::PhysAddr* out_pa, uint32_t* out_flags) {
    if ((va & 0xFFF) != 0 || va < kUserVirtBase || va >= kDevVirtBase + kDevVirtSize) return false;
    const uint64_t* l1e = walk_or_alloc_l1_entry(aspace, va, false);
    if (!l1e || (*l1e & kPteV) == 0) return false;
    if ((*l1e & (kPteR | kPteW | kPteX)) != 0) {
        if (out_pa) *out_pa = decode_user_pte_pa(*l1e) | (va & 0x1FF000ULL);
        if (out_flags) *out_flags = decode_user_pte_flags(*l1e, true);
        return true;
    }
    const uint64_t* l0 = table_of(*l1e);
    const uint64_t pte = l0[static_cast<size_t>((static_cast<uint64_t>(va - kUserVirtBase) >> 12) & 0x1FFu)];
    if ((pte & kPteV) == 0 || (pte & (kPteR | kPteW | kPteX)) == 0) return false;
    if (out_pa) *out_pa = decode_user_pte_pa(pte);
    if (out_flags) *out_flags = decode_user_pte_flags(pte, false);
    return true;
}

bool l0_is_empty(const uint64_t* l0) {
    for (size_t i = 0; i < 512; ++i) if ((l0[i] & kPteV) != 0) return false;
    return true;
}

bool aspace_map_huge(hal::AspaceId aspace, hal::VirtAddr va, hal::PhysAddr pa, uint32_t flags) {
    if ((va & 0x1FFFFFULL) != 0 || (pa & 0x1FFFFFULL) != 0) return false;
    if (va < kUserVirtBase || va >= kDevVirtBase + kDevVirtSize) return false;
    AspaceRec* r = g_aspaces.get(aspace);
    if (!r) return false;
    if (flags != 0 && pa == 0) {
        const uint64_t* l1e = walk_or_alloc_l1_entry(aspace, va, false);
        if (!l1e || (*l1e & kPteV) == 0) return true;
        if ((*l1e & (kPteR | kPteW | kPteX)) != 0) return false;
        return l0_is_empty(table_of(*l1e));
    }
    uint64_t* l1e = walk_or_alloc_l1_entry(aspace, va, flags != 0);
    if (!l1e) return (flags == 0);
    if (flags == 0) {
        if ((*l1e & kPteV) == 0) return true;
        if ((*l1e & (kPteR | kPteW | kPteX)) == 0) return false; // split into L0 table
        *l1e = 0;
        tlb_page_changed(r, aspace, va);
        return true;
    }
    hal::PhysAddr reclaim_l0 = 0;
    if ((*l1e & kPteV) != 0) {
        if ((*l1e & (kPteR | kPteW | kPteX)) == 0) {
            if (!l0_is_empty(table_of(*l1e))) return false;
            reclaim_l0 = static_cast<hal::PhysAddr>(pte_phys(*l1e));
        } else if (decode_user_pte_pa(*l1e) != pa) {
            return false;
        }
    }
    __atomic_store_n(l1e, encode_user_pte(pa, flags), __ATOMIC_RELEASE);
    tlb_page_changed(r, aspace, va);
    if (reclaim_l0) {
        if (g_callbacks && g_callbacks->tlb_shootdown_all) g_callbacks->tlb_shootdown_all();
        free_table(reclaim_l0);
    }
    return true;
}

bool aspace_map_page(hal::AspaceId aspace, hal::VirtAddr va, hal::PhysAddr pa, uint32_t flags) {
    if ((va & 0xFFF) != 0 || (pa & 0xFFF) != 0) return false;
    if (va < kUserVirtBase || va >= kDevVirtBase + kDevVirtSize) return false;
    AspaceRec* r = g_aspaces.get(aspace);
    if (!r) return false;

    uint64_t* l1e = walk_or_alloc_l1_entry(aspace, va, flags != 0);
    if (!l1e) return (flags == 0);
    if ((*l1e & kPteV) == 0) {
        if (flags == 0) return true;
    } else if ((*l1e & (kPteR | kPteW | kPteX)) != 0) {
        if (!split_huge_l1(r, aspace, *l1e, va)) return false;
    }
    uint64_t* pte_ptr = walk_or_alloc_pte(aspace, va, flags != 0);
    if (!pte_ptr) return (flags == 0);
    if (flags == 0) {
        *pte_ptr = 0;
        tlb_page_changed(r, aspace, va);
        return true;
    }

    __atomic_store_n(pte_ptr, encode_user_pte(pa, flags), __ATOMIC_RELEASE);
    tlb_page_changed(r, aspace, va);
    return true;
}

void aspace_switch(hal::AspaceId aspace) {
    Cpu& me = this_cpu();
    if (me.loaded_aspace == aspace) return;
    uint64_t satp = g_kernel_satp;
    const AspaceRec* r = g_aspaces.get(aspace);
    uint64_t* const root = r ? __atomic_load_n(&r->root, __ATOMIC_ACQUIRE) : nullptr;
    if (root) {
        me.loaded_aspace = aspace;
        satp = g_satp_mode | (asid_of(aspace) << 44) | (ptr_phys(root) >> 12);
    } else {
        me.loaded_aspace = 0;
        r = nullptr;
    }
    asm volatile("csrw satp, %0" : : "r"(satp) : "memory");
    if (r && !g_asid_bits) {
        asm volatile("sfence.vma" ::: "memory");
    } else if (r && me.tlb.take(aspace, __atomic_load_n(&r->tlb_gen, __ATOMIC_ACQUIRE))) {
        const uint64_t asid = aspace;
        asm volatile("sfence.vma zero, %0" : : "r"(asid) : "memory");
    }
}

void phys_write(hal::PhysAddr pa, const void* src, size_t len) {
    hal::phys_write_bytes(pa, src, len, phys_ptr);
}

void icache_sync(hal::PhysAddr, size_t) {
    register uintptr_t a0 asm("a0") = 0;
    register uintptr_t a1 asm("a1") = ~uintptr_t{0}; // all harts
    register uintptr_t a6 asm("a6") = 0;
    register uintptr_t a7 asm("a7") = 0x52464E43;
    asm volatile("fence rw, rw; fence.i; ecall" : "+r"(a0), "+r"(a1) : "r"(a6), "r"(a7) : "memory");
}

void phys_zero(hal::PhysAddr pa, size_t len) {
    hal::phys_zero_bytes(pa, len, phys_ptr);
}

bool translate_user_page(hal::VirtAddr va, bool write, hal::PhysAddr* out_pa) {
    Cpu& me = this_cpu();
    const hal::AspaceId aspace = me.loaded_aspace;
    if (va < kUserVirtBase || va >= kUserVirtBase + kUserVirtSize) return false;
    const uint64_t* l1e = walk_or_alloc_l1_entry(aspace, va & ~0xFFFULL, false);
    if (!l1e || (*l1e & kPteV) == 0) return false;
    uint64_t leaf = *l1e;
    hal::PhysAddr page_pa = 0;
    if ((leaf & (kPteR | kPteW | kPteX)) != 0) {
        page_pa = pte_phys(leaf) | (va & 0x1FF000ULL);
    } else {
        const uint64_t* l0 = table_of(leaf);
        leaf = l0[static_cast<size_t>((static_cast<uint64_t>((va & ~0xFFFULL) - kUserVirtBase) >> 12) & 0x1FFu)];
        page_pa = pte_phys(leaf);
    }
    constexpr uint64_t kReq = kPteV | kPteU | kPteR; // V | U | R
    if ((leaf & kReq) != kReq) return false;
    if (write && (leaf & kPteW) == 0) return false; // W
    if (g_hw.thead_mae && (leaf & kTheadMask) != kTheadCache) return false;
    if (riscv::kBoard.uncached_dram_offset &&
        page_pa >= g_hw.ram_base + riscv::kBoard.uncached_dram_offset &&
        page_pa < g_hw.ram_end + riscv::kBoard.uncached_dram_offset) {
        return false; // never alias MMIO/uncached device DMA mappings through cached direct map
    }
    if (page_pa < g_hw.ram_base || page_pa >= g_hw.ram_end) return false;
    *out_pa = page_pa;
    return true;
}

bool copy_from_user(void* dst, hal::VirtAddr src_user, size_t len) {
    return hal::user_range_valid(src_user, len, kUserVirtBase, kUserVirtSize) &&
           hal::copy_from_user_pages<4096u>(dst, src_user, len, translate_user_page, phys_ptr);
}

bool copy_to_user(hal::VirtAddr dst_user, const void* src, size_t len) {
    return hal::user_range_valid(dst_user, len, kUserVirtBase, kUserVirtSize) &&
           hal::copy_to_user_pages<4096u>(dst_user, src, len, translate_user_page, phys_ptr);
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
constexpr uintptr_t kVsInitial = 1UL << 9;    // RVV 1.0 sstatus.VS[10:9]
constexpr uintptr_t kVsMask = 3UL << 9;
constexpr uintptr_t kVsInitial07 = 1UL << 23; // RVV 0.7.1 (XTheadVector) sstatus.VS[24:23]
constexpr uintptr_t kVsMask07 = 3UL << 23;
size_t g_vlenb;

uintptr_t vs_initial() { return g_hw.vector_07 ? kVsInitial07 : kVsInitial; }
uintptr_t vs_mask() { return g_hw.vector_07 ? kVsMask07 : kVsMask; }

size_t vector_width() {
    size_t bytes;
    if (g_hw.vector_07) {
        // RVV 0.7.1 has no vlenb CSR; vsetvli rd, x0, e8, m1 returns VLMAX = VLEN / 8.
        asm volatile(
            ".option push\n.option arch, +v\n"
            "csrs sstatus, %[vs]\n"
            "vsetvli %0, zero, e8, m1, tu, mu\n"
            "csrc sstatus, %[vs]\n"
            ".option pop"
            : "=&r"(bytes) : [vs] "r"(kVsMask07) : "memory");
        return bytes;
    }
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
    if (g_hw.vector_07) {
        // RVV 0.7.1 (XTheadVector): no vcsr or vs8r.v; use vxsat/vxrm and LMUL=8 vse8.v.
        uintptr_t vxsat = 0, vxrm = 0;
        asm volatile(
            ".option push\n.option arch, +v\n"
            "csrs sstatus, %[vs]\n"
            "csrrw %[start], 0x008, zero\n" // vstart
            "csrr %[vl], 0xc20\ncsrr %[type], 0xc21\n" // vl, vtype
            "csrr %[xsat], 0x009\ncsrr %[xrm], 0x00a\n" // vxsat, vxrm
            "vsetvli t0, zero, e8, m8, tu, mu\n"
            "vse8.v v0, (%[p])\nadd %[p], %[p], %[step]\n"
            "vse8.v v8, (%[p])\nadd %[p], %[p], %[step]\n"
            "vse8.v v16, (%[p])\nadd %[p], %[p], %[step]\n"
            "vse8.v v24, (%[p])\n"
            "vsetvl zero, %[vl], %[type]\n"
            "csrw 0x008, %[start]\n.option pop"
            : [p] "+&r"(p), [start] "=&r"(v.vstart), [vl] "=&r"(v.vl),
              [type] "=&r"(v.vtype), [xsat] "=&r"(vxsat), [xrm] "=&r"(vxrm)
            : [vs] "r"(kVsMask07), [step] "r"(8 * g_vlenb) : "t0", "memory");
        v.vcsr = ((vxrm & 3u) << 1) | (vxsat & 1u);
        v.valid = true;
        return;
    }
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
    if (g_hw.vector_07) {
        asm volatile(
            ".option push\n.option arch, +v\n"
            "csrs sstatus, %[vs]\ncsrw 0x008, zero\n"
            "vsetvli t0, zero, e8, m8, tu, mu\n"
            "vle8.v v0, (%[p])\nadd %[p], %[p], %[step]\n"
            "vle8.v v8, (%[p])\nadd %[p], %[p], %[step]\n"
            "vle8.v v16, (%[p])\nadd %[p], %[p], %[step]\n"
            "vle8.v v24, (%[p])\n"
            "vsetvl zero, %[vl], %[type]\n"
            "csrw 0x009, %[xsat]\ncsrw 0x00a, %[xrm]\n"
            "csrw 0x008, %[start]\n.option pop"
            : [p] "+&r"(p)
            : [vs] "r"(kVsMask07), [step] "r"(8 * g_vlenb), [start] "r"(state.vstart),
              [vl] "r"(state.vl), [type] "r"(state.vtype),
              [xsat] "r"(state.vcsr & 1u), [xrm] "r"((state.vcsr >> 1) & 3u) : "t0", "memory");
        return;
    }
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
        f->sstatus |= vs_initial();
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
    const uintptr_t mask = vs_mask();
    if (g_vlenb && (frame->sstatus & mask) == mask) {
        vector_save(ctx->vector);
        frame->sstatus &= ~vs_initial(); // Dirty -> Clean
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

// --- Virtual machines (hypervisor extension) ---

hal::riscv::Hyp g_hyp;

hal::riscv::Hyp::Vm& hyp_vm(hal::Vm& vm) { return static_cast<hal::riscv::Hyp::Vm&>(vm); }
hal::riscv::Hyp::Vcpu& hyp_vcpu(hal::Vcpu& v) { return static_cast<hal::riscv::Hyp::Vcpu&>(v); }

bool vm_query_op(abi::VmCaps* out) {
    *out = abi::VmCaps{};
    if (!g_hyp.available) return true;
    out->backend = abi::kVmBackendRiscvH;
    out->caps = abi::kVmCapNative | abi::kVmCapNestedPaging | abi::kVmCapIrqInject;
    out->max_vcpus = ~0u;
    out->max_gpa = hal::riscv::Hyp::kMaxGpa;
    out->counter_hz = g_hw.timer_hz;
    return true;
}

hal::Vm* vm_create_op(uint32_t flags) { return flags ? nullptr : g_hyp.create_vm(); }

void vm_destroy_op(hal::Vm& vm) {
    for (uint32_t c = 0; c < g_cpu.count(); ++c) __atomic_store_n(&g_cpu[c].guest, nullptr, __ATOMIC_RELEASE);
    g_hyp.destroy_vm(hyp_vm(vm));
}

bool vm_map_op(hal::Vm& vm, uint64_t gpa, hal::PhysAddr hpa, size_t pages, bool writable) {
    return g_hyp.map(hyp_vm(vm), gpa, hpa, pages, writable, hpa == 0 && writable);
}

hal::Vcpu* vcpu_create_op(hal::Vm& vm) { return g_hyp.create_vcpu(hyp_vm(vm)); }

bool vcpu_get_regs_op(hal::Vcpu& v, abi::VmRegs* out) {
    g_hyp.get_regs(hyp_vcpu(v), out);
    return true;
}

bool vcpu_set_regs_op(hal::Vcpu& v, const abi::VmRegs& in) {
    g_hyp.set_regs(hyp_vcpu(v), in);
    return true;
}

bool vcpu_mmio_write_info_op(hal::Vcpu& v, uint64_t* value, uint8_t* size, bool advance) {
    return g_hyp.mmio_write_info(hyp_vcpu(v), value, size, advance);
}

// Guests have no vector unit yet: sstatus.VS stays off while they run, so host vector regs remain intact.
bool vcpu_run_op(hal::Vcpu& v, abi::VmRun* run) {
    Cpu& me = this_cpu();
    if (me.ctx) {
        fpu_save(me.ctx->fpu);
        me.ctx->fpu_valid = 1;
    }
    const uint64_t sstatus = KRNL_CSR_READ("sstatus");
    KRNL_CSR_WRITE("sstatus", sstatus & ~(vs_mask() | kSstatusSie));
    fpu_restore(hyp_vcpu(v).fpu);
    void* last = __atomic_load_n(&me.guest, __ATOMIC_ACQUIRE);
    g_hyp.run(hyp_vcpu(v), me.id, last, run);
    __atomic_store_n(&me.guest, last, __ATOMIC_RELEASE);
    fpu_save(hyp_vcpu(v).fpu);
    KRNL_CSR_WRITE("sstatus", sstatus);
    if (me.ctx) fpu_restore(me.ctx->fpu_valid ? me.ctx->fpu : g_zero_fpu);
    return true;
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
    if (riscv::kBoard.pci_addr_valid && !riscv::kBoard.pci_addr_valid(bus, slot)) return 0xFFFFFFFFu;
    if (riscv::kBoard.hide_pci_rc_bars && bus == 0 && slot == 0 && func == 0 && (offset == 0x10u || offset == 0x14u))
        return 0xFFFFFFFFu;
    const uintptr_t addr = phys_ptr(g_hw.ecam_base | (static_cast<uintptr_t>(bus) << 20) |
                           (static_cast<uintptr_t>(slot) << 15) |
                           (static_cast<uintptr_t>(func) << 12) |
                           (static_cast<uintptr_t>(offset) & 0xFFCu));
    return abi::le32_to_cpu(*reinterpret_cast<const volatile uint32_t*>(addr));
}

void pci_write32(uint8_t bus, uint8_t slot, uint8_t func, uint16_t offset, uint32_t val) {
    if (bus >= g_hw.ecam_buses || slot >= 32 || func >= 8 || offset >= 0x1000u) return;
    if (riscv::kBoard.pci_addr_valid && !riscv::kBoard.pci_addr_valid(bus, slot)) return;
    if (riscv::kBoard.hide_pci_rc_bars && bus == 0 && slot == 0 && func == 0 && (offset == 0x10u || offset == 0x14u)) return;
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
    const hal::sbi::Ret r = hal::sbi::hart_start(c.hw_id, hal_secondary_start_pa, reinterpret_cast<uintptr_t>(&c));
    if (r.error == hal::sbi::kSuccess) {
        c.started = true;
        return nullptr;
    }
    return "refused by SBI hart_start";
}

void ipi_send(hal::CpuId target_cpu) {
    if (!g_cpu.has(target_cpu)) return;
    (void)hal::sbi::send_ipi(1u, g_cpu[target_cpu].hw_id);
}

[[noreturn]] void halt() {
    uintptr_t tp = 0;
    asm volatile("mv %0, tp" : "=r"(tp));
    if (tp != 0 && reinterpret_cast<Cpu*>(tp)->id != 0) {
        asm volatile("csrc sstatus, %0; csrw sie, zero" : : "r"(kSstatusSie) : "memory");
        (void)hal::sbi::hart_stop();
    }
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

uintptr_t sbi_srst(uintptr_t reset_type, uintptr_t reset_reason) {
    register uintptr_t a0 asm("a0") = reset_type;
    register uintptr_t a1 asm("a1") = reset_reason;
    register uintptr_t a6 asm("a6") = 0;
    register uintptr_t a7 asm("a7") = 0x53525354;
    asm volatile("ecall" : "+r"(a0) : "r"(a1), "r"(a6), "r"(a7) : "memory");
    return a0;
}

[[noreturn]] void shutdown() {
    (void)sbi_srst(0, 0);
    halt();
}

[[noreturn]] void reboot() {
    if (riscv::kBoard.reboot) riscv::kBoard.reboot();
    // SBI SRST: 1 = cold reboot, 2 = warm reboot; fall back to shutdown on old firmware.
    if (sbi_srst(1, 0) != 0 && sbi_srst(2, 0) != 0) shutdown();
    halt();
}

struct alignas(64) SuspendContextRv64 {
    uint64_t s0, s1, s2, s3, s4, s5, s6, s7, s8, s9, s10, s11;
    uint64_t ra, sp, gp, tp;
    uint64_t satp, stvec, sstatus, sie, sscratch, scounteren;
};
static_assert(offsetof(SuspendContextRv64, ra) == 0x60 && offsetof(SuspendContextRv64, satp) == 0x80 &&
              offsetof(SuspendContextRv64, sscratch) == 0xA0 && offsetof(SuspendContextRv64, scounteren) == 0xA8);

SuspendContextRv64 g_s3_ctx{};
SuspendContextRv64 g_s4_ctx{};

struct PlicSuspendState {
    uint32_t priority[1024]{};
    uint32_t enable[32]{};
    uint32_t threshold = 0;
    uint32_t irqs = 0;

    void save() {
        if (g_hw.aplic_base) {
            irqs = g_hw.aplic_irqs < 1024u ? g_hw.aplic_irqs : 1023u;
            auto* const aplic = reinterpret_cast<volatile uint32_t*>(phys_ptr(g_hw.aplic_base));
            const uint32_t words = (irqs + 31u) / 32u;
            for (uint32_t w = 0; w < words && w < 32u; ++w) {
                enable[w] = aplic[(0x1E00u / 4u) + w]; // setie[w]
            }
            return;
        }
        if (!g_hw.plic_base) return;
        irqs = g_hw.plic_irqs < 1024u ? g_hw.plic_irqs : 1023u;
        for (uint32_t i = 1u; i <= irqs; ++i) {
            priority[i] = *reinterpret_cast<const volatile uint32_t*>(phys_ptr(g_hw.plic_base + i * 4u));
        }
        const uint32_t words = (irqs / 32u) + 1u;
        for (uint32_t w = 0; w < words && w < 32u; ++w) {
            enable[w] = *reinterpret_cast<const volatile uint32_t*>(plic_enable_word(w * 32u));
        }
        threshold = *reinterpret_cast<const volatile uint32_t*>(plic_context_regs());
    }

    void restore() const {
        if (g_hw.aplic_base) {
            aplic_init();
            const uint32_t words = (irqs + 31u) / 32u;
            for (uint32_t w = 0; w < words && w < 32u; ++w) {
                const uint32_t m = enable[w];
                for (uint32_t b = 0; m && b < 32u; ++b) {
                    if ((m & (1u << b)) != 0u) (void)irq_enable(w * 32u + b);
                }
            }
            return;
        }
        if (!g_hw.plic_base) return;
        for (uint32_t i = 1u; i <= irqs; ++i) {
            *reinterpret_cast<volatile uint32_t*>(phys_ptr(g_hw.plic_base + i * 4u)) = priority[i];
        }
        const uint32_t words = (irqs / 32u) + 1u;
        for (uint32_t w = 0; w < words && w < 32u; ++w) {
            *reinterpret_cast<volatile uint32_t*>(plic_enable_word(w * 32u)) = enable[w];
        }
        *reinterpret_cast<volatile uint32_t*>(plic_context_regs()) = threshold;
        asm volatile("fence iorw, iorw" ::: "memory");
    }
};

PlicSuspendState g_plic_suspend{};

void wait_secondary_harts_stopped() {
    if (g_cpu.count() <= 1u || !hal::sbi::probe_extension(hal::sbi::kEidHsm)) return;
    const uint64_t timeout = g_hw.timer_hz / 2u; // 500 ms
    for (uint32_t c = 1u; c < g_cpu.count(); ++c) {
        if (!g_cpu[c].started) continue;
        const uint64_t start = timer_now();
        for (;;) {
            const hal::sbi::Ret st = hal::sbi::hart_get_status(g_cpu[c].hw_id);
            if (st.error != hal::sbi::kSuccess || st.value == hal::sbi::kHsmStateStopped) break;
            if (timer_now() - start > timeout) break;
            asm volatile("nop" ::: "memory");
        }
    }
}

void restart_secondary_harts() {
    if (g_cpu.count() <= 1u) return;
    const uint64_t timeout = g_hw.timer_hz / 2u; // 500 ms
    for (uint32_t c = 1u; c < g_cpu.count(); ++c) {
        if (!g_cpu[c].started || !g_cpu[c].entry) continue;
        __atomic_store_n(&g_cpu[c].ap_entered, 0u, __ATOMIC_RELEASE);
        if (cpu_start(c, g_cpu[c].entry) == nullptr) {
            const uint64_t start = timer_now();
            while (__atomic_load_n(&g_cpu[c].ap_entered, __ATOMIC_ACQUIRE) == 0u &&
                   timer_now() - start < timeout) {
                asm volatile("nop" ::: "memory");
            }
        }
    }
}

void restore_bsp_after_sleep(uintptr_t saved_sie) {
    asm volatile("csrw sscratch, zero" ::: "memory");
    asm volatile("csrw stvec, %0" : : "r"(reinterpret_cast<uintptr_t>(hal_trap_entry)) : "memory");
    asm volatile("csrw scounteren, %0" : : "r"(2UL) : "memory");
    asm volatile("csrw sie, %0" : : "r"(saved_sie) : "memory");
    g_plic_suspend.restore();
    for (uint32_t c = 0; c < g_cpu.count(); ++c) {
        g_cpu[c].loaded_aspace = 0xFFFFFFFFu;
    }
    aspace_switch(g_cpu[0].aspace);
    if (g_cpu[0].ctx) ctx_load(g_cpu[0].ctx);
}

int32_t suspend_s3(uint32_t wake_secs) {
    if (this_cpu().id != 0) return -1;
    asm volatile("csrc sstatus, %0" : : "r"(kSstatusSie) : "memory");

    wait_secondary_harts_stopped();

    Cpu& bsp = g_cpu[0];
    ctx_store(bsp.ctx);
    g_plic_suspend.save();

    uintptr_t saved_sie = 0;
    asm volatile("csrr %0, sie" : "=r"(saved_sie));

    const uint64_t wake_deadline = wake_secs ? (timer_now() + static_cast<uint64_t>(wake_secs) * g_hw.timer_hz) : 0ULL;
    if (wake_secs != 0u) {
        (void)hal::sbi::set_timer(wake_deadline);
        asm volatile("csrw sie, %0" : : "r"(kSieStie | kSieSeie) : "memory");
    } else {
        (void)hal::sbi::set_timer(~0ULL);
        asm volatile("csrw sie, %0" : : "r"(kSieSeie | kSieSsie) : "memory");
    }

    intptr_t rc = hal::sbi::kErrNotSupported;
    if (hal::sbi::probe_extension(hal::sbi::kEidSusp)) {
        rc = hal_s3_sbi_enter(&g_s3_ctx, kern_phys(&g_s3_ctx),
                              hal::sbi::kEidSusp, hal::sbi::kFidSuspSystemSuspend,
                              hal::sbi::kSuspSleepSuspendToRam);
    }
    if (rc != hal::sbi::kSuccess && hal::sbi::probe_extension(hal::sbi::kEidHsm)) {
        rc = hal_s3_sbi_enter(&g_s3_ctx, kern_phys(&g_s3_ctx),
                              hal::sbi::kEidHsm, hal::sbi::kFidHsmHartSuspend,
                              hal::sbi::kHsmSuspendRetentive);
    }

    // Clean timed WFI fallback when SBI SUSP/HSM suspend is unsupported or woke early.
    if (wake_secs != 0u) {
        while (timer_now() < wake_deadline) {
            (void)hal::sbi::set_timer(wake_deadline);
            asm volatile("wfi" ::: "memory");
        }
        (void)hal::sbi::set_timer(~0ULL);
    } else if (rc != hal::sbi::kSuccess) {
        asm volatile("wfi" ::: "memory");
    }

    restore_bsp_after_sleep(saved_sie);
    restart_secondary_harts();
    return 0;
}

uint64_t hibernate_id() {
    uint64_t h = 0x53345F5256363400ULL | 0x6456ULL; // "S4_RV64"
    h ^= hal_kernel_phys_start_pa * 0x9E3779B97F4A7C15ULL;
    h ^= reinterpret_cast<uint64_t>(_kernel_start) * 0x94D049BB133111EBULL;
    h ^= reinterpret_cast<uint64_t>(&hal_s4_resume_entry) * 0xBF58476D1CE4E5B9ULL;
    h ^= g_satp_mode * 0x517CC1B727220A95ULL;
    const char* s = __DATE__ __TIME__;
    for (; *s; ++s) h = (h ^ static_cast<uint8_t>(*s)) * 0x100000001B3ULL;
    return h;
}

uint32_t hibernate_boot_mods(hal::MemRegion*, uint32_t) {
    // Embedded boot modules reside at fixed addresses inside .rodata and never shift across boots.
    return 0u;
}

int32_t hibernate_snapshot(bool (*cb)(void* ctx, const hal::S4SnapshotSpec& spec), void* ctx) {
    if (this_cpu().id != 0 || !cb) return -1;
    asm volatile("csrc sstatus, %0" : : "r"(kSstatusSie) : "memory");

    wait_secondary_harts_stopped();

    Cpu& bsp = g_cpu[0];
    ctx_store(bsp.ctx);
    g_plic_suspend.save();

    uintptr_t saved_sie = 0;
    asm volatile("csrr %0, sie" : "=r"(saved_sie));

    const int32_t resumed = hal_s4_snapshot_enter(&g_s4_ctx);
    if (resumed == 0) {
        hal::S4SnapshotSpec spec{};
        spec.kernel_id = hibernate_id();
        spec.resume_cr3 = g_kernel_satp;
        spec.resume_entry = reinterpret_cast<uint64_t>(&hal_s4_resume_entry);
        spec.resume_ctx = reinterpret_cast<uint64_t>(&g_s4_ctx);
        auto add_range = [&](uint64_t base, uint64_t end) {
            base &= ~4095ULL;
            end = (end + 4095ULL) & ~4095ULL;
            if (end <= base || spec.extra_range_count >= 96u) return;
            spec.extra_ranges[spec.extra_range_count++] = hal::MemRegion{base, end - base, hal::kMemReserved, 0};
        };
        add_range(hal_boot_data_start_pa, hal_boot_data_end_pa);
        add_range(kern_phys(_data_start), kern_phys(_kernel_end));
        for (uint32_t i = 0; i < g_mem.alloc_count(); ++i) {
            const hal::MemRegion& r = g_mem.alloc_regions()[i];
            add_range(r.base, r.base + r.size);
        }
        const bool ok = cb(ctx, spec);
        restart_secondary_harts();
        return ok ? 0 : -1;
    }

    // Resumed from disk via hal_s4_resume_entry!
    restore_bsp_after_sleep(saved_sie);
    restart_secondary_harts();
    return 1;
}

[[noreturn]] void hibernate_restore(uint64_t ops_pa, uint32_t op_count, uint64_t resume_cr3,
                                    uint64_t resume_entry, uint64_t resume_ctx,
                                    const uint64_t* safe_pt_pas, uint32_t safe_pt_count) {
    asm volatile("csrc sstatus, %0; csrw sie, zero" : : "r"(kSstatusSie) : "memory");
    (void)hal::sbi::set_timer(~0ULL);
    wait_secondary_harts_stopped();

    // Mask all external interrupts in PLIC before restoring RAM.
    if (g_hw.plic_base) {
        const uint32_t irqs = g_hw.plic_irqs < 1024u ? g_hw.plic_irqs : 1023u;
        const uint32_t words = (irqs / 32u) + 1u;
        for (uint32_t w = 0; w < words && w < 32u; ++w) {
            *reinterpret_cast<volatile uint32_t*>(plic_enable_word(w * 32u)) = 0u;
        }
        asm volatile("fence iorw, iorw" ::: "memory");
    }

    if (!safe_pt_pas || safe_pt_count < 3u) halt();
    const uint64_t tramp_pa = safe_pt_pas[0];
    const uint64_t scratch_pa = safe_pt_pas[1];
    const uint64_t safe_l2_pa = safe_pt_pas[2];

    // Build a safe Sv39 root table mapping tramp_pa (identity) and higher-half kernel (L2[510]).
    auto* safe_l2 = reinterpret_cast<uint64_t*>(phys_ptr(safe_l2_pa));
    for (uint32_t i = 0; i < 512u; ++i) safe_l2[i] = 0ULL;
    const uint64_t ram_flags = ram_pte_flags();
    const uint64_t tramp_giga = tramp_pa & ~(kGiga - 1u);
    const uint64_t kern_giga = g_hw.ram_base & ~(kGiga - 1u);
    safe_l2[tramp_giga >> 30] = make_pte(static_cast<uintptr_t>(tramp_giga), ram_flags);
    safe_l2[510] = make_pte(static_cast<uintptr_t>(kern_giga), ram_flags);
    const uint64_t safe_satp = kSatpModeSv39 | (safe_l2_pa >> 12);

    const size_t tlen = static_cast<size_t>(hal_s4_restore_trampoline_end - hal_s4_restore_trampoline_start);
    if (tlen > 0xF00u) halt();
    auto* dst = reinterpret_cast<uint8_t*>(phys_ptr(tramp_pa));
    for (size_t i = 0; i < tlen; ++i) dst[i] = hal_s4_restore_trampoline_start[i];

    auto* mbox = reinterpret_cast<volatile uint64_t*>(phys_ptr(tramp_pa) + 0xF00u);
    mbox[0] = ops_pa;
    mbox[1] = op_count;
    mbox[2] = scratch_pa;
    mbox[3] = resume_cr3;
    mbox[4] = resume_entry;
    mbox[5] = resume_ctx;
    mbox[6] = safe_satp;

    asm volatile("fence rw, rw; fence.i; sfence.vma; csrw satp, %0; sfence.vma" : : "r"(safe_satp) : "memory");
    reinterpret_cast<void (*)()>(static_cast<uintptr_t>(tramp_pa))();
    halt();
}

[[noreturn]] void poweroff_s4() {
    asm volatile("csrc sstatus, %0; csrw sie, zero" : : "r"(kSstatusSie) : "memory");
    wait_secondary_harts_stopped();
    shutdown();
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
        uint32_t irq = 0;
        if (g_hw.aplic_base) {
            auto* const aplic = reinterpret_cast<volatile uint32_t*>(phys_ptr(g_hw.aplic_base));
            if (g_hw.aplic_msi) {
                uint64_t topei = 0;
                asm volatile("csrrwi %0, 0x15c, 0" : "=r"(topei)); // stopei atomic claim
                irq = static_cast<uint32_t>((topei >> 16u) & 0x7ffu);
            } else {
                auto* const idc = reinterpret_cast<volatile uint32_t*>(
                    phys_ptr(g_hw.aplic_base + 0x4000u + g_hw.boot_hart_idx * 0x20u));
                irq = (idc[7] >> 16u) & 0x3ffu; // claimi
            }
            if (irq != 0) aplic[0x1FDCu / 4u] = irq; // clrienum until user driver calls kIrqWait
        } else {
            auto* claim = reinterpret_cast<volatile uint32_t*>(plic_context_regs() + 4);
            irq = *claim;
            if (irq != 0) {
                // Complete before masking: T-Head C900 PLIC ignores completion of a disabled IRQ.
                *claim = irq;
                // Mask level-triggered IRQ until user driver clears device & calls kIrqWait.
                *reinterpret_cast<volatile uint32_t*>(plic_enable_word(irq)) &= ~(1u << (irq % 32));
            } else {
                *claim = irq;
            }
        }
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

    if (!from_user && frame->sepc == reinterpret_cast<uintptr_t>(hal_guest_fetch_insn)) {
        frame->sepc = reinterpret_cast<uintptr_t>(hal_guest_fetch_fault);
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
    __atomic_store_n(&cpu->ap_entered, 1u, __ATOMIC_RELEASE);
    asm volatile("mv tp, %0" : : "r"(cpu));
    asm volatile("sfence.vma" ::: "memory");
    asm volatile("csrw satp, %0" : : "r"(g_kernel_satp) : "memory");
    asm volatile("sfence.vma" ::: "memory");
    asm volatile("csrw sscratch, zero");
    asm volatile("csrw stvec, %0" : : "r"(reinterpret_cast<uintptr_t>(hal_trap_entry)));

    // Different VLENs cannot share a register image. Never schedule this hart.
    if (g_vlenb && vector_width() != g_vlenb) halt();

    // The secondary waits for the boot hart's ping before its first task.
    imsic_init_hart();
    asm volatile("csrs sie, %0" : : "r"(kSieSsie) : "memory");
    asm volatile("csrw scounteren, %0" : : "r"(2UL));
    cpu->entry(cpu->id);
    cpu_idle();
}

extern "C" [[noreturn]] void hal_main(uintptr_t hart_id, uintptr_t dtb_addr) {
    init_cpu_record(g_cpu[0], 0, hart_id);
    asm volatile("mv tp, %0" : : "r"(&g_cpu[0]));

    discover(hart_id, dtb_addr);
    if (riscv::kBoard.mae_pt_bits) {
        uint64_t sxstatus = 0;
        asm volatile("csrr %0, 0x5c0" : "=r"(sxstatus));
        g_hw.thead_mae = (sxstatus & (1ULL << 21)) != 0;
    }
    init_mmu();
    aplic_init();
    riscv::BootFb boot_fb{};
    if (riscv::kBoard.framebuffer) (void)riscv::kBoard.framebuffer(g_mem, boot_fb);
    if (boot_fb.note) for (const char* p = boot_fb.note; *p; ++p) console_putc(*p);
    init_cpu_records(phys_ptr(dtb_addr)); // may be beyond the identity map
    {
        hal::fdt::FdtView fdt;
        if (dtb_addr && hal::fdt::FdtView::parse(phys_ptr(dtb_addr), fdt)) {
            (void)hal::fdt::discover_simple_fb(fdt, g_fdt_fb);
            (void)hal::fdt::discover_platform_devices(fdt, g_fdt_devs, 24u, g_fdt_dev_count);
        }
    }

    asm volatile("csrw sscratch, zero");
    asm volatile("csrw stvec, %0" : : "r"(reinterpret_cast<uintptr_t>(hal_trap_entry)));

    if (g_hw.vector || g_hw.vector_07) {
        const size_t width = vector_width();
        if (width >= 16 && width <= VectorState::kMaxBytes) g_vlenb = width;
    }

    g_hyp.available = g_hw.hypervisor;
    g_hyp.phys_ptr = phys_ptr;
    g_hyp.callbacks = &g_callbacks;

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
        .icache_sync = icache_sync,
        .cache_clean = riscv::kBoard.cache_clean,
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
        .pci_addr_valid = riscv::kBoard.pci_addr_valid,
        .cpu_id = current_cpu_id,
        .cpu_start = cpu_start,
        .ipi_send = ipi_send,
        .cpu_idle = cpu_idle,
        .halt = halt,
        .shutdown = shutdown,
        .reboot = reboot,
        .suspend_s3 = suspend_s3,
        .hibernate_id = hibernate_id,
        .hibernate_boot_mods = hibernate_boot_mods,
        .hibernate_snapshot = hibernate_snapshot,
        .hibernate_restore = hibernate_restore,
        .poweroff_s4 = poweroff_s4,
        .aspace_query_page = aspace_query_page,
        .aspace_map_huge = aspace_map_huge,
        .prot_none_supported = true,
        .rtc_unix_secs = riscv::kBoard.rtc_secs,
        .rtc_set_unix_secs = riscv::kBoard.rtc_set_secs,
        .wait_for_interrupt = wait_for_interrupt,
        .cpu_topology = cpu_topology,
        .pci_host_window = [](uint32_t index, hal::PciHostWindow* out) {
            hal::fdt::FdtView fdt;
            return g_dtb && hal::fdt::FdtView::parse(phys_ptr(g_dtb), fdt) && hal::fdt::pci_memory_range(fdt, index, out);
        },
        .vm_query = vm_query_op,
        .vm_create = vm_create_op,
        .vm_destroy = vm_destroy_op,
        .vm_map = vm_map_op,
        .vcpu_create = vcpu_create_op,
        .vcpu_get_regs = vcpu_get_regs_op,
        .vcpu_set_regs = vcpu_set_regs_op,
        .vcpu_run = vcpu_run_op,
        .vcpu_mmio_write_info = vcpu_mmio_write_info_op,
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
        .cpu_features = riscv::user_features(g_hw.cpu_features, g_hw.vector ? g_vlenb : 0),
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
        .fb_phys = boot_fb.phys ? boot_fb.phys : (g_fdt_fb.found ? g_fdt_fb.base : 0),
        .fb_uncached_phys = boot_fb.phys ? boot_fb.uncached_phys : 0,
        .fb_dma = boot_fb.phys,
        .fb_width = boot_fb.phys ? boot_fb.width : g_fdt_fb.width,
        .fb_height = boot_fb.phys ? boot_fb.height : g_fdt_fb.height,
        .fb_pitch = boot_fb.phys ? boot_fb.pitch : g_fdt_fb.stride,
        .fb_bpp = boot_fb.phys ? boot_fb.bpp : g_fdt_fb.bpp,
        .dev_vbase = kDevVirtBase,
        .dev_vsize = kDevVirtSize,
        .pci_io_phys = g_hw.pci_io,
        .phys_map_base = g_direct_base,
        .acpi_ecam_base = g_have_acpi ? static_cast<hal::PhysAddr>(g_acpi.ecam_base) : 0,
        .acpi_ecam_end_bus = g_have_acpi ? g_acpi.ecam_end_bus : 0,
        .acpi_ecam_start_bus = g_have_acpi ? g_acpi.ecam_start_bus : 0,
        .acpi_cpu_count = g_have_acpi ? g_acpi.cpu_count : 0,
        .acpi_aml_nodes = g_have_acpi ? g_acpi.aml_nodes : 0,
        .acpi_prt_count = g_have_acpi ? g_acpi.prt_count : 0,
        .acpi_rsdp = g_have_acpi ? g_acpi.rsdp : 0,
        .cmdline = hal::fdt::bootargs(phys_ptr(dtb_addr)),
        .platform_devices = g_fdt_dev_count ? g_fdt_devs : nullptr,
        .platform_device_count = static_cast<uint32_t>(g_fdt_dev_count),
        .uncached_ram_base = riscv::kBoard.uncached_dram_offset && g_hw.ram_end > g_hw.ram_base
            ? g_hw.ram_base + riscv::kBoard.uncached_dram_offset : 0,
        .uncached_ram_size = riscv::kBoard.uncached_dram_offset && g_hw.ram_end > g_hw.ram_base
            ? g_hw.ram_end - g_hw.ram_base : 0,
    };

    if (riscv::kBoard.devices) riscv::kBoard.devices(boot);

    asm volatile("csrw scounteren, %0" : : "r"(2UL)); // programs may read the timer
    kern_main(ops, boot);
}

uintptr_t riscv::phys_ptr(uint64_t pa) { return ::phys_ptr(pa); }
