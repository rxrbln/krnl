// AArch64 HAL for QEMU virt and PINE A64+
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "hal/hal.h"
#include "hal/fdt.h"
#include "abi/endian.h"
#include "abi/vdso.h"
#include "abi/ring.h"
#include "../../common/arm_gic.h"
#include "../../common/aspace_registry.h"
#include "../../common/boot_mods.h"
#include "../../common/cmdline.h"
#include "../../common/fdt_cpus.h"
#include "../../common/direct_map.h"
#include "../../common/percpu.h"
#include "../../common/psci.h"
#ifdef KRNL_PINE_A64_PLUS
#include "../pine-a64-plus/audio.h"
#include "../pine-a64-plus/boot_screen.h"
#include "../pine-a64-plus/gpu.h"
#include "../pine-a64-plus/platform.h"
#endif

extern "C" {

extern char _kernel_end[];
void hal_vectors();
extern "C" const uint64_t hal_secondary_start_pa;
int64_t hal_psci_suspend(uint64_t function, uint64_t state, void* context, bool smc);
[[noreturn]] void hal_enter_user_mode_asm(const void* frame);
}

namespace {

#ifdef KRNL_PINE_A64_PLUS
constexpr bool kPine = true;
pine::BootScreen g_screen;
pine::Platform g_platform;
pine::audio::Status g_audio_status = pine::audio::Status::disabled;
bool g_mali_clock_failed = false;
bool g_dw_apb_uart = true;

void boot_report(void (*put)(const char*, size_t)) {
    constexpr char kSupplyFailed[] = "[hal] PINE A64+ audio: AXP803 headphone supply unavailable\n";
    constexpr char kPllFailed[] = "[hal] PINE A64+ audio: PLL did not lock\n";
    constexpr char kAudioReady[] = "[hal] PINE A64+ audio: headphone supply and PLL ready\n";
    constexpr char kMaliPllFailed[] = "[hal] PINE A64+ Mali: GPU PLL did not lock\n";
    if (g_mali_clock_failed) put(kMaliPllFailed, sizeof(kMaliPllFailed) - 1);
    switch (g_audio_status) {
    case pine::audio::Status::supply_failed:
        put(kSupplyFailed, sizeof(kSupplyFailed) - 1);
        break;
    case pine::audio::Status::pll_failed:
        put(kPllFailed, sizeof(kPllFailed) - 1);
        break;
    case pine::audio::Status::ready:
        put(kAudioReady, sizeof(kAudioReady) - 1);
        break;
    case pine::audio::Status::disabled:
        break;
    }
}
#else
constexpr bool kPine = false;
#endif
constexpr uint64_t kDirectBase  = 0xFFFF000000000000ULL;
constexpr uintptr_t kUartBase = kDirectBase + (kPine ? 0x01c28000 : 0x09000000);

constexpr uint32_t kIpiSgi   = 0;
constexpr uint32_t kTimerIrq = 30;
constexpr uint32_t kLocalIrqs = (1u << kIpiSgi) | (1u << kTimerIrq);
constexpr uint32_t kUartIrq = kPine ? 32 : 33;

hal::arm::Gic g_gic;
uintptr_t g_uart_base = kUartBase;
uint32_t g_uart_irq = kUartIrq;
uint32_t g_ecam_buses = kPine ? 0 : 256;
uintptr_t g_ecam_base = kPine ? 0 : 0x4010000000ULL;
uintptr_t g_virtio_mmio_base = kPine ? 0 : 0x0a000000ULL;

struct TrapFrame;

struct alignas(64) Cpu {
    uint64_t stack_top; // read by hal_secondary_start with the MMU off
    uint64_t hw_id;     // MPIDR affinity
    uint32_t id;
    hal::AspaceId aspace;        // address space of the current task
    hal::AspaceId loaded_aspace; // address space in TTBR0
    TrapFrame* task;
    hal::TaskContext* ctx;
    bool stepping; // MDSCR_EL1.SS
    hal::arm::GicCpu gic;
    hal::CpuTopology topo;
    alignas(64) uint64_t suspend[24]; // registers over a power-down, see hal_psci_suspend
    void (*entry)(hal::CpuId);
    alignas(16) uint8_t stack[16384]; // secondary CPUs only, the boot CPU keeps its boot stack
};
static_assert(__builtin_offsetof(Cpu, stack_top) == 0);
hal::PerCpu<Cpu> g_cpu;
hal::psci::Psci g_psci;

void init_cpu_record(Cpu& c, uint32_t id, uint64_t hw_id) {
    c.stack_top = reinterpret_cast<uint64_t>(&c.stack[sizeof(c.stack)]);
    c.id = id;
    c.hw_id = hw_id;
    c.aspace = hal::kInvalidAspace;
    c.loaded_aspace = 0xFFFFFFFFu;
}

// TPIDR_EL1 holds the calling CPU's record.
inline Cpu& this_cpu() {
    Cpu* c;
    asm volatile("mrs %0, tpidr_el1" : "=r"(c));
    return *c;
}
inline void set_this_cpu(Cpu& c) { asm volatile("msr tpidr_el1, %0" : : "r"(&c)); }

hal::CpuId current_cpu_id() { return this_cpu().id; }

constexpr uintptr_t kUserVirtBase = 0x0000001000000000ULL; // L1[64] (64 GiB)
constexpr size_t    kUserVirtSize = 1024ULL * 1024 * 1024; // 1 GiB per-process VA space (dynamic L3 PTs)
constexpr size_t    kDevL1First   = 65;                    // Device-mapping window (PCI BARs) after the user window
constexpr size_t    kDevL1Count   = 16;                    // 16 GiB, L2/L3 tables allocated on demand
constexpr uintptr_t kDevVirtBase  = kUserVirtBase + kUserVirtSize;
constexpr size_t    kDevVirtSize  = kDevL1Count * (1ULL << 30);

inline uint32_t mmio_read32(uintptr_t addr) {
    return *reinterpret_cast<volatile uint32_t*>(addr);
}

inline void mmio_write32(uintptr_t addr, uint32_t val) {
    *reinterpret_cast<volatile uint32_t*>(addr) = val;
}

void uart_putc_raw(char c) {
#ifdef KRNL_PINE_A64_PLUS
    if (g_dw_apb_uart) {
        // U-Boot configured the baud rate and pins. A missing clock must not stall HDMI logging.
        for (unsigned retry = 0; retry < 10000; ++retry) {
            if (mmio_read32(g_uart_base + 0x14) & (1u << 5)) {
                mmio_write32(g_uart_base, static_cast<uint8_t>(c));
                break;
            }
        }
        return;
    }
#endif
    while ((mmio_read32(g_uart_base + 0x18) & (1u << 5)) != 0) {}
    mmio_write32(g_uart_base, static_cast<uint8_t>(c));
}

void console_putc(char c) {
#ifdef KRNL_PINE_A64_PLUS
    g_screen.write(&c, 1);
#endif
    if (c == '\n') uart_putc_raw('\r');
    uart_putc_raw(c);
}

void console_write(const char* str, size_t len) {
#ifdef KRNL_PINE_A64_PLUS
    g_screen.write(str, len);
#endif
    for (size_t i = 0; i < len; ++i) {
        if (str[i] == '\n') uart_putc_raw('\r');
        uart_putc_raw(str[i]);
    }
}

uint64_t timer_freq() {
    uint64_t f;
    asm volatile("mrs %0, cntfrq_el0" : "=r"(f));
    return f;
}

// A64 UNKNOWN1 affects both the physical and virtual counter during carries.
constexpr uint32_t kCounterRetryMask = kPine ? 0x3ffu : 0u;

uint64_t timer_now() {
    return abi::read_stable_counter(kCounterRetryMask, [] {
        uint64_t t;
        asm volatile("mrs %0, cntpct_el0" : "=r"(t));
        return t;
    });
}

void timer_set_next(uint64_t deadline_ticks) {
    asm volatile("msr cntp_cval_el0, %0" : : "r"(deadline_ticks));
    uint64_t ctl = 1;
    asm volatile("msr cntp_ctl_el0, %0" : : "r"(ctl));
    asm volatile("isb");
}

hal::MemMap g_mem{0x48000000ULL, kDirectBase};
hal::BootModule g_boot_modules[hal::kMaxBootModules];

bool irq_enable(hal::IrqId irq) {
    if (irq >= g_gic.lines()) return false;
    g_gic.enable(irq, g_cpu[0].gic);
    return true;
}

hal::PhysAddr probe_virtio_mmio(uint32_t want_dev_id) {
    if (!g_virtio_mmio_base) return 0;
    for (uint32_t i = 0; i < 32; ++i) {
        const uintptr_t base = g_virtio_mmio_base + static_cast<uintptr_t>(i) * 0x200ULL;
        const uint32_t magic = mmio_read32(kDirectBase + base + 0x00), dev_id = mmio_read32(kDirectBase + base + 0x08);
        if (magic == 0x74726976u && dev_id == want_dev_id) {
            return static_cast<hal::PhysAddr>(base);
        }
    }
    return 0;
}

void discover_dtb_memory(uintptr_t dtb_addr) {
    g_mem.clear();
    // RAM up to the image end, rounded to the 2 MiB kernel mapping granule, stays reserved.
    const uintptr_t reserved_end = ((reinterpret_cast<uintptr_t>(_kernel_end) - kDirectBase) + 0x1FFFFFu) & ~uintptr_t{0x1FFFFF};
    hal::fdt::FdtView fdt;
    if (hal::fdt::FdtView::parse(kDirectBase + dtb_addr, fdt)) {
        bool found_virtio = false;
        fdt.walk([&](const hal::fdt::Node& n) {
            if (!n.is_okay()) return;
            if ((n.device_type && hal::fdt::detail::str_eq(n.device_type, "memory")) ||
                (n.depth == 1 && hal::fdt::detail::str_starts_with(n.name, "memory"))) {
                for (size_t i = 0; i < n.reg_count(); ++i) {
                    uint64_t base = 0, size = 0;
                    if (!n.get_reg(i, base, size) || size == 0) continue;
                    const uint64_t end = base + size;
                    if (end > reserved_end) {
                        const uint64_t usable_base = base < reserved_end ? reserved_end : base;
                        g_mem.add(usable_base, end - usable_base);
                    }
                }
            } else if (n.has_compatible("arm,pl011")) {
                uint64_t addr = 0, sz = 0;
                if (!n.get_reg(0, addr, sz) || !addr) return;
                g_uart_base = kDirectBase + static_cast<uintptr_t>(addr);
#ifdef KRNL_PINE_A64_PLUS
                g_dw_apb_uart = false;
#endif
                uint32_t irq = 0;
                if (n.first_irq(irq) && irq != 0) g_uart_irq = irq;
            } else if (n.has_compatible("arm,cortex-a15-gic") || n.has_compatible("arm,gic-400")) {
                uint64_t a0 = 0, s0 = 0, a1 = 0, s1 = 0;
                if (n.get_reg(0, a0, s0) && n.get_reg(1, a1, s1) && a0 != 0 && a1 != 0) {
                    g_gic.set_v2(kDirectBase + static_cast<uintptr_t>(a0), kDirectBase + static_cast<uintptr_t>(a1));
                }
            } else if (n.has_compatible("arm,gic-v3")) {
                uint64_t addr = 0, size = 0;
                if (!n.get_reg(0, addr, size) || addr == 0) return;
                g_gic.set_v3(kDirectBase + static_cast<uintptr_t>(addr));
                for (uint32_t i = 1; i <= n.redist_regions && n.get_reg(i, addr, size); ++i) {
                    (void)g_gic.add_redist_region(kDirectBase + static_cast<uintptr_t>(addr), size);
                }
            } else if (!kPine && n.has_compatible("pci-host-ecam-generic")) {
                uint64_t addr = 0, sz = 0;
                if (n.get_reg(0, addr, sz) && addr != 0) {
                    g_ecam_base = static_cast<uintptr_t>(addr);
                    if ((sz >> 20) != 0 && (sz >> 20) < 256) g_ecam_buses = static_cast<uint32_t>(sz >> 20);
                }
            } else if (!kPine && n.has_compatible("virtio,mmio")) {
                uint64_t addr = 0, sz = 0;
                if (n.get_reg(0, addr, sz) && addr != 0) {
                    if (!found_virtio || static_cast<uintptr_t>(addr) < g_virtio_mmio_base) {
                        g_virtio_mmio_base = static_cast<uintptr_t>(addr);
                        found_virtio = true;
                    }
                }
            }
        });
    }

    if (g_mem.count() == 0) {
        g_mem.add(reserved_end, 64 * 1024 * 1024);
    }
}

// All RAM and MMIO are mapped through TTBR1 (kDirectBase + pa); TTBR0 is pure user space.
constexpr uint64_t kDirectMax   = 1ULL << 48;
constexpr uint64_t kIdentityMax = 64ULL << 30;

uintptr_t phys_ptr(hal::PhysAddr pa) { return static_cast<uintptr_t>(kDirectBase + pa); }
uint64_t ptr_phys(const void* p) { return reinterpret_cast<uint64_t>(p) - kDirectBase; } // of a phys_ptr()

alignas(4096) uint64_t g_direct_l0[512];
alignas(4096) uint64_t g_direct_l1[512]; // the first 512 GiB
alignas(4096) uint64_t g_kern_l1[512];
alignas(4096) uint64_t g_kern_l2[512];
alignas(4096) uint64_t g_tail_l2[512]; // last, partly used GiB of RAM
#ifdef KRNL_PINE_A64_PLUS
alignas(4096) uint64_t g_screen_l2[512];
#endif
// Per-process root table; the user window's L2 and first L3 hang off l1[64]. IDs double as ASIDs.
struct AspaceRec {
    uint64_t* l1;
};
hal::AspaceRegistry<AspaceRec> g_aspaces;
uint32_t g_asid_bits = 8;

constexpr uint64_t kDescValid = 1ULL << 0;
constexpr uint64_t kDescTable = 1ULL << 1;
constexpr uint64_t kDescPage  = 1ULL << 1;
constexpr uint64_t kAttrDev   = 0ULL << 2;
constexpr uint64_t kAttrNorm  = 1ULL << 2;
constexpr uint64_t kAttrNc    = 2ULL << 2; // Normal Non-cacheable (write-combining)
constexpr uint64_t kMair      = 0x000000000044FF00ULL; // Attr0 Device-nGnRnE, Attr1 Normal WB, Attr2 Normal NC
constexpr uint64_t kApEl1Rw   = 0ULL << 6;
constexpr uint64_t kApEl0Rw   = 1ULL << 6;
constexpr uint64_t kApEl0Ro   = 3ULL << 6;
constexpr uint64_t kShInner   = 3ULL << 8;
constexpr uint64_t kAf        = 1ULL << 10;
constexpr uint64_t kNg        = 1ULL << 11; // Non-Global (tagged by TTBR0_EL1.ASID)
constexpr uint64_t kPxn       = 1ULL << 53;
constexpr uint64_t kUxn       = 1ULL << 54;
constexpr uint64_t kRamAttr   = kDescValid | kAttrNorm | kApEl1Rw | kShInner | kAf | kUxn; // EL1-only block
constexpr uint64_t kRamBase   = 0x40000000ULL;
constexpr uint64_t kBlock2M   = 0x200000ULL;
uint64_t g_ram_end = kRamBase; // end of the identity-mapped RAM
uint64_t g_dma_base = 0, g_dma_end = 0;

bool uncached_ram(uint64_t pa) { return pa >= g_dma_base && pa < g_dma_end; }
uint64_t ram_attrs(uint64_t pa) {
    return uncached_ram(pa) ? (kRamAttr & ~kAttrNorm) | kAttrNc : kRamAttr;
}

#ifdef KRNL_PINE_A64_PLUS
void screen_write(const char* text, size_t size) {
    g_screen.write(text, size);
}

void init_boot_screen() {
    if (!g_screen.phys) return;
    // U-Boot's scanout lives at the top of DRAM, outside the allocator's cached map.
    constexpr size_t kScreenSlot = (kUserVirtBase >> 30) - 1;
    const uint64_t start = g_screen.phys & ~(kBlock2M - 1);
    for (size_t i = 0; start + i * kBlock2M < g_screen.phys + g_screen.size; ++i)
        g_screen_l2[i] = (start + i * kBlock2M) | kDescValid | kAttrNc | kApEl1Rw | kShInner | kAf | kPxn | kUxn;
    g_kern_l1[kScreenSlot] = reinterpret_cast<uint64_t>(g_screen_l2) | kDescValid | kDescTable;
    asm volatile("dsb ishst; isb" ::: "memory");
    g_screen.attach((kScreenSlot << 30) + g_screen.phys - start);
    constexpr char kBanner[] = "krnl on PINE A64+\n";
    screen_write(kBanner, sizeof(kBanner) - 1);
}
#endif

// 16-bit ASIDs (TCR.AS) when ID_AA64MMFR0_EL1.ASIDBits reports them.
uint64_t kernel_tcr() {
    uint64_t mmfr0;
    asm volatile("mrs %0, id_aa64mmfr0_el1" : "=r"(mmfr0));
    const bool asid16 = ((mmfr0 >> 4) & 0xFu) == 2u;
    uint64_t pa_bits = mmfr0 & 0xFu;
    if (pa_bits > 5u) pa_bits = 5u; // 48 bits
    return (25ULL << 0) | (1ULL << 8) | (1ULL << 10) | (3ULL << 12) |                                         // TTBR0: 39 bits
           (16ULL << 16) | (1ULL << 24) | (1ULL << 26) | (3ULL << 28) | (2ULL << 30) |                        // TTBR1: 48 bits
           (pa_bits << 32) | (asid16 ? 1ULL << 36 : 0ULL);
}

void init_aarch64_mmu() {
    // TTBR1 maps [0..1 GiB) Device MMIO and [1..1.125 GiB) RAM initially; TTBR0 is empty (pure user space).
    g_direct_l1[0] = 0x00000000ULL | kDescValid | kAttrDev | kApEl1Rw | kAf | kPxn | kUxn;
    g_direct_l1[1] = ptr_phys(&g_kern_l2[0]) | kDescValid | kDescTable;
    for (size_t i = 0; i < 64; ++i) {
        const uint64_t pa = kRamBase + i * kBlock2M;
        g_kern_l2[i] = pa | ram_attrs(pa);
    }
    g_direct_l0[0] = ptr_phys(&g_direct_l1[0]) | kDescValid | kDescTable;

    const uint64_t mair = kMair;
    const uint64_t tcr = kernel_tcr();

    asm volatile("msr mair_el1, %0" : : "r"(mair));
    asm volatile("msr tcr_el1, %0" : : "r"(tcr));
    g_asid_bits = (tcr & (1ULL << 36)) ? 16u : 8u;
    asm volatile("msr ttbr0_el1, %0" : : "r"(ptr_phys(&g_kern_l1[0])));
    asm volatile("msr ttbr1_el1, %0" : : "r"(ptr_phys(&g_direct_l0[0])));
    asm volatile("tlbi vmalle1; dsb ish; isb" ::: "memory");

    uint64_t sctlr;
    asm volatile("mrs %0, sctlr_el1" : "=r"(sctlr));
    sctlr |= (1ULL << 0) | (1ULL << 2) | (1ULL << 12);
    asm volatile("msr sctlr_el1, %0" : : "r"(sctlr));
    const uint64_t cpacr = (3ULL << 20); // FPEN = 0b11: enable EL0/EL1 hardware FP/SIMD
    asm volatile("msr cpacr_el1, %0; isb" : : "r"(cpacr) : "memory");
}

struct PageFmt {
    static constexpr bool kGiant = true;
    uint64_t table(uint64_t pa) const { return pa | kDescValid | kDescTable; }
    uint64_t block(uint64_t pa) const { return pa | kRamAttr; }
    bool valid(uint64_t e) const { return (e & kDescValid) != 0; }
    uint64_t* next(uint64_t e) const {
        return (e & 3u) == 3u ? reinterpret_cast<uint64_t*>(phys_ptr(e & 0x0000FFFFFFFFF000ULL)) : nullptr;
    }
};

// Maps all RAM the device tree describes into TTBR1 (kDirectBase + pa).
void map_ram() {
    constexpr uint64_t kGiB = 1ULL << 30, kDevice = kDescValid | kAttrDev | kApEl1Rw | kAf | kPxn | kUxn;
    g_mem.clip(kDirectMax);
    uint64_t end = kRamBase;
    for (const hal::MemRegion& r : g_mem)
        if (r.size != 0 && r.base + r.size > end) end = r.base + r.size;
    if (end > kIdentityMax) end = kIdentityMax;
    for (size_t i = 0; i < 512 && kRamBase + i * kBlock2M < end; ++i) {
        const uint64_t pa = kRamBase + i * kBlock2M;
        g_kern_l2[i] = pa | ram_attrs(pa);
    }
    for (uint64_t pa = kRamBase + kGiB; pa < end; pa += kGiB) {
        if (end - pa >= kGiB) {
            g_direct_l1[pa >> 30] = pa | kRamAttr;
            continue;
        }
        for (size_t i = 0; i < 512 && pa + i * kBlock2M < end; ++i) g_tail_l2[i] = (pa + i * kBlock2M) | kRamAttr;
        g_direct_l1[pa >> 30] = ptr_phys(&g_tail_l2[0]) | kDescValid | kDescTable;
    }
    asm volatile("dsb ishst; isb" ::: "memory");
    g_ram_end = end;

    g_direct_l0[0] = PageFmt{}.table(ptr_phys(&g_direct_l1[0]));
    hal::map_direct(g_mem, g_direct_l0, kIdentityMax >> 30, end, PageFmt{});
    // Configuration space above the device gigabyte.
    const uint64_t ecam_end = g_ecam_base + (static_cast<uint64_t>(g_ecam_buses) << 20);
    if (g_ecam_base >= kGiB && ecam_end <= kDirectMax) {
        for (uint64_t pa = g_ecam_base & ~(kGiB - 1u); pa < ecam_end; pa += kGiB) {
            uint64_t& root = g_direct_l0[pa >> 39];
            if (root == 0) {
                void* t = g_mem.alloc(4096, end);
                if (!t) break;
                root = PageFmt{}.table(ptr_phys(t));
            }
            PageFmt{}.next(root)[(pa >> 30) & 511u] = pa | kDevice;
        }
        g_ecam_base += kDirectBase;
    }
    asm volatile("dsb ishst; isb" ::: "memory");
}

const hal::KernelCallbacks* g_callbacks = nullptr;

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
    uint64_t* l1 = zeroed_table();
    uint64_t* l2 = l1 ? zeroed_table() : nullptr;
    uint64_t* l3 = l2 ? zeroed_table() : nullptr;
    if (!l3) {
        if (l2) free_table(ptr_phys(l2));
        if (l1) free_table(ptr_phys(l1));
        g_aspaces.release(id);
        return hal::kInvalidAspace;
    }
    for (size_t i = 0; i < 512; ++i) l1[i] = g_kern_l1[i];
    l1[64] = ptr_phys(l2) | kDescValid | kDescTable;
    l2[0] = ptr_phys(l3) | kDescValid | kDescTable;
    g_aspaces.get(id)->l1 = l1;
    return id;
}

// Returns the table behind descriptor `e`, allocating a zeroed one if requested.
uint64_t* next_table(uint64_t& e, bool allocate) {
    if ((e & kDescValid) == 0) {
        if (!allocate || !g_callbacks || !g_callbacks->alloc_pt_page) return nullptr;
        const hal::PhysAddr pt_pa = g_callbacks->alloc_pt_page();
        if (pt_pa == 0) return nullptr;
        auto* p = reinterpret_cast<uint64_t*>(phys_ptr(pt_pa));
        for (size_t i = 0; i < 512; ++i) p[i] = 0;
        e = static_cast<uint64_t>(pt_pa) | kDescValid | kDescTable;
    }
    return reinterpret_cast<uint64_t*>(phys_ptr(e & 0x0000FFFFFFFFF000ULL));
}

uint64_t* walk_or_alloc_l3_pte(hal::AspaceId aspace, hal::VirtAddr va, bool allocate) {
    const AspaceRec* r = g_aspaces.get(aspace);
    if (!r) return nullptr;
    const uint64_t off = static_cast<uint64_t>(va - kUserVirtBase);
    const size_t l1_off = static_cast<size_t>(off >> 30); // 0 = user window, 1.. = device window
    const size_t l2_idx = static_cast<size_t>((off >> 21) & 0x1FFu);
    const size_t l3_idx = static_cast<size_t>((off >> 12) & 0x1FFu);
    uint64_t* l2 = next_table(r->l1[64 + l1_off], allocate);
    if (!l2) return nullptr;
    uint64_t* l3 = next_table(l2[l2_idx], allocate);
    return l3 ? &l3[l3_idx] : nullptr;
}

void aspace_destroy(hal::AspaceId aspace) {
    AspaceRec* r = g_aspaces.get(aspace);
    if (!r) return;
    // User window (l1[64]) and device window: free every L3 and L2 below the root.
    for (size_t e = 64; e < kDevL1First + kDevL1Count; ++e) {
        if ((r->l1[e] & (kDescValid | kDescTable)) != (kDescValid | kDescTable)) continue;
        uint64_t* l2 = reinterpret_cast<uint64_t*>(phys_ptr(r->l1[e] & 0x0000FFFFFFFFF000ULL));
        for (size_t d = 0; d < 512; ++d) {
            if ((l2[d] & kDescValid) != 0) free_table(static_cast<hal::PhysAddr>(l2[d] & 0x0000FFFFFFFFF000ULL));
        }
        free_table(ptr_phys(l2));
    }
    free_table(ptr_phys(r->l1));
    g_aspaces.release(aspace);
    for (uint32_t c = 0; c < g_cpu.count(); ++c) {
        if (g_cpu[c].loaded_aspace == aspace) g_cpu[c].loaded_aspace = 0xFFFFFFFFu;
    }
    const uint64_t arg = static_cast<uint64_t>(aspace) << 48;
    asm volatile("dsb ishst; tlbi aside1is, %0; dsb ish; isb" : : "r"(arg) : "memory");
}

bool aspace_query_page(hal::AspaceId aspace, hal::VirtAddr va, hal::PhysAddr* out_pa, uint32_t* out_flags) {
    if ((va & 0xFFF) != 0 || va < kUserVirtBase || va >= kDevVirtBase + kDevVirtSize) return false;
    const uint64_t* pte_ptr = walk_or_alloc_l3_pte(aspace, va, false);
    if (!pte_ptr || (*pte_ptr & (kDescValid | kDescPage)) != (kDescValid | kDescPage)) return false;
    const uint64_t pte = *pte_ptr;
    if ((pte & (1ULL << 6)) == 0) return false;
    if (out_pa) *out_pa = static_cast<hal::PhysAddr>(pte & 0x0000FFFFFFFFF000ULL);
    if (out_flags) {
        uint32_t f = hal::kMapRead;
        if ((pte & (1ULL << 7)) == 0) f |= hal::kMapWrite;
        if ((pte & kUxn) == 0) f |= hal::kMapExec;
        if ((pte & (7ULL << 2)) == kAttrDev) f |= hal::kMapDevice;
        if ((pte & (7ULL << 2)) == kAttrNc && !uncached_ram(pte & 0x0000FFFFFFFFF000ULL))
            f |= hal::kMapDevice | hal::kMapWriteCombine;
        *out_flags = f;
    }
    return true;
}

bool aspace_map_page(hal::AspaceId aspace, hal::VirtAddr va, hal::PhysAddr pa, uint32_t flags) {
    if ((va & 0xFFF) != 0 || (pa & 0xFFF) != 0) return false;
    if (va < kUserVirtBase || va >= kDevVirtBase + kDevVirtSize) return false;
    if (!g_aspaces.get(aspace)) return false;

    const uint64_t tlbi_arg = (static_cast<uint64_t>(aspace) << 48) |
                              ((static_cast<uint64_t>(va) >> 12) & 0xFFFFFFFFFFFULL);
    uint64_t* pte_ptr = walk_or_alloc_l3_pte(aspace, va, flags != 0);
    if (!pte_ptr) return (flags == 0);
    if (flags == 0) {
        *pte_ptr = 0;
        asm volatile("dsb ishst; tlbi vae1is, %0; dsb ish; isb" : : "r"(tlbi_arg) : "memory");
        return true;
    }

    uint64_t attr = (flags & hal::kMapDevice)
        ? ((flags & hal::kMapWriteCombine) ? (kAttrNc | kShInner) : kAttrDev)
        : ((uncached_ram(pa) ? kAttrNc : kAttrNorm) | kShInner);
    uint64_t ap = (flags & hal::kMapWrite) ? kApEl0Rw : kApEl0Ro;
    uint64_t pte = pa | kDescValid | kDescPage | attr | ap | kAf | kNg | kPxn;
    if ((flags & hal::kMapExec) == 0) pte |= kUxn;

    *pte_ptr = pte;
    asm volatile("dsb ishst; tlbi vae1is, %0; dsb ish; isb" : : "r"(tlbi_arg) : "memory");
    return true;
}

void aspace_switch(hal::AspaceId aspace) {
    Cpu& me = this_cpu();
    if (me.loaded_aspace == aspace) return;
    me.loaded_aspace = aspace;
    uint64_t ttbr = ptr_phys(&g_kern_l1[0]);
    if (const AspaceRec* r = g_aspaces.get(aspace)) ttbr = (static_cast<uint64_t>(aspace) << 48) | ptr_phys(r->l1);
    asm volatile("msr ttbr0_el1, %0; isb" : : "r"(ttbr) : "memory");
}

void phys_write(hal::PhysAddr pa, const void* src, size_t len) {
    auto* d = reinterpret_cast<uint8_t*>(phys_ptr(pa));
    const auto* s = static_cast<const uint8_t*>(src);
    for (size_t i = 0; i < len; ++i) d[i] = s[i];
}

void icache_sync(hal::PhysAddr pa, size_t len) {
    uint64_t ctr = 0;
    asm volatile("mrs %0, ctr_el0" : "=r"(ctr));
    const uintptr_t line = 4u << (ctr >> 16 & 15u), end = phys_ptr(pa) + len;
    for (uintptr_t a = phys_ptr(pa) & ~(line - 1u); a < end; a += line) asm volatile("dc cvau, %0" : : "r"(a) : "memory");
    asm volatile("dsb ish; ic ialluis; dsb ish; isb" ::: "memory");
}

void phys_zero(hal::PhysAddr pa, size_t len) {
    auto* d = reinterpret_cast<uint8_t*>(phys_ptr(pa));
    for (size_t i = 0; i < len; ++i) d[i] = 0;
}

// Numbers the CPUs, the boot CPU first, and allocates their records.
void init_cpu_records(const hal::fdt::FdtView& fdt) {
    const uint32_t cap = hal::fdt::count_cpus(fdt) + 1u;
    auto* nodes = static_cast<hal::fdt::CpuNode*>(
        g_mem.alloc(cap * sizeof(hal::fdt::CpuNode), g_ram_end));
    if (!nodes) return;
    uint32_t n = hal::fdt::list_cpus(fdt, g_cpu[0].hw_id, nodes, cap);
    if (!g_gic.v3() && n > hal::arm::Gic::kMaxV2Cpus) {
        n = hal::arm::Gic::kMaxV2Cpus;
        constexpr char kMsg[] = "[hal] GICv2 reaches only 8 CPUs, the others stay off\n";
        console_write(kMsg, sizeof(kMsg) - 1);
    }
    g_cpu[0].topo = nodes[0].topo;
    (void)g_cpu.grow(n, g_mem, g_ram_end, [&](uint32_t c, Cpu& rec) {
        init_cpu_record(rec, c, nodes[c].hw_id);
        rec.topo = nodes[c].topo;
    });
}

// The device tree's cpu-map, else the MPIDR: with MT set the lowest affinity level counts threads.
bool cpu_topology(hal::CpuTopology* out) {
    const Cpu& me = this_cpu();
    *out = me.topo;
    if (out->valid) return true;
    uint64_t mpidr;
    asm volatile("mrs %0, mpidr_el1" : "=r"(mpidr));
    const uint32_t a0 = mpidr & 0xFFu, a1 = (mpidr >> 8) & 0xFFu, a2 = (mpidr >> 16) & 0xFFu;
    const bool mt = (mpidr & (1u << 24)) != 0;
    *out = hal::CpuTopology{.hw_id = static_cast<uint32_t>(me.hw_id), .package = mt ? a2 : a1, .die = 0,
                            .core = mt ? a1 : a0, .thread = mt ? a0 : 0u, .node = 0, .valid = 1};
    return true;
}

struct TrapFrame {
    uint64_t x[31];
    uint64_t sp_el0;
    uint64_t elr_el1;
    uint64_t spsr_el1;
};

static_assert(sizeof(TrapFrame) <= sizeof(hal::TaskContext), "TaskContext too small");
// g_callbacks declared above for dynamic L3 PT allocation.
alignas(16) const uint8_t g_zero_fpu[544]{};

void fpu_save(uint8_t* p) {
    uint64_t fpcr = 0, fpsr = 0;
    asm volatile(
        ".arch_extension fp\n"
        "stp q0,  q1,  [%[p], #0]\n"
        "stp q2,  q3,  [%[p], #32]\n"
        "stp q4,  q5,  [%[p], #64]\n"
        "stp q6,  q7,  [%[p], #96]\n"
        "stp q8,  q9,  [%[p], #128]\n"
        "stp q10, q11, [%[p], #160]\n"
        "stp q12, q13, [%[p], #192]\n"
        "stp q14, q15, [%[p], #224]\n"
        "stp q16, q17, [%[p], #256]\n"
        "stp q18, q19, [%[p], #288]\n"
        "stp q20, q21, [%[p], #320]\n"
        "stp q22, q23, [%[p], #352]\n"
        "stp q24, q25, [%[p], #384]\n"
        "stp q26, q27, [%[p], #416]\n"
        "stp q28, q29, [%[p], #448]\n"
        "stp q30, q31, [%[p], #480]\n"
        "mrs %[fpcr], fpcr\n"
        "mrs %[fpsr], fpsr\n"
        "str %[fpcr], [%[p], #512]\n"
        "str %[fpsr], [%[p], #520]\n"
        ".arch_extension nofp\n"
        : [fpcr] "=&r"(fpcr), [fpsr] "=&r"(fpsr)
        : [p] "r"(p)
        : "memory");
}

void fpu_restore(const uint8_t* p) {
    uint64_t fpcr = 0, fpsr = 0;
    asm volatile(
        ".arch_extension fp\n"
        "ldp q0,  q1,  [%[p], #0]\n"
        "ldp q2,  q3,  [%[p], #32]\n"
        "ldp q4,  q5,  [%[p], #64]\n"
        "ldp q6,  q7,  [%[p], #96]\n"
        "ldp q8,  q9,  [%[p], #128]\n"
        "ldp q10, q11, [%[p], #160]\n"
        "ldp q12, q13, [%[p], #192]\n"
        "ldp q14, q15, [%[p], #224]\n"
        "ldp q16, q17, [%[p], #256]\n"
        "ldp q18, q19, [%[p], #288]\n"
        "ldp q20, q21, [%[p], #320]\n"
        "ldp q22, q23, [%[p], #352]\n"
        "ldp q24, q25, [%[p], #384]\n"
        "ldp q26, q27, [%[p], #416]\n"
        "ldp q28, q29, [%[p], #448]\n"
        "ldp q30, q31, [%[p], #480]\n"
        "ldr %[fpcr], [%[p], #512]\n"
        "ldr %[fpsr], [%[p], #520]\n"
        "msr fpcr, %[fpcr]\n"
        "msr fpsr, %[fpsr]\n"
        ".arch_extension nofp\n"
        : [fpcr] "=&r"(fpcr), [fpsr] "=&r"(fpsr)
        : [p] "r"(p)
        : "memory");
}

uint64_t rtc_read_epoch() {
    if (kPine) return 1767225600ULL;
    // ARM PL031 RTC at 0x09010000 on QEMU virt: RTCDR (+0x00) gives Unix epoch seconds.
    const uint32_t sec = *reinterpret_cast<const volatile uint32_t*>(kDirectBase + 0x09010000UL);
    return (sec >= 1577836800u) ? static_cast<uint64_t>(sec) : 1767225600ULL;
}

void register_callbacks(const hal::KernelCallbacks* callbacks) {
    g_callbacks = callbacks;
    // ASID 0 belongs to the kernel.
    g_aspaces.init(callbacks, phys_ptr, (1u << g_asid_bits) - 1u);
}

bool user_range_valid(hal::VirtAddr addr, size_t len) {
    const uintptr_t end = kUserVirtBase + kUserVirtSize;
    return addr >= kUserVirtBase && addr <= end && len <= end - addr;
}

bool translate_user_page(hal::VirtAddr va, bool write, hal::PhysAddr* out_pa) {
    Cpu& me = this_cpu();
    const hal::AspaceId aspace = me.loaded_aspace;
    if (va < kUserVirtBase || va >= kUserVirtBase + kUserVirtSize) return false;
    const uint64_t* pte_ptr = walk_or_alloc_l3_pte(aspace, va & ~0xFFFULL, false);
    if (!pte_ptr) return false;
    const uint64_t pte = *pte_ptr;
    if ((pte & (kDescValid | kDescPage)) != (kDescValid | kDescPage)) return false;
    if ((pte & (1ULL << 6)) == 0) return false; // AP[1]=0 means EL1-only
    if (write && (pte & (1ULL << 7)) != 0) return false; // AP[2]=1 means read-only
    *out_pa = (pte & 0x0000FFFFFFFFF000ULL) | (va & 0xFFFULL);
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

void task_init_context(hal::TaskContext* ctx, hal::VirtAddr entry, hal::VirtAddr user_sp, hal::Word arg0) {
    auto* f = reinterpret_cast<TrapFrame*>(ctx->storage);
    auto* bytes = reinterpret_cast<uint8_t*>(f);
    for (size_t i = 0; i < sizeof(TrapFrame); ++i) bytes[i] = 0;
    ctx->fpu_valid = 0;
    ctx->tls = 0;
    ctx->step = false;
    f->x[0] = arg0;
    f->sp_el0 = user_sp;
    f->elr_el1 = entry;
    f->spsr_el1 = 0;
}

// Saved user registers in report order for kernel fault logs.
constexpr uint64_t kSpsrSs = 1ull << 21;

constexpr hal::RegDesc kCtxRegs[] = {
    {"pc", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, elr_el1)), 8, hal::RegRole::kPc},
    {"sp", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, sp_el0)), 8, hal::RegRole::kSp},
    {"fp", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, x[29])), 8, hal::RegRole::kFp},
    {"lr", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, x[30])), 8, hal::RegRole::kRa},
    {"x0", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, x[0])), 8, hal::RegRole::kGp},
    {"x1", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, x[1])), 8, hal::RegRole::kGp},
    {"x2", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, x[2])), 8, hal::RegRole::kGp},
    {"x3", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, x[3])), 8, hal::RegRole::kGp},
    {"x4", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, x[4])), 8, hal::RegRole::kGp},
    {"x5", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, x[5])), 8, hal::RegRole::kGp},
    {"x6", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, x[6])), 8, hal::RegRole::kGp},
    {"x7", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, x[7])), 8, hal::RegRole::kGp},
    {"x8", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, x[8])), 8, hal::RegRole::kGp},
    {"x9", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, x[9])), 8, hal::RegRole::kGp},
    {"x10", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, x[10])), 8, hal::RegRole::kGp},
    {"x11", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, x[11])), 8, hal::RegRole::kGp},
    {"x12", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, x[12])), 8, hal::RegRole::kGp},
    {"x13", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, x[13])), 8, hal::RegRole::kGp},
    {"x14", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, x[14])), 8, hal::RegRole::kGp},
    {"x15", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, x[15])), 8, hal::RegRole::kGp},
    {"x16", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, x[16])), 8, hal::RegRole::kGp},
    {"x17", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, x[17])), 8, hal::RegRole::kGp},
    {"x18", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, x[18])), 8, hal::RegRole::kGp},
    {"x19", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, x[19])), 8, hal::RegRole::kGp},
    {"x20", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, x[20])), 8, hal::RegRole::kGp},
    {"x21", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, x[21])), 8, hal::RegRole::kGp},
    {"x22", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, x[22])), 8, hal::RegRole::kGp},
    {"x23", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, x[23])), 8, hal::RegRole::kGp},
    {"x24", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, x[24])), 8, hal::RegRole::kGp},
    {"x25", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, x[25])), 8, hal::RegRole::kGp},
    {"x26", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, x[26])), 8, hal::RegRole::kGp},
    {"x27", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, x[27])), 8, hal::RegRole::kGp},
    {"x28", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, x[28])), 8, hal::RegRole::kGp},
    {"spsr", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, spsr_el1)), 8, hal::RegRole::kStatus, 0xF0000000},
};
bool ctx_reg(const hal::TaskContext* ctx, uint32_t idx, hal::CtxReg& out) {
    return hal::ctx_reg_from_table(kCtxRegs, sizeof(kCtxRegs) / sizeof(kCtxRegs[0]), ctx, idx, out);
}
bool ctx_set_reg(hal::TaskContext* ctx, uint32_t idx, hal::Word value) {
    return hal::ctx_set_reg_from_table(kCtxRegs, sizeof(kCtxRegs) / sizeof(kCtxRegs[0]), ctx, idx, value);
}

void ctx_set_step(hal::TaskContext* ctx, bool on) {
    auto* f = reinterpret_cast<TrapFrame*>(ctx);
    f->spsr_el1 = on ? f->spsr_el1 | kSpsrSs : f->spsr_el1 & ~kSpsrSs;
    ctx->step = on;
}

hal::Word ctx_get_retval(const hal::TaskContext* ctx) {
    return reinterpret_cast<const TrapFrame*>(ctx)->x[0];
}

void ctx_set_retval(hal::TaskContext* ctx, hal::Word value) {
    reinterpret_cast<TrapFrame*>(ctx)->x[0] = value;
}

void task_grant_io(hal::TaskContext* /*ctx*/) {}

void ctx_store(hal::TaskContext* ctx) {
    if (!ctx || this_cpu().ctx != ctx) return;
    fpu_save(ctx->fpu);
    asm volatile("mrs %0, tpidr_el0" : "=r"(ctx->tls)); // user code may change it
    ctx->fpu_valid = 1;
}

void ctx_load(const hal::TaskContext* ctx) {
    if (!ctx || this_cpu().ctx != ctx) return;
    fpu_restore(ctx->fpu_valid ? ctx->fpu : g_zero_fpu);
    asm volatile("msr tpidr_el0, %0" : : "r"(ctx->tls));
}

void ctx_set_tls(hal::TaskContext* ctx, hal::Word tls) {
    ctx_store(ctx);
    ctx->tls = tls;
    ctx_load(ctx);
}

hal::Word ctx_get_tls(const hal::TaskContext* ctx) { return ctx->tls; }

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

// Before user mode: the CPU steps only tasks that ask for it.
void update_step(Cpu& me) {
    const bool step = me.ctx && me.ctx->step;
    if (step == me.stepping) return;
    me.stepping = step;
    asm volatile("msr oslar_el1, xzr; msr mdscr_el1, %0; isb" : : "r"(static_cast<uint64_t>(step)) : "memory");
}

[[noreturn]] void task_run_current() {
    Cpu& me = this_cpu();
    update_step(me);
    aspace_switch(me.aspace);
    // This CPU's first task may be resuming after migration. Use the same
    // stack frame as an exception return, keeping SP_EL1 on the kernel stack.
    alignas(16) TrapFrame frame = *me.task;
    hal_enter_user_mode_asm(&frame);
}

uint32_t pci_read32(uint8_t bus, uint8_t slot, uint8_t func, uint16_t offset) {
    if (bus >= g_ecam_buses || slot >= 32 || func >= 8 || offset >= 0x1000u) return 0xFFFFFFFFu;
    const uintptr_t addr = g_ecam_base | (static_cast<uintptr_t>(bus) << 20) |
                           (static_cast<uintptr_t>(slot) << 15) |
                           (static_cast<uintptr_t>(func) << 12) |
                           (static_cast<uintptr_t>(offset) & 0xFFCu);
    return abi::le32_to_cpu(*reinterpret_cast<const volatile uint32_t*>(addr));
}

void pci_write32(uint8_t bus, uint8_t slot, uint8_t func, uint16_t offset, uint32_t val) {
    if (bus >= g_ecam_buses || slot >= 32 || func >= 8 || offset >= 0x1000u) return;
    const uintptr_t addr = g_ecam_base | (static_cast<uintptr_t>(bus) << 20) |
                           (static_cast<uintptr_t>(slot) << 15) |
                           (static_cast<uintptr_t>(func) << 12) |
                           (static_cast<uintptr_t>(offset) & 0xFFCu);
    *reinterpret_cast<volatile uint32_t*>(addr) = abi::cpu_to_le32(val);
}

const char* cpu_start(hal::CpuId target_cpu, void (*entry)(hal::CpuId)) {
    if (target_cpu == 0 || !g_cpu.has(target_cpu)) return "unknown CPU";
    Cpu& c = g_cpu[target_cpu];
    c.entry = entry;
    // The new CPU reads the record's first line before its caches are on.
    asm volatile("dc cvac, %0; dsb sy" : : "r"(&c) : "memory");
    const int64_t rc = g_psci.call(hal::psci::kCpuOn, c.hw_id, hal_secondary_start_pa, ptr_phys(&c));
    return rc == 0 ? nullptr : "refused by PSCI CPU_ON";
}

void ipi_send(hal::CpuId target_cpu) {
    if (g_cpu.has(target_cpu)) g_gic.send_sgi(g_cpu[target_cpu].gic, kIpiSgi);
}

[[noreturn]] void halt() { for (;;) asm volatile("wfe"); }

[[noreturn]] void cpu_idle() {
    asm volatile("msr daifclr, #2; isb"); // Unmask IRQ
    for (;;) asm volatile("wfi");
}

void wait_for_interrupt() {
    // A pending IRQ wakes WFI even when masked. Unmask only after waking.
    asm volatile("dsb sy; wfi; msr daifclr, #2; isb; msr daifset, #2; isb" ::: "memory");
}

bool idle_state(uint32_t idx, hal::IdleState* out) {
    if (idx >= g_psci.count()) return false;
    *out = g_psci[idx].info;
    return true;
}

// Comes back with the registers hal_psci_suspend does not keep set up again.
int64_t suspend_powered_down(uint32_t param) {
    Cpu& me = this_cpu();
    uint64_t cval, ctl;
    asm volatile("mrs %0, cntp_cval_el0; mrs %1, cntp_ctl_el0" : "=r"(cval), "=r"(ctl));
    ctx_store(me.ctx);
    const int64_t rc = hal_psci_suspend(hal::psci::kCpuSuspend, param, me.suspend, g_psci.smc);
    asm volatile("msr cntp_cval_el0, %0; msr cntp_ctl_el0, %1; isb" : : "r"(cval), "r"(ctl & 1u));
    (void)g_gic.init_cpu(me.gic, kLocalIrqs);
    ctx_load(me.ctx);
    return rc;
}

void idle_enter(uint32_t idx, const volatile uint32_t*) {
    const hal::psci::State& s = g_psci[idx];
    int64_t rc = -1;
    if (idx) {
        asm volatile("dsb sy" ::: "memory");
        rc = s.power_down ? suspend_powered_down(s.param) : g_psci.call(hal::psci::kCpuSuspend, s.param);
    }
    if (rc != 0) wait_for_interrupt(); // also when the firmware refuses the state
    else asm volatile("msr daifclr, #2; isb; msr daifset, #2; isb" ::: "memory");
}

[[noreturn]] void shutdown() {
    (void)g_psci.call(hal::psci::kSystemOff);
    halt();
}

[[noreturn]] void reboot() {
    asm volatile("dsb sy" ::: "memory");
    if (g_psci.available()) (void)g_psci.call(hal::psci::kSystemReset);
#ifdef KRNL_PINE_A64_PLUS
    constexpr uintptr_t kWatchdog = kDirectBase + 0x01c20ca0;
    mmio_write32(kWatchdog + 0x14, 1u); // Reset the whole SoC.
    mmio_write32(kWatchdog + 0x18, 1u); // Enable the watchdog at the shortest timeout.
    mmio_write32(kWatchdog + 0x10, (0x0a57u << 1) | 1u);
    asm volatile("dsb sy" ::: "memory");
#endif
    halt();
}

extern "C" uint8_t hal_reboot_start[], hal_reboot_end[];
uintptr_t g_reboot_dtb;
uint32_t g_reboot_dtb_size;
uint32_t g_reboot_target;

void reboot_poll() {
    const uint32_t target = __atomic_load_n(&g_reboot_target, __ATOMIC_ACQUIRE);
    if (!target || target != this_cpu().id) return;
    asm volatile("msr daifset, #0xf; msr cntp_ctl_el0, xzr; dsb sy; isb" ::: "memory");
    (void)g_psci.call(hal::psci::kCpuOff);
    halt(); // CPU_OFF failed. The boot CPU will reset the machine.
}

bool fast_reboot(uint32_t source, hal::PhysAddr scratch, bool execute) {
    constexpr uintptr_t dest = kRamBase + kBlock2M;
    const auto* image = reinterpret_cast<const uint8_t*>(phys_ptr(source));
    const auto* header = reinterpret_cast<const uint64_t*>(image);
    const uint64_t size = header[2];
    const auto bytes = *reinterpret_cast<const uint32_t*>(image + 72);
    const auto length = static_cast<size_t>(hal_reboot_end - hal_reboot_start);
    auto matches = [image](size_t offset, const char* tag, size_t count) {
        for (size_t i = 0; i < count; ++i)
            if (image[offset + i] != static_cast<uint8_t>(tag[i])) return false;
        return true;
    };
    if (!g_reboot_dtb_size || !g_psci.available() || length > 4096 ||
        header[1] != kBlock2M || header[3] != 2 || size < bytes || size > 0x48000000 - dest || (size & 4095) ||
        dest + size > g_ram_end || source < dest || source + uint64_t{bytes} > scratch ||
        !matches(56, "ARM\x64", 4) || !matches(64, "KRNLFB01", 8) ||
        !matches(80, kPine ? "PINE" : "VIRT", 4)) return false;
    const uintptr_t dtb_end = g_reboot_dtb + g_reboot_dtb_size;
    if (dtb_end > kRamBase + 128 * 1024 * 1024 || (g_reboot_dtb < dest + size && dtb_end > dest)) return false;
    if (!execute) return true;
    if (this_cpu().id) return false;

    __builtin_memcpy(reinterpret_cast<void*>(phys_ptr(scratch)), hal_reboot_start, length);
    // The next instruction fetch after disabling the MMU can bypass all caches.
    uint64_t ctr;
    asm volatile("mrs %0, ctr_el0" : "=r"(ctr));
    const size_t line = 4u << ((ctr >> 16) & 15u);
    for (size_t off = 0; off < length; off += line)
        asm volatile("dc cvac, %0" : : "r"(phys_ptr(scratch) + off) : "memory");
    asm volatile("dsb sy; ic iallu; dsb sy; isb" ::: "memory");
    // After this point a failure requires a full reset. Wait for firmware to
    // confirm CPU_OFF before overwriting the old stacks and page tables.
    // The A64 firmware uses one auxiliary processor for all power transitions.
    for (uint32_t i = g_cpu.count() - 1; i > 0; --i) {
        __atomic_store_n(&g_reboot_target, i, __ATOMIC_RELEASE);
        ipi_send(i);
        const uint64_t start = timer_now();
        while (g_psci.call(hal::psci::kAffinityInfo, g_cpu[i].hw_id) != 1) {
            if (timer_now() - start > timer_freq()) reboot();
        }
    }
    if (!kPine) {
        for (uint32_t id = 1; id <= 2; ++id) {
            const auto base = probe_virtio_mmio(id);
            if (!base) continue;
            mmio_write32(phys_ptr(base) + 0x70, 0);
            if (mmio_read32(phys_ptr(base) + 0x70)) reboot();
        }
    }
    // Reuse the direct map at VA 0 so the trampoline can turn off the MMU in place.
    asm volatile("msr daifset, #0xf; dsb ishst; msr ttbr0_el1, %0; isb; tlbi vmalle1; dsb ish; isb"
                 : : "r"(ptr_phys(g_direct_l1)) : "memory");
    using Jump = void (*)(uintptr_t, uintptr_t, size_t, uintptr_t, uintptr_t, uintptr_t);
    reinterpret_cast<Jump>(scratch)(g_reboot_dtb, source, bytes, dest, dest + size, dtb_end);
    __builtin_unreachable();
}

} // namespace

static void handle_trap(TrapFrame* frame, uint64_t kind) {
    Cpu& me = this_cpu();
    const bool from_user = (kind == 0 || kind == 1) && ((frame->spsr_el1 & 0xFu) == 0);
    if (from_user && me.task) *me.task = *frame;
    TrapFrame* caller = from_user ? me.task : nullptr;

    if (kind == 1 || kind == 3) {
        const uint32_t iar = g_gic.ack(), irq = g_gic.irq_id(iar);
        if (irq == kTimerIrq) {
            // Finish the level-triggered IRQ before the scheduler can go idle.
            asm volatile("msr cntp_ctl_el0, xzr; isb" ::: "memory");
        } else if (irq != kIpiSgi && irq < 1020) {
            // Mask level-triggered SPI in GICD until user driver clears device & calls kIrqWait.
            g_gic.mask(irq, me.gic);
        }
        // The callbacks may switch to another task, so the interrupt ends here.
        if (irq < hal::arm::Gic::kSpurious) g_gic.eoi(iar);
        if (irq != kTimerIrq && irq != kIpiSgi && irq < 1020 && g_callbacks && g_callbacks->on_irq) g_callbacks->on_irq(irq);
        if (irq == kIpiSgi && g_callbacks && g_callbacks->on_ipi) {
            g_callbacks->on_ipi(me.id);
        } else if (irq == kTimerIrq && g_callbacks && g_callbacks->on_timer_tick) {
            g_callbacks->on_timer_tick();
        }
        if (caller && me.task) *frame = *me.task;
        return;
    }

    uint64_t esr = 0, far = 0;
    asm volatile("mrs %0, esr_el1" : "=r"(esr));
    asm volatile("mrs %0, far_el1" : "=r"(far));
    const uint32_t ec = static_cast<uint32_t>((esr >> 26) & 0x3Fu);

    if (kind == 0 && ec == 0x15u) {
        if (g_callbacks && g_callbacks->on_syscall) {
            intptr_t res = g_callbacks->on_syscall(frame->x[8], frame->x[0], frame->x[1], frame->x[2]);
            if (caller && me.task == caller) caller->x[0] = static_cast<uint64_t>(res);
            else if (!caller) frame->x[0] = static_cast<uint64_t>(res);
        }
        if (caller && me.task) *frame = *me.task;
        return;
    }

    if (!from_user || kind != 0) halt();

    if ((ec == 0x3Cu || ec == 0x32u) && g_callbacks && caller) { // BRK, software step
        if (g_callbacks->on_debug_trap(ec == 0x32u ? hal::DebugTrap::kStep : hal::DebugTrap::kBreakpoint)) {
            *frame = *me.task;
            return;
        }
    }

    if (g_callbacks && g_callbacks->on_user_fault) {
        g_callbacks->on_user_fault(esr, frame->elr_el1, far);
        if (me.task) {
            *frame = *me.task;
            return;
        }
    }
    halt();
}

extern "C" void hal_trap_handler(TrapFrame* frame, uint64_t kind) {
    handle_trap(frame, kind);
    update_step(this_cpu());
}

extern "C" [[noreturn]] void hal_secondary_main(Cpu* cpu) {
    set_this_cpu(*cpu);
    // Enable the same 39-bit EL1 MMU configuration on secondary core.
    const uint64_t mair = kMair;
    const uint64_t tcr = kernel_tcr();
    asm volatile("msr mair_el1, %0" : : "r"(mair));
    asm volatile("msr tcr_el1, %0" : : "r"(tcr));
    asm volatile("msr ttbr0_el1, %0" : : "r"(ptr_phys(&g_kern_l1[0])));
    asm volatile("msr ttbr1_el1, %0; isb" : : "r"(ptr_phys(&g_direct_l0[0])));
    uint64_t sctlr;
    asm volatile("mrs %0, sctlr_el1" : "=r"(sctlr));
    sctlr |= (1ULL << 0) | (1ULL << 2) | (1ULL << 12);
    asm volatile("msr sctlr_el1, %0; isb" : : "r"(sctlr));
    const uint64_t cpacr = (3ULL << 20); // FPEN = 0b11: enable EL0/EL1 hardware FP/SIMD
    asm volatile("msr cpacr_el1, %0; isb" : : "r"(cpacr) : "memory");

    asm volatile("msr mdscr_el1, xzr; msr vbar_el1, %0; isb" : : "r"(reinterpret_cast<uint64_t>(&hal_vectors)));
    asm volatile("msr cntkctl_el1, %0; isb" : : "r"(2ULL)); // EL0VCTEN: allow EL0 reads of cntvct_el0
    if (!g_gic.init_cpu(cpu->gic, kLocalIrqs)) halt(); // stays offline
    cpu->entry(cpu->id);
    cpu_idle();
}

extern "C" [[noreturn]] void hal_main(uintptr_t dtb_addr) {
    if (kPine) {
        // Match MemMap's reservation of the kernel through the next 2 MiB boundary.
        g_dma_base = (ptr_phys(_kernel_end) + kBlock2M - 1u) & ~(kBlock2M - 1u);
        g_dma_end = g_dma_base + 32 * 1024 * 1024;
    }
    init_aarch64_mmu(); // first: without it unaligned accesses fault
    uint64_t mpidr;
    asm volatile("mrs %0, mpidr_el1" : "=r"(mpidr));
    init_cpu_record(g_cpu[0], 0, mpidr & 0xFF00FFFFFFULL);
    set_this_cpu(g_cpu[0]);
    g_gic.set_v2(kDirectBase + (kPine ? 0x01c81000 : 0x08000000), kDirectBase + (kPine ? 0x01c82000 : 0x08010000));
    if (!dtb_addr) dtb_addr = kRamBase;
    if (kPine && (dtb_addr < kRamBase || dtb_addr >= 0x48000000 ||
                  !hal::fdt::FdtView::is_valid(phys_ptr(dtb_addr), 0x48000000 - dtb_addr))) {
        constexpr char kMissingTree[] = "[hal] PINE A64+ requires a DTB in the first 128 MiB of RAM\n";
        console_write(kMissingTree, sizeof(kMissingTree) - 1);
        halt();
    }
    discover_dtb_memory(dtb_addr);
    hal::fdt::FdtView fdt;
    const bool have_dtb = hal::fdt::FdtView::parse(phys_ptr(dtb_addr), fdt);
    if (have_dtb) {
        g_reboot_dtb = dtb_addr;
        g_reboot_dtb_size = fdt.header().totalsize;
        g_mem.reserve(dtb_addr, g_reboot_dtb_size);
    }
#ifdef KRNL_PINE_A64_PLUS
    fdt.for_each_reserved([](uint64_t base, uint64_t size) { g_mem.reserve(base, size); });
    g_screen.discover(fdt);
    if (g_screen.phys) g_mem.clip(g_screen.phys & ~(kBlock2M - 1));
    const char* args = hal::fdt::bootargs(phys_ptr(dtb_addr));
    const bool graphical = g_screen.phys && args && hal::cmdline_has(args, "pine.gui=1");
    uint64_t spares = 0;
    uint32_t span = 0;
    if (graphical && g_screen.hdmi && !(g_screen.phys & 4095u) && hal::cmdline_has(args, "pine.de2=1")) {
        // Use only the very top of usable RAM. Keep these frames out of
        // both the page allocator and the cacheable direct map, including
        // its final 2 MiB block. Never cross a firmware reservation.
        const hal::MemRegion* last = nullptr;
        for (const auto& r : g_mem)
            if (r.size && (!last || r.base + r.size > last->base + last->size)) last = &r;
        // The Mali PP writes complete 16-row tiles, even at the bottom.
        const uint64_t padded = uint64_t{g_screen.stride} * 4 * ((g_screen.height + 15) & ~15u);
        const uint64_t bytes = 2 * ((padded + 4095u) & ~4095ULL);
        if (last && last->size >= bytes) {
            const uint64_t start = (last->base + last->size - bytes) & ~(kBlock2M - 1);
            if (start >= last->base && start >= 0x48000000 && start >= g_dma_end && g_platform.hdmi_mixer(fdt)) {
                g_mem.clip(start);
                spares = start;
                span = bytes / 2;
            }
        }
    }
#endif
    map_ram();
#ifdef KRNL_PINE_A64_PLUS
    init_boot_screen();
    const bool fel = args && hal::cmdline_has(args, "pine.fel=1");
    if (args && hal::cmdline_has(args, "pine.audio=1"))
        g_audio_status = pine::audio::enable(timer_now, timer_freq() / 1000u);
    bool mali = false;
    if (args && hal::cmdline_has(args, "pine.mali=1")) {
        fdt.walk([&](const hal::fdt::Node& node) {
            if (node.is_okay() && node.has_compatible("allwinner,sun50i-a64-mali") &&
                node.has_compatible("arm,mali-400")) mali = true;
        });
        if (mali && !pine::enable_mali_clock(timer_now, timer_freq() / 1000u))
            mali = false, g_mali_clock_failed = true;
    }
    g_platform.discover(fdt, fel, g_audio_status == pine::audio::Status::ready, mali);
    g_platform.enable();
#endif
    asm volatile("msr mdscr_el1, xzr; msr vbar_el1, %0; isb" : : "r"(reinterpret_cast<uint64_t>(&hal_vectors)));
    if (have_dtb) {
        g_psci.init(fdt, g_mem, g_ram_end);
        if (g_psci.available()) init_cpu_records(fdt);
    }
    (void)g_gic.init_cpu(g_cpu[0].gic, kLocalIrqs);
    g_gic.init_distributor(g_cpu[0].gic);

    asm volatile("msr cntkctl_el1, %0; isb" : : "r"(2ULL)); // EL0VCTEN: allow EL0 reads of cntvct_el0

    const uint32_t mod_count = hal::fill_boot_modules(g_boot_modules);

    const hal::HalOps ops{
        .console_putc = console_putc,
        .console_write = console_write,
#ifdef KRNL_PINE_A64_PLUS
        .console_write_screen = screen_write,
        .console_release_screen = [] { g_screen.pixels = nullptr; },
#else
        .console_write_screen = nullptr,
#endif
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
        .reboot = kPine || g_psci.available() ? reboot : nullptr,
        .fast_reboot = fast_reboot,
        .reboot_poll = reboot_poll,
        .aspace_query_page = aspace_query_page,
        .rtc_unix_secs = kPine ? nullptr : +[]() -> uint64_t {
            return mmio_read32(kDirectBase + 0x09010000);
        },
        .wait_for_interrupt = wait_for_interrupt,
        .idle_state = idle_state,
        .idle_enter = idle_enter,
        .cpu_topology = cpu_topology,
#ifdef KRNL_PINE_A64_PLUS
        .boot_report = boot_report,
#endif
    };

    const hal::PhysAddr blk_phys = probe_virtio_mmio(2), net_phys = probe_virtio_mmio(1);
    const uint32_t blk_irq = blk_phys ? static_cast<uint32_t>(48 + ((blk_phys - 0x0a000000ULL) / 0x200ULL)) : 0;
    const uint32_t net_irq = net_phys ? static_cast<uint32_t>(48 + ((net_phys - 0x0a000000ULL) / 0x200ULL)) : 0;

    const hal::BootInfo boot{
        .abi_version = hal::kAbiVersion,
        .word_bits = static_cast<uint32_t>(sizeof(hal::Word) * 8),
        .boot_cpu_id = 0,
        .page_size = 4096,
        .platform_blob = static_cast<hal::PhysAddr>(dtb_addr),
        .timer_freq_hz = timer_freq(),
        .counter_retry_mask = kCounterRetryMask,
        .user_vbase = kUserVirtBase,
        .user_vsize = kUserVirtSize,
        .mem_regions = g_mem.begin(),
        .mem_region_count = g_mem.count(),
        .modules = g_boot_modules,
        .module_count = mod_count,
        .cpu_count = g_cpu.count(),
#ifdef KRNL_PINE_A64_PLUS
        .console_kind = g_dw_apb_uart ? abi::kConsoleDwApbMmio : abi::kConsolePl011Mmio,
#else
        .console_kind = abi::kConsolePl011Mmio,
#endif
        .console_io_port = 0,
        .console_irq = g_uart_irq,
        .reserved_pad = 0,
        .console_phys = g_uart_base - kDirectBase,
        .blk_mmio_phys = blk_phys,
        .net_mmio_phys = net_phys,
        .blk_io_port = 0,
        .net_io_port = 0,
        .blk_irq = blk_irq,
        .net_irq = net_irq,
        .arch_name = "aarch64",
        .platform_name = kPine ? "pine-a64-plus" : "qemu-virt",
#ifdef KRNL_PINE_A64_PLUS
        .fb_phys = graphical ? g_screen.phys : 0,
        // This DRAM range was removed from the allocator before map_ram.
        // The A64 GPU reaches it at the CPU physical address.
        .fb_dma = graphical && (mali || spares) ? g_screen.phys : 0,
        .fb_spares = spares,
        .fb_spare_bytes = span,
        .fb_width = g_screen.width,
        .fb_height = g_screen.height,
        .fb_pitch = g_screen.stride * 4u,
        .fb_bpp = 32,
#endif
        .dev_vbase = kDevVirtBase,
        .dev_vsize = kDevVirtSize,
        .phys_map_base = kDirectBase,
        .cmdline = hal::fdt::bootargs(phys_ptr(dtb_addr)),
#ifdef KRNL_PINE_A64_PLUS
        .platform_devices = g_platform.devices,
        .platform_device_count = g_platform.count,
        .console_flags = g_screen.phys && !graphical ? abi::kConsoleScreenKeyboard : 0u,
        .dma_limit = g_dma_end,
#endif
    };

    kern_main(ops, boot);
}
