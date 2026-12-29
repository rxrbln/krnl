// DEC Alpha (EV56/EV6, Typhoon/Tsunami & 21174 Pyxis/164LX, OSF/1 PALcode, 8 KiB 3-level MMU) HAL
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "hal/hal.h"
#include "abi/fmt.h"
#include "abi/ring.h"
#include "hw/uart16550.h"
#include "hwrpb.h"
#include "../../common/aspace_registry.h"
#include "../../common/boot_mods.h"
#include "../../common/rtc.h"
#include "../../common/usercopy.h"

extern "C" {
extern char _kernel_end[];
extern char _stack_top[];
extern char alpha_entInt[], alpha_trap_return[]; // trap.S: between them the registers of the interrupted code are saved

struct TrapFrame64 {
    uint64_t r[31];       // $0..$30 (r[29]=gp, r[30]=usp)
    uint64_t ps;          // bit 3: 0=kernel, 8=user; bits 2:0: IPL
    uint64_t pc;
    uint64_t unique;      // TLS register (rdunique/wrunique)
    uint64_t trap_kind;   // 0=int, 1=arith, 2=mm, 3=if, 4=una, 5=sys
    uint64_t arg0;        // PAL entry $16
    uint64_t arg1;        // PAL entry $17
    uint64_t arg2;        // PAL entry $18
};
static_assert(sizeof(TrapFrame64) == 304);
static_assert(sizeof(TrapFrame64) <= sizeof(hal::TaskContext::storage));

[[noreturn]] void hal_enter_user_mode_asm(const TrapFrame64* frame);
void alpha_fpu_save(void* dst);
void alpha_fpu_load(const void* src);
}

namespace {

constexpr uint64_t kKsegBase      = 0xFFFFFC0000000000ULL;
constexpr uint64_t kPageSize      = 8192ULL;
constexpr uint64_t kPageShift     = 13u;
constexpr uint64_t kUserVirtBase  = 0x0000001000000000ULL; // 64 GiB
constexpr size_t   kUserVirtSize  = 0x0000000100000000ULL; // 4 GiB

// Typhoon / Tsunami (21272: Clipper, DP264, DS10/DS20, XP1000) physical MMIO bases (43-bit PA)
constexpr uint64_t kTyphoonPciMemBase  = 0x0000080000000000ULL;
constexpr uint64_t kTyphoonPchip0Base  = 0x0000080180000000ULL;
constexpr uint64_t kTyphoonCchip0Base  = 0x00000801A0000000ULL;
constexpr uint64_t kTyphoonPciIoBase   = 0x00000801FC000000ULL;
constexpr uint64_t kTyphoonPciCfg0Base = 0x00000801FE000000ULL;
constexpr uint64_t kTyphoonPciCfg1Base = 0x00000801FF000000ULL;

// 21174 Pyxis / CIA (AlphaPC 164LX / 164SX, EV56 BWX) physical MMIO bases (40-bit PA)
constexpr uint64_t kPyxisCsrBase       = 0x0000008740000000ULL;
constexpr uint64_t kPyxisIocBase       = 0x0000008760000000ULL;
constexpr uint64_t kPyxisIntBase       = 0x00000087A0000000ULL;
constexpr uint64_t kPyxisPciMemBase    = 0x0000008800000000ULL;
constexpr uint64_t kPyxisPciIoBase     = 0x0000008900000000ULL;
constexpr uint64_t kPyxisPciCfg0Base   = 0x0000008A00000000ULL;
constexpr uint64_t kPyxisPciCfg1Base   = 0x0000008B00000000ULL;

// Pyxis interrupt CSR offsets (relative to kPyxisIntBase)
constexpr uint64_t kPyxisIntReq        = 0x000ULL;
constexpr uint64_t kPyxisIntMask       = 0x040ULL;
constexpr uint32_t kPyxisSioBit        = 7u; // Intel 82378ZB SIO (dual 8259A PICs)

// Linux/Alpha ZERO_PGE command line physical address (set by QEMU palcode-clipper / aboot)
constexpr uint64_t kZeroPgePa     = 0x000000000030A000ULL;

// Alpha OSF/1 PTE bits (8 KiB pages, 3-level table)
constexpr uint64_t kPteV          = 1ULL << 0;  // Valid
constexpr uint64_t kPteFor        = 1ULL << 1;  // Fault on read
constexpr uint64_t kPteFow        = 1ULL << 2;  // Fault on write
constexpr uint64_t kPteFoe        = 1ULL << 3;  // Fault on execute
constexpr uint64_t kPteKre        = 1ULL << 8;  // Kernel read enable
constexpr uint64_t kPteUre        = 1ULL << 9;  // User read enable
constexpr uint64_t kPteKwe        = 1ULL << 12; // Kernel write enable
constexpr uint64_t kPteUwe        = 1ULL << 13; // User write enable

constexpr uint64_t kTimerFreqHz   = 1'000'000ULL; // 1 MHz microsecond ticks

inline void alpha_mb() { asm volatile("mb" ::: "memory"); }

// Portable trailing-zero count (avoids EV67 cttz / libgcc __ctzdi2 on EV56).
inline uint32_t ctz64(uint64_t v) {
    uint32_t n = 0;
    while (n < 64u && (v & 1ULL) == 0ULL) {
        v >>= 1;
        ++n;
    }
    return n;
}

inline uintptr_t phys_to_virt(uint64_t pa) {
    // EV6 43-bit KSEG folds PA[43] into VA[40] (0xFFFFFD0000000000 for I/O).
    // EV56 40-bit physical addresses have PA[43]==0 and map directly at kKsegBase | pa.
    if (pa & (1ULL << 43)) {
        return static_cast<uintptr_t>(0xFFFFFD0000000000ULL | (pa & 0x000000FFFFFFFFFFULL));
    }
    return static_cast<uintptr_t>(kKsegBase | pa);
}

inline uint64_t virt_to_phys(uintptr_t va) {
    return static_cast<uint64_t>(va) & ~kKsegBase;
}

inline uint8_t mmio_r8(uint64_t pa) {
    return *reinterpret_cast<const volatile uint8_t*>(phys_to_virt(pa));
}
inline void mmio_w8(uint64_t pa, uint8_t v) {
    *reinterpret_cast<volatile uint8_t*>(phys_to_virt(pa)) = v;
}
inline uint32_t mmio_r32(uint64_t pa) {
    return *reinterpret_cast<const volatile uint32_t*>(phys_to_virt(pa));
}
inline void mmio_w32(uint64_t pa, uint32_t v) {
    *reinterpret_cast<volatile uint32_t*>(phys_to_virt(pa)) = v;
}
inline uint64_t mmio_r64(uint64_t pa) {
    return *reinterpret_cast<const volatile uint64_t*>(phys_to_virt(pa));
}
inline void mmio_w64(uint64_t pa, uint64_t v) {
    *reinterpret_cast<volatile uint64_t*>(phys_to_virt(pa)) = v;
}

// OSF/1 PALcode Process Control Block (must be 8-byte aligned in physical memory).
struct alignas(64) OsfPcb {
    uint64_t ksp;
    uint64_t usp;
    uint64_t ptbr;
    uint32_t pcc;
    uint32_t asn;
    uint64_t unique;
    uint64_t flags; // bit 0 = FEN (Floating-Point Enable)
    uint64_t res1;
    uint64_t res2;
};

// The OSF/1 PALcode calls may change these besides $16 (and $0, which some return a value in).
#define PAL_SCRATCH "$1", "$22", "$23", "$24", "$25", "memory"

inline void pal_swpctx_keep_sp(OsfPcb* pcb) {
    uint64_t sp = 0;
    asm volatile("mov $sp, %0" : "=r"(sp));
    pcb->ksp = sp;
    register uint64_t a0 asm("$16") = virt_to_phys(reinterpret_cast<uintptr_t>(pcb));
    asm volatile("call_pal 0x30" : "+r"(a0) : : "$0", PAL_SCRATCH);
}

inline void pal_tbi(int64_t op, uint64_t va = 0) {
    register int64_t a0 asm("$16") = op;
    register uint64_t a1 asm("$17") = va;
    asm volatile("call_pal 0x33" : "+r"(a0), "+r"(a1) : : PAL_SCRATCH);
}

inline uint64_t pal_swpipl(uint64_t ipl) {
    register uint64_t a0 asm("$16") = ipl;
    register uint64_t v0 asm("$0");
    asm volatile("call_pal 0x35" : "=r"(v0), "+r"(a0) : : PAL_SCRATCH);
    return v0;
}

inline void pal_imb() {
    asm volatile("call_pal 0x86" ::: "memory");
}

inline void pal_wrfen(uint64_t enable) {
    register uint64_t a0 asm("$16") = enable;
    asm volatile("call_pal 0x2b" : "+r"(a0) : : PAL_SCRATCH);
}

inline void pal_wtint() {
    register uint64_t a0 asm("$16") = 0;
    asm volatile("call_pal 0x3e" : "+r"(a0) : : "$0", PAL_SCRATCH);
}

struct AspaceRec {
    uint64_t l1_pa = 0;
    OsfPcb   pcb{};
};

hal::AspaceRegistry<AspaceRec> g_aspaces;
hal::MemRegion  g_mem_regions[16];
uint32_t        g_mem_region_count = 0;
hal::BootModule g_boot_modules[hal::kMaxBootModules];
char            g_cmdline[256];

alignas(8192) uint64_t g_kern_l1[1024];
OsfPcb g_kern_pcb{};

alpha::Chipset g_chipset      = alpha::Chipset::kTyphoon;
uint64_t       g_pci_mem_base = kTyphoonPciMemBase;
uint64_t       g_pci_io_base  = kTyphoonPciIoBase;
uint64_t       g_pci_cfg0_base = kTyphoonPciCfg0Base;
uint64_t       g_pci_cfg1_base = kTyphoonPciCfg1Base;
uint64_t       g_clock_hz     = 1024ULL;

const hal::KernelCallbacks* g_callbacks = nullptr;
TrapFrame64*  g_current_task = nullptr;
hal::TaskContext* g_current_ctx = nullptr; // whose floating-point registers are loaded
hal::AspaceId g_current_aspace = 0;
uint64_t      g_clock_irqs = 0;
uint64_t      g_next_tick_us = 0;
uint64_t      g_cchip_irq_mask = 0;
uint64_t      g_pyxis_irq_mask = 0;
uint16_t      g_sio_pic_mask = 0xFFFFu;

inline uint64_t com1_base() { return g_pci_io_base + hw::kCom1; }
inline uint64_t rtc_base()  { return g_pci_io_base + 0x070ULL; }

void init_uart() {
    const uint64_t base = com1_base();
    mmio_w8(base + hw::kUartIer, 0);
    mmio_w8(base + hw::kUartLcr, hw::kUartLcrDlab);
    mmio_w8(base + hw::kUartDll, 1); // 115200 baud
    mmio_w8(base + hw::kUartDlm, 0);
    mmio_w8(base + hw::kUartLcr, hw::kUartLcr8);
    mmio_w8(base + hw::kUartFcr, hw::kUartFcrStart);
    mmio_w8(base + hw::kUartMcr, hw::kUartMcrStart);
}

void console_putc(char c) {
    const uint64_t base = com1_base();
    for (uint32_t i = 0; i < 100000u; ++i) {
        if ((mmio_r8(base + hw::kUartLsr) & hw::kUartLsrThre) != 0) break;
    }
    mmio_w8(base + 0, static_cast<uint8_t>(c));
}

void console_write(const char* s, size_t len) {
    for (size_t i = 0; i < len; ++i) {
        if (s[i] == '\n') console_putc('\r');
        console_putc(s[i]);
    }
}

uint64_t timer_now() {
    return (g_clock_irqs * 1'000'000ULL) / g_clock_hz;
}

void timer_set_next(uint64_t deadline_ticks) { g_next_tick_us = deadline_ticks; }

void init_rtc_clock() {
    // Program MC146818 RTC for 1024 Hz periodic clock interrupts (entInt arg0=1).
    const uint64_t rtc = rtc_base();
    mmio_w8(rtc + 0, 0x0A);
    mmio_w8(rtc + 1, 0x26); // 32.768 kHz base, 1024 Hz rate
    mmio_w8(rtc + 0, 0x0B);
    const uint8_t regb = mmio_r8(rtc + 1);
    mmio_w8(rtc + 0, 0x0B);
    mmio_w8(rtc + 1, static_cast<uint8_t>(regb | 0x40u)); // PIE = 1
    mmio_w8(rtc + 0, 0x0C);
    (void)mmio_r8(rtc + 1); // Clear pending IRQ
}

uint64_t rtc_read_epoch() {
    const uint64_t rtc = rtc_base();
    auto cmos_rd = [&](uint8_t reg) -> uint8_t {
        mmio_w8(rtc + 0, reg);
        return mmio_r8(rtc + 1);
    };
    for (uint32_t i = 0; i < 10000u; ++i) {
        if ((cmos_rd(0x0A) & 0x80u) == 0) break;
    }
    const uint8_t sec  = cmos_rd(0x00);
    const uint8_t min  = cmos_rd(0x02);
    const uint8_t hour = cmos_rd(0x04);
    const uint8_t day  = cmos_rd(0x07);
    const uint8_t mon  = cmos_rd(0x08);
    const uint8_t yr   = cmos_rd(0x09);
    const uint8_t regb = cmos_rd(0x0B);
    auto cvt = [&](uint8_t v) -> uint32_t { return (regb & 0x04u) ? v : hal::bcd_to_bin(v); };
    const uint32_t y = cvt(yr);
    const uint32_t year = (y >= 70u ? 1900u : 2000u) + y;
    return hal::civil_to_unix(year, cvt(mon), cvt(day), cvt(hour), cvt(min), cvt(sec));
}

void register_callbacks(const hal::KernelCallbacks* cb) {
    g_callbacks = cb;
    g_aspaces.init(cb, phys_to_virt, 255u);
}

void sio_pic_sync_mask() {
    mmio_w8(g_pci_io_base + 0x021ULL, static_cast<uint8_t>(g_sio_pic_mask & 0xFFu));
    mmio_w8(g_pci_io_base + 0x0A1ULL, static_cast<uint8_t>((g_sio_pic_mask >> 8) & 0xFFu));
    alpha_mb();
}

void sio_pic_eoi(uint32_t irq) {
    if (irq >= 8u) mmio_w8(g_pci_io_base + 0x0A0ULL, 0x20u);
    mmio_w8(g_pci_io_base + 0x020ULL, 0x20u);
    alpha_mb();
}

void pyxis_sync_mask() {
    mmio_w64(kPyxisIntBase + kPyxisIntMask, g_pyxis_irq_mask);
    alpha_mb();
    (void)mmio_r64(kPyxisIntBase + kPyxisIntMask);
}

bool irq_enable(hal::IrqId irq) {
    if (irq >= 64u) return false;
    if (g_chipset == alpha::Chipset::kPyxis) {
        if (irq < 16u) {
            // ISA IRQ via 82378ZB SIO dual 8259A PICs, routed through Pyxis bit 7.
            g_sio_pic_mask &= static_cast<uint16_t>(~(1u << irq));
            if (irq >= 8u) g_sio_pic_mask &= static_cast<uint16_t>(~(1u << 2)); // cascade
            sio_pic_sync_mask();
            g_pyxis_irq_mask |= (1ULL << kPyxisSioBit);
            pyxis_sync_mask();
            return true;
        }
        const uint32_t bit = irq - 16u;
        if (bit >= 48u) return false;
        g_pyxis_irq_mask |= (1ULL << bit);
        pyxis_sync_mask();
        return true;
    }
    g_cchip_irq_mask |= (1ULL << irq);
    mmio_w64(kTyphoonCchip0Base + 0x200ULL, g_cchip_irq_mask); // Cchip DIM0
    alpha_mb();
    return true;
}

hal::AspaceId aspace_create() {
    if (!g_callbacks || !g_callbacks->alloc_pt_page) return hal::kInvalidAspace;
    const hal::AspaceId id = g_aspaces.alloc();
    if (id == hal::kInvalidAspace) return hal::kInvalidAspace;
    const hal::PhysAddr l1_pa = g_callbacks->alloc_pt_page();
    if (!l1_pa) {
        g_aspaces.release(id);
        return hal::kInvalidAspace;
    }
    auto* l1 = reinterpret_cast<uint64_t*>(phys_to_virt(l1_pa));
    for (size_t i = 0; i < 1024u; ++i) l1[i] = 0;
    AspaceRec* rec = g_aspaces.get(id);
    rec->l1_pa = l1_pa;
    rec->pcb = OsfPcb{};
    rec->pcb.ksp = reinterpret_cast<uint64_t>(_stack_top);
    rec->pcb.ptbr = l1_pa >> kPageShift;
    rec->pcb.asn = 0;
    rec->pcb.flags = 1ULL; // FEN=1
    return id;
}

void aspace_switch(hal::AspaceId id) {
    if (g_current_aspace == id) return;
    g_current_aspace = id;
    if (id == 0) {
        pal_swpctx_keep_sp(&g_kern_pcb);
    } else if (AspaceRec* rec = g_aspaces.get(id)) {
        pal_swpctx_keep_sp(&rec->pcb);
    }
    pal_tbi(-2, 0); // Flush entire TB (no ASN reuse hazards)
}

void aspace_destroy(hal::AspaceId id) {
    AspaceRec* rec = g_aspaces.get(id);
    if (!rec) return;
    if (g_current_aspace == id) aspace_switch(0);
    if (rec->l1_pa && g_callbacks && g_callbacks->free_pt_page) {
        auto* l1 = reinterpret_cast<uint64_t*>(phys_to_virt(rec->l1_pa));
        for (size_t i1 = 0; i1 < 512u; ++i1) {
            if ((l1[i1] & kPteV) == 0) continue;
            const uint64_t l2_pa = (l1[i1] >> 32) << kPageShift;
            auto* l2 = reinterpret_cast<uint64_t*>(phys_to_virt(l2_pa));
            for (size_t i2 = 0; i2 < 1024u; ++i2) {
                if ((l2[i2] & kPteV) == 0) continue;
                const uint64_t l3_pa = (l2[i2] >> 32) << kPageShift;
                g_callbacks->free_pt_page(l3_pa);
            }
            g_callbacks->free_pt_page(l2_pa);
        }
        g_callbacks->free_pt_page(rec->l1_pa);
    }
    rec->l1_pa = 0;
    g_aspaces.release(id);
}

bool aspace_map_page(hal::AspaceId id, hal::VirtAddr va, hal::PhysAddr pa, uint32_t flags) {
    AspaceRec* rec = g_aspaces.get(id);
    if (!rec || !rec->l1_pa || !g_callbacks || !g_callbacks->alloc_pt_page) return false;
    const uint64_t v = static_cast<uint64_t>(va);
    if (v < kUserVirtBase || v >= kUserVirtBase + kUserVirtSize) return false;

    const size_t i1 = (v >> 33) & 0x3FFu;
    const size_t i2 = (v >> 23) & 0x3FFu;
    const size_t i3 = (v >> 13) & 0x3FFu;

    auto* l1 = reinterpret_cast<uint64_t*>(phys_to_virt(rec->l1_pa));
    if ((l1[i1] & kPteV) == 0) {
        if (flags == 0u) return true;
        const hal::PhysAddr l2p = g_callbacks->alloc_pt_page();
        if (!l2p) return false;
        auto* l2z = reinterpret_cast<uint64_t*>(phys_to_virt(l2p));
        for (size_t k = 0; k < 1024u; ++k) l2z[k] = 0;
        l1[i1] = ((l2p >> kPageShift) << 32) | kPteV | kPteKre | kPteKwe;
    }
    auto* l2 = reinterpret_cast<uint64_t*>(phys_to_virt((l1[i1] >> 32) << kPageShift));
    if ((l2[i2] & kPteV) == 0) {
        if (flags == 0u) return true;
        const hal::PhysAddr l3p = g_callbacks->alloc_pt_page();
        if (!l3p) return false;
        auto* l3z = reinterpret_cast<uint64_t*>(phys_to_virt(l3p));
        for (size_t k = 0; k < 1024u; ++k) l3z[k] = 0;
        l2[i2] = ((l3p >> kPageShift) << 32) | kPteV | kPteKre | kPteKwe;
    }
    auto* l3 = reinterpret_cast<uint64_t*>(phys_to_virt((l2[i2] >> 32) << kPageShift));
    if (flags == 0u) {
        l3[i3] = 0;
    } else {
        uint64_t pte = ((static_cast<uint64_t>(pa) >> kPageShift) << 32) | kPteV | kPteKre | kPteUre;
        if (flags & hal::kMapWrite) pte |= kPteKwe | kPteUwe;
        if ((flags & hal::kMapExec) == 0) pte |= kPteFoe;
        l3[i3] = pte;
    }
    if (g_current_aspace == id) {
        pal_tbi(3, v & ~(kPageSize - 1u));
        if (flags & hal::kMapExec) pal_imb();
    }
    return true;
}

bool aspace_query_page(hal::AspaceId id, hal::VirtAddr va, hal::PhysAddr* out_pa, uint32_t* out_flags) {
    AspaceRec* rec = g_aspaces.get(id);
    if (!rec || !rec->l1_pa) return false;
    const uint64_t v = static_cast<uint64_t>(va);
    auto* l1 = reinterpret_cast<const uint64_t*>(phys_to_virt(rec->l1_pa));
    const uint64_t e1 = l1[(v >> 33) & 0x3FFu];
    if ((e1 & kPteV) == 0) return false;
    auto* l2 = reinterpret_cast<const uint64_t*>(phys_to_virt((e1 >> 32) << kPageShift));
    const uint64_t e2 = l2[(v >> 23) & 0x3FFu];
    if ((e2 & kPteV) == 0) return false;
    auto* l3 = reinterpret_cast<const uint64_t*>(phys_to_virt((e2 >> 32) << kPageShift));
    const uint64_t pte = l3[(v >> 13) & 0x3FFu];
    if ((pte & kPteV) == 0) return false;
    if (out_pa) *out_pa = static_cast<hal::PhysAddr>((pte >> 32) << kPageShift);
    if (out_flags) {
        uint32_t fl = hal::kMapRead;
        if (pte & kPteUwe) fl |= hal::kMapWrite;
        if ((pte & kPteFoe) == 0) fl |= hal::kMapExec;
        *out_flags = fl;
    }
    return true;
}

void phys_write(hal::PhysAddr dst, const void* src, size_t len) { hal::phys_write_bytes(dst, src, len, phys_to_virt); }
void phys_zero(hal::PhysAddr dst, size_t len) { hal::phys_zero_bytes(dst, len, phys_to_virt); }

void icache_sync(hal::PhysAddr, size_t) {
    pal_imb();
}

bool translate_user(hal::VirtAddr va, bool write, hal::PhysAddr* out_pa) {
    hal::PhysAddr pa = 0;
    uint32_t fl = 0;
    if (!aspace_query_page(g_current_aspace, va, &pa, &fl)) return false;
    if (write && (fl & hal::kMapWrite) == 0) return false;
    *out_pa = pa;
    return true;
}

bool copy_from_user(void* dst, hal::VirtAddr src, size_t len) {
    return hal::user_range_valid(src, len, kUserVirtBase, kUserVirtSize) &&
           hal::copy_from_user_pages<kPageSize>(dst, src, len, translate_user, phys_to_virt);
}

bool copy_to_user(hal::VirtAddr dst, const void* src, size_t len) {
    return hal::user_range_valid(dst, len, kUserVirtBase, kUserVirtSize) &&
           hal::copy_to_user_pages<kPageSize>(dst, src, len, translate_user, phys_to_virt);
}

void task_init_context(hal::TaskContext* ctx, hal::VirtAddr entry, hal::VirtAddr user_sp, hal::Word arg0) {
    auto* f = reinterpret_cast<TrapFrame64*>(ctx->storage);
    for (size_t i = 0; i < sizeof(*f); ++i) reinterpret_cast<uint8_t*>(f)[i] = 0;
    for (size_t i = 0; i < sizeof(ctx->fpu); ++i) ctx->fpu[i] = 0;
    f->ps    = 8ULL; // User mode (bit 3 = 1), IPL = 0
    f->pc    = static_cast<uint64_t>(entry);
    f->r[27] = static_cast<uint64_t>(entry); // Alpha ABI: $pv ($27) = procedure entry address
    f->r[16] = static_cast<uint64_t>(arg0);  // $a0 ($16) = arg0
    f->r[30] = static_cast<uint64_t>(user_sp & ~15ULL); // $sp ($30) = 16-byte aligned user SP
    reinterpret_cast<uint64_t*>(ctx->fpu)[31] = 2ULL << 58; // FPCR: round to nearest
    ctx->fpu_valid = 1;
    ctx->step = false;
    ctx->tls = 0;
}

hal::Word ctx_get_retval(const hal::TaskContext* ctx) {
    return reinterpret_cast<const TrapFrame64*>(ctx->storage)->r[0];
}

void ctx_set_retval(hal::TaskContext* ctx, hal::Word value) {
    reinterpret_cast<TrapFrame64*>(ctx->storage)->r[0] = static_cast<uint64_t>(value);
}

void ctx_set_tls(hal::TaskContext* ctx, hal::Word tp) {
    ctx->tls = tp;
    reinterpret_cast<TrapFrame64*>(ctx->storage)->unique = static_cast<uint64_t>(tp);
}

hal::Word ctx_get_tls(const hal::TaskContext* ctx) {
    return reinterpret_cast<const TrapFrame64*>(ctx->storage)->unique;
}

void ctx_store(hal::TaskContext* ctx) {
    if (ctx && ctx == g_current_ctx) alpha_fpu_save(ctx->fpu);
}

void ctx_load(const hal::TaskContext* ctx) {
    if (ctx && ctx == g_current_ctx) alpha_fpu_load(ctx->fpu);
}

constexpr hal::RegDesc kRegs[] = {
    {"pc",  offsetof(TrapFrame64, pc),    8, hal::RegRole::kPc},
    {"sp",  offsetof(TrapFrame64, r[30]), 8, hal::RegRole::kSp},
    {"ra",  offsetof(TrapFrame64, r[26]), 8, hal::RegRole::kRa},
    {"gp",  offsetof(TrapFrame64, r[29]), 8, hal::RegRole::kGp},
    {"pv",  offsetof(TrapFrame64, r[27]), 8, hal::RegRole::kGp},
    {"v0",  offsetof(TrapFrame64, r[0]),  8, hal::RegRole::kGp},
    {"a0",  offsetof(TrapFrame64, r[16]), 8, hal::RegRole::kGp},
    {"a1",  offsetof(TrapFrame64, r[17]), 8, hal::RegRole::kGp},
    {"a2",  offsetof(TrapFrame64, r[18]), 8, hal::RegRole::kGp},
    {"t0",  offsetof(TrapFrame64, r[1]),  8, hal::RegRole::kGp},
    {"t1",  offsetof(TrapFrame64, r[2]),  8, hal::RegRole::kGp},
    {"t2",  offsetof(TrapFrame64, r[3]),  8, hal::RegRole::kGp},
    {"t3",  offsetof(TrapFrame64, r[4]),  8, hal::RegRole::kGp},
    {"t4",  offsetof(TrapFrame64, r[5]),  8, hal::RegRole::kGp},
    {"t5",  offsetof(TrapFrame64, r[6]),  8, hal::RegRole::kGp},
    {"t6",  offsetof(TrapFrame64, r[7]),  8, hal::RegRole::kGp},
    {"t7",  offsetof(TrapFrame64, r[8]),  8, hal::RegRole::kGp},
    {"s0",  offsetof(TrapFrame64, r[9]),  8, hal::RegRole::kGp},
    {"s1",  offsetof(TrapFrame64, r[10]), 8, hal::RegRole::kGp},
    {"s2",  offsetof(TrapFrame64, r[11]), 8, hal::RegRole::kGp},
    {"s3",  offsetof(TrapFrame64, r[12]), 8, hal::RegRole::kGp},
    {"s4",  offsetof(TrapFrame64, r[13]), 8, hal::RegRole::kGp},
    {"s5",  offsetof(TrapFrame64, r[14]), 8, hal::RegRole::kGp},
    {"fp",  offsetof(TrapFrame64, r[15]), 8, hal::RegRole::kGp},
    {"a3",  offsetof(TrapFrame64, r[19]), 8, hal::RegRole::kGp},
    {"a4",  offsetof(TrapFrame64, r[20]), 8, hal::RegRole::kGp},
    {"a5",  offsetof(TrapFrame64, r[21]), 8, hal::RegRole::kGp},
    {"t8",  offsetof(TrapFrame64, r[22]), 8, hal::RegRole::kGp},
    {"t9",  offsetof(TrapFrame64, r[23]), 8, hal::RegRole::kGp},
    {"t10", offsetof(TrapFrame64, r[24]), 8, hal::RegRole::kGp},
    {"t11", offsetof(TrapFrame64, r[25]), 8, hal::RegRole::kGp},
    {"at",  offsetof(TrapFrame64, r[28]), 8, hal::RegRole::kGp},
    {"ps",  offsetof(TrapFrame64, ps),    8, hal::RegRole::kStatus, 0ULL},
};

bool ctx_reg(const hal::TaskContext* ctx, uint32_t idx, hal::CtxReg& out) {
    return hal::ctx_reg_from_table(kRegs, sizeof(kRegs) / sizeof(kRegs[0]), ctx, idx, out);
}

bool ctx_set_reg(hal::TaskContext* ctx, uint32_t idx, hal::Word value) {
    return hal::ctx_set_reg_from_table(kRegs, sizeof(kRegs) / sizeof(kRegs[0]), ctx, idx, value);
}

void task_grant_io(hal::TaskContext*) {}
void task_set_current(hal::TaskContext* ctx, hal::AspaceId aspace) {
    const bool changed = g_current_ctx != ctx;
    if (changed) ctx_store(g_current_ctx);
    g_current_ctx = ctx;
    if (changed) ctx_load(ctx);
    g_current_task = ctx ? reinterpret_cast<TrapFrame64*>(ctx->storage) : nullptr;
    if (aspace != hal::kInvalidAspace) aspace_switch(aspace);
}

[[noreturn]] void task_run_current() {
    hal_enter_user_mode_asm(g_current_task);
}

// PCI Config Space: Type 0 (bus 0) and Type 1 (bus > 0), direct BWX-addressed.
uint64_t pci_cfg_addr(uint8_t bus, uint8_t slot, uint8_t func, uint16_t offset) {
    if (slot >= 32u || func >= 8u) return 0;
    if (bus == 0) {
        return g_pci_cfg0_base | (static_cast<uint64_t>(slot) << 11) |
               (static_cast<uint64_t>(func) << 8) | (offset & 0xFCu);
    }
    return g_pci_cfg1_base | (static_cast<uint64_t>(bus) << 16) |
           (static_cast<uint64_t>(slot) << 11) |
           (static_cast<uint64_t>(func) << 8) | (offset & 0xFCu);
}

uint32_t pci_read32(uint8_t bus, uint8_t slot, uint8_t func, uint16_t offset) {
    const uint64_t addr = pci_cfg_addr(bus, slot, func, offset);
    if (!addr) return 0xFFFFFFFFu;
    return mmio_r32(addr);
}

void pci_write32(uint8_t bus, uint8_t slot, uint8_t func, uint16_t offset, uint32_t val) {
    const uint64_t addr = pci_cfg_addr(bus, slot, func, offset);
    if (!addr) return;
    mmio_w32(addr, val);
}

hal::CpuId current_cpu_id() { return 0; }
const char* cpu_start(hal::CpuId, void (*)(hal::CpuId)) { return "unsupported"; }
void ipi_send(hal::CpuId) {}
void cpu_idle() { asm volatile("nop"); }

// An interrupt that came inside the entry of a trap, see hal_trap_dispatch()
TrapFrame64 g_held{};
bool g_holds = false;
void handle_trap(TrapFrame64* frame);
bool handle_held() {
    if (!g_holds) return false;
    g_holds = false;
    handle_trap(&g_held);
    return true;
}

void wait_for_interrupt() {
    if (handle_held()) return;
    const uint64_t prev = pal_swpipl(0);
    pal_wtint();
    (void)pal_swpipl(prev);
}

[[noreturn]] void halt() {
    (void)pal_swpipl(7);
    for (;;) asm volatile("call_pal 0x00" ::: "memory");
}

[[noreturn]] void shutdown() { halt(); }
[[noreturn]] void reboot() { halt(); }

void print_hex(uint64_t v) {
    static constexpr char hex[] = "0123456789abcdef";
    for (int s = 60; s >= 0; s -= 4) console_putc(hex[(v >> s) & 0xFu]);
}

void handle_trap(TrapFrame64* frame) {
    const bool from_user = (frame->ps & 8ULL) != 0;
    TrapFrame64* caller = (from_user && g_current_task) ? g_current_task : nullptr;
    if (caller) *caller = *frame;

    // 5 = entSys (callsys 0x83)
    if (frame->trap_kind == 5ULL) {
        if (g_callbacks && g_callbacks->on_syscall) {
            const intptr_t res = g_callbacks->on_syscall(frame->r[0], frame->r[16], frame->r[17], frame->r[18]);
            if (caller && g_current_task == caller) caller->r[0] = static_cast<uint64_t>(res);
            else if (!caller) frame->r[0] = static_cast<uint64_t>(res);
        } else if (caller && g_current_task == caller) {
            caller->r[0] = static_cast<uint64_t>(-1);
        }
        if (from_user && g_current_task) *frame = *g_current_task;
        return;
    }

    // 0 = entInt (0=IPI, 1=clock, 2=mchk, 3=device, 4=perf)
    if (frame->trap_kind == 0ULL) {
        if (frame->arg0 == 1ULL) {
            const uint64_t rtc = rtc_base();
            mmio_w8(rtc + 0, 0x0C);
            (void)mmio_r8(rtc + 1); // Acknowledge MC146818 periodic IRQ
            ++g_clock_irqs;
            if (g_callbacks && g_callbacks->on_timer_tick && timer_now() >= g_next_tick_us) {
                g_callbacks->on_timer_tick();
            }
        } else if (frame->arg0 == 3ULL) {
            if (g_chipset == alpha::Chipset::kPyxis) {
                // AlphaPC 164LX / 21174 Pyxis + 82378ZB SIO interrupt dispatch.
                const uint64_t vec = frame->arg1;
                if (vec >= 0x800ULL && vec < 0x900ULL) {
                    const uint32_t irq = static_cast<uint32_t>((vec - 0x800ULL) >> 4);
                    if (irq < 16u) {
                        if (g_callbacks && g_callbacks->on_irq) g_callbacks->on_irq(irq);
                        sio_pic_eoi(irq);
                    }
                } else {
                    uint64_t pending = mmio_r64(kPyxisIntBase + kPyxisIntReq) & g_pyxis_irq_mask;
                    const uint64_t pci_pending = pending & ~(1ULL << kPyxisSioBit);
                    if (pci_pending) {
                        g_pyxis_irq_mask &= ~pci_pending;
                        pyxis_sync_mask();
                        mmio_w64(kPyxisIntBase + kPyxisIntReq, pci_pending);
                        alpha_mb();
                    }
                    uint64_t bits = pci_pending;
                    while (bits) {
                        const uint32_t bit = ctz64(bits);
                        bits &= bits - 1ULL;
                        if (g_callbacks && g_callbacks->on_irq) g_callbacks->on_irq(16u + bit);
                    }
                    if (!pci_pending && vec >= 0x900ULL) {
                        const uint32_t bit = static_cast<uint32_t>((vec - 0x900ULL) >> 4);
                        if (bit < 48u && bit != kPyxisSioBit) {
                            g_pyxis_irq_mask &= ~(1ULL << bit);
                            pyxis_sync_mask();
                            mmio_w64(kPyxisIntBase + kPyxisIntReq, 1ULL << bit);
                            alpha_mb();
                            if (g_callbacks && g_callbacks->on_irq) g_callbacks->on_irq(16u + bit);
                        }
                    }
                }
            } else {
                uint64_t pending = mmio_r64(kTyphoonCchip0Base + 0x280ULL) & g_cchip_irq_mask; // Cchip DIR0
                if (pending) {
                    g_cchip_irq_mask &= ~pending;
                    mmio_w64(kTyphoonCchip0Base + 0x200ULL, g_cchip_irq_mask); // Mask level-triggered PCI IRQs until re-enabled
                    alpha_mb();
                }
                while (pending) {
                    const uint32_t irq = ctz64(pending);
                    pending &= pending - 1ULL;
                    if (g_callbacks && g_callbacks->on_irq) g_callbacks->on_irq(irq);
                }
            }
        }
        if (from_user && g_current_task) *frame = *g_current_task;
        return;
    }

    if (!from_user) {
        console_write("[alpha] KERNEL TRAP kind=", 25);
        print_hex(frame->trap_kind);
        console_write(" pc=0x", 6);
        print_hex(frame->pc);
        console_write(" a0=0x", 6);
        print_hex(frame->arg0);
        console_write(" a1=0x", 6);
        print_hex(frame->arg1);
        console_putc('\n');
        halt();
    }

    // 3 = entIF, arg0 == 0 -> bpt (call_pal 0x80); the PC is behind it
    if (frame->trap_kind == 3ULL && frame->arg0 == 0ULL && caller && g_callbacks) {
        frame->pc = caller->pc -= 4u;
        if (g_callbacks->on_debug_trap(hal::DebugTrap::kBreakpoint)) {
            *frame = *g_current_task;
            return;
        }
    }

    if (g_callbacks && g_callbacks->on_user_fault) {
        const uint64_t fault_va = (frame->trap_kind == 2ULL || frame->trap_kind == 4ULL)
                                      ? frame->arg0
                                      : 0ULL;
        const uint64_t cause = (frame->trap_kind << 8) | (frame->arg1 & 0xFFu);
        g_callbacks->on_user_fault(cause, frame->pc, fault_va);
        if (g_current_task) {
            *frame = *g_current_task;
            return;
        }
    }
    halt();
}

} // namespace

extern "C" void hal_trap_dispatch(TrapFrame64* frame) {
    const bool from_user = (frame->ps & 8ULL) != 0;
    // The PALcode enters a trap of a program with interrupts enabled. One that comes before SAVE_TRAP masks them must
    // not switch tasks, the registers are not saved yet: it is handled at the end of that trap or when that waits.
    if (!from_user && frame->trap_kind == 0ULL && frame->arg0 != 2ULL &&
        frame->pc >= reinterpret_cast<uintptr_t>(alpha_entInt) && frame->pc < reinterpret_cast<uintptr_t>(alpha_trap_return)) {
        g_held = *frame;
        g_holds = true;
        frame->ps |= 7ULL; // IPL 7: no second one
        return;
    }
    handle_trap(frame);
    if (handle_held() && from_user && g_current_task) *frame = *g_current_task;
}

extern "C" [[noreturn]] void hal_main() {
    // Detect CPU, SRM HWRPB, and PCI chipset (Typhoon/Tsunami vs 21174 Pyxis on 164LX).
    const alpha::Hwrpb* hwrpb = alpha::find_hwrpb(kKsegBase);
    g_chipset = alpha::detect_chipset(hwrpb);
    g_clock_hz = alpha::clock_hz_from_hwrpb(hwrpb);
    const char* plat_name = alpha::platform_name(hwrpb, g_chipset);

    if (g_chipset == alpha::Chipset::kPyxis) {
        g_pci_mem_base  = kPyxisPciMemBase;
        g_pci_io_base   = kPyxisPciIoBase;
        g_pci_cfg0_base = kPyxisPciCfg0Base;
        g_pci_cfg1_base = kPyxisPciCfg1Base;
    } else {
        g_pci_mem_base  = kTyphoonPciMemBase;
        g_pci_io_base   = kTyphoonPciIoBase;
        g_pci_cfg0_base = kTyphoonPciCfg0Base;
        g_pci_cfg1_base = kTyphoonPciCfg1Base;
    }

    init_uart();
    {
        char line[128];
        const size_t n = abi::fmt_buf(line, "[alpha] cpu=%s platform=%s chipset=%s hwrpb=%u\n",
                                      alpha::cpu_model_name(), plat_name,
                                      g_chipset == alpha::Chipset::kPyxis ? "pyxis" : "typhoon",
                                      hwrpb ? 1u : 0u);
        console_write(line, n);
    }
    init_rtc_clock();
    pal_wrfen(1); // Enable floating-point unit

    // Initialize kernel PCB for swpctx(0).
    for (size_t i = 0; i < 1024u; ++i) g_kern_l1[i] = 0;
    g_kern_pcb.ksp = reinterpret_cast<uint64_t>(_stack_top);
    g_kern_pcb.ptbr = virt_to_phys(reinterpret_cast<uintptr_t>(g_kern_l1)) >> kPageShift;
    g_kern_pcb.flags = 1ULL;

    // Configure direct-mapped 2 GiB PCI DMA Window 0 [0x00000000..0x7FFFFFFF] -> RAM 0x0.
    if (g_chipset == alpha::Chipset::kPyxis) {
        // 21174 Pyxis IOC DMA windows: W_BASE0..3 = 0x400/0x500/0x600/0x700, W_MASK0 = 0x440, T_BASE0 = 0x480.
        mmio_w64(kPyxisIocBase + 0x400ULL, 0x00000001ULL); // W_BASE0: base=0, direct, enable
        mmio_w64(kPyxisIocBase + 0x440ULL, 0x7FF00000ULL); // W_MASK0: 2 GiB
        mmio_w64(kPyxisIocBase + 0x480ULL, 0x00000000ULL); // T_BASE0: 0
        mmio_w64(kPyxisIocBase + 0x500ULL, 0x00000000ULL); // Disable W_BASE1..3
        mmio_w64(kPyxisIocBase + 0x600ULL, 0x00000000ULL);
        mmio_w64(kPyxisIocBase + 0x700ULL, 0x00000000ULL);
        mmio_w64(kPyxisIocBase + 0x100ULL, 0x00000003ULL); // PYXIS_TBIA: invalidate SG TLB
        // Mask all Pyxis & SIO 8259A IRQs and clear latched requests.
        g_pyxis_irq_mask = 0;
        pyxis_sync_mask();
        mmio_w64(kPyxisIntBase + kPyxisIntReq, ~0ULL);
        alpha_mb();
        g_sio_pic_mask = 0xFFFFu;
        sio_pic_sync_mask();
    } else {
        // Typhoon Pchip CSR offsets: WSBA0..3 = 0x000..0x0C0, WSM0 = 0x100, TBA0 = 0x200.
        mmio_w64(kTyphoonPchip0Base + 0x000ULL, 0x00000001ULL); // WSBA0: base=0, direct, enable
        mmio_w64(kTyphoonPchip0Base + 0x100ULL, 0x7FF00000ULL); // WSM0: 2 GiB
        mmio_w64(kTyphoonPchip0Base + 0x200ULL, 0x00000000ULL); // TBA0: 0
        mmio_w64(kTyphoonPchip0Base + 0x040ULL, 0x00000000ULL); // Disable WSBA1..3
        mmio_w64(kTyphoonPchip0Base + 0x080ULL, 0x00000000ULL);
        mmio_w64(kTyphoonPchip0Base + 0x0C0ULL, 0x00000000ULL);
        alpha_mb();
    }

    // Capture kernel command line from Linux/aboot/QEMU ZERO_PGE (0x30A000).
    {
        const char* src = reinterpret_cast<const char*>(phys_to_virt(kZeroPgePa));
        size_t i = 0;
        while (i + 1u < sizeof(g_cmdline) && src[i] != '\0' && src[i] != '\n') {
            g_cmdline[i] = src[i];
            ++i;
        }
        g_cmdline[i] = '\0';
    }

    // Reserve RAM below _kernel_end (aligned up to 2 MiB); discover usable RAM from HWRPB MDDT.
    const uint64_t k_end_pa = (virt_to_phys(reinterpret_cast<uintptr_t>(_kernel_end)) + 0x1FFFFFULL) & ~0x1FFFFFULL;
    g_mem_region_count = alpha::collect_mem_regions(hwrpb, k_end_pa, g_mem_regions, 16u);
    if (g_mem_region_count == 0) {
        const uint64_t total_ram = 256ULL * 1024 * 1024;
        g_mem_regions[0] = hal::MemRegion{
            .base = k_end_pa,
            .size = (total_ram > k_end_pa) ? (total_ram - k_end_pa) : 0ULL,
            .kind = hal::kMemUsable,
            .reserved = 0,
        };
        g_mem_region_count = 1u;
    }

    const uint32_t mod_count = hal::fill_boot_modules(g_boot_modules);

    static const hal::HalOps ops{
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

    static const hal::BootInfo boot{
        .abi_version = hal::kAbiVersion,
        .word_bits = 64,
        .boot_cpu_id = 0,
        .page_size = kPageSize,
        .platform_blob = 0,
        .timer_freq_hz = kTimerFreqHz,
        .user_vbase = kUserVirtBase,
        .user_vsize = kUserVirtSize,
        .mem_regions = g_mem_regions,
        .mem_region_count = g_mem_region_count,
        .modules = g_boot_modules,
        .module_count = mod_count,
        .cpu_count = 1,
        .idle_ticks = true,
        .console_kind = abi::kConsole16550Mmio,
        .console_io_port = 0,
        .console_irq = 0, // polled COM1 on PCI0 I/O space
        .reserved_pad = 0,
        .console_phys = com1_base(),
        .blk_mmio_phys = 0,
        .net_mmio_phys = 0,
        .blk_io_port = 0,
        .net_io_port = 0,
        .blk_irq = 0,
        .net_irq = 0,
        .arch_name = "alpha",
        .platform_name = plat_name,
        .pci_io_phys = g_pci_io_base,
        .pci_mem_phys = g_pci_mem_base,
        .call_frame = 0,
        .phys_map_base = kKsegBase,
        .cmdline = g_cmdline[0] ? g_cmdline : nullptr,
    };

    kern_main(ops, boot);
    halt();
}
