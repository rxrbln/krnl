// PowerPC 32-bit CHRP HAL: Genesi Pegasos I/II (MV64361), IBM RS/6000 7043-150 (Grackle),
// IBM LongTrail (GG2), and IBM Python/CPC710 CHRP systems.
// Reuses René Rebe's CHRP early ISA I/O mapping, Matrox IRQ quirk, and MC146818 RTC logic.
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "hal/hal.h"
#include "abi/endian.h"
#include "abi/ring.h"
#include "hw/uart16550.h"
#include "../../common/aspace_registry.h"
#include "../../common/boot_mods.h"
#include "../../common/ieee1275.h"
#include "../../common/ppc_fpu.h"
#include "../../common/rtc.h"
#include "../../common/usercopy.h"
#include "../common/hashed_mmu.h"

extern "C" {
extern uint8_t _kernel_end[];
extern char _trap_stack_top[];
extern char hal_bootargs[];
extern char chrp_of_model[];
extern uint32_t chrp_of_mem_reg[4];
extern uint32_t chrp_of_tb_hz;
extern char chrp_of_pci_model[];
extern uint32_t chrp_of_pci_ranges[32];
extern uint32_t chrp_of_pci_ranges_len;

void hal_vec_dsi();
void hal_vec_isi();
void hal_vec_ext();
void hal_vec_prog();
void hal_vec_dec();
void hal_vec_sc();
void hal_vec_trace();
[[noreturn]] void hal_enter_user_mode_asm(uint32_t entry, uint32_t user_sp, uint32_t arg0, uint32_t srr1);
}

namespace {

enum class ChrpPciMode : uint8_t {
    kPegasos2Mv64361 = 0, // Marvell MV64361 Discovery II: PCI1 0xF1000CF8/CFC, AGP 0xF1000C78/C7C
    kGrackle         = 1, // Motorola Grackle (IBM RS/6000 7043-150 / B50): 0xFEC00000/0xFEE00000
    kPegasos1        = 2, // Mai Logic Articia S: 0xFEC00CF8/0xFEE00CFC
    kGg2             = 3, // IBM LongTrail Golden Gate II: direct config at 0xF8000000
    kPythonCpc710    = 4, // IBM Python/CPC710: 0xF8000/0xF8010 relative to bridge
};

constexpr uintptr_t kPhysMapBase    = 0xC0000000u; // IBAT0/DBAT0 direct map
constexpr uint32_t kDirectMap       = 256u * 1024u * 1024u;
constexpr uintptr_t kUserVirtBase   = 0x10000000u; // Segment 1 (SR1)
constexpr size_t    kDevAperture    = 32u * 1024u * 1024u;
constexpr size_t    kUserVirtSize   = 256u * 1024u * 1024u - kDevAperture;
constexpr uintptr_t kApertureEnd    = kUserVirtBase + kUserVirtSize + kDevAperture;

using hal::ppc::kKernVsidBase, hal::ppc::kMaxAspaces, hal::ppc::vsid_of;
constexpr uint32_t kPteValid        = 1u << 31;
constexpr uint32_t kPteSecond       = 1u << 6;
constexpr uint32_t kPtegWords       = 16u;

constexpr hal::IrqId kConsoleIrq    = 1u;

ChrpPciMode g_pci_mode = ChrpPciMode::kPegasos2Mv64361;
uint32_t    g_isa_io_base = 0xFE000000u; // CHRP primary PHB ISA I/O window (Pegasos2, 7043-150, Pegasos1)
uint32_t    g_pci_mem_base = 0x80000000u;
uint16_t    g_com_port = hw::kCom2;        // Pegasos II default COM2 (0x2F8); IBM 7043-150 COM1 (0x3F8)
uint8_t     g_pic_mask_master = 0xFFu;
uint8_t     g_pic_mask_slave = 0xFFu;
uint64_t    g_timebase_hz = 33'333'333ULL;
uint32_t    g_ram_size = 128u * 1024u * 1024u;
bool        g_has_altivec = false;
uint32_t*   g_htab = nullptr;
uint32_t    g_pteg_mask = 0;

struct AspaceRec {
    uint64_t blocks = 0;
    uint32_t ptes = 0;
};
hal::AspaceRegistry<AspaceRec> g_aspaces;
hal::MemRegion g_mem_regions[2];
hal::ppc::PageWindow g_window; // RAM from kDirectMap on

uint32_t low_ram() { return g_ram_size < kDirectMap ? g_ram_size : kDirectMap; }
hal::BootModule g_boot_modules[hal::kMaxBootModules];

inline uint8_t io_r8(uint32_t port) {
    const uint8_t v = *reinterpret_cast<const volatile uint8_t*>(g_isa_io_base + port);
    asm volatile("eieio" ::: "memory");
    return v;
}

inline void io_w8(uint32_t port, uint8_t v) {
    *reinterpret_cast<volatile uint8_t*>(g_isa_io_base + port) = v;
    asm volatile("eieio" ::: "memory");
}

inline uint32_t mmio_r32_le(uintptr_t addr) {
    const uint32_t v = *reinterpret_cast<const volatile uint32_t*>(addr);
    asm volatile("eieio" ::: "memory");
    return abi::le32_to_cpu(v);
}

inline void mmio_w32_le(uintptr_t addr, uint32_t v) {
    *reinterpret_cast<volatile uint32_t*>(addr) = abi::cpu_to_le32(v);
    asm volatile("eieio; sync" ::: "memory");
}

bool starts_with(const char* s, const char* prefix) {
    while (*prefix) {
        if (*s++ != *prefix++) return false;
    }
    return true;
}

// =========================================================================
// CHRP ISA 16550A Serial Console (mapped at g_isa_io_base + g_com_port)
// =========================================================================
void uart_init() {
    io_w8(g_com_port + hw::kUartIer, 0);
    io_w8(g_com_port + hw::kUartLcr, hw::kUartLcrDlab);
    io_w8(g_com_port + hw::kUartDll, 1); // 115200 baud
    io_w8(g_com_port + hw::kUartDlm, 0);
    io_w8(g_com_port + hw::kUartLcr, hw::kUartLcr8);
    io_w8(g_com_port + hw::kUartFcr, hw::kUartFcrStart);
    io_w8(g_com_port + hw::kUartMcr, hw::kUartMcrStart);
}

void console_putc(char c) {
    for (uint32_t i = 0; i < 100000u; ++i) {
        if ((io_r8(g_com_port + hw::kUartLsr) & hw::kUartLsrThre) != 0u) break;
    }
    io_w8(g_com_port, static_cast<uint8_t>(c));
}

void console_write(const char* s, size_t len) {
    for (size_t i = 0; i < len; ++i) {
        if (s[i] == '\n') console_putc('\r');
        console_putc(s[i]);
    }
}

// =========================================================================
// CHRP PCI Host Bridges (MV64361 Pegasos2, Grackle 7043-150, Pegasos1, GG2)
// =========================================================================
uint32_t pci_read32(uint8_t bus, uint8_t slot, uint8_t func, uint16_t offset) {
    if (slot >= 32u || func >= 8u || offset >= 0x100u) return 0xFFFFFFFFu;
    const uint32_t addr = 0x80000000u | (static_cast<uint32_t>(bus) << 16) |
                          (static_cast<uint32_t>(slot) << 11) | (static_cast<uint32_t>(func) << 8) |
                          (offset & 0xFCu);
    switch (g_pci_mode) {
    case ChrpPciMode::kPegasos2Mv64361: {
        // Marvell MV64361 PCI1 (main PCI: VT8231, ISA, VirtIO, NICs) at 0xF1000C78/0xF1000C7C.
        // (PCI0 / AGP is at 0xF1000CF8/0xF1000CFC.)
        mmio_w32_le(0xF1000C78u, addr);
        return mmio_r32_le(0xF1000C7Cu);
    }
    case ChrpPciMode::kGrackle: {
        // Motorola Grackle MPC106 (IBM RS/6000 7043-150 / B50): 0xFEC00000 / 0xFEE00000.
        mmio_w32_le(0xFEC00000u, addr);
        return mmio_r32_le(0xFEE00000u);
    }
    case ChrpPciMode::kPegasos1: {
        mmio_w32_le(0xFEC00CF8u, addr);
        return mmio_r32_le(0xFEE00CFCu);
    }
    case ChrpPciMode::kGg2: {
        if (bus > 7u) return 0xFFFFFFFFu;
        const uintptr_t p = 0xF8000000u + ((static_cast<uint32_t>(bus) << 16) |
                            (static_cast<uint32_t>(slot) << 11) | (static_cast<uint32_t>(func) << 8) |
                            (offset & 0xFCu));
        return mmio_r32_le(p);
    }
    case ChrpPciMode::kPythonCpc710: {
        mmio_w32_le(0xF80F8000u, addr);
        return mmio_r32_le(0xF80F8010u);
    }
    }
    return 0xFFFFFFFFu;
}

void pci_write32(uint8_t bus, uint8_t slot, uint8_t func, uint16_t offset, uint32_t val) {
    if (slot >= 32u || func >= 8u || offset >= 0x100u) return;
    const uint32_t addr = 0x80000000u | (static_cast<uint32_t>(bus) << 16) |
                          (static_cast<uint32_t>(slot) << 11) | (static_cast<uint32_t>(func) << 8) |
                          (offset & 0xFCu);
    switch (g_pci_mode) {
    case ChrpPciMode::kPegasos2Mv64361:
        mmio_w32_le(0xF1000C78u, addr);
        mmio_w32_le(0xF1000C7Cu, val);
        break;
    case ChrpPciMode::kGrackle:
        mmio_w32_le(0xFEC00000u, addr);
        mmio_w32_le(0xFEE00000u, val);
        break;
    case ChrpPciMode::kPegasos1:
        mmio_w32_le(0xFEC00CF8u, addr);
        mmio_w32_le(0xFEE00CFCu, val);
        break;
    case ChrpPciMode::kGg2:
        if (bus <= 7u) {
            const uintptr_t p = 0xF8000000u + ((static_cast<uint32_t>(bus) << 16) |
                                (static_cast<uint32_t>(slot) << 11) | (static_cast<uint32_t>(func) << 8) |
                                (offset & 0xFCu));
            mmio_w32_le(p, val);
        }
        break;
    case ChrpPciMode::kPythonCpc710:
        mmio_w32_le(0xF80F8000u, addr);
        mmio_w32_le(0xF80F8010u, val);
        break;
    }
}

uint8_t pci_read8(uint8_t bus, uint8_t slot, uint8_t func, uint16_t offset) {
    const uint32_t shift = (offset & 3u) * 8u;
    return static_cast<uint8_t>((pci_read32(bus, slot, func, offset & 0xFCu) >> shift) & 0xFFu);
}

void pci_write8(uint8_t bus, uint8_t slot, uint8_t func, uint16_t offset, uint8_t val) {
    const uint32_t shift = (offset & 3u) * 8u;
    const uint32_t cur = pci_read32(bus, slot, func, offset & 0xFCu);
    const uint32_t next = (cur & ~(0xFFu << shift)) | (static_cast<uint32_t>(val) << shift);
    pci_write32(bus, slot, func, offset & 0xFCu, next);
}

void pci_write16(uint8_t bus, uint8_t slot, uint8_t func, uint16_t offset, uint16_t val) {
    const uint32_t shift = (offset & 2u) * 8u;
    const uint32_t cur = pci_read32(bus, slot, func, offset & 0xFCu);
    const uint32_t next = (cur & ~(0xFFFFu << shift)) | (static_cast<uint32_t>(val) << shift);
    pci_write32(bus, slot, func, offset & 0xFCu, next);
}

// Quirk ported from arch/powerpc/platforms/chrp/pci.c (chrp_pci_fixup_winbond_ata):
// Switch Winbond SL82C105 IDE (10AD:0105) to PCI native mode, disable second port, and clear IO BARs
// so level-sensitive 8259 IRQ 14 does not lock up.
void chrp_pci_fixup_winbond_ata() {
    constexpr uint32_t kWinbondSl82c105Id = 0x010510ADu;
    constexpr uint16_t kSl82c105IdeCsr    = 0x40u;

    for (uint8_t slot = 0; slot < 32u; ++slot) {
        const uint32_t id0 = pci_read32(0, slot, 0, 0x00);
        if ((id0 & 0xFFFFu) == 0xFFFFu || (id0 & 0xFFFFu) == 0x0000u) continue;
        const uint8_t mf = (pci_read8(0, slot, 0, 0x0Eu) & 0x80u) ? 8u : 1u;
        for (uint8_t func = 0; func < mf; ++func) {
            const uint32_t id = (func == 0u) ? id0 : pci_read32(0, slot, func, 0x00);
            if (id != kWinbondSl82c105Id) continue;
            const uint8_t progif = pci_read8(0, slot, func, 0x09u); // PCI_CLASS_PROG
            if ((progif & 0x05u) != 0x05u) {
                // Enable SL82C105 PCI native IDE mode
                pci_write8(0, slot, func, 0x09u, static_cast<uint8_t>(progif | 0x05u));
                // Disable SL82C105 second port
                pci_write16(0, slot, func, kSl82c105IdeCsr, 0x0003u);
                // Clear IO BARs 0..3 so they can be reassigned
                pci_write32(0, slot, func, 0x10u, 0u);
                pci_write32(0, slot, func, 0x14u, 0u);
                pci_write32(0, slot, func, 0x18u, 0u);
                pci_write32(0, slot, func, 0x1Cu, 0u);
            }
        }
    }
}

// Quirk ported 1:1 from René Rebe's CHRP patch (drivers/pci/quirks.c):
// IBM RS/6000 7043-150 firmware may leave Matrox G100/G200/G400 vertical retrace / line IRQs
// enabled and pending on BAR 1, causing an IRQ storm on shared level-triggered PCI lines.
void chrp_quiesce_matrox_irqs() {
    constexpr uint32_t kMgaIclear = 0x1E18u;
    constexpr uint32_t kMgaIen    = 0x1E1Cu;
    constexpr uint32_t kMgaCrtcI  = 0x1FD4u;
    constexpr uint32_t kMgaCrtcD  = 0x1FD5u;

    for (uint8_t slot = 0; slot < 32u; ++slot) {
        const uint32_t id = pci_read32(0, slot, 0, 0x00);
        if ((id & 0xFFFFu) != 0x102Bu) continue; // PCI_VENDOR_ID_MATROX
        const uint16_t dev = static_cast<uint16_t>(id >> 16);
        if (dev != 0x1000u && dev != 0x1001u && dev != 0x0520u && dev != 0x0521u && dev != 0x0525u) {
            continue;
        }
        const uint32_t bar1 = pci_read32(0, slot, 0, 0x14) & ~0xFu;
        if (bar1 < 0x80000000u || bar1 >= 0x90000000u) continue;
        if (mmio_r32_le(bar1 + kMgaIen) != 0u) {
            mmio_w32_le(bar1 + kMgaIen, 0u);
            mmio_w32_le(bar1 + kMgaIclear, 1u << 5);
        }
        *reinterpret_cast<volatile uint8_t*>(bar1 + kMgaCrtcI) = 0x11u;
        asm volatile("eieio" ::: "memory");
        const uint8_t crtc11 = *reinterpret_cast<const volatile uint8_t*>(bar1 + kMgaCrtcD);
        if (!(crtc11 & (1u << 5))) {
            *reinterpret_cast<volatile uint8_t*>(bar1 + kMgaCrtcD) =
                static_cast<uint8_t>((crtc11 | (1u << 5)) & ~(1u << 4));
            asm volatile("eieio" ::: "memory");
        }
    }
}

// =========================================================================
// CHRP MC146818 CMOS RTC (from arch/powerpc/platforms/chrp/time.c)
// =========================================================================
uint8_t cmos_read(uint8_t reg) {
    io_w8(0x70u, reg);
    return io_r8(0x71u);
}

uint64_t chrp_rtc_read() {
    uint8_t sec = 0, min = 0, hour = 0, day = 0, mon = 0, yr = 0;
    for (int i = 0; i < 8; ++i) {
        sec  = cmos_read(0x00u);
        min  = cmos_read(0x02u);
        hour = cmos_read(0x04u);
        day  = cmos_read(0x07u);
        mon  = cmos_read(0x08u);
        yr   = cmos_read(0x09u);
        if (sec == cmos_read(0x00u)) break;
    }
    const bool bin = (cmos_read(0x0Bu) & 0x04u) != 0u;
    auto dec = [bin](uint8_t v) -> uint32_t { return bin ? v : hal::bcd_to_bin(v); };
    uint32_t year = dec(yr);
    year += (year < 70u) ? 2000u : 1900u;
    return hal::civil_to_unix(year, dec(mon), dec(day), dec(hour), dec(min), dec(sec));
}

// =========================================================================
// Timebase, MMU, Vectors, Context Switching
// =========================================================================
uint64_t timer_now() {
    uint32_t hi1 = 0, lo = 0, hi2 = 0;
    do {
        asm volatile("mftbu %0" : "=r"(hi1));
        asm volatile("mftb  %0" : "=r"(lo));
        asm volatile("mftbu %0" : "=r"(hi2));
    } while (hi1 != hi2);
    return (static_cast<uint64_t>(hi1) << 32) | lo;
}

void udelay_busy(uint32_t us) {
    const uint64_t ticks = (g_timebase_hz * us) / 1'000'000ULL;
    const uint64_t end = timer_now() + (ticks ? ticks : 1u);
    while (timer_now() < end) {}
}

void timer_set_next(uint64_t deadline_ticks) {
    const uint64_t now = timer_now();
    uint64_t delta = (deadline_ticks > now) ? (deadline_ticks - now) : 1u;
    if (delta > 0x7FFFFFFFULL) delta = 0x7FFFFFFFULL;
    const uint32_t dec = static_cast<uint32_t>(delta);
    asm volatile("mtdec %0" : : "r"(dec));
}

hal::BootClock g_clock;
uint64_t rtc_read_epoch() {
    return g_clock.now(chrp_rtc_read, timer_now(), static_cast<uint32_t>(g_timebase_hz));
}

void install_vector(uintptr_t vec_addr, void (*handler)()) {
    const uint32_t addr = reinterpret_cast<uint32_t>(handler) - kPhysMapBase;
    const uintptr_t va = kPhysMapBase + vec_addr;
    auto* dst = reinterpret_cast<volatile uint32_t*>(va);
    dst[0] = 0x7C1043A6u;
    dst[1] = 0x7C0902A6u;
    dst[2] = 0x7C1143A6u;
    dst[3] = 0x3C000000u | ((addr >> 16) & 0xFFFFu);
    dst[4] = 0x60000000u | (addr & 0xFFFFu);
    dst[5] = 0x7C0903A6u;
    dst[6] = 0x4E800420u;
    for (size_t i = 0; i < 32u; i += 4u) {
        asm volatile("dcbf 0, %0; sync; icbi 0, %0" : : "r"(va + i) : "memory");
    }
    asm volatile("isync" ::: "memory");
}

void init_ppc_mmu() {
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

    // IBAT0/DBAT0: [0xC0000000, 0xD0000000) -> [0, 256 MiB) RAM, Supv RW
    const uint32_t bat0u = 0xC0001FFEu, bat0l = 0x00000002u;
    // DBAT1: [0x80000000, 0x90000000) 256 MiB CHRP PCI MMIO window, CI+G, Supv RW
    const uint32_t bat1u = 0x80001FFEu, bat1l = 0x8000002Au;
    // DBAT2: [0xF0000000, 0x100000000) 256 MiB CHRP PHB/MV64361/Grackle/GG2/OpenPIC/ISA I/O, CI+G, Supv RW
    const uint32_t bat2u = 0xF0001FFEu, bat2l = 0xF000002Au;

    asm volatile(
        "mtibatl 0, %0; mtibatu 0, %1\n"
        "mtdbatl 0, %0; mtdbatu 0, %1\n"
        "mtdbatl 1, %2; mtdbatu 1, %3\n"
        "mtdbatl 2, %4; mtdbatu 2, %5\n"
        "isync\n"
        : : "r"(bat0l), "r"(bat0u), "r"(bat1l), "r"(bat1u), "r"(bat2l), "r"(bat2u));

    uint32_t size = 64u * 1024u;
    while (size < g_ram_size / 128u) size *= 2u;
    const uint32_t htab_pa = (low_ram() - size) & ~(size - 1u);
    g_htab = reinterpret_cast<uint32_t*>(kPhysMapBase + htab_pa);
    g_pteg_mask = size / (kPtegWords * 4u) - 1u;
    memset(g_htab, 0, size);
    const uint32_t sdr1 = htab_pa | ((size >> 16) - 1u);
    asm volatile("sync; mtsdr1 %0; isync" : : "r"(sdr1) : "memory");

    for (uint32_t sr = 0; sr < 16u; ++sr) {
        const uint32_t val = (1u << 29) | (kKernVsidBase + sr);
        asm volatile("mtsrin %0, %1" : : "r"(val), "r"(sr << 28));
    }
    // PowerPC 604e/603 have no tlbia: flush all 128 TLB sets with tlbie.
    asm volatile("sync" ::: "memory");
    for (uint32_t set = 0; set < 128u; ++set) {
        asm volatile("tlbie %0" : : "r"(kUserVirtBase + set * 4096u) : "memory");
        asm volatile("tlbie %0" : : "r"(kPhysMapBase + set * 4096u) : "memory");
    }
    asm volatile("eieio; tlbsync; sync; isync" ::: "memory");
}

uintptr_t phys_ptr(hal::PhysAddr pa) { return pa < low_ram() ? (kPhysMapBase + static_cast<uintptr_t>(pa)) : 0u; }
hal::AspaceId aspace_create() { return g_aspaces.alloc(); }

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
    for (uint64_t b = rec->blocks; b && rec->ptes; b &= b - 1u) {
        const uint32_t base = kUserVirtBase + (static_cast<uint32_t>(__builtin_ctzll(b)) << 22);
        for (uint32_t i = 0; i < 1024u && rec->ptes; ++i) {
            uint32_t* pte = find_pte(vsid_of(aspace), base + i * 4096u);
            if (!pte) continue;
            *pte = 0;
            --rec->ptes;
        }
    }
    asm volatile("sync" ::: "memory");
    for (uint32_t set = 0; set < 128u; ++set) {
        asm volatile("tlbie %0" : : "r"(kUserVirtBase + set * 4096u) : "memory");
    }
    asm volatile("eieio; tlbsync; sync" ::: "memory");
    g_aspaces.release(aspace);
}

bool aspace_query_page(hal::AspaceId aspace, hal::VirtAddr va, hal::PhysAddr* out_pa, uint32_t* out_flags) {
    if (!g_aspaces.get(aspace)) return false;
    if ((va & 0xFFF) != 0 || va < kUserVirtBase || va >= kApertureEnd) return false;
    const uint32_t* pte = find_pte(vsid_of(aspace), va);
    if (!pte) return false;
    if (out_pa) *out_pa = static_cast<hal::PhysAddr>(pte[1] & ~0xFFFu);
    if (out_flags) {
        const uint32_t pp = pte[1] & 3u;
        if (pp == 0u) {
            *out_flags = hal::kMapProtNone;
        } else {
            uint32_t fl = hal::kMapRead | hal::kMapExec | (pp == 2u ? hal::kMapWrite : 0u);
            if ((pte[1] & 0x28u) != 0u) fl |= hal::kMapDevice;
            if ((pte[1] & 0x28u) == 0x20u) fl |= hal::kMapWriteCombine;
            *out_flags = fl;
        }
    }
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

    const uint32_t wimg = (flags & hal::kMapDevice) ? ((flags & hal::kMapWriteCombine) ? 0x20u : 0x28u) : 0x00u;
    const uint32_t pp = (flags & hal::kMapProtNone) ? 0u : ((flags & hal::kMapWrite) ? 2u : 3u);
    const uint32_t pte1 = (static_cast<uint32_t>(pa) & ~0xFFFu) | (1u << 8) | (1u << 7) | wimg | pp;

    if (pte) {
        pte[1] = pte1;
        asm volatile("sync; tlbie %0; sync; isync" : : "r"(va) : "memory");
        return true;
    }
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
    const uint32_t sr1 = (1u << 29) | (g_aspaces.get(aspace) ? vsid_of(aspace) : 0u);
    asm volatile("mtsr 1, %0; isync" : : "r"(sr1) : "memory");
}

uintptr_t ram_ptr(hal::PhysAddr pa) {
    return pa < kDirectMap ? kPhysMapBase + static_cast<uintptr_t>(pa) : g_window.map(pa, 0);
}
void* high_page(hal::PhysAddr pa) { return reinterpret_cast<void*>(g_window.map(pa, 1)); }
void phys_write(hal::PhysAddr pa, const void* src, size_t len) {
    if (pa < kDirectMap && len <= kDirectMap - pa) return hal::phys_write_bytes(pa, src, len, ram_ptr);
    const auto* s = static_cast<const uint8_t*>(src);
    hal::each_phys_page(pa, len, ram_ptr, [&](uintptr_t at, size_t n) {
        memcpy(reinterpret_cast<void*>(at), s, n);
        s += n;
    });
}
void phys_zero(hal::PhysAddr pa, size_t len) {
    hal::each_phys_page(pa, len, ram_ptr, [](uintptr_t at, size_t n) { memset(reinterpret_cast<void*>(at), 0, n); });
}

void icache_sync(hal::PhysAddr pa, size_t len) {
    hal::each_phys_page(pa, len, ram_ptr, [](uintptr_t base, size_t n) {
        const uintptr_t start = base & ~31u, end = base + n;
        for (uintptr_t a = start; a < end; a += 32u) asm volatile("dcbst 0, %0" : : "r"(a) : "memory");
        asm volatile("sync" ::: "memory");
        for (uintptr_t a = start; a < end; a += 32u) asm volatile("icbi 0, %0" : : "r"(a) : "memory");
        asm volatile("sync; isync" ::: "memory");
    });
}

bool translate_user_page(hal::VirtAddr va, bool write, hal::PhysAddr* out_pa) {
    if (!g_aspaces.get(g_loaded_aspace)) return false;
    if (va < kUserVirtBase || va >= kUserVirtBase + kUserVirtSize) return false;
    const uint32_t* pte = find_pte(vsid_of(g_loaded_aspace), va);
    if (!pte) return false;
    const uint32_t pte1 = pte[1];
    if ((pte1 & 0x28u) != 0u) return false; // reject cache-inhibited / guarded device MMIO
    if ((pte1 & 3u) == 0u) return false; // kMapProtNone
    if (write && (pte1 & 3u) != 2u) return false;
    const hal::PhysAddr pa = pte1 & ~0xFFFu;
    if (pa >= g_ram_size) return false;
    *out_pa = pa;
    return true;
}

bool copy_from_user(void* dst, hal::VirtAddr src, size_t len) {
    return hal::user_range_valid(src, len, kUserVirtBase, kUserVirtSize) &&
           hal::copy_from_user_pages<4096u>(dst, src, len, translate_user_page, ram_ptr);
}

bool copy_to_user(hal::VirtAddr dst, const void* src, size_t len) {
    return hal::user_range_valid(dst, len, kUserVirtBase, kUserVirtSize) &&
           hal::copy_to_user_pages<4096u>(dst, src, len, translate_user_page, ram_ptr);
}

struct TrapFrame {
    uint32_t r[32];
    uint32_t lr, ctr, cr, xer, srr0, srr1, vector, pad;
};
static_assert(sizeof(TrapFrame) <= sizeof(hal::TaskContext));

const hal::KernelCallbacks* g_callbacks = nullptr;
TrapFrame* g_current_task = nullptr;
hal::AspaceId g_current_aspace = hal::kInvalidAspace;
hal::TaskContext* g_current_ctx = nullptr;
alignas(16) const uint8_t g_zero_fpu[544]{};
alignas(16) const hal::TaskContext::AltiVecState g_zero_altivec{};

void register_callbacks(const hal::KernelCallbacks* cb) {
    g_callbacks = cb;
    g_aspaces.init(cb, phys_ptr, kMaxAspaces);
}

// =========================================================================
// Dual 8259A PIC (ISA/PCI IRQs 0..15 via CHRP ISA I/O window)
// =========================================================================
void i8259_init() {
    io_w8(0xA1u, 0xFFu);
    io_w8(0x21u, 0xFFu);

    // Master 8259A: ICW1..ICW4 (vector base 0, cascade on IRQ2, 8086 mode)
    io_w8(0x20u, 0x11u);
    io_w8(0x21u, 0x00u);
    io_w8(0x21u, 0x04u);
    io_w8(0x21u, 0x01u);

    // Slave 8259A: ICW1..ICW4 (vector base 8, cascade identity 2, 8086 mode)
    io_w8(0xA0u, 0x11u);
    io_w8(0xA1u, 0x08u);
    io_w8(0xA1u, 0x02u);
    io_w8(0xA1u, 0x01u);

    udelay_busy(100);

    // Select ISR for reads on command ports
    io_w8(0x20u, 0x0Bu);
    io_w8(0xA0u, 0x0Bu);

    // Unmask internal cascade (IRQ2 on master); keep all other lines masked
    g_pic_mask_master = static_cast<uint8_t>(0xFFu & ~(1u << 2));
    g_pic_mask_slave = 0xFFu;
    io_w8(0xA1u, g_pic_mask_slave);
    io_w8(0x21u, g_pic_mask_master);
}

int i8259_ack_irq() {
    io_w8(0x20u, 0x0Cu); // Poll master 8259A
    const uint8_t p1 = io_r8(0x20u);
    if ((p1 & 0x80u) == 0u) return -1;
    int irq = static_cast<int>(p1 & 0x07u);
    if (irq == 2) {
        io_w8(0xA0u, 0x0Cu); // Poll slave 8259A
        const uint8_t p2 = io_r8(0xA0u);
        if ((p2 & 0x80u) == 0u) {
            io_w8(0x20u, 0x20u);
            return -1;
        }
        irq = static_cast<int>((p2 & 0x07u) + 8u);
    }

    if (irq == 7) {
        io_w8(0x20u, 0x0Bu);
        if ((io_r8(0x20u) & 0x80u) == 0u) return -1;
    } else if (irq == 15) {
        io_w8(0xA0u, 0x0Bu);
        if ((io_r8(0xA0u) & 0x80u) == 0u) {
            io_w8(0x20u, 0x20u);
            return -1;
        }
    }
    return irq;
}

void i8259_mask_and_ack(uint32_t irq) {
    if (irq >= 8u && irq < 16u) {
        g_pic_mask_slave |= static_cast<uint8_t>(1u << (irq - 8u));
        (void)io_r8(0xA1u);
        io_w8(0xA1u, g_pic_mask_slave);
        io_w8(0xA0u, 0x20u);
        io_w8(0x20u, 0x20u);
    } else if (irq < 8u) {
        g_pic_mask_master |= static_cast<uint8_t>(1u << irq);
        (void)io_r8(0x21u);
        io_w8(0x21u, g_pic_mask_master);
        io_w8(0x20u, 0x20u);
    }
}

bool irq_enable(hal::IrqId irq) {
    if (irq >= 16u || irq == 2u) return false;
    if (irq < 8u) {
        g_pic_mask_master &= static_cast<uint8_t>(~(1u << irq));
        io_w8(0x21u, g_pic_mask_master);
    } else {
        g_pic_mask_master &= static_cast<uint8_t>(~(1u << 2));
        g_pic_mask_slave &= static_cast<uint8_t>(~(1u << (irq - 8u)));
        io_w8(0xA1u, g_pic_mask_slave);
        io_w8(0x21u, g_pic_mask_master);
    }
    return true;
}

constexpr uint32_t kMsrVec = 1u << 25;
constexpr uint32_t kMsrSe  = 0x400u;
constexpr uint32_t kMsrPow = 1u << 18;
constexpr uint32_t kMsrEe  = 1u << 15;

bool detect_altivec() {
    uint32_t pvr = 0;
    asm volatile("mfspr %0, 287" : "=r"(pvr));
    const uint16_t ver = static_cast<uint16_t>(pvr >> 16);
    return ver == 0x000Cu || ver == 0x800Cu || (ver >= 0x8000u && ver <= 0x8004u) ||
           ver == 0x0039u || ver == 0x003Cu || ver == 0x0044u || ver == 0x0045u;
}

void task_init_context(hal::TaskContext* ctx, hal::VirtAddr entry, hal::VirtAddr user_sp, hal::Word arg0) {
    auto* f = reinterpret_cast<TrapFrame*>(ctx->storage);
    memset(f, 0, sizeof(*f));
    ctx->fpu_valid = 0;
    ctx->altivec.valid = 0;
    ctx->step = false;
    f->r[1] = static_cast<uint32_t>(user_sp);
    f->r[3] = static_cast<uint32_t>(arg0);
    f->srr0 = static_cast<uint32_t>(entry);
    f->srr1 = 0x0000F030u | (g_has_altivec ? kMsrVec : 0u);
}

constexpr hal::RegDesc kCtxRegs[] = {
    {"pc",  static_cast<uint16_t>(__builtin_offsetof(TrapFrame, srr0)), 4, hal::RegRole::kPc},
    {"sp",  static_cast<uint16_t>(__builtin_offsetof(TrapFrame, r[1])), 4, hal::RegRole::kSp},
    {"lr",  static_cast<uint16_t>(__builtin_offsetof(TrapFrame, lr)),   4, hal::RegRole::kRa},
    {"r0",  static_cast<uint16_t>(__builtin_offsetof(TrapFrame, r[0])), 4, hal::RegRole::kGp},
    {"r2",  static_cast<uint16_t>(__builtin_offsetof(TrapFrame, r[2])), 4, hal::RegRole::kGp},
    {"r3",  static_cast<uint16_t>(__builtin_offsetof(TrapFrame, r[3])), 4, hal::RegRole::kGp},
    {"r4",  static_cast<uint16_t>(__builtin_offsetof(TrapFrame, r[4])), 4, hal::RegRole::kGp},
    {"r5",  static_cast<uint16_t>(__builtin_offsetof(TrapFrame, r[5])), 4, hal::RegRole::kGp},
    {"r6",  static_cast<uint16_t>(__builtin_offsetof(TrapFrame, r[6])), 4, hal::RegRole::kGp},
    {"r7",  static_cast<uint16_t>(__builtin_offsetof(TrapFrame, r[7])), 4, hal::RegRole::kGp},
    {"r8",  static_cast<uint16_t>(__builtin_offsetof(TrapFrame, r[8])), 4, hal::RegRole::kGp},
    {"r9",  static_cast<uint16_t>(__builtin_offsetof(TrapFrame, r[9])), 4, hal::RegRole::kGp},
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
    {"ctr", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, ctr)),  4, hal::RegRole::kGp},
    {"cr",  static_cast<uint16_t>(__builtin_offsetof(TrapFrame, cr)),   4, hal::RegRole::kStatus},
    {"xer", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, xer)),  4, hal::RegRole::kStatus},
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
    f->srr1 = on ? f->srr1 | kMsrSe : f->srr1 & ~kMsrSe;
    ctx->step = on;
}
hal::Word ctx_get_retval(const hal::TaskContext* ctx) { return reinterpret_cast<const TrapFrame*>(ctx)->r[3]; }
void ctx_set_retval(hal::TaskContext* ctx, hal::Word v) { reinterpret_cast<TrapFrame*>(ctx)->r[3] = v; }
void ctx_store(hal::TaskContext* ctx) {
    if (!ctx || g_current_ctx != ctx) return;
    hal::ppc::fpu_save(ctx->fpu);
    ctx->fpu_valid = 1;
    if (g_has_altivec) hal::ppc::altivec_save(ctx->altivec);
}
void ctx_load(const hal::TaskContext* ctx) {
    if (!ctx || g_current_ctx != ctx) return;
    hal::ppc::fpu_restore(ctx->fpu_valid ? ctx->fpu : g_zero_fpu);
    if (g_has_altivec) hal::ppc::altivec_restore(ctx->altivec.valid ? ctx->altivec : g_zero_altivec);
}
void ctx_set_tls(hal::TaskContext* ctx, hal::Word tls) { reinterpret_cast<TrapFrame*>(ctx->storage)->r[2] = tls; }
hal::Word ctx_get_tls(const hal::TaskContext* ctx) { return reinterpret_cast<const TrapFrame*>(ctx->storage)->r[2]; }
void task_grant_io(hal::TaskContext*) {}

void task_set_current(hal::TaskContext* ctx, hal::AspaceId aspace) {
    const bool changed = g_current_ctx != ctx;
    if (changed) ctx_store(g_current_ctx);
    g_current_ctx = ctx;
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

[[noreturn]] void shutdown() {
    // VIA VT8231 ACPI PM1a_CNT S5 sleep (Pegasos II) or ISA poweroff fallback.
    if (g_pci_mode == ChrpPciMode::kPegasos2Mv64361) {
        const uint32_t pm_base = pci_read32(0, 12, 4, 0x48) & 0xFF80u;
        if (pm_base != 0u && pm_base != 0xFF80u) {
            io_w8(pm_base + 4u, 0x00u);
            io_w8(pm_base + 5u, 0x34u); // SLP_EN | SLP_TYP(5)
        }
    }
    halt();
}

[[noreturn]] void reboot() {
    // System Control Port A (0x92) fast reset (IBM 7043-150 / CHRP) and 8042 keyboard reset.
    io_w8(0x92u, 0x01u);
    io_w8(0x64u, 0xFEu);
    halt();
}

void wait_for_interrupt() {
    uint32_t msr = 0, trap_top = 0;
    asm volatile("mfmsr %0" : "=r"(msr));
    asm volatile("mfsprg %0, 2; mtsprg 2, 1; sync; mtmsr %1; isync; mtmsr %2; isync; mtsprg 2, %0"
                 : "=&r"(trap_top) : "r"(msr | kMsrPow | kMsrEe), "r"(msr & ~(kMsrPow | kMsrEe)) : "memory");
}

void parse_chrp_of_info() {
    // Memory size from OF /memory reg (<base size>).
    if (chrp_of_mem_reg[1] >= 32u * 1024u * 1024u) {
        g_ram_size = chrp_of_mem_reg[1];
        if (g_ram_size > 0x80000000u) g_ram_size = 0x80000000u; // PCI memory above
    }

    // Timebase frequency from OF /cpus/<cpu>/timebase-frequency.
    if (chrp_of_tb_hz >= 1'000'000u && chrp_of_tb_hz <= 200'000'000u) {
        g_timebase_hz = chrp_of_tb_hz;
    }

    // Parse primary PHB OF ranges (6 cells per entry: flags, pci_hi, pci_lo, cpu_addr, sz_hi, sz_lo)
    // to find ISA I/O space early (same as René Rebe's chrp_map_isa_io_early() in chrp/setup.c).
    const uint32_t words = chrp_of_pci_ranges_len / 4u;
    for (uint32_t i = 0; i + 6u <= words && i + 6u <= 32u; i += 6u) {
        const uint32_t space = (chrp_of_pci_ranges[i] >> 24) & 3u;
        const uint32_t pci_lo = chrp_of_pci_ranges[i + 2u];
        const uint32_t cpu_addr = chrp_of_pci_ranges[i + 3u];
        if (space == 1u && pci_lo == 0u && cpu_addr >= 0xF0000000u) {
            g_isa_io_base = cpu_addr;
        } else if (space == 2u && cpu_addr == 0x80000000u) {
            g_pci_mem_base = cpu_addr;
        }
    }

    // Identify CHRP machine & PCI host bridge (from arch/powerpc/platforms/chrp/pci.c).
    if (starts_with(chrp_of_model, "Pegasos2") || starts_with(chrp_of_model, "bplan,Pegasos2")) {
        g_pci_mode = ChrpPciMode::kPegasos2Mv64361;
        g_com_port = 0x2F8u;
    } else if (starts_with(chrp_of_model, "Pegasos")) {
        g_pci_mode = ChrpPciMode::kPegasos1;
        g_com_port = 0x2F8u;
    } else if (starts_with(chrp_of_model, "IBM,LongTrail")) {
        g_pci_mode = ChrpPciMode::kGg2;
        g_com_port = hw::kCom1;
    } else if (starts_with(chrp_of_pci_model, "Motorola, Grackle") ||
               starts_with(chrp_of_model, "IBM,7043") ||
               starts_with(chrp_of_model, "MOT")) {
        g_pci_mode = ChrpPciMode::kGrackle;
        g_com_port = hw::kCom1;
    } else if (starts_with(chrp_of_pci_model, "IBM,CPC710") ||
               starts_with(chrp_of_pci_model, "IBM, Python")) {
        g_pci_mode = ChrpPciMode::kPythonCpc710;
        g_com_port = hw::kCom1;
    } else {
        // Default: Pegasos II VOF in QEMU
        g_pci_mode = ChrpPciMode::kPegasos2Mv64361;
        g_com_port = 0x2F8u;
    }
}

const char* chrp_platform_name() {
    switch (g_pci_mode) {
    case ChrpPciMode::kPegasos2Mv64361: return "chrp-pegasos2";
    case ChrpPciMode::kGrackle:         return "chrp-grackle";
    case ChrpPciMode::kPegasos1:        return "chrp-pegasos1";
    case ChrpPciMode::kGg2:             return "chrp-longtrail";
    case ChrpPciMode::kPythonCpc710:    return "chrp-ibm";
    }
    return "chrp";
}

} // namespace

extern "C" void hal_trap_handler(TrapFrame* frame) {
    const bool from_user = (frame->srr1 & (1u << 14)) != 0u;
    if (from_user && g_current_task) *g_current_task = *frame;
    TrapFrame* caller = from_user ? g_current_task : nullptr;

    if (frame->vector == 0x500u) { // External Interrupt (8259 PIC)
        if (!from_user) frame->srr1 &= ~(kMsrPow | kMsrEe);
        const int irq = i8259_ack_irq();
        if (irq >= 0 && irq < 16) {
            i8259_mask_and_ack(static_cast<uint32_t>(irq));
            if (g_callbacks && g_callbacks->on_irq) {
                g_callbacks->on_irq(static_cast<hal::IrqId>(irq));
            }
        }
        if (from_user && g_current_task) *frame = *g_current_task;
        return;
    }

    if (frame->vector == 0x900u) { // Decrementer timer interrupt
        if (!from_user) frame->srr1 &= ~(kMsrPow | kMsrEe);
        if (g_callbacks && g_callbacks->on_irq && (io_r8(g_com_port + hw::kUartLsr) & hw::kUartLsrDr)) {
            g_callbacks->on_irq(kConsoleIrq);
        }
        if (g_callbacks && g_callbacks->on_timer_tick) g_callbacks->on_timer_tick();
        if (from_user && g_current_task) *frame = *g_current_task;
        return;
    }

    if (frame->vector == 0xC00u) { // System Call (sc)
        if (g_callbacks && g_callbacks->on_syscall) {
            const intptr_t res = g_callbacks->on_syscall(frame->r[0], frame->r[3], frame->r[4], frame->r[5]);
            if (caller && g_current_task == caller) caller->r[3] = static_cast<uint32_t>(res);
            else if (!caller) frame->r[3] = static_cast<uint32_t>(res);
        } else if (caller && g_current_task == caller) {
            caller->r[3] = static_cast<uint32_t>(-1);
        }
        if (from_user && g_current_task) *frame = *g_current_task;
        return;
    }

    if (!from_user) halt();

    const bool step = frame->vector == 0xD00u;
    const bool brk = frame->vector == 0x700u && (frame->srr1 & 0x20000u) != 0u;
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

extern "C" [[noreturn]] void hal_main(uint32_t /*of_entry*/) {
    parse_chrp_of_info();

    const uint32_t trap_sp = reinterpret_cast<uint32_t>(_trap_stack_top) - kPhysMapBase;
    asm volatile("mtsprg 2, %0" : : "r"(trap_sp));

    install_vector(0x300, hal_vec_dsi);
    install_vector(0x400, hal_vec_isi);
    install_vector(0x500, hal_vec_ext);
    install_vector(0x600, hal_vec_prog);
    install_vector(0x700, hal_vec_prog);
    install_vector(0x800, hal_vec_prog);
    install_vector(0x900, hal_vec_dec);
    install_vector(0xC00, hal_vec_sc);
    install_vector(0xD00, hal_vec_trace);

    // Enable DOZE mode on 750/7400 CPUs so MSR[POW] keeps decrementer running.
    uint32_t pvr = 0;
    asm volatile("mfspr %0, 287" : "=r"(pvr));
    const uint16_t ver = static_cast<uint16_t>(pvr >> 16);
    if (ver != 1u && ver != 4u && ver != 9u) { // not 601/604/604e
        uint32_t hid0 = 0;
        asm volatile("mfspr %0, 1008" : "=r"(hid0));
        hid0 = (hid0 & ~(3u << 21)) | (1u << 23);
        asm volatile("sync; mtspr 1008, %0; isync" : : "r"(hid0) : "memory");
    }

    init_ppc_mmu();

    // Initialize dual 8259A PIC cascade and 16550 serial console via early ISA I/O window.
    i8259_init();
    uart_init();

    // Quiesce firmware-enabled Matrox G100/G200/G400 interrupts and fix up Winbond SL82C105 IDE on CHRP.
    chrp_quiesce_matrox_irqs();
    chrp_pci_fixup_winbond_ata();

    const uintptr_t kern_end_pa = reinterpret_cast<uintptr_t>(_kernel_end) - kPhysMapBase;
    const uintptr_t htab_pa = reinterpret_cast<uintptr_t>(g_htab) - kPhysMapBase;
    g_mem_regions[0] = hal::MemRegion{
        .base = kern_end_pa,
        .size = htab_pa - kern_end_pa,
        .kind = hal::kMemUsable,
        .reserved = 0,
    };
    if (g_ram_size > kDirectMap) {
        g_mem_regions[1] = {.base = kDirectMap, .size = g_ram_size - kDirectMap, .kind = hal::kMemUsable, .reserved = 0};
        g_window.init(pte_group, pte_tag);
    }

    g_has_altivec = detect_altivec();
    const uint32_t mod_count = hal::fill_boot_modules(g_boot_modules);

    const hal::HalOps ops{
        .console_putc = console_putc,
        .console_write = console_write,
        .console_write_screen = nullptr,
        .timer_now = timer_now,
        .clock_source = []() -> const char* { return "chrp-tb"; },
        .timer_set_next = timer_set_next,
        .register_callbacks = register_callbacks,
        .irq_enable = irq_enable,
        .aspace_create = aspace_create,
        .aspace_destroy = aspace_destroy,
        .aspace_map_page = aspace_map_page,
        .aspace_switch = aspace_switch,
        .phys_write = phys_write,
        .phys_zero = phys_zero,
        .high_page = high_page,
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
    hal::ieee1275::probe_legacy_virtio(pci_read32, pci_write32, 0, g_isa_io_base, &blk_mmio_phys, &net_mmio_phys);

    const hal::BootInfo boot{
        .abi_version = hal::kAbiVersion,
        .word_bits = 32,
        .boot_cpu_id = 0,
        .page_size = 4096,
        .platform_blob = 0,
        .timer_freq_hz = g_timebase_hz,
        .user_vbase = kUserVirtBase,
        .user_vsize = kUserVirtSize,
        .mem_regions = g_mem_regions,
        .mem_region_count = g_ram_size > kDirectMap ? 2u : 1u,
        .modules = g_boot_modules,
        .module_count = mod_count,
        .cpu_count = 1,
        .idle_ticks = true,
        .console_kind = abi::kConsole16550Mmio,
        .console_io_port = 0,
        .console_irq = kConsoleIrq,
        .reserved_pad = 0,
        .console_phys = g_isa_io_base + g_com_port,
        .blk_mmio_phys = blk_mmio_phys,
        .net_mmio_phys = net_mmio_phys,
        .blk_io_port = 0,
        .net_io_port = 0,
        .blk_irq = 0,
        .net_irq = 0,
        .arch_name = "ppc",
        .platform_name = chrp_platform_name(),
        .dev_vbase = kUserVirtBase + kUserVirtSize,
        .dev_vsize = kDevAperture,
        .pci_io_phys = g_isa_io_base,
        .pci_mem_phys = g_pci_mem_base,
        .call_frame = 8,
        .phys_map_base = kPhysMapBase,
        .high_mem = g_ram_size > kDirectMap ? kDirectMap : 0u,
        .cmdline = hal_bootargs[0] ? hal_bootargs : nullptr,
    };

    kern_main(ops, boot);
}
