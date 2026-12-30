// PowerPC 32-bit PReP HAL: IBM RS/6000 7020 / 40p, Motorola PowerStack (Blackhawk/Series E/EX/II).
// Reuses René Rebe's PReP residual data structures, MPC10x memory sizing, NVRAM bootargs,
// IBM/Motorola board detection, RTC (MC146818 / MK48T59), and Signetics 87c750 poweroff.
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "hal/hal.h"
#include "abi/endian.h"
#include "abi/ring.h"
#include "hw/mc146818.h"
#include "hw/uart16550.h"
#include "../../common/aspace_registry.h"
#include "../../common/boot_mods.h"
#include "../../common/ieee1275.h"
#include "../../common/ppc_fpu.h"
#include "../../common/rtc.h"
#include "../../common/usercopy.h"
#include "../common/hashed_mmu.h"
#include "prep-residual.h"

extern "C" {
extern uint8_t _kernel_end[];
extern char _trap_stack_top[];
extern char hal_bootargs[];
extern char prep_of_model[];
extern uint32_t prep_of_mem_reg[4];
extern uint32_t prep_of_tb_hz;
extern uint32_t prep_residual_len;
extern uint8_t prep_residual_copy[32768];

void hal_vec_dsi();
void hal_vec_isi();
void hal_vec_ext();
void hal_vec_prog();
void hal_vec_dec();
void hal_vec_sc();
void hal_vec_trace();
extern char hal_603_itlb_miss[], hal_603_itlb_miss_end[];
extern char hal_603_dlb_miss[], hal_603_dlb_miss_end[];
extern char hal_603_dsb_miss[], hal_603_dsb_miss_end[];
[[noreturn]] void hal_enter_user_mode_asm(uint32_t entry, uint32_t user_sp, uint32_t arg0, uint32_t srr1);
}

namespace {

constexpr uintptr_t kPhysMapBase    = 0x40000000u; // IBAT0/DBAT0 RAM map (avoids PReP 0x80000000 I/O & 0xC0000000 MEM)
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

// PReP ISA I/O ports (from René Rebe's arch/powerpc/platforms/prep/setup.c & pci.c)
constexpr uint16_t kPrepCom1Port     = hw::kCom1;
constexpr uint16_t kPrepSp92         = 0x092u; // system control port A (soft reset)
constexpr uint16_t kIsa8259MElcr     = 0x4D0u; // 8259 master edge/level control
constexpr uint16_t kIsa8259SElcr     = 0x4D1u; // 8259 slave edge/level control
constexpr uint16_t kPrepSysctl       = 0x81Cu;
constexpr uint16_t kPrepIbmPm1       = 0x82Au; // Signetics 87c750 power management
constexpr uint16_t kPrepIbmPlanar    = 0x852u; // IBM planar ID

// Intel 82378 SIO PCI-ISA bridge registers (from platforms/prep/pci.c)
constexpr uint16_t kSioPcicon        = 0x40u;
constexpr uint8_t  kSioPciconIackEn  = 0x20u;
constexpr uint16_t kSioPirqRoute     = 0x60u;
constexpr uint32_t kPrepNvramMax     = 0x8000u;

enum class PrepVendor : uint8_t { kIbm = 0, kMotorola = 1 };

PrepVendor g_vendor = PrepVendor::kIbm;
uint8_t    g_ibm_planar = 0;
uint32_t   g_pci_cfg_addr = PREP_PCI_CFG_ADDR;
uint32_t   g_pci_cfg_data = PREP_PCI_CFG_DATA;
uint32_t   g_intack_addr = 0;
uint8_t    g_pic_mask_master = 0xFFu;
uint8_t    g_pic_mask_slave = 0xFFu;
uint64_t   g_timebase_hz = 16'666'667ULL;
uint32_t   g_ram_size = 128u * 1024u * 1024u;
bool       g_is_603 = false;
bool       g_has_altivec = false;
const prep_residual* g_res = nullptr;
uint32_t   g_res_len = 0;
uint32_t*  g_htab = nullptr;
uint32_t   g_pteg_mask = 0;

struct AspaceRec {
    uint64_t blocks = 0;
    uint32_t ptes = 0;
};
hal::AspaceRegistry<AspaceRec> g_aspaces;
hal::MemRegion g_mem_regions[2];
hal::ppc::PageWindow g_window; // RAM from kDirectMap on

uint32_t low_ram() { return g_ram_size < kDirectMap ? g_ram_size : kDirectMap; }
hal::BootModule g_boot_modules[hal::kMaxBootModules];

inline uint8_t isa_inb(uint32_t port) {
    const uint8_t v = *reinterpret_cast<const volatile uint8_t*>(PREP_ISA_IO_BASE + port);
    asm volatile("eieio" ::: "memory");
    return v;
}

inline void isa_outb(uint32_t port, uint8_t v) {
    *reinterpret_cast<volatile uint8_t*>(PREP_ISA_IO_BASE + port) = v;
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

inline uint16_t get_le16(const uint8_t* p) {
    return static_cast<uint16_t>(p[0]) | (static_cast<uint16_t>(p[1]) << 8);
}

inline uint32_t get_le32(const uint8_t* p) {
    return static_cast<uint32_t>(p[0]) | (static_cast<uint32_t>(p[1]) << 8) |
           (static_cast<uint32_t>(p[2]) << 16) | (static_cast<uint32_t>(p[3]) << 24);
}

// =========================================================================
// PReP 16550A COM1 Serial Console (0x800003F8)
// =========================================================================
void uart_init() {
    isa_outb(kPrepCom1Port + hw::kUartIer, 0);
    isa_outb(kPrepCom1Port + hw::kUartLcr, hw::kUartLcrDlab);
    isa_outb(kPrepCom1Port + hw::kUartDll, 1);
    isa_outb(kPrepCom1Port + hw::kUartDlm, 0);
    isa_outb(kPrepCom1Port + hw::kUartLcr, hw::kUartLcr8);
    isa_outb(kPrepCom1Port + hw::kUartFcr, hw::kUartFcrStart);
    isa_outb(kPrepCom1Port + hw::kUartMcr, hw::kUartMcrStart);
}

void console_putc(char c) {
    for (uint32_t i = 0; i < 100000u; ++i) {
        if ((isa_inb(kPrepCom1Port + hw::kUartLsr) & hw::kUartLsrThre) != 0u) break;
    }
    isa_outb(kPrepCom1Port, static_cast<uint8_t>(c));
}

void console_write(const char* s, size_t len) {
    for (size_t i = 0; i < len; ++i) {
        if (s[i] == '\n') console_putc('\r');
        console_putc(s[i]);
    }
}

// =========================================================================
// PReP Indirect PCI Configuration (0x80000CF8 / 0x80000CFC or residual override)
// =========================================================================
uint32_t pci_read32(uint8_t bus, uint8_t slot, uint8_t func, uint16_t offset) {
    if (slot >= 32u || func >= 8u || offset >= 0x100u) return 0xFFFFFFFFu;
    const uint32_t addr = 0x80000000u | (static_cast<uint32_t>(bus) << 16) |
                          (static_cast<uint32_t>(slot) << 11) | (static_cast<uint32_t>(func) << 8) |
                          (offset & 0xFCu);
    mmio_w32_le(g_pci_cfg_addr, addr);
    return mmio_r32_le(g_pci_cfg_data);
}

void pci_write32(uint8_t bus, uint8_t slot, uint8_t func, uint16_t offset, uint32_t val) {
    if (slot >= 32u || func >= 8u || offset >= 0x100u) return;
    const uint32_t addr = 0x80000000u | (static_cast<uint32_t>(bus) << 16) |
                          (static_cast<uint32_t>(slot) << 11) | (static_cast<uint32_t>(func) << 8) |
                          (offset & 0xFCu);
    mmio_w32_le(g_pci_cfg_addr, addr);
    mmio_w32_le(g_pci_cfg_data, val);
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

// Sum up enabled MPC105/106/107 memory banks (from René Rebe's arch/powerpc/boot/prep.c).
uint32_t mpc10x_mem_size() {
    const uint32_t id = pci_read32(0, 0, 0, 0x00);
    const uint16_t vid = static_cast<uint16_t>(id & 0xFFFFu);
    const uint16_t did = static_cast<uint16_t>(id >> 16);
    if (vid != 0x1057u || (did != 1u && did != 2u && did != 4u)) return 0;

    const uint8_t enables = static_cast<uint8_t>(pci_read32(0, 0, 0, 0xA0) & 0xFFu);
    uint32_t total = 0;
    for (int i = 0; i < 8; ++i) {
        if (!(enables & (1u << i))) continue;
        const uint16_t bank = (i > 3) ? 4u : 0u;
        const uint32_t shift = static_cast<uint32_t>(i & 3) * 8u;
        uint32_t start = (pci_read32(0, 0, 0, 0x80u + bank) >> shift) & 0xFFu;
        start |= ((pci_read32(0, 0, 0, 0x88u + bank) >> shift) & 0x03u) << 8;
        uint32_t end = (pci_read32(0, 0, 0, 0x90u + bank) >> shift) & 0xFFu;
        end |= ((pci_read32(0, 0, 0, 0x98u + bank) >> shift) & 0x03u) << 8;
        total += ((end - start) + 1u) << 20;
    }
    return total;
}

// =========================================================================
// PReP Residual Data Parsing (ported from René Rebe's platforms/prep/residual.c)
// =========================================================================
uint32_t prep_heap_size() {
    constexpr uint32_t kStart = __builtin_offsetof(prep_residual, pnp_heap);
    return (g_res && g_res_len > kStart) ? (g_res_len - kStart) : 0u;
}

uint32_t prep_pnp_len(uint32_t offset) {
    const uint32_t size = prep_heap_size();
    if (!g_res || offset >= size) return 0;
    const uint8_t* p = g_res->pnp_heap + offset;
    uint32_t len = 0;
    if (*p & PNP_TAG_LARGE) {
        if (size - offset < 3u) return 0;
        len = static_cast<uint32_t>(get_le16(p + 1)) + 3u;
    } else {
        if (PNP_SMALL_NAME(*p) == PNP_SMALL_END) return 0;
        len = static_cast<uint32_t>(PNP_SMALL_LEN(*p)) + 1u;
    }
    return (len <= size - offset) ? len : 0u;
}

const uint8_t* prep_pnp_find(uint32_t offset, bool large, uint8_t what, int n) {
    for (uint32_t len = 0; (len = prep_pnp_len(offset)) != 0u; offset += len) {
        const uint8_t* p = g_res->pnp_heap + offset;
        if (large) {
            if (*p != PNP_LARGE_VENDOR || len < 4u || p[3] != what) continue;
        } else if ((*p & PNP_TAG_LARGE) || PNP_SMALL_NAME(*p) != what) {
            continue;
        }
        if (n-- == 0) return p;
    }
    return nullptr;
}

const prep_device* prep_residual_find_device(uint32_t bus_mask, int base, int sub, int iface, int n) {
    if (!g_res) return nullptr;
    constexpr uint32_t kDevOff = __builtin_offsetof(prep_residual, devices);
    if (g_res_len <= kDevOff) return nullptr;
    uint32_t avail = (g_res_len - kDevOff) / sizeof(prep_device);
    uint32_t num = g_res->actual_num_devices;
    if (num > avail) num = avail;
    if (num > PREP_RES_MAX_DEVICES) num = PREP_RES_MAX_DEVICES;
    for (uint32_t i = 0; i < num; ++i) {
        const prep_device_id& id = g_res->devices[i].id;
        if ((id.bus_id & bus_mask) &&
            (base < 0 || id.base_type == static_cast<uint8_t>(base)) &&
            (sub < 0 || id.sub_type == static_cast<uint8_t>(sub)) &&
            (iface < 0 || id.interface == static_cast<uint8_t>(iface)) &&
            n-- == 0) {
            return &g_res->devices[i];
        }
    }
    return nullptr;
}

const uint8_t* prep_device_vendor_pkt(const prep_device* dev, uint8_t type, uint32_t* len) {
    if (!dev || !dev->allocated_offset) return nullptr;
    const uint8_t* pkt = prep_pnp_find(dev->allocated_offset, true, type, 0);
    if (pkt && len) *len = static_cast<uint32_t>(get_le16(pkt + 1)) + 3u;
    return pkt;
}

void prep_residual_pci_cfg() {
    const prep_device* hb = prep_residual_find_device(PREP_BUS_PROCESSOR, PREP_BASE_BRIDGE, PREP_SUB_PCI_BRIDGE, -1, 0);
    if (!hb || (hb->id.interface != PREP_IF_PCI_INDIRECT && hb->id.interface != PREP_IF_PCI_RS6K)) return;
    uint32_t len = 0;
    const uint8_t* pkt = prep_device_vendor_pkt(hb, PREP_PKT_PCI_BRIDGE, &len);
    if (!pkt || len < 16u) return;
    const uint32_t addr = get_le32(pkt + 4);
    const uint32_t data = get_le32(pkt + 12);
    if (addr >= 0x80000000u && addr < 0x90000000u && data >= 0x80000000u && data < 0x90000000u) {
        g_pci_cfg_addr = addr;
        g_pci_cfg_data = data;
    }
}

// ISA IRQ of a PCI device from residual data: 0 for none, -1 if not described.
int prep_residual_pci_irq(uint8_t bus, uint8_t slot, uint8_t func, uint8_t pin) {
    if (!g_res) return -1;
    const uint8_t devfn = static_cast<uint8_t>((slot << 3) | (func & 7u));
    int i = 0;
    const prep_device* bridge = nullptr;
    while ((bridge = prep_residual_find_device(~0u, PREP_BASE_BRIDGE, PREP_SUB_PCI_BRIDGE, -1, i++)) != nullptr) {
        uint32_t len = 0;
        const uint8_t* pkt = prep_device_vendor_pkt(bridge, PREP_PKT_PCI_BRIDGE, &len);
        if (!pkt || len < 4u + 20u) continue;
        const uint8_t* d = pkt + 4;
        if (d[16] != bus) continue;
        // 12 byte entries: slot, devfn, controller, buid, INTA-D
        for (uint32_t j = 20u; 4u + j + 12u <= len; j += 12u) {
            if (d[j + 1] != devfn) continue;
            if (pin == 0u || pin > 4u) return 0;
            if (d[j + 2] != 1u) return 0; // Only i8259 (type 1) is supported
            const uint16_t line = get_le16(d + j + 4u + 2u * (pin - 1u));
            return (line == 0xFFFFu) ? 0 : static_cast<int>(line & 0x7FFFu);
        }
    }
    return -1;
}

// Level-triggered ISA IRQs requested by allocated device resources in residual data.
uint16_t prep_residual_irq_level_mask() {
    uint16_t mask = 0;
    if (!g_res) return 0;
    int i = 0;
    const prep_device* dev = nullptr;
    while ((dev = prep_residual_find_device(~0u, -1, -1, -1, i++)) != nullptr) {
        if (!dev->allocated_offset) continue;
        const uint8_t* pkt = prep_pnp_find(dev->allocated_offset, false, PNP_SMALL_IRQ, 0);
        // Optional info byte: bit 2/3 high/low level sensitive
        if (pkt && PNP_SMALL_LEN(*pkt) >= 3u && (pkt[3] & 0x0Cu)) {
            mask |= get_le16(pkt + 1);
        }
    }
    return mask;
}

// PCI interrupt acknowledge address of the 8259 from residual data, 0 to poll.
uint32_t prep_residual_isapic_addr() {
    if (!g_res) return 0;
    const prep_device* pic = prep_residual_find_device(~0u, PREP_BASE_SYSTEM, PREP_SUB_PIC, PREP_IF_ISA_PIC, 0);
    uint32_t len = 0;
    const uint8_t* pkt = prep_device_vendor_pkt(pic, PREP_PKT_ADDRESS, &len);
    if (!pkt || len < 4u + 16u) return 0;
    // 32-bit system address of length 1
    if (pkt[4] != 3u || pkt[5] != 32u || get_le32(pkt + 4u + 12u) != 1u) return 0;
    return get_le32(pkt + 4u + 4u);
}

// =========================================================================
// PReP Board PCI IRQ Routing Tables & Intel 82378 SIO Programming
// (ported from René Rebe's arch/powerpc/platforms/prep/pci.c)
// =========================================================================
struct PrepBoard {
    uint8_t        id;
    const char*    name;
    const uint8_t* map;
    uint32_t       map_len;
    const uint8_t* routes;
    uint32_t       routes_len;
    uint16_t       level; // level IRQs, 0: those routed
};

// Motorola PowerStack Series E (0x20)
constexpr uint8_t kCometMap[] = {
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    3, // slot 12 - SCSI
    0,
    1, // slot 14 - Ethernet
    0,
    1, // slot 16 - PCI slot 1
    2, // slot 17 - PCI slot 2
    3, // slot 18 - PCI slot 3
    4, // slot 19 - PCI bridge
};
constexpr uint8_t kCometRoutes[] = {0, 10, 11, 14, 15};

// Motorola PowerStack Blackhawk (0x40)
constexpr uint8_t kBlackhawkMap[] = {
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    3, // slot 12 - SCSI
    0,
    1, // slot 14 - Ethernet
    0,
    1, // slot P7
    2, // slot P6
    3, // slot P5
};
constexpr uint8_t kBlackhawkRoutes[] = {0, 9, 11, 15, 15};

// Motorola PowerStack II Pro3000 Omaha (0x50)
constexpr uint8_t kOmahaMap[] = {
    0, 0,
    3, // slot 2 - Winbond EIDE
    0, 0, 0,
    1, // slot 6 - PCI slot 1
    2, // slot 7 - PCI slot 2
    3, // slot 8 - PCI slot 3
    4, // slot 9 - PCI slot 4
    0, 0, 0, 0, 0, 0,
    1, // slot 16 - PCI slot 1
    2, // slot 17 - PCI slot 2
    3, // slot 18 - PCI slot 3
    4, // slot 19 - PCI slot 4
};
constexpr uint8_t kOmahaRoutes[] = {0, 9, 11, 14, 15};

// Motorola PowerStack II Pro4000 Utah (0x60)
constexpr uint8_t kUtahMap[] = {
    0, 0,
    5, // slot 2 - SCSI - NCR825A
    0,
    3, // slot 4 - Ethernet - DEC2114x
    0,
    2, // slot 6 - PCI slot 1
    3, // slot 7 - PCI slot 2
    5, // slot 8 - PCI slot 3
    5, // slot 9 - PCI bridge
    0, 0,
    5, // slot 12 - SCSI - NCR825A
    0,
    3, // slot 14 - Ethernet
    0,
    2, 3, 5,
};
constexpr uint8_t kUtahRoutes[] = {0, 9, 10, 11, 14, 15};

// Motorola PowerStack Series EX (0xA0)
constexpr uint8_t kComet2Map[] = {
    0, 0,
    3, // slot 2 - SCSI - NCR825A
    0,
    1, // slot 4 - Ethernet - DEC2104X
    0,
    1, // slot 6 - PCI slot 1
    2, // slot 7 - PCI slot 2
    3, // slot 8 - PCI slot 3
    4, // slot 9 - PCI bridge
    0, 0,
    3, // slot 12 - SCSI - NCR825A
    0,
    1, // slot 14 - Ethernet - DEC2104X
    0,
    1, // slot 16 - PCI slot 1
    2, // slot 17 - PCI slot 2
    3, // slot 18 - PCI slot 3
    4, // slot 19 - PCI bridge
};
constexpr uint8_t kComet2Routes[] = {0, 10, 11, 14, 15};

// IBM 6015/7020 Sandalfoot/Sandalbow (0xFC)
constexpr uint8_t kIbm6015Map[] = {
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    1, 2, 2, 1, 1, 0, 2, 0, 0, 0, 2,
};
constexpr uint8_t kIbm6015Routes[] = {0, 13, 15, 15, 15};

// IBM ThinkPad 850/860 Nobis (0xFF)
constexpr uint8_t kNobisMap[] = {
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    3, // slot 12
};
constexpr uint8_t kNobisRoutes[] = {0, 13, 13, 13, 13};

// IBM 7248, PowerSeries 830/850 Carolina (0xF0..0xF7)
constexpr uint8_t kIbm8xxMap[] = {
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    0, // slot 11 - FireCoral
    4, // slot 12 - Ethernet
    2, // slot 13 - PCI slot 2
    2, // slot 14 - S3 video
    0, // slot 15 - onboard SCSI
    3, // slot 16 - NCR 53C810, RS/6000 only
    0,
    2, // slot 18 - PCI slot 2
    0, 0, 0,
    2, // slot 22 - PCI slot 1
};
constexpr uint8_t kIbm8xxRoutes[] = {0, 15, 15, 15, 15};

constexpr PrepBoard kPrepMotBoards[] = {
    {0x20u, "Powerstack (Series E)",        kCometMap,     sizeof(kCometMap),     kCometRoutes,     sizeof(kCometRoutes),     0u},
    {0x40u, "Blackhawk (Powerstack)",       kBlackhawkMap, sizeof(kBlackhawkMap), kBlackhawkRoutes, sizeof(kBlackhawkRoutes), 0u},
    {0x50u, "Omaha (PowerStack II Pro3000)", kOmahaMap,    sizeof(kOmahaMap),     kOmahaRoutes,     sizeof(kOmahaRoutes),     0u},
    {0x60u, "Utah (Powerstack II Pro4000)", kUtahMap,      sizeof(kUtahMap),      kUtahRoutes,      sizeof(kUtahRoutes),      0u},
    {0xA0u, "Powerstack (Series EX)",       kComet2Map,    sizeof(kComet2Map),    kComet2Routes,    sizeof(kComet2Routes),    0u},
};

// IRQs 13 and 15 level, Carolina also 10, rest edge.
constexpr PrepBoard kPrepIbmBoards[] = {
    {0xFCu, "IBM 6015/7020 (Sandalfoot/Sandalbow)",   kIbm6015Map, sizeof(kIbm6015Map), kIbm6015Routes, sizeof(kIbm6015Routes), 0xA000u},
    {0xFFu, "IBM Thinkpad 850/860",                   kNobisMap,   sizeof(kNobisMap),   kNobisRoutes,   sizeof(kNobisRoutes),   0xA000u},
    {0xF0u, "IBM 7248, PowerSeries 830/850 (Carolina)", kIbm8xxMap, sizeof(kIbm8xxMap), kIbm8xxRoutes,  sizeof(kIbm8xxRoutes),  0xA400u},
};

const PrepBoard* g_board = nullptr;

const PrepBoard* prep_match_board(const PrepBoard* boards, size_t n, uint8_t id) {
    for (size_t i = 0; i < n; ++i) {
        if (boards[i].id == id) return &boards[i];
    }
    return nullptr;
}

int prep_find_sio() {
    for (uint8_t slot = 0; slot < 32u; ++slot) {
        if (pci_read32(0, slot, 0, 0x00) == 0x04848086u) { // Intel 82378 SIO (8086:0484)
            return static_cast<int>(slot);
        }
    }
    return -1;
}

void prep_route_board_irqs(uint16_t level) {
    if (!g_board) return;
    if (level == 0u) {
        for (uint32_t i = 1u; i < g_board->routes_len && i <= 4u; ++i) {
            level |= static_cast<uint16_t>(1u << g_board->routes[i]);
        }
    }
    isa_outb(kIsa8259MElcr, static_cast<uint8_t>(level & 0xFFu));
    isa_outb(kIsa8259SElcr, static_cast<uint8_t>(level >> 8));

    const int sio = prep_find_sio();
    if (sio < 0) return;
    const uint8_t sio_slot = static_cast<uint8_t>(sio);
    for (uint32_t i = 1u; i < g_board->routes_len && i <= 4u; ++i) {
        pci_write8(0, sio_slot, 0, static_cast<uint16_t>(kSioPirqRoute + i - 1u), g_board->routes[i]);
    }
    const uint8_t pcicon = pci_read8(0, sio_slot, 0, kSioPcicon);
    pci_write8(0, sio_slot, 0, kSioPcicon, static_cast<uint8_t>(pcicon | kSioPciconIackEn));
}

int prep_board_pci_irq(uint8_t bus, uint8_t slot) {
    if (!g_board) return -1;
    uint8_t cur_bus = bus;
    uint8_t cur_slot = slot;
    for (int hops = 0; cur_bus > 0u && hops < 4; ++hops) {
        bool found = false;
        for (uint8_t pb = 0; pb < cur_bus && !found; ++pb) {
            for (uint8_t ps = 0; ps < 32u && !found; ++ps) {
                const uint32_t id0 = pci_read32(pb, ps, 0, 0x00);
                if ((id0 & 0xFFFFu) == 0xFFFFu || (id0 & 0xFFFFu) == 0x0000u) continue;
                const uint8_t mf = (pci_read8(pb, ps, 0, 0x0Eu) & 0x80u) ? 8u : 1u;
                for (uint8_t pf = 0; pf < mf; ++pf) {
                    const uint32_t id = (pf == 0u) ? id0 : pci_read32(pb, ps, pf, 0x00);
                    if ((id & 0xFFFFu) == 0xFFFFu || (id & 0xFFFFu) == 0x0000u) continue;
                    if ((pci_read8(pb, ps, pf, 0x0Eu) & 0x7Fu) != 1u) continue;
                    const uint8_t sec = pci_read8(pb, ps, pf, 0x19u);
                    if (sec == cur_bus) {
                        cur_bus = pb;
                        cur_slot = ps;
                        found = true;
                        break;
                    }
                }
            }
        }
        if (!found) break;
    }
    if (cur_bus != 0u || cur_slot >= g_board->map_len) return -1;
    const uint8_t line = g_board->map[cur_slot];
    if (line == 0u || line >= g_board->routes_len) return -1;
    return static_cast<int>(g_board->routes[line]);
}

uint32_t prep_pci_route_irq(uint8_t bus, uint8_t slot, uint8_t func, uint8_t pin, uint8_t legacy_irq) {
    if (pin == 0u || pin > 4u) return 0u;
    int irq = -1;
    if (g_res) irq = prep_residual_pci_irq(bus, slot, func, pin);
    if (irq < 0) irq = prep_board_pci_irq(bus, slot);
    if (irq > 0 && irq < 16) return static_cast<uint32_t>(irq);
    if (irq == 0) return 0u;
    return (legacy_irq > 0u && legacy_irq < 16u) ? legacy_irq : 0u;
}

void prep_fixup_bus0_pci_irqs() {
    for (uint8_t slot = 0; slot < 32u; ++slot) {
        const uint32_t id0 = pci_read32(0, slot, 0, 0x00);
        if ((id0 & 0xFFFFu) == 0xFFFFu || (id0 & 0xFFFFu) == 0x0000u) continue;
        const uint8_t mf = (pci_read8(0, slot, 0, 0x0Eu) & 0x80u) ? 8u : 1u;
        for (uint8_t func = 0; func < mf; ++func) {
            const uint32_t id = (func == 0u) ? id0 : pci_read32(0, slot, func, 0x00);
            if ((id & 0xFFFFu) == 0xFFFFu || (id & 0xFFFFu) == 0x0000u) continue;
            const uint8_t pin = pci_read8(0, slot, func, 0x3Du); // PCI_INTERRUPT_PIN
            if (pin == 0u) continue;
            int irq = -1;
            if (g_res) irq = prep_residual_pci_irq(0, slot, func, pin);
            if (irq < 0) irq = prep_board_pci_irq(0, slot);
            if (irq < 0) continue;
            if (irq == 0 || irq >= 16) {
                pci_write8(0, slot, func, 0x3Cu, 0xFFu); // PCI_INTERRUPT_LINE
            } else {
                pci_write8(0, slot, func, 0x3Cu, static_cast<uint8_t>(irq));
            }
        }
    }
}

void prep_init_pci_irqs() {
    if (g_vendor == PrepVendor::kMotorola) {
        const uint8_t type = static_cast<uint8_t>(isa_inb(PREP_MOT_CPUTYPE_REG) & 0xF0u);
        g_board = prep_match_board(kPrepMotBoards, sizeof(kPrepMotBoards) / sizeof(kPrepMotBoards[0]), type);
        if (!g_board) g_board = &kPrepMotBoards[1]; // Assume Blackhawk for unknown Motorola boards
        prep_route_board_irqs(g_board->level);
    } else {
        uint8_t planar = g_ibm_planar;
        if (planar >= 0xF0u && planar <= 0xF7u) planar = 0xF0u; // All Carolina variants share routing
        g_board = prep_match_board(kPrepIbmBoards, sizeof(kPrepIbmBoards) / sizeof(kPrepIbmBoards[0]), planar);
        if (g_board) {
            prep_route_board_irqs(g_board->level);
        } else if (g_res) {
            const uint16_t level = prep_residual_irq_level_mask();
            isa_outb(kIsa8259MElcr, static_cast<uint8_t>(isa_inb(kIsa8259MElcr) | (level & 0xFFu)));
            isa_outb(kIsa8259SElcr, static_cast<uint8_t>(isa_inb(kIsa8259SElcr) | (level >> 8)));
        }
    }

    prep_fixup_bus0_pci_irqs();

    // Determine 8259 PCI INTACK address (from platforms/prep/setup.c prep_init_IRQ).
    uint32_t intack = 0;
    if (g_res) {
        intack = prep_residual_isapic_addr();
    } else {
        const uint32_t host_id = pci_read32(0, 0, 0, 0x00);
        // Raven (1057:4801) and Hawk (1057:4803) have a different int-ack address; poll them.
        if (host_id != 0x48011057u && host_id != 0x48031057u) {
            intack = PREP_PCI_INTACK;
        }
    }
    // Only use direct INTACK if it falls inside our mapped I/O BAT windows (DBAT1/2/3).
    if ((intack >= 0x80000000u && intack < 0x90000000u) ||
        (intack >= 0xB0000000u && intack < 0xD0000000u)) {
        g_intack_addr = intack;
    } else {
        g_intack_addr = 0u;
    }
}

// =========================================================================
// PReP NVRAM (MK48T59 on Motorola) & RTC (MC146818 on IBM, MK48T59 on Motorola)
// =========================================================================
struct PrepNvramHeader {
    uint16_t size;
    uint8_t  version;
    uint8_t  revision;
    uint16_t crc1;
    uint16_t crc2;
    uint8_t  last_os;
    uint8_t  endian;
    uint8_t  os_area_usage;
    uint8_t  pm_mode;
    uint8_t  restart_block[32];
    uint8_t  security[72];
    uint8_t  error_log[2][40];
    uint32_t ge_address;
    uint32_t ge_length;
};
static_assert(sizeof(PrepNvramHeader) == 204u);

uint8_t nvram_read(uint32_t addr) {
    isa_outb(PREP_NVRAM_AS0, static_cast<uint8_t>(addr & 0xFFu));
    isa_outb(PREP_NVRAM_AS1, static_cast<uint8_t>((addr >> 8) & 0xFFu));
    return isa_inb(PREP_NVRAM_DATA);
}

// Look up a variable in the PReP NVRAM global environment area (from arch/powerpc/boot/prep.c).
bool prep_nvram_get_var(const char* name, char* out, size_t out_len) {
    if (!name || !out || out_len == 0u) return false;
    PrepNvramHeader hdr{};
    auto* p = reinterpret_cast<uint8_t*>(&hdr);
    for (uint32_t i = 0; i < sizeof(hdr); ++i) p[i] = nvram_read(i);

    uint32_t nv_size = (g_res && g_res->vpd.nvram_size) ? g_res->vpd.nvram_size : kPrepNvramMax;
    if (nv_size > 0x10000u) nv_size = 0x10000u;
    if (!hdr.ge_length || hdr.ge_address < sizeof(hdr) ||
        hdr.ge_length > nv_size || hdr.ge_address > nv_size - hdr.ge_length) {
        return false;
    }

    size_t namelen = 0;
    while (name[namelen] != '\0') ++namelen;

    uint32_t pos = 0;
    while (pos < hdr.ge_length) {
        bool match = true;
        size_t m = 0;
        while (pos < hdr.ge_length) {
            const uint8_t ch = nvram_read(hdr.ge_address + pos++);
            if (ch == '\0') {
                match = false;
                break;
            }
            if (m < namelen) {
                if (ch != static_cast<uint8_t>(name[m])) match = false;
                ++m;
            } else if (m == namelen) {
                if (ch == '=' && match) {
                    size_t dst = 0;
                    while (pos < hdr.ge_length) {
                        const uint8_t vc = nvram_read(hdr.ge_address + pos++);
                        if (vc == '\0') break;
                        if (dst + 1u < out_len) out[dst++] = static_cast<char>(vc);
                    }
                    out[dst] = '\0';
                    return dst > 0u;
                }
                match = false;
                ++m;
            }
        }
    }
    return false;
}

uint8_t cmos_read(uint8_t reg) {
    isa_outb(hw::kCmosIndex, reg);
    return isa_inb(hw::kCmosData);
}

uint64_t prep_rtc_read() {
    if (g_vendor == PrepVendor::kMotorola) {
        uint8_t sec = 0, min = 0, hour = 0, day = 0, mon = 0, yr = 0;
        for (int i = 0; i < 8; ++i) {
            sec  = nvram_read(0x1FF9u) & 0x7Fu;
            min  = nvram_read(0x1FFAu) & 0x7Fu;
            hour = nvram_read(0x1FFBu) & 0x3Fu;
            day  = nvram_read(0x1FFDu) & 0x3Fu;
            mon  = nvram_read(0x1FFEu) & 0x1Fu;
            yr   = nvram_read(0x1FFFu);
            if (sec == (nvram_read(0x1FF9u) & 0x7Fu)) break;
        }
        uint32_t year = hal::bcd_to_bin(yr);
        year += (year < 70u) ? 2000u : 1900u;
        return hal::civil_to_unix(year, hal::bcd_to_bin(mon), hal::bcd_to_bin(day),
                                  hal::bcd_to_bin(hour), hal::bcd_to_bin(min), hal::bcd_to_bin(sec));
    }

    // IBM PReP: MC146818 CMOS RTC at 0x70 / 0x71
    uint8_t sec = 0, min = 0, hour = 0, day = 0, mon = 0, yr = 0;
    for (int i = 0; i < 8; ++i) {
        sec  = cmos_read(hw::kRtcSeconds);
        min  = cmos_read(hw::kRtcMinutes);
        hour = cmos_read(hw::kRtcHours);
        day  = cmos_read(hw::kRtcDay);
        mon  = cmos_read(hw::kRtcMonth);
        yr   = cmos_read(hw::kRtcYear);
        if (sec == cmos_read(hw::kRtcSeconds)) break;
    }
    const bool bin = (cmos_read(hw::kRtcRegB) & hw::kRtcBBinary) != 0u;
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
    return g_clock.now(prep_rtc_read, timer_now(), static_cast<uint32_t>(g_timebase_hz));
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

void copy_vector_code(uintptr_t vec_addr, const char* start, const char* end) {
    const size_t len = static_cast<size_t>(end - start);
    const uintptr_t va = kPhysMapBase + vec_addr;
    memcpy(reinterpret_cast<void*>(va), start, len);
    for (size_t i = 0; i < len + 32u; i += 32u) {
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

    // IBAT0/DBAT0: [0x40000000, 0x50000000) -> [0, 256 MiB) RAM, Supv RW
    const uint32_t bat0u = 0x40001FFEu, bat0l = 0x00000002u;
    // DBAT1: [0x80000000, 0x90000000) 256 MiB PReP ISA/PCI I/O, CI+G, Supv RW
    const uint32_t bat1u = 0x80001FFEu, bat1l = 0x8000002Au;
    // DBAT2: [0xC0000000, 0xD0000000) 256 MiB PReP PCI Memory window, CI+G, Supv RW
    const uint32_t bat2u = 0xC0001FFEu, bat2l = 0xC000002Au;
    // DBAT3: [0xB0000000, 0xC0000000) 256 MiB PReP PCI IntAck (0xBFFFFFF0), CI+G, Supv RW
    const uint32_t bat3u = 0xB0001FFEu, bat3l = 0xB000002Au;

    asm volatile(
        "mtibatl 0, %0; mtibatu 0, %1\n"
        "mtdbatl 0, %0; mtdbatu 0, %1\n"
        "mtdbatl 1, %2; mtdbatu 1, %3\n"
        "mtdbatl 2, %4; mtdbatu 2, %5\n"
        "mtdbatl 3, %6; mtdbatu 3, %7\n"
        "isync\n"
        : : "r"(bat0l), "r"(bat0u), "r"(bat1l), "r"(bat1u),
            "r"(bat2l), "r"(bat2u), "r"(bat3l), "r"(bat3u));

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
    // PowerPC 604/603 have no tlbia: flush all 128 TLB sets with tlbie.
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
// Dual 8259A PIC (cascade init, mask/unmask, INTACK/poll ack, EOI)
// =========================================================================
void i8259_init() {
    isa_outb(0xA1u, 0xFFu);
    isa_outb(0x21u, 0xFFu);

    // Master 8259A: ICW1..ICW4 (vector base 0, cascade on IRQ2, 8086 mode)
    isa_outb(0x20u, 0x11u);
    isa_outb(0x21u, 0x00u);
    isa_outb(0x21u, 0x04u);
    isa_outb(0x21u, 0x01u);

    // Slave 8259A: ICW1..ICW4 (vector base 8, cascade identity 2, 8086 mode)
    isa_outb(0xA0u, 0x11u);
    isa_outb(0xA1u, 0x08u);
    isa_outb(0xA1u, 0x02u);
    isa_outb(0xA1u, 0x01u);

    udelay_busy(100);

    // Always select ISR for reads on command ports
    isa_outb(0x20u, 0x0Bu);
    isa_outb(0xA0u, 0x0Bu);

    // Keep all IRQs masked except internal cascade (IRQ2 on master)
    g_pic_mask_master = static_cast<uint8_t>(0xFFu & ~(1u << 2));
    g_pic_mask_slave = 0xFFu;
    isa_outb(0xA1u, g_pic_mask_slave);
    isa_outb(0x21u, g_pic_mask_master);
}

int i8259_ack_irq() {
    int irq = -1;
    if (g_intack_addr != 0u) {
        irq = static_cast<int>(*reinterpret_cast<const volatile uint8_t*>(g_intack_addr));
        asm volatile("eieio" ::: "memory");
    } else {
        // Poll master 8259A via OCW3 (0x0C)
        isa_outb(0x20u, 0x0Cu);
        const uint8_t p1 = isa_inb(0x20u);
        if ((p1 & 0x80u) == 0u) return -1;
        irq = static_cast<int>(p1 & 0x07u);
        if (irq == 2) {
            isa_outb(0xA0u, 0x0Cu);
            const uint8_t p2 = isa_inb(0xA0u);
            if ((p2 & 0x80u) == 0u) {
                isa_outb(0x20u, 0x20u);
                return -1;
            }
            irq = static_cast<int>((p2 & 0x07u) + 8u);
        }
    }

    if (irq == 7) {
        if (g_intack_addr == 0u) isa_outb(0x20u, 0x0Bu);
        if ((isa_inb(0x20u) & 0x80u) == 0u) return -1;
    } else if (irq == 15) {
        if (g_intack_addr == 0u) isa_outb(0xA0u, 0x0Bu);
        if ((isa_inb(0xA0u) & 0x80u) == 0u) {
            isa_outb(0x20u, 0x20u);
            return -1;
        }
    } else if (irq < 0 || irq >= 16) {
        return -1;
    }
    return irq;
}

void i8259_mask_and_ack(uint32_t irq) {
    if (irq >= 8u && irq < 16u) {
        g_pic_mask_slave |= static_cast<uint8_t>(1u << (irq - 8u));
        (void)isa_inb(0xA1u);
        isa_outb(0xA1u, g_pic_mask_slave);
        isa_outb(0xA0u, 0x20u);
        isa_outb(0x20u, 0x20u);
    } else if (irq < 8u) {
        g_pic_mask_master |= static_cast<uint8_t>(1u << irq);
        (void)isa_inb(0x21u);
        isa_outb(0x21u, g_pic_mask_master);
        isa_outb(0x20u, 0x20u);
    }
}

bool irq_enable(hal::IrqId irq) {
    if (irq >= 16u || irq == 2u) return false;
    if (irq < 8u) {
        g_pic_mask_master &= static_cast<uint8_t>(~(1u << irq));
        isa_outb(0x21u, g_pic_mask_master);
    } else {
        g_pic_mask_master &= static_cast<uint8_t>(~(1u << 2));
        g_pic_mask_slave &= static_cast<uint8_t>(~(1u << (irq - 8u)));
        isa_outb(0xA1u, g_pic_mask_slave);
        isa_outb(0x21u, g_pic_mask_master);
    }
    return true;
}

constexpr uint32_t kMsrVec = 1u << 25;
constexpr uint32_t kMsrSe  = 0x400u;
constexpr uint32_t kMsrPow = 1u << 18;
constexpr uint32_t kMsrEe  = 1u << 15;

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

// Signetics 87c750 power off via Utah PM1 (port 0x82A), from René Rebe's platforms/prep/setup.c.
[[noreturn]] void shutdown() {
    if (g_vendor == PrepVendor::kIbm) {
        const uint32_t bytenum = 21u - 20u;
        const uint8_t byte1 = static_cast<uint8_t>(0x10u | (1u << 2) | ((bytenum >> 1) & 0x3u));
        const uint8_t byte2 = static_cast<uint8_t>(0x10u | ((bytenum & 0x1u) << 3) | (5u & 0x7u));
        isa_outb(kPrepIbmPm1, byte1);
        udelay_busy(100);
        isa_outb(kPrepIbmPm1, byte2);
        udelay_busy(100);
    }
    halt();
}

// Soft reset through System Control Port A (0x92), from René Rebe's platforms/prep/setup.c.
[[noreturn]] void reboot() {
    const uint8_t v = isa_inb(kPrepSp92);
    isa_outb(kPrepSp92, static_cast<uint8_t>(v & ~1u));
    isa_outb(kPrepSp92, static_cast<uint8_t>(v | 1u));
    halt();
}

void wait_for_interrupt() {
    uint32_t msr = 0, trap_top = 0;
    asm volatile("mfmsr %0" : "=r"(msr));
    // Note: PowerPC 604 does not implement MSR[POW]; enable EE and wait in place until DEC fires.
    asm volatile("mfsprg %0, 2; mtsprg 2, 1; sync; mtmsr %1; isync; mtmsr %2; isync; mtsprg 2, %0"
                 : "=&r"(trap_top) : "r"(msr | kMsrEe), "r"(msr & ~kMsrEe) : "memory");
}

uint32_t normalize_hz(uint32_t val) {
    return (val != 0u && val <= 1024u) ? (val * 1'000'000u) : val;
}

void parse_prep_platform() {
    if (prep_residual_len >= __builtin_offsetof(prep_residual, total_memory)) {
        g_res = reinterpret_cast<const prep_residual*>(prep_residual_copy);
        g_res_len = prep_residual_len;
        prep_residual_pci_cfg();
    }

    // Memory sizing: MPC105/106/107 -> residual total_memory -> OF /memory -> 128 MiB default.
    uint32_t mem = mpc10x_mem_size();
    if (!mem && g_res && g_res->total_memory >= 16u * 1024u * 1024u) mem = g_res->total_memory;
    if (!mem && prep_of_mem_reg[1] >= 16u * 1024u * 1024u) mem = prep_of_mem_reg[1];
    if (mem >= 16u * 1024u * 1024u) {
        g_ram_size = mem > 0x80000000u ? 0x80000000u : mem; // I/O above
    }

    // Timebase frequency: OF /cpus/<cpu>/timebase-frequency -> residual VPD bus_hz / divisor.
    if (prep_of_tb_hz >= 1'000'000u && prep_of_tb_hz <= 200'000'000u) {
        g_timebase_hz = prep_of_tb_hz;
    } else if (g_res) {
        const uint32_t bus = normalize_hz(g_res->vpd.processor_bus_hz);
        if (bus != 0u) {
            const uint32_t div = g_res->vpd.time_base_divisor ? g_res->vpd.time_base_divisor : 4000u;
            g_timebase_hz = (static_cast<uint64_t>(bus) * 1000ULL) / div;
        }
    }

    // Vendor identification: IBM vs Motorola PowerStack (from platforms/prep/setup.c).
    if (g_res && g_res->vpd.printable_model[0] == 'I' &&
        g_res->vpd.printable_model[1] == 'B' && g_res->vpd.printable_model[2] == 'M') {
        g_vendor = PrepVendor::kIbm;
    } else if (prep_of_model[0] == 'I' && prep_of_model[1] == 'B' && prep_of_model[2] == 'M') {
        g_vendor = PrepVendor::kIbm;
    } else if (g_res && g_res->vpd.firmware_supplier == PREP_FW_MOTOROLA) {
        g_vendor = PrepVendor::kMotorola;
    } else {
        // QEMU -M 40p is IBM RS/6000 7020 (40p)
        g_vendor = PrepVendor::kIbm;
    }

    // Enable L2 cache per René Rebe's platforms/prep/setup.c (IBM planar ID or Motorola reference).
    if (g_vendor == PrepVendor::kIbm) {
        g_ibm_planar = isa_inb(kPrepIbmPlanar);
        const uint8_t l2 = ((g_ibm_planar >= 0xF0u && g_ibm_planar <= 0xF7u) ||
                            (g_ibm_planar >= 0xD1u && g_ibm_planar <= 0xD5u))
                               ? 0xC0u
                               : 0x03u;
        isa_outb(kPrepSysctl, static_cast<uint8_t>(isa_inb(kPrepSysctl) | l2));
    } else {
        isa_outb(kPrepSysctl, static_cast<uint8_t>(isa_inb(kPrepSysctl) | 0x03u));
    }

    // Fallback to PReP NVRAM global environment bootargs if OF /chosen did not supply any.
    if (hal_bootargs[0] == '\0') {
        (void)prep_nvram_get_var("bootargs", hal_bootargs, 256u);
    }

    // Stop onboard DEC 21x4x Tulip if Motorola PPCBug netboot left DMA active.
    if (g_vendor == PrepVendor::kMotorola && g_res &&
        (g_res->vpd.firmware_supports & PREP_FW_CONVENTIONAL)) {
        const uint32_t id = pci_read32(0, 14, 0, 0x00);
        const uint16_t did = static_cast<uint16_t>(id >> 16);
        if ((id & 0xFFFFu) == 0x1011u && (did == 0x0002u || did == 0x0009u || did == 0x0014u || did == 0x0019u)) {
            const uint32_t bar = pci_read32(0, 14, 0, 0x10);
            if (bar & 1u) mmio_w32_le(PREP_ISA_IO_BASE + (bar & ~3u), 1u);
        }
    }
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
        if (g_callbacks && g_callbacks->on_irq && (isa_inb(kPrepCom1Port + hw::kUartLsr) & hw::kUartLsrDr)) {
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
    // Enable BAT1/2/3 first so ISA/PCI I/O (0x80000000) is mapped before MPC10x/PCI/UART probes!
    const uint32_t bat1u = 0x80001FFEu, bat1l = 0x8000002Au;
    const uint32_t bat2u = 0xC0001FFEu, bat2l = 0xC000002Au;
    const uint32_t bat3u = 0xB0001FFEu, bat3l = 0xB000002Au;
    asm volatile(
        "mtdbatl 1, %0; mtdbatu 1, %1\n"
        "mtdbatl 2, %2; mtdbatu 2, %3\n"
        "mtdbatl 3, %4; mtdbatu 3, %5\n"
        "isync\n"
        : : "r"(bat1l), "r"(bat1u), "r"(bat2l), "r"(bat2u), "r"(bat3l), "r"(bat3u));

    parse_prep_platform();

    uint32_t pvr = 0;
    asm volatile("mfspr %0, 287" : "=r"(pvr));
    const uint16_t ver = static_cast<uint16_t>(pvr >> 16);
    g_is_603 = (ver == 3u || ver == 6u || ver == 7u);
    g_has_altivec = (ver == 0x000Cu || ver == 0x800Cu || (ver >= 0x8000u && ver <= 0x8004u));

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
    if (g_is_603) {
        copy_vector_code(0x1000, hal_603_itlb_miss, hal_603_itlb_miss_end);
        copy_vector_code(0x1100, hal_603_dlb_miss, hal_603_dlb_miss_end);
        copy_vector_code(0x1200, hal_603_dsb_miss, hal_603_dsb_miss_end);
    }

    init_ppc_mmu();

    // Initialize dual 8259A PIC cascade, program PReP board PCI IRQ routing & SIO, and init COM1.
    i8259_init();
    prep_init_pci_irqs();
    uart_init();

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

    const uint32_t mod_count = hal::fill_boot_modules(g_boot_modules);

    const hal::HalOps ops{
        .console_putc = console_putc,
        .console_write = console_write,
        .console_write_screen = nullptr,
        .timer_now = timer_now,
        .clock_source = []() -> const char* { return "prep-tb"; },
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
        .pci_route_irq = prep_pci_route_irq,
        .wait_for_interrupt = wait_for_interrupt,
    };

    hal::PhysAddr blk_mmio_phys = 0, net_mmio_phys = 0;
    hal::ieee1275::probe_legacy_virtio(pci_read32, pci_write32, 0, PREP_ISA_IO_BASE, &blk_mmio_phys, &net_mmio_phys);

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
        .console_phys = PREP_ISA_IO_BASE + kPrepCom1Port,
        .blk_mmio_phys = blk_mmio_phys,
        .net_mmio_phys = net_mmio_phys,
        .blk_io_port = 0,
        .net_io_port = 0,
        .blk_irq = 0,
        .net_irq = 0,
        .arch_name = "ppc",
        .platform_name = (g_vendor == PrepVendor::kMotorola) ? "prep-powerstack" : "prep-ibm",
        .dev_vbase = kUserVirtBase + kUserVirtSize,
        .dev_vsize = kDevAperture,
        .pci_io_phys = PREP_ISA_IO_BASE,
        .pci_mem_phys = PREP_ISA_MEM_BASE,
        .call_frame = 8,
        .phys_map_base = kPhysMapBase,
        .high_mem = g_ram_size > kDirectMap ? kDirectMap : 0u,
        .cmdline = hal_bootargs[0] ? hal_bootargs : nullptr,
    };

    kern_main(ops, boot);
}
