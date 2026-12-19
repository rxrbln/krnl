// Marvell Yukon-2 (sky2) PCIe Gigabit Ethernet driver (88E803x/88E805x/88E807x, incl. 88E8057 Optima)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "common/klog.h"
#include "drivers/nic.h"

namespace net {
namespace {

// --- Register Offsets (BAR0, 16 KiB MMIO) ---
constexpr uintptr_t kRegB0Ctst         = 0x0004; // Control/Status (16-bit)
constexpr uintptr_t kRegB0PowerCtrl    = 0x0007; // Power Control (8-bit)
constexpr uintptr_t kRegB0Imsk         = 0x000C; // Interrupt Mask (32-bit)
constexpr uintptr_t kRegB0HweImsk      = 0x0014; // Hardware Error IRQ Mask
constexpr uintptr_t kRegB0Y2SpIsrc2    = 0x001C; // Special IRQ Source 2 (read clears/acknowledges)
constexpr uintptr_t kRegB2Mac1         = 0x0100; // Port 0 MAC address (6 bytes)
constexpr uintptr_t kRegB2MacCfg       = 0x011A; // Bits 7:4 = chip revision
constexpr uintptr_t kRegB2ChipId       = 0x011B; // Chip ID (8-bit)
constexpr uintptr_t kRegB2E0           = 0x011C; // RAM size in 4 KiB units (0 on RAM-less chips)
constexpr uintptr_t kRegB2Y2ClkGate    = 0x011D; // Yukon-2 Clock Gating Control
constexpr uintptr_t kRegB2Y2ClkCtrl    = 0x0120; // Yukon-2 Clock Frequency Control (32-bit)
constexpr uintptr_t kRegB2TstCtrl1     = 0x0158; // Test Control 1 (config write unlock)
constexpr uintptr_t kPciDevReg1        = 0x0040; // Device Register 1 (PHY power/coma)

// Queue & Prefetch Unit bases
constexpr uintptr_t kRegB8QRegs        = 0x0400; // BMU queue registers base
constexpr uintptr_t kRegY2B8PrefRegs   = 0x0450; // Prefetch unit registers base
constexpr uintptr_t kRegB16RamRegs     = 0x0800; // RAM buffer registers base

constexpr uintptr_t kQueueR1           = 0x0000; // Port 0 RX queue
constexpr uintptr_t kQueueXa1          = 0x0280; // Port 0 TX async queue

constexpr uintptr_t kQCtr              = 0x0034; // Q_CSR (BMU Control/Status)
constexpr uintptr_t kQWm               = 0x0040; // Q_WM (BMU Watermark, 16-bit)

constexpr uintptr_t kPrefCtrl          = 0x0000; // Prefetch Unit Control
constexpr uintptr_t kPrefLastIdx       = 0x0004; // Prefetch Unit Last Index (16-bit)
constexpr uintptr_t kPrefAddrLo        = 0x0008; // Prefetch Unit List Addr Low
constexpr uintptr_t kPrefAddrHi        = 0x000C; // Prefetch Unit List Addr High
constexpr uintptr_t kPrefGetIdx        = 0x0010; // Prefetch Unit Get Index (16-bit, RO)
constexpr uintptr_t kPrefPutIdx        = 0x0014; // Prefetch Unit Put Index (16-bit, RW)

constexpr uintptr_t kRbStart           = 0x0000;
constexpr uintptr_t kRbEnd             = 0x0004;
constexpr uintptr_t kRbWp              = 0x0008;
constexpr uintptr_t kRbRp              = 0x000C;
constexpr uintptr_t kRbRxUtpp          = 0x0010;
constexpr uintptr_t kRbRxLtpp          = 0x0014;
constexpr uintptr_t kRbCtrl            = 0x0028;

// GMAC FIFO registers (Port 0)
constexpr uintptr_t kRegRxGmfCtrlT     = 0x0C48; // RX GMAC FIFO Control/Test
constexpr uintptr_t kRegRxGmfFlMsk     = 0x0C4C; // RX GMAC FIFO Flush Mask
constexpr uintptr_t kRegRxGmfFlThr     = 0x0C50; // RX GMAC FIFO Flush Threshold (16-bit)
constexpr uintptr_t kRegTxGmfCtrlT     = 0x0D48; // TX GMAC FIFO Control/Test

// Status BMU registers
constexpr uintptr_t kRegB28Y2AsfCtrl   = 0x0E68; // ASF Control/Status
constexpr uintptr_t kRegStatCtrl       = 0x0E80; // Status BMU Control
constexpr uintptr_t kRegStatLastIdx    = 0x0E84; // Status BMU Last Index (16-bit)
constexpr uintptr_t kRegStatAddrLo     = 0x0E88; // Status List Addr Low
constexpr uintptr_t kRegStatAddrHi     = 0x0E8C; // Status List Addr High
constexpr uintptr_t kRegStatTxIdxTh     = 0x0E98; // TX Index Threshold (16-bit)
constexpr uintptr_t kRegStatFifoWm      = 0x0EA0; // Status FIFO Watermark (8-bit)
constexpr uintptr_t kRegStatFifoIsrWm   = 0x0EA4; // Status FIFO ISR Watermark (8-bit)
constexpr uintptr_t kRegStatLevTimerIni = 0x0EB0; // Level Timer Init (32-bit)
constexpr uintptr_t kRegStatLevTimerCtl = 0x0EB8; // Level Timer Control (8-bit)
constexpr uintptr_t kRegStatTxTimerIni  = 0x0EC0; // TX Timer Init (32-bit)
constexpr uintptr_t kRegStatTxTimerCtl  = 0x0EC8; // TX Timer Control (8-bit)
constexpr uintptr_t kRegStatIsrTimerIni = 0x0ED0; // ISR Timer Init (32-bit)
constexpr uintptr_t kRegStatIsrTimerCtl = 0x0ED8; // ISR Timer Control (8-bit)

// GMAC / GPHY Control (Port 0)
constexpr uintptr_t kRegGmacCtrl       = 0x0F00;
constexpr uintptr_t kRegGphyCtrl       = 0x0F04;
constexpr uintptr_t kRegGmacIrqSrc     = 0x0F08;
constexpr uintptr_t kRegGmacIrqMsk     = 0x0F0C;
constexpr uintptr_t kRegGmacLinkCtrl   = 0x0F10;

// GMAC registers (Port 0 base 0x2800, 16-bit registers at stride 4)
constexpr uintptr_t kRegGmacBase       = 0x2800;
constexpr uintptr_t kGmGpStat          = 0x0000;
constexpr uintptr_t kGmGpCtrl          = 0x0004;
constexpr uintptr_t kGmTxCtrl          = 0x0008;
constexpr uintptr_t kGmRxCtrl          = 0x000C;
constexpr uintptr_t kGmTxParam         = 0x0014;
constexpr uintptr_t kGmSerialMode      = 0x0018;
constexpr uintptr_t kGmSrcAddr1L       = 0x001C;
constexpr uintptr_t kGmSrcAddr1M       = 0x0020;
constexpr uintptr_t kGmSrcAddr1H       = 0x0024;
constexpr uintptr_t kGmSrcAddr2L       = 0x0028;
constexpr uintptr_t kGmSrcAddr2M       = 0x002C;
constexpr uintptr_t kGmSrcAddr2H       = 0x0030;
constexpr uintptr_t kGmMcAddrH1        = 0x0034;
constexpr uintptr_t kGmMcAddrH2        = 0x0038;
constexpr uintptr_t kGmMcAddrH3        = 0x003C;
constexpr uintptr_t kGmMcAddrH4        = 0x0040;
constexpr uintptr_t kGmTxIrqMsk        = 0x0050;
constexpr uintptr_t kGmRxIrqMsk        = 0x0054;
constexpr uintptr_t kGmTrIrqMsk        = 0x0058;
constexpr uintptr_t kGmSmiCtrl         = 0x0080;
constexpr uintptr_t kGmSmiData         = 0x0084;

// --- Bit Definitions ---
constexpr uint8_t  kChipYukonXl        = 0xB3u;
constexpr uint8_t  kChipYukonEcU       = 0xB4u;
constexpr uint8_t  kChipYukonFe        = 0xB7u;
constexpr uint8_t  kChipYukonFeP       = 0xB8u;
constexpr uint8_t  kChipYukonUl2       = 0xBAu; // 88E8057 Ultra 2
constexpr uint8_t  kChipYukonOpt       = 0xBCu; // 88E8057 Optima
constexpr uint8_t  kChipYukonOpt2      = 0xBEu; // 88E8059 Optima 2

constexpr uint8_t  kCsRstSet           = 0x01u;
constexpr uint8_t  kCsRstClr           = 0x02u;
constexpr uint8_t  kCsMrstClr          = 0x08u;
constexpr uint32_t kY2ClkDivDis        = 1u << 0;
constexpr uint8_t  kTstCfgWriteOff     = 0x01u;
constexpr uint8_t  kTstCfgWriteOn      = 0x02u;

constexpr uint32_t kY2IsStatBmu        = 1u << 30;
constexpr uint32_t kY2IsIrqMac1        = 1u << 1;
constexpr uint32_t kY2IsIrqPhy1        = 1u << 2;
constexpr uint32_t kY2IsBaseMask       = kY2IsStatBmu | kY2IsIrqMac1 | kY2IsIrqPhy1;

constexpr uint32_t kPrefRstSet         = 1u << 0;
constexpr uint32_t kPrefRstClr         = 1u << 1;
constexpr uint32_t kPrefOpOff          = 1u << 2;
constexpr uint32_t kPrefOpOn           = 1u << 3;

constexpr uint32_t kRbRstClr           = 1u << 1;
constexpr uint32_t kRbEnaOpMd          = 1u << 3;
constexpr uint32_t kRbEnaStfwd         = 1u << 5;

constexpr uint32_t kBmuRstSet          = 1u << 0;
constexpr uint32_t kBmuRstClr          = 1u << 1;
constexpr uint32_t kBmuOpOff           = 1u << 2;
constexpr uint32_t kBmuOpOn            = 1u << 3;
constexpr uint32_t kBmuFifoRst         = 1u << 4;
constexpr uint32_t kBmuFifoEna         = 1u << 5;
constexpr uint32_t kBmuFifoOpOn        = 1u << 7;
constexpr uint32_t kBmuStart           = 1u << 8;
constexpr uint32_t kBmuClrIrqChk       = 1u << 10;
constexpr uint32_t kBmuClrIrqPar       = 1u << 11;
constexpr uint32_t kBmuDisRxChksum     = 1u << 12;
constexpr uint32_t kBmuDisRxRssHash    = 1u << 14;
constexpr uint32_t kBmuWmPex           = 0x0080u;
constexpr uint32_t kBmuClrReset        = kBmuFifoRst | kBmuOpOff | kBmuRstClr;
constexpr uint32_t kBmuOperInit        = kBmuClrIrqPar | kBmuClrIrqChk | kBmuStart | kBmuFifoEna | kBmuOpOn;

constexpr uint32_t kPciY2Phy1Powd      = 1u << 26;
constexpr uint32_t kPciY2Phy1Coma      = 1u << 28;
constexpr uint8_t  kPcVauxEna          = 1u << 7;
constexpr uint8_t  kPcVccEna           = 1u << 5;
constexpr uint8_t  kPcVauxOff          = 1u << 2;
constexpr uint8_t  kPcVccOn            = 1u << 1;

constexpr uint32_t kGmfRstSet          = 1u << 0;
constexpr uint32_t kGmfRstClr          = 1u << 1;
constexpr uint32_t kGmfOperOn          = 1u << 3;
constexpr uint32_t kGmfRxFFlOn         = 1u << 7;
constexpr uint32_t kRxTruncOff         = 1u << 26; // RX_GMF_CTRL_T: Truncation Off
constexpr uint32_t kTxStfwEna          = 1u << 30; // TX_GMF_CTRL_T: Store-and-Forward On
// GMR_FS_ANY_ERR: flush bad/CRC/runt/jabber frames only (must NOT set bit 8 RX_OK / bit 9 BC / bit 10 MC!)
constexpr uint32_t kGmfRxFMask         = 0x000008DFu;

constexpr uint32_t kScStatRstSet       = 1u << 0;
constexpr uint32_t kScStatRstClr       = 1u << 1;
constexpr uint32_t kScStatOpOff        = 1u << 2;
constexpr uint32_t kScStatOpOn         = 1u << 3;
constexpr uint32_t kScStatClrIrq       = 1u << 4;
constexpr uint8_t  kTimStop            = 1u << 1;
constexpr uint8_t  kTimStart           = 1u << 2;

constexpr uint8_t  kGmcRstSet          = 1u << 0;
constexpr uint8_t  kGmcRstClr          = 1u << 1;
constexpr uint8_t  kGmcPauseOn         = 1u << 3;
constexpr uint8_t  kGmcLoopbOff        = 1u << 4;
constexpr uint16_t kGmlcRstSet         = 1u << 0;
constexpr uint16_t kGmlcRstClr         = 1u << 1;

constexpr uint8_t  kGpcRstSet          = 1u << 0;
constexpr uint8_t  kGpcRstClr          = 1u << 1;

constexpr uint16_t kGmGpsrLinkUp       = 1u << 12;

constexpr uint16_t kGmGpcrRxEna        = 1u << 11;
constexpr uint16_t kGmGpcrTxEna        = 1u << 12;

constexpr uint16_t kGmRxcrUcfEna       = 1u << 15;
constexpr uint16_t kGmRxcrMcfEna       = 1u << 14;
constexpr uint16_t kGmSmiBusy          = 1u << 3;
constexpr uint16_t kGmSmiReadValid     = 1u << 4;
constexpr uint16_t kGmSmiOpRead        = 1u << 5;

// Marvell Alaska PHY registers
constexpr uint16_t kPhyBmcr            = 0;
constexpr uint16_t kPhyBmsr            = 1;
constexpr uint16_t kPhyId1             = 2;
constexpr uint16_t kPhyAnar            = 4;
constexpr uint16_t kPhyGbcr            = 9;
constexpr uint16_t kPhyMarvCtrl        = 16;
constexpr uint16_t kPhyMarvExtAdr      = 22;

constexpr uint32_t kPciDevReg3         = 0x80u;
constexpr uint32_t kPciDevReg4         = 0x84u;
constexpr uint32_t kPciDevReg5         = 0x88u;
constexpr uint32_t kPciCfgReg1         = 0x90u;

// List Element (LE) opcodes & control flags
constexpr uint8_t  kLeCtrlEop          = 0x80u;
constexpr uint8_t  kLeOpPacket         = 0x41u;
constexpr uint8_t  kLeOpRxStat         = 0x60u;
constexpr uint8_t  kLeOpTxIndex        = 0x68u;
constexpr uint8_t  kLeHwOwner          = 0x80u;
constexpr uint32_t kGmrFsRxOk          = 1u << 8;

// Ring sizes (power of two; all DMA allocated below 4 GiB so single 32-bit LE per packet)
constexpr uint32_t kRxRing             = 64;
constexpr uint32_t kTxRing             = 64;
constexpr uint32_t kStatRing           = 256;
constexpr uint32_t kBufStride          = 2048;
constexpr uint32_t kRxBufLen           = 1536;

struct Sky2Le {
    uint32_t addr;
    uint16_t length;
    uint8_t  ctrl;
    uint8_t  opcode;
};
static_assert(sizeof(Sky2Le) == 8, "Yukon-2 LE must be 8 bytes");

struct Sky2StatusLe {
    uint32_t status;
    uint16_t length;
    uint8_t  css;
    uint8_t  opcode;
};
static_assert(sizeof(Sky2StatusLe) == 8, "Yukon-2 Status LE must be 8 bytes");

struct Sky2Dev {
    NicDev base{};
    uintptr_t mmio = 0;
    uint8_t  chip_id = 0;
    uint8_t  chip_rev = 0;
    bool     is_fe = false;

    volatile Sky2Le*       rx_ring = nullptr;
    volatile Sky2Le*       tx_ring = nullptr;
    volatile Sky2StatusLe* st_ring = nullptr;
    uint64_t rx_ring_pa = 0;
    uint64_t tx_ring_pa = 0;
    uint64_t st_ring_pa = 0;

    uint8_t* rx_bufs = nullptr;
    uint64_t rx_bufs_pa = 0;
    uint8_t* tx_bufs = nullptr;
    uint64_t tx_bufs_pa = 0;

    uint16_t rx_prod = 0;
    uint16_t rx_cons = 0;
    uint16_t tx_prod = 0;
    uint16_t tx_cons = 0;
    uint16_t st_idx  = 0;

    // Decoded RX ready queue (drained from status ring)
    uint16_t rx_buf_of[kRxRing]{};
    uint16_t ready_slot[kRxRing]{};
    uint16_t ready_len[kRxRing]{};
    uint16_t ready_head = 0;
    uint16_t ready_tail = 0;
};

inline uint8_t  r8(uintptr_t b, uintptr_t o)  { return *reinterpret_cast<const volatile uint8_t*>(b + o); }
inline uint16_t r16(uintptr_t b, uintptr_t o) { return abi::le16_to_cpu(*reinterpret_cast<const volatile uint16_t*>(b + o)); }
inline uint32_t r32(uintptr_t b, uintptr_t o) { return abi::le32_to_cpu(*reinterpret_cast<const volatile uint32_t*>(b + o)); }
inline void w8(uintptr_t b, uintptr_t o, uint8_t v)   { *reinterpret_cast<volatile uint8_t*>(b + o) = v; }
inline void w16(uintptr_t b, uintptr_t o, uint16_t v) { *reinterpret_cast<volatile uint16_t*>(b + o) = abi::cpu_to_le16(v); }
inline void w32(uintptr_t b, uintptr_t o, uint32_t v) { *reinterpret_cast<volatile uint32_t*>(b + o) = abi::cpu_to_le32(v); }

inline uint16_t gm_r16(uintptr_t b, uintptr_t reg) { return r16(b, kRegGmacBase + reg); }
inline void     gm_w16(uintptr_t b, uintptr_t reg, uint16_t v) { w16(b, kRegGmacBase + reg, v); }

inline uintptr_t q_addr(uintptr_t q, uintptr_t reg)    { return kRegB8QRegs + q + reg; }
inline uintptr_t pref_addr(uintptr_t q, uintptr_t reg) { return kRegY2B8PrefRegs + q + reg; }
inline uintptr_t rb_addr(uintptr_t q, uintptr_t reg)   { return kRegB16RamRegs + q + reg; }

uint32_t pci_cfg_read32(abi::IoRing& ring, uint32_t bdf, uint32_t reg) {
    uint32_t val = 0;
    abi::Sqe q = usr::make_sqe(abi::OpCode::kDevMap, 0, reinterpret_cast<uintptr_t>(&val), sizeof(val), 4, 115);
    q.aux[0] = bdf;
    q.aux[1] = reg;
    return usr::ring_call(ring, q) == 0 ? val : 0xFFFFFFFFu;
}

void pci_cfg_write_masked(abi::IoRing& ring, uint32_t bdf, uint32_t reg, uint32_t mask, uint32_t value) {
    abi::PciCfgWrite w{value, mask};
    abi::Sqe q = usr::make_sqe(abi::OpCode::kDevMap, 0, reinterpret_cast<uintptr_t>(&w), sizeof(w), abi::kDevMapPciCfgWrite, 116);
    q.aux[0] = bdf;
    q.aux[1] = reg;
    (void)usr::ring_call(ring, q);
}

void delay_spin(uint32_t loops) {
    for (uint32_t i = 0; i < loops; ++i) asm volatile("" ::: "memory");
}

bool gm_phy_write(uintptr_t b, uint16_t reg, uint16_t val) {
    gm_w16(b, kGmSmiData, val);
    // PHY address 0 (bits 15:11), reg address (bits 10:6), write op (bit 5 = 0)
    gm_w16(b, kGmSmiCtrl, static_cast<uint16_t>((reg & 0x1Fu) << 6));
    for (uint32_t i = 0; i < 10000u; ++i) {
        if ((gm_r16(b, kGmSmiCtrl) & kGmSmiBusy) == 0) return true;
        delay_spin(20);
    }
    return false;
}

bool gm_phy_read(uintptr_t b, uint16_t reg, uint16_t* out) {
    gm_w16(b, kGmSmiCtrl, static_cast<uint16_t>(kGmSmiOpRead | ((reg & 0x1Fu) << 6)));
    for (uint32_t i = 0; i < 10000u; ++i) {
        const uint16_t st = gm_r16(b, kGmSmiCtrl);
        if ((st & kGmSmiBusy) == 0 && (st & kGmSmiReadValid) != 0) {
            *out = gm_r16(b, kGmSmiData);
            return true;
        }
        delay_spin(20);
    }
    return false;
}

void init_prefetch(uintptr_t b, uintptr_t q, uint64_t pa, uint16_t last_idx) {
    w32(b, pref_addr(q, kPrefCtrl), kPrefRstSet);
    w32(b, pref_addr(q, kPrefCtrl), kPrefRstClr);
    w32(b, pref_addr(q, kPrefAddrHi), static_cast<uint32_t>(pa >> 32));
    w32(b, pref_addr(q, kPrefAddrLo), static_cast<uint32_t>(pa & 0xFFFFFFFFu));
    w16(b, pref_addr(q, kPrefLastIdx), last_idx);
    w32(b, pref_addr(q, kPrefCtrl), kPrefOpOn);
    (void)r32(b, pref_addr(q, kPrefCtrl));
}

void init_ram_buffer(uintptr_t b, uintptr_t q, uint32_t start, uint32_t end, bool is_rx) {
    w8(b, rb_addr(q, kRbCtrl), kRbRstClr);
    w32(b, rb_addr(q, kRbStart), start);
    w32(b, rb_addr(q, kRbEnd), end);
    w32(b, rb_addr(q, kRbWp), start);
    w32(b, rb_addr(q, kRbRp), start);
    if (is_rx) {
        const uint32_t space = end - start + 1u;
        const uint32_t tp = space - (space >> 2);
        w32(b, rb_addr(q, kRbRxUtpp), tp);
        w32(b, rb_addr(q, kRbRxLtpp), space >> 2);
    } else {
        w8(b, rb_addr(q, kRbCtrl), kRbEnaStfwd);
    }
    w8(b, rb_addr(q, kRbCtrl), kRbEnaOpMd);
    (void)r8(b, rb_addr(q, kRbCtrl));
}

void sky2_submit_rx(Sky2Dev* d, uint16_t ring_idx, uint16_t buf_idx) {
    const uint64_t pa = d->rx_bufs_pa + static_cast<uint64_t>(buf_idx) * kBufStride;
    d->rx_buf_of[ring_idx] = buf_idx;
    volatile Sky2Le& le = d->rx_ring[ring_idx];
    le.addr   = abi::cpu_to_le32(static_cast<uint32_t>(pa));
    le.length = abi::cpu_to_le16(static_cast<uint16_t>(kRxBufLen));
    le.ctrl   = 0;
    nic_mb();
    le.opcode = static_cast<uint8_t>(kLeOpPacket | kLeHwOwner);
}

// Drain completed RX & TX entries from the hardware Status BMU ring.
void sky2_poll_status(Sky2Dev* d) {
    bool moved = false;
    while (true) {
        volatile Sky2StatusLe& st = d->st_ring[d->st_idx];
        const uint8_t op = st.opcode;
        if ((op & kLeHwOwner) == 0) break;
        nic_mb();
        const uint32_t status = abi::le32_to_cpu(st.status);
        const uint16_t length = abi::le16_to_cpu(st.length);
        st.opcode = 0; // return entry to hardware
        d->st_idx = static_cast<uint16_t>((d->st_idx + 1u) & (kStatRing - 1u));
        moved = true;

        const uint8_t kind = op & static_cast<uint8_t>(~kLeHwOwner);
        if (kind == kLeOpRxStat) {
            const uint16_t ring_idx = d->rx_cons;
            const uint16_t buf_idx = d->rx_buf_of[ring_idx];
            d->rx_cons = static_cast<uint16_t>((d->rx_cons + 1u) & (kRxRing - 1u));
            const uint16_t count = static_cast<uint16_t>(status >> 16);
            const bool ok = (status & kGmfRxFMask) == 0 && (status & kGmrFsRxOk) != 0 &&
                            length == count && length >= 14u && length <= kRxBufLen;
            const uint16_t next_tail = static_cast<uint16_t>((d->ready_tail + 1u) & (kRxRing - 1u));
            if (ok && next_tail != d->ready_head) {
                d->ready_slot[d->ready_tail] = buf_idx;
                d->ready_len[d->ready_tail]  = length;
                d->ready_tail = next_tail;
            } else {
                if (!ok || next_tail == d->ready_head) ++d->base.rx_overflows;
                // Immediately recycle bad/overflowed RX slot into rx_prod
                sky2_submit_rx(d, d->rx_prod, buf_idx);
                d->rx_prod = static_cast<uint16_t>((d->rx_prod + 1u) & (kRxRing - 1u));
                nic_mb();
                w16(d->mmio, pref_addr(kQueueR1, kPrefPutIdx), d->rx_prod);
            }
        } else if (kind == kLeOpTxIndex) {
            d->tx_cons = static_cast<uint16_t>(status & (kTxRing - 1u));
        }
    }
    if (moved) {
        w32(d->mmio, kRegStatCtrl, kScStatClrIrq);
    }
}

void sky2_tx_frame(NicDev* self, abi::IoRing& ring, const uint8_t* frame, size_t len) {
    (void)ring;
    auto* d = reinterpret_cast<Sky2Dev*>(self);
    if (!frame || len == 0 || len > 1518u) return;

    sky2_poll_status(d);
    uint16_t next = static_cast<uint16_t>((d->tx_prod + 1u) & (kTxRing - 1u));
    for (uint32_t wait = 0; next == d->tx_cons && wait < 50000u; ++wait) {
        sky2_poll_status(d);
        d->tx_cons = static_cast<uint16_t>(r16(d->mmio, pref_addr(kQueueXa1, kPrefGetIdx)) & (kTxRing - 1u));
        if (next != d->tx_cons) break;
        delay_spin(10);
    }
    if (next == d->tx_cons) return; // TX ring full

    const uint16_t slot = d->tx_prod;
    uint8_t* dst = d->tx_bufs + static_cast<size_t>(slot) * kBufStride;
    nic_fast_copy(dst, frame, len);
    const size_t tx_len = len < 60u ? 60u : len;
    if (len < 60u) __builtin_memset(dst + len, 0, 60u - len);

    const uint64_t pa = d->tx_bufs_pa + static_cast<uint64_t>(slot) * kBufStride;
    volatile Sky2Le& le = d->tx_ring[slot];
    le.addr   = abi::cpu_to_le32(static_cast<uint32_t>(pa));
    le.length = abi::cpu_to_le16(static_cast<uint16_t>(tx_len));
    le.ctrl   = kLeCtrlEop;
    nic_mb();
    le.opcode = static_cast<uint8_t>(kLeOpPacket | kLeHwOwner);

    d->tx_prod = next;
    nic_mb();
    w16(d->mmio, pref_addr(kQueueXa1, kPrefPutIdx), d->tx_prod);
}

void sky2_tx_poll(NicDev* self) {
    auto* d = reinterpret_cast<Sky2Dev*>(self);
    sky2_poll_status(d);
}

bool sky2_rx_has_pending(const NicDev* self) {
    auto* d = const_cast<Sky2Dev*>(reinterpret_cast<const Sky2Dev*>(self));
    sky2_poll_status(d);
    return d->ready_head != d->ready_tail;
}

bool sky2_rx_pop(NicDev* self, const volatile uint8_t** frame_out, uint32_t* len_out, uint32_t* token_out) {
    auto* d = reinterpret_cast<Sky2Dev*>(self);
    sky2_poll_status(d);
    if (d->ready_head == d->ready_tail) return false;
    const uint16_t slot = d->ready_slot[d->ready_head];
    const uint16_t len  = d->ready_len[d->ready_head];
    d->ready_head = static_cast<uint16_t>((d->ready_head + 1u) & (kRxRing - 1u));
    *frame_out = d->rx_bufs + static_cast<size_t>(slot) * kBufStride;
    *len_out   = len;
    *token_out = slot;
    return true;
}

void sky2_rx_repost(NicDev* self, uint32_t token) {
    auto* d = reinterpret_cast<Sky2Dev*>(self);
    const uint16_t buf_idx = static_cast<uint16_t>(token & (kRxRing - 1u));
    sky2_submit_rx(d, d->rx_prod, buf_idx);
    d->rx_prod = static_cast<uint16_t>((d->rx_prod + 1u) & (kRxRing - 1u));
    nic_mb();
    w16(d->mmio, pref_addr(kQueueR1, kPrefPutIdx), d->rx_prod);
    ++d->base.rx_reposted;
}

int32_t sky2_set_promisc(NicDev* self, abi::IoRing&, bool on) {
    constexpr uint16_t filters = kGmRxcrUcfEna | kGmRxcrMcfEna;
    const uintptr_t mmio = reinterpret_cast<Sky2Dev*>(self)->mmio;
    const uint16_t ctrl = gm_r16(mmio, kGmRxCtrl);
    if (ctrl == 0xffffu) return abi::kErrIo;
    gm_w16(mmio, kGmRxCtrl, on ? ctrl & ~filters : ctrl | filters);
    return (gm_r16(mmio, kGmRxCtrl) & filters) == (on ? 0u : filters) ? abi::kErrOk : abi::kErrIo;
}

void sky2_ack_irq(NicDev* self) {
    auto* d = reinterpret_cast<Sky2Dev*>(self);
    const uint32_t isrc = r32(d->mmio, kRegB0Y2SpIsrc2);
    if (isrc & kY2IsStatBmu) w32(d->mmio, kRegStatCtrl, kScStatClrIrq);
    if (isrc & kY2IsIrqMac1) (void)r8(d->mmio, kRegGmacIrqSrc);
}

bool sky2_link_up(NicDev* self) {
    auto* d = reinterpret_cast<Sky2Dev*>(self);
    if ((gm_r16(d->mmio, kGmGpStat) & kGmGpsrLinkUp) != 0) return true;
    uint16_t bmsr = 0;
    if (gm_phy_read(d->mmio, kPhyBmsr, &bmsr) && (bmsr & 0x0004u) != 0) return true;
    return false;
}

void sky2_stop(NicDev* self, abi::IoRing& ring) {
    (void)ring;
    auto* d = reinterpret_cast<Sky2Dev*>(self);
    if (!d->mmio) return;
    w32(d->mmio, kRegB0Imsk, 0);
    w32(d->mmio, kRegB0HweImsk, 0);
    gm_w16(d->mmio, kGmGpCtrl, 0);
    w32(d->mmio, pref_addr(kQueueR1, kPrefCtrl), kPrefOpOff | kPrefRstSet);
    w32(d->mmio, pref_addr(kQueueXa1, kPrefCtrl), kPrefOpOff | kPrefRstSet);
    w8(d->mmio, kRegStatLevTimerCtl, kTimStop);
    w8(d->mmio, kRegStatTxTimerCtl, kTimStop);
    w8(d->mmio, kRegStatIsrTimerCtl, kTimStop);
    w32(d->mmio, kRegStatCtrl, kScStatOpOff | kScStatRstSet);
    w16(d->mmio, kRegB0Ctst, kCsRstSet);
}

void sky2_init_phy(Sky2Dev* d, abi::IoRing& ring) {
    const uintptr_t b = d->mmio;
    // Match Linux sky2_reset()/sky2_mac_init(): release GMAC Link Control FIRST
    // (GMLC_RST_SET re-asserts GPHY/GMAC reset!), then release GPHY, then GMAC.
    w16(b, kRegGmacLinkCtrl, kGmlcRstSet);
    w16(b, kRegGmacLinkCtrl, kGmlcRstClr);

    w8(b, kRegGphyCtrl, kGpcRstSet);
    usr::sleep_ms(ring, 2);
    w8(b, kRegGphyCtrl, kGpcRstClr);
    usr::sleep_ms(ring, 10);

    w8(b, kRegGmacCtrl, kGmcRstSet);
    w8(b, kRegGmacCtrl, kGmcRstClr);
    w8(b, kRegGmacCtrl, kGmcLoopbOff | kGmcPauseOn);
    (void)r8(b, kRegGmacCtrl);

    // Yukon-2 EC_U / UL_2 (0xB4 / 0xBA) and Optima rev 0 (0xBC) PHY AFE workarounds
    if (d->chip_id == kChipYukonEcU || d->chip_id == kChipYukonUl2) {
        (void)gm_phy_write(b, kPhyMarvExtAdr, 0x00FFu);
        (void)gm_phy_write(b, 24u, 0xAA99u);
        (void)gm_phy_write(b, 23u, 0x2011u);
        (void)gm_phy_write(b, kPhyMarvExtAdr, 0x0000u);
    } else if (d->chip_id == kChipYukonOpt && d->chip_rev == 0) {
        (void)gm_phy_write(b, kPhyMarvExtAdr, 0x00FFu);
        (void)gm_phy_write(b, 24u, 0x2800u);
        (void)gm_phy_write(b, 23u, 0x2001u);
        (void)gm_phy_write(b, kPhyMarvExtAdr, 0x0000u);
    }

    // Configure Marvell Alaska PHY: disable Energy Detect (bits 9:8), auto MDI/MDIX (bits 6:5)
    uint16_t ctrl = 0;
    if (gm_phy_read(b, kPhyMarvCtrl, &ctrl)) {
        ctrl = static_cast<uint16_t>((ctrl & ~0x0360u) | 0x0060u);
        (void)gm_phy_write(b, kPhyMarvCtrl, ctrl);
    }
    (void)gm_phy_write(b, kPhyAnar, 0x0DE1u); // 10/100 HD/FD + pause
    if (!d->is_fe) (void)gm_phy_write(b, kPhyGbcr, 0x0300u); // 1000BASE-T HD/FD
    (void)gm_phy_write(b, kPhyBmcr, 0x9200u); // SW reset + autoneg enable + restart
    for (uint32_t i = 0; i < 500u; ++i) {
        uint16_t bmcr = 0;
        if (gm_phy_read(b, kPhyBmcr, &bmcr) && (bmcr & 0x8000u) == 0) break;
        delay_spin(500);
    }
}

void sky2_init_mac(Sky2Dev* d) {
    const uintptr_t b = d->mmio;
    // GMAC was already released from reset in sky2_init_phy(); do not reset it again.
    w8(b, kRegGmacCtrl, kGmcLoopbOff | kGmcPauseOn);

    // Mask GMAC internal interrupts (we use Status BMU + GM_GP_STAT)
    w8(b, kRegGmacIrqMsk, 0);
    gm_w16(b, kGmTxIrqMsk, 0);
    gm_w16(b, kGmRxIrqMsk, 0);
    gm_w16(b, kGmTrIrqMsk, 0);

    // Program MAC address into GMAC source & unicast filter registers
    const uint16_t m0 = static_cast<uint16_t>(d->base.mac[0] | (static_cast<uint16_t>(d->base.mac[1]) << 8));
    const uint16_t m1 = static_cast<uint16_t>(d->base.mac[2] | (static_cast<uint16_t>(d->base.mac[3]) << 8));
    const uint16_t m2 = static_cast<uint16_t>(d->base.mac[4] | (static_cast<uint16_t>(d->base.mac[5]) << 8));
    gm_w16(b, kGmSrcAddr1L, m0);
    gm_w16(b, kGmSrcAddr1M, m1);
    gm_w16(b, kGmSrcAddr1H, m2);
    gm_w16(b, kGmSrcAddr2L, m0);
    gm_w16(b, kGmSrcAddr2M, m1);
    gm_w16(b, kGmSrcAddr2H, m2);

    // Accept all multicast (needed for IPv6 NDP / broadcasts)
    gm_w16(b, kGmMcAddrH1, 0xFFFFu);
    gm_w16(b, kGmMcAddrH2, 0xFFFFu);
    gm_w16(b, kGmMcAddrH3, 0xFFFFu);
    gm_w16(b, kGmMcAddrH4, 0xFFFFu);

    // GMAC TX/RX/Serial mode: unicast + multicast filter, standard IPG (0x1E) & collision threshold
    gm_w16(b, kGmRxCtrl, kGmRxcrUcfEna | kGmRxcrMcfEna);
    gm_w16(b, kGmTxCtrl, static_cast<uint16_t>(4u << 10)); // collision threshold = 4
    gm_w16(b, kGmTxParam, static_cast<uint16_t>((0x10u << 10) | (0x0Cu << 4) | 0x05u));
    gm_w16(b, kGmSerialMode, static_cast<uint16_t>((0x04u << 11) | (1u << 10) | 0x1Eu));

    // Configure RX & TX GMAC FIFOs
    w32(b, kRegRxGmfCtrlT, kGmfRstSet);
    w32(b, kRegRxGmfCtrlT, kGmfRstClr);
    w32(b, kRegRxGmfFlMsk, kGmfRxFMask);
    w16(b, kRegRxGmfFlThr, 0x000Au);
    w32(b, kRegRxGmfCtrlT, kGmfOperOn | kGmfRxFFlOn | kRxTruncOff);

    w32(b, kRegTxGmfCtrlT, kGmfRstSet);
    w32(b, kRegTxGmfCtrlT, kGmfRstClr);
    w32(b, kRegTxGmfCtrlT, kGmfOperOn | kTxStfwEna);
}

} // namespace

NicDev* probe_sky2_pci(abi::IoRing& ring, const abi::PciDevInfo& pinfo) {
    const uintptr_t mmio = abi::pci_bar_va(pinfo, 0);
    if (!mmio) return nullptr;

    NicProbe<Sky2Dev> probe(ring);
    if (!probe.dev) return nullptr;
    Sky2Dev* d = probe.dev;
    d->mmio = mmio;

    const uint32_t bdf = abi::pci_encode_bdf(pinfo.bus, pinfo.slot, pinfo.func);
    usr::pci_dma_on(ring, bdf);

    // Full software reset first to clear any leftover PXE/BIOS DMA/BMU/FIFO state
    w8(mmio, kRegB0Ctst, kCsRstSet);
    (void)r8(mmio, kRegB0Ctst);
    usr::sleep_ms(ring, 2);
    w8(mmio, kRegB0Ctst, kCsRstClr);
    (void)r8(mmio, kRegB0Ctst);
    d->chip_id  = r8(mmio, kRegB2ChipId);
    d->chip_rev = static_cast<uint8_t>((r8(mmio, kRegB2MacCfg) >> 4) & 0x0Fu);
    d->is_fe    = (d->chip_id == kChipYukonFe || d->chip_id == kChipYukonFeP);

    if (d->chip_id < kChipYukonXl || d->chip_id > kChipYukonOpt2) {
        usr::KlogLine(ring).s("sky2: unsupported chip_id=0x").x(d->chip_id, 2);
        return nullptr;
    }

    // Power on VCC, disable core clock division, ungate clocks, wake PHY out of POWD & COMA
    w8(mmio, kRegB2TstCtrl1, kTstCfgWriteOn);
    (void)r8(mmio, kRegB2TstCtrl1);
    w8(mmio, kRegB0PowerCtrl, kPcVauxEna | kPcVauxOff | kPcVccEna | kPcVccOn);
    w32(mmio, kRegB2Y2ClkCtrl, kY2ClkDivDis);
    w8(mmio, kRegB2Y2ClkGate, 0);
    // Clear PCI_Y2_PHY1_POWD (bit 26 = 0) and PCI_Y2_PHY1_COMA (bit 28 = 0).
    // Only Yukon-XL rev > A1 has inverted COMA polarity (requires bit 28 = 1 to wake).
    const uint32_t coma_wake = (d->chip_id == kChipYukonXl && d->chip_rev > 1u) ? kPciY2Phy1Coma : 0u;
    pci_cfg_write_masked(ring, bdf, static_cast<uint32_t>(kPciDevReg1), kPciY2Phy1Powd | kPciY2Phy1Coma, coma_wake);
    pci_cfg_write_masked(ring, bdf, kPciDevReg3, 0xFFFFFFFFu, 0u);
    pci_cfg_write_masked(ring, bdf, kPciDevReg4, ~0x0000F100u, 0u);     // preserve P_ASPM_CONTROL_MSK
    pci_cfg_write_masked(ring, bdf, kPciDevReg5, ~(3u << 27), 0u);      // preserve P_CTL_TIM_VMAIN_AV_MSK
    pci_cfg_write_masked(ring, bdf, kPciCfgReg1, 0xFFFFFFFFu, 0u);
    w8(mmio, kRegB2TstCtrl1, kTstCfgWriteOff);
    w8(mmio, kRegB0Ctst, kCsMrstClr);
    usr::sleep_ms(ring, 5);

    // Ensure PCIe Enable No Snoop (DEVCTL bit 11) is clear after SW reset so RX DMA is cache-coherent
    uint16_t devctl_val = 0xFFFFu;
    uint8_t cp = static_cast<uint8_t>(pci_cfg_read32(ring, bdf, 0x34u) & 0xFCu);
    for (uint32_t step = 0; step < 32u && cp >= 0x40u; ++step) {
        const uint32_t cap = pci_cfg_read32(ring, bdf, cp);
        if (cap == 0xFFFFFFFFu) break;
        if ((cap & 0xFFu) == 0x10u) {
            pci_cfg_write_masked(ring, bdf, static_cast<uint32_t>(cp + 8u), 1u << 11, 0u);
            devctl_val = static_cast<uint16_t>(pci_cfg_read32(ring, bdf, static_cast<uint32_t>(cp + 8u)) & 0xFFFFu);
            break;
        }
        const uint8_t next = static_cast<uint8_t>((cap >> 8) & 0xFCu);
        if (next == 0u || next == cp) break;
        cp = next;
    }

    // Disable ASF & mask all interrupts
    w8(mmio, kRegB28Y2AsfCtrl, 0);
    w32(mmio, kRegB0Imsk, 0);
    w32(mmio, kRegB0HweImsk, 0);

    // Read factory MAC address from B2_MAC_1
    for (int i = 0; i < 6; ++i) d->base.mac[i] = r8(mmio, kRegB2Mac1 + static_cast<uintptr_t>(i));

    // Allocate DMA rings and packet buffers below 4 GiB (single 32-bit LE per packet)
    const uintptr_t st_va = nic_dma_alloc(&d->base, ring, kStatRing * sizeof(Sky2StatusLe), &d->st_ring_pa, kDma32);
    const uintptr_t rx_va = nic_dma_alloc(&d->base, ring, kRxRing * sizeof(Sky2Le), &d->rx_ring_pa, kDma32);
    const uintptr_t tx_va = nic_dma_alloc(&d->base, ring, kTxRing * sizeof(Sky2Le), &d->tx_ring_pa, kDma32);
    const uintptr_t rx_buf_va = nic_dma_alloc(&d->base, ring, kRxRing * kBufStride, &d->rx_bufs_pa, kDma32);
    const uintptr_t tx_buf_va = nic_dma_alloc(&d->base, ring, kTxRing * kBufStride, &d->tx_bufs_pa, kDma32);
    if (!st_va || !rx_va || !tx_va || !rx_buf_va || !tx_buf_va) return nullptr;

    d->st_ring = reinterpret_cast<volatile Sky2StatusLe*>(st_va);
    d->rx_ring = reinterpret_cast<volatile Sky2Le*>(rx_va);
    d->tx_ring = reinterpret_cast<volatile Sky2Le*>(tx_va);
    d->rx_bufs = reinterpret_cast<uint8_t*>(rx_buf_va);
    d->tx_bufs = reinterpret_cast<uint8_t*>(tx_buf_va);

    // Match Linux sky2_up() order: bring up GPHY & GMAC (and reset GMAC FIFOs) BEFORE
    // starting Status BMU, RX/TX BMUs, and Prefetch Units so FIFO resets cannot emit
    // spurious status entries or desync rx_cons.
    sky2_init_phy(d, ring);
    sky2_init_mac(d);

    // Initialize Status BMU
    w32(mmio, kRegStatCtrl, kScStatRstSet);
    w32(mmio, kRegStatCtrl, kScStatRstClr);
    w32(mmio, kRegStatAddrHi, static_cast<uint32_t>(d->st_ring_pa >> 32));
    w32(mmio, kRegStatAddrLo, static_cast<uint32_t>(d->st_ring_pa & 0xFFFFFFFFu));
    w16(mmio, kRegStatLastIdx, kStatRing - 1u);
    w16(mmio, kRegStatTxIdxTh, 1u); // report TX completions promptly
    w8(mmio, kRegStatFifoWm, 16u);
    w8(mmio, kRegStatFifoIsrWm, 16u);
    w32(mmio, kRegStatLevTimerIni, 100u);
    w32(mmio, kRegStatTxTimerIni, 200u);
    w32(mmio, kRegStatIsrTimerIni, 50u);
    w8(mmio, kRegStatLevTimerCtl, kTimStart);
    w8(mmio, kRegStatTxTimerCtl, kTimStart);
    w8(mmio, kRegStatIsrTimerCtl, kTimStart);
    w32(mmio, kRegStatCtrl, kScStatOpOn | kScStatClrIrq);

    // Configure on-chip RAM buffers if present (ramless chips like EC_U/FE_P/OPT report B2_E_0 == 0)
    const uint32_t ram_units = r8(mmio, kRegB2E0);
    if (ram_units != 0) {
        const uint32_t ram_k = ram_units * 4u;
        const uint32_t rx_k = (ram_k * 2u) / 3u;
        const uint32_t rx_end = (rx_k * 1024u) / 8u - 1u;
        const uint32_t tx_start = rx_end + 1u;
        const uint32_t tx_end = (ram_k * 1024u) / 8u - 1u;
        init_ram_buffer(mmio, kQueueR1, 0u, rx_end, true);
        init_ram_buffer(mmio, kQueueXa1, tx_start, tx_end, false);
    }

    // Initialize RX & TX BMUs (matches Linux sky2_qset / sky2_rx_start)
    // Note: Q_WM (0x40) is 16-bit; a 32-bit write clobbers Q_AL (0x42, FIFO Alignment)!
    w32(mmio, q_addr(kQueueR1, kQCtr), kBmuRstSet);
    w32(mmio, q_addr(kQueueR1, kQCtr), kBmuClrReset);
    w32(mmio, q_addr(kQueueR1, kQCtr), kBmuOperInit);
    w32(mmio, q_addr(kQueueR1, kQCtr), kBmuFifoOpOn);
    w32(mmio, q_addr(kQueueR1, kQCtr), kBmuDisRxChksum | kBmuDisRxRssHash);
    w16(mmio, q_addr(kQueueR1, kQWm), static_cast<uint16_t>(kBmuWmPex));

    w32(mmio, q_addr(kQueueXa1, kQCtr), kBmuRstSet);
    w32(mmio, q_addr(kQueueXa1, kQCtr), kBmuClrReset);
    w32(mmio, q_addr(kQueueXa1, kQCtr), kBmuOperInit);
    w32(mmio, q_addr(kQueueXa1, kQCtr), kBmuFifoOpOn);
    w16(mmio, q_addr(kQueueXa1, kQWm), static_cast<uint16_t>(kBmuWmPex));

    // Initialize RX & TX Prefetch Units
    init_prefetch(mmio, kQueueR1, d->rx_ring_pa, kRxRing - 1u);
    init_prefetch(mmio, kQueueXa1, d->tx_ring_pa, kTxRing - 1u);

    // Populate RX ring (leave 1 slot gap so PUT != GET)
    for (uint16_t i = 0; i < kRxRing - 1u; ++i) {
        sky2_submit_rx(d, i, i);
    }
    d->rx_prod = kRxRing - 1u;
    nic_mb();
    w16(mmio, pref_addr(kQueueR1, kPrefPutIdx), d->rx_prod);

    // Enable GMAC RX & TX only after rings, BMUs, and prefetch units are ready
    gm_w16(mmio, kGmGpCtrl, kGmGpcrRxEna | kGmGpcrTxEna);

    // Enable Status BMU + Port 0 MAC/PHY interrupts
    w32(mmio, kRegB0Imsk, kY2IsBaseMask);

    d->base.name = "sky2";
    d->base.rx_ring_size = kRxRing;
    d->base.tx_frame = sky2_tx_frame;
    d->base.tx_poll = sky2_tx_poll;
    d->base.rx_has_pending = sky2_rx_has_pending;
    d->base.rx_pop = sky2_rx_pop;
    d->base.rx_repost = sky2_rx_repost;
    d->base.ack_irq = sky2_ack_irq;
    d->base.set_promisc = sky2_set_promisc;
    d->base.link_up = sky2_link_up;
    d->base.stop = sky2_stop;
    (void)nic_claim_irq(&d->base, ring, pinfo.irq);

    uint16_t phy_id = 0, bmsr = 0;
    const bool phy_ok = gm_phy_read(mmio, kPhyId1, &phy_id);
    (void)gm_phy_read(mmio, kPhyBmsr, &bmsr);
    (void)gm_phy_read(mmio, kPhyBmsr, &bmsr);
    usr::KlogLine(ring).s("sky2: chip=0x").x(d->chip_id, 2).s(" r").u(d->chip_rev)
                       .s(" ct=").x(r16(mmio, kRegB0Ctst), 4)
                       .s(" d1=").x(pci_cfg_read32(ring, bdf, static_cast<uint32_t>(kPciDevReg1)), 8)
                       .s(" dc=").x(devctl_val, 4)
                       .s(" gp=").x(r8(mmio, kRegGphyCtrl), 2).s("/").x(r8(mmio, kRegGmacCtrl), 2)
                       .s(" phy=").u(phy_ok ? 1u : 0u).s(":").x(phy_id, 4).s("/").x(bmsr, 4)
                       .s(" gs=").x(gm_r16(mmio, kGmGpStat), 4)
                       .s(" lnk=").u(sky2_link_up(&d->base) ? 1u : 0u);
    return probe.done();
}

} // namespace net
