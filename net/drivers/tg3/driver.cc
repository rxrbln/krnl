// Broadcom BCM5704/5704S (PCI-X), BCM5705M (PCI), BCM5714/5715 (PCI-X) and BCM57765 family (PCIe) Tigon3 driver
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "common/klog.h"
#include "common/pci_client.h"
#include "common/vec.h"
#include "drivers/nic.h"

// Tigon3 NetXtreme family: one transmit ring, one standard receive ring that hands buffers to the
// chip, one return ring that brings them back filled, and a status block with the ring indices of the chip.

namespace net {
namespace {

// PCI configuration space, mirrored at the start of the registers
constexpr uint32_t kMiscHostCtrl = 0x68;
constexpr uint32_t kMiscHostMaskInt = 1u << 1, kMiscHostWordSwap = 1u << 3, kMiscHostPciStateRw = 1u << 4,
                   kMiscHostIndirect = 1u << 7, kMiscHostTaggedStatus = 1u << 9;
constexpr uint32_t kMiscHost = kMiscHostWordSwap | kMiscHostPciStateRw | kMiscHostIndirect | kMiscHostTaggedStatus;
constexpr uint32_t kDmaRwCtrl = 0x6C, kDmaRwNoCacheAlign = 1u << 0;
constexpr uint32_t kPciState = 0x70, kPciStateConvPci = 1u << 2, kPciStateRom = 1u << 5, kPciStateRomRetry = 1u << 6;
constexpr uint32_t kPciClock = 0x74, kPciClockClkrunEnable = 1u << 22, kPciClockForceClkrun = 1u << 21,
                   kPciClock625Core = 1u << 20;
constexpr uint32_t kDmaRw5704Pci = 0x760F0000u, kDmaRw5704Pcix = 0x769F0000u;
constexpr uint32_t kDmaRw5705 = 0x763F0000; // PCI memory read/write commands and the PCI read watermark
constexpr uint32_t kRegBase = 0x78, kMemWinBase = 0x7C, kMemWinData = 0x84;
constexpr uint32_t kProductId = 0xFC;

// Mailboxes (low half of the 64-bit registers)
constexpr uint32_t kMboxInt = 0x204, kMboxRxStdProd = 0x26C, kMboxRxRetCons = 0x284, kMboxTxProd = 0x304;

constexpr uint32_t kMacMode = 0x400, kMacStatus = 0x404;
constexpr uint32_t kMacHalfDuplex = 1u << 1, kMacPortMii = 1u << 2, kMacPortGmii = 1u << 3, kMacPortTbi = 3u << 2,
                   kMacTxDma = 1u << 21;
constexpr uint32_t kMacStatusPcsSynced = 1u << 4, kMacStatusSigDetect = 1u << 5;
constexpr uint32_t kMacLinkBits = kMacHalfDuplex | kMacPortMii | kMacPortGmii;
constexpr uint32_t kMacStatsAndDma = 0x00E0D800; // count and clear RX/TX statistics, TX, RX and header DMA engines
constexpr uint32_t kMacEvent = 0x408, kMacLed = 0x40C, kMacAddrHi = 0x410, kMacAddrLo = 0x414;
constexpr uint32_t kMacBackoffSeed = 0x438, kMacRxMtu = 0x43C;
constexpr uint32_t kMiCom = 0x44C, kMiBusy = 1u << 29, kMiRead = 2u << 26, kMiWrite = 1u << 26, kMiPhyAddr = 1u << 21;
constexpr uint32_t kMiMode = 0x454, kMiMode500KHz = 1u << 15, kMiModePci = 0x000C0000;
constexpr uint32_t kMacTxMode = 0x45C, kTxFlowCtrl = 1u << 4, kTxMbufLockupFix = 1u << 8;
constexpr uint32_t kMacTxLengths = 0x464;
constexpr uint32_t kMacRxMode = 0x468, kRxFlowCtrl = 1u << 2, kRxPromisc = 1u << 8, kRxKeepVlan = 1u << 10;
constexpr uint32_t kMacHash = 0x470, kMacRxRule = 0x480, kMacRxRuleCfg = 0x500, kMacLowWmarkFrames = 0x504;

// Every block has its mode register at the start of its range, with the same enable bit.
constexpr uint32_t kEnable = 1u << 1, kAttn = 1u << 2;
constexpr uint32_t kSndDataI = 0xC00, kSndDataC = 0x1000, kSndBds = 0x1400, kSndBdI = 0x1800, kSndBdC = 0x1C00;
constexpr uint32_t kRcvLpc = 0x2000, kRcvDbdI = 0x2400, kRcvDcc = 0x2800, kRcvBdI = 0x2C00, kRcvCc = 0x3000;
constexpr uint32_t kHostCc = 0x3C00, kMemArb = 0x4000, kBufMgr = 0x4400, kRdMac = 0x4800, kWrMac = 0x4C00;

constexpr uint32_t kSndStatsCtrl = 0xC08, kSndStatsEnable = 0xC0C;
constexpr uint32_t kRcvLpcConfig = 0x2010, kRcvStatsCtrl = 0x2014, kRcvStatsEnable = 0x2018, kRcvStatsDackFix = 1u << 18;
constexpr uint32_t kRcvJumboBd = 0x2440, kRcvStdBd = 0x2450, kRcvMiniBd = 0x2460;
constexpr uint32_t kRcvDbdInvalidSize = 1u << 4;
constexpr uint32_t kRcvMiniThreshold = 0x2C14, kRcvStdThreshold = 0x2C18, kRcvJumboThreshold = 0x2C1C, kStdReplenish = 0x2D00;
constexpr uint32_t kCpmu10MbClk = 0x3604, kCpmuPadRing = 0x3668, kCpmuEeeMode = 0x36B0;
constexpr uint32_t kHostCc32Byte = 1u << 8, kHostCcClearTicks = 3u << 9, kHostCcNow = 1u << 3;
constexpr uint32_t kRxTicks = 0x3C08, kTxTicks = 0x3C0C, kRxFrames = 0x3C10, kTxFrames = 0x3C14, kHostCcStatsTicks = 0x3C18;
constexpr uint32_t kRxFramesInt = 0x3C20, kTxFramesInt = 0x3C24, kHostCcStatusBlkNicAddr = 0x3C2C;
constexpr uint32_t kStatusBlockHi = 0x3C38, kStatusBlockLo = 0x3C3C;
constexpr uint32_t kHostCcFlowAttn = 0x3C48;
constexpr uint32_t kCoalesceVec1 = 0x3D80, kCoalesceVecStride = 0x18, kExtraVectors = 4;
constexpr uint32_t kBufMgrMbPoolAddr = 0x4408, kBufMgrMbPoolSize = 0x440C;
constexpr uint32_t kRdmaLowWater = 0x4410, kMacRxLowWater = 0x4414, kMbufHighWater = 0x4418;
constexpr uint32_t kBufMgrDmaDescPoolAddr = 0x442C, kBufMgrDmaDescPoolSize = 0x4430;
constexpr uint32_t kDmaLowWater = 0x4434, kDmaHighWater = 0x4438;
constexpr uint32_t kDmaErrors = 0x3FC; // aborts, parity, overflow, underrun, overread and long reads
constexpr uint32_t kRdLongBurst = 3u << 16, kRd2kRequests = 1u << 23, kRdLso = 3u << 27;
constexpr uint32_t kWrStatusTagFix = 1u << 29;
constexpr uint32_t kRdmaReserve = 0x4900, kRdmaOverflowFix = 1u << 2;
constexpr uint32_t kFtqReset = 0x5C00;
constexpr uint32_t kMsiMode = 0x6000, kMsiOneShotOff = 1u << 5;
constexpr uint32_t kGrcMode = 0x6800;
constexpr uint32_t kGrcSwap = (1u << 2) | (1u << 4) | (1u << 5); // little-endian descriptors, frames in wire order
constexpr uint32_t kGrcHostRings = (1u << 16) | (1u << 17), kGrcNoTxPseudoSum = 1u << 20, kGrcIrqOnMac = 1u << 26;
constexpr uint32_t kGrcPciePortMask = (1u << 22) | (1u << 31), kGrcPcieDataLink = 1u << 29;
constexpr uint32_t kGrcMiscCfg = 0x6804, kGrcCoreReset = 1u << 0, kGrcPcieReset = 1u << 29;
constexpr uint32_t kGrcKeepGphyPower = 1u << 26;
constexpr uint32_t kGrcLocalCtrl = 0x6808;
constexpr uint32_t kGrcIrqOnAttn = 1u << 3, kGrcUartSel = 1u << 4, kGrcGpio = 0x0001F800, kGrcAutoSeeprom = 1u << 24;
constexpr uint32_t kGrcFastBootPc = 0x6894;
constexpr uint32_t kNvramArb = 0x7020, kNvramRequest = 1u << 1, kNvramGrant = 1u << 9;
constexpr uint32_t kPcieDataLinkFts = 0x7C0C, kRegBytes = 0x8000;

// On-chip memory
constexpr uint32_t kSramSendRcb = 0x100, kSramReturnRcb = 0x200, kRcbSize = 16, kRcbDisabled = 1u << 1;
constexpr uint32_t kSramFwMbox = 0xB50, kSramSig = 0xB54, kSramConfig = 0xD38, kSramMacHi = 0xC14, kSramMacLo = 0xC18;
constexpr uint32_t kSramBoardConfig = 0xB58, kBoardConfigMiniPci = 1u << 12;
constexpr uint32_t kSramMagic = 0x4B657654;
constexpr uint32_t kConfigCapacitive = 1u << 17; // no transformer between PHY and cable
constexpr uint32_t kSramStatusBlk = 0x0B00, kSramDmaDescPoolBase = 0x2000, kSramDmaDescPoolSize = 0x2000;
constexpr uint32_t kSramTxDescs = 0x4000, kSramRxDescs = 0x6000;
constexpr uint32_t kSramMbufPoolBase = 0x10000, kSramMbufPoolSize64 = 0x10000;

// PHY registers
constexpr uint32_t kBmcr = 0, kBmcrReset = 1u << 15, kBmcrAutoneg = (1u << 12) | (1u << 9);
constexpr uint32_t kBmsr = 1, kBmsrLink = 1u << 2, kPhyId1 = 2, kPhyId2 = 3;
constexpr uint32_t kAdvertise = 4, kPartner = 5, kAdv10And100 = 0x1E1, kAdvPause = 1u << 10;
constexpr uint32_t kGigCtrl = 9, kGigAdvertise = 3u << 8;
constexpr uint32_t kMmdCtrl = 13, kMmdData = 14, kMmdNoIncrement = 1u << 14, kMmdAutoneg = 7, kMmdEeeAdvertise = 60;
constexpr uint32_t kPhyAux = 0x18, kPhyAuxPower = 2, kPhyAuxTest = 4, kPhyAuxMisc = 7, kPhyAuxWrite = 1u << 15;
constexpr uint32_t kPhyAuxMdix = 1u << 9, kPhyAuxWireSpeed = 1u << 4;
constexpr uint32_t kPhyAuxStatus = 0x19, kPhyIrqStatus = 0x1A, kPhyIrqMask = 0x1B;
constexpr uint32_t kPhyShadow = 0x1C, kPhyShadowScr5 = 0x9400, kPhyShadowPowerDown = 0xA800;

constexpr uint32_t kAsic5704 = 0x5704, kAsic5714 = 0x5714, kAsic5715 = 0x5715, kAsic57765 = 0x57785, kAsic57766 = 0x57766;
constexpr uint32_t kRev5704Base = 0x2000, kRev5705A0 = 0x3000;
constexpr uint32_t kRev57765A0 = 0x57785000; // pre-production, needs other settings

// Ring sizes are fixed by the chip, the number of buffers is not.
constexpr uint32_t kRxStdRing = 512, kRxRetRingMax = 1024, kRxRetRingPci = 512, kTxRing = 512;
constexpr uint32_t kRxBufSize = 2048, kRxMaxFrame = 1536, kTxBufSize = 1536, kRxChunk = 32;
constexpr uint32_t kRxBufs5705 = 63; // 5705 A1 on 33 MHz PCI must always leave one of 64 slots free
constexpr uint32_t kRxBufs = sizeof(void*) == 8 ? 256 : 64, kTxBufs = sizeof(void*) == 8 ? 64 : 16;
static_assert(kRxBufs < kRxStdRing && kTxRing % kTxBufs == 0);

constexpr uint32_t kTxdEnd = 1u << 2;
constexpr uint32_t kRxdEnd = 1u << 2, kRxdStd = 1u << 16, kRxdErrors = 0x01EF0000;

struct TxDesc {
    uint32_t addr_hi, addr_lo, len_flags, vlan;
};
struct RxDesc {
    uint32_t addr_hi, addr_lo, idx_len, type_flags, csum, err_vlan, reserved, opaque;
};
struct Status {
    uint32_t status, tag, unused[2];
    uint32_t tx_cons_rx_prod;
};
static_assert(sizeof(TxDesc) == 16 && sizeof(RxDesc) == 32);

constexpr uint32_t kRxRetOff = kRxStdRing * sizeof(RxDesc), kTxOff = kRxRetOff + kRxRetRingMax * sizeof(RxDesc);
constexpr uint32_t kStatusOff = kTxOff + kTxRing * sizeof(TxDesc), kRingBytes = kStatusOff + 4096;

struct DmaBuf {
    uintptr_t va;
    uint64_t pa;
};

struct Tg3 {
    NicDev base;
    uintptr_t mmio = 0;
    abi::IoRing* ipc = nullptr;
    uint32_t bdf = 0, pid = 0; // PCI function and the process that owns it
    uint32_t asic = 0, revision = 0;
    uint32_t config = 0;       // NIC_SRAM_DATA_CFG_2 of the boot code
    uint32_t rx_ret_ring = kRxRetRingMax;
    bool is_5704 = false;      // BCM5704 / BCM5704S dual-port PCI-X Tigon3 (64 KiB MBUF pool, 1024-entry return ring)
    bool is_5705 = false;
    bool is_5715 = false;      // BCM5714 / BCM5715 PCI-X family (no CPMU/EEE, 512-entry return ring)
    bool is_serdes = false;    // BCM5704S / BCM5714S / BCM5715S fiber/SerDes
    bool use_msi = false;
    bool irq_enabled = true;
    bool gigabit = true;
    bool link = false;
    LinkMode negotiated{};
    bool failed = false;       // could not be restarted
    uint32_t mac_mode = 0, rx_mode = 0, tx_mode = 0;
    DmaBuf rings{}, tx_bufs{};
    usr::Vec<DmaBuf> rx_bufs; // kRxChunk buffers each
    usr::Vec<uint8_t> rx_held; // per buffer: the stack still reads it
    uint32_t rx_prod = 0, rx_cons = 0, tx_prod = 0;
    bool tx_dirty = false, rx_dirty = false;

    uint32_t rd(uint32_t reg) const { return abi::le32_to_cpu(*reinterpret_cast<volatile uint32_t*>(mmio + reg)); }
    void wr(uint32_t reg, uint32_t v) {
        nic_mb();
        *reinterpret_cast<volatile uint32_t*>(mmio + reg) = abi::cpu_to_le32(v);
    }
    // A register read crosses the bus and back, which takes a good part of a microsecond.
    void delay_us(uint32_t us) const { for (uint32_t i = 0; i < us * 4u; ++i) (void)rd(kMacMode); }
    void wr_wait(uint32_t reg, uint32_t v, uint32_t us) {
        wr(reg, v);
        (void)rd(reg);
        delay_us(us);
    }
    bool wait(uint32_t reg, uint32_t mask, uint32_t want, uint32_t reads = 200000) const {
        for (uint32_t i = 0; i < reads; ++i) {
            const uint32_t v = rd(reg);
            if ((v & mask) == want) return true;
            if (v == ~0u) break; // unplugged
        }
        return false;
    }

    uint32_t sram_rd(uint32_t off) {
        wr(kMemWinBase, off);
        const uint32_t v = rd(kMemWinData);
        wr(kMemWinBase, 0);
        return v;
    }
    void sram_wr(uint32_t off, uint32_t v) {
        wr(kMemWinBase, off);
        wr(kMemWinData, v);
        wr(kMemWinBase, 0);
        (void)rd(kMemWinBase);
    }

    bool mdio(uint32_t cmd, uint32_t reg, uint32_t val, uint32_t* out) {
        wr(kMiCom, cmd | kMiBusy | kMiPhyAddr | reg << 16 | val);
        if (!wait(kMiCom, kMiBusy, 0, 20000)) return false;
        delay_us(5);
        if (out) *out = rd(kMiCom) & 0xFFFFu;
        return true;
    }
    uint32_t phy_rd(uint32_t reg) {
        uint32_t v = 0;
        (void)mdio(kMiRead, reg, 0, &v);
        return v;
    }
    void phy_wr(uint32_t reg, uint32_t v) { (void)mdio(kMiWrite, reg, v, nullptr); }

    template <class T> volatile T* ring(uint32_t off) const { return reinterpret_cast<volatile T*>(rings.va + off); }
    volatile Status* status() const { return ring<Status>(kStatusOff); }
    uint32_t hw_indices() const { return abi::le32_to_cpu(status()->tx_cons_rx_prod); }
    bool is_pcie() const { return !is_5704 && !is_5705 && !is_5715; }
    uint32_t hostcc_mode() const { return kEnable | (is_5704 ? 0u : kHostCc32Byte) | kHostCcClearTicks; }
    uint32_t rx_count() const {
        const uint32_t allocated = static_cast<uint32_t>(rx_bufs.size()) * kRxChunk;
        return is_5705 && allocated > kRxBufs5705 ? kRxBufs5705 : allocated;
    }
};

inline uint32_t hi32(uint64_t v) { return static_cast<uint32_t>(v >> 32); }
inline uint32_t lo32(uint64_t v) { return static_cast<uint32_t>(v); }
Tg3& dev(NicDev* n) { return *reinterpret_cast<Tg3*>(n); }
const Tg3& dev(const NicDev* n) { return *reinterpret_cast<const Tg3*>(n); }

void sleep_ms(abi::IoRing& ring, uint32_t ms) {
    while (usr::ring_call(ring, usr::make_sqe(abi::OpCode::kSleep, 0, 0, 0, ms, 114)) == abi::kErrAgain) {}
}

// The chip must not address one buffer across a 4 GiB boundary.
bool dma_alloc(Tg3& d, abi::IoRing& ring, uint32_t len, DmaBuf* b, uint64_t limit = 0) {
    b->va = nic_dma_alloc(&d.base, ring, len, &b->pa, limit);
    if (b->va && hi32(b->pa) != hi32(b->pa + len + 8u)) b->va = nic_dma_alloc(&d.base, ring, len, &b->pa, kDma32);
    return b->va != 0;
}

// Stops receiver, DMA and transmitter in the order of the data flow.
void quiesce(Tg3& d) {
    constexpr uint32_t kBlocks[] = {kMacRxMode, kRcvBdI, kRcvLpc, kRcvDbdI, kRcvDcc, kRcvCc, kSndBds, kSndBdI, kSndDataI,
                                    kRdMac, kSndDataC, kSndBdC, kMacTxMode, kHostCc, kWrMac};
    d.wr(kMiscHostCtrl, kMiscHost | kMiscHostMaskInt);
    d.wr(kMboxInt, 1);
    for (uint32_t reg : kBlocks) {
        if (reg == kMacTxMode) d.wr_wait(kMacMode, d.rd(kMacMode) & ~kMacTxDma, 40);
        const uint32_t v = d.rd(reg);
        if (!(v & kEnable) || v == ~0u) continue;
        d.wr(reg, v & ~kEnable);
        (void)d.wait(reg, kEnable, 0);
    }
    d.wr(kFtqReset, ~0u);
    d.wr(kFtqReset, 0);
}

// Core clock reset. It takes the registers off the bus for a moment, may clear the PCI command register and the MSI
// capability, and restarts the boot code, which loads the configuration from the NVRAM.
bool chip_reset(Tg3& d, abi::IoRing& ring) {
    if (d.is_5705) {
        const uint32_t current = d.rd(kPciClock);
        const uint32_t clock = current & (kPciClockForceClkrun | kPciClockClkrunEnable | 0x1Fu);
        if (current & kPciClock625Core) d.wr_wait(kPciClock, clock | kPciClock625Core, 40);
        d.wr_wait(kPciClock, clock, 40);
    }
    d.wr(kMemArb, kEnable);
    quiesce(d);
    d.wr(kNvramArb, kNvramRequest); // keeps the boot code out of the NVRAM; the reset drops the lock
    (void)d.wait(kNvramArb, kNvramGrant, kNvramGrant);
    d.sram_wr(kSramFwMbox, kSramMagic);

    const uint16_t msi = usr::pci_find_cap(ring, d.bdf, abi::kPciCapIdMsi);
    const uint16_t pcie = usr::pci_find_cap(ring, d.bdf, abi::kPciCapIdExp);
    uint32_t msi_regs[4]{}, msi_hdr = ~0u;
    if (msi) (void)usr::pci_cfg_read32(ring, d.bdf, msi, &msi_hdr);
    const uint32_t msi_len = !msi ? 0 : (msi_hdr & (1u << 23)) ? 4 : 3; // 64-bit address or not
    for (uint32_t i = 0; i < msi_len; ++i) {
        msi_regs[i] = ~0u;
        (void)usr::pci_cfg_read32(ring, d.bdf, static_cast<uint16_t>(msi + i * 4u), &msi_regs[i]);
    }

    if (!d.is_5704 && !d.is_5705) d.wr(kGrcFastBootPc, 0);
    uint32_t reset = kGrcCoreReset;
    if (d.is_5705) reset |= kGrcKeepGphyPower;
    if (d.is_pcie() && pcie) {
        d.wr(kGrcMiscCfg, kGrcPcieReset);
        reset |= kGrcPcieReset;
    }
    d.wr(kGrcMiscCfg, reset);
    sleep_ms(ring, 11); // at least one full timer tick; the chip may not answer at once
    uint32_t cmd_tmp = ~0u;
    (void)usr::pci_cfg_read32(ring, d.bdf, abi::kPciRegCommand, &cmd_tmp);
    sleep_ms(ring, 1);

    // No relaxed ordering and no snoop; acknowledge the errors of the reset.
    if (pcie) usr::pci_cfg_write_masked(ring, d.bdf, static_cast<uint16_t>(pcie + 8u), 0x000F0000u, 0x000F0810u);
    if (d.is_5704) {
        const uint16_t pcix = usr::pci_find_cap(ring, d.bdf, abi::kPciCapIdPcix);
        if (pcix) usr::pci_cfg_write_masked(ring, d.bdf, pcix, 0u, 1u << 17); // clear PCI_X_CMD_ERO
    }
    usr::pci_cfg_write_masked(ring, d.bdf, kMiscHostCtrl, kMiscHost | kMiscHostMaskInt, ~0u);
    usr::pci_cfg_write_masked(ring, d.bdf, kPciState, kPciStateRom | kPciStateRomRetry, ~0u);
    char row[8];
    usr::pci_format_bdf(row, d.bdf);
    if (usr::pci_bind(ring, row, "net-srv", d.pid) < 0) { // turns decoding on again
        usr::KlogLine(ring).s("tg3: cannot enable the PCI function after the reset");
        return false;
    }
    for (uint32_t i = msi_len; i-- > 0;) usr::pci_cfg_write_masked(ring, d.bdf, static_cast<uint16_t>(msi + i * 4u), msi_regs[i], ~0u);

    d.wr(kMemArb, kEnable);
    for (uint32_t ms = 0; d.sram_rd(kSramFwMbox) != ~kSramMagic; ms += 10) {
        if (ms == 1000) { // boards without boot code work, too
            usr::KlogLine(ring).s("tg3: no answer from the boot code, mailbox ").x(d.sram_rd(kSramFwMbox));
            break;
        }
        sleep_ms(ring, 10);
    }
    if (d.rd(kMiscHostCtrl) == ~0u) {
        uint32_t pci_cmd = ~0u;
        (void)usr::pci_cfg_read32(ring, d.bdf, abi::kPciRegCommand, &pci_cmd);
        usr::KlogLine(ring).s("tg3: registers do not answer after the reset, PCI command ").x(pci_cmd);
        return false;
    }
    const bool firmware_config = d.sram_rd(kSramSig) == kSramMagic;
    d.config = firmware_config ? d.sram_rd(kSramConfig) : 1u << 2;
    if (d.is_5705 && firmware_config && (d.sram_rd(kSramBoardConfig) & kBoardConfigMiniPci)) {
        const uint32_t clock = kPciClockClkrunEnable | (d.revision == kRev5705A0 ? kPciClockForceClkrun : 0u);
        d.wr(kPciClock, d.rd(kPciClock) | clock);
    }
    d.wr(kGrcMode, kGrcSwap);
    d.wr_wait(kMacMode, 0, 40);
    d.wr_wait(kMiMode, (d.is_5704 || d.is_5705) ? kMiModePci : kMiMode500KHz, 80);
    return true;
}

bool valid_mac(const uint8_t* m) {
    uint32_t any = 0;
    for (uint32_t i = 0; i < 6; ++i) any |= m[i];
    return any && !(m[0] & 1u);
}

void mac_from(uint8_t* m, uint32_t hi, uint32_t lo) {
    m[0] = static_cast<uint8_t>(hi >> 8), m[1] = static_cast<uint8_t>(hi);
    for (uint32_t i = 0; i < 4; ++i) m[2 + i] = static_cast<uint8_t>(lo >> (24u - i * 8u));
}

bool phy_start(Tg3& d) {
    if (d.is_serdes) {
        // SerDes/TBI fiber links (BCM5714S/BCM5715S) use MAC PCS instead of copper MDIO PHY.
        return true;
    }
    d.phy_wr(kBmcr, kBmcrReset);
    uint32_t v = kBmcrReset;
    for (uint32_t i = 0; i < 5000u && (v & kBmcrReset); ++i) if (!d.mdio(kMiRead, kBmcr, 0, &v)) return false;
    if (v & kBmcrReset) return false;
    d.delay_us(40);

    if (d.is_pcie()) {
        d.phy_wr(kPhyShadow, kPhyShadowScr5 | 0x1Fu);     // no low power modes of the DLL and the 125 MHz clock
        d.phy_wr(kPhyShadow, kPhyShadowPowerDown | 0x1u); // no power-down while there is no link
        d.phy_wr(kPhyAux, kPhyAuxMisc << 12 | kPhyAuxMisc);
        d.phy_wr(kPhyAux, d.phy_rd(kPhyAux) | kPhyAuxWrite | kPhyAuxMdix | kPhyAuxWireSpeed | kPhyAuxMisc);
        d.phy_wr(kPhyAux, kPhyAuxPower);
        (void)d.phy_rd(kPhyIrqStatus);
        d.phy_wr(kPhyIrqMask, 0xFFFFu);

        if (d.config & kConfigCapacitive) {
            d.phy_wr(kPhyAux, kPhyAuxTest << 12 | kPhyAuxMisc);
            d.phy_wr(kPhyAux, d.phy_rd(kPhyAux) | 1u << 10 | kPhyAuxTest);
        }

        // Energy Efficient Ethernet needs firmware on this chip, so do not offer it.
        d.wr(kCpmuEeeMode, d.rd(kCpmuEeeMode) & ~(1u << 7));
        d.phy_wr(kMmdCtrl, kMmdAutoneg);
        d.phy_wr(kMmdData, kMmdEeeAdvertise);
        d.phy_wr(kMmdCtrl, kMmdNoIncrement | kMmdAutoneg);
        d.phy_wr(kMmdData, 0);
    } else {
        (void)d.phy_rd(kPhyIrqStatus);
        d.phy_wr(kPhyIrqMask, 0xFFFFu);
    }

    d.phy_wr(kAdvertise, kAdv10And100 | kAdvPause);
    d.phy_wr(kGigCtrl, d.gigabit ? kGigAdvertise : 0);
    if (d.is_5704 || d.is_5705) return d.mdio(kMiWrite, kBmcr, kBmcrAutoneg, nullptr);
    d.phy_wr(kBmcr, kBmcrAutoneg);
    return true;
}

// Also brings the MAC in line with the speed, duplex mode and flow control that were negotiated.
bool tg3_link_up(NicDev* self) {
    Tg3& d = dev(self);
    if (d.failed) return false;
    const bool was = d.link;
    if (d.is_serdes) {
        const uint32_t st = d.rd(kMacStatus);
        const bool up = (st & (kMacStatusPcsSynced | kMacStatusSigDetect)) != 0u;
        d.link = up;
        if (d.link != was) {
            usr::KlogLine(*d.ipc).s("tg3: SerDes link ").s(up ? "up, 1000 MBit/s" : "down");
        }
        if (!d.link) return false;
        const uint32_t mode = (d.mac_mode & ~kMacLinkBits) | kMacPortTbi;
        if (mode != d.mac_mode) d.wr_wait(kMacMode, d.mac_mode = mode, 40);
        return true;
    }
    (void)d.phy_rd(kBmsr); // a lost link is latched until read
    const bool up = (d.phy_rd(kBmsr) & kBmsrLink) != 0;
    const uint32_t speed = up ? d.phy_rd(kPhyAuxStatus) >> 8 & 7u : 0; // 1-2: 10, 3-5: 100, 6-7: 1000 MBit/s
    const bool gigabit = speed >= 6, half = speed == 1 || speed == 3 || speed == 6;
    d.link = speed != 0;
    d.negotiated = {gigabit ? 1000u : speed >= 3 ? 100u : speed ? 10u : 0u, d.link && !half};
    if (d.link != was) {
        usr::KlogLine log(*d.ipc);
        log.s("tg3: link ").s(up ? "up, " : "down");
        if (up) log.u(gigabit ? 1000 : speed >= 3 ? 100 : 10).s(half ? " MBit/s half duplex" : " MBit/s");
    }
    if (!d.link) return false;

    const uint32_t mode = (d.mac_mode & ~kMacLinkBits) | (gigabit ? kMacPortGmii : kMacPortMii) | (half ? kMacHalfDuplex : 0);
    const bool pause = !half && (d.phy_rd(kPartner) & kAdvPause);
    const uint32_t rx = (d.rx_mode & ~kRxFlowCtrl) | (pause ? kRxFlowCtrl : 0);
    const uint32_t tx = (d.tx_mode & ~kTxFlowCtrl) | (pause ? kTxFlowCtrl : 0);
    if (rx != d.rx_mode) d.wr_wait(kMacRxMode, d.rx_mode = rx, 10);
    if (tx != d.tx_mode) d.wr_wait(kMacTxMode, d.tx_mode = tx, 10);
    if (mode != d.mac_mode) {
        d.wr_wait(kMacMode, d.mac_mode = mode, 40);
        d.wr(kMacTxLengths, 2u << 12 | 6u << 8 | (gigabit && half ? 0xFFu : 32u));
    }
    return true;
}

void post_rx(Tg3& d, uint32_t buf) {
    const uint64_t pa = d.rx_bufs[buf / kRxChunk].pa + static_cast<uint64_t>(buf % kRxChunk) * kRxBufSize;
    volatile RxDesc& r = d.ring<RxDesc>(0)[d.rx_prod];
    r.addr_hi = abi::cpu_to_le32(hi32(pa));
    r.addr_lo = abi::cpu_to_le32(lo32(pa));
    r.idx_len = abi::cpu_to_le32(kRxMaxFrame);
    r.type_flags = abi::cpu_to_le32(kRxdEnd);
    r.opaque = abi::cpu_to_le32(kRxdStd | buf);
    d.rx_prod = (d.rx_prod + 1u) % kRxStdRing;
}

// LED control register: steered by the MAC or the PHY, as wired on the board.
uint32_t led_mode(uint32_t config) {
    constexpr uint32_t kPhy1 = 1u << 11, kPhy2 = 1u << 12;
    switch (config & (3u << 15 | 3u << 2)) {
    case 0: return 0;
    case 2u << 2: return kPhy2;
    case 1u << 15: return 1u << 14 | kPhy1 | kPhy2; // shared
    case 2u << 15: return 1u << 13;
    case 3u << 15: return 1u << 15 | kPhy1 | kPhy2; // combined
    default: return kPhy1;
    }
}

// Register setup between the chip reset and the first frame.
bool start(Tg3& d) {
    usr::pci_dma_on(*d.ipc, d.bdf); // all blocks stand still until they are enabled below
    if (d.is_pcie()) {
        d.wr(kCpmuPadRing, d.rd(kCpmuPadRing) | 1u << 18); // prevents transmit hangs
        const uint32_t grc = d.rd(kGrcMode);
        d.wr(kGrcMode, (grc & ~kGrcPciePortMask) | kGrcPcieDataLink); // window to the PCIe data link registers
        d.wr(kPcieDataLinkFts, (d.rd(kPcieDataLinkFts) & ~0xFFu) | 0x2Cu);
        d.wr(kGrcMode, grc);
        d.wr(kCpmu10MbClk, (d.rd(kCpmu10MbClk) & ~(0x1Fu << 16)) | 0x13u << 16);
        d.wr(kDmaRwCtrl, d.rd(kDmaRwCtrl) | kDmaRwNoCacheAlign);
    } else if (d.is_5704) {
        const bool conv_pci = (d.rd(kPciState) & kPciStateConvPci) != 0u;
        d.wr(kDmaRwCtrl, (d.rd(kDmaRwCtrl) & 0x0000FFFFu) | (conv_pci ? kDmaRw5704Pci : kDmaRw5704Pcix));
    } else if (d.is_5705) {
        d.wr(kDmaRwCtrl, kDmaRw5705);
    } else {
        // BCM5714/BCM5715 PCI-X: keep 1-DMA watermark and clean PCI-X read/write bursts.
        d.wr(kDmaRwCtrl, (d.rd(kDmaRwCtrl) & 0x0000FFFFu) | 0x76140000u);
    }
    d.wr(kGrcMode, kGrcSwap | kGrcHostRings | kGrcNoTxPseudoSum | (d.is_5704 ? 0u : kGrcIrqOnMac));
    d.wr(kGrcMiscCfg, (d.rd(kGrcMiscCfg) & ~0xFEu) | 65u << 1); // timer prescaler: 66 MHz to 1 MHz

    if (d.is_5704) {
        // Pre-5705 Tigon3 requires explicit internal SRAM MBUF and DMA descriptor pool bounds.
        d.wr(kBufMgrMbPoolAddr, kSramMbufPoolBase);
        d.wr(kBufMgrMbPoolSize, kSramMbufPoolSize64);
        d.wr(kRdmaLowWater, 0x50);
        d.wr(kMacRxLowWater, 0x20);
        d.wr(kMbufHighWater, 0x60);
        d.wr(kBufMgrDmaDescPoolAddr, kSramDmaDescPoolBase);
        d.wr(kBufMgrDmaDescPoolSize, kSramDmaDescPoolSize);
    } else if (d.is_5715) {
        d.wr(kRdmaLowWater, 0x10);
        d.wr(kMacRxLowWater, 0x10);
        d.wr(kMbufHighWater, 0x60);
    } else {
        d.wr(kRdmaLowWater, 0);
        d.wr(kMacRxLowWater, d.is_5705 ? 0x10 : 0x2A);
        d.wr(kMbufHighWater, d.is_5705 ? 0x60 : 0xA0);
    }
    d.wr(kDmaLowWater, 5);
    d.wr(kDmaHighWater, 10);
    d.wr(kBufMgr, kEnable | kAttn);
    if (!d.wait(kBufMgr, kEnable, kEnable)) return false;

    d.rx_prod = d.rx_cons = d.tx_prod = 0;
    __builtin_memset(reinterpret_cast<void*>(d.rings.va + kStatusOff), 0, sizeof(Status));
    const uint32_t bufs = d.rx_count();
    d.wr(kRcvStdThreshold, bufs / 8u);
    if (d.is_5704) {
        d.wr(kRcvMiniThreshold, 0);
        d.wr(kRcvJumboThreshold, 0);
    }
    if (d.is_pcie()) d.wr(kStdReplenish, 128);
    d.wr(kRcvStdBd, hi32(d.rings.pa));
    d.wr(kRcvStdBd + 4, lo32(d.rings.pa));
    // Pre-5705 standard RX RCB encodes max frame length in bits [31:16] (ring size is fixed at 512).
    d.wr(kRcvStdBd + 8, d.is_5704 ? (kRxMaxFrame << 16) : ((kRxStdRing << 16) | (d.is_pcie() ? kRxMaxFrame << 2 : 0u)));
    d.wr(kRcvStdBd + 12, kSramRxDescs);
    if (d.is_pcie() || d.is_5704) d.wr(kRcvJumboBd + 8, kRcbDisabled);
    if (d.is_5704) d.wr(kRcvMiniBd + 8, kRcbDisabled);
    for (uint32_t i = 0; i < bufs; ++i) if (!d.rx_held[i]) post_rx(d, i);
    d.wr(kMboxRxStdProd, d.rx_prod);

    auto rcb = [&](uint32_t at, uint32_t ring_off, uint32_t entries, uint32_t nic_addr = 0) {
        const uint64_t pa = d.rings.pa + ring_off;
        d.sram_wr(at, hi32(pa));
        d.sram_wr(at + 4, lo32(pa));
        d.sram_wr(at + 8, entries << 16);
        if (nic_addr) d.sram_wr(at + 12, nic_addr);
    };
    // The BCM5705 has only one transmit and one return ring; BCM5704 has 16 of each.
    if (d.is_5704) {
        for (uint32_t i = 1; i < 16; ++i) d.sram_wr(kSramSendRcb + i * kRcbSize + 8, kRcbDisabled);
        for (uint32_t i = 1; i < 16; ++i) d.sram_wr(kSramReturnRcb + i * kRcbSize + 8, kRcbDisabled);
    } else if (!d.is_5705) {
        d.sram_wr(kSramSendRcb + kRcbSize + 8, kRcbDisabled);
        for (uint32_t i = 1; i < 4; ++i) d.sram_wr(kSramReturnRcb + i * kRcbSize + 8, kRcbDisabled);
    }
    d.wr(kMboxInt, 1);
    d.wr(kMboxTxProd, 0);
    d.wr(kMboxRxRetCons, 0);
    d.wr(kStatusBlockHi, hi32(d.rings.pa + kStatusOff));
    d.wr(kStatusBlockLo, lo32(d.rings.pa + kStatusOff));
    rcb(kSramSendRcb, kTxOff, kTxRing, !d.is_pcie() ? kSramTxDescs : 0u);
    rcb(kSramReturnRcb, kRxRetOff, d.rx_ret_ring);

    const uint8_t* m = d.base.mac;
    uint32_t seed = 0;
    for (uint32_t i = 0; i < 6; ++i) seed += m[i];
    for (uint32_t i = 0; i < 4; ++i) {
        d.wr(kMacAddrHi + i * 8u, static_cast<uint32_t>(m[0]) << 8 | m[1]);
        d.wr(kMacAddrLo + i * 8u, static_cast<uint32_t>(m[2]) << 24 | static_cast<uint32_t>(m[3]) << 16 |
                                      static_cast<uint32_t>(m[4]) << 8 | m[5]);
    }
    d.wr(kMacBackoffSeed, seed & 0x3FFu);
    d.wr(kMacRxMtu, d.base.mtu + 14u + 4u + 4u); // header, VLAN tag and FCS
    d.wr(kMacTxLengths, 2u << 12 | 6u << 8 | 32u);
    d.wr(kMacRxRuleCfg, 1u << 3);
    d.wr(kRcvLpcConfig, 0x181);

    if (d.is_pcie()) d.wr(kRdmaReserve, d.rd(kRdmaReserve) | kRdmaOverflowFix);
    d.wr(kRcvStatsEnable, (d.is_5704 || d.is_5705) ? 0xFFFFFFu : d.rd(kRcvStatsEnable) & ~kRcvStatsDackFix);
    d.wr(kRcvStatsCtrl, 1);
    d.wr(kSndStatsEnable, 0xFFFFFF);
    d.wr(kSndStatsCtrl, 3);

    d.wr(kHostCc, 0);
    if (!d.wait(kHostCc, kEnable, 0)) return false;
    d.wr(kRxTicks, 20);
    d.wr(kTxTicks, 72);
    d.wr(kRxFrames, 5);
    d.wr(kTxFrames, kTxBufs / 2u);
    if (d.is_5704) {
        d.wr(kHostCcStatsTicks, 0); // disable periodic host stats block DMA
        d.wr(kHostCcStatusBlkNicAddr, kSramStatusBlk);
    }
    d.wr(kRxFramesInt, 5);
    d.wr(kTxFramesInt, 5);
    if (d.is_pcie()) {
        for (uint32_t i = 0; i < kExtraVectors; ++i)
            for (uint32_t reg = 0; reg < kCoalesceVecStride; reg += 4u) d.wr(kCoalesceVec1 + i * kCoalesceVecStride + reg, 0);
    }
    d.wr(kHostCc, d.hostcc_mode());

    d.wr(kRcvCc, kEnable | kAttn);
    d.wr(kRcvLpc, kEnable);
    d.mac_mode = kMacStatsAndDma | (d.is_serdes ? kMacPortTbi : kMacPortGmii);
    d.wr_wait(kMacMode, d.mac_mode, 40);
    d.mac_mode &= ~(1u << 12 | 1u << 15); // the clear bits act once
    const uint32_t local_ctrl = (d.rd(kGrcLocalCtrl) & kGrcGpio) | kGrcIrqOnAttn | kGrcAutoSeeprom;
    d.wr_wait(kGrcLocalCtrl, local_ctrl | ((d.is_5704 || d.is_5705) ? 0u : kGrcUartSel), 100);
    if (d.use_msi) {
        d.wr(kMsiMode, (d.rd(kMsiMode) & ~kMsiOneShotOff) | kEnable);
    } else if (!d.is_pcie()) {
        d.wr(kMsiMode, 0);
    }

    d.wr_wait(kWrMac, kEnable | kDmaErrors | (d.is_pcie() ? kWrStatusTagFix : 0u), 40);
    uint32_t rdmac = kEnable | kDmaErrors;
    if (!d.is_5705) rdmac |= kRdLongBurst;
    if (d.is_pcie()) rdmac |= kRdLso | (d.asic == kAsic57766 ? kRd2kRequests : 0u);
    d.wr_wait(kRdMac, rdmac, 40);
    d.wr(kRcvDcc, kEnable | kAttn);
    d.wr(kSndDataC, kEnable);
    d.wr(kSndBdC, kEnable | kAttn);
    d.wr(kRcvBdI, kEnable | kAttn);
    d.wr(kRcvDbdI, kEnable | kRcvDbdInvalidSize);
    d.wr(kSndDataI, kEnable | ((d.is_5704 || d.is_5705) ? 0u : 1u << 3));
    d.wr(kSndBdI, kEnable | kAttn);
    d.wr(kSndBds, kEnable | kAttn);

    d.wr(kMacLed, led_mode(d.config));
    d.wr(kMacEvent, 0); // the stack polls the link
    d.wr(kMacLowWmarkFrames, 1);
    for (uint32_t i = 0; i < 4; ++i) d.wr(kMacHash + i * 4u, ~0u); // all multicast
    for (uint32_t i = 0; i < 8; ++i) if (i < 2 || i > 3) d.wr(kMacRxRule + i * 8u, 0);
    d.tx_mode = kEnable | ((d.is_5704 || d.is_5705) ? 0u : kTxMbufLockupFix);
    d.wr_wait(kMacTxMode, d.tx_mode, 100);
    d.rx_mode = kEnable | kRxKeepVlan | (d.rx_mode & kRxPromisc);
    d.wr_wait(kMacRxMode, d.rx_mode, 10);
    return true;
}

void tg3_tx_kick(NicDev* self) {
    Tg3& d = dev(self);
    if (!d.tx_dirty) return;
    d.wr(kMboxTxProd, d.tx_prod);
    d.tx_dirty = false;
}

void tg3_rx_kick(NicDev* self) {
    Tg3& d = dev(self);
    if (!d.rx_dirty) return;
    d.wr(kMboxRxStdProd, d.rx_prod);
    d.rx_dirty = false;
}

// Free slots show up in the status block; a register read paces the wait.
bool tx_slot(Tg3& d) {
    const uint32_t c0 = d.hw_indices() >> 16;
    if ((d.tx_prod - c0) % kTxRing < kTxBufs) return true;
    tg3_tx_kick(&d.base);
    for (uint32_t i = 0; i < 50000u; ++i) {
        const uint32_t cons = d.hw_indices() >> 16;
        if ((d.tx_prod - cons) % kTxRing < kTxBufs) return true;
        if (d.rd(kMacMode) == ~0u) break;
    }
    return false;
}

void open_irq(Tg3& d) {
    if (d.irq_enabled) {
        d.wr(kMiscHostCtrl, kMiscHost);
        d.wr(kMboxInt, abi::le32_to_cpu(d.status()->tag) << 24);
    }
    d.wr(kHostCc, d.hostcc_mode() | kHostCcNow);
}

// The transmitter has stopped: says why and starts the chip over.
void restart(Tg3& d, abi::IoRing& ring) {
    usr::KlogLine(ring).s("tg3: transmitter stopped, restarting; rdmac ").x(d.rd(kRdMac + 4)).s(" wdmac ").x(d.rd(kWrMac + 4))
        .s(" flow ").x(d.rd(kHostCcFlowAttn)).s(" msi ").x(d.rd(kMsiMode + 4)).s(" index ").x(d.hw_indices());
    d.link = false;
    d.failed = !chip_reset(d, ring) || !phy_start(d) || !start(d);
    if (d.failed) usr::KlogLine(ring).s("tg3: restart failed");
    else open_irq(d);
}

bool tg3_tx_frame_iov(NicDev* self, abi::IoRing& ring,
                      const uint8_t* hdr, size_t hdr_len,
                      const uint8_t* p1, size_t len1,
                      const uint8_t* p2, size_t len2,
                      const TxOffload* /*offload*/) {
    Tg3& d = dev(self);
    const size_t len = hdr_len + len1 + len2;
    if (!d.link || !len || len > d.base.mtu + 18u) return false;
    if (!tx_slot(d)) { restart(d, ring); return false; }
    const uint32_t off = d.tx_prod % kTxBufs * kTxBufSize;
    auto* dst = reinterpret_cast<uint8_t*>(d.tx_bufs.va + off);
    uint8_t* p = dst;
    if (hdr_len) { nic_fast_copy(p, hdr, hdr_len); p += hdr_len; }
    if (len1)    { nic_fast_copy(p, p1, len1);     p += len1; }
    if (len2)    { nic_fast_copy(p, p2, len2);     p += len2; }
    uint32_t tx_len = static_cast<uint32_t>(len);
    if (tx_len < 60u) {
        __builtin_memset(p, 0, 60u - tx_len);
        tx_len = 60u;
    }
    const uint64_t pa = d.tx_bufs.pa + off;
    volatile TxDesc& t = d.ring<TxDesc>(kTxOff)[d.tx_prod];
    t.addr_hi = abi::cpu_to_le32(hi32(pa));
    t.addr_lo = abi::cpu_to_le32(lo32(pa));
    t.len_flags = abi::cpu_to_le32(tx_len << 16 | kTxdEnd);
    t.vlan = 0;
    d.tx_prod = (d.tx_prod + 1u) % kTxRing;
    d.tx_dirty = true;
    return true;
}

void tg3_tx_frame(NicDev* self, abi::IoRing& ring, const uint8_t* frame, size_t len) {
    (void)tg3_tx_frame_iov(self, ring, frame, len, nullptr, 0, nullptr, 0, nullptr);
}

bool tg3_rx_has_pending(const NicDev* self) {
    const Tg3& d = dev(self);
    return (d.hw_indices() & 0xFFFFu) != d.rx_cons;
}

void tg3_rx_repost(NicDev* self, uint32_t token) {
    Tg3& d = dev(self);
    if (token >= d.rx_count()) return;
    d.rx_held[token] = 0;
    post_rx(d, token);
    d.rx_dirty = true;
    ++d.base.rx_reposted;
}

bool tg3_rx_pop(NicDev* self, const volatile uint8_t** frame, uint32_t* len, uint32_t* token) {
    Tg3& d = dev(self);
    while (tg3_rx_has_pending(self)) {
        nic_mb();
        const volatile RxDesc& r = d.ring<RxDesc>(kRxRetOff)[d.rx_cons];
        const uint32_t buf = abi::le32_to_cpu(r.opaque) & 0xFFFFu, n = abi::le32_to_cpu(r.idx_len) & 0xFFFFu;
        const bool bad = (abi::le32_to_cpu(r.err_vlan) & kRxdErrors) || n < 18u || n > kRxMaxFrame;
        d.rx_cons = (d.rx_cons + 1u) % d.rx_ret_ring;
        d.wr(kMboxRxRetCons, d.rx_cons);
        if (buf >= d.rx_count()) continue;
        if (bad) {
            tg3_rx_repost(self, buf);
            continue;
        }
        *frame = reinterpret_cast<const volatile uint8_t*>(d.rx_bufs[buf / kRxChunk].va + buf % kRxChunk * kRxBufSize);
        *len = n - 4u; // without the FCS
        *token = buf;
        d.rx_held[buf] = 1;
        return true;
    }
    return false;
}

// The chip raises the next interrupt once its status tag differs from the one written here.
int32_t tg3_set_promisc(NicDev* self, abi::IoRing&, bool on) {
    Tg3& d = dev(self);
    if (d.failed) return abi::kErrIo;
    const uint32_t mode = on ? d.rx_mode | kRxPromisc : d.rx_mode & ~kRxPromisc;
    d.wr_wait(kMacRxMode, mode, 10);
    const uint32_t actual = d.rd(kMacRxMode);
    if (actual == ~0u || ((actual ^ mode) & kRxPromisc)) return abi::kErrIo;
    d.rx_mode = mode; // link changes and transmitter recovery use this cached mode
    return abi::kErrOk;
}

void tg3_ack_irq(NicDev* self) {
    Tg3& d = dev(self);
    // INTx can arrive before the DMA status write on conventional PCI.
    // Read PCI state to flush it, and avoid rearming a shared interrupt
    // that belongs to another device. Flush the posted ACK before unmask.
    if (!d.use_msi) {
        constexpr uint32_t kIntNotActive = 1u << 1;
        if (d.rd(kPciState) & kIntNotActive) return;
        d.wr(kMboxInt, 1);
        (void)d.rd(kMboxInt);
    }
    d.wr(kMboxInt, abi::le32_to_cpu(d.status()->tag) << 24);
    if (!d.use_msi) (void)d.rd(kMboxInt);
}

void tg3_stop(NicDev* self, abi::IoRing& ring) {
    Tg3& d = dev(self);
    (void)chip_reset(d, ring);
    d.rx_bufs.reset();
    d.rx_held.reset();
}

} // namespace

NicDev* probe_tg3_pci(abi::IoRing& ring, const abi::PciDevInfo& pinfo) {
    NicProbe<Tg3> probe(ring);
    if (!probe.dev) return nullptr;
    auto fail = [&](const char* why, uint32_t value) -> NicDev* {
        usr::KlogLine(ring).s("tg3: ").s(why).s(" ").x(value);
        return nullptr;
    };
    const uintptr_t mmio = abi::pci_bar_va(pinfo, 0);
    if (!mmio || pinfo.bar[0].map_size < kRegBytes) return fail("registers not mapped, size", static_cast<uint32_t>(pinfo.bar[0].map_size));
    Tg3& d = *probe.dev;
    d.ipc = &ring;
    d.mmio = mmio;
    d.bdf = abi::pci_encode_bdf(pinfo.bus, pinfo.slot, pinfo.func);
    d.pid = pinfo.owner_pid;
    d.is_5704 = (pinfo.device == abi::kPciDevBcm5704 || pinfo.device == abi::kPciDevBcm5704S);
    d.is_5705 = pinfo.device == abi::kPciDevBcm5705M;
    d.is_5715 = (pinfo.device == abi::kPciDevBcm5714 || pinfo.device == abi::kPciDevBcm5714S ||
                 pinfo.device == abi::kPciDevBcm5715 || pinfo.device == abi::kPciDevBcm5715S);
    d.is_serdes = (pinfo.device == abi::kPciDevBcm5704S || pinfo.device == abi::kPciDevBcm5714S ||
                   pinfo.device == abi::kPciDevBcm5715S);
    d.rx_ret_ring = (d.is_pcie() || d.is_5704) ? kRxRetRingMax : kRxRetRingPci;
    d.gigabit = pinfo.device != abi::kPciDevBcm57791 && pinfo.device != abi::kPciDevBcm57795;

    const uint16_t msi_cap = usr::pci_find_cap(ring, d.bdf, abi::kPciCapIdMsi);
    uint32_t msi_hdr = 0;
    if (!d.is_5704 && !d.is_5705 && msi_cap && usr::pci_cfg_read32(ring, d.bdf, msi_cap, &msi_hdr)) {
        d.use_msi = !d.is_5715 || ((msi_hdr & (1u << 16)) != 0u);
    }

    const uint16_t pm = usr::pci_find_cap(ring, d.bdf, abi::kPciCapIdPm);
    uint32_t pm_ctl = ~0u;
    if (pm && usr::pci_cfg_read32(ring, d.bdf, static_cast<uint16_t>(pm + 4u), &pm_ctl) && (pm_ctl & 3u)) { // asleep
        usr::pci_cfg_write_masked(ring, d.bdf, static_cast<uint16_t>(pm + 4u), 0, 3u);
        sleep_ms(ring, 20);
    }
    uint32_t rev = ~0u;
    if (!d.is_pcie()) {
        uint32_t mhc = ~0u;
        (void)usr::pci_cfg_read32(ring, d.bdf, kMiscHostCtrl, &mhc);
        rev = mhc >> 16;
        if (d.is_5704) {
            usr::KlogLine(ring).s("tg3: BCM5704 PCI-X revision ").x(rev).s(" irq ").u(pinfo.irq);
            if ((rev >> 12) != (kRev5704Base >> 12)) return fail("unexpected BCM5704 ASIC revision", rev);
            d.asic = kAsic5704;
        } else if (d.is_5705) {
            usr::KlogLine(ring).s("tg3: BCM5705M PCI revision ").x(rev).s(" irq ").u(pinfo.irq);
            if ((rev >> 12) != (kRev5705A0 >> 12)) return fail("unexpected BCM5705M ASIC revision", rev);
        } else {
            d.asic = (pinfo.device == abi::kPciDevBcm5715 || pinfo.device == abi::kPciDevBcm5715S) ? kAsic5715 : kAsic5714;
        }
    } else {
        (void)usr::pci_cfg_read32(ring, d.bdf, kProductId, &rev);
        d.asic = rev >> 12;
        if ((d.asic != kAsic57765 && d.asic != kAsic57766) || rev == kRev57765A0) return fail("unknown chip", rev);
    }

    d.revision = rev;

    uint32_t irq_number = pinfo.irq;
    if ((d.is_5704 || d.is_5705) && msi_cap) {
        auto request = usr::make_sqe(abi::OpCode::kDevMap, 0, 0, 0, abi::kDevMapPciIntx, 103);
        request.aux[0] = d.bdf;
        const int32_t intx = usr::ring_call(ring, request);
        irq_number = intx > 0 ? static_cast<uint32_t>(intx) : 0u;
        usr::KlogLine(ring).s("tg3: INTx route ").u(irq_number).s(" result ").x(static_cast<uint32_t>(intx));
    }

    // Word order of the registers first: the firmware may have left another one.
    usr::pci_cfg_write_masked(ring, d.bdf, kMiscHostCtrl, kMiscHost | kMiscHostMaskInt, ~0u);
    d.wr(kRegBase, 0);
    const uint32_t mac_hi = d.rd(kMacAddrHi), mac_lo = d.rd(kMacAddrLo);
    if (!chip_reset(d, ring)) return nullptr;

    const uint32_t sram_hi = d.sram_rd(kSramMacHi);
    if (sram_hi >> 16 == 0x484Bu) mac_from(d.base.mac, sram_hi, d.sram_rd(kSramMacLo));
    if (!valid_mac(d.base.mac)) mac_from(d.base.mac, mac_hi, mac_lo); // as set by the firmware driver
    if ((d.is_5704 || d.is_5705) && !valid_mac(d.base.mac)) mac_from(d.base.mac, d.rd(kMacAddrHi), d.rd(kMacAddrLo));
    if (!valid_mac(d.base.mac)) return fail("no MAC address, memory has", sram_hi);
    if (d.is_5705) {
        uint32_t id1 = 0, id2 = 0;
        if (!d.mdio(kMiRead, kPhyId1, 0, &id1) || !d.mdio(kMiRead, kPhyId2, 0, &id2))
            return fail("cannot read BCM5705M PHY ID, MDIO", d.rd(kMiCom));
        usr::KlogLine(ring).s("tg3: BCM5705M reset complete, PHY ").x(id1 << 16 | id2)
            .s(" PCI state ").x(d.rd(kPciState)).s(" board config ").x(d.sram_rd(kSramBoardConfig));
    }
    if (!phy_start(d)) return fail("PHY does not answer, MDIO", d.rd(kMiCom));

    // BCM57766 overflows status block addresses above 2 GiB; BCM5714/5715 has a 40-bit PCI-X DMA limit (kDma32 safe).
    const uint64_t buf_limit = d.is_pcie() ? 0ull : kDma32;
    const uint64_t ring_limit = d.asic == kAsic57766 ? (1ull << 31) : buf_limit;
    const uint32_t rx_target = d.is_5705 ? kRxBufs5705 : kRxBufs;
    if (!dma_alloc(d, ring, kRingBytes, &d.rings, ring_limit)) return fail("no memory for the rings", kRingBytes);
    DmaBuf chunk{};
    if (dma_alloc(d, ring, kTxBufs * kTxBufSize, &d.tx_bufs, buf_limit)) {
        while (d.rx_count() < rx_target && dma_alloc(d, ring, kRxChunk * kRxBufSize, &chunk, buf_limit) && d.rx_bufs.push(chunk)) {}
    }
    if (d.rx_bufs.empty() || !d.rx_held.resize(d.rx_count())) return fail("no memory for buffers", d.rx_count());
    for (uint8_t& h : d.rx_held) h = 0;
    if (!start(d)) {
        (void)fail("does not start, buffer manager", d.rd(kBufMgr));
        tg3_stop(&d.base, ring);
        return nullptr;
    }

    if (d.is_5705) {
        usr::KlogLine(ring).s("tg3: BCM5705M DMA rings ").x(lo32(d.rings.pa)).s(" posted ").u(d.rx_prod)
            .s(" PHY status ").x(d.phy_rd(kBmsr)).s(" DMA mode ").x(d.rd(kDmaRwCtrl))
            .s(" MAC status ").x(d.rd(kMacStatus));
    }
    const bool irq = irq_number && nic_claim_irq(&d.base, ring, irq_number);
    if (d.is_5704 || d.is_5705) d.irq_enabled = irq;
    d.base.vlan_mtu = true;
    d.base.name           = "tg3";
    d.base.rx_ring_size   = d.rx_count();
    d.base.needs_rx_poll_sleep = true;
    d.base.tx_frame       = tg3_tx_frame;
    d.base.tx_frame_iov   = tg3_tx_frame_iov;
    d.base.tx_kick        = tg3_tx_kick;
    d.base.rx_kick        = tg3_rx_kick;
    d.base.rx_has_pending = tg3_rx_has_pending;
    d.base.rx_pop         = tg3_rx_pop;
    d.base.rx_repost      = tg3_rx_repost;
    d.base.ack_irq        = tg3_ack_irq;
    d.base.set_promisc    = tg3_set_promisc;
    d.base.link_up        = tg3_link_up;
    d.base.link_mode      = [](NicDev* self) { return dev(self).negotiated; };
    d.base.stop           = tg3_stop;
    open_irq(d);
    {
        usr::KlogLine log(ring);
        log.s("tg3: chip ").x(rev).s(" mac ");
        for (uint32_t i = 0; i < 6; ++i) log.s(i ? ":" : "").x(d.base.mac[i], 2);
        log.s(irq ? " irq " : " polled, irq ").u(irq_number).s(" config ").x(d.config);
    }
    return probe.done();
}

} // namespace net
