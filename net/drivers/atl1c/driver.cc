// Atheros AR8131 (L1C) and AR8132 (L2C) PCIe Ethernet
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "common/klog.h"
#include "common/read_all.h"
#include "drivers/nic.h"

namespace net {
namespace {

// Register and PHY reference: Linux atl1c and FreeBSD alc.
constexpr uint32_t kTwiCtrl = 0x0218, kPcieErrorSeverity = 0x010C;
constexpr uint32_t kPciePhy = 0x1000, kTwiStatus = 0x1108, kOtpCtrl = 0x12F0;
constexpr uint32_t kPower = 0x12F8, kLtssm = 0x12FC, kMaster = 0x1400;
constexpr uint32_t kPhyCtrl = 0x140C, kIdle = 0x1410, kMdio = 0x1414;
constexpr uint32_t kMacCtrl = 0x1480, kInterpacketGap = 0x1484;
constexpr uint32_t kMacLow = 0x1488, kMacHigh = 0x148C;
constexpr uint32_t kHalfDuplex = 0x1498, kFrameSize = 0x149C, kWake = 0x14A0;
constexpr uint32_t kLoadRings = 0x1534, kRxBaseHigh = 0x1540, kTxBaseHigh = 0x1544;
constexpr uint32_t kRxFreeBase = 0x1550, kRxFreeCount = 0x1560, kRxBufSize = 0x1564;
constexpr uint32_t kRxReturnBase = 0x1568, kRxReturnCount = 0x1578;
constexpr uint32_t kTxHighPriBase = 0x157C, kTxBase = 0x1580, kTxCount = 0x1584;
constexpr uint32_t kTxQueue = 0x1590, kRxQueue = 0x15A0, kRxFreeThresh = 0x15A4;
constexpr uint32_t kDmaCtrl = 0x15C0, kStatsTimer = 0x15C4;
constexpr uint32_t kRxProducer = 0x15E0, kTxProducer = 0x15F2, kTxConsumer = 0x15F6;
constexpr uint32_t kIrqStatus = 0x1600, kIrqMask = 0x1604, kIrqRetrigger = 0x1608;
constexpr uint32_t kHeaderSplit = 0x160C, kClockGating = 0x1814;

constexpr uint32_t kMasterReset = 1u, kMasterOobDisable = 1u << 6;
constexpr uint32_t kMasterAliveTimer = 1u << 7;
constexpr uint32_t kMasterIrqCoalesce = (1u << 10) | (1u << 11);
constexpr uint32_t kMasterClockSelectDisable = 1u << 12, kMasterIrqReadClear = 1u << 14;
constexpr uint32_t kMasterUsesEeprom = 1u << 31;
constexpr uint32_t kDmaAndMacBusy = 0xFFu;

constexpr uint32_t kMacEnable = (1u << 0) | (1u << 1);
constexpr uint32_t kMacFullDuplex = 1u << 5;
constexpr uint32_t kMacPromiscuous = 1u << 15;
constexpr uint32_t kMac10Or100 = 1u << 20, kMac1000 = 2u << 20;
constexpr uint32_t kMacDefaults = (1u << 6) | (1u << 7) | (7u << 10) |
                                 (1u << 25) | (1u << 26) | (1u << 30); // CRC, pad, preamble, multicast, broadcast, SW speed
constexpr uint32_t kTxQueueEnable = 1u << 5, kRxQueueEnable = 1u << 31;
constexpr uint32_t kTxQueueDefaults = (512u << 16) | (1u << 7) | (1u << 6) | (1u << 4) | 5u;
constexpr uint32_t kRxQueueDefaults = 8u << 20; // one queue, RSS off

constexpr uint32_t kIrqRx = 1u << 16, kIrqRxOverflow = (1u << 3) | (1u << 4);
constexpr uint32_t kIrqRxMask = kIrqRx | kIrqRxOverflow;

constexpr uint32_t kMdioRead = 1u << 21, kMdioStart = 1u << 23, kMdioBusy = 1u << 27;
constexpr uint8_t kPhyControl = 0, kPhyStatus = 1, kPhyId = 2;
constexpr uint8_t kPhyAdvertise = 4, kPhyAdvertise1000 = 9, kPhyLinkMode = 17;
constexpr uint32_t kPhyLinkUp = 1u << 2, kPhyModeResolved = 1u << 11, kPhyFullDuplex = 1u << 13;
constexpr uint32_t kPhySpeedMask = 3u << 14, kPhySpeed1000 = 2u << 14;

constexpr uint32_t kRxValid = 1u << 31, kRxLength = 0x3FFFu;
// Physical receive errors. The stack validates the protocol checksums.
constexpr uint32_t kRxBadFrame = (0xFu << 21) | (3u << 29);
constexpr uint32_t kTxEnd = 1u << 31;
constexpr uint32_t kRingSize = 64, kRingMask = kRingSize - 1u;
constexpr uint32_t kDmaBufSize = 1536, kMaxFrame = 1522, kFcsSize = 4;
// Each buffer stays within one 4 KiB page.
using PacketBuffer = uint8_t[2048];
constexpr uint32_t kPacketPoolBytes = kRingSize * sizeof(PacketBuffer);

struct TxDesc {
    uint32_t length;
    uint32_t flags;
    uint64_t address;
};

struct RxReturn {
    uint32_t buffers; // bits 19:16 count, bits 31:20 first free-ring slot
    uint32_t hash;
    uint32_t vlan;
    uint32_t status;
};

static_assert(sizeof(TxDesc) == 16 && offsetof(TxDesc, address) == 8);
static_assert(sizeof(RxReturn) == 16 && offsetof(RxReturn, status) == 12);

struct Rings {
    alignas(128) TxDesc tx[kRingSize];
    alignas(128) uint64_t rx_free[kRingSize];
    alignas(128) RxReturn rx_return[kRingSize];
};
static_assert(sizeof(Rings) <= abi::kDmaAllocMaxPages * 4096u);
static_assert(kPacketPoolBytes <= abi::kDmaAllocMaxPages * 4096u);

struct Atl1c {
    NicDev base;
    LinkMode negotiated{};
    uintptr_t mmio = 0;
    abi::IoRing* ring = nullptr;
    Rings* dma = nullptr;
    PacketBuffer* rx_buf = nullptr;
    PacketBuffer* tx_buf = nullptr;
    uint32_t tx_next = 0;
    uint32_t rx_return = 0;
    uint32_t rx_producer = kRingMask;
    uint32_t mac = kMacDefaults;
    uint32_t ring_pa = 0;
    uint32_t rx_pa = 0;
    uint32_t tx_pa = 0;
    uint32_t completion_boundary = 0;
    uint32_t mac_low = 0;
    uint16_t mac_high = 0;
    bool has_irq = false;
    bool gigabit = false;
    bool faulted = false;

    uint32_t read(uint32_t reg) const {
        return abi::le32_to_cpu(*reinterpret_cast<volatile uint32_t*>(mmio + reg));
    }
    void write(uint32_t reg, uint32_t value) const {
        *reinterpret_cast<volatile uint32_t*>(mmio + reg) = abi::cpu_to_le32(value);
    }
    uint16_t read16(uint32_t reg) const {
        return abi::le16_to_cpu(*reinterpret_cast<volatile uint16_t*>(mmio + reg));
    }
    void write16(uint32_t reg, uint16_t value) const {
        *reinterpret_cast<volatile uint16_t*>(mmio + reg) = abi::cpu_to_le16(value);
    }
    bool wait_clear(uint32_t reg, uint32_t mask, uint32_t timeout_ms = 20) const {
        for (uint32_t i = 0; i < timeout_ms; ++i) {
            if (!(read(reg) & mask)) return true;
            usr::sleep_ms(*ring, 1);
        }
        return !(read(reg) & mask);
    }
};

int mdio(const Atl1c& d, uint8_t reg, uint32_t command) {
    // Clause 22, internal PHY, suppressed preamble, 25 MHz / 4 MDC clock.
    d.write(kMdio, kMdioStart | (1u << 22) | (uint32_t(reg) << 16) | command);
    for (uint32_t i = 0; i < 512u; ++i) {
        const uint32_t v = d.read(kMdio);
        if (!(v & (kMdioStart | kMdioBusy))) return static_cast<uint16_t>(v);
    }
    return -1;
}

bool start_phy(const Atl1c& d) {
    // Clear hibernation and take the PHY through analog reset.
    d.write16(kPhyCtrl, 1u << 12);
    (void)d.read16(kPhyCtrl);
    usr::sleep_ms(*d.ring, 10);
    d.write16(kPhyCtrl, (1u << 12) | 1u);
    (void)d.read16(kPhyCtrl);
    usr::sleep_ms(*d.ring, 10);

    // AR813x PHY debug-port settings for analog calibration, clocking and cable detection.
    constexpr struct { uint8_t reg; uint16_t value; } settings[] = {
        {0x00, 0x02EF}, {0x04, 0x88BB}, {0x05, 0x2C46},
        {0x0B, 0x3C40}, {0x12, 0x4C04}, {0x29, 0x36DD}, {0x36, 0xE1AC},
    };
    for (const auto& s : settings)
        if (mdio(d, 0x1D, s.reg) < 0 || mdio(d, 0x1E, s.value) < 0) return false;

    const int phy = mdio(d, kPhyId, kMdioRead);
    // 802.3 selector and all 10/100 modes, with no pause advertisement.
    constexpr uint32_t advertise = 0x01E1;
    constexpr uint32_t autoneg = (1u << 15) | (1u << 12) | (1u << 9);
    return phy > 0 && phy != 0xFFFF && mdio(d, kPhyAdvertise, advertise) >= 0 &&
           mdio(d, kPhyAdvertise1000, d.gigabit ? 1u << 9 : 0u) >= 0 &&
           mdio(d, kPhyControl, autoneg) >= 0;
}

bool read_station(Atl1c& d, uint32_t& low, uint16_t& high) {
    low = d.read(kMacLow);
    high = static_cast<uint16_t>(d.read(kMacHigh));
    d.base.mac[0] = static_cast<uint8_t>(high >> 8);
    d.base.mac[1] = static_cast<uint8_t>(high);
    for (uint32_t i = 0; i < 4; ++i) d.base.mac[2 + i] = static_cast<uint8_t>(low >> (24u - 8u * i));
    return nic_mac_valid(d.base.mac);
}

bool load_station(Atl1c& d, uint32_t& low, uint16_t& high) {
    if (read_station(d, low, high)) return true;
    if (!(d.read(kMaster) & kMasterUsesEeprom) && !(d.read(kTwiStatus) & (1u << 29))) return false;
    // Firmware usually loaded the station address. Reload it if the registers are invalid.
    const uint32_t otp = d.read(kOtpCtrl);
    d.write(kOtpCtrl, otp | 2u);
    (void)d.read(kOtpCtrl);
    usr::sleep_ms(*d.ring, 1);
    constexpr uint32_t reload = 1u << 11;
    d.write(kTwiCtrl, d.read(kTwiCtrl) | reload);
    // A posted start may not be visible immediately. Wait before polling
    // and let the station registers settle after restoring the OTP clock.
    (void)d.read(kTwiCtrl);
    usr::sleep_ms(*d.ring, 10);
    const bool loaded = d.wait_clear(kTwiCtrl, reload, 100);
    d.write(kOtpCtrl, otp);
    (void)d.read(kOtpCtrl);
    usr::sleep_ms(*d.ring, 1);
    return loaded && read_station(d, low, high);
}

// Some machines supply the station address only during PXE. Accept a
// machine-local fallback for one PCI function, never overriding valid NVM.
// atl=BBBB:MMMMMMMMMMMM uses packed hex BDF and the six MAC octets.
bool fallback_station(Atl1c& d, uint32_t bdf, uint32_t& low, uint16_t& high) {
    usr::Vec<char> line;
    if (!usr::read_all(*d.ring, "/proc/cmdline", line)) return false;
    for (const char* p = line.data(); *p;) {
        if (*p <= ' ') { ++p; continue; }
        const char* start = p;
        while (*p > ' ') ++p;
        if (p - start != 21 || __builtin_memcmp(start, "atl=", 4) || start[8] != ':' ||
            usr::pci_parse_hex(start + 4, 4) != bdf) continue;
        for (unsigned i = 0; i < 6; ++i) {
            const uint32_t byte = usr::pci_parse_hex(start + 9 + 2 * i, 2);
            if (byte > 255) return false;
            d.base.mac[i] = static_cast<uint8_t>(byte);
        }
        const auto* m = d.base.mac;
        if (!nic_mac_valid(m)) return false;
        high = (uint16_t(m[0]) << 8) | m[1];
        low = (uint32_t(m[2]) << 24) | (uint32_t(m[3]) << 16) | (uint32_t(m[4]) << 8) | m[5];
        return true;
    }
    return false;
}

bool stop_engines(const Atl1c& d) {
    d.write(kRxQueue, d.read(kRxQueue) & ~kRxQueueEnable);
    d.write(kTxQueue, d.read(kTxQueue) & ~kTxQueueEnable);
    const bool queues_idle = d.wait_clear(kIdle, (1u << 2) | (1u << 3));
    d.write(kMacCtrl, d.read(kMacCtrl) & ~kMacEnable);
    return d.wait_clear(kIdle, kDmaAndMacBusy) && queues_idle;
}

void stop(NicDev* self, abi::IoRing&) {
    const auto& d = *reinterpret_cast<Atl1c*>(self);
    d.write(kIrqMask, 0);
    d.write(kIrqStatus, 0xFFFFFFFFu);
    if (!stop_engines(d)) {
        d.write(kMaster, d.read(kMaster) | kMasterOobDisable | kMasterReset);
        (void)d.wait_clear(kMaster, kMasterReset);
    }
}

bool reset(const Atl1c& d) {
    d.write(kIrqMask, 0);
    d.write(kIrqStatus, 0xFFFFFFFFu);
    (void)stop_engines(d);

    d.write(kPcieErrorSeverity, d.read(kPcieErrorSeverity) & ~((1u << 13) | (1u << 4)));
    d.write(kLtssm, d.read(kLtssm) & ~(1u << 12));
    d.write(kPciePhy, d.read(kPciePhy) | (1u << 2));
    // Keep the PCIe link awake and its SERDES clocked during normal operation.
    constexpr uint32_t power_clear = (1u << 30) | (0xFu << 16) | (1u << 13) | (1u << 12) | (1u << 6) | (1u << 3);
    constexpr uint32_t serdes_on = (1u << 7) | (1u << 5) | (1u << 4);
    d.write(kPower, (d.read(kPower) & ~power_clear) | serdes_on);

    const uint32_t master = d.read(kMaster) & ~(kMasterClockSelectDisable | kMasterIrqReadClear | kMasterIrqCoalesce);
    d.write(kMaster, master | kMasterAliveTimer | kMasterOobDisable | kMasterReset);
    (void)d.read(kMaster);
    usr::sleep_ms(*d.ring, 10);
    if (!d.wait_clear(kMaster, kMasterReset) || !d.wait_clear(kIdle, kDmaAndMacBusy)) return false;
    d.write(kIrqMask, 0);
    d.write(kIrqStatus, 0xFFFFFFFFu);
    d.write(kClockGating, 0);
    (void)d.read(kWake);
    d.write(kWake, 0);
    return true;
}

void program_rings(const Atl1c& d, uint32_t pa, uint32_t rx_pa, uint32_t tx_pa, uint32_t completion_boundary) {
    for (uint32_t i = 0; i < kRingSize; ++i) {
        d.dma->rx_free[i] = abi::cpu_to_le64(rx_pa + i * sizeof(PacketBuffer));
        d.dma->tx[i].address = abi::cpu_to_le64(tx_pa + i * sizeof(PacketBuffer));
    }
    d.write(kTxBaseHigh, 0);
    d.write(kTxBase, pa + offsetof(Rings, tx));
    d.write(kTxHighPriBase, 0);
    d.write(kTxCount, kRingSize);
    d.write(kRxBaseHigh, 0);
    d.write(kRxFreeBase, pa + offsetof(Rings, rx_free));
    d.write(kRxFreeCount, kRingSize);
    d.write(kRxBufSize, kDmaBufSize);
    d.write(kRxReturnBase, pa + offsetof(Rings, rx_return));
    d.write(kRxReturnCount, kRingSize);
    d.write(kHeaderSplit, 0);

    d.write(kFrameSize, kMaxFrame);
    d.write(kInterpacketGap, (0x60u << 24) | (0x40u << 16) | (0x50u << 8) | 0x60u);
    d.write(kHalfDuplex, (7u << 24) | (10u << 20) | (1u << 16) | (15u << 12) | 0x37u);
    d.write(kTxQueue, kTxQueueDefaults);
    d.write(kRxQueue, kRxQueueDefaults);
    d.write(kRxFreeThresh, (8u << 6) | 16u);
    // 128-byte DMA requests, out-of-order completion, no completion/statistics DMA blocks.
    d.write(kDmaCtrl, (1u << 24) | (4u << 16) | (15u << 11) | (1u << 10) | completion_boundary | (1u << 2));
    d.write(kStatsTimer, 0);
    d.write(kIrqRetrigger, 0);
    d.write(kMacCtrl, d.mac);
    nic_mb();
    d.write(kLoadRings, 1u);
    d.write16(kTxProducer, 0);
    d.write(kRxProducer, d.rx_producer);
}

bool link_up(NicDev* self) {
    auto& d = *reinterpret_cast<Atl1c*>(self);
    if (d.faulted) return false;
    d.negotiated = {};
    uint32_t mode = 0;
    // PHY link is latched low, so read twice to sample the current link.
    if (mdio(d, kPhyStatus, kMdioRead) >= 0) {
        const int status = mdio(d, kPhyStatus, kMdioRead);
        const int resolved = status >= 0 && (status & kPhyLinkUp) ? mdio(d, kPhyLinkMode, kMdioRead) : -1;
        if (resolved >= 0 && (resolved & kPhyModeResolved)) {
            const uint32_t speed = resolved & kPhySpeedMask;
            if (speed < kPhySpeed1000 || (speed == kPhySpeed1000 && d.gigabit)) {
                mode = kMacEnable | (speed == kPhySpeed1000 ? kMac1000 : kMac10Or100);
                d.negotiated = {speed == kPhySpeed1000 ? 1000u : speed ? 100u : 10u, (resolved & kPhyFullDuplex) != 0};
                if (resolved & kPhyFullDuplex) mode |= kMacFullDuplex;
            }
        }
    }

    const uint32_t mac = (d.mac & (kMacDefaults | kMacPromiscuous)) | mode;
    if (d.mac == mac) return mode != 0;
    if ((d.mac & kMacEnable) && !stop_engines(d)) {
        d.faulted = true;
        stop(self, *d.ring);
        usr::KlogLine(*d.ring).s("atl1c: link change could not stop DMA");
        return false;
    }
    d.mac = mac;
    if (mode) {
        d.write(kTxQueue, kTxQueueDefaults | kTxQueueEnable);
        d.write(kRxQueue, kRxQueueDefaults | kRxQueueEnable);
    }
    d.write(kMacCtrl, mac);
    return mode != 0;
}

void tx_frame(NicDev* self, abi::IoRing&, const uint8_t* frame, size_t len) {
    auto& d = *reinterpret_cast<Atl1c*>(self);
    if (d.faulted || !(d.mac & kMacEnable) || len < 14 || len > kMaxFrame - kFcsSize) return;
    const uint32_t slot = d.tx_next;
    const uint32_t next = (slot + 1u) & kRingMask;
    const uint16_t consumer = d.read16(kTxConsumer);
    if (consumer >= kRingSize || next == consumer) return; // leave one descriptor free
    d.dma->tx[slot].length = abi::cpu_to_le32(nic_copy_pad_tx(d.tx_buf[slot], frame, len));
    d.dma->tx[slot].flags = abi::cpu_to_le32(kTxEnd);
    nic_mb();
    d.tx_next = next;
    d.write16(kTxProducer, static_cast<uint16_t>(next));
}

bool rx_pending(const NicDev* self) {
    const auto& d = *reinterpret_cast<const Atl1c*>(self);
    const volatile RxReturn& r = d.dma->rx_return[d.rx_return];
    return !d.faulted && (abi::le32_to_cpu(r.status) & kRxValid);
}

bool rx_pop(NicDev* self, const volatile uint8_t** frame, uint32_t* len, uint32_t* token) {
    auto& d = *reinterpret_cast<Atl1c*>(self);
    if (d.faulted) return false;
    const volatile RxReturn& r = d.dma->rx_return[d.rx_return];
    const uint32_t status = abi::le32_to_cpu(r.status);
    if (!(status & kRxValid)) return false;
    nic_mb(); // the device publishes the status after writing the return record and payload
    const uint32_t info = abi::le32_to_cpu(r.buffers);
    const uint32_t count = (info >> 16) & 0xFu;
    const uint32_t slot = info >> 20;
    if (count == 0 || slot != ((d.rx_producer + 1u) & kRingMask)) {
        d.faulted = true;
        stop(self, *d.ring);
        usr::KlogLine(*d.ring).s("atl1c: invalid RX descriptor ").x(info);
        return false;
    }
    // Repost buffers from every completion, including a bad or multi-buffer frame.
    const uint32_t size = status & kRxLength;
    const bool valid = count == 1 && !(status & kRxBadFrame) && size >= 14u + kFcsSize && size <= kMaxFrame;
    *frame = valid ? d.rx_buf[slot] : nullptr;
    *len = valid ? size - kFcsSize : 0u;
    *token = count;
    return true;
}

void rx_repost(NicDev* self, uint32_t count) {
    auto& d = *reinterpret_cast<Atl1c*>(self);
    volatile RxReturn& r = d.dma->rx_return[d.rx_return];
    r.status = 0;
    d.rx_return = (d.rx_return + 1u) & kRingMask;
    d.rx_producer = (d.rx_producer + count) & kRingMask;
    nic_mb(); // release the return descriptor before advertising the free slots
    d.write(kRxProducer, d.rx_producer);
    self->rx_reposted += count;
}

void ack_irq(NicDev* self) {
    const auto& d = *reinterpret_cast<Atl1c*>(self);
    if (d.faulted) return;
    const uint32_t status = d.read(kIrqStatus) & kIrqRxMask;
    if (status) d.write(kIrqStatus, status); // W1C, with global disable clear
    if (status & kIrqRxOverflow) ++self->rx_overflows;
}

int32_t set_promisc(NicDev* self, abi::IoRing&, bool on) {
    auto& d = *reinterpret_cast<Atl1c*>(self);
    d.mac = on ? d.mac | kMacPromiscuous : d.mac & ~kMacPromiscuous;
    if (!d.faulted) d.write(kMacCtrl, d.mac);
    return abi::kErrOk;
}

void atl1c_suspend(NicDev* self, abi::IoRing& ring) {
    stop(self, ring);
}

bool atl1c_resume(NicDev* self, abi::IoRing& ring) {
    auto& d = *reinterpret_cast<Atl1c*>(self);
    d.ring = &ring;
    d.faulted = false;
    if (!reset(d) || !start_phy(d)) return false;
    for (uint32_t i = 0; i < kRingSize; ++i) d.dma->rx_return[i].status = 0;
    d.tx_next = 0;
    d.rx_return = 0;
    d.rx_producer = kRingMask;
    d.mac = (d.mac & kMacPromiscuous) | kMacDefaults;
    d.negotiated = {};
    d.write(kMacLow, d.mac_low);
    d.write(kMacHigh, d.mac_high);
    program_rings(d, d.ring_pa, d.rx_pa, d.tx_pa, d.completion_boundary);
    d.write(kIrqStatus, 0xFFFFFFFFu);
    d.write(kIrqStatus, 0);
    if (d.has_irq) d.write(kIrqMask, kIrqRxMask);
    (void)link_up(self);
    return true;
}

} // namespace

NicDev* probe_atl1c_pci(abi::IoRing& ring, const abi::PciDevInfo& pinfo) {
    const uintptr_t mmio = abi::pci_bar_va(pinfo, 0);
    if (!mmio || !abi::pci_bar_is_mem(pinfo, 0) || pinfo.bar[0].map_size < kClockGating + 4u) {
        usr::KlogLine(ring).s("atl1c: BAR0 register window unavailable");
        return nullptr;
    }
    NicProbe<Atl1c> probe(ring);
    if (!probe.dev) {
        usr::KlogLine(ring).s("atl1c: no memory for device state");
        return nullptr;
    }
    Atl1c& d = *probe.dev;
    d.mmio = mmio;
    d.ring = &ring;
    d.gigabit = pinfo.device == abi::kPciDevAtherosAr8131;
    d.base.vlan_mtu = true;
    d.base.name = "atl1c";

    uint32_t mac_low;
    uint16_t mac_high;
    const bool firmware_mac = read_station(d, mac_low, mac_high);
    if (!reset(d)) {
        usr::KlogLine(ring).s("atl1c: controller reset timed out");
        return nullptr;
    }
    const uint32_t bdf = abi::pci_encode_bdf(pinfo.bus, pinfo.slot, pinfo.func);
    if (!firmware_mac && !load_station(d, mac_low, mac_high)) {
        if (!fallback_station(d, bdf, mac_low, mac_high)) {
            usr::KlogLine(ring).s("atl1c: no valid station address");
            return nullptr;
        }
        usr::KlogLine(ring).s("atl1c: using configured station address");
    }
    if (!start_phy(d)) {
        usr::KlogLine(ring).s("atl1c: PHY initialization failed");
        return nullptr;
    }

    uint64_t ring_pa = 0, rx_pa = 0, tx_pa = 0;
    // Packet addresses are independent of the descriptor bases; allocate each region separately.
    d.dma = reinterpret_cast<Rings*>(nic_dma_alloc(&d.base, ring, sizeof(Rings), &ring_pa, kDma32));
    d.rx_buf = reinterpret_cast<PacketBuffer*>(nic_dma_alloc(&d.base, ring, kPacketPoolBytes, &rx_pa, kDma32));
    d.tx_buf = reinterpret_cast<PacketBuffer*>(nic_dma_alloc(&d.base, ring, kPacketPoolBytes, &tx_pa, kDma32));
    if (!d.dma || !d.rx_buf || !d.tx_buf) {
        usr::KlogLine(ring).s("atl1c: DMA allocation failed (rings, RX, TX) ")
                         .u(d.dma != nullptr).s(" ").u(d.rx_buf != nullptr).s(" ").u(d.tx_buf != nullptr);
        return nullptr;
    }
    const uint8_t pcie = usr::pci_find_cap(ring, bdf, abi::kPciCapIdExp);
    uint16_t link_ctrl = 0;
    if (pcie) (void)usr::pci_cfg_read16(ring, bdf, pcie + 0x10u, &link_ctrl);
    const uint32_t completion_boundary = (link_ctrl & (1u << 3)) ? (1u << 3) : 0;

    d.ring_pa = static_cast<uint32_t>(ring_pa);
    d.rx_pa = static_cast<uint32_t>(rx_pa);
    d.tx_pa = static_cast<uint32_t>(tx_pa);
    d.completion_boundary = completion_boundary;
    d.mac_low = mac_low;
    d.mac_high = mac_high;
    d.write(kMacLow, mac_low);
    d.write(kMacHigh, mac_high);
    program_rings(d, d.ring_pa, d.rx_pa, d.tx_pa, completion_boundary);
    usr::pci_dma_on(ring, pinfo);

    d.base.tx_frame = tx_frame;
    d.base.rx_has_pending = rx_pending;
    d.base.rx_pop = rx_pop;
    d.base.rx_repost = rx_repost;
    d.base.ack_irq = ack_irq;
    d.base.link_up = link_up;
    d.base.link_mode = [](NicDev* self) { return reinterpret_cast<Atl1c*>(self)->negotiated; };
    d.base.set_promisc = set_promisc;
    d.base.stop = stop;
    d.base.suspend = atl1c_suspend;
    d.base.resume = atl1c_resume;
    d.base.rx_ring_size = kRingSize;
    d.write(kIrqStatus, 0xFFFFFFFFu);
    d.write(kIrqStatus, 0);
    d.has_irq = nic_claim_irq(&d.base, ring, pinfo.irq);
    if (d.has_irq) d.write(kIrqMask, kIrqRxMask);
    usr::KlogLine(ring).s("atl1c: ").s(d.gigabit ? "AR8131" : "AR8132").s(" rev ").x(pinfo.rev);
    return probe.done();
}

} // namespace net
