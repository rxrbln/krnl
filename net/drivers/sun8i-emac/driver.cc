// Allwinner A64 Ethernet MAC with the PINE A64+ RGMII PHY
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "abi/platform.h"
#include "common/klog.h"
#include "drivers/nic.h"

namespace net {
namespace {

enum Reg : uint32_t {
    kBasicCtl = 0x00, kDmaCtl = 0x04, kIrqStatus = 0x08, kIrqEnable = 0x0c,
    kTxCtl = 0x10, kTxDma = 0x14, kTxList = 0x20,
    kRxCtl = 0x24, kRxDma = 0x28, kRxList = 0x34, kRxFrameFilter = 0x38,
    kMdioAddr = 0x48, kMdioData = 0x4c, kMacHigh = 0x50, kMacLow = 0x54,
};
constexpr uint32_t kOwned = 1u << 31, kEnable = 1u << 31;
constexpr uint32_t kDmaStart = 1u << 31, kDmaEnable = 1u << 30, kFifoFrame = 1u << 1;
constexpr uint32_t kRxIrq = 1u << 8;
constexpr uint32_t kRxError = 0x400068dbu, kRxSingle = (1u << 9) | (1u << 8);
constexpr uint32_t kRxCount = 32, kTxCount = 16, kBuffer = 2048, kRxSize = kBuffer - 4;
constexpr uint32_t kPhy = 1, kPhyStatus = 0x11;

struct Descriptor {
    uint32_t status;
    uint32_t control;
    uint32_t buffer;
    uint32_t next;
};
static_assert(sizeof(Descriptor) == 16);

struct Dma {
    Descriptor rx[kRxCount];
    Descriptor tx[kTxCount];
    alignas(64) uint8_t frames_rx[kRxCount][kBuffer];
    alignas(64) uint8_t frames_tx[kTxCount][kBuffer];
};

struct Emac {
    NicDev base;
    volatile uint32_t* regs;
    Dma* dma;
    uint32_t rx_head;
    uint32_t tx_tail;

    uint32_t read(Reg r) const { return abi::le32_to_cpu(regs[r / 4]); }
    void write(Reg r, uint32_t value) { regs[r / 4] = abi::cpu_to_le32(value); }
};

Emac& mac(NicDev* nic) { return *reinterpret_cast<Emac*>(nic); }
const Emac& mac(const NicDev* nic) { return *reinterpret_cast<const Emac*>(nic); }

uint32_t status(const Descriptor& d) {
    return abi::le32_to_cpu(*reinterpret_cast<const volatile uint32_t*>(&d.status));
}

void give_to_dma(Descriptor& d) {
    nic_mb();
    *reinterpret_cast<volatile uint32_t*>(&d.status) = abi::cpu_to_le32(kOwned);
    nic_mb();
}

int mdio_read(Emac& d, uint32_t reg) {
    constexpr uint32_t kBusy = 1u, kDiv128 = 3u << 20;
    d.write(kMdioAddr, kDiv128 | (kPhy << 12) | (reg << 4) | kBusy);
    for (unsigned spin = 0; spin < 20000u; ++spin)
        if (!(d.read(kMdioAddr) & kBusy)) return d.read(kMdioData) & 0xffff;
    return -1;
}

int32_t set_promisc(NicDev* nic, abi::IoRing&, bool on) {
    auto& d = mac(nic);
    constexpr uint32_t kReceiveAll = 1u;
    const uint32_t filter = d.read(kRxFrameFilter);
    d.write(kRxFrameFilter, on ? filter | kReceiveAll : filter & ~kReceiveAll);
    return ((d.read(kRxFrameFilter) & kReceiveAll) != 0) == on ? abi::kErrOk : abi::kErrIo;
}

bool link_up(NicDev* nic) {
    auto& d = mac(nic);
    const int phy = mdio_read(d, kPhyStatus);
    if (phy < 0 || phy == 0xffff || (phy & 0x0c00) != 0x0c00) return false;
    const unsigned speed = (phy >> 14) & 3u;
    if (speed > 2u) return false;
    const uint32_t mac_speed = speed == 2u ? 0u : speed == 1u ? 3u : 2u;
    const uint32_t old = d.read(kBasicCtl);
    const uint32_t next = (old & ~0xdu) | (mac_speed << 2) | ((phy >> 13) & 1u);
    if (old != next) d.write(kBasicCtl, next);
    return true;
}

void tx_frame(NicDev* nic, abi::IoRing&, const uint8_t* frame, size_t len) {
    auto& d = mac(nic);
    Descriptor& desc = d.dma->tx[d.tx_tail];
    if (!len || len > 1518u || (status(desc) & kOwned)) return;
    const size_t padded = len < 60u ? 60u : len;
    uint8_t* buf = d.dma->frames_tx[d.tx_tail];
    nic_fast_copy(buf, frame, len);
    for (size_t i = len; i < padded; ++i) buf[i] = 0;
    desc.control = abi::cpu_to_le32(static_cast<uint32_t>(padded) | (1u << 24) | (3u << 29));
    give_to_dma(desc);
    d.tx_tail = (d.tx_tail + 1u) % kTxCount;
    d.write(kTxDma, d.read(kTxDma) | kDmaStart);
}

bool rx_pending(const NicDev* nic) {
    const auto& d = mac(nic);
    return !(status(d.dma->rx[d.rx_head]) & kOwned);
}

void rx_repost(NicDev* nic, uint32_t token) {
    auto& d = mac(nic);
    give_to_dma(d.dma->rx[token]);
    d.write(kRxDma, d.read(kRxDma) | kDmaStart);
}

bool rx_pop(NicDev* nic, const volatile uint8_t** frame, uint32_t* len, uint32_t* token) {
    auto& d = mac(nic);
    for (uint32_t i = 0; i < kRxCount; ++i) {
        const uint32_t n = d.rx_head, st = status(d.dma->rx[n]);
        if (st & kOwned) return false;
        d.rx_head = (n + 1u) % kRxCount;
        const uint32_t bytes = (st >> 16) & 0x3fffu;
        if (!(st & kRxError) && (st & kRxSingle) == kRxSingle && bytes >= 64u && bytes <= 1522u) {
            nic_mb();
            *frame = d.dma->frames_rx[n];
            *len = bytes - 4u; // hardware reports the FCS as part of the received length
            *token = n;
            return true;
        }
        rx_repost(nic, n);
    }
    return false;
}

void ack(NicDev* nic) {
    auto& d = mac(nic);
    d.write(kIrqStatus, d.read(kIrqStatus));
}

bool wait_for_reset(Emac& d, abi::IoRing& ring) {
    d.write(kDmaCtl, 1u);
    for (unsigned i = 0; i < 20; ++i) {
        if (!(d.read(kDmaCtl) & 1u)) return true;
        usr::sleep_ms(ring, 1u);
    }
    return false;
}

void stop(NicDev* nic, abi::IoRing& ring) {
    auto& d = mac(nic);
    d.write(kIrqEnable, 0);
    d.write(kRxCtl, 0);
    d.write(kTxCtl, 0);
    d.write(kRxDma, 0);
    d.write(kTxDma, 0);
    (void)wait_for_reset(d, ring);
}

} // namespace

NicDev* probe_sun8i_emac(abi::IoRing& ring, const abi::PlatformDevInfo& info) {
    if (!info.mmio_va || info.mmio_size <= kMacLow) return nullptr;
    NicProbe<Emac> probe(ring);
    if (!probe.dev) return nullptr;
    Emac& d = *probe.dev;
    d.regs = reinterpret_cast<volatile uint32_t*>(info.mmio_va);
    const int phy_id = mdio_read(d, 2u);
    if (phy_id != 0x001c) {
        usr::KlogLine(ring).s("sun8i-emac: Realtek PHY did not respond");
        return nullptr;
    }
    if (!wait_for_reset(d, ring)) {
        usr::KlogLine(ring).s("sun8i-emac: MAC reset timed out");
        return nullptr;
    }

    uint8_t bits = 0;
    for (uint8_t b : info.mac) bits |= b;
    if (!bits || (info.mac[0] & 1u)) {
        usr::KlogLine(ring).s("sun8i-emac: missing Ethernet address in the device tree");
        return nullptr;
    }
    for (unsigned i = 0; i < sizeof(info.mac); ++i) d.base.mac[i] = info.mac[i];
    d.write(kMacLow, abi::rd_le32(d.base.mac));
    d.write(kMacHigh, abi::rd_le16(d.base.mac + 4u));
    d.write(kIrqEnable, 0u);
    ack(&d.base);
    d.write(kDmaCtl, 8u << 24);

    uint64_t pa = 0;
    d.dma = reinterpret_cast<Dma*>(nic_dma_alloc(&d.base, ring, sizeof(Dma), &pa, kDma32));
    if (!d.dma) return nullptr;
    auto address = [&](const void* p) {
        return abi::cpu_to_le32(static_cast<uint32_t>(pa + reinterpret_cast<uintptr_t>(p) -
                                                     reinterpret_cast<uintptr_t>(d.dma)));
    };
    for (uint32_t i = 0; i < kRxCount; ++i) {
        d.dma->rx[i] = {abi::cpu_to_le32(kOwned), abi::cpu_to_le32(kRxSize),
            address(d.dma->frames_rx[i]), address(&d.dma->rx[(i + 1u) % kRxCount])};
    }
    for (uint32_t i = 0; i < kTxCount; ++i) {
        d.dma->tx[i] = {0, 0, address(d.dma->frames_tx[i]), address(&d.dma->tx[(i + 1u) % kTxCount])};
    }
    nic_mb();
    d.write(kRxList, abi::le32_to_cpu(address(d.dma->rx)));
    d.write(kTxList, abi::le32_to_cpu(address(d.dma->tx)));
    (void)link_up(&d.base);
    d.write(kRxDma, kFifoFrame | kDmaEnable);
    d.write(kTxDma, kFifoFrame | kDmaEnable);
    d.write(kRxCtl, kEnable);
    d.write(kTxCtl, kEnable);

    d.base.name = "sun8i-emac";
    d.base.rx_ring_size = kRxCount;
    d.base.set_promisc = set_promisc;
    d.base.tx_frame = tx_frame;
    d.base.rx_has_pending = rx_pending;
    d.base.rx_pop = rx_pop;
    d.base.rx_repost = rx_repost;
    d.base.ack_irq = ack;
    d.base.link_up = link_up;
    d.base.stop = stop;
    if (info.irq && nic_claim_irq(&d.base, ring, info.irq)) d.write(kIrqEnable, kRxIrq);
    return probe.done();
}

} // namespace net
