// Intel e1000 / 8254x and 82579V Gigabit Ethernet driver
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "common/klog.h"
#include "drivers/nic.h"

namespace net {
namespace {

#if __SIZEOF_POINTER__ == 8 && !defined(__sparc__)
constexpr uint32_t kMaxRxRing = 128u;
#else
constexpr uint32_t kMaxRxRing = 32u;
#endif
constexpr uint32_t kTxDescCount = 16u;
constexpr uint32_t kTxDescMask  = kTxDescCount - 1u;
constexpr uint32_t kBufStride   = 2048u; // Matches RCTL.BSIZE = 00 (2048 B RX buffers)
constexpr uint32_t kTxBufStride = 1536u; // >= 1514 B Ethernet TX frame
constexpr uint32_t kTxPktBytes  = kTxDescCount * kTxBufStride;

// The PCH2 MAC shares the e1000 descriptor layout but has its own reset and PHY controls.
constexpr uintptr_t kCtrl = 0x0000, kStatus = 0x0008, kCtrlExt = 0x0018, kMdic = 0x0020;
constexpr uintptr_t kIntrMask = 0x00D0, kIntrClear = 0x00D8, kExtCnfCtrl = 0x0F00;
constexpr uintptr_t kRxCtrl = 0x0100, kTxCtrl = 0x0400, kRxFilterCtrl = 0x5008;
constexpr uintptr_t kFextNvm4 = 0x0024;
constexpr uintptr_t kRal = 0x5400, kRah = 0x5404;
constexpr uint32_t kRxAllUnicast = 1u << 3, kRxAllMulticast = 1u << 4;
constexpr uint32_t kMasterDisable = 1u << 2, kLinkReset = 1u << 3, kSetLinkUp = 1u << 6;
constexpr uint32_t kForceSpeedDuplex = (1u << 11) | (1u << 12), kMacReset = 1u << 26;
constexpr uint32_t kLinkUp = 1u << 1, kMasterPending = 1u << 19;
constexpr uint32_t kSwFlag = 1u << 5, kAddressValid = 1u << 31;

struct E1000RxDesc {
    uint64_t addr;
    uint16_t length;
    uint16_t checksum;
    uint8_t  status;
    uint8_t  errors;
    uint16_t special;
};

struct E1000TxDesc {
    uint64_t addr;
    uint16_t length;
    uint8_t  cso;
    uint8_t  cmd;
    uint8_t  status;
    uint8_t  css;
    uint16_t special;
};

struct E1000Dev {
    NicDev base;
    uintptr_t mmio = 0;
    uintptr_t rxq_va = 0;
    uint64_t  rxq_pa = 0;
    uintptr_t txq_va = 0;
    uint64_t  txq_pa = 0;
    uintptr_t rx_pkt_va = 0;
    uint64_t  rx_pkt_pa = 0;
    uintptr_t tx_pkt_va = 0;
    uint64_t  tx_pkt_pa = 0;
    uint32_t  rx_ring_size = 16u;
    uint32_t  tx_tail = 0;
    uint32_t  rx_cur = 0;
    abi::IoRing* ipc = nullptr;
    bool      pch = false;
    bool      k1_set = false;    // the workaround is in place for this link
    bool      k1_logged = false;
};

inline uint32_t e_r32(uintptr_t mmio, uintptr_t off) {
    return abi::le32_to_cpu(*reinterpret_cast<volatile uint32_t*>(mmio + off));
}

inline void e_w32(uintptr_t mmio, uintptr_t off, uint32_t v) {
    *reinterpret_cast<volatile uint32_t*>(mmio + off) = abi::cpu_to_le32(v);
    nic_mb();
}

void e1000_sleep(abi::IoRing& ring, uint32_t ms) {
    usr::sleep_ms(ring, ms);
}

void pch_quiesce(uintptr_t mmio, abi::IoRing& ring) {
    e_w32(mmio, kIntrClear, 0xFFFFFFFFu);
    e_w32(mmio, kRxCtrl, 0);
    e_w32(mmio, kTxCtrl, 0);
    e_w32(mmio, kCtrl, e_r32(mmio, kCtrl) | kMasterDisable);
    for (unsigned tries = 0; tries < 20; ++tries) {
        if (!(e_r32(mmio, kStatus) & kMasterPending)) return;
        e1000_sleep(ring, 1);
    }
    usr::KlogLine(ring).s("82579v: DMA still pending, status ").x(e_r32(mmio, kStatus));
}

// The flag shared with the management firmware guards the PHY and the reset.
bool pch_claim_phy(uintptr_t mmio, abi::IoRing& ring, uint32_t timeout_ms) {
    bool asked = false;
    for (uint32_t ms = 0; ms < timeout_ms; ++ms) {
        const uint32_t control = e_r32(mmio, kExtCnfCtrl);
        if (asked && (control & kSwFlag)) return true;
        if (!asked && !(control & kSwFlag)) {
            e_w32(mmio, kExtCnfCtrl, control | kSwFlag);
            asked = true;
            if (e_r32(mmio, kExtCnfCtrl) & kSwFlag) return true;
        }
        e1000_sleep(ring, 1);
    }
    if (asked) e_w32(mmio, kExtCnfCtrl, e_r32(mmio, kExtCnfCtrl) & ~kSwFlag);
    return false;
}

void pch_release_phy(uintptr_t mmio) { e_w32(mmio, kExtCnfCtrl, e_r32(mmio, kExtCnfCtrl) & ~kSwFlag); }

bool pch_mdic(uintptr_t mmio, abi::IoRing& ring, uint32_t phy, uint32_t reg, bool write, uint16_t& data) {
    constexpr uint32_t kRead = 1u << 27, kWrite = 1u << 26, kReady = 1u << 28, kError = 1u << 30;
    e_w32(mmio, kMdic, phy << 21 | reg << 16 | (write ? kWrite | data : kRead));
    for (unsigned tries = 0; tries < 10; ++tries) {
        const uint32_t result = e_r32(mmio, kMdic);
        if (result & kReady) {
            if ((result & kError) || (result >> 16 & 0x1Fu) != reg) return false;
            data = static_cast<uint16_t>(result);
            return true;
        }
        e1000_sleep(ring, 1);
    }
    return false;
}

// Clears and sets bits of a register on one of the pages from 768 on, which PHY address 1 serves.
bool pch_phy_update(uintptr_t mmio, abi::IoRing& ring, uint32_t page, uint32_t reg, uint16_t clear, uint16_t set) {
    constexpr uint32_t kPageSelect = 0x1F;
    uint16_t v = static_cast<uint16_t>(page << 5);
    if (!pch_mdic(mmio, ring, 1, kPageSelect, true, v) || !pch_mdic(mmio, ring, 1, reg, false, v)) return false;
    v = static_cast<uint16_t>((v & ~clear) | set);
    return pch_mdic(mmio, ring, 1, reg, true, v);
}

// Comes before all other PHY accesses.
bool pch_slow_mdio(uintptr_t mmio, abi::IoRing& ring) { return pch_phy_update(mmio, ring, 769, 16, 0, 1u << 10); }

void pch_start_link(uintptr_t mmio, abi::IoRing& ring) {
    if (e_r32(mmio, kStatus) & kLinkUp) return;
    if (!pch_claim_phy(mmio, ring, 1000)) {
        usr::KlogLine(ring).s("82579v: the firmware keeps the PHY, control ").x(e_r32(mmio, kExtCnfCtrl));
        return;
    }
    constexpr uint16_t kAutoNegotiate = 1u << 12, kRestartNegotiation = 1u << 9;
    constexpr uint16_t kPowerDown = 1u << 11, kIsolate = 1u << 10;
    uint16_t control = 0;
    // The MII control register is at PHY address 2.
    bool ok = pch_slow_mdio(mmio, ring) && pch_mdic(mmio, ring, 2, 0, false, control);
    if (ok) {
        control = static_cast<uint16_t>((control & ~(kPowerDown | kIsolate)) | kAutoNegotiate | kRestartNegotiation);
        ok = pch_mdic(mmio, ring, 2, 0, true, control);
    }
    if (!ok) usr::KlogLine(ring).s("82579v: the PHY does not answer, mdic ").x(e_r32(mmio, kMdic));
    pch_release_phy(mmio);
}

// K1 power saving drops packets at 100 and 1000 MBit/s; 10 MBit/s needs longer beacons instead.
bool pch_k1_workaround(uintptr_t mmio, abi::IoRing& ring) {
    constexpr uint32_t kSpeedMask = 3u << 6, kBeaconMask = 7, kBeacon16us = 3;
    constexpr uint16_t kK1Enable = 1u << 14;
    if (!(e_r32(mmio, kStatus) & kSpeedMask)) {
        e_w32(mmio, kFextNvm4, (e_r32(mmio, kFextNvm4) & ~kBeaconMask) | kBeacon16us);
        return true;
    }
    if (!pch_claim_phy(mmio, ring, 10)) return false;
    const bool ok = pch_slow_mdio(mmio, ring) && pch_phy_update(mmio, ring, 770, 17, kK1Enable, 0);
    pch_release_phy(mmio);
    return ok;
}

bool pch_reset(uintptr_t mmio, abi::IoRing& ring) {
    pch_quiesce(mmio, ring);
    const uint32_t ral = e_r32(mmio, kRal);
    const uint32_t rah = e_r32(mmio, kRah);
    // Leave the PHY and its firmware-loaded settings intact across the MAC reset, which also drops the flag.
    if (!pch_claim_phy(mmio, ring, 1000)) usr::KlogLine(ring).s("82579v: the firmware keeps the PHY, resetting anyway");
    e_w32(mmio, kCtrl, e_r32(mmio, kCtrl) | kMacReset);
    e1000_sleep(ring, 20);
    const uint32_t ctrl = e_r32(mmio, kCtrl);
    if (ctrl & kMacReset) return false;
    e_w32(mmio, kCtrl, (ctrl & ~(kMasterDisable | kLinkReset | kForceSpeedDuplex)) | kSetLinkUp);
    e_w32(mmio, kIntrClear, 0xFFFFFFFFu);

    if (!(e_r32(mmio, kRah) & kAddressValid) && (rah & kAddressValid)) {
        e_w32(mmio, kRal, ral);
        e_w32(mmio, kRah, rah);
    }
    // Match the legacy receive descriptors and keep ICR reads from auto-masking interrupts.
    e_w32(mmio, kRxFilterCtrl, e_r32(mmio, kRxFilterCtrl) & ~(1u << 15));
    e_w32(mmio, kCtrlExt, e_r32(mmio, kCtrlExt) & ~(1u << 27));
    pch_start_link(mmio, ring);
    return true;
}

void e1000_pch_stop(NicDev* self, abi::IoRing& ring) {
    pch_quiesce(reinterpret_cast<E1000Dev*>(self)->mmio, ring);
}

void e1000_tx_frame(NicDev* self, abi::IoRing& /*ring*/, const uint8_t* frame, size_t frame_len) {
    auto* d = reinterpret_cast<E1000Dev*>(self);
    if (!frame || frame_len == 0u || frame_len > kTxBufStride) return;
    auto* txd = reinterpret_cast<volatile E1000TxDesc*>(d->txq_va);
    const uint32_t idx = d->tx_tail;
    // Wait only if the ring is full and this slot has not completed yet.
    if ((txd[idx].status & 1u) == 0u) {
        for (uint32_t spin = 0; spin < 200000u && (txd[idx].status & 1u) == 0u; ++spin) {
            nic_mb();
        }
    }
    const uintptr_t buf_off = static_cast<uintptr_t>(idx) * kTxBufStride;
    nic_fast_copy(reinterpret_cast<void*>(d->tx_pkt_va + buf_off), frame, frame_len);
    txd[idx].addr = abi::cpu_to_le64(d->tx_pkt_pa + static_cast<uint64_t>(buf_off));
    txd[idx].length = abi::cpu_to_le16(static_cast<uint16_t>(frame_len));
    txd[idx].cso = 0;
    txd[idx].cmd = (1u << 0) | (1u << 1) | (1u << 3); // EOP | IFCS | RS
    txd[idx].status = 0;
    txd[idx].css = 0;
    txd[idx].special = 0;
    d->tx_tail = (idx + 1u) & kTxDescMask;
    nic_mb();
    *reinterpret_cast<volatile uint32_t*>(d->mmio + 0x3818) = abi::cpu_to_le32(d->tx_tail);
}

bool e1000_tx_frame_direct(NicDev* self, abi::IoRing& ring, uint32_t shm_id, uint32_t shm_off, size_t frame_len) {
    auto* d = reinterpret_cast<E1000Dev*>(self);
    if (shm_id == 0 || frame_len == 0 || frame_len > 1514) return false;
    uint64_t payload_pa = 0;
    abi::Sqe pin = usr::make_sqe(abi::OpCode::kDmaAlloc, shm_id, 0, static_cast<uint32_t>(frame_len), 1, 113);
    pin.offset = shm_off;
    pin.aux[0] = reinterpret_cast<uintptr_t>(&payload_pa);
    if (usr::ring_call(ring, pin) != 0 || payload_pa == 0) return false;

    auto* txd = reinterpret_cast<volatile E1000TxDesc*>(d->txq_va);
    const uint32_t idx = d->tx_tail;
    if ((txd[idx].status & 1u) == 0u) {
        for (uint32_t spin = 0; spin < 200000u && (txd[idx].status & 1u) == 0u; ++spin) {
            nic_mb();
        }
    }
    txd[idx].addr = abi::cpu_to_le64(payload_pa);
    txd[idx].length = abi::cpu_to_le16(static_cast<uint16_t>(frame_len));
    txd[idx].cso = 0;
    txd[idx].cmd = (1u << 0) | (1u << 1) | (1u << 3);
    txd[idx].status = 0;
    txd[idx].css = 0;
    txd[idx].special = 0;
    d->tx_tail = (idx + 1u) & kTxDescMask;
    nic_mb();
    *reinterpret_cast<volatile uint32_t*>(d->mmio + 0x3818) = abi::cpu_to_le32(d->tx_tail);
    for (uint32_t spin = 0; spin < 200000u && (txd[idx].status & 1u) == 0u; ++spin) {
        nic_mb();
    }
    return (txd[idx].status & 1u) != 0u;
}

bool e1000_rx_has_pending(const NicDev* self) {
    const auto* d = reinterpret_cast<const E1000Dev*>(self);
    const auto* rxd = reinterpret_cast<const volatile E1000RxDesc*>(d->rxq_va);
    return (rxd[d->rx_cur].status & 1u) != 0;
}

bool e1000_rx_pop(NicDev* self, const volatile uint8_t** frame_out, uint32_t* len_out, uint32_t* token_out) {
    auto* d = reinterpret_cast<E1000Dev*>(self);
    auto* rxd = reinterpret_cast<volatile E1000RxDesc*>(d->rxq_va);
    if ((rxd[d->rx_cur].status & 1u) == 0) return false;
    const uint32_t idx = d->rx_cur;
    d->rx_cur = (idx + 1u) & (d->rx_ring_size - 1u);
    *frame_out = reinterpret_cast<const volatile uint8_t*>(d->rx_pkt_va + static_cast<uintptr_t>(idx) * kBufStride);
    *len_out = abi::le16_to_cpu(rxd[idx].length);
    *token_out = idx;
    return true;
}

void e1000_rx_repost(NicDev* self, uint32_t token) {
    auto* d = reinterpret_cast<E1000Dev*>(self);
    if (token >= d->rx_ring_size) return;
    auto* rxd = reinterpret_cast<volatile E1000RxDesc*>(d->rxq_va);
    rxd[token].status = 0;
    nic_mb();
    *reinterpret_cast<volatile uint32_t*>(d->mmio + 0x2818) = abi::cpu_to_le32(token); // RDT
    ++d->base.rx_reposted;
}

void e1000_ack_irq(NicDev* self) {
    auto* d = reinterpret_cast<E1000Dev*>(self);
    (void)e_r32(d->mmio, 0x00C0); // ICR read-to-clear
}

int32_t e1000_set_promisc(NicDev* self, abi::IoRing&, bool on) {
    const auto mmio = reinterpret_cast<E1000Dev*>(self)->mmio;
    const uint32_t ctrl = e_r32(mmio, kRxCtrl);
    if (ctrl == ~0u) return abi::kErrIo;
    e_w32(mmio, kRxCtrl, on ? ctrl | kRxAllUnicast : ctrl & ~kRxAllUnicast);
    const uint32_t after = e_r32(mmio, kRxCtrl);
    return after != ~0u && ((after & kRxAllUnicast) != 0) == on ? abi::kErrOk : abi::kErrIo;
}

bool e1000_link_up(NicDev* self) {
    auto* d = reinterpret_cast<E1000Dev*>(self);
    const bool up = (e_r32(d->mmio, kStatus) & kLinkUp) != 0u;
    if (!up) {
        d->k1_set = false;
    } else if (d->pch && !d->k1_set) { // tried again at the next poll
        d->k1_set = pch_k1_workaround(d->mmio, *d->ipc);
        if (!d->k1_set && !d->k1_logged) {
            d->k1_logged = true;
            usr::KlogLine(*d->ipc).s("82579v: K1 stays on, packets may get lost");
        }
    }
    return up;
}

} // namespace

NicDev* probe_e1000_pci(abi::IoRing& ring, const abi::PciDevInfo& pinfo) {
    if (abi::pci_bar_va(pinfo, 0) == 0) return nullptr; // BAR0 = register space
    NicProbe<E1000Dev> probe(ring);
    if (!probe.dev) return nullptr;
    E1000Dev& d = *probe.dev;
    d.mmio = abi::pci_bar_va(pinfo, 0);

    const bool pch = pinfo.device == abi::kPciDevIntel82579V;
    d.pch = pch;
    d.ipc = &ring;
    if (pch) {
        if (!pch_reset(d.mmio, ring)) return nullptr;
    } else {
        e_w32(d.mmio, kIntrClear, 0xFFFFFFFFu);
        e_w32(d.mmio, kRxCtrl, 0);
        e_w32(d.mmio, kTxCtrl, 0);
        e_w32(d.mmio, kCtrl, e_r32(d.mmio, kCtrl) | kMacReset);
        for (int i = 0; i < 200; ++i) nic_mb();
        for (int i = 0; i < 100 && (e_r32(d.mmio, kCtrl) & kMacReset); ++i) e1000_sleep(ring, 1);
        e_w32(d.mmio, kIntrClear, 0xFFFFFFFFu);
        e_w32(d.mmio, kCtrl, kSetLinkUp | (1u << 5)); // Auto-speed detection on discrete MACs.
    }
    usr::pci_dma_on(ring, pinfo);

    // Read MAC from RAL0/RAH0 (with EEPROM fallback).
    const uint32_t ral = e_r32(d.mmio, kRal);
    const uint32_t rah = e_r32(d.mmio, kRah);
    // The integrated MAC gets its address from chipset flash, unlike the discrete EEPROM parts.
    if (pch && (!(rah & kAddressValid) || (ral & 1u) || !(ral | (rah & 0xFFFFu)))) return nullptr;
    d.base.mac[0] = static_cast<uint8_t>(ral & 0xFFu);
    d.base.mac[1] = static_cast<uint8_t>((ral >> 8) & 0xFFu);
    d.base.mac[2] = static_cast<uint8_t>((ral >> 16) & 0xFFu);
    d.base.mac[3] = static_cast<uint8_t>((ral >> 24) & 0xFFu);
    d.base.mac[4] = static_cast<uint8_t>(rah & 0xFFu);
    d.base.mac[5] = static_cast<uint8_t>((rah >> 8) & 0xFFu);
    if ((ral | (rah & 0xFFFFu)) == 0) {
        for (uint32_t w = 0; w < 3; ++w) {
            e_w32(d.mmio, 0x0014, 1u | (w << 8));
            uint32_t v = 0;
            for (int t = 0; t < 10000; ++t) {
                v = e_r32(d.mmio, 0x0014);
                if ((v & (1u << 4)) != 0) break;
            }
            d.base.mac[w * 2]     = static_cast<uint8_t>((v >> 16) & 0xFFu);
            d.base.mac[w * 2 + 1] = static_cast<uint8_t>((v >> 24) & 0xFFu);
        }
    }

    d.rxq_va    = nic_dma_alloc(&d.base, ring, 4096u, &d.rxq_pa);
    d.txq_va    = nic_dma_alloc(&d.base, ring, 4096u, &d.txq_pa);
    d.tx_pkt_va = nic_dma_alloc(&d.base, ring, kTxPktBytes, &d.tx_pkt_pa);
    if (!d.rxq_va || !d.txq_va || !d.tx_pkt_va) return nullptr;
    for (d.rx_ring_size = kMaxRxRing;; d.rx_ring_size /= 2u) {
        d.rx_pkt_va = nic_dma_alloc(&d.base, ring, d.rx_ring_size * kBufStride, &d.rx_pkt_pa);
        if (d.rx_pkt_va) break;
        if (d.rx_ring_size <= 16u) return nullptr;
    }

    auto* rxd = reinterpret_cast<volatile E1000RxDesc*>(d.rxq_va);
    for (uint32_t i = 0; i < d.rx_ring_size; ++i) {
        rxd[i].addr = abi::cpu_to_le64(d.rx_pkt_pa + static_cast<uint64_t>(i) * kBufStride);
        rxd[i].length = 0;
        rxd[i].checksum = 0;
        rxd[i].status = 0;
        rxd[i].errors = 0;
        rxd[i].special = 0;
    }
    e_w32(d.mmio, 0x2800, static_cast<uint32_t>(d.rxq_pa & 0xFFFFFFFFu));
    e_w32(d.mmio, 0x2804, static_cast<uint32_t>(d.rxq_pa >> 32));
    e_w32(d.mmio, 0x2808, d.rx_ring_size * sizeof(E1000RxDesc));
    e_w32(d.mmio, 0x2810, 0);
    // Program the exact address even when the MAC came from the EEPROM fallback.
    if (!pch) {
        e_w32(d.mmio, kRal, abi::rd_le32(d.base.mac));
        e_w32(d.mmio, kRah, abi::rd_le16(d.base.mac + 4) | kAddressValid);
    }
    e_w32(d.mmio, kRxCtrl, (1u << 1) | kRxAllMulticast | (1u << 15) | (1u << 26));
    e_w32(d.mmio, 0x2818, d.rx_ring_size - 1u);

    auto* txd = reinterpret_cast<volatile E1000TxDesc*>(d.txq_va);
    for (uint32_t i = 0; i < kTxDescCount; ++i) {
        txd[i].addr = 0;
        txd[i].length = 0;
        txd[i].cso = 0;
        txd[i].cmd = 0;
        txd[i].status = 1;
        txd[i].css = 0;
        txd[i].special = 0;
    }
    e_w32(d.mmio, 0x3800, static_cast<uint32_t>(d.txq_pa & 0xFFFFFFFFu));
    e_w32(d.mmio, 0x3804, static_cast<uint32_t>(d.txq_pa >> 32));
    e_w32(d.mmio, 0x3808, kTxDescCount * sizeof(E1000TxDesc));
    e_w32(d.mmio, 0x3810, 0);
    e_w32(d.mmio, 0x3818, 0);
    // Let the 82579V fetch more than one transmit request at a time (TCTL.MULR).
    constexpr uint32_t kMultipleRequests = 1u << 28;
    e_w32(d.mmio, kTxCtrl, (1u << 1) | (1u << 3) | (0x10u << 4) | (0x40u << 12) | (pch ? kMultipleRequests : 0u));
    e_w32(d.mmio, 0x0410, 10u | (8u << 10) | (6u << 20));

    e_w32(d.mmio, 0x00C4, 0);
    e_w32(d.mmio, 0x2820, 0);
    e_w32(d.mmio, 0x282C, 0);
    (void)e_r32(d.mmio, 0x00C0);

    d.base.name = pch ? "82579v" : "e1000";
    d.base.rx_ring_size = d.rx_ring_size;
    d.base.needs_rx_poll_sleep = true;
    d.base.tx_frame = e1000_tx_frame;
    d.base.tx_frame_direct = pch ? nullptr : e1000_tx_frame_direct;
    d.base.rx_has_pending = e1000_rx_has_pending;
    d.base.rx_pop = e1000_rx_pop;
    d.base.rx_repost = e1000_rx_repost;
    d.base.ack_irq = e1000_ack_irq;
    d.base.link_up = e1000_link_up;
    d.base.set_promisc = e1000_set_promisc;
    if (pch) d.base.stop = e1000_pch_stop;
    const bool irq_claimed = nic_claim_irq(&d.base, ring, pinfo.irq);
    if (irq_claimed || !pch) e_w32(d.mmio, kIntrMask, (1u << 7) | (1u << 6) | (1u << 2));
    return probe.done();
}

} // namespace net
