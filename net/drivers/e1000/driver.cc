// Intel e1000 / 8254x, 82579V and 82576/82580 Gigabit Ethernet driver
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "common/klog.h"
#include "drivers/nic.h"

namespace net {
namespace {

#if __SIZEOF_POINTER__ == 8 && !defined(__sparc__)
constexpr uint32_t kMaxRxRing = 256u;
constexpr uint32_t kTxDescCount = 64u;
#else
constexpr uint32_t kMaxRxRing = 32u;
constexpr uint32_t kTxDescCount = 16u;
#endif
constexpr uint32_t kTxDescMask  = kTxDescCount - 1u;
constexpr uint32_t kBufStride   = 2048u; // Matches RCTL.BSIZE = 00 (2048 B RX buffers)
constexpr uint32_t kTxBufStride = 1536u; // >= 1514 B Ethernet TX frame
constexpr uint32_t kTxPktBytes  = kTxDescCount * kTxBufStride;

// The PCH MAC shares the e1000 descriptor layout but has its own reset and PHY controls.
constexpr uintptr_t kCtrl = 0x0000, kStatus = 0x0008, kCtrlExt = 0x0018, kMdic = 0x0020;
constexpr uintptr_t kIntrMask = 0x00D0, kIntrClear = 0x00D8, kExtCnfCtrl = 0x0F00;
constexpr uintptr_t kRxCtrl = 0x0100, kTxCtrl = 0x0400, kRxFilterCtrl = 0x5008;
constexpr uintptr_t kFextNvm4 = 0x0024;
constexpr uintptr_t kRal = 0x5400, kRah = 0x5404;
constexpr uint32_t kRxAllUnicast = 1u << 3, kRxAllMulticast = 1u << 4;
constexpr uint32_t kMasterDisable = 1u << 2, kLinkReset = 1u << 3, kSetLinkUp = 1u << 6;
constexpr uint32_t kForceSpeedDuplex = (1u << 11) | (1u << 12), kMacReset = 1u << 26;
constexpr uint32_t kLinkUp = 1u << 1, kGigabit = 1u << 7, kMasterPending = 1u << 19;
constexpr uint32_t kSwFlag = 1u << 5, kAddressValid = 1u << 31;
constexpr uint32_t kDriverLoaded = 1u << 28;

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
    uint32_t  tx_queued = 0;
    uint32_t  rx_last_repost = 0;
    bool      tx_dirty = false;
    bool      rx_dirty = false;
    bool      rx_dropping = false;
    bool      tx_ctx_valid = false;
    uint8_t   tx_ctx_css = 0;
    uint8_t   tx_ctx_cso = 0;
    uint8_t   tx_ctx_cmd = 0;
    uint32_t  rx_cur = 0;
    abi::IoRing* ipc = nullptr;
    bool      pch = false;
    bool      i218 = false;
    bool      gigabit = false;
    bool      i82580 = false;
    bool      last_link = false;
    uint32_t  bdf = 0;
    bool      k1_set = false;    // the workaround is in place for this link
    bool      k1_logged = false;
    bool      i82577 = false;
    uint32_t  pch1_link = 0;
    bool      pch1_k1_known = false;
    bool      pch1_k1_default = false;
    bool      igb = false;
    bool      integrated = false;
    bool      irq_claimed = false;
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
    usr::KlogLine(ring).s("e1000-pch: DMA still pending, status ").x(e_r32(mmio, kStatus));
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

bool intel_mdic(uintptr_t mmio, abi::IoRing& ring, uint32_t phy, uint32_t reg, bool write, uint16_t& data) {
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
    if (!intel_mdic(mmio, ring, 1, kPageSelect, true, v) || !intel_mdic(mmio, ring, 1, reg, false, v)) return false;
    v = static_cast<uint16_t>((v & ~clear) | set);
    return intel_mdic(mmio, ring, 1, reg, true, v);
}

// Comes before all other PHY accesses.
bool pch_slow_mdio(uintptr_t mmio, abi::IoRing& ring) { return pch_phy_update(mmio, ring, 769, 16, 0, 1u << 10); }

void pch_start_link(uintptr_t mmio, abi::IoRing& ring) {
    if (e_r32(mmio, kStatus) & kLinkUp) return;
    if (!pch_claim_phy(mmio, ring, 1000)) {
        usr::KlogLine(ring).s("e1000-pch: the firmware keeps the PHY, control ").x(e_r32(mmio, kExtCnfCtrl));
        return;
    }
    constexpr uint16_t kAutoNegotiate = 1u << 12, kRestartNegotiation = 1u << 9;
    constexpr uint16_t kPowerDown = 1u << 11, kIsolate = 1u << 10;
    uint16_t control = 0;
    // The MII control register is at PHY address 2.
    bool ok = pch_slow_mdio(mmio, ring) && intel_mdic(mmio, ring, 2, 0, false, control);
    if (ok) {
        control = static_cast<uint16_t>((control & ~(kPowerDown | kIsolate)) | kAutoNegotiate | kRestartNegotiation);
        ok = intel_mdic(mmio, ring, 2, 0, true, control);
    }
    if (!ok) usr::KlogLine(ring).s("e1000-pch: the PHY does not answer, mdic ").x(e_r32(mmio, kMdic));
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

// Lynx Point-LP can lose DMA completions at 1 Gbit/s. Hold the PLL
// clock while linked at that speed, briefly suspending K1 for the change.
bool i218_link_clock(uintptr_t mmio, abi::IoRing& ring, uint32_t status) {
    constexpr uintptr_t kFextNvm6 = 0x10, kKmrnCtrlSta = 0x34;
    constexpr uint32_t kRequestPll = 1u << 8;
    constexpr uint32_t kK1Config = 7u << 16, kRead = 1u << 21, kEnable = 2u;
    const uint32_t ext = e_r32(mmio, kFextNvm6);
    if ((status & (kLinkUp | kGigabit)) != (kLinkUp | kGigabit)) {
        e_w32(mmio, kFextNvm6, ext & ~kRequestPll);
        return true;
    }
    if (!pch_claim_phy(mmio, ring, 10)) return false;
    e_w32(mmio, kKmrnCtrlSta, kK1Config | kRead);
    e1000_sleep(ring, 1);
    const uint32_t config = e_r32(mmio, kKmrnCtrlSta) & 0xffffu;
    if (config == 0xffffu) {
        pch_release_phy(mmio);
        return false;
    }
    e_w32(mmio, kKmrnCtrlSta, kK1Config | (config & ~kEnable));
    e1000_sleep(ring, 1);
    e_w32(mmio, kFextNvm6, ext | kRequestPll);
    e_w32(mmio, kKmrnCtrlSta, kK1Config | config);
    e1000_sleep(ring, 1);
    pch_release_phy(mmio);
    return true;
}

bool pch_reset(uintptr_t mmio, abi::IoRing& ring) {
    const uint32_t ral = e_r32(mmio, kRal);
    const uint32_t rah = e_r32(mmio, kRah);
    // Leave the PHY and its firmware-loaded settings intact across the MAC reset, which also drops the flag.
    if (!pch_claim_phy(mmio, ring, 1000)) usr::KlogLine(ring).s("e1000-pch: the firmware keeps the PHY, resetting anyway");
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
    return true;
}

void e1000_pch_stop(NicDev* self, abi::IoRing& ring) {
    auto& d = *reinterpret_cast<E1000Dev*>(self);
    pch_quiesce(d.mmio, ring);
    if (d.i82577) e_w32(d.mmio, kCtrlExt, e_r32(d.mmio, kCtrlExt) & ~kDriverLoaded);
}

// The 82577 can stall on a link transition with K1 enabled at gigabit speed.
// Preserve the firmware setting for lower speeds and update PHY stall control on both edges.
bool i82577_link_workaround(E1000Dev& d, uint32_t link) {
    const uintptr_t mmio = d.mmio;
    auto& ring = *d.ipc;
    if (!pch_claim_phy(mmio, ring, 10)) return false;
    constexpr uintptr_t kKmrnCtrlSta = 0x0034;
    constexpr uint32_t kK1Config = 7u << 16, kRead = 1u << 21, kEnable = 2u;
    const bool up = (link & kLinkUp) != 0;
    bool ok = pch_slow_mdio(mmio, ring) && pch_phy_update(mmio, ring, 770, 19, 0xFFFFu, up ? 0x0100u : 0x4100u);
    if (ok) {
        e_w32(mmio, kKmrnCtrlSta, kK1Config | kRead);
        e1000_sleep(ring, 1);
        const uint32_t config = e_r32(mmio, kKmrnCtrlSta) & 0xFFFFu;
        ok = config != 0xFFFFu;
        if (ok) {
            if (!d.pch1_k1_known) {
                d.pch1_k1_default = (config & kEnable) != 0;
                d.pch1_k1_known = true;
            }
            const uint32_t next = (config & ~kEnable) | (d.pch1_k1_default && !(link & kGigabit) ? kEnable : 0u);
            // Relatch on every link transition, even when firmware left the desired K1 bit set.
            e_w32(mmio, kKmrnCtrlSta, kK1Config | next);
            e1000_sleep(ring, 1);
            // Latch the new K1 state with a temporary MAC speed override.
            constexpr uint32_t kForceSpeed = 1u << 11, kSpeed = 3u << 8, kSpeedBypass = 1u << 15;
            const uint32_t ctrl = e_r32(mmio, kCtrl), ctrl_ext = e_r32(mmio, kCtrlExt);
            e_w32(mmio, kCtrl, (ctrl & ~kSpeed) | kForceSpeed);
            e_w32(mmio, kCtrlExt, ctrl_ext | kSpeedBypass);
            (void)e_r32(mmio, kStatus);
            e1000_sleep(ring, 1);
            e_w32(mmio, kCtrl, ctrl);
            e_w32(mmio, kCtrlExt, ctrl_ext);
            (void)e_r32(mmio, kStatus);
            e1000_sleep(ring, 1);
        }
    }
    pch_release_phy(mmio);
    return ok;
}

void i82577_init_tx(uintptr_t mmio) {
    constexpr uintptr_t kTxdctl0 = 0x3828, kTxdctl1 = 0x3928, kTarc0 = 0x3840, kTarc1 = 0x3940;
    constexpr uint32_t kDescriptorThresholds = 0x003F003Fu;
    constexpr uint32_t kFullWriteback = (1u << 24) | (1u << 16);
    constexpr uint32_t kRequiredTxdctl = 1u << 22, kPrefetch = 31u;
    const uint32_t txdctl = (e_r32(mmio, kTxdctl0) & ~kDescriptorThresholds) |
                             kFullWriteback | kRequiredTxdctl | kPrefetch;
    // The PCH MAC requires matching descriptor controls and arbitration even with only queue 0 in use.
    e_w32(mmio, kTxdctl0, txdctl);
    e_w32(mmio, kTxdctl1, txdctl);
    e_w32(mmio, kTarc0, e_r32(mmio, kTarc0) | (1u << 23) | (1u << 24) | (1u << 26) | (1u << 27));
    // TARC1 bit 28 must be clear when TCTL.MULR is enabled.
    e_w32(mmio, kTarc1, (e_r32(mmio, kTarc1) & ~(1u << 28)) | (1u << 24) | (1u << 26) | (1u << 30));
}

void i82577_take_ownership(uintptr_t mmio) {
    constexpr uintptr_t kWakeControl = 0x5800, kGcr = 0x5B00;
    // Use coherent DMA for descriptor reads, writebacks and packet data.
    e_w32(mmio, kGcr, e_r32(mmio, kGcr) & ~0x3Fu);
    constexpr uint32_t kDisableRelaxedOrdering = 1u << 17, kRequiredCtrlExt = 1u << 22;
    e_w32(mmio, kCtrlExt, e_r32(mmio, kCtrlExt) | kDriverLoaded | kDisableRelaxedOrdering | kRequiredCtrlExt);
    e_w32(mmio, kWakeControl, 0);
}

// One queue per PCI function. CTRL.RST resets this port only, unlike DEV_RST.
constexpr uintptr_t kRxDctl = 0x2828, kTxDctl = 0x3828, kSrrctl = 0x280C;
constexpr uint32_t kQueueEnable = 1u << 25;

bool igb_quiesce(uintptr_t mmio, abi::IoRing& ring) {
    e_w32(mmio, kIntrClear, ~0u);
    e_w32(mmio, 0x1528, ~0u); // EIMC
    e_w32(mmio, kRxCtrl, 0);
    e_w32(mmio, kTxCtrl, 1u << 3);
    e_w32(mmio, kRxDctl, 0);
    e_w32(mmio, kTxDctl, 0);
    e_w32(mmio, kCtrl, e_r32(mmio, kCtrl) | kMasterDisable);
    for (unsigned i = 0; i < 100; ++i) {
        if (!(e_r32(mmio, kStatus) & kMasterPending)) return true;
        e1000_sleep(ring, 1);
    }
    usr::KlogLine(ring).s("igb: DMA still pending");
    return false;
}

void igb_stop(NicDev* self, abi::IoRing& ring) {
    auto& d = *reinterpret_cast<E1000Dev*>(self);
    igb_quiesce(d.mmio, ring);
    if (d.i82580) e_w32(d.mmio, kCtrlExt, e_r32(d.mmio, kCtrlExt) & ~(1u << 28));
}

// Serialize access to the shared firmware ownership register across ports.
bool igb_phy_claim(uintptr_t mmio, abi::IoRing& ring, uint32_t mask, bool acquire) {
    constexpr uintptr_t kSwsm = 0x5B50, kSwFwSync = 0x5B5C;
    constexpr uint32_t kDriver = 1u, kFirmware = 2u;
    for (unsigned i = 0; i < 100; ++i) {
        const uint32_t sem = e_r32(mmio, kSwsm);
        if (!(sem & kDriver)) {
            e_w32(mmio, kSwsm, sem | kDriver | kFirmware);
            if (e_r32(mmio, kSwsm) & kFirmware) {
                const uint32_t sync = e_r32(mmio, kSwFwSync);
                const bool available = !acquire || !(sync & (mask | (mask << 16)));
                if (available) e_w32(mmio, kSwFwSync, acquire ? sync | mask : sync & ~mask);
                e_w32(mmio, kSwsm, sem & ~(kDriver | kFirmware));
                if (available) return true;
            } else {
                e_w32(mmio, kSwsm, sem & ~kDriver);
            }
        }
        e1000_sleep(ring, 1);
    }
    return false;
}

bool igb_start_link(E1000Dev& d, abi::IoRing& ring) {
    const uintptr_t mmio = d.mmio;
    constexpr uintptr_t kPhyPower = 0xe14, kManc = 0x5820, kEeMng = 0x1010;
    constexpr uint32_t kPhyReset = 1u << 31, kResetBlocked = 1u << 18;
    const unsigned port = (e_r32(mmio, kStatus) >> 2) & 3u;
    if (d.i82580) {
        // Firmware can leave the copper PHY disconnected even with CTRL.SLU set.
        const uint32_t power = e_r32(mmio, kPhyPower);
        usr::KlogLine(ring).s("igb: bdf=").x(d.bdf, 4).s(" port=").u(port).s(" power=").x(power)
            .s(" status=").x(e_r32(mmio, kStatus));
        e_w32(mmio, kPhyPower, power & ~0x27u); // GO_LINKD, D0/D3 LPLU, smart power down
    }
    constexpr uint32_t kPhyMask[] = {0x02, 0x04, 0x20, 0x40};
    const uint32_t mask = kPhyMask[port];
    if (!igb_phy_claim(mmio, ring, mask, true)) return false;
    if (d.i82580 && !(e_r32(mmio, kManc) & kResetBlocked)) {
        const uint32_t ctrl = e_r32(mmio, kCtrl) & ~kPhyReset;
        e_w32(mmio, kCtrl, ctrl | kPhyReset);
        (void)e_r32(mmio, kStatus);
        e1000_sleep(ring, 1);
        e_w32(mmio, kCtrl, ctrl);
        (void)e_r32(mmio, kStatus);
        e1000_sleep(ring, 2);
        // Release ownership while management loads this port's PHY settings.
        if (!igb_phy_claim(mmio, ring, mask, false)) return false;
        for (unsigned i = 0; i < 100 && !(e_r32(mmio, kEeMng) & (0x40000u << port)); ++i)
            e1000_sleep(ring, 1);
        e_w32(mmio, kPhyPower, e_r32(mmio, kPhyPower) & ~0x27u);
        if (!igb_phy_claim(mmio, ring, mask, true)) return false;
    }
    uint16_t bmcr = 0;
    bool ok = intel_mdic(mmio, ring, 1, 0, false, bmcr) && bmcr != 0xffffu;
    if (ok && d.i82580) {
        auto update = [&](unsigned reg, uint16_t clear, uint16_t set) {
            uint16_t v = 0;
            if (!intel_mdic(mmio, ring, 1, reg, false, v) || v == 0xffff) return false;
            v = (v & ~clear) | set;
            return intel_mdic(mmio, ring, 1, reg, true, v);
        };
        // Enable downshift, automatic MDI-X and advertise 10/100 plus 1000 full duplex.
        if (!update(22, 0, 0x8c00) || !update(18, 0x600, 0x400) ||
            !update(4, 0x0fff, 0x1e1) || !update(9, 0x1b00, 0x200))
            usr::KlogLine(ring).s("igb: PHY configuration incomplete bdf=").x(d.bdf, 4);
    }
    if (ok) {
        constexpr uint16_t kPowerDown = 1u << 11, kIsolate = 1u << 10;
        constexpr uint16_t kAutoNeg = 1u << 12, kRestart = 1u << 9;
        bmcr = (bmcr & ~(kPowerDown | kIsolate)) | kAutoNeg | kRestart;
        ok = intel_mdic(mmio, ring, 1, 0, true, bmcr);
    }
    if (d.i82580) {
        uint16_t bmsr = 0;
        (void)intel_mdic(mmio, ring, 1, 1, false, bmsr);
        usr::KlogLine(ring).s("igb: bdf=").x(d.bdf, 4).s(" bmcr=").x(bmcr, 4).s(" bmsr=").x(bmsr, 4)
            .s(" ctrl=").x(e_r32(mmio, kCtrl)).s(" power=").x(e_r32(mmio, kPhyPower));
    }
    return igb_phy_claim(mmio, ring, mask, false) && ok;
}

bool igb_reset(uintptr_t mmio, abi::IoRing& ring) {
    if (!igb_quiesce(mmio, ring)) return false;
    e_w32(mmio, kCtrl, e_r32(mmio, kCtrl) | kMacReset);
    e1000_sleep(ring, 10);
    for (unsigned i = 0; i < 100; ++i) {
        const uint32_t ctrl = e_r32(mmio, kCtrl);
        // QEMU's 82576 leaves EECD.AUTO_RD clear even after loading RAR0.
        const bool loaded = e_r32(mmio, 0x10) & (1u << 9);
        if (!(ctrl & kMacReset) && (loaded || (i == 99 && (e_r32(mmio, kRah) & kAddressValid)))) {
            e_w32(mmio, kIntrClear, ~0u);
            e_w32(mmio, kRxDctl, 0);
            e_w32(mmio, kTxDctl, 0);
            e_w32(mmio, kCtrl, (ctrl & ~(kMasterDisable | kForceSpeedDuplex | kLinkReset)) | kSetLinkUp);
            return true;
        }
        e1000_sleep(ring, 1);
    }
    usr::KlogLine(ring).s("igb: port reset or EEPROM reload timed out");
    return false;
}

struct IgbTxDesc {
    uint64_t addr;
    uint32_t cmd_len;
    uint32_t info_status;
};

// Advanced one-buffer RX writeback replaces both addresses.
struct IgbRxDesc {
    uint64_t addr;
    uint32_t status_error;
    uint16_t length;
    uint16_t vlan;
};
static_assert(sizeof(IgbTxDesc) == 16 && sizeof(IgbRxDesc) == 16);

void igb_tx_frame(NicDev* self, abi::IoRing&, const uint8_t* frame, size_t len) {
    auto& d = *reinterpret_cast<E1000Dev*>(self);
    if (!frame || !len || len > kTxBufStride) return;
    auto& desc = reinterpret_cast<volatile IgbTxDesc*>(d.txq_va)[d.tx_tail];
    for (unsigned spin = 0; !(abi::le32_to_cpu(desc.info_status) & 1u); ++spin) {
        if (spin == 200000u) return;
        nic_mb();
    }
    nic_mb();
    const uint32_t offset = d.tx_tail * kTxBufStride;
    nic_fast_copy(reinterpret_cast<void*>(d.tx_pkt_va + offset), frame, len);
    desc.addr = abi::cpu_to_le64(d.tx_pkt_pa + offset);
    constexpr uint32_t kData = (3u << 20) | (1u << 29); // DTYP=data, DEXT
    constexpr uint32_t kCmd = (1u << 24) | (1u << 25) | (1u << 27); // EOP, IFCS, RS
    desc.cmd_len = abi::cpu_to_le32(kData | kCmd | static_cast<uint32_t>(len));
    desc.info_status = abi::cpu_to_le32(static_cast<uint32_t>(len) << 14);
    d.tx_tail = (d.tx_tail + 1u) & kTxDescMask;
    nic_mb();
    e_w32(d.mmio, 0x3818, d.tx_tail);
}

bool igb_rx_pending(const NicDev* self) {
    const auto& d = *reinterpret_cast<const E1000Dev*>(self);
    const auto& desc = reinterpret_cast<const volatile IgbRxDesc*>(d.rxq_va)[d.rx_cur];
    return (abi::le32_to_cpu(desc.status_error) & 1u) != 0;
}

void igb_repost(NicDev* self, uint32_t token) {
    auto& d = *reinterpret_cast<E1000Dev*>(self);
    if (token >= d.rx_ring_size) return;
    auto& desc = reinterpret_cast<volatile IgbRxDesc*>(d.rxq_va)[token];
    desc.addr = abi::cpu_to_le64(d.rx_pkt_pa + token * kBufStride);
    desc.status_error = 0;
    desc.length = 0;
    desc.vlan = 0;
    nic_mb();
    e_w32(d.mmio, 0x2818, token);
    ++self->rx_reposted;
}

bool igb_rx_pop(NicDev* self, const volatile uint8_t** frame, uint32_t* len, uint32_t* token) {
    auto& d = *reinterpret_cast<E1000Dev*>(self);
    if (!igb_rx_pending(self)) return false;
    nic_mb();
    const auto& desc = reinterpret_cast<const volatile IgbRxDesc*>(d.rxq_va)[d.rx_cur];
    const uint32_t status = abi::le32_to_cpu(desc.status_error);
    *token = d.rx_cur;
    d.rx_cur = (d.rx_cur + 1u) & (d.rx_ring_size - 1u);
    *frame = reinterpret_cast<const volatile uint8_t*>(d.rx_pkt_va + *token * kBufStride);
    *len = abi::le16_to_cpu(desc.length);
    // Require EOP and reject frame errors, but allow software checksum verification.
    if (!(status & 2u) || (status & 0x97000000u) || !*len || *len > kBufStride) {
        *frame = nullptr;
        *len = 0;
    }
    return true;
}

void e1000_tx_kick(NicDev* self) {
    auto* d = reinterpret_cast<E1000Dev*>(self);
    if (!d->tx_dirty) return;
    nic_dma_wmb();
    *reinterpret_cast<volatile uint32_t*>(d->mmio + 0x3818) = abi::cpu_to_le32(d->tx_tail);
    d->tx_dirty = false;
    d->tx_queued = 0;
}

void e1000_rx_kick(NicDev* self) {
    auto* d = reinterpret_cast<E1000Dev*>(self);
    if (!d->rx_dirty) return;
    nic_dma_wmb();
    *reinterpret_cast<volatile uint32_t*>(d->mmio + 0x2818) = abi::cpu_to_le32(d->rx_last_repost); // RDT
    d->rx_dirty = false;
}

bool e1000_wait_slot(NicDev* self, volatile E1000TxDesc* txd, uint32_t idx) {
    if ((txd[idx].status & 1u) != 0u) return true;
    e1000_tx_kick(self);
    for (uint32_t spin = 0; spin < 200000u && (txd[idx].status & 1u) == 0u; ++spin) {
        nic_dma_rmb();
    }
    return (txd[idx].status & 1u) != 0u;
}

bool e1000_tx_frame_iov(NicDev* self, abi::IoRing& /*ring*/,
                        const uint8_t* hdr, size_t hdr_len,
                        const uint8_t* p1, size_t len1,
                        const uint8_t* p2, size_t len2,
                        const TxOffload* offload) {
    auto* d = reinterpret_cast<E1000Dev*>(self);
    const size_t frame_len = hdr_len + len1 + len2;
    if (frame_len == 0u || frame_len > kTxBufStride) return false;
    auto* txd = reinterpret_cast<volatile E1000TxDesc*>(d->txq_va);

    const bool do_csum = offload && (offload->flags & TxOffload::kCsumL4) != 0u &&
                         offload->csum_start < 255u && offload->csum_start + offload->csum_offset < 255u;
    // Flush before TDT can wrap back onto TDH (TDT == TDH means empty ring on Intel 8254x).
    if (d->tx_queued >= kTxDescCount / 2u) e1000_tx_kick(self);
    if (do_csum) {
        const uint8_t css = static_cast<uint8_t>(offload->csum_start);
        const uint8_t cso = static_cast<uint8_t>(offload->csum_start + offload->csum_offset);
        const uint8_t tucmd = static_cast<uint8_t>(
            ((offload->flags & TxOffload::kUdp) ? 0u : (1u << 0)) | // TCP
            ((offload->flags & TxOffload::kIpv6) ? 0u : (1u << 1)) | // IP (IPv4)
            (1u << 3) | (1u << 5)); // RS | DEXT
        if (!d->tx_ctx_valid || d->tx_ctx_css != css || d->tx_ctx_cso != cso || d->tx_ctx_cmd != tucmd) {
            const uint32_t cidx = d->tx_tail;
            if (!e1000_wait_slot(self, txd, cidx)) return false;
            // Intel 8254x TCP/IP Context Descriptor (DEXT=1, DTYP=0).
            auto* raw = reinterpret_cast<volatile uint32_t*>(&txd[cidx]);
            raw[0] = 0u; // ipcss=0, ipcso=0, ipcse=0
            raw[1] = abi::cpu_to_le32(static_cast<uint32_t>(css) | (static_cast<uint32_t>(cso) << 8));
            raw[2] = abi::cpu_to_le32(static_cast<uint32_t>(tucmd) << 24);
            raw[3] = 0u; // status=0, hdrlen=0, mss=0
            d->tx_tail = (cidx + 1u) & kTxDescMask;
            ++d->tx_queued;
            d->tx_ctx_valid = true;
            d->tx_ctx_css = css;
            d->tx_ctx_cso = cso;
            d->tx_ctx_cmd = tucmd;
        }
    }

    const uint32_t idx = d->tx_tail;
    if (!e1000_wait_slot(self, txd, idx)) return false;
    const uintptr_t buf_off = static_cast<uintptr_t>(idx) * kTxBufStride;
    auto* dst = reinterpret_cast<uint8_t*>(d->tx_pkt_va + buf_off);
    if (hdr_len) { nic_fast_copy(dst, hdr, hdr_len); dst += hdr_len; }
    if (len1)    { nic_fast_copy(dst, p1, len1);     dst += len1; }
    if (len2)    { nic_fast_copy(dst, p2, len2); }

    if (do_csum) {
        // Intel 8254x Extended Data Descriptor (DEXT=1, DTYP=1, POPTS=TXSM).
        auto* raw = reinterpret_cast<volatile uint32_t*>(&txd[idx]);
        const uint64_t pa = d->tx_pkt_pa + static_cast<uint64_t>(buf_off);
        constexpr uint32_t kDataCmd = (((1u << 0) | (1u << 1) | (1u << 3) | (1u << 5)) << 24) | (1u << 20);
        raw[0] = abi::cpu_to_le32(static_cast<uint32_t>(pa & 0xFFFFFFFFu));
        raw[1] = abi::cpu_to_le32(static_cast<uint32_t>(pa >> 32));
        raw[2] = abi::cpu_to_le32(kDataCmd | static_cast<uint32_t>(frame_len & 0xFFFFFu));
        raw[3] = abi::cpu_to_le32((1u << 1) << 8); // status=0, popts=TXSM (bit 1), special=0
    } else {
        txd[idx].addr = abi::cpu_to_le64(d->tx_pkt_pa + static_cast<uint64_t>(buf_off));
        txd[idx].length = abi::cpu_to_le16(static_cast<uint16_t>(frame_len));
        txd[idx].cso = 0;
        txd[idx].cmd = (1u << 0) | (1u << 1) | (1u << 3); // EOP | IFCS | RS
        txd[idx].status = 0;
        txd[idx].css = 0;
        txd[idx].special = 0;
        d->tx_ctx_valid = false;
    }
    d->tx_tail = (idx + 1u) & kTxDescMask;
    ++d->tx_queued;
    d->tx_dirty = true;
    return true;
}

void e1000_tx_frame(NicDev* self, abi::IoRing& ring, const uint8_t* frame, size_t frame_len) {
    (void)e1000_tx_frame_iov(self, ring, frame, frame_len, nullptr, 0, nullptr, 0, nullptr);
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
        if ((txd[idx].status & 1u) == 0u) return false; // descriptor still owned by NIC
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
    for (uint32_t tries = 0; tries < d->rx_ring_size; ++tries) {
        if ((rxd[d->rx_cur].status & 1u) == 0) {
            if (d->rx_dirty) e1000_rx_kick(self);
            return false;
        }
        nic_dma_rmb();
        const uint32_t idx = d->rx_cur;
        d->rx_cur = (idx + 1u) & (d->rx_ring_size - 1u);
        const uint8_t st = rxd[idx].status;
        const uint8_t err = rxd[idx].errors;
        const uint16_t raw_len = abi::le16_to_cpu(rxd[idx].length);
        const bool eop = (st & (1u << 1)) != 0u;
        // Drop multi-descriptor fragments (and their EOP tail), HW RX errors (bits 0..4, 7), or invalid lengths.
        if (!eop || d->rx_dropping || (err & 0x9Fu) != 0u || raw_len == 0u || raw_len > kBufStride) {
            d->rx_dropping = !eop;
            rxd[idx].status = 0;
            d->rx_last_repost = idx;
            d->rx_dirty = true;
            ++d->base.rx_reposted;
            continue;
        }
        // TCPCS (bit 5) set with IXSM (bit 2) clear and neither TCPE (bit 5) nor IPE (bit 6) error.
        d->base.rx_csum_ok = ((st & (1u << 5)) != 0u) && ((st & (1u << 2)) == 0u) && ((err & 0x60u) == 0u);
        *frame_out = reinterpret_cast<const volatile uint8_t*>(d->rx_pkt_va + static_cast<uintptr_t>(idx) * kBufStride);
        *len_out = raw_len;
        *token_out = idx;
        return true;
    }
    if (d->rx_dirty) e1000_rx_kick(self);
    return false;
}

void e1000_rx_repost(NicDev* self, uint32_t token) {
    auto* d = reinterpret_cast<E1000Dev*>(self);
    if (token >= d->rx_ring_size) return;
    auto* rxd = reinterpret_cast<volatile E1000RxDesc*>(d->rxq_va);
    rxd[token].status = 0;
    d->rx_last_repost = token;
    d->rx_dirty = true;
    ++d->base.rx_reposted;
}

void e1000_ack_irq(NicDev* self) {
    auto* d = reinterpret_cast<E1000Dev*>(self);
    (void)e_r32(d->mmio, 0x00C0); // ICR read-to-clear
}

LinkMode e1000_link_mode(NicDev* self) {
    const uint32_t status = e_r32(reinterpret_cast<E1000Dev*>(self)->mmio, kStatus);
    if (status == ~0u || !(status & kLinkUp)) return {};
    const uint32_t speed = (status >> 6) & 3u;
    return {speed == 0 ? 10u : speed == 1 ? 100u : 1000u, (status & 1u) != 0};
}

int32_t e1000_set_mac(NicDev* self, const uint8_t mac[6]) {
    const auto mmio = reinterpret_cast<E1000Dev*>(self)->mmio;
    const uint32_t lo = abi::rd_le32(mac), hi = abi::rd_le16(mac + 4) | kAddressValid;
    e_w32(mmio, kRah, 0);
    e_w32(mmio, kRal, lo);
    e_w32(mmio, kRah, hi);
    return e_r32(mmio, kRal) == lo && e_r32(mmio, kRah) == hi ? abi::kErrOk : abi::kErrIo;
}

int32_t e1000_set_promisc(NicDev* self, abi::IoRing&, bool on) {
    const auto mmio = reinterpret_cast<E1000Dev*>(self)->mmio;
    const uint32_t ctrl = e_r32(mmio, kRxCtrl);
    if (ctrl == ~0u) return abi::kErrIo;
    e_w32(mmio, kRxCtrl, on ? ctrl | kRxAllUnicast : ctrl & ~kRxAllUnicast);
    const uint32_t after = e_r32(mmio, kRxCtrl);
    return after != ~0u && ((after & kRxAllUnicast) != 0) == on ? abi::kErrOk : abi::kErrIo;
}

bool i82577_link_up(NicDev* self) {
    auto* d = reinterpret_cast<E1000Dev*>(self);
    const uint32_t status = e_r32(d->mmio, kStatus);
    const bool up = (status & kLinkUp) != 0u;
    const uint32_t link = up ? status & (kLinkUp | kGigabit) : 0u;
    if (!d->k1_set || link != d->pch1_link) {
        d->pch1_link = link;
        d->k1_set = i82577_link_workaround(*d, link);
        if (up) {
            e_w32(d->mmio, kTxCtrl, e_r32(d->mmio, kTxCtrl) | (1u << 1));
            (void)e_r32(d->mmio, kStatus);
        }
        if (!d->k1_set && !d->k1_logged) {
            d->k1_logged = true;
            usr::KlogLine(*d->ipc).s("82577lm: cannot apply PHY link workaround");
        }
    }
    return up;
}

bool i218_link_up(NicDev* self) {
    auto* d = reinterpret_cast<E1000Dev*>(self);
    const uint32_t status = e_r32(d->mmio, kStatus);
    const bool up = (status & kLinkUp) != 0u;
    const bool gigabit = up && (status & kGigabit);
    if (up != d->last_link || gigabit != d->gigabit) {
        d->gigabit = gigabit;
        d->last_link = up;
        d->k1_set = false;
        usr::KlogLine(*d->ipc).s(up ? "i218-lm: link up status=" : "i218-lm: link down status=").x(status);
    }
    if (!d->k1_set) {
        d->k1_set = i218_link_clock(d->mmio, *d->ipc, status);
        if (!d->k1_set && !d->k1_logged) {
            d->k1_logged = true;
            usr::KlogLine(*d->ipc).s("i218-lm: cannot configure link clock");
        }
    }
    return up;
}

bool e1000_link_up(NicDev* self) {
    auto* d = reinterpret_cast<E1000Dev*>(self);
    const bool up = (e_r32(d->mmio, kStatus) & kLinkUp) != 0u;
    if (d->i82580 && up != d->last_link) {
        d->last_link = up;
        usr::KlogLine(*d->ipc).s("igb: bdf=").x(d->bdf, 4).s(up ? " link up status=" : " link down status=").x(e_r32(d->mmio, kStatus));
    }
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
    const bool igb = pinfo.device == abi::kPciDevIntel82576 || pinfo.device == abi::kPciDevIntel82580;
    d.pch = pch;
    d.igb = igb;
    d.ipc = &ring;
    d.i82577 = pinfo.device == abi::kPciDevIntel82577LM;
    d.i218 = pinfo.device == abi::kPciDevIntelI218LM;
    const bool integrated = pch || d.i82577 || d.i218;
    d.integrated = integrated;
    d.bdf = abi::pci_encode_bdf(pinfo.bus, pinfo.slot, pinfo.func);
    if (igb) {
        if (!igb_reset(d.mmio, ring)) return nullptr;
        d.i82580 = pinfo.device == abi::kPciDevIntel82580;
        d.bdf = abi::pci_encode_bdf(pinfo.bus, pinfo.slot, pinfo.func);
        if (!igb_start_link(d, ring)) usr::KlogLine(ring).s("igb: PHY autonegotiation unavailable");
    } else if (integrated) {
        pch_quiesce(d.mmio, ring);
        // Restore the PCH1 packet buffer split before reset, including after a PXE boot.
        if (d.i82577) e_w32(d.mmio, 0x1000, 26u); // PBA, KiB allocated to receive
        if (!pch_reset(d.mmio, ring)) return nullptr;
        if (d.i82577) {
            // Reject line noise as bad CRCs and apply the PHY bias workaround.
            constexpr uintptr_t kCrcOffset = 0x5F50, kAnalogBias = 0x3004;
            e_w32(d.mmio, kCrcOffset, 0x65656565u);
            e_w32(d.mmio, kAnalogBias, e_r32(d.mmio, kAnalogBias) | 0x00050000u);
        }
        pch_start_link(d.mmio, ring);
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
    if ((integrated || igb) && (!(rah & kAddressValid) || (ral & 1u) || !(ral | (rah & 0xFFFFu)))) return nullptr;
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

    // Both formats take a packet address and a zero second quadword on submission.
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
    if (!integrated) {
        e_w32(d.mmio, kRal, abi::rd_le32(d.base.mac));
        e_w32(d.mmio, kRah, abi::rd_le16(d.base.mac + 4) | kAddressValid);
    }
    if (igb) {
        // Advanced descriptor, one 2 KiB packet buffer, drop on queue exhaustion.
        e_w32(d.mmio, kSrrctl, (1u << 25) | (1u << 31) | (kBufStride / 1024u));
        e_w32(d.mmio, kRxDctl, kQueueEnable | 8u | (8u << 8) | (1u << 16));
    }
    e_w32(d.mmio, kRxCtrl, (1u << 1) | kRxAllMulticast | (1u << 15) | (1u << 26));
    if (!igb) e_w32(d.mmio, 0x2818, d.rx_ring_size - 1u);

    auto* txd = reinterpret_cast<volatile E1000TxDesc*>(d.txq_va);
    for (uint32_t i = 0; i < kTxDescCount; ++i) {
        if (igb) {
            auto& desc = reinterpret_cast<volatile IgbTxDesc*>(d.txq_va)[i];
            desc.addr = 0;
            desc.cmd_len = 0;
            desc.info_status = abi::cpu_to_le32(1u);
            continue;
        }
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
    if (igb) {
        e_w32(d.mmio, kTxDctl, kQueueEnable | 8u | (1u << 8) | (1u << 16));
        unsigned tries = 0;
        while (!(e_r32(d.mmio, kRxDctl) & kQueueEnable) || !(e_r32(d.mmio, kTxDctl) & kQueueEnable)) {
            if (++tries == 20) {
                igb_quiesce(d.mmio, ring);
                return nullptr;
            }
            e1000_sleep(ring, 1);
        }
        nic_mb();
        e_w32(d.mmio, 0x2818, d.rx_ring_size - 1u);
    }
    // Let the PCH MAC fetch more than one transmit request at a time (TCTL.MULR).
    constexpr uint32_t kMultipleRequests = 1u << 28;
    constexpr uint32_t kRetryLateCollision = 1u << 24, kTxEnable = 1u << 1;
    uint32_t tctl = (1u << 3) | (0x10u << 4) | (0x40u << 12);
    if (integrated) tctl |= kMultipleRequests;
    if (d.i82577) {
        i82577_init_tx(d.mmio);
        i82577_take_ownership(d.mmio);
        // PCH1 enables transmission after the link workaround.
        tctl |= kRetryLateCollision;
    } else {
        tctl |= kTxEnable;
    }
    e_w32(d.mmio, kTxCtrl, tctl);
    e_w32(d.mmio, 0x0410, 10u | (8u << 10) | (6u << 20));

    e_w32(d.mmio, 0x00C4, 0);
    e_w32(d.mmio, 0x2820, 0);
    e_w32(d.mmio, 0x282C, 0);
    e_w32(d.mmio, 0x5000, (1u << 8) | (1u << 9)); // RXCSUM: IPOFLD | TUOFLD
    (void)e_r32(d.mmio, 0x00C0);

    d.base.name = pch ? "82579v" : "e1000";
    d.base.rx_ring_size = d.rx_ring_size;
    d.base.vlan_mtu = true;
    d.base.needs_rx_poll_sleep = true;
    d.base.offloads = kNicOffloadTxCsum4 | kNicOffloadTxCsum6 | kNicOffloadRxCsum;
    d.base.tx_frame = e1000_tx_frame;
    d.base.tx_frame_iov = e1000_tx_frame_iov;
    d.base.tx_frame_direct = integrated ? nullptr : e1000_tx_frame_direct;
    d.base.tx_kick = e1000_tx_kick;
    d.base.rx_kick = e1000_rx_kick;
    d.base.rx_has_pending = e1000_rx_has_pending;
    d.base.rx_pop = e1000_rx_pop;
    d.base.rx_repost = e1000_rx_repost;
    d.base.ack_irq = e1000_ack_irq;
    d.base.link_up = e1000_link_up;
    d.base.link_mode = e1000_link_mode;
    d.base.set_mac = integrated ? nullptr : e1000_set_mac;
    d.base.set_promisc = e1000_set_promisc;
    if (integrated) d.base.stop = e1000_pch_stop;
    if (d.i82577) {
        d.base.name = "82577lm";
        d.base.offloads = kNicOffloadRxCsum;
        d.base.link_up = i82577_link_up;
    } else if (d.i218) {
        d.base.name = "i218-lm";
        d.base.link_up = i218_link_up;
    } else if (igb) {
        d.base.name = pinfo.device == abi::kPciDevIntel82580 ? "82580" : "82576";
        if (pinfo.device == abi::kPciDevIntel82580) {
            const uint32_t bdf = abi::pci_encode_bdf(pinfo.bus, pinfo.slot, pinfo.func);
            uint32_t subsys = 0;
            // HP NC365T (103c:1780) shares the controller ID with Intel's I340.
            if (usr::pci_cfg_read32(ring, bdf, abi::kPciRegSubsys, &subsys) && subsys == 0x1780103cu)
                d.base.name = "82580-NC365T";
        }
        // igb uses advanced descriptors and rings its own doorbells. The
        // e1000 scatter/gather and checksum paths use a different layout.
        d.base.tx_frame = igb_tx_frame;
        d.base.offloads = 0;
        d.base.tx_frame_iov = nullptr;
        d.base.tx_kick = nullptr;
        d.base.rx_kick = nullptr;
        d.base.tx_frame_direct = nullptr;
        d.base.rx_has_pending = igb_rx_pending;
        d.base.rx_pop = igb_rx_pop;
        d.base.rx_repost = igb_repost;
        d.base.stop = igb_stop;
        if (d.i82580) e_w32(d.mmio, kCtrlExt, e_r32(d.mmio, kCtrlExt) | (1u << 28));
    }
    const bool irq_claimed = nic_claim_irq(&d.base, ring, pinfo.irq);
    d.irq_claimed = irq_claimed;
    d.base.suspend = [](NicDev* self, abi::IoRing& r) {
        auto& dev = *reinterpret_cast<E1000Dev*>(self);
        e_w32(dev.mmio, kIntrClear, 0xFFFFFFFFu);
        e_w32(dev.mmio, kRxCtrl, 0u);
        e_w32(dev.mmio, kTxCtrl, 0u);
        if (dev.igb) igb_quiesce(dev.mmio, r);
        else if (dev.integrated) pch_quiesce(dev.mmio, r);
        (void)e_r32(dev.mmio, 0x00C0);
    };
    d.base.resume = [](NicDev* self, abi::IoRing& r) -> bool {
        auto& dev = *reinterpret_cast<E1000Dev*>(self);
        if (dev.igb) {
            if (!igb_reset(dev.mmio, r)) return false;
            (void)igb_start_link(dev, r);
        } else if (dev.integrated) {
            pch_quiesce(dev.mmio, r);
            if (dev.i82577) e_w32(dev.mmio, 0x1000, 26u);
            if (!pch_reset(dev.mmio, r)) return false;
            if (dev.i82577) {
                e_w32(dev.mmio, 0x5F50, 0x65656565u);
                e_w32(dev.mmio, 0x3004, e_r32(dev.mmio, 0x3004) | 0x00050000u);
            }
            pch_start_link(dev.mmio, r);
        } else {
            e_w32(dev.mmio, kIntrClear, 0xFFFFFFFFu);
            e_w32(dev.mmio, kRxCtrl, 0u);
            e_w32(dev.mmio, kTxCtrl, 0u);
            e_w32(dev.mmio, kCtrl, e_r32(dev.mmio, kCtrl) | kMacReset);
            for (int i = 0; i < 200; ++i) nic_mb();
            for (int i = 0; i < 100 && (e_r32(dev.mmio, kCtrl) & kMacReset); ++i) e1000_sleep(r, 1);
            e_w32(dev.mmio, kIntrClear, 0xFFFFFFFFu);
            e_w32(dev.mmio, kCtrl, kSetLinkUp | (1u << 5));
        }
        usr::pci_dma_on(r, dev.bdf);
        auto* rxd = reinterpret_cast<volatile E1000RxDesc*>(dev.rxq_va);
        for (uint32_t i = 0; i < dev.rx_ring_size; ++i) {
            rxd[i].addr = abi::cpu_to_le64(dev.rx_pkt_pa + static_cast<uint64_t>(i) * kBufStride);
            rxd[i].length = 0;
            rxd[i].checksum = 0;
            rxd[i].status = 0;
            rxd[i].errors = 0;
            rxd[i].special = 0;
        }
        dev.rx_cur = dev.tx_tail = dev.tx_queued = dev.rx_last_repost = 0;
        dev.tx_dirty = dev.rx_dirty = dev.rx_dropping = dev.tx_ctx_valid = false;
        e_w32(dev.mmio, 0x2800, static_cast<uint32_t>(dev.rxq_pa & 0xFFFFFFFFu));
        e_w32(dev.mmio, 0x2804, static_cast<uint32_t>(dev.rxq_pa >> 32));
        e_w32(dev.mmio, 0x2808, dev.rx_ring_size * sizeof(E1000RxDesc));
        e_w32(dev.mmio, 0x2810, 0);
        if (!dev.integrated) {
            e_w32(dev.mmio, kRal, abi::rd_le32(dev.base.mac));
            e_w32(dev.mmio, kRah, abi::rd_le16(dev.base.mac + 4) | kAddressValid);
        }
        if (dev.igb) {
            e_w32(dev.mmio, kSrrctl, (1u << 25) | (1u << 31) | (kBufStride / 1024u));
            e_w32(dev.mmio, kRxDctl, kQueueEnable | 8u | (8u << 8) | (1u << 16));
        }
        e_w32(dev.mmio, kRxCtrl, (1u << 1) | kRxAllMulticast | (1u << 15) | (1u << 26));
        if (!dev.igb) e_w32(dev.mmio, 0x2818, dev.rx_ring_size - 1u);

        auto* txd = reinterpret_cast<volatile E1000TxDesc*>(dev.txq_va);
        for (uint32_t i = 0; i < kTxDescCount; ++i) {
            if (dev.igb) {
                auto& desc = reinterpret_cast<volatile IgbTxDesc*>(dev.txq_va)[i];
                desc.addr = 0;
                desc.cmd_len = 0;
                desc.info_status = abi::cpu_to_le32(1u);
                continue;
            }
            txd[i].addr = 0;
            txd[i].length = 0;
            txd[i].cso = 0;
            txd[i].cmd = 0;
            txd[i].status = 1;
            txd[i].css = 0;
            txd[i].special = 0;
        }
        e_w32(dev.mmio, 0x3800, static_cast<uint32_t>(dev.txq_pa & 0xFFFFFFFFu));
        e_w32(dev.mmio, 0x3804, static_cast<uint32_t>(dev.txq_pa >> 32));
        e_w32(dev.mmio, 0x3808, kTxDescCount * sizeof(E1000TxDesc));
        e_w32(dev.mmio, 0x3810, 0);
        e_w32(dev.mmio, 0x3818, 0);
        if (dev.igb) {
            e_w32(dev.mmio, kTxDctl, kQueueEnable | 8u | (1u << 8) | (1u << 16));
            for (unsigned tries = 0; tries < 20 && (!(e_r32(dev.mmio, kRxDctl) & kQueueEnable) || !(e_r32(dev.mmio, kTxDctl) & kQueueEnable)); ++tries) {
                e1000_sleep(r, 1);
            }
            nic_mb();
            e_w32(dev.mmio, 0x2818, dev.rx_ring_size - 1u);
        }
        constexpr uint32_t kMultipleRequests = 1u << 28;
        constexpr uint32_t kRetryLateCollision = 1u << 24, kTxEnable = 1u << 1;
        uint32_t tctl = (1u << 3) | (0x10u << 4) | (0x40u << 12);
        if (dev.integrated) tctl |= kMultipleRequests;
        if (dev.i82577) {
            i82577_init_tx(dev.mmio);
            i82577_take_ownership(dev.mmio);
            tctl |= kRetryLateCollision;
        } else {
            tctl |= kTxEnable;
        }
        e_w32(dev.mmio, kTxCtrl, tctl);
        e_w32(dev.mmio, 0x0410, 10u | (8u << 10) | (6u << 20));
        e_w32(dev.mmio, 0x00C4, 0);
        e_w32(dev.mmio, 0x2820, 0);
        e_w32(dev.mmio, 0x282C, 0);
        e_w32(dev.mmio, 0x5000, (1u << 8) | (1u << 9));
        if (dev.i82580) e_w32(dev.mmio, kCtrlExt, e_r32(dev.mmio, kCtrlExt) | (1u << 28));
        (void)e_r32(dev.mmio, 0x00C0);
        if (dev.irq_claimed || (!dev.integrated && !dev.igb)) e_w32(dev.mmio, kIntrMask, (1u << 7) | (1u << 6) | (1u << 2));
        return true;
    };
    if (irq_claimed || (!integrated && !igb)) e_w32(d.mmio, kIntrMask, (1u << 7) | (1u << 6) | (1u << 2));
    return probe.done();
}

} // namespace net
