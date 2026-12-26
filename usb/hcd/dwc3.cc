// Synopsys / Apple Silicon DWC3 USB 3.x host-mode bring-up and xHCI handoff
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "core/usb.h"
#include "hcd/apple_atcphy.h"
#include "common/fdt_prop.h"
#include "common/hwio.h"
#include "common/klog.h"

namespace usb {
namespace {

// DWC3 Global Registers (offset +0xC100 from controller MMIO base).
constexpr uint32_t kRegGsbuscfg0   = 0xC100u; // Global SoC Bus Config 0
constexpr uint32_t kRegGctl        = 0xC110u; // Global Control
constexpr uint32_t kRegGtxthrcfg    = 0xC108u; // Global Tx Threshold Control
constexpr uint32_t kRegGuctl1       = 0xC11Cu; // Global User Control 1
constexpr uint32_t kRegGsnpsid     = 0xC120u; // Global Synopsys ID
constexpr uint32_t kRegGusb2phycfg = 0xC200u; // Global USB2 PHY Config 0
constexpr uint32_t kRegGusb3pipectl = 0xC2C0u; // Global USB3 PIPE Control 0
constexpr uint32_t kRegGfladj      = 0xC630u; // Global Frame Length Adjustment

// GSBUSCFG0 burst enable bits.
constexpr uint32_t kBusIncr4       = 1u << 1;
constexpr uint32_t kBusIncr8       = 1u << 2;
constexpr uint32_t kBusIncr16      = 1u << 3;

// GCTL bits.
constexpr uint32_t kGctlDsblClkGtng   = 1u << 0;
constexpr uint32_t kGctlCoreSoftReset = 1u << 11;
constexpr uint32_t kGctlPrtCapMask    = 3u << 12;
constexpr uint32_t kGctlPrtCapHost    = 1u << 12;
constexpr uint32_t kGctlU2RstEcn      = 1u << 16;

// GUSB2PHYCFG bits.
constexpr uint32_t kGusb2SuspPhy    = 1u << 6;
constexpr uint32_t kGusb2PhySoftRst = 1u << 31;

// GUSB3PIPECTL bits.
constexpr uint32_t kGusb3SuspPhy    = 1u << 17;
constexpr uint32_t kGusb3PipeSoftRst = 1u << 31;

// GFLADJ bits (30 MHz sideband SOF frame adjustment).
constexpr uint32_t kGfladj30MhzSdbndSel = 1u << 7;
constexpr uint32_t kGfladj30MhzMask     = 0x3Fu;
constexpr uint32_t kGfladj30MhzDefault  = 0x20u;

inline uint32_t dwc3_r32(uintptr_t base, uint32_t off) {
    return usr::mmio_le_r32(base + off);
}

inline void dwc3_w32(uintptr_t base, uint32_t off, uint32_t v) {
    usb_mb();
    usr::mmio_le_w32(base + off, v);
    usb_mb();
}

void atcphy_delay_us(void* ctx, uint32_t us) {
    auto* ring = reinterpret_cast<abi::IoRing*>(ctx);
    if (!ring) return;
    if (us >= 1000u) usb_sleep_ms(*ring, (us + 999u) / 1000u);
    else usb_delay(*ring, 1u);
}

uint64_t addr_dist(uint64_t a, uint64_t b) { return a >= b ? (a - b) : (b - a); }

// Locate and bring up the companion Apple Silicon Type-C / USB4 PHY in host mode.
void bring_up_companion_atcphy(abi::IoRing& ring, const abi::PlatformDevInfo& dwc3_info) {
    uint32_t dwc3_idx = abi::kDtNotPlatform;
    usr::for_each_platform_dev(ring, [&](uint32_t idx, const abi::PlatformDevInfo& dev) {
        if (dev.mmio_phys == dwc3_info.mmio_phys && dev.mmio_va == dwc3_info.mmio_va) {
            dwc3_idx = idx;
            return false;
        }
        return true;
    }, abi::kPlatformAppleDwc3);

    uint32_t target_phy_idx = abi::kDtNotPlatform;
    if (dwc3_idx != abi::kDtNotPlatform) {
        abi::DtPhandleTarget target{};
        usr::Vec<uint32_t> cells;
        if (usr::dt_phandle(ring, dwc3_idx, "phys", "#phy-cells", 0u, target, cells) >= 0 &&
            target.kind == abi::kPlatformAppleAtcPhy && target.dev_index != abi::kDtNotPlatform) {
            target_phy_idx = target.dev_index;
        }
    }

    abi::PlatformDevInfo phy_dev{};
    bool found = false;
    uint64_t best_dist = ~0ULL;

    usr::for_each_platform_dev(ring, [&](uint32_t idx, const abi::PlatformDevInfo& dev) {
        if (!dev.mmio_va || dev.mmio_size < kAtcContigMinSize) return true;
        if (target_phy_idx != abi::kDtNotPlatform) {
            if (idx == target_phy_idx) {
                phy_dev = dev;
                found = true;
                return false;
            }
            return true;
        }
        const uint64_t d = addr_dist(dev.mmio_phys, dwc3_info.mmio_phys);
        if (!found || d < best_dist) {
            best_dist = d;
            phy_dev = dev;
            found = true;
        }
        return true;
    }, abi::kPlatformAppleAtcPhy);

    if (!found) return;

    AtcPhyGen gen = atcphy_gen_from_compat(phy_dev.compat);
    if (gen == AtcPhyGen::kUnknown) gen = AtcPhyGen::kM1;

    AtcPhyMmioOps delay_ops{};
    delay_ops.ctx = &ring;
    delay_ops.delay_us = atcphy_delay_us;

    AtcPhy phy{};
    if (!phy.init_contiguous(static_cast<uintptr_t>(phy_dev.mmio_va), phy_dev.mmio_size, gen, &delay_ops)) return;
    if (phy.bring_up_host(AtcLanePolarity::kNormal)) {
        usr::KlogLine(ring).s("usb dwc3: Apple ATC PHY (").s(atcphy_gen_name(gen))
                           .s(") USB2+USB3 host mode ready");
    }
}

// What the devicetree wants of the core. Linux drivers/usb/dwc3/core.h:229, 283, 328
void board_settings(abi::IoRing& ring, const abi::PlatformDevInfo& info, uintptr_t base, uint32_t snpsid) {
    uint32_t index = abi::kDtNotPlatform;
    usr::for_each_platform_dev(ring, [&](uint32_t i, const abi::PlatformDevInfo& dev) {
        if (dev.mmio_phys != info.mmio_phys) return true;
        index = i;
        return false;
    }, abi::kPlatformAppleDwc3);
    if (index == abi::kDtNotPlatform || snpsid >> 16 != 0x5533u) return;
    usr::Vec<uint8_t> v;
    const auto has = [&](const char* name) { return usr::dt_prop(ring, index, name, v) >= 0; };
    const auto byte = [&](const char* name) { return usr::dt_prop(ring, index, name, v) == 1 ? v[0] : 0u; };
    const uint32_t park = (has("snps,parkmode-disable-ss-quirk") ? 1u << 17 : 0u) | (has("snps,parkmode-disable-hs-quirk") ? 1u << 16 : 0u);
    if (park) dwc3_w32(base, kRegGuctl1, dwc3_r32(base, kRegGuctl1) | park);
    if (has("snps,dis_rxdet_inp3_quirk")) dwc3_w32(base, kRegGusb3pipectl, dwc3_r32(base, kRegGusb3pipectl) | 1u << 28);
    const uint32_t packets = byte("snps,tx-thr-num-pkt"), burst = byte("snps,tx-max-burst");
    if (packets && burst) dwc3_w32(base, kRegGtxthrcfg, (dwc3_r32(base, kRegGtxthrcfg) & ~0x0FFF0000u) | 1u << 29 | (packets & 15u) << 24 | burst << 16);
}

} // namespace

UsbHcd* probe_dwc3_mmio(abi::IoRing& ring, const abi::PlatformDevInfo& info) {
    if (info.kind != abi::kPlatformAppleDwc3 || !info.mmio_va || info.mmio_size < 0xC700u) return nullptr;

    // 0. Bring up any companion Apple Type-C / USB4 PHY in host mode before touching DWC3 registers.
    bring_up_companion_atcphy(ring, info);

    const uintptr_t base = static_cast<uintptr_t>(info.mmio_va);

    const uint32_t snpsid = dwc3_r32(base, kRegGsnpsid);
    if (snpsid == 0u || snpsid == 0xFFFFFFFFu) return nullptr;

    // 1. Core + USB2/USB3 PHY soft reset sequence.
    uint32_t gctl = dwc3_r32(base, kRegGctl);
    dwc3_w32(base, kRegGctl, gctl | kGctlCoreSoftReset);

    uint32_t phy2 = dwc3_r32(base, kRegGusb2phycfg);
    dwc3_w32(base, kRegGusb2phycfg, phy2 | kGusb2PhySoftRst);

    uint32_t pipe3 = dwc3_r32(base, kRegGusb3pipectl);
    dwc3_w32(base, kRegGusb3pipectl, pipe3 | kGusb3PipeSoftRst);

    usb_sleep_ms(ring, 50u);

    dwc3_w32(base, kRegGusb2phycfg, phy2 & ~(kGusb2PhySoftRst | kGusb2SuspPhy));
    dwc3_w32(base, kRegGusb3pipectl, pipe3 & ~(kGusb3PipeSoftRst | kGusb3SuspPhy));
    usb_sleep_ms(ring, 10u);

    // 2. Release core reset and switch port capability direction to Host mode (PRTCAPDIR = 1).
    gctl &= ~(kGctlCoreSoftReset | kGctlPrtCapMask | kGctlDsblClkGtng);
    gctl |= kGctlPrtCapHost | kGctlU2RstEcn;
    dwc3_w32(base, kRegGctl, gctl);

    // 3. Enable AXI INCR4/8/16 bursts and program 30 MHz frame length adjustment if unset.
    const uint32_t buscfg0 = dwc3_r32(base, kRegGsbuscfg0);
    dwc3_w32(base, kRegGsbuscfg0, buscfg0 | kBusIncr4 | kBusIncr8 | kBusIncr16);

    uint32_t gfladj = dwc3_r32(base, kRegGfladj);
    if ((gfladj & kGfladj30MhzMask) == 0u) {
        gfladj = (gfladj & ~kGfladj30MhzMask) | kGfladj30MhzSdbndSel | kGfladj30MhzDefault;
        dwc3_w32(base, kRegGfladj, gfladj);
    }

    board_settings(ring, info, base, snpsid);
    usb_sleep_ms(ring, 10u);
    usr::KlogLine(ring).s("usb dwc3: host mode ready snpsid=0x").x(snpsid, 8);

    // 4. Hand off the integrated xHCI register block at base+0x0000 to the shared xHCI engine.
    return probe_xhci_mmio(ring, base, info.mmio_phys, info.irq, "dwc3-xhci", info.mmio_size, info.dma_offset);
}

} // namespace usb
