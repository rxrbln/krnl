// Network controller discovery and driver probe dispatcher
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "common/pci_client.h"
#include "common/read_all.h"
#include "abi/platform.h"
#include "drivers/nic.h"
#include "drivers/usb-net.h"

namespace net {

NicDev* probe_sun8i_emac(abi::IoRing&, const abi::PlatformDevInfo&);
NicDev* probe_bcmgenet(abi::IoRing&, const abi::PlatformDevInfo&);
NicDev* probe_cadence_gem(abi::IoRing&, const abi::PlatformDevInfo&);
NicDev* probe_brcmfmac_sdio(abi::IoRing&, const abi::PlatformDevInfo&);

namespace {

struct PciNicDriverEntry {
    uint16_t vendor;
    uint16_t device;
    NicDev* (*probe)(abi::IoRing&, const abi::PciDevInfo&);
};

constexpr PciNicDriverEntry kPciNicDrivers[] = {
    {abi::kPciVendVirtio,  abi::kPciDevVirtioNetLegacy, probe_virtio_net_pci},
    {abi::kPciVendVirtio,  abi::kPciDevVirtioNetModern, probe_virtio_net_pci},
    {abi::kPciVendIntel,   abi::kPciDevIntelE1000,      probe_e1000_pci},
    {abi::kPciVendIntel,   abi::kPciDevIntelE1000e,     probe_e1000_pci},
    {abi::kPciVendIntel,   abi::kPciDevIntel82576,      probe_e1000_pci},
    {abi::kPciVendIntel,   abi::kPciDevIntel82580,      probe_e1000_pci},
    {abi::kPciVendIntel,   abi::kPciDevIntel82577LM,    probe_e1000_pci},
    {abi::kPciVendIntel,   abi::kPciDevIntel82579V,     probe_e1000_pci},
    {abi::kPciVendIntel,   abi::kPciDevIntelI218LM,     probe_e1000_pci},
    {abi::kPciVendIntel,   abi::kPciDevIntelE100,       probe_e100_pci},
    {abi::kPciVendIntel,   abi::kPciDevIntelE100ER,     probe_e100_pci},
    {abi::kPciVendIntel,   abi::kPciDevIntelE100_1029,  probe_e100_pci},
    {abi::kPciVendIntel,   abi::kPciDevIntelE100_1030,  probe_e100_pci},
    {abi::kPciVendIntel,   abi::kPciDevIntelE100_1039,  probe_e100_pci},
    {abi::kPciVendIntel,   abi::kPciDevIntelE100_1050,  probe_e100_pci},
    {abi::kPciVendIntel,   abi::kPciDevIntelE100_1064,  probe_e100_pci},
    {abi::kPciVendIntel,   abi::kPciDevIntelE100_2449,  probe_e100_pci},
    {abi::kPciVendAmd,     abi::kPciDevAmdPcnet32,      probe_pcnet32_pci},
    {abi::kPciVendAmd,     abi::kPciDevAmdPcnetHome,    probe_pcnet32_pci},
    {abi::kPciVendRealtek, abi::kPciDevRealtek8029,     probe_ne2k_pci},
    {abi::kPciVendWinbond, abi::kPciDevWinbond89C940,   probe_ne2k_pci},
    {abi::kPciVendWinbond, abi::kPciDevWinbond89C940F,  probe_ne2k_pci},
    {abi::kPciVendCompex,  abi::kPciDevCompexRl2000,    probe_ne2k_pci},
    {abi::kPciVendKti,     abi::kPciDevKtiEt32P2,       probe_ne2k_pci},
    {abi::kPciVendNetvin,  abi::kPciDevNetvinNv5000,    probe_ne2k_pci},
    {abi::kPciVendVia,     abi::kPciDevVia86C926,       probe_ne2k_pci},
    {abi::kPciVendSurecom, abi::kPciDevSurecomNe34,     probe_ne2k_pci},
    {abi::kPciVendHoltek,  abi::kPciDevHoltek80232,     probe_ne2k_pci},
    {abi::kPciVendHoltek,  abi::kPciDevHoltek80229,     probe_ne2k_pci},
    {abi::kPciVendProlan,  abi::kPciDevProlanNe2k,      probe_ne2k_pci},
    {abi::kPciVendRealtek, abi::kPciDevRealtek8139,     probe_rtl8139_pci},
    {abi::kPciVendRealtek, abi::kPciDevRtl8822ce,       probe_rtl8822ce_pci},
    {abi::kPciVendRealtek, abi::kPciDevRtl8111,         probe_rtl8111_pci},
    {abi::kPciVendRealtek, abi::kPciDevRtl8161,         probe_rtl8111_pci},
    {abi::kPciVendRealtek, abi::kPciDevRtl8136,         probe_rtl8111_pci},
    {abi::kPciVendRealtek, abi::kPciDevRtl8169,         probe_rtl8111_pci},
    {abi::kPciVendRealtek, abi::kPciDevRtl8167,         probe_rtl8111_pci},
    {abi::kPciVendRealtek, abi::kPciDevRtl8125,         probe_rtl8111_pci},
    {abi::kPciVendRealtek, abi::kPciDevRtl8126,         probe_rtl8111_pci},
    {abi::kPciVendRealtek, abi::kPciDevRtl8127,         probe_rtl8111_pci},
    {abi::kPciVend3Com,    abi::kPciDev3Com3c905C,      probe_3c90x_pci},
    {abi::kPciVend3Com,    abi::kPciDev3Com3c905B,      probe_3c90x_pci},
    {abi::kPciVend3Com,    abi::kPciDev3Com3c905BCombo, probe_3c90x_pci},
    {abi::kPciVend3Com,    abi::kPciDev3Com3c905BFx,    probe_3c90x_pci},
    {abi::kPciVend3Com,    abi::kPciDev3Com3c920B,      probe_3c90x_pci},
    {abi::kPciVend3Com,    abi::kPciDev3Com3c980,       probe_3c90x_pci},
    {abi::kPciVendVia,     abi::kPciDevViaRhine1,       probe_via_rhine_pci},
    {abi::kPciVendVia,     abi::kPciDevViaRhine2,       probe_via_rhine_pci},
    {abi::kPciVendVia,     abi::kPciDevViaRhine3,       probe_via_rhine_pci},
    {abi::kPciVendVia,     abi::kPciDevViaRhine3M,      probe_via_rhine_pci},
    {abi::kPciVendApple,   abi::kPciDevAppleSungem,     probe_sungem_pci},
    {abi::kPciVendApple,   abi::kPciDevAppleSungem2,    probe_sungem_pci},
    {abi::kPciVendApple,   abi::kPciDevAppleK2Gmac,     probe_sungem_pci},
    {abi::kPciVendSun,     abi::kPciDevSunEri,          probe_sungem_pci},
    {abi::kPciVendSun,     abi::kPciDevSunGem,          probe_sungem_pci},
    {abi::kPciVendSun,     abi::kPciDevSunHme,          probe_sunhme_pci},
    {abi::kPciVendDec,     abi::kPciDevDec21040,        probe_tulip_pci},
    {abi::kPciVendDec,     abi::kPciDevDec21140,        probe_tulip_pci},
    {abi::kPciVendDec,     abi::kPciDevDec21041,        probe_tulip_pci},
    {abi::kPciVendDec,     abi::kPciDevDec21142,        probe_tulip_pci},
    {abi::kPciVendSgi,     abi::kPciDevSgiIoc3,         probe_ioc3_eth_pci},
    {abi::kPciVendBroadcom, abi::kPciDevBcm5709,        probe_bnx2_pci},
    {abi::kPciVendBroadcom, abi::kPciDevBcm5704,        probe_tg3_pci},
    {abi::kPciVendBroadcom, abi::kPciDevBcm5704S,       probe_tg3_pci},
    {abi::kPciVendBroadcom, abi::kPciDevBcm5705M,       probe_tg3_pci},
    {abi::kPciVendBroadcom, abi::kPciDevBcm5714,        probe_tg3_pci},
    {abi::kPciVendBroadcom, abi::kPciDevBcm5714S,       probe_tg3_pci},
    {abi::kPciVendBroadcom, abi::kPciDevBcm5715,        probe_tg3_pci},
    {abi::kPciVendBroadcom, abi::kPciDevBcm5715S,       probe_tg3_pci},
    {abi::kPciVendBroadcom, abi::kPciDevBcm57761,       probe_tg3_pci},
    {abi::kPciVendBroadcom, abi::kPciDevBcm57762,         probe_tg3_pci},
    {abi::kPciVendBroadcom, abi::kPciDevBcm57765,         probe_tg3_pci},
    {abi::kPciVendBroadcom, abi::kPciDevBcm57766,         probe_tg3_pci},
    {abi::kPciVendBroadcom, abi::kPciDevBcm57781,         probe_tg3_pci},
    {abi::kPciVendBroadcom, abi::kPciDevBcm57782,         probe_tg3_pci},
    {abi::kPciVendBroadcom, abi::kPciDevBcm57785,         probe_tg3_pci},
    {abi::kPciVendBroadcom, abi::kPciDevBcm57786,         probe_tg3_pci},
    {abi::kPciVendBroadcom, abi::kPciDevBcm57791,         probe_tg3_pci},
    {abi::kPciVendBroadcom, abi::kPciDevBcm57795,         probe_tg3_pci},
    {abi::kPciVendMarvell,  abi::kPciDevMarvell88E8036,   probe_sky2_pci},
    {abi::kPciVendMarvell,  abi::kPciDevMarvell88E8038,   probe_sky2_pci},
    {abi::kPciVendMarvell,  abi::kPciDevMarvell88E8039,   probe_sky2_pci},
    {abi::kPciVendMarvell,  abi::kPciDevMarvell88E8040,   probe_sky2_pci},
    {abi::kPciVendMarvell,  abi::kPciDevMarvell88E8040T,  probe_sky2_pci},
    {abi::kPciVendMarvell,  abi::kPciDevMarvell88E8052,   probe_sky2_pci},
    {abi::kPciVendMarvell,  abi::kPciDevMarvell88E8050,   probe_sky2_pci},
    {abi::kPciVendMarvell,  abi::kPciDevMarvell88E8053,   probe_sky2_pci},
    {abi::kPciVendMarvell,  abi::kPciDevMarvell88E8055,   probe_sky2_pci},
    {abi::kPciVendMarvell,  abi::kPciDevMarvell88E8056,   probe_sky2_pci},
    {abi::kPciVendMarvell,  abi::kPciDevMarvell88E8071,   probe_sky2_pci},
    {abi::kPciVendMarvell,  abi::kPciDevMarvell88E8072,   probe_sky2_pci},
    {abi::kPciVendMarvell,  abi::kPciDevMarvell88E8057,   probe_sky2_pci},
    {abi::kPciVendMarvell,  abi::kPciDevMarvell88E8059,   probe_sky2_pci},
    {abi::kPciVendAttansic, abi::kPciDevAtherosAr8132,     probe_atl1c_pci},
    {abi::kPciVendAttansic, abi::kPciDevAtherosAr8131,     probe_atl1c_pci},
    {abi::kPciVendAtheros,  abi::kPciDevAtherosAr928x,     probe_ath9k_pci},
    {abi::kPciVendIntersil, abi::kPciDevIntersilPrism25,   probe_orinoco_pci},
    {abi::kPciVendIntersil, abi::kPciDevIntersilPrism25M,  probe_orinoco_pci},
    {abi::kPciVendApple,    abi::kPciDevAppleKeyLargo,     probe_airport_macio},
    {abi::kPciVendApple,    abi::kPciDevApplePangea,       probe_airport_macio},
    {abi::kPciVendApple,    abi::kPciDevAppleIntrepid,     probe_airport_macio},
};

constexpr const UsbNetFraming* kUsbNetDrivers[] = {&kUsbNcm, &kUsbEcm, &kUsbMbim, &kUsbRndis, &kUsbAx88179, &kUsbSmsc95xx, &kUsbLan78xx, &kUsbHso};
constexpr size_t kUsbNetDriverCount = sizeof(kUsbNetDrivers) / sizeof(kUsbNetDrivers[0]);

struct UsbChoice {
    const UsbNetFraming* const* drivers = kUsbNetDrivers;
    size_t count = kUsbNetDriverCount;
    bool first = false;
};

// On the kernel command line "net=usb" puts USB adapters before the PCI NICs, "net=usb-ecm" and the like allow only
// that driver, for adapters that offer several functions.
UsbChoice usb_choice(abi::IoRing& ring) {
    UsbChoice choice;
    const int32_t fd = usr::p9_open(ring, "/proc/cmdline", abi::kOpenRead);
    if (fd < 0) return choice;
    char buf[256]{};
    const int32_t n = usr::p9_read(ring, fd, buf, sizeof(buf) - 1);
    usr::ring_call(ring, usr::make_sqe(abi::OpCode::kClose, static_cast<uint32_t>(fd), 0, 0, 0, 110));
    auto word_is = [](const char* at, const char* word) {
        while (*word && *at == *word) ++at, ++word;
        return !*word && (*at == '\0' || *at == ' ' || *at == '\n');
    };
    for (int32_t i = 0; i + 4 <= n; ++i) {
        if ((i && buf[i - 1] != ' ') || __builtin_memcmp(buf + i, "net=", 4) != 0) continue;
        if (word_is(buf + i + 4, "usb")) choice.first = true;
        for (size_t k = 0; k < kUsbNetDriverCount; ++k) {
            if (word_is(buf + i + 4, kUsbNetDrivers[k]->name)) choice = UsbChoice{&kUsbNetDrivers[k], 1, true};
        }
    }
    return choice;
}

struct Scan {
    abi::IoRing& ring;
    uint32_t pid;
    usr::Vec<NicDev*>& nics;
    uint32_t platform_bdf = 0; // the platform NIC may be listed as a PCI function, too

    bool known(NicBus bus, uint32_t unit) const {
        for (const NicDev* n : nics) if (n->bus == bus && n->unit == unit) return true;
        return false;
    }

    void add(NicDev* n, NicBus bus, uint32_t unit) {
        n->bus = bus;
        n->unit = unit;
        if (!nics.push(n)) release_nic(ring, n);
    }

    void platform() {
        abi::BlkDevInfo net{};
        if (usr::ring_call(ring, usr::make_sqe(abi::OpCode::kDevMap, 0, reinterpret_cast<uintptr_t>(&net), sizeof(net), 2, 100)) != 0 ||
            !net.present) return;
        platform_bdf = net.pci_bdf;
        if (known(NicBus::kPlatform, 0)) return;
        NicDev* n = nullptr;
        if (net.io_port) {
            n = probe_virtio_net_pci(ring, usr::pci_info_of(net));
        } else if (net.mmio_va) {
            n = probe_virtio_net_mmio(ring, static_cast<uintptr_t>(net.mmio_va), usr::pci_info_of(net));
        }
        if (!n) return;
        if (platform_bdf) { // /dev/pci names its driver
            char row[8];
            usr::pci_format_bdf(row, platform_bdf - 1u);
            (void)usr::pci_bind(ring, row, "net-srv", pid);
        }
        add(n, NicBus::kPlatform, 0);
    }

    void onchip() {
        usr::for_each_platform_dev(ring, [&](uint32_t i, const abi::PlatformDevInfo& dev) {
            if (!known(NicBus::kPlatform, i + 1u)) {
                if (NicDev* nic = probe_sun8i_emac(ring, dev)) add(nic, NicBus::kPlatform, i + 1u);
            }
            return true;
        }, abi::kPlatformSun8iEmac);
        usr::for_each_platform_dev(ring, [&](uint32_t i, const abi::PlatformDevInfo& dev) {
            if (!known(NicBus::kPlatform, i + 1u)) {
                if (NicDev* nic = probe_bcmgenet(ring, dev)) add(nic, NicBus::kPlatform, i + 1u);
            }
            return true;
        }, abi::kPlatformBcmGenet);
        usr::for_each_platform_dev(ring, [&](uint32_t i, const abi::PlatformDevInfo& dev) {
            if (!known(NicBus::kPlatform, i + 1u)) {
                if (NicDev* nic = probe_cadence_gem(ring, dev)) add(nic, NicBus::kPlatform, i + 1u);
            }
            return true;
        }, abi::kPlatformCadenceGem);
        // The platform device index includes unrelated devices (MMC, GPU, ...);
        // the GMAC hardware unit is numbered among the GMAC platform devices.
        uint32_t gmac_unit = 0;
        usr::for_each_platform_dev(ring, [&](uint32_t i, const abi::PlatformDevInfo& dev) {
            const uint32_t unit = gmac_unit++;
            if (!known(NicBus::kPlatform, i + 1u)) {
                if (NicDev* nic = probe_starfive_gmac(ring, dev, unit)) add(nic, NicBus::kPlatform, i + 1u);
            }
            return true;
        }, abi::kPlatformStarFiveGmac);
        usr::for_each_platform_dev(ring, [&](uint32_t i, const abi::PlatformDevInfo& dev) {
            if (!known(NicBus::kPlatform, i + 1u)) {
                if (NicDev* nic = probe_brcmfmac_sdio(ring, dev)) add(nic, NicBus::kPlatform, i + 1u);
            }
            return true;
        }, abi::kPlatformBcmSdioWifi);
        usr::for_each_platform_dev(ring, [&](uint32_t i, const abi::PlatformDevInfo& dev) {
            if (!known(NicBus::kPlatform, i + 1u)) {
                if (NicDev* nic = probe_amic_mace(ring, dev)) add(nic, NicBus::kPlatform, i + 1u);
            }
            return true;
        }, abi::kPlatformPdmMace);
        usr::for_each_platform_dev(ring, [&](uint32_t i, const abi::PlatformDevInfo& dev) {
            if (!known(NicBus::kPlatform, i + 1u)) {
                if (NicDev* nic = probe_next_mb8795(ring, dev)) add(nic, NicBus::kPlatform, i + 1u);
            }
            return true;
        }, abi::kPlatformNextEnet);
        usr::for_each_platform_dev(ring, [&](uint32_t i, const abi::PlatformDevInfo& dev) {
            if (!known(NicBus::kPlatform, i + 1u)) {
                if (NicDev* nic = probe_x68k_neptune(ring, dev)) add(nic, NicBus::kPlatform, i + 1u);
            }
            return true;
        }, abi::kPlatformX68kNeptune);
        usr::for_each_platform_dev(ring, [&](uint32_t i, const abi::PlatformDevInfo& dev) {
            if (!known(NicBus::kPlatform, i + 1u)) {
                if (NicDev* nic = probe_intel_82596(ring, dev)) add(nic, NicBus::kPlatform, i + 1u);
            }
            return true;
        }, abi::kPlatformMagicst2Lan);
        usr::for_each_platform_dev(ring, [&](uint32_t i, const abi::PlatformDevInfo& dev) {
            if (!known(NicBus::kPlatform, i + 1u)) {
                if (NicDev* nic = probe_davicom_dm9000(ring, dev)) add(nic, NicBus::kPlatform, i + 1u);
            }
            return true;
        }, abi::kPlatformDavicomDm9000);
    }

    // Drivers that run in a process of their own: /dev/ether0, /dev/ether1, ...
    void isolated() {
        for (uint32_t unit = 0;; ++unit) {
            if (known(NicBus::kIsolated, unit)) continue;
            NicDev* n = probe_ether_ipc(ring, unit);
            if (!n) return;
            add(n, NicBus::kIsolated, unit);
        }
    }

    void pci(const usr::PciRow& row) {
        NicDev* (*probe_fn)(abi::IoRing&, const abi::PciDevInfo&) = nullptr;
        for (const auto& e : kPciNicDrivers) if (e.vendor == row.vendor && e.device == row.device) probe_fn = e.probe;
        bool can_adopt = probe_fn == probe_bnx2_pci ||
                         (probe_fn == probe_tg3_pci &&
                          (row.device == abi::kPciDevBcm5704 || row.device == abi::kPciDevBcm5704S ||
                           row.device == abi::kPciDevBcm5705M));
        if (!probe_fn && intel_wifi_claims(row.vendor, row.device)) probe_fn = probe_intel_wifi_pci;
        if (probe_fn == probe_intel_wifi_pci && (row.device == 0x08B1u || row.device == 0x08B2u || row.device == 0x4238u || row.device == 0x422Bu)) can_adopt = true;
        if (!probe_fn && brcmfmac_pci_claims(row.vendor, row.device)) probe_fn = probe_brcmfmac_pci;
        if (!probe_fn) {
            // Check for generic Yenta PCI-to-CardBus bridge (cls=06:07) hosting a 16-bit PCMCIA Orinoco/Prism2 card.
            constexpr char kCbTag[] = "cls=06:07";
            for (size_t k = 17; k + sizeof(kCbTag) - 1u <= row.len; ++k) {
                if (__builtin_memcmp(row.line + k, kCbTag, sizeof(kCbTag) - 1u) == 0) {
                    probe_fn = probe_orinoco_pcmcia;
                    break;
                }
            }
        }
        if (probe_fn == probe_e1000_pci &&
            (row.device == abi::kPciDevIntel82577LM || row.device == abi::kPciDevIntelI218LM) &&
            usr::pci_driver_is(row.line, row.len, "net-srv")) {
            bind_pci(row, probe_fn, true);
            return;
        }
        // devmgr can assign an adapter before net-srv probes it. Adopt only our own binding.
        const bool assigned = (can_adopt || (probe_fn == probe_intel_wifi_pci && row.device == 0x24FDu)) &&
                              usr::pci_driver_is(row.line, row.len, "net-srv");
        if (!probe_fn || (!assigned && !usr::pci_driver_is(row.line, row.len, "none"))) return;
        bind_pci(row, probe_fn, assigned);
    }

    void bind_pci(const usr::PciRow& row, decltype(PciNicDriverEntry::probe) probe_fn, bool assigned) {
        abi::PciDevInfo pinfo{};
        if (usr::pci_map(ring, row.bdf, &pinfo) != 0 || (pinfo.owner_pid && pinfo.owner_pid != pid)) return;
        if (platform_bdf == row.bdf + 1u) return;
        if ((!assigned || !pinfo.owner_pid) && usr::pci_bind(ring, row.line, "net-srv", pid) < 0) return;
        pinfo.owner_pid = pid;
        if (NicDev* n = probe_fn(ring, pinfo)) add(n, NicBus::kPci, row.bdf);
        else usr::pci_unbind(ring, row.line);
    }
};

bool is_bnx2(const usr::PciRow& r) {
    return r.vendor == abi::kPciVendBroadcom && r.device == abi::kPciDevBcm5709;
}

// Only defer while waiting for files. Never reset a failed device repeatedly.
bool bnx2_ports(Scan& scan, const char* list, bool ready = false) {
    bool pending = false;
    usr::for_each_pci_row(list, [&](const usr::PciRow& r) {
        if (!is_bnx2(r) || scan.known(NicBus::kPci, r.bdf)) return true;
        if (!ready && !bnx2_firmware_ready(scan.ring)) {
            pending = true;
            return false;
        }
        ready = true;
        scan.pci(r);
        return true;
    });
    return pending;
}

UsbChoice g_usb;
uint32_t g_usb_seen = 0, g_usb_generation = 0; // last device looked at, device list it was in

void usb_nics(Scan& scan, uint32_t wait_ms) {
    if (!usb::client_attach(scan.ring, wait_ms)) return;
    const uint32_t now = usb::client_generation();
    if (now == g_usb_generation) return;
    g_usb_generation = now;
    for (abi::UsbDevInfo info; usb::client_next(g_usb_seen, &info);) {
        g_usb_seen = info.id;
        if (scan.known(NicBus::kUsb, info.id)) continue;
        if (NicDev* n = probe_usb_net(scan.ring, info, g_usb.drivers, g_usb.count)) scan.add(n, NicBus::kUsb, info.id);
    }
}

} // namespace

void release_nic(abi::IoRing& ring, NicDev* nic) {
    if (!nic) return;
    if (nic->stop) nic->stop(nic, ring);
    if (nic->bus == NicBus::kPci) {
        char row[8];
        usr::pci_format_bdf(row, nic->unit);
        usr::pci_unbind(ring, row);
    }
    nic_free(nic);
}

void probe_usb_nics(abi::IoRing& ring, usr::Vec<NicDev*>& nics) {
    Scan scan{ring, 0u, nics};
    usb_nics(scan, 0u);
}

bool retry_bnx2(abi::IoRing& ring, uint32_t pid, usr::Vec<NicDev*>& nics) {
    Scan scan{ring, pid, nics};
    usr::Vec<char> list;
    if (!bnx2_firmware_ready(ring)) return true;
    return !usr::read_all(ring, "/dev/pci", list) || bnx2_ports(scan, list.data(), true);
}

bool probe_nics(abi::IoRing& ring, uint32_t pid, usr::Vec<NicDev*>& nics, const char* pci_slot) {
    constexpr uint32_t kServiceMs = 10000;
    usr::init_heap(&ring);
    Scan scan{ring, pid, nics};
    usr::Vec<char> list;
    const bool have_list = usr::read_all(ring, "/dev/pci", list);
    // Firmware-backed adapters can be started individually after mounting root.
    if (pci_slot) {
        if (have_list) usr::for_each_pci_row(list.data(), [&](const usr::PciRow& r) {
            if (__builtin_memcmp(r.line, pci_slot, 7) != 0) return true;
            if (!scan.known(NicBus::kPci, r.bdf)) scan.pci(r);
            return false;
        });
        return false;
    }
    g_usb = usb_choice(ring);
    g_usb_seen = g_usb_generation = 0; // also those given up meanwhile
    if (g_usb.first) usb_nics(scan, kServiceMs);
    scan.platform();
    scan.onchip();
    if (have_list) usr::for_each_pci_row(list.data(), [&](const usr::PciRow& r) {
        if (!is_bnx2(r) && !scan.known(NicBus::kPci, r.bdf)) scan.pci(r);
        return true;
    });
    // Keep existing PCI interface numbering stable even with bundled firmware.
    const bool deferred = have_list && bnx2_ports(scan, list.data());
    scan.isolated();
    if (nics.empty()) {
        if (NicDev* n = probe_ne2k_isa(ring)) scan.add(n, NicBus::kPlatform, 1u);
    }
    usb_nics(scan, nics.empty() && !deferred ? kServiceMs : 0u);
    return deferred;
}

} // namespace net
