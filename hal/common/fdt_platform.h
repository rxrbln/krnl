// Shared architecture-neutral Devicetree platform discovery (ARM, AArch64, RISC-V, MIPS, PPC)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "abi/platform.h"
#include "hal/fdt.h"
#include "hal/hal.h"

namespace hal::fdt {

enum class UartKind : uint8_t {
    kNone = 0,
    kPl011,
    kNs16550,
    kDwApb,
    kBcmAux,
    kAppleS5l,
};

struct DiscoveredUart {
    uint64_t base = 0;
    uint64_t size = 0;
    uint32_t irq = 0;
    uint32_t reg_shift = 0;
    uint32_t reg_io_width = 1;
    uint32_t clock_hz = 0;
    UartKind kind = UartKind::kNone;
};

struct DiscoveredSimpleFb {
    uint64_t base = 0;
    uint64_t size = 0;
    uint32_t width = 0;
    uint32_t height = 0;
    uint32_t stride = 0;
    uint32_t bpp = 0;
    bool found = false;
};

enum class IntcKind : uint8_t {
    kNone = 0,
    kGicV2,
    kGicV3,
    kPlic,
    kC900Plic,
    kMpic,
    kAppleAic,
    kAppleAic2,
    kAppleAic3,
};

struct DiscoveredIntc {
    IntcKind kind = IntcKind::kNone;
    uint64_t base0 = 0;
    uint64_t size0 = 0;
    uint64_t base1 = 0;
    uint64_t size1 = 0;
    uint32_t irq_count = 0;
    uint32_t redist_regions = 1;
    bool found = false;
};

struct DiscoveredEcam {
    uint64_t base = 0;
    uint64_t size = 0;
    uint32_t buses = 0;
    uint64_t io_cpu = 0;
    uint64_t io_bus = 0;
    uint64_t io_size = 0;
    uint64_t mem_cpu = 0;
    uint64_t mem_bus = 0;
    uint64_t mem_size = 0;
    bool found = false;
};

// Walk all /memory nodes and emit usable RAM ranges above `reserved_end`.
template <typename OnRegion>
inline bool discover_memory(const FdtView& fdt, uint64_t reserved_end, OnRegion&& on_region) {
    bool found = false;
    fdt.walk([&](const Node& n) {
        if (!n.is_okay()) return;
        if (!((n.device_type && detail::str_eq(n.device_type, "memory")) ||
              (n.depth == 1 && detail::str_starts_with(n.name, "memory")))) {
            return;
        }
        for (size_t i = 0; i < n.reg_count(); ++i) {
            uint64_t base = 0, size = 0;
            if (!n.get_reg_phys(i, base, size) || size == 0) continue;
            if (size > ~uint64_t{0} - base) size = ~uint64_t{0} - base;
            const uint64_t end = base + size;
            if (end > reserved_end) {
                const uint64_t usable_base = base < reserved_end ? reserved_end : base;
                on_region(usable_base, end - usable_base);
                found = true;
            }
        }
    });
    return found;
}

// Open Firmware: the "available" ranges of each /memory node (IEEE 1275 3.7.6), its reg without one.
template <typename OnRegion>
inline bool discover_available_memory(const FdtView& fdt, OnRegion&& on_region) {
    bool found = false;
    fdt.walk([&](const Node& n) {
        if (!n.is_okay() || !n.device_type || !detail::str_eq(n.device_type, "memory")) return;
        uint32_t len = 0;
        const uint8_t* avail = n.prop("available", &len);
        const uint32_t ac = n.parent_addr_cells, sc = n.parent_size_cells;
        if (!avail || ac == 0 || ac > 2 || sc == 0 || sc > 2) {
            for (size_t i = 0; i < n.reg_count(); ++i) {
                uint64_t base = 0, size = 0;
                if (n.get_reg_phys(i, base, size) && size) on_region(base, size), found = true;
            }
            return;
        }
        for (const uint8_t* p = avail; p + (ac + sc) * 4u <= avail + len; p += (ac + sc) * 4u) {
            const uint64_t size = detail::read_cells(p + ac * 4u, sc);
            if (size) on_region(n.translate_addr(detail::read_cells(p, ac)), size), found = true;
        }
    });
    return found;
}

inline UartKind classify_uart(const Node& n) {
    if (n.has_compatible("arm,pl011") || n.has_compatible("arm,primecell")) {
        if (n.has_compatible("arm,pl011")) return UartKind::kPl011;
    }
    if (n.has_compatible("brcm,bcm2835-aux-uart")) return UartKind::kBcmAux;
    if (n.has_compatible("snps,dw-apb-uart") || n.has_compatible("allwinner,sun20i-d1-uart")) {
        return UartKind::kDwApb;
    }
    if (n.has_compatible("ns16550a") || n.has_compatible("ns16550") || n.has_compatible("ns16550d")) {
        return UartKind::kNs16550;
    }
    if (n.has_compatible("apple,s5l-uart")) {
        return UartKind::kAppleS5l;
    }
    return UartKind::kNone;
}

inline bool discover_stdout_uart(const FdtView& fdt, DiscoveredUart& out) {
    out = DiscoveredUart{};
    const char* path = nullptr;
    size_t path_len = 0;
    const bool have_path = fdt.stdout_path(path, path_len);

    bool matched_stdout = false;
    fdt.walk([&](const Node& n) {
        if (matched_stdout || !n.is_okay()) return;
        const UartKind k = classify_uart(n);
        if (k == UartKind::kNone) return;

        const bool is_stdout = have_path && n.path_is(path, path_len);
        if (!is_stdout && out.kind != UartKind::kNone) return;

        uint64_t base = 0, size = 0;
        if (!n.get_reg_phys(0, base, size) || !base) return;
        uint32_t irq = 0;
        (void)n.first_irq(irq);

        out.base = base;
        out.size = size ? size : 0x1000u;
        out.irq = irq;
        out.reg_shift = n.prop_u32("reg-shift", (k == UartKind::kDwApb) ? 2u : 0u);
        out.reg_io_width = n.prop_u32("reg-io-width", (k == UartKind::kDwApb) ? 4u : 1u);
        out.clock_hz = n.prop_u32("clock-frequency", 0u);
        out.kind = k;
        if (is_stdout) matched_stdout = true;
    });
    return out.kind != UartKind::kNone;
}

inline bool discover_simple_fb(const FdtView& fdt, DiscoveredSimpleFb& out) {
    out = DiscoveredSimpleFb{};
    fdt.walk([&](const Node& n) {
        if (out.found || !n.is_okay() || !n.has_compatible("simple-framebuffer")) return;
        uint64_t base = 0, size = 0;
        if (!n.get_reg_phys(0, base, size) || !base) return;
        const uint32_t w = n.prop_u32("width", 0u);
        const uint32_t h = n.prop_u32("height", 0u);
        const uint32_t stride = n.prop_u32("stride", 0u);
        const char* fmt = n.prop_str("format");
        if (!w || !h) return;

        uint32_t bpp = 32u;
        if (fmt && (detail::str_eq(fmt, "r5g6b5") || detail::str_eq(fmt, "a1r5g5b5"))) {
            bpp = 16u;
        }
        const uint32_t eff_stride = stride ? stride : (w * (bpp / 8u));
        const uint64_t min_bytes = static_cast<uint64_t>(eff_stride) * h;

        out.base = base;
        out.size = size >= min_bytes ? size : min_bytes;
        out.width = w;
        out.height = h;
        out.stride = eff_stride;
        out.bpp = bpp;
        out.found = true;
    });
    return out.found;
}

inline bool discover_intc(const FdtView& fdt, DiscoveredIntc& out) {
    out = DiscoveredIntc{};
    fdt.walk([&](const Node& n) {
        if (out.found || !n.is_okay()) return;
        IntcKind kind = IntcKind::kNone;
        if (n.has_compatible("arm,gic-v3")) {
            kind = IntcKind::kGicV3;
        } else if (n.has_compatible("arm,gic-400") || n.has_compatible("arm,cortex-a15-gic") ||
                   n.has_compatible("arm,cortex-a9-gic")) {
            kind = IntcKind::kGicV2;
        } else if (n.has_compatible("thead,c900-plic")) {
            kind = IntcKind::kC900Plic;
        } else if (n.has_compatible("sifive,plic-1.0.0") || n.has_compatible("riscv,plic0")) {
            kind = IntcKind::kPlic;
        } else if (n.has_compatible("fsl,mpic") || n.has_compatible("chrp,open-pic")) {
            kind = IntcKind::kMpic;
        } else if (n.has_compatible("apple,aic3")) {
            kind = IntcKind::kAppleAic3;
        } else if (n.has_compatible("apple,aic2")) {
            kind = IntcKind::kAppleAic2;
        } else if (n.has_compatible("apple,aic")) {
            kind = IntcKind::kAppleAic;
        } else {
            return;
        }

        uint64_t b0 = 0, s0 = 0, b1 = 0, s1 = 0;
        if (!n.get_reg_phys(0, b0, s0) || !b0) return;
        (void)n.get_reg_phys(1, b1, s1);

        out.kind = kind;
        out.base0 = b0;
        out.size0 = s0;
        out.base1 = b1;
        out.size1 = s1;
        out.irq_count = n.irq_count;
        out.redist_regions = n.redist_regions;
        out.found = true;
    });
    return out.found;
}

// Windows of a PCI host from its 3-cell `ranges` (phys.hi space code in bits [25:24]: 1=I/O, 2=MEM32, 3=MEM64): the first onto
// I/O space and the largest onto memory, 32-bit memory only with `mem32`
inline void discover_pci_ranges(const Node& n, DiscoveredEcam& out, bool mem32 = false) {
    if (!n.has_ranges || !n.ranges_data || n.addr_cells != 3u) return;
    const uint32_t stride = (n.addr_cells + n.parent_addr_cells + n.size_cells) * 4u;
    const size_t count = stride ? static_cast<size_t>(n.ranges_len / stride) : 0u;
    for (size_t i = 0; i < count; ++i) {
        const uint8_t* p = n.ranges_data + i * stride;
        const uint32_t space = (abi::rd_be32(p) >> 24) & 0x3u;
        uint64_t child = 0, par = 0, sz = 0;
        if (!n.get_range(i, child, par, sz) || !sz) continue;
        const uint64_t cpu_addr = n.translate_addr(par);
        if (space == 1u && !out.io_size) {
            out.io_bus = child;
            out.io_cpu = cpu_addr;
            out.io_size = sz;
        } else if ((space == 2u || (space == 3u && !mem32)) && sz > out.mem_size) {
            out.mem_bus = child;
            out.mem_cpu = cpu_addr;
            out.mem_size = sz;
        }
    }
}

inline bool discover_ecam(const FdtView& fdt, DiscoveredEcam& out) {
    out = DiscoveredEcam{};
    fdt.walk([&](const Node& n) {
        if (out.found || !n.is_okay() ||
            !(n.has_compatible("pci-host-ecam-generic") || n.has_compatible("apple,pcie") ||
              n.has_compatible("apple,t8122-pcie") || n.has_compatible("apple,t8132-pcie") ||
              n.has_compatible("apple,t8142-pcie"))) {
            return;
        }
        uint64_t base = 0, size = 0;
        if (!n.get_reg_phys(0, base, size) || !base || !size) return;
        out.base = base;
        out.size = size;
        out.buses = (size >> 20) < 256u ? static_cast<uint32_t>(size >> 20) : 256u;

        discover_pci_ranges(n, out);
        out.found = true;
    });
    return out.found;
}

// Memory that a generic host bridge gives to PCI, for HalOps::pci_host_window: ranges whose addresses are the same on both sides
inline bool pci_memory_range(const FdtView& fdt, uint32_t index, hal::PciHostWindow* out) {
    bool found = false;
    fdt.walk([&](const Node& n) {
        if (found || !n.is_okay() || !n.has_compatible("pci-host-ecam-generic") || n.addr_cells != 3u) return;
        const uint32_t stride = (n.addr_cells + n.parent_addr_cells + n.size_cells) * 4u;
        uint64_t bus = 0, parent = 0, size = 0;
        for (size_t i = 0; !found && n.get_range(i, bus, parent, size); ++i) {
            const uint32_t space = abi::rd_be32(n.ranges_data + i * stride) >> 24 & 3u;
            if (space < 2u || !size || n.translate_addr(parent) != bus || bus + size - 1u > ~uintptr_t{0}) continue;
            if (index--) continue;
            *out = {.base = bus, .limit = bus + size - 1u, .raw = {}, .enabled = true};
            found = true;
        }
    });
    return found;
}

struct CompatMap {
    const char* compatible;
    uint32_t kind;
};

inline constexpr CompatMap kPlatformCompatTable[] = {
    // USB Host Controllers
    {"allwinner,sun50i-a64-ohci",     abi::kPlatformOhci},
    {"allwinner,sun20i-d1-ohci",      abi::kPlatformOhci},
    {"allwinner,sun4i-a10-ohci",      abi::kPlatformOhci},
    {"generic-ohci",                  abi::kPlatformOhci},
    {"allwinner,sun50i-a64-ehci",     abi::kPlatformEhci},
    {"allwinner,sun20i-d1-ehci",      abi::kPlatformEhci},
    {"allwinner,sun4i-a10-ehci",      abi::kPlatformEhci},
    {"generic-ehci",                  abi::kPlatformEhci},
    {"rockchip,rk3326-usb",           abi::kPlatformDwc2},
    {"rockchip,rk3066-usb",           abi::kPlatformDwc2},
    {"brcm,bcm2708-usb",              abi::kPlatformDwc2}, // device trees of the firmware
    {"brcm,bcm2835-usb",              abi::kPlatformDwc2},
    {"snps,dwc2",                     abi::kPlatformDwc2},

    // MMC / SDHCI / DW-MMC
    {"allwinner,sun50i-a64-mmc",      abi::kPlatformSunxiMmc},
    {"allwinner,sun20i-d1-mmc",       abi::kPlatformSunxiMmc},
    {"allwinner,sun5i-a13-mmc",       abi::kPlatformSunxiMmc},
    {"brcm,bcm2711-emmc2",            abi::kPlatformSdhci},
    {"brcm,bcm2835-sdhci",            abi::kPlatformSdhci},
    {"brcm,bcm2712-sdhci",            abi::kPlatformSdhci},
    {"brcm,bcm2835-sdhost",           abi::kPlatformBcmSdhost},
    {"arasan,sdhci-8.9a",             abi::kPlatformSdhci},
    {"fsl,esdhc",                     abi::kPlatformSdhci},
    {"rockchip,px30-dw-mshc",         abi::kPlatformDwMmc},
    {"rockchip,rk3288-dw-mshc",       abi::kPlatformDwMmc},
    {"snps,dw-mshc",                  abi::kPlatformDwMmc},

    // Network (Ethernet / SDIO Wi-Fi)
    {"allwinner,sun50i-a64-emac",     abi::kPlatformSun8iEmac},
    {"allwinner,sun20i-d1-emac",      abi::kPlatformSun8iEmac},
    {"allwinner,sun8i-h3-emac",       abi::kPlatformSun8iEmac},
    {"brcm,bcm2711-genet-v5",         abi::kPlatformBcmGenet},
    {"raspberrypi,rp1-gem",           abi::kPlatformCadenceGem},
    {"cdns,macb",                     abi::kPlatformCadenceGem},

    // Display & 3D GPU
    {"brcm,bcm2835-mbox",             abi::kPlatformBcmVc4Disp},
    {"allwinner,sun20i-d1-display-engine", abi::kPlatformSunxiDe2},
    {"allwinner,sun20i-d1-de2",       abi::kPlatformSunxiDe2},
    {"allwinner,sun20i-d1-de2-mixer-0", abi::kPlatformSunxiDe2},
    {"allwinner,sun8i-h3-de2",        abi::kPlatformSunxiDe2},
    {"allwinner,sun50i-a64-de2",      abi::kPlatformSunxiDe2},
    {"rockchip,rk3326-vop-big",       abi::kPlatformRkVop},
    {"rockchip,px30-vop-big",         abi::kPlatformRkVop},
    {"rockchip,rk3588-vop",           abi::kPlatformRkVop},
    {"rockchip,rk3588-vop2",          abi::kPlatformRkVop},
    {"rockchip,rk3568-vop",           abi::kPlatformRkVop},
    {"rockchip,rk3566-vop",           abi::kPlatformRkVop},
    {"allwinner,sun50i-a64-mali",     abi::kPlatformMali400},
    {"arm,mali-400",                  abi::kPlatformMali400},
    {"rockchip,rk3399-mali",          abi::kPlatformMaliMidgard},
    {"arm,mali-t860",                 abi::kPlatformMaliMidgard},
    {"arm,mali-t760",                 abi::kPlatformMaliMidgard},
    {"arm,mali-t628",                 abi::kPlatformMaliMidgard},
    {"arm,mali-midgard",              abi::kPlatformMaliMidgard},
    {"rockchip,px30-mali",            abi::kPlatformMaliBifrost},
    {"arm,mali-bifrost",              abi::kPlatformMaliBifrost},
    {"rockchip,rk3588-mali",          abi::kPlatformMaliValhall},
    {"arm,mali-valhall-csf",          abi::kPlatformMaliValhall},

    // Audio, Input, I2C, SPI, Thermal
    {"allwinner,sun50i-a64-codec-i2s",    abi::kPlatformA64AudioDai},
    {"allwinner,sun50i-a64-codec-analog", abi::kPlatformA64AudioAnalog},
    {"allwinner,sun50i-a64-codec",        abi::kPlatformA64AudioDigital},
    {"allwinner,sun50i-a64-dma",          abi::kPlatformA64AudioDma},
    {"brcm,bcm2711-i2c",              abi::kPlatformBcmI2c},
    {"brcm,bcm2835-i2c",              abi::kPlatformBcmI2c},
    {"brcm,bcm2835-spi",              abi::kPlatformBcmSpi},
    {"allwinner,sun20i-d1-i2c",       abi::kPlatformSunxiTwi},
    {"allwinner,sun6i-a31-i2c",       abi::kPlatformSunxiTwi},
    {"marvell,mv64xxx-i2c",           abi::kPlatformSunxiTwi},
    {"rockchip,px30-i2s-tdm",         abi::kPlatformRk817Audio},
    {"rockchip,rk3066-i2s",           abi::kPlatformRk817Audio},
    {"rockchip,rk3399-saradc",        abi::kPlatformRkGamepad},
    {"rockchip,rk3066-saradc",        abi::kPlatformRkGamepad},
    {"SUNW,esp",                      abi::kPlatformEspScsi},
    {"sunw,esp",                      abi::kPlatformEspScsi},

    // Apple Silicon (M1 / M2 / M3 / M4 / M5)
    {"apple,t8142-nvme-ans2",         abi::kPlatformAppleAns},
    {"apple,t8132-nvme-ans2",         abi::kPlatformAppleAns},
    {"apple,t8122-nvme-ans2",         abi::kPlatformAppleAns},
    {"apple,nvme-ans2",               abi::kPlatformAppleAns},
    {"apple,t8142-sart",              abi::kPlatformAppleSart},
    {"apple,t8132-sart",              abi::kPlatformAppleSart},
    {"apple,t8122-sart",              abi::kPlatformAppleSart},
    {"apple,t8112-sart",              abi::kPlatformAppleSart},
    {"apple,t6000-sart",              abi::kPlatformAppleSart},
    {"apple,asc-mailbox-v4",          abi::kPlatformAppleMbox},
    {"apple,m3-mailbox-v2",           abi::kPlatformAppleMbox},
    {"apple,t8142-smc",               abi::kPlatformAppleSmc},
    {"apple,t8132-smc",               abi::kPlatformAppleSmc},
    {"apple,t8122-smc",               abi::kPlatformAppleSmc},
    {"apple,smc",                     abi::kPlatformAppleSmc},
    {"apple,t8142-i2c",               abi::kPlatformAppleI2c},
    {"apple,t8132-i2c",               abi::kPlatformAppleI2c},
    {"apple,t8122-i2c",               abi::kPlatformAppleI2c},
    {"apple,t8103-i2c",               abi::kPlatformAppleI2c},
    {"apple,i2c",                     abi::kPlatformAppleI2c},
    {"apple,t8142-spi",               abi::kPlatformAppleSpi},
    {"apple,t8132-spi",               abi::kPlatformAppleSpi},
    {"apple,t8122-spi",               abi::kPlatformAppleSpi},
    {"apple,t8103-spi",               abi::kPlatformAppleSpi},
    {"apple,spi",                     abi::kPlatformAppleSpi},
    {"apple,t8142-dwc3",              abi::kPlatformAppleDwc3},
    {"apple,t8132-dwc3",              abi::kPlatformAppleDwc3},
    {"apple,t8122-dwc3",              abi::kPlatformAppleDwc3},
    {"apple,t8103-dwc3",              abi::kPlatformAppleDwc3},
    {"snps,dwc3",                     abi::kPlatformAppleDwc3},
    {"apple,t8142-atcphy",            abi::kPlatformAppleAtcPhy},
    {"apple,t8132-atcphy",            abi::kPlatformAppleAtcPhy},
    {"apple,t8122-atcphy",            abi::kPlatformAppleAtcPhy},
    {"apple,t8112-atcphy",            abi::kPlatformAppleAtcPhy},
    {"apple,t8103-atcphy",            abi::kPlatformAppleAtcPhy},
    {"apple,t8142-mca",               abi::kPlatformAppleMca},
    {"apple,t8132-mca",               abi::kPlatformAppleMca},
    {"apple,t8122-mca",               abi::kPlatformAppleMca},
    {"apple,t8103-mca",               abi::kPlatformAppleMca},
    {"apple,mca",                     abi::kPlatformAppleMca},
    {"apple,t8142-admac",             abi::kPlatformAppleAdmac},
    {"apple,t8132-admac",             abi::kPlatformAppleAdmac},
    {"apple,t8122-admac",             abi::kPlatformAppleAdmac},
    {"apple,t8103-admac",             abi::kPlatformAppleAdmac},
    {"apple,admac",                   abi::kPlatformAppleAdmac},
    {"apple,t8142-dcp",               abi::kPlatformAppleDcp},
    {"apple,t8132-dcp",               abi::kPlatformAppleDcp},
    {"apple,t8122-dcp",               abi::kPlatformAppleDcp},
    {"apple,dcp",                     abi::kPlatformAppleDcp},
    {"apple,t8142-dcpext",            abi::kPlatformAppleDcpExt},
    {"apple,t8132-dcpext",            abi::kPlatformAppleDcpExt},
    {"apple,t8122-dcpext",            abi::kPlatformAppleDcpExt},
    {"apple,dcpext",                  abi::kPlatformAppleDcpExt},
    {"apple,agx-t8103",               abi::kPlatformAppleAgx},
    {"apple,agx-t6000",               abi::kPlatformAppleAgx},
    {"apple,agx-t6001",               abi::kPlatformAppleAgx},
    {"apple,agx-t6002",               abi::kPlatformAppleAgx},
    {"apple,agx-t8112",               abi::kPlatformAppleAgx},
    {"apple,agx-t6020",               abi::kPlatformAppleAgx},
    {"apple,agx-t6021",               abi::kPlatformAppleAgx},
    {"apple,agx-t6022",               abi::kPlatformAppleAgx},
    {"apple,agx-t8122",               abi::kPlatformAppleAgx},
    {"apple,agx-t6030",               abi::kPlatformAppleAgx},
    {"apple,agx-t6031",               abi::kPlatformAppleAgx},
    {"apple,agx-t6034",               abi::kPlatformAppleAgx},
    {"apple,agx-t8132",               abi::kPlatformAppleAgx},
    {"apple,agx-t6040",               abi::kPlatformAppleAgx},
    {"apple,agx-t6041",               abi::kPlatformAppleAgx},
    {"apple,agx-t8142",               abi::kPlatformAppleAgx},
    {"apple,agx-t6050",               abi::kPlatformAppleAgx},
    {"apple,agx-t6051",               abi::kPlatformAppleAgx},
    {"apple,t8142-dart",              abi::kPlatformAppleDart},
    {"apple,t8132-dart",              abi::kPlatformAppleDart},
    {"apple,t8122-dart",              abi::kPlatformAppleDart},
    {"apple,t8110-dart",              abi::kPlatformAppleDart},
    {"apple,t6000-dart",              abi::kPlatformAppleDart},
    {"apple,t8103-dart",              abi::kPlatformAppleDart},
    {"apple,t8142-pmgr",              abi::kPlatformApplePmgr},
    {"apple,t8132-pmgr",              abi::kPlatformApplePmgr},
    {"apple,t8122-pmgr",              abi::kPlatformApplePmgr},
    {"apple,pmgr",                    abi::kPlatformApplePmgr},
    {"apple,t8142-dockchannel",       abi::kPlatformAppleDockChannel},
    {"apple,t8132-dockchannel",       abi::kPlatformAppleDockChannel},
    {"apple,t8122-dockchannel",       abi::kPlatformAppleDockChannel},
    {"apple,t8112-dockchannel",       abi::kPlatformAppleDockChannel},
    {"apple,dockchannel",             abi::kPlatformAppleDockChannel},
    {"apple,t8142-cluster-cpufreq",   abi::kPlatformAppleCpufreq},
    {"apple,t8132-cluster-cpufreq",   abi::kPlatformAppleCpufreq},
    {"apple,t8122-cluster-cpufreq",   abi::kPlatformAppleCpufreq},
    {"apple,t8112-cluster-cpufreq",   abi::kPlatformAppleCpufreq},
    {"apple,t8103-cluster-cpufreq",   abi::kPlatformAppleCpufreq},
    {"apple,cluster-cpufreq",         abi::kPlatformAppleCpufreq},
    {"apple,t8142-aop",               abi::kPlatformAppleAop},
    {"apple,t8132-aop",               abi::kPlatformAppleAop},
    {"apple,t8122-aop",               abi::kPlatformAppleAop},
    {"apple,t8112-aop",               abi::kPlatformAppleAop},
    {"apple,t8103-aop",               abi::kPlatformAppleAop},
    {"apple,aop",                     abi::kPlatformAppleAop},
    {"apple,t8142-pmp",               abi::kPlatformApplePmp},
    {"apple,t8132-pmp",               abi::kPlatformApplePmp},
    {"apple,t8122-pmp",               abi::kPlatformApplePmp},
    {"apple,pmp",                     abi::kPlatformApplePmp},
    {"krnl,bus-nand",                 abi::kPlatformBusNand},
};

// Match in Devicetree `compatible` list order (most-specific first), optionally returning the matched string.
inline uint32_t match_platform_kind(const Node& n, const char** matched_compat = nullptr) {
    uint32_t kind = 0u;
    const char* hit = nullptr;
    n.for_each_compatible([&](const char* c) {
        if (kind != 0u) return;
        for (const auto& entry : kPlatformCompatTable) {
            if (detail::str_eq(c, entry.compatible)) {
                kind = entry.kind;
                hit = c;
                return;
            }
        }
    });
    if (matched_compat) *matched_compat = hit;
    return kind;
}

inline void copy_compat_str(char dst[32], const char* src) {
    size_t i = 0;
    if (src) {
        while (i + 1u < 32u && src[i] != '\0') {
            dst[i] = src[i];
            ++i;
        }
    }
    dst[i] = '\0';
}

// Supported devices that found their table full: the HAL reports them at boot
inline size_t g_platform_dropped = 0;

// Discover all supported platform devices from DTB, translating bus addresses via `ranges`,
// applying optional `accept_fn(const Node&, hal::PlatformDevice&) -> bool`, and deduplicating by (kind, phys).
template <typename AcceptFn>
inline size_t discover_platform_devices(const FdtView& fdt, hal::PlatformDevice* out, size_t max_devs,
                                        size_t& count, AcceptFn&& accept_fn) {
    if (!out || max_devs == 0) return 0;
    size_t added = 0;
    uint64_t ram = 0;
    (void)find_memory_base(fdt, ram);
    fdt.walk([&](const Node& n) {
        if (!n.is_okay()) return;
        const char* matched = nullptr;
        const uint32_t kind = match_platform_kind(n, &matched);
        if (kind == 0u) return;

        uint64_t base = 0, size = 0;
        if (!n.get_reg_phys(0, base, size) || !base) return;
        if (size == 0) size = 0x1000u;

        uint32_t irq = 0;
        (void)n.first_irq(irq);

        hal::PlatformDevice dev{};
        dev.phys = static_cast<hal::PhysAddr>(base);
        dev.size = static_cast<uint32_t>(size > 0xFFFFFFFFu ? 0xFFFFFFFFu : size);
        dev.irq = irq;
        dev.kind = kind;
        (void)n.copy_mac_address(dev.mac);
        const uint32_t hz = n.prop_u32("clock-frequency", 0u);
        dev.clock_khz = hz / 1000u;
        copy_compat_str(dev.compat, matched);
        dev.fdt_node = n.offset + 1u;
        dev.dma_offset = n.translate_dma_addr(ram) - ram;

        if (!accept_fn(n, dev)) return;

        // Deduplicate by (kind, phys) after accept_fn (which may normalize base/size).
        for (size_t i = 0; i < count; ++i) {
            if (out[i].kind == dev.kind && out[i].phys == dev.phys) return;
        }
        if (count >= max_devs) {
            ++g_platform_dropped;
            return;
        }
        out[count++] = dev;
        ++added;
    });
    return added;
}

inline size_t discover_platform_devices(const FdtView& fdt, hal::PlatformDevice* out, size_t max_devs, size_t& count) {
    return discover_platform_devices(fdt, out, max_devs, count,
                                     [](const Node&, hal::PlatformDevice&) { return true; });
}

} // namespace hal::fdt
