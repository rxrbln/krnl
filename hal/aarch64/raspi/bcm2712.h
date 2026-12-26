// PCI Express of the BCM2712, its message interrupts, and the RP1 I/O chip behind it, on the Raspberry Pi 5
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stddef.h>
#include <stdint.h>

// `Io` has the registers by physical address: rd(pa), wr(pa, value), and wait_us(us).
namespace raspi::bcm2712 {

constexpr uint64_t kPcieExternal = 0x1000110000u, kPcieRp1 = 0x1000120000u; // Linux bcm2712.dtsi: pcie1, pcie2
constexpr uint64_t kRescal = 0x1000119500u, kResets = 0x1001504318u;        // pcie_rescal, bcm_reset
constexpr uint64_t kMip0 = 0x1000130000u, kMip1 = 0x1000131000u;
constexpr uint64_t kMsiTarget = 0xFFFFFFF000u;                              // of both, as the bus sees it
constexpr uint64_t kInboundSize = 64ull << 30;

// Calibration of the PHYs, once before the first link. Linux drivers/reset/reset-brcmstb-rescal.c:27
template <class Io>
bool rescal(const Io& io) {
    io.wr(kRescal, io.rd(kRescal) | 1u);
    if (!(io.rd(kRescal) & 1u)) return false;
    bool done = false;
    for (uint32_t i = 0; i < 10u && !(done = io.rd(kRescal + 8u) & 1u); ++i) io.wait_us(100);
    io.wr(kRescal, io.rd(kRescal) & ~1u);
    return done;
}

// Linux drivers/reset/reset-brcmstb.c:32
template <class Io>
void bridge_reset(const Io& io, uint32_t id, bool on) {
    io.wr(kResets + id / 32u * 0x18u + (on ? 0u : 4u), 1u << id % 32u);
    io.wait_us(100);
}

// Registers: Linux drivers/pci/controller/pcie-brcmstb.c, the variant pcie_offsets_bcm7712
template <class Io>
struct Pcie {
    Io io{};
    uint64_t base = 0;
    bool link_up = false;

    enum : uint32_t {
        kVendorReg1 = 0x188, kClassCode = 0x43C, kLinkCap = 0x4DC, kMdioAddr = 0x1100, kMdioWrite = 0x1104, kPhyCtl1 = 0x1804,
        kPhyCtl15 = 0x184C, kLinkCtl2 = 0xDC, kMiscCtrl = 0x4008, kOutLo = 0x400C, kOutHi = 0x4010, kBar1 = 0x402C, kBar4 = 0x40D4, kPcieCtrl = 0x4064,
        kStatus = 0x4068, kOutBaseLimit = 0x4070, kOutBaseHi = 0x4080, kOutLimitHi = 0x4084, kRemap1 = 0x40AC, kRemap4 = 0x410C,
        kHardDebug = 0x4304, kCfgData = 0x8000, kCfgIndex = 0x9000,
        kPerstN = 1u << 2, kPhyUp = 1u << 4, kDataUp = 1u << 5, kRootPort = 1u << 7, kSerdesOff = 1u << 27, kL1ss = 1u << 21, kClkreqDebug = 1u << 1,
    };

    uint32_t rd(uint32_t off) const { return io.rd(base + off); }
    void wr(uint32_t off, uint32_t v) const { io.wr(base + off, v); }
    void field(uint32_t off, uint32_t mask, uint32_t v) const { wr(off, (rd(off) & ~mask) | (v & mask)); }

    // Memory at `cpu` for bus masters that address `bus`; a power of two from 64 KiB on, or 4 to 32 KiB
    void inbound(uint32_t n, uint64_t bus, uint64_t cpu, uint64_t size) const {
        const uint32_t log2 = 63u - static_cast<uint32_t>(__builtin_clzll(size));
        const uint32_t code = log2 < 16u ? log2 - 12u + 0x1Cu : log2 - 15u;
        const uint32_t bar = n < 4u ? kBar1 + (n - 1u) * 8u : kBar4 + (n - 4u) * 8u;
        const uint32_t remap = n < 4u ? kRemap1 + (n - 1u) * 8u : kRemap4 + (n - 4u) * 8u;
        wr(bar, (static_cast<uint32_t>(bus) & ~0x1Fu) | code);
        wr(bar + 4u, static_cast<uint32_t>(bus >> 32));
        wr(remap, (static_cast<uint32_t>(cpu) & ~0xFFFu) | 1u);
        wr(remap + 4u, static_cast<uint32_t>(cpu >> 32));
    }

    void outbound(uint32_t n, uint64_t cpu, uint64_t bus, uint64_t size) const {
        const uint64_t first = cpu >> 20, last = (cpu + size - 1u) >> 20;
        wr(kOutLo + n * 8u, static_cast<uint32_t>(bus));
        wr(kOutHi + n * 8u, static_cast<uint32_t>(bus >> 32));
        wr(kOutBaseLimit + n * 4u, static_cast<uint32_t>((last & 0xFFFu) << 20 | (first & 0xFFFu) << 4));
        wr(kOutBaseHi + n * 8u, static_cast<uint32_t>(first >> 12));
        wr(kOutLimitHi + n * 8u, static_cast<uint32_t>(last >> 12));
    }

    bool mdio(uint32_t reg, uint32_t value) const {
        wr(kMdioAddr, reg);
        (void)rd(kMdioAddr);
        wr(kMdioWrite, 1u << 31 | value);
        for (uint32_t i = 0; i < 10u; ++i) {
            if (!(rd(kMdioWrite) & 1u << 31)) return true;
            io.wait_us(10);
        }
        return false;
    }

    // Up to the point where the caller sets its windows
    bool reset(uint64_t registers, uint32_t reset_id, uint32_t lanes, uint32_t generation) {
        base = registers;
        link_up = false;
        bridge_reset(io, reset_id, true);
        bridge_reset(io, reset_id, false);
        field(kHardDebug, kSerdesOff, 0);
        io.wait_us(100);
        if (!(rd(kStatus) & kRootPort)) return false;
        // Access to the system bus, errors as all ones, bursts of 512 bytes, completions by payload size and in 64 bytes
        field(kMiscCtrl, 0x303480u, 0x203480u);
        if ((rd(kLinkCap) >> 4 & 0x1Fu) != lanes) {
            field(kLinkCap, 0x1F0u, lanes << 4);
            field(kPhyCtl1, 8u, 8u); // unused lanes off
        }
        field(kLinkCap, 0xFu, generation);
        field(kLinkCtl2, 0xFu, generation);
        field(kClassCode, 0xFFFFFFu, 0x060400u);
        field(kVendorReg1, 0xCu, 0); // little endian
        // The PHY takes the crystal of 54 MHz. Linux brcm_pcie_post_setup_bcm2712()
        constexpr uint16_t kPhy[][2] = {{0x1F, 0x1600}, {0x16, 0x50B9}, {0x17, 0xBDA1}, {0x18, 0x0094}, {0x19, 0x97B4}, {0x1B, 0x5030}, {0x1C, 0x5030}, {0x1E, 0x0007}};
        for (const auto& [reg, value] : kPhy)
            if (!mdio(reg, value)) return false;
        io.wait_us(100);
        field(kPhyCtl15, 0xFFu, 0x12u);
        return true;
    }

    bool start_link(uint64_t window_bus, uint32_t window_size) {
        field(kPcieCtrl, kPerstN, kPerstN);
        io.wait_us(100000);
        constexpr uint32_t kUp = kPhyUp | kDataUp;
        for (uint32_t i = 0; i < 20u && (rd(kStatus) & kUp) != kUp; ++i) io.wait_us(5000);
        if ((rd(kStatus) & kUp) != kUp) return false;
        field(kHardDebug, kL1ss | kClkreqDebug, kL1ss);
        link_up = true;
        const uint32_t first = static_cast<uint32_t>(window_bus) >> 16 & 0xFFF0u, last = static_cast<uint32_t>(window_bus + window_size - 1u) >> 16 & 0xFFF0u;
        wr(0x18, 0x00010100u);           // bus 1 is behind this bridge
        wr(0x20, last << 16 | first);
        wr(0x24, 0x0000FFF0u);           // no prefetchable window
        wr(0x04, (rd(0x04) & 0xFFFFu) | 6u);
        return true;
    }

    uint32_t cfg_read32(uint32_t bus, uint32_t slot, uint32_t func, uint32_t offset) const {
        if (!link_up || bus > 1u || slot || (!bus && func) || offset >= 0x1000u) return ~0u;
        if (!bus) return rd(offset & 0xFFCu);
        wr(kCfgIndex, bus << 20 | func << 12);
        return rd(kCfgData + (offset & 0xFFCu));
    }
    void cfg_write32(uint32_t bus, uint32_t slot, uint32_t func, uint32_t offset, uint32_t v) const {
        if (!link_up || bus > 1u || slot || (!bus && func) || offset >= 0x1000u) return;
        if (!bus) return wr(offset & 0xFFCu, v);
        wr(kCfgIndex, bus << 20 | func << 12);
        wr(kCfgData + (offset & 0xFFCu), v);
    }
};

// Turns message writes into edges at the GIC. Linux drivers/irqchip/irq-bcm2712-mip.c:204
template <class Io>
void mip_init(const Io& io, uint64_t mip) {
    for (uint32_t half = 0; half < 0x20u; half += 0x10u) {
        io.wr(mip + 0x40u + half, 0);   // on for the CPU
        io.wr(mip + 0x60u + half, ~0u); // off for the VideoCore
        io.wr(mip + 0x20u + half, ~0u); // edges
    }
}

// Linux drivers/misc/rp1/rp1_pci.c. Offsets and interrupts: arch/arm64/boot/dts/broadcom/rp1-common.dtsi
template <class Io>
struct Rp1 {
    Io io{};
    uint64_t base = 0; // of its peripherals, what it has itself at 0x40000000

    static constexpr uint64_t kCpuWindow = 0x1F00000000u, kDmaBase = 0x1000000000u; // where its bus masters find the RAM
    static constexpr uint32_t kWindowSize = 0x500000u, kPeripherals = 0x400000u, kTable = 0x410000u;
    static constexpr uint32_t kInterrupts = 61, kFirstSpi = 128;
    static constexpr uint32_t kClocks = 0x18000, kGpio = 0xD0000, kRio = 0xE0000, kPads = 0xF0000;
    static constexpr uint32_t kSysHz = 200000000;

    enum : uint32_t { kMsixCfg = 0x108008, kSet = 0x800, kClear = 0xC00, kEnable = 1, kIack = 4, kIackEnable = 8 };

    // Gives the chip its addresses and lets interrupt n arrive as shared interrupt kFirstSpi + n
    bool init(Pcie<Io>& rc) {
        io = rc.io;
        constexpr uint32_t kBus = 1;
        if (rc.cfg_read32(kBus, 0, 0, 0) != 0x00011DE4u) return false;
        rc.cfg_write32(kBus, 0, 0, 0x14, ~0u); // without its firmware the chip has a small BAR 1
        if (~(rc.cfg_read32(kBus, 0, 0, 0x14) & ~0xFu) + 1u != kPeripherals) return false;
        rc.cfg_write32(kBus, 0, 0, 0x14, 0);
        rc.cfg_write32(kBus, 0, 0, 0x18, 0x400000u); // shared SRAM
        rc.cfg_write32(kBus, 0, 0, 0x10, kTable);
        rc.cfg_write32(kBus, 0, 0, 0x04, (rc.cfg_read32(kBus, 0, 0, 0x04) & 0xFFFFu) | 6u);
        base = kCpuWindow;

        uint32_t cap = rc.cfg_read32(kBus, 0, 0, 0x34) & 0xFCu;
        for (uint32_t left = 48; cap && left; --left) {
            const uint32_t head = rc.cfg_read32(kBus, 0, 0, cap);
            if ((head & 0xFFu) == 0x11u) break;
            cap = head >> 8 & 0xFCu;
        }
        if (!cap) return false;
        const uint32_t control = rc.cfg_read32(kBus, 0, 0, cap), table = rc.cfg_read32(kBus, 0, 0, cap + 4u);
        if ((table & 7u) != 0 || (control >> 16 & 0x7FFu) + 1u < kInterrupts) return false;
        rc.cfg_write32(kBus, 0, 0, cap, control | 1u << 31);
        for (uint32_t n = 0; n < kInterrupts; ++n) {
            const uint64_t entry = kCpuWindow + kTable + (table & ~7u) + n * 16u;
            io.wr(entry, static_cast<uint32_t>(kMsiTarget));
            io.wr(entry + 4u, static_cast<uint32_t>(kMsiTarget >> 32));
            io.wr(entry + 8u, n);
            io.wr(entry + 12u, 0);
        }
        return true;
    }

    // Before each wait for interrupt n: one that is still active at the chip is sent again.
    void unmask(uint32_t n, bool level) const {
        const uint64_t cfg = base + kMsixCfg + n * 4u;
        io.wr(cfg + (level ? kSet : kClear), kIackEnable);
        io.wr(cfg + kSet, level ? kEnable | kIack : kEnable);
    }

    // 1 GHz in the PLL for the system: 200 MHz for the peripherals, 125 MHz for Ethernet; its time stamps run at the 50 MHz of the
    // crystal. Linux drivers/clk/clk-rp1.c
    bool start_clocks() const {
        const uint64_t clk = base + kClocks, pll = clk + 0x8000u;
        if (!(io.rd(pll) & 1u << 31)) {
            io.wr(pll + 4u, 0x3Fu);      // power down
            io.wr(pll + 8u, 20);
            io.wr(pll + 0xCu, 0);
            io.wr(pll, 2);
            io.wr(pll + 4u, 4);          // without fractions
            for (uint32_t i = 0; i < 100u && !(io.rd(pll) & 1u << 31); ++i) io.wait_us(100);
            if (!(io.rd(pll) & 1u << 31)) return false;
            io.wr(pll + 0x10u, (io.rd(pll + 0x10u) & ~0x77000u) | 5u << 16 | 1u << 12);
            io.wr(clk + 0x18u, 1);
            io.wr(clk + 0x14u, (io.rd(clk + 0x14u) & ~3u) | 2u);
        }
        const uint32_t divider = (io.rd(pll + 8u) * 50u + 124u) / 125u, second = io.rd(pll + 0x14u);
        if ((second & 1u << 16) || (second >> 8 & 0x1Fu) != divider) {
            io.wr(pll + 0x14u, (second & ~0x1F00u) | 1u << 16 | divider << 8);
            io.wait_us(1);
            io.wr(pll + 0x14u, (second & ~0x11F00u) | divider << 8);
        }
        constexpr uint32_t kGenerators[] = {0x64, 0x134}; // Ethernet, its time stamps
        for (const uint32_t g : kGenerators) {
            io.wr(clk + g + 4u, 1);
            io.wr(clk + g, (io.rd(clk + g) & ~0x3E0u) | 1u << 11);
        }
        return true;
    }

    // Linux drivers/pinctrl/pinctrl-rp1.c: banks of 28, 6 and 20 pins, 16 KiB apart
    void function(uint32_t pin, uint32_t fsel, uint32_t pull) const {
        const uint32_t bank = pin < 28u ? 0u : pin < 34u ? 1u : 2u, n = pin - (bank == 2u ? 34u : bank * 28u);
        const uint64_t ctrl = base + kGpio + bank * 0x4000u + n * 8u + 4u, pad = base + kPads + bank * 0x4000u + 4u + n * 4u;
        io.wr(pad, (io.rd(pad) & ~0x8Cu) | pull << 2 | 0x40u);          // input on, output not disabled
        io.wr(ctrl, (io.rd(ctrl) & ~0xF01Fu) | fsel);                  // output and its enable from the function
    }
    void drive(uint32_t pin, bool high) const {
        const uint32_t bank = pin < 28u ? 0u : pin < 34u ? 1u : 2u, n = pin - (bank == 2u ? 34u : bank * 28u);
        const uint64_t rio = base + kRio + bank * 0x4000u;
        io.wr(rio + (high ? 0x2000u : 0x3000u), 1u << n);
        io.wr(rio + 0x2004u, 1u << n);
        function(pin, 5u, 0);
    }
};

constexpr uint64_t kGio = 0x107D508500u, kGioAon = 0x107D517C00u;
constexpr uint64_t kPinctrl = 0x107D504100u;

// Pins of the BCM2712 itself, 32 to a bank. Linux drivers/gpio/gpio-brcmstb.c:16
template <class Io>
void gio_drive(const Io& io, uint64_t gio, uint32_t pin, bool high) {
    const uint64_t bank = gio + pin / 32u * 0x20u;
    const uint32_t bit = 1u << pin % 32u, data = io.rd(bank + 4u);
    io.wr(bank + 4u, high ? data | bit : data & ~bit);
    io.wr(bank + 8u, io.rd(bank + 8u) & ~bit); // output
}

// GPIO 24 to 35: Bluetooth and Wi-Fi. The stepping D0 has fewer pins, so other places and numbers.
// Linux drivers/pinctrl/bcm/pinctrl-brcmstb-bcm2712.c:150, 313, 540, 607
template <class Io>
void wireless_pins(const Io& io, bool d0) {
    constexpr uint8_t kFunctions[2][12] = {{3, 4, 4, 4, 0, 0, 4, 4, 4, 3, 4, 3}, {4, 4, 4, 4, 0, 0, 1, 1, 1, 1, 1, 1}};
    constexpr uint8_t kPulls[12] = {0, 2, 0, 2, 0, 0, 0, 2, 2, 2, 2, 2}; // 2: up
    for (uint32_t i = 0; i < 12u; ++i) {
        const uint32_t mux = (d0 ? 16u : 24u) + i, pad = (d0 ? 81u : 136u) + i;
        const uint64_t function = kPinctrl + mux / 8u * 4u, pull = kPinctrl + pad / 15u * 4u;
        const uint32_t at = mux % 8u * 4u, pull_at = pad % 15u * 2u;
        io.wr(pull, (io.rd(pull) & ~(3u << pull_at)) | uint32_t{kPulls[i]} << pull_at);
        io.wr(function, (io.rd(function) & ~(15u << at)) | uint32_t{kFunctions[d0][i]} << at);
    }
}

// The SD host does not see the card detection of the board, so it gets told there is a card.
// Linux drivers/mmc/host/sdhci-brcmstb.c:289
template <class Io>
void force_card(const Io& io, uint64_t cfg) { io.wr(cfg, (io.rd(cfg) & ~(1u << 30)) | 1u << 31); }

// What the connector for PCI Express has: its memory from kExternalCpu on, and RAM at the addresses of the CPU as PCI
// drivers know no offset. RAM at the window is out of their reach.
constexpr uint64_t kExternalCpu = 0x1B00000000u;
constexpr uint32_t kExternalBus = 0xF8000000u, kExternalSize = 0x4000000u;

template <class Io>
bool start_external(Pcie<Io>& rc) {
    if (!rc.reset(kPcieExternal, 43, 1, 2)) return false;
    rc.inbound(1, 0, 0, kInboundSize);
    rc.inbound(2, kMsiTarget, kMip1, 4096);
    rc.outbound(0, kExternalCpu + kExternalBus, kExternalBus, kExternalSize);
    mip_init(rc.io, kMip1);
    return rc.start_link(kExternalBus, kExternalSize);
}

// Message 8 + n of the second converter is shared interrupt 247 + n, for n < 8. Three of these have other sources, too.
struct ExternalMsi {
    static constexpr uint32_t kFirstSpi = 247, kFirstMessage = 8;
    uint32_t free = 0xF2;

    bool alloc(uint32_t& spi, uint32_t& message) {
        if (!free) return false;
        const uint32_t n = static_cast<uint32_t>(__builtin_ctz(free));
        free &= free - 1u;
        spi = kFirstSpi + n, message = kFirstMessage + n;
        return true;
    }
    void release(uint32_t spi) { free |= 1u << (spi - kFirstSpi); }
    static bool owns(uint32_t spi) { return spi - kFirstSpi < 8u && (0xF2u >> (spi - kFirstSpi) & 1u); }
};

template <class Io>
bool start_rp1(Pcie<Io>& rc, Rp1<Io>& rp1) {
    if (!rc.reset(kPcieRp1, 44, 4, 2)) return false;
    rc.inbound(1, Rp1<Io>::kDmaBase, 0, kInboundSize);
    rc.inbound(2, kMsiTarget, kMip0, 4096);
    rc.outbound(0, Rp1<Io>::kCpuWindow, 0, Rp1<Io>::kWindowSize);
    mip_init(rc.io, kMip0);
    return rc.start_link(0, Rp1<Io>::kWindowSize) && rp1.init(rc);
}

} // namespace raspi::bcm2712
