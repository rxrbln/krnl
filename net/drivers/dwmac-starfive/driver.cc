// StarFive JH7110 DesignWare GMAC (dwmac-5.20) Ethernet driver.
// Used as the platform NIC on the VisionFive 2 (GMAC0 at 0x16030000).
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "abi/acpi.h"
#include "common/klog.h"
#include "drivers/nic.h"

namespace net {
namespace {

constexpr uintptr_t kSysCrgPhys   = 0x13020000;
constexpr uintptr_t kAonCrgPhys   = 0x17000000;
constexpr uintptr_t kAonSysconPhys = 0x17010000;
constexpr uintptr_t kI2c5Phys     = 0x12050000;

constexpr uintptr_t kSysSysconPhys  = 0x13030000;
// SYSCRG clock ids
constexpr uint32_t kSysClkGmac0GtxClk = 108;
constexpr uint32_t kSysClkGmac0Ptp    = 109;
constexpr uint32_t kSysClkGmac0GtxC   = 111;
constexpr uint32_t kSysClkI2c5Apb     = 143;
constexpr uint32_t kSysClkGmac1Ahb    = 97;
constexpr uint32_t kSysClkGmac1Axi    = 98;
constexpr uint32_t kSysClkGmac1GtxClk = 100;
constexpr uint32_t kSysClkGmac1Rmii   = 101;
constexpr uint32_t kSysClkGmac1Ptp    = 102;
constexpr uint32_t kSysClkGmac1Rx     = 103;
constexpr uint32_t kSysClkGmac1Tx     = 105;
constexpr uint32_t kSysClkGmac1GtxC   = 107;
// AONCRG clock ids (GMAC0 only)
constexpr uint32_t kAonClkGmac0Ahb    = 2;
constexpr uint32_t kAonClkGmac0Axi    = 3;
constexpr uint32_t kAonClkGmac0Rmii   = 4;
constexpr uint32_t kAonClkGmac0Tx     = 5;
constexpr uint32_t kAonClkGmac0Rx     = 7;

// GMAC MAC registers
constexpr uintptr_t kMacConfig      = 0x0000;
constexpr uintptr_t kMacFrameFilter = 0x0008;
constexpr uintptr_t kMacQ0TxFlow    = 0x0070;
constexpr uintptr_t kMacRxFlow      = 0x0090;
constexpr uintptr_t kMacTxqPrtyMap0 = 0x0098;
constexpr uintptr_t kMacRxqCtrl0    = 0x00A0;
constexpr uintptr_t kMacRxqCtrl4    = 0x00A4;
constexpr uintptr_t kMacRxqCtrl2    = 0x00A8;
constexpr uintptr_t kMacUsTicCnt    = 0x00DC;
constexpr uintptr_t kMacHwFeature1  = 0x0120;
constexpr uintptr_t kMacMdioAddr    = 0x0200;
constexpr uintptr_t kMacMdioData    = 0x0204;
constexpr uintptr_t kMacAddr0High   = 0x0300;
constexpr uintptr_t kMacAddr0Low    = 0x0304;
// MTL registers
constexpr uintptr_t kMtlTq0OpMode   = 0x0D00;
constexpr uintptr_t kMtlTq0Quantum  = 0x0D18;
constexpr uintptr_t kMtlRq0OpMode   = 0x0D30;
// DMA registers
constexpr uintptr_t kDmaMode        = 0x1000;
constexpr uintptr_t kDmaSysbusMode  = 0x1004;
constexpr uintptr_t kDmaCh0Control  = 0x1100;
constexpr uintptr_t kDmaCh0TxCtrl   = 0x1104;
constexpr uintptr_t kDmaCh0RxCtrl   = 0x1108;
constexpr uintptr_t kDmaCh0TxDescHi = 0x1110;
constexpr uintptr_t kDmaCh0TxDescLo = 0x1114;
constexpr uintptr_t kDmaCh0RxDescHi = 0x1118;
constexpr uintptr_t kDmaCh0RxDescLo = 0x111C;
constexpr uintptr_t kDmaCh0TxTail   = 0x1120;
constexpr uintptr_t kDmaCh0RxTail   = 0x1128;
constexpr uintptr_t kDmaCh0TxRing   = 0x112C;
constexpr uintptr_t kDmaCh0RxRing   = 0x1130;
// MMC counters (offset 0x700)

struct GmacDesc {
    volatile uint32_t des0, des1, des2, des3;
};

// DWMAC4 normal descriptors are 4 x 32-bit words (16 bytes). There is no
// descriptor skip length field on GMAC4; the ring stride is fixed at 16.
constexpr uint32_t kDescStride = 16;
constexpr uint32_t kTxDescs = 8;
constexpr uint32_t kRxDescs = 16;
constexpr uint32_t kRxBufSize = 2048;
constexpr uint32_t kTxBufSize = 2048;
constexpr uint32_t kDesc3Own = 1u << 31;
constexpr uint32_t kDesc3Fd = 1u << 29;
constexpr uint32_t kDesc3Ld = 1u << 28;
constexpr uint32_t kDesc3Buf1V = 1u << 24;

struct StarFiveGmac {
    NicDev base;
    uint32_t unit = 0;
    uintptr_t mmio = 0;
    uintptr_t syscrg = 0, aoncrg = 0, aon_syscon = 0;
    uintptr_t descs_va = 0;
    uint64_t descs_pa = 0;
    uintptr_t tx_buf_va = 0;
    uint64_t tx_buf_pa = 0;
    uintptr_t rx_buf_va = 0;
    uint64_t rx_buf_pa = 0;
    uint32_t tx_idx = 0;
    uint32_t rx_idx = 0;
    abi::IoRing* ring = nullptr;
};

inline uint32_t r32(uintptr_t base, uintptr_t off) {
    return abi::le32_to_cpu(*reinterpret_cast<volatile uint32_t*>(base + off));
}
inline void w32(uintptr_t base, uintptr_t off, uint32_t v) {
    *reinterpret_cast<volatile uint32_t*>(base + off) = abi::cpu_to_le32(v);
    nic_mb();
}
inline void rmw32(uintptr_t base, uintptr_t off, uint32_t mask, uint32_t set) {
    w32(base, off, (r32(base, off) & ~mask) | set);
}
inline GmacDesc* desc_at(StarFiveGmac* d, uint32_t idx) {
    return reinterpret_cast<GmacDesc*>(d->descs_va + static_cast<uintptr_t>(idx) * kDescStride);
}

uintptr_t map_phys(abi::IoRing& ring, uint64_t pa, uint32_t len) {
    uint64_t va = 0;
    abi::Sqe q = usr::make_sqe(abi::OpCode::kDevMap, 0, reinterpret_cast<uintptr_t>(&va),
                               sizeof(va), abi::kDevMapPhys, 0);
    q.aux[0] = pa;
    q.aux[1] = len;
    if (usr::ring_call(ring, q) != abi::kErrOk || va == 0) return 0;
    return static_cast<uintptr_t>(va);
}

void set_speed_clocks(StarFiveGmac* d, uint16_t speed) {
    if (!d->syscrg || !d->aon_syscon) return;
    if (d->unit == 0) {
        if (!d->aoncrg) return;
        // PHY interface selection: RGMII = 1, RMII = 4 (same encoding as U-Boot).
        if (speed == 1000) {
            rmw32(d->aon_syscon, 0x0C, 0x1C0000u, 1u << 18);
            // GMAC0_GTXCLK = PLL0 1000 MHz / 8 = 125 MHz.
            uint32_t v = r32(d->syscrg, kSysClkGmac0GtxClk * 4u);
            w32(d->syscrg, kSysClkGmac0GtxClk * 4u, (v & ~0xFu) | 8u | (1u << 31));
            // RGMII (PCB rev B): TX mux bit 24 = 1, RX mux = 0 (PHY rgmii_rxin).
            rmw32(d->aoncrg, kAonClkGmac0Tx * 4u, 0xFu << 24, 1u << 24);
            w32(d->aoncrg, kAonClkGmac0Tx * 4u, r32(d->aoncrg, kAonClkGmac0Tx * 4u) | (1u << 31));
            rmw32(d->aoncrg, kAonClkGmac0Rx * 4u, 0xFu << 24, 0);
        } else if (speed == 100 || speed == 10) {
            rmw32(d->aon_syscon, 0x0C, 0x1C0000u, 4u << 18);
            // RMII_RTX = 50 MHz / 2 (100M) or / 20 (10M).
            uint32_t div = speed == 100 ? 2u : 20u;
            uint32_t v = r32(d->aoncrg, kAonClkGmac0Rmii * 4u);
            w32(d->aoncrg, kAonClkGmac0Rmii * 4u, (v & ~0x1Fu) | div);
            rmw32(d->aoncrg, kAonClkGmac0Tx * 4u, 0xFu << 24, 1u << 24);
            w32(d->aoncrg, kAonClkGmac0Tx * 4u, r32(d->aoncrg, kAonClkGmac0Tx * 4u) | (1u << 31));
            rmw32(d->aoncrg, kAonClkGmac0Rx * 4u, 0xFu << 24, 1u << 24);
        }
    } else {
        // GMAC1 clock and interface select live in SYSCRG/SYS syscon.
        if (speed == 1000) {
            rmw32(d->aon_syscon, 0x90, 0x1Cu, 1u << 2);
            uint32_t v = r32(d->syscrg, kSysClkGmac1GtxClk * 4u);
            w32(d->syscrg, kSysClkGmac1GtxClk * 4u, (v & ~0xFu) | 8u | (1u << 31));
            rmw32(d->syscrg, kSysClkGmac1Tx * 4u, 0xFu << 24, 1u << 24);
            w32(d->syscrg, kSysClkGmac1Tx * 4u, r32(d->syscrg, kSysClkGmac1Tx * 4u) | (1u << 31));
            rmw32(d->syscrg, kSysClkGmac1Rx * 4u, 0xFu << 24, 0);
        } else if (speed == 100 || speed == 10) {
            rmw32(d->aon_syscon, 0x90, 0x1Cu, 4u << 2);
            uint32_t div = speed == 100 ? 2u : 20u;
            uint32_t v = r32(d->syscrg, kSysClkGmac1Rmii * 4u);
            w32(d->syscrg, kSysClkGmac1Rmii * 4u, (v & ~0x1Fu) | div);
            rmw32(d->syscrg, kSysClkGmac1Tx * 4u, 0xFu << 24, 1u << 24);
            w32(d->syscrg, kSysClkGmac1Tx * 4u, r32(d->syscrg, kSysClkGmac1Tx * 4u) | (1u << 31));
            rmw32(d->syscrg, kSysClkGmac1Rx * 4u, 0xFu << 24, 1u << 24);
        }
    }
}

void mdio_settle(StarFiveGmac* d) {
    // The GMAC MDIO transaction takes ~25 us at the slowest MDC; give it
    // time to start before polling the busy bit (matches U-Boot/Linux).
    for (uint32_t i = 0; i < 20000u; ++i) asm volatile("" ::: "memory");
    (void)d;
}

bool mdio_read(StarFiveGmac* d, uint32_t phy, uint32_t reg, uint16_t* out) {
    for (uint32_t i = 0; i < 100000u; ++i)
        if ((r32(d->mmio, kMacMdioAddr) & 1u) == 0) break;
    else if (i == 99999u) return false;
    w32(d->mmio, kMacMdioAddr, (phy << 21) | (reg << 16) | (5u << 8) | (3u << 2) | 1u);
    mdio_settle(d);
    for (uint32_t i = 0; i < 100000u; ++i) {
        if ((r32(d->mmio, kMacMdioAddr) & 1u) == 0) {
            if (out) *out = static_cast<uint16_t>(r32(d->mmio, kMacMdioData) & 0xFFFFu);
            return true;
        }
    }
    return false;
}

bool mdio_write(StarFiveGmac* d, uint32_t phy, uint32_t reg, uint16_t val) {
    for (uint32_t i = 0; i < 100000u; ++i)
        if ((r32(d->mmio, kMacMdioAddr) & 1u) == 0) break;
    else if (i == 99999u) return false;
    w32(d->mmio, kMacMdioData, val);
    w32(d->mmio, kMacMdioAddr, (phy << 21) | (reg << 16) | (5u << 8) | (1u << 2) | 1u);
    mdio_settle(d);
    for (uint32_t i = 0; i < 100000u; ++i)
        if ((r32(d->mmio, kMacMdioAddr) & 1u) == 0) return true;
    return false;
}

bool mdio_read_ext(StarFiveGmac* d, uint32_t phy, uint16_t reg, uint16_t* out) {
    if (!mdio_write(d, phy, 0x1E, reg)) return false;
    return mdio_read(d, phy, 0x1F, out);
}

bool mdio_write_ext(StarFiveGmac* d, uint32_t phy, uint16_t reg, uint16_t val) {
    if (!mdio_write(d, phy, 0x1E, reg)) return false;
    return mdio_write(d, phy, 0x1F, val);
}

bool phy_start(StarFiveGmac* d, abi::IoRing& ring, uint16_t* speed, bool* full) {
    *speed = 1000;
    *full = true;
    uint16_t id1 = 0, id2 = 0;
    if (mdio_read(d, 0, 2, &id1)) mdio_read(d, 0, 3, &id2);
    const uint32_t phy_id = (static_cast<uint32_t>(id1) << 16) | id2;
    uint16_t v = 0;
    if (!mdio_write(d, 0, 0, 0x8000)) return false; // soft reset
    for (uint32_t i = 0; i < 200u; ++i) {
        if (mdio_read(d, 0, 0, &v) && (v & 0x8000u) == 0) break;
        usr::sleep_ms(ring, 1);
    }
    // YT8531 RGMII tuning matching the StarFive VF2 device tree
    // (jh7110-starfive-visionfive-2.dtsi): rxc_dly_en=0, rx_delay_sel=2,
    // tx_delay_sel_fe=5, tx_delay_sel=0; drive strength 3/0/6.
    if (phy_id == 0x4f51e91bu) {
        uint16_t ccr = 0, pad = 0, rc1r = 0;
        if (mdio_read_ext(d, 0, 0xA001, &ccr)) {
            ccr = static_cast<uint16_t>(ccr & ~0x0100u); // RXC_DLY_EN = 0
            (void)mdio_write_ext(d, 0, 0xA001, ccr);
        }
        if (mdio_read_ext(d, 0, 0xA010, &pad)) {
            pad = static_cast<uint16_t>(pad & ~((3u << 4) | (1u << 12) | (7u << 13)));
            pad = static_cast<uint16_t>(pad | (3u << 4) | (0u << 12) | (6u << 13));
            (void)mdio_write_ext(d, 0, 0xA010, pad);
        }
        if (mdio_read_ext(d, 0, 0xA003, &rc1r)) {
            rc1r = static_cast<uint16_t>(rc1r & ~(0x3C00u | 0x00F0u | 0x000Fu | (1u << 14)));
            rc1r = static_cast<uint16_t>(rc1r | (2u << 10) | (5u << 4) | 0u);
            (void)mdio_write_ext(d, 0, 0xA003, rc1r);
        }
    }
    mdio_write(d, 0, 9, 0x0300); // advertise 1000BASE-T full/half
    mdio_write(d, 0, 4, 0x01E1); // advertise 10/100 full/half
    mdio_write(d, 0, 0, 0x1200); // autoneg enable + restart
    // Do not block net-srv probing for seconds while a cable is unplugged or
    // autonegotiation runs: configure for gigabit and let link_up report later.
    *speed = 1000;
    *full = true;
    return true;
}

bool i2c_wait_idle(abi::IoRing& ring, uintptr_t i2c) {
    for (uint32_t i = 0; i < 100000u; ++i) {
        if ((r32(i2c, 0x70) & 0x24u) == 0x04u) return true; // not master-active, TX FIFO empty
    }
    (void)ring;
    return false;
}

bool i2c_read_eeprom(abi::IoRing& ring, uintptr_t i2c, uint8_t* out, uint32_t len) {
    if (!i2c || len == 0) return false;
    if (!i2c_wait_idle(ring, i2c)) return false;
    w32(i2c, 0x6C, 0); // disable
    for (uint32_t i = 0; i < 10000u; ++i)
        if ((r32(i2c, 0x9C) & 1u) == 0) break;
    w32(i2c, 0x04, 0x50); // target: EEPROM
    w32(i2c, 0x6C, 1); // enable
    for (uint32_t i = 0; i < 10000u; ++i)
        if ((r32(i2c, 0x9C) & 1u) != 0) break;
    // one-byte memory address 0x00 (24xx04 family on the VF2 uses 1-byte addressing)
    w32(i2c, 0x10, 0x00);
    for (uint32_t i = 0; i < len; ++i) {
        w32(i2c, 0x10, 0x0100u | (i + 1u == len ? 0x0200u : 0u));
        uint32_t spins = 0;
        while ((r32(i2c, 0x70) & 0x0008u) == 0) {
            if (++spins > 2000000u) {
                (void)usr::KlogLine(ring).s("gmac: eeprom i2c timeout at ").u(i);
                return false;
            }
        }
        out[i] = static_cast<uint8_t>(r32(i2c, 0x10) & 0xFFu);
    }
    for (uint32_t i = 0; i < 100000u; ++i) {
        if ((r32(i2c, 0x34) & 0x0200u) != 0) {
            (void)r32(i2c, 0x60);
            break;
        }
    }
    for (uint32_t i = 0; i < 100000u; ++i) {
        if ((r32(i2c, 0x70) & 0x20u) == 0 && (r32(i2c, 0x70) & 0x04u) != 0) break;
    }
    while (r32(i2c, 0x70) & 0x0008u) (void)r32(i2c, 0x10);
    return true;
}

bool read_mac(StarFiveGmac* d, abi::IoRing& ring, uint8_t mac[6]) {
    // StarFive default MAC (used only if the board EEPROM cannot be read)
    static const uint8_t kDefaultMac0[6] = {0x6c, 0xcf, 0x39, 0x6c, 0xde, 0xad};
    static const uint8_t kDefaultMac1[6] = {0x6c, 0xcf, 0x39, 0x7c, 0xae, 0x5d};
    const uint8_t* def = d->unit == 0 ? kDefaultMac0 : kDefaultMac1;
    for (int i = 0; i < 6; ++i) mac[i] = def[i];
    uintptr_t i2c = map_phys(ring, kI2c5Phys, 0x1000);
    if (d->syscrg) w32(d->syscrg, kSysClkI2c5Apb * 4u, r32(d->syscrg, kSysClkI2c5Apb * 4u) | (1u << 31));
    uint8_t buf[256];
    if (!i2c_read_eeprom(ring, i2c, buf, sizeof(buf))) {
        (void)usr::KlogLine(ring).s("gmac: eeprom read failed, using default mac");
        return false;
    }
    if (!usr::starts_with(buf, "SFVF")) {
        (void)usr::KlogLine(ring).s("gmac: eeprom has no SFVF signature");
        return false;
    }
    const uint16_t numatoms = static_cast<uint16_t>(buf[6] | (buf[7] << 8));
    const uint32_t eeplen = static_cast<uint32_t>(buf[8]) | (static_cast<uint32_t>(buf[9]) << 8) |
                            (static_cast<uint32_t>(buf[10]) << 16) | (static_cast<uint32_t>(buf[11]) << 24);
    (void)eeplen;
    uint32_t off = 12;
    for (uint32_t a = 0; a < numatoms && off + 8u <= sizeof(buf); ++a) {
        const uint16_t type = static_cast<uint16_t>(buf[off] | (buf[off + 1] << 8));
        const uint16_t count = static_cast<uint16_t>(buf[off + 2] | (buf[off + 3] << 8));
        const uint32_t dlen = static_cast<uint32_t>(buf[off + 4]) | (static_cast<uint32_t>(buf[off + 5]) << 8) |
                              (static_cast<uint32_t>(buf[off + 6]) << 16) | (static_cast<uint32_t>(buf[off + 7]) << 24);
        (void)count;
        if (off + 8u + dlen > sizeof(buf)) break;
        if (type == 4 && dlen >= static_cast<uint32_t>(4u + (d->unit == 0 ? 0u : 6u) + 6u)) {
            const uint8_t* data = buf + off + 8u;
            const uint16_t version = static_cast<uint16_t>(data[0] | (data[1] << 8));
            if (version >= 2) {
                for (int i = 0; i < 6; ++i) mac[i] = data[4 + i + (d->unit == 0 ? 0 : 6)];
                if (nic_mac_valid(mac)) {
                    (void)usr::KlogLine(ring).s("gmac").u(d->unit).s(": mac ").x(mac[0], 2).s(":").x(mac[1], 2).s(":")
                        .x(mac[2], 2).s(":").x(mac[3], 2).s(":").x(mac[4], 2).s(":").x(mac[5], 2);
                    return true;
                }
            }
        }
        off += 8u + dlen;
    }
    return false;
}

bool hw_init(StarFiveGmac* d, abi::IoRing& ring) {
    d->syscrg = map_phys(ring, kSysCrgPhys, 0x10000);
    if (d->unit == 0) {
        d->aoncrg = map_phys(ring, kAonCrgPhys, 0x10000);
        d->aon_syscon = map_phys(ring, kAonSysconPhys, 0x1000);
    } else {
        d->aon_syscon = map_phys(ring, kSysSysconPhys, 0x1000);
    }
    if (!d->syscrg || !d->aon_syscon || (d->unit == 0 && !d->aoncrg)) {
        (void)usr::KlogLine(ring).s("gmac").u(d->unit).s(": clock/syscon mapping failed");
        return false;
    }
    if (d->syscrg) {
        w32(d->syscrg, kSysClkI2c5Apb * 4u, r32(d->syscrg, kSysClkI2c5Apb * 4u) | (1u << 31));
    }
    if (d->unit == 0) {
        w32(d->aoncrg, kAonClkGmac0Ahb * 4u, r32(d->aoncrg, kAonClkGmac0Ahb * 4u) | (1u << 31));
        w32(d->aoncrg, kAonClkGmac0Axi * 4u, r32(d->aoncrg, kAonClkGmac0Axi * 4u) | (1u << 31));
        w32(d->syscrg, kSysClkGmac0GtxC * 4u, r32(d->syscrg, kSysClkGmac0GtxC * 4u) | (1u << 31));
        w32(d->syscrg, kSysClkGmac0Ptp * 4u, r32(d->syscrg, kSysClkGmac0Ptp * 4u) | (1u << 31));
        w32(d->aoncrg, kAonClkGmac0Tx * 4u, r32(d->aoncrg, kAonClkGmac0Tx * 4u) | (1u << 31));
        set_speed_clocks(d, 1000);
        // release AON resets for GMAC0 AXI/AHB (JH7110 status bits are inverted: 1 = released)
        w32(d->aoncrg, 0x38, r32(d->aoncrg, 0x38) | 3u);
        for (uint32_t i = 0; i < 10000u; ++i) if ((r32(d->aoncrg, 0x3C) & 3u) == 0) break;
        w32(d->aoncrg, 0x38, r32(d->aoncrg, 0x38) & ~3u);
        for (uint32_t i = 0; i < 10000u; ++i) if ((r32(d->aoncrg, 0x3C) & 3u) == 3u) break;
    } else {
        w32(d->syscrg, kSysClkGmac1Ahb * 4u, r32(d->syscrg, kSysClkGmac1Ahb * 4u) | (1u << 31));
        w32(d->syscrg, kSysClkGmac1Axi * 4u, r32(d->syscrg, kSysClkGmac1Axi * 4u) | (1u << 31));
        w32(d->syscrg, kSysClkGmac1Ptp * 4u, r32(d->syscrg, kSysClkGmac1Ptp * 4u) | (1u << 31));
        w32(d->syscrg, kSysClkGmac1Tx * 4u, r32(d->syscrg, kSysClkGmac1Tx * 4u) | (1u << 31));
        w32(d->syscrg, kSysClkGmac1GtxC * 4u, r32(d->syscrg, kSysClkGmac1GtxC * 4u) | (1u << 31));
        set_speed_clocks(d, 1000);
        // release SYSCRG resets for GMAC1 AXI/AHB (ids 66/67)
        constexpr uintptr_t kGmac1RstAssert = 0x2F8 + (66 / 32) * 4;
        constexpr uintptr_t kGmac1RstStatus = 0x308 + (66 / 32) * 4;
        constexpr uint32_t kGmac1RstMask = (1u << (66 % 32)) | (1u << (67 % 32));
        w32(d->syscrg, kGmac1RstAssert, r32(d->syscrg, kGmac1RstAssert) | kGmac1RstMask);
        for (uint32_t i = 0; i < 10000u; ++i) if ((r32(d->syscrg, kGmac1RstStatus) & kGmac1RstMask) == 0) break;
        w32(d->syscrg, kGmac1RstAssert, r32(d->syscrg, kGmac1RstAssert) & ~kGmac1RstMask);
        for (uint32_t i = 0; i < 10000u; ++i) if ((r32(d->syscrg, kGmac1RstStatus) & kGmac1RstMask) == kGmac1RstMask) break;
    }

    // soft-reset the DMA engine
    w32(d->mmio, kDmaMode, r32(d->mmio, kDmaMode) | 1u);
    for (uint32_t i = 0; i < 100000u; ++i)
        if ((r32(d->mmio, kDmaMode) & 1u) == 0) break;
    if ((r32(d->mmio, kDmaMode) & 1u) != 0) {
        (void)usr::KlogLine(ring).s("gmac").u(d->unit).s(": dma reset stuck");
        return false;
    }
    w32(d->mmio, kMacUsTicCnt, 124); // 125 MHz - 1

    uint16_t speed = 1000;
    bool full = true;
    const bool link = phy_start(d, ring, &speed, &full);
    if (!link) {
        // keep default; PHY keeps negotiating and link_up will report when ready
    }
    set_speed_clocks(d, speed);

    // MAC speed/duplex
    uint32_t cfg = r32(d->mmio, kMacConfig);
    cfg &= ~((1u << 23) | (1u << 19) | (1u << 17) | (1u << 16)); // GPSLCE, WD, JD, JE
    cfg |= (1u << 21) | (1u << 20); // CST, ACS
    if (full) cfg |= (1u << 13); else cfg &= ~(1u << 13); // DM
    if (speed == 1000) cfg &= ~((1u << 15) | (1u << 14)); // PS/FES
    else if (speed == 100) cfg |= (1u << 15) | (1u << 14);
    else cfg = (cfg | (1u << 15)) & ~(1u << 14);
    w32(d->mmio, kMacConfig, cfg);

    // MAC address
    uint8_t mac[6];
    read_mac(d, ring, mac);
    for (int i = 0; i < 6; ++i) d->base.mac[i] = mac[i];
    w32(d->mmio, kMacAddr0High, (static_cast<uint32_t>(mac[5]) << 8) | mac[4]);
    w32(d->mmio, kMacAddr0Low, (static_cast<uint32_t>(mac[3]) << 24) | (static_cast<uint32_t>(mac[2]) << 16) |
                          (static_cast<uint32_t>(mac[1]) << 8) | mac[0]);

    // MTL configuration (matches the mainline starfive/dwmac4 settings:
    // threshold DMA mode, 16-beat PBL, fixed AXI bursts, DCHE prefetch).
    const uint32_t feat1 = r32(d->mmio, kMacHwFeature1);
    const uint32_t tx_fifo = (feat1 >> 6) & 0x1Fu;
    const uint32_t rx_fifo = feat1 & 0x1Fu;
    const uint32_t tqs = ((128u << tx_fifo) / 256u) - 1u;
    const uint32_t rqs = ((128u << rx_fifo) / 256u) - 1u;
    // TXQ0: TQS, TXQEN=generic, store-and-forward (TSF).
    w32(d->mmio, kMtlTq0OpMode, (tqs << 16) | (1u << 3) | (1u << 1));
    w32(d->mmio, kMtlTq0Quantum, 0x10);
    // RXQ0: RQS, store-and-forward (RSF).
    w32(d->mmio, kMtlRq0OpMode, (rqs << 20) | (1u << 5));
    rmw32(d->mmio, kMacRxqCtrl0, 3u, 2u); // RXQ0EN = DCB, same as U-Boot
    w32(d->mmio, kMacRxqCtrl4, r32(d->mmio, kMacRxqCtrl4) | (1u << 20));
    w32(d->mmio, kMacFrameFilter, r32(d->mmio, kMacFrameFilter) | 1u); // promiscuous
    w32(d->mmio, kMacQ0TxFlow, (r32(d->mmio, kMacQ0TxFlow) & ~0xFFFF0000u) | 0xFFFF0000u | (1u << 1));
    rmw32(d->mmio, kMacTxqPrtyMap0, 0xFFu, 0);
    rmw32(d->mmio, kMacRxqCtrl2, 0xFFu, 0);
    w32(d->mmio, kMacRxFlow, r32(d->mmio, kMacRxFlow) | 1u);

    // DMA configuration
    w32(d->mmio, kDmaMode, r32(d->mmio, kDmaMode) | (1u << 19)); // DCHE (GMAC 5.20 prefetch)
    w32(d->mmio, kDmaCh0Control, 0); // no PBLX8
    w32(d->mmio, kDmaCh0TxCtrl, (1u << 4) | (16u << 16)); // OSP, TXPBL=16
    w32(d->mmio, kDmaCh0RxCtrl, 0); // set later with SR
    w32(d->mmio, kDmaCh0RxCtrl, (16u << 16) | (kRxBufSize << 1)); // RXPBL=16, RBSZ
    // Fixed burst, AXI bursts 32..128, read/write outstanding limits 15, EAME.
    uint32_t sb = r32(d->mmio, kDmaSysbusMode);
    sb &= ~(0xF000000u | 0x000F0000u | 0x1FEu);
    sb |= (0xFu << 24) | (0xFu << 16) | 0xF0u | 1u | (1u << 11);
    w32(d->mmio, kDmaSysbusMode, sb);

    for (uint32_t i = 0; i < kTxDescs; ++i) {
        GmacDesc* t = desc_at(d, i);
        t->des0 = 0; t->des1 = 0; t->des2 = 0; t->des3 = 0;
    }
    for (uint32_t i = 0; i < kRxDescs; ++i) {
        GmacDesc* r = desc_at(d, kTxDescs + i);
        r->des0 = static_cast<uint32_t>(d->rx_buf_pa + static_cast<uint64_t>(i) * kRxBufSize);
        r->des1 = 0; r->des2 = 0;
        nic_mb();
        r->des3 = kDesc3Own | kDesc3Buf1V;
        nic_mb();
    }
    const uint32_t tx_base = static_cast<uint32_t>(d->descs_pa);
    const uint32_t rx_base = static_cast<uint32_t>(d->descs_pa + static_cast<uint64_t>(kTxDescs) * kDescStride);
    w32(d->mmio, kDmaCh0TxDescHi, 0);
    w32(d->mmio, kDmaCh0TxDescLo, tx_base);
    w32(d->mmio, kDmaCh0TxRing, kTxDescs - 1u);
    w32(d->mmio, kDmaCh0RxDescHi, 0);
    w32(d->mmio, kDmaCh0RxDescLo, rx_base);
    w32(d->mmio, kDmaCh0RxRing, kRxDescs - 1u);

    // start DMA and MAC
    w32(d->mmio, kDmaCh0TxCtrl, r32(d->mmio, kDmaCh0TxCtrl) | 1u); // ST
    w32(d->mmio, kDmaCh0RxCtrl, r32(d->mmio, kDmaCh0RxCtrl) | 1u); // SR
    w32(d->mmio, kMacConfig, r32(d->mmio, kMacConfig) | 3u); // TE | RE
    // Initial RX tail pointer: one past the end of the ring (Linux does the
    // same with buf_alloc_num); in ring mode the base/ring-len define bounds.
    w32(d->mmio, kDmaCh0RxTail, rx_base + kRxDescs * kDescStride);
    w32(d->mmio, kDmaCh0TxTail, tx_base);
    return true;
}

void gmac_tx(NicDev* self, abi::IoRing& /*ring*/, const uint8_t* frame, size_t len) {
    auto* d = reinterpret_cast<StarFiveGmac*>(self);
    if (!len || len > kTxBufSize) return;
    GmacDesc* t = desc_at(d, d->tx_idx);
    if (abi::le32_to_cpu(t->des3) & kDesc3Own) return;
    for (size_t i = 0; i < len; ++i) reinterpret_cast<uint8_t*>(d->tx_buf_va)[i] = frame[i];
    nic_mb();
    t->des0 = abi::cpu_to_le32(static_cast<uint32_t>(d->tx_buf_pa));
    t->des1 = 0;
    t->des2 = abi::cpu_to_le32(static_cast<uint32_t>(len) & 0x3FFFu);
    nic_mb();
    t->des3 = abi::cpu_to_le32(kDesc3Own | kDesc3Fd | kDesc3Ld | (static_cast<uint32_t>(len) & 0x7FFFu));
    nic_mb();
    d->tx_idx = (d->tx_idx + 1u) % kTxDescs;
    w32(d->mmio, kDmaCh0TxTail, static_cast<uint32_t>(d->descs_pa + static_cast<uint64_t>(d->tx_idx) * kDescStride));
    for (uint32_t i = 0; i < 2000000u; ++i) {
        if ((abi::le32_to_cpu(t->des3) & kDesc3Own) == 0) return;
    }
}

bool gmac_rx_has_pending(const NicDev* self) {
    auto* d = const_cast<StarFiveGmac*>(reinterpret_cast<const StarFiveGmac*>(self));
    const GmacDesc* r = desc_at(d, kTxDescs + d->rx_idx);
    return (abi::le32_to_cpu(r->des3) & kDesc3Own) == 0;
}

bool gmac_rx_pop(NicDev* self, const volatile uint8_t** frame_out, uint32_t* len_out, uint32_t* token_out) {
    auto* d = reinterpret_cast<StarFiveGmac*>(self);
    const uint32_t idx = d->rx_idx;
    GmacDesc* r = desc_at(d, kTxDescs + idx);
    const uint32_t d3 = abi::le32_to_cpu(r->des3);
    if (d3 & kDesc3Own) return false;
    nic_mb();
    const uint32_t n = d3 & 0x7FFFu;
    const bool bad = (d3 & (1u << 15)) != 0u || (d3 & (kDesc3Fd | kDesc3Ld)) != (kDesc3Fd | kDesc3Ld) || n > kRxBufSize;
    const auto* f = reinterpret_cast<const volatile uint8_t*>(d->rx_buf_va + static_cast<uintptr_t>(idx) * kRxBufSize);
    *frame_out = bad ? nullptr : f;
    *len_out = bad ? 0u : n;
    *token_out = idx;
    return true;
}

void gmac_rx_repost(NicDev* self, uint32_t token) {
    auto* d = reinterpret_cast<StarFiveGmac*>(self);
    if (token >= kRxDescs) return;
    GmacDesc* r = desc_at(d, kTxDescs + token);
    r->des0 = abi::cpu_to_le32(static_cast<uint32_t>(d->rx_buf_pa + static_cast<uint64_t>(token) * kRxBufSize));
    r->des1 = 0; r->des2 = 0;
    nic_mb();
    r->des3 = abi::cpu_to_le32(kDesc3Own | kDesc3Buf1V);
    nic_mb();
    d->rx_idx = (token + 1u) % kRxDescs;
    w32(d->mmio, kDmaCh0RxTail,
        static_cast<uint32_t>(d->descs_pa + static_cast<uint64_t>(kTxDescs + token) * kDescStride));
    ++self->rx_reposted;
}

bool gmac_link_up(NicDev* self) {
    auto* d = reinterpret_cast<StarFiveGmac*>(self);
    uint16_t b = 0;
    return mdio_read(d, 0, 1, &b) && (b & 0x0004u) != 0;
}

void gmac_stop(NicDev* self, abi::IoRing& /*ring*/) {
    auto* d = reinterpret_cast<StarFiveGmac*>(self);
    w32(d->mmio, kMacConfig, r32(d->mmio, kMacConfig) & ~3u);
    w32(d->mmio, kDmaCh0TxCtrl, r32(d->mmio, kDmaCh0TxCtrl) & ~1u);
    w32(d->mmio, kDmaCh0RxCtrl, r32(d->mmio, kDmaCh0RxCtrl) & ~1u);
}

} // namespace

NicDev* probe_starfive_gmac(abi::IoRing& ring, const abi::PlatformDevInfo& dev, uint32_t unit) {
    if (!dev.mmio_va) return nullptr;
    NicProbe<StarFiveGmac> probe(ring);
    if (!probe.dev) return nullptr;
    StarFiveGmac& d = *probe.dev;
    d.unit = unit;
    d.ring = &ring;
    d.mmio = static_cast<uintptr_t>(dev.mmio_va);

    // DMA allocations must be below 4 GiB (descriptors use 32-bit addresses).
    d.descs_va = nic_dma_alloc(&d.base, ring, kDescStride * (kTxDescs + kRxDescs), &d.descs_pa, kDma32, false);
    d.tx_buf_va = nic_dma_alloc(&d.base, ring, kTxBufSize, &d.tx_buf_pa, kDma32, false);
    d.rx_buf_va = nic_dma_alloc(&d.base, ring, kRxBufSize * kRxDescs, &d.rx_buf_pa, kDma32, false);
    if (!d.descs_va || !d.tx_buf_va || !d.rx_buf_va) {
        (void)usr::KlogLine(ring).s("gmac").u(d.unit).s(": dma alloc failed");
        return nullptr;
    }
    if (!hw_init(&d, ring)) return nullptr;

    d.base.name = "dwmac-starfive";
    d.base.bus = NicBus::kPlatform;
    d.base.unit = unit;
    d.base.mtu = 1500;
    d.base.irq_id = 0; // polled (net-srv polls every 10 ms when no IRQ is claimed)
    d.base.rx_ring_size = kRxDescs;
    d.base.needs_rx_poll_sleep = true;
    d.base.tx_frame = gmac_tx;
    d.base.rx_has_pending = gmac_rx_has_pending;
    d.base.rx_pop = gmac_rx_pop;
    d.base.rx_repost = gmac_rx_repost;
    d.base.link_up = gmac_link_up;
    d.base.stop = gmac_stop;
    return probe.done();
}

} // namespace net
