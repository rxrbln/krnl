// Realtek RTL8111/RTL8168/RTL8125/RTL8126/RTL8127 PCIe Ethernet driver
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "common/klog.h"
#include "drivers/nic.h"

// Realtek RTL8111 / RTL8168 / RTL8169 / RTL8101E / RTL8125 / RTL8126 / RTL8127 PCIe Ethernet driver.
// Uses 16-byte C+ descriptor rings over BAR2/BAR1 MMIO.

namespace net {
namespace {

// Register offsets (MMIO)
constexpr uintptr_t kRegMac0      = 0x00; // MAC bytes 0..3
constexpr uintptr_t kRegMac4      = 0x04; // MAC bytes 4..5
constexpr uintptr_t kRegMar0      = 0x08; // Multicast filter 0..3
constexpr uintptr_t kRegMar4      = 0x0C; // Multicast filter 4..7
constexpr uintptr_t kRegTnpdsLo   = 0x20; // TX Normal Priority Descriptor Start Lo
constexpr uintptr_t kRegTnpdsHi   = 0x24; // TX Normal Priority Descriptor Start Hi
constexpr uintptr_t kRegThpdsLo   = 0x28; // TX High Priority Descriptor Start Lo
constexpr uintptr_t kRegThpdsHi   = 0x2C; // TX High Priority Descriptor Start Hi
constexpr uintptr_t kRegIntCfg0_8125   = 0x34;   // Interrupt Config 0 (8-bit, RTL8125/8126/8127)
constexpr uintptr_t kRegCmd            = 0x37;   // Command register (8-bit)
constexpr uintptr_t kRegTpPoll         = 0x38;   // Transmit Priority Polling (8-bit, legacy)
constexpr uintptr_t kRegImr8125        = 0x38;   // Interrupt Mask Register (32-bit, RTL8125/8126/8127)
constexpr uintptr_t kRegImr            = 0x3C;   // Interrupt Mask Register (16-bit, legacy)
constexpr uintptr_t kRegIsr8125        = 0x3C;   // Interrupt Status Register (32-bit, W1C, RTL8125/8126/8127)
constexpr uintptr_t kRegIsr            = 0x3E;   // Interrupt Status Register (16-bit, W1C, legacy)
constexpr uintptr_t kRegTcr            = 0x40;   // Transmit Configuration Register (32-bit)
constexpr uintptr_t kRegRcr            = 0x44;   // Receive Configuration Register (32-bit)
constexpr uintptr_t kRegCr9346         = 0x50;   // 93C46 / Config register unlock (8-bit)
constexpr uintptr_t kRegConfig1        = 0x52;   // Config1 (8-bit)
constexpr uintptr_t kRegConfig2        = 0x53;   // Config2 (bit 7 = ClkReqEn)
constexpr uintptr_t kRegConfig3        = 0x54;   // Config3 (bit 1 = Rdy_to_L23)
constexpr uintptr_t kRegConfig5        = 0x56;   // Config5 (bit 0 = ASPM_en)
constexpr uintptr_t kRegCsiDr          = 0x64;   // PCIe Config Space Interface Data (32-bit)
constexpr uintptr_t kRegCsiAr          = 0x68;   // PCIe Config Space Interface Address (32-bit)
constexpr uintptr_t kRegPhyStatus      = 0x6C;   // PHY Status (bit 1 = LinkStatus)
constexpr uintptr_t kRegEriDr          = 0x70;   // Extended Register Interface Data
constexpr uintptr_t kRegEriAr          = 0x74;   // Extended Register Interface Address
constexpr uintptr_t kRegIntCfg1_8125   = 0x7A;   // Interrupt Config 1 (16-bit, RTL8125B/8126/8127)
constexpr uintptr_t kRegEphyAr         = 0x80;   // PCIe EPHY Access Register (32-bit)
constexpr uintptr_t kRegTpPoll8125     = 0x90;   // Transmit Poll Register (16-bit, RTL8125/8126/8127)
constexpr uintptr_t kRegOcpDr          = 0xB0;   // MAC OCP Data/Address Register (RTL8168g/h+)
constexpr uintptr_t kRegGphyOcp        = 0xB8;   // GPHY OCP Access Register (RTL8168g/h+/8125+)
constexpr uintptr_t kRegDllpr          = 0xD0;   // DLLPR power-saving control (RTL8168g/h+)
constexpr uintptr_t kRegMcu            = 0xD3;   // MCU / OOB control register (RTL8168g/h+)
constexpr uintptr_t kRegDescMode8125   = 0xD8;   // Descriptor mode control (8-bit, bit 1 clear = 16-byte C+)
constexpr uintptr_t kRegRms            = 0xDA;   // Rx Packet Maximum Size (16-bit)
constexpr uintptr_t kRegCPlusCmd       = 0xE0;   // C+ Command Register (16-bit)
constexpr uintptr_t kRegIntrMit        = 0xE2;   // Interrupt Mitigation (16-bit)
constexpr uintptr_t kRegRdsarLo        = 0xE4;   // RX Descriptor Start Address Lo
constexpr uintptr_t kRegRdsarHi        = 0xE8;   // RX Descriptor Start Address Hi
constexpr uintptr_t kRegMtps           = 0xEC;   // Max Transmit Packet Size (8-bit, *128B)
constexpr uintptr_t kRegMisc           = 0xF0;   // MISC register (32-bit, RTL8168g/h+)
constexpr uintptr_t kRegMisc1          = 0xF2;   // MISC_1 register (8-bit, RTL8168g/h+)
constexpr uintptr_t kRegIbcr0          = 0xF8;   // management controller, RTL8168ep/fp
constexpr uintptr_t kRegIbcr2          = 0xF9;
constexpr uintptr_t kRegIbisr0         = 0xFB;
constexpr uintptr_t kRegMac0Bkp8125    = 0x19E0; // Backup factory MAC (6 bytes, RTL8125/8126/8127)
constexpr uintptr_t kRegRssCtrl8125    = 0x4500; // RSS control (32-bit, RTL8125/8126/8127)
constexpr uintptr_t kRegQNumCtrl8125   = 0x4800; // Queue number control (16-bit, RTL8125/8126/8127)
constexpr uintptr_t kRegEeeTxIdle8125  = 0x6048; // EEE TX idle timer (16-bit, RTL8125/8126/8127)
constexpr uint32_t  kMiscRxdvGate      = 1u << 19; // RXDV_GATED_EN (must clear on 8168g/h/ep/fp/8125+)
constexpr uint8_t   kIntCfg0ClkReqEn   = 1u << 3;  // INT_CFG0_CLKREQEN (RTL8125/8126/8127)

// Command register bits
constexpr uint8_t kCmdTe          = 1u << 2; // Transmitter Enable
constexpr uint8_t kCmdRe          = 1u << 3; // Receiver Enable
constexpr uint8_t kCmdRst         = 1u << 4; // Software Reset

// TPPoll bits
constexpr uint8_t kTpPollNpq      = 1u << 6; // Normal Priority Queue doorbell

// CR9346 modes
constexpr uint8_t kCr9346Normal   = 0x00u;
constexpr uint8_t kCr9346Unlock   = 0xC0u;

// ISR / IMR bits
constexpr uint16_t kIrqRok        = 1u << 0; // Receive OK
constexpr uint16_t kIrqTok        = 1u << 2; // Transmit OK
constexpr uint16_t kIrqRdu        = 1u << 4; // Rx Descriptor Unavailable
constexpr uint16_t kIrqFovw       = 1u << 6; // Rx FIFO Overflow

// 16-byte C+ TX/RX descriptor flags (opts1)
constexpr uint32_t kDescOwn       = 1u << 31; // Owned by NIC
constexpr uint32_t kDescEor       = 1u << 30; // End of Ring
constexpr uint32_t kDescFs        = 1u << 29; // First Segment (TX)
constexpr uint32_t kDescLs        = 1u << 28; // Last Segment (TX)
constexpr uint32_t kDescRxRes     = 1u << 21; // Receive Error Summary (RX)
constexpr uint32_t kDescRxCrc     = 1u << 19; // CRC Error (RX)
constexpr uint32_t kDescLenMask   = 0x3FFFu;

#if __SIZEOF_POINTER__ == 8 && !defined(__sparc__)
constexpr uint32_t kTxRingSize    = 64u;
#else
constexpr uint32_t kTxRingSize    = 16u;
#endif
constexpr uint32_t kRxBufStride   = 2048u;
constexpr uint32_t kTxBufStride   = 1536u;

struct alignas(16) RtlDesc {
    uint32_t opts1;
    uint32_t opts2;
    uint64_t addr;
};
static_assert(sizeof(RtlDesc) == 16, "RTL8111 descriptor must be 16 bytes");

struct Rtl8111Dev {
    NicDev    base;
    uintptr_t mmio = 0;
    uintptr_t rxq_va = 0;
    uint64_t  rxq_pa = 0;
    uintptr_t txq_va = 0;
    uint64_t  txq_pa = 0;
    uintptr_t pkt_va = 0;
    uint64_t  pkt_pa = 0;
    uintptr_t pkt2_va = 0;
    uint64_t  pkt2_pa = 0;
    uintptr_t tx_pkt_va = 0;
    uint64_t  tx_pkt_pa = 0;
    uint32_t  rx_ring_size = 16u;
    uint32_t  tx_cur = 0;
    uint32_t  tx_dirty = 0;    // oldest submitted descriptor not yet seen completed
    uint32_t  tx_inflight = 0; // descriptors submitted since tx_dirty
    uint32_t  rx_cur = 0;
    uint32_t  rcr_base = 0;
    uint32_t  pci_func = 0;
    uint16_t  pci_dev = 0;
    uint32_t  xid = 0;
    bool      is_8125 = false; // RTL8125/8126/8127 32-bit IMR/ISR + TxPoll_8125
    bool      promisc = false;
    bool      tx_need_kick = false;
    bool      rx_need_check = false;
};

inline uint8_t r8(uintptr_t mmio, uintptr_t off) {
    return *reinterpret_cast<volatile uint8_t*>(mmio + off);
}
inline uint16_t r16(uintptr_t mmio, uintptr_t off) {
    return abi::le16_to_cpu(*reinterpret_cast<volatile uint16_t*>(mmio + off));
}
inline uint32_t r32(uintptr_t mmio, uintptr_t off) {
    return abi::le32_to_cpu(*reinterpret_cast<volatile uint32_t*>(mmio + off));
}
inline void w8(uintptr_t mmio, uintptr_t off, uint8_t v) {
    *reinterpret_cast<volatile uint8_t*>(mmio + off) = v;
    nic_mb();
}
inline void w16(uintptr_t mmio, uintptr_t off, uint16_t v) {
    *reinterpret_cast<volatile uint16_t*>(mmio + off) = abi::cpu_to_le16(v);
    nic_mb();
}
inline void w32(uintptr_t mmio, uintptr_t off, uint32_t v) {
    *reinterpret_cast<volatile uint32_t*>(mmio + off) = abi::cpu_to_le32(v);
    nic_mb();
}

uint32_t rtl_eri_read(uintptr_t mmio, uint32_t addr) {
    w32(mmio, kRegEriAr, 0x0000F000u | (addr & 0xFFFu));
    for (uint32_t i = 0; i < 10000u; ++i) {
        if ((r32(mmio, kRegEriAr) & 0x80000000u) != 0u) break;
    }
    return r32(mmio, kRegEriDr);
}

void rtl_eri_write_mask(uintptr_t mmio, uint32_t addr, uint32_t byte_mask, uint32_t val) {
    w32(mmio, kRegEriDr, val);
    w32(mmio, kRegEriAr, 0x80000000u | ((byte_mask & 0xFu) << 12) | (addr & 0xFFFu));
    for (uint32_t i = 0; i < 10000u; ++i) {
        if ((r32(mmio, kRegEriAr) & 0x80000000u) == 0u) break;
    }
}

void rtl_eri_write(uintptr_t mmio, uint32_t addr, uint32_t val) {
    rtl_eri_write_mask(mmio, addr, 0xFu, val);
}

void rtl_eri_set_bits(uintptr_t mmio, uint32_t addr, uint32_t bits) {
    rtl_eri_write(mmio, addr, rtl_eri_read(mmio, addr) | bits);
}

void rtl_eri_clear_bits(uintptr_t mmio, uint32_t addr, uint32_t bits) {
    rtl_eri_write(mmio, addr, rtl_eri_read(mmio, addr) & ~bits);
}

// Linux r8169_main.c:rtl_reset_packet_filter — toggles ERI 0xDC bit 0 on RTL8168g/h+.
void rtl_reset_packet_filter(uintptr_t mmio) {
    const uint32_t v = rtl_eri_read(mmio, 0xDCu);
    rtl_eri_write(mmio, 0xDCu, v & ~1u);
    rtl_eri_write(mmio, 0xDCu, v | 1u);
}

// Linux r8169_main.c:rtl_set_fifo_size — required when TXCFG_AUTO_FIFO is set on RTL8168g/h+.
void rtl_set_fifo_size(uintptr_t mmio, uint16_t rx_stat, uint16_t tx_stat, uint16_t rx_dyn, uint16_t tx_dyn) {
    rtl_eri_write(mmio, 0xC8u, (static_cast<uint32_t>(rx_stat) << 16) | rx_dyn);
    rtl_eri_write(mmio, 0xE8u, (static_cast<uint32_t>(tx_stat) << 16) | tx_dyn);
}

uint16_t rtl_mac_ocp_read(uintptr_t mmio, uint32_t reg) {
    w32(mmio, kRegOcpDr, (reg & 0xFFFFu) << 15);
    return static_cast<uint16_t>(r32(mmio, kRegOcpDr) & 0xFFFFu);
}

void rtl_mac_ocp_write(uintptr_t mmio, uint32_t reg, uint16_t val) {
    w32(mmio, kRegOcpDr, 0x80000000u | ((reg & 0xFFFFu) << 15) | val);
}

void rtl_mac_ocp_modify(uintptr_t mmio, uint32_t reg, uint16_t clear_mask, uint16_t set_mask) {
    const uint16_t v = rtl_mac_ocp_read(mmio, reg);
    rtl_mac_ocp_write(mmio, reg, static_cast<uint16_t>((v & ~clear_mask) | set_mask));
}

bool rtl_gphy_ocp_read(uintptr_t mmio, uint32_t reg, uint16_t* out) {
    w32(mmio, kRegGphyOcp, (reg & 0xFFFFu) << 15);
    for (uint32_t i = 0; i < 10000u; ++i) {
        const uint32_t v = r32(mmio, kRegGphyOcp);
        if (v == ~0u) return false;
        if ((v & 0x80000000u) != 0u) {
            *out = static_cast<uint16_t>(v & 0xFFFFu);
            return true;
        }
    }
    return false;
}

void rtl_gphy_ocp_write(uintptr_t mmio, uint32_t reg, uint16_t val) {
    w32(mmio, kRegGphyOcp, 0x80000000u | ((reg & 0xFFFFu) << 15) | val);
    for (uint32_t i = 0; i < 10000u; ++i) {
        if ((r32(mmio, kRegGphyOcp) & 0x80000000u) == 0u) break;
    }
}

void rtl_wait_ll_share_fifo_ready(uintptr_t mmio) {
    for (uint32_t i = 0; i < 100000u; ++i) {
        if ((r8(mmio, kRegMcu) & (1u << 1)) != 0u) break; // LINK_LIST_RDY
        nic_mb();
    }
}

bool rtl_ephy_read(uintptr_t mmio, uint32_t reg, uint16_t* out) {
    w32(mmio, kRegEphyAr, (reg & 0x1Fu) << 16);
    for (uint32_t i = 0; i < 10000u; ++i) {
        const uint32_t v = r32(mmio, kRegEphyAr);
        if (v == ~0u) return false; // the device left the bus
        if ((v & 0x80000000u) != 0u) {
            *out = static_cast<uint16_t>(v & 0xFFFFu);
            return true;
        }
    }
    return false;
}

void rtl_ephy_write(uintptr_t mmio, uint32_t reg, uint16_t val) {
    w32(mmio, kRegEphyAr, 0x80000000u | ((reg & 0x1Fu) << 16) | val);
    for (uint32_t i = 0; i < 10000u; ++i) {
        if ((r32(mmio, kRegEphyAr) & 0x80000000u) == 0u) break;
    }
}

bool rtl_csi_read(uintptr_t mmio, uint32_t addr, uint32_t func, uint32_t* out) {
    w32(mmio, kRegCsiAr, (addr & 0xFFFu) | 0x0000F000u | ((func & 0x7u) << 16));
    for (uint32_t i = 0; i < 10000u; ++i) {
        const uint32_t v = r32(mmio, kRegCsiAr);
        if (v == ~0u) return false;
        if ((v & 0x80000000u) != 0u) {
            *out = r32(mmio, kRegCsiDr);
            return true;
        }
    }
    return false;
}

void rtl_csi_write(uintptr_t mmio, uint32_t addr, uint32_t val, uint32_t func) {
    w32(mmio, kRegCsiDr, val);
    w32(mmio, kRegCsiAr, 0x80000000u | (addr & 0xFFFu) | 0x0000F000u | ((func & 0x7u) << 16));
    for (uint32_t i = 0; i < 10000u; ++i) {
        if ((r32(mmio, kRegCsiAr) & 0x80000000u) == 0u) break;
    }
}

void rtl_csi_mod(uintptr_t mmio, uint32_t addr, uint32_t mask, uint32_t set, uint32_t func) {
    uint32_t v;
    if (rtl_csi_read(mmio, addr, func, &v)) rtl_csi_write(mmio, addr, (v & ~mask) | set, func);
}

void rtl_sleep_ms(abi::IoRing& ring, uint32_t ms) {
    int32_t sr = abi::kErrAgain;
    while (sr == abi::kErrAgain) {
        sr = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kSleep, 0, 0, 0, ms, 114));
    }
}

// Linux r8169_main.c:rtl_enable_rxdvgate + rtl_wait_txrx_fifo_empty
void rtl_enable_rxdvgate(abi::IoRing& ring, uintptr_t mmio) {
    w32(mmio, kRegMisc, r32(mmio, kRegMisc) | kMiscRxdvGate);
    rtl_sleep_ms(ring, 2u);
    for (uint32_t i = 0; i < 42u; ++i) {
        if ((r32(mmio, kRegTcr) & (1u << 11)) != 0u) break; // TXCFG_EMPTY
        rtl_sleep_ms(ring, 1u);
    }
    for (uint32_t i = 0; i < 42u; ++i) {
        if ((r8(mmio, kRegMcu) & 0x30u) == 0x30u) break; // TX_EMPTY | RX_EMPTY
        rtl_sleep_ms(ring, 1u);
    }
}

// The setup differs by chip version. The PCIe PHY values are only valid for the version they are listed for:
// others can take down the PCI Express link, and the machine with it.
enum class Setup : uint8_t { kBasic, kG, kH, kEp, kFp, k8125A, k8125B, k8125D, k8126A, k8127A };

inline bool rtl_is_8125_setup(Setup s) {
    return s >= Setup::k8125A;
}

struct EphyFix {
    uint8_t  reg;
    uint16_t mask, bits;
};

struct Chip {
    uint16_t xid;
    Setup setup;
    const char* name;
    const EphyFix* ephy;
    uint8_t ephy_count;
};

constexpr EphyFix kEphyG[] = {{0x00, 0x0008, 0x0000}, {0x0C, 0x3FF0, 0x0820}, {0x1E, 0x0000, 0x0001}, {0x19, 0x8000, 0x0000}};
constexpr EphyFix kEphyGu[] = {{0x00, 0x0008, 0x0000}, {0x0C, 0x3FF0, 0x0820}, {0x19, 0xFFFF, 0x7C00}, {0x1E, 0xFFFF, 0x20EB},
                               {0x0D, 0xFFFF, 0x1666}, {0x00, 0xFFFF, 0x10A3}, {0x06, 0xFFFF, 0xF050}, {0x04, 0x0000, 0x0010},
                               {0x1D, 0x4000, 0x0000}};
constexpr EphyFix kEphyH[] = {{0x1E, 0x0800, 0x0001}, {0x1D, 0x0000, 0x0800}, {0x05, 0xFFFF, 0x2089}, {0x06, 0xFFFF, 0x5881},
                              {0x04, 0xFFFF, 0x854A}, {0x01, 0xFFFF, 0x068B}};
constexpr EphyFix kEphyEp[] = {{0x00, 0x0000, 0x0080}, {0x0D, 0x0100, 0x0200}, {0x19, 0x8021, 0x0000}, {0x1E, 0x0000, 0x2000}};

template <size_t N>
constexpr Chip chip(uint16_t xid, Setup setup, const char* name, const EphyFix (&ephy)[N]) {
    return {xid, setup, name, ephy, static_cast<uint8_t>(N)};
}

constexpr Chip kChips[] = {
    chip(0x4C0, Setup::kG, "RTL8168G", kEphyG),
    chip(0x509, Setup::kG, "RTL8168GU", kEphyGu),
    {0x5C8, Setup::kG, "RTL8411B", nullptr, 0},
    chip(0x541, Setup::kH, "RTL8168H", kEphyH),
    chip(0x6C0, Setup::kH, "RTL8168M", kEphyH),
    chip(0x502, Setup::kEp, "RTL8168EP", kEphyEp),
    {0x54A, Setup::kFp, "RTL8168FP", nullptr, 0},
    {0x54B, Setup::kFp, "RTL8168FP", nullptr, 0},
    {0x609, Setup::k8125A, "RTL8125A", nullptr, 0},
    {0x641, Setup::k8125B, "RTL8125B", nullptr, 0},
    {0x688, Setup::k8125D, "RTL8125D", nullptr, 0},
    {0x689, Setup::k8125D, "RTL8125D", nullptr, 0},
    {0x68A, Setup::k8125D, "RTL8125CP", nullptr, 0},
    {0x649, Setup::k8126A, "RTL8126A", nullptr, 0},
    {0x64A, Setup::k8126A, "RTL8126A", nullptr, 0},
    {0x6C9, Setup::k8127A, "RTL8127A", nullptr, 0},
};

Chip rtl_identify(uint32_t xid, uint16_t pci_dev) {
    for (const Chip& c : kChips)
        if (c.xid == xid) return c;
    const uint16_t id = static_cast<uint16_t>(xid);
    if (pci_dev == abi::kPciDevRtl8125) return Chip{id, Setup::k8125D, "RTL8125 (unknown rev)", nullptr, 0};
    if (pci_dev == abi::kPciDevRtl8126) return Chip{id, Setup::k8126A, "RTL8126 (unknown rev)", nullptr, 0};
    if (pci_dev == abi::kPciDevRtl8127) return Chip{id, Setup::k8127A, "RTL8127 (unknown rev)", nullptr, 0};
    return (xid & 0x7C0u) >= 0x4C0u ? Chip{id, Setup::kG, "unknown, PCIe PHY left as it is", nullptr, 0}
                                    : Chip{id, Setup::kBasic, "before RTL8168G", nullptr, 0};
}

void rtl_ephy_init(uintptr_t mmio, const Chip& c) {
    for (uint32_t i = 0; i < c.ephy_count; ++i) {
        const EphyFix& e = c.ephy[i];
        uint16_t v;
        if (!rtl_ephy_read(mmio, e.reg, &v)) return;
        rtl_ephy_write(mmio, e.reg, static_cast<uint16_t>((v & ~e.mask) | e.bits));
    }
}

void rtl_clear8(uintptr_t mmio, uintptr_t reg, uint8_t bits) {
    w8(mmio, reg, static_cast<uint8_t>(r8(mmio, reg) & ~bits));
}

void rtl_aspm_clkreq_disable(uintptr_t mmio, Setup setup) {
    if (setup == Setup::kH) rtl_mac_ocp_modify(mmio, 0xE092u, 0x00FFu, 0u);
    if (rtl_is_8125_setup(setup)) rtl_clear8(mmio, kRegIntCfg0_8125, kIntCfg0ClkReqEn);
    rtl_clear8(mmio, kRegConfig2, 1u << 7); // ClkReqEn
    rtl_clear8(mmio, kRegConfig5, 1u << 0); // ASPM_en
}

// The management controller shares the MAC of the EP and FP chips.
void rtl_stop_cmac(abi::IoRing& ring, uintptr_t mmio) {
    rtl_clear8(mmio, kRegIbcr2, 0x01u);
    for (uint32_t i = 0; i < 100u && (r8(mmio, kRegIbisr0) & 0x20u) == 0u; ++i) rtl_sleep_ms(ring, 1u);
    w8(mmio, kRegIbisr0, static_cast<uint8_t>(r8(mmio, kRegIbisr0) | 0x20u));
    rtl_clear8(mmio, kRegIbcr0, 0x01u);
}

// Register values as in Linux r8169: rtl_hw_start_8168g, _8168h_1, _8168ep_3 and _8117.
void rtl_chip_setup(abi::IoRing& ring, uintptr_t mmio, const Chip& c, uint32_t pci_func) {
    const bool g = c.setup == Setup::kG, h = c.setup == Setup::kH, ep = c.setup == Setup::kEp, fp = c.setup == Setup::kFp;
    if (!g) rtl_ephy_init(mmio, c);
    if (ep || fp) rtl_stop_cmac(ring, mmio);
    rtl_set_fifo_size(mmio, 0x08u, 0x10u, 0x02u, 0x06u);
    rtl_eri_write_mask(mmio, 0xCCu, 0x1u, ep || fp ? 0x2Fu : 0x38u); // pause thresholds
    rtl_eri_write_mask(mmio, 0xD0u, 0x1u, ep || fp ? 0x5Fu : 0x48u);
    rtl_csi_mod(mmio, 0x070Cu, 0xFF000000u, 0x27u << 24, pci_func); // ASPM entry latency: L0s 7 us, L1 16 us
    rtl_reset_packet_filter(mmio);
    if (h) rtl_eri_set_bits(mmio, 0xDCu, 0x001Cu);
    if (fp) rtl_eri_set_bits(mmio, 0xD4u, 0x0010u);
    if (g) rtl_eri_write_mask(mmio, 0x2F8u, 0x3u, 0x1D8Fu);
    else rtl_eri_write_mask(mmio, 0x5F0u, 0x3u, 0x4F87u);
    w32(mmio, kRegMisc, r32(mmio, kRegMisc) & ~kMiscRxdvGate);
    rtl_eri_write_mask(mmio, 0xC0u, 0x3u, 0x0000u);
    rtl_eri_write_mask(mmio, 0xB8u, 0x3u, 0x0000u);
    if (g || ep) rtl_eri_write(mmio, 0x2FCu, (rtl_eri_read(mmio, 0x2FCu) & ~0x06u) | 0x01u);
    if (!g) {
        rtl_clear8(mmio, kRegDllpr, (1u << 6) | (1u << 7)); // PFM_EN, TX_10M_PS_EN
        rtl_clear8(mmio, kRegMisc1, 1u << 6);               // PFM_D3COLD_EN
    }
    if (!ep) rtl_eri_clear_bits(mmio, 0x1B0u, 1u << 12);
    rtl_clear8(mmio, kRegConfig3, 1u << 1); // Rdy_to_L23
    if (g) rtl_ephy_init(mmio, c);
    if (ep) {
        rtl_mac_ocp_modify(mmio, 0xD3E2u, 0x0FFFu, 0x0271u);
        rtl_mac_ocp_modify(mmio, 0xD3E4u, 0x00FFu, 0x0000u);
        rtl_mac_ocp_modify(mmio, 0xE860u, 0x0000u, 0x0080u);
    }
    if (h || fp) {
        rtl_mac_ocp_modify(mmio, 0xE056u, 0x00F0u, 0x0000u);
        if (h) {
            rtl_mac_ocp_modify(mmio, 0xE052u, 0x6000u, 0x8008u);
            rtl_mac_ocp_modify(mmio, 0xE0D6u, 0x01FFu, 0x017Fu);
        } else {
            rtl_mac_ocp_write(mmio, 0xEA80u, 0x0003u);
            rtl_mac_ocp_modify(mmio, 0xE052u, 0x0000u, 0x0009u);
        }
        rtl_mac_ocp_modify(mmio, 0xD420u, 0x0FFFu, 0x047Fu);
        rtl_mac_ocp_write(mmio, 0xE63Eu, 0x0001u);
        rtl_mac_ocp_write(mmio, 0xE63Eu, 0x0000u);
        rtl_mac_ocp_write(mmio, 0xC094u, 0x0000u);
        rtl_mac_ocp_write(mmio, 0xC09Eu, 0x0000u);
    }
}

// Linux r8169_main.c:rtl_hw_start_8125 + rtl_hw_start_8125_common / _8126a / _8127a.
void rtl_hw_start_8125(uintptr_t mmio, Setup setup, uint32_t pci_func) {
    w8(mmio, kRegIntCfg0_8125, 0x00u);

    // Disable interrupt coalescing timers.
    const uintptr_t coal_end = (setup == Setup::k8125B || setup == Setup::k8126A) ? 0xA80u : 0xB00u;
    for (uintptr_t off = 0xA00u; off < coal_end; off += 4u) w32(mmio, off, 0u);
    if (setup == Setup::k8125B || setup == Setup::k8126A || setup == Setup::k8127A) {
        w16(mmio, kRegIntCfg1_8125, 0x0000u);
    }

    // RTL8126A: rtl_disable_zrxdc_timeout (RTL_GEN3_RELATED_OFF = 0x0890, clear bit 0).
    if (setup == Setup::k8126A) rtl_csi_mod(mmio, 0x0890u, 0x1u, 0x0u, pci_func);
    // rtl_set_def_aspm_entry_latency: L0s 7 us, L1 16 us.
    rtl_csi_mod(mmio, 0x070Cu, 0xFF000000u, 0x27u << 24, pci_func);
    rtl_mac_ocp_modify(mmio, 0xEA84u, 0u, 0x0003u); // enable extended tally counter

    // rtl_hw_start_8125_common
    rtl_clear8(mmio, kRegConfig3, 1u << 1); // rtl_pcie_state_l2l3_disable (Rdy_to_L23)
    w16(mmio, 0x382u, 0x221Bu);
    w32(mmio, kRegRssCtrl8125, 0u);
    w16(mmio, kRegQNumCtrl8125, 0u);
    rtl_clear8(mmio, kRegDescMode8125, 0x02u); // keep 16-byte C+ RX descriptor format
    rtl_mac_ocp_modify(mmio, 0xD40Au, 0x0010u, 0x0000u); // disable UPS
    rtl_clear8(mmio, kRegConfig1, 0x10u);
    rtl_mac_ocp_write(mmio, 0xC140u, 0xFFFFu);
    rtl_mac_ocp_write(mmio, 0xC142u, 0xFFFFu);
    rtl_mac_ocp_modify(mmio, 0xD3E2u, 0x0FFFu, 0x03A9u);
    rtl_mac_ocp_modify(mmio, 0xD3E4u, 0x00FFu, 0x0000u);
    rtl_mac_ocp_modify(mmio, 0xE860u, 0x0000u, 0x0080u);
}

void rtl_write_mac(uintptr_t mmio, uint32_t lo, uint16_t hi) {
    w8(mmio, kRegCr9346, kCr9346Unlock);
    w32(mmio, kRegMac4, hi);
    (void)r32(mmio, kRegMac4);
    w32(mmio, kRegMac0, lo);
    (void)r32(mmio, kRegMac0);
    w8(mmio, kRegCr9346, kCr9346Normal);
}

// The factory address is in a backup register from RTL8168G on (ERI 0xE0/0xE4) and RTL8125 on (MMIO 0x19E0);
// the chip may have lost the working copy.
bool rtl_read_mac(uintptr_t mmio, bool has_eri_backup, bool is_8125, uint8_t* mac) {
    uint32_t lo = r32(mmio, kRegMac0);
    uint16_t hi = r16(mmio, kRegMac4);
    if (is_8125 || has_eri_backup) {
        const uint32_t blo = is_8125 ? r32(mmio, kRegMac0Bkp8125) : rtl_eri_read(mmio, 0xE0u);
        const uint16_t bhi = is_8125 ? r16(mmio, kRegMac0Bkp8125 + 4u)
                                     : static_cast<uint16_t>(rtl_eri_read(mmio, 0xE4u));
        const uint8_t bmac[6] = {
            static_cast<uint8_t>(blo), static_cast<uint8_t>(blo >> 8),
            static_cast<uint8_t>(blo >> 16), static_cast<uint8_t>(blo >> 24),
            static_cast<uint8_t>(bhi), static_cast<uint8_t>(bhi >> 8),
        };
        if (nic_mac_valid(bmac) && (blo != lo || bhi != hi)) {
            lo = blo, hi = bhi;
            rtl_write_mac(mmio, lo, hi);
        }
    }
    for (uint32_t i = 0; i < 4u; ++i) mac[i] = static_cast<uint8_t>(lo >> (i * 8u));
    for (uint32_t i = 0; i < 2u; ++i) mac[4u + i] = static_cast<uint8_t>(hi >> (i * 8u));
    return nic_mac_valid(mac);
}

// Linux r8169_main.c:rtl_hw_init_8125 — exits OOB mode and initializes the link-list shared FIFO on 8125/8126/8127.
void rtl_hw_init_8125(abi::IoRing& ring, uintptr_t mmio) {
    rtl_enable_rxdvgate(ring, mmio);
    w8(mmio, kRegCmd, static_cast<uint8_t>(r8(mmio, kRegCmd) & ~(kCmdTe | kCmdRe)));
    rtl_sleep_ms(ring, 1u);
    w8(mmio, kRegMcu, static_cast<uint8_t>(r8(mmio, kRegMcu) & ~(1u << 7))); // clear NOW_IS_OOB
    rtl_mac_ocp_modify(mmio, 0xE8DEu, static_cast<uint16_t>(1u << 14), 0u);
    rtl_wait_ll_share_fifo_ready(mmio);
    rtl_mac_ocp_write(mmio, 0xC0AAu, 0x07D0u);
    rtl_mac_ocp_write(mmio, 0xC0A6u, 0x0150u);
    rtl_mac_ocp_write(mmio, 0xC01Eu, 0x5555u);
    rtl_wait_ll_share_fifo_ready(mmio);
}

// Linux r8169_main.c:rtl_hw_init_8168g — exits OOB mode and initializes the link-list shared FIFO.
void rtl_hw_init_8168g(abi::IoRing& ring, uintptr_t mmio) {
    rtl_enable_rxdvgate(ring, mmio);
    w8(mmio, kRegCmd, static_cast<uint8_t>(r8(mmio, kRegCmd) & ~(kCmdTe | kCmdRe)));
    rtl_sleep_ms(ring, 1u);
    w8(mmio, kRegMcu, static_cast<uint8_t>(r8(mmio, kRegMcu) & ~(1u << 7))); // clear NOW_IS_OOB
    rtl_mac_ocp_modify(mmio, 0xE8DEu, static_cast<uint16_t>(1u << 14), 0u);
    rtl_wait_ll_share_fifo_ready(mmio);
    rtl_mac_ocp_modify(mmio, 0xE8DEu, 0u, static_cast<uint16_t>(1u << 15));
    rtl_wait_ll_share_fifo_ready(mmio);
}

inline uintptr_t rtl_rx_buf_va(const Rtl8111Dev* d, uint32_t idx) {
    return (idx < 128u) ? (d->pkt_va + static_cast<uintptr_t>(idx) * kRxBufStride)
                        : (d->pkt2_va + static_cast<uintptr_t>(idx - 128u) * kRxBufStride);
}

inline uint64_t rtl_rx_buf_pa(const Rtl8111Dev* d, uint32_t idx) {
    return (idx < 128u) ? (d->pkt_pa + static_cast<uint64_t>(idx) * kRxBufStride)
                        : (d->pkt2_pa + static_cast<uint64_t>(idx - 128u) * kRxBufStride);
}

inline void rtl_tx_doorbell(const Rtl8111Dev* d) {
    if (d->is_8125) w16(d->mmio, kRegTpPoll8125, 1u); // BIT(0)
    else w8(d->mmio, kRegTpPoll, kTpPollNpq);
}

inline uint32_t rtl_read_isr(const Rtl8111Dev* d) {
    return d->is_8125 ? r32(d->mmio, kRegIsr8125) : r16(d->mmio, kRegIsr);
}

inline void rtl_ack_isr(const Rtl8111Dev* d, uint32_t bits) {
    if (d->is_8125) w32(d->mmio, kRegIsr8125, bits);
    else w16(d->mmio, kRegIsr, static_cast<uint16_t>(bits));
}

bool rtl_wait_tx_slot(const Rtl8111Dev* d, volatile RtlDesc* txd, uint32_t idx) {
    if ((abi::le32_to_cpu(txd[idx].opts1) & kDescOwn) == 0u) return true;
    rtl_tx_doorbell(d); // ring full: the doorbell for the queued frames may have been dropped
    for (uint32_t spin = 0; spin < 100000u; ++spin) {
        if ((abi::le32_to_cpu(txd[idx].opts1) & kDescOwn) == 0u) {
            nic_mb();
            return true;
        }
    }
    nic_mb();
    return (abi::le32_to_cpu(txd[idx].opts1) & kDescOwn) == 0u;
}

// The RTL8168 drops TxPoll doorbells written while it is still sending a close burst; ring it again whenever a
// frame completes with more queued (as Linux r8169 does on TX completion).
void rtl8111_tx_poll(NicDev* self) {
    auto* d = reinterpret_cast<Rtl8111Dev*>(self);
    auto* txd = reinterpret_cast<volatile RtlDesc*>(d->txq_va);
    bool completed = false;
    while (d->tx_inflight != 0 && (abi::le32_to_cpu(txd[d->tx_dirty].opts1) & kDescOwn) == 0u) {
        d->tx_dirty = (d->tx_dirty + 1u) & (kTxRingSize - 1u);
        --d->tx_inflight;
        completed = true;
    }
    if (completed && d->tx_inflight != 0) rtl_tx_doorbell(d);
}

void rtl8111_tx_kick(NicDev* self) {
    auto* d = reinterpret_cast<Rtl8111Dev*>(self);
    if (!d->tx_need_kick) return;
    nic_dma_wmb();
    if ((r8(d->mmio, kRegCmd) & (kCmdRe | kCmdTe)) != (kCmdRe | kCmdTe)) {
        w8(d->mmio, kRegCmd, static_cast<uint8_t>(kCmdRe | kCmdTe));
    }
    rtl_tx_doorbell(d);
    d->tx_need_kick = false;
}

void rtl8111_rx_kick(NicDev* self) {
    auto* d = reinterpret_cast<Rtl8111Dev*>(self);
    if (!d->rx_need_check) return;
    d->rx_need_check = false;
    nic_dma_wmb();
    const uint32_t isr = rtl_read_isr(d);
    if ((isr & (kIrqRdu | kIrqFovw)) != 0u) {
        ++d->base.rx_overflows;
        rtl_ack_isr(d, isr & (kIrqRdu | kIrqFovw));
    }
}

bool rtl_submit_tx(Rtl8111Dev* d, uint64_t buf_pa, size_t frame_len, bool wait_done) {
    auto* txd = reinterpret_cast<volatile RtlDesc*>(d->txq_va);
    const uint32_t idx = d->tx_cur;
    const uint32_t eor = (idx + 1u == kTxRingSize) ? kDescEor : 0u;
    if (!rtl_wait_tx_slot(d, txd, idx)) return false;
    rtl8111_tx_poll(&d->base); // retire completed descriptors, including the one reused here
    txd[idx].addr  = abi::cpu_to_le64(buf_pa);
    txd[idx].opts2 = 0u;
    nic_dma_wmb();
    txd[idx].opts1 = abi::cpu_to_le32(kDescOwn | kDescFs | kDescLs | eor |
                                      (static_cast<uint32_t>(frame_len) & kDescLenMask));
    d->tx_cur = (idx + 1u) & (kTxRingSize - 1u);
    ++d->tx_inflight;
    d->tx_need_kick = true;
    if (wait_done) {
        rtl8111_tx_kick(&d->base);
        bool done = false;
        for (uint32_t spin = 0; spin < 200000u; ++spin) {
            if ((abi::le32_to_cpu(txd[idx].opts1) & kDescOwn) == 0u) {
                done = true;
                break;
            }
        }
        nic_dma_rmb();
        return done;
    }
    return true;
}

bool rtl8111_tx_frame_iov(NicDev* self, abi::IoRing& /*ring*/,
                          const uint8_t* hdr, size_t hdr_len,
                          const uint8_t* p1, size_t len1,
                          const uint8_t* p2, size_t len2,
                          const TxOffload* /*offload*/) {
    auto* d = reinterpret_cast<Rtl8111Dev*>(self);
    const size_t total = hdr_len + len1 + len2;
    if (total == 0 || total > 1514u) return false;
    auto* txd = reinterpret_cast<volatile RtlDesc*>(d->txq_va);
    const uint32_t idx = d->tx_cur;
    if (!rtl_wait_tx_slot(d, txd, idx)) return false;
    const uintptr_t off = static_cast<uintptr_t>(idx) * kTxBufStride;
    auto* dst = reinterpret_cast<uint8_t*>(d->tx_pkt_va + off);
    uint8_t* p = dst;
    if (hdr_len) { nic_fast_copy(p, hdr, hdr_len); p += hdr_len; }
    if (len1)    { nic_fast_copy(p, p1, len1);     p += len1; }
    if (len2)    { nic_fast_copy(p, p2, len2);     p += len2; }
    size_t tx_len = total;
    if (tx_len < 60u) {
        __builtin_memset(p, 0, 60u - tx_len);
        tx_len = 60u;
    }
    return rtl_submit_tx(d, d->tx_pkt_pa + static_cast<uint64_t>(off), tx_len, false);
}

void rtl8111_tx_frame(NicDev* self, abi::IoRing& ring, const uint8_t* frame, size_t frame_len) {
    (void)rtl8111_tx_frame_iov(self, ring, frame, frame_len, nullptr, 0, nullptr, 0, nullptr);
}

bool rtl8111_tx_frame_direct(NicDev* self, abi::IoRing& ring, uint32_t shm_id, uint32_t shm_off, size_t frame_len) {
    auto* d = reinterpret_cast<Rtl8111Dev*>(self);
    if (shm_id == 0 || frame_len < 60u || frame_len > 1514u) return false;
    uint64_t payload_pa = 0;
    abi::Sqe pin = usr::make_sqe(abi::OpCode::kDmaAlloc, shm_id, 0, static_cast<uint32_t>(frame_len), 1, 113);
    pin.offset = shm_off;
    pin.aux[0] = reinterpret_cast<uintptr_t>(&payload_pa);
    if (usr::ring_call(ring, pin) != 0 || payload_pa == 0) return false;
    return rtl_submit_tx(d, payload_pa, frame_len, true);
}

bool rtl8111_rx_has_pending(const NicDev* self) {
    const auto* d = reinterpret_cast<const Rtl8111Dev*>(self);
    const auto* rxd = reinterpret_cast<const volatile RtlDesc*>(d->rxq_va);
    return (abi::le32_to_cpu(rxd[d->rx_cur].opts1) & kDescOwn) == 0u;
}

void rtl8111_rx_repost(NicDev* self, uint32_t token);

bool rtl8111_rx_pop(NicDev* self, const volatile uint8_t** frame_out, uint32_t* len_out, uint32_t* token_out) {
    auto* d = reinterpret_cast<Rtl8111Dev*>(self);
    auto* rxd = reinterpret_cast<volatile RtlDesc*>(d->rxq_va);
    for (uint32_t tries = 0; tries < d->rx_ring_size; ++tries) {
        const uint32_t idx = d->rx_cur;
        const uint32_t o1 = abi::le32_to_cpu(rxd[idx].opts1);
        if ((o1 & kDescOwn) != 0u) return false;
        nic_dma_rmb();
        d->rx_cur = (idx + 1u) & (d->rx_ring_size - 1u);
        uint32_t plen = o1 & kDescLenMask;
        if ((o1 & (kDescRxRes | kDescRxCrc)) != 0u || plen < 18u || plen > kRxBufStride) {
            rtl8111_rx_repost(self, idx);
            continue;
        }
        plen -= 4u; // Strip 4-byte Ethernet FCS
        if (plen > kRxBufStride - 4u) plen = kRxBufStride - 4u;
        // Hardware RxChkSum: bits 18:17 = TCP/UDP protocol detected, bits 16:14 = IP/UDP/TCP csum fail.
        const uint32_t proto_bits = (o1 >> 17) & 3u;
        d->base.rx_csum_ok = (proto_bits == 1u || proto_bits == 2u) && ((o1 & (7u << 14)) == 0u);
        const uintptr_t buf_va = rtl_rx_buf_va(d, idx);
        *frame_out = reinterpret_cast<const volatile uint8_t*>(buf_va);
        *len_out   = plen;
        *token_out = idx;
        return true;
    }
    return false;
}

void rtl8111_rx_repost(NicDev* self, uint32_t token) {
    auto* d = reinterpret_cast<Rtl8111Dev*>(self);
    if (token >= d->rx_ring_size) return;
    auto* rxd = reinterpret_cast<volatile RtlDesc*>(d->rxq_va);
    const uint32_t eor = (token + 1u == d->rx_ring_size) ? kDescEor : 0u;
    rxd[token].opts2 = 0u;
    nic_dma_wmb();
    rxd[token].opts1 = abi::cpu_to_le32(kDescOwn | eor | kRxBufStride);
    d->rx_need_check = true;
    ++d->base.rx_reposted;
}

int32_t rtl8111_set_promisc(NicDev* self, abi::IoRing&, bool on) {
    constexpr uint32_t kAcceptAllPhys = 1u << 0;
    auto* d = reinterpret_cast<Rtl8111Dev*>(self);
    const uintptr_t mmio = d->mmio;
    const uint32_t rcr = r32(mmio, kRegRcr);
    if (rcr == ~0u) return abi::kErrIo;
    w32(mmio, kRegRcr, on ? rcr | kAcceptAllPhys : rcr & ~kAcceptAllPhys);
    const bool ok = ((r32(mmio, kRegRcr) & kAcceptAllPhys) != 0) == on;
    if (ok) d->promisc = on;
    return ok ? abi::kErrOk : abi::kErrIo;
}

void rtl8111_hw_start(Rtl8111Dev& d, abi::IoRing& ring, const Chip& chip) {
    const bool is_8125 = d.is_8125;
    const bool is_8168g_up = chip.setup != Setup::kBasic;

    auto* txd = reinterpret_cast<volatile RtlDesc*>(d.txq_va);
    auto* rxd = reinterpret_cast<volatile RtlDesc*>(d.rxq_va);
    for (uint32_t i = 0; i < kTxRingSize; ++i) {
        const uint32_t eor = (i + 1u == kTxRingSize) ? kDescEor : 0u;
        txd[i].opts1 = abi::cpu_to_le32(eor);
        txd[i].opts2 = 0u;
        txd[i].addr  = 0u;
    }
    for (uint32_t i = 0; i < d.rx_ring_size; ++i) {
        const uint32_t eor = (i + 1u == d.rx_ring_size) ? kDescEor : 0u;
        rxd[i].addr  = abi::cpu_to_le64(rtl_rx_buf_pa(&d, i));
        rxd[i].opts2 = 0u;
        rxd[i].opts1 = abi::cpu_to_le32(kDescOwn | eor | kRxBufStride);
    }
    d.tx_cur = d.tx_dirty = d.tx_inflight = d.rx_cur = 0;
    d.tx_need_kick = d.rx_need_check = false;
    nic_mb();

    w8(d.mmio, kRegCr9346, kCr9346Unlock);
    if (is_8168g_up) rtl_aspm_clkreq_disable(d.mmio, chip.setup);
    w16(d.mmio, kRegCPlusCmd, static_cast<uint16_t>((r16(d.mmio, kRegCPlusCmd) & ((1u << 13) | 0x3u)) | (1u << 5)));
    if (is_8125) {
        w16(d.mmio, kRegEeeTxIdle8125, 1500u + 14u + 0x20u);
        w8(d.mmio, kRegMtps, 0x27u);
        rtl_hw_start_8125(d.mmio, chip.setup, d.pci_func);
    } else {
        if (chip.setup == Setup::kH) rtl_mac_ocp_write(d.mmio, 0xE048u, 1500u + 14u + 0x20u);
        w8(d.mmio, kRegMtps, is_8168g_up ? 0x27u : 0x3Bu);
        if (is_8168g_up) rtl_chip_setup(ring, d.mmio, chip, d.pci_func);
        w16(d.mmio, kRegIntrMit, 0x0000u);
    }
    if (is_8168g_up) rtl_mac_ocp_modify(d.mmio, 0xC0ACu, 0u, 0x1F80u);
    w16(d.mmio, kRegRms, static_cast<uint16_t>(kRxBufStride));

    w32(d.mmio, kRegTnpdsHi, static_cast<uint32_t>(d.txq_pa >> 32));
    w32(d.mmio, kRegTnpdsLo, static_cast<uint32_t>(d.txq_pa & 0xFFFFFFFFULL));
    w32(d.mmio, kRegThpdsHi, 0u);
    w32(d.mmio, kRegThpdsLo, 0u);
    w32(d.mmio, kRegRdsarHi, static_cast<uint32_t>(d.rxq_pa >> 32));
    w32(d.mmio, kRegRdsarLo, static_cast<uint32_t>(d.rxq_pa & 0xFFFFFFFFULL));

    w8(d.mmio, kRegCr9346, kCr9346Normal);
    (void)r8(d.mmio, kRegCmd);

    w8(d.mmio, kRegCmd, static_cast<uint8_t>(kCmdRe | kCmdTe));
    w32(d.mmio, kRegRcr, d.rcr_base);
    w32(d.mmio, kRegTcr, (3u << 24) | (7u << 8) | (is_8168g_up ? (1u << 7) : 0u));
    w32(d.mmio, kRegMar4, 0xFFFFFFFFu);
    w32(d.mmio, kRegMar0, 0xFFFFFFFFu);
    w32(d.mmio, kRegRcr, (r32(d.mmio, kRegRcr) & ~0x3Fu) | 0x0Eu | (d.promisc ? 1u : 0u));
    if (is_8125) {
        w32(d.mmio, kRegMisc, r32(d.mmio, kRegMisc) & ~kMiscRxdvGate);
    }
    // A previous OS can leave the RTL8168GU PHY powered down across a warm boot.
    if (is_8125 || chip.xid == 0x509u) {
        uint16_t bmcr = 0;
        if (rtl_gphy_ocp_read(d.mmio, 0xA400u, &bmcr) && bmcr != 0xFFFFu && ((bmcr & 0x0800u) != 0u || (bmcr & 0x1000u) == 0u)) {
            rtl_gphy_ocp_write(d.mmio, 0xA400u, static_cast<uint16_t>((bmcr & ~0x0800u) | 0x1200u));
        }
    }

    constexpr uint32_t kIrqMask = kIrqRok | kIrqTok | kIrqRdu | kIrqFovw;
    if (is_8125) {
        w32(d.mmio, kRegIsr8125, 0xFFFFFFFFu);
        w32(d.mmio, kRegImr8125, kIrqMask);
    } else {
        w16(d.mmio, kRegIsr, 0xFFFFu);
        w16(d.mmio, kRegImr, static_cast<uint16_t>(kIrqMask));
    }
}

void rtl8111_suspend(NicDev* self, abi::IoRing& ring) {
    auto* d = reinterpret_cast<Rtl8111Dev*>(self);
    if (d->is_8125) {
        w32(d->mmio, kRegImr8125, 0u);
        w32(d->mmio, kRegIsr8125, 0xFFFFFFFFu);
        rtl_enable_rxdvgate(ring, d->mmio);
    } else {
        w16(d->mmio, kRegImr, 0u);
        w16(d->mmio, kRegIsr, 0xFFFFu);
    }
    w8(d->mmio, kRegCmd, 0u);
    nic_mb();
}

bool rtl8111_resume(NicDev* self, abi::IoRing& ring) {
    auto* d = reinterpret_cast<Rtl8111Dev*>(self);
    const Chip chip = rtl_identify(d->xid, d->pci_dev);
    const bool is_8168g_up = chip.setup != Setup::kBasic;
    uint16_t cmd = 0;
    if (!usr::pci_cfg_read16(ring, self->unit, abi::kPciRegCommand, &cmd) || cmd == 0xFFFFu || !(cmd & abi::kPciCmdMemSpace)) {
        usr::KlogLine(ring).s("rtl8111: resume MMIO unavailable, PCI command ").x(cmd, 4);
        return false;
    }
    w32(d->mmio, kRegRcr, d->rcr_base);
    if (d->is_8125) {
        w32(d->mmio, kRegImr8125, 0u);
        w32(d->mmio, kRegIsr8125, 0xFFFFFFFFu);
        rtl_hw_init_8125(ring, d->mmio);
    } else {
        w16(d->mmio, kRegImr, 0u);
        w16(d->mmio, kRegIsr, 0xFFFFu);
        if (chip.setup == Setup::kEp || chip.setup == Setup::kFp) rtl_stop_cmac(ring, d->mmio);
        if (is_8168g_up) rtl_hw_init_8168g(ring, d->mmio);
    }
    w8(d->mmio, kRegCmd, kCmdRst);
    for (uint32_t spin = 0; spin < 100000u; ++spin) {
        if ((r8(d->mmio, kRegCmd) & kCmdRst) == 0u) break;
        nic_mb();
    }
    if (r8(d->mmio, kRegCmd) & kCmdRst) {
        usr::KlogLine(ring).s("rtl8111: resume reset timed out");
        return false;
    }

    // S3 can return the device in D0 with bus mastering still disabled by
    // the D3 transition. Request DMA after reset, just as at initial probe.
    const uint16_t before = cmd;
    usr::pci_dma_on(ring, self->unit);
    if (!usr::pci_cfg_read16(ring, self->unit, abi::kPciRegCommand, &cmd) || cmd == 0xFFFFu || !(cmd & abi::kPciCmdBusMaster)) {
        usr::KlogLine(ring).s("rtl8111: resume DMA unavailable, PCI command ").x(cmd, 4);
        return false;
    }
    // Recover the receive filter if firmware lost the station address.
    const auto* mac = self->mac;
    const uint32_t lo = mac[0] | (mac[1] << 8) | (mac[2] << 16) | (uint32_t{mac[3]} << 24);
    const uint16_t hi = static_cast<uint16_t>(mac[4] | (mac[5] << 8));
    if (r32(d->mmio, kRegMac0) != lo || r16(d->mmio, kRegMac4) != hi) rtl_write_mac(d->mmio, lo, hi);
    rtl8111_hw_start(*d, ring, chip);
    const uint8_t state = r8(d->mmio, kRegCmd);
    const bool ready = state != 0xFFu && (state & (kCmdRe | kCmdTe)) == (kCmdRe | kCmdTe) &&
                       r32(d->mmio, kRegMac0) == lo && r16(d->mmio, kRegMac4) == hi &&
                       r32(d->mmio, kRegRdsarLo) == static_cast<uint32_t>(d->rxq_pa) &&
                       r32(d->mmio, kRegTnpdsLo) == static_cast<uint32_t>(d->txq_pa);
    usr::KlogLine(ring).s("rtl8111: resume PCI command ").x(before, 4).s(" -> ").x(cmd, 4)
        .s(" MAC command ").x(state, 2).s(ready ? " ready" : " readback failed");
    return ready;
}

void rtl8111_ack_irq(NicDev* self) {
    auto* d = reinterpret_cast<Rtl8111Dev*>(self);
    const uint32_t isr = rtl_read_isr(d);
    if ((isr & (kIrqRdu | kIrqFovw)) != 0u) ++d->base.rx_overflows;
    if (isr != 0u) rtl_ack_isr(d, isr); // Write-1-to-clear
}

// RTL8169/8110 and the RTL8168B, RTL8101E/8102E/8103E and RTL8401 families are run on INTx, as Linux r8169
// does: their MSI delivery is unreliable.
bool rtl_msi_unreliable(uint32_t tcr) {
    const uint32_t xid = (tcr >> 20) & 0xfcfu;
    switch (xid & 0xfc8u) {
    case 0x008u: case 0x040u: case 0x100u: case 0x180u: case 0x980u: return true;
    default: break;
    }
    switch (xid & 0x7c8u) {
    case 0x380u: case 0x348u: case 0x248u: case 0x340u: return true;
    default: break;
    }
    switch (xid & 0x7cfu) {
    case 0x349u: case 0x249u: case 0x240u: return true;
    default: return false;
    }
}

bool rtl8111_link_up(NicDev* self) {
    auto* d = reinterpret_cast<Rtl8111Dev*>(self);
    const bool up = (r8(d->mmio, kRegPhyStatus) & 0x02u) != 0u;
    if (up && (r8(d->mmio, kRegCmd) & (kCmdRe | kCmdTe)) != (kCmdRe | kCmdTe)) {
        // RTL8125/8126/8127 can clear RE|TE across a no-link -> link-up transition.
        w8(d->mmio, kRegCmd, static_cast<uint8_t>(kCmdRe | kCmdTe));
        if (d->is_8125) w32(d->mmio, kRegMisc, r32(d->mmio, kRegMisc) & ~kMiscRxdvGate);
    }
    return up;
}

} // namespace

NicDev* probe_rtl8111_pci(abi::IoRing& ring, const abi::PciDevInfo& pinfo) {
    // BAR0 = I/O; registers are memory-mapped at BAR2 (RTL8111/8168) or BAR1 (RTL8169).
    const uintptr_t mmio = abi::pci_bar_va(pinfo, 2) ? abi::pci_bar_va(pinfo, 2) : abi::pci_bar_va(pinfo, 1);
    if (mmio == 0) return nullptr;

    NicProbe<Rtl8111Dev> probe(ring);
    if (!probe.dev) return nullptr;
    Rtl8111Dev& d = *probe.dev;
    d.mmio = mmio;

    const uint32_t xid = (r32(d.mmio, kRegTcr) >> 20) & 0x7CFu;
    const Chip chip = rtl_identify(xid, pinfo.device);
    const bool is_8125 = rtl_is_8125_setup(chip.setup);
    const bool is_8168g_up = chip.setup != Setup::kBasic;
    d.is_8125 = is_8125;
    const char* drv_name = (pinfo.device == abi::kPciDevRtl8127) ? "rtl8127"
                         : (pinfo.device == abi::kPciDevRtl8126) ? "rtl8126"
                         : (pinfo.device == abi::kPciDevRtl8125) ? "rtl8125"
                                                                 : "rtl8111";
    // Before the setup, so that it is known when the machine does not survive it.
    usr::KlogLine(ring).s(drv_name).s(": chip ").x(xid).s(" ").s(chip.name);
    const uint32_t rcr_base = is_8125
                            ? ((8u << 27) | (7u << 8) | (chip.setup == Setup::k8125A ? 0u : (1u << 11))) // RX_FETCH_DFLT_8125|RX_DMA_BURST[|RX_PAUSE_SLOT_ON]
                            : (is_8168g_up
                               ? ((1u << 15) | (1u << 14) | (7u << 8) | (1u << 11)) // RX128_INT_EN|RX_MULTI_EN|RX_DMA_BURST|RX_EARLY_OFF
                               : ((7u << 13) | (7u << 8)));

    // 1. Match Linux r8169_main.c:rtl_init_one + rtl_hw_initialize + rtl_hw_reset.
    w32(d.mmio, kRegRcr, rcr_base);
    if (is_8125) {
        w32(d.mmio, kRegImr8125, 0x00000000u);
        w32(d.mmio, kRegIsr8125, 0xFFFFFFFFu);
    } else {
        w16(d.mmio, kRegImr, 0x0000u);
        w16(d.mmio, kRegIsr, 0xFFFFu);
    }
    if (chip.setup == Setup::kEp || chip.setup == Setup::kFp) rtl_stop_cmac(ring, d.mmio);
    if (is_8125) rtl_hw_init_8125(ring, d.mmio);
    else if (is_8168g_up) rtl_hw_init_8168g(ring, d.mmio);
    w8(d.mmio, kRegCmd, kCmdRst);
    for (uint32_t spin = 0; spin < 100000u; ++spin) {
        if ((r8(d.mmio, kRegCmd) & kCmdRst) == 0u) break;
        nic_mb();
    }
    usr::pci_dma_on(ring, pinfo);

    // 2. Read the factory MAC address.
    if (!rtl_read_mac(d.mmio, is_8168g_up && !is_8125, is_8125, d.base.mac)) {
        usr::KlogLine(ring).s(drv_name).s(": no valid MAC address");
    }

    // 3. Allocate 256-byte-aligned RX/TX rings and packet pools. One DMA allocation holds 128 RX buffers;
    //    a second one doubles the ring where the address space allows.
    d.rxq_va    = nic_dma_alloc(&d.base, ring, 4096u, &d.rxq_pa);
    d.txq_va    = nic_dma_alloc(&d.base, ring, 4096u, &d.txq_pa);
    d.tx_pkt_va = nic_dma_alloc(&d.base, ring, kTxRingSize * kTxBufStride, &d.tx_pkt_pa);
    if (!d.rxq_va || !d.txq_va || !d.tx_pkt_va) return nullptr;
#if __SIZEOF_POINTER__ == 8 && !defined(__sparc__)
    d.rx_ring_size = 128u;
#else
    d.rx_ring_size = 32u;
#endif
    while (!(d.pkt_va = nic_dma_alloc(&d.base, ring, d.rx_ring_size * kRxBufStride, &d.pkt_pa))) {
        if (d.rx_ring_size <= 16u) return nullptr;
        d.rx_ring_size /= 2u;
    }
    if (d.rx_ring_size == 128u) {
        d.pkt2_va = nic_dma_alloc(&d.base, ring, 128u * kRxBufStride, &d.pkt2_pa);
        if (d.pkt2_va) d.rx_ring_size = 256u;
    }

    d.xid = xid;
    d.pci_dev = pinfo.device;
    d.pci_func = pinfo.func;
    d.rcr_base = rcr_base;
    // 4-6. Initialize rings, chip registers, and RX/TX interrupts.
    rtl8111_hw_start(d, ring, chip);

    uint32_t irq = pinfo.irq;
    if (!is_8125 && rtl_msi_unreliable(r32(d.mmio, kRegTcr))) {
        abi::Sqe isq = usr::make_sqe(abi::OpCode::kDevMap, 0, 0, 0, abi::kDevMapPciIntx, 103);
        isq.aux[0] = abi::pci_encode_bdf(pinfo.bus, pinfo.slot, pinfo.func);
        const int32_t r = usr::ring_call(ring, isq);
        if (r > 0) irq = static_cast<uint32_t>(r);
    }
    nic_claim_irq(&d.base, ring, irq);

    d.base.name                = drv_name;
    d.base.rx_ring_size        = d.rx_ring_size;
    d.base.needs_rx_poll_sleep = true;
    d.base.offloads            = kNicOffloadRxCsum;
    d.base.tx_frame            = rtl8111_tx_frame;
    d.base.tx_frame_iov        = rtl8111_tx_frame_iov;
    d.base.tx_frame_direct     = rtl8111_tx_frame_direct;
    d.base.tx_kick             = rtl8111_tx_kick;
    d.base.rx_kick             = rtl8111_rx_kick;
    d.base.rx_has_pending      = rtl8111_rx_has_pending;
    d.base.rx_pop              = rtl8111_rx_pop;
    d.base.rx_repost           = rtl8111_rx_repost;
    d.base.ack_irq             = rtl8111_ack_irq;
    d.base.set_promisc         = rtl8111_set_promisc;
    d.base.tx_poll             = rtl8111_tx_poll;
    d.base.link_up             = rtl8111_link_up;
    d.base.suspend             = rtl8111_suspend;
    d.base.resume              = rtl8111_resume;
    return probe.done();
}

} // namespace net
