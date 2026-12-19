// 3Com 3c905C Boomerang/Cyclone/Tornado PCI Ethernet driver
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "common/klog.h"
#include "drivers/nic.h"

// 3Com 3c905B / 3c905C-TX-M (Cyclone / Tornado) Fast Ethernet PCI NIC driver.
// Uses architecture-independent BAR1 MMIO (128-byte register window) and 16-byte
// Bus-Master DMA Type-1 DPD (TX) / UPD (RX) descriptor rings.

namespace net {
namespace {

// Common window-independent registers (BAR1 MMIO)
constexpr uintptr_t kRegCmdStatus   = 0x0E; // 16-bit W: Command, R: IntStatus
constexpr uintptr_t kRegTxStatus    = 0x1B; // 8-bit R: oldest transmit status, W: drops it
constexpr uintptr_t kRegDmaCtrl     = 0x20; // 32-bit DMA Control
constexpr uintptr_t kRegDnListPtr   = 0x24; // 32-bit TX Download Descriptor PA
constexpr uintptr_t kRegUpListPtr   = 0x38; // 32-bit RX Upload Descriptor PA

// Window 0: EEPROM interface
constexpr uintptr_t kW0EepromCmd    = 0x0A; // 16-bit
constexpr uintptr_t kW0EepromData   = 0x0C; // 16-bit

// Window 2: Station Address (MAC) & Mask
constexpr uintptr_t kW2StationAddr  = 0x00; // 6 bytes
constexpr uintptr_t kW2StationMask  = 0x06; // 6 bytes

// Window 3: configuration loaded from the EEPROM at power-on, MAC Control
constexpr uintptr_t kW3InternalCfg  = 0x00; // 32-bit, transceiver in bits 23:20
constexpr uintptr_t kW3MacControl   = 0x06; // 16-bit
constexpr uintptr_t kW3MediaOptions = 0x08; // 16-bit
constexpr uint32_t kXcvrMask        = 0xFu << 20;
constexpr uint32_t kXcvrAutoNeg     = 8u << 20;
constexpr uint16_t kMediaBaseTx     = 1u << 1;
constexpr uint16_t kMacFullDuplex   = 1u << 5;

// Window 4: MII management and Media Status
constexpr uintptr_t kW4PhysMgmt     = 0x08; // 16-bit
constexpr uintptr_t kW4MediaStatus  = 0x0A; // 16-bit
constexpr uint16_t kMgmtClk         = 1u << 0;
constexpr uint16_t kMgmtData        = 1u << 1;
constexpr uint16_t kMgmtDir         = 1u << 2;
constexpr uint16_t kLinkDetect      = 1u << 11;
constexpr uint16_t kTxInProg        = 1u << 12;

constexpr uint32_t kPhyAddr         = 24; // the PHY on the chip
constexpr uint32_t kMiiStatus       = 1;  // IEEE 802.3 clause 22
constexpr uint32_t kMiiAdvertise    = 4;
constexpr uint32_t kMiiPartner      = 5;
constexpr uint16_t kMiiLinkUp       = 1u << 2;
constexpr uint16_t kMiiNegotiated   = 1u << 5;

// EEPROM words
constexpr uint8_t kEeOemAddress     = 0x0A; // 3 words
constexpr uint8_t kEeSoftwareInfo   = 0x0D; // bit 15: full duplex without negotiation

constexpr uint8_t kTxJabber         = 1u << 5;
constexpr uint8_t kTxUnderrun       = 1u << 4;
constexpr uint8_t kTxMaxCollisions  = 1u << 3;
constexpr uint8_t kTxStatusOverflow = 1u << 2;
constexpr uint8_t kTxComplete       = 1u << 7;
constexpr uint32_t kDmaDnInProg     = 1u << 7;

// Commands (written to kRegCmdStatus as (op << 11) | param)
constexpr uint16_t kKeepPhy         = 1u << 2; // reset masks
constexpr uint16_t kKeepConfig      = 1u << 4;
constexpr uint16_t kCmdGlobalReset  = 0u << 11;
constexpr uint16_t kCmdSelectWin    = 1u << 11;
constexpr uint16_t kCmdRxEnable     = 4u << 11;
constexpr uint16_t kCmdRxReset      = 5u << 11;
constexpr uint16_t kCmdUpStall      = (6u << 11) | 0u;
constexpr uint16_t kCmdUpUnstall    = (6u << 11) | 1u;
constexpr uint16_t kCmdDnStall      = (6u << 11) | 2u;
constexpr uint16_t kCmdDnUnstall    = (6u << 11) | 3u;
constexpr uint16_t kCmdTxEnable     = 9u << 11;
constexpr uint16_t kCmdTxReset      = 11u << 11;
constexpr uint16_t kCmdAckIntr      = 13u << 11;
constexpr uint16_t kCmdSetIntrEnb   = 14u << 11;
constexpr uint16_t kCmdSetStatusEnb = 15u << 11;
constexpr uint16_t kCmdSetRxFilter  = 16u << 11;

// IntStatus bits
constexpr uint16_t kIntLatch        = 1u << 0;
constexpr uint16_t kIntHostError    = 1u << 1;
constexpr uint16_t kIntDnComplete   = 1u << 9;
constexpr uint16_t kIntUpComplete   = 1u << 10;
constexpr uint16_t kIntCmdInProg    = 1u << 12;

// RX filter flags: Station + Multicast + Broadcast
constexpr uint16_t kRxFilterInit    = 0x0007u;

// Descriptor flags
constexpr uint32_t kFragLast        = 1u << 31;
constexpr uint32_t kUpCompleteBit   = 1u << 15;
constexpr uint32_t kUpErrorBit      = 1u << 14;
constexpr uint32_t kUpLenMask       = 0x1FFFu;

constexpr uint32_t kRxRingSize      = 32u;
constexpr uint32_t kTxRingSize      = 8u;
constexpr uint32_t kRxBufStride     = 1536u;
constexpr uint32_t kTxBufOff        = kRxRingSize * kRxBufStride; // After 32 * 1536 = 48 KiB of RX buffers
constexpr uint32_t kPktPoolBytes    = 65536u;                     // 48 KiB RX + 12 KiB TX fits in 64 KiB

struct alignas(16) Desc3c90x {
    uint32_t next_ptr;
    uint32_t status_hdr; // UPD: upPktStatus; DPD: frameStartHeader
    uint32_t frag_addr;
    uint32_t frag_len;
};
static_assert(sizeof(Desc3c90x) == 16, "3c90x DMA descriptor must be 16 bytes");

struct Nic3c90x {
    NicDev base{};
    uintptr_t mmio = 0;
    volatile Desc3c90x* rx_ring = nullptr;
    uint64_t rx_ring_pa = 0;
    volatile Desc3c90x* tx_desc = nullptr;
    uint64_t tx_desc_pa = 0;
    volatile uint8_t* pkt_buf = nullptr;
    uint64_t pkt_pa = 0;
    uint32_t rx_cur = 0;
    uint32_t tx_cur = 0;
    uint16_t phy_caps = 0; // advertised abilities, 0 without auto-negotiation
    bool link = false;
};

inline uint8_t r8(uintptr_t base, uintptr_t off) {
    return *reinterpret_cast<const volatile uint8_t*>(base + off);
}
inline uint16_t r16(uintptr_t base, uintptr_t off) {
    return abi::le16_to_cpu(*reinterpret_cast<const volatile uint16_t*>(base + off));
}
inline uint32_t r32(uintptr_t base, uintptr_t off) {
    return abi::le32_to_cpu(*reinterpret_cast<const volatile uint32_t*>(base + off));
}
inline void w8(uintptr_t base, uintptr_t off, uint8_t v) {
    *reinterpret_cast<volatile uint8_t*>(base + off) = v;
}
inline void w16(uintptr_t base, uintptr_t off, uint16_t v) {
    *reinterpret_cast<volatile uint16_t*>(base + off) = abi::cpu_to_le16(v);
}
inline void w32(uintptr_t base, uintptr_t off, uint32_t v) {
    *reinterpret_cast<volatile uint32_t*>(base + off) = abi::cpu_to_le32(v);
}

// A register read takes 120 ns or more on a 33 MHz bus.
void delay_us(uintptr_t mmio, uint32_t us) {
    for (uint32_t i = 0; i < us * 9u; ++i) (void)r16(mmio, kRegCmdStatus);
}

bool wait_cmd(uintptr_t mmio) {
    for (uint32_t i = 0; i < 2000000u; ++i) {
        if ((r16(mmio, kRegCmdStatus) & kIntCmdInProg) == 0u) return true;
    }
    return false;
}

void issue_cmd(uintptr_t mmio, uint16_t cmd) {
    w16(mmio, kRegCmdStatus, cmd);
    wait_cmd(mmio);
}

void select_win(uintptr_t mmio, uint16_t win) {
    w16(mmio, kRegCmdStatus, static_cast<uint16_t>(kCmdSelectWin | (win & 7u)));
}

uint16_t read_eeprom(uintptr_t mmio, uint8_t offset) {
    select_win(mmio, 0u);
    const auto idle = [mmio] {
        for (uint32_t i = 0; i < 100u && (r16(mmio, kW0EepromCmd) & 0x8000u) != 0u; ++i) delay_us(mmio, 162u);
    };
    idle();
    w16(mmio, kW0EepromCmd, static_cast<uint16_t>(0x0080u | (offset & 0x3Fu)));
    delay_us(mmio, 162u);
    idle();
    return r16(mmio, kW0EepromData);
}

// One cycle of the management clock; returns what the PHY drives while `bits` leaves the data line to it
bool mii_clock(uintptr_t mmio, uint16_t bits) {
    w16(mmio, kW4PhysMgmt, bits);
    delay_us(mmio, 1u);
    const bool in = (r16(mmio, kW4PhysMgmt) & kMgmtData) != 0u;
    w16(mmio, kW4PhysMgmt, static_cast<uint16_t>(bits | kMgmtClk));
    delay_us(mmio, 1u);
    return in;
}

// Clause 22 read in window 4: preamble, start, read, addresses, turnaround, data; 0xFFFF if no PHY answers
uint16_t mii_read(uintptr_t mmio, uint32_t phy, uint32_t reg) {
    select_win(mmio, 4u);
    const uint32_t cmd = 0x6u << 10 | phy << 5 | reg;
    for (uint32_t i = 0; i < 32u; ++i) (void)mii_clock(mmio, kMgmtDir | kMgmtData);
    for (uint32_t i = 14; i-- > 0u;) (void)mii_clock(mmio, static_cast<uint16_t>(kMgmtDir | (cmd >> i & 1u ? kMgmtData : 0u)));
    (void)mii_clock(mmio, 0u);
    const bool absent = mii_clock(mmio, 0u);
    uint32_t v = 0;
    for (uint32_t i = 0; i < 16u; ++i) v = v << 1 | (mii_clock(mmio, 0u) ? 1u : 0u);
    (void)mii_clock(mmio, 0u);
    return absent ? 0xFFFFu : static_cast<uint16_t>(v);
}

void set_duplex(uintptr_t mmio, bool full) {
    select_win(mmio, 3u);
    const uint16_t v = r16(mmio, kW3MacControl);
    w16(mmio, kW3MacControl, static_cast<uint16_t>(full ? v | kMacFullDuplex : v & ~kMacFullDuplex));
}

// Follows the link: the MAC does not take over the negotiated duplex mode itself
bool nic3c90x_link_up(NicDev* self) {
    auto* d = reinterpret_cast<Nic3c90x*>(self);
    if (d->phy_caps == 0u) {
        select_win(d->mmio, 4u);
        return (r16(d->mmio, kW4MediaStatus) & kLinkDetect) != 0u;
    }
    (void)mii_read(d->mmio, kPhyAddr, kMiiStatus); // a lost link stays visible for one read
    const uint16_t st = mii_read(d->mmio, kPhyAddr, kMiiStatus);
    const bool up = st != 0xFFFFu && (st & (kMiiLinkUp | kMiiNegotiated)) == (kMiiLinkUp | kMiiNegotiated);
    if (up && !d->link) {
        const uint32_t both = d->phy_caps & mii_read(d->mmio, kPhyAddr, kMiiPartner) & 0x1E0u; // 10, 10 FD, 100, 100 FD
        set_duplex(d->mmio, (both & 0x100u) != 0u || (both & 0xC0u) == 0x40u);
    }
    return d->link = up;
}

// The transmitter stops at errors until it is enabled again
void tx_recover(const Nic3c90x& d) {
    uint8_t seen = 0, st = 0;
    for (uint32_t i = 0; i < 32u && ((st = r8(d.mmio, kRegTxStatus)) & kTxComplete) != 0u; ++i) {
        seen |= st;
        w8(d.mmio, kRegTxStatus, 0u);
    }
    if ((seen & (kTxJabber | kTxUnderrun)) != 0u) {
        issue_cmd(d.mmio, kCmdDnStall);
        select_win(d.mmio, 4u);
        for (uint32_t i = 0; i < 1000u; ++i) {
            if ((r32(d.mmio, kRegDmaCtrl) & kDmaDnInProg) == 0u && (r16(d.mmio, kW4MediaStatus) & kTxInProg) == 0u) break;
            delay_us(d.mmio, 2u);
        }
        issue_cmd(d.mmio, kCmdTxReset);
        issue_cmd(d.mmio, kCmdDnUnstall);
    }
    if ((seen & (kTxJabber | kTxUnderrun | kTxMaxCollisions | kTxStatusOverflow)) != 0u) issue_cmd(d.mmio, kCmdTxEnable);
}

int32_t nic3c90x_set_promisc(NicDev* self, abi::IoRing&, bool on) {
    constexpr uint16_t kRxProm = 1u << 3;
    const uintptr_t mmio = reinterpret_cast<Nic3c90x*>(self)->mmio;
    if (r16(mmio, kRegCmdStatus) & kIntCmdInProg) return abi::kErrBusy;
    w16(mmio, kRegCmdStatus, kCmdSetRxFilter | kRxFilterInit | (on ? kRxProm : 0u));
    return wait_cmd(mmio) ? abi::kErrOk : abi::kErrTimedOut;
}

void nic3c90x_ack_irq(NicDev* self) {
    auto* d = reinterpret_cast<Nic3c90x*>(self);
    const uint16_t st = r16(d->mmio, kRegCmdStatus);
    if ((st & (kIntLatch | kIntUpComplete | kIntDnComplete | kIntHostError)) != 0u) {
        w16(d->mmio, kRegCmdStatus, static_cast<uint16_t>(kCmdAckIntr | (st & 0x07FFu)));
    }
}

void nic3c90x_tx_frame(NicDev* self, abi::IoRing& /*ring*/, const uint8_t* frame, size_t len) {
    auto* d = reinterpret_cast<Nic3c90x*>(self);
    if (!frame || len == 0 || len > 1518u) return;

    if ((r8(d->mmio, kRegTxStatus) & kTxComplete) != 0u) tx_recover(*d);

    const uint32_t slot = d->tx_cur & (kTxRingSize - 1u);
    const uint32_t desc_pa = static_cast<uint32_t>(d->tx_desc_pa + slot * sizeof(Desc3c90x));
    const uint32_t buf_off = kTxBufOff + slot * kRxBufStride;

    // Wait only if the hardware is still pointing at this exact slot in the ring
    for (uint32_t spin = 0; r32(d->mmio, kRegDnListPtr) == desc_pa; ++spin) {
        if (spin == 100000u) return;
    }

    const size_t tx_len = (len < 60u) ? 60u : len;
    uint8_t* dst = const_cast<uint8_t*>(d->pkt_buf) + buf_off;
    nic_fast_copy(dst, frame, len);
    for (size_t i = len; i < tx_len; ++i) dst[i] = 0;

    d->tx_desc[slot].next_ptr   = 0u;
    d->tx_desc[slot].status_hdr = abi::cpu_to_le32(static_cast<uint32_t>(tx_len));
    d->tx_desc[slot].frag_addr  = abi::cpu_to_le32(static_cast<uint32_t>(d->pkt_pa + buf_off));
    d->tx_desc[slot].frag_len   = abi::cpu_to_le32(static_cast<uint32_t>(tx_len) | kFragLast);
    nic_mb();

    // Fast path: download engine idle -> write DnListPtr directly without DnStall/DnUnstall
    if (r32(d->mmio, kRegDnListPtr) == 0u) {
        w32(d->mmio, kRegDnListPtr, desc_pa);
    } else {
        const uint32_t prev = (d->tx_cur - 1u) & (kTxRingSize - 1u);
        issue_cmd(d->mmio, kCmdDnStall);
        if (r32(d->mmio, kRegDnListPtr) == 0u) {
            w32(d->mmio, kRegDnListPtr, desc_pa);
        } else {
            d->tx_desc[prev].next_ptr = abi::cpu_to_le32(desc_pa);
            nic_mb();
        }
        issue_cmd(d->mmio, kCmdDnUnstall);
    }
    ++d->tx_cur;
}

bool nic3c90x_rx_has_pending(const NicDev* self) {
    const auto* d = reinterpret_cast<const Nic3c90x*>(self);
    nic_mb();
    const uint32_t st = abi::le32_to_cpu(d->rx_ring[d->rx_cur].status_hdr);
    return (st & kUpCompleteBit) != 0u;
}

bool nic3c90x_rx_pop(NicDev* self, const volatile uint8_t** frame_out,
                     uint32_t* len_out, uint32_t* token_out) {
    auto* d = reinterpret_cast<Nic3c90x*>(self);
    nic_mb();
    const uint32_t idx = d->rx_cur;
    const uint32_t st = abi::le32_to_cpu(d->rx_ring[idx].status_hdr);
    if ((st & kUpCompleteBit) == 0u) return false;

    const uint32_t pkt_len = st & kUpLenMask;
    d->rx_cur = (idx + 1u) % kRxRingSize;
    if ((st & kUpErrorBit) != 0u || pkt_len < 14u || pkt_len > kRxBufStride) {
        d->rx_ring[idx].status_hdr = 0u;
        nic_mb();
        w16(d->mmio, kRegCmdStatus, kCmdUpUnstall);
        return false;
    }

    *frame_out = d->pkt_buf + idx * kRxBufStride;
    *len_out = pkt_len;
    *token_out = idx;
    return true;
}

void nic3c90x_rx_repost(NicDev* self, uint32_t token) {
    auto* d = reinterpret_cast<Nic3c90x*>(self);
    const uint32_t idx = token & (kRxRingSize - 1u);
    d->rx_ring[idx].status_hdr = 0u;
    nic_mb();
    w16(d->mmio, kRegCmdStatus, kCmdUpUnstall);
    ++d->base.rx_reposted;
}

} // namespace

NicDev* probe_3c90x_pci(abi::IoRing& ring, const abi::PciDevInfo& pinfo) {
    // BAR0 = I/O, BAR1 = memory-mapped registers (3c905B/C); fall back to a memory BAR0.
    const uintptr_t mmio = abi::pci_bar_va(pinfo, 1) ? abi::pci_bar_va(pinfo, 1) : abi::pci_bar_va(pinfo, 0);
    if (mmio == 0) return nullptr;

    // 1. Global reset without the link and without the configuration, which the card would load from the EEPROM again
    issue_cmd(mmio, kCmdGlobalReset | kKeepPhy | kKeepConfig);
    delay_us(mmio, 1000u);
    wait_cmd(mmio);
    usr::pci_dma_on(ring, pinfo);

    // 2. Allocate contiguous DMA buffers: 4 KiB descriptor page + 64 KiB packet pool (32 RX + 8 TX).
    NicProbe<Nic3c90x> probe(ring);
    if (!probe.dev) return nullptr;
    Nic3c90x& d = *probe.dev;
    uint64_t desc_pa = 0, pkt_pa = 0;
    const uintptr_t desc_va = nic_dma_alloc(&d.base, ring, 4096u, &desc_pa, kDma32);
    const uintptr_t pkt_va  = nic_dma_alloc(&d.base, ring, kPktPoolBytes, &pkt_pa, kDma32);
    if (!desc_va || !pkt_va) return nullptr;

    d.mmio = mmio;
    d.rx_ring = reinterpret_cast<volatile Desc3c90x*>(desc_va);
    d.rx_ring_pa = desc_pa;
    d.tx_desc = reinterpret_cast<volatile Desc3c90x*>(desc_va + kRxRingSize * sizeof(Desc3c90x));
    d.tx_desc_pa = desc_pa + kRxRingSize * sizeof(Desc3c90x);
    d.pkt_buf = reinterpret_cast<volatile uint8_t*>(pkt_va);
    d.pkt_pa = pkt_pa;
    d.rx_cur = 0u;
    d.tx_cur = 0u;

    for (size_t i = 0; i < 4096u; ++i) reinterpret_cast<volatile uint8_t*>(desc_va)[i] = 0;
    for (size_t i = 0; i < kPktPoolBytes; ++i) d.pkt_buf[i] = 0;

    // 3. The EEPROM has the MAC address, the station address register is empty after power-on
    for (uint8_t w = 0; w < 3u; ++w) {
        const uint16_t word = read_eeprom(mmio, static_cast<uint8_t>(kEeOemAddress + w));
        d.base.mac[w * 2u]     = static_cast<uint8_t>((word >> 8) & 0xFFu);
        d.base.mac[w * 2u + 1u] = static_cast<uint8_t>(word & 0xFFu);
    }
    const bool force_fd = (read_eeprom(mmio, kEeSoftwareInfo) & 0x8000u) != 0u;
    uint32_t any = 0;
    for (const uint8_t b : d.base.mac) any |= b;
    if (any == 0u || (d.base.mac[0] & 1u) != 0u) {
        usr::KlogLine line(ring);
        line.s("[3c90x] no valid address in the EEPROM:");
        for (const uint8_t b : d.base.mac) line.s(" ").x(b, 2);
        return nullptr;
    }
    // Program StationAddr and clear StationMask in Window 2.
    select_win(mmio, 2u);
    for (size_t i = 0; i < 6u; ++i) {
        w8(mmio, kW2StationAddr + i, d.base.mac[i]);
        w8(mmio, kW2StationMask + i, 0u);
    }

    // 4. Twisted pair negotiates speed and duplex mode, other media keep the transceiver of the EEPROM.
    select_win(mmio, 3u);
    const uint32_t config = r32(mmio, kW3InternalCfg);
    const uint16_t media = r16(mmio, kW3MediaOptions);
    if ((media & kMediaBaseTx) != 0u && (config & kXcvrMask) != kXcvrAutoNeg) {
        w32(mmio, kW3InternalCfg, (config & ~kXcvrMask) | kXcvrAutoNeg);
    }
    select_win(mmio, 4u);
    w16(mmio, kW4MediaStatus, r16(mmio, kW4MediaStatus) | 0x00C0u); // link beat, jabber guard
    if ((media & kMediaBaseTx) != 0u) {
        const uint16_t adv = mii_read(mmio, kPhyAddr, kMiiAdvertise);
        if (adv != 0xFFFFu) d.phy_caps = adv & 0x1E0u;
    }
    set_duplex(mmio, d.phy_caps == 0u && force_fd); // negotiated: once the link is up

    // 5. Build circular 8-entry UPD RX descriptor ring.
    for (uint32_t i = 0; i < kRxRingSize; ++i) {
        const uint32_t next_idx = (i + 1u) % kRxRingSize;
        d.rx_ring[i].next_ptr   = abi::cpu_to_le32(static_cast<uint32_t>(desc_pa + next_idx * sizeof(Desc3c90x)));
        d.rx_ring[i].status_hdr = 0u;
        d.rx_ring[i].frag_addr  = abi::cpu_to_le32(static_cast<uint32_t>(pkt_pa + i * kRxBufStride));
        d.rx_ring[i].frag_len   = abi::cpu_to_le32(kRxBufStride | kFragLast);
    }
    nic_mb();

    // 6. Reset RX/TX engines, configure interrupts/filter, arm UpListPtr, and enable RX+TX.
    // No download polling: the card would keep the list pointer and ignore every frame after the first.
    issue_cmd(mmio, kCmdTxReset);
    issue_cmd(mmio, kCmdRxReset | kKeepPhy);
    w32(mmio, kRegDmaCtrl, r32(mmio, kRegDmaCtrl) | 0x00000020u); // upRxEarlyEnable / standard bus master
    w16(mmio, kRegCmdStatus, static_cast<uint16_t>(kCmdSetRxFilter | kRxFilterInit));
    const uint16_t imask = kIntLatch | kIntUpComplete | kIntHostError;
    w16(mmio, kRegCmdStatus, static_cast<uint16_t>(kCmdSetStatusEnb | imask));
    w16(mmio, kRegCmdStatus, static_cast<uint16_t>(kCmdSetIntrEnb | imask));
    w16(mmio, kRegCmdStatus, static_cast<uint16_t>(kCmdAckIntr | 0x07FFu));

    issue_cmd(mmio, kCmdUpStall);
    w32(mmio, kRegUpListPtr, static_cast<uint32_t>(desc_pa));
    issue_cmd(mmio, kCmdUpUnstall);
    issue_cmd(mmio, kCmdRxEnable);
    issue_cmd(mmio, kCmdTxEnable);
    nic_mb();

    d.base.name = "3c905c";
    d.base.rx_ring_size = kRxRingSize;
    d.base.needs_rx_poll_sleep = true;
    d.base.tx_frame = nic3c90x_tx_frame;
    d.base.rx_has_pending = nic3c90x_rx_has_pending;
    d.base.rx_pop = nic3c90x_rx_pop;
    d.base.rx_repost = nic3c90x_rx_repost;
    d.base.ack_irq = nic3c90x_ack_irq;
    d.base.set_promisc = nic3c90x_set_promisc;
    d.base.link_up = nic3c90x_link_up;

    nic_claim_irq(&d.base, ring, pinfo.irq);
    return probe.done();
}

} // namespace net
