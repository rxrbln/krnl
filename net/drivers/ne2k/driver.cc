// Generic NE2000 (DP8390) PCI and ISA Ethernet NIC driver
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/nic.h"

// Supports NE2000-PCI clones (Realtek RTL8029, Winbond W89C940, VIA 86C926, Compex RL2000,
// Holtek, KTI, NetVin, SureCom, ProLAN; QEMU -device ne2k_pci) and generic ISA NE2000 cards
// using a shared National Semiconductor DP8390 core with 16-bit Remote DMA.

namespace net {

#if defined(__x86_64__) || defined(__i386__)
namespace {

// DP8390 Page 0 registers (offsets from I/O base)
constexpr uint16_t kRegCr     = 0x00; // Command Register (R/W, all pages)
constexpr uint16_t kRegPstart = 0x01; // Page Start Register (W)
constexpr uint16_t kRegPstop  = 0x02; // Page Stop Register (W)
constexpr uint16_t kRegBnry   = 0x03; // Boundary Pointer (R/W)
constexpr uint16_t kRegTpsr   = 0x04; // Transmit Page Start Address (W)
constexpr uint16_t kRegTbcr0  = 0x05; // Transmit Byte Count 0 (W)
constexpr uint16_t kRegTbcr1  = 0x06; // Transmit Byte Count 1 (W)
constexpr uint16_t kRegIsr    = 0x07; // Interrupt Status Register (R/W1C)
constexpr uint16_t kRegRsar0  = 0x08; // Remote Start Address 0 (W)
constexpr uint16_t kRegRsar1  = 0x09; // Remote Start Address 1 (W)
constexpr uint16_t kRegRbcr0  = 0x0A; // Remote Byte Count 0 (W)
constexpr uint16_t kRegRbcr1  = 0x0B; // Remote Byte Count 1 (W)
constexpr uint16_t kRegRcr    = 0x0C; // Receive Configuration Register (W)
constexpr uint16_t kRegTcr    = 0x0D; // Transmit Configuration Register (W)
constexpr uint16_t kRegDcr    = 0x0E; // Data Configuration Register (W)
constexpr uint16_t kRegImr    = 0x0F; // Interrupt Mask Register (W)

// DP8390 Page 1 registers
constexpr uint16_t kRegPar0   = 0x01; // Physical Address Registers 0..5 (R/W)
constexpr uint16_t kRegCurr   = 0x07; // Current Page Register (R/W)
constexpr uint16_t kRegMar0   = 0x08; // Multicast Address Registers 0..7 (R/W)

// NE2000 ASIC registers
constexpr uint16_t kRegData   = 0x10; // Remote DMA Data Port (16-bit)
constexpr uint16_t kRegReset  = 0x1F; // Reset Port (read then write)

// Command Register bits
constexpr uint8_t kCrStop     = 0x01u;
constexpr uint8_t kCrStart    = 0x02u;
constexpr uint8_t kCrTxp      = 0x04u; // Transmit Packet
constexpr uint8_t kCrRdRead   = 0x08u; // Remote DMA Read
constexpr uint8_t kCrRdWrite  = 0x10u; // Remote DMA Write
constexpr uint8_t kCrRdAbort  = 0x20u; // Abort/Complete Remote DMA
constexpr uint8_t kCrPage0    = 0x00u;
constexpr uint8_t kCrPage1    = 0x40u;

// ISR / IMR bits
constexpr uint8_t kIsrPrx     = 0x01u; // Packet Received
constexpr uint8_t kIsrPtx     = 0x02u; // Packet Transmitted
constexpr uint8_t kIsrRxe     = 0x04u; // Receive Error
constexpr uint8_t kIsrTxe     = 0x08u; // Transmit Error
constexpr uint8_t kIsrOvw     = 0x10u; // Overwrite Warning
constexpr uint8_t kIsrRdc     = 0x40u; // Remote DMA Complete
constexpr uint8_t kIsrRst     = 0x80u; // Reset Status

// DCR bits: WTS (word-wide 16-bit), LS (normal), FT1 (8-byte FIFO threshold)
constexpr uint8_t kDcrWord    = 0x49u;
constexpr uint8_t kDcrByte    = 0x48u;

// RCR bits: AB (broadcast) | AM (multicast)
constexpr uint8_t kRcrNormal  = 0x0Cu;
constexpr uint8_t kRcrMonitor = 0x20u;

// TCR bits
constexpr uint8_t kTcrNormal  = 0x00u;
constexpr uint8_t kTcrLoop    = 0x02u;

// On-card 16 KiB SRAM page layout (256 bytes per page, 0x40..0x7F)
constexpr uint8_t kTxStartPage = 0x40u; // 6 pages = 1536 bytes
constexpr uint8_t kRxStartPage = 0x46u;
constexpr uint8_t kRxStopPage  = 0x80u;

inline uint8_t inb(uint16_t port) {
    uint8_t v = 0;
    asm volatile("inb %1, %0" : "=a"(v) : "Nd"(port));
    return v;
}
inline uint16_t inw(uint16_t port) {
    uint16_t v = 0;
    asm volatile("inw %1, %0" : "=a"(v) : "Nd"(port));
    return v;
}
inline void outb(uint16_t port, uint8_t v) {
    asm volatile("outb %0, %1" : : "a"(v), "Nd"(port));
}
inline void outw(uint16_t port, uint16_t v) {
    asm volatile("outw %0, %1" : : "a"(v), "Nd"(port));
}

struct Ne2kNic {
    NicDev   base{};
    uint16_t io = 0;
    uint8_t  next_pkt = kRxStartPage;
    bool     word_wide = true;
    uint8_t  rx_copy[1600]{};
};

inline uint8_t reg_r(uint16_t io, uint16_t off) { return inb(static_cast<uint16_t>(io + off)); }
inline void reg_w(uint16_t io, uint16_t off, uint8_t v) { outb(static_cast<uint16_t>(io + off), v); }

void ne2k_rdma_read(uint16_t io, bool word_wide, uint16_t card_addr, uint8_t* dst, uint16_t len) {
    if (len == 0) return;
    const uint16_t xfer = word_wide ? static_cast<uint16_t>((len + 1u) & ~1u) : len;
    reg_w(io, kRegCr, kCrPage0 | kCrStart | kCrRdAbort);
    reg_w(io, kRegIsr, kIsrRdc);
    reg_w(io, kRegRbcr0, static_cast<uint8_t>(xfer & 0xFFu));
    reg_w(io, kRegRbcr1, static_cast<uint8_t>(xfer >> 8));
    reg_w(io, kRegRsar0, static_cast<uint8_t>(card_addr & 0xFFu));
    reg_w(io, kRegRsar1, static_cast<uint8_t>(card_addr >> 8));
    reg_w(io, kRegCr, kCrPage0 | kCrStart | kCrRdRead);

    const uint16_t data_port = static_cast<uint16_t>(io + kRegData);
    if (word_wide) {
        uint16_t i = 0;
        while (i + 1u < len) {
            const uint16_t w = inw(data_port);
            dst[i]     = static_cast<uint8_t>(w & 0xFFu);
            dst[i + 1] = static_cast<uint8_t>(w >> 8);
            i += 2u;
        }
        if (i < len) {
            const uint16_t w = inw(data_port);
            dst[i] = static_cast<uint8_t>(w & 0xFFu);
        }
    } else {
        for (uint16_t i = 0; i < len; ++i) dst[i] = inb(data_port);
    }

    for (uint32_t spin = 0; spin < 50000u; ++spin) {
        if ((reg_r(io, kRegIsr) & kIsrRdc) != 0u) break;
    }
    reg_w(io, kRegIsr, kIsrRdc);
}

void ne2k_rdma_write(uint16_t io, bool word_wide, uint16_t card_addr, const uint8_t* src, uint16_t len) {
    if (len == 0) return;
    const uint16_t xfer = word_wide ? static_cast<uint16_t>((len + 1u) & ~1u) : len;
    reg_w(io, kRegCr, kCrPage0 | kCrStart | kCrRdAbort);
    reg_w(io, kRegIsr, kIsrRdc);
    reg_w(io, kRegRbcr0, static_cast<uint8_t>(xfer & 0xFFu));
    reg_w(io, kRegRbcr1, static_cast<uint8_t>(xfer >> 8));
    reg_w(io, kRegRsar0, static_cast<uint8_t>(card_addr & 0xFFu));
    reg_w(io, kRegRsar1, static_cast<uint8_t>(card_addr >> 8));
    reg_w(io, kRegCr, kCrPage0 | kCrStart | kCrRdWrite);

    const uint16_t data_port = static_cast<uint16_t>(io + kRegData);
    if (word_wide) {
        uint16_t i = 0;
        while (i + 1u < len) {
            const uint16_t w = static_cast<uint16_t>(src[i]) | (static_cast<uint16_t>(src[i + 1]) << 8);
            outw(data_port, w);
            i += 2u;
        }
        if (i < len) {
            outw(data_port, static_cast<uint16_t>(src[i]));
        }
    } else {
        for (uint16_t i = 0; i < len; ++i) outb(data_port, src[i]);
    }

    for (uint32_t spin = 0; spin < 50000u; ++spin) {
        if ((reg_r(io, kRegIsr) & kIsrRdc) != 0u) break;
    }
    reg_w(io, kRegIsr, kIsrRdc);
}

uint8_t ne2k_read_curr(uint16_t io) {
    reg_w(io, kRegCr, kCrPage1 | kCrStart | kCrRdAbort);
    const uint8_t curr = reg_r(io, kRegCurr);
    reg_w(io, kRegCr, kCrPage0 | kCrStart | kCrRdAbort);
    return curr;
}

void ne2k_recover_overflow(Ne2kNic* d) {
    const uint16_t io = d->io;
    ++d->base.rx_overflows;
    reg_w(io, kRegCr, kCrPage0 | kCrStop | kCrRdAbort);
    for (uint32_t spin = 0; spin < 20000u; ++spin) {
        if ((reg_r(io, kRegIsr) & kIsrRst) != 0u) break;
    }
    reg_w(io, kRegRbcr0, 0u);
    reg_w(io, kRegRbcr1, 0u);
    reg_w(io, kRegTcr, kTcrLoop);
    reg_w(io, kRegCr, kCrPage0 | kCrStart | kCrRdAbort);
    // Reset ring pointers cleanly
    d->next_pkt = kRxStartPage;
    reg_w(io, kRegBnry, static_cast<uint8_t>(kRxStopPage - 1u));
    reg_w(io, kRegCr, kCrPage1 | kCrStart | kCrRdAbort);
    reg_w(io, kRegCurr, kRxStartPage);
    reg_w(io, kRegCr, kCrPage0 | kCrStart | kCrRdAbort);
    reg_w(io, kRegIsr, kIsrOvw);
    reg_w(io, kRegTcr, kTcrNormal);
}

void ne2k_ack_irq(NicDev* self) {
    auto* d = reinterpret_cast<Ne2kNic*>(self);
    const uint8_t isr = reg_r(d->io, kRegIsr);
    if ((isr & kIsrOvw) != 0u) ne2k_recover_overflow(d);
    const uint8_t clear = isr & static_cast<uint8_t>(kIsrPrx | kIsrPtx | kIsrRxe | kIsrTxe);
    if (clear != 0u) reg_w(d->io, kRegIsr, clear);
}

int32_t ne2k_set_promisc(NicDev* self, abi::IoRing&, bool on) {
    // All paths leave page 0 selected. RCR is write-only on this page.
    constexpr uint8_t kRcrPromisc = 0x10u;
    reg_w(reinterpret_cast<Ne2kNic*>(self)->io, kRegRcr, on ? kRcrNormal | kRcrPromisc : kRcrNormal);
    return abi::kErrOk;
}

bool ne2k_rx_has_pending(const NicDev* self) {
    const auto* d = reinterpret_cast<const Ne2kNic*>(self);
    const uint8_t curr = ne2k_read_curr(d->io);
    return curr != d->next_pkt;
}

bool ne2k_rx_pop(NicDev* self, const volatile uint8_t** frame_out, uint32_t* len_out, uint32_t* token_out) {
    auto* d = reinterpret_cast<Ne2kNic*>(self);
    const uint16_t io = d->io;
    if ((reg_r(io, kRegIsr) & kIsrOvw) != 0u) {
        ne2k_recover_overflow(d);
        return false;
    }
    const uint8_t curr = ne2k_read_curr(io);
    if (curr == d->next_pkt) return false;

    uint8_t hdr[4]{};
    const uint16_t hdr_addr = static_cast<uint16_t>(d->next_pkt) << 8;
    ne2k_rdma_read(io, d->word_wide, hdr_addr, hdr, 4u);

    const uint8_t status = hdr[0];
    uint8_t next_page = hdr[1];
    const uint16_t total_len = static_cast<uint16_t>(hdr[2]) | (static_cast<uint16_t>(hdr[3]) << 8);

    // Validate next_page is within ring bounds
    if (next_page < kRxStartPage || next_page >= kRxStopPage) {
        ne2k_recover_overflow(d);
        return false;
    }

    const bool ok = ((status & 0x01u) != 0u) && total_len >= 18u && total_len <= 1522u;
    uint16_t frame_len = 0;
    if (ok) {
        // total_len includes the 4-byte DP8390 header (do not strip 4 bytes of FCS because
        // emulators like QEMU omit FCS and upper layers use IP/ARP lengths)
        frame_len = static_cast<uint16_t>(total_len - 4u);
        if (frame_len > sizeof(d->rx_copy)) frame_len = sizeof(d->rx_copy);

        const uint16_t data_addr = static_cast<uint16_t>(hdr_addr + 4u);
        const uint16_t ring_end  = static_cast<uint16_t>(kRxStopPage) << 8;
        if (static_cast<uint32_t>(data_addr) + frame_len <= ring_end) {
            ne2k_rdma_read(io, d->word_wide, data_addr, d->rx_copy, frame_len);
        } else {
            const uint16_t first = static_cast<uint16_t>(ring_end - data_addr);
            ne2k_rdma_read(io, d->word_wide, data_addr, d->rx_copy, first);
            ne2k_rdma_read(io, d->word_wide, static_cast<uint16_t>(kRxStartPage) << 8,
                           d->rx_copy + first, static_cast<uint16_t>(frame_len - first));
        }
    }

    d->next_pkt = next_page;
    const uint8_t bnry = (next_page == kRxStartPage) ? static_cast<uint8_t>(kRxStopPage - 1u)
                                                     : static_cast<uint8_t>(next_page - 1u);
    reg_w(io, kRegBnry, bnry);
    reg_w(io, kRegIsr, kIsrPrx);

    if (!ok || frame_len == 0) return false;
    *frame_out = d->rx_copy;
    *len_out   = frame_len;
    *token_out = 0u;
    return true;
}

void ne2k_rx_repost(NicDev* self, uint32_t /*token*/) {
    ++self->rx_reposted;
}

void ne2k_tx_frame(NicDev* self, abi::IoRing& /*ring*/, const uint8_t* frame, size_t len) {
    auto* d = reinterpret_cast<Ne2kNic*>(self);
    if (!frame || len == 0 || len > 1518u) return;
    const uint16_t io = d->io;

    // Wait for any previous transmission to complete
    for (uint32_t spin = 0; spin < 100000u; ++spin) {
        if ((reg_r(io, kRegCr) & kCrTxp) == 0u) break;
    }

    uint8_t pad_buf[64]{};
    const uint8_t* src = frame;
    uint16_t tx_len = static_cast<uint16_t>(len);
    if (tx_len < 60u) {
        __builtin_memcpy(pad_buf, frame, tx_len);
        src = pad_buf;
        tx_len = 60u;
    }

    ne2k_rdma_write(io, d->word_wide, static_cast<uint16_t>(kTxStartPage) << 8, src, tx_len);
    reg_w(io, kRegTpsr, kTxStartPage);
    reg_w(io, kRegTbcr0, static_cast<uint8_t>(tx_len & 0xFFu));
    reg_w(io, kRegTbcr1, static_cast<uint8_t>(tx_len >> 8));
    reg_w(io, kRegCr, kCrPage0 | kCrStart | kCrTxp | kCrRdAbort);
}

void ne2k_stop(NicDev* self, abi::IoRing& /*ring*/) {
    auto* d = reinterpret_cast<Ne2kNic*>(self);
    reg_w(d->io, kRegImr, 0u);
    reg_w(d->io, kRegCr, kCrPage0 | kCrStop | kCrRdAbort);
    reg_w(d->io, kRegIsr, 0xFFu);
}

bool ne2k_reset_and_read_prom(uint16_t io, uint8_t prom[32], bool* out_word_wide) {
    if (reg_r(io, kRegCr) == 0xFFu) return false;

    // Hardware reset pulse via NE2000 reset port
    const uint8_t rst = reg_r(io, kRegReset);
    reg_w(io, kRegReset, rst);
    bool reset_ok = false;
    for (uint32_t spin = 0; spin < 50000u; ++spin) {
        if ((reg_r(io, kRegIsr) & kIsrRst) != 0u) {
            reset_ok = true;
            break;
        }
    }
    if (!reset_ok) return false;

    reg_w(io, kRegCr, kCrPage0 | kCrStop | kCrRdAbort);
    reg_w(io, kRegDcr, kDcrByte); // Start in byte mode to safely read 32-byte PROM
    reg_w(io, kRegRbcr0, 0u);
    reg_w(io, kRegRbcr1, 0u);
    reg_w(io, kRegImr, 0u);
    reg_w(io, kRegIsr, 0xFFu);
    reg_w(io, kRegRcr, kRcrMonitor);
    reg_w(io, kRegTcr, kTcrLoop);

    // Read 32 bytes from PROM address 0x0000
    reg_w(io, kRegRbcr0, 32u);
    reg_w(io, kRegRbcr1, 0u);
    reg_w(io, kRegRsar0, 0u);
    reg_w(io, kRegRsar1, 0u);
    reg_w(io, kRegCr, kCrPage0 | kCrStart | kCrRdRead);
    for (int i = 0; i < 32; ++i) prom[i] = reg_r(io, kRegData);
    reg_w(io, kRegIsr, kIsrRdc);

    // Detect 16-bit word-wide NE2000 (each PROM byte appears twice in 8-bit mode)
    bool doubled = true;
    for (int i = 0; i < 16; ++i) {
        if (prom[i * 2] != prom[i * 2 + 1]) {
            doubled = false;
            break;
        }
    }
    *out_word_wide = doubled;
    return true;
}

NicDev* ne2k_init_common(abi::IoRing& ring, uint16_t io, uint32_t irq, const char* name, bool require_sig) {
    uint8_t prom[32]{};
    bool word_wide = true;
    if (!ne2k_reset_and_read_prom(io, prom, &word_wide)) return nullptr;

    // Extract 16-byte logical PROM (MAC is bytes 0..5, NE2000 signature is 0x57, 0x57 at bytes 14..15)
    uint8_t sa[16]{};
    for (int i = 0; i < 16; ++i) sa[i] = word_wide ? prom[i * 2] : prom[i];
    if (require_sig && (sa[14] != 0x57u || sa[15] != 0x57u)) return nullptr;

    NicProbe<Ne2kNic> probe(ring);
    Ne2kNic* d = probe.dev;
    if (!d) return nullptr;
    d->io = io;
    d->word_wide = word_wide;
    d->next_pkt = kRxStartPage;

    // Program DP8390 for normal 16-bit/8-bit operation
    reg_w(io, kRegCr, kCrPage0 | kCrStop | kCrRdAbort);
    reg_w(io, kRegDcr, word_wide ? kDcrWord : kDcrByte);
    reg_w(io, kRegRbcr0, 0u);
    reg_w(io, kRegRbcr1, 0u);
    reg_w(io, kRegRcr, kRcrMonitor);
    reg_w(io, kRegTcr, kTcrLoop);
    reg_w(io, kRegTpsr, kTxStartPage);
    reg_w(io, kRegPstart, kRxStartPage);
    reg_w(io, kRegPstop, kRxStopPage);
    reg_w(io, kRegBnry, static_cast<uint8_t>(kRxStopPage - 1u));
    reg_w(io, kRegIsr, 0xFFu);

    // Page 1: MAC address, multicast filter, CURR pointer
    reg_w(io, kRegCr, kCrPage1 | kCrStop | kCrRdAbort);
    for (int i = 0; i < 6; ++i) {
        d->base.mac[i] = sa[i];
        reg_w(io, static_cast<uint16_t>(kRegPar0 + i), sa[i]);
    }
    reg_w(io, kRegCurr, kRxStartPage);
    for (int i = 0; i < 8; ++i) reg_w(io, static_cast<uint16_t>(kRegMar0 + i), 0xFFu);

    // Page 0: Start NIC, enable interrupts and normal RX/TX
    reg_w(io, kRegCr, kCrPage0 | kCrStart | kCrRdAbort);
    reg_w(io, kRegRcr, kRcrNormal);
    reg_w(io, kRegTcr, kTcrNormal);
    reg_w(io, kRegImr, kIsrPrx | kIsrPtx | kIsrOvw);

    d->base.name = name;
    d->base.mtu = 1500;
    d->base.rx_ring_size = static_cast<uint32_t>(kRxStopPage - kRxStartPage);
    d->base.set_promisc = ne2k_set_promisc;
    d->base.tx_frame = ne2k_tx_frame;
    d->base.rx_has_pending = ne2k_rx_has_pending;
    d->base.rx_pop = ne2k_rx_pop;
    d->base.rx_repost = ne2k_rx_repost;
    d->base.ack_irq = ne2k_ack_irq;
    d->base.stop = ne2k_stop;

    if (irq != 0u) (void)nic_claim_irq(&d->base, ring, irq);
    return probe.done();
}

} // namespace

NicDev* probe_ne2k_pci(abi::IoRing& ring, const abi::PciDevInfo& pinfo) {
    if (!abi::pci_bar_is_io(pinfo, 0)) return nullptr;
    usr::pci_dma_on(ring, pinfo);
    const uint16_t io = static_cast<uint16_t>(pinfo.bar[0].addr);
    return ne2k_init_common(ring, io, pinfo.irq, "ne2k-pci", false);
}

NicDev* probe_ne2k_isa(abi::IoRing& ring) {
    if (usr::ring_call(ring, usr::make_sqe(abi::OpCode::kDevMap, 0, 0, 0, 5, 241)) != 0) return nullptr;
    static constexpr uint16_t kIsaPorts[] = {0x300u, 0x280u, 0x320u, 0x340u, 0x360u};
    for (uint16_t io : kIsaPorts) {
        if (NicDev* n = ne2k_init_common(ring, io, 0u, "ne2k-isa", true)) return n;
    }
    return nullptr;
}

#else

NicDev* probe_ne2k_pci(abi::IoRing&, const abi::PciDevInfo&) { return nullptr; }
NicDev* probe_ne2k_isa(abi::IoRing&) { return nullptr; }

#endif

} // namespace net
