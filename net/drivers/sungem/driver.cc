// Apple/Sun GEM (GMAC) PCI Gigabit Ethernet driver
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/nic.h"

// Apple UniNorth / K2 SunGEM (106b:0021 / 0032 / 004c) Fast/Gigabit Ethernet PCI NIC driver.
// Uses BAR0 MMIO (32 KiB) and 16-byte GEM Bus-Master DMA TX/RX descriptor rings (32 entries each).

namespace net {
namespace {

// Global registers
constexpr uintptr_t kGregStat       = 0x000C; // Interrupt Status
constexpr uintptr_t kGregImask      = 0x0010; // Interrupt Mask (1 = masked)
constexpr uintptr_t kGregSwRst      = 0x1010; // Software Reset (bit 0=TX, bit 1=RX)

// TX DMA registers
constexpr uintptr_t kTxDmaKick      = 0x2000; // TX descriptor producer index
constexpr uintptr_t kTxDmaCfg       = 0x2004; // TX DMA Config
constexpr uintptr_t kTxDmaDbLow     = 0x2008; // TX descriptor ring base PA low
constexpr uintptr_t kTxDmaDbHi      = 0x200C; // TX descriptor ring base PA high
constexpr uintptr_t kTxDmaComp      = 0x2100; // TX descriptor completion index

// RX DMA registers
constexpr uintptr_t kRxDmaCfg       = 0x4000; // RX DMA Config
constexpr uintptr_t kRxDmaDbLow     = 0x4004; // RX descriptor ring base PA low
constexpr uintptr_t kRxDmaDbHi      = 0x4008; // RX descriptor ring base PA high
constexpr uintptr_t kRxDmaKick      = 0x4100; // RX descriptor kick (multiple of 4)

// MAC registers
constexpr uintptr_t kMacTxReset     = 0x6000;
constexpr uintptr_t kMacRxReset     = 0x6004;
constexpr uintptr_t kMacTxCfg       = 0x6030;
constexpr uintptr_t kMacRxCfg       = 0x6034;
constexpr uint32_t kRxEnable = 1u << 0, kRxAllGroups = 1u << 4;
constexpr uintptr_t kMacXifCfg      = 0x603C;
constexpr uintptr_t kMacMaxFsz      = 0x6054;
constexpr uintptr_t kMacAddr0       = 0x6080; // mac[4..5]
constexpr uintptr_t kMacAddr1       = 0x6084; // mac[2..3]
constexpr uintptr_t kMacAddr2       = 0x6088; // mac[0..1]

// Descriptor flags
constexpr uint64_t kTxdSop          = 1ULL << 29;
constexpr uint64_t kTxdEop          = 1ULL << 30;
constexpr uint64_t kRxdOwn          = 1ULL << 31;

constexpr uint32_t kRingEntries     = 32u; // Hardware minimum GEM ring size (code 0 = 32)
constexpr uint32_t kRxBlock         = 4u;  // descriptors are handed over in blocks, one block stays back
constexpr uint32_t kTxBufSlots      = 8u;  // 8 TX packet buffers (8 * 1536 = 12288 bytes)
constexpr uint32_t kRxBufStride     = 1536u;
constexpr uint32_t kTxBufStride     = 1536u;

struct alignas(16) GemDesc {
    uint64_t status_word;
    uint64_t buffer;
};
static_assert(sizeof(GemDesc) == 16, "SunGEM descriptor must be 16 bytes");

struct SungemNic {
    NicDev base{};
    uintptr_t mmio = 0;
    volatile GemDesc* tx_ring = nullptr;
    uint64_t tx_ring_pa = 0;
    volatile GemDesc* rx_ring = nullptr;
    uint64_t rx_ring_pa = 0;
    volatile uint8_t* pkt_buf = nullptr;
    uint64_t pkt_pa = 0;
    uint8_t* tx_buf = nullptr;
    uint64_t tx_pa = 0;
    uint32_t tx_cur = 0;
    uint32_t rx_cur = 0;
    uint32_t rx_kick = kRingEntries - kRxBlock; // first block that the chip does not have
};

inline uint32_t r32(uintptr_t base, uintptr_t off) {
    return abi::le32_to_cpu(*reinterpret_cast<const volatile uint32_t*>(base + off));
}
inline void w32(uintptr_t base, uintptr_t off, uint32_t v) {
    *reinterpret_cast<volatile uint32_t*>(base + off) = abi::cpu_to_le32(v);
}

int32_t sungem_set_promisc(NicDev* self, abi::IoRing&, bool on) {
    constexpr uint32_t kRxPromisc = 1u << 3;
    const uintptr_t mmio = reinterpret_cast<SungemNic*>(self)->mmio;
    const uint32_t cfg = r32(mmio, kMacRxCfg);
    if (cfg == ~0u) return abi::kErrIo;
    // Stop the receiver before changing its filter. Keep group reception enabled.
    w32(mmio, kMacRxCfg, cfg & ~kRxEnable);
    for (unsigned i = 0; i < 10000; ++i) {
        if (r32(mmio, kMacRxCfg) & kRxEnable) continue;
        const uint32_t next = on ? cfg | kRxPromisc : cfg & ~kRxPromisc;
        w32(mmio, kMacRxCfg, next);
        return r32(mmio, kMacRxCfg) == next ? abi::kErrOk : abi::kErrIo;
    }
    w32(mmio, kMacRxCfg, cfg);
    return abi::kErrTimedOut;
}

void sungem_ack_irq(NicDev* self) {
    auto* d = reinterpret_cast<SungemNic*>(self);
    (void)r32(d->mmio, kGregStat);
}

void sungem_tx_frame(NicDev* self, abi::IoRing& /*ring*/, const uint8_t* frame, size_t len) {
    auto* d = reinterpret_cast<SungemNic*>(self);
    if (!frame || len == 0 || len > 1518u) return;

    const uint32_t slot = d->tx_cur & (kRingEntries - 1u);
    uint32_t in_flight = (slot - (r32(d->mmio, kTxDmaComp) & (kRingEntries - 1u))) & (kRingEntries - 1u);
    for (uint32_t spin = 0; spin < 200000u && in_flight >= kTxBufSlots; ++spin) {
        nic_mb();
        in_flight = (slot - (r32(d->mmio, kTxDmaComp) & (kRingEntries - 1u))) & (kRingEntries - 1u);
    }
    if (in_flight >= kTxBufSlots) return;

    const size_t tx_len = (len < 60u) ? 60u : len;
    const uint32_t buf_idx = slot & (kTxBufSlots - 1u);
    uint8_t* dst = d->tx_buf + static_cast<size_t>(buf_idx) * kTxBufStride;
    nic_fast_copy(dst, frame, len);
    for (size_t i = len; i < tx_len; ++i) dst[i] = 0;

    const uint32_t next = (slot + 1u) & (kRingEntries - 1u);
    d->tx_ring[slot].buffer      = abi::cpu_to_le64(d->tx_pa + static_cast<uint64_t>(buf_idx) * kTxBufStride);
    d->tx_ring[slot].status_word = abi::cpu_to_le64(static_cast<uint64_t>(tx_len) | kTxdSop | kTxdEop);
    nic_mb();

    d->tx_cur = next;
    w32(d->mmio, kTxDmaKick, next);
    nic_mb();
}

bool sungem_rx_has_pending(const NicDev* self) {
    const auto* d = reinterpret_cast<const SungemNic*>(self);
    nic_mb();
    const uint64_t st = abi::le64_to_cpu(d->rx_ring[d->rx_cur].status_word);
    return (st & kRxdOwn) == 0ULL;
}

void sungem_rx_repost(NicDev* self, uint32_t token) {
    auto* d = reinterpret_cast<SungemNic*>(self);
    d->rx_ring[token % kRingEntries].status_word = abi::cpu_to_le64(kRxdOwn | (static_cast<uint64_t>(kRxBufStride) << 16));
    ++d->base.rx_reposted;
    auto ready = [&] {
        for (uint32_t i = 0; i < kRxBlock; ++i)
            if (!(abi::le64_to_cpu(d->rx_ring[d->rx_kick + i].status_word) & kRxdOwn)) return false;
        return (d->rx_kick + kRxBlock) % kRingEntries != d->rx_cur / kRxBlock * kRxBlock;
    };
    const uint32_t old = d->rx_kick;
    while (ready()) d->rx_kick = (d->rx_kick + kRxBlock) % kRingEntries;
    if (d->rx_kick == old) return;
    nic_mb();
    w32(d->mmio, kRxDmaKick, d->rx_kick);
}

bool sungem_rx_pop(NicDev* self, const volatile uint8_t** frame_out,
                   uint32_t* len_out, uint32_t* token_out) {
    auto* d = reinterpret_cast<SungemNic*>(self);
    nic_mb();
    const uint32_t idx = d->rx_cur;
    const uint64_t st = abi::le64_to_cpu(d->rx_ring[idx].status_word);
    if ((st & kRxdOwn) != 0ULL) return false;

    const uint32_t pkt_len = static_cast<uint32_t>((st >> 16) & 0x7FFFu);
    d->rx_cur = (idx + 1u) % kRingEntries;
    if (pkt_len < 14u || pkt_len > kRxBufStride) {
        sungem_rx_repost(self, idx);
        return false;
    }

    *frame_out = d->pkt_buf + idx * kRxBufStride;
    *len_out = pkt_len;
    *token_out = idx;
    return true;
}

} // namespace

NicDev* probe_sungem_pci(abi::IoRing& ring, const abi::PciDevInfo& pinfo) {
    const uintptr_t mmio = abi::pci_bar_va(pinfo, 0);
    if (mmio == 0) return nullptr;

    // 1. Save Open Firmware / QEMU pre-programmed MAC address before resetting MAC.
    const uint32_t a0 = r32(mmio, kMacAddr0);
    const uint32_t a1 = r32(mmio, kMacAddr1);
    const uint32_t a2 = r32(mmio, kMacAddr2);

    // 2. Global software reset (TX + RX).
    w32(mmio, kGregImask, 0xFFFFFFFFu);
    w32(mmio, kGregSwRst, 0x03u);
    for (uint32_t i = 0; i < 100000u; ++i) {
        if ((r32(mmio, kGregSwRst) & 0x03u) == 0u) break;
    }
    w32(mmio, kMacTxCfg, 0);
    w32(mmio, kMacRxCfg, 0);
    usr::pci_dma_on(ring, pinfo);

    // 3. Allocate contiguous DMA buffers: descriptor rings, RX and TX buffers.
    NicProbe<SungemNic> probe(ring);
    if (!probe.dev) return nullptr;
    SungemNic& d = *probe.dev;
    uint64_t desc_pa = 0, pkt_pa = 0, tx_pa = 0;
    const uintptr_t desc_va = nic_dma_alloc(&d.base, ring, 4096u, &desc_pa);
    const uintptr_t pkt_va  = nic_dma_alloc(&d.base, ring, kRingEntries * kRxBufStride, &pkt_pa);
    const uintptr_t tx_va   = nic_dma_alloc(&d.base, ring, kTxBufSlots * kTxBufStride, &tx_pa);
    if (!desc_va || !pkt_va || !tx_va) return nullptr;

    d.mmio = mmio;
    d.tx_ring = reinterpret_cast<volatile GemDesc*>(desc_va);
    d.tx_ring_pa = desc_pa;
    d.rx_ring = reinterpret_cast<volatile GemDesc*>(desc_va + 1024u);
    d.rx_ring_pa = desc_pa + 1024u;
    d.pkt_buf = reinterpret_cast<volatile uint8_t*>(pkt_va);
    d.pkt_pa = pkt_pa;
    d.tx_buf = reinterpret_cast<uint8_t*>(tx_va);
    d.tx_pa = tx_pa;

    if ((a0 | a1 | a2) != 0u) {
        d.base.mac[0] = static_cast<uint8_t>((a2 >> 8) & 0xFFu);
        d.base.mac[1] = static_cast<uint8_t>(a2 & 0xFFu);
        d.base.mac[2] = static_cast<uint8_t>((a1 >> 8) & 0xFFu);
        d.base.mac[3] = static_cast<uint8_t>(a1 & 0xFFu);
        d.base.mac[4] = static_cast<uint8_t>((a0 >> 8) & 0xFFu);
        d.base.mac[5] = static_cast<uint8_t>(a0 & 0xFFu);
    } else {
        d.base.mac[0] = 0x52; d.base.mac[1] = 0x54; d.base.mac[2] = 0x00;
        d.base.mac[3] = 0x12; d.base.mac[4] = 0x34; d.base.mac[5] = 0x56;
    }

    // 4. Populate RX descriptors.
    for (uint32_t i = 0; i < kRingEntries; ++i) {
        d.rx_ring[i].buffer      = abi::cpu_to_le64(pkt_pa + i * kRxBufStride);
        d.rx_ring[i].status_word = abi::cpu_to_le64(kRxdOwn | (static_cast<uint64_t>(kRxBufStride) << 16));
    }
    nic_mb();

    // 5. Program MAC address, max frame size, XIF, TX/RX DMA descriptor bases, and enable.
    w32(mmio, kMacTxReset, 1u);
    w32(mmio, kMacRxReset, 1u);
    w32(mmio, kMacAddr0, (static_cast<uint32_t>(d.base.mac[4]) << 8) | d.base.mac[5]);
    w32(mmio, kMacAddr1, (static_cast<uint32_t>(d.base.mac[2]) << 8) | d.base.mac[3]);
    w32(mmio, kMacAddr2, (static_cast<uint32_t>(d.base.mac[0]) << 8) | d.base.mac[1]);
    w32(mmio, kMacMaxFsz, 1518u | (2048u << 16));
    w32(mmio, kMacXifCfg, 0x00000001u); // TX output enable

    w32(mmio, kTxDmaDbLow, static_cast<uint32_t>(d.tx_ring_pa & 0xFFFFFFFFULL));
    w32(mmio, kTxDmaDbHi,  static_cast<uint32_t>(d.tx_ring_pa >> 32));
    w32(mmio, kTxDmaCfg,   0x00000001u); // Enable TX DMA, 32-entry ring

    w32(mmio, kRxDmaDbLow, static_cast<uint32_t>(d.rx_ring_pa & 0xFFFFFFFFULL));
    w32(mmio, kRxDmaDbHi,  static_cast<uint32_t>(d.rx_ring_pa >> 32));
    w32(mmio, kRxDmaKick,  d.rx_kick);
    w32(mmio, kRxDmaCfg,   0x00000001u); // Enable RX DMA, 32-entry ring

    w32(mmio, kMacTxCfg,   0x00000001u); // Enable TX MAC
    w32(mmio, kMacRxCfg,   kRxEnable | kRxAllGroups);
    w32(mmio, kGregImask,  0xFFFFFFEEu); // Unmask TX/RX done
    nic_mb();

    d.base.name = "sungem";
    d.base.needs_rx_poll_sleep = true;
    d.base.tx_frame = sungem_tx_frame;
    d.base.rx_has_pending = sungem_rx_has_pending;
    d.base.rx_pop = sungem_rx_pop;
    d.base.rx_repost = sungem_rx_repost;
    d.base.ack_irq = sungem_ack_irq;
    d.base.set_promisc = sungem_set_promisc;

    nic_claim_irq(&d.base, ring, pinfo.irq);
    return probe.done();
}

} // namespace net
