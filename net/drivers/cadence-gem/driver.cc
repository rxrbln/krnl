// Cadence GEM Gigabit Ethernet, as in the RP1 of the Raspberry Pi 5
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "abi/platform.h"
#include "common/hwio.h"
#include "common/klog.h"
#include "drivers/nic.h"

namespace net {
namespace {

// Registers and bits: Linux drivers/net/ethernet/cadence/macb.h
enum : uint32_t {
    kNcr = 0x00, kNcfgr = 0x04, kNsr = 0x08, kUsrio = 0x0C, kDmacfg = 0x10, kTsr = 0x14, kRbqp = 0x18, kTbqp = 0x1C, kRsr = 0x20,
    kIsr = 0x24, kIer = 0x28, kIdr = 0x2C, kMan = 0x34, kPbufRxCut = 0x44, kHashLo = 0x80, kHashHi = 0x84, kSa1Lo = 0x88, kSa1Hi = 0x8C,
    kMid = 0xFC, kDcfg1 = 0x280, kDcfg6 = 0x294, kQueueTbqp = 0x440, kQueueRbqp = 0x480, kTbqpHi = 0x4C8, kRbqpHi = 0x4D4, kQueueIdr = 0x620,

    kNcrRx = 1u << 2, kNcrTx = 1u << 3, kNcrMdio = 1u << 4, kNcrClearStats = 1u << 5, kNcrTxStart = 1u << 9,
    kCfgFast = 1u << 0, kCfgDuplex = 1u << 1, kCfgAll = 1u << 4, kCfgMultiHash = 1u << 6, kCfgBig = 1u << 8, kCfgGiga = 1u << 10,
    kCfgPad2 = 2u << 14, kCfgDropFcs = 1u << 17, kCfgRxCsum = 1u << 24,
    kNsrMdioIdle = 1u << 2, kTsrGo = 1u << 3, kTsrErrors = 0x154u, // retries, bus errors, underrun
    kIntRx = 1u << 1, kIntRxUsed = 1u << 2,
    kDmaBurst16 = 16, kDmaRxAll = 3u << 8, kDmaTxAll = 1u << 10, kDmaTxCsum = 1u << 11, kDmaAddr64 = 1u << 30,

    kRxUsed = 1u << 0, kRxWrap = 1u << 1, kRxStart = 1u << 14, kRxEnd = 1u << 15, kRxLen = 0x1FFFu,
    kTxLast = 1u << 15, kTxHasFcs = 1u << 16, kTxWrap = 1u << 30, kTxUsed = 1u << 31,
};

struct Desc {
    uint32_t addr, ctrl, addr_hi, unused;
};

constexpr uint32_t kRxCount = 128, kTxCount = 64, kBufBytes = 2048;

struct Rings { // one page, as all queues share the upper half of their addresses
    Desc rx[kRxCount], tx[kTxCount], idle_rx, idle_tx;
};
static_assert(sizeof(Rings) <= 4096u);

struct Gem {
    NicDev base;
    uintptr_t regs = 0;
    volatile Rings* rings = nullptr;
    uint8_t* rx_buf = nullptr;
    uint8_t* tx_buf = nullptr;
    uint64_t rx_dma = 0, tx_dma = 0;
    uint32_t rx_next = 0, tx_next = 0, tx_done = 0;
    uint32_t phy = 0, tx_ring = 0;
    bool isr_write_clears = false;

    uint32_t rd(uint32_t off) const { return usr::mmio_le_r32(regs + off); }
    void wr(uint32_t off, uint32_t v) const { usr::mmio_le_w32(regs + off, v); }

    bool mdio_idle(abi::IoRing& ring) const {
        for (uint32_t i = 0; i < 1000u; ++i) {
            if (rd(kNsr) & kNsrMdioIdle) return true;
            if (i > 100u) usr::ring_call(ring, usr::make_sqe(abi::OpCode::kYield, 0, 0, 0, 0, 109));
        }
        return false;
    }
    int32_t mdio(abi::IoRing& ring, uint32_t addr, uint32_t reg, int32_t value = -1) const {
        if (!mdio_idle(ring)) return -1;
        wr(kMan, 1u << 30 | (value < 0 ? 2u : 1u) << 28 | addr << 23 | reg << 18 | 2u << 16 | (value < 0 ? 0u : static_cast<uint32_t>(value)));
        return mdio_idle(ring) ? static_cast<int32_t>(rd(kMan) & 0xFFFFu) : -1;
    }

    uint32_t free_slots() {
        while (tx_done != tx_next && (abi::le32_to_cpu(rings->tx[tx_done % kTxCount].ctrl) & kTxUsed)) ++tx_done;
        return kTxCount - (tx_next - tx_done);
    }
    void send(uint32_t len, uint32_t flags = 0) {
        const uint32_t i = tx_next % kTxCount;
        nic_dma_wmb();
        rings->tx[i].ctrl = abi::cpu_to_le32(len | flags | kTxLast | (i + 1u == kTxCount ? kTxWrap : 0u));
        ++tx_next;
        nic_mb();
        wr(kNcr, rd(kNcr) | kNcrTxStart);
    }
};

Gem& self(NicDev* n) { return *reinterpret_cast<Gem*>(n); }
const Gem& self(const NicDev* n) { return *reinterpret_cast<const Gem*>(n); }

uint32_t frame_check(const uint8_t* data, uint32_t len) {
    uint32_t crc = ~0u;
    for (uint32_t i = 0; i < len; ++i) {
        crc ^= data[i];
        for (uint32_t bit = 0; bit < 8u; ++bit) crc = crc >> 1 ^ (0xEDB88320u & -(crc & 1u));
    }
    return ~crc;
}

// These frames have their checksums. Only a frame with its FCS keeps the controller from summing a second time.
void tx_frame(NicDev* nic, abi::IoRing&, const uint8_t* frame, size_t len) {
    Gem& g = self(nic);
    if (!len || len > 1518u || !g.free_slots()) return;
    uint8_t* const to = g.tx_buf + g.tx_next % kTxCount * kBufBytes;
    const uint32_t n = nic_copy_pad_tx(to, frame, len);
    abi::wr_le32(to + n, frame_check(to, n));
    g.send(n + 4u, kTxHasFcs);
}

// The controller sums TCP and UDP itself, over a field that has to be zero.
bool tx_frame_iov(NicDev* nic, abi::IoRing&, const uint8_t* hdr, size_t hdr_len, const uint8_t* p1, size_t len1,
                  const uint8_t* p2, size_t len2, const TxOffload* offload) {
    Gem& g = self(nic);
    const size_t len = hdr_len + len1 + len2;
    if (!len || len > 1518u || (offload && (offload->flags & TxOffload::kTso)) || !g.free_slots()) return false;
    uint8_t* const to = g.tx_buf + g.tx_next % kTxCount * kBufBytes;
    nic_fast_copy(to, hdr, hdr_len);
    if (len1) nic_fast_copy(to + hdr_len, p1, len1);
    if (len2) nic_fast_copy(to + hdr_len + len1, p2, len2);
    if (offload && (offload->flags & TxOffload::kCsumL4)) {
        const uint32_t at = uint32_t{offload->csum_start} + offload->csum_offset;
        if (at + 2u > len) return false;
        to[at] = to[at + 1u] = 0;
    }
    if (len < 60u) __builtin_memset(to + len, 0, 60u - len);
    g.send(static_cast<uint32_t>(len < 60u ? 60u : len));
    return true;
}

// A start that comes while the controller is about to stop is lost. After an error it stops for good, at the start of its ring.
void tx_poll(NicDev* nic) {
    Gem& g = self(nic);
    if (g.rd(kTsr) & kTsrErrors) {
        g.wr(kNcr, g.rd(kNcr) & ~kNcrTx);
        for (uint32_t i = 0; i < kTxCount; ++i) g.rings->tx[i].ctrl = abi::cpu_to_le32(kTxUsed | (i + 1u == kTxCount ? kTxWrap : 0u));
        g.tx_next = g.tx_done = 0;
        g.wr(kTsr, ~0u);
        g.wr(kTbqp, g.tx_ring);
        g.wr(kNcr, g.rd(kNcr) | kNcrTx);
        return;
    }
    if (g.free_slots() != kTxCount && !(g.rd(kTsr) & kTsrGo)) g.wr(kNcr, g.rd(kNcr) | kNcrTxStart);
}

bool rx_pending(const NicDev* nic) {
    const Gem& g = self(nic);
    return (abi::le32_to_cpu(g.rings->rx[g.rx_next % kRxCount].addr) & kRxUsed) != 0;
}

void rx_repost(NicDev* nic, uint32_t i) {
    Gem& g = self(nic);
    g.rings->rx[i].ctrl = 0;
    nic_dma_wmb();
    g.rings->rx[i].addr = abi::cpu_to_le32(static_cast<uint32_t>(g.rx_dma + i * kBufBytes) | (i + 1u == kRxCount ? kRxWrap : 0u));
}

bool rx_pop(NicDev* nic, const volatile uint8_t** frame, uint32_t* len, uint32_t* token) {
    Gem& g = self(nic);
    while (rx_pending(nic)) {
        nic_dma_rmb();
        const uint32_t i = g.rx_next++ % kRxCount, ctrl = abi::le32_to_cpu(g.rings->rx[i].ctrl), n = ctrl & kRxLen;
        if ((ctrl & (kRxStart | kRxEnd)) == (kRxStart | kRxEnd) && n >= 14u && n + 2u <= kBufBytes) {
            nic->rx_csum_ok = (ctrl >> 22 & 3u) >= 2u;
            *frame = g.rx_buf + i * kBufBytes + 2u;
            *len = n;
            *token = i;
            return true;
        }
        rx_repost(nic, i);
    }
    return false;
}

void ack_irq(NicDev* nic) {
    const Gem& g = self(nic);
    const uint32_t st = g.rd(kIsr);
    if (st && g.isr_write_clears) g.wr(kIsr, st);
}

abi::IoRing* g_ring = nullptr; // of the process, for link_up()

bool link_up(NicDev* nic) {
    Gem& g = self(nic);
    abi::IoRing& ring = *g_ring;
    const int32_t status = g.mdio(ring, g.phy, 1);
    const bool up = status >= 0 && (status & 0x24) == 0x24; // link, negotiation complete
    if (!up) return false;
    const int32_t own = g.mdio(ring, g.phy, 4), peer = g.mdio(ring, g.phy, 5), own_g = g.mdio(ring, g.phy, 9), peer_g = g.mdio(ring, g.phy, 10);
    if (own < 0 || peer < 0 || own_g < 0 || peer_g < 0) return false;
    const uint32_t giga = static_cast<uint32_t>(own_g) << 2 & static_cast<uint32_t>(peer_g), both = static_cast<uint32_t>(own & peer);
    uint32_t mode = 0;
    if (giga & 0xC00u) mode = kCfgGiga | (giga & 0x800u ? kCfgDuplex : 0u);
    else if (both & 0x180u) mode = kCfgFast | (both & 0x100u ? kCfgDuplex : 0u);
    else mode = both & 0x40u ? kCfgDuplex : 0u;
    const uint32_t cfg = g.rd(kNcfgr), want = (cfg & ~(kCfgGiga | kCfgFast | kCfgDuplex)) | mode;
    if (cfg != want) g.wr(kNcfgr, want);
    return true;
}

int32_t set_promisc(NicDev* nic, abi::IoRing&, bool on) {
    const Gem& g = self(nic);
    const uint32_t cfg = g.rd(kNcfgr);
    g.wr(kNcfgr, on ? (cfg | kCfgAll) & ~kCfgRxCsum : (cfg & ~kCfgAll) | kCfgRxCsum);
    return abi::kErrOk;
}

void halt(const Gem& g) {
    g.wr(kNcr, (g.rd(kNcr) & ~(kNcrRx | kNcrTx)) | kNcrClearStats);
    g.wr(kTsr, ~0u);
    g.wr(kRsr, ~0u);
    g.wr(kIdr, ~0u);
    const uint32_t st = g.rd(kIsr);
    if (g.isr_write_clears) g.wr(kIsr, st);
}

// The divider for the clock of the MDIO bus, at most 2.5 MHz. Linux macb_main.c gem_mdc_clk_div()
uint32_t mdio_divider(uint32_t hz) {
    constexpr uint32_t kUpToMhz[] = {20, 40, 80, 120, 160, 240, 320}; // by 8, 16, 32, 48, 64, 96, 128, 224
    uint32_t i = 0;
    while (i < 7u && hz > kUpToMhz[i] * 1000000u) ++i;
    return i << 18;
}

// The transceiver delays both clocks (rgmii-id). Broadcom BCM54213PE: Linux drivers/net/phy/broadcom.c:70
bool start_phy(Gem& g, abi::IoRing& ring) {
    bool found = false;
    for (uint32_t n = 0; n < 32u && !found; ++n) {
        g.phy = (n + 1u) % 32u; // it is at 1 there
        const int32_t id = g.mdio(ring, g.phy, 2);
        found = id > 0 && id != 0xFFFF;
    }
    if (!found) return false;
    const uint32_t id1 = static_cast<uint32_t>(g.mdio(ring, g.phy, 2));
    if (id1 == 0x600Du || id1 == 0x0020u || id1 == 0x0143u || id1 == 0x0362u) {
        (void)g.mdio(ring, g.phy, 0x18, 7 << 12 | 7);
        const int32_t misc = g.mdio(ring, g.phy, 0x18);
        if (misc >= 0) (void)g.mdio(ring, g.phy, 0x18, (misc & ~7) | 0x8000 | 0x100 | 7);
        (void)g.mdio(ring, g.phy, 0x1C, 3 << 10);
        const int32_t clock = g.mdio(ring, g.phy, 0x1C);
        if (clock >= 0) (void)g.mdio(ring, g.phy, 0x1C, 0x8000 | 3 << 10 | (clock & 0x3FF) | 0x200);
    }
    (void)g.mdio(ring, g.phy, 4, 0x01E1);
    (void)g.mdio(ring, g.phy, 9, 0x0300);
    (void)g.mdio(ring, g.phy, 0, 0x1200); // negotiate again
    return true;
}

} // namespace

NicDev* probe_cadence_gem(abi::IoRing& ring, const abi::PlatformDevInfo& info) {
    if (!info.mmio_va || info.mmio_size < 0x1000u) return nullptr;
    NicProbe<Gem> probe(ring);
    if (!probe.dev) return nullptr;
    Gem& g = *probe.dev;
    g.regs = static_cast<uintptr_t>(info.mmio_va);
    g_ring = &ring;
    const uint32_t module = g.rd(kMid), dcfg1 = g.rd(kDcfg1), dcfg6 = g.rd(kDcfg6);
    if ((module >> 16 & 0xFFFu) < 2u || module == ~0u) return nullptr; // a GEM, not the older MACB
    if (!(dcfg6 & 1u << 23)) {
        usr::KlogLine(ring).s("cadence-gem: no 64 bit addresses");
        return nullptr;
    }
    g.isr_write_clears = !(dcfg1 & 1u << 23);
    halt(g);

    uint64_t rings_pa = 0, rx_pa = 0, tx_pa = 0;
    g.rings = reinterpret_cast<volatile Rings*>(nic_dma_alloc(&g.base, ring, sizeof(Rings), &rings_pa));
    g.rx_buf = reinterpret_cast<uint8_t*>(nic_dma_alloc(&g.base, ring, kRxCount * kBufBytes, &rx_pa));
    g.tx_buf = reinterpret_cast<uint8_t*>(nic_dma_alloc(&g.base, ring, kTxCount * kBufBytes, &tx_pa));
    if (!g.rings || !g.rx_buf || !g.tx_buf) return nullptr;
    const uint64_t rings_dma = rings_pa + info.dma_offset;
    g.rx_dma = rx_pa + info.dma_offset;
    g.tx_dma = tx_pa + info.dma_offset;
    for (uint32_t i = 0; i < kRxCount; ++i) {
        g.rings->rx[i].addr_hi = abi::cpu_to_le32(static_cast<uint32_t>((g.rx_dma + i * kBufBytes) >> 32));
        rx_repost(&g.base, i);
    }
    for (uint32_t i = 0; i < kTxCount; ++i) {
        const uint64_t at = g.tx_dma + i * kBufBytes;
        g.rings->tx[i].addr = abi::cpu_to_le32(static_cast<uint32_t>(at));
        g.rings->tx[i].addr_hi = abi::cpu_to_le32(static_cast<uint32_t>(at >> 32));
        g.rings->tx[i].ctrl = abi::cpu_to_le32(kTxUsed | (i + 1u == kTxCount ? kTxWrap : 0u));
    }
    g.rings->idle_rx.addr = abi::cpu_to_le32(kRxUsed | kRxWrap);
    g.rings->idle_tx.ctrl = abi::cpu_to_le32(kTxUsed | kTxWrap);
    nic_mb();

    // Other queues get a ring that is always empty.
    for (uint32_t q = 1; q < 8u; ++q) {
        if (!(dcfg6 & 1u << q)) continue;
        g.wr(kQueueIdr + (q - 1u) * 4u, ~0u);
        g.wr(kQueueRbqp + (q - 1u) * 4u, static_cast<uint32_t>(rings_dma + __builtin_offsetof(Rings, idle_rx)));
        g.wr(kQueueTbqp + (q - 1u) * 4u, static_cast<uint32_t>(rings_dma + __builtin_offsetof(Rings, idle_tx)));
    }
    g.wr(kRbqp, static_cast<uint32_t>(rings_dma + __builtin_offsetof(Rings, rx)));
    g.tx_ring = static_cast<uint32_t>(rings_dma + __builtin_offsetof(Rings, tx));
    g.wr(kTbqp, g.tx_ring);
    g.wr(kRbqpHi, static_cast<uint32_t>(rings_dma >> 32));
    g.wr(kTbqpHi, static_cast<uint32_t>(rings_dma >> 32));

    const uint32_t width = dcfg1 >> 25 & 7u;
    g.wr(kNcfgr, mdio_divider(info.clock_hz ? info.clock_hz : 200000000u) | (width >= 4u ? 2u : width >= 2u ? 1u : 0u) << 21 |
                     kCfgPad2 | kCfgDropFcs | kCfgRxCsum | kCfgBig | kCfgMultiHash | kCfgGiga | kCfgDuplex);
    g.wr(kHashLo, ~0u);
    g.wr(kHashHi, ~0u);
    g.wr(kPbufRxCut, 0);
    g.wr(kUsrio, 1u); // RGMII
    g.wr(kDmacfg, kDmaBurst16 | kDmaRxAll | kDmaTxAll | kDmaTxCsum | (kBufBytes / 64u) << 16 | kDmaAddr64);

    __builtin_memcpy(g.base.mac, info.mac, 6);
    if (!nic_mac_valid(g.base.mac)) { // what the boot loader used
        const uint32_t lo = g.rd(kSa1Lo), hi = g.rd(kSa1Hi);
        for (uint32_t i = 0; i < 6u; ++i) g.base.mac[i] = static_cast<uint8_t>(i < 4u ? lo >> i * 8u : hi >> (i - 4u) * 8u);
        if (!nic_mac_valid(g.base.mac)) nic_set_fallback_mac(g.base.mac);
    }
    const uint8_t* const m = g.base.mac;
    g.wr(kSa1Lo, m[0] | uint32_t{m[1]} << 8 | uint32_t{m[2]} << 16 | uint32_t{m[3]} << 24);
    g.wr(kSa1Hi, m[4] | uint32_t{m[5]} << 8); // turns the filter on

    g.wr(kNcr, kNcrMdio);
    if (!start_phy(g, ring)) {
        usr::KlogLine(ring).s("cadence-gem: no transceiver");
        halt(g);
        return nullptr;
    }

    g.base.name = "cadence-gem";
    g.base.rx_ring_size = kRxCount;
    g.base.offloads = kNicOffloadTxCsum4 | kNicOffloadTxCsum6 | kNicOffloadRxCsum;
    g.base.tx_frame = tx_frame;
    g.base.tx_frame_iov = tx_frame_iov;
    g.base.tx_poll = tx_poll;
    g.base.rx_has_pending = rx_pending;
    g.base.rx_pop = rx_pop;
    g.base.rx_repost = rx_repost;
    g.base.ack_irq = ack_irq;
    g.base.link_up = link_up;
    g.base.set_promisc = set_promisc;
    g.base.stop = [](NicDev* nic, abi::IoRing&) { halt(self(nic)); };
    if (info.irq && nic_claim_irq(&g.base, ring, info.irq)) g.wr(kIer, kIntRx | kIntRxUsed);
    g.wr(kNcr, kNcrMdio | kNcrRx | kNcrTx);
    usr::KlogLine(ring).s("cadence-gem: Gigabit Ethernet, module 0x").x(module, 8).s(", transceiver ").u(g.phy);
    return probe.done();
}

} // namespace net
