// Host test: synthetic DMA and MMIO, real driver packet callbacks.
// SPDX-License-Identifier: GPL-2.0-only
#include "driver.cc"
#include <cassert>

int main() {
    using namespace net;
    using namespace net::bnx2;
    static Device d{};
    static uint32_t mmio[0x12000 / 4]{};
    static uint16_t status[64]{};
    static Descriptor descriptors[512]{};
    static uint8_t buffers[2][256 * kStride]{};
    static abi::IoRing ring{};
    d.mmio = reinterpret_cast<uintptr_t>(mmio);
    d.status = status;
    d.base.mac[0] = 0xe8;
    d.base.mac[5] = 0x2a;
    const uint8_t bond_mac[] = {0xae, 0x16, 0x2d, 0x9b, 0x6f, 0x52};
    assert(set_mac(&d.base, bond_mac) == abi::kErrOk);
    assert(d.read(EMAC_MAC_MATCH0) == 0xae16 && d.read(EMAC_MAC_MATCH1) == 0x2d9b6f52);
    assert(set_mac(&d.base, d.base.mac) == abi::kErrOk);
    assert(d.read(EMAC_MAC_MATCH0) == 0xe800 && d.read(EMAC_MAC_MATCH1) == 0x2a);
    auto check = [&](unsigned gig, unsigned partner, unsigned speed, bool full, unsigned port) {
        const auto mode = d.apply_link(gig, partner);
        assert(mode.mbps == speed && mode.full_duplex == full);
        assert((d.read(EMAC_MODE) & EMAC_MODE_PORT) == port);
        assert(bool(d.read(EMAC_MODE) & EMAC_MODE_HALF_DUPLEX) == !full);
    };
    check(0, 0x20, 10, false, EMAC_MODE_PORT_MII_10M);
    check(0, 0x60, 10, true, EMAC_MODE_PORT_MII_10M);
    check(0, 0xe0, 100, false, EMAC_MODE_PORT_MII);
    check(0, 0x1e0, 100, true, EMAC_MODE_PORT_MII);
    check(0x800, 0x1e0, 1000, true, EMAC_MODE_PORT_GMII);
    assert(!d.apply_link(0, 0).mbps);
    d.rearm(true);
    assert(mmio[0x84 / 4] == 0x10000);
    status[27] = 0xffff;
    d.rearm();
    assert(mmio[0x84 / 4] == 0x1ffff);
    status[27] = 0;
    d.rearm();
    assert(mmio[0x84 / 4] == 0x10000);
    // RX can complete between the index snapshot and the final pending check.
    status[9] = 1;
    assert(pending(&d.base));
    status[9] = 0;
    d.tx.desc = descriptors;
    d.rx.desc = descriptors + 256;
    d.tx.data = buffers[0];
    d.rx.data = buffers[1];
    d.tx.data_pa = 0x123400000ull;
    d.rx.data_pa = 0x234500000ull;
    for (unsigned i = 0; i < kDepth; ++i) d.rx.post(kStride, 12);
    uint8_t frame[1518]{};
    // Exhaust TX before any completions, including the page link.
    for (unsigned i = 0; i < kDepth; ++i) transmit(&d.base, ring, frame, 42);
    assert(d.tx.producer == 256 && d.tx.sequence == 255 * 60);
    transmit(&d.base, ring, frame, 60);
    assert(d.tx.producer == 256 && d.tx.desc[255].length == 0);
    status[5] = 255;
    assert(!pending(&d.base));
    // Pass a complete 16-bit wrap and both link-slot consumer encodings.
    for (unsigned i = 0; i < 140000; ++i) {
        const unsigned slot = i % kDepth;
        const unsigned n = 60 + i % 1459;
        frame[0] = i;
        frame[n - 1] = i >> 8;
        transmit(&d.base, ring, frame, n);
        auto& tx = descriptors[slot];
        assert(tx.length == n && tx.flags == 0xc0);
        assert((uint64_t(tx.hi) << 32 | tx.lo) == d.tx.data_pa + slot * kStride);
        assert(!__builtin_memcmp(frame, buffers[0] + slot * kStride, n));
        assert(mmio[0x11090 / 4] == d.tx.sequence && (mmio[0x11088 / 4] & 65535) == d.tx.producer);
        status[5] = d.tx.producer;
        auto* rx = buffers[1] + slot * kStride;
        const bool error = i % 13 == 0;
        abi::wr_le32(rx, error ? 1u << 17 : 0);
        abi::wr_le16(rx + 10, n + 4);
        __builtin_memcpy(rx + 18, buffers[0] + slot * kStride, n);
        status[9] = slot == 254 && (i & 1) ? d.rx.consumer + 1 : next(d.rx.consumer);
        const volatile uint8_t* received;
        uint32_t length, token;
        assert(receive(&d.base, &received, &length, &token) && token == slot);
        if (error) assert(!received && !length);
        else assert(length == n && !__builtin_memcmp(frame, const_cast<const uint8_t*>(received), n));
        repost(&d.base, token);
        assert(!pending(&d.base) && mmio[0x10008 / 4] == d.rx.sequence);
        assert((mmio[0x10004 / 4] & 65535) == d.rx.producer && d.rx.desc[255].flags == 0);
    }
    assert(!frame_size(0, 0) && !frame_size(0, 2048) && !frame_size(1u << 16, 64));
    assert(frame_size(1u << 28, 64) == 60);
}
