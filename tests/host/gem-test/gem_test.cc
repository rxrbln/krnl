// cadence-gem against a model of the controller as it is in the RP1: registers, rings, MDIO and the BCM54213PE
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#define KRNL_HOST_TEST
#include "scripts/fake-kernel.h"

#include <array>
#include <map>
#include <vector>

#include "abi/platform.h"
#include "common/klog.h"
#include "net/drivers/nic.cc"
#include "net/drivers/cadence-gem/driver.cc"

namespace {

using Bytes = std::vector<uint8_t>;
constexpr uintptr_t kRegs = 0x50000000u;
constexpr uint64_t kOffset = 0x1000000000u; // where the RP1 has the RAM

struct GemModel {
    std::map<uint32_t, uint32_t> regs;
    std::vector<std::string> errors;
    std::vector<Bytes> sent;
    std::array<uint16_t, 32> phy{};
    std::map<uint32_t, uint16_t> aux, shadow;
    uint32_t aux_sel = 0, shadow_sel = 0, isr = 0, tsr = 0, mask = 0, tx_at = 0, rx_at = 0, mdio_data = 0;
    bool clear_on_read = true, lose_start = false, fail_tx = false, started = false;

    GemModel() {
        regs[0xFC] = 0x00070109, regs[0x280] = 0x04800000u, regs[0x294] = 1u << 23 | 0x0Fu; // four queues, 64 bit bus
        phy[1] = 0x7949, phy[2] = 0x600D, phy[3] = 0x84A2;
        aux[7] = 0x0007, shadow[3] = 0x0001;
    }
    void fail(const char* what) { errors.push_back(what); }
    void* mem(uint64_t dma) {
        if (dma < kOffset) return fail("DMA below the window of the RP1"), nullptr;
        return reinterpret_cast<void*>(static_cast<uintptr_t>(dma - kOffset));
    }
    net::Desc* desc(uint32_t lo, uint32_t hi, uint32_t i) { return static_cast<net::Desc*>(mem((uint64_t{hi} << 32 | lo) + i * 16u)); }

    void mdio(uint32_t v) {
        const uint32_t op = v >> 28 & 3u, addr = v >> 23 & 31u, reg = v >> 18 & 31u, data = v & 0xFFFFu;
        if (v >> 30 != 1u || (v >> 16 & 3u) != 2u) fail("MDIO frame");
        if (!(regs[0] & 0x10u)) fail("MDIO off");
        if ((regs[4] >> 18 & 7u) != 5u) fail("MDIO clock"); // 200 MHz / 96
        if (addr != 1) return void(mdio_data = 0xFFFF);
        if (op == 2) {
            mdio_data = reg == 0x18 ? aux[aux_sel] : reg == 0x1C ? shadow_sel << 10 | shadow[shadow_sel] : phy[reg];
        } else if (reg == 0x18) {
            if ((data & 7u) == 7u && !(data & 0x8000u)) aux_sel = data >> 12 & 7u;
            else aux[data & 7u] = uint16_t(data & 0x7FFFu);
        } else if (reg == 0x1C) {
            shadow_sel = data >> 10 & 31u;
            if (data & 0x8000u) shadow[shadow_sel] = data & 0x3FFu;
        } else phy[reg] = uint16_t(data);
    }
    void link(uint32_t mbit) {
        phy[1] = uint16_t((phy[1] & ~0x24u) | (mbit ? 0x24u : 0));
        phy[5] = mbit == 100 ? 0x0181 : 0x41E1;
        phy[10] = mbit == 1000 ? 0x0800 : 0;
    }
    uint32_t read(uint32_t off) {
        switch (off) {
        case 0x08: return 4;
        case 0x14: return tsr;
        case 0x24: { const uint32_t v = isr; if (clear_on_read) isr = 0; return v; }
        case 0x34: return (regs[0x34] & 0xFFFF0000u) | mdio_data;
        default: return regs[off];
        }
    }
    void write(uint32_t off, uint32_t v) {
        if (off == 0x00) {
            if (v & 0x200u && !(lose_start && !(lose_start = false))) started = true;
            v &= ~0x220u;
            if (v & 8u && !(regs[0] & 8u)) tx_at = 0;
            if (v & 4u && !(regs[0] & 4u)) {
                rx_at = 0;
                if ((regs[0x10] & 0x40000000u) == 0) fail("descriptors without upper address");
                for (uint32_t q = 1; q < 4; ++q) {
                    const auto* r = desc(regs[0x480 + (q - 1) * 4], regs[0x4D4], 0);
                    const auto* t = desc(regs[0x440 + (q - 1) * 4], regs[0x4C8], 0);
                    if (!r || !t || !(r->addr & 1u) || !(t->ctrl & 1u << 31)) fail("queue without an empty ring");
                }
            }
        }
        if (off == 0x14) return void(tsr &= ~v);
        if (off == 0x24) return void(isr &= ~v);
        if (off == 0x28) return void(mask |= v);
        if (off == 0x2C) return void(mask &= ~v);
        if (off == 0x34) mdio(v);
        regs[off] = v;
    }
    void work() {
        if (started && (regs[0] & 8u)) {
            started = false;
            for (;;) {
                net::Desc* d = desc(regs[0x1C], regs[0x4C8], tx_at);
                if (!d || d->ctrl & 1u << 31) break;
                if (fail_tx) return void((fail_tx = false, tsr |= 0x10u));
                const auto* p = static_cast<const uint8_t*>(mem(uint64_t{d->addr_hi} << 32 | d->addr));
                const uint32_t n = d->ctrl & 0x3FFFu;
                if (!(d->ctrl & 1u << 15)) fail("frame in pieces");
                Bytes f(p, p + n);
                if (d->ctrl & 1u << 16) { // has its FCS
                    if (n < 64 || net::frame_check(p, n - 4) != abi::rd_le32(p + n - 4)) fail("FCS");
                    f.resize(n - 4);
                } else if (f[12] == 8 && f[23] == 6 && (regs[0x10] & 0x800u)) {
                    if (f[50] || f[51]) fail("field of the checksum is not zero");
                    f[50] = 0xAB, f[51] = 0xCD;
                }
                sent.push_back(f);
                const bool wrap = d->ctrl & 1u << 30;
                d->ctrl |= 1u << 31;
                tx_at = wrap ? 0 : tx_at + 1;
                if (tx_at >= net::kTxCount) return fail("no end of the ring");
            }
        }
        fake::irq_pending = (isr & mask) != 0;
    }
    bool receive(const Bytes& f, uint32_t sum = 0, bool whole = true) {
        net::Desc* d = desc(regs[0x18], regs[0x4D4], rx_at);
        if (!(regs[0] & 4u) || !d) return false;
        if (d->addr & 1u) return isr |= 4u, false;
        auto* p = static_cast<uint8_t*>(mem(uint64_t{d->addr_hi} << 32 | (d->addr & ~3u)));
        if ((regs[4] >> 14 & 3u) != 2u || (regs[0x10] >> 16 & 0xFFu) * 64u < f.size() + 2) fail("receive buffer");
        std::memcpy(p + 2, f.data(), f.size());
        d->ctrl = uint32_t(f.size()) | 1u << 14 | (whole ? 1u << 15 : 0) | sum << 22;
        rx_at = d->addr & 2u ? 0 : rx_at + 1;
        d->addr |= 1u;
        isr |= 2u;
        return true;
    }
};

GemModel* g_model = nullptr;

struct Rig {
    GemModel gem;
    abi::IoRing ring{};
    net::NicDev* nic = nullptr;
    Rig() {
        ring.mask = abi::kRingCapacity - 1u;
        g_model = &gem;
        fake::log.clear();
        fake::device = [this] { gem.work(); };
    }
    bool probe(bool with_mac = true) {
        abi::PlatformDevInfo info{};
        info.mmio_va = kRegs, info.mmio_size = 0x4000, info.irq = 166, info.clock_hz = 200000000, info.dma_offset = kOffset;
        if (with_mac) for (uint8_t i = 0; i < 6; ++i) info.mac[i] = uint8_t(0x2C + i * 4);
        nic = net::probe_cadence_gem(ring, info);
        return nic != nullptr;
    }
    ~Rig() {
        for (const std::string& e : gem.errors) std::printf("model: %s\n", e.c_str());
        CHECK(gem.errors.empty());
        if (nic) nic->stop(nic, ring), net::nic_free(nic);
        fake::device = nullptr;
    }
};

Bytes frame(size_t n, uint8_t seed) {
    Bytes f(n);
    for (size_t i = 0; i < n; ++i) f[i] = uint8_t(seed + i * 7);
    f[12] = 0x88, f[13] = 0xB5;
    return f;
}

void test_probe() {
    Rig r;
    CHECK(r.probe());
    if (!r.nic) return;
    CHECK(r.gem.regs[0x88] == 0x3834302Cu && r.gem.regs[0x8C] == 0x403Cu);
    CHECK(r.gem.regs[0x0C] == 1 && (r.gem.regs[0] & 0x1Cu) == 0x1Cu && r.gem.mask);
    CHECK(r.gem.aux[7] & 0x100u && r.gem.shadow[3] == 0x201u); // both clocks delayed
    CHECK((r.gem.phy[0] & 0x1200u) == 0x1200u && r.gem.phy[9] & 0x200u);
    CHECK((r.gem.regs[4] >> 21 & 3u) == 1u);
}

void test_link() {
    Rig r;
    if (!r.probe()) return CHECK(false);
    CHECK(!r.nic->link_up(r.nic));
    constexpr struct { uint32_t mbit, bits; } kModes[] = {{1000, 0x402}, {100, 3}, {10, 2}};
    for (const auto& m : kModes) {
        r.gem.link(m.mbit);
        if (m.mbit == 10) r.gem.phy[5] = 0x0041;
        CHECK(r.nic->link_up(r.nic) && (r.gem.regs[4] & 0x403u) == m.bits);
    }
}

void test_send() {
    Rig r;
    if (!r.probe()) return CHECK(false);
    for (uint32_t i = 0; i < 200; ++i) {
        const Bytes f = frame(14 + i * 7, uint8_t(i));
        r.nic->tx_frame(r.nic, r.ring, f.data(), f.size());
        fake::pass(1);
        Bytes want = f;
        if (want.size() < 60) want.resize(60);
        CHECK(r.gem.sent.size() == i + 1 && r.gem.sent.back() == want);
    }
    r.gem.lose_start = true;
    const Bytes f = frame(100, 9);
    r.nic->tx_frame(r.nic, r.ring, f.data(), f.size());
    fake::pass(1);
    CHECK(r.gem.sent.size() == 200);
    r.nic->tx_poll(r.nic);
    fake::pass(1);
    CHECK(r.gem.sent.size() == 201);
    r.gem.fail_tx = true;
    r.nic->tx_frame(r.nic, r.ring, f.data(), f.size());
    fake::pass(1);
    r.nic->tx_poll(r.nic);
    r.nic->tx_frame(r.nic, r.ring, f.data(), f.size());
    fake::pass(1);
    CHECK(r.gem.sent.size() == 202 && r.gem.sent.back() == f);
    for (uint32_t i = 0; i < net::kTxCount + 5u; ++i) { // more than the ring has
        const Bytes one = frame(100, uint8_t(i));
        r.nic->tx_frame(r.nic, r.ring, one.data(), one.size());
    }
    fake::pass(1);
    CHECK(r.gem.sent.size() == 202 + net::kTxCount);
    for (uint32_t i = 0; i < net::kTxCount && 202 + i < r.gem.sent.size(); ++i) CHECK(r.gem.sent[202 + i] == frame(100, uint8_t(i)));
}

void test_offload() {
    Rig r;
    if (!r.probe()) return CHECK(false);
    Bytes f = frame(54, 1), data = frame(500, 3);
    f[12] = 8, f[13] = 0, f[23] = 6;
    net::TxOffload off{};
    off.flags = net::TxOffload::kCsumL4, off.csum_start = 34, off.csum_offset = 16;
    CHECK(r.nic->tx_frame_iov(r.nic, r.ring, f.data(), f.size(), data.data(), 300, data.data() + 300, 200, &off));
    fake::pass(1);
    Bytes want = f;
    want.insert(want.end(), data.begin(), data.end());
    want[50] = 0xAB, want[51] = 0xCD;
    CHECK(r.gem.sent.size() == 1 && r.gem.sent[0] == want);
    off.flags |= net::TxOffload::kTso;
    CHECK(!r.nic->tx_frame_iov(r.nic, r.ring, f.data(), f.size(), data.data(), 500, nullptr, 0, &off));
}

void test_receive() {
    Rig r;
    if (!r.probe()) return CHECK(false);
    const volatile uint8_t* p = nullptr;
    uint32_t len = 0, token = 0;
    CHECK(!r.nic->rx_pop(r.nic, &p, &len, &token));
    for (uint32_t i = 0; i < 300; ++i) {
        const Bytes f = frame(60 + i * 4, uint8_t(i));
        CHECK(r.gem.receive(f, i % 4));
        fake::pass(1);
        CHECK(fake::irq_pending);
        r.nic->ack_irq(r.nic);
        fake::pass(1);
        CHECK(!fake::irq_pending);
        CHECK(r.nic->rx_pop(r.nic, &p, &len, &token) && len == f.size() && !std::memcmp(const_cast<const uint8_t*>(p), f.data(), len));
        CHECK(r.nic->rx_csum_ok == (i % 4 >= 2));
        r.nic->rx_repost(r.nic, token);
    }
    for (uint32_t i = 0; i < net::kRxCount; ++i) CHECK(r.gem.receive(frame(64, uint8_t(i)), 0, i % 2));
    CHECK(!r.gem.receive(frame(64, 1))); // full
    uint32_t got = 0;
    while (r.nic->rx_pop(r.nic, &p, &len, &token)) ++got, r.nic->rx_repost(r.nic, token);
    CHECK(got == net::kRxCount / 2 && r.gem.receive(frame(64, 1)));
}

void test_others() {
    {
        Rig r;
        r.gem.clear_on_read = false, r.gem.regs[0x280] &= ~(1u << 23), r.gem.isr = 0x82;
        CHECK(r.probe(false) && !r.gem.isr);
        CHECK(r.nic && r.nic->mac[0] == 0x52);
        r.gem.isr = 2;
        if (r.nic) r.nic->ack_irq(r.nic);
        CHECK(!r.gem.isr);
    }
    {
        Rig r;
        r.gem.regs[0xFC] = 0x00010109; // MACB
        CHECK(!r.probe());
    }
    CHECK(fake::dma_bytes < 2u << 20);
}

} // namespace

uint32_t usr::host_mmio_read(uintptr_t addr, uint32_t) { return g_model->read(uint32_t(addr - kRegs)); }
void usr::host_mmio_write(uintptr_t addr, uint32_t, uint32_t v) { g_model->write(uint32_t(addr - kRegs), v); }

int main() {
    test_probe();
    test_link();
    test_send();
    test_offload();
    test_receive();
    test_others();
    return fake::result("gem_test");
}
