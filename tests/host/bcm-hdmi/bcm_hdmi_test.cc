// HDMI sound of the Raspberry Pi 0 to 4: player against a model of the transmitter, its FIFO and the DMA channel
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include <cmath>
#include <cstdio>
#include <cstring>
#include <map>
#include <string>
#include <vector>

#include "common/hwio.h"
#include "drivers/bcm-hdmi/player.h"

namespace {

int g_checks = 0, g_failed = 0;
#define CHECK(c) (++g_checks, (c) ? void() : (++g_failed, void(std::printf("line %d: %s\n", __LINE__, #c))))

using Player = snd::bcm::HdmiPlayer;
constexpr uintptr_t kCore = 0x10000, kHd = 0x20000, kDma = 0x30000;
constexpr uint32_t kRingBus = 0xC0400000u, kFifoBus = 0x7E808020u, kDmaRequest = 17;

// What a display gets: samples, channel status and the packets that go with them
struct Machine {
    alignas(32) uint8_t mem[Player::kBytes + Player::kControlBytes]{};
    std::map<uint32_t, uint32_t> core{}, hd{}, dma{};
    std::vector<int16_t> heard[2]{};
    std::vector<uint8_t> status{}; // of the last whole block
    std::vector<std::string> errors{};
    bool bcm2711 = false, running = false, fault = false;
    uint32_t at = 0, left = 0, next = 0, frame = ~0u;

    explicit Machine(bool b2711) : bcm2711(b2711) {
        core[scheduler()] = 3u;
        core[phy()] = ~0u;
        core[packets()] = 1u << 16 | 1u << 2; // the firmware sends the InfoFrame of the picture
    }
    uint32_t scheduler() const { return bcm2711 ? 0x7E0u : 0xC0u; }
    uint32_t packets() const { return bcm2711 ? 0x7BCu : 0xA0u; }
    uint32_t phy() const { return bcm2711 ? 0xF04u : 0x2C4u; }
    uint32_t control() const { return bcm2711 ? 0x10u : 0x14u; }
    void fail(const char* s) { errors.push_back(s); }
    uint32_t word(uint32_t bus) {
        if (bus < kRingBus || bus + 4u > kRingBus + sizeof(mem) || (bus & 3u)) return fail("DMA outside of the memory"), 0;
        return abi::rd_le32(mem + (bus - kRingBus));
    }
    void load(uint32_t block) {
        const uint32_t info = word(block);
        if ((block & 31u) || (info >> 16 & 31u) != kDmaRequest || !(info & 1u << 6) || !(info & 1u << 8) || (info & 0x492u)) fail("transfer information");
        at = word(block + 4u), left = word(block + 12u), next = word(block + 20u);
        if (word(block + 8u) != kFifoBus) fail("destination");
        if (!left || left > 65532u || (left & 7u)) fail("length for a lite channel");
    }
    void run(uint32_t frames) {
        if (!running) return;
        if ((hd[control()] & 0x30F9u) != 0x3028u) fail("DMA runs without the FIFO");
        for (uint32_t f = 0; f < frames; ++f) {
            uint32_t bits = 0;
            for (uint32_t ch = 0; ch < 2u; ++ch) {
                const uint32_t v = word(at), start = v & 15u;
                if (__builtin_popcount(v >> 4) & 1) fail("parity");
                if (v & 0x30000FF0u) fail("bits that are neither sample nor status");
                if (ch ? start != 4u : start != 8u && start != 2u) fail("start of a subframe");
                if (!ch && start == 8u) {
                    if (frame != ~0u && frame != 192u) fail("block without 192 frames");
                    frame = 0, status.assign(24, 0);
                }
                bits |= (v >> 30 & 1u) << ch;
                heard[ch].push_back(static_cast<int16_t>(v >> 12));
                at += 4u;
            }
            if (bits == 1u || bits == 2u) fail("channel status differs between the sides");
            if (frame < 192u) status[frame / 8u] = static_cast<uint8_t>(status[frame / 8u] | (bits & 1u) << frame % 8u);
            else fail("frame outside of a block");
            ++frame;
            if (!(left -= 8u)) load(next);
        }
    }
} *g_m = nullptr;

} // namespace

uint32_t usr::host_mmio_read(uintptr_t addr, uint32_t) {
    Machine& m = *g_m;
    if (addr == kDma + 0x0Cu) return m.at;
    if (addr == kDma) return (m.running ? 1u : 0u) | (m.fault ? 1u << 8 : 0u);
    if (addr >= kDma) return m.dma[static_cast<uint32_t>(addr - kDma)];
    if (addr >= kHd) return m.hd[static_cast<uint32_t>(addr - kHd)];
    const auto off = static_cast<uint32_t>(addr - kCore);
    return off == m.packets() + (m.bcm2711 ? 8u : 4u) ? m.core[m.packets()] & 0xFFFFu : m.core[off]; // what is being sent
}

void usr::host_mmio_write(uintptr_t addr, uint32_t, uint32_t v) {
    Machine& m = *g_m;
    if (addr >= kDma) {
        if (addr == kDma && (v >> 31)) return void((m.running = m.fault = false));
        if (addr == kDma && (v & 1u)) return m.running = true, m.frame = ~0u, m.load(m.dma[4]);
        if (addr == kDma + 4u && m.running) m.fail("control block changed while the channel runs");
        m.dma[static_cast<uint32_t>(addr - kDma)] = v;
    } else if (addr >= kHd) {
        const auto off = static_cast<uint32_t>(addr - kHd);
        if (off != m.control() && off > 0x2Cu) m.fail("unknown register of the FIFO");
        if (m.running) m.fail("FIFO changed while the DMA runs");
        m.hd[off] = v;
    } else {
        const auto off = static_cast<uint32_t>(addr - kCore), ram = m.bcm2711 ? 0x1B00u : 0x400u;
        if (off >= ram && (off < ram + 4u * 0x24u || off >= ram + 5u * 0x24u)) m.fail("packet of somebody else");
        if (off >= ram && (m.core[m.packets()] & 1u << 4)) m.fail("packet changed while it is sent");
        if (off == m.scheduler()) m.fail("mode of the display changed");
        m.core[off] = v;
    }
}

namespace {

std::vector<uint8_t> tone(uint32_t frames, uint32_t from) {
    std::vector<uint8_t> out(frames * 4u);
    for (uint32_t i = 0; i < frames; ++i)
        for (uint32_t ch = 0; ch < 2u; ++ch)
            abi::wr_le16(&out[i * 4u + ch * 2u], static_cast<uint16_t>(static_cast<int16_t>(std::lround(32767 * std::sin((ch ? 0.13 : 0.05) * (from + i))))));
    return out;
}

snd::bcm::Dma dma_of(Machine& m) { return {kDma, kFifoBus, kDmaRequest, m.mem, kRingBus}; }

void test_play(bool bcm2711, uint32_t rate, uint32_t clock, uint32_t pixel) {
    Machine m(bcm2711);
    g_m = &m;
    Player p;
    CHECK(p.init(dma_of(m), kCore, kHd, bcm2711, clock, pixel) && p.rate() == 48000u);
    CHECK(p.set_rate(rate) == rate && !m.running && !p.poll());
    const uint32_t total = rate;
    for (uint32_t done = 0; done < total;) {
        const uint32_t n = std::min(total - done, rate / 100u);
        const auto pcm = tone(n, done);
        CHECK(p.write(pcm.data(), n, 100) == n);
        done += n;
        if (done > rate / 10u) m.run(rate / 100u);
        CHECK(p.poll());
    }
    for (int i = 0; i < 300 && p.poll(); ++i) m.run(rate / 200u);
    CHECK(!p.poll() && p.underruns() == 0u);
    m.run(Player::kBytes / 8u * 3u);

    // Every sample as it went in, once, silence around them
    const auto all = tone(total, 0);
    size_t first = 0;
    while (first < m.heard[1].size() && !m.heard[0][first] && !m.heard[1][first]) ++first;
    CHECK(first > 0 && first + total < m.heard[0].size());
    --first; // sin(0)
    bool same = first + total <= m.heard[0].size(), silent = true;
    for (uint32_t i = 0; same && i < total; ++i)
        for (uint32_t ch = 0; ch < 2u; ++ch) same &= m.heard[ch][first + i] == static_cast<int16_t>(abi::rd_le16(&all[i * 4u + ch * 2u]));
    for (size_t i = first + total; i < m.heard[0].size(); ++i) silent &= !m.heard[0][i] && !m.heard[1][i];
    CHECK(same);
    CHECK(silent);
    const uint8_t fs = rate == 32000u ? 3 : rate == 44100u ? 0 : 2;
    CHECK(m.status.size() == 24u && m.status[0] == 4u && !m.status[1] && !m.status[2] && m.status[3] == fs && m.status[4] == 2u);

    // Rate of the FIFO and of the clock in the display: CTS and N
    const uint32_t smp = m.hd[bcm2711 ? 0x20u : 0x2Cu], fmt = m.hd[bcm2711 ? 0x18u : 0x1Cu];
    const double got = double(clock) * ((smp & 0xFFu) + 1u) / (smp >> 8);
    CHECK(std::fabs(got - rate) < rate * 2e-6);
    CHECK(fmt == ((rate == 32000u ? 7u : rate == 44100u ? 8u : 9u) << 8 | 2u << 16));
    const uint32_t crp = bcm2711 ? 0x7C8u : 0xA8u, n = m.core[crp] & 0xFFFFFu, cts = m.core[crp + 4u];
    CHECK((m.core[crp] >> 24 & 1u) && n == (rate == 32000u ? 4096u : rate == 44100u ? 6272u : 6144u) && cts == m.core[crp + 8u]);
    CHECK(std::fabs(double(pixel) * n / (128.0 * cts) - rate) < rate * 2e-5);
    CHECK(m.core[bcm2711 ? 0x79Cu : 0x90u] == (bcm2711 ? 0x10u : 0x08u));
    CHECK(m.core[bcm2711 ? 0x7A0u : 0x94u] == 0x0C000003u && m.core[bcm2711 ? 0x7B8u : 0x9Cu] == 0x21002003u);
    CHECK(m.core[m.phy()] == ~(bcm2711 ? 1u << 4 : 1u << 25));

    // Audio InfoFrame next to the one that was there
    CHECK(m.core[m.packets()] == (1u << 16 | 1u << 4 | 1u << 2));
    uint8_t frame[35], sum = 0;
    for (uint32_t w = 0, o = 0; w < 9u; ++w) {
        const uint32_t v = m.core[(bcm2711 ? 0x1B00u : 0x400u) + 4u * 0x24u + w * 4u];
        for (uint32_t i = 0; i < (w & 1u ? 4u : 3u) && o < 35u; ++i) frame[o++] = static_cast<uint8_t>(v >> i * 8u);
    }
    for (uint32_t i = 0; i < 14u; ++i) sum = static_cast<uint8_t>(sum + frame[i]);
    CHECK(frame[0] == 0x84 && frame[1] == 1 && frame[2] == 10 && frame[4] == 1 && !frame[5] && sum == 0);
    CHECK(m.errors.empty());
    if (!m.errors.empty()) std::printf("  model: %s\n", m.errors[0].c_str());
}

void test_changes() {
    Machine m(false);
    g_m = &m;
    Player p;
    CHECK(p.init(dma_of(m), kCore, kHd, false, 163'682'864, 148'500'000));
    CHECK(p.set_rate(8000) == 32000u && p.set_rate(22050) == 32000u && p.set_rate(44099) == 44100u && p.set_rate(96000) == 48000u);
    const auto pcm = tone(48000, 0);
    const uint32_t room = p.write(pcm.data(), 48000, 50);
    CHECK(room > 12000u && room < Player::kBytes / Player::kFrame && !p.write(pcm.data(), 10, 50));
    m.run(2000);
    int peak = 0;
    for (const int16_t s : m.heard[0]) peak = std::max(peak, std::abs(int(s)));
    CHECK(peak > 16300 && peak <= 16384);
    CHECK(p.set_rate(44100) == 44100u && m.running);
    m.fault = true, m.running = false;
    (void)p.poll();
    CHECK(m.running && !m.fault && p.underruns() == 1u && m.errors.empty());
    if (!m.errors.empty()) std::printf("  model: %s\n", m.errors[0].c_str());

    Machine dvi(true);
    g_m = &dvi, dvi.core[dvi.scheduler()] = 0u;
    Player none;
    CHECK(!none.init(dma_of(dvi), kCore, kHd, true, 108'000'000, 148'500'000) && dvi.hd.empty());
    dvi.core[dvi.scheduler()] = 3u;
    CHECK(!none.init(dma_of(dvi), kCore, kHd, true, 108'000'000, 0) && !none.init(dma_of(dvi), kCore, kHd, true, 0, 148'500'000));
}

void test_edid() {
    const auto has = [](std::vector<std::vector<uint8_t>> blocks) {
        return snd::bcm::display_has_sound([&](uint32_t n, uint8_t (&b)[128]) {
            if (n >= blocks.size()) return false;
            std::memcpy(b, blocks[n].data(), 128);
            return true;
        });
    };
    std::vector<uint8_t> base(128), cea(128), other(128);
    for (int i = 1; i < 7; ++i) base[static_cast<size_t>(i)] = 0xFF;
    cea[0] = 2, cea[1] = 3, cea[3] = 0x40;
    other[0] = 0x70, other[1] = 0x13, other[3] = 0x40; // DisplayID
    CHECK(!has({}) && !has({base}) && !has({base, cea})); // none, without an extension, one that is not announced
    base[126] = 1;
    CHECK(has({base, cea}) && !has({base, other}) && !has({base}) && !has({cea, cea}));
    base[126] = 2;
    CHECK(has({base, other, cea}));
    cea[3] = 0xB0;
    CHECK(!has({base, other, cea}));
    cea[1] = 1, cea[3] = 0x40; // the first version has no such bit
    CHECK(!has({base, other, cea}));
}

} // namespace

int main() {
    for (const uint32_t rate : {32000u, 44100u, 48000u}) {
        test_play(false, rate, 163'682'000, 148'500'000);
        test_play(false, rate, 250'000'000, 25'175'000);
        test_play(true, rate, 108'000'000, 297'000'000);
    }
    test_changes();
    test_edid();
    std::printf("%s: %d checks, %d failed\n", g_failed ? "FAIL" : "PASS", g_checks, g_failed);
    return g_failed != 0;
}
