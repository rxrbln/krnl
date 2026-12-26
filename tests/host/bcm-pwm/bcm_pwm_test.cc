// Headphone jack of the Raspberry Pi 1 to 4: player and setup against models of the PWM block, DMA and clock manager
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include <cmath>
#include <cstdio>
#include <map>
#include <string>
#include <vector>

#include "common/hwio.h"
#include "drivers/bcm-pwm/player.h"
#include "hal/common/bcm2835_audio.h"
#include "hal/common/bcm2835_rng.h"

namespace {

int g_checks = 0, g_failed = 0;
#define CHECK(c) (++g_checks, (c) ? void() : (++g_failed, void(std::printf("line %d: %s\n", __LINE__, #c))))

using Player = snd::bcm::PwmPlayer;
constexpr uintptr_t kPwm = 0x1000, kDma = 0x2000;
constexpr uint32_t kRingBus = 0xC0400000u, kFifoBus = 0x7E20C018u;

struct Machine {
    alignas(32) uint8_t mem[Player::kBytes + Player::kControlBytes]{};
    std::map<uint32_t, uint32_t> pwm{}, dma{};
    std::vector<uint32_t> heard[2]{}; // both channels
    std::vector<std::string> errors{};
    bool present = true, ram = false, running = false, fault = false;
    uint32_t at = 0, left = 0, next = 0, request = 5;

    void fail(const char* s) { errors.push_back(s); }
    uint32_t word(uint32_t bus) {
        if (bus < kRingBus || bus + 4u > kRingBus + sizeof(mem) || (bus & 3u)) return fail("DMA outside of the memory"), 0;
        return abi::rd_le32(mem + (bus - kRingBus));
    }
    void load(uint32_t block) {
        if (block & 31u) fail("control block not at a multiple of 32 bytes");
        const uint32_t info = word(block);
        if ((info >> 16 & 31u) != request || !(info & 1u << 6) || !(info & 1u << 8) || (info & 0x492u)) fail("transfer information");
        at = word(block + 4u), left = word(block + 12u), next = word(block + 20u);
        if (word(block + 8u) != kFifoBus) fail("destination");
        if (!left || left > 65532u || (left & 7u)) fail("length for a lite channel");
    }
    void run(uint32_t frames) { // as the PWM block asks for them
        const uint32_t ctl = pwm[0x00];
        if (!running) return;
        if ((ctl & 0x2121u) != 0x2121u || (ctl & 0x606u) || !(pwm[0x08] >> 31)) fail("DMA runs without the PWM block");
        for (uint32_t f = 0; f < frames; ++f) {
            for (auto& ch : heard) {
                const uint32_t v = word(at);
                if (v >= pwm[0x10]) fail("value outside of the range");
                ch.push_back(v);
                at += 4u;
            }
            if (!(left -= 8u)) load(next);
        }
    }
} *g_m = nullptr;

} // namespace

uint32_t usr::host_mmio_read(uintptr_t addr, uint32_t) {
    Machine& m = *g_m;
    if (addr >= kDma) {
        if (addr == kDma + 0x0Cu) return m.at;
        if (addr == kDma) return (m.running ? 1u : 0u) | (m.fault ? 1u << 8 : 0u);
        return m.dma[static_cast<uint32_t>(addr - kDma)];
    }
    return m.present ? m.pwm[static_cast<uint32_t>(addr - kPwm)] : 0u;
}

void usr::host_mmio_write(uintptr_t addr, uint32_t, uint32_t v) {
    Machine& m = *g_m;
    if (addr < kDma) {
        const auto off = static_cast<uint32_t>(addr - kPwm);
        if ((off == 0x10u || off == 0x20u) && (m.pwm[0] & 0x101u)) m.fail("range changed while the channel runs");
        m.pwm[off] = off == 0u && !m.ram ? v & ~0x40u : v;
        return;
    }
    if (addr == kDma && (v >> 31)) return void((m.running = m.fault = false));
    if (addr == kDma && (v & 1u)) {
        m.running = true;
        return m.load(m.dma[4]);
    }
    if (addr == kDma + 4u && m.running) m.fail("control block changed while the channel runs");
    m.dma[static_cast<uint32_t>(addr - kDma)] = v;
}

namespace {

std::vector<uint8_t> tone(uint32_t frames, uint32_t from, double amp, uint32_t rate) { // left 440 Hz, right 1 kHz
    std::vector<uint8_t> out(frames * 4u);
    for (uint32_t i = 0; i < frames; ++i) {
        for (uint32_t ch = 0; ch < 2u; ++ch) {
            const double s = amp * std::sin(2 * M_PI * (ch ? 1000 : 440) * (from + i) / rate);
            abi::wr_le16(&out[i * 4u + ch * 2u], static_cast<uint16_t>(static_cast<int16_t>(std::lround(s))));
        }
    }
    return out;
}

void test_player(uint32_t clock, uint32_t rate, bool right_first) {
    Machine m;
    g_m = &m;
    Player p;
    CHECK(p.init({kDma, kFifoBus, 5, m.mem, kRingBus}, kPwm, clock, right_first));
    CHECK(p.rate() == 48000u && p.set_rate(rate) && p.rate() == rate && !p.set_rate(7999) && !p.set_rate(48001));
    CHECK(!m.running && !p.poll());
    const uint32_t ms = rate / 1000u, total = rate; // a second
    for (uint32_t done = 0; done < total;) { // 100 ms ahead, looked at every 10 ms
        const uint32_t n = total - done < 10u * ms ? total - done : 10u * ms;
        const auto pcm = tone(n, done, 20000, rate);
        CHECK(p.write(pcm.data(), n, 100) == n);
        done += n;
        if (done > 100u * ms) m.run(10u * ms);
        CHECK(p.poll());
    }
    CHECK(m.pwm[0x10] == (clock + rate / 2) / rate && m.pwm[0x20] == m.pwm[0x10]);
    for (int i = 0; i < 300 && p.poll(); ++i) m.run(5u * ms);
    CHECK(!p.poll() && p.underruns() == 0);
    m.run(Player::kBytes / 8u * 3u); // nothing comes back
    const double range = m.pwm[0x10];

    // Without the ramp, both sides come out as they went in and where they belong.
    const size_t ramp = rate * 20u / 1000u;
    CHECK(m.heard[0][0] == 0u && m.heard[0].size() > ramp + total);
    bool rises = true;
    for (size_t i = 1; i < ramp; ++i) rises &= m.heard[0][i] >= m.heard[0][i - 1] && m.heard[0][i] <= range / 2;
    CHECK(rises);
    const std::vector<uint32_t>&left = m.heard[right_first], &right = m.heard[!right_first];
    double err = 0, sum = 0, worst = 0;
    for (uint32_t i = 0; i < total; ++i) {
        for (uint32_t ch = 0; ch < 2u; ++ch) {
            const double s = std::lround(20000 * std::sin(2 * M_PI * (ch ? 1000 : 440) * i / rate));
            const double got = ((ch ? right : left)[ramp + i]) * 65536.0 / range - 32768.0;
            err = std::fmax(err, std::fabs(got - s));
            if (!ch) sum += got - s, worst = std::fmax(worst, std::fabs(sum)); // the rounding evens itself out
        }
    }
    CHECK(err <= 65536.0 / range + 1);
    CHECK(worst <= 65536.0 / range + 1);
    bool silent = true;
    for (size_t i = ramp + total; i < m.heard[0].size(); ++i) silent &= m.heard[0][i] == uint32_t(range) / 2 && m.heard[1][i] == uint32_t(range) / 2;
    CHECK(silent);
    CHECK(m.errors.empty());
    for (const auto& e : m.errors) { std::printf("  model: %s\n", e.c_str()); break; }
}

void test_late_and_full() {
    Machine m;
    g_m = &m;
    Player p;
    CHECK(p.init({kDma, kFifoBus, 5, m.mem, kRingBus}, kPwm, 125'000'000, false));
    const auto pcm = tone(48000, 0, 30000, 48000);
    const uint32_t room = p.write(pcm.data(), 48000, 100); // more than fits
    CHECK(room > 48000u / 4u && room < Player::kBytes / Player::kFrame);
    CHECK(p.write(pcm.data(), 100, 100) == 0u);
    m.run(480);
    CHECK(p.write(pcm.data(), 48000, 100) == 480u);
    for (int i = 0; i < 38; ++i) m.run(480), (void)p.poll(); // it runs dry
    m.run(480);
    CHECK(p.poll()); // for a while it looks out for more
    CHECK(p.write(pcm.data(), 480, 100) == 480u && p.underruns() == 1u);
    const size_t from = m.heard[0].size();
    m.run(1000);
    uint32_t peak = 0;
    for (size_t i = from; i < m.heard[0].size(); ++i) peak = std::max(peak, m.heard[0][i]);
    CHECK(peak > 2300u); // the late samples are heard
    CHECK(p.set_rate(44100) && m.running && m.pwm[0x10] == 2834u);

    // An error of the DMA starts it again.
    m.fault = true, m.running = false;
    (void)p.poll();
    CHECK(m.running && !m.fault);
    CHECK(m.errors.empty());

    Machine memory; // in place of the block
    g_m = &memory, memory.ram = true;
    Player no_block;
    CHECK(!no_block.init({kDma, kFifoBus, 5, memory.mem, kRingBus}, kPwm, 125'000'000, false) && !memory.running);
    g_m = &m;

    m.present = false;
    Player none;
    CHECK(!none.init({kDma, kFifoBus, 5, m.mem, kRingBus}, kPwm, 125'000'000, false));
}

void test_volume() {
    Machine m;
    g_m = &m;
    Player p;
    CHECK(p.init({kDma, kFifoBus, 5, m.mem, kRingBus}, kPwm, 125'000'000, false));
    const auto pcm = tone(4800, 0, 32000, 48000);
    CHECK(p.write(pcm.data(), 4800, 50) == 4800u);
    m.run(960 + 4800);
    uint32_t low = ~0u, high = 0;
    for (size_t i = 960; i < 960 + 4800; ++i) low = std::min(low, m.heard[0][i]), high = std::max(high, m.heard[0][i]);
    CHECK(std::abs(int(high) - (1302 + 636)) < 3 && std::abs(int(low) - (1302 - 636)) < 3);
}

// --- Setup in the HAL ---

void test_jacks() {
    using hal::bcm::audio_jack;
    struct Case { uint32_t revision; int left, right; bool pwm1; };
    const Case cases[] = {
        {0x0002, 40, 45, false}, {0x000F, 40, 45, false}, {0x100000E, 40, 45, false}, // B, one with overvoltage
        {0x0010, 45, 40, false}, {0x0011, 0, 0, false}, {0x0012, 45, 40, false}, {0x0013, 45, 40, false}, {0x0014, 0, 0, false}, {0x0015, 45, 40, false},
        {0x900021, 45, 40, false}, {0x900032, 45, 40, false}, {0xA01041, 45, 40, false}, {0xA21041, 45, 40, false}, // A+, B+, 2B
        {0x920092, 0, 0, false}, {0x9000C1, 0, 0, false}, {0x902120, 0, 0, false}, {0x900061, 0, 0, false}, {0xA020A0, 0, 0, false}, // Zeros, modules
        {0xA02082, 41, 40, false}, {0xA020D3, 41, 40, false}, {0x9020E0, 41, 40, false}, {0xB03115, 41, 40, true}, {0xC03130, 0, 0, false}, {0xC04170, 0, 0, false}, {0, 0, 0, false}};
    for (const Case& c : cases) {
        const hal::bcm::AudioJack j = audio_jack(c.revision);
        CHECK(j.left == c.left && j.right == c.right && j.pwm1 == c.pwm1 && j.present() == (c.left != 0));
        if (j.present()) CHECK((std::string(j.compat()) == abi::kBcmAudioLeftRight) == (c.left == 40));
    }
    CHECK(hal::bcm::first_header(0x02) && hal::bcm::first_header(0x1000003) && !hal::bcm::first_header(0x04) && !hal::bcm::first_header(0x0E));
    CHECK(!hal::bcm::first_header(0x900002) && !hal::bcm::first_header(0xA02082) && !hal::bcm::first_header(0));
    CHECK(hal::bcm::audio_dma_channel(0x7F35) == 10u && hal::bcm::audio_dma_channel(0x71F5) == 8u && hal::bcm::audio_dma_channel(0x3C) == 5u);
    CHECK(hal::bcm::audio_dma_channel(0) == 32u && hal::bcm::audio_dma_channel(0x7800) == 32u);
    CHECK(hal::bcm::vc_ram_alias(0x20980000u) == 0x40000000u && hal::bcm::vc_ram_alias(0x3F980000u) == 0xC0000000u && hal::bcm::vc_ram_alias(0xFE980000u) == 0xC0000000u);
    CHECK(hal::bcm::vc_peripheral(0x2020C018u) == 0x7E20C018u && hal::bcm::vc_peripheral(0xFE20C818u) == 0x7E20C818u);
}

struct Clocks {
    std::map<uintptr_t, uint32_t> regs{};
    int busy = 0;
    bool stuck = false;
    std::vector<std::string> errors{};
    uint32_t read(uintptr_t a) {
        if (a != 0xA0) return regs[a];
        if (busy && !stuck) --busy;
        return regs[a] | (busy ? 0x80u : 0u);
    }
    void write(uintptr_t a, uint32_t v) {
        if (v >> 24 != 0x5Au) return void(errors.push_back("password"));
        v &= 0xFFFFFFu;
        if (a == 0xA4 && (busy || (regs[0xA0] & 0x10u))) errors.push_back("divider changed while the clock runs");
        if (a == 0xA0 && ((v ^ regs[a]) & 0xFu) && ((v & 0x10u) || busy)) errors.push_back("source changed together with the enable bit or while busy");
        if (a == 0xA0 && (regs[a] & 0x10u) && !(v & 0x10u)) busy = 3;
        regs[a] = v;
    }
};

void test_clock() {
    struct Case { uint32_t crystal, ctl, frac, post, ana1; bool b2711; uint32_t want, divider, source; };
    const Case cases[] = {
        {19'200'000, 0x21000 | 104, 174763, 4, 0, false, 125'000'000, 4, 6},     // 2 GHz / 4 = 500 MHz
        {19'200'000, 0x21000 | 52, 87382, 4, 1u << 14, false, 125'000'000, 4, 6}, // with the prescaler
        {19'200'000, 0x21000 | 104, 174764, 4, 0, false, 125'000'000, 4, 6},     // a few Hz more
        {54'000'000, 0x21000 | 55, 582542, 4, 1u << 14, true, 125'000'000, 6, 6}, // 3 GHz / 4 = 750 MHz, no prescaler there
        {19'200'000, 0, 0, 0, 0, false, 19'200'000, 1, 1},                       // no PLL: the crystal
    };
    for (const Case& c : cases) {
        Clocks k;
        k.regs = {{0x1140, c.ctl}, {0x1240, c.frac}, {0x1540, c.post}, {0x1054, c.ana1}, {0xA0, 0x11}};
        const uint32_t hz = hal::bcm::start_pwm_clock(0, c.crystal, c.b2711, [&](uintptr_t a) { return k.read(a); }, [&](uintptr_t a, uint32_t v) { k.write(a, v); });
        CHECK(std::abs(int64_t{hz} - int64_t{c.want}) < 10);
        CHECK(k.regs[0xA4] == c.divider << 12 && k.regs[0xA0] == (0x10u | c.source));
        CHECK(k.errors.empty());
        for (const auto& e : k.errors) std::printf("  model: %s\n", e.c_str());
    }
    Clocks k;
    k.regs[0xA0] = 0x11, k.stuck = true;
    CHECK(hal::bcm::start_pwm_clock(0, 19'200'000, false, [&](uintptr_t a) { return k.read(a); }, [&](uintptr_t a, uint32_t v) { k.write(a, v); }) == 0u);
}

// hsm: divider of the clock that the HDMI transmitter runs at, 0 when it is off
void test_setup(uint32_t revision, uint32_t channels, bool b2711, uint32_t hsm, bool want_jack, bool want_hdmi) {
    alignas(16) static uint32_t gpio_regs[64];
    for (uint32_t& r : gpio_regs) r = 0;
    Clocks k;
    k.regs = {{0x88, hsm ? 0x16u : 6u}, {0x8C, hsm}, {0x1140, 0x21000u | 104u}, {0x1240, 174763u}, {0x1540, 4u}}; // 500 MHz
    const auto before = k.regs;
    std::map<uintptr_t, uint32_t> other;
    const hal::bcm::Gpio gpio{.base = reinterpret_cast<uintptr_t>(gpio_regs)};
    std::vector<hal::PlatformDevice> devs;
    const auto tag = [&](uint32_t t, uint32_t (&v)[2]) {
        v[0] = t == hal::bcm::kTagGetBoardRevision ? revision : t == hal::bcm::kTagGetDmaChannels ? channels : 0;
        return true;
    };
    hal::bcm::setup_audio(0x3F000000u, gpio, 0, 19'200'000, b2711, tag, [&](const hal::PlatformDevice& d) { devs.push_back(d); },
                          [&](uintptr_t a) { return a >= 0x101000 ? k.read(a - 0x101000) : other[a]; },
                          [&](uintptr_t a, uint32_t v) { if (a >= 0x101000) k.write(a - 0x101000, v); else other[a] = v; });
    CHECK(devs.size() == 2u * want_jack + want_hdmi && k.errors.empty());
    if (devs.size() != 2u * want_jack + want_hdmi) return;
    const auto jack = hal::bcm::audio_jack(revision);
    uint32_t used = 0;
    const auto channel = [&](uint64_t phys) { // of those that are free, each once, and switched on
        const uint32_t n = static_cast<uint32_t>(phys - 0x3F007000u) / 0x100u;
        CHECK((phys & 0xFFu) == 0 && n < 11u && (channels >> n & 1u) && !(used >> n & 1u));
        used |= 1u << n;
    };
    if (want_jack) {
        CHECK(gpio.function(jack.left) == 4u && gpio.function(jack.right) == 4u);
        CHECK(devs[0].phys == (b2711 ? 0x3F20C800u : 0x3F20C000u) && devs[0].clock_khz == 125'000u && devs[0].compat == std::string(jack.compat()));
        channel(devs[1].phys);
    } else {
        CHECK(!gpio_regs[4]);
    }
    if (want_hdmi) {
        const hal::PlatformDevice& d = devs.back();
        CHECK(d.kind == abi::kPlatformBcmHdmiAudio && d.region_count == 2u && d.phys == (b2711 ? 0x3FF00000u : 0x3F902000u));
        CHECK(d.regions[0].phys == (b2711 ? 0x3FF20000u : 0x3F808000u) && d.clock_khz == (b2711 ? 108'000u : 163'682u));
        channel(d.regions[1].phys);
    }
    CHECK(other[0x7FF0] == used && k.regs.at(0x88) == before.at(0x88) && k.regs.at(0x8C) == before.at(0x8C));
}

void test_rng() {
    uint32_t regs[16]{};
    hal::bcm::Rng r{reinterpret_cast<uintptr_t>(regs)};
    uint64_t v = 0;
    r.init();
    CHECK(regs[0] == 1u && regs[1] == 0x40000u && !regs[4] && !r.get(&v));
    regs[1] = 3u << 24, regs[2] = 0x12345678u;
    CHECK(r.get(&v) && v == 0x1234567812345678ull);
    uint32_t regs2[16]{};
    regs2[0] = 0xA1000u | 0x1FFFu;
    hal::bcm::Rng n{reinterpret_cast<uintptr_t>(regs2), true};
    n.init();
    CHECK(regs2[0] == (0xA0001u) && !n.get(&v));
    regs2[9] = 2u, regs2[8] = 0xCAFEBABEu;
    CHECK(n.get(&v) && v == 0xCAFEBABECAFEBABEull);
    regs2[6] = 1u << 31; // stays locked out: no numbers from it
    regs2[6] = 1u << 5;
    CHECK(!n.get(&v) && (regs2[0] & 1u));
}

} // namespace

int main() {
    for (const uint32_t clock : {125'000'000u, 19'200'000u})
        for (const uint32_t rate : {8000u, 22050u, 44100u, 48000u})
            for (const bool right_first : {false, true}) test_player(clock, rate, right_first);
    test_late_and_full();
    test_volume();
    test_jacks();
    test_clock();
    constexpr uint32_t kHsm = 0x30E0u; // 500 MHz / 3.0547
    test_setup(0xA21041, 0x7F35, false, kHsm, true, true);
    test_setup(0xB03115, 0x71F5, true, 0, true, true);
    test_setup(0x000E, 0x3C, false, 0, true, false);
    test_setup(0x9000C1, 0x7F35, false, kHsm, false, true);
    test_setup(0xA21041, 0x80, false, kHsm, true, false); // a channel only for the first
    test_setup(0xA21041, 0, false, kHsm, false, false);
    test_rng();
    std::printf("%s: %d checks, %d failed\n", g_failed ? "FAIL" : "PASS", g_checks, g_failed);
    return g_failed != 0;
}
