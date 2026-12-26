// Host test of the CI20 sound driver: HAL clock and pins, AIC, codec, DMA and output selection on a register model
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "jz4780_sound.h"

#include <algorithm>
#include <cstdlib>

#include "hal/hal.h"
#include "hal/common/percpu.h"

// In place of mips_hal.h, whose instructions no host can assemble
namespace mips_hal {
constexpr uintptr_t kKseg0Base = 0x80000000u;
constexpr uint32_t kPageSize = 4096;
constexpr uint32_t kRamPa = 0x100000;
alignas(4096) uint8_t g_ram[64 * 4096];
inline hal::PhysAddr virt_to_phys(uintptr_t va) { return va - reinterpret_cast<uintptr_t>(g_ram) + kRamPa; }
inline void cache_clean(hal::PhysAddr, size_t) {}
} // namespace mips_hal

#define CI20_HOST_TEST
#include "hal/mips/ci20/audio.h"

#include "drivers/ingenic-aic/player.h"

namespace {

using namespace snd::ingenic;

int g_checks = 0, g_failed = 0;

void expect(const char* what, uint64_t got, uint64_t want) {
    ++g_checks;
    if (got == want) return;
    ++g_failed;
    std::printf("FAIL %s: got %llu, want %llu\n", what, static_cast<unsigned long long>(got), static_cast<unsigned long long>(want));
}

model::Soc* g_soc = nullptr;

constexpr uint32_t kPlayPa = 0x30400000, kPlayBytes = 64u << 10; // above 512 MiB, as the kernel may give it
constexpr uint32_t kRecordAt = 4096;

struct FakeBoard final : Board {
    uint32_t sink = 0;    // rates of the monitor
    bool refuse = false;  // the display driver
    uint32_t stream = 0;

    uint64_t call(uint32_t op, uint64_t arg) {
        abi::PlatformCall c{};
        c.op = op, c.arg[0] = arg;
        return ci20::sound_call(c) ? ~uint64_t{0} : c.ret[0];
    }
    uint64_t now_us() override { return g_soc->ns / 1000; }
    void sleep_ms(uint32_t ms) override { g_soc->advance(ms * 1000); }
    bool clock(uint32_t hz) override { return call(abi::kAicClock, hz) == hz; }
    void mute(bool on) override { (void)call(abi::kAicMute, on); }
    bool jack() override { return call(abi::kAicJack, 0) == 1; }
    uint32_t hdmi_rates() override { return sink; }
    bool hdmi_stream(uint32_t rate) override {
        if (rate && refuse) return sink = 0, false;
        if (rate && static_cast<uint32_t>(g_soc->replay_hz() + 0.5) != rate) g_soc->violation("HDMI set up without its samples");
        stream = rate;
        return true;
    }
};

// Sample n of the stream; never silent, and left and right differ
int16_t ramp(uint64_t n) { return static_cast<int16_t>(1000 + n % 29989); }
int16_t constant(uint64_t) { return 16000; }

// Plays as the sound server does: looks every 10 ms, keeps 40 ms ahead
struct Bench {
    model::Soc soc;
    FakeBoard board;
    std::vector<uint8_t> mirror = std::vector<uint8_t>(kPlayBytes);
    std::vector<uint8_t> ring;
    Player player;
    int16_t (*signal)(uint64_t) = ramp;
    uint32_t rate = 0, offset = 0, last_wait = 0;
    uint64_t written = 0, played = 0; // frames
    bool running = false;

    static inline int boot_mute = -1; // as the HAL left the pin

    explicit Bench(uint32_t sink = 0, bool plugged = false) {
        g_soc = &soc;
        soc.plugged = plugged, board.sink = sink;
        static uint32_t first = ci20::g_devices.count();
        if (!ci20::g_devices.count()) {
            ci20::g_mem.set_direct(reinterpret_cast<uintptr_t>(mips_hal::g_ram) - mips_hal::kRamPa);
            ci20::g_mem.add(mips_hal::kRamPa, sizeof(mips_hal::g_ram));
            ci20::add_sound();
            boot_mute = soc.pin(3, 13);
        } else { // the HAL adds it once: only its pins and gates again
            ci20::gpio_output(ci20::kPortD, ci20::kHpMutePin, true);
            ci20::gpio_input(ci20::kPortE, ci20::kHpDetectPin);
            soc.clkgr0 = ~(ci20::kClkgr0Aic | ci20::kClkgr0Pdma), soc.dmac = 1u << 31 | 1u << 27 | 1;
        }
        const hal::PlatformDevice& d = ci20::g_devices.data()[first];
        const uint32_t mem_pa = static_cast<uint32_t>(d.regions[1].phys);
        uint8_t* const mem = mips_hal::g_ram + (mem_pa - mips_hal::kRamPa);
        std::memset(mem, 0x5a, d.regions[1].size);
        soc.memory = {{kPlayPa, kPlayBytes, mirror.data()}, {mem_pa, static_cast<uint32_t>(d.regions[1].size), mem}};
        Memory m;
        m.play = mirror.data(), m.play_pa = kPlayPa, m.play_bytes = kPlayBytes;
        m.desc = reinterpret_cast<volatile uint32_t*>(mem), m.desc_pa = mem_pa;
        m.record = reinterpret_cast<const volatile uint32_t*>(mem + kRecordAt), m.record_pa = mem_pa + kRecordAt;
        m.record_bytes = static_cast<uint32_t>(d.regions[1].size) - kRecordAt;
        const Io io{[](uintptr_t a) { return g_soc->read(static_cast<uint32_t>(a)); }, [](uintptr_t a, uint32_t v) { g_soc->write(static_cast<uint32_t>(a), v); },
                    [](uint32_t us) { g_soc->advance(us); }};
        player.init(io, static_cast<uintptr_t>(d.phys), static_cast<uintptr_t>(d.regions[0].phys), static_cast<uint32_t>(d.phys), board, m);
    }

    void fill() {
        for (const uint32_t frames = static_cast<uint32_t>(ring.size() / 4); written < played + rate * 40 / 1000; ++written) {
            uint8_t* const p = &ring[written % frames * 4];
            const int16_t l = signal(written), r = static_cast<int16_t>(-l);
            std::memcpy(p, &l, 2), std::memcpy(p + 2, &r, 2);
        }
    }

    bool open(uint32_t hz, uint32_t bytes = 32u << 10) {
        rate = hz, ring.assign(bytes, 0x3c), written = played = 0;
        return player.open(hz, ring.data(), bytes, offset = 0);
    }

    void follow() {
        const uint32_t bytes = static_cast<uint32_t>(ring.size());
        const uint32_t at = player.position(static_cast<uint32_t>(written - played) * 4), n = (at + bytes - offset) % bytes;
        for (uint32_t i = 0; i < n; i += 4) std::memset(&ring[(offset + i) % bytes], 0x3c, 4); // nothing may be heard of it
        offset = at, played += n / 4;
        if (played > written) written = played;
        if (running) fill();
    }

    void start() { fill(), running = true, player.run(true), follow(); }
    void pause() { running = false, player.run(false), follow(); }
    void tick(uint32_t ms = 10) {
        soc.advance(ms * 1000);
        last_wait = player.step();
        if (running) follow();
    }
    void play(uint32_t ms) { for (uint32_t t = 0; t < ms; t += 10) tick(); }
    void idle(uint32_t ms) { // called as often as it asks for
        for (const uint64_t end = soc.ns + ms * 1000'000ull; soc.ns < end;) {
            last_wait = player.step();
            soc.advance((last_wait ? last_wait : ms) * 1000);
        }
    }
    void awake() { idle(1000); }

    void clean(const char* where) {
        ++g_checks;
        if (soc.violations.empty()) return;
        ++g_failed;
        for (const std::string& v : soc.violations) std::printf("FAIL %s: %s\n", where, v.c_str());
        soc.violations.clear();
    }
};

struct Heard {
    size_t frames = 0; // audible ones
    uint64_t next = 0; // of the signal
    uint32_t wrong = 0, faded = 0;
};

// Follows ramp() through what was heard from a frame on; a fade is let pass
Heard follow_ramp(const std::vector<model::Frame>& out, size_t from, uint64_t expect_start) {
    Heard h;
    h.next = expect_start + 1; // the fade begins at 0
    for (size_t i = from; i < out.size(); ++i) {
        const int16_t l = out[i].l;
        if (!h.frames && !l) continue;
        if (!l && h.frames > h.faded + 100) break;
        ++h.frames;
        const int16_t want = ramp(h.next++);
        if (l == want && out[i].r == -l) continue;
        if (std::abs(l) < std::abs(want)) ++h.faded;
        else ++h.wrong;
    }
    return h;
}

int32_t largest_step(const std::vector<model::Frame>& out) {
    int32_t step = 0;
    for (size_t i = 1; i < out.size(); ++i) step = std::max({step, std::abs(out[i].l - out[i - 1].l), std::abs(out[i].r - out[i - 1].r)});
    return step;
}

int32_t peak(const std::vector<model::Frame>& out, size_t from = 0) {
    int32_t p = 0;
    for (size_t i = from; i < out.size(); ++i) p = std::max({p, std::abs(int32_t{out[i].l}), std::abs(int32_t{out[i].r})});
    return p;
}

void test_clock() {
    model::Soc soc;
    g_soc = &soc;
    ci20::SocIo io;
    for (const uint32_t hz : {12'000'000u, 12'288'000u, 11'289'600u, 8'192'000u, 24'576'000u}) {
        expect("clock set", static_cast<uint32_t>(ci20::set_audio_clock(io, hz)), 0);
        expect("exact", static_cast<uint64_t>(soc.sys_hz() * 1000 + 0.5), uint64_t{hz} * 1000);
    }
    expect("a rate it cannot make", ci20::set_audio_clock(io, 12'345'678) == abi::kErrInval, 1);
    expect("the clock before stays", static_cast<uint64_t>(soc.sys_hz()), 24'576'000);
    soc.clkgr0 = 0, soc.aiccr = 2;
    expect("refused under the replay", ci20::set_audio_clock(io, 12'000'000) == abi::kErrBusy, 1);
    soc.aiccr = 0, soc.lock_fails = 1;
    expect("no lock reported", ci20::set_audio_clock(io, 12'000'000) == abi::kErrIo, 1);
    expect("and no clock", static_cast<uint64_t>(soc.sys_hz()), 0);
    expect("the next try", static_cast<uint32_t>(ci20::set_audio_clock(io, 12'000'000)), 0);
    expect("stopped", ci20::set_audio_clock(io, 0) == 0 && soc.sys_hz() == 0 && !(soc.epll & 1), 1);
    for (const std::string& v : soc.violations) std::printf("clock: %s\n", v.c_str());
    expect("clock violations", soc.violations.size(), 0);
}

void test_hal() {
    Bench b;
    const hal::PlatformDevice& d = ci20::g_devices.data()[0];
    expect("device", d.phys == 0x10020000 && d.size == 0x1000 && d.kind == abi::kPlatformIngenicAic && d.region_count == 2, 1);
    expect("PDMA region", d.regions[0].phys == 0x13420000 && d.regions[0].size == 0x2000, 1);
    expect("gates", b.soc.clkgr0, ~(1u << 8 | 1u << 21));
    expect("muted at boot", static_cast<uint32_t>(Bench::boot_mute), 1);
    expect("empty jack", b.board.call(abi::kAicJack, 0), 0);
    b.soc.plugged = true;
    expect("plug", b.board.call(abi::kAicJack, 0), 1);
    expect("microphone switch follows", b.soc.pin(5, 14), 1);
    expect("other calls", b.board.call(9, 0), ~uint64_t{0});
    b.clean("HAL");
}

void test_jack_rates() {
    for (const uint32_t rate : model::kRates) {
        Bench b(0, true);
        b.awake();
        const size_t from = b.soc.jack.size();
        expect("open", b.open(rate), 1);
        b.start();
        b.play(1500);
        const Heard h = follow_ramp(b.soc.jack, from, 0);
        expect("sample rate", static_cast<uint64_t>(b.soc.replay_hz()), rate);
        expect("heard for more than a second", h.frames > rate * 5 / 4, 1);
        expect("samples lost or changed", h.wrong, 0);
        expect("faded in for 5 ms", h.faded >= rate / 250 && h.faded <= rate / 200, 1);
        expect("underruns", b.player.underruns(), 0);
        expect("position ahead by the FIFO at most", b.played >= h.frames && b.played <= h.frames + 32 + 8, 1);
        expect("codec answers", b.player.codec_timeouts(), 0);
        b.pause();
        b.idle(100);
        b.clean("jack");
    }
    Bench b(0, true);
    expect("192 kHz", b.open(192000), 0);
    expect("ring too short", b.open(48000, 1024), 0);
    expect("ring too long", b.open(48000, 128u << 10), 0);
}

void test_cold_start() {
    Bench b(0, true);
    (void)b.player.step();
    expect("open", b.open(48000), 1);
    b.start();
    uint32_t ms = 0;
    for (; b.played == 0 && ms < 2000; ms += 10) b.tick();
    std::printf("cold start: %u ms\n", ms);
    expect("before the server gives up", ms < 1000, 1);
    b.play(200);
    expect("from the first sample", follow_ramp(b.soc.jack, 0, 0).wrong, 0);
    b.clean("cold start");
}

void test_clicks(bool hdmi) {
    Bench b(hdmi ? 7 : 0, !hdmi);
    b.signal = constant;
    b.awake();
    const std::vector<model::Frame>& out = hdmi ? b.soc.hdmi : b.soc.jack;
    expect("open", b.open(48000), 1);
    b.start(), b.play(500);
    expect("loud", peak(out), 16000);
    for (uint32_t i = 0; i < 20; ++i) {
        b.pause();
        b.idle(7 + i * 3); // also within the fade
        if (i % 3 == 0) (void)b.open(48000);
        b.start(), b.play(60 + i);
    }
    b.pause();
    const uint64_t dry = b.soc.dry;
    b.idle(100);
    expect("silent", peak(out, out.size() - 2000), 0);
    expect("and the DMA stands still", b.soc.channel[4].dcs & 1, 0);
    expect("the link goes on for the next sound", b.soc.dry > dry && b.soc.replay_hz() == 48000, 1);
    b.idle(12000);
    expect("off after a while", static_cast<uint64_t>(b.soc.replay_hz()), 0);
    expect("mute of the jack", b.soc.pin(3, 13), 1);
    expect("no more polls", b.last_wait, 0);
    if (hdmi) expect("transmitter off", b.board.stream, 0), expect("no clock", static_cast<uint64_t>(b.soc.sys_hz()), 0);
    b.start(), b.play(1200);
    b.board.sink = 7;
    for (uint32_t i = 0; i < 4; ++i) b.soc.plugged = !b.soc.plugged, b.play(1500);
    b.pause(), b.idle(50);
    expect("moved between both", peak(b.soc.jack) == 16000 && peak(b.soc.hdmi) == 16000, 1);
    // 16000 over the 240 samples of a fade
    std::printf("%s: largest step %d\n", hdmi ? "HDMI" : "jack", largest_step(out));
    expect("no clicks", largest_step(b.soc.jack) <= 2 * 16000 / 240 && largest_step(b.soc.hdmi) <= 2 * 16000 / 240, 1);
    b.clean(hdmi ? "clicks on HDMI" : "clicks");
}

void test_pause_resumes() {
    Bench b(0, true);
    b.awake();
    (void)b.open(48000);
    b.start(), b.play(400), b.pause();
    const uint64_t at = b.played;
    b.idle(100);
    const size_t from = b.soc.jack.size();
    b.follow();
    expect("position stands", b.played, at);
    b.start(), b.play(300);
    const Heard h = follow_ramp(b.soc.jack, from, at);
    expect("goes on at the position", h.wrong == 0 && h.frames > 9600, 1);
    // Another ring, another rate
    b.pause();
    expect("next stream", b.open(44100, 16u << 10), 1);
    const size_t next = b.soc.jack.size();
    b.start(), b.play(300);
    expect("from its beginning", follow_ramp(b.soc.jack, next, 0).wrong, 0);
    expect("at its rate", static_cast<uint64_t>(b.soc.replay_hz()), 44100);
    b.clean("pause");
}

void test_late_server() {
    Bench b(0, true);
    b.awake();
    (void)b.open(48000);
    b.start(), b.play(300);
    b.soc.advance(60'000); // within the 80 ms, of which 40 have samples
    const size_t from = b.soc.jack.size();
    b.soc.advance(60'000); // not yet around the ring
    expect("silence instead of old samples", peak(b.soc.jack, from), 0);
    const size_t back = b.soc.jack.size();
    b.tick(), b.play(200);
    size_t next = back;
    while (next < b.soc.jack.size() && !b.soc.jack[next].l) ++next;
    uint32_t wrong = 0;
    for (size_t i = next + 1; i < b.soc.jack.size(); ++i) wrong += b.soc.jack[i].l != (b.soc.jack[i - 1].l - 1000 + 1) % 29989 + 1000;
    expect("then it goes on", next < back + 1000 && wrong == 0, 1);
    b.clean("late server");

    // Late right after the start, with old samples of another program behind the 40 ms
    Bench c(0, true);
    c.awake();
    (void)c.open(48000);
    c.start();
    while (!peak(c.soc.jack)) c.tick();
    c.soc.advance(60'000);
    const size_t end = c.soc.jack.size();
    c.soc.advance(40'000);
    expect("nothing behind the samples that are ready", peak(c.soc.jack, end), 0);
}

void test_hdmi() {
    for (const uint32_t rate : {32000u, 44100u, 48000u, 88200u, 96000u}) {
        Bench b(0x1f);
        b.idle(50);
        expect("open", b.open(rate), 1);
        b.start(), b.play(1200);
        const Heard h = follow_ramp(b.soc.hdmi, 0, 0);
        expect("HDMI rate", static_cast<uint64_t>(b.soc.replay_hz() * 1000 + 0.5), rate * 1000ull);
        expect("transmitter told", b.board.stream, rate);
        expect("no samples lost", h.wrong == 0 && h.frames > rate, 1);
        expect("underruns", b.player.underruns(), 0);
        expect("the jack stays muted", b.soc.pin(3, 13), 1);
        expect("the codec sleeps", b.soc.codec_writes, 0);
        b.pause(), b.idle(50);
        b.clean("HDMI");
    }
    Bench b(7);
    expect("rate that the monitor lacks", b.open(96000), 0);
    expect("rate that HDMI lacks", b.open(22050), 0);
    b.player.prefer(Output::kJack);
    expect("but the jack plays it", b.open(22050), 1);
    b.start(), b.play(1500);
    expect("on the jack", static_cast<uint64_t>(b.soc.replay_hz()), 22050);
    expect("with nothing plugged", follow_ramp(b.soc.jack, 0, 0).wrong, 0);
    b.clean("choice");
}

void test_routes() {
    Bench b(7);
    (void)b.open(48000);
    b.start(), b.play(500);
    expect("HDMI first", b.soc.hdmi.size() > 20000 && b.soc.jack.empty(), 1);
    b.soc.plugged = true;
    b.play(200), b.soc.plugged = false, b.play(500);
    expect("a contact that bounces", b.soc.jack.empty(), 1);
    b.soc.plugged = true;
    b.play(1500);
    expect("moved to the jack", std::strcmp(b.player.link_name(), "jack") == 0 && b.board.stream == 0, 1);
    const size_t last = b.soc.hdmi.size();
    expect("and only there", b.soc.replay_hz() == 48000 && b.soc.sys_hz() == 12e6, 1);
    const Heard first = follow_ramp(b.soc.hdmi, 0, 0);
    size_t at = 0;
    while (at < b.soc.jack.size() && !b.soc.jack[at].l) ++at;
    // Frames that the fade covered are played again, none is left out
    const Heard second = follow_ramp(b.soc.jack, 0, 0); // only its length is of use
    uint64_t resumed = 0;
    for (size_t i = at + 300; i < b.soc.jack.size() && !resumed; ++i) resumed = static_cast<uint64_t>(b.soc.jack[i].l - 1000) - (i - at);
    expect("goes on where it was", (first.frames - resumed + 29989) % 29989 < 48 * 20 && second.frames > 10000, 1);
    b.soc.plugged = false;
    b.play(1500);
    expect("back to HDMI", b.soc.hdmi.size() > last + 20000 && b.board.stream == 48000, 1);
    b.board.sink = 0;
    b.play(1500);
    expect("monitor gone", std::strcmp(b.player.link_name(), "jack"), 0);
    b.pause(), b.idle(100);
    b.board.sink = 7;
    b.board.refuse = true;
    (void)b.open(48000);
    b.start(), b.play(1500);
    expect("display driver that refuses", std::strcmp(b.player.link_name(), "jack"), 0);
    expect("underruns on the way", b.player.underruns(), 0);
    b.clean("routes");
}

int16_t voice(uint64_t n) { return static_cast<int16_t>(1 + n % 32749); }

void test_capture() {
    Bench b(7, true);
    b.soc.mic = voice;
    b.awake();
    std::vector<uint8_t> in(4800 * 4);
    std::vector<int16_t> got;
    const auto read = [&] {
        const int32_t n = b.player.record(in.data(), static_cast<uint32_t>(in.size()));
        for (int32_t i = 0; i < n; i += 4) {
            int16_t s[2];
            std::memcpy(s, &in[static_cast<size_t>(i)], 4);
            if (s[0] != s[1]) b.soc.violation("microphone on one side");
            got.push_back(s[0]);
        }
        return n;
    };
    expect("nothing at first", static_cast<uint32_t>(read()), 0);
    (void)b.open(44100);
    b.start();
    for (uint32_t t = 0; t < 1500; t += 10) b.tick(), (void)read();
    size_t jumps = 0;
    for (size_t i = 1; i < got.size(); ++i) jumps += got[i] != static_cast<int16_t>(got[i - 1] % 32749 + 1);
    expect("48 kHz while 44.1 kHz play", got.size() > 48000 && got.size() < 72000, 1);
    expect("nothing left out", jumps, 0);
    expect("playback goes on", follow_ramp(b.soc.jack, 0, 0).wrong, 0);
    got.clear();
    b.play(1000), (void)read();
    expect("overrun: only what comes from now on", got.size(), 0);
    b.play(100), (void)read();
    jumps = 0;
    for (size_t i = 1; i < got.size(); ++i) jumps += got[i] != static_cast<int16_t>(got[i - 1] % 32749 + 1);
    expect("whole again", got.size() > 4000 && jumps == 0, 1);
    expect("20 dB in the microphone amplifier", b.soc.cr[0x2e] == 5 && b.soc.cr[0x30] == 0, 1);
    b.player.set_boost(30);
    expect("30 dB: 10 more behind the converter", b.soc.cr[0x2e] == 5 && b.soc.cr[0x30] == 10, 1);
    b.player.record_stop();
    b.play(200);
    expect("microphone off", (b.soc.cr[0x11] & 0x30) == 0x30 && (b.soc.cr[0x18] & 0x10) && !(b.soc.aiccr & 1), 1);
    b.pause(), b.idle(50);
    b.clean("capture");

    Bench h(7);
    h.soc.mic = voice;
    (void)h.open(48000);
    h.start(), h.play(300);
    expect("busy while HDMI plays", h.player.record(in.data(), 4096) == abi::kErrBusy, 1);
    h.pause(), h.idle(100);
    int32_t n = h.player.record(in.data(), 4096);
    for (uint32_t t = 0; t < 1500 && n == 0; t += 10) h.tick(), n = h.player.record(in.data(), 4096);
    expect("records after it", n > 0, 1);
    h.player.record_stop(), h.idle(11000);
    expect("all off", h.last_wait == 0 && h.soc.sys_hz() == 0, 1);
    h.clean("capture beside HDMI");
}

void test_faults() {
    Bench b(0, true);
    b.soc.lock_fails = 2;
    (void)b.open(48000);
    b.start(), b.play(4000);
    expect("PLL that locks at the third try", follow_ramp(b.soc.jack, 0, 0).frames > 48000, 1);
    b.pause(), b.idle(50);
    b.clean("PLL");

    Bench c(0, true);
    c.soc.ramps_end = false;
    c.awake();
    (void)c.open(48000);
    c.start(), c.play(1500);
    expect("goes on without the codec's answer", c.player.codec_timeouts() == 1 && follow_ramp(c.soc.jack, 0, 0).frames > 40000, 1);
    c.clean("codec without events");

    // A server that ended with the DMA running
    Bench d(0, true);
    d.awake(), (void)d.open(48000), d.start(), d.play(200);
    d.soc.write(ci20::kI2sCdr, d.soc.i2scdr); // unchanged
    Player again;
    Memory none;
    const Io io{[](uintptr_t a) { return g_soc->read(static_cast<uint32_t>(a)); }, [](uintptr_t a, uint32_t v) { g_soc->write(static_cast<uint32_t>(a), v); },
                [](uint32_t us) { g_soc->advance(us); }};
    again.init(io, model::kAic, model::kPdma, model::kAic, d.board, none);
    expect("stopped by the next one", (d.soc.channel[4].dcs & 1) == 0 && (d.soc.aiccr & 3) == 0 && d.soc.jack_muted(), 1);
}

} // namespace

uint32_t ci20::reg_r(uint32_t addr) { return g_soc->read(addr); }
void ci20::reg_w(uint32_t addr, uint32_t v) { g_soc->write(addr, v); }

int main() {
    test_hal();
    test_clock();
    test_jack_rates();
    test_cold_start();
    test_clicks(false);
    test_clicks(true);
    test_pause_resumes();
    test_late_server();
    test_hdmi();
    test_routes();
    test_capture();
    test_faults();
    std::printf("%s: %d checks, %d failed\n", g_failed ? "FAILED" : "ingenic-aic OK", g_checks, g_failed);
    return g_failed ? 1 : 0;
}
