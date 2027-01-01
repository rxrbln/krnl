// Host test of the sound server: ring positions, conversion, mixing and the emulated OPL3
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "common/pcm_convert.h"
#include "hw/gus.h"
#include "snd/synth_plugin.h"
#include "synth/midi_synth.h"
#include "synth/opl3.h"
#include "common/pcm_position.h"
#include "snd-srv/ring_mem.h"

#include "vrtl/x86/sb_adpcm.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>

namespace usr {
void* malloc(size_t n) { return ::malloc(n); }
void free(void* p) { ::free(p); }
} // namespace usr

namespace {

int g_failed = 0, g_checks = 0;

void check(bool ok, const char* what, double got = 0) {
    ++g_checks;
    if (!ok) ++g_failed, printf("FAILED %s (%g)\n", what, got);
}

// How much of a frequency a signal has, 1 = a full sine of amplitude 1
double part(const std::vector<double>& s, double rate, double hz) {
    double re = 0, im = 0, weight = 0;
    for (size_t i = 0; i < s.size(); ++i) {
        const double w = 0.5 - 0.5 * std::cos(2 * M_PI * i / s.size()), a = 2 * M_PI * hz * i / rate;
        re += w * s[i] * std::cos(a), im += w * s[i] * std::sin(a), weight += w;
    }
    return 2 * std::hypot(re, im) / weight;
}

std::vector<uint8_t> tone(const snd::PcmFormat& f, double hz, double loud, size_t frames) {
    std::vector<int32_t> s;
    for (size_t i = 0; i < frames; ++i)
        for (uint32_t c = 0; c < f.channels; ++c) s.push_back(static_cast<int32_t>(std::sin(2 * M_PI * hz * i / f.rate) * loud * (1 << 23)));
    std::vector<uint8_t> out(frames * f.frame());
    snd::pcm_encode(s.data(), s.size(), f.bits, out.data());
    return out;
}

void ring_initialization() {
    std::vector<uint8_t> bytes(abi::kPcmRingData + snd::kRingRoom, 0xA5);
    snd::init_ring(reinterpret_cast<uintptr_t>(bytes.data()), 8);
    const auto* ring = reinterpret_cast<const abi::PcmRing*>(bytes.data());
    check(ring->written == 0 && ring->played == 0 && ring->running == 0 && ring->waiting == 0, "8-bit ring header");
    bool silent = true;
    for (size_t i = abi::kPcmRingData; i < bytes.size(); ++i) silent &= bytes[i] == 0x80;
    check(silent, "8-bit ring silence");
    snd::init_ring(reinterpret_cast<uintptr_t>(bytes.data()), 16);
    silent = true;
    for (size_t i = abi::kPcmRingData; i < bytes.size(); ++i) silent &= bytes[i] == 0;
    check(silent, "16-bit ring silence");
}

void positions() {
    for (const uint32_t frame : {1u, 2u, 4u, 6u, 18u, 128u}) {
        const usr::RingSize s = usr::RingSize::of(65536, frame);
        check(s.bytes && s.bytes <= 65536 && s.bytes % frame == 0 && s.wrap % s.bytes == 0, "ring size", frame);
        const uint32_t late = s.wrap - 100;
        check(s.distance(late, s.add(late, 5000)) == 5000 && s.distance(s.add(late, 5000), late) == -5000, "distance over the wrap", frame);
        check(s.offset(s.add(late, 100)) == 0, "offset at the wrap", frame);
    }
}

// Streams of all formats, read in pieces of any size, keep their pitch and level.
void conversion() {
    for (const uint32_t in_rate : {8000u, 11025u, 22050u, 44100u, 48000u, 96000u})
        for (const uint32_t bits : {8u, 16u, 24u, 32u})
            for (const uint32_t channels : {1u, 2u}) {
                const snd::PcmFormat in{in_rate, channels, bits};
                const std::vector<uint8_t> pcm = tone(in, 440, 0.5, in_rate / 2);
                snd::PcmReader r;
                r.set(in, 48000, 2);
                std::vector<double> out;
                srand(1);
                for (size_t at = 0; at < pcm.size();) {
                    const size_t frames = 1 + static_cast<size_t>(rand()) % 700;
                    size_t have = 1 + static_cast<size_t>(rand()) % 3000, used = 0;
                    if (have > pcm.size() - at) have = pcm.size() - at;
                    std::vector<int32_t> sum(frames * 2);
                    const size_t n = r.add(pcm.data() + at, have, 100, sum.data(), frames, used);
                    check(n <= frames && used <= have, "bounds");
                    for (size_t i = 0; i < n; ++i) out.push_back(sum[i * 2 + 1] / double(1 << 23));
                    at += used;
                    if (!used && have == pcm.size() - at) break;
                }
                check(std::abs(double(out.size()) - 24000) < 12, "length", double(out.size()));
                const double p = part(out, 48000, 440);
                check(p > 0.48 && p < 0.51, "level", p);
            }
}

void mixing() {
    const snd::PcmFormat a{48000, 2, 16}, b{22050, 1, 8};
    const std::vector<uint8_t> one = tone(a, 1000, 0.25, 24000), two = tone(b, 3000, 0.5, 11025);
    std::vector<int32_t> sum(48000);
    snd::PcmReader ra, rb;
    ra.set(a, 48000, 2), rb.set(b, 48000, 2);
    size_t used = 0;
    check(ra.add(one.data(), one.size(), 100, sum.data(), 24000, used) == 24000, "first stream");
    check(rb.add(two.data(), two.size(), 50, sum.data(), 23990, used) == 23990, "second stream");
    std::vector<double> left;
    for (size_t i = 0; i < 23990; ++i) left.push_back(sum[i * 2] / double(1 << 23));
    check(std::abs(part(left, 48000, 1000) - 0.25) < 0.01, "first level", part(left, 48000, 1000));
    check(std::abs(part(left, 48000, 3000) - 0.24) < 0.02, "second level", part(left, 48000, 3000));
    const int32_t loud[4] = {INT32_MAX / 2, INT32_MIN / 2, 0, 1 << 22};
    uint8_t out[8];
    snd::pcm_encode(loud, 4, 16, out);
    const int16_t want[4] = {32767, -32768, 0, 16384};
    check(!memcmp(out, want, 8), "limits");
}

struct Chip {
    snd::Opl3Synth s;
    void op(uint32_t bank, uint32_t slot, uint8_t mult, uint8_t level, uint8_t ad, uint8_t sr, uint8_t wave) {
        const auto r = [&](uint32_t base, uint8_t v) { s.write(bank, static_cast<uint8_t>(base + slot), v); };
        r(0x20, mult), r(0x40, level), r(0x60, ad), r(0x80, sr), r(0xE0, wave);
    }
    void key(uint32_t bank, uint32_t channel, uint32_t fnum, uint32_t block, bool on) {
        s.write(bank, static_cast<uint8_t>(0xA0 + channel), static_cast<uint8_t>(fnum));
        s.write(bank, static_cast<uint8_t>(0xB0 + channel), static_cast<uint8_t>((on ? 0x20u : 0u) | block << 2 | fnum >> 8));
    }
    std::vector<double> play(size_t n, bool right = false) {
        std::vector<int16_t> v(n * 2);
        s.render(v.data(), n);
        std::vector<double> d;
        for (size_t i = 0; i < n; ++i) d.push_back(v[i * 2 + right] / 4084.0); // the loudest an operator gets
        return d;
    }
};

double rms(const std::vector<double>& s) {
    double sum = 0;
    for (const double v : s) sum += v * v;
    return std::sqrt(sum / s.size());
}

void opl3() {
    constexpr double kRate = snd::Opl3Synth::kRate;
    const double a4 = 580 * kRate / (1 << 16); // block 4: 440 Hz
    {
        Chip c; // a sine: the carrier, and the modulator 47 dB below it
        c.s.write(0, 0xC0, 1);
        check(c.s.silent() && rms(c.play(1000)) == 0, "silent at first");
        c.op(0, 0x00, 0x21, 0x3F, 0xF0, 0x0F, 0), c.op(0, 0x03, 0x21, 0x00, 0xF0, 0x0F, 0);
        c.key(0, 0, 580, 4, true);
        const std::vector<double> s = c.play(16384);
        check(std::abs(part(s, kRate, a4) - 1) < 0.02, "sine", part(s, kRate, a4));
        check(part(s, kRate, 2 * a4) < 0.01 && part(s, kRate, 3 * a4) < 0.01, "clean sine");
        c.s.write(0, 0x43, 0x08); // 6 dB less
        check(std::abs(part(c.play(16384), kRate, a4) - 0.501) < 0.02, "total level");
        c.key(0, 0, 580, 4, false);
        c.play(2000);
        check(c.s.silent(), "released");
    }
    { // additive synthesis of two operators, and frequency modulation by 2 pi: J1 - J2 of the third harmonic
        for (const bool additive : {true, false}) {
            Chip c;
            c.op(0, 0x00, 0x22, 0x10, 0xF0, 0x0F, 0), c.op(0, 0x03, 0x21, 0x00, 0xF0, 0x0F, 0);
            c.s.write(0, 0xC0, additive);
            c.key(0, 0, 580, 4, true);
            const std::vector<double> s = c.play(16384);
            const double two = part(s, kRate, 2 * a4), three = part(s, kRate, 3 * a4);
            check(additive ? std::abs(two - 0.25) < 0.02 && three < 0.01 : std::abs(three - 0.0754) < 0.01, additive ? "additive" : "modulated", additive ? two : three);
        }
    }
    { // the waves: which harmonics they have
        const double half = 2 / (3 * M_PI), absolute = 4 / (3 * M_PI);
        for (uint8_t wave = 0; wave < 8; ++wave) {
            Chip c;
            c.s.write(1, 0x05, 1);
            c.op(0, 0x00, 0x21, 0x3F, 0xF0, 0x0F, 0), c.op(0, 0x03, 0x21, 0x00, 0xF0, 0x0F, wave);
            c.s.write(0, 0xC0, 0x31);
            c.key(0, 0, 580, 4, true);
            const std::vector<double> s = c.play(32768);
            const double one = part(s, kRate, a4), two = part(s, kRate, 2 * a4), three = part(s, kRate, 3 * a4);
            if (wave == 1) check(std::abs(one - 0.5) < 0.02 && std::abs(two - half) < 0.02, "half sine", two);
            if (wave == 2) check(one < 0.02 && std::abs(two - absolute) < 0.02, "absolute sine", two);
            if (wave == 4) check(std::abs(two - 0.5) < 0.02, "short sine", two);
            if (wave == 6) check(std::abs(one - 4 / M_PI) < 0.03 && std::abs(three - 4 / (3 * M_PI)) < 0.03, "square", one);
        }
        // OPL2 WSE gate (reg 0x01 bit 5): without NEW or WSE, non-zero 0xE0..0xF5 forces sine wave 0.
        Chip c;
        c.op(0, 0x00, 0x21, 0x3F, 0xF0, 0x0F, 0), c.op(0, 0x03, 0x21, 0x00, 0xF0, 0x0F, 2);
        c.s.write(0, 0xC0, 0x01);
        c.key(0, 0, 580, 4, true);
        const std::vector<double> off1 = c.play(16384);
        check(std::abs(part(off1, kRate, a4) - 1.0) < 0.02 && part(off1, kRate, 2 * a4) < 0.02, "opl2 wse off forces sine");
        c.s.write(0, 0x01, 0x20);
        const std::vector<double> on = c.play(16384);
        check(part(on, kRate, a4) < 0.02 && std::abs(part(on, kRate, 2 * a4) - absolute) < 0.02, "opl2 wse on enables wave 2");
        c.s.write(0, 0x01, 0x00);
        const std::vector<double> off2 = c.play(16384);
        check(std::abs(part(off2, kRate, a4) - 1.0) < 0.02 && part(off2, kRate, 2 * a4) < 0.02, "opl2 wse off restores sine");
    }
    { // decay rate 2 at this frequency is rate 10: 6 of 8 turns of 1024 samples take 0.1875 dB
        Chip c;
        c.op(0, 0x00, 0x21, 0x3F, 0xF0, 0x0F, 0), c.op(0, 0x03, 0x01, 0x00, 0xF2, 0xF2, 0);
        c.key(0, 0, 580, 4, true);
        const double first = rms(c.play(2048));
        c.play(static_cast<size_t>(kRate * 5));
        const double db = 20 * std::log10(first / rms(c.play(2048)));
        check(std::abs(db - 0.75 * 0.1875 * 5 * kRate / 1024) < 1, "decay in dB", db);
    }
    { // panning, and channels of the second bank, which an OPL2 does not hear apart
        Chip c;
        c.s.write(1, 0x05, 1);
        c.op(1, 0x00, 0x21, 0x3F, 0xF0, 0x0F, 0), c.op(1, 0x03, 0x21, 0x00, 0xF0, 0x0F, 0);
        c.s.write(1, 0xC0, 0x20);
        c.key(1, 0, 580, 4, true);
        std::vector<int16_t> v(4096);
        c.s.render(v.data(), 2048);
        double left = 0, right = 0;
        for (size_t i = 0; i < 2048; ++i) left += std::abs(v[i * 2]), right += std::abs(v[i * 2 + 1]);
        check(left == 0 && right > 0, "right only");
    }
    { // four operators in a row: the last is heard with the first channel's frequency
        Chip c;
        c.s.write(1, 0x05, 1), c.s.write(1, 0x04, 0x01);
        for (const uint32_t slot : {0x00u, 0x03u, 0x08u}) c.op(0, slot, 0x21, 0x3F, 0xF0, 0x0F, 0);
        c.op(0, 0x0B, 0x21, 0x00, 0xF0, 0x0F, 0);
        c.s.write(0, 0xC0, 0x30), c.s.write(0, 0xC3, 0x30);
        c.key(0, 0, 580, 4, true);
        const double p = part(c.play(16384), kRate, a4);
        check(std::abs(p - 1) < 0.02, "four operators", p);
    }
    { // each drum sounds and fades
        for (const uint8_t drum : {0x10, 0x08, 0x04, 0x02, 0x01}) {
            Chip c;
            for (const uint32_t slot : {0x10u, 0x11u, 0x12u, 0x13u, 0x14u, 0x15u}) c.op(0, slot, 0x01, 0x00, 0xF8, 0x08, 0);
            for (const uint32_t ch : {6u, 7u, 8u}) c.key(0, ch, 580, 3, false);
            c.s.write(0, 0xBD, static_cast<uint8_t>(0x20 | drum));
            const double loud = rms(c.play(2048));
            c.play(static_cast<size_t>(kRate));
            check(loud > 0.1 && rms(c.play(2048)) < loud / 100, "drum", drum);
        }
    }
}

std::vector<double> render(snd::MidiSynth& s, double seconds) {
    std::vector<int16_t> v(static_cast<size_t>(seconds * snd::Opl3Synth::kRate) * 2u);
    s.render(v.data(), v.size() / 2u);
    std::vector<double> d;
    for (size_t i = 0; i < v.size(); i += 2) d.push_back((v[i] + v[i + 1]) / 8168.0);
    return d;
}

void send(snd::MidiSynth& s, std::initializer_list<int> bytes) {
    for (const int b : bytes) s.write(static_cast<uint8_t>(b));
}

// The compressed formats of the Sound Blaster. ffmpeg has the same samples at half the scale.
void adpcm() {
    constexpr uint8_t kBytes[] = {128, 0x47, 0xE1, 0x7F, 0x00, 0x9C, 0xF3};
    const std::vector<int> want[] = {{128, 132, 139, 127, 131, 159, 103, 103, 103, 101, 93, 79, 91}, {128, 130, 131, 130, 124, 124, 126, 138, 114, 106, 106, 106, 106, 106, 103, 103, 100, 100, 99}, {128, 132, 132, 136, 128, 112, 112, 112, 120, 136, 104, 72, 40, 40, 40, 40, 40, 40, 44, 36, 36, 28, 12, 12, 0}};
    for (uint32_t codes = 2; codes <= 4; ++codes) {
        vrtl::SbAdpcm a;
        a.start(codes, true);
        std::vector<int> got;
        for (const uint8_t b : kBytes)
            for (a.put(b); !a.empty();) got.push_back(a.next());
        check(got == want[codes - 2], "ADPCM", codes);
    }
}

// The loudest 50 ms
double loudness(const std::vector<double>& s) {
    double most = 0;
    for (size_t at = 0; at + 2486 <= s.size(); at += 1243) most = std::max(most, rms({s.begin() + static_cast<long>(at), s.begin() + static_cast<long>(at) + 2486}));
    return most;
}

void midi(bool table) {
    constexpr double kRate = snd::Opl3Synth::kRate, kA4 = 440;
    for (int program = 0; program < 128; ++program) { // each instrument sounds at its pitch, about as loud as the others, and ends
        snd::MidiSynth s;
        send(s, {0xC0, program, 0x90, 69, 100});
        const std::vector<double> d = render(s, 1);
        const double loud = loudness(d);
        // The share of the energy that harmonics have where it is loudest
        const long n = static_cast<long>(kRate / 10);
        std::vector<double> best;
        for (long at = 0; at + n <= static_cast<long>(d.size()); at += n / 2)
            if (std::vector<double> w(d.begin() + at, d.begin() + at + n); rms(w) > rms(best.empty() ? std::vector<double>(1) : best)) best = w;
        double mean = 0; // some waves have an offset
        for (const double v : best) mean += v / n;
        for (double& v : best) v -= mean;
        double tuned = 0;
        const double hz = kA4 * std::pow(2, snd::kGmPatches[program].transpose / 12.0) / 2;
        for (int k = 1; k < 48; ++k) tuned += std::pow(part(best, kRate, hz * k), 2) / 2;
        tuned /= std::pow(rms(best), 2);
        send(s, {0x80, 69, 0});
        render(s, 6);
        if (table) printf("%3d loud %.3f tuned %.3f %s\n", program, loud, tuned, s.silent() ? "" : "goes on");
        check(loud > 0.05 && loud < 0.8, "instrument's loudness", program + loud);
        if (program < 118) check(tuned > (program == 116 ? 0.2 : 0.35), "instrument's pitch", program + tuned);
        check(s.silent(), "instrument ends", program);
    }
    for (int drum = 35; drum <= 81; ++drum) {
        snd::MidiSynth s;
        send(s, {0x99, drum, 100});
        const double loud = loudness(render(s, 0.5));
        if (table) printf("drum %d loud %.3f\n", drum, loud);
        check(loud > 0.04 && loud < 0.8, "drum", drum + loud);
    }
    { // running status, a clock within a message, volume, bend, and the pedal
        snd::MidiSynth s;
        send(s, {0xF0, 0x7E, 0x7F, 0x09, 0x01, 0xF7, 0xC0, 73, 0x90, 60, 0xF8, 100, 69, 100, 60, 0});
        render(s, 0.3);
        std::vector<double> d = render(s, 1);
        const double before = part(d, kRate, kA4);
        check(before > 0.05 && part(d, kRate, 261.63) < before / 20, "running status", before);
        send(s, {0xB0, 7, 50});
        const double quiet = part(render(s, 1), kRate, kA4);
        check(std::abs(20 * std::log10(before / quiet) - 40 * std::log10(100 / 50.0)) < 1.5, "volume", 20 * std::log10(before / quiet));
        send(s, {0xE0, 0, 0});
        d = render(s, 1);
        check(part(d, kRate, 392) > quiet / 2 && part(d, kRate, kA4) < quiet / 10, "bend by two semitones");
        send(s, {0xB0, 64, 127, 0x80, 69, 0});
        check(rms(render(s, 1)) > quiet / 4, "held by the pedal");
        send(s, {0xB0, 64, 0});
        render(s, 3);
        check(s.silent(), "pedal up");
    }
    { // more notes than voices: the last ones sound
        snd::MidiSynth s;
        send(s, {0xC0, 16});
        for (int n = 40; n < 64; ++n) send(s, {0x90, n, 100});
        render(s, 0.2);
        check(part(render(s, 1), kRate, 440 * std::pow(2, (63 - 69) / 12.0)) > 0.04, "last note");
        send(s, {0xB0, 123, 0});
        render(s, 2);
        check(s.silent(), "all notes off");
    }
}

void sf2() {
    // Reject truncated/malformed SF2 cleanly
    {
        snd::Sf2Bank bad;
        const uint8_t junk[16] = {'R', 'I', 'F', 'F', 8, 0, 0, 0, 's', 'f', 'b', 'k', 0, 0, 0, 0};
        check(!bad.load_memory(junk, sizeof(junk)), "sf2 reject malformed");
        check(!bad.loaded(), "sf2 stays unloaded");
    }
    // Build a valid minimal in-memory SF2 with a 100-sample 440 Hz sine wave (44100 Hz, looped)
    std::vector<uint8_t> sf;
    auto push_u16 = [&](uint16_t v) { sf.push_back(v & 0xFFu); sf.push_back((v >> 8) & 0xFFu); };
    auto push_u32 = [&](uint32_t v) { for (int i = 0; i < 4; ++i) sf.push_back((v >> (i * 8)) & 0xFFu); };
    auto push_str = [&](const char* s, size_t n) {
        size_t l = strlen(s);
        for (size_t i = 0; i < n; ++i) sf.push_back(i < l ? static_cast<uint8_t>(s[i]) : 0u);
    };
    auto begin_chunk = [&](const char* id) -> size_t {
        push_str(id, 4);
        const size_t pos = sf.size();
        push_u32(0);
        return pos;
    };
    auto end_chunk = [&](size_t pos) {
        const uint32_t sz = static_cast<uint32_t>(sf.size() - pos - 4u);
        for (int i = 0; i < 4; ++i) sf[pos + i] = static_cast<uint8_t>(sz >> (i * 8));
        if (sz & 1u) sf.push_back(0);
    };
    const size_t riff = begin_chunk("RIFF");
    push_str("sfbk", 4);
    const size_t sdta = begin_chunk("LIST");
    push_str("sdta", 4);
    const size_t smpl = begin_chunk("smpl");
    constexpr uint32_t kN = 100;
    for (uint32_t i = 0; i < kN + 46u; ++i) {
        const int16_t s = static_cast<int16_t>(24000.0 * std::sin(2.0 * 3.141592653589793 * i / kN));
        push_u16(static_cast<uint16_t>(s));
    }
    end_chunk(smpl);
    end_chunk(sdta);

    const size_t pdta = begin_chunk("LIST");
    push_str("pdta", 4);
    auto chunk_phdr = begin_chunk("phdr");
    push_str("Piano", 20); push_u16(0); push_u16(0); push_u16(0); push_u32(0); push_u32(0); push_u32(0);
    push_str("EOP", 20); push_u16(0); push_u16(0); push_u16(1); push_u32(0); push_u32(0); push_u32(0);
    end_chunk(chunk_phdr);
    auto chunk_pbag = begin_chunk("pbag");
    push_u16(0); push_u16(0);
    push_u16(1); push_u16(0);
    end_chunk(chunk_pbag);
    auto chunk_pgen = begin_chunk("pgen");
    push_u16(41 /* instrument */); push_u16(0);
    push_u16(0); push_u16(0);
    end_chunk(chunk_pgen);
    auto chunk_inst = begin_chunk("inst");
    push_str("SineInst", 20); push_u16(0);
    push_str("EOI", 20); push_u16(1);
    end_chunk(chunk_inst);
    auto chunk_ibag = begin_chunk("ibag");
    push_u16(0); push_u16(0);
    push_u16(2); push_u16(0);
    end_chunk(chunk_ibag);
    auto chunk_igen = begin_chunk("igen");
    push_u16(54 /* sampleModes */); push_u16(1 /* loop */);
    push_u16(53 /* sampleID */); push_u16(0);
    push_u16(0); push_u16(0);
    end_chunk(chunk_igen);
    auto chunk_shdr = begin_chunk("shdr");
    push_str("Sine441", 20);
    push_u32(0); push_u32(kN); push_u32(0); push_u32(kN); push_u32(44100);
    sf.push_back(69 /* A4 */); sf.push_back(0); push_u16(0); push_u16(1 /* mono */);
    push_str("EOS", 20);
    push_u32(0); push_u32(0); push_u32(0); push_u32(0); push_u32(0);
    sf.push_back(0); sf.push_back(0); push_u16(0); push_u16(0);
    end_chunk(chunk_shdr);
    end_chunk(pdta);
    end_chunk(riff);

    snd::Sf2Bank bank;
    check(bank.load_memory(sf.data(), sf.size()), "sf2 load valid");
    check(bank.loaded(), "sf2 loaded flag");
    snd::MidiSynth s(&bank);
    check(s.using_sf2(), "MidiSynth uses SF2");
    check(s.silent(), "sf2 initially silent");
    send(s, {0xC0, 0, 0x90, 69, 100}); // A4 = 441 Hz (44100 / 100)
    check(!s.silent(), "sf2 active on note");
    const auto pcm = render(s, 0.25);
    check(part(pcm, snd::Opl3Synth::kRate, 441.0) > 0.5, "sf2 fundamental pitch");
    send(s, {0xB0, 120, 0}); // all sound off
    render(s, 0.1);
    check(s.silent(), "sf2 silent after all sound off");

    // Verify krnl_synth_plugin() C ABI: OPL3 + SF2 + MIDI mix() and resampling
    const KrnlSynthOps* const ops = krnl_synth_plugin();
    check(ops != nullptr && ops->abi_version == kKrnlSynthAbiVersion, "plugin abi");
    check(krnl_load_synth_plugin() == ops, "plugin loader fallback");
    {
        void* const h = ops->opl3_create(44100u);
        check(h != nullptr && ops->opl3_silent(h), "plugin opl3 create silent");
        // Set up 440 Hz A4 sine on channel 0 (block 4, fnum 580)
        ops->opl3_write(h, 0, 0xC0, 1);
        ops->opl3_write(h, 0, 0x20, 0x21); ops->opl3_write(h, 0, 0x40, 0x3F);
        ops->opl3_write(h, 0, 0x60, 0xF0); ops->opl3_write(h, 0, 0x80, 0x0F); ops->opl3_write(h, 0, 0xE0, 0);
        ops->opl3_write(h, 0, 0x23, 0x21); ops->opl3_write(h, 0, 0x43, 0x00);
        ops->opl3_write(h, 0, 0x63, 0xF0); ops->opl3_write(h, 0, 0x83, 0x0F); ops->opl3_write(h, 0, 0xE3, 0);
        ops->opl3_write(h, 0, 0xA0, static_cast<uint8_t>(580 & 0xFF));
        ops->opl3_write(h, 0, 0xB0, static_cast<uint8_t>(0x20 | (4 << 2) | (580 >> 8)));
        check(!ops->opl3_silent(h), "plugin opl3 active");
        const size_t n = 16384;
        std::vector<int32_t> accum(n * 2, 0);
        for (size_t off = 0; off < n; off += 256) ops->opl3_mix(h, accum.data() + off * 2, 256, 44100u);
        std::vector<double> ch_l(n);
        for (size_t i = 0; i < n; ++i) ch_l[i] = accum[i * 2] / 4084.0;
        const double a4 = 580 * double(snd::Opl3Synth::kRate) / (1 << 16);
        check(std::abs(part(ch_l, 44100.0, a4) - 1.0) < 0.03, "plugin opl3 resampled 440Hz", part(ch_l, 44100.0, a4));
        // Stereo level control: left half, right muted
        ops->opl3_set_level(h, 128, 0);
        std::fill(accum.begin(), accum.end(), 0);
        ops->opl3_mix(h, accum.data(), 2048, 44100u);
        double sl = 0, sr = 0;
        for (size_t i = 0; i < 2048; ++i) sl += std::abs(accum[i * 2]), sr += std::abs(accum[i * 2 + 1]);
        check(sl > 0 && sr == 0, "plugin opl3 stereo level");
        ops->opl3_write(h, 0, 0xB0, static_cast<uint8_t>((4 << 2) | (580 >> 8)));
        ops->opl3_mix(h, accum.data(), 4096, 44100u);
        check(ops->opl3_silent(h), "plugin opl3 silent after key-off");
        ops->opl3_destroy(h);
    }
    // Verify OPL2 digitized PCM trick (Battle Chess / Wolf3D): freeze modulator at +1.0 sine peak after 1.0 ms,
    // then stream 8 kHz Total-Level modulation through small resampled opl3_mix() sub-blocks.
    {
        void* const h = ops->opl3_create(44100u);
        check(h != nullptr, "opl2 pcm create");
        ops->opl3_write(h, 0, 0x20, 0x21); // mod0: held=1, mult=1
        ops->opl3_write(h, 0, 0x60, 0xF0); // mod0: AR=15 (instant attack), DR=0
        ops->opl3_write(h, 0, 0x80, 0xF0); // mod0: SL=15, RR=0
        ops->opl3_write(h, 0, 0xC0, 0x01); // ch0: additive=1, feedback=0
        ops->opl3_write(h, 0, 0xE0, 0x00); // mod0: sine wave
        ops->opl3_write(h, 0, 0x43, 0x3F); // car0: muted (TL=63)
        ops->opl3_write(h, 0, 0xB0, 0x01);
        ops->opl3_write(h, 0, 0xA0, 0x8F);
        ops->opl3_write(h, 0, 0xB0, 0x2E); // Key-On: block=3, fnum=0x28F (~248.44 Hz, 1/4 wave = 1.006 ms)
        std::vector<int32_t> warmup(44 * 2, 0);
        ops->opl3_mix(h, warmup.data(), 44, 44100u); // advance 1.00 ms to 90 deg sine peak
        ops->opl3_write(h, 0, 0xB0, 0x20);           // keep Key-On, fnum=0 -> freeze phase at +1.0
        ops->opl3_write(h, 0, 0xA0, 0x00);
        // Stream 1 kHz modulation at 8 kHz sample rate (alternating TL=0 loud and TL=63 quiet every 4 samples = 500 us).
        constexpr uint32_t kOutRate = 44100u, kPcmRate = 8000u;
        constexpr size_t kPcmSamples = 400; // 50 ms
        const size_t total_frames = (kPcmSamples * kOutRate) / kPcmRate;
        std::vector<int32_t> accum(total_frames * 2, 0);
        size_t done = 0;
        for (size_t s = 0; s < kPcmSamples; ++s) {
            const uint8_t tl = ((s / 4u) & 1u) ? 63u : 0u; // 1 kHz square wave via TL
            ops->opl3_write(h, 0, 0x40, tl);
            const size_t target = ((s + 1u) * kOutRate) / kPcmRate;
            const size_t chunk = target - done;
            ops->opl3_mix(h, accum.data() + done * 2u, chunk, kOutRate);
            done = target;
        }
        int32_t lo = 32767, hi = -32768;
        std::vector<double> wave(done);
        double mean = 0;
        for (size_t i = 0; i < done; ++i) {
            const int32_t v = accum[i * 2u];
            if (v < lo) lo = v;
            if (v > hi) hi = v;
            wave[i] = v / 4084.0;
            mean += wave[i];
        }
        mean /= static_cast<double>(done);
        for (double& x : wave) x -= mean;
        const double amp_1khz = part(wave, static_cast<double>(kOutRate), 1000.0);
        check(hi > 3800 && lo < 100, "opl2 pcm peak amplitude", hi);
        check(amp_1khz > 0.55, "opl2 pcm 1kHz modulation", amp_1khz);
        ops->opl3_destroy(h);
    }
    {
        const char* const tmp_sf2 = "/tmp/krnl_snd_test_plugin.sf2";
        FILE* f = fopen(tmp_sf2, "wb");
        check(f != nullptr && fwrite(sf.data(), 1, sf.size(), f) == sf.size(), "plugin write tmp sf2");
        if (f) fclose(f);
        void* const pbank = ops->sf2_load(tmp_sf2);
        remove(tmp_sf2);
        check(pbank != nullptr, "plugin sf2_load");
        void* const mh = ops->midi_create(44100u, pbank);
        check(mh != nullptr && ops->midi_silent(mh), "plugin midi sf2 silent");
        for (const uint8_t b : {uint8_t{0xC0}, uint8_t{0}, uint8_t{0x90}, uint8_t{69}, uint8_t{100}}) ops->midi_write(mh, b);
        check(!ops->midi_silent(mh), "plugin midi sf2 active");
        const size_t n = 11025;
        std::vector<int32_t> accum(n * 2, 0);
        ops->midi_mix(mh, accum.data(), n, 44100u);
        std::vector<double> mono(n);
        for (size_t i = 0; i < n; ++i) mono[i] = (accum[i * 2] + accum[i * 2 + 1]) / 8168.0;
        check(part(mono, 44100.0, 441.0) > 0.5, "plugin midi sf2 resampled pitch", part(mono, 44100.0, 441.0));
        for (const uint8_t b : {uint8_t{0xB0}, uint8_t{120}, uint8_t{0}}) ops->midi_write(mh, b);
        ops->midi_mix(mh, accum.data(), 4096, 44100u);
        check(ops->midi_silent(mh), "plugin midi sf2 silent after sound off");
        ops->midi_destroy(mh);
        ops->sf2_free(pbank);
    }
    {
        // OPL3 GM fallback when sf2_bank == nullptr
        void* const mh = ops->midi_create(48000u, nullptr);
        check(mh != nullptr && ops->midi_silent(mh), "plugin midi opl3 fallback silent");
        for (const uint8_t b : {uint8_t{0xC0}, uint8_t{0}, uint8_t{0x90}, uint8_t{69}, uint8_t{100}}) ops->midi_write(mh, b);
        check(!ops->midi_silent(mh), "plugin midi opl3 fallback active");
        std::vector<int32_t> accum(4800 * 2, 0);
        ops->midi_mix(mh, accum.data(), 4800, 48000u);
        double energy = 0;
        for (const int32_t v : accum) energy += std::abs(v);
        check(energy > 1000.0, "plugin midi opl3 fallback audio");
        for (const uint8_t b : {uint8_t{0xB0}, uint8_t{120}, uint8_t{0}}) ops->midi_write(mh, b);
        ops->midi_mix(mh, accum.data(), 4800, 48000u);
        check(ops->midi_silent(mh), "plugin midi opl3 fallback silent after sound off");
        ops->midi_destroy(mh);
    }
}

void gus() {
    // 16-bit 256 KiB bank-aligned GF1 address encoding and hi/lo register packing round-trip
    for (uint32_t bank = 0; bank < 4u; ++bank) {
        for (const uint32_t off : {0x00000u, 0x00002u, 0x04000u, 0x08000u, 0x12346u, 0x3FFFEu}) {
            const uint32_t byte_addr = bank * hw::kGusBankBytes + off;
            const uint32_t gf1 = hw::gus_addr_16(byte_addr);
            check((gf1 & 0x20000u) == 0u, "gus 16-bit addr bit 17 clear", gf1);
            check(hw::gus_16_to_byte(gf1) == byte_addr, "gus 16-bit addr round-trip", byte_addr);
            const uint16_t hi = hw::gus_addr_hi(gf1);
            const uint16_t lo = hw::gus_addr_lo(gf1);
            check((lo & 0x01FFu) == 0u, "gus addr lo frac bits clear", lo);
            check(hw::gus_decode_addr(hi, lo) == gf1, "gus hi/lo pack round-trip", gf1);
        }
    }
    // GF1 voice frequency control (0x0400 = 1.0x at 44100 Hz native DAC rate)
    check(hw::gus_calc_freq(44100u) == 0x0400u, "gus freq 44100", hw::gus_calc_freq(44100u));
    check(hw::gus_calc_freq(22050u) == 0x0200u, "gus freq 22050", hw::gus_calc_freq(22050u));
    check(hw::gus_calc_freq(11025u) == 0x0100u, "gus freq 11025", hw::gus_calc_freq(11025u));
    check(hw::gus_calc_freq(48000u) == 0x045Au, "gus freq 48000", hw::gus_calc_freq(48000u));
    check((hw::gus_calc_freq(32000u) & 1u) == 0u, "gus freq lsb zero");

    // GF1 logarithmic volume scale (monotonic, 0=mute, 50=-6dB=0xEFF0, 100=0dB=0xFFF0)
    check(hw::gus_vol_to_gf1(0u) == 0x0000u, "gus vol 0");
    check(hw::gus_vol_to_gf1(50u) == 0xEFF0u, "gus vol 50", hw::gus_vol_to_gf1(50u));
    check(hw::gus_vol_to_gf1(100u) == 0xFFF0u, "gus vol 100", hw::gus_vol_to_gf1(100u));
    uint16_t prev = 0;
    for (uint8_t v = 1; v <= 100u; ++v) {
        const uint16_t cur = hw::gus_vol_to_gf1(v);
        check((cur & 0x000Fu) == 0u && cur > prev, "gus vol monotonic", v);
        prev = cur;
    }

    // GF1 IRQ / DMA latch encoding
    check(hw::gus_irq_latch(2u) == 1u && hw::gus_irq_latch(9u) == 1u &&
          hw::gus_irq_latch(5u) == 2u && hw::gus_irq_latch(3u) == 3u &&
          hw::gus_irq_latch(7u) == 4u && hw::gus_irq_latch(11u) == 5u &&
          hw::gus_irq_latch(12u) == 6u && hw::gus_irq_latch(15u) == 7u &&
          hw::gus_irq_latch(4u) == 0u, "gus irq latch");
    check(hw::gus_dma_latch(1u) == 1u && hw::gus_dma_latch(3u) == 2u &&
          hw::gus_dma_latch(5u) == 3u && hw::gus_dma_latch(6u) == 4u &&
          hw::gus_dma_latch(7u) == 5u && hw::gus_dma_latch(0u) == 0u, "gus dma latch");
}

} // namespace

int main(int argc, char** argv) {
    const bool table = argc > 1 && !strcmp(argv[1], "--instruments");
    ring_initialization();
    positions();
    conversion();
    mixing();
    opl3();
    midi(table);
    sf2();
    adpcm();
    gus();
    printf("snd_test: %d checks, %d failed\n", g_checks, g_failed);
    return g_failed != 0;
}
