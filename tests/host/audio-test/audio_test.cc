// Resampler, mixer and speed of sound against the exact results
// Copyright (C) 2027 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#include "media/audio.h"
#include "media/audio_mix.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <vector>

static int passed = 0, failed = 0;
static void check(bool ok, const char* what, double value) {
    ok ? ++passed : ++failed;
    if (!ok) std::printf("FAIL %s: %g\n", what, value);
}
constexpr double kTau = 6.283185307179586;

static void resampler(uint32_t src, uint32_t dst, double hz, uint32_t packet) {
    media::AudioResampler r;
    r.start(src, dst, 2);
    std::vector<float> out;
    const size_t n = src * 2;
    for (size_t i = 0; i < n; i += packet) {
        media::AudioFrame f;
        f.sample_rate = src, f.channels = 2, f.frames = static_cast<uint32_t>(std::min<size_t>(packet, n - i));
        for (size_t k = 0; k < f.frames; k++)
            for (int c = 0; c < 2; c++) f.samples.push_back(static_cast<float>(0.5 * std::sin(kTau * hz * static_cast<double>(i + k) / src + c)));
        r.push(f, 1.0f, out);
    }
    r.finish(out);
    double sig = 0, err = 0;
    for (size_t k = 2000; k + 2000 < out.size() / 2; k++)
        for (int c = 0; c < 2; c++) {
            const double want = 0.5 * std::sin(kTau * hz * static_cast<double>(k) / dst + c), d = want - static_cast<double>(out[k * 2 + static_cast<size_t>(c)]);
            sig += want * want, err += d * d;
        }
    char what[96];
    std::snprintf(what, sizeof what, "%u to %u, %g Hz, packets of %u", src, dst, hz, packet);
    const double db = 10 * std::log10(sig / (err + 1e-15));
    check(db > 85, what, db);
    check(std::fabs(static_cast<double>(out.size() / 2) - dst * 2.0) <= 1, what, static_cast<double>(out.size() / 2));
}

static void mixer() {
    media::AudioTrack a, b;
    std::vector<float> one(2000, 0.25f), two(1200, 0.5f), out(2048, 0.0f);
    a.push(one.data(), 1000), b.push(two.data(), 600);
    check(a.mix(out.data(), 1024) == 1000 && b.mix(out.data(), 1024) == 600, "frames that were there", 0);
    check(out[0] == 0.75f && out[1199] == 0.75f && out[1200] == 0.25f && out[1999] == 0.25f && out[2000] == 0.0f, "sum", out[0]);
    a.push(one.data(), 1000), a.set_gain(0);
    std::fill(out.begin(), out.end(), 0.0f);
    a.mix(out.data(), 500);
    bool falls = out[0] < 0.25f && out[998] < 1e-3f;
    for (size_t i = 2; i < 1000; i += 2) falls &= out[i] <= out[i - 2];
    check(falls, "volume changes without a jump", out[0]);
}

static void stretch(double speed) {
    const size_t n = 48000 * 4;
    std::vector<float> in(n * 2), out;
    for (size_t i = 0; i < n * 2; i++) in[i] = static_cast<float>(0.5 * std::sin(kTau * 440 * static_cast<double>(i / 2) / 48000));
    std::array<float, 2> none{};
    const auto at = [&](int64_t i) -> const float* { return i < 0 || i >= static_cast<int64_t>(n) ? none.data() : &in[static_cast<size_t>(i) * 2]; };
    media::TempoStretch t;
    t.reset(0);
    while (t.position() + static_cast<double>(media::TempoStretch::kNeeds) * std::max(1.0, speed) < static_cast<double>(n)) t.step(speed, at, out);
    const double ratio = t.position() / static_cast<double>(out.size() / 2);
    check(std::fabs(ratio - speed) < 1e-6, "speed", ratio);
    size_t first = 0, last = 0;
    int waves = -1;
    for (size_t i = 1; i < out.size() / 2; i++)
        if (out[i * 2 - 2] < 0 && out[i * 2] >= 0) (waves++ < 0 ? first : last) = i;
    const double hz = waves * 48000.0 / static_cast<double>(last - first);
    check(std::fabs(hz - 440) < 2, "pitch", hz);
    for (size_t i = 0; i + 480 < out.size() / 2; i += 480) {
        float peak = 0;
        for (size_t k = i; k < i + 480; k++) peak = std::max(peak, std::fabs(out[k * 2]));
        if (peak < 0.4f || peak > 0.51f) return check(false, "loudness of a piece", peak);
    }
    check(true, "loudness", 0);
}

int main() {
    for (auto [s, d] : {std::pair{44100u, 48000u}, {48000u, 44100u}, {22050u, 48000u}, {48000u, 48000u}, {8000u, 48000u}, {96000u, 48000u}})
        for (const double hz : {440.0, 3000.0, 15000.0})
            for (const uint32_t packet : {1024u, 441u})
                if (hz < 0.42 * std::min(s, d)) resampler(s, d, hz, packet);
    mixer();
    for (const double speed : {0.5, 0.75, 1.0, 1.25, 1.5, 2.0, 3.0}) stretch(speed);
    std::printf("audio tests: %d passed, %d failed\n", passed, failed);
    return failed != 0;
}
