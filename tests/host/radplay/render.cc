// Renders the register writes of `radplay -d` with the emulated OPL3 of the sound server to a WAV file
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "snd-srv/opl3.h"

#include <cstdio>
#include <cstdlib>
#include <vector>

int main(int argc, char** argv) {
    if (argc != 3) return fprintf(stderr, "usage: radplay -d TUNE | render TICKS_PER_SECOND OUT.wav\n"), 2;
    const double hz = atof(argv[1]);
    if (hz <= 0) return fprintf(stderr, "render: bad rate\n"), 2;
    constexpr uint32_t kRate = snd::Opl3Synth::kRate;
    snd::Opl3Synth synth;
    std::vector<int16_t> samples;
    const auto until = [&](double seconds) {
        const size_t at = samples.size(), end = static_cast<size_t>(seconds * kRate) * 2u;
        if (end <= at) return;
        samples.resize(end);
        synth.render(samples.data() + at, (end - at) / 2u);
    };
    long tick = 0;
    unsigned reg = 0, value = 0;
    while (scanf("%ld %x %x", &tick, &reg, &value) == 3) {
        until(static_cast<double>(tick) / hz);
        synth.write(reg >> 8 & 1u, static_cast<uint8_t>(reg), static_cast<uint8_t>(value));
    }
    until(static_cast<double>(tick + 1) / hz);
    int peak = 0;
    size_t clipped = 0;
    for (const int16_t s : samples) peak = abs(s) > peak ? abs(s) : peak, clipped += s == INT16_MAX || s == INT16_MIN;

    FILE* const f = fopen(argv[2], "wb");
    if (!f) return perror(argv[2]), 1;
    const auto le = [f](uint32_t v, int n) { for (; n--; v >>= 8) putc(static_cast<int>(v & 0xFFu), f); };
    const uint32_t bytes = static_cast<uint32_t>(samples.size() * 2u);
    fputs("RIFF", f), le(bytes + 36u, 4), fputs("WAVEfmt ", f), le(16, 4), le(1, 2), le(2, 2), le(kRate, 4), le(kRate * 4u, 4), le(4, 2), le(16, 2);
    fputs("data", f), le(bytes, 4);
    for (const int16_t s : samples) le(static_cast<uint16_t>(s), 2);
    if (fclose(f)) return perror(argv[2]), 1;
    printf("%.1f s, peak %d, %zu samples clipped\n", static_cast<double>(samples.size()) / 2 / kRate, peak, clipped);
    return 0;
}
