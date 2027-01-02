// Opus CELT layer: energy, resolution and boosts of the bands (RFC 6716, sections 4.3.1 to 4.3.3)
// Copyright (C) 2027 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
//
// Coder is RangeDecoder or RangeEncoder. What only an encoder needs comes last in the parameters.

#pragma once

#include "media/audio_opus_bands.h"
#include "media/audio_opus_range.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdlib>

namespace media::opus::celt {

// A whole number with the frequency size of 32768 for 0 and a decay per step. An encoder may get another one than it wants.
template<class Coder> int code_laplace(Coder& coder, unsigned size, int decay, int wanted) {
    unsigned v = 0, low = 0;
    int q = 0;
    if constexpr (!Coder::kEncodes) v = coder.decode_bin(15);
    const int target = std::abs(wanted);
    if (Coder::kEncodes ? target > 0 : v >= size) {
        q = 1;
        low = size;
        size = ((32768 - 32 - size) * unsigned(16384 - decay) >> 15) + 1;
        for (; size > 1 && (Coder::kEncodes ? q < target : v >= low + 2 * size); q++) {
            size *= 2;
            low += size;
            size = ((size - 2) * unsigned(decay) >> 15) + 1;
        }
        if (size <= 1) {
            const int more = Coder::kEncodes ? std::min(target - q, int(32768 - low) / 2 - 1) : int(v - low) >> 1;
            q += more;
            low += 2 * unsigned(more);
        }
        if (Coder::kEncodes ? wanted < 0 : v < low + size) q = -q;
        else low += size;
    }
    const unsigned high = std::min(low + size, 32768u);
    if constexpr (Coder::kEncodes) coder.encode(low, high, 32768);
    else coder.update(low, high, 32768);
    return q;
}

// Section 4.3.2.1: steps of 6 dB from a prediction out of the last frame and the band below
template<class Coder>
void code_energy(Coder& coder, int start, int end, int lm, int channels, bool intra, float* const energy[2],
                 const float (*target)[kBands] = nullptr) {
    const uint8_t* model = kEnergyModel[lm][intra];
    const float from_frame = intra ? 0 : kPredFrame[lm], from_band = intra ? kPredBandIntra : kPredBand[lm];
    float below[2] = {};
    for (int b = start; b < end; b++)
        for (int c = 0; c < channels; c++) {
            float& e = energy[c][b];
            const float predicted = from_frame * std::max(-9.f, e) + below[c];
            const int wanted = target ? int(std::floor(target[c][b] - predicted + .5f)) : 0;
            const int left = coder.bits() - coder.tell();
            int q = -1;
            if (left >= 15) {
                q = code_laplace(coder, unsigned(model[2 * b]) << 7, model[2 * b + 1] << 6, wanted);
            } else if (left >= 2) {
                q = coder.icdf(kSmallEnergyIcdf, 2, wanted > 0 ? 2 : wanted < 0);
                q = q >> 1 ^ -(q & 1);
            } else if (left >= 1) {
                q = -int(coder.bit_logp(1, wanted < 0));
            }
            e = predicted + float(q);
            below[c] += float(q) - from_band * float(q);
        }
}

// Section 4.3.1: tf gets the change of each band.
template<class Coder> void code_resolution(Coder& coder, int start, int end, int lm, bool transient, int* tf) {
    int logp = transient ? 2 : 4;
    const bool reserve = lm > 0 && coder.tell() + logp + 1 <= coder.bits();
    const int budget = coder.bits() - reserve;
    bool changed = false, any = false;
    for (int b = start; b < end; b++) {
        if (coder.tell() + logp <= budget) {
            changed ^= coder.bit_logp(unsigned(logp), false);
            any |= changed;
        }
        tf[b] = changed;
        logp = transient ? 4 : 5;
    }
    const auto& table = kTfChange[lm][transient];
    const bool select = reserve && table[0][any] != table[1][any] && coder.bit_logp(1, false);
    for (int b = start; b < end; b++) tf[b] = table[select][tf[b]];
}

// The boosts of single bands, for an encoder those wanted in 1/8 bits, and the tilt of the allocation, which is returned
template<class Coder>
int code_boosts(Coder& coder, Allocation& a, int start, int end, int lm, int channels, const int* wanted = nullptr, int trim = 5) {
    int logp = 6, bits = coder.bits() << 3, tell = coder.tell_frac();
    for (int b = start; b < end; b++) {
        const int n = channels * width(b) << lm, quantum = std::min(n << 3, std::max(6 << 3, n));
        a.cap[b] = (kCaps[lm][channels - 1][b] + 64) * n >> 2;
        a.boost[b] = 0;
        for (int p = logp; tell + (p << 3) < bits && a.boost[b] < a.cap[b]; p = 1) {
            const bool more = coder.bit_logp(unsigned(p), wanted && a.boost[b] + quantum / 2 < wanted[b]);
            tell = coder.tell_frac();
            if (!more) break;
            a.boost[b] += quantum;
            bits -= quantum;
        }
        if (a.boost[b]) logp = std::max(2, logp - 1);
    }
    return tell + (6 << 3) <= bits ? coder.icdf(kTrimIcdf, 7, trim) : 5;
}

} // namespace media::opus::celt
