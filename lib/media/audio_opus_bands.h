// Opus CELT layer: bit allocation and the shape of the bands (RFC 6716, sections 4.3.3 and 4.3.4)
// Copyright (C) 2027 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "media/audio_opus_celt_tables.h"
#include "media/audio_opus_range.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>

namespace media::opus::celt {

inline constexpr int width(int band) { return kEdges[band + 1] - kEdges[band]; }

// What a band got, in 1/8 bits for the shape and in bits per channel for the fine energy
struct Allocation {
    int cap[kBands], boost[kBands], shape[kBands], fine[kBands];
    bool late[kBands]; // the fine energy comes last for spare bits
    // Set by an encoder before as what it wants, coded as the number of bands of the last frame
    int coded, intensity;
    bool dual;
    int balance;
};

// Section 4.3.3. bits: what is left for everything after this, 1/8 bits; cap and boost are set.
template<class Coder>
void allocate(Coder& coder, Allocation& a, int start, int end, int lm, int channels, int trim, int bits) {
    const int floor = channels << 3;
    bits = std::max(bits, 0);
    const int skip_reserve = bits >= 8 ? 8 : 0;
    bits -= skip_reserve;
    int intensity_reserve = 0, dual_reserve = 0;
    if (channels == 2 && kLog2Frac[end - start] <= bits) {
        intensity_reserve = kLog2Frac[end - start];
        bits -= intensity_reserve;
        dual_reserve = bits >= 8 ? 8 : 0;
        bits -= dual_reserve;
    }

    int threshold[kBands], tilt[kBands], low[kBands], step[kBands];
    for (int b = start; b < end; b++) {
        threshold[b] = std::max(floor, (3 * width(b) << lm << 3) >> 4);
        tilt[b] = (channels * width(b) * (trim - 5 - lm) * (end - b - 1) * (1 << (lm + 3))) >> 6;
        if (width(b) << lm == 1) tilt[b] -= floor;
    }
    auto wanted = [&](int quality, int b) {
        const int v = quality < 11 ? (channels * width(b) * kAllocation[quality][b] << lm) >> 2 : a.cap[b];
        return v > 0 ? std::max(0, v + tilt[b]) : v;
    };
    // The sum for some amount of bits: bands below their threshold get only the floor, from the top down to the first
    // that reaches it.
    auto total = [&](auto amount, int* out) {
        int sum = 0;
        bool reached = false;
        for (int b = end; b-- > start;) {
            int v = amount(b);
            reached |= v >= threshold[b];
            v = reached ? std::min(v, a.cap[b]) : v >= floor ? std::min(floor, out ? a.cap[b] : floor) : 0;
            if (out) out[b] = v;
            sum += v;
        }
        return sum;
    };

    int lo = 1, hi = 10;
    while (lo <= hi) {
        const int mid = (lo + hi) >> 1;
        if (total([&](int b) { return wanted(mid, b) + a.boost[b]; }, nullptr) > bits) hi = mid - 1;
        else lo = mid + 1;
    }
    hi = lo--;
    int keep = start; // the last band that may not be skipped
    for (int b = start; b < end; b++) {
        low[b] = wanted(lo, b) + (lo > 0 ? a.boost[b] : 0);
        step[b] = std::max(0, wanted(hi, b) + a.boost[b] - low[b]);
        if (a.boost[b] > 0) keep = b;
    }
    lo = 0, hi = 64;
    for (int i = 0; i < 6; i++) {
        const int mid = (lo + hi) >> 1;
        (total([&](int b) { return low[b] + (mid * step[b] >> 6); }, nullptr) > bits ? hi : lo) = mid;
    }
    int* shape = a.shape;
    int used = total([&](int b) { return low[b] + (lo * step[b] >> 6); }, shape);

    // Bands at the top can be skipped.
    int coded = end;
    for (;; coded--) {
        const int b = coded - 1;
        if (b <= keep) {
            bits += skip_reserve;
            break;
        }
        const int span = kEdges[coded] - kEdges[start];
        const int left = bits - used, each = left / span;
        const int rest = std::max(left - span * each - (kEdges[b] - kEdges[start]), 0);
        int got = shape[b] + each * width(b) + rest;
        if (got >= std::max(threshold[b], floor + 8)) {
            // An encoder keeps a band with enough bits, the more readily if the last frame had it.
            const bool enough = coded <= start + 2 || got > (b < a.coded ? 7 : 9) * width(b) << lm << 3 >> 4;
            if (coder.bit_logp(1, enough)) break;
            used += 8;
            got -= 8;
        }
        used -= shape[b] + intensity_reserve;
        if (intensity_reserve) intensity_reserve = kLog2Frac[b - start];
        used += intensity_reserve;
        shape[b] = got >= floor ? floor : 0;
        used += shape[b];
    }
    a.coded = coded;

    a.intensity = intensity_reserve ? start + int(coder.uint(uint32_t(coded + 1 - start), uint32_t(std::clamp(a.intensity, start, coded) - start))) : 0;
    if (a.intensity <= start) bits += dual_reserve, dual_reserve = 0;
    a.dual = dual_reserve && coder.bit_logp(1, a.dual);

    const int span = kEdges[coded] - kEdges[start];
    int left = bits - used;
    const int each = left / span;
    left -= span * each;
    for (int b = start; b < coded; b++) {
        const int more = std::min(left, width(b));
        shape[b] += each * width(b) + more;
        left -= more;
    }

    // Split into fine energy and shape
    int balance = 0, b = start;
    for (; b < coded; b++) {
        const int n = width(b) << lm;
        const int all = shape[b] + balance;
        int excess;
        if (n > 1) {
            excess = std::max(all - a.cap[b], 0);
            const int v = all - excess;
            const int freedom = channels * n + (channels == 2 && n > 2 && !a.dual && b < a.intensity);
            const int log = freedom * (kLogWidth[b] + (lm << 3));
            int offset = (log >> 1) - freedom * 21;
            if (n == 2) offset += freedom << 3 >> 2;
            if (v + offset < freedom * 2 << 3) offset += log >> 2;
            else if (v + offset < freedom * 3 << 3) offset += log >> 3;
            int fine = std::max(0, v + offset + (freedom << 2)) / (freedom << 3);
            if (channels * fine > v >> 3) fine = v >> (channels - 1) >> 3;
            fine = std::min(fine, 8);
            a.fine[b] = fine;
            a.late[b] = fine * (freedom << 3) >= v + offset;
            shape[b] = v - (channels * fine << 3);
        } else {
            excess = std::max(0, all - floor);
            shape[b] = all - excess;
            a.fine[b] = 0;
            a.late[b] = true;
        }
        if (excess > 0) {
            const int extra = std::min(excess >> (channels + 2), 8 - a.fine[b]);
            a.fine[b] += extra;
            a.late[b] = extra * channels << 3 >= excess - balance;
            excess -= extra * channels << 3;
        }
        balance = excess;
    }
    a.balance = balance;
    for (; b < end; b++) {
        a.fine[b] = shape[b] >> (channels - 1) >> 3;
        a.late[b] = a.fine[b] < 1;
        shape[b] = 0;
    }
}

enum Spread { kSpreadNone, kSpreadLight, kSpreadNormal, kSpreadAggressive };

inline uint32_t next_random(uint32_t seed) { return 1664525 * seed + 1013904223; }

inline void normalize(float* x, int n, float gain) {
    float e = 1e-15f;
    for (int i = 0; i < n; i++) e += x[i] * x[i];
    const float g = gain / std::sqrt(e);
    for (int i = 0; i < n; i++) x[i] *= g;
}

// Shapes of the bands of one frame. An encoder gets them normalised in x, where they are changed, and needs no folding.
template<class Coder> class BandCoder {
    static constexpr bool kEncodes = Coder::kEncodes;

public:
    struct Frame {
        int start, end, lm;
        bool transient;
        int spread;
        const int* tf; // change of the time/frequency resolution
        int bits;      // of the frame, 1/8 bits
        bool mono;     // output: channels of opposite signs would cancel each other (RFC 8251, section 10)
        const float (*level)[kBands] = nullptr; // for an encoder: amplitude of the bands
    };

    // x[c] + (kEdges[band] << lm) gets a vector of norm 1 for each channel and band, masks[c][band] the blocks that are not 0.
    void run(Coder& coder, const Frame& f, const Allocation& a, int channels, float* const x[2],
                uint8_t (*masks)[kBands], uint32_t& seed) {
        coder_ = &coder, seed_ = &seed, level_ = f.level, spread_ = f.spread, intensity_ = a.intensity, mono_ = f.mono;
        const int lm = f.lm, blocks = f.transient ? 1 << lm : 1;
        int balance = a.balance, source = 0;
        bool dual = a.dual, move = true;
        for (int b = f.start; b < f.end; b++) {
            const int at = kEdges[b] << lm, n = width(b) << lm, first = kEdges[f.start] << lm;
            const int tell = coder.tell_frac();
            if (b != f.start) balance -= tell;
            left_ = f.bits - tell - 1;
            int bits = 0;
            if (b < a.coded) bits = std::max(0, std::min({16383, left_ + 1, a.shape[b] + balance / std::min(3, a.coded - b)}));

            if ((at - n >= first || b == f.start + 1) && (move || source == 0)) source = b;
            if (b == f.start + 1) {
                // RFC 8251, section 9: the first band of the hybrid mode is repeated to be wide enough for the second.
                const int n1 = width(f.start) << lm;
                for (auto& s : fold_)
                    if (n > n1) std::memmove(s + first + n1, s + first + 2 * n1 - n, size_t(n - n1) * sizeof(float));
            }

            // The blocks that are not 0 in the bands to fold from
            const float *low_x = nullptr, *low_y = nullptr;
            unsigned mask_x = (1u << blocks) - 1, mask_y = mask_x;
            if (source && (f.spread != kSpreadAggressive || blocks > 1 || f.tf[b] < 0)) {
                const int from = std::max(first, (kEdges[source] << lm) - n);
                int i = source;
                while (kEdges[--i] << lm > from) {}
                int stop = source - 1;
                while (++stop < b && kEdges[stop] << lm < from + n) {}
                mask_x = mask_y = 0;
                do mask_x |= masks[0][i], mask_y |= masks[channels - 1][i]; while (++i < stop);
                low_x = fold_[0] + from, low_y = fold_[1] + from;
            }
            if (dual && b == a.intensity) {
                dual = false;
                for (int i = first; i < at; i++) fold_[0][i] = .5f * (fold_[0][i] + fold_[1][i]);
            }

            const Band s{b, lm, blocks, f.tf[b]};
            if (dual) {
                mask_x = single(s, x[0] + at, n, bits / 2, low_x, fold_[0] + at, 1.f, mask_x);
                mask_y = single(s, x[1] + at, n, bits / 2, low_y, fold_[1] + at, 1.f, mask_y);
            } else if (channels == 2) {
                mask_x = mask_y = stereo(s, x[0] + at, x[1] + at, n, bits, low_x, fold_[0] + at, mask_x | mask_y);
            } else {
                mask_x = mask_y = single(s, x[0] + at, n, bits, low_x, fold_[0] + at, 1.f, mask_x | mask_y);
            }
            masks[0][b] = uint8_t(mask_x);
            masks[channels - 1][b] = uint8_t(mask_y);
            balance += a.shape[b] + tell;
            move = bits > n << 3;
        }
    }

private:
    struct Band { int band, lm, blocks, tf; };
    struct Split { int angle, mid, side, delta, used; bool invert; };

    static constexpr int mul16(int a, int b) { return (16384 + int32_t(int16_t(a)) * int16_t(b)) >> 15; }

    static int cosine(int x) {
        const int v = (4096 + x * x) >> 13;
        return 1 + 32767 - v + mul16(v, -7651 + mul16(v, 8277 + mul16(-626, v)));
    }
    static int log2_tan(int side, int mid) {
        const int lm = ilog(uint32_t(mid)), ls = ilog(uint32_t(side));
        mid <<= 15 - lm, side <<= 15 - ls;
        return (ls - lm) * 2048 + mul16(side, mul16(side, -2597) + 7932) - mul16(mid, mul16(mid, -2597) + 7932);
    }
    static uint32_t root(uint32_t v) {
        uint32_t r = uint32_t(std::sqrt(double(v)));
        while (uint64_t(r) * r > v) r--;
        while (uint64_t(r + 1) * (r + 1) <= v) r++;
        return r;
    }

    // Section 4.3.4.4: the angle between the two halves or channels of n coefficients each
    // measured: that of the input, from 0 to 16384
    Split split(const Band& s, int n, int& bits, int blocks, int lm, bool stereo, unsigned& fill, int halves, int measured) {
        static constexpr int16_t kExp[8] = {16384, 17866, 19483, 21247, 23170, 25267, 27554, 30048};
        const int pulse_cap = kLogWidth[s.band] + lm * 8;
        const int offset = (pulse_cap >> 1) - (stereo && n == 2 ? 16 : 4);
        const int freedom = 2 * n - 1 - (stereo && n == 2);
        const int q = std::min({64, bits - pulse_cap - 32, (bits + freedom * offset) / freedom});
        int steps = q < 4 ? 1 : ((kExp[q & 7] >> (14 - (q >> 3))) + 1) >> 1 << 1;
        if (stereo && s.band >= intensity_) steps = 1;

        Split r{};
        const int tell = coder_->tell_frac();
        if (steps != 1) {
            const int half = steps >> 1;
            int angle = (measured * steps + 8192) >> 14;
            if (stereo && n > 2) {
                const int total = 3 * (half + 1) + half;
                if constexpr (!kEncodes) {
                    const int v = int(coder_->decode(uint32_t(total)));
                    angle = v < (half + 1) * 3 ? v / 3 : half + 1 + v - (half + 1) * 3;
                }
                const int low = angle <= half ? 3 * angle : angle - 1 - half + (half + 1) * 3;
                symbol(low, angle <= half ? 3 : 1, total);
            } else if (blocks > 1 || stereo) {
                angle = int(coder_->uint(uint32_t(steps + 1), uint32_t(angle)));
            } else {
                const int total = (half + 1) * (half + 1);
                if constexpr (!kEncodes) {
                    const int v = int(coder_->decode(uint32_t(total)));
                    angle = v < half * (half + 1) >> 1
                                ? int(root(uint32_t(8 * v + 1)) - 1) >> 1
                                : int(uint32_t(2 * (steps + 1)) - root(uint32_t(8 * (total - v - 1) + 1))) >> 1;
                }
                const int size = angle <= half ? angle + 1 : steps + 1 - angle;
                symbol(angle <= half ? angle * (angle + 1) >> 1 : total - (size * (size + 1) >> 1), size, total);
            }
            r.angle = angle * 16384 / steps;
        } else if (stereo) {
            r.invert = bits > 16 && left_ > 16 && coder_->bit_logp(2, measured > 8192) && !mono_;
        }
        r.used = coder_->tell_frac() - tell;
        bits -= r.used;

        if (r.angle == 0) {
            r.mid = 32767, r.side = 0, r.delta = -16384;
            fill &= (1u << halves) - 1;
        } else if (r.angle == 16384) {
            r.mid = 0, r.side = 32767, r.delta = 16384;
            fill &= ((1u << halves) - 1) << halves;
        } else {
            r.mid = cosine(r.angle), r.side = cosine(16384 - r.angle);
            r.delta = mul16((n - 1) << 7, log2_tan(r.side, r.mid));
        }
        return r;
    }

    void symbol(int low, int size, int total) {
        if constexpr (kEncodes) coder_->encode(uint32_t(low), uint32_t(low + size), uint32_t(total));
        else coder_->update(uint32_t(low), uint32_t(low + size), uint32_t(total));
    }
    static int angle_of(const float* mid, const float* side, int n) {
        float m = 1e-15f, s = 1e-15f;
        for (int i = 0; i < n; i++) m += mid[i] * mid[i], s += side[i] * side[i];
        return int(.5f + 16384 * .63661977236758134f * std::atan2(std::sqrt(s), std::sqrt(m)));
    }

    // Both halves of a split share the bits; what the first leaves goes to the second. f(second half, bits)
    template<class F> void share(const Split& r, int bits, F f) {
        int mid = std::max(0, std::min(bits, (bits - r.delta) / 2)), side = bits - mid;
        left_ -= r.used;
        const int before = left_;
        const bool side_first = mid < side;
        int& first = side_first ? side : mid;
        int& second = side_first ? mid : side;
        f(side_first, first);
        const int spare = first - (before - left_);
        if (spare > 24 && r.angle != (side_first ? 16384 : 0)) second += spare - 24;
        f(!side_first, second);
    }

    static const uint8_t* cost(const Band& s, int lm) { return kPulseCost + kPulseCostIndex[lm + 1][s.band]; }

    // A part of the band of one channel, in blocks one after the other; returns the blocks that are not 0.
    unsigned part(const Band& s, float* x, int n, int bits, int blocks, const float* low, int lm, float gain, unsigned fill) {
        const uint8_t* c = cost(s, lm);
        if (lm != -1 && bits > c[c[0]] + 12 && n > 2) {
            n >>= 1;
            const int halves = (blocks + 1) >> 1;
            if (blocks == 1) fill = (fill & 1) | fill << 1;
            Split r = split(s, n, bits, blocks, lm - 1, false, fill, halves, kEncodes ? angle_of(x, x + n, n) : 0);
            if (blocks > 1 && (r.angle & 0x3fff)) {
                // More for the quieter half of blocks, as the louder masks it less
                if (r.angle > 8192) r.delta -= r.delta >> (4 - (lm - 1));
                else r.delta = std::min(0, r.delta + (n << 3 >> (5 - (lm - 1))));
            }
            unsigned mask = 0;
            share(r, bits, [&](bool second, int b) {
                if (second) mask |= part(s, x + n, n, b, halves, low ? low + n : nullptr, lm - 1, gain * r.side * (1 / 32768.f),
                                         fill >> halves) << (blocks >> 1);
                else mask |= part(s, x, n, b, halves, low, lm - 1, gain * r.mid * (1 / 32768.f), fill);
            });
            return mask;
        }

        // The number of pulses whose cost is the nearest
        int lo = 0, hi = c[0];
        const int target = bits - 1;
        for (int i = 0; i < 6; i++) {
            const int mid = (lo + hi + 1) >> 1;
            (c[mid] >= target ? hi : lo) = mid;
        }
        int q = target - (lo ? c[lo] : -1) <= c[hi] - target ? lo : hi;
        auto price = [&](int v) { return v ? c[v] + 1 : 0; };
        left_ -= price(q);
        while (left_ < 0 && q > 0) {
            left_ += price(q);
            left_ -= price(--q);
        }
        const int k = q < 8 ? q : (8 + (q & 7)) << ((q >> 3) - 1);
        if constexpr (kEncodes) {
            if (k) write_pulses(x, n, k, blocks);
            return 0;
        } else {
            return k ? pulses(x, n, k, blocks, gain) : fold(x, n, blocks, low, gain, fill);
        }
    }

    // A part without pulses: what lies below it, or noise
    unsigned fold(float* x, int n, int blocks, const float* low, float gain, unsigned fill) {

        const unsigned all = (1u << blocks) - 1;
        fill &= all;
        if (!fill) {
            std::fill_n(x, n, 0.f);
            return 0;
        }
        uint32_t seed = *seed_;
        if (!low) {
            for (int i = 0; i < n; i++) x[i] = float(int32_t(seed = next_random(seed)) >> 20);
            fill = all;
        } else {
            for (int i = 0; i < n; i++) {
                seed = next_random(seed);
                x[i] = low[i] + (seed & 0x8000 ? 1 / 256.f : -1 / 256.f);
            }
        }
        *seed_ = seed;
        normalize(x, n, gain);
        return fill;
    }

    void write_pulses(float* x, int n, int k, int blocks) {
        const PulseCounts& u = kPulseCounts;
        rotate(x, n, k, blocks);
        place(x, n, k);
        uint32_t index = 0;
        for (int i = 0, left = k; left > 0; i++) {
            if (x[i] < 0 && placed_[i]) index += u(n - i, left + 1);
            left -= placed_[i];
            index += u(n - i, left);
        }
        coder_->uint(u(n, k) + u(n, k + 1), index);
    }

    // Section 4.3.4.2: the vector of k pulses, then its rotation
    unsigned pulses(float* x, int n, int k, int blocks, float gain) {
        const PulseCounts& u = kPulseCounts;
        uint32_t index = coder_->uint(u(n, k) + u(n, k + 1));
        const int total = k;
        int energy = 0;
        int i = 0;
        for (int dims = n; k > 0; dims--, i++) {
            const uint32_t negative = u(dims, k + 1);
            const bool minus = index >= negative;
            if (minus) index -= negative;
            const int before = k;
            while (u(dims, k) > index) k--;
            index -= u(dims, k);
            const int v = before - k;
            x[i] = float(minus ? -v : v);
            energy += v * v;
        }
        std::fill(x + i, x + n, 0.f);
        unsigned mask = 1;
        if (blocks > 1) {
            mask = 0;
            const int size = n / blocks;
            for (int j = 0; j < i; j++) mask |= unsigned(x[j] != 0) << (j / size);
        }
        const float g = gain / std::sqrt(float(energy));
        for (int j = 0; j < i; j++) x[j] *= g;
        rotate(x, n, total, blocks);
        return mask;
    }

    // The k pulses nearest to the direction of x, without signs
    void place(const float* x, int n, int k) {
        float sum = 1e-15f, along = 0, energy = 0;
        for (int i = 0; i < n; i++) sum += size_[i] = std::abs(x[i]), placed_[i] = 0;
        int left = k;
        if (2 * k > n && sum > 1e-9f) {
            // Most of them by projection; rounding down leaves some over.
            const float scale = (float(k) + .8f) / sum;
            for (int i = 0; i < n && left; i++) {
                const int v = std::min(int(scale * size_[i]), left);
                placed_[i] = v, left -= v;
                along += float(v) * size_[i], energy += float(v * v);
            }
        }
        // The others one by one where (x y)^2 / (y y) grows the most
        for (; left; left--) {
            int best = 0;
            float top = -1, under = 1;
            for (int i = 0; i < n; i++) {
                const float a = along + size_[i], e = energy + float(2 * placed_[i] + 1), score = a * a;
                if (score * under > top * e) top = score, under = e, best = i;
            }
            along += size_[best], energy += float(2 * placed_[best] + 1);
            placed_[best]++;
        }
    }

    // Section 4.3.4.3, for an encoder the other way
    void rotate(float* x, int n, int k, int blocks) const {
        static constexpr int kFactor[3] = {15, 10, 5};
        if (2 * k >= n || spread_ == kSpreadNone) return;
        const float g = float(n) / float(n + kFactor[spread_ - 1] * k), angle = .5f * g * g;
        const float c = std::cos(.5f * 3.1415926535897931f * angle), s = std::cos(.5f * 3.1415926535897931f * (1 - angle));
        int stride = 0;
        if (n >= 8 * blocks) {
            stride = 1;
            while ((stride * stride + stride) * blocks + (blocks >> 2) < n) stride++;
        }
        n /= blocks;
        for (int b = 0; b < blocks; b++, x += n) {
            if (kEncodes) turn(x, n, 1, c, -s);
            if (stride) turn(x, n, stride, s, kEncodes ? -c : c);
            if (!kEncodes) turn(x, n, 1, c, s);
        }
    }
    static void turn(float* x, int n, int stride, float c, float s) {
        for (int i = 0; i < n - stride; i++) {
            const float a = x[i], b = x[i + stride];
            x[i + stride] = c * b + s * a;
            x[i] = c * a - s * b;
        }
        for (int i = n - 2 * stride - 1; i >= 0; i--) {
            const float a = x[i], b = x[i + stride];
            x[i + stride] = c * b + s * a;
            x[i] = c * a - s * b;
        }
    }

    static void haar(float* x, int n, int stride) {
        for (int i = 0; i < stride; i++)
            for (int j = 0; j < n >> 1; j++) {
                float &a = x[stride * 2 * j + i], &b = x[stride * (2 * j + 1) + i];
                const float p = .70710678f * a, q = .70710678f * b;
                a = p + q, b = p - q;
            }
    }
    // Between the order by frequency and that by block
    void by_block(float* x, int n, int blocks, bool hadamard) {
        for (int i = 0; i < blocks; i++) {
            float* to = temp_ + (hadamard ? kHadamardOrder[blocks - 2 + i] : i) * n;
            for (int j = 0; j < n; j++) to[j] = x[j * blocks + i];
        }
        std::copy_n(temp_, n * blocks, x);
    }
    void by_frequency(float* x, int n, int blocks, bool hadamard) {
        for (int i = 0; i < blocks; i++) {
            const float* from = x + (hadamard ? kHadamardOrder[blocks - 2 + i] : i) * n;
            for (int j = 0; j < n; j++) temp_[j * blocks + i] = from[j];
        }
        std::copy_n(temp_, n * blocks, x);
    }

    void sign(float& x, int& bits) {
        bool minus = false;
        if (left_ >= 8) {
            minus = coder_->raw(1, x < 0);
            left_ -= 8;
            bits -= 8;
        }
        x = minus ? -1.f : 1.f;
    }

    // The band of one channel, with its change of the time/frequency resolution; out is kept for folding.
    unsigned single(const Band& s, float* x, int n, int bits, const float* low, float* out, float gain, unsigned fill) {
        if (n == 1) {
            sign(x[0], bits);
            if (out) out[0] = x[0];
            return 1;
        }
        static constexpr uint8_t kJoin[16] = {0, 1, 1, 1, 2, 3, 3, 3, 2, 3, 3, 3, 2, 3, 3, 3};
        static constexpr uint8_t kDivide[16] = {0x00, 0x03, 0x0c, 0x0f, 0x30, 0x33, 0x3c, 0x3f,
                                                0xc0, 0xc3, 0xcc, 0xcf, 0xf0, 0xf3, 0xfc, 0xff};
        const bool one = s.blocks == 1;
        const int join = std::max(s.tf, 0);
        int blocks = s.blocks, size = n / blocks, divide = 0;
        float* copy = kEncodes ? x : nullptr; // what follows the change of the resolution
        if (!kEncodes && low && (join || (!(size & 1) && s.tf < 0) || blocks > 1)) {
            std::copy_n(low, n, scratch_);
            low = copy = scratch_;
        }
        for (int i = 0; i < join; i++) {
            if (copy) haar(copy, n >> i, 1 << i);
            fill = kJoin[fill & 15] | unsigned(kJoin[fill >> 4]) << 2;
        }
        blocks >>= join, size <<= join;
        for (; !(size & 1) && divide < -s.tf; divide++) {
            if (copy) haar(copy, size, blocks);
            fill |= fill << blocks;
            blocks <<= 1, size >>= 1;
        }
        if (blocks > 1 && copy) by_block(copy, size >> join, blocks << join, one);

        unsigned mask = part(s, x, n, bits, blocks, low, s.lm, gain, fill);
        if constexpr (kEncodes) return 0;

        if (blocks > 1) by_frequency(x, size >> join, blocks << join, one);
        for (int i = 0; i < divide; i++) {
            blocks >>= 1, size <<= 1;
            mask |= mask >> blocks;
            haar(x, size, blocks);
        }
        for (int i = 0; i < join; i++) {
            mask = kDivide[mask & 15];
            haar(x, n >> i, 1 << i);
        }
        blocks <<= join;
        if (out) {
            const float scale = std::sqrt(float(n));
            for (int i = 0; i < n; i++) out[i] = scale * x[i];
        }
        return mask & ((1u << blocks) - 1);
    }

    // Both channels of a band as mid and side
    unsigned stereo(const Band& s, float* x, float* y, int n, int bits, const float* low, float* out, unsigned fill) {
        if (n == 1) {
            sign(x[0], bits);
            sign(y[0], bits);
            out[0] = x[0];
            return 1;
        }
        const unsigned whole = fill;
        int measured = 0;
        if constexpr (kEncodes) {
            for (int i = 0; i < n; i++) scratch_[i] = x[i] + y[i], temp_[i] = y[i] - x[i];
            measured = angle_of(scratch_, temp_, n);
        }
        const Split r = split(s, n, bits, s.blocks, s.lm, true, fill, s.blocks, measured);
        if constexpr (kEncodes) {
            // Only the middle is left: of each channel as much as it is loud
            float l = .70710678f, d = l;
            if (!r.angle) l = level_[0][s.band], d = level_[1][s.band] * (r.invert ? -1.f : 1.f);
            const float g = 1 / (std::sqrt(l * l + d * d) + 1e-15f);
            for (int i = 0; i < n; i++) {
                const float a = x[i], b = y[i];
                x[i] = g * (l * a + d * b);
                y[i] = g * (l * b - d * a);
            }
        }
        const float mid = r.mid * (1 / 32768.f), side = r.side * (1 / 32768.f);
        unsigned mask = 0;
        if (n == 2) {
            // The side is at a right angle to the mid: only its sign is coded.
            const bool coded = r.angle != 0 && r.angle != 16384;
            left_ -= r.used + (coded ? 8 : 0);
            float *a = r.angle > 8192 ? y : x, *b = r.angle > 8192 ? x : y;
            const float sign = coded && coder_->raw(1, a[0] * b[1] < a[1] * b[0]) ? -1.f : 1.f;
            mask = single(s, a, n, bits - (coded ? 8 : 0), low, out, 1.f, whole);
            if constexpr (kEncodes) return 0;
            b[0] = -sign * a[1];
            b[1] = sign * a[0];
            for (int i = 0; i < 2; i++) {
                const float m = mid * x[i], d = side * y[i];
                x[i] = m - d;
                y[i] = m + d;
            }
        } else {
            share(r, bits, [&](bool second, int b) {
                if (second) mask |= single(s, y, n, b, nullptr, nullptr, side, fill >> s.blocks);
                else mask |= single(s, x, n, b, low, out, 1.f, fill);
            });
            if (!kEncodes) merge(x, y, mid, n);
        }
        if (r.invert && !kEncodes)
            for (int i = 0; i < n; i++) y[i] = -y[i];
        return mask;
    }

    static void merge(float* x, float* y, float mid, int n) {
        float cross = 0, side = 0;
        for (int i = 0; i < n; i++) cross += x[i] * y[i], side += y[i] * y[i];
        cross *= mid;
        const float left = mid * mid + side - 2 * cross, right = mid * mid + side + 2 * cross;
        if (right < 6e-4f || left < 6e-4f) {
            std::copy_n(x, n, y);
            return;
        }
        const float gl = 1 / std::sqrt(left), gr = 1 / std::sqrt(right);
        for (int i = 0; i < n; i++) {
            const float m = mid * x[i], d = y[i];
            x[i] = gl * (m - d);
            y[i] = gr * (m + d);
        }
    }

    Coder* coder_ = nullptr;
    const float (*level_)[kBands] = nullptr;
    uint32_t* seed_ = nullptr;
    int spread_ = 0, intensity_ = 0, left_ = 0;
    bool mono_ = false;
    float fold_[2][100 << kMaxLm] = {};
    float scratch_[22 << kMaxLm] = {}, temp_[22 << kMaxLm] = {};
    float size_[22 << kMaxLm] = {}; // of an encoder, as the next
    int placed_[22 << kMaxLm] = {};
};

// Section 4.3.5: blocks of a transient that got no pulses are filled with noise below the energy of the last frames.
inline void anti_collapse(float* const x[2], const uint8_t (*masks)[kBands], int lm, int channels, int start, int end,
                          const float (*energy)[kBands], const float (*last1)[kBands], const float (*last2)[kBands],
                          const int* shape, uint32_t seed) {
    for (int b = start; b < end; b++) {
        const int w = width(b), depth = (1 + shape[b]) / (w << lm);
        const float limit = .5f * std::exp2(-.125f * float(depth)), scale = 1 / std::sqrt(float(w << lm));
        for (int c = 0; c < channels; c++) {
            float p1 = last1[c][b], p2 = last2[c][b];
            if (channels == 1) p1 = std::max(p1, last1[1][b]), p2 = std::max(p2, last2[1][b]);
            const float fall = std::max(0.f, energy[c][b] - std::min(p1, p2));
            const float r = scale * std::min(limit, 2 * std::exp2(-fall) * (lm == 3 ? 1.41421356f : 1.f));
            float* v = x[c] + (kEdges[b] << lm);
            bool filled = false;
            for (int k = 0; k < 1 << lm; k++) {
                if (masks[c][b] >> k & 1) continue;
                for (int j = 0; j < w; j++) {
                    seed = next_random(seed);
                    v[(j << lm) + k] = seed & 0x8000 ? r : -r;
                }
                filled = true;
            }
            if (filled) normalize(v, w << lm, 1.f);
        }
    }
}

} // namespace media::opus::celt
