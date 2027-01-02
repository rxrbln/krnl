// Opus SILK layer: linear prediction for speech at 8, 12 or 16 kHz, output at 48 kHz (RFC 6716, section 4.2)
// Copyright (C) 2027 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
//
// The arithmetic is normative to the bit: fixed point, the number after a Q in the comments is that of the fraction bits.

#pragma once

#include "media/audio_opus_range.h"
#include "media/audio_opus_silk_tables.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <vector>

namespace media::opus::silk {

constexpr int kMaxOrder = 16;
constexpr int kMaxLength = 320;  // a frame of 20 ms at 16 kHz
constexpr int kMaxSubframe = 80; // 5 ms
constexpr int kMaxSubframes = 4;

// Sums and shifts wrap around in 32 bits.
inline int32_t add(int32_t a, int32_t b) { return int32_t(uint32_t(a) + uint32_t(b)); }
inline int32_t shl(int32_t v, int n) { return int32_t(uint32_t(v) << n); }
inline int32_t shl_sat(int32_t v, int n) {
    return int32_t(std::clamp(int64_t(v) * (int64_t(1) << std::min(n, 32)), int64_t(INT32_MIN), int64_t(INT32_MAX)));
}
inline int32_t round_shift(int64_t v, int n) { return int32_t(((v >> (n - 1)) + 1) >> 1); }
// a * b >> 16
inline int32_t mul(int32_t a, int32_t b) { return int32_t((int64_t(a) * b) >> 16); }
inline int32_t mul_high(int32_t a, int32_t b) { return int32_t((int64_t(a) * b) >> 32); }
inline int16_t sat16(int32_t v) { return int16_t(std::clamp(v, -32768, 32767)); }
inline int32_t magnitude(int32_t v) { return v < 0 ? int32_t(0u - uint32_t(v)) : v; }
inline uint32_t next_random(uint32_t seed) { return seed * 196314165 + 907633515; }

// Approximations of (1 << q) / b and (a << q) / b
inline int32_t inverse(int32_t b, int q) {
    const int head = __builtin_clz(uint32_t(magnitude(b))) - 1;
    const int32_t scaled = shl(b, head), inv = (INT32_MAX >> 2) / (scaled >> 16);
    const int32_t error = shl((1 << 29) - mul(scaled, int16_t(inv)), 3);
    const int32_t r = add(shl(inv, 16), mul(error, inv));
    const int shift = 61 - head - q;
    return shift <= 0 ? shl_sat(r, -shift) : shift < 32 ? r >> shift : 0;
}
inline int32_t divide(int32_t a, int32_t b, int q) {
    const int a_head = a ? __builtin_clz(uint32_t(magnitude(a))) - 1 : 31, b_head = __builtin_clz(uint32_t(magnitude(b))) - 1;
    const int32_t n = shl(a, a_head), d = shl(b, b_head), inv = (INT32_MAX >> 2) / (d >> 16);
    int32_t r = mul(n, int16_t(inv));
    r = add(r, mul(add(n, -shl(mul_high(d, r), 3)), int16_t(inv)));
    const int shift = 29 + a_head - b_head - q;
    return shift < 0 ? shl_sat(r, -shift) : shift < 32 ? r >> shift : 0;
}
inline int32_t square_root(int32_t v) {
    if (v <= 0) return 0;
    const int zeros = __builtin_clz(uint32_t(v));
    const int fraction = int((zeros < 24 ? uint32_t(v) >> (24 - zeros) : uint32_t(v) << (zeros - 24)) & 127);
    const int32_t r = (zeros & 1 ? 32768 : 46214) >> (zeros >> 1);
    return r + mul(r, int16_t(213 * fraction));
}
// 2 ^ (v / 128)
inline int32_t power_of_2(int32_t v) {
    if (v < 0) return 0;
    const int32_t r = 1 << (v >> 7), f = v & 127, curve = f + mul(f * (128 - f), -174);
    return v < 2048 ? r + ((r * curve) >> 7) : r + (r >> 7) * curve;
}

// Section 4.2.7.5.8: 1 / prediction gain in Q30, 0 if the filter is not stable
inline int32_t inverse_gain(const int16_t* coef, int order) {
    constexpr int32_t kLimit = int32_t(.99975 * (1 << 24) + .5);
    int32_t a[kMaxOrder], sum = 0, gain = 1 << 30;
    for (int i = 0; i < order; i++) a[i] = coef[i] * 4096, sum += coef[i];
    if (sum >= 4096) return 0;
    for (int k = order - 1;; k--) {
        if (a[k] > kLimit || a[k] < -kLimit) return 0;
        const int32_t reflection = -shl(a[k], 7), rest = (1 << 30) - mul_high(reflection, reflection);
        gain = shl(mul_high(gain, rest), 2);
        if (!k) return gain;
        const int q = 32 - __builtin_clz(uint32_t(rest));
        const int32_t scale = inverse(rest, q + 30);
        const auto step = [&](int32_t v, int32_t mirrored, int32_t& out) {
            const int64_t d = std::clamp(int64_t(v) - round_shift(int64_t(mirrored) * reflection, 31), int64_t(INT32_MIN),
                                         int64_t(INT32_MAX));
            const int64_t r = (((d * scale) >> (q - 1)) + 1) >> 1;
            out = int32_t(r);
            return r == out;
        };
        for (int i = 0; i < (k + 1) / 2; i++) {
            const int32_t low = a[i], high = a[k - 1 - i];
            if (!step(low, high, a[i]) || !step(high, low, a[k - 1 - i])) return 0;
        }
    }
}

// Moves the poles of a filter towards 0.
template <class T> void expand_bandwidth(T* a, int order, int32_t chirp) {
    const int32_t less = chirp - 65536;
    for (int i = 0; i < order; i++) {
        a[i] = sizeof(T) == 2 ? T(round_shift(chirp * int32_t(a[i]), 16)) : T(mul(chirp, a[i]));
        chirp += round_shift(chirp * less, 16);
    }
}

// Section 4.2.7.5.6: line spectral frequencies (Q15) to prediction coefficients (Q12)
inline void lsf_to_filter(const int16_t* lsf, int order, int16_t* out) {
    static constexpr uint8_t kOrder16[16] = {0, 15, 8, 7, 4, 11, 12, 3, 2, 13, 10, 5, 6, 9, 14, 1};
    static constexpr uint8_t kOrder10[10] = {0, 9, 6, 3, 4, 5, 8, 1, 2, 7};
    int32_t cosine[kMaxOrder], p[kMaxOrder / 2 + 1], q[kMaxOrder / 2 + 1], a[kMaxOrder];
    for (int k = 0; k < order; k++) {
        const int i = lsf[k] >> 8, f = lsf[k] & 255;
        cosine[(order == 16 ? kOrder16 : kOrder10)[k]] = round_shift(kCosine[i] * 256 + (kCosine[i + 1] - kCosine[i]) * f, 4);
    }
    const int half = order / 2;
    const auto polynomial = [&](const int32_t* c, int32_t* r) {
        const auto times = [](int32_t x, int32_t y) { return round_shift(int64_t(x) * y, 16); };
        r[0] = 1 << 16;
        r[1] = -c[0];
        for (int k = 1; k < half; k++) {
            const int32_t f = c[2 * k];
            r[k + 1] = add(shl(r[k - 1], 1), -times(f, r[k]));
            for (int n = k; n > 1; n--) r[n] = add(r[n], add(r[n - 2], -times(f, r[n - 1])));
            r[1] = add(r[1], -f);
        }
    };
    polynomial(cosine, p);
    polynomial(cosine + 1, q);
    for (int k = 0; k < half; k++) {
        const int32_t sum = add(p[k + 1], p[k]), difference = add(q[k + 1], -q[k]);
        a[k] = add(-difference, -sum);
        a[order - 1 - k] = add(difference, -sum);
    }

    // The coefficients have to fit into 16 bits and the filter has to be stable.
    int tries = 0;
    for (; tries < 10; tries++) {
        int32_t largest = 0;
        int at = 0;
        for (int k = 0; k < order; k++)
            if (magnitude(a[k]) > largest) largest = magnitude(a[k]), at = k;
        largest = round_shift(largest, 5);
        if (largest <= INT16_MAX) break;
        largest = std::min(largest, 163838);
        expand_bandwidth(a, order, 65470 - ((largest - INT16_MAX) << 14) / ((largest * (at + 1)) >> 2));
    }
    for (int k = 0; k < order; k++) {
        out[k] = sat16(round_shift(a[k], 5));
        if (tries == 10) a[k] = out[k] * 32;
    }
    for (int i = 0; i < 16 && inverse_gain(out, order) < 107374; i++) { // gain of 10000
        expand_bandwidth(a, order, 65536 - (2 << i));
        for (int k = 0; k < order; k++) out[k] = int16_t(round_shift(a[k], 5));
    }
}

// out[i] = in[i] + prediction from the order samples before, which are in front of out
inline void synthesize(const int32_t* in, int32_t* out, int n, const int16_t* a, int order) {
    for (int i = 0; i < n; i++) {
        int32_t sum = order / 2;
        for (int j = 0; j < order; j++) sum = add(sum, mul(out[i - 1 - j], a[j]));
        out[i] = add(in[i], shl(sum, 4));
    }
}
// What the prediction leaves of a signal, from the sample order on
inline void residual(const int16_t* in, int16_t* out, int n, const int16_t* a, int order) {
    for (int i = order; i < n; i++) {
        int32_t sum = 0;
        for (int j = 0; j < order; j++) sum = add(sum, in[i - 1 - j] * a[j]);
        out[i] = sat16(round_shift(add(in[i] * 4096, -sum), 12));
    }
}

// Constants that depend on the order of the filter
struct LsfCodebook {
    int order, step; // step: Q16
    const uint8_t *icdf, *base, *select, *residual_icdf, *prediction;
    const int16_t* distance;
};
constexpr LsfCodebook kNarrow = {10, 11796, kNarrowLsfIcdf[0], kNarrowLsf[0], kNarrowLsfSelect[0],
                                 kNarrowLsfResidualIcdf[0], kNarrowLsfPrediction[0], kNarrowLsfDistance};
constexpr LsfCodebook kWide = {16, 9830, kWideLsfIcdf[0], kWideLsf[0], kWideLsfSelect[0],
                               kWideLsfResidualIcdf[0], kWideLsfPrediction[0], kWideLsfDistance};

// 8, 12 or 16 kHz to 48 kHz: doubled by all-pass filters, then interpolated
class Upsampler {
public:
    void reset(int khz) { *this = Upsampler{}; khz_ = khz; }

    // n: a multiple of 1 ms; writes n * 48 / khz samples, stride apart
    void run(const int16_t* in, int n, float* out, int stride) {
        const int delay = khz_ == 8 ? 0 : khz_ == 12 ? 4 : 7;
        int16_t doubled[8 + 2 * kMaxLength];
        std::copy_n(history_, 8, doubled);
        for (int i = 0; i < n; i++) {
            const int32_t v = (i < delay ? delayed_[i] : in[i - delay]) * 1024;
            doubled[8 + 2 * i] = filter(v, state_, kUpsampleEven);
            doubled[9 + 2 * i] = filter(v, state_ + 3, kUpsampleOdd);
        }
        std::copy_n(in + n - delay, delay, delayed_);
        std::copy_n(doubled + 2 * n, 8, history_);
        for (int i = 0, at = 0; i < n * 48 / khz_; i++, at += khz_) {
            const int16_t* s = doubled + at / 24;
            const int phase = at % 24 / 2;
            int32_t sum = 0;
            for (int k = 0; k < 4; k++) sum += s[k] * kInterpolate[phase][k] + s[7 - k] * kInterpolate[11 - phase][k];
            out[i * stride] = sat16(round_shift(sum, 15)) * (1.f / 32768);
        }
    }

private:
    static int16_t filter(int32_t v, int32_t* s, const int16_t* c) {
        for (int k = 0; k < 3; k++) {
            const int32_t d = v - s[k], x = k < 2 ? mul(d, c[k]) : d + mul(d, c[k]), y = s[k] + x;
            s[k] = v + x;
            v = y;
        }
        return sat16(round_shift(v, 10));
    }

    int khz_ = 0;
    int32_t state_[6] = {};
    int16_t history_[8] = {}, delayed_[8] = {};
};

enum Type : uint8_t { Inactive, Unvoiced, Voiced };
enum class Coding : uint8_t { Independent, WithoutPitchScale, Conditional };

class Channel {
public:
    bool active[3], repeated[3]; // speech, redundant data: for each frame of the packet

    void reset() { *this = Channel{}; }

    int khz() const { return khz_; }
    int length() const { return length_; }

    void configure(int khz, int subframes) {
        if (khz_ != khz) {
            resampler.reset(khz);
            khz_ = khz;
            book_ = khz == 16 ? &kWide : &kNarrow;
            noise_ = Noise{};
            for (int i = 0; i < book_->order; i++) noise_.lsf[i] = int16_t((i + 1) * (INT16_MAX / (book_->order + 1)));
            lost_ = Lost{};
            lost_.lag = subframes * 5 * khz * 128;
            forget();
        }
        subframes_ = subframes;
        subframe_ = 5 * khz;
        length_ = subframes * subframe_;
    }

    // The state for a frame that does not follow the one before
    void forget() {
        std::fill_n(history_, kMaxLength, int16_t(0));
        std::fill_n(filter_, kMaxOrder, 0);
        first_ = true;
        lag_ = 100;
        gain_index_ = 10;
        type_ = Inactive;
    }

    // Reads a frame of redundant data, which repeats one of the packet before.
    void skip(RangeDecoder& rd, Coding coding) { read(rd, true, coding); }

    void decode(RangeDecoder& rd, int index, Coding coding, int16_t* out) {
        read(rd, active[index], coding);
        Parameters p;
        dequantize(coding, p);
        synthesize_frame(p, out);
        remember(p);
        losses_ = 0;
        type_ = frame_.type;
        first_ = false;
        finish(out);
        lag_ = p.lag[subframes_ - 1];
        std::fill_n(noise_.filter, kMaxOrder, 0);
        if (type_ == Inactive) learn_noise(p);
    }

    void conceal(int16_t* out) {
        replace(out);
        losses_++;
        finish(out);
        lag_ = lost_lag();
        add_noise(out);
        gain_index_ = 10;
    }

    Upsampler resampler;

private:
    // Symbols of a frame
    struct Frame {
        Type type;
        int offset, gains[kMaxSubframes], lsf_base, lsf[kMaxOrder], interpolation;
        int lag, contour, periodicity, filter[kMaxSubframes], pitch_scale;
        uint32_t seed;
    };
    struct Parameters {
        int32_t gain[kMaxSubframes];     // Q16
        int16_t filter[2][kMaxOrder];    // Q12, for each half of the frame
        int lag[kMaxSubframes];
        int16_t pitch[kMaxSubframes][5]; // Q14
        int pitch_scale;                 // Q14
    };
    // What a replacement is made of
    struct Lost {
        int32_t lag = 0, gain[2] = {65536, 65536}; // Q8, Q16
        int16_t filter[kMaxOrder] = {};
        int pitch_gain = 0, pitch_scale = 0, noise_scale = 0; // Q14
        int subframes = 2, subframe = 20;
        uint32_t seed = 0;
        int64_t energy = 0;
        bool before = false; // the frame before was replaced
    };
    // Background, heard under longer losses
    struct Noise {
        int16_t lsf[kMaxOrder] = {};
        int32_t gain = 0, excitation[kMaxLength] = {}, filter[kMaxOrder] = {};
        uint32_t seed = 3176576;
    };

    void read(RangeDecoder& rd, bool speech, Coding coding) {
        Frame& f = frame_;
        const int type = speech ? rd.icdf(kTypeActiveIcdf, 8) + 2 : rd.icdf(kTypeInactiveIcdf, 8);
        f.type = Type(type >> 1);
        f.offset = type & 1;
        for (int i = 0; i < subframes_; i++)
            if (i || coding == Coding::Conditional) f.gains[i] = rd.icdf(kGainDeltaIcdf, 8);
            else f.gains[0] = rd.icdf(kGainIcdf[f.type], 8) * 8, f.gains[0] += rd.icdf(kUniform8Icdf, 8);

        const LsfCodebook& b = *book_;
        f.lsf_base = rd.icdf(b.icdf + (f.type == Voiced ? 32 : 0), 8);
        for (int i = 0; i < b.order; i++) {
            int v = rd.icdf(b.residual_icdf + 9 * (select(i) >> 1 & 7), 8);
            if (v == 0) v -= rd.icdf(kLsfExtensionIcdf, 8);
            else if (v == 8) v += rd.icdf(kLsfExtensionIcdf, 8);
            f.lsf[i] = v - 4;
        }
        f.interpolation = subframes_ == 4 ? rd.icdf(kLsfInterpolationIcdf, 8) : 4;

        if (f.type == Voiced) {
            const int delta = coding == Coding::Conditional && read_type_ == Voiced ? rd.icdf(kLagDeltaIcdf, 8) : 0;
            if (delta) {
                f.lag = read_lag_ + delta - 9;
            } else {
                f.lag = rd.icdf(kLagIcdf, 8) * (khz_ / 2);
                f.lag += rd.icdf(khz_ == 16 ? kUniform8Icdf : khz_ == 12 ? kUniform6Icdf : kUniform4Icdf, 8);
            }
            f.lag = int16_t(f.lag);
            read_lag_ = f.lag;
            f.contour = rd.icdf(khz_ == 8 ? subframes_ == 4 ? kContourNarrowIcdf : kContourNarrow10msIcdf
                                          : subframes_ == 4 ? kContourIcdf : kContour10msIcdf, 8);
            f.periodicity = rd.icdf(kPeriodicityIcdf, 8);
            static constexpr const uint8_t* kIcdf[3] = {kPitchFilter0Icdf, kPitchFilter1Icdf, kPitchFilter2Icdf};
            for (int i = 0; i < subframes_; i++) f.filter[i] = rd.icdf(kIcdf[f.periodicity], 8);
            f.pitch_scale = coding == Coding::Independent ? rd.icdf(kPitchScaleIcdf, 8) : 0;
        }
        read_type_ = f.type;
        f.seed = uint32_t(rd.icdf(kUniform4Icdf, 8));
        read_pulses(rd);
    }

    // Section 4.2.7.8
    void read_pulses(RangeDecoder& rd) {
        const Frame& f = frame_;
        const int blocks = (length_ + 15) / 16, rate = rd.icdf(kRateIcdf[f.type == Voiced], 8);
        int count[kMaxLength / 16], low_bits[kMaxLength / 16];
        for (int i = 0; i < blocks; i++) {
            low_bits[i] = 0;
            count[i] = rd.icdf(kPulsesIcdf[rate], 8);
            while (count[i] == 17) count[i] = rd.icdf(kPulsesIcdf[9] + (++low_bits[i] == 10), 8);
        }
        for (int i = 0; i < blocks; i++) split(rd, pulses_ + 16 * i, count[i], 3);
        for (int i = 0; i < blocks; i++)
            for (int k = 0; k < 16 && low_bits[i]; k++)
                for (int j = 0; j < low_bits[i]; j++) pulses_[16 * i + k] = pulses_[16 * i + k] * 2 + rd.icdf(kLsbIcdf, 8);
        for (int i = 0; i < blocks; i++) {
            if (!count[i] && !low_bits[i]) continue;
            const uint8_t icdf[2] = {kSignIcdf[7 * (2 * f.type + f.offset) + std::min(count[i], 6)], 0};
            for (int k = 0; k < 16; k++)
                if (pulses_[16 * i + k] && !rd.icdf(icdf, 8)) pulses_[16 * i + k] *= -1;
        }
    }
    // Spreads pulses over 2 << level samples, halves first.
    static void split(RangeDecoder& rd, int32_t* out, int count, int level) {
        if (level < 0) {
            *out = count;
            return;
        }
        const int left = count ? rd.icdf(kShellIcdf[level] + kShellOffset[count], 8) : 0;
        split(rd, out, left, level - 1);
        split(rd, out + (1 << level), count - left, level - 1);
    }

    // Bit 0: which prediction, from bit 1 on: which distribution of the residual
    int select(int i) const { return book_->select[(frame_.lsf_base * book_->order + i) / 2] >> (i & 1 ? 4 : 0); }

    void dequantize(Coding coding, Parameters& p) {
        const Frame& f = frame_;
        for (int i = 0; i < subframes_; i++) { // section 4.2.7.4
            if (!i && coding != Coding::Conditional) {
                gain_index_ = std::max(f.gains[0], gain_index_ - 16);
            } else {
                const int delta = f.gains[i] - 4, large = 8 + gain_index_;
                gain_index_ += delta > large ? 2 * delta - large : delta;
            }
            gain_index_ = std::clamp(gain_index_, 0, 63);
            p.gain[i] = power_of_2(std::min(mul(0x1d1c71, gain_index_) + 2090, 3967));
        }

        const int order = book_->order;
        int16_t lsf[kMaxOrder];
        read_lsf(lsf);
        lsf_to_filter(lsf, order, p.filter[1]);
        interpolated_ = f.interpolation < 4 && !first_;
        if (interpolated_) {
            int16_t between[kMaxOrder] = {};
            for (int i = 0; i < order; i++) between[i] = int16_t(lsf_[i] + ((f.interpolation * (lsf[i] - lsf_[i])) >> 2));
            lsf_to_filter(between, order, p.filter[0]);
        } else {
            std::copy_n(p.filter[1], order, p.filter[0]);
        }
        std::copy_n(lsf, order, lsf_);
        if (losses_)
            for (auto& a : p.filter) expand_bandwidth(a, order, 63570);

        std::memset(p.pitch, 0, sizeof p.pitch);
        std::fill_n(p.lag, kMaxSubframes, 0);
        p.pitch_scale = 0;
        if (f.type != Voiced) return;
        static constexpr const int8_t* kFilter[3] = {kPitchFilter0[0], kPitchFilter1[0], kPitchFilter2[0]};
        for (int i = 0; i < subframes_; i++) { // section 4.2.7.6
            const int contour = khz_ == 8 ? subframes_ == 4 ? kContourNarrow[i][f.contour] : kContourNarrow10ms[i][f.contour]
                                          : subframes_ == 4 ? kContour[i][f.contour] : kContour10ms[i][f.contour];
            p.lag[i] = std::clamp(2 * khz_ + f.lag + contour, 2 * khz_, 18 * khz_);
            for (int k = 0; k < 5; k++) p.pitch[i][k] = int16_t(kFilter[f.periodicity][5 * f.filter[i] + k] * 128);
        }
        p.pitch_scale = kPitchScale[f.pitch_scale];
    }

    void read_lsf(int16_t* lsf) const {
        const LsfCodebook& b = *book_;
        const int order = b.order;
        int residual[kMaxOrder], base[kMaxOrder + 2];
        for (int i = order - 1, v = 0; i >= 0; i--) {
            const int predicted = v ? (v * b.prediction[i + (select(i) & 1) * (order - 1)]) >> 8 : 0;
            v = frame_.lsf[i] * 1024;
            v += v > 0 ? -102 : v < 0 ? 102 : 0;
            residual[i] = v = predicted + mul(v, b.step);
        }
        base[0] = 0;
        for (int i = 0; i < order; i++) base[i + 1] = b.base[frame_.lsf_base * order + i] * 128;
        base[order + 1] = 32768;
        for (int i = 0; i < order; i++) {
            const int weight = std::min((1 << 17) / std::max(base[i + 1] - base[i], 1) +
                                        (1 << 17) / std::max(base[i + 2] - base[i + 1], 1), 32767);
            lsf[i] = int16_t(std::clamp(base[i + 1] + residual[i] * 16384 / square_root(weight << 16), 0, 32767));
        }
        spread_lsf(lsf);
    }

    // Section 4.2.7.5.4: keeps the minimum distances.
    void spread_lsf(int16_t* lsf) const {
        const int order = book_->order;
        const int16_t* distance = book_->distance;
        for (int loop = 0; loop < 20; loop++) {
            int at = 0, least = lsf[0] - distance[0];
            for (int i = 1; i <= order; i++) {
                const int d = (i < order ? lsf[i] : 32768) - lsf[i - 1] - distance[i];
                if (d < least) least = d, at = i;
            }
            if (least >= 0) return;
            if (at == 0) {
                lsf[0] = distance[0];
            } else if (at == order) {
                lsf[order - 1] = int16_t(32768 - distance[order]);
            } else {
                const int half = distance[at] >> 1;
                int low = half, high = 32768 - half;
                for (int k = 0; k < at; k++) low += distance[k];
                for (int k = order; k > at; k--) high -= distance[k];
                const int sum = lsf[at - 1] + lsf[at], center = std::clamp((sum >> 1) + (sum & 1), low, high);
                lsf[at - 1] = int16_t(center - half);
                lsf[at] = int16_t(lsf[at - 1] + distance[at]);
            }
        }
        std::sort(lsf, lsf + order);
        lsf[0] = std::max(lsf[0], distance[0]);
        for (int i = 1; i < order; i++) lsf[i] = std::max(lsf[i], sat16(lsf[i - 1] + distance[i]));
        lsf[order - 1] = int16_t(std::min<int>(lsf[order - 1], 32768 - distance[order]));
        for (int i = order - 2; i >= 0; i--) lsf[i] = int16_t(std::min<int>(lsf[i], lsf[i + 1] - distance[i + 1]));
    }

    // Section 4.2.7.9: excitation, pitch and short term prediction
    void synthesize_frame(Parameters& p, int16_t* out) {
        const Frame& f = frame_;
        const int order = book_->order, memory = 20 * khz_;
        uint32_t seed = f.seed;
        for (int i = 0; i < length_; i++) {
            seed = next_random(seed);
            const int32_t v = pulses_[i];
            const int32_t e = add(add(shl(v, 14), v > 0 ? -1280 : v < 0 ? 1280 : 0), kQuantOffset[f.type == Voiced][f.offset] * 16);
            excitation_[i] = seed >> 31 ? -e : e;
            seed += uint32_t(v);
        }

        int32_t past[2 * kMaxLength]; // scaled residual, Q15
        int32_t state[kMaxOrder + kMaxSubframe], sum[kMaxSubframe];
        std::copy_n(filter_, kMaxOrder, state);
        for (int k = 0; k < subframes_; k++) {
            const int start = k * subframe_, now = memory + start;
            const int16_t* a = p.filter[k >> 1];
            int32_t adjust = 1 << 16;
            if (p.gain[k] != gain_) {
                adjust = divide(gain_, p.gain[k], 16);
                for (int i = 0; i < kMaxOrder; i++) state[i] = mul(adjust, state[i]);
            }
            gain_ = p.gain[k];

            // After a loss the pitch fades out.
            bool voiced = f.type == Voiced;
            if (losses_ && type_ == Voiced && !voiced && k < 2) {
                p.pitch[k][2] = 4096;
                p.lag[k] = lag_;
                voiced = true;
            }
            const int32_t* input = excitation_ + start;
            if (voiced) {
                const int lag = p.lag[k];
                if (k == 0 || (k == 2 && interpolated_)) {
                    const int from = memory - lag - order - 2;
                    if (k) std::copy_n(out, start, history_ + memory);
                    int16_t rest[kMaxLength];
                    residual(history_ + start + from, rest + from, memory - from, a, order);
                    int32_t scale = inverse(gain_, 47);
                    if (!k) scale = shl(mul(scale, p.pitch_scale), 2);
                    for (int i = 1; i <= lag + 2; i++) past[now - i] = mul(scale, rest[memory - i]);
                } else if (adjust != 1 << 16) {
                    for (int i = 1; i <= lag + 2; i++) past[now - i] = mul(adjust, past[now - i]);
                }
                for (int i = 0; i < subframe_; i++) {
                    int32_t v = 2;
                    for (int j = 0; j < 5; j++) v = add(v, mul(past[now + i - lag + 2 - j], p.pitch[k][j]));
                    sum[i] = add(input[i], shl(v, 1));
                    past[now + i] = shl(sum[i], 1);
                }
                input = sum;
            }
            synthesize(input, state + kMaxOrder, subframe_, a, order);
            for (int i = 0; i < subframe_; i++) out[start + i] = sat16(round_shift(mul(state[kMaxOrder + i], gain_ >> 6), 8));
            std::copy_n(state + subframe_, kMaxOrder, state);
        }
        std::copy_n(state, kMaxOrder, filter_);
    }

    // Keeps the output for the pitch prediction, and hides the step after a loss.
    void finish(int16_t* out) {
        const int keep = 20 * khz_ - length_;
        std::memmove(history_, history_ + length_, size_t(keep) * sizeof(int16_t));
        std::copy_n(out, length_, history_ + keep);

        if (!losses_ && !lost_.before) return;
        int64_t energy = 0;
        for (int i = 0; i < length_; i++) energy += out[i] * out[i];
        lost_.before = losses_;
        if (losses_) {
            lost_.energy = energy;
        } else if (energy > lost_.energy) {
            float gain = std::sqrt(float(lost_.energy) / float(energy));
            const float step = (1 - gain) * 4 / float(length_);
            for (int i = 0; i < length_ && gain < 1; i++, gain += step) out[i] = int16_t(gain * out[i]);
        }
    }

    // Section 4.4 leaves the replacement of lost frames to the decoder: the pitch goes on, with noise, and fades out.
    void remember(const Parameters& p) {
        Lost& l = lost_;
        l.pitch_gain = 0;
        l.lag = 18 * khz_ * 256;
        if (frame_.type == Voiced) {
            for (int k = subframes_ - 1; k >= 0 && (subframes_ - 1 - k) * subframe_ < p.lag[subframes_ - 1]; k--) {
                int gain = 0;
                for (const int c : p.pitch[k]) gain += c;
                if (gain > l.pitch_gain) l.pitch_gain = gain, l.lag = p.lag[k] * 256;
            }
            if (l.pitch_gain) l.pitch_gain = std::clamp(l.pitch_gain, 11469, 15565);
        }
        std::copy_n(p.filter[1], kMaxOrder, l.filter);
        l.pitch_scale = p.pitch_scale;
        std::copy_n(p.gain + subframes_ - 2, 2, l.gain);
        l.subframes = subframes_;
        l.subframe = subframe_;
    }
    int lost_lag() const { return round_shift(lost_.lag, 8); }

    void replace(int16_t* out) {
        Lost& l = lost_;
        const int order = book_->order, memory = 20 * khz_;
        const bool voiced = type_ == Voiced, again = losses_ > 0;
        if (first_) std::fill_n(l.filter, kMaxOrder, int16_t(0));

        // Noise out of the quieter one of the last two subframes
        int64_t energy[2] = {};
        for (int k = 0; k < 2; k++)
            for (int i = 0; i < l.subframe; i++) {
                const int64_t v = sat16(mul(excitation_[(l.subframes - 2 + k) * l.subframe + i], l.gain[k] >> 6) >> 8);
                energy[k] += v * v;
            }
        const int32_t* noise = excitation_ + std::max(0, (l.subframes - (energy[0] < energy[1])) * l.subframe - 128);

        const int fade = again ? 31130 : 32440;
        int noise_fade = voiced ? again ? 26214 : 31130 : again ? 29491 : 32440;
        expand_bandwidth(l.filter, order, 64881);
        if (!again) {
            l.noise_scale = 1 << 14;
            if (voiced) {
                l.noise_scale = (std::max(3277, l.noise_scale - l.pitch_gain) * l.pitch_scale) >> 14;
            } else {
                const int32_t gain = std::clamp(inverse_gain(l.filter, order), 1 << 22, 1 << 27) * 8;
                noise_fade = mul(gain, noise_fade) >> 14;
            }
        }

        int lag = lost_lag();
        int16_t rest[kMaxLength];
        int32_t past[2 * kMaxLength]; // Q14
        const int from = memory - lag - order - 2;
        residual(history_ + from, rest + from, memory - from, l.filter, order);
        const int32_t scale = std::min(inverse(l.gain[1], 46), INT32_MAX >> 1);
        for (int i = from + order; i < memory; i++) past[i] = mul(scale, rest[i]);
        for (int k = 0, now = memory; k < subframes_; k++) {
            for (int i = 0; i < subframe_; i++, now++) {
                l.seed = next_random(l.seed);
                const int32_t v = add(2 + mul(past[now - lag], l.pitch_gain), mul(noise[l.seed >> 25], l.noise_scale));
                past[now] = shl(v, 2);
            }
            l.pitch_gain = (fade * l.pitch_gain) >> 15;
            l.noise_scale = (l.noise_scale * noise_fade) >> 15;
            l.lag = std::min(l.lag + mul(l.lag, 655), 18 * khz_ * 256);
            lag = lost_lag();
        }
        int32_t state[kMaxOrder + kMaxLength];
        std::copy_n(filter_, kMaxOrder, state);
        synthesize(past + memory, state + kMaxOrder, length_, l.filter, order);
        for (int i = 0; i < length_; i++) out[i] = sat16(round_shift(mul(state[kMaxOrder + i], l.gain[1] >> 6), 8));
        std::copy_n(state + length_, kMaxOrder, filter_);
    }

    void learn_noise(const Parameters& p) {
        Noise& n = noise_;
        for (int i = 0; i < book_->order; i++) n.lsf[i] = int16_t(n.lsf[i] + mul(lsf_[i] - n.lsf[i], 16348));
        const int loudest = int(std::max_element(p.gain, p.gain + subframes_) - p.gain);
        std::memmove(n.excitation + subframe_, n.excitation, size_t(length_ - subframe_) * sizeof(int32_t));
        std::copy_n(excitation_ + loudest * subframe_, subframe_, n.excitation);
        for (int i = 0; i < subframes_; i++) n.gain += mul(p.gain[i] - n.gain, 4634);
    }
    void add_noise(int16_t* out) {
        Noise& n = noise_;
        uint32_t mask = 255;
        while (int(mask) > length_) mask >>= 1;
        int32_t in[kMaxLength], state[kMaxOrder + kMaxLength]; // Q10
        for (int i = 0; i < length_; i++) {
            n.seed = next_random(n.seed);
            in[i] = sat16(mul(n.excitation[n.seed >> 24 & mask], n.gain >> 4));
        }
        int16_t a[kMaxOrder];
        lsf_to_filter(n.lsf, book_->order, a);
        std::copy_n(n.filter, kMaxOrder, state);
        synthesize(in, state + kMaxOrder, length_, a, book_->order);
        for (int i = 0; i < length_; i++) out[i] = sat16(out[i] + round_shift(state[kMaxOrder + i], 10));
        std::copy_n(state + length_, kMaxOrder, n.filter);
    }

    int khz_ = 0, subframes_ = 0, subframe_ = 0, length_ = 0;
    const LsfCodebook* book_ = &kNarrow;
    Frame frame_ = {};
    Type read_type_ = Inactive; // of the last frame that was read, for the coding of the pitch
    int read_lag_ = 0;
    int32_t pulses_[kMaxLength] = {}, excitation_[kMaxLength] = {}; // Q0, Q14
    int16_t history_[kMaxLength + 2 * kMaxSubframe] = {};
    int32_t filter_[kMaxOrder] = {}, gain_ = 65536;
    int16_t lsf_[kMaxOrder] = {};
    int gain_index_ = 0, lag_ = 0, losses_ = 0;
    Type type_ = Inactive;
    bool first_ = true, interpolated_ = false;
    Lost lost_;
    Noise noise_;
};

class SilkDecoder {
public:
    explicit SilkDecoder(int channels) : channels_(channels) { reset(); }

    void reset() {
        for (Channel& c : channel_) c.reset();
        stereo_ = Stereo{};
        coded_ = 0;
        mid_only_ = false;
    }

    // Adds ms (10, 20, 40, 60) of sound to out, 48 kHz, interleaved; coded: channels of the stream.
    void decode(RangeDecoder& rd, int khz, int coded, int ms, float* out) {
        khz_ = khz;
        const int before = coded_;
        const bool narrowed = coded == 1 && before == 2 && channel_[0].khz() == khz;
        begin(coded, ms);
        const int frames = std::max(1, ms / 20);

        for (int c = 0; c < coded; c++) {
            for (int i = 0; i < frames; i++) channel_[c].active[i] = rd.bit_logp(1);
            channel_[c].repeated[0] = rd.bit_logp(1);
        }
        for (int c = 0; c < coded; c++) {
            bool* r = channel_[c].repeated;
            const int flags = !r[0] ? 0 : frames == 1 ? 1 : rd.icdf(frames == 2 ? kLbrr2Icdf : kLbrr3Icdf, 8) + 1;
            for (int i = 0; i < 3; i++) r[i] = flags >> i & 1;
        }
        for (int i = 0; i < frames; i++)
            for (int c = 0; c < coded; c++) {
                if (!channel_[c].repeated[i]) continue;
                int weights[2];
                if (coded == 2 && !c) read_weights(rd, weights, channel_[1].repeated[i]);
                channel_[c].skip(rd, i && channel_[c].repeated[i - 1] ? Coding::Conditional : Coding::Independent);
            }

        for (int i = 0; i < frames; i++) {
            int weights[2] = {};
            const bool mid_only = coded == 2 && read_weights(rd, weights, channel_[1].active[i]);
            if (coded == 2 && !mid_only && mid_only_) channel_[1].forget();
            channel_[0].decode(rd, i, i ? Coding::Conditional : Coding::Independent, frame_[0] + 2);
            if (coded == 2 && !mid_only)
                channel_[1].decode(rd, i, !i ? Coding::Independent : mid_only_ ? Coding::WithoutPitchScale : Coding::Conditional,
                                   frame_[1] + 2);
            else std::fill_n(frame_[1] + 2, kMaxLength, int16_t(0));
            mid_only_ = mid_only;
            output(weights, narrowed && !i, out);
        }
    }

    // The same for a packet that did not arrive, with the configuration of the last one; 10 or 20 ms
    void conceal(int ms, float* out) {
        begin(std::max(coded_, 1), ms);
        channel_[0].conceal(frame_[0] + 2);
        if (coded_ == 2 && !mid_only_) channel_[1].conceal(frame_[1] + 2);
        else std::fill_n(frame_[1] + 2, kMaxLength, int16_t(0));
        output(stereo_.weights, false, out);
    }

private:
    struct Stereo {
        int weights[2] = {};                // Q13
        int16_t mid[2] = {}, side[2] = {};  // last samples
    };

    void begin(int coded, int ms) {
        if (coded > coded_) channel_[1].reset();
        for (int c = 0; c < coded; c++) channel_[c].configure(khz_, ms == 10 ? 2 : 4);
        if (coded == 2 && coded_ == 1) {
            std::fill_n(stereo_.weights, 2, 0);
            std::fill_n(stereo_.side, 2, int16_t(0));
            channel_[1].resampler = channel_[0].resampler;
        }
        coded_ = coded;
    }

    // Section 4.2.7.1 and, if the side channel is not active, 4.2.7.2: returns whether only the middle is coded.
    static bool read_weights(RangeDecoder& rd, int* weights, bool side) {
        const int both = rd.icdf(kStereoJointIcdf, 8), high[2] = {both / 5, both % 5};
        for (int i = 0; i < 2; i++) {
            const int at = high[i] * 3 + rd.icdf(kUniform3Icdf, 8), low = kStereoWeights[at];
            const int step = mul(kStereoWeights[at + 1] - low, 6554);
            weights[i] = low + step * (2 * rd.icdf(kUniform5Icdf, 8) + 1);
        }
        weights[0] -= weights[1];
        return !side && rd.icdf(kMidOnlyIcdf, 8);
    }

    // Section 4.2.8: one frame of middle and side to the channels of the output
    void output(const int* weights, bool narrowed, float*& out) {
        const int n = channel_[0].length(), ms = n / khz_;
        int16_t *m = frame_[0], *s = frame_[1];
        std::copy_n(stereo_.mid, 2, m);
        std::copy_n(m + n, 2, stereo_.mid);
        if (channels_ == 2 && coded_ == 2) {
            std::copy_n(stereo_.side, 2, s);
            std::copy_n(s + n, 2, stereo_.side);
            const int fade = 8 * khz_;
            int w[2] = {stereo_.weights[0], stereo_.weights[1]}, step[2];
            for (int k = 0; k < 2; k++) step[k] = round_shift(int16_t(weights[k] - w[k]) * (65536 / fade), 16);
            for (int i = 0; i < n; i++) {
                for (int k = 0; k < 2; k++) w[k] = i < fade ? w[k] + step[k] : weights[k];
                int32_t v = add(s[i + 1] * 256, mul((m[i] + 2 * m[i + 1] + m[i + 2]) * 512, int16_t(w[0])));
                v = add(v, mul(m[i + 1] * 2048, int16_t(w[1])));
                s[i + 1] = sat16(round_shift(v, 8));
            }
            std::copy_n(weights, 2, stereo_.weights);
            for (int i = 1; i <= n; i++) {
                const int mid = m[i], side = s[i];
                m[i] = sat16(mid + side);
                s[i] = sat16(mid - side);
            }
        }
        channel_[0].resampler.run(m + 1, n, out, channels_);
        if (channels_ == 2) {
            if (coded_ == 2 || narrowed) channel_[1].resampler.run((coded_ == 2 ? s : m) + 1, n, out + 1, 2);
            else for (int i = 0; i < ms * 48; i++) out[2 * i + 1] = out[2 * i];
        }
        out += ms * 48 * channels_;
    }

    int channels_, khz_ = 16, coded_ = 0;
    Channel channel_[2];
    Stereo stereo_;
    bool mid_only_ = false;
    int16_t frame_[2][2 + kMaxLength];
};

} // namespace media::opus::silk
