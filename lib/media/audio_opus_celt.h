// Opus CELT layer: decoding of one frame and concealment of lost ones (RFC 6716, sections 4.3 and 4.4)
// Copyright (C) 2027 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "media/audio_opus_bands.h"
#include "media/audio_opus_mdct.h"
#include "media/audio_opus_range.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <vector>

namespace media::opus::celt {

class CeltDecoder {
public:
    explicit CeltDecoder(int channels) : channels_(channels), window_(size_t(kOverlap)) {
        for (int i = 0; i < kOverlap; i++) {
            const double s = std::sin(.5 * kPi * (i + .5) / kOverlap);
            window_[size_t(i)] = float(std::sin(.5 * kPi * s * s));
        }
        for (int lm = 0; lm <= kMaxLm; lm++) mdct_.emplace_back(lm);
        reset();
    }

    void reset() {
        for (Channel& c : state_) {
            c = Channel{};
            std::fill_n(c.last1, kBands, -28.f);
            std::fill_n(c.last2, kBands, -28.f);
        }
        filter_ = old_filter_ = Filter{};
        seed_ = 0;
        losses_ = 0;
        repeats_ = false;
    }

    const float* window() const { return window_.data(); }
    uint32_t final_range() const { return seed_; }

    // A frame of kShortSize << lm samples with the bands from start to end; coded: channels of the stream.
    // out: interleaved, as many channels as the decoder has
    void decode(RangeDecoder& rd, int lm, int coded, int start, int end, float* out) {
        const int n = kShortSize << lm;
        const int bits = rd.bits();
        if (coded == 1)
            for (int b = 0; b < kBands; b++) state_[0].energy[b] = std::max(state_[0].energy[b], state_[1].energy[b]);

        int tell = rd.tell();
        const bool silence = tell >= bits || (tell == 1 && rd.bit_logp(15));
        if (silence) rd.skip_rest(), tell = bits;

        Filter filter;
        if (start == 0 && tell + 16 <= bits) {
            if (rd.bit_logp(1)) {
                const unsigned octave = rd.uint(6);
                filter.period = (16 << octave) + int(rd.raw(4 + octave)) - 1;
                filter.gain = .09375f * float(rd.raw(3) + 1);
                if (rd.tell() + 2 <= bits) filter.taps = rd.icdf(kTapsetIcdf, 2);
            }
            tell = rd.tell();
        }
        bool transient = false;
        if (lm > 0 && tell + 3 <= bits) {
            transient = rd.bit_logp(3);
            tell = rd.tell();
        }
        const bool intra = tell + 3 <= bits && rd.bit_logp(3);
        coarse_energy(rd, start, end, lm, coded, intra);

        int tf[kBands];
        resolution(rd, start, end, lm, transient, tf);
        const int spread = rd.tell() + 4 <= bits ? rd.icdf(kSpreadIcdf, 5) : int(kSpreadNormal);

        Allocation a;
        boosts(rd, a, start, end, lm, coded);
        int left = (bits << 3) - rd.tell_frac() - 1;
        const int reserve = transient && lm >= 2 && left >= (lm + 2) << 3 ? 8 : 0;
        allocate(rd, a, start, end, lm, coded, trim_, left - reserve);

        for (int b = start; b < end; b++)
            if (a.fine[b] > 0)
                for (int c = 0; c < coded; c++)
                    state_[c].energy[b] += (float(rd.raw(unsigned(a.fine[b]))) + .5f) / float(1 << a.fine[b]) - .5f;

        float* const x[2] = {shape_[0], shape_[1]};
        uint8_t masks[2][kBands] = {};
        bands_.decode(rd, {start, end, lm, transient, spread, tf, (bits << 3) - reserve, channels_ == 1}, a, coded, x, masks, seed_);
        const bool fill = reserve && rd.raw(1);

        // What is left refines the energy.
        left = bits - rd.tell();
        for (int late = 0; late < 2; late++)
            for (int b = start; b < end && left >= coded; b++) {
                if (a.fine[b] >= 8 || a.late[b] != bool(late)) continue;
                for (int c = 0; c < coded; c++, left--)
                    state_[c].energy[b] += (rd.raw(1) ? .5f : -.5f) / float(2 << a.fine[b]);
            }

        if (fill) {
            float energy[2][kBands], last1[2][kBands], last2[2][kBands];
            for (int c = 0; c < 2; c++) {
                std::copy_n(state_[c].energy, kBands, energy[c]);
                std::copy_n(state_[c].last1, kBands, last1[c]);
                std::copy_n(state_[c].last2, kBands, last2[c]);
            }
            anti_collapse(x, masks, lm, coded, start, end, energy, last1, last2, a.shape, seed_);
        }
        if (silence)
            for (int c = 0; c < coded; c++) std::fill_n(state_[c].energy, kBands, -28.f);

        for (int c = 0; c < coded; c++) denormalize(c, lm, start, end, silence ? nullptr : state_[c].energy);
        for (int c = coded; c < channels_; c++) std::copy_n(shape_[0], n, shape_[c]);
        if (coded > channels_)
            for (int i = 0; i < n; i++) shape_[0][i] = .5f * (shape_[0][i] + shape_[1][i]);
        for (int c = 0; c < channels_; c++) {
            synthesize(c, lm, transient);
            float* y = state_[c].signal + kHistory;
            comb(y, kShortSize, old_filter_, filter_);
            if (lm) comb(y + kShortSize, n - kShortSize, filter_, filter);
        }
        old_filter_ = lm ? filter : filter_;
        filter_ = filter;

        if (coded == 1) std::copy_n(state_[0].energy, kBands, state_[1].energy);
        for (Channel& c : state_) {
            for (int b = 0; b < kBands; b++) {
                if (transient) {
                    c.last1[b] = std::min(c.last1[b], c.energy[b]);
                } else {
                    c.last2[b] = c.last1[b];
                    c.last1[b] = c.energy[b];
                    c.background[b] = std::min(c.background[b] + float(1 << lm) * .001f, c.energy[b]);
                }
                if (b < start || b >= end) c.energy[b] = 0, c.last1[b] = c.last2[b] = -28.f;
            }
        }
        seed_ = rd.range();
        losses_ = 0;
        repeats_ = false;
        output(n, out);
    }

    // A frame that did not arrive
    void conceal(int lm, int start, int end, float* out) {
        const int n = kShortSize << lm;
        if (losses_ >= 5 || start != 0) {
            conceal_noise(lm, start, end);
        } else {
            for (int c = 0; c < channels_; c++) conceal_pitch(c, n);
            repeats_ = true;
        }
        losses_++;
        output(n, out);
    }

private:
    static constexpr int kHistory = 2048, kOrder = 24, kPeriodMax = 1024;
    struct Filter {
        int period = 0, taps = 0;
        float gain = 0;
    };
    struct Channel {
        float energy[kBands] = {}, last1[kBands] = {}, last2[kBands] = {}, background[kBands] = {};
        float signal[kHistory + kMaxFrame + kOverlap] = {}; // what was put out, the frame, the start of the next
        float lpc[kOrder] = {};
        float emphasis = 0;
    };

    // Section 4.3.2.1
    void coarse_energy(RangeDecoder& rd, int start, int end, int lm, int coded, bool intra) {
        const uint8_t* model = kEnergyModel[lm][intra];
        const float from_frame = intra ? 0 : kPredFrame[lm], from_band = intra ? kPredBandIntra : kPredBand[lm];
        float below[2] = {};
        for (int b = start; b < end; b++)
            for (int c = 0; c < coded; c++) {
                const int left = rd.bits() - rd.tell();
                int q = -1;
                if (left >= 15) {
                    q = laplace(rd, unsigned(model[2 * b]) << 7, model[2 * b + 1] << 6);
                } else if (left >= 2) {
                    q = rd.icdf(kSmallEnergyIcdf, 2);
                    q = q >> 1 ^ -(q & 1);
                } else if (left >= 1) {
                    q = -int(rd.bit_logp(1));
                }
                float& e = state_[c].energy[b];
                e = from_frame * std::max(-9.f, e) + below[c] + float(q);
                below[c] += float(q) - from_band * float(q);
            }
    }
    static int laplace(RangeDecoder& rd, unsigned size, int decay) {
        const unsigned v = rd.decode_bin(15);
        unsigned low = 0;
        int q = 0;
        if (v >= size) {
            q = 1;
            low = size;
            size = ((32768 - 32 - size) * unsigned(16384 - decay) >> 15) + 1;
            for (; size > 1 && v >= low + 2 * size; q++) {
                size *= 2;
                low += size;
                size = ((size - 2) * unsigned(decay) >> 15) + 1;
            }
            if (size <= 1) {
                const int more = int(v - low) >> 1;
                q += more;
                low += 2 * unsigned(more);
            }
            if (v < low + size) q = -q;
            else low += size;
        }
        rd.update(low, std::min(low + size, 32768u), 32768);
        return q;
    }

    // Section 4.3.1
    static void resolution(RangeDecoder& rd, int start, int end, int lm, bool transient, int* tf) {
        int logp = transient ? 2 : 4;
        const bool reserve = lm > 0 && rd.tell() + logp + 1 <= rd.bits();
        const int budget = rd.bits() - reserve;
        bool changed = false, any = false;
        for (int b = start; b < end; b++) {
            if (rd.tell() + logp <= budget) {
                changed ^= rd.bit_logp(unsigned(logp));
                any |= changed;
            }
            tf[b] = changed;
            logp = transient ? 4 : 5;
        }
        const auto& table = kTfChange[lm][transient];
        const bool select = reserve && table[0][any] != table[1][any] && rd.bit_logp(1);
        for (int b = start; b < end; b++) tf[b] = table[select][tf[b]];
    }

    // The boosts of single bands and the tilt of the allocation
    void boosts(RangeDecoder& rd, Allocation& a, int start, int end, int lm, int coded) {
        int logp = 6, bits = rd.bits() << 3, tell = rd.tell_frac();
        for (int b = start; b < end; b++) {
            const int n = coded * width(b) << lm, quantum = std::min(n << 3, std::max(6 << 3, n));
            a.cap[b] = (kCaps[lm][coded - 1][b] + 64) * n >> 2;
            a.boost[b] = 0;
            for (int p = logp; tell + (p << 3) < bits && a.boost[b] < a.cap[b]; p = 1) {
                const bool more = rd.bit_logp(unsigned(p));
                tell = rd.tell_frac();
                if (!more) break;
                a.boost[b] += quantum;
                bits -= quantum;
            }
            if (a.boost[b]) logp = std::max(2, logp - 1);
        }
        trim_ = tell + (6 << 3) <= bits ? rd.icdf(kTrimIcdf, 7) : 5;
    }

    void denormalize(int c, int lm, int start, int end, const float* energy) {
        float* x = shape_[c];
        std::fill_n(x, kEdges[start] << lm, 0.f);
        for (int b = start; b < end; b++) {
            const float g = energy ? std::exp2(std::min(32.f, energy[b] + kMeanEnergy[b])) : 0.f;
            for (int i = kEdges[b] << lm; i < kEdges[b + 1] << lm; i++) x[i] *= g;
        }
        std::fill(x + (kEdges[end] << lm), x + (kShortSize << lm), 0.f);
    }

    void synthesize(int c, int lm, bool transient) {
        float* y = state_[c].signal + kHistory;
        const int blocks = transient ? 1 << lm : 1;
        Mdct& m = mdct_[size_t(transient ? 0 : lm)];
        for (int i = 0; i < blocks; i++) m.inverse(shape_[c] + i, blocks, y + i * kShortSize, window_.data());
    }

    // The pitch filter goes over from one setting to another.
    void comb(float* y, int n, const Filter& from, const Filter& to) const {
        if (from.gain == 0 && to.gain == 0) return;
        const int t0 = std::max(from.period, kMinPitch), t1 = std::max(to.period, kMinPitch);
        const float *k0 = kTaps[from.taps], *k1 = kTaps[to.taps];
        const float a0 = from.gain * k0[0], a1 = from.gain * k0[1], a2 = from.gain * k0[2];
        const float b0 = to.gain * k1[0], b1 = to.gain * k1[1], b2 = to.gain * k1[2];
        int i = 0;
        if (from.period != to.period || from.gain != to.gain || from.taps != to.taps) {
            for (; i < std::min(n, kOverlap); i++) {
                const float f = window_[size_t(i)] * window_[size_t(i)], g = 1 - f;
                const float *p = y + i - t0, *q = y + i - t1;
                y[i] += g * a0 * p[0] + g * a1 * (p[1] + p[-1]) + g * a2 * (p[2] + p[-2]) +
                        f * b0 * q[0] + f * b1 * (q[1] + q[-1]) + f * b2 * (q[2] + q[-2]);
            }
        }
        if (to.gain == 0) return;
        for (; i < n; i++) {
            const float* q = y + i - t1;
            y[i] += b0 * q[0] + b1 * (q[1] + q[-1]) + b2 * (q[2] + q[-2]);
        }
    }

    // Undoes the pre-emphasis and moves on.
    void output(int n, float* out) {
        for (int c = 0; c < channels_; c++) {
            Channel& s = state_[c];
            float m = s.emphasis;
            for (int i = 0; i < n; i++) {
                const float v = s.signal[kHistory + i] + m;
                out[i * channels_ + c] = v * (1 / 32768.f);
                m = kPreemphasis * v;
            }
            s.emphasis = std::abs(m) < 1e-15f ? 0 : m;
            std::memmove(s.signal, s.signal + n, size_t(kHistory + kOverlap) * sizeof(float));
        }
    }

    // Noise with the energy of the background
    void conceal_noise(int lm, int start, int end) {
        const float decay = losses_ == 0 ? 1.5f : .5f;
        for (int c = 0; c < channels_; c++) {
            Channel& s = state_[c];
            if (losses_ < 5)
                for (int b = start; b < end; b++) s.energy[b] -= decay;
            for (int b = start; b < end; b++) {
                float* x = shape_[c] + (kEdges[b] << lm);
                for (int i = 0; i < width(b) << lm; i++) x[i] = float(int32_t(seed_ = next_random(seed_)) >> 20);
                normalize(x, width(b) << lm, 1.f);
            }
            denormalize(c, lm, start, end, losses_ < 5 ? s.energy : s.background);
            synthesize(c, lm, false);
        }
    }

    // The period of the signal in the history, searched at a quarter of the rate first and then refined
    int find_pitch() const {
        constexpr int kMin = 100, kMax = 720, n = kHistory - kMax;
        std::vector<float> mix(size_t(kHistory), 0.f), slow(size_t(kHistory / 4));
        for (int c = 0; c < channels_; c++)
            for (int i = 0; i < kHistory; i++) mix[size_t(i)] += state_[c].signal[i];
        for (int i = 0; i < kHistory / 4; i++)
            for (int j = 0; j < 4; j++) slow[size_t(i)] += mix[size_t(4 * i + j)];
        auto search = [](const float* x, int size, int lo, int hi, int length) {
            int best = lo;
            float top = -1;
            for (int t = lo; t <= hi; t++) {
                float cross = 0, energy = 1;
                for (int i = size - length; i < size; i++) cross += x[i] * x[i - t], energy += x[i - t] * x[i - t];
                const float score = cross > 0 ? cross * cross / energy : 0;
                if (score > top) top = score, best = t;
            }
            return best;
        };
        const int t = 4 * search(slow.data(), kHistory / 4, kMin / 4, kMax / 4, n / 4);
        return search(mix.data(), kHistory, std::max(kMin, t - 4), std::min(kMax, t + 4), n);
    }

    // Repeats the last period of the excitation through the spectral envelope.
    void conceal_pitch(int channel, int n) {
        Channel& s = state_[channel];
        if (!repeats_ && channel == 0) pitch_ = find_pitch();
        const float fade = repeats_ ? .8f : 1.f;
        const int length = n + kOverlap;
        const float* past = s.signal + kHistory - kPeriodMax;

        if (!repeats_) envelope(past, s.lpc);
        std::vector<float> excitation(size_t(kPeriodMax), 0.f), e(size_t(length), 0.f);
        for (int i = 0; i < kPeriodMax; i++) {
            float v = past[i];
            for (int k = 0; k < kOrder; k++) v += s.lpc[k] * past[i - 1 - k];
            excitation[size_t(i)] = v;
        }
        const int period = std::min(pitch_, kPeriodMax / 2);
        float now = 1, before = 1;
        for (int i = 0; i < period; i++) {
            const float a = excitation[size_t(kPeriodMax - period + i)], b = excitation[size_t(kPeriodMax - 2 * period + i)];
            now += a * a, before += b * b;
        }
        const float decay = std::sqrt(std::min(now, before) / before);

        float level = decay * fade, was = 0, is = 0;
        for (int i = 0, from = kPeriodMax - pitch_; i < length; i++, from++) {
            if (from >= kPeriodMax) from -= pitch_, level *= decay;
            was += past[from] * past[from];
            float v = level * excitation[size_t(from)];
            for (int k = 0; k < kOrder; k++) v -= s.lpc[k] * (i > k ? e[size_t(i - 1 - k)] : past[kPeriodMax + i - 1 - k]);
            e[size_t(i)] = v;
            is += v * v;
        }
        // Never louder than what it repeats
        if (!(was > .2f * is)) std::fill(e.begin(), e.end(), 0.f);
        else if (was < is)
            for (float& v : e) v *= std::sqrt((was + 1) / (is + 1));

        // The end is folded as by an MDCT to overlap with the next frame, which passes the pitch filter later.
        float* y = s.signal + kHistory;
        std::copy(e.begin(), e.end(), y);
        float* end = y + n;
        for (int i = 0; i < kOverlap / 2; i++) {
            const int j = kOverlap - 1 - i;
            const float w = window_[size_t(i)], v = window_[size_t(j)], a = w * end[j] + v * end[i];
            end[i] = v * a;
            end[j] = w * a;
        }
        if (filter_.gain == 0) return;
        const float* k = kTaps[filter_.taps];
        float tail[kOverlap];
        for (int i = 0; i < kOverlap; i++) {
            const float* q = end + i - std::max(filter_.period, kMinPitch);
            tail[i] = end[i] - filter_.gain * (k[0] * q[0] + k[1] * (q[1] + q[-1]) + k[2] * (q[2] + q[-2]));
        }
        std::copy_n(tail, kOverlap, end);
    }

    // Linear prediction of the last samples: windowed autocorrelation and Levinson-Durbin recursion
    void envelope(const float* x, float* lpc) const {
        std::vector<float> w(x, x + kPeriodMax);
        for (int i = 0; i < kOverlap; i++) w[size_t(i)] *= window_[size_t(i)], w[size_t(kPeriodMax - 1 - i)] *= window_[size_t(i)];
        float r[kOrder + 1];
        for (int k = 0; k <= kOrder; k++) {
            float sum = 0;
            for (int i = k; i < kPeriodMax; i++) sum += w[size_t(i)] * w[size_t(i - k)];
            r[k] = sum * (k ? 1 - .008f * .008f * float(k * k) : 1.0001f);
        }
        std::fill_n(lpc, kOrder, 0.f);
        float error = r[0];
        if (error <= 0) return;
        for (int i = 0; i < kOrder; i++) {
            float v = r[i + 1];
            for (int j = 0; j < i; j++) v += lpc[j] * r[i - j];
            const float q = -v / error;
            for (int j = 0; j < (i + 1) >> 1; j++) {
                const float a = lpc[j], b = lpc[i - 1 - j];
                lpc[j] = a + q * b;
                lpc[i - 1 - j] = b + q * a;
            }
            lpc[i] = q;
            error -= q * q * error;
            if (error < .001f * r[0]) break;
        }
    }

    int channels_;
    std::vector<float> window_;
    std::vector<Mdct> mdct_;
    BandDecoder bands_;
    Channel state_[2];
    float shape_[2][kMaxFrame] = {};
    Filter filter_, old_filter_; // of the last frame and the one before it
    uint32_t seed_ = 0;
    int losses_ = 0, pitch_ = 0, trim_ = 5;
    bool repeats_ = false; // pitch_ and lpc are of this loss
};

} // namespace media::opus::celt
