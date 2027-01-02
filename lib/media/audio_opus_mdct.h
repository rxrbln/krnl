// MDCT of the CELT layer in both directions for 120, 240, 480 and 960 coefficients (RFC 6716, section 4.3.7)
// Copyright (C) 2027 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "media/audio_opus_celt_tables.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <utility>
#include <vector>

namespace media::opus::celt {

constexpr double kPi = 3.14159265358979323846;

// Complex DFT of 15 << k points without normalisation: Stockham's autosort, radix 5, 3, then 4 and 2
class Fft {
public:
    explicit Fft(int n) : n_(n), work_(size_t(n) * 2) {
        for (int left = n, done = 1; left > 1;) {
            const int r = left % 5 == 0 ? 5 : left % 3 == 0 ? 3 : left % 4 == 0 ? 4 : 2;
            stages_.push_back({r, left / r, done, twiddles_.size()});
            for (int p = 0; p < left / r; p++)
                for (int k = 1; k < r; k++) {
                    const double a = -2 * kPi * p * k / left;
                    twiddles_.push_back({float(std::cos(a)), float(std::sin(a))});
                }
            left /= r, done *= r;
        }
    }
    int size() const { return n_; }

    // Real and imaginary parts are separate; the result replaces the input.
    void run(float* re, float* im) {
        float *xr = re, *xi = im, *yr = work_.data(), *yi = yr + n_;
        for (const Stage& s : stages_) {
            switch (s.radix) {
            case 2: radix2(s, xr, xi, yr, yi); break;
            case 3: radix3(s, xr, xi, yr, yi); break;
            case 4: radix4(s, xr, xi, yr, yi); break;
            default: radix5(s, xr, xi, yr, yi); break;
            }
            std::swap(xr, yr);
            std::swap(xi, yi);
        }
        if (xr != re) std::copy_n(xr, n_, re), std::copy_n(xi, n_, im);
    }

private:
    struct W { float r, i; };
    struct Stage { int radix, count, stride; size_t twiddle; };

    // One pass over the blocks of a stage: f(twiddles, inputs, outputs) for the sequences of each block
    template<int R, class F> void blocks(const Stage& s, const float* xr, const float* xi, float* yr, float* yi, F f) {
        const int step = s.count * s.stride;
        for (int p = 0; p < s.count; p++) {
            const W* w = twiddles_.data() + s.twiddle + size_t(p) * (R - 1);
            f(w, xr + p * s.stride, xi + p * s.stride, yr + p * R * s.stride, yi + p * R * s.stride, step, s.stride);
        }
    }

    void radix2(const Stage& s, const float* xr, const float* xi, float* yr, float* yi) {
        blocks<2>(s, xr, xi, yr, yi, [](const W* w, const float* __restrict ar, const float* __restrict ai,
                                        float* __restrict br, float* __restrict bi, int step, int m) {
            const W w1 = w[0];
            for (int q = 0; q < m; q++) {
                const float r0 = ar[q], i0 = ai[q], r1 = ar[q + step], i1 = ai[q + step];
                const float dr = r0 - r1, di = i0 - i1;
                br[q] = r0 + r1, bi[q] = i0 + i1;
                br[q + m] = dr * w1.r - di * w1.i, bi[q + m] = dr * w1.i + di * w1.r;
            }
        });
    }
    void radix3(const Stage& s, const float* xr, const float* xi, float* yr, float* yi) {
        blocks<3>(s, xr, xi, yr, yi, [](const W* w, const float* __restrict ar, const float* __restrict ai,
                                        float* __restrict br, float* __restrict bi, int step, int m) {
            constexpr float h = 0.86602540378443864676f;
            const W w1 = w[0], w2 = w[1];
            for (int q = 0; q < m; q++) {
                const float r0 = ar[q], i0 = ai[q];
                const float sr = ar[q + step] + ar[q + 2 * step], si = ai[q + step] + ai[q + 2 * step];
                const float dr = h * (ar[q + step] - ar[q + 2 * step]), di = h * (ai[q + step] - ai[q + 2 * step]);
                const float cr = r0 - .5f * sr, ci = i0 - .5f * si;
                const float r1 = cr + di, i1 = ci - dr, r2 = cr - di, i2 = ci + dr;
                br[q] = r0 + sr, bi[q] = i0 + si;
                br[q + m] = r1 * w1.r - i1 * w1.i, bi[q + m] = r1 * w1.i + i1 * w1.r;
                br[q + 2 * m] = r2 * w2.r - i2 * w2.i, bi[q + 2 * m] = r2 * w2.i + i2 * w2.r;
            }
        });
    }
    void radix4(const Stage& s, const float* xr, const float* xi, float* yr, float* yi) {
        blocks<4>(s, xr, xi, yr, yi, [](const W* w, const float* __restrict ar, const float* __restrict ai,
                                        float* __restrict br, float* __restrict bi, int step, int m) {
            const W w1 = w[0], w2 = w[1], w3 = w[2];
            for (int q = 0; q < m; q++) {
                const float r0 = ar[q], i0 = ai[q], r1 = ar[q + step], i1 = ai[q + step];
                const float r2 = ar[q + 2 * step], i2 = ai[q + 2 * step], r3 = ar[q + 3 * step], i3 = ai[q + 3 * step];
                const float ar0 = r0 + r2, ai0 = i0 + i2, ar1 = r0 - r2, ai1 = i0 - i2;
                const float ar2 = r1 + r3, ai2 = i1 + i3, ar3 = i1 - i3, ai3 = r3 - r1;
                const float c1 = ar1 + ar3, d1 = ai1 + ai3, c2 = ar0 - ar2, d2 = ai0 - ai2, c3 = ar1 - ar3, d3 = ai1 - ai3;
                br[q] = ar0 + ar2, bi[q] = ai0 + ai2;
                br[q + m] = c1 * w1.r - d1 * w1.i, bi[q + m] = c1 * w1.i + d1 * w1.r;
                br[q + 2 * m] = c2 * w2.r - d2 * w2.i, bi[q + 2 * m] = c2 * w2.i + d2 * w2.r;
                br[q + 3 * m] = c3 * w3.r - d3 * w3.i, bi[q + 3 * m] = c3 * w3.i + d3 * w3.r;
            }
        });
    }
    void radix5(const Stage& s, const float* xr, const float* xi, float* yr, float* yi) {
        blocks<5>(s, xr, xi, yr, yi, [](const W* w, const float* __restrict ar, const float* __restrict ai,
                                        float* __restrict br, float* __restrict bi, int step, int m) {
            constexpr float c1 = 0.30901699437494742410f, c2 = -0.80901699437494742410f;
            constexpr float s1 = 0.95105651629515357212f, s2 = 0.58778525229247312917f;
            for (int q = 0; q < m; q++) {
                const float r0 = ar[q], i0 = ai[q];
                const float pr = ar[q + step] + ar[q + 4 * step], pi = ai[q + step] + ai[q + 4 * step];
                const float mr = ar[q + step] - ar[q + 4 * step], mi = ai[q + step] - ai[q + 4 * step];
                const float qr = ar[q + 2 * step] + ar[q + 3 * step], qi = ai[q + 2 * step] + ai[q + 3 * step];
                const float nr = ar[q + 2 * step] - ar[q + 3 * step], ni = ai[q + 2 * step] - ai[q + 3 * step];
                const float er = r0 + c1 * pr + c2 * qr, ei = i0 + c1 * pi + c2 * qi;
                const float fr = r0 + c2 * pr + c1 * qr, fi = i0 + c2 * pi + c1 * qi;
                const float gr = s1 * mi + s2 * ni, gi = s1 * mr + s2 * nr;
                const float hr = s2 * mi - s1 * ni, hi = s2 * mr - s1 * nr;
                const float r[4] = {er + gr, fr + hr, fr - hr, er - gr}, i[4] = {ei - gi, fi - hi, fi + hi, ei + gi};
                br[q] = r0 + pr + qr, bi[q] = i0 + pi + qi;
                for (int k = 0; k < 4; k++) {
                    br[q + (k + 1) * m] = r[k] * w[k].r - i[k] * w[k].i;
                    bi[q + (k + 1) * m] = r[k] * w[k].i + i[k] * w[k].r;
                }
            }
        });
    }

    int n_;
    std::vector<Stage> stages_;
    std::vector<W> twiddles_;
    std::vector<float> work_;
};

inline std::vector<float> overlap_window() {
    std::vector<float> w(size_t{kOverlap});
    for (int i = 0; i < kOverlap; i++) {
        const double s = std::sin(.5 * kPi * (i + .5) / kOverlap);
        w[size_t(i)] = float(std::sin(.5 * kPi * s * s));
    }
    return w;
}

class Mdct {
public:
    explicit Mdct(int lm) : n_(kShortSize << lm), fft_(n_ / 2), re_(size_t(n_ / 2)), im_(re_), dct_(size_t(n_)), fold_(dct_) {
        for (int k = 0; k < n_ / 2; k++) {
            const double a = -kPi * (4 * k + 1) / (4 * n_), b = -kPi * k / n_;
            pre_.push_back({float(std::cos(a)), float(std::sin(a))});
            post_.push_back({float(std::cos(b)), float(std::sin(b))});
        }
    }

    // in[k * stride] are the coefficients. out gets the samples from the start of the overlap on: the first kOverlap
    // are windowed and added, the next are set; the last kOverlap are windowed and wait for the next block.
    void inverse(const float* in, int stride, float* out, const float* window) {
        const int half = n_ / 2, quarter = n_ / 2 - kOverlap / 2;
        // u: its second half starts the block and its first ends it, both mirrored at the overlaps
        const float* u = transform(in, stride);
        // y[n] = u[n + N/2] below N/2, -u[3N/2 - 1 - n] below 3N/2, -u[n - 3N/2] above
        for (int i = 0; i < kOverlap / 2; i++) {
            out[i] += window[i] * u[quarter + i + half];
            out[kOverlap - 1 - i] -= window[kOverlap - 1 - i] * u[quarter + i + half];
        }
        for (int i = kOverlap; i < n_; i++) out[i] = -u[3 * half - 1 - quarter - i];
        for (int i = 0; i < kOverlap / 2; i++) {
            out[n_ + i] = -window[kOverlap - 1 - i] * u[kOverlap / 2 - 1 - i];
            out[n_ + kOverlap - 1 - i] = -window[i] * u[kOverlap / 2 - 1 - i];
        }
    }

    // The other way: in has the samples from the start of the overlap on, n + kOverlap of them.
    void forward(const float* in, float* out, int stride, const float* window) {
        const int half = n_ / 2, quarter = n_ / 2 - kOverlap / 2;
        float* v = fold_.data();
        for (int i = 0; i < kOverlap / 2; i++) {
            const int j = kOverlap - 1 - i;
            v[quarter + i + half] = window[i] * in[i] - window[j] * in[j];
            v[kOverlap / 2 - 1 - i] = -window[j] * in[n_ + i] - window[i] * in[n_ + j];
        }
        for (int i = kOverlap; i < n_; i++) v[3 * half - 1 - quarter - i] = -in[i];
        const float* u = transform(v, 1);
        for (int k = 0; k < n_; k++) out[k * stride] = u[k] * (2.f / float(n_));
    }

private:
    // DCT-IV, its own inverse but for a factor of n / 2
    const float* transform(const float* in, int stride) {
        const int half = n_ / 2;
        for (int k = 0; k < half; k++) {
            const float a = in[2 * k * stride], b = in[(n_ - 1 - 2 * k) * stride];
            re_[size_t(k)] = a * pre_[size_t(k)].first - b * pre_[size_t(k)].second;
            im_[size_t(k)] = a * pre_[size_t(k)].second + b * pre_[size_t(k)].first;
        }
        fft_.run(re_.data(), im_.data());
        float* u = dct_.data();
        for (int k = 0; k < half; k++) {
            const float r = re_[size_t(k)], i = im_[size_t(k)], c = post_[size_t(k)].first, s = post_[size_t(k)].second;
            u[2 * k] = r * c - i * s;
            u[n_ - 1 - 2 * k] = -(r * s + i * c);
        }
        return u;
    }

    int n_;
    Fft fft_;
    std::vector<std::pair<float, float>> pre_, post_;
    std::vector<float> re_, im_, dct_, fold_;
};

} // namespace media::opus::celt
