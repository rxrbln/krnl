// Gaussian blur of pictures in memory: three running boxes over batches of neighbouring lines
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "blur.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstring>
#include <vector>

namespace gfx {

namespace {

constexpr float kWideLines = 4.0f;   // from this many line lengths on the Gaussian is flat across a line
constexpr float kCellSigma = 8.0f;   // blurs that are wide for their line run on averaged cells, this many per sigma
constexpr int   kBatch = 16;         // neighbouring lines blurred together, which the compiler vectorizes

using Four = float __attribute__((vector_size(16)));

Four load4(const float* p) { Four v; std::memcpy(&v, p, sizeof(v)); return v; }

// One output sample of a batch. Sums by name instead of in a loop, which keeps them in registers.
struct BoxSums {
    Four s0{}, s1{}, s2{}, s3{};

    static void lanes(Four& sum, int at, const float* add, const float* lo, const float* hi, const float* sub, float* o, Four edge, Four norm) {
        sum += load4(add + at);
        const Four v = (sum + (load4(lo + at) + load4(hi + at)) * edge) * norm;
        std::memcpy(o + at, &v, sizeof(v));
        sum -= load4(sub + at);
    }
    void step(const float* add, const float* lo, const float* hi, const float* sub, float* o, Four edge, Four norm) {
        lanes(s0, 0, add, lo, hi, sub, o, edge, norm);
        lanes(s1, 4, add, lo, hi, sub, o, edge, norm);
        lanes(s2, 8, add, lo, hi, sub, o, edge, norm);
        lanes(s3, 12, add, lo, hi, sub, o, edge, norm);
    }
};
static_assert(kBatch == 16);

void box_pass(const float* a, float* b, int total, const BlurBox& box) {
    const int r = box.r;
    static constexpr float kZero[kBatch] = {};
    const auto at = [&](int i) { return i >= 0 && i < total ? a + static_cast<ptrdiff_t>(i) * kBatch : kZero; };
    const auto out = [&](int i) { return b + static_cast<ptrdiff_t>(i) * kBatch; };
    const Four edge = Four{} + box.edge, norm = Four{} + box.norm;
    BoxSums sums;
    for (int i = 0; i < std::min(r, total); ++i) {
        sums.s0 += load4(at(i)), sums.s1 += load4(at(i) + 4);
        sums.s2 += load4(at(i) + 8), sums.s3 += load4(at(i) + 12);
    }
    int i = 0;
    for (; i < std::min(r + 1, total); ++i) sums.step(at(i + r), at(i - r - 1), at(i + r + 1), at(i - r), out(i), edge, norm);
    const ptrdiff_t reach = static_cast<ptrdiff_t>(r) * kBatch;
    for (; i + r + 1 < total; ++i) {
        const float* p = at(i);
        sums.step(p + reach, p - reach - kBatch, p + reach + kBatch, p - reach, out(i), edge, norm);
    }
    for (; i < total; ++i) sums.step(at(i + r), at(i - r - 1), at(i + r + 1), at(i - r), out(i), edge, norm);
}

// The loops over a batch take restricted pointers, without which the compiler does not vectorize them at -O2.
void add_pair(const float* __restrict lo, const float* __restrict hi, float weight, float* __restrict o) {
    for (int k = 0; k < kBatch; ++k) o[k] += (lo[k] + hi[k]) * weight;
}

uint8_t to_sample(float v, uint8_t*) { return static_cast<uint8_t>(std::clamp(static_cast<int16_t>(v + 0.5f), int16_t{0}, int16_t{255})); }
float to_sample(float v, float*) { return v; }

// Samples of a batch: `groups` runs of `Run` lines that are neighbours in memory, a run `apart` from the next.
template <int Run> struct Batch {
    size_t step;  // from one sample of a line to the next
    size_t apart;
    int groups;

    template <class T> static void load(const T* __restrict s, float* __restrict o) {
        for (int k = 0; k < Run; ++k) o[k] = static_cast<float>(s[k]);
    }
    template <class T> static void store(const float* __restrict s, T* __restrict o) {
        for (int k = 0; k < Run; ++k) o[k] = to_sample(s[k], o);
    }
    template <class T> bool read(const T* p, float* o, int n) const { // false if all are zero
        bool any = false;
        for (int i = 0; i < n; ++i, p += step, o += kBatch)
            for (int g = 0; g < groups; ++g) {
                const T* s = p + static_cast<size_t>(g) * apart;
                load(s, o + g * Run);
                for (int k = 0; k < Run && !any; ++k) any = s[k] != T{};
            }
        return any;
    }
    template <class T> void write(const float* s, T* p, int n) const {
        for (int i = 0; i < n; ++i, p += step, s += kBatch)
            for (int g = 0; g < groups; ++g) store(s + g * Run, p + static_cast<size_t>(g) * apart);
    }
};

// Blur of a line that is short compared to sigma: every sample gets nearly the same weight, and the
// extended edges count by the share of the Gaussian beyond them. Needs no padding for any sigma.
template <class T> void wide_blur_line(T* p, size_t step, int n, float sigma, bool extend_edges) {
    double sum = 0.0;
    for (int i = 0; i < n; ++i) sum += static_cast<double>(p[static_cast<size_t>(i) * step]);
    const float inner = static_cast<float>(sum / static_cast<double>(n));
    const float first = extend_edges ? static_cast<float>(p[0]) : 0.0f;
    const float last = extend_edges ? static_cast<float>(p[static_cast<size_t>(n - 1) * step]) : 0.0f;
    const float inv = 0.70710678f / sigma;
    for (int i = 0; i < n; ++i) {
        const float x = static_cast<float>(i) + 0.5f;
        const float before = 0.5f - 0.5f * erf_approx(x * inv);
        const float after = 0.5f - 0.5f * erf_approx((static_cast<float>(n) - x) * inv);
        const float v = first * before + last * after + inner * (1.0f - before - after);
        p[static_cast<size_t>(i) * step] = to_sample(v, p);
    }
}

template <class T> void blur_axes(T* px, size_t stride, int w, int h, int channels, const Blur& blur) {
    const bool extend_edges = blur.edge == Edge::Repeat;
    for (int axis = 0; axis < 2; ++axis) {
        const float sigma = axis == 0 ? blur.sigma_x : blur.sigma_y;
        if (!(sigma > kNoBlur)) continue;
        const int n = axis == 0 ? w : h;
        const size_t step = axis == 0 ? static_cast<size_t>(channels) : stride;
        // Offsets of the first sample of every line: one line per row or column and channel.
        const size_t lines = static_cast<size_t>(axis == 0 ? h : w) * static_cast<size_t>(channels);
        auto line_start = [&](size_t l) -> size_t {
            return axis == 0 ? (l / static_cast<size_t>(channels)) * stride + l % static_cast<size_t>(channels) : l;
        };
        if (sigma >= kWideLines * static_cast<float>(n)) {
            for (size_t l = 0; l < lines; ++l) wide_blur_line(px + line_start(l), step, n, sigma, extend_edges);
            continue;
        }
        // Keeps the padding short. Averaging into cells and interpolating between them blurs too, which counts as part of sigma.
        const int cell = sigma * 2.0f < static_cast<float>(n) ? 1 : std::max(1, static_cast<int>(sigma / kCellSigma));
        const float fc = static_cast<float>(cell);
        const float cell_sigma = cell == 1 ? sigma : std::sqrt(sigma * sigma / (fc * fc) - 0.25f + 1.0f / (12.0f * fc * fc));
        std::vector<float> kernel;
        BlurBox box;
        if (cell_sigma < kBoxSigma) kernel = blur_kernel(cell_sigma);
        else box = blur_box(cell_sigma);
        const int cells = (n + cell - 1) / cell;
        const int pad = blur_reach(cell_sigma) + 1;
        const int total = cells + pad * 2;
        std::vector<float> a(static_cast<size_t>(total) * kBatch), b(a.size());
        std::vector<float> samples(cell > 1 ? static_cast<size_t>(n) * kBatch : 0);
        auto run = [&](const auto& batch, T* p) {
            float* in = a.data() + static_cast<size_t>(pad) * kBatch;
            if (!batch.read(p, cell > 1 ? samples.data() : in, n)) return;
            if (cell > 1) {
                std::fill_n(in, static_cast<size_t>(cells) * kBatch, 0.0f);
                for (int i = 0; i < cells * cell; ++i) {
                    if (i >= n && !extend_edges) break;
                    const float* v = samples.data() + static_cast<size_t>(std::min(i, n - 1)) * kBatch;
                    float* o = in + static_cast<size_t>(i / cell) * kBatch;
                    for (int k = 0; k < kBatch; ++k) o[k] += v[k];
                }
                for (size_t i = 0; i < static_cast<size_t>(cells) * kBatch; ++i) in[i] /= fc;
            }
            const float* first = cell > 1 ? samples.data() : in;
            const float* last = first + static_cast<size_t>(n - 1) * kBatch;
            for (int i = 0; i < pad; ++i) {
                float* before = a.data() + static_cast<size_t>(i) * kBatch;
                float* after = in + static_cast<size_t>(cells + i) * kBatch;
                for (int k = 0; k < kBatch; ++k) {
                    before[k] = extend_edges ? first[k] : 0.0f;
                    after[k] = extend_edges ? last[k] : 0.0f;
                }
            }
            if (!kernel.empty()) {
                const int r = static_cast<int>(kernel.size()) - 1;
                for (int i = pad; i < pad + cells; ++i) {
                    const float* c = a.data() + static_cast<ptrdiff_t>(i) * kBatch;
                    float* o = b.data() + static_cast<ptrdiff_t>(i) * kBatch;
                    for (int k = 0; k < kBatch; ++k) o[k] = c[k] * kernel[0];
                    for (int j = 1; j <= r; ++j) {
                        const ptrdiff_t by = static_cast<ptrdiff_t>(j) * kBatch;
                        add_pair(c - by, c + by, kernel[static_cast<size_t>(j)], o);
                    }
                }
                a.swap(b);
            } else {
                for (int pass = 0; pass < 3; ++pass) {
                    box_pass(a.data(), b.data(), total, box);
                    a.swap(b);
                }
            }
            const float* out = a.data() + static_cast<size_t>(pad) * kBatch;
            if (cell > 1) {
                for (int i = 0; i < n; ++i) {
                    const float at = (static_cast<float>(i) + 0.5f) / fc - 0.5f;
                    const int c = static_cast<int>(std::floor(at));
                    const float part = at - static_cast<float>(c);
                    const float* lo = out + static_cast<ptrdiff_t>(c) * kBatch;
                    const float* hi = lo + kBatch;
                    float* o = samples.data() + static_cast<size_t>(i) * kBatch;
                    for (int k = 0; k < kBatch; ++k) o[k] = lo[k] + (hi[k] - lo[k]) * part;
                }
                out = samples.data();
            }
            batch.write(out, p, n);
        };
        if (axis == 1) {
            size_t l = 0;
            for (; l + kBatch <= lines; l += kBatch) run(Batch<kBatch>{stride, 0, 1}, px + l);
            if (l < lines) run(Batch<1>{stride, 1, static_cast<int>(lines - l)}, px + l);
            continue;
        }
        const int rows = kBatch / (channels == 4 ? 4 : 1);
        for (int y = 0; y < h; y += rows) {
            T* row = px + static_cast<size_t>(y) * stride;
            const int cnt = std::min(rows, h - y);
            if (channels == 4) run(Batch<4>{step, stride, cnt}, row);
            else for (int c = 0; c < channels; ++c) run(Batch<1>{step, stride, cnt}, row + c);
        }
    }
}

} // namespace

BlurBox blur_box(float sigma) {
    const float var = sigma * sigma / 3.0f;
    BlurBox b;
    b.r = static_cast<int>((std::sqrt(12.0f * var + 1.0f) - 1.0f) * 0.5f);
    const float r = static_cast<float>(b.r);
    const float sum2 = r * (r + 1.0f) * (2.0f * r + 1.0f) / 3.0f;
    b.edge = std::clamp((var * (2.0f * r + 1.0f) - sum2) / (2.0f * ((r + 1.0f) * (r + 1.0f) - var)), 0.0f, 1.0f);
    b.norm = 1.0f / (2.0f * r + 1.0f + 2.0f * b.edge);
    return b;
}

std::vector<float> blur_kernel(float sigma, bool boxes) {
    std::vector<float> k(1, 1.0f);
    if (!(sigma > kNoBlur)) return k;
    if (sigma < kBoxSigma && !boxes) {
        const int r = static_cast<int>(std::ceil(sigma * 3.0f));
        float sum = 1.0f;
        for (int i = 1; i <= r; ++i) {
            k.push_back(std::exp(-0.5f * static_cast<float>(i * i) / (sigma * sigma)));
            sum += k.back() * 2.0f;
        }
        for (float& v : k) v /= sum;
        return k;
    }
    const BlurBox box = blur_box(sigma);
    const size_t side = static_cast<size_t>(box.r) + 1u;
    std::vector<float> one(side * 2u + 1u, box.norm);
    one.front() = one.back() = box.norm * box.edge;
    std::vector<float> all = one;
    for (int pass = 1; pass < 3; ++pass) {
        std::vector<float> next(all.size() + one.size() - 1u);
        for (size_t i = 0; i < all.size(); ++i)
            for (size_t j = 0; j < one.size(); ++j) next[i + j] += all[i] * one[j];
        all.swap(next);
    }
    k.assign(all.begin() + static_cast<ptrdiff_t>(side * 3u), all.end());
    while (k.size() > 1 && k.back() == 0.0f) k.pop_back();
    return k;
}

int blur_reach(float sigma) {
    return sigma > 0.0f ? static_cast<int>(std::min(std::ceil(sigma * 3.0f), 1e8f)) + 1 : 0;
}

float erf_approx(float x) {
    const float a = std::fabs(x);
    const float t = 1.0f + a * (0.278393f + a * (0.230389f + a * (0.000972f + a * 0.078108f)));
    const float t2 = t * t;
    const float v = 1.0f - 1.0f / (t2 * t2);
    return x < 0.0f ? -v : v;
}

bool blur(const Surface& s, const Blur& b) {
    if (s.w <= 0 || s.h <= 0 || !s.pixels) return false;
    const int n = channels(s.format);
    if (s.pitch < static_cast<size_t>(s.w) * pixel_bytes(s.format)) return false;
    if (s.format != Format::RgbaF) {
        blur_axes(static_cast<uint8_t*>(s.pixels), s.pitch, s.w, s.h, n, b);
        return true;
    }
    if (s.pitch % sizeof(float) != 0) return false;
    blur_axes(static_cast<float*>(s.pixels), s.pitch / sizeof(float), s.w, s.h, n, b);
    return true;
}

} // namespace gfx
