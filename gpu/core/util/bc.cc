// Block codec of the BC1 to BC7, ETC2 and EAC formats
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "core/util/bc.h"
#include "core/util/bptc_encode.h"
#include "core/util/etc2.h"
#include "core/util/sw_fmt.h"

namespace gpu::bc {

namespace {

constexpr uint32_t kMax[3] = {31, 63, 31};   // R5G6B5 component ranges
constexpr uint32_t kShift[3] = {11, 5, 0};

uint32_t rd16(const uint8_t* p) { return p[0] | uint32_t{p[1]} << 8; }
void wr16(uint8_t* p, uint32_t v) { p[0] = static_cast<uint8_t>(v), p[1] = static_cast<uint8_t>(v >> 8); }
uint32_t comp(uint32_t c565, int k) { return c565 >> kShift[k] & kMax[k]; }

// (a * wa + b * wb) / (wa + wb) of two components in [0, max], rounded to 8 bits
uint32_t mix(uint32_t a, uint32_t b, uint32_t wa, uint32_t wb, uint32_t max) {
    const uint32_t den = (wa + wb) * max;
    return ((a * wa + b * wb) * 510u + den) / (2u * den);
}

// The four colours of a block: four-colour mode, or two endpoints, their mean and transparent black
void palette(uint32_t c0, uint32_t c1, bool four, uint8_t pal[4][4]) {
    for (int k = 0; k < 3; ++k) {
        const uint32_t a = comp(c0, k), b = comp(c1, k), m = kMax[k];
        pal[0][k] = static_cast<uint8_t>(mix(a, b, 1, 0, m)), pal[1][k] = static_cast<uint8_t>(mix(a, b, 0, 1, m));
        pal[2][k] = static_cast<uint8_t>(four ? mix(a, b, 2, 1, m) : mix(a, b, 1, 1, m));
        pal[3][k] = static_cast<uint8_t>(four ? mix(a, b, 1, 2, m) : 0);
    }
    pal[0][3] = pal[1][3] = pal[2][3] = 255, pal[3][3] = four ? 255 : 0;
}

// min: smallest value, 1 for signed blocks (-127 + 128)
void alpha_palette(uint32_t a0, uint32_t a1, uint8_t min, uint8_t pal[8]) {
    pal[0] = static_cast<uint8_t>(a0), pal[1] = static_cast<uint8_t>(a1);
    const uint32_t n = a0 > a1 ? 7 : 5;
    for (uint32_t i = 1; i < n; ++i) pal[1 + i] = static_cast<uint8_t>(((n - i) * a0 + i * a1 + n / 2) / n);
    if (n == 5) pal[6] = min, pal[7] = 255;
}

uint32_t sq(int32_t v) { return static_cast<uint32_t>(v * v); }

struct ColorBlock {
    uint32_t c0 = 0, c1 = 0, sel = 0, err = ~0u;
};

// Nearest palette entry per texel; texels outside the mask take the transparent entry
ColorBlock fit(const uint8_t rgba[64], uint32_t mask, uint32_t c0, uint32_t c1, bool four) {
    uint8_t pal[4][4];
    palette(c0, c1, four, pal);
    ColorBlock r{c0, c1, 0, 0};
    for (uint32_t i = 0; i < 16; ++i) {
        uint32_t best = 3, be = ~0u;
        for (uint32_t s = 0; s < (four ? 4u : 3u) && (mask >> i & 1); ++s) {
            uint32_t e = 0;
            for (int k = 0; k < 3; ++k) e += sq(int32_t{rgba[4 * i + k]} - pal[s][k]);
            if (e < be) be = e, best = s;
        }
        if (mask >> i & 1) r.err += be;
        r.sel |= best << (2 * i);
    }
    return r;
}

// The mode is the order of the endpoints: c0 > c1 selects four colours
ColorBlock fit_ordered(const uint8_t rgba[64], uint32_t mask, uint32_t a, uint32_t b, bool four) {
    if (four ? a < b : a > b) {
        const uint32_t t = a;
        a = b, b = t;
    }
    // Equal endpoints select three colours: keep to the first, which both modes share
    if (four && a == b) {
        ColorBlock r{a, b, 0, 0};
        uint8_t pal[4][4];
        palette(a, b, true, pal);
        for (uint32_t i = 0; i < 16; ++i)
            for (int k = 0; k < 3; ++k) r.err += sq(int32_t{rgba[4 * i + k]} - pal[0][k]);
        return r;
    }
    return fit(rgba, mask, a, b, four);
}

uint32_t quant(const float c[3]) {
    uint32_t r = 0;
    for (int k = 0; k < 3; ++k) {
        const float v = c[k] < 0.0f ? 0.0f : c[k] > 255.0f ? 255.0f : c[k];
        r |= static_cast<uint32_t>(v * static_cast<float>(kMax[k]) / 255.0f + 0.5f) << kShift[k];
    }
    return r;
}

// Endpoints minimizing the squared error for the selectors of r; false when they leave the endpoints undetermined
bool refine(const uint8_t rgba[64], uint32_t mask, const ColorBlock& r, bool four, float e0[3], float e1[3]) {
    constexpr float k4[4] = {1.0f, 0.0f, 2.0f / 3.0f, 1.0f / 3.0f}, k3[4] = {1.0f, 0.0f, 0.5f, 0.0f};
    float aa = 0, ab = 0, bb = 0, ax[3] = {}, bx[3] = {};
    for (uint32_t i = 0; i < 16; ++i) {
        if (!(mask >> i & 1)) continue;
        const float a = (four ? k4 : k3)[r.sel >> (2 * i) & 3], b = 1.0f - a;
        aa += a * a, ab += a * b, bb += b * b;
        for (int k = 0; k < 3; ++k) ax[k] += a * rgba[4 * i + k], bx[k] += b * rgba[4 * i + k];
    }
    const float det = aa * bb - ab * ab;
    if (det < 1e-4f) return false;
    for (int k = 0; k < 3; ++k) e0[k] = (ax[k] * bb - bx[k] * ab) / det, e1[k] = (bx[k] * aa - ax[k] * ab) / det;
    return true;
}

// One colour: per component the endpoints whose 2:1 mix comes closest
ColorBlock solid(const uint8_t rgba[64], uint32_t mask, const uint8_t c[3], bool four) {
    uint32_t a565 = 0, b565 = 0;
    for (int k = 0; k < 3; ++k) {
        const uint32_t m = kMax[k], q = (c[k] * m + 127) / 255, lo = q > 2 ? q - 2 : 0, hi = q + 2 < m ? q + 2 : m;
        uint32_t be = ~0u, ba = q, bb = q;
        for (uint32_t a = lo; a <= hi; ++a)
            for (uint32_t b = lo; b <= hi; ++b) {
                const uint32_t e = sq(static_cast<int32_t>(mix(a, b, four ? 2 : 1, 1, m)) - c[k]);
                if (e < be) be = e, ba = a, bb = b;
            }
        a565 |= ba << kShift[k], b565 |= bb << kShift[k];
    }
    return fit_ordered(rgba, mask, a565, b565, four);
}

// Endpoints along the principal axis of the colours, refined by least squares
ColorBlock compress(const uint8_t rgba[64], uint32_t mask, bool four) {
    if (!mask) return {0, 0, ~0u, 0};
    float mean[3] = {}, n = 0;
    const uint8_t* first = nullptr;
    bool one = true;
    for (uint32_t i = 0; i < 16; ++i) {
        if (!(mask >> i & 1)) continue;
        const uint8_t* p = rgba + 4 * i;
        if (!first) first = p;
        one = one && p[0] == first[0] && p[1] == first[1] && p[2] == first[2];
        for (int k = 0; k < 3; ++k) mean[k] += p[k];
        n += 1.0f;
    }
    float exact[3] = {static_cast<float>(first[0]), static_cast<float>(first[1]), static_cast<float>(first[2])};
    if (one) {
        const ColorBlock q = fit_ordered(rgba, mask, quant(exact), quant(exact), four), s = solid(rgba, mask, first, four);
        return s.err < q.err ? s : q;
    }
    float cov[3][3] = {}, axis[3] = {1.0f, 1.0f, 1.0f};
    for (float& m : mean) m /= n;
    for (uint32_t i = 0; i < 16; ++i) {
        if (!(mask >> i & 1)) continue;
        float d[3];
        for (int k = 0; k < 3; ++k) d[k] = rgba[4 * i + k] - mean[k];
        for (int r = 0; r < 3; ++r)
            for (int c = 0; c < 3; ++c) cov[r][c] += d[r] * d[c];
    }
    // Start from the component with the largest variance: it is never orthogonal to the axis
    int big = 0;
    for (int k = 1; k < 3; ++k)
        if (cov[k][k] > cov[big][big]) big = k;
    for (int k = 0; k < 3; ++k) axis[k] = cov[big][k];
    for (int it = 0; it < 8; ++it) {
        float v[3], m = 0;
        for (int r = 0; r < 3; ++r) {
            v[r] = cov[r][0] * axis[0] + cov[r][1] * axis[1] + cov[r][2] * axis[2];
            const float a = v[r] < 0 ? -v[r] : v[r];
            m = a > m ? a : m;
        }
        if (m <= 0.0f) break;
        for (int k = 0; k < 3; ++k) axis[k] = v[k] / m;
    }
    float len = 0, lo = 0, hi = 0;
    for (float a : axis) len += a * a;
    for (uint32_t i = 0; i < 16; ++i) {
        if (!(mask >> i & 1)) continue;
        float t = 0;
        for (int k = 0; k < 3; ++k) t += (rgba[4 * i + k] - mean[k]) * axis[k];
        t /= len;
        lo = t < lo ? t : lo, hi = t > hi ? t : hi;
    }
    float e0[3], e1[3];
    for (int k = 0; k < 3; ++k) e0[k] = mean[k] + axis[k] * hi, e1[k] = mean[k] + axis[k] * lo;
    ColorBlock best = fit_ordered(rgba, mask, quant(e0), quant(e1), four);
    for (ColorBlock cur = best; refine(rgba, mask, cur, four, e0, e1);) {
        cur = fit_ordered(rgba, mask, quant(e0), quant(e1), four);
        if (cur.err >= best.err) break;
        best = cur;
    }
    return best;
}

void put_color(const ColorBlock& c, uint8_t* o) {
    wr16(o, c.c0), wr16(o + 2, c.c1);
    wr16(o + 4, c.sel & 0xffff), wr16(o + 6, c.sel >> 16);
}

// Nearest entry of the alpha palette per texel
uint32_t fit_alpha(const uint8_t rgba[64], uint32_t k, uint8_t min, uint32_t a0, uint32_t a1, uint64_t& bits) {
    uint8_t pal[8];
    alpha_palette(a0, a1, min, pal);
    uint32_t err = 0;
    bits = 0;
    for (uint32_t i = 0; i < 16; ++i) {
        uint32_t best = 0, be = ~0u;
        for (uint32_t s = 0; s < 8; ++s)
            if (const uint32_t e = sq(int32_t{rgba[4 * i + k]} - pal[s]); e < be) be = e, best = s;
        err += be, bits |= uint64_t{best} << (3 * i);
    }
    return err;
}

// Block of component k
void encode_alpha(const uint8_t rgba[64], uint32_t k, uint8_t min, uint8_t* o) {
    // Full range with eight steps, or the range between the extremes with six steps and both extremes
    uint32_t lo = 255, hi = 0, ilo = 255, ihi = 0;
    for (uint32_t i = 0; i < 16; ++i) {
        const uint32_t a = rgba[4 * i + k] < min ? min : rgba[4 * i + k];
        lo = a < lo ? a : lo, hi = a > hi ? a : hi;
        if (a != min && a != 255) ilo = a < ilo ? a : ilo, ihi = a > ihi ? a : ihi;
    }
    if (ilo > ihi) ilo = ihi = lo;
    uint64_t b8, b6;
    const uint32_t e8 = fit_alpha(rgba, k, min, hi, lo, b8), e6 = fit_alpha(rgba, k, min, ilo, ihi, b6);
    const bool six = e6 < e8;
    const uint32_t bias = min ? 128u : 0u;
    o[0] = static_cast<uint8_t>((six ? ilo : hi) - bias), o[1] = static_cast<uint8_t>((six ? ihi : lo) - bias);
    for (int i = 0; i < 6; ++i) o[2 + i] = static_cast<uint8_t>((six ? b6 : b8) >> (8 * i));
}

void decode_alpha(const uint8_t* b, uint32_t k, uint8_t min, uint8_t rgba[64]) {
    auto end = [&](uint8_t v) { return min ? (v == 128u ? 1u : v ^ 128u) : uint32_t{v}; };
    uint8_t pal[8];
    alpha_palette(end(b[0]), end(b[1]), min, pal);
    uint64_t bits = 0;
    for (int i = 0; i < 6; ++i) bits |= uint64_t{b[2 + i]} << (8 * i);
    for (uint32_t i = 0; i < 16; ++i) rgba[4 * i + k] = pal[bits >> (3 * i) & 7];
}

} // namespace

void decode_float(abi::PipeFmt f, const uint8_t* b, uint16_t rgb[48]) {
    if (is_eac(f)) {
        const etc2::Eac e = eac_signed(f) ? etc2::Eac::kR11Signed : etc2::Eac::kR11;
        const float max = eac_signed(f) ? 1023.0f : 2047.0f;
        for (uint32_t i = 0; i < 16; ++i) {
            rgb[3 * i] = sw::f2h(static_cast<float>(etc2::eac_texel(e, b, i)) / max), rgb[3 * i + 2] = 0;
            rgb[3 * i + 1] = block_bytes(f) == 16u ? sw::f2h(static_cast<float>(etc2::eac_texel(e, b + 8, i)) / max) : uint16_t{0};
        }
        return;
    }
    for (uint32_t i = 0; i < 16; ++i) bptc::decode6(b, i, f == abi::PipeFmt::kBc6hSfloat, rgb + 3 * i);
}
void encode_float(abi::PipeFmt f, const uint16_t rgb[48], uint8_t* o) {
    if (!is_eac(f)) return bptc::encode6(rgb, f == abi::PipeFmt::kBc6hSfloat, o);
    const bool sgn = eac_signed(f);
    const float max = sgn ? 1023.0f : 2047.0f, min = sgn ? -1.0f : 0.0f;
    for (uint32_t c = 0; c < block_bytes(f) / 8u; ++c) {
        int32_t v[16];
        for (uint32_t i = 0; i < 16; ++i) {
            float x = sw::h2f(rgb[3 * i + c]);
            x = x > min ? (x < 1.0f ? x : 1.0f) : min;
            v[i] = static_cast<int32_t>(x * max + (x < 0.0f ? -0.5f : 0.5f));
        }
        etc2::encode_eac(sgn ? etc2::Eac::kR11Signed : etc2::Eac::kR11, v, o + 8 * c);
    }
}

void decode(abi::PipeFmt f, const uint8_t* b, uint8_t rgba[64]) {
    f = linear_fmt(f);
    if (f == abi::PipeFmt::kBc7Unorm) {
        for (uint32_t i = 0; i < 16; ++i) bptc::decode7(b, i, rgba + 4 * i);
        return;
    }
    if (is_etc2(f)) {
        const bool alpha = f == abi::PipeFmt::kEtc2Rgba8Unorm, punch = f == abi::PipeFmt::kEtc2Rgb8A1Unorm;
        etc2::decode_rgb(alpha ? b + 8 : b, punch, rgba);
        for (uint32_t i = 0; i < 16 && !punch; ++i) rgba[4 * i + 3] = alpha ? static_cast<uint8_t>(etc2::eac_texel(etc2::Eac::kAlpha, b, i)) : uint8_t{255};
        return;
    }
    const bool bc5 = f == abi::PipeFmt::kBc5Unorm || f == abi::PipeFmt::kBc5Snorm;
    if (bc5 || f == abi::PipeFmt::kBc4Unorm || f == abi::PipeFmt::kBc4Snorm) {
        const uint8_t min = is_signed(f), zero = min ? 128 : 0;
        for (uint32_t i = 0; i < 16; ++i) rgba[4 * i + 1] = rgba[4 * i + 2] = zero, rgba[4 * i + 3] = 255;
        decode_alpha(b, 0, min, rgba);
        if (bc5) decode_alpha(b + 8, 1, min, rgba);
        return;
    }
    const bool bc1 = f == abi::PipeFmt::kBc1Unorm;
    const uint8_t* c = bc1 ? b : b + 8;
    const uint32_t c0 = rd16(c), c1 = rd16(c + 2), sel = rd16(c + 4) | rd16(c + 6) << 16;
    uint8_t pal[4][4];
    palette(c0, c1, !bc1 || c0 > c1, pal);
    for (uint32_t i = 0; i < 16; ++i)
        for (int k = 0; k < 4; ++k) rgba[4 * i + k] = pal[sel >> (2 * i) & 3][k];
    if (f == abi::PipeFmt::kBc2Unorm)
        for (uint32_t i = 0; i < 16; ++i) rgba[4 * i + 3] = static_cast<uint8_t>((b[i / 2] >> (4 * (i & 1)) & 15) * 17);
    if (f == abi::PipeFmt::kBc3Unorm) decode_alpha(b, 3, 0, rgba);
}

void encode(abi::PipeFmt f, const uint8_t rgba[64], bool punch, uint8_t* o) {
    f = linear_fmt(f);
    if (f == abi::PipeFmt::kBc7Unorm) return bptc::encode7(rgba, o);
    if (is_etc2(f)) {
        const bool alpha = f == abi::PipeFmt::kEtc2Rgba8Unorm;
        int32_t a[16];
        for (uint32_t i = 0; i < 16; ++i) a[i] = rgba[4 * i + 3];
        if (alpha) etc2::encode_eac(etc2::Eac::kAlpha, a, o);
        return etc2::encode_rgb(rgba, f == abi::PipeFmt::kEtc2Rgb8A1Unorm, alpha ? o + 8 : o);
    }
    const bool bc5 = f == abi::PipeFmt::kBc5Unorm || f == abi::PipeFmt::kBc5Snorm;
    if (bc5 || f == abi::PipeFmt::kBc4Unorm || f == abi::PipeFmt::kBc4Snorm) {
        encode_alpha(rgba, 0, is_signed(f), o);
        if (bc5) encode_alpha(rgba, 1, is_signed(f), o + 8);
        return;
    }
    uint32_t opaque = 0xffff;
    if (f == abi::PipeFmt::kBc1Unorm) {
        for (uint32_t i = 0; i < 16 && punch; ++i)
            if (rgba[4 * i + 3] < 128) opaque &= ~(1u << i);
        return put_color(compress(rgba, opaque, opaque == 0xffff), o);
    }
    if (f == abi::PipeFmt::kBc2Unorm) {
        for (int i = 0; i < 8; ++i) {
            const uint32_t a = (rgba[8 * i + 3] * 15u + 127u) / 255u, b = (rgba[8 * i + 7] * 15u + 127u) / 255u;
            o[i] = static_cast<uint8_t>(a | b << 4);
        }
    } else {
        encode_alpha(rgba, 3, 0, o);
    }
    put_color(compress(rgba, opaque, true), o + 8);
}

} // namespace gpu::bc
