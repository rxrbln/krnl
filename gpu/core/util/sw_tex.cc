// Software pipeline texture sampling: wrap modes, filtering, mipmapping, cube maps, shadow compare, BC1-3
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "core/util/sw_tex.h"
#include "core/util/sw_fmt.h"
#include "core/util/sw_pipe_rast_jit.h"
#include "core/util/bc.h"
#include "core/util/bptc.h"
#include "core/util/etc2.h"

#include <pthread.h>

namespace gpu::sw {
namespace {

namespace fm = gpu::fmath;
using abi::PipeCompare;
using abi::PipeFilter;
using abi::PipeMipFilter;
using abi::PipeWrap;
using shader::Op;
using shader::TexRet;
using shader::TexTarget;
using shader::interp::kLanes;
using shader::interp::Reg;
using shader::interp::TexReq;

constexpr uint8_t kNo = 0xff, kRefS1 = 0xfe; // kRefS1: the reference is s1.y (kShadowCubeArray)
constexpr uint32_t kMaxExtent = 1u << 16;

constexpr int8_t kNoOffset[3] = {0, 0, 0};
uint32_t mip(uint32_t v, uint32_t l) { return l < 32 && (v >> l) ? v >> l : 1; }

// Coordinate layout of an IR texture target: coordinate count, layer and reference components.
struct Target {
    uint8_t dims, layer, ref;
    bool cube, rect;
};

Target target_info(TexTarget t) {
    switch (t) {
    case TexTarget::k1D: case TexTarget::kBuffer: return {1, kNo, kNo, false, false};
    case TexTarget::k2D: return {2, kNo, kNo, false, false};
    case TexTarget::k3D: return {3, kNo, kNo, false, false};
    case TexTarget::kCube: return {3, kNo, kNo, true, false};
    case TexTarget::k1DArray: return {1, 1, kNo, false, false};
    case TexTarget::k2DArray: return {2, 2, kNo, false, false};
    case TexTarget::kCubeArray: return {3, 3, kNo, true, false};
    case TexTarget::kRect: return {2, kNo, kNo, false, true};
    case TexTarget::kShadow1D: return {1, kNo, 1, false, false};
    case TexTarget::kShadow2D: return {2, kNo, 2, false, false};
    case TexTarget::kShadowCube: return {3, kNo, 3, true, false};
    case TexTarget::kShadow2DArray: return {2, 2, 3, false, false};
    case TexTarget::kShadow1DArray: return {1, 1, 2, false, false};
    case TexTarget::kShadowRect: return {2, kNo, 2, false, true};
    case TexTarget::kShadowCubeArray: return {3, 3, kRefS1, true, false};
    case TexTarget::k2DMS: return {2, kNo, kNo, false, false};
    case TexTarget::k2DMSArray: return {2, 2, kNo, false, false};
    }
    return {2, kNo, kNo, false, false};
}

inline float f(uint32_t u) { return fm::from_bits(u); }

int32_t f2i(float v) {
    if (fm::isnan(v)) return 0;
    if (v >= 2147483648.0f) return 0x7fffffff;
    if (v <= -2147483648.0f) return static_cast<int32_t>(0x80000000u);
    return static_cast<int32_t>(v);
}
uint32_t f2u(float v) {
    if (!(v > 0.0f)) return 0;
    if (v >= 4294967296.0f) return 0xffffffffu;
    return static_cast<uint32_t>(v);
}

// Texel index after wrapping, or -1 for the border color.
inline int32_t wrap(int32_t i, int32_t n, PipeWrap m) {
    switch (m) {
    case PipeWrap::kRepeat: {
        if (!(n & (n - 1))) return i & (n - 1);
        const int32_t r = i % n;
        return r < 0 ? r + n : r;
    }
    case PipeWrap::kMirroredRepeat: {
        int32_t r = i % (2 * n);
        if (r < 0) r += 2 * n;
        return r < n ? r : 2 * n - 1 - r;
    }
    case PipeWrap::kClampToBorder: return i < 0 || i >= n ? -1 : i;
    case PipeWrap::kMirrorClampToEdge: {
        const int32_t j = i < 0 ? -1 - i : i;
        return j < n ? j : n - 1;
    }
    default: return i < 0 ? 0 : i >= n ? n - 1 : i;
    }
}

inline bool compare(uint32_t func, float ref, float d) {
    switch (static_cast<PipeCompare>(func)) {
    case PipeCompare::kNever: return false;
    case PipeCompare::kLess: return ref < d;
    case PipeCompare::kEqual: return ref == d;
    case PipeCompare::kLessEqual: return ref <= d;
    case PipeCompare::kGreater: return ref > d;
    case PipeCompare::kNotEqual: return ref != d;
    case PipeCompare::kGreaterEqual: return ref >= d;
    default: return true;
    }
}

// Color of texel i (0..15) of a BC1-style color block; four: always 4-color mode (BC2/BC3).
void bc_color(const uint8_t* b, uint32_t i, bool four, float o[4]) {
    const uint32_t c0 = ld16(b), c1 = ld16(b + 2), sel = (ld32(b + 4) >> (2 * i)) & 3;
    float e[2][3];
    const uint32_t cc[2] = {c0, c1};
    for (int k = 0; k < 2; ++k)
        e[k][0] = unorm_f(cc[k] >> 11, 31), e[k][1] = unorm_f((cc[k] >> 5) & 63, 63), e[k][2] = unorm_f(cc[k] & 31, 31);
    o[3] = 1.0f;
    if (sel < 2) {
        for (int k = 0; k < 3; ++k) o[k] = e[sel][k];
    } else if (four || c0 > c1) {
        const float w = sel == 2 ? 1.0f / 3.0f : 2.0f / 3.0f;
        for (int k = 0; k < 3; ++k) o[k] = e[0][k] + (e[1][k] - e[0][k]) * w;
    } else if (sel == 2) {
        for (int k = 0; k < 3; ++k) o[k] = (e[0][k] + e[1][k]) * 0.5f;
    } else {
        o[0] = o[1] = o[2] = o[3] = 0.0f;
    }
}

float bc3_alpha(const uint8_t* b, uint32_t i) {
    const uint32_t a0 = b[0], a1 = b[1];
    const uint64_t bits = ld32(b + 2) | uint64_t{ld16(b + 6)} << 32;
    const uint32_t sel = static_cast<uint32_t>(bits >> (3 * i)) & 7;
    if (sel == 0) return un8(a0);
    if (sel == 1) return un8(a1);
    if (a0 > a1) return (static_cast<float>((8 - sel) * a0 + (sel - 1) * a1) / 7.0f) / 255.0f;
    if (sel == 6) return 0.0f;
    if (sel == 7) return 1.0f;
    return (static_cast<float>((6 - sel) * a0 + (sel - 1) * a1) / 5.0f) / 255.0f;
}

float bc4_snorm(const uint8_t* b, uint32_t i) {
    const int32_t e0 = static_cast<int8_t>(b[0]), e1 = static_cast<int8_t>(b[1]);
    const float a0 = static_cast<float>(e0 < -127 ? -127 : e0), a1 = static_cast<float>(e1 < -127 ? -127 : e1);
    const uint64_t bits = ld32(b + 2) | uint64_t{ld16(b + 6)} << 32;
    const uint32_t sel = static_cast<uint32_t>(bits >> (3 * i)) & 7, n = e0 > e1 ? 7 : 5;
    if (sel < 2) return (sel ? a1 : a0) / 127.0f;
    if (sel > n) return sel == 6 ? -1.0f : 1.0f;
    return (static_cast<float>(n + 1 - sel) * a0 + static_cast<float>(sel - 1) * a1) / static_cast<float>(n) / 127.0f;
}

template <PipeFmt F> void fetch_texel(const TexUnit& u, const TexLevel& lv, uint32_t x, uint32_t y, uint32_t layer, float o[4]) {
    const uint8_t* row = u.base + lv.off + layer * lv.slice;
    if constexpr (bc::linear_fmt(F) != F) {
        fetch_texel<bc::linear_fmt(F)>(u, lv, x, y, layer, o);
        for (int k = 0; k < 3; ++k) o[k] = srgb_decode(o[k]);
    } else if constexpr (bc::block_bytes(F) != 0) {
        const uint8_t* b = row + uint64_t{y >> 2} * lv.pitch + (x >> 2) * bc::block_bytes(F);
        const uint32_t i = (y & 3) * 4 + (x & 3);
        if constexpr (F == PipeFmt::kBc1Unorm) {
            bc_color(b, i, false, o);
        } else if constexpr (F == PipeFmt::kBc2Unorm) {
            bc_color(b + 8, i, true, o);
            o[3] = unorm_f((b[i >> 1] >> (4 * (i & 1))) & 15, 15);
        } else if constexpr (F == PipeFmt::kBc4Unorm || F == PipeFmt::kBc4Snorm || F == PipeFmt::kBc5Unorm || F == PipeFmt::kBc5Snorm) {
            auto red = [i](const uint8_t* p) { return bc::is_signed(F) ? bc4_snorm(p, i) : bc3_alpha(p, i); };
            o[0] = red(b), o[1] = bc::block_bytes(F) == 16u ? red(b + 8) : 0.0f, o[2] = 0.0f, o[3] = 1.0f;
        } else if constexpr (F == PipeFmt::kBc6hUfloat || F == PipeFmt::kBc6hSfloat) {
            uint16_t h[3];
            bptc::decode6(b, i, F == PipeFmt::kBc6hSfloat, h);
            o[0] = h2f(h[0]), o[1] = h2f(h[1]), o[2] = h2f(h[2]), o[3] = 1.0f;
        } else if constexpr (bc::is_eac(F)) {
            const etc2::Eac e = bc::eac_signed(F) ? etc2::Eac::kR11Signed : etc2::Eac::kR11;
            const float max = bc::eac_signed(F) ? 1023.0f : 2047.0f;
            o[0] = static_cast<float>(etc2::eac_texel(e, b, i)) / max, o[2] = 0.0f, o[3] = 1.0f;
            o[1] = bc::block_bytes(F) == 16u ? static_cast<float>(etc2::eac_texel(e, b + 8, i)) / max : 0.0f;
        } else if constexpr (bc::is_etc2(F)) {
            constexpr bool kAlpha = F == PipeFmt::kEtc2Rgba8Unorm;
            uint8_t t[4] = {0, 0, 0, 255};
            etc2::decode_rgb(kAlpha ? b + 8 : b, F == PipeFmt::kEtc2Rgb8A1Unorm, t, i, i + 1);
            if (kAlpha) t[3] = static_cast<uint8_t>(etc2::eac_texel(etc2::Eac::kAlpha, b, i));
            for (int k = 0; k < 4; ++k) o[k] = un8(t[k]);
        } else if constexpr (F == PipeFmt::kBc7Unorm) {
            uint8_t t[4];
            bptc::decode7(b, i, t);
            for (int k = 0; k < 4; ++k) o[k] = un8(t[k]);
        } else {
            bc_color(b + 8, i, true, o);
            o[3] = bc3_alpha(b, i);
        }
    } else {
        Px<F>::unpack(row + uint64_t{y} * lv.pitch + uint64_t{x} * Px<F>::kBytes, o);
    }
}

uint32_t cube_face(const float d[3]);
void cube_st(const float d[3], uint32_t face, float& s, float& t);

// Seamless cube maps (Vulkan 1.0 "Cube Map Edge Handling"): texel (x, y) of face layer % 6 outside the n x n face
// is the texel the direction through its centre selects on the adjacent face; corners follow the same direction.
void cube_texel(int32_t& x, int32_t& y, uint32_t& layer, int32_t n) {
    if (x >= 0 && y >= 0 && x < n && y < n) return;
    const uint32_t face = layer % 6;
    const float sc = 2.0f * (static_cast<float>(x) + 0.5f) / static_cast<float>(n) - 1.0f;
    const float tc = 2.0f * (static_cast<float>(y) + 0.5f) / static_cast<float>(n) - 1.0f;
    float d[3];
    switch (face) { // inverse of cube_axes with ma = 1
    case 0: d[0] = 1.0f, d[1] = -tc, d[2] = -sc; break;
    case 1: d[0] = -1.0f, d[1] = -tc, d[2] = sc; break;
    case 2: d[0] = sc, d[1] = 1.0f, d[2] = tc; break;
    case 3: d[0] = sc, d[1] = -1.0f, d[2] = -tc; break;
    case 4: d[0] = sc, d[1] = -tc, d[2] = 1.0f; break;
    default: d[0] = -sc, d[1] = -tc, d[2] = -1.0f; break;
    }
    const uint32_t f = cube_face(d);
    float s, t;
    cube_st(d, f, s, t);
    const float fn = static_cast<float>(n);
    x = wrap(static_cast<int32_t>(fm::floor(s * fn)), n, PipeWrap::kClampToEdge);
    y = wrap(static_cast<int32_t>(fm::floor(t * fn)), n, PipeWrap::kClampToEdge);
    layer = layer - face + f;
}

// Texels of a driver layout without rows (pipe::TexelView::texel)
void fetch_view(const TexUnit& u, const TexLevel& lv, uint32_t x, uint32_t y, uint32_t layer, float o[4]) {
    const pipe::TexelView& v = u.views[&lv - u.lv];
    v.texel(v, x, y, layer, o);
}

// Filters one level in texel space (c already scaled by the level extent).
template <PipeFmt F, bool kView = false>
void sample_level(const TexUnit& u, uint32_t level, const float c[3], const int8_t off[3], uint32_t layer, bool linear, float ref,
                  float out[4]) {
    const TexLevel& lv = u.lv[level];
    const uint32_t dims = u.dims;
    if (!lv.ok || (dims < 3 && layer >= lv.d)) {
        out[0] = out[1] = out[2] = 0.0f, out[3] = 1.0f;
        return;
    }
    const int32_t n[3] = {static_cast<int32_t>(lv.w), static_cast<int32_t>(lv.h), static_cast<int32_t>(lv.d)};
    int32_t i0[3] = {0, 0, 0}, i1[3] = {0, 0, 0};
    float w[3] = {0.0f, 0.0f, 0.0f};
    for (uint32_t k = 0; k < dims; ++k) {
        float x = fm::isnan(c[k]) ? 0.0f : fm::clamp(c[k], -16777216.0f, 16777216.0f);
        // GL_CLAMP: the coordinate clamps to [0, n]; linear taps beyond the edge read the border
        const bool gl_clamp = u.wrap[k] == PipeWrap::kClamp;
        if (gl_clamp) x = fm::clamp(x, 0.0f, static_cast<float>(n[k]));
        x += static_cast<float>(off[k]);
        if (linear) x -= 0.5f;
        const float fl = fm::floor(x);
        const int32_t i = static_cast<int32_t>(fl);
        const PipeWrap m = gl_clamp ? (linear ? PipeWrap::kClampToBorder : PipeWrap::kClampToEdge) : u.wrap[k];
        i0[k] = u.cube ? i : wrap(i, n[k], m);
        if (linear) w[k] = x - fl, i1[k] = u.cube ? i + 1 : wrap(i + 1, n[k], m);
    }
    auto tap = [&](int32_t x, int32_t y, int32_t z, float o[4]) {
        uint32_t ly = layer;
        if (u.cube) cube_texel(x, y, ly, n[0]);
        if (x < 0 || y < 0 || z < 0) {
            for (int k = 0; k < 4; ++k) o[k] = u.samp.border[k];
        } else {
            const uint32_t tz = dims == 3 ? static_cast<uint32_t>(z) : ly;
            if constexpr (kView) fetch_view(u, lv, static_cast<uint32_t>(x), static_cast<uint32_t>(y), tz, o);
            else fetch_texel<F>(u, lv, static_cast<uint32_t>(x), static_cast<uint32_t>(y), tz, o);
        }
        if (u.compare) o[0] = compare(u.samp.compare, ref, o[0]) ? 1.0f : 0.0f, o[1] = o[2] = 0.0f, o[3] = 1.0f;
    };
    if (!linear) {
        tap(i0[0], i0[1], i0[2], out);
        return;
    }
    if (dims == 2) {
        float a[4], b[4], c2[4], d[4];
        tap(i0[0], i0[1], 0, a), tap(i1[0], i0[1], 0, b), tap(i0[0], i1[1], 0, c2), tap(i1[0], i1[1], 0, d);
        for (int k = 0; k < 4; ++k) {
            const float t0 = a[k] + (b[k] - a[k]) * w[0], t1 = c2[k] + (d[k] - c2[k]) * w[0];
            out[k] = t0 + (t1 - t0) * w[1];
        }
        return;
    }
    for (int k = 0; k < 4; ++k) out[k] = 0.0f;
    const uint32_t taps = 1u << dims;
    for (uint32_t t = 0; t < taps; ++t) {
        float wt = 1.0f, o[4];
        int32_t idx[3];
        for (uint32_t k = 0; k < 3; ++k) {
            const bool hi = k < dims && (t >> k & 1);
            idx[k] = hi ? i1[k] : i0[k];
            if (k < dims) wt *= hi ? w[k] : 1.0f - w[k];
        }
        if (wt == 0.0f) continue;
        tap(idx[0], idx[1], idx[2], o);
        for (int k = 0; k < 4; ++k) out[k] += o[k] * wt;
    }
}

// Wrap modes without border: a vector form for the common ones
inline VI wrap_quad(VI i, int32_t n, PipeWrap m) {
    const VI last = {n - 1, n - 1, n - 1, n - 1};
    if (m == PipeWrap::kRepeat && !(n & (n - 1))) return i & last;
    if (m == PipeWrap::kClampToEdge) {
        const VI c = i & (i > 0);
        return reinterpret_cast<VI>(vsel(c > last, reinterpret_cast<VU>(last), reinterpret_cast<VU>(c)));
    }
    for (uint32_t l = 0; l < kLanes; ++l) i[l] = wrap(i[l], n, m);
    return i;
}

// sample_level for the lanes of a quad in a 2D level, without border or comparison
template <PipeFmt F> void sample_quad(const TexUnit& u, uint32_t level, VF x, VF y, bool linear, VF o[4]) {
    const TexLevel& lv = u.lv[level];
    const uint8_t* const base = u.base + lv.off;
    const VF lim = splat(16777216.0f), bias = splat(linear ? 0.5f : 0.0f);
    x = vclamp(vsel(x != x, VF{}, x), -lim, lim) - bias, y = vclamp(vsel(y != y, VF{}, y), -lim, lim) - bias;
    const int32_t w = static_cast<int32_t>(lv.w), h = static_cast<int32_t>(lv.h);
    const VI ix = vifloor(x), iy = vifloor(y), x0 = wrap_quad(ix, w, u.wrap[0]), y0 = wrap_quad(iy, h, u.wrap[1]);
    const auto tap = [&](VI tx, VI ty, VF v[4]) {
        const auto at = [&](uint32_t l) { return base + uint64_t{uint32_t(ty[l])} * lv.pitch + uint64_t{uint32_t(tx[l])} * Px<F>::kBytes; };
        if constexpr (kWord8<F>) {
            const VU t = {ld32(at(0)), ld32(at(1)), ld32(at(2)), ld32(at(3))};
            v[0] = un8(t, kWordRed<F>), v[1] = un8(t, 8), v[2] = un8(t, 16 - kWordRed<F>), v[3] = un8(t, 24);
        } else if constexpr (F == PipeFmt::kR8Unorm) {
            const VU t = {*at(0), *at(1), *at(2), *at(3)};
            v[0] = un8(t, 0), v[1] = VF{}, v[2] = VF{}, v[3] = splat(1.0f);
        } else if constexpr (F == PipeFmt::kR8G8Unorm) {
            const VU t = {ld16(at(0)), ld16(at(1)), ld16(at(2)), ld16(at(3))};
            v[0] = un8(t, 0), v[1] = un8(t, 8), v[2] = VF{}, v[3] = splat(1.0f);
        } else {
            for (uint32_t l = 0; l < kLanes; ++l) {
                float t[4];
                Px<F>::unpack(at(l), t);
                for (uint32_t k = 0; k < 4; ++k) v[k][l] = t[k];
            }
        }
    };
    if (!linear) return tap(x0, y0, o);
    const VI x1 = wrap_quad(ix + 1, w, u.wrap[0]), y1 = wrap_quad(iy + 1, h, u.wrap[1]);
    const VF wx = x - __builtin_convertvector(ix, VF), wy = y - __builtin_convertvector(iy, VF);
    VF a[4], b[4], c[4], d[4];
    tap(x0, y0, a), tap(x1, y0, b), tap(x0, y1, c), tap(x1, y1, d);
    if constexpr (F == PipeFmt::kR8Unorm) {
        const VF t0 = a[0] + (b[0] - a[0]) * wx, t1 = c[0] + (d[0] - c[0]) * wx;
        o[0] = t0 + (t1 - t0) * wy, o[1] = VF{}, o[2] = VF{}, o[3] = splat(1.0f);
        return;
    }
    for (uint32_t k = 0; k < 4; ++k) {
        const VF t0 = a[k] + (b[k] - a[k]) * wx, t1 = c[k] + (d[k] - c[k]) * wx;
        o[k] = t0 + (t1 - t0) * wy;
    }
}

template <PipeFmt F>
void fetch_texel_i(const TexUnit& u, const TexLevel& lv, uint32_t x, uint32_t y, uint32_t layer, uint32_t o[4]) {
    Px<F>::unpack_i(u.base + lv.off + layer * lv.slice + uint64_t{y} * lv.pitch + uint64_t{x} * Px<F>::kBytes, o);
}

// kS8Uint views: the stencil byte at O of B-byte depth/stencil texels
template <uint32_t B, uint32_t O>
void fetch_stencil_i(const TexUnit& u, const TexLevel& lv, uint32_t x, uint32_t y, uint32_t layer, uint32_t o[4]) {
    o[0] = u.base[lv.off + layer * lv.slice + uint64_t{y} * lv.pitch + uint64_t{x} * B + O], o[1] = o[2] = 0, o[3] = 1;
}
template <uint32_t B, uint32_t O>
void fetch_stencil(const TexUnit& u, const TexLevel& lv, uint32_t x, uint32_t y, uint32_t layer, float o[4]) {
    uint32_t v[4];
    fetch_stencil_i<B, O>(u, lv, x, y, layer, v);
    for (int k = 0; k < 4; ++k) o[k] = static_cast<float>(v[k]);
}

struct FmtFns {
    TexLevelFn sample;
    TexFetchFn fetch;
    TexFetchIFn fetch_i;
    TexQuadFn quad;
};

template <PipeFmt F> constexpr FmtFns fns() {
    if constexpr (px_int<F>()) return {sample_level<F>, fetch_texel<F>, fetch_texel_i<F>, nullptr};
    else if constexpr (bc::block_bytes(F) != 0 || bc::linear_fmt(F) != F) return {sample_level<F>, fetch_texel<F>, nullptr, nullptr};
    else return {sample_level<F>, fetch_texel<F>, nullptr, sample_quad<F>};
}

bool select_fns(PipeFmt f, FmtFns& o) {
    switch (f) {
#define SW_TEX_FMT(x)                                                                                                  \
    case PipeFmt::x: o = fns<PipeFmt::x>(); return true;
        SW_COLOR_FORMATS(SW_TEX_FMT)
        SW_TEX_FMT(kR32G32B32Float) SW_TEX_FMT(kR32G32B32Uint) SW_TEX_FMT(kR32G32B32Sint)
        SW_TEX_FMT(kZ16Unorm) SW_TEX_FMT(kZ24UnormS8Uint) SW_TEX_FMT(kZ32Float) SW_TEX_FMT(kZ32FloatS8X24Uint) SW_TEX_FMT(kBc1Unorm)
        SW_TEX_FMT(kBc2Unorm) SW_TEX_FMT(kBc3Unorm) SW_TEX_FMT(kBc1Srgb) SW_TEX_FMT(kBc2Srgb) SW_TEX_FMT(kBc3Srgb) SW_TEX_FMT(kBc4Unorm)
        SW_TEX_FMT(kBc4Snorm) SW_TEX_FMT(kBc5Unorm) SW_TEX_FMT(kBc5Snorm) SW_TEX_FMT(kBc6hUfloat) SW_TEX_FMT(kBc6hSfloat)
        SW_TEX_FMT(kBc7Unorm) SW_TEX_FMT(kBc7Srgb)
        SW_TEX_FMT(kEtc2Rgb8Unorm) SW_TEX_FMT(kEtc2Rgb8Srgb) SW_TEX_FMT(kEtc2Rgb8A1Unorm) SW_TEX_FMT(kEtc2Rgb8A1Srgb) SW_TEX_FMT(kEtc2Rgba8Unorm)
        SW_TEX_FMT(kEtc2Rgba8Srgb) SW_TEX_FMT(kEacR11Unorm) SW_TEX_FMT(kEacR11Snorm) SW_TEX_FMT(kEacRg11Unorm) SW_TEX_FMT(kEacRg11Snorm)
#undef SW_TEX_FMT
    default: return false;
    }
}

void init_unit(TexStage& ts, uint32_t un) {
    TexUnit& u = ts.unit[un];
    u = TexUnit{};
    const pipe::TexBinding& b = ts.binds[un];
    const pipe::Texture& t = b.tex;
    FmtFns fn;
    const pipe::TexelView* views = b.views;
    const bool decode = views && views[0].texel;
    if (decode) fn = {sample_level<PipeFmt::kR32G32B32A32Float, true>, fetch_view, nullptr, nullptr};
    if (!b.bound() || !(t.target == abi::PipeTexTarget::kBuffer ? pipe::fmt_is_texel(t.fmt) : pipe::fmt_is_texture(t.fmt)) ||
        (!decode && !select_fns(views ? views[0].fmt : t.fmt, fn)) || !t.width || !t.height ||
        (t.width > kMaxExtent && t.target != abi::PipeTexTarget::kBuffer) || t.height > kMaxExtent || t.depth > kMaxExtent || t.mem.vram > ts.vram_size)
        return;
    const uint64_t size = t.mem.size < ts.vram_size - t.mem.vram ? t.mem.size : ts.vram_size - t.mem.vram;
    const bool is3d = t.target == abi::PipeTexTarget::k3D;
    const uint32_t depth = t.depth ? t.depth : 1, vl = pipe::view_layers(t) ? pipe::view_layers(t) : 1;
    uint32_t maxdim = t.width > t.height ? t.width : t.height, possible = 1;
    if (is3d && depth > maxdim) maxdim = depth;
    while (maxdim >> possible) ++possible;
    u.base = mem_at(ts.vram, t.mem.vram), u.tex = t, u.samp = b.samp;
    const pipe::FmtInfo& fi = pipe::fmt_info(t.fmt);
    pipe::fmt_border(t.fmt, u.samp.border, u.samp.border);
    u.levels = t.levels ? (t.levels < possible ? t.levels : possible) : 1;
    for (uint32_t l = 0; l < u.levels; ++l) {
        TexLevel& lv = u.lv[l];
        lv.w = mip(t.width, l), lv.h = mip(t.height, l), lv.d = is3d ? mip(depth, l) : vl * t.samples; // a plane per sample
        lv.off = pipe::linear_offset(t, l, is3d ? 0 : t.first_layer);
        lv.slice = pipe::linear_level_bytes(t, l);
        lv.pitch = pipe::linear_pitch(t, l);
        if (pipe::custom_pitch(t) && lv.pitch == t.pitch) // rows apart
            lv.slice = uint64_t{t.pitch} * ((fi.compressed ? (lv.h + 3) / 4 : lv.h) - 1) +
                       (fi.compressed ? (lv.w + 3) / 4 : lv.w) * uint64_t{fi.bytes};
        lv.ok = lv.off <= size && lv.slice * lv.d <= size - lv.off;
        if (views) {
            const pipe::TexelView& v = views[l];
            const pipe::FmtInfo& vi = pipe::fmt_info(views[0].fmt);
            const uint32_t rows = vi.compressed ? (lv.h + 3) / 4 : lv.h, row = (vi.compressed ? (lv.w + 3) / 4 : lv.w) * vi.bytes;
            lv.slice = v.slice, lv.pitch = v.pitch, lv.off = v.off + (is3d ? 0 : uint64_t{t.first_layer} * v.slice);
            const uint64_t extent = lv.slice * (lv.d - 1) + uint64_t{lv.pitch} * (rows - 1) + row;
            lv.ok = decode || (v.fmt == views[0].fmt && v.pitch >= row && lv.off <= size && extent <= size - lv.off);
        }
    }
    u.views = views;
    u.base_level = t.base_level < u.levels ? t.base_level : u.levels - 1;
    u.last_level = t.max_level < u.base_level ? u.base_level : (t.max_level < u.levels ? t.max_level : u.levels - 1);
    switch (t.target) {
    case abi::PipeTexTarget::k1D:
    case abi::PipeTexTarget::k1DArray:
    case abi::PipeTexTarget::kBuffer: u.dims = 1; break;
    case abi::PipeTexTarget::k3D: u.dims = 3; break;
    default: u.dims = 2; break;
    }
    const bool cube = t.target == abi::PipeTexTarget::kCube || t.target == abi::PipeTexTarget::kCubeArray;
    for (int k = 0; k < 3; ++k) u.wrap[k] = cube && !b.samp.cube_faces ? PipeWrap::kClampToEdge : b.samp.wrap[k];
    u.cube = cube && t.width == t.height && !b.samp.cube_faces;
    u.compare = b.samp.compare <= static_cast<uint32_t>(PipeCompare::kAlways);
    u.sample = fn.sample, u.fetch = fn.fetch, u.fetch_i = fn.fetch_i;
    if (t.stencil && t.fmt == PipeFmt::kZ24UnormS8Uint) u.fetch = fetch_stencil<4, 3>, u.fetch_i = fetch_stencil_i<4, 3>;
    else if (t.stencil && t.fmt == PipeFmt::kZ32FloatS8X24Uint) u.fetch = fetch_stencil<8, 4>, u.fetch_i = fetch_stencil_i<8, 4>;
    else if (t.stencil) return;
    u.ok = true;
    bool quads = u.dims == 2 && !cube && !u.compare && !t.stencil && t.samples <= 1 && !decode;
    for (uint32_t l = 0; l < u.levels; ++l) quads = quads && u.lv[l].ok;
    for (int k = 0; k < 2; ++k) quads = quads && u.wrap[k] != PipeWrap::kClamp && u.wrap[k] != PipeWrap::kClampToBorder;
    u.quad = quads ? fn.quad : nullptr;
    for (int r = 0; r < 2; ++r)
        for (int l = 0; l < 2; ++l) u.jit_tex[r][l] = nullptr;
    if (quads) {
        const bool rect = t.target == abi::PipeTexTarget::kRect;
        const bool want_lin_mag = b.samp.mag == PipeFilter::kLinear;
        const bool want_lin_min = b.samp.min == PipeFilter::kLinear;
        u.jit_tex[rect][want_lin_mag] =
            reinterpret_cast<void*>(detail::jit_rop::lookup_tex2d(views ? views[0].fmt : t.fmt, want_lin_mag, u.wrap[0], u.wrap[1], rect));
        if (want_lin_min != want_lin_mag)
            u.jit_tex[rect][want_lin_min] =
                reinterpret_cast<void*>(detail::jit_rop::lookup_tex2d(views ? views[0].fmt : t.fmt, want_lin_min, u.wrap[0], u.wrap[1], rect));
    }
}

// Cube face (0..5 = +X -X +Y -Y +Z -Z) and its normalized coordinates for direction d.
uint32_t cube_face(const float d[3]) {
    const float ax = fm::fabs(d[0]), ay = fm::fabs(d[1]), az = fm::fabs(d[2]);
    if (ax >= ay && ax >= az) return d[0] >= 0.0f ? 0 : 1;
    if (ay >= az) return d[1] >= 0.0f ? 2 : 3;
    return d[2] >= 0.0f ? 4 : 5;
}

// Face axes (GL 2.1 table 3.21): sc, tc and the major axis ma of direction (or direction difference) d
void cube_axes(const float d[3], uint32_t face, float& sc, float& tc, float& ma) {
    switch (face) {
    case 0: sc = -d[2], tc = -d[1], ma = d[0]; break;
    case 1: sc = d[2], tc = -d[1], ma = -d[0]; break;
    case 2: sc = d[0], tc = d[2], ma = d[1]; break;
    case 3: sc = d[0], tc = -d[2], ma = -d[1]; break;
    case 4: sc = d[0], tc = -d[1], ma = d[2]; break;
    default: sc = -d[0], tc = -d[1], ma = -d[2]; break;
    }
}

void cube_st(const float d[3], uint32_t face, float& s, float& t) {
    float sc, tc, ma;
    cube_axes(d, face, sc, tc, ma);
    const float inv = ma > 0.0f ? 0.5f / ma : 0.0f;
    s = sc * inv + 0.5f, t = tc * inv + 0.5f;
}

// Face coordinate derivatives of direction d for direction change dd on d's face (quotient rule)
void cube_dst(const float d[3], const float dd[3], uint32_t face, float& ds, float& dt) {
    float sc, tc, ma, dsc, dtc, dma;
    cube_axes(d, face, sc, tc, ma), cube_axes(dd, face, dsc, dtc, dma);
    const float inv = ma > 0.0f ? 0.5f / (ma * ma) : 0.0f;
    ds = (dsc * ma - sc * dma) * inv, dt = (dtc * ma - tc * dma) * inv;
}

float lod_from(const float dx[3], const float dy[3], uint32_t n) {
    float sx = 0.0f, sy = 0.0f;
    for (uint32_t k = 0; k < n; ++k) sx += dx[k] * dx[k], sy += dy[k] * dy[k];
    return 0.5f * fm::log2(sx > sy ? sx : sy);
}

// Bias of the sampler plus the shader's, clamped to the API's limit (GL 4.6 equation 8.6, Vulkan maxSamplerLodBias)
float lod_bias(const pipe::Sampler& s, float shader = 0.0f) { return fm::clamp(s.lod_bias + shader, -s.max_lod_bias, s.max_lod_bias); }

// Filter and levels for the LOD lam: l1 is weighted by frac
struct Levels {
    bool linear;
    uint32_t l0, l1;
    float frac;
};
Levels select_levels(const TexUnit& u, bool rect, float lam) {
    const pipe::Sampler& s = u.samp;
    const bool minify = lam > 0.0f;
    const bool linear = (minify ? s.min : s.mag) == PipeFilter::kLinear;
    uint32_t l0 = u.base_level, l1 = l0;
    float frac = 0.0f;
    if (minify && !rect && s.mip != PipeMipFilter::kNone) {
        const float lc = lam < 64.0f ? lam : 64.0f;
        if (s.mip == PipeMipFilter::kNearest) {
            const uint32_t d = lc <= 0.5f ? 0 : static_cast<uint32_t>(fm::ceil(lc + 0.5f)) - 1;
            l0 = l1 = u.base_level + d < u.last_level ? u.base_level + d : u.last_level;
        } else {
            const float fl = lc > 0.0f ? fm::floor(lc) : 0.0f;
            const uint32_t d = static_cast<uint32_t>(fl);
            if (u.base_level + d >= u.last_level) {
                l0 = l1 = u.last_level;
            } else {
                l0 = u.base_level + d, l1 = l0 + 1, frac = lc > 0.0f ? lc - fl : 0.0f;
            }
        }
    }
    return {linear, l0, l1, frac};
}

void sample_lane(const TexUnit& u, bool rect, const float c[3], const int8_t off[3], uint32_t layer, float lam, float ref,
                 float out[4]) {
    const Levels lev = select_levels(u, rect, lam);
    const uint32_t l0 = lev.l0, l1 = lev.l1;
    const float frac = lev.frac;
    const bool lin = lev.linear;
    auto at = [&](uint32_t l, float o[4]) {
        const TexLevel& lv = u.lv[l];
        float tc[3] = {c[0], c[1], c[2]};
        if (!rect) tc[0] *= static_cast<float>(lv.w), tc[1] *= static_cast<float>(lv.h), tc[2] *= static_cast<float>(lv.d);
        u.sample(u, l, tc, off, layer, lin, ref, o);
    };
    at(l0, out);
    if (l1 != l0 && frac > 0.0f) {
        float o2[4];
        at(l1, o2);
        for (int k = 0; k < 4; ++k) out[k] += (o2[k] - out[k]) * frac;
    }
}

// Integer formats: nearest texel of the nearest level; the border colour has their bits.
void sample_lane_i(const TexUnit& u, bool rect, const float c[3], const int8_t off[3], uint32_t layer, float lam, uint32_t out[4]) {
    const pipe::Sampler& s = u.samp;
    uint32_t l = u.base_level;
    if (lam > 0.5f && !rect && s.mip != PipeMipFilter::kNone) {
        const float lc = lam < 64.0f ? lam : 64.0f;
        const uint32_t d = static_cast<uint32_t>(fm::ceil(lc + 0.5f)) - 1;
        l = u.base_level + d < u.last_level ? u.base_level + d : u.last_level;
    }
    const TexLevel& lv = u.lv[l];
    out[0] = out[1] = out[2] = 0, out[3] = 1;
    if (!lv.ok || (u.dims < 3 && layer >= lv.d)) return;
    const int32_t n[3] = {static_cast<int32_t>(lv.w), static_cast<int32_t>(lv.h), static_cast<int32_t>(lv.d)};
    const float ext[3] = {static_cast<float>(lv.w), static_cast<float>(lv.h), static_cast<float>(lv.d)};
    int32_t i[3] = {0, 0, 0};
    for (uint32_t k = 0; k < u.dims; ++k) {
        float x = rect ? c[k] : c[k] * ext[k];
        x = fm::isnan(x) ? 0.0f : fm::clamp(x, -16777216.0f, 16777216.0f);
        i[k] = static_cast<int32_t>(fm::floor(x)) + off[k];
        if (!u.cube) i[k] = wrap(i[k], n[k], u.wrap[k]);
        if (i[k] < 0 && !u.cube) {
            for (uint32_t m = 0, n = pipe::fmt_info(u.tex.fmt).comps; m < n; ++m) __builtin_memcpy(&out[m], &s.border[m], 4);
            return;
        }
    }
    if (u.cube) cube_texel(i[0], i[1], layer, n[0]);
    u.fetch_i(u, lv, static_cast<uint32_t>(i[0]), static_cast<uint32_t>(i[1]),
              u.dims == 3 ? static_cast<uint32_t>(i[2]) : layer, out);
}

void write_lane_i(Reg& o, uint32_t l, const uint32_t v[4], const pipe::Texture& t) {
    for (int k = 0; k < 4; ++k) {
        const uint8_t sel = t.swizzle[k];
        o.v[k][l] = sel <= abi::kPipeSwzA ? v[sel] : sel == abi::kPipeSwz1 ? 1u : 0u;
    }
}

void write_lane(Reg& o, uint32_t l, const float v[4], const pipe::Texture* t, TexRet ret) {
    float sw[4];
    for (int k = 0; k < 4; ++k) {
        const uint8_t sel = t ? t->swizzle[k] : static_cast<uint8_t>(k);
        sw[k] = sel <= abi::kPipeSwzA ? v[sel] : sel == abi::kPipeSwz1 ? 1.0f : 0.0f;
    }
    for (int k = 0; k < 4; ++k)
        o.v[k][l] = ret == TexRet::kInt    ? static_cast<uint32_t>(f2i(sw[k]))
                    : ret == TexRet::kUint ? f2u(sw[k])
                                           : fm::bits(sw[k]);
}

// Implicit-LOD lookups of 2D textures for a whole quad, with the results of the path per lane
void tex_quad(const TexUnit& u, bool rect, const TexReq& q) {
    const pipe::Sampler& sp = u.samp;
    const TexLevel& b0 = u.lv[u.base_level];
    const auto* s0 = reinterpret_cast<const VF*>(q.src[0]->v);
    VF x = s0[0], y = s0[1];
    if (q.op == Op::kTxp) x = x / s0[3], y = y / s0[3];
    const auto extent = [rect](uint32_t n) { return rect ? 1.0f : static_cast<float>(n); };
    const float sw = extent(b0.w), sh = extent(b0.h);
    const float dx[3] = {(x[1] - x[0]) * sw, (y[1] - y[0]) * sh}, dy[3] = {(x[2] - x[0]) * sw, (y[2] - y[0]) * sh};
    // Magnified lookups do not depend on the exact LOD
    const float bias = lod_bias(sp);
    const bool mag = dx[0] * dx[0] + dx[1] * dx[1] <= 1.0f && dy[0] * dy[0] + dy[1] * dy[1] <= 1.0f && bias <= 0.0f && sp.min_lod <= 0.0f;
    const float lam = mag ? 0.0f : fm::clamp(lod_from(dx, dy, 2) + bias, sp.min_lod, sp.max_lod);
    const Levels lev = select_levels(u, rect, lam);
    const auto at = [&](uint32_t l, VF o[4]) { u.quad(u, l, x * extent(u.lv[l].w), y * extent(u.lv[l].h), lev.linear, o); };
    VF v[6];
    at(lev.l0, v);
    if (lev.l1 != lev.l0 && lev.frac > 0.0f) {
        VF w[4];
        at(lev.l1, w);
        for (int k = 0; k < 4; ++k) v[k] += (w[k] - v[k]) * lev.frac;
    }
    v[4] = VF{}, v[5] = splat(1.0f);
    auto* o = reinterpret_cast<VF*>(q.dst->v);
    for (int k = 0; k < 4; ++k) {
        const uint8_t sel = u.tex.swizzle[k];
        o[k] = v[sel <= abi::kPipeSwzA ? sel : sel == abi::kPipeSwz1 ? 5 : 4];
    }
}

void tex_size(const TexUnit& u, const Target& ti, TexTarget tt, const TexReq& q) {
    Reg& o = *q.dst;
    for (uint32_t l = 0; l < kLanes; ++l) {
        uint32_t r[4] = {0, 0, 0, 0};
        const int32_t lod = static_cast<int32_t>(q.src[0]->v[0][l]);
        if (u.ok && lod >= 0 && static_cast<uint32_t>(lod) <= u.last_level - u.base_level) {
            const TexLevel& lv = u.lv[u.base_level + static_cast<uint32_t>(lod)];
            r[0] = lv.w, r[3] = u.last_level - u.base_level + 1;
            if (tt == TexTarget::k1DArray || tt == TexTarget::kShadow1DArray) r[1] = lv.d;
            else if (ti.dims >= 2 || ti.cube) r[1] = lv.h;
            if (tt == TexTarget::k3D || tt == TexTarget::k2DArray || tt == TexTarget::kShadow2DArray) r[2] = lv.d;
            else if (tt == TexTarget::k2DMSArray) r[2] = lv.d / u.tex.samples;
            else if (tt == TexTarget::kCubeArray || tt == TexTarget::kShadowCubeArray) r[2] = lv.d / 6;
        }
        for (int k = 0; k < 4; ++k) o.v[k][l] = r[k];
    }
}

void tex_fetch(const TexUnit& u, const Target& ti, const TexReq& q, const int8_t* off) {
    Reg& o = *q.dst;
    const bool ms = shader::is_ms(q.target);
    for (uint32_t l = 0; l < kLanes; ++l) {
        float v[4] = {0.0f, 0.0f, 0.0f, 0.0f};
        uint32_t vi[4] = {0, 0, 0, 0};
        const uint32_t smp = ms ? q.src[1]->v[0][l] : 0;
        const int32_t lod = ms ? (smp < u.tex.samples ? 0 : -1) : static_cast<int32_t>(q.src[1]->v[0][l]);
        if ((q.lanes >> l & 1) && lod >= 0 && static_cast<uint32_t>(lod) <= u.last_level - u.base_level) {
            const TexLevel& lv = u.lv[u.base_level + static_cast<uint32_t>(lod)];
            const uint32_t x = q.src[0]->v[0][l] + static_cast<uint32_t>(off[0]);
            const uint32_t y = ti.dims >= 2 ? q.src[0]->v[1][l] + static_cast<uint32_t>(off[1]) : 0;
            const uint32_t a = u.dims == 3 ? q.src[0]->v[2][l] + static_cast<uint32_t>(off[2]) : (ti.layer != kNo ? q.src[0]->v[ti.layer][l] : 0);
            const uint32_t z = ms && a < lv.d ? a * u.tex.samples + smp : a;
            if (lv.ok && x < lv.w && y < lv.h && z < lv.d) {
                if (u.fetch_i) u.fetch_i(u, lv, x, y, z, vi);
                else u.fetch(u, lv, x, y, z, v);
            }
        }
        if (u.fetch_i) write_lane_i(o, l, vi, u.tex);
        else write_lane(o, l, v, &u.tex, q.ret);
    }
}

// Gather: component comp (after the swizzle) of the base level's bilinear footprint, or the compare results
void gather_lane(const TexUnit& u, bool rect, const float c[3], const int8_t off[3], uint32_t layer, float ref, uint32_t comp, TexRet ret,
                 Reg& o, uint32_t l) {
    const TexLevel& lv = u.lv[u.base_level];
    const float ext[2] = {rect ? 1.0f : static_cast<float>(lv.w), rect ? 1.0f : static_cast<float>(lv.h)};
    float x = c[0] * ext[0] - 0.5f, y = u.dims >= 2 ? c[1] * ext[1] - 0.5f : 0.0f;
    x = fm::isnan(x) ? 0.0f : fm::clamp(x, -16777216.0f, 16777216.0f);
    y = fm::isnan(y) ? 0.0f : fm::clamp(y, -16777216.0f, 16777216.0f);
    const float i0 = fm::floor(x) + off[0], j0 = fm::floor(y) + off[1];
    static constexpr uint8_t kDi[4] = {0, 1, 1, 0}, kDj[4] = {1, 1, 0, 0};
    const uint8_t sel = u.compare ? 0 : u.tex.swizzle[comp & 3];
    for (uint32_t k = 0; k < 4; ++k) {
        const float tx = i0 + kDi[k] + 0.5f, ty = u.dims >= 2 ? j0 + kDj[k] + 0.5f : c[1];
        uint32_t v = 0;
        if (sel > abi::kPipeSwzA) {
            v = sel == abi::kPipeSwz1 ? (ret == TexRet::kFloat ? fm::bits(1.0f) : 1u) : 0u;
        } else if (u.fetch_i) {
            const float nc[3] = {tx / ext[0], u.dims >= 2 ? ty / ext[1] : ty, c[2]};
            uint32_t vi[4];
            sample_lane_i(u, rect, nc, kNoOffset, layer, 0.0f, vi);
            v = vi[sel];
        } else {
            const float tc[3] = {tx, ty, c[2] * static_cast<float>(lv.d)};
            float vf[4];
            u.sample(u, u.base_level, tc, kNoOffset, layer, false, ref, vf);
            const float g = vf[sel];
            v = ret == TexRet::kInt ? static_cast<uint32_t>(f2i(g)) : ret == TexRet::kUint ? f2u(g) : fm::bits(g);
        }
        o.v[k][l] = v;
    }
}

// The raster and compute workers share a stage: the first one to sample a unit sets it up, the others wait for it
pthread_mutex_t g_unit_mu = PTHREAD_MUTEX_INITIALIZER;
const TexUnit& unit_of(TexStage& ts, uint32_t un) {
    const uint32_t bit = 1u << un;
    if (!(__atomic_load_n(&ts.ready, __ATOMIC_ACQUIRE) & bit)) {
        pthread_mutex_lock(&g_unit_mu);
        if (!(ts.ready & bit)) init_unit(ts, un), __atomic_store_n(&ts.ready, ts.ready | bit, __ATOMIC_RELEASE);
        pthread_mutex_unlock(&g_unit_mu);
    }
    return ts.unit[un];
}

} // namespace

bool texel_unpack(PipeFmt f, const uint8_t* p, float o[4], uint32_t i) {
    switch (f) {
#define SW_UNPACK_FMT(x)                                                                                               \
    case PipeFmt::x: Px<PipeFmt::x>::unpack(p, o); return true;
        SW_COLOR_FORMATS(SW_UNPACK_FMT)
#undef SW_UNPACK_FMT
    default: break;
    }
    FmtFns fn;
    if (!pipe::fmt_info(f).compressed || !select_fns(f, fn)) return false;
    TexUnit u; // the fetch of a block reads base only
    u.base = p;
    TexLevel lv;
    lv.off = lv.slice = 0, lv.pitch = 0;
    fn.fetch(u, lv, i & 3u, i >> 2 & 3u, 0, o);
    return true;
}

void tex_stage_init(TexStage& ts, const uint8_t* vram, uint64_t vram_size, const pipe::TexBinding* binds) {
    ts.vram = vram, ts.vram_size = vram_size, ts.binds = binds, ts.ready = 0;
}

void tex_sample(void* stage, const TexReq& q) {
    TexStage& ts = *static_cast<TexStage*>(stage);
    const uint32_t un = q.unit % pipe::kMaxUnits;
    const TexUnit& u = unit_of(ts, un);
    const Target ti = target_info(q.target);
    Reg& o = *q.dst;
    if (q.op == Op::kTxs) return tex_size(u, ti, q.target, q);
    const bool ms = u.tex.target == abi::PipeTexTarget::k2DMS || u.tex.target == abi::PipeTexTarget::k2DMSArray;
    if (!u.ok || shader::is_ms(q.target) != (ms || u.tex.samples > 1)) {
        const float v[4] = {0.0f, 0.0f, 0.0f, 1.0f};
        for (uint32_t l = 0; l < kLanes; ++l) write_lane(o, l, v, nullptr, q.ret);
        return;
    }
    const int8_t* off = q.offset ? q.offset : kNoOffset;
    if (q.op == Op::kTxf) return tex_fetch(u, ti, q, off);

    const bool is_txl = q.op == Op::kTxl;
    if (u.quad && ((q.quad && (q.op == Op::kTex || q.op == Op::kTxp)) || is_txl) && !(off[0] | off[1]) && q.ret == TexRet::kFloat &&
        (q.target == TexTarget::k2D || q.target == TexTarget::kRect)) {
        const bool rect = ti.rect || u.samp.unnormalized;
        const bool id_swz = u.tex.swizzle[0] == 0 && u.tex.swizzle[1] == 1 && u.tex.swizzle[2] == 2 && u.tex.swizzle[3] == 3;
        const bool txl_unif = !is_txl ||
                              (q.src[1]->v[0][0] == q.src[1]->v[0][1] && q.src[1]->v[0][0] == q.src[1]->v[0][2] &&
                               q.src[1]->v[0][0] == q.src[1]->v[0][3]);
        auto store_jit = [&](const float out4[16]) {
            const uint32_t zero[4] = {0u, 0u, 0u, 0u};
            const uint32_t one_u = fm::bits(1.0f);
            const uint32_t one[4] = {one_u, one_u, one_u, one_u};
            for (int k = 0; k < 4; ++k) {
                const uint8_t sel = u.tex.swizzle[k];
                if (sel <= abi::kPipeSwzA) __builtin_memcpy(o.v[k], out4 + sel * 4, 16);
                else __builtin_memcpy(o.v[k], sel == abi::kPipeSwz1 ? one : zero, 16);
            }
        };
        if (!u.compare && txl_unif && u.lv[u.base_level].ok) {
            alignas(16) float u4_tmp[4], v4_tmp[4];
            const float* u4 = nullptr;
            const float* v4 = nullptr;
            if (q.op == Op::kTxp) {
                for (uint32_t l = 0; l < 4; ++l) {
                    const float iw = 1.0f / f(q.src[0]->v[3][l]);
                    u4_tmp[l] = f(q.src[0]->v[0][l]) * iw;
                    v4_tmp[l] = f(q.src[0]->v[1][l]) * iw;
                }
                u4 = u4_tmp;
                v4 = v4_tmp;
            } else {
                u4 = reinterpret_cast<const float*>(q.src[0]->v[0]);
                v4 = reinterpret_cast<const float*>(q.src[0]->v[1]);
            }
            const TexLevel& b0 = u.lv[u.base_level];
            float lod = 0.0f;
            if (is_txl) {
                lod = f(q.src[1]->v[0][0]) + lod_bias(u.samp);
            } else if (u.samp.mip != PipeMipFilter::kNone || u.samp.min != u.samp.mag) {
                const float sx = rect ? 1.0f : static_cast<float>(b0.w);
                const float sy = rect ? 1.0f : static_cast<float>(b0.h);
                const float dux = (u4[1] - u4[0]) * sx, dvx = (v4[1] - v4[0]) * sy;
                const float duy = (u4[2] - u4[0]) * sx, dvy = (v4[2] - v4[0]) * sy;
                const float r2 = fm::max(dux * dux + dvx * dvx, duy * duy + dvy * dvy);
                lod = (r2 > 0.0f ? 0.5f * fm::log2(r2) : -128.0f) + lod_bias(u.samp);
            }
            // magnification or minification by the clamped LOD, as select_levels()
            const float cl = fm::clamp(lod, u.samp.min_lod, u.samp.max_lod);
            const bool lin = (cl <= 0.0f ? u.samp.mag : u.samp.min) == PipeFilter::kLinear;
            if (auto tfn = reinterpret_cast<detail::jit_rop::Tex2dFn>(u.jit_tex[rect][lin])) {
                alignas(16) float swz_tmp[16];
                float* const out_dst = id_swz ? reinterpret_cast<float*>(o.v) : swz_tmp;
                if (u.samp.mip == PipeMipFilter::kNone || u.base_level == u.last_level) {
                    detail::jit_rop::Tex2dArgs ta{u.base + b0.off, b0.w, b0.h, b0.pitch, u4, v4, out_dst};
                    tfn(&ta);
                    if (!id_swz) store_jit(out_dst);
                    return;
                }
                const float max_d = static_cast<float>(u.last_level - u.base_level);
                if (u.samp.mip == PipeMipFilter::kNearest) {
                    // the preferred nearest() of GL 4.6 equation 8.14, as select_levels(): lambda = 1.5 selects level 1
                    const float d = cl <= 0.5f ? 0.0f : fm::ceil(cl + 0.5f) - 1.0f;
                    const uint32_t lv_i = u.base_level + static_cast<uint32_t>(fm::clamp(d, 0.0f, max_d));
                    if (u.lv[lv_i].ok) {
                        const TexLevel& lv = u.lv[lv_i];
                        detail::jit_rop::Tex2dArgs ta{u.base + lv.off, lv.w, lv.h, lv.pitch, u4, v4, out_dst};
                        tfn(&ta);
                        if (!id_swz) store_jit(out_dst);
                        return;
                    }
                } else {
                    // Trilinear: reuse existing lookup_tex2d on both mip levels and lerp in 4-lane float.
                    const float fl = fm::clamp(cl, 0.0f, max_d);
                    const uint32_t d0 = static_cast<uint32_t>(fm::floor(fl));
                    const uint32_t d1 = d0 < u.last_level - u.base_level ? d0 + 1 : d0;
                    const float frac = fl - static_cast<float>(d0);
                    if (u.lv[u.base_level + d0].ok && u.lv[u.base_level + d1].ok) {
                        const TexLevel& lv0 = u.lv[u.base_level + d0];
                        detail::jit_rop::Tex2dArgs ta0{u.base + lv0.off, lv0.w, lv0.h, lv0.pitch, u4, v4, out_dst};
                        tfn(&ta0);
                        if (d1 == d0 || frac <= 0.0f) {
                            if (!id_swz) store_jit(out_dst);
                            return;
                        }
                        const TexLevel& lv1 = u.lv[u.base_level + d1];
                        alignas(16) float out1[16];
                        detail::jit_rop::Tex2dArgs ta1{u.base + lv1.off, lv1.w, lv1.h, lv1.pitch, u4, v4, out1};
                        tfn(&ta1);
                        const float invf = 1.0f - frac;
                        for (uint32_t k = 0; k < 16; ++k) out_dst[k] = out_dst[k] * invf + out1[k] * frac;
                        if (!id_swz) store_jit(out_dst);
                        return;
                    }
                }
            }
        }
        if (!is_txl || (txl_unif && u.samp.mip == PipeMipFilter::kNone && u.samp.min == u.samp.mag))
            return tex_quad(u, rect, q);
    }

    // Coordinates per lane: c = s, t, r; cube directions become face coordinates.
    const Reg& s0 = *q.src[0];
    float c[kLanes][3], ref[kLanes], dir[kLanes][3];
    uint32_t layer[kLanes], face[kLanes];
    for (uint32_t l = 0; l < kLanes; ++l) {
        const float qd = q.op == Op::kTxp ? f(s0.v[3][l]) : 1.0f;
        for (uint32_t k = 0; k < 3; ++k) c[l][k] = k < ti.dims ? f(s0.v[k][l]) / qd : 0.0f;
        ref[l] = ti.ref == kRefS1 ? f(q.src[1]->v[1][l]) : ti.ref != kNo ? f(s0.v[ti.ref][l]) / (ti.ref == 3 ? 1.0f : qd) : 0.0f;
        if (u.compare && pipe::fmt_info(u.tex.fmt).kind == pipe::kDepth && u.tex.fmt != PipeFmt::kZ32Float &&
            u.tex.fmt != PipeFmt::kZ32FloatS8X24Uint)
            ref[l] = fm::clamp(ref[l], 0.0f, 1.0f);
        float lf = ti.layer != kNo ? f(s0.v[ti.layer][l]) : 0.0f;
        lf = fm::floor(fm::clamp(lf, 0.0f, 16777216.0f) + 0.5f);
        layer[l] = static_cast<uint32_t>(lf);
        if (u.dims < 3 && ti.layer != kNo) {
            const uint32_t n = u.lv[u.base_level].d / (ti.cube ? 6 : 1);
            layer[l] = layer[l] < n ? layer[l] : n - 1;
        }
        if (ti.cube) {
            for (uint32_t k = 0; k < 3; ++k) dir[l][k] = c[l][k];
            face[l] = cube_face(dir[l]);
            cube_st(dir[l], face[l], c[l][0], c[l][1]);
            c[l][2] = 0.0f;
            layer[l] = layer[l] * 6 + face[l];
        }
    }

    // Level of detail: explicit, gradients, or implicit from the quad (coarse derivatives).
    const TexLevel& b0 = u.lv[u.base_level];
    const bool rect = ti.rect || u.samp.unnormalized;
    const float scale[3] = {rect ? 1.0f : static_cast<float>(b0.w), rect ? 1.0f : static_cast<float>(b0.h),
                            static_cast<float>(b0.d)};
    const uint32_t nd = ti.cube ? 2 : ti.dims;
    float lam[kLanes] = {0.0f, 0.0f, 0.0f, 0.0f};
    if (q.op == Op::kTxl) {
        for (uint32_t l = 0; l < kLanes; ++l) lam[l] = f(q.src[1]->v[0][l]);
    } else if (q.op == Op::kTxd) {
        for (uint32_t l = 0; l < kLanes; ++l) {
            float dx[3], dy[3];
            if (ti.cube) {
                float px[3], py[3], s1, t1, s2, t2;
                for (uint32_t k = 0; k < 3; ++k) px[k] = dir[l][k] + f(q.src[1]->v[k][l]), py[k] = dir[l][k] + f(q.src[2]->v[k][l]);
                cube_st(px, face[l], s1, t1), cube_st(py, face[l], s2, t2);
                dx[0] = (s1 - c[l][0]) * scale[0], dx[1] = (t1 - c[l][1]) * scale[1];
                dy[0] = (s2 - c[l][0]) * scale[0], dy[1] = (t2 - c[l][1]) * scale[1];
            } else {
                for (uint32_t k = 0; k < nd; ++k) dx[k] = f(q.src[1]->v[k][l]) * scale[k], dy[k] = f(q.src[2]->v[k][l]) * scale[k];
            }
            lam[l] = lod_from(dx, dy, nd);
        }
    } else if (q.quad && ti.cube) {
        // Direction differences of the quad on the face each lane selected (quotient rule of the GL 4.6 section 8.13)
        float ddx[3], ddy[3];
        for (uint32_t k = 0; k < 3; ++k) ddx[k] = dir[1][k] - dir[0][k], ddy[k] = dir[2][k] - dir[0][k];
        for (uint32_t l = 0; l < kLanes; ++l) {
            float dx[3], dy[3];
            cube_dst(dir[l], ddx, face[l], dx[0], dx[1]), cube_dst(dir[l], ddy, face[l], dy[0], dy[1]);
            for (uint32_t k = 0; k < 2; ++k) dx[k] *= scale[k], dy[k] *= scale[k];
            lam[l] = lod_from(dx, dy, 2);
        }
    } else if (q.quad) {
        float dx[3], dy[3];
        for (uint32_t k = 0; k < nd; ++k) dx[k] = (c[1][k] - c[0][k]) * scale[k], dy[k] = (c[2][k] - c[0][k]) * scale[k];
        const float lq = lod_from(dx, dy, nd);
        for (uint32_t l = 0; l < kLanes; ++l) lam[l] = lq;
    }
    float bias[kLanes];
    for (uint32_t l = 0; l < kLanes; ++l) bias[l] = lod_bias(u.samp, q.op == Op::kTxb ? f(q.src[1]->v[0][l]) : 0.0f);
    if (q.op == Op::kTg4) {
        for (uint32_t l = 0; l < kLanes; ++l) {
            if (q.lanes >> l & 1) gather_lane(u, rect, c[l], off, layer[l], ref[l], q.src[1]->v[0][l], q.ret, o, l);
            else for (int k = 0; k < 4; ++k) o.v[k][l] = 0;
        }
        return;
    }
    if (q.op == Op::kLodq) {
        // x: level the mipmap filter accesses relative to the base, y: the computed LOD with the sampler bias
        const pipe::Sampler& sp = u.samp;
        const float q_last = static_cast<float>(u.last_level - u.base_level);
        for (uint32_t l = 0; l < kLanes; ++l) {
            const float lb = lam[l] + bias[l], lm = fm::clamp(lb, sp.min_lod, sp.max_lod);
            float acc = 0.0f;
            if (!rect && sp.mip == PipeMipFilter::kNearest)
                acc = lm <= 0.5f ? 0.0f : fm::ceil((lm < 64.0f ? lm : 64.0f) + 0.5f) - 1.0f;
            else if (!rect && sp.mip == PipeMipFilter::kLinear)
                acc = lm > 0.0f ? lm : 0.0f;
            acc = acc < q_last ? acc : q_last;
            o.v[0][l] = fm::bits(acc), o.v[1][l] = fm::bits(lb), o.v[2][l] = o.v[3][l] = 0;
        }
        return;
    }

    for (uint32_t l = 0; l < kLanes; ++l) {
        float v[4] = {0.0f, 0.0f, 0.0f, 0.0f};
        const float lm = fm::clamp(lam[l] + bias[l], u.samp.min_lod, u.samp.max_lod);
        if (u.fetch_i) {
            uint32_t vi[4] = {0, 0, 0, 0};
            if (q.lanes >> l & 1) sample_lane_i(u, rect, c[l], off, layer[l], lm, vi);
            write_lane_i(o, l, vi, u.tex);
            continue;
        }
        if (q.lanes >> l & 1) sample_lane(u, rect, c[l], off, layer[l], lm, ref[l], v);
        write_lane(o, l, v, &u.tex, q.ret);
    }
}

} // namespace gpu::sw
