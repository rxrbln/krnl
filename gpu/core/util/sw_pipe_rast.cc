// Software execution of the programmable pipeline: fragment operations and rasterization
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "core/util/sw_pipe_priv.h"
#include "core/util/sw_pipe_rast_jit.h"
#include "core/util/sw_pool.h"

namespace gpu::sw::detail {

// ---------------------------------------------------------------------------------------------
// Fragment operations

namespace {

inline uint8_t* quad_px(uint8_t* p, uint32_t pitch, uint32_t bpp, uint32_t l) { return p + (l >> 1) * pitch + (l & 1) * bpp; }

template <class T> inline bool cmp(PipeCompare fn, T a, T b) {
    switch (fn) {
    case PipeCompare::kNever: return false;
    case PipeCompare::kLess: return a < b;
    case PipeCompare::kEqual: return a == b;
    case PipeCompare::kLessEqual: return a <= b;
    case PipeCompare::kGreater: return a > b;
    case PipeCompare::kNotEqual: return a != b;
    case PipeCompare::kGreaterEqual: return a >= b;
    default: return true;
    }
}

inline uint32_t stencil_op(PipeStencilOp op, uint32_t s, uint32_t ref) {
    switch (op) {
    case PipeStencilOp::kZero: return 0;
    case PipeStencilOp::kReplace: return ref;
    case PipeStencilOp::kIncrSat: return s < 255 ? s + 1 : 255;
    case PipeStencilOp::kDecrSat: return s ? s - 1 : 0;
    case PipeStencilOp::kInvert: return ~s & 255;
    case PipeStencilOp::kIncrWrap: return (s + 1) & 255;
    case PipeStencilOp::kDecrWrap: return (s - 1) & 255;
    default: return s;
    }
}

template <PipeFmt Z> uint32_t ds_quad(const Ds& ds, int32_t qx, int32_t qy, const float z[4], uint32_t mask, bool front) {
    uint8_t* px = ds.z.at(qx, qy);
    const uint32_t pitch = ds.z.pitch;
    constexpr bool kFloatS8 = Z == PipeFmt::kZ32FloatS8X24Uint, kFloat = Z == PipeFmt::kZ32Float || kFloatS8;
    uint8_t* sx = ds.separate.base ? ds.separate.at(qx, qy) : nullptr;
    const pipe::Stencil& sf = ds.face[front ? 0 : 1];
    uint32_t pass = 0;
    for (uint32_t l = 0; l < 4; ++l) {
        if (!(mask >> l & 1)) continue;
        uint8_t* p = quad_px(px, pitch, ds.z.bpp, l);
        uint32_t zi = 0, zs = 0, sv = 0, word = 0;
        float zf = 0.0f, zsf = 0.0f;
        if constexpr (Z == PipeFmt::kZ16Unorm) {
            zi = unorm(z[l], 65535), zs = ld16(p);
        } else if constexpr (Z == PipeFmt::kZ24UnormS8Uint) {
            word = ld32(p);
            zi = unorm24(z[l]), zs = word & 0xffffffu, sv = word >> 24;
        } else {
            zf = z[l], zsf = ldf(p);
            if constexpr (kFloatS8) sv = p[4];
        }
        uint8_t* sp = sx ? quad_px(sx, ds.separate.pitch, ds.separate.bpp, l) : nullptr;
        if (sp) sv = *sp;
        if (ds.bounds) { // the stored depth, before the stencil test and without its updates
            float zb;
            if constexpr (Z == PipeFmt::kZ16Unorm) zb = static_cast<float>(zs) / 65535.0f;
            else if constexpr (Z == PipeFmt::kZ24UnormS8Uint) zb = static_cast<float>(zs) / 16777215.0f;
            else zb = zsf;
            if (!(zb >= ds.zmin && zb <= ds.zmax)) continue;
        }
        bool ok = true;
        uint32_t nsv = sv;
        if (ds.stencil && !cmp(sf.func, uint32_t{sf.ref} & sf.mask, sv & sf.mask)) {
            nsv = stencil_op(sf.fail, sv, sf.ref), ok = false;
        }
        if (ok && ds.test) {
            bool zp;
            if constexpr (kFloat) zp = cmp(ds.zfunc, zf, zsf);
            else zp = cmp(ds.zfunc, zi, zs);
            if (!zp) {
                if (ds.stencil) nsv = stencil_op(sf.zfail, sv, sf.ref);
                ok = false;
            }
        }
        if (ok && ds.stencil) nsv = stencil_op(sf.zpass, sv, sf.ref);
        const bool wz = ok && ds.test && ds.write;
        const uint8_t s2 = static_cast<uint8_t>((sv & ~uint32_t{sf.writemask}) | (nsv & sf.writemask));
        if (sp && s2 != sv) *sp = s2;
        if constexpr (Z == PipeFmt::kZ16Unorm) {
            if (wz) st16(p, static_cast<uint16_t>(zi));
        } else if constexpr (Z == PipeFmt::kZ24UnormS8Uint) {
            const uint32_t nw = (wz ? zi : zs) | (sp ? word & 0xff000000u : uint32_t{s2} << 24);
            if (nw != word) st32(p, nw);
        } else {
            if (wz) stf(p, zf);
            if (kFloatS8 && !sp) p[4] = s2;
        }
        if (ok) pass |= 1u << l;
    }
    return pass;
}

template <class V> inline VI vcmp(PipeCompare fn, V a, V b) {
    switch (fn) {
    case PipeCompare::kNever: return VI{};
    case PipeCompare::kLess: return a < b;
    case PipeCompare::kEqual: return a == b;
    case PipeCompare::kLessEqual: return a <= b;
    case PipeCompare::kGreater: return a > b;
    case PipeCompare::kNotEqual: return a != b;
    case PipeCompare::kGreaterEqual: return a >= b;
    default: return ~VI{};
    }
}

// The pixels of a quad in `mask` as 32-bit words, 0 for the others
inline VU load_px(const uint8_t* px, uint32_t pitch, uint32_t mask) {
    VU v{};
    if (mask == 15) {
        uint64_t row[2];
        __builtin_memcpy(&row[0], px, 8), __builtin_memcpy(&row[1], px + pitch, 8);
        __builtin_memcpy(&v, row, 16);
        return le32(v);
    }
    for (uint32_t l = 0; l < 4; ++l)
        if (mask >> l & 1) v[l] = ld32(px + (l >> 1) * pitch + (l & 1) * 4);
    return v;
}
inline void store_px(uint8_t* px, uint32_t pitch, uint32_t mask, VU v) {
    if (mask == 15) {
        uint64_t row[2];
        v = le32(v);
        __builtin_memcpy(row, &v, 16);
        __builtin_memcpy(px, &row[0], 8), __builtin_memcpy(px + pitch, &row[1], 8);
        return;
    }
    for (uint32_t l = 0; l < 4; ++l)
        if (mask >> l & 1) st32(quad_px(px, pitch, 4, l), v[l]);
}

// Depth test alone, for the formats of 32-bit words
template <PipeFmt Z> uint32_t z_quad(const Ds& ds, int32_t qx, int32_t qy, const float z[4], uint32_t mask, bool) {
    uint8_t* px = ds.z.at(qx, qy);
    const uint32_t pitch = ds.z.pitch;
    VF zf;
    __builtin_memcpy(&zf, z, 16);
    const VU w = load_px(px, pitch, mask);
    uint32_t pass;
    VU n;
    if constexpr (Z == PipeFmt::kZ24UnormS8Uint) {
        const VU zi = unorm(zf, 16777215u);
        pass = mask & vbits(vcmp(ds.zfunc, reinterpret_cast<VI>(zi), reinterpret_cast<VI>(w & 0xffffffu)));
        n = zi | (w & 0xff000000u);
    } else {
        pass = mask & vbits(vcmp(ds.zfunc, zf, reinterpret_cast<VF>(w)));
        n = reinterpret_cast<VU>(zf);
    }
    if (ds.write && pass) store_px(px, pitch, pass, n);
    return pass;
}

inline VF blend_factor(PipeBlendFactor bf, int c, const VF s[4], const VF s1[4], const VF d[4], const float k[4]) {
    const VF one = splat(1.0f);
    switch (bf) {
    case PipeBlendFactor::kZero: return splat(0.0f);
    case PipeBlendFactor::kOne: return one;
    case PipeBlendFactor::kSrcColor: return s[c];
    case PipeBlendFactor::kOneMinusSrcColor: return one - s[c];
    case PipeBlendFactor::kDstColor: return d[c];
    case PipeBlendFactor::kOneMinusDstColor: return one - d[c];
    case PipeBlendFactor::kSrcAlpha: return s[3];
    case PipeBlendFactor::kOneMinusSrcAlpha: return one - s[3];
    case PipeBlendFactor::kDstAlpha: return d[3];
    case PipeBlendFactor::kOneMinusDstAlpha: return one - d[3];
    case PipeBlendFactor::kConstColor: return splat(k[c]);
    case PipeBlendFactor::kOneMinusConstColor: return splat(1.0f - k[c]);
    case PipeBlendFactor::kConstAlpha: return splat(k[3]);
    case PipeBlendFactor::kOneMinusConstAlpha: return splat(1.0f - k[3]);
    case PipeBlendFactor::kSrcAlphaSaturate: return c == 3 ? one : vmin(s[3], one - d[3]);
    case PipeBlendFactor::kSrc1Color: return s1[c];
    case PipeBlendFactor::kOneMinusSrc1Color: return one - s1[c];
    case PipeBlendFactor::kSrc1Alpha: return s1[3];
    case PipeBlendFactor::kOneMinusSrc1Alpha: return one - s1[3];
    }
    return splat(0.0f);
}

inline VF blend_eq(PipeBlendEq e, VF s, VF sf, VF d, VF df) {
    switch (e) {
    case PipeBlendEq::kSubtract: return s * sf - d * df;
    case PipeBlendEq::kReverseSubtract: return d * df - s * sf;
    case PipeBlendEq::kMin: return vmin(s, d);
    case PipeBlendEq::kMax: return vmax(s, d);
    default: return s * sf + d * df;
    }
}

template <PipeFmt F> constexpr bool is_snorm() {
    if constexpr (requires { Px<F>::kSnorm; }) return Px<F>::kSnorm;
    return false;
}

template <PipeFmt F, bool Blend> void rt_quad(const Rt& rt, uint8_t* px, uint32_t pitch, const ip::Reg& col, const ip::Reg& src1, uint32_t mask) {
    using P = Px<F>;
    for (uint32_t l = 0; l < 4; ++l) {
        if (!(mask >> l & 1)) continue;
        if constexpr (px_int<F>()) {
            // integer outputs are stored as written, without blending
            const uint32_t v[4] = {col.v[0][l], col.v[1][l], col.v[2][l], col.v[3][l]};
            uint8_t t[16];
            uint8_t* const d = quad_px(px, pitch, P::kBytes, l);
            P::pack_i(v, t);
            for (uint32_t i = 0; i < P::kBytes; ++i)
                d[i] = static_cast<uint8_t>((d[i] & ~rt.wmask[i]) | (t[i] & rt.wmask[i]));
            continue;
        }
        if constexpr (!Blend && (F == PipeFmt::kR32G32B32A32Float || F == PipeFmt::kR32Float)) {
            // Raw bits: no float register round trip (x87 would quiet signalling NaN payloads)
            uint8_t t[16];
            uint8_t* const d = quad_px(px, pitch, P::kBytes, l);
            for (uint32_t c = 0; c < P::kBytes / 4; ++c) st32(t + 4 * c, col.v[c][l]);
            for (uint32_t i = 0; i < P::kBytes; ++i)
                d[i] = static_cast<uint8_t>((d[i] & ~rt.wmask[i]) | (t[i] & rt.wmask[i]));
            continue;
        }
    }
    if constexpr (px_int<F>() || (!Blend && (F == PipeFmt::kR32G32B32A32Float || F == PipeFmt::kR32Float))) {
        return;
    } else {
        constexpr uint32_t kR = kWordRed<F>, kB = 16 - kR;
        VF o[4], d[4], s1[4];
        const auto load = [](const ip::Reg& r, VF* v) {
            __builtin_memcpy(v, r.v, 64);
            if constexpr (P::kUnorm)
                for (int c = 0; c < 4; ++c) v[c] = vsat(v[c]);
            if constexpr (Blend && is_snorm<F>())
                for (int c = 0; c < 4; ++c) v[c] = vclamp(vsel(v[c] == v[c], v[c], VF{}), splat(-1.0f), splat(1.0f));
        };
        load(col, o);
        VU w{};
        if constexpr (kWord8<F>)
            if (Blend || !rt.full) w = load_px(px, pitch, mask);
        if constexpr (Blend) {
            load(src1, s1);
            if constexpr (kWord8<F>) {
                d[0] = un8(w, kR), d[1] = un8(w, 8), d[2] = un8(w, kB), d[3] = un8(w, 24);
            } else {
                for (uint32_t l = 0; l < 4; ++l) {
                    float t[4] = {};
                    if (mask >> l & 1) P::unpack(quad_px(px, pitch, P::kBytes, l), t);
                    for (int c = 0; c < 4; ++c) d[c][l] = t[c];
                }
            }
            const pipe::Blend& b = rt.blend;
            bool fast = false;
            if constexpr (kWord8<F>) {
                if (b.eq_rgb == PipeBlendEq::kAdd && b.eq_a == PipeBlendEq::kAdd &&
                    b.dst_rgb == PipeBlendFactor::kOneMinusSrcAlpha && b.dst_a == PipeBlendFactor::kOneMinusSrcAlpha &&
                    (b.src_rgb == PipeBlendFactor::kSrcAlpha || b.src_rgb == PipeBlendFactor::kOne) &&
                    (b.src_a == PipeBlendFactor::kSrcAlpha || b.src_a == PipeBlendFactor::kOne)) {
                    const VF sa = o[3], inv_a = splat(1.0f) - sa;
                    if (b.src_rgb == PipeBlendFactor::kOne) {
                        for (int c = 0; c < 3; ++c) o[c] = o[c] + d[c] * inv_a;
                    } else {
                        for (int c = 0; c < 3; ++c) o[c] = o[c] * sa + d[c] * inv_a;
                    }
                    o[3] = (b.src_a == PipeBlendFactor::kOne ? sa : sa * sa) + d[3] * inv_a;
                    fast = true;
                }
            }
            if (!fast) {
                VF v[4];
                for (int c = 0; c < 4; ++c) {
                    const bool a = c == 3;
                    VF sf = blend_factor(a ? b.src_a : b.src_rgb, c, o, s1, d, rt.bc);
                    VF df = blend_factor(a ? b.dst_a : b.dst_rgb, c, o, s1, d, rt.bc);
                    // signed normalized: the factors are clamped to [-1, 1] too (GL 4.6 section 17.3.6)
                    if constexpr (is_snorm<F>()) sf = vclamp(sf, splat(-1.0f), splat(1.0f)), df = vclamp(df, splat(-1.0f), splat(1.0f));
                    v[c] = blend_eq(a ? b.eq_a : b.eq_rgb, o[c], sf, d[c], df);
                }
                for (int c = 0; c < 4; ++c) o[c] = v[c];
            }
        }
        if constexpr (kWord8<F>) {
            VU v = unorm(o[0], 255) << kR | unorm(o[1], 255) << 8 | unorm(o[2], 255) << kB | unorm(o[3], 255) << 24;
            if (!rt.full) v = (w & ~ld32(rt.wmask)) | (v & ld32(rt.wmask));
            store_px(px, pitch, mask, v);
            return;
        }
        for (uint32_t l = 0; l < 4; ++l) {
            if (!(mask >> l & 1)) continue;
            const float v[4] = {o[0][l], o[1][l], o[2][l], o[3][l]};
            uint8_t* const d = quad_px(px, pitch, P::kBytes, l);
            if (rt.full) {
                P::pack(v, d);
                continue;
            }
            uint8_t t[16];
            P::pack(v, t);
            for (uint32_t i = 0; i < P::kBytes; ++i) d[i] = static_cast<uint8_t>((d[i] & ~rt.wmask[i]) | (t[i] & rt.wmask[i]));
        }
    }
}

inline uint8_t logic_op(abi::PipeLogicOp op, uint8_t s, uint8_t d) {
    using L = abi::PipeLogicOp;
    switch (op) {
    case L::kClear: return 0;
    case L::kAnd: return s & d;
    case L::kAndReverse: return s & ~d;
    case L::kAndInverted: return ~s & d;
    case L::kNoop: return d;
    case L::kXor: return s ^ d;
    case L::kOr: return s | d;
    case L::kNor: return ~(s | d);
    case L::kEquiv: return ~(s ^ d);
    case L::kInvert: return ~d;
    case L::kOrReverse: return s | ~d;
    case L::kCopyInverted: return ~s;
    case L::kOrInverted: return ~s | d;
    case L::kNand: return ~(s & d);
    case L::kSet: return 0xff;
    default: return s;
    }
}

// Fraction of pixel (x, y) inside an antialiased line (GL 2.1 section 3.4.2): the box filter of the pixel in
// the line's frame against its rectangle; stippling keeps the counter ranges of set pattern bits.
float line_coverage(const Tri& t, const pipe::Raster& rs, int32_t x, int32_t y) {
    const float px = static_cast<float>(x) + 0.5f - t.lx, py = static_cast<float>(y) + 0.5f - t.ly;
    const float c = px * t.ux + py * t.uy, d = py * t.ux - px * t.uy;
    const float across = fm::clamp(fm::min(d + 0.5f, t.lh) - fm::max(d - 0.5f, -t.lh), 0.0f, 1.0f);
    const float lo = fm::max(c - 0.5f, 0.0f), hi = fm::min(c + 0.5f, t.len);
    if (across <= 0.0f || hi <= lo) return 0.0f;
    if (!(rs.flags & abi::kPipeRsLineStipple)) return across * (hi - lo);
    // Pattern bit floor((counter) / factor) over the counter range [lstip + lo, lstip + hi]
    const float fac = static_cast<float>(rs.line_factor);
    float along = 0.0f;
    for (float k = fm::floor((t.lstip + lo) / fac); k * fac < t.lstip + hi; k += 1.0f) {
        const float s0 = fm::max(k * fac, t.lstip + lo), s1 = fm::min((k + 1.0f) * fac, t.lstip + hi);
        const uint32_t bit = static_cast<uint32_t>(static_cast<int64_t>(k) & 15);
        if (rs.line_pattern >> bit & 1u) along += s1 - s0;
    }
    return across * along;
}

// Antialiased point (GL 2.1 section 3.3.2): the coverage ramps from 1 one pixel inside the circle to 0 at its
// edge by the distance of the pixel centre, as Mesa's draw module approximates the area
float point_coverage(const Tri& t, int32_t x, int32_t y) {
    const float dx = static_cast<float>(x) + 0.5f - t.px, dy = static_cast<float>(y) + 0.5f - t.py;
    return fm::clamp(t.psize * 0.5f - fm::sqrt(dx * dx + dy * dy), 0.0f, 1.0f);
}

} // namespace

// Depth words of a driver's encoding (pipe::DepthCodec): the fragment depth rounded to its bits, the stencil in its bits
uint32_t ds_codec_quad(const Ds& ds, int32_t qx, int32_t qy, const float z[4], uint32_t mask, bool front) {
    const pipe::DepthCodec& c = *ds.codec;
    uint8_t* px = ds.z.at(qx, qy);
    uint8_t* sx = ds.separate.base ? ds.separate.at(qx, qy) : nullptr;
    const pipe::Stencil& sf = ds.face[front ? 0 : 1];
    const uint32_t smax = sx ? 255u : (1u << c.s_bits) - 1u, sfield = smax << c.s_shift;
    const uint32_t ref = uint32_t{sf.ref} & smax, smask = uint32_t{sf.mask} & smax, wmask = uint32_t{sf.writemask} & smax;
    uint32_t pass = 0;
    for (uint32_t l = 0; l < 4; ++l) {
        if (!(mask >> l & 1)) continue;
        uint8_t* p = quad_px(px, ds.z.pitch, 4, l);
        uint8_t* sp = sx ? quad_px(sx, ds.separate.pitch, ds.separate.bpp, l) : nullptr;
        const uint32_t word = ld32(p), zs = word & c.mask, zi = c.enc(fm::clamp(z[l], 0.0f, 1.0f)) & c.mask;
        const uint32_t sv = sp ? *sp : c.s_bits ? (word & sfield) >> c.s_shift : 0u;
        if (ds.bounds) {
            const float zb = c.dec(zs);
            if (!(zb >= ds.zmin && zb <= ds.zmax)) continue;
        }
        // fewer stencil bits: an increment above the top saturates, other results keep their low bits
        auto op = [&](PipeStencilOp o) {
            const uint32_t n = stencil_op(o, sv, ref);
            return n > smax ? (n == smax + 1 && o == PipeStencilOp::kIncrSat ? smax : n & smax) : n;
        };
        bool ok = true;
        uint32_t nsv = sv;
        if (ds.stencil && !cmp(sf.func, ref & smask, sv & smask)) nsv = op(sf.fail), ok = false;
        if (ok && ds.test && !(c.ordered ? cmp(ds.zfunc, zi, zs) : cmp(ds.zfunc, c.dec(zi), c.dec(zs)))) {
            if (ds.stencil) nsv = op(sf.zfail);
            ok = false;
        }
        if (ok && ds.stencil) nsv = op(sf.zpass);
        const uint32_t s2 = (sv & ~wmask) | (nsv & wmask);
        if (sp && s2 != sv) *sp = static_cast<uint8_t>(s2);
        uint32_t nw = ok && ds.test && ds.write ? (word & ~c.mask) | zi : word;
        if (!sp && c.s_bits) nw = (nw & ~sfield) | s2 << c.s_shift;
        if (nw != word) st32(p, nw);
        if (ok) pass |= 1u << l;
    }
    return pass;
}

// Logic op on normalized targets: bitwise on the packed values, then the write mask (GL 2.1 section 4.1.10)
void rt_logic(const Rt& rt, uint8_t* px, uint32_t pitch, const ip::Reg& col, const ip::Reg& src1, uint32_t mask) {
    uint8_t src[64];
    Rt full = rt;
    full.full = true;
    rt.store(full, src, 2 * rt.bpp, col, src1, mask);
    for (uint32_t l = 0; l < 4; ++l) {
        if (!(mask >> l & 1)) continue;
        uint8_t* const p = quad_px(px, pitch, rt.bpp, l);
        const uint8_t* const q = src + l * rt.bpp;
        for (uint32_t i = 0; i < rt.bpp; ++i) {
            const uint8_t d = p[i], o = logic_op(rt.blend.logic_op, q[i], d);
            p[i] = static_cast<uint8_t>((d & ~rt.wmask[i]) | (o & rt.wmask[i]));
        }
    }
}

bool select_rt(PipeFmt fmt, bool blend, RtFn& fn, bool& unorm) {
    switch (fmt) {
#define SW_RT_FMT(x)                                                                                                   \
    case PipeFmt::x: fn = blend ? rt_quad<PipeFmt::x, true> : rt_quad<PipeFmt::x, false>, unorm = Px<PipeFmt::x>::kUnorm; return true;
        SW_COLOR_FORMATS(SW_RT_FMT)
#undef SW_RT_FMT
    default: return false;
    }
}

DsFn select_ds(PipeFmt fmt, bool stencil) {
    switch (stencil ? PipeFmt::kNone : fmt) {
    case PipeFmt::kZ24UnormS8Uint: return z_quad<PipeFmt::kZ24UnormS8Uint>;
    case PipeFmt::kZ32Float: return z_quad<PipeFmt::kZ32Float>;
    default: break;
    }
    switch (fmt) {
    case PipeFmt::kZ16Unorm: return ds_quad<PipeFmt::kZ16Unorm>;
    case PipeFmt::kZ24UnormS8Uint: return ds_quad<PipeFmt::kZ24UnormS8Uint>;
    case PipeFmt::kZ32Float: return ds_quad<PipeFmt::kZ32Float>;
    case PipeFmt::kZ32FloatS8X24Uint: return ds_quad<PipeFmt::kZ32FloatS8X24Uint>;
    default: return nullptr;
    }
}

// Usable extent of a surface: clipped to kMaxDim and to the rows that fit its Mem range.
bool surface_extent(const pipe::Surface& s, uint64_t vram_size, uint32_t bpp, int32_t& w, int32_t& h) {
    if (!s.valid() || !s.width || !s.height || s.mem.vram >= vram_size || !bpp) return false;
    const uint64_t size = s.mem.size < vram_size - s.mem.vram ? s.mem.size : vram_size - s.mem.vram;
    uint64_t ww = s.width < uint32_t{kMaxDim} ? s.width : kMaxDim;
    if (uint64_t{s.pitch} < ww * bpp && !s.tile_view) ww = s.pitch / bpp;
    if (!ww || size < ww * bpp) return false;
    uint64_t rows = 1, hh = s.height < uint32_t{kMaxDim} ? s.height : kMaxDim;
    while (rows < hh && rows * s.pitch + ww * bpp <= size) ++rows; // bounded by kMaxDim
    w = static_cast<int32_t>(ww), h = static_cast<int32_t>(rows);
    return true;
}

// ---------------------------------------------------------------------------------------------
// Rasterization: spans of 2x2 quads, exact edge functions, top-left rule

void Ctx::prim_setup(const Tri& t) {
    float* pl = planes.data();
    varying = need_w;
    for (const FsIn& in : fins) {
        ip::Reg r;
        if (in.kind == kFsVary) {
            const uint32_t off = t.front ? in.off : in.off_back;
            ip::Reg* const reg = fsm.in(in.reg);
            for (uint32_t c = 0; c < 4; ++c, pl += 3) {
                const float a0 = t.a[0][off + c];
                pl[0] = a0, pl[1] = t.a[1][off + c] - a0, pl[2] = t.a[2][off + c] - a0;
                if (pl[1] != 0.0f || pl[2] != 0.0f) {
                    varying = true;
                    continue;
                }
                const VF v = splat(a0);
                for (uint32_t g = 0; g < ip::kGroups; ++g) __builtin_memcpy(reg[g].v[c], &v, 16);
            }
            continue;
        } else if (in.kind == kFsFlat) {
            const uint32_t off = t.front ? in.off : in.off_back;
            for (uint32_t c = 0; c < 4; ++c) {
                uint32_t v;
                __builtin_memcpy(&v, t.flat + off + c, 4);
                r.v[c][0] = r.v[c][1] = r.v[c][2] = r.v[c][3] = v;
            }
        } else if (in.kind == kFsFrontFace || in.kind == kFsPrimId || in.kind == kFsLayer || in.kind == kFsView) {
            const uint32_t v = in.kind == kFsPrimId ? prim_id : in.kind == kFsLayer ? cur_layer : in.kind == kFsView ? cur_view : t.front ? ~0u : 0u;
            for (uint32_t c = 0; c < 4; ++c) r.v[c][0] = r.v[c][1] = r.v[c][2] = r.v[c][3] = v;
        } else {
            continue;
        }
        for (uint32_t g = 0; g < ip::kGroups; ++g) *fsm.in(in.reg, 0, g) = r;
    }
}

// The pass draws at the position of its sample, which is also the centroid of the samples it covers
void Ctx::interp(shader::Op op, uint32_t input, const ip::Reg* at, ip::Reg* dst) const {
    const FsIn* in = nullptr;
    for (const FsIn& i : fins)
        if (i.reg == input) in = &i;
    if (!in || in->kind != kFsVary || !at) return;
    const float* pl = planes.data() + in->plane;
    const uint32_t g = fsm.group();
    for (uint32_t l = 0; l < 4; ++l) {
        float dx = -msx, dy = -msy;
        if (op == shader::Op::kInterpO) {
            dx += f(at->v[0][l]), dy += fc.scale < 0.0f ? -f(at->v[1][l]) : f(at->v[1][l]);
        } else if (ms) {
            const float* p = pipe::sample_positions(nsamples)[at->v[0][l] & (nsamples - 1)];
            dx += p[0] - 0.5f, dy += p[1] - 0.5f;
        }
        float w1 = frags.b1[g][l] + dx * qs->b1x + dy * qs->b1y, w2 = frags.b2[g][l] + dx * qs->b2x + dy * qs->b2y;
        if (!in->np) {
            const float l1 = w1 * qs->q1, l2 = w2 * qs->q2, is = 1.0f / ((1.0f - w1 - w2) * qs->q0 + l1 + l2);
            w1 = l1 * is, w2 = l2 * is;
        }
        for (uint32_t c = 0; c < 4; ++c) dst->v[c][l] = u(pl[3 * c] + w1 * pl[3 * c + 1] + w2 * pl[3 * c + 2]);
    }
}

void Ctx::raster(Tri& t) {
    int64_t area = int64_t{t.X[1] - t.X[0]} * (t.Y[2] - t.Y[0]) - int64_t{t.X[2] - t.X[0]} * (t.Y[1] - t.Y[0]);
    if (!area) return;
    if (area < 0) {
        auto sw = [](auto& x, auto& y) {
            const auto tmp = x;
            x = y, y = tmp;
        };
        sw(t.X[1], t.X[2]), sw(t.Y[1], t.Y[2]), sw(t.z[1], t.z[2]), sw(t.q[1], t.q[2]), sw(t.a[1], t.a[2]);
        area = -area;
    }
    const Rect32& rc = *t.rect;
    int32_t minx = t.X[0], maxx = t.X[0], miny = t.Y[0], maxy = t.Y[0];
    for (int k = 1; k < 3; ++k) {
        minx = t.X[k] < minx ? t.X[k] : minx, maxx = t.X[k] > maxx ? t.X[k] : maxx;
        miny = t.Y[k] < miny ? t.Y[k] : miny, maxy = t.Y[k] > maxy ? t.Y[k] : maxy;
    }
    int32_t px0 = (minx - kHalf + kSub - 1) >> kSubBits, px1 = (maxx - kHalf) >> kSubBits;
    int32_t py0 = (miny - kHalf + kSub - 1) >> kSubBits, py1 = (maxy - kHalf) >> kSubBits;
    px0 = px0 > rc.x0 ? px0 : rc.x0, py0 = py0 > rc.y0 ? py0 : rc.y0;
    px1 = px1 < rc.x1 - 1 ? px1 : rc.x1 - 1, py1 = py1 < rc.y1 - 1 ? py1 : rc.y1 - 1;
    if (px0 > px1 || py0 > py1) return;

    // Edge functions in double: integers below 2^53 are exact, and 32-bit targets have no fast int64 conversion
    typedef double VD __attribute__((vector_size(32)));
    typedef int64_t VL __attribute__((vector_size(32)));
    double sxs[3], sys[3], e0[3], thr[3], isx[3];
    VD step[3];
    const int32_t ox = px0 & ~1, oy = py0 & ~1;
    for (int k = 0; k < 3; ++k) {
        const int a = k, b = (k + 1) % 3;
        const int32_t dx = t.X[b] - t.X[a], dy = t.Y[b] - t.Y[a];
        thr[k] = (dy < 0 || (dy == 0 && dx > 0)) ? 0.0 : 1.0;
        // aliased lines: a sample on an edge is in when the edge's inward normal points along the major direction
        // (the limit of the ends moved back along it: the first column in, the last out), else top-left decides
        if (t.kind == kPrimLine && !t.aa && !t.lback) {
            const int64_t d = t.ymajor ? int64_t{dx} * (t.ldy > 0.0f ? 1 : -1) : -int64_t{dy} * (t.ldx > 0.0f ? 1 : -1);
            if (d) thr[k] = d > 0 ? 0.0 : 1.0;
        }
        sxs[k] = -double(dy) * kSub, sys[k] = double(dx) * kSub, isx[k] = dy ? 1.0 / sxs[k] : 0.0;
        e0[k] = double(dx) * ((oy << kSubBits) + kHalf - t.Y[a]) - double(dy) * ((ox << kSubBits) + kHalf - t.X[a]);
        step[k] = VD{0.0, sxs[k], sys[k], sxs[k] + sys[k]};
    }
    prim_setup(t);
    Setup s;
    {
        const double dz1 = double{t.z[1]} - t.z[0], dz2 = double{t.z[2]} - t.z[0], ia = 1.0 / double(area);
        s.z0 = t.z[0] + double{t.offset} + (e0[2] * dz1 + e0[0] * dz2) * ia;
        s.zdx = (sxs[2] * dz1 + sxs[0] * dz2) * ia, s.zdy = (sys[2] * dz1 + sys[0] * dz2) * ia;
        s.zx0 = ox, s.zy0 = oy, s.zclamp = t.offset != 0.0f;
    }
    s.q0 = t.q[0], s.q1 = t.q[1], s.q2 = t.q[2];
    const float inv = 1.0f / fm::i64f(area);
    s.b1x = float(sxs[2]) * inv, s.b1y = float(sys[2]) * inv, s.b2x = float(sxs[0]) * inv, s.b2y = float(sys[0]) * inv;

    // Quad positions below are relative to ox. The span that any edge allows and the part of it inside all edges
    // come from divisions with a margin: quads outside of that part take the exact test.
    constexpr double kMargin = 1.0 / 64;
    const double xmax = px1 - ox;

    auto run_band = [&](int32_t y_start, int32_t y_end, ip::Machine& wf, Frags& wfrags, bool is_main) {
        for (int32_t qy = y_start; qy <= y_end; qy += 2) {
            const uint32_t ym = (qy >= py0 ? 0x3u : 0u) | (qy + 1 <= py1 ? 0xcu : 0u);
            double lo = 0.0, hi = xmax, ilo = 0.0, ihi = xmax;
            VD row[3];
            for (int k = 0; k < 3; ++k) {
                const double c = e0[k] + (qy - oy) * sys[k], d = thr[k] - c, up = sys[k] > 0 ? sys[k] : 0.0, dn = sys[k] < 0 ? sys[k] : 0.0;
                row[k] = c + step[k];
                if (isx[k] > 0) {
                    const double any = (d - up) * isx[k] - 1.0 - kMargin, all = (d - dn) * isx[k] + kMargin;
                    lo = any > lo ? any : lo, ilo = all > ilo ? all : ilo;
                } else if (isx[k] < 0) {
                    const double any = (d - up) * isx[k] + kMargin, all = (d - dn) * isx[k] - 1.0 - kMargin;
                    hi = any < hi ? any : hi, ihi = all < ihi ? all : ihi;
                } else if (c + up < thr[k]) {
                    hi = -1.0;
                } else if (c + dn < thr[k]) {
                    ihi = -1.0;
                }
            }
            if (lo > hi) continue;
            const int32_t x0 = int32_t(lo) & ~1, x1 = int32_t(hi), i1 = ihi < 0 ? -1 : int32_t(ihi), i0 = ilo > xmax ? x1 + 1 : int32_t(fm::trunc_d(ilo)) + 1;
            // Count spans outside the inner fragment loop. Small draws never
            // need to call the server or read a clock.
            if (is_main && progress && (raster_pixels += 2u * (x1 - x0 + 1)) >= (1u << 19)) {
                progress();
                raster_pixels = 0;
            }
            for (int32_t x = x0; x <= x1; x += 2) {
                const int32_t qx = ox + x;
                uint32_t cov = ((qx >= px0 ? 0x5u : 0u) | (qx + 1 <= px1 ? 0xau : 0u)) & ym;
                const VD e0x = row[0] + x * sxs[0], e2x = row[2] + x * sxs[2];
                if (x < i0 || x > i1) {
                    const VL in = (e0x >= thr[0]) & (row[1] + x * sxs[1] >= thr[1]) & (e2x >= thr[2]);
                    cov &= vbits(__builtin_convertvector(in, VI));
                    if (!cov) continue;
                }
                const VF b1 = __builtin_convertvector(e2x, VF) * inv, b2 = __builtin_convertvector(e0x, VF) * inv;
                if (is_main) quad(t, s, qx, qy, cov, b1, b2);
                else quad_w(t, s, qx, qy, cov, b1, b2, wf, wfrags);
            }
        }
        if (wfrags.n) {
            if (is_main) flush(t, s);
            else flush_w(t, s, wf, wfrags);
        }
    };

    // SMP band-parallel rasterization via persistent worker pool: disjoint 2-pixel-aligned Y bands
    // eliminate all framebuffer/depth-buffer races with ~1 us dispatch latency.
    const int32_t nt = sw_pool::ncpus();
    const int32_t n_qrows = ((py1 - oy) >> 1) + 1;
    const bool can_smp = nt > 1 && n_qrows >= 16 && (px1 - px0 + 1) >= 32 && !progress && !samples && !fs_count && (!fsp || !ip::info(fsp).stores);
    if (!can_smp) {
        run_band(oy, py1, fsm, frags, true);
        return;
    }

    struct WorkerInterpCtx {
        const Ctx* ctx;
        const Setup* qs;
        const Frags* frags;
        const ip::Machine* fsm;
    };
    auto worker_interp_fn = [](void* user, shader::Op op, uint32_t input, const ip::Reg* at, ip::Reg* dst) {
        const auto& w = *static_cast<const WorkerInterpCtx*>(user);
        const Ctx& c = *w.ctx;
        const FsIn* in = nullptr;
        for (const FsIn& i : c.fins)
            if (i.reg == input) in = &i;
        if (!in || in->kind != kFsVary || !at) return;
        const float* pl = c.planes.data() + in->plane;
        const uint32_t g = w.fsm->group();
        for (uint32_t l = 0; l < 4; ++l) {
            float dx = -c.msx, dy = -c.msy;
            if (op == shader::Op::kInterpO) {
                dx += f(at->v[0][l]), dy += c.fc.scale < 0.0f ? -f(at->v[1][l]) : f(at->v[1][l]);
            } else if (c.ms) {
                const float* p = pipe::sample_positions(c.nsamples)[at->v[0][l] & (c.nsamples - 1)];
                dx += p[0] - 0.5f, dy += p[1] - 0.5f;
            }
            float w1 = w.frags->b1[g][l] + dx * w.qs->b1x + dy * w.qs->b1y;
            float w2 = w.frags->b2[g][l] + dx * w.qs->b2x + dy * w.qs->b2y;
            if (!in->np) {
                const float l1 = w1 * w.qs->q1, l2 = w2 * w.qs->q2, is = 1.0f / ((1.0f - w1 - w2) * w.qs->q0 + l1 + l2);
                w1 = l1 * is, w2 = l2 * is;
            }
            for (uint32_t comp = 0; comp < 4; ++comp) dst->v[comp][l] = u(pl[3 * comp] + w1 * pl[3 * comp + 1] + w2 * pl[3 * comp + 2]);
        }
    };

    // Reuse persistent worker Machines across triangles in the same draw (avoids per-triangle uni_ copy).
    static ip::Machine pool_wf[sw_pool::kMaxThreads];
    static uint64_t pool_gen[sw_pool::kMaxThreads];
    sw_pool::parallel(nt, [&](int tid) {
        const int32_t r0 = (tid * n_qrows) / nt;
        const int32_t r1 = ((tid + 1) * n_qrows) / nt - 1;
        if (r0 > r1) return;
        const int32_t by0 = oy + 2 * r0;
        const int32_t by1 = oy + 2 * r1;
        if (tid == 0) {
            run_band(by0, by1, fsm, frags, true);
            return;
        }
        Frags wfrags{};
        ip::Machine& wf = pool_wf[tid];
        bool ok = !fsp;
        if (fsp) {
            if (pool_gen[tid] == draw_gen) {
                wf.sync_inputs_from(fsm);
                ok = true;
            } else if (wf.clone_from(fsm)) {
                pool_gen[tid] = draw_gen;
                ok = true;
            }
        }
        if (ok) {
            WorkerInterpCtx ictx{this, &s, &wfrags, &wf};
            if (fsp) wf.set_interp(worker_interp_fn, &ictx);
            run_band(by0, by1, wf, wfrags, false);
        }
    });
}

// Depth is clamped for the test and the buffer only, gl_FragCoord.z is not (GL 4.6 section 17.3.6)
uint32_t Ctx::depth_stencil(const float* z, int32_t qx, int32_t qy, uint32_t mask, bool front) const {
    const auto& vp = views[cur_view];
    if (ds_clamped_01 && vp.zlo == 0.0f && vp.zhi == 1.0f) return ds.quad(ds, qx, qy, z, mask, front);
    alignas(16) float in[4];
    VF v;
    __builtin_memcpy(&v, z, 16);
    v = vclamp(v, splat(vp.zlo), splat(vp.zhi));
    __builtin_memcpy(in, &v, 16);
    return ds.quad(ds, qx, qy, in, mask, front);
}

// Coverage of a quad by smooth points and lines and the stipples (GL 2.1 sections 3.4.2, 3.5.6): the line counter
// counts fragments along the major axis
uint32_t Ctx::coverage(const Tri& t, int32_t qx, int32_t qy, uint32_t cov, float* aa_cov) const {
    const pipe::Raster& rs = st->rs;
    if (t.aa) {
        for (uint32_t l = 0; l < 4; ++l)
            if (aa_cov[l] = 1.0f; cov >> l & 1 && !(aa_cov[l] = t.kind == kPrimPoint ? point_coverage(t, qx + int32_t(l & 1), qy + int32_t(l >> 1))
                                                                   : line_coverage(t, rs, qx + int32_t(l & 1), qy + int32_t(l >> 1))))
                cov &= ~(1u << l);
    } else if (t.round) {
        const float r2 = t.psize * t.psize * 0.25f;
        for (uint32_t l = 0; l < 4; ++l) {
            const float dx = static_cast<float>(qx + int32_t(l & 1)) + 0.5f - t.px, dy = static_cast<float>(qy + int32_t(l >> 1)) + 0.5f - t.py;
            if (!(dx * dx + dy * dy <= r2)) cov &= ~(1u << l);
        }
    } else if (t.kind == kPrimLine && (rs.flags & abi::kPipeRsLineStipple)) {
        for (uint32_t l = 0; l < 4; ++l) {
            const int32_t k = t.ymajor ? qy + int32_t(l >> 1) : qx + int32_t(l & 1);
            const uint32_t i = t.lcount + static_cast<uint32_t>((k - t.lfirst) * t.lstep);
            if (!(rs.line_pattern >> ((i / rs.line_factor) & 15) & 1)) cov &= ~(1u << l);
        }
    } else if (t.kind == kPrimTri && (rs.flags & abi::kPipeRsPolyStipple)) {
        for (uint32_t l = 0; l < 4; ++l) {
            const int32_t x = qx + int32_t(l & 1), y = qy + int32_t(l >> 1), gy = fc_lower ? fbh - 1 - y : y;
            if (!(rs.poly_stipple[gy & 31] >> (31 - (x & 31)) & 1)) cov &= ~(1u << l);
        }
    }
    return cov;
}

// Depth of the four pixels of a quad
static VF quad_z(const Setup& s, int32_t qx, int32_t qy) {
    const double z = s.z0 + (qx - s.zx0) * s.zdx + (qy - s.zy0) * s.zdy;
    const double dx = s.zdx, dy = s.zdy;
    return VF{float(z), float(z + dx), float(z + dy), float(z + dx + dy)};
}

// Coverage and the early tests of a quad
void Ctx::quad(const Tri& t, const Setup& s, int32_t qx, int32_t qy, uint32_t cov, VF b1, VF b2) {
    if (!(cov = coverage(t, qx, qy, cov, frags.aa[frags.n]))) return;
    const uint32_t g = frags.n;
    float* const z = frags.z[g];
    VF zv = quad_z(s, qx, qy);
    if (s.zclamp) zv = vclamp(zv, splat(0.0f), splat(1.0f));
    __builtin_memcpy(z, &zv, 16);
    uint32_t mask = cov;
    if (early && !(mask = depth_stencil(z, qx, qy, mask, t.front))) return;
    if (samples && (count_early || !fsp)) *samples += static_cast<uint32_t>(__builtin_popcount(mask));
    if (!fsp) return;
    __builtin_memcpy(frags.b1[g], &b1, 16), __builtin_memcpy(frags.b2[g], &b2, 16);
    frags.x[g] = qx, frags.y[g] = qy, frags.mask |= mask << (ip::kLanes * g);
    if (++frags.n == ip::kGroups) flush(t, s);
}

// Shades the waiting quads and writes them to the targets (shared by main thread and SMP workers).
void Ctx::flush_impl(const Tri& t, const Setup& s, ip::Machine& wf, Frags& wfrags, bool is_main) {
    const uint32_t n = wfrags.n;
    uint32_t live = wfrags.mask;
    wfrags.n = wfrags.mask = 0;
    alignas(16) float wi[ip::kGroups][4];
    const bool affine = s.q0 == s.q1 && s.q1 == s.q2 && s.q0 > 0.0f && s.q0 < 1e30f;
    const InterpFn ifn = affine && interp_fn_affine ? interp_fn_affine : interp_fn;
    bool jit_interped = false;
    if (varying && ifn) {
        ip::Reg* dst_regs[32];
        for (uint32_t k = 0; k < interp_nv; ++k) dst_regs[k] = wf.in(interp_reg[k]);
        InterpArgs ia{&wfrags.b1[0][0], &wfrags.b2[0][0], &wi[0][0], planes.data(), dst_regs, s.q0, s.q1, s.q2, n};
        ifn(&ia);
        jit_interped = true;
    }
    if (!jit_interped || has_special_fins) {
        VF b1[ip::kGroups], b2[ip::kGroups], p1[ip::kGroups], p2[ip::kGroups];
        const VF vq0 = splat(s.q0);
        for (uint32_t g = 0; g < n && varying && !jit_interped; ++g) {
            __builtin_memcpy(&b1[g], wfrags.b1[g], 16), __builtin_memcpy(&b2[g], wfrags.b2[g], 16);
            if (affine) {
                p1[g] = b1[g], p2[g] = b2[g];
                __builtin_memcpy(wi[g], &vq0, 16);
            } else {
                const VF l1 = b1[g] * s.q1, l2 = b2[g] * s.q2, sum = (1.0f - b1[g] - b2[g]) * s.q0 + l1 + l2, is = 1.0f / sum;
                p1[g] = l1 * is, p2[g] = l2 * is;
                __builtin_memcpy(wi[g], &sum, 16);
            }
        }
        const float* pl = planes.data();
        for (const FsIn& in : fins) {
            ip::Reg* const r = wf.in(in.reg);
            switch (in.kind) {
            case kFsVary: {
                if (jit_interped) {
                    pl += 12;
                    break;
                }
                const VF* w1 = in.np ? b1 : p1;
                const VF* w2 = in.np ? b2 : p2;
                for (uint32_t c = 0; c < 4; ++c, pl += 3)
                    for (uint32_t g = 0; g < n && (pl[1] != 0.0f || pl[2] != 0.0f); ++g) { // else set with the primitive
                        const VF v = pl[0] + w1[g] * pl[1] + w2[g] * pl[2];
                        __builtin_memcpy(r[g].v[c], &v, 16);
                    }
                break;
            }
            case kFsFragCoord:
                for (uint32_t k = 0; k < n * ip::kLanes; ++k) {
                    const uint32_t g = k / ip::kLanes, l = k % ip::kLanes;
                    const float y = static_cast<float>(wfrags.y[g] + int32_t(l >> 1)) + 0.5f + (per_sample ? msy : 0.0f);
                    r[g].v[0][l] = u(static_cast<float>(wfrags.x[g] + int32_t(l & 1)) + 0.5f + (per_sample ? msx : 0.0f));
                    r[g].v[1][l] = u(fc.scale * y + fc.offset);
                    r[g].v[2][l] = u(wfrags.z[g][l]), r[g].v[3][l] = u(wi[g][l]);
                }
                break;
            case kFsHelper:
                for (uint32_t k = 0; k < n * ip::kLanes; ++k)
                    for (auto& c : r[k / ip::kLanes].v) c[k % ip::kLanes] = live >> k & 1 ? 0u : ~0u;
                break;
            case kFsPointCoord:
                for (uint32_t k = 0; k < n * ip::kLanes; ++k) {
                    const uint32_t g = k / ip::kLanes, l = k % ip::kLanes;
                    float ps = 0.0f, pt = 0.0f;
                    if (t.kind == kPrimPoint) {
                        ps = 0.5f + (static_cast<float>(wfrags.x[g] + int32_t(l & 1)) + 0.5f - t.px) / t.psize;
                        pt = 0.5f + (static_cast<float>(wfrags.y[g] + int32_t(l >> 1)) + 0.5f - t.py) / t.psize;
                        if (pc_lower) pt = 1.0f - pt;
                    }
                    r[g].v[0][l] = u(ps), r[g].v[1][l] = u(pt), r[g].v[2][l] = 0, r[g].v[3][l] = u(1.0f);
                }
                break;
            default: break;
            }
        }
    }
    if (is_main) {
        qs = &s;
        mem[1].writers = live;
        if (fs_count) *fs_count += static_cast<uint32_t>(__builtin_popcount(live));
    }
    if (!fs_pass) live &= wf.run(fs_all ? (1u << n * ip::kLanes) - 1 : live, true);
    if (nrt == 1 && !t.aa && smask == kNone && ms_alpha < 0.0f && depth_out == kNone && (!ds_on || early) && !samples && !st->ms.alpha_to_one) {
        const Rt& r = rt[0];
        const uint32_t out_reg = r.out;
        const bool has_src1 = src1 != kNone;
        if (r.group && live) {
            const ip::Reg* cols = &fs_out_w(wf, out_reg, 0);
            r.group(r, wfrags.x, wfrags.y, cols, has_src1 ? &fs_out_w(wf, src1, 0) : cols, live, n);
            return;
        }
        for (uint32_t g = 0; g < n; ++g) {
            if (const uint32_t mask = live >> (ip::kLanes * g) & ip::kAllLanes) {
                const ip::Reg& col = fs_out_w(wf, out_reg, g);
                r.quad(r, r.base + uint64_t(wfrags.y[g]) * r.pitch + uint64_t(wfrags.x[g]) * r.bpp, r.pitch, col,
                       has_src1 ? fs_out_w(wf, src1, g) : col, mask);
            }
        }
        return;
    }
    for (uint32_t g = 0; g < n; ++g)
        if (const uint32_t mask = live >> (ip::kLanes * g) & ip::kAllLanes) output_impl(t, g, mask, wf, wfrags, is_main);
}

// Late tests and target writes of shaded quad g
void Ctx::output_impl(const Tri& t, uint32_t g, uint32_t mask, ip::Machine& wf, Frags& wfrags, bool is_main) {
    const int32_t qx = wfrags.x[g], qy = wfrags.y[g];
    float* const z = wfrags.z[g];
    // Antialiased lines and points multiply the fragment alpha by the coverage, once per colour output, before alpha to
    // coverage reads it (GL 4.6 sections 17.1 and 17.3.1)
    if (t.aa)
        for (uint32_t i = 0; i <= nrt; ++i) { // the outputs, then colour 0 when no target takes it
            const uint32_t o = i < nrt ? rt[i].out : color0;
            bool seen = o == kNone;
            for (uint32_t j = 0; j < i && j < nrt; ++j) seen = seen || rt[j].out == o;
            if (seen) continue;
            ip::Reg& c = fs_out_w(wf, o, g);
            for (uint32_t l = 0; l < 4; ++l) c.v[3][l] = u(f(c.v[3][l]) * wfrags.aa[g][l]);
        }
    if (smask != kNone)
        for (uint32_t l = 0; l < 4; ++l)
            if (!(fs_out_w(wf, smask, g).v[0][l] >> sample & 1)) mask &= ~(1u << l);
    if (ms_alpha >= 0.0f && color0 != kNone)
        for (uint32_t l = 0; l < 4; ++l)
            if (!(f(fs_out_w(wf, color0, g).v[3][l]) >= ms_alpha)) mask &= ~(1u << l);
    if (!mask) return;
    if (depth_out != kNone) {
        const ip::Reg& d = fs_out_w(wf, depth_out, g);
        for (uint32_t l = 0; l < 4; ++l) z[l] = f(d.v[0][l]);
    }
    if (ds_on && !early && !(mask = depth_stencil(z, qx, qy, mask, t.front))) return;
    if (is_main && samples && !count_early) *samples += static_cast<uint32_t>(__builtin_popcount(mask));
    if (st->ms.alpha_to_one)
        for (uint32_t i = 0; i < nrt; ++i)
            for (uint32_t l = 0; l < 4; ++l) fs_out_w(wf, rt[i].out, g).v[3][l] = u(1.0f);
    if (st->ms.alpha_to_one && src1 != kNone)
        for (uint32_t& a : fs_out_w(wf, src1, g).v[3]) a = u(1.0f);
    for (uint32_t i = 0; i < nrt; ++i) {
        const Rt& r = rt[i];
        r.quad(r, r.base + uint64_t(qy) * r.pitch + uint64_t(qx) * r.bpp, r.pitch, fs_out_w(wf, r.out, g),
               src1 != kNone ? fs_out_w(wf, src1, g) : fs_out_w(wf, r.out, g), mask);
    }
}

void Ctx::quad_w(const Tri& t, const Setup& s, int32_t qx, int32_t qy, uint32_t cov, VF b1, VF b2, ip::Machine& wf, Frags& wfrags) const {
    if (!(cov = coverage(t, qx, qy, cov, wfrags.aa[wfrags.n]))) return;
    const uint32_t g = wfrags.n;
    float* const z = wfrags.z[g];
    VF zv = quad_z(s, qx, qy);
    if (s.zclamp) zv = vclamp(zv, splat(0.0f), splat(1.0f));
    __builtin_memcpy(z, &zv, 16);
    uint32_t mask = cov;
    if (early && !(mask = depth_stencil(z, qx, qy, mask, t.front))) return;
    if (!fsp) return;
    __builtin_memcpy(wfrags.b1[g], &b1, 16), __builtin_memcpy(wfrags.b2[g], &b2, 16);
    wfrags.x[g] = qx, wfrags.y[g] = qy, wfrags.mask |= mask << (ip::kLanes * g);
    if (++wfrags.n == ip::kGroups) flush_w(t, s, wf, wfrags);
}

} // namespace gpu::sw::detail
