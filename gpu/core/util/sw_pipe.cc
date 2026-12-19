// Software execution of the programmable pipeline: vertex fetch, assembly, clipping, rasterization, fragment ops
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "core/util/sw_pipe.h"
#include "core/mem.h"
#include "core/shader/fmath.h"
#include "core/shader/interp.h"
#include "core/util/sw_fmt.h"
#include "core/util/sw_mem.h"
#include "core/util/sw_tex.h"
#include "core/util/sw_tess.h"

namespace gpu::sw {

struct Shader {
    shader::interp::Program* prog;
};

namespace {

namespace fm = gpu::fmath;
namespace ip = gpu::shader::interp;
using abi::PipeBlendEq;
using abi::PipeBlendFactor;
using abi::PipeCompare;
using abi::PipePolyMode;
using abi::PipePrim;
using abi::PipeStencilOp;
using shader::Interp;
using shader::Sem;

// Window coordinates are snapped to 1/256 pixel; the guard band keeps x/y clipping rare and
// all edge function products below 2^53.
constexpr int32_t kSubBits = 8, kSub = 1 << kSubBits, kHalf = kSub / 2;
constexpr float kGuard = 65536.0f, kCoordClamp = 131072.0f, kMaxWide = 4096.0f;
constexpr float kWMin = 1e-30f;
constexpr int32_t kMaxDim = 16384;
constexpr uint32_t kBatch = 1024, kHistory = 10, kHashBits = 11;
constexpr uint32_t kCarry = 3 + kHistory + shader::kMaxPatchVertices;
constexpr uint32_t kGsRing = 4, kGsBase = 2 * kCarry + kBatch; // slots of the last vertices a geometry shader emitted
constexpr uint32_t kTessBase = kGsBase + kGsRing; // then the vertices of the domain points of a patch
constexpr uint32_t kNone = 0xffffffffu;
constexpr uint64_t kCodeKilled = 1ull << 63;
constexpr uint32_t kPlaneW = 6, kPlaneUser = 8;

inline float f(uint32_t u) { return fm::from_bits(u); }
inline uint32_t u(float v) { return fm::bits(v); }

struct Vtx {
    float clip[4];
    float win[4]; // window x, y, z and 1/w (valid when w > 0)
    uint64_t code;
    float psize;
    uint32_t edge; // kPipeSetEdgeFlags: the edge from this vertex is a boundary edge
    uint32_t layer, view;
};
static_assert(sizeof(Vtx) == 56);
constexpr uint32_t kHdr = sizeof(Vtx) / 4;
inline float* attr(Vtx* v) { return reinterpret_cast<float*>(v + 1); }
inline const float* attr(const Vtx* v) { return reinterpret_cast<const float*>(v + 1); }

struct Rect32 {
    int32_t x0, y0, x1, y1; // exclusive x1 / y1
};

enum : uint8_t { kInFetch, kInConst, kInVertexId, kInInstanceId };
struct VsIn {
    uint32_t reg;
    uint8_t kind;
    PipeFmt fmt;
    const uint8_t* base;
    uint64_t size;
    uint32_t offset, stride, divisor;
    uint32_t value[4];
};

enum : uint8_t { kOutPos, kOutPsize, kOutLayer, kOutView, kOutAttr };
struct VsOut {
    uint32_t reg;
    uint8_t kind;
    uint32_t dst[4]; // attribute offsets per component (kNone = unused)
};

enum : uint8_t { kFsVary, kFsFlat, kFsFragCoord, kFsFrontFace, kFsPointCoord, kFsPrimId, kFsLayer, kFsView, kFsSamplePos, kFsHelper, kFsConst };
struct FsIn {
    uint32_t reg;
    uint8_t kind;
    bool np;      // noperspective
    uint32_t off, off_back;
    uint32_t plane = 0; // of Ctx::planes
};

enum : uint8_t { kPrimTri, kPrimLine, kPrimPoint };
struct Tri {
    int32_t X[3], Y[3];
    float z[3], q[3];
    const float* a[3];
    const float* flat;
    bool front;
    uint8_t kind;
    float offset;
    float px, py, psize;
    const Rect32* rect;
    float lx, ly;       // line start (window) and stipple counter there
    uint32_t lcount;
    bool ymajor;
    bool aa = false;    // antialiased line or point: coverage from the line rectangle or the point circle
    float ux, uy, len, lh, lstip; // unit direction, length, half width, stipple distance at the start
};

struct Rt;
// Writes the pixels `mask` of a quad at px, its rows `pitch` bytes apart
using RtFn = void (*)(const Rt& rt, uint8_t* px, uint32_t pitch, const ip::Reg& col, const ip::Reg& src1, uint32_t mask);
struct Rt {
    uint8_t *base, *base0; // of the layer drawn to, of the first
    uint64_t layer_stride;
    uint32_t pitch, bpp, out;
    RtFn quad;
    pipe::Blend blend;
    float bc[4];
    bool full;
    uint8_t wmask[16];
    RtFn store; // logic op: packs the fragment colour before combining it with the framebuffer bits
};

// Offset of the stencil in a texel
uint32_t stencil_byte(PipeFmt f) { return f == PipeFmt::kZ32FloatS8X24Uint ? 4u : 3u; }

struct Ds;
using DsFn = uint32_t (*)(const Ds& ds, int32_t qx, int32_t qy, const float z[4], uint32_t mask, bool front);
struct DsPlane {
    uint8_t *base, *base0;
    uint64_t layer_stride;
    uint32_t pitch, bpp;
    uint8_t* at(int32_t x, int32_t y) const { return base + uint64_t(y) * pitch + uint64_t(x) * bpp; }
};
struct Ds {
    DsPlane z, separate;
    bool test, write, stencil, bounds;
    PipeCompare zfunc;
    float zmin, zmax;
    pipe::Stencil face[2]; // front, back
    DsFn quad;
};

// ---------------------------------------------------------------------------------------------
// Fragment operations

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
            VF v[4];
            for (int c = 0; c < 4; ++c) {
                const bool a = c == 3;
                const VF sf = blend_factor(a ? b.src_a : b.src_rgb, c, o, s1, d, rt.bc);
                const VF df = blend_factor(a ? b.dst_a : b.dst_rgb, c, o, s1, d, rt.bc);
                v[c] = blend_eq(a ? b.eq_a : b.eq_rgb, o[c], sf, d[c], df);
            }
            for (int c = 0; c < 4; ++c) o[c] = v[c];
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

DsFn select_ds(PipeFmt fmt, bool stencil = true) {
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
    if (uint64_t{s.pitch} < ww * bpp) ww = s.pitch / bpp;
    if (!ww || size < ww * bpp) return false;
    uint64_t rows = 1, hh = s.height < uint32_t{kMaxDim} ? s.height : kMaxDim;
    while (rows < hh && rows * s.pitch + ww * bpp <= size) ++rows; // bounded by kMaxDim
    w = static_cast<int32_t>(ww), h = static_cast<int32_t>(rows);
    return true;
}

// ---------------------------------------------------------------------------------------------

struct HashEnt {
    uint32_t key, slot, gen;
};

// Quads of one primitive that wait for shading: no two cover the same pixel, so they run together
struct Frags {
    uint32_t n = 0, mask = 0; // quads, lanes to shade
    int32_t x[ip::kGroups], y[ip::kGroups];
    alignas(16) float b1[ip::kGroups][4], b2[ip::kGroups][4], z[ip::kGroups][4], aa[ip::kGroups][4];
};

struct Setup {
    float z0, dz1, dz2, q0, q1, q2;
    float b1x, b1y, b2x, b2y; // barycentric steps of a pixel
};

// Viewport transform, guard band planes in NDC and render areas of one viewport index
struct View {
    bool on = false;
    float sx = 0, cx = 0, sy = 0, cy = 0, sz = 0, cz = 0, gxlo = 0, gxhi = 0, gylo = 0, gyhi = 0, zlo = 0, zhi = 1;
    Rect32 tri{}, line{}, point{};
};

struct Ctx {
    RasterBatch* batch = nullptr;
    GeomBatch* geom = nullptr;
    void (*progress)() = nullptr;
    uint32_t raster_pixels = 0;
    bool batch_failed = false;
    uint32_t geom_off[32]{};
    uint8_t* vram = nullptr;
    uint64_t vram_size = 0;
    const pipe::State* st = nullptr;
    pipe::Draw draw;

    ip::Program *vsp = nullptr, *fsp = nullptr, *gsp = nullptr, *own_vs = nullptr, *own_fs = nullptr, *own_gs = nullptr;
    ip::Program *tcp = nullptr, *tep = nullptr, *own_tc = nullptr, *own_te = nullptr;
    ip::Program* lastp = nullptr; // the stage before the rasterizer
    ip::Machine vm, fsm, gm, tcm, tem;

    // Tessellation: the VS output of every control shader input (vertices hold them), then per patch
    struct Link {
        uint32_t in, out; // evaluation shader input, control shader output (kNone: not written)
        bool patch;
    };
    Vec<uint32_t> tins, pmem;
    Vec<Link> tlink;
    Vec<ip::Machine::Context*> tctx; // invocation groups waiting at a barrier
    tess::Patch tess;
    int32_t patch[shader::kMaxPatchVertices]; // vertices of the open patch
    // Geometry shader: the output of the stage before for every input (vertices hold the inputs), the open output primitive
    Vec<uint32_t> gins;
    uint32_t gprim_in = kNone, ginv_in = kNone, gcount = 0, gn = 0, gnext = 0;
    int32_t ga = -1, gb = -1;
    bool in_gs = false;
    uint32_t prim_id = 0, layers = 1, cur_layer = 0;
    int32_t hist[kHistory]; // last vertices of primitives with adjacency, the latest at an - 1
    pipe::PrimCount* prims = nullptr;
    uint64_t* fs_count = nullptr; // fragment shader invocations, of every sample pass
    void stat(abi::PipeQueryType t, uint64_t n = 1) {
        if (prims) prims->stat(t) += n;
    }
    void prim_done(uint32_t n = 1) { prim_id += n, stat(abi::PipeQueryType::kIaPrims, n); }
    TexStage* tex[pipe::kStages] = {};
    StageMem mem[pipe::kStages];

    Vec<VsIn> vins;
    Vec<VsOut> vouts;
    Vec<FsIn> fins;
    uint32_t nattr = 0, n_lin = 0, n_np = 0, n_flat = 0, cd_off = 0, ncd = 0, vstride = 0, nplanes_fs = 0;
    uint32_t cull_mask = 0, ncull = 0; // written cull distances of the last stage, attributes after the clip distances
    uint32_t depth_out = kNone;
    bool need_w = false, varying = false; // the fragment program reads 1/w; or the primitive has inputs that vary
    bool fs_all = false; // the lanes of a quad run together
    bool fs_pass = false; // the outputs are inputs as they are
    // Fragment program output of a shaded quad
    ip::Reg& fs_out(uint32_t o, uint32_t g) { return fs_pass ? *fsm.in(ip::pass_input(fsp, o), 0, g) : *fsm.out(o, g); }

    // Stream output: captured words of a vertex follow its attributes, in the order of the declarations
    struct Capture {
        uint32_t reg; // vertex program output, kNone: not written
        pipe::StreamDecl d;
    };
    Vec<Capture> caps;
    uint32_t cap_off = 0, so_verts[shader::kMaxVertexStreams] = {}; // vertices written so far
    bool so_full[shader::kMaxVertexStreams] = {}, raster_on = false;

    Vec<float> vbuf, scratch, planes;
    uint32_t scratch_used = 0, scratch_cap = 0;
    Vec<int32_t> eslot;
    Vec<HashEnt> hash;
    uint32_t gen = 0;
    Vec<Vtx*> poly[2];
    Vec<uint8_t> pflag[2];
    Vec<int32_t> snap;

    Rt rt[pipe::kMaxTargets];
    uint32_t nrt = 0;
    Ds ds{};
    bool ds_on = false, early = false;
    uint64_t* samples = nullptr; // occlusion counter: samples passing the tests and not discarded
    bool count_early = false;    // samples counted at the early depth/stencil test
    // Sample position this pass draws, relative to the pixel centre, and the alpha that covers it (below 0: any)
    float msx = 0, msy = 0, ms_alpha = -1;
    uint32_t sample = 0, nsamples = 1; // and its number
    bool ms = false;                   // the samples have their own positions
    bool per_sample = false;           // and fragments are shaded at them
    uint32_t smask = kNone;            // fragment program output with the sample mask
    const Setup* qs = nullptr;         // primitive of the fragments, for interpolation ops
    Frags frags;
    uint32_t src1 = kNone;   // fragment program output with the second source colour
    uint32_t color0 = kNone; // fragment program output with the alpha of the coverage
    int32_t fbw = 0, fbh = 0;
    float zres = 0.0f;
    View views[abi::kPipeMaxViewports];
    uint32_t cur_view = 0; // of the primitive
    float line_w = 1, line_aw = 1, point_size = 1;
    bool line_aa = false, point_aa = false;
    uint64_t plane_mask = 0;
    bool flat_first = false, front_ccw = true, half_z = false, depth_clamp = false, fc_lower = false, pc_lower = false;
    pipe::CoordRows fc{1.0f, 0.0f};

    uint32_t an = 0, instance = 0;
    float stip = 0; // line stipple counter of the current primitive (fragments, or distance for antialiased lines)
    int32_t aa = -1, ab = -1, af = -1;

    ~Ctx() {
        ip::destroy(own_vs);
        ip::destroy(own_fs);
        ip::destroy(own_gs);
        ip::destroy(own_tc);
        ip::destroy(own_te);
        for (TexStage* t : tex) usr::free(t);
        for (ip::Machine::Context* c : tctx) gpu::destroy(c);
    }

    // Resets per-draw state while keeping Vec buffers, Machine register files, and TexStage slots allocated.
    void reset_for_draw() {
        ip::destroy(own_vs); own_vs = nullptr;
        ip::destroy(own_fs); own_fs = nullptr;
        ip::destroy(own_gs); own_gs = nullptr;
        ip::destroy(own_tc); own_tc = nullptr;
        ip::destroy(own_te); own_te = nullptr;
        for (ip::Machine::Context* c : tctx) gpu::destroy(c);
        tctx.clear();
        for (TexStage* t : tex) if (t) *t = TexStage{};
        for (StageMem& m : mem) m = StageMem{};
        batch = nullptr; geom = nullptr; batch_failed = false;
        vram = nullptr; vram_size = 0; st = nullptr; draw = pipe::Draw{};
        vsp = fsp = gsp = tcp = tep = lastp = nullptr;
        tins.clear(); pmem.clear(); tlink.clear();
        gins.clear();
        gprim_in = ginv_in = kNone; gcount = gn = gnext = 0;
        ga = gb = -1; in_gs = false;
        prim_id = 0; layers = 1; cur_layer = 0;
        prims = nullptr; fs_count = nullptr;
        vins.clear(); vouts.clear(); fins.clear();
        nattr = n_lin = n_np = n_flat = cd_off = ncd = vstride = nplanes_fs = 0;
        cull_mask = ncull = 0; depth_out = kNone;
        need_w = varying = fs_all = fs_pass = false;
        caps.clear(); cap_off = 0;
        for (uint32_t& v : so_verts) v = 0;
        for (bool& f : so_full) f = false;
        raster_on = false;
        vbuf.clear(); scratch.clear(); planes.clear();
        scratch_used = scratch_cap = 0;
        eslot.clear(); hash.clear(); gen = 0;
        poly[0].clear(); poly[1].clear(); pflag[0].clear(); pflag[1].clear();
        snap.clear();
        nrt = 0; ds = Ds{}; ds_on = early = false;
        samples = nullptr; count_early = false;
        msx = msy = 0; ms_alpha = -1;
        sample = 0; nsamples = 1; ms = per_sample = false;
        smask = kNone; qs = nullptr; frags = Frags{};
        src1 = color0 = kNone; fbw = fbh = 0; zres = 0.0f;
        cur_view = 0; line_w = line_aw = point_size = 1;
        line_aa = point_aa = false; plane_mask = 0;
        flat_first = false; front_ccw = true;
        half_z = depth_clamp = fc_lower = pc_lower = false;
        fc = {1.0f, 0.0f};
        an = instance = 0; stip = 0; aa = ab = af = -1;
    }

    Vtx* vtx(int32_t slot) { return reinterpret_cast<Vtx*>(vbuf.data() + size_t(slot) * vstride); }

    bool setup(uint8_t* vr, uint64_t vsize, const pipe::State& s, const pipe::Draw& d);
    bool setup_targets();
    void setup_view(const pipe::View& s, View& w) const;
    bool setup_link();
    bool setup_vertex();
    bool setup_stage(ip::Machine& m, const ip::Program* p, uint32_t stage);
    void run();

    uint32_t view_of(uint32_t i) const { return i < st->views ? i : 0; }
    float dist(const Vtx* v, uint32_t p) const;
    uint64_t outcode(const Vtx* v) const;
    void to_window(Vtx* v) const;
    void shade(const int32_t* slots, const uint32_t* vids, uint32_t n);
    void store_vertex(ip::Machine& m, uint32_t l, Vtx* v, bool alive);
    void hand_over(ip::Machine& m, const Vec<uint32_t>& regs, uint32_t l, Vtx* v, bool alive);
    void patch_prims();
    bool control();
    void geometry(const int32_t* slots, uint32_t n);
    void emit(bool end, uint32_t stream);
    void put_adj(int32_t s);
    void strip_adj(uint32_t i, bool last);
    bool to_layer(uint32_t l);
    bool select(const Vtx* prov, Vtx** v, uint32_t n);
    bool culled(Vtx* const* v, uint32_t n) const;

    void put(int32_t s, bool last);
    uint8_t edge_bits(int32_t a, int32_t b, int32_t c, uint32_t m) {
        return static_cast<uint8_t>(m & (vtx(a)->edge | vtx(b)->edge << 1 | vtx(c)->edge << 2));
    }
    void restart();
    void carry();

    bool capture(const int32_t* slots, uint32_t n, uint32_t stream = 0);
    void tri(int32_t i0, int32_t i1, int32_t i2, uint8_t edges = 7, const Vtx* prov = nullptr);
    void line_prim(int32_t i0, int32_t i1);
    void point_prim(int32_t i0);
    Vtx* new_vtx();
    Vtx* lerp_vtx(const Vtx* a, const Vtx* b, float t);
    void polygon(Vtx* const* pv, const uint8_t* fl, uint32_t n, const Vtx* prov);
    void emit_geom(PipePrim prim, Vtx* const* v, uint32_t n) {
        if (batch_failed) return;
        const uint32_t stride = 4u + 4u * geom->nparams;
        const uint32_t cur_v = static_cast<uint32_t>(geom->verts.size() / stride);
        if (cur_v + n > geom->max_verts) { batch_failed = true; return; }
        const float size = prim == PipePrim::kPoints ? v[0]->psize : 0.0f;
        if (geom->spans.empty() || geom->spans.back().prim != prim || geom->spans.back().point_size != size ||
            geom->spans.back().layer != cur_layer || geom->spans.back().view != cur_view) {
            if (!geom->spans.push({prim, cur_layer, cur_view, cur_v, 0, size})) { batch_failed = true; return; }
        }
        for (uint32_t k = 0; k < n; ++k) {
            for (uint32_t c = 0; c < 4; ++c)
                if (!geom->verts.push(v[k]->clip[c])) { batch_failed = true; return; }
            const float* a = attr(v[k]);
            for (uint32_t p = 0; p < geom->nparams; ++p) {
                const uint32_t off = geom_off[p];
                for (uint32_t c = 0; c < 4; ++c) {
                    const float val = off != kNone ? a[off + c] : (c == 3 ? 1.0f : 0.0f);
                    if (!geom->verts.push(val)) { batch_failed = true; return; }
                }
            }
        }
        geom->spans.back().count += n;
    }
    void line(const Vtx* a, const Vtx* b, bool front, float offset, const float* flat);
    void point(const Vtx* v, bool front, float offset, const float* flat = nullptr);
    float poly_offset(const float* x, const float* y, const float* z, float zmax) const;

    void raster(Tri& t);
    void prim_setup(const Tri& t);
    void interp(shader::Op op, uint32_t input, const ip::Reg* at, ip::Reg* dst) const;
    void quad(const Tri& t, const Setup& s, int32_t qx, int32_t qy, uint32_t cov, VF b1, VF b2);
    uint32_t depth_stencil(const float* z, int32_t qx, int32_t qy, uint32_t mask, bool front) const;
    void flush(const Tri& t, const Setup& s);
    void output(const Tri& t, uint32_t g, uint32_t mask);
};

// ---------------------------------------------------------------------------------------------
// Setup

bool cbuf_bytes(const pipe::CBuf& cb, const uint8_t* vram, uint64_t vram_size, const uint8_t*& p, uint64_t& n) {
    if (cb.cpu) {
        p = cb.cpu, n = cb.bytes;
        return true;
    }
    if (cb.mem.vram >= vram_size || (!cb.bytes && !cb.mem.size)) return false;
    n = cb.bytes ? (cb.bytes < cb.mem.size ? cb.bytes : cb.mem.size) : cb.mem.size;
    if (n > vram_size - cb.mem.vram) n = vram_size - cb.mem.vram;
    p = mem_at(vram, cb.mem.vram);
    return true;
}

bool Ctx::setup_stage(ip::Machine& m, const ip::Program* p, uint32_t stage) {
    if (!m.bind(p)) return false;
    for (uint32_t b = 0; b < pipe::kMaxCbufs; ++b) {
        const uint8_t* bytes = nullptr;
        uint64_t n = 0;
        if (cbuf_bytes(st->cb[stage][b], vram, vram_size, bytes, n)) m.set_cbuf(static_cast<uint16_t>(b), bytes, n);
    }
    if (!tex[stage]) tex[stage] = static_cast<TexStage*>(usr::malloc(sizeof(TexStage)));
    if (!tex[stage]) return false;
    tex_stage_init(*tex[stage], vram, vram_size, st->tex[stage]);
    m.set_tex(tex_sample, tex[stage]);
    stage_mem_init(mem[stage], m, vram, vram_size, st->gfx_sbuf[stage], pipe::kMaxGfxStorageBufs, st->gfx_img[stage], pipe::kMaxGfxImages);
    return true;
}

bool Ctx::setup_targets() {
    const pipe::State& s = *st;
    fbw = fbh = kMaxDim, layers = kMaxDim;
    auto limit_layers = [&](const pipe::Surface& sf) {
        const uint64_t size = sf.mem.size < vram_size - sf.mem.vram ? sf.mem.size : vram_size - sf.mem.vram;
        uint32_t n = 1;
        const uint64_t last = uint64_t{sf.pitch} * sf.height; // a plane of one sample is shorter than the stride
        while (n < sf.layers && n * sf.layer_stride + last <= size) ++n;
        layers = n < layers ? n : layers;
    };
    bool any = false;
    nrt = 0;
    const ip::Info* fi = fsp ? &ip::info(fsp) : nullptr;
    for (uint32_t i = 0; i < s.ncolor && i < pipe::kMaxTargets; ++i) {
        const pipe::Surface& sf = s.color[i];
        ChanLayout cl;
        int32_t w, h;
        if (!sf.valid() || !chan_layout(sf.fmt, cl)) continue;
        const uint32_t bpp = pipe::fmt_info(sf.fmt).bytes;
        if (!surface_extent(sf, vram_size, bpp, w, h)) continue;
        any = true;
        fbw = w < fbw ? w : fbw, fbh = h < fbh ? h : fbh;
        uint32_t out = kNone;
        for (uint32_t o = 0; fi && o < fi->outputs; ++o)
            if (ip::output(fsp, o).sem == Sem::kColor && ip::output(fsp, o).index == (fi->color0_all ? 0u : i)) out = o;
        const pipe::Blend& b = s.blend[i];
        uint8_t all[16];
        Rt& r = rt[nrt];
        chan_mask(cl, 0xf, all);
        chan_mask(cl, b.color_mask & 0xf, r.wmask);
        bool used = false, full = true;
        for (int k = 0; k < 16; ++k) used |= r.wmask[k] != 0, full &= r.wmask[k] == all[k];
        bool unorm = false;
        if (out == kNone || !used || !select_rt(sf.fmt, b.enable, r.quad, unorm)) continue;
        if (b.logic && (unorm || pipe::fmt_is_integer(sf.fmt))) {
            select_rt(sf.fmt, false, r.store, unorm);
            r.quad = rt_logic;
        }
        r.base = r.base0 = mem_at(vram, sf.mem.vram), r.layer_stride = sf.layer_stride;
        limit_layers(sf);
        r.pitch = sf.pitch, r.bpp = bpp, r.out = out, r.blend = b, r.full = full;
        const bool snorm = pipe::fmt_info(sf.fmt).kind == pipe::kSnorm;
        for (int k = 0; k < 4; ++k) r.bc[k] = unorm || snorm ? fm::clamp(s.blend_color[k], snorm ? -1.0f : 0.0f, 1.0f) : s.blend_color[k];
        ++nrt;
    }
    ds_on = false;
    if (s.zs.valid() && select_ds(s.zs.fmt)) {
        int32_t w, h;
        const uint32_t bpp = pipe::fmt_info(s.zs.fmt).bytes;
        if (surface_extent(s.zs, vram_size, bpp, w, h)) {
            any = true;
            fbw = w < fbw ? w : fbw, fbh = h < fbh ? h : fbh;
            auto plane = [&](const pipe::Surface& a, uint32_t offset) {
                limit_layers(a);
                auto* base = mem_at(vram, a.mem.vram) + offset;
                return DsPlane{base, base, a.layer_stride, a.pitch, pipe::fmt_info(a.fmt).bytes};
            };
            ds.z = plane(s.zs, 0);
            ds.test = s.ds.depth_test, ds.write = s.ds.depth_write, ds.zfunc = s.ds.depth_func;
            ds.stencil = s.ds.stencil && pipe::fmt_has_stencil(pipe::stencil_target(s).fmt);
            ds.separate = {};
            if (ds.stencil && s.stencil.valid()) {
                const auto& a = s.stencil;
                if (!surface_extent(a, vram_size, pipe::fmt_info(a.fmt).bytes, w, h)) return false;
                fbw = w < fbw ? w : fbw, fbh = h < fbh ? h : fbh;
                ds.separate = plane(a, stencil_byte(a.fmt));
            }
            ds.face[0] = s.ds.front, ds.face[1] = s.ds.back;
            ds.bounds = s.ds.bounds, ds.zmin = s.ds.zmin, ds.zmax = s.ds.zmax;
            ds.quad = select_ds(s.zs.fmt, ds.stencil || ds.bounds); // z_quad has no bounds test
            ds_on = ds.test || ds.stencil || ds.bounds;
            // Two unorm steps: one step at z >= 0.5 can round to the same stored value (rounded conversion)
            zres = s.zs.fmt == PipeFmt::kZ16Unorm ? 2.0f / 65536.0f : s.zs.fmt == PipeFmt::kZ24UnormS8Uint ? 2.0f / 16777216.0f : 0.0f;
        }
    }
    if (!ds_on && s.zs.fmt != PipeFmt::kZ32Float && s.zs.fmt != PipeFmt::kZ32FloatS8X24Uint) zres = zres ? zres : 2.0f / 16777216.0f;
    // without targets the area is the viewport cut by the scissor (kMaxDim), all layers
    bool bound = s.zs.valid();
    for (uint32_t i = 0; i < s.ncolor && i < pipe::kMaxTargets; ++i) bound |= s.color[i].valid();
    any |= !bound;
    return any && (nrt || ds_on || samples || (fi && fi->stores));
}

bool Ctx::setup_link() {
    const pipe::State& s = *st;
    const ip::Info& vi = ip::info(lastp);
    auto vs_find = [&](Sem sem, uint8_t idx) { return ip::find_output(lastp, sem, idx); };
    // FS inputs: linked varyings grouped smooth | noperspective | flat, then clip distances.
    fins.clear();
    uint32_t cnt[3] = {0, 0, 0};
    const uint32_t nin = fsp ? ip::info(fsp).inputs : 0;
    for (int pass = 0; pass < 2; ++pass) {
        uint32_t next[3] = {0, cnt[0], cnt[0] + cnt[1]};
        for (uint32_t i = 0; i < nin; ++i) {
            const shader::Io& io = ip::input(fsp, i);
            FsIn in{i, kFsConst, io.interp == Interp::kNoPerspective, kNone, kNone};
            if (io.sem == Sem::kFragCoord) in.kind = kFsFragCoord;
            else if (io.sem == Sem::kFrontFace) in.kind = kFsFrontFace;
            else if (io.sem == Sem::kPointCoord) in.kind = kFsPointCoord;
            else if (io.sem == Sem::kPrimitiveId && !gsp) in.kind = kFsPrimId;
            else if (io.sem == Sem::kLayer) in.kind = kFsLayer;
            else if (io.sem == Sem::kViewport) in.kind = kFsView;
            else if (io.sem == Sem::kSamplePos) in.kind = kFsSamplePos;
            else if (io.sem == Sem::kHelper) in.kind = kFsHelper;
            else if (vs_find(io.sem, io.index) != kNone) {
                const bool flat = io.interp == Interp::kFlat || io.sem == Sem::kPrimitiveId || (io.sem == Sem::kColor && (s.rs.flags & abi::kPipeRsFlatShade));
                const uint32_t g = flat ? 2 : io.interp == Interp::kNoPerspective ? 1 : 0;
                const bool two = io.sem == Sem::kColor && (s.rs.flags & abi::kPipeRsTwoSide) &&
                                 vs_find(Sem::kBackColor, io.index) != kNone;
                in.kind = g == 2 ? kFsFlat : kFsVary;
                if (pass == 0) {
                    cnt[g] += two ? 8 : 4;
                } else {
                    in.off = next[g], in.off_back = two ? next[g] + 4 : next[g];
                    next[g] += two ? 8 : 4;
                }
            }
            if (pass == 1 && !fins.push(in)) return false;
        }
    }
    cull_mask = 0;
    for (uint32_t o = 0; o < vi.outputs; ++o)
        if (ip::output(lastp, o).sem == Sem::kCullDist && ip::output(lastp, o).index < 2)
            cull_mask |= uint32_t{ip::output(lastp, o).mask} << (4 * ip::output(lastp, o).index);
    ncull = static_cast<uint32_t>(__builtin_popcount(cull_mask));
    n_lin = cnt[0], n_np = cnt[0] + cnt[1], n_flat = n_np + cnt[2], cd_off = n_flat, nattr = cd_off + ncd + ncull;
    caps.clear(), cap_off = nattr;
    uint32_t words = 0;
    for (uint32_t i = 0; s.so.nbuf && i < s.so.ndecl; ++i) {
        const pipe::StreamDecl& d = s.so.decl[i];
        if (!caps.push({vs_find(d.sem, d.index), d})) return false;
        words += d.count;
    }
    words += nattr;
    if (tep) {
        const ip::Info &ci = ip::info(tcp), &ei = ip::info(tep);
        if (!tins.resize(ci.inputs) || !pmem.resize(ip::patch_words(ci))) return false;
        for (uint32_t i = 0; i < ci.inputs; ++i) {
            const shader::Io& io = ip::input(tcp, i);
            tins[i] = shader::prim_input(io.sem) ? kNone : ip::find_output(vsp, io.sem, io.index);
        }
        for (uint32_t i = 0; i < ei.inputs; ++i) {
            const shader::Io& io = ip::input(tep, i);
            const bool own = shader::prim_input(io.sem) && !shader::patch_io(io.sem); // set with the patch or the point
            if (!own && !tlink.push({i, ip::find_output(tcp, io.sem, io.index), shader::patch_io(io.sem)})) return false;
        }
        if (4 * ci.inputs > words) words = 4 * ci.inputs;
    }
    if (gsp) {
        const uint32_t n = ip::info(gsp).inputs;
        if (!gins.resize(n)) return false;
        for (uint32_t i = 0; i < n; ++i) {
            const shader::Io& io = ip::input(gsp, i);
            gins[i] = shader::prim_input(io.sem) ? kNone : ip::find_output(tep ? tep : vsp, io.sem, io.index);
            if (io.sem == Sem::kPrimitiveId) gprim_in = i;
            if (io.sem == Sem::kInvocationId) ginv_in = i;
        }
        if (4 * n > words) words = 4 * n;
    }
    vstride = kHdr + ((words + 3) & ~3u);
    nplanes_fs = 0;
    for (FsIn& in : fins) {
        need_w |= in.kind == kFsFragCoord;
        if (in.kind != kFsVary) continue;
        in.plane = nplanes_fs, nplanes_fs += 12;
    }

    auto fs_dst = [&](const shader::Io& io, uint32_t (&dst)[4]) { // where the FS input linked to a distance starts
        for (const FsIn& in : fins) {
            if (in.kind != kFsVary && in.kind != kFsFlat) continue;
            const shader::Io& fio = ip::input(fsp, in.reg);
            if (fio.sem == io.sem && fio.index == io.index)
                for (uint32_t c = 0; c < 4; ++c) dst[c] = in.off + c;
        }
        return dst[0] != kNone;
    };
    // VS outputs: position, point size, linked varyings (front and back colors), clip distances.
    vouts.clear();
    for (uint32_t o = 0; o < vi.outputs; ++o) {
        const shader::Io& io = ip::output(lastp, o);
        VsOut vo{o, kOutAttr, {kNone, kNone, kNone, kNone}};
        if (io.sem == Sem::kPosition) {
            vo.kind = kOutPos;
        } else if (io.sem == Sem::kPointSize) {
            if (!(s.rs.flags & abi::kPipeRsProgPointSize)) continue;
            vo.kind = kOutPsize;
        } else if (io.sem == Sem::kLayer) {
            vo.kind = kOutLayer;
        } else if (io.sem == Sem::kViewport) {
            vo.kind = kOutView;
        } else if (io.sem == Sem::kCullDist && io.index < 2) {
            VsOut vc{o, kOutAttr, {kNone, kNone, kNone, kNone}};
            for (uint32_t c = 0; c < 4; ++c) {
                const uint32_t g = 4u * io.index + c;
                if (cull_mask >> g & 1) vc.dst[c] = cd_off + ncd + static_cast<uint32_t>(__builtin_popcount(cull_mask & ((1u << g) - 1)));
            }
            if (!vouts.push(vc)) return false;
            if (!fs_dst(io, vo.dst)) continue;
        } else if (io.sem == Sem::kClipDist) {
            for (uint32_t c = 0; c < 4; ++c) {
                const uint32_t g = 4u * io.index + c;
                if (g < 32 && (s.rs.clip_mask >> g & 1))
                    vo.dst[c] = cd_off + static_cast<uint32_t>(__builtin_popcount(s.rs.clip_mask & ((1u << g) - 1)));
            }
            VsOut vf{o, kOutAttr, {kNone, kNone, kNone, kNone}};
            if (fs_dst(io, vf.dst) && !vouts.push(vf)) return false;
        } else {
            const bool back = io.sem == Sem::kBackColor;
            if (back && !(s.rs.flags & abi::kPipeRsTwoSide)) continue;
            for (const FsIn& in : fins) {
                if (in.kind != kFsVary && in.kind != kFsFlat) continue;
                const shader::Io& fio = ip::input(fsp, in.reg);
                if (fio.index != io.index || (back ? fio.sem != Sem::kColor : fio.sem != io.sem)) continue;
                const uint32_t base = back ? in.off_back : in.off;
                for (uint32_t c = 0; c < 4; ++c) vo.dst[c] = base + c;
            }
            if (vo.dst[0] == kNone) continue;
        }
        if (!vouts.push(vo)) return false;
    }
    return true;
}

bool Ctx::setup_vertex() {
    const pipe::State& s = *st;
    const ip::Info& vi = ip::info(vsp);
    vins.clear();
    for (uint32_t i = 0; i < vi.inputs; ++i) {
        const shader::Io& io = ip::input(vsp, i);
        VsIn in{};
        in.reg = i, in.kind = kInConst;
        if (io.sem == Sem::kVertexId) {
            in.kind = kInVertexId;
        } else if (io.sem == Sem::kInstanceId) {
            in.kind = kInInstanceId;
        } else {
            const uint32_t loc = io.index;
            in.value[3] = u(1.0f);
            if (loc < pipe::kMaxAttribs)
                for (int c = 0; c < 4; ++c) in.value[c] = s.attrib_value[loc][c];
            for (uint32_t a = 0; a < s.nattrib && a < pipe::kMaxAttribs; ++a) {
                const pipe::Attrib& at = s.attrib[a];
                if (at.location != loc || at.slot >= pipe::kMaxVertexBuffers || !pipe::fmt_is_vertex(at.fmt)) continue;
                const pipe::VertexBuffer& vb = s.vb[at.slot];
                in.kind = kInFetch, in.fmt = at.fmt, in.offset = at.offset, in.stride = vb.stride, in.divisor = vb.divisor;
                in.base = nullptr, in.size = 0;
                if (vb.mem.vram < vram_size) {
                    in.base = mem_at(vram, vb.mem.vram);
                    in.size = vb.mem.size < vram_size - vb.mem.vram ? vb.mem.size : vram_size - vb.mem.vram;
                }
            }
        }
        if (!vins.push(in)) return false;
    }
    return true;
}

void Ctx::setup_view(const pipe::View& s, View& w) const {
    const pipe::Viewport& v = s.vp; // clamped to a sane range
    const float lim = 2.0f * kMaxDim;
    const float vx = fm::clamp(v.x, -lim, lim), vy = fm::clamp(v.y, -lim, lim);
    const float vw = fm::clamp(v.w, 0.0f, lim), vh = fm::clamp(v.h, -lim, lim);
    w.on = vw > 0.0f && vh != 0.0f && !fm::isnan(vh);
    if (!w.on) return;
    w.sx = vw * 0.5f, w.cx = vx + w.sx, w.sy = vh * 0.5f, w.cy = vy + w.sy;
    const float zn = fm::clamp(v.znear, 0.0f, 1.0f), zf = fm::clamp(v.zfar, 0.0f, 1.0f);
    w.sz = half_z ? zf - zn : (zf - zn) * 0.5f, w.cz = half_z ? zn : zn + w.sz;
    w.zlo = depth_clamp ? fm::min(zn, zf) : 0.0f, w.zhi = depth_clamp ? fm::max(zn, zf) : 1.0f;
    w.gxlo = (-kGuard - w.cx) / w.sx, w.gxhi = (kGuard - w.cx) / w.sx;
    const float ya = (-kGuard - w.cy) / w.sy, yb = (kGuard - w.cy) / w.sy;
    w.gylo = fm::min(ya, yb), w.gyhi = fm::max(ya, yb);

    // Render areas: framebuffer and scissor; triangles and lines are also bound to the viewport.
    w.point = {0, 0, fbw, fbh};
    if (s.scissor_en) {
        const int64_t x1 = int64_t{s.scissor.x} + s.scissor.w, y1 = int64_t{s.scissor.y} + s.scissor.h;
        w.point.x0 = s.scissor.x < uint32_t(fbw) ? int32_t(s.scissor.x) : fbw;
        w.point.y0 = s.scissor.y < uint32_t(fbh) ? int32_t(s.scissor.y) : fbh;
        w.point.x1 = x1 < fbw ? int32_t(x1) : fbw;
        w.point.y1 = y1 < fbh ? int32_t(y1) : fbh;
    }
    auto vp_rect = [&](float grow) {
        const float x0 = fm::ceil(vx - grow - 0.5f), x1 = fm::ceil(vx + vw + grow - 0.5f);
        const float y0 = fm::ceil(fm::min(vy, vy + vh) - grow - 0.5f), y1 = fm::ceil(fm::max(vy, vy + vh) + grow - 0.5f);
        Rect32 r = w.point;
        r.x0 = fm::max(float(r.x0), x0) > float(r.x0) ? int32_t(x0) : r.x0;
        r.y0 = fm::max(float(r.y0), y0) > float(r.y0) ? int32_t(y0) : r.y0;
        r.x1 = x1 < float(r.x1) ? int32_t(x1) : r.x1;
        r.y1 = y1 < float(r.y1) ? int32_t(y1) : r.y1;
        return r;
    };
    w.tri = vp_rect(0.0f);
    w.line = vp_rect(fm::ceil(fm::max(line_w, line_aw) * 0.5f) + 2.0f);
}

bool Ctx::setup(uint8_t* vr, uint64_t vsize, const pipe::State& s, const pipe::Draw& d) {
    vram = vr, vram_size = vsize, st = &s, draw = d;
    if (s.vs) vsp = reinterpret_cast<const Shader*>(s.vs)->prog;
    else if (s.vs_ir) vsp = own_vs = ip::create(*s.vs_ir);
    if (s.fs) fsp = reinterpret_cast<const Shader*>(s.fs)->prog;
    else if (s.fs_ir) fsp = own_fs = ip::create(*s.fs_ir);
    if (s.gs) gsp = reinterpret_cast<const Shader*>(s.gs)->prog;
    else if (s.gs_ir) gsp = own_gs = ip::create(*s.gs_ir);
    if (!vsp || ip::info(vsp).stage != shader::Stage::kVertex) return false;
    if (gsp ? ip::info(gsp).stage != shader::Stage::kGeometry : s.gs || s.gs_ir) return false;
    if (s.tes) tep = reinterpret_cast<const Shader*>(s.tes)->prog;
    else if (s.tes_ir) tep = own_te = ip::create(*s.tes_ir);
    if (s.tcs) tcp = reinterpret_cast<const Shader*>(s.tcs)->prog;
    else if (s.tcs_ir) tcp = own_tc = ip::create(*s.tcs_ir);
    if (tep ? ip::info(tep).stage != shader::Stage::kTessEval || !tcp || ip::info(tcp).stage != shader::Stage::kTessCtrl
            : tcp || s.tes || s.tes_ir || s.tcs || s.tcs_ir)
        return false;
    if ((draw.prim == PipePrim::kPatches) != (tep != nullptr) || !s.patch_vertices || s.patch_vertices > shader::kMaxPatchVertices) return false;
    lastp = gsp ? gsp : tep ? tep : vsp;
    if (fsp && ip::info(fsp).stage != shader::Stage::kFragment) return false;
    raster_on = setup_targets() && !(s.rs.flags & abi::kPipeRsDiscard);
    const bool stores = !sample && (ip::info(vsp).stores || (gsp && ip::info(gsp).stores) || (tep && (ip::info(tcp).stores || ip::info(tep).stores)));
    const bool visible = s.so.nbuf || prims || stores; // without rasterization
    if (!raster_on && !visible) return true;

    const pipe::Raster& rs = s.rs;
    ncd = static_cast<uint32_t>(__builtin_popcount(rs.clip_mask));
    flat_first = rs.flags & abi::kPipeRsFlatFirst, front_ccw = rs.flags & abi::kPipeRsFrontCcw;
    half_z = rs.flags & abi::kPipeRsClipHalfZ, depth_clamp = rs.flags & abi::kPipeRsDepthClamp;
    fc = pipe::coord_rows(rs.flags, rs.coord_row, static_cast<uint32_t>(fbh));
    fc_lower = rs.flags & abi::kPipeRsFragCoordLowerLeft, pc_lower = rs.flags & abi::kPipeRsPointSpriteLowerLeft;
    line_w = fm::clamp(fm::round_even(rs.line_width), 1.0f, kMaxWide);
    line_aa = rs.flags & abi::kPipeRsLineSmooth, point_aa = rs.flags & abi::kPipeRsPointSmooth;
    line_aw = fm::clamp(rs.line_width, 1.0f, kMaxWide); // antialiased widths are not rounded
    point_size = fm::clamp(rs.point_size, 1.0f, kMaxWide);

    plane_mask = 0x4f | (depth_clamp ? 0 : 0x30);
    for (uint32_t k = 0; k < ncd; ++k) plane_mask |= 1ull << (kPlaneUser + k);
    bool any = false;
    for (uint32_t i = 0; i < s.views; ++i) setup_view(pipe::view(s, i), views[i]), any |= views[i].on;
    raster_on = raster_on && any;
    if (!raster_on && !visible) return true;

    for (uint32_t i = 0; i < shader::kMaxVertexStreams; ++i) so_verts[i] = s.so.vertices[i];
    if (!setup_link() || !setup_vertex() || !setup_stage(vm, vsp, 0)) return false;
    if (gsp && !setup_stage(gm, gsp, pipe::kStageGs)) return false;
    if (tep && (!setup_stage(tcm, tcp, pipe::kStageTcs) || !setup_stage(tem, tep, pipe::kStageTes))) return false;
    gm.set_emit([](void* c, uint32_t, bool end, uint32_t stream) { static_cast<Ctx*>(c)->emit(end, stream); }, this);
    // Hardware raster batches use the linked varyings, but never execute
    // the fragment program or need its texture and register storage here.
    if (fsp && !batch) {
        const ip::Info& fi = ip::info(fsp);
        if (!setup_stage(fsm, fsp, 1)) return false;
        fs_all = fi.derivs || fi.straight;
        fs_pass = fi.pass && !line_aa && !point_aa && !st->ms.alpha_to_one; // those change the colours
        per_sample = fi.per_sample || st->ms.per_sample(nsamples);
        for (uint32_t o = 0; o < fi.outputs; ++o)
            if (ip::output(fsp, o).sem == Sem::kDepth) depth_out = o;
            else if (ip::output(fsp, o).sem == Sem::kColor && !ip::output(fsp, o).index) color0 = o;
            else if (ip::output(fsp, o).sem == Sem::kColor1) src1 = o;
            else if (ip::output(fsp, o).sem == Sem::kSampleMask) smask = o;
        fsm.set_interp([](void* c, shader::Op op, uint32_t i, const ip::Reg* at, ip::Reg* d) { static_cast<Ctx*>(c)->interp(op, i, at, d); }, this);
        // Tests before the shader: asked for, or without a difference to tests after it
        early = ds_on && (fi.early_depth || (depth_out == kNone && !fi.stores && !fi.kills && ms_alpha < 0.0f && smask == kNone));
        if (fi.early_depth) depth_out = kNone; // the shader's depth has no effect then
        count_early = early && fi.early_depth;
        for (const FsIn& in : fins) {
            const Sem sem = ip::input(fsp, in.reg).sem;
            ip::Reg v{};
            if (in.kind == kFsSamplePos) {
                const float y = fc.scale < 0.0f ? 0.5f - msy : 0.5f + msy;
                for (uint32_t l = 0; l < ip::kLanes; ++l) v.v[0][l] = u(0.5f + msx), v.v[1][l] = u(y);
            } else if (sem == Sem::kSampleId || sem == Sem::kSampleMask) {
                for (auto& c : v.v)
                    for (uint32_t& x : c) x = sem == Sem::kSampleId ? (ms ? sample : 0) : ms ? 1u << sample : (2u << (nsamples - 1)) - 1;
            } else if (in.kind == kFsConst) {
                for (uint32_t& x : v.v[3]) x = u(1.0f);
            } else {
                continue;
            }
            for (uint32_t g = 0; g < ip::kGroups; ++g) *fsm.in(in.reg, 0, g) = v;
        }
    } else {
        early = count_early = ds_on;
    }

    if (geom) {
        if (geom->nparams > 32) return false;
        for (uint32_t p = 0; p < geom->nparams; ++p) {
            const uint32_t fi = geom->params[p];
            geom_off[p] = fi < fins.size() && (fins[fi].kind == kFsVary || fins[fi].kind == kFsFlat) ? fins[fi].off : kNone;
        }
    }
    if (batch) {
        if (batch->input >= fins.size()) return false;
        const FsIn& in = fins[batch->input];
        if (in.kind != kFsFlat && (in.kind != kFsVary || in.np)) return false;
        const auto& r = views[0].tri;
        if (r.x1 <= r.x0 || r.y1 <= r.y0) return true;
        batch->clip = {uint32_t(r.x0), uint32_t(r.y0), uint32_t(r.x1 - r.x0), uint32_t(r.y1 - r.y0)};
    }
    const uint32_t nplanes = kPlaneUser + ncd, maxpoly = 3 + nplanes;
    scratch_cap = 2 * nplanes + 7;
    // A single batch has no carry-out. GS and tessellation use fixed
    // scratch slots beyond the regular vertex range.
    const uint32_t slots = !gsp && !tep && d.count <= kBatch ? kCarry + d.count : kTessBase;
    if (!vbuf.resize(size_t(slots) * vstride) || !scratch.resize(size_t(scratch_cap) * vstride) ||
        (!batch && !planes.resize(nplanes_fs + 4)) || !eslot.resize(d.count < kBatch ? d.count : kBatch) ||
        (d.indexed && !hash.resize(1u << kHashBits)) ||
        !poly[0].resize(maxpoly) || !poly[1].resize(maxpoly) || !pflag[0].resize(maxpoly) || !pflag[1].resize(maxpoly) ||
        !snap.resize(2 * maxpoly))
        return false;
    run();
    return true;
}

// ---------------------------------------------------------------------------------------------
// Vertex processing

float Ctx::dist(const Vtx* v, uint32_t p) const {
    const float x = v->clip[0], y = v->clip[1], z = v->clip[2], w = v->clip[3];
    const View& a = views[v->view];
    switch (p) {
    case 0: return x - a.gxlo * w;
    case 1: return a.gxhi * w - x;
    case 2: return y - a.gylo * w;
    case 3: return a.gyhi * w - y;
    case 4: return half_z ? z : z + w;
    case 5: return w - z;
    case 6: return w - kWMin;
    default: return attr(v)[cd_off + p - kPlaneUser];
    }
}

uint64_t Ctx::outcode(const Vtx* v) const {
    for (int c = 0; c < 4; ++c)
        if (!fm::isfinite(v->clip[c])) return kCodeKilled;
    uint64_t code = 0;
    for (uint32_t p = 0; p < kPlaneUser + ncd; ++p)
        if ((plane_mask >> p & 1) && !(dist(v, p) >= 0.0f)) code |= 1ull << p;
    return code;
}

void Ctx::to_window(Vtx* v) const {
    const float iw = 1.0f / v->clip[3];
    const View& a = views[v->view];
    v->win[0] = fm::clamp(a.cx - msx + v->clip[0] * iw * a.sx, -kCoordClamp, kCoordClamp);
    v->win[1] = fm::clamp(a.cy - msy + v->clip[1] * iw * a.sy, -kCoordClamp, kCoordClamp);
    v->win[2] = a.cz + v->clip[2] * iw * a.sz;
    v->win[3] = iw;
}

void Ctx::shade(const int32_t* slots, const uint32_t* vids, uint32_t n) {
    const pipe::EdgeFlags& ef = st->edge;
    for (uint32_t l = 0; l < n; ++l) {
        uint32_t e = 1;
        if (ef.on) {
            const uint64_t off = uint64_t{vids[l]} * ef.stride;
            e = ef.mem.vram < vram_size && off < ef.mem.size && off < vram_size - ef.mem.vram ? *mem_at(vram, ef.mem.vram + off) != 0 : 1;
        }
        vtx(slots[l])->edge = e;
    }
    for (const VsIn& in : vins) {
        ip::Reg* const r = vm.in(in.reg);
        for (uint32_t l = 0; l < n; ++l) {
            uint32_t v[4];
            switch (in.kind) {
            case kInFetch: {
                const uint32_t elem = in.divisor ? draw.base_instance + instance / in.divisor : vids[l];
                const uint64_t off = in.offset + uint64_t{elem} * in.stride, bytes = pipe::fmt_info(in.fmt).bytes;
                fetch_attr(in.fmt, in.base && off <= in.size && bytes <= in.size - off ? in.base + off : nullptr, v);
                break;
            }
            case kInVertexId: v[0] = v[1] = v[2] = v[3] = vids[l]; break;
            case kInInstanceId: v[0] = v[1] = v[2] = v[3] = instance; break;
            default: v[0] = in.value[0], v[1] = in.value[1], v[2] = in.value[2], v[3] = in.value[3]; break;
            }
            for (int c = 0; c < 4; ++c) r[l / ip::kLanes].v[c][l % ip::kLanes] = v[c];
        }
    }
    const uint32_t alive = vm.run((1u << n) - 1, false);
    for (uint32_t l = 0; l < n; ++l) {
        Vtx* v = vtx(slots[l]);
        if (tep || gsp) hand_over(vm, tep ? tins : gins, l, v, alive >> l & 1);
        else store_vertex(vm, l, v, alive >> l & 1);
    }
}

// The outputs of lane l that the next shader takes, in the order of its inputs
void Ctx::hand_over(ip::Machine& m, const Vec<uint32_t>& regs, uint32_t l, Vtx* v, bool alive) {
    v->code = alive ? 0 : kCodeKilled;
    uint32_t* at = reinterpret_cast<uint32_t*>(attr(v));
    for (uint32_t r : regs)
        for (uint32_t c = 0; c < 4; ++c) *at++ = r == kNone ? 0u : m.out(r, l / ip::kLanes)->v[c][l % ip::kLanes];
}

// The outputs of a lane as a vertex for clipping, rasterization and capture
void Ctx::store_vertex(ip::Machine& m, uint32_t lane, Vtx* v, bool alive) {
    const uint32_t g = lane / ip::kLanes, l = lane % ip::kLanes;
    float* at = attr(v);
    for (uint32_t k = 0; k < ncd + ncull; ++k) at[cd_off + k] = 0.0f;
    v->clip[0] = v->clip[1] = v->clip[2] = v->clip[3] = 0.0f;
    v->psize = point_size, v->layer = v->view = 0;
    for (const VsOut& o : vouts) {
        const ip::Reg& r = *m.out(o.reg, g);
        if (o.kind == kOutPos) {
            for (int c = 0; c < 4; ++c) v->clip[c] = f(r.v[c][l]);
        } else if (o.kind == kOutPsize) {
            v->psize = fm::clamp(f(r.v[0][l]), 1.0f, kMaxWide);
        } else if (o.kind == kOutLayer) {
            v->layer = r.v[0][l];
        } else if (o.kind == kOutView) {
            v->view = view_of(r.v[0][l]);
        } else {
            for (int c = 0; c < 4; ++c)
                if (o.dst[c] != kNone) __builtin_memcpy(at + o.dst[c], &r.v[c][l], 4); // raw bits: flat integers
        }
    }
    uint32_t w = cap_off;
    for (const Capture& c : caps)
        for (uint32_t k = 0; k < c.d.count; ++k, ++w) {
            const uint32_t bits = c.reg == kNone ? 0u : m.out(c.reg, g)->v[c.d.first + k][l];
            __builtin_memcpy(at + w, &bits, 4);
        }
    v->code = alive ? outcode(v) : kCodeKilled;
    if (!(v->code & (kCodeKilled | 1ull << kPlaneW))) to_window(v);
}

// ---------------------------------------------------------------------------------------------
// Tessellation, one patch at a time

// Runs the control shader on the open patch, four invocations together, those of a patch up to each barrier in turn
bool Ctx::control() {
    const ip::Info& ci = ip::info(tcp);
    const uint32_t nv = st->patch_vertices;
    for (uint32_t& w : pmem) w = 0;
    for (uint32_t i = 0; i < ci.inputs; ++i) {
        const Sem sem = ip::input(tcp, i).sem;
        for (uint32_t k = 0; k < (shader::prim_input(sem) ? 1 : nv); ++k) {
            const uint32_t* at = reinterpret_cast<const uint32_t*>(attr(vtx(patch[k]))) + 4 * i;
            for (uint32_t c = 0; c < 4; ++c)
                for (uint32_t l = 0; l < ip::kLanes; ++l)
                    tcm.in(i, k)->v[c][l] = sem == Sem::kPrimitiveId ? prim_id : sem == Sem::kPatchVertices ? nv : at[c];
        }
    }
    const uint32_t groups = (ci.patch_vertices + ip::kLanes - 1) / ip::kLanes;
    auto enter = [&](uint32_t g) {
        uint32_t id[ip::kLanes], lanes = 0;
        for (uint32_t l = 0; l < ip::kLanes; ++l) id[l] = g * ip::kLanes + l, lanes |= uint32_t{id[l] < ci.patch_vertices} << l;
        tcm.set_patch(pmem.data(), id, ip::kLanes);
        for (uint32_t i = 0; i < ci.inputs; ++i)
            if (ip::input(tcp, i).sem == Sem::kInvocationId)
                for (uint32_t l = 0; l < ip::kLanes; ++l) tcm.in(i)->v[0][l] = id[l];
        return lanes;
    };
    if (!ci.barrier || groups == 1) {
        for (uint32_t g = 0; g < groups; ++g) tcm.run(enter(g), false);
        return true;
    }
    while (tctx.size() < groups) {
        ip::Machine::Context* c = gpu::make<ip::Machine::Context>();
        if (!c || !tctx.push(c)) return gpu::destroy(c), false;
    }
    for (uint32_t g = 0; g < groups; ++g) {
        tcm.start(enter(g), false, true);
        if (!tcm.fork(*tctx[g])) return false;
    }
    for (bool more = true; more;) {
        more = false;
        for (uint32_t g = 0; g < groups; ++g) {
            tcm.swap(*tctx[g]);
            (void)enter(g);
            more |= !tcm.resume();
            tcm.swap(*tctx[g]);
        }
    }
    return true;
}

void Ctx::patch_prims() {
    for (uint32_t k = 0; k < st->patch_vertices; ++k)
        if (vtx(patch[k])->code & kCodeKilled) return;
    stat(abi::PipeQueryType::kTcsPatches);
    if (!control()) return;
    const ip::Info &ci = ip::info(tcp), &ei = ip::info(tep);
    float outer[4] = {}, inner[2] = {};
    const uint32_t oo = ip::find_output(tcp, Sem::kTessOuter, 0), oi = ip::find_output(tcp, Sem::kTessInner, 0);
    for (uint32_t c = 0; c < 4 && oo != kNone; ++c) outer[c] = f(pmem[ip::patch_word(ci, 0, oo, c)]);
    for (uint32_t c = 0; c < 2 && oi != kNone; ++c) inner[c] = f(pmem[ip::patch_word(ci, 0, oi, c)]);
    if (!tess::tessellate(ei.domain, ei.spacing, ei.ccw, ei.point_mode, outer, inner, tess) || tess.points.empty()) return;
    const uint32_t n = static_cast<uint32_t>(tess.points.size()), ni = static_cast<uint32_t>(tess.index.size());
    stat(abi::PipeQueryType::kTesInvocations, n);
    if (const size_t words = (size_t{kTessBase} + n) * vstride; words > vbuf.size() && !vbuf.resize(words)) return;

    for (const Link& k : tlink)
        for (uint32_t v = 0; v < (k.patch ? 1 : ei.vertices); ++v)
            for (uint32_t c = 0; c < 4; ++c) {
                const uint32_t w = k.out == kNone || v >= ci.patch_vertices ? 0 : pmem[ip::patch_word(ci, v, k.out, c)];
                for (uint32_t l = 0; l < ip::kLanes; ++l) tem.in(k.in, v)->v[c][l] = w;
            }
    uint32_t coord = kNone;
    for (uint32_t i = 0; i < ei.inputs; ++i) {
        const Sem sem = ip::input(tep, i).sem;
        if (sem == Sem::kTessCoord) coord = i;
        if (sem == Sem::kPrimitiveId || sem == Sem::kPatchVertices)
            for (uint32_t& w : tem.in(i)->v[0]) w = sem == Sem::kPrimitiveId ? prim_id : ci.patch_vertices;
    }
    for (uint32_t i = 0; i < n; i += ip::kLanes) {
        const uint32_t m = n - i < ip::kLanes ? n - i : ip::kLanes;
        for (uint32_t l = 0; l < m && coord != kNone; ++l) {
            const tess::Point& p = tess.points[i + l];
            ip::Reg& r = *tem.in(coord);
            r.v[0][l] = u(p.u), r.v[1][l] = u(p.v);
            r.v[2][l] = u(ei.domain == shader::Domain::kTriangles ? 1.0f - p.u - p.v : 0.0f);
        }
        const uint32_t alive = tem.run((1u << m) - 1, false);
        for (uint32_t l = 0; l < m; ++l) {
            Vtx* v = vtx(static_cast<int32_t>(kTessBase + i + l));
            v->edge = 1;
            if (gsp) hand_over(tem, gins, l, v, alive >> l & 1);
            else store_vertex(tem, l, v, alive >> l & 1);
        }
    }
    auto slot = [&](uint32_t i) { return static_cast<int32_t>(kTessBase + tess.index[i]); };
    for (uint32_t i = 0; i < ni;) {
        stip = 0;
        if (ei.point_mode) point_prim(slot(i)), ++i;
        else if (ei.domain == shader::Domain::kIsolines) line_prim(slot(i), slot(i + 1)), i += 2;
        else tri(slot(i), slot(i + 1), slot(i + 2)), i += 3;
    }
}

// ---------------------------------------------------------------------------------------------
// Geometry shader, one input primitive at a time

void Ctx::geometry(const int32_t* slots, uint32_t n) {
    const uint32_t nin = ip::info(gsp).inputs, nv = ip::info(gsp).vertices;
    if (n != nv) return;
    for (uint32_t k = 0; k < n; ++k) {
        const Vtx* v = vtx(slots[k]);
        if (v->code & kCodeKilled) return;
        const uint32_t* at = reinterpret_cast<const uint32_t*>(attr(v));
        for (uint32_t i = 0; i < nin; ++i)
            for (uint32_t c = 0; c < 4; ++c) gm.in(i, k)->v[c][0] = i == gprim_in ? prim_id : at[4 * i + c];
    }
    in_gs = true;
    stat(abi::PipeQueryType::kGsInvocations, ip::info(gsp).gs_invocations);
    for (uint32_t i = 0; i < ip::info(gsp).gs_invocations; ++i) {
        if (ginv_in != kNone) gm.in(ginv_in, 0)->v[0][0] = i;
        gcount = gn = 0;
        gm.run(1, false);
    }
    in_gs = false;
}

void Ctx::emit(bool end, uint32_t stream) {
    if (end) {
        gn = 0;
        return;
    }
    const ip::Info& gi = ip::info(gsp);
    if (gcount >= gi.gs_max_vertices) return;
    ++gcount;
    const int32_t s = static_cast<int32_t>(kGsBase + gnext);
    gnext = (gnext + 1) % kGsRing;
    store_vertex(gm, 0, vtx(s), true);
    vtx(s)->edge = 1;
    if (stream) return void(capture(&s, 1, stream)); // points that are not rasterized
    if (!gn) stip = 0;
    if (gi.gs_out == shader::GsPrim::kPoints || gn >= (gi.gs_out == shader::GsPrim::kLines ? 1u : 2u)) stat(abi::PipeQueryType::kGsPrims);
    if (gi.gs_out == shader::GsPrim::kPoints) point_prim(s);
    else if (gi.gs_out == shader::GsPrim::kLines) gn ? line_prim(gb, s) : void();
    else if (gn >= 2) !(gn & 1) ? tri(ga, gb, s) : flat_first ? tri(ga, s, gb) : tri(gb, ga, s);
    ga = gb, gb = s;
    ++gn;
}

// Selects the layer the following primitive is drawn to; false if the targets have no such layer
bool Ctx::to_layer(uint32_t l) {
    if (l == cur_layer) return true;
    if (l >= layers) return layers == 1;
    cur_layer = l;
    for (uint32_t i = 0; i < nrt; ++i) rt[i].base = rt[i].base0 + l * rt[i].layer_stride;
    if (ds_on) {
        ds.z.base = ds.z.base0 + l * ds.z.layer_stride;
        if (ds.separate.base0) ds.separate.base = ds.separate.base0 + l * ds.separate.layer_stride;
    }
    return true;
}

// Layer and viewport of a primitive are those of its provoking vertex: the others move there, as copies
bool Ctx::select(const Vtx* prov, Vtx** v, uint32_t n) {
    scratch_used = 0, cur_view = prov->view;
    for (uint32_t i = 0; i < n; ++i) {
        if (v[i]->view == cur_view || (v[i]->code & kCodeKilled)) continue;
        Vtx* c = new_vtx();
        if (!c) return false;
        __builtin_memcpy(c, v[i], size_t(vstride) * 4);
        c->view = cur_view, c->code = outcode(c);
        if (!(c->code & (kCodeKilled | 1ull << kPlaneW))) to_window(c);
        v[i] = c;
    }
    return views[cur_view].on && to_layer(prov->layer);
}

// ---------------------------------------------------------------------------------------------
// Primitive assembly across vertex batches

void Ctx::restart() {
    if (draw.prim == PipePrim::kLineLoop && an >= 2) line_prim(ab, af), prim_done();
    if (draw.prim == PipePrim::kPolygon && an >= 3) prim_done();
    if (draw.prim == PipePrim::kTriangleStripAdj && an >= 6) strip_adj(an / 2 - 3, true);
    an = 0, aa = ab = af = -1, stip = 0;
}

// Triangle i of a strip with adjacency (GL 3.2 table 2.4); hist ends with vertex an, counted from 1 as there
void Ctx::strip_adj(uint32_t i, bool last) {
    const uint32_t b = 2 * i, lo = an - kHistory; // hist[0] is vertex lo + 1
    auto v = [&](uint32_t k) { return hist[k - lo - 1]; };
    int32_t s[6] = {v(b + 1), 0, v(b + 3), 0, v(b + 5), 0};
    const int32_t before = i ? v(b - 1) : v(2), side = v(b + 4), after = v(last ? b + 6 : b + 7);
    if (!(i & 1)) s[1] = before, s[3] = after, s[5] = side;
    else s[0] = v(b + 3), s[2] = v(b + 1), s[1] = before, s[3] = side, s[5] = after;
    if (gsp) geometry(s, 6);
    else (i & 1) && flat_first ? tri(s[2], s[4], s[0]) : tri(s[0], s[2], s[4]);
    prim_done();
}

void Ctx::put_adj(int32_t s) {
    for (uint32_t k = 0; k + 1 < kHistory; ++k) hist[k] = hist[k + 1];
    hist[kHistory - 1] = s;
    ++an;
    const int32_t *l4 = hist + kHistory - 4, *l6 = hist + kHistory - 6;
    switch (draw.prim) {
    case PipePrim::kLinesAdj:
    case PipePrim::kLineStripAdj:
        if (draw.prim == PipePrim::kLinesAdj ? an % 4 != 0 : an < 4) return;
        if (draw.prim == PipePrim::kLinesAdj) stip = 0;
        if (gsp) geometry(l4, 4);
        else line_prim(l4[1], l4[2]);
        break;
    case PipePrim::kTrianglesAdj:
        if (an % 6) return;
        if (gsp) geometry(l6, 6);
        else tri(l6[0], l6[2], l6[4]);
        break;
    default:
        if (an >= 8 && !(an & 1)) strip_adj((an - 8) / 2, false);
        return;
    }
    prim_done();
}

// last: s ends the primitive (draw end or restart next), closing a polygon
void Ctx::put(int32_t s, bool last) {
    bool done = false;
    switch (draw.prim) {
    case PipePrim::kPoints: point_prim(s), done = true; break;
    case PipePrim::kLines:
        if ((done = an & 1)) stip = 0, line_prim(ab, s);
        break;
    case PipePrim::kLineStrip:
        if ((done = an)) line_prim(ab, s);
        break;
    case PipePrim::kLineLoop:
        if (!an) af = s;
        else line_prim(ab, s), done = true;
        break;
    case PipePrim::kTriangles:
        if (an % 3 == 0) aa = s;
        else if (an % 3 == 2) tri(aa, ab, s, edge_bits(aa, ab, s, 7)), done = true;
        break;
    case PipePrim::kTriangleStrip:
        if ((done = an >= 2)) {
            if (!((an - 2) & 1)) tri(aa, ab, s);
            else if (flat_first) tri(aa, s, ab);
            else tri(ab, aa, s);
        }
        aa = ab;
        break;
    case PipePrim::kTriangleFan:
        if (!an) af = s;
        else if ((done = an >= 2)) flat_first ? tri(ab, s, af) : tri(af, ab, s);
        break;
    // Split along the diagonal to the last vertex; the diagonal is no boundary edge
    case PipePrim::kQuads:
        if (an % 4 == 0) af = s;
        else if (an % 4 == 1) aa = s;
        else if ((done = an % 4 == 3)) tri(af, aa, s, edge_bits(af, aa, s, 5)), tri(aa, ab, s, edge_bits(aa, ab, s, 3));
        break;
    case PipePrim::kQuadStrip:
        if ((done = an >= 3 && (an & 1))) tri(af, aa, s, 3), tri(ab, af, s, 5);
        af = aa, aa = ab;
        break;
    case PipePrim::kPolygon:
        if (!an) af = s;
        else if (an >= 2) tri(af, ab, s, edge_bits(af, ab, s, (an == 2 ? 1 : 0) | 2 | (last ? 4 : 0)), vtx(af));
        break;
    case PipePrim::kPatches:
        patch[an % st->patch_vertices] = s;
        if ((done = (an + 1) % st->patch_vertices == 0)) patch_prims();
        break;
    default: return put_adj(s);
    }
    if (done) prim_done();
    ab = s;
    ++an;
}

// Moves vertices still referenced by the assembler into the carry slots of the next batch.
void Ctx::carry() {
    int32_t* refs[kCarry] = {&af, &aa, &ab};
    for (uint32_t k = 0; k < kHistory; ++k) refs[3 + k] = &hist[k];
    for (uint32_t k = 0; k < shader::kMaxPatchVertices; ++k) refs[3 + kHistory + k] = &patch[k];
    const int32_t stage = kCarry + kBatch;
    for (int32_t i = 0; i < int32_t{kCarry}; ++i)
        if (*refs[i] >= 0) __builtin_memcpy(vtx(stage + i), vtx(*refs[i]), size_t(vstride) * 4);
    for (int32_t i = 0; i < int32_t{kCarry}; ++i)
        if (*refs[i] >= 0) {
            __builtin_memcpy(vtx(i), vtx(stage + i), size_t(vstride) * 4);
            *refs[i] = i;
        }
}

void Ctx::run() {
    const pipe::IndexBuffer& ib = st->ib;
    const uint32_t ibytes = ib.index_bytes;
    const bool indexed = draw.indexed && (ibytes == 1 || ibytes == 2 || ibytes == 4);
    if (draw.indexed && !indexed) return;
    const uint8_t* ip = nullptr;
    uint64_t isize = 0;
    if (indexed && ib.mem.vram < vram_size) {
        ip = mem_at(vram, ib.mem.vram);
        isize = ib.mem.size < vram_size - ib.mem.vram ? ib.mem.size : vram_size - ib.mem.vram;
    }
    const uint32_t imask = ibytes == 4 ? 0xffffffffu : (1u << (8 * ibytes)) - 1;
    const uint32_t restart_idx = ib.restart_index & imask;
    for (instance = 0; instance < draw.instances; ++instance) {
        an = 0, aa = ab = af = -1, prim_id = 0;
        for (int32_t& h : hist) h = -1;
        for (int32_t& h : patch) h = -1;
        for (uint32_t pos = 0; pos < draw.count;) {
            carry();
            const uint32_t nb = draw.count - pos < kBatch ? draw.count - pos : kBatch;
            ++gen;
            int32_t next = kCarry, pslot[ip::kRunLanes];
            uint32_t pvid[ip::kRunLanes], np = 0;
            for (uint32_t e = 0; e < nb; ++e) {
                uint32_t vid;
                if (indexed) {
                    const uint64_t off = (uint64_t{draw.first} + pos + e) * ibytes;
                    uint32_t raw = 0;
                    if (ip && off + ibytes <= isize) raw = ibytes == 1 ? ip[off] : ibytes == 2 ? ld16(ip + off) : ld32(ip + off);
                    if (ib.restart && raw == restart_idx) {
                        eslot[e] = -1;
                        continue;
                    }
                    vid = raw + static_cast<uint32_t>(draw.base_vertex);
                    HashEnt* h = hash.data();
                    uint32_t k = (vid * 0x9e3779b1u) >> (32 - kHashBits);
                    while (h[k].gen == gen && h[k].key != vid) k = (k + 1) & ((1u << kHashBits) - 1);
                    if (h[k].gen == gen) {
                        eslot[e] = static_cast<int32_t>(h[k].slot);
                        continue;
                    }
                    h[k] = {vid, static_cast<uint32_t>(next), gen};
                } else {
                    vid = draw.first + pos + e;
                }
                stat(abi::PipeQueryType::kVsInvocations);
                eslot[e] = next;
                pslot[np] = next++, pvid[np] = vid;
                if (++np == ip::kRunLanes) shade(pslot, pvid, np), np = 0;
            }
            if (np) shade(pslot, pvid, np);
            for (uint32_t e = 0; e < nb; ++e) {
                if (eslot[e] < 0) {
                    restart();
                    continue;
                }
                stat(abi::PipeQueryType::kIaVertices);
                bool last = pos + e + 1 == draw.count;
                if (!last && e + 1 < nb) {
                    last = eslot[e + 1] < 0;
                } else if (!last && indexed && ib.restart) {
                    const uint64_t off = (uint64_t{draw.first} + pos + e + 1) * ibytes;
                    if (ip && off + ibytes <= isize)
                        last = (ibytes == 1 ? ip[off] : ibytes == 2 ? ld16(ip + off) : ld32(ip + off)) == restart_idx;
                }
                put(eslot[e], last);
            }
            pos += nb;
        }
        restart();
    }
}

// ---------------------------------------------------------------------------------------------
// Clipping

Vtx* Ctx::new_vtx() {
    if (scratch_used >= scratch_cap) return nullptr;
    return reinterpret_cast<Vtx*>(scratch.data() + size_t(scratch_used++) * vstride);
}

// Point on segment a (inside) -> b at clip-space parameter t; noperspective attributes use the
// matching screen-space parameter.
Vtx* Ctx::lerp_vtx(const Vtx* a, const Vtx* b, float t) {
    Vtx* n = new_vtx();
    if (!n) return nullptr;
    for (int c = 0; c < 4; ++c) n->clip[c] = a->clip[c] + (b->clip[c] - a->clip[c]) * t;
    const float* aa_ = attr(a);
    const float* ba = attr(b);
    float* na = attr(n);
    for (uint32_t k = 0; k < n_lin; ++k) na[k] = aa_[k] + (ba[k] - aa_[k]) * t;
    if (n_np > n_lin) {
        const float wd = (1.0f - t) * a->clip[3] + t * b->clip[3];
        const float us = wd != 0.0f ? t * b->clip[3] / wd : t;
        for (uint32_t k = n_lin; k < n_np; ++k) na[k] = aa_[k] + (ba[k] - aa_[k]) * us;
    }
    __builtin_memcpy(na + n_np, aa_ + n_np, size_t(n_flat - n_np) * 4);
    for (uint32_t k = cd_off; k < nattr; ++k) na[k] = aa_[k] + (ba[k] - aa_[k]) * t;
    n->psize = a->psize, n->code = 0, n->view = a->view;
    return n;
}

// edges: bit k set if the edge from vertex k to the next is a polygon boundary edge
// Writes the vertices of a primitive to the stream buffers if it fits in all of them; false without rasterization
bool Ctx::capture(const int32_t* slots, uint32_t n, uint32_t stream) {
    const pipe::StreamOut& so = st->so;
    auto* count = prims ? &prims->stream[stream] : nullptr;
    uint32_t& at = so_verts[stream];
    bool &full = so_full[stream], any = false;
    if (count) ++count->generated;
    for (uint32_t b = 0; b < so.nbuf; ++b) {
        if (so.buf[b].stream != stream) continue;
        any = true;
        full |= so.buf[b].mem.vram >= vram_size || so.buf[b].mem.size > vram_size - so.buf[b].mem.vram ||
                (uint64_t{at} + n) * so.buf[b].stride > so.buf[b].mem.size;
    }
    if (!any || full) return raster_on;
    if (count) ++count->written, count->vertices += n;
    for (uint32_t i = 0; i < n; ++i, ++at) {
        const float* src = attr(vtx(slots[i])) + cap_off;
        for (const Capture& c : caps) {
            const pipe::StreamBuffer& b = so.buf[c.d.buffer];
            if (b.stream == stream) __builtin_memcpy(mem_at(vram, b.mem.vram) + uint64_t{at} * b.stride + c.d.offset, src, c.d.count * 4u);
            src += c.d.count;
        }
    }
    return raster_on;
}

// Dropped by a cull distance negative or NaN at all its vertices
bool Ctx::culled(Vtx* const* v, uint32_t n) const {
    for (uint32_t k = 0; k < ncull; ++k) {
        bool all = true;
        for (uint32_t i = 0; i < n && all; ++i) all = !(attr(v[i])[cd_off + ncd + k] >= 0.0f);
        if (all) return true;
    }
    return false;
}

void Ctx::tri(int32_t i0, int32_t i1, int32_t i2, uint8_t edges, const Vtx* prov) {
    const int32_t so_slots[3] = {i0, i1, i2};
    if (gsp && !in_gs) return geometry(so_slots, 3);
    if (!capture(so_slots, 3)) return;
    stat(abi::PipeQueryType::kClipInvocations);
    Vtx* v[3] = {vtx(i0), vtx(i1), vtx(i2)};
    if (!prov) prov = flat_first ? v[0] : v[2];
    if (!select(prov, v, 3) || culled(v, 3)) return;
    if (geom) {
        const uint64_t co = v[0]->code | v[1]->code | v[2]->code, ca = v[0]->code & v[1]->code & v[2]->code;
        if ((co & kCodeKilled) || (ca & ~0x7full)) return;
        if (co & ~0x7full) {
            Vtx** in = poly[0].data();
            uint32_t n = 3;
            for (uint32_t i = 0; i < 3; ++i) in[i] = v[i];
            for (uint32_t p = kPlaneUser; p < kPlaneUser + ncd && n >= 3; ++p) {
                if (!(co >> p & 1)) continue;
                Vtx** out = in == poly[0].data() ? poly[1].data() : poly[0].data();
                uint32_t m = 0;
                for (uint32_t i = 0; i < n; ++i) {
                    Vtx* a = in[i];
                    Vtx* b = in[(i + 1) % n];
                    const float da = dist(a, p), db = dist(b, p);
                    const bool ia = da >= 0.0f, ib_ = db >= 0.0f;
                    if (ia) out[m++] = a;
                    if (ia != ib_) {
                        Vtx* x = ia ? lerp_vtx(a, b, da / (da - db)) : lerp_vtx(b, a, db / (db - da));
                        if (!x) return;
                        out[m++] = x;
                    }
                }
                in = out, n = m;
            }
            if (n < 3) return;
            for (uint32_t i = 1; i + 1 < n; ++i) {
                Vtx* tv[3] = {in[0], in[i], in[i + 1]};
                emit_geom(PipePrim::kTriangles, tv, 3);
            }
            return;
        }
        if (prov != (flat_first ? v[0] : v[2])) {
            Vtx* r[3] = {v[0], v[1], v[2]};
            if (prov == v[1]) { r[0] = v[1], r[1] = v[2], r[2] = v[0]; }
            else if (prov == v[2] && flat_first) { r[0] = v[2], r[1] = v[0], r[2] = v[1]; }
            else if (prov == v[0] && !flat_first) { r[0] = v[1], r[1] = v[2], r[2] = v[0]; }
            if (!flat_first && prov == v[1]) { r[0] = v[2], r[1] = v[0], r[2] = v[1]; }
            emit_geom(PipePrim::kTriangles, r, 3);
        } else {
            emit_geom(PipePrim::kTriangles, v, 3);
        }
        return;
    }
    const uint64_t co = v[0]->code | v[1]->code | v[2]->code, ca = v[0]->code & v[1]->code & v[2]->code;
    if ((co & kCodeKilled) || ca) return;
    // bit 0: edge to the next vertex is a boundary edge, bit 1: original vertex
    uint8_t fl[3] = {uint8_t(2 | (edges & 1)), uint8_t(2 | (edges >> 1 & 1)), uint8_t(2 | (edges >> 2 & 1))};
    if (!co) return stat(abi::PipeQueryType::kClipPrims), polygon(v, fl, 3, prov);

    // Sutherland-Hodgman; w-related planes first, each edge interpolated from its inside end.
    Vtx** in = poly[0].data();
    uint8_t* fin = pflag[0].data();
    uint32_t n = 3;
    for (uint32_t i = 0; i < 3; ++i) in[i] = v[i], fin[i] = fl[i];
    constexpr uint8_t kOrder[] = {6, 4, 5, 0, 1, 2, 3};
    for (uint32_t pi = 0; pi < 7 + ncd && n >= 3; ++pi) {
        const uint32_t p = pi < 7 ? kOrder[pi] : pi + 1;
        if (!(co >> p & 1)) continue;
        Vtx** out = in == poly[0].data() ? poly[1].data() : poly[0].data();
        uint8_t* fout = fin == pflag[0].data() ? pflag[1].data() : pflag[0].data();
        uint32_t m = 0;
        for (uint32_t i = 0; i < n; ++i) {
            Vtx* a = in[i];
            Vtx* b = in[(i + 1) % n];
            const float da = dist(a, p), db = dist(b, p);
            const bool ia = da >= 0.0f, ib_ = db >= 0.0f;
            if (ia) out[m] = a, fout[m++] = fin[i];
            if (ia != ib_) {
                Vtx* x = ia ? lerp_vtx(a, b, da / (da - db)) : lerp_vtx(b, a, db / (db - da));
                if (!x) return;
                out[m] = x, fout[m++] = ia ? 0 : (fin[i] & 1);
            }
        }
        in = out, fin = fout, n = m;
    }
    if (n < 3) return;
    for (uint32_t i = 0; i < n; ++i)
        if (!(fin[i] & 2)) to_window(in[i]);
    stat(abi::PipeQueryType::kClipPrims);
    polygon(in, fin, n, prov);
}

void Ctx::line_prim(int32_t i0, int32_t i1) {
    const int32_t so_slots[2] = {i0, i1};
    if (gsp && !in_gs) return geometry(so_slots, 2);
    if (!capture(so_slots, 2)) return;
    stat(abi::PipeQueryType::kClipInvocations);
    Vtx* v[2] = {vtx(i0), vtx(i1)};
    const bool drawn = select(v[flat_first ? 0 : 1], v, 2) && !culled(v, 2);
    if (geom) {
        if (!drawn) return;
        Vtx *a = v[0], *b = v[1];
        const uint64_t co = a->code | b->code;
        if ((co & kCodeKilled) || ((a->code & b->code) & ~0x7full)) return;
        if (co & ~0x7full) {
            float t0 = 0.0f, t1 = 1.0f;
            for (uint32_t p = kPlaneUser; p < kPlaneUser + ncd; ++p) {
                if (!(co >> p & 1)) continue;
                const float da = dist(a, p), db = dist(b, p);
                if (da < 0.0f && db < 0.0f) return;
                if (da < 0.0f) t0 = fm::max(t0, da / (da - db));
                else if (db < 0.0f) t1 = fm::min(t1, da / (da - db));
            }
            if (!(t0 < t1)) return;
            Vtx* na = t0 > 0.0f ? lerp_vtx(a, b, t0) : a;
            Vtx* nb = t1 < 1.0f ? lerp_vtx(a, b, t1) : b;
            if (!na || !nb) return;
            Vtx* lv[2] = {na, nb};
            emit_geom(PipePrim::kLines, lv, 2);
            return;
        }
        emit_geom(PipePrim::kLines, v, 2);
        return;
    }
    Vtx *a = v[0], *b = v[1];
    const uint64_t co = a->code | b->code;
    if ((co & kCodeKilled) || (a->code & b->code)) return;
    const float* flat = attr(flat_first ? a : b);
    if (!drawn) return;
    if (!co) return stat(abi::PipeQueryType::kClipPrims), line(a, b, true, 0.0f, flat);
    float t0 = 0.0f, t1 = 1.0f;
    for (uint32_t p = 0; p < kPlaneUser + ncd; ++p) {
        if (!(co >> p & 1)) continue;
        const float da = dist(a, p), db = dist(b, p);
        if (da < 0.0f && db < 0.0f) return;
        if (da < 0.0f) t0 = fm::max(t0, da / (da - db));
        else if (db < 0.0f) t1 = fm::min(t1, da / (da - db));
    }
    if (!(t0 < t1)) return;
    Vtx* na = t0 > 0.0f ? lerp_vtx(a, b, t0) : a;
    Vtx* nb = t1 < 1.0f ? lerp_vtx(a, b, t1) : b;
    if (!na || !nb) return;
    if (na != a) to_window(na);
    if (nb != b) to_window(nb);
    stat(abi::PipeQueryType::kClipPrims);
    line(na, nb, true, 0.0f, flat);
}

void Ctx::point_prim(int32_t i0) {
    if (gsp && !in_gs) return geometry(&i0, 1);
    if (!capture(&i0, 1)) return;
    stat(abi::PipeQueryType::kClipInvocations);
    Vtx* v = vtx(i0);
    if (!select(v, &v, 1) || culled(&v, 1)) return;
    if (geom) {
        if (v->code & (kCodeKilled | ~0xffull)) return;
        emit_geom(PipePrim::kPoints, &v, 1);
        return;
    }
    const float x = v->clip[0], y = v->clip[1], w = v->clip[3];
    if (v->code & (kCodeKilled | 0x70 | ~0xffull)) return; // near, far, w and user planes
    if (!(x >= -w && x <= w && y >= -w && y <= w)) return;  // points are clipped by their center
    stat(abi::PipeQueryType::kClipPrims);
    point(v, true, 0.0f, attr(v));
}

// ---------------------------------------------------------------------------------------------
// Polygons, lines and points to triangles

float Ctx::poly_offset(const float* x, const float* y, const float* z, float zmax) const {
    const float ax = x[1] - x[0], ay = y[1] - y[0], bx = x[2] - x[0], by = y[2] - y[0];
    const float area = ax * by - bx * ay;
    float m = 0.0f;
    if (area != 0.0f) {
        const float dzdx = ((z[1] - z[0]) * by - (z[2] - z[0]) * ay) / area;
        const float dzdy = ((z[2] - z[0]) * ax - (z[1] - z[0]) * bx) / area;
        m = fm::max(fm::fabs(dzdx), fm::fabs(dzdy));
    }
    float r = zres;
    if (!r) { // float depth: 2^(e - 23) for the largest depth exponent of the primitive
        const int32_t e = static_cast<int32_t>((fm::bits(zmax) >> 23) & 0xff) - 23;
        r = fm::from_bits(static_cast<uint32_t>(e > 1 ? e : 1) << 23);
    }
    float o = m * st->rs.offset_factor + r * st->rs.offset_units;
    const float c = st->rs.offset_clamp;
    if (c > 0.0f) o = fm::min(o, c);
    else if (c < 0.0f) o = fm::max(o, c);
    return fm::isnan(o) ? 0.0f : o;
}

void Ctx::polygon(Vtx* const* pv, const uint8_t* fl, uint32_t n, const Vtx* prov) {
    int32_t* X = snap.data();
    int32_t* Y = X + n;
    for (uint32_t i = 0; i < n; ++i) X[i] = fm::iround(pv[i]->win[0] * kSub), Y[i] = fm::iround(pv[i]->win[1] * kSub);
    int64_t area = 0, best = 0;
    uint32_t bi = 1;
    for (uint32_t i = 1; i + 1 < n; ++i) {
        const int64_t a = int64_t{X[i] - X[0]} * (Y[i + 1] - Y[0]) - int64_t{X[i + 1] - X[0]} * (Y[i] - Y[0]);
        area += a;
        if ((a < 0 ? -a : a) > best) best = a < 0 ? -a : a, bi = i;
    }
    if (!area) return;
    const bool front = (area < 0) == front_ccw; // negative area is counter-clockwise with y down
    const abi::PipeCull cull = st->rs.cull;
    if (cull == abi::PipeCull::kFrontAndBack || (cull == abi::PipeCull::kFront && front) ||
        (cull == abi::PipeCull::kBack && !front))
        return;
    const PipePolyMode mode = front ? st->rs.poly_front : st->rs.poly_back;
    const uint32_t oflag = mode == PipePolyMode::kFill   ? abi::kPipeRsOffsetFill
                           : mode == PipePolyMode::kLine ? abi::kPipeRsOffsetLine
                                                         : abi::kPipeRsOffsetPoint;
    float offset = 0.0f;
    if (st->rs.flags & oflag) {
        const float x[3] = {pv[0]->win[0], pv[bi]->win[0], pv[bi + 1]->win[0]};
        const float y[3] = {pv[0]->win[1], pv[bi]->win[1], pv[bi + 1]->win[1]};
        const float z[3] = {pv[0]->win[2], pv[bi]->win[2], pv[bi + 1]->win[2]};
        float zmax = 0.0f;
        for (uint32_t i = 0; i < n; ++i) zmax = fm::max(zmax, fm::fabs(pv[i]->win[2]));
        offset = poly_offset(x, y, z, zmax);
    }
    const float* flat = attr(prov);
    if (mode == PipePolyMode::kFill) {
        Tri t;
        t.flat = flat, t.front = front, t.kind = kPrimTri, t.offset = offset, t.rect = &views[cur_view].tri;
        t.px = t.py = t.psize = 0.0f;
        for (uint32_t i = 1; i + 1 < n; ++i) {
            const uint32_t idx[3] = {0, i, i + 1};
            const int64_t a = int64_t{X[i] - X[0]} * (Y[i + 1] - Y[0]) - int64_t{X[i + 1] - X[0]} * (Y[i] - Y[0]);
            if (!a || (a < 0) != (area < 0)) continue; // slivers from clipping round-off
            for (int k = 0; k < 3; ++k) {
                const Vtx* v = pv[idx[k]];
                t.X[k] = X[idx[k]], t.Y[k] = Y[idx[k]], t.z[k] = v->win[2], t.q[k] = v->win[3], t.a[k] = attr(v);
            }
            if (batch) {
                if (batch_failed || batch->vertices.size() + 3 > batch->limit) {
                    batch_failed = true;
                    return;
                }
                const auto& in = fins[batch->input];
                for (int k = 0; k < 3; ++k) {
                    const auto* v = pv[idx[k]];
                    const float* p = (in.kind == kFsFlat ? flat : attr(v)) + (front ? in.off : in.off_back);
                    if (!batch->vertices.push({v->win[0], v->win[1], v->win[2], v->win[3], {p[0], p[1], p[2], p[3]}}))
                        batch_failed = true;
                }
            } else raster(t);
        }
    } else if (mode == PipePolyMode::kLine) {
        stip = 0;
        for (uint32_t i = 0; i < n; ++i)
            if (fl[i] & 1) line(pv[i], pv[(i + 1) % n], front, offset, flat);
    } else {
        // Vertices starting a boundary edge (GL 2.1 section 3.5.4)
        for (uint32_t i = 0; i < n; ++i)
            if ((fl[i] & 3) == 3) point(pv[i], front, offset, flat);
    }
}

// Lines are parallelograms extended along the minor axis (GL aliased / Vulkan non-strict lines):
// one pixel per major-axis column for width 1, half-open at the end point.
void Ctx::line(const Vtx* a, const Vtx* b, bool front, float offset, const float* flat) {
    const float dx = b->win[0] - a->win[0], dy = b->win[1] - a->win[1];
    if (dx == 0.0f && dy == 0.0f) return;
    const float h = line_w * 0.5f;
    const float ox = fm::fabs(dx) >= fm::fabs(dy) ? 0.0f : h, oy = ox == 0.0f ? h : 0.0f;
    const Vtx* ends[4] = {a, b, b, a};
    const float sgn[4] = {-1.0f, -1.0f, 1.0f, 1.0f};
    int32_t X[4], Y[4];
    // Ends one sub-pixel back along the major axis: the start column is in and the end column out in every
    // direction (diamond exit at pixel centres), independent of the edge fill rule
    const int32_t bx = ox == 0.0f ? (dx > 0.0f ? 1 : -1) : 0, by = ox == 0.0f ? 0 : (dy > 0.0f ? 1 : -1);
    for (int k = 0; k < 4; ++k) {
        X[k] = fm::iround(fm::clamp(ends[k]->win[0] + sgn[k] * ox, -kCoordClamp, kCoordClamp) * kSub) - bx;
        Y[k] = fm::iround(fm::clamp(ends[k]->win[1] + sgn[k] * oy, -kCoordClamp, kCoordClamp) * kSub) - by;
    }
    Tri t;
    t.flat = flat, t.front = front, t.kind = kPrimLine, t.offset = offset, t.rect = &views[cur_view].line;
    t.px = t.py = t.psize = 0.0f;
    t.lx = a->win[0], t.ly = a->win[1], t.lcount = static_cast<uint32_t>(stip), t.ymajor = ox != 0.0f;
    if (line_aa) {
        // Antialiased: the rectangle of the line's width around the segment, grown one pixel for partial coverage
        const float len = fm::sqrt(dx * dx + dy * dy), ux = dx / len, uy = dy / len, ah = line_aw * 0.5f;
        t.aa = true, t.ux = ux, t.uy = uy, t.len = len, t.lh = ah, t.lstip = stip;
        stip += len;
        const float ex = ux, ey = uy, nx = -uy * (ah + 1.0f), ny = ux * (ah + 1.0f);
        const float cxs[4] = {a->win[0] - ex - nx, b->win[0] + ex - nx, b->win[0] + ex + nx, a->win[0] - ex + nx};
        const float cys[4] = {a->win[1] - ey - ny, b->win[1] + ey - ny, b->win[1] + ey + ny, a->win[1] - ey + ny};
        for (int k = 0; k < 4; ++k) {
            X[k] = fm::iround(fm::clamp(cxs[k], -kCoordClamp, kCoordClamp) * kSub);
            Y[k] = fm::iround(fm::clamp(cys[k], -kCoordClamp, kCoordClamp) * kSub);
        }
    } else {
        stip += static_cast<float>(fm::iround(fm::fabs(t.ymajor ? dy : dx)));
    }
    constexpr int kIdx[2][3] = {{0, 1, 2}, {0, 2, 3}};
    for (const auto& tri : kIdx) {
        for (int k = 0; k < 3; ++k) {
            const Vtx* v = ends[tri[k]];
            t.X[k] = X[tri[k]], t.Y[k] = Y[tri[k]], t.z[k] = v->win[2], t.q[k] = v->win[3], t.a[k] = attr(v);
        }
        raster(t);
    }
}

// flat: the provoking vertex's attributes for the points of an unfilled polygon (GL 3.2 section 2.19.7)
void Ctx::point(const Vtx* v, bool front, float offset, const float* flat) {
    const float s = v->psize, h = s * 0.5f + (point_aa ? 1.0f : 0.0f), x = v->win[0], y = v->win[1];
    const float cxs[4] = {x - h, x + h, x + h, x - h}, cys[4] = {y - h, y - h, y + h, y + h};
    Tri t;
    t.flat = flat ? flat : attr(v), t.front = front, t.kind = kPrimPoint, t.offset = offset, t.rect = &views[cur_view].point;
    t.px = x, t.py = y, t.psize = s, t.aa = point_aa;
    constexpr int kIdx[2][3] = {{0, 1, 2}, {0, 2, 3}};
    for (const auto& tri : kIdx) {
        for (int k = 0; k < 3; ++k) {
            t.X[k] = fm::iround(fm::clamp(cxs[tri[k]], -kCoordClamp, kCoordClamp) * kSub);
            t.Y[k] = fm::iround(fm::clamp(cys[tri[k]], -kCoordClamp, kCoordClamp) * kSub);
            t.z[k] = v->win[2], t.q[k] = v->win[3], t.a[k] = attr(v);
        }
        raster(t);
    }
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
        sxs[k] = -double(dy) * kSub, sys[k] = double(dx) * kSub, isx[k] = dy ? 1.0 / sxs[k] : 0.0;
        e0[k] = double(dx) * ((oy << kSubBits) + kHalf - t.Y[a]) - double(dy) * ((ox << kSubBits) + kHalf - t.X[a]);
        step[k] = VD{0.0, sxs[k], sys[k], sxs[k] + sys[k]};
    }
    prim_setup(t);
    Setup s;
    s.z0 = t.z[0] + t.offset, s.dz1 = t.z[1] - t.z[0], s.dz2 = t.z[2] - t.z[0];
    s.q0 = t.q[0], s.q1 = t.q[1], s.q2 = t.q[2];
    const float inv = 1.0f / fm::i64f(area);
    s.b1x = float(sxs[2]) * inv, s.b1y = float(sys[2]) * inv, s.b2x = float(sxs[0]) * inv, s.b2y = float(sys[0]) * inv;

    // Quad positions below are relative to ox. The span that any edge allows and the part of it inside all edges
    // come from divisions with a margin: quads outside of that part take the exact test.
    constexpr double kMargin = 1.0 / 64;
    const double xmax = px1 - ox;
    for (int32_t qy = oy; qy <= py1; qy += 2) {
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
        if (progress && (raster_pixels += 2u * (x1 - x0 + 1)) >= (1u << 19)) {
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
            quad(t, s, qx, qy, cov, __builtin_convertvector(e2x, VF) * inv, __builtin_convertvector(e0x, VF) * inv);
        }
    }
    if (frags.n) flush(t, s);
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

// Depth is clamped for the test and the buffer only, gl_FragCoord.z is not (GL 4.6 section 17.3.6)
uint32_t Ctx::depth_stencil(const float* z, int32_t qx, int32_t qy, uint32_t mask, bool front) const {
    alignas(16) float in[4];
    VF v;
    __builtin_memcpy(&v, z, 16);
    v = vclamp(v, splat(views[cur_view].zlo), splat(views[cur_view].zhi));
    __builtin_memcpy(in, &v, 16);
    return ds.quad(ds, qx, qy, in, mask, front);
}

// Coverage and the early tests of a quad
void Ctx::quad(const Tri& t, const Setup& s, int32_t qx, int32_t qy, uint32_t cov, VF b1, VF b2) {
    // Stipples (GL 2.1 sections 3.4.2, 3.5.6): the line counter counts fragments along the major axis
    const pipe::Raster& rs = st->rs;
    float* const aa_cov = frags.aa[frags.n];
    if (t.aa) {
        for (uint32_t l = 0; l < 4; ++l)
            if (aa_cov[l] = 1.0f; cov >> l & 1 && !(aa_cov[l] = t.kind == kPrimPoint ? point_coverage(t, qx + int32_t(l & 1), qy + int32_t(l >> 1))
                                                                   : line_coverage(t, rs, qx + int32_t(l & 1), qy + int32_t(l >> 1))))
                cov &= ~(1u << l);
    } else if (t.kind == kPrimLine && (rs.flags & abi::kPipeRsLineStipple)) {
        for (uint32_t l = 0; l < 4; ++l) {
            const float c = t.ymajor ? static_cast<float>(qy + int32_t(l >> 1)) + 0.5f - t.ly
                                     : static_cast<float>(qx + int32_t(l & 1)) + 0.5f - t.lx;
            const uint32_t i = t.lcount + static_cast<uint32_t>(fm::floor(fm::fabs(c)));
            if (!(rs.line_pattern >> ((i / rs.line_factor) & 15) & 1)) cov &= ~(1u << l);
        }
    } else if (t.kind == kPrimTri && (rs.flags & abi::kPipeRsPolyStipple)) {
        for (uint32_t l = 0; l < 4; ++l) {
            const int32_t x = qx + int32_t(l & 1), y = qy + int32_t(l >> 1), gy = fc_lower ? fbh - 1 - y : y;
            if (!(rs.poly_stipple[gy & 31] >> (31 - (x & 31)) & 1)) cov &= ~(1u << l);
        }
    }
    if (!cov) return;
    const uint32_t g = frags.n;
    float* const z = frags.z[g];
    const VF zv = s.z0 + b1 * s.dz1 + b2 * s.dz2;
    __builtin_memcpy(z, &zv, 16);
    uint32_t mask = cov;
    if (early && !(mask = depth_stencil(z, qx, qy, mask, t.front))) return;
    if (samples && (count_early || !fsp)) *samples += static_cast<uint32_t>(__builtin_popcount(mask));
    if (!fsp) return;
    __builtin_memcpy(frags.b1[g], &b1, 16), __builtin_memcpy(frags.b2[g], &b2, 16);
    frags.x[g] = qx, frags.y[g] = qy, frags.mask |= mask << (ip::kLanes * g);
    if (++frags.n == ip::kGroups) flush(t, s);
}

// Shades the waiting quads and writes them to the targets
void Ctx::flush(const Tri& t, const Setup& s) {
    const uint32_t n = frags.n;
    uint32_t live = frags.mask;
    frags.n = frags.mask = 0;
    alignas(16) float wi[ip::kGroups][4];
    VF b1[ip::kGroups], b2[ip::kGroups], p1[ip::kGroups], p2[ip::kGroups];
    for (uint32_t g = 0; g < n && varying; ++g) {
        __builtin_memcpy(&b1[g], frags.b1[g], 16), __builtin_memcpy(&b2[g], frags.b2[g], 16);
        const VF l1 = b1[g] * s.q1, l2 = b2[g] * s.q2, sum = (1.0f - b1[g] - b2[g]) * s.q0 + l1 + l2, is = 1.0f / sum;
        p1[g] = l1 * is, p2[g] = l2 * is;
        __builtin_memcpy(wi[g], &sum, 16);
    }
    const float* pl = planes.data();
    for (const FsIn& in : fins) {
        ip::Reg* const r = fsm.in(in.reg);
        switch (in.kind) {
        case kFsVary: {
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
                const float y = static_cast<float>(frags.y[g] + int32_t(l >> 1)) + 0.5f + (per_sample ? msy : 0.0f);
                r[g].v[0][l] = u(static_cast<float>(frags.x[g] + int32_t(l & 1)) + 0.5f + (per_sample ? msx : 0.0f));
                r[g].v[1][l] = u(fc.scale * y + fc.offset);
                r[g].v[2][l] = u(frags.z[g][l]), r[g].v[3][l] = u(wi[g][l]);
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
                    ps = 0.5f + (static_cast<float>(frags.x[g] + int32_t(l & 1)) + 0.5f - t.px) / t.psize;
                    pt = 0.5f + (static_cast<float>(frags.y[g] + int32_t(l >> 1)) + 0.5f - t.py) / t.psize;
                    if (pc_lower) pt = 1.0f - pt;
                }
                r[g].v[0][l] = u(ps), r[g].v[1][l] = u(pt), r[g].v[2][l] = 0, r[g].v[3][l] = u(1.0f);
            }
            break;
        default: break;
        }
    }
    qs = &s;
    mem[1].writers = live;
    if (fs_count) *fs_count += static_cast<uint32_t>(__builtin_popcount(live));
    if (!fs_pass) live &= fsm.run(fs_all ? (1u << n * ip::kLanes) - 1 : live, true);
    for (uint32_t g = 0; g < n; ++g)
        if (const uint32_t mask = live >> (ip::kLanes * g) & ip::kAllLanes) output(t, g, mask);
}

// Late tests and target writes of shaded quad g
void Ctx::output(const Tri& t, uint32_t g, uint32_t mask) {
    const int32_t qx = frags.x[g], qy = frags.y[g];
    float* const z = frags.z[g];
    if (smask != kNone)
        for (uint32_t l = 0; l < 4; ++l)
            if (!(fs_out(smask, g).v[0][l] >> sample & 1)) mask &= ~(1u << l);
    if (ms_alpha >= 0.0f && color0 != kNone)
        for (uint32_t l = 0; l < 4; ++l)
            if (!(f(fs_out(color0, g).v[3][l]) >= ms_alpha)) mask &= ~(1u << l);
    if (!mask) return;
    if (depth_out != kNone) {
        const ip::Reg& d = fs_out(depth_out, g);
        for (uint32_t l = 0; l < 4; ++l) z[l] = f(d.v[0][l]);
    }
    if (ds_on && !early && !(mask = depth_stencil(z, qx, qy, mask, t.front))) return;
    if (samples && !count_early) *samples += static_cast<uint32_t>(__builtin_popcount(mask));
    // Antialiased lines and points multiply the fragment alpha by the coverage, once per colour output
    if (t.aa)
        for (uint32_t i = 0; i < nrt; ++i) {
            bool seen = false;
            for (uint32_t j = 0; j < i; ++j) seen = seen || rt[j].out == rt[i].out;
            if (seen) continue;
            ip::Reg& c = fs_out(rt[i].out, g);
            for (uint32_t l = 0; l < 4; ++l) c.v[3][l] = u(f(c.v[3][l]) * frags.aa[g][l]);
        }
    if (st->ms.alpha_to_one)
        for (uint32_t i = 0; i < nrt; ++i)
            for (uint32_t l = 0; l < 4; ++l) fs_out(rt[i].out, g).v[3][l] = u(1.0f);
    if (st->ms.alpha_to_one && src1 != kNone)
        for (uint32_t& a : fs_out(src1, g).v[3]) a = u(1.0f);
    for (uint32_t i = 0; i < nrt; ++i) {
        const Rt& r = rt[i];
        r.quad(r, r.base + uint64_t(qy) * r.pitch + uint64_t(qx) * r.bpp, r.pitch, fs_out(r.out, g), src1 != kNone ? fs_out(src1, g) : fs_out(r.out, g), mask);
    }
}

// ---------------------------------------------------------------------------------------------
// Clear

void fill_rows(uint8_t* base, uint32_t pitch, const Rect32& r, uint32_t bpp, const uint8_t* px, const uint8_t* wm, bool full) {
    const uint32_t n = r.x1 > r.x0 ? uint32_t(r.x1 - r.x0) * bpp : 0, vec = 16 % bpp ? 0 : n & ~15u;
    VU v, keep;
    for (uint32_t i = 0; i < 16; ++i) {
        reinterpret_cast<uint8_t*>(&v)[i] = px[i % bpp] & wm[i % bpp];
        reinterpret_cast<uint8_t*>(&keep)[i] = static_cast<uint8_t>(~wm[i % bpp]);
    }
    for (int32_t y = r.y0; y < r.y1; ++y) {
        uint8_t* row = base + uint64_t(y) * pitch + uint64_t(r.x0) * bpp;
        if (full) {
            for (uint32_t i = 0; i < vec; i += 16) __builtin_memcpy(row + i, &v, 16);
        } else {
            for (uint32_t i = 0; i < vec; i += 16) {
                VU o;
                __builtin_memcpy(&o, row + i, 16);
                o = (o & keep) | v;
                __builtin_memcpy(row + i, &o, 16);
            }
        }
        for (uint32_t i = vec; i < n; ++i) row[i] = static_cast<uint8_t>((row[i] & ~wm[i % bpp]) | (px[i % bpp] & wm[i % bpp]));
    }
}

Rect32 clear_rect(const pipe::State& s, int32_t w, int32_t h) {
    Rect32 r{0, 0, w, h};
    if (s.scissor_en) {
        const int64_t x1 = int64_t{s.scissor.x} + s.scissor.w, y1 = int64_t{s.scissor.y} + s.scissor.h;
        r.x0 = s.scissor.x < uint32_t(w) ? int32_t(s.scissor.x) : w;
        r.y0 = s.scissor.y < uint32_t(h) ? int32_t(s.scissor.y) : h;
        r.x1 = x1 < w ? int32_t(x1) : w;
        r.y1 = y1 < h ? int32_t(y1) : h;
    }
    return r;
}

template <PipeFmt F> void pack_color(const float c[4], uint8_t* out) {
    float v[4];
    for (int k = 0; k < 4; ++k) v[k] = Px<F>::kUnorm ? fm::clamp(c[k], 0.0f, 1.0f) : c[k];
    Px<F>::pack(v, out);
}

bool pack_any(PipeFmt fmt, const float c[4], uint8_t* out) {
    switch (fmt) {
#define SW_PACK_FMT(x)                                                                                                 \
    case PipeFmt::x: pack_color<PipeFmt::x>(c, out); return true;
        SW_COLOR_FORMATS(SW_PACK_FMT)
#undef SW_PACK_FMT
    default: return false;
    }
}

template <PipeFmt F> bool pack_int_fmt(const uint32_t c[4], uint8_t* out) {
    if constexpr (px_int<F>()) return Px<F>::pack_i(c, out), true;
    else return false;
}

// Integer formats: raw components, low bits kept.
bool pack_int(PipeFmt fmt, const uint32_t c[4], uint8_t* out) {
    switch (fmt) {
#define SW_PACK_INT(x)                                                                                                 \
    case PipeFmt::x: return pack_int_fmt<PipeFmt::x>(c, out);
        SW_COLOR_FORMATS(SW_PACK_INT)
#undef SW_PACK_INT
    default: return false;
    }
}

template <PipeFmt F> bool unpack_int_fmt(const uint8_t* p, uint32_t o[4]) {
    if constexpr (px_int<F>()) return Px<F>::unpack_i(p, o), true;
    else return false;
}

bool unpack_int(PipeFmt fmt, const uint8_t* p, uint32_t o[4]) {
    switch (fmt) {
#define SW_UNPACK_INT(x)                                                                                               \
    case PipeFmt::x: return unpack_int_fmt<PipeFmt::x>(p, o);
        SW_COLOR_FORMATS(SW_UNPACK_INT)
#undef SW_UNPACK_INT
    default: return false;
    }
}

using UnpackFn = void (*)(const uint8_t*, float[4]);
UnpackFn unpack_fn(PipeFmt fmt) {
    switch (fmt) {
#define SW_UNPACK_FMT(x)                                                                                               \
    case PipeFmt::x: return Px<PipeFmt::x>::unpack;
        SW_COLOR_FORMATS(SW_UNPACK_FMT)
#undef SW_UNPACK_FMT
    default: return nullptr;
    }
}

} // namespace

void sw_pipe_caps(abi::PipeCaps& c) {
    c.level = static_cast<uint32_t>(abi::PipeLevel::kSm4);
    c.features = abi::kPipeFeatVertexHw | abi::kPipeFeatFlowControl | abi::kPipeFeatVsTexture | abi::kPipeFeatInteger |
                 abi::kPipeFeatNpot | abi::kPipeFeatTex3d | abi::kPipeFeatTexCube | abi::kPipeFeatTexArray |
                 abi::kPipeFeatTexFloat | abi::kPipeFeatRtFloat | abi::kPipeFeatTexCompressed |
                 abi::kPipeFeatInstancing | abi::kPipeFeatIndepBlend | abi::kPipeFeatDepthClamp | abi::kPipeFeatShadow |
                 abi::kPipeFeatDepthFloat | abi::kPipeFeatSrgb | abi::kPipeFeatFmtWide | abi::kPipeFeatStreamOut |
                 abi::kPipeFeatTexRgtc | abi::kPipeFeatTexCubeArray | abi::kPipeFeatTexMs |
                 abi::kPipeFeatCubeFaces | abi::kPipeFeatCompute | abi::kPipeFeatGeometry | abi::kPipeFeatTexOffset |
                 abi::kPipeFeatDualSrc;
    c.features2 = abi::kPipeFeat2SampleShading | abi::kPipeFeat2MultiViewport | abi::kPipeFeat2VertexLayer |
                  abi::kPipeFeat2TexBptc | abi::kPipeFeat2TexEtc2 | abi::kPipeFeat2EmptySamples | abi::kPipeFeat2MirrorClamp |
                  abi::kPipeFeat2CullDistance | abi::kPipeFeat2Tessellation | abi::kPipeFeat2FragmentStores | abi::kPipeFeat2VertexStores |
                  abi::kPipeFeat2ShaderPrecision | abi::kPipeFeat2GroupVote | abi::kPipeFeat2FineDerivatives |
                  abi::kPipeFeat2TargetReads | abi::kPipeFeat2HelperInput | abi::kPipeFeat2FloatExchange |
                  abi::kPipeFeat2PipelineStats | abi::kPipeFeat2DepthBounds | abi::kPipeFeat2Doubles | abi::kPipeFeat2DoubleFma;
    c.max_patch_vertices = shader::kMaxPatchVertices, c.max_tess_level = shader::kMaxTessLevel;
    c.max_tess_vec4s = 32, c.max_patch_vec4s = 32, c.max_tess_total_vec4s = 1024;
    c.max_gather_comps = 4, c.max_vertex_streams = shader::kMaxVertexStreams;
    c.max_gs_vertices = shader::kMaxGsVertices, c.max_gs_vec4s = 4096, c.max_gs_inputs = c.max_gs_outputs = 32;
    c.max_tex_size = c.max_cube_size = kMaxDim, c.max_tex3d_size = 2048, c.max_layers = 2048;
    c.max_fs_units = c.max_vs_units = pipe::kMaxUnits, c.max_targets = pipe::kMaxTargets;
    c.max_attribs = pipe::kMaxAttribs, c.max_varyings = 32, c.max_cbuf_vec4s = 4096;
    c.max_vs_insts = c.max_fs_insts = c.max_temps = 0;
    c.max_point_size = c.max_line_width = fm::bits(kMaxWide);
    c.point_size_gran = c.line_width_gran = fm::bits(0.125f); // continuous coverage; a conservative step
    c.sample_counts = 1 | 2 | 4 | 8 | 16;
    c.max_texel_buffer = 1u << 27; // byte offsets of 16-byte texels stay below 2^31
    c.max_cs_threads = 1024, c.max_cs_size_x = c.max_cs_size_y = 1024, c.max_cs_size_z = 64;
    c.max_cs_shared = 32768, c.max_cs_storage_bufs = pipe::kMaxStorageBufs, c.max_cs_images = pipe::kMaxImages;
    c.max_gfx_storage_bufs = pipe::kMaxGfxStorageBufs, c.max_gfx_images = pipe::kMaxGfxImages;
    c.max_storage_range = 1u << 31; // 32-bit byte addresses of the interpreter
}

// Every texture format samples with filtering; uncompressed ones render, blend unless integer, and serve as texel
// buffers; the shared exponent format only samples
uint32_t sw_pipe_fmt_caps(abi::PipeFmt f) {
    if (f == abi::PipeFmt::kS8Uint) return abi::kFmtCapTexture; // sw_tex fetch_stencil
    uint32_t c = pipe::fmt_is_vertex(f) ? abi::kFmtCapVertex : 0u;
    if (!pipe::fmt_is_texture(f)) return pipe::fmt_is_texel(f) ? c | abi::kFmtCapTexBuffer : c;
    const pipe::FmtInfo& i = pipe::fmt_info(f);
    c |= abi::kFmtCapFilter;
    if (i.compressed || f == abi::PipeFmt::kR9G9B9E5Float) return c;
    c |= abi::kFmtCapRender | abi::kFmtCapMultisample;
    if (i.kind != pipe::kDepth) c |= abi::kFmtCapTexBuffer | (pipe::fmt_is_integer(f) ? 0u : abi::kFmtCapBlend);
    return c;
}

pipe::Shader* sw_shader_create(const shader::Module& ir) {
    Shader* s = static_cast<Shader*>(usr::malloc(sizeof(Shader)));
    if (!s) return nullptr;
    s->prog = ip::create(ir);
    if (!s->prog) {
        usr::free(s);
        return nullptr;
    }
    return reinterpret_cast<pipe::Shader*>(s);
}

const shader::interp::Program* sw_shader_program(const pipe::Shader* sh) {
    return sh ? reinterpret_cast<const Shader*>(sh)->prog : nullptr;
}

void sw_shader_destroy(pipe::Shader* sh) {
    Shader* s = reinterpret_cast<Shader*>(sh);
    if (!s) return;
    ip::destroy(s->prog);
    usr::free(s);
}

namespace {
Ctx* g_sw_ctx = nullptr;
Ctx* sw_ctx() {
    if (!g_sw_ctx) g_sw_ctx = gpu::make<Ctx>();
    else g_sw_ctx->reset_for_draw();
    return g_sw_ctx;
}

bool draw_pass(uint8_t* vram, uint64_t vram_size, const pipe::State& st, const pipe::Draw& draw, uint64_t* samples,
               pipe::PrimCount* prims, uint64_t* fs_count, uint32_t sample, uint32_t n, void (*progress)()) {
    Ctx* c = sw_ctx();
    if (!c) return false;
    c->progress = progress;
    c->raster_pixels = 0;
    c->samples = samples, c->prims = prims, c->fs_count = fs_count, c->sample = sample, c->nsamples = n;
    c->ms = n > 1 && (st.rs.flags & abi::kPipeRsMultisample);
    if (c->ms) c->msx = pipe::sample_positions(n)[sample][0] - 0.5f, c->msy = pipe::sample_positions(n)[sample][1] - 0.5f;
    if (st.ms.alpha_to_coverage) c->ms_alpha = (static_cast<float>(sample) + 0.5f) / static_cast<float>(n);
    return c->setup(vram, vram_size, st, draw);
}
} // namespace

bool prepare_geometry(uint8_t* vram, uint64_t vram_size, const pipe::State& st, const pipe::Draw& draw, GeomBatch& batch,
                      bool use_sw_shaders) {
    if (!draw.count || !draw.instances) return true;
    Ctx* c = sw_ctx();
    if (!c) return false;
    c->geom = &batch;
    c->prims = &batch.stats;
    batch.verts.clear();
    batch.spans.clear();
    batch.stats = {};
    if (use_sw_shaders) {
        const bool ok = c->setup(vram, vram_size, st, draw) && !c->batch_failed && !batch.verts.failed() && !batch.spans.failed();
        return ok;
    }
    pipe::State s = st;
    s.vs = s.fs = s.gs = s.tcs = s.tes = nullptr; // compile from IR modules
    const bool ok = c->setup(vram, vram_size, s, draw) && !c->batch_failed && !batch.verts.failed() && !batch.spans.failed();
    return ok;
}

bool can_prepare_triangles(const pipe::State& st, const pipe::Draw& draw) {
    // A declined batch can be run by the interpreter. Exclude side effects,
    // queries and all paths that can generate lines or points before shading.
    if (!st.vs || !st.fs || st.gs || st.gs_ir || st.tcs || st.tcs_ir || st.tes || st.tes_ir ||
        st.so.nbuf || st.views != 1 ||
        draw.prim < PipePrim::kTriangles || draw.prim > PipePrim::kPolygon ||
        st.rs.poly_front != PipePolyMode::kFill || st.rs.poly_back != PipePolyMode::kFill ||
        st.rs.flags & (abi::kPipeRsDiscard | abi::kPipeRsPolyStipple | abi::kPipeRsDepthClamp | abi::kPipeRsOffsetFill) ||
        pipe::target_samples(st) != 1 || !(st.ms.mask & 1) || st.ms.alpha_to_coverage || st.ms.alpha_to_one ||
        ip::info(sw_shader_program(st.vs)).stores || ip::info(sw_shader_program(st.fs)).stores) return false;
    return true;
}

bool prepare_triangles(const pipe::State& st, const pipe::Draw& draw, RasterBatch& batch) {
    if (!can_prepare_triangles(st, draw)) return false;
    Ctx* c = sw_ctx();
    if (!c) return false;
    c->batch = &batch;
    batch.vertices.clear();
    return c->setup(nullptr, UINT64_MAX, st, draw) && !c->batch_failed && !batch.vertices.failed();
}

bool sw_pipe_draw(uint8_t* vram, uint64_t vram_size, const pipe::State& st, const pipe::Draw& draw, uint64_t* samples,
                  pipe::PrimCount* prims, void (*progress)()) {
    if (!draw.count || !draw.instances) return true;
    const uint32_t n = pipe::target_samples(st);
    const uint32_t all = n < 32 ? (1u << n) - 1 : ~0u, mask = st.ms.mask & all;
    uint64_t* fs_count = prims ? &prims->stat(abi::PipeQueryType::kFsInvocations) : nullptr;
    if (n == 1 && mask && !st.ms.alpha_to_coverage) return draw_pass(vram, vram_size, st, draw, samples, prims, fs_count, 0, 1, progress);
    // One pass per sample: fragments are shaded at its position
    pipe::State* s = gpu::make<pipe::State>();
    if (!s) return false;
    *s = st;
    bool ok = true;
    for (uint32_t i = 0; i < n && ok; ++i) {
        for (uint32_t k = 0; k < st.ncolor; ++k) s->color[k] = pipe::sample_plane(st.color[k], i);
        s->zs = pipe::sample_plane(st.zs, i);
        s->stencil = pipe::sample_plane(st.stencil, i);
        if (!(mask >> i & 1)) s->rs.flags |= abi::kPipeRsDiscard;
        else s->rs.flags = st.rs.flags;
        ok = draw_pass(vram, vram_size, *s, draw, samples, i ? nullptr : prims, fs_count, i, n, progress);
        s->so.nbuf = 0; // vertices are captured once
    }
    gpu::destroy(s);
    return ok;
}

bool sw_pipe_blit(uint8_t* vram, uint64_t vram_size, const pipe::Surface& dst, const pipe::Rect& dr,
                  const pipe::Surface& src, const pipe::Rect& sr, abi::PipeFilter filter) {
    const uint32_t dbpp = pipe::fmt_info(dst.fmt).bytes, sbpp = pipe::fmt_info(src.fmt).bytes;
    int32_t dw, dh, sw, sh;
    if (!surface_extent(dst, vram_size, dbpp, dw, dh) || !surface_extent(src, vram_size, sbpp, sw, sh)) return false;
    if (!dr.w || !dr.h || !sr.w || !sr.h || uint64_t{dr.x} + dr.w > uint64_t(dw) || uint64_t{dr.y} + dr.h > uint64_t(dh) ||
        uint64_t{sr.x} + sr.w > uint64_t(sw) || uint64_t{sr.y} + sr.h > uint64_t(sh))
        return false;
    uint8_t* const db = mem_at(vram, dst.mem.vram);
    const uint8_t* const sb = mem_at(static_cast<const uint8_t*>(vram), src.mem.vram);
    const bool scaled = dr.w != sr.w || dr.h != sr.h;
    // Same format and no scaling: exact bit copy (also the only path for depth/stencil formats).
    if (dst.fmt == src.fmt && !scaled) {
        for (uint32_t y = 0; y < dr.h; ++y)
            __builtin_memmove(db + uint64_t{dr.y + y} * dst.pitch + uint64_t{dr.x} * dbpp,
                              sb + uint64_t{sr.y + y} * src.pitch + uint64_t{sr.x} * sbpp, uint64_t{dr.w} * dbpp);
        return true;
    }
    const UnpackFn unpack = unpack_fn(src.fmt);
    float probe[4] = {};
    uint8_t tmp[16];
    if (!unpack || !pack_any(dst.fmt, probe, tmp)) return false;
    // Sample at destination pixel centres mapped into the source rectangle; linear clamps to the source surface.
    const float kx = static_cast<float>(sr.w) / static_cast<float>(dr.w), ky = static_cast<float>(sr.h) / static_cast<float>(dr.h);
    const bool ints = pipe::fmt_is_integer(src.fmt) && pipe::fmt_is_integer(dst.fmt); // beyond float precision
    const bool linear = scaled && !ints && filter == abi::PipeFilter::kLinear;
    auto texel = [&](int32_t x, int32_t y, float o[4]) {
        x = x < 0 ? 0 : (x >= sw ? sw - 1 : x), y = y < 0 ? 0 : (y >= sh ? sh - 1 : y);
        unpack(sb + uint64_t(y) * src.pitch + uint64_t(x) * sbpp, o);
    };
    for (uint32_t y = 0; y < dr.h; ++y) {
        const float fy = static_cast<float>(sr.y) + (static_cast<float>(y) + 0.5f) * ky;
        uint8_t* row = db + uint64_t{dr.y + y} * dst.pitch;
        for (uint32_t x = 0; x < dr.w; ++x) {
            const float fx = static_cast<float>(sr.x) + (static_cast<float>(x) + 0.5f) * kx;
            float c[4];
            if (linear) {
                const float ux = fx - 0.5f, uy = fy - 0.5f;
                const int32_t x0 = static_cast<int32_t>(fm::floor(ux)), y0 = static_cast<int32_t>(fm::floor(uy));
                const float ax = ux - static_cast<float>(x0), ay = uy - static_cast<float>(y0);
                float t00[4], t10[4], t01[4], t11[4];
                texel(x0, y0, t00), texel(x0 + 1, y0, t10), texel(x0, y0 + 1, t01), texel(x0 + 1, y0 + 1, t11);
                for (int k = 0; k < 4; ++k) {
                    const float top = t00[k] + (t10[k] - t00[k]) * ax, bot = t01[k] + (t11[k] - t01[k]) * ax;
                    c[k] = top + (bot - top) * ay;
                }
            } else {
                int32_t sx = static_cast<int32_t>(fx), sy = static_cast<int32_t>(fy);
                const int32_t xmax = static_cast<int32_t>(sr.x + sr.w) - 1, ymax = static_cast<int32_t>(sr.y + sr.h) - 1;
                sx = sx < xmax ? sx : xmax, sy = sy < ymax ? sy : ymax;
                if (uint32_t v[4]; ints) {
                    (void)(unpack_int(src.fmt, sb + uint64_t(sy) * src.pitch + uint64_t(sx) * sbpp, v) &&
                           pack_int(dst.fmt, v, row + uint64_t{dr.x + x} * dbpp));
                    continue;
                }
                texel(sx, sy, c);
            }
            pack_any(dst.fmt, c, row + uint64_t{dr.x + x} * dbpp);
        }
    }
    return true;
}

namespace {

// Source coordinate of destination pixel centre p along one axis of a blit (doubles keep INT_MAX edges exact).
struct BlitAxis {
    double d0, scale, s0;
    BlitAxis(int32_t dst0, int32_t dst1, int32_t src0, int32_t src1)
        : d0(dst0), scale(double(int64_t{src1} - src0) / double(int64_t{dst1} - dst0)), s0(src0) {}
    double at(int32_t p) const { return s0 + (p + 0.5 - d0) * scale; }
};

int64_t floor_i64(double v) {
    const int64_t i = static_cast<int64_t>(v);
    return static_cast<double>(i) > v ? i - 1 : i;
}

// Destination pixel range covered by an edge pair, clipped to [lo, hi).
bool blit_span(int32_t a, int32_t b, uint32_t lo, uint32_t n, int32_t dim, int32_t& p0, int32_t& p1) {
    int64_t x0 = a < b ? a : b, x1 = a < b ? b : a;
    if (x0 < lo) x0 = lo;
    if (x1 > int64_t{lo} + n) x1 = int64_t{lo} + n;
    if (x0 < 0) x0 = 0;
    if (x1 > dim) x1 = dim;
    p0 = static_cast<int32_t>(x0), p1 = static_cast<int32_t>(x1);
    return x0 < x1;
}

} // namespace

namespace {
// Depth of a depth texel as a [0, 1] value and back (glCopyTexImage from a 16-bit depth buffer into Z24S8)
double depth_load(PipeFmt f, const uint8_t* p) {
    if (f == PipeFmt::kZ16Unorm) return (p[0] | p[1] << 8) / 65535.0;
    if (f == PipeFmt::kZ24UnormS8Uint) return (ld32(p) & 0xffffffu) / 16777215.0;
    float v;
    __builtin_memcpy(&v, p, 4);
    return v < 0.0f ? 0.0 : v > 1.0f ? 1.0 : v;
}
void depth_store(PipeFmt f, uint8_t* p, double v) {
    if (f == PipeFmt::kZ16Unorm) {
        const uint32_t z = static_cast<uint32_t>(v * 65535.0 + 0.5);
        p[0] = static_cast<uint8_t>(z), p[1] = static_cast<uint8_t>(z >> 8);
    } else if (f == PipeFmt::kZ24UnormS8Uint) {
        st32(p, (ld32(p) & 0xff000000u) | static_cast<uint32_t>(v * 16777215.0 + 0.5));
    } else {
        const float x = static_cast<float>(v);
        __builtin_memcpy(p, &x, 4);
    }
}
} // namespace

bool sw_pipe_blit_region(uint8_t* vram, uint64_t vram_size, const pipe::Surface& dst, const pipe::Surface& src,
                         const pipe::Blit& b) {
    const uint32_t dbpp = pipe::fmt_info(dst.fmt).bytes, sbpp = pipe::fmt_info(src.fmt).bytes;
    const bool color = b.mask & abi::kPipeBlitColor;
    const bool zs = b.mask & (abi::kPipeBlitDepth | abi::kPipeBlitStencil);
    if (dst.samples > 1) {
        for (uint32_t i = 0; i < dst.samples; ++i)
            if (!sw_pipe_blit_region(vram, vram_size, pipe::sample_plane(dst, i), pipe::sample_plane(src, src.samples > 1 ? i : 0), b))
                return false;
        return true;
    }
    // Resolve: the average of the samples, or sample 0 of depth, stencil and integers
    const uint32_t ns = zs || pipe::fmt_is_integer(src.fmt) ? 1 : src.samples;
    int32_t dw, dh, sw, sh;
    if (color == zs || !surface_extent(dst, vram_size, dbpp, dw, dh) || !surface_extent(src, vram_size, sbpp, sw, sh))
        return false;
    // Aspects convert between depth formats; depth alone filters linearly (mipmap reduction like Mesa's
    // util_gen_mipmap)
    const bool zconv = zs && (dst.fmt != src.fmt || b.filter == abi::PipeFilter::kLinear);
    if (zconv && (b.mask & abi::kPipeBlitStencil) &&
        (b.filter == abi::PipeFilter::kLinear || !pipe::fmt_has_stencil(dst.fmt) || !pipe::fmt_has_stencil(src.fmt)))
        return false;
    if (b.dst[0] == b.dst[2] || b.dst[1] == b.dst[3] || b.src[0] == b.src[2] || b.src[1] == b.src[3]) return true;
    int32_t x0, x1, y0, y1;
    if (!blit_span(b.dst[0], b.dst[2], b.clip.x, b.clip.w, dw, x0, x1) ||
        !blit_span(b.dst[1], b.dst[3], b.clip.y, b.clip.h, dh, y0, y1))
        return true;
    const BlitAxis ax(b.dst[0], b.dst[2], b.src[0], b.src[2]), ay(b.dst[1], b.dst[3], b.src[1], b.src[3]);
    uint8_t* const db = mem_at(vram, dst.mem.vram);
    const uint8_t* const sb = mem_at(static_cast<const uint8_t*>(vram), src.mem.vram);
    const bool scaled = int64_t{b.dst[2]} - b.dst[0] != int64_t{b.src[2]} - b.src[0] &&
                        int64_t{b.dst[2]} - b.dst[0] != int64_t{b.src[0]} - b.src[2];
    const bool scaled_y = int64_t{b.dst[3]} - b.dst[1] != int64_t{b.src[3]} - b.src[1] &&
                          int64_t{b.dst[3]} - b.dst[1] != int64_t{b.src[1]} - b.src[3];
    const bool linear = color && b.filter == abi::PipeFilter::kLinear && (scaled || scaled_y);
    const UnpackFn unpack = color ? unpack_fn(src.fmt) : nullptr;
    float probe[4] = {};
    uint8_t tmp[16];
    const bool raw = dst.fmt == src.fmt && !linear && ns == 1;
    if (color && !raw && (!unpack || !pack_any(dst.fmt, probe, tmp))) return false;
    const bool ints = color && pipe::fmt_is_integer(src.fmt) && pipe::fmt_is_integer(dst.fmt); // beyond float precision
    // Packed depth/stencil aspects: depth in the low 24 bits, stencil in the high 8
    uint32_t keep = 0;
    const bool f32s8 = zs && dst.fmt == PipeFmt::kZ32FloatS8X24Uint && !zconv;
    if (f32s8) {
    } else if (zs && dst.fmt == PipeFmt::kZ24UnormS8Uint && !zconv) {
        if (!(b.mask & abi::kPipeBlitDepth)) keep |= 0xffffffu;
        if (!(b.mask & abi::kPipeBlitStencil)) keep |= 0xff000000u;
    } else if (zs && !zconv && !(b.mask & abi::kPipeBlitDepth)) {
        return true;
    }
    auto texel = [&](int64_t x, int64_t y, float o[4]) {
        x = x < 0 ? 0 : (x >= sw ? sw - 1 : x), y = y < 0 ? 0 : (y >= sh ? sh - 1 : y);
        unpack(sb + uint64_t(y) * src.pitch + uint64_t(x) * sbpp, o);
    };
    for (int32_t y = y0; y < y1; ++y) {
        const double fy = ay.at(y);
        const int64_t sy = floor_i64(fy);
        if (sy < 0 || sy >= sh) continue;
        uint8_t* row = db + uint64_t(y) * dst.pitch;
        for (int32_t x = x0; x < x1; ++x) {
            const double fx = ax.at(x);
            const int64_t sx = floor_i64(fx);
            if (sx < 0 || sx >= sw) continue;
            uint8_t* d = row + uint64_t(x) * dbpp;
            const uint8_t* s = sb + uint64_t(sy) * src.pitch + uint64_t(sx) * sbpp;
            if (zconv && b.filter == abi::PipeFilter::kLinear && (scaled || scaled_y)) {
                const double ux = fx - 0.5, uy = fy - 0.5;
                const int64_t lx = floor_i64(ux), ly = floor_i64(uy);
                const double fax = ux - static_cast<double>(lx), fay = uy - static_cast<double>(ly);
                auto z = [&](int64_t tx, int64_t ty) {
                    tx = tx < 0 ? 0 : (tx >= sw ? sw - 1 : tx), ty = ty < 0 ? 0 : (ty >= sh ? sh - 1 : ty);
                    return depth_load(src.fmt, sb + uint64_t(ty) * src.pitch + uint64_t(tx) * sbpp);
                };
                const double top = z(lx, ly) + (z(lx + 1, ly) - z(lx, ly)) * fax;
                const double bot = z(lx, ly + 1) + (z(lx + 1, ly + 1) - z(lx, ly + 1)) * fax;
                depth_store(dst.fmt, d, top + (bot - top) * fay);
            } else if (zconv) {
                if (b.mask & abi::kPipeBlitDepth) depth_store(dst.fmt, d, depth_load(src.fmt, s));
                if (b.mask & abi::kPipeBlitStencil) d[stencil_byte(dst.fmt)] = s[stencil_byte(src.fmt)];
            } else if (f32s8) {
                if (b.mask & abi::kPipeBlitDepth) __builtin_memcpy(d, s, 4);
                if (b.mask & abi::kPipeBlitStencil) __builtin_memcpy(d + 4, s + 4, 4);
            } else if (keep) {
                st32(d, (ld32(d) & keep) | (ld32(s) & ~keep));
            } else if (raw) {
                __builtin_memcpy(d, s, dbpp);
            } else if (uint32_t v[4]; ints) {
                (void)(unpack_int(src.fmt, s, v) && pack_int(dst.fmt, v, d));
            } else {
                float c[4];
                if (linear) {
                    const double ux = fx - 0.5, uy = fy - 0.5;
                    const int64_t lx = floor_i64(ux), ly = floor_i64(uy);
                    const float fax = static_cast<float>(ux - static_cast<double>(lx));
                    const float fay = static_cast<float>(uy - static_cast<double>(ly));
                    float t00[4], t10[4], t01[4], t11[4];
                    texel(lx, ly, t00), texel(lx + 1, ly, t10), texel(lx, ly + 1, t01), texel(lx + 1, ly + 1, t11);
                    for (int k = 0; k < 4; ++k) {
                        const float top = t00[k] + (t10[k] - t00[k]) * fax, bot = t01[k] + (t11[k] - t01[k]) * fax;
                        c[k] = top + (bot - top) * fay;
                    }
                } else {
                    unpack(s, c);
                    for (uint32_t i = 1; i < ns; ++i) {
                        float o[4];
                        unpack(s + i * src.sample_stride, o);
                        for (int k = 0; k < 4; ++k) c[k] += o[k];
                    }
                    for (int k = 0; k < 4 && ns > 1; ++k) c[k] /= static_cast<float>(ns);
                }
                pack_any(dst.fmt, c, d);
            }
        }
    }
    return true;
}

// Clear colours beyond the range of an integer format become its nearest value, as hardware stores them
static void clamp_int(PipeFmt fmt, const uint32_t c[4], uint32_t out[4]) {
    const pipe::FmtInfo& fi = pipe::fmt_info(fmt);
    const bool packed = fmt == PipeFmt::kR10G10B10A2Uint;
    for (uint32_t i = 0; i < 4; ++i) {
        const uint32_t bits = packed ? (i < 3 ? 10u : 2u) : fi.bytes * 8u / fi.comps;
        out[i] = c[i];
        if (bits >= 32u) continue;
        if (fi.kind == pipe::kUint) {
            const uint32_t max = (1u << bits) - 1u;
            out[i] = c[i] < max ? c[i] : max;
        } else {
            const int32_t v = static_cast<int32_t>(c[i]), max = (1 << (bits - 1u)) - 1;
            out[i] = static_cast<uint32_t>(v > max ? max : v < -max - 1 ? -max - 1 : v);
        }
    }
}

bool sw_pack_clear(abi::PipeFmt fmt, const pipe::Clear& clear, uint8_t out[16]) {
    ChanLayout cl;
    if (!chan_layout(fmt, cl)) return false;
    if (!pipe::fmt_is_integer(fmt)) return pack_any(fmt, clear.color, out);
    uint32_t c[4];
    clamp_int(fmt, clear.color_bits, c);
    return pack_int(fmt, c, out);
}

bool sw_pipe_clear(uint8_t* vram, uint64_t vram_size, const pipe::State& st, const pipe::Clear& clear) {
    if (const uint32_t n = pipe::target_samples(st); n > 1) {
        pipe::State* s = gpu::make<pipe::State>();
        bool ok = s != nullptr;
        if (ok) *s = st;
        for (uint32_t i = 0; i < n && ok; ++i) {
            for (uint32_t k = 0; k < st.ncolor; ++k) s->color[k] = pipe::sample_plane(st.color[k], i);
            s->zs = pipe::sample_plane(st.zs, i);
            s->stencil = pipe::sample_plane(st.stencil, i);
            ok = sw_pipe_clear(vram, vram_size, *s, clear);
        }
        gpu::destroy(s);
        return ok;
    }
    const bool nomask = clear.mask & abi::kPipeClearNoMasks;
    if (clear.mask & abi::kPipeClearColor) {
        for (uint32_t i = 0; i < st.ncolor && i < pipe::kMaxTargets; ++i) {
            const pipe::Surface& s = st.color[i];
            ChanLayout cl;
            int32_t w, h;
            if (!s.valid() || !chan_layout(s.fmt, cl)) continue;
            const uint32_t bpp = pipe::fmt_info(s.fmt).bytes;
            if (!surface_extent(s, vram_size, bpp, w, h)) continue;
            uint8_t px[16], wm[16], all[16];
            chan_mask(cl, nomask ? 0xf : st.blend[i].color_mask & 0xf, wm);
            chan_mask(cl, 0xf, all);
            bool full = true, any = false;
            for (int k = 0; k < 16; ++k) full &= wm[k] == all[k], any |= wm[k] != 0;
            const bool ints = pipe::fmt_is_integer(s.fmt);
            uint32_t c[4];
            if (ints) clamp_int(s.fmt, clear.color_bits, c);
            if (!any || !(ints ? pack_int(s.fmt, c, px) : pack_any(s.fmt, clear.color, px))) continue;
            fill_rows(mem_at(vram, s.mem.vram), s.pitch, clear_rect(st, w, h), bpp, px, wm, full);
        }
    }
    auto clear_zs = [&](const pipe::Surface& z, bool cd, uint8_t smask) {
        int32_t w, h;
        const uint32_t zb = pipe::fmt_info(z.fmt).bytes;
        if ((!cd && !smask) || !select_ds(z.fmt) || !surface_extent(z, vram_size, zb, w, h)) return;
        uint8_t px[8] = {}, wm[8] = {};
        const float d = fm::clamp(clear.depth, 0.0f, 1.0f);
        if (z.fmt == PipeFmt::kZ16Unorm) {
            st16(px, static_cast<uint16_t>(unorm(d, 65535)));
            wm[0] = wm[1] = cd ? 0xff : 0;
        } else if (z.fmt == PipeFmt::kZ32Float || z.fmt == PipeFmt::kZ32FloatS8X24Uint) {
            stf(px, d);
            wm[0] = wm[1] = wm[2] = wm[3] = cd ? 0xff : 0;
            if (zb == 8) px[4] = clear.stencil, wm[4] = smask, wm[5] = wm[6] = wm[7] = smask ? 0xff : 0;
        } else {
            st32(px, unorm24(d) | uint32_t{clear.stencil} << 24);
            wm[0] = wm[1] = wm[2] = cd ? 0xff : 0, wm[3] = smask;
        }
        bool full = true, any = false;
        for (uint32_t k = 0; k < zb; ++k) full &= wm[k] == 0xff, any |= wm[k] != 0;
        if (any) fill_rows(mem_at(vram, z.mem.vram), z.pitch, clear_rect(st, w, h), zb, px, wm, full);
    };
    const bool cd = (clear.mask & abi::kPipeClearDepth) && (nomask || st.ds.depth_write);
    const uint8_t smask = (clear.mask & abi::kPipeClearStencil) ? (nomask ? 0xff : st.ds.front.writemask) : 0;
    clear_zs(st.zs, cd, st.stencil.valid() ? 0 : smask);
    if (st.stencil.valid()) clear_zs(st.stencil, false, smask);
    return true;
}

} // namespace gpu::sw
