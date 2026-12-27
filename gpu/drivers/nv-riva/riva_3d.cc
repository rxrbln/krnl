// NVIDIA RIVA TNT to GeForce4 MX (NV04-NV1x): fixed-function triangles of the shared T&L layer on the DX6 multitexture
// triangle, swizzled textures, clears and copies
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/nv-riva/riva_layout.h"

#include "core/fixed.h"
#include "core/shader/fmath.h"
#include "drivers/common/fixed_util.h"
#include "core/util/sw_tex.h"

namespace fb::riva {

namespace fm = gpu::fmath;
using abi::PipeBlendFactor;
using abi::PipeCompare;
using abi::PipeEnvOp;
using abi::PipeEnvOperand;
using abi::PipeEnvSrc;
using abi::PipeTexTarget;
using abi::PipeWrap;
using fixed::note;

namespace {

constexpr uint32_t bit(auto e) { return 1u << static_cast<uint32_t>(e); }
constexpr float kCoordRange = 2048.0f; // setup range of the vertex positions taken for granted
constexpr uint32_t kTailBytes = 256;    // texture levels below a base that is not 128 byte aligned

uint32_t tex_format(PipeFmt f) {
    switch (f) {
    case PipeFmt::kB8G8R8A8Unorm: return kTfA8R8G8B8;
    case PipeFmt::kB5G6R5Unorm: return kTfR5G6B5;
    case PipeFmt::kB4G4R4A4Unorm: return kTfA4R4G4B4;
    case PipeFmt::kB5G5R5A1Unorm: return kTfA1R5G5B5;
    default: return 0;
    }
}
uint32_t target_format(PipeFmt f) {
    return f == PipeFmt::kB8G8R8A8Unorm ? kS3A8R8G8B8 : f == PipeFmt::kB5G6R5Unorm ? kS3R5G6B5 : 0;
}

// Depth and stencil words of the hardware hold the stencil in the low byte, the pipe's in the high one (Mesa 7.11
// nouveau_util.h:60, NV04 - NV20 zeta MESA_FORMAT_Z24_S8)
uint32_t zs_to_hw(uint32_t v) { return v << 8 | v >> 24; }
uint32_t zs_from_hw(uint32_t v) { return v >> 8 | v << 24; }

// --- combiners ---

struct Combiner {
    const FbDev* dev;
    uint32_t stage, unit; // the GL unit whose environment the stage computes
    bool ok = true;
    uint32_t source(uint32_t src) {
        switch (static_cast<PipeEnvSrc>(src)) {
        case PipeEnvSrc::kTexture: return unit ? kCbTexture1 : kCbTexture0;
        case PipeEnvSrc::kConstant: return kCbConstant;
        case PipeEnvSrc::kPrimary: return kCbPrimary;
        case PipeEnvSrc::kPrevious: return stage ? kCbPrevious : kCbPrimary;
        default:
            if (src == static_cast<uint32_t>(PipeEnvSrc::kTexture0)) return kCbTexture0;
            if (src == static_cast<uint32_t>(PipeEnvSrc::kTexture0) + 1) return kCbTexture1;
            return ok = false, kCbZero;
        }
    }
    uint32_t arg(uint32_t src, uint32_t operand, bool alpha) {
        const uint32_t o = operand & 3u;
        return source(src) << 2 | (o & 1u ? kCbInverse : 0u) | (!alpha && o >= 2 ? kCbAlpha : 0u);
    }
    // The four inputs and the map of one channel group
    uint32_t build(uint32_t op, const uint32_t* src, const uint32_t* opnd, uint32_t shift, bool alpha) {
        const uint32_t one = kCbZero << 2 | kCbInverse, zero = kCbZero << 2;
        uint32_t in[4] = {arg(src[0], opnd[0], alpha), one, zero, zero};
        uint32_t map = shift == 2 ? kCbMapScale4 : shift == 1 ? kCbMapScale2 : kCbMapIdentity;
        switch (static_cast<PipeEnvOp>(op)) {
        case PipeEnvOp::kReplace: break;
        case PipeEnvOp::kModulate: in[1] = arg(src[1], opnd[1], alpha); break;
        case PipeEnvOp::kAdd: in[2] = arg(src[1], opnd[1], alpha), in[3] = one; break;
        case PipeEnvOp::kAddSigned:
            in[2] = arg(src[1], opnd[1], alpha), in[3] = one;
            if (shift == 2) ok = false;
            map = shift ? kCbMapBiasScale2 : kCbMapBias;
            break;
        case PipeEnvOp::kInterpolate:
            in[1] = arg(src[2], opnd[2], alpha), in[2] = arg(src[1], opnd[1], alpha), in[3] = arg(src[2], opnd[2], alpha) ^ kCbInverse;
            break;
        default: ok = false; break;
        }
        return in[0] | in[1] << 8 | in[2] << 16 | in[3] << 24 | map;
    }
};

// What the multitexture triangle and its surfaces take for a draw
struct Ctx {
    Place color, zeta;
    uint32_t s3_format = 0, s3_pitch = 0;
    uint32_t offset[2] = {}, format[2] = {}, filter[2] = {}, comb_a[2] = {}, comb_c[2] = {};
    uint32_t factor = 0, blend = 0, ctrl0 = 0, ctrl1 = 0, ctrl2 = 0, fog = 0;
    pipe::Rect clip{};
    float zscale = 1.0f;
    uint32_t units = 0; // GL units whose coordinates the vertices carry
    uint32_t tail_src[2] = {}, tail_len[2] = {}; // levels the draw copies to the tail areas first
    bool none = false;
};

// Combiner stages of the two units; one constant colour for both. Unit 1 alone runs in the first stage: one rounding
// less of the primary colour
void combiners(const FbDev* dev, const pipe::Fixed& f, uint32_t units, Ctx& c) {
    bool constant[2] = {};
    for (uint32_t s = 0; s < 2; ++s) {
        const uint32_t u = (units & 3u) == 2u ? s + 1 : s;
        Combiner cb{dev, s, u};
        if (u > 1 || !(units >> u & 1u)) {
            const uint32_t pass = (s ? kCbPrevious : kCbPrimary) << 2 | (kCbZero << 2 | kCbInverse) << 8 | kCbZero << 18 | kCbZero << 26 | kCbMapIdentity;
            c.comb_a[s] = c.comb_c[s] = pass;
            continue;
        }
        const abi::PipeTexEnv& e = f.unit[u].env;
        c.comb_c[s] = cb.build(e.op_rgb, e.src_rgb, e.operand_rgb, e.shift_rgb, false);
        c.comb_a[s] = cb.build(e.op_a, e.src_a, e.operand_a, e.shift_a, true);
        if (!cb.ok) note(dev, "texture environment");
        for (uint32_t k = 0; k < 4; ++k)
            constant[u] |= (c.comb_c[s] >> (8 * k + 2) & 7u) == kCbConstant || (c.comb_a[s] >> (8 * k + 2) & 7u) == kCbConstant;
    }
    if (constant[0] && constant[1] && fixed::pack_constant(f.unit[0].env.constant) != fixed::pack_constant(f.unit[1].env.constant))
        note(dev, "texture environment colour of each unit");
    c.factor = fixed::pack_constant(f.unit[constant[0] || !constant[1] ? 0 : 1].env.constant);
}

uint32_t blend_code(PipeBlendFactor f) {
    switch (f) {
    case PipeBlendFactor::kZero: return 1;
    case PipeBlendFactor::kOne: return 2;
    case PipeBlendFactor::kSrcColor: return 3;
    case PipeBlendFactor::kOneMinusSrcColor: return 4;
    case PipeBlendFactor::kSrcAlpha: return 5;
    case PipeBlendFactor::kOneMinusSrcAlpha: return 6;
    case PipeBlendFactor::kDstAlpha: return 7;
    case PipeBlendFactor::kOneMinusDstAlpha: return 8;
    case PipeBlendFactor::kDstColor: return 9;
    case PipeBlendFactor::kOneMinusDstColor: return 10;
    case PipeBlendFactor::kSrcAlphaSaturate: return 11;
    default: return 0;
    }
}
constexpr uint32_t kBlendFactors = bit(PipeBlendFactor::kZero) | bit(PipeBlendFactor::kOne) | bit(PipeBlendFactor::kSrcColor) |
                                   bit(PipeBlendFactor::kOneMinusSrcColor) | bit(PipeBlendFactor::kSrcAlpha) | bit(PipeBlendFactor::kOneMinusSrcAlpha) |
                                   bit(PipeBlendFactor::kDstAlpha) | bit(PipeBlendFactor::kOneMinusDstAlpha) | bit(PipeBlendFactor::kDstColor) |
                                   bit(PipeBlendFactor::kOneMinusDstColor);
constexpr uint32_t kSrcFactors = kBlendFactors | bit(PipeBlendFactor::kSrcAlphaSaturate);

uint32_t wrap_code(const FbDev* dev, PipeWrap w, bool nearest) {
    switch (w) {
    case PipeWrap::kRepeat: return kWrapRepeat;
    case PipeWrap::kMirroredRepeat: return kWrapMirror;
    case PipeWrap::kClampToEdge: return kWrapClamp;
    case PipeWrap::kClamp:
        if (!nearest) note(dev, "GL_CLAMP with a linear filter");
        return kWrapClamp;
    default: note(dev, "texture border colour"); return kWrapClamp;
    }
}

// Texture of a stage: offset, format and filter words; false declines the draw
bool texture(RivaDev* d, Ctx& c, uint32_t unit, const pipe::TexBinding& tb) {
    const FbDev* dev = &d->base;
    const pipe::Texture& t = tb.tex;
    const pipe::Sampler& sm = tb.samp;
    Layout l;
    const uint32_t fmt = tex_format(t.fmt);
    if (!fmt || (t.target != PipeTexTarget::k2D && t.target != PipeTexTarget::k1D) || !t.driver_layout || !l.init(t.fmt, t.width, t.height, t.levels) ||
        t.mem.vram > UINT32_MAX)
        return pipe_decline(*dev, "riva: texture", static_cast<uint32_t>(t.fmt));
    uint32_t base = fm::min(t.base_level, t.levels - 1), last = fm::min(fm::min(t.max_level, t.levels - 1), static_cast<uint32_t>(t.levels - 1));
    if (last < base) last = base;
    const bool mip = sm.mip != abi::PipeMipFilter::kNone && sm.max_lod > 0.0f;
    int32_t bias = 0;
    uint32_t levels = 1;
    if (mip) {
        // no smallest level of detail: the base moves to the level it selects, a fraction goes to the bias
        const float shift = fm::clamp(fm::floor(sm.min_lod), 0.0f, static_cast<float>(last - base));
        base += static_cast<uint32_t>(shift);
        const float max = fm::min(sm.max_lod, static_cast<float>(last - base + static_cast<uint32_t>(shift))) - shift;
        levels = static_cast<uint32_t>(fm::clamp(max, 0.0f, 15.0f)) + 1;
        if (base + levels - 1 > last) levels = last - base + 1;
        if (max != fm::floor(max) && max < static_cast<float>(last - base)) note(dev, "fractional largest level of detail");
        float b = fm::clamp(sm.lod_bias, -16.0f, 15.0f) * 8.0f;
        if (sm.min_lod > shift) b += (sm.min_lod - shift) * 8.0f, note(dev, "fractional smallest level of detail");
        bias = static_cast<int32_t>(b);
        if (sm.mip == abi::PipeMipFilter::kNearest) bias = fm::min(bias + 4, 127); // the hardware truncates lambda
    }
    const uint32_t w = fm::max(t.width >> base, 1u), h = fm::max(t.height >> base, 1u);
    uint32_t at = static_cast<uint32_t>(t.mem.vram) + l.off[base];
    if (at & (kTexAlign - 1)) { // a copy of the levels from the base on in the tail area of the unit
        const uint32_t len = l.off[base + levels] - l.off[base];
        if (len > kTailBytes) return pipe_decline(*dev, "riva: texture base level alignment");
        c.tail_src[unit] = at, c.tail_len[unit] = len;
        at = d->scratch_off + unit * kTailBytes;
    }
    const bool nearest = sm.mag == abi::PipeFilter::kNearest && tnl::min_filter(sm) == abi::PipeFilter::kNearest;
    const uint32_t wrap_s = wrap_code(dev, sm.wrap[0], nearest), wrap_t = t.target == PipeTexTarget::k1D ? kWrapRepeat : wrap_code(dev, sm.wrap[1], nearest);
    c.offset[unit] = at;
    c.format[unit] = kTfOriginCorner | kTfDmaA | fmt | levels << kTfLevelsShift | fixed::log2_floor(w) << kTfLog2UShift |
                     fixed::log2_floor(h) << kTfLog2VShift | wrap_s << kTfWrapUShift | wrap_t << kTfWrapVShift;
    uint32_t minf = tnl::min_filter(sm) == abi::PipeFilter::kLinear ? kFilterLinear : kFilterNearest;
    if (mip && levels > 1) minf += sm.mip == abi::PipeMipFilter::kNearest ? 2 : 4;
    const uint32_t magf = sm.mag == abi::PipeFilter::kLinear ? kFilterLinear : kFilterNearest;
    c.filter[unit] = kTfiBase | (static_cast<uint32_t>(bias) & 0xffu) << kTfiBiasShift | minf << kTfiMinShift | magf << kTfiMagShift;
    return true;
}

// touch false: the query of fixed_exact, no tile regions are taken
bool build(RivaDev* d, const pipe::State& st, Ctx& c, bool touch = true) {
    const FbDev* dev = &d->base;
    c = {};
    if (!st.ncolor || !st.color[0].valid()) return pipe_decline(*dev, "riva: no colour target");
    const pipe::Surface& cs = st.color[0];
    const uint32_t cfmt = target_format(cs.fmt);
    if (!cfmt || !place_of(d, cs, c.color, touch) || cs.width > kMaxCoord || cs.height > kMaxCoord) return pipe_decline(*dev, "riva: colour target", static_cast<uint32_t>(cs.fmt));
    const pipe::Fixed& f = *st.ff;
    const uint32_t cpp = pipe::fmt_info(cs.fmt).bytes;

    // Depth and stencil: Z16 with 16 bit colour, Z24S8 with 32 bit colour, in the layout of the colour
    c.ctrl0 = kC0ZFixed | kC0OriginCorner | kC0CullNone;
    c.zeta = c.color;
    const PipeFmt zf = cpp == 4 ? PipeFmt::kZ24UnormS8Uint : PipeFmt::kZ16Unorm;
    const bool want_z = st.zs.valid() && st.ds.depth_test, want_s = st.zs.valid() && st.ds.stencil;
    if (want_z || want_s) {
        if (st.zs.fmt != zf) {
            note(dev, "depth buffer of another size than the colour pixels");
        } else if (!place_of(d, st.zs, c.zeta, touch) || c.zeta.swz != c.color.swz || st.zs.width < cs.width || st.zs.height < cs.height ||
                   (c.zeta.swz && (c.zeta.log2w != c.color.log2w || c.zeta.log2h != c.color.log2h))) {
            return pipe_decline(*dev, "riva: depth target");
        } else {
            c.zscale = cpp == 4 ? 16777215.0f / 16777216.0f : 65535.0f / 65536.0f;
            if (want_z) c.ctrl0 |= kC0ZEnable | (static_cast<uint32_t>(st.ds.depth_func) + 1) << kC0ZFuncShift | (st.ds.depth_write ? kC0ZWrite : 0u);
            if (want_s && zf == PipeFmt::kZ24UnormS8Uint) {
                const pipe::Stencil& s = st.ds.front;
                c.ctrl1 = kC1StencilEnable | (static_cast<uint32_t>(s.func) + 1) << 4 | (s.ref & 0xffu) << 8 | (s.mask & 0xffu) << 16 | (s.writemask & 0xffu) << 24;
                c.ctrl2 = (static_cast<uint32_t>(s.zpass) + 1) << 8 | (static_cast<uint32_t>(s.zfail) + 1) << 4 | (static_cast<uint32_t>(s.fail) + 1);
                if (s.writemask & 0xffu) c.ctrl0 |= kC0StencilWrite;
            } else if (want_s) {
                note(dev, "stencil");
            }
        }
    }
    if (!(c.ctrl0 & kC0ZEnable)) c.ctrl0 |= 8u << kC0ZFuncShift; // always
    if (!c.ctrl1) c.ctrl1 = 8u << 4, c.ctrl2 = 0x111;
    c.s3_format = (c.color.swz ? kS3TypeSwizzle | c.color.log2w << 16 | c.color.log2h << 24 : kS3TypePitch) | cfmt;
    c.s3_pitch = c.zeta.pitch << 16 | c.color.pitch;
    if (st.rs.flags & abi::kPipeRsPolyStipple) note(dev, "polygon stipple");
    if (!fixed::clip_rect(st, cs.width, cs.height, c.clip)) c.none = true;

    // Blending and the colour mask
    const pipe::Blend& b = st.blend[0];
    if (b.logic) note(dev, "logic operation");
    c.blend = kBlMaskMsb | kBlGouraud | kBlPerspective | 2u << kBlSrcShift | 1u << kBlDstShift;
    if (b.enable && !b.logic) {
        if (b.eq_rgb != abi::PipeBlendEq::kAdd || b.eq_a != abi::PipeBlendEq::kAdd) note(dev, "blend equation");
        if (b.src_a != b.src_rgb || b.dst_a != b.dst_rgb) note(dev, "separate alpha blending");
        const bool src_ok = kSrcFactors & bit(b.src_rgb), dst_ok = kBlendFactors & bit(b.dst_rgb);
        if (!src_ok || !dst_ok) note(dev, "blend factor");
        c.blend = kBlMaskMsb | kBlGouraud | kBlPerspective | kBlEnable | (src_ok ? blend_code(b.src_rgb) : 2u) << kBlSrcShift |
                  (dst_ok ? blend_code(b.dst_rgb) : 1u) << kBlDstShift;
    }
    const uint32_t mask = b.color_mask;
    c.ctrl0 |= (mask & 1u ? kC0RedWrite : 0u) | (mask & 2u ? kC0GreenWrite : 0u) | (mask & 4u ? kC0BlueWrite : 0u) | (mask & 8u ? kC0AlphaWrite : 0u);
    if (f.alpha_func != PipeCompare::kAlways) {
        // 8 bit alpha against the reference: the step on the right side of it for the inequalities
        const float r = fm::clamp(f.alpha_ref, 0.0f, 1.0f) * 255.0f;
        const bool up = f.alpha_func == PipeCompare::kLess || f.alpha_func == PipeCompare::kGreaterEqual;
        const bool down = f.alpha_func == PipeCompare::kGreater || f.alpha_func == PipeCompare::kLessEqual;
        const uint32_t ref = up ? static_cast<uint32_t>(fm::ceil(r - 1e-3f)) : down ? static_cast<uint32_t>(r + 1e-3f) : fixed::unorm8(f.alpha_ref);
        c.ctrl0 |= kC0AlphaEnable | (static_cast<uint32_t>(f.alpha_func) + 1) << kC0AlphaFuncShift | (ref > 255u ? 255u : ref);
    }
    else
        c.ctrl0 |= 8u << kC0AlphaFuncShift;
    if (pipe::color_sum(f)) c.blend |= kBlSpecular;
    if (f.fog != abi::PipeFog::kOff) {
        const float fog[4] = {f.fog_color[0], f.fog_color[1], f.fog_color[2], 1.0f};
        c.blend |= kBlFog, c.fog = fixed::pack_constant(fog);
    }

    const uint32_t units = tnl::tex_units(st);
    if (units & ~3u) note(dev, "texture units");
    combiners(dev, f, units, c);
    c.units = units & 3u;
    bool tex_bound = false;
    for (uint32_t s = 0; s < 2; ++s)
        if (c.units >> s & 1u) {
            if (!texture(d, c, s, st.tex[1][s])) return false;
            tex_bound = true;
        }
    // a unit without texture samples the other one's, or a 1x1 at 0
    for (uint32_t s = 0; s < 2; ++s)
        if (!(c.units >> s & 1u)) {
            const uint32_t o = tex_bound ? (c.units & 1u ? 0 : 1) : s;
            if (tex_bound) c.offset[s] = c.offset[o], c.format[s] = c.format[o], c.filter[s] = c.filter[o];
            else c.offset[s] = 0, c.format[s] = kTfOriginCorner | kTfDmaA | kTfA8R8G8B8 | 1u << kTfLevelsShift | kWrapRepeat << kTfWrapUShift | kWrapRepeat << kTfWrapVShift,
                 c.filter[s] = kTfiBase | kFilterNearest << kTfiMinShift | kFilterNearest << kTfiMagShift;
        }
    return true;
}

void emit(RivaDev* d, const Ctx& c) {
    for (uint32_t u = 0; u < 2; ++u)
        if (c.tail_len[u]) { // the engine is idle before the CPU touches what a draw may still sample
            riva_wait_idle(&d->base);
            uint8_t buf[kTailBytes];
            vram_bytes(d, c.tail_src[u], buf, c.tail_len[u], false);
            vram_bytes(d, c.offset[u], buf, c.tail_len[u], true);
        }
    set_clip(d, c.clip.x, c.clip.y, c.clip.w, c.clip.h);
    const uint32_t s3[4] = {c.s3_format, 0, c.s3_pitch, c.color.off};
    push(d, kScSurf3d, kS3Format, s3, 1);
    push(d, kScSurf3d, kS3Pitch, s3 + 2, 2);
    push1(d, kScSurf3d, kS3OffZeta, c.zeta.off);
    const uint32_t tri[] = {c.offset[0], c.offset[1], c.format[0], c.format[1], c.filter[0], c.filter[1], c.comb_a[0], c.comb_c[0],
                            0, c.comb_a[1], c.comb_c[1], 0, c.factor, c.blend, c.ctrl0, c.ctrl1, c.ctrl2, c.fog};
    push(d, kScTri, tri_offset(0), tri, 6);
    push(d, kScTri, tri_combine_a(0), tri + 6, 2);
    push(d, kScTri, tri_combine_a(1), tri + 9, 2);
    push(d, kScTri, kTriFactor, tri + 12, 6);
}

// Six vertices in the slots, two triangles per draw word; a lone last triangle repeats its third vertex
void draw(RivaDev* d, const Ctx& c, const tnl::Batch& b) {
    uint32_t v[6 * kTriVertexWords];
    const uint32_t tris = b.verts / 3;
    for (uint32_t i = 0; i < tris; i += 2) {
        const uint32_t n = tris - i >= 2 ? 6 : 3;
        for (uint32_t k = 0; k < n; ++k) {
            const tnl::Vertex& t = b.vertex(3 * i + k);
            uint32_t* o = &v[k * kTriVertexWords];
            float rhw = t.rhw, tc[2][2] = {};
            for (uint32_t u = 0; u < 2; ++u)
                if ((c.units >> u & 1u) && u < b.units) {
                    const float* q = b.tex(3 * i + k, u);
                    const float inv = q[3] != 0.0f ? 1.0f / q[3] : 0.0f;
                    tc[u][0] = q[0] * inv, tc[u][1] = q[1] * inv;
                    if (u == (c.units & 1u ? 0u : 1u)) rhw = t.rhw * q[3]; // one w for both units: their q is the same
                }
            if (!(rhw > 0.0f)) rhw = 1.0f / 65536.0f;
            o[0] = fm::bits(t.x), o[1] = fm::bits(t.y), o[2] = fm::bits(fm::clamp(t.z, 0.0f, 1.0f) * c.zscale), o[3] = fm::bits(rhw);
            o[4] = t.argb, o[5] = t.spec;
            o[6] = fm::bits(tc[0][0]), o[7] = fm::bits(tc[0][1]), o[8] = fm::bits(tc[1][0]), o[9] = fm::bits(tc[1][1]);
        }
        push(d, kScTri, tri_vertex(0), v, n * kTriVertexWords);
        push1(d, kScTri, kTriDraw, n == 6 ? 0x543210u : 0x222102u);
        d->triangles += n / 3;
    }
}

bool riva_draw_tris(FbDev* self, const pipe::State& st, const tnl::Batch& b) {
    RivaDev* d = dev_of(self);
    if (d->dead) return pipe_decline(*self, "riva: engine locked up");
    Ctx c;
    if (!build(d, st, c)) return false;
    if (c.none || b.verts < 3) return true;
    emit(d, c);
    draw(d, c, b);
    push_kick(d);
    return true;
}

// Two triangles over a swizzled target: colour, depth and stencil with their masks
bool clear_tris(RivaDev* d, const pipe::State& st, const pipe::Clear& clr, bool color, bool depth, bool stencil) {
    pipe::State s;
    pipe::Fixed f;
    tnl::Batch b;
    float data[6 * 6];
    clear_state(st, clr, color, depth, stencil, s, f, data, b);
    Ctx c;
    if (!build(d, s, c)) return false;
    if (c.none) return true;
    if (!depth) c.ctrl0 &= ~kC0ZWrite;
    emit(d, c);
    draw(d, c, b);
    push_kick(d);
    ++d->clears_3d;
    return true;
}

bool riva_pipe_clear(FbDev* self, pipe::State& st, const pipe::Clear& clr) { return riva_clear(self, st, clr, clear_tris); }

} // namespace

void nv04_combiner_methods(const FbDev* dev, const pipe::Fixed& f, uint32_t units, uint32_t* methods) {
    Ctx c;
    combiners(dev, f, units & 3u, c);
    for (uint32_t s = 0; s < 2; ++s) methods[tri_combine_a(s) / 4] = c.comb_a[s], methods[tri_combine_c(s) / 4] = c.comb_c[s];
    methods[kTriFactor / 4] = c.factor;
}

// The state of a clear by two triangles: depth ALWAYS, stencil REPLACE, the colour as vertex colour, no blending;
// data holds the six vertices of b
void clear_state(const pipe::State& st, const pipe::Clear& clr, bool color, bool depth, bool stencil, pipe::State& s, pipe::Fixed& f, float* data,
                 tnl::Batch& b) {
    f = pipe::Fixed{};
    s = st;
    s.ff = &f;
    s.ds = {};
    s.ds.depth_test = depth || stencil, s.ds.depth_write = depth, s.ds.depth_func = depth ? PipeCompare::kAlways : PipeCompare::kNever;
    if (stencil && !depth) s.ds.depth_func = PipeCompare::kAlways;
    if (stencil) {
        s.ds.stencil = true;
        s.ds.front.func = PipeCompare::kAlways, s.ds.front.ref = clr.stencil;
        s.ds.front.fail = s.ds.front.zfail = s.ds.front.zpass = abi::PipeStencilOp::kReplace;
        s.ds.front.mask = 0xff, s.ds.front.writemask = clr.mask & abi::kPipeClearNoMasks ? 0xffu : st.ds.front.writemask;
    }
    s.blend[0] = {};
    s.blend[0].color_mask = static_cast<uint8_t>(!color ? 0u : clr.mask & abi::kPipeClearNoMasks ? 15u : st.blend[0].color_mask);
    float rgba[4];
    for (uint32_t i = 0; i < 4; ++i) rgba[i] = clr.color[i];
    const uint32_t argb = fixed::pack_constant(rgba);
    const float w = static_cast<float>(st.color[0].width), h = static_cast<float>(st.color[0].height), z = clr.depth;
    static constexpr uint8_t kCorner[6] = {0, 1, 2, 2, 1, 3};
    for (uint32_t i = 0; i < 6; ++i) {
        const tnl::Vertex vx = {kCorner[i] & 1 ? w : 0.0f, kCorner[i] & 2 ? h : 0.0f, z, 1.0f, argb, 0xff000000u};
        __builtin_memcpy(&data[i * 6], &vx, sizeof(vx));
    }
    b = {};
    b.data = data, b.verts = 6, b.stride = 6;
}

// Clears of linear buffers by 2D fills, of swizzled ones by the 3D class's triangles (tris)
bool riva_clear(FbDev* self, pipe::State& st, const pipe::Clear& clr, ClearTris tris) {
    RivaDev* d = dev_of(self);
    if (d->dead) return pipe_decline(*self, "riva: engine locked up");
    const bool all = clr.mask & abi::kPipeClearNoMasks;
    const pipe::Surface& cs = st.color[0];
    const bool want_c = (clr.mask & abi::kPipeClearColor) && st.ncolor && cs.valid();
    const bool want_z = (clr.mask & abi::kPipeClearDepth) && st.zs.valid() && (all || st.ds.depth_write);
    const bool want_s = (clr.mask & abi::kPipeClearStencil) && st.zs.valid() && st.zs.fmt == PipeFmt::kZ24UnormS8Uint && (all || st.ds.front.writemask);
    Place cp, zp;
    if (want_c && !place_of(d, cs, cp)) return pipe_decline(*self, "riva: clear target", static_cast<uint32_t>(cs.fmt));
    if ((want_z || want_s) && !place_of(d, st.zs, zp)) return pipe_decline(*self, "riva: clear depth target");
    if ((want_c && cp.swz) || ((want_z || want_s) && zp.swz)) {
        if (!want_c && !st.ncolor) return pipe_decline(*self, "riva: depth clear of a swizzled buffer without colour");
        return tris(d, st, clr, want_c, want_z, want_s);
    }
    pipe::Rect r;
    if (want_c) {
        const uint32_t cpp = pipe::fmt_info(cs.fmt).bytes;
        const uint32_t mask = fixed::plane_mask(cs.fmt, all ? 15u : st.blend[0].color_mask);
        uint32_t px = fixed::pack_constant(clr.color);
        if (cs.fmt == PipeFmt::kB5G6R5Unorm) {
            auto q = [](float v, float m) { return static_cast<uint32_t>(fm::iround(fm::clamp(v, 0.0f, 1.0f) * m)); };
            px = q(clr.color[0], 31) << 11 | q(clr.color[1], 63) << 5 | q(clr.color[2], 31);
        }
        if (fixed::clip_rect(st, cs.width, cs.height, r) && !fill_2d(d, {cp.off, cp.pitch, cpp}, r.x, r.y, r.w, r.h, px, mask)) return pipe_decline(*self, "riva: clear");
    }
    if (want_z || want_s) {
        const pipe::Surface& zs = st.zs;
        const bool z16 = zs.fmt == PipeFmt::kZ16Unorm;
        const double z = static_cast<double>(fm::clamp(clr.depth, 0.0f, 1.0f));
        const uint32_t zv = static_cast<uint32_t>(static_cast<int32_t>(z * (z16 ? 65535.0 : 16777215.0) + 0.5));
        const uint32_t value = z16 ? zv : zv << 8 | clr.stencil, mask = z16 ? 0xffffu : (want_z ? 0xffffff00u : 0u) | (want_s ? (all ? 0xffu : st.ds.front.writemask & 0xffu) : 0u);
        if (fixed::clip_rect(st, zs.width, zs.height, r) && !fill_2d(d, {zp.off, zp.pitch, z16 ? 2u : 4u}, r.x, r.y, r.w, r.h, value, mask))
            return pipe_decline(*self, "riva: clear depth");
    }
    return true;
}

namespace {

// Rectangle textures of celsius: rows 64 byte aligned (nouveau_vieux nouveau_surface.c:66)
bool rect_format(PipeFmt f) { return f == PipeFmt::kB8G8R8A8Unorm || f == PipeFmt::kB5G6R5Unorm || f == PipeFmt::kB5G5R5A1Unorm; }
uint32_t rect_pitch(const pipe::Texture& t) { return t.pitch ? t.pitch : fixed::align_to(t.width * pipe::fmt_info(t.fmt).bytes, 64); }

uint64_t riva_pipe_tex_size(FbDev* self, const pipe::Texture& t) {
    if (t.target == PipeTexTarget::kRect && is_celsius(dev_of(self)) && t.depth == 1 && t.samples <= 1 && t.levels == 1 && rect_format(t.fmt) &&
        t.width <= kMaxCoord && t.height <= kMaxCoord)
        return uint64_t{rect_pitch(t)} * t.height;
    if (t.target == PipeTexTarget::kCube && is_kelvin(dev_of(self)) && t.depth == 6 && t.samples <= 1 && t.width == t.height && tex_format(t.fmt) &&
        t.width <= 1u << kMaxTexLog2 && t.levels <= fixed::log2_floor(t.width) + 1) {
        Layout l;
        return l.init(t.fmt, t.width, t.height, t.levels) ? uint64_t{l.face()} * 6 : 0;
    }
    if (t.target == PipeTexTarget::k3D && is_kelvin(dev_of(self)) && t.samples <= 1 && tex_format(t.fmt) && t.width <= 1u << kMaxTex3dLog2 &&
        t.height <= 1u << kMaxTex3dLog2 && t.depth <= 1u << kMaxTex3dLog2 && t.levels <= fixed::log2_floor(fm::max(fm::max(t.width, t.height), t.depth)) + 1) {
        Layout l;
        return l.init(t.fmt, t.width, t.height, t.levels, t.depth) ? l.bytes : 0;
    }
    if (t.depth != 1 || t.samples > 1 || (t.target != PipeTexTarget::k2D && t.target != PipeTexTarget::k1D)) return 0;
    if (is_depth(t.fmt)) { // render targets only: swizzled where a texture can be their colour, else linear
        const uint32_t cpp = pipe::fmt_info(t.fmt).bytes;
        if (t.levels != 1 || t.width > kMaxCoord || t.height > kMaxCoord) return 0;
        return fixed::pow2(t.width) && fixed::pow2(t.height) ? uint64_t{t.width} * t.height * cpp : uint64_t{fixed::align_to(t.width * cpp, 64)} * t.height;
    }
    Layout l;
    const uint32_t max = 1u << kMaxTexLog2;
    if (!tex_format(t.fmt) || t.width > max || t.height > max || t.levels > fixed::log2_floor(fm::max(t.width, t.height)) + 1 ||
        !l.init(t.fmt, t.width, t.height, t.levels))
        return 0;
    return l.bytes;
}

// Depth in the hardware's words, rows of tile_pitch: a tile region on NV1x and NV2x
uint64_t riva_pipe_zs_size(FbDev* self, PipeFmt fmt, uint32_t width, uint32_t height, uint32_t) {
    const RivaDev* d = dev_of(self);
    if (!is_depth(fmt) || !width || !height || width > kMaxCoord || height > kMaxCoord) return 0;
    return tile_bytes(d, tile_pitch(d, width * pipe::fmt_info(fmt).bytes), height);
}

// Texels through the aperture after the engine finished: swizzled levels texel by texel, the depth words turned
bool tex_rows(RivaDev* d, const pipe::Texture& t, uint32_t level, uint32_t layer, uint32_t x, uint32_t y, uint32_t w, uint32_t h, uint8_t* data,
              bool write) {
    const uint32_t cpp = pipe::fmt_info(t.fmt).bytes;
    const bool zs = t.fmt == PipeFmt::kZ24UnormS8Uint && (t.driver_zs || t.driver_layout);
    uint32_t pitch = 0, base = 0, lw = 0, lh = 0, ld = 1, z = 0;
    bool swz = false;
    if (t.target == PipeTexTarget::kRect) {
        pitch = rect_pitch(t);
    } else if (!t.driver_zs && (t.pitch || !t.driver_layout)) {
        pitch = t.pitch ? t.pitch : t.width * cpp;
    } else if (t.driver_zs || (is_depth(t.fmt) && (!fixed::pow2(t.width) || !fixed::pow2(t.height)))) {
        pitch = t.driver_zs ? tile_pitch(d, t.width * cpp) : fixed::align_to(t.width * cpp, 64);
        if (t.driver_zs) tile_touch(d, t.mem.vram, t.mem.size, pitch, tile_zeta(t.fmt));
    } else {
        Layout l;
        const bool cube = t.target == PipeTexTarget::kCube, vol = t.target == PipeTexTarget::k3D;
        if (!l.init(t.fmt, t.width, t.height, t.levels, vol ? t.depth : 1u) || level >= t.levels) return false;
        ld = vol ? fm::max(t.depth >> level, 1u) : 1u;
        if (layer >= (cube ? 6u : ld)) return false;
        base = (cube ? layer * l.face() : 0u) + l.off[level], swz = true, lw = fm::max(t.width >> level, 1u), lh = fm::max(t.height >> level, 1u);
        z = vol ? layer : 0u, layer = 0;
    }
    if (layer || !w || !h || (swz && (x + w > lw || y + h > lh))) return false;
    const uint64_t start = t.mem.vram + base, end = swz ? start + uint64_t{lw} * lh * ld * cpp : start + uint64_t{y + h - 1} * pitch + uint64_t{x + w} * cpp;
    if (end > d->base.vram_bytes) return false;
    riva_wait_idle(&d->base);
    for (uint32_t j = 0; j < h; ++j)
        for (uint32_t i = 0; i < w; ++i, data += cpp) {
            const uint64_t at = swz ? start + uint64_t{nv::swizzle_index(x + i, y + j, z, lw, lh, ld)} * cpp : start + uint64_t{y + j} * pitch + uint64_t{x + i} * cpp;
            uint8_t px[4];
            if (write) {
                __builtin_memcpy(px, data, cpp);
                if (zs) abi::wr_le32(px, zs_to_hw(abi::rd_le32(px)));
                vram_bytes(d, static_cast<uint32_t>(at), px, cpp, true);
            } else {
                vram_bytes(d, static_cast<uint32_t>(at), px, cpp, false);
                if (zs) abi::wr_le32(px, zs_from_hw(abi::rd_le32(px)));
                __builtin_memcpy(data, px, cpp);
            }
        }
    return true;
}

bool riva_pipe_tex_write(FbDev* self, const pipe::Texture& t, uint32_t level, uint32_t layer, uint32_t x, uint32_t y, uint32_t w, uint32_t h,
                         const void* data) {
    return tex_rows(dev_of(self), t, level, layer, x, y, w, h, const_cast<uint8_t*>(static_cast<const uint8_t*>(data)), true);
}
bool riva_pipe_tex_read(FbDev* self, const pipe::Texture& t, uint32_t level, uint32_t layer, uint32_t x, uint32_t y, uint32_t w, uint32_t h,
                        void* data) {
    return tex_rows(dev_of(self), t, level, layer, x, y, w, h, static_cast<uint8_t*>(data), false);
}

// Copies of one format and size between linear surfaces by the blit object; gpu-srv does the others
bool riva_pipe_blit(FbDev* self, const pipe::Surface& ds, const pipe::Rect& dr, const pipe::Surface& ss, const pipe::Rect& sr, abi::PipeFilter,
                    bool mirror_x, bool mirror_y) {
    RivaDev* d = dev_of(self);
    Place dp, sp;
    const uint32_t cpp = pipe::fmt_info(ds.fmt).bytes;
    if (d->chipset == 0x28 && !mirror_x && !ds.pitch && ss.pitch && kelvin_rect_copy(d, ds, dr, ss, sr, mirror_y)) return true;
    if (mirror_x || mirror_y || ds.fmt != ss.fmt || dr.w != sr.w || dr.h != sr.h) return pipe_decline(*self, "blit: scaled, mirrored or converting");
    if (ds.driver_zs || ss.driver_zs || !place_of(d, ds, dp) || !place_of(d, ss, sp) || dp.swz || sp.swz) return pipe_decline(*self, "blit: layout");
    if (!copy_2d(d, {dp.off, dp.pitch, cpp}, dr.x, dr.y, {sp.off, sp.pitch, cpp}, sr.x, sr.y, sr.w, sr.h)) return pipe_decline(*self, "blit: 2D engine");
    return true;
}

void riva_pipe_caps(FbDev*, abi::PipeCaps& c) {
    c.level = static_cast<uint32_t>(abi::PipeLevel::kFixed);
    c.features = abi::kPipeFeatHw;
    c.max_tex_size = 1u << kMaxTexLog2, c.max_fs_units = 2, c.max_targets = 1, c.max_attribs = pipe::kMaxAttribs;
    c.max_point_size = c.max_line_width = fm::bits(64.0f);
    c.env_ops = bit(PipeEnvOp::kReplace) | bit(PipeEnvOp::kModulate) | bit(PipeEnvOp::kAdd) | bit(PipeEnvOp::kAddSigned) | bit(PipeEnvOp::kInterpolate);
    c.blend_src = kSrcFactors, c.blend_dst = kBlendFactors;
    c.blend_eqs = bit(abi::PipeBlendEq::kAdd);
    c.stencil_ops = 0xff;
    c.tex_wraps = bit(PipeWrap::kRepeat) | bit(PipeWrap::kMirroredRepeat) | bit(PipeWrap::kClampToEdge) | bit(PipeWrap::kClamp);
    c.fixed_flags = abi::kPipeFixedColorMask | abi::kPipeFixedCrossbar;
}

uint32_t riva_pipe_fmt_caps(FbDev*, PipeFmt f) {
    uint32_t c = pipe::fmt_is_vertex(f) ? abi::kFmtCapVertex : 0u;
    if (tex_format(f)) c |= abi::kFmtCapFilter;
    if (target_format(f)) c |= abi::kFmtCapRender | abi::kFmtCapBlend;
    return is_depth(f) ? c | abi::kFmtCapRender : c;
}

// FbDev::fixed_exact: the notes of build, except closest modes of common paths (docs/gpu-3d-interface.md)
bool riva_fixed_exact(FbDev* self, const pipe::State& st) {
    static const char* const kKept[] = {"GL_CLAMP with a linear filter", nullptr};
    return fixed_exact_by_notes(*self, [&] {
        Ctx c;
        build(dev_of(self), st, c, false);
    }, kKept);
}

// A texel of a swizzled level through the aperture
void swizzled_texel(const pipe::TexelView& v, uint32_t x, uint32_t y, uint32_t z, float out[4]) {
    const uint32_t cpp = pipe::fmt_info(v.fmt).bytes;
    uint8_t px[4];
    const uint64_t at = v.depth > 1 ? v.off + uint64_t{nv::swizzle_index(x, y, z, v.width, v.height, v.depth)} * cpp : v.off + z * v.slice + uint64_t{swizzle(v.width, v.height, x, y)} * cpp;
    vram_bytes(static_cast<RivaDev*>(const_cast<void*>(v.ctx)), static_cast<uint32_t>(at), px, cpp, false);
    if (!gpu::sw::texel_unpack(v.fmt, px, out)) out[0] = out[1] = out[2] = 0.0f, out[3] = 1.0f;
}

// FbDev::cpu_tex_view of the NV04 to NV2x: swizzled levels, texel by texel; depth stays with pipe_tex_read
bool cpu_tex_view(FbDev* self, const pipe::Texture& t, uint32_t level, pipe::TexelView& v) {
    if (t.target == PipeTexTarget::kRect && !level) {
        v.off = t.mem.vram, v.pitch = rect_pitch(t), v.width = t.width, v.height = t.height, v.fmt = t.fmt, v.slice = uint64_t{v.pitch} * t.height;
        return v.off + v.slice <= self->vram_bytes;
    }
    Layout l;
    const bool cube = t.target == PipeTexTarget::kCube, vol = t.target == PipeTexTarget::k3D;
    if (!t.driver_layout || t.pitch || is_depth(t.fmt) || !l.init(t.fmt, t.width, t.height, t.levels, vol ? t.depth : 1u) || level >= t.levels) return false;
    v.off = t.mem.vram + l.off[level], v.width = t.width >> level ? t.width >> level : 1u, v.height = t.height >> level ? t.height >> level : 1u, v.fmt = t.fmt;
    v.depth = vol ? fm::max(t.depth >> level, 1u) : 1u;
    v.slice = cube ? l.face() : vol ? 0u : l.off[level + 1] - l.off[level], v.texel = swizzled_texel, v.ctx = dev_of(self);
    return v.off + (cube ? v.slice * 6u : l.off[level + 1] - l.off[level]) <= self->vram_bytes;
}

} // namespace

void init_pipe(FbDev& b) {
    b.tnl_coord_min = -kCoordRange, b.tnl_coord_max = kCoordRange - 1.0f;
    b.pipe_caps = riva_pipe_caps, b.pipe_fmt_caps = riva_pipe_fmt_caps;
    b.pipe_tex_size = riva_pipe_tex_size, b.pipe_zs_size = riva_pipe_zs_size;
    b.pipe_tex_write = riva_pipe_tex_write, b.pipe_tex_read = riva_pipe_tex_read;
    b.pipe_clear = riva_pipe_clear, b.pipe_blit = riva_pipe_blit, b.draw_tris = riva_draw_tris;
    b.fixed_exact = riva_fixed_exact, b.cpu_tex_view = cpu_tex_view;
}

} // namespace fb::riva
