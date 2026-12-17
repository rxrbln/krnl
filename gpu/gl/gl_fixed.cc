// Fixed-function hardware (abi::PipeLevel::kFixed): GL 1.x state as pipe commands, pixel rectangles as geometry, and
// the version and extensions its capabilities are enough for
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "core/shader/fmath.h"
#include "core/vec.h"
#include "gl/gl_pipe.h"

namespace glint {

namespace {

using abi::GpuCmdOp;
using abi::PipeEnvOp;
using abi::PipeEnvOperand;
using abi::PipeEnvSrc;

constexpr Mat4 kIdentity{{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1}};

template <class T> constexpr uint32_t num(T e) { return static_cast<uint32_t>(e); }

// Command under construction. Values that are not finite have no defined result in GL, but are no error: they become 0.
struct Cmd {
    uint32_t w[48], n = 1;
    Cmd& u(uint32_t v) { return w[n++] = v, *this; }
    Cmd& f(const float* v, uint32_t k) {
        for (uint32_t i = 0; i < k; ++i) {
            const uint32_t b = __builtin_bit_cast(uint32_t, v[i]);
            u((b & 0x7f800000u) == 0x7f800000u ? 0u : b);
        }
        return *this;
    }
    Cmd& f(float v) { return f(&v, 1); }
    void send(uint32_t key, GpuCmdOp op) { hdr(w, op, n), emit(kKeyFixed + key, w, n); }
};

void matrix(uint32_t which, const Mat4& m) { Cmd().u(which).f(m.m, 16).send(kFxMatrix + which, GpuCmdOp::kPipeSetMatrix); }

float sat(float v) { return v > 0.0f ? (v < 1.0f ? v : 1.0f) : 0.0f; }
uint32_t bit(uint32_t caps, uint32_t e) { return caps >> e & 1u; }
bool env_op(const GlContext& g, PipeEnvOp op) { return bit(g.pipe_caps.env_ops, num(op)); }

// One half of a combiner
struct Half {
    uint32_t &op, (&src)[3], (&opd)[3];
    PipeEnvOperand plain; // of the half
    void set(PipeEnvOp o, PipeEnvSrc a, PipeEnvSrc b = PipeEnvSrc::kPrevious, PipeEnvSrc c = PipeEnvSrc::kTexture) {
        op = num(o), src[0] = num(a), src[1] = num(b), src[2] = num(c);
        for (uint32_t& i : opd) i = num(plain);
    }
};

PipeEnvOp combine_op(GLenum e) {
    switch (e) {
    case GL_REPLACE: return PipeEnvOp::kReplace;
    case GL_ADD: return PipeEnvOp::kAdd;
    case GL_ADD_SIGNED: return PipeEnvOp::kAddSigned;
    case GL_INTERPOLATE: return PipeEnvOp::kInterpolate;
    case GL_SUBTRACT: return PipeEnvOp::kSubtract;
    case GL_DOT3_RGB: return PipeEnvOp::kDot3Rgb;
    case GL_DOT3_RGBA: return PipeEnvOp::kDot3Rgba;
    default: return PipeEnvOp::kModulate;
    }
}

uint32_t combine_src(GLenum e, uint32_t units) {
    if (e >= GL_TEXTURE0 && e < GL_TEXTURE0 + kFfPipeUnits)
        return units >> (e - GL_TEXTURE0) & 1u ? num(PipeEnvSrc::kTexture0) + (e - GL_TEXTURE0) : num(PipeEnvSrc::kTexture);
    return num(e == GL_CONSTANT ? PipeEnvSrc::kConstant : e == GL_PRIMARY_COLOR ? PipeEnvSrc::kPrimary
               : e == GL_PREVIOUS ? PipeEnvSrc::kPrevious : PipeEnvSrc::kTexture);
}

uint32_t combine_operand(GLenum e) {
    return num(e == GL_SRC_COLOR ? PipeEnvOperand::kColor : e == GL_ONE_MINUS_SRC_COLOR ? PipeEnvOperand::kOneMinusColor
               : e == GL_SRC_ALPHA ? PipeEnvOperand::kAlpha : PipeEnvOperand::kOneMinusAlpha);
}

// Texture environment as a combiner (GL 2.1 tables 3.22 to 3.25). Texels are stored as the RGBA of their base format;
// base tells which halves it leaves alone.
void env_combiner(const GlTexUnit& tu, GLenum base, uint32_t units, abi::PipeTexEnv& e) {
    using Op = PipeEnvOp;
    using Src = PipeEnvSrc;
    Half c{e.op_rgb, e.src_rgb, e.operand_rgb, PipeEnvOperand::kColor}, a{e.op_a, e.src_a, e.operand_a, PipeEnvOperand::kAlpha};
    const bool has_c = base != GL_ALPHA, has_a = base != GL_LUMINANCE && base != GL_RGB;
    c.set(Op::kReplace, Src::kPrevious), a.set(Op::kReplace, Src::kPrevious);
    switch (tu.env_mode) {
    case GL_REPLACE:
        if (has_c) c.set(Op::kReplace, Src::kTexture);
        if (has_a) a.set(Op::kReplace, Src::kTexture);
        break;
    case GL_DECAL: // undefined for the formats other than RGB and RGBA
        if (base == GL_RGB) c.set(Op::kReplace, Src::kTexture);
        if (base == GL_RGBA) c.set(Op::kInterpolate, Src::kTexture), e.operand_rgb[2] = num(PipeEnvOperand::kAlpha);
        break;
    case GL_BLEND:
        if (has_c) c.set(Op::kInterpolate, Src::kConstant);
        if (base == GL_INTENSITY) a.set(Op::kInterpolate, Src::kConstant);
        else if (has_a) a.set(Op::kModulate, Src::kTexture);
        break;
    case GL_ADD:
        if (has_c) c.set(Op::kAdd, Src::kTexture);
        if (has_a) a.set(base == GL_INTENSITY ? Op::kAdd : Op::kModulate, Src::kTexture);
        break;
    case GL_COMBINE:
        e.op_rgb = num(combine_op(tu.combine_rgb)), e.op_a = num(combine_op(tu.combine_alpha));
        for (uint32_t i = 0; i < 3; ++i) {
            e.src_rgb[i] = combine_src(tu.src_rgb[i], units), e.operand_rgb[i] = combine_operand(tu.op_rgb[i]);
            e.src_a[i] = combine_src(tu.src_alpha[i], units), e.operand_a[i] = combine_operand(tu.op_alpha[i]);
        }
        e.shift_rgb = tu.rgb_scale == 4.0f ? 2u : tu.rgb_scale == 2.0f, e.shift_a = tu.alpha_scale == 4.0f ? 2u : tu.alpha_scale == 2.0f;
        break;
    default:
        if (has_c) c.set(Op::kModulate, Src::kTexture);
        if (has_a) a.set(Op::kModulate, Src::kTexture);
        break;
    }
}

void tex_env(uint32_t u, uint32_t flags, const abi::PipeTexEnv& e, const float* constant) {
    float c[4];
    for (uint32_t i = 0; i < 4; ++i) c[i] = sat(constant[i]);
    uint32_t w[sizeof(e) / 4];
    __builtin_memcpy(w, &e, sizeof(e));
    Cmd m;
    m.u(u).u(flags);
    for (uint32_t i = 0; i < sizeof(e) / 4 - 4; ++i) m.u(w[i]);
    m.f(c, 4).send(kFxEnv + u, GpuCmdOp::kPipeSetTexEnv);
}

void unit_off(uint32_t u) {
    constexpr float kZero[4] = {};
    abi::PipeTexEnv e{};
    Half{e.op_rgb, e.src_rgb, e.operand_rgb, PipeEnvOperand::kColor}.set(PipeEnvOp::kReplace, PipeEnvSrc::kPrevious);
    Half{e.op_a, e.src_a, e.operand_a, PipeEnvOperand::kAlpha}.set(PipeEnvOp::kReplace, PipeEnvSrc::kPrevious);
    tex_env(u, 0, e, kZero);
}

abi::PipeTexGen gen_mode(const GlTexUnit& tu, uint32_t c) {
    using G = abi::PipeTexGen;
    if (!(tu.gen_en >> c & 1u)) return G::kOff;
    switch (tu.gen_mode[c]) {
    case GL_EYE_LINEAR: return G::kEyeLinear;
    case GL_OBJECT_LINEAR: return G::kObjectLinear;
    case GL_SPHERE_MAP: return c < 2 ? G::kSphere : G::kOff;
    case GL_REFLECTION_MAP: return c < 3 ? G::kReflection : G::kOff;
    case GL_NORMAL_MAP: return c < 3 ? G::kNormal : G::kOff;
    default: return G::kOff;
    }
}

void tex_gen(uint32_t u, const GlTexUnit* tu) {
    Cmd m;
    uint32_t modes = 0;
    for (uint32_t c = 0; tu && c < 4; ++c) modes |= num(gen_mode(*tu, c)) << 8 * c;
    m.u(u).u(modes);
    constexpr float kZero[4] = {};
    for (uint32_t c = 0; c < 4; ++c) {
        const auto g = static_cast<abi::PipeTexGen>(modes >> 8 * c & 0xffu);
        m.f(g == abi::PipeTexGen::kEyeLinear ? tu->gen_eye[c] : g == abi::PipeTexGen::kObjectLinear ? tu->gen_obj[c] : kZero, 4);
    }
    m.send(kFxGen + u, GpuCmdOp::kPipeSetTexGen);
}

// Material members, as kPipeMat* bits, of both faces that follow the colour
uint32_t tracked(const GlContext& g) {
    if (!g.color_mat_en) return 0;
    const GLenum m = g.color_mat_mode;
    const uint32_t bits = m == GL_AMBIENT ? abi::kPipeMatAmbient : m == GL_DIFFUSE ? abi::kPipeMatDiffuse
                        : m == GL_SPECULAR ? abi::kPipeMatSpecular : m == GL_EMISSION ? abi::kPipeMatEmission
                        : abi::kPipeMatAmbient | abi::kPipeMatDiffuse;
    return (g.color_mat_face != GL_BACK ? bits : 0u) | (g.color_mat_face != GL_FRONT ? bits << 4 : 0u);
}

void lighting(const GlContext& g, uint32_t pvm) {
    const uint32_t track = g.lighting_en ? tracked(g) : 0u;
    const uint32_t flags = (g.lighting_en ? abi::kPipeLtEnable : 0u) | (g.light_local_viewer ? abi::kPipeLtLocalViewer : 0u) |
                           (g.color_ctrl == GL_SEPARATE_SPECULAR_COLOR ? abi::kPipeLtSepSpecular : 0u) |
                           (g.normalize_en ? abi::kPipeLtNormalize : 0u) | (g.rescale_norm_en ? abi::kPipeLtRescaleNormal : 0u);
    Cmd m;
    m.u(flags).u(track | (g.lighting_en ? (pvm & ~track) * abi::kPipeMatVertex : 0u)).f(g.light_model_amb, 4);
    const GlMaterial* mats[2] = {&g.mat, &g.mat_back};
    for (const GlMaterial* k : mats) m.f(k->amb, 4).f(k->diff, 4).f(k->spec, 4).f(k->emis, 4).f(k->shininess);
    m.send(kFxLighting, GpuCmdOp::kPipeSetLighting);
    for (uint32_t i = 0; g.lighting_en && i < kMaxGlLights && i < abi::kPipeFixedLights; ++i) {
        const GlLight& l = g.lights[i];
        const float cut = l.spot_cutoff == 180.0f ? -1.0f : gpu::fmath::cos(l.spot_cutoff * (3.14159265358979f / 180.0f));
        Cmd c;
        c.u(i).u(l.enabled).f(l.amb, 4).f(l.diff, 4).f(l.spec, 4).f(l.eye_pos, 4).f(l.spot_dir, 3).f(l.spot_exp).f(cut).f(l.att, 3);
        c.send(kFxLight + i, GpuCmdOp::kPipeSetLight);
    }
}

void fragment(const GlContext& g, bool fog, bool coord, bool alpha) {
    const abi::PipeFog mode = !fog ? abi::PipeFog::kOff : g.fog_mode == GL_EXP ? abi::PipeFog::kExp
                            : g.fog_mode == GL_EXP2 ? abi::PipeFog::kExp2 : abi::PipeFog::kLinear;
    Cmd m;
    m.u((coord ? abi::kPipeFragFogCoord : 0u) | (g.color_sum_en ? abi::kPipeFragColorSum : 0u)).u(num(mode)).f(g.fog_color, 3);
    m.f(g.fog_density).f(g.fog_start).f(g.fog_end).u(compare(alpha ? g.alpha_func : GL_ALWAYS)).f(g.alpha_ref);
    m.send(kFxFragment, GpuCmdOp::kPipeSetFragment);
}

#ifdef GL_STATE_VERIFY
struct Verify {
    Verify() { emit_verify(true); }
    ~Verify() { emit_verify(false); }
};
#endif

// Runs f unless the commands of its state are the last ones sent
template <class F> void unless(bool sent, F f) {
#ifdef GL_STATE_VERIFY
    if (sent) {
        const Verify on;
        return f();
    }
#else
    if (sent) return;
#endif
    f();
}

constexpr uint32_t sg(uint32_t b) { return static_cast<uint32_t>(__builtin_ctz(b)); }

} // namespace

uint32_t fixed_units(const GlContext& g) { return g.pipe_caps.max_fs_units < kFfPipeUnits ? g.pipe_caps.max_fs_units : kFfPipeUnits; }

uint32_t fixed_inputs(const GlContext& g, uint32_t units, uint32_t pvm) {
    uint32_t in = 1u << abi::kFixedPosition;
    bool normal = g.lighting_en;
    for (uint32_t u = 0; u < kFfPipeUnits; ++u) {
        if (!(units >> u & 1u)) continue;
        for (uint32_t c = 0; c < 4; ++c) {
            const abi::PipeTexGen m = gen_mode(g.tex_units[u], c);
            if (m == abi::PipeTexGen::kOff) in |= 1u << (abi::kFixedTexCoord + u);
            normal |= m >= abi::PipeTexGen::kSphere;
        }
    }
    if (normal) in |= 1u << abi::kFixedNormal;
    if (!g.lighting_en || tracked(g)) in |= 1u << abi::kFixedColor;
    if (!g.lighting_en && g.color_sum_en) in |= 1u << abi::kFixedSecondary;
    if (g.fog_en && g.fog_coord_src == GL_FOG_COORD) in |= 1u << abi::kFixedFogCoord;
    for (uint32_t i = 0; g.lighting_en && i < abi::kPipeMatSlots; ++i)
        if (pvm >> i & 1u) in |= 1u << abi::kFixedMaterial[i];
    return in;
}

void fixed_state(const GLenum (&bases)[kFfPipeUnits], uint32_t pvm) {
    GlContext& g = ctx();
    GlFixedSent& s = g.fixed_sent;
    const uint64_t* gen = g.sg_gen;
    const bool valid = s.valid;
    const GlFixedSent now{true, pvm, gen[sg(kSgMatMv)], gen[sg(kSgMatProj)], gen[sg(kSgMatTex)], gen[sg(kSgFf)], gen[sg(kSgBuiltin)]};
    unless(valid && s.mv == now.mv, [&] { matrix(0, g.mv_stack[g.mv_top]); });
    unless(valid && s.proj == now.proj, [&] { matrix(1, g.proj_stack[g.proj_top]); });
    unless(valid && s.tex == now.tex, [&] {
        for (uint32_t u = 0; u < fixed_units(g); ++u)
            matrix(num(abi::PipeMatrix::kTexture0) + u, g.tex_units[u].tex_stack[g.tex_units[u].tex_top]);
    });
    unless(valid && s.ff == now.ff && s.values == now.values && s.pvm == pvm, [&] {
        lighting(g, pvm);
        for (uint32_t i = 0; i < kMaxClipPlanes; ++i)
            if (g.clip_plane_mask >> i & 1u) Cmd().u(i).f(g.clip_planes[i], 4).send(kFxClip + i, GpuCmdOp::kPipeSetClipPlane);
        uint32_t units = 0;
        for (uint32_t u = 0; u < fixed_units(g); ++u) units |= (bases[u] != GL_NONE) << u;
        for (uint32_t u = 0; u < fixed_units(g); ++u) {
            if (!(units >> u & 1u)) {
                unit_off(u);
                continue;
            }
            const GlTexUnit& tu = g.tex_units[u];
            abi::PipeTexEnv e{};
            env_combiner(tu, bases[u], units, e);
            const bool sprite = misc_cap_on<GL_POINT_SPRITE>() && (g.coord_replace >> u & 1u);
            tex_env(u, abi::kPipeEnvEnable | (sprite ? abi::kPipeEnvCoordReplace : 0u), e, tu.env_color);
            tex_gen(u, &tu);
        }
        fragment(g, g.fog_en, g.fog_coord_src == GL_FOG_COORD, g.alpha_test);
        Cmd().f(g.point_size_min).f(g.point_size_max).f(g.point_atten, 3).send(kFxPoint, GpuCmdOp::kPipeSetPoint);
    });
    s = now;
}

// --- Pixel rectangles ----------------------------------------------------------------------------------

namespace {

// Rectangles in window coordinates of one depth and colour each
class Rects {
public:
    Rects(float w, float h, bool textured) : sx_(2.0f / w), sy_(2.0f / h), textured_(textured) {}
    void add(float x0, float y0, float x1, float y1, float z, uint32_t argb, float s = 0.0f, float t = 0.0f) {
        if (v_.size() >= kBatch * 4u) flush();
        const float x[2] = {x0 * sx_ - 1.0f, x1 * sx_ - 1.0f}, y[2] = {y0 * sy_ - 1.0f, y1 * sy_ - 1.0f};
        for (uint32_t i = 0; i < 4; ++i) {
            const uint32_t r = i == 1 || i == 2, u = i >> 1;
            Vert v{{x[r], y[u], 2.0f * z - 1.0f}, {}, {r ? s : 0.0f, u ? t : 0.0f}};
            for (uint32_t c = 0; c < 4; ++c) v.rgba[c] = static_cast<uint8_t>(argb >> (c == 3 ? 24u : 16u - 8u * c));
            ok_ = ok_ && v_.push(v);
        }
    }
    bool flush() {
        const auto n = static_cast<uint32_t>(v_.size());
        const uint32_t bytes = n * static_cast<uint32_t>(sizeof(Vert));
        ok_ = ok_ && (!n || stream_reserve(bytes));
        if (ok_ && n) {
            const uint32_t off = stream_put(v_.data(), bytes);
            uint32_t w[2 + 3 * 4];
            hdr(w, GpuCmdOp::kPipeSetVertexBuffer, 6);
            w[1] = 0, w[2] = stream_handle(), w[3] = off, w[4] = sizeof(Vert), w[5] = 0;
            emit(kKeyVb, w, 6);
            const uint32_t a[3][4] = {{abi::kFixedPosition, 0, num(abi::PipeFmt::kR32G32B32Float), 0},
                                      {abi::kFixedColor, 0, num(abi::PipeFmt::kR8G8B8A8Unorm), 12},
                                      {abi::kFixedTexCoord, 0, num(abi::PipeFmt::kR32G32Float), 16}};
            const uint32_t na = textured_ ? 3 : 2;
            hdr(w, GpuCmdOp::kPipeSetVertexAttribs, 2 + na * 4);
            w[1] = na, __builtin_memcpy(w + 2, a, na * 16u);
            emit(key_of(GpuCmdOp::kPipeSetVertexAttribs), w, 2 + na * 4);
            hdr(w, GpuCmdOp::kPipeDraw, 6);
            w[1] = num(abi::PipePrim::kQuads), w[2] = 0, w[3] = n, w[4] = 1, w[5] = 0;
            push_draw(w, 6);
        }
        v_.clear();
        return ok_;
    }

private:
    struct Vert {
        float pos[3];
        uint8_t rgba[4];
        float tc[2];
    };
    static constexpr uint32_t kBatch = 2048;
    gpu::Vec<Vert> v_;
    float sx_, sy_;
    bool textured_, ok_ = true;
};

void attr_value(uint32_t loc, const float* v) {
    uint32_t w[6];
    hdr(w, GpuCmdOp::kPipeSetAttribValue, 6);
    w[1] = loc, __builtin_memcpy(w + 2, v, 16);
    emit(kKeyAttr + loc, w, 6);
}

// State of rectangles in window coordinates: no transform, lighting or coordinate generation. Colour and bitmap
// fragments pass texturing (textured: by the enabled units at the raster position's coordinates), fog and the alpha
// test (GL 2.1 sections 3.6.5 and 3.7).
void rect_state(const GLenum* bases, bool fragments) {
    GlContext& g = ctx();
    const float fw = static_cast<float>(active_fb_width(g)), fh = static_cast<float>(active_fb_height(g));
    const bool up = draw_up(g);
    uint32_t w[12];
    const float vp[6] = {0.0f, up ? 0.0f : fh, fw, up ? fh : -fh, 0.0f, 1.0f}, sizes[5] = {0.0f, 0.0f, 0.0f, 1.0f, 1.0f};
    hdr(w, GpuCmdOp::kPipeSetViewport, 7), __builtin_memcpy(w + 1, vp, sizeof(vp));
    emit(key_of(GpuCmdOp::kPipeSetViewport), w, 7);
    hdr(w, GpuCmdOp::kPipeSetRaster, 12);
    w[1] = 0, w[2] = num(abi::PipeCull::kNone), w[3] = w[4] = num(abi::PipePolyMode::kFill), w[10] = 0, w[11] = abi::kPipeNone;
    __builtin_memcpy(w + 5, sizes, sizeof(sizes));
    emit(key_of(GpuCmdOp::kPipeSetRaster), w, 12);

    g.fixed_sent = {};
    matrix(0, kIdentity), matrix(1, kIdentity);
    Cmd l;
    l.u(0).u(0);
    for (uint32_t i = 0; i < 4 + 2 * sizeof(abi::PipeMaterial) / 4; ++i) l.u(0);
    l.send(kFxLighting, GpuCmdOp::kPipeSetLighting);
    uint32_t units = 0;
    for (uint32_t u = 0; bases && u < fixed_units(g); ++u) units |= (bases[u] != GL_NONE) << u;
    for (uint32_t u = 0; u < fixed_units(g); ++u) {
        matrix(num(abi::PipeMatrix::kTexture0) + u, kIdentity);
        tex_gen(u, nullptr);
        abi::PipeTexEnv e{};
        if (units >> u & 1u) {
            env_combiner(g.tex_units[u], bases[u], units, e);
            tex_env(u, abi::kPipeEnvEnable, e, g.tex_units[u].env_color);
            attr_value(abi::kFixedTexCoord + u, g.raster_tex[u]);
        } else {
            unit_off(u);
        }
    }
    const float dist[4] = {g.raster_dist, 0.0f, 0.0f, 1.0f}, black[4] = {0.0f, 0.0f, 0.0f, 1.0f};
    fragment(g, fragments && g.fog_en, true, fragments && g.alpha_test);
    attr_value(abi::kFixedFogCoord, dist), attr_value(abi::kFixedSecondary, black);
}

// The image as the texture of unit 0, in tiles the hardware samples
bool draw_image_tex(const uint32_t* texels, uint32_t w, uint32_t h, float x0, float y0, float x1, float y1, float z) {
    GlContext& g = ctx();
    const uint32_t cap = g.pipe_caps.max_tex_size ? g.pipe_caps.max_tex_size : 256u, most = cap < 1024u ? cap : 1024u;
    const float zx = (x1 - x0) / static_cast<float>(w), zy = (y1 - y0) / static_cast<float>(h);
    constexpr float kZero[4] = {};
    abi::PipeTexEnv e{};
    Half{e.op_rgb, e.src_rgb, e.operand_rgb, PipeEnvOperand::kColor}.set(PipeEnvOp::kReplace, PipeEnvSrc::kTexture);
    Half{e.op_a, e.src_a, e.operand_a, PipeEnvOperand::kAlpha}.set(PipeEnvOp::kReplace, PipeEnvSrc::kTexture);
    tex_env(0, abi::kPipeEnvEnable, e, kZero);
    uint32_t s[18];
    hdr(s, GpuCmdOp::kPipeSetSampler, 18);
    const uint32_t wraps = bit(g.pipe_caps.tex_wraps, num(abi::PipeWrap::kClampToEdge)) ? num(abi::PipeWrap::kClampToEdge) : num(abi::PipeWrap::kRepeat);
    s[1] = 1, s[2] = 0, s[3] = s[4] = s[5] = wraps, s[6] = s[7] = num(abi::PipeFilter::kNearest), s[8] = num(abi::PipeMipFilter::kNone);
    s[9] = s[10] = 0, s[11] = __builtin_bit_cast(uint32_t, 1000.0f), s[12] = 1, s[13] = abi::kPipeNone, s[14] = s[15] = s[16] = s[17] = 0;
    emit(kKeySamp + gpu::pipe::kMaxUnits, s, 18);
    bool ok = true;
    for (uint32_t r = 0; ok && r < h; r += most)
        for (uint32_t c = 0; ok && c < w; c += most) {
            const uint32_t nw = w - c < most ? w - c : most, nh = h - r < most ? h - r : most;
            uint32_t tw = 8, th = 8;
            while (tw < nw) tw *= 2;
            while (th < nh) th *= 2;
            const uint32_t tex = image_tex(kColorFmt, nw, nh, texels + size_t{r} * w + c, w, tw, th);
            if (!tex) return false;
            uint32_t t[8];
            hdr(t, GpuCmdOp::kPipeSetTexture, 8);
            t[1] = 1, t[2] = 0, t[3] = tex, t[4] = num(abi::PipeTexTarget::k2D);
            t[5] = abi::kPipeSwzR | abi::kPipeSwzG << 8 | abi::kPipeSwzB << 16 | uint32_t{abi::kPipeSwzA} << 24, t[6] = t[7] = 0;
            emit(kKeyTex + gpu::pipe::kMaxUnits, t, 8);
            Rects q(static_cast<float>(active_fb_width(g)), static_cast<float>(active_fb_height(g)), true);
            q.add(x0 + zx * static_cast<float>(c), y0 + zy * static_cast<float>(r), x0 + zx * static_cast<float>(c + nw),
                  y0 + zy * static_cast<float>(r + nh), z, 0xffffffffu, static_cast<float>(nw) / static_cast<float>(tw),
                  static_cast<float>(nh) / static_cast<float>(th));
            ok = q.flush();
            gem_close(tex);
            drop_key(kKeyTex + gpu::pipe::kMaxUnits); // the next texture may get the same handle
        }
    return ok;
}

} // namespace

// glDrawPixels, glBitmap and glAccum images: colours as a texture while no unit is on, everything else as rectangles of
// equal neighbours in a row, which texture, fog and test like any other primitive
bool fixed_draw_image(PixDraw kind, const uint32_t* texels, uint32_t w, uint32_t h, float x0, float y0, float x1, float y1,
                      const GLenum (&bases)[kFfPipeUnits]) {
    GlContext& g = ctx();
    const bool fragments = kind == PixDraw::kColor || kind == PixDraw::kBitmap;
    bool textured = false;
    for (uint32_t u = 0; fragments && u < fixed_units(g); ++u) textured |= bases[u] != GL_NONE;
    emit_fragment_ops(kind == PixDraw::kRaw || kind == PixDraw::kDepthDirect);
    if (kind == PixDraw::kDepthDirect) pix_depth_state();
    rect_state(textured ? bases : nullptr, fragments);
    const float z = g.raster_pos[2];
    if (!textured && (kind == PixDraw::kColor || kind == PixDraw::kRaw)) return draw_image_tex(texels, w, h, x0, y0, x1, y1, z);
    if (textured) emit_unit_textures();

    uint32_t color = 0;
    for (uint32_t i = 0; i < 4; ++i)
        color |= static_cast<uint32_t>(sat(g.raster_color[i]) * 255.0f + 0.5f) << (i == 3 ? 24u : 16u - 8u * i);
    const float zx = (x1 - x0) / static_cast<float>(w), zy = (y1 - y0) / static_cast<float>(h);
    Rects out(static_cast<float>(active_fb_width(g)), static_cast<float>(active_fb_height(g)), false);
    // Rectangles of the neighbours whose bits under mask are equal, without those that have none of need
    auto runs = [&](uint32_t mask, uint32_t need) {
        for (uint32_t r = 0; r < h; ++r) {
            const uint32_t* row = texels + size_t{r} * w;
            const float yt = y0 + zy * static_cast<float>(r), yb = y0 + zy * static_cast<float>(r + 1);
            for (uint32_t c = 0, e; c < w; c = e) {
                const uint32_t v = row[c] & mask;
                for (e = c + 1; e < w && (row[e] & mask) == v;) ++e;
                if (need && !(v & need)) continue;
                const bool depth = kind == PixDraw::kDepth || kind == PixDraw::kDepthDirect;
                out.add(x0 + zx * static_cast<float>(c), yt, x0 + zx * static_cast<float>(e), yb,
                        depth ? static_cast<float>(v) / 16777215.0f : z, kind == PixDraw::kColor ? v : color);
            }
        }
        return out.flush();
    };
    if (kind == PixDraw::kBitmap) return runs(0x80000000u, 0x80000000u);
    if (kind == PixDraw::kColor) return runs(~0u, 0u);
    if (kind != PixDraw::kStencil) return runs(0xffffffu, 0u);
    pix_stencil_state(0u, 0xffu);
    out.add(x0, y0, x1, y1, z, 0u);
    bool ok = out.flush();
    for (uint32_t b = 0; ok && b < 8; ++b) pix_stencil_state(0xffu, 1u << b), ok = runs(0x10000u << b, 0x10000u << b);
    return ok;
}

// --- Texture formats -----------------------------------------------------------------------------------

// Storage of a colour image: the 16-bit format of the requested sizes where the hardware samples it
abi::PipeFmt fixed_store_fmt(GLenum ifmt) {
    using F = abi::PipeFmt;
    F f = F::kNone;
    switch (ifmt) {
    case GL_R3_G3_B2: case GL_RGB4: case GL_RGB5: case GL_RGB565: f = F::kB5G6R5Unorm; break;
    case GL_RGBA2: case GL_RGBA4: f = F::kB4G4R4A4Unorm; break;
    case GL_RGB5_A1: f = F::kB5G5R5A1Unorm; break;
    default: return kColorFmt;
    }
    return glsl_fmt_caps(f, 0u) & abi::kFmtCapFilter ? f : kColorFmt;
}

// B8G8R8A8 texels to one of those formats
void fixed_pack16(abi::PipeFmt f, const uint32_t* src, uint32_t n, uint8_t* dst) {
    const bool c565 = f == abi::PipeFmt::kB5G6R5Unorm, c444 = f == abi::PipeFmt::kB4G4R4A4Unorm;
    const uint32_t bits[4] = {c444 ? 4u : 5u, c565 ? 6u : c444 ? 4u : 5u, c444 ? 4u : 5u, c565 ? 0u : c444 ? 4u : 1u}; // B, G, R, A
    for (uint32_t i = 0; i < n; ++i, dst += 2) {
        uint32_t v = 0, at = 0;
        for (uint32_t c = 0; c < 4; at += bits[c++]) v |= ((src[i] >> 8 * c & 255u) * ((1u << bits[c]) - 1u) + 127u) / 255u << at;
        dst[0] = static_cast<uint8_t>(v), dst[1] = static_cast<uint8_t>(v >> 8);
    }
}

// --- Capabilities --------------------------------------------------------------------------------------

bool fixed_env_ok(GLenum pname, GLenum e) {
    const GlContext& g = ctx();
    if (!hw_fixed(g)) return true;
    if (pname == GL_TEXTURE_ENV_MODE) {
        if (e == GL_ADD) return env_op(g, PipeEnvOp::kAdd);
        if (e != GL_COMBINE) return true;
        constexpr PipeEnvOp kAll[] = {PipeEnvOp::kReplace, PipeEnvOp::kModulate, PipeEnvOp::kAdd, PipeEnvOp::kAddSigned, PipeEnvOp::kInterpolate};
        for (PipeEnvOp op : kAll)
            if (!env_op(g, op)) return false;
        return true;
    }
    return (pname != GL_COMBINE_RGB && pname != GL_COMBINE_ALPHA) || env_op(g, combine_op(e));
}

bool fixed_factor_ok(GLenum f, bool dst) {
    const GlContext& g = ctx();
    return !hw_fixed(g) || bit(dst ? g.pipe_caps.blend_dst : g.pipe_caps.blend_src, blend_factor(f));
}

bool fixed_equation_ok(GLenum e) { return !hw_fixed(ctx()) || bit(ctx().pipe_caps.blend_eqs, blend_eq(e)); }

namespace {

// Textures of any size include rectangles
uint32_t fixed_flags(const abi::PipeCaps& c) { return c.fixed_flags | (c.features & abi::kPipeFeatNpot ? abi::kPipeFixedRect : 0u); }

} // namespace

bool fixed_target_ok(uint32_t k) {
    const abi::PipeCaps& c = ctx().pipe_caps;
    const uint32_t need = k == kTgt3D ? abi::kPipeFeatTex3d : k == kTgtCube ? abi::kPipeFeatTexCube : 0u;
    return !hw_fixed(ctx()) || (k <= kTgtRect && (c.features & need) == need && (k != kTgtRect || (fixed_flags(c) & abi::kPipeFixedRect)));
}

bool fixed_image_ok(uint32_t k, GLenum base, uint32_t w, uint32_t h) {
    const uint32_t f = ctx().pipe_caps.features;
    const bool pot = !(w & (w - 1u)) && !(h & (h - 1u));
    return !hw_fixed(ctx()) || ((pot || k == kTgtRect || (f & abi::kPipeFeatNpot)) && (!depth_base(base) || (f & abi::kPipeFeatShadow)));
}

// GL 1.0 has GL_REPEAT and GL_CLAMP
bool fixed_wrap_ok(GLenum w) { return !hw_fixed(ctx()) || w == GL_REPEAT || w == GL_CLAMP || bit(ctx().pipe_caps.tex_wraps, wrap(w)); }

namespace {

constexpr uint32_t b(PipeEnvOp e) { return 1u << num(e); }
constexpr uint32_t b(abi::PipeBlendFactor e) { return 1u << num(e); }
constexpr uint32_t b(abi::PipeBlendEq e) { return 1u << num(e); }
constexpr uint32_t b(abi::PipeStencilOp e) { return 1u << num(e); }
constexpr uint32_t b(abi::PipeWrap e) { return 1u << num(e); }

constexpr uint32_t kCombineExt = b(PipeEnvOp::kReplace) | b(PipeEnvOp::kModulate) | b(PipeEnvOp::kAdd) | b(PipeEnvOp::kAddSigned) | b(PipeEnvOp::kInterpolate);
constexpr uint32_t kCombine = kCombineExt | b(PipeEnvOp::kSubtract);
constexpr uint32_t kDot3 = b(PipeEnvOp::kDot3Rgb) | b(PipeEnvOp::kDot3Rgba);
constexpr uint32_t kConstColor = b(abi::PipeBlendFactor::kConstColor) | b(abi::PipeBlendFactor::kOneMinusConstColor) |
                                 b(abi::PipeBlendFactor::kConstAlpha) | b(abi::PipeBlendFactor::kOneMinusConstAlpha);
constexpr uint32_t kMinMax = b(abi::PipeBlendEq::kMin) | b(abi::PipeBlendEq::kMax);
constexpr uint32_t kSubtract = b(abi::PipeBlendEq::kSubtract) | b(abi::PipeBlendEq::kReverseSubtract);
constexpr uint32_t kIncrWrap = b(abi::PipeStencilOp::kIncrWrap) | b(abi::PipeStencilOp::kDecrWrap);
constexpr uint32_t kEdge = b(abi::PipeWrap::kClampToEdge), kBorder = b(abi::PipeWrap::kClampToBorder), kMirror = b(abi::PipeWrap::kMirroredRepeat);

// What an extension or version needs, all bits of each
struct Needs {
    uint32_t units = 0, env = 0, wraps = 0, factors = 0, eqs = 0, stencil = 0, flags = 0, features = 0;
};
struct Item {
    const char* name;
    Needs needs;
};

constexpr Item kExts[] = {
    // First the ones old games look for: they copy only the start of the string
    {"GL_ARB_multitexture", {.units = 2}},
    {"GL_ARB_texture_env_add", {.env = b(PipeEnvOp::kAdd)}},
    {"GL_ARB_texture_env_combine", {.env = kCombine}},
    {"GL_ARB_texture_env_crossbar", {.units = 2, .env = kCombine, .flags = abi::kPipeFixedCrossbar}},
    {"GL_ARB_texture_env_dot3", {.env = kCombine | kDot3}},
    {"GL_EXT_texture_env_add", {.env = b(PipeEnvOp::kAdd)}},
    {"GL_EXT_texture_env_combine", {.env = kCombineExt}},
    {"GL_ARB_depth_texture", {.features = abi::kPipeFeatShadow}},
    {"GL_ARB_map_buffer_range", {}},
    {"GL_ARB_pixel_buffer_object", {}},
    {"GL_ARB_point_parameters", {}},
    {"GL_ARB_point_sprite", {}},
    {"GL_ARB_shadow", {.features = abi::kPipeFeatShadow}},
    {"GL_ARB_texture_border_clamp", {.wraps = kBorder}},
    {"GL_ARB_texture_cube_map", {.features = abi::kPipeFeatTexCube}},
    {"GL_ARB_texture_mirrored_repeat", {.wraps = kMirror}},
    {"GL_ARB_texture_non_power_of_two", {.features = abi::kPipeFeatNpot}},
    {"GL_ARB_vertex_array_object", {}},
    {"GL_ARB_vertex_buffer_object", {}},
    {"GL_ARB_window_pos", {}},
    {"GL_EXT_abgr", {}},
    {"GL_EXT_bgra", {}},
    {"GL_EXT_blend_color", {.factors = kConstColor}},
    {"GL_EXT_blend_func_separate", {.flags = abi::kPipeFixedSepAlpha}},
    {"GL_EXT_blend_minmax", {.eqs = kMinMax}},
    {"GL_EXT_blend_subtract", {.eqs = kSubtract}},
    {"GL_EXT_fog_coord", {}},
    {"GL_EXT_framebuffer_object", {}},
    {"GL_EXT_pixel_buffer_object", {}},
    {"GL_EXT_rescale_normal", {}},
    {"GL_EXT_secondary_color", {}},
    {"GL_EXT_separate_specular_color", {}},
    {"GL_EXT_shadow_funcs", {.features = abi::kPipeFeatShadow}},
    {"GL_EXT_stencil_wrap", {.stencil = kIncrWrap}},
    {"GL_EXT_texture3D", {.features = abi::kPipeFeatTex3d}},
    {"GL_EXT_texture_compression_s3tc", {.features = abi::kPipeFeatTexCompressed}},
    {"GL_EXT_texture_cube_map", {.features = abi::kPipeFeatTexCube}},
    {"GL_EXT_texture_edge_clamp", {.wraps = kEdge}},
    {"GL_EXT_texture_rectangle", {.flags = abi::kPipeFixedRect}},
    {"GL_EXT_vertex_array", {}},
    {"GL_NV_texture_rectangle", {.flags = abi::kPipeFixedRect}},
    {"GL_OES_read_format", {}},
    {"GL_SGIS_generate_mipmap", {}},
    {"GL_SGIS_texture_edge_clamp", {.wraps = kEdge}},
};

// What each version adds to the one before
constexpr Item kVersions[] = {
    {"1.2 krnl-gl", {.wraps = kEdge, .features = abi::kPipeFeatTex3d}},
    {"1.3 krnl-gl", {.units = 2, .env = kCombine | kDot3, .wraps = kBorder, .features = abi::kPipeFeatTexCube}},
    {"1.4 krnl-gl", {.wraps = kMirror, .factors = kConstColor, .eqs = kMinMax | kSubtract, .stencil = kIncrWrap,
                     .flags = abi::kPipeFixedSepAlpha | abi::kPipeFixedCrossbar, .features = abi::kPipeFeatShadow}},
};

bool meets(const GlContext& g, const Needs& n) {
    const abi::PipeCaps& c = g.pipe_caps;
    auto all = [](uint32_t have, uint32_t need) { return (have & need) == need; };
    return fixed_units(g) >= n.units && all(c.env_ops, n.env) && all(c.tex_wraps, n.wraps) && all(c.blend_src & c.blend_dst, n.factors) &&
           all(c.blend_eqs, n.eqs) && all(c.stencil_ops, n.stencil) && all(fixed_flags(c), n.flags) && all(c.features, n.features);
}

} // namespace

const char* fixed_version() {
    const char* v = "1.1 krnl-gl";
    for (const Item& i : kVersions) {
        if (!meets(ctx(), i.needs)) break;
        v = i.name;
    }
    return v;
}

const char* fixed_extension(uint32_t i) {
    for (const Item& e : kExts)
        if (meets(ctx(), e.needs) && i-- == 0u) return e.name;
    return nullptr;
}

} // namespace glint
