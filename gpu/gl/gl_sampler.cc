// libGL sampler state: texture object parameters and sampler objects (GL_ARB_sampler_objects), immutable textures
// (GL_ARB_texture_storage)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "gl/gl_int.h"

using namespace glint;

namespace {

bool wrap_ok(GLenum w) {
    if (enum_removed(w)) return false;
    if (w == GL_MIRROR_CLAMP_TO_EDGE) return mirror_clamp_ok();
    return (w == GL_CLAMP || w == GL_CLAMP_TO_EDGE || w == GL_REPEAT || w == GL_CLAMP_TO_BORDER || w == GL_MIRRORED_REPEAT) &&
           fixed_wrap_ok(w);
}

bool min_filter_ok(GLenum f) {
    return f == GL_NEAREST || f == GL_LINEAR || (f >= GL_NEAREST_MIPMAP_NEAREST && f <= GL_LINEAR_MIPMAP_LINEAR);
}

GlSampler* find_sampler(GLuint name) {
    GlContext& g = ctx();
    return name && name <= g.samplers.count && g.samplers[name - 1u].allocated ? &g.samplers[name - 1u] : nullptr;
}

// Number of values of a sampler parameter, 0 for other names
uint32_t sampler_values(GLenum pname) {
    float v[4];
    return sampling_get(GlSampling{}, pname, v);
}

bool sampler_call(GLuint name, GLenum pname, const void* v, GlSampler*& s) {
    if (begin_reject()) return false;
    if (!ctx().glsl || !(s = find_sampler(name))) return set_err(GL_INVALID_OPERATION), false;
    if (!sampler_values(pname)) return set_err(GL_INVALID_ENUM), false;
    return v != nullptr;
}

template <typename T, class F> bool compile_vec(const T* v, GLenum pname, const F& fn) {
    const uint32_t n = sampler_values(pname);
    return gl_compile_data(v, (n ? n : 1u) * sizeof(T), [=](const void* d) { fn(static_cast<const T*>(d)); });
}

void sampler_set(GLuint name, GLenum pname, const float* v) {
    GlSampler* s;
    if (!sampler_call(name, pname, v, s)) return;
    GlSampling next = *s;
    bool ok = true;
    sampling_set(next, pname, v, false, ok);
    if (!ok) return set_err(GL_INVALID_ENUM);
    flush_tris();
    state_changed(kSgTexObj);
    static_cast<GlSampling&>(*s) = next;
    ctx().state_dirty = true;
}

// Calls without a mapping to normalized values: border colours of integer textures
template <typename T> void sampler_set_raw(GLuint name, GLenum pname, const T* v) {
    float f[4] = {};
    for (uint32_t i = 0; v && i < sampler_values(pname); ++i) f[i] = static_cast<float>(v[i]);
    const ErrScope err;
    sampler_set(name, pname, v ? f : nullptr);
    if (GlSampler* s = v && pname == GL_TEXTURE_BORDER_COLOR && err.ok() ? find_sampler(name) : nullptr)
        __builtin_memcpy(s->border_int, v, 16);
}

template <typename T> void sampler_get(GLuint name, GLenum pname, T* out, bool norm) {
    GlSampler* s;
    if (!sampler_call(name, pname, out, s)) return;
    float v[4];
    if (!norm && sizeof(T) == 4u && T(0.5f) == T(0) && pname == GL_TEXTURE_BORDER_COLOR)
        return void(__builtin_memcpy(out, s->border_int, 16));
    const uint32_t n = sampling_get(*s, pname, v);
    for (uint32_t i = 0; i < n; ++i)
        out[i] = norm && pname == GL_TEXTURE_BORDER_COLOR ? static_cast<T>(static_cast<double>(v[i]) * 2147483647.0)
                                                          : static_cast<T>(v[i]);
}

// GL_ARB_texture_storage takes formats of a specified component size
bool sized_format(GLenum f) {
    switch (f) {
    case GL_SRGB: case GL_SRGB_ALPHA: case GL_SLUMINANCE: case GL_SLUMINANCE_ALPHA: case GL_BGRA: return false;
    default: break;
    }
    const GLenum base = f > 4u ? base_internal_format(static_cast<GLint>(f)) : GL_NONE;
    return base != GL_NONE && base != f && !generic_compressed(f);
}

void tex_storage(uint32_t k, bool proxy, GLsizei levels, GLenum ifmt, GLsizei w, GLsizei h, GLsizei d) {
    GlContext& g = ctx();
    if (!g.glsl) return set_err(GL_INVALID_OPERATION);
    if (!sized_format(ifmt) || ifmt_removed(ifmt)) return set_err(GL_INVALID_ENUM);
    if (!tgt_ok(k)) return set_err(GL_INVALID_ENUM);
    if (levels < 1 || w < 1 || h < 1 || d < 1) return set_err(GL_INVALID_VALUE);
    const uint32_t id = g.tex_units[g.active_tex_unit].bound[k];
    GlTexture* t = proxy ? nullptr : id < kDefTex ? ensure_tex(g, id) : nullptr;
    if (!proxy && (!t || t->immutable)) return set_err(GL_INVALID_OPERATION);
    // Layers do not count for the chain
    const GLsizei mh = k == kTgt1DArray ? 1 : h, md = tgt_depth_layers(k) ? 1 : d;
    const uint32_t top = static_cast<uint32_t>(w > mh ? (w > md ? w : md) : mh > md ? mh : md);
    GLsizei full = 1;
    while (k != kTgtRect && top >> full) ++full;
    if (levels > full) return set_err(GL_INVALID_OPERATION);
    const GLenum base = base_internal_format(static_cast<GLint>(ifmt));
    GLenum format, type;
    copy_transfer(color_fmt(ifmt), format, type);
    if (depth_base(base)) format = base, type = base == GL_DEPTH_STENCIL ? GL_UNSIGNED_INT_24_8 : GL_UNSIGNED_BYTE;
    const GLint f = static_cast<GLint>(ifmt);
    if (!tex_image_args(k, proxy, 0, f, w, h, d, 0, format, type) || proxy || !g.ready) return;
    const uint32_t unpack = g.bound_unpack_buf; // images without data, not from a pixel buffer
    g.bound_unpack_buf = 0u;
    t->storage_levels = static_cast<uint32_t>(levels);
    const ErrScope err;
    auto dim = [](GLsizei v, GLsizei l) { return v >> l ? v >> l : 1; };
    for (GLsizei l = 0; l < levels && err.ok(); ++l) {
        const GLsizei lw = dim(w, l), lh = k == kTgt1DArray ? h : dim(h, l), ld = tgt_depth_layers(k) ? d : dim(d, l);
        switch (k) {
        case kTgt1D: case kTgt2D: tex_image_12(tgt_enum(k), l, f, lw, lh, 0, format, type, nullptr); break;
        case kTgt3D: case kTgt2DArray: case kTgtCubeArray: glTexImage3D(tgt_enum(k), l, f, lw, lh, ld, 0, format, type, nullptr); break;
        case kTgtRect: case kTgt1DArray: glTexImage2D(tgt_enum(k), l, f, lw, lh, 0, format, type, nullptr); break;
        default:
            for (uint32_t i = 0; i < kCubeFaces; ++i)
                glTexImage2D(GL_TEXTURE_CUBE_MAP_POSITIVE_X + i, l, f, lw, lh, 0, format, type, nullptr);
            break;
        }
    }
    g.bound_unpack_buf = unpack;
    if (!err.ok()) return void(t->storage_levels = 0u);
    state_changed(kSgTexObj);
    t->immutable = true, t->imm_levels = t->storage_levels;
    clamp_levels(*t);
}

} // namespace

namespace glint {

const GlSampling& unit_sampling(const GlContext& g, uint32_t unit, const GlTexture& t) {
    const uint32_t s = unit < kMaxTexUnits ? g.tex_units[unit].sampler : 0u;
    return s && s <= g.samplers.count && g.samplers[s - 1u].allocated ? static_cast<const GlSampling&>(g.samplers[s - 1u]) : t;
}

// Sampler parameters of GL 2.1 table 3.19; false for other names, ok false for a bad value
bool sampling_set(GlSampling& s, GLenum pname, const float* v, bool rect, bool& ok) {
    const GLenum e = float_enum(v[0]);
    // Rectangles only clamp and do not filter between mipmaps (ARB_texture_rectangle)
    const bool wrap = wrap_ok(e) && (!rect || e == GL_CLAMP || e == GL_CLAMP_TO_EDGE || e == GL_CLAMP_TO_BORDER);
    switch (pname) {
    case GL_TEXTURE_WRAP_S:       if ((ok = wrap)) s.wrap_s = e; return true;
    case GL_TEXTURE_WRAP_T:       if ((ok = wrap)) s.wrap_t = e; return true;
    case GL_TEXTURE_WRAP_R:       if ((ok = wrap)) s.wrap_r = e; return true;
    case GL_TEXTURE_MIN_FILTER:
        if ((ok = min_filter_ok(e) && (!rect || e == GL_NEAREST || e == GL_LINEAR))) s.min_filter = e;
        return true;
    case GL_TEXTURE_MAG_FILTER:   if ((ok = e == GL_NEAREST || e == GL_LINEAR)) s.mag_filter = e; return true;
    case GL_TEXTURE_BORDER_COLOR:
        for (int i = 0; i < 4; ++i) s.border[i] = v[i]; // clamped when sampled with fixed-point images
        for (int i = 0; i < 4; ++i) s.border_int[i] = int_bits(v[i]);
        return true;
    case GL_TEXTURE_MIN_LOD:      s.min_lod = v[0]; return true;
    case GL_TEXTURE_MAX_LOD:      s.max_lod = v[0]; return true;
    case GL_TEXTURE_LOD_BIAS:     s.lod_bias = v[0]; return true;
    case GL_TEXTURE_MAX_ANISOTROPY_EXT: {
        const float most = static_cast<float>(max_aniso());
        if (!(ok = most != 0.0f)) return true;
        if (!(v[0] >= 1.0f)) return set_err(GL_INVALID_VALUE), true;
        return s.max_aniso = v[0] < most ? v[0] : most, true;
    }
    case GL_TEXTURE_COMPARE_MODE: if ((ok = e == GL_NONE || e == GL_COMPARE_R_TO_TEXTURE)) s.compare_mode = e; return true;
    case GL_TEXTURE_COMPARE_FUNC: if ((ok = e >= GL_NEVER && e <= GL_ALWAYS)) s.compare_func = e; return true;
    case GL_TEXTURE_SRGB_DECODE_EXT:
        if ((ok = srgb_ok() && (e == GL_DECODE_EXT || e == GL_SKIP_DECODE_EXT))) s.srgb_decode = e;
        return true;
    default: return false;
    }
}

uint32_t sampling_get(const GlSampling& s, GLenum pname, float* v) {
    auto put = [v](auto x) { return v[0] = static_cast<float>(x), 1u; };
    switch (pname) {
    case GL_TEXTURE_WRAP_S:       return put(s.wrap_s);
    case GL_TEXTURE_WRAP_T:       return put(s.wrap_t);
    case GL_TEXTURE_WRAP_R:       return put(s.wrap_r);
    case GL_TEXTURE_MIN_FILTER:   return put(s.min_filter);
    case GL_TEXTURE_MAG_FILTER:   return put(s.mag_filter);
    case GL_TEXTURE_MIN_LOD:      return put(s.min_lod);
    case GL_TEXTURE_MAX_LOD:      return put(s.max_lod);
    case GL_TEXTURE_LOD_BIAS:     return put(s.lod_bias);
    case GL_TEXTURE_MAX_ANISOTROPY_EXT: return max_aniso() ? put(s.max_aniso) : 0u;
    case GL_TEXTURE_COMPARE_MODE: return put(s.compare_mode);
    case GL_TEXTURE_COMPARE_FUNC: return put(s.compare_func);
    case GL_TEXTURE_SRGB_DECODE_EXT: return srgb_ok() ? put(s.srgb_decode) : 0u;
    case GL_TEXTURE_BORDER_COLOR:
        for (int i = 0; i < 4; ++i) {
            const float c = s.border[i];
            v[i] = !fragment_clamp(ctx()) ? c : c < 0.0f ? 0.0f : c > 1.0f ? 1.0f : c;
        }
        return 4u;
    default: return 0u;
    }
}

// Base and maximum level stay within the levels of an immutable texture
void clamp_levels(GlTexture& t) {
    if (!t.immutable) return;
    const int32_t top = t.storage_levels ? static_cast<int32_t>(t.storage_levels) - 1 : 0;
    t.base_level = t.base_level < 0 ? 0 : t.base_level < top ? t.base_level : top;
    t.max_level = t.max_level < t.base_level ? t.base_level : t.max_level < top ? t.max_level : top;
}

} // namespace glint

extern "C" {

void glGenSamplers(GLsizei count, GLuint* samplers) {
    if (begin_reject()) return;
    GlContext& g = ctx();
    gen_names(g.samplers, count, samplers);
    for (GLsizei i = 0; samplers && i < count; ++i)
        if (samplers[i] && samplers[i] <= g.samplers.count) init_sampling(g.samplers[samplers[i] - 1u]);
}

void glDeleteSamplers(GLsizei count, const GLuint* samplers) {
    if (begin_reject()) return;
    if (count < 0) return set_err(GL_INVALID_VALUE);
    GlContext& g = ctx();
    flush_tris();
    state_changed(kSgTexObj);
    for (GLsizei i = 0; samplers && i < count; ++i) {
        GlSampler* s = find_sampler(samplers[i]);
        if (!s) continue;
        for (GlTexUnit& u : g.tex_units)
            if (u.sampler == samplers[i]) u.sampler = 0u;
        label_drop(GL_SAMPLER, samplers[i]);
        *s = GlSampler{};
    }
    g.state_dirty = true;
}

GLboolean glIsSampler(GLuint sampler) {
    if (begin_reject()) return GL_FALSE;
    return find_sampler(sampler) ? GL_TRUE : GL_FALSE;
}

void glBindSampler(GLuint unit, GLuint sampler) {
    if (gl_compile([=] { glBindSampler(unit, sampler); })) return;
    if (begin_reject()) return;
    if (unit >= image_units()) return set_err(GL_INVALID_VALUE);
    if (sampler && !find_sampler(sampler)) return set_err(GL_INVALID_OPERATION);
    flush_tris();
    state_changed(kSgTexObj);
    ctx().tex_units[unit].sampler = sampler;
    ctx().state_dirty = true;
}

void glSamplerParameterf(GLuint sampler, GLenum pname, GLfloat param) {
    if (gl_compile([=] { glSamplerParameterf(sampler, pname, param); })) return;
    if (pname == GL_TEXTURE_BORDER_COLOR) return set_err(GL_INVALID_ENUM);
    sampler_set(sampler, pname, &param);
}
void glSamplerParameteri(GLuint sampler, GLenum pname, GLint param) { glSamplerParameterf(sampler, pname, static_cast<GLfloat>(param)); }
void glSamplerParameterfv(GLuint sampler, GLenum pname, const GLfloat* params) {
    if (compile_vec(params, pname, [=](const GLfloat* v) { glSamplerParameterfv(sampler, pname, v); })) return;
    sampler_set(sampler, pname, params);
}
void glSamplerParameteriv(GLuint sampler, GLenum pname, const GLint* params) {
    if (compile_vec(params, pname, [=](const GLint* v) { glSamplerParameteriv(sampler, pname, v); })) return;
    if (pname != GL_TEXTURE_BORDER_COLOR || !params) return sampler_set_raw(sampler, pname, params);
    float f[4];
    for (int i = 0; i < 4; ++i) f[i] = static_cast<float>((2.0 * params[i] + 1.0) / 4294967295.0); // GL 2.1 table 2.9
    sampler_set(sampler, pname, f);
}
void glSamplerParameterIiv(GLuint sampler, GLenum pname, const GLint* params) {
    if (compile_vec(params, pname, [=](const GLint* v) { glSamplerParameterIiv(sampler, pname, v); })) return;
    sampler_set_raw(sampler, pname, params);
}
void glSamplerParameterIuiv(GLuint sampler, GLenum pname, const GLuint* params) {
    if (compile_vec(params, pname, [=](const GLuint* v) { glSamplerParameterIuiv(sampler, pname, v); })) return;
    sampler_set_raw(sampler, pname, params);
}

void glGetSamplerParameterfv(GLuint sampler, GLenum pname, GLfloat* params) { sampler_get(sampler, pname, params, false); }
void glGetSamplerParameteriv(GLuint sampler, GLenum pname, GLint* params) { sampler_get(sampler, pname, params, true); }
void glGetSamplerParameterIiv(GLuint sampler, GLenum pname, GLint* params) { sampler_get(sampler, pname, params, false); }
void glGetSamplerParameterIuiv(GLuint sampler, GLenum pname, GLuint* params) { sampler_get(sampler, pname, params, false); }

void glTexStorage1D(GLenum target, GLsizei levels, GLenum internalformat, GLsizei width) {
    if (begin_reject()) return;
    const bool proxy = target == GL_PROXY_TEXTURE_1D;
    if (target != GL_TEXTURE_1D && !proxy) return set_err(GL_INVALID_ENUM);
    tex_storage(kTgt1D, proxy, levels, internalformat, width, 1, 1);
}

void glTexStorage2D(GLenum target, GLsizei levels, GLenum internalformat, GLsizei width, GLsizei height) {
    if (begin_reject()) return;
    const bool proxy = target == GL_PROXY_TEXTURE_2D || target == GL_PROXY_TEXTURE_CUBE_MAP || target == GL_PROXY_TEXTURE_RECTANGLE ||
                       target == GL_PROXY_TEXTURE_1D_ARRAY;
    const uint32_t k = proxy ? proxy_tgt(target) : tex_tgt(target);
    if (k != kTgt2D && k != kTgtCube && k != kTgtRect && k != kTgt1DArray) return set_err(GL_INVALID_ENUM);
    tex_storage(k, proxy, levels, internalformat, width, height, 1);
}

void glTexStorage3D(GLenum target, GLsizei levels, GLenum internalformat, GLsizei width, GLsizei height, GLsizei depth) {
    if (begin_reject()) return;
    const bool proxy = target == GL_PROXY_TEXTURE_3D || target == GL_PROXY_TEXTURE_2D_ARRAY || target == GL_PROXY_TEXTURE_CUBE_MAP_ARRAY;
    const uint32_t k = proxy ? proxy_tgt(target) : tex_tgt(target);
    if (k != kTgt3D && !tgt_depth_layers(k)) return set_err(GL_INVALID_ENUM);
    tex_storage(k, proxy, levels, internalformat, width, height, depth);
}

} // extern "C"
