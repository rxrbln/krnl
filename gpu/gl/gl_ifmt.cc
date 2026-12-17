// Queries about internal formats (GL_ARB_internalformat_query, GL_ARB_internalformat_query2)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "gl/gl_int.h"
#include "core/shader/glsl.h"
#include "core/util/bc.h"

uint32_t max_tex_size();
uint32_t max_tex_3d_size();
uint32_t max_rect_size();

namespace glint {

namespace {
// Formats whose texels may be reinterpreted as each other (GL 4.3 table 8.21)
struct ClassRow {
    GLenum ifmt, cls;
};
constexpr ClassRow kClasses[] = {
    {GL_RGBA32F, GL_VIEW_CLASS_128_BITS}, {GL_RGBA32UI, GL_VIEW_CLASS_128_BITS}, {GL_RGBA32I, GL_VIEW_CLASS_128_BITS},
    {GL_RGB32F, GL_VIEW_CLASS_96_BITS}, {GL_RGB32UI, GL_VIEW_CLASS_96_BITS}, {GL_RGB32I, GL_VIEW_CLASS_96_BITS},
    {GL_RGBA16F, GL_VIEW_CLASS_64_BITS}, {GL_RG32F, GL_VIEW_CLASS_64_BITS}, {GL_RGBA16UI, GL_VIEW_CLASS_64_BITS},
    {GL_RG32UI, GL_VIEW_CLASS_64_BITS}, {GL_RGBA16I, GL_VIEW_CLASS_64_BITS}, {GL_RG32I, GL_VIEW_CLASS_64_BITS},
    {GL_RGBA16, GL_VIEW_CLASS_64_BITS}, {GL_RGBA16_SNORM, GL_VIEW_CLASS_64_BITS},
    {GL_RGB16, GL_VIEW_CLASS_48_BITS}, {GL_RGB16_SNORM, GL_VIEW_CLASS_48_BITS}, {GL_RGB16F, GL_VIEW_CLASS_48_BITS},
    {GL_RGB16UI, GL_VIEW_CLASS_48_BITS}, {GL_RGB16I, GL_VIEW_CLASS_48_BITS},
    {GL_RG16F, GL_VIEW_CLASS_32_BITS}, {GL_R11F_G11F_B10F, GL_VIEW_CLASS_32_BITS}, {GL_R32F, GL_VIEW_CLASS_32_BITS},
    {GL_RGB10_A2UI, GL_VIEW_CLASS_32_BITS}, {GL_RGBA8UI, GL_VIEW_CLASS_32_BITS}, {GL_RG16UI, GL_VIEW_CLASS_32_BITS},
    {GL_R32UI, GL_VIEW_CLASS_32_BITS}, {GL_RGBA8I, GL_VIEW_CLASS_32_BITS}, {GL_RG16I, GL_VIEW_CLASS_32_BITS},
    {GL_R32I, GL_VIEW_CLASS_32_BITS}, {GL_RGB10_A2, GL_VIEW_CLASS_32_BITS}, {GL_RGBA8, GL_VIEW_CLASS_32_BITS},
    {GL_RG16, GL_VIEW_CLASS_32_BITS}, {GL_RGBA8_SNORM, GL_VIEW_CLASS_32_BITS}, {GL_RG16_SNORM, GL_VIEW_CLASS_32_BITS},
    {GL_SRGB8_ALPHA8, GL_VIEW_CLASS_32_BITS}, {GL_RGB9_E5, GL_VIEW_CLASS_32_BITS},
    {GL_RGB8, GL_VIEW_CLASS_24_BITS}, {GL_RGB8_SNORM, GL_VIEW_CLASS_24_BITS}, {GL_SRGB8, GL_VIEW_CLASS_24_BITS},
    {GL_RGB8UI, GL_VIEW_CLASS_24_BITS}, {GL_RGB8I, GL_VIEW_CLASS_24_BITS},
    {GL_R16F, GL_VIEW_CLASS_16_BITS}, {GL_RG8UI, GL_VIEW_CLASS_16_BITS}, {GL_R16UI, GL_VIEW_CLASS_16_BITS},
    {GL_RG8I, GL_VIEW_CLASS_16_BITS}, {GL_R16I, GL_VIEW_CLASS_16_BITS}, {GL_RG8, GL_VIEW_CLASS_16_BITS},
    {GL_R16, GL_VIEW_CLASS_16_BITS}, {GL_RG8_SNORM, GL_VIEW_CLASS_16_BITS}, {GL_R16_SNORM, GL_VIEW_CLASS_16_BITS},
    {GL_R8UI, GL_VIEW_CLASS_8_BITS}, {GL_R8I, GL_VIEW_CLASS_8_BITS}, {GL_R8, GL_VIEW_CLASS_8_BITS},
    {GL_R8_SNORM, GL_VIEW_CLASS_8_BITS},
    {GL_COMPRESSED_RED_RGTC1, GL_VIEW_CLASS_RGTC1_RED}, {GL_COMPRESSED_SIGNED_RED_RGTC1, GL_VIEW_CLASS_RGTC1_RED},
    {GL_COMPRESSED_RG_RGTC2, GL_VIEW_CLASS_RGTC2_RG}, {GL_COMPRESSED_SIGNED_RG_RGTC2, GL_VIEW_CLASS_RGTC2_RG},
    {GL_COMPRESSED_RGBA_BPTC_UNORM, GL_VIEW_CLASS_BPTC_UNORM}, {GL_COMPRESSED_SRGB_ALPHA_BPTC_UNORM, GL_VIEW_CLASS_BPTC_UNORM},
    {GL_COMPRESSED_RGB_BPTC_SIGNED_FLOAT, GL_VIEW_CLASS_BPTC_FLOAT}, {GL_COMPRESSED_RGB_BPTC_UNSIGNED_FLOAT, GL_VIEW_CLASS_BPTC_FLOAT},
    {GL_COMPRESSED_RGB_S3TC_DXT1_EXT, GL_VIEW_CLASS_S3TC_DXT1_RGB},
    {GL_COMPRESSED_SRGB_S3TC_DXT1_EXT, GL_VIEW_CLASS_S3TC_DXT1_RGB},
    {GL_COMPRESSED_RGBA_S3TC_DXT1_EXT, GL_VIEW_CLASS_S3TC_DXT1_RGBA},
    {GL_COMPRESSED_SRGB_ALPHA_S3TC_DXT1_EXT, GL_VIEW_CLASS_S3TC_DXT1_RGBA},
    {GL_COMPRESSED_RGBA_S3TC_DXT3_EXT, GL_VIEW_CLASS_S3TC_DXT3_RGBA},
    {GL_COMPRESSED_SRGB_ALPHA_S3TC_DXT3_EXT, GL_VIEW_CLASS_S3TC_DXT3_RGBA},
    {GL_COMPRESSED_RGBA_S3TC_DXT5_EXT, GL_VIEW_CLASS_S3TC_DXT5_RGBA},
    {GL_COMPRESSED_SRGB_ALPHA_S3TC_DXT5_EXT, GL_VIEW_CLASS_S3TC_DXT5_RGBA},
};
} // namespace

bool view_class_row(uint32_t i, GLenum& ifmt, GLenum& cls) {
    if (i >= sizeof(kClasses) / sizeof(kClasses[0])) return false;
    return ifmt = kClasses[i].ifmt, cls = kClasses[i].cls, true;
}

GLenum view_class(GLenum ifmt) {
    for (const ClassRow& r : kClasses)
        if (r.ifmt == ifmt) return r.cls;
    return GL_NONE;
}

} // namespace glint

using namespace glint;

namespace {

// A resource: an internal format used with a target
struct Res {
    GLenum target, ifmt, base;
    uint32_t k; // texture target, kTgtCount for renderbuffers
    bool ok;    // the GL can create it
    abi::PipeFmt fmt, comp, drawn, store; // of its texels for the client, compressed, as an attachment, as sampled

    bool buffer() const { return k == kTgtBuffer; }
    bool rbo() const { return k == kTgtCount; }
    bool image() const { return ok && !buffer() && !rbo() && !tgt_ms(k); } // images with texels from the client
    bool depth() const { return base == GL_DEPTH_COMPONENT || base == GL_DEPTH_STENCIL; }
    bool stencil() const { return base == GL_STENCIL_INDEX || base == GL_DEPTH_STENCIL; }
    bool color() const { return ok && !depth() && !stencil(); }
    bool ints() const { return color() && fmt_is_int(fmt); }
    bool srgb() const { return color() && (comp != abi::PipeFmt::kNone ? raw_fmt(comp) != comp : raw_fmt(fmt) != fmt); }
    bool renderable() const { return ok && !buffer() && fb_base_format(ifmt) != GL_NONE && (!color() || fmt_renderable(drawn)); }
    bool samples() const { return renderable() && (rbo() || tgt_ms(k)); }
};

Res resource(GLenum target, uint32_t k, GLenum ifmt) {
    Res r{target, ifmt, GL_NONE, k, false, abi::PipeFmt::kNone, abi::PipeFmt::kNone, abi::PipeFmt::kNone, abi::PipeFmt::kNone};
    if (!has_glsl(ctx()) || (k < kTgtCount && !tgt_ok(k)) || ifmt_removed(ifmt)) return r;
    if (r.buffer()) {
        r.fmt = r.drawn = r.store = tex_buffer_fmt(ifmt), r.ok = tex_buffer_ok() && r.fmt != abi::PipeFmt::kNone;
        r.base = r.ok ? base_internal_format(static_cast<GLint>(ifmt)) : GL_NONE;
        return r;
    }
    r.base = r.rbo() || tgt_ms(k) ? fb_base_format(ifmt) : base_internal_format(static_cast<GLint>(ifmt));
    if (r.base == GL_NONE) return r;
    r.comp = comp_fmt(static_cast<GLint>(ifmt));
    r.fmt = r.depth() || r.stencil() ? ds_fmt(ifmt) : color_fmt(ifmt);
    r.drawn = r.depth() || r.stencil() ? r.fmt : target_fmt(r.base, ifmt, r.rbo());
    GlTexture t{};
    t.ifmt = ifmt, t.base_fmt = r.base;
    r.store = r.rbo() ? r.fmt : tex_pipe_fmt(t);
    r.ok = true;
    if (tgt_ms(k)) r.ok = tex_ms_ok() && (r.base != GL_STENCIL_INDEX || base_internal_format(static_cast<GLint>(ifmt)) != GL_NONE) && r.renderable();
    else if (k == kTgt3D) r.ok = !r.depth() && !r.stencil();
    if (r.comp != abi::PipeFmt::kNone && k != kTgt2D && k != kTgtCube && !comp_sliced(k, static_cast<GLint>(ifmt))) r.ok = false;
    return r;
}

// Sample counts in descending order; formats without multisampling have a single one
uint32_t sample_counts(const Res& r, int64_t out[32]) {
    if (!r.samples()) return 0u;
    const uint32_t have = fmt_can(r.store, abi::kFmtCapMultisample) ? ctx().pipe_caps.sample_counts & ~1u : 0u;
    uint32_t n = 0;
    for (uint32_t c = 1u << 31; c > 1u; c >>= 1)
        if ((have & c) && c <= max_samples(ctx())) out[n++] = c;
    if (!n) out[n++] = 1;
    return n;
}

int64_t max_dim(const Res& r, GLenum pname) {
    if (!r.ok) return 0;
    const bool flat = r.k == kTgt1D || r.buffer(), deep = tgt_depth_layers(r.k) || r.k == kTgt2DMSArray, layers = deep || r.k == kTgt1DArray;
    if (pname == GL_MAX_LAYERS) return layers ? max_tex_layers() : 0;
    if (pname == GL_MAX_HEIGHT && (flat || r.k == kTgt1DArray)) return flat ? 0 : max_tex_layers();
    if (pname == GL_MAX_DEPTH) return deep ? max_tex_layers() : r.k == kTgt3D ? max_tex_3d_size() : 0;
    return r.buffer() ? ctx().pipe_caps.max_texel_buffer : r.k == kTgt3D ? max_tex_3d_size()
         : r.k == kTgtCube || r.k == kTgtCubeArray ? max_cube_size() : r.k == kTgtRect ? max_rect_size() : max_tex_size();
}

int64_t combined_dims(const Res& r) {
    if (!r.ok) return 0;
    int64_t n = 1;
    constexpr GLenum kDims[] = {GL_MAX_WIDTH, GL_MAX_HEIGHT, GL_MAX_DEPTH};
    for (GLenum p : kDims)
        if (const int64_t d = max_dim(r, p)) n *= d;
    int64_t s[32];
    if (tgt_ms(r.k) && sample_counts(r, s)) n *= s[0];
    return r.k == kTgtCube || r.k == kTgtCubeArray ? n * kCubeFaces : n;
}

// Pixel format and type that hold the texels without loss
void pixel_format(const Res& r, GLenum& format, GLenum& type) {
    using F = abi::PipeFmt;
    format = r.base;
    if (r.base == GL_STENCIL_INDEX) return void(type = GL_UNSIGNED_BYTE);
    if (r.depth()) {
        const bool f = ds_depth_bits(r.fmt) == 32;
        type = r.stencil() ? (f ? GL_FLOAT_32_UNSIGNED_INT_24_8_REV : GL_UNSIGNED_INT_24_8) : f ? GL_FLOAT : GL_UNSIGNED_INT;
        return;
    }
    if (r.base == GL_INTENSITY) format = GL_LUMINANCE;
    if (fmt_is_int(r.fmt)) {
        const GLenum b = format;
        format = b == GL_RED ? GL_RED_INTEGER : b == GL_RG ? GL_RG_INTEGER : b == GL_RGB ? GL_RGB_INTEGER : b == GL_ALPHA ? GL_ALPHA_INTEGER
               : b == GL_LUMINANCE ? GL_LUMINANCE_INTEGER_EXT : b == GL_LUMINANCE_ALPHA ? GL_LUMINANCE_ALPHA_INTEGER_EXT : GL_RGBA_INTEGER;
    }
    switch (r.fmt) {
    case F::kR10G10B10A2Unorm: format = GL_RGBA, type = GL_UNSIGNED_INT_2_10_10_10_REV; return;
    case F::kR10G10B10A2Uint: type = GL_UNSIGNED_INT_2_10_10_10_REV; return;
    case F::kR11G11B10Float: type = GL_UNSIGNED_INT_10F_11F_11F_REV; return;
    case F::kR9G9B9E5Float: type = GL_UNSIGNED_INT_5_9_9_9_REV; return;
    default: break;
    }
    GLint bits[4];
    color_fmt_bits(r.fmt, bits);
    const bool sgn = fmt_is_sint(r.fmt) || fmt_is_snorm(r.fmt) || gpu::bc::is_signed(r.comp);
    const GLenum u = bits[0] == 8 ? GL_UNSIGNED_BYTE : bits[0] == 16 ? GL_UNSIGNED_SHORT : GL_UNSIGNED_INT;
    type = fmt_is_float(r.fmt) ? (bits[0] == 16 ? GL_HALF_FLOAT : GL_FLOAT) : sgn ? u - 1u : u;
}

GLenum pixel_param(const Res& r, bool type) {
    GLenum f, t;
    pixel_format(r, f, t);
    return type ? t : f;
}

GLenum preferred(const Res& r) {
    if (!r.ok) return GL_NONE;
    switch (r.ifmt) {
    case GL_RGBA: return GL_RGBA8;
    case GL_RGB: return GL_RGB8;
    case GL_RG: return GL_RG8;
    case GL_RED: return GL_R8;
    case GL_DEPTH_COMPONENT: return GL_DEPTH_COMPONENT24;
    case GL_DEPTH_STENCIL: return GL_DEPTH24_STENCIL8;
    default: return r.ifmt;
    }
}

// Component size or type of the resource, as glGetTexLevelParameter reports it
int64_t component(const Res& r, GLenum pname) {
    if (!r.ok) return 0;
    if (pname == GL_INTERNALFORMAT_STENCIL_TYPE) return r.stencil() ? GL_UNSIGNED_INT : GL_NONE;
    if (pname == GL_INTERNALFORMAT_STENCIL_SIZE) return r.stencil() ? 8 : 0;
    GLenum p;
    switch (pname) {
    case GL_INTERNALFORMAT_SHARED_SIZE: p = GL_TEXTURE_SHARED_SIZE; break;
    case GL_INTERNALFORMAT_RED_SIZE: p = GL_TEXTURE_RED_SIZE; break;
    case GL_INTERNALFORMAT_GREEN_SIZE: p = GL_TEXTURE_GREEN_SIZE; break;
    case GL_INTERNALFORMAT_BLUE_SIZE: p = GL_TEXTURE_BLUE_SIZE; break;
    case GL_INTERNALFORMAT_ALPHA_SIZE: p = GL_TEXTURE_ALPHA_SIZE; break;
    case GL_INTERNALFORMAT_DEPTH_SIZE: p = GL_TEXTURE_DEPTH_SIZE; break;
    case GL_INTERNALFORMAT_RED_TYPE: p = GL_TEXTURE_RED_TYPE; break;
    case GL_INTERNALFORMAT_GREEN_TYPE: p = GL_TEXTURE_GREEN_TYPE; break;
    case GL_INTERNALFORMAT_BLUE_TYPE: p = GL_TEXTURE_BLUE_TYPE; break;
    case GL_INTERNALFORMAT_ALPHA_TYPE: p = GL_TEXTURE_ALPHA_TYPE; break;
    default: p = GL_TEXTURE_DEPTH_TYPE; break;
    }
    GLint v = 0;
    if (r.buffer()) {
        GlTexture t{};
        t.ifmt = r.ifmt;
        tex_buffer_level(t, p, &v);
    } else {
        tex_format_param(r.base, r.ifmt, gpu::bc::is_signed(r.comp), p, &v);
    }
    return v;
}

bool gathers(const Res& r) {
    return gather_ok() && (r.k == kTgt2D || r.k == kTgt2DArray || r.k == kTgtCube || r.k == kTgtCubeArray || r.k == kTgtRect);
}

using F = abi::PipeFmt;

// Classes of the image formats (GL 4.3 table 8.27): component count and size, two packed formats have their own
GLenum image_class(abi::PipeFmt f) {
    const gpu::pipe::FmtInfo& i = gpu::pipe::fmt_info(f);
    if (f == F::kR11G11B10Float) return GL_IMAGE_CLASS_11_11_10;
    if (f == F::kR10G10B10A2Unorm || f == F::kR10G10B10A2Uint) return GL_IMAGE_CLASS_10_10_10_2;
    const uint32_t n = i.comps == 4 ? 0u : i.comps == 2 ? 1u : 2u, size = i.bytes / i.comps;
    return GL_IMAGE_CLASS_4_X_32 + (size == 4u ? 0u : size == 2u ? 3u : 6u) + n;
}

// Value of a parameter with a single one; false for names that are not parameters
bool query(const Res& r, GLenum pname, int64_t& v) {
    const GlContext& g = ctx();
    const bool mips = r.image() && r.k != kTgtRect;
    const bool img = images_ok() && !r.rbo() && !tgt_ms(r.k) && gpu::shader::glsl::image_format(r.ifmt);
    auto full = [&](bool on) { return v = r.ok && on ? GL_FULL_SUPPORT : GL_NONE, true; };
    auto is = [&](bool on) { return v = r.ok && on ? GL_TRUE : GL_FALSE, true; };
    auto num = [&](bool on, int64_t n) { return v = r.ok && on ? n : 0, true; };
    switch (pname) {
    case GL_NUM_SAMPLE_COUNTS: {
        int64_t s[32];
        return v = sample_counts(r, s), true;
    }
    case GL_INTERNALFORMAT_SUPPORTED: return is(true);
    case GL_INTERNALFORMAT_PREFERRED: return v = preferred(r), true;
    case GL_INTERNALFORMAT_RED_SIZE: case GL_INTERNALFORMAT_GREEN_SIZE: case GL_INTERNALFORMAT_BLUE_SIZE:
    case GL_INTERNALFORMAT_ALPHA_SIZE: case GL_INTERNALFORMAT_DEPTH_SIZE: case GL_INTERNALFORMAT_STENCIL_SIZE:
    case GL_INTERNALFORMAT_SHARED_SIZE: case GL_INTERNALFORMAT_RED_TYPE: case GL_INTERNALFORMAT_GREEN_TYPE:
    case GL_INTERNALFORMAT_BLUE_TYPE: case GL_INTERNALFORMAT_ALPHA_TYPE: case GL_INTERNALFORMAT_DEPTH_TYPE:
    case GL_INTERNALFORMAT_STENCIL_TYPE:
        return v = component(r, pname), true;
    case GL_MAX_WIDTH: case GL_MAX_HEIGHT: case GL_MAX_DEPTH: case GL_MAX_LAYERS: return v = max_dim(r, pname), true;
    case GL_MAX_COMBINED_DIMENSIONS: return v = combined_dims(r), true;
    case GL_COLOR_COMPONENTS: return is(r.color());
    case GL_DEPTH_COMPONENTS: return is(r.depth());
    case GL_STENCIL_COMPONENTS: return is(r.stencil());
    case GL_COLOR_RENDERABLE: return is(r.renderable() && r.color());
    case GL_DEPTH_RENDERABLE: return is(r.renderable() && r.depth());
    case GL_STENCIL_RENDERABLE: return is(r.renderable() && r.stencil());
    case GL_FRAMEBUFFER_RENDERABLE: return full(r.renderable());
    case GL_FRAMEBUFFER_RENDERABLE_LAYERED:
        return full(r.renderable() && gs_ok() && (r.k == kTgt3D || r.k == kTgtCube || r.k == kTgt1DArray || (!r.rbo() && tgt_depth_layers(r.k))));
    case GL_FRAMEBUFFER_BLEND:
        return full(r.renderable() && r.color() && !r.ints() && fmt_can(r.drawn, abi::kFmtCapBlend));
    case GL_READ_PIXELS: return full(r.renderable());
    case GL_READ_PIXELS_FORMAT: return num(r.renderable(), pixel_param(r, false));
    case GL_READ_PIXELS_TYPE: return num(r.renderable(), pixel_param(r, true));
    case GL_TEXTURE_IMAGE_FORMAT: case GL_GET_TEXTURE_IMAGE_FORMAT: return num(r.image(), pixel_param(r, false));
    case GL_TEXTURE_IMAGE_TYPE: case GL_GET_TEXTURE_IMAGE_TYPE: return num(r.image(), pixel_param(r, true));
    case GL_MIPMAP: return is(mips);
    case GL_MANUAL_GENERATE_MIPMAP: return full(mips && !r.ints() && !r.stencil());
    case GL_AUTO_GENERATE_MIPMAP: return full(mips && !r.ints() && !r.stencil() && !g.core);
    case GL_COLOR_ENCODING: return num(r.color(), r.srgb() ? GL_SRGB : GL_LINEAR);
    case GL_SRGB_READ: return full(r.srgb() && !r.rbo());
    case GL_SRGB_WRITE: return full(r.srgb() && r.renderable());
    case GL_SRGB_DECODE_ARB: return full(r.srgb() && !r.rbo() && !tgt_ms(r.k));
    case GL_FILTER: return full(r.image() && r.base != GL_STENCIL_INDEX && fmt_can(r.store, abi::kFmtCapFilter));
    case GL_VERTEX_TEXTURE: return full(!r.rbo() && (g.pipe_caps.features & abi::kPipeFeatVsTexture) && g.pipe_caps.max_vs_units);
    case GL_GEOMETRY_TEXTURE: return full(!r.rbo() && gs_ok());
    case GL_TESS_CONTROL_TEXTURE: case GL_TESS_EVALUATION_TEXTURE: return full(!r.rbo() && tess_ok() && g.pipe_caps.max_vs_units);
    case GL_FRAGMENT_TEXTURE: return full(!r.rbo());
    case GL_TEXTURE_SHADOW: return full(r.image() && r.depth());
    case GL_TEXTURE_GATHER: return full(gathers(r));
    case GL_TEXTURE_GATHER_SHADOW: return full(gathers(r) && r.depth() && glsl_max_version() >= 400u);
    case GL_COMPUTE_TEXTURE: return full(!r.rbo() && compute_ok());
    case GL_SHADER_IMAGE_LOAD: case GL_SHADER_IMAGE_STORE: return full(img);
    case GL_SHADER_IMAGE_ATOMIC: return full(img && (r.ifmt == GL_R32I || r.ifmt == GL_R32UI));
    case GL_IMAGE_TEXEL_SIZE: return num(img, img ? gpu::pipe::fmt_info(image_unit_fmt(r.ifmt)).bytes * 8u : 0u);
    case GL_IMAGE_COMPATIBILITY_CLASS: return num(img, img ? image_class(image_unit_fmt(r.ifmt)) : 0u);
    case GL_IMAGE_PIXEL_FORMAT: return num(img, pixel_param(r, false));
    case GL_IMAGE_PIXEL_TYPE: return num(img, pixel_param(r, true));
    case GL_IMAGE_FORMAT_COMPATIBILITY_TYPE: return num(images_ok() && !r.rbo(), GL_IMAGE_FORMAT_COMPATIBILITY_BY_SIZE);
    // Without defined feedback loops
    case GL_SIMULTANEOUS_TEXTURE_AND_DEPTH_TEST:
    case GL_SIMULTANEOUS_TEXTURE_AND_STENCIL_TEST: case GL_SIMULTANEOUS_TEXTURE_AND_DEPTH_WRITE:
    case GL_SIMULTANEOUS_TEXTURE_AND_STENCIL_WRITE:
        return v = GL_NONE, true;
    case GL_TEXTURE_COMPRESSED: return is(r.comp != abi::PipeFmt::kNone);
    case GL_TEXTURE_COMPRESSED_BLOCK_WIDTH: case GL_TEXTURE_COMPRESSED_BLOCK_HEIGHT: return num(r.comp != abi::PipeFmt::kNone, 4);
    case GL_TEXTURE_COMPRESSED_BLOCK_SIZE: return num(r.comp != abi::PipeFmt::kNone, gpu::bc::block_bytes(r.comp));
    case GL_CLEAR_TEXTURE: return full(raw_images_ok() && !r.rbo() && !r.buffer() && r.comp == abi::PipeFmt::kNone && !generic_compressed(r.ifmt));
    case GL_CLEAR_BUFFER: return full(r.buffer());
    case GL_TEXTURE_VIEW: return full(view_ok() && !r.rbo() && !r.buffer());
    case GL_VIEW_COMPATIBILITY_CLASS: return num(view_ok() && !r.rbo() && !r.buffer(), view_class(r.ifmt));
    default: return false;
    }
}

template <typename T> void query_ifmt(GLenum target, GLenum ifmt, GLenum pname, GLsizei count, T* params) {
    if (begin_reject()) return;
    const uint32_t k = target == GL_RENDERBUFFER ? uint32_t{kTgtCount} : tex_tgt(target);
    if (target != GL_RENDERBUFFER && (k == kTgtCount || cube_face(target) < kCubeFaces)) return set_err(GL_INVALID_ENUM);
    const Res r = resource(target, k, ifmt);
    int64_t v[32];
    uint32_t n = 1;
    if (pname == GL_SAMPLES) n = sample_counts(r, v);
    else if (!query(r, pname, v[0])) return set_err(GL_INVALID_ENUM);
    if (count < 0) return set_err(GL_INVALID_VALUE);
    // Values beyond the range of the type saturate
    constexpr int64_t kMax = sizeof(T) == 8u ? INT64_MAX : INT32_MAX;
    for (uint32_t i = 0; params && i < n && i < static_cast<uint32_t>(count); ++i) params[i] = static_cast<T>(v[i] < kMax ? v[i] : kMax);
}

} // namespace

extern "C" {

void glGetInternalformativ(GLenum target, GLenum internalformat, GLenum pname, GLsizei count, GLint* params) {
    query_ifmt(target, internalformat, pname, count, params);
}

void glGetInternalformati64v(GLenum target, GLenum internalformat, GLenum pname, GLsizei count, GLint64* params) {
    query_ifmt(target, internalformat, pname, count, params);
}

} // extern "C"
