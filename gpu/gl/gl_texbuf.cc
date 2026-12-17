// Buffer textures (GL 3.1 section 3.8.4, GL_ARB_texture_buffer_object, GL_ARB_texture_buffer_range)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "gl/gl_int.h"
#include "core/pipe.h"

namespace glint {

namespace {

using F = abi::PipeFmt;
enum Comps : uint8_t { kColor, kAlpha, kLum, kLumAlpha, kIntensity };

struct TexelFmt {
    GLenum ifmt;
    F      fmt;
    Comps  comps;
};
constexpr TexelFmt kFmts[] = {
    {GL_R8, F::kR8Unorm, kColor}, {GL_R16, F::kR16Unorm, kColor}, {GL_R16F, F::kR16Float, kColor}, {GL_R32F, F::kR32Float, kColor},
    {GL_R8I, F::kR8Sint, kColor}, {GL_R16I, F::kR16Sint, kColor}, {GL_R32I, F::kR32Sint, kColor},
    {GL_R8UI, F::kR8Uint, kColor}, {GL_R16UI, F::kR16Uint, kColor}, {GL_R32UI, F::kR32Uint, kColor},
    {GL_RG8, F::kR8G8Unorm, kColor}, {GL_RG16, F::kR16G16Unorm, kColor}, {GL_RG16F, F::kR16G16Float, kColor},
    {GL_RG32F, F::kR32G32Float, kColor}, {GL_RG8I, F::kR8G8Sint, kColor}, {GL_RG16I, F::kR16G16Sint, kColor},
    {GL_RG32I, F::kR32G32Sint, kColor}, {GL_RG8UI, F::kR8G8Uint, kColor}, {GL_RG16UI, F::kR16G16Uint, kColor},
    {GL_RG32UI, F::kR32G32Uint, kColor},
    {GL_RGBA8, F::kR8G8B8A8Unorm, kColor}, {GL_RGBA16, F::kR16G16B16A16Unorm, kColor},
    {GL_RGBA16F, F::kR16G16B16A16Float, kColor}, {GL_RGBA32F, F::kR32G32B32A32Float, kColor},
    {GL_RGBA8I, F::kR8G8B8A8Sint, kColor}, {GL_RGBA16I, F::kR16G16B16A16Sint, kColor}, {GL_RGBA32I, F::kR32G32B32A32Sint, kColor},
    {GL_RGBA8UI, F::kR8G8B8A8Uint, kColor}, {GL_RGBA16UI, F::kR16G16B16A16Uint, kColor},
    {GL_RGBA32UI, F::kR32G32B32A32Uint, kColor},
    // GL_ARB_texture_buffer_object_rgb32
    {GL_RGB32F, F::kR32G32B32Float, kColor}, {GL_RGB32I, F::kR32G32B32Sint, kColor}, {GL_RGB32UI, F::kR32G32B32Uint, kColor},
    // Formats of the extension, not in core profiles
    {GL_ALPHA8, F::kR8Unorm, kAlpha}, {GL_ALPHA16, F::kR16Unorm, kAlpha}, {GL_ALPHA16F_ARB, F::kR16Float, kAlpha},
    {GL_ALPHA32F_ARB, F::kR32Float, kAlpha}, {GL_ALPHA8I_EXT, F::kR8Sint, kAlpha}, {GL_ALPHA16I_EXT, F::kR16Sint, kAlpha},
    {GL_ALPHA32I_EXT, F::kR32Sint, kAlpha}, {GL_ALPHA8UI_EXT, F::kR8Uint, kAlpha}, {GL_ALPHA16UI_EXT, F::kR16Uint, kAlpha},
    {GL_ALPHA32UI_EXT, F::kR32Uint, kAlpha},
    {GL_LUMINANCE8, F::kR8Unorm, kLum}, {GL_LUMINANCE16, F::kR16Unorm, kLum}, {GL_LUMINANCE16F_ARB, F::kR16Float, kLum},
    {GL_LUMINANCE32F_ARB, F::kR32Float, kLum}, {GL_LUMINANCE8I_EXT, F::kR8Sint, kLum}, {GL_LUMINANCE16I_EXT, F::kR16Sint, kLum},
    {GL_LUMINANCE32I_EXT, F::kR32Sint, kLum}, {GL_LUMINANCE8UI_EXT, F::kR8Uint, kLum}, {GL_LUMINANCE16UI_EXT, F::kR16Uint, kLum},
    {GL_LUMINANCE32UI_EXT, F::kR32Uint, kLum},
    {GL_LUMINANCE8_ALPHA8, F::kR8G8Unorm, kLumAlpha}, {GL_LUMINANCE16_ALPHA16, F::kR16G16Unorm, kLumAlpha},
    {GL_LUMINANCE_ALPHA16F_ARB, F::kR16G16Float, kLumAlpha}, {GL_LUMINANCE_ALPHA32F_ARB, F::kR32G32Float, kLumAlpha},
    {GL_LUMINANCE_ALPHA8I_EXT, F::kR8G8Sint, kLumAlpha}, {GL_LUMINANCE_ALPHA16I_EXT, F::kR16G16Sint, kLumAlpha},
    {GL_LUMINANCE_ALPHA32I_EXT, F::kR32G32Sint, kLumAlpha}, {GL_LUMINANCE_ALPHA8UI_EXT, F::kR8G8Uint, kLumAlpha},
    {GL_LUMINANCE_ALPHA16UI_EXT, F::kR16G16Uint, kLumAlpha}, {GL_LUMINANCE_ALPHA32UI_EXT, F::kR32G32Uint, kLumAlpha},
    {GL_INTENSITY8, F::kR8Unorm, kIntensity}, {GL_INTENSITY16, F::kR16Unorm, kIntensity}, {GL_INTENSITY16F_ARB, F::kR16Float, kIntensity},
    {GL_INTENSITY32F_ARB, F::kR32Float, kIntensity}, {GL_INTENSITY8I_EXT, F::kR8Sint, kIntensity},
    {GL_INTENSITY16I_EXT, F::kR16Sint, kIntensity}, {GL_INTENSITY32I_EXT, F::kR32Sint, kIntensity},
    {GL_INTENSITY8UI_EXT, F::kR8Uint, kIntensity}, {GL_INTENSITY16UI_EXT, F::kR16Uint, kIntensity},
    {GL_INTENSITY32UI_EXT, F::kR32Uint, kIntensity},
};

// clear: also the three component texels of pipes that do not read them, for clears of buffers
const TexelFmt* texel_fmt(GLenum ifmt, bool clear = false) {
    for (const TexelFmt& f : kFmts)
        if (f.ifmt == ifmt) return clear || gpu::pipe::fmt_info(f.fmt).comps != 3u || tex_buffer_rgb_ok() ? &f : nullptr;
    return nullptr;
}

// Missing components read 0, a missing alpha 1
uint32_t texel_swizzle(const TexelFmt& f) {
    constexpr uint8_t R = abi::kPipeSwzR, Z = abi::kPipeSwz0, O = abi::kPipeSwz1;
    auto pack = [](uint32_t r, uint32_t g, uint32_t b, uint32_t a) { return r | g << 8 | b << 16 | a << 24; };
    switch (f.comps) {
    case kAlpha: return pack(Z, Z, Z, R);
    case kLum: return pack(R, R, R, O);
    case kLumAlpha: return pack(R, R, R, abi::kPipeSwzG);
    case kIntensity: return pack(R, R, R, R);
    default: return pack(R, abi::kPipeSwzG, abi::kPipeSwzB, abi::kPipeSwzA);
    }
}

void tex_buffer(GLenum target, GLenum ifmt, GLuint buffer, GLintptr offset, GLsizeiptr size) {
    GlContext& g = ctx();
    if (begin_reject()) return;
    const TexelFmt* f = texel_fmt(ifmt);
    if (target != GL_TEXTURE_BUFFER || !tex_buffer_ok() || !f || (f->comps != kColor && g.core)) return set_err(GL_INVALID_ENUM);
    GlBuffer* b = buffer ? find_buf(g, buffer) : nullptr;
    if (buffer && (!b || !b->allocated || !b->bound || b->deleted)) return set_err(GL_INVALID_OPERATION);
    if (b && size && (offset < 0 || size < 0 || static_cast<size_t>(offset) > b->size ||
                      static_cast<size_t>(size) > b->size - static_cast<size_t>(offset) || offset % kTexBufferAlign))
        return set_err(GL_INVALID_VALUE);
    GlTexture* t = ensure_tex(g, g.tex_units[g.active_tex_unit].bound[kTgtBuffer]);
    if (!t) return set_err(GL_OUT_OF_MEMORY);
    flush_tris();
    state_changed(kSgTex);
    const uint32_t old = t->buffer;
    t->buffer = buffer, t->buf_off = b ? static_cast<size_t>(offset) : 0u, t->buf_size = b ? static_cast<size_t>(size) : 0u;
    t->ifmt = ifmt;
    if (b) b->texels = true;
    if (old && old != buffer) sweep_buffers();
}

} // namespace

bool tex_buffer_ok() {
    const GlContext& g = ctx();
    return g.glsl && (g.pipe_caps.features & abi::kPipeFeatInteger) && g.pipe_caps.max_texel_buffer >= 65536u;
}

bool tex_buffer_rgb_ok() {
    const auto can = [](F f) { return glsl_fmt_caps(f, 0u) & abi::kFmtCapTexBuffer; };
    return tex_buffer_ok() && can(F::kR32G32B32Float) && can(F::kR32G32B32Uint) && can(F::kR32G32B32Sint);
}

abi::PipeFmt tex_buffer_fmt(GLenum ifmt) {
    const TexelFmt* f = texel_fmt(ifmt);
    return f && (f->comps == kColor || !ctx().core) ? f->fmt : F::kNone;
}

bool buffer_in_texture(uint32_t id) {
    GlContext& g = ctx();
    if (g.def_tex[kTgtBuffer].buffer == id) return true;
    for (size_t i = 0; i < g.textures.count; ++i)
        if (g.textures[i].allocated && g.textures[i].buffer == id) return true;
    return false;
}

// Deleting a buffer detaches it from the textures bound in this context (GL 3.1 appendix D.1.2)
void tex_buffer_deleted(uint32_t id) {
    GlContext& g = ctx();
    if (g.bound_tex_buf == id) g.bound_tex_buf = 0u;
    for (const GlTexUnit& u : g.tex_units)
        if (GlTexture* t = find_tex(g, u.bound[kTgtBuffer]); t && t->buffer == id) {
            t->buffer = 0u, t->buf_off = t->buf_size = 0u;
            state_changed(kSgTex);
        }
}

uint32_t clear_texel(GLenum ifmt, GLenum format, GLenum type, const void* data, uint8_t out[16]) {
    const TexelFmt* f = texel_fmt(ifmt, true);
    if (!f || (f->comps != kColor && ctx().core)) return set_err(GL_INVALID_ENUM), 0u;
    if (format == GL_COLOR_INDEX || depth_base(format) || px_error(format, type)) return set_err(GL_INVALID_VALUE), 0u;
    const gpu::pipe::FmtInfo& fi = gpu::pipe::fmt_info(f->fmt);
    const bool sint = fi.kind == gpu::pipe::kSint, ints = sint || fi.kind == gpu::pipe::kUint;
    if (ints != int_pixels(format)) return set_err(GL_INVALID_OPERATION), 0u;
    __builtin_memset(out, 0, 16u);
    if (!data) return fi.bytes;
    // Stored components from red, green, blue and alpha
    const uint32_t from[4] = {f->comps == kAlpha ? 3u : 0u, f->comps == kLumAlpha ? 3u : 1u, 2u, 3u};
    const uint32_t size = fi.bytes / fi.comps;
    constexpr GLenum kOrder[5] = {GL_NONE, GL_RED, GL_RG, GL_RGB, GL_RGBA}, kInts[5] = {GL_NONE, GL_RED_INTEGER, GL_RG_INTEGER, GL_RGB_INTEGER, GL_RGBA_INTEGER};
    const PlainTransfer plain;
    with_packed_transfer([&] {
        if (ints) {
            const F wide = sint ? F::kR32G32B32A32Sint : F::kR32G32B32A32Uint;
            uint32_t w[4];
            int64_t v[4], s[4];
            px_texels_int(format, type, static_cast<const uint8_t*>(data), 1u, GL_RGBA, wide, w);
            int_load(wide, w, v);
            for (uint32_t i = 0; i < 4u; ++i) s[i] = v[from[i]];
            const GLenum t = size == 1u ? GL_UNSIGNED_BYTE : size == 2u ? GL_UNSIGNED_SHORT : GL_UNSIGNED_INT;
            px_pack_int(kInts[fi.comps], sint ? t - 1u : t, s, out);
        } else {
            float v[4], s[4];
            px_unpack(format, type, data, v);
            for (uint32_t i = 0; i < 4u; ++i) s[i] = v[from[i]];
            const bool fl = fi.kind == gpu::pipe::kFloat;
            const GLenum t = size == 4u ? GL_FLOAT : fl ? GL_HALF_FLOAT : size == 2u ? GL_UNSIGNED_SHORT : GL_UNSIGNED_BYTE;
            px_pack(kOrder[fi.comps], t, s, out, true, !fl);
        }
    });
    return fi.bytes;
}

// The texels a buffer texture reads; false when there are none
bool tex_buffer_view(const GlTexture& t, TexBufferView& v) {
    const GlBuffer* b = t.buffer ? find_buf(ctx(), t.buffer) : nullptr;
    const TexelFmt* f = texel_fmt(t.ifmt);
    if (!b || !f || b->size <= t.buf_off) return false;
    const size_t rest = b->size - t.buf_off, n = (t.buf_size && t.buf_size < rest ? t.buf_size : rest) / gpu::pipe::fmt_info(f->fmt).bytes;
    const uint32_t lim = ctx().pipe_caps.max_texel_buffer;
    v.fmt = f->fmt, v.swizzle = texel_swizzle(*f), v.offset = static_cast<uint32_t>(t.buf_off);
    v.elements = n < lim ? static_cast<uint32_t>(n) : lim;
    return v.elements != 0u;
}

bool tex_buffer_level(const GlTexture& t, GLenum pname, GLint* v) {
    TexBufferView w;
    const bool has = tex_buffer_view(t, w);
    const TexelFmt* f = texel_fmt(t.ifmt);
    const gpu::pipe::FmtInfo* fi = f ? &gpu::pipe::fmt_info(f->fmt) : nullptr;
    const uint32_t i = pname == GL_TEXTURE_RED_SIZE || pname == GL_TEXTURE_RED_TYPE ? 0u
                     : pname == GL_TEXTURE_GREEN_SIZE || pname == GL_TEXTURE_GREEN_TYPE ? 1u
                     : pname == GL_TEXTURE_BLUE_SIZE || pname == GL_TEXTURE_BLUE_TYPE ? 2u : 3u;
    const uint32_t comps = fi ? fi->comps : 0u, bits = comps ? fi->bytes * 8u / comps : 0u;
    const bool color = f && f->comps == kColor, lum = f && (f->comps == kLum || f->comps == kLumAlpha);
    const bool here = f && (color ? i < comps : i == 3u && (f->comps == kAlpha || f->comps == kLumAlpha));
    const GLint type = !f ? GL_NONE
                     : fi->kind == gpu::pipe::kFloat ? GL_FLOAT : fi->kind == gpu::pipe::kSint ? GL_INT
                     : fi->kind == gpu::pipe::kUint ? GL_UNSIGNED_INT : GL_UNSIGNED_NORMALIZED;
    switch (pname) {
    case GL_TEXTURE_WIDTH: *v = has ? static_cast<GLint>(w.elements) : 0; return true;
    case GL_TEXTURE_HEIGHT: case GL_TEXTURE_DEPTH: *v = has ? 1 : 0; return true;
    case GL_TEXTURE_INTERNAL_FORMAT: *v = static_cast<GLint>(f ? t.ifmt : GL_R8); return true;
    case GL_TEXTURE_BUFFER_DATA_STORE_BINDING: *v = static_cast<GLint>(t.buffer); return true;
    case GL_TEXTURE_BUFFER_OFFSET: *v = static_cast<GLint>(t.buf_off); return true;
    case GL_TEXTURE_BUFFER_SIZE: {
        const GlBuffer* b = t.buffer ? find_buf(ctx(), t.buffer) : nullptr;
        *v = static_cast<GLint>(t.buf_size ? t.buf_size : b ? b->size : 0u);
        return true;
    }
    case GL_TEXTURE_RED_SIZE: case GL_TEXTURE_GREEN_SIZE: case GL_TEXTURE_BLUE_SIZE: case GL_TEXTURE_ALPHA_SIZE:
        *v = here ? static_cast<GLint>(bits) : 0;
        return true;
    case GL_TEXTURE_RED_TYPE: case GL_TEXTURE_GREEN_TYPE: case GL_TEXTURE_BLUE_TYPE: case GL_TEXTURE_ALPHA_TYPE:
        *v = here ? type : GL_NONE;
        return true;
    case GL_TEXTURE_LUMINANCE_SIZE: *v = lum ? static_cast<GLint>(bits) : 0; return true;
    case GL_TEXTURE_LUMINANCE_TYPE: *v = lum ? type : GL_NONE; return true;
    case GL_TEXTURE_INTENSITY_SIZE: *v = f && f->comps == kIntensity ? static_cast<GLint>(bits) : 0; return true;
    case GL_TEXTURE_INTENSITY_TYPE: *v = f && f->comps == kIntensity ? type : GL_NONE; return true;
    case GL_TEXTURE_BORDER: case GL_TEXTURE_SAMPLES: case GL_TEXTURE_COMPRESSED: case GL_TEXTURE_SHARED_SIZE: case GL_TEXTURE_DEPTH_SIZE:
    case GL_TEXTURE_DEPTH_TYPE: case GL_TEXTURE_STENCIL_SIZE: *v = 0; return true;
    case GL_TEXTURE_FIXED_SAMPLE_LOCATIONS: *v = GL_TRUE; return true;
    default: return false;
    }
}

} // namespace glint

using namespace glint;

extern "C" {

void glTexBuffer(GLenum target, GLenum internalformat, GLuint buffer) { tex_buffer(target, internalformat, buffer, 0, 0); }

void glTexBufferRange(GLenum target, GLenum internalformat, GLuint buffer, GLintptr offset, GLsizeiptr size) {
    if (target == GL_TEXTURE_BUFFER && buffer && size <= 0) return set_err(GL_INVALID_VALUE);
    tex_buffer(target, internalformat, buffer, offset, size);
}

void glPrimitiveRestartIndex(GLuint index) {
    if (begin_reject()) return;
    if (!restart_ok()) return set_err(GL_INVALID_OPERATION);
    ctx().restart_index = index;
}
void glPrimitiveRestartIndexNV(GLuint index) { glPrimitiveRestartIndex(index); }

// Ends the primitive and begins another of the same mode
void glPrimitiveRestartNV() {
    if (dl_compile_attr([] { glPrimitiveRestartNV(); })) return;
    GlContext& g = ctx();
    if (!g.in_begin) return set_err(GL_INVALID_OPERATION);
    const uint32_t rec = g.rec_list_id; // a list being compiled already has the restart
    const GLenum mode = g.begin_mode;
    g.rec_list_id = 0u;
    glEnd(), glBegin(mode);
    g.rec_list_id = rec;
}

} // extern "C"
