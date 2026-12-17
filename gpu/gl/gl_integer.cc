// Integer colour images (GL_EXT_texture_integer): formats, pixel transfer without conversion, integer texture
// parameters, clears of single buffers (GL 3.0 section 4.2.3) and integer vertex attributes (section 2.7)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "gl/gl_int.h"

namespace glint {

namespace {

struct IntFormat {
    GLenum   base;
    uint32_t bits;
    bool     sgn;
};

// The enums run through the base formats, then the sizes from 32 bits down, unsigned before signed; the red and
// red-green ones of GL_ARB_texture_rg through signedness, then the sizes
bool int_format(GLenum f, IntFormat& o) {
    constexpr GLenum kBases[] = {GL_RGBA, GL_RGB, GL_ALPHA, GL_INTENSITY, GL_LUMINANCE, GL_LUMINANCE_ALPHA};
    if (f >= GL_RGBA32UI && f <= GL_LUMINANCE_ALPHA8I_EXT) {
        const uint32_t i = f - GL_RGBA32UI;
        return o = {kBases[i % 6u], 32u >> i / 6u % 3u, i >= 18u}, true;
    }
    if (f >= GL_R8I && f <= GL_RG32UI) {
        const uint32_t i = f - GL_R8I;
        return o = {i < 6u ? GL_RED : GL_RG, 8u << i % 6u / 2u, !(i & 1u)}, true;
    }
    if (f == GL_RGB10_A2UI && rgb10_a2ui_ok()) return o = {GL_RGBA, 10u, false}, true;
    return false;
}

// Value range of components: n bits signed or unsigned
int64_t clamp_bits(int64_t v, uint32_t n, bool sgn) {
    const int64_t hi = (int64_t{1} << (sgn ? n - 1u : n)) - 1, lo = sgn ? -hi - 1 : 0;
    return v < lo ? lo : v > hi ? hi : v;
}

// Size and place of component i in a texel
struct CompBits {
    uint32_t bits, at;
};
CompBits comp_bits(abi::PipeFmt f, uint32_t i) {
    if (f == abi::PipeFmt::kR10G10B10A2Uint) return {i < 3u ? 10u : 2u, i * 10u};
    const uint32_t n = fmt_words(f) * 8u;
    return {n, i * n};
}

bool type_signed(GLenum type) { return type == GL_BYTE || type == GL_SHORT || type == GL_INT; }

// Component i of a client pixel, elements of n bytes
int64_t load_elem(GLenum type, uint32_t n, const uint8_t* p, uint32_t i, bool swap) {
    uint32_t v = 0;
    if (n == 1u) {
        v = p[i];
    } else if (n == 2u) {
        uint16_t h;
        __builtin_memcpy(&h, p + size_t{i} * 2u, 2), v = swap ? __builtin_bswap16(h) : h;
    } else {
        __builtin_memcpy(&v, p + size_t{i} * 4u, 4), v = swap ? __builtin_bswap32(v) : v;
    }
    return type == GL_BYTE ? static_cast<int8_t>(v) : type == GL_SHORT ? static_cast<int16_t>(v)
         : type == GL_INT ? static_cast<int32_t>(v) : int64_t{v};
}

void store_elem(uint32_t n, uint8_t* p, uint32_t i, uint32_t v, bool swap) {
    if (n == 1u) {
        p[i] = static_cast<uint8_t>(v);
    } else if (n == 2u) {
        const uint16_t h = swap ? __builtin_bswap16(static_cast<uint16_t>(v)) : static_cast<uint16_t>(v);
        __builtin_memcpy(p + size_t{i} * 2u, &h, 2);
    } else {
        v = swap ? __builtin_bswap32(v) : v;
        __builtin_memcpy(p + size_t{i} * 4u, &v, 4);
    }
}

// Elements of a client pixel by colour component, kNoElem for components the format lacks
constexpr uint8_t kNoElem = 4;
struct Elems {
    uint32_t n;
    uint8_t  at[4];
};
Elems elems(GLenum format) {
    constexpr uint8_t x = kNoElem;
    switch (plain_format(format)) {
    case GL_RED: return {1, {0, x, x, x}};
    case GL_GREEN: return {1, {x, 0, x, x}};
    case GL_BLUE: return {1, {x, x, 0, x}};
    case GL_ALPHA: return {1, {x, x, x, 0}};
    case GL_LUMINANCE: return {1, {0, 0, 0, x}};
    case GL_LUMINANCE_ALPHA: return {2, {0, 0, 0, 1}};
    case GL_RG: return {2, {0, 1, x, x}};
    case GL_RGB: return {3, {0, 1, 2, x}};
    case GL_BGR: return {3, {2, 1, 0, x}};
    case GL_BGRA: return {4, {2, 1, 0, 3}};
    default: return {4, {0, 1, 2, 3}};
    }
}

// Components a base format lacks read as 0, alpha as 1 (GL 3.0 table 3.22)
void expand_base(GLenum base, int64_t v[4]) {
    switch (base) {
    case GL_LUMINANCE: v[1] = v[2] = v[0], v[3] = 1; break;
    case GL_LUMINANCE_ALPHA: v[1] = v[2] = v[0]; break;
    case GL_INTENSITY: v[1] = v[2] = v[3] = v[0]; break;
    case GL_RED: v[1] = v[2] = 0, v[3] = 1; break;
    case GL_RG: v[2] = 0, v[3] = 1; break;
    case GL_ALPHA: v[0] = v[1] = v[2] = 0; break;
    case GL_RGB: v[3] = 1; break;
    default: break;
    }
}

void texel_store(abi::PipeFmt f, uint32_t* p, const int64_t v[4]) {
    const bool sgn = fmt_is_sint(f);
    for (uint32_t i = 0; i < fmt_words(f); ++i) p[i] = 0u;
    for (uint32_t i = 0; i < 4u; ++i) {
        const auto [bits, at] = comp_bits(f, i);
        const uint32_t c = static_cast<uint32_t>(clamp_bits(v[i], bits, sgn));
        p[at / 32u] |= (bits == 32u ? c : c & ((1u << bits) - 1u)) << at % 32u;
    }
}

} // namespace

bool integer_ok() {
    constexpr uint32_t kNeed = abi::kPipeFeatInteger | abi::kPipeFeatFmtWide;
    return ctx().glsl && (ctx().pipe_caps.features & kNeed) == kNeed;
}

bool stencil_tex_ok() { return integer_ok() && (glsl_fmt_caps(abi::PipeFmt::kS8Uint, 0u) & abi::kFmtCapTexture); }
bool rgb10_a2ui_ok() { return integer_ok() && (glsl_fmt_caps(abi::PipeFmt::kR10G10B10A2Uint, 0u) & abi::kFmtCapRender); }

abi::PipeFmt int_fmt(GLenum ifmt) {
    using F = abi::PipeFmt;
    IntFormat f;
    if (!int_format(ifmt, f) || !integer_ok()) return F::kNone;
    if (f.bits == 10u) return F::kR10G10B10A2Uint;
    if (f.bits == 8u) return f.sgn ? F::kR8G8B8A8Sint : F::kR8G8B8A8Uint;
    if (f.bits == 16u) return f.sgn ? F::kR16G16B16A16Sint : F::kR16G16B16A16Uint;
    return f.sgn ? F::kR32G32B32A32Sint : F::kR32G32B32A32Uint;
}

GLenum int_base(GLenum ifmt) {
    IntFormat f;
    return int_format(ifmt, f) && integer_ok() ? f.base : GL_NONE;
}

GLenum plain_format(GLenum format) {
    constexpr GLenum kPlain[] = {GL_RED, GL_GREEN, GL_BLUE, GL_ALPHA, GL_RGB, GL_RGBA, GL_BGR, GL_BGRA, GL_LUMINANCE, GL_LUMINANCE_ALPHA};
    if (format == GL_RG_INTEGER) return GL_RG;
    return format >= GL_RED_INTEGER && format <= GL_LUMINANCE_ALPHA_INTEGER_EXT ? kPlain[format - GL_RED_INTEGER] : format;
}

void int_load(abi::PipeFmt f, const uint32_t* p, int64_t v[4]) {
    const bool sgn = fmt_is_sint(f);
    for (uint32_t i = 0; i < 4u; ++i) {
        const auto [bits, at] = comp_bits(f, i);
        const uint32_t c = p[at / 32u] >> at % 32u << (32u - bits);
        v[i] = sgn ? int64_t{static_cast<int32_t>(c) >> (32u - bits)} : int64_t{c >> (32u - bits)};
    }
}

void px_texels_int(GLenum format, GLenum type, const uint8_t* src, uint32_t n, GLenum base, abi::PipeFmt fmt, uint32_t* out) {
    const Elems e = elems(format);
    const uint32_t size = px_elem_bytes(type), words = fmt_words(fmt);
    const bool swap = ctx().unpack_swap;
    // Whole texels of the storage layout
    if (plain_format(format) == GL_RGBA && type <= GL_UNSIGNED_INT && base == GL_RGBA && size == words && fmt != abi::PipeFmt::kR10G10B10A2Uint && !(swap && size > 1u) &&
        type_signed(type) == fmt_is_sint(fmt) && __BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__)
        return void(__builtin_memcpy(out, src, size_t{n} * words * 4u));
    int64_t pk[4];
    const bool packed = n && px_packed_load(type, src, swap, pk);
    for (uint32_t x = 0; x < n; ++x, src += packed ? size : size_t{e.n} * size, out += words) {
        int64_t v[4];
        if (packed) {
            px_packed_load(type, src, swap, pk);
            for (uint32_t i = 0; i < 4u; ++i) v[i] = e.at[i] == kNoElem ? i == 3u : pk[e.at[i]];
            expand_base(base, v);
            texel_store(fmt, out, v);
            continue;
        }
        for (uint32_t i = 0; i < 4u; ++i) v[i] = e.at[i] == kNoElem ? i == 3u : load_elem(type, size, src, e.at[i], swap);
        expand_base(base, v);
        texel_store(fmt, out, v);
    }
}

// Components clamp to the range of the type; luminance is red (EXT_texture_integer, section 4.3.2)
void px_pack_int(GLenum format, GLenum type, const int64_t v[4], void* dst) {
    const Elems e = elems(format);
    const uint32_t size = px_elem_bytes(type);
    int64_t c[4] = {};
    for (uint32_t i = 4u; i-- > 0u;)
        if (e.at[i] != kNoElem) c[e.at[i]] = v[i];
    if (px_packed_store(type, static_cast<uint8_t*>(dst), ctx().pack_swap, c)) return;
    for (uint32_t i = 4u; i-- > 0u;) // red last, over the other components luminance stands for
        if (e.at[i] != kNoElem)
            store_elem(size, static_cast<uint8_t*>(dst), e.at[i], static_cast<uint32_t>(clamp_bits(v[i], size * 8u, type_signed(type))),
                       ctx().pack_swap);
}

void copy_transfer(abi::PipeFmt fmt, GLenum& format, GLenum& type) {
    const bool ints = fmt_is_int(fmt);
    format = ints ? GL_RGBA_INTEGER : GL_RGBA;
    type = ints ? (fmt_is_sint(fmt) ? GL_INT : GL_UNSIGNED_INT) : fmt_is_float(fmt) ? GL_FLOAT : GL_UNSIGNED_BYTE;
}

bool fmt_class_ok(abi::PipeFmt a, abi::PipeFmt b) {
    return fmt_is_int(a) == fmt_is_int(b) && fmt_is_sint(a) == fmt_is_sint(b);
}

bool sub_format_ok(const GlTexture& t, GLenum format, GLenum type) {
    if (const GLenum e = format == GL_STENCIL_INDEX ? GL_INVALID_ENUM : px_error(format, type)) return set_err(e), false;
    if (int_pixels(format) == (int_fmt(t.ifmt) != abi::PipeFmt::kNone) && depth_base(format) == depth_base(t.base_fmt)) return true;
    return set_err(GL_INVALID_OPERATION), false;
}

} // namespace glint

using namespace glint;

namespace {

void clear_color_int(const uint32_t v[4]) {
    if (begin_reject()) return;
    __builtin_memcpy(ctx().clear_int, v, 16);
}

// Border colours keep their values, other parameters are the same as with floats
template <typename T> void tex_param_int(GLenum target, GLenum pname, const T* v) {
    if (!v) return;
    const uint32_t n = pname == GL_TEXTURE_BORDER_COLOR || pname == GL_TEXTURE_SWIZZLE_RGBA ? 4u : 1u;
    GLfloat f[4] = {};
    for (uint32_t i = 0; i < n; ++i) f[i] = static_cast<GLfloat>(v[i]);
    const ErrScope err;
    glTexParameterfv(target, pname, f);
    if (pname == GL_TEXTURE_BORDER_COLOR && err.ok())
        if (GlTexture* t = param_tex(target)) __builtin_memcpy(t->border_int, v, 16);
}

template <typename T> void tex_get_int(GLenum target, GLenum pname, T* v) {
    if (begin_reject() || !v) return;
    if (pname == GL_TEXTURE_BORDER_COLOR) {
        if (const GlTexture* t = param_tex(target)) __builtin_memcpy(v, t->border_int, 16);
        return;
    }
    GLfloat f[4] = {};
    const ErrScope err;
    glGetTexParameterfv(target, pname, f);
    for (uint32_t i = 0; err.ok() && i < (pname == GL_TEXTURE_SWIZZLE_RGBA ? 4u : 1u); ++i) v[i] = static_cast<T>(f[i]);
}

uint32_t param_bytes(GLenum pname) { return pname == GL_TEXTURE_BORDER_COLOR || pname == GL_TEXTURE_SWIZZLE_RGBA ? 16u : 4u; }

// glClearBuffer* (GL 3.0 section 4.2.3): kinds of buffer the call clears, and the checks they share
bool clear_args(bool kind_ok, GLenum buffer, GLint drawbuffer) {
    if (begin_reject()) return false;
    if (!ctx().glsl || !kind_ok) return set_err(GL_INVALID_ENUM), false;
    if (drawbuffer < 0 || drawbuffer >= static_cast<GLint>(buffer == GL_COLOR ? max_draw_buffers(ctx()) : 1u))
        return set_err(GL_INVALID_VALUE), false;
    if (!fb_raster_ok()) return false;
    flush_tris();
    return true;
}

void clear_zs(GLbitfield mask, float z, GLint s) {
    GlContext& g = ctx();
    const float z0 = g.clear_depth;
    const auto s0 = g.clear_stencil;
    const bool f32 = active_zs_fmt(g) == abi::PipeFmt::kZ32FloatS8X24Uint;
    g.clear_depth = f32 ? z : z < 0.0f ? 0.0f : z > 1.0f ? 1.0f : z;
    g.clear_stencil = static_cast<decltype(g.clear_stencil)>(s);
    glsl_clear(mask, true);
    g.clear_depth = z0, g.clear_stencil = s0;
}

// Current value of a generic attribute, kept as integers
void attrib_int(GLuint index, uint32_t x, uint32_t y, uint32_t z, uint32_t w) {
    if (index >= gpu::pipe::kMaxAttribs) return set_err(GL_INVALID_VALUE);
    if (dl_compile_attr([=] { attrib_int(index, x, y, z, w); })) return;
    uint32_t* c = ctx().attr_cur[index];
    c[0] = x, c[1] = y, c[2] = z, c[3] = w;
    glsl_vertex_attrib(index);
}

void get_attrib_int(GLuint index, GLenum pname, GLint* v) {
    if (pname != GL_CURRENT_VERTEX_ATTRIB) return glGetVertexAttribiv(index, pname, v);
    if (begin_reject()) return;
    if (index >= gpu::pipe::kMaxAttribs || !v) return set_err(GL_INVALID_VALUE);
    __builtin_memcpy(v, ctx().attr_cur[index], 16);
}

} // namespace

extern "C" {

void glVertexAttribIPointer(GLuint index, GLint size, GLenum type, GLsizei stride, const GLvoid* pointer) {
    if (begin_reject() || vao_missing()) return;
    if (index >= gpu::pipe::kMaxAttribs) return set_err(GL_INVALID_VALUE);
    if (ctx().core && pointer && !ctx().bound_vbo) return set_err(GL_INVALID_OPERATION);
    if (!array_args(kArrAll & ~kArrFloats, 1, 4, false, size, type, stride, pointer)) return;
    attrib_pointer(index, size, type, false, true, stride, pointer);
}
void glGetVertexAttribIiv(GLuint index, GLenum pname, GLint* params) { get_attrib_int(index, pname, params); }
void glGetVertexAttribIuiv(GLuint index, GLenum pname, GLuint* params) { get_attrib_int(index, pname, reinterpret_cast<GLint*>(params)); }

#define U(v) static_cast<uint32_t>(v)
#define VAI(sfx, T) \
    void glVertexAttribI1##sfx(GLuint i, T x) { attrib_int(i, U(x), 0u, 0u, 1u); } \
    void glVertexAttribI2##sfx(GLuint i, T x, T y) { attrib_int(i, U(x), U(y), 0u, 1u); } \
    void glVertexAttribI3##sfx(GLuint i, T x, T y, T z) { attrib_int(i, U(x), U(y), U(z), 1u); } \
    void glVertexAttribI4##sfx(GLuint i, T x, T y, T z, T w) { attrib_int(i, U(x), U(y), U(z), U(w)); } \
    void glVertexAttribI1##sfx##v(GLuint i, const T* v) { if (v) attrib_int(i, U(v[0]), 0u, 0u, 1u); } \
    void glVertexAttribI2##sfx##v(GLuint i, const T* v) { if (v) attrib_int(i, U(v[0]), U(v[1]), 0u, 1u); } \
    void glVertexAttribI3##sfx##v(GLuint i, const T* v) { if (v) attrib_int(i, U(v[0]), U(v[1]), U(v[2]), 1u); }
#define VAI4V(sfx, T) \
    void glVertexAttribI4##sfx##v(GLuint i, const T* v) { if (v) attrib_int(i, U(v[0]), U(v[1]), U(v[2]), U(v[3])); }
VAI(i, GLint) VAI(ui, GLuint)
VAI4V(i, GLint) VAI4V(ui, GLuint) VAI4V(b, GLbyte) VAI4V(s, GLshort) VAI4V(ub, GLubyte) VAI4V(us, GLushort)
#undef VAI4V
#undef VAI
#undef U

void glClearColorIiEXT(GLint r, GLint g, GLint b, GLint a) {
    if (gl_compile([=] { glClearColorIiEXT(r, g, b, a); })) return;
    const uint32_t v[4] = {static_cast<uint32_t>(r), static_cast<uint32_t>(g), static_cast<uint32_t>(b), static_cast<uint32_t>(a)};
    clear_color_int(v);
}
void glClearColorIuiEXT(GLuint r, GLuint g, GLuint b, GLuint a) {
    if (gl_compile([=] { glClearColorIuiEXT(r, g, b, a); })) return;
    const uint32_t v[4] = {r, g, b, a};
    clear_color_int(v);
}

void glTexParameterIiv(GLenum target, GLenum pname, const GLint* params) {
    if (gl_compile_data(params, param_bytes(pname), [=](const void* d) { glTexParameterIiv(target, pname, static_cast<const GLint*>(d)); })) return;
    tex_param_int(target, pname, params);
}
void glTexParameterIuiv(GLenum target, GLenum pname, const GLuint* params) {
    if (gl_compile_data(params, param_bytes(pname), [=](const void* d) { glTexParameterIuiv(target, pname, static_cast<const GLuint*>(d)); })) return;
    tex_param_int(target, pname, params);
}
void glGetTexParameterIiv(GLenum target, GLenum pname, GLint* params) { tex_get_int(target, pname, params); }
void glGetTexParameterIuiv(GLenum target, GLenum pname, GLuint* params) { tex_get_int(target, pname, params); }

void glClearBufferiv(GLenum buffer, GLint drawbuffer, const GLint* value) {
    if (gl_compile_data(value, buffer == GL_COLOR ? 16u : 4u, [=](const void* d) { glClearBufferiv(buffer, drawbuffer, static_cast<const GLint*>(d)); })) return;
    if (!clear_args(buffer == GL_COLOR || buffer == GL_STENCIL, buffer, drawbuffer) || !value) return;
    if (buffer == GL_STENCIL) return clear_zs(GL_STENCIL_BUFFER_BIT, ctx().clear_depth, *value);
    uint32_t v[4];
    __builtin_memcpy(v, value, 16);
    glsl_clear_color(static_cast<uint32_t>(drawbuffer), v);
}
void glClearBufferuiv(GLenum buffer, GLint drawbuffer, const GLuint* value) {
    if (gl_compile_data(value, 16u, [=](const void* d) { glClearBufferuiv(buffer, drawbuffer, static_cast<const GLuint*>(d)); })) return;
    if (clear_args(buffer == GL_COLOR, buffer, drawbuffer) && value) glsl_clear_color(static_cast<uint32_t>(drawbuffer), value);
}
void glClearBufferfv(GLenum buffer, GLint drawbuffer, const GLfloat* value) {
    if (gl_compile_data(value, buffer == GL_COLOR ? 16u : 4u, [=](const void* d) { glClearBufferfv(buffer, drawbuffer, static_cast<const GLfloat*>(d)); })) return;
    if (!clear_args(buffer == GL_COLOR || buffer == GL_DEPTH, buffer, drawbuffer) || !value) return;
    if (buffer == GL_DEPTH) return clear_zs(GL_DEPTH_BUFFER_BIT, *value, 0);
    uint32_t v[4];
    __builtin_memcpy(v, value, 16);
    glsl_clear_color(static_cast<uint32_t>(drawbuffer), v);
}
void glClearBufferfi(GLenum buffer, GLint drawbuffer, GLfloat depth, GLint stencil) {
    if (gl_compile([=] { glClearBufferfi(buffer, drawbuffer, depth, stencil); })) return;
    if (clear_args(buffer == GL_DEPTH_STENCIL, buffer, drawbuffer))
        clear_zs(GL_DEPTH_BUFFER_BIT | GL_STENCIL_BUFFER_BIT, depth, stencil);
}

} // extern "C"
