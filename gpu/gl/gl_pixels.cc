// Pixel unpacking (GL 2.1 sections 3.6.4 - 3.6.5), conversion to the texture base format (section 3.8.1) and
// packing of framebuffer pixels (section 4.3.2).
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#include "gl/gl_int.h"
#include "core/shader/fmath.h"
#include "core/util/sw_fmt.h"
#include "core/mem.h"
#include "core/vec.h"

namespace glint {
namespace {

uint32_t format_comps(GLenum format) {
    switch (integer_ok() ? plain_format(format) : format) {
    case GL_RED: case GL_GREEN: case GL_BLUE: case GL_ALPHA: case GL_LUMINANCE: case GL_DEPTH_COMPONENT:
    case GL_STENCIL_INDEX: // GL_INTENSITY is no pixel format (GL 2.1 table 3.6)
        return 1;
    case GL_LUMINANCE_ALPHA: case GL_RG: return 2;
    case GL_RGB: case GL_BGR: return 3;
    case GL_RGBA: case GL_BGRA: case GL_ABGR_EXT: return 4;
    default: return 0;
    }
}

// Bit widths of packed types in component order; reversed types start at the least significant bit.
struct Packed {
    GLenum type;
    uint8_t bytes, n, rev, bits[4]; // zero bits: packed floats
};
constexpr Packed kPacked[] = {
    {GL_UNSIGNED_BYTE_3_3_2, 1, 3, 0, {3, 3, 2, 0}},
    {GL_UNSIGNED_BYTE_2_3_3_REV, 1, 3, 1, {3, 3, 2, 0}},
    {GL_UNSIGNED_SHORT_5_6_5, 2, 3, 0, {5, 6, 5, 0}},
    {GL_UNSIGNED_SHORT_5_6_5_REV, 2, 3, 1, {5, 6, 5, 0}},
    {GL_UNSIGNED_SHORT_4_4_4_4, 2, 4, 0, {4, 4, 4, 4}},
    {GL_UNSIGNED_SHORT_4_4_4_4_REV, 2, 4, 1, {4, 4, 4, 4}},
    {GL_UNSIGNED_SHORT_5_5_5_1, 2, 4, 0, {5, 5, 5, 1}},
    {GL_UNSIGNED_SHORT_1_5_5_5_REV, 2, 4, 1, {5, 5, 5, 1}},
    {GL_UNSIGNED_INT_8_8_8_8, 4, 4, 0, {8, 8, 8, 8}},
    {GL_UNSIGNED_INT_8_8_8_8_REV, 4, 4, 1, {8, 8, 8, 8}},
    {GL_UNSIGNED_INT_10_10_10_2, 4, 4, 0, {10, 10, 10, 2}},
    {GL_UNSIGNED_INT_2_10_10_10_REV, 4, 4, 1, {10, 10, 10, 2}},
    {GL_UNSIGNED_INT_10F_11F_11F_REV, 4, 3, 1, {}},
    {GL_UNSIGNED_INT_5_9_9_9_REV, 4, 3, 1, {}},
};

const Packed* packed(GLenum type) {
    for (const Packed& p : kPacked)
        if (p.type == type) return p.bits[0] || packed_float_ok() ? &p : nullptr;
    return nullptr;
}

// Half and float colour images need both sampling and rendering
bool color_float() {
    constexpr uint32_t kNeed = abi::kPipeFeatTexFloat | abi::kPipeFeatRtFloat;
    return ctx().glsl && (ctx().pipe_caps.features & kNeed) == kNeed;
}

uint32_t type_bytes(GLenum type) {
    switch (type) {
    case GL_UNSIGNED_BYTE: case GL_BYTE: return 1;
    case GL_UNSIGNED_SHORT: case GL_SHORT: return 2;
    case GL_HALF_FLOAT: return color_float() ? 2u : 0u; // GL_ARB_half_float_pixel
    case GL_UNSIGNED_INT: case GL_INT: case GL_FLOAT: return 4;
    default: return 0;
    }
}

template <typename T> T load(const uint8_t* p) {
    T v;
    __builtin_memcpy(&v, p, sizeof(v));
    return v;
}

float clamp01(float v) { return v > 0.0f ? (v < 1.0f ? v : 1.0f) : 0.0f; } // NaN: 0

// Signed normalized values as the stored formats define them (GL 4.2 equation 2.2): zero converts exactly
float snorm(int32_t c, float max) { return static_cast<float>(c) < -max ? -1.0f : static_cast<float>(c) / max; }
int32_t to_snorm(double c, double max) {
    const double v = (c < -1.0 ? -1.0 : c > 1.0 ? 1.0 : c) * max;
    return static_cast<int32_t>(v < 0 ? v - 0.5 : v + 0.5);
}

// Component i of a pixel as float.
float component(GLenum type, const uint8_t* p, uint32_t i) {
    switch (type) {
    case GL_UNSIGNED_BYTE:  return p[i] / 255.0f;
    case GL_BYTE:           return snorm(static_cast<int8_t>(p[i]), 127.0f);
    case GL_UNSIGNED_SHORT: return load<uint16_t>(p + 2 * i) / 65535.0f;
    case GL_SHORT:          return snorm(load<int16_t>(p + 2 * i), 32767.0f);
    case GL_UNSIGNED_INT:   return static_cast<float>(load<uint32_t>(p + 4 * i) / 4294967295.0);
    case GL_INT:            return snorm(load<int32_t>(p + 4 * i), 2147483647.0f);
    case GL_FLOAT:          return load<float>(p + 4 * i);
    case GL_HALF_FLOAT:     return gpu::sw::h2f(load<uint16_t>(p + 2 * i));
    default:                return 0.0f;
    }
}

template <typename T> void store(uint8_t* p, T v) { __builtin_memcpy(p, &v, sizeof(v)); }

// Normalized component to an integer type: unsigned (2^b - 1)c, signed (2^(b-1) - 1)c
void store_component(GLenum type, uint8_t* p, uint32_t i, float c) {
    auto un = [&](double m) { return static_cast<double>(c) * m + 0.5; };
    switch (type) {
    case GL_UNSIGNED_BYTE:  p[i] = static_cast<uint8_t>(un(255.0)); break;
    case GL_BYTE:           p[i] = static_cast<uint8_t>(to_snorm(c, 127.0)); break;
    case GL_UNSIGNED_SHORT: store(p + 2 * i, static_cast<uint16_t>(un(65535.0))); break;
    case GL_SHORT:          store(p + 2 * i, static_cast<int16_t>(to_snorm(c, 32767.0))); break;
    case GL_UNSIGNED_INT:   store(p + 4 * i, static_cast<uint32_t>(un(4294967295.0))); break;
    case GL_INT:            store(p + 4 * i, to_snorm(c, 2147483647.0)); break;
    case GL_FLOAT:          store(p + 4 * i, c); break;
    case GL_HALF_FLOAT:     store(p + 2 * i, gpu::sw::f2h(c)); break;
    default: break;
    }
}

// Stencil index to a type: integer types keep the low bits, float the value.
void store_index(GLenum type, uint8_t* p, uint32_t s) {
    switch (type) { // signed types mask with 2^(n-1) - 1 (GL 4.6 table 18.3)
    case GL_UNSIGNED_BYTE:  p[0] = static_cast<uint8_t>(s); break;
    case GL_BYTE:           p[0] = static_cast<uint8_t>(s & 0x7fu); break;
    case GL_UNSIGNED_SHORT: store(p, static_cast<uint16_t>(s)); break;
    case GL_SHORT:          store(p, static_cast<uint16_t>(s & 0x7fffu)); break;
    case GL_UNSIGNED_INT:   store(p, s); break;
    case GL_INT:            store(p, s & 0x7fffffffu); break;
    case GL_FLOAT:                         store(p, static_cast<float>(s)); break;
    case GL_HALF_FLOAT:                    store(p, gpu::sw::f2h(static_cast<float>(s))); break;
    default: break;
    }
}
// Reverses the bytes of each elem-sized element in place (GL_*_SWAP_BYTES, GL 2.1 sections 3.6.4 and 4.3.2)
void swap_elems(uint8_t* p, size_t bytes, uint32_t elem) {
    for (size_t e = 0; elem > 1u && e + elem <= bytes; e += elem)
        for (uint32_t i = 0; i < elem / 2u; ++i) {
            const uint8_t t = p[e + i];
            p[e + i] = p[e + elem - 1u - i], p[e + elem - 1u - i] = t;
        }
}

// Element size the swap applies to: the whole pixel for packed types, else one component
uint32_t swap_elem(GLenum type) {
    const Packed* pk = packed(type);
    return pk ? pk->bytes : type_bytes(type);
}

// Pixel size of the packed depth/stencil types, else 0
uint32_t ds_bytes(GLenum type) {
    return type == GL_UNSIGNED_INT_24_8 ? 4u : type == GL_FLOAT_32_UNSIGNED_INT_24_8_REV ? 8u : 0u;
}

bool depth_float() { return ctx().glsl && (ctx().pipe_caps.features & abi::kPipeFeatDepthFloat); }

uint32_t to8(float v) { return static_cast<uint32_t>(clamp01(v) * 255.0f + 0.5f); }

} // namespace

bool px_valid(GLenum format, GLenum type) {
    const uint32_t n = format_comps(format);
    if (!n) return false;
    // Packed types: three components only as GL_RGB, four as GL_RGBA or GL_BGRA (GL 2.1 table 3.8)
    if (const Packed* pk = packed(type)) return pk->n == n && (n == 3 ? format == GL_RGB : n == 4);
    return type_bytes(type) != 0;
}

// Unknown formats or types are GL_INVALID_ENUM, packed types whose component count the format does not
// match GL_INVALID_OPERATION (GL 2.1 section 3.6.4).
GLenum px_error(GLenum format, GLenum type) {
    // Packed depth/stencil pixels have types of their own (EXT_packed_depth_stencil, ARB_depth_buffer_float)
    const bool ds_type = ds_bytes(type) == 4u || (ds_bytes(type) && depth_float());
    if (format == GL_DEPTH_STENCIL) return ds_type ? GL_NO_ERROR : GL_INVALID_ENUM;
    // Integer components come from integer types, packed ones included (GL 3.3 table 3.8)
    if (int_pixels(format)) {
        const Packed* pk = packed(type);
        if (!integer_ok()) return GL_INVALID_ENUM;
        // floating-point types are an operation error (GL 4.6 section 8.4.4), unknown ones an enum error
        if ((pk && !pk->bits[0]) || type == GL_FLOAT || type == GL_HALF_FLOAT) return GL_INVALID_OPERATION;
        if (!pk && (type < GL_BYTE || type > GL_UNSIGNED_INT)) return GL_INVALID_ENUM;
        return px_valid(plain_format(format), type) ? GL_NO_ERROR : GL_INVALID_OPERATION;
    }
    if (ds_type) return format_comps(format) ? GL_INVALID_OPERATION : GL_INVALID_ENUM;
    if (!format_comps(format) || (!packed(type) && !type_bytes(type))) return GL_INVALID_ENUM;
    return px_valid(format, type) ? GL_NO_ERROR : GL_INVALID_OPERATION;
}

bool px_packed_load(GLenum type, const uint8_t* p, bool swap, int64_t c[4]) {
    const Packed* pk = packed(type);
    if (!pk || !pk->bits[0]) return false;
    uint32_t v = pk->bytes == 1 ? p[0] : pk->bytes == 2 ? load<uint16_t>(p) : load<uint32_t>(p);
    if (swap && pk->bytes > 1) v = pk->bytes == 2 ? __builtin_bswap16(static_cast<uint16_t>(v)) : __builtin_bswap32(v);
    uint32_t shift = pk->rev ? 0u : pk->bytes * 8u;
    for (uint32_t i = 0; i < pk->n; ++i) {
        if (!pk->rev) shift -= pk->bits[i];
        c[i] = v >> shift & ((1u << pk->bits[i]) - 1u);
        if (pk->rev) shift += pk->bits[i];
    }
    return true;
}

bool px_packed_store(GLenum type, uint8_t* p, bool swap, const int64_t c[4]) {
    const Packed* pk = packed(type);
    if (!pk || !pk->bits[0]) return false;
    uint32_t w = 0, shift = pk->rev ? 0u : pk->bytes * 8u;
    for (uint32_t i = 0; i < pk->n; ++i) {
        const int64_t hi = (int64_t{1} << pk->bits[i]) - 1;
        if (!pk->rev) shift -= pk->bits[i];
        w |= static_cast<uint32_t>(c[i] < 0 ? 0 : c[i] > hi ? hi : c[i]) << shift;
        if (pk->rev) shift += pk->bits[i];
    }
    if (pk->bytes == 1) p[0] = static_cast<uint8_t>(w);
    else if (pk->bytes == 2) store(p, swap ? __builtin_bswap16(static_cast<uint16_t>(w)) : static_cast<uint16_t>(w));
    else store(p, swap ? __builtin_bswap32(w) : w);
    return true;
}

size_t px_bytes(GLenum format, GLenum type) {
    if (const uint32_t n = ds_bytes(type)) return n;
    if (const Packed* pk = packed(type)) return pk->bytes;
    return static_cast<size_t>(format_comps(format)) * type_bytes(type);
}

// Unpacks one pixel to RGBA (section 3.6.4) and applies the pixel transfer scale and bias (section 3.6.5).
void px_unpack(GLenum format, GLenum type, const void* src, float rgba[4]) {
    const auto* p = static_cast<const uint8_t*>(src);
    const uint32_t n = format_comps(format);
    uint8_t sw[16];
    if (ctx().unpack_swap && swap_elem(type) > 1u) {
        const size_t nb = px_bytes(format, type);
        __builtin_memcpy(sw, p, nb), swap_elems(sw, nb, swap_elem(type)), p = sw;
    }
    float c[4] = {0.0f, 0.0f, 0.0f, 1.0f};
    const Packed* pk = packed(type);
    if (pk && !pk->bits[0]) {
        if (type == GL_UNSIGNED_INT_5_9_9_9_REV) gpu::sw::unpack_rgb9e5(load<uint32_t>(p), c);
        else gpu::sw::unpack_r11g11b10f(load<uint32_t>(p), c);
    } else if (pk) {
        uint32_t v = pk->bytes == 1 ? p[0] : pk->bytes == 2 ? load<uint16_t>(p) : load<uint32_t>(p);
        uint32_t shift = pk->rev ? 0u : pk->bytes * 8u;
        for (uint32_t i = 0; i < pk->n; ++i) {
            const uint32_t b = pk->bits[i], mask = (1u << b) - 1u;
            if (!pk->rev) shift -= b;
            c[i] = static_cast<float>((v >> shift) & mask) / static_cast<float>(mask);
            if (pk->rev) shift += b;
        }
    } else {
        for (uint32_t i = 0; i < n; ++i) c[i] = component(type, p, i);
    }
    rgba[0] = rgba[1] = rgba[2] = 0.0f, rgba[3] = 1.0f;
    switch (format) {
    case GL_RED: case GL_DEPTH_COMPONENT: case GL_INTENSITY: rgba[0] = c[0]; break;
    case GL_GREEN: rgba[1] = c[0]; break;
    case GL_BLUE:  rgba[2] = c[0]; break;
    case GL_ALPHA: rgba[3] = c[0]; break;
    // Luminance converts to R = G = B = L (section 3.6.4, "Conversion to RGB")
    case GL_LUMINANCE: rgba[0] = rgba[1] = rgba[2] = c[0]; break;
    case GL_LUMINANCE_ALPHA: rgba[0] = rgba[1] = rgba[2] = c[0], rgba[3] = c[1]; break;
    case GL_RG:   rgba[0] = c[0], rgba[1] = c[1]; break;
    case GL_RGB:  rgba[0] = c[0], rgba[1] = c[1], rgba[2] = c[2]; break;
    case GL_BGR:  rgba[0] = c[2], rgba[1] = c[1], rgba[2] = c[0]; break;
    case GL_RGBA: for (int i = 0; i < 4; ++i) rgba[i] = c[i]; break;
    case GL_BGRA: rgba[0] = c[2], rgba[1] = c[1], rgba[2] = c[0], rgba[3] = c[3]; break;
    case GL_ABGR_EXT: for (int i = 0; i < 4; ++i) rgba[i] = c[3 - i]; break;
    default: break;
    }
    const GlContext& g = ctx();
    if (format == GL_DEPTH_COMPONENT) {
        rgba[0] = rgba[0] * g.depth_scale + g.depth_bias;
        return;
    }
    for (int i = 0; i < 4; ++i) rgba[i] = rgba[i] * g.px_scale[i] + g.px_bias[i];
    if (g.map_color)
        for (uint32_t i = 0; i < 4; ++i) rgba[i] = pixel_map_color(GL_PIXEL_MAP_R_TO_R + i, rgba[i]);
}

// Stencil index shift, offset and GL_PIXEL_MAP_S_TO_S (section 3.6.5)
uint32_t stencil_transfer(int64_t s) {
    const GlContext& g = ctx();
    s = (g.index_shift >= 0 ? s << g.index_shift : s >> -g.index_shift) + g.index_offset;
    return g.map_stencil ? static_cast<uint32_t>(static_cast<int64_t>(pixel_map_index(GL_PIXEL_MAP_S_TO_S, s)))
                         : static_cast<uint32_t>(s);
}

namespace {
constexpr double kD24 = 16777215.0;

double depth_transfer(double z) {
    const GlContext& g = ctx();
    z = z * g.depth_scale + g.depth_bias;
    return z > 0.0 ? (z < 1.0 ? z : 1.0) : 0.0;
}

uint32_t to_d24(double z) { return static_cast<uint32_t>(z * kD24 + 0.5); }
} // namespace

abi::PipeFmt ds_fmt(GLenum ifmt) {
    return ifmt == GL_DEPTH_COMPONENT32F || ifmt == GL_DEPTH32F_STENCIL8 ? abi::PipeFmt::kZ32FloatS8X24Uint
                                                                        : abi::PipeFmt::kZ24UnormS8Uint;
}

DsTexel ds_load(abi::PipeFmt f, const uint32_t* p) {
    if (f == abi::PipeFmt::kZ16Unorm) return {(p[0] & 0xffffu) / 65535.0, 0u};
    if (fmt_words(f) == 1u) return {(p[0] & 0xffffffu) / kD24, p[0] >> 24};
    float z;
    __builtin_memcpy(&z, p, 4);
    return {z, p[1] & 0xffu};
}

void ds_store(abi::PipeFmt f, uint32_t* p, const DsTexel& t) {
    if (fmt_words(f) == 1u) {
        p[0] = to_d24(t.z) | t.s << 24;
        return;
    }
    const float z = static_cast<float>(t.z);
    __builtin_memcpy(p, &z, 4);
    p[1] = t.s;
}

void px_pack_ds(GLenum type, const DsTexel& t, void* dst, bool tex_image) {
    const double z = tex_image ? (t.z > 0.0 ? (t.z < 1.0 ? t.z : 1.0) : 0.0) : depth_transfer(t.z);
    const uint32_t s = (tex_image ? t.s : stencil_transfer(t.s)) & 0xffu;
    uint32_t w[2] = {to_d24(z) << 8 | s, 0u};
    if (ds_bytes(type) == 8u) ds_store(abi::PipeFmt::kZ32FloatS8X24Uint, w, {z, s});
    __builtin_memcpy(dst, w, ds_bytes(type));
    if (ctx().pack_swap) swap_elems(static_cast<uint8_t*>(dst), ds_bytes(type), 4u);
}

DsTexel px_unpack_ds(GLenum type, const void* src) {
    uint32_t w[2];
    const uint32_t n = ds_bytes(type);
    __builtin_memcpy(w, src, n);
    if (ctx().unpack_swap) swap_elems(reinterpret_cast<uint8_t*>(w), n, 4u);
    const DsTexel t = n == 8u ? ds_load(abi::PipeFmt::kZ32FloatS8X24Uint, w) : DsTexel{(w[0] >> 8) / kD24, w[0] & 0xffu};
    return {depth_transfer(t.z), stencil_transfer(t.s) & 0xffu};
}

uint32_t px_unpack_stencil(GLenum type, const void* src) { return stencil_transfer(static_cast<int32_t>(px_index(type, src))) & 0xffu; }

// Packs one framebuffer pixel (section 4.3.2): RGBA colour, depth in v[0], or the stencil index in v[0].
// Texture images (glGetTexImage) take luminance from R alone (table 6.1) and no pixel transfer (section 6.1.4).
void px_pack(GLenum format, GLenum type, const float v[4], void* dst, bool tex_image, bool clamp, bool snorm) {
    auto* p = static_cast<uint8_t*>(dst);
    const GlContext& g = ctx();
    if (format == GL_STENCIL_INDEX) {
        const int64_t s = static_cast<int64_t>(v[0]);
        store_index(type, p, tex_image ? static_cast<uint32_t>(s) : stencil_transfer(s));
        if (g.pack_swap) swap_elems(p, type_bytes(type), type_bytes(type));
        return;
    }
    float c[4] = {0.0f, 0.0f, 0.0f, 0.0f};
    uint32_t n = 1;
    if (format == GL_DEPTH_COMPONENT) {
        c[0] = clamp01(tex_image ? v[0] : v[0] * g.depth_scale + g.depth_bias);
    } else {
        float x[4], y[4];
        const bool all = !clamp && (type == GL_FLOAT || type == GL_HALF_FLOAT || type == GL_UNSIGNED_INT_10F_11F_11F_REV ||
                                    type == GL_UNSIGNED_INT_5_9_9_9_REV);
        // [-1, 1] only from signed normalized buffers without clamping (GL 4.6 section 18.2.8), NaN as the lower bound
        const float lo = !clamp && snorm && (type == GL_BYTE || type == GL_SHORT || type == GL_INT) ? -1.0f : 0.0f;
        auto lim = [all, lo](float f) { return all ? f : !(f >= lo) ? lo : f > 1.0f ? 1.0f : f; };
        for (int i = 0; i < 4; ++i) y[i] = tex_image ? v[i] : v[i] * g.px_scale[i] + g.px_bias[i];
        if (g.map_color && !tex_image)
            for (uint32_t i = 0; i < 4; ++i) y[i] = pixel_map_color(GL_PIXEL_MAP_R_TO_R + i, lim(y[i]));
        for (int i = 0; i < 4; ++i) x[i] = lim(y[i]);
        const float l = tex_image ? x[0] : lim(y[0] + y[1] + y[2]); // ReadPixels sums RGB, then clamps (GL 2.1 section 4.3.2)
        switch (format) {
        case GL_RED:   c[0] = x[0]; break;
        case GL_GREEN: c[0] = x[1]; break;
        case GL_BLUE:  c[0] = x[2]; break;
        case GL_ALPHA: c[0] = x[3]; break;
        case GL_LUMINANCE: c[0] = l; break;
        case GL_LUMINANCE_ALPHA: c[0] = l, c[1] = x[3], n = 2; break;
        case GL_RG:   c[0] = x[0], c[1] = x[1], n = 2; break;
        case GL_RGB:  c[0] = x[0], c[1] = x[1], c[2] = x[2], n = 3; break;
        case GL_BGR:  c[0] = x[2], c[1] = x[1], c[2] = x[0], n = 3; break;
        case GL_BGRA: c[0] = x[2], c[1] = x[1], c[2] = x[0], c[3] = x[3], n = 4; break;
        case GL_ABGR_EXT: for (int i = 0; i < 4; ++i) c[i] = x[3 - i];
                      n = 4;
                      break;
        default:      for (int i = 0; i < 4; ++i) c[i] = x[i];
                      n = 4;
                      break;
        }
    }
    const Packed* pk = packed(type);
    if (pk && !pk->bits[0]) {
        store(p, type == GL_UNSIGNED_INT_5_9_9_9_REV ? gpu::sw::pack_rgb9e5(c) : gpu::sw::pack_r11g11b10f(c));
    } else if (pk) {
        uint32_t w = 0, shift = pk->rev ? 0u : pk->bytes * 8u;
        for (uint32_t i = 0; i < pk->n; ++i) {
            const uint32_t b = pk->bits[i], mask = (1u << b) - 1u;
            if (!pk->rev) shift -= b;
            w |= (static_cast<uint32_t>(c[i] * static_cast<float>(mask) + 0.5f) & mask) << shift;
            if (pk->rev) shift += b;
        }
        if (pk->bytes == 1) p[0] = static_cast<uint8_t>(w);
        else if (pk->bytes == 2) store(p, static_cast<uint16_t>(w));
        else store(p, w);
    } else {
        for (uint32_t i = 0; i < n; ++i) store_component(type, p, i, c[i]);
    }
    if (g.pack_swap) swap_elems(p, px_bytes(format, type), swap_elem(type));
}

bool generic_compressed(GLenum f) {
    switch (f) {
    case GL_COMPRESSED_ALPHA: case GL_COMPRESSED_LUMINANCE: case GL_COMPRESSED_LUMINANCE_ALPHA:
    case GL_COMPRESSED_INTENSITY: case GL_COMPRESSED_RGB: case GL_COMPRESSED_RGBA:
    case GL_COMPRESSED_SRGB: case GL_COMPRESSED_SRGB_ALPHA: case GL_COMPRESSED_SLUMINANCE:
    case GL_COMPRESSED_SLUMINANCE_ALPHA: case GL_COMPRESSED_RED: case GL_COMPRESSED_RG:
        return true;
    default: return false;
    }
}

// Base internal format of a texture internalformat (GL 2.1 tables 3.15 - 3.17), GL_NONE if unknown.
GLenum base_internal_format(GLint f) {
    switch (f) {
    case 1: case GL_LUMINANCE: case GL_LUMINANCE4: case GL_LUMINANCE8: case GL_LUMINANCE12: case GL_LUMINANCE16:
    case GL_SLUMINANCE: case GL_SLUMINANCE8: case GL_COMPRESSED_LUMINANCE: case GL_COMPRESSED_SLUMINANCE:
        return GL_LUMINANCE;
    case 2: case GL_LUMINANCE_ALPHA: case GL_LUMINANCE4_ALPHA4: case GL_LUMINANCE6_ALPHA2: case GL_LUMINANCE8_ALPHA8:
    case GL_LUMINANCE12_ALPHA4: case GL_LUMINANCE12_ALPHA12: case GL_LUMINANCE16_ALPHA16: case GL_SLUMINANCE_ALPHA:
    case GL_SLUMINANCE8_ALPHA8: case GL_COMPRESSED_LUMINANCE_ALPHA: case GL_COMPRESSED_SLUMINANCE_ALPHA:
        return GL_LUMINANCE_ALPHA;
    case 3: case GL_RGB: case GL_R3_G3_B2: case GL_RGB4: case GL_RGB5: case GL_RGB565: case GL_RGB8: case GL_RGB10:
    case GL_RGB12: case GL_RGB16: case GL_SRGB: case GL_SRGB8: case GL_COMPRESSED_RGB: case GL_COMPRESSED_SRGB:
        return GL_RGB;
    case GL_COMPRESSED_RGB_S3TC_DXT1_EXT: case GL_COMPRESSED_SRGB_S3TC_DXT1_EXT: return s3tc_ok() ? GL_RGB : GL_NONE;
    case GL_COMPRESSED_RGBA_S3TC_DXT1_EXT: case GL_COMPRESSED_RGBA_S3TC_DXT3_EXT: case GL_COMPRESSED_RGBA_S3TC_DXT5_EXT:
    case GL_COMPRESSED_SRGB_ALPHA_S3TC_DXT1_EXT: case GL_COMPRESSED_SRGB_ALPHA_S3TC_DXT3_EXT:
    case GL_COMPRESSED_SRGB_ALPHA_S3TC_DXT5_EXT:
        return s3tc_ok() ? GL_RGBA : GL_NONE;
    case GL_COMPRESSED_RGBA_BPTC_UNORM: case GL_COMPRESSED_SRGB_ALPHA_BPTC_UNORM: return bptc_ok() ? GL_RGBA : GL_NONE;
    case GL_COMPRESSED_RGB_BPTC_SIGNED_FLOAT: case GL_COMPRESSED_RGB_BPTC_UNSIGNED_FLOAT: return bptc_ok() ? GL_RGB : GL_NONE;
    case GL_COMPRESSED_RGB8_ETC2: case GL_COMPRESSED_SRGB8_ETC2: return etc2_ok() ? GL_RGB : GL_NONE;
    // The specification lists RGB for the formats with one bit of alpha, which would hide it
    case GL_COMPRESSED_RGB8_PUNCHTHROUGH_ALPHA1_ETC2: case GL_COMPRESSED_SRGB8_PUNCHTHROUGH_ALPHA1_ETC2:
    case GL_COMPRESSED_RGBA8_ETC2_EAC: case GL_COMPRESSED_SRGB8_ALPHA8_ETC2_EAC: return etc2_ok() ? GL_RGBA : GL_NONE;
    case GL_COMPRESSED_R11_EAC: case GL_COMPRESSED_SIGNED_R11_EAC: return etc2_ok() ? GL_RED : GL_NONE;
    case GL_COMPRESSED_RG11_EAC: case GL_COMPRESSED_SIGNED_RG11_EAC: return etc2_ok() ? GL_RG : GL_NONE;
    case GL_COMPRESSED_RED_RGTC1: case GL_COMPRESSED_SIGNED_RED_RGTC1: return rgtc_ok() ? GL_RED : GL_NONE;
    case GL_COMPRESSED_RG_RGTC2: case GL_COMPRESSED_SIGNED_RG_RGTC2: return rgtc_ok() ? GL_RG : GL_NONE;
    case 4: case GL_RGBA: case GL_RGBA2: case GL_RGBA4: case GL_RGB5_A1: case GL_RGBA8: case GL_RGB10_A2:
    case GL_RGBA12: case GL_RGBA16: case GL_SRGB_ALPHA: case GL_SRGB8_ALPHA8: case GL_COMPRESSED_RGBA:
    case GL_COMPRESSED_SRGB_ALPHA:
        return GL_RGBA;
    case GL_ALPHA: case GL_ALPHA4: case GL_ALPHA8: case GL_ALPHA12: case GL_ALPHA16: case GL_COMPRESSED_ALPHA:
        return GL_ALPHA;
    case GL_INTENSITY: case GL_INTENSITY4: case GL_INTENSITY8: case GL_INTENSITY12: case GL_INTENSITY16:
    case GL_COMPRESSED_INTENSITY:
        return GL_INTENSITY;
    case GL_RED: case GL_R8: case GL_R16: case GL_COMPRESSED_RED: // GL_ARB_texture_rg
        return GL_RED;
    case GL_RG: case GL_RG8: case GL_RG16: case GL_COMPRESSED_RG:
        return GL_RG;
    case GL_DEPTH_COMPONENT: case GL_DEPTH_COMPONENT16: case GL_DEPTH_COMPONENT24: case GL_DEPTH_COMPONENT32:
        return GL_DEPTH_COMPONENT;
    // Packed depth/stencil textures are pipe textures (EXT_packed_depth_stencil comes with the pipeline)
    case GL_DEPTH_STENCIL: case GL_DEPTH24_STENCIL8:
        return ctx().glsl ? GL_DEPTH_STENCIL : GL_NONE;
    case GL_STENCIL_INDEX: case GL_STENCIL_INDEX8: return stencil_tex_ok() ? GL_STENCIL_INDEX : GL_NONE;
    case GL_RGBA16F: case GL_RGBA32F: return color_float() ? GL_RGBA : GL_NONE;
    case GL_RGB16F: case GL_RGB32F: return color_float() ? GL_RGB : GL_NONE;
    case GL_ALPHA16F_ARB: case GL_ALPHA32F_ARB: return color_float() ? GL_ALPHA : GL_NONE;
    case GL_LUMINANCE16F_ARB: case GL_LUMINANCE32F_ARB: return color_float() ? GL_LUMINANCE : GL_NONE;
    case GL_LUMINANCE_ALPHA16F_ARB: case GL_LUMINANCE_ALPHA32F_ARB: return color_float() ? GL_LUMINANCE_ALPHA : GL_NONE;
    case GL_INTENSITY16F_ARB: case GL_INTENSITY32F_ARB: return color_float() ? GL_INTENSITY : GL_NONE;
    case GL_R11F_G11F_B10F: case GL_RGB9_E5: return packed_float_ok() ? GL_RGB : GL_NONE;
    case GL_R16F: case GL_R32F: return color_float() ? GL_RED : GL_NONE;
    case GL_RG16F: case GL_RG32F: return color_float() ? GL_RG : GL_NONE;
    case GL_RED_SNORM: case GL_R8_SNORM: case GL_R16_SNORM: return norm_wide_ok() ? GL_RED : GL_NONE;
    case GL_RG_SNORM: case GL_RG8_SNORM: case GL_RG16_SNORM: return norm_wide_ok() ? GL_RG : GL_NONE;
    case GL_RGB_SNORM: case GL_RGB8_SNORM: case GL_RGB16_SNORM: return norm_wide_ok() ? GL_RGB : GL_NONE;
    case GL_RGBA_SNORM: case GL_RGBA8_SNORM: case GL_RGBA16_SNORM: return norm_wide_ok() ? GL_RGBA : GL_NONE;
    case GL_ALPHA_SNORM: case GL_ALPHA8_SNORM: case GL_ALPHA16_SNORM: return norm_wide_ok() ? GL_ALPHA : GL_NONE;
    case GL_LUMINANCE_SNORM: case GL_LUMINANCE8_SNORM: case GL_LUMINANCE16_SNORM:
        return norm_wide_ok() ? GL_LUMINANCE : GL_NONE;
    case GL_LUMINANCE_ALPHA_SNORM: case GL_LUMINANCE8_ALPHA8_SNORM: case GL_LUMINANCE16_ALPHA16_SNORM:
        return norm_wide_ok() ? GL_LUMINANCE_ALPHA : GL_NONE;
    case GL_INTENSITY_SNORM: case GL_INTENSITY8_SNORM: case GL_INTENSITY16_SNORM:
        return norm_wide_ok() ? GL_INTENSITY : GL_NONE;
    case GL_DEPTH_COMPONENT32F: return depth_float() ? GL_DEPTH_COMPONENT : GL_NONE;
    case GL_DEPTH32F_STENCIL8: return depth_float() ? GL_DEPTH_STENCIL : GL_NONE;
    case GL_BGRA:
        return GL_RGBA;
    default:
        return int_base(static_cast<GLenum>(f));
    }
}

// Texel as stored A8R8G8B8: the base format's components (table 3.15) as sampled (table 3.23). The fixed-function
// copy keeps white colour in alpha textures, so the texture environment leaves the fragment colour unchanged.
namespace {
uint32_t texel_base(uint32_t r, uint32_t g, uint32_t b, uint32_t a, GLenum base, bool ff) {
    switch (base) {
    case GL_LUMINANCE: case GL_DEPTH_COMPONENT: g = b = r, a = 255u; break;
    case GL_LUMINANCE_ALPHA: g = b = r; break;
    case GL_INTENSITY: g = b = a = r; break;
    case GL_RED: g = b = 0u, a = 255u; break;
    case GL_RG: b = 0u, a = 255u; break;
    case GL_ALPHA: r = g = b = ff ? 255u : 0u; break;
    case GL_RGB: a = 255u; break;
    default: break;
    }
    return a << 24 | r << 16 | g << 8 | b;
}
} // namespace

bool px_plain() {
    const GlContext& g = ctx();
    bool ident = !g.map_color;
    for (int i = 0; i < 4; ++i) ident = ident && g.px_scale[i] == 1.0f && g.px_bias[i] == 0.0f;
    return ident;
}

bool srgb_tex_ok() { return ctx().glsl && (ctx().pipe_caps.features & abi::kPipeFeatSrgb); }
bool srgb_ok() { return srgb_tex_ok() && (ctx().pipe_caps.features2 & abi::kPipeFeat2SrgbRender); }

bool packed_float_ok() { return color_float() && (ctx().pipe_caps.features & abi::kPipeFeatFmtWide); }

bool norm_wide_ok() { return ctx().glsl && (ctx().pipe_caps.features & abi::kPipeFeatFmtWide); }

abi::PipeFmt color_fmt(GLenum ifmt) {
    switch (ifmt) {
    case GL_SRGB: case GL_SRGB8: case GL_SRGB_ALPHA: case GL_SRGB8_ALPHA8: case GL_SLUMINANCE: case GL_SLUMINANCE8:
    case GL_SLUMINANCE_ALPHA: case GL_SLUMINANCE8_ALPHA8: case GL_COMPRESSED_SRGB: case GL_COMPRESSED_SRGB_ALPHA:
    case GL_COMPRESSED_SLUMINANCE: case GL_COMPRESSED_SLUMINANCE_ALPHA: case GL_COMPRESSED_SRGB_S3TC_DXT1_EXT:
    case GL_COMPRESSED_SRGB_ALPHA_S3TC_DXT1_EXT: case GL_COMPRESSED_SRGB_ALPHA_S3TC_DXT3_EXT:
    case GL_COMPRESSED_SRGB_ALPHA_S3TC_DXT5_EXT: case GL_COMPRESSED_SRGB_ALPHA_BPTC_UNORM:
    case GL_COMPRESSED_SRGB8_ETC2: case GL_COMPRESSED_SRGB8_PUNCHTHROUGH_ALPHA1_ETC2: case GL_COMPRESSED_SRGB8_ALPHA8_ETC2_EAC:
        return srgb_tex_ok() ? kSrgbFmt : kColorFmt;
    case GL_COMPRESSED_RGB_BPTC_SIGNED_FLOAT: case GL_COMPRESSED_RGB_BPTC_UNSIGNED_FLOAT:
    case GL_COMPRESSED_R11_EAC: case GL_COMPRESSED_SIGNED_R11_EAC: case GL_COMPRESSED_RG11_EAC: case GL_COMPRESSED_SIGNED_RG11_EAC:
        return abi::PipeFmt::kR16G16B16A16Float;
    default: break;
    }
    if (const abi::PipeFmt f = int_fmt(ifmt); f != abi::PipeFmt::kNone) return f;
    if (norm_wide_ok()) switch (ifmt) {
    case GL_RGB10: case GL_RGB10_A2: return abi::PipeFmt::kR10G10B10A2Unorm;
    case GL_RGBA16: case GL_RGB16: case GL_RGBA12: case GL_RGB12: case GL_ALPHA16: case GL_ALPHA12: case GL_LUMINANCE16:
    case GL_LUMINANCE12: case GL_LUMINANCE16_ALPHA16: case GL_LUMINANCE12_ALPHA12: case GL_LUMINANCE12_ALPHA4:
    case GL_INTENSITY16: case GL_INTENSITY12: case GL_R16: case GL_RG16:
        return abi::PipeFmt::kR16G16B16A16Unorm;
    case GL_RED_SNORM: case GL_RG_SNORM: case GL_RGB_SNORM: case GL_RGBA_SNORM: case GL_R8_SNORM: case GL_RG8_SNORM:
    case GL_RGB8_SNORM: case GL_RGBA8_SNORM: case GL_ALPHA_SNORM: case GL_LUMINANCE_SNORM:
    case GL_LUMINANCE_ALPHA_SNORM: case GL_INTENSITY_SNORM: case GL_ALPHA8_SNORM: case GL_LUMINANCE8_SNORM:
    case GL_LUMINANCE8_ALPHA8_SNORM: case GL_INTENSITY8_SNORM:
        return abi::PipeFmt::kR8G8B8A8Snorm;
    case GL_R16_SNORM: case GL_RG16_SNORM: case GL_RGB16_SNORM: case GL_RGBA16_SNORM: case GL_ALPHA16_SNORM:
    case GL_LUMINANCE16_SNORM: case GL_LUMINANCE16_ALPHA16_SNORM: case GL_INTENSITY16_SNORM:
        return abi::PipeFmt::kR16G16B16A16Snorm;
    default: break;
    }
    if (!color_float()) return kColorFmt;
    switch (ifmt) {
    case GL_RGBA16F: case GL_RGB16F: case GL_ALPHA16F_ARB: case GL_INTENSITY16F_ARB: case GL_LUMINANCE16F_ARB:
    case GL_LUMINANCE_ALPHA16F_ARB: case GL_R16F: case GL_RG16F:
        return abi::PipeFmt::kR16G16B16A16Float;
    case GL_RGBA32F: case GL_RGB32F: case GL_ALPHA32F_ARB: case GL_INTENSITY32F_ARB: case GL_LUMINANCE32F_ARB:
    case GL_LUMINANCE_ALPHA32F_ARB: case GL_R32F: case GL_RG32F:
        return abi::PipeFmt::kR32G32B32A32Float;
    case GL_R11F_G11F_B10F: return packed_float_ok() ? abi::PipeFmt::kR11G11B10Float : kColorFmt;
    case GL_RGB9_E5: return packed_float_ok() ? abi::PipeFmt::kR9G9B9E5Float : kColorFmt;
    default: return kColorFmt;
    }
}

namespace {
// Storage formats of one and two components, by the format with all of them
struct Narrow {
    abi::PipeFmt all, one, two;
};
using PF = abi::PipeFmt;
constexpr Narrow kNarrow[] = {
    {kColorFmt, PF::kR8Unorm, PF::kR8G8Unorm},
    {PF::kR8G8B8A8Snorm, PF::kR8Snorm, PF::kR8G8Snorm},
    {PF::kR16G16B16A16Unorm, PF::kR16Unorm, PF::kR16G16Unorm},
    {PF::kR16G16B16A16Snorm, PF::kR16Snorm, PF::kR16G16Snorm},
    {PF::kR16G16B16A16Float, PF::kR16Float, PF::kR16G16Float},
    {PF::kR32G32B32A32Float, PF::kR32Float, PF::kR32G32Float},
    {PF::kR8G8B8A8Uint, PF::kR8Uint, PF::kR8G8Uint},
    {PF::kR8G8B8A8Sint, PF::kR8Sint, PF::kR8G8Sint},
    {PF::kR16G16B16A16Uint, PF::kR16Uint, PF::kR16G16Uint},
    {PF::kR16G16B16A16Sint, PF::kR16Sint, PF::kR16G16Sint},
    {PF::kR32G32B32A32Uint, PF::kR32Uint, PF::kR32G32Uint},
    {PF::kR32G32B32A32Sint, PF::kR32Sint, PF::kR32G32Sint},
};
} // namespace

// Formats whose components stay where they are: luminance and intensity sample the red one, alpha has none to move to
abi::PipeFmt store_fmt(GLenum base, abi::PipeFmt f) {
    const bool one = base == GL_RED || base == GL_LUMINANCE || base == GL_INTENSITY;
    if (!one && base != GL_RG) return f;
    for (const Narrow& n : kNarrow) {
        if (n.all != f) continue;
        const uint32_t need = abi::kFmtCapRender | abi::kFmtCapMultisample | (fmt_is_int(f) ? 0u : abi::kFmtCapBlend | abi::kFmtCapFilter);
        const abi::PipeFmt s = one ? n.one : n.two;
        const uint32_t wide = glsl_fmt_caps(f, 0u) & need; // all that it can do, the narrow one may do more
        return (glsl_fmt_caps(s, 0u) & wide) == wide && glsl_fmt_caps(s, 0u) ? s : f;
    }
    return f;
}

abi::PipeFmt tex_store_fmt(const GlTexture& t) {
    return hw_fixed(ctx()) ? fixed_store_fmt(t.ifmt) : store_fmt(t.base_fmt, image_fmt(t.base_fmt, t.ifmt));
}

bool fmt_renderable(abi::PipeFmt f) {
    if (gpu::pipe::fmt_info(f).compressed || f == PF::kR9G9B9E5Float) return false;
    return !fmt_is_snorm(f) || fmt_can(f, abi::kFmtCapRender);
}

abi::PipeFmt target_fmt(GLenum base, GLenum ifmt, bool rbo) {
    const abi::PipeFmt f = image_fmt(base, ifmt);
    return rbo ? f : store_fmt(base, f);
}

uint32_t texel_bytes(abi::PipeFmt f) { return gpu::pipe::fmt_info(f).bytes; }

void narrow_texels(abi::PipeFmt from, abi::PipeFmt to, const uint32_t* src, uint32_t n, uint8_t* dst) {
    if (hw_fixed(ctx())) return fixed_pack(to, src, n, dst);
    const uint32_t step = fmt_words(from), bytes = texel_bytes(to);
    const bool bgra = from == kColorFmt, swap = raw_fmt(from) == kColorFmt && raw_fmt(to) == abi::PipeFmt::kR8G8B8A8Unorm;
    for (uint32_t i = 0; i < n; ++i, src += step, dst += bytes) {
        if (swap) {
            const uint32_t v = (src[0] & 0xff00ff00u) | (src[0] >> 16 & 0xffu) | (src[0] & 0xffu) << 16;
            __builtin_memcpy(dst, &v, 4);
            continue;
        }
        if (bytes >= 4u) {
            __builtin_memcpy(dst, src, bytes);
            continue;
        }
        dst[0] = static_cast<uint8_t>(bgra ? src[0] >> 16 : src[0]);
        if (bytes == 2u) dst[1] = static_cast<uint8_t>(src[0] >> 8);
    }
}

bool fmt_is_float(abi::PipeFmt f) { return gpu::pipe::fmt_info(f).kind == gpu::pipe::kFloat; }
bool fmt_is_snorm(abi::PipeFmt f) { return !gpu::pipe::fmt_info(f).compressed && gpu::pipe::fmt_info(f).kind == gpu::pipe::kSnorm; }
bool fmt_is_sint(abi::PipeFmt f) { return gpu::pipe::fmt_info(f).kind == gpu::pipe::kSint; }
bool fmt_is_int(abi::PipeFmt f) { return fmt_is_sint(f) || gpu::pipe::fmt_info(f).kind == gpu::pipe::kUint; }
bool fmt_wide(abi::PipeFmt f) {
    return fmt_is_float(f) || fmt_is_snorm(f) || f == PF::kR16G16B16A16Unorm || f == PF::kR16G16Unorm || f == PF::kR16Unorm ||
           f == PF::kR10G10B10A2Unorm;
}

// Component sizes R, G, B, A of the format, zero for those it lacks
void color_fmt_bits(abi::PipeFmt f, GLint bits[4]) {
    struct Packed {
        PF f;
        GLint r, g, b, a;
    };
    static constexpr Packed kPacked[] = {
        {PF::kB5G6R5Unorm, 5, 6, 5, 0},          {PF::kB4G4R4A4Unorm, 4, 4, 4, 4},        {PF::kB5G5R5A1Unorm, 5, 5, 5, 1},
        {PF::kB2G3R3Unorm, 3, 3, 2, 0},          {PF::kB8G8R8Unorm, 8, 8, 8, 0},          {PF::kX8B8G8R8Unorm, 8, 8, 8, 0},
        {PF::kR10G10B10A2Unorm, 10, 10, 10, 2},  {PF::kR10G10B10A2Uint, 10, 10, 10, 2},   {PF::kR11G11B10Float, 11, 11, 10, 0},
        {PF::kR9G9B9E5Float, 9, 9, 9, 0},
    };
    for (const Packed& p : kPacked)
        if (p.f == f) {
            bits[0] = p.r, bits[1] = p.g, bits[2] = p.b, bits[3] = p.a;
            return;
        }
    // Components of one size; callers drop those the base format lacks
    const gpu::pipe::FmtInfo& fi = gpu::pipe::fmt_info(f);
    const GLint n = fi.compressed || !fi.comps ? 8 : static_cast<GLint>(fi.bytes * 8u / fi.comps);
    bits[0] = bits[1] = bits[2] = bits[3] = n;
}

void color_load(abi::PipeFmt f, const uint32_t* p, float v[4]) {
    if (f == abi::PipeFmt::kR32G32B32A32Float) {
        __builtin_memcpy(v, p, 16);
    } else if (f == abi::PipeFmt::kR16G16B16A16Float) {
        for (uint32_t i = 0; i < 4; ++i) v[i] = gpu::sw::h2f(static_cast<uint16_t>(p[i / 2u] >> (i & 1u) * 16u));
    } else if (f == abi::PipeFmt::kR11G11B10Float) {
        gpu::sw::unpack_r11g11b10f(p[0], v), v[3] = 1.0f;
    } else if (f == abi::PipeFmt::kR9G9B9E5Float) {
        gpu::sw::unpack_rgb9e5(p[0], v), v[3] = 1.0f;
    } else if (f == abi::PipeFmt::kR10G10B10A2Unorm) {
        for (uint32_t i = 0; i < 3; ++i) v[i] = static_cast<float>(p[0] >> 10u * i & 0x3ffu) / 1023.0f;
        v[3] = static_cast<float>(p[0] >> 30) / 3.0f;
    } else if (f == abi::PipeFmt::kR16G16B16A16Unorm || f == abi::PipeFmt::kR16G16B16A16Snorm) {
        for (uint32_t i = 0; i < 4; ++i) {
            const auto c = static_cast<uint16_t>(p[i / 2u] >> (i & 1u) * 16u);
            v[i] = f == abi::PipeFmt::kR16G16B16A16Unorm ? c / 65535.0f : snorm(static_cast<int16_t>(c), 32767.0f);
        }
    } else if (f == abi::PipeFmt::kR8G8B8A8Snorm) {
        for (uint32_t i = 0; i < 4; ++i) v[i] = snorm(static_cast<int8_t>(p[0] >> 8u * i), 127.0f);
    } else {
        constexpr float k = 1.0f / 255.0f;
        v[0] = ((p[0] >> 16) & 0xffu) * k, v[1] = ((p[0] >> 8) & 0xffu) * k, v[2] = (p[0] & 0xffu) * k, v[3] = (p[0] >> 24) * k;
    }
}

void color_store(abi::PipeFmt f, uint32_t* p, const float v[4]) {
    if (f == abi::PipeFmt::kR32G32B32A32Float) {
        __builtin_memcpy(p, v, 16);
    } else if (f == abi::PipeFmt::kR16G16B16A16Float) {
        for (uint32_t i = 0; i < 2; ++i) p[i] = gpu::sw::f2h(v[2 * i]) | uint32_t{gpu::sw::f2h(v[2 * i + 1])} << 16;
    } else if (f == abi::PipeFmt::kR11G11B10Float) {
        p[0] = gpu::sw::pack_r11g11b10f(v);
    } else if (f == abi::PipeFmt::kR9G9B9E5Float) {
        p[0] = gpu::sw::pack_rgb9e5(v);
    } else if (f == abi::PipeFmt::kR10G10B10A2Unorm) {
        auto un = [](float c, float m) { return static_cast<uint32_t>(clamp01(c) * m + 0.5f); };
        p[0] = un(v[0], 1023.0f) | un(v[1], 1023.0f) << 10 | un(v[2], 1023.0f) << 20 | un(v[3], 3.0f) << 30;
    } else if (f == abi::PipeFmt::kR16G16B16A16Unorm || f == abi::PipeFmt::kR16G16B16A16Snorm) {
        p[0] = p[1] = 0u;
        for (uint32_t i = 0; i < 4; ++i) {
            const uint32_t c = f == abi::PipeFmt::kR16G16B16A16Unorm ? static_cast<uint32_t>(clamp01(v[i]) * 65535.0f + 0.5f)
                                                                     : static_cast<uint32_t>(to_snorm(v[i], 32767.0)) & 0xffffu;
            p[i / 2u] |= c << (i & 1u) * 16u;
        }
    } else if (f == abi::PipeFmt::kR8G8B8A8Snorm) {
        p[0] = 0u;
        for (uint32_t i = 0; i < 4; ++i) p[0] |= (static_cast<uint32_t>(to_snorm(v[i], 127.0)) & 0xffu) << 8u * i;
    } else {
        p[0] = to8(v[3]) << 24 | to8(v[0]) << 16 | to8(v[1]) << 8 | to8(v[2]);
    }
}

void px_texels_float(GLenum format, GLenum type, const uint8_t* src, uint32_t n, GLenum base, abi::PipeFmt fmt, uint32_t* out) {
    const size_t bpp = px_bytes(format, type);
    const uint32_t words = fmt_words(fmt);
    if (format == GL_RGBA && base == GL_RGBA && !ctx().unpack_swap && px_plain() &&
        ((type == GL_FLOAT && words == 4u) || (type == GL_HALF_FLOAT && words == 2u && __BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__))) {
        __builtin_memcpy(out, src, n * bpp);
        return;
    }
    for (uint32_t i = 0; i < n; ++i, src += bpp, out += words) {
        float v[4];
        px_unpack(format, type, src, v);
        // Components as texel_base stores them
        switch (base) {
        case GL_LUMINANCE: v[1] = v[2] = v[0], v[3] = 1.0f; break;
        case GL_LUMINANCE_ALPHA: v[1] = v[2] = v[0]; break;
        case GL_INTENSITY: v[1] = v[2] = v[3] = v[0]; break;
        case GL_RED: v[1] = v[2] = 0.0f, v[3] = 1.0f; break;
        case GL_RG: v[2] = 0.0f, v[3] = 1.0f; break;
        case GL_ALPHA: v[0] = v[1] = v[2] = 0.0f; break;
        case GL_RGB: v[3] = 1.0f; break;
        default: break;
        }
        color_store(fmt, out, v);
    }
}

uint32_t px_texel(GLenum format, GLenum type, const void* src, GLenum base, bool ff) {
    float c[4];
    px_unpack(format, type, src, c);
    return texel_base(to8(c[0]), to8(c[1]), to8(c[2]), to8(c[3]), base, ff);
}

// A row of n texels as px_texel. 8-bit RGB(A) and BGR(A) without pixel transfer scale or bias copy the
// bytes, which gives the same values as the float conversion.
void px_texels(GLenum format, GLenum type, const uint8_t* src, uint32_t n, GLenum base, bool ff, uint32_t* out) {
    const GlContext& g = ctx();
    const bool ident = px_plain();
    const bool rgba = format == GL_RGBA || format == GL_BGRA, rgb = format == GL_RGB || format == GL_BGR;
    // BGRA 8_8_8_8_REV is BGRA bytes in little-endian memory unless swapped
    const bool bytes = type == GL_UNSIGNED_BYTE || (type == GL_UNSIGNED_INT_8_8_8_8_REV && format == GL_BGRA &&
                                                     !g.unpack_swap && __BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__);
    if (ident && bytes && (rgba || rgb)) {
        const uint32_t bpp = rgba ? 4u : 3u, ri = format == GL_BGRA || format == GL_BGR ? 2u : 0u;
        if (__BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__ && rgba && (base == GL_RGBA || base == GL_RGB)) {
            // Little-endian RGBA bytes load as ABGR words; BGRA bytes are the ARGB word already
            const uint32_t a = base == GL_RGB ? 0xff000000u : 0u;
            if (ri) {
                if (!a) {
                    __builtin_memcpy(out, src, size_t{n} * 4u);
                } else {
                    for (uint32_t i = 0; i < n; ++i, src += 4) out[i] = load<uint32_t>(src) | a;
                }
            } else {
                uint32_t i = 0;
                for (; i + 4u <= n; i += 4u, src += 16) {
                    const uint32_t v0 = __builtin_bswap32(load<uint32_t>(src));
                    const uint32_t v1 = __builtin_bswap32(load<uint32_t>(src + 4));
                    const uint32_t v2 = __builtin_bswap32(load<uint32_t>(src + 8));
                    const uint32_t v3 = __builtin_bswap32(load<uint32_t>(src + 12));
                    out[i]     = ((v0 >> 8) | (v0 << 24)) | a;
                    out[i + 1] = ((v1 >> 8) | (v1 << 24)) | a;
                    out[i + 2] = ((v2 >> 8) | (v2 << 24)) | a;
                    out[i + 3] = ((v3 >> 8) | (v3 << 24)) | a;
                }
                for (; i < n; ++i, src += 4) {
                    const uint32_t v = __builtin_bswap32(load<uint32_t>(src));
                    out[i] = ((v >> 8) | (v << 24)) | a;
                }
            }
            return;
        }
        if (__BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__ && rgb && (base == GL_RGBA || base == GL_RGB)) {
            if (!ri) {
                for (uint32_t i = 0; i < n; ++i, src += 3)
                    out[i] = 0xff000000u | (uint32_t{src[0]} << 16) | (uint32_t{src[1]} << 8) | src[2];
            } else {
                for (uint32_t i = 0; i < n; ++i, src += 3)
                    out[i] = 0xff000000u | (uint32_t{src[2]} << 16) | (uint32_t{src[1]} << 8) | src[0];
            }
            return;
        }
        for (uint32_t i = 0; i < n; ++i, src += bpp)
            out[i] = texel_base(src[ri], src[1], src[2u - ri], rgba ? src[3] : 255u, base, ff);
        return;
    }
    if (ident && type == GL_UNSIGNED_BYTE) {
        if (format == GL_RED) {
            for (uint32_t i = 0; i < n; ++i) out[i] = texel_base(src[i], 0u, 0u, 255u, base, ff);
            return;
        }
        if (format == GL_LUMINANCE) {
            for (uint32_t i = 0; i < n; ++i) out[i] = texel_base(src[i], src[i], src[i], 255u, base, ff);
            return;
        }
        if (format == GL_ALPHA) {
            for (uint32_t i = 0; i < n; ++i) out[i] = texel_base(0u, 0u, 0u, src[i], base, ff);
            return;
        }
        if (format == GL_RG) {
            for (uint32_t i = 0; i < n; ++i, src += 2) out[i] = texel_base(src[0], src[1], 0u, 255u, base, ff);
            return;
        }
        if (format == GL_LUMINANCE_ALPHA) {
            for (uint32_t i = 0; i < n; ++i, src += 2) out[i] = texel_base(src[0], src[0], src[0], src[1], base, ff);
            return;
        }
    }
    const size_t bpp = px_bytes(format, type);
    for (uint32_t i = 0; i < n; ++i) out[i] = px_texel(format, type, src + i * bpp, base, ff);
}

// Stencil index of one pixel as an integer (section 3.6.4); floats are truncated.
uint32_t px_index(GLenum type, const void* src) {
    const auto* p = static_cast<const uint8_t*>(src);
    uint8_t sw[4];
    if (ctx().unpack_swap && type_bytes(type) > 1u)
        __builtin_memcpy(sw, p, type_bytes(type)), swap_elems(sw, type_bytes(type), type_bytes(type)), p = sw;
    switch (type) {
    case GL_UNSIGNED_BYTE:  return p[0];
    case GL_BYTE:           return static_cast<uint32_t>(static_cast<int8_t>(p[0]));
    case GL_UNSIGNED_SHORT: return load<uint16_t>(p);
    case GL_SHORT:          return static_cast<uint32_t>(load<int16_t>(p));
    case GL_UNSIGNED_INT:   return load<uint32_t>(p);
    case GL_INT:            return static_cast<uint32_t>(load<int32_t>(p));
    case GL_FLOAT:          return static_cast<uint32_t>(static_cast<int32_t>(load<float>(p)));
    case GL_HALF_FLOAT:     return static_cast<uint32_t>(static_cast<int32_t>(gpu::sw::h2f(load<uint16_t>(p))));
    default:                return 0;
    }
}

namespace {

// Row addressing of a client image under the unpack pixel store state (section 3.6.1).
struct UnpackRows {
    const uint8_t* base;
    size_t stride;
    UnpackRows(const void* px, uint32_t w, size_t bpp, size_t elem, bool store) {
        const GlContext& g = ctx();
        const size_t row_px = store && g.unpack_row_len ? g.unpack_row_len : w;
        const size_t align = store && g.unpack_align ? g.unpack_align : 1u;
        stride = elem >= align ? row_px * bpp : (row_px * bpp + align - 1u) / align * align;
        base = static_cast<const uint8_t*>(px);
        if (store) base += g.unpack_skip_rows * stride + g.unpack_skip_px * bpp;
    }
    const uint8_t* row(uint32_t r) const { return base + r * stride; }
};

uint32_t stencil_texel(uint32_t s) {
    return (stencil_transfer(static_cast<int32_t>(s)) & 0xffu) << 16; // red channel
}

// Colour index to RGBA in RGBA mode: shift, offset, then the I_TO_R/G/B/A maps (section 3.6.5)
void index_rgba(uint32_t i, float rgba[4]) {
    const GlContext& g = ctx();
    int64_t s = static_cast<int32_t>(i);
    s = (g.index_shift >= 0 ? s << g.index_shift : s >> -g.index_shift) + g.index_offset;
    for (uint32_t c = 0; c < 4; ++c) rgba[c] = clamp01(pixel_map_index(GL_PIXEL_MAP_I_TO_R + c, s));
}

} // namespace

void pixels_draw(GLsizei w, GLsizei h, GLenum format, GLenum type, const void* pixels, bool store) {
    if (integer_ok() && int_pixels(format)) return set_err(GL_INVALID_OPERATION); // GL 3.0 section 3.7.4
    GlContext& g = ctx();
    if (w < 0 || h < 0) return set_err(GL_INVALID_VALUE);
    const bool both = format == GL_DEPTH_STENCIL; // EXT_packed_depth_stencil
    const bool depth = format == GL_DEPTH_COMPONENT || both, stencil = format == GL_STENCIL_INDEX;
    const bool ci = format == GL_COLOR_INDEX, bitmap = type == GL_BITMAP;
    // Index data: integer types or GL_BITMAP; GL_BITMAP only with index formats (section 3.6.4)
    if (format == GL_INTENSITY || (bitmap && !ci && !stencil) ||
        (ci && !bitmap && !type_bytes(type) && !packed(type)))
        return set_err(GL_INVALID_ENUM);
    if (ci && !bitmap && packed(type)) return set_err(GL_INVALID_OPERATION);
    if (!ci && !bitmap)
        if (const GLenum e = px_error(format, type)) return set_err(e);
    if (begin_reject()) return;
    if (draw_invalid()) return set_err(GL_INVALID_OPERATION);
    if ((depth && !active_has_depth(g)) || ((stencil || both) && !active_has_stencil(g))) return set_err(GL_INVALID_OPERATION);
    if (!fb_raster_ok()) return;
    if (!g.raster_valid || fb_raster(GL_DRAW_PIXEL_TOKEN) || !w || !h || !pixels || !g.glsl) return;
    const uint32_t uw = static_cast<uint32_t>(w), uh = static_cast<uint32_t>(h);
    gpu::Vec<uint32_t> img;
    gpu::Vec<uint32_t> st_img;
    if (both && !st_img.resize(size_t{uw} * uh)) return set_err(GL_OUT_OF_MEMORY);
    gpu::Vec<uint8_t> bits;
    if (bitmap) {
        if (!bits.resize(size_t{uw} * uh)) return set_err(GL_OUT_OF_MEMORY);
        unpack_bitmap(uw, uh, static_cast<const uint8_t*>(pixels), bits.data());
    }
    const size_t bpp = bitmap ? 0u : ci ? type_bytes(type) : px_bytes(format, type);
    const UnpackRows src(pixels, uw, bpp, packed(type) ? bpp : type_bytes(type), store);
    const bool zfloat = depth && active_zs_fmt(g) == abi::PipeFmt::kZ32FloatS8X24Uint;
    // Colours keep their range and precision for buffers with more than 8 bits
    const bool colour = !depth && !stencil;
    const abi::PipeFmt fmt = zfloat ? abi::PipeFmt::kR32Float : colour && draw_wide(g) ? abi::PipeFmt::kR32G32B32A32Float : kColorFmt;
    const uint32_t words = fmt_words(fmt);
    if (!img.resize(size_t{uw} * uh * words)) return set_err(GL_OUT_OF_MEMORY);
    auto depth_texel = [zfloat](double z) { return zfloat ? gpu::fmath::bits(static_cast<float>(z)) : to_d24(z); };
    for (uint32_t y = 0; y < uh; ++y) {
        const uint8_t* p = src.row(y);
        uint32_t* out = img.data() + size_t{y} * uw * words;
        for (uint32_t x = 0; x < uw; ++x, p += bpp) {
            if (stencil || ci) {
                const uint32_t idx = bitmap ? bits[size_t{y} * uw + x] : px_index(type, p);
                if (stencil) {
                    out[x] = stencil_texel(idx);
                    continue;
                }
                float v[4];
                index_rgba(idx, v);
                color_store(fmt, out + size_t{x} * words, v);
                continue;
            }
            if (both) {
                const DsTexel t = px_unpack_ds(type, p);
                out[x] = depth_texel(t.z);
                st_img[size_t{y} * uw + x] = t.s << 16; // red channel
                continue;
            }
            float v[4];
            px_unpack(format, type, p, v);
            if (depth) {
                out[x] = depth_texel(clamp01(v[0]));
                continue;
            }
            color_store(fmt, out + size_t{x} * words, v);
        }
    }
    const float x0 = g.raster_pos[0], y0 = g.raster_pos[1];
    const PixDraw kind = both ? PixDraw::kDepthDirect : depth ? PixDraw::kDepth : stencil ? PixDraw::kStencil : PixDraw::kColor;
    const float x1 = x0 + g.zoom_x * w, y1 = y0 + g.zoom_y * h;
    if (!glsl_draw_image(kind, img.data(), uw, uh, x0, y0, x1, y1, fmt) ||
        (both && !glsl_draw_image(PixDraw::kStencil, st_img.data(), uw, uh, x0, y0, x1, y1)))
        set_err(GL_OUT_OF_MEMORY);
}

} // namespace glint

using namespace glint;

void glDrawPixels(GLsizei w, GLsizei h, GLenum format, GLenum type, const GLvoid* pixels) {
    if (core_rejects()) return;
    UnpackSource us(format, type, w, h, 0, pixels);
    if (!us.ok) return;
    if (gl_compile_image(pixels, w, h, 0, format, type, [=](const void* d_) { glDrawPixels(w, h, format, type, static_cast<const GLvoid*>(d_)); })) return;
    glint::pixels_draw(w, h, format, type, pixels, true);
}

// Bitmap rasterization (section 3.7): set bits become fragments of the raster colour, then the
// raster position advances by (xmove, ymove).
void glint::unpack_bitmap(uint32_t w, uint32_t h, const uint8_t* src, uint8_t* out) {
    const GlContext& g = ctx();
    const size_t row_bits = g.unpack_row_len ? g.unpack_row_len : w;
    const size_t align = g.unpack_align ? g.unpack_align : 1u;
    const size_t stride = (row_bits + 7u) / 8u, row_bytes = (stride + align - 1u) / align * align;
    for (uint32_t y = 0; y < h; ++y) {
        const uint8_t* row = src + (g.unpack_skip_rows + y) * row_bytes;
        for (uint32_t x = 0; x < w; ++x) {
            const size_t bit = g.unpack_skip_px + x;
            const uint8_t b = row[bit >> 3];
            out[size_t{y} * w + x] = g.unpack_lsb ? (b >> (bit & 7u)) & 1u : (b >> (7u - (bit & 7u))) & 1u;
        }
    }
}

// Draws an unpacked bitmap (one byte per pixel) at the raster position and advances it
void glint::bitmap_exec(uint32_t w, uint32_t h, const float* om, const uint8_t* bits) {
    GlContext& g = ctx();
    if (g.in_begin || draw_invalid()) return set_err(GL_INVALID_OPERATION);
    if (!fb_draw_ok() || !g.raster_valid) return;
    if (!fb_raster(GL_BITMAP_TOKEN) && fb_raster_ok() && w && h && bits && g.glsl) {
        gpu::Vec<uint32_t> img;
        if (!img.resize(size_t{w} * h)) return set_err(GL_OUT_OF_MEMORY);
        for (size_t i = 0; i < size_t{w} * h; ++i) img[i] = bits[i] ? 0xff000000u : 0u;
        // floor(raster - origin) (section 3.7); the epsilon absorbs transform rounding of integral positions
        constexpr float kEps = 1.0f / 1024.0f;
        const float x0 = gpu::fmath::floor(g.raster_pos[0] + kEps - om[0]);
        const float y0 = gpu::fmath::floor(g.raster_pos[1] + kEps - om[1]);
        if (!glsl_draw_image(PixDraw::kBitmap, img.data(), w, h, x0, y0, x0 + w, y0 + h))
            return set_err(GL_OUT_OF_MEMORY);
    }
    g.raster_pos[0] += om[2];
    g.raster_pos[1] += om[3];
}

void glBitmap(GLsizei w, GLsizei h, GLfloat xorig, GLfloat yorig, GLfloat xmove, GLfloat ymove,
              const GLubyte* bitmap) {
    if (core_rejects()) return;
    GlContext& g = ctx();
    if (w < 0 || h < 0) return set_err(GL_INVALID_VALUE);
    const uint32_t uw = static_cast<uint32_t>(w), uh = static_cast<uint32_t>(h);
    const void* src = bitmap;
    if (!px_buffer_ptr(false, GL_COLOR_INDEX, GL_BITMAP, w, h, 0, src)) return;
    bitmap = static_cast<const GLubyte*>(src);
    // Unpacked with the current pixel store state, so a display list keeps the bits of compile time
    auto* bits = static_cast<uint8_t*>(bitmap && uw && uh ? usr::malloc(size_t{uw} * uh) : nullptr);
    if (bitmap && uw && uh && !bits) return set_err(GL_OUT_OF_MEMORY);
    if (bits) unpack_bitmap(uw, uh, bitmap, bits);
    const float om[4] = {xorig, yorig, xmove, ymove};
    if (g.rec_list_id) {
        DlOp op{DlOpKind::kBitmap, uw, {xorig, yorig, xmove, ymove}, uh, bits};
        const bool only = dl_record(op);
        if (!g.rec_failed) {
            if (!only) bitmap_exec(uw, uh, om, bits); // the list owns bits
            return;
        }
        if (only) return usr::free(bits);
    }
    bitmap_exec(uw, uh, om, bits);
    usr::free(bits);
}

// Pixel maps (GL 2.1 section 3.6.3)
namespace {

bool index_map(GLenum map) { return map == GL_PIXEL_MAP_I_TO_I || map == GL_PIXEL_MAP_S_TO_S; }

DynArray<float>* pixel_map(GLenum map) {
    if (map < GL_PIXEL_MAP_I_TO_I || map > GL_PIXEL_MAP_A_TO_A) return set_err(GL_INVALID_ENUM), nullptr;
    return &ctx().pixel_maps[map - GL_PIXEL_MAP_I_TO_I];
}

// Converts one value of the given type: index maps keep integers, colour maps normalize (table 2.9)
template <typename T> void pixel_map_set(GLenum map, GLsizei mapsize, const T* values, float max) {
    DynArray<float>* m = pixel_map(map);
    if (!m) return;
    const bool from_index = map <= GL_PIXEL_MAP_I_TO_A;
    if (mapsize < 1 || static_cast<size_t>(mapsize) > kMaxPixelMapTable ||
        (from_index && (mapsize & (mapsize - 1)))) return set_err(GL_INVALID_VALUE);
    if (!values) return;
    if (!m->resize(static_cast<size_t>(mapsize))) return set_err(GL_OUT_OF_MEMORY);
    for (GLsizei i = 0; i < mapsize; ++i) {
        const float v = static_cast<float>(values[i]);
        (*m)[i] = index_map(map) || max == 0.0f ? v : v / max;
    }
}

template <typename T> void pixel_map_get(GLenum map, T* values, double max) {
    DynArray<float>* m = pixel_map(map);
    if (!m || !values) return;
    if (!m->count) {
        values[0] = 0;
        return;
    }
    for (size_t i = 0; i < m->count; ++i) {
        const float v = (*m)[i];
        if (max == 0.0f) values[i] = static_cast<T>(v);
        else if (index_map(map)) values[i] = static_cast<T>(v < 0.0f ? 0.0f : v);
        else values[i] = static_cast<T>(static_cast<double>(v < 0.0f ? 0.0f : v > 1.0f ? 1.0f : v) * max + 0.5);
    }
}

} // namespace

float glint::pixel_map_index(GLenum map, int64_t index) {
    const DynArray<float>& m = ctx().pixel_maps[map - GL_PIXEL_MAP_I_TO_I];
    return m.count ? m[static_cast<size_t>(index) & (m.count - 1u)] : 0.0f;
}

float glint::pixel_map_color(GLenum map, float c) {
    const DynArray<float>& m = ctx().pixel_maps[map - GL_PIXEL_MAP_I_TO_I];
    if (!m.count) return 0.0f;
    const float x = (c < 0.0f ? 0.0f : c > 1.0f ? 1.0f : c) * static_cast<float>(m.count - 1u) + 0.5f;
    return m[static_cast<size_t>(x)];
}

size_t glint::pixel_map_size(GLenum map) {
    const DynArray<float>& m = ctx().pixel_maps[map - GL_PIXEL_MAP_I_TO_I];
    return m.count ? m.count : 1u;
}

// Pixel map values come from client memory or the pixel unpack buffer, queries go to client memory or the pixel
// pack buffer (ARB_pixel_buffer_object)
template <typename T, typename F>
static void pixel_map_unpack(GLenum map, GLsizei mapsize, const T* values, float scale, const F& self) {
    const size_t n = mapsize > 0 ? static_cast<size_t>(mapsize) : 0u;
    const void* src = values;
    const UnpackSource us(uint64_t{n} * sizeof(T), sizeof(T), src);
    if (!us.ok) return;
    values = static_cast<const T*>(src);
    if (gl_compile_data(values, n * sizeof(T), [=](const void* v) {
            const void* none = nullptr;
            const UnpackSource no_pbo(GL_RGBA, GL_UNSIGNED_BYTE, 0, 0, 0, none, false); // the list holds the values
            self(map, mapsize, static_cast<const T*>(v));
        })) return;
    pixel_map_set(map, mapsize, values, scale);
}

template <typename T> static void pixel_map_pack(GLenum map, T* values, double scale) {
    if (begin_reject()) return;
    if (map >= GL_PIXEL_MAP_I_TO_I && map <= GL_PIXEL_MAP_A_TO_A) {
        const void* dst = values;
        if (!px_buffer_range(true, uint64_t{pixel_map_size(map)} * sizeof(T), sizeof(T), dst)) return;
        values = static_cast<T*>(const_cast<void*>(dst));
        px_buffer_written();
    }
    pixel_map_get(map, values, scale);
}

void glPixelMapfv(GLenum map, GLsizei mapsize, const GLfloat* values) {
    if (core_rejects()) return;
    pixel_map_unpack(map, mapsize, values, 0.0f, glPixelMapfv);
}
void glPixelMapuiv(GLenum map, GLsizei mapsize, const GLuint* values) {
    if (core_rejects()) return;
    pixel_map_unpack(map, mapsize, values, 4294967295.0f, glPixelMapuiv);
}
void glPixelMapusv(GLenum map, GLsizei mapsize, const GLushort* values) {
    if (core_rejects()) return;
    pixel_map_unpack(map, mapsize, values, 65535.0f, glPixelMapusv);
}
void glGetPixelMapfv(GLenum map, GLfloat* values) { if (core_rejects()) return; pixel_map_pack(map, values, 0.0f); }
void glGetPixelMapuiv(GLenum map, GLuint* values) { if (core_rejects()) return; pixel_map_pack(map, values, 4294967295.0); }
void glGetPixelMapusv(GLenum map, GLushort* values) { if (core_rejects()) return; pixel_map_pack(map, values, 65535.0f); }

// Element size of a pixel type: the whole pixel for packed types, one bit's byte for GL_BITMAP, 0 if unknown
uint32_t glint::px_elem_bytes(GLenum type) {
    if (const Packed* pk = packed(type)) return pk->bytes;
    if (const uint32_t n = ds_bytes(type)) return n;
    return type == GL_BITMAP ? 1u : type_bytes(type);
}

// Bytes from an image's pointer past the last byte a pack or unpack transfer accesses (GL 2.1 sections 3.6.4,
// 4.3.2); d = 0 for 1D and 2D images, which ignore the 3D unpack state. 64-bit, so no image wraps on 32-bit hosts.
uint64_t glint::image_bytes(bool pack, GLsizei w, GLsizei h, GLsizei d, GLenum format, GLenum type) {
    if (w <= 0 || h <= 0 || d < 0) return 0u;
    const GlContext& g = ctx();
    const bool is3d = d > 0;
    const uint64_t align = (pack ? g.pack_align : g.unpack_align) ? (pack ? g.pack_align : g.unpack_align) : 1u;
    const uint64_t row_len = pack ? g.pack_row_len : g.unpack_row_len;
    const uint64_t skip_px = pack ? g.pack_skip_px : g.unpack_skip_px, skip_rows = pack ? g.pack_skip_rows : g.unpack_skip_rows;
    const uint64_t row_px = row_len ? row_len : static_cast<uint64_t>(w);
    const uint64_t ih = pack ? g.pack_img_height : g.unpack_img_height;
    const uint64_t img_rows = is3d && ih ? ih : static_cast<uint64_t>(h);
    const uint64_t imgs = is3d ? (pack ? g.pack_skip_imgs : g.unpack_skip_imgs) + static_cast<uint64_t>(d) - 1u : 0u;
    uint64_t stride, last;
    // Alignments are powers of two (glPixelStore), so masks replace 64-bit divisions
    if (type == GL_BITMAP) {
        stride = ((row_px + 7u) / 8u + align - 1u) & ~(align - 1u);
        last = (skip_px + static_cast<uint64_t>(w) + 7u) / 8u;
    } else {
        const uint64_t bpp = format == GL_COLOR_INDEX ? type_bytes(type) : px_bytes(format, type);
        const uint64_t elem = px_elem_bytes(type);
        if (!bpp) return 0u;
        stride = elem >= align ? row_px * bpp : (row_px * bpp + align - 1u) & ~(align - 1u);
        last = (skip_px + static_cast<uint64_t>(w)) * bpp;
    }
    return (imgs * img_rows + skip_rows + static_cast<uint64_t>(h) - 1u) * stride + last;
}

bool glint::index_image_rgba(GLsizei w, GLsizei h, GLsizei d, GLenum type, const void* pixels, DynArray<float>& out) {
    const bool bitmap = type == GL_BITMAP;
    if (!bitmap && !type_bytes(type)) return set_err(packed(type) ? GL_INVALID_OPERATION : GL_INVALID_ENUM), false;
    if (bitmap && d > 1) return set_err(GL_INVALID_ENUM), false;
    if (w < 0 || h < 0 || d < 0) return set_err(GL_INVALID_VALUE), false;
    const size_t uw = static_cast<size_t>(w), uh = static_cast<size_t>(h), ud = d ? static_cast<size_t>(d) : 1u;
    if (!pixels || !uw || !uh) return true;
    if (!out.resize(uw * uh * ud * 4u)) return set_err(GL_OUT_OF_MEMORY), false;
    if (bitmap) {
        DynArray<uint8_t> bits{};
        if (!bits.resize(uw * uh)) return set_err(GL_OUT_OF_MEMORY), false;
        unpack_bitmap(static_cast<uint32_t>(w), static_cast<uint32_t>(h), static_cast<const uint8_t*>(pixels), bits.data);
        for (size_t i = 0; i < uw * uh; ++i) index_rgba(bits[i], &out[i * 4u]);
        bits.release();
        return true;
    }
    // Index rows under the unpack state; 3D images follow at GL_UNPACK_IMAGE_HEIGHT rows
    const GlContext& g = ctx();
    const size_t bpp = type_bytes(type), align = g.unpack_align ? g.unpack_align : 1u;
    const size_t row_px = g.unpack_row_len ? g.unpack_row_len : uw;
    const size_t stride = bpp >= align ? row_px * bpp : (row_px * bpp + align - 1u) / align * align;
    const size_t img_rows = d && g.unpack_img_height ? g.unpack_img_height : uh, skip_img = d ? g.unpack_skip_imgs : 0u;
    const auto* src = static_cast<const uint8_t*>(pixels);
    float* o = out.data;
    for (size_t z = 0; z < ud; ++z)
        for (size_t y = 0; y < uh; ++y) {
            const uint8_t* p = src + ((skip_img + z) * img_rows + g.unpack_skip_rows + y) * stride + g.unpack_skip_px * bpp;
            for (size_t x = 0; x < uw; ++x, p += bpp, o += 4) index_rgba(px_index(type, p), o);
        }
    return true;
}

// --- Accumulation buffer (GL 2.1 section 4.2.4) ---------------------------------------------------------
// The window's accumulation buffer lives in client memory as in Mesa (main/accum.c maps the buffers):
// colour reads and the GL_RETURN image go through the pipe.

namespace {

// Scissor box within the window, bottom-up; false if empty
bool accum_rect(int32_t r[4]) {
    const GlContext& g = ctx();
    int32_t x0 = 0, y0 = 0, x1 = static_cast<int32_t>(g.win_w), y1 = static_cast<int32_t>(g.win_h);
    if (g.scissor_en) {
        const int32_t sx = g.sc_gl[0], sy = g.sc_gl[1];
        x0 = sx > x0 ? sx : x0, y0 = sy > y0 ? sy : y0;
        x1 = sx + g.sc_gl[2] < x1 ? sx + g.sc_gl[2] : x1, y1 = sy + g.sc_gl[3] < y1 ? sy + g.sc_gl[3] : y1;
    }
    r[0] = x0, r[1] = y0, r[2] = x1 - x0, r[3] = y1 - y0;
    return r[2] > 0 && r[3] > 0;
}

bool accum_alloc() {
    GlContext& g = ctx();
    const size_t n = size_t{g.win_w} * g.win_h * 4u;
    if (g.accum.count == n) return true;
    if (!g.accum.resize(n)) return set_err(GL_OUT_OF_MEMORY), false;
    return true; // resize zero-fills
}

} // namespace

void glint::accum_clear() {
    GlContext& g = ctx();
    int32_t r[4];
    if (g.bound_fbo || !accum_rect(r) || !accum_alloc()) return;
    for (int32_t y = 0; y < r[3]; ++y) {
        float* row = g.accum.data + (size_t(r[1] + y) * g.win_w + size_t(r[0])) * 4u;
        for (int32_t x = 0; x < r[2]; ++x)
            for (uint32_t c = 0; c < 4; ++c) row[x * 4 + c] = g.clear_accum[c];
    }
}

void glAccum(GLenum op, GLfloat value) {
    if (core_rejects()) return;
    if (gl_compile([=] { glAccum(op, value); })) return;
    GlContext& g = ctx();
    if (begin_reject()) return;
    if (op != GL_ACCUM && op != GL_LOAD && op != GL_RETURN && op != GL_MULT && op != GL_ADD)
        return set_err(GL_INVALID_ENUM);
    // Framebuffer objects have no accumulation buffer
    if (g.bound_fbo || (op != GL_RETURN && g.read_fbo)) return set_err(GL_INVALID_OPERATION);
    int32_t r[4];
    if (!g.ready || !accum_rect(r) || !accum_alloc()) return;
    const size_t w = static_cast<size_t>(r[2]), h = static_cast<size_t>(r[3]);
    auto row = [&](size_t y) { return g.accum.data + ((size_t(r[1]) + y) * g.win_w + size_t(r[0])) * 4u; };
    if (op == GL_MULT || op == GL_ADD) {
        for (size_t y = 0; y < h; ++y) {
            float* a = row(y);
            for (size_t i = 0; i < w * 4u; ++i) a[i] = op == GL_MULT ? a[i] * value : a[i] + value;
        }
        return;
    }
    gpu::Vec<float> c;
    if (!c.resize(w * h * 4u)) return set_err(GL_OUT_OF_MEMORY);
    if (op != GL_RETURN) {
        // The read buffer's colours, scaled into the accumulation buffer
        raw_read(r[0], r[1], r[2], r[3], GL_RGBA, GL_FLOAT, c.data());
        for (size_t y = 0; y < h; ++y) {
            float* a = row(y);
            const float* s = c.data() + y * w * 4u;
            for (size_t i = 0; i < w * 4u; ++i) a[i] = op == GL_LOAD ? s[i] * value : a[i] + s[i] * value;
        }
        return;
    }
    // GL_RETURN: value * A clamped to [0, 1] into the draw buffers, with only scissor and colour masks applying
    gpu::Vec<uint32_t> img;
    if (!img.resize(w * h)) return set_err(GL_OUT_OF_MEMORY);
    for (size_t y = 0; y < h; ++y) {
        const float* a = row(y);
        for (size_t x = 0; x < w; ++x) {
            const float* p = a + x * 4u;
            img[y * w + x] = to8(p[3] * value) << 24 | to8(p[0] * value) << 16 | to8(p[1] * value) << 8 |
                             to8(p[2] * value);
        }
    }
    if (!fb_raster_ok() || !g.glsl) return;
    const float x0 = static_cast<float>(r[0]), y0 = static_cast<float>(r[1]);
    if (!glsl_draw_image(PixDraw::kRaw, img.data(), static_cast<uint32_t>(w), static_cast<uint32_t>(h), x0, y0,
                         x0 + static_cast<float>(w), y0 + static_cast<float>(h)))
        set_err(GL_OUT_OF_MEMORY);
}
