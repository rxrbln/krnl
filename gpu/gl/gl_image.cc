// Texture image commands by object name: GL_ARB_clear_texture, GL_ARB_copy_image, GL_ARB_get_texture_sub_image,
// GL_ARB_invalidate_subdata
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "gl/gl_int.h"
#include "core/util/bc.h"

uint32_t max_tex_size();
uint32_t max_tex_3d_size();

namespace glint {

using abi::PipeFmt;

GlTexture* user_tex(GLuint name) {
    GlTexture* t = name && name < kDefTex ? find_tex(ctx(), name) : nullptr;
    return t && t->allocated && t->target ? t : nullptr;
}

PipeFmt raw_bits_fmt(uint32_t bytes) {
    return bytes == 1u ? PipeFmt::kR8Uint : bytes == 2u ? PipeFmt::kR16Uint : bytes == 8u ? PipeFmt::kR32G32Uint
         : bytes == 16u ? PipeFmt::kR32G32B32A32Uint : PipeFmt::kR32Uint;
}

void raw_comps(uint32_t bytes, const uint32_t* texel, uint32_t out[4]) {
    const uint32_t words = bytes > 4u ? bytes / 4u : 1u;
    for (uint32_t i = 0; i < 4u; ++i) out[i] = i < words ? texel[i] : 0u;
    if (bytes < 4u) { // the texel is the first bytes in memory
        const auto* b = reinterpret_cast<const uint8_t*>(texel);
        out[0] = bytes == 1u ? b[0] : b[0] | uint32_t{b[1]} << 8;
    }
}

namespace {

enum : uint8_t { kImgKnown = 1u << 0, kImgRaw = 1u << 1, kImgClasses = 1u << 2 };

uint8_t image_caps() {
    GlContext& g = ctx();
    if (!fbo_direct(g) || !g.ready) return 0u;
    if (g.image_caps) return g.image_caps;
    bool raw = integer_ok(), same = raw;
    GLenum ifmt, cls;
    uint32_t bytes[8] = {}; // texel size of each uncompressed class
    for (uint32_t i = 0; raw && view_class_row(i, ifmt, cls); ++i) {
        if (cls < GL_VIEW_CLASS_128_BITS || cls > GL_VIEW_CLASS_8_BITS) continue;
        const uint32_t n = texel_bytes(store_fmt(base_internal_format(static_cast<GLint>(ifmt)), color_fmt(ifmt)));
        const uint32_t need = abi::kFmtCapRender | (tex_ms_ok() ? uint32_t{abi::kFmtCapMultisample} : 0u);
        raw = (glsl_fmt_caps(raw_bits_fmt(n), 0u) & need) == need;
        uint32_t& c = bytes[cls - GL_VIEW_CLASS_128_BITS];
        same &= !c || c == n;
        c = n;
    }
    return g.image_caps = static_cast<uint8_t>(kImgKnown | (raw ? kImgRaw : 0u) | (raw && same ? kImgClasses : 0u));
}

} // namespace

// With the component order that all 32-bit formats share
bool view_ok() {
    if (!classes_ok()) return false;
    const uint32_t need = abi::kFmtCapRender | abi::kFmtCapBlend | abi::kFmtCapFilter | (tex_ms_ok() ? uint32_t{abi::kFmtCapMultisample} : 0u);
    return (glsl_fmt_caps(PipeFmt::kR8G8B8A8Unorm, 0u) & need) == need && (!srgb_ok() || (glsl_fmt_caps(PipeFmt::kR8G8B8A8Srgb, 0u) & need) == need);
}
bool raw_images_ok() { return image_caps() & kImgRaw; }
bool classes_ok() { return image_caps() & kImgClasses; }

// Image of a level (of a cube map face), layers as its depth
static bool image_box(const GlTexture& t, uint32_t level, uint32_t face, TexBox& b) {
    TexPlace at;
    if (const GlCompImage* im = comp_find(t, level, face)) return b = {im->w, im->h, im->d}, true;
    if (!tex_place(t, level, face, at)) return false;
    return b = {at.w, at.h, at.d}, true;
}

bool level_box(const GlTexture& t, uint32_t level, TexBox& b) {
    if (t.target != GL_TEXTURE_CUBE_MAP) return level < 32u && image_box(t, level, kCubeFaces, b);
    for (uint32_t f = 0; f < kCubeFaces && level < 32u; ++f)
        if (image_box(t, level, f, b)) return b.d = kCubeFaces, true;
    return false;
}

// Layers of 1D arrays are rows to the API and slices to the pipe
bool TexRegion::fit(const GlTexture& t, TexBox b) {
    if (t.target == GL_TEXTURE_1D_ARRAY) {
        if (z != 0 || d < 0 || d > 1) return false;
        z = y, y = 0;
        if (d) d = h, h = 1;
    }
    auto in = [](GLint at, GLsizei n, uint32_t size) { return at >= 0 && n >= 0 && int64_t{at} + n <= size; };
    return in(x, w, b.w) && in(y, h, b.h) && in(z, d, b.d);
}

} // namespace glint

using namespace glint;

namespace {

uint32_t max_level(uint32_t k) {
    if (k == kTgtRect || k == kTgtBuffer || tgt_ms(k)) return 0u;
    const uint32_t size = k == kTgt3D ? max_tex_3d_size() : k == kTgtCube || k == kTgtCubeArray ? max_cube_size() : max_tex_size();
    uint32_t n = 0;
    while (size >> (n + 1u)) ++n;
    return n;
}
bool level_ok(const GlTexture& t, GLint level) { return level >= 0 && static_cast<uint32_t>(level) <= max_level(tex_tgt(t.target)); }

bool compressed(const GlTexture& t, uint32_t level, uint32_t slice) {
    return comp_find(t, level, t.target == GL_TEXTURE_CUBE_MAP ? slice : kCubeFaces) != nullptr;
}

// One slice of an uncompressed level
struct Slice {
    uint32_t handle, level, layer;
    PipeFmt fmt;
};
bool slice_at(const GlTexture& t, uint32_t level, uint32_t z, Slice& s) {
    const bool cube = t.target == GL_TEXTURE_CUBE_MAP;
    TexPlace at;
    if (!tex_place(t, level, cube ? z : kCubeFaces, at)) return false;
    return s = {at.handle, at.level, at.first + (cube && at.stored ? 0u : z), at.fmt}, true;
}

// Before its stored texels are accessed, and after they changed
void sync_texels(GlTexture& t) {
    flush_tris();
    tex_resolve(t);
}
void texels_changed(GlTexture& t) {
    state_changed(kSgTexObj);
    ctx().state_dirty = true;
    tex_changed(t);
}

// --- GL_ARB_clear_texture ---

void clear_image(GLuint texture, GLint level, const TexRegion* sub, GLenum format, GLenum type, const void* data) {
    if (begin_reject()) return;
    GlTexture* t = raw_images_ok() ? user_tex(texture) : nullptr;
    TexBox b;
    if (!t || t->target == GL_TEXTURE_BUFFER || level < 0 || !level_box(*t, static_cast<uint32_t>(level), b))
        return set_err(GL_INVALID_OPERATION);
    const uint32_t l = static_cast<uint32_t>(level);
    TexRegion r{0, 0, 0, static_cast<GLsizei>(b.w), static_cast<GLsizei>(b.h), static_cast<GLsizei>(b.d)};
    if (sub && !(r = *sub).fit(*t, b)) return set_err(GL_INVALID_OPERATION);
    for (GLint z = r.z; z < r.z + r.d; ++z) // every face of a cube map has an image, none is compressed
        if (Slice s; compressed(*t, l, static_cast<uint32_t>(z)) || !slice_at(*t, l, static_cast<uint32_t>(z), s)) return set_err(GL_INVALID_OPERATION);
    if (const GLenum e = px_error(format, type)) return set_err(e);
    const bool depth = depth_base(t->base_fmt), ints = int_fmt(t->ifmt) != PipeFmt::kNone;
    if (depth ? format != t->base_fmt : depth_base(format) || format == GL_COLOR_INDEX || int_pixels(format) != ints)
        return set_err(GL_INVALID_OPERATION);
    if (!r.w || !r.h || !r.d) return;
    constexpr uint32_t kZeros[4] = {};
    if (!data) {
        data = kZeros;
        if (!depth) format = ints ? GL_RGBA_INTEGER : GL_RGBA, type = ints ? GL_INT : GL_FLOAT;
    }
    sync_texels(*t);
    const uint32_t rect[4] = {static_cast<uint32_t>(r.x), static_cast<uint32_t>(r.y), static_cast<uint32_t>(r.w), static_cast<uint32_t>(r.h)};
    with_packed_transfer([&] {
        for (uint32_t z = static_cast<uint32_t>(r.z), end = z + static_cast<uint32_t>(r.d); z < end; ++z) {
            Slice s;
            uint32_t texel[4] = {};
            if (!slice_at(*t, l, z, s)) continue;
            glsl_texel(*t, t->target == GL_TEXTURE_CUBE_MAP ? t->face_ifmt[z] : t->ifmt, s.fmt, format, type, data, texel);
            glsl_clear_rect(s.handle, s.level, s.layer, s.fmt, rect, texel);
        }
    });
    texels_changed(*t);
}

// --- GL_ARB_get_texture_sub_image ---

// The texture of a region query, whose level may lack an image; null after an error
GlTexture* query_tex(GLuint texture, GLint level, TexRegion& r, GLsizei size) {
    GlTexture* t = has_glsl(ctx()) ? user_tex(texture) : nullptr;
    if (!t || t->target == GL_TEXTURE_BUFFER || tgt_ms(tex_tgt(t->target))) return set_err(GL_INVALID_OPERATION), nullptr;
    if (!level_ok(*t, level)) return set_err(GL_INVALID_VALUE), nullptr;
    const uint32_t base = t->base_level > 0 && t->base_level < 32 ? static_cast<uint32_t>(t->base_level) : 0u;
    if (t->target == GL_TEXTURE_CUBE_MAP && !(t->pipe_defined >> base & 1u)) return set_err(GL_INVALID_OPERATION), nullptr;
    TexBox b{};
    if (!level_box(*t, static_cast<uint32_t>(level), b)) b = {0u, 0u, 1u};
    if (!r.fit(*t, b) || size < 0) return set_err(GL_INVALID_VALUE), nullptr;
    return t;
}

void get_sub_image(GLuint texture, GLint level, TexRegion r, GLenum format, GLenum type, GLsizei size, void* pixels) {
    if (begin_reject()) return;
    const TexRegion api = r;
    GlTexture* t = query_tex(texture, level, r, size);
    if (!t) return;
    if (const GLenum e = format == GL_STENCIL_INDEX && !stencil_tex_ok() ? GL_INVALID_ENUM : px_error(format, type)) return set_err(e);
    if (!r.w || !r.h || !r.d) return;
    if (!read_agrees(t->base_fmt, format) || int_pixels(format) != (int_fmt(t->ifmt) != PipeFmt::kNone))
        return set_err(GL_INVALID_OPERATION);
    const bool stacked = tex_stacked(*t) || t->target == GL_TEXTURE_CUBE_MAP;
    const GLsizei images = stacked ? api.d : 0;
    const void* p = pixels;
    if (image_bytes(true, api.w, api.h, images, format, type) > static_cast<uint64_t>(size)) return set_err(GL_INVALID_OPERATION);
    if (!px_buffer_ptr(true, format, type, api.w, api.h, images, p) || !p) return;
    GlContext& g = ctx();
    const size_t bpp = px_bytes(format, type), align = g.pack_align ? g.pack_align : 1u;
    const size_t stride = ((g.pack_row_len ? g.pack_row_len : static_cast<size_t>(r.w)) * bpp + align - 1u) & ~(align - 1u);
    const size_t image = !stacked ? stride : stride * (g.pack_img_height ? g.pack_img_height : static_cast<size_t>(r.h));
    auto* dst = static_cast<uint8_t*>(const_cast<void*>(p)) + (stacked ? g.pack_skip_imgs * image : 0u);
    const uint32_t l = static_cast<uint32_t>(level), x = static_cast<uint32_t>(r.x), y = static_cast<uint32_t>(r.y);
    const uint32_t w = static_cast<uint32_t>(r.w), h = static_cast<uint32_t>(r.h);
    const bool cube = t->target == GL_TEXTURE_CUBE_MAP;
    for (uint32_t z = static_cast<uint32_t>(r.z), end = z + static_cast<uint32_t>(r.d); z < end; ++z, dst += image) {
        const uint32_t face = cube ? z : kCubeFaces;
        if (const GlCompImage* im = comp_find(*t, l, face)) {
            read_comp_slice(comp_layer(*im, cube ? 0u : z), x, y, w, h, format, type, dst, stride, bpp);
            continue;
        }
        TexPlace at;
        if (tex_place(*t, l, face, at)) read_tex_slice(g, *t, l, z, w, h, format, type, dst, stride, bpp, at.stored ? at.handle : 0u, x, y);
    }
    px_buffer_written();
}

// Compressed images keep their blocks on the CPU, 4x4 texels each
bool blocks_aligned(const TexRegion& r, const TexBox& b) {
    auto ok = [](GLint at, GLsizei n, uint32_t size) { return !(at & 3) && (!(n & 3) || static_cast<uint32_t>(at + n) == size); };
    return ok(r.x, r.w, b.w) && ok(r.y, r.h, b.h);
}
uint32_t blocks(uint32_t texels) { return (texels + 3u) / 4u; }
uint8_t* block_at(const GlCompImage& im, uint32_t x, uint32_t y) {
    const uint32_t bb = gpu::bc::block_bytes(im.fmt);
    return im.blocks + size_t{y / 4u} * blocks(im.w) * bb + size_t{x / 4u} * bb;
}

// --- GL_ARB_copy_image ---

// Source or destination image: texels are stored as fmt, those of renderbuffers may have more components than raw
struct Side {
    GlTexture* t;
    uint32_t handle, level, samples;
    GLenum ifmt;
    TexBox b;
    PipeFmt fmt, raw, comp;

    const GlCompImage* blocks_of(uint32_t z) const { return comp_find(*t, level, t->target == GL_TEXTURE_CUBE_MAP ? z : kCubeFaces); }
    bool slice(uint32_t z, Slice& s) const { return t ? slice_at(*t, level, z, s) : (s = {handle, 0u, 0u, fmt}, true); }
};

bool copy_side(GLuint name, GLenum target, GLint level, GLint z, GLsizei d, Side& s) {
    s = {};
    if (!name) return set_err(GL_INVALID_VALUE), false;
    if (target == GL_RENDERBUFFER) {
        const GlRbo* r = find_rbo(ctx(), name);
        if (!r) return set_err(GL_INVALID_VALUE), false;
        if (!r->created || !r->handle) return set_err(GL_INVALID_OPERATION), false;
        if (level) return set_err(GL_INVALID_VALUE), false;
        s.handle = r->handle, s.ifmt = r->ifmt, s.samples = r->samples, s.b = {r->width, r->height, 1u};
        s.fmt = r->fmt, s.raw = store_fmt(r->base, r->fmt);
        return true;
    }
    const uint32_t k = tex_tgt(target);
    if (k == kTgtCount || k == kTgtBuffer || !tgt_ok(k)) return set_err(GL_INVALID_ENUM), false;
    GlTexture* t = name < kDefTex ? find_tex(ctx(), name) : nullptr;
    if (!t || !t->allocated) return set_err(GL_INVALID_VALUE), false;
    if (!t->target) return set_err(GL_INVALID_OPERATION), false; // only a name so far
    // Complete apart from the filter rules of integer formats
    GlSampling f = *t;
    f.mag_filter = GL_NEAREST;
    f.min_filter = f.min_filter == GL_NEAREST || f.min_filter == GL_LINEAR ? GL_NEAREST : GL_NEAREST_MIPMAP_NEAREST;
    if (!glsl_tex_complete(*t, f)) return set_err(GL_INVALID_OPERATION), false;
    if (t->target != target) return set_err(GL_INVALID_ENUM), false;
    s.t = t, s.level = static_cast<uint32_t>(level), s.samples = t->samples;
    if (level < 0 || !level_box(*t, s.level, s.b)) return set_err(GL_INVALID_VALUE), false;
    const bool cube = k == kTgtCube;
    if (cube && (z < 0 || z >= static_cast<GLint>(kCubeFaces))) return set_err(GL_INVALID_VALUE), false;
    for (GLint i = z; cube && i < z + d; ++i)
        if (TexBox face; i >= static_cast<GLint>(kCubeFaces) || !image_box(*t, s.level, static_cast<uint32_t>(i), face)) return set_err(GL_INVALID_VALUE), false;
    s.ifmt = cube ? t->face_ifmt[z] : t->ifmt;
    if (const GlCompImage* im = s.blocks_of(cube ? static_cast<uint32_t>(z) : 0u)) return s.comp = im->fmt, s.ifmt = im->ifmt, true;
    Slice at;
    if (slice_at(*t, s.level, cube ? static_cast<uint32_t>(z) : 0u, at)) s.fmt = s.raw = at.fmt;
    return true;
}

bool compatible(const Side& a, const Side& b) {
    const GLenum ca = view_class(a.ifmt), cb = view_class(b.ifmt);
    const bool xa = a.comp != PipeFmt::kNone, xb = b.comp != PipeFmt::kNone;
    if (a.ifmt == b.ifmt || (ca != GL_NONE && ca == cb)) return xa == xb;
    if (xa == xb) return false;
    const uint32_t bytes = gpu::bc::block_bytes(xa ? a.comp : b.comp);
    return (xa ? cb : ca) == (bytes == 16u ? GL_VIEW_CLASS_128_BITS : GL_VIEW_CLASS_64_BITS);
}

// Releases the scratch image of a copy
struct Scratch {
    uint32_t handle = 0u;
    Scratch() = default;
    Scratch(const Scratch&) = delete;
    Scratch& operator=(const Scratch&) = delete;
    ~Scratch() { gem_free(handle); }
    bool make(uint32_t w, uint32_t h, PipeFmt fmt, uint32_t samples) {
        abi::DrmReq r{};
        r.op = static_cast<uint32_t>(abi::DrmOp::kGemCreate), r.flags = abi::kGemFlagTexture;
        r.width = w, r.height = h, r.depth = r.levels = 1u, r.pitch = samples;
        r.fmt = static_cast<uint32_t>(fmt), r.target = static_cast<uint32_t>(abi::PipeTexTarget::k2D);
        abi::DrmResp resp{};
        flush_tris();
        flush_cs();
        handle = drm_call(r, &resp) ? resp.handle : 0u;
        return handle != 0u || (set_err(GL_OUT_OF_MEMORY), false);
    }
};

struct Rect {
    uint32_t x, y, w, h;
};

void blit(const Slice& s, uint32_t sx, uint32_t sy, const Slice& d, const Rect& to, PipeFmt sv, PipeFmt dv) {
    const int32_t w = static_cast<int32_t>(to.w), h = static_cast<int32_t>(to.h), x = static_cast<int32_t>(sx), y = static_cast<int32_t>(sy);
    const int32_t dx = static_cast<int32_t>(to.x), dy = static_cast<int32_t>(to.y);
    const int32_t a[4] = {dx, dy, dx + w, dy + h}, b[4] = {x, y, x + w, y + h};
    const uint32_t clip[4] = {to.x, to.y, to.w, to.h}, mask = fmt_is_ds(s.fmt) ? abi::kPipeBlitDepth | abi::kPipeBlitStencil : abi::kPipeBlitColor;
    glsl_blit(d.handle, d.level, s.handle, s.level, a, b, clip, mask, false, d.layer, s.layer, dv, sv);
}

// The texels of s as those of the format class of d; renderbuffers convert to and from their own components
void copy_texels(Slice s, PipeFmt sraw, uint32_t sx, uint32_t sy, const Slice& d, PipeFmt draw, const Rect& to, uint32_t samples) {
    const bool depth = fmt_is_ds(s.fmt), same = s.handle == d.handle && s.level == d.level && s.layer == d.layer;
    const Rect all{0u, 0u, to.w, to.h};
    Scratch in, out;
    if (depth) {
        if (same && !in.make(to.w, to.h, s.fmt, samples)) return;
        const Slice tmp{in.handle, 0u, 0u, s.fmt};
        if (same) blit(s, sx, sy, tmp, all, PipeFmt::kNone, PipeFmt::kNone), s = tmp, sx = sy = 0u;
        return blit(s, sx, sy, d, to, PipeFmt::kNone, PipeFmt::kNone);
    }
    const PipeFmt bits = raw_bits_fmt(texel_bytes(sraw));
    if (s.fmt != sraw || same) {
        const bool conv = s.fmt != sraw;
        if (!in.make(to.w, to.h, conv ? sraw : bits, samples)) return;
        const Slice tmp{in.handle, 0u, 0u, conv ? sraw : bits};
        blit(s, sx, sy, tmp, all, conv ? PipeFmt::kNone : bits, PipeFmt::kNone);
        s = tmp, sx = sy = 0u;
    }
    const bool conv = d.fmt != draw;
    if (conv && !out.make(to.w, to.h, draw, samples)) return;
    const Slice into = conv ? Slice{out.handle, 0u, 0u, draw} : d;
    // Colours stored as BGRA keep their component order towards the other formats of 32 bits
    const bool sb = raw_fmt(sraw) == kColorFmt, db = raw_fmt(draw) == kColorFmt;
    constexpr PipeFmt kRgba = PipeFmt::kR8G8B8A8Unorm;
    blit(s, sx, sy, into, conv ? all : to, sb == db ? bits : sb ? kColorFmt : kRgba, sb == db ? bits : db ? kColorFmt : kRgba);
    if (conv) blit(into, 0u, 0u, d, to, PipeFmt::kNone, PipeFmt::kNone);
}

// Texels of 64 or 128 bits into the blocks of a compressed image
bool read_blocks(const Slice& s, PipeFmt sraw, const Rect& from, uint8_t* dst, size_t stride) {
    const uint32_t bytes = texel_bytes(sraw);
    Scratch tmp;
    if (!tmp.make(from.w, from.h, raw_bits_fmt(bytes), 0u)) return false;
    copy_texels(s, sraw, from.x, from.y, {tmp.handle, 0u, 0u, raw_bits_fmt(bytes)}, raw_bits_fmt(bytes), {0u, 0u, from.w, from.h}, 0u);
    flush_cs();
    RectReader rd(tmp.handle, 0u, 0u, 0u, from.w, from.h, bytes / 4u);
    for (ReadTile tile; rd.next(tile);)
        for (uint32_t r = 0; r < tile.h; ++r) __builtin_memcpy(dst + (tile.y + r) * stride + size_t{tile.x} * bytes, tile.row(r), size_t{tile.w} * bytes);
    return true;
}

void copy_image(const Side& s, const Side& d, const TexRegion& from, const TexRegion& to) {
    const bool sc = s.comp != PipeFmt::kNone, dc = d.comp != PipeFmt::kNone;
    const uint32_t sx = static_cast<uint32_t>(from.x), sy = static_cast<uint32_t>(from.y);
    const Rect r{static_cast<uint32_t>(to.x), static_cast<uint32_t>(to.y), static_cast<uint32_t>(to.w), static_cast<uint32_t>(to.h)};
    const uint32_t bb = gpu::bc::block_bytes(sc ? s.comp : d.comp); // 0 without compressed images
    gpu::Vec<uint8_t> buf;
    for (uint32_t i = 0; i < static_cast<uint32_t>(from.d); ++i) {
        const uint32_t sz = static_cast<uint32_t>(from.z) + i, dz = static_cast<uint32_t>(to.z) + i;
        Slice a{}, b{};
        const GlCompImage* si = sc ? s.blocks_of(sz) : nullptr;
        const GlCompImage* di = dc ? d.blocks_of(dz) : nullptr;
        if ((sc ? !si : !s.slice(sz, a)) || (dc ? !di : !d.slice(dz, b))) continue;
        if (!sc && !dc) {
            copy_texels(a, s.raw, sx, sy, b, d.raw, r, s.samples);
            continue;
        }
        const GlCompImage src = sc ? comp_layer(*si, si->face < kCubeFaces ? 0u : sz) : GlCompImage{};
        const size_t sstride = sc ? size_t{blocks(src.w)} * bb : 0u;
        if (!dc) {
            const uint8_t* p = block_at(src, sx, sy);
            if (b.fmt == d.raw) {
                glsl_tex_write(b.handle, b.level, b.layer, r.x, r.y, r.w, r.h, bb, 1u, p, sstride);
                continue;
            }
            Scratch tmp;
            if (!tmp.make(r.w, r.h, d.raw, 0u)) return;
            glsl_tex_write(tmp.handle, 0u, 0u, 0u, 0u, r.w, r.h, bb, 1u, p, sstride);
            blit({tmp.handle, 0u, 0u, d.raw}, 0u, 0u, b, r, PipeFmt::kNone, PipeFmt::kNone);
            continue;
        }
        const GlCompImage dst = comp_layer(*di, di->face < kCubeFaces ? 0u : dz);
        const uint32_t bw = blocks(r.w), bh = blocks(r.h);
        const size_t row = size_t{bw} * bb, dstride = size_t{blocks(dst.w)} * bb;
        uint8_t* q = block_at(dst, r.x, r.y);
        if (sc) { // through a copy: the regions may overlap
            if (!buf.resize(row * bh)) return set_err(GL_OUT_OF_MEMORY);
            const uint8_t* p = block_at(src, sx, sy);
            for (uint32_t y = 0; y < bh; ++y) __builtin_memcpy(buf.data() + y * row, p + y * sstride, row);
            for (uint32_t y = 0; y < bh; ++y) __builtin_memcpy(q + y * dstride, buf.data() + y * row, row);
        } else if (!read_blocks(a, s.raw, {sx, sy, bw, bh}, q, dstride)) {
            return;
        }
        glsl_comp_upload(*d.t, dst, r.x, r.y, r.w, r.h);
    }
}

// --- GL_ARB_invalidate_subdata: the contents stay, which undefined contents may be ---

void invalidate_fb(GLenum target, GLsizei n, const GLenum* attachments, GLsizei w, GLsizei h) {
    if (begin_reject()) return;
    GlContext& g = ctx();
    if (target != GL_FRAMEBUFFER && target != GL_DRAW_FRAMEBUFFER && target != GL_READ_FRAMEBUFFER) return set_err(GL_INVALID_ENUM);
    if (n < 0 || w < 0 || h < 0) return set_err(GL_INVALID_VALUE);
    const bool window = !(target == GL_READ_FRAMEBUFFER ? g.read_fbo : g.bound_fbo);
    for (GLsizei i = 0; i < n; ++i) {
        const GLenum a = attachments[i];
        const uint32_t c = a - GL_COLOR_ATTACHMENT0;
        if (window ? a == GL_COLOR || a == GL_DEPTH || a == GL_STENCIL || (a >= GL_FRONT_LEFT && a <= GL_BACK_RIGHT) || (!g.core && a == GL_ACCUM)
                   : c < kMaxDrawBuffers || a == GL_DEPTH_ATTACHMENT || a == GL_STENCIL_ATTACHMENT || a == GL_DEPTH_STENCIL_ATTACHMENT)
            continue;
        return set_err(!window && c < 32u ? GL_INVALID_OPERATION : GL_INVALID_ENUM);
    }
}

void invalidate_buffer(GLuint buffer, const GLintptr* offset, GLsizeiptr length) {
    if (begin_reject()) return;
    const GlBuffer* b = find_buf(ctx(), buffer);
    if (!b || !b->allocated) return set_err(GL_INVALID_VALUE);
    const size_t at = offset ? static_cast<size_t>(*offset) : 0u, n = offset ? static_cast<size_t>(length) : b->size;
    if (offset && (*offset < 0 || length < 0 || at > b->size || n > b->size - at)) return set_err(GL_INVALID_VALUE);
    if (b->locked() && at < b->map_off + b->map_len && b->map_off < at + n) return set_err(GL_INVALID_OPERATION);
}

void invalidate_texture(GLuint texture, GLint level, const TexRegion* sub) {
    if (begin_reject()) return;
    const GlTexture* t = user_tex(texture);
    if (!t || !level_ok(*t, level)) return set_err(GL_INVALID_VALUE);
    TexBox b{};
    if (!level_box(*t, static_cast<uint32_t>(level), b)) b = {};
    if (t->target == GL_TEXTURE_BUFFER) b = {ctx().pipe_caps.max_texel_buffer, 1u, 1u};
    TexRegion r = sub ? *sub : TexRegion{};
    if (sub && !r.fit(*t, b)) return set_err(GL_INVALID_VALUE);
}

// --- GL_ARB_texture_view ---

// Targets a view of a texture may have (GL 4.3 table 8.20)
bool view_target(uint32_t from, uint32_t to) {
    auto kind = [](uint32_t k) {
        return k == kTgt1D || k == kTgt1DArray ? uint32_t{kTgt1D} : tgt_ms(k) ? uint32_t{kTgt2DMS}
             : k == kTgt2D || k == kTgtCube || tgt_depth_layers(k) ? uint32_t{kTgt2D} : k;
    };
    const bool cube = to == kTgtCube || to == kTgtCubeArray;
    return from != kTgtBuffer && kind(from) == kind(to) && !(from == kTgt2D && cube);
}

void texture_view(GLuint texture, GLenum target, GLuint orig, GLenum ifmt, GLuint minlevel, GLuint numlevels, GLuint minlayer, GLuint numlayers) {
    if (begin_reject()) return;
    if (!view_ok()) return set_err(GL_INVALID_OPERATION);
    GlContext& g = ctx();
    GlTexture* t = user_tex(orig);
    if (!texture || !t) return set_err(GL_INVALID_VALUE);
    if (!t->immutable) return set_err(GL_INVALID_OPERATION);
    GlTexture* v = texture < kDefTex ? find_tex(g, texture) : nullptr;
    if (!v || !v->allocated || v->target) return set_err(GL_INVALID_OPERATION);
    const uint32_t k = tex_tgt(target), from = tex_tgt(t->target);
    if (k == kTgtCount || k == kTgtBuffer || !tgt_ok(k)) return set_err(GL_INVALID_ENUM);
    if (!view_target(from, k)) return set_err(GL_INVALID_OPERATION);
    if (t->ifmt != ifmt && (view_class(ifmt) == GL_NONE || view_class(ifmt) != view_class(t->ifmt))) return set_err(GL_INVALID_OPERATION);
    const uint32_t layers = tex_layer_count(*t);
    if (minlevel >= t->pipe_levels || minlayer >= layers) return set_err(GL_INVALID_VALUE);
    ViewRange r{minlevel, t->pipe_levels - minlevel, minlayer, layers - minlayer};
    if (numlevels < r.levels) r.levels = numlevels;
    if (numlayers < r.layers) r.layers = numlayers;
    const bool cube = k == kTgtCube || k == kTgtCubeArray;
    if (k == kTgtCube ? r.layers != kCubeFaces : k == kTgtCubeArray && r.layers % kCubeFaces) return set_err(GL_INVALID_VALUE);
    if (!cube && k != kTgt1DArray && !tgt_depth_layers(k) && k != kTgt2DMSArray && numlayers != 1u) return set_err(GL_INVALID_VALUE);
    if (!r.levels || !r.layers) return set_err(GL_INVALID_OPERATION);
    const uint32_t w = t->width >> minlevel ? t->width >> minlevel : 1u, h = t->height >> minlevel ? t->height >> minlevel : 1u;
    if (cube && (w != h || w > max_cube_size())) return set_err(GL_INVALID_OPERATION);
    const GlTexture unused = *v;
    tex_set_target(*v, target);
    v->ifmt = ifmt, v->base_fmt = base_internal_format(static_cast<GLint>(ifmt));
    sync_texels(*t);
    if (!glsl_tex_view(*t, *v, r)) *v = unused;
    g.state_dirty = true;
}

} // namespace

extern "C" {

void glTextureView(GLuint texture, GLenum target, GLuint origtexture, GLenum internalformat, GLuint minlevel, GLuint numlevels,
                   GLuint minlayer, GLuint numlayers) {
    texture_view(texture, target, origtexture, internalformat, minlevel, numlevels, minlayer, numlayers);
}

void glClearTexImage(GLuint texture, GLint level, GLenum format, GLenum type, const void* data) {
    clear_image(texture, level, nullptr, format, type, data);
}
void glClearTexSubImage(GLuint texture, GLint level, GLint xoffset, GLint yoffset, GLint zoffset, GLsizei width, GLsizei height,
                        GLsizei depth, GLenum format, GLenum type, const void* data) {
    const TexRegion r{xoffset, yoffset, zoffset, width, height, depth};
    clear_image(texture, level, &r, format, type, data);
}

void glGetTextureSubImage(GLuint texture, GLint level, GLint xoffset, GLint yoffset, GLint zoffset, GLsizei width, GLsizei height,
                          GLsizei depth, GLenum format, GLenum type, GLsizei bufSize, void* pixels) {
    get_sub_image(texture, level, {xoffset, yoffset, zoffset, width, height, depth}, format, type, bufSize, pixels);
}

void glGetCompressedTextureSubImage(GLuint texture, GLint level, GLint xoffset, GLint yoffset, GLint zoffset, GLsizei width,
                                    GLsizei height, GLsizei depth, GLsizei bufSize, void* pixels) {
    if (begin_reject()) return;
    TexRegion r{xoffset, yoffset, zoffset, width, height, depth};
    GlTexture* t = query_tex(texture, level, r, bufSize);
    if (!t) return;
    const uint32_t l = static_cast<uint32_t>(level);
    const bool cube = t->target == GL_TEXTURE_CUBE_MAP;
    const GlCompImage* im = comp_find(*t, l, cube ? 0u : kCubeFaces);
    if (!im) return set_err(GL_INVALID_OPERATION);
    if (!blocks_aligned(r, {im->w, im->h, 1u})) return set_err(GL_INVALID_VALUE);
    if (!r.w || !r.h || !r.d) return;
    const uint32_t bw = blocks(static_cast<uint32_t>(r.w)), bh = blocks(static_cast<uint32_t>(r.h)), bb = gpu::bc::block_bytes(im->fmt);
    const bool sliced = cube || tex_layered(*t) || t->target == GL_TEXTURE_3D;
    if (!block_store_ok(true, sliced)) return;
    const BlockStore st = block_store(true, sliced, im->fmt, static_cast<uint32_t>(r.w), static_cast<uint32_t>(r.h), static_cast<uint32_t>(r.d));
    const void* p = pixels;
    if (st.bytes > static_cast<uint64_t>(bufSize)) return set_err(GL_INVALID_OPERATION);
    if (!px_buffer_range(true, st.bytes, 1u, p) || !p) return;
    auto* image = static_cast<uint8_t*>(const_cast<void*>(p)) + st.skip;
    for (uint32_t z = static_cast<uint32_t>(r.z), end = z + static_cast<uint32_t>(r.d); z < end; ++z, image += st.image) {
        if (cube && !(im = comp_find(*t, l, z))) break;
        uint8_t* dst = image;
        const GlCompImage one = comp_layer(*im, cube ? 0u : z);
        const uint8_t* src = block_at(one, static_cast<uint32_t>(r.x), static_cast<uint32_t>(r.y));
        for (uint32_t y = 0; y < bh; ++y, dst += st.row, src += size_t{blocks(one.w)} * bb) __builtin_memcpy(dst, src, size_t{bw} * bb);
    }
    px_buffer_written();
}

void glCopyImageSubData(GLuint srcName, GLenum srcTarget, GLint srcLevel, GLint srcX, GLint srcY, GLint srcZ, GLuint dstName,
                        GLenum dstTarget, GLint dstLevel, GLint dstX, GLint dstY, GLint dstZ, GLsizei srcWidth, GLsizei srcHeight,
                        GLsizei srcDepth) {
    if (begin_reject()) return;
    if (!classes_ok()) return set_err(GL_INVALID_OPERATION);
    Side s, d;
    if (!copy_side(srcName, srcTarget, srcLevel, srcZ, srcDepth, s) || !copy_side(dstName, dstTarget, dstLevel, dstZ, srcDepth, d)) return;
    // Sizes are in source texels: a block stands for one texel of an uncompressed image
    const bool sc = s.comp != PipeFmt::kNone, dc = d.comp != PipeFmt::kNone;
    TexRegion from{srcX, srcY, srcZ, srcWidth, srcHeight, srcDepth}, to{dstX, dstY, dstZ, srcWidth, srcHeight, srcDepth};
    auto inside = [](const TexRegion& r, const TexBox& b) {
        return r.x >= 0 && r.y >= 0 && r.z >= 0 && r.w >= 0 && r.h >= 0 && r.d >= 0 && int64_t{r.x} + r.w <= b.w && int64_t{r.y} + r.h <= b.h && int64_t{r.z} + r.d <= b.d;
    };
    if (!inside(from, s.b) || (sc && !blocks_aligned(from, s.b)) || (dc && ((dstX | dstY) & 3))) return set_err(GL_INVALID_VALUE);
    if (sc != dc) {
        auto size = [&](GLsizei n, GLint at, uint32_t dim) {
            if (sc) return static_cast<GLsizei>(blocks(static_cast<uint32_t>(n)));
            const int64_t v = int64_t{n} * 4, room = int64_t{dim} - at; // the last block may reach over the edge
            return static_cast<GLsizei>(v > room && v - room < 4 ? room : v < INT32_MAX ? v : INT32_MAX);
        };
        to.w = size(srcWidth, dstX, d.b.w), to.h = size(srcHeight, dstY, d.b.h);
    }
    if (!inside(to, d.b)) return set_err(GL_INVALID_VALUE);
    if (!compatible(s, d) || s.samples != d.samples) return set_err(GL_INVALID_OPERATION);
    if (!from.w || !from.h || !from.d) return;
    if (s.t) sync_texels(*s.t);
    if (d.t) sync_texels(*d.t);
    flush_tris();
    copy_image(s, d, from, to);
    if (d.t) texels_changed(*d.t);
    ctx().state_dirty = true;
}

void glInvalidateTexSubImage(GLuint texture, GLint level, GLint xoffset, GLint yoffset, GLint zoffset, GLsizei width,
                             GLsizei height, GLsizei depth) {
    const TexRegion r{xoffset, yoffset, zoffset, width, height, depth};
    invalidate_texture(texture, level, &r);
}
void glInvalidateTexImage(GLuint texture, GLint level) { invalidate_texture(texture, level, nullptr); }
void glInvalidateBufferSubData(GLuint buffer, GLintptr offset, GLsizeiptr length) { invalidate_buffer(buffer, &offset, length); }
void glInvalidateBufferData(GLuint buffer) { invalidate_buffer(buffer, nullptr, 0); }
void glInvalidateFramebuffer(GLenum target, GLsizei numAttachments, const GLenum* attachments) {
    invalidate_fb(target, numAttachments, attachments, 0, 0);
}
void glInvalidateSubFramebuffer(GLenum target, GLsizei numAttachments, const GLenum* attachments, GLint, GLint, GLsizei width,
                                GLsizei height) {
    invalidate_fb(target, numAttachments, attachments, width, height);
}

} // extern "C"
