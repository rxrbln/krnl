// OpenGL framebuffer objects, renderbuffers and framebuffer blits (ARB/EXT_framebuffer_object,
// EXT_framebuffer_blit, EXT_packed_depth_stencil)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "gl/gl_int.h"
#include "core/util/bc.h"
#include "core/util/sw_fmt.h"
#include "core/vec.h"

uint32_t max_tex_size();
uint32_t max_tex_3d_size();

namespace glint {

// Zeroed render target; float and sRGB formats are stored as single-level pipe textures
uint32_t gem_new(uint32_t w, uint32_t h, abi::PipeFmt fmt, uint32_t samples) {
    abi::DrmReq r{};
    if (const uint32_t a = ctx().pipe_caps.target_align; a > 1u) w = (w + a - 1u) / a * a; // columns beside the image
    r.op = static_cast<uint32_t>(abi::DrmOp::kGemCreate);
    r.width = w, r.height = h, r.x = fmt_is_ds(fmt) ? abi::kTexUseDepth : abi::kTexUseTarget;
    if (samples || fmt_words(fmt) > 1u || fmt == kSrgbFmt || fmt_wide(fmt) || fmt_is_int(fmt)) {
        r.flags = abi::kGemFlagTexture, r.fmt = static_cast<uint32_t>(fmt), r.levels = r.depth = 1u, r.pitch = samples;
        r.target = static_cast<uint32_t>(abi::PipeTexTarget::k2D);
    } else {
        const bool z16 = fmt == abi::PipeFmt::kZ16Unorm;
        r.flags = abi::kGemFlagVram | (z16 ? abi::kGemFlagDepth : fmt_is_ds(fmt) ? abi::kGemFlagDepth24S8 : 0u);
        r.bpp = z16 ? 16u : 32u;
    }
    abi::DrmResp resp{};
    return drm_call(r, &resp) ? resp.handle : 0u;
}

void gem_free(uint32_t& h) {
    if (!h) return;
    flush_tris();
    flush_cs();
    abi::DrmReq r{};
    r.op = static_cast<uint32_t>(abi::DrmOp::kGemClose);
    r.handle = h;
    abi::DrmResp resp{};
    drm_call(r, &resp);
    h = 0u;
}

namespace {


GlFbo* bound_fbo(GlContext& g, GLenum target) {
    const uint32_t id = target == GL_READ_FRAMEBUFFER ? g.read_fbo : g.bound_fbo;
    return find_fbo(g, id);
}

bool fb_target_ok(GLenum t) { return t == GL_FRAMEBUFFER || t == GL_DRAW_FRAMEBUFFER || t == GL_READ_FRAMEBUFFER; }

// Colour attachment index of a draw or read buffer of a framebuffer object, kMaxDrawBuffers if none
uint32_t color_att(GLenum buf) {
    const uint32_t i = buf - GL_COLOR_ATTACHMENT0;
    return buf >= GL_COLOR_ATTACHMENT0 && i < kMaxDrawBuffers ? i : kMaxDrawBuffers;
}

// Attachment slot mask of an attachment enum; 0 with the error set when invalid.
uint32_t attach_slots(GLenum a) {
    const uint32_t c = color_att(a);
    if (c < max_draw_buffers(ctx())) return 1u << (kAttColor + c);
    if (a == GL_DEPTH_ATTACHMENT) return 1u << kAttDepth;
    if (a == GL_STENCIL_ATTACHMENT) return 1u << kAttStencil;
    if (a == GL_DEPTH_STENCIL_ATTACHMENT) return 1u << kAttDepth | 1u << kAttStencil;
    set_err(a > GL_COLOR_ATTACHMENT0 && a <= GL_COLOR_ATTACHMENT15 ? GL_INVALID_OPERATION : GL_INVALID_ENUM);
    return 0u;
}

bool color_base(GLenum b) {
    return b == GL_RGBA || b == GL_RGB || b == GL_ALPHA || b == GL_LUMINANCE || b == GL_LUMINANCE_ALPHA ||
           b == GL_INTENSITY || b == GL_RED || b == GL_RG;
}

// Base format of a renderbuffer internal format, GL_NONE when not renderable
GLenum rb_base(GLenum f) {
    switch (f) {
    case GL_RGB: case GL_R3_G3_B2: case GL_RGB4: case GL_RGB5: case GL_RGB565: case GL_RGB8: case GL_RGB10: case GL_RGB12:
    case GL_RGB16: case GL_SRGB: case GL_SRGB8:
        return GL_RGB;
    case GL_RGBA: case GL_RGBA2: case GL_RGBA4: case GL_RGB5_A1: case GL_RGBA8: case GL_RGB10_A2: case GL_RGBA12:
    case GL_RGBA16: case GL_SRGB_ALPHA: case GL_SRGB8_ALPHA8:
        return GL_RGBA;
    case GL_ALPHA: case GL_ALPHA4: case GL_ALPHA8: case GL_ALPHA12: case GL_ALPHA16: return GL_ALPHA;
    case GL_LUMINANCE: case GL_LUMINANCE4: case GL_LUMINANCE8: case GL_LUMINANCE12: case GL_LUMINANCE16:
        return GL_LUMINANCE;
    case GL_LUMINANCE_ALPHA: case GL_LUMINANCE4_ALPHA4: case GL_LUMINANCE6_ALPHA2: case GL_LUMINANCE8_ALPHA8:
    case GL_LUMINANCE12_ALPHA4: case GL_LUMINANCE12_ALPHA12: case GL_LUMINANCE16_ALPHA16:
        return GL_LUMINANCE_ALPHA;
    case GL_INTENSITY: case GL_INTENSITY4: case GL_INTENSITY8: case GL_INTENSITY12: case GL_INTENSITY16:
        return GL_INTENSITY;
    case GL_R11F_G11F_B10F: case GL_RGB9_E5: return base_internal_format(static_cast<GLint>(f));
    case GL_RED: case GL_R8: case GL_R16: return GL_RED;
    case GL_RG: case GL_RG8: case GL_RG16: return GL_RG;
    case GL_DEPTH_COMPONENT: case GL_DEPTH_COMPONENT16: case GL_DEPTH_COMPONENT24: case GL_DEPTH_COMPONENT32:
        return GL_DEPTH_COMPONENT;
    case GL_STENCIL_INDEX: case GL_STENCIL_INDEX1: case GL_STENCIL_INDEX4: case GL_STENCIL_INDEX8:
    case GL_STENCIL_INDEX16:
        return GL_STENCIL_INDEX;
    case GL_DEPTH_STENCIL: case GL_DEPTH24_STENCIL8: return GL_DEPTH_STENCIL;
    case GL_RGBA16F: case GL_RGBA32F: case GL_RGB16F: case GL_RGB32F: case GL_ALPHA16F_ARB: case GL_ALPHA32F_ARB:
    case GL_LUMINANCE16F_ARB: case GL_LUMINANCE32F_ARB: case GL_LUMINANCE_ALPHA16F_ARB: case GL_LUMINANCE_ALPHA32F_ARB:
    case GL_INTENSITY16F_ARB: case GL_INTENSITY32F_ARB: case GL_R16F: case GL_R32F: case GL_RG16F: case GL_RG32F:
    case GL_DEPTH_COMPONENT32F: case GL_DEPTH32F_STENCIL8: return base_internal_format(static_cast<GLint>(f));
    default:
        if (fmt_is_snorm(color_fmt(f))) return base_internal_format(static_cast<GLint>(f));
        return int_base(f);
    }
}

// Depth and stencil renderbuffers are packed, Z16 on fixed-function hardware without 24-bit depth
bool zs_packed(const GlContext& g) {
    return has_glsl(g) || (hw_fixed(g) ? g.z_is_24s8 : (g.caps & abi::kDrmCapDepth24) != 0u);
}

} // namespace

GLenum fb_base_format(GLenum ifmt) { return rb_base(ifmt); }

// Colour channel sizes of a base format (R, G, B, A)
void color_bits(GLenum base, abi::PipeFmt fmt, GLint out[4]) {
    GLint n[4];
    color_fmt_bits(fmt, n);
    const bool rgb = base == GL_RGB || base == GL_RGBA;
    out[0] = rgb || base_lum(base) || base == GL_RED || base == GL_RG ? n[0] : 0;
    out[1] = rgb || base == GL_RG ? n[1] : 0;
    out[2] = rgb ? n[2] : 0;
    out[3] = base == GL_RGBA || base == GL_ALPHA || base == GL_LUMINANCE_ALPHA ? n[3] : 0;
}

namespace {

// Components (bit 0 red .. bit 3 alpha) an image of the base format has
uint32_t base_comps(GLenum b) {
    return b == GL_RGBA ? 0xfu : b == GL_RGB ? 0x7u : b == GL_RG ? 0x3u : b == GL_ALPHA ? 0x8u
         : b == GL_LUMINANCE_ALPHA ? 0x9u : 0x1u;
}

// Destination pixels [lo, hi) of a blit axis whose centres read inside a source of n pixels
void blit_cover(int64_t d0, int64_t d1, int64_t s0, int64_t s1, uint32_t n, int64_t& lo, int64_t& hi) {
    const double k = static_cast<double>(d1 - d0) / static_cast<double>(s1 - s0);
    const double a = static_cast<double>(d0) - static_cast<double>(s0) * k, b = a + static_cast<double>(n) * k;
    auto up = [](double v) {
        const int64_t i = static_cast<int64_t>(v);
        return static_cast<double>(i) < v ? i + 1 : i;
    };
    const int64_t p0 = up((a < b ? a : b) - 0.5), p1 = up((a < b ? b : a) - 0.5);
    lo = d0 < d1 ? d0 : d1, hi = d0 < d1 ? d1 : d0;
    lo = lo > p0 ? lo : p0, hi = hi < p1 ? hi : p1;
}

uint32_t level_dim(uint32_t d, uint32_t level) { return d >> level ? d >> level : 1u; }

// Size of a defined texture image (of a cube map face); false when the level has no image.
bool tex_image(const GlContext& g, const GlTexture& t, uint32_t level, uint32_t& w, uint32_t& h,
               uint32_t face = kCubeFaces) {
    if (!t.allocated || !t.width || !t.height || level >= abi::kMaxTexLevels) return false;
    w = level_dim(t.width, level), h = level_dim(t.height, level);
    TexPlace at;
    if (fbo_direct(g)) return tex_place(t, level, face, at) && (w = at.w, h = at.h, true);
    if (g.glsl) return t.pipe_handle && level < t.pipe_levels && (tex_levels(t, face) >> level & 1u);
    return level == 0u && t.gem_handle;
}

// Attachment image: size, base format and storage; false when attachment-incomplete.
struct Image {
    uint32_t w, h, handle;
    GLenum base;
    uint32_t rows; // storage height
    abi::PipeFmt fmt;
    uint32_t samples;
    bool fixed; // sample locations
};
GlTexRt* find_rt(GlContext& g, uint32_t tex, uint32_t level, uint32_t layer);
bool att_image(GlContext& g, const GlAttach& a, Image& im) {
    im = {};
    if (a.type == GL_RENDERBUFFER) {
        const GlRbo* r = find_rbo(g, a.name);
        if (!r || !r->created || !r->handle || !r->width || !r->height) return false;
        im = {r->width, r->height, r->handle, fmt_renderable(r->fmt) ? r->base : GL_NONE, r->rows, r->fmt, r->samples, true};
        return true;
    }
    const GlTexture* t = find_tex(g, a.name);
    // Cube map faces attach as their layer
    const uint32_t face = t && t->target == GL_TEXTURE_CUBE_MAP ? a.layer : kCubeFaces;
    if (!t || !tex_image(g, *t, a.level, im.w, im.h, face)) return false;
    TexPlace at{};
    const uint32_t slices = fbo_direct(g) && tex_place(*t, a.level, face, at) ? at.d : tex_slices(*t, t->depth, a.level);
    if (face == kCubeFaces && a.layer >= slices) return false;
    // All faces of a layered cube map: alike and in the chain
    for (uint32_t k = 0; a.layered && face < kCubeFaces && k < kCubeFaces; ++k)
        if (!tex_place(*t, a.level, k, at) || at.stored) return false;
    const GlTexRt* rt = find_rt(g, a.name, a.level, a.layer);
    im.rows = rt && rt->width == im.w && rt->height == im.h ? rt->rows : im.h;
    im.samples = t->samples, im.fixed = t->fixed_samples;
    im.fmt = image_fmt(t->base_fmt, face < kCubeFaces ? t->face_ifmt[face] : t->ifmt);
    const abi::PipeFmt used = !at.handle ? im.fmt : at.view != abi::PipeFmt::kNone ? at.view : at.fmt;
    im.base = comp_find(*t, a.level, face) || !fmt_renderable(used) ? GL_NONE : t->base_fmt;
    return true;
}

GLenum fbo_status(GlContext& g, const GlFbo& f) {
    Image im[kAttCount];
    uint32_t n = 0, samples = 0, nlayered = 0;
    bool mixed = false, fixed = true, targets = false;
    GLenum color_tgt = GL_NONE;
    for (uint32_t i = 0; i < kAttCount; ++i) {
        const GlAttach& a = f.att[i];
        if (a.type == GL_NONE) continue;
        ++n;
        if (!att_image(g, a, im[i])) return GL_FRAMEBUFFER_INCOMPLETE_ATTACHMENT;
        mixed |= n > 1u && (im[i].samples != samples || im[i].fixed != fixed);
        samples = im[i].samples, fixed = im[i].fixed;
        nlayered += a.layered;
        if (i < kAttDepth) {
            const GLenum tgt = a.type == GL_TEXTURE ? find_tex(g, a.name)->target : GL_RENDERBUFFER;
            targets |= color_tgt != GL_NONE && tgt != color_tgt, color_tgt = tgt;
        }
        const GLenum b = im[i].base;
        const bool ok = i < kAttDepth ? color_base(b)
                      : i == kAttDepth ? b == GL_DEPTH_COMPONENT || b == GL_DEPTH_STENCIL
                                       : b == GL_STENCIL_INDEX || b == GL_DEPTH_STENCIL;
        if (!ok) return GL_FRAMEBUFFER_INCOMPLETE_ATTACHMENT;
    }
    if (!n) return no_attach_ok() && f.def_w && f.def_h ? GL_FRAMEBUFFER_COMPLETE : GL_FRAMEBUFFER_INCOMPLETE_MISSING_ATTACHMENT;
    // Every draw buffer and the read buffer name an attached image (GL 3.0 section 4.4.4); GL_ARB_ES2_compatibility
    // (with GLSL) drops the rule as GL 4.1 does: draws to a missing image are discarded
    auto has = [&f](GLenum buf) {
        const uint32_t i = color_att(buf);
        return buf == GL_NONE || (i < kMaxDrawBuffers && f.att[kAttColor + i].type != GL_NONE);
    };
    if (!has_glsl(g)) {
        for (GLenum b : f.draw_bufs)
            if (!has(b)) return GL_FRAMEBUFFER_INCOMPLETE_DRAW_BUFFER;
        if (!has(f.read_buf)) return GL_FRAMEBUFFER_INCOMPLETE_READ_BUFFER;
    }
    if (mixed) return GL_FRAMEBUFFER_INCOMPLETE_MULTISAMPLE;
    // All attachments are layered or none, colour images then from textures of one target (GL 3.2 section 4.4.4)
    if (nlayered && (nlayered != n || targets)) return GL_FRAMEBUFFER_INCOMPLETE_LAYER_TARGETS;
    // Depth textures render through pipe copies; depth and stencil share one packed buffer (image)
    for (uint32_t i = kAttDepth; i < kAttCount; ++i)
        if (f.att[i].type == GL_TEXTURE && !g.glsl) return GL_FRAMEBUFFER_UNSUPPORTED;
    const GlAttach& d = f.att[kAttDepth];
    const GlAttach& s = f.att[kAttStencil];
    if (d.type != GL_NONE && s.type != GL_NONE &&
        (d.type != s.type || d.name != s.name || d.level != s.level || d.layer != s.layer || d.layered != s.layered))
        return GL_FRAMEBUFFER_UNSUPPORTED;
    if (s.type != GL_NONE && !zs_packed(g)) return GL_FRAMEBUFFER_UNSUPPORTED;
    // Attachments of one size: fixed-function hardware addresses depth with the colour pitch
    uint32_t w = 0, h = 0;
    for (uint32_t i = 0; i < kAttCount && !has_glsl(g); ++i) {
        if (f.att[i].type == GL_NONE) continue;
        if (w && (im[i].w != w || im[i].h != h)) return GL_FRAMEBUFFER_UNSUPPORTED;
        w = im[i].w, h = im[i].h;
    }
    return GL_FRAMEBUFFER_COMPLETE;
}

GlTexRt* find_rt(GlContext& g, uint32_t tex, uint32_t level, uint32_t layer) {
    for (size_t i = 0; i < g.tex_rts.count; ++i) {
        const GlTexRt& rt = g.tex_rts[i];
        if (rt.handle && rt.tex == tex && rt.level == level && rt.layer == layer) return &g.tex_rts[i];
    }
    return nullptr;
}

// Depth render targets copy the whole texel: the stencil of packed depth/stencil images too
uint32_t rt_mask(abi::PipeFmt f) {
    return fmt_is_ds(f) ? abi::kPipeBlitDepth | abi::kPipeBlitStencil : abi::kPipeBlitColor;
}

// Copies the texture level into its render target (fixed-function hardware reads the BO on the CPU).
void rt_load(GlContext& g, GlTexture& t, GlTexRt& rt) {
    state_changed(kSgTexObj);
    const uint32_t w = rt.width, h = rt.height, rows = rt.rows;
    if (g.glsl && t.pipe_handle) {
        if (t.pipe_stale) tex_pipe_refresh(t);
        const int32_t s[4] = {0, 0, static_cast<int32_t>(w), static_cast<int32_t>(h)};
        const int32_t down[4] = {0, static_cast<int32_t>(rows), static_cast<int32_t>(w), static_cast<int32_t>(rows - h)};
        const uint32_t clip[4] = {0, 0, w, rows};
        glsl_blit(rt.handle, 0, t.pipe_handle, rt.level, fbo_direct(g) ? s : down, s, clip, rt_mask(rt.fmt), false, 0u, rt.layer);
        return;
    }
    if (!g.shm_buf || !t.gem_handle) return;
    flush_tris();
    gpu::Vec<uint32_t> copy; // the command stream shares the window with the tile
    RectReader rd(t.gem_handle, rt.level, 0u, 0u, w, h);
    for (ReadTile tile; rd.next(tile); flush_cs()) {
        if (!copy.resize(size_t{tile.w} * tile.h)) return set_err(GL_OUT_OF_MEMORY);
        __builtin_memcpy(copy.data(), tile.px, copy.size() * 4u);
        const uint32_t up_rows = static_cast<uint32_t>((kGlCsBytes / 4u - 6u) / tile.w);
        // texture row y + r is render target row rows - 1 - (y + r)
        for (uint32_t r0 = 0; r0 < tile.h && up_rows; r0 += up_rows) {
            const uint32_t n = tile.h - r0 < up_rows ? tile.h - r0 : up_rows;
            cs_reserve((6u + n * tile.w) * 4u);
            cs_push(abi::gpu_cmd_hdr(abi::GpuCmdOp::kTexUpload, static_cast<uint16_t>(6u + n * tile.w)));
            cs_push(rt.handle);
            cs_push(tile.x);
            cs_push(rows - (tile.y + r0 + n));
            cs_push(tile.w);
            cs_push(n);
            for (uint32_t r = 0; r < n; ++r)
                for (uint32_t c = 0; c < tile.w; ++c) cs_push(copy[size_t{r0 + n - 1u - r} * tile.w + c]);
        }
    }
}

// Copies a render target back into both texture copies, top-down ones flipped to the texture's bottom-up rows.
void rt_store(GlContext& g, GlTexture& t, GlTexRt& rt) {
    state_changed(kSgTexObj);
    flush_tris();
    const uint32_t w = rt.width, h = rt.height, rows = rt.rows;
    if (t.gem_handle && (rt.level == 0u || t.gem_mips) && rt.fmt == kColorFmt) {
        cs_reserve(44u);
        cs_push(abi::gpu_cmd_hdr(abi::GpuCmdOp::kTexCopy, 11u));
        cs_push(t.gem_handle);
        cs_push(rt.level);
        cs_push(0u);
        cs_push(0u);
        cs_push(rt.handle);
        cs_push(0u);
        cs_push(rows - h);
        cs_push(w);
        cs_push(h);
        cs_push(abi::kTexCopyFlipY | uint32_t{tex_copy_base(t.base_fmt)} << abi::kTexCopyBaseShift);
    }
    if (g.glsl && t.pipe_handle && rt.level < t.pipe_levels) {
        const int32_t d[4] = {0, 0, static_cast<int32_t>(w), static_cast<int32_t>(h)};
        const int32_t down[4] = {0, static_cast<int32_t>(rows), static_cast<int32_t>(w), static_cast<int32_t>(rows - h)};
        const uint32_t clip[4] = {0, 0, w, h};
        glsl_blit(t.pipe_handle, rt.level, rt.handle, 0, d, fbo_direct(g) ? d : down, clip, rt_mask(rt.fmt), false, rt.layer);
        tex_mark_defined(t, t.target == GL_TEXTURE_CUBE_MAP ? rt.layer : kCubeFaces, rt.level);
        if (rt.level == 0u) t.pipe_stale &= static_cast<uint8_t>(~kPipeStaleBase);
    }
    // The bound draw target keeps collecting rendering after this copy
    bool bound = g.bound_fbo && g.dfb.zs == rt.handle;
    for (uint32_t i = 0; g.bound_fbo && i < g.dfb.ncolors; ++i) bound |= g.dfb.colors[i] == rt.handle;
    rt.dirty = bound;
    rt.gen = ++t.gen;
    g.state_dirty = true;
    if (rt.level == 0u && t.auto_mips) tex_gen_mips(t);
}

// Render target of a texture level of the given size with at least so many rows, loaded from the texture when it changed.
uint32_t rt_get(GlContext& g, uint32_t name, uint32_t level, uint32_t layer, uint32_t w, uint32_t h, uint32_t rows,
                abi::PipeFmt fmt, uint32_t samples) {
    GlTexture* t = find_tex(g, name);
    if (!t) return 0u;
    GlTexRt* rt = find_rt(g, name, level, layer);
    if (rt && (rt->width != w || rt->height != h || rt->fmt != fmt || rt->samples != samples)) {
        gem_free(rt->handle), *rt = {}, rt = nullptr;
    } else if (rt && rt->rows < rows) {
        if (rt->dirty) rt_store(g, *t, *rt);
        gem_free(rt->handle), *rt = {}, rt = nullptr;
    }
    if (!rt) {
        size_t i = 0;
        while (i < g.tex_rts.count && g.tex_rts[i].handle) ++i;
        if (i == g.tex_rts.count && !g.tex_rts.resize(i + 1u)) return set_err(GL_OUT_OF_MEMORY), 0u;
        const uint32_t hnd = gem_new(w, rows, fmt, samples);
        if (!hnd) return 0u;
        rt = &g.tex_rts[i];
        *rt = GlTexRt{name, level, layer, hnd, w, h, t->gen - 1u, rows, false, fmt, samples};
    }
    if (rt->gen != t->gen) {
        rt_load(g, *t, *rt);
        rt->gen = t->gen;
    }
    return rt->handle;
}

// Level 0 rendered in place regenerates the mipmaps of GL_GENERATE_MIPMAP textures (only: of that one, null for all)
void direct_auto_mips(GlContext& g, const GlTexture* only) {
    const GlFbo* f = fbo_direct(g) && g.dfb.status == GL_FRAMEBUFFER_COMPLETE ? find_fbo(g, g.bound_fbo) : nullptr;
    for (uint32_t i = 0; f && i < kAttCount; ++i) {
        const GlAttach& a = f->att[i];
        GlTexture* t = a.type == GL_TEXTURE && !a.level ? find_tex(g, a.name) : nullptr;
        if (t && t->auto_mips && (!only || t == only)) tex_gen_mips(*t);
    }
}

void rt_resolve_all(GlContext& g) {
    direct_auto_mips(g, nullptr);
    for (size_t i = 0; i < g.tex_rts.count; ++i) {
        GlTexRt& rt = g.tex_rts[i];
        GlTexture* t = rt.handle && rt.dirty ? find_tex(g, rt.tex) : nullptr;
        if (t) rt_store(g, *t, rt);
    }
}

// Renderbuffer storage with more rows, which the image moves to the bottom of.
void rbo_grow(GlRbo& r, uint32_t rows) {
    uint32_t hnd = gem_new(r.width, rows, r.fmt, r.samples);
    if (!hnd) return set_err(GL_OUT_OF_MEMORY);
    const int32_t w = static_cast<int32_t>(r.width), h = static_cast<int32_t>(r.rows), n = static_cast<int32_t>(rows);
    const int32_t d[4] = {0, n - h, w, n}, s[4] = {0, 0, w, h};
    const uint32_t clip[4] = {0, 0, r.width, rows};
    glsl_blit(hnd, 0, r.handle, 0, d, s, clip, rt_mask(r.fmt), false);
    gem_free(r.handle);
    r.handle = hnd, r.rows = rows;
}

// Every attachment has the storage height the view was resolved for.
bool fb_aligned(GlContext& g, const GlFbo& f, const GlFbView& v) {
    if (v.status != GL_FRAMEBUFFER_COMPLETE || fbo_direct(g)) return true;
    Image im{};
    for (const GlAttach& a : f.att)
        if (a.type != GL_NONE && att_image(g, a, im) && im.rows != v.height) return false;
    return true;
}

// Storage of an attachment's image: the image itself where the pipe renders into it, else a render target copy
bool fb_place(GlContext& g, const GlAttach& a, const Image& im, uint32_t rows, bool draw, GlImagePlace& out) {
    out = {im.handle, 0u, 0u};
    if (a.type == GL_RENDERBUFFER) return im.handle != 0u;
    GlTexture* t = find_tex(g, a.name);
    TexPlace at;
    const bool cube = t && t->target == GL_TEXTURE_CUBE_MAP;
    auto direct = [&] {
        if (!hw_fixed(g)) return t->shared || at.fmt == store_fmt(t->base_fmt, im.fmt) || (t->rgba && at.fmt == tex_pipe_fmt(*t));
        const uint32_t align = g.pipe_caps.target_align;
        return (glsl_fmt_caps(at.fmt, 0u) & abi::kFmtCapRender) && (!align || im.w % align == 0u);
    };
    if (t && fbo_direct(g) && tex_place(*t, a.level, cube ? a.layer : kCubeFaces, at) && direct()) {
        const uint32_t all = t->shared ? abi::pipe_layers(at.first, at.d > 1u ? at.d : tex_layer_count(*t)) : abi::kPipeAllLayers;
        // Reads take layer 0
        out = {at.handle, at.level, cube && at.stored ? 0u : a.layered ? (draw ? all : at.first) : at.first + a.layer,
               at.d > 1u || cube || (!at.stored && t->pipe_levels > 1u) || at.fmt != im.fmt || t->shared, at.view};
        return true;
    }
    if (a.layered) return false;
    out.handle = rt_get(g, a.name, a.level, a.layer, im.w, im.h, fbo_direct(g) ? im.h : rows, im.fmt, im.samples);
    if (draw && out.handle)
        if (GlTexRt* rt = find_rt(g, a.name, a.level, a.layer)) rt->dirty = true;
    return out.handle != 0u;
}

// Resolves an FBO for drawing (draw buffer) or reading (read buffer).
void fb_view(GlContext& g, GlFbo& f, bool draw, GlFbView& v) {
    v = {};
    v.status = fbo_status(g, f);
    if (v.status != GL_FRAMEBUFFER_COMPLETE) return;
    Image im{};
    const bool up = fbo_direct(g);
    bool any = false;
    for (uint32_t i = 0; i < kAttCount; ++i)
        if (f.att[i].type != GL_NONE && att_image(g, f.att[i], im)) {
            any = true;
            v.width = v.width && v.width < im.w ? v.width : im.w;
            v.rows = v.rows && v.rows < im.h ? v.rows : im.h;
            if (up) v.height = v.rows;
            else v.height = v.height > im.rows ? v.height : im.rows;
            v.samples = im.samples;
        }
    if (!any) {
        v.width = static_cast<uint32_t>(f.def_w), v.rows = v.height = static_cast<uint32_t>(f.def_h);
        v.samples = sample_count(static_cast<uint32_t>(f.def_samples));
        return;
    }
    for (const GlAttach& a : f.att)
        if (GlRbo* r = a.type == GL_RENDERBUFFER && !up ? find_rbo(g, a.name) : nullptr; r && r->rows < v.height)
            rbo_grow(*r, v.height);
    // Colour buffer of each draw buffer, or of the read buffer
    for (uint32_t i = 0; i < (draw ? kMaxDrawBuffers : 1u); ++i) {
        const uint32_t k = color_att(draw ? f.draw_bufs[i] : f.read_buf);
        if (k == kMaxDrawBuffers) continue;
        const GlAttach& c = f.att[kAttColor + k];
        if (c.type == GL_NONE || !att_image(g, c, im)) continue;
        if (!fb_place(g, c, im, v.height, draw, v.color_at[i])) return (void)(v.status = GL_FRAMEBUFFER_UNSUPPORTED);
        const uint32_t h = v.color_at[i].handle;
        v.colors[i] = h, v.bases[i] = im.base;
        v.fmts[i] = im.fmt;
        v.any_signed |= h && fmt_is_snorm(im.fmt), v.any_wide |= h && fmt_wide(im.fmt);
        v.any_float |= h && fmt_is_float(im.fmt), v.any_srgb |= h && im.fmt == kSrgbFmt, v.any_int |= h && fmt_is_int(im.fmt);
        if (h) v.ncolors = i + 1u;
        if (!v.color) v.color = h, v.color_base = im.base, v.color_fmt = im.fmt;
    }
    for (uint32_t i = kAttDepth; i < kAttCount; ++i) {
        const GlAttach& a = f.att[i];
        if (a.type == GL_NONE || !att_image(g, a, im)) continue;
        if (!fb_place(g, a, im, v.height, draw, v.zs_at)) return (void)(v.status = GL_FRAMEBUFFER_UNSUPPORTED);
        v.zs = v.zs_at.handle, v.zs_fmt = im.fmt;
        (i == kAttDepth ? v.depth : v.stencil) = true;
    }
    v.zs_24s8 = v.zs && zs_packed(g);
    v.target = v.color;
    if (draw && !v.target) {
        if (f.dummy_color && (f.dummy_samples != v.samples || f.dummy_w != v.width || f.dummy_h != v.height)) gem_free(f.dummy_color);
        if (!f.dummy_color && (f.dummy_color = gem_new(v.width, v.height, kColorFmt, v.samples)))
            f.dummy_w = v.width, f.dummy_h = v.height, f.dummy_samples = v.samples;
        v.target = f.dummy_color;
    }
}

// Parameters of framebuffers without attachments (GL 4.3 section 9.2.1) and their limits
GLint* default_param(GlFbo& f, GLenum pname) {
    switch (pname) {
    case GL_FRAMEBUFFER_DEFAULT_WIDTH: return &f.def_w;
    case GL_FRAMEBUFFER_DEFAULT_HEIGHT: return &f.def_h;
    case GL_FRAMEBUFFER_DEFAULT_LAYERS: return &f.def_layers;
    case GL_FRAMEBUFFER_DEFAULT_SAMPLES: return &f.def_samples;
    default: return nullptr;
    }
}
bool default_limit(GLenum pname, GLint& limit) {
    switch (pname) {
    case GL_FRAMEBUFFER_DEFAULT_WIDTH: return glGetIntegerv(GL_MAX_FRAMEBUFFER_WIDTH, &limit), true;
    case GL_FRAMEBUFFER_DEFAULT_HEIGHT: return glGetIntegerv(GL_MAX_FRAMEBUFFER_HEIGHT, &limit), true;
    case GL_FRAMEBUFFER_DEFAULT_LAYERS: return glGetIntegerv(GL_MAX_FRAMEBUFFER_LAYERS, &limit), true;
    case GL_FRAMEBUFFER_DEFAULT_SAMPLES: return glGetIntegerv(GL_MAX_FRAMEBUFFER_SAMPLES, &limit), true;
    default: return false;
    }
}

GLenum status_of(GlContext& g, GLenum target) {
    GlFbo* f = bound_fbo(g, target);
    if (!f) return GL_FRAMEBUFFER_COMPLETE;
    const GLenum s = fbo_status(g, *f);
    if (s != GL_FRAMEBUFFER_COMPLETE) return s;
    fb_update(); // the images may not fit into memory for rendering
    return (f == find_fbo(g, g.bound_fbo) ? g.dfb : g.rfb).status;
}

bool fbo_uses(const GlFbo& f, GLenum type, uint32_t name) {
    for (const GlAttach& a : f.att)
        if (a.type == type && a.name == name) return true;
    return false;
}

void detach_all(GlContext& g, GLenum type, uint32_t name) {
    bool bound = false;
    for (size_t i = 0; i < g.fbos.count; ++i) {
        GlFbo& f = g.fbos[i];
        if (!f.allocated) continue;
        for (GlAttach& a : f.att)
            if (a.type == type && a.name == name) a = GlAttach{}, bound |= i + 1u == g.bound_fbo || i + 1u == g.read_fbo;
    }
    if (bound) fb_update();
}

void attach(GLenum target, GLenum attachment, const GlAttach& a) {
    state_changed(kSgTexObj);
    GlContext& g = ctx();
    if (!fb_target_ok(target)) return set_err(GL_INVALID_ENUM);
    const uint32_t slots = attach_slots(attachment);
    if (!slots) return;
    GlFbo* f = bound_fbo(g, target);
    if (!f) return set_err(GL_INVALID_OPERATION);
    flush_tris();
    if (f == find_fbo(g, g.bound_fbo)) g.dfb.color = g.dfb.ncolors = 0u, rt_resolve_all(g);
    for (uint32_t i = 0; i < kAttCount; ++i)
        if (slots >> i & 1u) f->att[i] = a;
    fb_update();
}

void tex_attach(GLenum target, GLenum attachment, GLenum textarget, GLuint texture, GLint level, uint32_t dims,
                GLint layer = 0) {
    GlContext& g = ctx();
    if (!fb_target_ok(target)) return set_err(GL_INVALID_ENUM);
    if (!texture) return attach(target, attachment, GlAttach{});
    const GlTexture* t = find_tex(g, texture);
    if (!t || !t->allocated) return set_err(GL_INVALID_OPERATION);
    // dims 4: a layer (glFramebufferTextureLayer). A 3D attachment renders one slice, a cube map attachment one face (its layer); rectangles have level 0 only
    const uint32_t face = cube_face(textarget);
    const bool cube = face < kCubeFaces, ms = tgt_ms(tex_tgt(t->target));
    const bool rect = textarget == GL_TEXTURE_RECTANGLE || ms; // level 0 only
    const bool arr = dims == 4u && tex_layered(*t);
    const bool ok = arr ? true
                  : dims == 1u ? textarget == GL_TEXTURE_1D && t->target == GL_TEXTURE_1D
                  : dims == 2u ? (cube ? t->target == GL_TEXTURE_CUBE_MAP
                                       : (textarget == GL_TEXTURE_2D || rect) && t->target == textarget)
                               : textarget == GL_TEXTURE_3D && t->target == GL_TEXTURE_3D;
    if (!ok) return set_err(GL_INVALID_OPERATION);
    const uint32_t max = dims >= 3u && !arr ? max_tex_3d_size() : cube || t->target == GL_TEXTURE_CUBE_MAP_ARRAY ? max_cube_size() : max_tex_size();
    uint32_t maxl = 0;
    while (!rect && (max >> maxl) > 1u) ++maxl;
    if (level < 0 || static_cast<uint32_t>(level) > maxl) return set_err(GL_INVALID_VALUE);
    if (cube) layer = static_cast<GLint>(face);
    if (layer < 0 || static_cast<uint32_t>(layer) >= (arr ? max_tex_layers() : max)) return set_err(GL_INVALID_VALUE);
    attach(target, attachment,
           GlAttach{GL_TEXTURE, texture, static_cast<uint32_t>(level), textarget, static_cast<uint32_t>(layer), false});
}

GlRbo* bound_rbo(GLenum target) {
    GlContext& g = ctx();
    if (target != GL_RENDERBUFFER) return set_err(GL_INVALID_ENUM), nullptr;
    GlRbo* r = find_rbo(g, g.bound_rbo);
    if (!r) set_err(GL_INVALID_OPERATION);
    return r;
}

// Clamps edge pair a to [lo, hi], moving edge pair b proportionally (keeps i32 coordinates for huge rects).
void clamp_pair(int64_t a[2], int64_t b[2], int64_t lo, int64_t hi) {
    const double scale = double(b[1] - b[0]) / double(a[1] - a[0]);
    for (int i = 0; i < 2; ++i) {
        const int64_t c = a[i] < lo ? lo : (a[i] > hi ? hi : a[i]);
        if (c == a[i]) continue;
        const double nb = double(b[i]) + double(c - a[i]) * scale;
        b[i] = static_cast<int64_t>(nb < 0 ? nb - 0.5 : nb + 0.5);
        a[i] = c;
    }
}

int64_t clamp_i64(int64_t v, int64_t lim) { return v < -lim ? -lim : (v > lim ? lim : v); }

} // namespace

uint8_t tex_copy_base(GLenum base) {
    switch (base) {
    case GL_RGB: return abi::kTexCopyBaseRgb;
    case GL_LUMINANCE: return abi::kTexCopyBaseLum;
    case GL_LUMINANCE_ALPHA: return abi::kTexCopyBaseLumAlpha;
    case GL_ALPHA: return abi::kTexCopyBaseAlpha;
    case GL_INTENSITY: return abi::kTexCopyBaseInt;
    case GL_RED: return abi::kTexCopyBaseRed;
    case GL_RG: return abi::kTexCopyBaseRg;
    default: return abi::kTexCopyBaseRgba;
    }
}

GLenum fb_draw_buffer(const GlContext& g, uint32_t i) {
    const GlFbo* f = find_fbo(g, g.bound_fbo);
    return i >= kMaxDrawBuffers ? GL_NONE : f ? f->draw_bufs[i] : g.draw_bufs[i];
}

bool fb_any_draw_buffer(const GlContext& g) {
    for (uint32_t i = 0; i < kMaxDrawBuffers; ++i)
        if (fb_draw_buffer(g, i) != GL_NONE) return true;
    return false;
}

GLenum fb_read_buffer(const GlContext& g) {
    const GlFbo* f = find_fbo(g, g.read_fbo);
    return f ? f->read_buf : g.read_buffer;
}

uint32_t fb_read_color(const GlContext& g) {
    if (g.read_fbo) return g.rfb.color;
    return g.read_buffer == GL_NONE ? 0u : window_bo(g, g.read_buffer);
}
uint32_t fb_read_width(const GlContext& g) { return g.read_fbo ? g.rfb.width : g.width; }
uint32_t fb_read_height(const GlContext& g) { return g.read_fbo ? g.rfb.height : g.height; }
uint32_t fb_read_zs(const GlContext& g) { return g.read_fbo ? g.rfb.zs : g.z_bo; }
GlImagePlace fb_color_place(const GlContext& g) {
    for (uint32_t i = 0; g.read_fbo && i < kMaxDrawBuffers; ++i)
        if (g.rfb.colors[i]) return g.rfb.color_at[i];
    return {fb_read_color(g), 0u, 0u};
}
GlImagePlace fb_zs_place(const GlContext& g) { return g.read_fbo ? g.rfb.zs_at : GlImagePlace{g.z_bo, 0u, 0u}; }
bool fb_read_alpha(const GlContext& g) {
    if (g.read_fbo) return g.rfb.color_base == GL_RGBA || g.rfb.color_base == GL_LUMINANCE_ALPHA ||
                           g.rfb.color_base == GL_ALPHA;
    return !g.win_rgb;
}

void fb_color_write() {
    state_changed(kSgFrag);
    GlContext& g = ctx();
    const bool en = color_write_mask(g) != 0u && fb_any_draw_buffer(g) && (!g.bound_fbo || g.dfb.color);
    if (en == g.color_mask_all) return;
    flush_tris();
    g.color_mask_all = en;
    g.state_dirty = true;
}

void scissor_storage(const int32_t gl[4], uint32_t out[4]) {
    const GlContext& g = ctx();
    const int32_t fb_w = static_cast<int32_t>(active_fb_width(g)), fb_h = static_cast<int32_t>(active_fb_height(g));
    const bool up = draw_up(g);
    int64_t x0 = gl[0], x1 = int64_t{gl[0]} + gl[2];
    const int64_t lo = gl[1], hi = lo + gl[3];
    int64_t y0 = up ? lo : fb_h - hi, y1 = up ? hi : fb_h - lo;
    x0 = x0 < 0 ? 0 : (x0 > fb_w ? fb_w : x0), x1 = x1 < x0 ? x0 : (x1 > fb_w ? fb_w : x1);
    y0 = y0 < 0 ? 0 : (y0 > fb_h ? fb_h : y0), y1 = y1 < y0 ? y0 : (y1 > fb_h ? fb_h : y1);
    out[0] = static_cast<uint32_t>(x0), out[1] = static_cast<uint32_t>(y0);
    out[2] = static_cast<uint32_t>(x1 - x0), out[3] = static_cast<uint32_t>(y1 - y0);
}

// Viewport in top-down coordinates of the current draw framebuffer, scissor rectangle in rows of its storage.
void fb_apply_coords() {
    state_changed(kSgRaster | kSgFrag | kSgBuiltin);
    GlContext& g = ctx();
    const int32_t fb_w = static_cast<int32_t>(active_fb_width(g)), fb_h = static_cast<int32_t>(active_fb_height(g));
    const bool up = draw_up(g);
    g.coord_w = static_cast<uint32_t>(fb_w), g.coord_h = static_cast<uint32_t>(fb_h), g.coord_up = up;
    g.vp.y = static_cast<float>(fb_h) - (g.vp_gl_y + g.vp.height);
    uint32_t sc[4];
    scissor_storage(g.sc_gl, sc);
    g.sc_x = sc[0], g.sc_y = sc[1], g.sc_w = sc[2], g.sc_h = sc[3];
    g.scissor_dirty = true;
}

// Re-resolves the bound framebuffers after binding, attachment or storage changes.
void fb_update() {
    state_changed(kSgFrag);
    GlContext& g = ctx();
    flush_tris();
    const bool clamp = fragment_clamp(g), none = no_targets(g);
    GlFbo *df = find_fbo(g, g.bound_fbo), *rf = find_fbo(g, g.read_fbo);
    // Images both use may get more rows for one of them, which the second pass gives to the other
    for (uint32_t pass = 0; pass < 3; ++pass) {
        if (df) fb_view(g, *df, true, g.dfb);
        else g.dfb = {};
        if (rf) fb_view(g, *rf, false, g.rfb);
        else g.rfb = {};
        if ((!df || fb_aligned(g, *df, g.dfb)) && (!rf || fb_aligned(g, *rf, g.rfb))) break;
    }
    if (active_fb_width(g) != g.coord_w || active_fb_height(g) != g.coord_h || draw_up(g) != g.coord_up) fb_apply_coords();
    if (fragment_clamp(g) != clamp || no_targets(g) != none) state_changed(kSgRaster); // kPipeRsClampFragColor, coord_row()
    g.state_dirty = g.stencil_dirty = true;
    fb_color_write();
}

bool no_attach_ok() {
    const GlContext& g = ctx();
    return g.glsl && (g.pipe_caps.features2 & abi::kPipeFeat2EmptySamples);
}

bool fb_raster_ok() { return fb_draw_ok() && !misc_cap_on<GL_RASTERIZER_DISCARD>(); }

bool fb_draw_ok() {
    const GlContext& g = ctx();
    if (!g.bound_fbo || g.dfb.status == GL_FRAMEBUFFER_COMPLETE) return !g.cond_discard;
    set_err(GL_INVALID_FRAMEBUFFER_OPERATION);
    return false;
}

bool fb_read_ok() {
    const GlContext& g = ctx();
    if (!g.read_fbo || g.rfb.status == GL_FRAMEBUFFER_COMPLETE) return true;
    set_err(GL_INVALID_FRAMEBUFFER_OPERATION);
    return false;
}

// Reads other than glBlitFramebuffer need a single-sampled framebuffer (GL 3.0 sections 3.9.2, 4.3.2 and 4.3.3)
bool fb_read_pixels_ok() {
    if (!fb_read_ok()) return false;
    if (read_samples(ctx())) return set_err(GL_INVALID_OPERATION), false;
    return true;
}

// Rendering since the last copy reaches the texture before it is read or changed.
void tex_resolve(GlTexture& t) {
    GlContext& g = ctx();
    const uint32_t name = tex_name(g, t);
    for (size_t i = 0; i < g.tex_rts.count; ++i) {
        GlTexRt& rt = g.tex_rts[i];
        if (rt.handle && rt.dirty && rt.tex == name) rt_store(g, t, rt);
    }
    direct_auto_mips(g, &t);
}

// Rendering to images that are specified anew is dropped.
void tex_discard(GlTexture& t) {
    GlContext& g = ctx();
    const uint32_t name = tex_name(g, t);
    for (size_t i = 0; i < g.tex_rts.count; ++i)
        if (g.tex_rts[i].tex == name) g.tex_rts[i].dirty = false;
}

// The texture's images changed: bound framebuffers reload their render targets of it.
void tex_changed(GlTexture& t) {
    state_changed(kSgTexObj);
    ++t.gen;
    fb_tex_moved(t);
}

void fb_tex_moved(const GlTexture& t) {
    GlContext& g = ctx();
    const uint32_t name = tex_name(g, t);
    const GlFbo* d = find_fbo(g, g.bound_fbo);
    const GlFbo* r = find_fbo(g, g.read_fbo);
    if ((d && fbo_uses(*d, GL_TEXTURE, name)) || (r && fbo_uses(*r, GL_TEXTURE, name))) fb_update();
}

// A deleted texture leaves every framebuffer and its render targets are dropped.
void tex_detach(uint32_t name) {
    state_changed(kSgTexObj);
    GlContext& g = ctx();
    for (size_t i = 0; i < g.tex_rts.count; ++i)
        if (g.tex_rts[i].handle && g.tex_rts[i].tex == name) gem_free(g.tex_rts[i].handle), g.tex_rts[i] = {};
    detach_all(g, GL_TEXTURE, name);
    storage_texture_deleted(name);
}

void fb_release_all() {
    state_changed(kSgAll);
    GlContext& g = ctx();
    for (size_t i = 0; i < g.tex_rts.count; ++i) gem_free(g.tex_rts[i].handle);
    for (size_t i = 0; i < g.rbos.count; ++i) gem_free(g.rbos[i].handle);
    for (size_t i = 0; i < g.fbos.count; ++i) gem_free(g.fbos[i].dummy_color);
    g.tex_rts.release();
    g.rbos.release();
    g.fbos.release();
    g.bound_fbo = g.read_fbo = g.bound_rbo = 0u;
    g.dfb = g.rfb = {};
}

} // namespace glint

using namespace glint;

// --- Framebuffer objects ------------------------------------------------------------------------

void glGenFramebuffers(GLsizei n, GLuint* framebuffers) {
    if (!begin_reject()) gen_names(ctx().fbos, n, framebuffers);
}

void glDeleteFramebuffers(GLsizei n, const GLuint* framebuffers) {
    state_changed(kSgAll);
    if (begin_reject()) return;
    if (n < 0) return set_err(GL_INVALID_VALUE);
    if (!framebuffers) return;
    GlContext& g = ctx();
    for (GLsizei i = 0; i < n; ++i) {
        const GLuint id = framebuffers[i];
        GlFbo* f = find_fbo(g, id);
        if (!f || !f->allocated) continue;
        if (g.bound_fbo == id) glBindFramebuffer(GL_DRAW_FRAMEBUFFER, 0);
        if (g.read_fbo == id) glBindFramebuffer(GL_READ_FRAMEBUFFER, 0);
        gem_free(f->dummy_color);
        label_drop(GL_FRAMEBUFFER, id);
        *f = GlFbo{};
    }
}

GLboolean glIsFramebuffer(GLuint framebuffer) {
    if (begin_reject()) return GL_FALSE;
    const GlFbo* f = find_fbo(ctx(), framebuffer);
    return f && f->created ? GL_TRUE : GL_FALSE;
}

void glBindFramebuffer(GLenum target, GLuint framebuffer) {
    state_changed(kSgAll);
    if (begin_reject()) return;
    GlContext& g = ctx();
    if (!fb_target_ok(target)) return set_err(GL_INVALID_ENUM);
    if (framebuffer) {
        bool first;
        GlFbo* f = bind_name(g.fbos, framebuffer, first);
        if (!f) return;
        if (first) f->draw_bufs[0] = f->read_buf = GL_COLOR_ATTACHMENT0;
    }
    const bool draw = target != GL_READ_FRAMEBUFFER, read = target != GL_DRAW_FRAMEBUFFER;
    if ((!draw || g.bound_fbo == framebuffer) && (!read || g.read_fbo == framebuffer)) return;
    flush_tris();
    if (draw && g.bound_fbo != framebuffer) g.dfb.color = g.dfb.ncolors = 0u, rt_resolve_all(g);
    if (draw) g.bound_fbo = framebuffer;
    if (read) g.read_fbo = framebuffer;
    fb_update();
}

void glFramebufferTexture1D(GLenum target, GLenum attachment, GLenum textarget, GLuint texture, GLint level) {
    if (begin_reject()) return;
    tex_attach(target, attachment, textarget, texture, level, 1u);
}

void glFramebufferTexture2D(GLenum target, GLenum attachment, GLenum textarget, GLuint texture, GLint level) {
    if (begin_reject()) return;
    tex_attach(target, attachment, textarget, texture, level, 2u);
}

void glFramebufferTexture3D(GLenum target, GLenum attachment, GLenum textarget, GLuint texture, GLint level,
                            GLint zoffset) {
    if (begin_reject()) return;
    tex_attach(target, attachment, textarget, texture, level, 3u, zoffset);
}

// Every layer of a 3D, cube map or array texture, the geometry shader selects one; else the image (GL 3.2 section 4.4.2)
void glFramebufferTexture(GLenum target, GLenum attachment, GLuint texture, GLint level) {
    if (begin_reject()) return;
    GlContext& g = ctx();
    if (!gl32()) return set_err(GL_INVALID_OPERATION);
    if (!fb_target_ok(target)) return set_err(GL_INVALID_ENUM);
    if (!texture) return attach(target, attachment, GlAttach{});
    const GlTexture* t = find_tex(g, texture);
    if (!t || !t->allocated) return set_err(GL_INVALID_VALUE);
    if (t->target == GL_TEXTURE_BUFFER) return set_err(GL_INVALID_OPERATION);
    const bool cube = t->target == GL_TEXTURE_CUBE_MAP, is3d = t->target == GL_TEXTURE_3D;
    const bool one_level = t->target == GL_TEXTURE_RECTANGLE || tgt_ms(tex_tgt(t->target));
    const uint32_t max = is3d ? max_tex_3d_size() : cube || t->target == GL_TEXTURE_CUBE_MAP_ARRAY ? max_cube_size() : max_tex_size();
    if (level < 0 || level > (one_level ? 0 : 31 - __builtin_clz(max))) return set_err(GL_INVALID_VALUE);
    attach(target, attachment, GlAttach{GL_TEXTURE, texture, static_cast<uint32_t>(level), t->target, 0u, cube || is3d || tex_layered(*t)});
}

void glFramebufferTextureLayer(GLenum target, GLenum attachment, GLuint texture, GLint level, GLint layer) {
    if (begin_reject()) return;
    // Cube maps name a face (GL_ARB_direct_state_access, GL 4.5 section 9.2.8)
    if (const GlTexture* t = xfb_ok() ? user_tex(texture) : nullptr; t && t->target == GL_TEXTURE_CUBE_MAP) {
        if (layer < 0 || layer >= static_cast<GLint>(kCubeFaces)) return set_err(GL_INVALID_VALUE);
        return glFramebufferTexture2D(target, attachment, GL_TEXTURE_CUBE_MAP_POSITIVE_X + static_cast<GLenum>(layer), texture, level);
    }
    tex_attach(target, attachment, GL_TEXTURE_3D, texture, level, 4u, layer);
}

void glFramebufferRenderbuffer(GLenum target, GLenum attachment, GLenum rbtarget, GLuint renderbuffer) {
    if (begin_reject()) return;
    GlContext& g = ctx();
    if (!fb_target_ok(target)) return set_err(GL_INVALID_ENUM);
    if (renderbuffer && rbtarget != GL_RENDERBUFFER) return set_err(GL_INVALID_ENUM);
    if (renderbuffer) {
        const GlRbo* r = find_rbo(g, renderbuffer);
        if (!r || !r->created) return set_err(GL_INVALID_OPERATION);
    }
    attach(target, attachment, renderbuffer ? GlAttach{GL_RENDERBUFFER, renderbuffer, 0u, 0u, 0u, false} : GlAttach{});
}

GLenum glCheckFramebufferStatus(GLenum target) {
    if (begin_reject()) return 0u;
    if (!fb_target_ok(target)) return set_err(GL_INVALID_ENUM), 0u;
    return status_of(ctx(), target);
}

void glFramebufferParameteri(GLenum target, GLenum pname, GLint param) {
    if (begin_reject()) return;
    GlContext& g = ctx();
    if (!no_attach_ok()) return set_err(GL_INVALID_OPERATION);
    if (!fb_target_ok(target)) return set_err(GL_INVALID_ENUM);
    GlFbo* f = bound_fbo(g, target);
    GLint limit = 0;
    if (pname != GL_FRAMEBUFFER_DEFAULT_FIXED_SAMPLE_LOCATIONS && !default_limit(pname, limit)) return set_err(GL_INVALID_ENUM);
    if (!f) return set_err(GL_INVALID_OPERATION);
    if (pname == GL_FRAMEBUFFER_DEFAULT_FIXED_SAMPLE_LOCATIONS) return (void)(f->def_fixed = param != 0);
    if (param < 0 || param > limit) return set_err(GL_INVALID_VALUE);
    GLint& v = *default_param(*f, pname);
    if (v == param) return;
    flush_tris();
    v = param;
    state_changed(kSgAll);
    if (f == find_fbo(g, g.bound_fbo) || f == find_fbo(g, g.read_fbo)) fb_update();
}

void glGetFramebufferParameteriv(GLenum target, GLenum pname, GLint* params) {
    if (begin_reject()) return;
    GlContext& g = ctx();
    if (!no_attach_ok()) return set_err(GL_INVALID_OPERATION);
    if (!fb_target_ok(target)) return set_err(GL_INVALID_ENUM);
    if (fb_state_get(target == GL_READ_FRAMEBUFFER ? g.read_fbo : g.bound_fbo, pname, params)) return;
    GlFbo none{};
    GlFbo* f = bound_fbo(g, target);
    GLint* v = default_param(f ? *f : none, pname);
    if (!v && pname != GL_FRAMEBUFFER_DEFAULT_FIXED_SAMPLE_LOCATIONS) return set_err(GL_INVALID_ENUM);
    if (!f) return set_err(GL_INVALID_OPERATION);
    if (params) *params = v ? *v : f->def_fixed;
}

void glGetFramebufferAttachmentParameteriv(GLenum target, GLenum attachment, GLenum pname, GLint* params) {
    if (begin_reject()) return;
    GlContext& g = ctx();
    if (!fb_target_ok(target)) return set_err(GL_INVALID_ENUM);
    if (!params) return;
    const GlFbo* f = bound_fbo(g, target);
    GLenum type = GL_NONE, base = GL_NONE, face_tgt = GL_NONE;
    GLint name = 0, level = 0, layer = 0, depth = 0, stencil = 0;
    bool layered = false;
    abi::PipeFmt cfmt = kColorFmt;
    if (!f) {
        // Window-system framebuffer (GL 3.0 section 6.1.13)
        if (attachment == GL_FRONT || attachment == GL_BACK || attachment == GL_FRONT_LEFT ||
            attachment == GL_BACK_LEFT) {
            type = GL_FRAMEBUFFER_DEFAULT, base = window_base(g);
        } else if (attachment == GL_DEPTH || attachment == GL_STENCIL) {
            const bool has = attachment == GL_DEPTH ? g.z_bo != 0u : g.z_bo && (g.z_is_24s8 || has_glsl(g));
            type = has ? GL_FRAMEBUFFER_DEFAULT : GL_NONE;
            depth = attachment == GL_DEPTH && has ? (g.z_is_24s8 || has_glsl(g) ? 24 : 16) : 0;
            stencil = attachment == GL_STENCIL && has ? 8 : 0;
        } else {
            return set_err(GL_INVALID_ENUM);
        }
    } else {
        const uint32_t slots = attach_slots(attachment);
        if (!slots) return;
        const uint32_t i = static_cast<uint32_t>(__builtin_ctz(slots));
        const GlAttach& a = f->att[i];
        const bool ds = slots == (1u << kAttDepth | 1u << kAttStencil);
        if (ds && (a.type != f->att[kAttStencil].type || a.name != f->att[kAttStencil].name))
            return set_err(GL_INVALID_OPERATION);
        type = a.type, name = static_cast<GLint>(a.name), level = static_cast<GLint>(a.level);
        layer = static_cast<GLint>(a.layer), face_tgt = a.textarget, layered = a.layered;
        Image im{};
        if (type != GL_NONE && att_image(g, a, im)) {
            base = color_base(im.base) ? im.base : GL_NONE;
            if (base != GL_NONE) cfmt = im.fmt;
            if (i >= kAttDepth) {
                depth = im.base == GL_DEPTH_COMPONENT || im.base == GL_DEPTH_STENCIL ? ds_depth_bits(im.fmt) : 0;
                stencil = im.base == GL_STENCIL_INDEX || im.base == GL_DEPTH_STENCIL ? 8 : 0;
            }
        }
    }
    GLint bits[4] = {};
    color_bits(base, cfmt, bits);
    if (pname == GL_FRAMEBUFFER_ATTACHMENT_OBJECT_TYPE) { *params = static_cast<GLint>(type); return; }
    if (pname == GL_FRAMEBUFFER_ATTACHMENT_OBJECT_NAME && type != GL_FRAMEBUFFER_DEFAULT) { *params = name; return; }
    if (type == GL_NONE) return set_err(GL_INVALID_OPERATION);
    switch (pname) {
    case GL_FRAMEBUFFER_ATTACHMENT_LAYERED:
        if (type != GL_TEXTURE || !gl32()) return set_err(GL_INVALID_ENUM);
        *params = layered;
        return;
    case GL_FRAMEBUFFER_ATTACHMENT_TEXTURE_LEVEL:
    case GL_FRAMEBUFFER_ATTACHMENT_TEXTURE_CUBE_MAP_FACE:
    case GL_FRAMEBUFFER_ATTACHMENT_TEXTURE_LAYER:
        if (type != GL_TEXTURE) return set_err(GL_INVALID_ENUM);
        // Cube map faces report their face target and no layer
        *params = pname == GL_FRAMEBUFFER_ATTACHMENT_TEXTURE_LEVEL ? level
                : cube_face(face_tgt) < kCubeFaces ? (pname == GL_FRAMEBUFFER_ATTACHMENT_TEXTURE_CUBE_MAP_FACE
                                                          ? static_cast<GLint>(face_tgt) : 0)
                : pname == GL_FRAMEBUFFER_ATTACHMENT_TEXTURE_LAYER ? layer : 0;
        return;
    case GL_FRAMEBUFFER_ATTACHMENT_RED_SIZE:   *params = bits[0]; return;
    case GL_FRAMEBUFFER_ATTACHMENT_GREEN_SIZE: *params = bits[1]; return;
    case GL_FRAMEBUFFER_ATTACHMENT_BLUE_SIZE:  *params = bits[2]; return;
    case GL_FRAMEBUFFER_ATTACHMENT_ALPHA_SIZE: *params = bits[3]; return;
    case GL_FRAMEBUFFER_ATTACHMENT_DEPTH_SIZE: *params = depth; return;
    case GL_FRAMEBUFFER_ATTACHMENT_STENCIL_SIZE: *params = stencil; return;
    case GL_FRAMEBUFFER_ATTACHMENT_COMPONENT_TYPE:
        *params = static_cast<GLint>(depth == 32 || fmt_is_float(cfmt) ? GL_FLOAT : fmt_is_sint(cfmt) ? GL_INT
                                     : fmt_is_int(cfmt) ? GL_UNSIGNED_INT : fmt_is_snorm(cfmt) ? GL_SIGNED_NORMALIZED : base != GL_NONE || depth ? GL_UNSIGNED_NORMALIZED
                                                                                     : GL_UNSIGNED_INT);
        return;
    case GL_FRAMEBUFFER_ATTACHMENT_COLOR_ENCODING: *params = static_cast<GLint>(cfmt == kSrgbFmt ? GL_SRGB : GL_LINEAR); return;
    default: return set_err(GL_INVALID_ENUM);
    }
}

// --- Renderbuffers ------------------------------------------------------------------------------

void glGenRenderbuffers(GLsizei n, GLuint* renderbuffers) {
    if (!begin_reject()) gen_names(ctx().rbos, n, renderbuffers);
}

void glDeleteRenderbuffers(GLsizei n, const GLuint* renderbuffers) {
    state_changed(kSgFrag);
    if (begin_reject()) return;
    if (n < 0) return set_err(GL_INVALID_VALUE);
    if (!renderbuffers) return;
    GlContext& g = ctx();
    for (GLsizei i = 0; i < n; ++i) {
        const GLuint id = renderbuffers[i];
        GlRbo* r = find_rbo(g, id);
        if (!r || !r->allocated) continue;
        if (g.bound_rbo == id) g.bound_rbo = 0u;
        detach_all(g, GL_RENDERBUFFER, id);
        gem_free(r->handle);
        label_drop(GL_RENDERBUFFER, id);
        *r = GlRbo{};
    }
}

void glBindRenderbuffer(GLenum target, GLuint renderbuffer) {
    if (begin_reject()) return;
    GlContext& g = ctx();
    if (target != GL_RENDERBUFFER) return set_err(GL_INVALID_ENUM);
    bool first;
    if (renderbuffer && !bind_name(g.rbos, renderbuffer, first)) return;
    g.bound_rbo = renderbuffer;
}

GLboolean glIsRenderbuffer(GLuint renderbuffer) {
    if (begin_reject()) return GL_FALSE;
    const GlContext& g = ctx();
    return renderbuffer && renderbuffer <= g.rbos.count && g.rbos[renderbuffer - 1u].created ? GL_TRUE : GL_FALSE;
}

void glRenderbufferStorageMultisample(GLenum target, GLsizei samples, GLenum internalformat, GLsizei width,
                                      GLsizei height) {
    state_changed(kSgFrag);
    if (begin_reject()) return;
    GlContext& g = ctx();
    GlRbo* r = bound_rbo(target);
    if (!r) return;
    const GLenum base = rb_base(internalformat);
    if (base == GL_NONE) return set_err(GL_INVALID_ENUM);
    const GLsizei lim = static_cast<GLsizei>(max_tex_size());
    if (width < 0 || height < 0 || width > lim || height > lim || samples < 0) return set_err(GL_INVALID_VALUE);
    // GL_ARB_internalformat_query: beyond the counts of the format
    if (static_cast<uint32_t>(samples) > max_samples(g)) return set_err(g.glsl ? GL_INVALID_OPERATION : GL_INVALID_VALUE);
    if ((base == GL_STENCIL_INDEX || base == GL_DEPTH_STENCIL) && !zs_packed(g)) return set_err(GL_INVALID_ENUM);
    const abi::PipeFmt fmt = color_base(base) ? color_fmt(internalformat) : zs_packed(g) ? ds_fmt(internalformat) : abi::PipeFmt::kZ16Unorm;
    if (samples > 1 && !sample_count(static_cast<uint32_t>(samples), fmt)) return set_err(GL_INVALID_OPERATION);
    flush_tris();
    gem_free(r->handle);
    r->ifmt = internalformat, r->base = base, r->samples = 0u, r->width = r->height = r->rows = 0u;
    const uint32_t w = static_cast<uint32_t>(width), h = static_cast<uint32_t>(height);
    if (w && h) {
        const bool zs = !color_base(base);
        r->fmt = fmt;
        r->samples = sample_count(static_cast<uint32_t>(samples), fmt);
        r->handle = gem_new(w, h, r->fmt, r->samples);
        if (!r->handle) return set_err(GL_OUT_OF_MEMORY);
        r->width = w, r->height = r->rows = h;
        // Defined initial contents: depth 1 (float depth 0), stencil 0, colour black (alpha 1 where the format has none)
        cs_reserve(16u);
        const bool no_alpha = base == GL_RGB || base == GL_LUMINANCE || base == GL_INTENSITY || base == GL_RED || base == GL_RG;
        if (r->samples || !old_3d(g)) {
            glsl_init_image(r->handle, zs, !no_alpha ? 0u : fmt_is_int(r->fmt) ? 1u : __builtin_bit_cast(uint32_t, 1.0f));
        } else if (r->fmt == abi::PipeFmt::kZ24UnormS8Uint) {
            cs_push(abi::gpu_cmd_hdr(abi::GpuCmdOp::k3dClearDepthStencil, 4u));
            cs_push(r->handle);
            cs_push(0x00ffffffu);
            cs_push(3u);
        } else if (r->fmt == abi::PipeFmt::kZ16Unorm) {
            cs_push(abi::gpu_cmd_hdr(abi::GpuCmdOp::k3dClearDepth, 3u));
            cs_push(r->handle);
            cs_push(0xffffu);
        } else if (r->fmt == kColorFmt) {
            cs_push(abi::gpu_cmd_hdr(abi::GpuCmdOp::k3dClear, 3u));
            cs_push(r->handle);
            cs_push(no_alpha ? 0xff000000u : 0u);
        }
    }
    for (size_t i = 0; i < g.fbos.count; ++i)
        if (g.fbos[i].allocated && (i + 1u == g.bound_fbo || i + 1u == g.read_fbo) &&
            fbo_uses(g.fbos[i], GL_RENDERBUFFER, g.bound_rbo))
            return fb_update();
}

void glRenderbufferStorage(GLenum target, GLenum internalformat, GLsizei width, GLsizei height) {
    glRenderbufferStorageMultisample(target, 0, internalformat, width, height);
}

void glGetRenderbufferParameteriv(GLenum target, GLenum pname, GLint* params) {
    if (begin_reject()) return;
    GlRbo* r = bound_rbo(target);
    if (!r || !params) return;
    GLint bits[4] = {};
    color_bits(r->handle ? r->base : GL_NONE, r->fmt, bits);
    const bool depth = r->handle && (r->base == GL_DEPTH_COMPONENT || r->base == GL_DEPTH_STENCIL);
    const bool stencil = r->handle && (r->base == GL_STENCIL_INDEX || r->base == GL_DEPTH_STENCIL);
    switch (pname) {
    case GL_RENDERBUFFER_WIDTH: *params = static_cast<GLint>(r->width); break;
    case GL_RENDERBUFFER_HEIGHT: *params = static_cast<GLint>(r->height); break;
    case GL_RENDERBUFFER_INTERNAL_FORMAT: *params = static_cast<GLint>(r->ifmt ? r->ifmt : GL_RGBA); break;
    case GL_RENDERBUFFER_RED_SIZE: *params = bits[0]; break;
    case GL_RENDERBUFFER_GREEN_SIZE: *params = bits[1]; break;
    case GL_RENDERBUFFER_BLUE_SIZE: *params = bits[2]; break;
    case GL_RENDERBUFFER_ALPHA_SIZE: *params = bits[3]; break;
    case GL_RENDERBUFFER_DEPTH_SIZE: *params = depth ? ds_depth_bits(r->fmt) : 0; break;
    case GL_RENDERBUFFER_STENCIL_SIZE: *params = stencil ? 8 : 0; break;
    case GL_RENDERBUFFER_SAMPLES: *params = static_cast<GLint>(r->samples); break;
    default: set_err(GL_INVALID_ENUM); break;
    }
}

// --- Framebuffer blits --------------------------------------------------------------------------

// Blits write layer 0 of layered images
static GlImagePlace first_layer(GlImagePlace p) {
    p.layer = p.layer == abi::kPipeAllLayers ? 0u : p.layer & 0xffffu;
    return p;
}

void glBlitFramebuffer(GLint sx0, GLint sy0, GLint sx1, GLint sy1, GLint dx0, GLint dy0, GLint dx1, GLint dy1,
                       GLbitfield mask, GLenum filter) {
    if (begin_reject()) return;
    GlContext& g = ctx();
    constexpr GLbitfield kAll = GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT | GL_STENCIL_BUFFER_BIT;
    if (mask & ~kAll) return set_err(GL_INVALID_VALUE);
    if (filter != GL_NEAREST && filter != GL_LINEAR) return set_err(GL_INVALID_ENUM);
    if ((mask & (GL_DEPTH_BUFFER_BIT | GL_STENCIL_BUFFER_BIT)) && filter != GL_NEAREST)
        return set_err(GL_INVALID_OPERATION);
    if (!fb_draw_ok() || !fb_read_ok()) return;
    // Depth and stencil copy between equal formats only
    const uint32_t rzs = fb_read_zs(g), dzs = active_zs_bo(g);
    const bool rd = g.read_fbo ? g.rfb.depth : rzs != 0u, rs = g.read_fbo ? g.rfb.stencil : rzs && g.z_is_24s8;
    const bool r24 = g.read_fbo ? g.rfb.zs_24s8 : g.z_is_24s8;
    const bool zd = (mask & GL_DEPTH_BUFFER_BIT) && rd && active_has_depth(g);
    const bool zst = (mask & GL_STENCIL_BUFFER_BIT) && rs && active_has_stencil(g);
    if ((zd || zst) && read_zs_fmt(g) != active_zs_fmt(g)) return set_err(GL_INVALID_OPERATION);
    // Integer buffers copy to integer buffers of their signedness, unfiltered (GL 3.0 section 4.3.3)
    const abi::PipeFmt rf = g.read_fbo ? g.rfb.color_fmt : kColorFmt;
    if ((mask & GL_COLOR_BUFFER_BIT) && fb_read_color(g)) {
        if (fmt_is_int(rf) && filter == GL_LINEAR) return set_err(GL_INVALID_OPERATION);
        for (uint32_t i = 0; i < (g.bound_fbo ? g.dfb.ncolors : 1u); ++i)
            if ((!g.bound_fbo || g.dfb.colors[i]) && !fmt_class_ok(rf, g.bound_fbo ? g.dfb.fmts[i] : kColorFmt))
                return set_err(GL_INVALID_OPERATION);
    }
    if (!g.glsl) {
        if (mask) set_err(GL_INVALID_OPERATION);
        return;
    }
    // Multisampled images copy and resolve unscaled, between equal sample counts (GL 3.0 section 4.3.3)
    if (const uint32_t ds = draw_samples(g), ss = read_samples(g); ds || ss) {
        auto len = [](GLint a, GLint b) { return a < b ? int64_t{b} - a : int64_t{a} - b; };
        if ((ds && ss && ds != ss) || len(sx0, sx1) != len(dx0, dx1) || len(sy0, sy1) != len(dy0, dy1))
            return set_err(GL_INVALID_OPERATION);
    }
    flush_tris();
    // GL window coordinates to surface rows; huge rectangles are clipped to stay in 32 bits
    const int64_t dh = active_fb_height(g), sh = fb_read_height(g);
    int64_t dxs[2] = {dx0, dx1}, sxs[2] = {sx0, sx1};
    const bool dup = draw_up(g), sup = read_up(g);
    int64_t dys[2] = {dup ? dy0 : dh - dy0, dup ? dy1 : dh - dy1}, sys[2] = {sup ? sy0 : sh - sy0, sup ? sy1 : sh - sy1};
    constexpr int64_t kLim = int64_t{1} << 30;
    if (dxs[0] == dxs[1] || dys[0] == dys[1] || sxs[0] == sxs[1] || sys[0] == sys[1]) return;
    clamp_pair(dxs, sxs, -kLim, kLim);
    clamp_pair(dys, sys, -kLim, kLim);
    clamp_pair(sxs, dxs, -kLim, kLim);
    clamp_pair(sys, dys, -kLim, kLim);
    if (dxs[0] == dxs[1] || dys[0] == dys[1] || sxs[0] == sxs[1] || sys[0] == sys[1]) return;
    const int32_t d[4] = {static_cast<int32_t>(clamp_i64(dxs[0], kLim)), static_cast<int32_t>(clamp_i64(dys[0], kLim)),
                          static_cast<int32_t>(clamp_i64(dxs[1], kLim)), static_cast<int32_t>(clamp_i64(dys[1], kLim))};
    const int32_t s[4] = {static_cast<int32_t>(clamp_i64(sxs[0], kLim)), static_cast<int32_t>(clamp_i64(sys[0], kLim)),
                          static_cast<int32_t>(clamp_i64(sxs[1], kLim)), static_cast<int32_t>(clamp_i64(sys[1], kLim))};
    uint32_t clip[4] = {0, 0, active_fb_width(g), static_cast<uint32_t>(dh)};
    if (g.scissor_en) clip[0] = g.sc_x, clip[1] = g.sc_y, clip[2] = g.sc_w, clip[3] = g.sc_h;
    if (!clip[2] || !clip[3]) return;
    // Colour goes to every draw buffer (GL 3.0 section 4.3.3)
    // sRGB buffers decode and encode while GL_FRAMEBUFFER_SRGB is on, else their stored values are blitted
    const bool conv = misc_cap_on<GL_FRAMEBUFFER_SRGB>();
    auto view = [&](const GlImagePlace& at, abi::PipeFmt f) { return conv ? at.view : raw_view(at.view, f); };
    const GlImagePlace rc = fb_color_place(g);
    const abi::PipeFmt sf = view(rc, rf);
    uint32_t dcs[kMaxDrawBuffers] = {};
    const uint32_t nd = g.bound_fbo ? g.dfb.ncolors : window_draw_bos(g, dcs);
    for (uint32_t i = 0; (mask & GL_COLOR_BUFFER_BIT) && rc.handle && i < nd; ++i)
        if (const GlImagePlace dc = first_layer(g.bound_fbo ? g.dfb.color_at[i] : GlImagePlace{dcs[i], 0u, 0u}); dc.handle) {
            const abi::PipeFmt df = g.bound_fbo ? g.dfb.fmts[i] : kColorFmt;
            glsl_blit(dc.handle, dc.level, rc.handle, rc.level, d, s, clip, abi::kPipeBlitColor, filter == GL_LINEAR, dc.layer,
                      rc.layer, view(dc, df), sf);
            // Components the source lacks read as (0, 0, 0, 1), its storage may hold other values
            GLint bits[4];
            color_fmt_bits(rf, bits);
            uint32_t lack = base_comps(g.bound_fbo ? g.dfb.bases[i] : GL_RGBA) & ~base_comps(g.read_fbo ? g.rfb.color_base : GL_RGBA);
            for (uint32_t c = 0; c < 4; ++c) lack &= bits[c] ? ~0u : ~(1u << c);
            if (!lack) continue;
            int64_t lo[2], hi[2];
            blit_cover(d[0], d[2], s[0], s[2], fb_read_width(g), lo[0], hi[0]);
            blit_cover(d[1], d[3], s[1], s[3], static_cast<uint32_t>(sh), lo[1], hi[1]);
            for (uint32_t a = 0; a < 2; ++a) {
                lo[a] = lo[a] > clip[a] ? lo[a] : clip[a];
                hi[a] = hi[a] < int64_t{clip[a]} + clip[a + 2] ? hi[a] : int64_t{clip[a]} + clip[a + 2];
            }
            if (lo[0] >= hi[0] || lo[1] >= hi[1]) continue;
            const uint32_t r[4] = {static_cast<uint32_t>(lo[0]), static_cast<uint32_t>(lo[1]),
                                   static_cast<uint32_t>(hi[0] - lo[0]), static_cast<uint32_t>(hi[1] - lo[1])};
            glsl_fill_components(dc, df, r, lack);
        }
    uint32_t zmask = (zd ? abi::kPipeBlitDepth : 0u) | (zst && r24 ? abi::kPipeBlitStencil : 0u);
    // Whole texels copy fastest where the destination lacks the other aspect
    if (zd && r24 && !active_has_stencil(g)) zmask |= abi::kPipeBlitStencil;
    if (zst && !active_has_depth(g)) zmask |= abi::kPipeBlitDepth;
    const GlImagePlace from = fb_zs_place(g), to = first_layer(g.bound_fbo ? g.dfb.zs_at : GlImagePlace{dzs, 0u, 0u});
    if (zmask) glsl_blit(to.handle, to.level, from.handle, from.level, d, s, clip, zmask, false, to.layer, from.layer);
}

// --- Texture image queries ----------------------------------------------------------------------

// Texel of a texture image of the given base format into a client pixel. Components the base format lacks read as 0,
// alpha as 1 (GL 2.1 table 6.1)
static void pack_tex_texel(GLenum base, abi::PipeFmt fmt, const uint32_t* p, GLenum format, GLenum type, uint8_t* o) {
    if (fmt_is_int(fmt)) {
        int64_t c[4];
        int_load(fmt, p, c);
        if (base == GL_LUMINANCE_ALPHA || base == GL_LUMINANCE || base == GL_INTENSITY) c[1] = c[2] = 0;
        if (base == GL_INTENSITY) c[3] = 1;
        return px_pack_int(format, type, c, o);
    }
    float v[4];
    color_load(fmt, p, v);
    if (base == GL_LUMINANCE || base == GL_INTENSITY) v[1] = v[2] = 0.0f, v[3] = 1.0f;
    else if (base == GL_LUMINANCE_ALPHA) v[1] = v[2] = 0.0f;
    else if (base == GL_ALPHA) v[0] = v[1] = v[2] = 0.0f;
    else if (base == GL_RGB) v[3] = 1.0f;
    else if (base == GL_RED) v[1] = v[2] = 0.0f, v[3] = 1.0f;
    else if (base == GL_RG) v[2] = 0.0f, v[3] = 1.0f;
    px_pack(format, type, v, o, true, !fmt_is_float(fmt) && !fmt_is_snorm(fmt));
}

static void pack_ds_texel(const DsTexel& t, GLenum format, GLenum type, uint8_t* o) {
    if (format == GL_DEPTH_STENCIL) return px_pack_ds(type, t, o);
    const float v[4] = {format == GL_STENCIL_INDEX ? static_cast<float>(t.s) : static_cast<float>(t.z), 0.0f, 0.0f, 1.0f};
    px_pack(format, type, v, o, true);
}

void glint::read_comp_slice(const GlCompImage& im, uint32_t x, uint32_t y, uint32_t w, uint32_t h, GLenum format, GLenum type,
                            uint8_t* dst, size_t stride, size_t bpp) {
    const GlContext& g = ctx();
    DynArray<uint32_t> px{};
    if (!comp_decode_half(im, x, y, w, h, px)) return px.release();
    dst += g.pack_skip_rows * stride + g.pack_skip_px * bpp;
    const GLenum base = base_internal_format(static_cast<GLint>(im.ifmt));
    const bool sgn = gpu::bc::is_signed(im.fmt);
    for (uint32_t r = 0; r < h; ++r)
        for (uint32_t c = 0; c < w; ++c) {
            uint8_t* o = dst + r * stride + c * bpp;
            if (gpu::bc::is_wide(im.fmt)) {
                const auto* hf = reinterpret_cast<const uint16_t*>(px.data) + 4u * (size_t{r} * w + c);
                const float v[4] = {gpu::sw::h2f(hf[0]), gpu::sw::h2f(hf[1]), gpu::sw::h2f(hf[2]), 1.0f};
                px_pack(format, type, v, o, true, false);
                continue;
            }
            const uint32_t t = px[size_t{r} * w + c];
            const float v[4] = {comp_snorm(t >> 16), base == GL_RG ? comp_snorm(t >> 8) : 0.0f, 0.0f, 1.0f};
            if (sgn) px_pack(format, type, v, o, true, false);
            else pack_tex_texel(base, kColorFmt, &t, format, type, o);
        }
    px.release();
}

// Decoded texels of a compressed image with the pack pixel store state
static void read_comp_image(const GlCompImage& im, GLenum format, GLenum type, void* pixels) {
    const GlContext& g = ctx();
    const void* p = pixels;
    if (!px_buffer_ptr(true, format, type, static_cast<GLsizei>(im.w), static_cast<GLsizei>(im.h),
                       static_cast<GLsizei>(im.d), p) || !p) return;
    const size_t bpp = px_bytes(format, type), row_px = g.pack_row_len ? g.pack_row_len : im.w;
    const size_t align = g.pack_align ? g.pack_align : 1u, stride = (row_px * bpp + align - 1u) & ~(align - 1u);
    for (uint32_t z = 0; z < im.d; ++z) {
        const size_t img = im.d > 1u ? (g.pack_img_height ? g.pack_img_height : im.h) * (size_t{g.pack_skip_imgs} + z) : 0u;
        read_comp_slice(comp_layer(im, z), 0u, 0u, im.w, im.h, format, type, static_cast<uint8_t*>(const_cast<void*>(p)) + img * stride, stride, bpp);
    }
    px_buffer_written();
}

void glGetTexImage(GLenum target, GLint level, GLenum format, GLenum type, GLvoid* pixels) {
    if (begin_reject()) return;
    GlContext& g = ctx();
    const uint32_t face = cube_face(target), k = face < kCubeFaces ? kTgtCube : tex_img_tgt(target);
    if (k == kTgtCount || target == GL_TEXTURE_CUBE_MAP) return set_err(GL_INVALID_ENUM);
    if (level < 0 || level >= static_cast<GLint>(abi::kMaxTexLevels)) return set_err(GL_INVALID_VALUE);
    if (const GLenum e = format == GL_STENCIL_INDEX && !stencil_tex_ok() ? GL_INVALID_ENUM : px_error(format, type)) return set_err(e);
    GlTexture* tp = find_tex(g, g.tex_units[g.active_tex_unit].bound[k]);
    uint32_t w, h, d = 1u, stored = 0u;
    if (!tp || !g.shm_buf) return;
    if (const GlCompImage* ci = comp_find(*tp, static_cast<uint32_t>(level), face)) {
        if (depth_base(format) || int_pixels(format)) return set_err(GL_INVALID_OPERATION);
        return read_comp_image(*ci, format, type, pixels);
    }
    // Images kept apart from the mip chain read from their own texture
    if (TexPlace at; g.glsl && tex_place(*tp, static_cast<uint32_t>(level), face, at)) w = at.w, h = at.h, d = at.d, stored = at.stored ? at.handle : 0u;
    else if (!tex_image(g, *tp, static_cast<uint32_t>(level), w, h, face)) return;
    GlTexture& t = *tp;
    if (!read_agrees(t.base_fmt, format) || int_pixels(format) != fmt_is_int(image_fmt(t.base_fmt, t.ifmt)))
        return set_err(GL_INVALID_OPERATION);
    const uint32_t slices = stored ? d : tex_slices(t, t.depth, static_cast<uint32_t>(level));
    const void* p = pixels;
    const GLsizei sw = static_cast<GLsizei>(w), sh = static_cast<GLsizei>(h);
    const GLsizei sd = tex_stacked(t) || slices > 1u ? static_cast<GLsizei>(slices) : 0; // 0: no image pack state
    if (!px_buffer_ptr(true, format, type, sw, sh, sd, p)) return;
    if (!(pixels = const_cast<void*>(p))) return;
    struct Written { ~Written() { px_buffer_written(); } } written;
    const size_t bpp = px_bytes(format, type);
    const size_t row_px = g.pack_row_len ? g.pack_row_len : w;
    const size_t align = g.pack_align ? g.pack_align : 1u;
    const size_t stride = (row_px * bpp + align - 1u) & ~(align - 1u);
    const bool is3d = sd > 0; // images of 3D and array textures follow each other at GL_PACK_IMAGE_HEIGHT rows
    const size_t img_rows = is3d && g.pack_img_height ? g.pack_img_height : h, skip = is3d ? g.pack_skip_imgs : 0u;
    for (uint32_t z = 0; z < slices; ++z)
        read_tex_slice(g, t, static_cast<uint32_t>(level), face < kCubeFaces && !stored ? face : z, w, h, format, type,
                       static_cast<uint8_t*>(pixels) + (size_t{z} + skip) * img_rows * stride, stride, bpp, stored);
}

namespace glint {

// Integer format with the texel layout of a float format, kNone for others
static abi::PipeFmt float_bits(abi::PipeFmt f) {
    using F = abi::PipeFmt;
    const F b = f == F::kR16Float ? F::kR16Uint : f == F::kR16G16Float ? F::kR16G16Uint : f == F::kR16G16B16A16Float ? F::kR16G16B16A16Uint
              : f == F::kR32Float ? F::kR32Uint : f == F::kR32G32Float ? F::kR32G32Uint : f == F::kR32G32B32A32Float ? F::kR32G32B32A32Uint : F::kNone;
    return b != F::kNone && (glsl_fmt_caps(b, 0u) & abi::kFmtCapRender) ? b : F::kNone; // all of these are textures
}

// Rectangle of one image of a texture level into client memory with the pack pixel store state (GL 2.1 section 6.1.4).
void read_tex_slice(GlContext& g, GlTexture& t, uint32_t level, uint32_t z, uint32_t w, uint32_t h, GLenum format,
                    GLenum type, uint8_t* dst, size_t stride, size_t bpp, uint32_t stored, uint32_t x, uint32_t y) {
    flush_tris();
    tex_resolve(t);
    const bool depth = depth_base(t.base_fmt);
    const abi::PipeFmt fmt = image_fmt(t.base_fmt, z < kCubeFaces && t.target == GL_TEXTURE_CUBE_MAP ? t.face_ifmt[z] : t.ifmt);
    const GLenum base = t.base_fmt;
    const uint32_t words = fmt_words(fmt);
    // Level source bottom-up: scratch copies of bands of the pipe level in its storage format, else the fixed-function BO
    uint32_t src = t.gem_handle, src_level = level, tmp = 0u, rows = h;
    abi::PipeFmt view = stored ? abi::PipeFmt::kNone : tex_view_fmt(t);
    if (g.glsl && t.pipe_handle) {
        if (t.pipe_stale) tex_pipe_refresh(t);
        const size_t fit = kMaxReadBytes / (size_t{w} * words * 4u);
        if (fit < rows) rows = fit ? static_cast<uint32_t>(fit) : 1u;
        // Floats stored with fewer components copy as integers: a conversion would change the bits of NaN
        const abi::PipeFmt bits = !stored && t.pipe_fmt != fmt ? float_bits(t.pipe_fmt) : abi::PipeFmt::kNone;
        const bool raw = bits != abi::PipeFmt::kNone && float_bits(fmt) != abi::PipeFmt::kNone;
        if (raw) view = bits;
        if (!(tmp = gem_new(w, rows, raw ? float_bits(fmt) : fmt))) return set_err(GL_OUT_OF_MEMORY);
        src = tmp, src_level = 0u;
    } else if (depth || z) {
        return;
    }
    const PxRow direct = depth ? PxRow::kNone : px_row_kind(fmt, base, format, type);
    auto read = [&](uint32_t y0, uint32_t n) {
        RectReader rd(src, src_level, tmp ? 0u : x, tmp ? 0u : y + y0, w, n, words);
        for (ReadTile tile; rd.next(tile);)
            for (uint32_t r = 0; r < tile.h; ++r) {
                const uint32_t* row = tile.row(r);
                uint8_t* o = dst + (g.pack_skip_rows + y0 + tile.y + r) * stride + (g.pack_skip_px + tile.x) * bpp;
                if (direct != PxRow::kNone) {
                    px_row(direct, o, row, tile.w, format, base == GL_RGBA);
                    continue;
                }
                for (uint32_t c = 0; c < tile.w; ++c, o += bpp) {
                    if (depth) pack_ds_texel(ds_load(fmt, row + size_t{c} * words), format, type, o);
                    else pack_tex_texel(base, fmt, row + size_t{c} * words, format, type, o);
                }
            }
    };
    for (uint32_t y0 = 0; y0 < h; y0 += rows) {
        const uint32_t n = h - y0 < rows ? h - y0 : rows;
        if (tmp) {
            const int32_t d[4] = {0, 0, static_cast<int32_t>(w), static_cast<int32_t>(n)};
            const int32_t s[4] = {static_cast<int32_t>(x), static_cast<int32_t>(y + y0), static_cast<int32_t>(x + w), static_cast<int32_t>(y + y0 + n)};
            const uint32_t clip[4] = {0, 0, w, n};
            glsl_blit(tmp, 0, stored ? stored : t.pipe_handle, stored ? 0u : t.view_level + level, d, s, clip, rt_mask(fmt), false, 0,
                      stored ? z : t.view_layer + z, abi::PipeFmt::kNone, view);
        }
        read(y0, n);
    }
    if (tmp) gem_free(tmp);
}

// glGenerateMipmap on the CPU (GL 2.1 section 3.8.8, ARB_framebuffer_object): each level is the box filter of
// the one above over every dimension longer than 1, from the base level up to q. Images pass through the
// float pixel transfer code, so every base format the GL stores reduces the same way.
void tex_gen_mips_cpu(GlTexture& t) {
    state_changed(kSgTexObj);
    GlContext& g = ctx();
    const uint32_t base = t.base_level > 0 ? static_cast<uint32_t>(t.base_level) : 0u;
    const bool is3d = t.target == GL_TEXTURE_3D;
    uint32_t w = level_dim(t.width, base), h = level_dim(t.height, base), d = tex_slices(t, t.depth, base);
    const uint32_t top = t.pipe_levels ? t.pipe_levels - 1u : 0u;
    const uint32_t q = t.max_level >= 0 && static_cast<uint32_t>(t.max_level) < top ? static_cast<uint32_t>(t.max_level) : top;
    if (base >= q) return;
    const PlainTransfer plain;
    const bool srgb = color_fmt(t.ifmt) == kSrgbFmt && t.srgb_decode == GL_DECODE_EXT; // averages in linear space
    gpu::Vec<float> src, dst, enc;
    if (!src.resize(size_t{w} * h * d * 4u)) return set_err(GL_OUT_OF_MEMORY);
    const size_t row = size_t{w} * 16u;
    for (uint32_t z = 0; z < d; ++z)
        read_tex_slice(g, t, base, z, w, h, GL_RGBA, GL_FLOAT, reinterpret_cast<uint8_t*>(src.data() + size_t{z} * w * h * 4u),
                       row, 16u, 0u);
    for (size_t i = 0; srgb && i < src.size(); ++i)
        if (i % 4u != 3u) src[i] = gpu::sw::srgb_decode(src[i]);
    for (uint32_t l = base + 1u; l <= q; ++l) {
        const uint32_t dw = w > 1u ? w / 2u : 1u, dh = h > 1u ? h / 2u : 1u, dd = is3d && d > 1u ? d / 2u : d;
        if (!dst.resize(size_t{dw} * dh * dd * 4u)) return set_err(GL_OUT_OF_MEMORY);
        const uint32_t fx = w > 1u ? 2u : 1u, fy = h > 1u ? 2u : 1u, fz = is3d && d > 1u ? 2u : 1u;
        const float inv = 1.0f / static_cast<float>(fx * fy * fz);
        for (uint32_t z = 0; z < dd; ++z)
            for (uint32_t y = 0; y < dh; ++y)
                for (uint32_t x = 0; x < dw; ++x) {
                    float acc[4] = {};
                    for (uint32_t k = 0; k < fz; ++k)
                        for (uint32_t j = 0; j < fy; ++j)
                            for (uint32_t i = 0; i < fx; ++i) {
                                const float* p = src.data() + ((size_t{z * fz + k} * h + y * fy + j) * w + x * fx + i) * 4u;
                                for (int c = 0; c < 4; ++c) acc[c] += p[c];
                            }
                    float* o = dst.data() + ((size_t{z} * dh + y) * dw + x) * 4u;
                    for (int c = 0; c < 4; ++c) o[c] = acc[c] * inv;
                }
        if (srgb && !enc.copy_from(dst)) return set_err(GL_OUT_OF_MEMORY);
        for (size_t i = 0; srgb && i < enc.size(); ++i)
            if (i % 4u != 3u) enc[i] = gpu::sw::srgb_encode(enc[i]);
        glsl_tex_image(t, l, 0, 0, dw, dh, dw, GL_RGBA, GL_FLOAT, srgb ? enc.data() : dst.data(), true, false, 0, dd);
        if (!src.copy_from(dst)) return set_err(GL_OUT_OF_MEMORY);
        w = dw, h = dh, d = dd;
    }
}

} // namespace glint
