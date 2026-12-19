// OpenGL client library: textures, vertex arrays, and core draw calls
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "gl/gl_ctx_int.h"

using namespace glint;

void glGenTextures(GLsizei n, GLuint* textures) {
    if (begin_reject()) return;
    if (n < 0) return set_err(GL_INVALID_VALUE);
    if (!textures || n == 0) return;
    GlContext& g = ctx();
    GLsizei out = 0;
    for (size_t i = 0; i < g.textures.count && out < n; ++i) {
        if (!g.textures[i].allocated) {
            init_tex(g.textures[i]);
            textures[out++] = static_cast<GLuint>(i + 1u);
        }
    }
    while (out < n) {
        const size_t idx = g.textures.count;
        if (!g.textures.resize(idx + 1u)) { set_err(GL_OUT_OF_MEMORY); break; }
        init_tex(g.textures[idx]);
        textures[out++] = static_cast<GLuint>(idx + 1u);
    }
}

void glDeleteTextures(GLsizei n, const GLuint* textures) {
    state_changed(kSgTexObj);
    if (begin_reject()) return;
    if (n < 0) return set_err(GL_INVALID_VALUE);
    if (!textures || n == 0) return;
    GlContext& g = ctx();
    flush_tris();
    flush_cs();
    for (GLsizei i = 0; i < n; ++i) {
        const GLuint id = textures[i];
        GlTexture* tp = id < kDefTex ? find_tex(g, id) : nullptr;
        if (!tp || !tp->allocated) continue;
        GlTexture& t = *tp;
        tex_detach(id);
        label_drop(GL_TEXTURE, id);
        glsl_tex_delete(t);
        if (t.gem_handle != 0u) {
            abi::DrmReq cl{};
            cl.op = static_cast<uint32_t>(abi::DrmOp::kGemClose);
            cl.handle = t.gem_handle;
            abi::DrmResp clr{};
            drm_call(cl, &clr);
        }
        t.allocated = false;
        t.gem_handle = 0u;
        if (t.buffer) t.buffer = 0u, sweep_buffers();
        for (size_t u = 0u; u < kMaxTexUnits; ++u)
            for (uint32_t k = 0; k < kTgtCount; ++k)
                if (g.tex_units[u].bound[k] == id) g.tex_units[u].bound[k] = kDefTex + k, g.state_dirty = true;
    }
}

namespace {
// Texture objects exist from their first bind (GL 2.1 section 3.8.12)
GlTexture* named_tex(GlContext& g, GLuint id) {
    GlTexture* t = id && id < kDefTex ? find_tex(g, id) : nullptr;
    return t && t->allocated && t->target ? t : nullptr;
}
} // namespace

GLboolean glIsTexture(GLuint texture) {
    if (begin_reject()) return GL_FALSE;
    return named_tex(ctx(), texture) ? GL_TRUE : GL_FALSE;
}

// All texture objects are resident: GL_TRUE leaves residences unchanged
GLboolean glAreTexturesResident(GLsizei n, const GLuint* textures, GLboolean* residences) {
    if (core_rejects()) return GL_FALSE;
    if (begin_reject()) return GL_FALSE;
    if (n < 0) return set_err(GL_INVALID_VALUE), GL_FALSE;
    (void)residences;
    for (GLsizei i = 0; i < n; ++i)
        if (!textures || !named_tex(ctx(), textures[i])) return set_err(GL_INVALID_VALUE), GL_FALSE;
    return GL_TRUE;
}

void glPrioritizeTextures(GLsizei n, const GLuint* textures, const GLclampf* priorities) {
    if (core_rejects()) return;
    if (n < 0) return set_err(GL_INVALID_VALUE);
    if (n && (!textures || !priorities)) return;
    // Compiled with a copy of the names and priorities
    const size_t un = static_cast<size_t>(n);
    gpu::Vec<uint32_t> d;
    if (!d.resize(un * 2u)) return set_err(GL_OUT_OF_MEMORY);
    for (size_t i = 0; i < un; ++i) d[i] = textures[i], __builtin_memcpy(&d[un + i], &priorities[i], 4);
    auto run = [un](const void* p) {
        const auto* v = static_cast<const uint32_t*>(p);
        for (size_t i = 0; i < un; ++i) {
            float f;
            __builtin_memcpy(&f, &v[un + i], 4);
            if (GlTexture* t = named_tex(ctx(), v[i])) t->priority = f < 0.0f ? 0.0f : f > 1.0f ? 1.0f : f;
        }
    };
    if (gl_compile_data(un ? d.data() : nullptr, un * 8u, run)) return;
    run(d.data());
}

// A texture object takes the target of its first bind (GL 2.1 section 3.8.12).
void glBindTexture(GLenum target, GLuint texture) {
    state_changed(kSgTex | kSgFf);
    const uint32_t k = tex_tgt(target);
    if (!tgt_ok(k)) return set_err(GL_INVALID_ENUM);
    if (dl_record(DlOp{DlOpKind::kBindTex, texture, {static_cast<float>(target)}})) return;
    if (begin_reject()) return;
    GlContext& g = ctx();
    if (texture >= kDefTex) return set_err(GL_INVALID_VALUE);
    if (texture == 0u) texture = kDefTex + k;
    {
        if (g.core && texture < kDefTex && !find_tex(g, texture)) return set_err(GL_INVALID_OPERATION); // not from glGenTextures
        GlTexture* t = ensure_tex(g, texture);
        if (!t) return set_err(GL_OUT_OF_MEMORY);
        if (t->target && t->target != target) return set_err(GL_INVALID_OPERATION);
        if (!t->target) tex_set_target(*t, target);
    }
    if (g.tex_units[g.active_tex_unit].bound[k] == texture) return;
    flush_tris();
    g.tex_units[g.active_tex_unit].bound[k] = texture;
    g.state_dirty = true;
}

void glTexEnvi(GLenum target, GLenum pname, GLint param) {
    if (core_rejects()) return;
    state_changed(kSgTex | kSgFf | kSgBuiltin);
    if (gl_compile([=] { glTexEnvi(target, pname, param); })) return;
    if (target == GL_TEXTURE_FILTER_CONTROL) return glTexEnvf(target, pname, static_cast<float>(param));
    if (target == GL_POINT_SPRITE) {
        if (pname != GL_COORD_REPLACE) return set_err(GL_INVALID_ENUM);
        if (param != GL_TRUE && param != GL_FALSE) return set_err(GL_INVALID_VALUE);
        GlContext& g = ctx();
        const uint32_t bit = 1u << g.active_tex_unit;
        g.coord_replace = param ? g.coord_replace | bit : g.coord_replace & ~bit;
        return;
    }
    if (target != GL_TEXTURE_ENV) return set_err(GL_INVALID_ENUM);
    if (pname == GL_RGB_SCALE || pname == GL_ALPHA_SCALE) return glTexEnvf(target, pname, static_cast<float>(param));
    GlTexUnit& tu = ctx().tex_units[ctx().active_tex_unit];
    const GLenum e = static_cast<GLenum>(param);
    // Values of GL 2.1 tables 3.22 - 3.24
    const bool combine = e == GL_REPLACE || e == GL_MODULATE || e == GL_ADD || e == GL_ADD_SIGNED ||
                         e == GL_INTERPOLATE || e == GL_SUBTRACT;
    const bool alpha_op = e == GL_SRC_ALPHA || e == GL_ONE_MINUS_SRC_ALPHA;
    GLenum* dst = nullptr;
    bool ok = false;
    if (pname == GL_TEXTURE_ENV_MODE) {
        dst = &tu.env_mode;
        ok = e == GL_MODULATE || e == GL_DECAL || e == GL_BLEND || e == GL_REPLACE || e == GL_ADD || e == GL_COMBINE;
    } else if (pname == GL_COMBINE_RGB) {
        dst = &tu.combine_rgb, ok = combine || e == GL_DOT3_RGB || e == GL_DOT3_RGBA;
    } else if (pname == GL_COMBINE_ALPHA) {
        dst = &tu.combine_alpha, ok = combine;
    } else if ((pname >= GL_SOURCE0_RGB && pname <= GL_SOURCE2_RGB) ||
               (pname >= GL_SOURCE0_ALPHA && pname <= GL_SOURCE2_ALPHA)) {
        dst = pname <= GL_SOURCE2_RGB ? &tu.src_rgb[pname - GL_SOURCE0_RGB] : &tu.src_alpha[pname - GL_SOURCE0_ALPHA];
        ok = e == GL_TEXTURE || (e >= GL_TEXTURE0 && e < GL_TEXTURE0 + tex_unit_limit()) || e == GL_CONSTANT ||
             e == GL_PRIMARY_COLOR || e == GL_PREVIOUS;
    } else if (pname >= GL_OPERAND0_RGB && pname <= GL_OPERAND2_RGB) {
        dst = &tu.op_rgb[pname - GL_OPERAND0_RGB], ok = alpha_op || e == GL_SRC_COLOR || e == GL_ONE_MINUS_SRC_COLOR;
    } else if (pname >= GL_OPERAND0_ALPHA && pname <= GL_OPERAND2_ALPHA) {
        dst = &tu.op_alpha[pname - GL_OPERAND0_ALPHA], ok = alpha_op;
    }
    if (!ok || !fixed_env_ok(pname, e)) return set_err(GL_INVALID_ENUM);
    flush_tris();
    *dst = e;
    ctx().state_dirty = true;
}

void glTexEnvf(GLenum target, GLenum pname, GLfloat param) {
    if (core_rejects()) return;
    state_changed(kSgTex | kSgFf | kSgBuiltin);
    if (gl_compile([=] { glTexEnvf(target, pname, param); })) return;
    if (target == GL_TEXTURE_FILTER_CONTROL) {
        if (pname != GL_TEXTURE_LOD_BIAS) return set_err(GL_INVALID_ENUM);
        flush_tris();
        ctx().tex_units[ctx().active_tex_unit].lod_bias = param;
        ctx().state_dirty = true;
        return;
    }
    if (target == GL_TEXTURE_ENV && (pname == GL_RGB_SCALE || pname == GL_ALPHA_SCALE)) {
        // Scales are 1, 2 or 4 (GL 2.1 section 3.8.13)
        if (param != 1.0f && param != 2.0f && param != 4.0f) return set_err(GL_INVALID_VALUE);
        flush_tris();
        GlTexUnit& tu = ctx().tex_units[ctx().active_tex_unit];
        (pname == GL_RGB_SCALE ? tu.rgb_scale : tu.alpha_scale) = param;
        ctx().state_dirty = true;
        return;
    }
    glTexEnvi(target, pname, static_cast<GLint>(param));
}

void glTexEnvfv(GLenum target, GLenum pname, const GLfloat* params) {
    if (core_rejects()) return;
    state_changed(kSgTex | kSgFf | kSgBuiltin);
    if (gl_compile_data(params, (pname == GL_TEXTURE_ENV_COLOR ? 4u : 1u) * sizeof(GLfloat), [=](const void* d_) { glTexEnvfv(target, pname, static_cast<const GLfloat*>(d_)); })) return;
    if (target == GL_TEXTURE_ENV && pname == GL_TEXTURE_ENV_COLOR && params) {
        flush_tris();
        GlTexUnit& tu = ctx().tex_units[ctx().active_tex_unit];
        for (int i = 0; i < 4; ++i) tu.env_color[i] = params[i];
        ctx().state_dirty = true;
    } else if (params) {
        glTexEnvf(target, pname, params[0]);
    }
}

// 1D images are stored as width x 1 two-dimensional images.
// Argument errors of GL 2.1 section 3.8.1 for an image of target k: levels up to log2 of the maximum size,
// each at most 2^(k - level) + 2 border wide. Proxy images only update the proxy state. True to specify the image.
bool glint::tex_image_args(uint32_t k, bool proxy, GLint level, GLint internalformat, GLsizei width, GLsizei height,
                           GLsizei depth, GLint border, GLenum format, GLenum type) {
    if (const GLenum e = px_error(format, type)) return set_err(e), false;
    if (const GlTexture* t = proxy ? nullptr : find_tex(ctx(), ctx().tex_units[ctx().active_tex_unit].bound[k]); t && t->immutable)
        return set_err(GL_INVALID_OPERATION), false;
    const GLenum base = ifmt_removed(static_cast<GLenum>(internalformat)) ? GL_NONE : base_internal_format(internalformat);
    // S3TC and RGTC images are two-dimensional, in layers too, BPTC also in slices, all without border
    if (comp_fmt(internalformat) != abi::PipeFmt::kNone) {
        if (k != kTgt2D && k != kTgtCube && !comp_sliced(k, internalformat)) return set_err(k == kTgt3D && gpu::bc::is_etc2(comp_fmt(internalformat)) ? GL_INVALID_OPERATION : GL_INVALID_ENUM), false;
        if (border) return set_err(GL_INVALID_OPERATION), false;
    }
    const uint32_t max = k == kTgt3D ? max_tex_3d_size() : k == kTgtCube || k == kTgtCubeArray ? max_cube_size()
                       : k == kTgtRect ? max_rect_size() : k >= kTgtFixed && !max_tex_layers() ? 0u : max_tex_size();
    int32_t maxl = 0;
    while (k != kTgtRect && (max >> maxl) > 1u) ++maxl;
    // Rectangles have one level and no border (ARB_texture_rectangle)
    if (k == kTgtRect && border) return set_err(GL_INVALID_VALUE), false;
    // Cube map faces are square (GL 2.1 section 3.8.1); proxies of other sizes do not fit
    if (!proxy && ((k == kTgtCube && width != height) || (k == kTgtCubeArray && (width != height || depth % 6)))) return set_err(GL_INVALID_VALUE), false;
    if (base == GL_NONE || level < 0 || level > maxl || width < 0 || height < 0 || depth < 0 ||
        (border != 0 && border != 1) ||
        (border && (width < 2 || k == kTgtCubeArray || (k != kTgt1D && k != kTgt1DArray && height < 2) || (k == kTgt3D && depth < 2))))
        return set_err(GL_INVALID_VALUE), false;
    if (!format_agrees(base, format) || (k == kTgt3D && depth_base(base)) ||
        int_pixels(format) != fmt_is_int(color_fmt(static_cast<GLenum>(internalformat))))
        return set_err(GL_INVALID_OPERATION), false;
    if (!fixed_image_ok(k, base, static_cast<uint32_t>(width - 2 * border), k == kTgt1D ? 1u : static_cast<uint32_t>(height - 2 * border)))
        return set_err(GL_INVALID_VALUE), false;
    const int64_t lim = max ? int64_t{max >> level} + 2 * border : 0;
    // Images above the texture memory budget are too large, like Mesa's max_texture_mb (gallium default 1024)
    const uint64_t faces = k == kTgtCube ? kCubeFaces : 1u;
    const uint32_t texel = fmt_words(image_fmt(base, static_cast<GLenum>(internalformat))) * 4u;
    const uint64_t bytes = uint64_t(width) * uint64_t(height) * uint64_t(depth) * texel * faces;
    const bool sized = bytes <= uint64_t{kMaxTextureMbytes} << 20;
    // Layers of array textures have a limit of their own, the same on every level (EXT_texture_array)
    const int64_t layers = k >= kTgtFixed ? max_tex_layers() : 0;
    const bool fits = width <= lim && height <= (k == kTgt1DArray ? layers : lim) && depth <= (tgt_depth_layers(k) ? layers : lim) &&
                      ((k != kTgtCube && k != kTgtCubeArray) || width == height) && (k != kTgtCubeArray || depth % 6 == 0);
    if (proxy) {
        ctx().proxy[k] = fits && sized ? GlProxy{static_cast<uint32_t>(level), static_cast<uint32_t>(width),
                                        static_cast<uint32_t>(height), static_cast<uint32_t>(depth),
                                        static_cast<GLenum>(internalformat), base, 0u, false}
                              : GlProxy{};
        return false;
    }
    if (!fits) return set_err(GL_INVALID_VALUE), false;
    if (!sized) return set_err(GL_OUT_OF_MEMORY), false;
    return true;
}

// The same for images of uncompressed texels, which ETC2 and EAC formats do not take (GL 4.6 table 8.14) but for glTexStorage
static bool texel_image_args(uint32_t k, bool proxy, GLint level, GLint internalformat, GLsizei width, GLsizei height, GLsizei depth,
                             GLint border, GLenum format, GLenum type) {
    if (!tex_image_args(k, proxy, level, internalformat, width, height, depth, border, format, type)) return false;
    if (!gpu::bc::is_etc2(comp_fmt(internalformat))) return true;
    const GlTexture* t = proxy ? nullptr : find_tex(ctx(), ctx().tex_units[ctx().active_tex_unit].bound[k]);
    return (t && t->storage_levels) || (set_err(GL_INVALID_OPERATION), false);
}

namespace {
// Texture borders are stripped like Mesa does for gallium drivers: the image keeps its interior, the unpack
// state skips the border texels for the duration of the call
struct StripBorder {
    GlContext& g;
    uint32_t rl, ih, sp, sr, si;
    StripBorder(uint32_t k, GLsizei& w, GLsizei& h, GLsizei& d)
        : g(ctx()), rl(g.unpack_row_len), ih(g.unpack_img_height), sp(g.unpack_skip_px), sr(g.unpack_skip_rows),
          si(g.unpack_skip_imgs) {
        if (!rl) g.unpack_row_len = static_cast<uint32_t>(w);
        if (!ih) g.unpack_img_height = static_cast<uint32_t>(h);
        ++g.unpack_skip_px, w -= 2;
        if (k != kTgt1D && k != kTgt1DArray) ++g.unpack_skip_rows, h -= 2;
        if (k == kTgt3D) ++g.unpack_skip_imgs, d -= 2;
    }
    ~StripBorder() {
        g.unpack_row_len = rl, g.unpack_img_height = ih, g.unpack_skip_px = sp, g.unpack_skip_rows = sr;
        g.unpack_skip_imgs = si;
    }
};
} // namespace

// Level 0 storage of the plain BO the triangle commands sample; want_fmt is the GlTexture::tex_fmt code
bool glint::tex_gem_alloc(GlTexture& tex, uint32_t w, uint32_t h, uint8_t want_fmt) {
    GlContext& g = ctx();
    if (tex.gem_handle == 0u || tex.width != w || tex.height != h || tex.tex_fmt != want_fmt) {
        if (tex.gem_handle != 0u) {
            abi::DrmReq cl{};
            cl.op = static_cast<uint32_t>(abi::DrmOp::kGemClose);
            cl.handle = tex.gem_handle;
            abi::DrmResp clr{};
            drm_call(cl, &clr);
            tex.gem_handle = 0u;
        }
        abi::DrmReq tgc{};
        tgc.op = static_cast<uint32_t>(abi::DrmOp::kGemCreate);
        tgc.flags = abi::kGemFlagVram, tgc.x = abi::kTexUseSampled;
        if (want_fmt == 1u)      tgc.flags |= abi::kGemFlagFmtRgb565;
        else if (want_fmt == 2u) tgc.flags |= abi::kGemFlagFmtArgb4444;
        else if (want_fmt == 3u) tgc.flags |= abi::kGemFlagFmtArgb1555;
        if ((g.caps & abi::kDrmCapTex16) != 0u &&
            ((g.caps & abi::kDrmCapTexAny) != 0u || ((w & (w - 1u)) == 0u && (h & (h - 1u)) == 0u))) {
            tgc.flags |= abi::kGemFlagMipmap;
        }
        tgc.width = w; tgc.height = h; tgc.bpp = (want_fmt != 0u) ? 16u : 32u;
        abi::DrmResp tr{};
        if (!drm_call(tgc, &tr) || tr.handle == 0u) return set_err(GL_OUT_OF_MEMORY), false;
        tex.gem_handle = tr.handle;
        tex.width = w; tex.height = h;
        tex.tex_fmt = want_fmt;
        tex.has_mips = false;
        tex.gem_mips = (tgc.flags & abi::kGemFlagMipmap) != 0u;
    }
    return true;
}

void glint::tex_gem_write(GlTexture& t, uint32_t level, uint32_t x, uint32_t y, uint32_t w, uint32_t h, GLenum format,
                          GLenum type, const void* pixels) {
    if (level < abi::kMaxTexLevels) upload_tex_subrect(t.gem_handle, level, t.tex_fmt, t.base_fmt, x, y, w, h, format, type, pixels);
}

static void tex_image_pipe2d(uint32_t k, uint32_t face, GLint level, GLint internalformat, GLsizei width,
                             GLsizei height, GLint border, GLenum format, GLenum type, const void* pixels);
static void tex_sub_image_pipe2d(uint32_t k, uint32_t face, GLint level, GLint xoffset, GLint yoffset, GLsizei width,
                                 GLsizei height, GLenum format, GLenum type, const void* pixels);

void glint::tex_image_12(GLenum target, GLint level, GLint internalformat, GLsizei width, GLsizei height, GLint border,
                  GLenum format, GLenum type, const void* pixels) {
    if (!old_3d(ctx())) return tex_image_pipe2d(tex_tgt(target), kCubeFaces, level, internalformat, width, height, border, format, type, pixels);
    const GLenum base = base_internal_format(internalformat);
    if (!texel_image_args(tex_tgt(target), false, level, internalformat, width, height, 1, border, format, type)) return;
    if (border) {
        GLsizei d = 1;
        StripBorder sb(tex_tgt(target), width, height, d);
        return tex_image_12(target, level, internalformat, width, height, 0, format, type, pixels);
    }
    GlContext& g = ctx();
    const uint32_t btex = g.tex_units[g.active_tex_unit].bound[tex_tgt(target)];
    if (!g.ready) return;
    GlTexture* texp = ensure_tex(g, btex);
    if (!texp) return;
    if (!width || !height) return glsl_tex_undefine(*texp, static_cast<uint32_t>(level));
    if (comp_fmt(internalformat) != abi::PipeFmt::kNone)
        return comp_tex_image(*texp, kTgt2D, kCubeFaces, static_cast<uint32_t>(level), static_cast<GLenum>(internalformat),
                              static_cast<uint32_t>(width), static_cast<uint32_t>(height), 1u, format, type, pixels);
    flush_tris();
    tex_resolve(*texp);
    if (level == 0) texp->base_fmt = base, texp->ifmt = static_cast<GLenum>(internalformat);
    flush_cs();

    GlTexture& tex = *texp;
    const uint32_t w = static_cast<uint32_t>(width), h = static_cast<uint32_t>(height);
    if (level > 0) {
        glsl_tex_image(tex, static_cast<uint32_t>(level), 0u, 0u, w, h, w, format, type, pixels, true);
        if (tex.gem_handle != 0u && pixels && static_cast<uint32_t>(level) < abi::kMaxTexLevels) {
            upload_tex_subrect(tex.gem_handle, static_cast<uint32_t>(level), tex.tex_fmt, tex.base_fmt, 0u, 0u, w, h, format, type, pixels);
            tex.has_mips = true;
            g.state_dirty = true;
        }
        tex_changed(tex);
        return;
    }

    // Choose 16-bit hardware texture format when supported (2x less PCI/VRAM bandwidth).
    uint8_t want_fmt = 0u;
    if ((g.caps & abi::kDrmCapTex16) != 0u && w >= 8u && h >= 8u &&
        (w & (w - 1u)) == 0u && (h & (h - 1u)) == 0u) {
        if (type == GL_UNSIGNED_SHORT_5_6_5 || format == GL_RGB || format == GL_BGR ||
            format == GL_LUMINANCE || internalformat == GL_RGB || internalformat == 3) {
            want_fmt = 1u; // RGB565
        } else if (type == GL_UNSIGNED_SHORT_4_4_4_4) {
            want_fmt = 2u; // ARGB4444
        } else if (type == GL_UNSIGNED_SHORT_5_5_5_1) {
            want_fmt = 3u; // ARGB1555
        }
    }

    if (!tex_gem_alloc(tex, w, h, want_fmt)) return;
    glsl_tex_image(tex, 0u, 0u, 0u, w, h, w, format, type, pixels, true);
    if (pixels) {
        upload_tex_subrect(tex.gem_handle, 0u, tex.tex_fmt, tex.base_fmt, 0u, 0u, w, h, format, type, pixels);
        tex.pipe_stale &= static_cast<uint8_t>(~kPipeStaleBase), tex.gem_stale = false;
    }
    if (pixels && tex.auto_mips) tex_gen_mips(tex);
    tex_changed(tex);
}

// The bound 1D or 2D texture when level is defined and holds the rectangle (GL 2.1 section 3.8.2)
GlTexture* glint::sub_rect_tex(GLenum target, GLint level, GLint xoffset, GLint yoffset, GLsizei width, GLsizei height) {
    if (level < 0 || level >= static_cast<GLint>(abi::kMaxTexLevels)) return set_err(GL_INVALID_VALUE), nullptr;
    GlContext& g = ctx();
    GlTexture* t = find_tex(g, g.tex_units[g.active_tex_unit].bound[tex_tgt(target)]);
    const uint32_t l = static_cast<uint32_t>(level);
    if (!t || !t->width || !(g.glsl && t->pipe_handle ? tex_levels(*t, 0) >> l & 1u : t->gem_handle) ||
        (t->immutable && l >= t->storage_levels))
        return set_err(GL_INVALID_OPERATION), nullptr;
    const int64_t lw = t->width >> l ? t->width >> l : 1u, lh = t->height >> l ? t->height >> l : 1u;
    if (xoffset < 0 || yoffset < 0 || width < 0 || height < 0 || int64_t{xoffset} + width > lw || int64_t{yoffset} + height > lh)
        return set_err(GL_INVALID_VALUE), nullptr;
    return t;
}

static void tex_sub_image_12(GLenum target, GLint level, GLint xoffset, GLint yoffset, GLsizei width, GLsizei height,
                      GLenum format, GLenum type, const void* pixels) {
    if (!old_3d(ctx())) return tex_sub_image_pipe2d(tex_tgt(target), kCubeFaces, level, xoffset, yoffset, width, height, format, type, pixels);
    // Argument errors of GL 2.1 section 3.8.2: the level must be defined and hold the rectangle
    if (const GLenum e = px_error(format, type)) return set_err(e);
    GlContext& g = ctx();
    GlTexture* texp = sub_rect_tex(target, level, xoffset, yoffset, width, height);
    if (!texp || !sub_format_ok(*texp, format, type)) return;
    GlTexture& tex = *texp;
    if (!g.ready || !pixels || width == 0 || height == 0 || tex.gem_handle == 0u) return;
    if (comp_find(tex, static_cast<uint32_t>(level), kCubeFaces))
        return comp_tex_sub_image(tex, kTgt2D, kCubeFaces, static_cast<uint32_t>(level), xoffset, yoffset, 0, width, height, 1,
                                  format, type, pixels);
    flush_tris();
    tex_resolve(tex);
    flush_cs();
    glsl_tex_image(tex, static_cast<uint32_t>(level), static_cast<uint32_t>(xoffset), static_cast<uint32_t>(yoffset),
                   static_cast<uint32_t>(width), static_cast<uint32_t>(height), static_cast<uint32_t>(width), format,
                   type, pixels, false);
    if (level <= 4)
        upload_tex_subrect(tex.gem_handle, static_cast<uint32_t>(level), tex.tex_fmt, tex.base_fmt,
                           static_cast<uint32_t>(xoffset), static_cast<uint32_t>(yoffset),
                           static_cast<uint32_t>(width), static_cast<uint32_t>(height), format, type, pixels);
    if (level == 0 && tex.auto_mips) tex_gen_mips(tex);
    tex_changed(tex);
}

// Target index of the 3D image entry points, kTgtCount for other enums
static uint32_t slice_tgt(GLenum target) {
    const uint32_t k = tex_tgt(target);
    return k == kTgt3D || k == kTgt2DArray || (k == kTgtCubeArray && cube_array_ok()) ? k : kTgtCount;
}
static GlTexture* slice_bound(uint32_t k) {
    GlContext& g = ctx();
    GlTexture* t = ensure_tex(g, g.tex_units[g.active_tex_unit].bound[k]);
    if (!t) set_err(GL_OUT_OF_MEMORY);
    return t;
}
static void tex_image_slices(uint32_t k, GLint level, GLint internalformat, GLsizei width, GLsizei height, GLsizei depth,
                             GLenum format, GLenum type, const void* pixels);
static void tex_sub_image_slices(uint32_t k, GLint level, GLint x, GLint y, GLint z, GLsizei w, GLsizei h, GLsizei d,
                                 GLenum format, GLenum type, const void* pixels);

// Cube map faces and rectangle textures live in the programmable pipeline's typed copy only; cube faces are
// specified on their own (face kCubeFaces for the rectangle).
static GlTexture* pipe2d_bound(uint32_t k) {
    GlContext& g = ctx();
    GlTexture* t = ensure_tex(g, g.tex_units[g.active_tex_unit].bound[k]);
    if (!t) set_err(GL_OUT_OF_MEMORY);
    return t;
}

static void tex_image_pipe2d(uint32_t k, uint32_t face, GLint level, GLint internalformat, GLsizei width,
                             GLsizei height, GLint border, GLenum format, GLenum type, const void* pixels) {
    if (!texel_image_args(k, false, level, internalformat, width, height, 1, border, format, type)) return;
    if (border) {
        GLsizei d = 1;
        StripBorder sb(k, width, height, d);
        return tex_image_pipe2d(k, face, level, internalformat, width, height, 0, format, type, pixels);
    }
    GlTexture* tp = pipe2d_bound(k);
    if (!tp || !ctx().ready) return;
    GlTexture& t = *tp;
    const uint32_t l = static_cast<uint32_t>(level);
    const uint32_t w = static_cast<uint32_t>(width), h = static_cast<uint32_t>(height);
    if (w && h && comp_fmt(internalformat) != abi::PipeFmt::kNone)
        return comp_tex_image(t, k, face, l, static_cast<GLenum>(internalformat), w, h, 1u, format, type, pixels);
    flush_tris();
    tex_resolve(t);
    if (l == 0) t.base_fmt = base_internal_format(internalformat), t.ifmt = internalformat;
    if (face < kCubeFaces) {
        if (l == 0) t.face_ifmt[face] = internalformat;
        t.face_defined[face] &= ~(1u << l);
    } else {
        t.pipe_defined &= ~(1u << l);
    }
    if (w && h) glsl_tex_image(t, l, 0u, 0u, w, h, w, format, type, pixels, true, true, face < kCubeFaces ? face : 0u, 1u);
    else glsl_tex_undefine(t, l, face);
    if (face < kCubeFaces) cube_update(t);
    if (l == 0 && pixels && t.auto_mips && k != kTgtRect) tex_gen_mips(t);
    ctx().state_dirty = true;
    tex_changed(t);
}

// Bounds of a sub-image of (face, level) as glTexSubImage3D checks them; the texture on success.
GlTexture* glint::pipe2d_sub_args(uint32_t k, uint32_t face, GLint level, GLint xoffset, GLint yoffset, GLsizei width,
                                  GLsizei height) {
    GlTexture* tp = pipe2d_bound(k);
    if (!tp) return nullptr;
    TexPlace p;
    if (level < 0 || !tex_place(*tp, static_cast<uint32_t>(level), face, p))
        return set_err(level < 0 || level >= static_cast<GLint>(abi::kMaxTexLevels) || (k == kTgtRect && level) ? GL_INVALID_VALUE : GL_INVALID_OPERATION), nullptr;
    if (xoffset < 0 || yoffset < 0 || width < 0 || height < 0 || int64_t{xoffset} + width > p.w ||
        int64_t{yoffset} + height > p.h)
        return set_err(GL_INVALID_VALUE), nullptr;
    return tp;
}

static void tex_sub_image_pipe2d(uint32_t k, uint32_t face, GLint level, GLint xoffset, GLint yoffset, GLsizei width,
                                 GLsizei height, GLenum format, GLenum type, const void* pixels) {
    if (const GLenum e = px_error(format, type)) return set_err(e);
    GlTexture* tp = pipe2d_sub_args(k, face, level, xoffset, yoffset, width, height);
    if (!tp || !sub_format_ok(*tp, format, type) || !pixels || !width || !height) return;
    if (comp_find(*tp, static_cast<uint32_t>(level), face))
        return comp_tex_sub_image(*tp, k, face, static_cast<uint32_t>(level), xoffset, yoffset, 0, width, height, 1, format,
                                  type, pixels);
    flush_tris();
    tex_resolve(*tp);
    glsl_tex_image(*tp, static_cast<uint32_t>(level), static_cast<uint32_t>(xoffset), static_cast<uint32_t>(yoffset),
                   static_cast<uint32_t>(width), static_cast<uint32_t>(height), static_cast<uint32_t>(width), format,
                   type, pixels, false, true, face < kCubeFaces ? face : 0u, 1u);
    if (level == 0 && tp->auto_mips && k != kTgtRect) tex_gen_mips(*tp);
    tex_changed(*tp);
}

void glTexImage2D(GLenum target, GLint level, GLint internalformat, GLsizei width, GLsizei height, GLint border,
                  GLenum format, GLenum type, const void* pixels) {
    state_changed(kSgTexObj);
    const bool proxy =
        target == GL_PROXY_TEXTURE_2D || target == GL_PROXY_TEXTURE_CUBE_MAP || target == GL_PROXY_TEXTURE_RECTANGLE ||
        target == GL_PROXY_TEXTURE_1D_ARRAY;
    UnpackSource us(format, type, width, height, 0, pixels, !proxy);
    if (!us.ok) return;
    if (!proxy && gl_compile_image(pixels, width, height, 0, format, type, [=](const void* d_) {
            glTexImage2D(target, level, internalformat, width, height, border, format, type, static_cast<const void*>(d_));
        }))
        return;
    if (begin_reject()) return;
    // Colour index data converts through the I_TO_* maps (GL 2.1 section 3.8.1)
    if (format == GL_COLOR_INDEX)
        return index_tex_image(width, height, 0, type, pixels, [&](const void* rgba) {
            glTexImage2D(target, level, internalformat, width, height, border, GL_RGBA, GL_FLOAT, rgba); });
    if (proxy)
        return (void)texel_image_args(proxy_tgt(target), true, level, internalformat, width, height, 1, border, format,
                                    type);
    if (target == GL_TEXTURE_1D_ARRAY) {
        if (!texel_image_args(kTgt1DArray, false, level, internalformat, width, height, 1, border, format, type)) return;
        GLsizei d = 1;
        if (!border) return tex_image_slices(kTgt1DArray, level, internalformat, width, 1, height, format, type, pixels);
        StripBorder sb(kTgt1DArray, width, height, d);
        return tex_image_slices(kTgt1DArray, level, internalformat, width, 1, height, format, type, pixels);
    }
    uint32_t k, face;
    const bool pipe2d = pipe2d_target(target, k, face);
    if (!pipe2d && target != GL_TEXTURE_2D) return set_err(GL_INVALID_ENUM);
    if (pipe2d) return tex_image_pipe2d(k, face, level, internalformat, width, height, border, format, type, pixels);
    tex_image_12(target, level, internalformat, width, height, border, format, type, pixels);
}

void glTexImage1D(GLenum target, GLint level, GLint internalformat, GLsizei width, GLint border, GLenum format,
                  GLenum type, const GLvoid* pixels) {
    state_changed(kSgTexObj);
    UnpackSource us(format, type, width, 1, 0, pixels, target != GL_PROXY_TEXTURE_1D);
    if (!us.ok) return;
    if (target != GL_PROXY_TEXTURE_1D && gl_compile_image(pixels, width, 1, 0, format, type, [=](const void* d_) { glTexImage1D(target, level, internalformat, width, border, format, type, static_cast<const GLvoid*>(d_)); })) return;
    if (begin_reject()) return;
    // Colour index data converts through the I_TO_* maps (GL 2.1 section 3.8.1)
    if (format == GL_COLOR_INDEX)
        return index_tex_image(width, 1, 0, type, pixels, [&](const void* rgba) {
            glTexImage1D(target, level, internalformat, width, border, GL_RGBA, GL_FLOAT, rgba); });
    if (target == GL_PROXY_TEXTURE_1D)
        return (void)texel_image_args(kTgt1D, true, level, internalformat, width, 1, 1, border, format, type);
    if (target != GL_TEXTURE_1D) return set_err(GL_INVALID_ENUM);
    tex_image_12(target, level, internalformat, width, 1, border, format, type, pixels);
}

void glTexSubImage2D(GLenum target, GLint level, GLint xoffset, GLint yoffset, GLsizei width, GLsizei height,
                     GLenum format, GLenum type, const void* pixels) {
    state_changed(kSgTexObj);
    UnpackSource us(format, type, width, height, 0, pixels);
    if (!us.ok) return;
    if (gl_compile_image(pixels, width, height, 0, format, type, [=](const void* d_) { glTexSubImage2D(target, level, xoffset, yoffset, width, height, format, type, static_cast<const void*>(d_)); })) return;
    // Colour index data converts through the I_TO_* maps (GL 2.1 section 3.8.1)
    if (format == GL_COLOR_INDEX)
        return index_tex_image(width, height, 0, type, pixels, [&](const void* rgba) {
            glTexSubImage2D(target, level, xoffset, yoffset, width, height, GL_RGBA, GL_FLOAT, rgba); });
    if (target == GL_TEXTURE_1D_ARRAY)
        return tex_sub_image_slices(kTgt1DArray, level, xoffset, 0, yoffset, width, 1, height, format, type, pixels);
    uint32_t k, face;
    const bool pipe2d = pipe2d_target(target, k, face);
    if (!pipe2d && target != GL_TEXTURE_2D) return set_err(GL_INVALID_ENUM);
    if (pipe2d) return tex_sub_image_pipe2d(k, face, level, xoffset, yoffset, width, height, format, type, pixels);
    tex_sub_image_12(target, level, xoffset, yoffset, width, height, format, type, pixels);
}

void glTexSubImage1D(GLenum target, GLint level, GLint xoffset, GLsizei width, GLenum format, GLenum type,
                     const GLvoid* pixels) {
    state_changed(kSgTexObj);
    UnpackSource us(format, type, width, 1, 0, pixels);
    if (!us.ok) return;
    if (gl_compile_image(pixels, width, 1, 0, format, type, [=](const void* d_) { glTexSubImage1D(target, level, xoffset, width, format, type, static_cast<const GLvoid*>(d_)); })) return;
    // Colour index data converts through the I_TO_* maps (GL 2.1 section 3.8.1)
    if (format == GL_COLOR_INDEX)
        return index_tex_image(width, 1, 0, type, pixels, [&](const void* rgba) {
            glTexSubImage1D(target, level, xoffset, width, GL_RGBA, GL_FLOAT, rgba); });
    if (target != GL_TEXTURE_1D) return set_err(GL_INVALID_ENUM);
    tex_sub_image_12(target, level, xoffset, 0, width, 1, format, type, pixels);
}

// 3D and array textures live in the programmable pipeline's typed copy only, array layers as slices
static void tex_image_slices(uint32_t k, GLint level, GLint internalformat, GLsizei width, GLsizei height, GLsizei depth,
                             GLenum format, GLenum type, const void* pixels) {
    GlTexture* tp = slice_bound(k);
    if (!tp || !ctx().ready || !width || !height || !depth) return;
    GlTexture& t = *tp;
    flush_tris();
    tex_resolve(t);
    const uint32_t w = static_cast<uint32_t>(width), h = static_cast<uint32_t>(height), d = static_cast<uint32_t>(depth);
    if (comp_fmt(internalformat) != abi::PipeFmt::kNone)
        return comp_tex_image(t, k, kCubeFaces, static_cast<uint32_t>(level), static_cast<GLenum>(internalformat), w, h, d, format, type, pixels);
    if (level == 0) t.base_fmt = base_internal_format(internalformat), t.ifmt = static_cast<GLenum>(internalformat), t.width = w, t.height = h, t.depth = d;
    glsl_tex_image(t, static_cast<uint32_t>(level), 0u, 0u, w, h, w, format, type, pixels, true, true, 0u, d);
    if (level == 0 && pixels && t.auto_mips) tex_gen_mips(t);
    ctx().state_dirty = true;
    tex_changed(t);
}

// The bound texture when the box lies within its defined level (GL 2.1 section 3.8.2)
static GlTexture* slice_sub_args(uint32_t k, GLint level, GLint x, GLint y, GLint z, GLsizei w, GLsizei h, GLsizei d) {
    GlTexture* t = slice_bound(k);
    if (!t) return nullptr;
    TexPlace p;
    if (level < 0) return set_err(GL_INVALID_VALUE), nullptr;
    if (!tex_place(*t, static_cast<uint32_t>(level), kCubeFaces, p)) return set_err(GL_INVALID_OPERATION), nullptr;
    if (x < 0 || y < 0 || z < 0 || w < 0 || h < 0 || d < 0 || int64_t{x} + w > p.w || int64_t{y} + h > p.h || int64_t{z} + d > p.d)
        return set_err(GL_INVALID_VALUE), nullptr;
    return t;
}

static void tex_sub_image_slices(uint32_t k, GLint level, GLint x, GLint y, GLint z, GLsizei w, GLsizei h, GLsizei d,
                                 GLenum format, GLenum type, const void* pixels) {
    if (const GLenum e = px_error(format, type)) return set_err(e);
    GlTexture* t = slice_sub_args(k, level, x, y, z, w, h, d);
    if (!t || !sub_format_ok(*t, format, type) || !pixels || !w || !h || !d) return;
    if (comp_find(*t, static_cast<uint32_t>(level), kCubeFaces))
        return comp_tex_sub_image(*t, k, kCubeFaces, static_cast<uint32_t>(level), x, y, z, w, h, d, format, type, pixels);
    flush_tris();
    tex_resolve(*t);
    glsl_tex_image(*t, static_cast<uint32_t>(level), static_cast<uint32_t>(x), static_cast<uint32_t>(y), static_cast<uint32_t>(w),
                   static_cast<uint32_t>(h), static_cast<uint32_t>(w), format, type, pixels, false, true,
                   static_cast<uint32_t>(z), static_cast<uint32_t>(d));
    if (level == 0 && t->auto_mips) tex_gen_mips(*t);
    tex_changed(*t);
}

// Rows of the read framebuffer into the layers of a 1D array level
void glint::copy_sub_1d_array(GLint level, GLint xoffset, GLint layer, GLint x, GLint y, GLsizei width, GLsizei height) {
    GlTexture* t = slice_sub_args(kTgt1DArray, level, xoffset, 0, layer, width, 1, height);
    for (GLsizei i = 0; t && i < height; ++i)
        copy_to_pipe(*t, static_cast<uint32_t>(level), static_cast<uint32_t>(layer + i), xoffset, 0, x, y + i, width, 1);
    if (t && level == 0 && t->auto_mips) tex_gen_mips(*t);
}

void glTexImage3D(GLenum target, GLint level, GLint internalformat, GLsizei width, GLsizei height, GLsizei depth,
                  GLint border, GLenum format, GLenum type, const GLvoid* pixels) {
    state_changed(kSgTexObj);
    const bool proxy = target == GL_PROXY_TEXTURE_3D || target == GL_PROXY_TEXTURE_2D_ARRAY ||
                       (target == GL_PROXY_TEXTURE_CUBE_MAP_ARRAY && cube_array_ok());
    UnpackSource us(format, type, width, height, depth > 0 ? depth : -1, pixels, !proxy);
    if (!us.ok) return;
    if (!proxy && gl_compile_image(pixels, width, height, depth > 0 ? depth : -1, format, type, [=](const void* d_) { glTexImage3D(target, level, internalformat, width, height, depth, border, format, type, static_cast<const GLvoid*>(d_)); })) return;
    if (begin_reject()) return;
    // Colour index data converts through the I_TO_* maps (GL 2.1 section 3.8.1)
    if (format == GL_COLOR_INDEX)
        return index_tex_image(width, height, depth, type, pixels, [&](const void* rgba) {
            glTexImage3D(target, level, internalformat, width, height, depth, border, GL_RGBA, GL_FLOAT, rgba); });
    const uint32_t k = proxy ? proxy_tgt(target) : slice_tgt(target);
    if (k == kTgtCount) return set_err(GL_INVALID_ENUM);
    if (!texel_image_args(k, proxy, level, internalformat, width, height, depth, border, format, type)) return;
    if (border) {
        StripBorder sb(k, width, height, depth);
        return tex_image_slices(k, level, internalformat, width, height, depth, format, type, pixels);
    }
    tex_image_slices(k, level, internalformat, width, height, depth, format, type, pixels);
}

void glTexSubImage3D(GLenum target, GLint level, GLint xoffset, GLint yoffset, GLint zoffset, GLsizei width,
                     GLsizei height, GLsizei depth, GLenum format, GLenum type, const GLvoid* pixels) {
    state_changed(kSgTexObj);
    UnpackSource us(format, type, width, height, depth > 0 ? depth : -1, pixels);
    if (!us.ok) return;
    if (gl_compile_image(pixels, width, height, depth > 0 ? depth : -1, format, type, [=](const void* d_) { glTexSubImage3D(target, level, xoffset, yoffset, zoffset, width, height, depth, format, type, static_cast<const GLvoid*>(d_)); })) return;
    // Colour index data converts through the I_TO_* maps (GL 2.1 section 3.8.1)
    if (format == GL_COLOR_INDEX)
        return index_tex_image(width, height, depth, type, pixels, [&](const void* rgba) {
            glTexSubImage3D(target, level, xoffset, yoffset, zoffset, width, height, depth, GL_RGBA, GL_FLOAT, rgba); });
    const uint32_t k = slice_tgt(target);
    if (k == kTgtCount) return set_err(GL_INVALID_ENUM);
    tex_sub_image_slices(k, level, xoffset, yoffset, zoffset, width, height, depth, format, type, pixels);
}

// Read framebuffer rectangle into (level, layer) of the typed copy: a 3D slice or a cube map face, on the GPU like
// the 2D level-0 copy
void glint::copy_to_pipe(GlTexture& t, uint32_t l, uint32_t layer, GLint xoffset, GLint yoffset, GLint x, GLint y,
                         GLsizei width, GLsizei height) {
    state_changed(kSgTexObj);
    if (!fb_read_pixels_ok() || !width || !height) return;
    GlContext& g = ctx();
    const bool cube = t.target == GL_TEXTURE_CUBE_MAP;
    TexPlace at;
    if (!tex_place(t, l, cube ? layer : kCubeFaces, at)) return;
    const abi::PipeFmt fmt = at.fmt;
    if (!depth_base(t.base_fmt) && !fmt_renderable(fmt)) {
        gpu::Vec<float> px;
        if (!px.resize(size_t(width) * size_t(height) * 4u)) return set_err(GL_OUT_OF_MEMORY);
        raw_read(x, y, width, height, GL_RGBA, GL_FLOAT, px.data());
        glsl_tex_image(t, l, static_cast<uint32_t>(xoffset), static_cast<uint32_t>(yoffset), static_cast<uint32_t>(width),
                       static_cast<uint32_t>(height), static_cast<uint32_t>(width), GL_RGBA, GL_FLOAT, px.data(), false, false, layer, 1u);
        return tex_changed(t);
    }
    // Depth images copy the depth buffer, packed depth/stencil images the stencil too
    const bool depth = depth_base(t.base_fmt);
    if (!depth && !read_class_ok(fmt)) return;
    const bool index = t.base_fmt == GL_STENCIL_INDEX, has = index ? read_has_stencil(g) : read_has_depth(g);
    const GlImagePlace src = !depth ? fb_color_place(g) : !has ? GlImagePlace{} : index ? fb_stencil_place(g) : fb_zs_place(g);
    if (!src.handle) return set_err(GL_INVALID_OPERATION);
    // Whole texels of one depth format copy fastest; the part that a texture lacks has no meaning
    const bool same = (index ? read_stencil_fmt(g) : read_zs_fmt(g)) == fmt, stencil = index || (t.base_fmt == GL_DEPTH_STENCIL ? read_has_stencil(g) : same);
    const bool two = t.base_fmt == GL_DEPTH_STENCIL && stencil && g.read_fbo && g.rfb.zs_apart;
    const uint32_t mask = !depth ? abi::kPipeBlitColor : (!index || same ? abi::kPipeBlitDepth : 0u) | (stencil && !two ? abi::kPipeBlitStencil : 0u);
    flush_tris();
    const int32_t fb_h = static_cast<int32_t>(fb_read_height(g));
    const int32_t d[4] = {xoffset, yoffset, xoffset + width, yoffset + height};
    const bool up = read_up(g);
    const int32_t s[4] = {x, up ? y : fb_h - y, x + width, up ? y + height : fb_h - (y + height)};
    const uint32_t clip[4] = {0u, 0u, at.w, at.h};
    // Colour copies keep the stored values
    const abi::PipeFmt df = depth ? abi::PipeFmt::kNone : raw_view(at.view, fmt);
    const abi::PipeFmt sf = depth || !g.read_fbo ? abi::PipeFmt::kNone : raw_view(src.view, g.rfb.color_fmt);
    glsl_blit(at.handle, at.level, src.handle, src.level, d, s, clip, mask, false, cube && at.stored ? 0u : at.first + layer, src.layer, df, sf);
    if (const GlImagePlace sten = fb_stencil_place(g); two)
        glsl_blit(at.handle, at.level, sten.handle, sten.level, d, s, clip, abi::kPipeBlitStencil, false, cube && at.stored ? 0u : at.first + layer, sten.layer);
    g.state_dirty = true;
    tex_changed(t);
}

// Depth images of 1D and 2D textures: levels of the pipe chain on the GPU, images kept apart through a depth read
void glint::copy_depth_12(GlTexture& t, uint32_t l, GLint xoffset, GLint yoffset, GLint x, GLint y, GLsizei width,
                          GLsizei height) {
    state_changed(kSgTexObj);
    GlContext& g = ctx();
    if (!g.glsl) return;
    const bool index = t.base_fmt == GL_STENCIL_INDEX;
    if (!(index ? read_has_stencil(g) : read_has_depth(g))) return set_err(GL_INVALID_OPERATION);
    const int64_t lw = t.width >> l ? t.width >> l : 1u, lh = t.height >> l ? t.height >> l : 1u;
    if (int64_t{xoffset} + width > lw || int64_t{yoffset} + height > lh) return set_err(GL_INVALID_VALUE);
    if (t.pipe_handle && l < t.pipe_levels && (t.pipe_defined >> l & 1u)) {
        copy_to_pipe(t, l, 0u, xoffset, yoffset, x, y, width, height);
        if (l == 0 && t.auto_mips) tex_gen_mips(t);
        return;
    }
    const bool ds = t.base_fmt == GL_DEPTH_STENCIL && read_has_stencil(g);
    const GLenum format = ds ? GL_DEPTH_STENCIL : index ? GL_STENCIL_INDEX : GL_DEPTH_COMPONENT;
    const bool f32 = read_zs_fmt(g) == abi::PipeFmt::kZ32FloatS8X24Uint;
    const GLenum type = index ? GL_UNSIGNED_BYTE : !ds ? GL_FLOAT : f32 ? GL_FLOAT_32_UNSIGNED_INT_24_8_REV : GL_UNSIGNED_INT_24_8;
    gpu::Vec<uint8_t> buf;
    if (!buf.resize(size_t(width) * size_t(height) * px_bytes(format, type))) return set_err(GL_OUT_OF_MEMORY);
    const uint32_t pa = g.pack_align, pr = g.pack_row_len, px = g.pack_skip_px, py = g.pack_skip_rows;
    g.pack_align = 1u, g.pack_row_len = 0u, g.pack_skip_px = 0u, g.pack_skip_rows = 0u;
    read_pixels(x, y, width, height, format, type, buf.data());
    g.pack_align = pa, g.pack_row_len = pr, g.pack_skip_px = px, g.pack_skip_rows = py;
    glsl_tex_image(t, l, static_cast<uint32_t>(xoffset), static_cast<uint32_t>(yoffset), static_cast<uint32_t>(width),
                   static_cast<uint32_t>(height), static_cast<uint32_t>(width), format, type, buf.data(), false, false);
    tex_changed(t);
}

// Read framebuffer rectangle into slice zoffset of a 3D level
void glCopyTexSubImage3D(GLenum target, GLint level, GLint xoffset, GLint yoffset, GLint zoffset, GLint x, GLint y,
                         GLsizei width, GLsizei height) {
    state_changed(kSgTexObj);
    if (gl_compile([=] { glCopyTexSubImage3D(target, level, xoffset, yoffset, zoffset, x, y, width, height); })) return;
    const uint32_t k = slice_tgt(target);
    if (k == kTgtCount) return set_err(GL_INVALID_ENUM);
    GlTexture* t = slice_sub_args(k, level, xoffset, yoffset, zoffset, width, height, 1);
    if (!t) return;
    if (comp_find(*t, static_cast<uint32_t>(level), kCubeFaces))
        return comp_copy_sub_image(*t, k, kCubeFaces, static_cast<uint32_t>(level), xoffset, yoffset, zoffset, x, y, width, height);
    copy_to_pipe(*t, static_cast<uint32_t>(level), static_cast<uint32_t>(zoffset), xoffset, yoffset, x, y, width, height);
    if (level == 0 && t->auto_mips) tex_gen_mips(*t);
}

void glBegin(GLenum mode) {
    if (core_rejects()) return;
    if (dl_record(DlOp{DlOpKind::kBegin, mode, {}})) return;
    GlContext& g = ctx();
    if (!draw_mode_valid(mode)) return set_err(GL_INVALID_ENUM);
    if (g.in_begin) return set_err(GL_INVALID_OPERATION);
    // An enabled program that failed to load rejects rendering (ARB_vertex_program section 2.14.1.9)
    if (draw_invalid()) return set_err(GL_INVALID_OPERATION);
    if (!xfb_mode_ok(mode)) return;
    fb_draw_ok();
    g.in_begin = true;
    g.begin_mode = mode;
    g.mat_begin[0] = g.mat, g.mat_begin[1] = g.mat_back;
    g.imm_cnt = 0u;
    g.strip_idx = 0u;
    if (fb_mode()) fb_begin();
    else if (glsl_active() || ff_pipe_active()) glsl_imm_begin(mode);
}

void glEnd() {
    if (core_rejects()) return;
    if (dl_record(DlOp{DlOpKind::kEnd, 0u, {}})) return;
    GlContext& g = ctx();
    if (!g.in_begin) return set_err(GL_INVALID_OPERATION);
    if (fb_mode()) { if (!g.cond_discard) fb_end(g.begin_mode); }
    else if (glsl_active() || ff_pipe_active()) glsl_imm_end();
    else if (g.in_begin && g.begin_mode == GL_LINE_LOOP && g.imm_cnt >= 2u) {
        submit_model_line(g.imm_verts[0], g.first_vert);
    }
    g.in_begin = false;
    // Materials changed within the primitive apply from now on (built-ins read mat_begin until here)
    if (__builtin_memcmp(&g.mat, &g.mat_begin[0], sizeof(g.mat)) || __builtin_memcmp(&g.mat_back, &g.mat_begin[1], sizeof(g.mat)))
        state_changed(kSgBuiltin);
    g.imm_cnt = 0u;
    g.strip_idx = 0u;
}

void glColor3f(GLfloat r, GLfloat g_c, GLfloat b) { glColor4f(r, g_c, b, 1.0f); }

void glColor4f(GLfloat r, GLfloat g_c, GLfloat b, GLfloat a) {
    if (core_rejects()) return;
    if (dl_record(DlOp{DlOpKind::kColor4f, 0u, {r, g_c, b, a}})) return;
    GlContext& g = ctx();
    g.cur_r = r; g.cur_g = g_c; g.cur_b = b; g.cur_a = a;
    color_material_apply();
}

void glColor3ub(GLubyte r, GLubyte g_c, GLubyte b) {
    glColor4f(static_cast<float>(r) / 255.0f, static_cast<float>(g_c) / 255.0f, static_cast<float>(b) / 255.0f, 1.0f);
}

void glColor4ub(GLubyte r, GLubyte g_c, GLubyte b, GLubyte a) {
    glColor4f(static_cast<float>(r) / 255.0f, static_cast<float>(g_c) / 255.0f,
              static_cast<float>(b) / 255.0f, static_cast<float>(a) / 255.0f);
}

void glColor4ubv(const GLubyte* v) { if (v) glColor4ub(v[0], v[1], v[2], v[3]); }

void glColor3fv(const GLfloat* v) { if (v) glColor3f(v[0], v[1], v[2]); }
void glColor4fv(const GLfloat* v) { if (v) glColor4f(v[0], v[1], v[2], v[3]); }

void glTexCoord2f(GLfloat u, GLfloat v) {
    glMultiTexCoord2f(GL_TEXTURE0, u, v);
}

void glTexCoord2fv(const GLfloat* v) { if (v) glTexCoord2f(v[0], v[1]); }
void glVertex2f(GLfloat x, GLfloat y) { glVertex3f(x, y, 0.0f); }
void glVertex2i(GLint x, GLint y) { glVertex3f(static_cast<float>(x), static_cast<float>(y), 0.0f); }
void glVertex3fv(const GLfloat* v) { if (v) glVertex3f(v[0], v[1], v[2]); }

void glRectf(GLfloat x1, GLfloat y1, GLfloat x2, GLfloat y2) {
    if (core_rejects()) return;
    if (dl_record(DlOp{DlOpKind::kRect, 0u, {x1, y1, x2, y2}})) return;
    GlContext& g = ctx();
    if (g.in_begin) return set_err(GL_INVALID_OPERATION);
    // One command: its Begin/Vertex/End are not compiled separately
    const uint32_t rec = g.rec_list_id;
    g.rec_list_id = 0u;
    glBegin(GL_QUADS);
    glVertex2f(x1, y1); glVertex2f(x2, y1); glVertex2f(x2, y2); glVertex2f(x1, y2);
    glEnd();
    g.rec_list_id = rec;
}

void glVertex3f(GLfloat x, GLfloat y, GLfloat z) { glVertex4f(x, y, z, 1.0f); }

void glVertex4f(GLfloat x, GLfloat y, GLfloat z, GLfloat w) {
    if (core_rejects()) return;
    if (dl_record(DlOp{DlOpKind::kVertex4f, 0u, {x, y, z, w}})) return;
    GlContext& g = ctx();
    if (!g.in_begin) return;
    if (fb_mode()) return fb_vertex(x, y, z, w);
    if (glsl_active() || ff_pipe_active()) return glsl_imm_vertex(x, y, z, w);
    // Legacy lighting takes Cartesian positions. Keep homogeneous coordinates
    // for transformation, clipping and perspective-correct interpolation.
    const float iw = w != 0.0f ? 1.0f / w : 1.0f;
    GlImmVert v = shade_vertex(x * iw, y * iw, z * iw, g.cur_r, g.cur_g, g.cur_b, g.cur_a,
                               g.cur_nx, g.cur_ny, g.cur_nz,
                               tc_s(g.tex_units[0]), tc_t(g.tex_units[0]),
                               tc_s(g.tex_units[1]), tc_t(g.tex_units[1]));
    v.x = x, v.y = y, v.z = z, v.w = w;
    switch (g.begin_mode) {
    case GL_POINTS:
        submit_model_point(v);
        break;
    case GL_LINES:
        g.imm_verts[g.imm_cnt++] = v;
        if (g.imm_cnt == 2u) {
            submit_model_line(g.imm_verts[0], g.imm_verts[1]);
            g.imm_cnt = 0u;
        }
        break;
    case GL_LINE_STRIP:
    case GL_LINE_LOOP:
        if (g.imm_cnt == 0u) {
            g.first_vert = v;
            g.imm_verts[0] = v;
            g.imm_cnt = 1u;
        } else {
            submit_model_line(g.imm_verts[0], v);
            g.imm_verts[0] = v;
            g.imm_cnt = 2u;
        }
        break;
    case GL_TRIANGLES:
        g.imm_xv[g.imm_cnt++] = xform_vert(get_mvp(), v);
        if (g.imm_cnt == 3u) {
            submit_xform_tri(g.imm_xv[0], g.imm_xv[1], g.imm_xv[2]);
            g.imm_cnt = 0u;
        }
        break;
    case GL_TRIANGLE_STRIP: {
        const XformVert xv = xform_vert(get_mvp(), v);
        if (g.imm_cnt < 2u) {
            g.imm_xv[g.imm_cnt++] = xv;
        } else {
            if ((g.strip_idx & 1u) == 0u) submit_xform_tri(g.imm_xv[0], g.imm_xv[1], xv);
            else                          submit_xform_tri(g.imm_xv[1], g.imm_xv[0], xv);
            g.imm_xv[0] = g.imm_xv[1];
            g.imm_xv[1] = xv;
            ++g.strip_idx;
        }
        break;
    }
    case GL_TRIANGLE_FAN:
    case GL_POLYGON: {
        const XformVert xv = xform_vert(get_mvp(), v);
        if (g.imm_cnt == 0u) {
            g.first_xv = xv;
            g.imm_cnt = 1u;
        } else if (g.imm_cnt == 1u) {
            g.imm_xv[0] = xv;
            g.imm_cnt = 2u;
        } else {
            submit_xform_tri(g.first_xv, g.imm_xv[0], xv);
            g.imm_xv[0] = xv;
        }
        break;
    }
    case GL_QUADS:
        g.imm_xv[g.imm_cnt++] = xform_vert(get_mvp(), v);
        if (g.imm_cnt == 4u) {
            submit_xform_tri(g.imm_xv[0], g.imm_xv[1], g.imm_xv[2]);
            submit_xform_tri(g.imm_xv[0], g.imm_xv[2], g.imm_xv[3]);
            g.imm_cnt = 0u;
        }
        break;
    case GL_QUAD_STRIP: {
        const XformVert xv = xform_vert(get_mvp(), v);
        if (g.imm_cnt < 3u) {
            g.imm_xv[g.imm_cnt++] = xv;
        } else {
            submit_xform_tri(g.imm_xv[0], g.imm_xv[1], xv);
            submit_xform_tri(g.imm_xv[0], xv, g.imm_xv[2]);
            g.imm_xv[0] = g.imm_xv[2];
            g.imm_xv[1] = xv;
            g.imm_cnt = 2u;
        }
        break;
    }
    default:
        break;
    }
}

GLuint glGenLists(GLsizei range) {
    if (core_rejects()) return 0u;
    if (begin_reject()) return 0u;
    if (range < 0) return set_err(GL_INVALID_VALUE), 0u;
    if (range == 0) return 0u;
    const size_t n = static_cast<size_t>(range);
    // First fit among existing names, else extend the table.
    size_t start = 0u, run = 0u;
    const size_t have = g_dlists ? g_dlists->size() : 0u;
    for (size_t i = 0u; i < have && run < n; ++i) {
        if ((*g_dlists)[i].allocated) run = 0u, start = i + 1u;
        else ++run;
    }
    if (start + n > 0xFFFFFFFFu || !dlists_reserve(start + n)) { set_err(GL_OUT_OF_MEMORY); return 0u; }
    for (size_t j = 0u; j < n; ++j) (*g_dlists)[start + j].allocated = true;
    return static_cast<GLuint>(start + 1u);
}

void glDeleteLists(GLuint list, GLsizei range) {
    if (core_rejects()) return;
    if (begin_reject()) return;
    if (range < 0) return set_err(GL_INVALID_VALUE);
    if (list == 0u || range == 0) return;
    for (GLsizei i = 0; i < range; ++i, ++list) {
        if (DisplayList* dl = dlist(list)) label_drop(GL_DISPLAY_LIST, list), release_list(*dl);
    }
}

void glNewList(GLuint list, GLenum mode) {
    if (core_rejects()) return;
    GlContext& g = ctx();
    if (g.rec_list_id || g.in_begin) { set_err(GL_INVALID_OPERATION); return; }
    if (list == 0u) { set_err(GL_INVALID_VALUE); return; }
    if (!dlists_reserve(list)) { set_err(GL_OUT_OF_MEMORY); return; }
    if (mode != GL_COMPILE && mode != GL_COMPILE_AND_EXECUTE) { set_err(GL_INVALID_ENUM); return; }
    g.rec_list_id = list;
    g.rec_exec = (mode == GL_COMPILE_AND_EXECUTE);
    g.rec_failed = false;
    g.recording = {true, nullptr, nullptr};
}

void glEndList() {
    if (core_rejects()) return;
    GlContext& g = ctx();
    // Between Begin and End of a GL_COMPILE_AND_EXECUTE list the list stays open
    if (begin_reject()) return;
    if (!g.rec_list_id) { set_err(GL_INVALID_OPERATION); return; }
    // Publish only complete recordings. A failed replacement leaves the old list usable.
    if (g.rec_failed) {
        release_list(g.recording);
    } else {
        DisplayList& dl = *dlist(g.rec_list_id);
        release_list(dl);
        dl = g.recording;
        g.recording = {};
    }
    g.rec_list_id = 0u;
    g.rec_exec = false;
}

static void exec_list(const DisplayList& dl);

void glCallList(GLuint list) {
    if (core_rejects()) return;
    if (dl_record(DlOp{DlOpKind::kCallList, list, {}})) return;
    const DisplayList* found = dlist(list);
    if (!found || !found->allocated) return;
    exec_list(*found);
}

static void exec_list(const DisplayList& dl) {
    if (ctx().list_depth >= kMaxListNesting) return;
    const uint32_t saved = ctx().rec_list_id;
    ctx().rec_list_id = 0u;
    ++ctx().list_depth;
    for (DlBlock* block = dl.first; block; block = block->next) {
        for (size_t i = 0; i < block->count; ++i) {
            const DlOp& op = block->ops[i];
            switch (op.kind) {
            case DlOpKind::kBegin: {
                const bool nested = ctx().in_begin;
                glBegin(op.e0);
                if (!nested && ctx().in_begin && glsl_draw_list(block, i)) glEnd();
                break;
            }
            case DlOpKind::kEnd:        glEnd(); break;
            case DlOpKind::kVertex4f:   glVertex4f(op.f[0], op.f[1], op.f[2], op.f[3]); break;
            case DlOpKind::kRasterPos4f: glRasterPos4f(op.f[0], op.f[1], op.f[2], op.f[3]); break;
            case DlOpKind::kWindowPos3f: glWindowPos3f(op.f[0], op.f[1], op.f[2]); break;
            case DlOpKind::kIndexf:     glIndexf(op.f[0]); break;
            case DlOpKind::kEdgeFlag:   glEdgeFlag(op.e0 ? GL_TRUE : GL_FALSE); break;
            case DlOpKind::kColor4f:    glColor4f(op.f[0], op.f[1], op.f[2], op.f[3]); break;
            case DlOpKind::kNormal3f:   glNormal3f(op.f[0], op.f[1], op.f[2]); break;
            case DlOpKind::kTexCoord2f: glMultiTexCoord4f(GL_TEXTURE0 + op.e0, op.f[0], op.f[1], op.f[2], op.f[3]); break;
            case DlOpKind::kEnable:     glEnable(op.e0); break;
            case DlOpKind::kDisable:    glDisable(op.e0); break;
            case DlOpKind::kTranslate:  glTranslatef(op.f[0], op.f[1], op.f[2]); break;
            case DlOpKind::kRotate:     glRotatef(op.f[0], op.f[1], op.f[2], op.f[3]); break;
            case DlOpKind::kScale:      glScalef(op.f[0], op.f[1], op.f[2]); break;
            case DlOpKind::kPushMat:    glPushMatrix(); break;
            case DlOpKind::kPopMat:     glPopMatrix(); break;
            case DlOpKind::kBindTex:    glBindTexture(static_cast<GLenum>(op.f[0]), op.e0); break;
            case DlOpKind::kShadeModel: glShadeModel(op.e0); break;
            case DlOpKind::kCallList:   glCallList(op.e0 + (op.f[0] != 0.0f ? ctx().list_base : 0u)); break;
            case DlOpKind::kListBase:   glListBase(op.e0); break;
            case DlOpKind::kClear:      glClear(op.e0); break;
            case DlOpKind::kClearColor: glClearColor(op.f[0], op.f[1], op.f[2], op.f[3]); break;
            case DlOpKind::kMaterial:   glMaterialfv(op.e0, op.e1, op.f); break;
            case DlOpKind::kLight:      glLightfv(op.e0, op.e1, op.f); break;
            case DlOpKind::kLightModel: glLightModelfv(op.e0, op.f); break;
            case DlOpKind::kColorMaterial: glColorMaterial(op.e0, op.e1); break;
            case DlOpKind::kVertexAttrib: glVertexAttrib4f(op.e0, op.f[0], op.f[1], op.f[2], op.f[3]); break;
            case DlOpKind::kRect:       glRectf(op.f[0], op.f[1], op.f[2], op.f[3]); break;
            case DlOpKind::kCall:       static_cast<const DlCall*>(op.blob)->run(static_cast<const DlCall*>(op.blob)); break;
            case DlOpKind::kBitmap:     bitmap_exec(op.e0, op.e1, op.f, static_cast<const uint8_t*>(op.blob)); break;
            case DlOpKind::kDrawList:
                if (ctx().in_begin) set_err(GL_INVALID_OPERATION);
                else exec_list(*static_cast<const DisplayList*>(op.blob));
                break;
            }
        }
    }
    --ctx().list_depth;
    ctx().rec_list_id = saved;
}

void glListBase(GLuint base) {
    if (core_rejects()) return;
    if (dl_record(DlOp{DlOpKind::kListBase, base, {}})) return;
    if (begin_reject()) return;
    ctx().list_base = base;
}

// Lists named by an array of the given type, offset by the list base at execution (GL 2.1 section 5.4)
void glCallLists(GLsizei n, GLenum type, const GLvoid* lists) {
    if (core_rejects()) return;
    if (n < 0) return set_err(GL_INVALID_VALUE);
    const uint32_t size = type == GL_BYTE || type == GL_UNSIGNED_BYTE ? 1u
                        : type == GL_SHORT || type == GL_UNSIGNED_SHORT || type == GL_2_BYTES ? 2u
                        : type == GL_3_BYTES ? 3u
                        : type == GL_INT || type == GL_UNSIGNED_INT || type == GL_FLOAT || type == GL_4_BYTES ? 4u : 0u;
    if (!size) return set_err(GL_INVALID_ENUM);
    if (!lists) return;
    const auto* p = static_cast<const uint8_t*>(lists);
    for (GLsizei i = 0; i < n; ++i, p += size) {
        uint32_t id = 0;
        switch (type) {
        case GL_BYTE: id = static_cast<uint32_t>(static_cast<int32_t>(static_cast<int8_t>(p[0]))); break;
        case GL_SHORT: { int16_t v; __builtin_memcpy(&v, p, 2); id = static_cast<uint32_t>(static_cast<int32_t>(v)); break; }
        case GL_UNSIGNED_SHORT: { uint16_t v; __builtin_memcpy(&v, p, 2); id = v; break; }
        case GL_INT: case GL_UNSIGNED_INT: __builtin_memcpy(&id, p, 4); break;
        case GL_FLOAT: { float v; __builtin_memcpy(&v, p, 4); id = static_cast<uint32_t>(static_cast<int64_t>(v)); break; }
        default:
            for (uint32_t k = 0; k < size; ++k) id = id << 8 | p[k]; // GL_UNSIGNED_BYTE, GL_n_BYTES: big endian
            break;
        }
        if (dl_record(DlOp{DlOpKind::kCallList, id, {1.0f, 0, 0, 0}})) continue;
        glCallList(ctx().list_base + id);
    }
}

GLboolean glIsList(GLuint list) {
    if (core_rejects()) return GL_FALSE;
    if (begin_reject()) return GL_FALSE;
    const DisplayList* dl = dlist(list);
    return (dl && dl->allocated) ? GL_TRUE : GL_FALSE;
}

void glGenBuffers(GLsizei n, GLuint* buffers) {
    if (begin_reject()) return;
    if (n < 0) return set_err(GL_INVALID_VALUE);
    if (!buffers || n == 0) return;
    if (!ctx().buf_names.take(static_cast<uint32_t>(n), buffers)) set_err(GL_OUT_OF_MEMORY);
}

void glDeleteBuffers(GLsizei n, const GLuint* buffers) {
    if (begin_reject()) return;
    if (n < 0) return set_err(GL_INVALID_VALUE);
    if (!buffers || n == 0) return;
    GlContext& g = ctx();
    for (GLsizei i = 0; i < n; ++i) {
        const GLuint id = buffers[i];
        GlBuffer* bp = find_buf(g, id);
        label_drop(GL_BUFFER, id);
        if (!bp || !bp->allocated) g.buf_names.remove(id); // never bound
        else if (!bp->deleted) {
            if (g.bound_vbo == id) g.bound_vbo = 0u;
            if (g.bound_ibo == id) g.bound_ibo = 0u;
            if (g.bound_pack_buf == id) g.bound_pack_buf = 0u;
            if (g.bound_unpack_buf == id) g.bound_unpack_buf = 0u;
            if (g.bound_copy_read == id) g.bound_copy_read = 0u;
            if (g.bound_indirect == id) g.bound_indirect = 0u;
            if (g.bound_query_buf == id) g.bound_query_buf = 0u;
            if (g.bound_param_buf == id) g.bound_param_buf = 0u;
            if (g.bound_copy_write == id) g.bound_copy_write = 0u;
            xfb_buffer_deleted(id);
            ubo_buffer_deleted(id);
            storage_buffer_deleted(id);
            tex_buffer_deleted(id);
            if (g.va_pos_vbo == id)  { g.va_pos_vbo = 0u;  g.va_pos_ptr = nullptr; }
            if (g.va_col_vbo == id)  { g.va_col_vbo = 0u;  g.va_col_ptr = nullptr; }
            if (g.va_norm_vbo == id) { g.va_norm_vbo = 0u; g.va_norm_ptr = nullptr; }
            if (g.va_sec_vbo == id)  { g.va_sec_vbo = 0u;  g.va_sec_ptr = nullptr; }
            if (g.va_fog_vbo == id)  { g.va_fog_vbo = 0u;  g.va_fog_ptr = nullptr; }
            if (g.va_edge_vbo == id) { g.va_edge_vbo = 0u; g.va_edge_ptr = nullptr; }
            if (g.va_idx_vbo == id)  { g.va_idx_vbo = 0u;  g.va_idx_ptr = nullptr; }
            for (size_t u = 0u; u < kMaxTexUnits; ++u) {
                if (g.tex_units[u].va_uv_vbo == id) {
                    g.tex_units[u].va_uv_vbo = 0u;
                    g.tex_units[u].va_uv_ptr = nullptr;
                }
            }
            for (GlVertexAttrib& a : g.attribs)
                if (a.bind.buf == id) a.bind.buf = 0u, a.bind.off = 0u, a.ptr = nullptr;
            if (bp->mapped) buffer_unmap(id, *bp);
            if (buffer_in_vao(id) || buffer_in_texture(id) || xfb_uses_buffer(id)) bp->deleted = true, ++g.deleted_bufs;
            else buffer_free(id);
        }
    }
}

void glBindBuffer(GLenum target, GLuint buffer) {
    if (begin_reject()) return;
    GlContext& g = ctx();
    uint32_t* bind = buf_binding(g, target);
    if (!bind) return set_err(GL_INVALID_ENUM);
    if (!buf_name_ok(g, buffer)) return set_err(GL_INVALID_OPERATION);
    // The name of a deleted buffer starts a new object
    if (const GlBuffer* old = find_buf(g, buffer); old && old->deleted) buffer_free(buffer), --g.deleted_bufs;
    GlBuffer* bp = buffer ? ensure_buf(g, buffer) : nullptr;
    if (buffer != 0u && !bp) { set_err(GL_OUT_OF_MEMORY); return; }
    if (bp) bp->bound = true;
    *bind = buffer;
}

// Buffer bound to target; GL_INVALID_ENUM for an unknown target, GL_INVALID_OPERATION for name 0 (GL 2.1 section 2.9)
GlBuffer* glint::target_buf(GLenum target, uint32_t* id) {
    GlContext& g = ctx();
    const uint32_t* bind = buf_binding(g, target);
    if (!bind) return set_err(GL_INVALID_ENUM), nullptr;
    GlBuffer* bp = find_buf(g, *bind);
    if (!bp || !bp->allocated) return set_err(GL_INVALID_OPERATION), nullptr;
    if (id) *id = *bind;
    return bp;
}

namespace {
void buffer_data(uint32_t bid, GlBuffer& bo, ptrdiff_t size, const void* data, GLenum usage);
}

void glBufferData(GLenum target, ptrdiff_t size, const void* data, GLenum usage) {
    if (begin_reject()) return;
    if (size < 0) { set_err(GL_INVALID_VALUE); return; }
    uint32_t bid = 0;
    GlBuffer* bp = target_buf(target, &bid);
    if (!bp) return;
    if (bp->immutable) return set_err(GL_INVALID_OPERATION);
    buffer_data(bid, *bp, size, data, usage);
}

namespace {
void buffer_data(uint32_t bid, GlBuffer& bo, ptrdiff_t size, const void* data, GLenum usage) {
    bo.usage = usage;
    bo.mapped = false, bo.map_access = 0, bo.map_off = bo.map_len = 0;
    const size_t sz = (static_cast<size_t>(size) + 15u) & ~size_t{15u};
    if (sz == 0u) {
        buffer_release(bo.ptr);
        bo.ptr = nullptr; bo.size = 0u; bo.cap = 0u;
        glsl_buffer_changed(bid);
        return;
    }
    if (!bo.ptr || bo.cap < sz) {
        uint8_t* np = buffer_alloc(sz);
        if (!np) { set_err(GL_OUT_OF_MEMORY); return; }
        buffer_release(bo.ptr);
        bo.ptr = np;
        bo.cap = sz;
    }
    bo.size = static_cast<size_t>(size);
    if (data) {
        __builtin_memcpy(bo.ptr, data, bo.size);
    }
    glsl_buffer_changed(bid);
    // Small buffers get their GPU memory with the first draw; large ones may not fit and report that here
    constexpr size_t kReserve = size_t{16} << 20;
    if (bo.size >= kReserve && !glsl_buffer_reserve(bid)) {
        buffer_release(bo.ptr);
        bo.ptr = nullptr, bo.size = bo.cap = 0u;
        glsl_buffer_changed(bid);
        set_err(GL_OUT_OF_MEMORY);
    }
}
} // namespace

// GL_ARB_buffer_storage
void glBufferStorage(GLenum target, GLsizeiptr size, const GLvoid* data, GLbitfield flags) {
    if (begin_reject()) return;
    uint32_t id = 0;
    GlBuffer* bp = target_buf(target, &id);
    if (!bp) return;
    const GLbitfield rw = GL_MAP_READ_BIT | GL_MAP_WRITE_BIT;
    if (size <= 0 || (flags & ~(rw | GL_MAP_PERSISTENT_BIT | GL_MAP_COHERENT_BIT | GL_DYNAMIC_STORAGE_BIT | GL_CLIENT_STORAGE_BIT)) ||
        ((flags & GL_MAP_PERSISTENT_BIT) && !(flags & rw)) || ((flags & GL_MAP_COHERENT_BIT) && !(flags & GL_MAP_PERSISTENT_BIT)))
        return set_err(GL_INVALID_VALUE);
    if (bp->immutable) return set_err(GL_INVALID_OPERATION);
    const ErrScope err;
    buffer_data(id, *bp, size, data, GL_DYNAMIC_DRAW);
    if (err.ok()) bp->immutable = true, bp->storage = flags;
}

void glBufferSubData(GLenum target, ptrdiff_t offset, ptrdiff_t size, const void* data) {
    if (begin_reject()) return;
    uint32_t bid = 0;
    GlBuffer* bp = target_buf(target, &bid);
    if (!bp) return;
    GlBuffer& bo = *bp;
    if (offset < 0 || size < 0 || static_cast<size_t>(offset) > bo.size ||
        static_cast<size_t>(size) > bo.size - static_cast<size_t>(offset))
        return set_err(GL_INVALID_VALUE);
    if (bo.locked() || (bo.immutable && !(bo.storage & GL_DYNAMIC_STORAGE_BIT))) return set_err(GL_INVALID_OPERATION);
    if (!size || !data || !bo.ptr) return;
    glsl_buffer_sync(bid);
    __builtin_memcpy(bo.ptr + static_cast<size_t>(offset), data, static_cast<size_t>(size));
    glsl_buffer_changed(bid, static_cast<size_t>(offset), static_cast<size_t>(size));
}

void glCopyBufferSubData(GLenum read_target, GLenum write_target, GLintptr read_offset, GLintptr write_offset,
                         GLsizeiptr size) {
    if (begin_reject()) return;
    uint32_t src_id = 0, dst_id = 0;
    GlBuffer* src = target_buf(read_target, &src_id);
    GlBuffer* dst = src ? target_buf(write_target, &dst_id) : nullptr;
    if (!dst) return;
    if (src->locked() || dst->locked()) return set_err(GL_INVALID_OPERATION);
    const size_t r = static_cast<size_t>(read_offset), w = static_cast<size_t>(write_offset), n = static_cast<size_t>(size);
    if (read_offset < 0 || write_offset < 0 || size < 0 || r > src->size || n > src->size - r || w > dst->size ||
        n > dst->size - w || (src_id == dst_id && r < w + n && w < r + n))
        return set_err(GL_INVALID_VALUE);
    if (!n) return;
    glsl_buffer_sync(src_id), glsl_buffer_sync(dst_id);
    __builtin_memcpy(dst->ptr + w, src->ptr + r, n);
    glsl_buffer_changed(dst_id, w, n);
}

// GL_ARB_clear_buffer_object
static void clear_buffer(GLenum target, bool all, GLenum ifmt, GLintptr offset, GLsizeiptr size, GLenum format, GLenum type,
                         const void* data) {
    if (begin_reject()) return;
    const uint32_t* bind = buf_binding(ctx(), target);
    if (!bind) return set_err(GL_INVALID_ENUM);
    const uint32_t id = *bind;
    GlBuffer* b = find_buf(ctx(), id);
    if (!b || !b->allocated) return set_err(GL_INVALID_VALUE);
    uint8_t texel[16];
    const uint32_t n = clear_texel(ifmt, format, type, data, texel);
    if (!n) return;
    if (all) offset = 0, size = static_cast<GLsizeiptr>(b->size);
    const size_t at = static_cast<size_t>(offset), bytes = static_cast<size_t>(size);
    if (offset < 0 || size < 0 || at > b->size || bytes > b->size - at || at % n || bytes % n) return set_err(GL_INVALID_VALUE);
    if (b->locked() && at < b->map_off + b->map_len && b->map_off < at + bytes) return set_err(GL_INVALID_OPERATION);
    if (!bytes || !b->ptr) return;
    glsl_buffer_sync(id);
    uint8_t* p = b->ptr + at;
    __builtin_memcpy(p, texel, n);
    for (size_t done = n; done < bytes;) { // the cleared part doubles
        const size_t k = done < bytes - done ? done : bytes - done;
        __builtin_memcpy(p + done, p, k);
        done += k;
    }
    glsl_buffer_changed(id, at, bytes);
}
void glClearBufferData(GLenum target, GLenum internalformat, GLenum format, GLenum type, const void* data) {
    clear_buffer(target, true, internalformat, 0, 0, format, type, data);
}
void glClearBufferSubData(GLenum target, GLenum internalformat, GLintptr offset, GLsizeiptr size, GLenum format, GLenum type,
                          const void* data) {
    clear_buffer(target, false, internalformat, offset, size, format, type, data);
}

// Client attribute stack (GL 2.1 section 6.1.14)
void glPushClientAttrib(GLbitfield mask) {
    if (core_rejects()) return;
    if (begin_reject()) return;
    GlContext& g = ctx();
    const size_t n = g.client_attrib_stack.count;
    if (n >= kMaxClientAttribStack || !g.client_attrib_stack.resize(n + 1u)) return set_err(GL_STACK_OVERFLOW);
    SavedClientAttrib& s = g.client_attrib_stack[n];
    s.mask = mask;
    s.unpack = UnpackState::save();
    s.pack_align = g.pack_align, s.pack_row_len = g.pack_row_len, s.pack_skip_px = g.pack_skip_px;
    s.pack_skip_rows = g.pack_skip_rows, s.pack_lsb = g.pack_lsb, s.pack_swap = g.pack_swap;
    s.pack_img_height = g.pack_img_height, s.pack_skip_imgs = g.pack_skip_imgs;
    __builtin_memcpy(s.pack_block, g.pack_block, sizeof(s.pack_block));
    s.lock_first = g.lock_first, s.lock_count = g.lock_count;
    s.arrays = g;
    for (size_t i = 0; i < kMaxTexUnits; ++i) s.tex[i] = g.tex_units[i];
    for (size_t i = 0; i < gpu::pipe::kMaxAttribs; ++i) s.attribs[i] = g.attribs[i];
    s.client_tex_unit = g.client_tex_unit, s.bound_vbo = g.bound_vbo, s.bound_ibo = g.bound_ibo;
    s.bound_vao = g.bound_vao, s.vao_apple = vao_is_apple();
    s.restart = misc_cap_on<GL_PRIMITIVE_RESTART>(), s.restart_fixed = misc_cap_on<GL_PRIMITIVE_RESTART_FIXED_INDEX>(), s.restart_index = g.restart_index;
    s.bound_pack_buf = g.bound_pack_buf, s.bound_unpack_buf = g.bound_unpack_buf;
}

void glPopClientAttrib() {
    if (core_rejects()) return;
    if (begin_reject()) return;
    GlContext& g = ctx();
    if (!g.client_attrib_stack.count) return set_err(GL_STACK_UNDERFLOW);
    const SavedClientAttrib& s = g.client_attrib_stack[--g.client_attrib_stack.count];
    if (s.mask & GL_CLIENT_PIXEL_STORE_BIT) {
        s.unpack.apply();
        g.pack_align = s.pack_align, g.pack_row_len = s.pack_row_len, g.pack_skip_px = s.pack_skip_px;
        g.pack_skip_rows = s.pack_skip_rows, g.pack_lsb = s.pack_lsb, g.pack_swap = s.pack_swap;
        g.pack_img_height = s.pack_img_height, g.pack_skip_imgs = s.pack_skip_imgs;
        __builtin_memcpy(g.pack_block, s.pack_block, sizeof(g.pack_block));
        g.bound_pack_buf = s.bound_pack_buf, g.bound_unpack_buf = s.bound_unpack_buf;
    }
    if (s.mask & GL_CLIENT_VERTEX_ARRAY_BIT) {
        g.lock_first = s.lock_first, g.lock_count = s.lock_count;
        if (!vao_restore(s.bound_vao, s.vao_apple)) return;
        static_cast<GlClientArrays&>(g) = s.arrays;
        set_gl_cap(GL_PRIMITIVE_RESTART, s.restart), g.restart_index = s.restart_index;
        if (es3_ok()) set_gl_cap(GL_PRIMITIVE_RESTART_FIXED_INDEX, s.restart_fixed);
        for (size_t i = 0; i < kMaxTexUnits; ++i) static_cast<GlTexCoordArray&>(g.tex_units[i]) = s.tex[i];
        for (size_t i = 0; i < gpu::pipe::kMaxAttribs; ++i) g.attribs[i] = s.attribs[i];
        g.client_tex_unit = s.client_tex_unit, g.bound_vbo = s.bound_vbo, g.bound_ibo = s.bound_ibo;
    }
}

void glGetPointerv(GLenum pname, GLvoid** params) {
    if (params && debug_pointer(pname, params)) return;
    if (core_rejects()) return;
    if (begin_reject() || !params) return;
    const GlContext& g = ctx();
    switch (pname) {
    case GL_VERTEX_ARRAY_POINTER:          *params = const_cast<void*>(g.va_pos_ptr); break;
    case GL_NORMAL_ARRAY_POINTER:          *params = const_cast<void*>(g.va_norm_ptr); break;
    case GL_COLOR_ARRAY_POINTER:           *params = const_cast<void*>(g.va_col_ptr); break;
    case GL_SECONDARY_COLOR_ARRAY_POINTER: *params = const_cast<void*>(g.va_sec_ptr); break;
    case GL_FOG_COORD_ARRAY_POINTER:       *params = const_cast<void*>(g.va_fog_ptr); break;
    case GL_INDEX_ARRAY_POINTER:           *params = const_cast<void*>(g.va_idx_ptr); break;
    case GL_EDGE_FLAG_ARRAY_POINTER:       *params = const_cast<void*>(g.va_edge_ptr); break;
    case GL_SELECTION_BUFFER_POINTER:      *params = g.sel_buf; break;
    case GL_FEEDBACK_BUFFER_POINTER:       *params = g.fb_buf; break;
    case GL_TEXTURE_COORD_ARRAY_POINTER:   *params = const_cast<void*>(g.tex_units[g.client_tex_unit].va_uv_ptr); break;
    default: set_err(GL_INVALID_ENUM); break;
    }
}

// Interleaved array layouts (GL 2.1 section 2.8, table 2.5)
void glInterleavedArrays(GLenum format, GLsizei stride, const GLvoid* pointer) {
    if (core_rejects()) return;
    if (begin_reject()) return;
    if (stride < 0) return set_err(GL_INVALID_VALUE);
    struct Layout { GLenum format; uint8_t tc, cc, nv, vc; GLenum ctype; uint8_t pc, pn, pv, s; };
    constexpr uint8_t f = sizeof(GLfloat), c = 4u * sizeof(GLubyte);
    constexpr Layout kLayouts[] = {
        {GL_V2F, 0, 0, 0, 2, 0, 0, 0, 0, 2 * f},
        {GL_V3F, 0, 0, 0, 3, 0, 0, 0, 0, 3 * f},
        {GL_C4UB_V2F, 0, 4, 0, 2, GL_UNSIGNED_BYTE, 0, 0, c, c + 2 * f},
        {GL_C4UB_V3F, 0, 4, 0, 3, GL_UNSIGNED_BYTE, 0, 0, c, c + 3 * f},
        {GL_C3F_V3F, 0, 3, 0, 3, GL_FLOAT, 0, 0, 3 * f, 6 * f},
        {GL_N3F_V3F, 0, 0, 1, 3, 0, 0, 0, 3 * f, 6 * f},
        {GL_C4F_N3F_V3F, 0, 4, 1, 3, GL_FLOAT, 0, 4 * f, 7 * f, 10 * f},
        {GL_T2F_V3F, 2, 0, 0, 3, 0, 0, 0, 2 * f, 5 * f},
        {GL_T4F_V4F, 4, 0, 0, 4, 0, 0, 0, 4 * f, 8 * f},
        {GL_T2F_C4UB_V3F, 2, 4, 0, 3, GL_UNSIGNED_BYTE, 2 * f, 0, c + 2 * f, c + 5 * f},
        {GL_T2F_C3F_V3F, 2, 3, 0, 3, GL_FLOAT, 2 * f, 0, 5 * f, 8 * f},
        {GL_T2F_N3F_V3F, 2, 0, 1, 3, 0, 0, 2 * f, 5 * f, 8 * f},
        {GL_T2F_C4F_N3F_V3F, 2, 4, 1, 3, GL_FLOAT, 2 * f, 6 * f, 9 * f, 12 * f},
        {GL_T4F_C4F_N3F_V4F, 4, 4, 1, 4, GL_FLOAT, 4 * f, 8 * f, 11 * f, 15 * f},
    };
    const Layout* l = nullptr;
    for (const Layout& e : kLayouts)
        if (e.format == format) l = &e;
    if (!l) return set_err(GL_INVALID_ENUM);
    const auto* p = static_cast<const uint8_t*>(pointer);
    const GLsizei s = stride ? stride : l->s;
    glDisableClientState(GL_EDGE_FLAG_ARRAY);
    glDisableClientState(GL_INDEX_ARRAY);
    glDisableClientState(GL_SECONDARY_COLOR_ARRAY);
    glDisableClientState(GL_FOG_COORD_ARRAY);
    if (l->tc) {
        glEnableClientState(GL_TEXTURE_COORD_ARRAY);
        glTexCoordPointer(l->tc, GL_FLOAT, s, p);
    } else {
        glDisableClientState(GL_TEXTURE_COORD_ARRAY);
    }
    if (l->cc) {
        glEnableClientState(GL_COLOR_ARRAY);
        glColorPointer(l->cc, l->ctype, s, p + l->pc);
    } else {
        glDisableClientState(GL_COLOR_ARRAY);
    }
    if (l->nv) {
        glEnableClientState(GL_NORMAL_ARRAY);
        glNormalPointer(GL_FLOAT, s, p + l->pn);
    } else {
        glDisableClientState(GL_NORMAL_ARRAY);
    }
    glEnableClientState(GL_VERTEX_ARRAY);
    glVertexPointer(l->vc, GL_FLOAT, s, p + l->pv);
}

void glEnableClientState(GLenum array) {
    if (core_rejects()) return;
    if (begin_reject()) return;
    GlContext& g = ctx();
    if (array == GL_VERTEX_ARRAY)               g.va_pos_en = true;
    else if (array == GL_COLOR_ARRAY)           g.va_col_en = true;
    else if (array == GL_NORMAL_ARRAY)          g.va_norm_en = true;
    else if (array == GL_SECONDARY_COLOR_ARRAY) g.va_sec_en = true;
    else if (array == GL_FOG_COORD_ARRAY)       g.va_fog_en = true;
    else if (array == GL_EDGE_FLAG_ARRAY)       g.va_edge_en = true;
    else if (array == GL_INDEX_ARRAY)           g.va_idx_en = true;
    else if (array == GL_TEXTURE_COORD_ARRAY)   g.tex_units[g.client_tex_unit].va_uv_en = true;
    else if (array == GL_PRIMITIVE_RESTART_NV && restart_ok()) set_gl_cap(GL_PRIMITIVE_RESTART, true);
    else set_err(GL_INVALID_ENUM);
}

void glDisableClientState(GLenum array) {
    if (core_rejects()) return;
    if (begin_reject()) return;
    GlContext& g = ctx();
    if (array == GL_VERTEX_ARRAY)               g.va_pos_en = false;
    else if (array == GL_COLOR_ARRAY)           g.va_col_en = false;
    else if (array == GL_NORMAL_ARRAY)          g.va_norm_en = false;
    else if (array == GL_SECONDARY_COLOR_ARRAY) g.va_sec_en = false;
    else if (array == GL_FOG_COORD_ARRAY)       g.va_fog_en = false;
    else if (array == GL_EDGE_FLAG_ARRAY)       g.va_edge_en = false;
    else if (array == GL_INDEX_ARRAY)           g.va_idx_en = false;
    else if (array == GL_TEXTURE_COORD_ARRAY)   g.tex_units[g.client_tex_unit].va_uv_en = false;
    else if (array == GL_PRIMITIVE_RESTART_NV && restart_ok()) set_gl_cap(GL_PRIMITIVE_RESTART, false);
    else set_err(GL_INVALID_ENUM);
}

void glVertexPointer(GLint size, GLenum type, GLsizei stride, const GLvoid* ptr) {
    if (core_rejects()) return;
    if (begin_reject() || !array_args(kArrCoord | kArrPacked, 2, 4, false, size, type, stride, ptr)) return;
    ctx().va_pos_sz = size; ctx().va_pos_type = type; ctx().va_pos_stride = stride;
    ctx().va_pos_ptr = ptr; ctx().va_pos_vbo = ctx().bound_vbo;
}

void glColorPointer(GLint size, GLenum type, GLsizei stride, const GLvoid* ptr) {
    if (core_rejects()) return;
    if (begin_reject() || !array_args(kArrAll | kArrPacked, 3, 4, true, size, type, stride, ptr)) return;
    ctx().va_col_sz = size; ctx().va_col_type = type; ctx().va_col_stride = stride;
    ctx().va_col_ptr = ptr; ctx().va_col_vbo = ctx().bound_vbo;
}

void glNormalPointer(GLenum type, GLsizei stride, const GLvoid* ptr) {
    if (core_rejects()) return;
    const GLint n = attr_packed(type) ? 4 : 3; // a word holds four components
    if (begin_reject() || !array_args(kArrNormal | kArrPacked, n, n, false, n, type, stride, ptr)) return;
    ctx().va_norm_type = type; ctx().va_norm_stride = stride;
    ctx().va_norm_ptr = ptr; ctx().va_norm_vbo = ctx().bound_vbo;
}

void glTexCoordPointer(GLint size, GLenum type, GLsizei stride, const GLvoid* ptr) {
    if (core_rejects()) return;
    if (begin_reject()) return;
    if (!array_args(kArrCoord | kArrPacked, 1, 4, false, size, type, stride, ptr)) return;
    GlTexUnit& tu = ctx().tex_units[ctx().client_tex_unit];
    tu.va_uv_sz = size, tu.va_uv_type = type, tu.va_uv_stride = stride, tu.va_uv_ptr = ptr, tu.va_uv_vbo = ctx().bound_vbo;
}

void glIndexPointer(GLenum type, GLsizei stride, const GLvoid* ptr) {
    if (core_rejects()) return;
    if (begin_reject()) return;
    constexpr uint32_t kTypes = (kArrCoord & ~arr_type(GL_HALF_FLOAT)) | arr_type(GL_UNSIGNED_BYTE);
    if (!array_args(kTypes, 1, 1, false, 1, type, stride, ptr)) return;
    GlContext& g = ctx();
    g.va_idx_type = type, g.va_idx_stride = stride, g.va_idx_ptr = ptr, g.va_idx_vbo = g.bound_vbo;
}

// EXT_vertex_array: the core commands plus the count of static elements, kept for its query
namespace {
template <class F> void ext_pointer(GLsizei count, GLsizei& slot, const F& core) {
    if (begin_reject()) return;
    if (count < 0) return set_err(GL_INVALID_VALUE);
    const ErrScope err;
    core();
    if (err.ok()) slot = count;
}
} // namespace

// Client state takes effect immediately, including during display-list compilation.
// The existing draw paths can read the locked range directly without caching a copy.
void glLockArraysEXT(GLint first, GLsizei count) {
    if (core_rejects() || begin_reject()) return;
    GlContext& g = ctx();
    if (g.lock_count) return set_err(GL_INVALID_OPERATION);
    if (first < 0 || count <= 0) return set_err(GL_INVALID_VALUE);
    g.lock_first = first, g.lock_count = count;
}

void glUnlockArraysEXT() {
    if (core_rejects() || begin_reject()) return;
    GlContext& g = ctx();
    if (!g.lock_count) return set_err(GL_INVALID_OPERATION);
    g.lock_first = g.lock_count = 0;
}

void glArrayElementEXT(GLint i) { glArrayElement(i); }
void glDrawArraysEXT(GLenum mode, GLint first, GLsizei count) { glDrawArrays(mode, first, count); }
void glGetPointervEXT(GLenum pname, GLvoid** params) { glGetPointerv(pname, params); }
void glVertexPointerEXT(GLint size, GLenum type, GLsizei stride, GLsizei count, const GLvoid* ptr) {
    ext_pointer(count, ctx().va_count[0], [&] { glVertexPointer(size, type, stride, ptr); });
}
void glNormalPointerEXT(GLenum type, GLsizei stride, GLsizei count, const GLvoid* ptr) {
    ext_pointer(count, ctx().va_count[1], [&] { glNormalPointer(type, stride, ptr); });
}
void glColorPointerEXT(GLint size, GLenum type, GLsizei stride, GLsizei count, const GLvoid* ptr) {
    ext_pointer(count, ctx().va_count[2], [&] { glColorPointer(size, type, stride, ptr); });
}
void glIndexPointerEXT(GLenum type, GLsizei stride, GLsizei count, const GLvoid* ptr) {
    ext_pointer(count, ctx().va_count[3], [&] { glIndexPointer(type, stride, ptr); });
}
void glTexCoordPointerEXT(GLint size, GLenum type, GLsizei stride, GLsizei count, const GLvoid* ptr) {
    ext_pointer(count, ctx().tex_units[ctx().client_tex_unit].va_uv_count,
                [&] { glTexCoordPointer(size, type, stride, ptr); });
}
void glEdgeFlagPointerEXT(GLsizei stride, GLsizei count, const GLboolean* ptr) {
    ext_pointer(count, ctx().va_count[4], [&] { glEdgeFlagPointer(stride, ptr); });
}

void glDrawArrays(GLenum mode, GLint first, GLsizei count) {
    GlContext& g = ctx();
    if (g.rec_list_id && count > 0 && dl_compile_draw(mode, count, &first, 0u, nullptr)) return;
    if (!draw_mode_valid(mode)) return set_err(GL_INVALID_ENUM);
    if (count < 0) return set_err(GL_INVALID_VALUE);
    if (g.in_begin || draw_invalid()) return set_err(GL_INVALID_OPERATION);
    if (!xfb_mode_ok(mode) || !fb_draw_ok()) return;
    if (fb_mode()) return fb_draw(mode, count, first, 0u, nullptr);
    if (glsl_active() || ff_pipe_active()) return glsl_draw_arrays(mode, first, count);
    if (!g.ready || !g.va_pos_en || (!g.va_pos_ptr && g.va_pos_vbo == 0u) || count <= 0) return;
    if (mode == GL_POINTS) {
        for (GLint i = 0; i < count; ++i) submit_model_point(fetch_va_vert(first + i));
    } else if (mode == GL_LINES) {
        for (GLint i = 0; i + 1 < count; i += 2) submit_model_line(fetch_va_vert(first + i), fetch_va_vert(first + i + 1));
    } else if (mode == GL_LINE_STRIP || mode == GL_LINE_LOOP) {
        for (GLint i = 0; i + 1 < count; ++i) submit_model_line(fetch_va_vert(first + i), fetch_va_vert(first + i + 1));
        if (mode == GL_LINE_LOOP && count >= 2) submit_model_line(fetch_va_vert(first + count - 1), fetch_va_vert(first));
    } else if (mode == GL_TRIANGLES) {
        const Mat4& mvp = get_mvp();
        for (GLint i = 0; i + 2 < count; i += 3) {
            submit_xform_tri(xform_vert(mvp, fetch_va_vert(first + i)),
                             xform_vert(mvp, fetch_va_vert(first + i + 1)),
                             xform_vert(mvp, fetch_va_vert(first + i + 2)));
        }
    } else if (mode == GL_TRIANGLE_STRIP) {
        if (count >= 3) {
            const Mat4& mvp = get_mvp();
            XformVert v0 = xform_vert(mvp, fetch_va_vert(first));
            XformVert v1 = xform_vert(mvp, fetch_va_vert(first + 1));
            for (GLint i = 2; i < count; ++i) {
                const XformVert v2 = xform_vert(mvp, fetch_va_vert(first + i));
                if ((i & 1) == 0) submit_xform_tri(v0, v1, v2);
                else              submit_xform_tri(v1, v0, v2);
                v0 = v1; v1 = v2;
            }
        }
    } else if (mode == GL_TRIANGLE_FAN || mode == GL_POLYGON) {
        if (count >= 3) {
            const Mat4& mvp = get_mvp();
            const XformVert v0 = xform_vert(mvp, fetch_va_vert(first));
            XformVert prev = xform_vert(mvp, fetch_va_vert(first + 1));
            for (GLint i = 2; i < count; ++i) {
                const XformVert cur = xform_vert(mvp, fetch_va_vert(first + i));
                submit_xform_tri(v0, prev, cur);
                prev = cur;
            }
        }
    } else if (mode == GL_QUADS) {
        const Mat4& mvp = get_mvp();
        for (GLint i = 0; i + 3 < count; i += 4) {
            const XformVert v0 = xform_vert(mvp, fetch_va_vert(first + i));
            const XformVert v1 = xform_vert(mvp, fetch_va_vert(first + i + 1));
            const XformVert v2 = xform_vert(mvp, fetch_va_vert(first + i + 2));
            const XformVert v3 = xform_vert(mvp, fetch_va_vert(first + i + 3));
            submit_xform_tri(v0, v1, v2);
            submit_xform_tri(v0, v2, v3);
        }
    }
}

// Draws the index runs between restart indices one by one, for lists, feedback and the fixed-function drivers
static bool draw_restart_runs(GLenum mode, GLsizei count, GLenum type, const void* indices) {
    GlContext& g = ctx();
    const size_t sz = type == GL_UNSIGNED_BYTE ? 1u : type == GL_UNSIGNED_SHORT ? 2u : 4u;
    const uint8_t* ib = resolve_vbo_elem(indices, g.bound_ibo, 0u, sz, static_cast<size_t>(count) * sz);
    if (!ib) return false;
    const RestartCut cut = restart_cut(static_cast<uint32_t>(sz));
    const GLenum cap = misc_cap_on<GL_PRIMITIVE_RESTART_FIXED_INDEX>() ? GL_PRIMITIVE_RESTART_FIXED_INDEX : GL_PRIMITIVE_RESTART;
    const bool both = cap != GL_PRIMITIVE_RESTART && misc_cap_on<GL_PRIMITIVE_RESTART>();
    set_gl_cap(GL_PRIMITIVE_RESTART, false);
    if (cap != GL_PRIMITIVE_RESTART) set_gl_cap(cap, false);
    for (GLsizei i = 0, at = 0; i <= count; ++i) {
        uint32_t v = 0;
        if (i < count) __builtin_memcpy(&v, ib + static_cast<size_t>(i) * sz, sz);
        if (i < count && v != cut.index) continue;
        if (i > at) glDrawElements(mode, i - at, type, static_cast<const uint8_t*>(indices) + static_cast<size_t>(at) * sz);
        at = i + 1;
    }
    set_gl_cap(cap, true);
    if (both) set_gl_cap(GL_PRIMITIVE_RESTART, true);
    return true;
}

void glDrawElements(GLenum mode, GLsizei count, GLenum type, const void* indices) {
    GlContext& g = ctx();
    if (restart_cut(1u).on && count > 0 && draw_mode_valid(mode) && !g.in_begin &&
        (type == GL_UNSIGNED_BYTE || type == GL_UNSIGNED_SHORT || type == GL_UNSIGNED_INT) &&
        (g.rec_list_id || fb_mode() || !(glsl_active() || ff_pipe_active())) && draw_restart_runs(mode, count, type, indices))
        return;
    if (g.rec_list_id && count > 0 && (type == GL_UNSIGNED_BYTE || type == GL_UNSIGNED_SHORT || type == GL_UNSIGNED_INT)) {
        const size_t sz = type == GL_UNSIGNED_BYTE ? 1u : type == GL_UNSIGNED_SHORT ? 2u : 4u;
        const uint8_t* ib = resolve_vbo_elem(indices, g.bound_ibo, 0u, sz, static_cast<size_t>(count) * sz);
        if (ib && dl_compile_draw(mode, count, nullptr, type, ib)) return;
    }
    if (!draw_mode_valid(mode) || (type != GL_UNSIGNED_BYTE && type != GL_UNSIGNED_SHORT && type != GL_UNSIGNED_INT))
        return set_err(GL_INVALID_ENUM);
    if (count < 0) return set_err(GL_INVALID_VALUE);
    if (g.in_begin || draw_invalid() || (g.core && !g.bound_ibo && !indices)) return set_err(GL_INVALID_OPERATION); // client memory: undefined
    if (!xfb_mode_ok(mode) || !fb_draw_ok()) return;
    if (fb_mode()) {
        const size_t sz = type == GL_UNSIGNED_BYTE ? 1u : type == GL_UNSIGNED_SHORT ? 2u : 4u;
        const uint8_t* ib = resolve_vbo_elem(indices, g.bound_ibo, 0u, sz, static_cast<size_t>(count) * sz);
        if (ib) fb_draw(mode, count, 0, type, ib);
        return;
    }
    if (glsl_active() || ff_pipe_active()) return glsl_draw_elements(mode, count, type, indices);
    if (!g.ready || !g.va_pos_en || (!g.va_pos_ptr && g.va_pos_vbo == 0u) || count <= 0) return;
    const size_t idx_bytes = (type == GL_UNSIGNED_BYTE) ? 1u : ((type == GL_UNSIGNED_INT) ? 4u : 2u);
    const uint8_t* ibase = resolve_vbo_elem(indices, g.bound_ibo, 0u, idx_bytes, static_cast<size_t>(count) * idx_bytes);
    if (!ibase) return;
    auto get_idx = [&](GLsizei i) -> GLint {
        if (type == GL_UNSIGNED_BYTE) return static_cast<GLint>(ibase[i]) + g.base_vertex;
        if (type == GL_UNSIGNED_INT)  return static_cast<GLint>(reinterpret_cast<const uint32_t*>(ibase)[i]) + g.base_vertex;
        return static_cast<GLint>(reinterpret_cast<const uint16_t*>(ibase)[i]) + g.base_vertex;
    };
    if (mode == GL_POINTS) {
        for (GLsizei i = 0; i < count; ++i) submit_model_point(fetch_va_vert(get_idx(i)));
    } else if (mode == GL_LINES) {
        for (GLsizei i = 0; i + 1 < count; i += 2) submit_model_line(fetch_va_vert(get_idx(i)), fetch_va_vert(get_idx(i + 1)));
    } else if (mode == GL_LINE_STRIP || mode == GL_LINE_LOOP) {
        for (GLsizei i = 0; i + 1 < count; ++i) submit_model_line(fetch_va_vert(get_idx(i)), fetch_va_vert(get_idx(i + 1)));
        if (mode == GL_LINE_LOOP && count >= 2) submit_model_line(fetch_va_vert(get_idx(count - 1)), fetch_va_vert(get_idx(0)));
    } else if (mode == GL_TRIANGLES) {
        const Mat4& mvp = get_mvp();
        for (GLsizei i = 0; i + 2 < count; i += 3) {
            submit_xform_tri(xform_vert(mvp, fetch_va_vert(get_idx(i))),
                             xform_vert(mvp, fetch_va_vert(get_idx(i + 1))),
                             xform_vert(mvp, fetch_va_vert(get_idx(i + 2))));
        }
    } else if (mode == GL_TRIANGLE_STRIP) {
        if (count >= 3) {
            const Mat4& mvp = get_mvp();
            XformVert v0 = xform_vert(mvp, fetch_va_vert(get_idx(0)));
            XformVert v1 = xform_vert(mvp, fetch_va_vert(get_idx(1)));
            for (GLsizei i = 2; i < count; ++i) {
                const XformVert v2 = xform_vert(mvp, fetch_va_vert(get_idx(i)));
                if ((i & 1) == 0) submit_xform_tri(v0, v1, v2);
                else              submit_xform_tri(v1, v0, v2);
                v0 = v1; v1 = v2;
            }
        }
    } else if (mode == GL_TRIANGLE_FAN || mode == GL_POLYGON) {
        if (count >= 3) {
            const Mat4& mvp = get_mvp();
            const XformVert v0 = xform_vert(mvp, fetch_va_vert(get_idx(0)));
            XformVert prev = xform_vert(mvp, fetch_va_vert(get_idx(1)));
            for (GLsizei i = 2; i < count; ++i) {
                const XformVert cur = xform_vert(mvp, fetch_va_vert(get_idx(i)));
                submit_xform_tri(v0, prev, cur);
                prev = cur;
            }
        }
    } else if (mode == GL_QUADS) {
        const Mat4& mvp = get_mvp();
        for (GLsizei i = 0; i + 3 < count; i += 4) {
            const XformVert v0 = xform_vert(mvp, fetch_va_vert(get_idx(i)));
            const XformVert v1 = xform_vert(mvp, fetch_va_vert(get_idx(i + 1)));
            const XformVert v2 = xform_vert(mvp, fetch_va_vert(get_idx(i + 2)));
            const XformVert v3 = xform_vert(mvp, fetch_va_vert(get_idx(i + 3)));
            submit_xform_tri(v0, v1, v2);
            submit_xform_tri(v0, v2, v3);
        }
    }
}

void glDrawRangeElements(GLenum mode, GLuint start, GLuint end, GLsizei count, GLenum type, const void* indices) {
    if (end < start) return set_err(GL_INVALID_VALUE);
    glDrawElements(mode, count, type, indices);
}

