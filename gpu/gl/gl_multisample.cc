// Multisampled textures, the sample mask and sample positions (GL_ARB_texture_multisample,
// GL_ARB_texture_storage_multisample)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "gl/gl_int.h"
#include "core/pipe.h"

uint32_t max_tex_size();

namespace glint {

bool tex_ms_ok() { return (ctx().pipe_caps.features & abi::kPipeFeatTexMs) && max_samples(ctx()); }
bool sample_shading_ok() { return (ctx().pipe_caps.features2 & abi::kPipeFeat2SampleShading) && max_samples(ctx()) && integer_ok(); }

uint32_t sample_count(uint32_t n) {
    const uint32_t have = ctx().pipe_caps.sample_counts & ~1u;
    for (uint32_t c = 2; n && c && c <= have; c *= 2u)
        if ((have & c) && c >= n) return c;
    return 0u;
}

uint32_t sample_count(uint32_t n, abi::PipeFmt f) { return fmt_can(f, abi::kFmtCapMultisample) ? sample_count(n) : 0u; }

} // namespace glint

using namespace glint;

namespace {

void tex_image_ms(uint32_t k, bool proxy, GLsizei samples, GLenum ifmt, GLsizei w, GLsizei h, GLsizei d, GLboolean fixed,
                  bool storage) {
    GlContext& g = ctx();
    if (!tgt_ms(k) || !tex_ms_ok()) return set_err(GL_INVALID_ENUM);
    const GLenum base = fb_base_format(ifmt);
    const bool index = base == GL_STENCIL_INDEX && base_internal_format(static_cast<GLint>(ifmt)) == GL_NONE; // of renderbuffers only
    if (base == GL_NONE || index || (storage && base == ifmt)) return set_err(GL_INVALID_ENUM);
    const GLsizei least = storage ? 1 : 0;
    if (samples < 1 || w < least || h < least || d < least) return set_err(GL_INVALID_VALUE);
    const uint32_t n = sample_count(static_cast<uint32_t>(samples), store_fmt(base, image_fmt(base, ifmt)));
    const GLsizei lim = static_cast<GLsizei>(max_tex_size()), layers = k == kTgt2DMS ? 1 : static_cast<GLsizei>(max_tex_layers());
    const bool fits = w <= lim && h <= lim && d <= layers;
    const uint32_t uw = static_cast<uint32_t>(w), uh = static_cast<uint32_t>(h), ud = static_cast<uint32_t>(d);
    if (proxy) {
        g.proxy[k] = n && fits ? GlProxy{0u, uw, uh, ud, ifmt, base, n, fixed != GL_FALSE} : GlProxy{};
        return;
    }
    if (!fits) return set_err(GL_INVALID_VALUE);
    if (!n) return set_err(GL_INVALID_OPERATION);
    GlTexture* t = ensure_tex(g, g.tex_units[g.active_tex_unit].bound[k]);
    if (!t) return set_err(GL_OUT_OF_MEMORY);
    if (t->immutable || (storage && tex_user_name(tex_name(g, *t)) == 0u)) return set_err(GL_INVALID_OPERATION);
    if (!g.ready) return;
    tex_discard(*t);
    t->ifmt = ifmt, t->base_fmt = base;
    if (!glsl_tex_image_ms(*t, uw, uh, ud, n)) return set_err(GL_OUT_OF_MEMORY);
    t->fixed_samples = fixed != GL_FALSE, t->immutable = storage, t->imm_levels = storage;
    g.state_dirty = true;
    tex_changed(*t);
}

} // namespace

extern "C" {

void glTexImage2DMultisample(GLenum target, GLsizei samples, GLenum internalformat, GLsizei width, GLsizei height,
                             GLboolean fixedsamplelocations) {
    state_changed(kSgTexObj);
    const bool proxy = target == GL_PROXY_TEXTURE_2D_MULTISAMPLE;
    if (!proxy && gl_compile([=] { glTexImage2DMultisample(target, samples, internalformat, width, height, fixedsamplelocations); })) return;
    if (begin_reject()) return;
    if (!proxy && target != GL_TEXTURE_2D_MULTISAMPLE) return set_err(GL_INVALID_ENUM);
    tex_image_ms(kTgt2DMS, proxy, samples, internalformat, width, height, 1, fixedsamplelocations, false);
}

void glTexImage3DMultisample(GLenum target, GLsizei samples, GLenum internalformat, GLsizei width, GLsizei height, GLsizei depth,
                             GLboolean fixedsamplelocations) {
    state_changed(kSgTexObj);
    const bool proxy = target == GL_PROXY_TEXTURE_2D_MULTISAMPLE_ARRAY;
    if (!proxy && gl_compile([=] { glTexImage3DMultisample(target, samples, internalformat, width, height, depth, fixedsamplelocations); })) return;
    if (begin_reject()) return;
    if (!proxy && target != GL_TEXTURE_2D_MULTISAMPLE_ARRAY) return set_err(GL_INVALID_ENUM);
    tex_image_ms(kTgt2DMSArray, proxy, samples, internalformat, width, height, depth, fixedsamplelocations, false);
}

void glTexStorage2DMultisample(GLenum target, GLsizei samples, GLenum internalformat, GLsizei width, GLsizei height,
                               GLboolean fixedsamplelocations) {
    state_changed(kSgTexObj);
    if (begin_reject()) return;
    const bool proxy = target == GL_PROXY_TEXTURE_2D_MULTISAMPLE;
    if (!proxy && target != GL_TEXTURE_2D_MULTISAMPLE) return set_err(GL_INVALID_ENUM);
    tex_image_ms(kTgt2DMS, proxy, samples, internalformat, width, height, 1, fixedsamplelocations, true);
}

void glTexStorage3DMultisample(GLenum target, GLsizei samples, GLenum internalformat, GLsizei width, GLsizei height, GLsizei depth,
                               GLboolean fixedsamplelocations) {
    state_changed(kSgTexObj);
    if (begin_reject()) return;
    const bool proxy = target == GL_PROXY_TEXTURE_2D_MULTISAMPLE_ARRAY;
    if (!proxy && target != GL_TEXTURE_2D_MULTISAMPLE_ARRAY) return set_err(GL_INVALID_ENUM);
    tex_image_ms(kTgt2DMSArray, proxy, samples, internalformat, width, height, depth, fixedsamplelocations, true);
}

// Positions in the pixel from its lower left corner; render targets are stored top-down
void glGetMultisamplefv(GLenum pname, GLuint index, GLfloat* val) {
    if (begin_reject()) return;
    if (pname != GL_SAMPLE_POSITION) return set_err(GL_INVALID_ENUM);
    const uint32_t n = draw_samples(ctx());
    if (index >= n) return set_err(GL_INVALID_VALUE);
    float p[2];
    gpu::pipe::sample_position(ctx().pipe_caps, n, index, p);
    if (val) val[0] = p[0], val[1] = draw_up(ctx()) ? p[1] : 1.0f - p[1];
}

// GL_ARB_sample_shading
void glMinSampleShading(GLfloat value) {
    if (gl_compile([=] { glMinSampleShading(value); })) return;
    if (begin_reject()) return;
    if (!sample_shading_ok()) return set_err(GL_INVALID_OPERATION);
    flush_tris();
    state_changed(kSgFrag);
    ctx().min_sample_shading = value > 0.0f ? (value < 1.0f ? value : 1.0f) : 0.0f;
}

void glSampleMaski(GLuint maskNumber, GLbitfield mask) {
    if (gl_compile([=] { glSampleMaski(maskNumber, mask); })) return;
    if (begin_reject()) return;
    if (maskNumber) return set_err(GL_INVALID_VALUE); // GL_MAX_SAMPLE_MASK_WORDS is 1
    GlContext& g = ctx();
    if (g.sample_mask == mask) return;
    flush_tris();
    state_changed(kSgFrag);
    g.sample_mask = mask;
}

} // extern "C"
