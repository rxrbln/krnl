// OpenGL programmable pipeline: gl_glsl_pipe
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "gl/gl_glsl_int.h"

namespace glint {



uint32_t stencil_op(GLenum op) {
    using O = abi::PipeStencilOp;
    O r = O::kKeep;
    if (op == GL_ZERO) r = O::kZero;
    else if (op == GL_REPLACE) r = O::kReplace;
    else if (op == GL_INCR) r = O::kIncrSat;
    else if (op == GL_DECR) r = O::kDecrSat;
    else if (op == GL_INVERT) r = O::kInvert;
    else if (op == GL_INCR_WRAP) r = O::kIncrWrap;
    else if (op == GL_DECR_WRAP) r = O::kDecrWrap;
    return static_cast<uint32_t>(r);
}


uint32_t blend_factor(GLenum f) {
    using B = abi::PipeBlendFactor;
    B r = B::kOne;
    switch (f) {
    case GL_ZERO: r = B::kZero; break;
    case GL_SRC_COLOR: r = B::kSrcColor; break;
    case GL_ONE_MINUS_SRC_COLOR: r = B::kOneMinusSrcColor; break;
    case GL_DST_COLOR: r = B::kDstColor; break;
    case GL_ONE_MINUS_DST_COLOR: r = B::kOneMinusDstColor; break;
    case GL_SRC_ALPHA: r = B::kSrcAlpha; break;
    case GL_ONE_MINUS_SRC_ALPHA: r = B::kOneMinusSrcAlpha; break;
    case GL_DST_ALPHA: r = B::kDstAlpha; break;
    case GL_ONE_MINUS_DST_ALPHA: r = B::kOneMinusDstAlpha; break;
    case GL_CONSTANT_COLOR: r = B::kConstColor; break;
    case GL_ONE_MINUS_CONSTANT_COLOR: r = B::kOneMinusConstColor; break;
    case GL_CONSTANT_ALPHA: r = B::kConstAlpha; break;
    case GL_ONE_MINUS_CONSTANT_ALPHA: r = B::kOneMinusConstAlpha; break;
    case GL_SRC_ALPHA_SATURATE: r = B::kSrcAlphaSaturate; break;
    case GL_SRC1_COLOR: r = B::kSrc1Color; break;
    case GL_ONE_MINUS_SRC1_COLOR: r = B::kOneMinusSrc1Color; break;
    case GL_SRC1_ALPHA: r = B::kSrc1Alpha; break;
    case GL_ONE_MINUS_SRC1_ALPHA: r = B::kOneMinusSrc1Alpha; break;
    default: break;
    }
    return static_cast<uint32_t>(r);
}

uint32_t blend_eq(GLenum e) {
    using E = abi::PipeBlendEq;
    E r = E::kAdd;
    if (e == GL_FUNC_SUBTRACT) r = E::kSubtract;
    else if (e == GL_FUNC_REVERSE_SUBTRACT) r = E::kReverseSubtract;
    else if (e == GL_MIN) r = E::kMin;
    else if (e == GL_MAX) r = E::kMax;
    return static_cast<uint32_t>(r);
}


uint32_t poly_mode(GLenum m) {
    return static_cast<uint32_t>(m == GL_POINT ? abi::PipePolyMode::kPoint
                                 : m == GL_LINE ? abi::PipePolyMode::kLine : abi::PipePolyMode::kFill);
}


uint32_t wrap(GLenum w) {
    using W = abi::PipeWrap;
    W r = W::kRepeat;
    if (w == GL_CLAMP) r = W::kClamp;
    else if (w == GL_CLAMP_TO_EDGE) r = W::kClampToEdge;
    else if (w == kGlClampToBorder) r = W::kClampToBorder;
    else if (w == GL_MIRRORED_REPEAT) r = W::kMirroredRepeat;
    else if (w == GL_MIRROR_CLAMP_TO_EDGE) r = W::kMirrorClampToEdge;
    return static_cast<uint32_t>(r);
}


// Colour target of each draw buffer, handle 0 for none; GL_FRONT_AND_BACK and GL_LEFT write both window buffers.
// Returns the count up to the last target.
uint32_t draw_targets(GlImagePlace out[kMaxDrawBuffers]) {
    const GlContext& g = ctx();
    uint32_t win[kMaxDrawBuffers] = {};
    uint32_t n = g.bound_fbo ? g.dfb.ncolors : window_draw_bos(g, win);
    if (n > 1u && hw_fixed(g)) n = 1u; // push_draw repeats the draw for the front buffer
    for (uint32_t i = 0; i < kMaxDrawBuffers; ++i)
        out[i] = i >= n ? GlImagePlace{} : g.bound_fbo ? g.dfb.color_at[i] : GlImagePlace{win[i], 0u, 0u};
    return n;
}

// Front buffer of a window draw to both buffers where the hardware has one colour target, else 0
uint32_t second_buffer() {
    const GlContext& g = ctx();
    uint32_t win[kMaxDrawBuffers] = {};
    return hw_fixed(g) && !g.bound_fbo && window_draw_bos(g, win) > 1u ? win[1] : 0u;
}

void emit_targets() {
    GlImagePlace color[kMaxDrawBuffers];
    const GlContext& g = ctx();
    const uint32_t n = draw_targets(color);
    const GlImagePlace zs = g.bound_fbo ? g.dfb.zs_at : GlImagePlace{g.z_bo, 0u, 0u};
    // sRGB buffers take stored values unless GL_FRAMEBUFFER_SRGB encodes
    const bool raw = g.bound_fbo && g.dfb.any_srgb && !misc_cap_on<GL_FRAMEBUFFER_SRGB>();
    bool views = raw;
    for (uint32_t i = 0; i < n; ++i) views |= color[i].view != abi::PipeFmt::kNone;
    const uint32_t samples = no_targets(g) && no_attach_ok() ? g.dfb.samples : 0u;
    const bool apart = g.bound_fbo && g.dfb.zs_apart;
    const uint32_t len = apart ? 9 + 4 * n : samples ? 6u : 5 + (views ? 4 : 3) * n;
    uint32_t w[9 + 4 * kMaxDrawBuffers];
    hdr(w, GpuCmdOp::kPipeSetTargets, static_cast<uint16_t>(len));
    w[1] = n, w[2] = zs.handle ? zs.handle : abi::kPipeNone, w[3] = zs.level, w[4] = zs.layer, w[5] = samples;
    for (uint32_t i = 0; i < n; ++i)
        w[5 + 3 * i] = color[i].handle ? color[i].handle : abi::kPipeNone, w[6 + 3 * i] = color[i].level, w[7 + 3 * i] = color[i].layer;
    for (uint32_t i = 0; (views || apart) && i < n; ++i)
        w[5 + 3 * n + i] = color[i].handle && views ? static_cast<uint32_t>(raw ? raw_view(color[i].view, g.dfb.fmts[i]) : color[i].view) : 0u;
    if (apart) w[5 + 4 * n] = 0, w[6 + 4 * n] = g.dfb.s_at.handle, w[7 + 4 * n] = g.dfb.s_at.level, w[8 + 4 * n] = g.dfb.s_at.layer;
    emit(key_of(GpuCmdOp::kPipeSetTargets), w, len);
}

// Multisample fragment operations (GL 2.1 section 4.1.3), off without GL_MULTISAMPLE or samples
void emit_samples(bool raw) {
    const GlContext& g = ctx();
    const uint32_t n = draw_samples(g), all = (1u << n) - 1u;
    const bool on = n && g.multisample_en && !raw;
    const uint32_t want = on && misc_cap_on<GL_SAMPLE_MASK>() ? g.sample_mask : ~0u;
    uint32_t w[4], mask = ~0u;
    if (on && misc_cap_on<GL_SAMPLE_COVERAGE>()) {
        mask = (1u << static_cast<uint32_t>(g.sample_cov_val * static_cast<float>(n) + 0.5f)) - 1u;
        if (g.sample_cov_inv) mask = ~mask & all;
    }
    // Integer colours have no alpha value to derive coverage from
    const bool ints = fmt_is_int(g.dfb.fmts[0]);
    const uint32_t len = sample_shading_ok() ? 4u : 3u;
    hdr(w, GpuCmdOp::kPipeSetSamples, len);
    w[1] = mask & want;
    w[2] = (on && !ints && g.sample_cov_en ? abi::kPipeMsAlphaToCoverage : 0u) |
           (on && !ints && misc_cap_on<GL_SAMPLE_ALPHA_TO_ONE>() ? abi::kPipeMsAlphaToOne : 0u);
    w[3] = fbits(on && misc_cap_on<GL_SAMPLE_SHADING>() ? g.min_sample_shading : 0.0f);
    emit(key_of(GpuCmdOp::kPipeSetSamples), w, len);
}

// Enable and rectangle of kPipeSetScissor for a scissor rectangle in storage rows
void scissor_words(bool on, const uint32_t sc[4], uint32_t w[5]) {
    const GlContext& g = ctx();
    uint32_t x0 = 0, y0 = 0, x1 = ~0u, y1 = ~0u;
    const bool win = window_in_part(g); // pixels beside the window do not belong to it (GL 2.1 section 4.1.1)
    if (win) y0 = g.height - g.win_h, x1 = g.win_w, y1 = g.height;
    const bool none = no_targets(g); // nor do those outside of a framebuffer whose images the draw does not reach
    if (none) x1 = g.dfb.width, y0 = draw_up(g) ? 0u : g.dfb.height - g.dfb.rows, y1 = y0 + g.dfb.rows;
    if (on) {
        x0 = x0 > sc[0] ? x0 : sc[0], y0 = y0 > sc[1] ? y0 : sc[1];
        x1 = x1 < sc[0] + sc[2] ? x1 : sc[0] + sc[2], y1 = y1 < sc[1] + sc[3] ? y1 : sc[1] + sc[3];
        if (x1 <= x0 || y1 <= y0) x1 = x0, y1 = y0;
    }
    w[0] = on || win || none, w[1] = x0, w[2] = y0, w[3] = x1 - x0, w[4] = y1 - y0;
    if (!w[0]) w[1] = w[2] = w[3] = w[4] = 0;
}

// All viewports, for a program that selects one by gl_ViewportIndex
void emit_views(ProgObj& p) {
    const GlContext& g = ctx();
    if (p.views < 0) {
        p.views = 0;
        for (const gpu::shader::Io& o : p.prg.stage(p.prg.last()).outputs) p.views |= o.sem == gpu::shader::Sem::kViewport;
    }
    if (!p.views) return;
    const bool up = draw_up(g);
    const float rows = static_cast<float>(active_fb_height(g));
    uint32_t w[2 + kMaxViewports * abi::kPipeViewportWords];
    hdr(w, GpuCmdOp::kPipeSetViewports, sizeof(w) / 4u);
    w[1] = kMaxViewports;
    for (uint32_t i = 0; i < kMaxViewports; ++i) {
        const GlViewRect r = view_rect(g, i);
        uint32_t* v = w + 2 + i * abi::kPipeViewportWords;
        const float edge = g.clip_upper ? r.y + r.h : r.y; // of clip y -1
        v[0] = fbits(r.x), v[1] = fbits(up ? edge : rows - edge), v[2] = fbits(r.w), v[3] = fbits(up != g.clip_upper ? r.h : -r.h);
        v[4] = fbits(r.n), v[5] = fbits(r.f);
        uint32_t sc[4];
        scissor_storage(view_scissor(g, i), sc);
        scissor_words(view_scissor_on(g, i), sc, v + 6);
    }
    emit(kKeyViews, w, sizeof(w) / 4u);
}


// A draw command; to both window buffers it is repeated on one colour target, first without depth and stencil
// writes so that the tests of both passes see the same values
void push_draw(const uint32_t* w, uint32_t n) {
    if (const uint32_t front = second_buffer()) {
        Vec<uint32_t>& sent = S()->cache[key_of(GpuCmdOp::kPipeSetDepthStencil)];
        uint32_t ds[17];
        if (sent.size() == 17u) {
            __builtin_memcpy(ds, sent.data(), sizeof(ds));
            ds[1] &= ~abi::kPipeDsDepthWrite, ds[9] = ds[16] = 0u;
            push_words(ds, 17);
            with_target(front, [&] { push_words(w, n); });
            push_words(sent.data(), 17);
        }
    }
    push_words(w, n);
}

// raw: only the scissor and colour masks apply, as for glAccum(GL_RETURN) (GL 2.1 section 4.2.4)
void emit_fragment_ops(bool raw) {
    GlContext& g = ctx();
    emit_targets();
    uint32_t w[18];
    hdr(w, GpuCmdOp::kPipeSetScissor, 6);
    const uint32_t sc[4] = {g.sc_x, g.sc_y, g.sc_w, g.sc_h};
    scissor_words(g.scissor_en, sc, w + 1);
    emit(key_of(GpuCmdOp::kPipeSetScissor), w, 6);

    // RGBA logic op replaces blending (GL 2.1 section 4.1.10)
    const bool logic = !raw && misc_cap_on<GL_COLOR_LOGIC_OP>();
    hdr(w, GpuCmdOp::kPipeSetLogicOp, 3);
    w[1] = logic, w[2] = g.logic_op - GL_CLEAR;
    emit(key_of(GpuCmdOp::kPipeSetLogicOp), w, 3);
    // Attachments blend by their draw buffer, all colour buffers of the window by the first one
    GlImagePlace color[kMaxDrawBuffers];
    const uint32_t nrt = draw_targets(color);
    for (uint32_t rt = 0; rt < (nrt > 1u ? nrt : 1u); ++rt) {
        // Formats without alpha keep it at 1: destination alpha factors read it as 1 (as Mesa st_atom_blend.c)
        const GLenum base = g.bound_fbo ? g.dfb.bases[rt] : window_base(g);
        const bool alpha = base == GL_RGBA || base == GL_ALPHA || base == GL_LUMINANCE_ALPHA;
        const GlBlend& bl = g.blend[g.bound_fbo ? rt : 0u];
        auto factor = [alpha](GLenum f) {
            if (!alpha && f == GL_DST_ALPHA) f = GL_ONE;
            else if (!alpha && (f == GL_ONE_MINUS_DST_ALPHA || f == GL_SRC_ALPHA_SATURATE)) f = GL_ZERO;
            return blend_factor(f);
        };
        hdr(w, GpuCmdOp::kPipeSetBlend, 10);
        const bool ints = g.bound_fbo && fmt_is_int(g.dfb.fmts[rt]);
        w[1] = rt, w[2] = bl.en && !logic && !raw && !ints, w[3] = factor(bl.src_rgb), w[4] = factor(bl.dst_rgb);
        w[5] = blend_eq(bl.eq), w[6] = factor(bl.src_a), w[7] = factor(bl.dst_a);
        w[8] = blend_eq(bl.eq_alpha), w[9] = g.color_mask_all ? bl.mask & (alpha ? 0xfu : 0x7u) : 0u;
        emit(rt ? kKeyBlend1 + rt - 1u : key_of(GpuCmdOp::kPipeSetBlend), w, 10);
    }

    if (max_samples(g)) emit_samples(raw);
    hdr(w, GpuCmdOp::kPipeSetBlendColor, 5);
    for (int i = 0; i < 4; ++i) w[1 + i] = fbits(draw_unclamped(g) ? g.blend_color[i] : sat(g.blend_color[i]));
    emit(key_of(GpuCmdOp::kPipeSetBlendColor), w, 5);

    if (!raw) return emit_depth_stencil(false);
    hdr(w, GpuCmdOp::kPipeSetDepthStencil, 17);
    for (uint32_t i = 1; i < 17; ++i) w[i] = 0;
    w[2] = compare(GL_ALWAYS);
    emit(key_of(GpuCmdOp::kPipeSetDepthStencil), w, 17);
}


// Depth/stencil state of draws, or of clears where the depth mask applies without the depth test
void emit_depth_stencil(bool clear) {
    GlContext& g = ctx();
    uint32_t w[17];
    hdr(w, GpuCmdOp::kPipeSetDepthStencil, 17);
    const bool stencil = g.stencil_test && active_zs_24s8(g) && active_has_stencil(g);
    const bool depth = (clear ? g.depth_write : g.depth_test) && active_has_depth(g);
    w[1] = (depth ? abi::kPipeDsDepthTest : 0u) | (depth && g.depth_write ? abi::kPipeDsDepthWrite : 0u) |
           (stencil ? abi::kPipeDsStencil : 0u);
    w[2] = compare(clear ? GL_ALWAYS : g.depth_func);
    uint32_t* s = w + 3;
    s[0] = compare(g.stencil_func), s[1] = stencil_op(g.stencil_sfail), s[2] = stencil_op(g.stencil_zfail);
    s[3] = stencil_op(g.stencil_zpass), s[4] = g.stencil_ref, s[5] = g.stencil_mask, s[6] = g.stencil_writemask;
    s += 7;
    s[0] = compare(g.stencil_back_func), s[1] = stencil_op(g.stencil_back_sfail);
    s[2] = stencil_op(g.stencil_back_zfail), s[3] = stencil_op(g.stencil_back_zpass), s[4] = g.stencil_back_ref;
    s[5] = g.stencil_back_mask, s[6] = g.stencil_back_writemask;
    emit(key_of(GpuCmdOp::kPipeSetDepthStencil), w, 17);
}

// Distance attenuation changes the size of fixed-function points (GL 2.1 section 3.3)
bool point_attenuated(const GlContext& g) {
    return g.point_atten[0] != 1.0f || g.point_atten[1] != 0.0f || g.point_atten[2] != 0.0f;
}

// glShadeModel does not apply to colours the fragment shader declares with an interpolation qualifier
bool colors_qualified() {
    if (!glsl_active()) return false;
    const bool* q = S()->cur->prg.color_qualified;
    return q[0] || q[1];
}

// Window coordinates of the current fragment shader or program count from the top (ARB_fragment_coord_conventions)
bool coord_upper_left() {
    if (glsl_stage_owned(1)) return S()->cur->prg.flags & sl::kPrgUpperLeft;
    const ArbProg* fp = arb_stage(1);
    return fp && fp->prg.ok && fp->prg.origin_upper_left;
}

// Target row the window coordinates count from: a window is the lower part of its buffers, attachments can be higher
// than their framebuffer
uint32_t coord_row(const GlContext& g, bool upper) {
    if (!upper) return no_targets(g) && !draw_up(g) ? g.dfb.height : abi::kPipeNone;
    const uint32_t rows = g.bound_fbo ? g.dfb.rows : g.win_h;
    return draw_up(g) ? rows : active_fb_height(g) - rows;
}

// The pipe counts rows from the first one, which is GL row 0 in bottom-up targets only: what GL calls lower left is
// the pipe's upper left there.
void emit_raster() {
    GlContext& g = ctx();
    const bool upper = coord_upper_left(), up = draw_up(g);
    uint32_t w[13];
    hdr(w, GpuCmdOp::kPipeSetViewport, 7);
    const bool rising = up != g.clip_upper; // clip y and target rows
    w[1] = fbits(g.vp.x), w[2] = fbits((up ? g.vp_gl_y : g.vp.y) + (rising ? 0.0f : g.vp.height));
    w[3] = fbits(g.vp.width), w[4] = fbits(rising ? g.vp.height : -g.vp.height);
    w[5] = fbits(g.vp.min_depth), w[6] = fbits(g.vp.max_depth);
    emit(key_of(GpuCmdOp::kPipeSetViewport), w, 7);

    hdr(w, GpuCmdOp::kPipeSetRaster, 12);
    // Fixed-function hardware attenuates and limits the size itself
    const bool fixed = hw_fixed(g), prog_size = glsl_active() ? g.prog_point_size : S()->points && point_attenuated(g) && !fixed;
    w[1] = (g.front_ccw != rising ? abi::kPipeRsFrontCcw : 0u) | (g.clip_zero ? abi::kPipeRsClipHalfZ : 0u) | (prog_size ? abi::kPipeRsProgPointSize : 0u) |
           (g.sprite_lower_left != up ? abi::kPipeRsPointSpriteLowerLeft : 0u) |
           (g.poly_offset_fill ? abi::kPipeRsOffsetFill : 0u) |
           (g.poly_offset_line ? abi::kPipeRsOffsetLine : 0u) |
           (g.poly_offset_point ? abi::kPipeRsOffsetPoint : 0u) |
           (g.shade_model == GL_FLAT && !colors_qualified() ? abi::kPipeRsFlatShade : 0u) | abi::kPipeRsPointSprite |
           (misc_cap_on<GL_RASTERIZER_DISCARD>() || S()->cap_pass == CapPass::kRecord || S()->cap_pass == CapPass::kProbe ? abi::kPipeRsDiscard : 0u) |
           (misc_cap_on<GL_LINE_STIPPLE>() ? abi::kPipeRsLineStipple : 0u) |
           (misc_cap_on<GL_LINE_SMOOTH>() ? abi::kPipeRsLineSmooth : 0u) |
           (g.multisample_en ? abi::kPipeRsMultisample : 0u) |
           (misc_cap_on<GL_POINT_SMOOTH>() && !misc_cap_on<GL_POINT_SPRITE>() ? abi::kPipeRsPointSmooth : 0u) |
           (misc_cap_on<GL_POLYGON_STIPPLE>() ? abi::kPipeRsPolyStipple : 0u) |
           // Back colours: two-sided lighting for fixed function, GL_VERTEX_PROGRAM_TWO_SIDE for programs
           ((glsl_active() || (arb_active() && arb_stage(0)) ? misc_cap_on<GL_VERTEX_PROGRAM_TWO_SIDE>() : g.lighting_en && g.light_two_side)
                ? abi::kPipeRsTwoSide : 0u) |
           (g.provoking == GL_FIRST_VERTEX_CONVENTION && !S()->quads ? abi::kPipeRsFlatFirst : 0u) |
           (misc_cap_on<GL_DEPTH_CLAMP>() ? abi::kPipeRsDepthClamp : 0u) | (upper != up ? 0u : abi::kPipeRsFragCoordLowerLeft) |
           (fragment_clamp(g) ? abi::kPipeRsClampFragColor : 0u);
    abi::PipeCull cull = abi::PipeCull::kNone;
    if (g.cull_en)
        cull = g.cull_face == GL_FRONT ? abi::PipeCull::kFront
             : g.cull_face == GL_BACK  ? abi::PipeCull::kBack : abi::PipeCull::kFrontAndBack;
    w[2] = static_cast<uint32_t>(cull);
    w[3] = poly_mode(g.poly_mode_front);
    w[4] = poly_mode(g.poly_mode_back);
    w[5] = fbits(g.poly_offset_factor), w[6] = fbits(g.poly_offset_units), w[7] = fbits(g.poly_offset_clamp);
    // Widths clamp to the implementation range (GL 2.1 section 3.4); aliased widths round in the backend
    const float lw_max = g.pipe_caps.max_line_width ? __builtin_bit_cast(float, g.pipe_caps.max_line_width) : g.line_width;
    const float lw = g.line_width < 1.0f ? 1.0f : g.line_width > lw_max ? lw_max : g.line_width;
    // min, then max: GL 2.1 equation 3.1 leaves the result undefined when the minimum is larger
    const float ps = fixed || g.point_size >= g.point_size_min ? g.point_size : g.point_size_min;
    w[8] = fbits(!fixed && ps > g.point_size_max ? g.point_size_max : ps), w[9] = fbits(lw), w[10] = g.clip_plane_mask;
    w[11] = coord_row(g, upper);
    emit(key_of(GpuCmdOp::kPipeSetRaster), w, 12);
    uint32_t sw[35];
    hdr(sw, GpuCmdOp::kPipeSetStipple, 35);
    sw[1] = g.line_stipple_factor, sw[2] = g.line_stipple_pattern;
    // The pattern's rows follow the fragment coordinates
    for (uint32_t i = 0; i < 32; ++i) sw[3 + i] = g.poly_stipple[(upper ? active_fb_height(g) - 1u - i : i) & 31u];
    emit(key_of(GpuCmdOp::kPipeSetStipple), sw, 35);
}

// Components of a colour in the base format (GL 2.1 table 3.23)
uint32_t color_swizzle(GLenum base) {
    using abi::kPipeSwzR, abi::kPipeSwzG, abi::kPipeSwzB, abi::kPipeSwzA, abi::kPipeSwz0, abi::kPipeSwz1;
    auto sw = [](uint32_t r, uint32_t gg, uint32_t b, uint32_t a) { return r | gg << 8 | b << 16 | a << 24; };
    switch (base) {
    case GL_RGB: return sw(kPipeSwzR, kPipeSwzG, kPipeSwzB, kPipeSwz1);
    case GL_LUMINANCE: return sw(kPipeSwzR, kPipeSwzR, kPipeSwzR, kPipeSwz1);
    case GL_LUMINANCE_ALPHA: return sw(kPipeSwzR, kPipeSwzR, kPipeSwzR, kPipeSwzA);
    case GL_INTENSITY: return sw(kPipeSwzR, kPipeSwzR, kPipeSwzR, kPipeSwzR);
    case GL_ALPHA: return sw(kPipeSwz0, kPipeSwz0, kPipeSwz0, kPipeSwzA);
    case GL_RED: return sw(kPipeSwzR, kPipeSwz0, kPipeSwz0, kPipeSwz1);
    case GL_RG: return sw(kPipeSwzR, kPipeSwzG, kPipeSwz0, kPipeSwz1);
    default: return sw(kPipeSwzR, kPipeSwzG, kPipeSwzB, kPipeSwzA);
    }
}

// The same of a texture; rendered images store plain RGBA
uint32_t base_swizzle(const GlTexture& t, bool scalar) {
    using abi::kPipeSwzR, abi::kPipeSwzG, abi::kPipeSwzB, abi::kPipeSwzA, abi::kPipeSwz0, abi::kPipeSwz1;
    auto sw = [](uint32_t r, uint32_t gg, uint32_t b, uint32_t a) { return r | gg << 8 | b << 16 | a << 24; };
    if (hw_fixed(ctx())) return color_swizzle(GL_RGBA); // texels are stored expanded
    if (tex_stencil_view(t)) return sw(kPipeSwzR, kPipeSwz0, kPipeSwz0, kPipeSwz1);
    // Depth textures return depth (or the comparison result) as GL_DEPTH_TEXTURE_MODE selects (section 3.8.14)
    if (depth_base(t.base_fmt)) {
        // GLSL 1.30 shadow lookups return one float, the comparison result for every mode
        if (t.depth_mode == GL_ALPHA && !scalar) return sw(kPipeSwz0, kPipeSwz0, kPipeSwz0, kPipeSwzR);
        if (t.depth_mode == GL_RED) return sw(kPipeSwzR, kPipeSwz0, kPipeSwz0, kPipeSwz1);
        return t.depth_mode == GL_INTENSITY || t.depth_mode == GL_ALPHA ? sw(kPipeSwzR, kPipeSwzR, kPipeSwzR, kPipeSwzR)
                                            : sw(kPipeSwzR, kPipeSwzR, kPipeSwzR, kPipeSwz1);
    }
    return color_swizzle(t.base_fmt);
}

// GL_EXT_texture_swizzle selects among the components of the base format
uint32_t swizzle(const GlTexture& t, bool scalar) {
    const uint32_t b = base_swizzle(t, scalar);
    uint32_t r = 0u;
    for (uint32_t i = 0; i < 4; ++i) {
        const GLenum s = t.swizzle[i];
        r |= (s == GL_ZERO ? uint32_t{abi::kPipeSwz0} : s == GL_ONE ? uint32_t{abi::kPipeSwz1} : b >> (s - GL_RED) * 8u & 0xffu) << i * 8u;
    }
    return r;
}

// Pipe target of a texture object's typed copy
abi::PipeTexTarget pipe_target(GLenum target) {
    return target == GL_TEXTURE_1D ? abi::PipeTexTarget::k1D : target == GL_TEXTURE_3D ? abi::PipeTexTarget::k3D
         : target == GL_TEXTURE_CUBE_MAP ? abi::PipeTexTarget::kCube
         : target == GL_TEXTURE_CUBE_MAP_ARRAY ? abi::PipeTexTarget::kCubeArray
         : target == GL_TEXTURE_1D_ARRAY ? abi::PipeTexTarget::k1DArray
         : target == GL_TEXTURE_2D_ARRAY || target == GL_TEXTURE_2D_MULTISAMPLE_ARRAY ? abi::PipeTexTarget::k2DArray
         : target == GL_TEXTURE_RECTANGLE ? abi::PipeTexTarget::kRect : abi::PipeTexTarget::k2D;
}

// GL texture target a sampler type reads (GL 2.1 section 2.15.4), kTgtCount for targets GL does not offer
uint32_t sampler_tgt(gpu::shader::TexTarget t) {
    using T = gpu::shader::TexTarget;
    switch (t) {
    case T::k1D: case T::kShadow1D: return kTgt1D;
    case T::k2D: case T::kShadow2D: return kTgt2D;
    case T::k3D: return kTgt3D;
    case T::kCube: case T::kShadowCube: return kTgtCube;
    case T::kRect: case T::kShadowRect: return kTgtRect;
    case T::k1DArray: case T::kShadow1DArray: return kTgt1DArray;
    case T::k2DArray: case T::kShadow2DArray: return kTgt2DArray;
    case T::kCubeArray: case T::kShadowCubeArray: return kTgtCubeArray;
    case T::k2DMS: return kTgt2DMS;
    case T::k2DMSArray: return kTgt2DMSArray;
    default: return kTgtCount;
    }
}

uint32_t sampler_tgt(const sl::SamplerUnit& su) { return su.buffer ? uint32_t{kTgtBuffer} : sampler_tgt(su.target); }

GlTexture* sampler_tex(GlContext& g, uint32_t unit, uint32_t k) {
    return k < kTgtCount && unit < kMaxTexUnits ? find_tex(g, g.tex_units[unit].bound[k]) : nullptr;
}

// Texture standing in for an incomplete one, which reads (0, 0, 0, 1) through constant swizzles
uint32_t absent_tex(uint32_t k, bool shadow, gpu::shader::TexRet ret) {
    if (k >= kTgtCount) return abi::kPipeNone;
    using R = gpu::shader::TexRet;
    const uint32_t kind = shadow ? 1u : ret == R::kInt ? 2u : ret == R::kUint ? 3u : 0u;
    uint32_t& h = S()->absent[k][kind];
    if (h) return h;
    abi::DrmReq r{};
    r.flags = abi::kGemFlagTexture, r.x = abi::kTexUseSampled;
    constexpr abi::PipeFmt kFmts[4] = {abi::PipeFmt::kB8G8R8A8Unorm, abi::PipeFmt::kZ24UnormS8Uint, abi::PipeFmt::kR8G8B8A8Sint,
                                       abi::PipeFmt::kR8G8B8A8Uint};
    r.fmt = static_cast<uint32_t>(kFmts[kind]);
    r.width = r.height = r.levels = 1u, r.depth = k == kTgtCube || k == kTgtCubeArray ? kCubeFaces : 1u;
    r.target = static_cast<uint32_t>(pipe_target(tgt_enum(k)));
    if (tgt_ms(k)) r.pitch = sample_count(1u);
    h = gem_create(r);
    return h ? h : abi::kPipeNone;
}

// Object plus unit bias, clamped to GL_MAX_TEXTURE_LOD_BIAS (GL 2.1 equation 3.17)
float sampling_lod_bias(const GlContext& g, uint32_t unit, const GlSampling& sm) {
    const float bias = sm.lod_bias + (unit < kMaxTexUnits ? g.tex_units[unit].lod_bias : 0.0f);
    return bias < -kMaxTexLodBias ? -kMaxTexLodBias : bias > kMaxTexLodBias ? kMaxTexLodBias : bias;
}

// Two active samplers of different types must not refer to one texture image unit (GL 3.3 section 2.11.5)
bool units_clash(ProgObj& p) {
    if (p.clash >= 0) return p.clash;
    const auto& su = p.prg.samplers;
    auto read = [&](const sl::SamplerUnit& u) { // not so elements of a sampler array no lookup selects
        for (uint32_t s = 0; s < sl::kLinkStages; ++s)
            for (const gpu::shader::Sampler& m : p.prg.stage(s).samplers)
                if ((u.stages >> s & 1u) && m.unit == u.unit[s]) return true;
        return false;
    };
    p.clash = 0;
    for (uint32_t i = 1; i < su.size(); ++i)
        for (uint32_t k = 0; k < i; ++k)
            if (p.units[i] == p.units[k] && (su[i].target != su[k].target || su[i].buffer != su[k].buffer || su[i].ret != su[k].ret) && read(su[i]) && read(su[k])) p.clash = 1;
    return p.clash;
}

// Typed texture view and sampler of every sampler index the program uses.
void emit_textures(const ProgObj& p) {
    GlContext& g = ctx();
    for (uint32_t i = 0; i < p.prg.samplers.size(); ++i) {
        const sl::SamplerUnit& su = p.prg.samplers[i];
        const uint32_t unit = p.units[i];
        uint32_t k = sampler_tgt(su);
        if (unit == kPixImageUnit) continue;
        GlTexture* t = sampler_tex(g, unit, k);
        if (k == kTgtBuffer) {
            TexBufferView v;
            const uint32_t h = t && tex_buffer_view(*t, v) ? mirror(t->buffer) : 0u;
            for (uint32_t ls = 0; h && ls < sl::kLinkStages; ++ls) {
                if (!(su.stages & (1u << ls))) continue;
                const uint32_t at = su.unit[ls], s = bind_stage(p, ls);
                uint32_t w[8];
                hdr(w, GpuCmdOp::kPipeSetTexBuffer, 8);
                w[1] = pipe_stage(s), w[2] = at, w[3] = h, w[4] = static_cast<uint32_t>(v.fmt), w[5] = v.offset, w[6] = v.elements, w[7] = v.swizzle;
                emit(kKeyTex + s * kMaxUnits + at, w, 8);
            }
            if (h) continue;
            k = kTgt1D, t = nullptr;
        }
        if (t && !glsl_tex_complete(*t, unit_sampling(g, unit, *t))) t = nullptr;
        const GlSampling* sm = t ? &unit_sampling(g, unit, *t) : nullptr;
        // Level range [base_level, max_level] within the defined chain (GL 2.1 section 3.8.10); texel fetches
        // reach all of them with any filter
        const uint32_t base = t && t->base_level > 0 ? static_cast<uint32_t>(t->base_level) : 0u;
        uint32_t last = base;
        while (t && last + 1u < t->pipe_levels && static_cast<int32_t>(last) < t->max_level &&
               (t->pipe_defined >> (last + 1u) & 1u))
            ++last;
        using T = gpu::shader::TexTarget;
        const bool shadow = su.target == T::kShadow1D || su.target == T::kShadow2D || su.target == T::kShadowCube ||
                            su.target == T::kShadowRect || su.target == T::kShadow1DArray || su.target == T::kShadow2DArray;
        const uint32_t handle = t ? t->pipe_handle : absent_tex(k, shadow, su.ret);
        for (uint32_t ls = 0; ls < sl::kLinkStages; ++ls) {
            if (!(su.stages & (1u << ls))) continue;
            const uint32_t at = su.unit[ls], s = bind_stage(p, ls);
            uint32_t w[20];
            hdr(w, GpuCmdOp::kPipeSetTexture, 8);
            w[1] = pipe_stage(s), w[2] = at, w[3] = handle;
            w[4] = static_cast<uint32_t>(k == kTgt2DMS ? abi::PipeTexTarget::k2DMS : k == kTgt2DMSArray ? abi::PipeTexTarget::k2DMSArray : k < kTgtCount ? pipe_target(tgt_enum(k)) : abi::PipeTexTarget::k2D);
            w[5] = t ? swizzle(*t, su.scalar) : abi::kPipeSwz0 | abi::kPipeSwz0 << 8 | abi::kPipeSwz0 << 16 | abi::kPipeSwz1 << 24;
            const uint32_t first = t ? t->view_level : 0u;
            w[6] = first + base, w[7] = first + last;
            // Stored values of sRGB images without decoding (EXT_texture_sRGB_decode)
            const bool raw = t && sm->srgb_decode == GL_SKIP_DECODE_EXT && raw_fmt(t->pipe_fmt) != t->pipe_fmt;
            const bool stencil = t && tex_stencil_view(*t), view = raw || stencil || (t && t->shared);
            if (view) {
                hdr(w, GpuCmdOp::kPipeSetTexture, 11);
                w[8] = t->view_layer, w[9] = t->shared && t->target != GL_TEXTURE_3D ? tex_layer_count(*t) : 0u;
                w[10] = static_cast<uint32_t>(raw ? raw_fmt(t->pipe_fmt) : stencil ? abi::PipeFmt::kS8Uint : fmt_is_ds(t->pipe_fmt) ? abi::PipeFmt::kNone : t->pipe_fmt);
            }
            emit(kKeyTex + s * kMaxUnits + at, w, view ? 11u : 8u);
            hdr(w, GpuCmdOp::kPipeSetSampler, 18);
            if (!t) {
                const uint32_t edge = wrap(GL_CLAMP_TO_EDGE), nearest = static_cast<uint32_t>(abi::PipeFilter::kNearest);
                const uint32_t def[17] = {pipe_stage(s), at, edge, edge, edge, nearest, nearest,
                                          static_cast<uint32_t>(abi::PipeMipFilter::kNone), 0u, 0u, 0u, 1u,
                                          shadow ? 0u : abi::kPipeNone}; // GL_NEVER
                __builtin_memcpy(w + 1, def, sizeof(def));
                emit(kKeySamp + s * kMaxUnits + at, w, 18);
                continue;
            }
            w[1] = pipe_stage(s), w[2] = at, w[3] = wrap(sm->wrap_s), w[4] = wrap(sm->wrap_t), w[5] = wrap(sm->wrap_r);
            const GLenum mf = sm->min_filter;
            const bool min_lin = mf == GL_LINEAR || mf == GL_LINEAR_MIPMAP_NEAREST || mf == GL_LINEAR_MIPMAP_LINEAR;
            w[6] = static_cast<uint32_t>(min_lin ? abi::PipeFilter::kLinear : abi::PipeFilter::kNearest);
            w[7] = static_cast<uint32_t>(sm->mag_filter == GL_NEAREST ? abi::PipeFilter::kNearest : abi::PipeFilter::kLinear);
            abi::PipeMipFilter mp = abi::PipeMipFilter::kNone;
            if (mf == GL_NEAREST_MIPMAP_NEAREST || mf == GL_LINEAR_MIPMAP_NEAREST) mp = abi::PipeMipFilter::kNearest;
            else if (mf == GL_NEAREST_MIPMAP_LINEAR || mf == GL_LINEAR_MIPMAP_LINEAR) mp = abi::PipeMipFilter::kLinear;
            w[8] = static_cast<uint32_t>(mp);
            w[9] = fbits(sampling_lod_bias(g, unit, *sm));
            w[10] = fbits(sm->min_lod), w[11] = fbits(sm->max_lod), w[12] = static_cast<uint32_t>(sm->max_aniso);
            // GL compare functions share the PipeCompare order starting at GL_NEVER.
            w[13] = sm->compare_mode == GL_COMPARE_R_TO_TEXTURE && !stencil ? sm->compare_func - GL_NEVER : abi::kPipeNone;
            const bool border_float = fmt_is_float(t->pipe_fmt) || fmt_is_snorm(t->pipe_fmt);
            for (int c = 0; c < 4; ++c)
                w[14 + c] = stencil || fmt_is_int(t->pipe_fmt) ? sm->border_int[c] : fbits(border_float ? sm->border[c] : sat(sm->border[c]));
            for (uint32_t c = 0, z = color_swizzle(t->base_fmt); hw_fixed(g) && c < 4; ++c, z >>= 8) {
                const uint32_t i = z & 0xffu; // the border is expanded like the texels
                w[14 + c] = i == abi::kPipeSwz0 ? 0u : fbits(i == abi::kPipeSwz1 ? 1.0f : sat(sm->border[i - abi::kPipeSwzR]));
            }
            // Faces of cube maps filter by themselves without GL_TEXTURE_CUBE_MAP_SEAMLESS
            const bool faces = (k == kTgtCube || k == kTgtCubeArray) && (g.pipe_caps.features & abi::kPipeFeatCubeFaces) && !misc_cap_on<GL_TEXTURE_CUBE_MAP_SEAMLESS>();
            if (faces) hdr(w, GpuCmdOp::kPipeSetSampler, 19), w[18] = abi::kPipeSamplerCubeFaces;
            emit(kKeySamp + s * kMaxUnits + at, w, faces ? 19u : 18u);
        }
    }
}

// Word w of the constants of stage s
void store_word(ProgObj& p, uint32_t s, uint32_t at, uint32_t w) {
    if (at < p.cb[s].size() && p.cb[s][at] != w) p.cb[s][at] = w, ++p.cb_gen[s];
}

// What shaders ask about their samplers: LOD bias and range to apply texel offsets themselves, samples per texel
void update_sampler_words(ProgObj& p) {
    bool used = false;
    for (uint32_t slot : p.prg.sampler_lod) used |= slot != sl::kNoSlot;
    for (uint32_t slot : p.prg.tex_samples) used |= slot != sl::kNoSlot;
    if (!used) return;
    GlContext& g = ctx();
    for (uint32_t i = 0; i < p.prg.samplers.size(); ++i) {
        GlTexture* t = sampler_tex(g, p.units[i], sampler_tgt(p.prg.samplers[i]));
        if (!t || t->target == GL_TEXTURE_BUFFER) continue;
        const GlSampling& sm = unit_sampling(g, p.units[i], *t);
        const float v[3] = {sampling_lod_bias(g, p.units[i], sm), sm.min_lod, sm.max_lod};
        for (uint32_t s = 0; s < sl::kLinkStages; ++s) {
            if (p.prg.tex_samples[s] != sl::kNoSlot && (p.prg.samplers[i].stages >> s & 1u))
                store_word(p, s, p.prg.tex_samples[s] * 4u + p.prg.samplers[i].unit[s], t->samples);
            for (uint32_t c = 0; c < 3 && p.prg.sampler_lod[s] != sl::kNoSlot && (p.prg.samplers[i].stages >> s & 1u); ++c) {
                uint32_t& w = p.cb[s][(p.prg.sampler_lod[s] + p.prg.samplers[i].unit[s]) * 4u + c];
                if (w != fbits(v[c])) w = fbits(v[c]), ++p.cb_gen[s];
            }
        }
    }
}

// Buffer ranges of the uniform blocks; a block without a buffer reads zeros
void emit_block_buffers(const ProgObj& p) {
    const ProgObj& src = p.blk_src ? *p.blk_src : p;
    const GlContext& g = ctx();
    for (uint32_t i = 0; i < src.prg.blocks.size(); ++i) {
        const sl::UniformBlock& b = src.prg.blocks[i];
        const GlUboBinding& u = g.ubo.bind[src.block_bind[i]];
        const size_t room = ubo_range(u);
        // Keep small CPU replacements with the draw. Use the same cache key as
        // a buffer binding so changing either the bytes or the source rebinds it.
        constexpr uint32_t limit = 2048;
        const size_t n = room < b.size ? room : b.size;
        const GlBuffer* gb = n && n <= limit && (g.caps & abi::kDrmCapMailbox) ? find_buf(g, u.buf) : nullptr;
        const Mirror* m = gb ? S()->mirrors.find(u.buf) : nullptr;
        if (m && m->dirty && !m->gpu && gb->ptr && !gb->mapped && gb->usage == GL_DYNAMIC_DRAW) {
            uint32_t data[4 + limit / 4];
            const uint32_t words = 4 + (n + 3) / 4;
            hdr(data, GpuCmdOp::kPipeSetConstants, words);
            data[3] = n;
            data[words - 1] = 0;
            __builtin_memcpy(data + 4, gb->ptr + u.off, n);
            for (uint32_t ls = 0; ls < sl::kLinkStages; ++ls) {
                const uint32_t at = b.cbuf[ls], s = bind_stage(src, ls);
                if (!at) continue;
                data[1] = pipe_stage(s), data[2] = at;
                emit(kKeyUbo + s * gpu::pipe::kMaxCbufs + at, data, words);
            }
            continue;
        }
        const uint32_t h = room ? mirror(u.buf, u.off, room < b.size ? room : b.size) : 0u;
        for (uint32_t ls = 0; ls < sl::kLinkStages; ++ls) {
            const uint32_t at = b.cbuf[ls], s = bind_stage(src, ls);
            if (!at) continue;
            uint32_t w[6];
            hdr(w, GpuCmdOp::kPipeBindConstBuffer, 6);
            w[1] = pipe_stage(s), w[2] = at, w[3] = h ? h : abi::kPipeNone, w[4] = h ? static_cast<uint32_t>(u.off) : 0u;
            w[5] = !h ? 0u : static_cast<uint32_t>(room < b.size ? room : b.size);
            emit(kKeyUbo + s * gpu::pipe::kMaxCbufs + at, w, 6);
        }
    }
}

// Shader storage and atomic counter buffers, images, and the sizes of them shaders ask for
void emit_storage(ProgObj& p) {
    const ProgObj& src = p.blk_src ? *p.blk_src : p;
    const GlStorage& g = ctx().storage;
    GlslState* st = S();
    Vec<uint32_t> bufs, texs;
    auto buffer = [&](const sl::StorageBlock& b, const GlUboBinding& u) {
        const size_t room = ubo_range(u);
        const uint32_t h = room ? mirror(u.buf, u.off, room) : 0u;
        if (h && b.writes && !bufs.push(u.buf)) set_err(GL_OUT_OF_MEMORY);
        for (uint32_t ls = 0; ls < sl::kLinkStages; ++ls) {
            if (!(b.stages >> ls & 1u)) continue;
            const uint32_t s = bind_stage(src, ls), at = b.slot[ls];
            uint32_t w[6];
            hdr(w, GpuCmdOp::kPipeSetStorageBuffer, 6);
            w[1] = pipe_stage(s), w[2] = at, w[3] = h ? h : abi::kPipeNone, w[4] = h ? static_cast<uint32_t>(u.off) : 0u;
            w[5] = h ? static_cast<uint32_t>(room) : 0u;
            emit(kKeySbuf + s * gpu::pipe::kMaxStorageBufs + at, w, 6);
            if (p.prg.sbuf_size[ls] != sl::kNoSlot) store_word(p, ls, p.prg.sbuf_size[ls] * 4u + at, w[5]);
        }
    };
    for (uint32_t i = 0; i < src.prg.storage.size(); ++i) buffer(src.prg.storage[i], g.ssbo[src.storage_bind[i]]);
    for (const sl::StorageBlock& c : src.prg.counters) buffer(c, g.counter[c.binding]);
    for (uint32_t i = 0; i < src.prg.images.size(); ++i) {
        const sl::ImageUnit& im = src.prg.images[i];
        const GlImageUnit& u = g.image[src.image_unit[i]];
        ImageView v;
        bool ok = image_view(u, static_cast<GLenum>(src.prg.uniforms[im.uniform].type), v);
        const bool buf = ok && v.tex->target == GL_TEXTURE_BUFFER;
        if (buf) ok = (v.handle = mirror(v.tex->buffer)) != 0u;
        if (ok && im.writes && !(buf ? bufs.push(v.tex->buffer) : texs.push(u.tex))) set_err(GL_OUT_OF_MEMORY);
        for (uint32_t ls = 0; ls < sl::kLinkStages; ++ls) {
            if (!(im.stages >> ls & 1u)) continue;
            const uint32_t s = bind_stage(src, ls), at = im.unit[ls];
            uint32_t w[8];
            const uint32_t n = buf ? 7u : 8u;
            hdr(w, buf ? GpuCmdOp::kPipeSetStorageTexelBuffer : GpuCmdOp::kPipeSetImage, n);
            w[1] = pipe_stage(s), w[2] = at, w[3] = ok ? v.handle : abi::kPipeNone, w[4] = static_cast<uint32_t>(v.fmt);
            if (buf) w[5] = v.first, w[6] = v.layers;
            else w[5] = v.level, w[6] = v.first, w[7] = v.layers;
            emit(kKeyImage + s * gpu::pipe::kMaxImages + at, w, n);
            for (uint32_t c = 0; c < 4 && p.prg.image_size[ls] != sl::kNoSlot; ++c)
                store_word(p, ls, (p.prg.image_size[ls] + at) * 4u + c, ok || c == 3u ? v.size[c] : 0u);
        }
    }
    st->wr_bufs = static_cast<Vec<uint32_t>&&>(bufs), st->wr_texs = static_cast<Vec<uint32_t>&&>(texs);
}

// Textures of the image units before any of their commands
void refresh_images(const ProgObj& p) {
    const ProgObj& src = p.blk_src ? *p.blk_src : p;
    for (uint8_t i : src.image_unit) {
        const GLuint name = ctx().storage.image[i].tex;
        GlTexture* t = name ? find_tex(ctx(), name) : nullptr;
        if (!t || t->target == GL_TEXTURE_BUFFER) continue;
        (void)glsl_tex_base_ready(*t);
        (void)glsl_tex_to_rgba(*t);
    }
}

// After a draw or dispatch whose shaders may have written memory
void mark_writes() {
    GlslState* st = S();
    for (uint32_t id : st->wr_bufs)
        if (Mirror* m = st->mirrors.find(id)) m->gpu = true, m->gen = ++st->buf_seq;
    for (uint32_t id : st->wr_texs)
        if (GlTexture* t = find_tex(ctx(), id)) ++t->gen;
}

void emit_constants(ProgObj& p) {
    GlslState* st = S();
    update_builtins(p);
    emit_block_buffers(p);
    update_sampler_words(p);
    emit_storage(p);
    for (uint32_t s = 0; s < sl::kLinkStages; ++s) {
        const uint32_t bs = bind_stage(p, s);
        if (p.cb[s].empty() || (st->cb_owner[bs] == &p && st->cb_owner_gen[bs] == p.cb_gen[s])) continue;
        const uint32_t bytes = static_cast<uint32_t>(p.cb[s].size() * 4u);
        if (bytes <= payload_room(bytes)) {
            const uint32_t a[3] = {pipe_stage(bs), 0, bytes};
            push_data(GpuCmdOp::kPipeSetConstants, a, 3, p.cb[s].data(), bytes);
        } else {
            if (p.cb_h_bytes[s] < bytes) {
                gem_close(p.cb_h[s]);
                p.cb_h[s] = gem_buffer(bytes), p.cb_h_bytes[s] = p.cb_h[s] ? bytes : 0u;
            }
            if (!p.cb_h[s]) continue;
            buf_write(p.cb_h[s], 0, p.cb[s].data(), bytes);
            uint32_t w[7];
            hdr(w, GpuCmdOp::kPipeBindConstBuffer, 6);
            w[1] = pipe_stage(bs), w[2] = 0, w[3] = p.cb_h[s], w[4] = 0, w[5] = bytes;
            push_words(w, 6);
        }
        st->cb_owner[bs] = &p, st->cb_owner_gen[bs] = p.cb_gen[s];
    }
}

// Binds every active attribute location rebased so vertex lo is element 0; false if unusable.
bool emit_vertices(const ProgObj& p, uint32_t lo, uint32_t hi, uint32_t extra) {
    GlContext& g = ctx();
    GlslState* st = S();
    const uint32_t nverts = hi - lo + 1u;
    // gl_VertexID counts from the start of the arrays, so programs reading it draw from vertex lo instead
    const uint32_t first = st->first_vertex = p.prg.flags & sl::kPrgVertexId ? lo : 0u;
    struct Bind {
        uint32_t loc, lo, n;
        Src s;
        bool array, direct;
        abi::PipeFmt fmt;
        float cur[4];
        int8_t group = -1; // >= 0: index of group leader for interleaved client-array copy
        uint32_t group_off = 0, group_bytes = 0;
        const uint8_t* group_base = nullptr;
    };
    Bind binds[kMaxAttribs];
    uint32_t nb = 0, stream_bytes = 0;
    bool usable = true;
    each_input(p.prg, [&](const AttrIn& in) {
        if (nb == kMaxAttribs) return;
        Bind& b = binds[nb++];
        b.loc = in.input;
        if (b.loc >= kMaxAttribs) return void(usable = false);
        b.array = attr_source(in, b.s, b.cur);
        if (!b.array) return;
        b.lo = b.s.divisor ? g.base_instance : lo, b.n = b.s.divisor ? (st->instances - 1u) / b.s.divisor + 1u : nverts;
        const uint64_t end = uint64_t{b.s.stride} * (uint64_t{b.lo} + b.n - 1u) + elem_bytes(b.s.size < 1 ? 1 : b.s.size, b.s.type);
        const GlBuffer* vb = b.s.vbo ? find_buf(g, b.s.vbo) : nullptr;
        if (b.s.size < 1 || b.s.words() > 4u || (b.s.vbo && (!vb || b.s.off + end > vb->size))) return void(usable = false);
        // The validated CPU range can use client-array packing, including
        // coalescing interleaved attributes into one copy.
        if (vb && !first && stream_input(b.s.vbo, end)) b.s.vbo = 0;
        b.fmt = direct_fmt(b.s);
        b.direct = b.s.vbo && b.fmt != abi::PipeFmt::kNone && !(b.s.off & 3u) && !(b.s.stride & 3u) && b.s.stride <= kMaxVertexStride;
    });
    if (!usable) return false;
    // Coalesce interleaved client-side vertex arrays into one contiguous copy (better copy throughput and GPU L1 locality).
    if (!first) {
        for (uint32_t i = 0; i < nb; ++i) {
            Bind& bi = binds[i];
            if (!bi.array || bi.direct || bi.s.vbo || bi.fmt == abi::PipeFmt::kNone || bi.s.divisor || bi.group >= 0) continue;
            const uint32_t st_b = bi.s.stride;
            if (!st_b || (st_b & 3u) || st_b > kMaxVertexStride || !bi.n) continue;
            const uintptr_t p0 = reinterpret_cast<uintptr_t>(bi.s.cpu);
            uintptr_t lo_p = p0, hi_p = p0 + elem_bytes(bi.s.size, bi.s.type);
            uint32_t members[kMaxAttribs], nm = 1u, sum_e = elem_bytes(bi.s.size, bi.s.type);
            members[0] = i;
            for (uint32_t j = i + 1u; j < nb; ++j) {
                const Bind& bj = binds[j];
                if (!bj.array || bj.direct || bj.s.vbo || bj.fmt == abi::PipeFmt::kNone || bj.s.divisor || bj.group >= 0) continue;
                if (bj.s.stride != st_b || bj.lo != bi.lo || bj.n != bi.n) continue;
                const uintptr_t pj = reinterpret_cast<uintptr_t>(bj.s.cpu);
                const uint32_t ej = elem_bytes(bj.s.size, bj.s.type);
                const uintptr_t nlo = pj < lo_p ? pj : lo_p;
                const uintptr_t nhi = pj + ej > hi_p ? pj + ej : hi_p;
                if (nhi - nlo <= st_b && ((pj - nlo) & 3u) == 0u && ((lo_p - nlo) & 3u) == 0u) {
                    lo_p = nlo, hi_p = nhi, sum_e += ej;
                    members[nm++] = j;
                }
            }
            if (nm >= 2u && sum_e * 2u >= st_b) {
                const uint32_t span = static_cast<uint32_t>(hi_p - lo_p);
                const uint32_t gbytes = (bi.n - 1u) * st_b + span;
                bi.group_base = reinterpret_cast<const uint8_t*>(lo_p);
                bi.group_bytes = gbytes;
                for (uint32_t k = 0; k < nm; ++k) {
                    binds[members[k]].group = static_cast<int8_t>(i);
                    binds[members[k]].group_off = static_cast<uint32_t>(reinterpret_cast<uintptr_t>(binds[members[k]].s.cpu) - lo_p);
                }
            }
        }
    }
    for (uint32_t i = 0; i < nb; ++i) {
        const Bind& b = binds[i];
        if (!b.array || b.direct) continue;
        if (b.group >= 0) {
            if (static_cast<uint32_t>(b.group) == i) stream_bytes += (b.group_bytes + 15u) & ~15u;
            continue;
        }
        const uint32_t elem = b.fmt != abi::PipeFmt::kNone ? elem_bytes(b.s.size, b.s.type) : b.s.words() * 4u;
        stream_bytes += ((b.n + (b.s.divisor ? 0u : first)) * elem + 15u) & ~15u;
    }
    if ((stream_bytes || extra) && !stream_reserve(stream_bytes + extra)) return false;
    uint32_t w[2 + 4 * kMaxAttribs];
    uint32_t na = 0;
    for (uint32_t i = 0; i < nb; ++i) {
        Bind& b = binds[i];
        uint32_t v[7];
        if (!b.array) {
            hdr(v, GpuCmdOp::kPipeSetAttribValue, 6);
            v[1] = b.loc;
            __builtin_memcpy(v + 2, b.cur, 16);
            emit(kKeyAttr + b.loc, v, 6);
            continue;
        }
        uint32_t handle, off, stride;
        abi::PipeFmt fmt = b.fmt;
        const uint32_t pad = b.s.divisor ? 0u : first;
        if (b.direct) {
            handle = mirror(b.s.vbo, b.s.off + size_t{b.lo} * b.s.stride, size_t{b.n - 1u} * b.s.stride + elem_bytes(b.s.size, b.s.type));
            off = b.s.off + (b.lo - pad) * b.s.stride, stride = b.s.stride;
            if (!handle) return false;
        } else if (b.group >= 0) {
            Bind& leader = binds[static_cast<uint32_t>(b.group)];
            if (static_cast<uint32_t>(b.group) == i) {
                leader.group_bytes = stream_put(leader.group_base + size_t{leader.lo} * leader.s.stride, leader.group_bytes);
            }
            handle = st->stream_h, off = leader.group_bytes + b.group_off, stride = b.s.stride;
        } else if (fmt != abi::PipeFmt::kNone) {
            const uint32_t elem = elem_bytes(b.s.size, b.s.type);
            glsl_buffer_sync(b.s.vbo);
            const uint8_t* src = b.s.cpu + size_t{b.lo} * b.s.stride;
            const uint32_t total = (b.n + pad) * elem;
            if (b.s.stride != elem || pad) {
                auto copy_strided = [&](uint8_t* dst) {
                    if (pad) __builtin_memset(dst, 0, size_t{pad} * elem), dst += size_t{pad} * elem;
                    const uint32_t st_b = b.s.stride;
                    if (elem == 12u) {
                        for (uint32_t vi = 0; vi < b.n; ++vi, src += st_b, dst += 12u) {
                            auto* d32 = reinterpret_cast<uint32_t*>(dst);
                            const auto* s32 = reinterpret_cast<const uint32_t*>(src);
                            d32[0] = s32[0], d32[1] = s32[1], d32[2] = s32[2];
                        }
                    } else if (elem == 8u) {
                        for (uint32_t vi = 0; vi < b.n; ++vi, src += st_b, dst += 8u) {
                            auto* d32 = reinterpret_cast<uint32_t*>(dst);
                            const auto* s32 = reinterpret_cast<const uint32_t*>(src);
                            d32[0] = s32[0], d32[1] = s32[1];
                        }
                    } else if (elem == 4u) {
                        for (uint32_t vi = 0; vi < b.n; ++vi, src += st_b, dst += 4u)
                            *reinterpret_cast<uint32_t*>(dst) = *reinterpret_cast<const uint32_t*>(src);
                    } else if (elem == 16u) {
                        for (uint32_t vi = 0; vi < b.n; ++vi, src += st_b, dst += 16u) {
                            auto* d32 = reinterpret_cast<uint32_t*>(dst);
                            const auto* s32 = reinterpret_cast<const uint32_t*>(src);
                            d32[0] = s32[0], d32[1] = s32[1], d32[2] = s32[2], d32[3] = s32[3];
                        }
                    } else {
                        for (uint32_t vi = 0; vi < b.n; ++vi, src += st_b, dst += elem)
                            __builtin_memcpy(dst, src, elem);
                    }
                };
                uint8_t* direct_dst = nullptr;
                if (stream_alloc_direct(total, off, direct_dst)) {
                    copy_strided(direct_dst);
                } else {
                    if (!st->scratch.resize(total)) return false;
                    copy_strided(st->scratch.data());
                    off = stream_put(st->scratch.data(), total);
                }
            } else {
                off = stream_put(src, total);
            }
            handle = st->stream_h, stride = elem;
        } else {
            const uint32_t n = b.s.words();
            if (!st->scratch.resize(size_t{b.n + pad} * n * 4u)) return false;
            __builtin_memset(st->scratch.data(), 0, size_t{pad} * n * 4u);
            glsl_buffer_sync(b.s.vbo);
            auto* out = reinterpret_cast<float*>(st->scratch.data()) + size_t{pad} * n;
            for (uint32_t vi = 0; vi < b.n; ++vi) read_elem(b.s, b.s.cpu + size_t{b.lo + vi} * b.s.stride, out + vi * n);
            handle = st->stream_h, off = stream_put(st->scratch.data(), (b.n + pad) * n * 4u), stride = n * 4u;
            fmt = b.s.integer || b.s.dbl ? uint_fmt(n) : float_fmt(n);
        }
        hdr(v, GpuCmdOp::kPipeSetVertexBuffer, 6);
        v[1] = b.loc, v[2] = handle, v[3] = off, v[4] = stride, v[5] = b.s.divisor;
        emit(kKeyVb + b.loc, v, 6);
        const uint32_t pa[4] = {b.loc, b.loc, static_cast<uint32_t>(fmt), 0};
        for (int c = 0; c < 4; ++c) w[2 + na * 4 + c] = pa[c];
        ++na;
    }
    hdr(w, GpuCmdOp::kPipeSetVertexAttribs, 2 + na * 4);
    w[1] = na;
    emit(key_of(GpuCmdOp::kPipeSetVertexAttribs), w, 2 + na * 4);
    return true;
}

void refresh_textures(const ProgObj& p) {
    GlContext& g = ctx();
    for (uint32_t i = 0; i < p.prg.samplers.size(); ++i)
        if (GlTexture* t = p.units[i] == kPixImageUnit ? nullptr : sampler_tex(g, p.units[i], sampler_tgt(p.prg.samplers[i]));
            t && t->base_level > 0)
            (void)glsl_tex_base_ready(*t); // may replace the storage of a render target
}

// dFdy is written for top-down targets
uint32_t sample_mask_output(const gpu::shader::Module& m) {
    uint32_t o = 0;
    while (o < m.outputs.size() && m.outputs[o].sem != gpu::shader::Sem::kSampleMask) ++o;
    return o;
}

// gl_SampleMaskIn without multisample rasterization (OpenGL 4.6 section 15.2.2)
void one_sample_input(gpu::shader::Module& m) {
    namespace S = gpu::shader;
    uint32_t i = 0;
    while (i < m.inputs.size() && m.inputs[i].sem != S::Sem::kSampleMask) ++i;
    if (i == m.inputs.size()) return;
    const uint32_t t = m.temp(), one = m.imm_u(1, 1, 1, 1);
    Vec<S::Inst> code = static_cast<Vec<S::Inst>&&>(m.code);
    m.code = Vec<S::Inst>{};
    m.emit(S::Op::kAnd, S::rdst(t), S::isrc(i), S::msrc(one));
    for (S::Inst in : code) {
        for (S::Src& s : in.src)
            if (s.file == S::File::kInput && s.index == i) s.file = S::File::kTemp, s.index = t;
        m.code.push(in);
    }
}

bool reads_ddy(const gpu::shader::Module& m) {
    for (const gpu::shader::Inst& in : m.code)
        if (in.op == gpu::shader::Op::kDdy) return true;
    return false;
}

// Fragment shader of program p for the current state: application programs get the alpha test and all programs
// the point sprite coordinates lowered into variants
uint32_t fs_variant_id(ProgObj& p) {
    const GlContext& g = ctx();
    const uint32_t af = p.user_fs && !(p.prg.int_outputs & 1u) ? ff_alpha_code(g) : 0u;
    const uint32_t coords = S()->points && misc_cap_on<GL_POINT_SPRITE>() ? g.coord_replace : 0u;
    const uint32_t faces = coords ? S()->points : 0u;
    // Fixed-point buffers clamp on their own; the alpha test tells both cases apart
    const uint32_t clamp = fragment_clamp(g) && (af || draw_unclamped(g));
    // With one colour qualified the other one still follows glShadeModel
    const uint32_t flat = g.shade_model == GL_FLAT && colors_qualified();
    if (p.fs_ddy < 0) p.fs_ddy = reads_ddy(p.prg.fs);
    const uint32_t up = p.fs_ddy && draw_up(g);
    if (p.fs_mask < 0) {
        p.fs_mask = sample_mask_output(p.prg.fs) < p.prg.fs.outputs.size();
        for (const gpu::shader::Io& in : p.prg.fs.inputs) p.fs_mask |= in.sem == gpu::shader::Sem::kSampleMask;
    }
    const uint32_t unmask = p.fs_mask && !(draw_samples(g) && g.multisample_en);
    if (!af && !coords && !clamp && !flat && !up && !unmask) return p.fs_id;
    // The reference value takes a component no uniform uses, else a vec4 after the fragment stage's uniforms
    const uint32_t at = p.prg.spare[1] != sl::kNoSlot ? p.prg.spare[1] : static_cast<uint32_t>(p.prg.defaults[1].size());
    if (af) {
        Vec<uint32_t>& cb = p.cb[1];
        if (cb.size() <= at && !cb.resize((at / 4u + 1u) * 4u)) return set_err(GL_OUT_OF_MEMORY), p.fs_id;
        const uint32_t ref = fbits(clamp ? sat(g.alpha_ref) : g.alpha_ref);
        if (cb[at] != ref) cb[at] = ref, ++p.cb_gen[1];
    }
    for (const FsVariant& v : p.fs_variants)
        if (v.af == af && v.coords == coords && v.faces == faces && v.clamp == clamp && v.flat == flat && v.up == up && v.unmask == unmask) return v.id ? v.id : p.fs_id;
    constexpr uint32_t kSame = ~0u;
    uint32_t id = create_edited_shader(p.prg.fs, kSame, [&](gpu::shader::Module& m) {
        const bool sprite = coords && lower_point_coords(m, coords, faces), alpha = af && lower_alpha_test(m, af, at, clamp);
        const bool sat_out = clamp && draw_unclamped(g) && lower_color_clamp(m, p.prg.int_outputs);
        for (gpu::shader::Io& in : m.inputs)
            if (flat && in.sem == gpu::shader::Sem::kColor && in.index < 2 && !p.prg.color_qualified[in.index])
                in.interp = gpu::shader::Interp::kFlat;
        for (gpu::shader::Inst& in : m.code)
            if (up && in.op == gpu::shader::Op::kDdy) in.src[0].neg = !in.src[0].neg;
        if (unmask) {
            namespace SH = gpu::shader;
            const uint32_t o = sample_mask_output(m), all = m.imm_u(~0u, ~0u, ~0u, ~0u);
            if (o < m.outputs.size()) wrap_output(m, o, m.temp(), [&] { m.emit(SH::Op::kMov, SH::odst(o, m.outputs[o].mask), SH::msrc(all)); });
            one_sample_input(m);
        }
        return sprite || alpha || sat_out || flat || up || unmask;
    });
    if (!id) return p.fs_id; // the next draw tries again
    if (id == kSame) id = 0;
    if (!p.fs_variants.push(FsVariant{af, coords, faces, clamp, flat, up, unmask, id})) {
        pipe_shader_destroy(id);
        return set_err(GL_OUT_OF_MEMORY), p.fs_id;
    }
    return id ? id : p.fs_id;
}

void bind_shaders(ProgObj& p) {
    // Probes run the vertex shader alone, with every output
    const bool probe = S()->cap_pass == CapPass::kProbe;
    const uint32_t last = vs_variant_id(p, probe), s = p.prg.last(), n = probe ? 3u : p.te_id ? 6u : p.gs_id ? 4u : 3u;
    auto id = [&](uint32_t k) { return k == s ? last : stage_id(p, k); };
    uint32_t w[8];
    hdr(w, GpuCmdOp::kPipeBindShaders, n);
    w[1] = id(sl::kLinkVertex), w[2] = fs_variant_id(p), w[3] = id(sl::kLinkGeometry), w[4] = p.tc_id, w[5] = id(sl::kLinkEval);
    emit(key_of(GpuCmdOp::kPipeBindShaders), w, n);
    if (n < 6u) return;
    hdr(w, GpuCmdOp::kPipeSetTessellation, 8);
    w[1] = ctx().patch_vertices;
    __builtin_memcpy(w + 2, ctx().patch_levels, sizeof(ctx().patch_levels));
    emit(kKeyTess, w, 8);
}

void emit_program_state(ProgObj& p) {
    GlslState* st = S();
    const bool tex_prog = st->sg_tex_prog == &p, fixed = hw_fixed(ctx());
    if (!tex_prog || !sg_current(st->sg_tex, kSgTex)) refresh_textures(p);
    refresh_images(p);
    if (fixed) fixed_state(UnitBases(p).base, p.pvm);
    else bind_shaders(p);
    sg_emit(st->sg_frag, kSgFrag, true, [] { emit_fragment_ops(); });
    const uint32_t prim = st->points | (st->quads ? 4u : 0u) | (st->cap_pass == CapPass::kRecord || st->cap_pass == CapPass::kProbe ? 8u : 0u) | (coord_upper_left() ? 16u : 0u);
    sg_emit(st->sg_raster, kSgRaster, st->sg_prim == prim, [] { emit_raster(); });
    st->sg_prim = prim;
    if (!fixed) emit_views(p), emit_constants(p);
    for (uint32_t i = 0; ctx().persistent_maps && i < p.prg.samplers.size(); ++i) // emit_textures() may not run
        if (GlTexture* t = sampler_tgt(p.prg.samplers[i]) == kTgtBuffer ? sampler_tex(ctx(), p.units[i], kTgtBuffer) : nullptr) glsl_buffer_refresh(t->buffer);
    sg_emit(st->sg_tex, kSgTex, tex_prog, [&p] { emit_textures(p); });
    st->sg_tex_prog = &p;
}

ProgObj* active_prog() {
    GlslState* st = S();
    if (!st) return nullptr;
    if (glsl_active()) return mix_resolve_program(*st->cur);
    if (arb_active()) return arb_resolve_program();
    if (ff_pipe_active()) return ff_resolve_program();
    return nullptr;
}



void raster_output(const gpu::shader::Io& io, const float v[4], RasterVertex& out) {
    using gpu::shader::Sem;
    if (io.sem == Sem::kPosition) {
        cpy4(out.clip, v);
    } else if (io.sem == Sem::kColor && io.index < 2) {
        cpy4(out.color[io.index], v), out.color_written[io.index] = true;
    } else if (io.sem == Sem::kTexCoord && io.index < kMaxTexCoords) {
        cpy4(out.tex[io.index], v), out.tex_written |= 1u << io.index;
    } else if (io.sem == Sem::kFog) {
        out.fog = v[0], out.fog_written = true;
    } else if (io.sem == Sem::kClipDist) {
        for (uint32_t c = 0; c < 4; ++c)
            if ((ctx().clip_plane_mask >> (io.index * 4u + c) & 1u) && v[c] < 0.0f) out.user_clipped = true;
    } else if (io.sem == Sem::kCullDist) {
        for (uint32_t c = 0; c < 4; ++c)
            if ((io.mask >> c & 1u) && !(v[c] >= 0.0f)) out.user_clipped = true;
    }
}

bool samples_in_vertex(const ProgObj& p) {
    if (!p.prg.vs.sbufs.empty() || !p.prg.vs.images.empty()) return true;
    for (const sl::SamplerUnit& su : p.prg.samplers)
        if (su.stages & 1u) return true;
    return false;
}


bool glsl_raster_vertex(const float pos[4], RasterVertex& out) {
    namespace ip = gpu::shader::interp;
    using gpu::shader::Io;
    using gpu::shader::Sem;
    GlslState* st = S();
    if (!st) return false;
    out.programmable = glsl_stage_owned(0) || arb_stage(0);
    ProgObj* p = glsl_active() || arb_active() ? active_prog() : ff_resolve_program(hw_fixed(ctx()) ? kFfCpu : 0u);
    if (!p || !p->exec || p->prg.vs.code.empty()) return false;
    if (samples_in_vertex(*p) && raster_vertex_gpu(*p, pos, out)) return true;
    if (!p->vs_cpu) {
        ip::Program* made = nullptr;
        if (!usr::Session::run([&] { made = ip::create(raster_vs(p->prg)); })) return set_err(GL_OUT_OF_MEMORY), false;
        if (!(p->vs_cpu = made)) return false;
    }
    ip::Machine m;
    if (!m.bind(p->vs_cpu)) return set_err(GL_OUT_OF_MEMORY), false;
    update_builtins(*p);
    m.set_cbuf(0, reinterpret_cast<const uint8_t*>(p->cb[0].data()), p->cb[0].size() * 4u);
    const ProgObj& blk = p->blk_src ? *p->blk_src : *p;
    for (uint32_t i = 0; i < blk.prg.blocks.size(); ++i) {
        const GlUboBinding& u = ctx().ubo.bind[blk.block_bind[i]];
        const size_t n = ubo_range(u);
        if (!n || !blk.prg.blocks[i].cbuf[0]) continue;
        glsl_buffer_sync(u.buf);
        m.set_cbuf(blk.prg.blocks[i].cbuf[0], find_buf(ctx(), u.buf)->ptr + u.off, n);
    }
    const ip::Info& info = ip::info(p->vs_cpu);
    for (uint32_t i = 0; i < info.inputs; ++i) {
        const Io& io = ip::input(p->vs_cpu, i);
        float v[4] = {0.0f, 0.0f, 0.0f, 1.0f};
        if (io.sem == Sem::kGeneric && io.index == 0) {
            cpy4(v, pos);
        } else if (io.sem == Sem::kGeneric) {
            Src s;
            attr_source(input_at(p->prg, io.index), s, v, false);
        }
        ip::Reg* r = m.in(i);
        for (uint32_t c = 0; c < 4; ++c) r->v[c][0] = bits_at(v + c);
    }
    if ((m.run(1u, false) & 1u) == 0u) {
        out.user_clipped = true;
        return true;
    }
    for (uint32_t o = 0; o < info.outputs; ++o) {
        float v[4];
        for (uint32_t c = 0; c < 4; ++c) v[c] = __builtin_bit_cast(float, m.out(o)->v[c][0]);
        raster_output(ip::output(p->vs_cpu, o), v, out);
    }
    return true;
}


// Edge flags matter for outlines of independent triangles, quads and polygons (GL 2.1 section 3.5.4)
bool edge_flags_used(GLenum mode) {
    const GlContext& g = ctx();
    return (mode == GL_TRIANGLES || mode == GL_QUADS || mode == GL_POLYGON) &&
           (g.poly_mode_front != GL_FILL || g.poly_mode_back != GL_FILL);
}

// Streams n flags (null: all boundary edges) or none if every flag is set; stream space reserved by the caller
void emit_edge_flags(const uint8_t* flags, uint32_t n) {
    GlslState* st = S();
    uint32_t w[4];
    hdr(w, GpuCmdOp::kPipeSetEdgeFlags, 4);
    w[1] = abi::kPipeNone, w[2] = 0, w[3] = 1;
    bool all = true;
    for (uint32_t i = 0; flags && i < n && all; ++i) all = flags[i] != 0;
    if (!all) w[1] = st->stream_h, w[2] = stream_put(flags, n);
    emit(key_of(GpuCmdOp::kPipeSetEdgeFlags), w, 4);
}

uint32_t edge_bytes(uint32_t n) { return (n + 15u) & ~15u; }

// Edge flags of vertices [lo, hi] from GL_EDGE_FLAG_ARRAY or the current flag
bool emit_array_edge_flags(GLenum mode, uint32_t lo, uint32_t hi) {
    GlContext& g = ctx();
    GlslState* st = S();
    const uint32_t n = hi - lo + 1u;
    if (!edge_flags_used(mode) || (!g.va_edge_en && g.edge_flag)) return emit_edge_flags(nullptr, 0), true;
    if (!st->scratch.resize(n)) return false;
    uint8_t* out = st->scratch.data();
    Src s;
    const bool arr = g.va_edge_en && make_src(g.va_edge_ptr, g.va_edge_vbo, 1, GL_UNSIGNED_BYTE, false, g.va_edge_stride, s);
    const GlBuffer* vb = arr && s.vbo ? find_buf(g, s.vbo) : nullptr;
    if (vb) glsl_buffer_sync(s.vbo);
    for (uint32_t i = 0; i < n; ++i) {
        const size_t at = size_t{s.stride} * (lo + i);
        out[i] = !arr ? (g.edge_flag ? 1u : 0u) : (vb && s.off + at >= vb->size) ? 1u : s.cpu[at] != 0;
    }
    emit_edge_flags(out, n);
    return true;
}

// Faces of a primitive drawn as points; a culled face counts like the other one
GLenum gs_mode(gpu::shader::GsPrim p) {
    using P = gpu::shader::GsPrim;
    return p == P::kPoints ? GL_POINTS : p == P::kLines ? GL_LINES : p == P::kLinesAdj ? GL_LINES_ADJACENCY
         : p == P::kTriangles ? GL_TRIANGLES : GL_TRIANGLES_ADJACENCY;
}

uint32_t point_faces(GLenum mode) {
    const GlContext& g = ctx();
    mode = glsl_draw_class(mode);
    if (mode == GL_POINTS) return 3u;
    if (mode != GL_TRIANGLES) return 0u;
    const bool f = g.poly_mode_front == GL_POINT, b = g.poly_mode_back == GL_POINT;
    if (f == b) return f ? 3u : 0u;
    if (g.cull_en && g.cull_face != GL_FRONT_AND_BACK) return (g.cull_face == GL_BACK ? f : b) ? 3u : 0u;
    return f ? 1u : 2u;
}

bool prepare(GLenum mode, uint32_t lo, uint32_t hi, uint32_t extra) {
    glsl_imm_flush();
    if (S()) S()->points = point_faces(mode), S()->quads = mode == GL_QUADS || mode == GL_QUAD_STRIP;
    ProgObj* p = active_prog();
    if (!p) return false;
    emit_program_state(*p);
    const uint32_t eb = edge_flags_used(mode) ? edge_bytes(hi + 1u) : 0u;
    return emit_vertices(*p, lo, hi, extra + eb) && emit_array_edge_flags(mode, lo - S()->first_vertex, hi);
}

// gl_PrimitiveID of the fragment shader counts polygons rather than their triangles
bool numbers_prims() { return glsl_active() && (S()->cur->prg.flags & sl::kPrgPrimitiveId); }

bool native_prim(GLenum mode, abi::PipePrim& prim) {
    switch (mode) {
    case GL_POINTS: prim = abi::PipePrim::kPoints; return true;
    case GL_LINES: prim = abi::PipePrim::kLines; return true;
    case GL_LINE_LOOP: prim = abi::PipePrim::kLineLoop; return true;
    case GL_LINE_STRIP: prim = abi::PipePrim::kLineStrip; return true;
    case GL_TRIANGLES: prim = abi::PipePrim::kTriangles; return true;
    case GL_TRIANGLE_STRIP: prim = abi::PipePrim::kTriangleStrip; return true;
    case GL_TRIANGLE_FAN: prim = abi::PipePrim::kTriangleFan; return true;
    case GL_LINES_ADJACENCY: prim = abi::PipePrim::kLinesAdj; return true;
    case GL_LINE_STRIP_ADJACENCY: prim = abi::PipePrim::kLineStripAdj; return true;
    case GL_TRIANGLES_ADJACENCY: prim = abi::PipePrim::kTrianglesAdj; return true;
    case GL_TRIANGLE_STRIP_ADJACENCY: prim = abi::PipePrim::kTriangleStripAdj; return true;
    case GL_PATCHES: prim = abi::PipePrim::kPatches; return true;
    default: break;
    }
    if (S()->cap_pass == CapPass::kRecord) return prim = abi::PipePrim::kTriangles, false;
    // Outlines in line and point polygon modes need the whole polygon (GL 2.1 section 3.5.4)
    const GlContext& g = ctx();
    if (g.poly_mode_front != GL_FILL || g.poly_mode_back != GL_FILL || numbers_prims()) {
        prim = mode == GL_QUADS ? abi::PipePrim::kQuads : mode == GL_QUAD_STRIP ? abi::PipePrim::kQuadStrip
                                                                                : abi::PipePrim::kPolygon;
        return true;
    }
    prim = abi::PipePrim::kTriangles;
    return false;
}

// Triangle list of quads, quad strips and polygons keeping GL's provoking vertex last.
bool to_triangles(GLenum mode, const uint32_t* in, uint32_t n, Vec<uint32_t>& out) {
    out.clear();
    auto tri = [&](uint32_t a, uint32_t b, uint32_t c) { return out.push(in[a]) && out.push(in[b]) && out.push(in[c]); };
    bool ok = true;
    // The provoking vertex is the last of each triangle of a quad, vertex 0 of a polygon
    const bool first = ctx().provoking == GL_FIRST_VERTEX_CONVENTION;
    if (mode == GL_QUADS) {
        for (uint32_t i = 0; i + 3 < n; i += 4)
            ok &= tri(i, i + 1, i + 3) && tri(i + 1, i + 2, i + 3);
    } else if (mode == GL_QUAD_STRIP) {
        for (uint32_t i = 0; i + 3 < n; i += 2)
            ok &= tri(i, i + 1, i + 3) && tri(i + 2, i, i + 3);
    } else {
        for (uint32_t i = 1; i + 1 < n; ++i) ok &= first ? tri(0, i, i + 1) : tri(i, i + 1, 0);
    }
    return ok;
}

uint32_t prim_count(abi::PipePrim prim, uint32_t n) {
    using P = abi::PipePrim;
    switch (prim) {
    case P::kPoints: return n;
    case P::kLines: return n / 2u;
    case P::kLineLoop: return n < 2u ? 0u : n;
    case P::kLineStrip: return n ? n - 1u : 0u;
    case P::kTriangles: return n / 3u;
    case P::kQuads: return n / 4u * 2u;
    case P::kQuadStrip: return n < 4u ? 0u : (n / 2u - 1u) * 2u;
    case P::kLinesAdj: return n / 4u;
    case P::kLineStripAdj: return n < 4u ? 0u : n - 3u;
    case P::kTrianglesAdj: return n / 6u;
    case P::kTriangleStripAdj: return n < 6u ? 0u : n / 2u - 2u;
    case P::kPatches: return n / ctx().patch_vertices;
    default: return n < 3u ? 0u : n - 2u;
    }
}

void push_stream_out(const sl::Program& prg, const uint32_t* bufs, uint32_t nb, bool append) {
    const uint32_t nd = static_cast<uint32_t>(prg.capture_decls.size());
    Vec<uint32_t> w;
    if (!w.resize(3u + nb * 4u + nd * 3u)) return set_err(GL_OUT_OF_MEMORY);
    hdr(w.data(), GpuCmdOp::kPipeSetStreamOut, static_cast<uint32_t>(w.size()));
    uint32_t at[sl::kMaxCaptureBuffers] = {}, n = 0; // the pipe gets the buffers in use
    for (uint32_t i = 0; i < sl::kMaxCaptureBuffers; ++i)
        if (prg.capture_stride[i]) at[i] = n++;
    w[1] = nb | (append ? abi::kPipeStreamAppend : 0u), w[2] = nd;
    __builtin_memcpy(w.data() + 3, bufs, nb * 16u);
    uint32_t* d = w.data() + 3u + nb * 4u;
    for (const sl::CaptureDecl& c : prg.capture_decls) {
        *d++ = static_cast<uint32_t>(c.sem) | uint32_t{c.index} << 8;
        *d++ = c.first | uint32_t{c.count} << 8 | at[c.buffer] << 16 | uint32_t{c.stream} << 24;
        *d++ = c.offset;
    }
    push_words(w.data(), static_cast<uint32_t>(w.size()));
    const GlXfb& x = ctx().xfb;
    GlslState* st = S();
    for (uint32_t i = 0; i < sl::kMaxCaptureBuffers; ++i)
        if (Mirror* m = prg.capture_stride[i] ? st->mirrors.find(x.bind[i].buf) : nullptr) m->gpu = true, m->gen = ++st->buf_seq;
}

// Draws of prims_unknown(): the device counts the primitives and goes on recording after the last vertex
bool record_begin_counted() {
    GlXfb& x = ctx().xfb;
    const sl::Program& prg = S()->cur->prg;
    const uint32_t used = glsl_capture_buffers();
    const bool append = x.started && x.appends == x.object + 1u;
    // Appends within the ranges of the first draw; after recording for another object in new ones behind what it has
    for (uint32_t s = 0; s < kMaxStreams && x.recording() && !append; ++s) x.range_at[s] = x.started ? xfb_verts(x, x.object, s) : 0u;
    prim_queries(true);
    if (!x.recording()) return false;
    uint32_t full = 0, open = 0; // streams
    for (uint32_t i = 0; i < sl::kMaxCaptureBuffers; ++i) {
        if (!(used >> i & 1u)) continue;
        const uint32_t s = glsl_capture_stream(i);
        const uint64_t done = x.range_at[s];
        (done && (done + 1u) * prg.capture_stride[i] > xfb_room(x.bind[i]) ? full : open) |= 1u << s;
    }
    if (!(open & ~full)) return false;
    uint32_t bufs[abi::kPipeMaxStreamBuffers * 4], nb = 0;
    for (uint32_t i = 0; i < sl::kMaxCaptureBuffers; ++i) {
        if (!(used >> i & 1u)) continue;
        const uint32_t h = mirror(x.bind[i].buf, x.bind[i].off, xfb_room(x.bind[i]));
        if (!h) return set_err(GL_OUT_OF_MEMORY), false;
        const uint32_t s = glsl_capture_stream(i), room = static_cast<uint32_t>(xfb_room(x.bind[i]));
        const uint32_t skip = full >> s & 1u ? room : static_cast<uint32_t>(x.range_at[s] * prg.capture_stride[i]); // no room for a full stream
        const uint32_t b[4] = {h, static_cast<uint32_t>(x.bind[i].off) + (skip & ~3u), (room & ~3u) - (skip & ~3u), prg.capture_stride[i]};
        __builtin_memcpy(bufs + nb++ * 4u, b, sizeof(b));
    }
    push_stream_out(prg, bufs, nb, append);
    x.started = true, x.appends = x.object + 1u;
    return true;
}

// Counts the primitives of the next draw and sends the buffer ranges transform feedback records them to. True when record_end() has to follow the draw.
bool record_begin(abi::PipePrim prim, uint32_t n) {
    GlContext& g = ctx();
    GlslState* st = S();
    GlXfb& x = g.xfb;
    if (st->cap_pass == CapPass::kDraw || st->cap_pass == CapPass::kProbe) return false;
    if (prims_unknown()) return record_begin_counted();
    const uint64_t np = uint64_t{st->prims ? st->prims : prim_count(prim, n)} * st->instances;
    x.generated += np;
    if (!x.recording() || !np) return false;
    const sl::Program& prg = st->cur->prg;
    const uint32_t vpp = x.mode == GL_POINTS ? 1u : x.mode == GL_LINES ? 2u : 3u, used = glsl_capture_buffers();
    uint64_t room = ~uint64_t{0}; // vertices every buffer holds
    for (uint32_t i = 0; i < sl::kMaxCaptureBuffers; ++i) {
        if (!(used >> i & 1u)) continue;
        const uint64_t v = xfb_room(x.bind[i]) / prg.capture_stride[i];
        room = v < room ? v : room;
    }
    uint64_t wr = room > x.verts ? (room - x.verts) / vpp : 0u;
    wr = wr < np ? wr : np, x.lost += np - wr;
    if (!wr) return false;
    uint32_t bufs[abi::kPipeMaxStreamBuffers * 4], *d = bufs;
    for (uint32_t i = 0; i < sl::kMaxCaptureBuffers; ++i) {
        if (!(used >> i & 1u)) continue;
        const uint32_t stride = prg.capture_stride[i], h = mirror(x.bind[i].buf, x.bind[i].off, xfb_room(x.bind[i]));
        if (!h) return set_err(GL_OUT_OF_MEMORY), false;
        *d++ = h, *d++ = static_cast<uint32_t>(x.bind[i].off + x.verts * stride);
        *d++ = static_cast<uint32_t>(wr * vpp * stride), *d++ = stride;
    }
    push_stream_out(prg, bufs, static_cast<uint32_t>(d - bufs) / 4u, false);
    x.verts += wr * vpp, x.written += wr, x.appends = 0u;
    return true;
}

void record_end(bool recorded) {
    if (prims_unknown() && S()->cap_pass != CapPass::kProbe) prim_queries(false);
    if (!recorded) return;
    uint32_t w[3];
    hdr(w, GpuCmdOp::kPipeSetStreamOut, 3);
    w[1] = w[2] = 0;
    push_words(w, 3);
}

// Recorded quads and polygons that are outlined, drawn as points or numbered
bool record_split(GLenum mode) {
    const GlContext& g = ctx();
    return g.xfb.recording() && mode >= GL_QUADS && mode <= GL_POLYGON && S()->cap_pass == CapPass::kBoth &&
           (g.poly_mode_front != GL_FILL || g.poly_mode_back != GL_FILL || numbers_prims());
}

void draw_vertices(abi::PipePrim prim, uint32_t first, uint32_t n) {
    if (!prim_count(prim, n)) return;
    const bool rec = record_begin(prim, n);
    uint32_t w[6];
    hdr(w, GpuCmdOp::kPipeDraw, 6);
    w[1] = static_cast<uint32_t>(prim), w[2] = first, w[3] = n, w[4] = S()->instances, w[5] = 0;
    push_draw(w, 6);
    mark_writes();
    record_end(rec);
}

// Indexed draw of count indices with values in [lo, hi], so the driver knows which vertices are read.
void draw_indexed(abi::PipePrim prim, uint32_t count, int32_t base_vertex, uint32_t lo, uint32_t hi) {
    if (!S()->prims && !prim_count(prim, count)) return;
    const bool rec = record_begin(prim, count);
    uint32_t w[9];
    hdr(w, GpuCmdOp::kPipeDrawIndexed, 9);
    w[1] = static_cast<uint32_t>(prim), w[2] = 0, w[3] = count, w[4] = static_cast<uint32_t>(base_vertex) + S()->first_vertex;
    w[5] = S()->instances, w[6] = 0, w[7] = lo, w[8] = hi;
    push_draw(w, 9);
    mark_writes();
    record_end(rec);
}

void draw_indexed_stream(abi::PipePrim prim, const void* idx, uint32_t count, uint32_t bytes, int32_t base_vertex,
                         uint32_t lo, uint32_t hi, RestartCut cut) {
    GlslState* st = S();
    const uint32_t off = stream_put(idx, count * bytes); // reserved by the caller
    uint32_t w[6];
    hdr(w, GpuCmdOp::kPipeSetIndexBuffer, 6);
    w[1] = st->stream_h, w[2] = off, w[3] = bytes, w[4] = cut.on, w[5] = cut.on ? cut.index : 0u;
    emit(key_of(GpuCmdOp::kPipeSetIndexBuffer), w, 6);
    draw_indexed(prim, count, base_vertex, lo, hi);
}

// Triangle indices of a non-native primitive over in[0..n) (sequence 0..n-1 when in is null) in st->idx.
// Appends the independent primitives of n vertices to out, in the vertex order of transform feedback (GL 3.0 section 2.15)
bool append_list(GLenum mode, const uint32_t* in, uint32_t n, Vec<uint32_t>& out, abi::PipePrim& prim) {
    const bool first = ctx().provoking == GL_FIRST_VERTEX_CONVENTION;
    bool ok = true;
    auto put = [&](uint32_t i) { ok = ok && out.push(in[i]); };
    switch (mode) {
    case GL_POINTS:
        prim = abi::PipePrim::kPoints;
        for (uint32_t i = 0; i < n; ++i) put(i);
        return ok;
    case GL_LINES:
    case GL_LINE_STRIP:
    case GL_LINE_LOOP:
        prim = abi::PipePrim::kLines;
        for (uint32_t i = 0; i + 1 < n; i += mode == GL_LINES ? 2 : 1) put(i), put(i + 1);
        if (mode == GL_LINE_LOOP && n > 1) put(n - 1), put(0);
        return ok;
    case GL_PATCHES: // without the vertices of an incomplete one
        prim = abi::PipePrim::kPatches;
        for (uint32_t i = 0; i < n - n % ctx().patch_vertices; ++i) put(i);
        return ok;
    case GL_LINES_ADJACENCY:
    case GL_LINE_STRIP_ADJACENCY:
        prim = abi::PipePrim::kLines;
        for (uint32_t i = 0; i + 3 < n; i += mode == GL_LINES_ADJACENCY ? 4 : 1) put(i + 1), put(i + 2);
        return ok;
    case GL_TRIANGLES_ADJACENCY:
        prim = abi::PipePrim::kTriangles;
        for (uint32_t i = 0; i + 5 < n; i += 6) put(i), put(i + 2), put(i + 4);
        return ok;
    case GL_TRIANGLE_STRIP_ADJACENCY: // the strip of the even vertices
        prim = abi::PipePrim::kTriangles;
        for (uint32_t i = 0; i + 5 < n; i += 2) {
            const uint32_t odd = i & 2u;
            if (first) put(i), put(i + (odd ? 4u : 2u)), put(i + (odd ? 2u : 4u));
            else put(i + (odd ? 2u : 0u)), put(i + (odd ? 0u : 2u)), put(i + 4);
        }
        return ok;
    default: prim = abi::PipePrim::kTriangles; break;
    }
    if (mode == GL_TRIANGLES) {
        for (uint32_t i = 0; i < n / 3 * 3; ++i) put(i);
    } else if (mode == GL_TRIANGLE_STRIP) {
        for (uint32_t i = 0; i + 2 < n; ++i) {
            const bool odd = i & 1;
            if (first) put(i), put(i + 1 + odd), put(i + 2 - odd);
            else put(i + odd), put(i + 1 - odd), put(i + 2);
        }
    } else if (mode == GL_TRIANGLE_FAN) {
        for (uint32_t i = 1; i + 1 < n; ++i) {
            if (first) put(i), put(i + 1), put(0);
            else put(0), put(i), put(i + 1);
        }
    } else {
        Vec<uint32_t> t;
        return to_triangles(mode, in, n, t) && out.append(t.data(), t.size());
    }
    return ok;
}

bool build_tris(GLenum mode, const uint32_t* in, uint32_t n) {
    GlslState* st = S();
    Vec<uint32_t> seq;
    if (!in) {
        if (!seq.resize(n)) return false;
        for (uint32_t i = 0; i < n; ++i) seq[i] = i;
        in = seq.data();
    }
    return to_triangles(mode, in, n, st->idx);
}

uint32_t idx_bytes() { return static_cast<uint32_t>(S()->idx.size() * 4u) + 16u; }

// Draws vertices [0, n) of the bound (rebased) arrays; non-native modes use st->idx from build_tris.
void draw_range(GLenum mode, uint32_t n) {
    GlslState* st = S();
    abi::PipePrim prim;
    if (native_prim(mode, prim)) {
        draw_vertices(prim, st->first_vertex, n);
    } else if (!st->idx.empty()) {
        draw_indexed_stream(abi::PipePrim::kTriangles, st->idx.data(), static_cast<uint32_t>(st->idx.size()), 4, 0, 0,
                            n - 1u);
    }
}

AttrIn imm_input(uint32_t loc) {
    const GlslState* st = S();
    const ProgObj* p = (st && glsl_active()) ? st->cur : (st ? st->ff_cur : nullptr);
    if (st && glsl_active() && st->ff_cur && st->ff_cur->mix_src == st->cur) p = st->ff_cur;
    return p ? input_at(p->prg, loc) : AttrIn{loc, loc, false, false};
}

// Pipe shaders of a built program; destroys p on failure, which is one of memory
ProgObj* finish_program(ProgObj* p) {
    p->vs_id = create_vertex_shader(p->prg.vs, true);
    p->fs_id = create_pipe_shader(p->prg.fs);
    if (!p->vs_id || !p->fs_id) {
        release_link(*p);
        gpu::destroy(p);
        return set_err(GL_OUT_OF_MEMORY), nullptr;
    }
    p->linked = p->exec = true;
    ++p->cb_gen[0], ++p->cb_gen[1];
    return p;
}

ProgObj* pix_program(uint32_t k) {
    GlslState* st = S();
    if (st->pix[k]) return st->pix[k];
    return st->pix[k] = make_program([&](ProgObj& p) { // after a failure the next use tries again
        sl::Shader vs, fs;
        const sl::AttribBinding binds[2] = {{"pos", 0}, {"tc", 1}};
        sl::compile(gpu::shader::Stage::kVertex, kPixVs, cstr_len(kPixVs), st->opt, vs);
        sl::compile(gpu::shader::Stage::kFragment, kPixFs[k], cstr_len(kPixFs[k]), st->opt, fs);
        if (!built(vs) || !built(fs)) return false;
        sl::link(vs, fs, binds, 2, p.prg);
        if (!built(p.prg)) return false;
        for (uint32_t s = 0; s < 2; ++s) p.cb[s].append(p.prg.defaults[s].data(), p.prg.defaults[s].size());
        return p.units.resize(p.prg.samplers.size());
    });
}

void pix_uniform(ProgObj& p, const char* name, const float* v, uint32_t n) {
    for (const sl::Uniform& u : p.prg.uniforms) {
        const char* un = p.prg.str(u.name);
        size_t i = 0;
        while (un[i] && un[i] == name[i]) ++i;
        if (un[i] || name[i]) continue;
        for (uint32_t c = 0; c < n; ++c) store_uniform(p, u, c, fbits(v[c]));
        return;
    }
}

uint32_t pix_image_slot(const ProgObj& p) {
    for (uint32_t i = 0; i < p.units.size(); ++i)
        if (p.units[i] == kPixImageUnit) return i;
    return 0;
}

// Draws [x0, x1) x [y0, y1) in GL window coordinates at depth z with the bound image texture.
void pix_rect(ProgObj& p, uint32_t tex, float x0, float y0, float x1, float y1, float z) {
    GlContext& g = ctx();
    GlslState* st = S();
    const float fw = static_cast<float>(active_fb_width(g)), fh = static_cast<float>(active_fb_height(g));
    uint32_t w[24];
    hdr(w, GpuCmdOp::kPipeBindShaders, 3);
    w[1] = p.vs_id, w[2] = fs_variant_id(p);
    emit(key_of(GpuCmdOp::kPipeBindShaders), w, 3);
    hdr(w, GpuCmdOp::kPipeSetViewport, 7);
    const bool up = draw_up(g);
    w[1] = fbits(0.0f), w[2] = fbits(up ? 0.0f : fh), w[3] = fbits(fw), w[4] = fbits(up ? fh : -fh), w[5] = fbits(0.0f), w[6] = fbits(1.0f);
    emit(key_of(GpuCmdOp::kPipeSetViewport), w, 7);
    hdr(w, GpuCmdOp::kPipeSetRaster, 12);
    w[1] = coord_upper_left() != up ? 0u : abi::kPipeRsFragCoordLowerLeft, w[2] = static_cast<uint32_t>(abi::PipeCull::kNone);
    w[3] = w[4] = static_cast<uint32_t>(abi::PipePolyMode::kFill);
    w[5] = w[6] = w[7] = fbits(0.0f), w[8] = w[9] = fbits(1.0f), w[10] = 0;
    w[11] = coord_row(ctx(), coord_upper_left());
    emit(key_of(GpuCmdOp::kPipeSetRaster), w, 12);
    emit_constants(p);
    // Fixed-function pixel programs sample the image next to the enabled texture units
    const uint32_t slot = pix_image_slot(p);
    if (p.units.size() > 1u) emit_textures(p);
    hdr(w, GpuCmdOp::kPipeSetTexture, 8);
    w[1] = 1, w[2] = slot, w[3] = tex, w[4] = static_cast<uint32_t>(abi::PipeTexTarget::k2D);
    w[5] = abi::kPipeSwzR | abi::kPipeSwzG << 8 | abi::kPipeSwzB << 16 | static_cast<uint32_t>(abi::kPipeSwzA) << 24;
    w[6] = w[7] = 0;
    emit(kKeyTex + kMaxUnits + slot, w, 8);
    hdr(w, GpuCmdOp::kPipeSetSampler, 18);
    w[1] = 1, w[2] = slot;
    w[3] = w[4] = w[5] = static_cast<uint32_t>(abi::PipeWrap::kClampToEdge);
    w[6] = w[7] = static_cast<uint32_t>(abi::PipeFilter::kNearest);
    w[8] = static_cast<uint32_t>(abi::PipeMipFilter::kNone);
    w[9] = w[10] = fbits(0.0f), w[11] = fbits(1000.0f), w[12] = 1, w[13] = abi::kPipeNone;
    for (int c = 0; c < 4; ++c) w[14 + c] = 0;
    emit(kKeySamp + kMaxUnits + slot, w, 18);
    const float cx0 = 2.0f * x0 / fw - 1.0f, cx1 = 2.0f * x1 / fw - 1.0f;
    const float cy0 = 2.0f * y0 / fh - 1.0f, cy1 = 2.0f * y1 / fh - 1.0f, cz = 2.0f * z - 1.0f;
    const float v[24] = {cx0, cy0, cz, 1.0f, 0.0f, 0.0f, cx1, cy0, cz, 1.0f, 1.0f, 0.0f,
                         cx0, cy1, cz, 1.0f, 0.0f, 1.0f, cx1, cy1, cz, 1.0f, 1.0f, 1.0f};
    if (!stream_reserve(sizeof(v))) return;
    const uint32_t off = stream_put(v, sizeof(v));
    uint32_t na = 0, a[2 + 8];
    for (const sl::Attribute& at : p.prg.attribs) {
        const char* an = p.prg.str(at.name);
        const bool pos = an[0] == 'p';
        uint32_t vb[6];
        hdr(vb, GpuCmdOp::kPipeSetVertexBuffer, 6);
        vb[1] = at.location, vb[2] = st->stream_h, vb[3] = off + (pos ? 0u : 16u), vb[4] = 24, vb[5] = 0;
        emit(kKeyVb + at.location, vb, 6);
        const uint32_t fmt = static_cast<uint32_t>(pos ? abi::PipeFmt::kR32G32B32A32Float : abi::PipeFmt::kR32G32Float);
        a[2 + na * 4] = at.location, a[3 + na * 4] = at.location, a[4 + na * 4] = fmt, a[5 + na * 4] = 0;
        if (++na == 2) break;
    }
    hdr(a, GpuCmdOp::kPipeSetVertexAttribs, 2 + na * 4);
    a[1] = na;
    emit(key_of(GpuCmdOp::kPipeSetVertexAttribs), a, 2 + na * 4);
    hdr(w, GpuCmdOp::kPipeDraw, 6);
    w[1] = static_cast<uint32_t>(abi::PipePrim::kTriangleStrip), w[2] = 0, w[3] = 4, w[4] = 1, w[5] = 0;
    push_words(w, 6);
}

void pix_no_color() {
    uint32_t w[10];
    hdr(w, GpuCmdOp::kPipeSetBlend, 10);
    w[1] = 0, w[2] = 0, w[3] = w[4] = w[6] = w[7] = static_cast<uint32_t>(abi::PipeBlendFactor::kOne);
    w[5] = w[8] = static_cast<uint32_t>(abi::PipeBlendEq::kAdd), w[9] = 0;
    emit(key_of(GpuCmdOp::kPipeSetBlend), w, 10);
}


// Depth values of GL_DEPTH_STENCIL images: written as they are, only the depth mask applies
void pix_depth_state() {
    pix_no_color();
    uint32_t w[17] = {};
    hdr(w, GpuCmdOp::kPipeSetDepthStencil, 17);
    w[1] = abi::kPipeDsDepthTest | (ctx().depth_write ? abi::kPipeDsDepthWrite : 0u);
    w[2] = static_cast<uint32_t>(abi::PipeCompare::kAlways);
    emit(key_of(GpuCmdOp::kPipeSetDepthStencil), w, 17);
}

// Stencil index writes (section 4.3.1): tests are bypassed, the writemask applies; one pass clears the
// rectangle, then one pass per bit sets it where the index has that bit.
void pix_stencil_state(uint32_t ref, uint32_t writemask) {
    GlContext& g = ctx();
    uint32_t w[17];
    pix_no_color();
    hdr(w, GpuCmdOp::kPipeSetDepthStencil, 17);
    w[1] = abi::kPipeDsStencil, w[2] = static_cast<uint32_t>(abi::PipeCompare::kAlways);
    for (int f = 0; f < 2; ++f) {
        uint32_t* s = w + 3 + f * 7;
        s[0] = static_cast<uint32_t>(abi::PipeCompare::kAlways);
        s[1] = s[2] = s[3] = static_cast<uint32_t>(abi::PipeStencilOp::kReplace);
        s[4] = ref, s[5] = 0xff, s[6] = writemask & g.stencil_writemask;
    }
    emit(key_of(GpuCmdOp::kPipeSetDepthStencil), w, 17);
}

// --- Internal interface (gl_int.h) ---------------------------------------------------------------

uint32_t glsl_fmt_caps(abi::PipeFmt f, uint32_t implied) {
    const GlslState* st = ctx().glsl;
    const uint32_t i = static_cast<uint32_t>(f);
    return st && i < st->fmt_caps.size() ? st->fmt_caps[i] : implied;
}

bool fmt_can(abi::PipeFmt f, uint32_t caps) {
    const bool draws = !gpu::pipe::fmt_info(f).compressed && f != abi::PipeFmt::kR9G9B9E5Float;
    if (fmt_is_int(f) && (caps & (abi::kFmtCapBlend | abi::kFmtCapFilter))) return false; // by the rules of GL
    const uint32_t implied = abi::kFmtCapFilter | (draws ? abi::kFmtCapRender | abi::kFmtCapMultisample : 0u) |
                             (draws && !fmt_is_ds(f) ? uint32_t{abi::kFmtCapBlend} : 0u);
    return (glsl_fmt_caps(f, implied) & caps) == caps;
}

bool glsl_init() {
    GlContext& g = ctx();
    if (g.glsl) return true;
    flush_cs();
    constexpr uint32_t kCapsOff = 128u;
    abi::DrmReq r{};
    r.op = static_cast<uint32_t>(abi::DrmOp::kPipeCaps);
    r.cs_shm_id = static_cast<uint32_t>(g.shm_id);
    r.cs_shm_off = kCapsOff;
    r.flags = abi::kPipeCapsFixed;
    abi::DrmResp resp{};
    if (!drm_call(r, &resp)) return false;
    abi::PipeCaps caps{};
    auto* cw = reinterpret_cast<uint32_t*>(&caps);
    for (size_t i = 0; i < sizeof(caps) / 4u; ++i)
        cw[i] = abi::rd_le32(reinterpret_cast<const uint8_t*>(g.shm_buf) + kCapsOff + i * 4u);
    if (caps.size < sizeof(caps) || caps.level < static_cast<uint32_t>(abi::PipeLevel::kFixed)) return false;
    GlslState* st = gpu::make<GlslState>();
    if (!st) return false;
    g.pipe_caps = caps;
    r = {};
    r.op = static_cast<uint32_t>(abi::DrmOp::kFormatCaps);
    r.cs_shm_id = static_cast<uint32_t>(g.shm_id);
    r.cs_shm_off = kCapsOff;
    r.cs_bytes = static_cast<uint32_t>(g.shm_bytes - kCapsOff);
    if (drm_call(r, &resp) && resp.size >= 4u) {
        const auto* fc = reinterpret_cast<const uint8_t*>(g.shm_buf) + kCapsOff;
        const uint32_t n = abi::rd_le32(fc), k = (resp.size - 4u) / 4u < n ? (resp.size - 4u) / 4u : n;
        if (st->fmt_caps.resize(k))
            for (uint32_t i = 0; i < k; ++i) st->fmt_caps[i] = abi::rd_le32(fc + 4u + i * 4u);
    }
    auto lim = [](uint32_t cap, uint32_t max) { return cap && cap < max ? cap : max; };
    sl::Options& o = st->opt;
    o.max_uniform_vec4s = lim(caps.max_cbuf_vec4s, 4096) - 1u; // one is kept for the alpha test reference
    if (caps.features & abi::kPipeFeatInteger) o.max_uniform_vec4s -= kMaxClipPlanes; // see vs_variant_id
    o.max_lights = 8, o.max_clip_planes = kMaxClipPlanes, o.max_texture_units = kMaxFfUnits, o.max_texture_coords = kMaxTexCoords;
    o.max_vertex_attribs = lim(caps.max_attribs, kMaxAttribs);
    o.max_varying_vec4s = lim(caps.max_varyings, sl::kMaxVaryingVec4s);
    o.max_texture_image_units = lim(caps.max_fs_units, kMaxStageTexUnits);
    o.max_vertex_texture_units = caps.features & abi::kPipeFeatVsTexture ? lim(caps.max_vs_units, kMaxStageTexUnits) : 0u;
    // Every combined unit is a context texture unit (glActiveTexture, sampler uniforms)
    o.max_combined_texture_units = lim(o.max_texture_image_units + o.max_vertex_texture_units, kMaxTexUnits);
    if (caps.features & abi::kPipeFeatInteger) o.max_version = 130, o.texture_lod = true;
    o.compat = !g.core;
    o.instancing = caps.features & abi::kPipeFeatInstancing;
    o.tex_offsets = caps.features & abi::kPipeFeatTexOffset;
    g.glsl = st;
    o.texture_gather = gather_ok();
    if (tex_buffer_ok()) o.max_version = 140;
    if (o.max_version == 140 && (caps.features & abi::kPipeFeatGeometry)) {
        o.max_version = 150;
        o.max_geometry_vertices = caps.max_gs_vertices, o.max_geometry_components = caps.max_gs_vec4s * 4u;
        o.max_geometry_texture_units = o.max_vertex_texture_units;
        o.max_combined_texture_units = lim(o.max_combined_texture_units + o.max_geometry_texture_units, kMaxTexUnits);
    }
    // With the extensions OpenGL 3.3 adds to 3.2
    if (o.max_version == 150 && max_dual_source(g) && rgb10_a2ui_ok() && caps.timer_bits) o.max_version = 330;
    if (o.max_version == 330 && etc2_ok()) o.max_es = 300; // ETC2 is the other part of GL_ARB_ES3_compatibility
    o.texture_array = max_tex_layers() != 0u, o.cube_array = cube_array_ok();
    o.texture_ms = tex_ms_ok();
    o.sample_shading = sample_shading_ok();
    o.max_cull_distances = cull_distance_ok() ? kMaxClipPlanes : 0u;
    o.max_viewports = viewports_ok() ? kMaxViewports : 0u, o.vertex_layer = vertex_layer_ok();
    o.max_draw_buffers = max_draw_buffers(g), o.max_dual_source_draw_buffers = max_dual_source(g);
    o.max_uniform_bindings = kMaxUboBindings, o.separate = true;
    o.draw_parameters = (caps.features & abi::kPipeFeatInstancing) && tex_buffer_ok();
    o.max_xfb_buffers = xfb_ok() ? sl::kMaxCaptureBuffers : 0u, o.max_xfb_components = max_cap_comps();
    o.max_geometry_invocations = gpu::shader::kMaxGsInvocations, o.max_vertex_streams = gpu::shader::kMaxVertexStreams;
    // Its gathers, interpolation functions and gl_SampleMaskIn come with these
    o.gpu_shader5 = o.max_version >= 150 && caps.max_vertex_streams >= o.max_vertex_streams && caps.max_gather_comps >= 4u && o.sample_shading && xfb_ok();
    o.max_samples = max_samples(g);
    tess_limits(o), storage_limits(o);
    o.group_vote = caps.features2 & abi::kPipeFeat2GroupVote;
    o.fp64 = o.max_version >= 150 && (caps.features2 & abi::kPipeFeat2Doubles);
    o.vertex_attrib_64bit = o.fp64, o.double_fma = caps.features2 & abi::kPipeFeat2DoubleFma;
    o.shader_precision = caps.features2 & abi::kPipeFeat2ShaderPrecision; // as has(kPrecision) advertises it in gl_ext.cc
    o.es_derivatives = false; // GL_OES_standard_derivatives is no extension of the desktop context
    o.derivative_control = o.max_version >= 130 && (caps.features2 & abi::kPipeFeat2FineDerivatives);
    o.uniform_blocks = true, o.max_block_size = lim(caps.max_cbuf_vec4s, 4096) * 16u;
    auto grp = [st](uint32_t key, uint32_t n, uint32_t bit) {
        for (uint32_t i = 0; i < n; ++i) st->key_grp[key + i] = static_cast<uint8_t>(1u + sg_index(bit));
    };
    constexpr GpuCmdOp kRaster[] = {GpuCmdOp::kPipeSetViewport, GpuCmdOp::kPipeSetRaster, GpuCmdOp::kPipeSetStipple};
    constexpr GpuCmdOp kFrag[] = {GpuCmdOp::kPipeSetTargets, GpuCmdOp::kPipeSetScissor, GpuCmdOp::kPipeSetLogicOp,
                                  GpuCmdOp::kPipeSetBlend, GpuCmdOp::kPipeSetBlendColor, GpuCmdOp::kPipeSetDepthStencil,
                                  GpuCmdOp::kPipeSetSamples};
    for (GpuCmdOp op : kRaster) grp(key_of(op), 1, kSgRaster);
    for (GpuCmdOp op : kFrag) grp(key_of(op), 1, kSgFrag);
    grp(kKeyBlend1, kMaxDrawBuffers - 1u, kSgFrag);
    grp(kKeyTex, sl::kLinkStages * kMaxUnits, kSgTex), grp(kKeySamp, sl::kLinkStages * kMaxUnits, kSgTex); // not those of compute
    state_changed(kSgAll);
    if (!hw_fixed(g)) arb_init(caps);
    g.version = device_version();
    // Experimental backends may accept GLSL 1.50 vertex and fragment programs
    // before implementing all of GL 3.2. Keep the context version unchanged.
    if ((caps.features2 & abi::kPipeFeat2Glsl150) && o.max_version < 150) o.max_version = 150;
    if (g.version >= 40u) o.max_version = g.version * 10u;
    return true;
}

// On a failed allocation, give the application back the entire quota.
bool glsl_trim_spares() {
    GlslState* st = S();
    if (!st || st->trying_spare || !st->spare_count) return false;
    st->no_spares = true;
    st->mirrors.each([](uint32_t, Mirror& m) { release_spares(m); });
    return true;
}

void glsl_shutdown() {
    GlContext& g = ctx();
    GlslState* st = g.glsl;
    if (!st) return;
    arb_shutdown();
    for (size_t i = 0; i < st->ff_cache.size(); ++i) {
        if (ProgObj* p = st->ff_cache[i].prog) {
            release_link(*p);
            gpu::destroy(p);
        }
    }
    st->ff_cache.clear();
    st->ff_cur = nullptr;
    for (size_t i = 0; i < st->objs.size(); ++i) {
        if (st->objs[i].kind == kObjProgram) free_program(static_cast<GLuint>(i + 1u));
    }
    for (size_t i = 0; i < st->ff_cache.size(); ++i) {
        if (ProgObj* p = st->ff_cache[i].prog) {
            release_link(*p);
            gpu::destroy(p);
        }
    }
    st->ff_cache.clear();
    st->ff_cur = nullptr;
    for (size_t i = 0; i < st->objs.size(); ++i) {
        if (st->objs[i].kind == kObjShader) free_shader(static_cast<GLuint>(i + 1u));
    }
    st->mirrors.each([](uint32_t, Mirror& m) { release_mirror(m), m.parts.release(); });
    st->mirrors.release();
    if (st->stream_shm_id) shm_buf_unmap(st->stream_shm_id);
    gem_close(st->stream_h), gem_close(st->probe_h);
    for (auto& tgt : st->absent)
        for (const uint32_t h : tgt) gem_close(h);
    for (size_t i = 0; i < g.textures.count; ++i) glsl_tex_delete(g.textures[i]);
    for (GlTexture& t : g.def_tex) glsl_tex_delete(t);
    gpu::destroy(st);
    g.glsl = nullptr;
}

void glsl_arb_forget(const ArbProg& ap) {
    GlslState* st = S();
    if (!st) return;
    for (size_t i = 0; i < st->arb_cache.size();) {
        ArbEntry& e = st->arb_cache[i];
        if (e.vp != &ap && e.fp != &ap) {
            ++i;
            continue;
        }
        if (st->ff_cur == e.prog) st->ff_cur = nullptr;
        release_link(*e.prog);
        gpu::destroy(e.prog);
        e = st->arb_cache.back();
        st->arb_cache.pop();
    }
    for (size_t i = 0; i < st->mix_cache.size();) {
        MixEntry& e = st->mix_cache[i];
        if (e.arb != &ap) {
            ++i;
            continue;
        }
        ProgObj* mp = e.prog;
        e = st->mix_cache.back();
        st->mix_cache.pop();
        if (st->ff_cur == mp) st->ff_cur = nullptr;
        release_link(*mp);
        gpu::destroy(mp);
    }
}

bool glsl_stage_owned(uint32_t stage) {
    const GlslState* st = S();
    return glsl_active() && (stage ? st->cur->own_fs : st->cur->own_vs);
}

const sl::Options& glsl_options() { return S()->opt; }

uint32_t* glsl_storage_bind(GLuint name, uint32_t block) { return &program(name)->storage_bind[block]; }

void glsl_dispatch(const uint32_t* groups, size_t indirect) {
    GlslState* st = S();
    const Obj* o = st->cur_name ? nullptr : obj(pipeline_compute());
    ProgObj* p = st->cur_name ? st->cur : o && o->kind == kObjProgram ? o->p : nullptr;
    if (!p || !p->exec || !p->cs_id || units_clash(*p)) return set_err(GL_INVALID_OPERATION);
    glsl_imm_flush();
    if (groups && (!groups[0] || !groups[1] || !groups[2])) return;
    const uint32_t ind = groups ? 0u : mirror(ctx().storage.dispatch_bound);
    if (!groups && !ind) return set_err(GL_OUT_OF_MEMORY);
    refresh_textures(*p), refresh_images(*p);
    uint32_t w[4];
    hdr(w, GpuCmdOp::kPipeBindCompute, 2);
    w[1] = p->cs_id;
    emit(key_of(GpuCmdOp::kPipeBindCompute), w, 2);
    emit_constants(*p);
    emit_textures(*p);
    hdr(w, groups ? GpuCmdOp::kPipeDispatch : GpuCmdOp::kPipeDispatchIndirect, groups ? 4u : 3u);
    for (uint32_t i = 0; i < 3 && groups; ++i) w[1 + i] = groups[i];
    if (!groups) w[1] = ind, w[2] = static_cast<uint32_t>(indirect);
    push_words(w, groups ? 4u : 3u);
    mark_writes();
    st->wr_bufs.clear(), st->wr_texs.clear();
}

const char* spirv_extension_name(uint32_t i) {
    if (!spirv_ok()) return nullptr;
    gpu::shader::SpirvOptions o;
    sl::spirv_options(gpu::shader::Stage::kVertex, S()->opt, o);
    return gpu::shader::spirv_extension(o, i);
}

uint32_t glsl_max_version() { return S() ? S()->opt.max_version : 0u; }
// GL primitive class the last vertex stage of a draw of mode outputs: GL_POINTS, GL_LINES or GL_TRIANGLES;
// kNoDrawClass when the geometry or tessellation shaders take other primitives
GLenum glsl_draw_class(GLenum mode) {
    using P = gpu::shader::GsPrim;
    const ProgObj* p = tess_active() ? S()->cur : nullptr;
    if ((mode == GL_PATCHES) != (p != nullptr) || (p && !p->te_id)) return kNoDrawClass;
    const gpu::shader::Module* te = p ? &p->prg.te : nullptr;
    const GLenum in = te ? (te->point_mode ? GL_POINTS : te->domain == gpu::shader::Domain::kIsolines ? GL_LINES : GL_TRIANGLES) : mode == GL_POINTS ? GL_POINTS
                    : (mode <= GL_LINE_STRIP || mode == GL_LINES_ADJACENCY || mode == GL_LINE_STRIP_ADJACENCY) ? GL_LINES : GL_TRIANGLES;
    if (!gs_active()) return in;
    const gpu::shader::Module& gs = S()->cur->prg.gs;
    const bool adj = mode >= GL_LINES_ADJACENCY && mode <= GL_TRIANGLE_STRIP_ADJACENCY;
    const P want = in == GL_POINTS ? P::kPoints : in == GL_LINES ? (adj ? P::kLinesAdj : P::kLines) : adj ? P::kTrianglesAdj : P::kTriangles;
    if (gs.gs_in != want || (mode >= GL_QUADS && mode <= GL_POLYGON)) return kNoDrawClass;
    return gs.gs_out == P::kPoints ? GL_POINTS : gs.gs_out == P::kLines ? GL_LINES : GL_TRIANGLES;
}

bool gather_ok() { return ctx().glsl && integer_ok() && ctx().pipe_caps.max_gather_comps; }

GLint glsl_texel_offset_limit(GLenum pname) {
    return pname == GL_MIN_PROGRAM_TEXEL_OFFSET ? S()->opt.min_texel_offset : S()->opt.max_texel_offset;
}


// Values of the uniforms, units and block bindings of the joined programs
void join_sync(ProgObj& p) {
    uint32_t unit = 0, blk = 0, sto = 0, img = 0;
    for (uint32_t s = 0; s < sl::kLinkStages; ++s) {
        const ProgObj* q = p.join_src[s];
        if (!q) continue;
        if (p.join_gen[s] != q->cb_gen[s]) {
            for (size_t i = 0; i < p.cb[s].size() && i < q->cb[s].size(); ++i) p.cb[s][i] = q->cb[s][i];
            p.join_gen[s] = q->cb_gen[s], ++p.cb_gen[s], p.sg_stale = kSgAll;
        }
        bool seen = false;
        for (uint32_t k = 0; k < s; ++k) seen |= p.join_src[k] == q;
        if (seen) continue;
        for (uint32_t i = 0; i < q->units.size(); ++i, ++unit)
            if (p.units[unit] != q->units[i]) p.units[unit] = q->units[i], p.clash = -1;
        for (uint32_t i = 0; i < q->block_bind.size(); ++i, ++blk) p.block_bind[blk] = q->block_bind[i];
        for (uint32_t i = 0; i < q->storage_bind.size(); ++i, ++sto) p.storage_bind[sto] = q->storage_bind[i];
        for (uint32_t i = 0; i < q->image_unit.size(); ++i, ++img) p.image_unit[img] = q->image_unit[i];
    }
}

ProgObj* join_build(ProgObj* const (&src)[sl::kLinkStages]) {
    ProgObj* p = gpu::make<ProgObj>();
    if (!p) return nullptr;
    const sl::Program* in[sl::kLinkStages] = {};
    bool ok = true;
    for (uint32_t s = 0; s < sl::kLinkStages; ++s) {
        if (!(p->join_src[s] = src[s])) continue;
        in[s] = &src[s]->prg;
        ok = ok && p->cb[s].append(src[s]->cb[s].data(), src[s]->cb[s].size());
    }
    ok = ok && sl::join(in, p->prg) && p->units.resize(p->prg.samplers.size()) && p->block_bind.resize(p->prg.blocks.size()) &&
         p->storage_bind.resize(p->prg.storage.size()) && p->image_unit.resize(p->prg.images.size());
    for (uint32_t i = 0; ok && i < p->prg.uniforms.size(); ++i) ok = !p->prg.uniforms[i].builtin || add_builtin(*p, i);
    ok = ok && create_stages(*p);
    if (!ok) {
        release_link(*p);
        gpu::destroy(p);
        return nullptr;
    }
    p->clash = -1, p->linked = p->exec = p->user_fs = true;
    p->own_vs = src[0]->own_vs, p->own_fs = src[1]->own_fs;
    return p;
}

// Program the bound pipeline object draws with; null for fixed function
ProgObj* pipeline_program(const GLuint (&name)[sl::kLinkStages], const char*& bad) {
    GlslState* st = S();
    ProgObj* src[sl::kLinkStages] = {};
    bad = nullptr;
    for (uint32_t s = 0; s < sl::kLinkStages; ++s)
        if (name[s] && (glsl_stages(name[s]) >> s & 1u)) src[s] = obj(name[s])->p;
    bool any = false;
    for (const ProgObj* p : src) any |= p != nullptr;
    if (!any) return nullptr;
    uint32_t units = 0;
    for (uint32_t s = 0; s < sl::kLinkStages; ++s) {
        const ProgObj* p = src[s];
        if (!p) continue;
        bool seen = false;
        for (uint32_t k = 0; k < s; ++k) seen |= src[k] == p;
        if (!seen) units += static_cast<uint32_t>(p->units.size());
        if (!p->prg.separable) bad = "error: a program of the pipeline is not separable";
        const uint32_t own = glsl_stages(name[s]);
        for (uint32_t k = 0; k < sl::kLinkStages; ++k)
            if ((own >> k & 1u) && src[k] != p) bad = "error: a program is not active for all of its stages";
        for (uint32_t k = 0, left = 0; k < sl::kLinkStages; ++k) { // in the order of the pipeline
            const ProgObj* q = src[sl::kPipeOrder[k]];
            if (q == p && left == 2u) bad = "error: another program is active between two stages of a program";
            left = q == p ? 1u : q && left ? 2u : left;
        }
    }
    if ((src[sl::kLinkGeometry] || src[sl::kLinkControl] || src[sl::kLinkEval]) && !src[0]) bad = "error: geometry and tessellation shaders need a vertex shader";
    if (src[sl::kLinkControl] && !src[sl::kLinkEval]) bad = "error: a tessellation control shader needs an evaluation shader";
    if (units > st->opt.max_combined_texture_units) bad = "error: too many samplers";
    if (bad) return nullptr;
    if (!src[0]) src[0] = src[1]; // fixed-function stand-ins the programs were linked with
    if (!src[1]) src[1] = src[sl::kLinkGeometry] ? src[sl::kLinkGeometry] : src[sl::kLinkEval] ? src[sl::kLinkEval] : src[0];
    bool one = true;
    for (const ProgObj* p : src) one &= !p || p == src[0];
    if (one) return src[0];
    for (const JoinEntry& e : st->join_cache)
        if (!__builtin_memcmp(e.src, src, sizeof src)) return e.prog;
    ProgObj* p = join_build(src);
    JoinEntry e{{}, p};
    __builtin_memcpy(e.src, src, sizeof src);
    if (p && st->join_cache.push(e)) return p;
    if (p) release_link(*p), gpu::destroy(p);
    set_err(GL_OUT_OF_MEMORY);
    st->pipe_stale = true; // the next use tries again
    return bad = "error: out of memory", nullptr;
}


// Stages of the last successful link an executable program has
uint32_t glsl_stages(GLuint name) {
    const Obj* o = obj(name);
    const ProgObj* p = o && o->kind == kObjProgram ? o->p : nullptr;
    if (p && p->exec && p->prg.compute) return 1u << kGlStages;
    return p && p->exec ? (p->own_vs ? 1u : 0u) | (p->own_fs ? 2u : 0u) | (p->prg.has_gs ? 4u : 0u) | (p->prg.has_tc ? 8u : 0u) | (p->prg.has_te ? 16u : 0u) : 0u;
}

bool glsl_in_use() { return S() && S()->cur_name; }

// Program in use for a binding stage, also from the bound pipeline object
ProgObj* stage_prog(uint32_t stage) {
    GLuint name[sl::kLinkStages] = {}, used = S() ? S()->cur_name : 0u;
    if (S() && !used) {
        pipeline_stages(name);
        used = stage < sl::kLinkStages ? name[stage] : pipeline_compute();
    }
    return used && (glsl_stages(used) >> stage & 1u) ? obj(used)->p : nullptr;
}
const sl::Program* glsl_stage_program(uint32_t stage) {
    const ProgObj* p = stage_prog(stage);
    return p ? &p->prg : nullptr;
}
void glsl_stage_store(uint32_t stage, uint32_t uniform, uint32_t element, uint32_t v) {
    ProgObj* p = stage_prog(stage);
    store_uniform(*p, p->prg.uniforms[uniform], element * 4u, v);
}
uint32_t glsl_stage_load(uint32_t stage, uint32_t uniform, uint32_t element) {
    const ProgObj* p = stage_prog(stage);
    return load_uniform(*p, p->prg.uniforms[uniform], element * 4u);
}

bool glsl_separable(GLuint name) {
    ProgObj* p = program(name);
    if (p && (!p->linked || !p->prg.separable)) set_err(GL_INVALID_OPERATION);
    return p && p->linked && p->prg.separable;
}

bool glsl_linked(GLuint name) {
    const ProgObj* p = program(name);
    if (p && !p->linked) set_err(GL_INVALID_OPERATION);
    return p && p->linked;
}

void glsl_prog_ref(GLuint name, bool add) {
    Obj* o = obj(name);
    if (!o || o->kind != kObjProgram) return;
    if (add) ++o->p->pipe_refs;
    else if (!--o->p->pipe_refs && o->p->del && S()->cur_name != name) free_program(name);
}

void glsl_pipeline_changed() {
    GlslState* st = S();
    if (!st) return;
    flush_cs();
    state_changed(kSgAll);
    if (st->cur_name) return;
    st->cur = nullptr, st->pipe_stale = true;
}

const char* glsl_pipeline_invalid(const GLuint (&name)[sl::kLinkStages]) {
    const char* bad;
    if (ProgObj* p = pipeline_program(name, bad)) {
        if (p->join_src[0]) join_sync(*p);
        if (units_clash(*p)) bad = "error: samplers of different types use the same texture image unit";
    }
    return bad;
}

void set_draw_param(DrawParam k, uint32_t v) {
    if (ctx().in_begin || gl_compile([=] { set_draw_param(k, v); }) || ctx().draw_param[k] == v) return;
    glsl_imm_flush();
    ctx().draw_param[k] = v;
}

bool glsl_active() {
    GlslState* st = S();
    if (st && st->pipe_stale) {
        st->pipe_stale = false;
        if (!st->cur_name) {
            GLuint name[sl::kLinkStages];
            st->cur = nullptr, st->pipe_bad = nullptr;
            if (pipeline_stages(name)) st->cur = pipeline_program(name, st->pipe_bad);
        }
    }
    if (st && st->cur && st->cur->join_src[0]) join_sync(*st->cur);
    return st && st->cur && st->cur->exec && st->cur->vs_id && st->cur->fs_id;
}

bool vertex_layer_ok() { return gs_ok() && (ctx().pipe_caps.features2 & abi::kPipeFeat2VertexLayer); }
bool gs_ok() { return S() && S()->opt.max_version >= 150u && (ctx().pipe_caps.features & abi::kPipeFeatGeometry); }
bool gs5_ok() { return S() && S()->opt.gpu_shader5; }
bool units_invalid() {
    if (glsl_active()) return units_clash(*S()->cur);
    return S() && !S()->cur_name && S()->pipe_bad; // a pipeline object that cannot draw
}

bool gs_active() { return glsl_active() && S()->cur->gs_id; }
bool tess_active() { return glsl_active() && (S()->cur->te_id || S()->cur->tc_id); }

bool ff_pipe_active() { return ctx().ready && S() != nullptr && !glsl_active(); }

uint32_t ff_alpha_code(const GlContext& g) {
    if (!g.alpha_test || (g.bound_fbo && fmt_is_int(g.dfb.fmts[0]))) return 0u; // not with integer colours
    switch (g.alpha_func) {
    case GL_NEVER:    return 1u;
    case GL_LESS:     return 2u;
    case GL_EQUAL:    return 3u;
    case GL_LEQUAL:   return 4u;
    case GL_GREATER:  return 5u;
    case GL_NOTEQUAL: return 6u;
    case GL_GEQUAL:   return 7u;
    default:          return 0u; // GL_ALWAYS
    }
}

uint32_t ff_fog_code(const GlContext& g) {
    if (!g.fog_en) return 0u;
    if (g.fog_mode == GL_EXP)  return 2u;
    if (g.fog_mode == GL_EXP2) return 3u;
    return 1u; // GL_LINEAR
}

// Target a unit textures from: the highest enabled one (GL 2.1 section 3.8.16), kTgtCount for none or an
// incomplete texture
uint32_t ff_tex_target(GlContext& g, uint32_t unit) {
    const GlTexUnit& tu = g.tex_units[unit];
    const uint32_t k = tu.tex_en[kTgtCube] ? kTgtCube : tu.tex_en[kTgtRect] ? kTgtRect : tu.tex_en[kTgt3D] ? kTgt3D
                     : tu.tex_en[kTgt2D] ? kTgt2D : tu.tex_en[kTgt1D] ? kTgt1D : kTgtCount;
    GlTexture* t = k < kTgtCount ? find_tex(g, tu.bound[k]) : nullptr;
    return t && glsl_tex_complete(*t, unit_sampling(g, unit, *t)) ? k : kTgtCount;
}
// Mode codes of the four coordinates of a unit, 3 bits each
uint16_t ff_gen_codes(const GlTexUnit& tu) {
    uint32_t v = 0;
    for (uint32_t c = 0; c < 4u; ++c) v |= ff_gen_code(tu, c) << (c * 3u);
    return static_cast<uint16_t>(v);
}

uint32_t ff_gen_code(const GlTexUnit& tu, uint32_t c) {
    if (!(tu.gen_en >> c & 1u)) return 0u;
    const GLenum m = tu.gen_mode[c];
    return m == GL_OBJECT_LINEAR ? 1u : m == GL_EYE_LINEAR ? 2u : m == GL_SPHERE_MAP ? 3u : m == GL_NORMAL_MAP ? 4u : 5u;
}

// Base format a texture samples as; depth textures by GL_DEPTH_TEXTURE_MODE. RED and RG apply as RGB
// (GL 3.0 table 3.22, the texel has B = 0 and A = 1).
GLenum ff_tex_base(const GlContext& g, uint32_t unit, uint32_t k) {
    const GlTexture* t = find_tex(g, g.tex_units[unit].bound[k]);
    const GLenum b = depth_base(t->base_fmt) ? t->depth_mode : t->base_fmt;
    return b == GL_RED || b == GL_RG ? GL_RGB : b;
}

// pix: fragments of glDrawPixels (1) or glBitmap (2) at the raster position; vertex stages do not apply
FfKey ff_state_key(uint32_t pix, uint32_t pvm) {
    GlContext& g = ctx();
    FfKey k{};
    k.pvm = pvm;
    for (uint32_t u = 0; u < kFfPipeUnits; ++u) {
        const uint32_t tgt = ff_tex_target(g, u);
        if (tgt == kTgtCount) continue;
        const GlTexUnit& tu = g.tex_units[u];
        FfUnitKey& f = k.unit[u];
        f.mode = tu.env_mode, f.base = ff_tex_base(g, u, tgt), f.target = tgt;
        const GlTexture* t = find_tex(g, tu.bound[tgt]);
        f.shadow = tgt != kTgt3D && tgt != kTgtCube && depth_base(t->base_fmt) && unit_sampling(g, u, *t).compare_mode == GL_COMPARE_R_TO_TEXTURE;
        if (tu.env_mode != GL_COMBINE) continue;
        f.comb_rgb = tu.combine_rgb, f.comb_a = tu.combine_alpha, f.rgb_scale = tu.rgb_scale, f.a_scale = tu.alpha_scale;
        for (int i = 0; i < 3; ++i)
            f.src_rgb[i] = tu.src_rgb[i], f.src_a[i] = tu.src_alpha[i], f.op_rgb[i] = tu.op_rgb[i], f.op_a[i] = tu.op_alpha[i];
    }
    const uint32_t af = ff_alpha_code(g);
    const uint32_t fm = ff_fog_code(g);
    const uint64_t noclamp = fragment_clamp(g) ? 0u : uint64_t{1} << 47;
    if (pix) {
        k.state = (af << 8) | (fm << 11) | noclamp | uint64_t{pix} << 48;
        return k;
    }
    const uint32_t lit = g.lighting_en ? 1u : 0u;
    uint32_t lm = 0u;
    if (lit) {
        for (uint32_t i = 0; i < kMaxGlLights && i < 8u; ++i)
            if (g.lights[i].enabled) lm |= (1u << i);
    }
    const uint32_t cm = (lit && g.color_mat_en) ? 1u : 0u;
    const uint32_t nrm = (lit && (g.normalize_en || g.rescale_norm_en)) ? 1u : 0u;
    const uint32_t csum = (!lit && g.color_sum_en) ? 1u : 0u;
    const uint32_t clip = static_cast<uint32_t>(g.clip_plane_mask) & 0x3Fu;
    // Lighting model: two-sided, local viewer, separate specular, colour material members and faces
    uint64_t lmodel = 0;
    if (lit) {
        const GLenum m = g.color_mat_mode;
        const uint64_t bits = m == GL_AMBIENT ? 1u : m == GL_DIFFUSE ? 2u : m == GL_AMBIENT_AND_DIFFUSE ? 3u
                            : m == GL_SPECULAR ? 4u : 8u;
        const uint64_t faces = g.color_mat_face == GL_FRONT ? 1u : g.color_mat_face == GL_BACK ? 2u : 3u;
        lmodel = (g.light_two_side ? 1u : 0u) | (g.light_local_viewer ? 2u : 0u) |
                 (g.color_ctrl == GL_SEPARATE_SPECULAR_COLOR ? 4u : 0u) | (cm ? bits << 3 | faces << 7 : 0u);
    }
    const uint32_t sum = g.color_sum_en ? 1u : 0u;
    for (uint32_t u = 0; u < kFfPipeUnits; ++u)
        if (k.unit[u].mode) k.gen[u] = ff_gen_codes(g.tex_units[u]);
    k.state = (af << 8) | (fm << 11) | (lit << 13) | (lm << 14) | (cm << 22) | (nrm << 23) | (csum << 24) | (clip << 25) |
              uint64_t{sum} << 31 | lmodel << 32 | uint64_t{S()->points && point_attenuated(g)} << 44 |
              uint64_t{g.fog_coord_src == GL_FOG_COORD ? 1u : 0u} << 46 | noclamp;
    return k;
}

void sb_add(Vec<char>& b, const char* s) { b.append(s, cstr_len(s)); }
void sb_add_u(Vec<char>& b, uint32_t v) {
    char tmp[12];
    size_t n = 0;
    do { tmp[n++] = static_cast<char>('0' + (v % 10u)); v /= 10u; } while (v);
    while (n--) b.push(tmp[n]);
}

// Texture environment of unit u applied to the previous colour c (GL 2.1 tables 3.22, 3.24, 3.25)
void ff_tex_env(Vec<char>& fs, const FfKey& key, uint32_t u) {
    const FfUnitKey& f = key.unit[u];
    const char n = static_cast<char>('0' + u);
    auto add = [&](const char* a) { sb_add(fs, a); };
    auto addn = [&](const char* a, const char* b) { sb_add(fs, a), fs.push(n), sb_add(fs, b); };
    const GLenum b = f.base;
    const bool has_c = b != GL_ALPHA, has_a = b != GL_LUMINANCE && b != GL_RGB;
    addn("  { vec4 t = t", ";\n");
    switch (f.mode) {
    case GL_REPLACE:
        if (has_c) add("    c.rgb = t.rgb;\n");
        if (has_a) add("    c.a = t.a;\n");
        break;
    case GL_DECAL:
        if (b == GL_RGB) add("    c.rgb = t.rgb;\n");
        else if (b == GL_RGBA) add("    c.rgb = mix(c.rgb, t.rgb, t.a);\n");
        break;
    case GL_BLEND:
        if (has_c) addn("    c.rgb = mix(c.rgb, gl_TextureEnvColor[", "].rgb, t.rgb);\n");
        if (b == GL_INTENSITY) addn("    c.a = mix(c.a, gl_TextureEnvColor[", "].a, t.a);\n");
        else if (has_a) add("    c.a *= t.a;\n");
        break;
    case GL_ADD:
        if (has_c) add("    c.rgb += t.rgb;\n");
        if (b == GL_INTENSITY) add("    c.a += t.a;\n");
        else if (has_a) add("    c.a *= t.a;\n");
        break;
    case GL_COMBINE: {
        auto src = [&](GLenum e) {
            if (e >= GL_TEXTURE0 && e < GL_TEXTURE0 + kFfPipeUnits && key.unit[e - GL_TEXTURE0].mode) {
                fs.push('t'), fs.push(static_cast<char>('0' + (e - GL_TEXTURE0)));
            } else if (e == GL_CONSTANT) {
                addn("gl_TextureEnvColor[", "]");
            } else if (e == GL_PRIMARY_COLOR) {
                add("gl_Color");
            } else if (e == GL_PREVIOUS) {
                add("p");
            } else {
                add("t");
            }
        };
        auto arg = [&](uint32_t i, bool alpha) {
            const GLenum op = alpha ? f.op_a[i] : f.op_rgb[i];
            const bool inv = op == GL_ONE_MINUS_SRC_COLOR || op == GL_ONE_MINUS_SRC_ALPHA;
            add(inv ? "(1.0 - " : "(");
            src(alpha ? f.src_a[i] : f.src_rgb[i]);
            add(alpha || op == GL_SRC_ALPHA || op == GL_ONE_MINUS_SRC_ALPHA ? ".a" : ".rgb");
            add(")");
        };
        auto func = [&](GLenum fn, bool alpha) {
            switch (fn) {
            case GL_REPLACE: arg(0, alpha); break;
            case GL_ADD: arg(0, alpha), add(" + "), arg(1, alpha); break;
            case GL_ADD_SIGNED: arg(0, alpha), add(" + "), arg(1, alpha), add(" - 0.5"); break;
            case GL_INTERPOLATE:
                arg(0, alpha), add(" * "), arg(2, alpha), add(" + "), arg(1, alpha), add(" * (1.0 - "), arg(2, alpha);
                add(")");
                break;
            case GL_SUBTRACT: arg(0, alpha), add(" - "), arg(1, alpha); break;
            case GL_DOT3_RGB: case GL_DOT3_RGBA:
                add("4.0 * dot("), arg(0, false), add(" - 0.5, "), arg(1, false), add(" - 0.5)");
                break;
            default: arg(0, alpha), add(" * "), arg(1, alpha); break;
            }
        };
        const bool dot4 = f.comb_rgb == GL_DOT3_RGBA;
        add("    vec4 p = c;\n    c.rgb = vec3(");
        func(f.comb_rgb, false);
        add(");\n    c.a = ");
        if (dot4) add("c.r");
        else func(f.comb_a, true);
        add(";\n");
        if (f.rgb_scale != 1.0f) add(f.rgb_scale == 2.0f ? "    c.rgb *= 2.0;\n" : "    c.rgb *= 4.0;\n");
        if (f.a_scale != 1.0f && !dot4) add(f.a_scale == 2.0f ? "    c.a *= 2.0;\n" : "    c.a *= 4.0;\n");
        break;
    }
    default: // GL_MODULATE
        if (has_c) add("    c.rgb *= t.rgb;\n");
        if (has_a) add("    c.a *= t.a;\n");
        break;
    }
    add(key.state >> 47 & 1u ? "  }\n" : "    c = clamp(c, 0.0, 1.0);\n  }\n");
}

void build_ff_sources(const FfKey& fk, Vec<char>& vs, Vec<char>& fs) {
    const uint64_t key = fk.state;
    const uint32_t af = (key >> 8) & 7u;
    const uint32_t fm = (key >> 11) & 3u;
    const bool lit = ((key >> 13) & 1u) != 0u;
    const uint32_t lm = (key >> 14) & 0xFFu;
    const bool cm = ((key >> 22) & 1u) != 0u;
    const bool nrm = ((key >> 23) & 1u) != 0u;
    const bool csum = ((key >> 24) & 1u) != 0u;
    const uint32_t clip = (key >> 25) & 0x3Fu;
    const bool sum = ((key >> 31) & 1u) != 0u;
    const bool fog_coord = ((key >> 46) & 1u) != 0u; // GL_FOG_COORD_SRC is GL_FOG_COORD
    const bool two_side = ((key >> 32) & 1u) != 0u, local = ((key >> 33) & 1u) != 0u, sep = ((key >> 34) & 1u) != 0u;
    const uint32_t cm_bits = static_cast<uint32_t>(key >> 35) & 0xfu, cm_faces = static_cast<uint32_t>(key >> 39) & 3u;
    const uint32_t pix = static_cast<uint32_t>(key >> 48) & 3u;
    const bool attenuate = (key >> 44 & 1u) != 0u, noclamp = (key >> 47 & 1u) != 0u;

    // --- Vertex shader ---
    if (pix) {
        // Window-space image quad; texture coordinates and fog distance of the raster position (GL 2.1 3.6.5)
        sb_add(vs, "attribute vec4 pos;\nattribute vec2 tc;\nvarying vec2 pix_tc;\nuniform float ff_pix_fog;\n");
        for (uint32_t u = 0; u < kFfPipeUnits; ++u)
            if (fk.unit[u].mode) sb_add(vs, "uniform vec4 ff_pix_tc"), vs.push(static_cast<char>('0' + u)), sb_add(vs, ";\n");
        sb_add(vs, "void main() {\n  gl_Position = pos;\n  pix_tc = tc;\n");
        for (uint32_t u = 0; u < kFfPipeUnits; ++u) {
            if (!fk.unit[u].mode) continue;
            const char n = static_cast<char>('0' + u);
            sb_add(vs, "  gl_TexCoord["), vs.push(n), sb_add(vs, "] = ff_pix_tc"), vs.push(n), sb_add(vs, ";\n");
        }
        if (fm != 0u) sb_add(vs, "  gl_FogFragCoord = ff_pix_fog;\n");
        sb_add(vs, "}\n");
    } else {
        for (uint32_t s = 0; s < kPvmSlots; ++s)
            if (fk.pvm >> s & 1u) sb_add(vs, "attribute vec4 "), sb_add(vs, kPvmNames[s]), sb_add(vs, ";\n");
        sb_add(vs, "void main() {\n");
        sb_add(vs, "  gl_Position = gl_ModelViewProjectionMatrix * gl_Vertex;\n");
        uint32_t gen_all = 0; // bit per mode code in use
        for (uint32_t u = 0; u < kMaxTexCoords; ++u)
            for (uint32_t c = 0; c < 4u; ++c) gen_all |= 1u << (fk.gen[u] >> (c * 3u) & 7u);
        const bool need_ep = (fm != 0u) || (clip != 0u) || (lit && lm != 0u) || (gen_all & 0x2cu) || attenuate;
        if (need_ep) sb_add(vs, "  vec4 ep = gl_ModelViewMatrix * gl_Vertex;\n");
        if (attenuate) // the distance to the eye is approximated by |ze|, as Mesa does
            sb_add(vs, "  float pd = abs(ep.z);\n  gl_PointSize = clamp(gl_Point.size * inversesqrt("
                       "gl_Point.distanceConstantAttenuation + pd * (gl_Point.distanceLinearAttenuation + "
                       "pd * gl_Point.distanceQuadraticAttenuation)), gl_Point.sizeMin, gl_Point.sizeMax);\n");
        // Texture coordinate generation (GL 2.1 section 2.11.4)
        if (gen_all & 0x38u) {
            sb_add(vs, nrm || (gen_all & 0x28u) ? "  vec3 tn = normalize(gl_NormalMatrix * gl_Normal);\n"
                                                : "  vec3 tn = gl_NormalMatrix * gl_Normal;\n");
            if (gen_all & 0x28u) sb_add(vs, "  vec3 tr = reflect(normalize(ep.xyz), tn);\n");
            if (gen_all & 0x08u) {
                sb_add(vs, "  float tm = 2.0 * sqrt(tr.x * tr.x + tr.y * tr.y + (tr.z + 1.0) * (tr.z + 1.0));\n");
                sb_add(vs, "  vec2 tsph = tm != 0.0 ? tr.xy / tm + 0.5 : vec2(0.5);\n");
            }
        }
        // Coordinate sets the fixed-function texture units or a fragment program read
        for (uint32_t u = 0; u < kMaxTexCoords; ++u) {
            if (!((u < kFfPipeUnits && fk.unit[u].mode) || (fk.io >> u & 1u))) continue;
            const char unit[2] = {static_cast<char>('0' + u), 0};
            sb_add(vs, "  {\n    vec4 tc = gl_MultiTexCoord"); sb_add(vs, unit); sb_add(vs, ";\n");
            for (uint32_t c = 0; c < 4u; ++c) {
                const uint32_t m = fk.gen[u] >> (c * 3u) & 7u;
                if (!m) continue;
                const char comp[2] = {"stpq"[c], 0}, plane[2] = {"STRQ"[c], 0}, xyz[2] = {"xyz"[c < 3 ? c : 0], 0};
                sb_add(vs, "    tc."); sb_add(vs, comp); sb_add(vs, " = ");
                if (m == 1u || m == 2u) {
                    sb_add(vs, m == 1u ? "dot(gl_Vertex, gl_ObjectPlane" : "dot(ep, gl_EyePlane");
                    sb_add(vs, plane); sb_add(vs, "["); sb_add(vs, unit); sb_add(vs, "])");
                } else if (m == 3u) {
                    sb_add(vs, "tsph."); sb_add(vs, xyz);
                } else {
                    sb_add(vs, m == 4u ? "tn." : "tr."); sb_add(vs, xyz);
                }
                sb_add(vs, ";\n");
            }
            sb_add(vs, "    gl_TexCoord["); sb_add(vs, unit); sb_add(vs, "] = gl_TextureMatrix["); sb_add(vs, unit);
            sb_add(vs, "] * tc;\n  }\n");
        }
        // Signed eye z, abs() per fragment: a primitive crossing the eye plane must not interpolate |z| (GL 2.1 3.10)
        if ((fk.io & kFfIoFog) || fm != 0u)
            sb_add(vs, fog_coord ? "  gl_FogFragCoord = gl_FogCoord;\n"
                       : fk.io & kFfIoFog ? "  gl_FogFragCoord = abs(ep.z);\n" : "  gl_FogFragCoord = ep.z;\n");
        if (clip != 0u) sb_add(vs, "  gl_ClipVertex = ep;\n");
        if (!lit) {
            sb_add(vs, "  gl_FrontColor = gl_Color;\n");
            if (csum) sb_add(vs, "  gl_FrontSecondaryColor = gl_SecondaryColor;\n");
        } else {
            // GL 2.1 section 2.14.1 per face; colour material members read the vertex colour
            if (lm != 0u) {
                if (nrm) sb_add(vs, "  vec3 N = normalize(gl_NormalMatrix * gl_Normal);\n");
                else     sb_add(vs, "  vec3 N = gl_NormalMatrix * gl_Normal;\n");
                sb_add(vs, local ? "  vec3 VE = -normalize(ep.xyz);\n" : "  vec3 VE = vec3(0.0, 0.0, 1.0);\n");
            }
            for (uint32_t f = 0; f < (two_side ? 2u : 1u); ++f) {
                const char* mat = f ? "gl_BackMaterial." : "gl_FrontMaterial.";
                const bool track = cm && (cm_faces >> f & 1u);
                auto member = [&](const char* var, const char* name, uint32_t bit) {
                    const uint32_t slot = f * 4u + static_cast<uint32_t>(__builtin_ctz(bit));
                    sb_add(vs, "  vec4 "); sb_add(vs, var); sb_add(vs, " = ");
                    if (track && (cm_bits & bit)) sb_add(vs, "gl_Color");
                    else if (fk.pvm >> slot & 1u) sb_add(vs, kPvmNames[slot]);
                    else { sb_add(vs, mat); sb_add(vs, name); }
                    sb_add(vs, ";\n");
                };
                sb_add(vs, "  {\n");
                member("ma", "ambient", 1u), member("md", "diffuse", 2u), member("ms", "specular", 4u);
                member("me", "emission", 8u);
                sb_add(vs, "  vec3 acc = me.rgb + gl_LightModel.ambient.rgb * ma.rgb;\n  vec3 spc = vec3(0.0);\n");
                if (lm != 0u) {
                    sb_add(vs, f ? "  vec3 n = -N;\n" : "  vec3 n = N;\n");
                    sb_add(vs, "  float sh = ");
                    if (fk.pvm >> 8 & 1u) sb_add(vs, f ? "ff_mat8.y" : "ff_mat8.x");
                    else sb_add(vs, mat), sb_add(vs, "shininess");
                    sb_add(vs, ";\n");
                }
                for (uint32_t i = 0; i < 8u; ++i) {
                    if (!((lm >> i) & 1u)) continue;
                    auto ls = [&](const char* m) {
                        sb_add(vs, "gl_LightSource["); sb_add_u(vs, i); sb_add(vs, "]."); sb_add(vs, m);
                    };
                    sb_add(vs, "  {\n    vec4 lp = "); ls("position"); sb_add(vs, ";\n");
                    // Attenuation and spotlight factor scale the whole light (GL 2.1 section 2.14.1)
                    sb_add(vs, "    vec3 L = (lp.w == 0.0) ? normalize(lp.xyz) : normalize(lp.xyz - ep.xyz);\n");
                    sb_add(vs, "    float d = length(lp.xyz - ep.xyz);\n");
                    sb_add(vs, "    float k = (lp.w == 0.0) ? 1.0 : 1.0 / ("); ls("constantAttenuation");
                    sb_add(vs, " + "); ls("linearAttenuation"); sb_add(vs, " * d + "); ls("quadraticAttenuation");
                    sb_add(vs, " * d * d);\n    if ("); ls("spotCutoff"); sb_add(vs, " != 180.0) {\n");
                    sb_add(vs, "      float sd = dot(-L, normalize("); ls("spotDirection"); sb_add(vs, ".xyz));\n");
                    sb_add(vs, "      float se = "); ls("spotExponent"); sb_add(vs, ";\n");
                    sb_add(vs, "      k *= (sd < "); ls("spotCosCutoff");
                    sb_add(vs, ") ? 0.0 : (se == 0.0 ? 1.0 : pow(max(sd, 0.0), se));\n    }\n");
                    sb_add(vs, "    float ndl = max(dot(n, L), 0.0);\n");
                    sb_add(vs, "    acc += k * ("); ls("ambient.rgb"); sb_add(vs, " * ma.rgb + "); ls("diffuse.rgb");
                    sb_add(vs, " * md.rgb * ndl);\n    if (ndl > 0.0) {\n");
                    sb_add(vs, "      float ndh = max(dot(n, normalize(L + VE)), 0.0);\n");
                    sb_add(vs, "      float pf = (ndh > 0.0) ? ((sh > 0.0) ? pow(ndh, sh) : 1.0) : 0.0;\n");
                    sb_add(vs, "      spc += k * "); ls("specular.rgb"); sb_add(vs, " * ms.rgb * pf;\n    }\n  }\n");
                }
                const char* out = f ? "gl_BackColor" : "gl_FrontColor";
                const char* out2 = f ? "gl_BackSecondaryColor" : "gl_FrontSecondaryColor";
                sb_add(vs, "  "); sb_add(vs, out);
                sb_add(vs, sep ? " = vec4(acc, md.a);\n" : " = vec4(acc + spc, md.a);\n"); // vs_variant_id clamps
                sb_add(vs, "  "); sb_add(vs, out2);
                sb_add(vs, sep ? " = vec4(spc, 0.0);\n  }\n" : " = vec4(0.0);\n  }\n");
            }
        }
        sb_add(vs, "}\n");
    }

    // --- Fragment shader ---
    static const char* const kDim[] = {"1D", "2D", "3D", "Cube", "2DRect"};
    for (uint32_t u = 0; u < kFfPipeUnits; ++u) {
        if (!fk.unit[u].mode) continue;
        sb_add(fs, "uniform sampler"), sb_add(fs, kDim[fk.unit[u].target]);
        sb_add(fs, fk.unit[u].shadow ? "Shadow ff_tex" : " ff_tex");
        fs.push(static_cast<char>('0' + u)), sb_add(fs, ";\n");
    }
    if (af != 0u) sb_add(fs, "uniform float ff_alpha_ref;\n");
    if (pix) sb_add(fs, "uniform sampler2D pix_img;\nuniform vec4 ff_pix_col;\nvarying vec2 pix_tc;\n");
    sb_add(fs, "void main() {\n");
    // Image colour, or a set bitmap bit of the raster colour
    if (pix == 1u) sb_add(fs, "  vec4 c = texture2D(pix_img, pix_tc);\n");
    else if (pix == 2u) sb_add(fs, "  if (texture2D(pix_img, pix_tc).a < 0.5) discard;\n  vec4 c = ff_pix_col;\n");
    else sb_add(fs, "  vec4 c = gl_Color;\n");
    // Every unit samples first: GL_TEXTUREn combiner sources read any enabled unit
    for (uint32_t u = 0; u < kFfPipeUnits; ++u) {
        if (!fk.unit[u].mode) continue;
        const char n = static_cast<char>('0' + u);
        // s, t and r divide by q (GL 2.1 section 3.8.7); cube maps select by direction (s, t, r)
        sb_add(fs, "  vec4 t"), fs.push(n), sb_add(fs, fk.unit[u].shadow ? " = shadow" : " = texture");
        sb_add(fs, kDim[fk.unit[u].target]);
        const bool cube = fk.unit[u].target == kTgtCube;
        sb_add(fs, cube ? "(ff_tex" : "Proj(ff_tex"), fs.push(n), sb_add(fs, ", gl_TexCoord["), fs.push(n);
        sb_add(fs, cube ? "].stp);\n" : "]);\n");
    }
    for (uint32_t u = 0; u < kFfPipeUnits; ++u)
        if (fk.unit[u].mode) ff_tex_env(fs, fk, u);
    if (csum || (lit && (sep || sum)))
        sb_add(fs, noclamp ? "  c.rgb += gl_SecondaryColor.rgb;\n" : "  c.rgb = clamp(c.rgb + gl_SecondaryColor.rgb, 0.0, 1.0);\n");
    if (af != 0u) {
        const char* cond = "true";
        if (af == 2u) cond = "c.a >= ff_alpha_ref";      // LESS -> discard if >=
        else if (af == 3u) cond = "c.a != ff_alpha_ref"; // EQUAL
        else if (af == 4u) cond = "c.a > ff_alpha_ref";  // LEQUAL
        else if (af == 5u) cond = "c.a <= ff_alpha_ref"; // GREATER
        else if (af == 6u) cond = "c.a == ff_alpha_ref"; // NOTEQUAL
        else if (af == 7u) cond = "c.a < ff_alpha_ref";  // GEQUAL
        sb_add(fs, "  if ("); sb_add(fs, cond); sb_add(fs, ") discard;\n");
    }
    if (fm != 0u) sb_add(fs, "  float fc = abs(gl_FogFragCoord);\n");
    if (fm == 1u) {
        sb_add(fs, "  float f = clamp((gl_Fog.end - fc) * gl_Fog.scale, 0.0, 1.0);\n");
        sb_add(fs, "  c.rgb = mix(gl_Fog.color.rgb, c.rgb, f);\n");
    } else if (fm == 2u) {
        sb_add(fs, "  float f = clamp(exp(-gl_Fog.density * fc), 0.0, 1.0);\n");
        sb_add(fs, "  c.rgb = mix(gl_Fog.color.rgb, c.rgb, f);\n");
    } else if (fm == 3u) {
        sb_add(fs, "  float d = gl_Fog.density * fc;\n");
        sb_add(fs, "  float f = clamp(exp(-d * d), 0.0, 1.0);\n");
        sb_add(fs, "  c.rgb = mix(gl_Fog.color.rgb, c.rgb, f);\n");
    }
    sb_add(fs, "  gl_FragColor = c;\n}\n");
}

// Compiles and links the fixed-function program of key into p (pix / pvm attribute bindings) with its
// reflection: built-in uniforms, GL texture unit per sampler and the alpha reference word (kNoSlot if none).
// Runs in make_program().
bool ff_link(const FfKey& key, uint32_t pix, uint32_t pvm, ProgObj& p, uint32_t& alpha_off, bool fs_replaced) {
    GlslState* st = S();
    Vec<char> vsrc, fsrc;
    build_ff_sources(key, vsrc, fsrc);
    sl::Shader vs, fs;
    sl::compile(gpu::shader::Stage::kVertex, vsrc.data(), vsrc.size(), st->opt, vs);
    sl::compile(gpu::shader::Stage::kFragment, fsrc.data(), fsrc.size(), st->opt, fs);
    if (!built(vs) || !built(fs)) return false;
    if (fs_replaced) fs.flags |= sl::kShReplaced; // an ARB fragment program reads the vertex outputs
    sl::AttribBinding binds[kPvmSlots] = {{"pos", 0}, {"tc", 1}};
    size_t nb = pix ? 2u : 0u;
    for (uint32_t s = 0; s < kPvmSlots; ++s)
        if (pvm >> s & 1u) binds[nb++] = sl::AttribBinding{kPvmNames[s], kPvmLocs[s]};
    sl::link(vs, fs, nb ? binds : nullptr, nb, p.prg);
    if (!built(p.prg)) return false;
    for (uint32_t s = 0; s < 2; ++s) p.cb[s].append(p.prg.defaults[s].data(), p.prg.defaults[s].size());
    p.units.resize(p.prg.samplers.size());
    alpha_off = sl::kNoSlot;
    for (uint32_t i = 0; i < p.prg.uniforms.size(); ++i) {
        const sl::Uniform& u = p.prg.uniforms[i];
        const char* un = p.prg.str(u.name);
        if (u.builtin) {
            add_builtin(p, i);
        } else if ((u.type == sl::GlType::kSampler1D || u.type == sl::GlType::kSampler2D ||
                    u.type == sl::GlType::kSampler3D || u.type == sl::GlType::kSamplerCube ||
                    u.type == sl::GlType::kSampler2DRect) &&
                   u.sampler < p.units.size()) {
            p.units[u.sampler] = un[0] == 'p' ? kPixImageUnit
                               : un[0] == 'f' && un[6] >= '0' && un[6] <= '9' ? static_cast<uint32_t>(un[6] - '0') : 0u;
        } else if (u.offset[1] != sl::kNoSlot && str_eq(un, cstr_len(un), "ff_alpha_ref")) {
            alpha_off = u.offset[1];
        }
    }
    return true;
}
FfKey ff_fixed_key(uint32_t pvm) {
    GlContext& g = ctx();
    FfKey k{};
    uint32_t units = 0;
    for (uint32_t u = 0; u < fixed_units(g); ++u)
        if (const uint32_t tgt = ff_tex_target(g, u); tgt != kTgtCount) k.unit[u].mode = GL_TEXTURE, k.unit[u].target = tgt, units |= 1u << u;
    k.pvm = pvm, k.state = kFfFixed | fixed_inputs(g, units, pvm);
    return k;
}

void ff_fixed_prog(const FfKey& key, ProgObj& p) {
    using T = gpu::shader::TexTarget;
    constexpr T kTargets[] = {T::k1D, T::k2D, T::k3D, T::kCube, T::kRect}; // by kTgt*
    for (uint32_t loc = 0; loc < kMaxAttribs; ++loc) {
        sl::Attribute a;
        a.location = loc, a.builtin = true;
        if (key.state >> loc & 1u) p.prg.attribs.push(a);
    }
    for (uint32_t u = 0; u < kFfPipeUnits; ++u) {
        if (!key.unit[u].mode) continue;
        sl::SamplerUnit su;
        su.target = kTargets[key.unit[u].target], su.stages = 2, su.unit[1] = static_cast<uint8_t>(u);
        p.prg.samplers.push(su), p.units.push(static_cast<uint8_t>(u));
    }
    p.pvm = key.pvm, p.linked = p.exec = true;
}

void set_alpha_ref(ProgObj& p, uint32_t alpha_off) {
    Vec<uint32_t>& cb = p.cb[1];
    if (alpha_off == sl::kNoSlot || alpha_off >= cb.size()) return;
    const uint32_t nv = fbits(fragment_clamp(ctx()) ? sat(ctx().alpha_ref) : ctx().alpha_ref);
    if (cb[alpha_off] != nv) cb[alpha_off] = nv, ++p.cb_gen[1];
}

ProgObj* ff_resolve_program(uint32_t pix, uint32_t pvm) {
    GlslState* st = S();
    if (!st) return nullptr;
    const bool fixed = hw_fixed(ctx()) && pix != kFfCpu;
    auto state_key = [&] { return fixed ? ff_fixed_key(pvm) : ff_state_key(pix == kFfCpu ? 0u : pix, pvm); };
    // The entry of the last lookup while no fixed-function key state changed
    const uint64_t gen = ctx().sg_gen[sg_index(kSgFf)];
    FfEntry* found = nullptr;
    if (st->ff_valid && st->ff_gen == gen && st->ff_pix == pix && st->ff_pvm == pvm && st->ff_points == st->points &&
        st->ff_entry < st->ff_cache.size()) {
        found = &st->ff_cache[st->ff_entry];
#ifdef GL_STATE_VERIFY
        if (!(state_key() == found->key)) sg_verify_failed("fixed-function key", 0);
#endif
    }
    const FfKey key = found ? FfKey{} : state_key();
    for (size_t i = 0; !found && i < st->ff_cache.size(); ++i) {
        if (st->ff_cache[i].key == key) found = &st->ff_cache[i], st->ff_entry = static_cast<uint32_t>(i);
    }
    if (!found) {
        uint32_t alpha_off = sl::kNoSlot;
        ProgObj* p = make_program([&](ProgObj& made) {
            return fixed ? (ff_fixed_prog(key, made), true) : ff_link(key, pix == kFfCpu ? 0u : pix, pvm, made, alpha_off);
        }, !fixed);
        if (!p) return nullptr;
        if (!st->ff_cache.push(FfEntry{key, p, alpha_off})) {
            release_link(*p);
            gpu::destroy(p);
            return set_err(GL_OUT_OF_MEMORY), nullptr;
        }
        st->ff_entry = static_cast<uint32_t>(st->ff_cache.size() - 1u);
        found = &st->ff_cache[st->ff_entry];
    }
    st->ff_gen = gen, st->ff_pix = pix, st->ff_pvm = pvm, st->ff_points = st->points, st->ff_valid = true;
    ProgObj* p = found->prog;
    set_alpha_ref(*p, found->alpha_off);
    if (!pix && !pvm) st->ff_cur = p;
    return p;
}


void emit_unit_textures() {
    ProgObj* p = ff_resolve_program();
    if (p) refresh_textures(*p), emit_textures(*p);
}

} // namespace glint
