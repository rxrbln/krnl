// NVIDIA Tesla programmable pipeline: shaders, layout/support checks, targets, state, constants, textures and vertices
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "pipe_int.h"

namespace fb::nvt::pipe_int {

// ---- programs ----

// G80 has no gather or LOD query instruction: TG4 samples its footprint texels on a free unit bound to the
// same texture with a nearest filtering sampler, LODQ evaluates the LOD with the sampler state in c[].
// Pre-NVA0 has no seamless cube filtering (Mesa nv50_state.c: TEX_MISC_SEAMLESS_CUBE_MAP is NVA0+): the
// program filters cube maps from the nearest texels of the footprint on a free unit while c[] says seamless.
bool lower_tex(const S::Module& m, Prog& pr, S::Module& out, const char*& err) {
    uint32_t used = 0, gather = 0, cube = 0, shadow = 0;
    bool lodq = false;
    for (const S::Sampler& sp : m.samplers) used |= sp.unit < 32 ? 1u << sp.unit : 0u;
    for (const S::Inst& i : m.code) {
        if (i.op == S::Op::kTg4) gather |= i.unit < 32 ? 1u << i.unit : 0u;
        lodq = lodq || i.op == S::Op::kLodq;
        if (i.target == S::TexTarget::kCube || i.target == S::TexTarget::kShadowCube)
            cube |= i.unit < 32 ? 1u << i.unit : 0u, shadow |= i.target == S::TexTarget::kShadowCube && i.unit < 32 ? 1u << i.unit : 0u;
    }
    const bool seam = S::has_cube_filtering(m);
    auto take = [&](uint32_t& f) {
        f = 0;
        while (f < kHwUnits && (used >> f & 1)) ++f;
        return f < kHwUnits ? (used |= 1u << f, true) : false;
    };
    uint8_t gunit[32] = {}, sunit[32] = {};
    for (uint32_t u = 0, f; u < 32; ++u) {
        if (gather >> u & 1) {
            if (!take(f)) return err = "texture gather needs a free sampler unit", false;
            gunit[u] = static_cast<uint8_t>(f), pr.gather_mask |= 1u << f, pr.gather_src[f] = static_cast<uint8_t>(u);
        }
        if (seam && (cube >> u & 1)) {
            if (!take(f)) return err = "seamless cube map filtering needs a free sampler unit", false;
            sunit[u] = static_cast<uint8_t>(f), pr.seam_mask |= 1u << f, pr.seam_src[f] = static_cast<uint8_t>(u);
            pr.seam_shadow |= (shadow >> u & 1) << f;
        }
    }
    uint32_t b = 0;
    for (const S::ConstBuf& cb : m.cbufs)
        if (cb.binding >= b) b = cb.binding + 1u;
    if ((lodq || seam) && b + 1 >= kCbSlots) return err = "texture LOD query or cube filtering needs a free constant buffer", false;
    if (!S::lower_gather_lodq(m, gunit, static_cast<uint16_t>(b), out, seam ? sunit : nullptr)) return err = "out of memory", false;
    for (const S::ConstBuf& cb : out.cbufs)
        if (cb.binding == b) pr.lodq_cb = b + 1, pr.lodq_units = cb.vec4s / S::kLodqVec4sPerUnit;
    return true;
}

Prog* prog_create(Device& d, const S::Module& in, uint32_t targets, const nv::ImgFmt* img, uint32_t clamp, bool flat) {
    const bool cs = in.stage == S::Stage::kCompute;
    if (cs && !d.accel->cp_ok) return no(d, "compute init"), nullptr;
    Prog* pr = gpu::make<Prog>();
    if (!pr) return no(d, "out of memory"), nullptr;
    if (cs && !in.images.empty() && !img) { // formats come with the bindings: pipe_cp_variant
        pr->stage = in.stage, pr->img_shell = true;
        return pr;
    }
    const char* err = nullptr;
    S::Module low;
    const bool lower = S::has_gather_lodq(in) || S::has_cube_filtering(in);
    bool ok = !lower || lower_tex(in, *pr, low, err);
    const S::Module& m = lower ? low : in;
    G80Options o;
    o.max_local_bytes = kG80LocalMax;
    o.color0_broadcast = pr->color0_all = m.stage == S::Stage::kFragment && m.color0_all;
    o.targets = targets;
    o.flatshade = flat;
    o.clamp_unorm = static_cast<uint8_t>(clamp), o.clamp_snorm = static_cast<uint8_t>(clamp >> 8);
    if (cs) {
        // Striped $r: a register of a warp takes half a 64-word group (envytools mp.xml LOC0), two warps share
        // one, so a block needs ceil(warps / 2) * REG_ALLOC_TEMP groups of 128 (8192 registers, 256 from GT200)
        const uint32_t pairs = (in.local_size[0] * in.local_size[1] * in.local_size[2] + 63) / 64;
        const uint32_t lim = (d.chip->chipset >= 0xa0 ? 256 : 128) / pairs;
        o.max_gprs = lim < o.max_gprs ? lim : o.max_gprs;
    }
    uint8_t map[32];
    bool remap = false;
    if (ok && !nv::map_units(m, map, pr->unit_src, remap)) ok = false, err = "more than 16 sampler units or 32 texture units in a stage";
    o.unit_map = remap ? map : nullptr;
    o.image_fmt = img;
    ok = ok && g80_compile(m, o, pr->p, &err);
    pr->stage = m.stage;
    if (ok && m.stage == S::Stage::kFragment)
        for (const G80Io& v : pr->p.inputs)
            if (!v.flat && m.inputs[v.ir_index].sem == S::Sem::kColor) pr->smooth_color = true;
    for (const S::Io& io : m.stage == S::Stage::kFragment ? m.inputs : m.outputs)
        if (ok && !pr->io.push(io)) ok = false, err = "out of memory";
    for (const S::Io& io : m.inputs)
        if (ok && m.stage == S::Stage::kGeometry && !pr->gp_in.push(io)) ok = false, err = "out of memory";
    pr->gs_in_prim = m.gs_in;
    pr->evictable = true;
    if (ok && !tls_reserve(d, pr->p.local_bytes)) {
        (void)no(d, "no VRAM for the program's local memory", pr->p.local_bytes);
        gpu::destroy(pr);
        return nullptr;
    }
    if (ok && !code_upload(d, *pr)) {
        (void)no(d, "program larger than its code window", static_cast<uint32_t>(pr->p.code.size() * 4));
        gpu::destroy(pr);
        return nullptr;
    }
    if (!ok) {
        if (err) d.log(err);
        (void)no(d, err ? err : "code generator");
        gpu::destroy(pr);
        return nullptr;
    }
    return pr;
}


// Interpolant slots the linkage needs: HPOS, clip distances, back colours, FP input components and the point size.
bool linkage_fits(const Prog& vp, const Prog& fp, bool two_side) {
    uint32_t n = 4 + (vp.p.clip_mask || vp.p.cull_mask ? 8 : 0) + (vp.p.point_size ? 1 : 0);
    for (size_t i = 0; i < fp.p.inputs.size(); ++i) {
        const G80Io& in = fp.p.inputs[i];
        const uint32_t k = __builtin_popcount(in.mask);
        const bool color = two_side && in.ir_index < fp.io.size() && fp.io[in.ir_index].sem == S::Sem::kColor;
        n += color ? 2 * k : k;
    }
    return n <= kLinkSlots;
}

Prog* null_fs(Device& d) {
    PipeCtx& c = ctx(d);
    if (!c.null_fs) {
        S::Module m;
        m.stage = S::Stage::kFragment;
        m.emit(S::Op::kRet);
        if (!m.failed()) c.null_fs = prog_create(d, m);
    }
    return c.null_fs;
}

Prog* clear_vp(Device& d) {
    PipeCtx& c = ctx(d);
    if (!c.clear_vp) {
        S::Module m;
        m.stage = S::Stage::kVertex;
        const uint32_t pos = m.input(S::Sem::kGeneric, 0, S::Interp::kSmooth, 0x3);
        const uint32_t out = m.output(S::Sem::kPosition);
        const uint32_t k = m.imm_f(0.0f, 1.0f, 0.0f, 0.0f);
        m.emit(S::Op::kMov, S::odst(out, 0x3), S::isrc(pos));
        m.emit(S::Op::kMov, S::odst(out, 0xc), S::msrc(k, S::swz(0, 0, 0, 1)));
        if (!m.failed()) c.clear_vp = prog_create(d, m);
    }
    return c.clear_vp;
}

// Conversion blits: one triangle over the viewport from the vertex id, (-1,-1) (3,-1) (-1,3)
Prog* blit_vp(Device& d) {
    PipeCtx& c = ctx(d);
    if (!c.blit_vp) {
        S::Module m;
        m.stage = S::Stage::kVertex;
        const uint32_t id = m.input(S::Sem::kVertexId, 0, S::Interp::kFlat, 0x1);
        const uint32_t out = m.output(S::Sem::kPosition);
        const uint32_t k = m.imm_u(1, 2, 1, 0), f = m.imm_f(4.0f, -1.0f, 0.0f, 1.0f), r = m.temp();
        m.emit(S::Op::kAnd, S::rdst(r, 0x3), S::isrc(id, S::swz_rep(0)), S::msrc(k)); // id & 1, id & 2
        m.emit(S::Op::kShl, S::rdst(r, 0x2), S::rsrc(r), S::msrc(k, S::swz_rep(2)));  // (id & 2) << 1 = 4 or 0
        m.emit(S::Op::kShl, S::rdst(r, 0x1), S::rsrc(r), S::msrc(k, S::swz_rep(1)));  // (id & 1) << 2
        m.emit(S::Op::kI2F, S::rdst(r, 0x3), S::rsrc(r));
        m.emit(S::Op::kAdd, S::odst(out, 0x3), S::rsrc(r), S::msrc(f, S::swz_rep(1)));
        m.emit(S::Op::kMov, S::odst(out, 0xc), S::msrc(f, S::swz(0, 0, 2, 3)));
        if (!m.failed()) c.blit_vp = prog_create(d, m);
    }
    return c.blit_vp;
}

// Samples unit 0 with unnormalized coordinates: source = window position * c0.xy + c0.zw
Prog* blit_fp(Device& d) {
    PipeCtx& c = ctx(d);
    if (!c.blit_fp) {
        S::Module m;
        m.stage = S::Stage::kFragment;
        const uint32_t pos = m.input(S::Sem::kFragCoord, 0, S::Interp::kNoPerspective, 0x3);
        const uint32_t out = m.output(S::Sem::kColor, 0);
        m.cbuf(0, 1);
        m.sampler(0, S::TexTarget::k2D);
        const uint32_t r = m.temp();
        m.emit(S::Op::kMad, S::rdst(r, 0x3), S::isrc(pos), S::csrc(0, 0), S::csrc(0, 0, S::swz(2, 3, 2, 3)));
        S::Inst& in = m.emit(S::Op::kTex, S::odst(out), S::rsrc(r, S::swz(0, 1, 1, 1)));
        in.unit = 0, in.target = S::TexTarget::k2D;
        if (!m.failed()) c.blit_fp = prog_create(d, m);
    }
    return c.blit_fp;
}

// Depth blits (Mesa nv50_blitter_make_fp Z24S8 / ZS modes): depth from unit 0 in the source's zeta format, stencil
// from unit 1 through a kSwzStencil view, packed into the colour view of the destination format f (zs_view, or
// zs_rt_view in place: Z32_FLOAT as its float)
Prog* zs_fp(Device& d, PipeFmt f, bool stencil, bool inplace) {
    const uint32_t k = f == PipeFmt::kZ24UnormS8Uint ? 0u : f == PipeFmt::kZ32Float ? (inplace ? 4u : 1u) :
                       f == PipeFmt::kZ16Unorm ? 3u : 2u;
    const bool st = stencil && (k == 0 || k == 2);
    PipeCtx& c = ctx(d);
    Prog*& p = c.zs_fp[k * 2 + st];
    if (!p) {
        S::Module m;
        m.stage = S::Stage::kFragment;
        const uint32_t pos = m.input(S::Sem::kFragCoord, 0, S::Interp::kNoPerspective, 0x3);
        const uint32_t out = m.output(S::Sem::kColor, 0);
        m.cbuf(0, 1);
        m.sampler(0, S::TexTarget::k2D);
        if (st) m.sampler(1, S::TexTarget::k2D);
        const uint32_t r = m.temp(), t = m.temp(), w = m.temp();
        m.emit(S::Op::kMad, S::rdst(r, 0x3), S::isrc(pos), S::csrc(0, 0), S::csrc(0, 0, S::swz(2, 3, 2, 3)));
        S::Inst& tz = m.emit(S::Op::kTex, S::rdst(t, 0x1), S::rsrc(r, S::swz(0, 1, 1, 1)));
        tz.unit = 0, tz.target = S::TexTarget::k2D;
        if (st) {
            S::Inst& ts = m.emit(S::Op::kTex, S::rdst(t, 0x2), S::rsrc(r, S::swz(0, 1, 1, 1)));
            ts.unit = 1, ts.target = S::TexTarget::k2D;
        } else {
            m.emit(S::Op::kMov, S::rdst(t, 0x2), S::msrc(m.imm_u(0, 0, 0, 0)));
        }
        if (k == 2 || k == 4) { // the words of Z32F_S8X24, the Z32F float
            m.emit(S::Op::kMov, S::odst(out, k == 2 ? 0x3 : 0x1), S::rsrc(t));
        } else {
            const uint32_t sh = m.imm_u(0, 8, 16, 24), ff = m.imm_u(0xff, 0, 0, 0);
            const uint32_t kf = m.imm_f(16777215.0f, 65535.0f, 1.0f / 255.0f, 0.0f);
            if (k != 1) { // unorm24 / unorm16 depth rounded to nearest (z * max + 0.5 would round 1.0 up past max)
                m.emit(S::Op::kMul, S::rdst(w, 0x1), S::rsrc(t, S::swz_rep(0)), S::msrc(kf, S::swz_rep(k == 3 ? 1 : 0)));
                m.emit(S::Op::kRound, S::rdst(w, 0x1), S::rsrc(w, S::swz_rep(0)));
                m.emit(S::Op::kF2U, S::rdst(w, 0x1), S::rsrc(w, S::swz_rep(0)));
            } else {
                m.emit(S::Op::kMov, S::rdst(w, 0x1), S::rsrc(t, S::swz_rep(0)));
            }
            if (k == 0) { // stencil in the top byte
                m.emit(S::Op::kShl, S::rdst(t, 0x2), S::rsrc(t, S::swz_rep(1)), S::msrc(sh, S::swz_rep(3)));
                m.emit(S::Op::kOr, S::rdst(w, 0x1), S::rsrc(w, S::swz_rep(0)), S::rsrc(t, S::swz_rep(1)));
            }
            m.emit(S::Op::kUShr, S::rdst(w), S::rsrc(w, S::swz_rep(0)), S::msrc(sh));
            m.emit(S::Op::kAnd, S::rdst(w), S::rsrc(w), S::msrc(ff, S::swz_rep(0)));
            m.emit(S::Op::kU2F, S::rdst(w), S::rsrc(w));
            m.emit(S::Op::kMul, S::odst(out), S::rsrc(w), S::msrc(kf, S::swz_rep(2)));
        }
        if (!m.failed()) p = prog_create(d, m);
    }
    return p;
}

uint32_t src_unit(const Prog& p, uint32_t u) {
    return p.gather_mask >> u & 1 ? p.gather_src[u] : p.seam_mask >> u & 1 ? p.seam_src[u] : p.unit_src[u];
}

// Binding hardware unit u of stage s samples: a gather unit has its source unit's texture with the nearest
// filtering sampler.
const P::TexBinding& unit_binding(const P::State& st, const Prog& p, uint32_t s, uint32_t u, P::TexBinding& tmp) {
    if (p.seam_mask >> u & 1) {
        const P::TexBinding& src = st.tex[kPipeStage[s]][p.seam_src[u]];
        const bool sh = p.seam_shadow >> u & 1;
        tmp.tex = P::seam_texture(src.tex, sh), tmp.samp = P::seam_sampler(src.samp);
        return tmp;
    }
    if (!(p.gather_mask >> u & 1)) {
        const uint32_t src = p.unit_src[u];
        const P::TexBinding& tb = st.tex[kPipeStage[s]][src];
        if (src >= p.borders.size() || !p.borders[src].wrap) return tb;
        tmp = tb;
        for (auto& w : tmp.samp.wrap)
            if (w == abi::PipeWrap::kClampToBorder) w = abi::PipeWrap::kClampToEdge;
        return tmp;
    }
    const P::TexBinding& src = st.tex[kPipeStage[s]][p.gather_src[u]];
    tmp.tex = src.tex, tmp.samp = P::gather_sampler(src.samp);
    return tmp;
}

// The fragment program of a draw: gl_FragColor programs are compiled per render target count.
// Uploads a program evicted from its code window again; START_ID is emitted anew after any eviction.
bool resident(Device& d, const Prog* p) {
    if (!p) return false;
    Prog& pr = *const_cast<Prog*>(p);
    if (!pr.bytes && !code_upload(d, pr)) return false;
    PipeCtx& c = ctx(d);
    if (c.code_epoch != d.accel->code_epoch) c.code_epoch = d.accel->code_epoch, c.last_vp = c.last_fp = c.last_gp = nullptr;
    return true;
}

// GT218 returns zero for integer border samples. Select the swizzled integer bits in the shader instead.
uint32_t border_units(const Prog& fp, const P::State& st) {
    uint32_t units = 0;
    for (uint32_t m = fp.p.tex_mask; m; m &= m - 1) {
        const uint32_t u = src_unit(fp, __builtin_ctz(m));
        const P::TexBinding& tb = st.tex[P::kStageFs][u];
        if (!tb.tex.stencil && !P::fmt_is_integer(tb.tex.fmt)) continue;
        for (auto w : tb.samp.wrap)
            if (w == abi::PipeWrap::kClampToBorder) units |= 1u << u;
    }
    return units;
}

// Cache fragment programs by output clamps, target count, line coverage, colour interpolation and borders.
Prog* fp_variant(Device& d, const P::State& st, uint32_t clamp, bool aa, bool flat, uint32_t units) {
    Prog* fp = st.fs ? prog(st.fs) : nullptr;
    if (!fp || !st.fs_ir) return nullptr;
    const uint32_t targets = fp->color0_all && st.ncolor > 1 ? st.ncolor : 1;
    const uint32_t key = clamp | targets << 16 | (aa ? kVariantLineAa : 0u) | (flat ? kVariantFlat : 0u);
    const uint32_t count = units ? 32u - __builtin_clz(units) : 0u;
    S::TexBorder borders[P::kMaxUnits];
    for (uint32_t m = units; m; m &= m - 1) {
        const uint32_t u = __builtin_ctz(m);
        const P::TexBinding& tb = st.tex[P::kStageFs][u];
        S::TexBorder& border = borders[u];
        for (uint32_t k = 0; k < 3; ++k)
            if (tb.samp.wrap[k] == abi::PipeWrap::kClampToBorder) border.wrap |= static_cast<uint8_t>(1u << k);
        const uint32_t n = tb.tex.stencil ? 1 : P::fmt_info(tb.tex.fmt).comps;
        for (uint32_t c = 0; c < 4; ++c) {
            const uint32_t s = tb.tex.swizzle[c];
            border.color[c] = s < n ? fu(tb.samp.border[s]) : s == abi::kPipeSwzA || s == abi::kPipeSwz1;
        }
    }
    Prog** replace = nullptr;
    for (Prog*& v : fp->variants) {
        if (v->variant_key != key || v->borders.empty() != !count) continue;
        uint32_t u = 0;
        while (u < count && u < v->borders.size() && v->borders[u] == borders[u]) ++u;
        if (u == count && u == v->borders.size()) return v;
        replace = &v; // changing the border colour must not grow the cache without bound
    }
    S::Module lm, bm;
    uint16_t b = 0;
    if (aa && !line_aa_fs(*st.fs_ir, lm, &b)) return no(d, "line coverage program"), nullptr;
    const S::Module& from = aa ? lm : *st.fs_ir;
    if (count && !S::int_tex_borders(from, borders, count, bm)) return no(d, "integer border program"), nullptr;
    Prog* v = prog_create(d, count ? bm : from, targets, nullptr, clamp, flat);
    if (!v) return nullptr;
    v->variant_key = key, v->color0_all = false, v->line_cb = aa ? b + 1u : 0u;
    if (!v->borders.resize(count) || (!replace && !fp->variants.push(v))) {
        code_free(d, *v);
        gpu::destroy(v);
        return nullptr;
    }
    for (uint32_t u = 0; u < count; ++u) v->borders[u] = borders[u];
    if (replace) {
        PipeCtx& c = ctx(d);
        if (c.last_fp == *replace) c.last_fp = nullptr;
        code_free(d, **replace);
        gpu::destroy(*replace);
        *replace = v;
    }
    return v;
}

const Prog* fp_for(Device& d, const P::State& st) {
    if (!st.fs) return null_fs(d);
    Prog* fp = prog(st.fs);
    const PipeCtx& c = ctx(d);
    // SHADE_MODEL selects the provoking vertex, but a perspective INTERP still multiplies its colour by W.
    // Compile flat colour loads while leaving texture coordinates perspective-correct.
    const bool flat = fp->smooth_color && (st.rs.flags & abi::kPipeRsFlatShade);
    const uint32_t units = d.chipset == 0xa8 ? border_units(*fp, st) : 0;
    if (c.fp_clamp || c.fp_aa || flat || units) return fp_variant(d, st, c.fp_clamp, c.fp_aa, flat, units);
    if (!fp->color0_all || st.ncolor < 2 || st.ncolor > P::kMaxTargets) return fp;
    Prog*& v = fp->bcast[st.ncolor - 1];
    if (!v && st.fs_ir) v = prog_create(d, *st.fs_ir, st.ncolor);
    return v;
}

// ---- support checks: everything else runs in software ----

// Colour copies count 4-byte texels: the pitch holds whole pixels and whole 4-byte texels.
bool pitch_surf_ok(const Device& d, const P::Surface& s) {
    const uint32_t b = P::fmt_info(s.fmt).bytes;
    return in_fb(d, s.mem.vram, s.mem.size) && b && s.pitch && !(s.pitch & 3) && !(s.pitch % b) && s.pitch / b >= s.width &&
           s.width && s.height && s.width <= 8192 && s.pitch / 4 <= 8192 && s.height <= 8192 && uint64_t{s.pitch} * s.height <= s.mem.size;
}

// Linear render targets and their 2D copies need 64-byte pitches and 256-byte bases (DATA_ERROR otherwise).
bool pitch_aligned(const Device& d, const P::Surface& s) { return !(s.pitch & 63) && !((d.scanout_vram + s.mem.vram) & 0xff); }

// Zeta format of a depth format, kZetaFmtNone for others
uint8_t zeta_fmt(PipeFmt f) {
    return f == PipeFmt::kZ24UnormS8Uint ? kZetaFmtZ24S8 : f == PipeFmt::kZ32Float ? kZetaFmtZ32 :
           f == PipeFmt::kZ32FloatS8X24Uint ? kZetaFmtZ32S8 : kZetaFmtNone;
}

// Colour view of the texels of a depth format, for copies within that format through colour copies and pitch
// surfaces; bytes copy exactly through UNORM8 channels, the depth and stencil words of Z32_FLOAT_S8X24 as integers.
// kNone without one.
PipeFmt zs_view(PipeFmt f) {
    if (f == PipeFmt::kZ24UnormS8Uint || f == PipeFmt::kZ32Float) return PipeFmt::kR8G8B8A8Unorm;
    if (f == PipeFmt::kZ32FloatS8X24Uint) return PipeFmt::kR32G32Uint;
    return f == PipeFmt::kZ16Unorm ? PipeFmt::kR8G8Unorm : PipeFmt::kNone;
}
// Colour view of a depth format drawn in place in its zeta storage type (Mesa nv50_blit_zeta_to_colour_format): PROP
// traps RT_STORAGE_TYPE_MISMATCH for RG32UI in Z32_S8_X24 pages (G86), Z32 and Z32_S8_X24 take float formats
PipeFmt zs_rt_view(PipeFmt f) {
    if (f == PipeFmt::kZ32Float) return PipeFmt::kR32Float;
    return f == PipeFmt::kZ32FloatS8X24Uint ? PipeFmt::kR32G32Float : zs_view(f);
}
// Format a colour target draws in: depth formats bound as colour targets by the depth blits (in place in their zeta
// storage type, as Mesa nv50_blit_set_dst) take their colour view
// Colour BOs in the driver layout (ColorSurf::tiling): kTiled | tile mode, one block-linear level

PipeFmt rt_view(PipeFmt f) { return P::fmt_info(f).kind == P::kDepth ? zs_rt_view(f) : f; }

// Pitch targets may draw through the colour copies, which hold raw bytes in 4-byte texels (unaligned pitches, depth),
// 16-byte texels in BLOCKLINEAR_128 storage. Driver-layout slices are drawn in place, 16-byte ones through the
// BLOCKLINEAR_128 window (native_base).
bool colour_ok(const Device& d, const P::Surface& s) {
    const uint32_t bytes = P::fmt_info(s.fmt).bytes;
    if (!nv::g80::rt_fmt(rt_view(s.fmt)) || (rt_view(s.fmt) != s.fmt && s.samples < 2 && !placed(s)))
        return no(d, "colour target format", ev(s.fmt));
    if (s.samples > 1) return ms_vram(d, s) != ~0ull || no(d, "multisampled colour target");
    if (placed(s)) return native_slice_va(d, s) || no(d, "colour target in a driver layout");
    if (bytes == 4) return pitch_surf_ok(d, s) || no(d, "colour target pitch");
    return (in_fb(d, s.mem.vram, s.mem.size) && s.width && s.height && s.width <= 8192 && s.height <= 8192 &&
            !(s.pitch % bytes) && s.pitch / bytes >= s.width && uint64_t{s.pitch} * s.height <= s.mem.size) ||
           no(d, "colour target pitch");
}

// ---- driver layout (pipe_tex_size): block-linear levels in the texture's own storage, laid out as Mesa
// nv50_miptree_init_layout_tiled with GOB depth 1: 3D slices lie one slice size apart within their level.


BlDims bl_dims(const P::Texture& t) {
    if (t.driver_zs) return {t.width, t.height, 1, 1, P::fmt_info(t.fmt).bytes, false};
    if (t.tiling) return {t.width, t.height, 1, 1, P::fmt_info(t.fmt).bytes, false, t.tiling & 0xff};
    return {t.width, t.height, t.depth, t.levels, P::fmt_info(t.fmt).bytes, t.target == abi::PipeTexTarget::k3D};
}
BlDims bl_dims(const P::Surface& s) {
    if (s.driver_zs) return {s.width, s.height, 1, 1, P::fmt_info(s.fmt).bytes, false};
    if (s.tiling) return {s.width, s.height, 1, 1, P::fmt_info(s.fmt).bytes, false, s.tiling & 0xff};
    return {s.tex_width, s.tex_height, s.depth, s.levels, P::fmt_info(s.fmt).bytes, s.target == abi::PipeTexTarget::k3D};
}

// GOB height of a level of ny rows (nv50_tex_choose_tile_dims): the hardware halves it while half covers the level
uint32_t bl_tile(uint32_t ny) {
    ny *= 2;
    return ny > 64 ? 0x40u : ny > 32 ? 0x30u : ny > 16 ? 0x20u : ny > 8 ? 0x10u : 0u;
}

BlLevel bl_level(const BlDims& b, uint32_t level) {
    BlLevel o;
    for (uint32_t l = 0;; ++l) {
        o.tile = l || b.tile0 == ~0u ? bl_tile(mip(b.h, l)) : b.tile0, o.pitch = bl_align(mip(b.w, l) * b.bpp, 64);
        o.rows = bl_align(mip(b.h, l), bl_tile_rows(o.tile)), o.slice = uint64_t{o.pitch} * o.rows;
        if (l == level) return o;
        o.off += o.slice * (b.d3 ? mip(b.depth, l) : 1);
    }
}

// Layers hold whole chains, aligned to the block size of level 0
uint64_t bl_layer_stride(const BlDims& b) {
    const uint64_t chain = bl_level(b, b.levels).off, a = 64u * bl_tile_rows(bl_tile(b.h));
    return b.d3 || b.depth <= 1 ? chain : (chain + a - 1) / a * a;
}
uint64_t bl_size(const BlDims& b) { return bl_layer_stride(b) * (b.d3 ? 1 : b.depth); }

// Start of slice or layer z of a level
uint64_t bl_offset(const BlDims& b, uint32_t level, uint32_t z, BlLevel& lv) {
    lv = bl_level(b, level);
    return b.d3 ? lv.off + z * lv.slice : z * bl_layer_stride(b) + lv.off;
}

bool layered_target(abi::PipeTexTarget t) {
    using T = abi::PipeTexTarget;
    return t == T::k1DArray || t == T::k2DArray || t == T::kCube || t == T::kCubeArray;
}

// Uncompressed colour textures of a raw 2D copy format, depth formats with a zeta storage type
bool native_fmt(const P::Texture& t) {
    const P::FmtInfo& fi = P::fmt_info(t.fmt);
    return t.samples == 1 && !fi.compressed && (fi.kind != P::kDepth || zeta_fmt(t.fmt) != kZetaFmtNone) && tex_fmt(t.fmt).size && raw_2d_fmt(fi.bytes) &&
           t.width && t.width <= 8192 && t.height <= 8192 && t.depth && t.depth <= 2048 && t.levels <= abi::kMaxTexLevels;
}

// New textures in the driver layout: 3D ones always, the others with tiling on. Storage images stay pitch, the compute
// programs address them so. TICs of the G80 class cannot start at a level of a layered chain.
bool native_ok(const Device& d, const P::Texture& t) {
    using T = abi::PipeTexTarget;
    if (!native_fmt(t) || (t.use & abi::kTexUseStorage)) return false;
    return t.target == T::k3D || (d.tiling && (t.target == T::k1D || t.target == T::k2D || t.target == T::kRect ||
                                               (layered_target(t.target) && d.chip->cls_3d > 0x5097)));
}


BlSlice native_slice(const Device& d, const P::Surface& s) {
    BlSlice o;
    const BlDims b = bl_dims(s);
    const uint32_t slices = b.d3 ? mip(b.depth, s.level) : b.depth;
    if (!placed(s) || !in_fb(d, s.mem.vram, s.mem.size) || ((d.scanout_vram + s.mem.vram) & 0xff) || !s.width || !s.height ||
        s.width > 8192 || s.height > 8192 || !b.w || b.w > 8192 || b.h > 8192 || s.level >= b.levels ||
        b.levels > abi::kMaxTexLevels || s.layer >= slices || bl_size(b) > s.mem.size)
        return o;
    BlLevel lv;
    o.off = bl_offset(b, s.level, s.layer, lv);
    o.stride = b.d3 ? lv.slice : bl_layer_stride(b), o.pitch = lv.pitch, o.rows = lv.rows, o.tile = lv.tile;
    o.va = bl_base(s.fmt) + d.scanout_vram + s.mem.vram + o.off;
    return o;
}
uint64_t native_slice_va(const Device& d, const P::Surface& s) { return native_slice(d, s).va; }

// ---- multisampled surfaces (pipe_tex_size): a block-linear image of (w << sx) x (h << sy) samples per layer;
// sample i of pixel (x, y) is ((x << sx) + i % (1 << sx), (y << sy) + i >> sx) (envytools g80-surface MS2/4/8)

bool ms_shape(uint32_t samples, MsShape& m) {
    m = samples == 2 ? MsShape{1, 0, 1} : samples == 4 ? MsShape{1, 1, 2} : samples == 8 ? MsShape{2, 1, 3} : MsShape{0, 0, 0};
    return m.mode != 0;
}

// Storage type (Mesa nv50_mt_choose_storage_type, uncompressed): zeta kinds per sample count; colour MS4/MS8 types
// for 32 and 64-bit texels, BLOCKLINEAR_128 for 16-byte ones up to MS4, BLOCKLINEAR otherwise. 0: not here.
uint32_t ms_kind(PipeFmt f, uint32_t samples) {
    const uint32_t ms = static_cast<uint32_t>(__builtin_ctz(samples));
    if (f == PipeFmt::kZ24UnormS8Uint) return kKindZ24S8 + ms;
    if (f == PipeFmt::kZ32Float) return kKindZ32 + ms;
    if (f == PipeFmt::kZ32FloatS8X24Uint) return kKindZ32S8 + ms;
    const uint32_t bytes = P::fmt_info(f).bytes;
    if (P::fmt_info(f).kind == P::kDepth || !nv::g80::rt_fmt(f)) return 0;
    if (bytes == 16) return ms < 3 ? kKindBlockLinear128 : 0;
    if (ms < 2 || bytes < 4) return kKindBlockLinear;
    return (bytes == 4 ? 0x78u : 0x7cu) + (ms - 2);
}

uint64_t ms_layer_bytes(PipeFmt f, uint32_t w, uint32_t h, const MsShape& m) {
    return mip_level_bytes(w << m.sx, h << m.sy, P::fmt_info(f).bytes, 0);
}

bool ms_tex_ok(uint32_t w, uint32_t h, PipeFmt f, uint32_t samples) {
    MsShape m;
    return ms_shape(samples, m) && ms_kind(f, samples) && w && h && (w << m.sx) <= 8192 && (h << m.sy) <= 8192;
}

uint64_t ms_size_of(const P::Texture& t) {
    MsShape m;
    (void)ms_shape(t.samples, m);
    return ms_layer_bytes(t.fmt, t.width, t.height, m) * t.depth;
}

// VRAM of layer s.layer of a multisampled driver-layout surface, ~0 if it does not fit
uint64_t ms_vram(const Device& d, const P::Surface& s) {
    MsShape m;
    if (s.pitch || !ms_shape(s.samples, m) || !ms_kind(s.fmt, s.samples) || s.width != s.tex_width ||
        s.height != s.tex_height || s.layer >= s.depth || !in_fb(d, s.mem.vram, s.mem.size) ||
        ((d.scanout_vram + s.mem.vram) & 0xff))
        return ~0ull;
    const uint64_t lb = ms_layer_bytes(s.fmt, s.width, s.height, m);
    if (lb * (s.layer + 1) > s.mem.size) return ~0ull;
    return d.scanout_vram + s.mem.vram + lb * s.layer;
}

// Bytes between the layers of a layered target drawn in place (multisampled or in the driver layout), 0 if they do
// not all fit its storage
uint64_t inplace_stride(const Device& d, const P::Surface& s) {
    MsShape m;
    if (s.layers <= 1) return 0;
    if (ms_shape(s.samples, m)) {
        const uint64_t lb = ms_layer_bytes(s.fmt, s.width, s.height, m);
        return uint64_t{s.layer} + s.layers <= s.depth && lb * (s.layer + s.layers) <= s.mem.size ? lb : 0;
    }
    const BlSlice o = native_slice(d, s);
    const BlDims b = bl_dims(s);
    const uint32_t slices = b.d3 ? mip(b.depth, s.level) : b.depth;
    return o.va && uint64_t{s.layer} + s.layers <= slices ? o.stride : 0;
}

// Layers of a target fit its memory: pitch targets layer_stride apart (one block-linear copy of them all)
bool layers_ok(const Device& d, const P::Surface& s) {
    if (s.layers <= 1) return true;
    if (placed(s)) return inplace_stride(d, s) != 0;
    return s.layer_stride >= uint64_t{s.pitch} * s.height && !(s.layer_stride & 3) &&
           s.layer_stride * (s.layers - 1) + uint64_t{s.pitch} * s.height <= s.mem.size && in_fb(d, s.mem.vram, s.mem.size);
}

// Channel VM address of VRAM 0 in the view of a storage type, 0 if unmapped
uint64_t kind_base(Device& d, uint32_t kind) {
    return kind == kKindBlockLinear ? kVmColorBase : kind == kKindBlockLinear128 ? kVmColor128Base : vm_view(d, kind);
}

// Channel VM address of the layer in the view of its storage type, 0 if unmapped
uint64_t ms_va(Device& d, const P::Surface& s) {
    const uint64_t v = ms_vram(d, s);
    if (v == ~0ull) return 0;
    const uint64_t base = kind_base(d, ms_kind(s.fmt, s.samples));
    return base ? base + v : 0;
}

bool zs_ok(const Device& d, const P::Surface& s) {
    if (s.fmt != PipeFmt::kZ24UnormS8Uint && s.fmt != PipeFmt::kZ32Float && s.fmt != PipeFmt::kZ32FloatS8X24Uint)
        return no(d, "depth target format", ev(s.fmt));
    if (s.samples > 1) return ms_vram(d, s) != ~0ull || no(d, "multisampled depth target");
    if (placed(s)) return native_slice_va(d, s) || no(d, "depth target in a driver layout");
    return pitch_surf_ok(d, s) || no(d, "depth target pitch or size");
}

// Unbound (kPipeNone) colour targets become null render targets; bound ones may not share memory.
bool targets_ok(const Device& d, const P::State& st) {
    if (st.ncolor > P::kMaxTargets) return no(d, "colour targets", st.ncolor);
    for (uint32_t i = 0; i < st.ncolor; ++i) {
        const P::Surface& s = st.color[i];
        if (!s.valid()) continue;
        if (!colour_ok(d, s)) return false;
        for (uint32_t j = 0; j < i; ++j) {
            const P::Surface& o = st.color[j];
            if (!o.valid()) continue;
            // slices of one native 3D texture share its memory but not their texels
            if (placed(s) && placed(o) && s.mem.vram == o.mem.vram ? (s.samples > 1 ? ms_vram(d, s) == ms_vram(d, o)
                                                                                  : native_slice_va(d, s) == native_slice_va(d, o))
                                                                  : overlaps(s.mem.vram, s.mem.size, o.mem.vram, o.mem.size))
                return no(d, "overlapping colour targets");
        }
    }
    return !st.zs.valid() || zs_ok(d, st.zs);
}

uint32_t valid_targets(const P::State& st) {
    uint32_t m = 0;
    for (uint32_t i = 0; i < st.ncolor && i < P::kMaxTargets; ++i) m |= st.color[i].valid() ? 1u << i : 0u;
    return m;
}
// Bound targets, then integer ones from bit 16: those change the blend enables
uint32_t blend_targets(const P::State& st) {
    uint32_t m = valid_targets(st);
    for (uint32_t i = 0; i < st.ncolor && i < P::kMaxTargets; ++i) m |= P::fmt_is_integer(rt_view(st.color[i].fmt)) ? 1u << (16 + i) : 0u;
    return m;
}

// Factors of a second colour the program does not deliver are undefined in the APIs: no blending
bool dual_missing(const P::State& st, uint32_t i) {
    return st.blend[i].dual_source() && (i || !st.fs || !prog(st.fs)->p.dual_source);
}
// Integer targets do not blend (GL 4.6 section 17.3.6)
bool blends(const P::State& st, uint32_t i) {
    return st.color[i].valid() && st.blend[i].enable && !P::fmt_is_integer(rt_view(st.color[i].fmt)) && !dual_missing(st, i);
}

// Colour target format without alpha over the same texels (G80_SURFACE_FORMAT_*X*, Mesa nv50_formats.c): blending
// reads destination alpha as 1. 0 without one.
uint32_t x_fmt(uint32_t rt) {
    switch (rt) {
    case 0xcf: return 0xe6; // BGRX8_UNORM
    case 0xd5: return 0xf9; // RGBX8_UNORM
    case 0xd0: return 0xe7; // BGRX8_SRGB
    case 0xd6: return 0xfa; // RGBX8_SRGB
    case 0xca: return 0xce; // RGBX16_FLOAT
    case 0xc0: return 0xc3; // RGBX32_FLOAT
    default: return 0;
    }
}

// Destination alpha factors as a target without alpha reads them (as the GL layer folds them for such formats)
abi::PipeBlendFactor fold_dst_alpha(abi::PipeBlendFactor f) {
    using F = abi::PipeBlendFactor;
    return f == F::kDstAlpha ? F::kOne : f == F::kOneMinusDstAlpha || f == F::kSrcAlphaSaturate ? F::kZero : f;
}

bool same_fn(const P::Blend& a, const P::Blend& b, bool fold) {
    auto f = [fold](abi::PipeBlendFactor v) { return fold ? fold_dst_alpha(v) : v; };
    return a.eq_rgb == b.eq_rgb && a.eq_a == b.eq_a && b.src_rgb == f(a.src_rgb) && b.dst_rgb == f(a.dst_rgb) &&
           b.src_a == f(a.src_a) && b.dst_a == f(a.dst_a);
}

// G80 blends with one function (BLEND_INDEPENDENT is NVA3+, Mesa nv50_state.c) but enables per target: bound
// targets that blend must agree on the function. Targets whose alpha writes are masked may instead carry it with
// destination alpha folded to 1 (alpha-less formats): xmask marks them for their X format. Returns the function,
// else nullptr; target 0's state without blending targets.
const P::Blend* common_blend(const P::State& st, uint32_t* xmask) {
    for (uint32_t j = 0; j < st.ncolor; ++j) {
        if (!blends(st, j)) continue;
        const P::Blend& f = st.blend[j];
        uint32_t xm = 0;
        bool ok = true;
        for (uint32_t i = 0; ok && i < st.ncolor; ++i) {
            if (!blends(st, i) || same_fn(f, st.blend[i], false)) continue;
            ok = !(st.blend[i].color_mask & 8) && x_fmt(nv::g80::rt_fmt(rt_view(st.color[i].fmt))) && same_fn(f, st.blend[i], true);
            xm |= 1u << i;
        }
        if (!ok) continue;
        if (xmask) *xmask = xm;
        return &f;
    }
    if (xmask) *xmask = 0;
    for (uint32_t i = 0; i < st.ncolor; ++i)
        if (blends(st, i)) return nullptr;
    return &st.blend[0];
}

uint32_t tex_slices(const P::Texture& t, uint32_t l) { return t.target == abi::PipeTexTarget::k3D ? mip(t.depth, l) : 1; }
bool tex_array(const P::Texture& t) {
    return t.target == abi::PipeTexTarget::k1DArray || t.target == abi::PipeTexTarget::k2DArray;
}
// Images per level in the linear copy: the six faces of a cube map or the array layers of the view, else the 3D slices
uint32_t tex_layers(const P::Texture& t) {
    return t.target == abi::PipeTexTarget::kCube || tex_array(t) ? P::view_layers(t) : 1;
}
// Offset of level l of the view's first layer
uint64_t tex_off(const P::Texture& t, uint32_t l) {
    return P::linear_offset(t, l, t.target == abi::PipeTexTarget::k3D ? 0 : t.first_layer);
}

// Level sampled: the base level, unless the sampler would reach smaller levels.
// copy: the draw samples a block-linear copy of levels [level, level + levels) (mip_chain), for mip chains,
// 1D, 3D, cube and array textures (pitch TICs are TWO_D_NO_MIPMAP only, Mesa nv50_create_texture_view), depth
// textures and for levels a linear TIC cannot address (pitch not a multiple of 64 bytes, base not 256-byte aligned).
// all_levels: texel fetches and size queries address levels by number, whatever the sampler's mipmap filter.
bool tex_ok(const Device& d, const P::TexBinding& tb, uint32_t& level, uint32_t& levels, bool& copy, bool all_levels) {
    const P::Texture& t = tb.tex;
    const P::FmtInfo& fi = P::fmt_info(t.fmt);
    const bool depth = fi.kind == P::kDepth;
    if (!tex_fmt(t.fmt).size) return no(d, "texture format", ev(t.fmt));
    if (tb.samp.compare != abi::kPipeNone && !depth) return no(d, "depth compare on a colour texture", ev(t.fmt));
    if (t.samples > 1) { // the image of its samples: a rectangle (resolves, ms_blit) or fetched by sample (k2DMS)
        using T = abi::PipeTexTarget;
        level = 0, levels = 1, copy = true;
        const uint32_t n = t.target == T::k2DMSArray ? P::view_layers(t) : 1;
        return (t.driver_layout && (t.target == T::kRect || t.target == T::k2DMS || t.target == T::k2DMSArray) &&
                ms_tex_ok(t.width, t.height, t.fmt, t.samples) && n && n <= 512 && t.first_layer + n <= t.depth &&
                ms_size_of(t) <= t.mem.size && in_fb(d, t.mem.vram, t.mem.size) && !((d.scanout_vram + t.mem.vram) & 0xff)) ||
               no(d, "multisampled texture");
    }
    if (t.target == abi::PipeTexTarget::kBuffer) { // ONE_D_BUFFER TIC in place (Mesa nv50_create_texture_view)
        level = 0, levels = 1, copy = false;
        return (!depth && t.width && t.width <= kTexelBufferMax && in_fb(d, t.mem.vram, t.mem.size) &&
                uint64_t{t.width} * fi.bytes <= t.mem.size && !((d.scanout_vram + t.mem.vram) & 15)) ||
               no(d, "buffer texture size, format or alignment");
    }
    const bool d1 = t.target == abi::PipeTexTarget::k1D, d3 = t.target == abi::PipeTexTarget::k3D;
    const bool cube = t.target == abi::PipeTexTarget::kCube, array = tex_array(t);
    if (!d1 && !d3 && !cube && !array && t.target != abi::PipeTexTarget::k2D && t.target != abi::PipeTexTarget::kRect)
        return no(d, "texture target", ev(t.target));
    if (cube && P::view_layers(t) != 6) return no(d, "cube map view layers", P::view_layers(t));
    // layers in TIC 5 DEPTH; nv50_screen reports 512 and the shaders clamp the layer to 511
    if (array && (!P::view_layers(t) || P::view_layers(t) > 512 || t.first_layer + P::view_layers(t) > t.depth))
        return no(d, "array texture view layers", P::view_layers(t));
    level = t.base_level, levels = 1;
    const uint32_t last = t.levels - 1 < t.max_level ? t.levels - 1 : t.max_level;
    if (level >= t.levels || !in_fb(d, t.mem.vram, t.mem.size)) return no(d, "texture base level or memory");
    if ((all_levels || tb.samp.mip != abi::PipeMipFilter::kNone) && last > level) levels = last - level + 1;
    if (placed(t)) { // sampled in place
        copy = true;
        return (native_fmt(t) && bl_size(bl_dims(t)) <= t.mem.size && !((d.scanout_vram + t.mem.vram) & 0xff)) ||
               no(d, "texture in a driver layout");
    }
    const uint64_t off = tex_off(t, level);
    const uint32_t lw = mip(t.width, level), lh = mip(t.height, level), pitch = t.pitch ? t.pitch : lw * fi.bytes;
    const uint32_t ll = level + levels - 1;
    const uint64_t end = tex_off(t, ll) + P::level_bytes(t.fmt, t.width, t.height, ll) * tex_slices(t, ll) * tex_layers(t);
    // TIC 5 holds 16-bit height and depth
    if (end > t.mem.size || lw > 8192 || lh > 8192 || tex_slices(t, level) > 2048) return no(d, "texture size");
    // Mesa nv50_miptree_init_layout_linear aligns sampled pitch to 64 bytes; BC formats sample block-linear only
    copy = levels > 1 || d1 || d3 || cube || array || depth || fi.compressed || (pitch & 63) ||
           ((d.scanout_vram + t.mem.vram + off) & 0xff);
    return !copy || !(fi.bytes & (fi.bytes - 1) || fi.bytes > 16) || no(d, "texel size of a block-linear copy", fi.bytes);
}

bool vertex_ok(const Device& d, const P::State& st, const Prog& vp, const P::Draw& dr) {
    for (uint32_t i = 0; i < st.nattrib; ++i) {
        const P::Attrib& at = st.attrib[i];
        if (at.location >= P::kMaxAttribs || at.slot >= P::kMaxVertexBuffers) return no(d, "vertex attribute slot");
        if (!attr_used(vp, at.location) || !st.vb[at.slot].mem.size) continue;
        uint32_t size, type;
        bool bgra;
        if (!nv::g80::vtx_code(at.fmt, size, type, bgra)) return no(d, "vertex attribute format", ev(at.fmt));
        if (st.vb[at.slot].stride > 0xfff) return no(d, "vertex buffer stride", st.vb[at.slot].stride);
        if (at.offset >= st.vb[at.slot].mem.size || !in_fb(d, st.vb[at.slot].mem.vram, st.vb[at.slot].mem.size))
            return no(d, "vertex buffer range");
    }
    if (!dr.indexed) return true;
    const uint32_t ib = st.ib.index_bytes;
    if (ib != 1 && ib != 2 && ib != 4) return no(d, "index size", ib);
    return (in_fb(d, st.ib.mem.vram, st.ib.mem.size) && (uint64_t{dr.first} + dr.count) * ib <= st.ib.mem.size &&
            uint64_t{dr.count} * ib / 4 + 2 <= kNiMaxWords) ||
           no(d, "index buffer range or count");
}

// Vertices of one primitive the draw writes to stream buffers (decomposed strips, fans and loops)
uint32_t so_prim_verts(abi::PipePrim p) {
    return p == abi::PipePrim::kPoints ? 1u : p <= abi::PipePrim::kLineStrip ? 2u : 3u;
}

// Vertices of one primitive of the last vertex stage: the GP's output strips are decomposed too
uint32_t so_verts(const P::State& st, abi::PipePrim p) {
    return st.gs ? prog(st.gs)->p.gp_prim : so_prim_verts(p); // GP_OUTPUT_PRIMITIVE_TYPE counts them (Mesa prim_size)
}

bool so_ok(Device& d, const P::State& st, const Prog& vp, const Prog& fp, const P::Draw& dr, const Prog* gp) {
    SoLayout l;
    if (!gp && dr.prim >= abi::PipePrim::kQuads) return no(d, "stream output primitive", ev(dr.prim));
    if (!so_layout(st.so, l)) return no(d, "stream output layout");
    for (uint32_t b = 0; b < st.so.nbuf; ++b) {
        const P::Mem& m = st.so.buf[b].mem;
        if (!m.size || !in_fb(d, m.vram, m.size) || ((d.scanout_vram + m.vram) & 3)) return no(d, "stream output buffer", b);
    }
    if (!emit_linkage(nullptr, vp, fp, st.rs.flags & kLinkageFlags, st.rs.clip_mask, &st.so, gp))
        return no(d, "stream output result slots");
    return true;
}

// Edge flags matter for polygons only (points and lines have no boundary edges), and not with a geometry shader,
// whose output strips carry none
bool edges(const P::State& st, const P::Draw& dr) {
    return st.edge.on && !st.gs && (dr.prim == abi::PipePrim::kTriangles || dr.prim == abi::PipePrim::kQuads ||
                          dr.prim == abi::PipePrim::kPolygon);
}

// The GP takes the draw's primitives (GL 3.2 section 2.12.1), its inputs fit VP_RESULT_MAP and its output stays
// within the 1024 components PipeCaps reports (Mesa nv50 max_geometry_total_output_components)
bool gp_ok(Device& d, const Prog& vp, const Prog& gp, const P::Draw& dr) {
    using P = abi::PipePrim;
    if (gp.stage != S::Stage::kGeometry) return no(d, "geometry program");
    S::GsPrim want;
    switch (dr.prim) {
    case P::kPoints: want = S::GsPrim::kPoints; break;
    case P::kLines: case P::kLineLoop: case P::kLineStrip: want = S::GsPrim::kLines; break;
    case P::kTriangles: case P::kTriangleStrip: case P::kTriangleFan: want = S::GsPrim::kTriangles; break;
    case P::kLinesAdj: case P::kLineStripAdj: want = S::GsPrim::kLinesAdj; break;
    case P::kTrianglesAdj: case P::kTriangleStripAdj: want = S::GsPrim::kTrianglesAdj; break;
    default: return no(d, "primitive for a geometry shader", ev(dr.prim));
    }
    if (want != gp.gs_in_prim) return no(d, "primitive differs from the geometry shader input", ev(dr.prim));
    if (!gp_linkage_ok(vp, gp)) return no(d, "geometry inputs beyond VP_RESULT_MAP");
    // VP_REG_ALLOC_RESULT above 64 traps on a G86; GP_REG_ALLOC_RESULT is held to it as well
    if (gp.p.result_count > kLinkSlots || gp.p.result_count * gp.p.gp_vertices > kGpOutputComponents)
        return no(d, "geometry output components", gp.p.result_count * gp.p.gp_vertices);
    return true;
}

// Storage buffer b of draw stage s as its R32UI buffer TIC (kG80SbufTic + b); false when unbound
bool sbuf_tex(const P::State& st, uint32_t s, uint32_t b, P::TexBinding& tb) {
    const P::Mem& m = st.gfx_sbuf[kPipeStage[s]][b];
    tb = {};
    if (!m.size) return false;
    const uint64_t n = m.size / 4;
    tb.tex.target = abi::PipeTexTarget::kBuffer, tb.tex.fmt = PipeFmt::kR32Uint, tb.tex.mem = m;
    tb.tex.width = static_cast<uint32_t>(n < kTexelBufferMax ? n : kTexelBufferMax);
    tb.tex.height = tb.tex.depth = tb.tex.levels = tb.tex.layers = 1;
    return true;
}

bool draw_ok(Device& d, const P::State& st, const P::Draw& dr) {
    ++d.accel->draw_checks;
    const Prog* vp = st.vs ? prog(st.vs) : nullptr;
    const Prog* fp = fp_for(d, st);
    if (!vp || !fp || vp->stage != S::Stage::kVertex || fp->stage != S::Stage::kFragment) return no(d, "program pair");
    const Prog* gp = st.gs ? prog(st.gs) : nullptr;
    if (gp && !gp_ok(d, *vp, *gp, dr)) return false;
    // Layered targets: RT_ARRAY_MODE over the layers (Mesa nv50_validate_fb), at most 512 (PipeCaps max_layers)
    for (uint32_t i = 0; i < st.ncolor && i < P::kMaxTargets; ++i) {
        const P::Surface& s = st.color[i];
        if (s.valid() && (s.layers > 512 || !layers_ok(d, s))) return no(d, "layered colour target", s.layers);
    }
    if (st.zs.valid() && (st.zs.layers > 512 || !layers_ok(d, st.zs))) return no(d, "layered depth target", st.zs.layers);
    const Prog& last = gp ? *gp : *vp;
    if (!dr.count) return no(d, "empty draw");
    if (!targets_ok(d, st)) return false;
    // without targets: RT_CONTROL 0 and an 8192 window (Mesa nv50_validate_fb)
    if (!common_blend(st)) return no(d, "per-target blend function");
    if (edges(st, dr) && !in_fb(d, st.edge.mem.vram, st.edge.mem.size)) return no(d, "edge flag buffer range");
    if (!linkage_fits(last, *fp, st.rs.flags & abi::kPipeRsTwoSide)) return no(d, "varying slots");
    const uint32_t clips = st.rs.clip_mask & last.p.clip_mask, clip_nr = clips ? 32u - __builtin_clz(clips) : 0u;
    if (clip_nr + __builtin_popcount(last.p.cull_mask) > 8) return no(d, "more than 8 clip and cull distances");
    // VP_RESULT_MAP names VP results 0x00-0x3f, 0x40 / 0x41 are the constants 0 and 1 (Mesa nv50 16 VP outputs)
    if (!gp && vp->p.result_count > 0x40) return no(d, "vertex results beyond VP_RESULT_MAP", vp->p.result_count);
    if (st.so.nbuf && !so_ok(d, st, *vp, *fp, dr, gp)) return false;
    if (!vertex_ok(d, st, *vp, dr)) return false;
    const Prog* progs[kDrvStages] = {vp, fp, gp};
    for (uint32_t s = 0; s < kDrvStages; ++s) {
        if (!progs[s]) continue;
        const G80Program& p = progs[s]->p;
        for (uint32_t m = p.tex_mask; m; m &= m - 1) {
            const auto u = static_cast<uint32_t>(__builtin_ctz(m));
            uint32_t level, levels;
            bool copy;
            P::TexBinding g;
            const P::TexBinding& tb = unit_binding(st, *progs[s], s, u, g);
            if (!tb.bound()) return no(d, "unbound texture unit", u);
            if (!tex_ok(d, tb, level, levels, copy, p.level_mask >> u & 1)) return false;
        }
        for (uint32_t m = p.gmem_mask & ((1u << kG80GfxSbufs) - 1); m; m &= m - 1) {
            const auto b = static_cast<uint32_t>(__builtin_ctz(m));
            uint32_t level, levels;
            bool copy;
            P::TexBinding tb;
            if (!sbuf_tex(st, s, b, tb)) return no(d, "unbound storage buffer", b);
            if (!tex_ok(d, tb, level, levels, copy)) return false;
        }
        for (uint32_t m = p.cbuf_mask & ~1u; m; m &= m - 1) {
            const auto b = static_cast<uint32_t>(__builtin_ctz(m));
            if (b == progs[s]->lodq_cb || b == progs[s]->line_cb) continue;
            if (b >= kCbSlots || b - 1 >= P::kMaxCbufs) return no(d, "constant buffer slot", b);
            const P::CBuf& cb = st.cb[kPipeStage[s]][b - 1];
            if (cb.mem.size) { // a buffer object is bound in place (Mesa nv50_constbufs_validate), 256-byte aligned
                if (!cb.bytes || cb.bytes > kCbObjectMax || cb.bytes > cb.mem.size || !in_fb(d, cb.mem.vram, cb.mem.size) ||
                    ((d.scanout_vram + cb.mem.vram) & 0xff))
                    return no(d, "constant buffer object size or alignment", cb.bytes);
            } else if (!cb.cpu || !cb.bytes || cb.bytes > cb_bytes(b)) {
                return no(d, "constant buffer source or size", cb.bytes);
            }
        }
    }
    return true;
}

// ---- render targets: the colour and zeta copies of accel3d.cc, or the pitch surface ----


// fill: bit i means the caller overwrites colour target i completely; count: the draw counts samples.
bool acquire(Device& d, const P::State& st, Targets& t, uint32_t fill, bool fill_z, bool count) {
    Accel& a = *d.accel;
    t.w = t.h = 8192;
    // without targets: the viewports cut by their scissors, not the whole 8192 window
    if (!valid_targets(st) && !st.zs.valid()) {
        uint32_t w = 1, h = 1;
        for (uint32_t i = 0; i < st.views; ++i) {
            const P::View v = P::view(st, i);
            const float x1 = v.vp.x + (v.vp.w > 0 ? v.vp.w : 0.0f), y1 = v.vp.y + (v.vp.h > 0 ? v.vp.h : 0.0f);
            uint32_t vw = x1 <= 1.0f ? 1u : x1 >= 8192.0f ? 8192u : static_cast<uint32_t>(x1 + 0.999f);
            uint32_t vh = y1 <= 1.0f ? 1u : y1 >= 8192.0f ? 8192u : static_cast<uint32_t>(y1 + 0.999f);
            if (v.scissor_en) {
                const uint64_t sw = uint64_t{v.scissor.x} + v.scissor.w, sh = uint64_t{v.scissor.y} + v.scissor.h;
                vw = sw < vw ? static_cast<uint32_t>(sw ? sw : 1) : vw, vh = sh < vh ? static_cast<uint32_t>(sh ? sh : 1) : vh;
            }
            w = vw > w ? vw : w, h = vh > h ? vh : h;
        }
        t.w = w, t.h = h;
    }
    MsShape ms{0, 0, 0};
    (void)ms_shape(P::target_samples(st), ms);
    t.ms_mode = ms.mode;
    if (st.zs.valid() && ms.mode) {
        const P::Surface& zs = st.zs;
        ZSurf& z = t.inplace;
        z.fmt = zeta_fmt(zs.fmt);
        z.vram = ms_vram(d, zs);
        z.va = ms_va(d, zs);
        if (!z.va) return no(d, "multisampled depth view");
        z.width_al = (((zs.width << ms.sx) * zeta_bpp(z) + 63) & ~63u) / zeta_bpp(z); // GOB: 64 bytes x 4 rows
        z.height_al = ((zs.height << ms.sy) + 3) & ~3u;
        z.pitch_px = zs.width << ms.sx, z.height = zs.height << ms.sy;
        z.layers = zs.layers, z.layer_bytes = inplace_stride(d, zs);
        t.z = &z, t.w = zs.width, t.h = zs.height;
        t.zvram = d.scanout_vram + zs.mem.vram, t.zbytes = zs.mem.size;
    } else if (st.zs.valid() && placed(st.zs)) {
        const P::Surface& zs = st.zs;
        const BlSlice o = native_slice(d, zs);
        ZSurf& z = t.inplace;
        if (!o.va) return no(d, "depth target in a driver layout");
        z.fmt = zeta_fmt(zs.fmt), z.va = o.va, z.tile = o.tile;
        z.pitch_px = z.width_al = zs.width, z.height = z.height_al = zs.height;
        z.layers = zs.layers, z.layer_bytes = inplace_stride(d, zs);
        t.z = &z, t.w = zs.width, t.h = zs.height;
        t.zvram = d.scanout_vram + zs.mem.vram, t.zbytes = zs.mem.size;
    } else if (st.zs.valid()) {
        const P::Surface& zs = st.zs;
        const uint8_t zf = zeta_fmt(zs.fmt);
        if (!(t.z = zeta_acquire(d, d.scanout_vram + zs.mem.vram, zs.pitch / P::fmt_info(zs.fmt).bytes, zs.height, fill_z, zf,
                                 zs.layers, zs.layer_stride)))
            return false;
        t.w = zs.width, t.h = zs.height;
    }
    t.layers = st.zs.valid() ? st.zs.layers : ~0u;
    for (uint32_t i = 0; i < st.ncolor; ++i)
        if (st.color[i].valid() && st.color[i].layers < t.layers) t.layers = st.color[i].layers;
    if (t.layers == ~0u || !t.layers) t.layers = 1;
    t.n = st.ncolor;
    // Zeta needs block-linear colour targets; without depth current copies stay the targets (as draw_hw), and
    // then all targets take copies (one RT_ARRAY_MODE).
    t.block = t.z;
    for (uint32_t i = 0; i < t.n; ++i) {
        const P::Surface& s = st.color[i];
        if (!s.valid()) continue;
        Rt& r = t.rt[i];
        t.w = t.w < s.width ? t.w : s.width, t.h = t.h < s.height ? t.h : s.height;
        r.rt_fmt = nv::g80::rt_fmt(rt_view(s.fmt)), r.h = s.height, r.layers = s.layers > 1 ? s.layers : 1;
        if (ms.mode || placed(s)) r.store = d.scanout_vram + s.mem.vram, r.store_bytes = s.mem.size;
        if (ms.mode) { // multisampled, drawn in place: RT_HORIZ counts samples
            r.blk = ms_va(d, s), r.pitch = s.width << ms.sx, r.h = s.height << ms.sy, t.block = true;
            r.layer_stride = inplace_stride(d, s);
            if (!r.blk) return no(d, "multisampled colour view");
            continue;
        }
        if (placed(s)) { // driver layout, drawn in place
            const BlSlice o = native_slice(d, s);
            r.blk = o.va, r.tile = o.tile, r.pitch = s.width, t.block = true;
            r.layer_stride = inplace_stride(d, s);
            if (!r.blk) return false;
            continue;
        }
        // layered pitch targets need one block-linear copy of all layers
        r.col = d.scanout_vram + s.mem.vram, r.pitch = s.pitch, r.has_col = true;
        r.layer_stride = r.layers > 1 ? s.layer_stride : 0;
        t.block |= r.layers > 1;
        r.bytes = P::fmt_info(s.fmt).bytes;
        const CSurf* cs = csurf_find(a, r.col, s.pitch);
        t.block |= (cs && (cs->active || cs->clean)) || !pitch_aligned(d, s);
    }
    // samples are counted with a zeta surface bound only, so a counted draw without depth gets one
    if (count && !t.z && ms.mode) { // sample-sized, bound through the view of the multisampled Z24S8 storage type
        const uint64_t base = kind_base(d, kKindZ24S8 + ms.sx + ms.sy);
        if (!base) return no(d, "multisampled counting zeta view");
        if (!(t.z = zeta_count(d, t.w << ms.sx, t.h << ms.sy, t.layers))) return false;
        t.z->va = base + t.z->vram;
        t.block = true;
    }
    for (uint32_t i = 0; count && !t.z && i < t.n; ++i) {
        const Rt& r = t.rt[i];
        if (!r.col && !r.blk) continue;
        // RT_HORIZ of the copy: its 4-byte row units in texels
        if (!(t.z = zeta_count(d, r.col ? (r.pitch + 3) / 4 * 4 / r.bytes : r.pitch, r.h, t.layers))) return false;
        t.z->va = 0;
        t.block = true;
    }
    if (!t.block) { // drawn in the pitch surface: copies of other ranges over it (layered ones) go back first
        for (uint32_t i = 0; i < t.n; ++i)
            if (t.rt[i].has_col) {
                resolve(d, t.rt[i].col, uint64_t{t.rt[i].pitch} * t.rt[i].h);
                csurf_dirty(d, t.rt[i].col, uint64_t{t.rt[i].pitch} * t.rt[i].h);
            }
        return true;
    }
    for (uint32_t i = 0; i < t.n; ++i) {
        const Rt& r = t.rt[i];
        if (!r.has_col) continue;
        const uint32_t px = (r.pitch + 3) / 4; // 4-byte units of a copy row
        const bool b128 = r.bytes == 16;
        const CSurf* cs = csurf_find(a, r.col, r.pitch);
        if (cs && ((!cs->active && !cs->clean) || cs->b128 != b128)) cs = nullptr;
        const uint32_t w = cs && !t.z ? cs->w : px, h = cs && !t.z ? cs->h : r.h;
        if (!csurf_acquire(d, r.col, r.pitch, w, h, (fill >> i & 1) && w == px && h == r.h && r.layers == 1, b128, r.layers,
                           r.layer_stride))
            return no(d, "colour copy", r.bytes);
    }
    // Acquiring may move or evict the copies of earlier targets
    for (uint32_t i = 0; i < t.n; ++i) {
        Rt& r = t.rt[i];
        if (!r.has_col) continue;
        if (!(r.cs = csurf_find(a, r.col, r.pitch)) || !r.cs->active) return false;
        const uint32_t w = r.cs->w * 4 / r.bytes;
        t.w = t.w < w ? t.w : w, t.h = t.h < r.cs->h ? t.h : r.cs->h;
    }
    return true;
}


void mark_used(Device& d, const Targets& t) {
    if (t.z) t.z->last_use = next_seq(d);
    if (t.zbytes) busy_add(d, t.zvram, t.zbytes, true);
    for (uint32_t i = 0; i < t.n; ++i) {
        const Rt& r = t.rt[i];
        if (r.cs) {
            r.cs->last_use = next_seq(d);
        } else if (r.store_bytes) {
            busy_add(d, r.store, r.store_bytes, true);
        } else if (r.has_col) { // pitch target drawn directly
            busy_add(d, r.col, uint64_t{r.pitch} * t.h, true);
            pad_dirty(d, r.col, uint64_t{r.pitch} * t.h);
        }
    }
}

void so_off(Pb& pb, PipeCtx& c) {
    if (!c.so_on) return;
    pb.mthd(k3d, mStrmoutEnable, 0);
    pb.mthd(k3d, mStrmoutPrimLimit, 0);
    pb.mthd(k3d, mStrmoutParamsLatch, 1);
    c.so_on = false;
}

// 2D (SIFC) writes since the last draw are ordered before 3D work (as copy2d).
void order_after_2d(Pb& pb, PipeCtx& c) {
    if (!c.busy2d) return;
    pb.mthd(k2d, mSerialize, 0);
    pb.mthd(k3d, mSerialize, 0);
    c.busy2d = false;
}

// ---- fixed-function state ----

float fabs_(float f) { return f < 0 ? -f : f; }
int32_t to_px(float f) { return static_cast<int32_t>(f < -1.0f ? -1.0f : f > 8193.0f ? 8193.0f : f); }
int32_t clampi(int32_t v, int32_t lo, int32_t hi) { return v < lo ? lo : v > hi ? hi : v; }

// Window of viewport index i: the scissor (or the target) intersected with the viewport, within the 8192 limit of
// the scissor (nv50_validate_scissor, nv50_validate_viewport); no fragment lands outside it
P::Rect view_window(const P::View& w, uint32_t fb_w, uint32_t fb_h) {
    const P::Viewport& v = w.vp;
    const float sx = v.w * 0.5f, sy = v.h * 0.5f, tx = v.x + sx, ty = v.y + sy;
    int32_t x0 = 0, y0 = 0, x1 = static_cast<int32_t>(fb_w), y1 = static_cast<int32_t>(fb_h);
    if (w.scissor_en) {
        const P::Rect& r = w.scissor;
        x0 = static_cast<int32_t>(r.x < 8192 ? r.x : 8192), y0 = static_cast<int32_t>(r.y < 8192 ? r.y : 8192);
        x1 = static_cast<int32_t>(r.x + uint64_t{r.w} < 8192 ? r.x + r.w : 8192);
        y1 = static_cast<int32_t>(r.y + uint64_t{r.h} < 8192 ? r.y + r.h : 8192);
    }
    const int32_t vx0 = to_px(tx - fabs_(sx)), vx1 = to_px(tx + fabs_(sx));
    const int32_t vy0 = to_px(ty - fabs_(sy)), vy1 = to_px(ty + fabs_(sy));
    x0 = clampi(x0 > vx0 ? x0 : vx0, 0, 8192), y0 = clampi(y0 > vy0 ? y0 : vy0, 0, 8192);
    x1 = clampi(x1 < vx1 ? x1 : vx1, x0, 8192), y1 = clampi(y1 < vy1 ? y1 : vy1, y0, 8192);
    return {static_cast<uint32_t>(x0), static_cast<uint32_t>(y0), static_cast<uint32_t>(x1 - x0), static_cast<uint32_t>(y1 - y0)};
}

// Per viewport index (arrays of 16): VIEWPORT_HORIZ is the target size, SCISSOR the window.
// DEPTH_RANGE clamps fragment depth when clamping and discards fragments beyond it otherwise: [0, 1] then.
void emit_viewport(Pb& pb, const P::State& st, uint32_t fb_w, uint32_t fb_h) {
    const bool halfz = st.rs.flags & abi::kPipeRsClipHalfZ, clamp = st.rs.flags & abi::kPipeRsDepthClamp;
    for (uint32_t i = 0; i < st.views; ++i) {
        const P::View w = P::view(st, i);
        const P::Viewport& v = w.vp;
        const float sx = v.w * 0.5f, sy = v.h * 0.5f, tx = v.x + sx, ty = v.y + sy;
        const float sz = halfz ? v.zfar - v.znear : (v.zfar - v.znear) * 0.5f;
        const float tz = halfz ? v.znear : (v.zfar + v.znear) * 0.5f;
        pb.mthd(k3d, mVpScale + 32 * i, fu(sx), fu(sy), fu(sz), fu(tx), fu(ty), fu(tz));
        const float zmin = !clamp ? 0.0f : v.znear < v.zfar ? v.znear : v.zfar;
        const float zmax = !clamp ? 1.0f : v.znear < v.zfar ? v.zfar : v.znear;
        if (i) pb.mthd(k3d, mVpHoriz + 16 * i, fb_w << 16, fb_h << 16);
        pb.mthd(k3d, mDepthRange + 16 * i, fu(zmin), fu(zmax));
        const P::Rect r = view_window(w, fb_w, fb_h);
        pb.mthd(k3d, mScissorEnable + 16 * i, 1, (r.x + r.w) << 16 | r.x, (r.y + r.h) << 16 | r.y);
    }
}

// nv50_rasterizer_state_create
void emit_raster(Pb& pb, const P::Raster& rs, uint8_t vp_clip, uint8_t vp_cull, uint32_t fb_h) {
    const uint32_t f = rs.flags;
    pb.mthd(k3d, mShadeModel, (f & abi::kPipeRsFlatShade) ? 0x1d00 : 0x1d01); // GL_FLAT / GL_SMOOTH
    pb.mthd(k3d, mProvokingLast, (f & abi::kPipeRsFlatFirst) ? 0 : 1);
    pb.mthd(k3d, mTwoSide, (f & abi::kPipeRsTwoSide) ? 1 : 0);
    pb.mthd(k3d, mMsEnable, 0);
    pb.mthd(k3d, mLineWidth, fu(rs.line_width));
    pb.mthd(k3d, mLineSmooth, (f & abi::kPipeRsLineSmooth) ? 1 : 0);
    // LINE_STIPPLE: FACTOR_M1 | PATTERN << 8 (rnndb g80_3d.xml)
    pb.mthd(k3d, mLineStipple, (f & abi::kPipeRsLineStipple) ? 1 : 0);
    pb.mthd(k3d, mLineStippleData, uint32_t{rs.line_pattern} << 8 | (rs.line_factor - 1u));
    pb.mthd(k3d, mPointSize, fu(rs.point_size));
    // Sprite coordinates from the upper left; the FP flips t for kPipeRsPointSpriteLowerLeft (aux_words)
    // Smooth points rasterize without sprite coordinates, as nv50 gets them from Mesa (never both enabled)
    const bool smooth = f & abi::kPipeRsPointSmooth;
    pb.mthd(k3d, mPointSprite, (f & abi::kPipeRsPointSprite) && !smooth ? 1 : 0);
    pb.mthd(k3d, mPointSpriteCtrl, 0x10);
    pb.mthd(k3d, mPointSmooth, smooth ? 1 : 0);
    auto poly = [](abi::PipePolyMode m) {
        return m == abi::PipePolyMode::kPoint ? 0x1b00u : m == abi::PipePolyMode::kLine ? 0x1b01u : 0x1b02u;
    };
    pb.mthd(k3d, mPolyModeFront, poly(rs.poly_front), poly(rs.poly_back), 0);
    constexpr uint32_t kCull[] = {0x0405, 0x0404, 0x0405, 0x0408};
    const uint32_t cull = static_cast<uint32_t>(rs.cull);
    pb.mthd(k3d, mCullEnable, cull ? 1 : 0, (f & abi::kPipeRsFrontCcw) ? 0x0901 : 0x0900, kCull[cull < 4 ? cull : 0]);
    pb.mthd(k3d, mPolyStipple, (f & abi::kPipeRsPolyStipple) ? 1 : 0);
    if (f & abi::kPipeRsPolyStipple) {
        // Rows by hardware y (top-down): GL row (fb_h - 1 - y) % 32; leftmost pixel in the low byte (Mesa nv50)
        pb.hdr(k3d, mPolyStipplePattern, 32);
        for (uint32_t k = 0; k < 32; ++k) pb.word(__builtin_bswap32(rs.poly_stipple[(fb_h - 1u - k) & 31u]));
    }
    pb.mthd(k3d, mPolyOffsetPoint, (f & abi::kPipeRsOffsetPoint) ? 1 : 0, (f & abi::kPipeRsOffsetLine) ? 1 : 0,
            (f & abi::kPipeRsOffsetFill) ? 1 : 0);
    pb.mthd(k3d, mPolyOffsetFactor, fu(rs.offset_factor));
    pb.mthd(k3d, mPolyOffsetUnits, fu(rs.offset_units * 2.0f));
    pb.mthd(k3d, mPolyOffsetClamp, fu(rs.offset_clamp));
    // UNK7 | UNK12_UNK1 as at init; depth clamp adds DEPTH_CLAMP_NEAR | FAR (nv50_state.c)
    pb.mthd(k3d, mViewVolumeClip, (f & abi::kPipeRsDepthClamp) ? 0x1098u : 0x1080u);
    pb.mthd(k3d, mDepthClipNegZ, (f & abi::kPipeRsClipHalfZ) ? 1 : 0);
    pb.mthd(k3d, mPixelCenterInteger, 0);
    // enabled clip distances, then the cull distances in the hardware distances after them (emit_linkage)
    const uint32_t clips = rs.clip_mask & vp_clip, clip_nr = clips ? 32u - __builtin_clz(clips) : 0u;
    const uint32_t ncull = static_cast<uint32_t>(__builtin_popcount(vp_cull));
    uint32_t mode = 0;
    for (uint32_t k = 0; k < ncull && clip_nr + k < 8; ++k) mode |= 1u << (4 * (clip_nr + k));
    pb.mthd(k3d, mClipDistanceEnable, clips | (((1u << ncull) - 1) << clip_nr & 0xffu));
    pb.mthd(k3d, mClipDistanceMode, mode);
    pb.mthd(k3d, mRasterizeEnable, (f & abi::kPipeRsDiscard) ? 0 : 1);
    pb.mthd(k3d, mFragColorClamp, (f & abi::kPipeRsClampFragColor) ? 0x11111111u : 0u); // nv50_rasterizer_state_create
}

// One blend function (common_blend); independent blend (BLEND_INDEPENDENT) traps on G86. Several targets take
// per-target enables and colour masks: BLEND_ENABLE_COMMON (0x135c) and COLOR_MASK_COMMON 0, as Mesa's
// nv50_blend_state_create writes them for independent_blend_enable; every other draw sets both to 1 again.
void emit_blend(Device& d, Pb& pb, const P::State& st) {
    const P::Blend& b = *common_blend(st);
    const uint32_t valid = valid_targets(st);
    // LOGIC_OP_ENABLE, LOGIC_OP (GL enum)
    const bool logic = st.blend[0].logic && valid;
    pb.mthd(k3d, mLogicOp, logic ? 1 : 0, 0x1500u + static_cast<uint32_t>(st.blend[0].logic_op));
    if (d.chip->cls_3d >= 0x8597) pb.mthd(k3d, mBlendIndependent, 0);
    bool blend = false;
    for (uint32_t i = 0; i < st.ncolor; ++i) blend |= blends(st, i);
    if (st.ncolor > 1) {
        pb.mthd(k3d, mBlendEnableCommon, 0);
        pb.hdr(k3d, mBlendEnable, P::kMaxTargets);
        for (uint32_t i = 0; i < P::kMaxTargets; ++i) pb.word(i < st.ncolor && blends(st, i) ? 1 : 0);
    } else {
        pb.mthd(k3d, mBlendEnableCommon, 1);
        pb.mthd(k3d, mBlendEnable, blend ? 1 : 0);
    }
    if (blend) {
        pb.mthd(k3d, mBlendEquationRgb, blend_eq(b.eq_rgb), blend_fac(b.src_rgb, false), blend_fac(b.dst_rgb, false),
                blend_eq(b.eq_a), blend_fac(b.src_a, true));
        pb.mthd(k3d, mBlendFuncDstAlpha, blend_fac(b.dst_a, true));
    }
    if (st.ncolor > 1) {
        pb.mthd(k3d, mColorMaskCommon, 0);
        pb.hdr(k3d, mColorMask, P::kMaxTargets);
        for (uint32_t i = 0; i < P::kMaxTargets; ++i) pb.word(valid >> i & 1 ? color_mask(st.blend[i].color_mask) : 0);
    } else {
        pb.mthd(k3d, mColorMaskCommon, 1);
        pb.mthd(k3d, mColorMask, valid ? color_mask(b.color_mask) : 0);
    }
    pb.mthd(k3d, mBlendColor, fu(st.blend_color[0]), fu(st.blend_color[1]), fu(st.blend_color[2]),
            fu(st.blend_color[3]));
    pb.mthd(k3d, mAlphaTest, 0);
}
uint32_t blend_words(uint32_t n) {
    return n > 1 ? 3 + 2 + 2 + 1 + P::kMaxTargets + 6 + 2 + 2 + 1 + P::kMaxTargets + 5 + 2 : 3 + 2 + 2 + 2 + 6 + 2 + 2 + 2 + 5 + 2;
}

// GL and Vulkan: without a depth (stencil) buffer the test passes and nothing is written.
void emit_ds(Pb& pb, const P::State& st) {
    const P::DepthStencil& ds = st.ds;
    const bool has_z = st.zs.valid(), zt = has_z && ds.depth_test;
    pb.mthd(k3d, mDepthTest, zt ? 1 : 0);
    pb.mthd(k3d, mDepthWrite, zt && ds.depth_write ? 1 : 0);
    pb.mthd(k3d, mDepthFunc, nv_cmp(static_cast<uint32_t>(ds.depth_func)));
    // DEPTH_BOUNDS_EN and the range as f32 (Mesa nv50_zsa_state_create)
    pb.mthd(k3d, mDepthBounds, has_z && ds.bounds ? 1 : 0);
    pb.mthd(k3d, mDepthBoundsRange, fu(ds.zmin), fu(ds.zmax));
    if (has_z && ds.stencil && P::fmt_has_stencil(st.zs.fmt)) {
        const P::Stencil &f = ds.front, &b = ds.back;
        auto op = [](abi::PipeStencilOp o) { return nv_stencil_op(static_cast<uint32_t>(o)); };
        pb.mthd(k3d, mStencilEnable, 1, op(f.fail), op(f.zfail), op(f.zpass), nv_cmp(static_cast<uint32_t>(f.func)));
        pb.mthd(k3d, mStencilFrontRef, f.ref, f.writemask, f.mask);
        pb.mthd(k3d, mStencilTwoSide, 1, op(b.fail), op(b.zfail), op(b.zpass), nv_cmp(static_cast<uint32_t>(b.func)));
        pb.mthd(k3d, mStencilBackRef, b.ref, b.writemask, b.mask);
    } else {
        pb.mthd(k3d, mStencilEnable, 0);
        pb.mthd(k3d, mStencilTwoSide, 0);
    }
}

// ---- constants: CB_ADDR / CB_DATA into the buffers of accel3d.cc (ordered with draws, nv50_cb_push) ----

bool cb_upload(Device& d, uint32_t buf, uint32_t first, const uint32_t* w, uint32_t n) {
    while (n) {
        const uint32_t k = n < 2000 ? n : 2000;
        Pb pb(d, 3 + k);
        if (!pb.ok()) return false;
        pb.mthd(k3d, mCbAddr, first << 8 | buf);
        pb.hdr(k3d, mCbData, k, true);
        for (uint32_t i = 0; i < k; ++i) pb.word(w[i]);
        w += k, first += k, n -= k;
    }
    return true;
}

// Uploads the words of c[slot] that changed since the last upload.
bool cb_update(Device& d, uint32_t s, uint32_t slot, const uint32_t* w, uint32_t words) {
    PipeCtx& c = ctx(d);
    gpu::Vec<uint32_t>& sh = c.cb_shadow[s][slot];
    const bool fresh = !c.valid || sh.size() != words;
    if (fresh && !sh.resize(words)) return false;
    uint32_t first = words, last = 0;
    for (uint32_t i = 0; i < words; ++i) {
        if (fresh || sh[i] != w[i]) {
            if (first == words) first = i;
            last = i;
            sh[i] = w[i];
        }
    }
    if (first < words && !cb_upload(d, cb_index(kHwStage[s], slot), first, sh.data() + first, last - first + 1))
        return false;
    if (!c.cb_bound[s][slot]) {
        Pb pb(d, 2);
        if (!pb.ok()) return false;
        pb.mthd(k3d, mSetProgramCb, cb_index(kHwStage[s], slot) << 12 | slot << 8 | kHwProg[s] | 1);
        c.cb_bound[s][slot] = true;
    }
    return true;
}


// CB_DEF of buffer cb_index(stage, slot): a buffer object range (SIZE 0 is 64 KiB), or the driver buffer for va 0.
void cb_define(Device& d, Pb& pb, uint32_t s, uint32_t slot, uint64_t va, uint32_t bytes) {
    PipeCtx& c = ctx(d);
    const uint32_t idx = cb_index(kHwStage[s], slot);
    c.cb_obj[s][slot] = va, c.cb_obj_bytes[s][slot] = bytes;
    if (!va) va = d.accel->cb.va() + cb_offset(kHwStage[s], slot), bytes = cb_bytes(slot);
    else bytes = (bytes + 0xff) & ~0xffu; // the size is in 256-byte units, else a DATA_ERROR (Mesa nv50_set_constant_buffer)
    pb.mthd(k3d, mCbDefAddress, hi(va), lo(va), idx << 16 | (bytes & 0xffff));
}


// The range goes into the driver's buffer of the slot, followed by zeros up to the next 256 bytes.
bool cb_copy_padded(Device& d, uint32_t s, uint32_t slot, uint64_t src, uint32_t bytes) {
    PipeCtx& c = ctx(d);
    const uint32_t idx = cb_index(kHwStage[s], slot), first = (bytes + 3) / 4, end = ((bytes + 0xff) & ~0xffu) / 4;
    const uint64_t va = d.accel->cb.va() + cb_offset(kHwStage[s], slot);
    Pb pb(d, 2 + 19 + 2 + 4 + 2 + 2 + 1 + (end - first) + 2);
    if (!pb.ok()) return false;
    pb.mthd(k3d, mSerialize, 0); // draws reading the previous copy finish first
    m2mf_rect(pb, va, bytes, src, bytes, bytes, 1);
    pb.mthd(k3d, mSerialize, 0);
    pb.mthd(k3d, mCbDefAddress, hi(va), lo(va), idx << 16 | (end * 4 & 0xffff));
    pb.mthd(k3d, mSetProgramCb, idx << 12 | slot << 8 | kHwProg[s] | 1);
    pb.mthd(k3d, mCbAddr, first << 8 | idx);
    pb.hdr(k3d, mCbData, end - first, true);
    for (uint32_t i = first; i < end; ++i) pb.word(0);
    pb.mthd(k3d, mCodeCbFlush, 0);
    // the slot no longer holds inline constants; a later object or inline binding defines it again
    c.cb_obj[s][slot] = va, c.cb_obj_bytes[s][slot] = 0, c.cb_bound[s][slot] = true;
    c.cb_shadow[s][slot].clear();
    return true;
}

bool emit_cbufs(Device& d, const P::State& st, const Targets& t, const Prog* const* progs) {
    PipeCtx& c = ctx(d);
    bool objects = false;
    for (uint32_t s = 0; s < kDrvStages; ++s) {
        if (!progs[s]) continue;
        const G80Program& p = progs[s]->p;
        if (p.cbuf_mask & 1) {
            // then the sample shape of multisampled units at 0x20 + 16 * u (g80_cg.h)
            uint32_t aux[8 + 4 * kG80UnitBinds] = {};
            nv::g80::aux_words(st.rs.flags, st.rs.coord_row, t.w, t.h, aux);
            uint32_t words = 8;
            for (uint32_t u = 0; u < kG80UnitBinds; ++u) {
                MsShape ms{0, 0, 0};
                if (!(p.ms_units >> u & 1)) continue;
                (void)ms_shape(st.tex[kPipeStage[s]][src_unit(*progs[s], u)].tex.samples, ms);
                uint32_t* q = aux + 8 + 4 * u;
                q[0] = ms.sx, q[1] = ms.sy, q[2] = (1u << ms.sx) - 1, q[3] = (1u << ms.sy) - 1;
                words = 12 + 4 * u;
            }
            if (!cb_update(d, s, kCbDriver, aux, words)) return false;
        }
        if (progs[s]->lodq_cb && (p.cbuf_mask >> progs[s]->lodq_cb & 1)) {
            const uint32_t words = progs[s]->lodq_units * S::kLodqVec4sPerUnit * 4;
            if (!c.scratch.resize(words)) return false;
            for (uint32_t u = 0; u < progs[s]->lodq_units; ++u) {
                float v[S::kLodqVec4sPerUnit * 4];
                P::lodq_params(st.tex[kPipeStage[s]][u], v, true);
                __builtin_memcpy(c.scratch.data() + u * S::kLodqVec4sPerUnit * 4, v, sizeof v);
            }
            if (!cb_update(d, s, progs[s]->lodq_cb, c.scratch.data(), words)) return false;
        }
        if (progs[s]->line_cb && (p.cbuf_mask >> progs[s]->line_cb & 1)) {
            uint32_t lw[4 * kLineAaVec4s];
            line_aa_params(st.vp.w, st.vp.h, st.rs.line_width, st.rs.flags & abi::kPipeRsLineStipple, st.rs.line_factor,
                           st.rs.line_pattern, lw);
            if (!cb_update(d, s, progs[s]->line_cb, lw, 4 * kLineAaVec4s)) return false;
        }
        for (uint32_t b = 1; b < kCbSlots; ++b) {
            if (!(p.cbuf_mask >> b & 1) || b == progs[s]->lodq_cb || b == progs[s]->line_cb) continue;
            const P::CBuf& cb = st.cb[kPipeStage[s]][b - 1];
            if (cb.mem.size && (cb.bytes & 0xff) && cb.bytes <= cb_bytes(b)) {
                // CB_DEF counts 256-byte units: a range ending inside one reads from a zero-padded copy
                writes_wait(d, d.scanout_vram + cb.mem.vram, cb.mem.size);
                if (!cb_copy_padded(d, s, b, va_of(d, cb.mem.vram), cb.bytes)) return false;
                objects = true;
                continue;
            }
            if (cb.mem.size) {
                const uint64_t va = va_of(d, cb.mem.vram);
                writes_wait(d, d.scanout_vram + cb.mem.vram, cb.mem.size);
                if (c.cb_obj[s][b] != va || c.cb_obj_bytes[s][b] != cb.bytes || !c.cb_bound[s][b]) {
                    Pb pb(d, 6);
                    if (!pb.ok()) return false;
                    cb_define(d, pb, s, b, va, cb.bytes);
                    pb.mthd(k3d, mSetProgramCb, cb_index(kHwStage[s], b) << 12 | b << 8 | kHwProg[s] | 1);
                    c.cb_bound[s][b] = true;
                    c.mem_dirty = true; // the constant cache flush below
                }
                objects = true;
                continue;
            }
            if (c.cb_obj[s][b]) {
                Pb pb(d, 4);
                if (!pb.ok()) return false;
                cb_define(d, pb, s, b, 0, 0);
            }
            const uint32_t words = (cb.bytes + 3) / 4;
            if (!c.scratch.resize(words)) return false;
            for (uint32_t i = 0; i < words; ++i) {
                uint8_t v[4] = {};
                for (uint32_t k = 0; k < 4 && i * 4 + k < cb.bytes; ++k) v[k] = cb.cpu[i * 4 + k];
                c.scratch[i] = abi::rd_le32(v);
            }
            if (!cb_update(d, s, b, c.scratch.data(), words)) return false;
        }
    }
    // buffer objects are read through the constant cache (Mesa nv50 cb_dirty)
    if (objects && c.mem_dirty) {
        Pb pb(d, 2);
        if (!pb.ok()) return false;
        pb.mthd(k3d, mCodeCbFlush, 0);
    }
    return true;
}

// ---- textures: pitch TICs (Mesa nv50_create_texture_view linear branch) and the shared TSC layout ----

void make_tic(const Device& d, const P::Texture& t, uint32_t level, uint32_t* w) {
    if (t.target == abi::PipeTexTarget::kBuffer) {
        const uint64_t va = va_of(d, t.mem.vram);
        w[0] = nv::g80::tic_format(t);
        w[1] = lo(va);
        // 0x1000 | BORDER_SOURCE_COLOR | LAYOUT_PITCH | ONE_D_BUFFER, unnormalized; TIC 4 holds the texel count
        w[2] = 0x40059000u | hi(va) | nv::g80::tic2_srgb(t.fmt);
        w[3] = 0, w[4] = t.width;
        w[5] = w[6] = w[7] = 0;
        return;
    }
    const uint64_t va = va_of(d, t.mem.vram + tex_off(t, level));
    const uint32_t lw = mip(t.width, level), lh = mip(t.height, level);
    w[0] = nv::g80::tic_format(t);
    w[1] = lo(va);
    // 0x1000 | BORDER_SOURCE_COLOR | NORMALIZED_COORDS (not for RECT) | LAYOUT_PITCH | TWO_D_NO_MIPMAP
    w[2] = 0x4005d000u | (t.target == abi::PipeTexTarget::kRect ? 0u : 0x80000000u) | hi(va) | nv::g80::tic2_srgb(t.fmt);
    w[3] = t.pitch ? t.pitch : lw * P::fmt_info(t.fmt).bytes;
    w[4] = lw;
    w[5] = 0x00010000u | lh;
    w[6] = w[7] = 0;
}

// TIC of a block-linear mip chain: ONE_D, TWO_D, THREE_D, CUBEMAP, ONE_D_ARRAY or TWO_D_ARRAY, the tile mode of
// level 0, header v2 with the sampled level range (Mesa nv50_tex.c). RECT is TWO_D_NO_MIPMAP sampled with
// unnormalized coordinates; the depth field counts cubes (array size / 6) or array layers, which are the copy's layers.
void make_tic_chain(const Device& d, const P::Texture& t, const TexMip& m, uint32_t* w) {
    const uint64_t va = tex_mip_va(m);
    const uint32_t last = m.levels - 1, view_last = m.count ? m.first + m.count - 1 : last;
    // G80_TIC_2_TEXTURE_TYPE_ONE_D 0, TWO_D 0x4000, THREE_D 0x8000, CUBEMAP 0xc000, ONE_D_ARRAY 0x10000,
    // TWO_D_ARRAY 0x14000, TWO_D_NO_MIPMAP 0x1c000 (g80_texture.xml.h)
    using T = abi::PipeTexTarget;
    // multisampled views as Mesa nv50_create_texture_view: TWO_D_NO_MIPMAP / TWO_D_ARRAY of the sample image
    const bool msv = t.target == T::k2DMS || t.target == T::k2DMSArray;
    const uint32_t type = t.target == T::k1D ? 0u : t.target == T::k3D ? 0x8000u : t.target == T::kCube ? 0xc000u
                        : t.target == T::k1DArray ? 0x10000u : t.target == T::k2DArray || t.target == T::k2DMSArray ? 0x14000u
                        : t.target == T::kRect || t.target == T::k2DMS ? 0x1c000u : 0x4000u;
    const uint32_t depth = t.target == T::kCube ? m.layers / 6 : tex_array(t) || t.target == T::k2DMSArray ? m.layers : m.d;
    w[0] = nv::g80::tic_format(t);
    w[1] = lo(va);
    w[2] = 0x40001000u | type | (t.target == abi::PipeTexTarget::kRect ? 0u : 0x80000000u) | hi(va) | nv::g80::tic2_srgb(t.fmt) |
           (m.tile & 0x0f0u) << 18 | (m.tile & 0xf00u) << 17;
    w[3] = 0x00300000u;
    w[4] = 0x80000000u | m.w;
    w[5] = last << 28 | depth << 16 | m.h;
    w[6] = msv && t.samples == 8 ? 0x88000000u : 0x03000000u; // sampling points (ms_x > 1)
    w[7] = d.chip->cls_3d > 0x5097 ? view_last << 4 | m.first : 0u;
}

// Pipe-owned TIC/TSC pair for (stage, unit); rewritten only when its contents change. May wait.
// levels != 0 samples the block-linear copy of that many levels (tex_ok copy).
bool tex_entry(Device& d, uint32_t s, uint32_t u, const P::TexBinding& tb, uint32_t level, uint32_t levels, bool& written,
               uint32_t& idx) {
    PipeCtx& c = ctx(d);
    Accel& a = *d.accel;
    uint32_t w[16];
    if (tb.tex.samples > 1) {
        const P::Texture& t = tb.tex;
        MsShape ms;
        (void)ms_shape(t.samples, ms);
        const uint32_t kind = ms_kind(t.fmt, t.samples);
        const uint64_t vram = d.scanout_vram + t.mem.vram + ms_layer_bytes(t.fmt, t.width, t.height, ms) * t.first_layer;
        const uint64_t base = kind_base(d, kind);
        if (!base) return no(d, "multisampled texture view");
        TexMip m;
        m.mem.vram = vram, m.va = base + vram, m.w = t.width << ms.sx, m.h = t.height << ms.sy, m.levels = 1;
        m.layers = t.target == abi::PipeTexTarget::k2DMSArray ? P::view_layers(t) : 1;
        make_tic_chain(d, t, m, w);
    } else if (levels && placed(tb.tex)) {
        // the whole chain from the view's first layer; the G80 class starts at the level instead (no layered chains)
        const P::Texture& t = tb.tex;
        const BlDims b = bl_dims(t);
        const bool rebase = d.chip->cls_3d <= 0x5097 && level;
        BlLevel lv;
        TexMip m;
        m.mem.vram = d.scanout_vram + t.mem.vram + (rebase ? bl_offset(b, level, 0, lv) : bl_offset(b, 0, b.d3 ? 0 : t.first_layer, lv));
        m.tile = lv.tile, m.b128 = b.bpp == 16, m.zeta = zeta_fmt(t.fmt);
        m.w = mip(t.width, rebase ? level : 0), m.h = mip(t.height, rebase ? level : 0);
        m.d = b.d3 ? mip(t.depth, rebase ? level : 0) : 1, m.layers = tex_layers(t);
        m.levels = rebase ? levels : b.levels, m.first = rebase ? 0 : level, m.count = levels;
        make_tic_chain(d, t, m, w);
    } else if (levels) {
        const P::Texture& t = tb.tex;
        const uint32_t bytes = P::fmt_info(t.fmt).bytes;
        uint64_t lvl[abi::kMaxTexLevels];
        if (levels > abi::kMaxTexLevels) return false;
        for (uint32_t l = 0; l < levels; ++l) lvl[l] = d.scanout_vram + t.mem.vram + tex_off(t, level + l);
        const uint32_t last = level + levels - 1;
        const uint64_t span = lvl[levels - 1] - lvl[0] + P::level_bytes(t.fmt, t.width, t.height, last) *
                                                             tex_slices(t, last) * tex_layers(t);
        const TexMip* m =
            mip_chain(d, lvl, levels, mip(t.width, level), mip(t.height, level), tex_slices(t, level), bytes, span,
                      zeta_fmt(t.fmt), tex_layers(t), P::fmt_info(t.fmt).compressed ? 4u : 1u);
        if (!m) return false;
        make_tic_chain(d, t, *m, w);
    } else {
        make_tic(d, tb.tex, level, w);
    }
    if (tb.samp.unnormalized) w[2] &= ~0x80000000u; // NORMALIZED_COORDS
    nv::g80::make_tsc(tb.samp, tb.tex, w + 8);
    PipeCtx::TexCache& tc = c.tex[s][u];
    const uint16_t owner = static_cast<uint16_t>(s * kTicUnits + u + 1);
    idx = nv::tex_cache_update(d, a.txc.vram, kTexAccel, kTexPipe, tc, c.tex_seq, c.tex_owner, c.tex_next, owner, w,
                               written, [&](uint32_t seq) { wait_seq(d, seq); });
    return true;
}

// ---- vertex input (nv50_vertex_arrays_validate): array L feeds attribute L ----

// TSC slot u / TIC slot i of a stage bound to an entry: a changed entry content takes a TSC or TIC flush instead
void bind_tsc(Pb& pb, PipeCtx& c, uint32_t s, uint32_t u, uint32_t w) {
    if (c.tsc_bound[s][u] != w) pb.mthd(k3d, mBindTsc + kHwStage[s] * 8, w), c.tsc_bound[s][u] = w;
}
void bind_tic(Pb& pb, PipeCtx& c, uint32_t s, uint32_t i, uint32_t w) {
    if (c.tic_bound[s][i] != w) pb.mthd(k3d, mBindTic + kHwStage[s] * 8, w), c.tic_bound[s][i] = w;
}

bool emit_vertex(Device& d, Pb& pb, const P::State& st, const Prog& vp) {
    PipeCtx& c = ctx(d);
    uint32_t fetch = 0, inst = 0;
    // The VP runs with attribute 0 enabled when it reads none (emit_program): give it a constant.
    const bool none = !vp.p.attr_en[0] && !vp.p.attr_en[1] && !vp.p.builtin_en;
    for (uint32_t loc = 0; loc < P::kMaxAttribs; ++loc) {
        if (!attr_used(vp, loc) && !(none && !loc)) continue;
        const P::Attrib* at = nullptr;
        for (uint32_t i = 0; i < st.nattrib; ++i)
            if (st.attrib[i].location == loc) at = &st.attrib[i];
        uint32_t* const known = c.vtx[loc];
        const bool same = c.vtx_known >> loc & 1;
        if (!at || !st.vb[at->slot].mem.size || none) {
            const uint32_t w[7] = {kAttrConst, st.attrib_value[loc][0], st.attrib_value[loc][1], st.attrib_value[loc][2],
                                   st.attrib_value[loc][3], 0, 0};
            if (same && same_words(known, w, 7)) continue;
            pb.mthd(k3d, mVtxAttrib + loc * 4, w[0]);
            pb.mthd(k3d, mVtxAttr4f + loc * 16, w[1], w[2], w[3], w[4]);
            __builtin_memcpy(known, w, sizeof(w)), c.vtx_known |= 1u << loc;
            continue;
        }
        const P::VertexBuffer& vb = st.vb[at->slot];
        uint32_t size, type;
        bool bgra;
        if (!nv::g80::vtx_code(at->fmt, size, type, bgra)) return false;
        const uint64_t va = va_of(d, vb.mem.vram) + at->offset, end = va_of(d, vb.mem.vram) + vb.mem.size - 1;
        const uint32_t w[7] = {size << 19 | (type | type << 3) << 25 | (bgra ? 0x80000000u : 0u) | loc,
                               0x20000000u | vb.stride, hi(va), lo(va), vb.divisor, hi(end), lo(end)};
        fetch |= 1u << loc;
        if (vb.divisor) inst |= 1u << loc;
        if (same && same_words(known, w, 7)) continue;
        pb.mthd(k3d, mVtxAttrib + loc * 4, w[0]);
        pb.mthd(k3d, mVtxFetch + loc * 16, w[1], w[2], w[3], w[4]);
        pb.mthd(k3d, mVtxLimit + loc * 8, w[5], w[6]);
        __builtin_memcpy(known, w, sizeof(w)), c.vtx_known |= 1u << loc;
    }
    for (uint32_t loc = 0; loc < P::kMaxAttribs; ++loc) {
        if ((c.fetch_mask & ~fetch) >> loc & 1) pb.mthd(k3d, mVtxFetch + loc * 16, 0), c.vtx_known &= ~(1u << loc);
        if ((c.inst_mask ^ inst) >> loc & 1) pb.mthd(k3d, mVtxPerInstance + loc * 4, inst >> loc & 1);
    }
    c.fetch_mask = fetch, c.inst_mask = inst;
    return true;
}


} // namespace fb::nvt::pipe_int
