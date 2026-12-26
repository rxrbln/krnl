// AMD R600/R700: multisampling: sample locations, CMASK and FMASK of multisampled colour, resolves
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "r600_internal.h"

namespace fb::r600 {

namespace P = gpu::pipe;
using namespace reg;

namespace {

// A location of pipe::sample_positions as a 4-bit offset from the pixel centre in 1/16 pixel
int32_t loc16(float p) { return static_cast<int32_t>(p * 16.0f + 0.5f) - 8; }

// The CMASK state Mesa starts multisampled colour with ("compressed", UNVERIFIED: Mesa r600_texture.c:1034)
constexpr uint8_t kCmaskInit = 0xcc;

void fill(R600Dev* d, uint64_t off, uint64_t bytes, uint8_t v) {
    volatile uint8_t* p = d->vram + off;
    for (uint64_t i = 0; i < bytes; ++i) p[i] = v;
}

// CMASK and FMASK for a single-sampled resolve destination of w x h on R6xx, which locks up without them
// (UNVERIFIED: Mesa r600_state.c:998-1040, sized for 8 samples as there)
bool dummy_masks(R600Dev* d, Image& dst) {
    Surf m;
    m.bpe = dst.bpe, m.samples = 8, m.bytes = 0, m.align = 256;
    if (!ms_meta(m, dst.pitch, dst.rows, d->tiling)) return false;
    if (m.bytes > d->dummy_mask_bytes) {
        uint64_t off;
        if (!d->base.vram_take || !d->base.vram_take(&d->base, m.bytes, m.align, off)) return false;
        if (d->dummy_mask_bytes) retire_later(d, d->dummy_mask, d->dummy_mask_bytes);
        d->dummy_mask = off, d->dummy_mask_bytes = m.bytes;
        fill(d, off, m.bytes, kCmaskInit);
    }
    dst.fmask = d->dummy_mask + m.fmask_off, dst.cmask = d->dummy_mask + m.cmask_off, dst.cmask_bytes = m.cmask_bytes;
    dst.mask_word = m.cmask_block_max | m.fmask_tile_max << 12;
    return true;
}

int64_t max3(int64_t a, int64_t b, int64_t c) { return a > b ? (a > c ? a : c) : (b > c ? b : c); }
int64_t min4(int64_t a, int64_t b, int64_t c, int64_t e) {
    const int64_t m = a < b ? a : b, n = c < e ? c : e;
    return m < n ? m : n;
}

// Rows [y0, y1) and columns [x0, x1) of an unscaled blit's destination within dst, the clip and the source
bool blit_area(const P::Blit& b, const P::Surface& ds, const P::Surface& ss, int64_t& x0, int64_t& y0, int64_t& x1,
               int64_t& y1, int64_t& dx, int64_t& dy) {
    if (b.dst[2] <= b.dst[0] || b.dst[3] <= b.dst[1] || b.src[2] - b.src[0] != b.dst[2] - b.dst[0] ||
        b.src[3] - b.src[1] != b.dst[3] - b.dst[1])
        return false;
    dx = int64_t{b.src[0]} - b.dst[0], dy = int64_t{b.src[1]} - b.dst[1];
    x0 = max3(b.dst[0], b.clip.x, -dx), y0 = max3(b.dst[1], b.clip.y, -dy);
    x1 = min4(b.dst[2], int64_t{b.clip.x} + b.clip.w, ds.width, int64_t{ss.width} - dx);
    y1 = min4(b.dst[3], int64_t{b.clip.y} + b.clip.h, ds.height, int64_t{ss.height} - dy);
    return true;
}

uint8_t log2_samples(uint32_t n) {
    uint8_t l = 0;
    while ((1u << l) < n) ++l;
    return l;
}

// The rectangle of draw_rects for an unscaled blit area
void blit_rect(int64_t x0, int64_t y0, int64_t x1, int64_t y1, int64_t dx, int64_t dy, uint32_t r[6]) {
    r[0] = static_cast<uint32_t>(x0), r[1] = static_cast<uint32_t>(y0), r[2] = static_cast<uint32_t>(x1 - x0);
    r[3] = static_cast<uint32_t>(y1 - y0), r[4] = static_cast<uint32_t>(x0 + dx), r[5] = static_cast<uint32_t>(y0 + dy);
}

// Sample 0 of multisampled depth into a single-sampled DB surface, or each sample into that of a multisampled one
// (PA_SC_AA_MASK): the source read as a DIM 2D_MSAA texture by TEX_INST_LD with the sample in W (R6xx registers
// SQ_TEX_RESOURCE, R600 ISA; UNVERIFIED LAST_LEVEL = log2 samples: Mesa r600_state.c:803), Z and the stencil
// reference exported. Without HTILE nothing is compressed, so the DB's depth decompression, which locks up with
// multisampling on R6xx (Mesa r600_blit.c:129), is not needed
bool resolve_zs(R600Dev* d, const P::Surface& ds, const P::Surface& ss, const P::Blit& b) {
    FbDev* self = &d->base;
    if (ds.fmt != ss.fmt || ds.layers != 1 || ss.layers != 1) return pipe_decline(*self, "resolve: depth format or layers");
    if (ds.samples > 1 && ds.samples != ss.samples) return pipe_decline(*self, "copy: depth sample counts");
    int64_t x0, y0, x1, y1, dx, dy;
    if (!blit_area(b, ds, ss, x0, y0, x1, y1, dx, dy)) return pipe_decline(*self, "resolve: scaled or mirrored");
    Depth z;
    P::Texture t;
    Image src;
    zs_texture(ss, t);
    if (!depth_image(d, ds, z) || !tex_image(d, t, 0, 0, true, src)) return pipe_decline(*self, "resolve: depth layout");
    if (x0 >= x1 || y0 >= y1) return true;
    const bool want_z = b.mask & abi::kPipeBlitDepth, want_s = z.stencil && (b.mask & abi::kPipeBlitStencil);
    if (!want_z && !want_s) return true;
    retire(d);
    Image zv = src;
    zv.dim = 6, zv.depth = 1, zv.tile_type = 1, zv.base_level = 0, zv.last_level = log2_samples(src.samples), zv.mip_off = src.off;
    zv.swap = 0, zv.sel[0] = kSelX, zv.sel[1] = zv.sel[2] = kSel0, zv.sel[3] = kSel1;
    const uint32_t k = z.format == kDepth8_24 ? 1 : z.format == kDepthX24_8_32Float ? 2 : 0;
    zv.format = z.format == kDepth16 ? kFmt16 : k == 1 ? kFmt8_24 : k == 2 ? kFmtX24_8_32Float : kFmt32Float;
    zv.number = z.format == kDepth16 || k == 1 ? kNumUnorm : kNumFloat;
    Image sv = zv; // the raw words for the stencil
    sv.format = k == 2 ? kFmt32_32 : kFmt32, sv.number = kNumUint;
    for (uint32_t c = 0; c < 4; ++c) sv.sel[c] = static_cast<uint8_t>(c < 2 ? kSelX + c : kSel0);
    RectShader ps;
    ps.off = d->ps_resolve_zs[k], ps.gprs = d->ps_resolve_zs_gprs[k], ps.tex = &zv, ps.tex2 = k ? &sv : nullptr;
    ps.zs_out = true, ps.zs_out_format = z.format, ps.out_depth = want_z, ps.out_stencil = want_s;
    uint32_t rect[6];
    blit_rect(x0, y0, x1, y1, dx, dy, rect);
    for (uint32_t s = 0; s < (ds.samples > 1 ? ds.samples : 1u); ++s) {
        const float k[4] = {static_cast<float>(s), 0, 0, 0};
        ps.consts = k, ps.nconst = 1, ps.sample_mask = ds.samples > 1 ? 1u << s : 0u;
        if (!draw_rects(d, z.img, ps, rect, 1)) return false;
    }
    return true;
}

// Colour of one format sample by sample, by TEX_INST_LD of the source (2D_MSAA after SPECIAL_EXPAND_SAMPLES, or
// single-sampled at LOD 0) into the samples of PA_SC_AA_MASK: sample 0 of integers (resolves do not average them),
// each sample of a multisampled destination, or a single-sampled source into all of them
bool copy_samples(R600Dev* d, Image& dst, Image& src, int64_t x0, int64_t y0, int64_t x1, int64_t y1, int64_t dx, int64_t dy) {
    if (src.samples > 1) {
        if (!ms_prepare(d, src, false) || !ms_expand(d, src)) return false;
        src.dim = 6, src.depth = 1, src.base_level = 0, src.last_level = log2_samples(src.samples), src.mip_off = src.off;
    }
    if (dst.samples > 1 && !ms_prepare(d, dst)) return false;
    make_raw(src), make_raw(dst);
    RectShader ps;
    ps.off = d->ps_copy_sample, ps.gprs = d->ps_copy_sample_gprs, ps.tex = &src;
    uint32_t rect[6];
    blit_rect(x0, y0, x1, y1, dx, dy, rect);
    const bool each = dst.samples > 1 && src.samples > 1;
    for (uint32_t s = 0; s < (each ? dst.samples : 1u); ++s) {
        const float k[4] = {static_cast<float>(s), 0, 0, 0};
        ps.consts = k, ps.nconst = 1, ps.sample_mask = dst.samples < 2 ? 0u : each ? 1u << s : (1u << dst.samples) - 1u;
        if (!draw_rects(d, dst, ps, rect, 1)) return false;
    }
    return true;
}

} // namespace

// The texel of R0.xy at the sample of constant 0.x, as is
bool build_ps_copy_sample(R600Dev* d) {
    isa::Program p(chip(d));
    p.op1(isa::kFltToInt, 1, 0, isa::gpr(0, 0));
    p.op1(isa::kFltToInt, 1, 1, isa::gpr(0, 1));
    p.mov(1, 2, isa::zero()), p.op1(isa::kFltToInt, 1, 3, isa::kconst(0, 0, 0));
    isa::Fetch f;
    f.inst = isa::kTexLd, f.src = 1, f.dst = 0;
    for (bool& n : f.normalized) n = false;
    p.fetch(f, false);
    p.exp(isa::Export::kPixel, 0, 0);
    return store_program(d, p, d->ps_copy_sample, d->ps_copy_sample_gprs);
}

// The sample of constant 0.x at the texel of R0.xy as Z, the stencil from the raw words of resource 1 as the
// reference: k 0 depth alone, 1 Z24S8 (stencil in bits 31:24), 2 Z32F_S8X24 (bits 7:0 of the second word);
// UNVERIFIED layouts as the DB's
bool build_ps_resolve_zs(R600Dev* d) {
    for (uint32_t k = 0; k < 3; ++k) {
        isa::Program p(chip(d));
        p.op1(isa::kFltToInt, 1, 0, isa::gpr(0, 0));
        p.op1(isa::kFltToInt, 1, 1, isa::gpr(0, 1));
        p.mov(1, 2, isa::zero()), p.op1(isa::kFltToInt, 1, 3, isa::kconst(0, 0, 0));
        isa::Fetch f;
        f.inst = isa::kTexLd, f.src = 1, f.dst = 0;
        for (bool& n : f.normalized) n = false;
        f.dst_sel[1] = f.dst_sel[2] = f.dst_sel[3] = 7;
        p.fetch(f, false);
        if (k) {
            isa::Fetch g = f;
            g.resource = 1, g.dst = 2, g.dst_sel[1] = 1;
            p.fetch(g, false);
            if (k == 1) p.op2(isa::kLshrInt, 0, 1, isa::gpr(2, 0), isa::lit(24));
            else p.op2(isa::kAndInt, 0, 1, isa::gpr(2, 1), isa::lit(0xff));
        }
        const uint8_t sel[4] = {0, static_cast<uint8_t>(k ? 1 : 7), 7, 7};
        p.exp(isa::Export::kPixel, 61, 0, 1, sel);
        if (!store_program(d, p, d->ps_resolve_zs[k], d->ps_resolve_zs_gprs[k])) return false;
    }
    return true;
}

void emit_msaa(Commands& c, uint32_t samples, bool enable, uint32_t mask, bool a2c, bool line_stipple) {
    uint32_t locs[2] = {}, dist = 0, log2 = 0;
    if (samples > 1) {
        const float(*p)[2] = P::sample_positions(samples);
        for (uint32_t i = 0; i < samples && i < 8; ++i) {
            const int32_t x = loc16(p[i][0]), y = loc16(p[i][1]);
            locs[i / 4] |= (static_cast<uint32_t>(x) & 15u) << (i % 4 * 8) | (static_cast<uint32_t>(y) & 15u) << (i % 4 * 8 + 4);
            const uint32_t ax = static_cast<uint32_t>(x < 0 ? -x : x), ay = static_cast<uint32_t>(y < 0 ? -y : y);
            dist = dist > ax ? dist : ax, dist = dist > ay ? dist : ay;
        }
        while ((1u << log2) < samples) ++log2;
        // the R600 takes the locations from the config registers, the others from the context ones (UNVERIFIED:
        // Mesa r600_state.c:1307)
        if (c.d.family == Family::kR600) {
            if (samples == 2) c.set(kPaScAaSampleLocs2s, locs[0]);
            else if (samples == 4) c.set(kPaScAaSampleLocs4s, locs[0]);
            else c.set(kPaScAaSampleLocs8sWd0, locs, 2);
        }
    }
    if (c.d.family != Family::kR600) c.set(kPaScAaSampleLocsMctx, locs, 2);
    c.set(kPaScAaConfig, log2 | dist << 13); // MSAA_NUM_SAMPLES, MAX_SAMPLE_DIST
    const uint32_t m = mask & ((1u << samples) - 1u);
    c.set(kPaScAaMask, m * 0x01010101u); // the same samples for the four pixels of a quad
    c.set(kPaScModeCntl, (enable && samples > 1 ? 1u : 0u) | (line_stipple ? 4u : 0u)); // MSAA_ENABLE, LINE_STIPPLE_ENABLE
    // ALPHA_TO_MASK_ENABLE, offsets of 50% without dithering (UNVERIFIED: Mesa r600_state.c:394)
    c.set(kDbAlphaToMask, a2c && samples > 1 ? 1u | 0xaau << 8 : 0u);
}

bool ms_prepare(R600Dev* d, const Image& img, bool written) {
    if (img.samples < 2 || !img.cmask_bytes) return true;
    for (R600Dev::MsReady& m : d->ms_ready)
        if (m.cmask == img.cmask) {
            m.compressed |= written;
            return true;
        }
    if (!d->ms_ready.push({img.cmask, written})) return false;
    fill(d, img.cmask, img.cmask_bytes, kCmaskInit);
    return true;
}

// "SPECIAL_EXPAND_SAMPLES: expand to a separate color per sample" (R6xx registers CB_COLOR_CONTROL): the texture
// unit reads sample n at n elements into the pixel, it does not read FMASK
bool ms_expand(R600Dev* d, const Image& img) {
    R600Dev::MsReady* m = nullptr;
    for (R600Dev::MsReady& r : d->ms_ready)
        if (r.cmask == img.cmask) m = &r;
    if (!m || !m->compressed) return true;
    RectShader ps;
    const float black[4] = {};
    ps.off = d->ps_fill, ps.gprs = d->ps_fill_gprs, ps.consts = black, ps.nconst = 1, ps.expand = true;
    const uint32_t rect[6] = {0, 0, img.width, img.height, 0, 0};
    if (!draw_rects(d, img, ps, rect, 1)) return false;
    m->compressed = false;
    return true;
}

void ms_forget(R600Dev* d, uint64_t off, uint64_t bytes) {
    for (uint32_t i = 0; i < d->ms_ready.size();) {
        if (d->ms_ready[i].cmask >= off && d->ms_ready[i].cmask < off + bytes) {
            d->ms_ready[i] = d->ms_ready.back();
            d->ms_ready.pop();
        } else {
            ++i;
        }
    }
}

// Colour resolves of one format: SPECIAL_RESOLVE_BOX where source and destination pixels coincide on a tiled
// destination, else into a tiled copy of the source's size first, then copied; integers and copies into
// multisampled colour by copy_samples, depth and stencil by resolve_zs
bool prog_blit_region(FbDev* self, const P::Surface& ds, const P::Surface& ss, const P::Blit& b) {
    R600Dev* d = reinterpret_cast<R600Dev*>(self);
    if (!d->ready || (ss.samples < 2 && ds.samples < 2)) return false;
    if (b.mask & (abi::kPipeBlitDepth | abi::kPipeBlitStencil)) {
        if (b.mask & abi::kPipeBlitColor) return pipe_decline(*self, "resolve: colour with depth");
        if (ss.samples < 2) return pipe_decline(*self, "copy: single-sampled depth into multisampled");
        return resolve_zs(d, ds, ss, b);
    }
    if (b.mask != abi::kPipeBlitColor || ds.fmt != ss.fmt || ds.layers != 1 || ss.layers != 1)
        return pipe_decline(*self, "resolve: layers or format conversion");
    int64_t x0, y0, x1, y1, dx, dy;
    if (!blit_area(b, ds, ss, x0, y0, x1, y1, dx, dy)) return pipe_decline(*self, "resolve: scaled or mirrored");
    Image src, dst;
    if (!target_image(d, ss, src) || !target_image(d, ds, dst)) return pipe_decline(*self, "resolve: layout");
    if (x0 >= x1 || y0 >= y1) return true;
    retire(d);
    if (ds.samples > 1 || integer_number(src.number)) return copy_samples(d, dst, src, x0, y0, x1, y1, dx, dy);
    if (!ms_prepare(d, src, false)) return false;
    RectShader ps;
    const float black[4] = {};
    ps.off = d->ps_fill, ps.gprs = d->ps_fill_gprs, ps.consts = black, ps.nconst = 1, ps.resolve = &src;
    const uint32_t w = static_cast<uint32_t>(x1 - x0), h = static_cast<uint32_t>(y1 - y0);
    const uint32_t sx = static_cast<uint32_t>(x0 + dx), sy = static_cast<uint32_t>(y0 + dy);
    const bool r6 = !is_r700(d->family);
    if (!dx && !dy && !ds.pitch && dst.mode >= k1dTiledThin1) {
        if (r6 && !dummy_masks(d, dst)) return pipe_decline(*self, "resolve: mask memory");
        const uint32_t rect[6] = {sx, sy, w, h, sx, sy};
        return draw_rects(d, dst, ps, rect, 1);
    }
    P::Texture t;
    t.fmt = ss.fmt, t.width = ss.width, t.height = ss.height, t.driver_layout = true;
    Surf s;
    if (!tex_surf(d, t, s)) return false;
    uint64_t off;
    const uint64_t align = pipe_tex_align(self, t);
    if (!d->base.vram_take || !d->base.vram_take(&d->base, s.bytes, align ? align : 4096, off))
        return pipe_decline(*self, "resolve: memory");
    t.mem = {off, s.bytes};
    Image tmp;
    bool ok = tex_image(d, t, 0, 0, false, tmp) && (!r6 || dummy_masks(d, tmp));
    const uint32_t rect[6] = {sx, sy, w, h, sx, sy};
    ok = ok && draw_rects(d, tmp, ps, rect, 1);
    if (ok) {
        tmp.cmask_bytes = 0, tmp.samples = 1;
        make_raw(tmp), make_raw(dst);
        RectShader copy;
        copy.off = d->ps_copy_int, copy.gprs = d->ps_copy_int_gprs, copy.tex = &tmp;
        const uint32_t to[6] = {static_cast<uint32_t>(x0), static_cast<uint32_t>(y0), w, h, sx, sy};
        ok = draw_rects(d, dst, copy, to, 1);
    }
    retire_later(d, off, s.bytes);
    return ok;
}

} // namespace fb::r600
