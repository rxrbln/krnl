// pipe_draw backend: draw planning, resource binding, depth/stencil acquisition, and draw execution
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/amd-rdna/rdna_pipe3d_internal.h"
#include "drivers/amd-rdna/rdna_vertex.h"
#include "drivers/common/pm4.h"
#include "drivers/common/host_bindings.h"
#include "core/mem.h"
#include "core/util/sw_pipe.h"
#include "core/util/sw_fmt.h"
#include "core/shader/fmath.h"

namespace fb::rdna {
namespace {

using namespace pipe3d;

struct Plan {
    const PsVariant* ps = nullptr;
    const VsVariant* vs = nullptr;
    PassthroughVs* pt_vs = nullptr;
    TessEntry* tess = nullptr;
    GsEntry* gs = nullptr;
    uint32_t width = 0, height = 0, ntargets = 0;
    uint8_t samples = 1;
    bool compute_capture = false;
    bool depth = false, noop = false, sw_geom = false, hw_tess = false, hw_gs = false;
    uint8_t fp16_targets = 0;
};

// Use a typed buffer descriptor so the index can cover the full texel
// range. Apply the view swizzle after format selection.
bool texel_buffer(const Device& d, const P::Texture& t, uint32_t words[4]) {
    const uint32_t stride = P::fmt_info(t.fmt).bytes;
    const char* why = nullptr;
    if (d.isa != Isa::kGfx103 || t.target != abi::PipeTexTarget::kBuffer || !in_vram(d, t.mem) ||
        !stride || uint64_t{stride} * t.width != t.mem.size ||
        !vertex_descriptor(d.isa, t.fmt, stride, vram_mc(d, t.mem.vram), t.mem.size, words, why)) return false;
    const uint32_t sel = words[3] & 0xfffu;
    words[3] &= ~0xfffu;
    for (uint32_t i = 0; i < 4; ++i) {
        const auto c = t.swizzle[i];
        const uint32_t chan = c <= abi::kPipeSwzA ? (sel >> (3 * c)) & 7u : uint32_t{c == abi::kPipeSwz1};
        words[3] |= chan << (3 * i);
    }
    return true;
}

// Linear MSAA stores a contiguous plane per sample. Bind just the
// selected layer as packed depth/stencil or typed RGBA8.
bool linear_ms_plane(const Device& d, const P::Texture& t, uint32_t words[8]) {
    const uint32_t pitch = P::linear_pitch(t, 0);
    const bool rgba = t.fmt == F::kR8G8B8A8Unorm || t.fmt == F::kB8G8R8A8Unorm;
    if (d.isa != Isa::kGfx103 || t.driver_layout || t.driver_zs || t.tiling ||
        (!rgba && t.fmt != F::kZ24UnormS8Uint) || t.samples <= 1 || t.samples > 8 ||
        !t.width || !t.height || t.width > 16384 || t.height > 16384 ||
        t.levels != 1 || t.base_level || t.first_layer >= t.depth || P::view_layers(t) != 1 ||
        (pitch & 3u) || pitch < t.width * 4 || !in_vram(d, t.mem)) return false;
    const auto gb = t.stencil ? abi::kPipeSwz0 : abi::kPipeSwzR;
    if (rgba) {
        if (t.stencil) return false;
        for (unsigned i = 0; i < 4; ++i) if (t.swizzle[i] != i) return false;
    } else if (t.swizzle[0] != abi::kPipeSwzR || t.swizzle[1] != gb ||
        t.swizzle[2] != gb || t.swizzle[3] != abi::kPipeSwz1) return false;
    const uint64_t bytes = uint64_t{pitch} * t.height * t.samples;
    if (bytes > UINT32_MAX) return false;
    const uint64_t off = t.first_layer * bytes;
    const char* why;
    if (off > t.mem.size || bytes > t.mem.size - off ||
        !vertex_descriptor(d.isa, rgba ? t.fmt : F::kR32Uint, 4, vram_mc(d, t.mem.vram) + off, bytes, words, why)) return false;
    words[4] = t.width, words[5] = t.height, words[6] = pitch / 4;
    words[7] = (t.samples << 3) | (rgba ? 4u : 0u) | 1u | (t.stencil ? 2u : 0u); // native MSAA has word 7 clear
    return true;
}

// Non-indexed lists have a unique, ordered record number in v0.
// Keep indexed draws and incomplete primitives on the assembly path.
bool vertex_capture(const Device& d, const P::State& st, const P::Draw& draw) {
    const auto& so = st.so;
    const auto& b = so.buf[0];
    using M = abi::PipePrim;
    const unsigned width = draw.prim == M::kPoints ? 1 : draw.prim == M::kLines ? 2 : draw.prim == M::kTriangles ? 3 : 0;
    if (d.isa != Isa::kGfx103 || !width || draw.indexed || draw.instances != 1 || draw.count % width ||
        so.nbuf != 1 || !so.ndecl || b.stream || !b.stride || ((b.mem.vram | b.stride) & 3) ||
        !in_vram(d, b.mem) || !st.vs_ir->sbufs.empty() || !st.vs_ir->images.empty() ||
        uint64_t{draw.count} * b.stride > UINT32_MAX ||
        (uint64_t{so.append ? so.vertices[0] : 0} + draw.count) > b.mem.size / b.stride) return false;
    for (uint32_t i = 0; i < so.ndecl; ++i) {
        const auto& c = so.decl[i];
        if (c.buffer || c.stream || !c.count || c.first + c.count > 4 || c.offset + c.count * 4u > b.stride) return false;
    }
    return true;
}

const char* plan_draw(Device& d, const P::State& st, const P::Draw& draw, Plan& pl) {
    if (st.so.nbuf && stream_draw(d, st, draw, nullptr)) {
        pl.compute_capture = true;
        return nullptr;
    }
    if (!d.gfx.ready) return "graphics ring lost";
    if (!st.vs || !st.fs || !st.vs_ir || !st.fs_ir) return "fixed function";
    // Layer and viewport outputs select a render slice and viewport per
    // primitive. Use the span path so each submission binds the right pair.
    const auto& last = st.gs_ir ? *st.gs_ir : st.tes_ir ? *st.tes_ir : *st.vs_ir;
    bool spans = false, primitive_id = false;
    for (const auto& o : last.outputs) {
        spans |= d.isa == Isa::kGfx103 && (o.sem == S::Sem::kLayer || o.sem == S::Sem::kViewport);
        primitive_id |= o.sem == S::Sem::kPrimitiveId;
    }
    for (const auto& in : st.fs_ir->inputs) {
        if (in.sem != S::Sem::kPrimitiveId) continue;
        if (!st.gs_ir || !primitive_id) return "generated primitive ID";
        spans = true;
    }
    const bool want_tess = !spans && d.isa == Isa::kGfx103 && st.tes_ir && st.tcs_ir && !st.gs_ir &&
                           draw.prim == abi::PipePrim::kPatches && st.patch_vertices >= 1 && st.patch_vertices <= 32 &&
                           !st.count_prims && !st.count_stats && !st.so.nbuf && st.views == 1 &&
                           !(st.rs.flags & abi::kPipeRsDiscard) &&
                           st.vs_ir->sbufs.empty() && st.vs_ir->images.empty() && st.vs_ir->samplers.empty() &&
                           st.tcs_ir->sbufs.empty() && st.tcs_ir->images.empty() && st.tcs_ir->samplers.empty() &&
                           st.tes_ir->images.empty();
    const bool want_gs = !spans && d.isa == Isa::kGfx103 && st.gs_ir && (bool(st.tcs_ir) == bool(st.tes_ir)) &&
                         (!st.tes_ir || (draw.prim == abi::PipePrim::kPatches && st.patch_vertices >= 1 && st.patch_vertices <= 32)) &&
                         !st.count_prims && !st.count_stats && !st.so.nbuf && st.views == 1 &&
                         !(st.rs.flags & abi::kPipeRsDiscard) &&
                         st.vs_ir->sbufs.empty() && st.vs_ir->images.empty() && st.vs_ir->samplers.empty() &&
                         (!st.tcs_ir || (st.tcs_ir->sbufs.empty() && st.tcs_ir->images.empty() && st.tcs_ir->samplers.empty())) &&
                         (!st.tes_ir || (st.tes_ir->sbufs.empty() && st.tes_ir->images.empty() && st.tes_ir->samplers.empty())) &&
                         st.gs_ir->sbufs.empty() && st.gs_ir->images.empty() && st.gs_ir->samplers.empty();
    bool sw_geom = (spans || st.gs_ir || st.tcs_ir || st.tes_ir) && !want_tess && !want_gs;
    pl.sw_geom = sw_geom;
    pl.hw_tess = want_tess || (want_gs && st.tes_ir != nullptr);
    pl.hw_gs = want_gs;
    if (st.so.nbuf && !(sw_geom && st.tes_ir && st.gs_ir) && (sw_geom || !vertex_capture(d, st, draw))) return st.gs_ir ? "geometry stream output" : st.tes_ir ? "tessellation stream output" : "vertex stream output";
    if (!st.views || st.views > abi::kPipeMaxViewports) return "viewports";
    const uint32_t rs = st.rs.flags;
    if (rs & abi::kPipeRsDiscard) {
        if (!st.so.nbuf && !st.gfx_stores && !st.count_stats && !st.count_prims) {
            pl.noop = true;
            return nullptr;
        }
    }
    const bool is_pt = draw.prim == abi::PipePrim::kPoints;
    const bool is_line = draw.prim == abi::PipePrim::kLines || draw.prim == abi::PipePrim::kLineStrip ||
                         draw.prim == abi::PipePrim::kLineLoop;
    const bool is_adj = draw.prim == abi::PipePrim::kLinesAdj || draw.prim == abi::PipePrim::kLineStripAdj ||
                        draw.prim == abi::PipePrim::kTrianglesAdj || draw.prim == abi::PipePrim::kTriangleStripAdj;
    if (!sw_geom && !pl.hw_tess) {
        if (draw.prim > abi::PipePrim::kPolygon && (!want_gs || !is_adj)) return "primitive type";
        const uint32_t min_verts = is_pt ? 1u : is_line ? 2u
                                   : (draw.prim == abi::PipePrim::kTrianglesAdj || draw.prim == abi::PipePrim::kTriangleStripAdj) ? 6u
                                   : (draw.prim == abi::PipePrim::kQuads || draw.prim == abi::PipePrim::kQuadStrip ||
                                      draw.prim == abi::PipePrim::kLinesAdj || draw.prim == abi::PipePrim::kLineStripAdj) ? 4u : 3u;
        if (draw.count < min_verts) {
            pl.noop = true;
            return nullptr;
        }
    } else if (pl.hw_tess) {
        if (draw.count < st.patch_vertices) {
            pl.noop = true;
            return nullptr;
        }
    } else if (draw.prim == abi::PipePrim::kPatches && (!st.tes_ir || !st.patch_vertices)) {
        return "primitive type";
    }
    const bool poly_pt = st.rs.poly_front == abi::PipePolyMode::kPoint || st.rs.poly_back == abi::PipePolyMode::kPoint;
    const bool poly_line = st.rs.poly_front == abi::PipePolyMode::kLine || st.rs.poly_back == abi::PipePolyMode::kLine;
    if ((is_line || poly_line || sw_geom) && (rs & (abi::kPipeRsLineSmooth | abi::kPipeRsLineStipple))) return "line state";
    if ((is_pt || poly_pt || sw_geom) && (rs & abi::kPipeRsPointSmooth)) return "point state";
    if ((is_pt || poly_pt || sw_geom) && (rs & abi::kPipeRsProgPointSize) && d.isa != Isa::kGfx103) return "point state";
    if (rs & abi::kPipeRsPolyStipple) return "polygon stipple";
    const uint32_t samples = P::target_samples(st);
    if (samples != 1 && samples != 2 && samples != 4 && samples != 8)
        return "multisampling";
    pl.samples = static_cast<uint8_t>(samples);
    if (samples == 1 && !(st.ms.mask & 1)) return "sample mask";
    const auto& sten = P::stencil_target(st);
    if (st.ds.stencil && (!st.zs.valid() || (samples == 1 && !P::fmt_has_stencil(sten.fmt)))) return "stencil";
    // Targets: linear 256-byte aligned (1x) or native 64 KiB tiled (2x/4x/8x) in VRAM.
    pl.width = pl.height = UINT32_MAX;
    for (uint32_t i = 0; i < st.ncolor && i < P::kMaxTargets; ++i) {
        const auto& c = st.color[i];
        if (!c.valid()) continue;
        const FormatInfo* f;
        if (!target_format(c.fmt, f)) return "target format";
        if (samples > 1) {
            MsLayout ml;
            if (!ms_surf_ok(d, c, samples, ml, sw_geom) || ml.depth) return "multisampled target layout";
        } else {
            if (c.tiling || c.driver_zs || !c.pitch || (!sw_geom && c.layers != 1) || !c.layers) return "target layout";
            if ((c.pitch & 255) || (c.layers > 1 && (!c.layer_stride || (c.layer_stride & 255)))) return "target pitch";
            if (!in_vram(d, c.mem)) return "target memory";
            if (vram_mc(d, c.mem.vram) & 255) return "target alignment";
            const uint64_t plane_bytes = uint64_t{c.pitch} * (c.height - 1) + uint64_t{c.width} * P::fmt_info(c.fmt).bytes;
            const uint64_t total_bytes = (c.layers > 1 ? uint64_t{c.layer_stride} * (c.layers - 1) : 0u) + plane_bytes;
            if (c.width > 16384 || c.height > 16384 || total_bytes > c.mem.size) return "target extent";
        }
        const auto& b = st.blend[i];
        // On Navi 23, a 32-bit ABGR export corrupts blending into adjacent pixels
        // on a linear RGBA8 target. Use a packed FP16 export for this case.
        if (d.isa == Isa::kGfx103 && b.enable && !b.logic && !P::fmt_is_integer(c.fmt)) {
            if (f->cb == 10 && f->number == 0) pl.fp16_targets |= b.dual_source() ? 3u : 1u << i;
            else if (c.fmt != F::kR32G32B32A32Float) return "GFX10.3 color blending";
        }
        uint32_t ctl;
        const char* why = nullptr;
        if (i && b.dual_source()) return "dual-source blending on target";
        if (!P::fmt_is_integer(c.fmt) && !b.logic && !blend_control(d.isa, b, ctl, why)) return why;
        if (b.logic && P::fmt_info(c.fmt).kind == P::kFloat) return "logic op on float target";
        if (c.width < pl.width) pl.width = c.width;
        if (c.height < pl.height) pl.height = c.height;
        pl.ntargets = i + 1;
    }
    pl.depth = st.zs.valid() && (st.ds.depth_test || st.ds.bounds || st.ds.stencil);
    if (pl.depth) {
        const auto& z = st.zs;
        if (samples > 1) {
            MsLayout ml;
            if (!ms_surf_ok(d, z, samples, ml, sw_geom) || (!ml.depth && !ml.stencil)) return "multisampled depth layout";
            if (st.ds.stencil && !st.stencil.valid() && !ml.stencil) return "stencil format";
            if (st.ds.stencil && st.stencil.valid() &&
                (sten.layer != z.layer || !ms_surf_ok(d, sten, samples, ml, sw_geom) || !ml.stencil))
                return "multisampled stencil layout";
        } else {
            if (z.fmt != F::kZ16Unorm && z.fmt != F::kZ24UnormS8Uint && z.fmt != F::kZ32Float && z.fmt != F::kZ32FloatS8X24Uint)
                return "depth format";
            if (z.tiling || z.driver_zs || !z.pitch || (!sw_geom && z.layers != 1) || !z.layers || !in_vram(d, z.mem))
                return "depth layout";
            if (st.ds.stencil && st.stencil.valid() && (sten.tiling || sten.driver_zs || !sten.pitch ||
                sten.layers != 1 || !in_vram(d, sten.mem))) return "stencil layout";
            if (z.layers > 1) {
                const uint64_t plane_bytes = uint64_t{z.pitch} * (z.height - 1) + uint64_t{z.width} * P::fmt_info(z.fmt).bytes;
                if (!z.layer_stride || uint64_t{z.layer_stride} * (z.layers - 1) + plane_bytes > z.mem.size)
                    return "depth layout";
            }
        }
        if (!pl.ntargets) pl.width = z.width, pl.height = z.height;
        if (z.width != pl.width || z.height != pl.height) return "depth size";
    }
    if (!pl.ntargets && !pl.depth) pl.width = pl.height = (rs & abi::kPipeRsDiscard) ? 1u : 16384u;
    if (pl.width > 16384 || pl.height > 16384 || !pl.width || !pl.height) return "target size";
    // Viewport within the signed rasterizer range.
    auto fits = [](float v) { return v >= -32768.0f && v < 32768.0f; };
    for (uint32_t vi = 0; vi < st.views; ++vi) {
        const auto& vp = P::view(st, vi).vp;
        if (!(vp.w > 0) || vp.h == 0 || !fits(vp.x) || !fits(vp.y) || !fits(vp.x + vp.w) || !fits(vp.y + vp.h) ||
            !(vp.znear >= 0 && vp.znear <= 1 && vp.zfar >= 0 && vp.zfar <= 1)) return "viewport";
    }
    // Select the base-level variant only when every bound pixel sampler permits it.
    bool single_level = d.isa == Isa::kGfx103 && !st.fs_ir->samplers.empty();
    // Textures of both vertex and pixel shaders (only FS for sw_geom, since VS/TCS/TES/GS sample in CPU).
    for (uint32_t stg = sw_geom ? 1u : 0u; stg < 2; ++stg) {
        const auto& smps = stg ? st.fs_ir->samplers : st.vs_ir->samplers;
        for (const auto& smp : smps) {
            if (smp.unit >= P::kMaxUnits) return "texture unit";
            const auto& b = st.tex[stg][smp.unit];
            if (!b.bound()) continue;
            uint64_t off, bytes;
            uint32_t samp[4];
            const char* why = nullptr;
            if (smp.target == S::TexTarget::k2DMS && b.tex.samples > 1 && !b.tex.driver_layout) {
                uint32_t words[8];
                if (linear_ms_plane(d, b.tex, words)) continue;
            }
            if (smp.target == S::TexTarget::kBuffer) {
                if (!texel_buffer(d, b.tex, samp)) return "texel buffer";
                continue;
            }
            if (!image_view(b.tex, off, bytes, why) || !sampler_descriptor(d.isa, b, samp, why, true)) return why;
            if (!in_vram(d, b.tex.mem)) return "texture memory";
            const uint32_t last = b.tex.max_level < b.tex.levels - 1 ? b.tex.max_level : b.tex.levels - 1;
            if (last > b.tex.base_level) {
                if (stg == 1 && b.samp.mip != abi::PipeMipFilter::kNone) single_level = false;
                if (last - b.tex.base_level > 15u) return "mipmapped texture";
                for (uint32_t lvl = b.tex.base_level + 1u; lvl <= last; ++lvl) {
                    P::Texture tk = b.tex;
                    tk.base_level = static_cast<uint8_t>(lvl);
                    if (!image_view(tk, off, bytes, why)) return why;
                }
            }
        }
    }
    if (!sw_geom) {
        // Vertex buffers in VRAM, formats, strides and alignment the typed V# takes.
        for (uint32_t a = 0; a < st.nattrib; ++a) {
            const auto& at = st.attrib[a];
            if (at.slot >= P::kMaxVertexBuffers) return "vertex buffer";
            const auto& vb = st.vb[at.slot];
            if (!in_vram(d, vb.mem)) return "vertex buffer memory";
            uint32_t w[4];
            const char* why = nullptr;
            if (!vertex_descriptor(d.isa, at.fmt, vb.stride, vram_mc(d, vb.mem.vram) + at.offset, vb.mem.size, w, why)) return why;
        }
        if (draw.indexed) {
            const uint32_t n = st.ib.index_bytes;
            const uint64_t first = uint64_t{draw.first} * n;
            if (!in_vram(d, st.ib.mem) || d.high_range(st.ib.mem.vram, st.ib.mem.size) || (n != 1 && n != 2 && n != 4) ||
                first > st.ib.mem.size || uint64_t{draw.count} * n > st.ib.mem.size - first)
                return "index buffer memory";
        }
    }
    S::LinearImages stage_imgs[2]{};
    for (uint32_t s = sw_geom ? 1u : 0u; s < 2; ++s) {
        const auto& ir = *(s ? st.fs_ir : st.vs_ir);
        for (const auto& u : ir.cbufs) {
            if (u.binding >= P::kMaxCbufs) return "constant buffer";
            const auto& c = st.cb[s][u.binding];
            if (!c.cpu && c.bytes && !in_vram(d, c.mem)) return "constant buffer memory";
        }
        for (const auto& sb : ir.sbufs) {
            if (sb.binding >= P::kMaxGfxStorageBufs) return "storage buffer";
            const auto& b = st.gfx_sbuf[s][sb.binding];
            if (b.size && !in_vram(d, b)) return "storage buffer memory";
        }
        if (!ir.images.empty()) {
            if (!stage_imgs[s].plan(ir, st.gfx_img[s])) return "storage image";
            for (const auto& im : ir.images) {
                const auto& m = st.gfx_img[s][im.unit].tex.mem;
                if (m.size && !in_vram(d, m)) return "storage image memory";
            }
        }
    }
    if (pl.hw_tess) {
        const uint32_t stgs[2] = {P::kStageTcs, P::kStageTes};
        for (uint32_t stg : stgs) {
            const auto& ir = *(stg == P::kStageTcs ? st.tcs_ir : st.tes_ir);
            for (const auto& u : ir.cbufs) {
                if (u.binding >= P::kMaxCbufs) return "constant buffer";
                const auto& c = st.cb[stg][u.binding];
                if (!c.cpu && c.bytes && !in_vram(d, c.mem)) return "constant buffer memory";
            }
            for (const auto& sb : ir.sbufs) {
                if (sb.binding >= P::kMaxGfxStorageBufs) return "storage buffer";
                const auto& b = st.gfx_sbuf[stg][sb.binding];
                if (b.size && !in_vram(d, b)) return "storage buffer memory";
            }
            for (const auto& smp : ir.samplers) {
                if (smp.unit >= P::kMaxUnits) return "texture unit";
                const auto& b = st.tex[stg][smp.unit];
                if (!b.bound()) continue;
                uint64_t off, bytes;
                uint32_t samp[4];
                const char* why_t = nullptr;
                if (!image_view(b.tex, off, bytes, why_t) || !sampler_descriptor(d.isa, b, samp, why_t)) return why_t;
                if (!in_vram(d, b.tex.mem)) return "texture memory";
            }
        }
    }
    if (want_gs) {
        for (const auto& u : st.gs_ir->cbufs) {
            if (u.binding >= P::kMaxCbufs) return "constant buffer";
            const auto& c = st.cb[P::kStageGs][u.binding];
            if (!c.cpu && c.bytes && !in_vram(d, c.mem)) return "constant buffer memory";
        }
    }
    PixelKey key;
    key.single_level = single_level;
    key.flat_colors = rs & abi::kPipeRsFlatShade;
    key.alpha_to_one = st.ms.alpha_to_one;
    key.fp16_targets = pl.fp16_targets;
    key.dual_source = d.isa == Isa::kGfx103 && pl.ntargets && st.blend[0].dual_source();
    key.flip_y = P::coord_rows(st.rs.flags, st.rs.coord_row, pl.height).scale < 0.0f;
    key.samples = pl.samples;
    key.targets = static_cast<uint8_t>(pl.ntargets ? pl.ntargets : 1);
    const char* why = nullptr;
    pl.ps = pixel_variant(d, *prog(st.fs), key, stage_imgs[1], why);
    if (!pl.ps) return why;
    if (want_gs) {
        pl.gs = gs_variant(d, st, pl.ps->ps, why);
        if (pl.gs) return nullptr;
        // Fall back to sw_geom if native HW GS declined this shader/layout.
        pl.hw_gs = false;
        pl.hw_tess = false;
        pl.sw_geom = true;
        sw_geom = true;
    } else if (want_tess) {
        pl.tess = tess_variant(d, st, pl.ps->ps, why);
        if (pl.tess) return nullptr;
        // Fall back to sw_geom if native HW tessellation declined this shader/layout.
        pl.hw_tess = false;
        pl.sw_geom = true;
        sw_geom = true;
    }
    if (sw_geom) {
        if (st.so.nbuf && !patch_stream(d, st, draw, pl.ps->ps.params.data(), pl.ps->ps.params.size(), nullptr))
            return "geometry stream output";
        pl.pt_vs = passthrough_vs(d, static_cast<uint32_t>(pl.ps->ps.params.size()), why);
        return pl.pt_vs ? nullptr : why;
    }
    pl.vs = vertex_variant(d, *prog(st.vs), st, pl.ps->ps, stage_imgs[0], why);
    return pl.vs ? nullptr : why;
}

// gpu-srv serializes draws. Draw::supported covers exactly the draw just
// checked, including the lifetime of its shader variants. A query change
// clears the mark, and separate 2D probes never set it on their draws.
struct PendingPlan {
    const P::State* state = nullptr;
    Plan plan;

    bool take(const P::State& st, const P::Draw& draw, Plan& out) {
        const bool hit = draw.supported && state == &st;
        state = nullptr;
        if (hit) out = plan;
        return hit;
    }
};
constinit PendingPlan g_pending{};

} // namespace

namespace pipe3d {

bool supported(FbDev* self, const P::State& st, const P::Draw& draw) {
    auto& d = *reinterpret_cast<Device*>(self);
    g_pending = {};
    const char* why = plan_draw(d, st, draw, g_pending.plan);
    if (why) self->pipe_reason = why;
    else g_pending.state = &st;
    return !why;
}


} // namespace pipe3d

namespace {

// Constant buffer table: one raw V# per binding of the stage.
bool constants(Frame& f, const P::State& st, uint32_t stage, const S::Module& ir, uint64_t& table) {
    auto* t = f.alloc(16 * P::kMaxCbufs, table);
    if (!t) return false;
    __builtin_memset(t, 0, 16 * P::kMaxCbufs);
    for (const auto& u : ir.cbufs) {
        const auto& c = st.cb[stage][u.binding];
        if (!c.bytes) continue;
        uint64_t mc;
        if (c.cpu) {
            auto* dst = f.alloc(c.bytes, mc, 16);
            if (!dst) return false;
            __builtin_memcpy(dst, c.cpu, c.bytes);
        } else {
            mc = vram_mc(f.d, c.mem.vram);
        }
        raw_descriptor(f.d.isa, t + 16 * u.binding, mc, c.cpu ? c.bytes : c.mem.size < c.bytes ? c.mem.size : c.bytes);
    }
    return true;
}

bool storage_bufs(Frame& f, const P::State& st, uint32_t stage, const S::Module& ir,
                  const S::LinearImages& imgs, uint64_t& table) {
    table = 0;
    if (ir.sbufs.empty() && ir.images.empty()) return true;
    constexpr uint32_t kSlots = 32;
    auto* t = f.alloc(16 * kSlots, table);
    if (!t) return false;
    __builtin_memset(t, 0, 16 * kSlots);
    for (const auto& sb : ir.sbufs) {
        const auto& b = st.gfx_sbuf[stage][sb.binding];
        if (!b.size) continue;
        raw_descriptor(f.d.isa, t + 16 * sb.binding, vram_mc(f.d, b.vram), b.size & ~3ull);
    }
    for (const auto& im : ir.images) {
        const auto& v = imgs.views[im.unit];
        const auto& m = st.gfx_img[stage][im.unit].tex.mem;
        if (!m.size || !v.slice || !v.d) continue;
        raw_descriptor(f.d.isa, t + 16 * imgs.slot[im.unit], vram_mc(f.d, m.vram) + v.offset, (v.slice * v.d) & ~3ull);
    }
    return true;
}

// Vertex input table. Descriptors start at the draw's first record, so the
// hardware vertex index counts from it (sequential first or base vertex), and
// instance rate ones at the base instance.
bool inputs(Frame& f, const P::State& st, const P::Draw& draw, int64_t base, uint64_t& table) {
    const auto& ir = *st.vs_ir;
    const uint32_t n = static_cast<uint32_t>(ir.inputs.size());
    auto* t = f.alloc(16 * n + 16, table);
    if (!t) return false;
    __builtin_memset(t, 0, 16 * n + 16);
    abi::wr_le32(t + 16 * n, static_cast<uint32_t>(base));
    for (uint32_t i = 0; i < n; ++i) {
        const auto& io = ir.inputs[i];
        if (io.sem != S::Sem::kGeneric) continue;
        const P::Attrib* attr = nullptr;
        for (uint32_t a = 0; a < st.nattrib; ++a)
            if (st.attrib[a].location == io.index) attr = &st.attrib[a];
        uint64_t mc;
        if (attr) {
            const auto& vb = st.vb[attr->slot];
            const int64_t start = (vb.divisor ? int64_t{draw.base_instance} : base) * vb.stride + attr->offset;
            if (start < 0) return false;
            const uint64_t at = static_cast<uint64_t>(start);
            const uint64_t span = at < vb.mem.size ? vb.mem.size - at : 0;
            uint32_t w[4];
            const char* why;
            if (!vertex_descriptor(f.d.isa, attr->fmt, vb.stride, vram_mc(f.d, vb.mem.vram) + at, span, w, why)) return false;
            for (uint32_t j = 0; j < 4; ++j) abi::wr_le32(t + 16 * i + 4 * j, w[j]);
        } else {
            auto* dst = f.alloc(16, mc, 16);
            if (!dst || io.index >= P::kMaxAttribs) return false;
            for (uint32_t j = 0; j < 4; ++j) abi::wr_le32(dst + 4 * j, st.attrib_value[io.index][j]);
            raw_descriptor(f.d.isa, t + 16 * i, mc, 16);
        }
    }
    return true;
}

// T# and S# of every sampler unit for a stage, kImageStride bytes apart.
bool images(Frame& f, const P::State& st, uint32_t stage, const S::Module& ir, uint64_t& table,
            bool needs_mip_table = true) {
    table = 0;
    if (stage == 0 && ir.samplers.empty()) return true;
    uint32_t units = 1;
    for (const auto& s : ir.samplers)
        if (s.unit + 1u > units) units = s.unit + 1;
    auto* t = f.alloc(uint64_t{kImageStride} * units, table);
    if (!t) return false;
    __builtin_memset(t, 0, kImageStride * units);
    for (const auto& s : ir.samplers) {
        const auto& b = st.tex[stage][s.unit];
        if (!b.bound()) continue;
        ImageView v;
        uint32_t samp[4];
        if (s.target == S::TexTarget::k2DMS && linear_ms_plane(f.d, b.tex, v.words)) {
            for (uint32_t i = 0; i < 8; ++i) abi::wr_le32(t + kImageStride * s.unit + i * 4, v.words[i]);
            continue;
        }
        if (s.target == S::TexTarget::kBuffer) {
            if (!texel_buffer(f.d, b.tex, samp)) return false;
            for (uint32_t i = 0; i < 4; ++i) abi::wr_le32(t + kImageStride * s.unit + i * 4, samp[i]);
            continue;
        }
        const char* why;
        if (!image_descriptor(f.d.isa, b.tex, vram_mc(f.d, b.tex.mem.vram), v, why) ||
            !sampler_descriptor(f.d.isa, b, samp, why, true)) return false;
        if ((samp[3] >> 30) == 3) {
            // Keep each stage's integer border bits alive through the draw fence.
            if (!f.borders) f.borders = f.alloc(P::kStages * P::kMaxUnits * 16, f.border_mc);
            if (!f.borders) return false;
            const uint32_t slot = stage * P::kMaxUnits + s.unit;
            uint32_t bits[4];
            __builtin_memcpy(bits, b.samp.border, sizeof(bits));
            for (unsigned i = 0; i < 4; ++i) abi::wr_le32(f.borders + slot * 16 + i * 4, bits[i]);
            samp[3] |= slot;
        }
        uint8_t* dst = t + kImageStride * s.unit;
        for (uint32_t i = 0; i < 8; ++i) abi::wr_le32(dst + 4 * i, v.words[i]);
        for (uint32_t i = 0; i < 4; ++i) abi::wr_le32(dst + 32 + 4 * i, samp[i]);
        const uint32_t last = b.tex.max_level < b.tex.levels - 1 ? b.tex.max_level : b.tex.levels - 1;
        if (needs_mip_table && b.tex.samples <= 1 && last > b.tex.base_level) {
            const uint32_t count = last - b.tex.base_level + 1u;
            uint64_t mip_mc = 0;
            uint8_t* mt = f.alloc(32u + 32u * count, mip_mc, 64);
            if (!mt) return false;
            auto mdim = [](uint32_t n, uint32_t l) { return (n >> l) ? (n >> l) : 1u; };
            const uint32_t flags = (count - 1u) | (static_cast<uint32_t>(b.samp.mip) << 4) | (1u << 6);
            abi::wr_le32(mt + 0, gpu::fmath::bits(b.samp.min_lod));
            abi::wr_le32(mt + 4, gpu::fmath::bits(b.samp.max_lod));
            abi::wr_le32(mt + 8, gpu::fmath::bits(b.samp.lod_bias));
            abi::wr_le32(mt + 12, flags);
            abi::wr_le32(mt + 16, gpu::fmath::bits(static_cast<float>(mdim(b.tex.width, b.tex.base_level))));
            abi::wr_le32(mt + 20, gpu::fmath::bits(static_cast<float>(mdim(b.tex.height, b.tex.base_level))));
            const bool is3d = b.tex.target == abi::PipeTexTarget::k3D;
            abi::wr_le32(mt + 24, gpu::fmath::bits(static_cast<float>(is3d ? mdim(b.tex.depth, b.tex.base_level) : 1u)));
            abi::wr_le32(mt + 28, 0);
            for (uint32_t k = 0; k < count; ++k) {
                P::Texture tk = b.tex;
                tk.base_level = static_cast<uint8_t>(b.tex.base_level + k);
                ImageView vk;
                if (!image_descriptor(f.d.isa, tk, vram_mc(f.d, b.tex.mem.vram), vk, why)) return false;
                for (uint32_t i = 0; i < 8; ++i) abi::wr_le32(mt + 32u + 32u * k + 4 * i, vk.words[i]);
            }
            abi::wr_le32(dst + 48, static_cast<uint32_t>(mip_mc));
            abi::wr_le32(dst + 52, static_cast<uint32_t>(mip_mc >> 32));
            abi::wr_le32(dst + 56, flags);
            abi::wr_le32(dst + 60, inverse_aniso_squared(samp[0]));
        }
    }
    return true;
}

// Index data: resident 16/32-bit indices directly, otherwise rewritten with
// the base vertex applied. Returns the vertex base the descriptors add.
bool indices(Frame& f, const P::State& st, const P::Draw& draw, DrawState& s, int64_t& base) {
    const auto& ib = st.ib;
    const uint32_t n = ib.index_bytes;
    base = draw.indexed ? draw.base_vertex : draw.first;
    if (!draw.indexed) return true;
    const uint64_t first = uint64_t{draw.first} * n;
    if ((n != 1 && n != 2 && n != 4) || first > ib.mem.size || uint64_t{draw.count} * n > ib.mem.size - first) return false;
    s.restart = ib.restart_fits(); // none of a narrower type equals a larger restart index
    if (n != 1 && !((ib.mem.vram + first) & (n - 1)) &&
        (draw.base_vertex >= 0 || f.d.isa == Isa::kGfx103)) {
        // A negative base cannot move a V# before its buffer. Apply it in
        // GE_INDX_OFFSET instead, keeping the original descriptor bounds.
        // VertexID already includes this offset, so inputs must add zero.
        if (draw.base_vertex < 0) {
            s.base_vertex = draw.base_vertex;
            ++f.d.negative_base_draws;
            base = 0;
        }
        s.index_mc = vram_mc(f.d, ib.mem.vram) + first;
        s.index_bytes = n;
        s.restart_index = ib.restart_index;
        return true;
    }
    // Rewriting indices reads VRAM on the CPU, including any queued uploads.
    if (f.d.gfx.overlaps(ib.mem.vram + first, uint64_t{draw.count} * n) &&
        !gfx_ring_wait_idle(f.d, f.d.gfx)) return false;
    // Rewrite: apply a negative base vertex, widen 8-bit indices.
    f.d.rewritten_indices += draw.count;
    const auto* src = reinterpret_cast<const uint8_t*>(static_cast<uintptr_t>(host_address(f.d, ib.mem.vram))) + first;
    const uint32_t restart = ib.restart_index;
    s.index_bytes = 4;
    s.restart_index = ~0u;
    auto* dst = f.alloc(uint64_t{draw.count} * 4, s.index_mc);
    if (!dst) return false;
    for (uint32_t i = 0; i < draw.count; ++i, src += n) {
        const uint32_t raw = n == 1 ? *src : n == 2 ? abi::rd_le16(src) : abi::rd_le32(src);
        if (ib.restart && raw == restart) {
            abi::wr_le32(dst + 4 * i, ~0u);
            continue;
        }
        const int64_t id = int64_t{raw} + draw.base_vertex;
        // Negative vertices are undefined in GL and Vulkan: fetch vertex 0.
        abi::wr_le32(dst + 4 * i, id < 0 ? 0 : static_cast<uint32_t>(id));
    }
    base = 0;
    return true;
}

} // namespace

namespace pipe3d {

// Linear depth stays in native tiles at the start of the render arena while
// only this backend touches it; every other access resolves it first.
uint32_t depth_reserve(const Device& d) {
    if (!d.cached_z.valid()) return 0;
    DepthLayout l;
    if (!l.init(d.isa, d.read(d.regs.gb_addr_config), d.cached_z.width, d.cached_z.height)) return d.render_bytes;
    return l.bytes + (d.cached_s.valid() ? stencil_bytes_1x(d.cached_z.width, d.cached_z.height) : 0u);
}


} // namespace pipe3d

namespace {

struct StencilLoadCache {
    Isa isa = Isa::kGfx103;
    bool built = false;
    PixelShader ps;
    uint64_t mc = 0;
    uint32_t gen = 0;
};
StencilLoadCache g_stencil_load{};

// Load 1x linear stencil (Z24_S8 byte 3 or Z32F_S8X24 byte 4) into SW_64KB_Z_X via 1 clear + 8 bit-mask passes.
bool stencil_load_1x(Device& d, const P::Surface& zs, uint32_t tiled_offset) {
    if (!d.gfx.ready || d.solid.vs.empty() || d.solid.ps.empty()) return false;
    const bool wide = zs.fmt == F::kZ32FloatS8X24Uint;
    if (!wide && zs.fmt != F::kZ24UnormS8Uint) return false;
    if (g_stencil_load.isa != d.isa) { g_stencil_load = {}; g_stencil_load.isa = d.isa; }
    if (!g_stencil_load.built) {
        S::Module ir;
        ir.stage = S::Stage::kFragment;
        ir.cbuf(0, 1);
        ir.sbuf(0, false);
        const auto fc = ir.input(S::Sem::kFragCoord);
        const auto param = [](uint8_t c) { return S::csrc(0, 0, S::swz_rep(c)); };
        const auto imm = [&](uint32_t n) { return S::msrc(ir.imm_u(n, 0, 0, 0)); };
        const auto reg = [](uint32_t r) { return S::rdst(r, 1); };
        const auto x = ir.temp(), y = ir.temp(), addr = ir.temp(), tmp = ir.temp(), val = ir.temp();
        ir.emit(S::Op::kF2U, reg(x), S::isrc(fc, S::swz_rep(0)));
        ir.emit(S::Op::kF2U, reg(y), S::isrc(fc, S::swz_rep(1)));
        ir.emit(S::Op::kIMul, reg(addr), S::rsrc(y), param(0));
        ir.emit(S::Op::kShl, reg(tmp), S::rsrc(x), param(1)); // 2 for Z24_S8, 3 for Z32F_S8X24
        ir.emit(S::Op::kIAdd, reg(addr), S::rsrc(addr), S::rsrc(tmp));
        ir.emit(S::Op::kIAdd, reg(addr), S::rsrc(addr), param(3)); // 0 for Z24_S8, 4 for Z32F_S8X24
        ir.emit(S::Op::kLdG, reg(val), S::rsrc(addr));
        ir.emit(S::Op::kAnd, reg(val), S::rsrc(val), param(2)); // bit mask (1 << (24+b) or 1 << b)
        ir.emit(S::Op::kIEq, reg(tmp), S::rsrc(val), imm(0));
        ir.emit(S::Op::kKill, S::Dst{}, S::rsrc(tmp));
        const auto out = ir.output(S::Sem::kColor, 0);
        ir.emit(S::Op::kMov, S::odst(out), S::msrc(ir.imm_f(0, 0, 0, 0)));
        if (ir.failed() || !compile_pixel(d.isa, ir, PixelKey{}, g_stencil_load.ps)) return false;
        g_stencil_load.built = true;
    }
    if (!upload(d, d.solid.vs, d.solid_vs_mc, d.solid_vs_gen) ||
        !upload(d, d.solid.ps, d.solid_ps_mc, d.solid_ps_gen) ||
        !upload(d, g_stencil_load.ps.fs.code, g_stencil_load.mc, g_stencil_load.gen) ||
        d.solid_vs_gen != d.code_gen || d.solid_ps_gen != d.code_gen) {
        if (!upload(d, d.solid.vs, d.solid_vs_mc, d.solid_vs_gen) ||
            !upload(d, d.solid.ps, d.solid_ps_mc, d.solid_ps_gen) ||
            !upload(d, g_stencil_load.ps.fs.code, g_stencil_load.mc, g_stencil_load.gen))
            return false;
    }
    const uint32_t sb = stencil_bytes_1x(zs.width, zs.height);
    const uint32_t reserve = (tiled_offset - d.render) + sb;
    Frame f{d, reserve};
    uint64_t v_mc = 0, sb_mc = 0;
    uint8_t* vp = f.alloc(6u * 32u, v_mc, 256);
    uint8_t* sbp = f.alloc(16u * P::kMaxGfxStorageBufs, sb_mc, 256);
    if (!vp || !sbp) return false;
    const float fw = static_cast<float>(zs.width), fh = static_cast<float>(zs.height);
    const float verts[6][8] = {
        {0, 0, 0, 1, 0, 0, 0, 0}, {fw, 0, 0, 1, 0, 0, 0, 0}, {fw, fh, 0, 1, 0, 0, 0, 0},
        {0, 0, 0, 1, 0, 0, 0, 0}, {fw, fh, 0, 1, 0, 0, 0, 0}, {0, fh, 0, 1, 0, 0, 0, 0},
    };
    __builtin_memcpy(vp, verts, sizeof verts);
    __builtin_memset(sbp, 0, 16u * P::kMaxGfxStorageBufs);
    raw_descriptor(d.isa, sbp, vram_mc(d, zs.mem.vram), static_cast<uint32_t>(zs.mem.size));
    // Pass 0: clear tiled S8 to 0
    {
        DrawState s{.isa = d.isa, .attr_ring = d.attr_ring ? d.mc + d.attr_ring : 0, .pc_lines = d.pc_lines};
        s.width = zs.width, s.height = zs.height, s.x1 = zs.width, s.y1 = zs.height;
        s.ntargets = 1, s.shader_mask = 15;
        s.stencil = d.mc + tiled_offset, s.stencil_en = true;
        s.st_front = s.st_back = {abi::PipeCompare::kAlways, abi::PipeStencilOp::kReplace,
                                  abi::PipeStencilOp::kReplace, abi::PipeStencilOp::kReplace, 0, 0xff, 0xff};
        s.vs = d.solid_vs_mc, s.ps = d.solid_ps_mc, s.prim = abi::PipePrim::kTriangles, s.vertices = 6;
        s.vs_user_count = 4, s.vs_vgprs = 16, s.ps_vgprs = 8;
        if (!vertex_descriptor(d.isa, v_mc, 6, s.vs_user)) return false;
        uint32_t cmd[kDrawMaxDw];
        const uint32_t n = emit_draw(cmd, kDrawMaxDw, s);
        if (!n || !gfx_ring_submit_async(d, d.gfx, cmd, n)) return false;
    }
    // Passes 1..8: set each bit b = 0..7
    const uint32_t shift = wide ? 3u : 2u, byte_off = wide ? 4u : 0u;
    for (uint32_t b = 0; b < 8u; ++b) {
        uint64_t cb_mc = 0, cbt_mc = 0;
        uint8_t* cp = f.alloc(16, cb_mc, 16);
        uint8_t* cbt = f.alloc(16u * P::kMaxCbufs, cbt_mc, 256);
        if (!cp || !cbt) return false;
        abi::wr_le32(cp + 0, zs.pitch);
        abi::wr_le32(cp + 4, shift);
        abi::wr_le32(cp + 8, wide ? (1u << b) : (1u << (24u + b)));
        abi::wr_le32(cp + 12, byte_off);
        __builtin_memset(cbt, 0, 16u * P::kMaxCbufs);
        raw_descriptor(d.isa, cbt, cb_mc, 16);
        DrawState s{.isa = d.isa, .attr_ring = d.attr_ring ? d.mc + d.attr_ring : 0, .pc_lines = d.pc_lines};
        s.width = zs.width, s.height = zs.height, s.x1 = zs.width, s.y1 = zs.height;
        s.ntargets = 1, s.shader_mask = 15;
        s.stencil = d.mc + tiled_offset, s.stencil_en = true;
        s.st_front = s.st_back = {abi::PipeCompare::kAlways, abi::PipeStencilOp::kKeep,
                                  abi::PipeStencilOp::kReplace, abi::PipeStencilOp::kReplace, 0xff, 0xff, static_cast<uint8_t>(1u << b)};
        s.vs = d.solid_vs_mc, s.ps = g_stencil_load.mc, s.prim = abi::PipePrim::kTriangles, s.vertices = 6;
        s.vs_user_count = 4, s.vs_vgprs = 16;
        if (!vertex_descriptor(d.isa, v_mc, 6, s.vs_user)) return false;
        s.ps_user[2] = static_cast<uint32_t>(cbt_mc), s.ps_user[3] = static_cast<uint32_t>(cbt_mc >> 32);
        s.ps_user[4] = gpu::fmath::bits(1.0f), s.ps_user[5] = 0;
        s.ps_user[6] = static_cast<uint32_t>(sb_mc), s.ps_user[7] = static_cast<uint32_t>(sb_mc >> 32);
        s.ps_user_count = kPixelUserSgprs;
        s.ps_general = true, s.ps_vgprs = g_stencil_load.ps.fs.num_vgprs, s.ps_input_ena = g_stencil_load.ps.input_ena;
        s.col_format = g_stencil_load.ps.col_format, s.z_format = g_stencil_load.ps.z_format;
        s.db_shader = g_stencil_load.ps.db_control | (1u << 9) | (1u << 10); // LATE_Z | KILL_ENABLE | EXEC_ON_HIER_FAIL | EXEC_ON_NOOP
        s.vs_params = 0, s.ps_params = 0;
        uint32_t cmd[kDrawMaxDw];
        const uint32_t n = emit_draw(cmd, kDrawMaxDw, s);
        if (!n || !gfx_ring_submit_async(d, d.gfx, cmd, n)) return false;
    }
    return true;
}

// DB uses one slice index for both planes, but their base addresses are independent.
} // namespace

namespace pipe3d {

bool bind_ms_zs(Device& d, const P::State& st, DrawState& s, uint32_t layer, bool stencil) {
    const auto& z = st.zs;
    MsLayout ml;
    if (!ms_surf_ok(d, z, s.samples, ml, true)) return false;
    const uint64_t base = ml.align_mc(vram_mc(d, z.mem.vram));
    s.depth = ml.depth ? base : 0;
    s.stencil = ml.stencil ? base + ml.s_off : 0;
    s.z_format_db = ml.db_fmt;
    s.z_slice_start = s.z_slice_max = static_cast<uint16_t>(z.layer + layer);
    if (stencil && st.stencil.valid()) {
        const auto& a = st.stencil;
        if (a.layer != z.layer || !ms_surf_ok(d, a, s.samples, ml, true) || !ml.stencil) return false;
        s.stencil = ml.align_mc(vram_mc(d, a.mem.vram)) + ml.s_off;
    }
    return true;
}

bool acquire_planes(Device& d, const P::Surface& z, const P::Surface& sten, uint32_t layer, bool stencil, bool replace_stencil) {
    auto slice = [layer](P::Surface t) {
        const uint64_t off = uint64_t{t.layer_stride} * layer;
        t.mem.vram += off, t.mem.size -= off, t.layers = 1;
        return t;
    };
    const auto zs = host_surface(d, slice(z));
    DepthLayout layout;
    const uint32_t sb = stencil ? stencil_bytes_1x(zs.width, zs.height) : 0;
    if (!layout.init(d.isa, d.read(d.regs.gb_addr_config), zs.width, zs.height) ||
        layout.bytes + sb > d.render_bytes / 2 || !depth_acquire(d, zs, layout)) return false;
    if (!stencil) return true;

    const auto src = slice(sten);
    const auto host = host_surface(d, src);
    const auto& cached = d.cached_s;
    if (!cached.valid() || cached.mem.vram != host.mem.vram || cached.mem.size != host.mem.size ||
        cached.fmt != host.fmt || cached.pitch != host.pitch) {
        const uint32_t off = d.render + layout.bytes;
        if (!stencil_resolve(d)) return false;
        // The new tiles may overlap earlier draw descriptors. A full
        // unmasked clear can skip the nine passes to import old bytes.
        if ((d.frame_used > layout.bytes || d.gfx.wptr != d.gfx.done_wptr) && !gfx_ring_wait_idle(d, d.gfx))
            return false;
        if (!replace_stencil && !stencil_load_1x(d, src, off)) return false;
        d.s_offset = off, d.cached_s = host;
    }
    return true;
}

bool acquire_linear_zs(Device& d, const P::State& st, uint32_t layer, bool stencil, bool replace_stencil) {
    return acquire_planes(d, st.zs, P::stencil_target(st), layer, stencil, replace_stencil);
}


} // namespace pipe3d

namespace {

bool bind_draw_zs(Device& d, const P::State& st, DrawState& s, uint32_t layer) {
    if (s.samples > 1) {
        if (!bind_ms_zs(d, st, s, layer, st.ds.stencil)) return false;
    } else {
        if (!acquire_linear_zs(d, st, layer, st.ds.stencil)) return false;
        s.depth = d.mc + d.render;
        if (st.ds.stencil) s.stencil = d.mc + d.s_offset;
    }
    s.stencil_en = st.ds.stencil;
    if (s.stencil_en) {
        auto sf = [](const P::Stencil& f) {
            return DrawState::StencilFace{f.func, f.fail, f.zfail, f.zpass, f.ref, f.mask, f.writemask};
        };
        s.st_front = sf(st.ds.front);
        s.st_back = sf(st.ds.back);
    }
    s.depth_func = st.ds.depth_func;
    s.depth_write = st.ds.depth_write;
    s.depth_test = st.ds.depth_test;
    s.depth_bounds = st.ds.bounds;
    s.zmin = st.ds.zmin, s.zmax = st.ds.zmax;
    return true;
}

} // namespace

namespace pipe3d {

void overlap_resolve(Device& d, uint64_t off, uint64_t size) {
    if (size && depth_overlaps(d, static_cast<uintptr_t>(host_address(d, off)), size)) (void)depth_resolve(d);
}

// A streamed upload can proceed while earlier draws use disjoint bytes.
// For indexed draws the client-provided index bounds are only hints.

} // namespace pipe3d

namespace {

void track_draw(GfxRing& ring, const P::State& st, const P::Draw& draw) {
    auto track = [&](const P::Mem& m) { ring.track(m.vram, m.size); };
    track(st.color[0].mem);
    if (st.zs.valid()) track(st.zs.mem);
    if (st.stencil.valid()) track(st.stencil.mem);
    for (uint32_t stage = 0; stage < 2; ++stage) {
        const auto& ir = *(stage ? st.fs_ir : st.vs_ir);
        for (const auto& smp : ir.samplers) track(st.tex[stage][smp.unit].tex.mem);
        for (const auto& u : ir.cbufs) track(st.cb[stage][u.binding].mem);
    }
    if (draw.indexed) {
        const uint64_t bytes = st.ib.index_bytes;
        ring.track(st.ib.mem.vram + bytes * draw.first, bytes * draw.count);
    }
    for (uint32_t a = 0; a < st.nattrib; ++a) {
        const auto& attr = st.attrib[a];
        const auto& vb = st.vb[attr.slot];
        if (draw.indexed || vb.divisor) {
            track(vb.mem);
            continue;
        }
        const uint64_t first = uint64_t{draw.first} * vb.stride + attr.offset;
        if (first >= vb.mem.size) continue;
        const uint64_t size = uint64_t{draw.count - 1} * vb.stride + P::fmt_info(attr.fmt).bytes;
        ring.track(vb.mem.vram + first, size < vb.mem.size - first ? size : vb.mem.size - first);
    }
}

} // namespace

namespace pipe3d {

bool draw(FbDev* self, P::State& st, const P::Draw& draw) {
    auto& d = *reinterpret_cast<Device*>(self);
    Plan pl;
    if (!g_pending.take(st, draw, pl) || !d.gfx.ready) {
        if (const char* why = plan_draw(d, st, draw, pl)) {
            self->pipe_reason = why;
            return false;
        }
    }
    if (pl.compute_capture) {
        uint32_t written[S::kMaxVertexStreams]{};
        if (!stream_draw(d, st, draw, written)) return false;
        for (uint32_t i = 0; i < S::kMaxVertexStreams; ++i)
            st.so.vertices[i] = (st.so.append ? st.so.vertices[i] : 0) + written[i];
        return true;
    }
    if (pl.noop || !draw.count || !draw.instances) {
        ++d.hw_noop;
        return true;
    }
    if (pl.sw_geom) {
        // Rasterize clip-space spans from compute capture or the software geometry stages.
        if (d.z_dirty || d.s_dirty) (void)depth_resolve(d);
        if (!gfx_ring_wait_idle(d, d.gfx)) return false;
        d.invalidate();
        auto* ps = const_cast<PsVariant*>(pl.ps);
        const auto& pso = ps->ps;
        const uint32_t nparams = static_cast<uint32_t>(pso.params.size());
        gpu::sw::GeomBatch batch;
        batch.nparams = nparams;
        batch.params = pso.params.data();
        HostBindings host;
        if (st.so.nbuf) {
            if (d.z_dirty || d.s_dirty) return false;
            if (!patch_stream(d, st, draw, batch.params, nparams, &batch)) return false;
            const auto& stream = batch.stats.stream[0];
            d.prims_written[0] += stream.written;
            st.so.vertices[0] = (st.so.append ? st.so.vertices[0] : 0) + stream.vertices;
        } else if (!host.resolve_geometry(d.base, st) ||
            !gpu::sw::prepare_geometry(host.copy ? nullptr : reinterpret_cast<uint8_t*>(reinterpret_cast<uintptr_t>(d.base.pixels)),
                                       host.copy ? UINT64_MAX : d.base.vram_bytes, host.copy ? *host.copy : st, draw, batch)) {
            self->pipe_reason = "geometry stage";
            return false;
        }
        d.gs_invocations += batch.stats.stat(abi::PipeQueryType::kGsInvocations);
        d.gs_prims += batch.stats.stat(abi::PipeQueryType::kGsPrims);
        d.tcs_patches += batch.stats.stat(abi::PipeQueryType::kTcsPatches);
        d.tes_invocations += batch.stats.stat(abi::PipeQueryType::kTesInvocations);
        d.prims_generated[0] += batch.stats.stream[0].generated;
        d.flush();
        if (st.rs.flags & abi::kPipeRsDiscard) {
            d.ia_verts_adj += static_cast<int64_t>(batch.stats.stat(abi::PipeQueryType::kIaVertices));
            d.ia_prims_adj += static_cast<int64_t>(batch.stats.stat(abi::PipeQueryType::kIaPrims));
            d.vs_inv_adj += static_cast<int64_t>(batch.stats.stat(abi::PipeQueryType::kVsInvocations));
            ++d.hw_draws;
            return true;
        }
        if (batch.spans.empty() || batch.verts.empty()) {
            d.ia_verts_adj += static_cast<int64_t>(batch.stats.stat(abi::PipeQueryType::kIaVertices));
            d.ia_prims_adj += static_cast<int64_t>(batch.stats.stat(abi::PipeQueryType::kIaPrims));
            d.vs_inv_adj += static_cast<int64_t>(batch.stats.stat(abi::PipeQueryType::kVsInvocations));
            ++d.hw_noop;
            return true;
        }
        // Reserve both tile planes before allocating the span vertices.
        if (pl.depth && pl.samples == 1 && !acquire_linear_zs(d, st, 0, st.ds.stencil)) return false;
        if (!upload(d, ps->ps.fs.code, ps->mc, ps->gen) || !upload(d, pl.pt_vs->vs.code, pl.pt_vs->mc, pl.pt_vs->gen) ||
            ps->gen != d.code_gen) {
            if (!upload(d, ps->ps.fs.code, ps->mc, ps->gen) || !upload(d, pl.pt_vs->vs.code, pl.pt_vs->mc, pl.pt_vs->gen)) {
                self->pipe_reason = "shader too large";
                return false;
            }
        }
        const uint32_t vstride = (nparams + 1u) * 16u;
        const uint64_t vbytes = batch.verts.size() * 4u;
        Frame f{d, (depth_reserve(d) + 65535u) & ~65535u};
        uint64_t v_mc = 0, ps_cb = 0, ps_sb = 0, img = 0;
        uint8_t* vp = f.alloc(vbytes, v_mc, 256);
        if (!vp || !constants(f, st, 1, *st.fs_ir, ps_cb) ||
            !storage_bufs(f, st, 1, *st.fs_ir, ps->imgs, ps_sb) || !images(f, st, 1, *st.fs_ir, img, ps->ps.fs.needs_mip_table)) {
            self->pipe_reason = "draw memory";
            return false;
        }
        __builtin_memcpy(vp, batch.verts.data(), vbytes);
        uint32_t max_layers = UINT32_MAX;
        for (uint32_t i = 0; i < pl.ntargets; ++i)
            if (st.color[i].valid() && st.color[i].layers < max_layers) max_layers = st.color[i].layers;
        if (pl.depth && st.zs.layers < max_layers) max_layers = st.zs.layers;
        if (max_layers == UINT32_MAX) max_layers = 1u;

        const auto rows = P::coord_rows(st.rs.flags, st.rs.coord_row, pl.height);
        uint64_t hw_verts = 0, hw_prims = 0;
        for (const auto& sp : batch.spans) {
            if (!sp.count || sp.layer >= max_layers) continue;
            const auto& vw = P::view(st, sp.view);
            const auto& vport = vw.vp;
            DrawState s{.isa = d.isa, .attr_ring = d.attr_ring ? d.mc + d.attr_ring : 0, .pc_lines = d.pc_lines};
            s.width = pl.width, s.height = pl.height;
            s.samples = pl.samples;
            s.msaa_en = pl.samples > 1 && (st.rs.flags & abi::kPipeRsMultisample);
            s.sample_mask = st.ms.mask;
            const bool int0 = pl.ntargets && st.color[0].valid() && P::fmt_is_integer(st.color[0].fmt);
            s.alpha_to_cov = st.ms.alpha_to_coverage && !int0 && (!pl.ntargets || (st.blend[0].color_mask & 15) != 0);
            if (pl.depth && !bind_draw_zs(d, st, s, sp.layer)) return false;
            uint64_t in_table = 0;
            uint8_t* it = f.alloc(16u * (nparams + 1u), in_table, 256);
            if (!it) return false;
            const uint64_t span_mc = v_mc + uint64_t{sp.first} * vstride;
            const uint64_t span_bytes = uint64_t{sp.count} * vstride;
            for (uint32_t k = 0; k <= nparams; ++k) {
                uint32_t w[4];
                const char* why = nullptr;
                if (!vertex_descriptor(d.isa, F::kR32G32B32A32Float, vstride, span_mc + k * 16u, span_bytes - k * 16u, w, why))
                    return false;
                for (uint32_t j = 0; j < 4; ++j) abi::wr_le32(it + k * 16u + j * 4u, w[j]);
            }
            s.vs = pl.pt_vs->mc, s.ps = ps->mc;
            s.vs_user[0] = static_cast<uint32_t>(in_table), s.vs_user[1] = static_cast<uint32_t>(in_table >> 32);
            s.vs_user[2] = 0, s.vs_user[3] = 0;
            s.vs_user_count = 4;
            s.vs_vgprs = pl.pt_vs->vs.num_vgprs < 8u ? 8u : pl.pt_vs->vs.num_vgprs;
            s.ps_user[0] = static_cast<uint32_t>(img), s.ps_user[1] = static_cast<uint32_t>(img >> 32);
            s.ps_user[2] = static_cast<uint32_t>(ps_cb), s.ps_user[3] = static_cast<uint32_t>(ps_cb >> 32);
            s.ps_user[4] = gpu::fmath::bits(rows.scale), s.ps_user[5] = gpu::fmath::bits(rows.offset);
            s.ps_user[6] = static_cast<uint32_t>(ps_sb), s.ps_user[7] = static_cast<uint32_t>(ps_sb >> 32);
            s.ps_user[8] = (sp.layer & 0xffffu) | (sp.view << 16);
            s.ps_user_count = kPixelUserSgprs;
            s.ps_general = true, s.ps_vgprs = pso.fs.num_vgprs, s.ps_input_ena = pso.input_ena;
            s.sample_shading = pso.per_sample || st.ms.per_sample(pl.samples);
            s.col_format = pso.col_format, s.z_format = pso.z_format, s.db_shader = pso.db_control;
            s.vs_params = s.ps_params = nparams;
            for (uint32_t p = 0; p < nparams; ++p) {
                if (st.fs_ir->inputs[pso.params[p]].sem == S::Sem::kPointCoord) {
                    s.point_sprite = true;
                    s.sprite_lower_left = st.rs.flags & abi::kPipeRsPointSpriteLowerLeft;
                    s.ps_input_cntl[p] = (1u << 17) | 0x20u;
                } else s.ps_input_cntl[p] = p | (uint32_t{pso.flat[p]} << 10);
            }
            s.ntargets = pl.ntargets ? pl.ntargets : 1;
            s.shader_mask = 0;
            bool logic = false;
            for (uint32_t i = 0; i < pl.ntargets; ++i) {
                const auto& c = st.color[i];
                if (!c.valid()) continue;
                const FormatInfo* fi;
                target_format(c.fmt, fi);
                auto& t = s.targets[i];
                const bool exported = pso.mrt_mask >> i & 1;
                if (pl.samples > 1) {
                    MsLayout ml;
                    ms_layout(c.fmt, pl.samples, c.tex_width, c.tex_height, c.depth, ml);
                    t.mc = ml.align_mc(vram_mc(d, c.mem.vram));
                    t.slice_start = t.slice_max = static_cast<uint16_t>(c.layer + sp.layer);
                    t.pitch = 0, t.sw_mode = static_cast<uint8_t>(ml.sw_mode);
                } else {
                    t.mc = vram_mc(d, c.mem.vram) + uint64_t{c.layer_stride} * sp.layer, t.pitch = c.pitch;
                }
                t.bytes = P::fmt_info(c.fmt).bytes;
                t.format = fi->cb, t.number = fi->number, t.swap = fi->swap;
                t.mask = exported ? st.blend[i].color_mask & 15 : 0;
                const char* why;
                if (!P::fmt_is_integer(c.fmt) && !st.blend[i].logic) blend_control(d.isa, st.blend[i], t.blend, why);
                logic |= st.blend[i].logic;
                if (exported) s.shader_mask |= 15u << (4 * i);
            }
            if (pl.ntargets && st.color[0].valid() && !P::fmt_is_integer(st.color[0].fmt) && !st.blend[0].logic &&
                st.blend[0].dual_source()) {
                s.dual_source = true;
                if (pso.mrt_mask & 2u) s.shader_mask |= 15u << 4;
                if (!(pso.mrt_mask & 3u)) s.targets[0].mask = 0;
            }
            if (logic) s.rop3 = rop3(st.blend[0].logic_op);
            for (uint32_t c = 0; c < 4; ++c) s.blend_color[c] = st.blend_color[c];
            s.native_vs = true;
            s.prim = sp.prim;
            s.vertices = sp.count;
            s.instances = 1;
            s.cull = st.rs.cull;
            s.front_ccw = st.rs.flags & abi::kPipeRsFrontCcw;
            s.half_z = st.rs.flags & abi::kPipeRsClipHalfZ;
            s.flat_first = st.rs.flags & abi::kPipeRsFlatFirst;
            s.depth_clamp = st.rs.flags & abi::kPipeRsDepthClamp;
            s.count_samples = st.count_samples;
            s.poly_front = st.rs.poly_front, s.poly_back = st.rs.poly_back;
            auto face_off = [&](abi::PipePolyMode m) {
                const uint32_t f = m == abi::PipePolyMode::kFill ? abi::kPipeRsOffsetFill
                                   : m == abi::PipePolyMode::kLine ? abi::kPipeRsOffsetLine : abi::kPipeRsOffsetPoint;
                return (st.rs.flags & f) != 0u;
            };
            s.offset_front = face_off(st.rs.poly_front);
            s.offset_back = face_off(st.rs.poly_back);
            if (s.offset_front || s.offset_back) {
                const bool zfloat = st.zs.valid() && st.zs.fmt == F::kZ32Float;
                s.offset_float = zfloat;
                s.offset_db_bits = zfloat ? 23u : (st.zs.valid() && st.zs.fmt == F::kZ16Unorm) ? 16u : 24u;
                s.offset_factor = st.rs.offset_factor;
                s.offset_units = st.rs.offset_units * (zfloat ? 1.0f : 2.0f);
                s.offset_clamp = st.rs.offset_clamp;
            }
            s.point_size = sp.prim == abi::PipePrim::kPoints ? sp.point_size : st.rs.point_size;
            s.line_width = st.rs.line_width;
            s.vp_x = vport.x, s.vp_y = vport.y, s.vp_w = vport.w, s.vp_h = vport.h;
            s.vp_near = vport.znear, s.vp_far = vport.zfar;
            s.x0 = 0, s.y0 = 0, s.x1 = s.width, s.y1 = s.height;
            if (vw.scissor_en) {
                const auto& r = vw.scissor;
                if (r.x >= s.width || r.y >= s.height || !r.w || !r.h) continue;
                s.x0 = r.x, s.y0 = r.y;
                if (r.w < s.width - r.x) s.x1 = r.x + r.w;
                if (r.h < s.height - r.y) s.y1 = r.y + r.h;
            }
            uint32_t cmd[kDrawMaxDw];
            s.border_mc = f.border_mc;
            const uint32_t n = emit_draw(cmd, kDrawMaxDw, s);
            if (!n || !gfx_ring_submit_async(d, d.gfx, cmd, n)) return false;
            hw_verts += sp.count;
            hw_prims += sp.prim == abi::PipePrim::kPoints ? sp.count
                        : sp.prim == abi::PipePrim::kLines ? sp.count / 2u : sp.count / 3u;
            if (pl.depth && pl.samples == 1) {
                if (s.depth_write) d.z_dirty = true;
                if (s.stencil_en && (st.ds.front.writemask || st.ds.back.writemask)) d.s_dirty = true;
            }
        }
        d.ia_verts_adj += static_cast<int64_t>(batch.stats.stat(abi::PipeQueryType::kIaVertices)) - static_cast<int64_t>(hw_verts);
        d.ia_prims_adj += static_cast<int64_t>(batch.stats.stat(abi::PipeQueryType::kIaPrims)) - static_cast<int64_t>(hw_prims);
        d.vs_inv_adj += static_cast<int64_t>(batch.stats.stat(abi::PipeQueryType::kVsInvocations)) - static_cast<int64_t>(hw_verts);
        ++d.hw_draws;
        return true;
    }
    // Memory the draw reads or writes other than its own depth buffer.
    if (st.so.nbuf) overlap_resolve(d, st.so.buf[0].mem.vram, st.so.buf[0].mem.size);
    for (uint32_t i = 0; i < pl.ntargets; ++i)
        if (st.color[i].valid()) overlap_resolve(d, st.color[i].mem.vram, st.color[i].mem.size);
    for (uint32_t stg = 0; stg < 2; ++stg) {
        const auto& ir = *(stg ? st.fs_ir : st.vs_ir);
        for (const auto& smp : ir.samplers) overlap_resolve(d, st.tex[stg][smp.unit].tex.mem.vram, st.tex[stg][smp.unit].tex.mem.size);
        for (const auto& sb : ir.sbufs) overlap_resolve(d, st.gfx_sbuf[stg][sb.binding].vram, st.gfx_sbuf[stg][sb.binding].size);
        for (const auto& im : ir.images) overlap_resolve(d, st.gfx_img[stg][im.unit].tex.mem.vram, st.gfx_img[stg][im.unit].tex.mem.size);
    }
    for (uint32_t a = 0; a < st.nattrib; ++a) overlap_resolve(d, st.vb[st.attrib[a].slot].mem.vram, st.vb[st.attrib[a].slot].mem.size);
    if (draw.indexed) overlap_resolve(d, st.ib.mem.vram, st.ib.mem.size);
    DrawState s{.isa = d.isa, .attr_ring = d.attr_ring ? d.mc + d.attr_ring : 0, .pc_lines = d.pc_lines};
    s.width = pl.width, s.height = pl.height;
    s.samples = pl.samples;
    s.msaa_en = pl.samples > 1 && (st.rs.flags & abi::kPipeRsMultisample);
    s.sample_mask = st.ms.mask;
    const bool int0 = pl.ntargets && st.color[0].valid() && P::fmt_is_integer(st.color[0].fmt);
    s.alpha_to_cov = st.ms.alpha_to_coverage && !int0 && (!pl.ntargets || (st.blend[0].color_mask & 15) != 0);
    if (pl.depth && !bind_draw_zs(d, st, s, 0)) return false;
    Frame f{d, (depth_reserve(d) + 65535u) & ~65535u};
    auto* ps = const_cast<PsVariant*>(pl.ps);
    auto* vs = const_cast<VsVariant*>(pl.vs);
    TessEntry* te = pl.tess;
    GsEntry* ge = pl.gs;
    int64_t base;
    uint64_t in_table, vs_cb, ps_cb, vs_sb = 0, ps_sb = 0, vs_img = 0, img = 0;
    if (pl.hw_tess && d.tess_rings_dirty) {
        s.tess_rings_init = true;
        s.tf_ring_mc = d.mc + d.tess_off + d.tess_bytes;
        s.tf_ring_dw = d.tf_bytes / 4u;
        // GFX10.3 encodes the number of 8K-dword off-chip buffers minus one.
        s.hs_offchip_param = d.tess_bytes / (32u << 10) - 1u;
    }
    if (pl.hw_gs) {
        auto upload_gs_all = [&]() {
            if (!upload(d, ps->ps.fs.code, ps->mc, ps->gen) ||
                !upload(d, ge->esgs.code, ge->esgs_mc, ge->esgs_gen) ||
                !upload(d, ge->copy_vs.code, ge->copy_mc, ge->copy_gen) ||
                (ge->has_tess && !upload(d, ge->lshs.code, ge->hs_mc, ge->hs_gen)))
                return false;
            return ps->gen == d.code_gen && ge->esgs_gen == d.code_gen && ge->copy_gen == d.code_gen &&
                   (!ge->has_tess || ge->hs_gen == d.code_gen);
        };
        if (!upload_gs_all() && !upload_gs_all()) {
            self->pipe_reason = "shader too large";
            return false;
        }
        uint64_t hs_cb = 0, tes_cb = 0, gs_cb = 0, ring_tab = 0, gsvs_tab = 0;
        uint8_t* gt = f.alloc(16u, gsvs_tab, 16u);
        uint8_t* rt = ge->has_tess ? f.alloc(32u, ring_tab, 16u) : nullptr;
        if (!gt || (ge->has_tess && !rt) || !indices(f, st, draw, s, base) || !inputs(f, st, draw, base, in_table) ||
            !constants(f, st, 0, *st.vs_ir, vs_cb) ||
            (ge->has_tess && (!constants(f, st, P::kStageTcs, *st.tcs_ir, hs_cb) ||
                              !constants(f, st, P::kStageTes, *st.tes_ir, tes_cb))) ||
            !constants(f, st, P::kStageGs, *st.gs_ir, gs_cb) || !constants(f, st, 1, *st.fs_ir, ps_cb) ||
            !storage_bufs(f, st, 1, *st.fs_ir, ps->imgs, ps_sb) || !images(f, st, 1, *st.fs_ir, img, ps->ps.fs.needs_mip_table)) {
            self->pipe_reason = "draw memory";
            return false;
        }
        raw_descriptor(d.isa, gt, d.mc + d.gsvs_off, d.gsvs_bytes);
        if (ge->has_tess) {
            raw_descriptor(d.isa, rt + 0, d.mc + d.tess_off, d.tess_bytes);
            raw_descriptor(d.isa, rt + 16, d.mc + d.tess_off + d.tess_bytes, d.tf_bytes);
            s.tess = true;
            s.hs = ge->hs_mc;
            s.hs_vgprs = ge->lshs.num_vgprs, s.hs_lds_bytes = ge->lshs.lds_bytes;
            s.hs_user[0] = static_cast<uint32_t>(in_table), s.hs_user[1] = static_cast<uint32_t>(in_table >> 32);
            s.hs_user[2] = static_cast<uint32_t>(vs_cb), s.hs_user[3] = static_cast<uint32_t>(vs_cb >> 32);
            s.hs_user[4] = static_cast<uint32_t>(hs_cb), s.hs_user[5] = static_cast<uint32_t>(hs_cb >> 32);
            s.hs_user[6] = static_cast<uint32_t>(ring_tab), s.hs_user[7] = static_cast<uint32_t>(ring_tab >> 32);
            s.hs_user_count = 8;
            s.ls_hs_config = ge->tl.num_patches | (uint32_t{ge->tl.in_cp} << 8) | (uint32_t{ge->tl.out_cp} << 14);
            const auto dom = st.tes_ir->domain;
            const uint32_t t_type = dom == S::Domain::kIsolines ? 0u : dom == S::Domain::kTriangles ? 1u : 2u;
            const uint32_t t_part = st.tes_ir->spacing == S::Spacing::kFractionalOdd ? 2u
                                    : st.tes_ir->spacing == S::Spacing::kFractionalEven ? 3u : 0u;
            const uint32_t t_topo = st.tes_ir->point_mode ? 0u : dom == S::Domain::kIsolines ? 1u : st.tes_ir->ccw ? 2u : 3u;
            s.tf_param = t_type | (t_part << 2) | (t_topo << 5);
            s.gs_user[0] = static_cast<uint32_t>(ring_tab), s.gs_user[1] = static_cast<uint32_t>(ring_tab >> 32);
            s.gs_user[2] = static_cast<uint32_t>(tes_cb), s.gs_user[3] = static_cast<uint32_t>(tes_cb >> 32);
        } else {
            s.gs_user[0] = static_cast<uint32_t>(in_table), s.gs_user[1] = static_cast<uint32_t>(in_table >> 32);
            s.gs_user[2] = static_cast<uint32_t>(vs_cb), s.gs_user[3] = static_cast<uint32_t>(vs_cb >> 32);
        }
        s.gs_user[4] = static_cast<uint32_t>(gs_cb), s.gs_user[5] = static_cast<uint32_t>(gs_cb >> 32);
        s.gs_user[6] = static_cast<uint32_t>(gsvs_tab), s.gs_user[7] = static_cast<uint32_t>(gsvs_tab >> 32);
        s.gs_user_count = 8;
        s.gs = true;
        s.esgs = ge->esgs_mc, s.vs = ge->copy_mc, s.ps = ps->mc;
        s.gs_vgprs = ge->esgs.num_vgprs, s.gs_lds_bytes = ge->esgs.lds_bytes;
        s.gs_invocations = st.gs_ir->gs_invocations;
        s.gs_onchip_cntl = uint32_t{ge->gl.es_verts_per_subgrp} |
                           (uint32_t{ge->gl.gs_prims_per_subgrp} << 11) |
                           (uint32_t{ge->gl.gs_prims_per_subgrp} * s.gs_invocations << 22);
        s.gs_out_prim = st.gs_ir->gs_out == S::GsPrim::kPoints ? 0u : st.gs_ir->gs_out == S::GsPrim::kLines ? 1u : 2u;
        s.esgs_itemsize = ge->gl.esgs_itemsize;
        s.gsvs_itemsize = ge->gl.gsvs_itemsize;
        s.gs_vert_itemsize = ge->gl.gsvs_vert_dw;
        s.gs_max_vert_out = ge->gl.max_verts;
        if (d.gs_rings_dirty) {
            s.gs_rings_init = true;
            s.gsvs_ring_size = d.gsvs_bytes / 256u;
        }
        s.vs_user[0] = static_cast<uint32_t>(gsvs_tab), s.vs_user[1] = static_cast<uint32_t>(gsvs_tab >> 32);
        s.vs_user_count = 2;
        s.vs_vgprs = ge->copy_vs.num_vgprs;
    } else if (pl.hw_tess) {
        if (!upload(d, ps->ps.fs.code, ps->mc, ps->gen) ||
            !upload(d, te->lshs.code, te->hs_mc, te->hs_gen) ||
            !upload(d, te->tes.code, te->tes_mc, te->tes_gen) ||
            ps->gen != d.code_gen || te->hs_gen != d.code_gen) {
            if (!upload(d, ps->ps.fs.code, ps->mc, ps->gen) ||
                !upload(d, te->lshs.code, te->hs_mc, te->hs_gen) ||
                !upload(d, te->tes.code, te->tes_mc, te->tes_gen)) {
                self->pipe_reason = "shader too large";
                return false;
            }
        }
        uint64_t hs_cb = 0, tes_cb = 0, tes_sb = 0, tes_img = 0, ring_tab = 0;
        uint8_t* rt = f.alloc(32u, ring_tab, 16u);
        if (!rt || !indices(f, st, draw, s, base) || !inputs(f, st, draw, base, in_table) ||
            !constants(f, st, 0, *st.vs_ir, vs_cb) || !constants(f, st, P::kStageTcs, *st.tcs_ir, hs_cb) ||
            !constants(f, st, P::kStageTes, *st.tes_ir, tes_cb) || !constants(f, st, 1, *st.fs_ir, ps_cb) ||
            !storage_bufs(f, st, P::kStageTes, *st.tes_ir, S::LinearImages{}, tes_sb) ||
            !storage_bufs(f, st, 1, *st.fs_ir, ps->imgs, ps_sb) ||
            !images(f, st, P::kStageTes, *st.tes_ir, tes_img) || !images(f, st, 1, *st.fs_ir, img, ps->ps.fs.needs_mip_table)) {
            self->pipe_reason = "draw memory";
            return false;
        }
        raw_descriptor(d.isa, rt + 0, d.mc + d.tess_off, d.tess_bytes);
        raw_descriptor(d.isa, rt + 16, d.mc + d.tess_off + d.tess_bytes, d.tf_bytes);
        s.tess = true;
        s.hs = te->hs_mc, s.vs = te->tes_mc, s.ps = ps->mc;
        s.hs_vgprs = te->lshs.num_vgprs, s.hs_lds_bytes = te->lshs.lds_bytes;
        s.hs_user[0] = static_cast<uint32_t>(in_table), s.hs_user[1] = static_cast<uint32_t>(in_table >> 32);
        s.hs_user[2] = static_cast<uint32_t>(vs_cb), s.hs_user[3] = static_cast<uint32_t>(vs_cb >> 32);
        s.hs_user[4] = static_cast<uint32_t>(hs_cb), s.hs_user[5] = static_cast<uint32_t>(hs_cb >> 32);
        s.hs_user[6] = static_cast<uint32_t>(ring_tab), s.hs_user[7] = static_cast<uint32_t>(ring_tab >> 32);
        s.hs_user_count = 8;
        s.vs_user[0] = static_cast<uint32_t>(ring_tab), s.vs_user[1] = static_cast<uint32_t>(ring_tab >> 32);
        s.vs_user[2] = static_cast<uint32_t>(tes_cb), s.vs_user[3] = static_cast<uint32_t>(tes_cb >> 32);
        s.vs_user[4] = static_cast<uint32_t>(tes_sb), s.vs_user[5] = static_cast<uint32_t>(tes_sb >> 32);
        s.vs_user[6] = static_cast<uint32_t>(tes_img), s.vs_user[7] = static_cast<uint32_t>(tes_img >> 32);
        s.vs_user_count = 8;
        s.vs_vgprs = te->tes.num_vgprs < 8u ? 8u : te->tes.num_vgprs;
        s.ls_hs_config = te->tl.num_patches | (uint32_t{te->tl.in_cp} << 8) | (uint32_t{te->tl.out_cp} << 14);
        const auto dom = st.tes_ir->domain;
        const uint32_t t_type = dom == S::Domain::kIsolines ? 0u : dom == S::Domain::kTriangles ? 1u : 2u;
        const uint32_t t_part = st.tes_ir->spacing == S::Spacing::kFractionalOdd ? 2u
                                : st.tes_ir->spacing == S::Spacing::kFractionalEven ? 3u : 0u;
        const uint32_t t_topo = st.tes_ir->point_mode ? 0u : dom == S::Domain::kIsolines ? 1u : st.tes_ir->ccw ? 2u : 3u;
        s.tf_param = t_type | (t_part << 2) | (t_topo << 5);
    } else {
        if (!upload(d, ps->ps.fs.code, ps->mc, ps->gen) || !upload(d, vs->vs.code, vs->mc, vs->gen) ||
            ps->gen != d.code_gen) {
            // A reset during the second upload invalidated the first: retry once.
            if (!upload(d, ps->ps.fs.code, ps->mc, ps->gen) || !upload(d, vs->vs.code, vs->mc, vs->gen)) {
                self->pipe_reason = "shader too large";
                return false;
            }
        }
        s.vs = vs->mc, s.ps = ps->mc;
        if (!indices(f, st, draw, s, base) || !inputs(f, st, draw, base, in_table) ||
            !constants(f, st, 0, *st.vs_ir, vs_cb) || !constants(f, st, 1, *st.fs_ir, ps_cb) ||
            !storage_bufs(f, st, 0, *st.vs_ir, vs->imgs, vs_sb) || !storage_bufs(f, st, 1, *st.fs_ir, ps->imgs, ps_sb) ||
            !images(f, st, 0, *st.vs_ir, vs_img) || !images(f, st, 1, *st.fs_ir, img, ps->ps.fs.needs_mip_table)) {
            self->pipe_reason = "draw memory";
            return false;
        }
        if (st.so.nbuf) {
            const auto& b = st.so.buf[0];
            const uint64_t offset = st.so.append ? uint64_t{st.so.vertices[0]} * b.stride : 0;
            auto* desc = f.alloc(16, vs_sb);
            if (!desc) return false;
            raw_descriptor(d.isa, desc, vram_mc(d, b.mem.vram + offset), uint64_t{draw.count} * b.stride);
        }
        s.vs_user[0] = static_cast<uint32_t>(in_table), s.vs_user[1] = static_cast<uint32_t>(in_table >> 32);
        s.vs_user[2] = static_cast<uint32_t>(vs_cb), s.vs_user[3] = static_cast<uint32_t>(vs_cb >> 32);
        if (vs_img) {
            s.vs_user[4] = static_cast<uint32_t>(vs_sb), s.vs_user[5] = static_cast<uint32_t>(vs_sb >> 32);
            s.vs_user[6] = static_cast<uint32_t>(vs_img), s.vs_user[7] = static_cast<uint32_t>(vs_img >> 32);
            s.vs_user_count = 8;
        } else if (vs_sb) {
            s.vs_user[4] = static_cast<uint32_t>(vs_sb), s.vs_user[5] = static_cast<uint32_t>(vs_sb >> 32);
            s.vs_user_count = 6;
        } else {
            s.vs_user_count = 4;
        }
        const uint32_t min_vgprs = is_gfx11_plus(d.isa) && vs->vs.instance_id ? 9u : 8u;
        s.vs_vgprs = vs->vs.num_vgprs < min_vgprs ? min_vgprs : vs->vs.num_vgprs;
    }
    const auto rows = P::coord_rows(st.rs.flags, st.rs.coord_row, s.height);
    s.ps_user[0] = static_cast<uint32_t>(img), s.ps_user[1] = static_cast<uint32_t>(img >> 32);
    s.ps_user[2] = static_cast<uint32_t>(ps_cb), s.ps_user[3] = static_cast<uint32_t>(ps_cb >> 32);
    s.ps_user[4] = gpu::fmath::bits(rows.scale), s.ps_user[5] = gpu::fmath::bits(rows.offset);
    s.ps_user[6] = static_cast<uint32_t>(ps_sb), s.ps_user[7] = static_cast<uint32_t>(ps_sb >> 32);
    s.ps_user_count = kPixelUserSgprs;
    const auto& pso = ps->ps;
    s.ps_general = true;
    s.ps_vgprs = pso.fs.num_vgprs;
    s.ps_input_ena = pso.input_ena;
    s.sample_shading = pso.per_sample || st.ms.per_sample(pl.samples);
    s.col_format = pso.col_format;
    s.z_format = pso.z_format;
    s.db_shader = pso.db_control;
    s.vs_params = s.ps_params = static_cast<uint32_t>(pso.params.size());
    for (uint32_t p = 0; p < pso.params.size(); ++p) {
        const auto& in = st.fs_ir->inputs[pso.params[p]];
        if (in.sem == S::Sem::kPointCoord) {
            s.point_sprite = true;
            s.sprite_lower_left = st.rs.flags & abi::kPipeRsPointSpriteLowerLeft;
            s.ps_input_cntl[p] = (1u << 17) | 0x20u; // PT_SPRITE_TEX, default parameter
            continue;
        }
        bool linked = false;
        const auto& vout = pl.hw_gs ? st.gs_ir->outputs : pl.hw_tess ? st.tes_ir->outputs : st.vs_ir->outputs;
        for (const auto& o : vout) linked |= o.sem == in.sem && o.index == in.index;
        // Unwritten inputs read (0, 0, 0, 1) as in the software pipe.
        s.ps_input_cntl[p] = (linked ? p : 0x20u | (1u << 8)) | (uint32_t{pso.flat[p]} << 10);
    }
    // Colour targets
    s.ntargets = pl.ntargets ? pl.ntargets : 1;
    s.shader_mask = 0;
    bool logic = false;
    for (uint32_t i = 0; i < pl.ntargets; ++i) {
        const auto& c = st.color[i];
        if (!c.valid()) continue;
        const FormatInfo* fi;
        target_format(c.fmt, fi);
        auto& t = s.targets[i];
        const bool exported = pso.mrt_mask >> i & 1;
        if (pl.samples > 1) {
            MsLayout ml;
            ms_layout(c.fmt, pl.samples, c.tex_width, c.tex_height, c.depth, ml);
            t.mc = ml.align_mc(vram_mc(d, c.mem.vram));
            t.slice_start = t.slice_max = static_cast<uint16_t>(c.layer);
            t.pitch = 0, t.sw_mode = static_cast<uint8_t>(ml.sw_mode);
        } else {
            t.mc = vram_mc(d, c.mem.vram), t.pitch = c.pitch;
        }
        t.bytes = P::fmt_info(c.fmt).bytes;
        t.format = fi->cb, t.number = fi->number, t.swap = fi->swap;
        t.mask = exported ? st.blend[i].color_mask & 15 : 0;
        const char* why;
        if (!P::fmt_is_integer(c.fmt) && !st.blend[i].logic) blend_control(d.isa, st.blend[i], t.blend, why);
        logic |= st.blend[i].logic;
        if (exported) s.shader_mask |= 15u << (4 * i);
    }
    if (pl.ntargets && st.color[0].valid() && !P::fmt_is_integer(st.color[0].fmt) && !st.blend[0].logic &&
        st.blend[0].dual_source()) {
        s.dual_source = true;
        if (pso.mrt_mask & 2u) s.shader_mask |= 15u << 4;
        if (!(pso.mrt_mask & 3u)) s.targets[0].mask = 0; // no export at all hangs dual-source
    }
    if (logic) s.rop3 = rop3(st.blend[0].logic_op);
    for (uint32_t c = 0; c < 4; ++c) s.blend_color[c] = st.blend_color[c];
    const auto& vsh = pl.hw_gs ? ge->copy_vs : pl.hw_tess ? te->tes : vs->vs;
    s.clip_mask = static_cast<uint8_t>(vsh.clip_mask & st.rs.clip_mask);
    s.cull_mask = vsh.cull_mask;
    // Raster state
    s.native_vs = true;
    s.prim = draw.prim;
    s.vertices = draw.count;
    if (!s.restart) {
        if (draw.prim == abi::PipePrim::kLines) s.vertices -= s.vertices % 2u;
        else if (draw.prim == abi::PipePrim::kTriangles) s.vertices -= s.vertices % 3u;
        else if (draw.prim == abi::PipePrim::kQuads) s.vertices -= s.vertices % 4u;
        else if (draw.prim == abi::PipePrim::kQuadStrip) s.vertices -= s.vertices % 2u;
        else if (draw.prim == abi::PipePrim::kPatches && st.patch_vertices) s.vertices -= s.vertices % st.patch_vertices;
    }
    s.instances = draw.instances;
    s.instance_id = vsh.instance_id;
    s.cull = st.rs.cull;
    s.front_ccw = st.rs.flags & abi::kPipeRsFrontCcw;
    s.half_z = st.rs.flags & abi::kPipeRsClipHalfZ;
    s.flat_first = st.rs.flags & abi::kPipeRsFlatFirst;
    s.depth_clamp = st.rs.flags & abi::kPipeRsDepthClamp;
    s.raster_discard = (st.rs.flags & abi::kPipeRsDiscard) != 0;
    s.count_samples = st.count_samples;
    s.poly_front = st.rs.poly_front, s.poly_back = st.rs.poly_back;
    auto face_off = [&](abi::PipePolyMode m) {
        const uint32_t f = m == abi::PipePolyMode::kFill ? abi::kPipeRsOffsetFill
                           : m == abi::PipePolyMode::kLine ? abi::kPipeRsOffsetLine : abi::kPipeRsOffsetPoint;
        return (st.rs.flags & f) != 0u;
    };
    s.offset_front = face_off(st.rs.poly_front);
    s.offset_back = face_off(st.rs.poly_back);
    if (s.offset_front || s.offset_back) {
        const bool zfloat = st.zs.valid() && st.zs.fmt == F::kZ32Float;
        s.offset_float = zfloat;
        s.offset_db_bits = zfloat ? 23u : (st.zs.valid() && st.zs.fmt == F::kZ16Unorm) ? 16u : 24u;
        s.offset_factor = st.rs.offset_factor;
        s.offset_units = st.rs.offset_units * (zfloat ? 1.0f : 2.0f);
        s.offset_clamp = st.rs.offset_clamp;
    }
    s.point_size = st.rs.point_size;
    s.vertex_point_size = vsh.point_size;
    s.line_width = st.rs.line_width;
    s.vp_x = st.vp.x, s.vp_y = st.vp.y, s.vp_w = st.vp.w, s.vp_h = st.vp.h;
    s.vp_near = st.vp.znear, s.vp_far = st.vp.zfar;
    s.x0 = 0, s.y0 = 0, s.x1 = s.width, s.y1 = s.height;
    if (st.scissor_en) {
        const auto& r = st.scissor;
        if (r.x >= s.width || r.y >= s.height || !r.w || !r.h) {
            // An empty scissor kills fragments, but vertex stores, stream
            // output and primitive statistics still need a real submission.
            if (!st.so.nbuf && !st.gfx_stores && !st.count_stats && !st.count_prims) {
                ++d.hw_noop;
                return true;
            }
            s.raster_discard = true;
        } else {
            s.x0 = r.x, s.y0 = r.y;
            if (r.w < s.width - r.x) s.x1 = r.x + r.w;
            if (r.h < s.height - r.y) s.y1 = r.y + r.h;
        }
    }
    uint32_t cmd[kDrawMaxDw];
    s.border_mc = f.border_mc;
    const uint32_t n = emit_draw(cmd, kDrawMaxDw, s);
    if (!n) {
        self->pipe_reason = "draw state";
        return false;
    }
    // Keep storage writes, queries and feedback reads behind their own fence.
    const auto& color = st.color[0];
    const DrawBatch batch{s.targets[0].mc, s.depth, color.pitch, s.width, s.height, static_cast<uint32_t>(color.fmt),
                          draw.prim == abi::PipePrim::kPoints, s.ps};
    bool compatible = !st.so.nbuf && d.isa == Isa::kGfx103 && pl.samples == 1 && !pl.hw_tess && !pl.hw_gs && pl.ntargets == 1 && color.valid() && !st.count_samples;
    auto aliases = [&](const P::Mem& mem) {
        return mem.size && mem.vram < color.mem.vram + color.mem.size && color.mem.vram < mem.vram + mem.size;
    };
    for (uint32_t stage = 0; compatible && stage < 2; ++stage) {
        const auto& ir = *(stage ? st.fs_ir : st.vs_ir);
        if (!ir.images.empty() || !ir.sbufs.empty()) compatible = false;
        for (const auto& smp : ir.samplers)
            if (aliases(st.tex[stage][smp.unit].tex.mem)) compatible = false;
        for (const auto& u : ir.cbufs)
            if (aliases(st.cb[stage][u.binding].mem)) compatible = false;
    }
    for (uint32_t a = 0; compatible && a < st.nattrib; ++a)
        if (aliases(st.vb[st.attrib[a].slot].mem)) compatible = false;
    if (draw.indexed && aliases(st.ib.mem)) compatible = false;
    if (!gfx_ring_submit_async(d, d.gfx, cmd, n, true, compatible ? &batch : nullptr)) {
        d.graphics_info = "draw_failed";
        return false;
    }
    if (pl.hw_tess) {
        d.tess_rings_dirty = false;
        ++d.hw_tess_draws;
    }
    if (pl.hw_gs) {
        d.gs_rings_dirty = false;
        ++d.hw_gs_draws;
    }
    if (pl.depth && pl.samples == 1) {
        if (s.depth_write) d.z_dirty = true;
        if (s.stencil_en && (st.ds.front.writemask || st.ds.back.writemask)) d.s_dirty = true;
    }
    if (compatible) track_draw(d.gfx, st, draw);
    if (d.isa == Isa::kGfx103) {
        ++d.shader_draws;
        d.vs_dw += vsh.code.size();
        d.ps_dw += pso.fs.code.size();
        d.vs_regs += s.vs_vgprs;
        d.ps_regs += s.ps_vgprs;
    }
    {
        uint64_t np = 0;
        switch (draw.prim) {
        case abi::PipePrim::kPoints:        np = draw.count; break;
        case abi::PipePrim::kLines:         np = draw.count / 2u; break;
        case abi::PipePrim::kLineStrip:     np = draw.count > 1u ? draw.count - 1u : 0u; break;
        case abi::PipePrim::kLineLoop:      np = draw.count > 1u ? draw.count : 0u; break;
        case abi::PipePrim::kTriangles:     np = draw.count / 3u; break;
        case abi::PipePrim::kTriangleStrip:
        case abi::PipePrim::kTriangleFan:
        case abi::PipePrim::kPolygon:       np = draw.count > 2u ? draw.count - 2u : 0u; break;
        case abi::PipePrim::kQuads:         np = (draw.count / 4u) * 2u; break;
        case abi::PipePrim::kQuadStrip:     np = draw.count >= 4u ? ((draw.count - 2u) / 2u) * 2u : 0u; break;
        default: break;
        }
        if (st.so.nbuf) {
            if (!gfx_ring_wait_idle(d, d.gfx)) return false;
            st.so.vertices[0] = (st.so.append ? st.so.vertices[0] : 0) + draw.count;
            d.prims_written[0] += np;
        }
        d.prims_generated[0] += np * draw.instances;
    }
    ++d.hw_draws;
    return true;
}


} // namespace pipe3d
} // namespace fb::rdna
