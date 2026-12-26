// Matrox M9x: sequence0 context init, two-pass 3D state/draws, MRT, FAA, pipe_clear
// Ported from René Rebe's Linux DRM & Mesa M9x drivers (m9_hw_encode.h, m9_triangle.c, m9_draw.c).
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/matrox-m9x/m9x_internal.h"

namespace fb::m9x {

namespace {

// Captured 8d/8e constant span & linked 6c record templates (from m9_passthrough.h).
constexpr uint32_t kSysConstTemplate[48] = {
    0x00000000u, 0x3F800000u, 0x3F800000u, 0x3F000000u, 0x00000000u, 0xBF800000u,
    0x00000000u, 0x3F800000u, 0x00000000u, 0x3C088889u, 0x00000000u, 0x3F800000u,
    0x00000000u, 0xBF800000u, 0x3BCCCCCDu, 0x00000000u, 0x00000000u, 0x00000000u,
    0xBF800000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x43200000u, 0xC2F00000u,
    0x3F000000u, 0x3F800000u, 0x43200000u, 0x42F00000u, 0x3F000000u, 0x43700000u,
    0x00000000u, 0x40000000u, 0xC67F8000u, 0x467F7C00u, 0x00000000u, 0x00000000u,
    0x3F800000u, 0x3F800000u, 0x7F800000u, 0xFF800000u, 0x3F800000u, 0x42BDFCCDu,
    0x3F800000u, 0xC2FDFBBCu, 0x42FE0000u, 0x43000000u, 0x3FA00000u, 0x3FC00000u,
};

constexpr uint32_t kLinkedTemplate[8] = {
    0x43200000u, 0xC2F00000u, 0x3F000000u, 0x00000000u,
    0x43200000u, 0x42F00000u, 0x3F000000u, 0x00000031u,
};

uint32_t f2u(float f) {
    uint32_t u = 0;
    __builtin_memcpy(&u, &f, sizeof(u));
    return u;
}

uint32_t encode_wrap(abi::PipeWrap w) {
    switch (w) {
        case abi::PipeWrap::kRepeat:         return 0u;
        case abi::PipeWrap::kClampToEdge:    return 1u;
        case abi::PipeWrap::kMirroredRepeat: return 4u;
        case abi::PipeWrap::kClampToBorder:  return 7u;
        default:                             return 0u;
    }
}

uint32_t encode_stencil_op(abi::PipeStencilOp op) {
    switch (op) {
        case abi::PipeStencilOp::kKeep:     return 0u;
        case abi::PipeStencilOp::kZero:     return 1u;
        case abi::PipeStencilOp::kReplace:  return 2u;
        case abi::PipeStencilOp::kIncrSat:  return 3u;
        case abi::PipeStencilOp::kDecrSat:  return 4u;
        case abi::PipeStencilOp::kInvert:   return 5u;
        case abi::PipeStencilOp::kIncrWrap: return 6u;
        case abi::PipeStencilOp::kDecrWrap: return 7u;
        default:                            return 0u;
    }
}

uint32_t encode_blend_ae(const gpu::pipe::State& st) {
    const auto& bl = st.blend[0];
    if (!bl.enable) return 0x22444442u;
    auto fac = [](abi::PipeBlendFactor b) -> uint32_t {
        switch (b) {
            case abi::PipeBlendFactor::kZero:             return 0u;
            case abi::PipeBlendFactor::kOne:              return 1u;
            case abi::PipeBlendFactor::kSrcColor:         return 2u;
            case abi::PipeBlendFactor::kOneMinusSrcColor: return 3u;
            case abi::PipeBlendFactor::kSrcAlpha:         return 4u;
            case abi::PipeBlendFactor::kOneMinusSrcAlpha: return 5u;
            case abi::PipeBlendFactor::kDstAlpha:         return 6u;
            case abi::PipeBlendFactor::kOneMinusDstAlpha: return 7u;
            case abi::PipeBlendFactor::kDstColor:         return 8u;
            case abi::PipeBlendFactor::kOneMinusDstColor: return 9u;
            default:                                      return 1u;
        }
    };
    return (1u << 0) |
           (fac(bl.src_rgb) << 4) | (fac(bl.dst_rgb) << 8) |
           (fac(bl.src_a) << 12) | (fac(bl.dst_a) << 16);
}

uint32_t encode_cull_ef(abi::PipeCull cull) {
    if (cull == abi::PipeCull::kFront) return 0x00000100u;
    if (cull == abi::PipeCull::kBack)  return 0x00000200u;
    return 0u;
}

bool emit_transition_start(M9xDev& d, bool first, uint32_t& len_idx_out) {
    len_idx_out = d.cmd_len + 3u;
    const uint32_t w[6] = {
        hw_hdr3(0xE6u, 0xE6u, 0xE6u),
        first ? kTransitionOpen : kTransitionResume,
        first ? kTransitionFirst : kTransitionNext,
        kTransitionLength,
        hw_hdr1(0xE6u),
        kTransitionStart,
    };
    for (uint32_t cw : w) if (!cmd_put(d, cw)) return false;
    return true;
}

bool emit_transition_end(M9xDev& d, bool record) {
    const uint32_t w[6] = {
        hw_hdr1(0xE6u), kTransitionEnd,
        hw_hdr3(0xE6u, 0x44u, 0x44u), kTransitionPublish, kTransitionPublish, kTransitionPublish,
    };
    for (uint32_t cw : w) if (!cmd_put(d, cw)) return false;
    if (record) {
        if (!cmd_put(d, hw_hdr1(0xE6u)) || !cmd_put(d, kTransitionRecord)) return false;
    }
    return true;
}

} // namespace

// First-context activation (sequence0 from m9_triangle.c): opens range, arms banks, seeds system arena.
bool ensure_3d_context(M9xDev& d) {
    if (d.ctx_3d_init) return true;
    if (!d.sys_vram || !d.transient_vram || !d.base.pixels) return false;

    // Seed system constant span + linked 6c record at sys_vram + 0x300.
    volatile uint32_t* sys = d.base.pixels + (d.sys_vram >> 2);
    for (uint32_t i = 0; i < 48u; ++i) sys[i] = abi::cpu_to_le32(kSysConstTemplate[i]);
    for (uint32_t i = 0; i < 8u; ++i)  sys[(0x300u >> 2) + i] = abi::cpu_to_le32(kLinkedTemplate[i]);
    mb();

    const uint32_t t0 = d.token_hw;
    if (!cmd_begin(d)) return false;
    const uint32_t seq0[] = {
        hw_hdr2(0xE6u, 0xE3u), kE6Step, t0 | 1u,
        hw_hdr1(0x43u), t0,
        hw_hdr1(0xE6u), kE6RangeOpen,
        hw_hdr(0xE6u, 0x8Fu, 0x90u, 0x91u), 0x04000001u, 0x80000600u, 0x007FF000u, 0u,
        hw_hdr1(0x92u), 0xFFFFFFFFu,
        hw_hdr3(0x68u, 0x6Bu, 0x6Cu), 0u, 0x1030u, (d.sys_vram + 0x300u) | kTagLocal,
        hw_hdr1(0x6Au), 0x25010000u,
    };
    for (uint32_t w : seq0) if (!cmd_put(d, w)) return false;
    if (!cmd_submit(d, true)) return false;
    d.ctx_3d_init = true;
    return true;
}

// Complete shared raster state (MRT 0..3, depth, stencil, blend, FAA, scissor, depth-bias, textures 0..3).
bool emit_m9x_raster_state(M9xDev& d, const gpu::pipe::State& st, uint32_t units) {
    const uint32_t sc_x0 = st.scissor_en ? st.scissor.x : 0u;
    const uint32_t sc_y0 = st.scissor_en ? st.scissor.y : 0u;
    const uint32_t sc_x1 = st.scissor_en ? (st.scissor.x + st.scissor.w) : st.color[0].width;
    const uint32_t sc_y1 = st.scissor_en ? (st.scissor.y + st.scissor.h) : st.color[0].height;

    const bool faa = (st.color[0].samples > 1u);
    const bool z_en = st.ds.depth_test && st.zs.valid();
    const bool z_wr = z_en && st.ds.depth_write;
    const uint32_t a8 = hw_depth_a8(z_en, z_wr, hw_compare(st.ds.depth_func)) |
                        (st.ds.stencil ? (1u << 5) : 0u);
    const uint32_t a9 = st.ds.stencil
        ? ((hw_compare(st.ds.front.func) & 7u) |
           (encode_stencil_op(st.ds.front.fail) << 3) |
           (encode_stencil_op(st.ds.front.zfail) << 6) |
           (encode_stencil_op(st.ds.front.zpass) << 9) |
           (static_cast<uint32_t>(st.ds.front.ref) << 16) |
           (static_cast<uint32_t>(st.ds.front.mask) << 24))
        : kStencilA9Off;
    const uint32_t aa = st.ds.stencil ? static_cast<uint32_t>(st.ds.front.writemask) : kStencilAaOff;

    // MRT colour target count & enable bits in 0xEF (m9_draw.c: m9_color_enable).
    uint32_t ncolor = 0u;
    uint32_t mrt_ef = 0u;
    for (uint32_t s = 0; s < 4u; ++s) {
        if (!st.color[s].valid()) continue;
        ++ncolor;
        if (s > 0u) mrt_ef |= (0x00080000u << (2u * (s - 1u)));
        const uint32_t span = st.color[s].pitch / 4u;
        if (!cmd_put(d, hw_hdr2(0xB0u + 2u * s, 0xB1u + 2u * s)) ||
            !cmd_put(d, static_cast<uint32_t>(st.color[s].mem.vram) | kTagLocal) ||
            !cmd_put(d, hw_surface_desc0(kFmtA8R8G8B8, 0u, 0u, 0u, span))) return false;
    }
    if (ncolor == 0u) return false;

    const uint32_t depth_span = st.zs.valid() ? (st.zs.pitch / 4u) : 0u;
    const uint32_t ef = 0x000000AAu | hw_depth_ef(z_en, z_wr) | encode_cull_ef(st.rs.cull) |
                        mrt_ef | (faa ? 0x00000001u : 0u);
    const uint32_t ab = (hw_color_mask(st.blend[0].color_mask) & 0xFFFFu) |
                        ((ncolor > 1u ? (hw_color_mask(st.blend[1].color_mask) & 0xFFFFu) : 0xFFFFu) << 16);
    const uint32_t ac = (ncolor > 2u ? (hw_color_mask(st.blend[2].color_mask) & 0xFFFFu) : 0xFFFFu) |
                        ((ncolor > 3u ? (hw_color_mask(st.blend[3].color_mask) & 0xFFFFu) : 0xFFFFu) << 16);
    const uint32_t ae = encode_blend_ae(st);

    const uint32_t state_words[] = {
        hw_hdr2(0xB8u, 0xB9u),
            st.zs.valid() ? (static_cast<uint32_t>(st.zs.mem.vram) | kTagLocal) : 0u,
            st.zs.valid() ? hw_surface_desc0(kFmtD24S8, 0u, 0u, 0u, depth_span) : 0u,
        hw_hdr3(0xA8u, 0xA9u, 0xAAu), a8, a9, aa,
        hw_hdr3(0xABu, 0xACu, 0xAEu), ab, ac, ae,
        hw_hdr3(0xF0u, 0xEFu, 0xD7u), faa ? 0x00000004u : 0x00000000u, ef, 0x00000004u,
        hw_hdr(0xF5u, 0xF6u, 0xC4u, 0xC5u),
            (sc_y0 << 16) | (sc_x0 & 0xFFFFu), (sc_y1 << 16) | (sc_x1 & 0xFFFFu),
            (sc_y0 << 16) | (sc_x0 & 0xFFFFu), (sc_y1 << 16) | (sc_x1 & 0xFFFFu),
        hw_hdr1(0xF1u), 0u,
    };
    for (uint32_t w : state_words) if (!cmd_put(d, w)) return false;

    if (faa) {
        // M9x FAA multisample control words (m9_draw.c: ad/af).
        const uint32_t faa_w[7] = {
            hw_hdr(0xADu, 0xADu, 0xADu, 0xADu), 0x20u, 0x20u, 0x20u, 0x20u,
            hw_hdr1(0xAFu), 0x01u,
        };
        for (uint32_t w : faa_w) if (!cmd_put(d, w)) return false;
    }

    if (st.rs.offset_factor != 0.0f || st.rs.offset_units != 0.0f) {
        const float norm_units = st.rs.offset_units / 16777215.0f;
        if (!cmd_put(d, hw_hdr2(0xD0u, 0xD1u)) ||
            !cmd_put(d, f2u(norm_units)) ||
            !cmd_put(d, f2u(st.rs.offset_factor))) return false;
    }

    // Bind active texture units 0..3 (m9_hw_encode.h).
    for (uint32_t u = 0; u < 4u; ++u) {
        if (u >= units || !st.tex[1][u].bound() || st.tex[1][u].tex.width == 0u || st.tex[1][u].tex.height == 0u) {
            if (!cmd_put(d, hw_hdr1(0x70u + u)) || !cmd_put(d, 0u)) return false;
            continue;
        }
        const auto& tex = st.tex[1][u].tex;
        const auto& smp = st.tex[1][u].samp;
        const uint32_t filt = ((smp.min == abi::PipeFilter::kLinear) ? 0x002u : 0u) |
                              ((smp.mag == abi::PipeFilter::kLinear) ? 0x010u : 0u) |
                              ((smp.mip == abi::PipeMipFilter::kLinear) ? 0x100u
                             : (smp.mip == abi::PipeMipFilter::kNearest) ? 0x080u : 0u);
        const uint32_t w7c = 0x00009200u | filt |
                             (encode_wrap(smp.wrap[0]) << 22) |
                             (encode_wrap(smp.wrap[1]) << 25);
        const uint32_t levels = tex.levels > 1u ? (tex.levels & 0xFu) : 1u;
        const uint32_t tex_words[] = {
            hw_hdr1(0x70u + u), 0x00040018u,
            hw_hdr3(0x78u, 0x79u, 0x7Au),
                static_cast<uint32_t>(tex.mem.vram) | kTagLocal,
                (kFmtA8R8G8B8 << 24) | (tex.width & 0xFFFFu),
                (levels << 28) | (1u << 16) | (tex.height & 0xFFFFu),
            hw_hdr2(0x7Cu, 0x7Du), w7c, 0u,
        };
        for (uint32_t w : tex_words) if (!cmd_put(d, w)) return false;
    }
    return true;
}

void pipe_caps(FbDev*, abi::PipeCaps& caps) {
    caps.hw_level = static_cast<uint32_t>(abi::PipeLevel::kSm2);
    caps.features = abi::kPipeFeatHw | abi::kPipeFeatVertexHw | abi::kPipeFeatFallback |
                    abi::kPipeFeatNpot | abi::kPipeFeatTex3d | abi::kPipeFeatTexCube;
    caps.features2 |= abi::kPipeFeat2Tex3dTarget;
    caps.max_fs_units = 4u;
    caps.max_targets = 4u;
    caps.max_tex_size = 2048u;
    caps.max_vs_insts = 128u;
    caps.max_fs_insts = 128u;
}

bool pipe_clear(FbDev* self, gpu::pipe::State& st, const gpu::pipe::Clear& clear) {
    auto* d = reinterpret_cast<M9xDev*>(self);
    if (!d || !d->engine_ok || d->hung) return false;

    const uint32_t x = st.scissor_en ? st.scissor.x : 0u;
    const uint32_t y = st.scissor_en ? st.scissor.y : 0u;
    const uint32_t w = st.scissor_en ? st.scissor.w : st.color[0].width;
    const uint32_t h = st.scissor_en ? st.scissor.h : st.color[0].height;
    if (w == 0u || h == 0u) return true;

    if ((clear.mask & abi::kPipeClearColor) != 0u && st.color[0].valid()) {
        auto cl = [](float v) -> uint32_t {
            if (v <= 0.0f) return 0u;
            if (v >= 1.0f) return 255u;
            return static_cast<uint32_t>(v * 255.0f + 0.5f);
        };
        const uint32_t argb = (cl(clear.color[3]) << 24) | (cl(clear.color[0]) << 16) |
                              (cl(clear.color[1]) << 8) | cl(clear.color[2]);
        if (!hw_fill_area(self, Area{st.color[0].mem.vram, st.color[0].pitch, x, y}, w, h, 4u, argb)) {
            return false;
        }
    }

    if ((clear.mask & (abi::kPipeClearDepth | abi::kPipeClearStencil)) != 0u && st.zs.valid()) {
        const float zd = clear.depth < 0.0f ? 0.0f : (clear.depth > 1.0f ? 1.0f : clear.depth);
        const uint32_t z24 = static_cast<uint32_t>(static_cast<double>(zd) * 16777215.0 + 0.5) & 0xFFFFFFu;
        const uint32_t s8 = static_cast<uint32_t>(clear.stencil & 0xFFu);
        const uint32_t word = (s8 << 24) | z24;
        if (!hw_fill_area(self, Area{st.zs.mem.vram, st.zs.pitch, x, y}, w, h, 4u, word)) {
            return false;
        }
    }
    return true;
}

bool draw_tris(FbDev* self, const gpu::pipe::State& st, const tnl::Batch& batch) {
    auto* d = reinterpret_cast<M9xDev*>(self);
    if (!d || !d->engine_ok || d->hung || batch.verts < 3u || !st.color[0].valid()) return false;
    if (!d->fill_src_vram || !ensure_3d_context(*d)) return false;

    const uint32_t units = batch.units > 4u ? 4u : batch.units;
    const uint32_t dw_per_vtx = 5u + units * 2u;
    const uint32_t max_verts = (kFillScratchBytes / 4u) / dw_per_vtx;
    if (max_verts < 3u) return false;

    uint32_t v = 0;
    while (v + 3u <= batch.verts) {
        uint32_t chunk = batch.verts - v;
        chunk -= chunk % 3u;
        if (chunk > max_verts) chunk = max_verts - (max_verts % 3u);

        volatile uint32_t* vdst = d->base.pixels + (d->fill_src_vram >> 2);
        uint32_t out_i = 0;
        for (uint32_t i = 0; i < chunk; ++i) {
            const tnl::Vertex& vx = batch.vertex(v + i);
            vdst[out_i++] = abi::cpu_to_le32(f2u(vx.x));
            vdst[out_i++] = abi::cpu_to_le32(f2u(vx.y));
            vdst[out_i++] = abi::cpu_to_le32(f2u(vx.z));
            vdst[out_i++] = abi::cpu_to_le32(f2u(vx.rhw));
            vdst[out_i++] = abi::cpu_to_le32(tnl::color_with_spec(vx));
            for (uint32_t u = 0; u < units; ++u) {
                const float* tc = batch.tex(v + i, u);
                vdst[out_i++] = abi::cpu_to_le32(f2u(tc[0]));
                vdst[out_i++] = abi::cpu_to_le32(f2u(tc[1]));
            }
        }
        mb();

        if (!cmd_begin(*d)) return false;
        d->state_2d_loaded = false;

        // Pass 1 (Preprocessing): bind 4 transient stream targets & source buffer.
        uint32_t pre_len_idx = 0;
        if (!emit_transition_start(*d, true, pre_len_idx)) return false;
        const uint32_t pre_words[] = {
            hw_hdr(0xB0u, 0xB2u, 0xB4u, 0xB8u),
                (d->transient_vram + 0u * kTransientView) | kTagLocal,
                (d->transient_vram + 3u * kTransientView) | kTagLocal,
                (d->transient_vram + 1u * kTransientView) | kTagLocal,
                (d->transient_vram + 2u * kTransientView) | kTagLocal,
            hw_hdr2(0x00u, 0x10u), d->fill_src_vram | kTagLocal, (dw_per_vtx * 4u) | ((dw_per_vtx * 4u) << 16),
            hw_hdr3(0x8Cu, 0x8Du, 0x8Eu), 0x00501800u, d->sys_vram | kTagLocal, (d->sys_vram + 192u) | kTagLocal,
            hw_hdr1(0x6Cu), (d->sys_vram + 0x300u) | kTagLocal,
        };
        for (uint32_t w : pre_words) if (!cmd_put(*d, w)) return false;
        const uint32_t pre_draw_at = d->cmd_len;
        if (!cmd_put(*d, kDrawNumericHdr) || !cmd_put(*d, 0u) ||
            !cmd_put(*d, 0x20000000u | (chunk & 0x0FFFFFFFu))) return false;
        d->cmd_cpu[pre_len_idx] = abi::cpu_to_le32(kTransitionLength | ((pre_draw_at - (pre_len_idx - 3u)) & 0xFFFFu));
        if (!emit_transition_end(*d, false)) return false;

        // Inter-pass dependency step (m9_draw.c).
        const uint32_t dep_tok = d->token_hw;
        if (!cmd_put(*d, hw_hdr2(0xE6u, 0xE3u)) || !cmd_put(*d, kE6Step) || !cmd_put(*d, dep_tok) ||
            !cmd_put(*d, hw_hdr1(0x43u)) || !cmd_put(*d, dep_tok)) return false;

        // Pass 2 (Raster): consume 4 transient streams into render target(s).
        uint32_t rast_len_idx = 0;
        if (!emit_transition_start(*d, false, rast_len_idx)) return false;
        if (!emit_m9x_raster_state(*d, st, units)) return false;

        const uint32_t rast_streams[] = {
            hw_hdr(0x88u, 0x89u, 0x8Au, 0xC1u), 0x0100DFF0u, 0xFE207FF8u, 0u, 0u,
            hw_hdr3(0x00u, 0x01u, 0x10u),
                (d->transient_vram + 0u * kTransientView) | kTagLocal,
                (d->transient_vram + 1u * kTransientView) | kTagLocal, 0x00100010u,
            hw_hdr3(0x02u, 0x03u, 0x11u),
                (d->transient_vram + 2u * kTransientView) | kTagLocal,
                (d->transient_vram + 3u * kTransientView) | kTagLocal, 0x00100006u,
            hw_hdr2(0x22u, 0x6Au), 0x00000400u, 0x25010000u,
            hw_hdr(0x23u, 0x23u, 0x23u, 0x23u), 0x80100D88u, 0x801006B6u, 0x00010688u, 0x00C231B6u,
            hw_hdr(0x23u, 0x23u, 0x23u, 0x23u), 0x00D30688u, 0u, 0u, 0u,
        };
        for (uint32_t w : rast_streams) if (!cmd_put(*d, w)) return false;

        const uint32_t rast_draw_at = d->cmd_len;
        if (!cmd_put(*d, kDrawNumericHdr) || !cmd_put(*d, 0u) ||
            !cmd_put(*d, 0x20000000u | (chunk & 0x0FFFFFFFu))) return false;
        d->cmd_cpu[rast_len_idx] = abi::cpu_to_le32(kTransitionLength | ((rast_draw_at - (rast_len_idx - 3u)) & 0xFFFFu));
        if (!emit_transition_end(*d, false)) return false;

        const bool more = (v + chunk < batch.verts);
        if (!cmd_submit(*d, more)) return false;
        v += chunk;
    }
    return true;
}

} // namespace fb::m9x
