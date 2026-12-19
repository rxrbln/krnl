// amd-r600: r600_3d
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "r600_internal.h"

namespace fb::r600 {


// --- 3D Pipeline State Helpers ---
uint32_t r600_map_cmp(uint32_t f) {
    switch (f) {
        case 0u: return kR600CmpNever;
        case 1u: return kR600CmpLess;
        case 2u: return kR600CmpEqual;
        case 3u: return kR600CmpLEqual;
        case 4u: return kR600CmpGreater;
        case 5u: return kR600CmpNotEqual;
        case 6u: return kR600CmpGEqual;
        default: return kR600CmpAlways;
    }
}

uint32_t r600_map_stencil_op(uint32_t op) {
    switch (op) {
        case 1u: return kR600StencilZero;
        case 2u: return kR600StencilReplace;
        case 3u: return kR600StencilIncrClamp;
        case 4u: return kR600StencilDecrClamp;
        case 5u: return kR600StencilInvert;
        case 6u: return kR600StencilIncrWrap;
        case 7u: return kR600StencilDecrWrap;
        default: return kR600StencilKeep;
    }
}

uint32_t r600_map_tex_fmt(uint8_t fmt) {
    switch (fmt) {
        case 1u: return kFmt5_6_5;
        case 2u: return kFmt4_4_4_4;
        case 3u: return kFmt1_5_5_5;
        default: return kFmt8_8_8_8;
    }
}

void r600_emit_static_init(R600Dev* d) {
    if (d->pipeline_inited) return;
    r600_init_base_shaders(d);

    auto emit = [d](uint32_t dw) { r600_ring_emit(d, dw); };
    // SQ resource partitioning differs between R600 (TeraScale 1a) and R700 (TeraScale 1b)
    if (d->gen == R600Gen::kR700) {
        // R700: VC_ENABLE | DX9_CONSTS | ALU_INST_PREFER_VECTOR
        pm4_set_config_reg(emit, kCfgSqConfig, (1u << 0) | (1u << 2) | (1u << 3) | (3u << 24));
        pm4_set_config_reg(emit, kCfgSqGprResMgmt1, (124u << 0) | (60u << 16) | (4u << 28));
        pm4_set_config_reg(emit, kCfgSqGprResMgmt2, 0u);
        pm4_set_config_reg(emit, kCfgSqThreadResMgmt, (128u << 0) | (64u << 8));
        pm4_set_config_reg(emit, kCfgSqStackResMgmt1, (64u << 0) | (64u << 16));
        pm4_set_config_reg(emit, kCfgSqStackResMgmt2, 0u);
    } else {
        // R600: DX9_CONSTS | ALU_INST_PREFER_VECTOR
        pm4_set_config_reg(emit, kCfgSqConfig, (1u << 2) | (1u << 3) | (1u << 24));
        pm4_set_config_reg(emit, kCfgSqGprResMgmt1, (120u << 0) | (60u << 16) | (4u << 28));
        pm4_set_config_reg(emit, kCfgSqGprResMgmt2, 0u);
        pm4_set_config_reg(emit, kCfgSqThreadResMgmt, (96u << 0) | (48u << 8));
        pm4_set_config_reg(emit, kCfgSqStackResMgmt1, (48u << 0) | (48u << 16));
        pm4_set_config_reg(emit, kCfgSqStackResMgmt2, 0u);
    }
    pm4_set_config_reg(emit, kCfgSpiConfigCntl, 0u);

    // Pre-transformed screen-space coordinates: disable viewport transform & clip bypass
    pm4_set_context_reg(emit, kCtxPaClClipCntl, (1u << 16) | (1u << 22)); // CLIP_DISABLE | DX_CLIP_SPACE_DEF
    pm4_set_context_reg(emit, kCtxPaSuScModeCntl, (1u << 11));           // FACE=CCW, no culling
    pm4_set_context_reg(emit, kCtxPaClVteCntl, 0u);                      // Screen-space XYZW direct
    pm4_set_context_reg(emit, kCtxPaSuVtxCntl, (1u << 0) | (1u << 5));   // PIX_CENTER=OGL, QUANT_MODE=1/256
    pm4_set_context_reg(emit, kCtxPaScWindowOffset, 0u);
    pm4_set_context_reg(emit, kCtxPaScVportZmin0, f2u(0.0f));
    pm4_set_context_reg(emit, kCtxPaScVportZmax0, f2u(1.0f));
    pm4_set_context_reg(emit, kCtxPaClVportXscale0, f2u(1.0f));
    pm4_set_context_reg(emit, kCtxPaClVportXoffset0, f2u(0.0f));
    pm4_set_context_reg(emit, kCtxPaClVportYscale0, f2u(1.0f));
    pm4_set_context_reg(emit, kCtxPaClVportYoffset0, f2u(0.0f));
    pm4_set_context_reg(emit, kCtxPaClVportZscale0, f2u(1.0f));
    pm4_set_context_reg(emit, kCtxPaClVportZoffset0, f2u(0.0f));
    pm4_set_context_reg(emit, kCtxVgtMaxVtxIndx, 0xFFFFFFFFu);
    pm4_set_context_reg(emit, kCtxVgtMinVtxIndx, 0u);

    // SPI VS -> PS wiring (4 params: COLOR=0, SPEC=1, UV0=2, UV1=3)
    pm4_set_context_reg(emit, kCtxSpiVsOutConfig, (3u << 1)); // VS_EXPORT_COUNT = 3 (4 params)
    pm4_set_context_reg(emit, kCtxSpiVsOutId0, (0u << 0) | (1u << 8) | (2u << 16) | (3u << 24));
    for (uint32_t i = 0; i < 4u; ++i) {
        pm4_set_context_reg(emit, kCtxSpiPsInputCntl0 + i * 4u, i & 0xFFu);
    }
    pm4_set_context_reg(emit, kCtxSpiPsInControl0, (4u << 0) | (1u << 8)); // NUM_INTERP=4, PERSP_GRADIENT_ENA
    pm4_set_context_reg(emit, kCtxSpiPsInControl1, 0u);
    pm4_set_context_reg(emit, kCtxSpiInputZ, 0u);

    // VS program (constant pass-through VS)
    const uint64_t vs_mc = d->vram_mc_base + d->shader_vram_off + kShVsPass;
    pm4_set_context_reg(emit, kCtxSqPgmStartVs, static_cast<uint32_t>(vs_mc >> 8));
    pm4_set_context_reg(emit, kCtxSqPgmResourcesVs, (8u << 0) | (2u << 8)); // 8 GPRs, 2 stack entries
    pm4_set_context_reg(emit, kCtxSqPgmExportsPs, (1u << 1));               // 1 color export

    d->pipeline_inited = true;
}

void r600_emit_cb_surface(R600Dev* d, uint32_t dst_vram_off, uint32_t pitch_px, uint32_t height_px) {
    auto emit = [d](uint32_t dw) { r600_ring_emit(d, dw); };
    const uint64_t cb_mc = d->vram_mc_base + dst_vram_off;
    const uint32_t pitch_tile = ((pitch_px + 7u) >> 3);
    const uint32_t slice_tile = (pitch_tile * ((height_px + 7u) >> 3));
    const uint32_t cb_size = ((pitch_tile > 0u ? pitch_tile - 1u : 0u) & 0x3FFu) |
                             (((slice_tile > 0u ? slice_tile - 1u : 0u) & 0xFFFFFu) << 10);
    // CB_COLOR0_INFO: FORMAT=COLOR_8_8_8_8(26), ARRAY_MODE=LINEAR_GENERAL(0), COMP_SWAP=ALT(1 for BGRA), SOURCE_FORMAT=1
    const uint32_t cb_info = (kFmt8_8_8_8 << 2) | (1u << 12) | (1u << 27);

    pm4_set_context_reg(emit, kCtxCbColor0Base, static_cast<uint32_t>(cb_mc >> 8));
    pm4_set_context_reg(emit, kCtxCbColor0Size, cb_size);
    pm4_set_context_reg(emit, kCtxCbColor0View, 0u);
    pm4_set_context_reg(emit, kCtxCbColor0Info, cb_info);
    pm4_set_context_reg(emit, kCtxCbColor0Tile, 0u);
    pm4_set_context_reg(emit, kCtxCbColor0Frag, 0u);
    pm4_set_context_reg(emit, kCtxCbColor0Mask, 0u);
}

void r600_emit_tex_unit(R600Dev* d, uint32_t unit, uint32_t tex_vram_off,
                        uint32_t tex_w, uint32_t tex_h, bool linear,
                        bool clamp_u, bool clamp_v, bool mirror_u, bool mirror_v, bool mipmap) {
    auto emit = [d](uint32_t dw) { r600_ring_emit(d, dw); };
    const uint8_t fmt = d->tex_fmt[unit & 1u];
    const uint32_t r600_fmt = r600_map_tex_fmt(fmt);
    const uint32_t pitch_tile = ((tex_w + 7u) >> 3);
    const uint64_t tex_mc = d->vram_mc_base + tex_vram_off;
    const uint32_t max_mip = (mipmap && d->tex_mips[unit & 1u] > 1u)
                                 ? static_cast<uint32_t>(d->tex_mips[unit & 1u] - 1u) : 0u;
    const uint64_t mip_mc = (max_mip > 0u && d->tex_mip_off[unit & 1u][0] != 0u)
                                ? (d->vram_mc_base + d->tex_mip_off[unit & 1u][0]) : tex_mc;

    // SQ_TEX_RESOURCE_WORD0..6
    uint32_t res[7]{};
    res[0] = (2u << 0) | // DIM = 2D
             (((pitch_tile > 0u ? pitch_tile - 1u : 0u) & 0x7FFu) << 8) |
             (((tex_w - 1u) & 0x1FFFu) << 19);
    res[1] = ((tex_h - 1u) & 0x1FFFu) | ((r600_fmt & 0x3Fu) << 26);
    res[2] = static_cast<uint32_t>(tex_mc >> 8);
    res[3] = static_cast<uint32_t>(mip_mc >> 8);
    // BGRA swizzle: X=2(B), Y=1(G), Z=0(R), W=3(A) for 8_8_8_8, else RGBA (0,1,2,3)
    const uint32_t sw = (fmt == 0u)
                            ? ((2u << 16) | (1u << 19) | (0u << 22) | (3u << 25))
                            : ((0u << 16) | (1u << 19) | (2u << 22) | (3u << 25));
    res[4] = sw | (max_mip << 28); // LAST_LEVEL
    res[5] = 0u;
    res[6] = (2u << 30); // TYPE = SQ_TEX_VTX_VALID_TEXTURE

    // PS texture resources start at offset 0 (7 dwords per resource)
    pm4_set_resource(emit, unit * 7u, res);

    // SQ_TEX_SAMPLER_WORD0..2
    auto clamp_mode = [](bool clamp, bool mirror) -> uint32_t {
        if (clamp) return 2u;  // SQ_TEX_CLAMP_LAST_TEXEL
        if (mirror) return 1u; // SQ_TEX_MIRROR
        return 0u;             // SQ_TEX_WRAP
    };
    const uint32_t filt = linear ? 1u : 0u; // POINT=0, LINEAR=1
    const uint32_t mip_filt = mipmap ? (linear ? 2u : 1u) : 0u;
    uint32_t samp[3]{};
    samp[0] = (clamp_mode(clamp_u, mirror_u) << 0) |
              (clamp_mode(clamp_v, mirror_v) << 3) |
              (0u << 6) |
              (filt << 9) | (filt << 12) | (mip_filt << 16);
    samp[1] = (max_mip << 12); // MAX_LOD
    samp[2] = 0u;
    pm4_set_sampler(emit, unit * 3u, samp);
}

void r600_emit_vb_resource(R600Dev* d, uint64_t vb_mc, uint32_t vb_bytes, uint32_t stride) {
    auto emit = [d](uint32_t dw) { r600_ring_emit(d, dw); };
    uint32_t vtx[7]{};
    vtx[0] = static_cast<uint32_t>(vb_mc & 0xFFFFFFFFu);
    vtx[1] = (vb_bytes > 0u) ? (vb_bytes - 1u) : 0u;
    vtx[2] = static_cast<uint32_t>((vb_mc >> 32) & 0xFFu) | ((stride & 0x7FFu) << 8);
    vtx[3] = 0u;
    vtx[4] = 0u;
    vtx[5] = 0u;
    vtx[6] = (3u << 30); // TYPE = SQ_TEX_VTX_VALID_BUFFER
    // VS fetch resource 0 is at slot 160 (160 * 7 dwords)
    pm4_set_resource(emit, 160u * 7u, vtx);
}

void r600_emit_3d_state(R600Dev* d, uint32_t dst_vram_off, uint32_t pitch_px,
                        uint32_t z_vram_off, bool z_write,
                        uint32_t tex_count,
                        uint32_t tex0_off, uint32_t tex0_w, uint32_t tex0_h,
                        uint32_t tex1_off, uint32_t tex1_w, uint32_t tex1_h,
                        uint32_t tex1_flags, uint64_t vb_mc, uint32_t vb_bytes, uint32_t stride) {
    r600_emit_static_init(d);
    auto emit = [d](uint32_t dw) { r600_ring_emit(d, dw); };

    const uint32_t st = d->state_flags;
    const uint32_t fb_h = (d->base.height > 0u) ? d->base.height : 768u;

    // Select PS: custom TGSI shader if bound, else dynamically compiled 3D PS
    uint32_t ps_pool_off = kShPsDyn3d;
    if (d->bound_fs_id != 0u) {
        for (size_t i = 0; i < kMaxR600Shaders; ++i) {
            if (d->shader_valid[i] && d->shader_ids[i] == d->bound_fs_id) {
                ps_pool_off = kShPsTgsiBase + static_cast<uint32_t>(i) * kShPsTgsiStride;
                break;
            }
        }
    }
    if (ps_pool_off == kShPsDyn3d) {
        r600_compile_dyn_ps(d, tex_count, tex1_flags);
    }

    // Color buffer
    if (d->state_dirty || d->last_dst_off != dst_vram_off || d->last_pitch != pitch_px) {
        r600_emit_cb_surface(d, dst_vram_off, pitch_px, fb_h);
        d->last_dst_off = dst_vram_off;
        d->last_pitch = pitch_px;
    }

    // Depth / Stencil buffer
    const bool has_z = (z_vram_off != 0xFFFFFFFFu && z_vram_off < d->base.vram_bytes);
    if (d->state_dirty || d->last_z_off != z_vram_off) {
        if (has_z) {
            const uint64_t db_mc = d->vram_mc_base + z_vram_off;
            const uint32_t pitch_tile = ((pitch_px + 7u) >> 3);
            const uint32_t slice_tile = pitch_tile * ((fb_h + 7u) >> 3);
            const uint32_t db_size = ((pitch_tile > 0u ? pitch_tile - 1u : 0u) & 0x3FFu) |
                                     (((slice_tile > 0u ? slice_tile - 1u : 0u) & 0xFFFFFu) << 10);
            const uint32_t db_fmt = d->z24s8 ? kDepthFmt8_24 : kDepthFmt16;
            pm4_set_context_reg(emit, kCtxDbDepthBase, static_cast<uint32_t>(db_mc >> 8));
            pm4_set_context_reg(emit, kCtxDbDepthSize, db_size);
            pm4_set_context_reg(emit, kCtxDbDepthView, 0u);
            pm4_set_context_reg(emit, kCtxDbDepthInfo, db_fmt & 0x7u);
        }
        d->last_z_off = z_vram_off;
    }

    // Pipeline state: blend, depth, stencil, alpha test, scissor
    if (d->state_dirty) {
        pm4_set_context_reg(emit, kCtxCbTargetMask, 0xFu);
        pm4_set_context_reg(emit, kCtxCbShaderMask, 0xFu);

        // Blend control
        const bool blend_en = (st & abi::k3dStateBlend) != 0u;
        uint32_t src_b = kR600BlendSrcAlpha, dst_b = kR600BlendOneMinusSrcA;
        if (st & abi::k3dStateBlendAdd)         { src_b = kR600BlendOne; dst_b = kR600BlendOne; }
        else if (st & abi::k3dStateBlendMul2x)  { src_b = kR600BlendDstColor; dst_b = kR600BlendSrcColor; }
        else if (st & abi::k3dStateBlendMul)    { src_b = kR600BlendDstColor; dst_b = kR600BlendZero; }
        else if (st & abi::k3dStateBlendSrcCol) { src_b = kR600BlendOneMinusDstCol; dst_b = kR600BlendOneMinusSrcCol; }
        else if (st & abi::k3dStateBlendDstA)   { src_b = kR600BlendDstAlpha; dst_b = kR600BlendOneMinusDstA; }

        const uint32_t blend_reg = (src_b << 0) | (0u << 5) | (dst_b << 8) |
                                   (src_b << 16) | (0u << 21) | (dst_b << 24);
        pm4_set_context_reg(emit, kCtxCbBlend0Control, blend_reg);
        // CB_COLOR_CONTROL: ROP3=0xCC (copy), TARGET_BLEND_ENABLE=bit 8 if blend_en
        pm4_set_context_reg(emit, kCtxCbColorControl, (0xCCu << 16) | (blend_en ? (1u << 8) : 0u));

        // Depth & Stencil control
        const bool z_en = has_z && ((st & abi::k3dStateDepthTest) != 0u);
        const bool z_wr = has_z && (z_write || ((st & abi::k3dStateDepthWrite) != 0u));
        uint32_t z_func = kR600CmpLess;
        if (st & abi::k3dStateDepthAlways)    z_func = kR600CmpAlways;
        else if (st & abi::k3dStateDepthLeq)  z_func = kR600CmpLEqual;
        else if (st & abi::k3dStateDepthGeq)  z_func = kR600CmpGEqual;
        else if (st & abi::k3dStateDepthGt)   z_func = kR600CmpGreater;
        else if (st & abi::k3dStateDepthEq)   z_func = kR600CmpEqual;
        else if (st & abi::k3dStateDepthNeq)  z_func = kR600CmpNotEqual;

        const bool st_en = has_z && d->z24s8 && ((st & abi::k3dStateStencilTest) != 0u);
        const uint32_t db_cntl = (st_en ? (1u << 0) : 0u) |
                                 (z_en ? (1u << 1) : 0u) |
                                 (z_wr ? (1u << 2) : 0u) |
                                 ((z_func & 7u) << 4) |
                                 ((r600_map_cmp(d->stencil_func) & 7u) << 8) |
                                 ((r600_map_stencil_op(d->stencil_sfail) & 7u) << 11) |
                                 ((r600_map_stencil_op(d->stencil_zpass) & 7u) << 14) |
                                 ((r600_map_stencil_op(d->stencil_zfail) & 7u) << 17);
        pm4_set_context_reg(emit, kCtxDbDepthControl, db_cntl);
        const uint32_t srm = static_cast<uint32_t>(d->stencil_ref) |
                             (static_cast<uint32_t>(d->stencil_mask) << 8) |
                             (static_cast<uint32_t>(d->stencil_writemask) << 16);
        pm4_set_context_reg(emit, kCtxDbStencilRefMask, srm);
        pm4_set_context_reg(emit, kCtxDbStencilRefMaskBf, srm);

        // Alpha test
        const bool at_en = (st & abi::k3dStateAlphaTest) != 0u;
        pm4_set_context_reg(emit, kCtxSxAlphaTestControl,
                            (r600_map_cmp(d->alpha_func) & 7u) | (at_en ? (1u << 3) : 0u));
        pm4_set_context_reg(emit, kCtxSxAlphaRef, f2u(static_cast<float>(d->alpha_ref) / 255.0f));

        // Scissor
        uint32_t sx0 = 0u, sy0 = 0u, sx1 = pitch_px, sy1 = fb_h;
        if ((st & abi::k3dStateScissor) != 0u && d->sc_w > 0u && d->sc_h > 0u) {
            sx0 = d->sc_x; sy0 = d->sc_y;
            sx1 = d->sc_x + d->sc_w; sy1 = d->sc_y + d->sc_h;
        }
        const uint32_t tl = (sx0 & 0x3FFFu) | ((sy0 & 0x3FFFu) << 16) | (1u << 31);
        const uint32_t br = (sx1 & 0x3FFFu) | ((sy1 & 0x3FFFu) << 16);
        pm4_set_context_reg(emit, kCtxPaScScreenScissorTl, tl & ~(1u << 31));
        pm4_set_context_reg(emit, kCtxPaScScreenScissorBr, br);
        pm4_set_context_reg(emit, kCtxPaScWindowScissorTl, tl);
        pm4_set_context_reg(emit, kCtxPaScWindowScissorBr, br);
        pm4_set_context_reg(emit, kCtxPaScGenericScissorTl, tl);
        pm4_set_context_reg(emit, kCtxPaScGenericScissorBr, br);
        pm4_set_context_reg(emit, kCtxPaScVportScissor0Tl, tl);
        pm4_set_context_reg(emit, kCtxPaScVportScissor0Br, br);
    }

    // Fog ALU constant C0
    if (d->fog_enabled && (d->state_dirty || d->last_fog_rgb != d->fog_rgb)) {
        const uint32_t fog_c[4] = {
            f2u(static_cast<float>((d->fog_rgb >> 16) & 0xFFu) / 255.0f),
            f2u(static_cast<float>((d->fog_rgb >> 8)  & 0xFFu) / 255.0f),
            f2u(static_cast<float>((d->fog_rgb >> 0)  & 0xFFu) / 255.0f),
            f2u(1.0f),
        };
        pm4_set_alu_const(emit, kAluConstPs0, fog_c, 4u);
        d->last_fog_rgb = d->fog_rgb;
    }

    // Shaders (FS + PS)
    if (d->state_dirty || d->last_tex_count != tex_count) {
        const uint32_t fs_off = (tex_count >= 2u) ? kShFsTex2 :
                                (tex_count == 1u) ? kShFsTex1 : kShFsGouraud;
        const uint64_t fs_mc = d->vram_mc_base + d->shader_vram_off + fs_off;
        pm4_set_context_reg(emit, kCtxSqPgmStartFs, static_cast<uint32_t>(fs_mc >> 8));
        d->last_tex_count = tex_count;
    }
    const uint64_t ps_mc = d->vram_mc_base + d->shader_vram_off + ps_pool_off;
    pm4_set_context_reg(emit, kCtxSqPgmStartPs, static_cast<uint32_t>(ps_mc >> 8));
    pm4_set_context_reg(emit, kCtxSqPgmResourcesPs, (12u << 0) | (2u << 8));

    // Texture units
    if (tex_count >= 1u && (d->state_dirty || d->last_tex0_off != tex0_off)) {
        r600_emit_tex_unit(d, 0u, tex0_off, tex0_w, tex0_h,
                           (st & abi::k3dStateTexFilterLin) != 0u,
                           (st & abi::k3dStateTexClampU) != 0u,
                           (st & abi::k3dStateTexClampV) != 0u,
                           (st & abi::k3dStateTexMirrorU) != 0u,
                           (st & abi::k3dStateTexMirrorV) != 0u,
                           (st & abi::k3dStateTexMipmap) != 0u);
        d->last_tex0_off = tex0_off;
    }
    if (tex_count >= 2u && (d->state_dirty || d->last_tex1_off != tex1_off)) {
        r600_emit_tex_unit(d, 1u, tex1_off, tex1_w, tex1_h,
                           (tex1_flags & abi::kDualTex1FilterLin) != 0u,
                           (tex1_flags & abi::kDualTex1ClampU) != 0u,
                           (tex1_flags & abi::kDualTex1ClampV) != 0u,
                           false, false,
                           (tex1_flags & abi::kDualTex1Mipmap) != 0u);
        d->last_tex1_off = tex1_off;
    }

    // Vertex buffer fetch resource
    r600_emit_vb_resource(d, vb_mc, vb_bytes, stride);
    d->state_dirty = false;
}

void r600_emit_draw(R600Dev* d, uint32_t prim_type, uint32_t num_verts) {
    auto emit = [d](uint32_t dw) { r600_ring_emit(d, dw); };
    pm4_set_config_reg(emit, kCfgVgtPrimitiveType, prim_type);
    emit(pm4_type3(kPm4NumInstances, 1u));
    emit(1u);
    emit(pm4_type3(kPm4DrawIndexAuto, 2u));
    emit(num_verts);
    emit(2u); // DI_SRC_SEL_AUTO_INDEX
}

// --- 2D Acceleration via R600 3D-Blitter Quads ---
bool r600_hw_fill_rect(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                       uint32_t x, uint32_t y, uint32_t w, uint32_t h, uint32_t rgb) {
    auto* d = reinterpret_cast<R600Dev*>(self);
    if (!d->ring_ready || w == 0u || h == 0u || pitch_px == 0u) return false;
    if (dst_vram_off >= d->base.vram_bytes) return false;

    // 3 vertices for VGT_PRIM_RECT_LIST (x0,y0), (x1,y0), (x0,y1), 24 bytes each
    volatile uint32_t* vb = nullptr;
    const uint64_t vb_mc = r600_alloc_vb(d, 3u * 24u, &vb);
    const float fx0 = static_cast<float>(x), fy0 = static_cast<float>(y);
    const float fx1 = static_cast<float>(x + w), fy1 = static_cast<float>(y + h);
    const float px[3] = {fx0, fx1, fx0};
    const float py[3] = {fy0, fy0, fy1};
    for (uint32_t i = 0; i < 3u; ++i) {
        vb[i * 6u + 0u] = abi::cpu_to_le32(f2u(px[i]));
        vb[i * 6u + 1u] = abi::cpu_to_le32(f2u(py[i]));
        vb[i * 6u + 2u] = abi::cpu_to_le32(f2u(0.0f));
        vb[i * 6u + 3u] = abi::cpu_to_le32(f2u(1.0f));
        vb[i * 6u + 4u] = abi::cpu_to_le32(rgb | 0xFF000000u);
        vb[i * 6u + 5u] = 0u;
    }

    if (!r600_ring_wait_space(d, 256u)) return false;
    r600_emit_static_init(d);
    auto emit = [d](uint32_t dw) { r600_ring_emit(d, dw); };

    const uint32_t fb_h = (y + h > d->base.height) ? (y + h) : d->base.height;
    r600_emit_cb_surface(d, dst_vram_off, pitch_px, fb_h);
    pm4_set_context_reg(emit, kCtxCbTargetMask, 0xFu);
    pm4_set_context_reg(emit, kCtxCbShaderMask, 0xFu);
    pm4_set_context_reg(emit, kCtxCbColorControl, 0xCCu << 16);
    pm4_set_context_reg(emit, kCtxDbDepthControl, 0u);
    pm4_set_context_reg(emit, kCtxSxAlphaTestControl, 0u);

    const uint32_t tl = (1u << 31);
    const uint32_t br = (pitch_px & 0x3FFFu) | ((fb_h & 0x3FFFu) << 16);
    pm4_set_context_reg(emit, kCtxPaScWindowScissorTl, tl);
    pm4_set_context_reg(emit, kCtxPaScWindowScissorBr, br);
    pm4_set_context_reg(emit, kCtxPaScGenericScissorTl, tl);
    pm4_set_context_reg(emit, kCtxPaScGenericScissorBr, br);
    pm4_set_context_reg(emit, kCtxPaScVportScissor0Tl, tl);
    pm4_set_context_reg(emit, kCtxPaScVportScissor0Br, br);

    const uint32_t col_c[4] = {
        f2u(static_cast<float>((rgb >> 16) & 0xFFu) / 255.0f),
        f2u(static_cast<float>((rgb >> 8)  & 0xFFu) / 255.0f),
        f2u(static_cast<float>((rgb >> 0)  & 0xFFu) / 255.0f),
        f2u(1.0f),
    };
    pm4_set_alu_const(emit, kAluConstPs0, col_c, 4u);

    const uint64_t fs_mc = d->vram_mc_base + d->shader_vram_off + kShFsGouraud;
    const uint64_t ps_mc = d->vram_mc_base + d->shader_vram_off + kShPsSolid;
    pm4_set_context_reg(emit, kCtxSqPgmStartFs, static_cast<uint32_t>(fs_mc >> 8));
    pm4_set_context_reg(emit, kCtxSqPgmStartPs, static_cast<uint32_t>(ps_mc >> 8));
    pm4_set_context_reg(emit, kCtxSqPgmResourcesPs, (4u << 0) | (1u << 8));
    r600_emit_vb_resource(d, vb_mc, 3u * 24u, 24u);

    r600_emit_draw(d, kVgtPrimRectList, 3u);
    pm4_surface_sync(emit, kCoherCbActionEna | kCoherCb0DestBaseEna,
                     static_cast<uint32_t>((static_cast<uint64_t>(pitch_px) * fb_h * 4u + 255u) >> 8),
                     static_cast<uint32_t>((d->vram_mc_base + dst_vram_off) >> 8));
    r600_ring_commit(d);
    r600_invalidate_cache(d);
    return true;
}

void r600_hw_set_alpha_func(FbDev* self, uint32_t func, uint8_t ref8) {
    auto* d = reinterpret_cast<R600Dev*>(self);
    d->alpha_func = func;
    d->alpha_ref = ref8;
    d->state_dirty = true;
}

void r600_hw_set_fog(FbDev* self, bool enabled, uint32_t rgb) {
    auto* d = reinterpret_cast<R600Dev*>(self);
    d->fog_enabled = enabled;
    d->fog_rgb = rgb;
    d->state_dirty = true;
}

void r600_hw_set_stencil(FbDev* self, uint32_t func, uint8_t ref, uint8_t mask, uint8_t writemask,
                         uint32_t sfail, uint32_t zfail, uint32_t zpass) {
    auto* d = reinterpret_cast<R600Dev*>(self);
    d->stencil_func = func;
    d->stencil_ref = ref;
    d->stencil_mask = mask;
    d->stencil_writemask = writemask;
    d->stencil_sfail = sfail;
    d->stencil_zfail = zfail;
    d->stencil_zpass = zpass;
    d->state_dirty = true;
}

void r600_hw_set_z_format(FbDev* self, bool z24s8) {
    auto* d = reinterpret_cast<R600Dev*>(self);
    d->z24s8 = z24s8;
    d->state_dirty = true;
}

void r600_hw_set_tex_meta(FbDev* self, uint32_t unit, uint8_t fmt,
                          uint8_t mip_levels, const uint32_t* mip_off) {
    auto* d = reinterpret_cast<R600Dev*>(self);
    if (unit >= 2u) return;
    d->tex_fmt[unit] = fmt;
    d->tex_mips[unit] = !mip_off || !mip_levels ? 1u : mip_levels < 5u ? mip_levels : 5u;
    for (uint32_t i = 0; i < 4u; ++i) d->tex_mip_off[unit][i] = i + 1u < d->tex_mips[unit] ? mip_off[i] : 0u;
    d->state_dirty = true;
}

// --- 3D Triangle Drawing Hooks ---
bool r600_hw_draw_gouraud_tri(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                              uint32_t z_vram_off, bool z_write,
                              int32_t x0, int32_t y0, int32_t z0, uint32_t rgb0,
                              int32_t x1, int32_t y1, int32_t z1, uint32_t rgb1,
                              int32_t x2, int32_t y2, int32_t z2, uint32_t rgb2) {
    auto* d = reinterpret_cast<R600Dev*>(self);
    if (!d->ring_ready || pitch_px == 0u || dst_vram_off >= d->base.vram_bytes) return false;
    if (z_vram_off != 0xFFFFFFFFu && z_vram_off >= d->base.vram_bytes) return false;

    volatile uint32_t* vb = nullptr;
    const uint64_t vb_mc = r600_alloc_vb(d, 3u * 24u, &vb);
    const int32_t xs[3] = {x0, x1, x2}, ys[3] = {y0, y1, y2}, zs[3] = {z0, z1, z2};
    const uint32_t cs[3] = {rgb0, rgb1, rgb2};
    for (uint32_t i = 0; i < 3u; ++i) {
        vb[i * 6u + 0u] = abi::cpu_to_le32(f2u(static_cast<float>(xs[i])));
        vb[i * 6u + 1u] = abi::cpu_to_le32(f2u(static_cast<float>(ys[i])));
        vb[i * 6u + 2u] = abi::cpu_to_le32(f2u(static_cast<float>(zs[i]) / 65535.0f));
        vb[i * 6u + 3u] = abi::cpu_to_le32(f2u(1.0f));
        vb[i * 6u + 4u] = abi::cpu_to_le32(cs[i]);
        vb[i * 6u + 5u] = 0u;
    }

    if (!r600_ring_wait_space(d, 384u)) return false;
    r600_emit_3d_state(d, dst_vram_off, pitch_px, z_vram_off, z_write,
                       0u, 0u, 0u, 0u, 0u, 0u, 0u, 0u, vb_mc, 3u * 24u, 24u);
    r600_emit_draw(d, kVgtPrimTriList, 3u);
    r600_ring_commit(d);
    return true;
}

bool r600_hw_draw_tex_tri(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                          uint32_t z_vram_off, bool z_write,
                          uint32_t tex_vram_off, uint32_t tex_w, uint32_t tex_h,
                          int32_t x0, int32_t y0, int32_t z0, uint32_t rgb0, int32_t u0, int32_t v0, int32_t q0,
                          int32_t x1, int32_t y1, int32_t z1, uint32_t rgb1, int32_t u1, int32_t v1, int32_t q1,
                          int32_t x2, int32_t y2, int32_t z2, uint32_t rgb2, int32_t u2, int32_t v2, int32_t q2) {
    auto* d = reinterpret_cast<R600Dev*>(self);
    if (!d->ring_ready || pitch_px == 0u || tex_w == 0u || tex_h == 0u) return false;
    if (dst_vram_off >= d->base.vram_bytes || tex_vram_off >= d->base.vram_bytes) return false;
    if (z_vram_off != 0xFFFFFFFFu && z_vram_off >= d->base.vram_bytes) return false;

    volatile uint32_t* vb = nullptr;
    const uint64_t vb_mc = r600_alloc_vb(d, 3u * 32u, &vb);
    const int32_t xs[3] = {x0, x1, x2}, ys[3] = {y0, y1, y2}, zs[3] = {z0, z1, z2};
    const int32_t us[3] = {u0, u1, u2}, vs[3] = {v0, v1, v2}, qs[3] = {q0, q1, q2};
    const uint32_t cs[3] = {rgb0, rgb1, rgb2};
    const float inv_uv = 1.0f / 65536.0f;
    for (uint32_t i = 0; i < 3u; ++i) {
        const float rhw = (qs[i] != 0) ? (static_cast<float>(qs[i]) * inv_uv) : 1.0f;
        vb[i * 8u + 0u] = abi::cpu_to_le32(f2u(static_cast<float>(xs[i])));
        vb[i * 8u + 1u] = abi::cpu_to_le32(f2u(static_cast<float>(ys[i])));
        vb[i * 8u + 2u] = abi::cpu_to_le32(f2u(static_cast<float>(zs[i]) / 65535.0f));
        vb[i * 8u + 3u] = abi::cpu_to_le32(f2u(rhw));
        vb[i * 8u + 4u] = abi::cpu_to_le32(cs[i]);
        vb[i * 8u + 5u] = 0u;
        vb[i * 8u + 6u] = abi::cpu_to_le32(f2u(static_cast<float>(us[i]) * inv_uv));
        vb[i * 8u + 7u] = abi::cpu_to_le32(f2u(static_cast<float>(vs[i]) * inv_uv));
    }

    if (!r600_ring_wait_space(d, 384u)) return false;
    r600_emit_3d_state(d, dst_vram_off, pitch_px, z_vram_off, z_write,
                       1u, tex_vram_off, tex_w, tex_h, 0u, 0u, 0u, 0u, vb_mc, 3u * 32u, 32u);
    r600_emit_draw(d, kVgtPrimTriList, 3u);
    r600_ring_commit(d);
    return true;
}

bool r600_hw_draw_tex_tris(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                           uint32_t z_vram_off, bool z_write,
                           uint32_t tex_vram_off, uint32_t tex_w, uint32_t tex_h,
                           const abi::GpuTexVertex3dZ* verts, uint32_t tri_count) {
    auto* d = reinterpret_cast<R600Dev*>(self);
    if (!d->ring_ready || !verts || tri_count == 0u || pitch_px == 0u || tex_w == 0u || tex_h == 0u) return false;
    if (dst_vram_off >= d->base.vram_bytes || tex_vram_off >= d->base.vram_bytes) return false;
    if (z_vram_off != 0xFFFFFFFFu && z_vram_off >= d->base.vram_bytes) return false;

    const float inv_uv = 1.0f / 65536.0f;
    const uint32_t max_batch = 512u;
    uint32_t done = 0u;
    while (done < tri_count) {
        const uint32_t batch = (tri_count - done > max_batch) ? max_batch : (tri_count - done);
        const uint32_t vcount = batch * 3u;
        volatile uint32_t* vb = nullptr;
        const uint64_t vb_mc = r600_alloc_vb(d, vcount * 32u, &vb);
        for (uint32_t i = 0; i < vcount; ++i) {
            const auto& v = verts[done * 3u + i];
            vb[i * 8u + 0u] = abi::cpu_to_le32(f2u(static_cast<float>(v.x)));
            vb[i * 8u + 1u] = abi::cpu_to_le32(f2u(static_cast<float>(v.y)));
            vb[i * 8u + 2u] = abi::cpu_to_le32(f2u(static_cast<float>(v.z) / 65535.0f));
            vb[i * 8u + 3u] = abi::cpu_to_le32(f2u((v.q != 0) ? (static_cast<float>(v.q) * inv_uv) : 1.0f));
            vb[i * 8u + 4u] = abi::cpu_to_le32(v.rgb);
            vb[i * 8u + 5u] = 0u;
            vb[i * 8u + 6u] = abi::cpu_to_le32(f2u(static_cast<float>(v.u) * inv_uv));
            vb[i * 8u + 7u] = abi::cpu_to_le32(f2u(static_cast<float>(v.v) * inv_uv));
        }
        if (!r600_ring_wait_space(d, 384u)) return false;
        r600_emit_3d_state(d, dst_vram_off, pitch_px, z_vram_off, z_write,
                           1u, tex_vram_off, tex_w, tex_h, 0u, 0u, 0u, 0u, vb_mc, vcount * 32u, 32u);
        r600_emit_draw(d, kVgtPrimTriList, vcount);
        r600_ring_commit(d);
        done += batch;
    }
    return true;
}

bool r600_hw_draw_dual_tex_tris(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                                uint32_t z_vram_off, bool z_write,
                                uint32_t tex0_vram_off, uint32_t tex0_w, uint32_t tex0_h,
                                uint32_t tex1_vram_off, uint32_t tex1_w, uint32_t tex1_h,
                                uint32_t tex1_flags,
                                const abi::GpuDualTexVertex3dZ* verts, uint32_t tri_count) {
    auto* d = reinterpret_cast<R600Dev*>(self);
    if (!d->ring_ready || !verts || tri_count == 0u || pitch_px == 0u) return false;
    if (tex0_w == 0u || tex0_h == 0u || tex1_w == 0u || tex1_h == 0u) return false;
    if (dst_vram_off >= d->base.vram_bytes || tex0_vram_off >= d->base.vram_bytes ||
        tex1_vram_off >= d->base.vram_bytes) return false;
    if (z_vram_off != 0xFFFFFFFFu && z_vram_off >= d->base.vram_bytes) return false;

    const float inv_uv = 1.0f / 65536.0f;
    const uint32_t max_batch = 384u;
    uint32_t done = 0u;
    while (done < tri_count) {
        const uint32_t batch = (tri_count - done > max_batch) ? max_batch : (tri_count - done);
        const uint32_t vcount = batch * 3u;
        volatile uint32_t* vb = nullptr;
        const uint64_t vb_mc = r600_alloc_vb(d, vcount * 40u, &vb);
        for (uint32_t i = 0; i < vcount; ++i) {
            const auto& v = verts[done * 3u + i];
            vb[i * 10u + 0u] = abi::cpu_to_le32(f2u(static_cast<float>(v.x)));
            vb[i * 10u + 1u] = abi::cpu_to_le32(f2u(static_cast<float>(v.y)));
            vb[i * 10u + 2u] = abi::cpu_to_le32(f2u(static_cast<float>(v.z) / 65535.0f));
            vb[i * 10u + 3u] = abi::cpu_to_le32(f2u((v.q != 0) ? (static_cast<float>(v.q) * inv_uv) : 1.0f));
            vb[i * 10u + 4u] = abi::cpu_to_le32(v.rgb);
            vb[i * 10u + 5u] = 0u;
            vb[i * 10u + 6u] = abi::cpu_to_le32(f2u(static_cast<float>(v.u0) * inv_uv));
            vb[i * 10u + 7u] = abi::cpu_to_le32(f2u(static_cast<float>(v.v0) * inv_uv));
            vb[i * 10u + 8u] = abi::cpu_to_le32(f2u(static_cast<float>(v.u1) * inv_uv));
            vb[i * 10u + 9u] = abi::cpu_to_le32(f2u(static_cast<float>(v.v1) * inv_uv));
        }
        if (!r600_ring_wait_space(d, 384u)) return false;
        r600_emit_3d_state(d, dst_vram_off, pitch_px, z_vram_off, z_write,
                           2u, tex0_vram_off, tex0_w, tex0_h,
                           tex1_vram_off, tex1_w, tex1_h, tex1_flags, vb_mc, vcount * 40u, 40u);
        r600_emit_draw(d, kVgtPrimTriList, vcount);
        r600_ring_commit(d);
        done += batch;
    }
    return true;
}

bool r600_hw_draw_tex_tris_f(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                             uint32_t z_vram_off, bool z_write,
                             uint32_t tex_vram_off, uint32_t tex_w, uint32_t tex_h,
                             const abi::GpuWarpVtx1F* verts, uint32_t tri_count) {
    auto* d = reinterpret_cast<R600Dev*>(self);
    if (!d->ring_ready || !verts || tri_count == 0u || pitch_px == 0u || tex_w == 0u || tex_h == 0u) return false;
    if (dst_vram_off >= d->base.vram_bytes || tex_vram_off >= d->base.vram_bytes) return false;
    if (z_vram_off != 0xFFFFFFFFu && z_vram_off >= d->base.vram_bytes) return false;

    const uint32_t max_batch = 512u;
    uint32_t done = 0u;
    while (done < tri_count) {
        const uint32_t batch = (tri_count - done > max_batch) ? max_batch : (tri_count - done);
        const uint32_t vcount = batch * 3u;
        const uint32_t total_dw = vcount * 8u;
        volatile uint32_t* vb = nullptr;
        const uint64_t vb_mc = r600_alloc_vb(d, total_dw * 4u, &vb);
        const auto* src = reinterpret_cast<const uint32_t*>(verts + done * 3u);
        for (uint32_t i = 0; i < total_dw; ++i) vb[i] = abi::cpu_to_le32(src[i]);

        if (!r600_ring_wait_space(d, 384u)) return false;
        r600_emit_3d_state(d, dst_vram_off, pitch_px, z_vram_off, z_write,
                           1u, tex_vram_off, tex_w, tex_h, 0u, 0u, 0u, 0u, vb_mc, total_dw * 4u, 32u);
        r600_emit_draw(d, kVgtPrimTriList, vcount);
        r600_ring_commit(d);
        done += batch;
    }
    return true;
}

bool r600_hw_draw_dual_tex_tris_f(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                                  uint32_t z_vram_off, bool z_write,
                                  uint32_t tex0_vram_off, uint32_t tex0_w, uint32_t tex0_h,
                                  uint32_t tex1_vram_off, uint32_t tex1_w, uint32_t tex1_h,
                                  uint32_t tex1_flags,
                                  const abi::GpuWarpVtx2F* verts, uint32_t tri_count) {
    auto* d = reinterpret_cast<R600Dev*>(self);
    if (!d->ring_ready || !verts || tri_count == 0u || pitch_px == 0u) return false;
    if (tex0_w == 0u || tex0_h == 0u || tex1_w == 0u || tex1_h == 0u) return false;
    if (dst_vram_off >= d->base.vram_bytes || tex0_vram_off >= d->base.vram_bytes ||
        tex1_vram_off >= d->base.vram_bytes) return false;
    if (z_vram_off != 0xFFFFFFFFu && z_vram_off >= d->base.vram_bytes) return false;

    const uint32_t max_batch = 384u;
    uint32_t done = 0u;
    while (done < tri_count) {
        const uint32_t batch = (tri_count - done > max_batch) ? max_batch : (tri_count - done);
        const uint32_t vcount = batch * 3u;
        const uint32_t total_dw = vcount * 10u;
        volatile uint32_t* vb = nullptr;
        const uint64_t vb_mc = r600_alloc_vb(d, total_dw * 4u, &vb);
        const auto* src = reinterpret_cast<const uint32_t*>(verts + done * 3u);
        for (uint32_t i = 0; i < total_dw; ++i) vb[i] = abi::cpu_to_le32(src[i]);

        if (!r600_ring_wait_space(d, 384u)) return false;
        r600_emit_3d_state(d, dst_vram_off, pitch_px, z_vram_off, z_write,
                           2u, tex0_vram_off, tex0_w, tex0_h,
                           tex1_vram_off, tex1_w, tex1_h, tex1_flags, vb_mc, total_dw * 4u, 40u);
        r600_emit_draw(d, kVgtPrimTriList, vcount);
        r600_ring_commit(d);
        done += batch;
    }
    return true;
}

bool r600_hw_upload_tex(FbDev* self, uint32_t tex_vram_off, uint32_t tex_w, uint32_t tex_h,
                        uint32_t x, uint32_t y, uint32_t w, uint32_t h,
                        const uint32_t* pixels) {
    auto* d = reinterpret_cast<R600Dev*>(self);
    if (!upload_tex_linear(d->base.pixels, d->base.vram_bytes, tex_vram_off, tex_w, tex_h,
                           x, y, w, h, pixels)) {
        return false;
    }
    if (d->ring_ready && r600_ring_wait_space(d, 8u)) {
        auto emit = [d](uint32_t dw) { r600_ring_emit(d, dw); };
        pm4_surface_sync(emit, kCoherTcActionEna,
                         static_cast<uint32_t>((static_cast<uint64_t>(tex_w) * tex_h * 4u + 255u) >> 8),
                         static_cast<uint32_t>((d->vram_mc_base + tex_vram_off) >> 8));
        r600_ring_commit(d);
    }
    return true;
}

// --- TGSI Fragment Shader -> R600 / R700 VLIW5 Compiler ---
// Register allocation:
//   IN[0]=R0 (COLOR), IN[1]=R2 (UV0), IN[2]=R3 (UV1), IN[3]=R1 (SPEC)
//   TEMP[0..7]=R4..R11, OUT[0]=R12, CONST[n]=kAluSrcConstBase+n
bool r600_map_tgsi_reg(const TgsiReg& reg, uint32_t* out_sel) {
    uint32_t sel = 0u;
    switch (reg.file) {
        case TgsiRegFile::kOut:   sel = 12u; break;
        case TgsiRegFile::kTemp:  sel = 4u + (reg.idx & 7u); break;
        case TgsiRegFile::kIn:
            if (reg.idx == 0u)      sel = 0u;
            else if (reg.idx == 1u) sel = 2u;
            else if (reg.idx == 2u) sel = 3u;
            else                    sel = 1u;
            break;
        case TgsiRegFile::kConst: sel = kAluSrcConstBase + (reg.idx & 0xFFu); break;
        case TgsiRegFile::kSamp:  sel = reg.idx & 15u; break;
        default: return false;
    }
    *out_sel = sel;
    return true;
}

} // namespace fb::r600
