// amd-gcn: gcn_3d
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "gcn_drv_internal.h"

namespace fb::gcn {


uint64_t gcn_alloc_vb(GcnDev* d, uint32_t bytes, volatile uint32_t** out_cpu) {
    const uint32_t aligned = (bytes + 63u) & ~63u;
    if (d->vb_write_off + aligned > d->vb_pool_bytes) {
        gcn_wait_idle(&d->base);
        d->vb_write_off = 0u;
    }
    const uint32_t off = d->vb_write_off;
    d->vb_write_off += aligned;
    *out_cpu = reinterpret_cast<volatile uint32_t*>(d->vb_va + off);
    return d->vram_mc_base + d->vb_vram_off + off;
}

// --- 3D Pipeline State Helpers ---
uint32_t gcn_map_cmp(uint32_t f) {
    switch (f) {
        case 0u: return kGcnCmpNever;
        case 1u: return kGcnCmpLess;
        case 2u: return kGcnCmpEqual;
        case 3u: return kGcnCmpLEqual;
        case 4u: return kGcnCmpGreater;
        case 5u: return kGcnCmpNotEqual;
        case 6u: return kGcnCmpGEqual;
        default: return kGcnCmpAlways;
    }
}

uint32_t gcn_map_stencil_op(uint32_t op) {
    switch (op) {
        case 1u: return kGcnStencilZero;
        case 2u: return kGcnStencilReplace;
        case 3u: return kGcnStencilIncrClamp;
        case 4u: return kGcnStencilDecrClamp;
        case 5u: return kGcnStencilInvert;
        case 6u: return kGcnStencilIncrWrap;
        case 7u: return kGcnStencilDecrWrap;
        default: return kGcnStencilKeep;
    }
}

uint32_t gcn_map_tex_fmt(uint8_t fmt) {
    switch (fmt) {
        case 1u: return kGcnImgFmt5_6_5;
        case 2u: return kGcnImgFmt4_4_4_4;
        case 3u: return kGcnImgFmt1_5_5_5;
        default: return kGcnImgFmt8_8_8_8;
    }
}

void gcn_emit_static_init(GcnDev* d) {
    if (d->pipeline_inited) return;
    gcn_init_base_shaders(d);
    if (!gcn_ring_wait_space(d, 400u)) return;
    gcn_emit_cache_sync(d, kCoherShIcActionEna | kCoherShKcActionEna |
                           kCoherTcActionEna | kCoherTcl1ActionEna);

    auto emit = [d](uint32_t dw) { gcn_ring_emit(d, dw); };
    // Set CONTEXT_CONTROL (disable shadow load/save) and initialize all 3D context regs explicitly
    emit(pm4_type3(0x28u, 2u)); // PACKET3_CONTEXT_CONTROL
    emit(0x80000000u);
    emit(0x80000000u);
    // Screen-space direct (CLIP_DISABLE | DX_CLIP_SPACE_DEF=bit 19, VTX_XY/Z_FMT; W0 is already 1/W)
    pm4_set_context_reg(emit, kCtxPaClClipCntl, (1u << 16) | (1u << 19));
    pm4_set_context_reg(emit, kCtxPaSuScModeCntl, 0u);
    pm4_set_context_reg(emit, kCtxPaClVteCntl, (1u << 8) | (1u << 9));
    // PIX_CENTER=1 (0.5), ROUND_MODE=2 (ROUND_TO_EVEN), QUANT_MODE=5 (1/256 subpixel precision)
    pm4_set_context_reg(emit, kCtxPaSuVtxCntl, (1u << 0) | (2u << 1) | (5u << 3));
    pm4_set_context_reg(emit, kCtxPaScWindowOffset, 0u);
    pm4_set_context_reg(emit, kCtxPaScVportZmin0, f2u(0.0f));
    pm4_set_context_reg(emit, kCtxPaScVportZmax0, f2u(1.0f));
    pm4_set_context_reg(emit, kCtxPaClVportXscale0, f2u(512.0f));
    pm4_set_context_reg(emit, kCtxPaClVportXoffset0, f2u(512.0f));
    pm4_set_context_reg(emit, kCtxPaClVportYscale0, f2u(384.0f));
    pm4_set_context_reg(emit, kCtxPaClVportYoffset0, f2u(384.0f));
    pm4_set_context_reg(emit, kCtxPaClVportZscale0, f2u(1.0f));
    pm4_set_context_reg(emit, kCtxPaClVportZoffset0, f2u(0.0f));
    pm4_set_context_reg(emit, kCtxVgtMaxVtxIndx, 0xFFFFFFFFu);
    pm4_set_context_reg(emit, kCtxVgtMinVtxIndx, 0u);
    pm4_set_context_reg(emit, kCtxVgtIndxOffset, 0u);

    // Enable all CUs + max wave limit for VS & PS on CIK/VI (default CU_EN=0 / WAVE_LIMIT=0 hangs!)
    if (d->gen != GcnGen::kSi) {
        pm4_set_sh_reg(emit, kShSpiPgmRsrc3Vs, 0x003FFFFFu);
        pm4_set_sh_reg(emit, kShSpiPgmRsrc3Ps, 0x003FFFFFu);
    }
    // Essential PA / SC / DB / VGT defaults
    pm4_set_context_reg(emit, kCtxVgtShaderStagesEn, 0u);
    pm4_set_context_reg(emit, kCtxVgtPrimitiveIdEn, 0u);
    pm4_set_context_reg(emit, 0x28A40u, 0u);     // VGT_GS_MODE
    pm4_set_context_reg(emit, 0x28A94u, 0u);     // VGT_MULTI_PRIM_IB_RESET_EN
    pm4_set_context_reg(emit, 0x28AA0u, 0u);     // VGT_INSTANCE_STEP_RATE_0
    pm4_set_context_reg(emit, 0x28AA4u, 0u);     // VGT_INSTANCE_STEP_RATE_1
    // IA_MULTI_VGT_PARAM PRIMGROUP_SIZE 128: a context register up to GFX8, INDEX 1 from GFX7 on
    emit(pm4_type3(kPm4SetContextReg, 2u));
    emit(((kCtxIaMultiVgtParam - kPm4ContextRegBase) >> 2) | (d->gen != GcnGen::kSi ? 1u << 28 : 0u));
    emit(0x7Fu);
    pm4_set_context_reg(emit, 0x28A6Cu, 0u);         // VGT_GS_OUT_PRIM_TYPE
    pm4_set_context_reg(emit, 0x28C40u, 0u);         // PA_SC_SHADER_CONTROL
    for (uint32_t i = 1u; i < 8u; ++i) {
        pm4_set_context_reg(emit, 0x28C70u + i * 0x3Cu, 0u); // CB_COLOR1..7_INFO = INVALID
    }
    pm4_set_context_reg(emit, 0x28AB4u, 0u);     // VGT_REUSE_OFF
    pm4_set_context_reg(emit, 0x28AB8u, 0u);     // VGT_VTX_CNT_EN
    pm4_set_context_reg(emit, 0x28B94u, 0u); // VGT_STRMOUT_CONFIG
    pm4_set_context_reg(emit, 0x28B98u, 0u); // VGT_STRMOUT_BUFFER_CONFIG
    pm4_set_context_reg(emit, 0x28BE8u, f2u(1.0f)); // PA_CL_GB_VERT_CLIP_ADJ
    pm4_set_context_reg(emit, 0x28BECu, f2u(1.0f)); // PA_CL_GB_VERT_DISC_ADJ
    pm4_set_context_reg(emit, 0x28BF0u, f2u(1.0f)); // PA_CL_GB_HORZ_CLIP_ADJ
    pm4_set_context_reg(emit, 0x28BF4u, f2u(1.0f)); // PA_CL_GB_HORZ_DISC_ADJ
    pm4_set_context_reg(emit, 0x286D4u, 0u); // SPI_INTERP_CONTROL_0
    pm4_set_context_reg(emit, 0x286E8u, 0u); // SPI_TMPRING_SIZE
    uint32_t raster_cfg0 = 0u, raster_cfg1 = 0u;
    gcn_raster_config(d, &raster_cfg0, &raster_cfg1);
    pm4_set_context_reg(emit, 0x28350u, raster_cfg0); // PA_SC_RASTER_CONFIG
    pm4_set_context_reg(emit, 0x28354u, raster_cfg1); // PA_SC_RASTER_CONFIG_1
    pm4_set_context_reg(emit, kCtxVgtVertexReuseBlockCntl, 14u);
    pm4_set_context_reg(emit, kCtxVgtOutDeallocCntl, 16u);
    pm4_set_context_reg(emit, kCtxDbRenderControl, 0u);
    pm4_set_context_reg(emit, kCtxDbCountControl, d->gen == GcnGen::kSi ? 1u : 0u); // no sample counting
    pm4_set_context_reg(emit, kCtxDbRenderOverride, (2u << 0) | (2u << 2) | (2u << 4)); // FORCE_HIZ/HIS_DISABLE
    pm4_set_context_reg(emit, 0x28010u, 0u); // DB_RENDER_OVERRIDE2
    pm4_set_context_reg(emit, 0x28020u, f2u(0.0f)); // DB_DEPTH_BOUNDS_MIN
    pm4_set_context_reg(emit, 0x28024u, f2u(1.0f)); // DB_DEPTH_BOUNDS_MAX
    pm4_set_context_reg(emit, 0x28ABCu, 0u); // DB_HTILE_SURFACE
    pm4_set_context_reg(emit, 0x28AC0u, 0u); // DB_PRELOAD_CONTROL
    pm4_set_context_reg(emit, 0x28AC8u, 0u); // DB_SRESULTS_COMPARE_STATE0
    pm4_set_context_reg(emit, 0x28ACCu, 0u); // DB_SRESULTS_COMPARE_STATE1
    pm4_set_context_reg(emit, kCtxDbEqaa, kGcnDbEqaa);
    pm4_set_context_reg(emit, kCtxDbShaderControl, (1u << 4) | (1u << 12)); // EARLY_Z_THEN_LATE_Z | DEPTH_BEFORE_SHADER
    pm4_set_context_reg(emit, kCtxPaClVsOutCntl, 0u);
    pm4_set_context_reg(emit, 0x28820u, 0u); // PA_CL_NANINF_CNTL
    pm4_set_context_reg(emit, 0x28A00u, 0x04000400u); // PA_SU_POINT_SIZE (128x128 px)
    pm4_set_context_reg(emit, 0x28A04u, 0xFFFF0000u); // PA_SU_POINT_MINMAX
    pm4_set_context_reg(emit, kCtxPaSuLineCntl, 0x00000008u);    // 1 pixel wide lines
    pm4_set_context_reg(emit, kCtxPaScLineStipple, 0u);
    pm4_set_context_reg(emit, 0x28B78u, 0u); // PA_SU_POLY_OFFSET_DB_FMT_CNTL
    pm4_set_context_reg(emit, 0x28BD4u, 0u); // PA_SC_CENTROID_PRIORITY_0
    pm4_set_context_reg(emit, 0x28BD8u, 0u); // PA_SC_CENTROID_PRIORITY_1
    pm4_set_context_reg(emit, 0x28BDCu, 0u); // PA_SC_LINE_CNTL
    for (uint32_t i = 0; i < 16u; ++i) {
        pm4_set_context_reg(emit, 0x28BF8u + i * 4u, 0u); // PA_SC_AA_SAMPLE_LOCS_PIXEL_*
    }
    for (uint32_t i = 0; i < 4u; ++i) {
        pm4_set_context_reg(emit, 0x28210u + i * 8u, 0u);          // PA_SC_CLIPRECT_i_TL
        pm4_set_context_reg(emit, 0x28214u + i * 8u, 0x3FFF3FFFu); // PA_SC_CLIPRECT_i_BR
    }
    pm4_set_context_reg(emit, 0x28C7Cu, 0u); // CB_COLOR0_CMASK
    pm4_set_context_reg(emit, 0x28C80u, 0u); // CB_COLOR0_CMASK_SLICE
    pm4_set_context_reg(emit, 0x28C84u, 0u); // CB_COLOR0_FMASK
    pm4_set_context_reg(emit, 0x28C88u, 0u); // CB_COLOR0_FMASK_SLICE
    pm4_set_context_reg(emit, kCtxPaSuHwScreenOffset, 0u);
    pm4_set_context_reg(emit, kCtxPaScCliprectRule, 0xFFFFu);
    pm4_set_context_reg(emit, kCtxPaScEdgerule, 0xAAAAAAAAu);
    pm4_set_context_reg(emit, kCtxPaScModeCntl0, 0u);
    const uint32_t mode1 = gcn_sc_mode_cntl1(gcn_tile_pipes(d), true, false);
    pm4_set_context_reg(emit, kCtxPaScModeCntl1, mode1);
    pm4_set_context_reg(emit, kCtxPaScAaConfig, 0u);
    pm4_set_context_reg(emit, kCtxPaScAaMaskX0Y0X1Y0, 0xFFFFFFFFu);
    pm4_set_context_reg(emit, kCtxPaScAaMaskX0Y1X1Y1, 0xFFFFFFFFu);
    pm4_set_context_reg(emit, 0x28B70u, 0u); // DB_ALPHA_TO_MASK
    d->msaa = GcnMsaaRegs{};
    d->msaa.mode1 = mode1;

    // SPI VS -> PS wiring (4 params: COLOR=0, SPEC=1, UV0=2, UV1=3)
    pm4_set_context_reg(emit, kCtxSpiVsOutConfig, (3u << 1)); // VS_EXPORT_COUNT = 3 (4 params)
    for (uint32_t i = 0; i < 4u; ++i) {
        pm4_set_context_reg(emit, kCtxSpiPsInputCntl0 + i * 4u, i & 0xFFu);
    }
    pm4_set_context_reg(emit, kCtxSpiPsInputEna, (1u << 1));   // PERSP_CENTER_ENA
    pm4_set_context_reg(emit, kCtxSpiPsInputAddr, (1u << 1));  // PERSP_CENTER_ENA
    pm4_set_context_reg(emit, kCtxSpiPsInControl, 4u);         // NUM_INTERP = 4
    pm4_set_context_reg(emit, kCtxSpiBarycCntl, 0u);
    pm4_set_context_reg(emit, kCtxSpiShaderPosFormat, 4u);     // POS0 = SPI_SHADER_4COMP (4)
    pm4_set_context_reg(emit, kCtxSpiShaderZFormat, 0u);
    pm4_set_context_reg(emit, kCtxSpiShaderColFormat, 4u);     // COL0 = SPI_SHADER_FP16_ABGR (4)

    d->pipeline_inited = true;
}

void gcn_emit_cb_surface(GcnDev* d, uint32_t dst_vram_off, uint32_t pitch_px, uint32_t height_px) {
    auto emit = [d](uint32_t dw) { gcn_ring_emit(d, dw); };
    const uint64_t cb_mc = d->vram_mc_base + dst_vram_off;
    const uint32_t pitch_tile = ((pitch_px + 7u) >> 3);
    const uint32_t slice_tile = pitch_tile * ((height_px + 7u) >> 3);
    const uint32_t cb_pitch = (pitch_tile > 0u ? pitch_tile - 1u : 0u) & 0x7FFu;
    const uint32_t cb_slice = (slice_tile > 0u ? slice_tile - 1u : 0u) & 0x3FFFFFu;
    // CB_COLOR0_INFO: FORMAT=8_8_8_8(10<<2), NUMBER_TYPE=UNORM(0<<8),
    //                 COMP_SWAP=SWAP_ALT(1<<11 for BGRA), BLEND_CLAMP(1<<15)
    // Uses CB_COLOR0_ATTRIB.TILE_MODE_INDEX=8 (ARRAY_LINEAR_ALIGNED).
    const uint32_t cb_info = (kGcnCbFmt8_8_8_8 << 2) | (1u << 11) | (1u << 15);

    pm4_set_context_reg(emit, kCtxCbColor0Base, static_cast<uint32_t>(cb_mc >> 8));
    pm4_set_context_reg(emit, kCtxCbColor0Pitch, cb_pitch);
    pm4_set_context_reg(emit, kCtxCbColor0Slice, cb_slice);
    pm4_set_context_reg(emit, kCtxCbColor0View, 0u);
    pm4_set_context_reg(emit, kCtxCbColor0Info, cb_info);
    pm4_set_context_reg(emit, kCtxCbColor0Attrib, 8u); // TILE_MODE_INDEX=8 (LINEAR_ALIGNED)
}

void gcn_emit_vb_user_data(GcnDev* d, uint64_t vb_mc, uint32_t vb_bytes, uint32_t stride) {
    auto emit = [d](uint32_t dw) { gcn_ring_emit(d, dw); };
    uint32_t vdesc[8]{};
    // S0..S3: float4 V# for POS / UV0 / UV1 (DST_SEL = X=4, Y=5, Z=6, W=7)
    vdesc[0] = static_cast<uint32_t>(vb_mc & 0xFFFFFFFFu);
    vdesc[1] = static_cast<uint32_t>((vb_mc >> 32) & 0xFFFFu) | ((stride & 0x3FFFu) << 16);
    vdesc[2] = vb_bytes;
    vdesc[3] = (4u << 0) | (5u << 3) | (6u << 6) | (7u << 9) |
               (kGcnBufNumFloat << 12) | (kGcnBufFmt32_32_32_32 << 15);
    // S4..S7: 8_8_8_8_UNORM BGRA->RGBA V# for COLOR / SPEC (X=R=6, Y=G=5, Z=B=4, W=A=7)
    vdesc[4] = vdesc[0];
    vdesc[5] = vdesc[1];
    vdesc[6] = vdesc[2];
    vdesc[7] = (6u << 0) | (5u << 3) | (4u << 6) | (7u << 9) |
               (0u << 12) | (10u << 15); // NUM_FORMAT=UNORM(0), DATA_FORMAT=8_8_8_8(10)
    pm4_set_sh_reg_seq(emit, kShSpiUserDataVs0, vdesc, 8u);
}

bool gcn_fill_tex_desc(GcnDev* d, uint32_t unit, uint32_t tex_vram_off,
                       uint32_t tex_w, uint32_t tex_h, bool linear,
                       bool clamp_u, bool clamp_v, bool mirror_u, bool mirror_v, bool mipmap,
                       volatile uint32_t* dst12) {
    const uint8_t fmt = d->tex_fmt[unit & 1u];
    const uint32_t img_fmt = gcn_map_tex_fmt(fmt);
    uint64_t tex_mc = d->vram_mc_base + tex_vram_off;
    uint32_t pitch_px = tex_w;
    bool repacked = false;

    // CIK linear 2D texture fetch requires 256-byte row pitch alignment (64 px at 32bpp, 128 px at 16bpp)
    // and 256-byte base address alignment (tdesc[0] = tex_mc >> 8).
    // With tex_pitch_align == 256, gpu-srv allocates and uploads VRAM textures directly at 256-byte row pitch,
    // so zero CPU VRAM readback or per-draw repacking is needed.
    const uint32_t bpp_bytes = (fmt != 0u) ? 2u : 4u;
    const uint32_t align_px = 256u / bpp_bytes;
    if ((tex_w & (align_px - 1u)) != 0u) {
        pitch_px = (tex_w + align_px - 1u) & ~(align_px - 1u);
    }

    // LINEAR_GENERAL (tile mode 9) on GCN/CIK does not support hardware mipmap chains
    // laid out at arbitrary 32-byte-aligned mip_off offsets; sample base level 0 cleanly.
    const uint32_t max_mip = 0u;
    (void)mipmap;

    // 8-dword GCN Image Resource Descriptor (T#) using TILE_MODE_INDEX=9 (LINEAR_GENERAL)
    uint32_t tdesc[8]{};
    tdesc[0] = static_cast<uint32_t>(tex_mc >> 8);
    tdesc[1] = static_cast<uint32_t>((tex_mc >> 40) & 0xFFu) |
               ((img_fmt & 0x3Fu) << 20) | ((kGcnImgNumUnorm & 0xFu) << 26);
    tdesc[2] = ((tex_w - 1u) & 0x3FFFu) | (((tex_h - 1u) & 0x3FFFu) << 14);
    const uint32_t sw = (fmt == 1u)
                            ? ((6u << 0) | (5u << 3) | (4u << 6) | (1u << 9))  // RGB565: Z=R, Y=G, X=B, W=1.0
                            : ((6u << 0) | (5u << 3) | (4u << 6) | (7u << 9)); // ARGB8888/4444/1555: Z=R, Y=G, X=B, W=A
    tdesc[3] = sw | (max_mip << 16) | (9u << 20) | (9u << 28); // TILING_INDEX=9 (LINEAR_GENERAL), TYPE=2D(9)
    tdesc[4] = ((pitch_px > 0u ? (pitch_px - 1u) : 0u) & 0x3FFFu) << 13; // PITCH[26:13], DEPTH[12:0]=0
    tdesc[5] = 0u;
    tdesc[6] = 0u;
    tdesc[7] = 0u;

    auto clamp_mode = [](bool clamp, bool mirror) -> uint32_t {
        if (clamp) return 2u;  // SQ_TEX_CLAMP_LAST_TEXEL
        if (mirror) return 1u; // SQ_TEX_MIRROR
        return 0u;             // SQ_TEX_WRAP
    };
    const uint32_t filt = linear ? 1u : 0u;
    const uint32_t mip_f = (max_mip > 0u) ? (linear ? 2u : 1u) : 0u;
    uint32_t sdesc[4]{};
    sdesc[0] = (clamp_mode(clamp_u, mirror_u) << 0) |
               (clamp_mode(clamp_v, mirror_v) << 3);
    sdesc[1] = (max_mip << 12);
    sdesc[2] = (filt << 20) | (filt << 22) | (mip_f << 24);
    sdesc[3] = 0u;

    for (uint32_t i = 0; i < 8u; ++i) dst12[i] = abi::cpu_to_le32(tdesc[i]);
    for (uint32_t i = 0; i < 4u; ++i) dst12[8u + i] = abi::cpu_to_le32(sdesc[i]);
    return repacked;
}

void gcn_emit_shader_pgm(GcnDev* d, uint32_t lo_reg, uint64_t pgm_mc,
                         uint32_t rsrc1, uint32_t rsrc2) {
    auto emit = [d](uint32_t dw) { gcn_ring_emit(d, dw); };
    uint32_t vals[4] = {
        static_cast<uint32_t>(pgm_mc >> 8),
        static_cast<uint32_t>(pgm_mc >> 40),
        rsrc1,
        rsrc2,
    };
    pm4_set_sh_reg_seq(emit, lo_reg, vals, 4u);
}

void gcn_emit_draw(GcnDev* d, uint32_t prim_type, uint32_t vtx_count) {
    auto emit = [d](uint32_t dw) { gcn_ring_emit(d, dw); };
    if (d->last_prim_type != prim_type) {
        gcn_emit_prim_type(d, prim_type);
        emit(pm4_type3(kPm4NumInstances, 1u));
        emit(1u);
        d->last_prim_type = prim_type;
    }
    emit(pm4_type3(kPm4DrawIndexAuto, 2u));
    emit(vtx_count);
    emit(2u); // VGT_DRAW_INITIATOR: DI_SRC_SEL_AUTO_INDEX
}

void gcn_emit_3d_state(GcnDev* d, uint32_t dst_vram_off, uint32_t pitch_px,
                       uint32_t z_vram_off, bool z_write, uint32_t tex_count,
                       uint32_t tex0_off, uint32_t tex0_w, uint32_t tex0_h,
                       uint32_t tex1_off, uint32_t tex1_w, uint32_t tex1_h,
                       uint32_t tex1_flags, uint64_t vb_mc, uint32_t vb_bytes, uint32_t stride) {
    if (d->pipe_active) {
        gcn_pipe_flush_rt(d);
        d->pipeline_inited = false;
        d->pipe_active = false;
    }
    gcn_emit_static_init(d);
    auto emit = [d](uint32_t dw) { gcn_ring_emit(d, dw); };

    const uint32_t st = d->state_flags;
    const uint32_t fb_h = (d->base.height > 0u) ? d->base.height : 768u;

    bool is_dyn_ps = true;
    uint32_t ps_pool_off = kShPsDynBase;
    if (d->bound_fs_id != 0u) {
        for (size_t i = 0; i < kMaxGcnShaders; ++i) {
            if (d->shader_valid[i] && d->shader_ids[i] == d->bound_fs_id) {
                ps_pool_off = kShPsTgsiBase + static_cast<uint32_t>(i) * kShPsTgsiStride;
                is_dyn_ps = false;
                break;
            }
        }
    }
    if (is_dyn_ps) {
        bool uploaded = false;
        ps_pool_off = gcn_compile_dyn_ps(d, tex_count, tex1_flags, &uploaded);
        if (uploaded) {
            gcn_emit_cache_sync(d, kCoherShIcActionEna | kCoherShKcActionEna |
                                   kCoherTcActionEna | kCoherTcl1ActionEna);
        }
    } else if (d->state_dirty) {
        gcn_emit_cache_sync(d, kCoherShIcActionEna | kCoherShKcActionEna |
                               kCoherTcActionEna | kCoherTcl1ActionEna);
    }

    if (d->state_dirty || d->last_dst_off != dst_vram_off || d->last_pitch != pitch_px) {
        if (d->last_dst_off != 0xFFFFFFFFu && d->last_dst_off != dst_vram_off) {
            gcn_emit_cache_sync(d, kCoherCbActionEna | kCoherCb0DestBaseEna);
        }
        gcn_emit_cb_surface(d, dst_vram_off, pitch_px, fb_h);
        d->last_dst_off = dst_vram_off;
        d->last_pitch = pitch_px;
    }

    const bool z_en = (z_vram_off != 0xFFFFFFFFu && z_vram_off < d->base.vram_bytes) &&
                      ((st & abi::k3dStateDepthTest) != 0u);
    const bool z_wr = (z_vram_off != 0xFFFFFFFFu && z_vram_off < d->base.vram_bytes) &&
                      (z_write || ((st & abi::k3dStateDepthWrite) != 0u));
    const bool st_en = (z_vram_off != 0xFFFFFFFFu && z_vram_off < d->base.vram_bytes) &&
                       d->z24s8 && ((st & abi::k3dStateStencilTest) != 0u);
    bool has_z = (z_en || z_wr || st_en);
    if (d->state_dirty || d->last_z_off != (has_z ? z_vram_off : 0xFFFFFFFFu)) {
        uint32_t z_h = fb_h;
        if (has_z && d->last_z_clear_off == z_vram_off && d->last_z_clear_h > 0u && d->last_z_clear_h < z_h) {
            z_h = d->last_z_clear_h;
        }
        // The depth BO's layout (pipe_zs_size); the depth pitch is taken to match the colour pitch, as before
        GcnZsLayout l;
        const gpu::pipe::PipeFmt zf = d->z24s8 ? gpu::pipe::PipeFmt::kZ24UnormS8Uint : gpu::pipe::PipeFmt::kZ16Unorm;
        const bool z_fits = has_z && gcn_zs_layout(zf, pitch_px, z_h, pitch_px * (d->z24s8 ? 4u : 2u), l) &&
                            static_cast<uint64_t>(z_vram_off) + l.total <= d->base.vram_bytes;
        const uint32_t pitch_tile = l.pitch_px >> 3, height_tile = l.height_px >> 3;
        const uint32_t slice_tile = pitch_tile * height_tile;
        if (z_fits) {
            gcn_zs_seen(d, z_vram_off, zf, pitch_px, z_h, pitch_px * (d->z24s8 ? 4u : 2u));
            const uint64_t db_mc = d->vram_mc_base + z_vram_off;
            const uint64_t st_mc = db_mc + l.s_off;
            pm4_set_context_reg(emit, 0x2803Cu, gcn_db_depth_info(d)); // DB_DEPTH_INFO
            pm4_set_context_reg(emit, kCtxDbZInfo, l.db_fmt | (kGcnDbTileModeIndex << 20));
            pm4_set_context_reg(emit, kCtxDbStencilInfo, l.stencil ? 1u | (kGcnDbTileModeIndex << 20) : 0u);
            pm4_set_context_reg(emit, kCtxDbZReadBase, static_cast<uint32_t>(db_mc >> 8));
            pm4_set_context_reg(emit, kCtxDbZWriteBase, static_cast<uint32_t>(db_mc >> 8));
            pm4_set_context_reg(emit, kCtxDbStencilReadBase, static_cast<uint32_t>(st_mc >> 8));
            pm4_set_context_reg(emit, kCtxDbStencilWriteBase, static_cast<uint32_t>(st_mc >> 8));
            pm4_set_context_reg(emit, kCtxDbDepthSize,
                                ((pitch_tile > 0u ? pitch_tile - 1u : 0u) & 0x7FFu) |
                                (((height_tile > 0u ? height_tile - 1u : 0u) & 0x7FFu) << 11));
            pm4_set_context_reg(emit, kCtxDbDepthSlice, (slice_tile > 0u ? slice_tile - 1u : 0u) & 0x3FFFFFu);
            pm4_set_context_reg(emit, kCtxDbDepthView, 0u);
        } else {
            has_z = false;
            pm4_set_context_reg(emit, kCtxDbZInfo, 0u);
            pm4_set_context_reg(emit, kCtxDbStencilInfo, 0u);
        }
        d->last_z_off = has_z ? z_vram_off : 0xFFFFFFFFu;
        d->state_dirty = true;
    }

    if (d->state_dirty) {
        const uint32_t col_mask = (st & abi::k3dStateNoColorWrite) ? 0u : 0xFu;
        pm4_set_context_reg(emit, kCtxCbTargetMask, col_mask);
        pm4_set_context_reg(emit, kCtxCbShaderMask, 0xFu);

        const bool blend_en = (st & abi::k3dStateBlend) != 0u;
        uint32_t src_b = kGcnBlendSrcAlpha, dst_b = kGcnBlendOneMinusSrcA;
        if (st & abi::k3dStateBlendAdd)         { src_b = kGcnBlendOne; dst_b = kGcnBlendOne; }
        else if (st & abi::k3dStateBlendMul2x)  { src_b = kGcnBlendDstColor; dst_b = kGcnBlendSrcColor; }
        else if (st & abi::k3dStateBlendMul)    { src_b = kGcnBlendDstColor; dst_b = kGcnBlendZero; }
        else if (st & abi::k3dStateBlendSrcCol) { src_b = kGcnBlendOneMinusDstCol; dst_b = kGcnBlendOneMinusSrcCol; }
        else if (st & abi::k3dStateBlendDstA)   { src_b = kGcnBlendDstAlpha; dst_b = kGcnBlendOneMinusDstA; }

        const uint32_t blend_reg = (src_b << 0) | (0u << 5) | (dst_b << 8) |
                                   (src_b << 16) | (0u << 21) | (dst_b << 24) |
                                   (blend_en ? ((1u << 30) | (1u << 31)) : 0u);
        pm4_set_context_reg(emit, kCtxCbBlend0Control, blend_reg);
        pm4_set_context_reg(emit, kCtxCbColorControl, (0xCCu << 16) | (1u << 4)); // CB_NORMAL

        const bool z_en = has_z && ((st & abi::k3dStateDepthTest) != 0u);
        const bool z_wr = has_z && (z_write || ((st & abi::k3dStateDepthWrite) != 0u));
        uint32_t z_func = kGcnCmpLess;
        if (st & abi::k3dStateDepthAlways)    z_func = kGcnCmpAlways;
        else if (st & abi::k3dStateDepthLeq)  z_func = kGcnCmpLEqual;
        else if (st & abi::k3dStateDepthGeq)  z_func = kGcnCmpGEqual;
        else if (st & abi::k3dStateDepthGt)   z_func = kGcnCmpGreater;
        else if (st & abi::k3dStateDepthEq)   z_func = kGcnCmpEqual;
        else if (st & abi::k3dStateDepthNeq)  z_func = kGcnCmpNotEqual;

        const uint32_t db_cntl = (st_en ? (1u << 0) : 0u) |
                                 (z_en ? (1u << 1) : 0u) |
                                 (z_wr ? (1u << 2) : 0u) |
                                 ((z_func & 7u) << 4) |
                                 ((gcn_map_cmp(d->stencil_func) & 7u) << 8);
        pm4_set_context_reg(emit, kCtxDbDepthControl, db_cntl);
        const uint32_t st_ops = (gcn_map_stencil_op(d->stencil_sfail) << 0) |
                                (gcn_map_stencil_op(d->stencil_zpass) << 4) |
                                (gcn_map_stencil_op(d->stencil_zfail) << 8);
        pm4_set_context_reg(emit, kCtxDbStencilControl, st_ops);
        const uint32_t st_ref = static_cast<uint32_t>(d->stencil_ref) |
                                (static_cast<uint32_t>(d->stencil_mask) << 8) |
                                (static_cast<uint32_t>(d->stencil_writemask) << 16);
        pm4_set_context_reg(emit, kCtxDbStencilRefMask, st_ref);
        pm4_set_context_reg(emit, kCtxDbStencilRefMaskBf, st_ref);

        uint32_t sx0 = 0u, sy0 = 0u, sx1 = pitch_px, sy1 = fb_h;
        if ((st & abi::k3dStateScissor) != 0u && d->sc_w > 0u && d->sc_h > 0u) {
            sx0 = d->sc_x;
            sy0 = d->sc_y;
            sx1 = d->sc_x + d->sc_w;
            sy1 = d->sc_y + d->sc_h;
        }
        const uint32_t tl = (sx0 & 0x7FFFu) | ((sy0 & 0x7FFFu) << 16);
        const uint32_t br = (sx1 & 0x7FFFu) | ((sy1 & 0x7FFFu) << 16);
        pm4_set_context_reg(emit, kCtxPaScScreenScissorTl, tl);
        pm4_set_context_reg(emit, kCtxPaScScreenScissorBr, br);
        pm4_set_context_reg(emit, kCtxPaScWindowScissorTl, tl | (1u << 31));
        pm4_set_context_reg(emit, kCtxPaScWindowScissorBr, br);
        pm4_set_context_reg(emit, kCtxPaScGenericScissorTl, tl | (1u << 31));
        pm4_set_context_reg(emit, kCtxPaScGenericScissorBr, br);
        pm4_set_context_reg(emit, kCtxPaScVportScissor0Tl, tl | (1u << 31));
        pm4_set_context_reg(emit, kCtxPaScVportScissor0Br, br);
        const bool alpha_en = (st & abi::k3dStateAlphaTest) != 0u;
        pm4_set_context_reg(emit, kCtxDbShaderControl,
                            (1u << 4) | (alpha_en ? (1u << 6) : 0u)); // EARLY_Z_THEN_LATE_Z | KILL_ENABLE
        d->state_dirty = false;
    }

    // Build or reuse VRAM texture descriptor table (T#0, S#0, T#1, S#1) when texturing is active
    uint64_t desc_mc = 0u;
    if (tex_count >= 1u) {
        constexpr uint32_t kTexDescStateMask =
            abi::k3dStateTexFilterLin | abi::k3dStateTexClampU | abi::k3dStateTexClampV |
            abi::k3dStateTexMirrorU | abi::k3dStateTexMirrorV | abi::k3dStateTexMipmap;
        const uint32_t st_tex = st & kTexDescStateMask;
        const bool desc_hit = d->last_desc_valid && !d->tc_dirty &&
                              d->last_desc_tex_count == tex_count &&
                              d->last_desc_t0_off == tex0_off &&
                              d->last_desc_t0_w == tex0_w && d->last_desc_t0_h == tex0_h &&
                              d->last_desc_fmt0 == d->tex_fmt[0] &&
                              d->last_desc_st == st_tex &&
                              (tex_count < 2u ||
                               (d->last_desc_t1_off == tex1_off &&
                                d->last_desc_t1_w == tex1_w && d->last_desc_t1_h == tex1_h &&
                                d->last_desc_fmt1 == d->tex_fmt[1] &&
                                d->last_desc_t1_flags == tex1_flags));
        if (desc_hit) {
            desc_mc = d->last_desc_mc;
        } else {
            volatile uint32_t* dtab = nullptr;
            desc_mc = gcn_alloc_vb(d, 24u * 4u, &dtab);
            const bool lin = (st & abi::k3dStateTexFilterLin) != 0u;
            bool repacked = gcn_fill_tex_desc(d, 0u, tex0_off, tex0_w, tex0_h, lin,
                                              (st & abi::k3dStateTexClampU) != 0u,
                                              (st & abi::k3dStateTexClampV) != 0u,
                                              (st & abi::k3dStateTexMirrorU) != 0u,
                                              (st & abi::k3dStateTexMirrorV) != 0u,
                                              (st & abi::k3dStateTexMipmap) != 0u,
                                              dtab);
            if (tex_count >= 2u) {
                const bool lin1 = (tex1_flags & abi::kDualTex1FilterLin) != 0u;
                if (gcn_fill_tex_desc(d, 1u, tex1_off, tex1_w, tex1_h, lin1,
                                      (tex1_flags & abi::kDualTex1ClampU) != 0u,
                                      (tex1_flags & abi::kDualTex1ClampV) != 0u,
                                      false, false, false,
                                      dtab + 12u)) {
                    repacked = true;
                }
            }
            if (repacked || d->tc_dirty) {
                gcn_emit_cache_sync(d, kCoherTcActionEna | kCoherTcl1ActionEna);
                d->tc_dirty = false;
            }
            d->last_desc_tex_count = tex_count;
            d->last_desc_t0_off    = tex0_off;
            d->last_desc_t0_w      = tex0_w;
            d->last_desc_t0_h      = tex0_h;
            d->last_desc_fmt0      = d->tex_fmt[0];
            d->last_desc_t1_off    = tex1_off;
            d->last_desc_t1_w      = tex1_w;
            d->last_desc_t1_h      = tex1_h;
            d->last_desc_fmt1      = d->tex_fmt[1];
            d->last_desc_t1_flags  = tex1_flags;
            d->last_desc_st        = st_tex;
            d->last_desc_mc        = desc_mc;
            d->last_desc_valid     = true;
            d->last_tex0_off       = tex0_off;
            if (tex_count >= 2u) d->last_tex1_off = tex1_off;
        }
    }
    d->last_tex_count = tex_count;

    // PS User SGPRs: S0..S1 = desc_mc, S2 = alpha_ref, S3..S5 = FogRGB
    const float inv255 = 1.0f / 255.0f;
    uint32_t ps_sgprs[6] = {
        static_cast<uint32_t>(desc_mc & 0xFFFFFFFFu),
        static_cast<uint32_t>(desc_mc >> 32),
        f2u(static_cast<float>(d->alpha_ref) * inv255),
        f2u(static_cast<float>((d->fog_rgb >> 16) & 0xFFu) * inv255),
        f2u(static_cast<float>((d->fog_rgb >> 8)  & 0xFFu) * inv255),
        f2u(static_cast<float>( d->fog_rgb        & 0xFFu) * inv255),
    };
    bool ps_sgprs_diff = !d->last_ps_sgprs_valid;
    for (uint32_t i = 0; !ps_sgprs_diff && i < 6u; ++i) {
        if (d->last_ps_sgprs[i] != ps_sgprs[i]) ps_sgprs_diff = true;
    }
    if (ps_sgprs_diff) {
        pm4_set_sh_reg_seq(emit, kShSpiUserDataPs0, ps_sgprs, 6u);
        for (uint32_t i = 0; i < 6u; ++i) d->last_ps_sgprs[i] = ps_sgprs[i];
        d->last_ps_sgprs_valid = true;
    }

    // Bind VS & PS programs (only when changed) + VB user data
    const uint32_t vs_off = (tex_count >= 2u) ? kShVsTex2 : (tex_count == 1u ? kShVsTex1 : kShVsGouraud);
    const uint32_t ps_vgprs = is_dyn_ps ? 7u : 15u; // 32 VGPRs for dyn PS, 64 for TGSI PS
    if (d->last_vs_off != vs_off) {
        gcn_emit_shader_pgm(d, kShSpiPgmLoVs, d->vram_mc_base + d->shader_vram_off + vs_off,
                            (7u << 0) | (1u << 6) | (0xC0u << 12), (8u << 1)); // 32 VGPRs, 16 SGPRs, 8 user SGPRs
        d->last_vs_off = vs_off;
    }
    if (d->last_ps_bound_off != ps_pool_off || d->last_ps_vgprs != ps_vgprs) {
        gcn_emit_shader_pgm(d, kShSpiPgmLoPs, d->vram_mc_base + d->shader_vram_off + ps_pool_off,
                            (ps_vgprs << 0) | (2u << 6) | (0xC0u << 12), (6u << 1)); // 24 SGPRs, 6 user SGPRs
        d->last_ps_bound_off = ps_pool_off;
        d->last_ps_vgprs = ps_vgprs;
    }
    gcn_emit_vb_user_data(d, vb_mc, vb_bytes, stride);
}

// --- Hardware 2D Acceleration (CP_DMA / DMA_DATA when CP is live) ---
bool gcn_emit_dma_copy(GcnDev* d, uint64_t dst_mc, uint64_t src_mc, uint32_t bytes) {
    if (!d->ring_ready || bytes == 0u) return false;
    if (!gcn_sys_read_sync(d, src_mc - d->vram_mc_base, bytes)) return false;
    constexpr uint32_t kMaxDmaChunk = 0x1FFFFCu; // 4-byte aligned max <= 21-bit byte count (0x1FFFFF)
    auto emit = [d](uint32_t dw) { gcn_ring_emit(d, dw); };
    uint32_t off = 0u;
    while (off < bytes) {
        const uint32_t chunk = (bytes - off > kMaxDmaChunk) ? kMaxDmaChunk : (bytes - off);
        const uint64_t s = src_mc + off;
        const uint64_t t = dst_mc + off;
        if (!gcn_ring_wait_space(d, 12u)) return false;
        if (d->gen == GcnGen::kSi) {
            // SI PACKET3_CP_DMA (5 payload dwords)
            emit(pm4_type3(kPm4CpDma, 5u));
            emit(static_cast<uint32_t>(s & 0xFFFFFFFFu));
            emit(static_cast<uint32_t>((s >> 32) & 0xFFu) | (1u << 31)); // CP_SYNC
            emit(static_cast<uint32_t>(t & 0xFFFFFFFFu));
            emit(static_cast<uint32_t>((t >> 32) & 0xFFu));
            emit(chunk);
        } else {
            // CIK / VI PACKET3_DMA_DATA (6 payload dwords)
            emit(pm4_type3(kPm4DmaData, 6u));
            emit((0u << 29) | (0u << 20) | (1u << 31)); // SRC=ADDR, DST=ADDR, CP_SYNC
            emit(static_cast<uint32_t>(s & 0xFFFFFFFFu));
            emit(static_cast<uint32_t>(s >> 32));
            emit(static_cast<uint32_t>(t & 0xFFFFFFFFu));
            emit(static_cast<uint32_t>(t >> 32));
            emit(chunk);
        }
        off += chunk;
        if (off < bytes) gcn_ring_commit(d);
    }
    return true;
}

void gcn_hw_set_alpha_func(FbDev* self, uint32_t func, uint8_t ref8) {
    auto* d = reinterpret_cast<GcnDev*>(self);
    if (d->alpha_func == func && d->alpha_ref == ref8) return;
    d->alpha_func = func;
    d->alpha_ref = ref8;
    d->state_dirty = true;
}

void gcn_hw_set_fog(FbDev* self, bool enabled, uint32_t rgb) {
    auto* d = reinterpret_cast<GcnDev*>(self);
    if (d->fog_enabled == enabled && d->fog_rgb == rgb) return;
    d->fog_enabled = enabled;
    d->fog_rgb = rgb;
    d->state_dirty = true;
}

void gcn_hw_set_stencil(FbDev* self, uint32_t func, uint8_t ref, uint8_t mask, uint8_t writemask,
                        uint32_t sfail, uint32_t zfail, uint32_t zpass) {
    auto* d = reinterpret_cast<GcnDev*>(self);
    if (d->stencil_func == func && d->stencil_ref == ref && d->stencil_mask == mask &&
        d->stencil_writemask == writemask && d->stencil_sfail == sfail &&
        d->stencil_zfail == zfail && d->stencil_zpass == zpass) return;
    d->stencil_func = func;
    d->stencil_ref = ref;
    d->stencil_mask = mask;
    d->stencil_writemask = writemask;
    d->stencil_sfail = sfail;
    d->stencil_zfail = zfail;
    d->stencil_zpass = zpass;
    d->state_dirty = true;
}

void gcn_hw_set_z_format(FbDev* self, bool z24s8) {
    auto* d = reinterpret_cast<GcnDev*>(self);
    if (d->z24s8 == z24s8) return;
    d->z24s8 = z24s8;
    d->state_dirty = true;
}

void gcn_hw_set_tex_meta(FbDev* self, uint32_t unit, uint8_t fmt,
                         uint8_t mip_levels, const uint32_t* mip_off) {
    auto* d = reinterpret_cast<GcnDev*>(self);
    const uint32_t u = unit & 1u;
    if (d->tex_fmt[u] != fmt) d->last_desc_valid = false;
    d->tex_fmt[u] = fmt;
    d->tex_mips[u] = !mip_off || !mip_levels ? 1u : mip_levels < 5u ? mip_levels : 5u;
    for (uint32_t i = 0; i < 4u; ++i) d->tex_mip_off[u][i] = i + 1u < d->tex_mips[u] ? mip_off[i] : 0u;
}

bool gcn_hw_draw_gouraud_tri(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                             uint32_t z_vram_off, bool z_write,
                             int32_t x0, int32_t y0, int32_t z0, uint32_t rgb0,
                             int32_t x1, int32_t y1, int32_t z1, uint32_t rgb1,
                             int32_t x2, int32_t y2, int32_t z2, uint32_t rgb2) {
    auto* d = reinterpret_cast<GcnDev*>(self);
    if (!d->ring_ready || pitch_px == 0u || dst_vram_off >= d->base.vram_bytes) return false;
    if (z_vram_off != 0xFFFFFFFFu && z_vram_off >= d->base.vram_bytes) return false;

    gcn_reserve_vb(d, 3u * 24u + 1024u);
    volatile uint32_t* vb = nullptr;
    const uint64_t vb_mc = gcn_alloc_vb(d, 3u * 24u, &vb);
    const int32_t xs[3] = {x0, x1, x2};
    const int32_t ys[3] = {y0, y1, y2};
    const int32_t zs[3] = {z0, z1, z2};
    const uint32_t cs[3] = {rgb0, rgb1, rgb2};
    for (uint32_t i = 0; i < 3u; ++i) {
        vb[i * 6u + 0u] = abi::cpu_to_le32(f2u(static_cast<float>(xs[i])));
        vb[i * 6u + 1u] = abi::cpu_to_le32(f2u(static_cast<float>(ys[i])));
        vb[i * 6u + 2u] = abi::cpu_to_le32(f2u(static_cast<float>(zs[i]) / 65535.0f));
        vb[i * 6u + 3u] = abi::cpu_to_le32(f2u(1.0f));
        vb[i * 6u + 4u] = abi::cpu_to_le32(cs[i]);
        vb[i * 6u + 5u] = 0u;
    }

    if (!gcn_ring_wait_space(d, 256u)) return false;
    gcn_emit_3d_state(d, dst_vram_off, pitch_px, z_vram_off, z_write,
                      0u, 0u, 0u, 0u, 0u, 0u, 0u, 0u, vb_mc, 3u * 24u, 24u);
    gcn_emit_draw(d, kVgtPrimTriList, 3u);
    return true;
}

bool gcn_hw_draw_tex_tri(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                         uint32_t z_vram_off, bool z_write,
                         uint32_t tex_vram_off, uint32_t tex_w, uint32_t tex_h,
                         int32_t x0, int32_t y0, int32_t z0, uint32_t rgb0, int32_t u0, int32_t v0, int32_t q0,
                         int32_t x1, int32_t y1, int32_t z1, uint32_t rgb1, int32_t u1, int32_t v1, int32_t q1,
                         int32_t x2, int32_t y2, int32_t z2, uint32_t rgb2, int32_t u2, int32_t v2, int32_t q2) {
    auto* d = reinterpret_cast<GcnDev*>(self);
    if (!d->ring_ready || pitch_px == 0u || tex_w == 0u || tex_h == 0u) return false;
    if (dst_vram_off >= d->base.vram_bytes || tex_vram_off >= d->base.vram_bytes) return false;
    if (z_vram_off != 0xFFFFFFFFu && z_vram_off >= d->base.vram_bytes) return false;

    const float inv_uv = 1.0f / 65536.0f;
    gcn_reserve_vb(d, 3u * 32u + 132096u);
    volatile uint32_t* vb = nullptr;
    const uint64_t vb_mc = gcn_alloc_vb(d, 3u * 32u, &vb);
    const int32_t xs[3] = {x0, x1, x2}, ys[3] = {y0, y1, y2}, zs[3] = {z0, z1, z2};
    const int32_t us[3] = {u0, u1, u2}, vs[3] = {v0, v1, v2}, qs[3] = {q0, q1, q2};
    const uint32_t cs[3] = {rgb0, rgb1, rgb2};
    for (uint32_t i = 0; i < 3u; ++i) {
        vb[i * 8u + 0u] = abi::cpu_to_le32(f2u(static_cast<float>(xs[i])));
        vb[i * 8u + 1u] = abi::cpu_to_le32(f2u(static_cast<float>(ys[i])));
        vb[i * 8u + 2u] = abi::cpu_to_le32(f2u(static_cast<float>(zs[i]) / 65535.0f));
        vb[i * 8u + 3u] = abi::cpu_to_le32(f2u((qs[i] != 0) ? (static_cast<float>(qs[i]) * inv_uv) : 1.0f));
        vb[i * 8u + 4u] = abi::cpu_to_le32(cs[i]);
        vb[i * 8u + 5u] = 0u;
        vb[i * 8u + 6u] = abi::cpu_to_le32(f2u(static_cast<float>(us[i]) * inv_uv));
        vb[i * 8u + 7u] = abi::cpu_to_le32(f2u(static_cast<float>(vs[i]) * inv_uv));
    }

    if (!gcn_ring_wait_space(d, 256u)) return false;
    gcn_emit_3d_state(d, dst_vram_off, pitch_px, z_vram_off, z_write,
                      1u, tex_vram_off, tex_w, tex_h, 0u, 0u, 0u, 0u, vb_mc, 3u * 32u, 32u);
    gcn_emit_draw(d, kVgtPrimTriList, 3u);
    return true;
}

bool gcn_hw_draw_tex_tris(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                          uint32_t z_vram_off, bool z_write,
                          uint32_t tex_vram_off, uint32_t tex_w, uint32_t tex_h,
                          const abi::GpuTexVertex3dZ* verts, uint32_t tri_count) {
    auto* d = reinterpret_cast<GcnDev*>(self);
    if (!d->ring_ready || !verts || tri_count == 0u || pitch_px == 0u || tex_w == 0u || tex_h == 0u) return false;
    if (dst_vram_off >= d->base.vram_bytes || tex_vram_off >= d->base.vram_bytes) return false;
    if (z_vram_off != 0xFFFFFFFFu && z_vram_off >= d->base.vram_bytes) return false;

    const float inv_uv = 1.0f / 65536.0f;
    const uint32_t max_batch = 512u;
    uint32_t done = 0u;
    while (done < tri_count) {
        const uint32_t batch = (tri_count - done > max_batch) ? max_batch : (tri_count - done);
        const uint32_t vcount = batch * 3u;
        gcn_reserve_vb(d, vcount * 32u + 132096u);
        volatile uint32_t* vb = nullptr;
        const uint64_t vb_mc = gcn_alloc_vb(d, vcount * 32u, &vb);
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
        if (!gcn_ring_wait_space(d, 256u)) return false;
        gcn_emit_3d_state(d, dst_vram_off, pitch_px, z_vram_off, z_write,
                          1u, tex_vram_off, tex_w, tex_h, 0u, 0u, 0u, 0u, vb_mc, vcount * 32u, 32u);
        gcn_emit_draw(d, kVgtPrimTriList, vcount);
        done += batch;
    }
    return true;
}

bool gcn_hw_draw_dual_tex_tris(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                               uint32_t z_vram_off, bool z_write,
                               uint32_t tex0_vram_off, uint32_t tex0_w, uint32_t tex0_h,
                               uint32_t tex1_vram_off, uint32_t tex1_w, uint32_t tex1_h,
                               uint32_t tex1_flags,
                               const abi::GpuDualTexVertex3dZ* verts, uint32_t tri_count) {
    auto* d = reinterpret_cast<GcnDev*>(self);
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
        gcn_reserve_vb(d, vcount * 40u + 264192u);
        volatile uint32_t* vb = nullptr;
        const uint64_t vb_mc = gcn_alloc_vb(d, vcount * 40u, &vb);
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
        if (!gcn_ring_wait_space(d, 256u)) return false;
        gcn_emit_3d_state(d, dst_vram_off, pitch_px, z_vram_off, z_write,
                          2u, tex0_vram_off, tex0_w, tex0_h,
                          tex1_vram_off, tex1_w, tex1_h, tex1_flags, vb_mc, vcount * 40u, 40u);
        gcn_emit_draw(d, kVgtPrimTriList, vcount);
        done += batch;
    }
    return true;
}

bool gcn_hw_draw_tex_tris_f(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                            uint32_t z_vram_off, bool z_write,
                            uint32_t tex_vram_off, uint32_t tex_w, uint32_t tex_h,
                            const abi::GpuWarpVtx1F* verts, uint32_t tri_count) {
    auto* d = reinterpret_cast<GcnDev*>(self);
    if (!d->ring_ready || !verts || tri_count == 0u || pitch_px == 0u || tex_w == 0u || tex_h == 0u) return false;
    if (dst_vram_off >= d->base.vram_bytes || tex_vram_off >= d->base.vram_bytes) return false;
    if (z_vram_off != 0xFFFFFFFFu && z_vram_off >= d->base.vram_bytes) return false;

    const uint32_t max_batch = 512u;
    uint32_t done = 0u;
    while (done < tri_count) {
        const uint32_t batch = (tri_count - done > max_batch) ? max_batch : (tri_count - done);
        const uint32_t vcount = batch * 3u;
        const uint32_t total_dw = vcount * 8u;
        gcn_reserve_vb(d, total_dw * 4u + 132096u);
        volatile uint32_t* vb = nullptr;
        const uint64_t vb_mc = gcn_alloc_vb(d, total_dw * 4u, &vb);
        const auto* src = reinterpret_cast<const uint32_t*>(verts + done * 3u);
        gcn_copy_vb_dwords(vb, src, total_dw);

        if (!gcn_ring_wait_space(d, 256u)) return false;
        gcn_emit_3d_state(d, dst_vram_off, pitch_px, z_vram_off, z_write,
                          1u, tex_vram_off, tex_w, tex_h, 0u, 0u, 0u, 0u, vb_mc, total_dw * 4u, 32u);
        gcn_emit_draw(d, kVgtPrimTriList, vcount);
        done += batch;
    }
    return true;
}

bool gcn_hw_draw_dual_tex_tris_f(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                                 uint32_t z_vram_off, bool z_write,
                                 uint32_t tex0_vram_off, uint32_t tex0_w, uint32_t tex0_h,
                                 uint32_t tex1_vram_off, uint32_t tex1_w, uint32_t tex1_h,
                                 uint32_t tex1_flags,
                                 const abi::GpuWarpVtx2F* verts, uint32_t tri_count) {
    auto* d = reinterpret_cast<GcnDev*>(self);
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
        gcn_reserve_vb(d, total_dw * 4u + 264192u);
        volatile uint32_t* vb = nullptr;
        const uint64_t vb_mc = gcn_alloc_vb(d, total_dw * 4u, &vb);
        const auto* src = reinterpret_cast<const uint32_t*>(verts + done * 3u);
        gcn_copy_vb_dwords(vb, src, total_dw);

        if (!gcn_ring_wait_space(d, 256u)) return false;
        gcn_emit_3d_state(d, dst_vram_off, pitch_px, z_vram_off, z_write,
                          2u, tex0_vram_off, tex0_w, tex0_h,
                          tex1_vram_off, tex1_w, tex1_h, tex1_flags, vb_mc, total_dw * 4u, 40u);
        gcn_emit_draw(d, kVgtPrimTriList, vcount);
        done += batch;
    }
    return true;
}

bool gcn_hw_upload_tex(FbDev* self, uint32_t tex_vram_off, uint32_t tex_w, uint32_t tex_h,
                       uint32_t x, uint32_t y, uint32_t w, uint32_t h,
                       const uint32_t* pixels) {
    auto* d = reinterpret_cast<GcnDev*>(self);
    if (!upload_tex_linear(d->base.pixels, d->base.vram_bytes, tex_vram_off, tex_w, tex_h,
                           x, y, w, h, pixels)) {
        return false;
    }
    d->tc_dirty = true;
    return true;
}

bool gcn_hw_upload_tex16(FbDev* self, uint32_t tex_vram_off, uint32_t tex_stride, uint32_t tex_h,
                         uint32_t x, uint32_t y, uint32_t w, uint32_t h,
                         const uint16_t* pixels) {
    auto* d = reinterpret_cast<GcnDev*>(self);
    if (!d->base.pixels || !pixels || w == 0u || h == 0u || tex_stride == 0u) return false;
    if (x > tex_stride || w > tex_stride - x || y > tex_h || h > tex_h - y) return false;
    const uint64_t end_bytes = static_cast<uint64_t>(tex_vram_off) +
                               static_cast<uint64_t>(y + h) * tex_stride * 2u;
    if (end_bytes > d->base.vram_bytes) return false;
    auto* base16 = reinterpret_cast<volatile uint16_t*>(
        reinterpret_cast<volatile uint8_t*>(d->base.pixels) + tex_vram_off);
    for (uint32_t row = 0u; row < h; ++row) {
        volatile uint16_t* drow = base16 + static_cast<size_t>(y + row) * tex_stride + x;
        const uint16_t* srow = pixels + static_cast<size_t>(row) * w;
        for (uint32_t col = 0u; col < w; ++col) {
            drow[col] = srow[col];
        }
    }
    d->tc_dirty = true;
    return true;
}

// --- TGSI Fragment Shader -> GCN ISA Compiler ---
// VGPR layout: IN[0]=V4..7 (COLOR), IN[1]=V12..15 (UV0), IN[2]=V16..19 (UV1), IN[3]=V8..11 (SPEC),
//              TEMP[0..7]=V20..51, OUT[0]=V52..55.
bool gcn_map_tgsi_vgpr(const TgsiReg& reg, uint8_t* out_base) {
    switch (reg.file) {
        case TgsiRegFile::kOut:  *out_base = 52u; return true;
        case TgsiRegFile::kTemp: *out_base = static_cast<uint8_t>(20u + ((reg.idx & 7u) * 4u)); return true;
        case TgsiRegFile::kIn:
            if (reg.idx == 0u)      *out_base = 4u;
            else if (reg.idx == 1u) *out_base = 12u;
            else if (reg.idx == 2u) *out_base = 16u;
            else                    *out_base = 8u;
            return true;
        default: return false;
    }
}

bool gcn_hw_create_shader(FbDev* self, uint32_t shader_id, uint32_t stage,
                          const char* tgsi, size_t len) {
    auto* d = reinterpret_cast<GcnDev*>(self);
    if (stage != 1u || shader_id == 0u || !tgsi || len == 0u || d->shader_va == 0) return false;

    // Pre-pass: parse IMM[n] FLT32 {0x..., 0x..., 0x..., 0x...} declarations and check TEX usage
    uint32_t imm_vals[8][4]{};
    bool uses_tex = false;
    {
        size_t pos = 0u;
        while (pos < len) {
            size_t nl = pos;
            while (nl < len && tgsi[nl] != '\n') ++nl;
            const char* ln = tgsi + pos;
            const size_t ll = nl - pos;
            pos = (nl < len) ? (nl + 1u) : len;
            if (ll >= 4u && ln[0] == 'I' && ln[1] == 'M' && ln[2] == 'M' && ln[3] == '[') {
                size_t k = 4u;
                uint32_t idx = 0u;
                while (k < ll && ln[k] >= '0' && ln[k] <= '9') {
                    idx = idx * 10u + static_cast<uint32_t>(ln[k++] - '0');
                }
                while (k < ll && ln[k] != '{') ++k;
                if (k < ll && ln[k] == '{' && idx < 8u) {
                    ++k;
                    for (uint32_t c = 0u; c < 4u && k < ll; ++c) {
                        while (k < ll && (ln[k] == ' ' || ln[k] == ',' || ln[k] == '\t')) ++k;
                        if (k + 2u <= ll && ln[k] == '0' && (ln[k + 1u] == 'x' || ln[k + 1u] == 'X')) {
                            k += 2u;
                            uint32_t v = 0u;
                            while (k < ll) {
                                const char ch = ln[k];
                                if (ch >= '0' && ch <= '9') v = (v << 4) | static_cast<uint32_t>(ch - '0');
                                else if (ch >= 'a' && ch <= 'f') v = (v << 4) | static_cast<uint32_t>(ch - 'a' + 10);
                                else if (ch >= 'A' && ch <= 'F') v = (v << 4) | static_cast<uint32_t>(ch - 'A' + 10);
                                else break;
                                ++k;
                            }
                            imm_vals[idx][c] = v;
                        }
                    }
                }
            } else {
                TgsiInsn chk{};
                if (tgsi_parse_line(ln, ll, &chk) && chk.op == TgsiOp::kTex) uses_tex = true;
            }
        }
    }

    GcnShaderProg p{};
    p.gen = d->gen;
    p.s_mov_b32(124u, 6u); // M0 = s6 (SPI prim_mask after 6 user SGPRs)
    p.s_wqm_b64(126u, 126u);
    if (uses_tex) {
        p.s_load_dwords(3u, 8u, 0u, 0u);  // s_load_dwordx8 T#0 into s[8:15]
        p.s_load_dwords(2u, 16u, 0u, 8u); // s_load_dwordx4 S#0 into s[16:19]
    }
    p.v_interp_attr4(4u,  0u, 0u, 1u); // IN[0]: COLOR
    p.v_interp_attr4(8u,  1u, 0u, 1u); // IN[3]: SPEC
    p.v_interp_attr4(12u, 2u, 0u, 1u); // IN[1]: UV0
    p.v_interp_attr4(16u, 3u, 0u, 1u); // IN[2]: UV1
    if (uses_tex) p.s_waitcnt(15u, 7u, 0u);

    auto load_src = [&](const TgsiReg& reg, uint8_t scratch, uint8_t* out_base) -> bool {
        if (reg.file == TgsiRegFile::kImm) {
            const uint32_t ii = reg.idx & 7u;
            for (uint8_t c = 0u; c < 4u; ++c) {
                p.v_mov_b32(scratch + c, 255u);
                p.emit(imm_vals[ii][c]);
            }
            *out_base = scratch;
            return true;
        }
        return gcn_map_tgsi_vgpr(reg, out_base);
    };

    size_t pos = 0;
    uint32_t emitted = 0u;
    while (pos < len && p.count + 24u < kShPsTgsiStride / 4u) {
        size_t nl = pos;
        while (nl < len && tgsi[nl] != '\n') ++nl;
        TgsiInsn ins{};
        const bool ok = tgsi_parse_line(tgsi + pos, nl - pos, &ins);
        pos = (nl < len) ? (nl + 1u) : len;
        if (!ok) continue;

        if (ins.op == TgsiOp::kTex && ins.num_ops >= 3u) {
            uint8_t dst = 0, coord = 0;
            if (gcn_map_tgsi_vgpr(ins.ops[0], &dst) && load_src(ins.ops[1], 56u, &coord)) {
                p.mimg_sample(dst, coord, 8u, 16u, 0xFu);
                p.s_waitcnt(0u, 7u, 15u);
                ++emitted;
            }
            continue;
        }

        if (ins.op == TgsiOp::kMad && ins.num_ops >= 4u) {
            uint8_t dst = 0, s0 = 0, s1 = 0, s2 = 0;
            if (gcn_map_tgsi_vgpr(ins.ops[0], &dst) && load_src(ins.ops[1], 56u, &s0) &&
                load_src(ins.ops[2], 60u, &s1) && load_src(ins.ops[3], 56u, &s2)) {
                for (uint8_t c = 0; c < 4u; ++c) {
                    if (((ins.ops[0].mask >> c) & 1u) == 0u) continue;
                    p.v_mov_b32(dst + c, 256u + s2 + ins.ops[3].swiz[c]);
                    p.v_mac_f32(dst + c, 256u + s0 + ins.ops[1].swiz[c], s1 + ins.ops[2].swiz[c]);
                }
                ++emitted;
            }
            continue;
        }

        if ((ins.op == TgsiOp::kDp3 || ins.op == TgsiOp::kDp4) && ins.num_ops >= 3u) {
            uint8_t dst = 0, s0 = 0, s1 = 0;
            if (gcn_map_tgsi_vgpr(ins.ops[0], &dst) && load_src(ins.ops[1], 56u, &s0) &&
                load_src(ins.ops[2], 60u, &s1)) {
                const uint8_t acc = 56u;
                p.v_mul_f32(acc, 256u + s0 + ins.ops[1].swiz[0], s1 + ins.ops[2].swiz[0]);
                p.v_mac_f32(acc, 256u + s0 + ins.ops[1].swiz[1], s1 + ins.ops[2].swiz[1]);
                p.v_mac_f32(acc, 256u + s0 + ins.ops[1].swiz[2], s1 + ins.ops[2].swiz[2]);
                if (ins.op == TgsiOp::kDp4) {
                    p.v_mac_f32(acc, 256u + s0 + ins.ops[1].swiz[3], s1 + ins.ops[2].swiz[3]);
                }
                for (uint8_t c = 0; c < 4u; ++c) {
                    if (((ins.ops[0].mask >> c) & 1u) != 0u) p.v_mov_b32(dst + c, 256u + acc);
                }
                ++emitted;
            }
            continue;
        }

        if (ins.num_ops >= 2u) {
            uint8_t dst = 0, s0 = 0, s1 = 0;
            if (!gcn_map_tgsi_vgpr(ins.ops[0], &dst) || !load_src(ins.ops[1], 56u, &s0)) continue;
            const bool has_s1 = (ins.num_ops >= 3u && load_src(ins.ops[2], 60u, &s1));
            for (uint8_t c = 0; c < 4u; ++c) {
                if (((ins.ops[0].mask >> c) & 1u) == 0u) continue;
                const uint16_t r0 = static_cast<uint16_t>(256u + s0 + ins.ops[1].swiz[c]);
                const uint8_t  r1 = has_s1 ? static_cast<uint8_t>(s1 + ins.ops[2].swiz[c]) : 0u;
                switch (ins.op) {
                    case TgsiOp::kMov: p.v_mov_b32(dst + c, r0); break;
                    case TgsiOp::kAdd: if (has_s1) p.v_add_f32(dst + c, r0, r1); break;
                    case TgsiOp::kSub: if (has_s1) p.v_sub_f32(dst + c, r0, r1); break;
                    case TgsiOp::kMul: if (has_s1) p.v_mul_f32(dst + c, r0, r1); break;
                    case TgsiOp::kMax: if (has_s1) p.v_max_f32(dst + c, r0, r1); break;
                    case TgsiOp::kMin: if (has_s1) p.v_min_f32(dst + c, r0, r1); break;
                    case TgsiOp::kRcp: p.v_rcp_f32(dst + c, r0); break;
                    case TgsiOp::kRsq: p.v_rsq_f32(dst + c, r0); break;
                    default: break;
                }
            }
            ++emitted;
        }
    }

    if (emitted == 0u) return false;
    p.exp_mrt0_fp16(52u, 53u, 54u, 55u);
    p.s_endpgm();

    size_t slot = kMaxGcnShaders;
    for (size_t i = 0; i < kMaxGcnShaders; ++i) {
        if (d->shader_valid[i] && d->shader_ids[i] == shader_id) { slot = i; break; }
        if (!d->shader_valid[i] && slot == kMaxGcnShaders) slot = i;
    }
    if (slot >= kMaxGcnShaders) slot = 0u;
    d->shader_valid[slot] = true;
    d->shader_ids[slot] = shader_id;
    if (d->shader_valid[slot]) gcn_wait_idle(&d->base);
    if (!p.upload(d, kShPsTgsiBase + static_cast<uint32_t>(slot) * kShPsTgsiStride, kShPsTgsiStride)) {
        d->shader_valid[slot] = false;
        return false;
    }
    d->state_dirty = true;
    return true;
}

bool gcn_hw_bind_shader(FbDev* self, uint32_t stage, uint32_t shader_id) {
    auto* d = reinterpret_cast<GcnDev*>(self);
    if (stage != 1u) return false;
    d->bound_fs_id = shader_id;
    d->state_dirty = true;
    return true;
}

const char* gcn_chip_name(uint16_t did, GcnGen* out_gen) {
    if (did >= 0x6780u && did <= 0x679Fu) { *out_gen = GcnGen::kSi;  return "amd-tahiti"; }
    if (did >= 0x6800u && did <= 0x681Fu) { *out_gen = GcnGen::kSi;  return "amd-pitcairn"; }
    if (did >= 0x6820u && did <= 0x683Fu) { *out_gen = GcnGen::kSi;  return "amd-verde"; }
    if (did >= 0x6600u && did <= 0x663Fu) { *out_gen = GcnGen::kSi;  return "amd-oland"; }
    if (did >= 0x6660u && did <= 0x666Fu) { *out_gen = GcnGen::kSi;  return "amd-hainan"; }
    if (did >= 0x6640u && did <= 0x665Fu) { *out_gen = GcnGen::kCik; return "amd-bonaire"; }
    if (did >= 0x67A0u && did <= 0x67BFu) { *out_gen = GcnGen::kCik; return "amd-hawaii"; }
    if (did >= 0x9830u && did <= 0x983Fu) { *out_gen = GcnGen::kCik; return "amd-kabini"; }
    if (did >= 0x1304u && did <= 0x131Du) { *out_gen = GcnGen::kCik; return "amd-kaveri"; }
    if (did >= 0x9850u && did <= 0x985Fu) { *out_gen = GcnGen::kCik; return "amd-mullins"; }
    if (did >= 0x6900u && did <= 0x691Fu) { *out_gen = GcnGen::kVi;  return "amd-topaz"; }
    if (did >= 0x6920u && did <= 0x693Fu) { *out_gen = GcnGen::kVi;  return "amd-tonga"; }
    if (did == 0x7300u)                   { *out_gen = GcnGen::kVi;  return "amd-fiji"; }
    if (did >= 0x67C0u && did <= 0x67DFu) { *out_gen = GcnGen::kVi;  return "amd-polaris10"; }
    if (did >= 0x67E0u && did <= 0x67FFu) { *out_gen = GcnGen::kVi;  return "amd-polaris11"; }
    if (did >= 0x6980u && did <= 0x699Fu) { *out_gen = GcnGen::kVi;  return "amd-polaris12"; }
    if (did >= 0x9870u && did <= 0x987Fu) { *out_gen = GcnGen::kVi;  return "amd-carrizo"; }
    if (did == 0x98E4u)                   { *out_gen = GcnGen::kVi;  return "amd-stoney"; }
    *out_gen = GcnGen::kCik;
    return "amd-gcn";
}

} // namespace fb::gcn
