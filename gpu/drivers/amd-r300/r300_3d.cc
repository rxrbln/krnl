// amd-r300: r300_3d
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "r300_internal.h"

namespace fb::r300 {


void r300_emit_static_3d(R300Dev* d) {
    if (d->static_inited) return;
    r300_emit_reg(d, kRegGbTileConfig, 0u); // Linear surfaces
    r300_emit_reg(d, kRegVapCntlStatus, kVapTclBypass);
    r300_emit_reg(d, kRegVapCntl, (10u << 0) | (5u << 4) | (5u << 8) | (12u << 18));
    r300_emit_reg(d, kRegVapClipCntl, 1u << 16); // CLIP_DISABLE
    // Screen-space XY, Z, 1/W directly from vertices (no viewport scale/offset)
    r300_emit_reg(d, kRegVapVteCntl, (1u << 8) | (1u << 9) | (1u << 10));
    r300_emit_reg(d, kRegVapVportXscale,  f2u(1.0f));
    r300_emit_reg(d, kRegVapVportXoffset, f2u(0.0f));
    r300_emit_reg(d, kRegVapVportYscale,  f2u(1.0f));
    r300_emit_reg(d, kRegVapVportYoffset, f2u(0.0f));
    r300_emit_reg(d, kRegVapVportZscale,  f2u(1.0f));
    r300_emit_reg(d, kRegVapVportZoffset, f2u(0.0f));

    r300_emit_reg(d, kRegGaRoundMode, 0u);
    r300_emit_reg(d, kRegSuVtxCntl, 1u << 0); // PIX_CENTER_OGL
    r300_emit_reg(d, kRegSuPolyOffsetEn, 0u);
    r300_emit_reg(d, kRegSuCullMode, 0u);
    r300_emit_reg(d, kRegScClipRule, 0xAAAAu);
    r300_emit_reg(d, kRegScClip0A, 0u);
    r300_emit_reg(d, kRegScClip0B, (0x1FFFu << 13) | 0x1FFFu);

    r300_emit_reg(d, kRegRb3dCctl, 1u << 10); // INDEPENDENT_COLORFORMAT_ENABLE
    r300_emit_reg(d, kRegRb3dColorChanMask, 0x0Fu);
    r300_emit_reg(d, kRegRb3dRopCntl, 0u);
    d->static_inited = true;
}

void r300_emit_tex_unit(R300Dev* d, uint32_t unit, uint32_t tex_vram_off,
                        uint32_t tex_w, uint32_t tex_h,
                        bool linear, bool clamp_u, bool clamp_v,
                        bool mirror_u, bool mirror_v, bool mipmap) {
    const uint32_t u = unit & 1u;
    auto wrap_mode = [](bool clamp, bool mirror) -> uint32_t {
        if (clamp)  return 2u; // CLAMP_TO_EDGE
        if (mirror) return 1u; // MIRROR
        return 0u;             // REPEAT
    };
    const uint32_t filt = linear ? 2u : 1u; // 1=NEAREST, 2=LINEAR
    const uint32_t mipf = mipmap ? (linear ? 2u : 1u) : 0u;
    const uint32_t filter0 = (wrap_mode(clamp_u, mirror_u) << 0) |
                             (wrap_mode(clamp_v, mirror_v) << 3) |
                             (2u << 6) |
                             (filt << 9) | (filt << 11) | (mipf << 13) |
                             (u << 25);

    const uint32_t max_mip = (mipmap && d->tex_meta[u].mip_levels > 1u)
                                 ? static_cast<uint32_t>(d->tex_meta[u].mip_levels - 1u) : 0u;
    const uint32_t fmt0 = ((tex_w - 1u) & 0x7FFu) |
                          (((tex_h - 1u) & 0x7FFu) << 11) |
                          ((max_mip & 0xFu) << 26) |
                          (1u << 31); // TXPITCH_EN

    uint32_t hw_fmt = 0x0Cu; // A8R8G8B8
    switch (d->tex_meta[u].fmt) {
        case 1u: hw_fmt = 0x04u; break; // R5G6B5
        case 2u: hw_fmt = 0x05u; break; // A4R4G4B4
        case 3u: hw_fmt = 0x06u; break; // A1R5G5B5
        default: hw_fmt = 0x0Cu; break; // A8R8G8B8
    }
    const uint32_t swiz = (d->tex_meta[u].fmt == 0u)
                              ? ((2u << 12) | (1u << 15) | (0u << 18) | (3u << 21))
                              : ((0u << 12) | (1u << 15) | (2u << 18) | (3u << 21));
    const uint32_t fmt1 = (hw_fmt & 0x1Fu) | swiz;
    const uint32_t fmt2 = (tex_w - 1u) & 0x3FFFu;
    const uint32_t off  = (d->mc_fb_base + tex_vram_off) & ~0x1Fu;

    r300_set_cached(d, d->last_tx_filter0[u], kRegTxFilter0Base + u * 4u, filter0);
    r300_emit_reg(d, kRegTxFilter1Base + u * 4u, 0u);
    r300_set_cached(d, d->last_tx_format0[u], kRegTxFormat0Base + u * 4u, fmt0);
    r300_set_cached(d, d->last_tx_format1[u], kRegTxFormat1Base + u * 4u, fmt1);
    r300_set_cached(d, d->last_tx_format2[u], kRegTxFormat2Base + u * 4u, fmt2);
    r300_set_cached(d, d->last_tx_offset[u],  kRegTxOffsetBase  + u * 4u, off);
}

void r300_emit_rs_and_vap(R300Dev* d, uint32_t tex_count, bool has_color1) {
    const uint32_t vtx_key = (tex_count & 3u) | (has_color1 ? 4u : 0u);
    if (!d->state_dirty && d->last_vtx_key == vtx_key) return;
    d->last_vtx_key = vtx_key;

    // Vertex dwords: XYZW (4) + Color0 (1) + Color1 (1 if has_color1) + UV0 (2) + UV1 (2)
    const uint32_t vtx_dw = 5u + (has_color1 ? 1u : 0u) + tex_count * 2u;
    const uint32_t out_fmt0 = (1u << 0) | (1u << 1) | (has_color1 ? (1u << 2) : 0u) | (1u << 24);
    const uint32_t out_fmt1 = ((tex_count >= 1u) ? 2u : 0u) | ((tex_count >= 2u) ? (2u << 3) : 0u);

    r300_emit_reg(d, kRegVapVtxSize, vtx_dw);
    r300_emit_reg(d, kRegVapOutVtxFmt0, out_fmt0);
    r300_emit_reg(d, kRegVapOutVtxFmt1, out_fmt1);
    r300_emit_reg(d, kRegVapInputCntl0, (1u << 0) | (1u << 1) | (1u << 2) | (has_color1 ? (1u << 3) : 0u));
    r300_emit_reg(d, kRegVapInputCntl1, ((tex_count >= 1u) ? 1u : 0u) | ((tex_count >= 2u) ? 2u : 0u));
    r300_emit_reg(d, kRegVapInputRoute0_0, 0x03020100u);
    r300_emit_reg(d, kRegVapInputRoute1_0, 0x0000F688u);

    // RS Interpolator routing:
    // Color0 -> R0, Color1 -> R1 (if present), Tex0 -> R2, Tex1 -> R3
    const uint32_t it_cnt = tex_count * 2u;
    const uint32_t ic_cnt = has_color1 ? 2u : 1u;
    const uint32_t rs_inst_cnt = (tex_count > ic_cnt) ? tex_count : ic_cnt;

    r300_emit_reg(d, kRegRsCount, (it_cnt & 0x7Fu) | ((ic_cnt & 0xFu) << 7) | (1u << 18));
    r300_emit_reg(d, kRegRsInstCount, ((rs_inst_cnt - 1u) & 0xFu));

    const uintptr_t ip_base   = d->is_r500 ? kRegR500RsIp0   : kRegR300RsIp0;
    const uintptr_t inst_base = d->is_r500 ? kRegR500RsInst0 : kRegR300RsInst0;

    for (uint32_t i = 0; i < rs_inst_cnt; ++i) {
        const uint32_t tex_addr = 2u + i;
        const uint32_t col_addr = i;
        const bool do_tex = (i < tex_count);
        const bool do_col = (i < ic_cnt);
        // RS_IP: route texcoord pairs (S, T, 0, 1)
        const uint32_t ip = ((i * 2u) << 0) | ((i * 2u + 1u) << 6) | (63u << 12) | (63u << 18);
        const uint32_t inst = (i << 0) |
                              (do_tex ? ((1u << 4) | ((tex_addr & 0x1Fu) << 6)) : 0u) |
                              (do_col ? ((1u << 12) | ((col_addr & 0x1Fu) << 18) | (i << 14)) : 0u);
        r300_emit_reg(d, ip_base + i * 4u, ip);
        r300_emit_reg(d, inst_base + i * 4u, inst);
    }
}

void r300_emit_3d_state(R300Dev* d, uint32_t dst_vram_off, uint32_t pitch_px,
                        uint32_t z_vram_off, bool z_write,
                        uint32_t tex_count,
                        uint32_t tex0_off, uint32_t tex0_w, uint32_t tex0_h,
                        uint32_t tex1_off, uint32_t tex1_w, uint32_t tex1_h,
                        uint32_t tex1_flags, bool has_color1) {
    r300_sync_2d_to_3d(d);
    r300_emit_static_3d(d);

    const uint32_t sf = d->state_flags;
    const uint32_t fb_h = (d->base.height > 0u) ? d->base.height : 768u;

    // Color target
    const uint32_t col_off   = (d->mc_fb_base + dst_vram_off) & ~0x1Fu;
    const uint32_t col_pitch = (pitch_px & 0x3FFEu) | (6u << 21); // ARGB8888 linear
    r300_set_cached(d, d->last_dst_off,   kRegRb3dColorOffset0, col_off);
    r300_set_cached(d, d->last_dst_pitch, kRegRb3dColorPitch0,  col_pitch);

    // Depth & Stencil
    const bool has_z = (z_vram_off != 0xFFFFFFFFu && z_vram_off < d->base.vram_bytes);
    const bool z_en  = has_z && ((sf & abi::k3dStateDepthTest) != 0u);
    const bool z_wr  = has_z && (z_write || ((sf & abi::k3dStateDepthWrite) != 0u));
    const bool st_en = has_z && d->z_is_24s8 && ((sf & abi::k3dStateStencilTest) != 0u);

    if (has_z) {
        const uint32_t z_off = (d->mc_fb_base + z_vram_off) & ~0x1Fu;
        const uint32_t z_pitch = pitch_px & 0x3FFCu;
        const uint32_t z_fmt = d->z_is_24s8 ? 2u : 0u;
        r300_set_cached(d, d->last_z_off,   kRegZbDepthOffset, z_off);
        r300_set_cached(d, d->last_z_pitch, kRegZbDepthPitch,  z_pitch);
        r300_set_cached(d, d->last_z_fmt,   kRegZbFormat,      z_fmt);
    }

    const uint32_t zb_cntl = (st_en ? 1u : 0u) | (z_en ? 2u : 0u) | (z_wr ? 4u : 0u);
    const uint32_t zstencil = (r300_depth_func(sf) << 0) |
                              (r300_map_cmp(d->stencil_func) << 3) |
                              ((d->stencil_sfail & 7u) << 6) |
                              ((d->stencil_zpass & 7u) << 9) |
                              ((d->stencil_zfail & 7u) << 12);
    const uint32_t sref = static_cast<uint32_t>(d->stencil_ref) |
                          (static_cast<uint32_t>(d->stencil_mask) << 8) |
                          (static_cast<uint32_t>(d->stencil_writemask) << 16);

    r300_set_cached(d, d->last_zb_cntl,    kRegZbCntl,          zb_cntl);
    r300_set_cached(d, d->last_zstencil,   kRegZbZStencilCntl,  zstencil);
    r300_set_cached(d, d->last_stencilref, kRegZbStencilRefMask, sref);

    // Alpha Blending
    const bool blend_en = (sf & abi::k3dStateBlend) != 0u;
    uint32_t sb = kBlendSrcAlpha, db = kBlendOneMinusSrcAlpha;
    if (sf & abi::k3dStateBlendAdd)         { sb = kBlendOne; db = kBlendOne; }
    else if (sf & abi::k3dStateBlendMul2x)  { sb = kBlendDstColor; db = kBlendSrcColor; }
    else if (sf & abi::k3dStateBlendMul)    { sb = kBlendDstColor; db = kBlendZero; }
    else if (sf & abi::k3dStateBlendSrcCol) { sb = kBlendOneMinusDstColor; db = kBlendOneMinusSrcColor; }
    else if (sf & abi::k3dStateBlendDstA)   { sb = kBlendDstAlpha; db = kBlendOneMinusDstAlpha; }

    const uint32_t blend = (blend_en ? 1u : 0u) | (sb << 16) | (db << 24);
    const uint32_t ablend = (sb << 16) | (db << 24);
    r300_set_cached(d, d->last_blend,  kRegRb3dBlendCntl,  blend);
    r300_set_cached(d, d->last_ablend, kRegRb3dABlendCntl, ablend);

    // Scissor
    uint32_t x0 = 0u, y0 = 0u, x1 = (pitch_px > 0u) ? (pitch_px - 1u) : 0u, y1 = fb_h - 1u;
    if ((sf & abi::k3dStateScissor) != 0u && d->sc_w > 0u && d->sc_h > 0u) {
        x0 = d->sc_x;
        y0 = d->sc_y;
        x1 = d->sc_x + d->sc_w - 1u;
        y1 = d->sc_y + d->sc_h - 1u;
    }
    const uint32_t sc0 = (x0 & 0x1FFFu) | ((y0 & 0x1FFFu) << 13);
    const uint32_t sc1 = (x1 & 0x1FFFu) | ((y1 & 0x1FFFu) << 13);
    r300_set_cached(d, d->last_sc0, kRegScScissor0, sc0);
    r300_set_cached(d, d->last_sc1, kRegScScissor1, sc1);

    // Alpha Test & Linear Fog
    const bool atest = (sf & abi::k3dStateAlphaTest) != 0u;
    const uint32_t fg_alpha = static_cast<uint32_t>(d->alpha_ref) |
                              (r300_map_cmp(d->alpha_func) << 8) |
                              (atest ? (1u << 11) : 0u);
    r300_set_cached(d, d->last_alpha, kRegFgAlphaFunc, fg_alpha);

    const uint32_t fg_blend = d->fog_enabled ? 1u : 0u;
    r300_set_cached(d, d->last_fog_blend, kRegFgFogBlend, fg_blend);
    if (d->fog_enabled && (d->state_dirty || d->last_fog_rgb != d->fog_rgb)) {
        d->last_fog_rgb = d->fog_rgb;
        r300_emit_reg(d, kRegFgFogColorR, ((d->fog_rgb >> 16) & 0xFFu) << 2);
        r300_emit_reg(d, kRegFgFogColorG, ((d->fog_rgb >> 8)  & 0xFFu) << 2);
        r300_emit_reg(d, kRegFgFogColorB, (d->fog_rgb         & 0xFFu) << 2);
    }

    // Textures
    const uint32_t tx_en = (tex_count == 2u) ? 3u : ((tex_count == 1u) ? 1u : 0u);
    r300_set_cached(d, d->last_tx_enable, kRegTxEnable, tx_en);
    if (tex_count >= 1u) {
        r300_emit_tex_unit(d, 0u, tex0_off, tex0_w, tex0_h,
                           (sf & abi::k3dStateTexFilterLin) != 0u,
                           (sf & abi::k3dStateTexClampU)    != 0u,
                           (sf & abi::k3dStateTexClampV)    != 0u,
                           (sf & abi::k3dStateTexMirrorU)   != 0u,
                           (sf & abi::k3dStateTexMirrorV)   != 0u,
                           (sf & abi::k3dStateTexMipmap)    != 0u);
    }
    if (tex_count >= 2u) {
        r300_emit_tex_unit(d, 1u, tex1_off, tex1_w, tex1_h,
                           (tex1_flags & abi::kDualTex1FilterLin) != 0u,
                           (tex1_flags & abi::kDualTex1ClampU)    != 0u,
                           (tex1_flags & abi::kDualTex1ClampV)    != 0u,
                           false, false,
                           (tex1_flags & abi::kDualTex1Mipmap)    != 0u);
    }

    // VAP & RS interpolators
    r300_emit_rs_and_vap(d, tex_count, has_color1);

    // Fragment Shader (custom TGSI or fixed-function US program)
    const uint32_t sh_key = (d->bound_fs_id != 0u)
                                ? (0x80000000u | (d->bound_fs_id & 0x7FFFFFFFu))
                                : ((tex_count & 3u) |
                                   (((sf & abi::k3dStateColorSum) ? 1u : 0u) << 2) |
                                   (((sf & abi::k3dStateTexMod2x) ? 1u : 0u) << 3) |
                                   (((sf & abi::k3dStateTexAdd)   ? 1u : 0u) << 4) |
                                   ((tex1_flags & 7u) << 5));

    if (d->state_dirty || d->last_shader_key != sh_key) {
        d->last_shader_key = sh_key;
        const R300ShaderSlot* custom = nullptr;
        if (d->bound_fs_id != 0u) {
            for (size_t i = 0; i < kMaxCustomShaders; ++i) {
                if (d->shaders[i].valid && d->shaders[i].id == d->bound_fs_id) {
                    custom = &d->shaders[i];
                    break;
                }
            }
        }
        if (custom) {
            if (d->is_r500) r300_emit_r500_us(d, custom->r500);
            else r300_emit_r300_us(d, custom->r300);
        } else if (d->is_r500) {
            R500UsProgram p{};
            r500_us::build_fixed_func(p, tex_count, sf, tex1_flags);
            r300_emit_r500_us(d, p);
        } else {
            R300UsProgram p{};
            r300_us::build_fixed_func(p, tex_count, sf, tex1_flags);
            r300_emit_r300_us(d, p);
        }
    }

    d->state_dirty = false;
    d->cp_3d_dirty = true;
}

// --- 3D_DRAW_IMMD_2 Submission ---
void r300_begin_draw_immd2(R300Dev* d, uint32_t vcount, uint32_t vtx_dwords) {
    const uint32_t total_payload = 1u + vcount * vtx_dwords;
    const uint32_t vf_cntl = kVfPrimTriList | kVfPrimWalkRing | kVfRadeonMode | (vcount << 16);
    if (d->cp_enabled) {
        r300_cp_reserve(d, total_payload + 1u);
        if (d->cp_enabled) {
            r300_cp_push(d, pm4_type3(kPm4DrawImmd2, total_payload));
            r300_cp_push(d, vf_cntl);
            return;
        }
    }
    r300_wait_fifo(d, 2u);
    w32(d, kRegVapVfCntl, vf_cntl);
}

// --- 3D Triangle Drawing Hooks ---
bool r300_hw_draw_gouraud_tri(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                              uint32_t z_vram_off, bool z_write,
                              int32_t x0, int32_t y0, int32_t z0, uint32_t rgb0,
                              int32_t x1, int32_t y1, int32_t z1, uint32_t rgb1,
                              int32_t x2, int32_t y2, int32_t z2, uint32_t rgb2) {
    auto* d = reinterpret_cast<R300Dev*>(self);
    if (pitch_px == 0u || dst_vram_off >= d->base.vram_bytes) return false;
    if (z_vram_off != 0xFFFFFFFFu && z_vram_off >= d->base.vram_bytes) return false;

    const bool has_c1 = d->fog_enabled || ((d->state_flags & abi::k3dStateColorSum) != 0u);
    r300_emit_3d_state(d, dst_vram_off, pitch_px, z_vram_off, z_write,
                       0u, 0u, 0u, 0u, 0u, 0u, 0u, 0u, has_c1);

    const uint32_t vdw = has_c1 ? 6u : 5u;
    r300_begin_draw_immd2(d, 3u, vdw);
    const int32_t xs[3] = {x0, x1, x2}, ys[3] = {y0, y1, y2}, zs[3] = {z0, z1, z2};
    const uint32_t cs[3] = {rgb0, rgb1, rgb2};
    for (uint32_t i = 0; i < 3u; ++i) {
        r300_push_vtx_dw(d, f2u(static_cast<float>(xs[i])));
        r300_push_vtx_dw(d, f2u(static_cast<float>(ys[i])));
        r300_push_vtx_dw(d, f2u(static_cast<float>(zs[i]) / 65535.0f));
        r300_push_vtx_dw(d, f2u(1.0f));
        r300_push_vtx_dw(d, cs[i]);
        if (has_c1) r300_push_vtx_dw(d, 0xFF000000u);
    }
    return true;
}

bool r300_hw_draw_tex_tri(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                          uint32_t z_vram_off, bool z_write,
                          uint32_t tex_vram_off, uint32_t tex_w, uint32_t tex_h,
                          int32_t x0, int32_t y0, int32_t z0, uint32_t rgb0, int32_t u0, int32_t v0, int32_t q0,
                          int32_t x1, int32_t y1, int32_t z1, uint32_t rgb1, int32_t u1, int32_t v1, int32_t q1,
                          int32_t x2, int32_t y2, int32_t z2, uint32_t rgb2, int32_t u2, int32_t v2, int32_t q2) {
    auto* d = reinterpret_cast<R300Dev*>(self);
    if (pitch_px == 0u || tex_w == 0u || tex_h == 0u) return false;
    if (dst_vram_off >= d->base.vram_bytes || tex_vram_off >= d->base.vram_bytes) return false;
    if (z_vram_off != 0xFFFFFFFFu && z_vram_off >= d->base.vram_bytes) return false;

    const bool has_c1 = d->fog_enabled || ((d->state_flags & abi::k3dStateColorSum) != 0u);
    r300_emit_3d_state(d, dst_vram_off, pitch_px, z_vram_off, z_write,
                       1u, tex_vram_off, tex_w, tex_h, 0u, 0u, 0u, 0u, has_c1);

    const uint32_t vdw = has_c1 ? 8u : 7u;
    r300_begin_draw_immd2(d, 3u, vdw);
    const int32_t xs[3] = {x0, x1, x2}, ys[3] = {y0, y1, y2}, zs[3] = {z0, z1, z2};
    const int32_t us[3] = {u0, u1, u2}, vs[3] = {v0, v1, v2}, qs[3] = {q0, q1, q2};
    const uint32_t cs[3] = {rgb0, rgb1, rgb2};
    const float inv_uv = 1.0f / 65536.0f;
    for (uint32_t i = 0; i < 3u; ++i) {
        const float rhw = (qs[i] != 0) ? (static_cast<float>(qs[i]) * inv_uv) : 1.0f;
        r300_push_vtx_dw(d, f2u(static_cast<float>(xs[i])));
        r300_push_vtx_dw(d, f2u(static_cast<float>(ys[i])));
        r300_push_vtx_dw(d, f2u(static_cast<float>(zs[i]) / 65535.0f));
        r300_push_vtx_dw(d, f2u(rhw));
        r300_push_vtx_dw(d, cs[i]);
        if (has_c1) r300_push_vtx_dw(d, 0xFF000000u);
        r300_push_vtx_dw(d, f2u(static_cast<float>(us[i]) * inv_uv));
        r300_push_vtx_dw(d, f2u(static_cast<float>(vs[i]) * inv_uv));
    }
    return true;
}

bool r300_hw_draw_tex_tris(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                           uint32_t z_vram_off, bool z_write,
                           uint32_t tex_vram_off, uint32_t tex_w, uint32_t tex_h,
                           const abi::GpuTexVertex3dZ* verts, uint32_t tri_count) {
    auto* d = reinterpret_cast<R300Dev*>(self);
    if (!verts || tri_count == 0u || pitch_px == 0u || tex_w == 0u || tex_h == 0u) return false;
    if (dst_vram_off >= d->base.vram_bytes || tex_vram_off >= d->base.vram_bytes) return false;
    if (z_vram_off != 0xFFFFFFFFu && z_vram_off >= d->base.vram_bytes) return false;

    const bool has_c1 = d->fog_enabled || ((d->state_flags & abi::k3dStateColorSum) != 0u);
    r300_emit_3d_state(d, dst_vram_off, pitch_px, z_vram_off, z_write,
                       1u, tex_vram_off, tex_w, tex_h, 0u, 0u, 0u, 0u, has_c1);

    const uint32_t vdw = has_c1 ? 8u : 7u;
    const float inv_uv = 1.0f / 65536.0f;
    const uint32_t max_batch = 128u;
    uint32_t done = 0u;
    while (done < tri_count) {
        const uint32_t batch = (tri_count - done > max_batch) ? max_batch : (tri_count - done);
        const uint32_t vcount = batch * 3u;
        r300_begin_draw_immd2(d, vcount, vdw);
        for (uint32_t i = 0; i < vcount; ++i) {
            const auto& v = verts[done * 3u + i];
            const float rhw = (v.q != 0) ? (static_cast<float>(v.q) * inv_uv) : 1.0f;
            r300_push_vtx_dw(d, f2u(static_cast<float>(v.x)));
            r300_push_vtx_dw(d, f2u(static_cast<float>(v.y)));
            r300_push_vtx_dw(d, f2u(static_cast<float>(v.z) / 65535.0f));
            r300_push_vtx_dw(d, f2u(rhw));
            r300_push_vtx_dw(d, v.rgb);
            if (has_c1) r300_push_vtx_dw(d, 0xFF000000u);
            r300_push_vtx_dw(d, f2u(static_cast<float>(v.u) * inv_uv));
            r300_push_vtx_dw(d, f2u(static_cast<float>(v.v) * inv_uv));
        }
        done += batch;
    }
    return true;
}

bool r300_hw_draw_dual_tex_tris(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                                uint32_t z_vram_off, bool z_write,
                                uint32_t tex0_vram_off, uint32_t tex0_w, uint32_t tex0_h,
                                uint32_t tex1_vram_off, uint32_t tex1_w, uint32_t tex1_h,
                                uint32_t tex1_flags,
                                const abi::GpuDualTexVertex3dZ* verts, uint32_t tri_count) {
    auto* d = reinterpret_cast<R300Dev*>(self);
    if (!verts || tri_count == 0u || pitch_px == 0u) return false;
    if (tex0_w == 0u || tex0_h == 0u || tex1_w == 0u || tex1_h == 0u) return false;
    if (dst_vram_off >= d->base.vram_bytes || tex0_vram_off >= d->base.vram_bytes ||
        tex1_vram_off >= d->base.vram_bytes) return false;
    if (z_vram_off != 0xFFFFFFFFu && z_vram_off >= d->base.vram_bytes) return false;

    const bool has_c1 = d->fog_enabled || ((d->state_flags & abi::k3dStateColorSum) != 0u);
    r300_emit_3d_state(d, dst_vram_off, pitch_px, z_vram_off, z_write,
                       2u, tex0_vram_off, tex0_w, tex0_h,
                       tex1_vram_off, tex1_w, tex1_h, tex1_flags, has_c1);

    const uint32_t vdw = has_c1 ? 10u : 9u;
    const float inv_uv = 1.0f / 65536.0f;
    const uint32_t max_batch = 96u;
    uint32_t done = 0u;
    while (done < tri_count) {
        const uint32_t batch = (tri_count - done > max_batch) ? max_batch : (tri_count - done);
        const uint32_t vcount = batch * 3u;
        r300_begin_draw_immd2(d, vcount, vdw);
        for (uint32_t i = 0; i < vcount; ++i) {
            const auto& v = verts[done * 3u + i];
            const float rhw = (v.q != 0) ? (static_cast<float>(v.q) * inv_uv) : 1.0f;
            r300_push_vtx_dw(d, f2u(static_cast<float>(v.x)));
            r300_push_vtx_dw(d, f2u(static_cast<float>(v.y)));
            r300_push_vtx_dw(d, f2u(static_cast<float>(v.z) / 65535.0f));
            r300_push_vtx_dw(d, f2u(rhw));
            r300_push_vtx_dw(d, v.rgb);
            if (has_c1) r300_push_vtx_dw(d, 0xFF000000u);
            r300_push_vtx_dw(d, f2u(static_cast<float>(v.u0) * inv_uv));
            r300_push_vtx_dw(d, f2u(static_cast<float>(v.v0) * inv_uv));
            r300_push_vtx_dw(d, f2u(static_cast<float>(v.u1) * inv_uv));
            r300_push_vtx_dw(d, f2u(static_cast<float>(v.v1) * inv_uv));
        }
        done += batch;
    }
    return true;
}

bool r300_hw_draw_tex_tris_f(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                             uint32_t z_vram_off, bool z_write,
                             uint32_t tex_vram_off, uint32_t tex_w, uint32_t tex_h,
                             const abi::GpuWarpVtx1F* verts, uint32_t tri_count) {
    auto* d = reinterpret_cast<R300Dev*>(self);
    if (!verts || tri_count == 0u || pitch_px == 0u || tex_w == 0u || tex_h == 0u) return false;
    if (dst_vram_off >= d->base.vram_bytes || tex_vram_off >= d->base.vram_bytes) return false;
    if (z_vram_off != 0xFFFFFFFFu && z_vram_off >= d->base.vram_bytes) return false;

    r300_emit_3d_state(d, dst_vram_off, pitch_px, z_vram_off, z_write,
                       1u, tex_vram_off, tex_w, tex_h, 0u, 0u, 0u, 0u, true);

    const uint32_t max_batch = 128u;
    uint32_t done = 0u;
    while (done < tri_count) {
        const uint32_t batch = (tri_count - done > max_batch) ? max_batch : (tri_count - done);
        const uint32_t vcount = batch * 3u;
        r300_begin_draw_immd2(d, vcount, 8u);
        for (uint32_t i = 0; i < vcount; ++i) {
            const auto& v = verts[done * 3u + i];
            r300_push_vtx_dw(d, f2u(v.x));
            r300_push_vtx_dw(d, f2u(v.y));
            r300_push_vtx_dw(d, f2u(v.z));
            r300_push_vtx_dw(d, f2u(v.rhw));
            r300_push_vtx_dw(d, v.color);
            r300_push_vtx_dw(d, v.specular);
            r300_push_vtx_dw(d, f2u(v.u0));
            r300_push_vtx_dw(d, f2u(v.v0));
        }
        done += batch;
    }
    return true;
}

bool r300_hw_draw_dual_tex_tris_f(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                                  uint32_t z_vram_off, bool z_write,
                                  uint32_t tex0_vram_off, uint32_t tex0_w, uint32_t tex0_h,
                                  uint32_t tex1_vram_off, uint32_t tex1_w, uint32_t tex1_h,
                                  uint32_t tex1_flags,
                                  const abi::GpuWarpVtx2F* verts, uint32_t tri_count) {
    auto* d = reinterpret_cast<R300Dev*>(self);
    if (!verts || tri_count == 0u || pitch_px == 0u) return false;
    if (tex0_w == 0u || tex0_h == 0u || tex1_w == 0u || tex1_h == 0u) return false;
    if (dst_vram_off >= d->base.vram_bytes || tex0_vram_off >= d->base.vram_bytes ||
        tex1_vram_off >= d->base.vram_bytes) return false;
    if (z_vram_off != 0xFFFFFFFFu && z_vram_off >= d->base.vram_bytes) return false;

    r300_emit_3d_state(d, dst_vram_off, pitch_px, z_vram_off, z_write,
                       2u, tex0_vram_off, tex0_w, tex0_h,
                       tex1_vram_off, tex1_w, tex1_h, tex1_flags, true);

    const uint32_t max_batch = 96u;
    uint32_t done = 0u;
    while (done < tri_count) {
        const uint32_t batch = (tri_count - done > max_batch) ? max_batch : (tri_count - done);
        const uint32_t vcount = batch * 3u;
        r300_begin_draw_immd2(d, vcount, 10u);
        for (uint32_t i = 0; i < vcount; ++i) {
            const auto& v = verts[done * 3u + i];
            r300_push_vtx_dw(d, f2u(v.x));
            r300_push_vtx_dw(d, f2u(v.y));
            r300_push_vtx_dw(d, f2u(v.z));
            r300_push_vtx_dw(d, f2u(v.rhw));
            r300_push_vtx_dw(d, v.color);
            r300_push_vtx_dw(d, v.specular);
            r300_push_vtx_dw(d, f2u(v.u0));
            r300_push_vtx_dw(d, f2u(v.v0));
            r300_push_vtx_dw(d, f2u(v.u1));
            r300_push_vtx_dw(d, f2u(v.v1));
        }
        done += batch;
    }
    return true;
}

} // namespace fb::r300
