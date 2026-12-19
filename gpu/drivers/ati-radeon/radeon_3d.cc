// ati-radeon: radeon_3d
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "radeon_internal.h"

namespace fb::radeon {


void radeon_hw_set_3d_state(FbDev* self, uint32_t state_flags,
                            uint32_t sx, uint32_t sy, uint32_t sw, uint32_t sh) {
    auto* r = reinterpret_cast<RadeonDev*>(self);
    r->state_flags = state_flags;
    r->sc_x = sx; r->sc_y = sy; r->sc_w = sw; r->sc_h = sh;
}

void radeon_hw_set_alpha_func(FbDev* self, uint32_t func, uint8_t ref8) {
    auto* r = reinterpret_cast<RadeonDev*>(self);
    r->alpha_func = func & 7u;
    r->alpha_ref  = ref8;
}

void radeon_hw_set_fog(FbDev* self, bool enabled, uint32_t rgb) {
    auto* r = reinterpret_cast<RadeonDev*>(self);
    r->fog_enabled = enabled;
    r->fog_rgb     = rgb & 0x00FFFFFFu;
}

void radeon_hw_set_stencil(FbDev* self, uint32_t func, uint8_t ref, uint8_t mask, uint8_t writemask,
                           uint32_t sfail, uint32_t zfail, uint32_t zpass) {
    auto* r = reinterpret_cast<RadeonDev*>(self);
    r->stencil_func      = func & 7u;
    r->stencil_ref       = ref;
    r->stencil_mask      = mask;
    r->stencil_writemask = writemask;
    r->stencil_sfail     = (sfail <= 5u) ? sfail : 0u;
    r->stencil_zfail     = (zfail <= 5u) ? zfail : 0u;
    r->stencil_zpass     = (zpass <= 5u) ? zpass : 0u;
}

void radeon_hw_set_z_format(FbDev* self, bool z24s8) {
    auto* r = reinterpret_cast<RadeonDev*>(self);
    r->z_is_24s8 = z24s8;
}

void radeon_hw_set_tex_meta(FbDev* self, uint32_t unit, uint8_t fmt,
                            uint8_t mip_levels, const uint32_t* mip_off) {
    auto* r = reinterpret_cast<RadeonDev*>(self);
    if (unit >= 2u) return;
    RadeonTexMeta& tm = r->tex_meta[unit];
    tm.fmt = fmt;
    tm.mip_levels = !mip_off || !mip_levels ? 1u : mip_levels < 5u ? mip_levels : 5u;
    for (uint32_t i = 0; i < 4u; ++i) tm.mip_off[i] = i + 1u < tm.mip_levels ? mip_off[i] : 0u;
}

void radeon_setup_tmu(RadeonDev* r, uint32_t unit,
                      uint32_t tex_vram_off, uint32_t tex_w, uint32_t tex_h,
                      bool filter_lin, bool clamp_u, bool clamp_v,
                      bool mirror_u, bool mirror_v, bool mip_en) {
    const RadeonTexMeta& tm = r->tex_meta[unit & 1u];
    const bool is_pot = (tex_w > 0u) && (tex_h > 0u) &&
                        ((tex_w & (tex_w - 1u)) == 0u) && ((tex_h & (tex_h - 1u)) == 0u);
    const bool use_mip = mip_en && is_pot && (tm.mip_levels > 1u);

    uint32_t txfmt = 0u;
    uint32_t bpp_bytes = 4u;
    switch (tm.fmt) {
        case 1u: txfmt = 4u;               bpp_bytes = 2u; break; // RGB565
        case 2u: txfmt = 5u | (1u << 6);   bpp_bytes = 2u; break; // ARGB4444 | ALPHA_IN_MAP
        case 3u: txfmt = 3u | (1u << 6);   bpp_bytes = 2u; break; // ARGB1555 | ALPHA_IN_MAP
        default: txfmt = 6u | (1u << 6);   bpp_bytes = 4u; break; // ARGB8888 | ALPHA_IN_MAP
    }
    const uint32_t lw = rad_log2(tex_w) & 0xFu;
    const uint32_t lh = rad_log2(tex_h) & 0xFu;
    txfmt |= (lw << 8) | (lh << 12) | (lw << 16) | (lh << 20);
    if (!is_pot) txfmt |= (1u << 7); // TXFORMAT_NON_POWER2
    txfmt |= ((unit & 1u) << 24) | (1u << 31); // ST_ROUTE_STQ0 / ST_ROUTE_STQ1 | PERSPECTIVE_ENABLE

    uint32_t txfilt = filter_lin ? 1u : 0u; // MAG_FILTER
    if (use_mip) {
        txfilt |= filter_lin ? (7u << 1) : (2u << 1); // LINEAR_MIP_LINEAR : NEAREST_MIP_NEAREST
        txfilt |= ((static_cast<uint32_t>(tm.mip_levels - 1u) & 0xFu) << 16);
    } else {
        txfilt |= filter_lin ? (1u << 1) : (0u << 1); // MIN_FILTER_LINEAR : NEAREST
    }
    if (clamp_u)       txfilt |= (2u << 23); // CLAMP_S_CLAMP_LAST
    else if (mirror_u) txfilt |= (1u << 23); // CLAMP_S_MIRROR
    if (clamp_v)       txfilt |= (2u << 27); // CLAMP_T_CLAMP_LAST
    else if (mirror_v) txfilt |= (1u << 27); // CLAMP_T_MIRROR

    const uint32_t row_bytes = tex_w * bpp_bytes;
    const uint32_t txpitch = (row_bytes >= 32u) ? (row_bytes - 32u) : 0u;
    const uint32_t txsize = (((tex_h - 1u) & 0x7FFu) << 16) | ((tex_w - 1u) & 0x7FFu);
    const uint32_t txoff = (r->mc_fb_base + tex_vram_off) & ~0x1Fu;

    if (unit == 0u) {
        radeon_set_reg(r, r->last_txfilter[0], kRegPpTxFilter0, txfilt);
        radeon_set_reg(r, r->last_txformat[0], kRegPpTxFormat0, txfmt);
        radeon_set_reg(r, r->last_txoffset[0], kRegPpTxOffset0, txoff);
        radeon_set_reg(r, r->last_txsize[0],   kRegPpTexSize0,  txsize);
        radeon_set_reg(r, r->last_txpitch[0],  kRegPpTexPitch0, txpitch);
    } else {
        radeon_set_reg(r, r->last_txfilter[1], kRegPpTxFilter1, txfilt);
        radeon_set_reg(r, r->last_txformat[1], kRegPpTxFormat1, txfmt);
        radeon_set_reg(r, r->last_txoffset[1], kRegPpTxOffset1, txoff);
        radeon_set_reg(r, r->last_txsize[1],   kRegPpTexSize1,  txsize);
        radeon_set_reg(r, r->last_txpitch[1],  kRegPpTexPitch1, txpitch);
    }
}

void radeon_setup_3d_target(RadeonDev* r, uint32_t dst_vram_off, uint32_t pitch_px,
                            uint32_t z_vram_off, bool z_write, uint32_t num_tmus) {
    const uint32_t st = r->state_flags;
    const bool blend_on = (st & (abi::k3dStateBlend | abi::k3dStateBlendAdd |
                                 abi::k3dStateBlendMul | abi::k3dStateBlendMul2x |
                                 abi::k3dStateBlendSrcCol | abi::k3dStateBlendDstA)) != 0u;
    const bool z_on = (z_vram_off != 0xFFFFFFFFu) && ((st & abi::k3dStateDepthTest) != 0u || z_write);
    const bool stencil_on = (z_vram_off != 0xFFFFFFFFu) && r->z_is_24s8 &&
                            ((st & abi::k3dStateStencilTest) != 0u);
    const bool alpha_on = (st & abi::k3dStateAlphaTest) != 0u;
    const bool sc_on = ((st & abi::k3dStateScissor) != 0u) && r->sc_w > 0u && r->sc_h > 0u;

    uint32_t rb_cntl = kRb3dColorArgb8888;
    if (z_on || stencil_on) rb_cntl |= kRb3dZEn;
    if (stencil_on)         rb_cntl |= kRb3dStencilEn;
    if (blend_on)           rb_cntl |= kRb3dAlphaBlendEn;

    uint32_t zst = r->z_is_24s8 ? kZFmt24S8 : kZFmt16;
    if (z_on) {
        const uint32_t zfunc = ((st & abi::k3dStateDepthTest) != 0u) ? rad_depth_func(st) : 7u; // ALWAYS
        zst |= (zfunc << 4);
        if (z_write) zst |= kZWriteEn;
    } else {
        zst |= (7u << 4); // Z_TEST_ALWAYS when depth test is disabled
    }
    if (stencil_on) {
        zst |= (rad_map_cmp_func(r->stencil_func) << 12) |
               (r->stencil_sfail << 16) |
               (r->stencil_zpass << 20) |
               (r->stencil_zfail << 24);
    }

    // GL blend factors in R100 RB3D_BLENDCNTL use bit 5 = 1 (32 + GL factor).
    uint32_t bcntl = (33u << 16) | (32u << 24); // ONE / ZERO
    if (blend_on) {
        if ((st & abi::k3dStateBlendMul2x) != 0u) {
            bcntl = (36u << 16) | (34u << 24);     // DST_COLOR / SRC_COLOR (2x overbright)
        } else if ((st & abi::k3dStateBlendMul) != 0u) {
            bcntl = (36u << 16) | (32u << 24);     // DST_COLOR / ZERO
        } else if ((st & abi::k3dStateBlendSrcCol) != 0u) {
            bcntl = (37u << 16) | (35u << 24);     // ONE_MINUS_DST_COLOR / ONE_MINUS_SRC_COLOR
        } else if ((st & abi::k3dStateBlendDstA) != 0u) {
            bcntl = (40u << 16) | (41u << 24);     // DST_ALPHA / ONE_MINUS_DST_ALPHA
        } else if ((st & abi::k3dStateBlendAdd) != 0u) {
            bcntl = (33u << 16) | (33u << 24);     // ONE / ONE
        } else {
            bcntl = (38u << 16) | (39u << 24);     // SRC_ALPHA / ONE_MINUS_SRC_ALPHA
        }
    }

    uint32_t pp_cntl = kPpTexBlend0En;
    if (num_tmus >= 1u) pp_cntl |= kPpTex0En;
    if (num_tmus >= 2u) pp_cntl |= kPpTex1En | kPpTexBlend1En;
    if (sc_on)          pp_cntl |= kPpScissorEn;
    if (alpha_on)       pp_cntl |= kPpAlphaTestEn;
    if (r->fog_enabled) pp_cntl |= kPpFogEn;
    if ((st & abi::k3dStateColorSum) != 0u) pp_cntl |= kPpSpecularEn;

    const uint32_t pp_misc = static_cast<uint32_t>(r->alpha_ref) |
                             (alpha_on ? (rad_map_cmp_func(r->alpha_func) << 8) : (7u << 8));

    const uint32_t sx = sc_on ? r->sc_x : 0u;
    const uint32_t sy = sc_on ? r->sc_y : 0u;
    const uint32_t sw = sc_on ? r->sc_w : (r->base.width ? r->base.width : 1024u);
    const uint32_t sh = sc_on ? r->sc_h : (r->base.height ? r->base.height : 768u);

    radeon_set_reg(r, r->last_rb3d_cntl, kRegRb3dCntl, rb_cntl);
    radeon_set_reg(r, r->last_dst_off,   kRegRb3dColorOffset, (r->mc_fb_base + dst_vram_off) & ~0x1Fu);
    radeon_set_reg(r, r->last_dst_pitch, kRegRb3dColorPitch, pitch_px);
    if (z_on || stencil_on) {
        radeon_set_reg(r, r->last_z_off,   kRegRb3dDepthOffset, (r->mc_fb_base + z_vram_off) & ~0x1Fu);
        radeon_set_reg(r, r->last_z_pitch, kRegRb3dDepthPitch, pitch_px);
    }
    radeon_set_reg(r, r->last_zstencil, kRegRb3dZStencilCntl, zst);
    if (stencil_on) {
        const uint32_t srm = static_cast<uint32_t>(r->stencil_ref) |
                             (static_cast<uint32_t>(r->stencil_mask) << 16) |
                             (static_cast<uint32_t>(r->stencil_writemask) << 24);
        radeon_set_reg(r, r->last_stencilref, kRegRb3dStencilRefMsk, srm);
    }
    radeon_set_reg(r, r->last_blendcntl, kRegRb3dBlendCntl, bcntl);
    if (!r->reg_cache_valid) {
        radeon_emit_reg(r, kRegWaitUntil, kWait2dClean | kWait3dClean);
        radeon_emit_reg(r, kRegRb3dDstCacheMode, 0u);
        radeon_emit_reg(r, kRegRb3dPlaneMask, 0xFFFFFFFFu);
        radeon_emit_reg(r, kRegRb3dRopCntl, 0x00000C00u); // ROP_COPY
        radeon_emit_reg(r, kRegReMisc, 0u);
        radeon_emit_reg(r, kRegSeVportXScale, f2u(1.0f));
        radeon_emit_reg(r, kRegSeVportXOffset, f2u(0.0f));
        radeon_emit_reg(r, kRegSeVportYScale, f2u(1.0f));
        radeon_emit_reg(r, kRegSeVportYOffset, f2u(0.0f));
        radeon_emit_reg(r, kRegSeVportZScale, f2u(1.0f));
        radeon_emit_reg(r, kRegSeVportZOffset, f2u(0.0f));
        radeon_emit_reg(r, kRegSeZBiasFactor, 0u);
        radeon_emit_reg(r, kRegSeZBiasConstant, 0u);
        radeon_emit_reg(r, kRegSeCoordFmt, kSeCoordValue);
        radeon_emit_reg(r, kRegSeCntlStatus, kSeTclBypass);
    }
    radeon_set_reg(r, r->last_pp_misc, kRegPpMisc, pp_misc);
    if (r->fog_enabled) {
        radeon_set_reg(r, r->last_pp_fog, kRegPpFogColor, (r->fog_rgb & 0x00FFFFFFu) | kFogUseSpecAlpha);
    }
    const uint32_t sx1 = sx + sw - 1u;
    const uint32_t sy1 = sy + sh - 1u;
    radeon_set_reg(r, r->last_re_tl,   kRegReTopLeft, (sy << 16) | (sx & 0xFFFFu));
    radeon_set_reg(r, r->last_re_wh,   kRegReWidthHeight, ((sy1 & 0xFFFFu) << 16) | (sx1 & 0xFFFFu));
    radeon_set_reg(r, r->last_se_cntl, kRegSeCntl, kSeCntlDefault);
    radeon_set_reg(r, r->last_pp_cntl, kRegPpCntl, pp_cntl);

    if (num_tmus == 0u) {
        // Untextured Gouraud: pass diffuse color & alpha straight through stage 0.
        radeon_set_reg(r, r->last_txcblend[0], kRegPpTxCBlend0, (kCArgDiffuseColor << 10) | kBlendCtlAdd | kScale1x | kClampTx);
        radeon_set_reg(r, r->last_txablend[0], kRegPpTxABlend0, (kAArgDiffuseAlpha << 8)  | kBlendCtlAdd | kScale1x | kClampTx);
    }
    r->reg_cache_valid = true;
}

void radeon_setup_stage0_blend(RadeonDev* r) {
    const uint32_t st = r->state_flags;
    uint32_t cblend0;
    if ((st & abi::k3dStateTexAdd) != 0u) {
        // 1.0 * T0_COLOR + DIFFUSE_COLOR (using COMP(ZERO) = 1.0)
        cblend0 = kCArgZero | kCCompArgA | (kCArgT0Color << 5) | (kCArgDiffuseColor << 10) |
                  kBlendCtlAdd | kScale1x | kClampTx;
    } else {
        const uint32_t scale = ((st & abi::k3dStateTexMod2x) != 0u) ? kScale2x : kScale1x;
        cblend0 = kCArgDiffuseColor | (kCArgT0Color << 5) | (kCArgZero << 10) |
                  kBlendCtlAdd | scale | kClampTx;
    }
    const uint32_t ablend0 = kAArgDiffuseAlpha | (kAArgT0Alpha << 4) | (kAArgZero << 8) |
                             kBlendCtlAdd | kScale1x | kClampTx;
    radeon_set_reg(r, r->last_txcblend[0], kRegPpTxCBlend0, cblend0);
    radeon_set_reg(r, r->last_txablend[0], kRegPpTxABlend0, ablend0);
}

void radeon_setup_stage1_blend(RadeonDev* r, uint32_t tex1_flags) {
    uint32_t cblend1;
    uint32_t ablend1;
    if ((tex1_flags & abi::kDualTex1Decal) != 0u) {
        // GL_DECAL: T1_ALPHA * T1_COLOR + (1 - T1_ALPHA) * CURRENT_COLOR
        cblend1 = kCArgCurrentColor | (kCArgT1Color << 5) | (kCArgT1Alpha << 10) |
                  kBlendCtlBlend | kScale1x | kClampTx;
        ablend1 = (kAArgCurrentAlpha << 8) | kBlendCtlAdd | kScale1x | kClampTx;
    } else if ((tex1_flags & abi::kDualTex1Add) != 0u) {
        // GL_ADD: 1.0 * T1_COLOR + CURRENT_COLOR
        cblend1 = kCArgZero | kCCompArgA | (kCArgT1Color << 5) | (kCArgCurrentColor << 10) |
                  kBlendCtlAdd | kScale1x | kClampTx;
        ablend1 = (kAArgCurrentAlpha << 8) | kBlendCtlAdd | kScale1x | kClampTx;
    } else {
        // GL_MODULATE (1x or 2x overbright lightmap)
        const uint32_t scale = ((tex1_flags & abi::kDualTex1Mod2x) != 0u) ? kScale2x : kScale1x;
        cblend1 = kCArgCurrentColor | (kCArgT1Color << 5) | (kCArgZero << 10) |
                  kBlendCtlAdd | scale | kClampTx;
        ablend1 = kAArgCurrentAlpha | (kAArgT1Alpha << 4) | (kAArgZero << 8) |
                  kBlendCtlAdd | kScale1x | kClampTx;
    }
    radeon_set_reg(r, r->last_txcblend[1], kRegPpTxCBlend1, cblend1);
    radeon_set_reg(r, r->last_txablend[1], kRegPpTxABlend1, ablend1);
}

void radeon_emit_immd_tris(RadeonDev* r, uint32_t vtx_fmt, uint32_t num_verts,
                           const uint32_t* dwords, uint32_t total_dwords) {
    const uint32_t vf_cntl = (num_verts << 16) | kVfRadeonMode | kVfPrimWalkRing | kVfPrimTypeTriList;
    if (r->cp_enabled) {
        const uint32_t payload = 2u + total_dwords;
        radeon_cp_reserve(r, 1u + payload);
        if (r->cp_enabled) {
            radeon_cp_push_raw(r, pm4_type3(kCpOpDrawImmd, payload));
            radeon_cp_push_raw(r, vtx_fmt);
            radeon_cp_push_raw(r, vf_cntl);
            for (uint32_t i = 0; i < total_dwords; ++i) {
                radeon_cp_push_raw(r, dwords[i]);
            }
            return;
        }
    }

    // MMIO FIFO fallback via SE_PORT_DATA0
    const uintptr_t mmio = r->mmio;
    radeon_wait_fifo(mmio, 2u);
    w32(mmio, kRegSeVtxFmt, vtx_fmt);
    w32(mmio, kRegSeVfCntl, vf_cntl);
    uint32_t i = 0u;
    while (i < total_dwords) {
        const uint32_t chunk = (total_dwords - i > 32u) ? 32u : (total_dwords - i);
        radeon_wait_fifo(mmio, chunk);
        for (uint32_t k = 0; k < chunk; ++k) {
            w32(mmio, kRegSePortData0, dwords[i + k]);
        }
        i += chunk;
    }
}

void radeon_finish_3d_draw(RadeonDev* r) {
    if (r->cp_enabled) {
        r->cp_3d_dirty = true;
    } else {
        radeon_wait_idle_mmio(r);
    }
}

// --- 3D Draw Hooks ---
bool radeon_hw_draw_gouraud_tri(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                                uint32_t z_vram_off, bool z_write,
                                int32_t x0, int32_t y0, int32_t z0, uint32_t rgb0,
                                int32_t x1, int32_t y1, int32_t z1, uint32_t rgb1,
                                int32_t x2, int32_t y2, int32_t z2, uint32_t rgb2) {
    auto* r = reinterpret_cast<RadeonDev*>(self);
    if (pitch_px == 0u || pitch_px > 4096u || dst_vram_off >= r->base.vram_bytes) return false;
    if (z_vram_off != 0xFFFFFFFFu && z_vram_off >= r->base.vram_bytes) return false;
    radeon_setup_3d_target(r, dst_vram_off, pitch_px, z_vram_off, z_write, 0u);

    constexpr uint32_t kFmt = kVtxFmtXY | kVtxFmtZ | kVtxFmtW0 | kVtxFmtPkColor | kVtxFmtPkSpec;
    uint32_t buf[3u * 6u];
    uint32_t* p = buf;
    auto pack_v = [&](int32_t vx, int32_t vy, int32_t vz, uint32_t argb) {
        const float zf = static_cast<float>(vz < 0 ? 0 : (vz > 65535 ? 65535 : vz)) * (1.0f / 65535.0f);
        *p++ = f2u(static_cast<float>(vx));
        *p++ = f2u(static_cast<float>(vy));
        *p++ = f2u(zf);
        *p++ = f2u(1.0f);
        *p++ = (argb & 0xFF000000u) ? argb : (0xFF000000u | argb);
        *p++ = 0xFF000000u; // fog = 1.0 (no fog), specular = 0
    };
    pack_v(x0, y0, z0, rgb0);
    pack_v(x1, y1, z1, rgb1);
    pack_v(x2, y2, z2, rgb2);

    radeon_emit_immd_tris(r, kFmt, 3u, buf, 18u);
    radeon_finish_3d_draw(r);
    return true;
}

bool radeon_hw_draw_tex_tri(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                            uint32_t z_vram_off, bool z_write,
                            uint32_t tex_vram_off, uint32_t tex_w, uint32_t tex_h,
                            int32_t x0, int32_t y0, int32_t z0, uint32_t rgb0, int32_t u0, int32_t v0, int32_t q0,
                            int32_t x1, int32_t y1, int32_t z1, uint32_t rgb1, int32_t u1, int32_t v1, int32_t q1,
                            int32_t x2, int32_t y2, int32_t z2, uint32_t rgb2, int32_t u2, int32_t v2, int32_t q2) {
    auto* r = reinterpret_cast<RadeonDev*>(self);
    if (tex_w == 0u || tex_h == 0u || tex_w > 2048u || tex_h > 2048u) return false;
    if (pitch_px == 0u || pitch_px > 4096u || dst_vram_off >= r->base.vram_bytes ||
        tex_vram_off >= r->base.vram_bytes) return false;
    if (z_vram_off != 0xFFFFFFFFu && z_vram_off >= r->base.vram_bytes) return false;

    const uint32_t st = r->state_flags;
    radeon_setup_3d_target(r, dst_vram_off, pitch_px, z_vram_off, z_write, 1u);
    radeon_setup_tmu(r, 0u, tex_vram_off, tex_w, tex_h,
                     (st & abi::k3dStateTexFilterLin) != 0u,
                     (st & abi::k3dStateTexClampU) != 0u,
                     (st & abi::k3dStateTexClampV) != 0u,
                     (st & abi::k3dStateTexMirrorU) != 0u,
                     (st & abi::k3dStateTexMirrorV) != 0u,
                     (st & abi::k3dStateTexMipmap) != 0u);
    radeon_setup_stage0_blend(r);

    constexpr uint32_t kFmt = kVtxFmtXY | kVtxFmtZ | kVtxFmtW0 | kVtxFmtPkColor | kVtxFmtPkSpec | kVtxFmtST0;
    const float inv_65536 = 1.0f / 65536.0f;
    uint32_t buf[3u * 8u];
    uint32_t* p = buf;
    auto pack_tv = [&](int32_t vx, int32_t vy, int32_t vz, uint32_t argb, int32_t u, int32_t v, int32_t q) {
        const float zf = static_cast<float>(vz < 0 ? 0 : (vz > 65535 ? 65535 : vz)) * (1.0f / 65535.0f);
        const float wf = (q > 0) ? (static_cast<float>(q) * inv_65536) : 1.0f;
        *p++ = f2u(static_cast<float>(vx));
        *p++ = f2u(static_cast<float>(vy));
        *p++ = f2u(zf);
        *p++ = f2u(wf);
        *p++ = (argb & 0xFF000000u) ? argb : (0xFF000000u | argb);
        *p++ = 0xFF000000u;
        *p++ = f2u(static_cast<float>(u) * inv_65536);
        *p++ = f2u(static_cast<float>(v) * inv_65536);
    };
    pack_tv(x0, y0, z0, rgb0, u0, v0, q0);
    pack_tv(x1, y1, z1, rgb1, u1, v1, q1);
    pack_tv(x2, y2, z2, rgb2, u2, v2, q2);

    radeon_emit_immd_tris(r, kFmt, 3u, buf, 24u);
    radeon_finish_3d_draw(r);
    return true;
}

bool radeon_hw_draw_tex_tris(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                             uint32_t z_vram_off, bool z_write,
                             uint32_t tex_vram_off, uint32_t tex_w, uint32_t tex_h,
                             const abi::GpuTexVertex3dZ* verts, uint32_t tri_count) {
    auto* r = reinterpret_cast<RadeonDev*>(self);
    if (!verts || tri_count == 0u || tex_w == 0u || tex_h == 0u || tex_w > 2048u || tex_h > 2048u) return false;
    if (pitch_px == 0u || pitch_px > 4096u || dst_vram_off >= r->base.vram_bytes ||
        tex_vram_off >= r->base.vram_bytes) return false;
    if (z_vram_off != 0xFFFFFFFFu && z_vram_off >= r->base.vram_bytes) return false;

    const uint32_t st = r->state_flags;
    radeon_setup_3d_target(r, dst_vram_off, pitch_px, z_vram_off, z_write, 1u);
    radeon_setup_tmu(r, 0u, tex_vram_off, tex_w, tex_h,
                     (st & abi::k3dStateTexFilterLin) != 0u,
                     (st & abi::k3dStateTexClampU) != 0u,
                     (st & abi::k3dStateTexClampV) != 0u,
                     (st & abi::k3dStateTexMirrorU) != 0u,
                     (st & abi::k3dStateTexMirrorV) != 0u,
                     (st & abi::k3dStateTexMipmap) != 0u);
    radeon_setup_stage0_blend(r);

    constexpr uint32_t kFmt = kVtxFmtXY | kVtxFmtZ | kVtxFmtW0 | kVtxFmtPkColor | kVtxFmtPkSpec | kVtxFmtST0;
    constexpr uint32_t kMaxBatchTris = 32u;
    uint32_t buf[kMaxBatchTris * 3u * 8u];
    const float inv_65535 = 1.0f / 65535.0f;
    const float inv_65536 = 1.0f / 65536.0f;

    uint32_t done = 0u;
    while (done < tri_count) {
        const uint32_t batch = (tri_count - done > kMaxBatchTris) ? kMaxBatchTris : (tri_count - done);
        const uint32_t nverts = batch * 3u;
        uint32_t* p = buf;
        const abi::GpuTexVertex3dZ* src = verts + done * 3u;
        for (uint32_t i = 0; i < nverts; ++i) {
            const auto& v = src[i];
            const float zf = static_cast<float>(v.z < 0 ? 0 : (v.z > 65535 ? 65535 : v.z)) * inv_65535;
            const float wf = (v.q > 0) ? (static_cast<float>(v.q) * inv_65536) : 1.0f;
            *p++ = f2u(static_cast<float>(v.x));
            *p++ = f2u(static_cast<float>(v.y));
            *p++ = f2u(zf);
            *p++ = f2u(wf);
            *p++ = (v.rgb & 0xFF000000u) ? v.rgb : (0xFF000000u | v.rgb);
            *p++ = 0xFF000000u;
            *p++ = f2u(static_cast<float>(v.u) * inv_65536);
            *p++ = f2u(static_cast<float>(v.v) * inv_65536);
        }
        radeon_emit_immd_tris(r, kFmt, nverts, buf, nverts * 8u);
        done += batch;
    }
    radeon_finish_3d_draw(r);
    return true;
}

bool radeon_hw_draw_tex_tris_f(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                               uint32_t z_vram_off, bool z_write,
                               uint32_t tex_vram_off, uint32_t tex_w, uint32_t tex_h,
                               const abi::GpuWarpVtx1F* verts, uint32_t tri_count) {
    auto* r = reinterpret_cast<RadeonDev*>(self);
    if (!verts || tri_count == 0u || tex_w == 0u || tex_h == 0u || tex_w > 2048u || tex_h > 2048u) return false;
    if (pitch_px == 0u || pitch_px > 4096u || dst_vram_off >= r->base.vram_bytes ||
        tex_vram_off >= r->base.vram_bytes) return false;
    if (z_vram_off != 0xFFFFFFFFu && z_vram_off >= r->base.vram_bytes) return false;

    const uint32_t st = r->state_flags;
    radeon_setup_3d_target(r, dst_vram_off, pitch_px, z_vram_off, z_write, 1u);
    radeon_setup_tmu(r, 0u, tex_vram_off, tex_w, tex_h,
                     (st & abi::k3dStateTexFilterLin) != 0u,
                     (st & abi::k3dStateTexClampU) != 0u,
                     (st & abi::k3dStateTexClampV) != 0u,
                     (st & abi::k3dStateTexMirrorU) != 0u,
                     (st & abi::k3dStateTexMirrorV) != 0u,
                     (st & abi::k3dStateTexMipmap) != 0u);
    radeon_setup_stage0_blend(r);

    // GpuWarpVtx1F layout (x, y, z, rhw, color, specular, u0, v0) matches SE_VTX_FMT 1-to-1!
    constexpr uint32_t kFmt = kVtxFmtXY | kVtxFmtZ | kVtxFmtW0 | kVtxFmtPkColor | kVtxFmtPkSpec | kVtxFmtST0;
    constexpr uint32_t kMaxBatchTris = 32u;
    uint32_t done = 0u;
    while (done < tri_count) {
        const uint32_t batch = (tri_count - done > kMaxBatchTris) ? kMaxBatchTris : (tri_count - done);
        const uint32_t nverts = batch * 3u;
        const auto* raw = reinterpret_cast<const uint32_t*>(verts + done * 3u);
        radeon_emit_immd_tris(r, kFmt, nverts, raw, nverts * 8u);
        done += batch;
    }
    radeon_finish_3d_draw(r);
    return true;
}

bool radeon_hw_draw_dual_tex_tris(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                                  uint32_t z_vram_off, bool z_write,
                                  uint32_t tex0_vram_off, uint32_t tex0_w, uint32_t tex0_h,
                                  uint32_t tex1_vram_off, uint32_t tex1_w, uint32_t tex1_h,
                                  uint32_t tex1_flags,
                                  const abi::GpuDualTexVertex3dZ* verts, uint32_t tri_count) {
    auto* r = reinterpret_cast<RadeonDev*>(self);
    if (!verts || tri_count == 0u) return false;
    if (tex0_w == 0u || tex0_h == 0u || tex0_w > 2048u || tex0_h > 2048u) return false;
    if (tex1_w == 0u || tex1_h == 0u || tex1_w > 2048u || tex1_h > 2048u) return false;
    if (pitch_px == 0u || pitch_px > 4096u || dst_vram_off >= r->base.vram_bytes ||
        tex0_vram_off >= r->base.vram_bytes || tex1_vram_off >= r->base.vram_bytes) return false;
    if (z_vram_off != 0xFFFFFFFFu && z_vram_off >= r->base.vram_bytes) return false;

    const uint32_t st = r->state_flags;
    radeon_setup_3d_target(r, dst_vram_off, pitch_px, z_vram_off, z_write, 2u);
    radeon_setup_tmu(r, 0u, tex0_vram_off, tex0_w, tex0_h,
                     (st & abi::k3dStateTexFilterLin) != 0u,
                     (st & abi::k3dStateTexClampU) != 0u,
                     (st & abi::k3dStateTexClampV) != 0u,
                     (st & abi::k3dStateTexMirrorU) != 0u,
                     (st & abi::k3dStateTexMirrorV) != 0u,
                     (st & abi::k3dStateTexMipmap) != 0u);
    radeon_setup_tmu(r, 1u, tex1_vram_off, tex1_w, tex1_h,
                     (tex1_flags & abi::kDualTex1FilterLin) != 0u,
                     (tex1_flags & abi::kDualTex1ClampU) != 0u,
                     (tex1_flags & abi::kDualTex1ClampV) != 0u,
                     false, false,
                     (tex1_flags & abi::kDualTex1Mipmap) != 0u);
    radeon_setup_stage0_blend(r);
    radeon_setup_stage1_blend(r, tex1_flags);

    constexpr uint32_t kFmt = kVtxFmtXY | kVtxFmtZ | kVtxFmtW0 | kVtxFmtPkColor | kVtxFmtPkSpec |
                              kVtxFmtST0 | kVtxFmtST1;
    constexpr uint32_t kMaxBatchTris = 24u;
    uint32_t buf[kMaxBatchTris * 3u * 10u];
    const float inv_65535 = 1.0f / 65535.0f;
    const float inv_65536 = 1.0f / 65536.0f;

    uint32_t done = 0u;
    while (done < tri_count) {
        const uint32_t batch = (tri_count - done > kMaxBatchTris) ? kMaxBatchTris : (tri_count - done);
        const uint32_t nverts = batch * 3u;
        uint32_t* p = buf;
        const abi::GpuDualTexVertex3dZ* src = verts + done * 3u;
        for (uint32_t i = 0; i < nverts; ++i) {
            const auto& v = src[i];
            const float zf = static_cast<float>(v.z < 0 ? 0 : (v.z > 65535 ? 65535 : v.z)) * inv_65535;
            const float wf = (v.q > 0) ? (static_cast<float>(v.q) * inv_65536) : 1.0f;
            *p++ = f2u(static_cast<float>(v.x));
            *p++ = f2u(static_cast<float>(v.y));
            *p++ = f2u(zf);
            *p++ = f2u(wf);
            *p++ = (v.rgb & 0xFF000000u) ? v.rgb : (0xFF000000u | v.rgb);
            *p++ = 0xFF000000u;
            *p++ = f2u(static_cast<float>(v.u0) * inv_65536);
            *p++ = f2u(static_cast<float>(v.v0) * inv_65536);
            *p++ = f2u(static_cast<float>(v.u1) * inv_65536);
            *p++ = f2u(static_cast<float>(v.v1) * inv_65536);
        }
        radeon_emit_immd_tris(r, kFmt, nverts, buf, nverts * 10u);
        done += batch;
    }
    radeon_finish_3d_draw(r);
    return true;
}

bool radeon_hw_draw_dual_tex_tris_f(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                                    uint32_t z_vram_off, bool z_write,
                                    uint32_t tex0_vram_off, uint32_t tex0_w, uint32_t tex0_h,
                                    uint32_t tex1_vram_off, uint32_t tex1_w, uint32_t tex1_h,
                                    uint32_t tex1_flags,
                                    const abi::GpuWarpVtx2F* verts, uint32_t tri_count) {
    auto* r = reinterpret_cast<RadeonDev*>(self);
    if (!verts || tri_count == 0u) return false;
    if (tex0_w == 0u || tex0_h == 0u || tex0_w > 2048u || tex0_h > 2048u) return false;
    if (tex1_w == 0u || tex1_h == 0u || tex1_w > 2048u || tex1_h > 2048u) return false;
    if (pitch_px == 0u || pitch_px > 4096u || dst_vram_off >= r->base.vram_bytes ||
        tex0_vram_off >= r->base.vram_bytes || tex1_vram_off >= r->base.vram_bytes) return false;
    if (z_vram_off != 0xFFFFFFFFu && z_vram_off >= r->base.vram_bytes) return false;

    const uint32_t st = r->state_flags;
    radeon_setup_3d_target(r, dst_vram_off, pitch_px, z_vram_off, z_write, 2u);
    radeon_setup_tmu(r, 0u, tex0_vram_off, tex0_w, tex0_h,
                     (st & abi::k3dStateTexFilterLin) != 0u,
                     (st & abi::k3dStateTexClampU) != 0u,
                     (st & abi::k3dStateTexClampV) != 0u,
                     (st & abi::k3dStateTexMirrorU) != 0u,
                     (st & abi::k3dStateTexMirrorV) != 0u,
                     (st & abi::k3dStateTexMipmap) != 0u);
    radeon_setup_tmu(r, 1u, tex1_vram_off, tex1_w, tex1_h,
                     (tex1_flags & abi::kDualTex1FilterLin) != 0u,
                     (tex1_flags & abi::kDualTex1ClampU) != 0u,
                     (tex1_flags & abi::kDualTex1ClampV) != 0u,
                     false, false,
                     (tex1_flags & abi::kDualTex1Mipmap) != 0u);
    radeon_setup_stage0_blend(r);
    radeon_setup_stage1_blend(r, tex1_flags);

    // GpuWarpVtx2F layout (x, y, z, rhw, color, specular, u0, v0, u1, v1) matches SE_VTX_FMT 1-to-1!
    constexpr uint32_t kFmt = kVtxFmtXY | kVtxFmtZ | kVtxFmtW0 | kVtxFmtPkColor | kVtxFmtPkSpec |
                              kVtxFmtST0 | kVtxFmtST1;
    constexpr uint32_t kMaxBatchTris = 24u;
    uint32_t done = 0u;
    while (done < tri_count) {
        const uint32_t batch = (tri_count - done > kMaxBatchTris) ? kMaxBatchTris : (tri_count - done);
        const uint32_t nverts = batch * 3u;
        const auto* raw = reinterpret_cast<const uint32_t*>(verts + done * 3u);
        radeon_emit_immd_tris(r, kFmt, nverts, raw, nverts * 10u);
        done += batch;
    }
    radeon_finish_3d_draw(r);
    return true;
}

// --- PipeLevel::kFixed: triangles of the shared T&L layer, clears, textures and blits of the pipe commands ---

bool radeon_tiled_depth(const RadeonDev* r) { return r->chipset != RadeonChipset::kRv100; }

// First pixel of a surface and its pitch in bytes; `tiled`: a depth buffer in macro tiles
bool radeon_surface(const RadeonDev* r, const pipe::Surface& s, uint32_t& off, uint32_t& pitch, bool& tiled) {
    const pipe::FmtInfo& fi = pipe::fmt_info(s.fmt);
    tiled = fi.kind == pipe::kDepth && radeon_tiled_depth(r);
    off = static_cast<uint32_t>(s.mem.vram), pitch = s.pitch;
    if (!s.pitch) {
        pipe::Texture t;
        t.fmt = s.fmt, t.target = s.target, t.width = s.tex_width, t.height = s.tex_height, t.levels = s.levels;
        const Layout layout(t, tiled);
        off += layout.offset(s.level) + s.layer * layout.offset(s.levels), pitch = layout.pitch(s.level);
    } else if (tiled && !s.driver_zs) {
        return false;
    }
    return !(pitch & 63u) && pitch / fi.bytes >= 32u && s.width <= kMaxDim && s.height <= kMaxDim;
}

// Part of a w x h target inside the scissor, false: none
bool radeon_clip_rect(const pipe::State& st, uint32_t w, uint32_t h, pipe::Rect& r) {
    r = {0, 0, w, h};
    if (!st.scissor_en) return w && h;
    const pipe::Rect& s = st.scissor;
    if (s.x >= w || s.y >= h || !s.w || !s.h) return false;
    r = {s.x, s.y, s.w < w - s.x ? s.w : w - s.x, s.h < h - s.y ? s.h : h - s.y};
    return true;
}

// Sends what the card does not have yet; the caller has reserved kStateDwords
void radeon_pipe_state(RadeonDev* r, const RadeonDraw& d) {
    if (r->reg_cache_valid) radeon_invalidate_cache(r);
    const Regs& to = d.regs;
    Regs& has = r->pipe_regs;
    // a new target: the old one may be a texture now
    const bool all = !r->pipe_valid || has.v[kRbColorOffset] != to.v[kRbColorOffset] || has.v[kRbDepthOffset] != to.v[kRbDepthOffset];
    if (all) radeon_sync_engines(r);
    for (uint32_t i = 0; i < kStateRegs; ++i)
        if (all || has.v[i] != to.v[i]) radeon_emit_reg(r, reg_addr(i), to.v[i]);
    has = to, r->pipe_valid = true;
    if (!(to.v[kPpCntl] & kPpStipple)) return;
    if (r->pipe_stipple_valid && !__builtin_memcmp(r->pipe_stipple, d.stipple, sizeof(d.stipple))) return;
    radeon_emit_reg(r, kRegReStippleAddr, 0u);
    for (uint32_t i = 0; i < 32u; ++i) radeon_emit_reg(r, kRegReStippleData, r->pipe_stipple[i] = d.stipple[i]);
    r->pipe_stipple_valid = true;
}

void radeon_base_regs(const pipe::Rect& clip, Regs& g) {
    g[kPpCntl] = kPpScissor, g[kRbCntl] = kRbPlaneMaskEn | kRbZBlock16;
    g[kSeCntl] = kSeCntlValue, g[kSeCoordFmt] = kSeCoordValue, g[kSeCntlStatus] = kSeBypass;
    g[kReTopLeft] = clip.y << 16 | clip.x, g[kReWidthHeight] = (clip.y + clip.h - 1u) << 16 | (clip.x + clip.w - 1u);
    g[kReMisc] = 1u << 16; // the leftmost pixel of the stipple is the top bit
}

// Addresses of the targets; without a colour buffer the depth buffer is in its place, with no planes to write
bool radeon_target_regs(const RadeonDev* r, const pipe::Surface& color, const pipe::Surface& zs, Regs& g) {
    uint32_t off = 0, pitch = 0, cpp = 4;
    bool tiled;
    if (zs.valid()) {
        if (!radeon_surface(r, zs, off, pitch, tiled)) return pipe_decline(r->base, "draw: depth buffer", zs.width);
        cpp = pipe::fmt_info(zs.fmt).bytes;
        g[kRbDepthOffset] = r->mc_fb_base + off, g[kRbDepthPitch] = pitch / cpp;
    }
    uint32_t format = cpp == 2u ? color_format(PipeFmt::kB5G6R5Unorm) : color_format(PipeFmt::kB8G8R8A8Unorm);
    if (color.valid()) {
        if (!radeon_surface(r, color, off, pitch, tiled)) return pipe_decline(r->base, "draw: colour buffer", color.width);
        format = color_format(color.fmt), cpp = pipe::fmt_info(color.fmt).bytes;
        if (!format) return pipe_decline(r->base, "draw: colour format", static_cast<uint32_t>(color.fmt));
    }
    g[kRbCntl] |= format | (cpp == 2u ? kRbRound : 0u);
    g[kRbColorOffset] = r->mc_fb_base + off, g[kRbColorPitch] = pitch / cpp;
    return true;
}

bool radeon_pipe_clear(FbDev* self, pipe::State& st, const pipe::Clear& c) {
    auto* r = reinterpret_cast<RadeonDev*>(self);
    const bool all = c.mask & abi::kPipeClearNoMasks;
    pipe::Rect to;
    if (const pipe::Surface& s = st.color[0]; (c.mask & abi::kPipeClearColor) && st.ncolor && s.valid()) {
        uint32_t off, pitch;
        bool tiled;
        if (!radeon_surface(r, s, off, pitch, tiled)) return pipe_decline(*self, "clear: colour buffer", s.width);
        const uint32_t cpp = pipe::fmt_info(s.fmt).bytes;
        uint32_t px = pack_constant(c.color);
        if (cpp == 2u) {
            auto field = [&c](uint32_t i, float max) { return static_cast<uint32_t>(fm::iround(fm::clamp(c.color[i], 0.0f, 1.0f) * max)); };
            px = field(0, 31.0f) << 11 | field(1, 63.0f) << 5 | field(2, 31.0f), px |= px << 16;
        }
        if (radeon_clip_rect(st, s.width, s.height, to))
            radeon_fill(r, off, pitch, cpp, to, px, plane_mask(s.fmt, all ? 15u : st.blend[0].color_mask));
    }
    const pipe::Surface& zs = st.zs;
    if (!(c.mask & (abi::kPipeClearDepth | abi::kPipeClearStencil)) || !zs.valid()) return true;
    // Depth and stencil as a rectangle of the 3D engine, which knows the tiles
    const bool z = (c.mask & abi::kPipeClearDepth) && (all || st.ds.depth_write), z24 = zs.fmt == PipeFmt::kZ24UnormS8Uint;
    const uint32_t planes = z24 && (c.mask & abi::kPipeClearStencil) ? (all ? 255u : st.ds.front.writemask) : 0u;
    RadeonDraw d;
    if (!radeon_clip_rect(st, zs.width, zs.height, to) || (!z && !planes)) return true;
    radeon_base_regs(to, d.regs);
    if (!radeon_target_regs(r, {}, zs, d.regs)) return false;
    d.regs[kPpMisc] = kCmpAlways << 8;
    d.regs[kRbBlendCntl] = 33u << 16 | 32u << 24, d.regs[kRbRopCntl] = 12u << 8;
    d.regs[kRbCntl] |= (z ? kRbZ : 0u) | (planes ? kRbStencil : 0u);
    d.regs[kRbZsCntl] = (z24 ? kZs24 : 0u) | kCmpAlways << 4 | kCmpAlways << 12 | (planes ? 0x222u << 16 : 0u) | (z ? kZsZWrite : 0u);
    d.regs[kRbStencilRef] = c.stencil | 255u << 16 | planes << 24;
    d.regs[kPpCntl] |= kPpBlend0, d.regs.unit(0, kTxColorBlend) = kTxClamp | kTxColorPrimary, d.regs.unit(0, kTxAlphaBlend) = kTxClamp | kTxAlphaPrimary;
    const float x[2] = {static_cast<float>(to.x), static_cast<float>(to.x + to.w)}, y[2] = {static_cast<float>(to.y), static_cast<float>(to.y + to.h)};
    radeon_pipe_tris(r, d, 6, [&](uint32_t i, auto& put) {
        const uint32_t corner = i < 3u ? i : i - 2u; // 0 1 2, 1 2 3
        put(fm::bits(x[corner & 1u] + kSubpixel)), put(fm::bits(y[corner >> 1] + kSubpixel)), put(fm::bits(fm::clamp(c.depth, 0.0f, 1.0f)));
        put(fm::bits(1.0f)), put(0u), put(0xff000000u);
    });
    return true;
}

// False: nothing to draw, or with `failed` set nothing the hardware can do
bool radeon_prepare(RadeonDev* r, const pipe::State& st, const tnl::Batch& b, RadeonDraw& d, uint32_t& units, uint32_t& with_q, bool& failed) {
    const FbDev* dev = &r->base;
    const pipe::Surface &zs = st.zs, none{}, &color = st.ncolor ? st.color[0] : none;
    failed = true;
    if (!color.valid() && !zs.valid()) return pipe_decline(*dev, "draw: no target");
    uint32_t w = kMaxDim, h = kMaxDim;
    if (color.valid()) w = color.width, h = color.height;
    if (zs.valid()) w = w < zs.width ? w : zs.width, h = h < zs.height ? h : zs.height;
    pipe::Rect clip;
    if (!radeon_clip_rect(st, w, h, clip)) return failed = false;
    radeon_base_regs(clip, d.regs);
    if (!radeon_target_regs(r, color, zs, d.regs)) return false;
    failed = false;

    units = tnl::tex_units(st);
    if (units >> kUnits) note(dev, "another texture unit"), units &= (1u << kUnits) - 1u;
    with_q = 0;
    for (uint32_t u = 0; u < kUnits; ++u) {
        if (!(units >> u & 1u)) continue;
        const pipe::TexBinding& tb = st.tex[1][u];
        if (!texture_ok(tb.tex)) {
            note(dev, "texture of this size or format"), units &= ~(1u << u);
            continue;
        }
        texture_regs(dev, tb, u, r->mc_fb_base, d.regs);
        if (texel_coords(tb)) d.regs[kSeCoordFmt] |= kSeTexels0 << u;
        bool q = tb.tex.target == PipeTexTarget::kCube; // has r in its place
        for (uint32_t i = 0; i < b.verts && !q; ++i) q = b.tex(i, u)[3] != 1.0f;
        d.vtx_fmt |= vtx_st(u) | (q ? vtx_q(u) : 0u), d.vtx_dwords += q ? 3u : 2u, with_q |= uint32_t{q} << u;
    }
    combiner_regs(dev, st, units, d.regs);
    fragment_regs(dev, st, r->chipset == RadeonChipset::kR100, d.regs);
    if (b.fill && (st.rs.flags & abi::kPipeRsPolyStipple)) d.regs[kPpCntl] |= kPpStipple, stipple_rows(st, h, d.stipple);
    return true;
}

bool radeon_draw_tris(FbDev* self, const pipe::State& st, const tnl::Batch& b) {
    auto* r = reinterpret_cast<RadeonDev*>(self);
    RadeonDraw d;
    uint32_t units, with_q;
    bool failed;
    if (!radeon_prepare(r, st, b, d, units, with_q, failed)) return !failed;
    radeon_pipe_tris(r, d, b.verts, [&](uint32_t i, auto& put) {
        const tnl::Vertex& v = b.vertex(i);
        put(fm::bits(v.x + kSubpixel)), put(fm::bits(v.y + kSubpixel)), put(fm::bits(v.z)), put(fm::bits(v.rhw)), put(v.argb), put(v.spec);
        for (uint32_t u = 0; u < kUnits; ++u) {
            if (!(units >> u & 1u)) continue;
            const float* t = b.tex(i, u);
            put(fm::bits(t[0])), put(fm::bits(t[1]));
            if (with_q >> u & 1u) put(fm::bits(t[st.tex[1][u].tex.target == PipeTexTarget::kCube ? 2 : 3]));
        }
    });
    return true;
}

uint64_t radeon_pipe_tex_size(FbDev* self, const pipe::Texture& t) {
    const auto* r = reinterpret_cast<const RadeonDev*>(self);
    const pipe::FmtInfo& fi = pipe::fmt_info(t.fmt);
    const bool depth = t.fmt == PipeFmt::kZ16Unorm || t.fmt == PipeFmt::kZ24UnormS8Uint, cube = t.target == PipeTexTarget::kCube;
    const bool flat = t.target == PipeTexTarget::k2D || t.target == PipeTexTarget::k1D || t.target == PipeTexTarget::kRect;
    if (!(flat && t.depth == 1) && !(cube && t.depth == 6 && !depth)) return 0;
    if (t.samples > 1 || t.width > kMaxDim || t.height > kMaxDim || !(sampled_fmt(t.fmt) || depth)) return 0;
    if ((!pow2(t.width) || !pow2(t.height)) && (t.levels > 1 || cube || fi.compressed)) return 0; // rectangles and render targets
    return uint64_t{Layout(t, radeon_tiled_depth(r)).offset(t.levels)} * t.depth;
}

// Window depth buffers get the pitch of their rows, in whole tiles; 0: linear
uint64_t radeon_pipe_zs_size(FbDev* self, PipeFmt, uint32_t, uint32_t h, uint32_t pitch) {
    return radeon_tiled_depth(reinterpret_cast<const RadeonDev*>(self)) && !(pitch & 63u) ? depth_size(pitch, h) : 0;
}

// Bytes through the aperture, which is read and written in words as it may swap them
void radeon_vram_bytes(RadeonDev* r, uint32_t at, uint8_t* data, uint32_t n, bool write) {
    while (n) {
        const uint32_t k = at & 3u, part = n < 4u - k ? n : 4u - k;
        volatile uint32_t& word = r->base.pixels[at >> 2];
        uint8_t b[4] = {};
        if (!write || part < 4u) abi::wr_le32(b, word);
        __builtin_memcpy(write ? b + k : data, write ? data : b + k, part);
        if (write) word = abi::rd_le32(b);
        at += part, data += part, n -= part;
    }
}

// Region of a level in rows of memory order
bool radeon_tex_rows(RadeonDev* r, const pipe::Texture& t, uint32_t level, uint32_t layer, uint32_t x, uint32_t y, uint32_t w, uint32_t h,
                     uint8_t* data, bool write) {
    const Layout layout(t, radeon_tiled_depth(r));
    const uint32_t block = layout.block(), cpp = pipe::fmt_info(t.fmt).bytes, pitch = t.pitch ? t.pitch : layout.pitch(level);
    const uint32_t row = (w + block - 1u) / block * cpp, rows = (h + block - 1u) / block;
    const uint64_t base = t.mem.vram + layer * uint64_t{layout.offset(t.levels)} + layout.offset(level);
    if (base + (layout.tiled ? depth_size(pitch, layout.rows(level)) : pitch * layout.rows(level)) > r->base.vram_bytes) return false;
    x /= block, y /= block;
    for (uint32_t j = 0; j < rows; ++j, data += row) {
        if (!layout.tiled) {
            radeon_vram_bytes(r, static_cast<uint32_t>(base) + (y + j) * pitch + x * cpp, data, row, write);
            continue;
        }
        for (uint32_t i = 0; i < w; ++i) radeon_vram_bytes(r, static_cast<uint32_t>(base) + depth_offset(x + i, y + j, pitch, cpp), data + i * cpp, cpp, write);
    }
    rad_mb();
    return true;
}

bool radeon_pipe_tex_write(FbDev* self, const pipe::Texture& t, uint32_t level, uint32_t layer, uint32_t x, uint32_t y, uint32_t w, uint32_t h,
                           const void* data) {
    auto* r = reinterpret_cast<RadeonDev*>(self);
    radeon_wait_idle(self);
    r->pipe_valid = false; // the next draw loads the texture again
    return radeon_tex_rows(r, t, level, layer, x, y, w, h, const_cast<uint8_t*>(static_cast<const uint8_t*>(data)), true);
}

bool radeon_pipe_tex_read(FbDev* self, const pipe::Texture& t, uint32_t level, uint32_t layer, uint32_t x, uint32_t y, uint32_t w, uint32_t h,
                          void* data) {
    radeon_wait_idle(self);
    return radeon_tex_rows(reinterpret_cast<RadeonDev*>(self), t, level, layer, x, y, w, h, static_cast<uint8_t*>(data), false);
}

// Copies of one format and size; gpu-srv does the others on the CPU
bool radeon_pipe_blit(FbDev* self, const pipe::Surface& ds, const pipe::Rect& dr, const pipe::Surface& ss, const pipe::Rect& sr,
                      abi::PipeFilter, bool mirror_x, bool mirror_y) {
    auto* r = reinterpret_cast<RadeonDev*>(self);
    uint32_t dst, dpitch, src, spitch;
    bool tiled;
    if (mirror_x || mirror_y || ds.fmt != ss.fmt || dr.w != sr.w || dr.h != sr.h) return pipe_decline(*self, "blit: scaled, mirrored or converting");
    if (!radeon_surface(r, ds, dst, dpitch, tiled) || !radeon_surface(r, ss, src, spitch, tiled) || tiled) return pipe_decline(*self, "blit: layout");
    radeon_copy(r, dst, dpitch, dr.x, dr.y, src, spitch, sr.x, sr.y, sr.w, sr.h, pipe::fmt_info(ds.fmt).bytes);
    return true;
}

void radeon_pipe_caps(FbDev* self, abi::PipeCaps& c) {
    const auto* r = reinterpret_cast<const RadeonDev*>(self);
    c.level = static_cast<uint32_t>(abi::PipeLevel::kFixed);
    c.features = abi::kPipeFeatHw | abi::kPipeFeatTexCube | abi::kPipeFeatCubeFaces | abi::kPipeFeatTexCompressed;
    c.max_tex_size = c.max_cube_size = kMaxDim, c.max_fs_units = kUnits, c.max_targets = 1, c.max_attribs = pipe::kMaxAttribs;
    c.max_point_size = c.max_line_width = fm::bits(64.0f), c.max_aniso = 16;
    auto bit = [](auto e) { return 1u << static_cast<uint32_t>(e); };
    c.env_ops = 0xff;
    c.blend_src = 0x43ff, c.blend_dst = 0x3ff; // the factors blend_cntl() has
    c.blend_eqs = bit(abi::PipeBlendEq::kAdd) | bit(abi::PipeBlendEq::kSubtract);
    c.stencil_ops = 0xff;
    if (r->chipset == RadeonChipset::kR100) c.stencil_ops &= ~(bit(abi::PipeStencilOp::kDecrSat) | bit(abi::PipeStencilOp::kIncrWrap));
    c.tex_wraps = 0x3f;
    c.fixed_flags = abi::kPipeFixedCrossbar | abi::kPipeFixedLogicOp | abi::kPipeFixedPolyStipple | abi::kPipeFixedColorMask | abi::kPipeFixedRect;
    c.target_align = 32; // narrower render targets do not work
}

uint32_t radeon_pipe_fmt_caps(FbDev*, PipeFmt f) {
    uint32_t c = pipe::fmt_is_vertex(f) ? abi::kFmtCapVertex : 0u; // the CPU reads vertices
    if (sampled_fmt(f)) c |= abi::kFmtCapFilter;
    if (color_format(f)) c |= abi::kFmtCapRender | abi::kFmtCapBlend;
    return f == PipeFmt::kZ16Unorm || f == PipeFmt::kZ24UnormS8Uint ? c | abi::kFmtCapRender : c;
}

void radeon_init_pipe(FbDev& b) {
    b.pipe_caps = radeon_pipe_caps, b.pipe_fmt_caps = radeon_pipe_fmt_caps;
    b.pipe_tex_size = radeon_pipe_tex_size, b.pipe_tex_write = radeon_pipe_tex_write, b.pipe_tex_read = radeon_pipe_tex_read;
    b.pipe_zs_size = radeon_pipe_zs_size;
    b.pipe_clear = radeon_pipe_clear, b.pipe_blit = radeon_pipe_blit, b.draw_tris = radeon_draw_tris;
}

} // namespace fb::radeon
