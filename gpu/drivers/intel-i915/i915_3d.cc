// intel-i915: i915_3d
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "pnv_profile.h"
#include "i915_internal.h"
#include "fragment.h"
#include "core/mem.h"
#include "core/shader/arb.h"

namespace fb::i915 {


void i915_hw_set_tex_meta(FbDev* self, uint32_t unit, uint8_t fmt,
                          uint8_t mip_levels, const uint32_t* mip_off) {
    auto* d = reinterpret_cast<I915Dev*>(self);
    if (unit >= 2u) return;
    I915TexMeta& tm = d->tex_meta[unit];
    tm.fmt = fmt;
    tm.mip_levels = !mip_off || !mip_levels ? 1u : mip_levels < 5u ? mip_levels : 5u;
    for (uint32_t i = 0; i < 4u; ++i) tm.mip_off[i] = i + 1u < tm.mip_levels ? mip_off[i] : 0u;
    d->cache_valid = false;
    d->last_tex0_off = 0xFFFFFFFFu;
    d->last_tex1_off = 0xFFFFFFFFu;
    d->last_tex_flags = 0xFFFFFFFFu;
}

void i915_emit_pixel_shader(I915Dev* d, uint32_t num_tmus, uint32_t tex1_flags) {
    // If a custom compiled TGSI fragment shader is bound, emit it directly.
    if (d->bound_fs_id != 0u) {
        for (size_t i = 0; i < kMaxI915Shaders; ++i) {
            if (d->shaders[i].valid && d->shaders[i].id == d->bound_fs_id && d->shaders[i].insn_count > 0u) {
                const uint32_t ckey = 0x80000000u | d->bound_fs_id;
                if (d->last_ps_key == ckey) return;
                const uint32_t n = d->shaders[i].insn_count;
                i915_ring_emit(d, k3dCmdPixelShaderProg | ((n * 3u - 1u) & 0x1FFu));
                for (uint32_t w = 0; w < n * 3u; ++w) i915_ring_emit(d, d->shaders[i].dwords[w]);
                d->last_ps_key = ckey;
                return;
            }
        }
    }

    const uint32_t st = d->state_flags;
    const bool t0_add   = (st & abi::k3dStateTexAdd) != 0u;
    const bool t0_mod2x = !t0_add && (st & abi::k3dStateTexMod2x) != 0u;
    const bool t1_decal = (num_tmus >= 2u) && ((tex1_flags & abi::kDualTex1Decal) != 0u);
    const bool t1_add   = (num_tmus >= 2u) && !t1_decal && ((tex1_flags & abi::kDualTex1Add) != 0u);
    const bool t1_mod2x = (num_tmus >= 2u) && !t1_decal && !t1_add && ((tex1_flags & abi::kDualTex1Mod2x) != 0u);
    const bool color_sum = (st & abi::k3dStateColorSum) != 0u;
    const bool fog      = d->fog_enabled;

    const uint32_t key = (num_tmus & 3u) |
                         (t0_add ? (1u << 2) : 0u) |
                         (t0_mod2x ? (1u << 3) : 0u) |
                         (t1_decal ? (1u << 4) : 0u) |
                         (t1_add ? (1u << 5) : 0u) |
                         (t1_mod2x ? (1u << 6) : 0u) |
                         (fog ? (1u << 7) : 0u) |
                         (color_sum ? (1u << 8) : 0u);

    // Emit fog constant C0 only when fog is enabled and fog color changed (or cache invalidated).
    if (fog && (!d->cache_valid || d->last_fog_rgb != d->fog_rgb)) {
        const float fr = static_cast<float>((d->fog_rgb >> 16) & 0xFFu) * (1.0f / 255.0f);
        const float fg = static_cast<float>((d->fog_rgb >> 8) & 0xFFu) * (1.0f / 255.0f);
        const float fb = static_cast<float>(d->fog_rgb & 0xFFu) * (1.0f / 255.0f);
        i915_ring_emit(d, k3dCmdFogColor | (d->fog_rgb & 0x00FFFFFFu));
        i915_ring_emit(d, k3dCmdPixelShaderConst | 4u); // 6 dwords total (len-2 = 4): mask + C0[4]
        i915_ring_emit(d, 1u); // Register mask: C0
        i915_ring_emit(d, f32_to_u32(fr));
        i915_ring_emit(d, f32_to_u32(fg));
        i915_ring_emit(d, f32_to_u32(fb));
        i915_ring_emit(d, f32_to_u32(1.0f));
        d->last_fog_rgb = d->fog_rgb;
    }

    if (d->last_ps_key == key) return;

    PsBuilder ps{};
    const PsSrc z = ps_src_zero();

    // Declarations
    ps.emit_dcl_t(kPsTDiffuse, kPsMaskAll);
    if (num_tmus >= 1u) {
        ps.emit_dcl_t(kPsTTex0, 0x3u); // XY
        ps.emit_dcl_s(0u);
    }
    if (num_tmus >= 2u) {
        ps.emit_dcl_t(kPsTTex1, 0x3u); // XY
        ps.emit_dcl_s(1u);
    }
    if (color_sum) {
        ps.emit_dcl_t(kPsTSpecular, kPsMaskRgb); // RGB secondary specular color
    }
    if (fog) {
        ps.emit_dcl_t(kPsTFogW, 0x1u); // X = fog factor
    }

    const bool post_stage = color_sum || fog;
    const uint32_t final_type = post_stage ? kPsRegR : kPsRegOc;
    const uint32_t final_nr = 0u;

    if (num_tmus == 0u) {
        // Gouraud-only: output diffuse color
        ps.emit_arith(kPsOpMov, final_type, final_nr, kPsMaskAll, true,
                      ps_src_xyzw(kPsRegT, kPsTDiffuse), z, z);
    } else if (num_tmus == 1u) {
        // Sample TMU0 -> R0
        ps.emit_texld(kPsRegR, 0u, 0u, kPsTTex0);
        if (t0_add) {
            ps.emit_arith(kPsOpAdd, final_type, final_nr, kPsMaskRgb, true,
                          ps_src_xyzw(kPsRegR, 0u), ps_src_xyzw(kPsRegT, kPsTDiffuse), z);
            ps.emit_arith(kPsOpMul, final_type, final_nr, kPsMaskA, true,
                          ps_src_xyzw(kPsRegR, 0u), ps_src_xyzw(kPsRegT, kPsTDiffuse), z);
        } else if (t0_mod2x) {
            ps.emit_arith(kPsOpMul, kPsRegR, 0u, kPsMaskAll, false,
                          ps_src_xyzw(kPsRegR, 0u), ps_src_xyzw(kPsRegT, kPsTDiffuse), z);
            ps.emit_arith(kPsOpAdd, final_type, final_nr, kPsMaskRgb, true,
                          ps_src_xyzw(kPsRegR, 0u), ps_src_xyzw(kPsRegR, 0u), z);
            ps.emit_arith(kPsOpMov, final_type, final_nr, kPsMaskA, true,
                          ps_src_xyzw(kPsRegR, 0u), z, z);
        } else {
            // Standard GL_MODULATE
            ps.emit_arith(kPsOpMul, final_type, final_nr, kPsMaskAll, true,
                          ps_src_xyzw(kPsRegR, 0u), ps_src_xyzw(kPsRegT, kPsTDiffuse), z);
        }
    } else {
        // Dual-TMU: sample TMU0 -> R0, TMU1 -> R1
        ps.emit_texld(kPsRegR, 0u, 0u, kPsTTex0);
        ps.emit_texld(kPsRegR, 1u, 1u, kPsTTex1);

        // Stage 0: combine R0 with T_DIFFUSE -> R0
        if (t0_add) {
            ps.emit_arith(kPsOpAdd, kPsRegR, 0u, kPsMaskRgb, true,
                          ps_src_xyzw(kPsRegR, 0u), ps_src_xyzw(kPsRegT, kPsTDiffuse), z);
            ps.emit_arith(kPsOpMul, kPsRegR, 0u, kPsMaskA, true,
                          ps_src_xyzw(kPsRegR, 0u), ps_src_xyzw(kPsRegT, kPsTDiffuse), z);
        } else if (t0_mod2x) {
            ps.emit_arith(kPsOpMul, kPsRegR, 0u, kPsMaskAll, false,
                          ps_src_xyzw(kPsRegR, 0u), ps_src_xyzw(kPsRegT, kPsTDiffuse), z);
            ps.emit_arith(kPsOpAdd, kPsRegR, 0u, kPsMaskRgb, true,
                          ps_src_xyzw(kPsRegR, 0u), ps_src_xyzw(kPsRegR, 0u), z);
        } else {
            ps.emit_arith(kPsOpMul, kPsRegR, 0u, kPsMaskAll, true,
                          ps_src_xyzw(kPsRegR, 0u), ps_src_xyzw(kPsRegT, kPsTDiffuse), z);
        }

        // Stage 1: combine R0 with R1 -> final
        if (t1_decal) {
            // GL_DECAL: rgb = R0.rgb + R1.a * (R1.rgb - R0.rgb), a = R0.a
            ps.emit_arith(kPsOpAdd, kPsRegR, 2u, kPsMaskRgb, false,
                          ps_src_xyzw(kPsRegR, 1u), ps_src_xyzw(kPsRegR, 0u, true), z);
            ps.emit_arith(kPsOpMad, final_type, final_nr, kPsMaskRgb, true,
                          ps_src_splat(kPsRegR, 1u, kPsSwizW), ps_src_xyzw(kPsRegR, 2u), ps_src_xyzw(kPsRegR, 0u));
            ps.emit_arith(kPsOpMov, final_type, final_nr, kPsMaskA, true,
                          ps_src_xyzw(kPsRegR, 0u), z, z);
        } else if (t1_add) {
            ps.emit_arith(kPsOpAdd, final_type, final_nr, kPsMaskRgb, true,
                          ps_src_xyzw(kPsRegR, 0u), ps_src_xyzw(kPsRegR, 1u), z);
            ps.emit_arith(kPsOpMul, final_type, final_nr, kPsMaskA, true,
                          ps_src_xyzw(kPsRegR, 0u), ps_src_xyzw(kPsRegR, 1u), z);
        } else if (t1_mod2x) {
            ps.emit_arith(kPsOpMul, kPsRegR, 0u, kPsMaskAll, false,
                          ps_src_xyzw(kPsRegR, 0u), ps_src_xyzw(kPsRegR, 1u), z);
            ps.emit_arith(kPsOpAdd, final_type, final_nr, kPsMaskRgb, true,
                          ps_src_xyzw(kPsRegR, 0u), ps_src_xyzw(kPsRegR, 0u), z);
            ps.emit_arith(kPsOpMov, final_type, final_nr, kPsMaskA, true,
                          ps_src_xyzw(kPsRegR, 0u), z, z);
        } else {
            ps.emit_arith(kPsOpMul, final_type, final_nr, kPsMaskAll, true,
                          ps_src_xyzw(kPsRegR, 0u), ps_src_xyzw(kPsRegR, 1u), z);
        }
    }

    if (color_sum) {
        const uint32_t cs_dst = fog ? kPsRegR : kPsRegOc;
        ps.emit_arith(kPsOpAdd, cs_dst, 0u, kPsMaskRgb, true,
                      ps_src_xyzw(kPsRegR, 0u), ps_src_xyzw(kPsRegT, kPsTSpecular), z);
        if (!fog) {
            ps.emit_arith(kPsOpMov, kPsRegOc, 0u, kPsMaskA, true,
                          ps_src_xyzw(kPsRegR, 0u), z, z);
        }
    }

    if (fog) {
        // Fog blend: oC.rgb = C0.rgb + T_FOG_W.x * (R0.rgb - C0.rgb), oC.a = R0.a
        ps.emit_arith(kPsOpAdd, kPsRegR, 2u, kPsMaskRgb, false,
                      ps_src_xyzw(kPsRegR, 0u), ps_src_xyzw(kPsRegConst, 0u, true), z);
        ps.emit_arith(kPsOpMad, kPsRegOc, 0u, kPsMaskRgb, true,
                      ps_src_splat(kPsRegT, kPsTFogW, kPsSwizX), ps_src_xyzw(kPsRegR, 2u),
                      ps_src_xyzw(kPsRegConst, 0u));
        ps.emit_arith(kPsOpMov, kPsRegOc, 0u, kPsMaskA, true,
                      ps_src_xyzw(kPsRegR, 0u), z, z);
    }

    const uint32_t total_insns = ps.insn_count;
    i915_ring_emit(d, k3dCmdPixelShaderProg | ((total_insns * 3u - 1u) & 0x1FFu));
    for (uint32_t i = 0; i < total_insns * 3u; ++i) {
        i915_ring_emit(d, ps.dwords[i]);
    }
    d->last_ps_key = key;
}

void i915_emit_tex_state(I915Dev* d, uint32_t num_tmus,
                         uint32_t tex0_off, uint32_t tex0_w, uint32_t tex0_h,
                         uint32_t tex1_off, uint32_t tex1_w, uint32_t tex1_h,
                         uint32_t tex1_flags) {
    if (num_tmus == 0u) return;
    const uint32_t st = d->state_flags;
    const uint32_t tex0_sf = st & (abi::k3dStateTexFilterLin | abi::k3dStateTexClampU |
                                   abi::k3dStateTexClampV | abi::k3dStateTexMirrorU |
                                   abi::k3dStateTexMirrorV | abi::k3dStateTexMipmap);
    const uint32_t cur_tex_flags = ((num_tmus & 3u) << 28) | tex0_sf |
                                   ((num_tmus >= 2u) ? (tex1_flags & 0x7Fu) : 0u);
    if (d->cache_valid &&
        d->last_tex_flags == cur_tex_flags &&
        d->last_tex0_off == tex0_off && d->last_tex0_w == tex0_w && d->last_tex0_h == tex0_h &&
        (num_tmus < 2u || (d->last_tex1_off == tex1_off && d->last_tex1_w == tex1_w && d->last_tex1_h == tex1_h))) {
        return;
    }

    const uint32_t mask = (num_tmus >= 2u) ? 0x3u : 0x1u;

    // 1. 3DSTATE_MAP_STATE
    i915_ring_emit(d, k3dCmdMapState | (3u * num_tmus));
    i915_ring_emit(d, mask);

    auto emit_map = [&](uint32_t unit, uint32_t off, uint32_t w, uint32_t h) {
        const I915TexMeta& tm = d->tex_meta[unit];
        uint32_t fmt_bits = (3u << 7) | (3u << 3); // MAPSURF_32BIT | MT_32BIT_ARGB8888
        uint32_t bpp_bytes = 4u;
        if (tm.fmt == 1u) {
            fmt_bits = (2u << 7) | (0u << 3); // MAPSURF_16BIT | MT_16BIT_RGB565
            bpp_bytes = 2u;
        } else if (tm.fmt == 2u) {
            fmt_bits = (2u << 7) | (2u << 3); // MAPSURF_16BIT | MT_16BIT_ARGB4444
            bpp_bytes = 2u;
        } else if (tm.fmt == 3u) {
            fmt_bits = (2u << 7) | (1u << 3); // MAPSURF_16BIT | MT_16BIT_ARGB1555
            bpp_bytes = 2u;
        }
        const uint32_t pitch_dwords = ((w * bpp_bytes) + 3u) >> 2;
        const uint32_t max_lod = (tm.mip_levels > 1u) ? (tm.mip_levels - 1u) : 0u;
        const uint32_t ms3 = (((h - 1u) & 0x7FFu) << 21) | (((w - 1u) & 0x7FFu) << 10) | fmt_bits;
        const uint32_t ms4 = (((pitch_dwords > 0u ? pitch_dwords - 1u : 0u) & 0x7FFu) << 21) |
                             ((max_lod & 0x3Fu) << 10);
        i915_ring_emit(d, off & ~3u);
        i915_ring_emit(d, ms3);
        i915_ring_emit(d, ms4);
    };

    emit_map(0u, tex0_off, tex0_w, tex0_h);
    if (num_tmus >= 2u) {
        emit_map(1u, tex1_off, tex1_w, tex1_h);
    }

    // 2. 3DSTATE_SAMPLER_STATE
    i915_ring_emit(d, k3dCmdSamplerState | (3u * num_tmus));
    i915_ring_emit(d, mask);

    auto emit_sampler = [&](uint32_t unit, bool lin, bool mip, uint32_t wrap_u, uint32_t wrap_v) {
        const uint32_t filt = lin ? 1u : 0u;
        const uint32_t mipf = (mip && d->tex_meta[unit].mip_levels > 1u) ? (lin ? 3u : 1u) : 0u;
        const uint32_t ss2 = (mipf << 24) | (filt << 20) | (filt << 17);
        const uint32_t ss3 = ((wrap_u & 7u) << 15) | ((wrap_v & 7u) << 12) | (2u << 9); // normalized coords
        i915_ring_emit(d, ss2);
        i915_ring_emit(d, ss3);
        i915_ring_emit(d, 0u); // border color
    };

    const uint32_t wrap0_u = (st & abi::k3dStateTexClampU) ? 2u : ((st & abi::k3dStateTexMirrorU) ? 1u : 0u);
    const uint32_t wrap0_v = (st & abi::k3dStateTexClampV) ? 2u : ((st & abi::k3dStateTexMirrorV) ? 1u : 0u);
    emit_sampler(0u, (st & abi::k3dStateTexFilterLin) != 0u, (st & abi::k3dStateTexMipmap) != 0u, wrap0_u, wrap0_v);

    if (num_tmus >= 2u) {
        const uint32_t wrap1_u = (tex1_flags & abi::kDualTex1ClampU) ? 2u : 0u;
        const uint32_t wrap1_v = (tex1_flags & abi::kDualTex1ClampV) ? 2u : 0u;
        emit_sampler(1u, (tex1_flags & abi::kDualTex1FilterLin) != 0u,
                     (tex1_flags & abi::kDualTex1Mipmap) != 0u, wrap1_u, wrap1_v);
    }

    d->last_tex0_off = tex0_off;
    d->last_tex0_w   = tex0_w;
    d->last_tex0_h   = tex0_h;
    if (num_tmus >= 2u) {
        d->last_tex1_off = tex1_off;
        d->last_tex1_w   = tex1_w;
        d->last_tex1_h   = tex1_h;
    }
    d->last_tex_flags = cur_tex_flags;
}

void i915_emit_3d_pipeline(I915Dev* d, uint32_t dst_vram_off, uint32_t pitch_px,
                           uint32_t z_vram_off, bool z_write,
                           uint32_t num_tmus, bool has_spec_fog,
                           uint32_t tex0_off, uint32_t tex0_w, uint32_t tex0_h,
                           uint32_t tex1_off, uint32_t tex1_w, uint32_t tex1_h,
                           uint32_t tex1_flags) {
    const bool use_z = (z_vram_off != 0xFFFFFFFFu);
    const uint32_t color_pitch_bytes = pitch_px * 4u;
    const uint32_t depth_pitch_bytes = d->z_is_24s8 ? (pitch_px * 4u) : (pitch_px * 2u);
    const uint32_t w = d->base.width ? d->base.width : 1024u;
    const uint32_t h = d->base.height ? d->base.height : 768u;
    const uint32_t st = d->state_flags;
    d->pipe_valid = false;

    if (d->last_engine == 1u) {
        i915_ring_emit(d, kMiFlush);
        d->cache_valid = false;
    }
    d->last_engine = 2u;

    const uint32_t dst_aligned = dst_vram_off & ~0x3Fu;
    const uint32_t z_aligned = z_vram_off & ~0x3Fu;

    // 1. Color & Depth Buffer Info
    if (!d->cache_valid || d->last_dst_off != dst_aligned || d->last_pitch != pitch_px) {
        i915_ring_emit(d, k3dCmdBufInfo);
        i915_ring_emit(d, kBuf3dIdColorBack | (color_pitch_bytes & 0x3FFCu));
        i915_ring_emit(d, dst_aligned);
        d->last_dst_off = dst_aligned;
    }

    if (use_z && (!d->cache_valid || d->last_z_off != z_aligned || d->last_pitch != pitch_px || d->last_z24s8 != d->z_is_24s8)) {
        i915_ring_emit(d, k3dCmdBufInfo);
        i915_ring_emit(d, kBuf3dIdDepth | (depth_pitch_bytes & 0x3FFCu));
        i915_ring_emit(d, z_aligned);
        d->last_z_off = z_aligned;
    }

    // 2. Destination Buffer Variables
    if (!d->cache_valid || d->last_z24s8 != d->z_is_24s8) {
        const uint32_t dst_vars = kDstOrgHortBiasHalf | kDstOrgVertBiasHalf | kColrBufArgb8888 |
                                  (d->z_is_24s8 ? kDepthFrmt24Fixed8Other : kDepthFrmt16Fixed);
        i915_ring_emit(d, k3dCmdDstBufVars);
        i915_ring_emit(d, dst_vars);
        d->last_z24s8 = d->z_is_24s8;
    }
    d->last_pitch = pitch_px;

    // 3. Draw Rectangle, Rasterization Rules, Coordinate Bindings & Scissor Rectangle
    if (!d->cache_valid) {
        // OpenGL pixel-center & top-left fill convention
        i915_ring_emit(d, k3dCmdRasterRules | (1u << 12) | (1u << 10) | (1u << 8) | (0u << 0));
        // Default 1:1 texture coordinate set bindings (TC0 -> S0, TC1 -> S1)
        i915_ring_emit(d, k3dCmdCoordSetBindings | (1u << 3) | (0u << 0));
        // Clear stale stipple / logic-op modes
        i915_ring_emit(d, k3dCmdModes4);
        i915_ring_emit(d, k3dCmdDrawRect);
        i915_ring_emit(d, 0u);
        i915_ring_emit(d, 0u);
        i915_ring_emit(d, (((h - 1u) & 0xFFFFu) << 16) | ((w - 1u) & 0xFFFFu));
        i915_ring_emit(d, 0u);
    }

    const bool sc_on = ((st & abi::k3dStateScissor) != 0u) && d->sc_w > 0u && d->sc_h > 0u;
    if (sc_on) {
        const uint32_t x0 = d->sc_x;
        const uint32_t y0 = d->sc_y;
        const uint32_t x1 = d->sc_x + d->sc_w - 1u;
        const uint32_t y1 = d->sc_y + d->sc_h - 1u;
        const uint32_t sc_xy = ((y0 & 0xFFFFu) << 16) | (x0 & 0xFFFFu);
        const uint32_t sc_wh = ((y1 & 0xFFFFu) << 16) | (x1 & 0xFFFFu);
        if (!d->cache_valid || !d->last_sc_en || d->last_sc_xy != sc_xy || d->last_sc_wh != sc_wh) {
            i915_ring_emit(d, k3dCmdScissorRect0);
            i915_ring_emit(d, sc_xy);
            i915_ring_emit(d, sc_wh);
            i915_ring_emit(d, k3dCmdScissorEnable | 1u);
            d->last_sc_en = true;
            d->last_sc_xy = sc_xy;
            d->last_sc_wh = sc_wh;
        }
    } else if (!d->cache_valid || d->last_sc_en) {
        i915_ring_emit(d, k3dCmdScissorEnable);
        d->last_sc_en = false;
    }

    // 4. LOAD_STATE_IMMEDIATE_1 (S2, S4, S5, S6, S7)
    const uint32_t s2 = (num_tmus == 0u) ? 0xFFFFFFFFu
                      : ((num_tmus == 1u) ? 0xFFFFFFF0u : 0xFFFFFF00u);
    uint32_t s4 = kS4VfmtXyzw | kS4VfmtColor | kS4CullModeNone | (1u << 16);
    if (has_spec_fog) s4 |= kS4VfmtSpecFog;

    const bool stencil_on = use_z && d->z_is_24s8 && ((st & abi::k3dStateStencilTest) != 0u);
    uint32_t s5 = 0u;
    if (stencil_on) {
        s5 = (static_cast<uint32_t>(d->stencil_ref) << 24) |
             (static_cast<uint32_t>(d->stencil_mask) << 16) |
             (static_cast<uint32_t>(d->stencil_writemask) << 8) |
             kS5StencilTestEn |
             (d->stencil_writemask != 0u ? kS5StencilWriteEn : 0u);
    }

    uint32_t s6 = kS6ColorWriteEn;
    if ((st & abi::k3dStateAlphaTest) != 0u) {
        s6 |= kS6AlphaTestEn |
              (i915_map_cmp_func(d->alpha_func) << 28) |
              (static_cast<uint32_t>(d->alpha_ref) << 20);
    }
    if (use_z) {
        s6 |= kS6DepthTestEn | (i915_depth_cmp_func(st) << 16);
        if (z_write) s6 |= kS6DepthWriteEn;
    }
    if ((st & abi::k3dStateBlend) != 0u) {
        uint32_t src_f = kBlendSrcAlpha;
        uint32_t dst_f = kBlendInvSrcAlpha;
        if ((st & abi::k3dStateBlendMul2x) != 0u) {
            src_f = kBlendDstColor;
            dst_f = kBlendSrcColor;
        } else if ((st & abi::k3dStateBlendMul) != 0u) {
            src_f = kBlendDstColor;
            dst_f = kBlendZero;
        } else if ((st & abi::k3dStateBlendSrcCol) != 0u) {
            src_f = kBlendInvDstColor;
            dst_f = kBlendInvSrcColor;
        } else if ((st & abi::k3dStateBlendDstA) != 0u) {
            src_f = kBlendDstAlpha;
            dst_f = kBlendInvDstAlpha;
        } else if ((st & abi::k3dStateBlendAdd) != 0u) {
            src_f = kBlendOne;
            dst_f = kBlendOne;
        }
        s6 |= kS6CbufBlendEn | (src_f << 8) | (dst_f << 4);
    }

    uint32_t s7 = 0u;
    if (stencil_on) {
        s7 = (i915_map_cmp_func(d->stencil_func) << 29) |
             (i915_map_stencil_op(d->stencil_sfail) << 26) |
             (i915_map_stencil_op(d->stencil_zfail) << 23) |
             (i915_map_stencil_op(d->stencil_zpass) << 20);
    }

    if (!d->cache_valid || s2 != d->last_s2 || s4 != d->last_s4 || s5 != d->last_s5 ||
        s6 != d->last_s6 || s7 != d->last_s7) {
        i915_ring_emit(d, k3dCmdLoadStateImm1 | kI1LoadS2 | kI1LoadS4 | kI1LoadS5 | kI1LoadS6 | kI1LoadS7 | 4u);
        i915_ring_emit(d, s2);
        i915_ring_emit(d, s4);
        i915_ring_emit(d, s5);
        i915_ring_emit(d, s6);
        i915_ring_emit(d, s7);
        d->last_s2 = s2;
        d->last_s4 = s4;
        d->last_s5 = s5;
        d->last_s6 = s6;
        d->last_s7 = s7;
    }

    // 5. Texture Map & Sampler State + Programmable Pixel Shader
    i915_emit_tex_state(d, num_tmus, tex0_off, tex0_w, tex0_h, tex1_off, tex1_w, tex1_h, tex1_flags);
    i915_emit_pixel_shader(d, num_tmus, tex1_flags);
    d->cache_valid = true;
}

// --- Hardware 3D Draw Hooks ---
bool i915_hw_draw_gouraud_tri(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                              uint32_t z_vram_off, bool z_write,
                              int32_t x0, int32_t y0, int32_t z0, uint32_t rgb0,
                              int32_t x1, int32_t y1, int32_t z1, uint32_t rgb1,
                              int32_t x2, int32_t y2, int32_t z2, uint32_t rgb2) {
    auto* d = reinterpret_cast<I915Dev*>(self);
    if (!d->ring_ready || pitch_px == 0u || dst_vram_off >= d->base.vram_bytes) return false;
    const bool use_z = (z_vram_off != 0xFFFFFFFFu);
    if (use_z && z_vram_off >= d->base.vram_bytes) return false;

    const bool fog = d->fog_enabled;
    const uint32_t vtx_dwords = fog ? 6u : 5u;
    if (!i915_ring_wait_space(d, 192u + 3u * vtx_dwords)) return false;

    i915_emit_3d_pipeline(d, dst_vram_off, pitch_px, z_vram_off, z_write,
                          0u, fog, 0u, 0u, 0u, 0u, 0u, 0u, 0u);

    const uint32_t total_vtx_dw = 3u * vtx_dwords;
    i915_ring_emit(d, k3dCmdPrimitive | ((total_vtx_dw - 1u) & 0x3FFFFu));

    auto emit_v = [&](int32_t vx, int32_t vy, int32_t vz, uint32_t rgb) {
        const float zf = static_cast<float>(vz < 0 ? 0 : (vz > 65535 ? 65535 : vz)) * (1.0f / 65535.0f);
        i915_ring_emit(d, f32_to_u32(static_cast<float>(vx)));
        i915_ring_emit(d, f32_to_u32(static_cast<float>(vy)));
        i915_ring_emit(d, f32_to_u32(zf));
        i915_ring_emit(d, f32_to_u32(1.0f));
        i915_ring_emit(d, (rgb & 0xFF000000u) ? rgb : (0xFF000000u | rgb));
        if (fog) i915_ring_emit(d, 0xFF000000u);
    };
    emit_v(x0, y0, z0, rgb0);
    emit_v(x1, y1, z1, rgb1);
    emit_v(x2, y2, z2, rgb2);
    i915_ring_commit(d);
    return true;
}

bool i915_hw_draw_tex_tri(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                          uint32_t z_vram_off, bool z_write,
                          uint32_t tex_vram_off, uint32_t tex_w, uint32_t tex_h,
                          int32_t x0, int32_t y0, int32_t z0, uint32_t rgb0, int32_t u0, int32_t v0, int32_t q0,
                          int32_t x1, int32_t y1, int32_t z1, uint32_t rgb1, int32_t u1, int32_t v1, int32_t q1,
                          int32_t x2, int32_t y2, int32_t z2, uint32_t rgb2, int32_t u2, int32_t v2, int32_t q2) {
    abi::GpuTexVertex3dZ verts[3]{
        {x0, y0, z0, rgb0, u0, v0, q0},
        {x1, y1, z1, rgb1, u1, v1, q1},
        {x2, y2, z2, rgb2, u2, v2, q2},
    };
    return self->hw_draw_tex_tris(self, dst_vram_off, pitch_px, z_vram_off, z_write,
                                  tex_vram_off, tex_w, tex_h, verts, 1u);
}

bool i915_hw_draw_tex_tris(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                           uint32_t z_vram_off, bool z_write,
                           uint32_t tex_vram_off, uint32_t tex_w, uint32_t tex_h,
                           const abi::GpuTexVertex3dZ* verts, uint32_t tri_count) {
    auto* d = reinterpret_cast<I915Dev*>(self);
    if (!d->ring_ready || !verts || tri_count == 0u || pitch_px == 0u) return false;
    if (tex_w == 0u || tex_h == 0u || tex_w > 2048u || tex_h > 2048u) return false;
    if (dst_vram_off >= d->base.vram_bytes || tex_vram_off >= d->base.vram_bytes) return false;
    const bool use_z = (z_vram_off != 0xFFFFFFFFu);
    if (use_z && z_vram_off >= d->base.vram_bytes) return false;

    const bool fog = d->fog_enabled;
    const uint32_t vtx_dwords = fog ? 8u : 7u; // XYZW + COLOR + [SPEC_FOG] + UV0
    const uint32_t max_tris_per_chunk = 128u;
    const float inv_65536 = 1.0f / 65536.0f;

    uint32_t done = 0u;
    while (done < tri_count) {
        const uint32_t batch = (tri_count - done > max_tris_per_chunk) ? max_tris_per_chunk : (tri_count - done);
        const uint32_t vtx_total_dw = batch * 3u * vtx_dwords;
        const uint32_t resets_before = d->ring_reset_count;
        if (!i915_ring_wait_space(d, 192u + vtx_total_dw)) return false;

        if (done == 0u || d->ring_reset_count != resets_before) {
            i915_emit_3d_pipeline(d, dst_vram_off, pitch_px, z_vram_off, z_write,
                                  1u, fog, tex_vram_off, tex_w, tex_h, 0u, 0u, 0u, 0u);
        }

        i915_ring_emit(d, k3dCmdPrimitive | ((vtx_total_dw - 1u) & 0x3FFFFu));
        const abi::GpuTexVertex3dZ* vp = verts + done * 3u;
        for (uint32_t i = 0; i < batch * 3u; ++i) {
            const auto& v = vp[i];
            const float zf = static_cast<float>(v.z < 0 ? 0 : (v.z > 65535 ? 65535 : v.z)) * (1.0f / 65535.0f);
            const float wf = (v.q > 0) ? (static_cast<float>(v.q) * inv_65536) : 1.0f;
            i915_ring_emit(d, f32_to_u32(static_cast<float>(v.x)));
            i915_ring_emit(d, f32_to_u32(static_cast<float>(v.y)));
            i915_ring_emit(d, f32_to_u32(zf));
            i915_ring_emit(d, f32_to_u32(wf));
            i915_ring_emit(d, (v.rgb & 0xFF000000u) ? v.rgb : (0xFF000000u | v.rgb));
            if (fog) i915_ring_emit(d, 0xFF000000u);
            i915_ring_emit(d, f32_to_u32(static_cast<float>(v.u) * inv_65536));
            i915_ring_emit(d, f32_to_u32(static_cast<float>(v.v) * inv_65536));
        }
        i915_ring_commit(d);
        done += batch;
    }
    return true;
}

bool i915_hw_draw_dual_tex_tris(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                                uint32_t z_vram_off, bool z_write,
                                uint32_t tex0_vram_off, uint32_t tex0_w, uint32_t tex0_h,
                                uint32_t tex1_vram_off, uint32_t tex1_w, uint32_t tex1_h,
                                uint32_t tex1_flags,
                                const abi::GpuDualTexVertex3dZ* verts, uint32_t tri_count) {
    auto* d = reinterpret_cast<I915Dev*>(self);
    if (!d->ring_ready || !verts || tri_count == 0u || pitch_px == 0u) return false;
    if (tex0_w == 0u || tex0_h == 0u || tex0_w > 2048u || tex0_h > 2048u) return false;
    if (tex1_w == 0u || tex1_h == 0u || tex1_w > 2048u || tex1_h > 2048u) return false;
    if (dst_vram_off >= d->base.vram_bytes || tex0_vram_off >= d->base.vram_bytes ||
        tex1_vram_off >= d->base.vram_bytes) return false;
    const bool use_z = (z_vram_off != 0xFFFFFFFFu);
    if (use_z && z_vram_off >= d->base.vram_bytes) return false;

    const bool fog = d->fog_enabled;
    const uint32_t vtx_dwords = fog ? 10u : 9u; // XYZW + COLOR + [SPEC_FOG] + UV0 + UV1
    const uint32_t max_tris_per_chunk = 96u;
    const float inv_65536 = 1.0f / 65536.0f;

    uint32_t done = 0u;
    while (done < tri_count) {
        const uint32_t batch = (tri_count - done > max_tris_per_chunk) ? max_tris_per_chunk : (tri_count - done);
        const uint32_t vtx_total_dw = batch * 3u * vtx_dwords;
        const uint32_t resets_before = d->ring_reset_count;
        if (!i915_ring_wait_space(d, 192u + vtx_total_dw)) return false;

        if (done == 0u || d->ring_reset_count != resets_before) {
            i915_emit_3d_pipeline(d, dst_vram_off, pitch_px, z_vram_off, z_write,
                                  2u, fog, tex0_vram_off, tex0_w, tex0_h,
                                  tex1_vram_off, tex1_w, tex1_h, tex1_flags);
        }

        i915_ring_emit(d, k3dCmdPrimitive | ((vtx_total_dw - 1u) & 0x3FFFFu));
        const abi::GpuDualTexVertex3dZ* vp = verts + done * 3u;
        for (uint32_t i = 0; i < batch * 3u; ++i) {
            const auto& v = vp[i];
            const float zf = static_cast<float>(v.z < 0 ? 0 : (v.z > 65535 ? 65535 : v.z)) * (1.0f / 65535.0f);
            const float wf = (v.q > 0) ? (static_cast<float>(v.q) * inv_65536) : 1.0f;
            i915_ring_emit(d, f32_to_u32(static_cast<float>(v.x)));
            i915_ring_emit(d, f32_to_u32(static_cast<float>(v.y)));
            i915_ring_emit(d, f32_to_u32(zf));
            i915_ring_emit(d, f32_to_u32(wf));
            i915_ring_emit(d, (v.rgb & 0xFF000000u) ? v.rgb : (0xFF000000u | v.rgb));
            if (fog) i915_ring_emit(d, 0xFF000000u);
            i915_ring_emit(d, f32_to_u32(static_cast<float>(v.u0) * inv_65536));
            i915_ring_emit(d, f32_to_u32(static_cast<float>(v.v0) * inv_65536));
            i915_ring_emit(d, f32_to_u32(static_cast<float>(v.u1) * inv_65536));
            i915_ring_emit(d, f32_to_u32(static_cast<float>(v.v1) * inv_65536));
        }
        i915_ring_commit(d);
        done += batch;
    }
    return true;
}

bool i915_hw_draw_tex_tris_f(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                             uint32_t z_vram_off, bool z_write,
                             uint32_t tex_vram_off, uint32_t tex_w, uint32_t tex_h,
                             const abi::GpuWarpVtx1F* verts, uint32_t tri_count) {
    auto* d = reinterpret_cast<I915Dev*>(self);
    if (!d->ring_ready || !verts || tri_count == 0u || pitch_px == 0u) return false;
    if (tex_w == 0u || tex_h == 0u || tex_w > 2048u || tex_h > 2048u) return false;
    if (dst_vram_off >= d->base.vram_bytes || tex_vram_off >= d->base.vram_bytes) return false;
    const bool use_z = (z_vram_off != 0xFFFFFFFFu);
    if (use_z && z_vram_off >= d->base.vram_bytes) return false;

    // GpuWarpVtx1F (8 dwords: x, y, z, rhw, color, specular/fog, u0, v0) matches Gen3 S4+S2 directly.
    const uint32_t vtx_dwords = 8u;
    const uint32_t max_tris_per_chunk = 128u;
    uint32_t done = 0u;
    while (done < tri_count) {
        const uint32_t batch = (tri_count - done > max_tris_per_chunk) ? max_tris_per_chunk : (tri_count - done);
        const uint32_t vtx_total_dw = batch * 3u * vtx_dwords;
        const uint32_t resets_before = d->ring_reset_count;
        if (!i915_ring_wait_space(d, 192u + vtx_total_dw)) return false;

        if (done == 0u || d->ring_reset_count != resets_before) {
            i915_emit_3d_pipeline(d, dst_vram_off, pitch_px, z_vram_off, z_write,
                                  1u, true, tex_vram_off, tex_w, tex_h, 0u, 0u, 0u, 0u);
        }

        i915_ring_emit(d, k3dCmdPrimitive | ((vtx_total_dw - 1u) & 0x3FFFFu));
        const auto* src = reinterpret_cast<const uint32_t*>(verts + done * 3u);
        for (uint32_t i = 0; i < vtx_total_dw; ++i) {
            i915_ring_emit(d, src[i]);
        }
        i915_ring_commit(d);
        done += batch;
    }
    return true;
}

bool i915_hw_draw_dual_tex_tris_f(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                                  uint32_t z_vram_off, bool z_write,
                                  uint32_t tex0_vram_off, uint32_t tex0_w, uint32_t tex0_h,
                                  uint32_t tex1_vram_off, uint32_t tex1_w, uint32_t tex1_h,
                                  uint32_t tex1_flags,
                                  const abi::GpuWarpVtx2F* verts, uint32_t tri_count) {
    auto* d = reinterpret_cast<I915Dev*>(self);
    if (!d->ring_ready || !verts || tri_count == 0u || pitch_px == 0u) return false;
    if (tex0_w == 0u || tex0_h == 0u || tex0_w > 2048u || tex0_h > 2048u) return false;
    if (tex1_w == 0u || tex1_h == 0u || tex1_w > 2048u || tex1_h > 2048u) return false;
    if (dst_vram_off >= d->base.vram_bytes || tex0_vram_off >= d->base.vram_bytes ||
        tex1_vram_off >= d->base.vram_bytes) return false;
    const bool use_z = (z_vram_off != 0xFFFFFFFFu);
    if (use_z && z_vram_off >= d->base.vram_bytes) return false;

    // GpuWarpVtx2F (10 dwords: x, y, z, rhw, color, specular/fog, u0, v0, u1, v1) matches Gen3 S4+S2 directly.
    const uint32_t vtx_dwords = 10u;
    const uint32_t max_tris_per_chunk = 96u;
    uint32_t done = 0u;
    while (done < tri_count) {
        const uint32_t batch = (tri_count - done > max_tris_per_chunk) ? max_tris_per_chunk : (tri_count - done);
        const uint32_t vtx_total_dw = batch * 3u * vtx_dwords;
        const uint32_t resets_before = d->ring_reset_count;
        if (!i915_ring_wait_space(d, 192u + vtx_total_dw)) return false;

        if (done == 0u || d->ring_reset_count != resets_before) {
            i915_emit_3d_pipeline(d, dst_vram_off, pitch_px, z_vram_off, z_write,
                                  2u, true, tex0_vram_off, tex0_w, tex0_h,
                                  tex1_vram_off, tex1_w, tex1_h, tex1_flags);
        }

        i915_ring_emit(d, k3dCmdPrimitive | ((vtx_total_dw - 1u) & 0x3FFFFu));
        const auto* src = reinterpret_cast<const uint32_t*>(verts + done * 3u);
        for (uint32_t i = 0; i < vtx_total_dw; ++i) {
            i915_ring_emit(d, src[i]);
        }
        i915_ring_commit(d);
        done += batch;
    }
    return true;
}

bool i915_hw_upload_tex(FbDev* self, uint32_t tex_vram_off, uint32_t tex_w, uint32_t tex_h,
                        uint32_t x, uint32_t y, uint32_t w, uint32_t h,
                        const uint32_t* pixels) {
    auto* d = reinterpret_cast<I915Dev*>(self);
    if (!upload_tex_linear(d->base.pixels, d->base.vram_bytes, tex_vram_off, tex_w, tex_h,
                           x, y, w, h, pixels)) {
        return false;
    }
    i915_mb();
    if (d->ring_ready && d->last_engine == 2u) {
        if (i915_ring_wait_space(d, 2u)) {
            i915_ring_emit(d, kMiFlush); // Invalidate Gen3 texture & map caches
            i915_ring_commit(d);
        }
    }
    return true;
}

// Minimal TGSI Fragment Shader -> Intel Gen3 Pixel Shader ISA compiler
bool i915_map_tgsi_reg(const TgsiReg& reg, uint32_t* out_type, uint32_t* out_nr,
                       uint32_t* out_mask, PsSrc* out_src) {
    uint32_t rtype = kPsRegR;
    uint32_t rnr = reg.idx;
    switch (reg.file) {
        case TgsiRegFile::kOut:   rtype = kPsRegOc; rnr = 0u; break;
        case TgsiRegFile::kTemp:  rtype = kPsRegR;  rnr &= 3u; break;
        case TgsiRegFile::kIn:
            rtype = kPsRegT;
            if (rnr == 0u)      rnr = kPsTDiffuse;
            else if (rnr == 1u) rnr = kPsTTex0;
            else if (rnr == 2u) rnr = kPsTTex1;
            else if (rnr == 3u) rnr = kPsTSpecular;
            break;
        case TgsiRegFile::kConst: rtype = kPsRegConst; break;
        case TgsiRegFile::kSamp:  rtype = kPsRegS; break;
        default: return false;
    }
    PsSrc src{};
    src.type = rtype;
    src.nr = rnr;
    const uint32_t neg_bit = reg.neg ? kPsNegate : 0u;
    src.x = static_cast<uint32_t>(reg.swiz[0]) | neg_bit;
    src.y = static_cast<uint32_t>(reg.swiz[1]) | neg_bit;
    src.z = static_cast<uint32_t>(reg.swiz[2]) | neg_bit;
    src.w = static_cast<uint32_t>(reg.swiz[3]) | neg_bit;

    if (out_type) *out_type = rtype;
    if (out_nr)   *out_nr = rnr;
    if (out_mask) *out_mask = reg.mask;
    if (out_src)  *out_src = src;
    return true;
}

bool i915_hw_create_shader(FbDev* self, uint32_t shader_id, uint32_t stage,
                           const char* tgsi, size_t len) {
    auto* d = reinterpret_cast<I915Dev*>(self);
    // Stage 1 = fragment shader (Gen3 has programmable pixel shaders, fixed-function vertex pipeline)
    if (stage != 1u || shader_id == 0u || !tgsi || len == 0u) return false;

    PsBuilder ps{};
    ps.emit_dcl_t(kPsTDiffuse, kPsMaskAll);
    ps.emit_dcl_t(kPsTTex0, 0x3u);
    ps.emit_dcl_s(0u);
    ps.emit_dcl_t(kPsTTex1, 0x3u);
    ps.emit_dcl_s(1u);
    const PsSrc z = ps_src_zero();

    size_t pos = 0;
    uint32_t emitted = 0u;
    while (pos < len && ps.insn_count < 31u) {
        size_t nl = pos;
        while (nl < len && tgsi[nl] != '\n') ++nl;
        TgsiInsn ins{};
        const bool ok = tgsi_parse_line(tgsi + pos, nl - pos, &ins);
        pos = (nl < len) ? (nl + 1u) : len;
        if (!ok) continue;

        if (ins.op == TgsiOp::kKil && ins.num_ops >= 1u) {
            uint32_t dt = 0, dn = 0;
            if (i915_map_tgsi_reg(ins.ops[0], &dt, &dn, nullptr, nullptr)) {
                ps.emit_arith(kPsOpTexkill, dt, dn, kPsMaskAll, false, z, z, z);
                ++emitted;
            }
            continue;
        }
        if (ins.op == TgsiOp::kTex && ins.num_ops >= 3u) {
            uint32_t dt = 0, dn = 0, tt = 0, tn = 0, st = 0, sn = 0;
            if (i915_map_tgsi_reg(ins.ops[0], &dt, &dn, nullptr, nullptr) &&
                i915_map_tgsi_reg(ins.ops[1], &tt, &tn, nullptr, nullptr) &&
                i915_map_tgsi_reg(ins.ops[2], &st, &sn, nullptr, nullptr)) {
                ps.emit_texld(dt, dn, sn & 0xFu, tn & 0x1Fu);
                ++emitted;
            }
            continue;
        }

        uint32_t ps_op = 0xFFu;
        bool is_sub = false;
        switch (ins.op) {
            case TgsiOp::kMov: ps_op = kPsOpMov; break;
            case TgsiOp::kAdd: ps_op = kPsOpAdd; break;
            case TgsiOp::kSub: ps_op = kPsOpAdd; is_sub = true; break;
            case TgsiOp::kMul: ps_op = kPsOpMul; break;
            case TgsiOp::kMad: ps_op = kPsOpMad; break;
            case TgsiOp::kDp3: ps_op = kPsOpDp3; break;
            case TgsiOp::kDp4: ps_op = kPsOpDp4; break;
            case TgsiOp::kMax: ps_op = kPsOpMax; break;
            case TgsiOp::kMin: ps_op = kPsOpMin; break;
            case TgsiOp::kRcp: ps_op = kPsOpRcp; break;
            case TgsiOp::kRsq: ps_op = kPsOpRsq; break;
            default: break;
        }
        if (ps_op != 0xFFu && ins.num_ops >= 2u) {
            uint32_t dt = 0, dn = 0, dmask = kPsMaskAll;
            PsSrc s0 = z, s1 = z, s2 = z;
            if (!i915_map_tgsi_reg(ins.ops[0], &dt, &dn, &dmask, nullptr)) continue;
            if (!i915_map_tgsi_reg(ins.ops[1], nullptr, nullptr, nullptr, &s0)) continue;
            if (ins.num_ops >= 3u) (void)i915_map_tgsi_reg(ins.ops[2], nullptr, nullptr, nullptr, &s1);
            if (ins.num_ops >= 4u) (void)i915_map_tgsi_reg(ins.ops[3], nullptr, nullptr, nullptr, &s2);
            if (is_sub) {
                s1.x ^= kPsNegate; s1.y ^= kPsNegate; s1.z ^= kPsNegate; s1.w ^= kPsNegate;
            }
            ps.emit_arith(ps_op, dt, dn, dmask, ins.sat, s0, s1, s2);
            ++emitted;
        }
    }
    if (emitted == 0u) return false;

    size_t slot = kMaxI915Shaders;
    for (size_t i = 0; i < kMaxI915Shaders; ++i) {
        if (d->shaders[i].valid && d->shaders[i].id == shader_id) { slot = i; break; }
        if (!d->shaders[i].valid && slot == kMaxI915Shaders) slot = i;
    }
    if (slot >= kMaxI915Shaders) slot = 0u;
    d->shaders[slot].valid = true;
    d->shaders[slot].id = shader_id;
    d->shaders[slot].insn_count = ps.insn_count;
    for (uint32_t i = 0; i < ps.insn_count * 3u; ++i) d->shaders[slot].dwords[i] = ps.dwords[i];
    if (d->bound_fs_id == shader_id) d->last_ps_key = 0xFFFFFFFFu;
    return true;
}

bool i915_hw_bind_shader(FbDev* self, uint32_t stage, uint32_t shader_id) {
    auto* d = reinterpret_cast<I915Dev*>(self);
    if (stage != 1u) return false;
    d->bound_fs_id = shader_id;
    d->last_ps_key = 0xFFFFFFFFu;
    return true;
}

// --- PipeLevel::kFixed: triangles of the shared T&L layer, clears, textures and blits of the pipe commands ---

// Address of the first pixel of a surface and its pitch in bytes
bool i915_surface(const I915Dev* d, const pipe::Surface& s, uint32_t& off, uint32_t& pitch) {
    uint64_t at = s.mem.vram;
    const uint64_t end = vram_end(d->base, at);
    if (d->gen == I915Gen::kPnv && d->lvds_active &&
        (at >= end || s.mem.size > end - at)) return false;
    pitch = s.pitch;
    if (!s.pitch) {
        pipe::Texture t;
        t.fmt = s.fmt, t.target = s.target, t.width = s.tex_width, t.height = s.tex_height, t.depth = s.depth, t.levels = s.levels;
        const Layout layout(t, d->gen != I915Gen::kI915);
        at += layout.offset(s.level, s.layer), pitch = layout.pitch;
    }
    if (d->gen == I915Gen::kPnv && d->lvds_active) {
        const uint32_t row = s.width * pipe::fmt_info(s.fmt).bytes;
        if (!s.width || !s.height || row > pitch || at < s.mem.vram ||
            at - s.mem.vram + uint64_t{pitch} * (s.height - 1u) + row > s.mem.size) return false;
    }
    off = static_cast<uint32_t>(at);
    return !(pitch & 3u) && pitch <= kMaxPitch && s.width <= kMaxDim && s.height <= kMaxDim && at + uint64_t{pitch} * s.height <= end;
}

// Part of a w x h target inside the scissor, false: none
bool i915_clip_rect(const pipe::State& st, uint32_t w, uint32_t h, pipe::Rect& r) {
    r = {0, 0, w, h};
    if (!st.scissor_en) return w && h;
    const pipe::Rect& s = st.scissor;
    if (s.x >= w || s.y >= h || !s.w || !s.h) return false;
    r = {s.x, s.y, s.w < w - s.x ? s.w : w - s.x, s.h < h - s.y ? s.h : h - s.y};
    return true;
}

// Size of the target, false: none. Without a colour buffer the depth buffer is in its place, and not written as one.
bool i915_targets(const I915Dev* d, const pipe::Surface& color, const pipe::Surface& zs, pipe::Rect& size, Commands& c) {
    const pipe::Surface& first = color.valid() ? color : zs;
    uint32_t off, pitch, formats = color.valid() ? color_format(color.fmt) : color_format(PipeFmt::kB8G8R8A8Unorm);
    if (!first.valid()) return pipe_decline(d->base, "draw: no target");
    if (!formats) return pipe_decline(d->base, "draw: colour format", static_cast<uint32_t>(color.fmt));
    if (!i915_surface(d, first, off, pitch)) return pipe_decline(d->base, "draw: colour buffer", first.width);
    size = {0, 0, first.width, first.height};
    c.put(k3dCmdBufInfo), c.put(kBuf3dIdColorBack | pitch), c.put(off);
    if (zs.valid()) {
        if (!i915_surface(d, zs, off, pitch)) return pipe_decline(d->base, "draw: depth buffer", zs.width);
        c.put(k3dCmdBufInfo), c.put(kBuf3dIdDepth | pitch), c.put(off);
        if (zs.fmt == PipeFmt::kZ24UnormS8Uint) formats |= kDepthFrmt24Fixed8Other;
        size.w = size.w < zs.width ? size.w : zs.width, size.h = size.h < zs.height ? size.h : zs.height;
    }
    constexpr uint32_t kLodClampFirst = 1u << 28, kNoDepthOffset = 1u << 30;
    c.put(k3dCmdDstBufVars), c.put(kDstOrgHortBiasHalf | kDstOrgVertBiasHalf | kLodClampFirst | formats);
    c.put(k3dCmdDrawRect), c.put(kNoDepthOffset), c.put(0), c.put((size.h - 1u) << 16 | (size.w - 1u)), c.put(0);
    c.close(kTargets);
    return true;
}
// The shader selects the active units. Keep the last installed table
// through untextured draws. If any live entry differs, reload the complete
// active table so the map and sampler masks always cover the program.
static bool table_installed(I915Dev::Table& table, const uint32_t* packet) {
    const uint32_t mask = packet[1];
    const uint32_t* words = packet + 2;
    bool same = !(mask & ~table.mask);
    for (unsigned u = 0; u < kUnits; ++u) {
        if (!(mask & (1u << u))) continue;
        if (!same || __builtin_memcmp(table.words[u], words, 12)) {
            __builtin_memcpy(table.words[u], words, 12);
            same = false;
        }
        words += 3;
    }
    if (!same) table.mask = mask;
    return same;
}

static void changed_immediate(I915Dev* d, const uint32_t* p, const uint32_t* prev) {
    // immediate_state packs S2..S6 in order. S0/S1 are vertex-buffer state.
    uint32_t load = 0, n = 0;
    for (unsigned i = 0; i < 5; ++i)
        if (p[i + 1] != prev[i + 1]) load |= kI1LoadS2 << i, ++n;
    if (!n) return;
    i915_ring_emit(d, k3dCmdLoadStateImm1 | load | (n - 1u));
    for (unsigned i = 0; i < 5; ++i)
        if (load & (kI1LoadS2 << i)) i915_ring_emit(d, p[i + 1]);
}

static void changed_dynamic(I915Dev* d, const uint32_t* p, const uint32_t* prev) {
    // Match dynamic_state's packet boundaries, including the two-word
    // blend colour and stipple commands and the three-word scissor rectangle.
    constexpr unsigned lengths[] = {1, 1, 1, 2, 1, 2, 1, 3};
    for (unsigned n : lengths) {
        if (__builtin_memcmp(p, prev, n * 4u))
            for (unsigned i = 0; i < n; ++i) i915_ring_emit(d, p[i]);
        p += n;
        prev += n;
    }
}

void i915_pipe_state(I915Dev* d, const Commands& c) {
    const bool all = !d->pipe_valid;
    const bool compact = d->gen == I915Gen::kPnv && (pnvtime::options & 2048u);
    const auto start = d->ring_tail;
    const auto& old = d->pipe_state;
    const bool targets = all || !c.same(old, kTargets);
    // The old target may be a texture now. Do not drop engine transitions.
    if (targets || d->last_engine != 2u) i915_ring_emit(d, kMiFlush);
    if (all || !compact) {
        i915_invalidate_cache(d);
        d->tables[0].mask = d->tables[1].mask = 0;
    }
    if (all)
        for (const uint32_t v : kInvariant) i915_ring_emit(d, v);
    uint32_t saved = 0;
    bool changed = false;
    for (uint32_t g = 0; g < kGroups; ++g) {
        if (g == kTargets ? !targets : !all && c.same(old, g)) continue;
        changed = true;
        const auto* p = c.dw + c.begin(g);
        const uint32_t n = c.end[g] - c.begin(g);
        if (!n) continue;
        const auto before = d->ring_tail;
        if (compact && (g == kMaps || g == kSamplers) && table_installed(d->tables[g - kMaps], p)) {
            saved += n * 4u;
            continue;
        }
        if (compact && !all && g == kImmediate && n == 6 && old.end[g] - old.begin(g) == n)
            changed_immediate(d, p, old.dw + old.begin(g));
        else if (compact && !all && g == kDynamic && n == 12 && old.end[g] - old.begin(g) == n)
            changed_dynamic(d, p, old.dw + old.begin(g));
        else
            for (uint32_t i = 0; i < n; ++i) i915_ring_emit(d, p[i]);
        saved += n * 4u - ((d->ring_tail - before) & (d->ring_bytes - 1u));
    }
    if (pnvtime::s.running) {
        pnvtime::s.state_saved += saved;
        pnvtime::s.state_emitted += (d->ring_tail - start) & (d->ring_bytes - 1u);
        if (d->ring_tail == start) ++pnvtime::s.state_hits;
    }
    if (!compact) d->pipe_state = c;
    else if (changed) {
        __builtin_memcpy(d->pipe_state.dw, c.dw, c.n * 4u);
        __builtin_memcpy(d->pipe_state.end, c.end, sizeof(c.end));
        d->pipe_state.n = c.n;
    }
    d->pipe_valid = true;
    d->last_engine = 2u;
}

// Colour, depth and stencil as one rectangle of the 3D engine, with all masks
bool i915_pipe_clear(FbDev* self, pipe::State& st, const pipe::Clear& c) {
    auto* d = reinterpret_cast<I915Dev*>(self);
    const bool all = c.mask & abi::kPipeClearNoMasks;
    const pipe::Surface none{};
    const pipe::Surface &color = (c.mask & abi::kPipeClearColor) && st.ncolor ? st.color[0] : none;
    const pipe::Surface &zs = c.mask & (abi::kPipeClearDepth | abi::kPipeClearStencil) ? st.zs : none;
    if (!color.valid() && !zs.valid()) return true;
    Commands to;
    Fragment f;
    VertexFormat v;
    pipe::Rect size, clip;
    if (color.valid()) f.s6 |= kS6Color, f.s5 |= write_disables(all ? 15u : st.blend[0].color_mask);
    if (zs.valid() && (c.mask & abi::kPipeClearDepth) && (all || st.ds.depth_write)) f.s6 |= kS6DepthTest | kS6DepthWrite;
    if (zs.fmt == PipeFmt::kZ24UnormS8Uint && (c.mask & abi::kPipeClearStencil)) {
        f.s5 |= kS5Stencil | uint32_t{c.stencil} << 16 | 0222u << 4; // replace in every case
        f.modes4 = (f.modes4 & ~255u) | (all ? 255u : st.ds.front.writemask);
    }
    if (!i915_targets(d, color, zs, size, to)) return false;
    if (!i915_clip_rect(st, size.w, size.h, clip)) return true;
    immediate_state(v, f, to), dynamic_state(f, clip, to);
    to.close(kMaps), to.close(kSamplers);
    to.put(k3dCmdPixelShaderConst | 4u), to.put(1), put_constant(to, c.color), to.close(kConstants);
    Program p(to);
    p.result({kRegC, 0}), p.finish(), to.close(kProgram);
    const float x[2] = {static_cast<float>(clip.x), static_cast<float>(clip.x + clip.w)}, y[2] = {static_cast<float>(clip.y), static_cast<float>(clip.y + clip.h)};
    return i915_pipe_tris(d, to, v.dwords, 6, [&](uint32_t i, auto& put) {
        const uint32_t corner = i < 3u ? i : i - 2u; // 0 1 2, 1 2 3
        put(fm::bits(x[corner & 1u])), put(fm::bits(y[corner >> 1])), put(fm::bits(fm::clamp(c.depth, 0.0f, 1.0f))), put(fm::bits(1.0f)), put(0);
    });
}

static bool draw_batch(FbDev* self, const pipe::State& st, const tnl::Batch& b, const gpu::shader::Module* m,
                       const float (*constants)[4], uint32_t count) {
    pnvtime::Scope timing(pnvtime::Driver);
    auto* d = reinterpret_cast<I915Dev*>(self);
    const pipe::Surface none{};
    const pipe::Fixed& ff = *st.ff;
    Commands c;
    pipe::Rect size, clip;
    if (!i915_targets(d, st.ncolor ? st.color[0] : none, st.zs, size, c)) return false;
    if (!i915_clip_rect(st, size.w, size.h, clip)) return true;

    uint32_t units = tnl::tex_units(st), components[kUnits] = {}, projected = 0;
    if (m && (units >> kUnits || ff.fog != abi::PipeFog::kOff || st.ncolor != 1)) return false;
    if (units >> kUnits) note(self, "another texture unit"), units &= (1u << kUnits) - 1u;
    VertexFormat v;
    const bool sum = pipe::color_sum(ff), fog = ff.fog != abi::PipeFog::kOff;
    if (sum) v.specular();
    if (fog) v.fog();
    uint32_t maps[3 * kUnits], samplers[3 * kUnits], n = 0;
    for (uint32_t u = 0; u < kUnits; ++u) {
        if (!(units >> u & 1u)) continue;
        const pipe::TexBinding& tb = st.tex[1][u];
        if (m && (u >= b.units || !texture_ok(tb.tex) || tb.tex.target != PipeTexTarget::k2D)) return false;
        if (!texture_ok(tb.tex)) {
            note(self, "texture of this size or format"), units &= ~(1u << u);
            continue;
        }
        if (d->gen == I915Gen::kPnv && d->lvds_active) {
            const auto& mem = tb.tex.mem;
            const uint64_t bytes = i915_pipe_tex_size(self, tb.tex);
            const uint64_t end = vram_end(*self, mem.vram);
            if (!bytes || bytes > mem.size || mem.vram >= end || bytes > end - mem.vram)
                return pipe_decline(*self, "draw: texture backing");
        }
        const bool cube = tb.tex.target == PipeTexTarget::kCube;
        bool q = false;
        for (uint32_t i = 0; i < b.verts && !q && !cube; ++i) q = b.tex(i, u)[3] != 1.0f;
        components[u] = m || q ? 4u : coords(tb.tex.target), projected |= uint32_t{q} << u;
        v.texture(u, components[u]);
        texture_state(self, tb, u, d->gen != I915Gen::kI915, maps + n, samplers + n), n += 3u;
    }
    Fragment f;
    fragment_state(self, st, b.fill, size.h, f);
    immediate_state(v, f, c), dynamic_state(f, clip, c);
    auto tables = [&](uint32_t cmd, const uint32_t* dw, Group g) {
        if (n) c.put(cmd | n), c.put(units);
        for (uint32_t i = 0; i < n; ++i) c.put(dw[i]);
        c.close(g);
    };
    tables(k3dCmdMapState, maps, kMaps), tables(k3dCmdSamplerState, samplers, kSamplers);
    if (m) {
        const char* reason = nullptr;
        if (!lower_fragment(c, units, *m, constants, count, &reason)) return pipe_decline(*self, reason);
    } else {
        fragment_constants(st, units, c), c.close(kConstants);
        fragment_program(st, units, projected, c), c.close(kProgram);
    }

    return i915_pipe_tris(d, c, v.dwords, b.verts, [&](uint32_t i, auto& put) {
        const tnl::Vertex& t = b.vertex(i);
        put(fm::bits(t.x)), put(fm::bits(t.y)), put(fm::bits(t.z)), put(fm::bits(t.rhw)), put(t.argb);
        if (sum) put(t.spec);
        if (fog) put(fm::bits(static_cast<float>(t.spec >> 24) * (1.0f / 255.0f)));
        for (uint32_t u = 0; u < kUnits; ++u)
            for (uint32_t k = 0; k < components[u]; ++k) put(fm::bits(b.tex(i, u)[k]));
    });
}

// Test a dependent two-sampler lookup followed by modulation in the scratch page.
// The red lookup offsets U into the green half. Both direct coordinates hit blue.
bool pineview_fragment_test(I915Dev* d, uint32_t test) {
    namespace sh = gpu::shader;
    auto& fb = d->base;
    if (!d->ring_ready || d->gen != I915Gen::kPnv || (test & 4095u) ||
        uint64_t{test} + 4096u > fb.vram_bytes) return false;
    static constexpr char code[] =
        "!!ARBfp1.0\nTEMP lookup, sample;\n"
        "TEX lookup, fragment.texcoord[1], texture[1], 2D;\n"
        "MAD lookup, lookup, program.env[0].w, fragment.texcoord[0];\n"
        "TEX sample, lookup, texture[0], 2D;\n"
        "MUL result.color, sample, program.env[1];\nEND";
    struct Probe {
        pipe::State st;
        pipe::Fixed ff;
        sh::arb::Program fp;
    };
    auto* p = gpu::make<Probe>();
    if (!p) return false;
    auto& st = p->st;
    st.ff = &p->ff;
    st.ncolor = 1;
    auto& color = st.color[0];
    color.mem = {test, 1024};
    color.width = color.height = color.tex_width = color.tex_height = 16;
    color.pitch = 64;
    color.fmt = PipeFmt::kB8G8R8A8Unorm;
    for (unsigned i = 0; i < 2; ++i) {
        auto& u = p->ff.unit[i];
        u.flags = abi::kPipeEnvEnable;
        u.env.operand_a[0] = static_cast<uint32_t>(PipeEnvOperand::kAlpha);
        auto& tex = st.tex[1][i].tex;
        tex.mem = {test + 1024u * (1u + i), 1024};
        tex.width = tex.height = 16;
        tex.fmt = color.fmt;
        tex.driver_layout = true;
    }
    struct Point {
        tnl::Vertex v;
        float uv[8] = {0.25f, 0.25f, 0, 1, 0.25f, 0.25f, 0, 1};
    };
    Point tri[] = {{{0, 0, 0, 1, 0xffffffffu, 0}}, {{16, 0, 0, 1, 0xffffffffu, 0}}, {{0, 16, 0, 1, 0xffffffffu, 0}}};
    const tnl::Batch b{reinterpret_cast<const float*>(tri), sizeof(Point) / sizeof(float), 3, 2};
    auto* pixels = fb.pixels + test / 4u;
    for (unsigned i = 0; i < 256; ++i) {
        pixels[i] = 0x12345678u;
        pixels[768 + i] = 0x12345678u;
        pixels[256 + i] = i % 16 < 8 ? 0xff0000ffu : 0xff00ff00u;
        pixels[512 + i] = 0xffff0000u;
    }
    i915_mb();
    const float env[2][4] = {{0, 0, 0, 0.5f}, {1, 1, 1, 0}};
    st.fs_ir = &p->fp.m;
    st.cb[1][0].cpu = reinterpret_cast<const uint8_t*>(env);
    st.cb[1][0].bytes = sizeof(env);
    const bool ok = sh::arb::compile(sh::Stage::kFragment, code, sizeof(code) - 1, {}, p->fp) &&
                    i915_draw_tris(&fb, st, b);
    i915_wait_idle(&fb);
    gpu::destroy(p);
    i915_invalidate_cache(d);
    if (!ok || !d->ring_ready) return false;
    for (unsigned i = 0; i < 256; ++i) {
        const unsigned sum = i / 16 + i % 16;
        if (pixels[768 + i] != 0x12345678u || pixels[512 + i] != 0xffff0000u ||
            pixels[256 + i] != (i % 16 < 8 ? 0xff0000ffu : 0xff00ff00u) ||
            (sum != 15 && pixels[i] != (sum < 15 ? 0x0000ff00u : 0x12345678u))) return false;
    }
    return true;
}

bool i915_draw_tris(FbDev* self, const pipe::State& st, const tnl::Batch& b) {
    if (st.fs_ir && st.ff) {
        const auto& cb = st.cb[1][0];
        if ((cb.bytes & 15u) || (cb.bytes && (!cb.cpu || (reinterpret_cast<uintptr_t>(cb.cpu) & 3u)))) return false;
        return i915_draw_fragment(self, st, b, *st.fs_ir, reinterpret_cast<const float (*)[4]>(cb.cpu), cb.bytes / 16u);
    }
    return draw_batch(self, st, b, nullptr, nullptr, 0);
}

bool i915_draw_fragment(FbDev* self, const pipe::State& st, const tnl::Batch& b, const gpu::shader::Module& m,
                        const float (*constants)[4], uint32_t count) {
    auto* d = reinterpret_cast<I915Dev*>(self);
    if (d->gen != I915Gen::kPnv || !d->ring_ready || !st.ff || !b.data || b.units > kUnits ||
        b.stride < sizeof(tnl::Vertex) / sizeof(float) + b.units * 4u || b.verts % 3u) return false;
    return draw_batch(self, st, b, &m, constants, count);
}

uint64_t i915_pipe_tex_size(FbDev* self, const pipe::Texture& t) {
    const auto* d = reinterpret_cast<const I915Dev*>(self);
    const bool depth = t.fmt == PipeFmt::kZ16Unorm || t.fmt == PipeFmt::kZ24UnormS8Uint;
    if (t.samples > 1 || !(map_format(t.fmt) || depth)) return 0;
    uint32_t most = kMaxDim, layers = 1;
    switch (t.target) {
    case PipeTexTarget::k1D:
    case PipeTexTarget::k2D:
    case PipeTexTarget::kRect: break;
    case PipeTexTarget::k3D: most = kMaxDim3d, layers = kMaxDim3d; break;
    case PipeTexTarget::kCube:
        most = kMaxCubeDim, layers = 6;
        if (!pow2(t.width) || t.height != t.width || t.depth != 6u) return 0;
        break;
    default: return 0;
    }
    if (t.width > most || t.height > most || t.depth > layers || (depth && (layers > 1u || t.levels > 1u))) return 0;
    if (t.target == PipeTexTarget::k3D && pipe::fmt_info(t.fmt).compressed) return 0;
    return Layout(t, d->gen != I915Gen::kI915).size();
}

// Region of a level in rows of memory order
bool i915_tex_rows(I915Dev* d, const pipe::Texture& t, uint32_t level, uint32_t layer, uint32_t x, uint32_t y, uint32_t w, uint32_t h,
                   uint8_t* data, bool write) {
    const Layout layout(t, d->gen != I915Gen::kI915);
    const uint32_t row = (w + layout.block - 1u) / layout.block * layout.bytes, rows = (h + layout.block - 1u) / layout.block;
    const uint64_t end = vram_end(d->base, t.mem.vram);
    if (t.mem.vram >= end || layout.size() > end - t.mem.vram) return false;
    auto* at = const_cast<uint8_t*>(reinterpret_cast<volatile uint8_t*>(d->base.pixels)) + t.mem.vram + layout.offset(level, layer)
               + y / layout.block * layout.pitch + x / layout.block * layout.bytes;
    for (uint32_t j = 0; j < rows; ++j, data += row, at += layout.pitch) __builtin_memcpy(write ? at : data, write ? data : at, row);
    i915_mb();
    return true;
}

bool pnv_upload = false;

// Called at probe only, after GTT verification and before the BO heap is
// published. Leave the stolen region, HWS, guard and ring untouched.
void pineview_upload_init(FbDev* self) {
    auto* d = reinterpret_cast<I915Dev*>(self);
    constexpr size_t reserve = I915Dev::kUploadSlots * I915Dev::kUploadBytes;
    if (d->gen != I915Gen::kPnv || !d->ring_ready || !d->lvds_active || d->upload_base ||
        !self->vram_heap_start || self->vram_bytes <= self->vram_heap_start ||
        self->vram_bytes - self->vram_heap_start < 2 * reserve || (self->vram_bytes & 4095u)) return;
    self->vram_bytes -= reserve;
    d->upload_base = static_cast<uint32_t>(self->vram_bytes);
}

// The caller has validated the texture box. A detached source slot lets the
// CPU copy immediately while older draws still sample the previous contents.
// Ring order and the 3D/BLT flushes protect both sides of the overwrite.
static bool stage_upload(I915Dev* d, const pipe::Texture& t, uint32_t level, uint32_t layer,
                         uint32_t x, uint32_t y, uint32_t w, uint32_t h, const void* data) {
    if (!d->upload_base || !d->ring_ready || !w || !h || t.target != PipeTexTarget::k2D || layer ||
        t.samples > 1 || level >= t.levels || level >= 32 || !data) return false;
    const Layout l(t, true);
    const uint32_t width = t.width >> level ? t.width >> level : 1u;
    const uint32_t height = t.height >> level ? t.height >> level : 1u;
    const auto end = vram_end(d->base, t.mem.vram);
    if (l.block != 1 || !l.bytes || l.bytes > 4 || w > width || x > width - w || h > height || y > height - h ||
        t.mem.vram >= end || l.size() > end - t.mem.vram || l.pitch >= 0x8000u) return false;
    // Use a byte-exact XRGB+alpha BLT, grouping aligned sub-dword pixels.
    const uint32_t row = w * l.bytes;
    const uint64_t dst = t.mem.vram + l.offset(level, 0);
    if (((dst | row | (x * l.bytes)) & 3u) || !row || h > I915Dev::kUploadBytes / row) return false;
    const uint32_t slot = d->upload_next;
    const uint64_t old = d->upload_fence[slot];
    if (old && !pineview_passed(&d->base, old)) return false;
    if (!i915_ring_wait_space(d, 10u)) return false;
    const uint32_t src = d->upload_base + slot * I915Dev::kUploadBytes;
    __builtin_memcpy(const_cast<uint32_t*>(d->base.pixels) + src / 4u, data, row * h);
    i915_mb();
    if (d->last_engine == 2u) i915_ring_emit(d, kMiFlush), d->cache_valid = false;
    i915_ring_emit(d, kXySrcCopyBlt | kBltWriteRgb | kBltWriteAlpha | 6u);
    i915_ring_emit(d, kBltDepth32 | (0xCCu << 16) | l.pitch);
    i915_ring_emit(d, y << 16 | (x * l.bytes / 4u));
    i915_ring_emit(d, (y + h) << 16 | ((x + w) * l.bytes / 4u));
    i915_ring_emit(d, static_cast<uint32_t>(dst));
    i915_ring_emit(d, 0);
    i915_ring_emit(d, row);
    i915_ring_emit(d, src);
    i915_ring_commit(d);
    d->last_engine = 1u;
    d->upload_fence[slot] = submit_fence(d);
    d->upload_next = (slot + 1u) % I915Dev::kUploadSlots;
    return d->upload_fence[slot] != 0;
}

// The flush of the wait is followed by another one before the next draw, which then reads the texture again
bool i915_pipe_tex_write(FbDev* self, const pipe::Texture& t, uint32_t level, uint32_t layer, uint32_t x, uint32_t y, uint32_t w, uint32_t h,
                         const void* data) {
    auto* d = reinterpret_cast<I915Dev*>(self);
    if (pnv_upload && stage_upload(d, t, level, layer, x, y, w, h, data)) return true;
    if (d->upload_base && !d->ring_ready) return false;
    i915_wait_idle(self);
    return i915_tex_rows(reinterpret_cast<I915Dev*>(self), t, level, layer, x, y, w, h, const_cast<uint8_t*>(static_cast<const uint8_t*>(data)), true);
}

bool i915_pipe_tex_read(FbDev* self, const pipe::Texture& t, uint32_t level, uint32_t layer, uint32_t x, uint32_t y, uint32_t w, uint32_t h,
                        void* data) {
    i915_wait_idle(self);
    return i915_tex_rows(reinterpret_cast<I915Dev*>(self), t, level, layer, x, y, w, h, static_cast<uint8_t*>(data), false);
}

// Copies of one format and size; gpu-srv does the others on the CPU
bool i915_pipe_blit(FbDev* self, const pipe::Surface& ds, const pipe::Rect& dr, const pipe::Surface& ss, const pipe::Rect& sr,
                    abi::PipeFilter, bool mirror_x, bool mirror_y) {
    auto* d = reinterpret_cast<I915Dev*>(self);
    const pipe::FmtInfo& fi = pipe::fmt_info(ds.fmt);
    uint32_t dst, dpitch, src, spitch;
    if (mirror_x || mirror_y || ds.fmt != ss.fmt || dr.w != sr.w || dr.h != sr.h) return pipe_decline(*self, "blit: scaled, mirrored or converting");
    if (fi.compressed || (fi.bytes != 2u && fi.bytes != 4u)) return pipe_decline(*self, "blit: format", pipe_ev(ds.fmt));
    if (!i915_surface(d, ds, dst, dpitch) || !i915_surface(d, ss, src, spitch)) return pipe_decline(*self, "blit: layout");
    if (!dr.w || !dr.h) return true;
    if (!i915_ring_wait_space(d, 9u)) return pipe_decline(*self, "blit: no ring");
    if (d->last_engine == 2u) i915_ring_emit(d, kMiFlush), d->cache_valid = false;
    i915_ring_emit(d, kXySrcCopyBlt | (fi.bytes == 4u ? kBltWriteRgb | kBltWriteAlpha : 0u) | 6u);
    i915_ring_emit(d, (fi.bytes == 4u ? kBltDepth32 : kBltDepth16) | 0xCCu << 16 | dpitch);
    i915_ring_emit(d, dr.y << 16 | dr.x), i915_ring_emit(d, (dr.y + dr.h) << 16 | (dr.x + dr.w));
    i915_ring_emit(d, dst), i915_ring_emit(d, sr.y << 16 | sr.x), i915_ring_emit(d, spitch), i915_ring_emit(d, src);
    i915_ring_commit(d);
    d->last_engine = 1u;
    return true;
}

void i915_pipe_caps(FbDev*, abi::PipeCaps& c) {
    c.level = static_cast<uint32_t>(abi::PipeLevel::kFixed);
    c.features = abi::kPipeFeatHw | abi::kPipeFeatNpot | abi::kPipeFeatTex3d | abi::kPipeFeatTexCube | abi::kPipeFeatCubeFaces | abi::kPipeFeatTexCompressed;
    c.max_tex_size = kMaxDim, c.max_tex3d_size = kMaxDim3d, c.max_cube_size = kMaxCubeDim;
    c.max_fs_units = kUnits, c.max_targets = 1, c.max_attribs = pipe::kMaxAttribs;
    c.max_point_size = c.max_line_width = fm::bits(64.0f), c.max_aniso = 4;
    c.env_ops = 0xff, c.blend_src = 0x7fff, c.blend_dst = 0x3fff, c.blend_eqs = 0x1f, c.stencil_ops = 0xff;
    c.tex_wraps = 0x1f; // all but GL_CLAMP
    c.fixed_flags = abi::kPipeFixedCrossbar | abi::kPipeFixedSepAlpha | abi::kPipeFixedLogicOp | abi::kPipeFixedColorMask | abi::kPipeFixedTwoStencil | abi::kPipeFixedRect;
    c.target_align = 32; // rows of 64 bytes
}

uint32_t i915_pipe_fmt_caps(FbDev*, PipeFmt f) {
    uint32_t c = pipe::fmt_is_vertex(f) ? abi::kFmtCapVertex : 0u; // the CPU reads vertices
    if (map_format(f)) c |= abi::kFmtCapFilter;
    if (color_format(f)) c |= abi::kFmtCapRender | abi::kFmtCapBlend;
    return f == PipeFmt::kZ16Unorm || f == PipeFmt::kZ24UnormS8Uint ? c | abi::kFmtCapRender : c;
}

void i915_init_pipe(FbDev& b) {
    b.pipe_caps = i915_pipe_caps, b.pipe_fmt_caps = i915_pipe_fmt_caps;
    b.pipe_tex_size = i915_pipe_tex_size, b.pipe_tex_write = i915_pipe_tex_write, b.pipe_tex_read = i915_pipe_tex_read;
    b.pipe_clear = i915_pipe_clear, b.pipe_blit = i915_pipe_blit, b.draw_tris = i915_draw_tris;
}

const char* i915_chip_name(uint16_t dev_id, I915Gen* out_gen) {
    switch (dev_id) {
        case abi::kPciDevIntelI915G:
        case abi::kPciDevIntelI915GV:
        case abi::kPciDevIntelI915GM:
            *out_gen = I915Gen::kI915;
            return "intel-i915";
        case abi::kPciDevIntelI945G:
        case abi::kPciDevIntelI945GM:
        case abi::kPciDevIntelI945GME:
            *out_gen = I915Gen::kI945;
            return "intel-i945";
        case abi::kPciDevIntelQ35:
        case abi::kPciDevIntelG33:
        case abi::kPciDevIntelQ33:
            *out_gen = I915Gen::kG33;
            return "intel-g33";
        case abi::kPciDevIntelPnvD:
        case abi::kPciDevIntelPnvM:
            *out_gen = I915Gen::kPnv;
            return "intel-pnv";
        default:
            *out_gen = I915Gen::kI915;
            return "intel-i915";
    }
}

} // namespace fb::i915
