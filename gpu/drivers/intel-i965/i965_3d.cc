// intel-i965: i965_3d
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "i965_internal.h"

namespace fb::i965 {


void i965_hw_set_alpha_func(FbDev* self, uint32_t func, uint8_t ref8) {
    auto* d = reinterpret_cast<I965Dev*>(self);
    d->alpha_func = func;
    d->alpha_ref = ref8;
    d->state_dirty = true;
}

void i965_hw_set_fog(FbDev* self, bool enabled, uint32_t rgb) {
    auto* d = reinterpret_cast<I965Dev*>(self);
    d->fog_enabled = enabled;
    d->fog_rgb = rgb;
    d->state_dirty = true;
}

void i965_hw_set_stencil(FbDev* self, uint32_t func, uint8_t ref, uint8_t mask, uint8_t writemask,
                         uint32_t sfail, uint32_t zfail, uint32_t zpass) {
    auto* d = reinterpret_cast<I965Dev*>(self);
    d->stencil_func = func;
    d->stencil_ref = ref;
    d->stencil_mask = mask;
    d->stencil_writemask = writemask;
    d->stencil_sfail = sfail;
    d->stencil_zfail = zfail;
    d->stencil_zpass = zpass;
    d->state_dirty = true;
}

void i965_hw_set_z_format(FbDev* self, bool z24s8) {
    auto* d = reinterpret_cast<I965Dev*>(self);
    d->z24s8 = z24s8;
    d->state_dirty = true;
}

void i965_hw_set_tex_meta(FbDev* self, uint32_t unit, uint8_t fmt,
                          uint8_t mip_levels, const uint32_t* mip_off) {
    auto* d = reinterpret_cast<I965Dev*>(self);
    if (unit >= 2u) return;
    d->tex_fmt[unit] = fmt;
    d->tex_mips[unit] = !mip_off || !mip_levels ? 1u : mip_levels < 4u ? mip_levels : 4u;
    for (uint32_t i = 0; i < 4u; ++i) d->tex_mip_off[unit][i] = i + 1u < d->tex_mips[unit] ? mip_off[i] : 0u;
    d->state_dirty = true;
}

// --- Gen4 State-in-Memory Builders ---
void write_surface_state(I965Dev* d, uint32_t pool_off, uint32_t gtt_addr,
                         uint32_t w, uint32_t h, uint32_t pitch_bytes, uint32_t surf_fmt,
                         uint32_t mip_count) {
    auto* s = reinterpret_cast<volatile uint32_t*>(d->state_va + pool_off);
    // Gen4 SURFACE_STATE (6 dwords)
    s[0] = kSurfType2D | ((surf_fmt & 0x1FFu) << 18);
    s[1] = gtt_addr;
    s[2] = (((h - 1u) & 0x1FFFu) << 19) | (((w - 1u) & 0x1FFFu) << 6) | ((mip_count > 0u ? (mip_count - 1u) : 0u) << 2);
    s[3] = ((pitch_bytes - 1u) & 0x1FFFFu) << 3; // Linear (tiled_surface = 0)
    s[4] = 0u;
    s[5] = 0u;
}

void write_sampler_state(I965Dev* d, uint32_t pool_off, bool filter_linear, bool mip_en,
                         bool clamp_u, bool clamp_v, bool mirror_u, bool mirror_v) {
    auto* s = reinterpret_cast<volatile uint32_t*>(d->state_va + pool_off);
    const uint32_t filter = filter_linear ? 1u : 0u; // 0 = NEAREST, 1 = LINEAR
    const uint32_t mip_f  = mip_en ? (filter_linear ? 3u : 1u) : 0u; // 0=NONE, 1=NEAREST, 3=LINEAR
    const uint32_t wrap_u = clamp_u ? 1u : (mirror_u ? 2u : 0u);
    const uint32_t wrap_v = clamp_v ? 1u : (mirror_v ? 2u : 0u);
    // Gen4 SAMPLER_STATE (4 dwords)
    s[0] = (filter << 17) | (filter << 14) | (mip_f << 12); // mag/min/mip filter
    s[1] = (wrap_u << 6) | (wrap_v << 3) | 0u;              // TCX/TCY/TCZ address control
    s[2] = d->state_gtt_off + kStBorderColor;
    s[3] = 0u;
}

void i965_build_pipeline_states(I965Dev* d, uint32_t dst_vram_off, uint32_t pitch_px,
                                uint32_t z_vram_off, bool z_write,
                                uint32_t tex_count, uint32_t tex0_off, uint32_t tex0_w, uint32_t tex0_h,
                                uint32_t tex1_off, uint32_t tex1_w, uint32_t tex1_h,
                                uint32_t tex1_flags) {
    i965_upload_eu_kernels(d);

    const uint32_t rt_h = (d->base.height > 0u) ? d->base.height : 768u;
    write_surface_state(d, kStSurfRt, dst_vram_off, pitch_px, rt_h, pitch_px * 4u, kSurfFmtB8G8R8A8Unorm, 1u);

    if (tex_count >= 1u) {
        const uint32_t fmt0 = map_tex_format(d->tex_fmt[0]);
        const uint32_t pb0 = tex0_w * tex_bpp_bytes(d->tex_fmt[0]);
        write_surface_state(d, kStSurfTex0, tex0_off, tex0_w, tex0_h, pb0, fmt0, d->tex_mips[0]);
    }
    if (tex_count >= 2u) {
        const uint32_t fmt1 = map_tex_format(d->tex_fmt[1]);
        const uint32_t pb1 = tex1_w * tex_bpp_bytes(d->tex_fmt[1]);
        write_surface_state(d, kStSurfTex1, tex1_off, tex1_w, tex1_h, pb1, fmt1, d->tex_mips[1]);
    }

    auto* bt = reinterpret_cast<volatile uint32_t*>(d->state_va + kStBindTable);
    bt[0] = kStSurfRt;
    bt[1] = kStSurfTex0;
    bt[2] = kStSurfTex1;

    const bool filter0 = (d->state_flags & abi::k3dStateTexFilterLin) != 0u;
    const bool filter1 = (tex1_flags & abi::kDualTex1FilterLin) != 0u || filter0;
    const bool mip0 = ((d->state_flags & abi::k3dStateTexMipmap) != 0u) && (d->tex_mips[0] > 1u);
    const bool mip1 = ((tex1_flags & abi::kDualTex1Mipmap) != 0u) && (d->tex_mips[1] > 1u);
    write_sampler_state(d, kStSampler0, filter0, mip0,
                        (d->state_flags & abi::k3dStateTexClampU) != 0u,
                        (d->state_flags & abi::k3dStateTexClampV) != 0u,
                        (d->state_flags & abi::k3dStateTexMirrorU) != 0u,
                        (d->state_flags & abi::k3dStateTexMirrorV) != 0u);
    write_sampler_state(d, kStSampler1, filter1, mip1,
                        (tex1_flags & abi::kDualTex1ClampU) != 0u,
                        (tex1_flags & abi::kDualTex1ClampV) != 0u,
                        false, false);

    // Update CURBE constants (fog RGB + 1.0 + 2.0) when fog color changes
    if (d->last_fog_rgb != d->fog_rgb) {
        auto* cb = reinterpret_cast<volatile uint32_t*>(d->state_va + kStCurbeData);
        cb[0] = f2u(static_cast<float>((d->fog_rgb >> 16) & 0xFFu) * (1.0f / 255.0f));
        cb[1] = f2u(static_cast<float>((d->fog_rgb >> 8) & 0xFFu) * (1.0f / 255.0f));
        cb[2] = f2u(static_cast<float>(d->fog_rgb & 0xFFu) * (1.0f / 255.0f));
        cb[3] = f2u(1.0f);
        cb[4] = f2u(2.0f);
        for (uint32_t i = 5u; i < 16u; ++i) cb[i] = 0u;
        d->last_fog_rgb = d->fog_rgb;
    }

    auto* vp = reinterpret_cast<volatile uint32_t*>(d->state_va + kStCcViewport);
    vp[0] = f2u(0.0f);
    vp[1] = f2u(1.0f);

    // Color Calc State (CC_STATE, 8 dwords)
    auto* cc = reinterpret_cast<volatile uint32_t*>(d->state_va + kStCcState);
    for (uint32_t i = 0; i < 8u; ++i) cc[i] = 0u;

    const bool stencil_en = (d->state_flags & abi::k3dStateStencilTest) != 0u && d->z24s8;
    if (stencil_en) {
        cc[0] = (1u << 31) | // stencil_enable
                (map_cmp_func(d->stencil_func) << 28) |
                (map_stencil_op(d->stencil_sfail) << 25) |
                (map_stencil_op(d->stencil_zfail) << 22) |
                (map_stencil_op(d->stencil_zpass) << 19) |
                ((d->stencil_writemask != 0u) ? (1u << 18) : 0u);
        cc[1] = (static_cast<uint32_t>(d->stencil_ref) << 24) |
                (static_cast<uint32_t>(d->stencil_mask) << 16) |
                (static_cast<uint32_t>(d->stencil_writemask) << 8);
    }

    const bool use_z = (z_vram_off != 0xFFFFFFFFu);
    if (use_z) {
        uint32_t zcmp = kCmpLess;
        if ((d->state_flags & abi::k3dStateDepthAlways) != 0u) zcmp = kCmpAlways;
        else if ((d->state_flags & abi::k3dStateDepthLeq) != 0u) zcmp = kCmpLEqual;
        else if ((d->state_flags & abi::k3dStateDepthGeq) != 0u) zcmp = kCmpGEqual;
        else if ((d->state_flags & abi::k3dStateDepthGt) != 0u)  zcmp = kCmpGreater;
        else if ((d->state_flags & abi::k3dStateDepthEq) != 0u)  zcmp = kCmpEqual;
        else if ((d->state_flags & abi::k3dStateDepthNeq) != 0u) zcmp = kCmpNotEqual;
        cc[2] = (1u << 0) |                         // depth_test_enable
                (zcmp << 1) |                       // depth_test_func
                (z_write ? (1u << 4) : 0u);         // depth_write_enable
    }

    const bool alpha_test = (d->state_flags & abi::k3dStateAlphaTest) != 0u;
    if (alpha_test) {
        cc[3] |= (1u << 11) | (map_cmp_func(d->alpha_func) << 8);
        cc[7] = f2u(static_cast<float>(d->alpha_ref) / 255.0f);
    }

    const bool blend = (d->state_flags & (abi::k3dStateBlend | abi::k3dStateBlendAdd |
                                          abi::k3dStateBlendMul | abi::k3dStateBlendMul2x)) != 0u;
    if (blend) {
        uint32_t src_f = kBlendSrcAlpha, dst_f = kBlendInvSrcAlpha;
        if ((d->state_flags & abi::k3dStateBlendAdd) != 0u) {
            src_f = kBlendOne; dst_f = kBlendOne;
        } else if ((d->state_flags & abi::k3dStateBlendMul) != 0u) {
            src_f = kBlendDstColor; dst_f = kBlendZero;
        } else if ((d->state_flags & abi::k3dStateBlendMul2x) != 0u) {
            src_f = kBlendDstColor; dst_f = kBlendSrcColor;
        } else if ((d->state_flags & abi::k3dStateBlendSrcCol) != 0u) {
            src_f = kBlendInvDstColor; dst_f = kBlendInvSrcColor;
        } else if ((d->state_flags & abi::k3dStateBlendDstA) != 0u) {
            src_f = kBlendDstAlpha; dst_f = kBlendInvDstAlpha;
        }
        cc[3] |= (1u << 12); // color_blend_enable
        cc[5] = (src_f << 22) | (dst_f << 17) | (src_f << 12) | (dst_f << 7);
    }
    cc[4] = d->state_gtt_off + kStCcViewport;

    // VS Unit State (disabled — pass-through screen-space vertices)
    auto* vs = reinterpret_cast<volatile uint32_t*>(d->state_va + kStVsState);
    for (uint32_t i = 0; i < 8u; ++i) vs[i] = 0u;

    // SF Unit State (8 dwords)
    auto* sf = reinterpret_cast<volatile uint32_t*>(d->state_va + kStSfState);
    for (uint32_t i = 0; i < 8u; ++i) sf[i] = 0u;
    const uint32_t sf_kernel = (tex_count == 0u) ? kStKernelSf0 : ((tex_count == 1u) ? kStKernelSf1 : kStKernelSf2);
    const uint32_t urb_read_len = (tex_count == 0u) ? 1u : ((tex_count == 1u) ? 2u : 3u);
    sf[0] = (d->state_gtt_off + sf_kernel) | (1u << 1); // grf_reg_count = 1
    sf[1] = (urb_read_len << 11) | (1u << 18);          // dispatch_grf_start_reg = 1
    sf[4] = (4u << 25) | (1u << 19);                    // max_threads=4, urb_entry_allocation_size=1
    sf[6] = (1u << 30) | (1u << 29);                    // cull_mode=NONE, front_winding=CCW

    // WM Unit State (8 dwords)
    auto* wm = reinterpret_cast<volatile uint32_t*>(d->state_va + kStWmState);
    for (uint32_t i = 0; i < 8u; ++i) wm[i] = 0u;
    uint32_t wm_kernel = kStKernelWmDyn;
    bool custom_wm = false;
    if (d->bound_fs_id != 0u) {
        for (size_t i = 0; i < kMaxI965Shaders; ++i) {
            if (d->shader_valid[i] && d->shader_ids[i] == d->bound_fs_id) {
                wm_kernel = kStKernelTgsiBase + static_cast<uint32_t>(i) * kStKernelTgsiSize;
                custom_wm = true;
                break;
            }
        }
    }
    if (!custom_wm) {
        i965_compile_wm_kernel(d, tex_count, tex1_flags);
    }
    wm[0] = (d->state_gtt_off + wm_kernel) | (3u << 1); // grf_reg_count = 3 (64 GRFs)
    wm[1] = (3u << 18);                                 // binding_table_entry_count = 3
    wm[3] = (1u << 18) | (urb_read_len << 11) | (1u << 0); // dispatch_grf_start=1, curbe_read_len=1
    wm[4] = (d->state_gtt_off + kStSampler0) | (tex_count << 27);
    wm[5] = (31u << 25) | (1u << 19) | (1u << 0);       // max_threads=32, thread_dispatch_enable, SIMD8_dispatch
    wm[6] = (tex_count + 1u) << 20;                     // num_sf_outputs
}

void i965_emit_3d_pipeline(I965Dev* d, uint32_t dst_vram_off, uint32_t pitch_px,
                           uint32_t z_vram_off, bool z_write,
                           uint32_t tex_count, uint32_t tex0_off, uint32_t tex0_w, uint32_t tex0_h,
                           uint32_t tex1_off, uint32_t tex1_w, uint32_t tex1_h,
                           uint32_t tex1_flags, uint32_t vb_off, uint32_t vtx_stride_bytes) {
    const bool full_setup = !d->pipeline_inited || d->last_engine != 2u;
    const bool state_changed = full_setup || d->state_dirty ||
                               d->last_dst_off != dst_vram_off ||
                               d->last_z_off != z_vram_off ||
                               d->last_pitch != pitch_px ||
                               d->last_tex_count != tex_count ||
                               (tex_count >= 1u && d->last_tex0_off != tex0_off) ||
                               (tex_count >= 2u && d->last_tex1_off != tex1_off);

    if (state_changed) {
        i965_build_pipeline_states(d, dst_vram_off, pitch_px, z_vram_off, z_write,
                                   tex_count, tex0_off, tex0_w, tex0_h, tex1_off, tex1_w, tex1_h, tex1_flags);
    }

    if (full_setup) {
        if (d->last_engine == 1u) i965_ring_emit(d, kMiFlush);
        // 1. PIPELINE_SELECT (3D)
        i965_ring_emit(d, (d->gen == I965Gen::kGen45) ? kCmdPipelineSelectGen45 : kCmdPipelineSelectGen4);

        // 2. STATE_BASE_ADDRESS (6 dwords)
        i965_ring_emit(d, kCmdStateBaseAddress);
        i965_ring_emit(d, d->state_gtt_off | 1u); // General State Base
        i965_ring_emit(d, d->state_gtt_off | 1u); // Surface State Base
        i965_ring_emit(d, d->state_gtt_off | 1u); // Indirect Object Base
        i965_ring_emit(d, 0xFFFFF001u);           // General State Upper Bound
        i965_ring_emit(d, 0xFFFFF001u);           // Indirect Object Upper Bound

        // 3. STATE_SIP (2 dwords)
        i965_ring_emit(d, kCmdStateSip);
        i965_ring_emit(d, 0u);

        // 4. URB_FENCE & CS_URB_STATE (Gen4 = 256 URB entries, Gen4.5 = 384 URB entries)
        const uint32_t urb_vs = 64u, urb_gs = 64u, urb_clp = 64u, urb_sf = 192u, urb_cs = 256u;
        i965_ring_emit(d, kCmdUrbFence | (1u << 13) | (1u << 12) | (1u << 11) | (1u << 10) | (1u << 9));
        i965_ring_emit(d, (urb_clp << 20) | (urb_gs << 10) | urb_vs);
        i965_ring_emit(d, (urb_cs << 10) | urb_sf);
        i965_ring_emit(d, kCmdCsUrbState);
        i965_ring_emit(d, (1u << 4) | 0u);
    }

    if (state_changed) {
        // Upload CURBE constant buffer (fog color + constants)
        i965_ring_emit(d, kCmdConstantBuffer | (1u << 8));
        i965_ring_emit(d, (d->state_gtt_off + kStCurbeData) | 0u); // 1 x 64B chunk

        // 5. 3DSTATE_PIPELINED_POINTERS (7 dwords)
        i965_ring_emit(d, kCmdPipelinedPointers);
        i965_ring_emit(d, d->state_gtt_off + kStVsState);
        i965_ring_emit(d, 0u); // GS disabled
        i965_ring_emit(d, 0u); // CLIP disabled
        i965_ring_emit(d, d->state_gtt_off + kStSfState);
        i965_ring_emit(d, d->state_gtt_off + kStWmState);
        i965_ring_emit(d, d->state_gtt_off + kStCcState);

        // 6. 3DSTATE_BINDING_TABLE_POINTERS (6 dwords)
        i965_ring_emit(d, kCmdBindingTablePtrs);
        i965_ring_emit(d, 0u);
        i965_ring_emit(d, 0u);
        i965_ring_emit(d, 0u);
        i965_ring_emit(d, 0u);
        i965_ring_emit(d, kStBindTable);

        // 7. 3DSTATE_DEPTH_BUFFER
        const bool use_z = (z_vram_off != 0xFFFFFFFFu);
        const uint32_t z_fmt = d->z24s8 ? kDepthFmtD24UnormS8Uint : kDepthFmtD16Unorm;
        const uint32_t z_pitch = pitch_px * (d->z24s8 ? 4u : 2u);
        const uint32_t rt_h = (d->base.height > 0u) ? d->base.height : 768u;
        i965_ring_emit(d, (d->gen == I965Gen::kGen45) ? kCmdDepthBufferGen45 : kCmdDepthBufferGen4);
        i965_ring_emit(d, (use_z ? (1u << 29) : (7u << 29)) | (z_fmt << 18) | ((z_pitch - 1u) & 0x1FFFFu));
        i965_ring_emit(d, use_z ? z_vram_off : 0u);
        i965_ring_emit(d, (((rt_h - 1u) & 0x1FFFu) << 19) | (((pitch_px - 1u) & 0x1FFFu) << 6));
        i965_ring_emit(d, 0u);
        if (d->gen == I965Gen::kGen45) i965_ring_emit(d, 0u);

        // 8. 3DSTATE_DRAWING_RECTANGLE (4 dwords — integrates scissor rect)
        uint32_t min_x = 0u, min_y = 0u;
        uint32_t max_x = (pitch_px > 0u) ? (pitch_px - 1u) : 1023u;
        uint32_t max_y = (rt_h > 0u) ? (rt_h - 1u) : 767u;
        if ((d->state_flags & abi::k3dStateScissor) != 0u && d->scissor_w > 0u && d->scissor_h > 0u) {
            min_x = d->scissor_x;
            min_y = d->scissor_y;
            max_x = d->scissor_x + d->scissor_w - 1u;
            max_y = d->scissor_y + d->scissor_h - 1u;
        }
        i965_ring_emit(d, kCmdDrawingRectangle);
        i965_ring_emit(d, ((min_y & 0xFFFFu) << 16) | (min_x & 0xFFFFu));
        i965_ring_emit(d, ((max_y & 0xFFFFu) << 16) | (max_x & 0xFFFFu));
        i965_ring_emit(d, 0u);

        // 10. 3DSTATE_VERTEX_ELEMENTS (XYZW + RGBA + Spec/Fog + optional UV0 + optional UV1)
        const uint32_t num_elems = 3u + tex_count;
        i965_ring_emit(d, kCmdVertexElements | ((2u * num_elems - 1u) & 0xFFu));
        // Elem 0: XYZW (offset 0, R32G32B32A32_FLOAT)
        i965_ring_emit(d, (0u << 27) | (1u << 26) | (kSurfFmtR32G32B32A32F << 16) | 0u);
        i965_ring_emit(d, (1u << 28) | (1u << 24) | (1u << 20) | (1u << 16));
        // Elem 1: Diffuse Color (offset 16, B8G8R8A8_UNORM)
        i965_ring_emit(d, (0u << 27) | (1u << 26) | (kSurfFmtB8G8R8A8Unorm << 16) | 16u);
        i965_ring_emit(d, (1u << 28) | (1u << 24) | (1u << 20) | (1u << 16));
        // Elem 2: Specular RGB + Fog Alpha (offset 20, B8G8R8A8_UNORM)
        i965_ring_emit(d, (0u << 27) | (1u << 26) | (kSurfFmtB8G8R8A8Unorm << 16) | 20u);
        i965_ring_emit(d, (1u << 28) | (1u << 24) | (1u << 20) | (1u << 16));
        if (tex_count >= 1u) {
            i965_ring_emit(d, (0u << 27) | (1u << 26) | (kSurfFmtR32G32F << 16) | 24u);
            i965_ring_emit(d, (1u << 28) | (1u << 24) | (2u << 20) | (3u << 16));
        }
        if (tex_count >= 2u) {
            i965_ring_emit(d, (0u << 27) | (1u << 26) | (kSurfFmtR32G32F << 16) | 32u);
            i965_ring_emit(d, (1u << 28) | (1u << 24) | (2u << 20) | (3u << 16));
        }

        d->last_dst_off   = dst_vram_off;
        d->last_z_off     = z_vram_off;
        d->last_pitch     = pitch_px;
        d->last_tex_count = tex_count;
        d->last_tex0_off  = tex0_off;
        d->last_tex1_off  = tex1_off;
    }

    // 9. 3DSTATE_VERTEX_BUFFERS (always updated for new VB offset)
    i965_ring_emit(d, kCmdVertexBuffers);
    i965_ring_emit(d, (0u << 27) | (vtx_stride_bytes & 0x7FFu));
    i965_ring_emit(d, vb_off);
    i965_ring_emit(d, d->vb_gtt_off + kVbPoolBytes - 1u);
    i965_ring_emit(d, 0u);

    d->pipeline_inited = true;
    d->state_dirty = false;
    d->last_engine = 2u;
}

uint32_t i965_alloc_vb(I965Dev* d, uint32_t bytes, volatile uint32_t** out_cpu) {
    const uint32_t aligned = (bytes + 63u) & ~63u;
    if (d->vb_write_off + aligned > kVbPoolBytes) {
        i965_wait_idle(&d->base);
        d->vb_write_off = 0u;
    }
    const uint32_t off = d->vb_write_off;
    d->vb_write_off += aligned;
    *out_cpu = reinterpret_cast<volatile uint32_t*>(d->vb_va + off);
    return d->vb_gtt_off + off;
}

void i965_emit_3d_primitive(I965Dev* d, uint32_t vtx_count) {
    // 3DPRIMITIVE: TRILIST (0x04), sequential vertices
    i965_ring_emit(d, kCmd3dPrimitive | (0x04u << 10));
    i965_ring_emit(d, vtx_count);
    i965_ring_emit(d, 0u); // start_vertex_location
    i965_ring_emit(d, 1u); // instance_count
    i965_ring_emit(d, 0u); // start_instance_location
    i965_ring_emit(d, 0u); // base_vertex_location
}

// --- 3D Draw Hooks ---
bool i965_hw_draw_gouraud_tri(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                              uint32_t z_vram_off, bool z_write,
                              int32_t x0, int32_t y0, int32_t z0, uint32_t rgb0,
                              int32_t x1, int32_t y1, int32_t z1, uint32_t rgb1,
                              int32_t x2, int32_t y2, int32_t z2, uint32_t rgb2) {
    auto* d = reinterpret_cast<I965Dev*>(self);
    if (!d->ring_ready || pitch_px == 0u || dst_vram_off >= d->base.vram_bytes) return false;
    if (z_vram_off != 0xFFFFFFFFu && z_vram_off >= d->base.vram_bytes) return false;

    volatile uint32_t* vb = nullptr;
    const uint32_t vb_gtt = i965_alloc_vb(d, 3u * 6u * 4u, &vb);
    const int32_t xs[3] = {x0, x1, x2}, ys[3] = {y0, y1, y2}, zs[3] = {z0, z1, z2};
    const uint32_t cs[3] = {rgb0, rgb1, rgb2};
    for (uint32_t i = 0; i < 3u; ++i) {
        vb[i * 6u + 0u] = f2u(static_cast<float>(xs[i]));
        vb[i * 6u + 1u] = f2u(static_cast<float>(ys[i]));
        vb[i * 6u + 2u] = f2u(static_cast<float>(zs[i]) / 65535.0f);
        vb[i * 6u + 3u] = f2u(1.0f);
        vb[i * 6u + 4u] = cs[i];
        vb[i * 6u + 5u] = 0u;
    }

    if (!i965_ring_wait_space(d, 64u)) return false;
    i965_emit_3d_pipeline(d, dst_vram_off, pitch_px, z_vram_off, z_write,
                          0u, 0u, 0u, 0u, 0u, 0u, 0u, 0u, vb_gtt, 24u);
    i965_emit_3d_primitive(d, 3u);
    i965_ring_commit(d);
    return true;
}

bool i965_hw_draw_tex_tri(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                          uint32_t z_vram_off, bool z_write,
                          uint32_t tex_vram_off, uint32_t tex_w, uint32_t tex_h,
                          int32_t x0, int32_t y0, int32_t z0, uint32_t rgb0, int32_t u0, int32_t v0, int32_t q0,
                          int32_t x1, int32_t y1, int32_t z1, uint32_t rgb1, int32_t u1, int32_t v1, int32_t q1,
                          int32_t x2, int32_t y2, int32_t z2, uint32_t rgb2, int32_t u2, int32_t v2, int32_t q2) {
    auto* d = reinterpret_cast<I965Dev*>(self);
    if (!d->ring_ready || pitch_px == 0u || tex_w == 0u || tex_h == 0u) return false;
    if (dst_vram_off >= d->base.vram_bytes || tex_vram_off >= d->base.vram_bytes) return false;
    if (z_vram_off != 0xFFFFFFFFu && z_vram_off >= d->base.vram_bytes) return false;

    volatile uint32_t* vb = nullptr;
    const uint32_t vb_gtt = i965_alloc_vb(d, 3u * 8u * 4u, &vb);
    const int32_t xs[3] = {x0, x1, x2}, ys[3] = {y0, y1, y2}, zs[3] = {z0, z1, z2};
    const int32_t us[3] = {u0, u1, u2}, vs[3] = {v0, v1, v2}, qs[3] = {q0, q1, q2};
    const uint32_t cs[3] = {rgb0, rgb1, rgb2};
    const float inv_uv = 1.0f / 65536.0f;
    for (uint32_t i = 0; i < 3u; ++i) {
        const float rhw = (qs[i] != 0) ? (static_cast<float>(qs[i]) * inv_uv) : 1.0f;
        vb[i * 8u + 0u] = f2u(static_cast<float>(xs[i]));
        vb[i * 8u + 1u] = f2u(static_cast<float>(ys[i]));
        vb[i * 8u + 2u] = f2u(static_cast<float>(zs[i]) / 65535.0f);
        vb[i * 8u + 3u] = f2u(rhw);
        vb[i * 8u + 4u] = cs[i];
        vb[i * 8u + 5u] = 0u;
        vb[i * 8u + 6u] = f2u(static_cast<float>(us[i]) * inv_uv);
        vb[i * 8u + 7u] = f2u(static_cast<float>(vs[i]) * inv_uv);
    }

    if (!i965_ring_wait_space(d, 64u)) return false;
    i965_emit_3d_pipeline(d, dst_vram_off, pitch_px, z_vram_off, z_write,
                          1u, tex_vram_off, tex_w, tex_h, 0u, 0u, 0u, 0u, vb_gtt, 32u);
    i965_emit_3d_primitive(d, 3u);
    i965_ring_commit(d);
    return true;
}

bool i965_hw_draw_tex_tris(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                           uint32_t z_vram_off, bool z_write,
                           uint32_t tex_vram_off, uint32_t tex_w, uint32_t tex_h,
                           const abi::GpuTexVertex3dZ* verts, uint32_t tri_count) {
    auto* d = reinterpret_cast<I965Dev*>(self);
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
        const uint32_t vb_gtt = i965_alloc_vb(d, vcount * 8u * 4u, &vb);
        for (uint32_t i = 0; i < vcount; ++i) {
            const auto& v = verts[done * 3u + i];
            vb[i * 8u + 0u] = f2u(static_cast<float>(v.x));
            vb[i * 8u + 1u] = f2u(static_cast<float>(v.y));
            vb[i * 8u + 2u] = f2u(static_cast<float>(v.z) / 65535.0f);
            vb[i * 8u + 3u] = f2u((v.q != 0) ? (static_cast<float>(v.q) * inv_uv) : 1.0f);
            vb[i * 8u + 4u] = v.rgb;
            vb[i * 8u + 5u] = 0u;
            vb[i * 8u + 6u] = f2u(static_cast<float>(v.u) * inv_uv);
            vb[i * 8u + 7u] = f2u(static_cast<float>(v.v) * inv_uv);
        }
        if (!i965_ring_wait_space(d, 64u)) return false;
        i965_emit_3d_pipeline(d, dst_vram_off, pitch_px, z_vram_off, z_write,
                              1u, tex_vram_off, tex_w, tex_h, 0u, 0u, 0u, 0u, vb_gtt, 32u);
        i965_emit_3d_primitive(d, vcount);
        i965_ring_commit(d);
        done += batch;
    }
    return true;
}

bool i965_hw_draw_dual_tex_tris(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                                uint32_t z_vram_off, bool z_write,
                                uint32_t tex0_vram_off, uint32_t tex0_w, uint32_t tex0_h,
                                uint32_t tex1_vram_off, uint32_t tex1_w, uint32_t tex1_h,
                                uint32_t tex1_flags,
                                const abi::GpuDualTexVertex3dZ* verts, uint32_t tri_count) {
    auto* d = reinterpret_cast<I965Dev*>(self);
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
        const uint32_t vb_gtt = i965_alloc_vb(d, vcount * 10u * 4u, &vb);
        for (uint32_t i = 0; i < vcount; ++i) {
            const auto& v = verts[done * 3u + i];
            vb[i * 10u + 0u] = f2u(static_cast<float>(v.x));
            vb[i * 10u + 1u] = f2u(static_cast<float>(v.y));
            vb[i * 10u + 2u] = f2u(static_cast<float>(v.z) / 65535.0f);
            vb[i * 10u + 3u] = f2u((v.q != 0) ? (static_cast<float>(v.q) * inv_uv) : 1.0f);
            vb[i * 10u + 4u] = v.rgb;
            vb[i * 10u + 5u] = 0u;
            vb[i * 10u + 6u] = f2u(static_cast<float>(v.u0) * inv_uv);
            vb[i * 10u + 7u] = f2u(static_cast<float>(v.v0) * inv_uv);
            vb[i * 10u + 8u] = f2u(static_cast<float>(v.u1) * inv_uv);
            vb[i * 10u + 9u] = f2u(static_cast<float>(v.v1) * inv_uv);
        }
        if (!i965_ring_wait_space(d, 64u)) return false;
        i965_emit_3d_pipeline(d, dst_vram_off, pitch_px, z_vram_off, z_write,
                              2u, tex0_vram_off, tex0_w, tex0_h,
                              tex1_vram_off, tex1_w, tex1_h, tex1_flags, vb_gtt, 40u);
        i965_emit_3d_primitive(d, vcount);
        i965_ring_commit(d);
        done += batch;
    }
    return true;
}

bool i965_hw_draw_tex_tris_f(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                             uint32_t z_vram_off, bool z_write,
                             uint32_t tex_vram_off, uint32_t tex_w, uint32_t tex_h,
                             const abi::GpuWarpVtx1F* verts, uint32_t tri_count) {
    auto* d = reinterpret_cast<I965Dev*>(self);
    if (!d->ring_ready || !verts || tri_count == 0u || pitch_px == 0u || tex_w == 0u || tex_h == 0u) return false;
    if (dst_vram_off >= d->base.vram_bytes || tex_vram_off >= d->base.vram_bytes) return false;
    if (z_vram_off != 0xFFFFFFFFu && z_vram_off >= d->base.vram_bytes) return false;

    // GpuWarpVtx1F is 8 dwords (32 bytes): x, y, z, rhw, color, spec, u0, v0 — matches our VB layout 1:1.
    const uint32_t max_batch = 512u;
    uint32_t done = 0u;
    while (done < tri_count) {
        const uint32_t batch = (tri_count - done > max_batch) ? max_batch : (tri_count - done);
        const uint32_t vcount = batch * 3u;
        const uint32_t total_dw = vcount * 8u;
        volatile uint32_t* vb = nullptr;
        const uint32_t vb_gtt = i965_alloc_vb(d, total_dw * 4u, &vb);
        const auto* src = reinterpret_cast<const uint32_t*>(verts + done * 3u);
        for (uint32_t i = 0; i < total_dw; ++i) vb[i] = src[i];

        if (!i965_ring_wait_space(d, 64u)) return false;
        i965_emit_3d_pipeline(d, dst_vram_off, pitch_px, z_vram_off, z_write,
                              1u, tex_vram_off, tex_w, tex_h, 0u, 0u, 0u, 0u, vb_gtt, 32u);
        i965_emit_3d_primitive(d, vcount);
        i965_ring_commit(d);
        done += batch;
    }
    return true;
}

bool i965_hw_draw_dual_tex_tris_f(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                                  uint32_t z_vram_off, bool z_write,
                                  uint32_t tex0_vram_off, uint32_t tex0_w, uint32_t tex0_h,
                                  uint32_t tex1_vram_off, uint32_t tex1_w, uint32_t tex1_h,
                                  uint32_t tex1_flags,
                                  const abi::GpuWarpVtx2F* verts, uint32_t tri_count) {
    auto* d = reinterpret_cast<I965Dev*>(self);
    if (!d->ring_ready || !verts || tri_count == 0u || pitch_px == 0u) return false;
    if (tex0_w == 0u || tex0_h == 0u || tex1_w == 0u || tex1_h == 0u) return false;
    if (dst_vram_off >= d->base.vram_bytes || tex0_vram_off >= d->base.vram_bytes ||
        tex1_vram_off >= d->base.vram_bytes) return false;
    if (z_vram_off != 0xFFFFFFFFu && z_vram_off >= d->base.vram_bytes) return false;

    // GpuWarpVtx2F is 10 dwords (40 bytes): x, y, z, rhw, color, spec, u0, v0, u1, v1 — matches our VB layout 1:1.
    const uint32_t max_batch = 384u;
    uint32_t done = 0u;
    while (done < tri_count) {
        const uint32_t batch = (tri_count - done > max_batch) ? max_batch : (tri_count - done);
        const uint32_t vcount = batch * 3u;
        const uint32_t total_dw = vcount * 10u;
        volatile uint32_t* vb = nullptr;
        const uint32_t vb_gtt = i965_alloc_vb(d, total_dw * 4u, &vb);
        const auto* src = reinterpret_cast<const uint32_t*>(verts + done * 3u);
        for (uint32_t i = 0; i < total_dw; ++i) vb[i] = src[i];

        if (!i965_ring_wait_space(d, 64u)) return false;
        i965_emit_3d_pipeline(d, dst_vram_off, pitch_px, z_vram_off, z_write,
                              2u, tex0_vram_off, tex0_w, tex0_h,
                              tex1_vram_off, tex1_w, tex1_h, tex1_flags, vb_gtt, 40u);
        i965_emit_3d_primitive(d, vcount);
        i965_ring_commit(d);
        done += batch;
    }
    return true;
}

bool i965_hw_upload_tex(FbDev* self, uint32_t tex_vram_off, uint32_t tex_w, uint32_t tex_h,
                        uint32_t x, uint32_t y, uint32_t w, uint32_t h,
                        const uint32_t* pixels) {
    auto* d = reinterpret_cast<I965Dev*>(self);
    if (!upload_tex_linear(d->base.pixels, d->base.vram_bytes, tex_vram_off, tex_w, tex_h,
                           x, y, w, h, pixels)) {
        return false;
    }
    if (d->ring_ready && d->last_engine == 2u && i965_ring_wait_space(d, 4u)) {
        i965_ring_emit(d, kCmdPipeControl);
        i965_ring_emit(d, (1u << 10) | (1u << 0)); // TC_FLUSH | DC_FLUSH
        i965_ring_emit(d, 0u);
        i965_ring_emit(d, 0u);
        i965_ring_commit(d);
    }
    return true;
}

// Minimal TGSI Fragment Shader -> Intel Gen4/Gen4.5 SIMD8 WM EU compiler
bool i965_map_tgsi_reg(const TgsiReg& reg, uint32_t* out_file, uint32_t* out_grf) {
    uint32_t file = kEuFileGrf, base = 8u;
    switch (reg.file) {
        case TgsiRegFile::kOut:   file = kEuFileMrf; base = 2u; break;
        case TgsiRegFile::kTemp:  file = kEuFileGrf; base = 16u + (reg.idx & 3u) * 4u; break;
        case TgsiRegFile::kIn:    file = kEuFileGrf; base = (reg.idx == 0u) ? 8u : 12u; break;
        case TgsiRegFile::kConst: file = kEuFileGrf; base = 2u; break;
        case TgsiRegFile::kSamp:  file = kEuFileImm; base = reg.idx & 1u; break;
        default: return false;
    }
    if (out_file) *out_file = file;
    if (out_grf)  *out_grf = base;
    return true;
}

bool i965_hw_create_shader(FbDev* self, uint32_t shader_id, uint32_t stage,
                           const char* tgsi, size_t len) {
    auto* d = reinterpret_cast<I965Dev*>(self);
    if (stage != 1u || shader_id == 0u || !tgsi || len == 0u || d->state_va == 0) return false;

    const uint32_t kDpRtWriteSimd8 = (0u << 0) | (0x08u << 8) | (0x0Cu << 12);
    EuProg p{};
    p.emit(eu_op2(kEuOpMov, kEuExec8, kEuFileMrf, 0, kEuTypeUd, kEuFileGrf, 0, kEuTypeUd, 0, 0, 0, 1u));
    // Interpolate IN[0] (RGBA) -> r8..r11 and IN[1] (UV0) -> r12..r13
    for (uint32_t c = 0; c < 4u; ++c) p.emit_interp(d->gen, kEuFileGrf, 8u + c, 3u + c, 1u);
    p.emit_interp(d->gen, kEuFileGrf, 12u, 7u, 1u);
    p.emit_interp(d->gen, kEuFileGrf, 13u, 8u, 1u);

    size_t pos = 0;
    uint32_t emitted = 0u;
    while (pos < len && p.count < 88u) {
        size_t nl = pos;
        while (nl < len && tgsi[nl] != '\n') ++nl;
        TgsiInsn ins{};
        const bool ok = tgsi_parse_line(tgsi + pos, nl - pos, &ins);
        pos = (nl < len) ? (nl + 1u) : len;
        if (!ok) continue;

        if (ins.op == TgsiOp::kTex && ins.num_ops >= 3u) {
            uint32_t df = 0, dg = 0, cf = 0, cg = 0, sf = 0, sg = 0;
            if (i965_map_tgsi_reg(ins.ops[0], &df, &dg) &&
                i965_map_tgsi_reg(ins.ops[1], &cf, &cg) &&
                i965_map_tgsi_reg(ins.ops[2], &sf, &sg)) {
                const uint32_t sdesc = ((1u + sg) << 0) | (sg << 8);
                p.emit(eu_op2(kEuOpMov, kEuExec8, kEuFileMrf, 1u, kEuTypeF, cf, cg, kEuTypeF, 0, 0, 0));
                p.emit(eu_op2(kEuOpMov, kEuExec8, kEuFileMrf, 2u, kEuTypeF, cf, cg + 1u, kEuTypeF, 0, 0, 0));
                p.emit(eu_send(kEuExec8, (df == kEuFileGrf) ? dg : 28u, 0, kSfidSampler, 3u, 4u, sdesc, false));
                if (df == kEuFileMrf) {
                    for (uint32_t c = 0; c < 4u; ++c)
                        p.emit(eu_op2(kEuOpMov, kEuExec8, kEuFileMrf, dg + c, kEuTypeF, kEuFileGrf, 28u + c, kEuTypeF, 0, 0, 0));
                }
                ++emitted;
            }
            continue;
        }
        if (ins.op == TgsiOp::kMad && ins.num_ops >= 4u) {
            uint32_t df = 0, dg = 0, f0 = 0, g0 = 0, f1 = 0, g1 = 0, f2 = 0, g2 = 0;
            if (i965_map_tgsi_reg(ins.ops[0], &df, &dg) &&
                i965_map_tgsi_reg(ins.ops[1], &f0, &g0) &&
                i965_map_tgsi_reg(ins.ops[2], &f1, &g1) &&
                i965_map_tgsi_reg(ins.ops[3], &f2, &g2)) {
                for (uint32_t c = 0; c < 4u; ++c) {
                    p.emit(eu_op2(kEuOpMul, kEuExec8, kEuFileGrf, 28u + c, kEuTypeF, f0, g0 + c, kEuTypeF, f1, g1 + c, kEuTypeF));
                    p.emit(eu_op2(kEuOpAdd, kEuExec8, df, dg + c, kEuTypeF, kEuFileGrf, 28u + c, kEuTypeF, f2, g2 + c, kEuTypeF, 0u, false, ins.sat));
                }
                ++emitted;
            }
            continue;
        }

        uint32_t eu_op = 0xFFu;
        bool is_sub = false;
        switch (ins.op) {
            case TgsiOp::kMov: eu_op = kEuOpMov; break;
            case TgsiOp::kAdd: eu_op = kEuOpAdd; break;
            case TgsiOp::kSub: eu_op = kEuOpAdd; is_sub = true; break;
            case TgsiOp::kMul: eu_op = kEuOpMul; break;
            case TgsiOp::kDp3: eu_op = kEuOpDp3; break;
            case TgsiOp::kDp4: eu_op = kEuOpDp4; break;
            default: break;
        }
        if (eu_op != 0xFFu && ins.num_ops >= 2u) {
            uint32_t df = 0, dg = 0, f0 = 0, g0 = 0, f1 = kEuFileGrf, g1 = 0;
            bool neg1 = false;
            if (!i965_map_tgsi_reg(ins.ops[0], &df, &dg)) continue;
            if (!i965_map_tgsi_reg(ins.ops[1], &f0, &g0)) continue;
            if (ins.num_ops >= 3u) {
                (void)i965_map_tgsi_reg(ins.ops[2], &f1, &g1);
                neg1 = ins.ops[2].neg;
            }
            for (uint32_t c = 0; c < 4u; ++c) {
                p.emit(eu_op2(eu_op, kEuExec8, df, dg + c, kEuTypeF, f0, g0 + c, kEuTypeF,
                              f1, g1 + c, kEuTypeF, 0u, is_sub ^ neg1, ins.sat));
            }
            ++emitted;
        }
    }
    if (emitted == 0u) return false;
    p.emit(eu_send(kEuExec8, 0, 0, kSfidDataPort, 6u, 0u, kDpRtWriteSimd8, true));
    if (p.overflow || static_cast<uint32_t>(p.count) * 16u > kStKernelTgsiSize) return false;

    size_t slot = kMaxI965Shaders;
    for (size_t i = 0; i < kMaxI965Shaders; ++i) {
        if (d->shader_valid[i] && d->shader_ids[i] == shader_id) { slot = i; break; }
        if (!d->shader_valid[i] && slot == kMaxI965Shaders) slot = i;
    }
    if (slot >= kMaxI965Shaders) slot = 0u;
    d->shader_valid[slot] = true;
    d->shader_ids[slot] = shader_id;
    write_kernel(d, kStKernelTgsiBase + static_cast<uint32_t>(slot) * kStKernelTgsiSize, p.insns, p.count);
    if (d->bound_fs_id == shader_id) d->state_dirty = true;
    return true;
}

bool i965_hw_bind_shader(FbDev* self, uint32_t stage, uint32_t shader_id) {
    auto* d = reinterpret_cast<I965Dev*>(self);
    if (stage != 1u) return false;
    d->bound_fs_id = shader_id;
    d->state_dirty = true;
    return true;
}

const char* i965_chip_name(uint16_t dev_id, I965Gen* out_gen) {
    switch (dev_id) {
        case abi::kPciDevIntelI946GZ:
        case abi::kPciDevIntelQ965:
            *out_gen = I965Gen::kGen4;
            return "intel-gma3000";
        case abi::kPciDevIntelG35:
            *out_gen = I965Gen::kGen4;
            return "intel-x3500";
        case abi::kPciDevIntelG965:
            *out_gen = I965Gen::kGen4;
            return "intel-x3000";
        case abi::kPciDevIntelGM965:
        case abi::kPciDevIntelGME965:
            *out_gen = I965Gen::kGen4;
            return "intel-x3100";
        case abi::kPciDevIntelGM45:
        case abi::kPciDevIntelEgl:
        case abi::kPciDevIntelQ45:
        case abi::kPciDevIntelG45:
        case abi::kPciDevIntelG41:
        case abi::kPciDevIntelB43:
        case abi::kPciDevIntelB43Rev:
            *out_gen = I965Gen::kGen45;
            return "intel-x4500";
        default:
            *out_gen = I965Gen::kGen4;
            return "intel-i965";
    }
}

} // namespace fb::i965
