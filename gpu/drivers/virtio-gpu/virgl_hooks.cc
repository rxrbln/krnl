// virtio-gpu: virgl_hooks
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "virgl_drv_internal.h"

namespace fb::virgl_drv {


bool vgpu_hw_blit_mono1bpp(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                           uint32_t x, uint32_t y, uint32_t w, uint32_t h,
                           uint32_t fg_rgb, uint32_t bg_rgb,
                           const uint8_t* bits, size_t bits_len) {
    auto* d = reinterpret_cast<VirtioGpuDev*>(self);
    if (!bits || w == 0u || h == 0u || (w & 7u) != 0u || w > 2048u) return false;
    if (pitch_px != d->base.width) {
        vgpu_invalidate_tex_vram(d, dst_vram_off);
        return false;
    }
    if (x > d->base.width || w > d->base.width - x || y > d->base.height || h > d->base.height - y) return false;
    const size_t row_bytes = w / 8u;
    if (static_cast<uint64_t>(row_bytes) * static_cast<uint64_t>(h) > bits_len) return false;

    vgpu_flush_verts(d);
    const uint32_t dst_res = (dst_vram_off == 0u) ? kResFront : kResBack;
    const uint32_t fg = (fg_rgb & 0x00FFFFFFu) | 0xFF000000u;
    const uint32_t bg = (bg_rgb & 0x00FFFFFFu) | 0xFF000000u;
    const uint32_t max_rows = (2048u / w > 0u) ? (2048u / w) : 1u;

    for (uint32_t row = 0u; row < h; row += max_rows) {
        const uint32_t rh = (row + max_rows <= h) ? max_rows : (h - row);
        const uint32_t count = w * rh;
        cb_reserve(d, 12u + count);
        cb_push(d, virgl_cmd0(kVirglCcmdResourceInlineWrite, 0u, 11u + count));
        cb_push(d, dst_res);
        cb_push(d, 0u);     // level
        cb_push(d, 0u);     // usage
        cb_push(d, w * 4u); // stride
        cb_push(d, 0u);     // layer_stride
        cb_push(d, x);
        cb_push(d, y + row);
        cb_push(d, 0u);     // z
        cb_push(d, w);
        cb_push(d, rh);
        cb_push(d, 1u);     // d
        for (uint32_t r = 0u; r < rh; ++r) {
            const uint8_t* src_row = bits + static_cast<size_t>(row + r) * row_bytes;
            for (size_t bx = 0u; bx < row_bytes; ++bx) {
                const uint8_t m = src_row[bx];
                cb_push(d, (m & 0x80u) ? fg : bg);
                cb_push(d, (m & 0x40u) ? fg : bg);
                cb_push(d, (m & 0x20u) ? fg : bg);
                cb_push(d, (m & 0x10u) ? fg : bg);
                cb_push(d, (m & 0x08u) ? fg : bg);
                cb_push(d, (m & 0x04u) ? fg : bg);
                cb_push(d, (m & 0x02u) ? fg : bg);
                cb_push(d, (m & 0x01u) ? fg : bg);
            }
        }
    }
    d->res_dirty[(dst_res == kResBack) ? 1u : 0u] = true;
    return true;
}

bool vgpu_hw_fill_rect(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                       uint32_t x, uint32_t y, uint32_t w, uint32_t h, uint32_t rgb) {
    auto* d = reinterpret_cast<VirtioGpuDev*>(self);
    if (pitch_px != d->base.width) {
        vgpu_invalidate_tex_vram(d, dst_vram_off);
        return false; // Offscreen FBO -> let gpu-srv render in guest RAM
    }
    const uint32_t csurf = csurf_for_vram_off(dst_vram_off);
    const float rf = static_cast<float>((rgb >> 16) & 0xFFu) / 255.0f,
                gf = static_cast<float>((rgb >> 8) & 0xFFu) / 255.0f,
                bf = static_cast<float>(rgb & 0xFFu) / 255.0f;

    if (x == 0u && y == 0u && w >= d->base.width && h >= d->base.height) {
        vgpu_flush_verts(d);
        vgpu_restore_legacy_state(d);
        emit_set_fb(d, csurf, false);
        cb_reserve(d, 9u);
        cb_push(d, virgl_cmd0(kVirglCcmdClear, 0u, 8u));
        cb_push(d, kPipeClearColor0);
        cb_push(d, f32_bits(rf));
        cb_push(d, f32_bits(gf));
        cb_push(d, f32_bits(bf));
        cb_push(d, f32_bits(1.0f));
        cb_push(d, 0u);
        cb_push(d, 0u);
        cb_push(d, 0u);
        d->res_dirty[(csurf == kSurfBack) ? 1u : 0u] = true;
        return true;
    }

    // Partial rect -> 2 untextured screen-space triangles.
    const float inv_w = 2.0f / static_cast<float>(d->base.width),
                inv_h = 2.0f / static_cast<float>(d->base.height);
    const float x0 = static_cast<float>(x) * inv_w - 1.0f,
                y0 = static_cast<float>(y) * inv_h - 1.0f,
                x1 = static_cast<float>(x + w) * inv_w - 1.0f,
                y1 = static_cast<float>(y + h) * inv_h - 1.0f;
    if (d->vtx_cnt + 6u > kVboMaxVerts ||
        (d->vtx_cnt > 0 && (d->batch_cbuf != csurf || d->batch_zbuf ||
                            d->batch_fs != kObjFsGouraud || d->batch_dsa_s0 != 0u || d->batch_dsa_s1 != 0u))) {
        vgpu_flush_verts(d);
    }
    d->batch_cbuf   = csurf;
    d->batch_zbuf   = false;
    d->batch_fs     = kObjFsGouraud;
    d->batch_dsa_s0 = 0u;
    d->batch_dsa_s1 = 0u;
    d->batch_dsa_s3 = 0u;
    const VirglVertex v0{x0, y0, 0.0f, 1.0f, rf, gf, bf, 1.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f, 1.0f};
    const VirglVertex v1{x1, y0, 0.0f, 1.0f, rf, gf, bf, 1.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f, 1.0f};
    const VirglVertex v2{x1, y1, 0.0f, 1.0f, rf, gf, bf, 1.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f, 1.0f};
    const VirglVertex v3{x0, y1, 0.0f, 1.0f, rf, gf, bf, 1.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f, 1.0f};
    d->verts[d->vtx_cnt++] = v0;
    d->verts[d->vtx_cnt++] = v1;
    d->verts[d->vtx_cnt++] = v2;
    d->verts[d->vtx_cnt++] = v0;
    d->verts[d->vtx_cnt++] = v2;
    d->verts[d->vtx_cnt++] = v3;
    return true;
}

bool vgpu_hw_clear_z16(FbDev* self, uint32_t /*z_vram_off*/, uint32_t /*pitch_px*/,
                       uint32_t /*w*/, uint32_t /*h*/, uint16_t z16) {
    auto* d = reinterpret_cast<VirtioGpuDev*>(self);
    vgpu_flush_verts(d);
    vgpu_restore_legacy_state(d);
    const uint32_t csurf = d->bound_cbuf ? d->bound_cbuf : kSurfFront;
    emit_set_fb(d, csurf, true);
    union { double dv; uint32_t u[2]; } depth;
    depth.dv = static_cast<double>(z16) / 65535.0;
    cb_reserve(d, 9u);
    cb_push(d, virgl_cmd0(kVirglCcmdClear, 0u, 8u));
    cb_push(d, kPipeClearDepth);
    cb_push(d, 0u);
    cb_push(d, 0u);
    cb_push(d, 0u);
    cb_push(d, 0u);
    cb_push(d, depth.u[0]);
    cb_push(d, depth.u[1]);
    cb_push(d, 0u);
    return true;
}

bool vgpu_hw_clear_z24s8(FbDev* self, uint32_t /*z_vram_off*/, uint32_t /*pitch_px*/,
                         uint32_t /*w*/, uint32_t /*h*/, uint32_t z24_s8, uint32_t clear_mask) {
    auto* d = reinterpret_cast<VirtioGpuDev*>(self);
    vgpu_flush_verts(d);
    vgpu_restore_legacy_state(d);
    const uint32_t csurf = d->bound_cbuf ? d->bound_cbuf : kSurfFront;
    emit_set_fb(d, csurf, true);
    uint32_t bufs = 0u;
    if ((clear_mask & 1u) != 0u) bufs |= kPipeClearDepth;
    if ((clear_mask & 2u) != 0u) bufs |= kPipeClearStencil;
    if (bufs == 0u) return true;
    union { double dv; uint32_t u[2]; } depth;
    depth.dv = static_cast<double>(z24_s8 & 0x00FFFFFFu) / 16777215.0;
    const uint32_t sref = (z24_s8 >> 24) & 0xFFu;
    cb_reserve(d, 9u);
    cb_push(d, virgl_cmd0(kVirglCcmdClear, 0u, 8u));
    cb_push(d, bufs);
    cb_push(d, 0u);
    cb_push(d, 0u);
    cb_push(d, 0u);
    cb_push(d, 0u);
    cb_push(d, depth.u[0]);
    cb_push(d, depth.u[1]);
    cb_push(d, sref);
    return true;
}

bool vgpu_hw_upload_tex(FbDev* self, uint32_t tex_vram_off, uint32_t tex_w, uint32_t tex_h,
                        uint32_t x, uint32_t y, uint32_t w, uint32_t h, const uint32_t* pixels) {
    auto* d = reinterpret_cast<VirtioGpuDev*>(self);
    if (!pixels || w == 0 || h == 0) return false;
    VirglTexSlot* slot = vgpu_ensure_tex_res(d, tex_vram_off, tex_w, tex_h);
    if (!slot) return false;
    vgpu_flush_verts(d);
    const uint32_t count = w * h;
    cb_reserve(d, 12u + count);
    cb_push(d, virgl_cmd0(kVirglCcmdResourceInlineWrite, 0u, 11u + count));
    cb_push(d, slot->res_id);
    cb_push(d, 0u);     // level
    cb_push(d, 0u);     // usage
    cb_push(d, w * 4u); // stride
    cb_push(d, 0u);     // layer_stride
    cb_push(d, x);
    cb_push(d, y);
    cb_push(d, 0u);     // z
    cb_push(d, w);
    cb_push(d, h);
    cb_push(d, 1u);     // d
    for (uint32_t i = 0; i < count; ++i) cb_push(d, pixels[i]);
    return vgpu_submit_cb(d);
}

bool vgpu_hw_draw_gouraud_tri(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                              uint32_t z_vram_off, bool z_write,
                              int32_t x0, int32_t y0, int32_t z0, uint32_t rgb0,
                              int32_t x1, int32_t y1, int32_t z1, uint32_t rgb1,
                              int32_t x2, int32_t y2, int32_t z2, uint32_t rgb2) {
    auto* d = reinterpret_cast<VirtioGpuDev*>(self);
    if (pitch_px != d->base.width) {
        vgpu_invalidate_tex_vram(d, dst_vram_off);
        return false;
    }
    const uint32_t csurf = csurf_for_vram_off(dst_vram_off);
    const bool use_z = (z_vram_off != 0xFFFFFFFFu) && ((d->state_flags & 1u) != 0u);
    const bool need_ds = (z_vram_off != 0xFFFFFFFFu) || ((d->state_flags & (1u << 24)) != 0u);
    uint32_t ds0 = 0u, ds1 = 0u, ds3 = 0u;
    build_dsa_words(d, use_z, z_write, ds0, ds1, ds3);

    const uint32_t want_fs = d->user_fs ? d->user_fs : kObjFsGouraud;
    if (d->vtx_cnt + 3u > kVboMaxVerts ||
        (d->vtx_cnt > 0 && (d->batch_cbuf != csurf || d->batch_zbuf != need_ds ||
                            d->batch_fs != want_fs || d->batch_dsa_s0 != ds0 ||
                            d->batch_dsa_s1 != ds1 || d->batch_dsa_s3 != ds3))) {
        vgpu_flush_verts(d);
    }
    d->batch_cbuf   = csurf;
    d->batch_zbuf   = need_ds;
    d->batch_fs     = want_fs;
    d->batch_dsa_s0 = ds0;
    d->batch_dsa_s1 = ds1;
    d->batch_dsa_s3 = ds3;

    const float inv_w = 2.0f / static_cast<float>(d->base.width),
                inv_h = 2.0f / static_cast<float>(d->base.height);
    auto push_v = [&](int32_t x, int32_t y, int32_t z16, uint32_t rgb) {
        const float zf = (z16 < 0) ? 0.0f : ((z16 > 65535) ? 1.0f : (static_cast<float>(z16) / 65535.0f));
        const uint32_t a8 = (rgb >> 24) & 0xFFu;
        const float af = (a8 == 0u) ? 1.0f : (static_cast<float>(a8) / 255.0f);
        d->verts[d->vtx_cnt++] = VirglVertex{
            static_cast<float>(x) * inv_w - 1.0f,
            static_cast<float>(y) * inv_h - 1.0f,
            zf, 1.0f,
            static_cast<float>((rgb >> 16) & 0xFFu) / 255.0f,
            static_cast<float>((rgb >> 8) & 0xFFu) / 255.0f,
            static_cast<float>(rgb & 0xFFu) / 255.0f,
            af,
            0.0f, 0.0f, 0.0f, 1.0f,
            0.0f, 0.0f, 0.0f, 1.0f,
        };
    };
    push_v(x0, y0, z0, rgb0);
    push_v(x1, y1, z1, rgb1);
    push_v(x2, y2, z2, rgb2);
    return true;
}

bool vgpu_hw_draw_tex_tri(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                          uint32_t z_vram_off, bool z_write,
                          uint32_t tex_vram_off, uint32_t tex_w, uint32_t tex_h,
                          int32_t x0, int32_t y0, int32_t z0, uint32_t rgb0, int32_t u0, int32_t v0, int32_t q0,
                          int32_t x1, int32_t y1, int32_t z1, uint32_t rgb1, int32_t u1, int32_t v1, int32_t q1,
                          int32_t x2, int32_t y2, int32_t z2, uint32_t rgb2, int32_t u2, int32_t v2, int32_t q2) {
    auto* d = reinterpret_cast<VirtioGpuDev*>(self);
    if (pitch_px != d->base.width) {
        vgpu_invalidate_tex_vram(d, dst_vram_off);
        return false;
    }
    VirglTexSlot* slot = vgpu_resolve_tex_slot(d, tex_vram_off, tex_w, tex_h);
    if (!slot) return false;
    if (d->bound_sview[0] != slot->sview_id) {
        vgpu_flush_verts(d);
        emit_bind_sviews(d, slot->sview_id, 0u);
    }
    const uint32_t csurf = csurf_for_vram_off(dst_vram_off);
    const bool use_z = (z_vram_off != 0xFFFFFFFFu) && ((d->state_flags & 1u) != 0u);
    const bool need_ds = (z_vram_off != 0xFFFFFFFFu) || ((d->state_flags & (1u << 24)) != 0u);
    uint32_t ds0 = 0u, ds1 = 0u, ds3 = 0u;
    build_dsa_words(d, use_z, z_write, ds0, ds1, ds3);

    uint32_t want_fs = d->user_fs;
    if (!want_fs) {
        if ((d->state_flags & (1u << 22)) != 0u)      want_fs = kObjFsTexAdd;
        else if ((d->state_flags & (1u << 21)) != 0u) want_fs = kObjFsTexMod2x;
        else                                          want_fs = kObjFsTex;
    }
    if (d->vtx_cnt + 3u > kVboMaxVerts ||
        (d->vtx_cnt > 0 && (d->batch_cbuf != csurf || d->batch_zbuf != need_ds ||
                            d->batch_fs != want_fs || d->batch_dsa_s0 != ds0 ||
                            d->batch_dsa_s1 != ds1 || d->batch_dsa_s3 != ds3))) {
        vgpu_flush_verts(d);
    }
    d->batch_cbuf   = csurf;
    d->batch_zbuf   = need_ds;
    d->batch_fs     = want_fs;
    d->batch_dsa_s0 = ds0;
    d->batch_dsa_s1 = ds1;
    d->batch_dsa_s3 = ds3;

    const float inv_w = 2.0f / static_cast<float>(d->base.width),
                inv_h = 2.0f / static_cast<float>(d->base.height);
    auto push_v = [&](int32_t x, int32_t y, int32_t z16, uint32_t rgb, int32_t u16, int32_t v16, int32_t q16) {
        const float w_clip = (q16 > 0) ? (65536.0f / static_cast<float>(q16)) : 1.0f;
        const float xn = static_cast<float>(x) * inv_w - 1.0f,
                    yn = static_cast<float>(y) * inv_h - 1.0f,
                    zn = (z16 < 0) ? 0.0f : ((z16 > 65535) ? 1.0f : (static_cast<float>(z16) / 65535.0f));
        const uint32_t a8 = (rgb >> 24) & 0xFFu;
        const float af = (a8 == 0u) ? 1.0f : (static_cast<float>(a8) / 255.0f);
        d->verts[d->vtx_cnt++] = VirglVertex{
            xn * w_clip, yn * w_clip, zn * w_clip, w_clip,
            static_cast<float>((rgb >> 16) & 0xFFu) / 255.0f,
            static_cast<float>((rgb >> 8) & 0xFFu) / 255.0f,
            static_cast<float>(rgb & 0xFFu) / 255.0f,
            af,
            static_cast<float>(u16) / 65536.0f,
            static_cast<float>(v16) / 65536.0f,
            0.0f, 1.0f,
            0.0f, 0.0f, 0.0f, 1.0f,
        };
    };
    push_v(x0, y0, z0, rgb0, u0, v0, q0);
    push_v(x1, y1, z1, rgb1, u1, v1, q1);
    push_v(x2, y2, z2, rgb2, u2, v2, q2);
    return true;
}

bool vgpu_hw_draw_dual_tex_tris(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                                uint32_t z_vram_off, bool z_write,
                                uint32_t tex0_vram_off, uint32_t tex0_w, uint32_t tex0_h,
                                uint32_t tex1_vram_off, uint32_t tex1_w, uint32_t tex1_h,
                                uint32_t tex1_flags,
                                const abi::GpuDualTexVertex3dZ* verts, uint32_t tri_count) {
    auto* d = reinterpret_cast<VirtioGpuDev*>(self);
    if (!verts || tri_count == 0u || pitch_px != d->base.width) {
        if (pitch_px != d->base.width) vgpu_invalidate_tex_vram(d, dst_vram_off);
        return false;
    }
    VirglTexSlot* s0 = vgpu_resolve_tex_slot(d, tex0_vram_off, tex0_w, tex0_h);
    VirglTexSlot* s1 = vgpu_resolve_tex_slot(d, tex1_vram_off, tex1_w, tex1_h);
    if (!s0 || !s1) return false;

    const uint32_t samp0_idx = (((d->state_flags >> 9) & 1u) << 0) |
                               (((d->state_flags >> 10) & 1u) << 1) |
                               (((d->state_flags >> 8) & 1u) << 2);
    const uint32_t samp1_idx = (((tex1_flags >> 4) & 1u) << 0) |
                               (((tex1_flags >> 5) & 1u) << 1) |
                               (((tex1_flags >> 3) & 1u) << 2);
    const uint32_t samp0 = kObjSampBase + samp0_idx;
    const uint32_t samp1 = kObjSampBase + samp1_idx;

    if (d->bound_sview[0] != s0->sview_id || d->bound_sview[1] != s1->sview_id ||
        d->bound_samp[0] != samp0 || d->bound_samp[1] != samp1) {
        vgpu_flush_verts(d);
        emit_bind_sviews(d, s0->sview_id, s1->sview_id);
        emit_bind_samps(d, samp0, samp1);
    }

    uint32_t want_fs = kObjFsDualMod;
    if ((tex1_flags & (1u << 2)) != 0u)      want_fs = kObjFsDualDecal;
    else if ((tex1_flags & (1u << 1)) != 0u) want_fs = kObjFsDualAdd;
    else if ((tex1_flags & (1u << 0)) != 0u) want_fs = kObjFsDualMod2x;

    const uint32_t csurf = csurf_for_vram_off(dst_vram_off);
    const bool use_z = (z_vram_off != 0xFFFFFFFFu) && ((d->state_flags & 1u) != 0u);
    const bool need_ds = (z_vram_off != 0xFFFFFFFFu) || ((d->state_flags & (1u << 24)) != 0u);
    uint32_t ds0 = 0u, ds1 = 0u, ds3 = 0u;
    build_dsa_words(d, use_z, z_write, ds0, ds1, ds3);

    const float inv_w = 2.0f / static_cast<float>(d->base.width),
                inv_h = 2.0f / static_cast<float>(d->base.height);
    for (uint32_t t = 0u; t < tri_count; ++t) {
        if (d->vtx_cnt + 3u > kVboMaxVerts ||
            (d->vtx_cnt > 0 && (d->batch_cbuf != csurf || d->batch_zbuf != need_ds ||
                                d->batch_fs != want_fs || d->batch_dsa_s0 != ds0 ||
                                d->batch_dsa_s1 != ds1 || d->batch_dsa_s3 != ds3))) {
            vgpu_flush_verts(d);
        }
        d->batch_cbuf   = csurf;
        d->batch_zbuf   = need_ds;
        d->batch_fs     = want_fs;
        d->batch_dsa_s0 = ds0;
        d->batch_dsa_s1 = ds1;
        d->batch_dsa_s3 = ds3;
        for (uint32_t k = 0u; k < 3u; ++k) {
            const abi::GpuDualTexVertex3dZ& v = verts[t * 3u + k];
            const float w_clip = (v.q > 0) ? (65536.0f / static_cast<float>(v.q)) : 1.0f;
            const float xn = static_cast<float>(v.x) * inv_w - 1.0f,
                        yn = static_cast<float>(v.y) * inv_h - 1.0f,
                        zn = (v.z < 0) ? 0.0f : ((v.z > 65535) ? 1.0f : (static_cast<float>(v.z) / 65535.0f));
            const uint32_t a8 = (v.rgb >> 24) & 0xFFu;
            const float af = (a8 == 0u) ? 1.0f : (static_cast<float>(a8) / 255.0f);
            d->verts[d->vtx_cnt++] = VirglVertex{
                xn * w_clip, yn * w_clip, zn * w_clip, w_clip,
                static_cast<float>((v.rgb >> 16) & 0xFFu) / 255.0f,
                static_cast<float>((v.rgb >> 8) & 0xFFu) / 255.0f,
                static_cast<float>(v.rgb & 0xFFu) / 255.0f,
                af,
                static_cast<float>(v.u0) / 65536.0f,
                static_cast<float>(v.v0) / 65536.0f,
                static_cast<float>(v.u1) / 65536.0f,
                static_cast<float>(v.v1) / 65536.0f,
                0.0f, 0.0f, 0.0f, 1.0f,
            };
        }
    }
    return true;
}

bool vgpu_hw_draw_tex_tris_f(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                             uint32_t z_vram_off, bool z_write,
                             uint32_t tex_vram_off, uint32_t tex_w, uint32_t tex_h,
                             const abi::GpuWarpVtx1F* verts, uint32_t tri_count) {
    auto* d = reinterpret_cast<VirtioGpuDev*>(self);
    if (!verts || tri_count == 0u || pitch_px != d->base.width) {
        if (pitch_px != d->base.width) vgpu_invalidate_tex_vram(d, dst_vram_off);
        return false;
    }
    VirglTexSlot* slot = vgpu_resolve_tex_slot(d, tex_vram_off, tex_w, tex_h);
    if (!slot) return false;
    if (d->bound_sview[0] != slot->sview_id) {
        vgpu_flush_verts(d);
        emit_bind_sviews(d, slot->sview_id, 0u);
    }
    const uint32_t csurf = csurf_for_vram_off(dst_vram_off);
    const bool use_z = (z_vram_off != 0xFFFFFFFFu) && ((d->state_flags & 1u) != 0u);
    const bool need_ds = (z_vram_off != 0xFFFFFFFFu) || ((d->state_flags & (1u << 24)) != 0u);
    uint32_t ds0 = 0u, ds1 = 0u, ds3 = 0u;
    build_dsa_words(d, use_z, z_write, ds0, ds1, ds3);

    uint32_t want_fs = d->user_fs;
    if (!want_fs) {
        if (d->fog_enabled) {
            if ((d->state_flags & (1u << 22)) != 0u)      want_fs = kObjFsTexAddFog;
            else if ((d->state_flags & (1u << 21)) != 0u) want_fs = kObjFsTexMod2xFog;
            else                                          want_fs = kObjFsTexFog;
        } else {
            if ((d->state_flags & (1u << 22)) != 0u)      want_fs = kObjFsTexAdd;
            else if ((d->state_flags & (1u << 21)) != 0u) want_fs = kObjFsTexMod2x;
            else                                          want_fs = kObjFsTex;
        }
    }

    const float inv_w = 2.0f / static_cast<float>(d->base.width),
                inv_h = 2.0f / static_cast<float>(d->base.height);
    for (uint32_t t = 0u; t < tri_count; ++t) {
        if (d->vtx_cnt + 3u > kVboMaxVerts ||
            (d->vtx_cnt > 0 && (d->batch_cbuf != csurf || d->batch_zbuf != need_ds ||
                                d->batch_fs != want_fs || d->batch_dsa_s0 != ds0 ||
                                d->batch_dsa_s1 != ds1 || d->batch_dsa_s3 != ds3))) {
            vgpu_flush_verts(d);
        }
        d->batch_cbuf   = csurf;
        d->batch_zbuf   = need_ds;
        d->batch_fs     = want_fs;
        d->batch_dsa_s0 = ds0;
        d->batch_dsa_s1 = ds1;
        d->batch_dsa_s3 = ds3;
        for (uint32_t k = 0u; k < 3u; ++k) {
            const abi::GpuWarpVtx1F& v = verts[t * 3u + k];
            const float w_clip = (v.rhw > 0.0f) ? (1.0f / v.rhw) : 1.0f;
            const float xn = v.x * inv_w - 1.0f,
                        yn = v.y * inv_h - 1.0f,
                        zn = (v.z < 0.0f) ? 0.0f : ((v.z > 1.0f) ? 1.0f : v.z);
            d->verts[d->vtx_cnt++] = VirglVertex{
                xn * w_clip, yn * w_clip, zn * w_clip, w_clip,
                static_cast<float>((v.color >> 16) & 0xFFu) / 255.0f,
                static_cast<float>((v.color >> 8) & 0xFFu) / 255.0f,
                static_cast<float>(v.color & 0xFFu) / 255.0f,
                static_cast<float>((v.color >> 24) & 0xFFu) / 255.0f,
                v.u0, v.v0, 0.0f, 1.0f,
                static_cast<float>((v.specular >> 16) & 0xFFu) / 255.0f,
                static_cast<float>((v.specular >> 8) & 0xFFu) / 255.0f,
                static_cast<float>(v.specular & 0xFFu) / 255.0f,
                static_cast<float>((v.specular >> 24) & 0xFFu) / 255.0f,
            };
        }
    }
    return true;
}

bool vgpu_hw_draw_dual_tex_tris_f(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                                  uint32_t z_vram_off, bool z_write,
                                  uint32_t tex0_vram_off, uint32_t tex0_w, uint32_t tex0_h,
                                  uint32_t tex1_vram_off, uint32_t tex1_w, uint32_t tex1_h,
                                  uint32_t tex1_flags,
                                  const abi::GpuWarpVtx2F* verts, uint32_t tri_count) {
    auto* d = reinterpret_cast<VirtioGpuDev*>(self);
    if (!verts || tri_count == 0u || pitch_px != d->base.width) {
        if (pitch_px != d->base.width) vgpu_invalidate_tex_vram(d, dst_vram_off);
        return false;
    }
    VirglTexSlot* s0 = vgpu_resolve_tex_slot(d, tex0_vram_off, tex0_w, tex0_h);
    VirglTexSlot* s1 = vgpu_resolve_tex_slot(d, tex1_vram_off, tex1_w, tex1_h);
    if (!s0 || !s1) return false;

    const uint32_t samp0_idx = (((d->state_flags >> 9) & 1u) << 0) |
                               (((d->state_flags >> 10) & 1u) << 1) |
                               (((d->state_flags >> 8) & 1u) << 2);
    const uint32_t samp1_idx = (((tex1_flags >> 4) & 1u) << 0) |
                               (((tex1_flags >> 5) & 1u) << 1) |
                               (((tex1_flags >> 3) & 1u) << 2);
    const uint32_t samp0 = kObjSampBase + samp0_idx;
    const uint32_t samp1 = kObjSampBase + samp1_idx;

    if (d->bound_sview[0] != s0->sview_id || d->bound_sview[1] != s1->sview_id ||
        d->bound_samp[0] != samp0 || d->bound_samp[1] != samp1) {
        vgpu_flush_verts(d);
        emit_bind_sviews(d, s0->sview_id, s1->sview_id);
        emit_bind_samps(d, samp0, samp1);
    }

    uint32_t want_fs = d->fog_enabled ? kObjFsDualModFog : kObjFsDualMod;
    if ((tex1_flags & (1u << 2)) != 0u)      want_fs = d->fog_enabled ? kObjFsDualDecalFog : kObjFsDualDecal;
    else if ((tex1_flags & (1u << 1)) != 0u) want_fs = d->fog_enabled ? kObjFsDualAddFog   : kObjFsDualAdd;
    else if ((tex1_flags & (1u << 0)) != 0u) want_fs = d->fog_enabled ? kObjFsDualMod2xFog : kObjFsDualMod2x;

    const uint32_t csurf = csurf_for_vram_off(dst_vram_off);
    const bool use_z = (z_vram_off != 0xFFFFFFFFu) && ((d->state_flags & 1u) != 0u);
    const bool need_ds = (z_vram_off != 0xFFFFFFFFu) || ((d->state_flags & (1u << 24)) != 0u);
    uint32_t ds0 = 0u, ds1 = 0u, ds3 = 0u;
    build_dsa_words(d, use_z, z_write, ds0, ds1, ds3);

    const float inv_w = 2.0f / static_cast<float>(d->base.width),
                inv_h = 2.0f / static_cast<float>(d->base.height);
    for (uint32_t t = 0u; t < tri_count; ++t) {
        if (d->vtx_cnt + 3u > kVboMaxVerts ||
            (d->vtx_cnt > 0 && (d->batch_cbuf != csurf || d->batch_zbuf != need_ds ||
                                d->batch_fs != want_fs || d->batch_dsa_s0 != ds0 ||
                                d->batch_dsa_s1 != ds1 || d->batch_dsa_s3 != ds3))) {
            vgpu_flush_verts(d);
        }
        d->batch_cbuf   = csurf;
        d->batch_zbuf   = need_ds;
        d->batch_fs     = want_fs;
        d->batch_dsa_s0 = ds0;
        d->batch_dsa_s1 = ds1;
        d->batch_dsa_s3 = ds3;
        for (uint32_t k = 0u; k < 3u; ++k) {
            const abi::GpuWarpVtx2F& v = verts[t * 3u + k];
            const float w_clip = (v.rhw > 0.0f) ? (1.0f / v.rhw) : 1.0f;
            const float xn = v.x * inv_w - 1.0f,
                        yn = v.y * inv_h - 1.0f,
                        zn = (v.z < 0.0f) ? 0.0f : ((v.z > 1.0f) ? 1.0f : v.z);
            d->verts[d->vtx_cnt++] = VirglVertex{
                xn * w_clip, yn * w_clip, zn * w_clip, w_clip,
                static_cast<float>((v.color >> 16) & 0xFFu) / 255.0f,
                static_cast<float>((v.color >> 8) & 0xFFu) / 255.0f,
                static_cast<float>(v.color & 0xFFu) / 255.0f,
                static_cast<float>((v.color >> 24) & 0xFFu) / 255.0f,
                v.u0, v.v0, v.u1, v.v1,
                static_cast<float>((v.specular >> 16) & 0xFFu) / 255.0f,
                static_cast<float>((v.specular >> 8) & 0xFFu) / 255.0f,
                static_cast<float>(v.specular & 0xFFu) / 255.0f,
                static_cast<float>((v.specular >> 24) & 0xFFu) / 255.0f,
            };
        }
    }
    return true;
}

void vgpu_hw_set_fog(FbDev* self, bool enabled, uint32_t rgb) {
    auto* d = reinterpret_cast<VirtioGpuDev*>(self);
    rgb &= 0x00FFFFFFu;
    if (d->fog_enabled == enabled && d->fog_rgb == rgb) return;
    vgpu_flush_verts(d);
    d->fog_enabled  = enabled;
    d->fog_rgb      = rgb;
    d->fog_cb_dirty = true;
}

void vgpu_hw_set_alpha_func(FbDev* self, uint32_t func, uint8_t ref8) {
    auto* d = reinterpret_cast<VirtioGpuDev*>(self);
    vgpu_flush_verts(d);
    d->alpha_func = func & 7u;
    d->alpha_ref  = ref8;
}

void vgpu_hw_set_stencil(FbDev* self, uint32_t func, uint8_t ref, uint8_t mask, uint8_t writemask,
                         uint32_t sfail, uint32_t zfail, uint32_t zpass) {
    auto* d = reinterpret_cast<VirtioGpuDev*>(self);
    vgpu_flush_verts(d);
    d->stencil_func  = func & 7u;
    d->stencil_ref   = ref;
    d->stencil_mask  = mask;
    d->stencil_wmask = writemask;
    d->stencil_sfail = sfail;
    d->stencil_zfail = zfail;
    d->stencil_zpass = zpass;
    cb_reserve(d, 2u);
    cb_push(d, virgl_cmd0(kVirglCcmdSetStencilRef, 0u, 1u));
    cb_push(d, static_cast<uint32_t>(ref) | (static_cast<uint32_t>(ref) << 8));
}

void vgpu_hw_set_3d_state(FbDev* self, uint32_t state_flags,
                          uint32_t sx, uint32_t sy, uint32_t sw, uint32_t sh) {
    auto* d = reinterpret_cast<VirtioGpuDev*>(self);
    vgpu_flush_verts(d);
    vgpu_restore_legacy_state(d);
    d->state_flags = state_flags;
    if ((state_flags & (1u << 15)) != 0u)      d->depth_func = 7u; // ALWAYS
    else if ((state_flags & (1u << 16)) != 0u) d->depth_func = 6u; // GEQUAL
    else if ((state_flags & (1u << 17)) != 0u) d->depth_func = 4u; // GREATER
    else if ((state_flags & (1u << 18)) != 0u) d->depth_func = 2u; // EQUAL
    else if ((state_flags & (1u << 19)) != 0u) d->depth_func = 5u; // NOTEQUAL
    else if ((state_flags & (1u << 5)) != 0u)  d->depth_func = 3u; // LEQUAL
    else                                       d->depth_func = 1u; // LESS

    uint32_t want_blend = kObjBlend;
    if ((state_flags & (1u << 26)) != 0u) { // k3dStateNoColorWrite
        want_blend = kObjBlendNoColor;
    } else if ((state_flags & 4u) != 0u) {
        if ((state_flags & (1u << 25)) != 0u)      want_blend = kObjBlendMul2x;
        else if ((state_flags & 128u) != 0u)       want_blend = kObjBlendMul;
        else if ((state_flags & 8u) != 0u)         want_blend = kObjBlendAdd;
        else                                       want_blend = kObjBlendAlpha;
    }
    if (d->bound_blend != want_blend) {
        cb_reserve(d, 2u);
        cb_push(d, virgl_cmd0(kVirglCcmdBindObject, kVirglObjBlend, 1u));
        cb_push(d, want_blend);
        d->bound_blend = want_blend;
    }

    const uint32_t samp0_idx = (((state_flags >> 9) & 1u) << 0) |
                               (((state_flags >> 10) & 1u) << 1) |
                               (((state_flags >> 8) & 1u) << 2);
    const uint32_t samp0 = kObjSampBase + samp0_idx;
    emit_bind_samps(d, samp0, d->bound_samp[1] ? d->bound_samp[1] : kObjSampBase);

    const bool sc_en = ((state_flags & 16u) != 0u);
    const uint32_t want_rs = sc_en ? kObjRsScissor : kObjRs;
    if (d->bound_rs != want_rs) {
        cb_reserve(d, 2u);
        cb_push(d, virgl_cmd0(kVirglCcmdBindObject, kVirglObjRasterizer, 1u));
        cb_push(d, want_rs);
        d->bound_rs = want_rs;
    }
    if (sc_en) {
        const uint32_t x0 = (sx < d->base.width) ? sx : d->base.width;
        const uint32_t y0 = (sy < d->base.height) ? sy : d->base.height;
        const uint32_t x1 = (sx + sw <= d->base.width) ? (sx + sw) : d->base.width;
        const uint32_t y1 = (sy + sh <= d->base.height) ? (sy + sh) : d->base.height;
        // Viewport has negative Y scale for Y_0_TOP, so flip scissor Y into window space.
        const uint32_t fy0 = d->base.height - y1;
        const uint32_t fy1 = d->base.height - y0;
        cb_reserve(d, 4u);
        cb_push(d, virgl_cmd0(kVirglCcmdSetScissorState, 0u, 3u));
        cb_push(d, 0u);
        cb_push(d, (x0 & 0xFFFFu) | ((fy0 & 0xFFFFu) << 16));
        cb_push(d, (x1 & 0xFFFFu) | ((fy1 & 0xFFFFu) << 16));
    }
}

bool vgpu_hw_create_shader(FbDev* self, uint32_t shader_id, uint32_t stage,
                           const char* tgsi, size_t len) {
    auto* d = reinterpret_cast<VirtioGpuDev*>(self);
    if (!tgsi || len == 0u || len >= 1024u || shader_id == 0u || shader_id > kMaxUserShaders) return false;
    vgpu_flush_verts(d);
    const uint32_t slot = shader_id - 1u;
    const uint32_t handle = kObjUserShaderBase + slot;
    if (d->user_shader_created[slot]) {
        cb_reserve(d, 2u);
        cb_push(d, virgl_cmd0(kVirglCcmdDestroyObject, kVirglObjShader, 1u));
        cb_push(d, handle);
        d->user_shader_created[slot] = false;
    }
    char zbuf[1024];
    for (size_t i = 0u; i < len; ++i) zbuf[i] = tgsi[i];
    zbuf[len] = '\0';
    const uint32_t ptype = (stage == 0u) ? kPipeShaderVertex : kPipeShaderFrag;
    emit_create_shader(d, handle, ptype, zbuf);
    if (!vgpu_submit_cb(d)) return false;
    d->user_shader_created[slot] = true;
    return true;
}

bool vgpu_hw_bind_shader(FbDev* self, uint32_t stage, uint32_t shader_id) {
    auto* d = reinterpret_cast<VirtioGpuDev*>(self);
    vgpu_flush_verts(d);
    if (stage == 1u) {
        if (shader_id == 0u) {
            d->user_fs = 0u;
        } else if (shader_id <= kMaxUserShaders && d->user_shader_created[shader_id - 1u]) {
            d->user_fs = kObjUserShaderBase + (shader_id - 1u);
        } else {
            return false;
        }
    }
    return true;
}

bool vgpu_hw_set_scanout(FbDev* self, uint32_t vram_off, bool /*vsync*/) {
    auto* d = reinterpret_cast<VirtioGpuDev*>(self);
    vgpu_flush_verts(d);
    vgpu_submit_cb(d);

    const uint32_t res_id = (vram_off == 0u) ? kResFront : kResBack;
    VgpuCtrlHdr resp{};

    VgpuSetScanout ss{};
    ss.hdr.type    = abi::cpu_to_le32(kVgpuCmdSetScanout);
    ss.r.width     = abi::cpu_to_le32(d->base.width);
    ss.r.height    = abi::cpu_to_le32(d->base.height);
    ss.scanout_id  = 0u;
    ss.resource_id = abi::cpu_to_le32(res_id);
    if (!vgpu_send_cmd(d, &ss, sizeof(ss), &resp, sizeof(resp))) return false;

    VgpuResourceFlush fl{};
    fl.hdr.type    = abi::cpu_to_le32(kVgpuCmdResourceFlush);
    fl.r.width     = abi::cpu_to_le32(d->base.width);
    fl.r.height    = abi::cpu_to_le32(d->base.height);
    fl.resource_id = abi::cpu_to_le32(res_id);
    return vgpu_send_cmd(d, &fl, sizeof(fl), &resp, sizeof(resp));
}

bool vgpu_hw_set_mode(FbDev* self, uint32_t width, uint32_t height, uint32_t bpp) {
    auto* d = reinterpret_cast<VirtioGpuDev*>(self);
    if (bpp != 32u || width < 64u || height < 64u || width > kReadbackBytes / 4u || height > 4096u) {
        return false;
    }
    const uint64_t fb_bytes = static_cast<uint64_t>(width) * 4u * static_cast<uint64_t>(height);
    if (fb_bytes > d->base.vram_bytes) return false;
    if (width == d->base.width && height == d->base.height) return true;

    // 1. Drain pending GPU work, unbind FBO, and destroy old scanout/depth surfaces.
    vgpu_flush_verts(d);
    cb_reserve(d, 10u);
    cb_push(d, virgl_cmd0(kVirglCcmdSetFramebufferState, 0u, 2u));
    cb_push(d, 0u); // nr_cbufs = 0
    cb_push(d, 0u); // zsurf = 0
    cb_push(d, virgl_cmd0(kVirglCcmdDestroyObject, kVirglObjSurface, 1u));
    cb_push(d, kSurfFront);
    cb_push(d, virgl_cmd0(kVirglCcmdDestroyObject, kVirglObjSurface, 1u));
    cb_push(d, kSurfBack);
    cb_push(d, virgl_cmd0(kVirglCcmdDestroyObject, kVirglObjSurface, 1u));
    cb_push(d, kSurfDepth);
    if (!vgpu_submit_cb(d)) return false;

    // 2. Disable scanout 0 before unreffing old front/back/depth/blit_tmp resources.
    VgpuCtrlHdr resp{};
    VgpuSetScanout ss{};
    ss.hdr.type    = abi::cpu_to_le32(kVgpuCmdSetScanout);
    ss.scanout_id  = 0u;
    ss.resource_id = 0u;
    vgpu_send_cmd(d, &ss, sizeof(ss), &resp, sizeof(resp));

    auto destroy_res = [&](uint32_t res_id) {
        VgpuCtxResource det{};
        det.hdr.type    = abi::cpu_to_le32(kVgpuCmdCtxDetachResource);
        det.hdr.ctx_id  = abi::cpu_to_le32(kCtxId);
        det.resource_id = abi::cpu_to_le32(res_id);
        vgpu_send_cmd(d, &det, sizeof(det), &resp, sizeof(resp));
        VgpuResourceUnref ur{};
        ur.hdr.type    = abi::cpu_to_le32(kVgpuCmdResourceUnref);
        ur.resource_id = abi::cpu_to_le32(res_id);
        vgpu_send_cmd(d, &ur, sizeof(ur), &resp, sizeof(resp));
    };
    destroy_res(kResFront);
    destroy_res(kResBack);
    destroy_res(kResDepth);
    if (d->blit_tmp_created) {
        destroy_res(kResBlitTmp);
        d->blit_tmp_created = false;
    }
    d->res_attached[0] = d->res_attached[1] = false;
    d->res_dirty[0]    = d->res_dirty[1]    = true;
    d->bound_cbuf      = 0u;
    d->bound_zbuf      = false;

    // 3. Recreate front/back color targets and depth/stencil buffer at the new resolution.
    const uint32_t rt_bind = kVirglBindRenderTarget | kVirglBindDisplayTarget |
                             kVirglBindScanout | kVirglBindSamplerView;
    if (!vgpu_create_res_3d(d, kResFront, kPipeTexture2d, kVirglFmtB8G8R8X8Unorm, rt_bind, width, height, kVgpuResFlagY0Top) ||
        !vgpu_create_res_3d(d, kResBack,  kPipeTexture2d, kVirglFmtB8G8R8X8Unorm, rt_bind, width, height, kVgpuResFlagY0Top) ||
        !vgpu_create_res_3d(d, kResDepth, kPipeTexture2d, kVirglFmtZ24S8Unorm, kVirglBindDepthStencil, width, height, kVgpuResFlagY0Top)) {
        return false;
    }

    auto create_surf = [&](uint32_t handle, uint32_t res_id, uint32_t fmt) {
        cb_push(d, virgl_cmd0(kVirglCcmdCreateObject, kVirglObjSurface, 5u));
        cb_push(d, handle);
        cb_push(d, res_id);
        cb_push(d, fmt);
        cb_push(d, 0u);
        cb_push(d, 0u);
    };
    cb_reserve(d, 48u);
    create_surf(kSurfFront, kResFront, kVirglFmtB8G8R8X8Unorm);
    create_surf(kSurfBack,  kResBack,  kVirglFmtB8G8R8X8Unorm);
    create_surf(kSurfDepth, kResDepth, kVirglFmtZ24S8Unorm);

    // Update legacy viewport for the new dimensions and clear front/back to black.
    cb_push(d, virgl_cmd0(kVirglCcmdSetViewportState, 0u, 7u));
    cb_push(d, 0u);
    cb_push(d, f32_bits(static_cast<float>(width) * 0.5f));
    cb_push(d, f32_bits(static_cast<float>(height) * -0.5f));
    cb_push(d, f32_bits(1.0f));
    cb_push(d, f32_bits(static_cast<float>(width) * 0.5f));
    cb_push(d, f32_bits(static_cast<float>(height) * 0.5f));
    cb_push(d, f32_bits(0.0f));

    for (uint32_t s = 0u; s < 2u; ++s) {
        emit_set_fb(d, s == 0u ? kSurfBack : kSurfFront, false);
        cb_reserve(d, 9u);
        cb_push(d, virgl_cmd0(kVirglCcmdClear, 0u, 8u));
        cb_push(d, kPipeClearColor0);
        cb_push(d, 0u); cb_push(d, 0u); cb_push(d, 0u); cb_push(d, f32_bits(1.0f));
        cb_push(d, 0u); cb_push(d, 0u); cb_push(d, 0u);
    }
    if (!vgpu_submit_cb(d)) return false;

    d->base.width    = width;
    d->base.height   = height;
    d->base.pitch    = width * 4u;
    d->base.bpp      = 32u;
    d->base.fb_bytes = static_cast<size_t>(fb_bytes);
    return vgpu_hw_set_scanout(&d->base, 0u, false);
}

void vgpu_hw_wait_idle(FbDev* self) {
    auto* d = reinterpret_cast<VirtioGpuDev*>(self);
    if (d->vtx_cnt > 0u || d->cb_len > 0u) {
        d->res_dirty[(d->bound_cbuf == kSurfBack) ? 1u : 0u] = true;
    }
    vgpu_flush_verts(d);
    vgpu_submit_cb(d);
}

// kReadPixels / sw_pipe runs after hw_wait_idle. Transfer tightly packed strips from
// the VirGL front/back resource, reusing a small DMA window for every request.
bool vgpu_hw_sync_front(FbDev* self, uint32_t vram_off, uint32_t x, uint32_t y, uint32_t w, uint32_t h) {
    auto* d = reinterpret_cast<VirtioGpuDev*>(self);
    if (!w || !h || x >= self->width || y >= self->height ||
        w > self->width - x || h > self->height - y || w > kReadbackBytes / 4u) return false;
    const uint32_t slot = (vram_off == 0u) ? 0u : 1u;
    if (!d->res_dirty[slot]) return true;
    const uint32_t res_id = (slot == 0u) ? kResFront : kResBack;
    VgpuCtrlHdr resp{};
    if (!d->res_attached[slot]) {
        VgpuResourceAttachBacking ab{};
        ab.hdr.type = abi::cpu_to_le32(kVgpuCmdResourceAttachBack);
        ab.resource_id = abi::cpu_to_le32(res_id);
        ab.nr_entries = abi::cpu_to_le32(1u);
        ab.entry.addr = abi::cpu_to_le64(d->dma_pa + kOffReadback);
        ab.entry.length = abi::cpu_to_le32(kReadbackBytes);
        if (!vgpu_send_cmd(d, &ab, sizeof(ab), &resp, sizeof(resp)) ||
            abi::le32_to_cpu(resp.type) != kVgpuRespOkNoData) return false;
        d->res_attached[slot] = true;
    }
    VgpuTransferHost3d transfer{};
    transfer.hdr.type = abi::cpu_to_le32(kVgpuCmdTransferFromHost3d);
    transfer.hdr.ctx_id = abi::cpu_to_le32(kCtxId);
    transfer.resource_id = abi::cpu_to_le32(res_id);
    transfer.x = abi::cpu_to_le32(x);
    transfer.width = abi::cpu_to_le32(w);
    transfer.depth = abi::cpu_to_le32(1u);
    transfer.stride = abi::cpu_to_le32(w * 4u);
    const uint32_t rows = kReadbackBytes / (w * 4u);
    const auto* src = reinterpret_cast<const volatile uint32_t*>(d->dma_va + kOffReadback);
    volatile uint32_t* base_px = self->pixels + (vram_off >> 2);
    for (uint32_t row = 0; row < h; row += rows) {
        const uint32_t count = h - row < rows ? h - row : rows;
        transfer.y = abi::cpu_to_le32(y + row);
        transfer.height = abi::cpu_to_le32(count);
        if (!vgpu_send_cmd(d, &transfer, sizeof(transfer), &resp, sizeof(resp)) ||
            abi::le32_to_cpu(resp.type) != kVgpuRespOkNoData) return false;
        for (uint32_t i = 0; i < count; ++i) {
            auto* dst = base_px + (y + row + i) * self->width + x;
            for (uint32_t j = 0; j < w; ++j) dst[j] = src[i * w + j];
        }
    }
    if (x == 0u && y == 0u && w == self->width && h == self->height) {
        d->res_dirty[slot] = false;
    }
    return true;
}

bool vgpu_init_virgl_pipeline(VirtioGpuDev* d) {
    const uint32_t W = d->base.width, H = d->base.height;

    // 1. Create VirGL 3D context (ctx_id = 1).
    VgpuCtxCreate cc{};
    cc.hdr.type   = abi::cpu_to_le32(kVgpuCmdCtxCreate);
    cc.hdr.ctx_id = abi::cpu_to_le32(kCtxId);
    static constexpr char kName[] = "krnl-virgl";
    cc.nlen = abi::cpu_to_le32(sizeof(kName) - 1u);
    for (size_t i = 0; i < sizeof(kName); ++i) cc.debug_name[i] = kName[i];
    VgpuCtrlHdr resp{};
    if (!vgpu_send_cmd(d, &cc, sizeof(cc), &resp, sizeof(resp)) ||
        abi::le32_to_cpu(resp.type) != kVgpuRespOkNoData) {
        return false;
    }

    // 2. Create front/back color render targets, Z24S8 depth/stencil buffer, and VBO.
    const uint32_t rt_bind = kVirglBindRenderTarget | kVirglBindDisplayTarget |
                             kVirglBindScanout | kVirglBindSamplerView;
    if (!vgpu_create_res_3d(d, kResFront, kPipeTexture2d, kVirglFmtB8G8R8X8Unorm, rt_bind, W, H, kVgpuResFlagY0Top) ||
        !vgpu_create_res_3d(d, kResBack,  kPipeTexture2d, kVirglFmtB8G8R8X8Unorm, rt_bind, W, H, kVgpuResFlagY0Top) ||
        !vgpu_create_res_3d(d, kResDepth, kPipeTexture2d, kVirglFmtZ24S8Unorm, kVirglBindDepthStencil, W, H, kVgpuResFlagY0Top) ||
        !vgpu_create_res_3d(d, kResVbo,   kPipeBuffer,    kVirglFmtR8Unorm, kVirglBindVertexBuffer,
                            kVboMaxVerts * static_cast<uint32_t>(sizeof(VirglVertex)), 1u, 0u)) {
        return false;
    }

    // 3. Create VirGL surfaces (front, back, depth/stencil).
    auto create_surf = [&](uint32_t handle, uint32_t res_id, uint32_t fmt) {
        cb_push(d, virgl_cmd0(kVirglCcmdCreateObject, kVirglObjSurface, 5u));
        cb_push(d, handle);
        cb_push(d, res_id);
        cb_push(d, fmt);
        cb_push(d, 0u); // level
        cb_push(d, 0u); // first_layer | (last_layer << 16)
    };
    create_surf(kSurfFront, kResFront, kVirglFmtB8G8R8X8Unorm);
    create_surf(kSurfBack,  kResBack,  kVirglFmtB8G8R8X8Unorm);
    create_surf(kSurfDepth, kResDepth, kVirglFmtZ24S8Unorm);

    // 4. Blend states: opaque, no-color-write, alpha, additive, mul, mul2x.
    auto create_blend = [&](uint32_t handle, uint32_t s2_0) {
        cb_push(d, virgl_cmd0(kVirglCcmdCreateObject, kVirglObjBlend, 11u));
        cb_push(d, handle);
        cb_push(d, 0u); // S0
        cb_push(d, 0u); // S1
        cb_push(d, s2_0);
        for (uint32_t i = 1; i < 8u; ++i) cb_push(d, 0u);
    };
    create_blend(kObjBlend,        0xFu << 27);
    create_blend(kObjBlendNoColor, 0u); // colormask=0 (glColorMask(FALSE,...))
    create_blend(kObjBlendAlpha,   1u | (3u << 4) | (0x13u << 9) | (1u << 17) | (0x13u << 22) | (0xFu << 27));
    create_blend(kObjBlendAdd,     1u | (1u << 4) | (1u << 9)    | (1u << 17) | (1u << 22)    | (0xFu << 27));
    // Multiplicative blend: SRC=PIPE_BLENDFACTOR_DST_COLOR(5), DST=PIPE_BLENDFACTOR_ZERO(0x11)
    create_blend(kObjBlendMul,     1u | (5u << 4) | (0x11u << 9) | (1u << 17) | (0x11u << 22) | (0xFu << 27));
    // 2x overbright multiply: SRC=DST_COLOR(5), DST=SRC_COLOR(2) -> 2 * src * dst
    create_blend(kObjBlendMul2x,   1u | (5u << 4) | (2u << 9)    | (1u << 17) | (0x11u << 22) | (0xFu << 27));
    cb_push(d, virgl_cmd0(kVirglCcmdBindObject, kVirglObjBlend, 1u));
    cb_push(d, kObjBlend);
    d->bound_blend = kObjBlend;

    // 5. Rasterizer states: normal and scissor-enabled (bit 14 = VIRGL_OBJ_RS_S0_SCISSOR).
    auto create_rs = [&](uint32_t handle, bool scissor) {
        cb_push(d, virgl_cmd0(kVirglCcmdCreateObject, kVirglObjRasterizer, 9u));
        cb_push(d, handle);
        cb_push(d, (1u << 1) | (1u << 2) | (scissor ? (1u << 14) : 0u) | (1u << 29) | (1u << 30));
        cb_push(d, f32_bits(1.0f)); // point_size
        cb_push(d, 0u);             // sprite_coord_enable
        cb_push(d, 0u);             // S3
        cb_push(d, f32_bits(1.0f)); // line_width
        cb_push(d, 0u);             // offset_units
        cb_push(d, 0u);             // offset_scale
        cb_push(d, 0u);             // offset_clamp
    };
    create_rs(kObjRs, false);
    create_rs(kObjRsScissor, true);
    cb_push(d, virgl_cmd0(kVirglCcmdBindObject, kVirglObjRasterizer, 1u));
    cb_push(d, kObjRs);
    d->bound_rs = kObjRs;

    // 6. Default NoZ/NoAlpha/NoStencil DSA state (dynamic DSA handles depth/alpha/stencil).
    cb_push(d, virgl_cmd0(kVirglCcmdCreateObject, kVirglObjDsa, 5u));
    cb_push(d, kObjDsaNoZ);
    cb_push(d, 0u);
    cb_push(d, 0u);
    cb_push(d, 0u);
    cb_push(d, 0u);
    emit_bind_dsa(d, kObjDsaNoZ);

    // 7. Vertex elements (4 x vec4 float: pos, color, uv, spec_fog).
    cb_push(d, virgl_cmd0(kVirglCcmdCreateObject, kVirglObjVertexElements, 17u));
    cb_push(d, kObjVe);
    for (uint32_t a = 0; a < 4u; ++a) {
        cb_push(d, a * 16u);
        cb_push(d, 0u);
        cb_push(d, 0u);
        cb_push(d, kVirglFmtR32G32B32A32Float);
    }
    cb_push(d, virgl_cmd0(kVirglCcmdBindObject, kVirglObjVertexElements, 1u));
    cb_push(d, kObjVe);

    // 8. Bind vertex buffer 0 -> res 4 (stride 48).
    cb_push(d, virgl_cmd0(kVirglCcmdSetVertexBuffers, 0u, 3u));
    cb_push(d, static_cast<uint32_t>(sizeof(VirglVertex)));
    cb_push(d, 0u);
    cb_push(d, kResVbo);

    // 9. Viewport (Y_0_TOP + clip_halfz=1 -> NDC [-1..1]x[-1..1]x[0..1] to [0..W]x[0..H]x[0..1]).
    cb_push(d, virgl_cmd0(kVirglCcmdSetViewportState, 0u, 7u));
    cb_push(d, 0u); // start_slot
    cb_push(d, f32_bits(static_cast<float>(W) * 0.5f));
    // Screen-space vertices have Y increasing downwards. Invert the viewport
    // scale so Y=0 lands at the top of the Y_0_TOP render target.
    cb_push(d, f32_bits(static_cast<float>(H) * -0.5f));
    cb_push(d, f32_bits(1.0f));
    cb_push(d, f32_bits(static_cast<float>(W) * 0.5f));
    cb_push(d, f32_bits(static_cast<float>(H) * 0.5f));
    cb_push(d, f32_bits(0.0f));

    // 10. 8 Sampler states: (clampU | clampV<<1 | linear<<2), bound to FS slots 0 & 1.
    for (uint32_t idx = 0u; idx < 8u; ++idx) {
        const uint32_t ws  = (idx & 1u) ? 2u : 0u; // CLAMP_TO_EDGE=2, REPEAT=0
        const uint32_t wt  = (idx & 2u) ? 2u : 0u;
        const uint32_t flt = (idx & 4u) ? 1u : 0u; // LINEAR=1, NEAREST=0
        const uint32_t s0  = (ws << 0) | (wt << 3) | (0u << 6) |
                             (flt << 9) | (2u << 11) | (flt << 13); // mip=NONE(2)
        cb_push(d, virgl_cmd0(kVirglCcmdCreateObject, kVirglObjSamplerState, 9u));
        cb_push(d, kObjSampBase + idx);
        cb_push(d, s0);
        cb_push(d, 0u); // lod_bias
        cb_push(d, 0u); // min_lod
        cb_push(d, 0u); // max_lod
        for (uint32_t i = 0; i < 4u; ++i) cb_push(d, 0u); // border_color
    }
    emit_bind_samps(d, kObjSampBase, kObjSampBase);

    if (!vgpu_submit_cb(d)) return false;

    // 11. Compile & bind TGSI shaders (shared IR + fixed-function texenv/dual-tex variants).
    auto compile_and_emit = [&](uint32_t handle, gpu::core::ir::ShaderStage stage,
                                const gpu::core::FixedFuncKey& key) -> bool {
        gpu::core::ir::IrModule mod{};
        if (stage == gpu::core::ir::ShaderStage::kVertex) gpu::core::ir::lower_fixed_func_vs(key, mod);
        else gpu::core::ir::lower_fixed_func_fs(key, mod);
        gpu::core::ir::optimize(mod);
        char tgsi_buf[512];
        if (gpu::core::ir::emit_tgsi(mod, tgsi_buf, sizeof(tgsi_buf)) == 0u) return false;
        const uint32_t ptype = (stage == gpu::core::ir::ShaderStage::kVertex)
                                   ? kPipeShaderVertex : kPipeShaderFrag;
        emit_create_shader(d, handle, ptype, tgsi_buf);
        return true;
    };

    const gpu::core::FixedFuncKey kFsGouraudKey{true, false, false, true};
    const gpu::core::FixedFuncKey kFsTexKey{true, true, true, true};
    if (!compile_and_emit(kObjFsGouraud, gpu::core::ir::ShaderStage::kFragment, kFsGouraudKey) ||
        !compile_and_emit(kObjFsTex,     gpu::core::ir::ShaderStage::kFragment, kFsTexKey)) {
        return false;
    }
    emit_create_shader(d, kObjVs, kPipeShaderVertex,
        "VERT\n"
        "DCL IN[0]\n"
        "DCL IN[1]\n"
        "DCL IN[2]\n"
        "DCL IN[3]\n"
        "DCL OUT[0], POSITION\n"
        "DCL OUT[1], COLOR\n"
        "DCL OUT[2], GENERIC[0]\n"
        "DCL OUT[3], GENERIC[1]\n"
        "MOV OUT[0], IN[0]\n"
        "MOV OUT[1], IN[1]\n"
        "MOV OUT[2], IN[2]\n"
        "MOV OUT[3], IN[3]\n"
        "END\n");
    emit_create_shader(d, kObjFsTexAdd, kPipeShaderFrag,
        "FRAG\n"
        "DCL IN[0], COLOR, COLOR\n"
        "DCL IN[1], GENERIC[0], PERSPECTIVE\n"
        "DCL OUT[0], COLOR\n"
        "DCL SAMP[0]\n"
        "DCL TEMP[0]\n"
        "TEX TEMP[0], IN[1], SAMP[0], 2D\n"
        "ADD TEMP[0].xyz, TEMP[0], IN[0]\n"
        "MUL TEMP[0].w, TEMP[0], IN[0]\n"
        "MOV OUT[0], TEMP[0]\n"
        "END\n");
    emit_create_shader(d, kObjFsTexMod2x, kPipeShaderFrag,
        "FRAG\n"
        "DCL IN[0], COLOR, COLOR\n"
        "DCL IN[1], GENERIC[0], PERSPECTIVE\n"
        "DCL OUT[0], COLOR\n"
        "DCL SAMP[0]\n"
        "DCL TEMP[0]\n"
        "IMM[0] FLT32 {2.0, 2.0, 2.0, 1.0}\n"
        "TEX TEMP[0], IN[1], SAMP[0], 2D\n"
        "MUL TEMP[0], TEMP[0], IN[0]\n"
        "MUL OUT[0], TEMP[0], IMM[0]\n"
        "END\n");
    emit_create_shader(d, kObjFsDualMod, kPipeShaderFrag,
        "FRAG\n"
        "DCL IN[0], COLOR, COLOR\n"
        "DCL IN[1], GENERIC[0], PERSPECTIVE\n"
        "DCL OUT[0], COLOR\n"
        "DCL SAMP[0]\n"
        "DCL SAMP[1]\n"
        "DCL TEMP[0..1]\n"
        "TEX TEMP[0], IN[1].xyyy, SAMP[0], 2D\n"
        "MUL TEMP[0], TEMP[0], IN[0]\n"
        "TEX TEMP[1], IN[1].zwww, SAMP[1], 2D\n"
        "MUL OUT[0], TEMP[0], TEMP[1]\n"
        "END\n");
    emit_create_shader(d, kObjFsDualMod2x, kPipeShaderFrag,
        "FRAG\n"
        "DCL IN[0], COLOR, COLOR\n"
        "DCL IN[1], GENERIC[0], PERSPECTIVE\n"
        "DCL OUT[0], COLOR\n"
        "DCL SAMP[0]\n"
        "DCL SAMP[1]\n"
        "DCL TEMP[0..1]\n"
        "IMM[0] FLT32 {2.0, 2.0, 2.0, 1.0}\n"
        "TEX TEMP[0], IN[1].xyyy, SAMP[0], 2D\n"
        "MUL TEMP[0], TEMP[0], IN[0]\n"
        "TEX TEMP[1], IN[1].zwww, SAMP[1], 2D\n"
        "MUL TEMP[0], TEMP[0], TEMP[1]\n"
        "MUL OUT[0], TEMP[0], IMM[0]\n"
        "END\n");
    emit_create_shader(d, kObjFsDualAdd, kPipeShaderFrag,
        "FRAG\n"
        "DCL IN[0], COLOR, COLOR\n"
        "DCL IN[1], GENERIC[0], PERSPECTIVE\n"
        "DCL OUT[0], COLOR\n"
        "DCL SAMP[0]\n"
        "DCL SAMP[1]\n"
        "DCL TEMP[0..1]\n"
        "TEX TEMP[0], IN[1].xyyy, SAMP[0], 2D\n"
        "MUL TEMP[0], TEMP[0], IN[0]\n"
        "TEX TEMP[1], IN[1].zwww, SAMP[1], 2D\n"
        "ADD TEMP[0].xyz, TEMP[0], TEMP[1]\n"
        "MUL TEMP[0].w, TEMP[0], TEMP[1]\n"
        "MOV OUT[0], TEMP[0]\n"
        "END\n");
    emit_create_shader(d, kObjFsDualDecal, kPipeShaderFrag,
        "FRAG\n"
        "DCL IN[0], COLOR, COLOR\n"
        "DCL IN[1], GENERIC[0], PERSPECTIVE\n"
        "DCL OUT[0], COLOR\n"
        "DCL SAMP[0]\n"
        "DCL SAMP[1]\n"
        "DCL TEMP[0..1]\n"
        "TEX TEMP[0], IN[1].xyyy, SAMP[0], 2D\n"
        "MUL TEMP[0], TEMP[0], IN[0]\n"
        "TEX TEMP[1], IN[1].zwww, SAMP[1], 2D\n"
        "LRP TEMP[0].xyz, TEMP[1].wwww, TEMP[1], TEMP[0]\n"
        "MOV OUT[0], TEMP[0]\n"
        "END\n");
    emit_create_shader(d, kObjFsTexFog, kPipeShaderFrag,
        "FRAG\n"
        "DCL IN[0], COLOR, COLOR\n"
        "DCL IN[1], GENERIC[0], PERSPECTIVE\n"
        "DCL IN[2], GENERIC[1], PERSPECTIVE\n"
        "DCL OUT[0], COLOR\n"
        "DCL SAMP[0]\n"
        "DCL CONST[0][0]\n"
        "DCL TEMP[0]\n"
        "TEX TEMP[0], IN[1], SAMP[0], 2D\n"
        "MUL TEMP[0], TEMP[0], IN[0]\n"
        "LRP TEMP[0].xyz, IN[2].wwww, TEMP[0], CONST[0][0]\n"
        "MOV OUT[0], TEMP[0]\n"
        "END\n");
    emit_create_shader(d, kObjFsTexAddFog, kPipeShaderFrag,
        "FRAG\n"
        "DCL IN[0], COLOR, COLOR\n"
        "DCL IN[1], GENERIC[0], PERSPECTIVE\n"
        "DCL IN[2], GENERIC[1], PERSPECTIVE\n"
        "DCL OUT[0], COLOR\n"
        "DCL SAMP[0]\n"
        "DCL CONST[0][0]\n"
        "DCL TEMP[0]\n"
        "TEX TEMP[0], IN[1], SAMP[0], 2D\n"
        "ADD TEMP[0].xyz, TEMP[0], IN[0]\n"
        "MUL TEMP[0].w, TEMP[0], IN[0]\n"
        "LRP TEMP[0].xyz, IN[2].wwww, TEMP[0], CONST[0][0]\n"
        "MOV OUT[0], TEMP[0]\n"
        "END\n");
    emit_create_shader(d, kObjFsTexMod2xFog, kPipeShaderFrag,
        "FRAG\n"
        "DCL IN[0], COLOR, COLOR\n"
        "DCL IN[1], GENERIC[0], PERSPECTIVE\n"
        "DCL IN[2], GENERIC[1], PERSPECTIVE\n"
        "DCL OUT[0], COLOR\n"
        "DCL SAMP[0]\n"
        "DCL CONST[0][0]\n"
        "DCL TEMP[0]\n"
        "IMM[0] FLT32 {2.0, 2.0, 2.0, 1.0}\n"
        "TEX TEMP[0], IN[1], SAMP[0], 2D\n"
        "MUL TEMP[0], TEMP[0], IN[0]\n"
        "MUL TEMP[0], TEMP[0], IMM[0]\n"
        "LRP TEMP[0].xyz, IN[2].wwww, TEMP[0], CONST[0][0]\n"
        "MOV OUT[0], TEMP[0]\n"
        "END\n");
    emit_create_shader(d, kObjFsDualModFog, kPipeShaderFrag,
        "FRAG\n"
        "DCL IN[0], COLOR, COLOR\n"
        "DCL IN[1], GENERIC[0], PERSPECTIVE\n"
        "DCL IN[2], GENERIC[1], PERSPECTIVE\n"
        "DCL OUT[0], COLOR\n"
        "DCL SAMP[0]\n"
        "DCL SAMP[1]\n"
        "DCL CONST[0][0]\n"
        "DCL TEMP[0..1]\n"
        "TEX TEMP[0], IN[1].xyyy, SAMP[0], 2D\n"
        "MUL TEMP[0], TEMP[0], IN[0]\n"
        "TEX TEMP[1], IN[1].zwww, SAMP[1], 2D\n"
        "MUL TEMP[0], TEMP[0], TEMP[1]\n"
        "LRP TEMP[0].xyz, IN[2].wwww, TEMP[0], CONST[0][0]\n"
        "MOV OUT[0], TEMP[0]\n"
        "END\n");
    emit_create_shader(d, kObjFsDualMod2xFog, kPipeShaderFrag,
        "FRAG\n"
        "DCL IN[0], COLOR, COLOR\n"
        "DCL IN[1], GENERIC[0], PERSPECTIVE\n"
        "DCL IN[2], GENERIC[1], PERSPECTIVE\n"
        "DCL OUT[0], COLOR\n"
        "DCL SAMP[0]\n"
        "DCL SAMP[1]\n"
        "DCL CONST[0][0]\n"
        "DCL TEMP[0..1]\n"
        "IMM[0] FLT32 {2.0, 2.0, 2.0, 1.0}\n"
        "TEX TEMP[0], IN[1].xyyy, SAMP[0], 2D\n"
        "MUL TEMP[0], TEMP[0], IN[0]\n"
        "TEX TEMP[1], IN[1].zwww, SAMP[1], 2D\n"
        "MUL TEMP[0], TEMP[0], TEMP[1]\n"
        "MUL TEMP[0], TEMP[0], IMM[0]\n"
        "LRP TEMP[0].xyz, IN[2].wwww, TEMP[0], CONST[0][0]\n"
        "MOV OUT[0], TEMP[0]\n"
        "END\n");
    emit_create_shader(d, kObjFsDualAddFog, kPipeShaderFrag,
        "FRAG\n"
        "DCL IN[0], COLOR, COLOR\n"
        "DCL IN[1], GENERIC[0], PERSPECTIVE\n"
        "DCL IN[2], GENERIC[1], PERSPECTIVE\n"
        "DCL OUT[0], COLOR\n"
        "DCL SAMP[0]\n"
        "DCL SAMP[1]\n"
        "DCL CONST[0][0]\n"
        "DCL TEMP[0..1]\n"
        "TEX TEMP[0], IN[1].xyyy, SAMP[0], 2D\n"
        "MUL TEMP[0], TEMP[0], IN[0]\n"
        "TEX TEMP[1], IN[1].zwww, SAMP[1], 2D\n"
        "ADD TEMP[0].xyz, TEMP[0], TEMP[1]\n"
        "MUL TEMP[0].w, TEMP[0], TEMP[1]\n"
        "LRP TEMP[0].xyz, IN[2].wwww, TEMP[0], CONST[0][0]\n"
        "MOV OUT[0], TEMP[0]\n"
        "END\n");
    emit_create_shader(d, kObjFsDualDecalFog, kPipeShaderFrag,
        "FRAG\n"
        "DCL IN[0], COLOR, COLOR\n"
        "DCL IN[1], GENERIC[0], PERSPECTIVE\n"
        "DCL IN[2], GENERIC[1], PERSPECTIVE\n"
        "DCL OUT[0], COLOR\n"
        "DCL SAMP[0]\n"
        "DCL SAMP[1]\n"
        "DCL CONST[0][0]\n"
        "DCL TEMP[0..1]\n"
        "TEX TEMP[0], IN[1].xyyy, SAMP[0], 2D\n"
        "MUL TEMP[0], TEMP[0], IN[0]\n"
        "TEX TEMP[1], IN[1].zwww, SAMP[1], 2D\n"
        "LRP TEMP[0].xyz, TEMP[1].wwww, TEMP[1], TEMP[0]\n"
        "LRP TEMP[0].xyz, IN[2].wwww, TEMP[0], CONST[0][0]\n"
        "MOV OUT[0], TEMP[0]\n"
        "END\n");
    cb_push(d, virgl_cmd0(kVirglCcmdBindShader, 0u, 2u));
    cb_push(d, kObjVs);
    cb_push(d, kPipeShaderVertex);
    emit_bind_fs(d, kObjFsGouraud);
    emit_set_fb(d, kSurfFront, false);

    if (!vgpu_submit_cb(d)) return false;

    // 12. Bind initial front scanout.
    return vgpu_hw_set_scanout(&d->base, 0u, false);
}

bool vgpu_send_cursor_cmd(VirtioGpuDev* d, const VgpuUpdateCursor& cmd) {
    if (d->cur_qsz == 0 || d->cur_dma_va == 0) return false;
    constexpr uint32_t kCurOffDesc  = 0x0000u;
    constexpr uint32_t kCurOffAvail = 0x0200u;
    constexpr uint32_t kCurOffUsed  = 0x0300u;
    constexpr uint32_t kCurOffCmd   = 0x0400u;
    auto* dst = reinterpret_cast<uint8_t*>(d->cur_dma_va + kCurOffCmd);
    const auto* src = reinterpret_cast<const uint8_t*>(&cmd);
    for (size_t i = 0; i < sizeof(cmd); ++i) dst[i] = src[i];

    auto* desc = reinterpret_cast<volatile VirtqDesc*>(d->cur_dma_va + kCurOffDesc);
    desc[0].addr  = abi::cpu_to_le64(d->cur_dma_pa + kCurOffCmd);
    desc[0].len   = abi::cpu_to_le32(static_cast<uint32_t>(sizeof(cmd)));
    desc[0].flags = 0;
    desc[0].next  = 0;

    auto* avail_idx_ptr = reinterpret_cast<volatile uint16_t*>(d->cur_dma_va + kCurOffAvail + 2u);
    auto* avail_ring    = reinterpret_cast<volatile uint16_t*>(d->cur_dma_va + kCurOffAvail + 4u);

    avail_ring[d->cur_avail_idx % d->cur_qsz] = 0;
    ++d->cur_avail_idx;
    mb();
    *avail_idx_ptr = abi::cpu_to_le16(d->cur_avail_idx);
    mb();
    w16(d->cur_notify, 1u);

    return vgpu_wait_used(d, d->cur_dma_va + kCurOffUsed, d->cur_avail_idx);
}

bool vgpu_hw_cursor_set(FbDev* self, const uint32_t* argb64x64, uint32_t hot_x, uint32_t hot_y) {
    auto* d = reinterpret_cast<VirtioGpuDev*>(self);
    if (!argb64x64 || d->cur_qsz == 0 || d->cur_dma_va == 0) return false;
    constexpr uint32_t kCurOffPix = 0x1000u; // 64*64*4 = 16384 bytes
    auto* pix = reinterpret_cast<uint32_t*>(d->cur_dma_va + kCurOffPix);
    for (uint32_t i = 0; i < 64u * 64u; ++i) pix[i] = abi::cpu_to_le32(argb64x64[i]);
    mb();

    if (!d->cur_res_created) {
        VgpuResourceCreate2d c2d{};
        c2d.hdr.type    = abi::cpu_to_le32(kVgpuCmdResourceCreate2d);
        c2d.resource_id = abi::cpu_to_le32(kResCursor);
        c2d.format      = abi::cpu_to_le32(kVgpuFmtB8G8R8A8Unorm2d);
        c2d.width       = abi::cpu_to_le32(64u);
        c2d.height      = abi::cpu_to_le32(64u);
        VgpuCtrlHdr resp{};
        if (!vgpu_send_cmd(d, &c2d, sizeof(c2d), &resp, sizeof(resp))) return false;

        VgpuResourceAttachBacking ab{};
        ab.hdr.type     = abi::cpu_to_le32(kVgpuCmdResourceAttachBack);
        ab.resource_id  = abi::cpu_to_le32(kResCursor);
        ab.nr_entries   = abi::cpu_to_le32(1u);
        ab.entry.addr   = abi::cpu_to_le64(d->cur_dma_pa + kCurOffPix);
        ab.entry.length = abi::cpu_to_le32(64u * 64u * 4u);
        if (!vgpu_send_cmd(d, &ab, sizeof(ab), &resp, sizeof(resp))) return false;
        d->cur_res_created = true;
    }

    VgpuTransferToHost2d xfer{};
    xfer.hdr.type    = abi::cpu_to_le32(kVgpuCmdTransferToHost2d);
    xfer.r.width     = abi::cpu_to_le32(64u);
    xfer.r.height    = abi::cpu_to_le32(64u);
    xfer.resource_id = abi::cpu_to_le32(kResCursor);
    VgpuCtrlHdr resp{};
    if (!vgpu_send_cmd(d, &xfer, sizeof(xfer), &resp, sizeof(resp))) return false;

    d->cur_hot_x = hot_x < 64u ? hot_x : 0u;
    d->cur_hot_y = hot_y < 64u ? hot_y : 0u;

    VgpuUpdateCursor uc{};
    uc.hdr.type       = abi::cpu_to_le32(kVgpuCmdUpdateCursor);
    uc.pos.scanout_id = 0;
    uc.resource_id    = abi::cpu_to_le32(kResCursor);
    uc.hot_x          = abi::cpu_to_le32(d->cur_hot_x);
    uc.hot_y          = abi::cpu_to_le32(d->cur_hot_y);
    return vgpu_send_cursor_cmd(d, uc);
}

bool vgpu_hw_cursor_move(FbDev* self, int32_t x, int32_t y, bool visible) {
    auto* d = reinterpret_cast<VirtioGpuDev*>(self);
    if (!d->cur_res_created) return false;
    const uint32_t cx = (x < 0) ? 0u : static_cast<uint32_t>(x);
    const uint32_t cy = (y < 0) ? 0u : static_cast<uint32_t>(y);
    VgpuUpdateCursor uc{};
    uc.hdr.type       = abi::cpu_to_le32(visible ? kVgpuCmdMoveCursor : kVgpuCmdUpdateCursor);
    uc.pos.scanout_id = 0;
    uc.pos.x          = abi::cpu_to_le32(cx);
    uc.pos.y          = abi::cpu_to_le32(cy);
    uc.resource_id    = abi::cpu_to_le32(visible ? kResCursor : 0u);
    uc.hot_x          = abi::cpu_to_le32(d->cur_hot_x);
    uc.hot_y          = abi::cpu_to_le32(d->cur_hot_y);
    return vgpu_send_cursor_cmd(d, uc);
}

} // namespace fb::virgl_drv
