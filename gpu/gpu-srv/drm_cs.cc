// gpu-srv: drm_cs
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "pnv_profile.h"
#include "srv_internal.h"
namespace fb::i915 {
void pineview_sync_copy(FbDev*);
bool pineview_padded_flip(FbDev*, uint64_t, bool);
bool pineview_finish_latch();
}

namespace gpusrv_int {


// Makes the display read a surface; false if it cannot
bool show(fb::FbDev* dev, const SurfaceView& s, bool vsync) {
    if (vsync && (pnvtime::options & 64) && !s.color.tiling && s.is_vram && s.bpp == 32 &&
        s.stride == 1088 && s.width >= 1024 && s.height == 600 && s.size >= 4352u * 600u &&
        fb::i915::pineview_padded_flip(dev, s.vram_off, false)) {
        g_scanout = static_cast<uint32_t>(s.vram_off);
        g_scanout_pitch = 4352;
        return true;
    }
    if (!s.color.tiling) return flippable(dev, s) && set_scanout(dev, s.vram_off, vsync);
    if (!s.color.shows || s.width != dev->width || s.height < dev->height || !dev->color_show(dev, s.color, vsync)) return false;
    g_scanout = static_cast<uint32_t>(s.vram_off), g_scanout_pitch = s.color.pitch;
    return true;
}

// Flips to a surface if it may, or copies w x h pixels from (sx, sy) to (x, y) on the screen
int32_t present(fb::FbDev* dev, DrmClientCtx& cctx, uint32_t handle, const SurfaceView& src, bool may_flip, bool vsync, uint32_t x,
                uint32_t y, uint32_t sx, uint32_t sy, uint32_t w, uint32_t h) {
    if (pnvtime::s.armed) {
        pnvtime::present(usr::clock_us(*g_ring));
    }
    pnvtime::Scope timing(pnvtime::Present);
    // A partial present can use retained GPU tiles even on a display
    // with page flips. A flip needs the complete image in its own BO.
    if (src.raster_present) {
        if (may_flip && flippable(dev, src)) {
            if (dev->pipe_raster_flush && !dev->pipe_raster_flush(dev, false)) return abi::kErrInval;
            if (dev->pipe_resolve_host &&
                !dev->pipe_resolve_host(dev, reinterpret_cast<uintptr_t>(src.pixels), src.size)) return abi::kErrInval;
        }
    }
    if (may_flip && show(dev, src, vsync)) return ++g_flips, note_shown(cctx, handle), 0;
    if (src.pixels == dev->pixels) return 0;
    ++g_copies;
    // Try the retained image before bo_view resolves it for CPU access.
    if (src.raster_present &&
        x == sx && y == sy && w && h && x < src.width && w <= src.width - x && y < src.height && h <= src.height - y &&
        x < dev->width && w <= dev->width - x && y < dev->height && h <= dev->height - y) {
        const auto r = dev->pipe_raster_present(dev, reinterpret_cast<uintptr_t>(src.pixels), src.stride * 4u, {x, y, w, h});
        if (r == fb::FbDev::RasterResult::kSubmitted) return ++g_raster_copies, 0;
        if (r == fb::FbDev::RasterResult::kFailed) return abi::kErrInval;
    }
    gpusrv::BoView dv, sv;
    if (!gpusrv::bo_view(dev, abi::kDrmHandleScanout, cctx.file, dv) || !gpusrv::bo_view(dev, handle, cctx.file, sv)) return 0;
    // The client flipped before: the screen goes back to the framebuffer, around a part with the image shown so far
    const bool back = g_scanout && cctx.shown == g_active_crtc_handle;
    const uint32_t cw = w < src.width ? w : src.width, ch = h < src.height ? h : src.height;
    if (back && (x || y || cw < dev->width || ch < dev->height)) {
        gpusrv::BoView shown;
        if (!gpusrv::bo_view(dev, cctx.shown, cctx.file, shown)) return abi::kErrInval;
        if (const int32_t r = gpusrv::blit_2d(dev, dv, shown, 0, 0, 0, 0, dev->width, dev->height)) return r;
    }
    if (vsync && !back && (pnvtime::options & 16)) fb::i915::pineview_sync_copy(dev);
    const int32_t r = gpusrv::blit_2d(dev, dv, sv, x, y, sx, sy, w, h);
    if (!r && back && set_scanout(dev, 0u, vsync)) note_shown(cctx, abi::kDrmHandleScanout);
    return r;
}

// Wait only for this image. A newer command stream may already be on
// the same ring. Clear the slot before any fallback resolves a BO.
void retire_flip(fb::FbDev* dev) {
    if (!g_flip.client) return;
    DrmClientCtx& c = *g_flip.client;
    g_flip.client = nullptr;
    if (file_lost(dev, c)) {
        if (!g_flip.fence && dev->hw_set_scanout && dev->hw_set_scanout(dev, 0u, false)) {
            g_scanout = 0;
            g_scanout_pitch = 0;
        }
        c.flip_error = abi::kErrReset;
        return;
    }
    const WorkScope scope(dev, c.losses);
    const uint32_t off = static_cast<uint32_t>(g_flip.src.vram_off);
    if (g_flip.padded) {
        if (!fb::i915::pineview_finish_latch()) {
            if (set_scanout(dev, 0, true)) note_shown(c, abi::kDrmHandleScanout);
            c.flip_error = abi::kErrIo;
            return;
        }
        g_scanout = off;
        g_scanout_pitch = 4352;
        ++g_flips;
        note_shown(c, g_flip.handle);
        return;
    }
    // A zero token denotes a display latch already armed at submission.
    const bool shown = g_flip.fence ? dev->hw_flip_fenced(dev, off, g_flip.fence)
                                    : dev->hw_set_scanout(dev, off, false);
    if (shown) {
        g_scanout = off, g_scanout_pitch = 0;
        ++g_flips;
        note_shown(c, g_flip.handle);
    } else {
        c.flip_error = dev->hw_lost ? abi::kErrReset :
            present(dev, c, g_flip.handle, g_flip.src, true, false, 0, 0, 0, 0, dev->width, dev->height);
    }
}

// Only the software slot can be replaced. Never rewrite a shadow address
// while the display may be latching it. A drain also waits for the last
// queued image so reads, explicit vsync and client teardown see it.
void advance_flip(fb::FbDev* dev, bool drain) {
    retire_flip(dev);
    if (!g_mailbox.client) return;
    BufferedFlip next = g_mailbox;
    g_mailbox = {};
    DrmClientCtx& client = *next.client;
    if (client.flip_error) return;
    if (dev->hw_queue_scanout(dev, static_cast<uint32_t>(next.src.vram_off))) {
        g_flip = next;
        if (drain) retire_flip(dev);
    } else {
        client.flip_error = present(dev, client, next.handle, next.src, true, false, 0, 0, 0, 0, dev->width, dev->height);
    }
}

void finish_flip(fb::FbDev* dev) { advance_flip(dev, true); }

// Count only published graphics work, never a CPU-side queued request.
// A second end-of-frame fence before the first completes is stronger
// evidence than just a draw from the following frame.
void check_overlap(fb::FbDev* dev, bool end) {
    if (!g_flip.client || dev->hw_lost || (g_flip.overlapped && !end) ||
        gpusrv::g_pipe_hw_draws == g_flip.draws) return;
    if (g_flip.fence) {
        const uint64_t next = dev->hw_fence(dev);
        if (!next || next == g_flip.fence) return;
    } else if (!end) {
        // Tile draws may only be staged until the next present flushes them.
        return;
    }
    if (!flip_pending(dev)) return;
    if (!g_flip.overlapped) ++g_overlap, g_flip.overlapped = true;
    if (end) ++g_two_frames;
}

void surf_clear_z16(fb::FbDev* dev, const SurfaceView& zbuf, uint16_t z16) {
    if (!zbuf.pixels || zbuf.bpp != 16u || zbuf.width == 0 || zbuf.height == 0) return;
    if (g_hw3d_enabled && zbuf.is_vram && dev && dev->hw_clear_z16 &&
        dev->hw_clear_z16(dev, zbuf.vram_off, zbuf.stride, zbuf.width, zbuf.height, z16)) {
        return;
    }
    gpu::core::util::sw_clear_depth16(
        {reinterpret_cast<volatile uint16_t*>(zbuf.pixels), zbuf.width, zbuf.height, zbuf.stride}, z16);
}

void surf_draw_gouraud_tri(fb::FbDev* dev, const SurfaceView& s, const SurfaceView* zbuf, bool z_write,
                           int32_t x0, int32_t y0, int32_t z0, uint32_t rgb0,
                           int32_t x1, int32_t y1, int32_t z1, uint32_t rgb1,
                           int32_t x2, int32_t y2, int32_t z2, uint32_t rgb2,
                           const gpu::core::util::SwRasterState& rs) {
    if (!valid_surface_bounds(dev, s) || s.bpp != 32u) return;
    const bool has_z = (zbuf != nullptr && valid_zbuf_for_dst(dev, s, *zbuf));
    if (g_hw3d_enabled && s.is_vram && (!has_z || zbuf->is_vram) && dev->hw_draw_gouraud_tri &&
        dev->hw_draw_gouraud_tri(dev, s.vram_off, s.stride,
                                 has_z ? zbuf->vram_off : 0xFFFFFFFFu, z_write,
                                 x0, y0, z0, rgb0, x1, y1, z1, rgb1, x2, y2, z2, rgb2)) {
        return;
    }
    if (s.is_vram && dev) gpusrv::gpu_wait_idle(dev);
    const bool use_sw_z = has_z && zbuf->bpp == 16u;
    const gpu::core::util::SwDepthSurface sw_z = use_sw_z
        ? gpu::core::util::SwDepthSurface{reinterpret_cast<volatile uint16_t*>(zbuf->pixels), zbuf->width, zbuf->height, zbuf->stride}
        : gpu::core::util::SwDepthSurface{};
    gpu::core::util::sw_draw_gouraud_tri(
        {s.pixels, s.width, s.height, s.stride}, use_sw_z ? &sw_z : nullptr, z_write,
        x0, y0, z0, rgb0, x1, y1, z1, rgb1, x2, y2, z2, rgb2, rs);
}

void surf_draw_tex_tri(fb::FbDev* dev, const SurfaceView& dst, const SurfaceView& tex, const SurfaceView* zbuf, bool z_write,
                       int32_t x0, int32_t y0, int32_t z0, uint32_t rgb0, int32_t u0, int32_t v0, int32_t q0,
                       int32_t x1, int32_t y1, int32_t z1, uint32_t rgb1, int32_t u1, int32_t v1, int32_t q1,
                       int32_t x2, int32_t y2, int32_t z2, uint32_t rgb2, int32_t u2, int32_t v2, int32_t q2,
                       const gpu::core::util::SwRasterState& rs) {
    if (!valid_surface_bounds(dev, dst) || dst.bpp != 32u || !valid_surface_bounds(dev, tex)) return;
    const bool has_z = (zbuf != nullptr && valid_zbuf_for_dst(dev, dst, *zbuf));
    if (g_hw3d_enabled && dst.is_vram && tex.is_vram && (!has_z || zbuf->is_vram) && dev && dev->hw_draw_tex_tri) {
        if (dev->hw_draw_tex_tri(dev, dst.vram_off, dst.stride,
                                 has_z ? zbuf->vram_off : 0xFFFFFFFFu, z_write,
                                 tex.vram_off, tex.width, tex.height,
                                 x0, y0, z0, rgb0, u0, v0, q0,
                                 x1, y1, z1, rgb1, u1, v1, q1,
                                 x2, y2, z2, rgb2, u2, v2, q2)) {
            return;
        }
    }
    if (tex.bpp != 32u) return;
    if (dst.is_vram && dev) gpusrv::gpu_wait_idle(dev);
    const bool use_sw_z = has_z && zbuf->bpp == 16u;
    const gpu::core::util::SwDepthSurface sw_z = use_sw_z
        ? gpu::core::util::SwDepthSurface{reinterpret_cast<volatile uint16_t*>(zbuf->pixels), zbuf->width, zbuf->height, zbuf->stride}
        : gpu::core::util::SwDepthSurface{};
    gpu::core::util::sw_draw_tex_tri(
        {dst.pixels, dst.width, dst.height, dst.stride},
        {tex.pixels, tex.width, tex.height, tex.stride},
        use_sw_z ? &sw_z : nullptr, z_write,
        x0, y0, z0, rgb0, u0, v0, q0, x1, y1, z1, rgb1, u1, v1, q1, x2, y2, z2, rgb2, u2, v2, q2, rs);
}

gpu::core::util::SwRasterState make_sw_rs(const DrmClientCtx& cctx) {
    return gpu::core::util::SwRasterState{
        (cctx.state_flags & abi::k3dStateBlend) != 0u,
        (cctx.state_flags & abi::k3dStateBlendAdd) != 0u,
        (cctx.state_flags & abi::k3dStateScissor) != 0u,
        cctx.sc_x, cctx.sc_y, cctx.sc_w, cctx.sc_h,
        (cctx.state_flags & abi::k3dStateDepthLeq) != 0u,
        (cctx.state_flags & abi::k3dStateAlphaTest) != 0u,
        (cctx.state_flags & abi::k3dStateBlendMul) != 0u,
        (cctx.state_flags & abi::k3dStateTexMod2x) != 0u,
        (cctx.state_flags & abi::k3dStateTexFilterLin) != 0u,
        (cctx.state_flags & abi::k3dStateNoColorWrite) != 0u,
        (cctx.state_flags & abi::k3dStateDepthGeq) != 0u};
}

gpu::core::util::SwRasterState make_sw_rs_tex1(const gpu::core::util::SwRasterState& base, uint32_t tex1_fl) {
    gpu::core::util::SwRasterState rs1 = base;
    rs1.depth_leq = true;
    rs1.blend_en = true;
    rs1.blend_add = (tex1_fl & abi::kDualTex1Add) != 0u;
    rs1.blend_mul = ((tex1_fl & (abi::kDualTex1Add | abi::kDualTex1Decal)) == 0u);
    rs1.tex_mod2x = (tex1_fl & abi::kDualTex1Mod2x) != 0u;
    rs1.tex_filter_lin = (tex1_fl & abi::kDualTex1FilterLin) != 0u;
    rs1.alpha_test = false;
    return rs1;
}

int32_t warp_z_to_z16(float z) {
    if (!(z > 0.0f)) return 0;
    if (z >= 1.0f) return 65535;
    return static_cast<int32_t>(z * 65535.0f + 0.5f);
}

int32_t warp_rhw_to_q16(float rhw) {
    const float scaled = rhw * 65536.0f;
    if (!(scaled >= 1.0f)) return 1;
    if (scaled > 1073741824.0f) return 1073741824;
    return static_cast<int32_t>(scaled + 0.5f);
}

int32_t warp_uv_to_16(float uv) {
    const float scaled = uv * 65536.0f;
    if (!(scaled == scaled)) return 0;
    if (scaled < -1073741824.0f) return -1073741824;
    if (scaled > 1073741824.0f) return 1073741824;
    return static_cast<int32_t>(scaled);
}

void push_hw_3d_state_screen(fb::FbDev* dev, const DrmClientCtx& cctx) {
    if (!dev || !dev->hw_set_3d_state) return;
    uint32_t cx = 0u, cy = 0u, cw = 0u, ch = 0u;
    const bool sc_en = (cctx.state_flags & abi::k3dStateScissor) != 0u;
    clamp_scissor_to_bounds(sc_en, cctx.sc_x, cctx.sc_y, cctx.sc_w, cctx.sc_h,
                            dev->width, dev->height, cx, cy, cw, ch);
    dev->hw_set_3d_state(dev, cctx.state_flags, cx, cy, cw, ch);
}

bool apply_3d_scissor_for_dst(fb::FbDev* dev, const DrmClientCtx& cctx, const SurfaceView& dst,
                              gpu::core::util::SwRasterState& rs_out) {
    uint32_t max_w = dst.width, max_h = dst.height;
    if (dst.vram_off == 0u && dev) {
        if (max_w > dev->width) max_w = dev->width;
        if (max_h > dev->height) max_h = dev->height;
    }
    uint32_t cx = 0u, cy = 0u, cw = 0u, ch = 0u;
    const bool sc_en = (cctx.state_flags & abi::k3dStateScissor) != 0u;
    if (!clamp_scissor_to_bounds(sc_en, cctx.sc_x, cctx.sc_y, cctx.sc_w, cctx.sc_h,
                                 max_w, max_h, cx, cy, cw, ch)) {
        return false;
    }
    rs_out = make_sw_rs(cctx);
    rs_out.scissor_en = true;
    rs_out.sx = cx;
    rs_out.sy = cy;
    rs_out.sw = cw;
    rs_out.sh = ch;
    if (dev && dev->hw_set_3d_state) {
        uint32_t hw_flags = cctx.state_flags;
        if (sc_en || dst.width < dev->width || dst.height < dev->height) {
            hw_flags |= abi::k3dStateScissor;
        }
        dev->hw_set_3d_state(dev, hw_flags, cx, cy, cw, ch);
    }
    return true;
}


// Fixed-function texture levels for the driver: VRAM offsets of levels 1.. like all hook offsets.
void set_tex_meta(fb::FbDev* dev, uint32_t unit, const SurfaceView& t) {
    if (!dev->hw_set_tex_meta) return;
    uint32_t off[abi::kMaxTexLevels - 1];
    for (uint32_t k = 0; k + 1u < t.mip_levels; ++k) off[k] = t.vram_off + t.mip_rel[k];
    dev->hw_set_tex_meta(dev, unit, t.tex_fmt, t.mip_levels, off);
}

// Level geometry of a texture surface: byte offset from the BO start, size and row pitch in texels.
bool tex_level(const SurfaceView& t, uint32_t lvl, uint32_t& off, uint32_t& lw, uint32_t& lh, uint32_t& pitch) {
    lw = (t.width >> lvl) ? (t.width >> lvl) : 1u;
    lh = (t.height >> lvl) ? (t.height >> lvl) : 1u;
    if (lvl == 0u) {
        off = 0u, pitch = t.stride;
        return true;
    }
    if (lvl >= t.mip_levels) return false;
    off = t.mip_rel[lvl - 1u];
    pitch = lw;
    return true;
}

// Bytes of a linear buffer; the GPU copies larger parts of video memory, whose CPU reads cross the bus one by one
bool buf_read(fb::FbDev* dev, const gpusrv::BoView& v, uint32_t off, uint32_t n, uint8_t* out) {
    constexpr uint32_t kRow = 16384, kMaxRows = 1024; // as a surface of 32-bit texels
    if (v.in_vram && dev->hw_lost) return false;
    const uint64_t start = v.vram + off;
    const bool gpu = v.in_vram && dev->hw_read_rect && !dev->hw_lost && !((start | reinterpret_cast<uintptr_t>(out)) & 3u);
    for (uint32_t done = 0, part; done < n; done += part) {
        const uint64_t at = start + done;
        const uint32_t x = static_cast<uint32_t>(at % kRow), left = n - done;
        const uint32_t h = x || left < kRow ? 1u : left / kRow < kMaxRows ? left / kRow : kMaxRows;
        const uint32_t w = h > 1u || left >= kRow - x ? kRow - x : left & ~3u;
        auto* d = reinterpret_cast<uint32_t*>(out + done);
        if (gpu && w && dev->hw_read_rect(dev, at - x, 0, kRow, x / 4u, 0, w / 4u, h, d)) {
            part = w * h;
            for (uint32_t i = 0; i < part / 4u; ++i) d[i] = abi::le32_to_cpu(d[i]);
            continue;
        }
        // drivers leave small parts to the CPU, like the rest of a row that the buffer starts in
        if (v.in_vram) {
            gpusrv::gpu_wait_idle(dev);
            if (dev->hw_lost) return false;
        }
        part = gpu && w ? w * h : left;
        const volatile uint8_t* src = v.cpu + off + done;
        uint32_t i = 0;
        for (; i < part && ((reinterpret_cast<uintptr_t>(src + i) | reinterpret_cast<uintptr_t>(out + done + i)) & 3u); ++i) out[done + i] = src[i];
        for (; part - i >= 4u; i += 4u) *reinterpret_cast<uint32_t*>(out + done + i) = *reinterpret_cast<const volatile uint32_t*>(src + i);
        for (; i < part; ++i) out[done + i] = src[i];
    }
    return true;
}

uint32_t texel_from_argb(uint32_t px, uint8_t fmt) {
    const uint32_t a = px >> 24, r = (px >> 16) & 0xffu, g = (px >> 8) & 0xffu, b = px & 0xffu;
    switch (fmt) {
    case 1:  return (r >> 3) << 11 | (g >> 2) << 5 | (b >> 3);
    case 2:  return (a >> 4) << 12 | (r >> 4) << 8 | (g >> 4) << 4 | (b >> 4);
    case 3:  return (a >> 7) << 15 | (r >> 3) << 10 | (g >> 3) << 5 | (b >> 3);
    default: return px;
    }
}

uint32_t texel_to_argb(uint32_t t, uint8_t fmt) {
    auto x5 = [](uint32_t v) { return (v << 3) | (v >> 2); };
    auto x4 = [](uint32_t v) { return v * 17u; };
    switch (fmt) {
    case 1:  return 0xff000000u | x5(t >> 11) << 16 | ((((t >> 5) & 63u) << 2) | (((t >> 5) & 63u) >> 4)) << 8 | x5(t & 31u);
    case 2:  return x4(t >> 12) << 24 | x4((t >> 8) & 15u) << 16 | x4((t >> 4) & 15u) << 8 | x4(t & 15u);
    case 3:  return ((t & 0x8000u) ? 0xff000000u : 0u) | x5((t >> 10) & 31u) << 16 | x5((t >> 5) & 31u) << 8 | x5(t & 31u);
    default: return t;
    }
}

uint32_t tex_read(const SurfaceView& t, uint32_t off, uint32_t idx) {
    const auto* b = reinterpret_cast<const volatile uint8_t*>(t.pixels) + off;
    return t.bpp == 16u ? texel_to_argb(reinterpret_cast<const volatile uint16_t*>(b)[idx], t.tex_fmt)
                        : abi::le32_to_cpu(reinterpret_cast<const volatile uint32_t*>(b)[idx]);
}

// Pixels of a colour buffer in the driver's layout: rows of its format padded to words, or a word for each
bool color_read(fb::FbDev* dev, const gpusrv::BoView& v, const gpu::pipe::Rect& r, bool raw, uint32_t* out) {
    constexpr uint32_t kBandBytes = 1u << 20; // stays in the cache of the CPU between the two copies
    const uint32_t row = r.w * (v.bpp / 8u), pitch = (row + 3u) & ~3u, most = row < kBandBytes ? kBandBytes / row : 1u;
    if ((raw || v.bpp == 32u) && dev->color_read && dev->color_read(dev, v.color, r, reinterpret_cast<uint8_t*>(out), pitch)) {
        for (size_t i = 0; !raw && i < size_t{r.w} * r.h; ++i) out[i] = abi::le32_to_cpu(out[i]);
        return true;
    }
    for (uint32_t at = 0, n; at < r.h; at += n) {
        n = r.h - at < most ? r.h - at : most;
        gpusrv::ColorView from;
        if (!from.open(dev, v.color, {r.x, r.y + at, r.w, n}, true)) return false;
        SurfaceView t;
        t.pixels = reinterpret_cast<volatile uint32_t*>(from.at()), t.bpp = v.bpp, t.tex_fmt = v.tex_fmt;
        for (uint32_t y = 0; y < n; ++y, out += raw ? pitch / 4u : r.w) {
            if (raw || v.bpp == 32u) __builtin_memcpy(out, from.at() + size_t{y} * from.pitch(), row);
            for (uint32_t x = 0; !raw && x < r.w; ++x) out[x] = v.bpp == 32u ? abi::le32_to_cpu(out[x]) : tex_read(t, y * from.pitch(), x);
        }
    }
    return true;
}

// n bytes from off on of the rows that the screen would have, of a buffer in the driver's layout
bool color_rows(fb::FbDev* dev, const GemBo& bo, size_t off, size_t n, char* out) {
    const uint32_t y0 = static_cast<uint32_t>(off / dev->pitch), y1 = static_cast<uint32_t>((off + n - 1) / dev->pitch);
    const uint32_t w = bo.width < dev->width ? bo.width : dev->width;
    for (size_t i = 0; i < n; ++i) out[i] = 0;
    if (y0 >= bo.height) return true;
    const uint32_t h = (y1 < bo.height ? y1 + 1u : bo.height) - y0;
    gpusrv::ColorView from;
    if (!from.open(dev, bo.color, {0, y0, w, h}, true)) return false;
    for (uint32_t y = 0; y < h; ++y) {
        const size_t at = size_t{y0 + y} * dev->pitch, end = at + size_t{w} * (bo.bpp / 8u);
        const size_t a = at > off ? at : off, b = end < off + n ? end : off + n;
        if (a < b) __builtin_memcpy(out + (a - off), from.at() + size_t{y} * from.pitch() + (a - at), b - a);
    }
    return true;
}

// ARGB texel as a fixed-function texture of a GL base format stores it (kTexCopyBase*); alpha textures keep white.
uint32_t texel_to_base(uint32_t argb, uint32_t base) {
    const uint32_t a = argb & 0xff000000u, r = (argb >> 16) & 0xffu, rrr = r << 16 | r << 8 | r;
    switch (base) {
    case abi::kTexCopyBaseRgb:      return argb | 0xff000000u;
    case abi::kTexCopyBaseLum:      return 0xff000000u | rrr;
    case abi::kTexCopyBaseLumAlpha: return a | rrr;
    case abi::kTexCopyBaseAlpha:    return a | 0xffffffu;
    case abi::kTexCopyBaseInt:      return r << 24 | rrr;
    case abi::kTexCopyBaseRed:      return 0xff000000u | (argb & 0xff0000u);
    case abi::kTexCopyBaseRg:       return 0xff000000u | (argb & 0xffff00u);
    default:                        return argb;
    }
}

void tex_store(const SurfaceView& t, uint32_t off, uint32_t idx, uint32_t argb) {
    auto* b = reinterpret_cast<volatile uint8_t*>(t.pixels) + off;
    if (t.bpp == 16u) reinterpret_cast<volatile uint16_t*>(b)[idx] = static_cast<uint16_t>(texel_from_argb(argb, t.tex_fmt));
    else reinterpret_cast<volatile uint32_t*>(b)[idx] = abi::cpu_to_le32(argb);
}

// 2x2 box filter of level lvl - 1 into lvl, through the driver when it can.
bool tex_downsample(fb::FbDev* dev, const SurfaceView& t, uint32_t lvl, bool& synced) {
    uint32_t so, sw, sh, sp, d_o, dw, dh, dp;
    if (!tex_level(t, lvl - 1u, so, sw, sh, sp) || !tex_level(t, lvl, d_o, dw, dh, dp)) return false;
    if (t.is_vram && sp == sw && dev->hw_tex_downsample &&
        dev->hw_tex_downsample(dev, t.vram_off + d_o, t.vram_off + so, sw, sh, t.tex_fmt))
        return true;
    if (t.is_vram && !synced) gpusrv::gpu_wait_idle(dev), synced = true;
    for (uint32_t y = 0; y < dh; ++y)
        for (uint32_t x = 0; x < dw; ++x) {
            const uint32_t x0 = x * 2u < sw ? x * 2u : sw - 1u, x1 = x0 + 1u < sw ? x0 + 1u : x0;
            const uint32_t y0 = y * 2u < sh ? y * 2u : sh - 1u, y1 = y0 + 1u < sh ? y0 + 1u : y0;
            const uint32_t p[4] = {tex_read(t, so, y0 * sp + x0), tex_read(t, so, y0 * sp + x1),
                                   tex_read(t, so, y1 * sp + x0), tex_read(t, so, y1 * sp + x1)};
            uint32_t out = 0;
            for (uint32_t c = 0; c < 32u; c += 8u) {
                uint32_t sum = 2u;
                for (uint32_t k = 0; k < 4u; ++k) sum += (p[k] >> c) & 0xffu;
                out |= (sum / 4u) << c;
            }
            tex_store(t, d_o, y * dp + x, out);
        }
    return true;
}

// Runs the commands from off on, resume: after finishing the one the last call left with kPipeMore.
// shared: the client can write to cs meanwhile, so each command is copied before it is checked, upload data excepted.
int32_t run_drm_cs(fb::FbDev* dev, DrmClientCtx& cctx, const uint8_t* cs, size_t cs_bytes, size_t& off, bool resume, bool shared,
                   uint32_t cs_shm_id, uint64_t cs_shm_base_off) {
    pnvtime::Scope timing(pnvtime::Commands);
    if (!dev || (!resume && (!cs || cs_bytes < 4u))) return abi::kErrInval;
    if (process_refused(cctx.client_pid)) return abi::kErrReset;
    const bool lost = file_lost(dev, cctx); // only freeing, queries and the display go on
    uint32_t slice = kCsVerts;
    struct HwFlushGuard {
        fb::FbDev* d;
        ~HwFlushGuard() {
            if (d && d->hw_flush && !d->hw_lost) d->hw_flush(d);
            check_overlap(d, false);
        }
    } flush_guard{dev};
    if (lost) {
    } else if (gpusrv::pipe_is_fixed(cctx.pipe)) {
        g_last_3d_file = {}; // the registers are no client's of the old commands
    } else if (!(cctx.file == g_last_3d_file)) {
        push_hw_3d_state_screen(dev, cctx);
        if (dev->hw_set_alpha_func) {
            dev->hw_set_alpha_func(dev, cctx.alpha_func, cctx.alpha_ref);
        }
        if (dev->hw_set_fog) {
            dev->hw_set_fog(dev, cctx.fog_enabled, cctx.fog_rgb);
        }
        if (dev->hw_set_stencil) {
            dev->hw_set_stencil(dev, cctx.stencil_func, cctx.stencil_ref, cctx.stencil_mask,
                                cctx.stencil_writemask, cctx.stencil_sfail, cctx.stencil_zfail,
                                cctx.stencil_zpass);
        }
        if (dev->hw_set_z_format) {
            dev->hw_set_z_format(dev, cctx.z_is_24s8);
        }
        if (dev->hw_bind_shader) {
            dev->hw_bind_shader(dev, 0u, cctx.bound_shader[0]);
            dev->hw_bind_shader(dev, 1u, cctx.bound_shader[1]);
        }
        g_last_3d_file = cctx.file;
    }
    if (resume && lost) return abi::kErrReset;
    const bool held = cctx.cs_held;
    cctx.cs_held = false;
    if (resume && !held)
        if (const int32_t r = gpusrv::pipe_resume(dev, *cctx.pipe, cctx.file, slice)) return r;
    while (off + 4u <= cs_bytes) {
        const uint32_t hdr = abi::rd_le32(cs + off);
        const abi::GpuCmdOp op = abi::gpu_cmd_op(hdr);
        const uint16_t words = abi::gpu_cmd_words(hdr);
        if (words == 0 || off + static_cast<size_t>(words) * 4u > cs_bytes) {
            return abi::kErrInval;
        }
        if (const gpusrv::WorkKind kind = gpusrv::work_kind(op); !lost && kind != gpusrv::WorkKind::kNone && gpusrv::Pace::works(dev))
            if ((cctx.cs_held = !g_pace.next(dev, cctx.pace, kind, gpusrv::host_now_ns))) return gpusrv::kPipeMore;
        const uint8_t* cmd = cs + off;
        const uint8_t* payload = nullptr;
        uint32_t local_cmd[64];
        if (shared) {
            const uint32_t head = gpusrv::upload_head(op);
            const bool upload = head && head < words;
            const size_t n = size_t{upload ? head : words} * 4u;
            if (upload) payload = cmd + n;
            if (n <= sizeof(local_cmd)) {
                __builtin_memcpy(local_cmd, cmd, n);
                abi::wr_le32(reinterpret_cast<uint8_t*>(local_cmd), hdr);
                cmd = reinterpret_cast<const uint8_t*>(local_cmd);
            } else {
                g_cmd.clear();
                if (!g_cmd.append(cmd, n)) return abi::kErrNoMem;
                abi::wr_le32(g_cmd.data(), hdr);
                cmd = g_cmd.data();
            }
        }
        auto arg = [&](uint16_t idx) -> uint32_t { return abi::rd_le32(cmd + static_cast<size_t>(idx) * 4u); };
        // Complete the next frame while DE2 is latching its predecessor.
        // Only the copy path can consume tiles that have not been flushed.
        const bool defer_present_flush = op == abi::GpuCmdOp::kPresent && dev->pipe_raster_present && !dev->hw_queue_scanout;
        if (dev->pipe_raster_flush && !gpusrv::is_pipe_op(op) && !defer_present_flush &&
            !dev->pipe_raster_flush(dev, false)) return abi::kErrInval;
        const bool mailbox = op == abi::GpuCmdOp::kPresent && words >= 7 && mailbox_supported(dev) &&
            (arg(6) & abi::kPageFlipFlagMailbox) && (arg(6) & abi::kPageFlipFlagBuffered) &&
            !(arg(6) & abi::kPageFlipFlagVsync) && !arg(2) && !arg(3) &&
            (!arg(4) || arg(4) >= dev->width) && (!arg(5) || arg(5) >= dev->height) &&
            off + words * 4u == cs_bytes && g_flip.client == &cctx;
        if (g_flip.client && !gpusrv::is_pipe_op(op) && op != abi::GpuCmdOp::kNop) {
            if (op == abi::GpuCmdOp::kPresent) check_overlap(dev, true);
            if (!mailbox) finish_flip(dev);
        }
        if (op == abi::GpuCmdOp::kNop) {
            // No-op
        } else if (lost && gpusrv::is_pipe_op(op)) {
            if (!cctx.pipe && !(cctx.pipe = gpusrv::pipe_client_create(&cctx.losses))) return abi::kErrNoMem;
            if (const int32_t r = gpusrv::pipe_exec_lost(dev, *cctx.pipe, cmd, words)) return off += size_t{words} * 4u, r;
        } else if (lost && !gpusrv::is_2d_op(op) && op != abi::GpuCmdOp::kPresent) {
            return off += size_t{words} * 4u, abi::kErrReset;
        } else if (gpusrv::is_pipe_op(op)) {
            if (!cctx.pipe && !(cctx.pipe = gpusrv::pipe_client_create(&cctx.losses))) return abi::kErrNoMem;
            const uint64_t payload_shm_off = (shared && cs_shm_id && payload)
                ? (cs_shm_base_off + static_cast<uint64_t>(payload - cs)) : 0u;
            if (const int32_t r = gpusrv::pipe_exec(dev, *cctx.pipe, cctx.file, cmd, words, &slice, payload,
                                                    (shared && payload) ? cs_shm_id : 0u, payload_shm_off)) {
                off += size_t{words} * 4u;
                return r;
            }
        } else if (gpusrv::is_2d_op(op)) {
            if (const int32_t r = gpusrv::exec_2d(dev, cctx.file, cmd, words)) return r;
        } else if (op == abi::GpuCmdOp::kPresent && words >= 6u) {
            SurfaceView dst{}, src{};
            bool perm_denied = false;
            if (!resolve_surface(dev, abi::kDrmHandleScanout, &dst, cctx.file, &perm_denied)) {
                if (perm_denied) return abi::kErrPerm;
            } else if (resolve_surface(dev, arg(1), &src, cctx.file, &perm_denied, true, true)) {
                const bool vsync = (words >= 7u) ? ((arg(6) & abi::kPageFlipFlagVsync) != 0u) : true;
                const uint32_t w = arg(4) ? arg(4) : src.width, h = arg(5) ? arg(5) : src.height;
                // around a smaller rectangle the screen stays as it is
                const bool whole = !arg(2) && !arg(3) && w >= dst.width && h >= dst.height;
                const bool buffered = !lost && whole && !vsync && (dev->hw_flip_fenced || dev->hw_queue_scanout) &&
                    (arg(6) & abi::kPageFlipFlagBuffered) && off + words * 4u == cs_bytes &&
                    !src.color.tiling && src.bpp == 32u && src.vram_off < vram_total(dev) && flippable(dev, src);
                if (mailbox && !buffered) finish_flip(dev);
                const uint64_t fence = buffered && dev->hw_flip_fenced ? dev->hw_fence(dev) : 0;
                bool queued = false;
                if (buffered && dev->hw_queue_scanout) {
                    if (dev->pipe_resolve_host &&
                        !dev->pipe_resolve_host(dev, reinterpret_cast<uintptr_t>(src.pixels), src.size)) return abi::kErrInval;
                    if (mailbox && g_mailbox.client) {
                        cctx.dropped = g_mailbox.handle;
                        ++g_dropped;
                        g_mailbox = {};
                    }
                    if (mailbox && !flip_pending(dev)) retire_flip(dev);
                    queued = g_flip.client || dev->hw_queue_scanout(dev, static_cast<uint32_t>(src.vram_off));
                }
                bool padded = false;
                if (whole && !lost && vsync && (pnvtime::options & 320) == 320 &&
                    words >= 7 && (arg(6) & abi::kPageFlipFlagBuffered) && off + words * 4u == cs_bytes &&
                    !src.raster_present && !src.color.tiling && src.is_vram && src.bpp == 32 &&
                    src.stride == 1088 && src.width >= 1024 && src.height == 600 && src.size >= 4352u * 600u) {
                    const auto start = pnvtime::s.armed ? usr::clock_us(*g_ring) : 0;
                    pnvtime::Scope timer(pnvtime::Present);
                    padded = fb::i915::pineview_padded_flip(dev, src.vram_off, true);
                    if (padded && start) pnvtime::present(start);
                }
                if (fence || queued || padded) {
                    BufferedFlip& slot = g_flip.client ? g_mailbox : g_flip;
                    slot = {&cctx, arg(1), src, fence, gpusrv::g_pipe_hw_draws, false, padded};
                    // Recheck even unchanged bindings for front-buffer aliases.
                    if (cctx.pipe) gpusrv::pipe_invalidate_draw(*cctx.pipe);
                    if (flip_pending(dev)) ++g_flip_waits;
                    ++g_buffered;
                } else if (const int32_t r = present(dev, cctx, arg(1), src, whole, vsync, arg(2), arg(3), arg(2), arg(3), w, h))
                    return r;
            } else if (perm_denied) {
                return abi::kErrPerm;
            }
        } else if (op == abi::GpuCmdOp::k3dClear && words >= 3u) {
            gpusrv::BoView dst;
            if (gpusrv::bo_view(dev, arg(1), cctx.file, dst)) {
                if (const int32_t r = gpusrv::clear_2d(dev, dst, arg(2))) return r;
            }
        } else if (op == abi::GpuCmdOp::k3dSetState && words >= 3u) {
            cctx.zbuf_handle = arg(1);
            cctx.state_flags = arg(2);
            if (cctx.zbuf_handle != 0u) {
                SurfaceView zb{};
                if (resolve_surface(dev, cctx.zbuf_handle, &zb, cctx.file)) {
                    cctx.z_is_24s8 = (zb.bpp == 32u);
                    if (dev->hw_set_z_format) {
                        dev->hw_set_z_format(dev, cctx.z_is_24s8);
                    }
                }
            }
            push_hw_3d_state_screen(dev, cctx);
        } else if (op == abi::GpuCmdOp::k3dSetScissor && words >= 5u) {
            cctx.sc_x = arg(1);
            cctx.sc_y = arg(2);
            cctx.sc_w = arg(3);
            cctx.sc_h = arg(4);
            push_hw_3d_state_screen(dev, cctx);
        } else if (op == abi::GpuCmdOp::k3dCreateShader && words >= 4u) {
            const uint32_t sid = arg(1), stage = arg(2), tlen = arg(3);
            if (sid != 0u && stage <= 1u && tlen > 0u &&
                tlen <= (static_cast<size_t>(words) - 4u) * 4u && dev->hw_create_shader) {
                dev->hw_create_shader(dev, ns_shader_id(cctx, sid), stage,
                                      reinterpret_cast<const char*>(cmd + 16u), tlen);
            }
        } else if (op == abi::GpuCmdOp::k3dBindShader && words >= 3u) {
            const uint32_t stage = arg(1), sid = arg(2);
            if (stage <= 1u) {
                const uint32_t nsid = ns_shader_id(cctx, sid);
                cctx.bound_shader[stage] = nsid;
                if (dev->hw_bind_shader) {
                    dev->hw_bind_shader(dev, stage, nsid);
                }
            }
        } else if (op == abi::GpuCmdOp::k3dClearDepth && words >= 3u) {
            SurfaceView zbuf{};
            if (resolve_surface(dev, arg(1), &zbuf, cctx.file)) {
                surf_clear_z16(dev, zbuf, static_cast<uint16_t>(arg(2) & 0xFFFFu));
            }
        } else if (op == abi::GpuCmdOp::k3dDrawTris && words >= 3u) {
            SurfaceView dst{};
            const uint32_t tri_cnt = arg(2);
            if (static_cast<uint64_t>(tri_cnt) * 9u <= static_cast<uint64_t>(words - 3u)) {
                if (!resolve_surface(dev, arg(1), &dst, cctx.file) ||
                    dst.bpp != 32u || !valid_surface_bounds(dev, dst)) {
                    return abi::kErrInval;
                }
                gpu::core::util::SwRasterState rs{};
                if (apply_3d_scissor_for_dst(dev, cctx, dst, rs)) {
                    for (uint32_t ti = 0; ti < tri_cnt; ++ti) {
                        const uint16_t b = static_cast<uint16_t>(3u + ti * 9u);
                        surf_draw_gouraud_tri(dev, dst, nullptr, false,
                                              static_cast<int32_t>(arg(b + 0)), static_cast<int32_t>(arg(b + 1)), 0, arg(b + 2),
                                              static_cast<int32_t>(arg(b + 3)), static_cast<int32_t>(arg(b + 4)), 0, arg(b + 5),
                                              static_cast<int32_t>(arg(b + 6)), static_cast<int32_t>(arg(b + 7)), 0, arg(b + 8), rs);
                    }
                }
            }
        } else if (op == abi::GpuCmdOp::k3dDrawTrisZ && words >= 3u) {
            SurfaceView dst{}, zbuf{};
            const uint32_t tri_cnt = arg(2);
            const bool req_z = ((cctx.state_flags & (abi::k3dStateDepthTest | abi::k3dStateStencilTest)) != 0u) &&
                               cctx.zbuf_handle != 0u;
            const bool z_write = (cctx.state_flags & abi::k3dStateDepthWrite) != 0u;
            if (static_cast<uint64_t>(tri_cnt) * 12u <= static_cast<uint64_t>(words - 3u)) {
                if (!resolve_surface(dev, arg(1), &dst, cctx.file) ||
                    dst.bpp != 32u || !valid_surface_bounds(dev, dst)) {
                    return abi::kErrInval;
                }
                if (req_z && (!resolve_surface(dev, cctx.zbuf_handle, &zbuf, cctx.file) ||
                              !valid_zbuf_for_dst(dev, dst, zbuf))) {
                    return abi::kErrInval;
                }
                gpu::core::util::SwRasterState rs{};
                if (apply_3d_scissor_for_dst(dev, cctx, dst, rs)) {
                    for (uint32_t ti = 0; ti < tri_cnt; ++ti) {
                        const uint16_t b = static_cast<uint16_t>(3u + ti * 12u);
                        surf_draw_gouraud_tri(dev, dst, req_z ? &zbuf : nullptr, z_write,
                                              static_cast<int32_t>(arg(b + 0)), static_cast<int32_t>(arg(b + 1)), static_cast<int32_t>(arg(b + 2)),  arg(b + 3),
                                              static_cast<int32_t>(arg(b + 4)), static_cast<int32_t>(arg(b + 5)), static_cast<int32_t>(arg(b + 6)),  arg(b + 7),
                                              static_cast<int32_t>(arg(b + 8)), static_cast<int32_t>(arg(b + 9)), static_cast<int32_t>(arg(b + 10)), arg(b + 11), rs);
                    }
                }
            }
        } else if (op == abi::GpuCmdOp::kTexUpload && words >= 6u) {
            SurfaceView tex{};
            const uint32_t x = arg(2), y = arg(3), w = arg(4), h = arg(5);
            if (w > 0 && h > 0 && static_cast<uint64_t>(w) * static_cast<uint64_t>(h) <= static_cast<uint64_t>(words - 6u) &&
                resolve_surface(dev, arg(1), &tex, cctx.file) && tex.pixels && tex.bpp == 32u &&
                x <= tex.width && w <= tex.width - x && y <= tex.height && h <= tex.height - y) {
                if (tex.is_vram && dev->hw_upload_tex) {
                    uint32_t tmp[512];
                    const uint32_t tw = (w <= 512u) ? w : 512u;
                    const uint32_t srows = (tw > 0u) ? (512u / tw) : 1u;
                    bool hw_ok = true;
                    for (uint32_t sy = 0u; sy < h && hw_ok; sy += srows) {
                        const uint32_t rh = (sy + srows <= h) ? srows : (h - sy);
                        for (uint32_t sx = 0u; sx < w && hw_ok; sx += tw) {
                            const uint32_t rw = (sx + tw <= w) ? tw : (w - sx);
                            for (uint32_t rr = 0u; rr < rh; ++rr) {
                                for (uint32_t rc = 0u; rc < rw; ++rc) {
                                    tmp[rr * rw + rc] = arg(static_cast<uint16_t>(6u + (sy + rr) * w + (sx + rc)));
                                }
                            }
                            if (!dev->hw_upload_tex(dev, tex.vram_off, tex.stride, tex.height,
                                                    x + sx, y + sy, rw, rh, tmp)) {
                                hw_ok = false;
                            }
                        }
                    }
                    if (hw_ok) {
                        off += static_cast<size_t>(words) * 4u;
                        continue;
                    }
                }
                if (tex.is_vram) gpusrv::gpu_wait_idle(dev);
                for (uint32_t row = 0; row < h; ++row) {
                    volatile uint32_t* dst_row = tex.pixels + (y + row) * tex.stride + x;
                    for (uint32_t col = 0; col < w; ++col) {
                        const uint32_t px = arg(static_cast<uint16_t>(6u + row * w + col));
                        dst_row[col] = abi::cpu_to_le32(px);
                    }
                }
            }
        } else if (op == abi::GpuCmdOp::k3dDrawTexTris && words >= 4u) {
            SurfaceView dst{}, tex{};
            const uint32_t tri_cnt = arg(3);
            if (static_cast<uint64_t>(tri_cnt) * 18u <= static_cast<uint64_t>(words - 4u)) {
                if (!resolve_surface(dev, arg(1), &dst, cctx.file) ||
                    dst.bpp != 32u || !valid_surface_bounds(dev, dst) ||
                    !resolve_surface(dev, arg(2), &tex, cctx.file) ||
                    !valid_surface_bounds(dev, tex)) {
                    return abi::kErrInval;
                }
                gpu::core::util::SwRasterState rs{};
                if (apply_3d_scissor_for_dst(dev, cctx, dst, rs)) {
                    for (uint32_t ti = 0; ti < tri_cnt; ++ti) {
                        const uint16_t b = static_cast<uint16_t>(4u + ti * 18u);
                        surf_draw_tex_tri(dev, dst, tex, nullptr, false,
                                          static_cast<int32_t>(arg(b + 0)),  static_cast<int32_t>(arg(b + 1)),  0, arg(b + 2),
                                          static_cast<int32_t>(arg(b + 3)),  static_cast<int32_t>(arg(b + 4)),  static_cast<int32_t>(arg(b + 5)),
                                          static_cast<int32_t>(arg(b + 6)),  static_cast<int32_t>(arg(b + 7)),  0, arg(b + 8),
                                          static_cast<int32_t>(arg(b + 9)),  static_cast<int32_t>(arg(b + 10)), static_cast<int32_t>(arg(b + 11)),
                                          static_cast<int32_t>(arg(b + 12)), static_cast<int32_t>(arg(b + 13)), 0, arg(b + 14),
                                          static_cast<int32_t>(arg(b + 15)), static_cast<int32_t>(arg(b + 16)), static_cast<int32_t>(arg(b + 17)), rs);
                    }
                }
            }
        } else if (op == abi::GpuCmdOp::k3dDrawTexTrisZ && words >= 4u) {
            SurfaceView dst{}, tex{}, zbuf{};
            const uint32_t tri_cnt = arg(3);
            const bool req_z = ((cctx.state_flags & (abi::k3dStateDepthTest | abi::k3dStateStencilTest)) != 0u) &&
                               cctx.zbuf_handle != 0u;
            const bool z_write = (cctx.state_flags & abi::k3dStateDepthWrite) != 0u;
            if (static_cast<uint64_t>(tri_cnt) * 21u <= static_cast<uint64_t>(words - 4u)) {
                if (!resolve_surface(dev, arg(1), &dst, cctx.file) ||
                    dst.bpp != 32u || !valid_surface_bounds(dev, dst) ||
                    !resolve_surface(dev, arg(2), &tex, cctx.file) ||
                    !valid_surface_bounds(dev, tex)) {
                    return abi::kErrInval;
                }
                if (req_z && (!resolve_surface(dev, cctx.zbuf_handle, &zbuf, cctx.file) ||
                              !valid_zbuf_for_dst(dev, dst, zbuf))) {
                    return abi::kErrInval;
                }
                gpu::core::util::SwRasterState rs{};
                if (apply_3d_scissor_for_dst(dev, cctx, dst, rs)) {
                    const bool use_z = req_z && zbuf.is_vram;
                    if (g_hw3d_enabled && dst.is_vram && tex.is_vram && (!req_z || zbuf.is_vram) && dev->hw_draw_tex_tris) {
                        set_tex_meta(dev, 0u, tex);
                        if (dev->hw_draw_tex_tris(dev, dst.vram_off, dst.stride,
                                                  use_z ? zbuf.vram_off : 0xFFFFFFFFu, z_write,
                                                  tex.vram_off, tex.width, tex.height,
                                                  reinterpret_cast<const abi::GpuTexVertex3dZ*>(cmd + 16u), tri_cnt)) {
                            off += static_cast<size_t>(words) * 4u;
                            continue;
                        }
                    }
                    for (uint32_t ti = 0; ti < tri_cnt; ++ti) {
                        const uint16_t b = static_cast<uint16_t>(4u + ti * 21u);
                        surf_draw_tex_tri(dev, dst, tex, req_z ? &zbuf : nullptr, z_write,
                                          static_cast<int32_t>(arg(b + 0)),  static_cast<int32_t>(arg(b + 1)),  static_cast<int32_t>(arg(b + 2)),  arg(b + 3),
                                          static_cast<int32_t>(arg(b + 4)),  static_cast<int32_t>(arg(b + 5)),  static_cast<int32_t>(arg(b + 6)),
                                          static_cast<int32_t>(arg(b + 7)),  static_cast<int32_t>(arg(b + 8)),  static_cast<int32_t>(arg(b + 9)),  arg(b + 10),
                                          static_cast<int32_t>(arg(b + 11)), static_cast<int32_t>(arg(b + 12)), static_cast<int32_t>(arg(b + 13)),
                                          static_cast<int32_t>(arg(b + 14)), static_cast<int32_t>(arg(b + 15)), static_cast<int32_t>(arg(b + 16)), arg(b + 17),
                                          static_cast<int32_t>(arg(b + 18)), static_cast<int32_t>(arg(b + 19)), static_cast<int32_t>(arg(b + 20)), rs);
                    }
                }
            }
        } else if (op == abi::GpuCmdOp::k3dDrawDualTexTrisZ && words >= 6u) {
            SurfaceView dst{}, tex0{}, tex1{}, zbuf{};
            const uint32_t tex1_fl = arg(4);
            const uint32_t tri_cnt = arg(5);
            const bool req_z = ((cctx.state_flags & (abi::k3dStateDepthTest | abi::k3dStateStencilTest)) != 0u) &&
                               cctx.zbuf_handle != 0u;
            const bool z_write = (cctx.state_flags & abi::k3dStateDepthWrite) != 0u;
            if (static_cast<uint64_t>(tri_cnt) * 27u <= static_cast<uint64_t>(words - 6u)) {
                if (!resolve_surface(dev, arg(1), &dst, cctx.file) ||
                    dst.bpp != 32u || !valid_surface_bounds(dev, dst) ||
                    !resolve_surface(dev, arg(2), &tex0, cctx.file) ||
                    !valid_surface_bounds(dev, tex0) ||
                    !resolve_surface(dev, arg(3), &tex1, cctx.file) ||
                    !valid_surface_bounds(dev, tex1)) {
                    return abi::kErrInval;
                }
                if (req_z && (!resolve_surface(dev, cctx.zbuf_handle, &zbuf, cctx.file) ||
                              !valid_zbuf_for_dst(dev, dst, zbuf))) {
                    return abi::kErrInval;
                }
                gpu::core::util::SwRasterState rs0{};
                if (apply_3d_scissor_for_dst(dev, cctx, dst, rs0)) {
                    const bool use_z = req_z && zbuf.is_vram;
                    const auto* verts = reinterpret_cast<const abi::GpuDualTexVertex3dZ*>(cmd + 24u);
                    if (g_hw3d_enabled && dst.is_vram && tex0.is_vram && tex1.is_vram && (!req_z || zbuf.is_vram) &&
                        dev->hw_draw_dual_tex_tris) {
                        set_tex_meta(dev, 0u, tex0);
                        set_tex_meta(dev, 1u, tex1);
                        if (dev->hw_draw_dual_tex_tris(dev, dst.vram_off, dst.stride,
                                                       use_z ? zbuf.vram_off : 0xFFFFFFFFu, z_write,
                                                       tex0.vram_off, tex0.width, tex0.height,
                                                       tex1.vram_off, tex1.width, tex1.height,
                                                       tex1_fl, verts, tri_cnt)) {
                            off += static_cast<size_t>(words) * 4u;
                            continue;
                        }
                    }
                    const auto rs1 = make_sw_rs_tex1(rs0, tex1_fl);
                    for (uint32_t ti = 0; ti < tri_cnt; ++ti) {
                        const auto& v0 = verts[ti * 3u + 0u];
                        const auto& v1 = verts[ti * 3u + 1u];
                        const auto& v2 = verts[ti * 3u + 2u];
                        surf_draw_tex_tri(dev, dst, tex0, req_z ? &zbuf : nullptr, z_write,
                                          v0.x, v0.y, v0.z, v0.rgb, v0.u0, v0.v0, v0.q,
                                          v1.x, v1.y, v1.z, v1.rgb, v1.u0, v1.v0, v1.q,
                                          v2.x, v2.y, v2.z, v2.rgb, v2.u0, v2.v0, v2.q, rs0);
                        surf_draw_tex_tri(dev, dst, tex1, req_z ? &zbuf : nullptr, false,
                                          v0.x, v0.y, v0.z, 0xFFFFFFFFu, v0.u1, v0.v1, v0.q,
                                          v1.x, v1.y, v1.z, 0xFFFFFFFFu, v1.u1, v1.v1, v1.q,
                                          v2.x, v2.y, v2.z, 0xFFFFFFFFu, v2.u1, v2.v1, v2.q, rs1);
                    }
                }
            }
        } else if (op == abi::GpuCmdOp::k3dDrawTexTrisF && words >= 4u) {
            SurfaceView dst{}, tex{}, zbuf{};
            const uint32_t tri_cnt = arg(3);
            const bool req_z = ((cctx.state_flags & (abi::k3dStateDepthTest | abi::k3dStateStencilTest)) != 0u) &&
                               cctx.zbuf_handle != 0u;
            const bool z_write = (cctx.state_flags & abi::k3dStateDepthWrite) != 0u;
            if (static_cast<uint64_t>(tri_cnt) * 24u <= static_cast<uint64_t>(words - 4u)) {
                if (!resolve_surface(dev, arg(1), &dst, cctx.file) ||
                    dst.bpp != 32u || !valid_surface_bounds(dev, dst) ||
                    !resolve_surface(dev, arg(2), &tex, cctx.file) ||
                    !valid_surface_bounds(dev, tex)) {
                    return abi::kErrInval;
                }
                if (req_z && (!resolve_surface(dev, cctx.zbuf_handle, &zbuf, cctx.file) ||
                              !valid_zbuf_for_dst(dev, dst, zbuf))) {
                    return abi::kErrInval;
                }
                gpu::core::util::SwRasterState rs{};
                if (apply_3d_scissor_for_dst(dev, cctx, dst, rs)) {
                    const bool use_z = req_z && zbuf.is_vram;
                    const auto* verts = reinterpret_cast<const abi::GpuWarpVtx1F*>(cmd + 16u);
                    if (g_hw3d_enabled && dst.is_vram && tex.is_vram && (!req_z || zbuf.is_vram) && dev->hw_draw_tex_tris_f) {
                        set_tex_meta(dev, 0u, tex);
                        if (dev->hw_draw_tex_tris_f(dev, dst.vram_off, dst.stride,
                                                    use_z ? zbuf.vram_off : 0xFFFFFFFFu, z_write,
                                                    tex.vram_off, tex.width, tex.height,
                                                    verts, tri_cnt)) {
                            off += static_cast<size_t>(words) * 4u;
                            continue;
                        }
                    }
                    for (uint32_t ti = 0; ti < tri_cnt; ++ti) {
                        const auto& v0 = verts[ti * 3u + 0u];
                        const auto& v1 = verts[ti * 3u + 1u];
                        const auto& v2 = verts[ti * 3u + 2u];
                        surf_draw_tex_tri(dev, dst, tex, req_z ? &zbuf : nullptr, z_write,
                                          gpu::core::util::sw_f2i(v0.x), gpu::core::util::sw_f2i(v0.y),
                                          warp_z_to_z16(v0.z), v0.color,
                                          warp_uv_to_16(v0.u0), warp_uv_to_16(v0.v0), warp_rhw_to_q16(v0.rhw),
                                          gpu::core::util::sw_f2i(v1.x), gpu::core::util::sw_f2i(v1.y),
                                          warp_z_to_z16(v1.z), v1.color,
                                          warp_uv_to_16(v1.u0), warp_uv_to_16(v1.v0), warp_rhw_to_q16(v1.rhw),
                                          gpu::core::util::sw_f2i(v2.x), gpu::core::util::sw_f2i(v2.y),
                                          warp_z_to_z16(v2.z), v2.color,
                                          warp_uv_to_16(v2.u0), warp_uv_to_16(v2.v0), warp_rhw_to_q16(v2.rhw), rs);
                    }
                }
            }
        } else if (op == abi::GpuCmdOp::k3dDrawDualTexTrisF && words >= 6u) {
            SurfaceView dst{}, tex0{}, tex1{}, zbuf{};
            const uint32_t tex1_fl = arg(4);
            const uint32_t tri_cnt = arg(5);
            const bool req_z = ((cctx.state_flags & (abi::k3dStateDepthTest | abi::k3dStateStencilTest)) != 0u) &&
                               cctx.zbuf_handle != 0u;
            const bool z_write = (cctx.state_flags & abi::k3dStateDepthWrite) != 0u;
            if (static_cast<uint64_t>(tri_cnt) * 30u <= static_cast<uint64_t>(words - 6u)) {
                if (!resolve_surface(dev, arg(1), &dst, cctx.file) ||
                    dst.bpp != 32u || !valid_surface_bounds(dev, dst) ||
                    !resolve_surface(dev, arg(2), &tex0, cctx.file) ||
                    !valid_surface_bounds(dev, tex0) ||
                    !resolve_surface(dev, arg(3), &tex1, cctx.file) ||
                    !valid_surface_bounds(dev, tex1)) {
                    return abi::kErrInval;
                }
                if (req_z && (!resolve_surface(dev, cctx.zbuf_handle, &zbuf, cctx.file) ||
                              !valid_zbuf_for_dst(dev, dst, zbuf))) {
                    return abi::kErrInval;
                }
                gpu::core::util::SwRasterState rs0{};
                if (apply_3d_scissor_for_dst(dev, cctx, dst, rs0)) {
                    const bool use_z = req_z && zbuf.is_vram;
                    const auto* verts = reinterpret_cast<const abi::GpuWarpVtx2F*>(cmd + 24u);
                    if (g_hw3d_enabled && dst.is_vram && tex0.is_vram && tex1.is_vram && (!req_z || zbuf.is_vram) &&
                        dev->hw_draw_dual_tex_tris_f) {
                        set_tex_meta(dev, 0u, tex0);
                        set_tex_meta(dev, 1u, tex1);
                        if (dev->hw_draw_dual_tex_tris_f(dev, dst.vram_off, dst.stride,
                                                         use_z ? zbuf.vram_off : 0xFFFFFFFFu, z_write,
                                                         tex0.vram_off, tex0.width, tex0.height,
                                                         tex1.vram_off, tex1.width, tex1.height,
                                                         tex1_fl, verts, tri_cnt)) {
                            off += static_cast<size_t>(words) * 4u;
                            continue;
                        }
                    }
                    const auto rs1 = make_sw_rs_tex1(rs0, tex1_fl);
                    for (uint32_t ti = 0; ti < tri_cnt; ++ti) {
                        const auto& v0 = verts[ti * 3u + 0u];
                        const auto& v1 = verts[ti * 3u + 1u];
                        const auto& v2 = verts[ti * 3u + 2u];
                        const int32_t x0 = gpu::core::util::sw_f2i(v0.x), y0 = gpu::core::util::sw_f2i(v0.y),
                                      z0 = warp_z_to_z16(v0.z), q0 = warp_rhw_to_q16(v0.rhw);
                        const int32_t x1 = gpu::core::util::sw_f2i(v1.x), y1 = gpu::core::util::sw_f2i(v1.y),
                                      z1 = warp_z_to_z16(v1.z), q1 = warp_rhw_to_q16(v1.rhw);
                        const int32_t x2 = gpu::core::util::sw_f2i(v2.x), y2 = gpu::core::util::sw_f2i(v2.y),
                                      z2 = warp_z_to_z16(v2.z), q2 = warp_rhw_to_q16(v2.rhw);
                        surf_draw_tex_tri(dev, dst, tex0, req_z ? &zbuf : nullptr, z_write,
                                          x0, y0, z0, v0.color, warp_uv_to_16(v0.u0), warp_uv_to_16(v0.v0), q0,
                                          x1, y1, z1, v1.color, warp_uv_to_16(v1.u0), warp_uv_to_16(v1.v0), q1,
                                          x2, y2, z2, v2.color, warp_uv_to_16(v2.u0), warp_uv_to_16(v2.v0), q2, rs0);
                        surf_draw_tex_tri(dev, dst, tex1, req_z ? &zbuf : nullptr, false,
                                          x0, y0, z0, 0xFFFFFFFFu, warp_uv_to_16(v0.u1), warp_uv_to_16(v0.v1), q0,
                                          x1, y1, z1, 0xFFFFFFFFu, warp_uv_to_16(v1.u1), warp_uv_to_16(v1.v1), q1,
                                          x2, y2, z2, 0xFFFFFFFFu, warp_uv_to_16(v2.u1), warp_uv_to_16(v2.v1), q2, rs1);
                    }
                }
            }
        } else if (op == abi::GpuCmdOp::k3dSetAlphaFunc && words >= 3u) {
            cctx.alpha_func = arg(1);
            cctx.alpha_ref = static_cast<uint8_t>(arg(2) & 0xFFu);
            if (dev->hw_set_alpha_func) {
                dev->hw_set_alpha_func(dev, cctx.alpha_func, cctx.alpha_ref);
            }
        } else if (op == abi::GpuCmdOp::k3dSetFog && words >= 3u) {
            cctx.fog_enabled = (arg(1) != 0u);
            cctx.fog_rgb = arg(2) & 0x00FFFFFFu;
            if (dev->hw_set_fog) {
                dev->hw_set_fog(dev, cctx.fog_enabled, cctx.fog_rgb);
            }
        } else if (op == abi::GpuCmdOp::kTexCopy && words >= 11u) {
            SurfaceView tex{}, src{};
            const uint32_t lvl = arg(2), dx = arg(3), dy = arg(4), sx = arg(6), sy = arg(7), w = arg(8), h = arg(9);
            const bool flip = (arg(10) & abi::kTexCopyFlipY) != 0u;
            const uint32_t base = (arg(10) & abi::kTexCopyBaseMask) >> abi::kTexCopyBaseShift;
            uint32_t to, lw, lh, tp;
            if (!resolve_surface(dev, arg(1), &tex, cctx.file) ||
                !resolve_surface(dev, arg(5), &src, cctx.file) ||
                !valid_surface_bounds(dev, tex) || !valid_surface_bounds(dev, src) || src.bpp != 32u ||
                (tex.bpp != 16u && tex.bpp != 32u) || !tex_level(tex, lvl, to, lw, lh, tp) || !w || !h ||
                dx > lw || w > lw - dx || dy > lh || h > lh - dy || sx > src.width || w > src.width - sx ||
                sy > src.height || h > src.height - sy) {
                return abi::kErrInval;
            }
            const bool hw = base == abi::kTexCopyBaseRgba && tex.is_vram && src.is_vram && dev->hw_tex_copy &&
                            dev->hw_tex_copy(dev, tex.vram_off + to, tp, lh, tex.tex_fmt, dx, dy, src.vram_off,
                                             src.stride, src.height, sx, sy, w, h, flip);
            if (!hw) {
                if (tex.is_vram || src.is_vram) gpusrv::gpu_wait_idle(dev);
                for (uint32_t r = 0; r < h; ++r) {
                    const volatile uint32_t* srow = src.pixels + uint64_t{sy + (flip ? h - 1u - r : r)} * src.stride + sx;
                    for (uint32_t c = 0; c < w; ++c)
                        tex_store(tex, to, (dy + r) * tp + dx + c, texel_to_base(abi::le32_to_cpu(srow[c]), base));
                }
            }
        } else if (op == abi::GpuCmdOp::kTexGenMips && words >= 2u) {
            SurfaceView tex{};
            if (!resolve_surface(dev, arg(1), &tex, cctx.file) || !valid_surface_bounds(dev, tex) ||
                (tex.bpp != 16u && tex.bpp != 32u)) {
                return abi::kErrInval;
            }
            bool synced = false;
            for (uint32_t l = 1u; l < tex.mip_levels; ++l)
                if (!tex_downsample(dev, tex, l, synced)) break;
        } else if (op == abi::GpuCmdOp::kTexUpload16 && words >= 7u) {
            SurfaceView tex{};
            const uint32_t lvl = arg(2), x = arg(3), y = arg(4), w = arg(5), h = arg(6);
            const uint64_t need_words = (static_cast<uint64_t>(w) * static_cast<uint64_t>(h) + 1u) / 2u;
            if (w > 0u && h > 0u && need_words <= static_cast<uint64_t>(words - 7u) &&
                resolve_surface(dev, arg(1), &tex, cctx.file) && tex.bpp == 16u &&
                lvl < tex.mip_levels) {
                const uint32_t lw = (tex.width >> lvl) ? (tex.width >> lvl) : 1u;
                const uint32_t lh = (tex.height >> lvl) ? (tex.height >> lvl) : 1u;
                const uint32_t lstride = (lvl == 0u) ? tex.stride : lw;
                const uint32_t byte_off = (lvl == 0u) ? 0u : tex.mip_rel[lvl - 1u];
                if (x <= lw && w <= lw - x && y <= lh && h <= lh - y) {
                    const auto* src16 = reinterpret_cast<const uint16_t*>(cmd + 28u);
                    if (tex.is_vram && dev->hw_upload_tex16 &&
                        dev->hw_upload_tex16(dev, tex.vram_off + byte_off, lstride, lh, x, y, w, h, src16)) {
                        off += static_cast<size_t>(words) * 4u;
                        continue;
                    }
                    if (tex.is_vram) gpusrv::gpu_wait_idle(dev);
                    auto* base16 = reinterpret_cast<volatile uint16_t*>(
                        reinterpret_cast<volatile uint8_t*>(tex.pixels) + byte_off);
                    for (uint32_t row = 0; row < h; ++row) {
                        volatile uint16_t* drow = base16 + (y + row) * lstride + x;
                        for (uint32_t col = 0; col < w; ++col) {
                            drow[col] = src16[row * w + col];
                        }
                    }
                }
            }
        } else if (op == abi::GpuCmdOp::kTexUploadLevel && words >= 7u) {
            SurfaceView tex{};
            const uint32_t lvl = arg(2), x = arg(3), y = arg(4), w = arg(5), h = arg(6);
            if (w > 0u && h > 0u &&
                static_cast<uint64_t>(w) * static_cast<uint64_t>(h) <= static_cast<uint64_t>(words - 7u) &&
                resolve_surface(dev, arg(1), &tex, cctx.file) && tex.bpp == 32u &&
                lvl < tex.mip_levels) {
                const uint32_t lw = (tex.width >> lvl) ? (tex.width >> lvl) : 1u;
                const uint32_t lh = (tex.height >> lvl) ? (tex.height >> lvl) : 1u;
                const uint32_t lstride = (lvl == 0u) ? tex.stride : lw;
                const uint32_t byte_off = (lvl == 0u) ? 0u : tex.mip_rel[lvl - 1u];
                if (x <= lw && w <= lw - x && y <= lh && h <= lh - y) {
                    bool hw_ok = false;
                    if (dev->hw_upload_tex && tex.is_vram) {
                        uint32_t tmp[512];
                        const uint32_t tw = (w <= 512u) ? w : 512u;
                        const uint32_t srows = (tw > 0u) ? (512u / tw) : 1u;
                        hw_ok = true;
                        for (uint32_t sy = 0u; sy < h && hw_ok; sy += srows) {
                            const uint32_t rh = (sy + srows <= h) ? srows : (h - sy);
                            for (uint32_t sx = 0u; sx < w && hw_ok; sx += tw) {
                                const uint32_t rw = (sx + tw <= w) ? tw : (w - sx);
                                for (uint32_t rr = 0u; rr < rh; ++rr) {
                                    for (uint32_t rc = 0u; rc < rw; ++rc) {
                                        tmp[rr * rw + rc] = arg(static_cast<uint16_t>(7u + (sy + rr) * w + (sx + rc)));
                                    }
                                }
                                if (!dev->hw_upload_tex(dev, tex.vram_off + byte_off, lstride, lh,
                                                        x + sx, y + sy, rw, rh, tmp)) {
                                    hw_ok = false;
                                }
                            }
                        }
                    }
                    if (!hw_ok) {
                        if (tex.is_vram) gpusrv::gpu_wait_idle(dev);
                        auto* base32 = reinterpret_cast<volatile uint32_t*>(
                            reinterpret_cast<volatile uint8_t*>(tex.pixels) + byte_off);
                        for (uint32_t row = 0; row < h; ++row) {
                            volatile uint32_t* drow = base32 + (y + row) * lstride + x;
                            for (uint32_t col = 0; col < w; ++col) {
                                drow[col] = abi::cpu_to_le32(arg(static_cast<uint16_t>(7u + row * w + col)));
                            }
                        }
                    }
                }
            }
        } else if (op == abi::GpuCmdOp::k3dSetStencil && words >= 8u) {
            cctx.stencil_func = arg(1);
            cctx.stencil_ref = static_cast<uint8_t>(arg(2) & 0xFFu);
            cctx.stencil_mask = static_cast<uint8_t>(arg(3) & 0xFFu);
            cctx.stencil_writemask = static_cast<uint8_t>(arg(4) & 0xFFu);
            cctx.stencil_sfail = arg(5);
            cctx.stencil_zfail = arg(6);
            cctx.stencil_zpass = arg(7);
            if (dev->hw_set_stencil) {
                dev->hw_set_stencil(dev, cctx.stencil_func, cctx.stencil_ref, cctx.stencil_mask,
                                    cctx.stencil_writemask, cctx.stencil_sfail, cctx.stencil_zfail,
                                    cctx.stencil_zpass);
            }
        } else if (op == abi::GpuCmdOp::k3dClearDepthStencil && words >= 4u) {
            SurfaceView zbuf{};
            const uint32_t z24_s8 = arg(2);
            const uint32_t cmask  = arg(3);
            if (resolve_surface(dev, arg(1), &zbuf, cctx.file) && zbuf.bpp == 32u) {
                if (!(g_hw3d_enabled && zbuf.is_vram && zbuf.vram_off < dev->vram_bytes && dev->hw_clear_z24s8 &&
                      dev->hw_clear_z24s8(dev, zbuf.vram_off, zbuf.stride, zbuf.width, zbuf.height, z24_s8, cmask))) {
                    const uint32_t wmask = ((cmask & 1u) ? 0x00FFFFFFu : 0u) | ((cmask & 2u) ? 0xFF000000u : 0u);
                    if (wmask != 0u && zbuf.pixels) {
                        for (uint32_t row = 0; row < zbuf.height; ++row) {
                            volatile uint32_t* drow = zbuf.pixels + row * zbuf.stride;
                            for (uint32_t col = 0; col < zbuf.width; ++col) {
                                const uint32_t cur = abi::le32_to_cpu(drow[col]);
                                drow[col] = abi::cpu_to_le32((cur & ~wmask) | (z24_s8 & wmask));
                            }
                        }
                    }
                }
            }
        }
        off += static_cast<size_t>(words) * 4u;
    }
    return 0;
}

// Retire transient references before yielding, including on a partial
// command stream. Only fully captured private attachments can survive.
int32_t exec_drm_cs(fb::FbDev* dev, DrmClientCtx& cctx, const uint8_t* cs, size_t cs_bytes, size_t& off, bool resume, bool shared,
                    uint32_t cs_shm_id, uint64_t cs_shm_base_off) {
    const bool lost = dev && dev->hw_lost;
    const int32_t result = run_drm_cs(dev, cctx, cs, cs_bytes, off, resume, shared, cs_shm_id, cs_shm_base_off);
    const bool flushed = !dev || !dev->pipe_raster_flush || dev->pipe_raster_flush(dev, result == 0);
    // A wait or the final flush can lose the device. Preserve reset errors across cleanup.
    if (result == abi::kErrReset || (!lost && dev && dev->hw_lost)) return abi::kErrReset;
    return flushed ? result : abi::kErrInval;
}


void gpu_release(fb::FbDev* dev, uint64_t off, uint64_t bytes, bool sys, uint32_t shared) {
    if (shared) return g_shared.release(*g_ring, dev, shared);
    if (!sys && off >= dev->high_start && off < dev->high_end)
        return g_high[off >= kFourGiB].release(off, bytes);
    if (!sys && dev->hw_scanout_frame && off >= dev->fb_bytes + dev->scanout_count * dev->scanout_span) {
        const auto slot = (off - dev->fb_bytes) / dev->scanout_span - dev->scanout_count;
        if (slot < 2) dev->hw_scanout_frame(dev, slot, false);
        return;
    }
    if (!sys) return g_vram_heap.release(off, bytes);
    if (dev->hw_sys_give) dev->hw_sys_give(dev, off);
}

} // namespace gpusrv_int
