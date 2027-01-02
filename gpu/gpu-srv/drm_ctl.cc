// gpu-srv: drm_ctl
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "srv_internal.h"
#include "video/decode.h"
#include "video/encode.h"
#include "video/convert.h"

namespace gpusrv_int {

static bool gem_import_rights_valid(int32_t rights) {
    return rights >= 0 && (static_cast<uint32_t>(rights) & abi::kGemRightImport) != 0u;
}

static uint32_t video_caps(const gpu::video::Decoder& d) {
    return (d.jpeg_slots ? abi::kDrmCapJpeg : 0u) |
           (d.av1_slots && d.av1_mono ? abi::kDrmCapAv1Mono : 0u) |
           (d.h264_slots ? abi::kDrmCapH264 : 0u) |
           (d.hevc_slots ? abi::kDrmCapHevc : 0u) |
           (d.av1_slots ? abi::kDrmCapAv1 : 0u) |
           (d.hevc_slots && d.hevc10 ? abi::kDrmCapHevcP010 : 0u) |
           (d.av1_slots && d.av1_10 ? abi::kDrmCapAv1P010 : 0u);
}

static void describe_video(const gpu::video::Result& result, abi::DrmResp& resp) {
    const auto& h = result.frame;
    resp.fence_seq = result.sequence;
    resp.handle = result.depth ? result.depth : result.duration_us;
    resp.width = h.visible_width;
    resp.height = h.visible_height;
    resp.pitch = h.row_bytes();
    resp.video_format = h.native();
    resp.bpp = h.bits_per_pixel();
    resp.size = h.packed_size();
}

static int32_t convert_rgb(fb::FbDev* dev, DrmClientCtx& cctx, const abi::DrmReq& req, abi::DrmResp& resp) {
    if (!dev->rgb_to_yuv) return abi::kErrNotImpl;
    if (!req.handle || !req.x || req.x == req.handle || (req.flags & ~abi::kRgbFullRange)) return abi::kErrInval;
    const auto* src = gem_find(req.handle);
    const auto* dst = gem_find(req.x);
    if (!src || !dst || !bo_accessible(*src, cctx.file) || !bo_accessible(*dst, cctx.file)) return abi::kErrPerm;
    if (!dst->in_vram || !(dst->flags & abi::kGemFlagBuffer) || (dst->flags & abi::kGemFlagTexture) ||
        dst->color.tiling || (src->fmt != abi::Fmt2d::kXrgb8888 && src->fmt != abi::Fmt2d::kArgb8888) ||
        (src->flags & (abi::kGemFlagBuffer | abi::kGemFlagTexture))) return abi::kErrInval;
    SurfaceView surface{};
    if (!resolve_surface(dev, req.handle, &surface, cctx.file) || !surface.is_vram || surface.color.tiling ||
        surface.bpp != 32 || !valid_surface_bounds(dev, surface)) return abi::kErrInval;
    gpu::video::FrameInfo h{};
    gpu::video::Conversion job{};
    const auto fmt = static_cast<abi::VideoFormat>(req.fmt);
    if (!job.from_rgb(h, fmt, surface.width, surface.height, surface.stride * 4,
                      req.y ? req.y : 2, req.flags & abi::kRgbFullRange) || job.output > dst->size)
        return abi::kErrInval;
    if (!dev->rgb_to_yuv(dev, surface.vram_off, dst->vram_off, job)) return abi::kErrIo;
    resp.width = surface.width;
    resp.height = surface.height;
    resp.video_format = fmt;
    resp.bpp = h.bits_per_pixel();
    resp.pitch = job.yuv.pitch;
    resp.size = job.output;
    return 0;
}

static int32_t receive_video(abi::IoRing& ring, fb::FbDev* dev, DrmClientCtx& cctx,
                             const abi::DrmReq& req, abi::DrmResp& resp) {
    if (!dev->video) return abi::kErrNotImpl;
    if (file_lost(dev, cctx)) return abi::kErrReset;
    if (req.flags & ~(abi::kVideoDrain | abi::kVideoXrgb | abi::kVideoDisplay)) return abi::kErrInval;
    const bool direct = req.flags & abi::kVideoDisplay;
    if (direct) {
        if (!dev->video->can_display) return abi::kErrNotImpl;
        if (!req.x || (req.flags & abi::kVideoXrgb)) return abi::kErrInval;
        if (!can_access_scanout(cctx.client_pid, cctx.client_uid)) return abi::kErrPerm;
    }
    const bool xrgb = req.flags & abi::kVideoXrgb;
    if ((xrgb || req.x) && (req.cs_bytes || req.cs_shm_id || req.cs_shm_off)) return abi::kErrInval;
    gpu::video::Output out;
    uint32_t bytes = req.cs_bytes;
    if (xrgb || direct) {
        out.display = direct;
        SurfaceView surface{};
        bool denied = false;
        if (!resolve_surface(dev, req.x, &surface, cctx.file, &denied))
            return denied ? abi::kErrPerm : abi::kErrInval;
        if (!surface.is_vram || surface.color.tiling || surface.bpp != 32 ||
            !valid_surface_bounds(dev, surface)) return abi::kErrInval;
        if (req.x) {
            const auto* bo = gem_find(req.x);
            if (!bo || bo->sys || (bo->fmt != abi::Fmt2d::kXrgb8888 && bo->fmt != abi::Fmt2d::kArgb8888))
                return abi::kErrInval;
            if (direct && ((bo->flags & (abi::kGemFlagBuffer | abi::kGemFlagTexture)) ||
                           !(bo->use & abi::kTexUseScanout)))
                return abi::kErrInval;
        } else if (dev->fmt != abi::Fmt2d::kXrgb8888 && dev->fmt != abi::Fmt2d::kArgb8888) {
            return abi::kErrInval;
        }
        out.gpu = surface.vram_off;
        out.pitch = surface.stride * 4;
        out.width = surface.width;
        out.height = surface.height;
    } else if (req.x) {
        const auto* bo = gem_find(req.x);
        if (!bo || !bo_accessible(*bo, cctx.file)) return abi::kErrPerm;
        if (!(bo->flags & abi::kGemFlagBuffer) || (bo->flags & abi::kGemFlagTexture) ||
            bo->color.tiling) return abi::kErrInval;
        bytes = bo->size;
        if (bo->in_vram) out.gpu = bo->vram_off;
        else if (bo->shared && bo->pixels)
            out.cpu = reinterpret_cast<uint8_t*>(const_cast<uint32_t*>(bo->pixels));
        else return abi::kErrInval;
    } else if (bytes) {
        int32_t status;
        out.cpu = client_data(ring, cctx, req, bytes, status);
        if (!out.cpu) return status;
    }
    gpu::video::Result result{};
    int rc = dev->video->receive(&cctx, req.handle, out, bytes, req.flags & abi::kVideoDrain, result);
    if (!rc) describe_video(result, resp);
    return rc;
}

// Returns retired ranges, in the order of their tokens, to the heap: those whose token passed, all of them when `all`
// (waiting for the GPU). While the driver has no ring none: the GPU may still use them until it has a new one.
void vram_reap(fb::FbDev* dev, bool all) {
    if (all && g_retiring.size()) gpusrv::gpu_wait_idle(dev);
    size_t n = 0;
    for (; n < g_retiring.size(); ++n) {
        const Retiring r = g_retiring[n];
        if (!gpusrv::token_passed(dev, r.token, all)) break;
        if (dev->hw_vram_free && !r.keyed) dev->hw_vram_free(dev, r.vram_off, r.alloc_sz);
        gpu_release(dev, r.alloc, r.alloc_sz, r.sys, r.shared, r.keyed);
    }
    g_shared.reap(*g_ring, dev);
    if (!n) return;
    for (size_t i = n; i < g_retiring.size(); ++i) g_retiring[i - n] = g_retiring[i];
    while (n--) g_retiring.pop();
}

// Notices that the driver gave its ring up or has a new one. Files open at a loss stay refused (epoch); with the new
// ring the GPU runs nothing from before, so what was held goes.
void lost_watch(fb::FbDev* dev) {
    if (!dev || dev->hw_lost == g_lost) return;
    g_lost = dev->hw_lost;
    if (g_lost) return void(++g_epoch);
    g_work.revive(), g_shared.revive(), g_pace.reset();
    for (DrmClientCtx* c : g_drm_clients) c->pace = {};
    vram_reap(dev, true), gpusrv::pipe_reap(dev, true);
}
bool vram_mode_fits(fb::FbDev* dev, uint32_t w, uint32_t h, uint32_t depth) {
    if (!g_vram_heap_end || !w || !h) return true;
    const uint64_t pitch = ((uint64_t{w} + 63u) & ~uint64_t{63}) * (fb::depth_bpp(depth) / 8u);
    const uint64_t need = (pitch * h + 4095u) & ~uint64_t{4095};
    if (dev->vram_low_end && need > dev->vram_low_end) return false;
    if (need <= g_vram_heap_base) return true;
    if (g_retiring.size()) vram_reap(dev, true);
    for (const GemBo& bo : g_gem_bos) {
        if (bo.used && bo.in_vram && !bo.sys && !bo.keyed && bo.alloc_sz && bo.vram_off < need) return false; // aliases of the screen move with it
    }
    for (const auto& r : g_retiring) {
        if (!r.sys && !r.keyed && r.vram_off < need) return false;
    }
    return true;
}

uint64_t mode_bytes(const fb::FbDev* dev, uint32_t w, uint32_t h) {
    uint32_t bpp = 32;
    for (uint32_t d : gpu::kDepths)
        if (dev->depths & fb::depth_bit(d) && fb::depth_bpp(d) < bpp) bpp = fb::depth_bpp(d);
    return uint64_t{w} * h * (bpp / 8u);
}

// A mode set may give video memory a new CPU mapping: BOs in it follow, their contents count as lost
void vram_rebase(fb::FbDev* dev, volatile uint32_t* old) {
    const uintptr_t from = reinterpret_cast<uintptr_t>(old), bytes = static_cast<uintptr_t>(dev->vram_bytes);
    for (GemBo& bo : g_gem_bos) {
        const uintptr_t at = reinterpret_cast<uintptr_t>(bo.pixels);
        if (bo.used && bo.pixels && !bo.sys && !bo.high && at >= from && at - from < bytes)
            bo.pixels = dev->pixels + (at - from) / 4u;
    }
}

bool set_mode(fb::FbDev* dev, uint32_t w, uint32_t h, uint32_t depth) {
    if (dev->pipe_finish_present && !dev->pipe_finish_present(dev)) return false;
    if (!depth) depth = dev->depth();
    volatile uint32_t* const old = dev->pixels;
    if (!dev->hw_set_mode || !(dev->depths & fb::depth_bit(depth)) || !vram_mode_fits(dev, w, h, depth) ||
        !dev->hw_set_mode(dev, w, h, depth))
        return false;
    if (dev->pixels != old) vram_rebase(dev, old);
    vram_mode_commit(dev);
    return true;
}

void vram_mode_commit(fb::FbDev* dev) {
    if (!g_vram_heap_end) return;
    const uint64_t need = (dev->fb_bytes + 4095u) & ~uint64_t{4095};
    if (need > g_vram_heap_base) {
        g_vram_heap.reserve_below(need);
        g_vram_heap_base = need;
    }
}

// Also the driver's own allocations: no reaping here, hw_vram_free must not run inside the driver
bool vram_take(fb::FbDev* dev, uint64_t bytes, uint64_t align, uint64_t& off) {
    if (!dev->pixels) return false;
    const uint64_t start = dev->vram_heap_start > dev->fb_bytes ? dev->vram_heap_start : dev->fb_bytes;
    const uint64_t base = (start + 4095u) & ~uint64_t{4095};
    // The heap must never hand an unmapped optional slot to a general BO.
    // A driver that places all BOs itself owns all of video memory
    const uint64_t total = dev->hw_bo_place && (dev->bo_place_kinds & fb::kBoPlaceAll) == fb::kBoPlaceAll ? base : dev->hw_scanout_frame ? base + dev->scanout_count * dev->scanout_span : vram_total(dev);
    if (!g_vram_heap_end) {
        g_vram_heap_base = base;
        g_vram_heap_end = base;
        if (total > base && !g_vram_heap.init(base, total - base)) return false;
        // A driver may reserve a hole for its ring between two usable ranges.
        // Keep the lower, firmware-backed range first in the sorted free list.
        const uint64_t low = (dev->fb_bytes + 4095u) & ~uint64_t{4095};
        if (dev->vram_low_end > low && dev->vram_low_end < base && !(dev->vram_low_end & 4095u)) {
            g_vram_heap.release(low, dev->vram_low_end - low);
            g_vram_heap_base = low;
        }
        g_vram_heap_end = total > base ? total : base;
    } else if (const uint64_t more = total > g_vram_heap_end ? (total - g_vram_heap_end) & ~uint64_t{255} : 0) {
        g_vram_heap.release(g_vram_heap_end, more);
        g_vram_heap_end += more;
    }
    off = g_vram_heap.alloc(bytes, align);
    return off != 0;
}

void vram_give(fb::FbDev*, uint64_t off, uint64_t bytes) { g_vram_heap.release(off, bytes); }

} // namespace gpusrv_int

using namespace gpusrv_int;


// Offscreen VRAM for BOs and the 2D engine; returns false when the device has none (or it is exhausted).
bool gpusrv::vram_alloc(fb::FbDev* dev, uint64_t bytes, uint64_t& off, uint64_t align) {
    vram_reap(dev, false);
    if (vram_take(dev, bytes, align, off)) return true;
    if (g_retiring.size()) vram_reap(dev, true);
    while (!vram_take(dev, bytes, align, off))
        if (!dev->hw_vram_reclaim || !dev->hw_vram_reclaim(dev)) return false;
    return true;
}

void gpusrv::vram_free(uint64_t off, uint64_t bytes) { g_vram_heap.release(off, bytes); }
namespace gpusrv_int {



// Committed mappings: a BO the free memory cannot back fails here (GL_OUT_OF_MEMORY) instead of a demand fault
// killing gpu-srv later. Large BOs have their own, so their memory goes back; small ones share pools.
bool slab_alloc(abi::IoRing& ring, uint64_t bytes, uint64_t& va) {
    const bool own = bytes >= kPoolMinBytes;
    va = own ? 0 : g_slab_heap.alloc(bytes);
    if (va) return true;
    const uint64_t step = own ? bytes : kPoolMinBytes;
    if (step > ~uint32_t{0}) return false;
    void* p = usr::map_pages(ring, static_cast<size_t>(step));
    if (!p) return false;
    va = reinterpret_cast<uintptr_t>(p);
    if (own) return true;
    g_slab_heap.release(va, step);
    va = g_slab_heap.alloc(bytes);
    return va != 0;
}

void slab_free(abi::IoRing& ring, uint64_t va, uint64_t bytes) {
    if (bytes < kPoolMinBytes) return g_slab_heap.release(va, bytes);
    usr::ring_call(ring, usr::make_sqe(abi::OpCode::kUnmap, 0, va, static_cast<uint32_t>(bytes), 0, 202));
}

// Typed pipe texture: validates dimensions and computes the size in the driver's layout.
bool texture_desc(const fb::FbDev* dev, const abi::DrmReq& req, const gpusrv::PipeClient* pc, gpu::pipe::Texture& t, uint64_t& bytes) {
    using abi::PipeTexTarget;
    t = {};
    t.fmt = static_cast<abi::PipeFmt>(req.fmt);
    t.target = static_cast<PipeTexTarget>(req.target);
    t.width = req.width, t.height = req.height ? req.height : 1, t.depth = req.depth ? req.depth : 1;
    t.levels = req.levels ? req.levels : 1, t.samples = req.pitch ? req.pitch : 1, t.use = req.x;
    if (!gpu::pipe::fmt_is_texture(t.fmt) || (t.use & ~abi::kTexUseAll) || t.target > PipeTexTarget::kRect || !t.width ||
        t.width > 16384 || t.height > 16384 || t.depth > 2048)
        return false;
    uint32_t max_levels = 1;
    for (uint32_t m = t.width | t.height | (t.target == PipeTexTarget::k3D ? t.depth : 0); m > 1; m >>= 1) ++max_levels;
    const bool one_d = t.target == PipeTexTarget::k1D || t.target == PipeTexTarget::k1DArray;
    const bool cube = t.target == PipeTexTarget::kCube || t.target == PipeTexTarget::kCubeArray;
    const bool layered = t.target == PipeTexTarget::k1DArray || t.target == PipeTexTarget::k2DArray || cube ||
                         t.target == PipeTexTarget::k3D;
    if (t.levels > max_levels || (one_d && t.height != 1) || (!layered && t.depth != 1) ||
        (cube && (t.width != t.height || t.depth % 6)) || (t.target == PipeTexTarget::kRect && t.levels != 1) ||
        (gpu::pipe::fmt_info(t.fmt).kind == gpu::pipe::kDepth && t.target == PipeTexTarget::k3D))
        return false;
    if (t.samples > 1) {
        abi::PipeCaps caps;
        gpusrv::pipe_caps(const_cast<fb::FbDev*>(dev), caps, pc);
        if (t.samples > gpu::pipe::kMaxSamples || (t.samples & (t.samples - 1)) || !(caps.sample_counts & t.samples) ||
            t.levels != 1 || (t.target != PipeTexTarget::k2D && t.target != PipeTexTarget::k2DArray) ||
            gpu::pipe::fmt_info(t.fmt).compressed)
            return false;
    }
    const bool fixed = gpusrv::pipe_is_fixed(pc);
    const bool tile = g_tile_tex || !dev->linear_tex || t.samples > 1;
    bytes = (dev->pipe_draw || fixed) && dev->pipe_tex_size && tile ? dev->pipe_tex_size(const_cast<fb::FbDev*>(dev), t) : 0;
    t.driver_layout = bytes != 0;
    if (t.driver_layout && t.samples > 1 && dev->pipe_ms_linearize) {
        // A tiled depth/stencil pair can be smaller than packed linear texels.
        const uint64_t linear = gpu::pipe::linear_offset(t, t.levels, 0);
        if (bytes < linear) bytes = linear;
    }
    if (!bytes && ((fixed && !dev->draw_fixed) || (t.samples > 1 && dev->pipe_draw && !dev->pipe_ms_linear))) return false;
    if (!t.driver_layout) {
        t.row_align = ((dev->pipe_draw && !fixed) || (fixed && dev->draw_fixed) || dev->pipe_raster) ? dev->pipe_tex_row_align : 0;
        bytes = gpu::pipe::linear_offset(t, t.levels, 0);
    }
    // Single-level single-sample 2D depth in the driver's depth/stencil layout
    if (!t.driver_layout && tile && t.levels == 1 && t.depth == 1 && t.samples == 1 &&
        (t.target == PipeTexTarget::k2D || t.target == PipeTexTarget::kRect)) {
        const uint64_t zb = gpusrv::zs_layout_bytes(dev, t.fmt, t.width, t.height,
                                                    t.width * gpu::pipe::fmt_info(t.fmt).bytes);
        t.driver_zs = zb != 0;
        if (zb > bytes) bytes = zb;
        if (t.driver_zs) t.row_align = 0;
    }
    t.serial = ++g_tex_serial;
    return bytes && bytes <= kMaxBoBytes;
}

static uint64_t high_reserve(fb::FbDev* dev, uint64_t bytes, uint64_t align) {
    const uint64_t start = dev->high_start, end = dev->high_end;
    if (!dev->high_write || !dev->high_read || (!dev->pipe_draw && !dev->draw_tris) || dev->hw_lost ||
        start < dev->vram_bytes || !start || end <= start || bytes > UINT32_MAX) return 0;
    if (!g_high_ready) {
        const uint64_t split = start > kFourGiB ? start : end < kFourGiB ? end : kFourGiB;
        if ((start < split && !g_high[0].init(start, split - start)) ||
            (split < end && !g_high[1].init(split, end - split))) return 0;
        g_high_ready = true;
    }
    const uint64_t upper = g_high[1].alloc(bytes, align);
    return upper ? upper : g_high[0].alloc(bytes, align);
}

uint64_t high_take(fb::FbDev* dev, uint64_t bytes) {
    return high_reserve(dev, bytes, 4096);
}

static uint64_t high_alloc(fb::FbDev* dev, uint64_t bytes, uint64_t align = 4096) {
    vram_reap(dev, false);
    uint64_t off = high_reserve(dev, bytes, align);
    if (!off && g_retiring.size()) vram_reap(dev, true), off = high_reserve(dev, bytes, align);
    return off;
}

void gem_create(abi::IoRing& ring, fb::FbDev* dev, DrmClientCtx& cctx, const abi::DrmReq& request, abi::DrmResp& resp) {
    abi::DrmReq req = request;
    const bool is_2d = (req.flags & abi::kGemFlag2d) && !(req.flags & (abi::kGemFlagBuffer | abi::kGemFlagTexture));
    // A host GPU takes every VRAM surface of the display's size for its one back buffer.
    const bool host_2d = is_2d && dev->pipe_2d_host;
    if (is_2d) req.flags &= abi::kGemFlag2d | abi::kGemFlagShm | (host_2d ? 0u : abi::kGemFlagVram);
    const bool pipe_bo = (req.flags & (abi::kGemFlagBuffer | abi::kGemFlagTexture)) != 0u;
    if (dev->hw_lost && (req.flags & abi::kGemFlagBuffer) && (req.flags & abi::kGemFlagShm))
        return void(resp.status = abi::kErrReset);
    const bool shared = (req.flags & abi::kGemFlagBuffer) && (req.flags & abi::kGemFlagShm) && !(req.flags & abi::kGemFlagTexture) &&
                        gpusrv::SharedBufs::offered(dev);
    if (pipe_bo && !shared) req.flags &= ~abi::kGemFlagShm;
    uint32_t w = req.width ? req.width : dev->width, h = req.height ? req.height : dev->height;
    uint32_t bpp = 32, pitch = 0;
    uint64_t bytes = 0;
    uint8_t tex_fmt = 0, mip_levels = 1;
    abi::Fmt2d fmt = abi::Fmt2d::kNative;
    uint32_t mip_rel[abi::kMaxTexLevels - 1]{};
    gpu::pipe::Texture tex;
    auto depth_fmt = gpu::pipe::PipeFmt::kNone;
    uint64_t layout_align = 4096; // of textures and depth in the driver's layout
    resp.status = abi::kErrInval;
    // Uses hint the layout of textures and of the colour and depth buffers clients draw to and flip
    const bool hinted = (req.flags & abi::kGemFlagTexture) ||
                        ((req.flags & (abi::kGemFlagVram | abi::kGemFlagDepth | abi::kGemFlagDepth24S8)) && !pipe_bo &&
                         !is_2d);
    if (hinted && (req.x & ~abi::kTexUseAll)) return;
    if (req.flags & abi::kGemFlagBuffer) {
        bytes = req.width, w = req.width, h = 1, bpp = 8, pitch = req.width;
        if (!bytes || bytes > kMaxBoBytes) return;
    } else if (req.flags & abi::kGemFlagTexture) {
        if (!texture_desc(dev, req, cctx.pipe, tex, bytes) || !(layout_align = gpusrv::layout_align(dev, tex))) return;
        if (tex.driver_zs) depth_fmt = tex.fmt;
        w = tex.width, h = tex.height;
        bpp = gpu::pipe::fmt_info(tex.fmt).bytes * 8u;
        pitch = gpu::pipe::fmt_info(tex.fmt).compressed ? 0u : gpu::pipe::linear_pitch(tex, 0);
    } else if (is_2d) {
        fmt = static_cast<abi::Fmt2d>(req.fmt);
        if (!gpu::fmt2d_valid(fmt) || !req.width || !req.height || w > abi::kMaxTexDim || h > abi::kMaxTexDim) return;
        const gpu::Fmt2dInfo& f = gpu::fmt2d(fmt);
        // every renderer takes rows of 256 bytes (or pipe_tex_row_align for pipe_raster), the CPU words (24-bit pixels: a multiple of both)
        const uint32_t row_align = dev->pipe_draw ? 256u : (dev->pipe_raster && dev->pipe_tex_row_align > 8u ? dev->pipe_tex_row_align : 8u);
        const uint32_t unit = row_align * (f.bpp == 24u ? 3u : 1u);
        pitch = req.pitch ? req.pitch : (static_cast<uint32_t>(f.row_bytes(w)) + unit - 1u) / unit * unit;
        bpp = f.bpp, bytes = uint64_t{pitch} * h;
        if (pitch < f.row_bytes(w) || pitch % f.bytes() || bytes > kMaxBoBytes) return;
    } else {
        tex_fmt = (req.flags & abi::kGemFlagFmtRgb565)   ? 1u
                : (req.flags & abi::kGemFlagFmtArgb4444) ? 2u
                : (req.flags & abi::kGemFlagFmtArgb1555) ? 3u : 0u;
        const bool is_z24s8 = (req.flags & abi::kGemFlagDepth24S8) != 0u;
        const auto by_fmt = static_cast<abi::Fmt2d>(req.fmt); // colour buffers of the screen's formats
        if (req.fmt && ((req.flags & (abi::kGemFlagDepth | abi::kGemFlagDepth24S8)) || !gpu::fmt_depth(by_fmt)))
            return;
        if (req.fmt) tex_fmt = legacy_tex_fmt(by_fmt);
        bpp = req.fmt ? gpu::fmt2d(by_fmt).bpp
                      : req.bpp ? req.bpp : (is_z24s8 ? 32u : (((req.flags & abi::kGemFlagDepth) || tex_fmt != 0u) ? 16u : 32u));
        if ((bpp != 8u && bpp != 16u && bpp != 24u && bpp != 32u) || (!req.fmt && bpp != 16u && bpp != 32u) || w == 0 || h == 0 ||
            w > abi::kMaxTexDim || h > abi::kMaxTexDim)
            return;
        uint64_t pitch64 = (w == dev->width && bpp == dev->bpp && (req.flags & abi::kGemFlagMipmap) == 0u)
                             ? uint64_t{dev->pitch} : uint64_t{w} * (bpp / 8u);
        const bool is_depth_bo = (req.flags & (abi::kGemFlagDepth | abi::kGemFlagDepth24S8)) != 0u;
        if (!is_depth_bo && (req.flags & abi::kGemFlagVram) != 0u && dev->tex_pitch_align > 1u) {
            const uint64_t align = uint64_t{dev->tex_pitch_align};
            pitch64 = (pitch64 + align - 1u) & ~(align - 1u);
        }
        bytes = pitch64 * h;
        // Give render targets the complete last tile row without changing
        // their logical dimensions or the layout of ordinary textures.
        if (dev->target_row_align > 1 && hinted && !is_depth_bo && (req.x & abi::kTexUseTarget) &&
            !(req.flags & abi::kGemFlagMipmap)) {
            const uint64_t mask = dev->target_row_align - 1u;
            bytes = pitch64 * ((h + mask) & ~mask);
        }
        // Full chain to 1x1 (GL floor rule); levels start 32-byte aligned
        if ((req.flags & abi::kGemFlagMipmap) != 0u) {
            uint32_t mw = w, mh = h;
            for (uint32_t l = 1u; mw > 1u || mh > 1u; ++l) {
                mw = mw > 1u ? mw >> 1 : 1u, mh = mh > 1u ? mh >> 1 : 1u;
                bytes = (bytes + 31u) & ~uint64_t{31};
                mip_rel[l - 1u] = static_cast<uint32_t>(bytes);
                bytes += uint64_t{mw} * mh * (bpp / 8u);
                mip_levels = static_cast<uint8_t>(l + 1u);
            }
        }
        pitch = static_cast<uint32_t>(pitch64);
        if (is_depth_bo && !(req.flags & abi::kGemFlagMipmap)) {
            depth_fmt = is_z24s8 ? gpu::pipe::PipeFmt::kZ24UnormS8Uint : gpu::pipe::PipeFmt::kZ16Unorm;
            // GL allocates the window depth buffer before negotiating fixed-function capabilities.
            const uint64_t zb = dev->draw_fixed && dev->pipe_zs_size ? dev->pipe_zs_size(dev, depth_fmt, w, h, pitch)
                : gpusrv::zs_layout_bytes(dev, depth_fmt, w, h, pitch, cctx.pipe);
            if (zb > bytes) bytes = zb;
            if (zb && !(layout_align = gpusrv::zs_layout_align(dev, depth_fmt, w, h, pitch))) return;
        }
        if (bytes > kMaxBoBytes) return;
        if (!is_depth_bo)
            fmt = req.fmt ? by_fmt
                : bpp == 32u ? ((req.flags & abi::kGemFlagScanout) ? (dev->bpp == 32u && gpu::fmt2d_color(dev->fmt) != gpu::pipe::PipeFmt::kNone ? dev->fmt : abi::Fmt2d::kXrgb8888) : abi::Fmt2d::kArgb8888)
                : tex_fmt == 2u ? abi::Fmt2d::kArgb4444 : tex_fmt == 3u ? abi::Fmt2d::kArgb1555 : abi::Fmt2d::kRgb565;
    }
    fb::ColorSurf color;
    size_t slot = g_gem_bos.size();
    size_t owned_bos = 0;
    for (size_t i = 0; i < g_gem_bos.size(); ++i) {
        if (!g_gem_bos[i].used) { if (slot == g_gem_bos.size()) slot = i; }
        else if (g_gem_bos[i].owner == cctx.file) ++owned_bos;
    }
    resp.status = abi::kErrNoMem;
    constexpr size_t kMaxClientBos = 4096u;
    if (owned_bos >= kMaxClientBos || (slot == g_gem_bos.size() && !g_gem_bos.push(GemBo{})) || !g_gem_index.reserve_one()) return;

    GemBo bo{};
    bo.used = true, bo.owner = cctx.file, bo.flags = req.flags & ~abi::kGemFlagScanout;
    bo.width = w, bo.height = h, bo.pitch = pitch, bo.bpp = bpp, bo.size = static_cast<uint32_t>(bytes);
    bo.tex_fmt = tex_fmt, bo.fmt = fmt, bo.mip_levels = mip_levels, bo.tex = tex, bo.use = hinted ? req.x : 0u;
    for (uint32_t k = 0; k + 1u < mip_levels; ++k) bo.mip_rel[k] = mip_rel[k];
    const uint64_t aligned = (bytes + 4095u) & ~uint64_t{4095};
    // Fixed-function cards sample their own VRAM, the server reads vertices and indices.
    const bool fixed = pipe_bo && gpusrv::pipe_is_fixed(cctx.pipe);
    const bool cpu_buf = (fixed || dev->pipe_buf_sys) && (req.flags & abi::kGemFlagBuffer);
    // A host-addressed raster driver can fetch linear buffers and render
    // into resident attachments. Keep sample-only textures close to the
    // interpreter when the driver implements only a subset of samplers.
    const bool raster_bo = dev->pipe_raster && ((req.flags & abi::kGemFlagBuffer) ||
        ((req.flags & abi::kGemFlagTexture) &&
         (dev->pipe_tex_sys ||
          (tex.samples == 1 &&
           ((req.x & (abi::kTexUseTarget | abi::kTexUseDepth | abi::kTexUseStorage)) ||
            (req.flags & abi::kGemFlagVram))))));
    const BoHome home = cpu_buf ? BoHome::kSystem : bo_home(req.flags, dev->pipe_draw || fixed || raster_bo, host_2d);
    const bool want_vram = home == BoHome::kVram;
    const bool high_texture = want_vram && (req.flags & abi::kGemFlagTexture) &&
        !(req.flags & (abi::kGemFlagBuffer | abi::kGemFlagScanout | abi::kGemFlag2d | abi::kGemFlagShm)) &&
        !(req.x & (abi::kTexUseDepth | abi::kTexUseScanout)) && tex.samples == 1 &&
        gpu::pipe::fmt_info(tex.fmt).kind != gpu::pipe::kDepth && (!tex.driver_layout || (fixed && dev->draw_tris));
    // A render-only fixed-function card builds what it samples from system memory: those textures go there first
    const bool sys_texture = high_texture && fixed && dev->draw_tris && dev->pipe_tex_sys && !(req.x & abi::kTexUseTarget);
    uint64_t sys_off = 0;
    // A shader or blit can fall back to software even for sampled-only
    // textures. Prefer CPU-visible VRAM on hybrid drivers, then spill to
    // the high heap if the aperture cannot hold the allocation.
    uint64_t visible = 0;
    const bool hybrid = dev->pipe_draw_supported && dev->high_write && dev->high_read;
    if (shared) {
        gpusrv::SharedBuf s;
        vram_reap(dev, false);
        int32_t r = g_shared.create(ring, dev, cctx.client_pid, bytes, s);
        if (r == abi::kErrNoMem && g_retiring.size()) vram_reap(dev, true), r = g_shared.create(ring, dev, cctx.client_pid, bytes, s);
        if (r) return void(resp.status = r);
        bo.shared = true, bo.shm_id = s.shm_id, bo.alloc = bo.vram_off = s.off, bo.alloc_sz = s.bytes;
        bo.in_vram = bo.sys = s.off != 0;
        bo.pixels = reinterpret_cast<volatile uint32_t*>(s.cpu);
    } else if (uint8_t* cpu = nullptr; sys_texture && sys_take(ring, dev, aligned, sys_off, cpu) &&
                                       (!(sys_off & (layout_align - 1u)) || (dev->hw_sys_give(dev, sys_off), false))) {
        bo.in_vram = bo.sys = true, bo.alloc = bo.vram_off = sys_off, bo.alloc_sz = aligned;
        bo.pixels = reinterpret_cast<volatile uint32_t*>(cpu);
    } else if (high_texture && hybrid && !dev->scanout_dma && gpusrv::vram_alloc(dev, aligned, visible, layout_align)) {
        bo.in_vram = true, bo.alloc = bo.vram_off = visible, bo.alloc_sz = aligned;
        bo.pixels = dev->pixels + visible / 4u;
        gpusrv::vram_zero(dev, visible, aligned);
    } else if (const uint64_t addr = high_texture ? high_alloc(dev, aligned, layout_align) : 0) {
        if (!dev->high_write(dev, addr, nullptr, static_cast<uint32_t>(aligned))) {
            gpu_release(dev, addr, aligned, false, 0);
            resp.status = abi::kErrIo;
            return;
        }
        bo.high = bo.in_vram = true;
        bo.alloc = bo.vram_off = addr;
        bo.alloc_sz = aligned;
    } else if (home != BoHome::kShm) {
        uint64_t off = 0, va = 0;
        bool front_taken = false;
        const bool depth = hinted && !pipe_bo && (req.flags & (abi::kGemFlagDepth | abi::kGemFlagDepth24S8));
        const bool plain_color = want_vram && hinted && fmt != abi::Fmt2d::kNative && mip_levels == 1;
        const bool gpu_only = (req.flags & abi::kGemFlagTexture) || (hinted && req.x & (abi::kTexUseTarget | abi::kTexUseDepth));
        const auto warn_full = [&](uint64_t n) {
            static bool warned = false;
            if (!warned) warned = true, warn_bo_alloc(ring, "VRAM full, BO in system memory:", n);
        };
        const auto place_color = [&] {
            bo.in_vram = true, bo.alloc = bo.vram_off = color.vram_off = off, bo.alloc_sz = (color.bytes + 4095u) & ~uint64_t{4095};
            bo.color = color, bo.pitch = color.pitch, bo.size = static_cast<uint32_t>(color.bytes);
        };
        const bool screen_fmt = dev->bpp == 32u ? bo.bpp == 32u : gpu::fmt2d_same_layout(fmt, dev->fmt);
        const bool flippable = !pipe_bo && screen_fmt && bytes >= dev->fb_bytes; // may become the scanout
        // Reserved scanout memory consists of whole, tile-padded frames.
        // Keep the original console separate from the drawing buffers.
        const bool spare = dev->scanout_dma && flippable && plain_color && !depth &&
                           (bo.use & abi::kTexUseScanout) && pitch == dev->pitch && w == dev->width && h == dev->height &&
                           aligned <= dev->scanout_span && can_access_scanout(cctx.client_pid, cctx.client_uid);
        const uint64_t allocation = spare ? dev->scanout_span : aligned;
        auto take_extra = [&] {
            if (!spare || !dev->hw_scanout_frame) return false;
            for (unsigned i = 0; i < 2; ++i) {
                if (dev->scanout_extra[i]) continue;
                if (!dev->hw_scanout_frame(dev, i, true)) return false;
                off = dev->fb_bytes + (dev->scanout_count + i) * dev->scanout_span;
                return true;
            }
            return false;
        };
        for (const GemBo& o : g_gem_bos) front_taken |= o.used && o.in_vram && !o.alloc_sz;
        // the driver's placement replaces the heap for its kinds: at its offset, or system memory
        const bool tex_layout = pipe_bo && tex.driver_layout && (dev->bo_place_kinds >> static_cast<uint32_t>(fb::BoKind::kTexLayout) & 1u);
        const fb::BoKind kind = depth ? fb::BoKind::kDepth : plain_color ? fb::BoKind::kColor
                              : !(req.flags & abi::kGemFlagTexture) ? fb::BoKind::kLinear
                              : tex_layout ? fb::BoKind::kTexLayout : fb::BoKind::kTexture;
        const bool heap = !dev->hw_bo_place || !(dev->bo_place_kinds >> static_cast<uint32_t>(kind) & 1u);
        const bool keyed = kind == fb::BoKind::kTexLayout;
        const auto with_layout = [&](uint64_t a) { return layout_align > 4096u && layout_align > a ? layout_align : a; };
        bool asked = false;
        const auto color_align = [&] {
            return color.shows && dev->scanout_align > color.align ? dev->scanout_align : color.align > 4096u ? color.align : 4096u;
        };
        const auto place = [&](const fb::ColorSurf* c) {
            if (heap || asked || !want_vram || (dev->scanout_dma && !spare) || !g_placed.reserve(g_placed.size() + 1)) return false;
            asked = true;
            fb::BoPlace q;
            q.kind = c && !depth ? fb::BoKind::kColor : kind, q.tex = keyed ? &tex : nullptr;
            q.width = w, q.height = h, q.pitch = c ? c->pitch : pitch, q.use = bo.use, q.scanout = flippable, q.color = c;
            q.bytes = c ? (c->bytes + 4095u) & ~uint64_t{4095} : allocation;
            q.align = c ? color_align() : with_layout(flippable ? dev->scanout_align : 4096u);
            if (!dev->hw_bo_place(dev, q, off)) return false;
            if (off % q.align || off > kMaxBoBytes) {
                if (dev->hw_bo_unplace) dev->hw_bo_unplace(dev, off, q.bytes);
                return false;
            }
            (void)g_placed.push({off, q.bytes, keyed});
            bo.keyed = keyed;
            return true;
        };
        // zs_high: depth/stencil from the GPU-only heap, after the driver's placement
        const bool zs = depth || (pipe_bo && (req.flags & abi::kGemFlagTexture) && gpu::pipe::fmt_info(tex.fmt).kind == gpu::pipe::kDepth);
        const bool zs_high = dev->zs_high && want_vram && zs && tex.samples <= 1 && !dev->scanout_dma &&
                             !(req.flags & (abi::kGemFlagBuffer | abi::kGemFlagScanout | abi::kGemFlagShm));
        const bool zs_placed = zs_high && !heap && place(nullptr);
        const uint64_t zs_addr = zs_high && !zs_placed ? high_alloc(dev, aligned, layout_align) : 0;
        if (zs_addr && !dev->high_write(dev, zs_addr, nullptr, static_cast<uint32_t>(aligned))) {
            gpu_release(dev, zs_addr, aligned, false, 0);
            resp.status = abi::kErrIo;
            return;
        }
        const auto vram_take_color = [&] {
            return heap ? gpusrv::vram_alloc(dev, (color.bytes + 4095u) & ~uint64_t{4095}, off, color_align()) : place(&color);
        };
        if (zs_addr) {
            bo.high = bo.in_vram = true;
            bo.alloc = bo.vram_off = zs_addr, bo.alloc_sz = aligned;
        } else if (!dev->scanout_dma && (req.flags & abi::kGemFlagScanout) && !front_taken && bytes <= dev->fb_bytes && dev->pixels &&
            gpu::fmt2d_same_layout(fmt, dev->fmt) &&
            can_access_scanout(cctx.client_pid, cctx.client_uid)) {
            bo.in_vram = true, bo.vram_off = 0; // aliases the boot scanout, not heap-owned
            bo.flags |= abi::kGemFlagScanout, resp.caps |= abi::kDrmCapBoScanout;
        } else if (plain_color && color_layout(dev, fmt, w, h, req.x, color) && vram_take_color()) {
            place_color();
            gpusrv::vram_zero(dev, off, bo.alloc_sz);
        } else if (want_vram && (!dev->scanout_dma || spare) &&
                   (heap ? gpusrv::vram_alloc(dev, allocation, off, with_layout(flippable ? dev->scanout_align : 4096u)) || take_extra()
                         : zs_placed || place(nullptr))) {
            bo.in_vram = true, bo.alloc = off, bo.alloc_sz = allocation, bo.vram_off = off;
            if (is_2d) bo.flags |= abi::kGemFlagVram;
            // No data from the previous owner; drivers may also round reads up within the 4 KiB allocation.
            if (!bo.keyed) gpusrv::vram_zero(dev, off, allocation); // a placed texture comes back cleared
        } else if (plain_color && !(req.flags & abi::kGemFlagScanout) && color_sys_take(ring, dev, fmt, w, h, req.x, color, off)) {
            place_color(), bo.sys = true, warn_full(bo.alloc_sz);
        } else if (uint8_t* cpu = nullptr; want_vram && (pipe_bo || depth || (plain_color && !(req.flags & abi::kGemFlagScanout))) &&
                   sys_take(ring, dev, aligned, off, cpu) && (!(off & (layout_align - 1u)) || (dev->hw_sys_give(dev, off), false))) {
            warn_full(aligned);
            bo.in_vram = bo.sys = true, bo.alloc = bo.vram_off = off, bo.alloc_sz = aligned;
            bo.pixels = reinterpret_cast<volatile uint32_t*>(cpu);
        } else if (!(req.flags & abi::kGemFlagScanout) && !((req.flags & abi::kGemFlagTexture) && fixed) && !(gpu_only && dev->pipe_tex_vram) &&
                   !(high_texture && dev->high_write) &&
                   slab_alloc(ring, aligned, va)) {
            if (want_vram && (!dev->scanout_dma || spare)) warn_full(aligned);
            bo.flags &= ~abi::kGemFlagVram;
            bo.alloc = va, bo.alloc_sz = aligned;
            bo.pixels = reinterpret_cast<volatile uint32_t*>(static_cast<uintptr_t>(va));
            if (aligned < kPoolMinBytes) // new mappings are zero
                for (uint64_t i = 0; i < aligned / 4; ++i) bo.pixels[i] = 0;
        } else {
            static bool warned = false;
            if (!warned) warned = true, warn_bo_alloc(ring, "BO allocation failed:", aligned);
            return;
        }
        if (bo.in_vram && !bo.sys && !bo.high && !bo.keyed && !bo.color.tiling) {
            bo.pixels = dev->pixels + bo.vram_off / 4u;
        }
    } else {
        // SHM-backed zero-copy CPU-mappable BO (one page)
        if (bytes > 4096u) return;
        const int32_t sid = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kShmCreate, cctx.client_pid, 0, 4096, 0, 201));
        char* va = (sid > 0) ? map_client_shm(ring, static_cast<uint32_t>(sid), cctx.client_pid) : nullptr;
        if (!va) {
            if (sid > 0) (void)usr::ring_call(ring, usr::make_sqe(abi::OpCode::kShmUnmap, static_cast<uint32_t>(sid), 0, 0, 0, 201));
            return;
        }
        for (size_t i = 0; i < 4096u; ++i) va[i] = 0;
        bo.flags |= abi::kGemFlagShm;
        bo.shm_id = static_cast<uint32_t>(sid);
        allow_client_shm(cctx, bo.shm_id);
        bo.pixels = reinterpret_cast<volatile uint32_t*>(va);
    }
    if (dev->init_metadata && bo.in_vram && !bo.sys && !bo.high && !bo.keyed && bo.alloc_sz) {
        if (depth_fmt != gpu::pipe::PipeFmt::kNone || bo.color.tiling)
            dev->init_metadata(dev, bo.vram_off, bo.size, bo.width, bo.height, depth_fmt, bo.color);
    }
    bo.handle = g_next_gem_handle++;
    (void)g_gem_index.put(bo.handle, slot); // room reserved above
    g_gem_bos[slot] = bo;
    bo_account(bo, true);
    resp.status = 0;
    resp.handle = bo.handle, resp.width = bo.width, resp.height = bo.height, resp.pitch = bo.pitch, resp.bpp = bo.bpp;
    resp.size = bo.size, resp.shm_id = bo.shm_id;
    bo_residency(bo, resp);
}

int32_t gem_close(abi::IoRing& ring, fb::FbDev* dev, gpusrv::FileId file, uint32_t handle, bool release_all) {
    if (GemBo* b = gem_find(handle)) {
        GemBo& bo = *b;
        if (!bo_accessible(bo, file)) return abi::kErrPerm;
        if (bo.owner_alive && bo.owner == file) {
            if (release_all || bo.owner_refs <= 1u) {
                bo.owner_refs = 0u;
                bo.owner_alive = false;
            } else {
                --bo.owner_refs;
            }
        } else {
            for (uint8_t i = 0; i < bo.importer_count; ++i) {
                if (bo.importers[i] == file) {
                    if (!release_all && bo.importer_refs[i] > 1u) {
                        --bo.importer_refs[i];
                    } else {
                        --bo.importer_count;
                        bo.importers[i] = bo.importers[bo.importer_count];
                        bo.importer_refs[i] = bo.importer_refs[bo.importer_count];
                        bo.importers[bo.importer_count] = {};
                        bo.importer_refs[bo.importer_count] = 0u;
                    }
                    break;
                }
            }
        }
        // Keep VRAM/SHM alive while any importer or owner still holds a reference.
        if (bo.owner_alive || bo.importer_count != 0u) return 0;
        if (g_active_crtc_handle == handle) {
            g_active_crtc_handle = abi::kDrmHandleScanout;
            if (DrmClientCtx* c = find_drm_file(file)) c->shown = abi::kDrmHandleScanout;
            if (bo.in_vram) (void)set_scanout(dev, 0u, false);
        }
        crtc_unbind_bo(dev, handle);
        // The GPU may still read or write the range; it is reused only once idle.
        const uint64_t vbytes = bo.alloc_sz ? bo.alloc_sz : bo.size;
        bool deferred = false;
        if (bo.in_vram && bo.alloc_sz && (dev->hw_lost || (dev->hw_fence && dev->hw_fence_passed)))
            if (const uint64_t token = dev->hw_lost ? gpusrv::kHeldToken : dev->hw_fence(dev))
                deferred = g_retiring.push({bo.alloc, bo.alloc_sz, token, bo.vram_off, bo.sys, bo.shared ? bo.shm_id : 0u, bo.keyed});
        const bool kept = !deferred && bo.in_vram && dev->hw_lost; // no memory to hold it: stays taken
        if (kept) {
        } else if (!deferred && bo.keyed) {
            gpusrv::gpu_wait_idle(dev); // hw_bo_unplace frees the texture, not a range
        } else if (!deferred && bo.in_vram && dev->hw_vram_retire) {
            dev->hw_vram_retire(dev, bo.vram_off, vbytes);
        } else if (!deferred && bo.in_vram) {
            gpusrv::gpu_wait_idle(dev);
            if (dev->hw_vram_free) dev->hw_vram_free(dev, bo.vram_off, vbytes);
        }
        if (!bo.high && !bo.keyed && dev->pipe_discard_host) dev->pipe_discard_host(dev, reinterpret_cast<uintptr_t>(bo.pixels), bo.size);
        if (bo.is_kmap && bo.pixels)
            usr::ring_call(ring, usr::make_sqe(abi::OpCode::kUnmap, 0, reinterpret_cast<uintptr_t>(bo.pixels),
                                               (bo.size + 4095u) & ~4095u, 0, 203));
        if (bo.alloc_sz && !deferred && !kept) {
            if (bo.in_vram || bo.shared) gpu_release(dev, bo.alloc, bo.alloc_sz, bo.sys, bo.shared ? bo.shm_id : 0u, bo.keyed);
            else slab_free(ring, bo.alloc, bo.alloc_sz);
        }
        const uint32_t single_shm = (!bo.shared && bo.shm_id != 0u) ? bo.shm_id : 0u;
        const gpusrv::FileId owner_file = bo.owner;
        bo_account(bo, false);
        g_gem_index.erase(handle);
        bo = GemBo{};
        if (single_shm != 0u) {
            unmap_client_shm_id(ring, single_shm);
            if (DrmClientCtx* c = find_drm_file(owner_file)) {
                const size_t idx = shm_lower(c->allowed_shms, single_shm);
                if (idx < c->allowed_shms.size() && c->allowed_shms[idx] == single_shm) {
                    for (size_t k = idx + 1; k < c->allowed_shms.size(); ++k) c->allowed_shms[k - 1] = c->allowed_shms[k];
                    c->allowed_shms.pop();
                }
            }
        }
        gpusrv::pipe_bo_invalidated();
        return 0;
    }
    return abi::kErrNoEnt;
}

// The client that showed a surface last has gone: back to what the one before it showed.
void show_previous(fb::FbDev* dev) {
    const DrmClientCtx* last = nullptr;
    for (const DrmClientCtx* c : g_drm_clients)
        if (c->shown_turn != 0u && (!last || c->shown_turn > last->shown_turn)) last = c;
    SurfaceView s{};
    if (!last || !resolve_surface(dev, last->shown, &s, last->file, nullptr, true)) return;
    g_shown_turn = last->shown_turn;
    if (s.color.tiling ? show(dev, s, false) : s.is_vram && set_scanout(dev, s.vram_off, false)) g_active_crtc_handle = last->shown;
}

bool process_lives(abi::IoRing& ring, uint32_t pid) {
    char path[32] = "/proc/";
    size_t n = usr::append_uint(path, 6, pid);
    for (const char* c = "/status"; *c; ++c) path[n++] = *c;
    const int32_t fd = usr::p9_open(ring, path, 0);
    if (fd >= 0) usr::ring_call(ring, usr::make_sqe(abi::OpCode::kClose, static_cast<uint32_t>(fd), 0, 0, 0, 109));
    return fd >= 0;
}

void reply(abi::IoRing& ring, uint32_t req_id, int32_t code) {
    usr::ring_call(ring, usr::make_sqe(abi::OpCode::kIpcReply, req_id, 0, 0, static_cast<uint32_t>(code), 105));
}

// The end of a command stream with kCsSubmitLosses: work lost since the sum the client knows fails it
int32_t cs_status(const DrmClientCtx& c, int32_t status) {
    return status != gpusrv::kPipeMore && c.cs_check_losses && c.losses.total() != c.cs_known_losses ? abi::kErrReset : status;
}

// The last descriptor of a file went, maybe in another process than the opener
void close_drm_file(abi::IoRing& ring, fb::FbDev* dev, gpusrv::FileId file) {
    size_t at = 0;
    while (at < g_drm_clients.size() && !(g_drm_clients[at]->file == file)) ++at;
    if (at == g_drm_clients.size()) return;
    DrmClientCtx* c = g_drm_clients[at];
    if (dev && dev->video) dev->video->release(c);
    for (size_t i = 0; i < g_gem_bos.size(); ++i)
        if (g_gem_bos[i].used && bo_accessible(g_gem_bos[i], file)) gem_close(ring, dev, file, g_gem_bos[i].handle, true);
    if (c->pipe) gpusrv::pipe_client_destroy(dev, c->pipe);
    const bool shows = c->shown_turn != 0u && c->shown_turn == g_shown_turn;
    g_work.forget(c->losses), g_pace.forget(c->pace);
    if (c->cs_busy) reply(ring, c->cs_req, abi::kErrInval); // its process may live on
    for (const abi::IpcMsg& m : c->waiting) {
        if ((m.reserved & abi::kIpcFlagPassFd) != 0 && m.file_offset != 0xFFFFFFFFull)
            (void)usr::ring_call(ring, usr::make_sqe(abi::OpCode::kClose, static_cast<uint32_t>(m.file_offset), 0, 0, 0, 109));
        reply(ring, m.req_id, abi::kErrInval);
    }
    const uint32_t pid = c->client_pid;
    if (c->losses.guilty) // the process keeps them for its other and later files
        g_offenders.keep(pid, g_offenders.guilty(pid) + c->losses.guilty, [&](uint32_t p) { return process_lives(ring, p); });
    g_drm_clients[at] = g_drm_clients.back(), g_drm_clients.pop();
    if (shows) show_previous(dev);
    // what a process has as a DRM client goes with its last file
    if (!has_drm_file(pid)) {
        if (g_drm_master_pid == pid) g_drm_master_pid = 0u;
        release_client_shms(ring, pid);
    }
    for (uint32_t u : c->users)
        if (!has_drm_file(u)) release_client_shms(ring, u);
    usr::destroy(c);
    if (g_drm_clients.size() == 0u && g_fb_writers.size() == 0u && dev && dev->hw_last_client) dev->hw_last_client(dev);
}

// The first present of a buffer in system memory by a file: the server's CPU copy reaches the card
static void note_cpu_client(fb::FbDev* dev, DrmClientCtx& c, const SurfaceView& s) {
    if (s.is_vram || c.cpu_client) return;
    c.cpu_client = true;
    if (dev->hw_cpu_client) dev->hw_cpu_client(dev);
}

static bool valid_scanout_rect(const fb::FbDev* dev, const SurfaceView& s, uint32_t x, uint32_t y,
                               uint32_t mw, uint32_t mh, uint32_t& spitch, uint32_t& vram_off) {
    if (!s.is_vram || s.color.tiling || !valid_surface_bounds(dev, s)) return false;
    if (mw == 0u || mh == 0u || x >= s.width || y >= s.height || mw > s.width - x || mh > s.height - y) return false;
    const uint32_t bpp_bytes = s.bpp >= 8u ? s.bpp / 8u : 4u;
    const uint64_t pitch64 = uint64_t{s.stride} * bpp_bytes;
    if (pitch64 == 0u || pitch64 > UINT32_MAX) return false;
    const uint64_t rel_start = uint64_t{y} * pitch64 + uint64_t{x} * bpp_bytes;
    const uint64_t span = uint64_t{mh - 1u} * pitch64 + uint64_t{mw} * bpp_bytes;
    if (rel_start > s.size || span > s.size - rel_start) return false;
    const uint64_t off64 = uint64_t{s.vram_off} + rel_start;
    const uint64_t vt = vram_total(dev);
    if (off64 > UINT32_MAX || off64 > vt || span > vt - off64) return false;
    spitch = static_cast<uint32_t>(pitch64);
    vram_off = static_cast<uint32_t>(off64);
    return true;
}

void handle_drm_req(abi::IoRing& ring, fb::FbDev* dev, DrmClientCtx& cctx, const char* buf, size_t len, int32_t pass_fd) {
    struct PassFdGuard {
        abi::IoRing& ring;
        int32_t fd;
        ~PassFdGuard() {
            if (fd >= 0)
                (void)usr::ring_call(ring, usr::make_sqe(abi::OpCode::kClose, static_cast<uint32_t>(fd), 0, 0, 0, 109));
        }
        int32_t release() {
            const int32_t f = fd;
            fd = -1;
            return f;
        }
    } pass_guard{ring, pass_fd};
    abi::DrmResp resp{};
    resp.status = abi::kErrInval;
    cctx.reply_pass_fd = -1;
    if (!dev || !buf || len < sizeof(abi::DrmReq)) {
        cctx.last_resp = resp;
        return;
    }
    abi::DrmReq req{};
    auto* dst_b = reinterpret_cast<uint8_t*>(&req);
    for (size_t i = 0; i < sizeof(req); ++i) dst_b[i] = static_cast<uint8_t>(buf[i]);

    resp.op = req.op;
    resp.width = dev->width;
    resp.height = dev->height;
    resp.pitch = dev->pitch;
    resp.bpp = dev->bpp;
    resp.caps = abi::kDrmCapDumbBuffer | abi::kDrmCapVramBo | abi::kDrmCapPageFlip | abi::kDrmCap2dAccel |
                (dev->hw_set_scanout ? abi::kDrmCapHwScanout : 0u) |
                (dev->scanout_dma && dev->pipe_raster_present ? abi::kDrmCapPrivateWindow : 0u) |
                (mailbox_supported(dev) ? abi::kDrmCapMailbox | abi::kDrmCapCsPrevious : 0u) |
                ((dev->hw_flip_fenced || dev->hw_queue_scanout || dev->color_queue) ? abi::kDrmCapBufferedFlip : 0u) |
                (dev->hw_3d_accel ? abi::kDrmCap3dAccel : 0u) |
                (dev->hw_stencil  ? abi::kDrmCapStencil : 0u) |
                (dev->hw_depth24  ? abi::kDrmCapDepth24 : 0u) |
                ((dev->pipe_draw || gpusrv::g_sw_backend.draw) ? abi::kDrmCapPipe : 0u) |
                ((dev->pipe_draw || dev->pipe_raster) ? abi::kDrmCapPipeHw : 0u) | abi::kDrmCapComposite |
                (dev->pipe_draw && dev->pipe_2d_pitch ? abi::kDrmCapCompositeHw : 0u) |
                (gpusrv::SharedBufs::offered(dev) ? abi::kDrmCapShmBuffer : 0u) |
                ((dev->scanout_y_align || (has_color_layout(dev) && g_tile_scanout)) ? abi::kDrmCapTileScanout : 0u) |
                (dev->rgb_to_yuv ? abi::kDrmCapRgbToYuv : 0u) |
                (dev->video ? video_caps(*dev->video) : 0u) |
                (dev->hw_set_mode ? abi::kDrmCapModeset : 0u) |
                (crtc_count(dev) > 1u ? abi::kDrmCapMultiCrtc : 0u) |
                (dev->hw_venus ? abi::kDrmCapVenus : 0u);
    const char* dname = dev->name ? dev->name : "none";
    for (size_t i = 0; i < sizeof(resp.driver) - 1 && dname[i] != '\0'; ++i) resp.driver[i] = dname[i];

    const WorkScope scope(dev, cctx.losses);
    const auto op = static_cast<abi::DrmOp>(req.op);
    // A query reads the client's GPU timeline, without touching scanout.
    // Draining both mailbox slots here makes stream reuse wait for vblank.
    const bool query = op == abi::DrmOp::kPipeQuery && g_flip.client == &cctx && dev->scanout_mailbox;
    const bool submit_video = op == abi::DrmOp::kH264Submit || op == abi::DrmOp::kHevcSubmit ||
                              op == abi::DrmOp::kAv1Submit || op == abi::DrmOp::kJpegSubmit ||
                              op == abi::DrmOp::kMpeg2Submit || op == abi::DrmOp::kMpeg4Submit ||
                              op == abi::DrmOp::kVc1Submit;
    if (op != abi::DrmOp::kCsSubmit && !query && !submit_video && op != abi::DrmOp::kH264Encode &&
        (op != abi::DrmOp::kVideoReceive || (req.flags & (abi::kVideoXrgb | abi::kVideoDisplay))))
        finish_flip(dev);
    // Requests on this file wait behind all continuations. Keep both
    // results when a client queued presentation behind an unread flush.
    if (op == abi::DrmOp::kCsSubmit && (req.flags & abi::kCsSubmitPrevious))
        resp.vram_off = static_cast<uint32_t>(cctx.last_resp.op == req.op ? cctx.last_resp.status : abi::kErrInval);
    if (op == abi::DrmOp::kCsSubmit && cctx.flip_error) {
        resp.status = cctx.flip_error;
        cctx.flip_error = 0;
        cctx.last_resp = resp;
        return;
    }
    if (op == abi::DrmOp::kGetResources) {
        resp.status = 0;
        resp.handle = g_active_crtc_handle;
        resp.shm_id = static_cast<uint32_t>(dev->fmt);
        resp.size = static_cast<uint32_t>(vram_total(dev));
        resp.vram_off = static_cast<uint32_t>(gpusrv::SharedBufs::client_limit(dev) >> 20);
        resp.fence_seq = g_drm_fence_seq;
    } else if (op == abi::DrmOp::kH264Encode) {
        const auto* enc = dev->encoder;
        if (!enc || !enc->encode) resp.status = abi::kErrNotImpl;
        else if (req.flags || req.fmt != uint32_t(abi::VideoFormat::NV12)) resp.status = abi::kErrInval;
        else if (!req.cs_shm_id && !req.cs_bytes && !req.width && !req.height) {
            resp.handle = enc->height_align;
            resp.status = 0;
        } else if (file_lost(dev, cctx)) {
            resp.status = abi::kErrReset;
        } else if (auto* data = client_data(ring, cctx, req, req.cs_bytes, resp.status)) {
            resp.status = enc->submit(data, req.cs_bytes, req.width, req.height, req.x, resp.size);
        }
    } else if (op == abi::DrmOp::kRgbToYuv) {
        resp.status = file_lost(dev, cctx) ? abi::kErrReset : convert_rgb(dev, cctx, req, resp);
    } else if (submit_video) {
        const uint32_t allowed_flags =
            op == abi::DrmOp::kHevcSubmit ? abi::kVideoAllowP010 :
            op == abi::DrmOp::kAv1Submit ? (abi::kVideoAllowP010 | abi::kVideoAllowMono) : 0u;
        if (!dev->video) resp.status = abi::kErrNotImpl;
        else if (req.flags & ~allowed_flags) resp.status = abi::kErrInval;
        else if (!req.cs_shm_id && !req.cs_bytes) {
            const unsigned slots =
                op == abi::DrmOp::kJpegSubmit ? dev->video->jpeg_slots :
                op == abi::DrmOp::kHevcSubmit ? dev->video->hevc_slots :
                op == abi::DrmOp::kAv1Submit ? dev->video->av1_slots :
                op == abi::DrmOp::kMpeg2Submit ? dev->video->mpeg2_slots :
                op == abi::DrmOp::kMpeg4Submit ? dev->video->mpeg4_slots :
                op == abi::DrmOp::kVc1Submit ? dev->video->vc1_slots : dev->video->h264_slots;
            resp.handle = slots;
            resp.status = slots ? 0 : abi::kErrNotImpl;
        } else if (file_lost(dev, cctx)) resp.status = abi::kErrReset;
        else if (auto* data = client_data(ring, cctx, req, req.cs_bytes, resp.status)) {
            gpu::video::Result result{};
            resp.status = dev->video->decode(&cctx, data, req.cs_bytes, result,
                op == abi::DrmOp::kJpegSubmit ? gpu::video::Codec::Jpeg :
                op == abi::DrmOp::kHevcSubmit ? gpu::video::Codec::Hevc :
                op == abi::DrmOp::kAv1Submit ? gpu::video::Codec::Av1 :
                op == abi::DrmOp::kMpeg2Submit ? gpu::video::Codec::Mpeg2 :
                op == abi::DrmOp::kMpeg4Submit ? gpu::video::Codec::Mpeg4 :
                op == abi::DrmOp::kVc1Submit ? gpu::video::Codec::Vc1 : gpu::video::Codec::H264,
                req.flags & abi::kVideoAllowP010, req.flags & abi::kVideoAllowMono);
            if (!resp.status) describe_video(result, resp);
        }
    } else if (op == abi::DrmOp::kVideoReceive) {
        resp.status = receive_video(ring, dev, cctx, req, resp);
    } else if (op == abi::DrmOp::kGemCreate) {
        gem_create(ring, dev, cctx, req, resp);
    } else if (op == abi::DrmOp::kGemClose) {
        resp.status = gem_close(ring, dev, cctx.file, req.handle);
    } else if (op == abi::DrmOp::kGemExport) {
        GemBo* bo = gem_find(req.handle);
        if (!bo || !bo->owner_alive || !(bo->owner == cctx.file)) {
            resp.status = bo ? abi::kErrPerm : abi::kErrNoEnt;
        } else {
            const int32_t cfd = usr::cap_mint(ring, static_cast<uint64_t>(bo->handle), abi::kGemRightImport);
            if (cfd < 0) {
                resp.status = cfd;
            } else {
                cctx.reply_pass_fd = cfd;
                resp.status = 0;
                resp.handle = bo->handle;
            }
        }
    } else if (op == abi::DrmOp::kGemImport) {
        const int32_t import_fd = pass_guard.release();
        if (import_fd < 0) {
            resp.status = abi::kErrBadFd;
        } else {
            uint64_t tag = 0;
            const int32_t rc = usr::cap_inspect(ring, static_cast<uint32_t>(import_fd), &tag);
            (void)usr::ring_call(ring, usr::make_sqe(abi::OpCode::kClose, static_cast<uint32_t>(import_fd), 0, 0, 0, 109));
            if (rc < 0) {
                resp.status = rc;
            } else if (!gem_import_rights_valid(rc)) {
                resp.status = abi::kErrPerm;
            } else if (GemBo* bo = gem_find(static_cast<uint32_t>(tag))) {
                bool ok_ref = true;
                if (bo->owner_alive && bo->owner == cctx.file) {
                    if (bo->owner_refs == UINT16_MAX) ok_ref = false;
                    else ++bo->owner_refs;
                } else {
                    int8_t found_imp = -1;
                    for (uint8_t i = 0; i < bo->importer_count; ++i) {
                        if (bo->importers[i] == cctx.file) { found_imp = static_cast<int8_t>(i); break; }
                    }
                    if (found_imp >= 0) {
                        if (bo->importer_refs[found_imp] == UINT16_MAX) ok_ref = false;
                        else ++bo->importer_refs[found_imp];
                    } else if (bo->importer_count >= 4u) {
                        ok_ref = false;
                    } else {
                        bo->importers[bo->importer_count] = cctx.file;
                        bo->importer_refs[bo->importer_count] = 1u;
                        ++bo->importer_count;
                    }
                }
                if (!ok_ref) {
                    resp.status = abi::kErrNoMem;
                } else {
                    resp.status = 0;
                    resp.handle = bo->handle;
                    resp.width = bo->width;
                    resp.height = bo->height;
                    resp.pitch = bo->pitch;
                    resp.bpp = bo->bpp;
                    resp.size = bo->size;
                    resp.shm_id = bo->shm_id;
                    bo_residency(*bo, resp);
                }
            } else {
                resp.status = abi::kErrNoEnt;
            }
        }
    } else if (op == abi::DrmOp::kModeSetCrtc) {
        if (!can_access_scanout(cctx.client_pid, cctx.client_uid)) {
            resp.status = abi::kErrPerm;
            cctx.last_resp = resp;
            return;
        }
        if (req.target >= crtc_count(dev)) {
            resp.status = abi::kErrInval;
            cctx.last_resp = resp;
            return;
        }
        if (req.target > 0u) {
            const uint32_t cid = req.target;
            if ((req.flags & abi::kModeCrtcDisable) || (req.width == 0u && req.height == 0u && req.handle == 0u && !(req.flags & abi::kModeCrtcClone))) {
                resp.status = crtc_set_secondary(dev, cid, 0u, 0u, 0u, 0u, 0u, 0u, 0u, 0u, false) ? 0 : abi::kErrInval;
                if (resp.status == 0) resp.width = 0, resp.height = 0, resp.pitch = 0, resp.handle = 0, resp.fence_seq = ++g_drm_fence_seq;
                cctx.last_resp = resp;
                return;
            }
            const bool clone = (req.flags & abi::kModeCrtcClone) != 0u || req.handle == abi::kDrmHandleScanout;
            const uint32_t bind_h = clone ? abi::kDrmHandleScanout : req.handle;
            SurfaceView s{};
            bool perm_denied = false;
            if (!resolve_surface(dev, bind_h, &s, cctx.file, &perm_denied, true)) {
                resp.status = perm_denied ? abi::kErrPerm : abi::kErrNoEnt;
                cctx.last_resp = resp;
                return;
            }
            const uint32_t depth = req.bpp ? req.bpp : dev->depth();
            abi::DrmCrtcInfo ci{};
            (void)crtc_info(dev, cid, ci);
            const uint32_t mw = req.width ? req.width : (ci.width ? ci.width : (ci.preferred_w ? ci.preferred_w : s.width));
            const uint32_t mh = req.height ? req.height : (ci.height ? ci.height : (ci.preferred_h ? ci.preferred_h : s.height));
            uint32_t spitch = 0u, vram_off = 0u;
            if (!valid_scanout_rect(dev, s, req.x, req.y, mw, mh, spitch, vram_off)) {
                resp.status = abi::kErrInval;
                cctx.last_resp = resp;
                return;
            }
            note_cpu_client(dev, cctx, s);
            if (!crtc_set_secondary(dev, cid, mw, mh, depth, bind_h, req.x, req.y, spitch, vram_off, clone)) {
                resp.status = abi::kErrInval;
                cctx.last_resp = resp;
                return;
            }
            (void)crtc_info(dev, cid, ci);
            resp.status = 0;
            resp.width = ci.width, resp.height = ci.height, resp.pitch = ci.pitch, resp.bpp = ci.bpp;
            resp.shm_id = static_cast<uint32_t>(dev->fmt);
            resp.handle = bind_h;
            resp.fence_seq = ++g_drm_fence_seq;
            cctx.last_resp = resp;
            return;
        }
        const uint32_t depth = req.bpp ? req.bpp : dev->depth();
        if (req.width != 0 && req.height != 0 &&
            (req.width != dev->width || req.height != dev->height || depth != dev->depth()) && dev->hw_set_mode) {
            if (!set_mode(dev, req.width, req.height, depth)) {
                resp.status = abi::kErrInval;
                cctx.last_resp = resp;
                return;
            }
            resp.width = dev->width;
            resp.height = dev->height;
            resp.pitch = dev->pitch;
            resp.bpp = dev->bpp;
        }
        resp.shm_id = static_cast<uint32_t>(dev->fmt);
        SurfaceView s{};
        bool perm_denied = false;
        if (resolve_surface(dev, req.handle, &s, cctx.file, &perm_denied, true)) {
            resp.status = 0;
            note_cpu_client(dev, cctx, s);
            if (s.color.tiling || !screen_format(dev, s)) {
                resp.status = present(dev, cctx, req.handle, s, true, false, 0, 0, 0, 0, s.width, s.height);
            } else {
                note_shown(cctx, req.handle);
                if (s.is_vram) (void)set_scanout(dev, s.vram_off, false);
            }
            ++g_drm_fence_seq;
            resp.handle = g_active_crtc_handle;
            resp.fence_seq = g_drm_fence_seq;
        } else {
            resp.status = perm_denied ? abi::kErrPerm : abi::kErrNoEnt;
        }
    } else if (op == abi::DrmOp::kPageFlip) {
        if (req.target >= crtc_count(dev)) {
            resp.status = abi::kErrInval;
            cctx.last_resp = resp;
            return;
        }
        if (req.target > 0u) {
            if (!can_access_scanout(cctx.client_pid, cctx.client_uid)) {
                resp.status = abi::kErrPerm;
                cctx.last_resp = resp;
                return;
            }
            SurfaceView src{};
            bool perm_denied = false;
            if (!resolve_surface(dev, req.handle, &src, cctx.file, &perm_denied, true, true)) {
                resp.status = perm_denied ? abi::kErrPerm : abi::kErrNoEnt;
                cctx.last_resp = resp;
                return;
            }
            abi::DrmCrtcInfo ci{};
            uint32_t spitch = 0u, off = 0u;
            if (!dev->hw_crtc_set_scanout || !crtc_info(dev, req.target, ci) ||
                !(ci.flags & abi::kCrtcFlagEnabled) ||
                !valid_scanout_rect(dev, src, req.x, req.y, ci.width, ci.height, spitch, off)) {
                resp.status = abi::kErrInval;
                cctx.last_resp = resp;
                return;
            }
            note_cpu_client(dev, cctx, src);
            if (!dev->hw_crtc_set_scanout(dev, req.target, off, spitch, (req.flags & abi::kPageFlipFlagVsync) != 0u)) {
                resp.status = abi::kErrIo;
                cctx.last_resp = resp;
                return;
            }
            if (req.target < g_crtcs.size()) {
                g_crtcs[req.target].handle = req.handle;
                g_crtcs[req.target].x = req.x, g_crtcs[req.target].y = req.y;
                g_crtcs[req.target].scanout_off = off, g_crtcs[req.target].pitch = spitch;
                g_crtcs[req.target].clone = (req.handle == abi::kDrmHandleScanout);
            }
            resp.status = 0;
            resp.handle = req.handle;
            resp.fence_seq = ++g_drm_fence_seq;
            cctx.last_resp = resp;
            return;
        }
        SurfaceView dst{}, src{};
        bool perm_denied = false;
        if (resolve_surface(dev, abi::kDrmHandleScanout, &dst, cctx.file, &perm_denied) &&
            resolve_surface(dev, req.handle, &src, cctx.file, &perm_denied, true, true)) {
            note_cpu_client(dev, cctx, src);
            resp.status = present(dev, cctx, req.handle, src, true, (req.flags & abi::kPageFlipFlagVsync) != 0u, req.x, req.y, 0, 0,
                                  req.width ? req.width : src.width, req.height ? req.height : src.height);
            ++g_drm_fence_seq;
            resp.handle = req.handle;
            resp.fence_seq = g_drm_fence_seq;
        } else {
            resp.status = perm_denied ? abi::kErrPerm : abi::kErrNoEnt;
        }
    } else if (op == abi::DrmOp::kCsSubmit) {
        const uint8_t* cs_ptr = nullptr;
        size_t cs_len = req.cs_bytes;
        if (req.cs_shm_id != 0) {
            cs_ptr = client_data(ring, cctx, req, cs_len, resp.status);
            if (resp.status == abi::kErrPerm) {
                cctx.last_resp = resp;
                return;
            }
        } else if (len >= sizeof(abi::DrmReq) && cs_len <= len - sizeof(abi::DrmReq)) {
            cs_ptr = reinterpret_cast<const uint8_t*>(buf + sizeof(abi::DrmReq));
        }
        const uint64_t cs_shm_base_off = (req.cs_shm_id && cs_ptr)
            ? static_cast<uint64_t>(reinterpret_cast<uintptr_t>(cs_ptr) - reinterpret_cast<uintptr_t>(g_shm.find(req.cs_shm_id)))
            : 0u;
        size_t off = 0;
        cctx.dropped = 0;
        cctx.cs_check_losses = (req.flags & abi::kCsSubmitLosses) != 0, cctx.cs_known_losses = req.handle;
        resp.status = cs_status(cctx, exec_drm_cs(dev, cctx, cs_ptr, cs_len, off, false, req.cs_shm_id != 0, req.cs_shm_id, cs_shm_base_off));
        resp.handle = cctx.dropped;
        resp.size = cctx.losses.total();
        while (const char* n = gpusrv::pipe_take_notice()) cons_log(ring, n);
        if (resp.status == gpusrv::kPipeMore) { // the client may change or release its memory before the next turn
            cctx.cs_rest.clear(), cctx.cs_off = 0;
            cctx.cs_busy = cctx.cs_rest.append(cs_ptr + off, cs_len - off);
            if (!cctx.cs_busy) resp.status = abi::kErrNoMem;
        }
        if (resp.status == 0) {
            ++g_drm_fence_seq;
            resp.fence_seq = g_drm_fence_seq;
        }
    } else if (op == abi::DrmOp::kPipeCaps) {
        abi::PipeCaps caps;
        if ((req.flags & abi::kPipeCapsFixed) && (cctx.pipe || (cctx.pipe = gpusrv::pipe_client_create(&cctx.losses))))
            (void)gpusrv::pipe_set_fixed(dev, *cctx.pipe);
        gpusrv::pipe_caps(dev, caps, cctx.pipe);
        if (uint8_t* out = client_data(ring, cctx, req, sizeof(caps), resp.status)) {
            const auto* src = reinterpret_cast<const uint32_t*>(&caps);
            for (size_t i = 0; i < sizeof(caps) / 4; ++i) abi::wr_le32(out + i * 4, src[i]);
            resp.size = sizeof(caps);
        }
    } else if (op == abi::DrmOp::kFormatCaps) {
        constexpr uint32_t n = static_cast<uint32_t>(abi::PipeFmt::kCount);
        uint32_t c;
        uint64_t avail = 0;
        if (!gpusrv::pipe_fmt_caps(dev, abi::PipeFmt::kNone, c, cctx.pipe)) {
            resp.status = abi::kErrNotImpl;
        } else if (uint8_t* out = client_data(ring, cctx, req, 4, resp.status, &avail)) {
            const uint64_t room = req.cs_bytes && req.cs_bytes < avail ? req.cs_bytes : avail;
            const uint64_t slots = room >= 4 ? room / 4 - 1 : 0;
            const uint32_t k = slots < n ? static_cast<uint32_t>(slots) : n;
            abi::wr_le32(out, n);
            for (uint32_t i = 0; i < k; ++i) {
                (void)gpusrv::pipe_fmt_caps(dev, static_cast<abi::PipeFmt>(i), c, cctx.pipe);
                abi::wr_le32(out + 4 + i * 4, c);
            }
            resp.size = 4 + k * 4;
        }
    } else if (op == abi::DrmOp::kVenusInfo) {
        abi::VenusInfo vinfo{};
        if (!dev->hw_venus || !dev->venus_info || !dev->venus_info(dev, vinfo)) {
            resp.status = abi::kErrNotImpl;
        } else if (uint8_t* out = client_data(ring, cctx, req, sizeof(vinfo), resp.status)) {
            __builtin_memcpy(out, &vinfo, sizeof(vinfo));
            resp.size = sizeof(vinfo);
        }
    } else if (op == abi::DrmOp::kVenusExec) {
        if (!dev->hw_venus || !dev->venus_exec) {
            resp.status = abi::kErrNotImpl;
        } else if (cctx.client_uid != 0u) {
            resp.status = abi::kErrPerm;
        } else if (file_lost(dev, cctx) || process_refused(cctx.client_pid)) {
            resp.status = abi::kErrReset;
        } else if (req.cs_bytes == 0u || req.cs_bytes > 65536u || ((req.flags & 1u) && req.width > 65536u)) {
            resp.status = abi::kErrInval;
        } else {
            const uint32_t need = (req.flags & 1u) && req.width > req.cs_bytes ? req.width : req.cs_bytes;
            if (uint8_t* shm = client_data(ring, cctx, req, need, resp.status)) {
                uint32_t reply_bytes = 0u;
                const bool ok = dev->venus_exec(dev, shm, req.cs_bytes,
                                                (req.flags & 1u) ? shm : nullptr,
                                                (req.flags & 1u) ? req.width : 0u,
                                                &reply_bytes);
                resp.status = ok ? 0 : abi::kErrIo;
                resp.size = reply_bytes;
            }
        }
    } else if (op == abi::DrmOp::kPipeQuery) {
        abi::PipeQueryResult r{};
        uint8_t* out = client_data(ring, cctx, req, sizeof(r), resp.status);
        if (out && !cctx.pipe) {
            resp.status = abi::kErrInval;
        } else if (out && (resp.status = gpusrv::pipe_query_result(dev, *cctx.pipe, req.handle, req.flags & abi::kPipeQueryWait,
                                                                   r, file_lost(dev, cctx))) == 0) {
            abi::wr_le32(out, r.size), abi::wr_le32(out + 4, r.available);
            abi::wr_le32(out + 8, static_cast<uint32_t>(r.value)), abi::wr_le32(out + 12, static_cast<uint32_t>(r.value >> 32));
            resp.size = sizeof(r);
        }
    } else if (op == abi::DrmOp::kResetStatus) {
        if (uint8_t* out = client_data(ring, cctx, req, sizeof(abi::DrmResetStatus), resp.status)) {
            const gpusrv::Losses& l = cctx.losses;
            const bool down = l.down || process_refused(cctx.client_pid) || file_lost(dev, cctx);
            const uint32_t w[] = {sizeof(abi::DrmResetStatus), l.guilty, l.innocent, l.unknown, down ? abi::kResetGpuDown : 0u, 0u};
            static_assert(sizeof(w) == sizeof(abi::DrmResetStatus));
            for (size_t i = 0; i < sizeof(w) / 4; ++i) abi::wr_le32(out + i * 4, w[i]);
            resp.size = sizeof(w);
        }
    } else if (op == abi::DrmOp::kShmRelease) {
        // A bulk upload SHM the client replaced: unmapped here, no longer usable by this client
        const size_t i = shm_lower(cctx.allowed_shms, req.cs_shm_id);
        if (!client_can_use_shm(cctx, req.cs_shm_id)) {
            resp.status = abi::kErrPerm;
        } else {
            unmap_client_shm_id(ring, req.cs_shm_id);
            for (size_t k = i + 1; k < cctx.allowed_shms.size(); ++k) cctx.allowed_shms[k - 1] = cctx.allowed_shms[k];
            cctx.allowed_shms.pop();
            resp.status = 0;
        }
    } else if (op == abi::DrmOp::kBufRead) {
        gpusrv::BoView v;
        uint8_t* out = client_data(ring, cctx, req, req.width, resp.status);
        if (out && (!gpusrv::bo_view(dev, req.handle, cctx.file, v) || v.tiled() || req.x > v.size || req.width > v.size - req.x)) {
            resp.status = abi::kErrInval;
        } else if (out) {
            if (v.high) {
                gpusrv::gpu_wait_idle(dev);
                if (dev->hw_lost) resp.status = abi::kErrReset;
                else if (!dev->high_read(dev, v.vram + req.x, out, req.width))
                    resp.status = dev->hw_lost ? abi::kErrReset : abi::kErrIo;
            } else if (!buf_read(dev, v, req.x, req.width, out)) resp.status = abi::kErrReset;
            if (!resp.status) resp.size = req.width;
        }
    } else if (op == abi::DrmOp::kReadPixels) {
        const uint32_t target_h = (req.handle != 0u) ? req.handle : g_active_crtc_handle;
        // Who may use the screen reads what it shows, also the surface of another client.
        gpusrv::FileId reader = cctx.file;
        if (req.handle == 0u && can_access_scanout(cctx.client_pid, cctx.client_uid))
            if (const GemBo* bo = gem_find(target_h)) reader = bo->owner;
        SurfaceView s{};
        bool perm_denied = false;
        uint64_t avail = 0;
        uint8_t* data = client_data(ring, cctx, req, 0, resp.status, &avail);
        if (data && !resolve_surface(dev, target_h, &s, reader, &perm_denied, true, false, true)) {
            resp.status = perm_denied ? abi::kErrPerm : abi::kErrInval;
        } else if (data) {
            uint32_t loff = 0, lw = s.width, lh = s.height, lp = s.stride;
            const bool raw = (req.flags & abi::kReadPixelsRaw) != 0u;
            gpusrv::BoView v;
            const bool viewed = gpusrv::bo_view(dev, target_h, reader, v, gpusrv::BoUse::kGeneral, true);
            const bool as_2d = viewed && v.fmt != abi::Fmt2d::kNative &&
                               (raw || (v.flags & abi::kGemFlag2d) != 0u || !legacy_readable(v.bpp, v.fmt));
            const bool placed = viewed && dev->pipe_tex_read && gpusrv::bo_driver_layout(dev, v, cctx.pipe);
            if ((placed || v.high) && v.tex.levels > 1u) s.mip_levels = static_cast<uint8_t>(v.tex.levels); // only the size of a level matters
            const bool compressed = viewed && gpu::pipe::fmt_info(v.tex.fmt).compressed;
            const bool fmt_ok = as_2d ? !req.levels && !(raw && s.bpp < 8u && (req.x & 7u))
                                      : !raw && !compressed && (s.bpp == 128u || s.bpp == 64u || s.bpp == 32u || s.bpp == 16u);
            const uint32_t words = !as_2d && s.bpp > 32u ? s.bpp / 32u : 1u; // of a texel in the client's buffer
            const bool drawn = viewed && req.handle != 0u && !(v.flags & abi::kGemFlag2d) && cctx.losses.cut; // 2D goes on with the CPU
            if ((placed || drawn) && file_lost(dev, cctx)) {
                resp.status = abi::kErrReset; // the driver's layout needs the GPU, and rows may lack lost draws
            } else if (!viewed || (v.keyed && !placed)) {
                resp.status = abi::kErrNotImpl; // a placed texture has no address
            } else if (!fmt_ok || req.width == 0 || req.height == 0 ||
                !tex_level(s, req.levels, loff, lw, lh, lp) || req.x >= lw || req.y >= lh) {
                resp.status = abi::kErrInval;
            } else {
                const uint32_t rw = (req.width <= lw - req.x) ? req.width : (lw - req.x);
                const uint32_t rh = (req.height <= lh - req.y) ? req.height : (lh - req.y);
                const uint64_t raw_row = as_2d ? gpu::fmt2d(v.fmt).row_bytes(rw) : 0u;
                const uint64_t need64 = raw ? ((raw_row + 3u) & ~uint64_t{3}) * rh : uint64_t{rw} * rh * words * 4u;
                const bool fits = need64 <= avail;
                auto* out = reinterpret_cast<uint32_t*>(data);
                if (v.tiled()) {
                    resp.status = !fits ? abi::kErrNoMem : color_read(dev, v, {req.x, req.y, rw, rh}, raw, out) ? 0 : abi::kErrIo;
                    if (!resp.status) resp.width = rw, resp.height = rh, resp.size = static_cast<uint32_t>(need64);
                    cctx.last_resp = resp;
                    return;
                }
                if (v.high) {
                    gpusrv::gpu_wait_idle(dev);
                    resp.status = fits ? 0 : abi::kErrNoMem;
                    const uint32_t bpp = s.bpp / 8u;
                    loff = static_cast<uint32_t>(gpu::pipe::linear_offset(v.tex, req.levels, 0));
                    lp = gpu::pipe::linear_pitch(v.tex, req.levels) / bpp;
                    for (uint32_t y = 0; !resp.status && y < rh; ++y) {
                        const uint64_t at = loff + (uint64_t{req.y + y} * lp + req.x) * bpp;
                        const uint64_t row_bytes = uint64_t{rw} * bpp;
                        auto* row = out + uint64_t{y} * rw * words;
                        if (at > v.size || row_bytes > v.size - at ||
                            !dev->high_read(dev, v.vram + at, row, static_cast<uint32_t>(row_bytes))) resp.status = abi::kErrIo;
                        else if (bpp == 2)
                            for (uint32_t x = rw; x--; ) row[x] = texel_to_argb(reinterpret_cast<uint16_t*>(row)[x], s.tex_fmt);
                        else
                            for (uint32_t x = 0; x < rw * words; ++x) row[x] = abi::le32_to_cpu(row[x]);
                    }
                    if (!resp.status) resp.width = rw, resp.height = rh, resp.size = static_cast<uint32_t>(need64);
                    cctx.last_resp = resp;
                    return;
                }
                if (placed) { // only the driver can read it
                    const bool read = fits && gpusrv::bo_read_zs(dev, v, {req.x, req.y, rw, rh}, out, req.levels);
                    resp.status = read ? 0 : fits ? abi::kErrNotImpl : abi::kErrNoMem;
                    if (read) resp.width = rw, resp.height = rh, resp.size = static_cast<uint32_t>(need64);
                    cctx.last_resp = resp;
                    return;
                }
                if (!fits) {
                    resp.status = abi::kErrNoMem;
                } else if (!as_2d && (uint64_t{loff} + ((uint64_t{req.y} + rh - 1u) * lp + req.x + rw) * (s.bpp / 8u) > s.size)) {
                    resp.status = abi::kErrInval;
                } else {
                    const bool copied = !as_2d && s.is_vram && s.bpp >= 32u && dev->hw_read_rect && !dev->hw_lost &&
                                        dev->hw_read_rect(dev, s.vram_off, loff, lp * words * 4u, req.x * words, req.y,
                                                          rw * words, rh, out);
                    // Only the read rectangle of level 0 needs to be current; other cases wait for all GPU work
                    const bool region = !copied && s.is_vram && loff == 0 && dev->hw_sync_read && !dev->hw_lost &&
                                        dev->hw_sync_read(dev, s.vram_off, req.x, req.y, rw, rh);
                    if (!copied && !region) gpusrv::gpu_wait_idle(dev);
                    // A virtual GPU may keep the rendered front/back buffer entirely on the host.
                    if (!copied && s.width == dev->width && s.height == dev->height && dev->hw_sync_front &&
                        !dev->hw_sync_front(dev, s.vram_off, req.x, req.y, rw, rh)) {
                        resp.status = abi::kErrIo;
                        cctx.last_resp = resp;
                        return;
                    }
                    const size_t need = static_cast<size_t>(need64);
                    size_t k = 0;
                    const gpu::sw2d::Surf from{v.cpu, v.width, v.height, v.pitch, v.fmt};
                    if (raw) {
                        const auto row = static_cast<uint32_t>(raw_row), out_pitch = (row + 3u) & ~3u;
                        gpu::sw2d::Surf bytes = from;
                        bytes.fmt = abi::Fmt2d::kA8;
                        gpu::sw2d::copy({reinterpret_cast<uint8_t*>(out), out_pitch, rh, out_pitch, abi::Fmt2d::kA8}, 0, 0,
                                        bytes, static_cast<uint32_t>(uint64_t{req.x} * gpu::fmt2d(v.fmt).bpp / 8u), req.y,
                                        row, rh);
                    }
                    for (; copied && k < need / 4u; ++k) out[k] = abi::le32_to_cpu(out[k]);
                    for (uint32_t row = 0; !raw && !copied && row < rh; ++row)
                        for (uint32_t col = 0; col < rw * words; ++col)
                            out[k++] = as_2d ? gpu::sw2d::read_argb(from, req.x + col, req.y + row)
                                             : tex_read(s, loff, ((req.y + row) * lp + req.x) * words + col);
                    resp.status = 0;
                    resp.width = rw;
                    resp.height = rh;
                    resp.size = static_cast<uint32_t>(need);
                }
            }
        }
    } else if (op == abi::DrmOp::kModeGetCrtcs) {
        gpu::Vec<abi::DrmCrtcInfo> crtcs;
        const uint32_t n = crtc_count(dev);
        for (uint32_t i = 0; i < n; ++i) {
            abi::DrmCrtcInfo ci{};
            if (crtc_info(dev, i, ci)) (void)crtcs.push(ci);
        }
        const uint32_t total_count = static_cast<uint32_t>(crtcs.size());
        const uint32_t total_bytes = total_count * static_cast<uint32_t>(sizeof(abi::DrmCrtcInfo));
        resp.handle = total_count;
        if (req.cs_shm_id == 0u) {
            resp.status = 0;
            resp.size = total_bytes;
        } else if (uint64_t avail; uint8_t* dst = client_data(ring, cctx, req, 0, resp.status, &avail)) {
            const uint32_t cap = static_cast<uint32_t>(req.cs_bytes != 0u && req.cs_bytes < avail ? req.cs_bytes : avail);
            const uint32_t ncopy = (total_bytes < cap) ? total_bytes : (cap - (cap % static_cast<uint32_t>(sizeof(abi::DrmCrtcInfo))));
            const auto* src = reinterpret_cast<const uint8_t*>(crtcs.data());
            for (uint32_t i = 0u; i < ncopy; ++i) dst[i] = src[i];
            resp.size = ncopy;
        }
    } else if (op == abi::DrmOp::kModeGetModes) {
        if (req.target >= crtc_count(dev)) {
            resp.status = abi::kErrInval;
            cctx.last_resp = resp;
            return;
        }
        gpu::Vec<abi::DrmModeInfo> modes;
        auto push_unique = [&](const abi::DrmModeInfo& m) {
            for (const abi::DrmModeInfo& e : modes) {
                if (e.width == m.width && e.height == m.height && e.refresh_hz == m.refresh_hz) return;
            }
            (void)modes.push(m);
        };
        auto from_timing = [](const fb::modes::ModeTiming& t) -> abi::DrmModeInfo {
            abi::DrmModeInfo m{};
            m.width       = t.hdisplay;
            m.height      = t.vdisplay;
            m.refresh_hz  = fb::modes::mode_refresh(t);
            m.clock_khz   = t.clock;
            m.hsync_start = t.hsync_start;
            m.hsync_end   = t.hsync_end;
            m.htotal      = t.htotal;
            m.vsync_start = t.vsync_start;
            m.vsync_end   = t.vsync_end;
            m.vtotal      = t.vtotal;
            uint16_t fl   = 0u;
            if (t.preferred)                      fl |= abi::kDrmModeFlagPreferred;
            if (t.flags & fb::modes::kModePHSync) fl |= abi::kDrmModeFlagPHSync;
            if (t.flags & fb::modes::kModeNHSync) fl |= abi::kDrmModeFlagNHSync;
            if (t.flags & fb::modes::kModePVSync) fl |= abi::kDrmModeFlagPVSync;
            if (t.flags & fb::modes::kModeNVSync) fl |= abi::kDrmModeFlagNVSync;
            m.flags = fl;
            return m;
        };
        if (dev->hw_crtc_get_modes) {
            dev->hw_crtc_get_modes(dev, req.target, modes);
        } else if (req.target == 0u && dev->hw_get_modes) {
            dev->hw_get_modes(dev, modes);
        } else {
            const uint8_t* edid_ptr = req.target == 0u ? dev->edid_data : nullptr;
            size_t edid_len = req.target == 0u ? dev->edid_len : 0u;
            if (req.target > 0u && dev->hw_crtc_get_edid) (void)dev->hw_crtc_get_edid(dev, req.target, edid_ptr, edid_len);
            if (edid_ptr && edid_len >= 128u) {
                fb::modes::EdidInfo ei{};
                if (fb::modes::edid_parse(edid_ptr, edid_len, ei) && ei.valid) {
                    for (const fb::modes::ModeTiming& t : ei.modes) {
                        const uint64_t need = mode_bytes(dev, t.hdisplay, t.vdisplay);
                        if (dev->vram_bytes == 0u || need <= dev->vram_bytes) push_unique(from_timing(t));
                    }
                }
            }
            if ((req.target == 0u && dev->hw_set_mode) || (req.target > 0u && dev->hw_crtc_set_mode)) {
                static constexpr uint32_t kStdModes[][2] = {
                    {1920u, 1080u}, {1600u, 1200u}, {1280u, 1024u}, {1280u, 800u},
                    {1280u, 720u},  {1024u, 768u},  {800u, 600u},   {640u, 480u},
                };
                for (const auto& sm : kStdModes) {
                    const uint64_t need = mode_bytes(dev, sm[0], sm[1]);
                    if (dev->vram_bytes != 0u && need > dev->vram_bytes) continue;
                    fb::modes::ModeTiming t{};
                    if (fb::modes::mode_dmt(sm[0], sm[1], 60u, false, t) ||
                        fb::modes::mode_cvt(sm[0], sm[1], 60u, false, t)) {
                        push_unique(from_timing(t));
                    } else {
                        abi::DrmModeInfo m{};
                        m.width = sm[0]; m.height = sm[1]; m.refresh_hz = 60u;
                        push_unique(m);
                    }
                }
            }
        }
        abi::DrmCrtcInfo cur_ci{};
        (void)crtc_info(dev, req.target, cur_ci);
        const uint32_t cur_w = req.target == 0u ? dev->width : cur_ci.width;
        const uint32_t cur_h = req.target == 0u ? dev->height : cur_ci.height;
        bool found_cur = false;
        for (abi::DrmModeInfo& m : modes) {
            if (!found_cur && cur_w != 0u && m.width == cur_w && m.height == cur_h) {
                m.flags |= abi::kDrmModeFlagCurrent;
                found_cur = true;
            }
        }
        if (!found_cur && cur_w != 0u && cur_h != 0u) {
            abi::DrmModeInfo cur{};
            cur.width = cur_w; cur.height = cur_h; cur.refresh_hz = cur_ci.refresh_hz ? cur_ci.refresh_hz : 60u;
            cur.flags = abi::kDrmModeFlagCurrent | (modes.empty() && !dev->hw_poll_display ? abi::kDrmModeFlagPreferred : 0u);
            (void)modes.push(cur);
        }
        const uint32_t total_count = static_cast<uint32_t>(modes.size());
        const uint32_t total_bytes = total_count * static_cast<uint32_t>(sizeof(abi::DrmModeInfo));
        resp.handle = total_count;
        if (req.cs_shm_id == 0u) {
            resp.status = 0;
            resp.size   = total_bytes;
        } else if (uint64_t avail; uint8_t* dst = client_data(ring, cctx, req, 0, resp.status, &avail)) {
            const uint32_t cap = static_cast<uint32_t>(req.cs_bytes != 0u && req.cs_bytes < avail ? req.cs_bytes : avail);
            const uint32_t ncopy = (total_bytes < cap) ? total_bytes : (cap - (cap % static_cast<uint32_t>(sizeof(abi::DrmModeInfo))));
            const auto* src = reinterpret_cast<const uint8_t*>(modes.data());
            for (uint32_t i = 0u; i < ncopy; ++i) dst[i] = src[i];
            resp.size   = ncopy;
        }
    } else if (op == abi::DrmOp::kModeGetEdid) {
        if (req.target >= crtc_count(dev)) {
            resp.status = abi::kErrInval;
            cctx.last_resp = resp;
            return;
        }
        const uint8_t* edid_ptr = req.target == 0u ? dev->edid_data : nullptr;
        size_t edid_len = req.target == 0u ? dev->edid_len : 0u;
        if (dev->hw_crtc_get_edid) (void)dev->hw_crtc_get_edid(dev, req.target, edid_ptr, edid_len);
        const uint32_t total = (edid_ptr && edid_len > 0u) ? static_cast<uint32_t>(edid_len) : 0u;
        if (req.cs_shm_id == 0u || total == 0u) {
            resp.status = 0;
            resp.size   = total;
            resp.handle = 0u;
        } else if (uint64_t avail; uint8_t* dst = client_data(ring, cctx, req, 0, resp.status, &avail)) {
            const uint32_t cap = static_cast<uint32_t>(req.cs_bytes != 0u && req.cs_bytes < avail ? req.cs_bytes : avail);
            const uint32_t ncopy = (total < cap) ? total : cap;
            for (uint32_t i = 0u; i < ncopy; ++i) dst[i] = edid_ptr[i];
            resp.size   = total;
            resp.handle = ncopy;
        }
    }
    cctx.last_resp = resp;
}

// One more turn of a command stream that did not finish; its request is answered after the last one
void continue_drm_cs(abi::IoRing& ring, fb::FbDev* dev, DrmClientCtx& cctx) {
    const WorkScope scope(dev, cctx.losses);
    const int32_t r = cs_status(cctx, exec_drm_cs(dev, cctx, cctx.cs_rest.data(), cctx.cs_rest.size(), cctx.cs_off, true, false));
    while (const char* n = gpusrv::pipe_take_notice()) cons_log(ring, n);
    if (r == gpusrv::kPipeMore) return;
    cctx.cs_busy = false, cctx.cs_rest.reset();
    cctx.last_resp.handle = cctx.dropped;
    cctx.last_resp.status = r, cctx.last_resp.size = cctx.losses.total();
    if (!r) cctx.last_resp.fence_seq = ++g_drm_fence_seq;
    reply(ring, cctx.cs_req, r ? r : static_cast<int32_t>(cctx.cs_len));
}

// Gives the next file with an unfinished command stream its turn, round-robin over processes, then over
// their files; false: there is none. held: one waits for the GPU to finish work of its client.
bool continue_any_cs(abi::IoRing& ring, fb::FbDev* dev, bool& held) {
    static uint64_t turns = 0;
    auto process_turn = [](uint32_t pid) {
        uint64_t t = 0;
        for (const DrmClientCtx* c : g_drm_clients)
            if (c->client_pid == pid && c->cs_turn > t) t = c->cs_turn;
        return t;
    };
    DrmClientCtx* next = nullptr;
    uint64_t next_pt = 0;
    for (const DrmClientCtx* c : g_drm_clients) held |= c->cs_held;
    if (held && gpusrv::Pace::works(dev)) g_pace.poll(dev, gpusrv::host_now_ns());
    held = false;
    for (DrmClientCtx* c : g_drm_clients) {
        if (!c->cs_busy) continue;
        if (c->cs_held && gpusrv::Pace::works(dev) && !g_pace.ready(c->pace)) {
            held = true;
            continue;
        }
        const uint64_t pt = process_turn(c->client_pid);
        if (!next || pt < next_pt || (pt == next_pt && c->cs_turn < next->cs_turn)) next = c, next_pt = pt;
    }
    if (!next) return false;
    next->cs_turn = ++turns;
    if (g_flip.client != next) finish_flip(dev);
    continue_drm_cs(ring, dev, *next);
    return true;
}


// The oldest request of a file that waited for its command stream and no longer has to
bool take_waiting(abi::IpcMsg& msg) {
    for (DrmClientCtx* c : g_drm_clients) {
        if (c->cs_busy || c->waiting.empty()) continue;
        msg = c->waiting[0];
        for (size_t i = 1; i < c->waiting.size(); ++i) c->waiting[i - 1] = c->waiting[i];
        return c->waiting.pop(), true;
    }
    return false;
}

} // namespace gpusrv_int

using namespace gpusrv_int;


// Large software draws can exceed the IPC reply interval even while
// making progress. Keep the kernel's absolute work deadline in force.
void gpusrv::raster_progress() {
    static uint64_t last = 0;
    const uint64_t now = host_now_ns();
    if (now - last >= 1'000'000'000) {
        usr::still_working(*g_ring);
        last = now;
    }
}

uint64_t gpusrv::host_now_ns() {
    static int32_t fd = -1; // stays open: read for each command stream
    if (g_ring && fd < 0) fd = usr::p9_open(*g_ring, "/dev/time", abi::kOpenRead);
    return fd < 0 ? 0u : usr::clock_us_of(*g_ring, fd) * 1000u;
}
