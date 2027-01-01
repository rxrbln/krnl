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
    if (!s.color.shows || (dev->bpp != 32 && !screen_format(dev, s)) || s.width != dev->width || s.height < dev->height || !dev->color_show(dev, s.color, vsync)) return false;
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
        const auto submit = !may_flip && !vsync && dev->pipe_post_present ? dev->pipe_post_present : dev->pipe_raster_present;
        const auto r = submit(dev, reinterpret_cast<uintptr_t>(src.pixels), src.stride * 4u, {x, y, w, h});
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
    const bool shown = g_flip.src.color.tiling ? dev->color_show(dev, g_flip.src.color, false)
                     : g_flip.fence ? dev->hw_flip_fenced(dev, off, g_flip.fence)
                                    : dev->hw_set_scanout(dev, off, false);
    if (shown) {
        g_scanout = off, g_scanout_pitch = g_flip.src.color.tiling ? g_flip.src.color.pitch : 0;
        ++g_flips;
        note_shown(c, g_flip.handle);
    } else {
        c.flip_error = dev->hw_lost ? abi::kErrReset :
            present(dev, c, g_flip.handle, g_flip.src, true, false, 0, 0, 0, 0, dev->width, dev->height);
    }
}

static bool queue_surface(fb::FbDev* dev, const SurfaceView& src) {
    if (src.color.tiling) return dev->color_queue(dev, src.color);
    return dev->hw_queue_scanout(dev, static_cast<uint32_t>(src.vram_off));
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
    if (queue_surface(dev, next.src)) {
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

// Level geometry of a texture surface: byte offset from the BO start, size and row pitch in texels.
bool tex_level(const SurfaceView& t, uint32_t lvl, uint32_t& off, uint32_t& lw, uint32_t& lh, uint32_t& pitch) {
    if (lvl >= abi::kMaxTexLevels || (lvl != 0u && lvl >= t.mip_levels)) return false;
    lw = (t.width >> lvl) ? (t.width >> lvl) : 1u;
    lh = (t.height >> lvl) ? (t.height >> lvl) : 1u;
    if (lvl == 0u) {
        off = 0u, pitch = t.stride;
        return true;
    }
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
    const uint32_t b = v.bpp / 8u, stride = raw ? pitch / 4u : r.w; // words per row of out
    for (uint32_t at = 0, n; at < r.h; at += n) {
        n = r.h - at < most ? r.h - at : most;
        const bool ok = gpusrv::color_pieces(dev, v.color, {r.x, r.y + at, r.w, n}, [&](const gpu::pipe::Rect& p) {
            gpusrv::ColorView from;
            if (!from.open(dev, v.color, p, true)) return false;
            SurfaceView t;
            t.pixels = reinterpret_cast<volatile uint32_t*>(from.at()), t.bpp = v.bpp, t.tex_fmt = v.tex_fmt;
            for (uint32_t y = 0; y < p.h; ++y) {
                uint32_t* o = out + size_t{p.y - r.y + y} * stride;
                if (raw) {
                    __builtin_memcpy(reinterpret_cast<uint8_t*>(o) + size_t{p.x - r.x} * b, from.at() + size_t{y} * from.pitch(), size_t{p.w} * b);
                    continue;
                }
                o += p.x - r.x;
                if (v.bpp == 32u) __builtin_memcpy(o, from.at() + size_t{y} * from.pitch(), size_t{p.w} * 4u);
                for (uint32_t x = 0; x < p.w; ++x) o[x] = v.bpp == 32u ? abi::le32_to_cpu(o[x]) : tex_read(t, y * from.pitch(), x);
            }
            return true;
        });
        if (!ok) return false;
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
    const uint32_t bytes = bo.bpp / 8u;
    return gpusrv::color_pieces(dev, bo.color, {0, y0, w, h}, [&](const gpu::pipe::Rect& p) {
        gpusrv::ColorView from;
        if (!from.open(dev, bo.color, p, true)) return false;
        for (uint32_t y = 0; y < p.h; ++y) {
            const size_t at = size_t{p.y + y} * dev->pitch + size_t{p.x} * bytes, end = at + size_t{p.w} * bytes;
            const size_t a = at > off ? at : off, b = end < off + n ? end : off + n;
            if (a < b) __builtin_memcpy(out + (a - off), from.at() + size_t{y} * from.pitch() + (a - at), b - a);
        }
        return true;
    });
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
        const bool defer_present_flush = op == abi::GpuCmdOp::kPresent && dev->pipe_raster_present &&
            (!dev->hw_queue_scanout || (dev->pipe_present_writeback && !g_flip.client && words >= 6 &&
             ((arg(4) && arg(4) < dev->width) || (arg(5) && arg(5) < dev->height))));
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
            if (const int32_t r = gpusrv::pipe_exec_lost(dev, *cctx.pipe, cctx.file, cmd, words, payload)) return off += size_t{words} * 4u, r;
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
                if (dev->pipe_finish_present && (!src.raster_present || vsync) &&
                    !dev->pipe_finish_present(dev)) return abi::kErrInval;
                // around a smaller rectangle the screen stays as it is
                const bool whole = !arg(2) && !arg(3) && w >= dst.width && h >= dst.height;
                const bool tiled = src.color.tiling != 0;
                const bool can_queue = tiled ? dev->color_queue && src.color.shows && src.width == dev->width &&
                    src.height >= dev->height && src.is_vram && (dev->bpp == 32 || screen_format(dev, src))
                    : dev->hw_queue_scanout && flippable(dev, src);
                const bool buffered = !lost && whole && !vsync &&
                    (arg(6) & abi::kPageFlipFlagBuffered) && off + words * 4u == cs_bytes &&
                    src.bpp == dev->bpp && src.vram_off < vram_total(dev) &&
                    (can_queue || (!tiled && dev->hw_flip_fenced && flippable(dev, src)));
                if (mailbox && !buffered) finish_flip(dev);
                const uint64_t fence = buffered && !tiled && dev->hw_flip_fenced ? dev->hw_fence(dev) : 0;
                bool queued = false;
                if (buffered && can_queue) {
                    if (!tiled && dev->pipe_resolve_host &&
                        !dev->pipe_resolve_host(dev, reinterpret_cast<uintptr_t>(src.pixels), src.size)) return abi::kErrInval;
                    if (mailbox && g_mailbox.client) {
                        cctx.dropped = g_mailbox.handle;
                        ++g_dropped;
                        g_mailbox = {};
                    }
                    if (mailbox && !flip_pending(dev)) retire_flip(dev);
                    queued = g_flip.client || queue_surface(dev, src);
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


void gpu_release(fb::FbDev* dev, uint64_t off, uint64_t bytes, bool sys, uint32_t shared, bool keyed) {
    if (shared) return g_shared.release(*g_ring, dev, shared);
    for (size_t i = 0; !sys && i < g_placed.size(); ++i)
        if (g_placed[i].off == off && g_placed[i].keyed == keyed) {
            g_placed[i] = g_placed[g_placed.size() - 1], g_placed.pop();
            if (dev->hw_bo_unplace) dev->hw_bo_unplace(dev, off, bytes);
            return;
        }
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
