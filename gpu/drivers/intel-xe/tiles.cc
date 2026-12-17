// Intel Xe (DG1) colour buffers in Y tiles: their layout, 2D operations, linear rows for the CPU, and showing them
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "display.h"
#include "drivers/intel-common/render.h"
#include "core/mem.h"

namespace fb::xe {

namespace {

namespace P = gpu::pipe;

constexpr uint32_t kTileRow = 128, kTileRows = 32, kMaxPlaneWidth = 5120;

bool color_layout_hook(FbDev* self, ColorSurf& s) {
    const Device& d = dev(self);
    const uint32_t dim = hw_caps(d).max_dim, bytes = P::fmt_info(s.fmt).bytes;
    if (!s.width || !s.height || s.width > dim || s.height > dim || !fmt_render(s.fmt) || !bytes || bytes & (bytes - 1)) return false;
    if (s.use & abi::kTexUseScanout) {
        if (s.fmt != P::PipeFmt::kB8G8R8A8Unorm && s.fmt != P::PipeFmt::kB8G8R8A8Srgb) return false; // the plane's
        s.shows = s.width <= kMaxPlaneWidth;
    }
    s.tiling = kTilesY, s.pitch = (s.width * bytes + kTileRow - 1) & ~(kTileRow - 1), s.align = kPage;
    s.bytes = uint64_t{s.pitch} * ((s.height + kTileRows - 1) & ~(kTileRows - 1));
    return true;
}

bool color_show_hook(FbDev* self, const ColorSurf& s, bool vsync) {
    Device& d = dev(self);
    if (s.tiling != kTilesY || !s.shows || s.width != d.base.width || s.height < d.base.height || !pool_has(d, s.vram_off, s.bytes)) return false;
    if ((d.r3d && !before_gpu_read(d, {s.vram_off, s.bytes})) || !gpu_idle(d)) return false;
    if (disp(d).active && !plane_flip(d, {d.scanout.gtt + s.vram_off, s.pitch, true}, vsync)) return false;
    d.shown = s.vram_off;
    return true;
}

BltSurf blt_surf(const Device& d, const ColorSurf& s) { return {pool_gtt(d) + s.vram_off, s.pitch, s.tiling == kTilesY}; }
P::Mem mem_of(const ColorSurf& s) { return {s.vram_off, s.tiling ? s.bytes : uint64_t{s.pitch} * s.height}; }

bool color_2d_hook(FbDev* self, const ColorOp& op) {
    Device& d = dev(self);
    if (!d.bcs->ok || (d.r3d && !before_gpu_write(d, mem_of(*op.dst)))) return false;
    bool ok = false;
    if (op.kind == ColorOpKind::kFill) {
        ok = op.bytes <= 4 && blt_fill(d, op.bytes, blt_surf(d, *op.dst), op.x, op.y, op.w, op.h, op.pixel);
    } else if (op.kind == ColorOpKind::kCopy) {
        ok = (!d.r3d || before_gpu_read(d, mem_of(*op.src))) &&
             blt_copy(d, op.bytes, blt_surf(d, *op.dst), op.x, op.y, blt_surf(d, *op.src), op.sx, op.sy, op.w, op.h);
    }
    if (ok && d.r3d) shadows_gpu_wrote(d, mem_of(*op.dst));
    return ok;
}

// The CPU sees no linear rows of tiles in LMEM, and reads it slowly: the blitter copies the rectangle to system memory and back.
bool color_cpu_begin_hook(FbDev* self, const ColorSurf& s, const P::Rect& r, bool keep, CpuRows& out) {
    Device& d = dev(self);
    const uint32_t bytes = P::fmt_info(s.fmt).bytes, row = (r.w * bytes + 63) & ~63u;
    if (s.tiling != kTilesY || !pool_has(d, s.vram_off, s.bytes) || !r.w || !r.h || r.x > s.width || r.w > s.width - r.x || r.y > s.height ||
        r.h > s.height - r.y || !d.bcs->ok || !gpu_idle(d))
        return false;
    if (d.cpu_rows.size < uint64_t{row} * r.h) {
        sysmem_free(d, d.cpu_rows, d.ggtt_heap);
        if (!sysmem_alloc(d, d.cpu_rows, uint64_t{row} * r.h, d.ggtt_heap)) return false;
    }
    if (keep && ((d.r3d && !before_gpu_read(d, mem_of(s))) ||
                 !blt_copy(d, bytes, {d.cpu_rows.gtt, row}, 0, 0, blt_surf(d, s), r.x, r.y, r.w, r.h) || !blt_wait_idle(d)))
        return false;
    out = {d.cpu_rows.cpu, row};
    return true;
}

void color_cpu_end_hook(FbDev* self, const ColorSurf& s, const P::Rect& r, bool written) {
    Device& d = dev(self);
    const uint32_t bytes = P::fmt_info(s.fmt).bytes, row = (r.w * bytes + 63) & ~63u;
    if (!written) return;
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
    if ((d.r3d && !before_gpu_write(d, mem_of(s))) ||
        !blt_copy(d, bytes, blt_surf(d, s), r.x, r.y, {d.cpu_rows.gtt, row}, 0, 0, r.w, r.h) || !blt_wait_idle(d))
        d.log("blt: pixels of the CPU did not reach a tiled buffer");
}

} // namespace

void color_hooks(Device& d) {
    if (!d.r3d || !d.r3d->ok || !d.bcs || !d.bcs->ok || !d.blt_tiled) return;
    FbDev& b = d.base;
    b.tile_scanout = false; // not tried on hardware yet
    b.color_layout = color_layout_hook, b.color_show = color_show_hook, b.color_2d = color_2d_hook;
    b.color_cpu_begin = color_cpu_begin_hook, b.color_cpu_end = color_cpu_end_hook;
}

} // namespace fb::xe
