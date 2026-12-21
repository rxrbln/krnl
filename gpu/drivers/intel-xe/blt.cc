// Intel Xe (DG1) BCS0 blitter on the shared execlists engine: XY_COLOR_BLT / XY_FAST_COPY_BLT and the 2D hooks
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/intel-common/render.h"
#include "regs.h"
#include "xe_tables.h"
#include "core/mem.h"
#include "core/pipe.h"

namespace fb::xe {

namespace {

// BCS0 (L/gt/intel_engine_regs.h): BLIT_CCTL and GEN12_BLT_TLB_INV_CR.
constexpr uint32_t kBase = kBcsBase, kBlitCctl = kBase + 0x204, kBltTlbInv = 0xcee4;
constexpr uint32_t kXyColorBlt = 2u << 29 | 0x50u << 22 | 3u << 20 | (7 - 2); // BLT_WRITE_RGBA
constexpr uint32_t kXyFastCopyBlt = 2u << 29 | 0x42u << 22 | (10 - 2);
// Gfx12 commands with a depth field for 8 and 16 bpp (Mesa gen120.xml, blorp_xy_block_copy_blt, isl blitter MOCS 1)
constexpr uint32_t kXyBlockCopyBlt = 2u << 29 | 0x41u << 22 | (12 - 2);
constexpr uint32_t kXyBlockCopyBltXe2 = 2u << 29 | 0x41u << 22 | (22 - 2);
constexpr uint32_t kXyFastColorBlt = 2u << 29 | 0x44u << 22 | (11 - 2);
constexpr uint32_t kBltMocs = 1u << 1 << 21;
constexpr uint32_t kXe2BltMocs = 3u << 24; // Xe2 GLOBAL_MOCS: UC is index 3
constexpr uint32_t kBltDepth32 = 3u << 24, kRopColorCopy = 0xf0u << 16;
constexpr uint32_t kRingBytes = 64 * 1024, kLrcPages = 4; // PPHWSP, 2 state pages (GEN8_LR_CONTEXT_OTHER_SIZE), WA BB

constexpr uint32_t kMaxBlockPitch = 1u << 18, kMaxPos = 0x7fff; // of XY_BLOCK_COPY_BLT

void wmb() { __atomic_thread_fence(__ATOMIC_SEQ_CST); }

Engine& bcs(Device& d) { return *d.bcs; }
void ring_emit(Device& d, uint32_t v) { ring_emit(bcs(d), v); }
void emit_invalidate(Device& d) { emit_request_start(bcs(d)); }
void emit_flush(Device& d) {
    ring_emit(d, kMiFlushDw);
    ring_emit(d, 0);
    ring_emit(d, 0);
    ring_emit(d, 0);
}
bool emit_fini(Device& d) { return request_end(bcs(d)); }
bool ring_begin(Device& d, uint32_t n) {
    return engine_order(d, bcs(d)) && ring_begin(bcs(d), n + request_overhead(bcs(d)));
}
bool wait_idle(Device& d) { return engine_idle(bcs(d)); }

void emit_color_blt(Device& d, uint64_t base, uint32_t pitch, uint32_t x, uint32_t y, uint32_t w, uint32_t h, uint32_t c) {
    ring_emit(d, kXyColorBlt);
    ring_emit(d, kBltDepth32 | kRopColorCopy | pitch);
    ring_emit(d, y << 16 | x);
    ring_emit(d, (y + h) << 16 | (x + w));
    ring_emit(d, static_cast<uint32_t>(base));
    ring_emit(d, static_cast<uint32_t>(base >> 32));
    ring_emit(d, c);
}

// Xe2 MEM_COPY (0x5a): byte-granular matrix copy with source/destination pitches (xe_migrate.c emit_mem_copy).
// Xe2 removed XY_FAST_COPY_BLT; MOCS index 3 is XE2 UC (xe_mocs.c Battlemage).
void emit_mem_copy(Device& d, uint32_t cpp, uint64_t dst, uint32_t dpitch, uint32_t dx, uint32_t dy, uint64_t src,
                   uint32_t spitch, uint32_t sx, uint32_t sy, uint32_t w, uint32_t h) {
    const uint64_t s = src + uint64_t{sy} * spitch + uint64_t{sx} * cpp;
    const uint64_t t = dst + uint64_t{dy} * dpitch + uint64_t{dx} * cpp;
    ring_emit(d, 0x56820008u); // MEM_COPY_CMD | MEM_COPY_MATRIX_COPY | (10 - 2)
    ring_emit(d, w * cpp - 1);
    ring_emit(d, h - 1);
    ring_emit(d, spitch - 1);
    ring_emit(d, dpitch - 1);
    ring_emit(d, static_cast<uint32_t>(s));
    ring_emit(d, static_cast<uint32_t>(s >> 32));
    ring_emit(d, static_cast<uint32_t>(t));
    ring_emit(d, static_cast<uint32_t>(t >> 32));
    ring_emit(d, 3u << 28 | 3u << 3); // source/destination MOCS index 3
}

void emit_fast_copy(Device& d, uint64_t dst, uint32_t dpitch, uint32_t dx, uint32_t dy, uint64_t src, uint32_t spitch,
                    uint32_t sx, uint32_t sy, uint32_t w, uint32_t h) {
    if (d.bmg) {
        emit_mem_copy(d, 4, dst, dpitch, dx, dy, src, spitch, sx, sy, w, h);
        return;
    }
    ring_emit(d, kXyFastCopyBlt);
    ring_emit(d, kBltDepth32 | dpitch);
    ring_emit(d, dy << 16 | dx);
    ring_emit(d, (dy + h) << 16 | (dx + w));
    ring_emit(d, static_cast<uint32_t>(dst));
    ring_emit(d, static_cast<uint32_t>(dst >> 32));
    ring_emit(d, sy << 16 | sx);
    ring_emit(d, spitch);
    ring_emit(d, static_cast<uint32_t>(src));
    ring_emit(d, static_cast<uint32_t>(src >> 32));
}

uint32_t depth_code(uint32_t cpp) { return (cpp == 16 ? 5u : static_cast<uint32_t>(__builtin_ctz(cpp))) << 19; } // 96 bpp is 4

// Tiling and pitch, in dwords for tiled surfaces (blorp_xy_block_copy_blt)
uint32_t surf_dword(const BltSurf& s) { return kBltMocs | (s.tiled_y ? 1u << 30 | (s.pitch / 4 - 1) : s.pitch - 1); }

// Xe2: Tile4 uses tiling 2 and pitch in dwords; linear pitch stays in bytes (blorp blit).
uint32_t surf_dword_xe2(const BltSurf& s) {
    return kXe2BltMocs | (s.tiled_y ? (2u << 30) | (s.pitch / 4 - 1) : s.pitch - 1);
}

// Xe2 surface alignment: Tile4 color uses HALIGN 32/64 bytes and VALIGN 8 (WA_22018390030);
// linear uses HALIGN 128 and VALIGN 4 (isl_gfx20_choose_image_alignment_el).
uint32_t align_dword_xe2(const BltSurf& s, uint32_t cpp) {
    if (!s.tiled_y) return 3u | 1u << 3; // HALIGN_128 | VALIGN_4
    return (cpp >= 8 ? 2u : 1u) | 2u << 3; // HALIGN_64 / HALIGN_32 | VALIGN_8
}

// isl_get_qpitch: array pitch in rows aligned to the vertical alignment, in dwords.
uint32_t qpitch_dword_xe2(uint32_t height, bool tiled) {
    const uint32_t align = tiled ? 8 : 4;
    return ((height + align - 1) & ~(align - 1u)) / 4;
}

uint32_t surface_dword_xe2(uint32_t width, uint32_t height) {
    return ((height - 1) & 0x3fffu) | (((width - 1) & 0x3fffu) << 14) | (1u << 29); // SURFTYPE_2D
}

void emit_fast_color(Device& d, uint32_t cpp, const BltSurf& to, uint32_t x, uint32_t y, uint32_t w, uint32_t h, uint32_t c) {
    if (d.bmg) { // Xe2 XY_FAST_COLOR_BLT is 16 dwords; MOCS index in 27:24, depth in 19:21
        const uint32_t width = to.tiled_y ? (to.pitch / cpp > 0x4000 ? 0x4000 : to.pitch / cpp) : 0;
        ring_emit(d, (2u << 29 | 0x44u << 22) | depth_code(cpp) | (16 - 2));
        ring_emit(d, kXe2BltMocs | (to.tiled_y ? (2u << 30) | ((to.pitch / 4 - 1) & 0x3ffffu)
                                               : (to.pitch - 1) & 0x3ffffu));
        ring_emit(d, y << 16 | x);
        ring_emit(d, (y + h) << 16 | (x + w));
        ring_emit(d, static_cast<uint32_t>(to.addr));
        ring_emit(d, static_cast<uint32_t>(to.addr >> 32));
        ring_emit(d, 0); // offsets, destination target memory = local
        ring_emit(d, c);
        for (uint32_t i = 0; i < 5; ++i) ring_emit(d, 0); // fill color[1..3], compression format, surface format
        ring_emit(d, to.tiled_y ? surface_dword_xe2(width, y + h) : 0);
        ring_emit(d, to.tiled_y ? qpitch_dword_xe2(y + h, true) << 4 : 0);
        ring_emit(d, to.tiled_y ? align_dword_xe2(to, cpp) : 0);
        return;
    }
    ring_emit(d, kXyFastColorBlt | depth_code(cpp));
    ring_emit(d, surf_dword(to));
    ring_emit(d, y << 16 | x);
    ring_emit(d, (y + h) << 16 | (x + w));
    ring_emit(d, static_cast<uint32_t>(to.addr));
    ring_emit(d, static_cast<uint32_t>(to.addr >> 32));
    ring_emit(d, 0);
    for (uint32_t i = 0; i < 4; ++i) ring_emit(d, i ? 0 : c);
}

void emit_block_copy_xe2(Device& d, uint32_t cpp, const BltSurf& to, uint32_t dx, uint32_t dy, const BltSurf& from, uint32_t sx,
                         uint32_t sy, uint32_t w, uint32_t h) {
    const uint64_t dst = to.addr, src = from.addr;
    const uint32_t dw = to.pitch / cpp > 0x4000 ? 0x4000 : to.pitch / cpp;
    const uint32_t sw = from.pitch / cpp > 0x4000 ? 0x4000 : from.pitch / cpp;
    ring_emit(d, kXyBlockCopyBltXe2 | depth_code(cpp));
    ring_emit(d, surf_dword_xe2(to));
    ring_emit(d, dy << 16 | dx);
    ring_emit(d, (dy + h) << 16 | (dx + w));
    ring_emit(d, static_cast<uint32_t>(dst));
    ring_emit(d, static_cast<uint32_t>(dst >> 32));
    ring_emit(d, 0);
    ring_emit(d, sy << 16 | sx);
    ring_emit(d, surf_dword_xe2(from));
    ring_emit(d, static_cast<uint32_t>(src));
    ring_emit(d, static_cast<uint32_t>(src >> 32));
    ring_emit(d, 0);
    for (uint32_t i = 0; i < 4; ++i) ring_emit(d, 0); // source/destination compression formats
    ring_emit(d, surface_dword_xe2(dw, dy + h));
    ring_emit(d, qpitch_dword_xe2(dy + h, to.tiled_y) << 4);
    ring_emit(d, align_dword_xe2(to, cpp));
    ring_emit(d, surface_dword_xe2(sw, sy + h));
    ring_emit(d, qpitch_dword_xe2(sy + h, from.tiled_y) << 4);
    ring_emit(d, align_dword_xe2(from, cpp));
}

void emit_block_copy(Device& d, uint32_t cpp, const BltSurf& to, uint32_t dx, uint32_t dy, const BltSurf& from, uint32_t sx,
                     uint32_t sy, uint32_t w, uint32_t h) {
    if (d.bmg) {
        if (!to.tiled_y && !from.tiled_y) {
            emit_mem_copy(d, cpp, to.addr, to.pitch, dx, dy, from.addr, from.pitch, sx, sy, w, h);
            return;
        }
        emit_block_copy_xe2(d, cpp, to, dx, dy, from, sx, sy, w, h);
        return;
    }
    const uint64_t dst = to.addr, src = from.addr;
    ring_emit(d, kXyBlockCopyBlt | depth_code(cpp));
    ring_emit(d, surf_dword(to));
    ring_emit(d, dy << 16 | dx);
    ring_emit(d, (dy + h) << 16 | (dx + w));
    ring_emit(d, static_cast<uint32_t>(dst));
    ring_emit(d, static_cast<uint32_t>(dst >> 32));
    ring_emit(d, 0);
    ring_emit(d, sy << 16 | sx);
    ring_emit(d, surf_dword(from));
    ring_emit(d, static_cast<uint32_t>(src));
    ring_emit(d, static_cast<uint32_t>(src >> 32));
    ring_emit(d, 0);
}

// Byte range [off, off + bytes) inside the pool.
// Surface bases 64-byte aligned (xe_migrate rejects others without MEM_COPY), 16-bit pitch and coordinates.
bool rect_ok(const Device& d, uint32_t cpp, uint64_t off, uint32_t pitch, uint32_t x, uint32_t y, uint32_t w, uint32_t h) {
    return w && h && !(off & 63) && pitch && !(pitch & 3) && pitch < 0x10000 && (uint64_t{x} + w) * cpp <= pitch &&
           uint64_t{x} + w <= 0x7fff && uint64_t{y} + h <= 0x7fff &&
           pool_has(d, off + uint64_t{y} * pitch, uint64_t{h - 1} * pitch + uint64_t{x + w} * cpp);
}

// The same for 32-bit words of surfaces that only the block copy reaches
bool wide_ok(const Device& d, uint64_t off, uint32_t pitch, uint32_t x, uint32_t y, uint32_t w, uint32_t h) {
    return !(off & 63) && !(pitch & 3) && pitch <= kMaxBlockPitch && (uint64_t{x} + w) * 4 <= pitch && uint64_t{y} + h <= 0x7fff &&
           pool_has(d, off + uint64_t{y} * pitch, uint64_t{h - 1} * pitch + (uint64_t{x} + w) * 4);
}

bool fill(Device& d, uint32_t cpp, uint64_t off, uint32_t pitch, uint32_t x, uint32_t y, uint32_t w, uint32_t h, uint32_t c) {
    if (!rect_ok(d, cpp, off, pitch, x, y, w, h)) return false;
    const uint32_t cmds = d.bmg ? 16 : (cpp == 4 ? 7 : 11); // Xe2 XY_FAST_COLOR_BLT is 16 dwords
    if (!ring_begin(d, cmds)) return false;
    emit_invalidate(d);
    if (cpp == 4 && !d.blt_fast32 && !d.bmg) emit_color_blt(d, d.scanout.gtt + off, pitch, x, y, w, h, c);
    else emit_fast_color(d, cpp, {d.scanout.gtt + off, pitch}, x, y, w, h, c);
    return emit_fini(d);
}

// Copies within or between surfaces; overlapping rows go in bands of |dy - sy| lines away from the overlap.
bool copy(Device& d, uint32_t cpp, uint64_t doff, uint32_t dpitch, uint32_t dx, uint32_t dy, uint64_t soff, uint32_t spitch,
          uint32_t sx, uint32_t sy, uint32_t w, uint32_t h) {
    if (!rect_ok(d, cpp, doff, dpitch, dx, dy, w, h) || !rect_ok(d, cpp, soff, spitch, sx, sy, w, h)) return false;
    const uint64_t dfirst = doff + uint64_t{dy} * dpitch + dx * cpp, sfirst = soff + uint64_t{sy} * spitch + sx * cpp;
    const uint64_t dend = doff + uint64_t{dy + h - 1} * dpitch + uint64_t{dx + w} * cpp;
    const uint64_t send = soff + uint64_t{sy + h - 1} * spitch + uint64_t{sx + w} * cpp;
    uint32_t band = h;
    bool down = false;
    if (dfirst < send && sfirst < dend) {
        if (doff != soff || dpitch != spitch || dy == sy) return false; // same-row overlap: CPU path
        band = dy > sy ? dy - sy : sy - dy;
        down = dy > sy;
    }
    const uint32_t bands = (h + band - 1) / band;
    constexpr uint32_t kBandsPerRequest = 256;
    const uint32_t band_dwords = d.bmg ? 26 : 16; // Xe2 block copy is 22 dwords plus flush
    for (uint32_t first = 0; first < bands; first += kBandsPerRequest) {
        const uint32_t n_bands = bands - first > kBandsPerRequest ? kBandsPerRequest : bands - first;
        if (!ring_begin(d, n_bands * band_dwords)) return false;
        emit_invalidate(d);
        for (uint32_t i = first; i < first + n_bands; ++i) {
            const uint32_t y0 = (down ? bands - 1 - i : i) * band, n = y0 + band > h ? h - y0 : band;
            const uint64_t dst = d.scanout.gtt + doff, src = d.scanout.gtt + soff;
            if (cpp == 4) emit_fast_copy(d, dst, dpitch, dx, dy + y0, src, spitch, sx, sy + y0, w, n);
            else emit_block_copy(d, cpp, {dst, dpitch}, dx, dy + y0, {src, spitch}, sx, sy + y0, w, n);
            if (bands > 1) emit_flush(d);
        }
        if (!emit_fini(d)) return false;
    }
    return true;
}

// ---- FbDev hooks: offsets are relative to FbDev::pixels (the pool) ----

gpu::pipe::Mem rows(uint64_t off, uint32_t pitch, uint32_t y, uint32_t h) {
    return {off + uint64_t{y} * pitch, uint64_t{h} * pitch};
}

// Shadows of the render engine follow 2D access: newer depth is written back first, textures are uploaded again.
bool before_read(Device& d, const gpu::pipe::Mem& m) { return !d.r3d || before_gpu_read(d, m); }
bool before_write(Device& d, const gpu::pipe::Mem& m) { return !d.r3d || before_gpu_write(d, m); }
bool wrote(Device& d, const gpu::pipe::Mem& m) {
    if (d.r3d) shadows_gpu_wrote(d, m);
    return true;
}

bool fill_area(Device& d, uint32_t cpp, uint64_t off, uint32_t pitch, uint32_t x, uint32_t y, uint32_t w, uint32_t h,
               uint32_t c) {
    const gpu::pipe::Mem m = rows(off, pitch, y, h);
    return rect_ok(d, cpp, off, pitch, x, y, w, h) && before_write(d, m) && fill(d, cpp, off, pitch, x, y, w, h, c) &&
           wrote(d, m);
}

bool copy_area(Device& d, uint32_t cpp, uint64_t doff, uint32_t dpitch, uint32_t dx, uint32_t dy, uint64_t soff,
               uint32_t spitch, uint32_t sx, uint32_t sy, uint32_t w, uint32_t h) {
    const gpu::pipe::Mem dm = rows(doff, dpitch, dy, h), sm = rows(soff, spitch, sy, h);
    if (!rect_ok(d, cpp, doff, dpitch, dx, dy, w, h) || !rect_ok(d, cpp, soff, spitch, sx, sy, w, h) || !before_write(d, dm))
        return false;
    if (const Shadow* t = d.r3d ? tiled_newer(d, soff, spitch, cpp) : nullptr; t && sx + w <= t->width && sy + h <= t->height &&
        blt_copy(d, cpp, {d.scanout.gtt + doff, dpitch}, dx, dy, {t->mem.gtt, t->pitch, true}, sx, sy, w, h))
        return wrote(d, dm);
    return before_read(d, sm) &&
           copy(d, cpp, doff, dpitch, dx, dy, soff, spitch, sx, sy, w, h) && wrote(d, dm);
}

bool fill_rect_hook(FbDev* self, uint32_t dst_off, uint32_t pitch_px, uint32_t x, uint32_t y, uint32_t w, uint32_t h,
                    uint32_t rgb) {
    return fill_area(dev(self), 4, dst_off, pitch_px * 4, x, y, w, h, rgb & 0x00ffffff);
}

bool blit_2d_hook(FbDev* self, uint32_t dst_off, uint32_t src_off, uint32_t pitch_px, uint32_t dx, uint32_t dy,
                  uint32_t sx, uint32_t sy, uint32_t w, uint32_t h) {
    Device& d = dev(self);
    if (copy_area(d, 4, dst_off, pitch_px * 4, dx, dy, src_off, pitch_px * 4, sx, sy, w, h)) return true;
    (void)gpu_idle(d); // the CPU fallback must see earlier GPU work
    return false;
}

// Reads of video memory cross the bus one by one, so the blitter copies the texels to system memory first.
bool read_rect_hook(FbDev* self, uint64_t vram_off, uint32_t level_off, uint32_t pitch, uint32_t x, uint32_t y, uint32_t w,
                    uint32_t h, uint32_t* dst) {
    const uint64_t off = vram_off + level_off;
    Device& d = dev(self);
    if (off >= sys_pool(d)) return false; // the CPU reads system memory itself
    constexpr uint32_t kMinTexels = 64, kMaxSmallReads = 8, kColumn = 8192;
    constexpr uint32_t kSlots = 4, kSlotBytes = 512u << 10; // the GPU fills some while the CPU empties others
    // Pitches from 64 KiB need the block copy, which takes positions within a column
    const bool wide = pitch >= 0x10000 || uint64_t{x} + w > 0x7fff;
    if (!d.bcs->ok || !w || !h || (wide ? !d.blt_tiled || !wide_ok(d, off, pitch, x, y, w, h) : !rect_ok(d, 4, off, pitch, x, y, w, h)))
        return false;
    const bool small = uint64_t{w} * h < kMinTexels;
    Shadow* t = d.r3d ? tiled_newer(d, off, pitch, 4) : nullptr;
    // many small reads in a row are cheaper from the linear texels
    if (t && (x + w > t->width || y + h > t->height || (small && ++t->small_reads > kMaxSmallReads))) t = nullptr;
    if (!t && small) return false;
    if (!t && d.r3d && !before_cpu_access(d, gpu::pipe::Mem{off, uint64_t{pitch} * (y + h)}, false)) return false;
    SysMem& m = d.readback;
    if (!m.size && !sysmem_alloc(d, m, kSlots * kSlotBytes, d.ggtt_heap)) {
        d.log("blt: no system memory for pixel reads, using the CPU");
        self->hw_read_rect = nullptr;
        return false;
    }
    struct Part { uint32_t seqno, x, y, w, h, row; } parts[kSlots]; // by slot
    uint32_t head = 0, tail = 0;                                    // parts requested and copied out
    auto take = [&] {
        const uint32_t slot = tail++ % kSlots;
        const Part& p = parts[slot];
        if (!engine_wait(*d.bcs, p.seqno)) return false;
        const uint8_t* from = m.cpu + size_t{slot} * kSlotBytes;
        for (uint32_t i = 0; i < p.h; ++i)
            __builtin_memcpy(dst + size_t{p.y + i} * w + p.x, from + size_t{i} * p.row, size_t{p.w} * 4);
        return true;
    };
    for (uint32_t cx = 0, cw = 0; cx < w; cx += cw) {
        cw = w - cx < kColumn ? w - cx : kColumn;
        const uint32_t row = (cw * 4 + 63) & ~63u, rows = kSlotBytes / row, sx = x + cx;
        for (uint32_t at = 0, n = 0; at < h; at += n) {
            n = h - at < rows ? h - at : rows;
            if (head - tail == kSlots && !take()) return false;
            const uint32_t slot = head % kSlots;
            const uint64_t to = m.gtt + uint64_t{slot} * kSlotBytes;
            if (t) {
                if (!blt_copy(d, 4, {to, row}, 0, 0, {t->mem.gtt, t->pitch, true}, sx, y + at, cw, n)) return false;
            } else if (wide) {
                const uint64_t from = d.scanout.gtt + off + uint64_t{sx & ~15u} * 4; // bases are 64-byte aligned
                if (!blt_copy(d, 4, {to, row}, 0, 0, {from, pitch}, sx & 15, y + at, cw, n)) return false;
            } else {
                if (!ring_begin(d, 10)) return false;
                emit_invalidate(d);
                emit_fast_copy(d, to, row, 0, 0, d.scanout.gtt + off, pitch, sx, y + at, cw, n);
                if (!emit_fini(d)) return false;
            }
            parts[slot] = {request_seqno(*d.bcs), cx, at, cw, n, row};
            ++head;
        }
    }
    while (tail != head)
        if (!take()) return false;
    return true;
}

bool cpp_ok(const Device& d, uint32_t cpp) { return cpp == 4 || ((cpp == 1 || cpp == 2) && d.blt_narrow); }

bool fill_area_hook(FbDev* self, const Area& a, uint32_t w, uint32_t h, uint32_t bytes, uint32_t pixel) {
    Device& d = dev(self);
    return cpp_ok(d, bytes) && fill_area(d, bytes, a.off, a.pitch, a.x, a.y, w, h, pixel);
}

bool copy_area_hook(FbDev* self, const Area& dst, const Area& src, uint32_t w, uint32_t h, uint32_t bytes) {
    Device& d = dev(self);
    return cpp_ok(d, bytes) && copy_area(d, bytes, dst.off, dst.pitch, dst.x, dst.y, src.off, src.pitch, src.x, src.y, w, h);
}

void wait_idle_hook(FbDev* self) { (void)wait_idle(dev(self)); }

// First request: BLIT_CCTL MOCS for blitter commands without a MOCS field (gen12_ctx_gt_mocs_init).
bool first_request(Device& d) {
    if (!ring_begin(d, 4)) return false;
    emit_invalidate(d);
    ring_emit(d, kMiLri1);
    ring_emit(d, kBlitCctl);
    // BLIT_CCTL MOCS index: DG1 UC is 1, Xe2 UC is 3 (xe_mocs.c)
    ring_emit(d, d.bmg ? (3u << 1 << 8 | 3u << 1) : (1u << 1 << 8 | 1u << 1));
    ring_emit(d, kMiNoop);
    return emit_fini(d) && wait_idle(d);
}

// Fill and copy in a scratch area of the pool, checked by the CPU.
bool self_test(Device& d) {
    constexpr uint32_t kW = 64, kH = 16, kPitch = kW * 4;
    const uint64_t off = (d.scanout.size - 2 * kPitch * kH) & ~(kPage - 1);
    volatile uint32_t* p = reinterpret_cast<volatile uint32_t*>(cpu_ptr(d, d.scanout.lmem + off));
    for (uint32_t i = 0; i < 2 * kW * kH; ++i) p[i] = 0;
    wmb();
    if (!fill(d, 4, off, kPitch, 8, 2, 32, 8, 0x00a5c3e1) ||
        !copy(d, 4, off + kPitch * kH, kPitch, 0, 0, off, kPitch, 0, 0, kW, kH) || !wait_idle(d))
        return false;
    for (uint32_t y = 0; y < kH; ++y)
        for (uint32_t x = 0; x < kW; ++x) {
            const uint32_t want = x >= 8 && x < 40 && y >= 2 && y < 10 ? 0x00a5c3e1 : 0;
            if (abi::le32_to_cpu(p[y * kW + x]) != want || abi::le32_to_cpu(p[kW * kH + y * kW + x]) != want) {
                d.log("blt: self-test mismatch at x ", x, " y ", y);
                return false;
            }
        }
    return true;
}

// Fast colour fill, and a copy to another pitch at odd positions; untouched bytes must keep their value.
bool fast_test(Device& d, uint32_t cpp) {
    constexpr uint32_t kPitch = 192, kPitch2 = 256, kH = 12, kGap = kPitch * kH;
    const uint64_t off = (d.scanout.size - 2 * kPage) & ~uint64_t{kPage - 1};
    volatile uint8_t* p = cpu_ptr(d, d.scanout.lmem + off);
    for (uint32_t i = 0; i < kGap + kPitch2 * kH; ++i) p[i] = 0x11;
    wmb();
    if (!fill(d, cpp, off, kPitch, 3, 2, 37, 7, 0xa5c3) ||
        !copy(d, cpp, off + kGap, kPitch2, 5, 3, off, kPitch, 1, 1, 41, 9) || !wait_idle(d))
        return false;
    auto want = [&](uint32_t x, uint32_t y, uint32_t b) -> uint8_t {
        return x >= 3 && x < 40 && y >= 2 && y < 9 ? static_cast<uint8_t>(0xa5c3 >> 8 * b) : 0x11; // 32 bpp: upper bytes 0
    };
    for (uint32_t y = 0; y < kH; ++y)
        for (uint32_t i = 0; i < kPitch2; ++i) {
            const uint32_t x = i / cpp, b = i % cpp;
            const bool copied = x >= 5 && x < 46 && y >= 3 && y < 12;
            if ((i < kPitch && p[y * kPitch + i] != want(x, y, b)) ||
                p[kGap + y * kPitch2 + i] != (copied ? want(x - 4, y - 2, b) : 0x11)) {
                d.log("blt: fast colour self-test mismatch, bytes per pixel ", cpp);
                return false;
            }
        }
    return true;
}

// Linear to tiles and back at odd positions, and a fill of tiles; the CPU checks the tiles (128 bytes x 32 rows:
// Y-tile 16-byte columns, or Xe2 Tile4 with 16/64-byte column blocks reordered).
bool tiled_test(Device& d, uint32_t cpp) {
    constexpr uint32_t kPitch = 256, kH = 64, kBytes = kPitch * kH, kRow = 37, kRows = 45;
    const uint64_t off = (d.scanout.size - 3 * kBytes) & ~uint64_t{kPage - 1}, va = d.scanout.gtt + off;
    const uint32_t n = kRow * 4 / cpp, ax = 8 / cpp, bx = 32 / cpp;
    volatile uint8_t* p = cpu_ptr(d, d.scanout.lmem + off);
    for (uint32_t i = 0; i < 3 * kBytes; ++i) p[i] = i < kBytes ? static_cast<uint8_t>(i * 7 + i / kPitch * 13) : 0x55;
    wmb();
    auto tiled_off = [&](uint32_t x, uint32_t y) {
        const uint32_t base = y / 32 * kPitch * 32 + x / 128 * 4096;
        const uint32_t tx = x % 128, ty = y % 32;
        if (d.bmg) // Tile4: v4 v3 u6 v2 u5 u4 v1 v0 u3 u2 u1 u0 (isl tile4_swiz)
            return base + ((tx & 0xf) | ((ty & 3) << 4) | (((tx >> 4) & 3) << 6) | (((ty >> 2) & 1) << 8) |
                           (((tx >> 6) & 1) << 9) | (((ty >> 3) & 3) << 10));
        return base + (tx / 16 * 512 + ty * 16 + tx % 16);
    };
    if (!blt_copy(d, cpp, {va + kBytes, kPitch, true}, bx, 3, {va, kPitch}, ax, 1, n, kRows) ||
        !blt_copy(d, cpp, {va + 2 * kBytes, kPitch}, ax, 1, {va + kBytes, kPitch, true}, bx, 3, n, kRows) || !wait_idle(d))
        return false;
    for (uint32_t y = 0; y < kH; ++y)
        for (uint32_t x = 0; x < kPitch; ++x) {
            const uint8_t t = p[kBytes + tiled_off(x, y)], b = p[2 * kBytes + y * kPitch + x];
            const uint32_t tx = x / cpp, sx = tx - bx + ax, sy = y - 2;
            const bool in_t = tx >= bx && tx < bx + n && y >= 3 && y < 3 + kRows;
            const bool in_b = tx >= ax && tx < ax + n && y >= 1 && y < 1 + kRows;
            if (t != (in_t ? p[sy * kPitch + sx * cpp + x % cpp] : 0x55) || b != (in_b ? p[y * kPitch + x] : 0x55)) {
                d.log(d.bmg ? "blt: Tile4 self-test mismatch, bytes per pixel " : "blt: Y tile self-test mismatch, bytes per pixel ", cpp);
                return false;
            }
        }
    if (cpp > 4) return true;
    if (!blt_fill(d, cpp, {va + kBytes, kPitch, true}, ax + 1, 2, n, kRows, 0x1234a5c3) || !wait_idle(d)) return false;
    for (uint32_t y = 2; y < 2 + kRows; ++y)
        for (uint32_t x = (ax + 1) * cpp; x < (ax + 1 + n) * cpp; ++x) {
            if (p[kBytes + tiled_off(x, y)] == static_cast<uint8_t>(0x1234a5c3 >> 8 * (x % cpp))) continue;
            d.log(d.bmg ? "blt: Tile4 fill mismatch, bytes per pixel " : "blt: Y tile fill mismatch, bytes per pixel ", cpp);
            return false;
        }
    return true;
}

} // namespace

bool blt_copy(Device& d, uint32_t bytes, const BltSurf& dst, uint32_t dx, uint32_t dy, const BltSurf& src, uint32_t sx,
              uint32_t sy, uint32_t w, uint32_t h) {
    if (!w || !h || dst.pitch > kMaxBlockPitch || src.pitch > kMaxBlockPitch || (dst.addr | src.addr) & 63 || dx + w > kMaxPos ||
        sx + w > kMaxPos || dy + h > kMaxPos || sy + h > kMaxPos)
        return false;
    if (d.bmg && (dst.tiled_y || src.tiled_y) && // Xe2 Tile4 surface state has 14-bit dimensions
        (dx + w > 0x4000 || dy + h > 0x4000 || sx + w > 0x4000 || sy + h > 0x4000))
        return false;
    uint32_t band = h; // overlapping rows go in bands away from the overlap
    const bool down = dy > sy;
    if (dst.addr == src.addr && dx < sx + w && sx < dx + w && dy < sy + h && sy < dy + h && !(band = down ? dy - sy : sy - dy)) return false;
    constexpr uint32_t kBandsPerRequest = 256;
    const uint32_t band_dwords = d.bmg ? 26 : 16; // Xe2 block copy is 22 dwords plus flush
    const uint32_t bands = (h + band - 1) / band;
    for (uint32_t first = 0; first < bands; first += kBandsPerRequest) {
        const uint32_t n = bands - first < kBandsPerRequest ? bands - first : kBandsPerRequest;
        if (!ring_begin(d, n * band_dwords)) return false;
        emit_invalidate(d);
        for (uint32_t i = first; i < first + n; ++i) {
            const uint32_t y = (down ? bands - 1 - i : i) * band;
            emit_block_copy(d, bytes, dst, dx, dy + y, src, sx, sy + y, w, h - y < band ? h - y : band);
            if (bands > 1) emit_flush(d);
        }
        if (!emit_fini(d)) return false;
    }
    return true;
}

bool blt_fill(Device& d, uint32_t bytes, const BltSurf& dst, uint32_t x, uint32_t y, uint32_t w, uint32_t h, uint32_t pixel) {
    const uint32_t cmds = d.bmg ? 16 : 11;
    if (!w || !h || dst.pitch > kMaxBlockPitch || dst.addr & 63 || x + w > kMaxPos || y + h > kMaxPos ||
        (d.bmg && dst.tiled_y && (x + w > 0x4000 || y + h > 0x4000)) || !ring_begin(d, cmds))
        return false;
    emit_invalidate(d);
    emit_fast_color(d, bytes, dst, x, y, w, h, pixel);
    return emit_fini(d);
}

bool blt_init(Device& d) {
    auto* e = gpu::make<Engine>();
    if (!e) return d.fail("blt: out of memory");
    e->name = "bcs0", e->kind = EngineKind::kCopy, e->base = kBase, e->tlb_inv = kBltTlbInv;
    e->offsets = d.bmg ? tables::kXe2BcsOffsets : tables::kGen12XcsOffsets;
    e->lrc_pages = d.bmg ? 2 : kLrcPages; // Xe2: PPHWSP + 1 state page (xe_gt_lrc_size)
    e->ring_bytes = kRingBytes;
    e->setup = first_request;
    d.bcs = e;
    if (!engine_start(d, *e)) return false;
    if (!first_request(d)) return d.fail("blt: first request did not complete");
    if (!self_test(d)) {
        e->ok = false;
        return d.fail("blt: self-test failed");
    }
    d.blt_narrow = fast_test(d, 1) && fast_test(d, 2);
    d.blt_fast32 = true, d.blt_fast32 = fast_test(d, 4);
    d.blt_tiled = true;
    for (uint32_t cpp = 1; cpp <= 16; cpp *= 2) d.blt_tiled = d.blt_tiled && tiled_test(d, cpp);
    if (!e->ok) return d.fail("blt: fast colour or block copy commands did not complete");
    d.log("blt: BCS0 up, self-test ok, seqno ", e->seqno);
    return true;
}

// Linear copies as 32 bpp rows of 4096 pixels; unaligned or overlapping ranges use the CPU after a wait.
bool blt_copy_linear(Device& d, uint64_t dst, uint64_t src, uint64_t bytes) {
    if (!pool_has(d, dst, bytes) || !pool_has(d, src, bytes)) return false;
    constexpr uint32_t kRow = 16384, kRowsPerCopy = 0x4000;
    const bool overlap = dst < src + bytes && src < dst + bytes;
    if (!overlap && !((dst | src) & 63) && !(bytes & 3)) {
        const uint64_t rows = bytes / kRow, rest = bytes - rows * kRow;
        bool ok = true;
        for (uint64_t r = 0; ok && r < rows; r += kRowsPerCopy) {
            const uint32_t n = rows - r > kRowsPerCopy ? kRowsPerCopy : static_cast<uint32_t>(rows - r);
            ok = copy(d, 4, dst + r * kRow, kRow, 0, 0, src + r * kRow, kRow, 0, 0, kRow / 4, n);
        }
        if (ok && rest)
            ok = copy(d, 4, dst + rows * kRow, kRow, 0, 0, src + rows * kRow, kRow, 0, 0, static_cast<uint32_t>(rest / 4), 1);
        if (ok) return true;
    }
    if (!gpu_idle(d)) return false;
    volatile uint8_t *to = pool_cpu(d, dst), *from = pool_cpu(d, src);
    if (!to || !from) return false;
    if (dst < src)
        for (uint64_t i = 0; i < bytes; ++i) to[i] = from[i];
    else
        for (uint64_t i = bytes; i--;) to[i] = from[i];
    return true;
}

// Unscaled copies between linear surfaces of one 8, 16 or 32-bit format.
bool blt_blit(Device& d, const gpu::pipe::Surface& ds, const gpu::pipe::Rect& dr, const gpu::pipe::Surface& ss,
              const gpu::pipe::Rect& sr) {
    const uint32_t bytes = gpu::pipe::fmt_info(ds.fmt).bytes, n = bytes > 4 ? bytes / 4 : 1, cpp = bytes / n;
    if (!d.bcs || !d.bcs->ok || ds.fmt != ss.fmt || !cpp_ok(d, cpp) ||
        gpu::pipe::fmt_info(ds.fmt).compressed || !ds.pitch || !ss.pitch || dr.w != sr.w || dr.h != sr.h)
        return false;
    return copy(d, cpp, ds.mem.vram, ds.pitch, dr.x * n, dr.y, ss.mem.vram, ss.pitch, sr.x * n, sr.y, dr.w * n, dr.h);
}

bool blt_wait_idle(Device& d) { return d.bcs && d.bcs->ok && wait_idle(d); }

void blt_hook(Device& d) {
    FbDev& b = d.base;
    b.hw_2d_accel = true;
    b.hw_fill_rect = fill_rect_hook;
    b.hw_blit_2d = blit_2d_hook;
    b.hw_read_rect = read_rect_hook;
    b.hw_fill_area = fill_area_hook;
    b.hw_copy_area = copy_area_hook;
    b.hw_wait_idle = wait_idle_hook;
}

} // namespace fb::xe
