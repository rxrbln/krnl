// Intel Gen6 to Gen7.5 blitter: fills, copies, text and pixel reads
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/intel-common/render.h"
#include "regs.h"
#include "core/mem.h"
#include "core/pipe.h"

namespace fb::gen6 {

namespace {

constexpr uint32_t kMaxPos = 0x7fff, kMaxPitch = 0x7fff;

uint32_t depth(uint32_t bytes) { return (bytes == 4 ? 3u : bytes == 2 ? 1u : 0u) << 24; }
uint32_t rgba(uint32_t bytes) { return bytes == 4 ? reg::kBltRgba : 0u; }

struct Surf {
    uint64_t off; // in the pool
    uint32_t pitch, x, y;
    bool tiled = false; // X tiles
};

// Whole rows of tiles
gpu::pipe::Mem rows(const Surf& s, uint32_t h) {
    const uint64_t round = s.tiled ? kTileXRows - 1 : 0, y0 = s.y & ~round, y1 = (uint64_t{s.y} + h + round) & ~round;
    return {s.off + y0 * s.pitch, (y1 - y0) * s.pitch};
}

// From the first to the last byte
gpu::pipe::Mem extent(const Surf& s, uint32_t w, uint32_t h, uint32_t bytes) {
    if (s.tiled) return rows(s, h);
    return {s.off + uint64_t{s.y} * s.pitch + uint64_t{s.x} * bytes, uint64_t{h - 1} * s.pitch + uint64_t{w} * bytes};
}

uint32_t pitch_field(const Surf& s) { return s.tiled ? s.pitch / 4 : s.pitch; }

bool rect_ok(const Device& d, const Surf& s, uint32_t w, uint32_t h, uint32_t bytes) {
    if (!w || !h || (bytes != 1 && bytes != 2 && bytes != 4) || s.off % (s.tiled ? kPage : bytes) ||
        s.pitch % (s.tiled ? kTileX : 4) || pitch_field(s) > kMaxPitch) return false;
    const gpu::pipe::Mem m = extent(s, w, h, bytes);
    return uint64_t{s.x} + w <= kMaxPos && uint64_t{s.y} + h <= kMaxPos && (uint64_t{s.x} + w) * bytes <= s.pitch &&
           pool_has(d, m.vram, m.size);
}

void emit_rect(Engine& e, uint32_t x, uint32_t y, uint32_t w, uint32_t h) {
    ring_emit(e, y << 16 | x);
    ring_emit(e, (y + h) << 16 | (x + w));
}

// Space in the ring once the render engine has finished
bool begin(Device& d, uint32_t dwords) { return engine_order(d, *d.bcs) && ring_begin(*d.bcs, dwords); }

// The render engine's copies of surfaces follow 2D access
bool before_write(Device& d, const gpu::pipe::Mem& m) { return !d.r3d || before_gpu_write(d, m); }
bool before_read(Device& d, const gpu::pipe::Mem& m) { return !d.r3d || before_gpu_read(d, m); }
bool wrote(Device& d, const gpu::pipe::Mem& m) {
    if (d.r3d) shadows_gpu_wrote(d, m);
    return true;
}

bool fill(Device& d, const Surf& s, uint32_t w, uint32_t h, uint32_t bytes, uint32_t pixel) {
    if (!rect_ok(d, s, w, h, bytes) || !begin(d, 6)) return false;
    ring_emit(*d.bcs, reg::kXyColorBlt | rgba(bytes) | (s.tiled ? reg::kBltDstTiled : 0u));
    ring_emit(*d.bcs, depth(bytes) | reg::kRopColorCopy | pitch_field(s));
    emit_rect(*d.bcs, s.x, s.y, w, h);
    ring_emit(*d.bcs, d.pool + static_cast<uint32_t>(s.off));
    ring_emit(*d.bcs, pixel);
    ring_submit(*d.bcs);
    return true;
}

bool emit_copy(Device& d, uint32_t dst, const Surf& to, const Surf& from, uint32_t w, uint32_t h, uint32_t bytes) {
    if (!begin(d, 8)) return false;
    ring_emit(*d.bcs, reg::kXySrcCopyBlt | rgba(bytes) | (to.tiled ? reg::kBltDstTiled : 0u) | (from.tiled ? reg::kBltSrcTiled : 0u));
    ring_emit(*d.bcs, depth(bytes) | reg::kRopSrcCopy | pitch_field(to));
    emit_rect(*d.bcs, to.x, to.y, w, h);
    ring_emit(*d.bcs, dst);
    ring_emit(*d.bcs, from.y << 16 | from.x);
    ring_emit(*d.bcs, pitch_field(from));
    ring_emit(*d.bcs, d.pool + static_cast<uint32_t>(from.off));
    ring_submit(*d.bcs);
    return true;
}

bool copy(Device& d, const Surf& to, const Surf& from, uint32_t w, uint32_t h, uint32_t bytes) {
    if (!rect_ok(d, to, w, h, bytes) || !rect_ok(d, from, w, h, bytes)) return false;
    const gpu::pipe::Mem a = extent(to, w, h, bytes), b = extent(from, w, h, bytes);
    const bool overlap = a.vram < b.vram + b.size && b.vram < a.vram + a.size;
    // The engine picks the direction from the coordinates, which only tell within one surface.
    // SNB PRM vol. 1 part 5, 1.7.1: overlapping rows must not share a cache line.
    if (overlap && d.snb() && (to.pitch & 63)) return false;
    if (overlap && !((to.tiled ? d.overlap_x : d.overlap) && to.off == from.off && to.pitch == from.pitch && to.tiled == from.tiled))
        return false;
    return emit_copy(d, d.pool + static_cast<uint32_t>(to.off), to, from, w, h, bytes);
}

bool fill_area(Device& d, const Surf& s, uint32_t w, uint32_t h, uint32_t bytes, uint32_t pixel) {
    const gpu::pipe::Mem m = rows(s, h);
    return rect_ok(d, s, w, h, bytes) && before_write(d, m) && fill(d, s, w, h, bytes, pixel) && wrote(d, m);
}

bool copy_area(Device& d, const Surf& to, const Surf& from, uint32_t w, uint32_t h, uint32_t bytes) {
    if (!rect_ok(d, to, w, h, bytes) || !rect_ok(d, from, w, h, bytes)) return false;
    const gpu::pipe::Mem m = rows(to, h);
    return before_write(d, m) && before_read(d, rows(from, h)) && copy(d, to, from, w, h, bytes) && wrote(d, m);
}

bool fill_rect_hook(FbDev* self, uint32_t off, uint32_t pitch_px, uint32_t x, uint32_t y, uint32_t w, uint32_t h, uint32_t rgb) {
    return fill_area(dev(self), {off, pitch_px * 4, x, y}, w, h, 4, rgb & 0xffffffu);
}

bool blit_2d_hook(FbDev* self, uint32_t dst, uint32_t src, uint32_t pitch_px, uint32_t dx, uint32_t dy, uint32_t sx, uint32_t sy,
                  uint32_t w, uint32_t h) {
    Device& d = dev(self);
    if (copy_area(d, {dst, pitch_px * 4, dx, dy}, {src, pitch_px * 4, sx, sy}, w, h, 4)) return true;
    (void)gpu_idle(d); // the CPU does it instead
    return false;
}

bool fill_area_hook(FbDev* self, const Area& a, uint32_t w, uint32_t h, uint32_t bytes, uint32_t pixel) {
    return fill_area(dev(self), {a.off, a.pitch, a.x, a.y}, w, h, bytes, pixel);
}

bool copy_area_hook(FbDev* self, const Area& to, const Area& from, uint32_t w, uint32_t h, uint32_t bytes) {
    return copy_area(dev(self), {to.off, to.pitch, to.x, to.y}, {from.off, from.pitch, from.x, from.y}, w, h, bytes);
}

// The bitmap travels in the command, its rows padded to 16 bits. The length field has 8 bits: tall ones take several.
bool mono(Device& d, const Surf& s, uint32_t w, uint32_t h, uint32_t fg, uint32_t bg, const uint8_t* bits, size_t len) {
    // Longer immediate payloads corrupt terminal glyphs on Sandy Bridge GT2.
    // Split at whole rows and fall back if a single row exceeds the limit.
    const uint32_t maxDwords = d.snb() ? 16 : 248;
    const uint32_t row = (w + 7) / 8, padded = (row + 1) & ~1u;
    if (!bits || !rect_ok(d, s, w, h, 4) || uint64_t{row} * h > len || padded > maxDwords * 4 ||
        !before_write(d, rows(s, h))) return false;
    (void)wrote(d, rows(s, h));
    const uint32_t most = maxDwords * 4 / padded;
    for (uint32_t at = 0, n; at < h; at += n, bits += size_t{n} * row) {
        n = h - at < most ? h - at : most;
        const uint32_t bytes = n * padded, dwords = (bytes + 7) / 8 * 2;
        if (!begin(d, 7 + dwords)) return false;
        ring_emit(*d.bcs, (reg::kXyMonoSrcCopyImm + dwords) | reg::kBltRgba | (s.tiled ? reg::kBltDstTiled : 0u));
        ring_emit(*d.bcs, depth(4) | reg::kRopSrcCopy | pitch_field(s));
        emit_rect(*d.bcs, s.x, s.y + at, w, n);
        ring_emit(*d.bcs, d.pool + static_cast<uint32_t>(s.off));
        ring_emit(*d.bcs, bg);
        ring_emit(*d.bcs, fg);
        for (uint32_t i = 0; i < dwords; ++i) {
            uint32_t v = 0;
            for (uint32_t b = 0; b < 4; ++b) {
                const uint32_t y0 = (i * 4 + b) / padded, x0 = (i * 4 + b) % padded;
                if (y0 < n && x0 < row) v |= uint32_t{bits[y0 * row + x0]} << 8 * b;
            }
            ring_emit(*d.bcs, v);
        }
        ring_submit(*d.bcs);
    }
    return true;
}

bool mono_hook(FbDev* self, uint32_t off, uint32_t pitch_px, uint32_t x, uint32_t y, uint32_t w, uint32_t h, uint32_t fg, uint32_t bg,
               const uint8_t* bits, size_t len) {
    return mono(dev(self), {off, pitch_px * 4, x, y}, w, h, fg, bg, bits, len);
}

// Reads through the aperture are uncached, so the blitter copies to cached memory first.
bool read_rect_hook(FbDev* self, uint64_t vram_off, uint32_t level_off, uint32_t pitch, uint32_t x, uint32_t y, uint32_t w, uint32_t h,
                    uint32_t* dst) {
    constexpr uint32_t kReadbackBytes = 1u << 20, kMinTexels = 64;
    Device& d = dev(self);
    const Surf s{uint64_t{vram_off} + level_off, pitch, x, y};
    const uint32_t row = (w * 4 + 63) & ~63u;
    if (s.off >= d.vram_bytes || !rect_ok(d, s, w, h, 4) || row > kMaxPitch || uint64_t{w} * h < kMinTexels ||
        (d.r3d && !before_cpu_access(d, rows(s, h), false))) return false;
    if (!d.readback && !sysmem_alloc(d, d.readback, kReadbackBytes)) return false;
    const auto most = static_cast<uint32_t>(d.readback.size) / row;
    for (uint32_t at = 0, n; at < h; at += n) {
        n = h - at < most ? h - at : most;
        Surf from = s;
        from.y += at;
        if (!emit_copy(d, static_cast<uint32_t>(d.readback.gtt), {0, row, 0, 0}, from, w, n, 4) || !engine_idle(*d.bcs)) return false;
        for (uint32_t i = 0; i < n; ++i, dst += w) __builtin_memcpy(dst, d.readback.cpu + size_t{i} * row, size_t{w} * 4);
    }
    return true;
}

void wait_idle_hook(FbDev* self) { (void)engine_idle(*dev(self).bcs); }

// --- Self-test in the last pages of the pool; the CPU checks every byte of a window, in X tiles through a fence ---

constexpr uint32_t kTestRows = 24, kTestWindow = 256;

struct TestArea {
    uint64_t off;
    uint32_t pitch;
    uint32_t left; // bytes before the window, which the edge of two tiles crosses
    bool tiled;
};

uint32_t area_bytes(const TestArea& a) { return a.pitch * kTestRows; }
Surf at(const TestArea& a, uint32_t x, uint32_t y, uint32_t bytes) { return {a.off, a.pitch, a.left / bytes + x, y, a.tiled}; }
volatile uint8_t* row(const Device& d, const TestArea& a, uint32_t y) { return d.aperture + a.off + a.left + y * a.pitch; }
uint8_t pattern(uint32_t i, uint32_t y) { return static_cast<uint8_t>(i * 7 + y * 13); }

void paint(const Device& d, const TestArea& a) {
    for (uint32_t y = 0; y < kTestRows; ++y)
        for (uint32_t i = 0; i < kTestWindow; ++i) row(d, a, y)[i] = pattern(i, y);
    wmb();
}

// Copies at odd positions, within one surface from (ax, ay) to (bx, by), or from one to the next.
bool copy_test(Device& d, const TestArea& to, const TestArea& from, uint32_t bytes, uint32_t ax, uint32_t ay, uint32_t bx, uint32_t by) {
    constexpr uint32_t kW = 21, kH = 13;
    paint(d, from);
    if (to.off != from.off) paint(d, to);
    if (!copy(d, at(to, bx, by, bytes), at(from, ax, ay, bytes), kW, kH, bytes) || !engine_idle(*d.bcs)) return false;
    for (uint32_t y = 0; y < kTestRows; ++y)
        for (uint32_t i = 0; i < kTestWindow; ++i) {
            const uint32_t x = i / bytes;
            const bool in = x >= bx && x < bx + kW && y >= by && y < by + kH;
            if (row(d, to, y)[i] != (in ? pattern((x - bx + ax) * bytes + i % bytes, y - by + ay) : pattern(i, y))) return false;
        }
    return true;
}

bool fill_test(Device& d, const TestArea& a, uint32_t bytes) {
    constexpr uint32_t kPixel = 0x5aa5c3e1;
    paint(d, a);
    if (!fill(d, at(a, 3, 2, bytes), 37, 7, bytes, kPixel) || !engine_idle(*d.bcs)) return false;
    for (uint32_t y = 0; y < kTestRows; ++y)
        for (uint32_t i = 0; i < kTestWindow; ++i) {
            const uint32_t x = i / bytes;
            const bool in = x >= 3 && x < 40 && y >= 2 && y < 9;
            if (row(d, a, y)[i] != (in ? static_cast<uint8_t>(kPixel >> 8 * (i % bytes)) : pattern(i, y))) return false;
        }
    return true;
}

bool mono_test(Device& d, const TestArea& a) {
    constexpr uint32_t kH = 16, kFg = 0x123456, kBg = 0xabcdef;
    static constexpr uint8_t kWidths[] = {5, 13, 24, 56};
    for (const uint32_t w : kWidths) {
        uint8_t bits[7 * kH];
        const uint32_t n = (w + 7) / 8;
        for (uint32_t i = 0; i < sizeof(bits); ++i) bits[i] = static_cast<uint8_t>(i * 37 + 0x81);
        if (!mono(d, at(a, 5, 3, 4), w, kH, kFg, kBg, bits, n * kH) || !engine_idle(*d.bcs)) return false;
        for (uint32_t y = 0; y < kH; ++y)
            for (uint32_t x = 0; x < w; ++x) {
                const bool set = bits[y * n + x / 8] >> (7 - x % 8) & 1;
                const uint32_t v = reinterpret_cast<volatile uint32_t*>(row(d, a, y + 3))[x + 5];
                if ((abi::le32_to_cpu(v) & 0xffffff) != (set ? kFg : kBg)) return false;
            }
    }
    return true;
}

bool overlap_test(Device& d, const TestArea& a, bool& ordered) {
    static constexpr struct { uint8_t ax, ay, bx, by; } kMoves[] = {
        {4, 4, 9, 4}, {9, 4, 4, 4}, {4, 2, 4, 7}, {4, 7, 4, 2}, {4, 2, 9, 7}, {9, 7, 4, 2}, {9, 2, 4, 7}, {4, 7, 9, 2}};
    ordered = true;
    for (const auto& m : kMoves)
        for (uint32_t bytes = 1; bytes <= 4; bytes *= 2) {
            if (copy_test(d, a, a, bytes, m.ax, m.ay, m.bx, m.by)) continue;
            d.log(a.tiled ? "blt: overlapping copies in X tiles are refused, bytes per pixel "
                          : "blt: overlapping copies need the CPU, bytes per pixel ", bytes);
            return ordered = false;
        }
    return true;
}

// Two surfaces in X tiles, then two linear ones
constexpr uint32_t kTestBytes = 2 * kTestRows * (2 * kTileX + kTestWindow);

// Wrong pixels: the blitter and the fences do not see the same tiles, or a command does not know them.
bool tiles_test(Device& d, uint64_t off, const TestArea& linear) {
    const TestArea a{off, 2 * kTileX, kTileX - 16, true}, b{off + area_bytes(a), a.pitch, a.left, true};
    if (!fence_take(d, a.off, area_bytes(a), a.pitch) || !fence_take(d, b.off, area_bytes(b), b.pitch)) return false;
    bool ok = true;
    for (uint32_t bytes = 1; ok && bytes <= 4; bytes *= 2)
        ok = fill_test(d, a, bytes) && copy_test(d, linear, a, bytes, 1, 2, 5, 3) && copy_test(d, a, linear, bytes, 1, 2, 5, 3) &&
             copy_test(d, b, a, bytes, 1, 2, 5, 3);
    ok = ok && mono_test(d, a);
    if (ok) (void)overlap_test(d, a, d.overlap_x);
    fences_drop(d, a.off, 2 * area_bytes(a));
    return ok && d.bcs->ok && !d.bcs->reset_log.count(); // nor after a lock-up
}

} // namespace

bool blt_init(Device& d) {
    if (d.vram_bytes < d.fb_bytes + kTestBytes + kPage) return d.fail("blt: no self-test space");
    auto* e = gpu::make<Engine>();
    if (!e) return d.fail("blt: out of memory");
    d.bcs = e;
    e->name = "bcs", e->base = reg::kBcsBase, e->reset = reg::kResetBlt;
    e->hws_pga = d.gen7() ? reg::kBcsHwsPgaGen7 : reg::kBcsBase + reg::kHwsPgaGen6;
    if (!engine_start(d, *e)) return false;
    const uint64_t off = (d.vram_bytes - kTestBytes) & ~uint64_t{kPage - 1};
    const TestArea a{off + 2 * kTestRows * 2 * kTileX, kTestWindow, 0, false}, b{a.off + area_bytes(a), kTestWindow, 0, false};
    for (uint32_t bytes = 1; bytes <= 4; bytes *= 2) {
        if (fill_test(d, a, bytes) && copy_test(d, b, a, bytes, 1, 2, 5, 3)) continue;
        d.log("blt: wrong pixels, bytes per pixel ", bytes);
        d.bcs->ok = false;
        return d.fail("blt: self-test failed");
    }
    (void)overlap_test(d, a, d.overlap);
    if (!d.bcs->ok) return d.fail("blt: engine lost in the self-test");

    d.hw_2d_accel = true;
    d.hw_fill_rect = fill_rect_hook;
    d.hw_blit_2d = blit_2d_hook;
    d.hw_fill_area = fill_area_hook;
    d.hw_copy_area = copy_area_hook;
    d.hw_read_rect = read_rect_hook;
    d.hw_wait_idle = wait_idle_hook;
    if (mono_test(d, a)) d.hw_blit_mono1bpp = mono_hook;
    else d.log("blt: text needs the CPU");
    if (d.bcs->ok && !(d.tiles_x = tiles_test(d, off, a))) d.log("blt: wrong pixels in X tiles");
    return d.bcs->ok;
}

bool blt_copy_linear(Device& d, uint64_t dst, uint64_t src, uint64_t bytes) {
    if (!pool_has(d, dst, bytes) || !pool_has(d, src, bytes)) return false;
    constexpr uint32_t kRow = 16384, kRowsPerCopy = 16384;
    if (d.bcs && d.bcs->ok && (dst >= src + bytes || src >= dst + bytes) && !((dst | src | bytes) & 3)) {
        uint64_t at = 0;
        for (bool ok = true; ok && at < bytes;) {
            const uint64_t whole = (bytes - at) / kRow;
            const uint32_t n = whole > kRowsPerCopy ? kRowsPerCopy : whole ? static_cast<uint32_t>(whole) : 1;
            const uint32_t w = whole ? kRow : static_cast<uint32_t>(bytes - at);
            if ((ok = copy(d, {dst + at, kRow, 0, 0}, {src + at, kRow, 0, 0}, w / 4, n, 4))) at += uint64_t{n} * w;
        }
        if (at == bytes) return true;
    }
    if (!gpu_idle(d)) return false;
    volatile uint8_t* to = pool_cpu(d, dst);
    const volatile uint8_t* from = pool_cpu(d, src);
    if (dst < src)
        for (uint64_t i = 0; i < bytes; ++i) to[i] = from[i];
    else
        for (uint64_t i = bytes; i--;) to[i] = from[i];
    return true;
}

// The render engine copies Y tiles: the blitter can as well (BCS_SWCTRL), but the engines wait for each other.
// glgears at 2160x1440 on HD 5000 fell from 126 to 55 frames per second with it.
bool blt_copy(Device&, uint32_t, const BltSurf&, uint32_t, uint32_t, const BltSurf&, uint32_t, uint32_t, uint32_t, uint32_t) {
    return false;
}

bool blt_blit(Device& d, const gpu::pipe::Surface& ds, const gpu::pipe::Rect& dr, const gpu::pipe::Surface& ss,
              const gpu::pipe::Rect& sr) {
    const auto& f = gpu::pipe::fmt_info(ds.fmt);
    const uint32_t n = f.bytes > 4 ? f.bytes / 4 : 1;
    if (!d.bcs || !d.bcs->ok || ds.fmt != ss.fmt || f.compressed || !ds.pitch || !ss.pitch || dr.w != sr.w || dr.h != sr.h)
        return false;
    return copy(d, {ds.mem.vram, ds.pitch, dr.x * n, dr.y, ds.tiling != 0}, {ss.mem.vram, ss.pitch, sr.x * n, sr.y, ss.tiling != 0},
                dr.w * n, dr.h, f.bytes / n);
}

// Pixels of more than 32 bits are copied as several.
bool color_2d_hook(FbDev* self, const ColorOp& op) {
    Device& d = dev(self);
    const uint32_t n = op.bytes > 4 ? op.bytes / 4 : 1;
    const Surf to{op.dst->vram_off, op.dst->pitch, op.x * n, op.y, op.dst->tiling != 0};
    if (!d.bcs || !d.bcs->ok) return false;
    switch (op.kind) {
    case ColorOpKind::kFill: return fill_area(d, to, op.w, op.h, op.bytes, op.pixel);
    case ColorOpKind::kCopy:
        return copy_area(d, to, {op.src->vram_off, op.src->pitch, op.sx * n, op.sy, op.src->tiling != 0}, op.w * n, op.h, op.bytes / n);
    case ColorOpKind::kMono: return op.bytes == 4 && mono(d, to, op.w, op.h, op.pixel, op.back, op.bits, op.bits_len);
    }
    return false;
}

} // namespace fb::gen6
