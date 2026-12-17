// NVIDIA Tesla 2D acceleration (class 0x502d): solid fills, screen-to-screen copies and mono expansion
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
//
// Methods per Mesa nv50_2d.xml.h; setup follows Mesa nv50_screen_init_hwctx(), fill/copy follow
// xf86-video-nouveau nv50_exa.c (DRAW_SHAPE rectangles, BLIT with unit scale).

#include "nvt.h"

namespace fb::nvt {
namespace {

constexpr uint32_t k2d = 4; // Mesa SUBC_2D
constexpr uint32_t kMaxDim = 8192;
constexpr uint32_t kFmtBgra8 = 0xcf; // G80_SURFACE_FORMAT_BGRA8_UNORM

// 502d methods
constexpr uint32_t kObject = 0x0000, kSerialize = 0x0110, kDmaNotify = 0x0180, kDstFormat = 0x0200;
constexpr uint32_t kSrcFormat = 0x0230, kCondMode = 0x026c; // PITCH at FORMAT + 0x14
constexpr uint32_t kClipEnable = 0x0290, kColorKeyEnable = 0x029c, kOperation = 0x02ac, kDrawShape = 0x0580;
constexpr uint32_t kDrawPoint32 = 0x0600, kSafeOverlap = 0x0888, kBlitControl = 0x088c, kBlitDstX = 0x08b0;
constexpr uint32_t kCondAlways = 1, kOpSrcCopy = 3, kShapeRects = 4;
// SIFC: BITMAP_ENABLE..WRITE_BIT0_ENABLE at 0x800..0x81c, WIDTH..DST_Y_INT at 0x838..0x85c, DATA (nv50_2d.xml)
constexpr uint32_t kSifcBitmap = 0x0800, kSifcWidth = 0x0838, kSifcData = 0x0860;
constexpr uint32_t kBitmapI1 = 0, kPackAlignByte = 1;
constexpr uint32_t kSifcChunk = 1792;          // data words per method header
constexpr uint8_t kOrderLe = 1, kOrderBe = 2;  // first bitmap byte in bits 7:0 or 31:24 of a data word

uint32_t hi(uint64_t v) { return static_cast<uint32_t>(v >> 32); }
uint32_t lo(uint64_t v) { return static_cast<uint32_t>(v); }

bool to_vram(const Device& d, uint32_t off, uint64_t bytes, uint64_t& vram) {
    vram = d.scanout_vram + off;
    return bytes && uint64_t{off} + bytes <= d.base.vram_bytes;
}

// Rect inside a pitch_px x kMaxDim surface, computed without 32-bit wrap.
// 2D pitch surfaces need 64-byte pitches (pitch_aligned): others are written at the pitch rounded down
bool rect_ok(uint32_t pitch_px, uint32_t x, uint32_t y, uint32_t w, uint32_t h) {
    return pitch_px && !(pitch_px & 15) && pitch_px <= kMaxDim && w && h && uint64_t{x} + w <= pitch_px &&
           uint64_t{y} + h <= kMaxDim;
}

// and 256-byte bases
bool surf_vram(Device& d, uint32_t off, uint64_t bytes, uint64_t& vram) { return to_vram(d, off, bytes, vram) && !(vram & 0xff); }

// Linear A8R8G8B8 surface (NV50EXAAcquireSurface2D, untiled): FORMAT, LINEAR, PITCH, WIDTH, HEIGHT, ADDRESS.
void surface(Pb& pb, uint32_t mthd, uint64_t vram, uint32_t pitch_px, uint32_t rows) {
    const uint64_t va = kVmBase + vram;
    pb.mthd(k2d, mthd, kFmtBgra8, 1);
    pb.mthd(k2d, mthd + 0x14, pitch_px * 4, pitch_px, rows, hi(va), lo(va));
}

bool fill(Device& d, uint64_t vram, uint32_t pitch_px, uint32_t x, uint32_t y, uint32_t w, uint32_t h, uint32_t rgb) {
    Pb pb(d, 24);
    if (!pb.ok()) return false;
    surface(pb, kDstFormat, vram, pitch_px, y + h);
    pb.mthd(k2d, kDrawShape, kShapeRects, kFmtBgra8, rgb);
    pb.mthd(k2d, kDrawPoint32, x, y, x + w, y + h);
    return true;
}

bool hw_fill_rect(FbDev* self, uint32_t dst, uint32_t pitch_px, uint32_t x, uint32_t y, uint32_t w, uint32_t h,
                  uint32_t rgb) {
    Device& d = dev(self);
    uint64_t vram;
    if (!rect_ok(pitch_px, x, y, w, h) || !surf_vram(d, dst, uint64_t{y + h} * pitch_px * 4, vram)) return false;
    return fill(d, vram, pitch_px, x, y, w, h, rgb);
}

void blit_once(Pb& pb, uint64_t dst, uint64_t src, uint32_t rows, uint32_t pitch_px, uint32_t dx, uint32_t dy,
               uint32_t sx, uint32_t sy, uint32_t w, uint32_t h) {
    surface(pb, kDstFormat, dst, pitch_px, rows);
    surface(pb, kSrcFormat, src, pitch_px, rows);
    pb.mthd(k2d, kSerialize, 0);
    pb.mthd(k2d, kBlitControl, 0);
    pb.mthd(k2d, kBlitDstX, dx, dy, w, h, 0, 1, 0, 1, 0, sx, 0, sy);
}

// Overlapping copies inside one surface are split into non-overlapping bands with a serialize in between.
bool hw_blit_2d(FbDev* self, uint32_t dst, uint32_t src, uint32_t pitch_px, uint32_t dx, uint32_t dy, uint32_t sx,
                uint32_t sy, uint32_t w, uint32_t h) {
    Device& d = dev(self);
    if (!rect_ok(pitch_px, dx, dy, w, h) || !rect_ok(pitch_px, sx, sy, w, h)) return false;
    const uint32_t rows = (dy > sy ? dy : sy) + h;
    uint64_t dv, sv;
    const uint64_t bytes = uint64_t{rows} * pitch_px * 4;
    if (!surf_vram(d, dst, bytes, dv) || !surf_vram(d, src, bytes, sv)) return false;
    const bool overlap = dv == sv && dx < sx + w && sx < dx + w && dy < sy + h && sy < dy + h && (dx != sx || dy != sy);
    constexpr uint32_t kWords = 35; // 2 surfaces (9), serialize, control, BLIT_DST_X..SRC_Y (13)
    if (!overlap) {
        Pb pb(d, kWords);
        if (!pb.ok()) return false;
        blit_once(pb, dv, sv, rows, pitch_px, dx, dy, sx, sy, w, h);
        return true;
    }
    const bool vertical = dy != sy;
    const uint32_t len = vertical ? h : w;
    const uint32_t band = vertical ? (dy > sy ? dy - sy : sy - dy) : (dx > sx ? dx - sx : sx - dx);
    const bool backwards = vertical ? dy > sy : dx > sx;
    for (uint32_t done = 0; done < len; done += band) {
        const uint32_t n = len - done < band ? len - done : band;
        const uint32_t off = backwards ? len - done - n : done;
        Pb pb(d, kWords + 2);
        if (!pb.ok()) return false;
        if (vertical) blit_once(pb, dv, sv, rows, pitch_px, dx, dy + off, sx, sy + off, w, n);
        else blit_once(pb, dv, sv, rows, pitch_px, dx + off, dy, sx + off, sy, n, h);
        pb.mthd(k2d, kSerialize, 0);
    }
    return true;
}

void hw_wait_idle(FbDev* self) { (void)gr_drain(dev(self)); }

// MSB-first, byte-padded 1 bpp rows expanded by the 2D engine: bit 1 writes fg, bit 0 writes bg.
bool sifc_mono(Device& d, uint8_t order, uint64_t vram, uint32_t pitch_px, uint32_t x, uint32_t y, uint32_t w,
               uint32_t h, uint32_t fg, uint32_t bg, const uint8_t* bits) {
    {
        Pb pb(d, 9 + 9 + 11);
        if (!pb.ok()) return false;
        surface(pb, kDstFormat, vram, pitch_px, y + h);
        pb.mthd(k2d, kSifcBitmap, 1, kFmtBgra8, kBitmapI1, 0, kPackAlignByte, bg, fg, 1);
        pb.mthd(k2d, kSifcWidth, w, h, 0, 1, 0, 1, 0, x, 0, y);
    }
    const size_t bytes = size_t{(w + 7) / 8} * h;
    const size_t words = (bytes + 3) / 4;
    for (size_t done = 0; done < words;) {
        const uint32_t n = static_cast<uint32_t>(words - done < kSifcChunk ? words - done : kSifcChunk);
        Pb pb(d, n + 1);
        if (!pb.ok()) return false;
        pb.hdr(k2d, kSifcData, n, true);
        for (uint32_t i = 0; i < n; ++i, ++done) {
            uint32_t v = 0;
            for (uint32_t k = 0; k < 4; ++k) {
                const size_t at = done * 4 + k;
                const uint32_t b = at < bytes ? bits[at] : 0;
                v |= order == kOrderLe ? b << (8 * k) : b << (24 - 8 * k);
            }
            pb.word(v);
        }
    }
    return true;
}

bool hw_blit_mono1bpp(FbDev* self, uint32_t dst, uint32_t pitch_px, uint32_t x, uint32_t y, uint32_t w, uint32_t h,
                      uint32_t fg, uint32_t bg, const uint8_t* bits, size_t bits_len) {
    Device& d = dev(self);
    uint64_t vram;
    if (!rect_ok(pitch_px, x, y, w, h) || uint64_t{(w + 7) / 8} * h > bits_len ||
        !surf_vram(d, dst, uint64_t{y + h} * pitch_px * 4, vram))
        return false;
    return sifc_mono(d, d.sifc_order, vram, pitch_px, x, y, w, h, fg, bg, bits);
}

// No available documentation states the byte order of a bitmap data word. Expansions are compared with the CPU
// as term submits them back to back: 2-byte rows, 3-byte rows straddling words at an odd x, glyphs around a fill.
void sifc_measure(Device& d) {
    struct Shape {
        uint32_t x, y, w, h;
        bool fill; // solid fill of kFill instead of an expansion
    };
    static constexpr Shape kShapes[] = {{1, 0, 13, 3, false},   {37, 0, 24, 16, false}, {16, 0, 8, 16, false},
                                        {0, 16, 8, 16, false},  {8, 16, 24, 16, true},  {32, 16, 8, 16, false}};
    constexpr uint32_t kPitch = 64, kRows = 32, kBytes = 48, kFill = 0x00808080; // largest bitmap: 3 x 16 bytes
    static constexpr uint8_t kOrders[] = {kOrderLe, kOrderBe};
    d.sifc_order = 0;
    const Mem m = d.alloc(d.cpu_heap, kPitch * kRows * 4);
    if (!m.size) return;
    uint8_t bits[kBytes];
    for (uint32_t i = 0; i < kBytes; ++i) bits[i] = static_cast<uint8_t>(i * 0x9d + 0x35);
    uint32_t bad_shape = 0, bad_rc = 0, bad_px = 0;
    for (const uint8_t order : kOrders) {
        d.vfill(m, 0x5a5a5a5a);
        for (const Shape& s : kShapes) {
            const bool ok = s.fill ? fill(d, m.vram, kPitch, s.x, s.y, s.w, s.h, kFill)
                                   : sifc_mono(d, order, m.vram, kPitch, s.x, s.y, s.w, s.h, 0x00ffffff, 0, bits);
            if (!ok) return;
        }
        hw_wait_idle(&d.base);
        bool same = (d.vrd32(m.vram + (kPitch - 1) * 4) & 0x00ffffff) == 0x5a5a5a;
        for (uint32_t k = 0; k < sizeof(kShapes) / sizeof(kShapes[0]) && same; ++k) {
            const Shape& s = kShapes[k];
            const uint32_t stride = (s.w + 7) / 8;
            for (uint32_t r = 0; r < s.h && same; ++r)
                for (uint32_t c = 0; c < s.w && same; ++c) {
                    const uint32_t px = d.vrd32(m.vram + ((s.y + r) * kPitch + s.x + c) * 4) & 0x00ffffff;
                    const bool on = bits[r * stride + (c >> 3)] & (0x80 >> (c & 7));
                    same = px == (s.fill ? kFill : on ? 0x00ffffffu : 0u);
                    if (!same) bad_shape = k, bad_rc = r << 16 | c, bad_px = px;
                }
        }
        if (same) {
            d.sifc_order = order;
            return;
        }
    }
    d.log("accel: SIFC expansion differs from the CPU in step ", bad_shape, " row/col ", bad_rc);
    d.log("accel: mono expansion stays in software; last pixel read ", bad_px);
}

} // namespace

// Object binding and 2D defaults (Mesa nv50_screen_init_hwctx), then a fence round trip through PGRAPH.
bool accel_init(Device& d) {
    {
        Pb pb(d, 24);
        if (!pb.ok()) return d.fail("accel: push buffer");
        pb.mthd(k2d, kObject, kHandle2d);
        pb.mthd(k2d, kDmaNotify, kHandleVm, kHandleVm, kHandleVm, kHandleVm); // NOTIFY, DST, SRC, COND
        pb.mthd(k2d, kOperation, kOpSrcCopy);
        pb.mthd(k2d, kClipEnable, 0);
        pb.mthd(k2d, kColorKeyEnable, 0);
        pb.mthd(k2d, kSafeOverlap, 1);
        pb.mthd(k2d, kCondMode, kCondAlways);
    }
    if (!fence_wait(d, fence_emit(d))) return false;
    if (!d.mmio.wait(2000 * kMsec, [&] { return gr_idle(d); })) return d.fail("accel: pgraph stays busy");
    const char* before = d.status;
    gr_poll_errors(d);
    fifo_poll_errors(d);
    if (d.status != before) return false;
    sifc_measure(d);
    gr_poll_errors(d);
    return d.status == before;
}

// Without channel recovery, gpu-srv draws in software instead of waiting on the channel for every request.
void accel_lost(Device& d, bool named) {
    Chan& c = d.chan;
    if (!c.lost) {
        // Queued work is lost: work without a fence takes the next sequence, all fences count as reached
        c.lost = true;
        const uint32_t hung = fence_reached(d) + 1;
        if (c.work) ++c.seq, c.work = false;
        c.seq_done = c.seq;
        named = named && static_cast<int32_t>(c.seq - hung) >= 0;
        if (d.base.gpu_reset) d.base.gpu_reset(&d.base, {false, named, 0u, hung, c.seq});
    }
    accel3d_lost(d);
    FbDev& b = d.base;
    if (!b.hw_2d_accel) return;
    b.hw_2d_accel = false;
    b.hw_fill_rect = nullptr;
    b.hw_blit_2d = nullptr;
    b.hw_blit_mono1bpp = nullptr;
    b.hw_wait_idle = nullptr;
    d.log("accel: channel lost, 2D acceleration disabled");
}

bool gr_drain(Device& d) {
    if (!fence_wait(d, fence_emit(d))) return false;
    if (d.mmio.wait(2000 * kMsec, [&] { return gr_idle(d); })) return true;
    // The fence passed, so the request PGRAPH still works on is not known
    d.fail("accel: pgraph stays busy");
    d.log("accel: pgraph status ", d.mmio.rd(0x400700), " after seq ", d.chan.seq);
    accel_lost(d, false);
    return false;
}

void accel_hook(Device& d) {
    FbDev& b = d.base;
    b.hw_2d_accel = true;
    b.hw_fill_rect = hw_fill_rect;
    b.hw_blit_2d = hw_blit_2d;
    if (d.sifc_order) b.hw_blit_mono1bpp = hw_blit_mono1bpp;
    b.hw_wait_idle = hw_wait_idle;
    b.hw_work = hw_work;
}

} // namespace fb::nvt
