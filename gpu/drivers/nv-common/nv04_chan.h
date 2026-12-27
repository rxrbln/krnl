// NVIDIA NV04 to NV4x channel 0 as the X driver runs it, shared by nv-riva and nv-curie: the push buffer ring with a
// jump back to its start, the RAMHT hash, and fills and copies of the NV04 2D objects
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
//
// The templates take the driver's device D. Its first member is the FbDev; it has the fields
//   uint32_t put, cur, free (push buffer words: PUT as sent, next word, words free before GET or the end), bool dead,
//   abi::IoRing* ring (null in host tests: no sleeping), uint64_t fills, blits, and the 2D state of State2d as `s2d`,
// and these functions found by argument-dependent lookup:
//   uint32_t ring_get(D*) and void ring_put(D*, uint32_t words): GET and PUT of channel 0 in words; ring_put orders
//   the push words before it; void ring_word(D*, uint32_t v): stores v at cur and advances it; uint32_t ring_words(const
//   D*): words of the ring without its last one, kept for the jump; optional uint32_t ring_base(const D*): the push
//   address of the ring's first word if not 0; uint64_t now_us(D*), void sleep_ms(D*, uint32_t),
//   void lockup(D*, const char* where) (sets dead); uint64_t vram_usable(const D*) for the 2D range check.

#pragma once

#include "drivers/fb_drv.h"

namespace fb::nv04 {

constexpr uint32_t kPushJump = 0x20000000; // old jump: the target offset below it
constexpr uint32_t push_hdr(uint32_t subc, uint32_t mthd, uint32_t n) { return n << 18 | subc << 13 | mthd; }
constexpr uint32_t kMthdObject = 0x0000;
constexpr uint32_t kPushSkips = 8; // words after the jump target stay no-ops: PUT never lands on it
constexpr uint32_t kUser = 0x800000, kUserPut = 0x40, kUserGet = 0x44; // channel 0 submission area in BAR0

// BAR0 units of NV04 to NV4x
constexpr uint32_t kPmcBoot0 = 0x000000, kPmcBoot1 = 0x000004, kPmcIntrEn = 0x000140, kPmcEnable = 0x000200;
constexpr uint32_t kPtimerNum = 0x009200, kPtimerDen = 0x009210, kPtimerIntr = 0x009100, kPtimerIntrEn = 0x009140;
constexpr uint32_t kPfbSize = 0x10020c, kPextdevBoot0 = 0x101000;
constexpr uint32_t kPcrtcIntr = 0x600100, kPcrtcIntrEn = 0x600140, kPcrtcStart = 0x600800, kPcrtcCursor = 0x600810;
constexpr uint32_t kPramdacNvpll = 0x680500, kPramdacMpll = 0x680504, kPramdacVpll = 0x680508, kPramdacPllSel = 0x68050c;
constexpr uint32_t kPramdacGeneral = 0x680600;
constexpr uint32_t kPramin = 0x700000; // instance memory window

// PFIFO
constexpr uint32_t kFifoDelay = 0x002040, kFifoIntr = 0x002100, kFifoIntrEn = 0x002140;
constexpr uint32_t kFifoRamht = 0x002210, kFifoRamfc = 0x002214, kFifoRamro = 0x002218;
constexpr uint32_t kFifoCaches = 0x002500, kFifoMode = 0x002504, kFifoSize = 0x00250c;
constexpr uint32_t kCache0Push0 = 0x003000, kCache0Pull0 = 0x003050, kCache0Pull1 = 0x003054;
constexpr uint32_t kCache1Push0 = 0x003200, kCache1Push1 = 0x003204, kCache1DmaPush = 0x003220, kCache1DmaFetch = 0x003224;
constexpr uint32_t kCache1DmaInstance = 0x00322c, kCache1DmaCtl = 0x003230, kCache1DmaPut = 0x003240, kCache1DmaGet = 0x003244;
constexpr uint32_t kCache1Pull0 = 0x003250, kCache1Hash = 0x003258, kCache1Engine = 0x003280;

// PGRAPH
constexpr uint32_t kGrDebug0 = 0x400080, kGrDebug1 = 0x400084, kGrDebug2 = 0x400088, kGrDebug3 = 0x40008c;
constexpr uint32_t kGrIntr = 0x400100, kGrIntrEn = 0x400140;
constexpr uint32_t kGrClipMinX = 0x40053c, kGrClipMinY = 0x400540, kGrClipMaxX = 0x400544, kGrClipMaxY = 0x400548;
constexpr uint32_t kGrStatus = 0x400700, kGrFifo = 0x400720;

// Instance memory (offsets into the window), as the X driver lays it out
constexpr uint32_t kRamht = 0x10000, kRamhtBits = 9; // 512 entries of 8 bytes
constexpr uint32_t kRamhtReg = 0x03000100, kRamfcReg = 0x110, kRamroReg = 0x112;
constexpr uint32_t kObjBase = 0x12000;         // 16 byte objects; the instance unit is the address / 16
constexpr uint32_t kRaminReserve = 512u << 10; // the window maps the end of video memory
constexpr uint32_t kCtxValid = 0x80000000;     // RAMHT context word
constexpr uint32_t kDmaDw0 = 0x00003000, kDmaRw = 0x2; // DMA object in video memory, linear, read/write

constexpr uint64_t kLockupUs = 2000000;
constexpr uint32_t kSpinPolls = 2000;

// nvkm_ramht_hash of channel 0 over 1 << bits entries
constexpr uint32_t ramht_hash(uint32_t handle, uint32_t bits) {
    uint32_t h = 0;
    for (uint32_t v = handle; v; v >>= bits) h ^= v & ((1u << bits) - 1);
    return h;
}

// Linear probing over the 512 entries of RAMHT; rd and wr access BAR0
template <typename D> void ramht_insert(D* d, uint32_t handle, uint32_t ctx) {
    const uint32_t h = ramht_hash(handle, kRamhtBits);
    for (uint32_t i = 0; i < 1u << kRamhtBits; ++i) {
        const uint32_t at = kPramin + kRamht + ((h + i) & ((1u << kRamhtBits) - 1)) * 8;
        if (rd(d, at + 4)) continue;
        wr(d, at, handle), wr(d, at + 4, ctx);
        return;
    }
}

// Channel 0 in DMA mode without context switches, fetching from the push buffer object at instance push_inst
template <typename D> void init_pfifo(D* d, uint32_t push_inst, uint32_t push1, uint32_t fetch) {
    wr(d, kFifoCaches, 0), wr(d, kFifoMode, 1);
    wr(d, kCache1Push0, 0), wr(d, kCache1Pull0, 0);
    wr(d, kCache1Push1, push1);
    wr(d, kCache1DmaPut, 0), wr(d, kCache1DmaGet, 0);
    wr(d, kCache1DmaInstance, push_inst);
    wr(d, kCache0Push0, 0), wr(d, kCache0Pull0, 0);
    wr(d, kFifoRamht, kRamhtReg), wr(d, kFifoRamfc, kRamfcReg), wr(d, kFifoRamro, kRamroReg);
    wr(d, kFifoSize, 0xffff), wr(d, kCache1Hash, 0xffff);
    wr(d, kFifoIntrEn, 0), wr(d, kFifoIntr, ~0u);
    wr(d, kCache0Pull1, 1), wr(d, kCache1DmaCtl, 0), wr(d, kCache1Engine, 0);
    wr(d, kCache1DmaFetch, fetch);
    wr(d, kCache1DmaPush, 1), wr(d, kCache1Push0, 1), wr(d, kCache1Pull0, 1), wr(d, kCache1Pull0 + 4, 1);
    wr(d, kFifoCaches, 1);
}

// Classes of the 2D objects
constexpr uint32_t kClsClip = 0x19, kClsRop = 0x43, kClsPattern = 0x44, kClsGdi = 0x4a, kClsBlit04 = 0x5f, kClsBlit10 = 0x9f;
constexpr uint32_t kClsSurf2d04 = 0x42, kClsSurf2d10 = 0x62;

// Subchannels of the 2D objects; 7 takes the 3D object
enum Subc2d : uint32_t { kScSurf2d, kScRop, kScPattern, kScClip, kScSurf3d, kScBlit, kScGdi, kSc3d };

// 2D methods
constexpr uint32_t kS2Format = 0x300, kS2Pitch = 0x304, kS2OffSrc = 0x308, kS2OffDst = 0x30c;
constexpr uint32_t kS2Y8 = 0x01, kS2R5G6B5 = 0x04, kS2Y32 = 0x0b;
constexpr uint32_t kRopRop = 0x300;
constexpr uint32_t kPatColorFmt = 0x300, kPatMonoFmt = 0x304, kPatShape = 0x308, kPatSelect = 0x30c, kPatColor0 = 0x310;
constexpr uint32_t kColorA16R5G6B5 = 1, kColorA8R8G8B8 = 3;
constexpr uint32_t kClipPoint = 0x300, kClipSize = 0x304;
constexpr uint32_t kBlitPointIn = 0x300, kBlitPointOut = 0x304, kBlitSize = 0x308;
constexpr uint32_t kGdiColorFmt = 0x300, kGdiMonoFmt = 0x304, kGdiColor1 = 0x3fc, kGdiRect = 0x400;
constexpr uint32_t kRopMasked = 0xca; // pattern selects source or destination: the plane mask

// Waits until cond(d) holds; false after a lockup
template <typename D, typename F> bool wait_for(D* d, F cond, const char* where, uint32_t spin = kSpinPolls) {
    const uint64_t start = now_us(d);
    for (uint32_t polls = 0; !cond(d); ++polls) {
        if (d->dead) return false;
        if (polls < spin) continue;
        if (!d->ring || now_us(d) - start > kLockupUs) return lockup(d, where), false;
        sleep_ms(d, 1);
    }
    return true;
}

// Push address of the ring's first word for the jump back: 0, or what a ring_base(D*) of the driver gives (PS3 RSX:
// the ring's IO address)
template <typename D> uint32_t ring_start(D* d) {
    if constexpr (requires { ring_base(d); }) return ring_base(d);
    else return 0;
}

// Room for words more; wraps to the start with a jump as the X driver does (NVDmaWait)
template <typename D> void push_wait(D* d, uint32_t words) {
    ++words;
    // Reading the timeout clock costs a syscall on i386. Most packets fit.
    if (d->free >= words || d->dead) return;
    const uint32_t ring = ring_words(d);
    const uint64_t start = now_us(d);
    for (uint32_t polls = 0; d->free < words && !d->dead; ++polls) {
        uint32_t g = ring_get(d);
        if (g <= d->cur) {
            d->free = ring - d->cur;
            if (d->free < words) {
                ring_word(d, kPushJump | ring_start(d));
                if (g <= kPushSkips) {
                    if (d->put <= kPushSkips) ring_put(d, kPushSkips + 1); // the engine would idle on the jump target
                    if (!wait_for(d, [](D* x) { return ring_get(x) > kPushSkips; }, "wrap")) return;
                    g = ring_get(d);
                }
                ring_put(d, kPushSkips);
                d->cur = kPushSkips, d->free = g - (kPushSkips + 1);
            }
        } else {
            d->free = g - d->cur - 1;
        }
        if (d->free >= words || polls < kSpinPolls) continue;
        if (!d->ring || now_us(d) - start > kLockupUs) return lockup(d, "push buffer");
        sleep_ms(d, 1);
    }
}

template <typename D> void push(D* d, uint32_t subc, uint32_t mthd, const uint32_t* data, uint32_t n) {
    push_wait(d, n + 1);
    if (d->dead) return;
    ring_word(d, push_hdr(subc, mthd, n));
    for (uint32_t i = 0; i < n; ++i) ring_word(d, data[i]);
    d->free -= n + 1;
}
template <typename D> void push1(D* d, uint32_t subc, uint32_t mthd, uint32_t v) { push(d, subc, mthd, &v, 1); }

template <typename D> void push_kick(D* d) {
    if (d->cur != d->put && !d->dead) ring_put(d, d->cur);
}

// What the 2D objects were last sent: surfaces (format, pitches, source, destination), pattern and GDI colour formats,
// pattern colour 1, the clip rectangle
struct State2d {
    uint32_t surf[4] = {};
    uint32_t pat_fmt = 0, gdi_fmt = 0, pat_color1 = 0;
    uint32_t clip = ~0u, clip_size = 0;
    bool surf_valid = false;
    bool source_copy = false; // use SRCCOPY on blits, keep masked ROP for fills
};

// A linear 2D surface; pitch in bytes
struct Target2d {
    uint32_t off, pitch, cpp;
};

namespace detail {

constexpr uint32_t kAlign = 64, kMaxXY = 16383;

constexpr uint32_t surf_format(uint32_t cpp) { return cpp == 4 ? kS2Y32 : cpp == 2 ? kS2R5G6B5 : kS2Y8; }
constexpr uint32_t color_format(uint32_t cpp) { return cpp == 2 ? kColorA16R5G6B5 : kColorA8R8G8B8; }
constexpr uint32_t all_bits(uint32_t cpp) { return cpp == 4 ? ~0u : (1u << (8 * cpp)) - 1u; }

template <typename D> bool usable(D* d, const Target2d& t, uint32_t x, uint32_t y, uint32_t w, uint32_t h) {
    if (d->dead || !w || !h || (t.cpp != 1 && t.cpp != 2 && t.cpp != 4) || t.off % t.cpp || !t.pitch || t.pitch % kAlign || t.pitch > 0xffc0) return false;
    const uint32_t sx = (t.off & (kAlign - 1)) / t.cpp;
    return sx + x + w <= kMaxXY && y + h <= kMaxXY &&
           uint64_t{t.off} + uint64_t{y + h - 1} * t.pitch + (x + w) * t.cpp <= vram_usable(d);
}

// The surfaces and formats of a 2D operation, sent when they changed
template <typename D> void surfaces(D* d, const Target2d& dst, const Target2d& src, uint32_t mask) {
    State2d& s = d->s2d;
    const uint32_t v[4] = {surf_format(dst.cpp), dst.pitch << 16 | src.pitch, src.off & ~(kAlign - 1), dst.off & ~(kAlign - 1)};
    if (!s.surf_valid || __builtin_memcmp(v, s.surf, sizeof(v))) {
        push(d, kScSurf2d, kS2Format, v, 4);
        __builtin_memcpy(s.surf, v, sizeof(v)), s.surf_valid = true;
    }
    const uint32_t cf = color_format(dst.cpp), pat = mask | ~all_bits(dst.cpp);
    if (s.pat_fmt != cf) push1(d, kScPattern, kPatColorFmt, cf), s.pat_fmt = cf;
    if (s.pat_color1 != pat) push1(d, kScPattern, kPatColor0 + 4, pat), s.pat_color1 = pat;
}

} // namespace detail

// The user clip rectangle of the 2D objects (made without user clip): the 3D scissor of the DX6 classes
template <typename D> void set_clip(D* d, uint32_t x, uint32_t y, uint32_t w, uint32_t h) {
    State2d& s = d->s2d;
    const uint32_t pt = y << 16 | x, sz = h << 16 | w;
    if (s.clip == pt && s.clip_size == sz) return;
    const uint32_t v[2] = {pt, sz};
    push(d, kScClip, kClipPoint, v, 2);
    s.clip = pt, s.clip_size = sz;
}

// The pattern of COLOR1 = mask with the raster operation 0xca writes value where the mask has ones
template <typename D> bool fill_2d(D* d, const Target2d& t, uint32_t x, uint32_t y, uint32_t w, uint32_t h, uint32_t value, uint32_t mask) {
    if (!detail::usable(d, t, x, y, w, h)) return false;
    const uint32_t all = detail::all_bits(t.cpp);
    if (!(mask &= all)) return true;
    x += (t.off & (detail::kAlign - 1)) / t.cpp;
    detail::surfaces(d, t, t, mask);
    const uint32_t cf = detail::color_format(t.cpp);
    if (d->s2d.gdi_fmt != cf) push1(d, kScGdi, kGdiColorFmt, cf), d->s2d.gdi_fmt = cf;
    push1(d, kScGdi, kGdiColor1, value & all);
    const uint32_t r[2] = {x << 16 | y, w << 16 | h};
    push(d, kScGdi, kGdiRect, r, 2);
    push_kick(d);
    ++d->fills;
    return true;
}

// The blit object orders overlapping copies within a surface itself
template <typename D>
bool copy_2d(D* d, const Target2d& dst, uint32_t dx, uint32_t dy, const Target2d& src, uint32_t sx, uint32_t sy, uint32_t w, uint32_t h) {
    if (!detail::usable(d, dst, dx, dy, w, h) || !detail::usable(d, src, sx, sy, w, h) || dst.cpp != src.cpp) return false;
    dx += (dst.off & (detail::kAlign - 1)) / dst.cpp, sx += (src.off & (detail::kAlign - 1)) / src.cpp;
    detail::surfaces(d, dst, src, ~0u);
    const uint32_t v[3] = {sy << 16 | sx, dy << 16 | dx, h << 16 | w};
    if (d->s2d.source_copy) push1(d, kScRop, kRopRop, 0xcc);
    push(d, kScBlit, kBlitPointIn, v, 3);
    if (d->s2d.source_copy) push1(d, kScRop, kRopRop, kRopMasked);
    push_kick(d);
    ++d->blits;
    return true;
}

// The FbDev 2D hooks on these objects
template <typename D> struct Hooks2d {
    static D* of(FbDev* self) { return reinterpret_cast<D*>(self); }
    static bool fill_rect(FbDev* self, uint32_t off, uint32_t pitch_px, uint32_t x, uint32_t y, uint32_t w, uint32_t h, uint32_t rgb) {
        const uint32_t cpp = self->bpp / 8;
        return fill_2d(of(self), {off, pitch_px * cpp, cpp}, x, y, w, h, rgb, ~0u);
    }
    static bool blit_2d(FbDev* self, uint32_t dst, uint32_t src, uint32_t pitch_px, uint32_t dx, uint32_t dy, uint32_t sx, uint32_t sy, uint32_t w,
                        uint32_t h) {
        const uint32_t cpp = self->bpp / 8;
        return copy_2d(of(self), {dst, pitch_px * cpp, cpp}, dx, dy, {src, pitch_px * cpp, cpp}, sx, sy, w, h);
    }
    static bool fill_area(FbDev* self, const Area& a, uint32_t w, uint32_t h, uint32_t bytes, uint32_t pixel) {
        if (a.off > UINT32_MAX) return false;
        return fill_2d(of(self), {static_cast<uint32_t>(a.off), a.pitch, bytes}, a.x, a.y, w, h, pixel, ~0u);
    }
    static bool copy_area(FbDev* self, const Area& dst, const Area& src, uint32_t w, uint32_t h, uint32_t bytes) {
        if (dst.off > UINT32_MAX || src.off > UINT32_MAX) return false;
        const Target2d td{static_cast<uint32_t>(dst.off), dst.pitch, bytes}, ts{static_cast<uint32_t>(src.off), src.pitch, bytes};
        // the blit orders the overlap of one surface only
        const uint64_t d0 = dst.off + uint64_t{dst.y} * dst.pitch, d1 = dst.off + uint64_t{dst.y + h} * dst.pitch;
        const uint64_t s0 = src.off + uint64_t{src.y} * src.pitch, s1 = src.off + uint64_t{src.y + h} * src.pitch;
        if ((td.off != ts.off || td.pitch != ts.pitch) && d0 < s1 && s0 < d1) return false;
        return copy_2d(of(self), td, dst.x, dst.y, ts, src.x, src.y, w, h);
    }
    static void attach(FbDev& b) {
        b.hw_fill_rect = fill_rect, b.hw_blit_2d = blit_2d;
        b.hw_fill_area = fill_area, b.hw_copy_area = copy_area;
    }
};

} // namespace fb::nv04
