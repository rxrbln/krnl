// NVIDIA Turing / Ampere / Ada copy engine (TURING_DMA_COPY_A / AMPERE_DMA_COPY_A/B): 2D fill/copy & block-linear
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "tur.h"
#include "drivers/nv-common/fifo_fence.h"

namespace fb::tur {
namespace {

// Methods and fields of clc5b5.h / clc6b5.h / clc7b5.h.
constexpr uint32_t kSetObject = 0x0000, kLaunchDma = 0x0300, kOffsetInUpper = 0x0400, kOffsetOutUpper = 0x0408,
                   kPitchOut = 0x0414, kLineLengthIn = 0x0418;
constexpr uint32_t kSetRemapConstA = 0x0700, kSetRemapComponents = 0x0708;
constexpr uint32_t kLaunchPipelined = 1, kLaunchNonPipelined = 2, kLaunchFlush = 1u << 2, kLaunchSrcPitch = 1u << 7,
                   kLaunchDstPitch = 1u << 8, kLaunchMultiLine = 1u << 9, kLaunchRemap = 1u << 10;
constexpr uint32_t kSetDstBlockSize = 0x070c, kSetSrcBlockSize = 0x0728;
constexpr uint32_t kGobFermi8 = 1u << 12;
constexpr uint32_t kRemapConstA = 4;
constexpr uint32_t kMaxLine = 1u << 15, kMaxRows = 1u << 15;

Ring ring(Device& d) { return Ring(d, d.chans[static_cast<uint32_t>(d.ce_chan)]); }

bool to_va(const Device& d, const Area& a, uint32_t w, uint32_t h, uint32_t bytes, uint64_t& va) {
    if (!w || !h || !a.pitch || w > kMaxLine || h > kMaxRows || (uint64_t{a.x} + w) * bytes > a.pitch) return false;
    const uint64_t first = d.scanout_vram + a.off + uint64_t{a.y} * a.pitch + uint64_t{a.x} * bytes;
    const uint64_t end = first + uint64_t{h - 1} * a.pitch + uint64_t{w} * bytes;
    if (end > d.bar1_size - kCpuPoolSize) return false;
    va = kVmBase + first;
    return true;
}

bool fill_area(FbDev* self, const Area& dst, uint32_t w, uint32_t h, uint32_t bytes, uint32_t pixel) {
    Device& d = dev(self);
    uint64_t va;
    if ((bytes != 1 && bytes != 2 && bytes != 4) || d.ce_chan < 0 || !to_va(d, dst, w, h, bytes, va)) return false;
    Ring r = ring(d);
    Pb pb(r, 14);
    if (!pb.ok()) return false;
    pb.sq(0, kSetRemapConstA, pixel);
    pb.sq(0, kSetRemapComponents, kRemapConstA | (bytes - 1) << 16);
    pb.sq(0, kOffsetOutUpper, static_cast<uint32_t>(va >> 32), static_cast<uint32_t>(va));
    pb.sq(0, kPitchOut, dst.pitch);
    pb.sq(0, kLineLengthIn, w, h);
    pb.sq(0, kLaunchDma, kLaunchPipelined | kLaunchFlush | kLaunchSrcPitch | kLaunchDstPitch | kLaunchRemap |
                             (h > 1 ? kLaunchMultiLine : 0));
    return true;
}

void copy_once(Pb& pb, uint64_t dva, uint64_t sva, uint32_t dpitch, uint32_t spitch, uint32_t bytes_w, uint32_t h,
               uint32_t type) {
    pb.sq(0, kOffsetInUpper, static_cast<uint32_t>(sva >> 32), static_cast<uint32_t>(sva),
          static_cast<uint32_t>(dva >> 32), static_cast<uint32_t>(dva), spitch, dpitch, bytes_w, h);
    pb.sq(0, kLaunchDma, type | kLaunchFlush | kLaunchSrcPitch | kLaunchDstPitch | (h > 1 ? kLaunchMultiLine : 0));
}

bool copy_area(FbDev* self, const Area& dst, const Area& src, uint32_t w, uint32_t h, uint32_t bytes) {
    Device& d = dev(self);
    uint64_t dva, sva;
    if ((bytes != 1 && bytes != 2 && bytes != 4) || d.ce_chan < 0 || !to_va(d, dst, w, h, bytes, dva) ||
        !to_va(d, src, w, h, bytes, sva))
        return false;
    Ring r = ring(d);
    const bool same = dst.off == src.off && dst.pitch == src.pitch;
    const bool overlap = same && dst.x < src.x + w && src.x < dst.x + w && dst.y < src.y + h && src.y < dst.y + h &&
                         (dst.x != src.x || dst.y != src.y);
    if (!overlap) {
        Pb pb(r, 12);
        if (!pb.ok()) return false;
        copy_once(pb, dva, sva, dst.pitch, src.pitch, w * bytes, h, kLaunchPipelined);
        return true;
    }
    const uint64_t pitch = dst.pitch;
    if (dst.y != src.y) {
        const uint32_t band = dst.y > src.y ? dst.y - src.y : src.y - dst.y;
        for (uint32_t done = 0; done < h; done += band) {
            const uint32_t n = h - done < band ? h - done : band;
            const uint32_t off = dst.y > src.y ? h - done - n : done;
            Pb pb(r, 12);
            if (!pb.ok()) return false;
            copy_once(pb, dva + off * pitch, sva + off * pitch, dst.pitch, src.pitch, w * bytes, n,
                      kLaunchNonPipelined);
        }
    } else {
        const uint32_t band = dst.x > src.x ? dst.x - src.x : src.x - dst.x;
        for (uint32_t done = 0; done < w; done += band) {
            const uint32_t n = w - done < band ? w - done : band;
            const uint64_t off = uint64_t{dst.x > src.x ? w - done - n : done} * bytes;
            Pb pb(r, 12);
            if (!pb.ok()) return false;
            copy_once(pb, dva + off, sva + off, dst.pitch, src.pitch, n * bytes, h, kLaunchNonPipelined);
        }
    }
    return true;
}

bool fill_rect(FbDev* self, uint32_t dst, uint32_t pitch_px, uint32_t x, uint32_t y, uint32_t w, uint32_t h,
               uint32_t rgb) {
    return fill_area(self, Area{dst, pitch_px * 4, x, y}, w, h, 4, rgb);
}

bool blit_2d(FbDev* self, uint32_t dst, uint32_t src, uint32_t pitch_px, uint32_t dx, uint32_t dy, uint32_t sx,
             uint32_t sy, uint32_t w, uint32_t h) {
    return copy_area(self, Area{dst, pitch_px * 4, dx, dy}, Area{src, pitch_px * 4, sx, sy}, w, h, 4);
}

bool work(FbDev* self, uint32_t n, GpuWork& w) {
    Device& d = dev(self);
    if (n >= d.chans.size()) return false;
    Ring r(d, d.chans[n]);
    return nv::hw_work_query(r.chan, 0, r.chan.lost ? r.chan.seq : fence_value(r), w);
}

void bl_side(Pb& pb, uint32_t mthd, const CeSurf& s) {
    pb.sq(0, mthd, kGobFermi8 | uint32_t{s.bd} << 8 | uint32_t{s.bh} << 4, s.width, s.height, s.depth, s.z,
          s.y << 16 | s.x);
}

CeSurf bl_origin(CeSurf s) {
    if (s.pitch || s.x <= 0xffff) return s;
    const uint32_t k = s.x / 64;
    s.va += uint64_t{k} * (512ull << (s.bh + s.bd));
    s.x -= k * 64;
    return s;
}

} // namespace

bool ce_surf_ok(const CeSurf& s, uint32_t w_bytes, uint32_t h) {
    if (!s.va || !w_bytes || !h || w_bytes > kMaxLine || h > kMaxRows) return false;
    if (s.pitch) return uint64_t{s.x} + w_bytes <= s.pitch;
    return s.bh <= 5 && s.bd <= 5 && s.x <= 0xffff && s.y <= 0xffff && uint64_t{s.x} + w_bytes <= s.width &&
           uint64_t{s.y} + h <= s.height && s.z < s.depth;
}

bool ce_copy(Device& d, const CeSurf& dst_in, const CeSurf& src_in, uint32_t w_bytes, uint32_t h) {
    const CeSurf dst = bl_origin(dst_in), src = bl_origin(src_in);
    if (d.ce_chan < 0 || !ce_surf_ok(dst, w_bytes, h) || !ce_surf_ok(src, w_bytes, h)) return false;
    auto start = [](const CeSurf& s) { return s.pitch ? s.va + uint64_t{s.y} * s.pitch + s.x : s.va; };
    const uint64_t sva = start(src), dva = start(dst);
    Ring r = ring(d);
    Pb pb(r, 26);
    if (!pb.ok()) return false;
    if (!src.pitch) bl_side(pb, kSetSrcBlockSize, src);
    if (!dst.pitch) bl_side(pb, kSetDstBlockSize, dst);
    pb.sq(0, kOffsetInUpper, static_cast<uint32_t>(sva >> 32), static_cast<uint32_t>(sva),
          static_cast<uint32_t>(dva >> 32), static_cast<uint32_t>(dva), src.pitch, dst.pitch, w_bytes, h);
    pb.sq(0, kLaunchDma, kLaunchPipelined | kLaunchFlush | (src.pitch ? kLaunchSrcPitch : 0) |
                             (dst.pitch ? kLaunchDstPitch : 0) | (h > 1 ? kLaunchMultiLine : 0));
    return true;
}

bool ce_init(Device& d) {
    const Mmio& m = d.mmio;
    const Engine* ce = nullptr;
    for (const Engine& e : d.engines) {
        if ((e.type != EngType::kCe0 && e.type != EngType::kCe1 && e.type != EngType::kCe2) || e.runlist < 0) continue;
        bool shared = false;
        for (const Engine& g : d.engines) shared |= g.type == EngType::kGr && g.runlist == e.runlist;
        if (!shared) {
            ce = &e;
            break;
        }
    }
    if (!ce) return d.fail("ce: no copy engine on its own runlist");
    if (ce->reset >= 0 && !d.chip->ampere()) {
        const uint32_t bit = 1u << ce->reset;
        m.mask(0x200, bit, 0);
        (void)m.rd(0x200);
        m.mask(0x200, bit, bit);
        (void)m.rd(0x200);
    }
    d.ce_chan = chan_new(d, *ce);
    if (d.ce_chan < 0) return false;
    Ring r = ring(d);
    {
        Pb pb(r, 2);
        if (!pb.ok()) return d.fail("ce: push");
        pb.sq(0, kSetObject, d.chip->cls_copy);
    }
    if (!fence_wait(r, fence_emit(r))) {
        d.ce_chan = -1;
        return d.fail("ce: channel does not run");
    }
    return true;
}

void ce_hook(Device& d) {
    FbDev& b = d.base;
    b.hw_2d_accel = true;
    b.hw_fill_rect = fill_rect;
    b.hw_blit_2d = blit_2d;
    b.hw_fill_area = fill_area;
    b.hw_copy_area = copy_area;
    b.hw_wait_idle = [](FbDev* self) { chans_idle(dev(self)); };
    b.hw_work = work;
}

void ce_lost(Device& d) {
    FbDev& b = d.base;
    if (!b.hw_2d_accel) return;
    b.hw_2d_accel = false;
    b.hw_fill_rect = nullptr;
    b.hw_blit_2d = nullptr;
    b.hw_fill_area = nullptr;
    b.hw_copy_area = nullptr;
    d.log("ce: channel lost, 2D acceleration disabled");
}

} // namespace fb::tur
