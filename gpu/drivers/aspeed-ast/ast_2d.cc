// ASPEED AST2000-AST2600 hardware 2D / CMDQ engine (0x8000-0x804C)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/aspeed-ast/ast.h"

namespace fb::ast {

namespace {

bool color_bits(uint32_t cpp, uint32_t& bits) {
    switch (cpp) {
    case 1u: bits = kCmdColor08; return true;
    case 2u: bits = kCmdColor16; return true;
    case 4u: bits = kCmdColor32; return true;
    default: return false;
    }
}

uint32_t screen_cpp(const FbDev* self) { return depth_bpp(self->depth()) / 8u; }

// AST 2D engine requires 8-byte aligned base addresses and pitches.
bool align_surface(uint32_t off, uint32_t pitch, uint32_t cpp, uint32_t x, uint32_t y,
                   uint32_t w, uint32_t h, uint32_t vram_limit,
                   uint32_t& base_out, uint32_t& x_out, uint32_t& y_out) {
    if (!w || !h || !pitch || (pitch & 7u) != 0 || pitch > k2dMaxPitch || (pitch % cpp) != 0)
        return false;
    if (w > k2dMaxDim || h > k2dMaxDim) return false;
    if ((uint64_t{x} + w) * cpp > pitch) return false;

    const uint32_t extra = off & 7u;
    if ((extra % cpp) != 0) return false;
    uint64_t base = off - extra;
    uint32_t adj_x = x + extra / cpp;
    uint32_t adj_y = y;

    // Rebase Y if y + h exceeds 12-bit coordinate range
    if (adj_y + h > k2dMaxDim) {
        base += uint64_t{adj_y} * pitch;
        adj_y = 0u;
    }
    if ((base & 7u) != 0 || adj_x + w > k2dMaxDim || adj_y + h > k2dMaxDim) return false;
    const uint64_t end = base + uint64_t{adj_y + h - 1u} * pitch + uint64_t{adj_x + w} * cpp;
    if (end > vram_limit) return false;

    base_out = static_cast<uint32_t>(base);
    x_out = adj_x;
    y_out = adj_y;
    return true;
}

void emit_reg(AstDev* d, uint32_t reg, uint32_t val) {
    if (d->cmdq_mode && d->vram && d->cmdq_size >= 64u) {
        uint32_t pkt[2];
        ast_cmdq_encode_reg(reg, val, pkt);
        auto* q = reinterpret_cast<volatile uint32_t*>(d->vram + d->cmdq_off + d->cmdq_wr);
        q[0] = pkt[0];
        q[1] = pkt[1];
        d->cmdq_wr = (d->cmdq_wr + 8u) % d->cmdq_size;
        return;
    }
    w32(d->mmio, reg, val);
}

void commit_cmdq(AstDev* d) {
    if (d->cmdq_mode && d->cmdq_size >= 64u) {
        w32(d->mmio, k2dCmdqWrPtr, d->cmdq_wr >> 3);
    }
}

bool hw_fill_rect(FbDev* self, uint32_t dst_off, uint32_t pitch_px,
                  uint32_t x, uint32_t y, uint32_t w, uint32_t h, uint32_t rgb) {
    const uint32_t cpp = screen_cpp(self);
    return ast_2d_fill(dev_of(self), dst_off, pitch_px * cpp, x, y, w, h, cpp, rgb);
}

bool hw_blit_2d(FbDev* self, uint32_t dst_off, uint32_t src_off, uint32_t pitch_px,
                uint32_t dx, uint32_t dy, uint32_t sx, uint32_t sy, uint32_t w, uint32_t h) {
    const uint32_t cpp = screen_cpp(self);
    return ast_2d_copy(dev_of(self), dst_off, pitch_px * cpp, dx, dy,
                       src_off, pitch_px * cpp, sx, sy, w, h, cpp);
}

bool hw_fill_area(FbDev* self, const Area& dst, uint32_t w, uint32_t h, uint32_t bytes, uint32_t pixel) {
    if (dst.off > UINT32_MAX) return false;
    return ast_2d_fill(dev_of(self), static_cast<uint32_t>(dst.off), dst.pitch,
                       dst.x, dst.y, w, h, bytes, pixel);
}

bool hw_copy_area(FbDev* self, const Area& dst, const Area& src, uint32_t w, uint32_t h, uint32_t bytes) {
    if (dst.off > UINT32_MAX || src.off > UINT32_MAX) return false;
    return ast_2d_copy(dev_of(self), static_cast<uint32_t>(dst.off), dst.pitch, dst.x, dst.y,
                       static_cast<uint32_t>(src.off), src.pitch, src.x, src.y, w, h, bytes);
}

} // namespace

void ast_cmdq_encode_reg(uint32_t reg, uint32_t val, uint32_t out_pkt[2]) {
    out_pkt[0] = kCmdqPktSingleHdr | ((reg & 0xFFu) << 16);
    out_pkt[1] = val;
}

bool ast_2d_wait_idle(AstDev* d) {
    if (!d->eng2d_ready) return true;
    ++d->waits;
    for (uint32_t i = 0; i < 0x100000u; ++i) {
        const uint32_t st1 = r32(d->mmio, k2dCmdqRdPtr);
        const uint32_t st2 = r32(d->mmio, k2dCmdqRdPtr);
        if (st1 == 0xFFFFFFFFu && st2 == 0xFFFFFFFFu) return false;
        if (((st1 | st2) & (k2dStatusBusy | k2dCmdqBusy)) == 0u) return true;
    }
    return false;
}

bool ast_2d_fill(AstDev* d, uint32_t dst_off, uint32_t dst_pitch, uint32_t x, uint32_t y,
                 uint32_t w, uint32_t h, uint32_t cpp, uint32_t pixel) {
    uint32_t fmt = 0;
    uint32_t db = 0, dx = 0, dy = 0;
    if (!d->eng2d_ready || !color_bits(cpp, fmt)) return false;
    if (!align_surface(dst_off, dst_pitch, cpp, x, y, w, h, d->vram_usable, db, dx, dy))
        return false;
    if (!ast_2d_wait_idle(d)) return false;

    const uint32_t dst_pitch_h = (dst_pitch & 0x7FF8u) | (static_cast<uint32_t>(k2dMaxDim) << 16);
    emit_reg(d, k2dDstBase, db);
    emit_reg(d, k2dDstPitch, dst_pitch_h);
    emit_reg(d, k2dDstXy, ((dx & 0xFFFu) << 16) | (dy & 0xFFFu));
    emit_reg(d, k2dRectXy, ((w & 0xFFFu) << 16) | (h & 0xFFFu));
    emit_reg(d, k2dFg, pixel);
    emit_reg(d, k2dCmd, kCmdBitblt | fmt | kCmdPatFgColor | kCmdRopPatCopy);
    commit_cmdq(d);
    ++d->fills;
    return true;
}

bool ast_2d_copy(AstDev* d, uint32_t dst_off, uint32_t dst_pitch, uint32_t dx, uint32_t dy,
                 uint32_t src_off, uint32_t src_pitch, uint32_t sx, uint32_t sy,
                 uint32_t w, uint32_t h, uint32_t cpp) {
    uint32_t fmt = 0;
    uint32_t db = 0, adx = 0, ady = 0;
    uint32_t sb = 0, asx = 0, asy = 0;
    if (!d->eng2d_ready || !color_bits(cpp, fmt)) return false;
    if (!align_surface(dst_off, dst_pitch, cpp, dx, dy, w, h, d->vram_usable, db, adx, ady) ||
        !align_surface(src_off, src_pitch, cpp, sx, sy, w, h, d->vram_usable, sb, asx, asy))
        return false;

    uint32_t dir = 0u;
    uint32_t fx_dst = adx, fy_dst = ady, fx_src = asx, fy_src = asy;

    const bool same_surf = (db == sb && dst_pitch == src_pitch);
    if (same_surf) {
        const bool overlap_x = adx < asx + w && asx < adx + w;
        const bool overlap_y = ady < asy + h && asy < ady + h;
        if (overlap_x && overlap_y) {
            if (ady > asy) {
                dir |= kCmdYDec;
                fy_dst = ady + h - 1u;
                fy_src = asy + h - 1u;
            }
            if (adx > asx) {
                dir |= kCmdXDec;
                fx_dst = adx + w - 1u;
                fx_src = asx + w - 1u;
            }
        }
    } else {
        // Decline overlapping copies across distinct base/pitch surfaces.
        const uint64_t s0 = uint64_t{sb} + uint64_t{asy} * src_pitch + uint64_t{asx} * cpp;
        const uint64_t s1 = uint64_t{sb} + uint64_t{asy + h - 1u} * src_pitch + uint64_t{asx + w} * cpp;
        const uint64_t d0 = uint64_t{db} + uint64_t{ady} * dst_pitch + uint64_t{adx} * cpp;
        const uint64_t d1 = uint64_t{db} + uint64_t{ady + h - 1u} * dst_pitch + uint64_t{adx + w} * cpp;
        if (s0 < d1 && d0 < s1) return false;
    }

    if (!ast_2d_wait_idle(d)) return false;

    const uint32_t dst_pitch_h = (dst_pitch & 0x7FF8u) | (static_cast<uint32_t>(k2dMaxDim) << 16);
    emit_reg(d, k2dSrcBase, sb);
    emit_reg(d, k2dSrcPitch, src_pitch & 0x7FF8u);
    emit_reg(d, k2dDstBase, db);
    emit_reg(d, k2dDstPitch, dst_pitch_h);
    emit_reg(d, k2dSrcXy, ((fx_src & 0xFFFu) << 16) | (fy_src & 0xFFFu));
    emit_reg(d, k2dDstXy, ((fx_dst & 0xFFFu) << 16) | (fy_dst & 0xFFFu));
    emit_reg(d, k2dRectXy, ((w & 0xFFFu) << 16) | (h & 0xFFFu));
    emit_reg(d, k2dCmd, kCmdBitblt | fmt | kCmdRopSrcCopy | dir);
    commit_cmdq(d);
    ++d->copies;
    return true;
}

void ast_hw_wait_idle(FbDev* self) {
    (void)ast_2d_wait_idle(dev_of(self));
}

void ast_hw_flush(FbDev* self) {
    (void)ast_2d_wait_idle(dev_of(self));
}

void ast_2d_init(AstDev* d) {
    d->io.cr_rmw(kCr2dCtrl, static_cast<uint8_t>(~(kCrA4Eng2dEn | kCrA4CmdqEn)), kCrA4Eng2dEn);
    w32(d->mmio, k2dCmdqBase, kCmdqMmioMode);
    d->cmdq_mode = false;
    d->eng2d_ready = true;

    FbDev& b = d->base;
    b.hw_2d_accel = true;
    b.hw_fill_rect = hw_fill_rect;
    b.hw_blit_2d = hw_blit_2d;
    b.hw_fill_area = hw_fill_area;
    b.hw_copy_area = hw_copy_area;
    b.hw_wait_idle = ast_hw_wait_idle;
    b.hw_flush = ast_hw_flush;
}

} // namespace fb::ast
