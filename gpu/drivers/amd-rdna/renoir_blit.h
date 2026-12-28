// Renoir linear SDMA packets. Offsets are relative to the exposed framebuffer.
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#pragma once
#include "drivers/fb_drv.h"

namespace fb::rdna::renoir {
struct Blit {
    bool overlap = false;
    uint64_t dst = 0, src = 0;
    uint32_t row = 0, rows = 0, dp = 0, sp = 0, color = 0;

    bool plan(uint64_t limit, const Area& to, const Area* from, uint32_t w, uint32_t h,
              uint32_t bytes, uint32_t pixel) {
        // One submission, at most 2160 seven-dword packets plus fence and padding.
        if (!w || !h || h > 2160 || (bytes != 1 && bytes != 2 && bytes != 4)) return false;
        const uint64_t n = uint64_t{w} * bytes;
        if ((n & 3) || n > (4u << 20)) return false;
        auto range = [&](const Area& a, uint64_t& start, uint64_t& end) {
            const uint64_t x = uint64_t{a.x} * bytes;
            if ((a.pitch & 3) || x + n > a.pitch || a.off >= limit) return false;
            const uint64_t skip = uint64_t{a.y} * a.pitch + x;
            if (skip > limit - a.off) return false;
            start = a.off + skip;
            const uint64_t span = uint64_t{h - 1} * a.pitch + n;
            if ((start & 3) || span > limit - start) return false;
            end = start + span;
            return true;
        };
        uint64_t de, se;
        if (!range(to, dst, de)) return false;
        if (from && !range(*from, src, se)) return false;
        overlap = from && src < de && dst < se;
        dp = to.pitch;
        sp = from ? from->pitch : 0;
        color = bytes == 1 ? (pixel & 255u) * 0x01010101u :
                bytes == 2 ? (pixel & 65535u) * 0x10001u : pixel;
        row = static_cast<uint32_t>(n);
        rows = h;
        if (dp == row && (!sp || sp == row) && n * h <= (4u << 20)) {
            row *= h;
            rows = 1;
        }
        return true;
    }

    template<class Ring>
    void emit(Ring& q, uint64_t origin) const {
        // A contiguous framebuffer can exceed one 22-bit count field.
        // Pack adjacent rows into full-size packets, leaving pitch gaps
        // untouched for subrectangles. Each packet spans at least one row
        // except the last, so the original ring space bound still holds.
        const bool linear = dp == row && (!sp || sp == row);
        uint64_t left = uint64_t{row} * rows;
        uint64_t to = origin + dst, from = origin + src;
        while (left) {
            const uint32_t n = !linear ? row : left > (4u << 20) ? (4u << 20) : static_cast<uint32_t>(left);
            if (sp) {
                q.put(1); // COPY_LINEAR
                q.put(n - 1);
                q.put(0);
                q.address(from);
                q.address(to);
                from += linear ? n : sp;
            } else {
                q.put(11u | (2u << 30)); // CONSTANT_FILL, repeat a whole dword
                q.address(to);
                q.put(color);
                q.put(n - 1);
            }
            to += linear ? n : dp;
            left -= n;
        }
    }
};
}
