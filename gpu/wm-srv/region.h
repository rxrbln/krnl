// Minimal freestanding 2D rectangle-list Region algebra for wm-srv compositing & XAA clipping
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stddef.h>
#include <stdint.h>

namespace wm {

struct Rect {
    int32_t x0 = 0, y0 = 0, x1 = 0, y1 = 0; // half-open [x0, x1) x [y0, y1)

    bool empty() const { return x1 <= x0 || y1 <= y0; }
    int32_t width() const { return empty() ? 0 : x1 - x0; }
    int32_t height() const { return empty() ? 0 : y1 - y0; }

    static Rect xywh(int32_t x, int32_t y, int32_t w, int32_t h) {
        return {x, y, x + (w > 0 ? w : 0), y + (h > 0 ? h : 0)};
    }
};

inline Rect intersect(Rect a, Rect b) {
    const int32_t x0 = a.x0 > b.x0 ? a.x0 : b.x0;
    const int32_t y0 = a.y0 > b.y0 ? a.y0 : b.y0;
    const int32_t x1 = a.x1 < b.x1 ? a.x1 : b.x1;
    const int32_t y1 = a.y1 < b.y1 ? a.y1 : b.y1;
    return (x1 > x0 && y1 > y0) ? Rect{x0, y0, x1, y1} : Rect{};
}

inline bool overlaps(Rect a, Rect b) {
    return !intersect(a, b).empty();
}

// Fixed-capacity disjoint rectangle set for occlusion subtraction and damage clipping.
template <size_t kCap = 64>
struct Region {
    Rect   rects[kCap]{};
    size_t count = 0;

    void clear() { count = 0; }
    bool empty() const { return count == 0; }

    void set(Rect r) {
        count = 0;
        if (!r.empty() && kCap > 0) rects[count++] = r;
    }

    bool add(Rect r) {
        if (r.empty()) return true;
        if (count >= kCap) return false;
        rects[count++] = r;
        return true;
    }

    // Subtract `cut` from every rectangle in this region (splitting into up to 4 non-overlapping pieces).
    // Preserves full coverage on capacity overflow by collapsing a split to its bounding box instead of dropping rects.
    void subtract(Rect cut) {
        if (cut.empty() || count == 0) return;
        Region next{};
        for (size_t i = 0; i < count; ++i) {
            const Rect r = rects[i];
            const Rect hit = intersect(r, cut);
            if (hit.empty()) {
                (void)next.add(r);
                continue;
            }
            Rect pieces[4]{};
            size_t np = 0;
            // Top strip
            if (hit.y0 > r.y0) pieces[np++] = Rect{r.x0, r.y0, r.x1, hit.y0};
            // Bottom strip
            if (hit.y1 < r.y1) pieces[np++] = Rect{r.x0, hit.y1, r.x1, r.y1};
            // Left strip (between hit.y0 and hit.y1)
            if (hit.x0 > r.x0) pieces[np++] = Rect{r.x0, hit.y0, hit.x0, hit.y1};
            // Right strip (between hit.y0 and hit.y1)
            if (hit.x1 < r.x1) pieces[np++] = Rect{hit.x1, hit.y0, r.x1, hit.y1};
            if (np == 0) continue;
            const size_t rem = count - 1u - i;
            if (next.count + np + rem <= kCap) {
                for (size_t k = 0; k < np; ++k) (void)next.add(pieces[k]);
            } else {
                Rect bbox = pieces[0];
                for (size_t k = 1; k < np; ++k) {
                    if (pieces[k].x0 < bbox.x0) bbox.x0 = pieces[k].x0;
                    if (pieces[k].y0 < bbox.y0) bbox.y0 = pieces[k].y0;
                    if (pieces[k].x1 > bbox.x1) bbox.x1 = pieces[k].x1;
                    if (pieces[k].y1 > bbox.y1) bbox.y1 = pieces[k].y1;
                }
                (void)next.add(bbox);
            }
        }
        *this = next;
    }

    // Clip every rectangle in this region to `clip`.
    void intersect_with(Rect clip) {
        if (clip.empty()) { count = 0; return; }
        size_t out = 0;
        for (size_t i = 0; i < count; ++i) {
            const Rect h = intersect(rects[i], clip);
            if (!h.empty()) rects[out++] = h;
        }
        count = out;
    }
};

} // namespace wm
