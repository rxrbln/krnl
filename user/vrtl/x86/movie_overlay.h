// vrtl: indexed movie overlays
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stdint.h>
#include <algorithm>
#include <vector>

namespace vrtl {

// WinG indexed surfaces cannot carry alpha. Keep the mask separately
// from the palette so even solid black foreground pixels survive.
struct MovieOverlay {
    struct Pixel {
        uint32_t background = 0, previous = 0;
        bool opaque = false, painted = false;

        uint32_t composite(uint32_t dst, uint32_t color) {
            if (!painted || dst != previous) background = dst;
            painted = opaque;
            previous = opaque ? color : background;
            return previous;
        }
    };
    std::vector<Pixel> pixels;

    void invalidate(int width, int height, int x, int y, int w, int h) {
        if (pixels.size() != static_cast<unsigned>(width * height)) return;
        const int right = std::min(width, x + w), bottom = std::min(height, y + h);
        for (int row = std::max(0, y); row < bottom; ++row)
            for (int col = std::max(0, x); col < right; ++col)
                pixels[row * width + col].painted = false;
    }
};

} // namespace vrtl
