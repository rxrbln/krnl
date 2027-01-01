// vrtl: Windows bitmap RLE8 scanlines
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#pragma once

#include <stdint.h>
#include <stddef.h>

namespace vrtl {

// Microsoft GDI Bitmap Compression, BI_RLE8. Row zero is the bottom row.
// The caller supplies zero-filled storage for skipped pixels and padding.
inline bool dib_rle8(const uint8_t* src, size_t size, uint8_t* dst, unsigned width, unsigned height, unsigned pitch) {
    if (!src || !dst || !width || !height || pitch < width) return false;
    unsigned x = 0, y = 0;
    while (size >= 2) {
        const unsigned count = src[0], code = src[1];
        src += 2;
        size -= 2;
        if (!count && code == 1) return true;
        if (y >= height) return false;
        if (!count && !code) {
            ++y;
            x = 0;
        } else if (!count && code == 2) {
            if (size < 2 || src[0] > width - x || src[1] >= height - y) return false;
            x += src[0];
            y += src[1];
            size -= 2;
            src += 2;
        } else {
            const unsigned n = count ? count : code;
            const unsigned bytes = count ? 0 : (n + 1) & ~1u;
            if (n > width - x || bytes > size) return false;
            auto* out = dst + size_t(y) * pitch + x;
            for (unsigned i = 0; i < n; ++i) out[i] = count ? code : src[i];
            x += n;
            size -= bytes;
            src += bytes;
        }
    }
    return false;
}

} // namespace vrtl
