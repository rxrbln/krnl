// A picture in memory or in a texture, as the effects of lib/gfx take it
// Copyright (C) 2027 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <cstddef>
#include <cstdint>

namespace gfx {

enum class Format : uint8_t {
    Rgba8, // bytes R, G, B, A, premultiplied
    RgbaF, // floats in the same order
    A8,    // coverage
};

constexpr int channels(Format f) { return f == Format::A8 ? 1 : 4; }
constexpr size_t pixel_bytes(Format f) { return f == Format::Rgba8 ? 4u : f == Format::RgbaF ? 16u : 1u; }

// A view: whoever made the memory or the texture keeps it. One of `pixels` and `texture` is set.
struct Surface {
    void*    pixels = nullptr;
    size_t   pitch = 0;        // bytes from a row to the next
    uint64_t texture = 0;      // name or handle of the GPU's interface
    int      w = 0, h = 0;     // of the picture
    int      x = 0, y = 0;     // where it starts in the texture, whose first row is the one with v = 0
    int      tex_w = 0, tex_h = 0;
    Format   format = Format::Rgba8;

    bool empty() const { return w <= 0 || h <= 0 || (!pixels && !texture); }

    static Surface memory(void* pixels, int w, int h, Format format, size_t pitch = 0) {
        Surface s;
        s.pixels = pixels;
        s.w = w, s.h = h;
        s.format = format;
        s.pitch = pitch ? pitch : static_cast<size_t>(w > 0 ? w : 0) * pixel_bytes(format);
        return s;
    }
    static Surface of_texture(uint64_t texture, int w, int h, int tex_w, int tex_h, Format format = Format::Rgba8) {
        Surface s;
        s.texture = texture;
        s.w = w, s.h = h;
        s.tex_w = tex_w, s.tex_h = tex_h;
        s.format = format;
        return s;
    }
};

// Pixels of a picture from (x0, y0) to before (x1, y1); may reach beyond it
struct Area {
    int x0 = 0, y0 = 0, x1 = 0, y1 = 0;
    bool empty() const { return x1 <= x0 || y1 <= y0; }
};

} // namespace gfx
