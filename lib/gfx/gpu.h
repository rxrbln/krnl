// Effects on the GPU: the interface that its backends share. gl.h makes the one for OpenGL.
// Copyright (C) 2027 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "blur.h"
#include "matrix.h"
#include "surface.h"

#include <cstddef>
#include <cstdint>
#include <string>

namespace gfx {

// One step of a chain: what is done and its numbers, no code
struct Effect {
    enum class Kind : uint8_t { Blur, Matrix };
    Kind kind = Kind::Blur;
    Blur blur;
    Matrix matrix;

    static Effect of(const Blur& b) {
        Effect e;
        e.blur = b;
        return e;
    }
    static Effect of(const Matrix& m) {
        Effect e;
        e.kind = Kind::Matrix;
        e.matrix = m;
        return e;
    }
    // Distance in pixels over which it spreads colour
    int reach_x() const { return kind == Kind::Blur ? blur_reach(blur.sigma_x) : 0; }
    int reach_y() const { return kind == Kind::Blur ? blur_reach(blur.sigma_y) : 0; }
    bool repeats() const { return kind == Kind::Blur && blur.edge == Edge::Repeat; }
};

// What the context can do, asked from it and tried with a small picture, never taken from its name
struct Caps {
    std::string renderer, version;
    int  max_side = 0;        // of a texture that is drawn to
    bool half_float = false;  // passes keep 16 bit floats, else 8 bits
    bool blur = false;        // the test picture came out as in C++
    int  blur_error = -1;     // the largest difference in it, of 255
};

// Milliseconds that effects may take in C++ before a caller should start a Gpu: making and trying the programs takes about as
// long, so a few small pictures do not pay for it. A guess, gfx_bench prints the time of a start to set it by.
inline constexpr double kStartMs = 50.0;

struct Limits {
    size_t   scratch_bytes = size_t{96} << 20; // of all textures that the library makes
    size_t   programs = 32;
    int64_t  pixels = int64_t{1} << 26;        // drawn by one call
    uint64_t frame_work = uint64_t{1} << 30;   // texels read between two calls of new_frame()
    bool     half_float = true;                // false to save memory
};

enum class Status : uint8_t {
    Ok,
    Unsupported, // by the context, or the test picture was wrong
    TooLarge,    // for the textures or the limits
    OverBudget,  // for this frame
    Lost,        // the context; forget() and make a new one
    Failed,
};

// A result in a texture of the library. It may be smaller than its area and is stretched by linear sampling.
struct Image {
    uint64_t texture = 0;
    uint32_t lease = 0;              // for release()
    int      tex_w = 0, tex_h = 0;
    Format   format = Format::Rgba8;
    float    u0 = 0.0f, v0 = 0.0f, u1 = 0.0f, v1 = 0.0f;  // of the corners of its area
    float    uv_min[2] = {0.0f, 0.0f}, uv_max[2] = {0.0f, 0.0f}; // samples stay inside
    size_t   bytes = 0;
};

// Effects in one context, which has to be current at every call, on one thread.
class Gpu {
public:
    Gpu() = default;
    virtual ~Gpu() = default; // like forget() if release_all() was not called
    Gpu(const Gpu&) = delete;
    Gpu& operator=(const Gpu&) = delete;

    virtual const Caps& caps() = 0;

    // Draws `src` through `n` effects. `area` is the part of the result that is wanted, in pixels of `src`; it may reach beyond it.
    // Outside of `src` is nothing; an effect with Edge::Repeat repeats what is at the edges of `src` when it is its turn.
    // A picture in memory is uploaded first. The caller releases `out`.
    virtual Status run(const Surface& src, const Area& area, const Effect* effects, size_t n, Image& out) = 0;
    // Draws a result in full size into a texture or into memory of the size of its area.
    virtual Status store(const Image& image, const Surface& dst) = 0;
    virtual void release(Image& image) = 0;

    // Starts the count of Limits::frame_work again and frees textures that were not used for a while.
    virtual void new_frame() = 0;
    virtual size_t scratch_bytes() const = 0;
    virtual bool lost() = 0;
    virtual void forget() = 0;      // drops all names without a call, after the context was lost
    virtual void release_all() = 0; // before the context goes
    virtual const std::string& error() const = 0;
};

} // namespace gfx
