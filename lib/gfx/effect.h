// Effects: what each one is, chains and graphs of them, and the way through memory. gpu.h has the way through shaders.
// Copyright (C) 2027 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "blur.h"
#include "matrix.h"
#include "surface.h"

#include <cstddef>
#include <cstdint>

namespace gfx {

// Moves a picture by whole pixels.
struct Offset {
    int dx = 0, dy = 0;
};

// One colour, premultiplied, everywhere
struct Flood {
    float c[4] = {0.0f, 0.0f, 0.0f, 0.0f};
};

// Two premultiplied pictures, T on top of B with the alphas ta and ba:
//   Over T + B (1 - ta)   In T ba   Out T (1 - ba)   Atop T ba + B (1 - ta)   Xor T (1 - ba) + B (1 - ta)   Lighter T + B
//   Arithmetic k0 T B + k1 T + k2 B + k3
// Alpha is cut off to 0 to 1, then the colours to 0 to alpha.
struct Composite {
    enum class Op : uint8_t { Over, In, Out, Atop, Xor, Lighter, Arithmetic };
    Op    op = Op::Over;
    float k[4] = {0.0f, 0.0f, 0.0f, 0.0f};

    // The same for every operator: T (f0 + f1 ba) + B (f2 + f3 ta) + f4 T B + f5
    void factors(float f[6]) const;
};

// The blend modes of Compositing 1, one premultiplied picture on top of another
enum class Blend : uint8_t {
    Multiply, Screen, Overlay, Darken, Lighten, ColorDodge, ColorBurn, HardLight, SoftLight, Difference, Exclusion,
    Hue, Saturation, Color, Luminosity
};
constexpr int kBlends = 15;

// To linear light or back to sRGB by the curves of IEC 61966-2-1, on colours that are not premultiplied
enum class Space : uint8_t { Linear, Srgb };

// amplitude * C ^ exponent + offset for the channels of a colour that is not premultiplied, cut off to 0 to 1
struct Transfer {
    float amplitude[4] = {1.0f, 1.0f, 1.0f, 1.0f};
    float exponent[4] = {1.0f, 1.0f, 1.0f, 1.0f};
    float offset[4] = {0.0f, 0.0f, 0.0f, 0.0f};
};

// One step: what is done, its numbers, and to what. No code.
struct Effect {
    enum class Kind : uint8_t { Blur, Matrix, Offset, Flood, Composite, Blend, Space, Transfer, Caller }; // Caller: see Steps, not on the GPU
    static constexpr int kBefore = -2; // the result of the step before, of the first one the source
    static constexpr int kSource = -1;

    Kind      kind = Kind::Blur;
    bool      cut = false;   // outside of `keep`, in pixels of the source, is nothing
    Space     space = Space::Linear;
    gfx::Blend blend = gfx::Blend::Multiply;
    uint8_t   takes = 0;     // number of pictures, for Caller
    int       in = kBefore;  // or the number of an earlier step
    int       in2 = kSource; // what Composite and Blend draw on
    Area      keep;
    Blur      blur;
    Matrix    matrix;
    Offset    offset;
    Flood     flood;
    Composite composite;
    Transfer  transfer;

    static Effect of(const Blur& b) { Effect e; e.blur = b; return e; }
    static Effect of(const Matrix& m) { Effect e; e.kind = Kind::Matrix; e.matrix = m; return e; }
    static Effect of(const Offset& o) { Effect e; e.kind = Kind::Offset; e.offset = o; return e; }
    static Effect of(const Flood& f) { Effect e; e.kind = Kind::Flood; e.flood = f; return e; }
    static Effect of(const Composite& c) { Effect e; e.kind = Kind::Composite; e.composite = c; return e; }
    static Effect of(gfx::Blend b) { Effect e; e.kind = Kind::Blend; e.blend = b; return e; }
    static Effect of_caller(int takes) { Effect e; e.kind = Kind::Caller; e.takes = static_cast<uint8_t>(takes < 0 ? 0 : takes > 2 ? 2 : takes); return e; }
    static Effect of(const Transfer& t) { Effect e; e.kind = Kind::Transfer; e.transfer = t; return e; }
    static Effect of(Space s) { Effect e; e.kind = Kind::Space; e.space = s; return e; }

    // Distance in pixels over which it spreads colour
    int reach_x() const { return kind == Kind::Blur ? blur_reach(blur.sigma_x) : 0; }
    int reach_y() const { return kind == Kind::Blur ? blur_reach(blur.sigma_y) : 0; }
    bool repeats() const { return kind == Kind::Blur && blur.edge == Edge::Repeat; }
    int inputs() const { return kind == Kind::Caller ? takes : kind == Kind::Flood ? 0 : kind == Kind::Composite || kind == Kind::Blend ? 2 : 1; }
    // Number of the step that input 0 or 1 of step `i` comes from, kSource, or kBefore if there is no such step
    int input(int k, size_t i) const {
        const int at = k == 0 ? in : in2;
        if (at == kBefore) return static_cast<int>(i) - 1;
        return at >= kSource && at < static_cast<int>(i) ? at : kBefore;
    }
};

// One step in memory: all pictures are RgbaF of the same size, `out` may be one of the inputs. `in` is not read by a flood,
// `in2` only by Composite and Blend. `keep` counts from the first pixel. Every way is within 2 of 255 of what is said above.
bool apply(const Effect& e, const Surface& in, const Surface& in2, const Surface& out);

// n pixels of `top` on `below`; `out` may be one of the two
void blend(uint8_t* out, const uint8_t* top, const uint8_t* below, int n, Blend mode);
void blend(float* out, const float* top, const float* below, int n, Blend mode);
void composite(uint8_t* out, const uint8_t* top, const uint8_t* below, int n, const Composite& c);
// For a shader of the caller: GLSL with the function `name`, vec4 name(vec4 top, vec4 below)
struct BlendSource { const char *name, *glsl; };
BlendSource blend_source(Blend mode);

// What the library has no effect for
class Steps {
public:
    virtual ~Steps() = default;
    // Draws step `i` of the graph into `out`, which is none of the inputs and holds anything; all are RgbaF.
    virtual bool draw(size_t i, const Surface& in, const Surface& in2, const Surface& out) = 0;
};

// All steps on a picture of RGBA in memory, in place. What they move out of it is lost for the steps after them.
// False, and the picture stays as it was, if more than `max_bytes` of results are needed at once. It is undefined if a step
// of the caller fails.
bool apply(const Surface& picture, const Effect* effects, size_t n, Steps* steps = nullptr, size_t max_bytes = ~size_t{0});

} // namespace gfx
