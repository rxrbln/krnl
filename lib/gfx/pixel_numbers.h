// The numbers of effects as the shaders of glsl/ take them
// Copyright (C) 2027 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "effect.h"
#include "pixel_gen.h"

namespace gfx {

// The effects of blend.glsl, in the order of Blend
#define GFX_BLENDS(X) X(multiply) X(screen) X(overlay) X(darken) X(lighten) X(color_dodge) X(color_burn) X(hard_light) X(soft_light) \
    X(difference) X(exclusion) X(hue) X(saturation) X(color) X(luminosity)

inline pixel::MatrixNumbers numbers_of(const Matrix& m) { // columns from rows
    pixel::MatrixNumbers n;
    for (size_t i = 0; i < 20; ++i) n.matrix[i % 5][i / 5] = m.m[i];
    return n;
}

inline pixel::CompositeNumbers numbers_of(const Composite& c) {
    float f[6];
    c.factors(f);
    return {{f[0], f[1], f[2], f[3]}, {f[4], f[5]}};
}

inline pixel::TransferNumbers numbers_of(const Transfer& t) {
    pixel::TransferNumbers n;
    for (size_t k = 0; k < 4; ++k) {
        const bool flat = t.exponent[k] == 0.0f; // pow(0, 0) is not defined in GLSL
        n.amplitude[k] = flat ? 0.0f : t.amplitude[k];
        n.exponent[k] = flat ? 1.0f : t.exponent[k];
        n.offset[k] = t.offset[k] + (flat ? t.amplitude[k] : 0.0f);
    }
    return n;
}

} // namespace gfx
