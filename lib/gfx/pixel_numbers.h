// The numbers of effects as the shaders of glsl/ take them
// Copyright (C) 2027 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "effect.h"
#include "pixel_gen.h"

namespace gfx {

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

} // namespace gfx
