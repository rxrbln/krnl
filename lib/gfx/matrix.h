// Colour matrix: what it is, and the way through memory
// Copyright (C) 2027 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "surface.h"

namespace gfx {

// Rows for R, G, B, A with a column for each of R, G, B, A and 1, on colours that are not premultiplied, from 0 to 1.
// Each result is cut off to 0 to 1 and premultiplied by the new alpha.
struct Matrix {
    float m[20] = {1, 0, 0, 0, 0, 0, 1, 0, 0, 0, 0, 0, 1, 0, 0, 0, 0, 0, 1, 0};
};

// In place, for RGBA in memory; false for another surface
bool apply(const Surface& s, const Matrix& m);

} // namespace gfx
