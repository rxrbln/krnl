// Fixed-function tessellator: domain points and primitives of a patch
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "core/shader/ir.h"

namespace gpu::tess {

struct Point {
    float u, v;
};

struct Patch {
    Vec<Point> points;   // each position once
    Vec<uint32_t> index; // two per line, three per triangle, one per point in point mode
};

// Subdivides a patch by the rules of Vulkan 1.0 chapter 21 for an evaluation shader with these modes. The two shorter
// segments of fractional spacing are where Direct3D 11 places them, as GPUs do. Patches with a used outer level that
// is not above 0 have no primitives. false: out of memory.
bool tessellate(shader::Domain domain, shader::Spacing spacing, bool ccw, bool point_mode, const float outer[4],
                const float inner[2], Patch& out);

} // namespace gpu::tess
