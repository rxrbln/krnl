// Client memory layouts shared by libGL and the Win32 bridge.
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#pragma once
#include "gl.h"

namespace glint {

constexpr size_t kMaxPixelMapTable = 256; // GL_MAX_PIXEL_MAP_TABLE
constexpr uint32_t kMaxEvalOrder = 30u;       // GL_MAX_EVAL_ORDER
constexpr uint32_t kEvalMaps = 9u;            // GL_MAPn_COLOR_4 .. GL_MAPn_VERTEX_4
uint64_t image_bytes(bool pack, GLsizei w, GLsizei h, GLsizei d, GLenum format, GLenum type);

// Map index of a GL_MAP1_* / GL_MAP2_* target and its component count, -1 if invalid
inline int map_index(GLenum target, bool two) {
    const GLenum base = two ? GL_MAP2_COLOR_4 : GL_MAP1_COLOR_4;
    return target >= base && target < base + kEvalMaps ? static_cast<int>(target - base) : -1;
}
constexpr uint32_t kMapSize[kEvalMaps] = {4, 1, 3, 1, 2, 3, 4, 3, 4};

} // namespace glint
