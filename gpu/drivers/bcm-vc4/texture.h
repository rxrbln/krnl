// VideoCore IV textures: layout, CPU access and TMU setup words
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "core/pipe.h"
#include "drivers/bcm-vc4/compiler.h"
#include "drivers/bcm-vc4/format.h"
#include "drivers/bcm-vc4/tiling.h"

namespace fb::vc4 {

// ColorSurf/Surface/Texture::tiling of colour BOs in the layout of a one-level 2D texture
constexpr uint32_t kColorTiling = 1;
// Of textures the driver's own blits read: rows of 32-bit pixels, width pixels apart (TexKey::rows)
constexpr uint32_t kRasterTexels = 2;

// False: not a texture of the hardware (3D, arrays, multisampled, formats beyond format.h)
bool tex_layout(const gpu::pipe::Texture& t, Layout& l);
// Copies between rows of packed texels in the layout of the pipe and a level/face of the texture at `tiled`
bool tex_copy(const Layout& l, const Format& f, uint8_t* tiled, uint32_t level, uint32_t face, uint32_t x, uint32_t y, uint32_t w,
              uint32_t h, uint8_t* rows, bool to_tex);

// The levels of a binding the TMU walks. It has no base level of its own: where the levels from the base on lie as those
// of a texture of that size do, the base becomes level 0, else the shader picks the level (TexKey::lod)
struct View {
    uint32_t base = 0, last = 0; // levels of the texture
    bool rebased = false;
    TexKey::Lod lod = TexKey::kHardware;
};
View tex_view(const Layout& l, const gpu::pipe::TexBinding& b);

struct TexWords {
    uint32_t p0 = 0, p1 = 0, p2 = 0; // p2 without the bias bit
    uint32_t border = 0;
};
// gpu: address of the texture
TexWords tex_words(const Layout& l, const Format& f, const gpu::pipe::TexBinding& b, const View& v, uint32_t gpu);
// What the fragment shader has to do for the binding
void tex_key(const Format& f, const gpu::pipe::TexBinding& b, const View& v, TexKey& k);

// abi::kFmtCap* of a format
uint32_t fmt_caps(abi::PipeFmt f);

} // namespace fb::vc4
