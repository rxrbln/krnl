// Renoir GFX9 single-sample color compression, private to renoir_draw.cc.
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#pragma once

namespace renoir_dcc {
bool active(const ColorSurf& s) {
    const auto c = renoir_layout::color(s.width, s.height);
    return c.pitch && s.pitch == c.pitch && s.tiling == 9 && s.bytes == c.bytes();
}

// Internal uncompressed test surfaces have no metadata tail.
constexpr uint64_t address(uint64_t mc, uint32_t w, uint32_t h, uint32_t pitch, uint32_t mode, uint64_t size) {
    if (mode != 9 || (mc & (renoir_layout::kAlign - 1))) return 0;
    const auto c = renoir_layout::color(w, h);
    return c.pitch && pitch == c.pitch && size == c.bytes() ? mc + c.pixels : 0;
}

// 256B uncompressed blocks, independent 64B blocks with a 64B minimum
// on the APU. The texture unit can read this encoding directly.
constexpr uint32_t control(uint64_t meta) {
    return meta ? (2u << 2) | (1u << 4) | (1u << 9) : 0;
}

template<class Stream> void bind(Stream& cmd, uint64_t meta) {
    // CB_DCC_CONTROL: no sharing between MRTs, watermark 4. Disable
    // clear-register-dependent codes so every block is texture readable.
    cmd.ctx(0x28424, (1u << 1) | (4u << 2) | (1u << 10));
    cmd.ctx(0x28c94, {lo(meta >> 8), hi(meta >> 8)});
}

void texture(uint32_t* desc, uint64_t meta) {
    if (!meta) return;
    // T# carries the metadata block address split between words 5 and 7.
    // Pipe and RB alignment must agree with CB_COLOR0_ATTRIB. Both
    // BGRA8 and RGBA8 have alpha in the most significant byte.
    desc[5] |= (hi(meta >> 8) << 17) | (3u << 26);
    desc[6] |= (1u << 21) | (1u << 22);
    desc[7] = lo(meta >> 8);
}
} // namespace renoir_dcc
