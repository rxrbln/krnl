// Verify staged/scaled output (including NEON on AArch64) against scalar Q10.
// Copyright (C) 2027 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/sunxi-ve/present.h"
#include <cassert>
#include <cstdio>
#include <vector>

namespace {
fb::ve::Rows rows;
using namespace gpu::video;
void compare(unsigned sw, unsigned sh, unsigned width, unsigned height, unsigned matrix, bool full) {
    FrameInfo h{};
    h.visible_width = sw;
    h.visible_height = sh;
    h.width = (sw + 15) & ~15u;
    h.height = (sh + 15) & ~15u;
    h.full_range = full;
    h.matrix = matrix;
    const unsigned size = h.width * h.height, stride = width + 3;
    std::vector<uint8_t> src(size + size / 2);
    std::vector<uint32_t> dst(stride * height, 0x11223344);
    uint32_t seed = 7;
    for (auto& b : src) {
        seed = seed * 1664525u + 1013904223u;
        b = seed >> 24;
    }
    nv12::Params p{};
    assert(nv12::setup(p, width, height, stride * 4, sw, sh, h.width, size, matrix, full));
    Output out{nullptr, stride * 4, width, height};
    assert(rows.present(reinterpret_cast<uint8_t*>(dst.data()), src.data(), out, h));
    for (unsigned y = 0; y < height; ++y) {
        for (unsigned x = 0; x < stride; ++x) {
            uint32_t pixel = x >= width ? 0x11223344 : 0xff000000;
            if (y - p.top < p.h && x - p.left < p.w) {
                const auto sy = ((y - p.top) * p.dy + p.dy / 2) >> 20;
                const auto sx = ((x - p.left) * p.dx + p.dx / 2) >> 20;
                const auto uv = size + (sy / 2) * h.width + (sx & ~1u);
                pixel = fb::ve::Rows::pixel(p, src[sy * h.width + sx], src[uv] - 128, src[uv + 1] - 128);
            }
            assert(dst[y * stride + x] == pixel);
        }
    }
}
} // namespace

int main() {
    for (auto matrix : {1u, 6u}) for (auto full : {false, true}) {
        compare(146, 98, 146, 98, matrix, full);
        compare(146, 98, 93, 75, matrix, full);
        compare(640, 360, 1080, 480, matrix, full);
        compare(1920, 1080, 1920, 1080, matrix, full);
    }
    puts("sunxi-ve: 16 NV12 presentation cases passed");
}
