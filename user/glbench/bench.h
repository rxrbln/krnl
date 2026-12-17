// OpenGL micro benchmark: timing shared by its parts
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "GL/gl.h"
#include "libc/stdio.h"

namespace glbench {

constexpr uint32_t kMinTime = 300000; // us per measurement

uint32_t now_us();

// Repeats f until kMinTime has passed; reports the time of one call
template <class F> void bench(const char* name, uint32_t per_call, const F& f) {
    f(); // shaders, textures and buffers exist from here on
    glFinish();
    uint32_t n = 0, batch = 1, t = 0;
    const uint32_t t0 = now_us();
    do {
        for (uint32_t i = 0; i < batch; ++i) f();
        n += batch;
        glFinish();
        t = now_us() - t0;
        if (t < kMinTime / 8u) batch *= 2u;
    } while (t < kMinTime);
    const uint64_t ns = uint64_t{t} * 1000u / (uint64_t{n} * per_call);
    printf("%-34s %8u.%02u us  (%u)\n", name, static_cast<uint32_t>(ns / 1000u), static_cast<uint32_t>(ns % 1000u / 10u), n * per_call);
}

// Clears, sampling, hidden pixels, multisampling and frames at window size; returns the number of wrong pictures
uint32_t raster_tests();
// Fragment shader bound fills at 1024x768; returns the number of programs that do not build
uint32_t glsl_tests();

} // namespace glbench
