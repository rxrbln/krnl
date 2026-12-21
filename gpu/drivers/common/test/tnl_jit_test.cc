// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#include "drivers/common/tnl_jit.h"
#include <cassert>
#include <cstdio>
#include <cstring>

int main() {
    using namespace fb::tnl::mvp_jit;
    unsigned seed = 7;
    auto next = [&]() {
        seed = seed * 1664525u + 1013904223u;
        return (int(seed >> 8) - 8388608) * 0.00001f;
    };
    assert(!lookup(0) && !lookup(11) && !lookup(257));
    unsigned strides[] = {12, 16, 20, 24, 28, 32, 48, 64};
    for (unsigned stride : strides) {
        auto fn = lookup(stride);
        assert(fn && fn == lookup(stride));
        for (unsigned n = 0; n < 10000; ++n) {
            float m[16], src[64], out[16], ref[16];
            for (auto& v : m) v = next();
            for (auto& v : src) v = next();
            for (unsigned i = 0; i < 4; ++i) {
                const float* v = src + i * stride / 4;
                for (unsigned r = 0; r < 4; ++r)
                    ref[4*i+r] = m[r]*v[0] + m[4+r]*v[1] + m[8+r]*v[2] + m[12+r];
            }
            fn(m,src,out);
            assert(!memcmp(ref, out, sizeof(out)));
        }
    }
    assert(!lookup(80));
    puts("PASS 320000 transformed vertices, eight strides and cache overflow");
}
