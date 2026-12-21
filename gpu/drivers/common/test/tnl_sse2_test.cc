// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
// clang++ -O2 -std=c++20 -Igpu gpu/drivers/common/test/tnl_sse2_test.cc -o /tmp/tnl-test
#include "drivers/common/tnl_sse2.h"
#include <cassert>
#include <cstdint>
#include <cstring>
#include <cstdio>

using fb::tnl::PackedViewport;

static uint32_t seed = 7;
static float next_float() {
    seed = seed * 1664525u + 1013904223u;
    return (int32_t(seed >> 8) - 8388608) / 8388608.f;
}

static bool check(const PackedViewport& p, const float* m, const float* v) {
    float c[4], win[4], clip[4];
    for (int r = 0; r < 4; ++r)
        c[r] = m[r] * v[0] + m[4+r] * v[1] + m[8+r] * v[2] + m[12+r];
    const bool projected = p.project(m, v, clip, win);
    for (int r = 0; r < 4; ++r)
        assert(!memcmp(c+r, clip+r, sizeof(float)) || (__builtin_isnan(c[r]) && __builtin_isnan(clip[r])));
    const float w = c[3];
    bool inside = (p.lo[2] == 0 ? c[2] : c[2] + w) >= 0 && w - c[2] >= 0;
    for (int i = 0; i < 2; ++i)
        inside &= c[i] - p.lo[i] * w >= 0 && p.hi[i] * w - c[i] >= 0;
    // Exceptional inputs may conservatively return to the scalar path.
    if (!projected) {
        assert(!inside || !__builtin_isfinite(w));
        return false;
    }
    assert(inside);
    const float iw = 1.f / (w > 1e-20f ? w : 1e-20f);
    float ref[4];
    for (int i = 0; i < 3; ++i) {
        const float a = c[i] * iw;
        const float x = a > p.lo[i] ? (a < p.hi[i] ? a : p.hi[i]) : p.lo[i];
        ref[i] = p.bias[i] + x * p.scale[i];
    }
    ref[3] = iw > 1e-20f ? iw : 1e-20f;
    assert(!memcmp(ref, win, sizeof(win)));
    return true;
}

int main() {
    unsigned projected = 0;
    float m[16] = {1,0,0,0, 0,1,0,0, 0,0,1,0, 0,0,0,1};
    PackedViewport p{{-1,-1,-1,0},{1,1,1,1},{400,-240,.5f,0},{400.5f,240.5f,.5f,0}};
    const float values[] = {0,-0.f,1,-1,1.000001f,-1.000001f,1e-21f,__builtin_inff(),__builtin_nanf("")};
    for (int z = 0; z < 2; ++z) {
        p.lo[2] = z ? 0 : -1;
        for (float w : values) for (float x : values) for (float y : values) for (float d : values) {
            float v[] = {x,y,d};
            m[15] = w;
            check(p,m,v);
        }
    }
    for (int n = 0; n < 200000; ++n) {
        for (float& a : m) a = next_float();
        m[15] += 1;
        const float v[] = {next_float(), next_float(), next_float()};
        p.lo = PackedViewport::Quad{-1 + .25f * next_float(), -1 + .25f * next_float(), n % 2 ? 0.f : -1.f, 0};
        p.hi = PackedViewport::Quad{1 + .25f * next_float(), 1 + .25f * next_float(), 1, 1};
        projected += check(p,m,v);
    }
    assert(projected && projected < 200000);
    printf("PASS 200000 randomized transforms (%u projected), 13122 edge cases\n", projected);
}
