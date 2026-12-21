// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#pragma once

#if defined(__x86_64__) && defined(__SSE2__)
namespace fb::tnl {

// Process the four components of one vertex together, keeping the indexed
// vertex cache and the original order of multiplications and additions.
struct PackedViewport {
    using Quad = float __attribute__((vector_size(16)));
    Quad lo, hi, scale, bias;

    static Quad column(const float* m) {
        Quad q;
        __builtin_memcpy(&q, m, sizeof(q));
        return q;
    }

    // Always write clip. Return false to let the regular path compute the
    // precise plane mask on clipped vertices and exceptional input.
    bool project(const float* m, const float* v, float* clip, float* win) const {
        const Quad c = column(m) * v[0] + column(m + 4) * v[1] + column(m + 8) * v[2] + column(m + 12);
        __builtin_memcpy(clip, &c, sizeof(c));
        return viewport(c, win);
    }

    bool viewport(Quad c, float* win) const {
        const float w = c[3];
        const Quad zero{};
        const auto inside = (c - lo * w >= zero) & (hi * w - c >= zero);
        if ((__builtin_ia32_movmskps((Quad)inside) & 7) != 7) return false;

        // Exact divide preserves edge agreement across adjacent triangles.
        const float iw = 1.0f / (w > 1e-20f ? w : 1e-20f);
        const Quad ndc = __builtin_ia32_minps(__builtin_ia32_maxps(c * iw, lo), hi);
        Quad out = bias + ndc * scale;
        out[3] = iw > 1e-20f ? iw : 1e-20f;
        __builtin_memcpy(win, &out, sizeof(out));
        return true;
    }
};

} // namespace fb::tnl
#endif
