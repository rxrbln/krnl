// Host Rivr-JIT test for lib/media post-processing shaders (EPX & CRT Fragment + Compute, GLSL, GL/VK headers)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#define MEDIA_ENABLE_SW_PIPE_JIT 1
#include "media/filter.h"
#include "media/filter_drm.h"
#include "media/filter_gl.h"
#include "media/filter_vk.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <vector>

namespace usr {
void* malloc(size_t n) { return std::malloc(n); }
void* realloc(void* p, size_t n) { return std::realloc(p, n); }
void free(void* p) { std::free(p); }
} // namespace usr

namespace {

int g_pass = 0, g_fail = 0;

#define CHECK(expr) do { \
    if (expr) { ++g_pass; } \
    else { ++g_fail; std::fprintf(stderr, "FAIL [%s:%d]: %s\n", __FILE__, __LINE__, #expr); } \
} while (0)

void test_epx_jit(bool compute) {
    media::FilterSpec sp;
    CHECK(media::parse_filter_spec(compute ? "epx+compute" : "epx+fragment", sp));

    media::JitShaderFilter jit;
    const bool ok = jit.init(sp, compute);
    if (!ok) std::fprintf(stderr, "EPX %s compile error: %s\n", compute ? "compute" : "fragment", jit.last_error().c_str());
    CHECK(ok && jit.is_compute() == compute);

    // 3x3 diagonal pattern -> 6x6
    std::vector<uint8_t> src(3 * 3 * 4, 0), dst_jit(6 * 6 * 4, 0), dst_sw(6 * 6 * 4, 0);
    auto set_px = [&](uint32_t x, uint32_t y, uint8_t r, uint8_t g, uint8_t b) {
        size_t o = (y * 3 + x) * 4;
        src[o] = r; src[o + 1] = g; src[o + 2] = b; src[o + 3] = 255;
    };
    set_px(1, 0, 255, 255, 255);
    set_px(0, 1, 255, 255, 255);

    media::FilterSurface s{src.data(), 3, 3, 12, media::FilterPixelFmt::Rgba8};
    media::FilterSurface dj{dst_jit.data(), 6, 6, 24, media::FilterPixelFmt::Rgba8};
    media::FilterSurface ds{dst_sw.data(), 6, 6, 24, media::FilterPixelFmt::Rgba8};

    CHECK(jit.apply(dj, s));
    media::SwVideoFilter sw;
    CHECK(sw.init(sp) && sw.apply(ds, s));

    // Must match reference pixel-for-pixel!
    CHECK(dst_jit == dst_sw);
    CHECK(dst_jit[(2 * 6 + 2) * 4] == 255); // smoothed corner
    CHECK(dst_jit[(2 * 6 + 3) * 4] == 0);
    CHECK(dst_jit[(3 * 6 + 2) * 4] == 0);
    CHECK(dst_jit[(3 * 6 + 3) * 4] == 0);
}

void test_crt_jit(bool compute) {
    media::FilterSpec sp;
    CHECK(media::parse_filter_spec(compute ? "crt+compute" : "crt+fragment", sp));

    media::JitShaderFilter jit;
    const bool ok = jit.init(sp, compute);
    if (!ok) std::fprintf(stderr, "CRT %s compile error: %s\n", compute ? "compute" : "fragment", jit.last_error().c_str());
    CHECK(ok && jit.is_compute() == compute);

    std::vector<uint8_t> src(16 * 12 * 4), dst_jit(48 * 36 * 4, 0), dst_sw(48 * 36 * 4, 0);
    for (size_t i = 0; i < 16 * 12; ++i) {
        src[i * 4 + 0] = 200; src[i * 4 + 1] = 200; src[i * 4 + 2] = 200; src[i * 4 + 3] = 255;
    }

    media::FilterSurface s{src.data(), 16, 12, 64, media::FilterPixelFmt::Rgba8};
    media::FilterSurface dj{dst_jit.data(), 48, 36, 48 * 4, media::FilterPixelFmt::Rgba8};
    media::FilterSurface ds{dst_sw.data(), 48, 36, 48 * 4, media::FilterPixelFmt::Rgba8};

    CHECK(jit.apply(dj, s));
    media::SwVideoFilter sw;
    CHECK(sw.init(sp) && sw.apply(ds, s));

    // Verify flat geometry: corner (0,0) is visible (no barrel distortion crop)
    CHECK(dst_jit[0] > 100 && dst_jit[1] > 80 && dst_jit[2] > 80);
    // Verify Trinitron RGB aperture-grille stripes at scanline center y=19, x=24,25,26
    const size_t c0 = (19 * 48 + 24) * 4, c1 = (19 * 48 + 25) * 4, c2 = (19 * 48 + 26) * 4;
    CHECK(dst_jit[c0 + 0] > dst_jit[c0 + 1]);
    CHECK(dst_jit[c1 + 1] > dst_jit[c1 + 0]);
    CHECK(dst_jit[c2 + 2] > dst_jit[c2 + 1]);
    // Verify Gaussian scanline modulation (row center y=19 brighter than row gap y=18)
    CHECK(dst_jit[(19 * 48 + 25) * 4 + 1] > dst_jit[(18 * 48 + 25) * 4 + 1]);
    // Verify close agreement with SW reference across entire 48x36 frame (within +/-2 LSB rounding)
    int max_diff = 0;
    for (size_t i = 0; i < dst_jit.size(); ++i) {
        int d = std::abs(static_cast<int>(dst_jit[i]) - static_cast<int>(dst_sw[i]));
        if (d > max_diff) max_diff = d;
    }
    CHECK(max_diff <= 2);
}

void test_custom_glsl_as_callback() {
    media::FilterSpec sp{};
    sp.kind = media::FilterKind::CustomGlsl;
    sp.stage = media::FilterStage::Compute;
    sp.name = "custom-swap-rb";
    sp.glsl_source =
        "#version 430 core\n"
        "layout(local_size_x = 8, local_size_y = 8) in;\n"
        "layout(std140, binding = 0) uniform PostProc {\n"
        "    vec4 u_src_size; vec4 u_dst_size; vec4 u_src_rect;\n"
        "    vec4 u_params; vec4 u_dst_clip; vec4 u_clip_size;\n"
        "};\n"
        "layout(binding = 0) uniform sampler2D u_src;\n"
        "layout(rgba8, binding = 0) writeonly uniform image2D u_dst;\n"
        "void main() {\n"
        "    uvec2 gid = gl_GlobalInvocationID.xy;\n"
        "    if (float(gid.x) >= u_clip_size.x || float(gid.y) >= u_clip_size.y) return;\n"
        "    vec2 uv = (vec2(gid) + 0.5) * u_dst_size.zw;\n"
        "    vec4 c = textureLod(u_src, uv, 0.0);\n"
        "    imageStore(u_dst, ivec2(gid), vec4(c.b, c.g, c.r, 1.0));\n"
        "}\n";

    media::JitShaderFilter jit;
    CHECK(jit.init(sp, true) && jit.is_compute());

    // Wrap the Rivr-JIT shader directly as a reusable media::FilterCallback via SwVideoFilter!
    media::SwVideoFilter wrapper;
    CHECK(wrapper.init(jit.as_callback_spec()));

    std::vector<uint8_t> src(4 * 4 * 4), dst(8 * 8 * 4, 0);
    for (size_t i = 0; i < 16; ++i) {
        src[i * 4 + 0] = 240; src[i * 4 + 1] = 100; src[i * 4 + 2] = 30; src[i * 4 + 3] = 255;
    }
    media::FilterSurface s{src.data(), 4, 4, 16, media::FilterPixelFmt::Rgba8};
    media::FilterSurface d{dst.data(), 8, 8, 32, media::FilterPixelFmt::Rgba8};
    CHECK(wrapper.apply(d, s));
    CHECK(dst[0] == 30 && dst[1] == 100 && dst[2] == 240 && dst[3] == 255);
}

void test_all_builtin_filters_jit(bool compute) {
    // Pattern with edges, gradients, and flat regions to test every built-in filter across JIT vs SW.
    std::vector<uint8_t> src(16 * 12 * 4);
    for (uint32_t y = 0; y < 12; ++y) {
        for (uint32_t x = 0; x < 16; ++x) {
            const size_t o = (y * 16 + x) * 4;
            const bool hi = ((x / 4) ^ (y / 4)) & 1;
            src[o + 0] = static_cast<uint8_t>(hi ? 210 : 40 + x * 8);
            src[o + 1] = static_cast<uint8_t>(hi ? 160 : 50 + y * 10);
            src[o + 2] = static_cast<uint8_t>(hi ? 90  : 180 - x * 6);
            src[o + 3] = 255;
        }
    }
    media::FilterSurface s{src.data(), 16, 12, 64, media::FilterPixelFmt::Rgba8};

    const char* names[] = {"sharp", "scanlines", "slotmask", "lcd", "cas", "bicubic", "amber", "green"};
    for (const char* name : names) {
        media::FilterSpec sp;
        CHECK(media::parse_filter_spec(name, sp));
        media::JitShaderFilter jit;
        const bool ok = jit.init(sp, compute);
        if (!ok) std::fprintf(stderr, "%s %s compile error: %s\n", name, compute ? "compute" : "fragment", jit.last_error().c_str());
        CHECK(ok && jit.is_compute() == compute);

        std::vector<uint8_t> dst_jit(48 * 36 * 4, 0), dst_sw(48 * 36 * 4, 0);
        media::FilterSurface dj{dst_jit.data(), 48, 36, 48 * 4, media::FilterPixelFmt::Rgba8};
        media::FilterSurface ds{dst_sw.data(), 48, 36, 48 * 4, media::FilterPixelFmt::Rgba8};

        CHECK(jit.apply(dj, s));
        media::SwVideoFilter sw;
        CHECK(sw.init(sp) && sw.apply(ds, s));

        // Bicubic SW uses exact 16-tap separable while shader uses 5-tap bilinear Catmull-Rom;
        // SlotMask fragment can differ by ~6 LSB on exact 3x integer row-center boundaries where f.y == +/-1e-7.
        const int tol = (sp.kind == media::FilterKind::Bicubic) ? 24 :
                        (sp.kind == media::FilterKind::SlotMask && !compute) ? 8 : 4;
        int max_diff = 0;
        for (size_t i = 0; i < dst_jit.size(); ++i) {
            const int d = std::abs(static_cast<int>(dst_jit[i]) - static_cast<int>(dst_sw[i]));
            if (d > max_diff) max_diff = d;
        }
        if (max_diff > tol) {
            std::fprintf(stderr, "%s %s max_diff=%d (tol=%d)\n", name, compute ? "compute" : "fragment", max_diff, tol);
        }
        CHECK(max_diff <= tol);
    }
}

} // namespace

int main() {
    test_epx_jit(false);
    test_epx_jit(true);
    test_crt_jit(false);
    test_crt_jit(true);
    test_all_builtin_filters_jit(false);
    test_all_builtin_filters_jit(true);
    test_custom_glsl_as_callback();
    std::printf("krnl/lib/media Rivr-JIT shader filter tests: %d passed, %d failed\n", g_pass, g_fail);
    return g_fail == 0 ? 0 : 1;
}
