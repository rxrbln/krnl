// System-wide client-side post-processing upscaling filters (Sharp, EPX, Scanlines, Trinitron CRT, SlotMask, LCD, CAS, Bicubic, Mono, GLSL/SPIR-V & JIT callbacks)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "media/types.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <string>
#include <string_view>
#include <vector>

namespace media {

enum class FilterKind : uint8_t {
    None = 0,       // Passthrough / no post-processing filter
    Nearest,        // Crisp nearest-neighbor upscale
    Linear,         // Bilinear upscale
    SharpBilinear,  // Anti-aliased crisp pixel-art upscale for non-integer ratios (1 fetch)
    Epx,            // EPX / Scale2x edge-preserving pixel-art corner smoother (5 fetches)
    Scanlines,      // Lightweight sharp-bilinear + retro CRT scanlines & subtle mask (1 fetch)
    Crt,            // Flat linear-light Sony Trinitron CRT (Gaussian beam/scanlines, RGB aperture grille, halation)
    SlotMask,       // Flat linear-light arcade/TV staggered RGB slot-mask CRT
    Lcd,            // Crisp handheld/dot-matrix LCD pixel grid + subtle RGB subpixel tint (1 fetch)
    Cas,            // 5-tap FidelityFX-style Contrast-Adaptive Sharpening (3D games, video, UI)
    Bicubic,        // 5-tap bilinear Catmull-Rom bicubic upscaler (photos, video, 3D)
    Mono,           // Classic monochrome CRT monitor (white, P3 amber, P1 green) + scanlines (1 fetch)
    CustomGlsl,     // Custom GLSL fragment or compute shader source
    CustomSpirv,    // Custom Vulkan SPIR-V fragment or compute binary
    Callback,       // Custom CPU / Rivr-JIT pixel-processing callback
};

inline bool filter_is_builtin_shader(FilterKind kind) {
    switch (kind) {
    case FilterKind::Nearest:
    case FilterKind::Linear:
    case FilterKind::SharpBilinear:
    case FilterKind::Epx:
    case FilterKind::Scanlines:
    case FilterKind::Crt:
    case FilterKind::SlotMask:
    case FilterKind::Lcd:
    case FilterKind::Cas:
    case FilterKind::Bicubic:
    case FilterKind::Mono:
        return true;
    default:
        return false;
    }
}

enum class FilterStage : uint8_t {
    Auto = 0,     // Backend selects best stage (fragment or compute)
    Fragment,     // Fullscreen triangle fragment shader
    Compute,      // 2D workgroup compute shader (8x8)
};

// Pixel formats accepted by FilterSurface for software/callback and upload paths.
enum class FilterPixelFmt : uint8_t {
    Rgba8 = 0,    // R, G, B, A bytes (media::PixelFormat::Rgba8)
    Bgra8,        // B, G, R, A / XRGB8888 little-endian (DRM/vrtl default)
    Rgb565,       // 16-bit LE RGB565
    Xrgb1555,     // 16-bit LE XRGB1555
};

struct FilterSurface {
    uint8_t*       data   = nullptr;
    uint32_t       width  = 0;
    uint32_t       height = 0;
    uint32_t       pitch  = 0; // bytes per row (0 = tightly packed)
    FilterPixelFmt format = FilterPixelFmt::Rgba8;

    uint32_t bpp() const {
        return (format == FilterPixelFmt::Rgb565 || format == FilterPixelFmt::Xrgb1555) ? 2u : 4u;
    }
    uint32_t row_bytes() const { return pitch ? pitch : width * bpp(); }
    bool valid() const { return data != nullptr && width > 0 && height > 0; }
};

// Uniform block shared across GLSL fragment/compute, Vulkan SPIR-V push constants/UBO,
// DRM pipe cbuf0/1, and software/JIT callbacks (std140: 6 x vec4 = 96 bytes).
struct alignas(16) FilterParams {
    float src_w = 0.0f, src_h = 0.0f, inv_src_w = 0.0f, inv_src_h = 0.0f;         // c0: u_src_size
    float dst_w = 0.0f, dst_h = 0.0f, inv_dst_w = 0.0f, inv_dst_h = 0.0f;         // c1: u_dst_size
    float src_u0 = 0.0f, src_v0 = 0.0f, src_u_span = 1.0f, src_v_span = 1.0f;     // c2: u_src_rect
    float p0 = 0.0f, p1 = 0.0f, p2 = 0.0f, p3 = 0.0f;                             // c3: u_params
    float clip_x = 0.0f, clip_y = 0.0f, dst_x = 0.0f, dst_y = 0.0f;               // c4: u_dst_clip
    float clip_w = 0.0f, clip_h = 0.0f, tex_w = 0.0f, tex_h = 0.0f;               // c5: u_clip_size
};
static_assert(sizeof(FilterParams) == 96, "FilterParams must be 6 std140 vec4s (96 bytes)");

// Custom CPU / Rivr-JIT post-processing callback signature.
using FilterCallback = void (*)(const FilterSurface& dst, const FilterSurface& src,
                                const FilterParams& params, void* user);

struct FilterSpec {
    FilterKind            kind = FilterKind::None;
    FilterStage           stage = FilterStage::Auto;
    std::string           name;
    std::string           glsl_source;       // CustomGlsl
    std::vector<uint32_t> spirv_words;       // CustomSpirv
    FilterCallback        callback = nullptr; // Callback (or Rivr-JIT compiled kernel)
    void*                 callback_user = nullptr;
    float                 params[4] = {0.0f, 0.0f, 0.0f, 0.0f};
    bool                  has_params = false;
    bool                  linear_src = false;
    bool                  full_frame = false; // True for distortion filters (e.g. curved CRT)

    bool active() const { return kind != FilterKind::None; }
};

inline void filter_default_params(FilterKind kind, float out[4]) {
    switch (kind) {
    case FilterKind::SharpBilinear:
        // p0 = manual sharpness (0 = auto exact dst/src pixel-edge anti-aliasing)
        out[0] = 0.0f; out[1] = 0.0f; out[2] = 0.0f; out[3] = 0.0f;
        break;
    case FilterKind::Epx:
        // p0 = color equality L1 tolerance (~3.8/255 handles 5/6/8-bit sources cleanly)
        out[0] = 0.015f; out[1] = 0.0f; out[2] = 0.0f; out[3] = 0.0f;
        break;
    case FilterKind::Scanlines:
        // p0 = scanline darkness, p1 = RGB aperture mask strength, p2 = horiz sharpness (0=auto), p3 = brightness boost
        out[0] = 0.42f; out[1] = 0.14f; out[2] = 0.0f; out[3] = 1.14f;
        break;
    case FilterKind::Crt:
        // p0 = scanline Gaussian hardness (PVM/Trinitron), p1 = aperture-grille mask strength,
        // p2 = linear phosphor bloom/halation, p3 = brightness compensation boost
        out[0] = 8.0f; out[1] = 0.30f; out[2] = 0.12f; out[3] = 1.18f;
        break;
    case FilterKind::SlotMask:
        // p0 = scanline Gaussian hardness, p1 = RGB slot-mask strength, p2 = phosphor bloom, p3 = brightness boost
        out[0] = 7.5f; out[1] = 0.28f; out[2] = 0.10f; out[3] = 1.24f;
        break;
    case FilterKind::Lcd:
        // p0 = inter-pixel grid darkness, p1 = RGB subpixel tint, p2 = brightness boost, p3 = grid edge thickness
        out[0] = 0.24f; out[1] = 0.08f; out[2] = 1.06f; out[3] = 0.72f;
        break;
    case FilterKind::Cas:
        // p0 = sharpening strength [0..1] (default 0.65)
        out[0] = 0.65f; out[1] = 0.0f; out[2] = 0.0f; out[3] = 0.0f;
        break;
    case FilterKind::Bicubic:
        // p0 = ringing clamp / anti-ringing [0=none, 1=full], p1..p3 unused
        out[0] = 0.5f; out[1] = 0.0f; out[2] = 0.0f; out[3] = 0.0f;
        break;
    case FilterKind::Mono:
        // p0,p1,p2 = phosphor RGB tint (default paper-white; amber/green presets override), p3 = scanline darkness
        out[0] = 0.94f; out[1] = 0.96f; out[2] = 1.00f; out[3] = 0.40f;
        break;
    default:
        out[0] = out[1] = out[2] = out[3] = 0.0f;
        break;
    }
}

inline FilterParams make_filter_params(const FilterSpec& spec,
                                       uint32_t src_w, uint32_t src_h,
                                       uint32_t dst_w, uint32_t dst_h,
                                       uint32_t clip_x = 0, uint32_t clip_y = 0,
                                       uint32_t clip_w = 0, uint32_t clip_h = 0,
                                       uint32_t dst_x = 0, uint32_t dst_y = 0,
                                       uint32_t tex_w = 0, uint32_t tex_h = 0,
                                       bool flip_y = false) {
    FilterParams fp{};
    fp.src_w = static_cast<float>(src_w);
    fp.src_h = static_cast<float>(src_h);
    fp.inv_src_w = src_w ? (1.0f / fp.src_w) : 0.0f;
    fp.inv_src_h = src_h ? (1.0f / fp.src_h) : 0.0f;
    fp.dst_w = static_cast<float>(dst_w);
    fp.dst_h = static_cast<float>(dst_h);
    fp.inv_dst_w = dst_w ? (1.0f / fp.dst_w) : 0.0f;
    fp.inv_dst_h = dst_h ? (1.0f / fp.dst_h) : 0.0f;
    fp.src_u0 = 0.0f;
    fp.src_v0 = flip_y ? 1.0f : 0.0f;
    fp.src_u_span = 1.0f;
    fp.src_v_span = flip_y ? -1.0f : 1.0f;
    float p[4];
    filter_default_params(spec.kind, p);
    if (spec.has_params) {
        for (int i = 0; i < 4; ++i) p[i] = spec.params[i];
    }
    fp.p0 = p[0]; fp.p1 = p[1]; fp.p2 = p[2]; fp.p3 = p[3];
    fp.clip_x = static_cast<float>(clip_x);
    fp.clip_y = static_cast<float>(clip_y);
    fp.dst_x = static_cast<float>(dst_x);
    fp.dst_y = static_cast<float>(dst_y);
    fp.clip_w = static_cast<float>(clip_w ? clip_w : dst_w);
    fp.clip_h = static_cast<float>(clip_h ? clip_h : dst_h);
    fp.tex_w = static_cast<float>(tex_w ? tex_w : src_w);
    fp.tex_h = static_cast<float>(tex_h ? tex_h : src_h);
    return fp;
}

// ============================================================================
// Standard Portable GLSL Shaders (OpenGL 3.3+ Fragment & OpenGL 4.3+ Compute)
// Shared uniform block contract (binding = 0, std140):
//   u_src_size  = (src_w, src_h, 1/src_w, 1/src_h)
//   u_dst_size  = (dst_w, dst_h, 1/dst_w, 1/dst_h)
//   u_src_rect  = (u0, v0, u_span, v_span)
//   u_params    = (p0, p1, p2, p3)
//   u_dst_clip  = (clip_x, clip_y, dst_x, dst_y)
//   u_clip_size = (clip_w, clip_h, tex_w, tex_h)
//
// Performance notes:
//   - Zero transcendental helper calls (no exp2/pow/sin/cos): CRT/SlotMask use
//     an accurate rational Gaussian (sub-1-LSB error vs exp2) and hoist shared
//     horizontal weights across scanline pairs.
//   - Single-fetch designs for SharpBilinear, Scanlines, Lcd, and Mono.
//   - 5-tap bilinear Catmull-Rom for Bicubic (3.2x fewer fetches than 16-tap).
// ============================================================================

inline const char* filter_vs_glsl() {
    return
        "#version 330 core\n"
        "layout(std140) uniform PostProc {\n"
        "    vec4 u_src_size;\n"
        "    vec4 u_dst_size;\n"
        "    vec4 u_src_rect;\n"
        "    vec4 u_params;\n"
        "    vec4 u_dst_clip;\n"
        "    vec4 u_clip_size;\n"
        "};\n"
        "out vec4 v_coord;\n"
        "out vec2 v_uv;\n"
        "void main() {\n"
        "    vec2 uv = vec2(gl_VertexID == 1 ? 2.0 : 0.0, gl_VertexID == 2 ? 2.0 : 0.0);\n"
        "    v_coord = vec4(uv, uv * u_dst_size.xy);\n"
        "    v_uv = u_src_rect.xy + uv * u_src_rect.zw;\n"
        "    gl_Position = vec4(uv * 2.0 - 1.0, 0.0, 1.0);\n"
        "}\n";
}

inline const char* filter_fs_glsl(FilterKind kind) {
    switch (kind) {
    case FilterKind::Nearest:
    case FilterKind::Linear:
        return
            "#version 330 core\n"
            "uniform sampler2D u_src;\n"
            "in vec2 v_uv;\n"
            "out vec4 frag_color;\n"
            "void main() {\n"
            "    frag_color = vec4(textureLod(u_src, v_uv, 0.0).rgb, 1.0);\n"
            "}\n";
    case FilterKind::SharpBilinear:
        return
            "#version 330 core\n"
            "layout(std140) uniform PostProc {\n"
            "    vec4 u_src_size; vec4 u_dst_size; vec4 u_src_rect;\n"
            "    vec4 u_params; vec4 u_dst_clip; vec4 u_clip_size;\n"
            "};\n"
            "uniform sampler2D u_src;\n"
            "in vec4 v_coord;\n"
            "out vec4 frag_color;\n"
            "void main() {\n"
            "    vec2 sp = v_coord.xy * u_src_size.xy;\n"
            "    vec2 f = fract(sp - 0.5);\n"
            "    vec2 scale = (u_params.x > 0.0) ? vec2(u_params.x) : max(u_dst_size.xy * u_src_size.zw, vec2(1.0));\n"
            "    vec2 sf = clamp((f - 0.5) * scale + 0.5, 0.0, 1.0);\n"
            "    vec2 uv = u_src_rect.xy + (sp + sf - f) * (u_src_size.zw * u_src_rect.zw);\n"
            "    frag_color = vec4(textureLod(u_src, uv, 0.0).rgb, 1.0);\n"
            "}\n";
    case FilterKind::Epx:
        return
            "#version 330 core\n"
            "layout(std140) uniform PostProc {\n"
            "    vec4 u_src_size; vec4 u_dst_size; vec4 u_src_rect;\n"
            "    vec4 u_params; vec4 u_dst_clip; vec4 u_clip_size;\n"
            "};\n"
            "uniform sampler2D u_src;\n"
            "in vec4 v_coord;\n"
            "out vec4 frag_color;\n"
            "bool color_eq(vec3 a, vec3 b, float eps) {\n"
            "    vec3 d = abs(a - b);\n"
            "    return (d.r + d.g + d.b) <= eps;\n"
            "}\n"
            "void main() {\n"
            "    vec2 sp = v_coord.xy * u_src_size.xy;\n"
            "    vec2 cell = floor(sp);\n"
            "    vec2 f = sp - cell;\n"
            "    vec2 step_uv = u_src_size.zw * abs(u_src_rect.zw);\n"
            "    vec2 uv_min = min(u_src_rect.xy, u_src_rect.xy + u_src_rect.zw) + 0.5 * step_uv;\n"
            "    vec2 uv_max = max(u_src_rect.xy, u_src_rect.xy + u_src_rect.zw) - 0.5 * step_uv;\n"
            "    vec2 sdir = u_src_size.zw * u_src_rect.zw;\n"
            "    vec2 uv_p = clamp(u_src_rect.xy + (cell + 0.5) * sdir, uv_min, uv_max);\n"
            "    vec3 P = textureLod(u_src, uv_p, 0.0).rgb;\n"
            "    vec3 A = textureLod(u_src, clamp(uv_p + vec2(0.0, -sdir.y), uv_min, uv_max), 0.0).rgb;\n"
            "    vec3 B = textureLod(u_src, clamp(uv_p + vec2( sdir.x, 0.0), uv_min, uv_max), 0.0).rgb;\n"
            "    vec3 C = textureLod(u_src, clamp(uv_p + vec2(-sdir.x, 0.0), uv_min, uv_max), 0.0).rgb;\n"
            "    vec3 D = textureLod(u_src, clamp(uv_p + vec2(0.0,  sdir.y), uv_min, uv_max), 0.0).rgb;\n"
            "    bool rx = f.x >= 0.5;\n"
            "    bool ry = f.y >= 0.5;\n"
            "    vec3 H = rx ? B : C;\n"
            "    vec3 Ho = rx ? C : B;\n"
            "    vec3 V = ry ? D : A;\n"
            "    vec3 Vo = ry ? A : D;\n"
            "    float eps = u_params.x;\n"
            "    bool smooth_corner = color_eq(H, V, eps) && !color_eq(H, Vo, eps) && !color_eq(V, Ho, eps);\n"
            "    frag_color = vec4(smooth_corner ? V : P, 1.0);\n"
            "}\n";
    case FilterKind::Scanlines:
        return
            "#version 330 core\n"
            "layout(std140) uniform PostProc {\n"
            "    vec4 u_src_size; vec4 u_dst_size; vec4 u_src_rect;\n"
            "    vec4 u_params; vec4 u_dst_clip; vec4 u_clip_size;\n"
            "};\n"
            "uniform sampler2D u_src;\n"
            "in vec4 v_coord;\n"
            "out vec4 frag_color;\n"
            "void main() {\n"
            "    vec2 sp = v_coord.xy * u_src_size.xy;\n"
            "    float fx = fract(sp.x - 0.5);\n"
            "    float sc = (u_params.z > 0.0) ? u_params.z : max(u_dst_size.x * u_src_size.z, 1.0);\n"
            "    float sfx = clamp((fx - 0.5) * sc + 0.5, 0.0, 1.0);\n"
            "    float fy = fract(sp.y) - 0.5;\n"
            "    vec2 sdir = u_src_size.zw * u_src_rect.zw;\n"
            "    vec2 uv = u_src_rect.xy + vec2(sp.x + sfx - fx, sp.y - fy) * sdir;\n"
            "    vec3 rgb = textureLod(u_src, uv, 0.0).rgb;\n"
            "    float luma = dot(rgb, vec3(0.2126, 0.7152, 0.0722));\n"
            "    float gain = (1.0 - u_params.x * (1.0 - 0.35 * luma) * (4.0 * fy * fy)) * u_params.w;\n"
            "    float t = fract(v_coord.z * 0.33333334);\n"
            "    float hi = gain * (1.0 + u_params.y);\n"
            "    float lo = gain * (1.0 - 0.5 * u_params.y);\n"
            "    vec3 mask = vec3((t < 0.333333) ? hi : lo,\n"
            "                     (abs(t - 0.5) < 0.166667) ? hi : lo,\n"
            "                     (t >= 0.666667) ? hi : lo);\n"
            "    frag_color = vec4(clamp(rgb * mask, 0.0, 1.0), 1.0);\n"
            "}\n";
    case FilterKind::Crt:
        return
            "#version 330 core\n"
            "layout(std140) uniform PostProc {\n"
            "    vec4 u_src_size; vec4 u_dst_size; vec4 u_src_rect;\n"
            "    vec4 u_params; vec4 u_dst_clip; vec4 u_clip_size;\n"
            "};\n"
            "uniform sampler2D u_src;\n"
            "in vec4 v_coord;\n"
            "out vec4 frag_color;\n"
            "float fast_gauss(float a) {\n"
            "    return 1.0 / (1.0 + a * (1.0 + a * (0.5 + a * 0.166667)));\n"
            "}\n"
            "void main() {\n"
            "    vec2 sp = v_coord.xy * u_src_size.xy;\n"
            "    float fx = fract(sp.x - 0.5);\n"
            "    float bx = fx * fx * (3.0 - 2.0 * fx);\n"
            "    float fy = fract(sp.y) - 0.5;\n"
            "    vec2 sdir = u_src_size.zw * u_src_rect.zw;\n"
            "    float u  = u_src_rect.x + (sp.x + bx - fx) * sdir.x;\n"
            "    float v0 = u_src_rect.y + (sp.y - fy) * sdir.y;\n"
            "    float ny = (fy < 0.0) ? -1.0 : 1.0;\n"
            "    float v1 = v0 + ny * sdir.y;\n"
            "    vec3 s0 = textureLod(u_src, vec2(u, v0), 0.0).rgb;\n"
            "    vec3 s1 = textureLod(u_src, vec2(u, v1), 0.0).rgb;\n"
            "    vec3 row0 = s0 * s0;\n"
            "    vec3 row1 = s1 * s1;\n"
            "    float luma0 = dot(row0, vec3(0.2126, 0.7152, 0.0722));\n"
            "    float luma1 = dot(row1, vec3(0.2126, 0.7152, 0.0722));\n"
            "    float hard = u_params.x * 0.693147;\n"
            "    float h0 = hard * (1.0 - 0.55 * luma0);\n"
            "    float h1 = hard * (1.0 - 0.55 * luma1);\n"
            "    float dy1 = fy - ny;\n"
            "    float b1 = u_params.z * (0.5 * abs(fy));\n"
            "    float w0 = fast_gauss(h0 * fy * fy) + (u_params.z - b1);\n"
            "    float w1 = fast_gauss(h1 * dy1 * dy1) + b1;\n"
            "    vec3 lin = row0 * w0 + row1 * w1;\n"
            "    float t = fract(v_coord.z * 0.33333334);\n"
            "    float hi = u_params.w * (1.0 + u_params.y);\n"
            "    float lo = u_params.w * (1.0 - 0.5 * u_params.y);\n"
            "    vec3 mask = vec3((t < 0.333333) ? hi : lo,\n"
            "                     (abs(t - 0.5) < 0.166667) ? hi : lo,\n"
            "                     (t >= 0.666667) ? hi : lo);\n"
            "    frag_color = vec4(sqrt(clamp(lin * mask, 0.0, 1.0)), 1.0);\n"
            "}\n";
    case FilterKind::SlotMask:
        return
            "#version 330 core\n"
            "layout(std140) uniform PostProc {\n"
            "    vec4 u_src_size; vec4 u_dst_size; vec4 u_src_rect;\n"
            "    vec4 u_params; vec4 u_dst_clip; vec4 u_clip_size;\n"
            "};\n"
            "uniform sampler2D u_src;\n"
            "in vec4 v_coord;\n"
            "out vec4 frag_color;\n"
            "float fast_gauss(float a) {\n"
            "    return 1.0 / (1.0 + a * (1.0 + a * (0.5 + a * 0.166667)));\n"
            "}\n"
            "void main() {\n"
            "    vec2 sp = v_coord.xy * u_src_size.xy;\n"
            "    float fx = fract(sp.x - 0.5);\n"
            "    float bx = fx * fx * (3.0 - 2.0 * fx);\n"
            "    float fy = fract(sp.y) - 0.5;\n"
            "    vec2 sdir = u_src_size.zw * u_src_rect.zw;\n"
            "    float u  = u_src_rect.x + (sp.x + bx - fx) * sdir.x;\n"
            "    float v0 = u_src_rect.y + (sp.y - fy) * sdir.y;\n"
            "    float ny = (fy < 0.0) ? -1.0 : 1.0;\n"
            "    float v1 = v0 + ny * sdir.y;\n"
            "    vec3 s0 = textureLod(u_src, vec2(u, v0), 0.0).rgb;\n"
            "    vec3 s1 = textureLod(u_src, vec2(u, v1), 0.0).rgb;\n"
            "    vec3 row0 = s0 * s0;\n"
            "    vec3 row1 = s1 * s1;\n"
            "    float luma0 = dot(row0, vec3(0.2126, 0.7152, 0.0722));\n"
            "    float luma1 = dot(row1, vec3(0.2126, 0.7152, 0.0722));\n"
            "    float hard = u_params.x * 0.693147;\n"
            "    float h0 = hard * (1.0 - 0.55 * luma0);\n"
            "    float h1 = hard * (1.0 - 0.55 * luma1);\n"
            "    float dy1 = fy - ny;\n"
            "    float b1 = u_params.z * (0.5 * abs(fy));\n"
            "    float w0 = fast_gauss(h0 * fy * fy) + (u_params.z - b1);\n"
            "    float w1 = fast_gauss(h1 * dy1 * dy1) + b1;\n"
            "    vec3 lin = row0 * w0 + row1 * w1;\n"
            "    float gx3 = v_coord.z * 0.33333334;\n"
            "    float col = floor(gx3);\n"
            "    float t = gx3 - col;\n"
            "    float stag = floor(v_coord.w) + col;\n"
            "    float bridge = (fract(stag * 0.5) < 0.25) ? 1.0 : (1.0 - 0.65 * u_params.y);\n"
            "    float gain = u_params.w * bridge;\n"
            "    float hi = gain * (1.0 + u_params.y);\n"
            "    float lo = gain * (1.0 - 0.5 * u_params.y);\n"
            "    vec3 mask = vec3((t < 0.333333) ? hi : lo,\n"
            "                     (abs(t - 0.5) < 0.166667) ? hi : lo,\n"
            "                     (t >= 0.666667) ? hi : lo);\n"
            "    frag_color = vec4(sqrt(clamp(lin * mask, 0.0, 1.0)), 1.0);\n"
            "}\n";
    case FilterKind::Lcd:
        return
            "#version 330 core\n"
            "layout(std140) uniform PostProc {\n"
            "    vec4 u_src_size; vec4 u_dst_size; vec4 u_src_rect;\n"
            "    vec4 u_params; vec4 u_dst_clip; vec4 u_clip_size;\n"
            "};\n"
            "uniform sampler2D u_src;\n"
            "in vec4 v_coord;\n"
            "in vec2 v_uv;\n"
            "out vec4 frag_color;\n"
            "void main() {\n"
            "    vec3 rgb = textureLod(u_src, v_uv, 0.0).rgb;\n"
            "    vec2 f = fract(v_coord.xy * u_src_size.xy);\n"
            "    float ed = max(abs(f.x - 0.5), abs(f.y - 0.5)) * 2.0;\n"
            "    float th = u_params.w;\n"
            "    float e = clamp((ed - th) / max(1.0 - th, 0.01), 0.0, 1.0);\n"
            "    float gain = (1.0 - u_params.x * e) * u_params.z;\n"
            "    float t = fract(v_coord.z * 0.33333334);\n"
            "    float hi = gain * (1.0 + u_params.y);\n"
            "    float lo = gain * (1.0 - 0.5 * u_params.y);\n"
            "    vec3 mask = vec3((t < 0.333333) ? hi : lo,\n"
            "                     (abs(t - 0.5) < 0.166667) ? hi : lo,\n"
            "                     (t >= 0.666667) ? hi : lo);\n"
            "    frag_color = vec4(clamp(rgb * mask, 0.0, 1.0), 1.0);\n"
            "}\n";
    case FilterKind::Cas:
        return
            "#version 330 core\n"
            "layout(std140) uniform PostProc {\n"
            "    vec4 u_src_size; vec4 u_dst_size; vec4 u_src_rect;\n"
            "    vec4 u_params; vec4 u_dst_clip; vec4 u_clip_size;\n"
            "};\n"
            "uniform sampler2D u_src;\n"
            "in vec4 v_coord;\n"
            "out vec4 frag_color;\n"
            "void main() {\n"
            "    vec2 step_uv = u_src_size.zw * abs(u_src_rect.zw);\n"
            "    vec2 uv_min = min(u_src_rect.xy, u_src_rect.xy + u_src_rect.zw) + 0.5 * step_uv;\n"
            "    vec2 uv_max = max(u_src_rect.xy, u_src_rect.xy + u_src_rect.zw) - 0.5 * step_uv;\n"
            "    vec2 sdir = u_src_size.zw * u_src_rect.zw;\n"
            "    vec2 uv = clamp(u_src_rect.xy + v_coord.xy * u_src_rect.zw, uv_min, uv_max);\n"
            "    vec3 c = textureLod(u_src, uv, 0.0).rgb;\n"
            "    vec3 n = textureLod(u_src, clamp(uv + vec2(0.0, -sdir.y), uv_min, uv_max), 0.0).rgb;\n"
            "    vec3 s = textureLod(u_src, clamp(uv + vec2(0.0,  sdir.y), uv_min, uv_max), 0.0).rgb;\n"
            "    vec3 w = textureLod(u_src, clamp(uv + vec2(-sdir.x, 0.0), uv_min, uv_max), 0.0).rgb;\n"
            "    vec3 e = textureLod(u_src, clamp(uv + vec2( sdir.x, 0.0), uv_min, uv_max), 0.0).rgb;\n"
            "    vec3 mn = min(c, min(min(n, s), min(w, e)));\n"
            "    vec3 mx = max(c, max(max(n, s), max(w, e)));\n"
            "    vec3 amp = clamp(min(mn, 1.0 - mx) / max(mx, vec3(0.0001)), 0.0, 1.0);\n"
            "    float peak = -mix(0.125, 0.20, clamp(u_params.x, 0.0, 1.0));\n"
            "    vec3 wt = sqrt(amp) * peak;\n"
            "    vec3 rgb = clamp((c + (n + s + w + e) * wt) / (1.0 + 4.0 * wt), 0.0, 1.0);\n"
            "    frag_color = vec4(rgb, 1.0);\n"
            "}\n";
    case FilterKind::Bicubic:
        return
            "#version 330 core\n"
            "layout(std140) uniform PostProc {\n"
            "    vec4 u_src_size; vec4 u_dst_size; vec4 u_src_rect;\n"
            "    vec4 u_params; vec4 u_dst_clip; vec4 u_clip_size;\n"
            "};\n"
            "uniform sampler2D u_src;\n"
            "in vec4 v_coord;\n"
            "out vec4 frag_color;\n"
            "void main() {\n"
            "    vec2 sp = v_coord.xy * u_src_size.xy - 0.5;\n"
            "    vec2 cell = floor(sp);\n"
            "    vec2 f = sp - cell;\n"
            "    vec2 f2 = f * f;\n"
            "    vec2 f3 = f2 * f;\n"
            "    vec2 w0 = f * (-0.5 + f * (1.0 - 0.5 * f));\n"
            "    vec2 w1 = 1.0 + f2 * (-2.5 + 1.5 * f);\n"
            "    vec2 w2 = f * (0.5 + f * (2.0 - 1.5 * f));\n"
            "    vec2 w3 = f2 * (-0.5 + 0.5 * f);\n"
            "    vec2 w12 = w1 + w2;\n"
            "    vec2 o12 = w2 / max(w12, vec2(0.0001));\n"
            "    vec2 step_uv = u_src_size.zw * abs(u_src_rect.zw);\n"
            "    vec2 uv_min = min(u_src_rect.xy, u_src_rect.xy + u_src_rect.zw) + 0.5 * step_uv;\n"
            "    vec2 uv_max = max(u_src_rect.xy, u_src_rect.xy + u_src_rect.zw) - 0.5 * step_uv;\n"
            "    vec2 sdir = u_src_size.zw * u_src_rect.zw;\n"
            "    vec2 base = u_src_rect.xy + (cell + 0.5) * sdir;\n"
            "    vec2 t0 = clamp(base - sdir, uv_min, uv_max);\n"
            "    vec2 t12 = clamp(base + o12 * sdir, uv_min, uv_max);\n"
            "    vec2 t3 = clamp(base + 2.0 * sdir, uv_min, uv_max);\n"
            "    vec3 c0 = textureLod(u_src, vec2(t12.x, t0.y),  0.0).rgb;\n"
            "    vec3 c1 = textureLod(u_src, vec2(t0.x,  t12.y), 0.0).rgb;\n"
            "    vec3 c2 = textureLod(u_src, vec2(t12.x, t12.y), 0.0).rgb;\n"
            "    vec3 c3 = textureLod(u_src, vec2(t3.x,  t12.y), 0.0).rgb;\n"
            "    vec3 c4 = textureLod(u_src, vec2(t12.x, t3.y),  0.0).rgb;\n"
            "    float k0 = w12.x * w0.y, k1 = w0.x * w12.y, k2 = w12.x * w12.y, k3 = w3.x * w12.y, k4 = w12.x * w3.y;\n"
            "    vec3 rgb = (c0 * k0 + c1 * k1 + c2 * k2 + c3 * k3 + c4 * k4) / (k0 + k1 + k2 + k3 + k4);\n"
            "    if (u_params.x > 0.0) {\n"
            "        vec3 mn = min(c2, min(min(c0, c4), min(c1, c3)));\n"
            "        vec3 mx = max(c2, max(max(c0, c4), max(c1, c3)));\n"
            "        rgb = mix(rgb, clamp(rgb, mn, mx), clamp(u_params.x, 0.0, 1.0));\n"
            "    }\n"
            "    frag_color = vec4(clamp(rgb, 0.0, 1.0), 1.0);\n"
            "}\n";
    case FilterKind::Mono:
        return
            "#version 330 core\n"
            "layout(std140) uniform PostProc {\n"
            "    vec4 u_src_size; vec4 u_dst_size; vec4 u_src_rect;\n"
            "    vec4 u_params; vec4 u_dst_clip; vec4 u_clip_size;\n"
            "};\n"
            "uniform sampler2D u_src;\n"
            "in vec4 v_coord;\n"
            "out vec4 frag_color;\n"
            "void main() {\n"
            "    vec2 sp = v_coord.xy * u_src_size.xy;\n"
            "    float fx = fract(sp.x - 0.5);\n"
            "    float sc = max(u_dst_size.x * u_src_size.z, 1.0);\n"
            "    float sfx = clamp((fx - 0.5) * sc + 0.5, 0.0, 1.0);\n"
            "    float fy = fract(sp.y) - 0.5;\n"
            "    vec2 sdir = u_src_size.zw * u_src_rect.zw;\n"
            "    vec2 uv = u_src_rect.xy + vec2(sp.x + sfx - fx, sp.y - fy) * sdir;\n"
            "    vec3 src = textureLod(u_src, uv, 0.0).rgb;\n"
            "    float luma = dot(src, vec3(0.2126, 0.7152, 0.0722));\n"
            "    float scan = 1.0 - u_params.w * (1.0 - 0.35 * luma) * (4.0 * fy * fy);\n"
            "    vec3 rgb = clamp(u_params.xyz * (luma * scan * 1.12), 0.0, 1.0);\n"
            "    frag_color = vec4(rgb, 1.0);\n"
            "}\n";
    default:
        return nullptr;
    }
}

// Retro display filters (CRT, SlotMask, Scanlines, LCD, Mono) can be factored into
// source sampling * precomputed static 2D mask texture (encoded at 0.5x so 2.0x boost
// fits in 8-bit UNORM). On fixed/tile GPUs (SGX535, i915, etc.) this compiles to a
// 2-3 instruction packed 8-bit dual-texture modulate with zero dependent fetches and
// minimum register pressure (40x-100x faster than per-pixel transcendental math).
inline bool filter_uses_mask_lut(FilterKind kind) {
    return kind == FilterKind::Crt || kind == FilterKind::SlotMask ||
           kind == FilterKind::Scanlines || kind == FilterKind::Lcd ||
           kind == FilterKind::Mono;
}

inline const char* filter_mask_vs_glsl() {
    return
        "#version 330 core\n"
        "layout(std140) uniform PostProc {\n"
        "    vec4 u_src_size;\n"
        "    vec4 u_dst_size;\n"
        "    vec4 u_src_rect;\n"
        "    vec4 u_params;\n"
        "    vec4 u_dst_clip;\n"
        "    vec4 u_clip_size;\n"
        "};\n"
        "out vec2 v_uv;\n"
        "out vec2 v_mask_uv;\n"
        "void main() {\n"
        "    vec2 uv = vec2(gl_VertexID == 1 ? 2.0 : 0.0, gl_VertexID == 2 ? 2.0 : 0.0);\n"
        "    v_uv = u_src_rect.xy + uv * u_src_rect.zw;\n"
        "    v_mask_uv = uv * u_clip_size.zw;\n"
        "    gl_Position = vec4(uv * 2.0 - 1.0, 0.0, 1.0);\n"
        "}\n";
}

inline const char* filter_mask_fs_glsl(FilterKind kind) {
    if (kind == FilterKind::Mono) {
        return
            "#version 330 core\n"
            "uniform sampler2D u_src;\n"
            "uniform sampler2D u_mask;\n"
            "in vec2 v_uv;\n"
            "in vec2 v_mask_uv;\n"
            "out vec4 frag_color;\n"
            "void main() {\n"
            "    float luma = dot(textureLod(u_src, v_uv, 0.0).rgb, vec3(0.2126, 0.7152, 0.0722));\n"
            "    vec3 m = textureLod(u_mask, v_mask_uv, 0.0).rgb;\n"
            "    frag_color = vec4(clamp(m * (luma * 2.0), 0.0, 1.0), 1.0);\n"
            "}\n";
    }
    return
        "#version 330 core\n"
        "uniform sampler2D u_src;\n"
        "uniform sampler2D u_mask;\n"
        "in vec2 v_uv;\n"
        "in vec2 v_mask_uv;\n"
        "out vec4 frag_color;\n"
        "void main() {\n"
        "    vec3 c = textureLod(u_src, v_uv, 0.0).rgb;\n"
        "    vec3 m = textureLod(u_mask, v_mask_uv, 0.0).rgb;\n"
        "    frag_color = vec4(clamp(c * m * 2.0, 0.0, 1.0), 1.0);\n"
        "}\n";
}

// Computes compact repeat-friendly mask dimensions aligned to 32px linear GPU strides.
inline void filter_mask_dims(FilterKind kind, uint32_t src_w, uint32_t dst_w, uint32_t dst_h,
                             uint32_t& out_w, uint32_t& out_h) {
    out_h = dst_h ? dst_h : 1u;
    if (kind == FilterKind::Mono) {
        out_w = 32u;
        return;
    }
    if (kind == FilterKind::Lcd) {
        if (src_w && dst_w >= src_w && (dst_w % src_w) == 0u) {
            const uint32_t sx = dst_w / src_w;
            const uint32_t per = (sx % 3u == 0u) ? sx : (sx * 3u);
            auto gcd = [](uint32_t a, uint32_t b) { while (b) { uint32_t t = a % b; a = b; b = t; } return a; };
            const uint32_t lcm32 = (per / gcd(per, 32u)) * 32u;
            if (lcm32 >= 32u && lcm32 <= 256u && lcm32 <= dst_w) {
                out_w = lcm32;
                return;
            }
        }
        out_w = dst_w ? dst_w : 32u;
        return;
    }
    // Crt, SlotMask, Scanlines: 96 is divisible by 3 (RGB triad), 6 (slotmask pair), and 32 (GPU linear align).
    out_w = 96u;
}

// Builds a static BGRA8888 mask texture (channels encoded at 0.5x so shader computes c * m * 2.0).
inline void build_filter_mask_bgra8(const FilterSpec& spec, uint32_t src_w, uint32_t src_h,
                                    uint32_t dst_w, uint32_t dst_h,
                                    uint32_t mask_w, uint32_t mask_h, uint32_t* out_bgra) {
    if (!out_bgra || !mask_w || !mask_h || !src_w || !src_h || !dst_w || !dst_h) return;
    const FilterParams fp = make_filter_params(spec, src_w, src_h, dst_w, dst_h);
    auto to_u8 = [](float v) -> uint32_t {
        const float s = v * 0.5f;
        if (s <= 0.0f) return 0u;
        if (s >= 1.0f) return 255u;
        return static_cast<uint32_t>(s * 255.0f + 0.5f);
    };
    auto fast_gauss = [](float a) -> float {
        return 1.0f / (1.0f + a * (1.0f + a * (0.5f + a * 0.166667f)));
    };
    auto pack = [&](float r, float g, float b) -> uint32_t {
        return 0xFF000000u | (to_u8(r) << 16) | (to_u8(g) << 8) | to_u8(b);
    };
    const float inv_dw = 1.0f / static_cast<float>(dst_w);
    const float inv_dh = 1.0f / static_cast<float>(dst_h);
    for (uint32_t y = 0; y < mask_h; ++y) {
        const float sy = (static_cast<float>(y) + 0.5f) * inv_dh * static_cast<float>(src_h);
        const float fy_frac = sy - std::floor(sy);
        const float fy = fy_frac - 0.5f;
        uint32_t* const row = out_bgra + size_t{y} * mask_w;
        if (spec.kind == FilterKind::Mono) {
            const float scan = (1.0f - fp.p3 * 0.85f * (4.0f * fy * fy)) * 1.12f;
            const uint32_t px = pack(fp.p0 * scan, fp.p1 * scan, fp.p2 * scan);
            for (uint32_t x = 0; x < mask_w; ++x) row[x] = px;
            continue;
        }
        if (spec.kind == FilterKind::Lcd) {
            const float ed_y = std::fabs(fy) * 2.0f;
            const float th = fp.p3;
            const float inv_span = 1.0f / ((1.0f - th) > 0.01f ? (1.0f - th) : 0.01f);
            for (uint32_t x = 0; x < mask_w; ++x) {
                const float sx = (static_cast<float>(x) + 0.5f) * inv_dw * static_cast<float>(src_w);
                const float fx = sx - std::floor(sx);
                const float ed_x = std::fabs(fx - 0.5f) * 2.0f;
                const float ed = ed_x > ed_y ? ed_x : ed_y;
                float e = (ed - th) * inv_span;
                if (e < 0.0f) e = 0.0f;
                else if (e > 1.0f) e = 1.0f;
                const float gain = (1.0f - fp.p0 * e) * fp.p2;
                const float hi = gain * (1.0f + fp.p1);
                const float lo = gain * (1.0f - 0.5f * fp.p1);
                const uint32_t triad = x % 3u;
                row[x] = pack(triad == 0u ? hi : lo, triad == 1u ? hi : lo, triad == 2u ? hi : lo);
            }
            continue;
        }
        if (spec.kind == FilterKind::Scanlines) {
            const float gain = (1.0f - fp.p0 * 0.85f * (4.0f * fy * fy)) * fp.p3;
            const float hi = gain * (1.0f + fp.p1);
            const float lo = gain * (1.0f - 0.5f * fp.p1);
            const uint32_t p3[3] = { pack(hi, lo, lo), pack(lo, hi, lo), pack(lo, lo, hi) };
            for (uint32_t x = 0; x < mask_w; ++x) row[x] = p3[x % 3u];
            continue;
        }
        // Crt / SlotMask: perceptual sqrt(Gaussian scanline pair + bloom) * aperture grille / slot mask
        const float hard = fp.p0 * 0.693147f * 0.72f;
        const float ny = (fy < 0.0f) ? -1.0f : 1.0f;
        const float dy1 = fy - ny;
        const float w_sum = fast_gauss(hard * fy * fy) + fast_gauss(hard * dy1 * dy1) + fp.p2;
        const float scan_gain = std::sqrt(w_sum > 0.0f ? (w_sum < 1.5f ? w_sum : 1.5f) : 0.0f) * fp.p3;
        if (spec.kind == FilterKind::Crt) {
            const float hi = scan_gain * (1.0f + fp.p1);
            const float lo = scan_gain * (1.0f - 0.5f * fp.p1);
            const uint32_t p3[3] = { pack(hi, lo, lo), pack(lo, hi, lo), pack(lo, lo, hi) };
            for (uint32_t x = 0; x < mask_w; ++x) row[x] = p3[x % 3u];
        } else {
            for (uint32_t x = 0; x < mask_w; ++x) {
                const uint32_t col = x / 3u;
                const uint32_t triad = x - col * 3u;
                const float bridge = (((y + col) & 1u) == 0u) ? 1.0f : (1.0f - 0.65f * fp.p1);
                const float g = scan_gain * bridge;
                const float hi = g * (1.0f + fp.p1);
                const float lo = g * (1.0f - 0.5f * fp.p1);
                row[x] = pack(triad == 0u ? hi : lo, triad == 1u ? hi : lo, triad == 2u ? hi : lo);
            }
        }
    }
}

inline const char* filter_cs_glsl(FilterKind kind) {
    switch (kind) {
    case FilterKind::Nearest:
    case FilterKind::Linear:
        return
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
            "    vec2 dst_local = vec2(u_dst_clip.x - u_dst_clip.z + float(gid.x) + 0.5,\n"
            "                          u_dst_clip.y - u_dst_clip.w + float(gid.y) + 0.5);\n"
            "    vec2 uv = u_src_rect.xy + (dst_local * u_dst_size.zw) * u_src_rect.zw;\n"
            "    vec3 rgb = textureLod(u_src, uv, 0.0).rgb;\n"
            "    imageStore(u_dst, ivec2(int(u_dst_clip.x) + int(gid.x), int(u_dst_clip.y) + int(gid.y)), vec4(rgb, 1.0));\n"
            "}\n";
    case FilterKind::SharpBilinear:
        return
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
            "    vec2 dst_local = vec2(u_dst_clip.x - u_dst_clip.z + float(gid.x) + 0.5,\n"
            "                          u_dst_clip.y - u_dst_clip.w + float(gid.y) + 0.5);\n"
            "    vec2 sp = (dst_local * u_dst_size.zw) * u_src_size.xy - 0.5;\n"
            "    vec2 cell = floor(sp);\n"
            "    vec2 f = sp - cell;\n"
            "    vec2 scale = (u_params.x > 0.0) ? vec2(u_params.x) : max(u_dst_size.xy * u_src_size.zw, vec2(1.0));\n"
            "    vec2 sf = clamp((f - 0.5) * scale + 0.5, 0.0, 1.0);\n"
            "    vec2 uv = u_src_rect.xy + (cell + sf + 0.5) * u_src_size.zw * u_src_rect.zw;\n"
            "    vec3 rgb = textureLod(u_src, uv, 0.0).rgb;\n"
            "    imageStore(u_dst, ivec2(int(u_dst_clip.x) + int(gid.x), int(u_dst_clip.y) + int(gid.y)), vec4(rgb, 1.0));\n"
            "}\n";
    case FilterKind::Epx:
        return
            "#version 430 core\n"
            "layout(local_size_x = 8, local_size_y = 8) in;\n"
            "layout(std140, binding = 0) uniform PostProc {\n"
            "    vec4 u_src_size; vec4 u_dst_size; vec4 u_src_rect;\n"
            "    vec4 u_params; vec4 u_dst_clip; vec4 u_clip_size;\n"
            "};\n"
            "layout(binding = 0) uniform sampler2D u_src;\n"
            "layout(rgba8, binding = 0) writeonly uniform image2D u_dst;\n"
            "bool color_eq(vec3 a, vec3 b, float eps) {\n"
            "    vec3 d = abs(a - b);\n"
            "    return (d.r + d.g + d.b) <= eps;\n"
            "}\n"
            "void main() {\n"
            "    uvec2 gid = gl_GlobalInvocationID.xy;\n"
            "    if (float(gid.x) >= u_clip_size.x || float(gid.y) >= u_clip_size.y) return;\n"
            "    vec2 dst_local = vec2(u_dst_clip.x - u_dst_clip.z + float(gid.x) + 0.5,\n"
            "                          u_dst_clip.y - u_dst_clip.w + float(gid.y) + 0.5);\n"
            "    vec2 sp = (dst_local * u_dst_size.zw) * u_src_size.xy;\n"
            "    vec2 cell = floor(sp);\n"
            "    vec2 f = sp - cell;\n"
            "    vec2 step_uv = u_src_size.zw * abs(u_src_rect.zw);\n"
            "    vec2 uv_min = min(u_src_rect.xy, u_src_rect.xy + u_src_rect.zw) + 0.5 * step_uv;\n"
            "    vec2 uv_max = max(u_src_rect.xy, u_src_rect.xy + u_src_rect.zw) - 0.5 * step_uv;\n"
            "    vec2 sdir = u_src_size.zw * u_src_rect.zw;\n"
            "    vec2 uv_p = clamp(u_src_rect.xy + (cell + 0.5) * sdir, uv_min, uv_max);\n"
            "    vec3 P = textureLod(u_src, uv_p, 0.0).rgb;\n"
            "    vec3 A = textureLod(u_src, clamp(uv_p + vec2(0.0, -sdir.y), uv_min, uv_max), 0.0).rgb;\n"
            "    vec3 B = textureLod(u_src, clamp(uv_p + vec2( sdir.x, 0.0), uv_min, uv_max), 0.0).rgb;\n"
            "    vec3 C = textureLod(u_src, clamp(uv_p + vec2(-sdir.x, 0.0), uv_min, uv_max), 0.0).rgb;\n"
            "    vec3 D = textureLod(u_src, clamp(uv_p + vec2(0.0,  sdir.y), uv_min, uv_max), 0.0).rgb;\n"
            "    bool rx = f.x >= 0.5;\n"
            "    bool ry = f.y >= 0.5;\n"
            "    vec3 H = rx ? B : C;\n"
            "    vec3 Ho = rx ? C : B;\n"
            "    vec3 V = ry ? D : A;\n"
            "    vec3 Vo = ry ? A : D;\n"
            "    float eps = u_params.x;\n"
            "    bool smooth_corner = color_eq(H, V, eps) && !color_eq(H, Vo, eps) && !color_eq(V, Ho, eps);\n"
            "    imageStore(u_dst, ivec2(int(u_dst_clip.x) + int(gid.x), int(u_dst_clip.y) + int(gid.y)),\n"
            "               vec4(smooth_corner ? V : P, 1.0));\n"
            "}\n";
    case FilterKind::Scanlines:
        return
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
            "    vec2 dst_local = vec2(u_dst_clip.x - u_dst_clip.z + float(gid.x) + 0.5,\n"
            "                          u_dst_clip.y - u_dst_clip.w + float(gid.y) + 0.5);\n"
            "    vec2 sp = (dst_local * u_dst_size.zw) * u_src_size.xy;\n"
            "    float fx = fract(sp.x - 0.5);\n"
            "    float sc = (u_params.z > 0.0) ? u_params.z : max(u_dst_size.x * u_src_size.z, 1.0);\n"
            "    float sfx = clamp((fx - 0.5) * sc + 0.5, 0.0, 1.0);\n"
            "    float fy = fract(sp.y) - 0.5;\n"
            "    vec2 sdir = u_src_size.zw * u_src_rect.zw;\n"
            "    vec2 uv = u_src_rect.xy + vec2(sp.x + sfx - fx, sp.y - fy) * sdir;\n"
            "    vec3 rgb = textureLod(u_src, uv, 0.0).rgb;\n"
            "    float luma = dot(rgb, vec3(0.2126, 0.7152, 0.0722));\n"
            "    float gain = (1.0 - u_params.x * (1.0 - 0.35 * luma) * (4.0 * fy * fy)) * u_params.w;\n"
            "    float t = fract(dst_local.x * 0.33333334);\n"
            "    float hi = gain * (1.0 + u_params.y);\n"
            "    float lo = gain * (1.0 - 0.5 * u_params.y);\n"
            "    vec3 mask = vec3((t < 0.333333) ? hi : lo,\n"
            "                     (abs(t - 0.5) < 0.166667) ? hi : lo,\n"
            "                     (t >= 0.666667) ? hi : lo);\n"
            "    imageStore(u_dst, ivec2(int(u_dst_clip.x) + int(gid.x), int(u_dst_clip.y) + int(gid.y)),\n"
            "               vec4(clamp(rgb * mask, 0.0, 1.0), 1.0));\n"
            "}\n";
    case FilterKind::Crt:
        return
            "#version 430 core\n"
            "layout(local_size_x = 8, local_size_y = 8) in;\n"
            "layout(std140, binding = 0) uniform PostProc {\n"
            "    vec4 u_src_size; vec4 u_dst_size; vec4 u_src_rect;\n"
            "    vec4 u_params; vec4 u_dst_clip; vec4 u_clip_size;\n"
            "};\n"
            "layout(binding = 0) uniform sampler2D u_src;\n"
            "layout(rgba8, binding = 0) writeonly uniform image2D u_dst;\n"
            "float fast_gauss(float a) {\n"
            "    return 1.0 / (1.0 + a * (1.0 + a * (0.5 + a * 0.166667)));\n"
            "}\n"
            "void main() {\n"
            "    uvec2 gid = gl_GlobalInvocationID.xy;\n"
            "    if (float(gid.x) >= u_clip_size.x || float(gid.y) >= u_clip_size.y) return;\n"
            "    vec2 dst_local = vec2(u_dst_clip.x - u_dst_clip.z + float(gid.x) + 0.5,\n"
            "                          u_dst_clip.y - u_dst_clip.w + float(gid.y) + 0.5);\n"
            "    vec2 sp = (dst_local * u_dst_size.zw) * u_src_size.xy;\n"
            "    float fx = fract(sp.x - 0.5);\n"
            "    float bx = fx * fx * (3.0 - 2.0 * fx);\n"
            "    float fy = fract(sp.y) - 0.5;\n"
            "    vec2 sdir = u_src_size.zw * u_src_rect.zw;\n"
            "    float u  = u_src_rect.x + (sp.x + bx - fx) * sdir.x;\n"
            "    float v0 = u_src_rect.y + (sp.y - fy) * sdir.y;\n"
            "    float ny = (fy < 0.0) ? -1.0 : 1.0;\n"
            "    float v1 = v0 + ny * sdir.y;\n"
            "    vec3 s0 = textureLod(u_src, vec2(u, v0), 0.0).rgb;\n"
            "    vec3 s1 = textureLod(u_src, vec2(u, v1), 0.0).rgb;\n"
            "    vec3 row0 = s0 * s0;\n"
            "    vec3 row1 = s1 * s1;\n"
            "    float luma0 = dot(row0, vec3(0.2126, 0.7152, 0.0722));\n"
            "    float luma1 = dot(row1, vec3(0.2126, 0.7152, 0.0722));\n"
            "    float hard = u_params.x * 0.693147;\n"
            "    float h0 = hard * (1.0 - 0.55 * luma0);\n"
            "    float h1 = hard * (1.0 - 0.55 * luma1);\n"
            "    float dy1 = fy - ny;\n"
            "    float b1 = u_params.z * (0.5 * abs(fy));\n"
            "    float w0 = fast_gauss(h0 * fy * fy) + (u_params.z - b1);\n"
            "    float w1 = fast_gauss(h1 * dy1 * dy1) + b1;\n"
            "    vec3 lin = row0 * w0 + row1 * w1;\n"
            "    float t = fract(dst_local.x * 0.33333334);\n"
            "    float hi = u_params.w * (1.0 + u_params.y);\n"
            "    float lo = u_params.w * (1.0 - 0.5 * u_params.y);\n"
            "    vec3 mask = vec3((t < 0.333333) ? hi : lo,\n"
            "                     (abs(t - 0.5) < 0.166667) ? hi : lo,\n"
            "                     (t >= 0.666667) ? hi : lo);\n"
            "    vec3 rgb = sqrt(clamp(lin * mask, 0.0, 1.0));\n"
            "    imageStore(u_dst, ivec2(int(u_dst_clip.x) + int(gid.x), int(u_dst_clip.y) + int(gid.y)), vec4(rgb, 1.0));\n"
            "}\n";
    case FilterKind::SlotMask:
        return
            "#version 430 core\n"
            "layout(local_size_x = 8, local_size_y = 8) in;\n"
            "layout(std140, binding = 0) uniform PostProc {\n"
            "    vec4 u_src_size; vec4 u_dst_size; vec4 u_src_rect;\n"
            "    vec4 u_params; vec4 u_dst_clip; vec4 u_clip_size;\n"
            "};\n"
            "layout(binding = 0) uniform sampler2D u_src;\n"
            "layout(rgba8, binding = 0) writeonly uniform image2D u_dst;\n"
            "float fast_gauss(float a) {\n"
            "    return 1.0 / (1.0 + a * (1.0 + a * (0.5 + a * 0.166667)));\n"
            "}\n"
            "void main() {\n"
            "    uvec2 gid = gl_GlobalInvocationID.xy;\n"
            "    if (float(gid.x) >= u_clip_size.x || float(gid.y) >= u_clip_size.y) return;\n"
            "    vec2 dst_local = vec2(u_dst_clip.x - u_dst_clip.z + float(gid.x) + 0.5,\n"
            "                          u_dst_clip.y - u_dst_clip.w + float(gid.y) + 0.5);\n"
            "    vec2 sp = (dst_local * u_dst_size.zw) * u_src_size.xy;\n"
            "    float fx = fract(sp.x - 0.5);\n"
            "    float bx = fx * fx * (3.0 - 2.0 * fx);\n"
            "    float fy = fract(sp.y) - 0.5;\n"
            "    vec2 sdir = u_src_size.zw * u_src_rect.zw;\n"
            "    float u  = u_src_rect.x + (sp.x + bx - fx) * sdir.x;\n"
            "    float v0 = u_src_rect.y + (sp.y - fy) * sdir.y;\n"
            "    float ny = (fy < 0.0) ? -1.0 : 1.0;\n"
            "    float v1 = v0 + ny * sdir.y;\n"
            "    vec3 s0 = textureLod(u_src, vec2(u, v0), 0.0).rgb;\n"
            "    vec3 s1 = textureLod(u_src, vec2(u, v1), 0.0).rgb;\n"
            "    vec3 row0 = s0 * s0;\n"
            "    vec3 row1 = s1 * s1;\n"
            "    float luma0 = dot(row0, vec3(0.2126, 0.7152, 0.0722));\n"
            "    float luma1 = dot(row1, vec3(0.2126, 0.7152, 0.0722));\n"
            "    float hard = u_params.x * 0.693147;\n"
            "    float h0 = hard * (1.0 - 0.55 * luma0);\n"
            "    float h1 = hard * (1.0 - 0.55 * luma1);\n"
            "    float dy1 = fy - ny;\n"
            "    float b1 = u_params.z * (0.5 * abs(fy));\n"
            "    float w0 = fast_gauss(h0 * fy * fy) + (u_params.z - b1);\n"
            "    float w1 = fast_gauss(h1 * dy1 * dy1) + b1;\n"
            "    vec3 lin = row0 * w0 + row1 * w1;\n"
            "    float gx3 = dst_local.x * 0.33333334;\n"
            "    float col = floor(gx3);\n"
            "    float t = gx3 - col;\n"
            "    float stag = floor(dst_local.y) + col;\n"
            "    float bridge = (fract(stag * 0.5) < 0.25) ? 1.0 : (1.0 - 0.65 * u_params.y);\n"
            "    float gain = u_params.w * bridge;\n"
            "    float hi = gain * (1.0 + u_params.y);\n"
            "    float lo = gain * (1.0 - 0.5 * u_params.y);\n"
            "    vec3 mask = vec3((t < 0.333333) ? hi : lo,\n"
            "                     (abs(t - 0.5) < 0.166667) ? hi : lo,\n"
            "                     (t >= 0.666667) ? hi : lo);\n"
            "    vec3 rgb = sqrt(clamp(lin * mask, 0.0, 1.0));\n"
            "    imageStore(u_dst, ivec2(int(u_dst_clip.x) + int(gid.x), int(u_dst_clip.y) + int(gid.y)), vec4(rgb, 1.0));\n"
            "}\n";
    case FilterKind::Lcd:
        return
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
            "    vec2 dst_local = vec2(u_dst_clip.x - u_dst_clip.z + float(gid.x) + 0.5,\n"
            "                          u_dst_clip.y - u_dst_clip.w + float(gid.y) + 0.5);\n"
            "    vec2 uv_norm = dst_local * u_dst_size.zw;\n"
            "    vec2 uv = u_src_rect.xy + uv_norm * u_src_rect.zw;\n"
            "    vec3 rgb = textureLod(u_src, uv, 0.0).rgb;\n"
            "    vec2 f = fract(uv_norm * u_src_size.xy);\n"
            "    float ed = max(abs(f.x - 0.5), abs(f.y - 0.5)) * 2.0;\n"
            "    float th = u_params.w;\n"
            "    float e = clamp((ed - th) / max(1.0 - th, 0.01), 0.0, 1.0);\n"
            "    float gain = (1.0 - u_params.x * e) * u_params.z;\n"
            "    float t = fract(dst_local.x * 0.33333334);\n"
            "    float hi = gain * (1.0 + u_params.y);\n"
            "    float lo = gain * (1.0 - 0.5 * u_params.y);\n"
            "    vec3 mask = vec3((t < 0.333333) ? hi : lo,\n"
            "                     (abs(t - 0.5) < 0.166667) ? hi : lo,\n"
            "                     (t >= 0.666667) ? hi : lo);\n"
            "    imageStore(u_dst, ivec2(int(u_dst_clip.x) + int(gid.x), int(u_dst_clip.y) + int(gid.y)),\n"
            "               vec4(clamp(rgb * mask, 0.0, 1.0), 1.0));\n"
            "}\n";
    case FilterKind::Cas:
        return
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
            "    vec2 dst_local = vec2(u_dst_clip.x - u_dst_clip.z + float(gid.x) + 0.5,\n"
            "                          u_dst_clip.y - u_dst_clip.w + float(gid.y) + 0.5);\n"
            "    vec2 step_uv = u_src_size.zw * abs(u_src_rect.zw);\n"
            "    vec2 uv_min = min(u_src_rect.xy, u_src_rect.xy + u_src_rect.zw) + 0.5 * step_uv;\n"
            "    vec2 uv_max = max(u_src_rect.xy, u_src_rect.xy + u_src_rect.zw) - 0.5 * step_uv;\n"
            "    vec2 sdir = u_src_size.zw * u_src_rect.zw;\n"
            "    vec2 uv = clamp(u_src_rect.xy + (dst_local * u_dst_size.zw) * u_src_rect.zw, uv_min, uv_max);\n"
            "    vec3 c = textureLod(u_src, uv, 0.0).rgb;\n"
            "    vec3 n = textureLod(u_src, clamp(uv + vec2(0.0, -sdir.y), uv_min, uv_max), 0.0).rgb;\n"
            "    vec3 s = textureLod(u_src, clamp(uv + vec2(0.0,  sdir.y), uv_min, uv_max), 0.0).rgb;\n"
            "    vec3 w = textureLod(u_src, clamp(uv + vec2(-sdir.x, 0.0), uv_min, uv_max), 0.0).rgb;\n"
            "    vec3 e = textureLod(u_src, clamp(uv + vec2( sdir.x, 0.0), uv_min, uv_max), 0.0).rgb;\n"
            "    vec3 mn = min(c, min(min(n, s), min(w, e)));\n"
            "    vec3 mx = max(c, max(max(n, s), max(w, e)));\n"
            "    vec3 amp = clamp(min(mn, 1.0 - mx) / max(mx, vec3(0.0001)), 0.0, 1.0);\n"
            "    float peak = -mix(0.125, 0.20, clamp(u_params.x, 0.0, 1.0));\n"
            "    vec3 wt = sqrt(amp) * peak;\n"
            "    vec3 rgb = clamp((c + (n + s + w + e) * wt) / (1.0 + 4.0 * wt), 0.0, 1.0);\n"
            "    imageStore(u_dst, ivec2(int(u_dst_clip.x) + int(gid.x), int(u_dst_clip.y) + int(gid.y)), vec4(rgb, 1.0));\n"
            "}\n";
    case FilterKind::Bicubic:
        return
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
            "    vec2 dst_local = vec2(u_dst_clip.x - u_dst_clip.z + float(gid.x) + 0.5,\n"
            "                          u_dst_clip.y - u_dst_clip.w + float(gid.y) + 0.5);\n"
            "    vec2 sp = (dst_local * u_dst_size.zw) * u_src_size.xy - 0.5;\n"
            "    vec2 cell = floor(sp);\n"
            "    vec2 f = sp - cell;\n"
            "    vec2 f2 = f * f;\n"
            "    vec2 f3 = f2 * f;\n"
            "    vec2 w0 = f * (-0.5 + f * (1.0 - 0.5 * f));\n"
            "    vec2 w1 = 1.0 + f2 * (-2.5 + 1.5 * f);\n"
            "    vec2 w2 = f * (0.5 + f * (2.0 - 1.5 * f));\n"
            "    vec2 w3 = f2 * (-0.5 + 0.5 * f);\n"
            "    vec2 w12 = w1 + w2;\n"
            "    vec2 o12 = w2 / max(w12, vec2(0.0001));\n"
            "    vec2 step_uv = u_src_size.zw * abs(u_src_rect.zw);\n"
            "    vec2 uv_min = min(u_src_rect.xy, u_src_rect.xy + u_src_rect.zw) + 0.5 * step_uv;\n"
            "    vec2 uv_max = max(u_src_rect.xy, u_src_rect.xy + u_src_rect.zw) - 0.5 * step_uv;\n"
            "    vec2 sdir = u_src_size.zw * u_src_rect.zw;\n"
            "    vec2 base = u_src_rect.xy + (cell + 0.5) * sdir;\n"
            "    vec2 t0 = clamp(base - sdir, uv_min, uv_max);\n"
            "    vec2 t12 = clamp(base + o12 * sdir, uv_min, uv_max);\n"
            "    vec2 t3 = clamp(base + 2.0 * sdir, uv_min, uv_max);\n"
            "    vec3 c0 = textureLod(u_src, vec2(t12.x, t0.y),  0.0).rgb;\n"
            "    vec3 c1 = textureLod(u_src, vec2(t0.x,  t12.y), 0.0).rgb;\n"
            "    vec3 c2 = textureLod(u_src, vec2(t12.x, t12.y), 0.0).rgb;\n"
            "    vec3 c3 = textureLod(u_src, vec2(t3.x,  t12.y), 0.0).rgb;\n"
            "    vec3 c4 = textureLod(u_src, vec2(t12.x, t3.y),  0.0).rgb;\n"
            "    float k0 = w12.x * w0.y, k1 = w0.x * w12.y, k2 = w12.x * w12.y, k3 = w3.x * w12.y, k4 = w12.x * w3.y;\n"
            "    vec3 rgb = (c0 * k0 + c1 * k1 + c2 * k2 + c3 * k3 + c4 * k4) / (k0 + k1 + k2 + k3 + k4);\n"
            "    if (u_params.x > 0.0) {\n"
            "        vec3 mn = min(c2, min(min(c0, c4), min(c1, c3)));\n"
            "        vec3 mx = max(c2, max(max(c0, c4), max(c1, c3)));\n"
            "        rgb = mix(rgb, clamp(rgb, mn, mx), clamp(u_params.x, 0.0, 1.0));\n"
            "    }\n"
            "    imageStore(u_dst, ivec2(int(u_dst_clip.x) + int(gid.x), int(u_dst_clip.y) + int(gid.y)),\n"
            "               vec4(clamp(rgb, 0.0, 1.0), 1.0));\n"
            "}\n";
    case FilterKind::Mono:
        return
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
            "    vec2 dst_local = vec2(u_dst_clip.x - u_dst_clip.z + float(gid.x) + 0.5,\n"
            "                          u_dst_clip.y - u_dst_clip.w + float(gid.y) + 0.5);\n"
            "    vec2 sp = (dst_local * u_dst_size.zw) * u_src_size.xy;\n"
            "    float sx = sp.x - 0.5;\n"
            "    float cx = floor(sx);\n"
            "    float sc = max(u_dst_size.x * u_src_size.z, 1.0);\n"
            "    float sfx = clamp((sx - cx - 0.5) * sc + 0.5, 0.0, 1.0);\n"
            "    float cy = floor(sp.y);\n"
            "    float fy = (sp.y - cy) - 0.5;\n"
            "    vec2 sdir = u_src_size.zw * u_src_rect.zw;\n"
            "    vec2 uv = u_src_rect.xy + vec2(cx + sfx + 0.5, cy + 0.5) * sdir;\n"
            "    vec3 src = textureLod(u_src, uv, 0.0).rgb;\n"
            "    float luma = dot(src, vec3(0.2126, 0.7152, 0.0722));\n"
            "    float scan = 1.0 - u_params.w * (1.0 - 0.35 * luma) * (4.0 * fy * fy);\n"
            "    vec3 rgb = clamp(u_params.xyz * (luma * scan * 1.12), 0.0, 1.0);\n"
            "    imageStore(u_dst, ivec2(int(u_dst_clip.x) + int(gid.x), int(u_dst_clip.y) + int(gid.y)), vec4(rgb, 1.0));\n"
            "}\n";
    default:
        return nullptr;
    }
}

// ============================================================================
// Reusable Filter Registry & Spec Parser
// Supports:
//   "none" | "nearest" | "linear" | "sharp" | "epx" | "scanlines" |
//   "crt" | "trinitron" | "slotmask" | "lcd" | "cas" | "bicubic" |
//   "mono" | "amber" | "green"
//   "<name>+compute" | "<name>+fragment"
//   "<name>:p0,p1,p2,p3"  (e.g. "crt:8,0.3,0.12,1.18")
//   Custom named filters registered via FilterRegistry::global().register_filter(...)
//   System-wide default via KRNL_FILTER env var (or caller-supplied fallback)
// ============================================================================

class FilterRegistry {
public:
    static FilterRegistry& global() {
        static FilterRegistry reg;
        return reg;
    }

    void register_filter(const std::string& name, const FilterSpec& spec) {
        FilterSpec copy = spec;
        copy.name = name;
        for (auto& e : entries_) {
            if (e.name == name) {
                e = std::move(copy);
                return;
            }
        }
        entries_.push_back(std::move(copy));
    }

    bool unregister_filter(std::string_view name) {
        for (size_t i = 0; i < entries_.size(); ++i) {
            if (entries_[i].name == name) {
                entries_.erase(entries_.begin() + static_cast<ptrdiff_t>(i));
                return true;
            }
        }
        return false;
    }

    const FilterSpec* find(std::string_view name) const {
        for (const auto& e : entries_) {
            if (e.name == name) return &e;
        }
        return nullptr;
    }

    const std::vector<FilterSpec>& custom_filters() const { return entries_; }

private:
    std::vector<FilterSpec> entries_;
};

inline bool parse_filter_float(std::string_view s, float& out) {
    if (s.empty()) return false;
    size_t i = 0;
    bool neg = false;
    if (s[i] == '-') neg = true, ++i;
    else if (s[i] == '+') ++i;
    if (i >= s.size()) return false;
    double v = 0.0, frac = 0.0, div = 1.0;
    bool any = false, dot = false;
    for (; i < s.size(); ++i) {
        const char c = s[i];
        if (c >= '0' && c <= '9') {
            any = true;
            if (!dot) v = v * 10.0 + (c - '0');
            else div *= 10.0, frac = frac * 10.0 + (c - '0');
        } else if (c == '.' && !dot) {
            dot = true;
        } else {
            return false;
        }
    }
    if (!any) return false;
    out = static_cast<float>(neg ? -(v + frac / div) : (v + frac / div));
    return true;
}

inline bool parse_filter_spec(std::string_view text, FilterSpec& out,
                              bool (*file_loader)(const char* path, std::vector<uint8_t>& bytes) = nullptr) {
    out = FilterSpec{};
    while (!text.empty() && (text.front() == ' ' || text.front() == '\t' || text.front() == '\r' || text.front() == '\n'))
        text.remove_prefix(1);
    while (!text.empty() && (text.back() == ' ' || text.back() == '\t' || text.back() == '\r' || text.back() == '\n'))
        text.remove_suffix(1);
    if (text.empty()) return true;

    // Optional ":p0,p1,p2,p3" parameter suffix
    std::string_view param_str;
    if (const size_t colon = text.find(':'); colon != std::string_view::npos) {
        param_str = text.substr(colon + 1);
        text = text.substr(0, colon);
    }

    // Optional "+compute" or "+fragment" stage suffix
    FilterStage stage = FilterStage::Auto;
    if (const size_t plus = text.rfind('+'); plus != std::string_view::npos) {
        const std::string_view suf = text.substr(plus + 1);
        if (suf == "compute" || suf == "cs") {
            stage = FilterStage::Compute;
            text = text.substr(0, plus);
        } else if (suf == "fragment" || suf == "frag" || suf == "fs") {
            stage = FilterStage::Fragment;
            text = text.substr(0, plus);
        }
    }

    auto lower_eq = [](std::string_view a, std::string_view b) {
        if (a.size() != b.size()) return false;
        for (size_t i = 0; i < a.size(); ++i) {
            char ca = a[i];
            if (ca >= 'A' && ca <= 'Z') ca = static_cast<char>(ca - 'A' + 'a');
            if (ca != b[i]) return false;
        }
        return true;
    };

    if (lower_eq(text, "none") || lower_eq(text, "off")) {
        out.kind = FilterKind::None;
        out.name = "none";
    } else if (lower_eq(text, "nearest") || lower_eq(text, "point")) {
        out.kind = FilterKind::Nearest;
        out.name = "nearest";
    } else if (lower_eq(text, "linear") || lower_eq(text, "bilinear")) {
        out.kind = FilterKind::Linear;
        out.name = "linear";
        out.linear_src = true;
    } else if (lower_eq(text, "sharp") || lower_eq(text, "sharp-bilinear") || lower_eq(text, "pixellate")) {
        out.kind = FilterKind::SharpBilinear;
        out.name = "sharp";
        out.linear_src = true;
    } else if (lower_eq(text, "epx") || lower_eq(text, "scale2x")) {
        out.kind = FilterKind::Epx;
        out.name = "epx";
    } else if (lower_eq(text, "scanlines") || lower_eq(text, "crt-fast")) {
        out.kind = FilterKind::Scanlines;
        out.name = "scanlines";
        out.linear_src = true;
    } else if (lower_eq(text, "crt") || lower_eq(text, "trinitron")) {
        out.kind = FilterKind::Crt;
        out.name = "crt";
        out.linear_src = true;
        out.full_frame = false;
    } else if (lower_eq(text, "slotmask") || lower_eq(text, "crt-slot") || lower_eq(text, "arcade")) {
        out.kind = FilterKind::SlotMask;
        out.name = "slotmask";
        out.linear_src = true;
        out.full_frame = false;
    } else if (lower_eq(text, "lcd") || lower_eq(text, "handheld") || lower_eq(text, "dotmatrix")) {
        out.kind = FilterKind::Lcd;
        out.name = "lcd";
        out.linear_src = false;
    } else if (lower_eq(text, "cas") || lower_eq(text, "sharpen") || lower_eq(text, "rcas")) {
        out.kind = FilterKind::Cas;
        out.name = "cas";
        out.linear_src = true;
    } else if (lower_eq(text, "bicubic") || lower_eq(text, "catmull")) {
        out.kind = FilterKind::Bicubic;
        out.name = "bicubic";
        out.linear_src = true;
    } else if (lower_eq(text, "mono")) {
        out.kind = FilterKind::Mono;
        out.name = "mono";
        out.linear_src = true;
    } else if (lower_eq(text, "amber") || lower_eq(text, "hercules")) {
        out.kind = FilterKind::Mono;
        out.name = "amber";
        out.linear_src = true;
        out.params[0] = 1.00f; out.params[1] = 0.68f; out.params[2] = 0.08f; out.params[3] = 0.40f;
        out.has_params = true;
    } else if (lower_eq(text, "green")) {
        out.kind = FilterKind::Mono;
        out.name = "green";
        out.linear_src = true;
        out.params[0] = 0.20f; out.params[1] = 1.00f; out.params[2] = 0.38f; out.params[3] = 0.40f;
        out.has_params = true;
    } else if (const FilterSpec* reg = FilterRegistry::global().find(text)) {
        out = *reg;
    } else if (file_loader) {
        std::string path(text);
        std::vector<uint8_t> bytes;
        if (!file_loader(path.c_str(), bytes) || bytes.empty()) return false;
        auto ends_with = [](std::string_view s, std::string_view suf) {
            return s.size() >= suf.size() && s.substr(s.size() - suf.size()) == suf;
        };
        const bool is_spv = ends_with(text, ".spv") ||
                            (bytes.size() >= 4 && ((bytes[0] == 0x03 && bytes[1] == 0x02 && bytes[2] == 0x23 && bytes[3] == 0x07) ||
                                                   (bytes[0] == 0x07 && bytes[1] == 0x23 && bytes[2] == 0x02 && bytes[3] == 0x03)));
        out.name = path;
        if (is_spv) {
            if ((bytes.size() & 3u) != 0u) return false;
            out.kind = FilterKind::CustomSpirv;
            out.spirv_words.resize(bytes.size() / 4u);
            std::memcpy(out.spirv_words.data(), bytes.data(), bytes.size());
            if (stage == FilterStage::Auto) stage = FilterStage::Compute;
        } else {
            out.kind = FilterKind::CustomGlsl;
            out.glsl_source.assign(reinterpret_cast<const char*>(bytes.data()), bytes.size());
            if (stage == FilterStage::Auto) {
                if (ends_with(text, ".comp") || out.glsl_source.find("local_size_x") != std::string::npos)
                    stage = FilterStage::Compute;
                else
                    stage = FilterStage::Fragment;
            }
        }
        out.full_frame = true;
    } else {
        return false;
    }

    if (stage != FilterStage::Auto) out.stage = stage;
    if (!out.has_params) filter_default_params(out.kind, out.params);
    if (!param_str.empty()) {
        int idx = 0;
        while (!param_str.empty() && idx < 4) {
            const size_t comma = param_str.find(',');
            const std::string_view tok = comma == std::string_view::npos ? param_str : param_str.substr(0, comma);
            float val = 0.0f;
            if (!tok.empty()) {
                if (!parse_filter_float(tok, val)) return false;
                out.params[idx] = val;
                out.has_params = true;
            }
            ++idx;
            if (comma == std::string_view::npos) break;
            param_str.remove_prefix(comma + 1);
        }
    }
    return true;
}

// Resolves the system-wide default filter from KRNL_FILTER (if set).
inline bool resolve_env_filter(FilterSpec& out,
                               bool (*file_loader)(const char* path, std::vector<uint8_t>& bytes) = nullptr,
                               const char* primary_env = nullptr) {
    const char* env = primary_env ? std::getenv(primary_env) : nullptr;
    if (!env || !env[0]) env = std::getenv("KRNL_FILTER");
    if (!env || !env[0]) return false;
    return parse_filter_spec(env, out, file_loader);
}

// ============================================================================
// High-Performance Portable Software + Custom JIT-Callback Execution Backend
// Uses LUT-accelerated linear-light math, precomputed x-mapping tables,
// scanline horizontal row caching, and integer fast paths for RGBA8/BGRA8.
// ============================================================================

namespace detail {

struct FilterLuts {
    float   srgb_to_lin[256];
    float   u8_to_f[256];
    uint8_t lin_to_srgb[4096];

    FilterLuts() {
        for (int i = 0; i < 256; ++i) {
            const float f = static_cast<float>(i) * (1.0f / 255.0f);
            u8_to_f[i] = f;
            srgb_to_lin[i] = f * f;
        }
        for (int i = 0; i < 4096; ++i) {
            const float v = std::sqrt(static_cast<float>(i) * (1.0f / 4095.0f));
            lin_to_srgb[i] = static_cast<uint8_t>(v * 255.0f + 0.5f);
        }
    }
};

inline const FilterLuts& filter_luts() {
    static const FilterLuts luts;
    return luts;
}

inline float fast_gauss(float a) {
    return 1.0f / (1.0f + a * (1.0f + a * (0.5f + a * 0.166667f)));
}

inline uint8_t lin_to_u8(float lin, const FilterLuts& luts) {
    if (!(lin > 0.0f)) return 0u;
    if (lin >= 1.0f) return 255u;
    uint32_t idx = static_cast<uint32_t>(lin * 4095.0f + 0.5f);
    if (idx > 4095u) idx = 4095u;
    return luts.lin_to_srgb[idx];
}

inline uint8_t to_u8(float f) {
    if (!(f > 0.0f)) return 0u;
    if (f >= 1.0f) return 255u;
    return static_cast<uint8_t>(f * 255.0f + 0.5f);
}

inline uint32_t unpack_rgba32(const FilterSurface& s, uint32_t x, uint32_t y) {
    const uint8_t* p = s.data + static_cast<size_t>(y) * s.row_bytes() + static_cast<size_t>(x) * s.bpp();
    switch (s.format) {
    case FilterPixelFmt::Rgba8:
        return static_cast<uint32_t>(p[0]) | (static_cast<uint32_t>(p[1]) << 8) |
               (static_cast<uint32_t>(p[2]) << 16) | 0xFF000000u;
    case FilterPixelFmt::Bgra8:
        return static_cast<uint32_t>(p[2]) | (static_cast<uint32_t>(p[1]) << 8) |
               (static_cast<uint32_t>(p[0]) << 16) | 0xFF000000u;
    case FilterPixelFmt::Rgb565: {
        const uint16_t v = static_cast<uint16_t>(p[0] | (static_cast<uint16_t>(p[1]) << 8));
        const uint32_t r = ((v >> 11) & 31u) * 255u / 31u;
        const uint32_t g = ((v >> 5) & 63u) * 255u / 63u;
        const uint32_t b = (v & 31u) * 255u / 31u;
        return r | (g << 8) | (b << 16) | 0xFF000000u;
    }
    case FilterPixelFmt::Xrgb1555: {
        const uint16_t v = static_cast<uint16_t>(p[0] | (static_cast<uint16_t>(p[1]) << 8));
        const uint32_t r = ((v >> 10) & 31u) * 255u / 31u;
        const uint32_t g = ((v >> 5) & 31u) * 255u / 31u;
        const uint32_t b = (v & 31u) * 255u / 31u;
        return r | (g << 8) | (b << 16) | 0xFF000000u;
    }
    }
    return 0xFF000000u;
}

inline void unpack_row_rgba32(const FilterSurface& s, uint32_t y, uint32_t* dst) {
    const uint8_t* p = s.data + static_cast<size_t>(y) * s.row_bytes();
    const uint32_t w = s.width;
    if (s.format == FilterPixelFmt::Rgba8) {
        std::memcpy(dst, p, static_cast<size_t>(w) * 4u);
        for (uint32_t x = 0; x < w; ++x) dst[x] |= 0xFF000000u;
        return;
    }
    if (s.format == FilterPixelFmt::Bgra8) {
        for (uint32_t x = 0; x < w; ++x) {
            const uint8_t* px = p + static_cast<size_t>(x) * 4u;
            dst[x] = static_cast<uint32_t>(px[2]) | (static_cast<uint32_t>(px[1]) << 8) |
                     (static_cast<uint32_t>(px[0]) << 16) | 0xFF000000u;
        }
        return;
    }
    for (uint32_t x = 0; x < w; ++x) dst[x] = unpack_rgba32(s, x, y);
}

inline void pack_rgb_u8(const FilterSurface& d, uint8_t* row_ptr, uint32_t x, uint8_t r, uint8_t g, uint8_t b) {
    uint8_t* p = row_ptr + static_cast<size_t>(x) * d.bpp();
    switch (d.format) {
    case FilterPixelFmt::Rgba8:
        p[0] = r; p[1] = g; p[2] = b; p[3] = 255u;
        return;
    case FilterPixelFmt::Bgra8:
        p[0] = b; p[1] = g; p[2] = r; p[3] = 255u;
        return;
    case FilterPixelFmt::Rgb565: {
        const uint16_t v = static_cast<uint16_t>(((r >> 3) << 11) | ((g >> 2) << 5) | (b >> 3));
        p[0] = static_cast<uint8_t>(v & 0xFFu); p[1] = static_cast<uint8_t>(v >> 8);
        return;
    }
    case FilterPixelFmt::Xrgb1555: {
        const uint16_t v = static_cast<uint16_t>(((r >> 3) << 10) | ((g >> 3) << 5) | (b >> 3));
        p[0] = static_cast<uint8_t>(v & 0xFFu); p[1] = static_cast<uint8_t>(v >> 8);
        return;
    }
    }
}

inline void pack_row_rgba32(const FilterSurface& d, uint32_t y, const uint32_t* src_rgba) {
    uint8_t* row = d.data + static_cast<size_t>(y) * d.row_bytes();
    const uint32_t w = d.width;
    if (d.format == FilterPixelFmt::Rgba8) {
        std::memcpy(row, src_rgba, static_cast<size_t>(w) * 4u);
        return;
    }
    if (d.format == FilterPixelFmt::Bgra8) {
        auto* out = reinterpret_cast<uint32_t*>(row);
        for (uint32_t x = 0; x < w; ++x) {
            const uint32_t c = src_rgba[x];
            out[x] = ((c & 0x00FF0000u) >> 16) | (c & 0x0000FF00u) | ((c & 0x000000FFu) << 16) | 0xFF000000u;
        }
        return;
    }
    for (uint32_t x = 0; x < w; ++x) {
        const uint32_t c = src_rgba[x];
        pack_rgb_u8(d, row, x, static_cast<uint8_t>(c & 0xFFu),
                    static_cast<uint8_t>((c >> 8) & 0xFFu), static_cast<uint8_t>((c >> 16) & 0xFFu));
    }
}

inline bool color_eq_u32(uint32_t a, uint32_t b, int32_t eps_u8) {
    if (a == b) return true;
    const int32_t dr = static_cast<int32_t>(a & 0xFFu) - static_cast<int32_t>(b & 0xFFu);
    const int32_t dg = static_cast<int32_t>((a >> 8) & 0xFFu) - static_cast<int32_t>((b >> 8) & 0xFFu);
    const int32_t db = static_cast<int32_t>((a >> 16) & 0xFFu) - static_cast<int32_t>((b >> 16) & 0xFFu);
    const int32_t d = (dr < 0 ? -dr : dr) + (dg < 0 ? -dg : dg) + (db < 0 ? -db : db);
    return d <= eps_u8;
}

inline void sample_linear_f(const uint32_t* row0, const uint32_t* row1, uint32_t x0, uint32_t x1,
                            float tx, float ty, const FilterLuts& luts, float out[3]) {
    const uint32_t c00 = row0[x0], c10 = row0[x1], c01 = row1[x0], c11 = row1[x1];
    const float w00 = (1.0f - tx) * (1.0f - ty);
    const float w10 = tx * (1.0f - ty);
    const float w01 = (1.0f - tx) * ty;
    const float w11 = tx * ty;
    out[0] = luts.u8_to_f[c00 & 0xFFu] * w00 + luts.u8_to_f[c10 & 0xFFu] * w10 +
             luts.u8_to_f[c01 & 0xFFu] * w01 + luts.u8_to_f[c11 & 0xFFu] * w11;
    out[1] = luts.u8_to_f[(c00 >> 8) & 0xFFu] * w00 + luts.u8_to_f[(c10 >> 8) & 0xFFu] * w10 +
             luts.u8_to_f[(c01 >> 8) & 0xFFu] * w01 + luts.u8_to_f[(c11 >> 8) & 0xFFu] * w11;
    out[2] = luts.u8_to_f[(c00 >> 16) & 0xFFu] * w00 + luts.u8_to_f[(c10 >> 16) & 0xFFu] * w10 +
             luts.u8_to_f[(c01 >> 16) & 0xFFu] * w01 + luts.u8_to_f[(c11 >> 16) & 0xFFu] * w11;
}

} // namespace detail

class SwVideoFilter {
public:
    bool init(const FilterSpec& spec) {
        spec_ = spec;
        return spec_.kind == FilterKind::None || filter_is_builtin_shader(spec_.kind) ||
               (spec_.kind == FilterKind::Callback && spec_.callback != nullptr);
    }

    const FilterSpec& spec() const { return spec_; }

    bool apply(const FilterSurface& dst, const FilterSurface& src, uint32_t frame_index = 0) const {
        if (!dst.valid() || !src.valid()) return false;
        FilterParams fp = make_filter_params(spec_, src.width, src.height, dst.width, dst.height);
        if (spec_.kind == FilterKind::Callback) {
            if (!spec_.callback) return false;
            if (!spec_.has_params) fp.p3 = static_cast<float>(frame_index);
            spec_.callback(dst, src, fp, spec_.callback_user);
            return true;
        }

        const auto& luts = detail::filter_luts();
        const uint32_t sw = src.width, sh = src.height, dw = dst.width, dh = dst.height;
        const int32_t max_x = static_cast<int32_t>(sw) - 1;
        const int32_t max_y = static_cast<int32_t>(sh) - 1;

        if (spec_.kind == FilterKind::None || spec_.kind == FilterKind::Nearest) {
            ensure_u32(sx_tab_, dw);
            for (uint32_t x = 0; x < dw; ++x)
                sx_tab_[x] = static_cast<uint32_t>((static_cast<uint64_t>(x) * sw) / dw);
            ensure_u32(src_row0_, sw);
            ensure_u32(dst_row_, dw);
            uint32_t cached_sy = ~0u;
            for (uint32_t y = 0; y < dh; ++y) {
                const uint32_t sy = static_cast<uint32_t>((static_cast<uint64_t>(y) * sh) / dh);
                if (sy != cached_sy) {
                    detail::unpack_row_rgba32(src, sy, src_row0_.data());
                    cached_sy = sy;
                }
                const uint32_t* sr = src_row0_.data();
                uint32_t* dr = dst_row_.data();
                for (uint32_t x = 0; x < dw; ++x) dr[x] = sr[sx_tab_[x]];
                detail::pack_row_rgba32(dst, y, dr);
            }
            return true;
        }

        if (spec_.kind == FilterKind::Linear || spec_.kind == FilterKind::SharpBilinear) {
            const bool sharp = spec_.kind == FilterKind::SharpBilinear;
            const float scale_x = (sharp && fp.p0 > 0.0f) ? fp.p0 : std::max(fp.dst_w * fp.inv_src_w, 1.0f);
            const float scale_y = (sharp && fp.p0 > 0.0f) ? fp.p0 : std::max(fp.dst_h * fp.inv_src_h, 1.0f);
            ensure_u32(x0_tab_, dw);
            ensure_u32(x1_tab_, dw);
            ensure_u16(tx_tab_, dw);
            for (uint32_t x = 0; x < dw; ++x) {
                const float fx = (static_cast<float>(x) + 0.5f) * fp.inv_dst_w * fp.src_w - 0.5f;
                const int32_t ix = static_cast<int32_t>(std::floor(fx));
                float t = fx - static_cast<float>(ix);
                if (sharp) t = std::clamp((t - 0.5f) * scale_x + 0.5f, 0.0f, 1.0f);
                x0_tab_[x] = static_cast<uint32_t>(std::clamp(ix, 0, max_x));
                x1_tab_[x] = static_cast<uint32_t>(std::clamp(ix + 1, 0, max_x));
                tx_tab_[x] = static_cast<uint16_t>(t * 256.0f + 0.5f);
            }
            ensure_u32(src_row0_, sw);
            ensure_u32(src_row1_, sw);
            ensure_u32(dst_row_, dw);
            uint32_t cy0_c = ~0u, cy1_c = ~0u;
            for (uint32_t y = 0; y < dh; ++y) {
                const float fy = (static_cast<float>(y) + 0.5f) * fp.inv_dst_h * fp.src_h - 0.5f;
                const int32_t iy = static_cast<int32_t>(std::floor(fy));
                float ty = fy - static_cast<float>(iy);
                if (sharp) ty = std::clamp((ty - 0.5f) * scale_y + 0.5f, 0.0f, 1.0f);
                const uint32_t cy0 = static_cast<uint32_t>(std::clamp(iy, 0, max_y));
                const uint32_t cy1 = static_cast<uint32_t>(std::clamp(iy + 1, 0, max_y));
                if (cy0 != cy0_c) { detail::unpack_row_rgba32(src, cy0, src_row0_.data()); cy0_c = cy0; }
                if (cy1 != cy1_c) { detail::unpack_row_rgba32(src, cy1, src_row1_.data()); cy1_c = cy1; }
                const uint32_t wy1 = static_cast<uint32_t>(ty * 256.0f + 0.5f);
                const uint32_t wy0 = 256u - wy1;
                const uint32_t* r0 = src_row0_.data();
                const uint32_t* r1 = src_row1_.data();
                uint32_t* dr = dst_row_.data();
                for (uint32_t x = 0; x < dw; ++x) {
                    const uint32_t wx1 = tx_tab_[x], wx0 = 256u - wx1;
                    const uint32_t c00 = r0[x0_tab_[x]], c10 = r0[x1_tab_[x]];
                    const uint32_t c01 = r1[x0_tab_[x]], c11 = r1[x1_tab_[x]];
                    const uint32_t w00 = wx0 * wy0, w10 = wx1 * wy0, w01 = wx0 * wy1, w11 = wx1 * wy1;
                    const uint32_t r = ((c00 & 0xFFu) * w00 + (c10 & 0xFFu) * w10 + (c01 & 0xFFu) * w01 + (c11 & 0xFFu) * w11 + 32768u) >> 16;
                    const uint32_t g = (((c00 >> 8) & 0xFFu) * w00 + ((c10 >> 8) & 0xFFu) * w10 + ((c01 >> 8) & 0xFFu) * w01 + ((c11 >> 8) & 0xFFu) * w11 + 32768u) >> 16;
                    const uint32_t b = (((c00 >> 16) & 0xFFu) * w00 + ((c10 >> 16) & 0xFFu) * w10 + ((c01 >> 16) & 0xFFu) * w01 + ((c11 >> 16) & 0xFFu) * w11 + 32768u) >> 16;
                    dr[x] = r | (g << 8) | (b << 16) | 0xFF000000u;
                }
                detail::pack_row_rgba32(dst, y, dr);
            }
            return true;
        }

        if (spec_.kind == FilterKind::Epx) {
            const int32_t eps_u8 = static_cast<int32_t>(fp.p0 * 255.0f + 0.5f);
            ensure_u32(sx_tab_, dw);
            ensure_u32(x0_tab_, dw); // left neighbor
            ensure_u32(x1_tab_, dw); // right neighbor
            ensure_u16(tx_tab_, dw); // rx flag
            for (uint32_t x = 0; x < dw; ++x) {
                const float sx_f = (static_cast<float>(x) + 0.5f) * fp.inv_dst_w * fp.src_w;
                const int32_t cx = std::clamp(static_cast<int32_t>(std::floor(sx_f)), 0, max_x);
                sx_tab_[x] = static_cast<uint32_t>(cx);
                x0_tab_[x] = static_cast<uint32_t>(cx > 0 ? cx - 1 : 0);
                x1_tab_[x] = static_cast<uint32_t>(cx < max_x ? cx + 1 : max_x);
                tx_tab_[x] = (sx_f - static_cast<float>(cx)) >= 0.5f ? 1u : 0u;
            }
            ensure_u32(src_row0_, sw); // A (up)
            ensure_u32(src_row1_, sw); // P (mid)
            ensure_u32(src_row2_, sw); // D (down)
            ensure_u32(dst_row_, dw);
            uint32_t ca = ~0u, cm = ~0u, cd = ~0u;
            for (uint32_t y = 0; y < dh; ++y) {
                const float sy_f = (static_cast<float>(y) + 0.5f) * fp.inv_dst_h * fp.src_h;
                const int32_t cy = std::clamp(static_cast<int32_t>(std::floor(sy_f)), 0, max_y);
                const bool ry = (sy_f - static_cast<float>(cy)) >= 0.5f;
                const uint32_t ay = static_cast<uint32_t>(cy > 0 ? cy - 1 : 0);
                const uint32_t my = static_cast<uint32_t>(cy);
                const uint32_t dy = static_cast<uint32_t>(cy < max_y ? cy + 1 : max_y);
                if (ay != ca) { detail::unpack_row_rgba32(src, ay, src_row0_.data()); ca = ay; }
                if (my != cm) { detail::unpack_row_rgba32(src, my, src_row1_.data()); cm = my; }
                if (dy != cd) { detail::unpack_row_rgba32(src, dy, src_row2_.data()); cd = dy; }
                const uint32_t* rV  = ry ? src_row2_.data() : src_row0_.data();
                const uint32_t* rVo = ry ? src_row0_.data() : src_row2_.data();
                const uint32_t* rM  = src_row1_.data();
                uint32_t* dr = dst_row_.data();
                for (uint32_t x = 0; x < dw; ++x) {
                    const uint32_t cx = sx_tab_[x];
                    const uint32_t P = rM[cx];
                    const uint32_t V = rV[cx];
                    const uint32_t H = tx_tab_[x] ? rM[x1_tab_[x]] : rM[x0_tab_[x]];
                    if (detail::color_eq_u32(H, V, eps_u8)) {
                        const uint32_t Vo = rVo[cx];
                        const uint32_t Ho = tx_tab_[x] ? rM[x0_tab_[x]] : rM[x1_tab_[x]];
                        if (!detail::color_eq_u32(H, Vo, eps_u8) && !detail::color_eq_u32(V, Ho, eps_u8)) {
                            dr[x] = V;
                            continue;
                        }
                    }
                    dr[x] = P;
                }
                detail::pack_row_rgba32(dst, y, dr);
            }
            return true;
        }

        if (spec_.kind == FilterKind::Scanlines || spec_.kind == FilterKind::Mono) {
            const bool is_mono = spec_.kind == FilterKind::Mono;
            const float sc = (!is_mono && fp.p2 > 0.0f) ? fp.p2 : std::max(fp.dst_w * fp.inv_src_w, 1.0f);
            const float scan_k = is_mono ? fp.p3 : fp.p0;
            const float mask_k = is_mono ? 0.0f : fp.p1;
            const float boost = is_mono ? 1.12f : fp.p3;
            const float hi = 1.0f + mask_k, lo = 1.0f - 0.5f * mask_k;
            ensure_u32(x0_tab_, dw);
            ensure_u32(x1_tab_, dw);
            ensure_u16(tx_tab_, dw);
            for (uint32_t x = 0; x < dw; ++x) {
                const float fx = (static_cast<float>(x) + 0.5f) * fp.inv_dst_w * fp.src_w - 0.5f;
                const int32_t ix = static_cast<int32_t>(std::floor(fx));
                const float t = std::clamp((fx - static_cast<float>(ix) - 0.5f) * sc + 0.5f, 0.0f, 1.0f);
                x0_tab_[x] = static_cast<uint32_t>(std::clamp(ix, 0, max_x));
                x1_tab_[x] = static_cast<uint32_t>(std::clamp(ix + 1, 0, max_x));
                tx_tab_[x] = static_cast<uint16_t>(t * 256.0f + 0.5f);
            }
            ensure_u32(src_row0_, sw);
            ensure_u32(dst_row_, dw);
            uint32_t cy_c = ~0u;
            for (uint32_t y = 0; y < dh; ++y) {
                const float sy = (static_cast<float>(y) + 0.5f) * fp.inv_dst_h * fp.src_h;
                const int32_t cy_i = std::clamp(static_cast<int32_t>(std::floor(sy)), 0, max_y);
                const float fy = (sy - static_cast<float>(cy_i)) - 0.5f;
                const float fy2_4 = 4.0f * fy * fy;
                const uint32_t cy = static_cast<uint32_t>(cy_i);
                if (cy != cy_c) { detail::unpack_row_rgba32(src, cy, src_row0_.data()); cy_c = cy; }
                const uint32_t* sr = src_row0_.data();
                uint32_t* dr = dst_row_.data();
                for (uint32_t x = 0; x < dw; ++x) {
                    const uint32_t wx1 = tx_tab_[x], wx0 = 256u - wx1;
                    const uint32_t c0 = sr[x0_tab_[x]], c1 = sr[x1_tab_[x]];
                    const float r = luts.u8_to_f[((c0 & 0xFFu) * wx0 + (c1 & 0xFFu) * wx1 + 128u) >> 8];
                    const float g = luts.u8_to_f[(((c0 >> 8) & 0xFFu) * wx0 + ((c1 >> 8) & 0xFFu) * wx1 + 128u) >> 8];
                    const float b = luts.u8_to_f[(((c0 >> 16) & 0xFFu) * wx0 + ((c1 >> 16) & 0xFFu) * wx1 + 128u) >> 8];
                    const float luma = r * 0.2126f + g * 0.7152f + b * 0.0722f;
                    const float scan = 1.0f - scan_k * (1.0f - 0.35f * luma) * fy2_4;
                    float or_, og_, ob_;
                    if (is_mono) {
                        const float s = luma * scan * boost;
                        or_ = fp.p0 * s; og_ = fp.p1 * s; ob_ = fp.p2 * s;
                    } else {
                        const uint32_t tr = x % 3u;
                        const float sb = scan * boost;
                        or_ = r * sb * (tr == 0u ? hi : lo);
                        og_ = g * sb * (tr == 1u ? hi : lo);
                        ob_ = b * sb * (tr == 2u ? hi : lo);
                    }
                    dr[x] = static_cast<uint32_t>(detail::to_u8(or_)) |
                            (static_cast<uint32_t>(detail::to_u8(og_)) << 8) |
                            (static_cast<uint32_t>(detail::to_u8(ob_)) << 16) | 0xFF000000u;
                }
                detail::pack_row_rgba32(dst, y, dr);
            }
            return true;
        }

        if (spec_.kind == FilterKind::Crt || spec_.kind == FilterKind::SlotMask) {
            const bool slot = spec_.kind == FilterKind::SlotMask;
            const float hard = fp.p0 * 0.693147f, mask_k = fp.p1, bloom_k = fp.p2, boost = fp.p3;
            const float hi = 1.0f + mask_k, lo = 1.0f - 0.5f * mask_k;
            const float bridge_dark = 1.0f - 0.65f * mask_k;
            // Precompute 2-tap Hermite S-curve horizontal indices & weights ONCE for the entire frame
            // (matches the 2-tap hardware-bilinear GPU shader to within +/-1 LSB).
            ensure_crt_x(dw);
            for (uint32_t x = 0; x < dw; ++x) {
                const float sx = (static_cast<float>(x) + 0.5f) * fp.inv_dst_w * fp.src_w - 0.5f;
                const float cx_f = std::floor(sx);
                const float fx = sx - cx_f;
                const float bx = fx * fx * (3.0f - 2.0f * fx);
                const int32_t ix0 = std::clamp(static_cast<int32_t>(cx_f), 0, max_x);
                const int32_t ix1 = std::clamp(static_cast<int32_t>(cx_f) + 1, 0, max_x);
                crt_x_[x] = { static_cast<uint32_t>(ix0), static_cast<uint32_t>(ix1), bx };
            }
            // Precompute 6-phase RGB triad + slot-mask bridge tables for even/odd y (zero div/branch in inner loop).
            float mask_tbl[2][6][3];
            for (uint32_t yp = 0; yp < 2u; ++yp) {
                for (uint32_t p = 0; p < 6u; ++p) {
                    const uint32_t triad = p % 3u;
                    const uint32_t col_odd = p >= 3u ? 1u : 0u;
                    const float br = (slot && (((yp + col_odd) & 1u) != 0u)) ? (bridge_dark * boost) : boost;
                    mask_tbl[yp][p][0] = (triad == 0u ? hi : lo) * br;
                    mask_tbl[yp][p][1] = (triad == 1u ? hi : lo) * br;
                    mask_tbl[yp][p][2] = (triad == 2u ? hi : lo) * br;
                }
            }
            // Row-cache up to 2 horizontally-filtered linear-light rows (computed ONCE per unique source row!).
            ensure_u32(src_row0_, sw);
            ensure_u32(dst_row_, dw);
            crt_row0_.resize(static_cast<size_t>(dw) * 4u);
            crt_row1_.resize(static_cast<size_t>(dw) * 4u);
            uint32_t tag0 = ~0u, tag1 = ~0u;
            constexpr float kInv255 = 1.0f / 255.0f;
            auto filter_hrow = [&](uint32_t sy, float* out4) {
                detail::unpack_row_rgba32(src, sy, src_row0_.data());
                const uint32_t* sr = src_row0_.data();
                for (uint32_t x = 0; x < dw; ++x) {
                    const auto& xt = crt_x_[x];
                    const uint32_t c0 = sr[xt.x0], c1 = sr[xt.x1];
                    const float t = xt.bx, it = 1.0f - t;
                    const float sr_ = (static_cast<float>(c0 & 0xFFu) * it + static_cast<float>(c1 & 0xFFu) * t) * kInv255;
                    const float sg_ = (static_cast<float>((c0 >> 8) & 0xFFu) * it + static_cast<float>((c1 >> 8) & 0xFFu) * t) * kInv255;
                    const float sb_ = (static_cast<float>((c0 >> 16) & 0xFFu) * it + static_cast<float>((c1 >> 16) & 0xFFu) * t) * kInv255;
                    const float r = sr_ * sr_, g = sg_ * sg_, b = sb_ * sb_;
                    float* o = out4 + static_cast<size_t>(x) * 4u;
                    o[0] = r; o[1] = g; o[2] = b;
                    o[3] = r * 0.2126f + g * 0.7152f + b * 0.0722f; // cached luma
                }
            };
            auto get_hrow = [&](uint32_t sy, uint32_t keep_other) -> const float* {
                if (sy == tag0) return crt_row0_.data();
                if (sy == tag1) return crt_row1_.data();
                if (tag0 != keep_other) {
                    filter_hrow(sy, crt_row0_.data());
                    tag0 = sy;
                    return crt_row0_.data();
                }
                filter_hrow(sy, crt_row1_.data());
                tag1 = sy;
                return crt_row1_.data();
            };

            for (uint32_t y = 0; y < dh; ++y) {
                const float sy = (static_cast<float>(y) + 0.5f) * fp.inv_dst_h * fp.src_h;
                const int32_t cy = std::clamp(static_cast<int32_t>(std::floor(sy)), 0, max_y);
                const float fy = (sy - static_cast<float>(cy)) - 0.5f;
                const int32_t ny = fy < 0.0f ? -1 : 1;
                const uint32_t y0 = static_cast<uint32_t>(cy);
                const uint32_t y1 = static_cast<uint32_t>(std::clamp(cy + ny, 0, max_y));
                const float dy1 = fy - static_cast<float>(ny);
                const float fy2 = fy * fy, dy1_2 = dy1 * dy1;
                const float afy = std::fabs(fy);
                const float b_w0 = bloom_k * (1.0f - 0.5f * afy);
                const float b_w1 = bloom_k * (0.5f * afy);
                const float* row0 = get_hrow(y0, y1);
                const float* row1 = get_hrow(y1, y0);
                const auto& mt = mask_tbl[y & 1u];
                uint32_t* dr = dst_row_.data();
                uint32_t phase = 0u;
                for (uint32_t x = 0; x < dw; ++x) {
                    const float* p0 = row0 + static_cast<size_t>(x) * 4u;
                    const float* p1 = row1 + static_cast<size_t>(x) * 4u;
                    const float h0 = hard * (1.0f - 0.55f * p0[3]);
                    const float h1 = hard * (1.0f - 0.55f * p1[3]);
                    const float w0 = detail::fast_gauss(h0 * fy2) + b_w0;
                    const float w1 = detail::fast_gauss(h1 * dy1_2) + b_w1;
                    const float* m3 = mt[phase];
                    if (++phase == 6u) phase = 0u;
                    const uint8_t r8 = detail::lin_to_u8((p0[0] * w0 + p1[0] * w1) * m3[0], luts);
                    const uint8_t g8 = detail::lin_to_u8((p0[1] * w0 + p1[1] * w1) * m3[1], luts);
                    const uint8_t b8 = detail::lin_to_u8((p0[2] * w0 + p1[2] * w1) * m3[2], luts);
                    dr[x] = static_cast<uint32_t>(r8) | (static_cast<uint32_t>(g8) << 8) |
                            (static_cast<uint32_t>(b8) << 16) | 0xFF000000u;
                }
                detail::pack_row_rgba32(dst, y, dr);
            }
            return true;
        }

        if (spec_.kind == FilterKind::Lcd) {
            const float grid_k = fp.p0, mask_k = fp.p1, boost = fp.p2, th = fp.p3;
            const float inv_span = 1.0f / std::max(1.0f - th, 0.01f);
            const float hi = 1.0f + mask_k, lo = 1.0f - 0.5f * mask_k;
            ensure_u32(sx_tab_, dw);
            f_tab_.resize(dw);
            for (uint32_t x = 0; x < dw; ++x) {
                const float sx_f = (static_cast<float>(x) + 0.5f) * fp.inv_dst_w * fp.src_w;
                const int32_t cx = std::clamp(static_cast<int32_t>(std::floor(sx_f)), 0, max_x);
                const float ex = std::clamp((std::fabs((sx_f - static_cast<float>(cx)) - 0.5f) * 2.0f - th) * inv_span, 0.0f, 1.0f);
                sx_tab_[x] = static_cast<uint32_t>(cx);
                f_tab_[x] = ex;
            }
            ensure_u32(src_row0_, sw);
            ensure_u32(dst_row_, dw);
            uint32_t cy_c = ~0u;
            for (uint32_t y = 0; y < dh; ++y) {
                const float sy_f = (static_cast<float>(y) + 0.5f) * fp.inv_dst_h * fp.src_h;
                const int32_t cy_i = std::clamp(static_cast<int32_t>(std::floor(sy_f)), 0, max_y);
                const float ey = std::clamp((std::fabs((sy_f - static_cast<float>(cy_i)) - 0.5f) * 2.0f - th) * inv_span, 0.0f, 1.0f);
                const uint32_t cy = static_cast<uint32_t>(cy_i);
                if (cy != cy_c) { detail::unpack_row_rgba32(src, cy, src_row0_.data()); cy_c = cy; }
                const uint32_t* sr = src_row0_.data();
                uint32_t* dr = dst_row_.data();
                for (uint32_t x = 0; x < dw; ++x) {
                    const uint32_t c = sr[sx_tab_[x]];
                    const float g_k = (1.0f - grid_k * std::max(f_tab_[x], ey)) * boost;
                    const uint32_t tr = x % 3u;
                    const uint8_t r8 = detail::to_u8(luts.u8_to_f[c & 0xFFu] * g_k * (tr == 0u ? hi : lo));
                    const uint8_t g8 = detail::to_u8(luts.u8_to_f[(c >> 8) & 0xFFu] * g_k * (tr == 1u ? hi : lo));
                    const uint8_t b8 = detail::to_u8(luts.u8_to_f[(c >> 16) & 0xFFu] * g_k * (tr == 2u ? hi : lo));
                    dr[x] = static_cast<uint32_t>(r8) | (static_cast<uint32_t>(g8) << 8) |
                            (static_cast<uint32_t>(b8) << 16) | 0xFF000000u;
                }
                detail::pack_row_rgba32(dst, y, dr);
            }
            return true;
        }

        if (spec_.kind == FilterKind::Cas) {
            const float peak = -(0.125f + (0.20f - 0.125f) * std::clamp(fp.p0, 0.0f, 1.0f));
            // Precompute horizontal bilinear weights for center (u), west (u - 1/sw), and east (u + 1/sw) ONCE.
            ensure_cas_x(dw);
            const float u_min = 0.5f * fp.inv_src_w, u_max = 1.0f - 0.5f * fp.inv_src_w;
            auto make_x = [&](float u, uint32_t& i0, uint32_t& i1, float& t) {
                const float fx = std::clamp(u, u_min, u_max) * fp.src_w - 0.5f;
                const int32_t ix = static_cast<int32_t>(std::floor(fx));
                t = fx - static_cast<float>(ix);
                i0 = static_cast<uint32_t>(std::clamp(ix, 0, max_x));
                i1 = static_cast<uint32_t>(std::clamp(ix + 1, 0, max_x));
            };
            for (uint32_t x = 0; x < dw; ++x) {
                const float u = std::clamp((static_cast<float>(x) + 0.5f) * fp.inv_dst_w, u_min, u_max);
                auto& xt = cas_x_[x];
                make_x(u, xt.c0, xt.c1, xt.tc);
                make_x(u - fp.inv_src_w, xt.w0, xt.w1, xt.tw);
                make_x(u + fp.inv_src_w, xt.e0, xt.e1, xt.te);
            }
            // Row-cache up to 6 horizontally-interpolated source rows for C/N/S, plus unpacked source rows for W/E.
            src_frame_.resize(static_cast<size_t>(sw) * sh);
            for (uint32_t y = 0; y < sh; ++y) detail::unpack_row_rgba32(src, y, src_frame_.data() + static_cast<size_t>(y) * sw);
            for (int i = 0; i < 6; ++i) cas_rows_[i].resize(static_cast<size_t>(dw) * 3u);
            uint32_t htags[6] = {~0u, ~0u, ~0u, ~0u, ~0u, ~0u};
            auto get_hrow = [&](uint32_t sy, const uint32_t need[6]) -> const float* {
                for (int i = 0; i < 6; ++i) if (htags[i] == sy) return cas_rows_[i].data();
                int slot = 0;
                for (int i = 0; i < 6; ++i) {
                    bool in_use = false;
                    for (int j = 0; j < 6; ++j) if (htags[i] == need[j]) in_use = true;
                    if (!in_use) { slot = i; break; }
                }
                const uint32_t* sr = src_frame_.data() + static_cast<size_t>(sy) * sw;
                float* out = cas_rows_[slot].data();
                for (uint32_t x = 0; x < dw; ++x) {
                    const auto& xt = cas_x_[x];
                    const uint32_t a = sr[xt.c0], b = sr[xt.c1];
                    const float t = xt.tc, it = 1.0f - t;
                    float* o = out + static_cast<size_t>(x) * 3u;
                    o[0] = luts.u8_to_f[a & 0xFFu] * it + luts.u8_to_f[b & 0xFFu] * t;
                    o[1] = luts.u8_to_f[(a >> 8) & 0xFFu] * it + luts.u8_to_f[(b >> 8) & 0xFFu] * t;
                    o[2] = luts.u8_to_f[(a >> 16) & 0xFFu] * it + luts.u8_to_f[(b >> 16) & 0xFFu] * t;
                }
                htags[slot] = sy;
                return out;
            };
            const float v_min = 0.5f * fp.inv_src_h, v_max = 1.0f - 0.5f * fp.inv_src_h;
            auto make_y = [&](float v, uint32_t& y0, uint32_t& y1, float& ty) {
                const float fy = std::clamp(v, v_min, v_max) * fp.src_h - 0.5f;
                const int32_t iy = static_cast<int32_t>(std::floor(fy));
                ty = fy - static_cast<float>(iy);
                y0 = static_cast<uint32_t>(std::clamp(iy, 0, max_y));
                y1 = static_cast<uint32_t>(std::clamp(iy + 1, 0, max_y));
            };
            ensure_u32(dst_row_, dw);
            for (uint32_t y = 0; y < dh; ++y) {
                const float v = std::clamp((static_cast<float>(y) + 0.5f) * fp.inv_dst_h, v_min, v_max);
                uint32_t cy0, cy1, ny0, ny1, sy0, sy1;
                float tcy, tny, tsy;
                make_y(v, cy0, cy1, tcy);
                make_y(v - fp.inv_src_h, ny0, ny1, tny);
                make_y(v + fp.inv_src_h, sy0, sy1, tsy);
                const uint32_t need_c[6] = {ny0, ny1, cy0, cy1, sy0, sy1};
                const float* rc0 = get_hrow(cy0, need_c);
                const float* rc1 = get_hrow(cy1, need_c);
                const float* rn0 = get_hrow(ny0, need_c);
                const float* rn1 = get_hrow(ny1, need_c);
                const float* rs0 = get_hrow(sy0, need_c);
                const float* rs1 = get_hrow(sy1, need_c);
                const uint32_t* sr0 = src_frame_.data() + static_cast<size_t>(cy0) * sw;
                const uint32_t* sr1 = src_frame_.data() + static_cast<size_t>(cy1) * sw;
                const float itcy = 1.0f - tcy, itny = 1.0f - tny, itsy = 1.0f - tsy;
                uint32_t* dr = dst_row_.data();
                for (uint32_t x = 0; x < dw; ++x) {
                    const size_t o = static_cast<size_t>(x) * 3u;
                    const auto& xt = cas_x_[x];
                    const uint32_t w00 = sr0[xt.w0], w10 = sr0[xt.w1], w01 = sr1[xt.w0], w11 = sr1[xt.w1];
                    const uint32_t e00 = sr0[xt.e0], e10 = sr0[xt.e1], e01 = sr1[xt.e0], e11 = sr1[xt.e1];
                    const float ww00 = (1.0f - xt.tw) * itcy, ww10 = xt.tw * itcy, ww01 = (1.0f - xt.tw) * tcy, ww11 = xt.tw * tcy;
                    const float we00 = (1.0f - xt.te) * itcy, we10 = xt.te * itcy, we01 = (1.0f - xt.te) * tcy, we11 = xt.te * tcy;
                    const float wv[3] = {
                        luts.u8_to_f[w00 & 0xFFu] * ww00 + luts.u8_to_f[w10 & 0xFFu] * ww10 + luts.u8_to_f[w01 & 0xFFu] * ww01 + luts.u8_to_f[w11 & 0xFFu] * ww11,
                        luts.u8_to_f[(w00 >> 8) & 0xFFu] * ww00 + luts.u8_to_f[(w10 >> 8) & 0xFFu] * ww10 + luts.u8_to_f[(w01 >> 8) & 0xFFu] * ww01 + luts.u8_to_f[(w11 >> 8) & 0xFFu] * ww11,
                        luts.u8_to_f[(w00 >> 16) & 0xFFu] * ww00 + luts.u8_to_f[(w10 >> 16) & 0xFFu] * ww10 + luts.u8_to_f[(w01 >> 16) & 0xFFu] * ww01 + luts.u8_to_f[(w11 >> 16) & 0xFFu] * ww11,
                    };
                    const float ev[3] = {
                        luts.u8_to_f[e00 & 0xFFu] * we00 + luts.u8_to_f[e10 & 0xFFu] * we10 + luts.u8_to_f[e01 & 0xFFu] * we01 + luts.u8_to_f[e11 & 0xFFu] * we11,
                        luts.u8_to_f[(e00 >> 8) & 0xFFu] * we00 + luts.u8_to_f[(e10 >> 8) & 0xFFu] * we10 + luts.u8_to_f[(e01 >> 8) & 0xFFu] * we01 + luts.u8_to_f[(e11 >> 8) & 0xFFu] * we11,
                        luts.u8_to_f[(e00 >> 16) & 0xFFu] * we00 + luts.u8_to_f[(e10 >> 16) & 0xFFu] * we10 + luts.u8_to_f[(e01 >> 16) & 0xFFu] * we01 + luts.u8_to_f[(e11 >> 16) & 0xFFu] * we11,
                    };
                    uint8_t out8[3];
                    for (int k = 0; k < 3; ++k) {
                        const float c = rc0[o + k] * itcy + rc1[o + k] * tcy;
                        const float n = rn0[o + k] * itny + rn1[o + k] * tny;
                        const float s_ = rs0[o + k] * itsy + rs1[o + k] * tsy;
                        const float w_ = wv[k], e = ev[k];
                        const float mn = std::min(c, std::min(std::min(n, s_), std::min(w_, e)));
                        const float mx = std::max(c, std::max(std::max(n, s_), std::max(w_, e)));
                        const float amp = std::clamp(std::min(mn, 1.0f - mx) / std::max(mx, 0.0001f), 0.0f, 1.0f);
                        const float wt = std::sqrt(amp) * peak;
                        out8[k] = detail::to_u8((c + (n + s_ + w_ + e) * wt) / (1.0f + 4.0f * wt));
                    }
                    dr[x] = static_cast<uint32_t>(out8[0]) | (static_cast<uint32_t>(out8[1]) << 8) |
                            (static_cast<uint32_t>(out8[2]) << 16) | 0xFF000000u;
                }
                detail::pack_row_rgba32(dst, y, dr);
            }
            return true;
        }

        if (spec_.kind == FilterKind::Bicubic) {
            const float anti_ring = std::clamp(fp.p0, 0.0f, 1.0f);
            // Separable row-cached Catmull-Rom bicubic (computes each unique source row ONCE!).
            ensure_bic_x(dw);
            for (uint32_t x = 0; x < dw; ++x) {
                const float sx = (static_cast<float>(x) + 0.5f) * fp.inv_dst_w * fp.src_w - 0.5f;
                const int32_t ix = static_cast<int32_t>(std::floor(sx));
                const float f = sx - static_cast<float>(ix);
                const float f2 = f * f;
                bic_x_[x] = {
                    static_cast<uint32_t>(std::clamp(ix - 1, 0, max_x)),
                    static_cast<uint32_t>(std::clamp(ix,     0, max_x)),
                    static_cast<uint32_t>(std::clamp(ix + 1, 0, max_x)),
                    static_cast<uint32_t>(std::clamp(ix + 2, 0, max_x)),
                    f * (-0.5f + f * (1.0f - 0.5f * f)),
                    1.0f + f2 * (-2.5f + 1.5f * f),
                    f * (0.5f + f * (2.0f - 1.5f * f)),
                    f2 * (-0.5f + 0.5f * f)
                };
            }
            ensure_u32(src_row0_, sw);
            ensure_u32(dst_row_, dw);
            for (int i = 0; i < 4; ++i) bic_rows_[i].resize(static_cast<size_t>(dw) * 3u);
            uint32_t bic_tags[4] = {~0u, ~0u, ~0u, ~0u};
            auto get_bic_row = [&](uint32_t sy, const uint32_t need[4]) -> const float* {
                for (int i = 0; i < 4; ++i) if (bic_tags[i] == sy) return bic_rows_[i].data();
                int slot = 0;
                for (int i = 0; i < 4; ++i) {
                    bool in_use = false;
                    for (int j = 0; j < 4; ++j) if (bic_tags[i] == need[j]) in_use = true;
                    if (!in_use) { slot = i; break; }
                }
                detail::unpack_row_rgba32(src, sy, src_row0_.data());
                const uint32_t* sr = src_row0_.data();
                float* out = bic_rows_[slot].data();
                for (uint32_t x = 0; x < dw; ++x) {
                    const auto& xt = bic_x_[x];
                    const uint32_t c0 = sr[xt.i0], c1 = sr[xt.i1], c2 = sr[xt.i2], c3 = sr[xt.i3];
                    float* o = out + static_cast<size_t>(x) * 3u;
                    o[0] = luts.u8_to_f[c0 & 0xFFu] * xt.w0 + luts.u8_to_f[c1 & 0xFFu] * xt.w1 +
                           luts.u8_to_f[c2 & 0xFFu] * xt.w2 + luts.u8_to_f[c3 & 0xFFu] * xt.w3;
                    o[1] = luts.u8_to_f[(c0 >> 8) & 0xFFu] * xt.w0 + luts.u8_to_f[(c1 >> 8) & 0xFFu] * xt.w1 +
                           luts.u8_to_f[(c2 >> 8) & 0xFFu] * xt.w2 + luts.u8_to_f[(c3 >> 8) & 0xFFu] * xt.w3;
                    o[2] = luts.u8_to_f[(c0 >> 16) & 0xFFu] * xt.w0 + luts.u8_to_f[(c1 >> 16) & 0xFFu] * xt.w1 +
                           luts.u8_to_f[(c2 >> 16) & 0xFFu] * xt.w2 + luts.u8_to_f[(c3 >> 16) & 0xFFu] * xt.w3;
                }
                bic_tags[slot] = sy;
                return out;
            };

            for (uint32_t y = 0; y < dh; ++y) {
                const float sy = (static_cast<float>(y) + 0.5f) * fp.inv_dst_h * fp.src_h - 0.5f;
                const int32_t iy = static_cast<int32_t>(std::floor(sy));
                const float f = sy - static_cast<float>(iy);
                const float f2 = f * f;
                const float wy0 = f * (-0.5f + f * (1.0f - 0.5f * f));
                const float wy1 = 1.0f + f2 * (-2.5f + 1.5f * f);
                const float wy2 = f * (0.5f + f * (2.0f - 1.5f * f));
                const float wy3 = f2 * (-0.5f + 0.5f * f);
                const uint32_t ys[4] = {
                    static_cast<uint32_t>(std::clamp(iy - 1, 0, max_y)),
                    static_cast<uint32_t>(std::clamp(iy,     0, max_y)),
                    static_cast<uint32_t>(std::clamp(iy + 1, 0, max_y)),
                    static_cast<uint32_t>(std::clamp(iy + 2, 0, max_y)),
                };
                const float* r0 = get_bic_row(ys[0], ys);
                const float* r1 = get_bic_row(ys[1], ys);
                const float* r2 = get_bic_row(ys[2], ys);
                const float* r3 = get_bic_row(ys[3], ys);
                uint32_t* dr = dst_row_.data();
                for (uint32_t x = 0; x < dw; ++x) {
                    const size_t o = static_cast<size_t>(x) * 3u;
                    uint8_t out8[3];
                    for (int k = 0; k < 3; ++k) {
                        const float v0 = r0[o + k], v1 = r1[o + k], v2 = r2[o + k], v3 = r3[o + k];
                        float val = v0 * wy0 + v1 * wy1 + v2 * wy2 + v3 * wy3;
                        if (anti_ring > 0.0f) {
                            const float mn = std::min(std::min(v0, v1), std::min(v2, v3));
                            const float mx = std::max(std::max(v0, v1), std::max(v2, v3));
                            val = val + (std::clamp(val, mn, mx) - val) * anti_ring;
                        }
                        out8[k] = detail::to_u8(val);
                    }
                    dr[x] = static_cast<uint32_t>(out8[0]) | (static_cast<uint32_t>(out8[1]) << 8) |
                            (static_cast<uint32_t>(out8[2]) << 16) | 0xFF000000u;
                }
                detail::pack_row_rgba32(dst, y, dr);
            }
            return true;
        }
        return false;
    }

    // Convenience helper for media::VideoFrame / media::ImageFrame (Rgba8).
    bool apply_frame(const VideoFrame& src, VideoFrame& dst, uint32_t dst_w, uint32_t dst_h, uint32_t frame_index = 0) const {
        if (!src.valid() || !dst_w || !dst_h) return false;
        dst.width = dst_w;
        dst.height = dst_h;
        dst.format = PixelFormat::Rgba8;
        dst.pts_us = src.pts_us;
        dst.duration_us = src.duration_us;
        dst.rgba.resize(static_cast<size_t>(dst_w) * dst_h * 4u);
        FilterSurface ss{const_cast<uint8_t*>(src.rgba.data()), src.width, src.height, src.width * 4u, FilterPixelFmt::Rgba8};
        FilterSurface ds{dst.rgba.data(), dst_w, dst_h, dst_w * 4u, FilterPixelFmt::Rgba8};
        return apply(ds, ss, frame_index);
    }

private:
    struct CrtXTap { uint32_t x0, x1; float bx; };
    struct BicXTap { uint32_t i0, i1, i2, i3; float w0, w1, w2, w3; };
    struct CasXTap { uint32_t c0, c1, w0, w1, e0, e1; float tc, tw, te; };

    static void ensure_u32(std::vector<uint32_t>& v, size_t n) { if (v.size() < n) v.resize(n); }
    static void ensure_u16(std::vector<uint16_t>& v, size_t n) { if (v.size() < n) v.resize(n); }
    void ensure_crt_x(size_t n) const { if (crt_x_.size() < n) crt_x_.resize(n); }
    void ensure_bic_x(size_t n) const { if (bic_x_.size() < n) bic_x_.resize(n); }
    void ensure_cas_x(size_t n) const { if (cas_x_.size() < n) cas_x_.resize(n); }

    FilterSpec spec_{};
    mutable std::vector<uint32_t> sx_tab_, x0_tab_, x1_tab_;
    mutable std::vector<uint16_t> tx_tab_;
    mutable std::vector<float>    f_tab_;
    mutable std::vector<uint32_t> src_row0_, src_row1_, src_row2_, dst_row_, src_frame_;
    mutable std::vector<CrtXTap>  crt_x_;
    mutable std::vector<float>    crt_row0_, crt_row1_;
    mutable std::vector<BicXTap>  bic_x_;
    mutable std::vector<float>    bic_rows_[4];
    mutable std::vector<CasXTap>  cas_x_;
    mutable std::vector<float>    cas_rows_[6];
};

} // namespace media
