// System-wide client-side post-processing upscaling filters (EPX, CRT, custom GLSL/SPIR-V & JIT callbacks)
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
    None = 0,     // Passthrough / no post-processing filter
    Nearest,      // Crisp nearest-neighbor upscale
    Linear,       // Bilinear upscale
    Epx,          // EPX / Scale2x edge-preserving pixel-art upscaler
    Crt,          // Flat linear-light Trinitron CRT (Gaussian bloom scanlines, RGB aperture-grille mask, halation)
    CustomGlsl,   // Custom GLSL fragment or compute shader source
    CustomSpirv,  // Custom Vulkan SPIR-V fragment or compute binary
    Callback,     // Custom CPU / Rivr-JIT pixel-processing callback
};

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
    case FilterKind::Epx:
        // p0 = color equality L1 tolerance (~3.8/255 handles 5/6/8-bit sources cleanly)
        out[0] = 0.015f; out[1] = 0.0f; out[2] = 0.0f; out[3] = 0.0f;
        break;
    case FilterKind::Crt:
        // p0 = scanline Gaussian hardness (PVM/Trinitron), p1 = aperture-grille mask strength,
        // p2 = linear phosphor bloom/halation, p3 = brightness compensation boost
        out[0] = 8.0f; out[1] = 0.30f; out[2] = 0.12f; out[3] = 1.18f;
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
        "void main() {\n"
        "    vec2 uv = vec2(gl_VertexID == 1 ? 2.0 : 0.0, gl_VertexID == 2 ? 2.0 : 0.0);\n"
        "    v_coord = vec4(uv, uv * u_dst_size.xy);\n"
        "    gl_Position = vec4(uv * 2.0 - 1.0, 0.0, 1.0);\n"
        "}\n";
}

inline const char* filter_fs_glsl(FilterKind kind) {
    switch (kind) {
    case FilterKind::Nearest:
    case FilterKind::Linear:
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
            "uniform sampler2D u_src;\n"
            "in vec4 v_coord;\n"
            "out vec4 frag_color;\n"
            "void main() {\n"
            "    vec2 uv = u_src_rect.xy + v_coord.xy * u_src_rect.zw;\n"
            "    frag_color = vec4(textureLod(u_src, uv, 0.0).rgb, 1.0);\n"
            "}\n";
    case FilterKind::Epx:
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
    case FilterKind::Crt:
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
            "uniform sampler2D u_src;\n"
            "in vec4 v_coord;\n"
            "out vec4 frag_color;\n"
            "vec3 sample_row_lin(float u_base, float v, float fx, float sdir_x, float umin, float umax) {\n"
            "    vec3 cL = textureLod(u_src, vec2(clamp(u_base - sdir_x, umin, umax), v), 0.0).rgb;\n"
            "    vec3 cC = textureLod(u_src, vec2(clamp(u_base,          umin, umax), v), 0.0).rgb;\n"
            "    vec3 cR = textureLod(u_src, vec2(clamp(u_base + sdir_x, umin, umax), v), 0.0).rgb;\n"
            "    cL *= cL; cC *= cC; cR *= cR;\n"
            "    float dL = fx + 1.0, dC = fx, dR = fx - 1.0;\n"
            "    float wL = exp2(-3.2 * dL * dL);\n"
            "    float wC = exp2(-3.2 * dC * dC);\n"
            "    float wR = exp2(-3.2 * dR * dR);\n"
            "    return (cL * wL + cC * wC + cR * wR) / (wL + wC + wR);\n"
            "}\n"
            "void main() {\n"
            "    vec2 sp = v_coord.xy * u_src_size.xy;\n"
            "    vec2 cell = floor(sp);\n"
            "    vec2 f = sp - cell - 0.5;\n"
            "    vec2 step_uv = u_src_size.zw * abs(u_src_rect.zw);\n"
            "    vec2 uv_min = min(u_src_rect.xy, u_src_rect.xy + u_src_rect.zw) + 0.5 * step_uv;\n"
            "    vec2 uv_max = max(u_src_rect.xy, u_src_rect.xy + u_src_rect.zw) - 0.5 * step_uv;\n"
            "    vec2 sdir = u_src_size.zw * u_src_rect.zw;\n"
            "    vec2 uv_c = u_src_rect.xy + (cell + 0.5) * sdir;\n"
            "    float v0 = clamp(uv_c.y, uv_min.y, uv_max.y);\n"
            "    float ny = (f.y < 0.0) ? -1.0 : 1.0;\n"
            "    float v1 = clamp(uv_c.y + ny * sdir.y, uv_min.y, uv_max.y);\n"
            "    vec3 row0 = sample_row_lin(uv_c.x, v0, f.x, sdir.x, uv_min.x, uv_max.x);\n"
            "    vec3 row1 = sample_row_lin(uv_c.x, v1, f.x, sdir.x, uv_min.x, uv_max.x);\n"
            "    float luma0 = dot(row0, vec3(0.2126, 0.7152, 0.0722));\n"
            "    float luma1 = dot(row1, vec3(0.2126, 0.7152, 0.0722));\n"
            "    float hard = u_params.x;\n"
            "    float h0 = mix(hard, hard * 0.45, luma0);\n"
            "    float h1 = mix(hard, hard * 0.45, luma1);\n"
            "    float dy1 = f.y - ny;\n"
            "    float w0 = exp2(-h0 * f.y * f.y);\n"
            "    float w1 = exp2(-h1 * dy1 * dy1);\n"
            "    vec3 lin = row0 * w0 + row1 * w1;\n"
            "    lin += u_params.z * mix(row0, 0.5 * (row0 + row1), abs(f.y));\n"
            "    float gx = floor(v_coord.z);\n"
            "    float triad = gx - 3.0 * floor(gx / 3.0);\n"
            "    float m = u_params.y;\n"
            "    float hi = 1.0 + m;\n"
            "    float lo = 1.0 - 0.5 * m;\n"
            "    vec3 mask = (triad < 0.5) ? vec3(hi, lo, lo) : (triad < 1.5) ? vec3(lo, hi, lo) : vec3(lo, lo, hi);\n"
            "    vec3 rgb = sqrt(clamp(lin * mask * u_params.w, 0.0, 1.0));\n"
            "    frag_color = vec4(rgb, 1.0);\n"
            "}\n";
    default:
        return nullptr;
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
            "    vec4 u_src_size;\n"
            "    vec4 u_dst_size;\n"
            "    vec4 u_src_rect;\n"
            "    vec4 u_params;\n"
            "    vec4 u_dst_clip;\n"
            "    vec4 u_clip_size;\n"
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
    case FilterKind::Epx:
        return
            "#version 430 core\n"
            "layout(local_size_x = 8, local_size_y = 8) in;\n"
            "layout(std140, binding = 0) uniform PostProc {\n"
            "    vec4 u_src_size;\n"
            "    vec4 u_dst_size;\n"
            "    vec4 u_src_rect;\n"
            "    vec4 u_params;\n"
            "    vec4 u_dst_clip;\n"
            "    vec4 u_clip_size;\n"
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
            "    vec2 uv = dst_local * u_dst_size.zw;\n"
            "    vec2 sp = uv * u_src_size.xy;\n"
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
    case FilterKind::Crt:
        return
            "#version 430 core\n"
            "layout(local_size_x = 8, local_size_y = 8) in;\n"
            "layout(std140, binding = 0) uniform PostProc {\n"
            "    vec4 u_src_size;\n"
            "    vec4 u_dst_size;\n"
            "    vec4 u_src_rect;\n"
            "    vec4 u_params;\n"
            "    vec4 u_dst_clip;\n"
            "    vec4 u_clip_size;\n"
            "};\n"
            "layout(binding = 0) uniform sampler2D u_src;\n"
            "layout(rgba8, binding = 0) writeonly uniform image2D u_dst;\n"
            "vec3 sample_row_lin(float u_base, float v, float fx, float sdir_x, float umin, float umax) {\n"
            "    vec3 cL = textureLod(u_src, vec2(clamp(u_base - sdir_x, umin, umax), v), 0.0).rgb;\n"
            "    vec3 cC = textureLod(u_src, vec2(clamp(u_base,          umin, umax), v), 0.0).rgb;\n"
            "    vec3 cR = textureLod(u_src, vec2(clamp(u_base + sdir_x, umin, umax), v), 0.0).rgb;\n"
            "    cL *= cL; cC *= cC; cR *= cR;\n"
            "    float dL = fx + 1.0, dC = fx, dR = fx - 1.0;\n"
            "    float wL = exp2(-3.2 * dL * dL);\n"
            "    float wC = exp2(-3.2 * dC * dC);\n"
            "    float wR = exp2(-3.2 * dR * dR);\n"
            "    return (cL * wL + cC * wC + cR * wR) / (wL + wC + wR);\n"
            "}\n"
            "void main() {\n"
            "    uvec2 gid = gl_GlobalInvocationID.xy;\n"
            "    if (float(gid.x) >= u_clip_size.x || float(gid.y) >= u_clip_size.y) return;\n"
            "    vec2 dst_local = vec2(u_dst_clip.x - u_dst_clip.z + float(gid.x) + 0.5,\n"
            "                          u_dst_clip.y - u_dst_clip.w + float(gid.y) + 0.5);\n"
            "    vec2 uv = dst_local * u_dst_size.zw;\n"
            "    vec2 sp = uv * u_src_size.xy;\n"
            "    vec2 cell = floor(sp);\n"
            "    vec2 f = sp - cell - 0.5;\n"
            "    vec2 step_uv = u_src_size.zw * abs(u_src_rect.zw);\n"
            "    vec2 uv_min = min(u_src_rect.xy, u_src_rect.xy + u_src_rect.zw) + 0.5 * step_uv;\n"
            "    vec2 uv_max = max(u_src_rect.xy, u_src_rect.xy + u_src_rect.zw) - 0.5 * step_uv;\n"
            "    vec2 sdir = u_src_size.zw * u_src_rect.zw;\n"
            "    vec2 uv_c = u_src_rect.xy + (cell + 0.5) * sdir;\n"
            "    float v0 = clamp(uv_c.y, uv_min.y, uv_max.y);\n"
            "    float ny = (f.y < 0.0) ? -1.0 : 1.0;\n"
            "    float v1 = clamp(uv_c.y + ny * sdir.y, uv_min.y, uv_max.y);\n"
            "    vec3 row0 = sample_row_lin(uv_c.x, v0, f.x, sdir.x, uv_min.x, uv_max.x);\n"
            "    vec3 row1 = sample_row_lin(uv_c.x, v1, f.x, sdir.x, uv_min.x, uv_max.x);\n"
            "    float luma0 = dot(row0, vec3(0.2126, 0.7152, 0.0722));\n"
            "    float luma1 = dot(row1, vec3(0.2126, 0.7152, 0.0722));\n"
            "    float hard = u_params.x;\n"
            "    float h0 = mix(hard, hard * 0.45, luma0);\n"
            "    float h1 = mix(hard, hard * 0.45, luma1);\n"
            "    float dy1 = f.y - ny;\n"
            "    float w0 = exp2(-h0 * f.y * f.y);\n"
            "    float w1 = exp2(-h1 * dy1 * dy1);\n"
            "    vec3 lin = row0 * w0 + row1 * w1;\n"
            "    lin += u_params.z * mix(row0, 0.5 * (row0 + row1), abs(f.y));\n"
            "    float gx = floor(dst_local.x);\n"
            "    float triad = gx - 3.0 * floor(gx / 3.0);\n"
            "    float m = u_params.y;\n"
            "    float hi = 1.0 + m;\n"
            "    float lo = 1.0 - 0.5 * m;\n"
            "    vec3 mask = (triad < 0.5) ? vec3(hi, lo, lo) : (triad < 1.5) ? vec3(lo, hi, lo) : vec3(lo, lo, hi);\n"
            "    vec3 rgb = sqrt(clamp(lin * mask * u_params.w, 0.0, 1.0));\n"
            "    imageStore(u_dst, ivec2(int(u_dst_clip.x) + int(gid.x), int(u_dst_clip.y) + int(gid.y)), vec4(rgb, 1.0));\n"
            "}\n";
    default:
        return nullptr;
    }
}

// ============================================================================
// Reusable Filter Registry & Spec Parser
// Supports:
//   "none" | "nearest" | "linear" | "epx" | "crt"
//   "<name>+compute" | "<name>+fragment"
//   "<name>:p0,p1,p2,p3"  (e.g. "crt:0.12,0.5,0.25,1.15")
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
    } else if (lower_eq(text, "epx") || lower_eq(text, "scale2x")) {
        out.kind = FilterKind::Epx;
        out.name = "epx";
    } else if (lower_eq(text, "crt") || lower_eq(text, "trinitron")) {
        out.kind = FilterKind::Crt;
        out.name = "crt";
        out.linear_src = false;
        out.full_frame = false;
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
    filter_default_params(out.kind, out.params);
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
// Portable Reference Software + Custom JIT-Callback Execution Backend
// Works standalone with zero GPU libraries (used directly for callbacks, host
// tests, and fallback when neither GL/Vulkan nor DRM pipe is available).
// ============================================================================

namespace detail {

inline void unpack_pixel(const FilterSurface& s, uint32_t x, uint32_t y, float out[3]) {
    const uint8_t* p = s.data + static_cast<size_t>(y) * s.row_bytes() + static_cast<size_t>(x) * s.bpp();
    constexpr float kInv255 = 1.0f / 255.0f;
    switch (s.format) {
    case FilterPixelFmt::Rgba8:
        out[0] = p[0] * kInv255; out[1] = p[1] * kInv255; out[2] = p[2] * kInv255;
        return;
    case FilterPixelFmt::Bgra8:
        out[0] = p[2] * kInv255; out[1] = p[1] * kInv255; out[2] = p[0] * kInv255;
        return;
    case FilterPixelFmt::Rgb565: {
        const uint16_t v = static_cast<uint16_t>(p[0] | (static_cast<uint16_t>(p[1]) << 8));
        out[0] = static_cast<float>((v >> 11) & 31u) * (1.0f / 31.0f);
        out[1] = static_cast<float>((v >> 5) & 63u) * (1.0f / 63.0f);
        out[2] = static_cast<float>(v & 31u) * (1.0f / 31.0f);
        return;
    }
    case FilterPixelFmt::Xrgb1555: {
        const uint16_t v = static_cast<uint16_t>(p[0] | (static_cast<uint16_t>(p[1]) << 8));
        out[0] = static_cast<float>((v >> 10) & 31u) * (1.0f / 31.0f);
        out[1] = static_cast<float>((v >> 5) & 31u) * (1.0f / 31.0f);
        out[2] = static_cast<float>(v & 31u) * (1.0f / 31.0f);
        return;
    }
    }
}

inline uint8_t to_u8(float f) {
    const float c = f < 0.0f ? 0.0f : (f > 1.0f ? 1.0f : f);
    return static_cast<uint8_t>(c * 255.0f + 0.5f);
}

inline void pack_pixel(const FilterSurface& d, uint32_t x, uint32_t y, const float rgb[3]) {
    uint8_t* p = d.data + static_cast<size_t>(y) * d.row_bytes() + static_cast<size_t>(x) * d.bpp();
    const uint8_t r = to_u8(rgb[0]), g = to_u8(rgb[1]), b = to_u8(rgb[2]);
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

inline void sample_linear(const FilterSurface& s, float u, float v, float out[3]) {
    const float fx = std::clamp(u, 0.0f, 1.0f) * static_cast<float>(s.width) - 0.5f;
    const float fy = std::clamp(v, 0.0f, 1.0f) * static_cast<float>(s.height) - 0.5f;
    const int32_t x0 = static_cast<int32_t>(std::floor(fx));
    const int32_t y0 = static_cast<int32_t>(std::floor(fy));
    const float tx = fx - static_cast<float>(x0);
    const float ty = fy - static_cast<float>(y0);
    const uint32_t cx0 = static_cast<uint32_t>(std::clamp(x0, 0, static_cast<int32_t>(s.width) - 1));
    const uint32_t cx1 = static_cast<uint32_t>(std::clamp(x0 + 1, 0, static_cast<int32_t>(s.width) - 1));
    const uint32_t cy0 = static_cast<uint32_t>(std::clamp(y0, 0, static_cast<int32_t>(s.height) - 1));
    const uint32_t cy1 = static_cast<uint32_t>(std::clamp(y0 + 1, 0, static_cast<int32_t>(s.height) - 1));
    float c00[3], c10[3], c01[3], c11[3];
    unpack_pixel(s, cx0, cy0, c00);
    unpack_pixel(s, cx1, cy0, c10);
    unpack_pixel(s, cx0, cy1, c01);
    unpack_pixel(s, cx1, cy1, c11);
    for (int k = 0; k < 3; ++k) {
        const float top = c00[k] + (c10[k] - c00[k]) * tx;
        const float bot = c01[k] + (c11[k] - c01[k]) * tx;
        out[k] = top + (bot - top) * ty;
    }
}

inline bool color_eq_rgb(const float a[3], const float b[3], float eps) {
    return (std::fabs(a[0] - b[0]) + std::fabs(a[1] - b[1]) + std::fabs(a[2] - b[2])) <= eps;
}

} // namespace detail

class SwVideoFilter {
public:
    bool init(const FilterSpec& spec) {
        spec_ = spec;
        return spec_.kind == FilterKind::None || spec_.kind == FilterKind::Nearest ||
               spec_.kind == FilterKind::Linear || spec_.kind == FilterKind::Epx ||
               spec_.kind == FilterKind::Crt ||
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
        if (spec_.kind == FilterKind::None || spec_.kind == FilterKind::Nearest) {
            for (uint32_t y = 0; y < dst.height; ++y) {
                const uint32_t sy = static_cast<uint32_t>((static_cast<uint64_t>(y) * src.height) / dst.height);
                for (uint32_t x = 0; x < dst.width; ++x) {
                    const uint32_t sx = static_cast<uint32_t>((static_cast<uint64_t>(x) * src.width) / dst.width);
                    float rgb[3];
                    detail::unpack_pixel(src, sx, sy, rgb);
                    detail::pack_pixel(dst, x, y, rgb);
                }
            }
            return true;
        }
        if (spec_.kind == FilterKind::Linear) {
            for (uint32_t y = 0; y < dst.height; ++y) {
                const float v = (static_cast<float>(y) + 0.5f) * fp.inv_dst_h;
                for (uint32_t x = 0; x < dst.width; ++x) {
                    const float u = (static_cast<float>(x) + 0.5f) * fp.inv_dst_w;
                    float rgb[3];
                    detail::sample_linear(src, u, v, rgb);
                    detail::pack_pixel(dst, x, y, rgb);
                }
            }
            return true;
        }
        if (spec_.kind == FilterKind::Epx) {
            const float eps = fp.p0;
            const int32_t max_x = static_cast<int32_t>(src.width) - 1;
            const int32_t max_y = static_cast<int32_t>(src.height) - 1;
            for (uint32_t y = 0; y < dst.height; ++y) {
                const float sy_f = (static_cast<float>(y) + 0.5f) * fp.inv_dst_h * fp.src_h;
                const int32_t cy = std::clamp(static_cast<int32_t>(std::floor(sy_f)), 0, max_y);
                const bool ry = (sy_f - static_cast<float>(cy)) >= 0.5f;
                const uint32_t ay = static_cast<uint32_t>(cy > 0 ? cy - 1 : 0);
                const uint32_t dy = static_cast<uint32_t>(cy < max_y ? cy + 1 : max_y);
                for (uint32_t x = 0; x < dst.width; ++x) {
                    const float sx_f = (static_cast<float>(x) + 0.5f) * fp.inv_dst_w * fp.src_w;
                    const int32_t cx = std::clamp(static_cast<int32_t>(std::floor(sx_f)), 0, max_x);
                    const bool rx = (sx_f - static_cast<float>(cx)) >= 0.5f;
                    const uint32_t lx = static_cast<uint32_t>(cx > 0 ? cx - 1 : 0);
                    const uint32_t rx_u = static_cast<uint32_t>(cx < max_x ? cx + 1 : max_x);
                    float P[3], A[3], B[3], C[3], D[3];
                    detail::unpack_pixel(src, static_cast<uint32_t>(cx), static_cast<uint32_t>(cy), P);
                    detail::unpack_pixel(src, static_cast<uint32_t>(cx), ay, A);
                    detail::unpack_pixel(src, rx_u, static_cast<uint32_t>(cy), B);
                    detail::unpack_pixel(src, lx, static_cast<uint32_t>(cy), C);
                    detail::unpack_pixel(src, static_cast<uint32_t>(cx), dy, D);
                    const float* H  = rx ? B : C;
                    const float* Ho = rx ? C : B;
                    const float* V  = ry ? D : A;
                    const float* Vo = ry ? A : D;
                    const bool smooth = detail::color_eq_rgb(H, V, eps) &&
                                        !detail::color_eq_rgb(H, Vo, eps) &&
                                        !detail::color_eq_rgb(V, Ho, eps);
                    detail::pack_pixel(dst, x, y, smooth ? V : P);
                }
            }
            return true;
        }
        if (spec_.kind == FilterKind::Crt) {
            const float hard = fp.p0, mask_k = fp.p1, bloom_k = fp.p2, boost = fp.p3;
            const float hi = 1.0f + mask_k;
            const float lo = 1.0f - 0.5f * mask_k;
            const int32_t max_x = static_cast<int32_t>(src.width) - 1;
            const int32_t max_y = static_cast<int32_t>(src.height) - 1;
            auto sample_row = [&](int32_t cx, uint32_t cy, float fx, float out[3]) {
                const uint32_t lx = static_cast<uint32_t>(cx > 0 ? cx - 1 : 0);
                const uint32_t mx = static_cast<uint32_t>(std::clamp(cx, 0, max_x));
                const uint32_t rx = static_cast<uint32_t>(cx < max_x ? cx + 1 : max_x);
                float cL[3], cC[3], cR[3];
                detail::unpack_pixel(src, lx, cy, cL);
                detail::unpack_pixel(src, mx, cy, cC);
                detail::unpack_pixel(src, rx, cy, cR);
                const float dL = fx + 1.0f, dC = fx, dR = fx - 1.0f;
                const float wL = std::exp2(-3.2f * dL * dL);
                const float wC = std::exp2(-3.2f * dC * dC);
                const float wR = std::exp2(-3.2f * dR * dR);
                const float inv = 1.0f / (wL + wC + wR);
                for (int k = 0; k < 3; ++k) {
                    out[k] = (cL[k] * cL[k] * wL + cC[k] * cC[k] * wC + cR[k] * cR[k] * wR) * inv;
                }
            };
            for (uint32_t y = 0; y < dst.height; ++y) {
                const float sy = (static_cast<float>(y) + 0.5f) * fp.inv_dst_h * fp.src_h;
                const int32_t cy = std::clamp(static_cast<int32_t>(std::floor(sy)), 0, max_y);
                const float fy = (sy - static_cast<float>(cy)) - 0.5f;
                const int32_t ny = fy < 0.0f ? -1 : 1;
                const uint32_t y0 = static_cast<uint32_t>(cy);
                const uint32_t y1 = static_cast<uint32_t>(std::clamp(cy + ny, 0, max_y));
                const float dy1 = fy - static_cast<float>(ny);
                const float afy = std::fabs(fy);
                for (uint32_t x = 0; x < dst.width; ++x) {
                    const float sx = (static_cast<float>(x) + 0.5f) * fp.inv_dst_w * fp.src_w;
                    const int32_t cx = std::clamp(static_cast<int32_t>(std::floor(sx)), 0, max_x);
                    const float fx = (sx - static_cast<float>(cx)) - 0.5f;
                    float row0[3], row1[3];
                    sample_row(cx, y0, fx, row0);
                    sample_row(cx, y1, fx, row1);
                    const float luma0 = row0[0] * 0.2126f + row0[1] * 0.7152f + row0[2] * 0.0722f;
                    const float luma1 = row1[0] * 0.2126f + row1[1] * 0.7152f + row1[2] * 0.0722f;
                    const float h0 = hard + (hard * 0.45f - hard) * luma0;
                    const float h1 = hard + (hard * 0.45f - hard) * luma1;
                    const float w0 = std::exp2(-h0 * fy * fy);
                    const float w1 = std::exp2(-h1 * dy1 * dy1);
                    const uint32_t triad = x % 3u;
                    const float mask[3] = {
                        triad == 0u ? hi : lo,
                        triad == 1u ? hi : lo,
                        triad == 2u ? hi : lo,
                    };
                    float out[3];
                    for (int k = 0; k < 3; ++k) {
                        const float avg = 0.5f * (row0[k] + row1[k]);
                        const float halo = row0[k] + (avg - row0[k]) * afy;
                        const float lin = (row0[k] * w0 + row1[k] * w1 + bloom_k * halo) * mask[k] * boost;
                        out[k] = std::sqrt(std::clamp(lin, 0.0f, 1.0f));
                    }
                    detail::pack_pixel(dst, x, y, out);
                }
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
    FilterSpec spec_{};
};

} // namespace media
