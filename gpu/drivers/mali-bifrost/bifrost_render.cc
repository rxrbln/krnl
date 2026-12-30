// ARM Mali-G31 (Bifrost JM v7) hardware 3D rasterization & programmable pipeline hooks
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/mali-bifrost/bifrost_internal.h"
#include "core/shader/ir.h"
#include "core/util/sw_fmt.h"
#include "core/util/sw_pipe.h"
#include "usr/usr.h"

namespace fb::bifrost {
namespace {

namespace P = gpu::pipe;
namespace S = gpu::shader;
using Result = FbDev::RasterResult;
using Vertex = gpu::sw::RasterVertex;

struct BifrostShader {
    isa::CompiledShader compiled;
    bool in_use = false;
};

constexpr uint32_t kMaxShaders = 64u;
BifrostShader g_shaders[kMaxShaders]{};

const BifrostShader* find_bifrost_shader(const P::Shader* ptr) {
    if (!ptr) return nullptr;
    for (uint32_t i = 0u; i < kMaxShaders; ++i) {
        if (g_shaders[i].in_use && reinterpret_cast<const P::Shader*>(&g_shaders[i]) == ptr) {
            return &g_shaders[i];
        }
    }
    return nullptr;
}

inline bool overlaps_mem(const P::Mem& m, uintptr_t start, uint64_t bytes) {
    return m.size && bytes && (start <= m.vram ? m.vram - start < bytes : start - m.vram < m.size);
}

inline uint8_t map_wrap(abi::PipeWrap w) {
    switch (w) {
    case abi::PipeWrap::kRepeat:         return kWrapRepeat;
    case abi::PipeWrap::kMirroredRepeat: return kWrapMirroredRepeat;
    case abi::PipeWrap::kClampToBorder:  return kWrapClampToBorder;
    default:                             return kWrapClampToEdge;
    }
}

inline uint8_t map_swz_chan(uint8_t s) {
    switch (s) {
    case abi::kPipeSwzR: return kChanR;
    case abi::kPipeSwzG: return kChanG;
    case abi::kPipeSwzB: return kChanB;
    case abi::kPipeSwzA: return kChanA;
    case abi::kPipeSwz0: return kChan0;
    case abi::kPipeSwz1: return kChan1;
    default:             return kChanR;
    }
}

inline bool unpack_texel_rgba8(abi::PipeFmt f, const uint8_t* p, uint8_t out[4]) {
    switch (f) {
    case abi::PipeFmt::kR8G8B8A8Unorm:
    case abi::PipeFmt::kR8G8B8A8Srgb:
        out[0] = p[0]; out[1] = p[1]; out[2] = p[2]; out[3] = p[3];
        return true;
    case abi::PipeFmt::kB8G8R8A8Unorm:
    case abi::PipeFmt::kB8G8R8A8Srgb:
        out[0] = p[2]; out[1] = p[1]; out[2] = p[0]; out[3] = p[3];
        return true;
    case abi::PipeFmt::kB5G6R5Unorm: {
        const uint16_t v = uint16_t(p[0] | (uint16_t(p[1]) << 8));
        const uint32_t r = (v >> 11) & 31u, g = (v >> 5) & 63u, b = v & 31u;
        out[0] = uint8_t((r << 3) | (r >> 2));
        out[1] = uint8_t((g << 2) | (g >> 4));
        out[2] = uint8_t((b << 3) | (b >> 2));
        out[3] = 255u;
        return true;
    }
    case abi::PipeFmt::kB4G4R4A4Unorm: {
        const uint16_t v = uint16_t(p[0] | (uint16_t(p[1]) << 8));
        out[0] = uint8_t(((v >> 8) & 15u) * 17u);
        out[1] = uint8_t(((v >> 4) & 15u) * 17u);
        out[2] = uint8_t((v & 15u) * 17u);
        out[3] = uint8_t(((v >> 12) & 15u) * 17u);
        return true;
    }
    case abi::PipeFmt::kB5G5R5A1Unorm: {
        const uint16_t v = uint16_t(p[0] | (uint16_t(p[1]) << 8));
        const uint32_t r = (v >> 10) & 31u, g = (v >> 5) & 31u, b = v & 31u;
        out[0] = uint8_t((r << 3) | (r >> 2));
        out[1] = uint8_t((g << 3) | (g >> 2));
        out[2] = uint8_t((b << 3) | (b >> 2));
        out[3] = (v & 0x8000u) ? 255u : 0u;
        return true;
    }
    case abi::PipeFmt::kR8Unorm:
        out[0] = p[0]; out[1] = 0u; out[2] = 0u; out[3] = 255u;
        return true;
    case abi::PipeFmt::kR8G8Unorm:
        out[0] = p[0]; out[1] = p[1]; out[2] = 0u; out[3] = 255u;
        return true;
    default:
        return false;
    }
}

// Translate a single RGB or Alpha channel blend equation to Bifrost's A + B * C fixed-function encoding.
bool translate_blend_channel(abi::PipeBlendEq eq, abi::PipeBlendFactor sf, abi::PipeBlendFactor df,
                             uint32_t& out_func) {
    using F = abi::PipeBlendFactor;
    if (eq != abi::PipeBlendEq::kAdd && eq != abi::PipeBlendEq::kSubtract &&
        eq != abi::PipeBlendEq::kReverseSubtract) {
        return false;
    }
    const bool sub = (eq == abi::PipeBlendEq::kSubtract);
    const bool rsub = (eq == abi::PipeBlendEq::kReverseSubtract);

    // Replace: SRC * 1 + DST * 0
    if (!rsub && sf == F::kOne && df == F::kZero) {
        out_func = pack_blend_func(kBlendOpASrc, false, kBlendOpBDest, false, kBlendOpCZero, false);
        return true;
    }
    // Zero: 0
    if (sf == F::kZero && df == F::kZero) {
        out_func = pack_blend_func(kBlendOpAZero, false, kBlendOpBSrc, false, kBlendOpCZero, false);
        return true;
    }
    // Keep dest: SRC * 0 + DST * 1
    if (!sub && sf == F::kZero && df == F::kOne) {
        out_func = pack_blend_func(kBlendOpADest, false, kBlendOpBSrc, false, kBlendOpCZero, false);
        return true;
    }
    // Additive: SRC * 1 + DST * 1  (or Subtract / ReverseSubtract)
    if (sf == F::kOne && df == F::kOne) {
        if (eq == abi::PipeBlendEq::kAdd) {
            out_func = pack_blend_func(kBlendOpASrc, false, kBlendOpBDest, false, kBlendOpCZero, true);
            return true;
        }
        if (sub) {
            out_func = pack_blend_func(kBlendOpASrc, false, kBlendOpBDest, true, kBlendOpCZero, true);
            return true;
        }
        if (rsub) {
            out_func = pack_blend_func(kBlendOpADest, false, kBlendOpBSrc, true, kBlendOpCZero, true);
            return true;
        }
    }
    if (eq == abi::PipeBlendEq::kAdd) {
        // Standard alpha blend: SRC * Sa + DST * (1 - Sa) = DST + (SRC - DST) * Sa
        if (sf == F::kSrcAlpha && df == F::kOneMinusSrcAlpha) {
            out_func = pack_blend_func(kBlendOpADest, false, kBlendOpBSrcMinusDest, false, kBlendOpCSrcAlpha, false);
            return true;
        }
        // Inverse alpha blend: SRC * (1 - Sa) + DST * Sa = SRC - (SRC - DST) * Sa
        if (sf == F::kOneMinusSrcAlpha && df == F::kSrcAlpha) {
            out_func = pack_blend_func(kBlendOpASrc, false, kBlendOpBSrcMinusDest, true, kBlendOpCSrcAlpha, false);
            return true;
        }
        // Premultiplied alpha: SRC * 1 + DST * (1 - Sa)
        if (sf == F::kOne && df == F::kOneMinusSrcAlpha) {
            out_func = pack_blend_func(kBlendOpASrc, false, kBlendOpBDest, false, kBlendOpCSrcAlpha, true);
            return true;
        }
        // Additive alpha: SRC * Sa + DST * 1 = DST + SRC * Sa
        if (sf == F::kSrcAlpha && df == F::kOne) {
            out_func = pack_blend_func(kBlendOpADest, false, kBlendOpBSrc, false, kBlendOpCSrcAlpha, false);
            return true;
        }
        // Dest alpha blend: SRC * Da + DST * (1 - Da)
        if (sf == F::kDstAlpha && df == F::kOneMinusDstAlpha) {
            out_func = pack_blend_func(kBlendOpADest, false, kBlendOpBSrcMinusDest, false, kBlendOpCDestAlpha, false);
            return true;
        }
        // Multiplicative: SRC * DST + DST * 0
        if (sf == F::kDstColor && df == F::kZero) {
            out_func = pack_blend_func(kBlendOpAZero, false, kBlendOpBSrc, false, kBlendOpCDest, false);
            return true;
        }
        if (sf == F::kZero && df == F::kSrcColor) {
            out_func = pack_blend_func(kBlendOpAZero, false, kBlendOpBDest, false, kBlendOpCSrc, false);
            return true;
        }
        // Constant alpha blend: SRC * Ca + DST * (1 - Ca)
        if (sf == F::kConstAlpha && df == F::kOneMinusConstAlpha) {
            out_func = pack_blend_func(kBlendOpADest, false, kBlendOpBSrcMinusDest, false, kBlendOpCConstant, false);
            return true;
        }
    }
    return false;
}

bool translate_blend(const P::Blend& b, const float blend_color[4], BlendConfig& out) {
    if (b.logic || b.dual_source()) return false;
    out = BlendConfig{};
    out.color_mask = b.color_mask & 0xFu;
    out.num_comps = 4u;
    out.rt_index = 0u;
    out.internal_mem_fmt = pack_pixel_format(kFmtRgba8Tb, kCompOrderRgba, false);
    out.reg_fmt = kRegFileFmtF32;

    if (!b.enable) {
        out.enable = true;
        out.load_dest = (out.color_mask != 0xFu);
        out.mode = (out.color_mask == 0xFu) ? kBlendModeOpaque : kBlendModeFixedFunction;
        out.rgb_func = pack_blend_func(kBlendOpASrc, false, kBlendOpBDest, false, kBlendOpCZero, false);
        out.alpha_func = out.rgb_func;
        return true;
    }

    uint32_t rgb = 0u, alpha = 0u;
    if (!translate_blend_channel(b.eq_rgb, b.src_rgb, b.dst_rgb, rgb)) return false;
    if (!translate_blend_channel(b.eq_a, b.src_a, b.dst_a, alpha)) return false;

    float ca = blend_color[3];
    if (ca < 0.0f) ca = 0.0f;
    if (ca > 1.0f) ca = 1.0f;
    out.enable = true;
    out.load_dest = true;
    out.mode = kBlendModeFixedFunction;
    out.constant_u16 = static_cast<uint16_t>(ca * 65535.0f + 0.5f);
    out.rgb_func = rgb;
    out.alpha_func = alpha;
    return true;
}

struct PendingPass {
    bool active = false;
    P::Surface color{};
    P::Surface zs{};
    P::Rect box{};
    abi::PipeCompare depth_func = abi::PipeCompare::kAlways;
    bool depth_write = false;
    BlendConfig blend{};
    isa::CompiledShader shader{};
    uint32_t push_uniforms[128]{};
    uint32_t push_uniform_words = 0u;
    // Bound 2D textures for this pass
    struct TexSlot {
        P::Texture tex{};
        P::Sampler samp{};
        bool bound = false;
    } tex[8]{};
    uint32_t tex_count = 0u;
    gpu::sw::RasterBatch batch{};
};

PendingPass g_pass{};

// Compile or reuse a shader for a draw state.
bool resolve_fs(const P::State& st, isa::CompiledShader& out) {
    if (const auto* sh = find_bifrost_shader(st.fs)) {
        if (sh->compiled.is_fragment && !sh->compiled.code.empty()) {
            out.code.clear();
            if (!out.code.append(sh->compiled.code.data(), sh->compiled.code.size())) return false;
            out.crc32 = sh->compiled.crc32;
            out.is_fragment = true;
            out.varying_count = sh->compiled.varying_count;
            for (unsigned i = 0; i < 8u; ++i) {
                out.varying_inputs[i] = sh->compiled.varying_inputs[i];
                out.varying_flat[i] = sh->compiled.varying_flat[i];
            }
            out.texture_count = sh->compiled.texture_count;
            out.sampler_count = sh->compiled.sampler_count;
            for (unsigned i = 0; i < 8u; ++i) out.tex_units[i] = sh->compiled.tex_units[i];
            out.push_uniform_words = sh->compiled.push_uniform_words;
            out.uniform_count = sh->compiled.uniform_count;
            for (unsigned i = 0; i < sh->compiled.uniform_count; ++i) out.uniforms[i] = sh->compiled.uniforms[i];
            out.uses_discard = sh->compiled.uses_discard;
            out.preload_coverage = sh->compiled.preload_coverage;
            out.preload_sample_id = sh->compiled.preload_sample_id;
            out.preload_frag_pos = sh->compiled.preload_frag_pos;
            out.max_reg_used = sh->compiled.max_reg_used;
            return true;
        }
    }
    if (!st.fs_ir) return false;
    return isa::compile_shader(*st.fs_ir, out);
}

bool upload_pass_textures(const PendingPass& pass, uint32_t& out_tex_count) {
    out_tex_count = pass.tex_count;
    if (!pass.tex_count) return true;

    auto* tex_descs  = reinterpret_cast<TextureDesc*>(g_gpu.dma_va + kOffTextures);
    auto* samp_descs = reinterpret_cast<SamplerDesc*>(g_gpu.dma_va + kOffSamplers);
    auto* surf_descs = reinterpret_cast<SurfaceWithStrideDesc*>(g_gpu.dma_va + kOffSurfaces);

    uint32_t stage_off = 0u;
    for (uint32_t i = 0u; i < pass.tex_count; ++i) {
        const auto& slot = pass.tex[i];
        const auto& t = slot.tex;
        const auto& s = slot.samp;
        if (!slot.bound || t.target != abi::PipeTexTarget::k2D || !t.width || !t.height ||
            t.driver_layout || t.driver_zs || t.samples != 1u || !t.mem.vram) {
            return false;
        }
        const uint32_t row_bytes = t.width * 4u;
        const uint32_t pitch = (row_bytes + 63u) & ~63u;
        const uint32_t bytes = pitch * t.height;
        stage_off = (stage_off + 63u) & ~63u;
        if (stage_off + bytes > kStageTexBytes) return false;

        const uint8_t* src_base = reinterpret_cast<const uint8_t*>(static_cast<uintptr_t>(t.mem.vram));
        const uint32_t src_pitch = P::linear_pitch(t, t.base_level);
        const uint64_t src_off = P::linear_offset(t, t.base_level, t.first_layer);
        const auto& fi = P::fmt_info(t.fmt);
        if (fi.compressed || !fi.bytes) return false;
        if (src_off + uint64_t(t.height - 1u) * src_pitch + uint64_t(t.width) * fi.bytes > t.mem.size) {
            return false;
        }

        uint8_t* dst = g_gpu.stage_va + kStageTexOff + stage_off;
        for (uint32_t y = 0u; y < t.height; ++y) {
            const uint8_t* srow = src_base + src_off + uint64_t(y) * src_pitch;
            uint8_t* drow = dst + uint64_t(y) * pitch;
            for (uint32_t x = 0u; x < t.width; ++x) {
                uint8_t rgba[4]{};
                if (!unpack_texel_rgba8(t.fmt, srow + uint64_t(x) * fi.bytes, rgba)) return false;
                drow[x * 4u + 0u] = rgba[0];
                drow[x * 4u + 1u] = rgba[1];
                drow[x * 4u + 2u] = rgba[2];
                drow[x * 4u + 3u] = rgba[3];
            }
        }

        const uint64_t tex_va = g_gpu.stage_pa + kStageTexOff + stage_off;
        const uint64_t surf_va = g_gpu.dma_pa + kOffSurfaces + uint64_t(i) * sizeof(SurfaceWithStrideDesc);
        pack_surface_with_stride(surf_descs[i], tex_va, static_cast<int32_t>(pitch), 0);

        const uint32_t swz = pack_swizzle(map_swz_chan(t.swizzle[0]), map_swz_chan(t.swizzle[1]),
                                          map_swz_chan(t.swizzle[2]), map_swz_chan(t.swizzle[3]));
        const uint32_t pfmt = pack_pixel_format(kFmtRgba8Unorm, kCompOrderRgba, fi.srgb);
        pack_texture(tex_descs[i], t.width, t.height, pfmt, swz, surf_va, kTexLayoutLinear, 1u, false);

        const bool min_n = (s.min == abi::PipeFilter::kNearest);
        const bool mag_n = (s.mag == abi::PipeFilter::kNearest);
        pack_sampler(samp_descs[i], map_wrap(s.wrap[0]), map_wrap(s.wrap[1]),
                     min_n, mag_n, kMipmapNone, !s.unnormalized);

        stage_off += bytes;
    }
    return true;
}

void copy_surface_window(const P::Surface& surf, uint8_t* dma_buf, const P::Rect& r, uint32_t pitch, bool store) {
    const uint32_t row_bytes = r.w * 4u;
    for (uint32_t y = 0u; y < r.h; ++y) {
        uint8_t* host = raster32::at(surf, r.x, r.y + y);
        uint8_t* dev  = dma_buf + uint64_t(y) * pitch;
        if (store) __builtin_memcpy(host, dev, row_bytes);
        else       __builtin_memcpy(dev, host, row_bytes);
    }
}

bool execute_pass() {
    if (!g_pass.active || g_pass.batch.vertices.empty()) {
        g_pass.active = false;
        g_pass.batch.vertices.clear();
        return true;
    }
    if (!g_gpu.ready || !g_gpu.ensure_staging_pool(g_tables)) {
        g_pass.active = false;
        g_pass.batch.vertices.clear();
        return false;
    }

    const auto& c = g_pass.color;
    const auto& zs = g_pass.zs;
    const bool has_z = zs.valid();
    const bool bgra = (c.fmt == abi::PipeFmt::kB8G8R8A8Unorm);

    // 1. Upload compiled Bifrost fragment shader binary and push uniforms
    const size_t shader_bytes = g_pass.shader.code.size() * sizeof(isa::Quadword);
    if (!shader_bytes || shader_bytes > 28u * 1024u) {
        g_pass.active = false;
        g_pass.batch.vertices.clear();
        return false;
    }
    __builtin_memcpy(g_gpu.dma_va + kOffShaderBin, g_pass.shader.code.data(), shader_bytes);
    if (g_pass.push_uniform_words) {
        for (uint32_t i = 0u; i < g_pass.push_uniform_words; ++i) {
            abi::wr_le32(g_gpu.dma_va + kOffPushUniform + i * 4u, g_pass.push_uniforms[i]);
        }
    }

    // 2. Upload bound 2D textures & samplers
    uint32_t tex_count = 0u;
    if (!upload_pass_textures(g_pass, tex_count)) {
        g_pass.active = false;
        g_pass.batch.vertices.clear();
        return false;
    }

    // 3. Pack Renderer State Descriptor + Blend Descriptor (contiguous at kOffRsd / kOffBlend)
    auto* rsd   = reinterpret_cast<RendererStateDesc*>(g_gpu.dma_va + kOffRsd);
    auto* blend = reinterpret_cast<BlendDesc*>(g_gpu.dma_va + kOffBlend);
    RsdConfig rsd_cfg{};
    rsd_cfg.shader_va = g_gpu.dma_pa + kOffShaderBin;
    rsd_cfg.sampler_count = static_cast<uint16_t>(tex_count);
    rsd_cfg.texture_count = static_cast<uint16_t>(tex_count);
    rsd_cfg.varying_count = g_pass.shader.varying_count;
    rsd_cfg.reg_alloc = (g_pass.shader.max_reg_used <= 16u) ? kRegAlloc32 : kRegAlloc64;
    rsd_cfg.depth_source = kDepthSourceFixedFunction;
    rsd_cfg.pixel_kill = g_pass.shader.uses_discard ? kPixelKillForceLate : kPixelKillForceEarly;
    rsd_cfg.zs_update = g_pass.shader.uses_discard ? kPixelKillForceLate : kPixelKillForceEarly;
    rsd_cfg.depth_func = has_z ? static_cast<uint8_t>(g_pass.depth_func) : kFuncAlways;
    rsd_cfg.depth_write = has_z && g_pass.depth_write;
    rsd_cfg.is_fragment = true;
    rsd_cfg.preload_coverage = g_pass.shader.preload_coverage;
    rsd_cfg.preload_sample_id = g_pass.shader.preload_sample_id;
    rsd_cfg.preload_frag_pos = g_pass.shader.preload_frag_pos;
    pack_rsd(*rsd, rsd_cfg);
    pack_blend(*blend, g_pass.blend);

    // 4. Pack per-vertex varying buffers (once per pass — varyings are screen-independent)
    const uint32_t vcount = static_cast<uint32_t>(g_pass.batch.vertices.size());
    const uint32_t nvars = g_pass.shader.varying_count;
    const uint32_t pos_bytes = ((vcount * 16u) + 63u) & ~63u;
    const uint32_t var_stride = nvars ? (nvars * 16u) : 16u;
    const uint32_t var_bytes = ((vcount * var_stride) + 63u) & ~63u;
    if (pos_bytes + var_bytes > 256u * 1024u) {
        g_pass.active = false;
        g_pass.batch.vertices.clear();
        return false;
    }

    auto* var_buf_descs = reinterpret_cast<AttributeBufferDesc*>(g_gpu.dma_va + kOffVarBufs);
    auto* var_descs     = reinterpret_cast<AttributeDesc*>(g_gpu.dma_va + kOffVars);
    const uint64_t var_data_va = g_gpu.stage_pa + kStageVertOff + pos_bytes;
    uint8_t* var_data_cpu = g_gpu.stage_va + kStageVertOff + pos_bytes;

    if (nvars) {
        for (uint32_t i = 0u; i < vcount; ++i) {
            const Vertex& v = g_pass.batch.vertices[i];
            uint8_t* dst = var_data_cpu + uint64_t(i) * var_stride;
            for (uint32_t k = 0u; k < 4u; ++k) abi::wr_le32(dst + k * 4u, f32_bits(v.value[k]));
            for (uint32_t vi = 1u; vi < nvars; ++vi) {
                const float* ex = g_pass.batch.extra.data() + (i * (nvars - 1u) + (vi - 1u)) * 4u;
                for (uint32_t k = 0u; k < 4u; ++k) abi::wr_le32(dst + vi * 16u + k * 4u, f32_bits(ex[k]));
            }
        }
        pack_attribute_buffer(var_buf_descs[0], var_data_va, var_stride, vcount * var_stride);
        const uint32_t vfmt = pack_pixel_format(kFmtRgba32f, kCompOrderRgba, false);
        for (uint32_t vi = 0u; vi < nvars; ++vi) {
            pack_attribute(var_descs[vi], 0u, vfmt, static_cast<int32_t>(vi * 16u), true);
        }
    }

    // 5. Render each 256x256 window covering g_pass.box
    const P::Rect& area = g_pass.box;
    bool ok = true;
    for (uint32_t wy = 0u; wy < area.h && ok; wy += kRenderWindow) {
        for (uint32_t wx = 0u; wx < area.w && ok; wx += kRenderWindow) {
            const P::Rect r{
                area.x + wx, area.y + wy,
                (area.w - wx < kRenderWindow) ? (area.w - wx) : kRenderWindow,
                (area.h - wy < kRenderWindow) ? (area.h - wy) : kRenderWindow,
            };
            const uint32_t win_w = (r.w + 15u) & ~15u;
            const uint32_t win_h = (r.h + 15u) & ~15u;
            const uint32_t win_pitch = win_w * 4u;
            const uint32_t tile_w = win_w / 16u;
            const uint32_t tile_h = win_h / 16u;

            // Upload window-local positions (x - r.x, y - r.y, z, w = 1/inv_w)
            uint8_t* pos_cpu = g_gpu.stage_va + kStageVertOff;
            for (uint32_t i = 0u; i < vcount; ++i) {
                const Vertex& v = g_pass.batch.vertices[i];
                const float w_clip = (v.inv_w != 0.0f) ? (1.0f / v.inv_w) : 1.0f;
                abi::wr_le32(pos_cpu + i * 16u + 0u,  f32_bits(v.x - float(r.x)));
                abi::wr_le32(pos_cpu + i * 16u + 4u,  f32_bits(v.y - float(r.y)));
                abi::wr_le32(pos_cpu + i * 16u + 8u,  f32_bits(v.z));
                abi::wr_le32(pos_cpu + i * 16u + 12u, f32_bits(w_clip));
            }

            // Copy existing host color/depth into staging window
            copy_surface_window(c, g_gpu.stage_va + kStageColorOff, r, win_pitch, false);
            if (has_z) {
                copy_surface_window(zs, g_gpu.stage_va + kStageDepthOff, r, win_pitch, false);
            }

            // Zero polygon list header for this window
            __builtin_memset(g_gpu.dma_va + kOffPolyList, 0, 512u);

            // Pack Tiler Heap + Tiler Context
            auto* theap = reinterpret_cast<TilerHeapDesc*>(g_gpu.dma_va + kOffTilerHeap);
            auto* tctx  = reinterpret_cast<TilerContextDesc*>(g_gpu.dma_va + kOffTilerCtx);
            pack_tiler_heap(*theap, g_gpu.dma_pa + kOffTilerHeapBuf, kTilerHeapBytes);
            pack_tiler_context(*tctx, g_gpu.dma_pa + kOffPolyList, g_gpu.dma_pa + kOffTilerHeap,
                               win_w, win_h);

            // Pack Viewport (clipped to r)
            auto* vp = reinterpret_cast<ViewportDesc*>(g_gpu.dma_va + kOffViewport);
            pack_viewport(*vp, 0.0f, 0.0f, float(r.w), float(r.h), 0.0f, 1.0f,
                          0u, 0u, static_cast<uint16_t>(r.w - 1u), static_cast<uint16_t>(r.h - 1u));

            // Pack Tiler Job (JS1) with DCD
            auto* tjob = reinterpret_cast<TilerJob*>(g_gpu.dma_va + kOffTilerJob);
            TilerJobConfig tc{};
            tc.index = 1u;
            tc.draw_mode = kDrawModeTriangles;
            tc.index_type = kIndexTypeNone;
            tc.index_count = vcount;
            tc.tiler_ctx_va = g_gpu.dma_pa + kOffTilerCtx;
            tc.draw.four_comps_per_vertex = true;
            tc.draw.position_va = g_gpu.stage_pa + kStageVertOff;
            tc.draw.state_va = g_gpu.dma_pa + kOffRsd;
            tc.draw.viewport_va = g_gpu.dma_pa + kOffViewport;
            if (nvars) {
                tc.draw.varying_bufs_va = g_gpu.dma_pa + kOffVarBufs;
                tc.draw.varyings_va = g_gpu.dma_pa + kOffVars;
            }
            if (tex_count) {
                tc.draw.textures_va = g_gpu.dma_pa + kOffTextures;
                tc.draw.samplers_va = g_gpu.dma_pa + kOffSamplers;
            }
            if (g_pass.push_uniform_words) {
                tc.draw.push_uniforms_va = g_gpu.dma_pa + kOffPushUniform;
            }
            pack_tiler_job(*tjob, tc);

            // Submit Tiler Job on JS1
            if (!g_gpu.submit_job_sync(1u, g_gpu.dma_pa + kOffTilerJob)) {
                ok = false;
                break;
            }

            // Pack MFBD + optional ZS CRC Extension + RTD + Fragment Job (JS0)
            auto* mfbd = reinterpret_cast<MfbdDescriptor*>(g_gpu.dma_va + kOffMfbd);
            auto* fjob = reinterpret_cast<FragmentJob*>(g_gpu.dma_va + kOffFragJob);

            MfbdConfig fb_cfg{};
            fb_cfg.width = win_w;
            fb_cfg.height = win_h;
            fb_cfg.bound_min_x = 0u;
            fb_cfg.bound_min_y = 0u;
            fb_cfg.bound_max_x = r.w - 1u;
            fb_cfg.bound_max_y = r.h - 1u;
            fb_cfg.rt_count = 1u;
            fb_cfg.tile_size_px = 256u;
            fb_cfg.color_buf_alloc = 1024u;
            fb_cfg.sample_locations_va = g_gpu.dma_pa + kOffSampleLocs;
            fb_cfg.tiler_va = g_gpu.dma_pa + kOffTilerCtx;
            fb_cfg.has_zs_crc = has_z;
            fb_cfg.z_write_en = has_z && g_pass.depth_write;
            fb_cfg.z_preload_en = has_z;
            fb_cfg.z_internal_fmt = kZInternalD24;
            pack_mfbd(*mfbd, fb_cfg);

            RenderTargetDescriptor* rtd = nullptr;
            if (has_z) {
                auto* zs_ext = reinterpret_cast<ZsCrcExtensionDesc*>(g_gpu.dma_va + kOffZsOrRt0);
                pack_zs_target(*zs_ext, g_gpu.stage_pa + kStageDepthOff, win_pitch, kZsFmtD24S8, false);
                rtd = reinterpret_cast<RenderTargetDescriptor*>(g_gpu.dma_va + kOffRt0WithZs);
            } else {
                rtd = reinterpret_cast<RenderTargetDescriptor*>(g_gpu.dma_va + kOffZsOrRt0);
            }

            RtConfig rt_cfg{};
            rt_cfg.base_va = g_gpu.stage_pa + kStageColorOff;
            rt_cfg.row_stride = win_pitch;
            rt_cfg.swizzle = bgra ? kSwizzleBgra : kSwizzleRgba;
            rt_cfg.internal_fmt = kInternalFmtR8G8B8A8;
            rt_cfg.writeback_fmt = kColorFmtR8G8B8A8;
            rt_cfg.block_fmt = kBlockFormatLinear;
            rt_cfg.write_enable = true;
            rt_cfg.clean_tile_write = false;
            pack_render_target(*rtd, rt_cfg);

            pack_fragment_job(*fjob, 2u, 0u, 0u, tile_w - 1u, tile_h - 1u,
                              pack_fbd_pointer(g_gpu.dma_pa + kOffMfbd, 1u, has_z));

            // Submit Fragment Job on JS0
            if (!g_gpu.submit_job_sync(0u, g_gpu.dma_pa + kOffFragJob)) {
                ok = false;
                break;
            }
            dma_barrier();

            // Copy rendered pixels (and depth if written) back to host surface
            copy_surface_window(c, g_gpu.stage_va + kStageColorOff, r, win_pitch, true);
            if (has_z && g_pass.depth_write) {
                copy_surface_window(zs, g_gpu.stage_va + kStageDepthOff, r, win_pitch, true);
            }
        }
    }

    if (ok) ++g_gpu.draws_done;
    g_pass.active = false;
    g_pass.batch.vertices.clear();
    g_pass.batch.extra.clear();
    return ok;
}

// ============================================================================
// FbDev Programmable Pipe, Compute & Raster Hooks
// ============================================================================

inline bool map_draw_mode(abi::PipePrim prim, uint8_t& out) {
    switch (prim) {
    case abi::PipePrim::kPoints:        out = kDrawModePoints; return true;
    case abi::PipePrim::kLines:         out = kDrawModeLines; return true;
    case abi::PipePrim::kLineStrip:     out = kDrawModeLineStrip; return true;
    case abi::PipePrim::kLineLoop:      out = kDrawModeLineLoop; return true;
    case abi::PipePrim::kTriangles:     out = kDrawModeTriangles; return true;
    case abi::PipePrim::kTriangleStrip: out = kDrawModeTriangleStrip; return true;
    case abi::PipePrim::kTriangleFan:   out = kDrawModeTriangleFan; return true;
    default:                            return false;
    }
}

inline uint32_t map_attrib_fmt(abi::PipeFmt f) {
    switch (f) {
    case abi::PipeFmt::kR32Float:          return pack_pixel_format(kFmtR32f, kCompOrderRgba, false);
    case abi::PipeFmt::kR32G32Float:       return pack_pixel_format(kFmtRg32f, kCompOrderRgba, false);
    case abi::PipeFmt::kR32G32B32Float:    return pack_pixel_format(kFmtRgb32f, kCompOrderRgba, false);
    case abi::PipeFmt::kR32G32B32A32Float: return pack_pixel_format(kFmtRgba32f, kCompOrderRgba, false);
    case abi::PipeFmt::kR8G8B8A8Unorm:     return pack_pixel_format(kFmtRgba8Unorm, kCompOrderRgba, false);
    case abi::PipeFmt::kB8G8R8A8Unorm:     return pack_pixel_format(kFmtRgba8Unorm, kCompOrderBgra, false);
    default:                               return pack_pixel_format(kFmtRgba32f, kCompOrderRgba, false);
    }
}

inline bool map_tex_pixel_fmt(abi::PipeFmt f, uint32_t& pix_fmt, uint32_t& swz, uint32_t& bpp) {
    switch (f) {
    case abi::PipeFmt::kR8G8B8A8Unorm:
        pix_fmt = pack_pixel_format(kFmtRgba8Unorm, kCompOrderRgba, false); swz = kSwizzleRgba; bpp = 4u; return true;
    case abi::PipeFmt::kB8G8R8A8Unorm:
        pix_fmt = pack_pixel_format(kFmtRgba8Unorm, kCompOrderRgba, false); swz = kSwizzleBgra; bpp = 4u; return true;
    case abi::PipeFmt::kR8G8B8A8Srgb:
        pix_fmt = pack_pixel_format(kFmtRgba8Unorm, kCompOrderRgba, true);  swz = kSwizzleRgba; bpp = 4u; return true;
    case abi::PipeFmt::kB8G8R8A8Srgb:
        pix_fmt = pack_pixel_format(kFmtRgba8Unorm, kCompOrderRgba, true);  swz = kSwizzleBgra; bpp = 4u; return true;
    case abi::PipeFmt::kB5G6R5Unorm:
        pix_fmt = pack_pixel_format(kFmtRgb565, kCompOrderBgr1, false);     swz = kSwizzleRgba; bpp = 2u; return true;
    case abi::PipeFmt::kB4G4R4A4Unorm:
        pix_fmt = pack_pixel_format(kFmtRgba4Unorm, kCompOrderBgra, false); swz = kSwizzleRgba; bpp = 2u; return true;
    case abi::PipeFmt::kB5G5R5A1Unorm:
        pix_fmt = pack_pixel_format(kFmtRgb5A1, kCompOrderBgra, false);     swz = kSwizzleRgba; bpp = 2u; return true;
    case abi::PipeFmt::kR8Unorm:
        pix_fmt = pack_pixel_format(kFmtR8Unorm, kCompOrderRgb1, false);    swz = kSwizzleRgba; bpp = 1u; return true;
    case abi::PipeFmt::kR8G8Unorm:
        pix_fmt = pack_pixel_format(kFmtRg8Unorm, kCompOrderRgb1, false);   swz = kSwizzleRgba; bpp = 2u; return true;
    default:
        return false;
    }
}

bool bifrost_sys_take(FbDev* self, uint64_t bytes, uint64_t& off, uint8_t*& cpu) {
    if (!g_gpu.ready || !bytes || (self->sys_limit && (bytes > self->sys_limit || self->sys_used > self->sys_limit - bytes)))
        return false;
    uint64_t sz = 0;
    if (!g_gpu.sys_take(g_tables, bytes, off, cpu, sz)) return false;
    self->sys_used += sz;
    return true;
}

void bifrost_sys_give(FbDev* self, uint64_t off) {
    const uint64_t sz = g_gpu.sys_give(off);
    self->sys_used -= (sz <= self->sys_used) ? sz : self->sys_used;
}

uint8_t* bifrost_sys_cpu(const FbDev*, uint64_t off, uint64_t bytes) {
    return g_gpu.resolve_cpu(off, bytes);
}

bool bifrost_pipe_write(FbDev*, uint64_t dst, const void* data, uint32_t bytes) {
    uint8_t* p = g_gpu.resolve_cpu(dst, bytes);
    if (!p) return false;
    if (bytes) __builtin_memcpy(p, data, bytes);
    return true;
}

bool bifrost_pipe_copy(FbDev*, uint64_t dst, uint64_t src, uint64_t bytes) {
    uint8_t* to = g_gpu.resolve_cpu(dst, bytes);
    uint8_t* from = g_gpu.resolve_cpu(src, bytes);
    if (!to || !from) return false;
    if (bytes) __builtin_memmove(to, from, bytes);
    return true;
}

bool collect_push_uniforms(const P::State& st, uint32_t stage, const isa::CompiledShader& sh, uint32_t out_u[128]) {
    for (uint8_t i = 0u; i < sh.uniform_count; ++i) {
        const auto& u = sh.uniforms[i];
        if (u.buf >= P::kMaxCbufs || u.push_word >= 128u) return false;
        const auto& cb = st.cb[stage][u.buf];
        const uint8_t* base = cb.cpu ? cb.cpu : g_gpu.resolve_cpu(cb.mem.vram, uint64_t(u.word_off) * 4u + 4u);
        const uint64_t sz = cb.cpu ? cb.bytes : cb.mem.size;
        if (!base || uint64_t(u.word_off) * 4u + 4u > sz) return false;
        out_u[u.push_word] = abi::rd_le32(base + uint64_t(u.word_off) * 4u);
    }
    return true;
}

void bifrost_pipe_caps(FbDev*, abi::PipeCaps& c) {
    c = {};
    c.level = static_cast<uint32_t>(abi::PipeLevel::kSm4);
    c.hw_level = c.level;
    c.features = abi::kPipeFeatHw | abi::kPipeFeatVertexHw | abi::kPipeFeatCompute |
                 abi::kPipeFeatFallback | abi::kPipeFeatSrgb | abi::kPipeFeatDepthClamp |
                 abi::kPipeFeatNpot;
    c.max_tex_size = 2048u;
    c.max_tex3d_size = 0u;
    c.max_cube_size = 0u;
    c.max_layers = 1u;
    c.max_fs_units = 8u;
    c.max_vs_units = 8u;
    c.max_targets = 1u;
    c.max_attribs = 16u;
    c.max_varyings = 8u;
    c.max_cbuf_vec4s = 32u;
    c.max_vs_insts = 0u;
    c.max_fs_insts = 0u;
    c.max_temps = 12u;
    c.max_point_size = f32_bits(64.0f);
    c.max_line_width = f32_bits(16.0f);
    c.sample_counts = 1u;
    c.max_cs_threads = 256u;
    c.max_cs_size_x = 256u;
    c.max_cs_size_y = 256u;
    c.max_cs_size_z = 64u;
    c.max_cs_shared = 16384u;
    c.max_cs_storage_bufs = 8u;
    c.max_cs_images = 0u;
}

uint32_t bifrost_fmt_caps(FbDev*, abi::PipeFmt f) {
    uint32_t c = P::fmt_is_vertex(f) ? abi::kFmtCapVertex : 0u;
    switch (f) {
    case abi::PipeFmt::kB8G8R8A8Unorm:
    case abi::PipeFmt::kR8G8B8A8Unorm:
        return c | abi::kFmtCapRender | abi::kFmtCapBlend | abi::kFmtCapFilter;
    case abi::PipeFmt::kZ24UnormS8Uint:
        return c | abi::kFmtCapRender;
    case abi::PipeFmt::kB5G6R5Unorm:
    case abi::PipeFmt::kB4G4R4A4Unorm:
    case abi::PipeFmt::kB5G5R5A1Unorm:
    case abi::PipeFmt::kR8Unorm:
    case abi::PipeFmt::kR8G8Unorm:
    case abi::PipeFmt::kB8G8R8A8Srgb:
    case abi::PipeFmt::kR8G8B8A8Srgb:
        return c | abi::kFmtCapFilter;
    default:
        return c;
    }
}

P::Shader* bifrost_shader_create(FbDev*, const S::Module& ir) {
    uint32_t slot = kMaxShaders;
    for (uint32_t i = 0u; i < kMaxShaders; ++i) {
        if (!g_shaders[i].in_use) { slot = i; break; }
    }
    if (slot == kMaxShaders) return nullptr;
    if (!isa::compile_shader(ir, g_shaders[slot].compiled)) {
        g_shaders[slot].compiled.code.clear();
        return nullptr;
    }
    g_shaders[slot].in_use = true;
    return reinterpret_cast<P::Shader*>(&g_shaders[slot]);
}

void bifrost_shader_destroy(FbDev*, P::Shader* ptr) {
    if (!ptr) return;
    for (uint32_t i = 0u; i < kMaxShaders; ++i) {
        if (g_shaders[i].in_use && reinterpret_cast<P::Shader*>(&g_shaders[i]) == ptr) {
            g_shaders[i].compiled.code.clear();
            g_shaders[i].in_use = false;
            return;
        }
    }
}

Result bifrost_pipe_raster(FbDev*, const P::State& st, const P::Draw& draw) {
    if (!g_gpu.ready) return Result::kDeclined;
    if (st.ncolor != 1u || !raster32::valid_surface(st.color[0])) return Result::kDeclined;
    const auto& c = st.color[0];
    if (c.fmt != abi::PipeFmt::kB8G8R8A8Unorm && c.fmt != abi::PipeFmt::kR8G8B8A8Unorm) {
        return Result::kDeclined;
    }
    if (st.ds.stencil || st.ds.bounds) return Result::kDeclined;
    const bool has_z = st.ds.depth_test && st.zs.valid();
    if (has_z && (!raster32::valid_surface(st.zs) || st.zs.fmt != abi::PipeFmt::kZ24UnormS8Uint ||
                  st.zs.width != c.width || st.zs.height != c.height)) {
        return Result::kDeclined;
    }

    BlendConfig bcfg{};
    if (!translate_blend(st.blend[0], st.blend_color, bcfg)) return Result::kDeclined;

    isa::CompiledShader fs;
    if (!resolve_fs(st, fs)) return Result::kDeclined;
    if (fs.varying_count > gpu::sw::kMaxRasterInputs) return Result::kDeclined;

    // Validate & collect push uniforms
    uint32_t uniforms[128]{};
    for (uint8_t i = 0u; i < fs.uniform_count; ++i) {
        const auto& u = fs.uniforms[i];
        if (u.buf >= P::kMaxCbufs || u.push_word >= 128u) return Result::kDeclined;
        const auto& cb = st.cb[P::kStageFs][u.buf];
        const auto* base = cb.cpu ? cb.cpu : gpu::sw::mem_at(static_cast<const uint8_t*>(nullptr), cb.mem.vram);
        const uint64_t sz = cb.cpu || (cb.bytes && cb.bytes < cb.mem.size) ? cb.bytes : cb.mem.size;
        if (!base || uint64_t(u.word_off) * 4u + 4u > sz) return Result::kDeclined;
        uniforms[u.push_word] = abi::rd_le32(base + uint64_t(u.word_off) * 4u);
    }

    // Validate bound textures
    PendingPass::TexSlot tex_slots[8]{};
    for (uint8_t i = 0u; i < fs.texture_count; ++i) {
        const uint8_t unit = fs.tex_units[i];
        if (unit >= P::kMaxUnits || !st.tex[P::kStageFs][unit].bound()) return Result::kDeclined;
        const auto& tb = st.tex[P::kStageFs][unit];
        if (tb.tex.target != abi::PipeTexTarget::k2D || tb.tex.driver_layout || tb.tex.driver_zs ||
            tb.tex.samples != 1u || tb.tex.width > 256u || tb.tex.height > 256u) {
            return Result::kDeclined;
        }
        tex_slots[i] = {tb.tex, tb.samp, true};
    }

    // Flush any pending pass first
    if (g_pass.active && !execute_pass()) return Result::kFailed;

    // Run shared vertex T&L -> screen-space clipped triangles
    gpu::sw::RasterBatch batch;
    batch.limit = kMaxBatchVerts;
    if (fs.varying_count > 0u) {
        batch.input = fs.varying_inputs[0];
        if (fs.varying_count > 1u) {
            batch.ninputs = fs.varying_count;
            for (uint32_t i = 0u; i < fs.varying_count; ++i) {
                const uint8_t idx = fs.varying_inputs[i];
                batch.inputs[i] = {idx, idx, fs.varying_flat[i], false};
            }
        }
    }
    P::Rect box{};
    P::State sw_st = st;
    if (find_bifrost_shader(sw_st.fs)) sw_st.fs = nullptr;
    if (find_bifrost_shader(sw_st.vs)) sw_st.vs = nullptr;
    if (!gpu::sw::prepare_triangles(sw_st, draw, batch) || !raster32::bounds(batch, box) ||
        box.x + box.w > c.width || box.y + box.h > c.height) {
        return Result::kDeclined;
    }

    g_pass.active = true;
    g_pass.color = c;
    g_pass.zs = has_z ? st.zs : P::Surface{};
    g_pass.box = box;
    g_pass.depth_func = has_z ? st.ds.depth_func : abi::PipeCompare::kAlways;
    g_pass.depth_write = has_z && st.ds.depth_write;
    g_pass.blend = bcfg;
    g_pass.shader = static_cast<isa::CompiledShader&&>(fs);
    g_pass.push_uniform_words = g_pass.shader.push_uniform_words;
    for (uint32_t i = 0u; i < g_pass.push_uniform_words; ++i) g_pass.push_uniforms[i] = uniforms[i];
    g_pass.tex_count = g_pass.shader.texture_count;
    for (uint32_t i = 0u; i < g_pass.tex_count; ++i) g_pass.tex[i] = tex_slots[i];
    g_pass.batch = static_cast<gpu::sw::RasterBatch&&>(batch);

    return execute_pass() ? Result::kSubmitted : Result::kFailed;
}

bool bifrost_pipe_flush(FbDev*, bool) {
    return execute_pass();
}

Result bifrost_pipe_present(FbDev* display, uintptr_t start, uint32_t pitch, const P::Rect& r) {
    if (!execute_pass()) return Result::kFailed;
    if (!display || !display->pixels || !start || !r.w || !r.h) return Result::kDeclined;
    if (r.x + r.w > display->width || r.y + r.h > display->height) return Result::kDeclined;
    // Copy linear source rectangle to scanout
    const auto* src = reinterpret_cast<const uint8_t*>(start);
    auto* dst = reinterpret_cast<uint8_t*>(const_cast<uint32_t*>(display->pixels));
    for (uint32_t y = 0u; y < r.h; ++y) {
        __builtin_memcpy(dst + uint64_t(r.y + y) * display->pitch + uint64_t(r.x) * 4u,
                         src + uint64_t(r.y + y) * pitch + uint64_t(r.x) * 4u,
                         uint64_t(r.w) * 4u);
    }
    return Result::kSubmitted;
}

bool bifrost_resolve_host(FbDev*, uintptr_t start, uint64_t bytes) {
    if (g_pass.active && (overlaps_mem(g_pass.color.mem, start, bytes) ||
                          overlaps_mem(g_pass.zs.mem, start, bytes))) {
        return execute_pass();
    }
    return true;
}

void bifrost_discard_host(FbDev*, uintptr_t start, uint64_t bytes) {
    if (g_pass.active && (overlaps_mem(g_pass.color.mem, start, bytes) ||
                          overlaps_mem(g_pass.zs.mem, start, bytes))) {
        g_pass.active = false;
        g_pass.batch.vertices.clear();
    }
}

// ============================================================================
// Compute Dispatch (ComputeJob on JS2)
// ============================================================================

bool bifrost_pipe_dispatch_supported(FbDev* self, const P::State& st, const P::Dispatch& dp) {
    if (!g_gpu.ready) return pipe_decline(*self, "bifrost: GPU not ready");
    if (dp.indirect.size != 0u) return pipe_decline(*self, "bifrost: indirect compute unsupported");
    if (!dp.groups[0] || !dp.groups[1] || !dp.groups[2]) return pipe_decline(*self, "bifrost: zero workgroups");
    const BifrostShader* cs = find_bifrost_shader(st.cs);
    if (!cs || !cs->compiled.is_compute) return pipe_decline(*self, "bifrost: missing compiled compute shader");
    const auto& sh = cs->compiled;
    for (uint32_t u = 0; u < 8u; ++u) {
        if (!(sh.sbuf_mask & (1u << u))) continue;
        uint64_t va = 0;
        if (!st.sbuf[u].size || !g_gpu.resolve_gpu_va(st.sbuf[u].vram, st.sbuf[u].size, va))
            return pipe_decline(*self, "bifrost: unmapped compute storage buffer");
    }
    uint32_t tmp_u[128]{};
    if (!collect_push_uniforms(st, P::kStageCs, sh, tmp_u))
        return pipe_decline(*self, "bifrost: compute constant buffer out of range");
    return true;
}

bool bifrost_pipe_dispatch(FbDev* self, P::State& st, const P::Dispatch& dp) {
    if (!bifrost_pipe_dispatch_supported(self, st, dp)) return false;
    if (g_pass.active && !execute_pass()) return false;

    const BifrostShader* cs = find_bifrost_shader(st.cs);
    const auto& sh = cs->compiled;

    const size_t code_bytes = sh.code.size() * sizeof(isa::Quadword);
    if (!code_bytes || code_bytes > (kOffVertShaderBin - kOffShaderBin))
        return pipe_decline(*self, "bifrost: compute binary too large");
    __builtin_memcpy(g_gpu.dma_va + kOffShaderBin, sh.code.data(), code_bytes);

    uint32_t push_u[128]{};
    if (!collect_push_uniforms(st, P::kStageCs, sh, push_u)) return false;
    for (uint32_t u = 0; u < 8u; ++u) {
        if (!(sh.sbuf_mask & (1u << u))) continue;
        uint64_t va = 0;
        if (!g_gpu.resolve_gpu_va(st.sbuf[u].vram, st.sbuf[u].size, va)) return false;
        const uint8_t pw = sh.sbuf_push_word[u];
        push_u[pw]      = static_cast<uint32_t>(va & 0xFFFFFFFFULL);
        push_u[pw + 1u] = static_cast<uint32_t>(va >> 32);
    }

    uint64_t push_va = 0;
    if (sh.push_uniform_words > 0u) {
        auto* dst_u = reinterpret_cast<uint32_t*>(g_gpu.dma_va + kOffPushUniform);
        for (uint32_t i = 0; i < sh.push_uniform_words; ++i) dst_u[i] = abi::cpu_to_le32(push_u[i]);
        push_va = g_gpu.dma_pa + kOffPushUniform;
    }

    auto* rsd = reinterpret_cast<RendererStateDesc*>(g_gpu.dma_va + kOffVertRsd);
    RsdConfig rcfg{};
    rcfg.shader_va = g_gpu.dma_pa + kOffShaderBin;
    rcfg.reg_alloc = (sh.max_reg_used > 32u) ? kRegAlloc64 : kRegAlloc32;
    rcfg.is_fragment = false;
    rcfg.is_compute = true;
    rcfg.preload_local_id = sh.preload_local_id;
    rcfg.preload_wg_id = sh.preload_wg_id;
    rcfg.preload_global_id = sh.preload_global_id;
    pack_rsd(*rsd, rcfg);

    DrawConfig dcfg{};
    dcfg.state_va = g_gpu.dma_pa + kOffVertRsd;
    dcfg.push_uniforms_va = push_va;

    auto* cjob = reinterpret_cast<ComputeJob*>(g_gpu.dma_va + kOffCompJob);
    pack_compute_job(*cjob, 1u, dp.groups[0], dp.groups[1], dp.groups[2],
                     sh.local_size[0], sh.local_size[1], sh.local_size[2], dcfg);

    if (!g_gpu.submit_job_sync(2u, g_gpu.dma_pa + kOffCompJob))
        return pipe_decline(*self, "bifrost: JS2 compute job failed");
    dma_barrier();
    ++g_gpu.dispatches_done;
    return true;
}

// ============================================================================
// GPU-Side Vertex + Tiler + Fragment pipe_draw & pipe_clear
// ============================================================================

bool bifrost_pipe_draw_supported(FbDev* self, const P::State& st, const P::Draw& draw) {
    if (!g_gpu.ready) return pipe_decline(*self, "bifrost: GPU not ready");
    if (st.gs || st.gs_ir || st.tcs || st.tcs_ir || st.tes || st.tes_ir || st.so.nbuf)
        return pipe_decline(*self, "bifrost: GS/tess/SO unsupported");
    if (st.ncolor != 1u || !st.color[0].valid() || P::target_samples(st) != 1u || st.views != 1u)
        return pipe_decline(*self, "bifrost: unsupported target count/MSAA");
    if (!draw.count || draw.instances != 1u || draw.count > kMaxBatchVerts)
        return pipe_decline(*self, "bifrost: unsupported draw/instance count");
    uint8_t dm = 0;
    if (!map_draw_mode(draw.prim, dm)) return pipe_decline(*self, "bifrost: unsupported primitive");
    if (draw.indexed && st.ib.index_bytes != 1u && st.ib.index_bytes != 2u && st.ib.index_bytes != 4u)
        return pipe_decline(*self, "bifrost: invalid index size");
    const auto& rt = st.color[0];
    if (rt.fmt != abi::PipeFmt::kB8G8R8A8Unorm && rt.fmt != abi::PipeFmt::kR8G8B8A8Unorm)
        return pipe_decline(*self, "bifrost: unsupported RT format");
    if (!rt.width || !rt.height || rt.width > 2048u || rt.height > 2048u)
        return pipe_decline(*self, "bifrost: RT dimensions out of range");
    uint64_t rt_va = 0;
    if (!g_gpu.resolve_gpu_va(rt.mem.vram, uint64_t(rt.pitch) * rt.height, rt_va))
        return pipe_decline(*self, "bifrost: RT not mapped in AS0");
    if (st.ds.stencil || st.ds.bounds) return pipe_decline(*self, "bifrost: stencil/depth bounds unsupported");
    if (st.zs.valid()) {
        uint64_t z_va = 0;
        if (st.zs.fmt != abi::PipeFmt::kZ24UnormS8Uint ||
            !g_gpu.resolve_gpu_va(st.zs.mem.vram, uint64_t(st.zs.pitch) * st.zs.height, z_va))
            return pipe_decline(*self, "bifrost: unsupported or unmapped depth buffer");
    }
    BlendConfig bcfg{};
    if (!translate_blend(st.blend[0], st.blend_color, bcfg))
        return pipe_decline(*self, "bifrost: unsupported blend state");
    const BifrostShader* vs = find_bifrost_shader(st.vs);
    const BifrostShader* fs = find_bifrost_shader(st.fs);
    if (!vs || vs->compiled.is_fragment || vs->compiled.is_compute || !fs || !fs->compiled.is_fragment)
        return pipe_decline(*self, "bifrost: missing compiled VS/FS");
    if (st.nattrib < vs->compiled.attr_count || st.nattrib > 16u)
        return pipe_decline(*self, "bifrost: missing vertex attributes");
    for (uint32_t i = 0; i < st.nattrib; ++i) {
        const auto& a = st.attrib[i];
        if (a.slot >= P::kMaxVertexBuffers) return pipe_decline(*self, "bifrost: invalid VB slot");
        const auto& vb = st.vb[a.slot];
        uint64_t vb_va = 0;
        if (!vb.mem.size || !g_gpu.resolve_gpu_va(vb.mem.vram, vb.mem.size, vb_va))
            return pipe_decline(*self, "bifrost: vertex buffer not mapped in AS0");
    }
    if (draw.indexed) {
        uint64_t ib_va = 0;
        if (!st.ib.mem.size || !g_gpu.resolve_gpu_va(st.ib.mem.vram, st.ib.mem.size, ib_va))
            return pipe_decline(*self, "bifrost: index buffer not mapped in AS0");
    }
    uint32_t tmp_u[128]{};
    if (!collect_push_uniforms(st, 0u, vs->compiled, tmp_u) ||
        !collect_push_uniforms(st, P::kStageFs, fs->compiled, tmp_u))
        return pipe_decline(*self, "bifrost: constant buffer out of range");
    for (uint8_t i = 0; i < fs->compiled.texture_count; ++i) {
        const uint8_t u = fs->compiled.tex_units[i];
        if (u >= P::kMaxUnits || !st.tex[P::kStageFs][u].bound())
            return pipe_decline(*self, "bifrost: unbound FS texture");
        const auto& tb = st.tex[P::kStageFs][u];
        uint32_t pf = 0, swz = 0, bpp = 0;
        uint64_t tva = 0;
        if (tb.tex.target != abi::PipeTexTarget::k2D || tb.tex.samples != 1u ||
            !map_tex_pixel_fmt(tb.tex.fmt, pf, swz, bpp) ||
            !g_gpu.resolve_gpu_va(tb.tex.mem.vram, tb.tex.mem.size, tva))
            return pipe_decline(*self, "bifrost: unsupported or unmapped FS texture");
    }
    return true;
}

bool bifrost_pipe_draw(FbDev* self, P::State& st, const P::Draw& draw) {
    if (!draw.supported && !bifrost_pipe_draw_supported(self, st, draw)) return false;
    if (g_pass.active && !execute_pass()) return false;
    if (!g_gpu.ensure_staging_pool(g_tables)) return pipe_decline(*self, "bifrost: staging pool alloc failed");

    const BifrostShader* vs_sh = find_bifrost_shader(st.vs);
    const BifrostShader* fs_sh = find_bifrost_shader(st.fs);
    const auto& vs = vs_sh->compiled;
    const auto& fs = fs_sh->compiled;
    const auto& rt = st.color[0];
    const bool has_z = st.zs.valid();
    const bool bgra = (rt.fmt == abi::PipeFmt::kB8G8R8A8Unorm);

    uint64_t rt_va = 0, zs_va = 0;
    if (!g_gpu.resolve_gpu_va(rt.mem.vram, uint64_t(rt.pitch) * rt.height, rt_va)) return false;
    if (has_z && !g_gpu.resolve_gpu_va(st.zs.mem.vram, uint64_t(st.zs.pitch) * st.zs.height, zs_va)) return false;

    // 1. Upload VS & FS binaries
    const size_t vs_bytes = vs.code.size() * sizeof(isa::Quadword);
    const size_t fs_bytes = fs.code.size() * sizeof(isa::Quadword);
    if (!vs_bytes || vs_bytes > (kOffPushUniform - kOffVertShaderBin) ||
        !fs_bytes || fs_bytes > (kOffVertShaderBin - kOffShaderBin))
        return pipe_decline(*self, "bifrost: shader binary exceeds pool");
    __builtin_memcpy(g_gpu.dma_va + kOffVertShaderBin, vs.code.data(), vs_bytes);
    __builtin_memcpy(g_gpu.dma_va + kOffShaderBin, fs.code.data(), fs_bytes);

    // 2. Partition staging vertex area into position buffer + varying buffer
    const uint32_t vcount = draw.count;
    const uint64_t pos_va = g_gpu.stage_pa + kStageVertOff;
    const uint64_t var_va = pos_va + ((uint64_t(vcount) * 16u + 63u) & ~63ULL);

    // 3. Push uniforms for VS (including VS varying output base VA) and FS
    uint32_t vs_u[128]{}, fs_u[128]{};
    if (!collect_push_uniforms(st, 0u, vs, vs_u) || !collect_push_uniforms(st, P::kStageFs, fs, fs_u)) return false;
    if (vs.vs_varying_count > 0u && vs.vs_var_base_push_word < 127u) {
        vs_u[vs.vs_var_base_push_word]      = static_cast<uint32_t>(var_va & 0xFFFFFFFFULL);
        vs_u[vs.vs_var_base_push_word + 1u] = static_cast<uint32_t>(var_va >> 32);
    }
    uint64_t vs_push_va = 0, fs_push_va = 0;
    if (vs.push_uniform_words > 0u) {
        auto* p = reinterpret_cast<uint32_t*>(g_gpu.dma_va + kOffVertPushUniform);
        for (uint32_t i = 0; i < vs.push_uniform_words; ++i) p[i] = abi::cpu_to_le32(vs_u[i]);
        vs_push_va = g_gpu.dma_pa + kOffVertPushUniform;
    }
    if (fs.push_uniform_words > 0u) {
        auto* p = reinterpret_cast<uint32_t*>(g_gpu.dma_va + kOffPushUniform);
        for (uint32_t i = 0; i < fs.push_uniform_words; ++i) p[i] = abi::cpu_to_le32(fs_u[i]);
        fs_push_va = g_gpu.dma_pa + kOffPushUniform;
    }

    // 4. Vertex AttributeBuffer + Attribute descriptors
    auto* abufs = reinterpret_cast<AttributeBufferDesc*>(g_gpu.dma_va + kOffAttrBufs);
    auto* attrs = reinterpret_cast<AttributeDesc*>(g_gpu.dma_va + kOffAttrs);
    for (uint32_t i = 0; i < st.nattrib; ++i) {
        const auto& a = st.attrib[i];
        const auto& vb = st.vb[a.slot];
        uint64_t vb_va = 0;
        if (!g_gpu.resolve_gpu_va(vb.mem.vram, vb.mem.size, vb_va)) return false;
        pack_attribute_buffer(abufs[i], vb_va + a.offset, vb.stride,
                              static_cast<uint32_t>(vb.mem.size > a.offset ? vb.mem.size - a.offset : 0u));
        pack_attribute(attrs[i], static_cast<uint16_t>(i), map_attrib_fmt(a.fmt), 0, true);
    }

    // 5. Varying descriptors for Tiler/Fragment
    uint64_t var_bufs_va = 0, vars_va = 0;
    const uint32_t nvar = fs.varying_count;
    if (nvar > 0u) {
        auto* vbufs = reinterpret_cast<AttributeBufferDesc*>(g_gpu.dma_va + kOffVarBufs);
        auto* vdesc = reinterpret_cast<AttributeDesc*>(g_gpu.dma_va + kOffVars);
        const uint32_t var_stride = (vs.vs_varying_count ? vs.vs_varying_count : nvar) * 16u;
        pack_attribute_buffer(vbufs[0], var_va, var_stride, vcount * var_stride);
        for (uint32_t i = 0; i < nvar; ++i) {
            pack_attribute(vdesc[i], 0u, pack_pixel_format(kFmtRgba32f, kCompOrderRgba, false),
                           int32_t(i * 16u), true);
        }
        var_bufs_va = g_gpu.dma_pa + kOffVarBufs;
        vars_va = g_gpu.dma_pa + kOffVars;
    }

    // 6. Textures & Samplers
    uint64_t tex_va = 0, samp_va = 0;
    if (fs.texture_count > 0u) {
        auto* tdescs = reinterpret_cast<TextureDesc*>(g_gpu.dma_va + kOffTextures);
        auto* sdescs = reinterpret_cast<SamplerDesc*>(g_gpu.dma_va + kOffSamplers);
        auto* surfds = reinterpret_cast<SurfaceWithStrideDesc*>(g_gpu.dma_va + kOffSurfaces);
        for (uint8_t i = 0; i < fs.texture_count; ++i) {
            const auto& tb = st.tex[P::kStageFs][fs.tex_units[i]];
            uint32_t pf = 0, swz = 0, bpp = 0;
            uint64_t tmem_va = 0;
            (void)map_tex_pixel_fmt(tb.tex.fmt, pf, swz, bpp);
            (void)g_gpu.resolve_gpu_va(tb.tex.mem.vram, tb.tex.mem.size, tmem_va);
            const uint32_t pitch = tb.tex.pitch ? tb.tex.pitch : (tb.tex.width * bpp);
            pack_surface_with_stride(surfds[i], tmem_va, int32_t(pitch), 0);
            pack_texture(tdescs[i], tb.tex.width, tb.tex.height, pf, swz,
                         g_gpu.dma_pa + kOffSurfaces + i * sizeof(SurfaceWithStrideDesc),
                         kTexLayoutLinear, static_cast<uint8_t>(tb.tex.levels ? tb.tex.levels : 1u), false);
            pack_sampler(sdescs[i], map_wrap(tb.samp.wrap[0]), map_wrap(tb.samp.wrap[1]),
                         tb.samp.min == abi::PipeFilter::kNearest,
                         tb.samp.mag == abi::PipeFilter::kNearest,
                         kMipmapNone, !tb.samp.unnormalized);
        }
        tex_va = g_gpu.dma_pa + kOffTextures;
        samp_va = g_gpu.dma_pa + kOffSamplers;
    }

    // 7. VS RSD, FS RSD + Blend, Viewport, TilerHeap, TilerContext
    auto* vrsd = reinterpret_cast<RendererStateDesc*>(g_gpu.dma_va + kOffVertRsd);
    RsdConfig vrcfg{};
    vrcfg.shader_va = g_gpu.dma_pa + kOffVertShaderBin;
    vrcfg.attribute_count = vs.attr_count;
    vrcfg.varying_count = vs.vs_varying_count;
    vrcfg.reg_alloc = (vs.max_reg_used > 32u) ? kRegAlloc64 : kRegAlloc32;
    vrcfg.is_fragment = false;
    vrcfg.preload_pos_ptr = true;
    vrcfg.preload_vertex_id = true;
    vrcfg.preload_instance_id = true;
    pack_rsd(*vrsd, vrcfg);

    BlendConfig bcfg{};
    (void)translate_blend(st.blend[0], st.blend_color, bcfg);
    auto* frsd = reinterpret_cast<RendererStateDesc*>(g_gpu.dma_va + kOffRsd);
    auto* bdesc = reinterpret_cast<BlendDesc*>(g_gpu.dma_va + kOffBlend);
    RsdConfig frcfg{};
    frcfg.shader_va = g_gpu.dma_pa + kOffShaderBin;
    frcfg.sampler_count = fs.sampler_count;
    frcfg.texture_count = fs.texture_count;
    frcfg.varying_count = fs.varying_count;
    frcfg.reg_alloc = (fs.max_reg_used > 32u) ? kRegAlloc64 : kRegAlloc32;
    frcfg.pixel_kill = fs.uses_discard ? kPixelKillForceLate : kPixelKillForceEarly;
    frcfg.zs_update = frcfg.pixel_kill;
    frcfg.depth_func = (has_z && st.ds.depth_test) ? static_cast<uint8_t>(st.ds.depth_func) : kFuncAlways;
    frcfg.depth_write = has_z && st.ds.depth_write;
    frcfg.is_fragment = true;
    frcfg.preload_coverage = fs.preload_coverage;
    frcfg.preload_sample_id = fs.preload_sample_id;
    pack_rsd(*frsd, frcfg);
    pack_blend(*bdesc, bcfg);

    auto* vp = reinterpret_cast<ViewportDesc*>(g_gpu.dma_va + kOffViewport);
    uint16_t sc_min_x = 0u, sc_min_y = 0u;
    uint16_t sc_max_x = static_cast<uint16_t>(rt.width - 1u);
    uint16_t sc_max_y = static_cast<uint16_t>(rt.height - 1u);
    if (st.scissor_en && st.scissor.w && st.scissor.h) {
        sc_min_x = static_cast<uint16_t>(st.scissor.x);
        sc_min_y = static_cast<uint16_t>(st.scissor.y);
        sc_max_x = static_cast<uint16_t>(st.scissor.x + st.scissor.w - 1u);
        sc_max_y = static_cast<uint16_t>(st.scissor.y + st.scissor.h - 1u);
    }
    pack_viewport(*vp, 0.0f, 0.0f, float(rt.width), float(rt.height),
                  st.vp.znear, st.vp.zfar, sc_min_x, sc_min_y, sc_max_x, sc_max_y);

    auto* theap = reinterpret_cast<TilerHeapDesc*>(g_gpu.dma_va + kOffTilerHeap);
    auto* tctx = reinterpret_cast<TilerContextDesc*>(g_gpu.dma_va + kOffTilerCtx);
    pack_tiler_heap(*theap, g_gpu.dma_pa + kOffTilerHeapBuf, kTilerHeapBytes);
    pack_tiler_context(*tctx, g_gpu.dma_pa + kOffPolyList, g_gpu.dma_pa + kOffTilerHeap, rt.width, rt.height);

    // 8. Chain VertexJob (index 1) -> TilerJob (index 2, dep1=1) on JS1
    DrawConfig vdraw{};
    vdraw.four_comps_per_vertex = true;
    vdraw.offset_start = draw.indexed ? draw.base_vertex : int32_t(draw.first);
    vdraw.position_va = pos_va;
    vdraw.push_uniforms_va = vs_push_va;
    vdraw.state_va = g_gpu.dma_pa + kOffVertRsd;
    vdraw.attr_bufs_va = g_gpu.dma_pa + kOffAttrBufs;
    vdraw.attrs_va = g_gpu.dma_pa + kOffAttrs;

    auto* vjob = reinterpret_cast<ComputeJob*>(g_gpu.dma_va + kOffVertJob);
    pack_vertex_job(*vjob, 1u, vcount, vdraw, 0u, g_gpu.dma_pa + kOffTilerJob);

    uint8_t dm = kDrawModeTriangles;
    (void)map_draw_mode(draw.prim, dm);
    uint8_t itype = kIndexTypeNone;
    uint64_t idx_va = 0;
    if (draw.indexed) {
        itype = (st.ib.index_bytes == 1u) ? kIndexTypeUint8 : (st.ib.index_bytes == 2u) ? kIndexTypeUint16 : kIndexTypeUint32;
        (void)g_gpu.resolve_gpu_va(st.ib.mem.vram, st.ib.mem.size, idx_va);
        idx_va += uint64_t(draw.first) * st.ib.index_bytes;
    }

    auto* tjob = reinterpret_cast<TilerJob*>(g_gpu.dma_va + kOffTilerJob);
    TilerJobConfig tjcfg{};
    tjcfg.index = 2u;
    tjcfg.dep1 = 1u; // depends on VertexJob (index 1)
    tjcfg.draw_mode = dm;
    tjcfg.index_type = itype;
    tjcfg.index_count = vcount;
    tjcfg.base_vertex = draw.indexed ? draw.base_vertex : 0;
    tjcfg.indices_va = idx_va;
    tjcfg.point_size = (st.rs.point_size > 0.0f) ? st.rs.point_size : 1.0f;
    tjcfg.tiler_ctx_va = g_gpu.dma_pa + kOffTilerCtx;
    tjcfg.first_provoking = (st.rs.flags & abi::kPipeRsFlatFirst) != 0u;
    tjcfg.draw.four_comps_per_vertex = true;
    tjcfg.draw.front_face_ccw = (st.rs.flags & abi::kPipeRsFrontCcw) != 0u;
    tjcfg.draw.cull_front = (st.rs.cull == abi::PipeCull::kFront || st.rs.cull == abi::PipeCull::kFrontAndBack);
    tjcfg.draw.cull_back = (st.rs.cull == abi::PipeCull::kBack || st.rs.cull == abi::PipeCull::kFrontAndBack);
    tjcfg.draw.position_va = pos_va;
    tjcfg.draw.textures_va = tex_va;
    tjcfg.draw.samplers_va = samp_va;
    tjcfg.draw.push_uniforms_va = fs_push_va;
    tjcfg.draw.state_va = g_gpu.dma_pa + kOffRsd;
    tjcfg.draw.varying_bufs_va = var_bufs_va;
    tjcfg.draw.varyings_va = vars_va;
    tjcfg.draw.viewport_va = g_gpu.dma_pa + kOffViewport;
    pack_tiler_job(*tjob, tjcfg);

    if (!g_gpu.submit_job_sync(1u, g_gpu.dma_pa + kOffVertJob))
        return pipe_decline(*self, "bifrost: JS1 vertex+tiler chain failed");

    // 9. Pack MFBD + optional ZS + RTD and submit FragmentJob on JS0
    const uint32_t tile_w = (rt.width + 15u) / 16u;
    const uint32_t tile_h = (rt.height + 15u) / 16u;
    auto* mfbd = reinterpret_cast<MfbdDescriptor*>(g_gpu.dma_va + kOffMfbd);
    MfbdConfig fb_cfg{};
    fb_cfg.width = rt.width;
    fb_cfg.height = rt.height;
    fb_cfg.bound_max_x = rt.width - 1u;
    fb_cfg.bound_max_y = rt.height - 1u;
    fb_cfg.rt_count = 1u;
    fb_cfg.tile_size_px = 256u;
    fb_cfg.color_buf_alloc = 1024u;
    fb_cfg.sample_locations_va = g_gpu.dma_pa + kOffSampleLocs;
    fb_cfg.tiler_va = g_gpu.dma_pa + kOffTilerCtx;
    fb_cfg.has_zs_crc = has_z;
    fb_cfg.z_write_en = has_z && st.ds.depth_write;
    fb_cfg.z_preload_en = has_z;
    fb_cfg.z_unload_en = has_z && st.ds.depth_write;
    pack_mfbd(*mfbd, fb_cfg);

    RenderTargetDescriptor* rtd = nullptr;
    if (has_z) {
        auto* zs_ext = reinterpret_cast<ZsCrcExtensionDesc*>(g_gpu.dma_va + kOffZsOrRt0);
        pack_zs_target(*zs_ext, zs_va, st.zs.pitch, kZsFmtD24S8, false);
        rtd = reinterpret_cast<RenderTargetDescriptor*>(g_gpu.dma_va + kOffRt0WithZs);
    } else {
        rtd = reinterpret_cast<RenderTargetDescriptor*>(g_gpu.dma_va + kOffZsOrRt0);
    }

    RtConfig rt_cfg{};
    rt_cfg.base_va = rt_va;
    rt_cfg.row_stride = rt.pitch;
    rt_cfg.swizzle = bgra ? kSwizzleBgra : kSwizzleRgba;
    rt_cfg.internal_fmt = kInternalFmtR8G8B8A8;
    rt_cfg.writeback_fmt = kColorFmtR8G8B8A8;
    rt_cfg.block_fmt = kBlockFormatLinear;
    rt_cfg.write_enable = true;
    rt_cfg.clean_tile_write = false;
    pack_render_target(*rtd, rt_cfg);

    auto* fjob = reinterpret_cast<FragmentJob*>(g_gpu.dma_va + kOffFragJob);
    pack_fragment_job(*fjob, 3u, 0u, 0u, tile_w - 1u, tile_h - 1u,
                      pack_fbd_pointer(g_gpu.dma_pa + kOffMfbd, 1u, has_z));

    if (!g_gpu.submit_job_sync(0u, g_gpu.dma_pa + kOffFragJob))
        return pipe_decline(*self, "bifrost: JS0 fragment job failed");
    dma_barrier();
    ++g_gpu.pipe_draws_done;
    ++g_gpu.draws_done;
    return true;
}

bool bifrost_pipe_clear(FbDev* self, P::State& st, const P::Clear& cl) {
    if (!g_gpu.ready || !cl.mask) return cl.mask == 0u;
    if (st.scissor_en) return pipe_decline(*self, "bifrost: scissored clear unsupported");
    if (st.ncolor != 1u || !st.color[0].valid()) return pipe_decline(*self, "bifrost: clear requires 1 color RT");
    const auto& rt = st.color[0];
    if (rt.fmt != abi::PipeFmt::kB8G8R8A8Unorm && rt.fmt != abi::PipeFmt::kR8G8B8A8Unorm)
        return pipe_decline(*self, "bifrost: unsupported clear format");
    uint64_t rt_va = 0, zs_va = 0;
    if (!g_gpu.resolve_gpu_va(rt.mem.vram, uint64_t(rt.pitch) * rt.height, rt_va))
        return pipe_decline(*self, "bifrost: clear RT not mapped");
    const bool clr_color = (cl.mask & abi::kPipeClearColor) != 0u;
    const bool clr_depth = (cl.mask & abi::kPipeClearDepth) != 0u && st.zs.valid();
    const bool clr_stencil = (cl.mask & abi::kPipeClearStencil) != 0u && st.zs.valid();
    const bool has_zs = clr_depth || clr_stencil;
    if (has_zs && (st.zs.fmt != abi::PipeFmt::kZ24UnormS8Uint ||
                   !g_gpu.resolve_gpu_va(st.zs.mem.vram, uint64_t(st.zs.pitch) * st.zs.height, zs_va)))
        return pipe_decline(*self, "bifrost: clear depth target not mapped");

    auto to_u8 = [](float f) -> uint32_t {
        if (f <= 0.0f) return 0u;
        if (f >= 1.0f) return 255u;
        return static_cast<uint32_t>(f * 255.0f + 0.5f);
    };
    const uint32_t clear_rgba = (to_u8(cl.color[3]) << 24) | (to_u8(cl.color[2]) << 16) |
                                (to_u8(cl.color[1]) << 8)  |  to_u8(cl.color[0]);
    const bool bgra = (rt.fmt == abi::PipeFmt::kB8G8R8A8Unorm);

    auto* theap = reinterpret_cast<TilerHeapDesc*>(g_gpu.dma_va + kOffTilerHeap);
    auto* tctx = reinterpret_cast<TilerContextDesc*>(g_gpu.dma_va + kOffTilerCtx);
    pack_tiler_heap(*theap, g_gpu.dma_pa + kOffTilerHeapBuf, kTilerHeapBytes);
    pack_tiler_context(*tctx, g_gpu.dma_pa + kOffPolyList, g_gpu.dma_pa + kOffTilerHeap, rt.width, rt.height);

    auto* mfbd = reinterpret_cast<MfbdDescriptor*>(g_gpu.dma_va + kOffMfbd);
    MfbdConfig fb_cfg{};
    fb_cfg.width = rt.width;
    fb_cfg.height = rt.height;
    fb_cfg.bound_max_x = rt.width - 1u;
    fb_cfg.bound_max_y = rt.height - 1u;
    fb_cfg.rt_count = 1u;
    fb_cfg.tile_size_px = 256u;
    fb_cfg.color_buf_alloc = 1024u;
    fb_cfg.sample_locations_va = g_gpu.dma_pa + kOffSampleLocs;
    fb_cfg.tiler_va = g_gpu.dma_pa + kOffTilerCtx;
    fb_cfg.has_zs_crc = has_zs;
    fb_cfg.z_write_en = clr_depth;
    fb_cfg.z_clear = cl.depth;
    fb_cfg.s_write_en = clr_stencil;
    fb_cfg.s_clear = cl.stencil;
    pack_mfbd(*mfbd, fb_cfg);

    RenderTargetDescriptor* rtd = nullptr;
    if (has_zs) {
        auto* zs_ext = reinterpret_cast<ZsCrcExtensionDesc*>(g_gpu.dma_va + kOffZsOrRt0);
        pack_zs_target(*zs_ext, zs_va, st.zs.pitch, kZsFmtD24S8, true);
        rtd = reinterpret_cast<RenderTargetDescriptor*>(g_gpu.dma_va + kOffRt0WithZs);
    } else {
        rtd = reinterpret_cast<RenderTargetDescriptor*>(g_gpu.dma_va + kOffZsOrRt0);
    }

    RtConfig rt_cfg{};
    rt_cfg.base_va = rt_va;
    rt_cfg.row_stride = rt.pitch;
    rt_cfg.swizzle = bgra ? kSwizzleBgra : kSwizzleRgba;
    rt_cfg.clear_rgba = clear_rgba;
    rt_cfg.internal_fmt = kInternalFmtR8G8B8A8;
    rt_cfg.writeback_fmt = kColorFmtR8G8B8A8;
    rt_cfg.block_fmt = kBlockFormatLinear;
    rt_cfg.write_enable = clr_color;
    rt_cfg.clean_tile_write = clr_color;
    pack_render_target(*rtd, rt_cfg);

    const uint32_t tile_w = (rt.width + 15u) / 16u;
    const uint32_t tile_h = (rt.height + 15u) / 16u;
    auto* fjob = reinterpret_cast<FragmentJob*>(g_gpu.dma_va + kOffFragJob);
    pack_fragment_job(*fjob, 1u, 0u, 0u, tile_w - 1u, tile_h - 1u,
                      pack_fbd_pointer(g_gpu.dma_pa + kOffMfbd, 1u, has_zs));

    if (!g_gpu.submit_job_sync(0u, g_gpu.dma_pa + kOffFragJob))
        return pipe_decline(*self, "bifrost: clear job failed");
    dma_barrier();
    ++g_gpu.clears_done;
    return true;
}

} // namespace

void attach_render_hooks(FbDev& display) {
    display.hw_sys_take             = bifrost_sys_take;
    display.hw_sys_give             = bifrost_sys_give;
    display.hw_sys_cpu              = bifrost_sys_cpu;
    display.pipe_caps               = bifrost_pipe_caps;
    display.pipe_fmt_caps           = bifrost_fmt_caps;
    display.pipe_shader_create      = bifrost_shader_create;
    display.pipe_shader_destroy     = bifrost_shader_destroy;
    display.pipe_draw_supported     = bifrost_pipe_draw_supported;
    display.pipe_draw               = bifrost_pipe_draw;
    display.pipe_clear              = bifrost_pipe_clear;
    display.pipe_dispatch_supported = bifrost_pipe_dispatch_supported;
    display.pipe_dispatch           = bifrost_pipe_dispatch;
    display.pipe_raster             = bifrost_pipe_raster;
    display.pipe_raster_flush       = bifrost_pipe_flush;
    display.pipe_raster_present     = bifrost_pipe_present;
    display.pipe_resolve_host       = bifrost_resolve_host;
    display.pipe_discard_host       = bifrost_discard_host;
    display.pipe_write              = bifrost_pipe_write;
    display.pipe_copy               = bifrost_pipe_copy;
    display.pipe_2d_pitch           = 64u;
    display.pipe_tex_linear         = true;
    display.hw_3d_accel             = true;
    display.hw_depth24              = true;
}

} // namespace fb::bifrost
