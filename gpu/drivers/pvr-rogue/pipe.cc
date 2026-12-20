// PowerVR Rogue BXE-4-32 gpu-srv hardware pipe backend: TQ_3D clears and
// host-addressed BOs with software fallback for unsupported state.
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/pvr-rogue/pipe.h"
#include "abi/endian.h"
#include "core/util/sw_pipe.h"
#include "core/shader/fmath.h"
#include "drivers/fb_drv.h"
#include "drivers/pvr-rogue/rt.h"
#include "drivers/pvr-rogue/raster.h"
#include "drivers/pvr-rogue/target.h"

namespace {

namespace P = gpu::pipe;
constexpr bool kEnableGpuClear = true;
constexpr bool kEnableGpuPresent = true;
using Result = fb::FbDev::RasterResult;

bool clear_surface_supported(const P::State& st, const P::Surface& s) {
    if (!s.valid() || s.samples != 1 || s.tiling || s.driver_zs) return false;
    if (s.level != 0 || s.layer != 0 || s.layers != 1) return false;
    if (s.target != abi::PipeTexTarget::k2D) return false;
    if (s.fmt != abi::PipeFmt::kB8G8R8A8Unorm && s.fmt != abi::PipeFmt::kR8G8B8A8Unorm) return false;
    if (s.width == 0 || s.height == 0 || s.width > 8192u || s.height > 8192u) return false;
    if (s.width % 16u != 0u || s.height % 16u != 0u) return false;
    if (s.pitch < s.width * 4u || (s.pitch & 7u) != 0u) return false;
    if (st.scissor_en &&
        (st.scissor.x != 0u || st.scissor.y != 0u || st.scissor.w < s.width || st.scissor.h < s.height))
        return false;
    return true;
}

bool draw_target_va(const P::Surface& s, uint64_t& gva) {
    if (!s.valid() || s.samples != 1u || s.tiling || s.driver_zs) return false;
    if (s.level != 0u || s.layer != 0u || s.layers != 1u) return false;
    if (s.target != abi::PipeTexTarget::k2D) return false;
    if (s.fmt != abi::PipeFmt::kB8G8R8A8Unorm && s.fmt != abi::PipeFmt::kR8G8B8A8Unorm) return false;
    if (s.width == 0u || s.height == 0u || s.width > 4096u || s.height > 4096u) return false;
    if (s.width > 4096u || s.pitch < s.width * 4u || (s.pitch & 7u) != 0u) return false;
    if (s.pitch / 4u > 0x8000u) return false;
    const uint64_t bytes = uint64_t{s.pitch} * s.height;
    if (s.mem.vram == 0u || s.mem.size < bytes) return false;
    return pvr::rogue::rt::host_to_gpu(s.mem.vram, bytes, gva);
}

bool map_tex_wrap(abi::PipeWrap w, uint32_t& hw) {
    switch (w) {
    case abi::PipeWrap::kRepeat: hw = pvr::rogue::kTexWrapRepeat; return true;
    case abi::PipeWrap::kMirroredRepeat: hw = pvr::rogue::kTexWrapFlip; return true;
    case abi::PipeWrap::kClampToEdge: hw = pvr::rogue::kTexWrapClampToEdge; return true;
    case abi::PipeWrap::kClampToBorder: hw = pvr::rogue::kTexWrapClampToBorder; return true;
    case abi::PipeWrap::kClamp: hw = pvr::rogue::kTexWrapOglClamp; return true;
    default: return false;
    }
}

bool map_tex_swizzle(uint8_t sel, const uint32_t phys[4], uint32_t& hw) {
    if (sel <= abi::kPipeSwzA) {
        // Logical channels R,G,B,A map through the format's memory field
        // order / channel permutation.
        hw = phys[sel];
        return true;
    }
    if (sel == abi::kPipeSwz0) {
        hw = pvr::rogue::kTexSwizZero;
        return true;
    }
    if (sel == abi::kPipeSwz1) {
        hw = pvr::rogue::kTexSwizOne;
        return true;
    }
    return false;
}

uint32_t tex_fixed6(float v) {
    if (!(v > 0.0f)) return 0u;
    if (v > 14.98f) v = 14.98f;
    const uint32_t r = static_cast<uint32_t>(v * 64.0f + 0.5f);
    return r > 959u ? 959u : r;
}

uint32_t tex_dadjust(float bias) {
    if (!(bias == bias)) return pvr::rogue::kTexSamplerZeroBias;
    if (bias < -15.99f) bias = -15.99f;
    if (bias > 15.99f) bias = 15.99f;
    const int32_t delta = static_cast<int32_t>(bias * 256.0f + (bias < 0.0f ? -0.5f : 0.5f));
    const int32_t adj = static_cast<int32_t>(pvr::rogue::kTexSamplerZeroBias) + delta;
    return static_cast<uint32_t>(adj < 0 ? 0 : adj > 8191 ? 8191 : adj);
}

bool make_texture_state(const P::TexBinding& tb, pvr::rogue::raster::TextureState& ts,
                        const char*& why) {
    if (!tb.bound()) {
        why = "unbound fragment texture";
        return false;
    }
    const P::Texture& t = tb.tex;
    const P::Sampler& smp = tb.samp;
    const bool rect = t.target == abi::PipeTexTarget::kRect;
    if ((t.target != abi::PipeTexTarget::k2D && !rect) || t.samples != 1u ||
        t.levels == 0u || t.levels > 15u || t.depth != 1u || t.first_layer != 0u ||
        gpu::pipe::view_layers(t) != 1u || t.tiling != 0u || t.driver_zs ||
        t.driver_layout) {
        why = "texture layout or format";
        return false;
    }
    if (smp.unnormalized && !rect) {
        why = "unsupported sampler state";
        return false;
    }
    if (rect && (t.levels != 1u || smp.mip != abi::PipeMipFilter::kNone)) {
        why = "unsupported sampler state";
        return false;
    }
    uint32_t hw_fmt = 0;
    bool alpha_msb = false;
    // Logical R,G,B,A -> hardware source channel (low memory field first),
    // or constant one for an absent alpha channel.
    uint32_t phys[4] = {0u, 1u, 2u, 3u};
    if (t.fmt == abi::PipeFmt::kB8G8R8A8Unorm) {
        hw_fmt = pvr::rogue::kTexFmtU8U8U8U8;
        alpha_msb = true;
        phys[0] = 2u; phys[2] = 0u; // B,G,R,A memory bytes
    } else if (t.fmt == abi::PipeFmt::kR8G8B8A8Unorm) {
        hw_fmt = pvr::rogue::kTexFmtU8U8U8U8;
        alpha_msb = true;
    } else if (t.fmt == abi::PipeFmt::kB5G6R5Unorm) {
        hw_fmt = pvr::rogue::kTexFmtR5G6B5;
        phys[0] = 2u; phys[2] = 0u; phys[3] = pvr::rogue::kTexSwizOne;
    } else if (t.fmt == abi::PipeFmt::kB4G4R4A4Unorm) {
        hw_fmt = pvr::rogue::kTexFmtA4R4G4B4;
        alpha_msb = true;
        phys[0] = 2u; phys[2] = 0u;
    } else if (t.fmt == abi::PipeFmt::kB5G5R5A1Unorm) {
        hw_fmt = pvr::rogue::kTexFmtA1R5G5B5;
        alpha_msb = true;
        phys[0] = 2u; phys[2] = 0u;
    } else {
        why = "texture layout or format";
        return false;
    }
    if (t.width == 0u || t.height == 0u || t.width > 4096u || t.height > 4096u) {
        why = "texture layout or format";
        return false;
    }
    const uint32_t bpp = gpu::pipe::fmt_info(t.fmt).bytes;
    const uint32_t base = t.base_level < t.levels ? t.base_level : t.levels - 1u;
    const uint32_t last = t.max_level < base ? base
                       : (t.max_level < t.levels ? t.max_level : t.levels - 1u);
    const uint32_t mip_levels = last - base + 1u;
    const uint32_t base_w = (t.width >> base) ? (t.width >> base) : 1u;
    const uint32_t base_h = (t.height >> base) ? (t.height >> base) : 1u;
    const uint32_t pitch = gpu::pipe::linear_pitch(t, base);
    if (bpp == 0u || pitch == 0u || pitch % bpp != 0u || pitch < base_w * bpp) {
        why = "texture layout or format";
        return false;
    }
    const uint32_t stride_px = pitch / bpp;
    if (stride_px > 0x8000u) {
        why = "texture layout or format";
        return false;
    }
    const uint64_t level_off = gpu::pipe::linear_offset(t, base, 0u);
    const uint64_t bytes = t.levels > 1u ? gpu::pipe::linear_offset(t, t.levels, 0u)
                                         : uint64_t{pitch} * base_h;
    if (t.levels > 1u) {
        // The hardware walks a standard tight chain; reject padded/multi-level
        // layouts it cannot address through one stride.
        for (uint32_t l = 0; l < t.levels; ++l) {
            const uint32_t w = (t.width >> l) ? (t.width >> l) : 1u;
            const uint32_t h = (t.height >> l) ? (t.height >> l) : 1u;
            if (gpu::pipe::linear_pitch(t, l) != w * bpp ||
                gpu::pipe::linear_level_bytes(t, l) != uint64_t{w * bpp} * h) {
                why = "texture layout or format";
                return false;
            }
        }
    }
    if (t.mem.vram == 0u || t.mem.size < bytes) {
        why = "texture mapping";
        return false;
    }
    uint64_t gva = 0;
    if (!pvr::rogue::rt::host_to_gpu(t.mem.vram, bytes, gva) ||
        ((gva + level_off) & 3u) != 0u || ((gva + level_off) >> 40) != 0u) {
        why = "texture mapping";
        return false;
    }
    const uint64_t base_gva = gva + level_off;
    uint32_t swiz[4];
    for (uint32_t k = 0; k < 4u; ++k)
        if (!map_tex_swizzle(t.swizzle[k], phys, swiz[k])) {
            why = "texture swizzle";
            return false;
        }
    if (smp.compare != abi::kPipeNone || smp.max_aniso > 1u ||
        smp.cube_faces || smp.lod_bias != smp.lod_bias) {
        why = "unsupported sampler state";
        return false;
    }
    uint32_t wrap_u = 0, wrap_v = 0;
    if (!map_tex_wrap(smp.wrap[0], wrap_u) || !map_tex_wrap(smp.wrap[1], wrap_v)) {
        why = "unsupported sampler state";
        return false;
    }
    const uint32_t mag = smp.mag == abi::PipeFilter::kLinear ? pvr::rogue::kTexFilterLinear
                                                             : pvr::rogue::kTexFilterPoint;
    const uint32_t min = smp.min == abi::PipeFilter::kLinear ? pvr::rogue::kTexFilterLinear
                                                             : pvr::rogue::kTexFilterPoint;
    const bool mipmap = t.levels > 1u && smp.mip != abi::PipeMipFilter::kNone && last > base;
    uint32_t maxlod = 0u, minlod = 0u, mipfilter = 0u;
    if (mipmap) {
        const uint32_t top_lod = last - base;
        maxlod = tex_fixed6(smp.max_lod < static_cast<float>(top_lod)
                                ? smp.max_lod : static_cast<float>(top_lod));
        minlod = tex_fixed6(smp.min_lod > 0.0f ? smp.min_lod : 0.0f);
        if (minlod > maxlod) minlod = maxlod;
        mipfilter = smp.mip == abi::PipeMipFilter::kLinear ? 1u : 0u;
    }
    ts = {};
    ts.enabled = true;
    ts.image_word0 = pvr::rogue::tex_image_word0(base_w, base_h, hw_fmt,
                                                 swiz[0], swiz[1], swiz[2], swiz[3]);
    ts.image_word1 = pvr::rogue::tex_image_word1(stride_px, base_gva, alpha_msb,
                                                 mip_levels, t.levels > 1u);
    ts.sampler_word0 = pvr::rogue::tex_sampler_word0(
        tex_dadjust(smp.lod_bias), minlod, maxlod, mag, min, mipfilter, wrap_u, wrap_v,
        0u, 0u, 0u, false, false, rect);
    ts.sampler_word1 = 0u;
    return true;
}

bool depth_surface_va(const P::Surface& z, uint64_t& gva, uint64_t& bytes,
                      pvr::rogue::raster::DepthFormat& fmt) {
    if (!z.valid() || z.samples != 1u || z.tiling || z.driver_zs) return false;
    if (z.level != 0u || z.layer != 0u || z.layers != 1u) return false;
    if (z.target != abi::PipeTexTarget::k2D) return false;
    uint32_t bpp = 0;
    if (z.fmt == abi::PipeFmt::kZ24UnormS8Uint) {
        fmt = pvr::rogue::raster::DepthFormat::kZ24Unorm;
        bpp = 4u;
    } else if (z.fmt == abi::PipeFmt::kZ32Float) {
        fmt = pvr::rogue::raster::DepthFormat::kZ32Float;
        bpp = 4u;
    } else if (z.fmt == abi::PipeFmt::kZ16Unorm) {
        fmt = pvr::rogue::raster::DepthFormat::kZ16Unorm;
        bpp = 2u;
    } else {
        return false;
    }
    if (z.width == 0u || z.height == 0u || z.width > 4096u || z.height > 4096u) return false;
    if ((z.width & 15u) != 0u || (z.height & 15u) != 0u) return false;
    if (z.pitch != z.width * bpp) return false;
    bytes = uint64_t{z.pitch} * z.height;
    if (z.mem.vram == 0u || z.mem.size < bytes) return false;
    if (!pvr::rogue::rt::host_to_gpu(z.mem.vram, bytes, gva)) return false;
    if ((gva & 15u) != 0u || (gva >> 40) != 0u) return false;
    return true;
}

bool close_f(float a, float b) {
    float d = a - b;
    if (d < 0.0f) d = -d;
    float m = a < 0.0f ? -a : a;
    const float mb = b < 0.0f ? -b : b;
    if (mb > m) m = mb;
    return d <= 1e-5f * (m > 1.0f ? m : 1.0f);
}

struct ScreenCopy {
    bool ready = false;
    uint64_t gpu_va = 0;
    uint32_t width = 0, height = 0, pitch = 0;
};
ScreenCopy g_screen{};

bool build_copy_program(pvr::rogue::usc::FragProgram& out) {
    gpu::shader::Module tm;
    tm.stage = gpu::shader::Stage::kFragment;
    const uint32_t uv = tm.input(gpu::shader::Sem::kTexCoord, 0);
    const uint32_t tout = tm.output(gpu::shader::Sem::kColor, 0);
    tm.sampler(0, gpu::shader::TexTarget::k2D, gpu::shader::TexRet::kFloat);
    const uint32_t ts = tm.temp();
    auto& texop = tm.emit(gpu::shader::Op::kTex, gpu::shader::rdst(ts),
                          gpu::shader::isrc(uv));
    texop.unit = 0;
    texop.target = gpu::shader::TexTarget::k2D;
    const uint32_t one = tm.imm_f(1.0f, 1.0f, 1.0f, 1.0f);
    const uint32_t tm2 = tm.temp();
    tm.emit(gpu::shader::Op::kMul, gpu::shader::rdst(tm2),
            gpu::shader::rsrc(ts), gpu::shader::msrc(one));
    tm.emit(gpu::shader::Op::kMov, gpu::shader::odst(tout),
            gpu::shader::rsrc(tm2));
    out = {};
    return !tm.failed() && pvr::rogue::usc::compile_fragment(tm, out, false) &&
           out.uses_texture && out.texture_unit == 0u && out.input_count == 1u;
}

bool build_clear_program(bool write_color, pvr::rogue::usc::FragProgram& out) {
    gpu::shader::Module m;
    m.stage = gpu::shader::Stage::kFragment;
    const uint32_t in = m.input(gpu::shader::Sem::kColor, 0);
    const uint32_t o = m.output(gpu::shader::Sem::kColor, 0);
    m.emit(gpu::shader::Op::kMov, gpu::shader::odst(o), gpu::shader::isrc(in));
    pvr::rogue::usc::FragBlend blend{};
    blend.color_mask = write_color ? 0xfu : 0u;
    out = {};
    return !m.failed() && pvr::rogue::usc::compile_fragment(m, out, false, blend) &&
           out.input_count == 1u;
}

Result hook_present(fb::FbDev* self, uintptr_t start, uint32_t pitch, const P::Rect& r) {
    if (!g_screen.ready || !self || !pvr::rogue::raster::ready()) return Result::kDeclined;
    if (r.x != 0u || r.y != 0u || r.w != g_screen.width || r.h != g_screen.height ||
        pitch != g_screen.pitch) return Result::kDeclined;
    const uint64_t bytes = uint64_t{pitch} * g_screen.height;
    uint64_t src_gva = 0;
    if (!pvr::rogue::rt::host_to_gpu(start, bytes, src_gva)) return Result::kDeclined;
    if ((src_gva & 3u) != 0u || (src_gva >> 40) != 0u) return Result::kDeclined;
    static pvr::rogue::usc::FragProgram copy_frag{};
    static bool copy_compiled = false;
    if (!copy_compiled) copy_compiled = build_copy_program(copy_frag);
    if (!copy_compiled) return Result::kDeclined;
    gpu::sw::RasterVertex qv[6]{};
    const float qp[6][2] = {{0.0f, 0.0f}, {float(g_screen.width), 0.0f},
                            {float(g_screen.width), float(g_screen.height)},
                            {float(g_screen.width), float(g_screen.height)},
                            {0.0f, float(g_screen.height)}, {0.0f, 0.0f}};
    for (uint32_t i = 0; i < 6u; ++i) {
        qv[i].x = qp[i][0];
        qv[i].y = qp[i][1];
        qv[i].z = 0.5f;
        qv[i].inv_w = 1.0f;
        qv[i].value[0] = qp[i][0] / float(g_screen.width);
        qv[i].value[1] = qp[i][1] / float(g_screen.height);
        qv[i].value[2] = 0.0f;
        qv[i].value[3] = 1.0f;
    }
    pvr::rogue::raster::TextureState ts{};
    ts.enabled = true;
    ts.image_word0 = pvr::rogue::tex_image_word0(
        g_screen.width, g_screen.height, pvr::rogue::kTexFmtU8U8U8U8,
        pvr::rogue::kTexSwizSrc0, pvr::rogue::kTexSwizSrc1,
        pvr::rogue::kTexSwizSrc2, pvr::rogue::kTexSwizSrc3);
    ts.image_word1 = pvr::rogue::tex_image_word1(g_screen.pitch / 4u, src_gva, true, 1u);
    ts.sampler_word0 = pvr::rogue::tex_sampler_word0(
        pvr::rogue::kTexSamplerZeroBias, 0u, 0u,
        pvr::rogue::kTexFilterPoint, pvr::rogue::kTexFilterPoint,
        0u, pvr::rogue::kTexWrapClampToEdge, pvr::rogue::kTexWrapClampToEdge);
    pvr::rogue::raster::Target dst{g_screen.gpu_va, g_screen.width, g_screen.height,
                                   g_screen.pitch, false};
    dst.tex[0] = ts;
    if (!pvr::rogue::raster::submit(dst, copy_frag, qv, 6u)) return Result::kFailed;
    return Result::kSubmitted;
}

bool draw_vertices_supported(const gpu::sw::RasterVertex* v, uint32_t n,
                             const float* extra, uint32_t nin) {
    if (nin > 1u) {
        if (!extra) return false;
        const uint64_t count = uint64_t{n} * (nin - 1u) * 4u;
        for (uint64_t i = 0; i < count; ++i)
            if (!__builtin_isfinite(extra[i])) return false;
    }
    for (uint32_t i = 0; i + 2u < n; i += 3u) {
        const auto& a = v[i];
        const auto& b = v[i + 1u];
        const auto& c = v[i + 2u];
        const gpu::sw::RasterVertex* tri[3] = {&a, &b, &c};
        for (const gpu::sw::RasterVertex* p : tri) {
            if (!__builtin_isfinite(p->x) || !__builtin_isfinite(p->y) || !__builtin_isfinite(p->z) ||
                !__builtin_isfinite(p->inv_w) || !(p->inv_w > 0.0f))
                return false;
            if (p->x < -16384.0f || p->x > 16384.0f || p->y < -16384.0f || p->y > 16384.0f)
                return false;
            for (uint32_t k = 0; k < 4u; ++k)
                if (!__builtin_isfinite(p->value[k])) return false;
        }
    }
    return true;
}

Result hook_raster(fb::FbDev* self, const P::State& st, const P::Draw& d) {
    auto decline = [&](const char* why) {
        self->pipe_reason = why;
        return Result::kDeclined;
    };
    if (!pvr::rogue::raster::ready()) return decline("raster runtime not ready");
    if (!st.fs_ir || !st.vs || !st.fs) return decline("no shader stages");
    if (st.ncolor != 1u) return decline("multiple render targets");
    const P::Surface& s = st.color[0];
    uint64_t gva = 0;
    if (!draw_target_va(s, gva)) return decline("target layout or format");
    const P::Blend& b = st.blend[0];
    if (b.logic) return decline("blending or colour mask");
    pvr::rogue::usc::FragBlend fb{};
    fb.color_mask = b.color_mask & 0xfu;
    if (b.enable) {
        const auto factor_ok = [](abi::PipeBlendFactor f) {
            return static_cast<uint32_t>(f) <= static_cast<uint32_t>(abi::PipeBlendFactor::kSrcAlphaSaturate);
        };
        if (b.dual_source()) return decline("blending or colour mask");
        if (!factor_ok(b.src_rgb) || !factor_ok(b.dst_rgb) ||
            !factor_ok(b.src_a) || !factor_ok(b.dst_a))
            return decline("blending or colour mask");
        if (static_cast<uint32_t>(b.eq_rgb) > static_cast<uint32_t>(abi::PipeBlendEq::kMax) ||
            static_cast<uint32_t>(b.eq_a) > static_cast<uint32_t>(abi::PipeBlendEq::kMax))
            return decline("blending or colour mask");
        fb.enable = true;
        fb.src_rgb = static_cast<uint8_t>(b.src_rgb);
        fb.dst_rgb = static_cast<uint8_t>(b.dst_rgb);
        fb.eq_rgb = static_cast<uint8_t>(b.eq_rgb);
        fb.src_a = static_cast<uint8_t>(b.src_a);
        fb.dst_a = static_cast<uint8_t>(b.dst_a);
        fb.eq_a = static_cast<uint8_t>(b.eq_a);
        for (uint32_t k = 0; k < 4u; ++k) fb.color[k] = st.blend_color[k];
    }
    if (st.ds.bounds) return decline("depth bounds");
    if (st.stencil.valid()) return decline("separate stencil target");
    if (st.ds.stencil) {
        const auto& f = st.ds.front;
        const auto& b = st.ds.back;
        if (f.func != b.func || f.fail != b.fail || f.zfail != b.zfail ||
            f.zpass != b.zpass || f.mask != b.mask || f.writemask != b.writemask ||
            f.ref != b.ref)
            return decline("two-sided stencil");
    }
    pvr::rogue::raster::Target tgt{gva, s.width, s.height, s.pitch,
                                   s.fmt == abi::PipeFmt::kB8G8R8A8Unorm};
    if (st.ds.depth_test || st.ds.stencil) {
        uint64_t zgva = 0, zbytes = 0;
        pvr::rogue::raster::DepthFormat zfmt = pvr::rogue::raster::DepthFormat::kNone;
        if (!depth_surface_va(st.zs, zgva, zbytes, zfmt)) return decline("depth target layout or format");
        if (st.zs.width != s.width || st.zs.height != s.height) return decline("depth target size");
        if (st.ds.stencil && st.zs.fmt != abi::PipeFmt::kZ24UnormS8Uint)
            return decline("stencil target format");
        tgt.depth_va = zgva;
        tgt.depth_width = st.zs.width;
        tgt.depth_height = st.zs.height;
        tgt.depth_pitch = st.zs.pitch;
        tgt.depth_fmt = zfmt;
        tgt.depth_test = st.ds.depth_test;
        tgt.depth_write = st.ds.depth_write;
        tgt.depth_func = static_cast<uint8_t>(st.ds.depth_func);
        if (st.ds.stencil) {
            const auto& f = st.ds.front;
            tgt.stencil_test = true;
            tgt.stencil_func = static_cast<uint8_t>(f.func);
            tgt.stencil_fail = static_cast<uint8_t>(f.fail);
            tgt.stencil_zfail = static_cast<uint8_t>(f.zfail);
            tgt.stencil_zpass = static_cast<uint8_t>(f.zpass);
            tgt.stencil_ref = f.ref;
            tgt.stencil_mask = f.mask;
            tgt.stencil_wmask = f.writemask;
        }
    }
    if (st.ms.min_shading > 0.0f) return decline("multisampling or min shading");
    const uint32_t nin = static_cast<uint32_t>(st.fs_ir->inputs.size());
    if (nin > gpu::sw::kMaxRasterInputs) return decline("fragment shader inputs");
    for (const auto& io : st.fs_ir->inputs) {
        if (io.sem != gpu::shader::Sem::kGeneric && io.sem != gpu::shader::Sem::kColor &&
            io.sem != gpu::shader::Sem::kTexCoord && io.sem != gpu::shader::Sem::kFog &&
            io.sem != gpu::shader::Sem::kFragCoord)
            return decline("fragment shader inputs");
    }
    pvr::rogue::raster::TextureState tstates[pvr::rogue::usc::kMaxTextureUnits]{};
    if (st.fs_ir->samplers.size() > pvr::rogue::usc::kMaxTextureUnits)
        return decline("multiple fragment samplers");
    for (const auto& smp : st.fs_ir->samplers) {
        if ((smp.target != gpu::shader::TexTarget::k2D &&
             smp.target != gpu::shader::TexTarget::kRect) ||
            smp.ret != gpu::shader::TexRet::kFloat)
            return decline("fragment sampler target or return type");
        if (smp.unit >= pvr::rogue::usc::kMaxTextureUnits || smp.unit >= P::kMaxUnits)
            return decline("fragment sampler unit");
        const char* why = nullptr;
        if (!make_texture_state(st.tex[1][smp.unit], tstates[smp.unit], why))
            return decline(why);
    }
    static gpu::sw::RasterBatch batch{};
    batch.input = 0u;
    batch.ninputs = nin;
    batch.limit = pvr::rogue::raster::kMaxVertices;
    if (!gpu::sw::prepare_triangles(st, d, batch)) return decline("vertex or primitive setup");
    if (batch.vertices.empty()) return Result::kSubmitted;
    if (batch.clip.w == 0u || batch.clip.h == 0u ||
        batch.clip.x > s.width || batch.clip.w > s.width - batch.clip.x ||
        batch.clip.y > s.height || batch.clip.h > s.height - batch.clip.y)
        return decline("scissor or clipping");
    // Rasterize only the tile range any generated vertex can touch; the
    // per-pixel shader still preserves uncovered pixels in that range.
    float min_x = batch.vertices[0].x, max_x = min_x;
    float min_y = batch.vertices[0].y, max_y = min_y;
    for (const auto& v : batch.vertices) {
        if (v.x < min_x) min_x = v.x;
        if (v.x > max_x) max_x = v.x;
        if (v.y < min_y) min_y = v.y;
        if (v.y > max_y) max_y = v.y;
    }
    const int32_t clip_x0 = static_cast<int32_t>(batch.clip.x);
    const int32_t clip_y0 = static_cast<int32_t>(batch.clip.y);
    const int32_t clip_x1 = clip_x0 + static_cast<int32_t>(batch.clip.w);
    const int32_t clip_y1 = clip_y0 + static_cast<int32_t>(batch.clip.h);
    const float lim_x0 = static_cast<float>(clip_x0 - 2);
    const float lim_x1 = static_cast<float>(clip_x1 + 2);
    const float lim_y0 = static_cast<float>(clip_y0 - 2);
    const float lim_y1 = static_cast<float>(clip_y1 + 2);
    min_x = min_x < lim_x0 ? lim_x0 : (min_x > lim_x1 ? lim_x1 : min_x);
    max_x = max_x < lim_x0 ? lim_x0 : (max_x > lim_x1 ? lim_x1 : max_x);
    min_y = min_y < lim_y0 ? lim_y0 : (min_y > lim_y1 ? lim_y1 : min_y);
    max_y = max_y < lim_y0 ? lim_y0 : (max_y > lim_y1 ? lim_y1 : max_y);
    int32_t bx0 = gpu::fmath::ifloor(min_x) - 2;
    int32_t bx1 = gpu::fmath::ifloor(max_x) + 4;
    int32_t by0 = gpu::fmath::ifloor(min_y) - 2;
    int32_t by1 = gpu::fmath::ifloor(max_y) + 4;
    if (bx0 < clip_x0) bx0 = clip_x0;
    if (bx1 > clip_x1) bx1 = clip_x1;
    if (by0 < clip_y0) by0 = clip_y0;
    if (by1 > clip_y1) by1 = clip_y1;
    if (bx0 >= bx1 || by0 >= by1) return Result::kSubmitted;
    tgt.clip_x = static_cast<uint32_t>(bx0);
    tgt.clip_y = static_cast<uint32_t>(by0);
    tgt.clip_w = static_cast<uint32_t>(bx1 - bx0);
    tgt.clip_h = static_cast<uint32_t>(by1 - by0);
    const uint32_t nverts = static_cast<uint32_t>(batch.vertices.size());
    if ((nverts % 3u) != 0u || nverts > pvr::rogue::raster::kMaxVertices) return decline("vertex batch size");
    const float* extra = nin > 1u ? batch.extra.data() : nullptr;
    if (nin > 1u && (!extra || batch.extra.size() != size_t(nverts) * (nin - 1u) * 4u))
        return decline("varying or vertex range");
    if (!draw_vertices_supported(batch.vertices.data(), nverts, extra, nin)) return decline("varying or vertex range");
    pvr::rogue::usc::FragConsts consts{};
    for (uint32_t b = 0; b < pvr::rogue::usc::FragConsts::kMaxBufs && b < P::kMaxCbufs; ++b) {
        const P::CBuf& cb = st.cb[1][b];
        if (cb.cpu && cb.bytes) {
            consts.data[b] = cb.cpu;
            consts.bytes[b] = cb.bytes;
        }
    }
    pvr::rogue::usc::FragProgram frag{};
    if (!pvr::rogue::usc::compile_fragment(*st.fs_ir, frag, batch.perspective, fb, &consts))
        return decline(frag.why ? frag.why : "fragment shader");
    if (frag.input_count != nin) return decline("fragment shader inputs");
    for (uint32_t i = 0; i < pvr::rogue::usc::kMaxTextureUnits; ++i)
        tgt.tex[i] = tstates[i];
    if (!pvr::rogue::raster::submit(tgt, frag, batch.vertices.data(), nverts, extra)) {
        self->pipe_reason = "raster submit failed";
        return Result::kFailed;
    }
    return Result::kSubmitted;
}

Result hook_clear(fb::FbDev* self, const P::State& st, const P::Clear& c) {
    auto decline = [&](const char* why) {
        self->pipe_reason = why;
        return Result::kDeclined;
    };
    const uint32_t bits = c.mask & ~abi::kPipeClearNoMasks;
    if (!(bits & (abi::kPipeClearColor | abi::kPipeClearDepth | abi::kPipeClearStencil)))
        return decline("non-colour clear");
    if (bits & ~(abi::kPipeClearColor | abi::kPipeClearDepth | abi::kPipeClearStencil))
        return decline("depth/stencil clear bits");
    const bool nomask = (c.mask & abi::kPipeClearNoMasks) != 0u;
    if (bits & abi::kPipeClearColor) {
        if (!pvr::rogue::rt::ready()) return decline("runtime not ready");
        if (st.ncolor != 1u) return decline("multiple render targets");
        if (!clear_surface_supported(st, st.color[0])) return decline("clear target layout or format");
    }
    // Validate a depth/stencil clear before any side effects.
    pvr::rogue::raster::DepthFormat zfmt = pvr::rogue::raster::DepthFormat::kNone;
    const P::Surface* zs = nullptr;
    uint64_t zgva = 0;
    uint32_t clipx = 0, clipy = 0, clipw = 0, cliph = 0;
    const bool cd = (bits & abi::kPipeClearDepth) && (nomask || st.ds.depth_write);
    const uint8_t smask = (bits & abi::kPipeClearStencil)
                              ? (nomask ? 0xff : st.ds.front.writemask)
                              : 0;
    if ((bits & abi::kPipeClearDepth) || smask) {
        if (st.stencil.valid()) return decline("separate stencil target");
        const P::Surface& z = st.zs;
        if (!z.valid() || z.samples != 1u || z.tiling || z.driver_zs) return decline("depth clear target");
        if (z.level != 0u || z.layer != 0u || z.layers != 1u || z.target != abi::PipeTexTarget::k2D)
            return decline("depth clear target");
        uint32_t bpp = 0;
        if (z.fmt == abi::PipeFmt::kZ24UnormS8Uint) zfmt = pvr::rogue::raster::DepthFormat::kZ24Unorm, bpp = 4u;
        else if (z.fmt == abi::PipeFmt::kZ32Float) zfmt = pvr::rogue::raster::DepthFormat::kZ32Float, bpp = 4u;
        else if (z.fmt == abi::PipeFmt::kZ16Unorm) zfmt = pvr::rogue::raster::DepthFormat::kZ16Unorm, bpp = 2u;
        else return decline("depth clear format");
        if (smask != 0 && z.fmt != abi::PipeFmt::kZ24UnormS8Uint) return decline("stencil clear format");
        if (z.width == 0u || z.height == 0u || z.pitch < z.width * bpp || (z.pitch % bpp) != 0u)
            return decline("depth clear layout");
        const uint64_t bytes = uint64_t{z.pitch} * z.height;
        if (z.mem.vram == 0u || z.mem.size < bytes || !pvr::rogue::rt::host_to_gpu(z.mem.vram, bytes, zgva))
            return decline("depth clear mapping");
        uint32_t x0 = 0, y0 = 0, x1 = z.width, y1 = z.height;
        if (st.scissor_en) {
            const uint32_t sx0 = st.scissor.x, sy0 = st.scissor.y;
            const uint32_t sx1 = sx0 + st.scissor.w, sy1 = sy0 + st.scissor.h;
            if (sx0 > x0) x0 = sx0;
            if (sy0 > y0) y0 = sy0;
            if (sx1 < x1) x1 = sx1;
            if (sy1 < y1) y1 = sy1;
        }
        if (x0 >= x1 || y0 >= y1) {
            zs = nullptr; // nothing to clear; handled
        } else {
            clipx = x0; clipy = y0; clipw = x1 - x0; cliph = y1 - y0;
            zs = &z;
        }
    }
    const bool want_color = (bits & abi::kPipeClearColor) != 0u;
    const bool want_depth = cd && zs != nullptr;
    if (!want_color && !want_depth && smask == 0u) return Result::kSubmitted;

    // Prefer one full-screen hardware raster draw for the colour and depth
    // clear (the TQ_3D colour clear stays as a fallback).
    const P::Surface& cs = st.color[0];
    bool gpu_clear = kEnableGpuClear && pvr::rogue::raster::ready() && st.ncolor == 1u &&
                     smask == 0u && clear_surface_supported(st, cs) &&
                     cs.width <= 4096u && cs.height <= 4096u;
    if (want_depth && smask == 0u) {
        const P::Surface& z = *zs;
        const uint32_t dbpp = zfmt == pvr::rogue::raster::DepthFormat::kZ16Unorm ? 2u : 4u;
        if (z.width != cs.width || z.height != cs.height ||
            (z.width & 15u) != 0u || (z.height & 15u) != 0u ||
            z.pitch != z.width * dbpp || (zgva & 15u) != 0u || (zgva >> 40) != 0u)
            gpu_clear = false;
    }
    if (gpu_clear) {
        uint64_t cgva = 0;
        const uint64_t cbytes = uint64_t{cs.pitch} * cs.height;
        if (!pvr::rogue::rt::host_to_gpu(cs.mem.vram, cbytes, cgva)) return decline("clear target mapping");
        static pvr::rogue::usc::FragProgram clear_color_frag{}, clear_depth_frag{};
        static bool color_compiled = false, depth_compiled = false;
        if (!color_compiled) color_compiled = build_clear_program(true, clear_color_frag);
        if (!depth_compiled) depth_compiled = build_clear_program(false, clear_depth_frag);
        const pvr::rogue::usc::FragProgram& frag = want_color ? clear_color_frag : clear_depth_frag;
        if ((want_color && !color_compiled) || (!want_color && !depth_compiled))
            return decline("clear shader");
        pvr::rogue::raster::Target tgt{cgva, cs.width, cs.height, cs.pitch,
                                       cs.fmt == abi::PipeFmt::kB8G8R8A8Unorm};
        if (want_depth) {
            const P::Surface& z = *zs;
            const float d = close_f(c.depth, c.depth)
                ? (c.depth < 0.0f ? 0.0f : c.depth > 1.0f ? 1.0f : c.depth) : 0.0f;
            tgt.depth_va = zgva;
            tgt.depth_width = z.width;
            tgt.depth_height = z.height;
            tgt.depth_pitch = z.pitch;
            tgt.depth_fmt = zfmt;
            tgt.depth_test = true;
            tgt.depth_write = true;
            tgt.depth_func = 7u; // ALWAYS: overwrite depth, preserving packed stencil
            tgt.clip_x = clipx;
            tgt.clip_y = clipy;
            tgt.clip_w = clipw;
            tgt.clip_h = cliph;
            gpu::sw::RasterVertex qv[6]{};
            const float qp[6][2] = {{0.0f, 0.0f}, {float(tgt.width), 0.0f},
                                    {float(tgt.width), float(tgt.height)},
                                    {float(tgt.width), float(tgt.height)},
                                    {0.0f, float(tgt.height)}, {0.0f, 0.0f}};
            const float col[4] = {want_color ? c.color[0] : 0.0f,
                                  want_color ? c.color[1] : 0.0f,
                                  want_color ? c.color[2] : 0.0f,
                                  want_color ? c.color[3] : 1.0f};
            for (uint32_t i = 0; i < 6u; ++i) {
                qv[i].x = qp[i][0];
                qv[i].y = qp[i][1];
                qv[i].z = d;
                qv[i].inv_w = 1.0f;
                for (uint32_t k = 0; k < 4u; ++k) qv[i].value[k] = col[k];
            }
            if (!pvr::rogue::raster::submit(tgt, frag, qv, 6u)) {
                self->pipe_reason = "raster clear failed";
                return Result::kFailed;
            }
            return Result::kSubmitted;
        }
        gpu::sw::RasterVertex qv[6]{};
        const float qp[6][2] = {{0.0f, 0.0f}, {float(tgt.width), 0.0f},
                                {float(tgt.width), float(tgt.height)},
                                {float(tgt.width), float(tgt.height)},
                                {0.0f, float(tgt.height)}, {0.0f, 0.0f}};
        for (uint32_t i = 0; i < 6u; ++i) {
            qv[i].x = qp[i][0];
            qv[i].y = qp[i][1];
            qv[i].z = 0.5f;
            qv[i].inv_w = 1.0f;
            for (uint32_t k = 0; k < 4u; ++k) qv[i].value[k] = c.color[k];
        }
        if (!pvr::rogue::raster::submit(tgt, frag, qv, 6u)) {
            self->pipe_reason = "raster clear failed";
            return Result::kFailed;
        }
        return Result::kSubmitted;
    }

    if (want_color) {
        uint8_t px[16]{};
        if (!gpu::sw::sw_pack_clear(cs.fmt, c, px)) return decline("clear format pack");
        uint32_t word = 0;
        __builtin_memcpy(&word, px, sizeof(word));
        const uint64_t bytes = uint64_t{cs.pitch} * cs.height;
        uint64_t gva = 0;
        if (!pvr::rogue::rt::host_to_gpu(cs.mem.vram, bytes, gva)) return decline("clear target mapping");
        if (!pvr::rogue::rt::submit_clear_rgba8(gva, cs.width, cs.height, cs.pitch, word)) {
            self->pipe_reason = "TQ_3D clear failed";
            return Result::kFailed;
        }
    }
    if (zs && (want_depth || smask)) {
        const P::Surface& z = *zs;
        const float d = close_f(c.depth, c.depth) ? (c.depth < 0.0f ? 0.0f : c.depth > 1.0f ? 1.0f : c.depth) : 0.0f;
        uint8_t* const base = reinterpret_cast<uint8_t*>(static_cast<uintptr_t>(z.mem.vram));
        const uint32_t bpp = zfmt == pvr::rogue::raster::DepthFormat::kZ16Unorm ? 2u : 4u;
        uint32_t bits24 = 0;
        if (zfmt == pvr::rogue::raster::DepthFormat::kZ24Unorm || zfmt == pvr::rogue::raster::DepthFormat::kZ32Float) {
            const float dc = d <= 0.0f ? 0.0f : d >= 1.0f ? 1.0f : d;
            if (zfmt == pvr::rogue::raster::DepthFormat::kZ24Unorm)
                bits24 = static_cast<uint32_t>(static_cast<double>(dc) * 16777215.0 + 0.5) & 0xffffffu;
            else {
                volatile float fd = dc;
                (void)fd;
                __builtin_memcpy(&bits24, &dc, 4u);
            }
        }
        uint16_t bits16 = 0;
        if (zfmt == pvr::rogue::raster::DepthFormat::kZ16Unorm) {
            const float dc = d <= 0.0f ? 0.0f : d >= 1.0f ? 1.0f : d;
            bits16 = static_cast<uint16_t>(static_cast<uint32_t>(dc * 65535.0f + 0.5f));
        }
        for (uint32_t y = clipy; y < clipy + cliph; ++y) {
            uint8_t* row = base + uint64_t{y} * z.pitch + uint64_t{clipx} * bpp;
            if (zfmt == pvr::rogue::raster::DepthFormat::kZ16Unorm) {
                for (uint32_t x = 0; x < clipw; ++x)
                    __builtin_memcpy(row + x * 2u, &bits16, 2u);
            } else if (zfmt == pvr::rogue::raster::DepthFormat::kZ24Unorm) {
                for (uint32_t x = 0; x < clipw; ++x) {
                    uint32_t w = 0;
                    __builtin_memcpy(&w, row + x * 4u, 4u);
                    w = pvr::rogue::z24s8_clear_word(w, cd, bits24, c.stencil, smask);
                    __builtin_memcpy(row + x * 4u, &w, 4u);
                }
            } else {
                for (uint32_t x = 0; x < clipw; ++x)
                    __builtin_memcpy(row + x * 4u, &bits24, 4u);
            }
        }
        uint32_t wfirst = 0;
        if (clipw && cliph && zfmt == pvr::rogue::raster::DepthFormat::kZ24Unorm)
            __builtin_memcpy(&wfirst, base + uint64_t{clipy} * z.pitch + uint64_t{clipx} * 4u, 4u);
        const uint64_t bytes = uint64_t{z.pitch} * z.height;
        uint64_t gva = 0;
        if (!pvr::rogue::rt::host_to_gpu(z.mem.vram, bytes, gva) ||
            !pvr::rogue::rt::flush_gpu_range(gva, bytes)) {
            self->pipe_reason = "depth clear flush failed";
            return Result::kFailed;
        }
    }
    return Result::kSubmitted;
}

bool hook_flush(fb::FbDev*, bool) {
    pvr::rogue::rt::wait_idle();
    return true;
}

bool hook_resolve(fb::FbDev*, uintptr_t start, uint64_t bytes) {
    pvr::rogue::rt::wait_idle();
    uint64_t gva = 0;
    if (bytes && pvr::rogue::rt::host_to_gpu(start, bytes, gva))
        (void)pvr::rogue::rt::flush_gpu_range(gva, bytes);
    return true;
}

void hook_discard(fb::FbDev*, uintptr_t start, uint64_t bytes) {
    uint64_t gva = 0;
    if (bytes && pvr::rogue::rt::host_to_gpu(start, bytes, gva))
        (void)pvr::rogue::rt::flush_gpu_range(gva, bytes);
}

void hook_wait_idle(fb::FbDev*) { pvr::rogue::rt::wait_idle(); }
void hook_stop(fb::FbDev*) { pvr::rogue::rt::wait_idle(); }

void hook_caps(fb::FbDev*, abi::PipeCaps& c) {
    c.level          = static_cast<uint32_t>(abi::PipeLevel::kSm3);
    c.hw_level       = c.level;
    c.features       = abi::kPipeFeatHw | abi::kPipeFeatFallback;
    c.max_tex_size   = 4096u;
    c.max_fs_units   = 16u;
    c.max_vs_units   = 0u;
    c.max_targets    = 1u;
    c.max_attribs    = 16u;
    c.max_varyings   = 16u;
    c.max_cbuf_vec4s = 256u;
    c.max_temps      = 32u;
    c.max_point_size = 0x42800000u; // 64.0f
    c.max_line_width = 0x41800000u; // 16.0f
    c.sample_counts  = 1u;
}

bool hook_sys_take(fb::FbDev* self, uint64_t bytes, uint64_t& off, uint8_t*& cpu) {
    if (!self || !self->sys_limit || bytes == 0 || self->sys_used > self->sys_limit) return false;
    if (bytes > self->sys_limit - self->sys_used) return false;
    if (!pvr::rogue::rt::sys_take(bytes, off, cpu)) return false;
    const uint64_t size = pvr::rogue::rt::sys_size_for(off);
    if (!size || size > self->sys_limit - self->sys_used) {
        pvr::rogue::rt::sys_give(off);
        off = 0;
        cpu = nullptr;
        return false;
    }
    self->sys_used += size;
    return true;
}

void hook_sys_give(fb::FbDev* self, uint64_t off) {
    const uint64_t size = pvr::rogue::rt::sys_size_for(off);
    pvr::rogue::rt::sys_give(off);
    if (self && size && self->sys_used >= size) self->sys_used -= size;
}

bool hook_sys_map(fb::FbDev*, const uint64_t* bus, uint32_t count, uint32_t page, uint8_t* cpu, uint64_t& off) {
    return pvr::rogue::rt::sys_map(bus, count, page, cpu, off);
}

void hook_sys_unmap(fb::FbDev*, uint64_t off) { pvr::rogue::rt::sys_unmap(off); }

} // namespace

namespace pvr::rogue {

void pipe_attach(fb::FbDev& display) {
    if (!rt::ready()) return;
    display.pipe_caps          = hook_caps;
    display.pipe_raster        = hook_raster;
    display.pipe_raster_clear  = hook_clear;
    display.pipe_raster_flush  = hook_flush;
    display.pipe_resolve_host  = hook_resolve;
    display.pipe_discard_host  = hook_discard;
    display.hw_sys_take        = hook_sys_take;
    display.hw_sys_give        = hook_sys_give;
    display.hw_sys_map         = hook_sys_map;
    display.hw_sys_unmap       = hook_sys_unmap;
    display.hw_wait_idle       = hook_wait_idle;
    display.hw_stop            = hook_stop;
    g_screen = {};
    if (display.fb_dma && display.pixels && display.bpp == 32u &&
        display.width && display.height && display.width <= 4096u && display.height <= 4096u &&
        display.pitch >= display.width * 4u && (display.pitch & 7u) == 0u) {
        const uint64_t bytes = uint64_t{display.pitch} * display.height;
        uint64_t off = 0, gva = 0;
        if (bytes <= display.fb_bytes &&
            rt::sys_map_phys(display.fb_dma, bytes,
                             reinterpret_cast<uint8_t*>(const_cast<uint32_t*>(display.pixels)), off, gva)) {
            (void)rt::mmu_sync_cache();
            g_screen.ready = true;
            g_screen.gpu_va = gva;
            g_screen.width = display.width;
            g_screen.height = display.height;
            g_screen.pitch = display.pitch;
        }
    }
    display.pipe_raster_present = kEnableGpuPresent && g_screen.ready ? hook_present : nullptr;
    display.sys_used           = 0;
    display.sys_max_addr       = uint64_t{1} << 40;
    display.sys_reach          = rt::sys_va_size();
    display.hw_3d_accel        = true;
    display.hw_stencil         = true;
    display.hw_depth24         = true;
    display.pipe_tex_sys       = true;
    display.hw_info            = "pvr-rogue-raster";
}

} // namespace pvr::rogue
