// ARM Mali Midgard (JM v4/v5) 3D, compute, and 2D-via-3D pipe backend for gpu-srv
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/mali-midgard/pipe.h"

namespace fb::midgard {

namespace {

constexpr uint32_t kDescArenaBytes = 256u << 10; // 256 KiB descriptor arena
constexpr uint32_t kTilerHeapBytes = 512u << 10; // 512 KiB tiler heap
constexpr uint32_t kPolyListBytes  = 128u << 10; // 128 KiB polygon list
constexpr uint32_t kTlsBytes       = 128u << 10; // 128 KiB TLS/WLS pool
constexpr uint32_t kVarPosBytes    = 256u << 10; // 256 KiB vertex position & varying buffer

constexpr uint64_t align_up(uint64_t v, uint64_t a) { return (v + a - 1u) & ~(a - 1u); }

MidgardPipe* g_pipe = nullptr;

struct ColorFmtMap {
    desc::ColorInternalFmt internal;
    desc::ColorWriteFmt    wb_v5;
    uint8_t                wb_v4;
    uint32_t               swizzle;
    uint32_t               pixel_fmt;
    bool                   srgb;
    uint32_t               bpp;
};

bool map_color_fmt(abi::PipeFmt f, ColorFmtMap& out) {
    using P = abi::PipeFmt;
    switch (f) {
    case P::kR8G8B8A8Unorm:
        out = {desc::ColorInternalFmt::kR8G8B8A8, desc::ColorWriteFmt::kR8G8B8A8, uint8_t(desc::ColorWriteFmt::kR8G8B8A8),
               desc::kSwzRgba, desc::pack_pixel_fmt(desc::kSwzRgba, desc::kFmtRgba8Unorm), false, 4u};
        return true;
    case P::kB8G8R8A8Unorm:
        out = {desc::ColorInternalFmt::kR8G8B8A8, desc::ColorWriteFmt::kR8G8B8A8, uint8_t(desc::ColorWriteFmt::kR8G8B8A8),
               desc::kSwzBgra, desc::pack_pixel_fmt(desc::kSwzBgra, desc::kFmtRgba8Unorm), false, 4u};
        return true;
    case P::kR8G8B8A8Srgb:
        out = {desc::ColorInternalFmt::kR8G8B8A8, desc::ColorWriteFmt::kR8G8B8A8, uint8_t(desc::ColorWriteFmt::kR8G8B8A8),
               desc::kSwzRgba, desc::pack_pixel_fmt(desc::kSwzRgba, desc::kFmtRgba8Unorm, true), true, 4u};
        return true;
    case P::kB8G8R8A8Srgb:
        out = {desc::ColorInternalFmt::kR8G8B8A8, desc::ColorWriteFmt::kR8G8B8A8, uint8_t(desc::ColorWriteFmt::kR8G8B8A8),
               desc::kSwzBgra, desc::pack_pixel_fmt(desc::kSwzBgra, desc::kFmtRgba8Unorm, true), true, 4u};
        return true;
    case P::kB5G6R5Unorm:
        out = {desc::ColorInternalFmt::kR5G6B5A0, desc::ColorWriteFmt::kR5G6B5, uint8_t(desc::ColorWriteFmt::kR5G6B5),
               desc::kSwzBgr1, desc::pack_pixel_fmt(desc::kSwzBgr1, desc::kFmtRgb565), false, 2u};
        return true;
    case P::kB5G5R5A1Unorm:
        out = {desc::ColorInternalFmt::kR5G5B5A1, desc::ColorWriteFmt::kR5G5B5A1, uint8_t(desc::ColorWriteFmt::kR5G5B5A1),
               desc::kSwzBgra, desc::pack_pixel_fmt(desc::kSwzBgra, desc::kFmtRgb5A1), false, 2u};
        return true;
    case P::kB4G4R4A4Unorm:
        out = {desc::ColorInternalFmt::kR4G4B4A4, desc::ColorWriteFmt::kR4G4B4A4, uint8_t(desc::ColorWriteFmt::kR4G4B4A4),
               desc::kSwzBgra, desc::pack_pixel_fmt(desc::kSwzBgra, desc::kFmtRgba4Unorm), false, 2u};
        return true;
    case P::kR10G10B10A2Unorm:
        out = {desc::ColorInternalFmt::kR10G10B10A2, desc::ColorWriteFmt::kR10G10B10A2, uint8_t(desc::ColorWriteFmt::kR10G10B10A2),
               desc::kSwzRgba, desc::pack_pixel_fmt(desc::kSwzRgba, desc::kFmtRgb10A2), false, 4u};
        return true;
    case P::kR8Unorm:
        out = {desc::ColorInternalFmt::kR8G8B8A8, desc::ColorWriteFmt::kR8, uint8_t(desc::ColorWriteFmt::kR8),
               desc::kSwzR001, desc::pack_pixel_fmt(desc::kSwzR001, desc::kFmtR8Unorm), false, 1u};
        return true;
    case P::kR8G8Unorm:
        out = {desc::ColorInternalFmt::kR8G8B8A8, desc::ColorWriteFmt::kR8G8, uint8_t(desc::ColorWriteFmt::kR8G8),
               desc::kSwzRg01, desc::pack_pixel_fmt(desc::kSwzRg01, desc::kFmtRg8Unorm), false, 2u};
        return true;
    case P::kR16Float:
        out = {desc::ColorInternalFmt::kRaw16, desc::ColorWriteFmt::kRaw16, desc::kV4ColorFmt1x16,
               desc::kSwzR001, desc::pack_pixel_fmt(desc::kSwzR001, desc::kFmtR16F), false, 2u};
        return true;
    case P::kR16G16Float:
        out = {desc::ColorInternalFmt::kRaw32, desc::ColorWriteFmt::kRaw32, desc::kV4ColorFmt2x16,
               desc::kSwzRg01, desc::pack_pixel_fmt(desc::kSwzRg01, desc::kFmtRg16F), false, 4u};
        return true;
    case P::kR16G16B16A16Float:
        out = {desc::ColorInternalFmt::kRaw64, desc::ColorWriteFmt::kRaw64, desc::kV4ColorFmt4x16,
               desc::kSwzRgba, desc::pack_pixel_fmt(desc::kSwzRgba, desc::kFmtRgba16F), false, 8u};
        return true;
    case P::kR32Float:
        out = {desc::ColorInternalFmt::kRaw32, desc::ColorWriteFmt::kRaw32, desc::kV4ColorFmt1x32,
               desc::kSwzR001, desc::pack_pixel_fmt(desc::kSwzR001, desc::kFmtR32F), false, 4u};
        return true;
    case P::kR32G32B32A32Float:
        out = {desc::ColorInternalFmt::kRaw128, desc::ColorWriteFmt::kRaw128, desc::kV4ColorFmt4x32,
               desc::kSwzRgba, desc::pack_pixel_fmt(desc::kSwzRgba, desc::kFmtRgba32F), false, 16u};
        return true;
    default:
        return false;
    }
}

bool map_zs_fmt(abi::PipeFmt f, desc::ZsFmt& zsf, desc::ZInternalFmt& zint) {
    switch (f) {
    case abi::PipeFmt::kZ16Unorm:
        zsf = desc::ZsFmt::kD16;
        zint = desc::ZInternalFmt::kD16;
        return true;
    case abi::PipeFmt::kZ24UnormS8Uint:
        zsf = desc::ZsFmt::kD24S8;
        zint = desc::ZInternalFmt::kD24;
        return true;
    case abi::PipeFmt::kZ32Float:
    case abi::PipeFmt::kZ32FloatS8X24Uint:
        zsf = desc::ZsFmt::kD32;
        zint = desc::ZInternalFmt::kD32;
        return true;
    default:
        return false;
    }
}

bool map_draw_mode(abi::PipePrim p, desc::DrawMode& out) {
    switch (p) {
    case abi::PipePrim::kPoints:        out = desc::DrawMode::kPoints; return true;
    case abi::PipePrim::kLines:         out = desc::DrawMode::kLines; return true;
    case abi::PipePrim::kLineStrip:     out = desc::DrawMode::kLineStrip; return true;
    case abi::PipePrim::kLineLoop:      out = desc::DrawMode::kLineLoop; return true;
    case abi::PipePrim::kTriangles:     out = desc::DrawMode::kTriangles; return true;
    case abi::PipePrim::kTriangleStrip: out = desc::DrawMode::kTriangleStrip; return true;
    case abi::PipePrim::kTriangleFan:   out = desc::DrawMode::kTriangleFan; return true;
    case abi::PipePrim::kQuads:         out = desc::DrawMode::kQuads; return true;
    default: return false;
    }
}

desc::Func map_cmp(abi::PipeCompare c) {
    switch (c) {
    case abi::PipeCompare::kNever:        return desc::Func::kNever;
    case abi::PipeCompare::kLess:         return desc::Func::kLess;
    case abi::PipeCompare::kEqual:        return desc::Func::kEqual;
    case abi::PipeCompare::kLessEqual:    return desc::Func::kLequal;
    case abi::PipeCompare::kGreater:      return desc::Func::kGreater;
    case abi::PipeCompare::kNotEqual:     return desc::Func::kNotEqual;
    case abi::PipeCompare::kGreaterEqual: return desc::Func::kGequal;
    default:                              return desc::Func::kAlways;
    }
}

desc::StencilOp map_stencil_op(abi::PipeStencilOp s) {
    switch (s) {
    case abi::PipeStencilOp::kKeep:     return desc::StencilOp::kKeep;
    case abi::PipeStencilOp::kZero:     return desc::StencilOp::kZero;
    case abi::PipeStencilOp::kReplace:  return desc::StencilOp::kReplace;
    case abi::PipeStencilOp::kIncrSat:  return desc::StencilOp::kIncrSat;
    case abi::PipeStencilOp::kDecrSat:  return desc::StencilOp::kDecrSat;
    case abi::PipeStencilOp::kInvert:   return desc::StencilOp::kInvert;
    case abi::PipeStencilOp::kIncrWrap: return desc::StencilOp::kIncrWrap;
    case abi::PipeStencilOp::kDecrWrap: return desc::StencilOp::kDecrWrap;
    default:                            return desc::StencilOp::kKeep;
    }
}

desc::WrapMode map_wrap(abi::PipeWrap w) {
    switch (w) {
    case abi::PipeWrap::kRepeat:            return desc::WrapMode::kRepeat;
    case abi::PipeWrap::kMirroredRepeat:    return desc::WrapMode::kMirroredRepeat;
    case abi::PipeWrap::kClampToEdge:       return desc::WrapMode::kClampToEdge;
    case abi::PipeWrap::kClamp:             return desc::WrapMode::kClamp;
    case abi::PipeWrap::kClampToBorder:     return desc::WrapMode::kClampToBorder;
    case abi::PipeWrap::kMirrorClampToEdge: return desc::WrapMode::kMirroredClampToEdge;
    default:                                return desc::WrapMode::kClampToEdge;
    }
}

uint32_t map_attrib_pixel_fmt(abi::PipeFmt f) {
    switch (f) {
    case abi::PipeFmt::kR32Float:          return desc::pack_pixel_fmt(desc::kSwzR001, desc::kFmtR32F);
    case abi::PipeFmt::kR32G32Float:       return desc::pack_pixel_fmt(desc::kSwzRg01, desc::kFmtRg32F);
    case abi::PipeFmt::kR32G32B32Float:    return desc::pack_pixel_fmt(desc::kSwzRgb1, desc::kFmtRgb32F);
    case abi::PipeFmt::kR32G32B32A32Float: return desc::pack_pixel_fmt(desc::kSwzRgba, desc::kFmtRgba32F);
    case abi::PipeFmt::kR8G8B8A8Unorm:     return desc::pack_pixel_fmt(desc::kSwzRgba, desc::kFmtRgba8Unorm);
    case abi::PipeFmt::kB8G8R8A8Unorm:     return desc::pack_pixel_fmt(desc::kSwzBgra, desc::kFmtRgba8Unorm);
    case abi::PipeFmt::kR16G16Float:       return desc::pack_pixel_fmt(desc::kSwzRg01, desc::kFmtRg16F);
    case abi::PipeFmt::kR16G16B16A16Float: return desc::pack_pixel_fmt(desc::kSwzRgba, desc::kFmtRgba16F);
    case abi::PipeFmt::kR32Uint:           return desc::pack_pixel_fmt(desc::kSwzR001, desc::kFmtR32Ui);
    case abi::PipeFmt::kR32Sint:           return desc::pack_pixel_fmt(desc::kSwzR001, desc::kFmtR32I);
    default:                               return desc::pack_pixel_fmt(desc::kSwzRgba, desc::kFmtRgba32F);
    }
}

uint32_t pack_clear_rgba8(const float c[4], bool bgra) {
    auto u8 = [](float v) -> uint32_t {
        if (v <= 0.0f) return 0u;
        if (v >= 1.0f) return 255u;
        return static_cast<uint32_t>(v * 255.0f + 0.5f);
    };
    const uint32_t r = u8(c[0]), g = u8(c[1]), b = u8(c[2]), a = u8(c[3]);
    return bgra ? ((a << 24) | (r << 16) | (g << 8) | b) : ((a << 24) | (b << 16) | (g << 8) | r);
}

uint32_t encode_blend_chan(abi::PipeBlendFactor src, abi::PipeBlendFactor dst, abi::PipeBlendEq eq) {
    using F = abi::PipeBlendFactor;
    if (eq == abi::PipeBlendEq::kAdd && src == F::kSrcAlpha && dst == F::kOneMinusSrcAlpha) {
        return desc::pack_blend_fn(desc::BlendOpA::kDst, false, desc::BlendOpB::kSrcMinusDst, false,
                                   desc::BlendOpC::kSrcAlpha, false);
    }
    if (eq == abi::PipeBlendEq::kAdd && src == F::kOne && dst == F::kOne) {
        return desc::pack_blend_fn(desc::BlendOpA::kSrc, false, desc::BlendOpB::kDst, false,
                                   desc::BlendOpC::kZero, true);
    }
    if (eq == abi::PipeBlendEq::kAdd && src == F::kOne && dst == F::kOneMinusSrcAlpha) {
        return desc::pack_blend_fn(desc::BlendOpA::kSrc, false, desc::BlendOpB::kDst, false,
                                   desc::BlendOpC::kSrcAlpha, true);
    }
    if (eq == abi::PipeBlendEq::kAdd && src == F::kZero && dst == F::kSrcColor) {
        return desc::pack_blend_fn(desc::BlendOpA::kZero, false, desc::BlendOpB::kDst, false,
                                   desc::BlendOpC::kSrc, false);
    }
    if (eq == abi::PipeBlendEq::kAdd && src == F::kDstColor && dst == F::kZero) {
        return desc::pack_blend_fn(desc::BlendOpA::kZero, false, desc::BlendOpB::kSrc, false,
                                   desc::BlendOpC::kDst, false);
    }
    if (eq == abi::PipeBlendEq::kSubtract && src == F::kOne && dst == F::kOne) {
        return desc::pack_blend_fn(desc::BlendOpA::kZero, false, desc::BlendOpB::kSrcMinusDst, false,
                                   desc::BlendOpC::kZero, true);
    }
    return desc::kBlendFnReplace;
}

uint32_t pack_pipe_blend_eq(const gpu::pipe::Blend& b) {
    if (!b.enable) return desc::pack_blend_eq(desc::kBlendFnReplace, desc::kBlendFnReplace, b.color_mask);
    const uint32_t rgb = encode_blend_chan(b.src_rgb, b.dst_rgb, b.eq_rgb);
    const uint32_t alp = encode_blend_chan(b.src_a, b.dst_a, b.eq_a);
    return desc::pack_blend_eq(rgb, alp, b.color_mask);
}

uint8_t map_swizzle_chan(uint8_t s) {
    switch (s) {
    case abi::kPipeSwzR: return desc::kChanR;
    case abi::kPipeSwzG: return desc::kChanG;
    case abi::kPipeSwzB: return desc::kChanB;
    case abi::kPipeSwzA: return desc::kChanA;
    case abi::kPipeSwz0: return desc::kChan0;
    default:             return desc::kChan1;
    }
}

} // namespace

bool MidgardPipe::init(MidgardDevice& d, FbDev& fb) {
    shutdown();
    dev = &d;
    display = &fb;

    // Map display framebuffer VRAM into AS0 at kPipeVaBase if physically contiguous DMA PA is present.
    vram_bytes_ = fb.vram_bytes & ~uint64_t(kPageSize - 1u);
    if (fb.fb_dma && vram_bytes_) {
        const uint64_t base_pa = fb.fb_dma & ~uint64_t(kPageSize - 1u);
        if (!d.map_contig(kPipeVaBase, base_pa, vram_bytes_, kBoMapRw)) {
            return shutdown(), fail("map display VRAM in AS0");
        }
    }

    if (!sys_heap_.init(vram_bytes_ + kPageSize, kPipeSysReach)) {
        return shutdown(), fail("init Midgard sys heap");
    }

    const bool ok =
        d.alloc_bo(kDescArenaBytes, kBoMapUncached, desc_bo_) &&
        d.alloc_bo(kTilerHeapBytes, kBoMapRw, tiler_heap_bo_) &&
        d.alloc_bo(kPolyListBytes,  kBoMapRw, poly_list_bo_) &&
        d.alloc_bo(kTlsBytes,       kBoMapRw, tls_bo_) &&
        d.alloc_bo(kVarPosBytes,    kBoMapRw, var_pos_bo_);
    if (!ok) {
        return shutdown(), fail("alloc Midgard persistent arenas");
    }

    desc_pos_ = 0u;
    ready_ = true;
    return true;
}

void MidgardPipe::shutdown() {
    if (dev) {
        while (sys_maps_.size()) {
            SysMap m = sys_maps_.back();
            sys_maps_.pop();
            if (m.owned) dev->free_bo(m.bo);
            else dev->unmap(va_of(m.off), m.size);
        }
        if (vram_bytes_) dev->unmap(kPipeVaBase, vram_bytes_);
        dev->free_bo(desc_bo_);
        dev->free_bo(tiler_heap_bo_);
        dev->free_bo(poly_list_bo_);
        dev->free_bo(tls_bo_);
        dev->free_bo(var_pos_bo_);
    }
    sys_maps_.reset();
    sys_heap_.reset();
    ready_ = false;
    vram_bytes_ = 0u;
    if (g_pipe == this) g_pipe = nullptr;
}

// ---- System & Shared Memory Mapping Hooks ----

bool MidgardPipe::sys_take(uint64_t bytes, uint64_t& off, uint8_t*& cpu, uint64_t& size) {
    if (!ready_ || !bytes) return false;
    const uint64_t sz = align_up(bytes, kPageSize);
    if (sz > kMaxDmaChunkBytes) return false;
    const uint64_t o = sys_heap_.alloc(sz, kPageSize);
    if (!o) return false;
    MidgardBo bo;
    if (!dev->alloc_bo_at(va_of(o), sz, kBoMapRw, bo)) {
        sys_heap_.release(o, sz);
        return false;
    }
    SysMap m{o, sz, bo.cpu, bo, true};
    if (!sys_maps_.push(m)) {
        dev->free_bo(bo);
        sys_heap_.release(o, sz);
        return false;
    }
    off = o;
    cpu = bo.cpu;
    size = sz;
    return true;
}

uint64_t MidgardPipe::sys_give(uint64_t off) {
    for (size_t i = 0; i < sys_maps_.size(); ++i) {
        if (sys_maps_[i].off == off && sys_maps_[i].owned) {
            const uint64_t sz = sys_maps_[i].size;
            dev->free_bo(sys_maps_[i].bo);
            sys_heap_.release(off, sz);
            sys_maps_[i] = sys_maps_.back();
            sys_maps_.pop();
            return sz;
        }
    }
    return 0u;
}

bool MidgardPipe::sys_map(const uint64_t* bus, uint32_t count, uint32_t page, uint8_t* cpu, uint64_t& off) {
    if (!ready_ || !bus || !count || (page % kPageSize) != 0u) return false;
    const uint32_t sub = page / kPageSize;
    const size_t n4k = size_t(count) * sub;
    const uint64_t sz = uint64_t(n4k) * kPageSize;
    const uint64_t o = sys_heap_.alloc(sz, kPageSize);
    if (!o) return false;
    bool ok = false;
    if (sub == 1u) {
        ok = dev->map_pages(va_of(o), bus, n4k, kBoMapRw);
    } else {
        auto* pa4k = static_cast<uint64_t*>(usr::malloc(sizeof(uint64_t) * n4k));
        if (pa4k) {
            for (uint32_t i = 0; i < count; ++i)
                for (uint32_t s = 0; s < sub; ++s) pa4k[size_t(i) * sub + s] = bus[i] + uint64_t(s) * kPageSize;
            ok = dev->map_pages(va_of(o), pa4k, n4k, kBoMapRw);
            usr::free(pa4k);
        }
    }
    if (!ok || !sys_maps_.push(SysMap{o, sz, cpu, MidgardBo{}, false})) {
        if (ok) dev->unmap(va_of(o), sz);
        sys_heap_.release(o, sz);
        return false;
    }
    off = o;
    return true;
}

void MidgardPipe::sys_unmap(uint64_t off) {
    for (size_t i = 0; i < sys_maps_.size(); ++i) {
        if (sys_maps_[i].off == off && !sys_maps_[i].owned) {
            const uint64_t sz = sys_maps_[i].size;
            dev->unmap(va_of(off), sz);
            sys_heap_.release(off, sz);
            sys_maps_[i] = sys_maps_.back();
            sys_maps_.pop();
            return;
        }
    }
}

uint8_t* MidgardPipe::sys_cpu(uint64_t off, uint64_t bytes) const {
    if (off < vram_bytes_) {
        if (!display || !display->pixels || bytes > vram_bytes_ - off) return nullptr;
        return reinterpret_cast<uint8_t*>(const_cast<uint32_t*>(display->pixels)) + off;
    }
    for (size_t i = 0; i < sys_maps_.size(); ++i) {
        const SysMap& m = sys_maps_[i];
        if (off >= m.off && off - m.off <= m.size && bytes <= m.size - (off - m.off)) {
            return m.cpu + (off - m.off);
        }
    }
    return nullptr;
}

void* MidgardPipe::alloc_desc(uint32_t bytes, uint32_t align, uint64_t& gpu_va) {
    if (!ready_ || !bytes) return nullptr;
    const uint32_t pos = static_cast<uint32_t>(align_up(desc_pos_, align));
    if (pos + bytes > kDescArenaBytes) return nullptr;
    uint8_t* p = desc_bo_.at(pos, bytes);
    if (!p) return nullptr;
    __builtin_memset(p, 0, bytes);
    gpu_va = desc_bo_.va + pos;
    desc_pos_ = pos + bytes;
    return p;
}

// ---- Capabilities & Format Caps ----

void MidgardPipe::caps(abi::PipeCaps& c) const {
    c = {};
    const bool is_v5 = dev && dev->model.has_mfbd;
    c.level = uint32_t(abi::PipeLevel::kSm4);
    c.hw_level = c.level;
    c.features = abi::kPipeFeatHw | abi::kPipeFeatVertexHw | abi::kPipeFeatFlowControl |
                 abi::kPipeFeatVsTexture | abi::kPipeFeatInteger | abi::kPipeFeatNpot |
                 abi::kPipeFeatTex3d | abi::kPipeFeatTexCube | abi::kPipeFeatTexArray |
                 abi::kPipeFeatTexFloat | abi::kPipeFeatRtFloat | abi::kPipeFeatInstancing |
                 abi::kPipeFeatDepthClamp | abi::kPipeFeatDepthFloat | abi::kPipeFeatSrgb |
                 abi::kPipeFeatCompute | (is_v5 ? abi::kPipeFeatIndepBlend : 0u);
    c.features2 = abi::kPipeFeat2SrgbRender;
    c.max_tex_size = 8192u;
    c.max_tex3d_size = 2048u;
    c.max_cube_size = 8192u;
    c.max_layers = 256u;
    c.max_fs_units = 16u;
    c.max_vs_units = 16u;
    c.max_targets = is_v5 ? 8u : 1u;
    c.max_attribs = 16u;
    c.max_varyings = 16u;
    c.max_cbuf_vec4s = 1024u;
    c.max_vs_insts = 16384u;
    c.max_fs_insts = 16384u;
    c.max_temps = 13u;
    c.max_point_size = desc::f32_bits(64.0f);
    c.max_line_width = desc::f32_bits(16.0f);
    c.sample_counts = 1u << 1; // 1x
    c.max_cs_threads = dev && dev->max_wg_size ? dev->max_wg_size : 256u;
    c.max_cs_size_x = 256u;
    c.max_cs_size_y = 256u;
    c.max_cs_size_z = 64u;
    c.max_cs_shared = 32768u;
    c.max_cs_storage_bufs = 16u;
    c.max_cs_images = 0u;
    c.max_aniso = 1u;
    c.max_tex_bindings = 16u;
}

uint32_t MidgardPipe::fmt_caps(abi::PipeFmt fmt) const {
    uint32_t flags = 0u;
    ColorFmtMap cm{};
    if (map_color_fmt(fmt, cm)) {
        flags |= abi::kFmtCapRender | abi::kFmtCapBlend | abi::kFmtCapFilter | abi::kFmtCapTexture;
    }
    desc::ZsFmt zsf{};
    desc::ZInternalFmt zint{};
    if (map_zs_fmt(fmt, zsf, zint)) {
        flags |= abi::kFmtCapRender | abi::kFmtCapTexture;
    }
    if (gpu::pipe::fmt_is_vertex(fmt)) {
        flags |= abi::kFmtCapVertex;
    }
    return flags;
}

// ---- Shader Compilation & Upload ----

gpu::pipe::Shader* MidgardPipe::shader_create(const gpu::shader::Module& mod) {
    if (!ready_) return fail("Midgard pipe not ready"), nullptr;
    CompiledMidgardShader compiled;
    if (!compile_midgard_shader(mod, compiled)) {
        reason = compiled.error ? compiled.error : "Midgard shader compile failed";
        return nullptr;
    }
    auto* sh = static_cast<MidgardShader*>(usr::malloc(sizeof(MidgardShader)));
    if (!sh) return fail("OOM"), nullptr;
    *sh = MidgardShader{};
    sh->stage = compiled.stage;
    sh->first_tag = compiled.first_tag;
    sh->work_reg_count = compiled.work_reg_count;
    sh->uniform_count = compiled.uniform_count;
    sh->ubo_count = compiled.ubo_count;
    sh->attrib_count = compiled.attrib_count;
    sh->varying_count = compiled.varying_count;
    sh->texture_count = compiled.texture_count;
    sh->sampler_count = compiled.sampler_count;
    sh->bundle_count = compiled.bundle_count;
    sh->quadword_count = compiled.quadword_count;
    for (uint32_t i = 0; i < 3u; ++i) sh->local_size[i] = compiled.local_size[i];
    sh->shared_bytes = compiled.shared_bytes;
    sh->uses_discard = compiled.uses_discard;
    sh->early_depth = compiled.early_depth;
    sh->writes_depth = compiled.writes_depth;
    sh->uses_barrier = compiled.uses_barrier;
    sh->has_side_effects = compiled.has_side_effects;
    sh->uses_tex = compiled.uses_tex;
    sh->uses_sys_ubo = compiled.uses_sys_ubo;
    sh->uses_vertex_id = compiled.uses_vertex_id;
    sh->uses_instance_id = compiled.uses_instance_id;
    sh->num_color_outs = compiled.num_color_outs;
    for (uint32_t i = 0; i < kMaxMidgardAttribs; ++i) sh->attr_loc[i] = compiled.attr_loc[i];

    const uint64_t code_bytes = compiled.code.size();
    if (!code_bytes || !dev->alloc_bo(code_bytes, kBoMapExec, sh->code_bo)) {
        usr::free(sh);
        return fail("alloc Midgard shader BO"), nullptr;
    }
    __builtin_memcpy(sh->code_bo.cpu, compiled.code.data(), static_cast<size_t>(code_bytes));
    ++shaders_live;
    return reinterpret_cast<gpu::pipe::Shader*>(sh);
}

void MidgardPipe::shader_destroy(gpu::pipe::Shader* p) {
    if (!p) return;
    auto* sh = reinterpret_cast<MidgardShader*>(p);
    if (dev) dev->free_bo(sh->code_bo);
    usr::free(sh);
    if (shaders_live) --shaders_live;
}

// ---- Stage Bindings (UBOs, Sys-UBO for SSBOs/NumGroups, Textures, Samplers) ----

bool MidgardPipe::emit_stage_bindings(const gpu::pipe::State& st, uint32_t stage, const MidgardShader& sh,
                                      const uint32_t num_groups[3],
                                      uint64_t& ubos_va, uint64_t& textures_va, uint64_t& samplers_va) {
    ubos_va = 0;
    textures_va = 0;
    samplers_va = 0;

    // 1. Uniform Buffers (including kSysUboSlot when SSBOs or gl_NumWorkGroups are used)
    if (sh.ubo_count > 0u) {
        auto* ubos = static_cast<desc::UniformBufferDesc*>(
            alloc_desc(uint32_t(sh.ubo_count) * sizeof(desc::UniformBufferDesc), 16u, ubos_va));
        if (!ubos) return fail("desc arena OOM (UBOs)");
        for (uint32_t i = 0; i < sh.ubo_count; ++i) {
            if (i == kSysUboSlot && sh.uses_sys_ubo) {
                // Sys UBO: vec4[0..31] = {ssbo_va_lo, ssbo_va_hi, size, 0}, vec4[32] = {num_groups.xyz, 0}
                uint64_t sys_va = 0;
                auto* sys_words = static_cast<uint32_t*>(alloc_desc(33u * 16u, 16u, sys_va));
                if (!sys_words) return fail("desc arena OOM (sys UBO)");
                for (uint32_t b = 0; b < 32u; ++b) {
                    const gpu::pipe::Mem& m = (stage == gpu::pipe::kStageCs)
                                                  ? st.sbuf[b]
                                                  : (b < gpu::pipe::kMaxGfxStorageBufs ? st.gfx_sbuf[stage][b] : gpu::pipe::Mem{});
                    const uint64_t bva = m.size ? va_of(m.vram) : 0ull;
                    desc::wr_le64(sys_words, b * 4u, bva);
                    desc::wr_le32(sys_words, b * 4u + 2u, static_cast<uint32_t>(m.size));
                }
                if (num_groups) {
                    desc::wr_le32(sys_words, 32u * 4u + 0u, num_groups[0]);
                    desc::wr_le32(sys_words, 32u * 4u + 1u, num_groups[1]);
                    desc::wr_le32(sys_words, 32u * 4u + 2u, num_groups[2]);
                }
                desc::pack_uniform_buffer(ubos[i], sys_va, 33u);
            } else if (i < gpu::pipe::kMaxCbufs) {
                const gpu::pipe::CBuf& cb = st.cb[stage][i];
                if (cb.bytes > 0u) {
                    uint64_t cva = 0;
                    const uint32_t vec4s = (cb.bytes + 15u) / 16u;
                    if (cb.cpu) {
                        void* cp = alloc_desc(vec4s * 16u, 16u, cva);
                        if (!cp) return fail("desc arena OOM (inline UBO)");
                        __builtin_memcpy(cp, cb.cpu, cb.bytes);
                    } else if (cb.mem.size >= cb.bytes) {
                        cva = va_of(cb.mem.vram);
                    }
                    if (cva) desc::pack_uniform_buffer(ubos[i], cva, vec4s);
                }
            }
        }
    }

    // 2. Textures & Samplers
    if (sh.texture_count > 0u || sh.sampler_count > 0u) {
        const uint32_t nt = sh.texture_count;
        const uint32_t ns = sh.sampler_count;
        if (nt > 0u) {
            // Midgard Textures pointer is an array of 64-bit pointers to TextureDesc (64B aligned, followed by SurfaceWithStride)
            auto* ptrs = static_cast<uint64_t*>(alloc_desc(nt * sizeof(uint64_t), 64u, textures_va));
            if (!ptrs) return fail("desc arena OOM (tex ptrs)");
            for (uint32_t u = 0; u < nt; ++u) {
                uint64_t tva = 0;
                auto* tmem = static_cast<uint8_t*>(alloc_desc(64u, 64u, tva));
                if (!tmem) return fail("desc arena OOM (tex desc)");
                ptrs[u] = abi::cpu_to_le64(tva);
                if (u < gpu::pipe::kMaxUnits && st.tex[stage][u].bound()) {
                    const gpu::pipe::Texture& tx = st.tex[stage][u].tex;
                    ColorFmtMap cm{};
                    const bool is_color = map_color_fmt(tx.fmt, cm);
                    desc::TextureCfg tc{};
                    tc.width = static_cast<uint16_t>(tx.width ? tx.width : 1u);
                    tc.height = static_cast<uint16_t>(tx.height ? tx.height : 1u);
                    tc.depth = static_cast<uint16_t>(tx.depth ? tx.depth : 1u);
                    tc.array_size = 1u;
                    tc.pixel_fmt = is_color ? cm.pixel_fmt : desc::pack_pixel_fmt(desc::kSwzRgba, desc::kFmtRgba8Unorm);
                    tc.dim = (tx.target == abi::PipeTexTarget::k3D) ? desc::TexDim::k3D
                           : (tx.target == abi::PipeTexTarget::kCube) ? desc::TexDim::kCube
                           : (tx.target == abi::PipeTexTarget::k1D) ? desc::TexDim::k1D
                                                                    : desc::TexDim::k2D;
                    tc.layout = desc::TexLayout::kLinear;
                    tc.surface_type = desc::SurfaceType::k64WithStrides;
                    tc.levels = static_cast<uint8_t>(tx.levels ? tx.levels : 1u);
                    tc.swizzle = desc::pack_swizzle(map_swizzle_chan(tx.swizzle[0]), map_swizzle_chan(tx.swizzle[1]),
                                                    map_swizzle_chan(tx.swizzle[2]), map_swizzle_chan(tx.swizzle[3]));
                    desc::pack_texture(reinterpret_cast<uint32_t*>(tmem), tc);
                    const uint32_t row_pitch = gpu::pipe::linear_pitch(tx, 0u);
                    const uint32_t surf_stride = row_pitch * tc.height;
                    desc::pack_surface_with_stride(*reinterpret_cast<desc::SurfaceWithStrideDesc*>(tmem + 32u),
                                                   va_of(tx.mem.vram), static_cast<int32_t>(row_pitch),
                                                   static_cast<int32_t>(surf_stride));
                }
            }
        }
        if (ns > 0u) {
            auto* samps = static_cast<desc::SamplerDesc*>(alloc_desc(ns * sizeof(desc::SamplerDesc), 32u, samplers_va));
            if (!samps) return fail("desc arena OOM (samplers)");
            for (uint32_t u = 0; u < ns; ++u) {
                desc::SamplerCfg sc{};
                if (u < gpu::pipe::kMaxUnits && st.tex[stage][u].bound()) {
                    const gpu::pipe::Sampler& sp = st.tex[stage][u].samp;
                    sc.mag_nearest = (sp.mag == abi::PipeFilter::kNearest);
                    sc.min_nearest = (sp.min == abi::PipeFilter::kNearest);
                    sc.mipmap = (sp.mip == abi::PipeMipFilter::kLinear) ? desc::MipmapMode::kTrilinear
                                                                        : desc::MipmapMode::kNearest;
                    sc.normalized_coords = !sp.unnormalized;
                    sc.wrap_s = map_wrap(sp.wrap[0]);
                    sc.wrap_t = map_wrap(sp.wrap[1]);
                    sc.wrap_r = map_wrap(sp.wrap[2]);
                    if (sp.compare != abi::kPipeNone) sc.compare_func = map_cmp(static_cast<abi::PipeCompare>(sp.compare));
                    for (uint32_t k = 0; k < 4u; ++k) sc.border[k] = desc::f32_bits(sp.border[k]);
                }
                desc::pack_sampler(samps[u], sc);
            }
        }
    }
    return true;
}

// ---- 3D Draw Support & Execution (VS + Tiler on JS1, Fragment on JS0) ----

bool MidgardPipe::draw_supported(const gpu::pipe::State& st, const gpu::pipe::Draw& dr) {
    if (!ready_) return fail("Midgard pipe not ready");
    if (!st.vs || !st.fs) return fail("missing VS or FS");
    if (st.gs || st.tcs || st.tes) return fail("GS/tess unsupported on Midgard");
    desc::DrawMode dm{};
    if (!map_draw_mode(dr.prim, dm)) return fail("unsupported primitive mode");
    const uint32_t max_rts = dev->model.has_mfbd ? 8u : 1u;
    if (st.ncolor > max_rts) return fail("too many render targets");
    bool have_target = false;
    for (uint32_t i = 0; i < st.ncolor; ++i) {
        if (!st.color[i].valid()) continue;
        ColorFmtMap cm{};
        if (!map_color_fmt(st.color[i].fmt, cm)) return fail("unsupported color format");
        have_target = true;
    }
    if (st.zs.valid()) {
        desc::ZsFmt zsf{};
        desc::ZInternalFmt zint{};
        if (!map_zs_fmt(st.zs.fmt, zsf, zint)) return fail("unsupported ZS format");
        have_target = true;
    }
    if (!have_target) return fail("no valid render target");
    if (!dr.count || !dr.instances) return fail("empty draw");
    return true;
}

bool MidgardPipe::draw(gpu::pipe::State& st, const gpu::pipe::Draw& dr) {
    if (!draw_supported(st, dr)) return false;
    reset_desc_arena();

    const auto& vs = *reinterpret_cast<const MidgardShader*>(st.vs);
    const auto& fs = *reinterpret_cast<const MidgardShader*>(st.fs);
    const bool is_v5 = dev->model.has_mfbd;

    // Determine framebuffer dimensions
    uint32_t fb_w = 0u, fb_h = 0u;
    for (uint32_t i = 0; i < st.ncolor; ++i) {
        if (st.color[i].valid()) {
            fb_w = st.color[i].width;
            fb_h = st.color[i].height;
            break;
        }
    }
    if ((!fb_w || !fb_h) && st.zs.valid()) {
        fb_w = st.zs.width;
        fb_h = st.zs.height;
    }
    if (!fb_w || !fb_h) return fail("zero framebuffer dimensions");

    // 1. Viewport descriptor (32B)
    uint64_t vp_va = 0;
    auto* vp = static_cast<desc::ViewportDesc*>(alloc_desc(sizeof(desc::ViewportDesc), 32u, vp_va));
    if (!vp) return fail("desc arena OOM (viewport)");
    const float vp_min_x = st.vp.w >= 0.0f ? st.vp.x : (st.vp.x + st.vp.w);
    const float vp_max_x = st.vp.w >= 0.0f ? (st.vp.x + st.vp.w) : st.vp.x;
    const float vp_min_y = st.vp.h >= 0.0f ? st.vp.y : (st.vp.y + st.vp.h);
    const float vp_max_y = st.vp.h >= 0.0f ? (st.vp.y + st.vp.h) : st.vp.y;
    const uint16_t sc_min_x = st.scissor_en ? static_cast<uint16_t>(st.scissor.x) : 0u;
    const uint16_t sc_min_y = st.scissor_en ? static_cast<uint16_t>(st.scissor.y) : 0u;
    const uint16_t sc_max_x = st.scissor_en && st.scissor.w
                                  ? static_cast<uint16_t>(st.scissor.x + st.scissor.w - 1u)
                                  : static_cast<uint16_t>(fb_w - 1u);
    const uint16_t sc_max_y = st.scissor_en && st.scissor.h
                                  ? static_cast<uint16_t>(st.scissor.y + st.scissor.h - 1u)
                                  : static_cast<uint16_t>(fb_h - 1u);
    desc::pack_viewport(*vp, vp_min_x, vp_min_y, vp_max_x, vp_max_y, st.vp.znear, st.vp.zfar,
                        sc_min_x, sc_min_y, sc_max_x, sc_max_y);

    // 2. Local Storage descriptor (TLS, 32B)
    desc::LocalStorageCfg tls_cfg{};
    tls_cfg.tls_base = tls_bo_.va;
    uint64_t tsd_va = 0;
    auto* tsd = static_cast<desc::LocalStorageDesc*>(alloc_desc(64u, 64u, tsd_va));
    if (!tsd) return fail("desc arena OOM (TSD)");
    desc::pack_local_storage(tsd->w, tls_cfg);

    // 3. Vertex Attributes & Attribute Buffers
    const uint32_t vtx_count = dr.indexed ? (dr.max_index < 0x100000u ? (dr.max_index + 1u) : dr.count) : dr.count;
    const uint32_t padded_vtx = desc::padded_vertex_count(vtx_count);
    uint64_t attr_bufs_va = 0, attrs_va = 0;
    if (vs.attrib_count > 0u) {
        auto* abufs = static_cast<desc::AttributeBufferDesc*>(
            alloc_desc(uint32_t(vs.attrib_count) * sizeof(desc::AttributeBufferDesc), 32u, attr_bufs_va));
        auto* attrs = static_cast<desc::AttributeDesc*>(
            alloc_desc(uint32_t(vs.attrib_count) * sizeof(desc::AttributeDesc), 8u, attrs_va));
        if (!abufs || !attrs) return fail("desc arena OOM (attributes)");
        for (uint32_t i = 0; i < vs.attrib_count; ++i) {
            const uint8_t loc = vs.attr_loc[i];
            const gpu::pipe::Attrib* found = nullptr;
            for (uint32_t a = 0; a < st.nattrib; ++a) {
                if (st.attrib[a].location == loc) { found = &st.attrib[a]; break; }
            }
            if (found && found->slot < gpu::pipe::kMaxVertexBuffers && st.vb[found->slot].mem.size > 0u) {
                const auto& vb = st.vb[found->slot];
                const desc::AttrType at = vb.divisor ? desc::AttrType::k1DPotDivisor : desc::AttrType::k1D;
                desc::pack_attribute_buffer(abufs[i], va_of(vb.mem.vram), vb.stride,
                                            static_cast<uint32_t>(vb.mem.size), at, vb.divisor ? vb.divisor : 1u);
                desc::pack_attribute(attrs[i], static_cast<uint16_t>(i), map_attrib_pixel_fmt(found->fmt),
                                     static_cast<int32_t>(found->offset));
            } else if (vs.uses_vertex_id && i + 1u == vs.attrib_count) {
                desc::pack_attribute_vertex_id(abufs[i], padded_vtx, dr.base_vertex, dr.instances > 1u);
                desc::pack_attribute(attrs[i], static_cast<uint16_t>(i),
                                     desc::pack_pixel_fmt(desc::kSwzR001, desc::kFmtR32I), 0);
            } else {
                desc::pack_attribute_buffer(abufs[i], var_pos_bo_.va, 0u, 16u);
                desc::pack_attribute(attrs[i], static_cast<uint16_t>(i),
                                     desc::pack_pixel_fmt(desc::kSwzRgba, desc::kFmtRgba32F), 0);
            }
        }
    }

    // 4. Varying Buffers & Varyings (slot 0 = clip position vec4, slots 1.. = user varyings)
    const uint32_t num_varys = vs.varying_count ? vs.varying_count : 1u;
    const uint32_t pos_stride = 16u;
    const uint32_t pos_bytes = static_cast<uint32_t>(align_up(uint64_t(vtx_count) * dr.instances * pos_stride, 64u));
    const uint32_t user_varys = (num_varys > 1u) ? (num_varys - 1u) : 0u;
    const uint32_t vary_stride = user_varys ? (user_varys * 16u) : 16u;
    const uint64_t pos_va = var_pos_bo_.va;
    const uint64_t vary_va = var_pos_bo_.va + pos_bytes;
    const uint32_t vary_bytes = (pos_bytes < kVarPosBytes) ? (kVarPosBytes - pos_bytes) : 0u;
    if (pos_bytes > kVarPosBytes) return fail("vertex position buffer overflow");

    uint64_t vs_vbufs_va = 0, vs_varys_va = 0, fs_vbufs_va = 0, fs_varys_va = 0;
    auto* vbufs = static_cast<desc::AttributeBufferDesc*>(alloc_desc(2u * sizeof(desc::AttributeBufferDesc), 32u, vs_vbufs_va));
    auto* vs_v = static_cast<desc::AttributeDesc*>(alloc_desc(num_varys * sizeof(desc::AttributeDesc), 8u, vs_varys_va));
    if (!vbufs || !vs_v) return fail("desc arena OOM (varyings)");
    desc::pack_attribute_buffer(vbufs[0], pos_va, pos_stride, pos_bytes);
    desc::pack_attribute_buffer(vbufs[1], vary_va, vary_stride, vary_bytes);
    desc::pack_attribute(vs_v[0], 0u, desc::pack_pixel_fmt(desc::kSwzRgba, desc::kFmtSnap4), 0);
    for (uint32_t i = 1u; i < num_varys; ++i) {
        desc::pack_attribute(vs_v[i], 1u, desc::pack_pixel_fmt(desc::kSwzRgba, desc::kFmtRgba32F),
                             static_cast<int32_t>((i - 1u) * 16u));
    }
    fs_vbufs_va = vs_vbufs_va + sizeof(desc::AttributeBufferDesc);
    if (fs.varying_count > 0u) {
        auto* fs_v = static_cast<desc::AttributeDesc*>(alloc_desc(fs.varying_count * sizeof(desc::AttributeDesc), 8u, fs_varys_va));
        if (!fs_v) return fail("desc arena OOM (FS varyings)");
        for (uint32_t i = 0; i < fs.varying_count; ++i) {
            desc::pack_attribute(fs_v[i], 0u, desc::pack_pixel_fmt(desc::kSwzRgba, desc::kFmtRgba32F),
                                 static_cast<int32_t>(i * 16u));
        }
    }

    // 5. Stage resource bindings (UBOs, Textures, Samplers)
    uint64_t vs_ubos_va = 0, vs_tex_va = 0, vs_samp_va = 0;
    uint64_t fs_ubos_va = 0, fs_tex_va = 0, fs_samp_va = 0;
    if (!emit_stage_bindings(st, 0u, vs, nullptr, vs_ubos_va, vs_tex_va, vs_samp_va)) return false;
    if (!emit_stage_bindings(st, gpu::pipe::kStageFs, fs, nullptr, fs_ubos_va, fs_tex_va, fs_samp_va)) return false;

    // 6. VS & FS Renderer State Descriptors (+ v5 Blend descriptors)
    uint64_t vs_rsd_va = 0;
    auto* vs_rsd = static_cast<desc::RendererStateDesc*>(alloc_desc(sizeof(desc::RendererStateDesc), 64u, vs_rsd_va));
    if (!vs_rsd) return fail("desc arena OOM (VS RSD)");
    desc::RsdCfg vs_rcfg{};
    vs_rcfg.shader_pc = vs.shader_pc();
    vs_rcfg.sampler_count = vs.sampler_count;
    vs_rcfg.texture_count = vs.texture_count;
    vs_rcfg.attribute_count = vs.attrib_count;
    vs_rcfg.varying_count = vs.varying_count;
    vs_rcfg.ubo_count = vs.ubo_count;
    vs_rcfg.work_reg_count = vs.work_reg_count;
    vs_rcfg.uniform_count = vs.uniform_count;
    vs_rcfg.has_side_effects = vs.has_side_effects;
    desc::pack_rsd(*vs_rsd, vs_rcfg, is_v5);

    const uint32_t rt_count = st.ncolor ? st.ncolor : 1u;
    const uint32_t fs_rsd_bytes = sizeof(desc::RendererStateDesc) + (is_v5 ? rt_count * sizeof(desc::BlendDesc) : 0u);
    uint64_t fs_rsd_va = 0;
    auto* fs_rsd_mem = static_cast<uint8_t*>(alloc_desc(fs_rsd_bytes, 64u, fs_rsd_va));
    if (!fs_rsd_mem) return fail("desc arena OOM (FS RSD)");
    desc::RsdCfg fs_rcfg{};
    fs_rcfg.shader_pc = fs.shader_pc();
    fs_rcfg.sampler_count = fs.sampler_count;
    fs_rcfg.texture_count = fs.texture_count;
    fs_rcfg.attribute_count = 0u;
    fs_rcfg.varying_count = fs.varying_count;
    fs_rcfg.ubo_count = fs.ubo_count;
    fs_rcfg.depth_source = fs.writes_depth ? desc::DepthSource::kShader : desc::DepthSource::kFixedFunction;
    fs_rcfg.force_early_z = fs.early_depth && !fs.uses_discard && !fs.writes_depth;
    fs_rcfg.contains_discard = fs.uses_discard;
    fs_rcfg.has_side_effects = fs.has_side_effects;
    fs_rcfg.work_reg_count = fs.work_reg_count;
    fs_rcfg.uniform_count = fs.uniform_count;
    fs_rcfg.depth_func = st.ds.depth_test ? map_cmp(st.ds.depth_func) : desc::Func::kAlways;
    fs_rcfg.depth_write_mask = st.ds.depth_write && st.zs.valid();
    fs_rcfg.stencil_en = st.ds.stencil && st.zs.valid();
    fs_rcfg.stencil_wmask_front = st.ds.front.writemask;
    fs_rcfg.stencil_wmask_back = st.ds.back.writemask;
    fs_rcfg.stencil_front = {st.ds.front.ref, st.ds.front.mask, map_cmp(st.ds.front.func),
                             map_stencil_op(st.ds.front.fail), map_stencil_op(st.ds.front.zfail),
                             map_stencil_op(st.ds.front.zpass)};
    fs_rcfg.stencil_back = {st.ds.back.ref, st.ds.back.mask, map_cmp(st.ds.back.func),
                            map_stencil_op(st.ds.back.fail), map_stencil_op(st.ds.back.zfail),
                            map_stencil_op(st.ds.back.zpass)};
    if (!is_v5) {
        fs_rcfg.v4_load_dst = st.blend[0].enable;
        fs_rcfg.v4_write_en = (st.blend[0].color_mask != 0u);
        fs_rcfg.v4_blend_eq = pack_pipe_blend_eq(st.blend[0]);
        fs_rcfg.v4_blend_const = st.blend_color[3];
    }
    desc::pack_rsd(*reinterpret_cast<desc::RendererStateDesc*>(fs_rsd_mem), fs_rcfg, is_v5);
    if (is_v5) {
        auto* blends = reinterpret_cast<desc::BlendDesc*>(fs_rsd_mem + sizeof(desc::RendererStateDesc));
        for (uint32_t i = 0; i < rt_count; ++i) {
            desc::BlendCfg bc{};
            bc.load_dst = st.blend[i].enable;
            bc.enable = (st.blend[i].color_mask != 0u);
            bc.equation = pack_pipe_blend_eq(st.blend[i]);
            bc.constant = st.blend_color[3];
            desc::pack_blend_v5(blends[i], bc);
        }
    }

    // 7. Framebuffer Descriptor: v5 MFBD (+ optional ZsCrcExtension + RenderTarget[0..N-1]) or v4 SFBD
    const bool hier = dev->model.has_hierarchical_tiling;
    const uint16_t hmask = hier ? desc::kMidgardTilerHierarchyMask : desc::kMidgardTilerUser;
    const uint32_t tiler_hdr_sz = desc::tiler_header_size(fb_w, fb_h, hmask, hier);
    desc::TilerContextCfg tctx{};
    tctx.hierarchy_mask = hmask;
    tctx.polygon_list_size = kPolyListBytes;
    tctx.polygon_list = poly_list_bo_.va;
    tctx.polygon_list_body = poly_list_bo_.va + tiler_hdr_sz;
    tctx.heap_start = tiler_heap_bo_.va;
    tctx.heap_end = tiler_heap_bo_.va + kTilerHeapBytes;

    uint64_t fbd_va = 0, fbd_ptr = 0;
    const bool has_zs = st.zs.valid();
    if (is_v5) {
        const uint32_t total_fbd = sizeof(desc::MfbdDescriptor) +
                                   (has_zs ? sizeof(desc::ZsCrcExtension) : 0u) +
                                   rt_count * sizeof(desc::RenderTargetDesc);
        auto* fbd_mem = static_cast<uint8_t*>(alloc_desc(total_fbd, 64u, fbd_va));
        if (!fbd_mem) return fail("desc arena OOM (MFBD)");
        desc::MfbdCfg mf{};
        mf.tls = tls_cfg;
        mf.width = fb_w;
        mf.height = fb_h;
        mf.bound_max_x = static_cast<uint16_t>(fb_w - 1u);
        mf.bound_max_y = static_cast<uint16_t>(fb_h - 1u);
        mf.rt_count = rt_count;
        mf.color_buf_alloc = rt_count * 1024u;
        mf.has_zs_crc_ext = has_zs;
        if (has_zs) {
            desc::ZsFmt zsf{};
            desc::ZInternalFmt zint{};
            (void)map_zs_fmt(st.zs.fmt, zsf, zint);
            mf.z_internal_fmt = zint;
            mf.z_write_en = true;
            mf.z_preload_en = true;
            mf.s_write_en = (st.zs.fmt == abi::PipeFmt::kZ24UnormS8Uint);
            mf.s_preload_en = mf.s_write_en;
        }
        mf.tiler = tctx;
        desc::pack_mfbd(*reinterpret_cast<desc::MfbdDescriptor*>(fbd_mem), mf);
        uint32_t off = sizeof(desc::MfbdDescriptor);
        if (has_zs) {
            desc::ZsFmt zsf{};
            desc::ZInternalFmt zint{};
            (void)map_zs_fmt(st.zs.fmt, zsf, zint);
            desc::ZsExtCfg zc{};
            zc.write_fmt = zsf;
            zc.block_fmt = desc::BlockFmt::kLinear;
            zc.base = va_of(st.zs.mem.vram);
            zc.row_stride = st.zs.pitch;
            zc.surface_stride = st.zs.pitch * st.zs.height;
            desc::pack_zs_crc_ext(*reinterpret_cast<desc::ZsCrcExtension*>(fbd_mem + off), zc);
            off += sizeof(desc::ZsCrcExtension);
        }
        for (uint32_t i = 0; i < rt_count; ++i) {
            desc::RtCfg rc{};
            rc.internal_buf_offset = i * 1024u;
            if (i < st.ncolor && st.color[i].valid()) {
                ColorFmtMap cm{};
                (void)map_color_fmt(st.color[i].fmt, cm);
                rc.internal_fmt = cm.internal;
                rc.write_enable = true;
                rc.writeback_fmt = cm.wb_v5;
                rc.block_fmt = desc::BlockFmt::kLinear;
                rc.srgb = cm.srgb;
                rc.swizzle = cm.swizzle;
                rc.preload_enable = true;
                rc.base = va_of(st.color[i].mem.vram);
                rc.row_stride = st.color[i].pitch;
                rc.surface_stride = st.color[i].pitch * st.color[i].height;
            } else {
                rc.write_enable = false;
            }
            desc::pack_render_target(*reinterpret_cast<desc::RenderTargetDesc*>(fbd_mem + off), rc);
            off += sizeof(desc::RenderTargetDesc);
        }
        fbd_ptr = desc::pack_fbd_ptr_v5(fbd_va, rt_count, has_zs);
    } else {
        auto* sfbd = static_cast<desc::SfbdDescriptor*>(alloc_desc(sizeof(desc::SfbdDescriptor), 64u, fbd_va));
        if (!sfbd) return fail("desc arena OOM (SFBD)");
        desc::SfbdCfg sf{};
        sf.tls = tls_cfg;
        sf.bound_max_x = static_cast<uint16_t>(fb_w - 1u);
        sf.bound_max_y = static_cast<uint16_t>(fb_h - 1u);
        if (st.ncolor > 0u && st.color[0].valid()) {
            ColorFmtMap cm{};
            (void)map_color_fmt(st.color[0].fmt, cm);
            sf.internal_fmt = cm.internal;
            sf.color_wb_fmt = cm.wb_v4;
            sf.swizzle = cm.swizzle;
            sf.srgb = cm.srgb;
            sf.color_write_en = true;
            sf.color_preload = true;
            sf.color_base = va_of(st.color[0].mem.vram);
            sf.color_row_stride = st.color[0].pitch;
            sf.color_surface_stride = st.color[0].pitch * st.color[0].height;
        } else {
            sf.color_write_en = false;
        }
        if (has_zs) {
            desc::ZsFmt zsf{};
            desc::ZInternalFmt zint{};
            (void)map_zs_fmt(st.zs.fmt, zsf, zint);
            sf.zs_fmt = zsf;
            sf.zs_write_en = true;
            sf.zs_preload = true;
            sf.zs_base = va_of(st.zs.mem.vram);
            sf.zs_row_stride = st.zs.pitch;
            sf.zs_surface_stride = st.zs.pitch * st.zs.height;
        }
        sf.tiler = tctx;
        desc::pack_sfbd(*sfbd, sf);
        fbd_ptr = desc::pack_fbd_ptr_v4(fbd_va);
    }

    // 8. Vertex Job + Tiler Job chained on JS1
    uint64_t vjob_va = 0, tjob_va = 0, fjob_va = 0;
    auto* vjob = static_cast<desc::ComputeJob*>(alloc_desc(sizeof(desc::ComputeJob), 64u, vjob_va));
    auto* tjob = static_cast<desc::TilerJob*>(alloc_desc(sizeof(desc::TilerJob), 64u, tjob_va));
    auto* fjob = static_cast<desc::FragmentJob*>(alloc_desc(sizeof(desc::FragmentJob), 64u, fjob_va));
    if (!vjob || !tjob || !fjob) return fail("desc arena OOM (jobs)");

    desc::ComputeJobCfg vj{};
    vj.hdr.index = 1u;
    vj.hdr.next = tjob_va;
    vj.hdr.enable_tex_mapper = vs.uses_tex;
    vj.num_x = vtx_count;
    vj.num_y = dr.instances;
    vj.num_z = 1u;
    vj.draw.offset_start = static_cast<int32_t>(dr.first);
    vj.draw.instance_size = padded_vtx;
    vj.draw.uniform_buffers = vs_ubos_va;
    vj.draw.textures = vs_tex_va;
    vj.draw.samplers = vs_samp_va;
    vj.draw.state = vs_rsd_va;
    vj.draw.attribute_buffers = attr_bufs_va;
    vj.draw.attributes = attrs_va;
    vj.draw.varying_buffers = vs_vbufs_va;
    vj.draw.varyings = vs_varys_va;
    vj.draw.thread_storage_or_fbd = tsd_va;
    desc::pack_vertex_job(*vjob, vj);

    desc::DrawMode dm = desc::DrawMode::kTriangles;
    (void)map_draw_mode(dr.prim, dm);
    desc::TilerJobCfg tj{};
    tj.hdr.index = 2u;
    tj.hdr.dep1 = 1u; // depends on VertexJob completion
    tj.hdr.enable_tex_mapper = fs.uses_tex;
    tj.num_x = dr.count;
    tj.num_y = dr.instances;
    tj.num_z = 1u;
    tj.prim.draw_mode = dm;
    tj.prim.index_count = dr.count;
    if (dr.indexed && st.ib.index_bytes) {
        tj.prim.index_type = (st.ib.index_bytes == 1u) ? desc::IndexType::kUint8
                           : (st.ib.index_bytes == 2u) ? desc::IndexType::kUint16
                                                       : desc::IndexType::kUint32;
        tj.prim.indices = va_of(st.ib.mem.vram) + uint64_t(dr.first) * st.ib.index_bytes;
        tj.prim.base_vertex_offset = dr.base_vertex;
        if (st.ib.restart_fits()) {
            tj.prim.prim_restart = 3u; // Explicit
            tj.prim.prim_restart_index = st.ib.restart_index;
        }
    }
    tj.draw.front_face_ccw = (st.rs.flags & abi::kPipeRsFrontCcw) != 0u;
    tj.draw.cull_front = (st.rs.cull == abi::PipeCull::kFront || st.rs.cull == abi::PipeCull::kFrontAndBack);
    tj.draw.cull_back = (st.rs.cull == abi::PipeCull::kBack || st.rs.cull == abi::PipeCull::kFrontAndBack);
    tj.draw.instance_size = padded_vtx;
    tj.draw.position = pos_va;
    tj.draw.uniform_buffers = fs_ubos_va;
    tj.draw.textures = fs_tex_va;
    tj.draw.samplers = fs_samp_va;
    tj.draw.state = fs_rsd_va;
    tj.draw.varying_buffers = fs_vbufs_va;
    tj.draw.varyings = fs_varys_va;
    tj.draw.viewport = vp_va;
    tj.draw.thread_storage_or_fbd = fbd_va;
    tj.fixed_prim_size = (dm == desc::DrawMode::kPoints) ? st.rs.point_size : st.rs.line_width;
    desc::pack_tiler_job(*tjob, tj);

    // 9. Fragment Job on JS0
    const uint32_t tile_w = (fb_w + 15u) / 16u;
    const uint32_t tile_h = (fb_h + 15u) / 16u;
    desc::pack_fragment_job(*fjob, 3u, 0u, 0u, tile_w - 1u, tile_h - 1u, fbd_ptr);

    if (!dev->submit_job_sync(kJsSlotVertexTiler, vjob_va)) return fail(dev->error ? dev->error : "JS1 submit failed");
    if (!dev->submit_job_sync(kJsSlotFragment, fjob_va))    return fail(dev->error ? dev->error : "JS0 submit failed");
    ++draws;
    return true;
}

// ---- Hardware Tile Clear (JS0 Fragment Job with Empty Tiler Context) ----

bool MidgardPipe::clear(gpu::pipe::State& st, const gpu::pipe::Clear& cl) {
    if (!ready_) return fail("Midgard pipe not ready");
    const bool clr_color = (cl.mask & abi::kPipeClearColor) != 0u;
    const bool clr_depth = (cl.mask & abi::kPipeClearDepth) != 0u;
    const bool clr_stencil = (cl.mask & abi::kPipeClearStencil) != 0u;
    if (!clr_color && !clr_depth && !clr_stencil) return true;

    const bool is_v5 = dev->model.has_mfbd;
    const uint32_t max_rts = is_v5 ? 8u : 1u;
    if (st.ncolor > max_rts) return fail("too many render targets for clear");

    uint32_t fb_w = 0u, fb_h = 0u;
    for (uint32_t i = 0; i < st.ncolor; ++i) {
        if (st.color[i].valid()) {
            ColorFmtMap cm{};
            if (!map_color_fmt(st.color[i].fmt, cm)) return fail("unsupported clear color format");
            fb_w = st.color[i].width;
            fb_h = st.color[i].height;
        }
    }
    const bool has_zs = st.zs.valid() && (clr_depth || clr_stencil);
    desc::ZsFmt zsf = desc::ZsFmt::kD24S8;
    desc::ZInternalFmt zint = desc::ZInternalFmt::kD24;
    if (has_zs) {
        if (!map_zs_fmt(st.zs.fmt, zsf, zint)) return fail("unsupported clear ZS format");
        if (!fb_w || !fb_h) {
            fb_w = st.zs.width;
            fb_h = st.zs.height;
        }
    }
    if (!fb_w || !fb_h) return fail("no valid target for clear");

    reset_desc_arena();
    const bool hier = dev->model.has_hierarchical_tiling;
    desc::TilerContextCfg tctx{};
    tctx.hierarchy_mask = hier ? desc::kMidgardTilerDisabled : desc::kMidgardTilerUser;
    tctx.polygon_list_size = desc::kMidgardTilerMinHeaderSize + (hier ? 0u : 4u);
    tctx.polygon_list = poly_list_bo_.va;
    tctx.polygon_list_body = poly_list_bo_.va + desc::kMidgardTilerMinHeaderSize;
    tctx.heap_start = poly_list_bo_.va;
    tctx.heap_end = poly_list_bo_.va;

    uint64_t fbd_va = 0, fbd_ptr = 0;
    const uint32_t rt_count = st.ncolor ? st.ncolor : 1u;
    if (is_v5) {
        const uint32_t total = sizeof(desc::MfbdDescriptor) +
                               (has_zs ? sizeof(desc::ZsCrcExtension) : 0u) +
                               rt_count * sizeof(desc::RenderTargetDesc);
        auto* fbd_mem = static_cast<uint8_t*>(alloc_desc(total, 64u, fbd_va));
        if (!fbd_mem) return fail("desc arena OOM (clear MFBD)");
        desc::MfbdCfg mf{};
        mf.tls.tls_base = tls_bo_.va;
        mf.width = fb_w;
        mf.height = fb_h;
        mf.bound_max_x = static_cast<uint16_t>(fb_w - 1u);
        mf.bound_max_y = static_cast<uint16_t>(fb_h - 1u);
        mf.rt_count = rt_count;
        mf.color_buf_alloc = rt_count * 1024u;
        mf.has_zs_crc_ext = has_zs;
        mf.z_internal_fmt = zint;
        mf.z_write_en = clr_depth && has_zs;
        mf.z_clear = cl.depth;
        mf.s_write_en = clr_stencil && has_zs;
        mf.s_clear = cl.stencil;
        mf.tiler = tctx;
        mf.tiler_active = false;
        desc::pack_mfbd(*reinterpret_cast<desc::MfbdDescriptor*>(fbd_mem), mf);
        uint32_t off = sizeof(desc::MfbdDescriptor);
        if (has_zs) {
            desc::ZsExtCfg zc{};
            zc.write_fmt = zsf;
            zc.block_fmt = desc::BlockFmt::kLinear;
            zc.clean_pixel_write = true;
            zc.base = va_of(st.zs.mem.vram);
            zc.row_stride = st.zs.pitch;
            zc.surface_stride = st.zs.pitch * st.zs.height;
            desc::pack_zs_crc_ext(*reinterpret_cast<desc::ZsCrcExtension*>(fbd_mem + off), zc);
            off += sizeof(desc::ZsCrcExtension);
        }
        for (uint32_t i = 0; i < rt_count; ++i) {
            desc::RtCfg rc{};
            rc.internal_buf_offset = i * 1024u;
            if (clr_color && i < st.ncolor && st.color[i].valid()) {
                ColorFmtMap cm{};
                (void)map_color_fmt(st.color[i].fmt, cm);
                rc.internal_fmt = cm.internal;
                rc.write_enable = true;
                rc.writeback_fmt = cm.wb_v5;
                rc.block_fmt = desc::BlockFmt::kLinear;
                rc.srgb = cm.srgb;
                rc.swizzle = cm.swizzle;
                rc.clean_pixel_write = true;
                rc.base = va_of(st.color[i].mem.vram);
                rc.row_stride = st.color[i].pitch;
                rc.surface_stride = st.color[i].pitch * st.color[i].height;
                const bool bgra = (st.color[i].fmt == abi::PipeFmt::kB8G8R8A8Unorm ||
                                   st.color[i].fmt == abi::PipeFmt::kB8G8R8A8Srgb);
                rc.clear[0] = pack_clear_rgba8(cl.color, bgra);
            } else {
                rc.write_enable = false;
            }
            desc::pack_render_target(*reinterpret_cast<desc::RenderTargetDesc*>(fbd_mem + off), rc);
            off += sizeof(desc::RenderTargetDesc);
        }
        fbd_ptr = desc::pack_fbd_ptr_v5(fbd_va, rt_count, has_zs);
    } else {
        auto* sfbd = static_cast<desc::SfbdDescriptor*>(alloc_desc(sizeof(desc::SfbdDescriptor), 64u, fbd_va));
        if (!sfbd) return fail("desc arena OOM (clear SFBD)");
        desc::SfbdCfg sf{};
        sf.tls.tls_base = tls_bo_.va;
        sf.bound_max_x = static_cast<uint16_t>(fb_w - 1u);
        sf.bound_max_y = static_cast<uint16_t>(fb_h - 1u);
        if (clr_color && st.ncolor > 0u && st.color[0].valid()) {
            ColorFmtMap cm{};
            (void)map_color_fmt(st.color[0].fmt, cm);
            sf.internal_fmt = cm.internal;
            sf.color_wb_fmt = cm.wb_v4;
            sf.swizzle = cm.swizzle;
            sf.srgb = cm.srgb;
            sf.color_write_en = true;
            sf.clean_pixel_write = true;
            sf.color_base = va_of(st.color[0].mem.vram);
            sf.color_row_stride = st.color[0].pitch;
            sf.color_surface_stride = st.color[0].pitch * st.color[0].height;
            const bool bgra = (st.color[0].fmt == abi::PipeFmt::kB8G8R8A8Unorm ||
                               st.color[0].fmt == abi::PipeFmt::kB8G8R8A8Srgb);
            sf.clear_color[0] = pack_clear_rgba8(cl.color, bgra);
        } else {
            sf.color_write_en = false;
        }
        if (has_zs) {
            sf.zs_fmt = zsf;
            sf.zs_write_en = clr_depth;
            sf.s_write_en = clr_stencil;
            sf.zs_base = va_of(st.zs.mem.vram);
            sf.zs_row_stride = st.zs.pitch;
            sf.zs_surface_stride = st.zs.pitch * st.zs.height;
            sf.z_clear = cl.depth;
            sf.s_clear = cl.stencil;
        }
        sf.tiler = tctx;
        sf.tiler_active = false;
        desc::pack_sfbd(*sfbd, sf);
        fbd_ptr = desc::pack_fbd_ptr_v4(fbd_va);
    }

    uint64_t fjob_va = 0;
    auto* fjob = static_cast<desc::FragmentJob*>(alloc_desc(sizeof(desc::FragmentJob), 64u, fjob_va));
    if (!fjob) return fail("desc arena OOM (clear job)");
    const uint32_t tile_w = (fb_w + 15u) / 16u;
    const uint32_t tile_h = (fb_h + 15u) / 16u;
    desc::pack_fragment_job(*fjob, 1u, 0u, 0u, tile_w - 1u, tile_h - 1u, fbd_ptr);

    if (!dev->submit_job_sync(kJsSlotFragment, fjob_va)) return fail(dev->error ? dev->error : "JS0 clear failed");
    ++clears;
    return true;
}

// ---- Compute Dispatch (JS2 ComputeJob) ----

bool MidgardPipe::dispatch_supported(const gpu::pipe::State& st, const gpu::pipe::Dispatch& dp) {
    if (!ready_) return fail("Midgard pipe not ready");
    if (!st.cs) return fail("no compute shader");
    const auto& cs = *reinterpret_cast<const MidgardShader*>(st.cs);
    if (cs.stage != gpu::shader::Stage::kCompute) return fail("shader not compute");
    if (dp.indirect.size > 0u) return fail("indirect compute dispatch unsupported");
    if (!dp.groups[0] || !dp.groups[1] || !dp.groups[2]) return fail("zero dispatch groups");
    if (dp.groups[0] > gpu::pipe::kMaxGroups || dp.groups[1] > gpu::pipe::kMaxGroups ||
        dp.groups[2] > gpu::pipe::kMaxGroups) {
        return fail("dispatch groups exceed limit");
    }
    return true;
}

bool MidgardPipe::dispatch(gpu::pipe::State& st, const gpu::pipe::Dispatch& dp) {
    if (!dispatch_supported(st, dp)) return false;
    reset_desc_arena();

    const auto& cs = *reinterpret_cast<const MidgardShader*>(st.cs);
    const bool is_v5 = dev->model.has_mfbd;

    uint64_t ubos_va = 0, tex_va = 0, samp_va = 0;
    if (!emit_stage_bindings(st, gpu::pipe::kStageCs, cs, dp.groups, ubos_va, tex_va, samp_va)) return false;

    // CS Renderer State Descriptor
    uint64_t rsd_va = 0;
    auto* rsd = static_cast<desc::RendererStateDesc*>(alloc_desc(sizeof(desc::RendererStateDesc), 64u, rsd_va));
    if (!rsd) return fail("desc arena OOM (CS RSD)");
    desc::RsdCfg rc{};
    rc.shader_pc = cs.shader_pc();
    rc.sampler_count = cs.sampler_count;
    rc.texture_count = cs.texture_count;
    rc.ubo_count = cs.ubo_count;
    rc.work_reg_count = cs.work_reg_count;
    rc.uniform_count = cs.uniform_count;
    rc.contains_barrier = cs.uses_barrier;
    rc.has_side_effects = cs.has_side_effects;
    rc.fp_mode = desc::FpMode::kCl;
    desc::pack_rsd(*rsd, rc, is_v5);

    // Local Storage (TLS + optional WLS for shared memory)
    uint64_t tsd_va = 0;
    auto* tsd = static_cast<desc::LocalStorageDesc*>(alloc_desc(64u, 64u, tsd_va));
    if (!tsd) return fail("desc arena OOM (CS TSD)");
    desc::LocalStorageCfg lsc{};
    lsc.tls_base = tls_bo_.va;
    if (cs.shared_bytes > 0u) {
        lsc.wls_instances = 1u;
        lsc.wls_size_base = 1u;
        lsc.wls_size_scale = desc::log2_ceil_u32(static_cast<uint32_t>(align_up(cs.shared_bytes, 64u))) + 1u;
        lsc.wls_base = tls_bo_.va + (kTlsBytes / 2u);
    }
    desc::pack_local_storage(tsd->w, lsc);

    // Compute Job on JS2
    uint64_t cjob_va = 0;
    auto* cjob = static_cast<desc::ComputeJob*>(alloc_desc(sizeof(desc::ComputeJob), 64u, cjob_va));
    if (!cjob) return fail("desc arena OOM (ComputeJob)");
    desc::ComputeJobCfg cj{};
    cj.hdr.index = 1u;
    cj.hdr.enable_tex_mapper = cs.uses_tex;
    cj.num_x = dp.groups[0];
    cj.num_y = dp.groups[1];
    cj.num_z = dp.groups[2];
    cj.size_x = cs.local_size[0];
    cj.size_y = cs.local_size[1];
    cj.size_z = cs.local_size[2];
    cj.draw.uniform_buffers = ubos_va;
    cj.draw.textures = tex_va;
    cj.draw.samplers = samp_va;
    cj.draw.state = rsd_va;
    cj.draw.thread_storage_or_fbd = tsd_va;
    desc::pack_compute_job(*cjob, cj, false);

    if (!dev->submit_job_sync(kJsSlotCompute, cjob_va)) return fail(dev->error ? dev->error : "JS2 compute failed");
    ++dispatches;
    return true;
}

// ---- FbDev Hook Attachment (3D, Compute, and 2D-via-3D via pipe_2d_pitch) ----

void MidgardPipe::attach(FbDev& fb) {
    g_pipe = this;
    fb.hw_3d_accel = true;
    fb.hw_stencil = true;
    fb.hw_depth24 = true;
    fb.pipe_2d_pitch = 64u;   // Enable gpu-srv 2D-via-3D acceleration on linear targets (64B row alignment)
    fb.pipe_tex_linear = true;
    fb.sys_reach = kPipeSysReach;
    fb.sys_max_addr = 0u;

    fb.hw_sys_take = [](FbDev* self, uint64_t bytes, uint64_t& off, uint8_t*& cpu) {
        if (!g_pipe || !bytes || bytes > self->sys_limit || self->sys_used > self->sys_limit - bytes) return false;
        uint64_t size = 0;
        if (!g_pipe->sys_take(bytes, off, cpu, size)) return false;
        self->sys_used += size;
        return true;
    };
    fb.hw_sys_give = [](FbDev* self, uint64_t off) {
        if (!g_pipe) return;
        const uint64_t sz = g_pipe->sys_give(off);
        self->sys_used -= sz <= self->sys_used ? sz : self->sys_used;
    };
    fb.hw_sys_map = [](FbDev*, const uint64_t* bus, uint32_t count, uint32_t page, uint8_t* cpu, uint64_t& off) {
        return g_pipe && g_pipe->sys_map(bus, count, page, cpu, off);
    };
    fb.hw_sys_unmap = [](FbDev*, uint64_t off) {
        if (g_pipe) g_pipe->sys_unmap(off);
    };
    fb.hw_sys_cpu = [](const FbDev*, uint64_t off, uint64_t bytes) -> uint8_t* {
        return g_pipe ? g_pipe->sys_cpu(off, bytes) : nullptr;
    };

    fb.pipe_caps = [](FbDev*, abi::PipeCaps& c) {
        if (g_pipe) g_pipe->caps(c);
    };
    fb.pipe_fmt_caps = [](FbDev*, abi::PipeFmt f) -> uint32_t {
        return g_pipe ? g_pipe->fmt_caps(f) : 0u;
    };
    fb.pipe_shader_create = [](FbDev* self, const gpu::shader::Module& mod) -> gpu::pipe::Shader* {
        if (!g_pipe) return nullptr;
        gpu::pipe::Shader* s = g_pipe->shader_create(mod);
        if (!s) self->pipe_reason = g_pipe->reason;
        return s;
    };
    fb.pipe_shader_destroy = [](FbDev*, gpu::pipe::Shader* sh) {
        if (g_pipe) g_pipe->shader_destroy(sh);
    };
    fb.pipe_draw_supported = [](FbDev* self, const gpu::pipe::State& st, const gpu::pipe::Draw& dr) {
        if (!g_pipe) return false;
        return g_pipe->draw_supported(st, dr) || (self->pipe_reason = g_pipe->reason, false);
    };
    fb.pipe_draw = [](FbDev* self, gpu::pipe::State& st, const gpu::pipe::Draw& dr) {
        if (!g_pipe) return false;
        return g_pipe->draw(st, dr) || (self->pipe_reason = g_pipe->reason, false);
    };
    fb.pipe_clear = [](FbDev* self, gpu::pipe::State& st, const gpu::pipe::Clear& cl) {
        if (!g_pipe) return false;
        return g_pipe->clear(st, cl) || (self->pipe_reason = g_pipe->reason, false);
    };
    fb.pipe_dispatch_supported = [](FbDev* self, const gpu::pipe::State& st, const gpu::pipe::Dispatch& dp) {
        if (!g_pipe) return false;
        return g_pipe->dispatch_supported(st, dp) || (self->pipe_reason = g_pipe->reason, false);
    };
    fb.pipe_dispatch = [](FbDev* self, gpu::pipe::State& st, const gpu::pipe::Dispatch& dp) {
        if (!g_pipe) return false;
        return g_pipe->dispatch(st, dp) || (self->pipe_reason = g_pipe->reason, false);
    };
}

} // namespace fb::midgard
