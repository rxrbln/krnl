// Arm Mali Valhall (v10) CSF 3D graphics & compute pipe backend for gpu-srv
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/mali-valhall/pipe.h"
#include "drivers/mali-valhall/cs.h"

namespace fb::valhall {

namespace {

constexpr uint32_t kTilerHeapBytes = 2u << 20;   // 2 MiB tiler heap pool
constexpr uint32_t kPolyListBytes  = 256u << 10; // 256 KiB polygon list
constexpr uint32_t kGeomBufBytes   = 64u << 10;  // 64 KiB geometry buffer
constexpr uint32_t kTlsBytes       = 256u << 10; // 256 KiB TLS/WLS pool
constexpr uint32_t kVarPosBytes    = 256u << 10; // 256 KiB vertex position & varying buffer
constexpr uint32_t kDescRingBytes  = 1u << 20;   // 1 MiB descriptor ring arena
constexpr uint32_t kCsRingBytes    = 256u << 10; // 256 KiB command stream arena
constexpr uint32_t kPage           = 4096u;
constexpr uint32_t kMaxSingleChunk = abi::kDmaAllocMaxPages * kPage;

constexpr uint64_t align_up(uint64_t v, uint64_t a) { return (v + a - 1u) & ~(a - 1u); }

ValhallPipe* g_pipe = nullptr;

struct ColorFmtMap {
    desc::ColorInternalFmt internal;
    desc::ColorWriteFmt wb;
    uint32_t swizzle;
    uint32_t pixel_fmt;
    bool srgb;
    uint32_t bpp;
};

bool map_color_fmt(abi::PipeFmt f, ColorFmtMap& out) {
    using P = abi::PipeFmt;
    switch (f) {
    case P::kR8G8B8A8Unorm:
        out = {desc::ColorInternalFmt::kR8G8B8A8, desc::ColorWriteFmt::kR8G8B8A8, desc::kSwzRgba,
               desc::pack_pixel_fmt(desc::kOrderRgba, desc::kFmtRgba8Unorm), false, 4u};
        return true;
    case P::kB8G8R8A8Unorm:
        out = {desc::ColorInternalFmt::kR8G8B8A8, desc::ColorWriteFmt::kR8G8B8A8, desc::kSwzBgra,
               desc::pack_pixel_fmt(desc::kOrderBgra, desc::kFmtRgba8Unorm), false, 4u};
        return true;
    case P::kR8G8B8A8Srgb:
        out = {desc::ColorInternalFmt::kR8G8B8A8, desc::ColorWriteFmt::kR8G8B8A8, desc::kSwzRgba,
               desc::pack_pixel_fmt(desc::kOrderRgba, desc::kFmtRgba8Unorm, true), true, 4u};
        return true;
    case P::kB8G8R8A8Srgb:
        out = {desc::ColorInternalFmt::kR8G8B8A8, desc::ColorWriteFmt::kR8G8B8A8, desc::kSwzBgra,
               desc::pack_pixel_fmt(desc::kOrderBgra, desc::kFmtRgba8Unorm, true), true, 4u};
        return true;
    case P::kB5G6R5Unorm:
        out = {desc::ColorInternalFmt::kR5G6B5A0, desc::ColorWriteFmt::kR5G6B5, desc::kSwzBgra,
               desc::pack_pixel_fmt(desc::kOrderBgr1, desc::kFmtRgb565), false, 2u};
        return true;
    case P::kB5G5R5A1Unorm:
        out = {desc::ColorInternalFmt::kR5G5B5A1, desc::ColorWriteFmt::kR5G5B5A1, desc::kSwzBgra,
               desc::pack_pixel_fmt(desc::kOrderBgra, desc::kFmtRgb5A1), false, 2u};
        return true;
    case P::kB4G4R4A4Unorm:
        out = {desc::ColorInternalFmt::kR4G4B4A4, desc::ColorWriteFmt::kR4G4B4A4, desc::kSwzBgra,
               desc::pack_pixel_fmt(desc::kOrderBgra, desc::kFmtRgba4Unorm), false, 2u};
        return true;
    case P::kR10G10B10A2Unorm:
        out = {desc::ColorInternalFmt::kR10G10B10A2, desc::ColorWriteFmt::kR10G10B10A2, desc::kSwzRgba,
               desc::pack_pixel_fmt(desc::kOrderRgba, desc::kFmtRgb10A2), false, 4u};
        return true;
    case P::kR8Unorm:
        out = {desc::ColorInternalFmt::kR8G8B8A8, desc::ColorWriteFmt::kR8, desc::kSwzRgba,
               desc::pack_pixel_fmt(desc::kOrderRgb1, desc::kFmtR8Unorm), false, 1u};
        return true;
    case P::kR8G8Unorm:
        out = {desc::ColorInternalFmt::kR8G8B8A8, desc::ColorWriteFmt::kR8G8, desc::kSwzRgba,
               desc::pack_pixel_fmt(desc::kOrderRgb1, desc::kFmtRg8Unorm), false, 2u};
        return true;
    case P::kR16Float:
        out = {desc::ColorInternalFmt::kR16F, desc::ColorWriteFmt::kRaw16, desc::kSwzRgba,
               desc::pack_pixel_fmt(desc::kOrderRgb1, desc::kFmtR16F), false, 2u};
        return true;
    case P::kR16G16Float:
        out = {desc::ColorInternalFmt::kRG16F, desc::ColorWriteFmt::kRaw32, desc::kSwzRgba,
               desc::pack_pixel_fmt(desc::kOrderRgb1, desc::kFmtRg16F), false, 4u};
        return true;
    case P::kR16G16B16A16Float:
        out = {desc::ColorInternalFmt::kRGBA16F, desc::ColorWriteFmt::kRaw64, desc::kSwzRgba,
               desc::pack_pixel_fmt(desc::kOrderRgba, desc::kFmtRgba16F), false, 8u};
        return true;
    case P::kR32Float:
        out = {desc::ColorInternalFmt::kRaw32, desc::ColorWriteFmt::kRaw32, desc::kSwzRgba,
               desc::pack_pixel_fmt(desc::kOrderRgb1, desc::kFmtR32F), false, 4u};
        return true;
    case P::kR32G32B32A32Float:
        out = {desc::ColorInternalFmt::kRaw128, desc::ColorWriteFmt::kRaw128, desc::kSwzRgba,
               desc::pack_pixel_fmt(desc::kOrderRgba, desc::kFmtRgba32F), false, 16u};
        return true;
    default:
        return false;
    }
}

bool map_zs_fmt(abi::PipeFmt f, desc::ZsFmt& zsf, desc::ZInternalFmt& zint) {
    switch (f) {
    case abi::PipeFmt::kZ16Unorm:
        zsf = desc::ZsFmt::kD16, zint = desc::ZInternalFmt::kD16;
        return true;
    case abi::PipeFmt::kZ24UnormS8Uint:
        zsf = desc::ZsFmt::kD24S8, zint = desc::ZInternalFmt::kD24;
        return true;
    case abi::PipeFmt::kZ32Float:
    case abi::PipeFmt::kZ32FloatS8X24Uint:
        zsf = desc::ZsFmt::kD32, zint = desc::ZInternalFmt::kD32;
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
    case abi::PipeWrap::kClampToEdge:
    case abi::PipeWrap::kClamp:             return desc::WrapMode::kClampToEdge;
    case abi::PipeWrap::kClampToBorder:     return desc::WrapMode::kClampToBorder;
    case abi::PipeWrap::kMirrorClampToEdge: return desc::WrapMode::kMirroredClampToEdge;
    default:                                return desc::WrapMode::kClampToEdge;
    }
}

uint32_t map_attrib_pixel_fmt(abi::PipeFmt f) {
    switch (f) {
    case abi::PipeFmt::kR32Float:          return desc::pack_pixel_fmt(desc::kOrderRgb1, desc::kFmtR32F);
    case abi::PipeFmt::kR32G32Float:       return desc::pack_pixel_fmt(desc::kOrderRgb1, desc::kFmtRg32F);
    case abi::PipeFmt::kR32G32B32Float:    return desc::pack_pixel_fmt(desc::kOrderRgb1, desc::kFmtRgb32F);
    case abi::PipeFmt::kR32G32B32A32Float: return desc::pack_pixel_fmt(desc::kOrderRgba, desc::kFmtRgba32F);
    case abi::PipeFmt::kR8G8B8A8Unorm:     return desc::pack_pixel_fmt(desc::kOrderRgba, desc::kFmtRgba8Unorm);
    case abi::PipeFmt::kB8G8R8A8Unorm:     return desc::pack_pixel_fmt(desc::kOrderBgra, desc::kFmtRgba8Unorm);
    case abi::PipeFmt::kR16G16Float:       return desc::pack_pixel_fmt(desc::kOrderRgb1, desc::kFmtRg16F);
    case abi::PipeFmt::kR16G16B16A16Float: return desc::pack_pixel_fmt(desc::kOrderRgba, desc::kFmtRgba16F);
    case abi::PipeFmt::kR32Uint:           return desc::pack_pixel_fmt(desc::kOrderRgb1, desc::kFmtR32Ui);
    case abi::PipeFmt::kR32Sint:           return desc::pack_pixel_fmt(desc::kOrderRgb1, desc::kFmtR32I);
    default:                               return desc::pack_pixel_fmt(desc::kOrderRgba, desc::kFmtRgba32F);
    }
}

uint32_t pack_clear_rgba8(const float c[4], bool bgra) {
    auto u8 = [](float v) -> uint32_t {
        if (v <= 0.0f) return 0u;
        if (v >= 1.0f) return 255u;
        return uint32_t(v * 255.0f + 0.5f);
    };
    const uint32_t r = u8(c[0]), g = u8(c[1]), b = u8(c[2]), a = u8(c[3]);
    return bgra ? ((a << 24) | (r << 16) | (g << 8) | b) : ((a << 24) | (b << 16) | (g << 8) | r);
}

// Convert a fixed-function pipe::Blend channel into Valhall's A + B*C blend function.
uint32_t encode_blend_chan(abi::PipeBlendFactor src, abi::PipeBlendFactor dst, abi::PipeBlendEq eq) {
    using F = abi::PipeBlendFactor;
    if (eq == abi::PipeBlendEq::kAdd && src == F::kSrcAlpha && dst == F::kOneMinusSrcAlpha) {
        // Dst + (Src - Dst) * SrcAlpha
        return desc::pack_blend_fn(desc::BlendOpA::kDst, false, desc::BlendOpB::kSrcMinusDst, false,
                                   desc::BlendOpC::kSrcAlpha, false);
    }
    if (eq == abi::PipeBlendEq::kAdd && src == F::kOne && dst == F::kOne) {
        // Src + Dst * 1
        return desc::pack_blend_fn(desc::BlendOpA::kSrc, false, desc::BlendOpB::kDst, false,
                                   desc::BlendOpC::kZero, true);
    }
    if (eq == abi::PipeBlendEq::kAdd && src == F::kOne && dst == F::kOneMinusSrcAlpha) {
        // Src + Dst * (1 - SrcAlpha)
        return desc::pack_blend_fn(desc::BlendOpA::kSrc, false, desc::BlendOpB::kDst, false,
                                   desc::BlendOpC::kSrcAlpha, true);
    }
    if (eq == abi::PipeBlendEq::kAdd && src == F::kZero && dst == F::kSrcColor) {
        // 0 + Dst * Src
        return desc::pack_blend_fn(desc::BlendOpA::kZero, false, desc::BlendOpB::kDst, false,
                                   desc::BlendOpC::kSrc, false);
    }
    if (eq == abi::PipeBlendEq::kAdd && src == F::kDstColor && dst == F::kZero) {
        // 0 + Src * Dst
        return desc::pack_blend_fn(desc::BlendOpA::kZero, false, desc::BlendOpB::kSrc, false,
                                   desc::BlendOpC::kDst, false);
    }
    if (eq == abi::PipeBlendEq::kSubtract && src == F::kOne && dst == F::kOne) {
        // 0 + (Src - Dst) * 1
        return desc::pack_blend_fn(desc::BlendOpA::kZero, false, desc::BlendOpB::kSrcMinusDst, false,
                                   desc::BlendOpC::kZero, true);
    }
    // Default opaque replace: 0 + Src * 1
    return desc::pack_blend_fn(desc::BlendOpA::kZero, false, desc::BlendOpB::kSrc, false,
                               desc::BlendOpC::kZero, true);
}

struct CsWriter {
    uint64_t* buf = nullptr;
    uint32_t cap = 0, len = 0;
    bool ok = true;

    void emit(uint64_t w) {
        if (len < cap) buf[len++] = w;
        else ok = false;
    }
    void mov32(uint32_t reg, uint32_t v) { emit(cs::move32(reg, v)); }
    void mov48(uint32_t reg, uint64_t v) { emit(cs::move48(reg, v)); }
    void mov64(uint32_t reg, uint64_t v) {
        if ((v >> 48) == 0ull) emit(cs::move48(reg, v));
        else {
            emit(cs::move32(reg, uint32_t(v)));
            emit(cs::move32(reg + 1u, uint32_t(v >> 32)));
        }
    }
};

} // namespace

bool ValhallPipe::init(Device& d, Group& g, FbDev& fb) {
    shutdown();
    dev = &d, group = &g, display = &fb;

    // Reserve [kPipeVaBase, kPipeVaBase + vram + guard + kPipeSysReach) in AS1 for gpu-srv BOs.
    vram_bytes_ = fb.vram_bytes & ~uint64_t(kPage - 1u);
    const uint64_t total_window = vram_bytes_ + kPage + kPipeSysReach;
    d.gpu_vm.va.reserve(kPipeVaBase, total_window);

    // Map display framebuffer physical pages at kPipeVaBase (offset 0) if contiguous DMA PA is known.
    if (fb.fb_dma && vram_bytes_) {
        const size_t pages = size_t(vram_bytes_ / kPage);
        auto* pa = static_cast<uint64_t*>(usr::malloc(sizeof(uint64_t) * pages));
        if (!pa) return shutdown(), fail("OOM mapping display VRAM");
        for (size_t i = 0; i < pages; ++i) pa[i] = (fb.fb_dma & ~uint64_t(kPage - 1u)) + uint64_t(i) * kPage;
        const bool ok = d.map_pages(d.gpu_vm, kPipeVaBase, pa, pages, 0u);
        usr::free(pa);
        if (!ok) return shutdown(), fail("map display VRAM in AS1");
    }

    if (!sys_heap_.init(vram_bytes_ + kPage, kPipeSysReach)) return shutdown(), fail("init sys heap");

    // Allocate persistent 3D/compute GPU arenas in AS1.
    const bool ok =
        d.alloc(d.gpu_vm, kTilerHeapBytes, 0u, tiler_heap_bo_) &&
        d.alloc(d.gpu_vm, kPolyListBytes, 0u, poly_list_bo_) &&
        d.alloc(d.gpu_vm, kGeomBufBytes, 0u, geom_buf_bo_) &&
        d.alloc(d.gpu_vm, kTlsBytes, 0u, tls_bo_) &&
        d.alloc(d.gpu_vm, kVarPosBytes, 0u, var_pos_bo_) &&
        d.alloc(d.gpu_vm, kPage, kMapReadOnly, sample_loc_bo_) &&
        d.alloc(d.gpu_vm, kDescRingBytes, kMapUncached, desc_bo_) &&
        d.alloc(d.gpu_vm, kCsRingBytes, kMapUncached, cs_bo_);
    if (!ok) return shutdown(), fail("alloc persistent Valhall pipe BOs");

    // Initialize standard 1x sample location (pixel center 0.5, 0.5 -> 0x88).
    if (uint8_t* p = sample_loc_bo_.at(0, 64)) {
        __builtin_memset(p, 0x88, 64);
    }

    desc_pos_ = 0;
    cs_pos_ = 0;
    ready_ = true;
    return true;
}

void ValhallPipe::shutdown() {
    if (dev) {
        if (ready_ && group && last_seq) (void)dev->wait(*group, 0u, last_seq, 500u);
        while (sys_maps_.size()) {
            SysMap m = sys_maps_.back();
            sys_maps_.pop();
            if (m.owned) dev->free(dev->gpu_vm, m.bo);
            else dev->unmap(dev->gpu_vm, va_of(m.off), m.size);
        }
        if (vram_bytes_) dev->unmap(dev->gpu_vm, kPipeVaBase, vram_bytes_);
        dev->free(dev->gpu_vm, tiler_heap_bo_);
        dev->free(dev->gpu_vm, poly_list_bo_);
        dev->free(dev->gpu_vm, geom_buf_bo_);
        dev->free(dev->gpu_vm, tls_bo_);
        dev->free(dev->gpu_vm, var_pos_bo_);
        dev->free(dev->gpu_vm, sample_loc_bo_);
        dev->free(dev->gpu_vm, desc_bo_);
        dev->free(dev->gpu_vm, cs_bo_);
    }
    sys_maps_.reset();
    sys_heap_.reset();
    ready_ = false;
    vram_bytes_ = 0;
    if (g_pipe == this) g_pipe = nullptr;
}

// --- System & Shared Memory Mapping Hooks ---

bool ValhallPipe::sys_take(uint64_t bytes, uint64_t& off, uint8_t*& cpu, uint64_t& size) {
    if (!ready_ || !bytes) return false;
    const uint64_t sz = align_up(bytes, kPage);
    if (sz > kMaxSingleChunk) return false; // gpu-srv expects a single contiguous CPU pointer
    const uint64_t o = sys_heap_.alloc(sz, kPage);
    if (!o) return false;
    Bo bo;
    if (!dev->alloc_at(dev->gpu_vm, va_of(o), sz, 0u, bo) || bo.count != 1u || !bo.chunks[0].cpu) {
        if (bo.bytes) dev->free(dev->gpu_vm, bo);
        sys_heap_.release(o, sz);
        return false;
    }
    SysMap m{o, sz, bo.chunks[0].cpu, bo, true};
    if (!sys_maps_.push(m)) {
        dev->free(dev->gpu_vm, bo);
        sys_heap_.release(o, sz);
        return false;
    }
    off = o, cpu = m.cpu, size = sz;
    return true;
}

uint64_t ValhallPipe::sys_give(uint64_t off) {
    for (size_t i = 0; i < sys_maps_.size(); ++i) {
        if (sys_maps_[i].off == off && sys_maps_[i].owned) {
            const uint64_t sz = sys_maps_[i].size;
            dev->free(dev->gpu_vm, sys_maps_[i].bo);
            sys_heap_.release(off, sz);
            sys_maps_[i] = sys_maps_.back();
            sys_maps_.pop();
            return sz;
        }
    }
    return 0;
}

bool ValhallPipe::sys_map(const uint64_t* bus, uint32_t count, uint32_t page, uint8_t* cpu, uint64_t& off) {
    if (!ready_ || !bus || !count || (page % kPage) != 0u) return false;
    const uint32_t sub = page / kPage;
    const size_t n4k = size_t(count) * sub;
    const uint64_t sz = uint64_t(n4k) * kPage;
    const uint64_t o = sys_heap_.alloc(sz, kPage);
    if (!o) return false;
    bool ok = false;
    if (sub == 1u) {
        ok = dev->map_pages(dev->gpu_vm, va_of(o), bus, n4k, 0u);
    } else {
        auto* pa4k = static_cast<uint64_t*>(usr::malloc(sizeof(uint64_t) * n4k));
        if (pa4k) {
            for (uint32_t i = 0; i < count; ++i)
                for (uint32_t s = 0; s < sub; ++s) pa4k[size_t(i) * sub + s] = bus[i] + uint64_t(s) * kPage;
            ok = dev->map_pages(dev->gpu_vm, va_of(o), pa4k, n4k, 0u);
            usr::free(pa4k);
        }
    }
    if (!ok || !sys_maps_.push(SysMap{o, sz, cpu, Bo{}, false})) {
        if (ok) dev->unmap(dev->gpu_vm, va_of(o), sz);
        sys_heap_.release(o, sz);
        return false;
    }
    off = o;
    return true;
}

void ValhallPipe::sys_unmap(uint64_t off) {
    for (size_t i = 0; i < sys_maps_.size(); ++i) {
        if (sys_maps_[i].off == off && !sys_maps_[i].owned) {
            const uint64_t sz = sys_maps_[i].size;
            dev->unmap(dev->gpu_vm, va_of(off), sz);
            sys_heap_.release(off, sz);
            sys_maps_[i] = sys_maps_.back();
            sys_maps_.pop();
            return;
        }
    }
}

uint8_t* ValhallPipe::sys_cpu(uint64_t off, uint64_t bytes) const {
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

// --- Descriptor & Command Stream Ring Allocation ---

void* ValhallPipe::alloc_desc(uint32_t bytes, uint32_t align, uint64_t& gpu_va) {
    if (!ready_ || bytes > kDescRingBytes) return nullptr;
    uint32_t pos = uint32_t(align_up(desc_pos_, align));
    if (pos + bytes > kDescRingBytes) {
        if (last_seq) (void)dev->wait(*group, 0u, last_seq, 2000u);
        pos = 0;
    }
    uint8_t* p = desc_bo_.at(pos, bytes);
    if (!p) return nullptr;
    __builtin_memset(p, 0, bytes);
    gpu_va = desc_bo_.va + pos;
    desc_pos_ = pos + bytes;
    return p;
}

bool ValhallPipe::submit_cs(const uint64_t* words, uint32_t count) {
    if (!ready_ || !count) return fail("empty CS");
    const uint32_t bytes = count * 8u;
    if (bytes > kCsRingBytes) return fail("CS too large");
    uint32_t pos = uint32_t(align_up(cs_pos_, 64u));
    if (pos + bytes > kCsRingBytes) {
        if (last_seq) (void)dev->wait(*group, 0u, last_seq, 2000u);
        pos = 0;
    }
    uint8_t* dst = cs_bo_.at(pos, bytes);
    if (!dst) return fail("CS BO chunk boundary");
    auto* dst64 = reinterpret_cast<volatile uint64_t*>(dst);
    for (uint32_t i = 0; i < count; ++i) dst64[i] = abi::cpu_to_le64(words[i]);
    cs_pos_ = pos + bytes;

    const uint64_t seq = dev->submit(*group, 0u, cs_bo_.va + pos, bytes);
    if (!seq) return fail("CSF submit failed");
    last_seq = seq;
    return true;
}

// --- Capabilities & Format Caps ---

void ValhallPipe::caps(abi::PipeCaps& c) const {
    c = {};
    c.level = uint32_t(abi::PipeLevel::kSm4);
    c.hw_level = c.level;
    c.features = abi::kPipeFeatHw | abi::kPipeFeatVertexHw | abi::kPipeFeatFlowControl |
                 abi::kPipeFeatVsTexture | abi::kPipeFeatInteger | abi::kPipeFeatNpot |
                 abi::kPipeFeatTex3d | abi::kPipeFeatTexCube | abi::kPipeFeatTexArray |
                 abi::kPipeFeatTexFloat | abi::kPipeFeatRtFloat | abi::kPipeFeatInstancing |
                 abi::kPipeFeatIndepBlend | abi::kPipeFeatDepthClamp | abi::kPipeFeatDepthFloat |
                 abi::kPipeFeatSrgb | abi::kPipeFeatCompute;
    c.features2 = abi::kPipeFeat2SrgbRender;
    c.max_tex_size = 8192u;
    c.max_tex3d_size = 2048u;
    c.max_cube_size = 8192u;
    c.max_layers = 256u;
    c.max_fs_units = 16u;
    c.max_vs_units = 16u;
    c.max_targets = 8u;
    c.max_attribs = 16u;
    c.max_varyings = 16u;
    c.max_cbuf_vec4s = 1024u;
    c.max_vs_insts = 65536u;
    c.max_fs_insts = 65536u;
    c.max_temps = 16u;
    c.max_point_size = desc::f32_bits(64.0f);
    c.max_line_width = desc::f32_bits(16.0f);
    c.sample_counts = 1u << 1; // 1x
    c.max_cs_threads = dev && dev->info.thread_max_workgroup ? dev->info.thread_max_workgroup : 1024u;
    c.max_cs_size_x = 1024u;
    c.max_cs_size_y = 1024u;
    c.max_cs_size_z = 64u;
    c.max_cs_shared = 32768u;
    c.max_cs_storage_bufs = 16u;
    c.max_cs_images = 8u;
    c.max_aniso = 16u;
    c.max_tex_bindings = 16u;
}

uint32_t ValhallPipe::fmt_caps(abi::PipeFmt fmt) const {
    uint32_t flags = 0;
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

// --- Shader Creation & Destruction ---

gpu::pipe::Shader* ValhallPipe::shader_create(const gpu::shader::Module& mod) {
    if (!ready_) return fail("Valhall pipe not ready"), nullptr;
    CompiledShader compiled;
    if (!compile_shader(mod, compiled)) {
        reason = compiled.error ? compiled.error : "Valhall shader compile failed";
        return nullptr;
    }

    auto* sh = static_cast<ValhallShader*>(usr::malloc(sizeof(ValhallShader)));
    if (!sh) return fail("OOM"), nullptr;
    *sh = ValhallShader{};
    sh->stage = compiled.stage;
    sh->preload = compiled.preload;
    sh->fau_count = compiled.fau_count;
    sh->num_varyings = compiled.num_varyings;
    sh->num_attribs = compiled.num_attribs;
    sh->num_color_outs = compiled.num_color_outs;
    for (uint32_t i = 0; i < 3u; ++i) sh->local_size[i] = compiled.local_size[i];
    sh->shared_bytes = compiled.shared_bytes;
    sh->inst_count = uint32_t(compiled.words.size());
    sh->uses_discard = compiled.uses_discard;
    sh->early_depth = compiled.early_depth;
    sh->uses_tex = compiled.uses_tex;
    sh->writes_depth = compiled.writes_depth;

    const uint64_t code_bytes = uint64_t(compiled.words.size()) * 8u;
    if (!code_bytes || !dev->alloc(dev->gpu_vm, code_bytes, kMapExec | kMapReadOnly, sh->code_bo)) {
        usr::free(sh);
        return fail("alloc shader code BO"), nullptr;
    }
    for (uint32_t i = 0; i < compiled.words.size(); ++i) {
        uint8_t* p = sh->code_bo.at(uint64_t(i) * 8u, 8u);
        if (p) *reinterpret_cast<uint64_t*>(p) = abi::cpu_to_le64(compiled.words[i]);
    }

    if (!dev->alloc(dev->gpu_vm, 64u, kMapReadOnly, sh->spd_bo)) {
        dev->free(dev->gpu_vm, sh->code_bo);
        usr::free(sh);
        return fail("alloc SPD BO"), nullptr;
    }
    desc::SpdCfg spd{};
    spd.stage = compiled.hw_stage();
    spd.requires_helper_threads = (mod.stage == gpu::shader::Stage::kFragment && compiled.uses_tex);
    spd.reg_alloc = compiled.reg_alloc();
    spd.preload = compiled.preload;
    spd.binary = sh->code_bo.va;
    uint32_t spd_words[8]{};
    desc::pack_spd(spd, spd_words);
    desc::write_words(sh->spd_bo.at(0, 32), spd_words, 8u);

    ++shaders_live;
    return reinterpret_cast<gpu::pipe::Shader*>(sh);
}

void ValhallPipe::shader_destroy(gpu::pipe::Shader* p) {
    if (!p) return;
    auto* sh = reinterpret_cast<ValhallShader*>(p);
    if (dev) {
        dev->free(dev->gpu_vm, sh->spd_bo);
        dev->free(dev->gpu_vm, sh->code_bo);
    }
    usr::free(sh);
    if (shaders_live) --shaders_live;
}

// --- Stage Resource Tables (SRT), FAU Uniforms, and TSD ---

bool ValhallPipe::build_stage_resources(const gpu::pipe::State& st, uint32_t stage, const ValhallShader& sh,
                                        uint64_t& srt_va, uint64_t& fau_va, uint32_t& fau_words, uint64_t& tsd_va) {
    // 1. Thread / Workgroup Local Storage Descriptor (TSD, 32B)
    desc::TsdCfg tsd{};
    tsd.tls_base = tls_bo_.va;
    if (stage == gpu::pipe::kStageCs && sh.shared_bytes > 0u) {
        tsd.wls_instances = 1u;
        tsd.wls_size_base = 1u;
        tsd.wls_size_scale = desc::log2_u32(uint32_t(align_up(sh.shared_bytes, 64u)));
        tsd.wls_base = tls_bo_.va + (kTlsBytes / 2u);
    }
    uint32_t tsd_w[8]{};
    desc::pack_tsd(tsd, tsd_w);
    void* tsd_p = alloc_desc(32u, 64u, tsd_va);
    if (!tsd_p) return fail("alloc TSD");
    desc::write_words(tsd_p, tsd_w, 8u);

    // 2. FAU Uniform Buffer (cb[stage][0], up to 64 dwords = 256 bytes)
    fau_va = 0;
    fau_words = 0;
    const gpu::pipe::CBuf& cb0 = st.cb[stage][0];
    if (cb0.bytes > 0u && sh.fau_count > 0u) {
        const uint32_t nbytes = uint32_t(align_up(cb0.bytes < 256u ? cb0.bytes : 256u, 8u));
        void* fp = alloc_desc(nbytes, 64u, fau_va);
        if (!fp) return fail("alloc FAU");
        const uint8_t* src = cb0.cpu ? cb0.cpu : sys_cpu(cb0.mem.vram, cb0.bytes);
        if (src) __builtin_memcpy(fp, src, cb0.bytes < nbytes ? cb0.bytes : nbytes);
        fau_words = nbytes / 8u; // number of 64-bit FAU slots
    }

    // 3. Table 0: I/O (VS attributes / FS varyings / CS storage buffers)
    uint64_t tbl_va[4]{};
    uint32_t tbl_bytes[4]{};

    if (stage == 0u) { // Vertex: Attribute/Buffer descriptors
        const uint32_t n = st.nattrib ? st.nattrib : 1u;
        tbl_bytes[kTableIo] = n * 32u;
        uint8_t* tp = static_cast<uint8_t*>(alloc_desc(tbl_bytes[kTableIo], 64u, tbl_va[kTableIo]));
        if (!tp) return fail("alloc VS attr table");
        for (uint32_t i = 0; i < st.nattrib; ++i) {
            const auto& a = st.attrib[i];
            const auto& vb = st.vb[a.slot];
            desc::BufferCfg bc{};
            bc.buf_type = desc::BufType::kStructure;
            bc.size = uint32_t(vb.mem.size > a.offset ? vb.mem.size - a.offset : 0u);
            bc.address = vb.mem.size ? va_of(vb.mem.vram + a.offset) : 0ull;
            bc.stride = vb.stride;
            bc.conversion = map_attrib_pixel_fmt(a.fmt);
            uint32_t bw[8]{};
            desc::pack_buffer(bc, bw);
            desc::write_words(tp + i * 32u, bw, 8u);
        }
    } else if (stage == gpu::pipe::kStageFs) { // Fragment: Varying buffer descriptors
        const uint32_t n = sh.num_varyings ? sh.num_varyings : 1u;
        tbl_bytes[kTableIo] = n * 32u;
        uint8_t* tp = static_cast<uint8_t*>(alloc_desc(tbl_bytes[kTableIo], 64u, tbl_va[kTableIo]));
        if (!tp) return fail("alloc FS varying table");
        for (uint32_t i = 0; i < n; ++i) {
            desc::BufferCfg bc{};
            bc.buf_type = desc::BufType::kSimple;
            bc.size = kVarPosBytes / 2u;
            bc.address = var_pos_bo_.va + (kVarPosBytes / 2u) + uint64_t(i) * 16u;
            bc.stride = n * 16u;
            bc.conversion = desc::pack_pixel_fmt(desc::kOrderRgba, desc::kFmtRgba32F);
            uint32_t bw[8]{};
            desc::pack_buffer(bc, bw);
            desc::write_words(tp + i * 32u, bw, 8u);
        }
    } else if (stage == gpu::pipe::kStageCs) { // Compute: Storage buffer descriptors
        constexpr uint32_t kMaxCsSbufs = 16u;
        tbl_bytes[kTableIo] = kMaxCsSbufs * 32u;
        uint8_t* tp = static_cast<uint8_t*>(alloc_desc(tbl_bytes[kTableIo], 64u, tbl_va[kTableIo]));
        if (!tp) return fail("alloc CS sbuf table");
        for (uint32_t i = 0; i < kMaxCsSbufs; ++i) {
            desc::BufferCfg bc{};
            bc.buf_type = desc::BufType::kSimple;
            bc.size = uint32_t(st.sbuf[i].size);
            bc.address = st.sbuf[i].size ? va_of(st.sbuf[i].vram) : 0ull;
            uint32_t bw[8]{};
            desc::pack_buffer(bc, bw);
            desc::write_words(tp + i * 32u, bw, 8u);
        }
    }

    // 4. Table 1: VS output pos/varying buffers (entries 0..1) + UBOs (entries 2..17)
    constexpr uint32_t kBufEntries = 18u;
    tbl_bytes[kTableBuf] = kBufEntries * 32u;
    uint8_t* bp = static_cast<uint8_t*>(alloc_desc(tbl_bytes[kTableBuf], 64u, tbl_va[kTableBuf]));
    if (!bp) return fail("alloc buf table");
    {
        desc::BufferCfg pos{};
        pos.buf_type = desc::BufType::kSimple;
        pos.size = kVarPosBytes / 2u;
        pos.address = var_pos_bo_.va;
        pos.stride = 16u;
        uint32_t pw[8]{};
        desc::pack_buffer(pos, pw);
        desc::write_words(bp + 0u, pw, 8u);

        desc::BufferCfg var{};
        var.buf_type = desc::BufType::kSimple;
        var.size = kVarPosBytes / 2u;
        var.address = var_pos_bo_.va + (kVarPosBytes / 2u);
        var.stride = 16u;
        desc::pack_buffer(var, pw);
        desc::write_words(bp + 32u, pw, 8u);
    }
    for (uint32_t i = 0; i < gpu::pipe::kMaxCbufs; ++i) {
        const auto& cb = st.cb[stage][i];
        if (!cb.bytes) continue;
        uint64_t addr = 0;
        if (cb.mem.size) {
            addr = va_of(cb.mem.vram);
        } else if (cb.cpu) {
            void* copy = alloc_desc(uint32_t(align_up(cb.bytes, 16u)), 64u, addr);
            if (!copy) return fail("alloc inline UBO");
            __builtin_memcpy(copy, cb.cpu, cb.bytes);
        }
        desc::BufferCfg bc{};
        bc.buf_type = desc::BufType::kSimple;
        bc.size = cb.bytes;
        bc.address = addr;
        uint32_t bw[8]{};
        desc::pack_buffer(bc, bw);
        desc::write_words(bp + (2u + i) * 32u, bw, 8u);
    }

    // 5. Table 2 & 3: Textures + Generic Planes & Samplers
    if (sh.uses_tex) {
        constexpr uint32_t kTexEntries = 16u;
        tbl_bytes[kTableTex] = kTexEntries * 32u;
        tbl_bytes[kTableSampler] = kTexEntries * 32u;
        uint8_t* txp = static_cast<uint8_t*>(alloc_desc(tbl_bytes[kTableTex], 64u, tbl_va[kTableTex]));
        uint8_t* smp = static_cast<uint8_t*>(alloc_desc(tbl_bytes[kTableSampler], 64u, tbl_va[kTableSampler]));
        if (!txp || !smp) return fail("alloc tex/sampler tables");

        for (uint32_t u = 0; u < kTexEntries; ++u) {
            const auto& tb = st.tex[stage][u];
            if (!tb.bound()) continue;
            ColorFmtMap fm{};
            if (!map_color_fmt(tb.tex.fmt, fm)) continue;

            uint64_t plane_va = 0;
            void* plp = alloc_desc(32u, 64u, plane_va);
            if (!plp) return fail("alloc plane desc");
            desc::PlaneCfg pc{};
            pc.order = desc::ClumpOrder::kLinear;
            pc.clump_fmt = (fm.bpp == 1u) ? desc::ClumpFmt::kRaw8 : (fm.bpp == 2u) ? desc::ClumpFmt::kRaw16
                         : (fm.bpp == 8u) ? desc::ClumpFmt::kRaw64 : (fm.bpp == 16u) ? desc::ClumpFmt::kRaw128
                                          : desc::ClumpFmt::kRaw32;
            pc.row_stride = tb.tex.pitch ? tb.tex.pitch : (tb.tex.width * fm.bpp);
            pc.slice_stride = pc.row_stride * tb.tex.height;
            pc.size = uint32_t(tb.tex.mem.size);
            pc.pointer = va_of(tb.tex.mem.vram);
            pc.width = tb.tex.width;
            pc.height = tb.tex.height;
            uint32_t plw[8]{};
            desc::pack_generic_plane(pc, plw);
            desc::write_words(plp, plw, 8u);

            desc::TexCfg tc{};
            tc.dim = (tb.tex.target == abi::PipeTexTarget::k1D) ? desc::TexDim::k1D
                   : (tb.tex.target == abi::PipeTexTarget::k3D) ? desc::TexDim::k3D
                   : (tb.tex.target == abi::PipeTexTarget::kCube) ? desc::TexDim::kCube : desc::TexDim::k2D;
            tc.format = fm.pixel_fmt;
            tc.width = tb.tex.width;
            tc.height = tb.tex.height;
            tc.depth = tb.tex.depth;
            tc.levels = tb.tex.levels;
            tc.swizzle = desc::pack_swizzle(tb.tex.swizzle[0], tb.tex.swizzle[1], tb.tex.swizzle[2], tb.tex.swizzle[3]);
            tc.surfaces = plane_va;
            uint32_t tw[8]{};
            desc::pack_texture(tc, tw);
            desc::write_words(txp + u * 32u, tw, 8u);

            desc::SamplerCfg sc{};
            sc.wrap_s = map_wrap(tb.samp.wrap[0]);
            sc.wrap_t = map_wrap(tb.samp.wrap[1]);
            sc.wrap_r = map_wrap(tb.samp.wrap[2]);
            sc.normalized = !tb.samp.unnormalized;
            sc.min_nearest = (tb.samp.min == abi::PipeFilter::kNearest);
            sc.mag_nearest = (tb.samp.mag == abi::PipeFilter::kNearest);
            sc.mip_mode = (tb.samp.mip == abi::PipeMipFilter::kNone) ? desc::MipMode::kNone
                        : (tb.samp.mip == abi::PipeMipFilter::kNearest) ? desc::MipMode::kNearest
                                                                        : desc::MipMode::kTrilinear;
            sc.max_aniso = tb.samp.max_aniso ? tb.samp.max_aniso : 1u;
            uint32_t sw[8]{};
            desc::pack_sampler(sc, sw);
            desc::write_words(smp + u * 32u, sw, 8u);
        }
    }

    // 6. Top-level Resource Table (4 entries * 16 bytes = 64 bytes)
    uint8_t* rp = static_cast<uint8_t*>(alloc_desc(64u, 64u, srt_va));
    if (!rp) return fail("alloc SRT");
    for (uint32_t t = 0; t < 4u; ++t) {
        desc::ResourceCfg rc{};
        rc.address = tbl_va[t];
        rc.contains_descriptors = true;
        rc.size = tbl_bytes[t];
        uint32_t rw[4]{};
        desc::pack_resource(rc, rw);
        desc::write_words(rp + t * 16u, rw, 4u);
    }
    return true;
}

// --- 3D Graphics Draw Submission (RUN_IDVS + RUN_FRAGMENT) ---

bool ValhallPipe::draw_supported(const gpu::pipe::State& st, const gpu::pipe::Draw& dr) {
    if (!ready_) return fail("not ready");
    if (!st.vs || !st.fs) return fail("missing VS or FS");
    if (st.gs || st.tes || st.tcs) return fail("GS/tess unsupported");
    if (!dr.count || !dr.instances) return fail("empty draw");
    if (gpu::pipe::target_samples(st) > 1u) return fail("MSAA unsupported");
    desc::DrawMode dm{};
    if (!map_draw_mode(dr.prim, dm)) return fail("unsupported primitive");
    if (dr.indexed && st.ib.index_bytes != 1u && st.ib.index_bytes != 2u && st.ib.index_bytes != 4u)
        return fail("invalid index width");
    if (st.ncolor > 8u) return fail("too many render targets");
    bool any_target = false;
    for (uint32_t i = 0; i < st.ncolor; ++i) {
        if (!st.color[i].valid()) continue;
        ColorFmtMap cm{};
        if (!map_color_fmt(st.color[i].fmt, cm)) return fail("unsupported color format");
        any_target = true;
    }
    if (st.zs.valid()) {
        desc::ZsFmt zsf{};
        desc::ZInternalFmt zint{};
        if (!map_zs_fmt(st.zs.fmt, zsf, zint)) return fail("unsupported depth format");
        any_target = true;
    }
    if (!any_target) return fail("no valid render target");
    return true;
}

bool ValhallPipe::draw(gpu::pipe::State& st, const gpu::pipe::Draw& dr) {
    if (!dr.supported && !draw_supported(st, dr)) return false;

    const auto& vs = *reinterpret_cast<const ValhallShader*>(st.vs);
    const auto& fs = *reinterpret_cast<const ValhallShader*>(st.fs);

    // Determine framebuffer dimensions from first valid target.
    uint32_t fb_w = 0, fb_h = 0;
    for (uint32_t i = 0; i < st.ncolor; ++i) {
        if (st.color[i].valid()) {
            fb_w = st.color[i].width, fb_h = st.color[i].height;
            break;
        }
    }
    if (!fb_w && st.zs.valid()) fb_w = st.zs.width, fb_h = st.zs.height;
    if (!fb_w || !fb_h) return fail("zero framebuffer dimensions");

    // 1. Build VS & FS resource tables, FAU uniforms, and TSDs.
    uint64_t vs_srt = 0, vs_fau = 0, vs_tsd = 0;
    uint32_t vs_fau_words = 0;
    uint64_t fs_srt = 0, fs_fau = 0, fs_tsd = 0;
    uint32_t fs_fau_words = 0;
    if (!build_stage_resources(st, 0u, vs, vs_srt, vs_fau, vs_fau_words, vs_tsd)) return false;
    if (!build_stage_resources(st, gpu::pipe::kStageFs, fs, fs_srt, fs_fau, fs_fau_words, fs_tsd)) return false;

    // 2. Pack Tiler Heap (32B) and Tiler Context (128B).
    uint64_t heap_va = 0, tiler_va = 0;
    void* heap_p = alloc_desc(32u, 64u, heap_va);
    void* tiler_p = alloc_desc(128u, 64u, tiler_va);
    if (!heap_p || !tiler_p) return fail("alloc tiler descriptors");

    desc::TilerHeapCfg th{};
    th.size = kTilerHeapBytes;
    th.base = tiler_heap_bo_.va;
    th.bottom = tiler_heap_bo_.va;
    th.top = tiler_heap_bo_.va + kTilerHeapBytes;
    uint32_t th_w[8]{};
    desc::pack_tiler_heap(th, th_w);
    desc::write_words(heap_p, th_w, 8u);

    desc::TilerCtxCfg tc{};
    tc.polygon_list = poly_list_bo_.va;
    tc.hierarchy_mask = 0x28u;
    tc.first_provoking_vertex = (st.rs.flags & abi::kPipeRsFlatFirst) != 0u;
    tc.fb_width = fb_w;
    tc.fb_height = fb_h;
    tc.heap = heap_va;
    tc.geom_buf = geom_buf_bo_.va;
    tc.geom_buf_size = kGeomBufBytes;
    uint32_t tc_w[32]{};
    desc::pack_tiler_ctx(tc, tc_w);
    desc::write_words(tiler_p, tc_w, 32u);

    // 3. Pack Blend Descriptors (rt_count * 16B) and Depth/Stencil Descriptor (32B).
    const uint32_t rt_count = st.ncolor ? st.ncolor : 1u;
    uint64_t blend_va = 0, zsd_va = 0;
    uint8_t* blend_p = static_cast<uint8_t*>(alloc_desc(rt_count * 16u, 64u, blend_va));
    void* zsd_p = alloc_desc(32u, 64u, zsd_va);
    if (!blend_p || !zsd_p) return fail("alloc blend/zsd");

    uint8_t rt_mask = 0;
    for (uint32_t i = 0; i < rt_count; ++i) {
        desc::BlendCfg bc{};
        bc.rt = i;
        if (i < st.ncolor && st.color[i].valid()) {
            rt_mask |= uint8_t(1u << i);
            ColorFmtMap cm{};
            (void)map_color_fmt(st.color[i].fmt, cm);
            const auto& b = st.blend[i];
            bc.enable = true;
            bc.srgb = cm.srgb;
            bc.color_mask = b.color_mask;
            bc.conversion = cm.pixel_fmt;
            if (b.enable) {
                bc.load_dst = true;
                bc.mode = desc::BlendMode::kFixedFunction;
                bc.rgb_fn = encode_blend_chan(b.src_rgb, b.dst_rgb, b.eq_rgb);
                bc.alpha_fn = encode_blend_chan(b.src_a, b.dst_a, b.eq_a);
            } else {
                bc.load_dst = false;
                bc.mode = desc::BlendMode::kOpaque;
            }
        } else {
            bc.enable = false;
            bc.mode = desc::BlendMode::kOff;
            bc.color_mask = 0;
        }
        uint32_t bw[4]{};
        desc::pack_blend(bc, bw);
        desc::write_words(blend_p + i * 16u, bw, 4u);
    }

    desc::DsCfg ds{};
    ds.depth_write_en = st.zs.valid() && st.ds.depth_write;
    ds.depth_func = (st.zs.valid() && st.ds.depth_test) ? map_cmp(st.ds.depth_func) : desc::Func::kAlways;
    ds.depth_source = fs.writes_depth ? desc::DepthSource::kShader : desc::DepthSource::kFixedFunction;
    ds.depth_cull_en = (st.rs.flags & abi::kPipeRsDepthClamp) == 0u;
    ds.stencil_enable = st.zs.valid() && st.ds.stencil;
    ds.front_cmp = map_cmp(st.ds.front.func);
    ds.front_sfail = map_stencil_op(st.ds.front.fail);
    ds.front_zfail = map_stencil_op(st.ds.front.zfail);
    ds.front_zpass = map_stencil_op(st.ds.front.zpass);
    ds.front_wmask = st.ds.front.writemask;
    ds.front_vmask = st.ds.front.mask;
    ds.front_ref = st.ds.front.ref;
    ds.back_cmp = map_cmp(st.ds.back.func);
    ds.back_sfail = map_stencil_op(st.ds.back.fail);
    ds.back_zfail = map_stencil_op(st.ds.back.zfail);
    ds.back_zpass = map_stencil_op(st.ds.back.zpass);
    ds.back_wmask = st.ds.back.writemask;
    ds.back_vmask = st.ds.back.mask;
    ds.back_ref = st.ds.back.ref;
    uint32_t dsw[8]{};
    desc::pack_depth_stencil(ds, dsw);
    desc::write_words(zsd_p, dsw, 8u);

    // 4. Pack Framebuffer Descriptor (64B FBD + optional 64B ZS CRC Ext + rt_count * 64B RTDs).
    const bool has_zs = st.zs.valid();
    const uint32_t fbd_total_bytes = 64u + (has_zs ? 64u : 0u) + rt_count * 64u;
    uint64_t fbd_va = 0;
    uint8_t* fbd_p = static_cast<uint8_t*>(alloc_desc(fbd_total_bytes, 64u, fbd_va));
    if (!fbd_p) return fail("alloc FBD");

    desc::ZsFmt zsf = desc::ZsFmt::kD24S8;
    desc::ZInternalFmt zint = desc::ZInternalFmt::kD24;
    if (has_zs) (void)map_zs_fmt(st.zs.fmt, zsf, zint);

    desc::FbdCfg fbd{};
    fbd.width = fb_w;
    fbd.height = fb_h;
    fbd.bound_max_x = fb_w - 1u;
    fbd.bound_max_y = fb_h - 1u;
    fbd.tile_size = 16u;
    fbd.rt_count = rt_count;
    fbd.color_buf_alloc = rt_count * 4096u;
    fbd.first_provoking_vertex = tc.first_provoking_vertex;
    fbd.has_zs_crc_ext = has_zs;
    fbd.z_internal_fmt = zint;
    fbd.z_write_en = has_zs;
    fbd.s_write_en = has_zs && gpu::pipe::fmt_has_stencil(st.zs.fmt);
    fbd.tiler = tiler_va;
    fbd.sample_locations = sample_loc_bo_.va;
    uint32_t fbd_w[16]{};
    desc::pack_fbd(fbd, fbd_w);
    desc::write_words(fbd_p, fbd_w, 16u);

    uint32_t fbd_off = 64u;
    if (has_zs) {
        desc::ZsExtCfg zs{};
        zs.write_fmt = zsf;
        zs.block_fmt = desc::BlockFmt::kLinear;
        zs.clean_tile_write = false;
        zs.base = va_of(st.zs.mem.vram);
        zs.row_stride = st.zs.pitch;
        zs.surface_stride = st.zs.pitch * st.zs.height;
        uint32_t zsw[16]{};
        desc::pack_zs_ext(zs, zsw);
        desc::write_words(fbd_p + fbd_off, zsw, 16u);
        fbd_off += 64u;
    }
    for (uint32_t i = 0; i < rt_count; ++i) {
        desc::RtdCfg rtd{};
        rtd.internal_buf_offset = i * 1024u;
        if (i < st.ncolor && st.color[i].valid()) {
            ColorFmtMap cm{};
            (void)map_color_fmt(st.color[i].fmt, cm);
            rtd.internal_fmt = cm.internal;
            rtd.write_enable = true;
            rtd.writeback_fmt = cm.wb;
            rtd.block_fmt = desc::BlockFmt::kLinear;
            rtd.srgb = cm.srgb;
            rtd.swizzle = cm.swizzle;
            rtd.clean_tile_write = false;
            rtd.base = va_of(st.color[i].mem.vram);
            rtd.row_stride = st.color[i].pitch;
            rtd.surface_stride = st.color[i].pitch * st.color[i].height;
        } else {
            rtd.write_enable = false;
            rtd.block_fmt = desc::BlockFmt::kNoWrite;
        }
        uint32_t rtw[16]{};
        desc::pack_rtd(rtd, rtw);
        desc::write_words(fbd_p + fbd_off, rtw, 16u);
        fbd_off += 64u;
    }

    // 5. Build CSF 3D command stream (IDVS vertex/tiler + fragment pass).
    uint64_t words[96]{};
    CsWriter w{words, 96u, 0u, true};

    w.emit(cs::req_resource(false, true, true, true));
    w.emit(cs::set_sb_entry(0u, 1u));
    w.mov48(80u, heap_va);
    w.emit(cs::heap_set(80u));
    w.emit(cs::heap_operation(cs::HeapOp::kVertexTilerStarted, 0u, 1u));

    // IDVS staging registers
    w.mov48(desc::sr::idvs::kSrt0, vs_srt);
    w.mov48(desc::sr::idvs::kSrt1, fs_srt);
    w.mov64(desc::sr::idvs::kFau0, vs_fau | (uint64_t(vs_fau_words & 0xFFu) << 56));
    w.mov64(desc::sr::idvs::kFau1, fs_fau | (uint64_t(fs_fau_words & 0xFFu) << 56));
    w.mov48(desc::sr::idvs::kSpd0, vs.spd_bo.va);
    w.mov48(desc::sr::idvs::kSpd1, fs.spd_bo.va);
    w.mov48(desc::sr::idvs::kTsd0, vs_tsd);
    w.mov48(desc::sr::idvs::kTsd1, fs_tsd);

    w.mov32(desc::sr::idvs::kGlobalAttrOffset, 0u);
    w.mov32(desc::sr::idvs::kIndexCount, dr.count);
    w.mov32(desc::sr::idvs::kInstanceCount, dr.instances);
    w.mov32(desc::sr::idvs::kIndexOffset, dr.indexed ? dr.first : 0u);
    w.mov32(desc::sr::idvs::kVertexOffset, dr.indexed ? uint32_t(dr.base_vertex) : dr.first);
    w.mov32(desc::sr::idvs::kInstanceOffset, dr.base_instance);
    w.mov32(desc::sr::idvs::kDcd2, 0u);

    w.mov48(desc::sr::idvs::kTilerCtx, tiler_va);

    // Scissor box (inclusive min/max pixels)
    uint16_t sc_min_x = 0, sc_min_y = 0, sc_max_x = uint16_t(fb_w - 1u), sc_max_y = uint16_t(fb_h - 1u);
    if (st.scissor_en && st.scissor.w && st.scissor.h) {
        sc_min_x = uint16_t(st.scissor.x);
        sc_min_y = uint16_t(st.scissor.y);
        sc_max_x = uint16_t(st.scissor.x + st.scissor.w - 1u);
        sc_max_y = uint16_t(st.scissor.y + st.scissor.h - 1u);
    }
    const uint64_t sc_box = desc::pack_scissor(sc_min_x, sc_min_y, sc_max_x, sc_max_y);
    w.mov32(desc::sr::idvs::kScissorBox, uint32_t(sc_box));
    w.mov32(desc::sr::idvs::kScissorBox + 1u, uint32_t(sc_box >> 32));

    w.mov32(desc::sr::idvs::kLowDepthClamp, desc::f32_bits(st.vp.znear));
    w.mov32(desc::sr::idvs::kHighDepthClamp, desc::f32_bits(st.vp.zfar));
    w.mov48(desc::sr::idvs::kOq, 0ull);
    w.mov32(desc::sr::idvs::kVarySize, fs.num_varyings * 16u);
    w.mov48(desc::sr::idvs::kBlendDesc, blend_va);
    w.mov48(desc::sr::idvs::kZsd, zsd_va);

    desc::DrawMode dm = desc::DrawMode::kTriangles;
    (void)map_draw_mode(dr.prim, dm);
    desc::IndexType it = desc::IndexType::kNone;
    if (dr.indexed) {
        it = (st.ib.index_bytes == 1u) ? desc::IndexType::kU8
           : (st.ib.index_bytes == 2u) ? desc::IndexType::kU16 : desc::IndexType::kU32;
        w.mov32(desc::sr::idvs::kIndexBufSize, uint32_t(st.ib.mem.size));
        w.mov48(desc::sr::idvs::kIndexBuf, va_of(st.ib.mem.vram));
    } else {
        w.mov32(desc::sr::idvs::kIndexBufSize, 0u);
        w.mov48(desc::sr::idvs::kIndexBuf, 0ull);
    }

    const uint32_t prim_flags = desc::pack_primitive_flags(dm, it, false, dr.indexed && st.ib.restart_fits(),
                                                           ds.depth_cull_en, ds.depth_cull_en);
    w.mov32(desc::sr::idvs::kTilerFlags, prim_flags);

    desc::DcdFlags0 f0{};
    f0.front_ccw = (st.rs.flags & abi::kPipeRsFrontCcw) != 0u;
    f0.cull_front = (st.rs.cull == abi::PipeCull::kFront || st.rs.cull == abi::PipeCull::kFrontAndBack);
    f0.cull_back = (st.rs.cull == abi::PipeCull::kBack || st.rs.cull == abi::PipeCull::kFrontAndBack);
    f0.pixel_kill = fs.early_depth ? desc::PixelKill::kForceEarly : desc::PixelKill::kForceLate;
    f0.zs_update = f0.pixel_kill;
    f0.mod_coverage = fs.uses_discard;
    w.mov32(desc::sr::idvs::kDcd0, desc::pack_dcd_flags0(f0));
    w.mov32(desc::sr::idvs::kDcd1, desc::pack_dcd_flags1(uint16_t(st.ms.mask & 0xFFFFu), rt_mask));
    w.mov32(desc::sr::idvs::kPrimSize, desc::f32_bits(st.rs.point_size > 0.0f ? st.rs.point_size : 1.0f));

    cs::IdvsSel sel{};
    sel.fragment_srt = true;
    sel.fragment_tsd = true;
    w.emit(cs::run_idvs(0u, sel, 0u));
    w.emit(cs::finish_tiling());
    w.emit(cs::wait(1u << 0));
    w.emit(cs::heap_operation(cs::HeapOp::kVertexTilerCompleted, 0u, 1u));

    // Fragment pass over the tiled framebuffer
    const uint32_t tile_w = (fb_w + 15u) / 16u;
    const uint32_t tile_h = (fb_h + 15u) / 16u;
    w.mov64(desc::sr::fragment::kFbdPtr, desc::pack_fbd_ptr(fbd_va, rt_count, has_zs));
    w.mov32(desc::sr::fragment::kBboxMin, 0u);
    w.mov32(desc::sr::fragment::kBboxMax, ((tile_h - 1u) << 16) | (tile_w - 1u));
    w.emit(cs::run_fragment(false, 0u));
    w.emit(cs::finish_fragment(true, 1u << 0, 0u, 0u, 1u));
    w.emit(cs::wait(0xFFu));

    if (!w.ok || !submit_cs(words, w.len)) return false;
    ++draws;
    return true;
}

// --- Hardware Clear Submission (Fragment-only FBD clear pass) ---

bool ValhallPipe::clear(gpu::pipe::State& st, const gpu::pipe::Clear& cl) {
    if (!ready_) return fail("not ready");
    if (!cl.mask) return true;
    if (st.scissor_en) return fail("scissored clear unsupported");

    uint32_t fb_w = 0, fb_h = 0;
    const bool clr_color = (cl.mask & abi::kPipeClearColor) != 0u;
    const bool clr_depth = (cl.mask & abi::kPipeClearDepth) != 0u && st.zs.valid();
    const bool clr_stencil = (cl.mask & abi::kPipeClearStencil) != 0u && st.zs.valid();

    for (uint32_t i = 0; i < st.ncolor; ++i) {
        if (!st.color[i].valid()) continue;
        ColorFmtMap cm{};
        if (!map_color_fmt(st.color[i].fmt, cm)) return fail("unsupported clear color format");
        if (!fb_w) fb_w = st.color[i].width, fb_h = st.color[i].height;
    }
    desc::ZsFmt zsf = desc::ZsFmt::kD24S8;
    desc::ZInternalFmt zint = desc::ZInternalFmt::kD24;
    if (st.zs.valid()) {
        if (!map_zs_fmt(st.zs.fmt, zsf, zint)) return fail("unsupported clear depth format");
        if (!fb_w) fb_w = st.zs.width, fb_h = st.zs.height;
    }
    if (!fb_w || !fb_h) return fail("no target to clear");

    const uint32_t rt_count = st.ncolor ? st.ncolor : 1u;
    const bool has_zs = clr_depth || clr_stencil;
    const uint32_t fbd_bytes = 64u + (has_zs ? 64u : 0u) + rt_count * 64u;
    uint64_t fbd_va = 0;
    uint8_t* fbd_p = static_cast<uint8_t*>(alloc_desc(fbd_bytes, 64u, fbd_va));
    if (!fbd_p) return fail("alloc clear FBD");

    desc::FbdCfg fbd{};
    fbd.width = fb_w;
    fbd.height = fb_h;
    fbd.bound_max_x = fb_w - 1u;
    fbd.bound_max_y = fb_h - 1u;
    fbd.tile_size = 16u;
    fbd.rt_count = rt_count;
    fbd.color_buf_alloc = rt_count * 4096u;
    fbd.has_zs_crc_ext = has_zs;
    fbd.z_internal_fmt = zint;
    fbd.z_write_en = clr_depth;
    fbd.z_clear = cl.depth;
    fbd.s_write_en = clr_stencil;
    fbd.s_clear = cl.stencil;
    fbd.sample_locations = sample_loc_bo_.va;
    uint32_t fbd_w[16]{};
    desc::pack_fbd(fbd, fbd_w);
    desc::write_words(fbd_p, fbd_w, 16u);

    uint32_t fbd_off = 64u;
    if (has_zs) {
        desc::ZsExtCfg zs{};
        zs.write_fmt = zsf;
        zs.block_fmt = desc::BlockFmt::kLinear;
        zs.clean_tile_write = true;
        zs.base = va_of(st.zs.mem.vram);
        zs.row_stride = st.zs.pitch;
        zs.surface_stride = st.zs.pitch * st.zs.height;
        uint32_t zsw[16]{};
        desc::pack_zs_ext(zs, zsw);
        desc::write_words(fbd_p + fbd_off, zsw, 16u);
        fbd_off += 64u;
    }
    for (uint32_t i = 0; i < rt_count; ++i) {
        desc::RtdCfg rtd{};
        rtd.internal_buf_offset = i * 1024u;
        if (clr_color && i < st.ncolor && st.color[i].valid()) {
            ColorFmtMap cm{};
            (void)map_color_fmt(st.color[i].fmt, cm);
            rtd.internal_fmt = cm.internal;
            rtd.write_enable = true;
            rtd.writeback_fmt = cm.wb;
            rtd.block_fmt = desc::BlockFmt::kLinear;
            rtd.srgb = cm.srgb;
            rtd.swizzle = cm.swizzle;
            rtd.clean_tile_write = true;
            rtd.base = va_of(st.color[i].mem.vram);
            rtd.row_stride = st.color[i].pitch;
            rtd.surface_stride = st.color[i].pitch * st.color[i].height;
            const bool bgra = (st.color[i].fmt == abi::PipeFmt::kB8G8R8A8Unorm ||
                               st.color[i].fmt == abi::PipeFmt::kB8G8R8A8Srgb);
            rtd.clear[0] = pack_clear_rgba8(cl.color, bgra);
        } else {
            rtd.write_enable = false;
            rtd.block_fmt = desc::BlockFmt::kNoWrite;
        }
        uint32_t rtw[16]{};
        desc::pack_rtd(rtd, rtw);
        desc::write_words(fbd_p + fbd_off, rtw, 16u);
        fbd_off += 64u;
    }

    const uint32_t tile_w = (fb_w + 15u) / 16u;
    const uint32_t tile_h = (fb_h + 15u) / 16u;
    uint64_t words[16]{};
    CsWriter w{words, 16u, 0u, true};
    w.emit(cs::req_resource(false, true, false, false));
    w.emit(cs::set_sb_entry(0u, 1u));
    w.mov64(desc::sr::fragment::kFbdPtr, desc::pack_fbd_ptr(fbd_va, rt_count, has_zs));
    w.mov32(desc::sr::fragment::kBboxMin, 0u);
    w.mov32(desc::sr::fragment::kBboxMax, ((tile_h - 1u) << 16) | (tile_w - 1u));
    w.emit(cs::run_fragment(false, 0u));
    w.emit(cs::finish_fragment(false, 1u << 0, 0u, 0u, 1u));
    w.emit(cs::wait(0xFFu));

    if (!w.ok || !submit_cs(words, w.len)) return false;
    ++clears;
    return true;
}

// --- Compute Shader Dispatch (RUN_COMPUTE / RUN_COMPUTE_INDIRECT) ---

bool ValhallPipe::dispatch_supported(const gpu::pipe::State& st, const gpu::pipe::Dispatch& dp) {
    if (!ready_) return fail("not ready");
    if (!st.cs) return fail("no compute shader");
    const auto& cs_sh = *reinterpret_cast<const ValhallShader*>(st.cs);
    if (cs_sh.stage != gpu::shader::Stage::kCompute) return fail("shader not compute");
    if (dp.indirect.size == 0u) {
        if (!dp.groups[0] || !dp.groups[1] || !dp.groups[2]) return fail("zero dispatch groups");
        if (dp.groups[0] > gpu::pipe::kMaxGroups || dp.groups[1] > gpu::pipe::kMaxGroups ||
            dp.groups[2] > gpu::pipe::kMaxGroups)
            return fail("dispatch groups exceed limit");
    } else if (dp.indirect.size < 12u) {
        return fail("indirect dispatch buffer too small");
    }
    return true;
}

bool ValhallPipe::dispatch(gpu::pipe::State& st, const gpu::pipe::Dispatch& dp) {
    if (!dispatch_supported(st, dp)) return false;
    const auto& cs_sh = *reinterpret_cast<const ValhallShader*>(st.cs);

    uint64_t srt_va = 0, fau_va = 0, tsd_va = 0;
    uint32_t fau_words = 0;
    if (!build_stage_resources(st, gpu::pipe::kStageCs, cs_sh, srt_va, fau_va, fau_words, tsd_va)) return false;

    uint64_t words[32]{};
    CsWriter w{words, 32u, 0u, true};
    w.emit(cs::req_resource(true, false, false, false));
    w.emit(cs::set_sb_entry(0u, 1u));
    w.mov48(desc::sr::compute::kSrt0, srt_va);
    w.mov64(desc::sr::compute::kFau0, fau_va | (uint64_t(fau_words & 0xFFu) << 56));
    w.mov48(desc::sr::compute::kSpd0, cs_sh.spd_bo.va);
    w.mov48(desc::sr::compute::kTsd0, tsd_va);
    w.mov32(desc::sr::compute::kGlobalAttrOffset, 0u);
    w.mov32(desc::sr::compute::kWgSize,
            desc::pack_compute_wg_size(cs_sh.local_size[0], cs_sh.local_size[1], cs_sh.local_size[2]));
    w.mov32(desc::sr::compute::kJobOffsetX, 0u);
    w.mov32(desc::sr::compute::kJobOffsetY, 0u);
    w.mov32(desc::sr::compute::kJobOffsetZ, 0u);

    if (dp.indirect.size >= 12u) {
        w.mov48(80u, va_of(dp.indirect.vram));
        w.emit(cs::load_multiple(desc::sr::compute::kJobSizeX, 80u, 0x7u, 0));
        w.emit(cs::run_compute_indirect(1u, 0u, 0u, 0u, 0u));
    } else {
        w.mov32(desc::sr::compute::kJobSizeX, dp.groups[0]);
        w.mov32(desc::sr::compute::kJobSizeY, dp.groups[1]);
        w.mov32(desc::sr::compute::kJobSizeZ, dp.groups[2]);
        w.emit(cs::run_compute(1u, 0u, 0u, 0u, 0u, 0u));
    }
    w.emit(cs::wait(0xFFu));

    if (!w.ok || !submit_cs(words, w.len)) return false;
    ++dispatches;
    return true;
}

// --- FbDev Hook Attachment ---

void ValhallPipe::attach(FbDev& fb) {
    g_pipe = this;
    fb.hw_3d_accel = true;
    fb.hw_stencil = true;
    fb.hw_depth24 = true;
    fb.pipe_2d_pitch = 64u;
    fb.pipe_tex_linear = true;
    fb.sys_reach = kPipeSysReach;
    fb.sys_max_addr = 0;

    fb.pipe_write = [](FbDev*, uint64_t dst, const void* data, uint32_t bytes) -> bool {
        if (!g_pipe) return false;
        uint8_t* p = g_pipe->sys_cpu(dst, bytes);
        if (!p) return false;
        if (bytes) __builtin_memcpy(p, data, bytes);
        return true;
    };
    fb.pipe_copy = [](FbDev*, uint64_t dst, uint64_t src, uint64_t bytes) -> bool {
        if (!g_pipe) return false;
        uint8_t* to = g_pipe->sys_cpu(dst, bytes);
        uint8_t* from = g_pipe->sys_cpu(src, bytes);
        if (!to || !from) return false;
        if (bytes) __builtin_memmove(to, from, bytes);
        return true;
    };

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

} // namespace fb::valhall
