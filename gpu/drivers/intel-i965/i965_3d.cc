// Intel Gen4 / Gen4.5 / Gen5 (Ironlake) 3D Programmable Pipeline Implementation
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "i965_3d.h"

namespace fb::i965 {

namespace {

inline uint32_t f2u(float f) {
    uint32_t u = 0;
    __builtin_memcpy(&u, &f, 4);
    return u;
}

inline uint32_t align_up(uint32_t v, uint32_t a) {
    return (v + a - 1u) & ~(a - 1u);
}

inline uint32_t clamp_u32(uint32_t v, uint32_t lo, uint32_t hi) {
    return (v < lo) ? lo : (v > hi) ? hi : v;
}

inline uint32_t ksp(const I965Dev* d, uint32_t inst_off) {
    return i965_is_gen5(d->gen) ? inst_off : (d->inst_pool_gtt_off + inst_off);
}

inline uint32_t encode_s4_6(float v) {
    if (v < -16.0f) v = -16.0f;
    if (v > 15.984375f) v = 15.984375f;
    const int32_t fixed = static_cast<int32_t>(v * 64.0f);
    return static_cast<uint32_t>(fixed) & 0x7FFu;
}

inline uint32_t encode_u4_6(float v) {
    if (v < 0.0f) v = 0.0f;
    if (v > 13.0f) v = 13.0f;
    return static_cast<uint32_t>(v * 64.0f) & 0x3FFu;
}

inline uint32_t encode_u8_3(float v) {
    if (v < 0.125f) v = 0.125f;
    if (v > 255.875f) v = 255.875f;
    return static_cast<uint32_t>(v * 8.0f) & 0x7FFu;
}

inline uint32_t encode_u3_1(float v) {
    if (v < 0.5f) v = 0.5f;
    if (v > 7.5f) v = 7.5f;
    return static_cast<uint32_t>(v * 2.0f) & 0xFu;
}

inline uint32_t pack_unorm8(float v) {
    if (v <= 0.0f) return 0u;
    if (v >= 1.0f) return 255u;
    return static_cast<uint32_t>(v * 255.0f + 0.5f);
}

inline uint32_t pack_clear_color(abi::PipeFmt fmt, const float c[4]) {
    const uint32_t r = pack_unorm8(c[0]);
    const uint32_t g = pack_unorm8(c[1]);
    const uint32_t b = pack_unorm8(c[2]);
    const uint32_t a = pack_unorm8(c[3]);
    switch (fmt) {
    case abi::PipeFmt::kB8G8R8A8Unorm:
    case abi::PipeFmt::kB8G8R8A8Srgb:
        return (a << 24) | (r << 16) | (g << 8) | b;
    case abi::PipeFmt::kR8G8B8A8Unorm:
    case abi::PipeFmt::kR8G8B8A8Srgb:
        return (a << 24) | (b << 16) | (g << 8) | r;
    case abi::PipeFmt::kB5G6R5Unorm: {
        const uint32_t p = ((r >> 3) << 11) | ((g >> 2) << 5) | (b >> 3);
        return p | (p << 16);
    }
    default:
        return 0u;
    }
}

struct I965Shader {
    bool in_use = false;
    gpu::shader::Stage stage = gpu::shader::Stage::kVertex;
    CompiledVs vs;
    CompiledFs fs;
    uint32_t inst_off = 0u;
    uint32_t inst_bytes = 0u;
};

struct SfCacheEntry {
    bool valid = false;
    SfKey key{};
    CompiledSf sf;
    uint32_t inst_off = 0u;
};

struct ClipCacheEntry {
    bool valid = false;
    I965Gen gen = I965Gen::kGen4;
    uint32_t num_vue_slots = 0u;
    CompiledClip clip;
    uint32_t inst_off = 0u;
};

constexpr uint32_t kMaxShaders   = 64u;
constexpr uint32_t kMaxSfCache   = 16u;
constexpr uint32_t kMaxClipCache = 4u;

} // namespace

struct I965PipeState {
    I965Shader shaders[kMaxShaders]{};
    SfCacheEntry sf_cache[kMaxSfCache]{};
    ClipCacheEntry clip_cache[kMaxClipCache]{};
    uint32_t inst_cursor = 0u;
    uint32_t state_cursor = 0u;
    uint32_t draw_count = 0u;
    bool initialized = false;
};

namespace {

I965PipeState g_pipe3d{};

bool upload_kernel(I965Dev* d, I965PipeState* ps, const gpu::Vec<EuInst>& code, uint32_t* out_off) {
    if (code.empty() || d->inst_pool_va == 0) return false;
    const uint32_t bytes = static_cast<uint32_t>(code.size()) * sizeof(EuInst);
    const uint32_t aligned = align_up(bytes, 64u);
    if (ps->inst_cursor + aligned > kInstPoolBytes) {
        // Instruction pool full; wait idle and reclaim dynamic caches if needed.
        return false;
    }
    const uint32_t off = ps->inst_cursor;
    ps->inst_cursor += aligned;
    auto* dst = reinterpret_cast<volatile uint32_t*>(d->inst_pool_va + off);
    for (uint32_t i = 0; i < code.size(); ++i) {
        dst[i * 4u + 0u] = code[i].dw[0];
        dst[i * 4u + 1u] = code[i].dw[1];
        dst[i * 4u + 2u] = code[i].dw[2];
        dst[i * 4u + 3u] = code[i].dw[3];
    }
    asm volatile("" ::: "memory");
    *out_off = off;
    return true;
}

uint32_t* state_alloc(I965Dev* d, I965PipeState* ps, uint32_t dwords, uint32_t align_bytes, uint32_t* out_off) {
    const uint32_t bytes = dwords * 4u;
    uint32_t off = align_up(ps->state_cursor, align_bytes);
    if (off + bytes > kStatePoolBytes) {
        i965_wait_idle(&d->base);
        ps->state_cursor = 0u;
        off = 0u;
        if (bytes > kStatePoolBytes) return nullptr;
    }
    ps->state_cursor = off + bytes;
    *out_off = off;
    auto* ptr = reinterpret_cast<uint32_t*>(d->state_pool_va + off);
    for (uint32_t i = 0; i < dwords; ++i) ptr[i] = 0u;
    return ptr;
}

const SfCacheEntry* get_or_compile_sf(I965Dev* d, I965PipeState* ps, const SfKey& key) {
    for (uint32_t i = 0; i < kMaxSfCache; ++i) {
        if (!ps->sf_cache[i].valid) continue;
        const SfKey& k = ps->sf_cache[i].key;
        if (k.gen == key.gen && k.prim == key.prim && k.num_vue_slots == key.num_vue_slots &&
            k.front_ccw == key.front_ccw &&
            __builtin_memcmp(k.interp_modes, key.interp_modes, sizeof(k.interp_modes)) == 0) {
            return &ps->sf_cache[i];
        }
    }
    uint32_t slot = 0u;
    for (; slot < kMaxSfCache; ++slot) {
        if (!ps->sf_cache[slot].valid) break;
    }
    if (slot == kMaxSfCache) slot = 0u;
    CompiledSf sf;
    if (!compile_sf(key, sf)) return nullptr;
    uint32_t off = 0u;
    if (!upload_kernel(d, ps, sf.code, &off)) return nullptr;
    ps->sf_cache[slot].valid = true;
    ps->sf_cache[slot].key = key;
    ps->sf_cache[slot].sf = static_cast<CompiledSf&&>(sf);
    ps->sf_cache[slot].inst_off = off;
    return &ps->sf_cache[slot];
}

const ClipCacheEntry* get_or_compile_clip(I965Dev* d, I965PipeState* ps, uint32_t num_vue_slots) {
    for (uint32_t i = 0; i < kMaxClipCache; ++i) {
        if (ps->clip_cache[i].valid && ps->clip_cache[i].gen == d->gen &&
            ps->clip_cache[i].num_vue_slots == num_vue_slots) {
            return &ps->clip_cache[i];
        }
    }
    uint32_t slot = 0u;
    for (; slot < kMaxClipCache; ++slot) {
        if (!ps->clip_cache[slot].valid) break;
    }
    if (slot == kMaxClipCache) slot = 0u;
    CompiledClip cl;
    if (!compile_clip(d->gen, num_vue_slots, cl)) return nullptr;
    uint32_t off = 0u;
    if (!upload_kernel(d, ps, cl.code, &off)) return nullptr;
    ps->clip_cache[slot].valid = true;
    ps->clip_cache[slot].gen = d->gen;
    ps->clip_cache[slot].num_vue_slots = num_vue_slots;
    ps->clip_cache[slot].clip = static_cast<CompiledClip&&>(cl);
    ps->clip_cache[slot].inst_off = off;
    return &ps->clip_cache[slot];
}

bool fs_vue_matches_default(const CompiledFs& fs, const VueMap& vue) {
    if (vue.num_slots != 3u + fs.num_varyings) return false;
    for (uint32_t i = 0; i < fs.num_varyings; ++i) {
        if (vue.slots[3u + i].sem != fs.varyings[i].sem ||
            vue.slots[3u + i].index != fs.varyings[i].index) {
            return false;
        }
    }
    return true;
}

uint32_t surf_type_for_target(abi::PipeTexTarget t) {
    switch (t) {
    case abi::PipeTexTarget::k1D:  return kSurfType1D;
    case abi::PipeTexTarget::k2D:
    case abi::PipeTexTarget::kRect: return kSurfType2D;
    case abi::PipeTexTarget::k3D:  return kSurfType3D;
    case abi::PipeTexTarget::kCube: return kSurfTypeCube;
    default: return kSurfTypeNull;
    }
}

bool fill_rect_raw(I965Dev* d, uint32_t dst_off, uint32_t pitch_bytes, uint32_t bpp_bytes,
                   uint32_t x, uint32_t y, uint32_t w, uint32_t h, uint32_t pixel) {
    if (!d->ring_ready || w == 0u || h == 0u || pitch_bytes == 0u) return false;
    if (bpp_bytes != 2u && bpp_bytes != 4u) return false;
    if (dst_off >= d->base.vram_bytes) return false;
    if (!i965_ring_wait_space(d, 6u)) return false;

    const uint32_t hdr_flags = (bpp_bytes == 4u) ? (kBltWriteAlpha | kBltWriteRgb) : kBltWriteRgb;
    const uint32_t depth_bits = (bpp_bytes == 4u) ? kBltDepth32 : kBltDepth16;
    i965_ring_emit(d, kXyColorBlt | hdr_flags | 4u);
    i965_ring_emit(d, depth_bits | (0xF0u << 16) | (pitch_bytes & 0xFFFFu));
    i965_ring_emit(d, ((y & 0xFFFFu) << 16) | (x & 0xFFFFu));
    i965_ring_emit(d, (((y + h) & 0xFFFFu) << 16) | ((x + w) & 0xFFFFu));
    i965_ring_emit(d, dst_off);
    i965_ring_emit(d, pixel);
    i965_ring_commit(d);
    return true;
}

bool copy_rect_raw(I965Dev* d, uint32_t dst_off, uint32_t dst_pitch,
                   uint32_t src_off, uint32_t src_pitch, uint32_t bpp_bytes,
                   uint32_t dx, uint32_t dy, uint32_t sx, uint32_t sy, uint32_t w, uint32_t h) {
    if (!d->ring_ready || w == 0u || h == 0u || dst_pitch == 0u || src_pitch == 0u) return false;
    if (bpp_bytes != 2u && bpp_bytes != 4u) return false;
    if (dst_off >= d->base.vram_bytes || src_off >= d->base.vram_bytes) return false;
    if (!i965_ring_wait_space(d, 8u)) return false;

    const uint32_t hdr_flags = (bpp_bytes == 4u) ? (kBltWriteAlpha | kBltWriteRgb) : kBltWriteRgb;
    const uint32_t depth_bits = (bpp_bytes == 4u) ? kBltDepth32 : kBltDepth16;
    i965_ring_emit(d, kXySrcCopyBlt | hdr_flags | 6u);
    i965_ring_emit(d, depth_bits | (0xCCu << 16) | (dst_pitch & 0xFFFFu));
    i965_ring_emit(d, ((dy & 0xFFFFu) << 16) | (dx & 0xFFFFu));
    i965_ring_emit(d, (((dy + h) & 0xFFFFu) << 16) | ((dx + w) & 0xFFFFu));
    i965_ring_emit(d, dst_off);
    i965_ring_emit(d, ((sy & 0xFFFFu) << 16) | (sx & 0xFFFFu));
    i965_ring_emit(d, src_pitch & 0xFFFFu);
    i965_ring_emit(d, src_off);
    i965_ring_commit(d);
    return true;
}

} // namespace

// ============================================================================
// URB Partitioning (Gen4=256, Gen4.5=384, Gen5=1024 512-bit rows)
// ============================================================================

bool i965_calc_urb_layout(I965Gen gen, uint32_t vsize, uint32_t sfsize, uint32_t csize, I965UrbLayout& out) {
    out = I965UrbLayout{};
    out.total_rows = (gen == I965Gen::kGen5) ? 1024u : (gen == I965Gen::kGen45) ? 384u : 256u;
    out.vs_size = (vsize < 1u) ? 1u : vsize;
    out.sf_size = (sfsize < 1u) ? 1u : sfsize;
    out.cs_size = (csize < 1u) ? 1u : csize;

    // Preferred entry counts per generation (matching Mesa brw_urb.c limits).
    if (gen == I965Gen::kGen5) {
        out.vs_entries = 128u;
        out.gs_entries = 8u;
        out.clip_entries = 10u;
        out.sf_entries = 48u;
        out.cs_entries = 4u;
    } else if (gen == I965Gen::kGen45) {
        out.vs_entries = 64u;
        out.gs_entries = 8u;
        out.clip_entries = 10u;
        out.sf_entries = 16u;
        out.cs_entries = 4u;
    } else {
        out.vs_entries = 32u;
        out.gs_entries = 8u;
        out.clip_entries = 10u;
        out.sf_entries = 8u;
        out.cs_entries = 4u;
    }

    auto fits = [&]() {
        const uint32_t used = out.vs_entries * out.vs_size +
                              out.gs_entries * out.vs_size +
                              out.clip_entries * out.vs_size +
                              out.sf_entries * out.sf_size +
                              out.cs_entries * out.cs_size;
        return used <= out.total_rows;
    };

    if (!fits()) {
        out.vs_entries = 32u;
        out.sf_entries = 8u;
    }
    if (!fits()) {
        out.vs_entries = 16u;
        out.gs_entries = 4u;
        out.clip_entries = 5u;
        out.sf_entries = 4u;
        out.cs_entries = 2u;
    }
    if (!fits()) {
        out.sf_entries = 1u;
        out.cs_entries = 1u;
    }
    if (!fits()) return false;

    out.vs_fence   = out.vs_entries * out.vs_size;
    out.gs_fence   = out.vs_fence + out.gs_entries * out.vs_size;
    out.clip_fence = out.gs_fence + out.clip_entries * out.vs_size;
    out.sf_fence   = out.clip_fence + out.sf_entries * out.sf_size;
    out.cs_fence   = out.sf_fence + out.cs_entries * out.cs_size;
    return out.cs_fence <= out.total_rows;
}

// ============================================================================
// Hardware Format & Enum Translation
// ============================================================================

uint32_t i965_rt_format(abi::PipeFmt fmt) {
    switch (fmt) {
    case abi::PipeFmt::kB8G8R8A8Unorm:    return kFmtB8G8R8A8Unorm;
    case abi::PipeFmt::kB8G8R8A8Srgb:     return kFmtB8G8R8A8Srgb;
    case abi::PipeFmt::kR8G8B8A8Unorm:    return kFmtR8G8B8A8Unorm;
    case abi::PipeFmt::kR8G8B8A8Srgb:     return kFmtR8G8B8A8Srgb;
    case abi::PipeFmt::kB5G6R5Unorm:      return kFmtB5G6R5Unorm;
    case abi::PipeFmt::kB5G5R5A1Unorm:    return kFmtB5G5R5A1Unorm;
    case abi::PipeFmt::kB4G4R4A4Unorm:    return kFmtB4G4R4A4Unorm;
    case abi::PipeFmt::kR10G10B10A2Unorm: return kFmtR10G10B10A2Unorm;
    case abi::PipeFmt::kR8Unorm:          return kFmtR8Unorm;
    case abi::PipeFmt::kR8G8Unorm:        return kFmtR8G8Unorm;
    case abi::PipeFmt::kR16Float:         return kFmtR16F;
    case abi::PipeFmt::kR32Float:         return kFmtR32F;
    case abi::PipeFmt::kR16G16B16A16Float: return kFmtR16G16B16A16F;
    case abi::PipeFmt::kR32G32B32A32Float: return kFmtR32G32B32A32F;
    default: return kFmtInvalid;
    }
}

uint32_t i965_tex_format(abi::PipeFmt fmt) {
    const uint32_t rt = i965_rt_format(fmt);
    if (rt != kFmtInvalid) return rt;
    switch (fmt) {
    case abi::PipeFmt::kBc1Unorm: return kFmtBc1Unorm;
    case abi::PipeFmt::kBc2Unorm: return kFmtBc2Unorm;
    case abi::PipeFmt::kBc3Unorm: return kFmtBc3Unorm;
    case abi::PipeFmt::kR32G32Float: return kFmtR32G32F;
    case abi::PipeFmt::kR16G16Float: return kFmtR16G16F;
    default: return kFmtInvalid;
    }
}

uint32_t i965_vb_format(abi::PipeFmt fmt) {
    switch (fmt) {
    case abi::PipeFmt::kR32Float:           return kFmtR32F;
    case abi::PipeFmt::kR32G32Float:        return kFmtR32G32F;
    case abi::PipeFmt::kR32G32B32Float:     return kFmtR32G32B32F;
    case abi::PipeFmt::kR32G32B32A32Float:  return kFmtR32G32B32A32F;
    case abi::PipeFmt::kR16Float:           return kFmtR16F;
    case abi::PipeFmt::kR16G16Float:        return kFmtR16G16F;
    case abi::PipeFmt::kR16G16B16A16Float:  return kFmtR16G16B16A16F;
    case abi::PipeFmt::kB8G8R8A8Unorm:      return kFmtB8G8R8A8Unorm;
    case abi::PipeFmt::kR8G8B8A8Unorm:      return kFmtR8G8B8A8Unorm;
    case abi::PipeFmt::kR8G8B8A8Snorm:      return kFmtR8G8B8A8Snorm;
    case abi::PipeFmt::kR8G8B8A8Uint:       return kFmtR8G8B8A8Uint;
    case abi::PipeFmt::kR8G8B8A8Sint:       return kFmtR8G8B8A8Sint;
    case abi::PipeFmt::kR8G8B8A8Uscaled:    return kFmtR8G8B8A8Usc;
    case abi::PipeFmt::kR16G16Unorm:        return kFmtR16G16Unorm;
    case abi::PipeFmt::kR16G16B16A16Unorm:  return kFmtR16G16B16A16Unorm;
    case abi::PipeFmt::kR16G16Sscaled:      return kFmtR16G16Ssc;
    case abi::PipeFmt::kR16G16B16A16Sscaled: return kFmtR16G16B16A16Ssc;
    case abi::PipeFmt::kR32Uint:            return kFmtR32Uint;
    case abi::PipeFmt::kR32G32Uint:         return kFmtR32G32Uint;
    case abi::PipeFmt::kR32G32B32Uint:      return kFmtR32G32B32Uint;
    case abi::PipeFmt::kR32G32B32A32Uint:   return kFmtR32G32B32A32Uint;
    case abi::PipeFmt::kR32Sint:            return kFmtR32Sint;
    case abi::PipeFmt::kR32G32Sint:         return kFmtR32G32Sint;
    case abi::PipeFmt::kR32G32B32Sint:      return kFmtR32G32B32Sint;
    case abi::PipeFmt::kR32G32B32A32Sint:   return kFmtR32G32B32A32Sint;
    default: return kFmtInvalid;
    }
}

uint32_t i965_depth_format(abi::PipeFmt fmt) {
    switch (fmt) {
    case abi::PipeFmt::kZ16Unorm:      return kDepthFmtD16Unorm;
    case abi::PipeFmt::kZ24UnormS8Uint: return kDepthFmtD24S8;
    case abi::PipeFmt::kZ32Float:      return kDepthFmtD32Float;
    default: return kFmtInvalid;
    }
}

uint32_t i965_prim_topo(abi::PipePrim prim) {
    switch (prim) {
    case abi::PipePrim::kPoints:        return kPrimPointList;
    case abi::PipePrim::kLines:         return kPrimLineList;
    case abi::PipePrim::kLineStrip:     return kPrimLineStrip;
    case abi::PipePrim::kTriangles:     return kPrimTriList;
    case abi::PipePrim::kTriangleStrip: return kPrimTriStrip;
    case abi::PipePrim::kTriangleFan:   return kPrimTriFan;
    case abi::PipePrim::kQuads:         return kPrimQuadList;
    case abi::PipePrim::kQuadStrip:     return kPrimQuadStrip;
    case abi::PipePrim::kPolygon:       return kPrimPolygon;
    default: return 0u;
    }
}

uint32_t i965_compare_func(abi::PipeCompare c) {
    switch (c) {
    case abi::PipeCompare::kAlways:       return 0u;
    case abi::PipeCompare::kNever:        return 1u;
    case abi::PipeCompare::kLess:         return 2u;
    case abi::PipeCompare::kEqual:        return 3u;
    case abi::PipeCompare::kLessEqual:    return 4u;
    case abi::PipeCompare::kGreater:      return 5u;
    case abi::PipeCompare::kNotEqual:     return 6u;
    case abi::PipeCompare::kGreaterEqual: return 7u;
    default: return 0u;
    }
}

uint32_t i965_blend_factor(abi::PipeBlendFactor f) {
    switch (f) {
    case abi::PipeBlendFactor::kOne:                  return 1u;
    case abi::PipeBlendFactor::kSrcColor:             return 2u;
    case abi::PipeBlendFactor::kSrcAlpha:             return 3u;
    case abi::PipeBlendFactor::kDstAlpha:             return 4u;
    case abi::PipeBlendFactor::kDstColor:             return 5u;
    case abi::PipeBlendFactor::kSrcAlphaSaturate:     return 6u;
    case abi::PipeBlendFactor::kConstColor:           return 7u;
    case abi::PipeBlendFactor::kConstAlpha:           return 8u;
    case abi::PipeBlendFactor::kSrc1Color:            return 9u;
    case abi::PipeBlendFactor::kSrc1Alpha:            return 10u;
    case abi::PipeBlendFactor::kZero:                 return 17u;
    case abi::PipeBlendFactor::kOneMinusSrcColor:     return 18u;
    case abi::PipeBlendFactor::kOneMinusSrcAlpha:     return 19u;
    case abi::PipeBlendFactor::kOneMinusDstAlpha:     return 20u;
    case abi::PipeBlendFactor::kOneMinusDstColor:     return 21u;
    case abi::PipeBlendFactor::kOneMinusConstColor:   return 23u;
    case abi::PipeBlendFactor::kOneMinusConstAlpha:   return 24u;
    case abi::PipeBlendFactor::kOneMinusSrc1Color:    return 25u;
    case abi::PipeBlendFactor::kOneMinusSrc1Alpha:    return 26u;
    default: return 1u;
    }
}

uint32_t i965_blend_eq(abi::PipeBlendEq e) {
    switch (e) {
    case abi::PipeBlendEq::kAdd:             return 0u;
    case abi::PipeBlendEq::kSubtract:        return 1u;
    case abi::PipeBlendEq::kReverseSubtract: return 2u;
    case abi::PipeBlendEq::kMin:             return 3u;
    case abi::PipeBlendEq::kMax:             return 4u;
    default: return 0u;
    }
}

uint32_t i965_stencil_op(abi::PipeStencilOp op) {
    switch (op) {
    case abi::PipeStencilOp::kKeep:     return 0u;
    case abi::PipeStencilOp::kZero:     return 1u;
    case abi::PipeStencilOp::kReplace:  return 2u;
    case abi::PipeStencilOp::kIncrSat:  return 3u;
    case abi::PipeStencilOp::kDecrSat:  return 4u;
    case abi::PipeStencilOp::kIncrWrap: return 5u;
    case abi::PipeStencilOp::kDecrWrap: return 6u;
    case abi::PipeStencilOp::kInvert:   return 7u;
    default: return 0u;
    }
}

uint32_t i965_logic_op(abi::PipeLogicOp op) {
    switch (op) {
    case abi::PipeLogicOp::kClear:        return 0u;
    case abi::PipeLogicOp::kNor:          return 1u;
    case abi::PipeLogicOp::kAndInverted:  return 2u;
    case abi::PipeLogicOp::kCopyInverted: return 3u;
    case abi::PipeLogicOp::kAndReverse:   return 4u;
    case abi::PipeLogicOp::kInvert:       return 5u;
    case abi::PipeLogicOp::kXor:          return 6u;
    case abi::PipeLogicOp::kNand:         return 7u;
    case abi::PipeLogicOp::kAnd:          return 8u;
    case abi::PipeLogicOp::kEquiv:        return 9u;
    case abi::PipeLogicOp::kNoop:         return 10u;
    case abi::PipeLogicOp::kOrInverted:   return 11u;
    case abi::PipeLogicOp::kCopy:         return 12u;
    case abi::PipeLogicOp::kOrReverse:    return 13u;
    case abi::PipeLogicOp::kOr:           return 14u;
    case abi::PipeLogicOp::kSet:          return 15u;
    default: return 12u;
    }
}

uint32_t i965_wrap_mode(abi::PipeWrap w) {
    switch (w) {
    case abi::PipeWrap::kRepeat:            return 0u;
    case abi::PipeWrap::kMirroredRepeat:    return 1u;
    case abi::PipeWrap::kClampToEdge:       return 2u;
    case abi::PipeWrap::kClampToBorder:     return 4u;
    case abi::PipeWrap::kMirrorClampToEdge: return 5u;
    case abi::PipeWrap::kClamp:             return 2u;
    default: return 0u;
    }
}

// ============================================================================
// Pipe Hooks: Caps, Shaders, Draw Support, Draw Submission, Clear/Blit/Write/Copy
// ============================================================================

void i965_pipe_caps(FbDev* self, abi::PipeCaps& caps) {
    auto* d = reinterpret_cast<I965Dev*>(self);
    caps.hw_level = static_cast<uint32_t>(abi::PipeLevel::kSm3);
    caps.features = abi::kPipeFeatHw |
                    abi::kPipeFeatVertexHw |
                    abi::kPipeFeatFallback |
                    abi::kPipeFeatFlowControl |
                    abi::kPipeFeatInteger |
                    abi::kPipeFeatNpot |
                    abi::kPipeFeatTex3d |
                    abi::kPipeFeatTexCube |
                    abi::kPipeFeatTexFloat |
                    abi::kPipeFeatRtFloat |
                    abi::kPipeFeatTexCompressed |
                    abi::kPipeFeatDepthClamp |
                    abi::kPipeFeatShadow |
                    abi::kPipeFeatDepthFloat |
                    abi::kPipeFeatSrgb;
    if (d->gen >= I965Gen::kGen5) {
        caps.features |= abi::kPipeFeatInstancing;
    }
    caps.max_tex_size    = 8192u;
    caps.max_tex3d_size  = 2048u;
    caps.max_cube_size   = 8192u;
    caps.max_layers      = 1u;
    caps.max_fs_units    = 16u;
    caps.max_vs_units    = 0u;
    caps.max_targets     = 4u;
    caps.max_attribs     = kMaxVsInputs;
    caps.max_varyings    = kMaxFsVaryings;
    caps.max_cbuf_vec4s  = kMaxCurbeVec4s;
    caps.max_vs_insts    = 2048u;
    caps.max_fs_insts    = 2048u;
    caps.max_temps       = 32u;
    caps.max_point_size  = f2u(255.0f);
    caps.max_line_width  = f2u(7.5f);
    caps.max_aniso       = 16u;
    caps.sample_counts   = 1u;
}

gpu::pipe::Shader* i965_shader_create(FbDev* self, const gpu::shader::Module& ir) {
    auto* d = reinterpret_cast<I965Dev*>(self);
    I965PipeState* ps = d->pipe3d;
    if (!ps || !d->ring_ready) {
        pipe_decline(*self, "i965: 3D ring not ready");
        return nullptr;
    }

    uint32_t slot = kMaxShaders;
    for (uint32_t i = 0; i < kMaxShaders; ++i) {
        if (!ps->shaders[i].in_use) {
            slot = i;
            break;
        }
    }
    if (slot == kMaxShaders) {
        pipe_decline(*self, "i965: shader pool exhausted");
        return nullptr;
    }

    I965Shader& sh = ps->shaders[slot];
    sh = I965Shader{};
    sh.stage = ir.stage;
    const char* err = nullptr;

    if (ir.stage == gpu::shader::Stage::kVertex) {
        if (!compile_vs(d->gen, ir, sh.vs, &err)) {
            pipe_decline(*self, err ? err : "i965: VS compile failed");
            return nullptr;
        }
        if (!upload_kernel(d, ps, sh.vs.code, &sh.inst_off)) {
            pipe_decline(*self, "i965: inst pool full");
            return nullptr;
        }
        sh.inst_bytes = static_cast<uint32_t>(sh.vs.code.size()) * sizeof(EuInst);
    } else if (ir.stage == gpu::shader::Stage::kFragment) {
        if (!compile_fs(d->gen, ir, nullptr, sh.fs, &err)) {
            pipe_decline(*self, err ? err : "i965: FS compile failed");
            return nullptr;
        }
        if (!upload_kernel(d, ps, sh.fs.code, &sh.inst_off)) {
            pipe_decline(*self, "i965: inst pool full");
            return nullptr;
        }
        sh.inst_bytes = static_cast<uint32_t>(sh.fs.code.size()) * sizeof(EuInst);
    } else {
        pipe_decline(*self, "i965: unsupported shader stage");
        return nullptr;
    }

    sh.in_use = true;
    return reinterpret_cast<gpu::pipe::Shader*>(&sh);
}

void i965_shader_destroy(FbDev* self, gpu::pipe::Shader* sh_ptr) {
    auto* d = reinterpret_cast<I965Dev*>(self);
    if (!d->pipe3d || !sh_ptr) return;
    auto* sh = reinterpret_cast<I965Shader*>(sh_ptr);
    sh->vs = CompiledVs{};
    sh->fs = CompiledFs{};
    sh->in_use = false;
}

bool i965_draw_supported(FbDev* self, const gpu::pipe::State& st, const gpu::pipe::Draw& draw) {
    auto* d = reinterpret_cast<I965Dev*>(self);
    if (!d->ring_ready || !d->pipe3d) return pipe_decline(*self, "i965: 3D unavailable");
    if (!st.vs || !st.fs) return pipe_decline(*self, "i965: missing VS or FS");
    if (st.gs || st.tcs || st.tes) return pipe_decline(*self, "i965: GS/tess unsupported");
    if (st.so.nbuf != 0u || st.edge.on) return pipe_decline(*self, "i965: SO/edge flags unsupported");
    if (gpu::pipe::target_samples(st) > 1u) return pipe_decline(*self, "i965: MSAA unsupported");
    if (st.views > 1u || st.rs.clip_mask != 0u) return pipe_decline(*self, "i965: multi-viewport/user-clip unsupported");
    if (st.ds.bounds) return pipe_decline(*self, "i965: depth bounds unsupported");
    if (st.rs.poly_front != abi::PipePolyMode::kFill || st.rs.poly_back != abi::PipePolyMode::kFill)
        return pipe_decline(*self, "i965: non-fill poly mode unsupported");
    if (st.rs.flags & (abi::kPipeRsPolyStipple | abi::kPipeRsLineStipple | abi::kPipeRsTwoSide | abi::kPipeRsDiscard))
        return pipe_decline(*self, "i965: unsupported raster flag", st.rs.flags);
    if (draw.instances > 1u && d->gen < I965Gen::kGen5)
        return pipe_decline(*self, "i965: instancing requires Gen5");
    if (i965_prim_topo(draw.prim) == 0u)
        return pipe_decline(*self, "i965: unsupported primitive", pipe_ev(draw.prim));
    if (st.ncolor > 4u) return pipe_decline(*self, "i965: too many color targets", st.ncolor);
    if (st.nattrib > kMaxVsInputs) return pipe_decline(*self, "i965: too many vertex attribs", st.nattrib);

    for (uint32_t i = 0; i < st.ncolor; ++i) {
        if (!st.color[i].valid()) continue;
        if (i965_rt_format(st.color[i].fmt) == kFmtInvalid)
            return pipe_decline(*self, "i965: unsupported RT format", pipe_ev(st.color[i].fmt));
        if (st.color[i].mem.vram + st.color[i].mem.size > d->base.vram_bytes)
            return pipe_decline(*self, "i965: RT outside VRAM");
        if (st.blend[i].dual_source())
            return pipe_decline(*self, "i965: dual-source blend unsupported");
        if (i > 0u && st.blend[i].enable != st.blend[0].enable)
            return pipe_decline(*self, "i965: independent blend unsupported");
    }
    if (st.zs.valid()) {
        if (i965_depth_format(st.zs.fmt) == kFmtInvalid)
            return pipe_decline(*self, "i965: unsupported depth format", pipe_ev(st.zs.fmt));
        if (st.zs.mem.vram + st.zs.mem.size > d->base.vram_bytes)
            return pipe_decline(*self, "i965: depth outside VRAM");
    }
    for (uint32_t i = 0; i < st.nattrib; ++i) {
        if (i965_vb_format(st.attrib[i].fmt) == kFmtInvalid)
            return pipe_decline(*self, "i965: unsupported VB format", pipe_ev(st.attrib[i].fmt));
        const uint8_t slot = st.attrib[i].slot;
        if (slot >= gpu::pipe::kMaxVertexBuffers || st.vb[slot].mem.size == 0u)
            return pipe_decline(*self, "i965: invalid VB slot", slot);
        if (st.vb[slot].mem.vram + st.vb[slot].mem.size > d->base.vram_bytes)
            return pipe_decline(*self, "i965: VB outside VRAM");
    }
    if (draw.indexed) {
        if (st.ib.index_bytes != 1u && st.ib.index_bytes != 2u && st.ib.index_bytes != 4u)
            return pipe_decline(*self, "i965: invalid index width", st.ib.index_bytes);
        if (st.ib.mem.vram + st.ib.mem.size > d->base.vram_bytes)
            return pipe_decline(*self, "i965: IB outside VRAM");
    }

    auto* fs_sh = reinterpret_cast<const I965Shader*>(st.fs);
    for (uint32_t u = 0; u < 16u; ++u) {
        if ((fs_sh->fs.sampler_mask & (1u << u)) == 0u) continue;
        const gpu::pipe::TexBinding& tb = st.tex[gpu::pipe::kStageFs][u];
        if (!tb.bound()) continue;
        if (i965_tex_format(tb.tex.fmt) == kFmtInvalid)
            return pipe_decline(*self, "i965: unsupported tex format", pipe_ev(tb.tex.fmt));
        if (surf_type_for_target(tb.tex.target) == kSurfTypeNull)
            return pipe_decline(*self, "i965: unsupported tex target", pipe_ev(tb.tex.target));
        if (tb.tex.mem.vram + tb.tex.mem.size > d->base.vram_bytes)
            return pipe_decline(*self, "i965: tex outside VRAM");
    }
    return true;
}

bool i965_draw(FbDev* self, gpu::pipe::State& st, const gpu::pipe::Draw& draw) {
    auto* d = reinterpret_cast<I965Dev*>(self);
    I965PipeState* ps = d->pipe3d;
    if (!draw.supported && !i965_draw_supported(self, st, draw)) return false;
    if (draw.count == 0u || draw.instances == 0u) return true;

    auto* vs_sh = reinterpret_cast<I965Shader*>(st.vs);
    auto* fs_sh = reinterpret_cast<I965Shader*>(st.fs);

    // If FS varying order differs from VS VUE, recompile FS matched against VS VUE.
    const CompiledFs* active_fs = &fs_sh->fs;
    uint32_t fs_inst_off = fs_sh->inst_off;
    CompiledFs rematched_fs;
    if (st.fs_ir != nullptr && !fs_vue_matches_default(fs_sh->fs, vs_sh->vs.vue)) {
        const char* err = nullptr;
        if (!compile_fs(d->gen, *st.fs_ir, &vs_sh->vs.vue, rematched_fs, &err)) return false;
        if (!upload_kernel(d, ps, rematched_fs.code, &fs_inst_off)) return false;
        active_fs = &rematched_fs;
    }

    // Build SF key matching VS VUE + FS interpolation modes + primitive kind.
    SfKey sf_key{};
    sf_key.gen = d->gen;
    sf_key.num_vue_slots = vs_sh->vs.vue.num_slots;
    sf_key.front_ccw = (st.rs.flags & abi::kPipeRsFrontCcw) != 0u;
    if (draw.prim == abi::PipePrim::kPoints) sf_key.prim = SfPrimKind::kPoint;
    else if (draw.prim == abi::PipePrim::kLines || draw.prim == abi::PipePrim::kLineStrip) sf_key.prim = SfPrimKind::kLine;
    else sf_key.prim = SfPrimKind::kTri;

    for (uint32_t s = 0; s < sf_key.num_vue_slots; ++s) {
        sf_key.interp_modes[s] = static_cast<uint8_t>(vs_sh->vs.vue.slots[s].interp);
        if (s >= 3u) {
            for (uint32_t fi = 0; fi < active_fs->num_varyings; ++fi) {
                if (active_fs->varyings[fi].sem == vs_sh->vs.vue.slots[s].sem &&
                    active_fs->varyings[fi].index == vs_sh->vs.vue.slots[s].index) {
                    sf_key.interp_modes[s] = static_cast<uint8_t>(active_fs->varyings[fi].interp);
                    break;
                }
            }
        }
    }

    const SfCacheEntry* sf_ent = get_or_compile_sf(d, ps, sf_key);
    const ClipCacheEntry* clip_ent = get_or_compile_clip(d, ps, vs_sh->vs.vue.num_slots);
    if (!sf_ent || !clip_ent) return false;

    // Determine render target dimensions for drawing rectangle & viewport.
    uint32_t rt_w = d->base.width ? d->base.width : 1u;
    uint32_t rt_h = d->base.height ? d->base.height : 1u;
    for (uint32_t i = 0; i < st.ncolor; ++i) {
        if (st.color[i].valid()) {
            rt_w = st.color[i].width;
            rt_h = st.color[i].height;
            break;
        }
    }
    if (st.ncolor == 0u && st.zs.valid()) {
        rt_w = st.zs.width;
        rt_h = st.zs.height;
    }

    // 1. Upload RENDER_SURFACE_STATE entries (BTI 0..7 = RTs, BTI 8..23 = FS textures) & BINDING_TABLE.
    uint32_t bti_offsets[24]{};
    const uint32_t n_rts = (st.ncolor > 0u) ? st.ncolor : 1u;
    for (uint32_t i = 0; i < n_rts; ++i) {
        uint32_t surf_off = 0u;
        uint32_t* ss = state_alloc(d, ps, 8u, 32u, &surf_off); // 5-6 dwords padded to 32B
        if (!ss) return false;
        if (i < st.ncolor && st.color[i].valid()) {
            const gpu::pipe::Surface& rt = st.color[i];
            const uint32_t hw_fmt = i965_rt_format(rt.fmt);
            const uint8_t cmask = st.blend[i].color_mask;
            uint32_t wr_dis = 0u;
            if ((cmask & 1u) == 0u) wr_dis |= 4u; // Red
            if ((cmask & 2u) == 0u) wr_dis |= 2u; // Green
            if ((cmask & 4u) == 0u) wr_dis |= 1u; // Blue
            if ((cmask & 8u) == 0u) wr_dis |= 8u; // Alpha
            ss[0] = (kSurfType2D << 29) |
                    (hw_fmt << 18) |
                    (wr_dis << 14) |
                    ((st.blend[i].enable ? 1u : 0u) << 13) |
                    (1u << 8); // Render Cache Read-Write
            ss[1] = static_cast<uint32_t>(rt.mem.vram);
            ss[2] = (((rt.height - 1u) & 0x1FFFu) << 19) | (((rt.width - 1u) & 0x1FFFu) << 6);
            ss[3] = (((rt.pitch - 1u) & 0x1FFFFu) << 3);
            ss[4] = 0u;
            ss[5] = 0u;
        } else {
            ss[0] = (kSurfTypeNull << 29) | (kFmtB8G8R8A8Unorm << 18);
        }
        bti_offsets[i] = surf_off;
    }

    uint32_t max_tex_unit = 0u;
    bool has_textures = false;
    for (uint32_t u = 0; u < 16u; ++u) {
        if ((active_fs->sampler_mask & (1u << u)) == 0u) continue;
        has_textures = true;
        max_tex_unit = u + 1u;
        uint32_t surf_off = 0u;
        uint32_t* ss = state_alloc(d, ps, 8u, 32u, &surf_off);
        if (!ss) return false;
        const gpu::pipe::TexBinding& tb = st.tex[gpu::pipe::kStageFs][u];
        if (tb.bound()) {
            const gpu::pipe::Texture& tx = tb.tex;
            const uint32_t hw_fmt = i965_tex_format(tx.fmt);
            const uint32_t stype = surf_type_for_target(tx.target);
            const uint32_t pitch = gpu::pipe::linear_pitch(tx, 0u);
            const uint32_t cube_faces = (stype == kSurfTypeCube) ? 0x3Fu : 0u;
            const uint32_t mips = (tx.levels > 0u) ? (tx.levels - 1u) : 0u;
            ss[0] = (stype << 29) | (hw_fmt << 18) | cube_faces;
            ss[1] = static_cast<uint32_t>(tx.mem.vram);
            ss[2] = (((tx.height - 1u) & 0x1FFFu) << 19) | (((tx.width - 1u) & 0x1FFFu) << 6) | ((mips & 0xFu) << 2);
            ss[3] = (((tx.depth - 1u) & 0x7FFu) << 21) | (((pitch > 0u ? pitch - 1u : 0u) & 0x1FFFFu) << 3);
            ss[4] = ((tx.base_level & 0xFu) << 28);
            ss[5] = 0u;
        } else {
            ss[0] = (kSurfTypeNull << 29) | (kFmtB8G8R8A8Unorm << 18);
        }
        bti_offsets[8u + u] = surf_off;
    }

    const uint32_t bti_count = has_textures ? (8u + max_tex_unit) : n_rts;
    uint32_t bt_off = 0u;
    uint32_t* bt = state_alloc(d, ps, align_up(bti_count, 8u), 32u, &bt_off);
    if (!bt) return false;
    for (uint32_t i = 0; i < bti_count; ++i) bt[i] = bti_offsets[i];

    // 2. Upload SAMPLER_STATE + SAMPLER_BORDER_COLOR_STATE if FS uses samplers.
    uint32_t sampler_table_gtt = 0u;
    uint32_t sampler_count_field = 0u;
    if (has_textures) {
        uint32_t border_gtt[16]{};
        for (uint32_t u = 0; u < max_tex_unit; ++u) {
            uint32_t bc_off = 0u;
            uint32_t* bc = state_alloc(d, ps, 12u, 32u, &bc_off);
            if (!bc) return false;
            const gpu::pipe::Sampler& sm = st.tex[gpu::pipe::kStageFs][u].samp;
            bc[0] = f2u(sm.border[0]);
            bc[1] = f2u(sm.border[1]);
            bc[2] = f2u(sm.border[2]);
            bc[3] = f2u(sm.border[3]);
            border_gtt[u] = d->state_pool_gtt_off + bc_off;
        }
        uint32_t sm_off = 0u;
        uint32_t* sm_arr = state_alloc(d, ps, max_tex_unit * 4u, 32u, &sm_off);
        if (!sm_arr) return false;
        for (uint32_t u = 0; u < max_tex_unit; ++u) {
            const gpu::pipe::Sampler& sm = st.tex[gpu::pipe::kStageFs][u].samp;
            const uint32_t min_f = (sm.min == abi::PipeFilter::kLinear) ? 1u : 0u;
            const uint32_t mag_f = (sm.mag == abi::PipeFilter::kLinear) ? 1u : 0u;
            const uint32_t mip_f = (sm.mip == abi::PipeMipFilter::kLinear) ? 3u :
                                   (sm.mip == abi::PipeMipFilter::kNearest) ? 1u : 0u;
            const uint32_t sh_fn = (sm.compare != abi::kPipeNone)
                                       ? i965_compare_func(static_cast<abi::PipeCompare>(sm.compare))
                                       : 0u;
            uint32_t* s = &sm_arr[u * 4u];
            s[0] = (1u << 28) | // LOD PreClamp Enable
                   (mip_f << 20) | (mag_f << 17) | (min_f << 14) |
                   (encode_s4_6(sm.lod_bias) << 3) | (sh_fn & 0x7u);
            s[1] = (encode_u4_6(sm.min_lod) << 22) |
                   (encode_u4_6(sm.max_lod) << 12) |
                   (i965_wrap_mode(sm.wrap[0]) << 6) |
                   (i965_wrap_mode(sm.wrap[1]) << 3) |
                   (i965_wrap_mode(sm.wrap[2]) << 0);
            s[2] = border_gtt[u];
            const uint32_t aniso = (sm.max_aniso >= 16u) ? 7u : (sm.max_aniso >= 8u) ? 3u :
                                   (sm.max_aniso >= 4u) ? 1u : 0u;
            s[3] = (aniso << 19) | (0x3Fu << 13); // U/V/R min/mag rounding enable
        }
        sampler_table_gtt = d->state_pool_gtt_off + sm_off;
        sampler_count_field = clamp_u32((max_tex_unit + 3u) / 4u, 1u, 4u);
    }

    // 3. Upload CURBE constants (VS constants first, then FS constants; each in 512-bit = 64B rows).
    const uint32_t vs_curbe_rows = vs_sh->vs.curbe_grfs / 2u; // 2 GRFs = 1 64B CURBE row
    const uint32_t fs_curbe_rows = active_fs->curbe_grfs / 2u;
    const uint32_t total_curbe_rows = vs_curbe_rows + fs_curbe_rows;
    uint32_t curbe_gtt = 0u;
    if (total_curbe_rows > 0u) {
        uint32_t cb_off = 0u;
        uint32_t* cb_dst = state_alloc(d, ps, total_curbe_rows * 16u, 64u, &cb_off);
        if (!cb_dst) return false;
        auto copy_cbuf = [&](const gpu::pipe::CBuf& src, uint32_t* dst_words, uint32_t max_vec4s) {
            if (max_vec4s == 0u || src.bytes == 0u) return;
            const uint32_t max_bytes = max_vec4s * 16u;
            const uint32_t nbytes = (src.bytes < max_bytes) ? src.bytes : max_bytes;
            const uint8_t* src_ptr = src.cpu;
            if (!src_ptr && src.mem.size >= nbytes && src.mem.vram + nbytes <= d->base.vram_bytes) {
                src_ptr = reinterpret_cast<const uint8_t*>(reinterpret_cast<uintptr_t>(d->base.pixels) + src.mem.vram);
            }
            if (src_ptr) __builtin_memcpy(dst_words, src_ptr, nbytes);
        };
        if (vs_curbe_rows > 0u) copy_cbuf(st.cb[0][0], cb_dst, vs_sh->vs.curbe_vec4s);
        if (fs_curbe_rows > 0u) copy_cbuf(st.cb[1][0], cb_dst + vs_curbe_rows * 16u, active_fs->curbe_vec4s);
        curbe_gtt = d->state_pool_gtt_off + cb_off;
    }

    // 4. Upload SF_VIEWPORT (8 dwords), CLIP_VIEWPORT (4 dwords), CC_VIEWPORT (2 dwords).
    const bool half_z = (st.rs.flags & abi::kPipeRsClipHalfZ) != 0u;
    uint32_t sf_vp_off = 0u, clip_vp_off = 0u, cc_vp_off = 0u;
    uint32_t* sf_vp   = state_alloc(d, ps, 8u, 32u, &sf_vp_off);
    uint32_t* clip_vp = state_alloc(d, ps, 4u, 32u, &clip_vp_off);
    uint32_t* cc_vp   = state_alloc(d, ps, 2u, 32u, &cc_vp_off);
    if (!sf_vp || !clip_vp || !cc_vp) return false;

    const gpu::pipe::Viewport& vp = st.vp;
    sf_vp[0] = f2u(vp.w * 0.5f);
    sf_vp[1] = f2u(vp.h * 0.5f);
    sf_vp[2] = f2u(half_z ? (vp.zfar - vp.znear) : (vp.zfar - vp.znear) * 0.5f);
    sf_vp[3] = f2u(vp.x + vp.w * 0.5f);
    sf_vp[4] = f2u(vp.y + vp.h * 0.5f);
    sf_vp[5] = f2u(half_z ? vp.znear : (vp.zfar + vp.znear) * 0.5f);
    if (st.scissor_en && st.scissor.w > 0u && st.scissor.h > 0u) {
        const uint32_t sx0 = st.scissor.x;
        const uint32_t sy0 = st.scissor.y;
        const uint32_t sx1 = st.scissor.x + st.scissor.w - 1u;
        const uint32_t sy1 = st.scissor.y + st.scissor.h - 1u;
        sf_vp[6] = ((sy0 & 0xFFFFu) << 16) | (sx0 & 0xFFFFu);
        sf_vp[7] = ((sy1 & 0xFFFFu) << 16) | (sx1 & 0xFFFFu);
    } else {
        sf_vp[6] = 0u;
        sf_vp[7] = (((rt_h - 1u) & 0xFFFFu) << 16) | ((rt_w - 1u) & 0xFFFFu);
    }

    clip_vp[0] = f2u(-1.0f);
    clip_vp[1] = f2u(1.0f);
    clip_vp[2] = f2u(-1.0f);
    clip_vp[3] = f2u(1.0f);

    const float zmin = (vp.znear < vp.zfar) ? vp.znear : vp.zfar;
    const float zmax = (vp.znear < vp.zfar) ? vp.zfar : vp.znear;
    cc_vp[0] = f2u(zmin);
    cc_vp[1] = f2u(zmax);

    // 5. Calculate URB layout across VS / GS / CLIP / SF / CS.
    I965UrbLayout urb{};
    if (!i965_calc_urb_layout(d->gen, vs_sh->vs.urb_entry_rows, sf_ent->sf.urb_entry_rows,
                              total_curbe_rows > 0u ? total_curbe_rows : 1u, urb)) {
        return false;
    }

    // 6. Upload VS_STATE, CLIP_STATE, SF_STATE, WM_STATE, COLOR_CALC_STATE.
    uint32_t vs_st_off = 0u, clip_st_off = 0u, sf_st_off = 0u, wm_st_off = 0u, cc_st_off = 0u;
    const uint32_t wm_dwords = i965_is_gen5(d->gen) ? 11u : 8u;
    uint32_t* vs_st   = state_alloc(d, ps, 8u, 32u, &vs_st_off);
    uint32_t* clip_st = state_alloc(d, ps, 12u, 32u, &clip_st_off);
    uint32_t* sf_st   = state_alloc(d, ps, 8u, 32u, &sf_st_off);
    uint32_t* wm_st   = state_alloc(d, ps, align_up(wm_dwords, 8u), 32u, &wm_st_off);
    uint32_t* cc_st   = state_alloc(d, ps, 8u, 32u, &cc_st_off);
    if (!vs_st || !clip_st || !sf_st || !wm_st || !cc_st) return false;

    // VS_STATE (7 dwords)
    const uint32_t vs_grf_blocks = (vs_sh->vs.total_grf / 16u) - 1u;
    const uint32_t max_vs_threads = (d->gen == I965Gen::kGen5) ? 72u : (d->gen == I965Gen::kGen45) ? 32u : 16u;
    const uint32_t vs_threads = clamp_u32(urb.vs_entries / 2u, 1u, max_vs_threads) - 1u;
    const uint32_t vs_in_len = (vs_sh->vs.num_inputs > 0u) ? ((vs_sh->vs.num_inputs + 1u) / 2u) : 1u;
    vs_st[0] = (ksp(d, vs_sh->inst_off) & ~0x3Fu) | ((vs_grf_blocks & 0x7u) << 1);
    vs_st[1] = 0u; // IEEE-754 float mode, normal priority
    vs_st[2] = 0u; // No scratch
    vs_st[3] = ((vs_sh->vs.curbe_grfs & 0x3Fu) << 25) |
               (0u << 18) | // Constant URB Entry Read Offset = 0
               ((vs_in_len & 0x3Fu) << 11) |
               (0u << 4) |  // Vertex URB Entry Read Offset = 0
               (1u << 0);   // Dispatch GRF Start Register = 1
    vs_st[4] = ((vs_threads & 0x3Fu) << 25) |
               (((urb.vs_size - 1u) & 0x1Fu) << 19) |
               ((urb.vs_entries & 0xFFu) << 11);
    vs_st[5] = 0u;
    vs_st[6] = 1u; // VS Enable = 1

    // CLIP_STATE (11 dwords)
    const uint32_t clip_grf_blocks = (clip_ent->clip.total_grf / 16u) - 1u;
    const uint32_t clip_threads = (urb.clip_entries >= 10u) ? 1u : 0u; // 2 threads or 1 thread (minus 1)
    clip_st[0] = (ksp(d, clip_ent->inst_off) & ~0x3Fu) | ((clip_grf_blocks & 0x7u) << 1);
    clip_st[1] = (1u << 31); // Single Program Flow = 1
    clip_st[2] = 0u;
    clip_st[3] = ((clip_ent->clip.urb_read_len & 0x3Fu) << 11) | (1u << 0);
    clip_st[4] = ((clip_threads & 0x3Fu) << 25) |
                 (((urb.vs_size - 1u) & 0x1Fu) << 19) |
                 ((urb.clip_entries & 0xFFu) << 11);
    const bool z_clip = (st.rs.flags & abi::kPipeRsDepthClamp) == 0u;
    clip_st[5] = ((half_z ? 1u : 0u) << 30) | // API Mode: 0=OGL [-w,w], 1=D3D [0,w]
                 (0u << 29) |                 // Vertex Position Space: 0=NDCSPACE
                 (1u << 28) |                 // Viewport XY ClipTest Enable
                 ((z_clip ? 1u : 0u) << 27) | // Viewport Z ClipTest Enable
                 (1u << 26) |                 // Guardband ClipTest Enable
                 ((i965_is_gen5(d->gen) ? 1u : 0u) << 25) | // Negative W ClipTest (Gen5)
                 (0u << 13);                  // Clip Mode = NORMAL (0)
    clip_st[6] = d->state_pool_gtt_off + clip_vp_off;
    clip_st[7] = f2u(vp.x);
    clip_st[8] = f2u(vp.x + vp.w);
    clip_st[9] = f2u(vp.y);
    clip_st[10] = f2u(vp.y + vp.h);

    // SF_STATE (8 dwords)
    const uint32_t sf_grf_blocks = (sf_ent->sf.total_grf / 16u) - 1u;
    const uint32_t sf_max_threads = clamp_u32(urb.sf_entries, 1u, i965_is_gen5(d->gen) ? 48u : 24u) - 1u;
    uint32_t cull_hw = 1u; // CULLMODE_NONE
    if (st.rs.cull == abi::PipeCull::kFront) cull_hw = 2u;
    else if (st.rs.cull == abi::PipeCull::kBack) cull_hw = 3u;
    else if (st.rs.cull == abi::PipeCull::kFrontAndBack) cull_hw = 0u;
    const uint32_t prov_vtx = (st.rs.flags & abi::kPipeRsFlatFirst) ? 0u : 2u;
    const uint32_t line_prov = (st.rs.flags & abi::kPipeRsFlatFirst) ? 0u : 1u;

    sf_st[0] = (ksp(d, sf_ent->inst_off) & ~0x3Fu) | ((sf_grf_blocks & 0x7u) << 1);
    sf_st[1] = 0u;
    sf_st[2] = 0u;
    sf_st[3] = ((sf_ent->sf.urb_read_len & 0x3Fu) << 11) |
               ((sf_ent->sf.urb_read_offset & 0x3Fu) << 4) |
               (3u << 0); // Dispatch GRF Start Register = 3
    sf_st[4] = ((sf_max_threads & 0x3Fu) << 25) |
               (((urb.sf_size - 1u) & 0x1Fu) << 19) |
               ((urb.sf_entries & 0xFFu) << 11);
    sf_st[5] = ((d->state_pool_gtt_off + sf_vp_off) & ~0x1Fu) |
               (1u << 1) | // Viewport Transform Enable
               ((sf_key.front_ccw ? 1u : 0u) << 0);
    sf_st[6] = (cull_hw << 29) |
               (encode_u3_1(st.rs.line_width) << 24) |
               (1u << 20) | // Point Rasterization Rule: UPPER_RIGHT
               ((st.scissor_en ? 1u : 0u) << 17) |
               (8u << 13) | // Destination Origin Horizontal Bias = 0.5 (u0.4)
               (8u << 9);   // Destination Origin Vertical Bias = 0.5 (u0.4)
    sf_st[7] = (1u << 31) | // Last Pixel Enable
               (prov_vtx << 29) | (line_prov << 27) | (prov_vtx << 25) |
               (((st.rs.flags & abi::kPipeRsPointSprite) ? 1u : 0u) << 13) |
               (((st.rs.flags & abi::kPipeRsProgPointSize) ? 0u : 1u) << 11) |
               encode_u8_3(st.rs.point_size);

    // WM_STATE (8 dwords on Gen4/4.5, 11 dwords on Gen5)
    const uint32_t wm_grf_blocks = (active_fs->total_grf / 16u) - 1u;
    const uint32_t wm_max_threads = (d->gen == I965Gen::kGen5) ? 71u : (d->gen == I965Gen::kGen45) ? 49u : 31u;
    const uint32_t wm_curbe_off = vs_curbe_rows * 2u; // in 256-bit (GRF) units
    const bool poly_offset = (st.rs.flags & abi::kPipeRsOffsetFill) != 0u;
    wm_st[0] = (ksp(d, fs_inst_off) & ~0x3Fu) | ((wm_grf_blocks & 0x7u) << 1);
    wm_st[1] = ((bti_count & 0xFFu) << 18);
    wm_st[2] = 0u;
    wm_st[3] = ((active_fs->curbe_grfs & 0x3Fu) << 25) |
               ((wm_curbe_off & 0x3Fu) << 18) |
               ((active_fs->setup_urb_read_len & 0x3Fu) << 11) |
               (0u << 4) | // Setup URB Entry Read Offset = 0
               (2u << 0);  // Dispatch GRF Start Register 0 = 2
    wm_st[4] = (sampler_table_gtt & ~0x1Fu) | ((sampler_count_field & 0x7u) << 2);
    wm_st[5] = ((wm_max_threads & 0x7Fu) << 25) |
               ((active_fs->uses_kill ? 1u : 0u) << 22) |
               ((active_fs->writes_depth ? 1u : 0u) << 21) |
               ((active_fs->uses_frag_coord ? 1u : 0u) << 20) |
               (1u << 19) | // Thread Dispatch Enable
               (((!active_fs->uses_kill && !active_fs->writes_depth) ? 1u : 0u) << 18) | // Early Depth Test
               ((poly_offset ? 1u : 0u) << 12) |
               (1u << 0); // 8 Pixel Dispatch Enable (SIMD8)
    wm_st[6] = f2u(st.rs.offset_units);
    wm_st[7] = f2u(st.rs.offset_factor);
    if (i965_is_gen5(d->gen)) {
        wm_st[8] = 0u;
        wm_st[9] = 0u;
        wm_st[10] = 0u;
    }

    // COLOR_CALC_STATE (8 dwords)
    const gpu::pipe::DepthStencil& ds = st.ds;
    const gpu::pipe::Blend& bl = st.blend[0];
    const bool sep_alpha = bl.enable && (bl.src_a != bl.src_rgb || bl.dst_a != bl.dst_rgb || bl.eq_a != bl.eq_rgb);
    cc_st[0] = ((ds.stencil ? 1u : 0u) << 31) |
               (i965_compare_func(ds.front.func) << 28) |
               (i965_stencil_op(ds.front.fail) << 25) |
               (i965_stencil_op(ds.front.zfail) << 22) |
               (i965_stencil_op(ds.front.zpass) << 19) |
               (((ds.stencil && (ds.front.writemask != 0u || ds.back.writemask != 0u)) ? 1u : 0u) << 18) |
               ((ds.stencil ? 1u : 0u) << 15) | // Double-sided stencil enable
               (i965_compare_func(ds.back.func) << 12) |
               (i965_stencil_op(ds.back.fail) << 9) |
               (i965_stencil_op(ds.back.zfail) << 6) |
               (i965_stencil_op(ds.back.zpass) << 3);
    cc_st[1] = (static_cast<uint32_t>(ds.front.ref) << 24) |
               (static_cast<uint32_t>(ds.front.mask) << 16) |
               (static_cast<uint32_t>(ds.front.writemask) << 8) |
               static_cast<uint32_t>(ds.back.ref);
    cc_st[2] = (static_cast<uint32_t>(ds.back.mask) << 24) |
               (static_cast<uint32_t>(ds.back.writemask) << 16) |
               ((ds.depth_test && st.zs.valid() ? 1u : 0u) << 15) |
               (i965_compare_func(ds.depth_func) << 12) |
               ((ds.depth_write && st.zs.valid() ? 1u : 0u) << 11) |
               ((bl.logic ? 1u : 0u) << 0);
    cc_st[3] = ((sep_alpha ? 1u : 0u) << 13) |
               ((bl.enable ? 1u : 0u) << 12);
    cc_st[4] = d->state_pool_gtt_off + cc_vp_off;
    cc_st[5] = (i965_logic_op(bl.logic_op) << 16) |
               (i965_blend_eq(bl.eq_a) << 12) |
               (i965_blend_factor(bl.src_a) << 7) |
               (i965_blend_factor(bl.dst_a) << 2);
    cc_st[6] = (i965_blend_eq(bl.eq_rgb) << 29) |
               (i965_blend_factor(bl.src_rgb) << 24) |
               (i965_blend_factor(bl.dst_rgb) << 19) |
               (1u << 1) | // Pre-Blend Color Clamp Enable
               (1u << 0);  // Post-Blend Color Clamp Enable
    cc_st[7] = 0u;

    // 7. Count active vertex buffers referenced by st.attrib[0..st.nattrib-1].
    uint32_t vb_mask = 0u;
    uint32_t vb_count = 0u;
    for (uint32_t i = 0; i < st.nattrib; ++i) {
        const uint8_t slot = st.attrib[i].slot;
        if ((vb_mask & (1u << slot)) == 0u) {
            vb_mask |= (1u << slot);
            ++vb_count;
        }
    }
    const uint32_t ve_count = (vs_sh->vs.num_inputs > 0u) ? vs_sh->vs.num_inputs : 1u;

    // Reserve worst-case ring space for the entire 3D batch.
    const uint32_t total_cmd_dwords = 64u + vb_count * 4u + ve_count * 2u + (draw.indexed ? 3u : 0u) + 12u;
    if (!i965_ring_wait_space(d, total_cmd_dwords)) return false;

    // 8. Emit Gen4 / Gen4.5 / Gen5 3D Command Sequence into PRB0 ring!
    // (a) PIPELINE_SELECT (3D = 0)
    i965_ring_emit(d, (d->gen == I965Gen::kGen4) ? kCmdPipelineSelectGen4 : kCmdPipelineSelectGen45);

    // (b) STATE_BASE_ADDRESS (6 dwords Gen4/4.5, 8 dwords Gen5)
    if (i965_is_gen5(d->gen)) {
        i965_ring_emit(d, kCmdStateBaseAddrGen5);
        i965_ring_emit(d, 1u);                                      // General State Base = 0 | modify
        i965_ring_emit(d, (d->state_pool_gtt_off & ~0xFFFu) | 1u);  // Surface State Base
        i965_ring_emit(d, 1u);                                      // Indirect Object Base = 0
        i965_ring_emit(d, (d->inst_pool_gtt_off & ~0xFFFu) | 1u);   // Instruction Base (Gen5)
        i965_ring_emit(d, 0xFFFFF001u);                             // General State Upper Bound (Gen5 WA)
        i965_ring_emit(d, 1u);                                      // Indirect Object Upper Bound
        i965_ring_emit(d, 1u);                                      // Instruction Upper Bound
    } else {
        i965_ring_emit(d, kCmdStateBaseAddrGen4);
        i965_ring_emit(d, 1u);                                      // General State Base = 0 | modify
        i965_ring_emit(d, (d->state_pool_gtt_off & ~0xFFFu) | 1u);  // Surface State Base
        i965_ring_emit(d, 1u);                                      // Indirect Object Base = 0
        i965_ring_emit(d, 1u);                                      // General State Upper Bound
        i965_ring_emit(d, 1u);                                      // Instruction Upper Bound
    }

    // (c) 3DSTATE_VF_STATISTICS
    i965_ring_emit(d, (d->gen == I965Gen::kGen4) ? kCmdVfStatisticsGen4 : kCmdVfStatisticsGen45);

    // (d) 3DSTATE_CONSTANT_COLOR (5 dwords)
    i965_ring_emit(d, kCmdConstantColor);
    i965_ring_emit(d, f2u(st.blend_color[0]));
    i965_ring_emit(d, f2u(st.blend_color[1]));
    i965_ring_emit(d, f2u(st.blend_color[2]));
    i965_ring_emit(d, f2u(st.blend_color[3]));

    // (e) 3DSTATE_DRAWING_RECTANGLE (4 dwords)
    i965_ring_emit(d, kCmdDrawingRectangle);
    i965_ring_emit(d, 0u);
    i965_ring_emit(d, (((rt_h - 1u) & 0xFFFFu) << 16) | ((rt_w - 1u) & 0xFFFFu));
    i965_ring_emit(d, 0u);

    // (f) 3DSTATE_DEPTH_BUFFER (5 dwords Gen4, 6 dwords Gen4.5/5) + Gen5 3DSTATE_CLEAR_PARAMS
    i965_ring_emit(d, (d->gen == I965Gen::kGen4) ? kCmdDepthBufferGen4 : kCmdDepthBufferGen45);
    if (st.zs.valid()) {
        const uint32_t dfmt = i965_depth_format(st.zs.fmt);
        i965_ring_emit(d, (kSurfType2D << 29) | (dfmt << 18) | ((st.zs.pitch - 1u) & 0x1FFFFu));
        i965_ring_emit(d, static_cast<uint32_t>(st.zs.mem.vram));
        i965_ring_emit(d, (((st.zs.height - 1u) & 0x1FFFu) << 19) | (((st.zs.width - 1u) & 0x1FFFu) << 6));
        i965_ring_emit(d, 0u);
    } else {
        i965_ring_emit(d, (kSurfTypeNull << 29) | (kDepthFmtD32Float << 18));
        i965_ring_emit(d, 0u);
        i965_ring_emit(d, 0u);
        i965_ring_emit(d, 0u);
    }
    if (d->gen >= I965Gen::kGen45) {
        i965_ring_emit(d, 0u); // Depth Coordinate Offset X/Y
    }
    if (i965_is_gen5(d->gen)) {
        i965_ring_emit(d, kCmdClearParamsGen5);
        i965_ring_emit(d, 0u);
        i965_ring_emit(d, kMiFlush); // Ironlake errata before 3DSTATE_PIPELINED_POINTERS
    }

    // (g) 3DSTATE_PIPELINED_POINTERS (7 dwords)
    i965_ring_emit(d, kCmdPipelinedPointers);
    i965_ring_emit(d, d->state_pool_gtt_off + vs_st_off);
    i965_ring_emit(d, 0u); // GS disabled
    i965_ring_emit(d, (d->state_pool_gtt_off + clip_st_off) | 1u); // CLIP enabled
    i965_ring_emit(d, d->state_pool_gtt_off + sf_st_off);
    i965_ring_emit(d, d->state_pool_gtt_off + wm_st_off);
    i965_ring_emit(d, d->state_pool_gtt_off + cc_st_off);

    // (h) URB_FENCE (3 dwords) & CS_URB_STATE (2 dwords)
    i965_ring_emit(d, kCmdUrbFence | (1u << 8) | (1u << 9) | (1u << 10) | (1u << 11) | (1u << 13));
    i965_ring_emit(d, ((urb.clip_fence & 0x3FFu) << 20) | ((urb.gs_fence & 0x3FFu) << 10) | (urb.vs_fence & 0x3FFu));
    i965_ring_emit(d, ((urb.cs_fence & 0x7FFu) << 20) | ((urb.sf_fence & 0x3FFu) << 0));

    i965_ring_emit(d, kCmdCsUrbState);
    i965_ring_emit(d, (((urb.cs_size - 1u) & 0x1Fu) << 4) | (urb.cs_entries & 0x7u));

    // (i) CONSTANT_BUFFER (2 dwords)
    if (total_curbe_rows > 0u) {
        i965_ring_emit(d, kCmdConstantBuffer | kConstBufValid);
        i965_ring_emit(d, (curbe_gtt & ~0x3Fu) | ((total_curbe_rows - 1u) & 0x3Fu));
    } else {
        i965_ring_emit(d, kCmdConstantBuffer);
        i965_ring_emit(d, 0u);
    }
    if (d->gen == I965Gen::kGen4 && active_fs->uses_frag_coord) {
        // Broadwater/Crestline depth interpolator workaround after CONSTANT_BUFFER.
        i965_ring_emit(d, kCmdGlobalDepthClamp);
        i965_ring_emit(d, 0u);
    }

    // (j) 3DSTATE_BINDING_TABLE_POINTERS (6 dwords)
    i965_ring_emit(d, kCmdBindingTablePtrs);
    i965_ring_emit(d, 0u);      // VS
    i965_ring_emit(d, 0u);      // GS
    i965_ring_emit(d, 0u);      // CLIP
    i965_ring_emit(d, 0u);      // SF
    i965_ring_emit(d, bt_off);  // PS (offset relative to Surface State Base Address)

    // (k) 3DSTATE_VERTEX_BUFFERS (1 + 4*vb_count dwords)
    if (vb_count > 0u) {
        i965_ring_emit(d, kCmdVertexBuffers | ((vb_count * 4u - 1u) & 0xFFu));
        for (uint32_t s = 0; s < gpu::pipe::kMaxVertexBuffers; ++s) {
            if ((vb_mask & (1u << s)) == 0u) continue;
            const gpu::pipe::VertexBuffer& vb = st.vb[s];
            const uint32_t access = (vb.divisor != 0u) ? (1u << 26) : 0u;
            const uint32_t pitch_mask = i965_is_gen5(d->gen) ? 0xFFFu : 0x7FFu;
            i965_ring_emit(d, (s << 27) | access | (vb.stride & pitch_mask));
            i965_ring_emit(d, static_cast<uint32_t>(vb.mem.vram));
            if (i965_is_gen5(d->gen)) {
                // Gen5 Ironlake takes End Address (last valid byte).
                i965_ring_emit(d, static_cast<uint32_t>(vb.mem.vram + (vb.mem.size > 0u ? vb.mem.size - 1u : 0u)));
            } else {
                // Gen4 / Gen4.5 takes Max Index.
                const uint32_t max_idx = (vb.stride > 0u)
                                             ? static_cast<uint32_t>(vb.mem.size / vb.stride)
                                             : 0xFFFFFFFFu;
                i965_ring_emit(d, max_idx);
            }
            i965_ring_emit(d, vb.divisor);
        }
    }

    // (l) 3DSTATE_VERTEX_ELEMENTS (1 + 2*ve_count dwords)
    i965_ring_emit(d, kCmdVertexElements | ((ve_count * 2u - 1u) & 0xFFu));
    for (uint32_t i = 0; i < ve_count; ++i) {
        const uint8_t loc = (i < vs_sh->vs.num_inputs) ? vs_sh->vs.input_locs[i] : 0u;
        const gpu::pipe::Attrib* attr = nullptr;
        for (uint32_t a = 0; a < st.nattrib; ++a) {
            if (st.attrib[a].location == loc) {
                attr = &st.attrib[a];
                break;
            }
        }
        const uint32_t dst_off_dw = i * 4u; // 4 dwords (1 vec4) per input slot
        if (attr) {
            const uint32_t hw_fmt = i965_vb_format(attr->fmt);
            const uint32_t comps = gpu::pipe::fmt_info(attr->fmt).comps;
            const uint32_t c0 = kVfCompStoreSrc;
            const uint32_t c1 = (comps >= 2u) ? kVfCompStoreSrc : kVfCompStore0;
            const uint32_t c2 = (comps >= 3u) ? kVfCompStoreSrc : kVfCompStore0;
            const uint32_t c3 = (comps >= 4u) ? kVfCompStoreSrc : kVfCompStore1Fp;
            i965_ring_emit(d, (static_cast<uint32_t>(attr->slot) << 27) |
                              (1u << 26) | // Valid
                              ((hw_fmt & 0x1FFu) << 16) |
                              (attr->offset & 0x7FFu));
            i965_ring_emit(d, (c0 << 28) | (c1 << 24) | (c2 << 20) | (c3 << 16) | (dst_off_dw & 0xFFu));
        } else {
            // Unbound attribute: emit (0, 0, 0, 1.0)
            i965_ring_emit(d, (1u << 26) | (kFmtR32G32B32A32F << 16));
            i965_ring_emit(d, (kVfCompStore0 << 28) | (kVfCompStore0 << 24) |
                              (kVfCompStore0 << 20) | (kVfCompStore1Fp << 16) | (dst_off_dw & 0xFFu));
        }
    }

    // (m) 3DSTATE_INDEX_BUFFER (3 dwords, if indexed)
    if (draw.indexed) {
        const uint32_t ifmt = (st.ib.index_bytes == 1u) ? 0u : (st.ib.index_bytes == 2u) ? 1u : 2u;
        const uint32_t cut_en = st.ib.restart_fits() ? (1u << 10) : 0u;
        i965_ring_emit(d, kCmdIndexBuffer | cut_en | (ifmt << 8));
        i965_ring_emit(d, static_cast<uint32_t>(st.ib.mem.vram));
        i965_ring_emit(d, static_cast<uint32_t>(st.ib.mem.vram + (st.ib.mem.size > 0u ? st.ib.mem.size - 1u : 0u)));
    }

    // (n) 3DPRIMITIVE (6 dwords)
    const uint32_t topo = i965_prim_topo(draw.prim);
    const uint32_t access = draw.indexed ? (1u << 15) : 0u; // 0 = SEQUENTIAL, 1 = RANDOM (indexed)
    i965_ring_emit(d, kCmd3dPrimitive | access | ((topo & 0x1Fu) << 10));
    i965_ring_emit(d, draw.count);
    i965_ring_emit(d, draw.first);
    i965_ring_emit(d, draw.instances);
    i965_ring_emit(d, draw.base_instance);
    i965_ring_emit(d, static_cast<uint32_t>(draw.base_vertex));

    // (o) PIPE_CONTROL flush (DW0 holds flush bits on Gen4/4.5/5)
    uint32_t pc_dw0 = kCmdPipeControl | kPipeCtrlWriteCacheFlush | kPipeCtrlDepthStall;
    if (d->gen >= I965Gen::kGen45) pc_dw0 |= kPipeCtrlTexCacheFlush;
    i965_ring_emit(d, pc_dw0);
    i965_ring_emit(d, 0u);
    i965_ring_emit(d, 0u);
    i965_ring_emit(d, 0u);

    i965_ring_commit(d);
    ++ps->draw_count;
    return true;
}

bool i965_clear(FbDev* self, gpu::pipe::State& st, const gpu::pipe::Clear& clear) {
    auto* d = reinterpret_cast<I965Dev*>(self);
    if (!d->ring_ready) return false;
    const bool no_masks = (clear.mask & abi::kPipeClearNoMasks) != 0u;

    // Validate all requested clear aspects before emitting any commands so SW fallback is atomic.
    if (clear.mask & abi::kPipeClearColor) {
        for (uint32_t i = 0; i < st.ncolor; ++i) {
            if (!st.color[i].valid()) continue;
            if (!no_masks && st.blend[i].color_mask != 0xFu)
                return pipe_decline(*self, "i965: partial color clear mask");
            const abi::PipeFmt f = st.color[i].fmt;
            if (f != abi::PipeFmt::kB8G8R8A8Unorm && f != abi::PipeFmt::kR8G8B8A8Unorm &&
                f != abi::PipeFmt::kB8G8R8A8Srgb  && f != abi::PipeFmt::kR8G8B8A8Srgb &&
                f != abi::PipeFmt::kB5G6R5Unorm) {
                return pipe_decline(*self, "i965: unsupported clear RT fmt", pipe_ev(f));
            }
            if (st.color[i].mem.vram + st.color[i].mem.size > d->base.vram_bytes) return false;
        }
    }
    const bool want_d = (clear.mask & abi::kPipeClearDepth) != 0u && st.zs.valid();
    const bool want_s = (clear.mask & abi::kPipeClearStencil) != 0u && st.zs.valid();
    if (want_d || want_s) {
        if (st.zs.mem.vram + st.zs.mem.size > d->base.vram_bytes) return false;
        if (st.zs.fmt == abi::PipeFmt::kZ24UnormS8Uint) {
            if (!want_d || !want_s) return pipe_decline(*self, "i965: partial Z24S8 clear");
            if (!no_masks && (!st.ds.depth_write || st.ds.front.writemask != 0xFFu))
                return pipe_decline(*self, "i965: masked Z24S8 clear");
        } else if (st.zs.fmt == abi::PipeFmt::kZ16Unorm || st.zs.fmt == abi::PipeFmt::kZ32Float) {
            if (want_d && !no_masks && !st.ds.depth_write)
                return pipe_decline(*self, "i965: masked depth clear");
        } else {
            return pipe_decline(*self, "i965: unsupported depth clear fmt", pipe_ev(st.zs.fmt));
        }
    }

    auto clip_rect = [&](uint32_t w, uint32_t h, uint32_t& x, uint32_t& y, uint32_t& cw, uint32_t& ch) -> bool {
        x = 0u; y = 0u; cw = w; ch = h;
        if (st.scissor_en) {
            const uint32_t x0 = st.scissor.x;
            const uint32_t y0 = st.scissor.y;
            const uint32_t x1 = (st.scissor.x + st.scissor.w < w) ? (st.scissor.x + st.scissor.w) : w;
            const uint32_t y1 = (st.scissor.y + st.scissor.h < h) ? (st.scissor.y + st.scissor.h) : h;
            if (x0 >= x1 || y0 >= y1) return false;
            x = x0; y = y0; cw = x1 - x0; ch = y1 - y0;
        }
        return cw > 0u && ch > 0u;
    };

    if (clear.mask & abi::kPipeClearColor) {
        for (uint32_t i = 0; i < st.ncolor; ++i) {
            if (!st.color[i].valid()) continue;
            uint32_t x, y, cw, ch;
            if (!clip_rect(st.color[i].width, st.color[i].height, x, y, cw, ch)) continue;
            const uint32_t bpp = (st.color[i].fmt == abi::PipeFmt::kB5G6R5Unorm) ? 2u : 4u;
            const uint32_t pix = pack_clear_color(st.color[i].fmt, clear.color);
            if (!fill_rect_raw(d, static_cast<uint32_t>(st.color[i].mem.vram), st.color[i].pitch, bpp, x, y, cw, ch, pix))
                return false;
        }
    }

    if (want_d || want_s) {
        uint32_t x, y, cw, ch;
        if (clip_rect(st.zs.width, st.zs.height, x, y, cw, ch)) {
            const float zc = (clear.depth < 0.0f) ? 0.0f : (clear.depth > 1.0f) ? 1.0f : clear.depth;
            if (st.zs.fmt == abi::PipeFmt::kZ16Unorm && want_d) {
                const uint32_t z16 = static_cast<uint32_t>(zc * 65535.0f + 0.5f) & 0xFFFFu;
                if (!fill_rect_raw(d, static_cast<uint32_t>(st.zs.mem.vram), st.zs.pitch, 2u, x, y, cw, ch, z16 | (z16 << 16)))
                    return false;
            } else if (st.zs.fmt == abi::PipeFmt::kZ24UnormS8Uint) {
                const uint32_t z24 = static_cast<uint32_t>(zc * 16777215.0f + 0.5f) & 0xFFFFFFu;
                const uint32_t word = (static_cast<uint32_t>(clear.stencil) << 24) | z24;
                if (!fill_rect_raw(d, static_cast<uint32_t>(st.zs.mem.vram), st.zs.pitch, 4u, x, y, cw, ch, word))
                    return false;
            } else if (st.zs.fmt == abi::PipeFmt::kZ32Float && want_d) {
                if (!fill_rect_raw(d, static_cast<uint32_t>(st.zs.mem.vram), st.zs.pitch, 4u, x, y, cw, ch, f2u(clear.depth)))
                    return false;
            }
        }
    }
    return true;
}

bool i965_blit(FbDev* self, const gpu::pipe::Surface& dst, const gpu::pipe::Rect& dr,
               const gpu::pipe::Surface& src, const gpu::pipe::Rect& sr, abi::PipeFilter /*filter*/,
               bool mirror_x, bool mirror_y) {
    auto* d = reinterpret_cast<I965Dev*>(self);
    if (!d->ring_ready || mirror_x || mirror_y) return false;
    if (dst.fmt != src.fmt || dr.w != sr.w || dr.h != sr.h) return false;
    if (dr.w == 0u || dr.h == 0u) return true;
    const uint32_t bpp = gpu::pipe::fmt_info(dst.fmt).bytes;
    if (bpp != 2u && bpp != 4u) return false;
    if (dst.mem.vram + dst.mem.size > d->base.vram_bytes || src.mem.vram + src.mem.size > d->base.vram_bytes) return false;
    return copy_rect_raw(d, static_cast<uint32_t>(dst.mem.vram), dst.pitch,
                         static_cast<uint32_t>(src.mem.vram), src.pitch, bpp,
                         dr.x, dr.y, sr.x, sr.y, dr.w, dr.h);
}

bool i965_write(FbDev* self, uint64_t dst, const void* data, uint32_t bytes) {
    auto* d = reinterpret_cast<I965Dev*>(self);
    if (!data || dst + bytes > d->base.vram_bytes) return false;
    if (bytes == 0u) return true;
    i965_wait_idle(self);
    auto* dst_ptr = reinterpret_cast<uint8_t*>(reinterpret_cast<uintptr_t>(d->base.pixels) + dst);
    __builtin_memcpy(dst_ptr, data, bytes);
    asm volatile("" ::: "memory");
    return true;
}

bool i965_copy(FbDev* self, uint64_t dst, uint64_t src, uint64_t bytes) {
    auto* d = reinterpret_cast<I965Dev*>(self);
    if (dst + bytes > d->base.vram_bytes || src + bytes > d->base.vram_bytes) return false;
    if (bytes == 0u || dst == src) return true;
    // Fast hardware 2D blitter copy for 4-byte aligned, non-overlapping spans up to 64 KiB/row.
    if (d->ring_ready && (dst & 3u) == 0u && (src & 3u) == 0u && (bytes & 3u) == 0u &&
        (dst + bytes <= src || src + bytes <= dst)) {
        const uint64_t dwords = bytes >> 2;
        if (dwords <= 16384u) {
            const uint32_t w = static_cast<uint32_t>(dwords);
            const uint32_t pitch = w * 4u;
            if (copy_rect_raw(d, static_cast<uint32_t>(dst), pitch,
                              static_cast<uint32_t>(src), pitch, 4u, 0u, 0u, 0u, 0u, w, 1u)) {
                return true;
            }
        }
    }
    i965_wait_idle(self);
    auto* dst_ptr = reinterpret_cast<uint8_t*>(reinterpret_cast<uintptr_t>(d->base.pixels) + dst);
    const auto* src_ptr = reinterpret_cast<const uint8_t*>(reinterpret_cast<uintptr_t>(d->base.pixels) + src);
    __builtin_memmove(dst_ptr, src_ptr, static_cast<size_t>(bytes));
    asm volatile("" ::: "memory");
    return true;
}

void i965_attach_3d(I965Dev* d) {
    if (!d || !d->ring_ready || d->inst_pool_va == 0 || d->state_pool_va == 0) return;

    g_pipe3d = I965PipeState{};
    g_pipe3d.initialized = true;
    d->pipe3d = &g_pipe3d;

    d->base.hw_3d_accel     = true;
    d->base.hw_stencil      = true;
    d->base.hw_depth24      = false;
    d->base.pipe_tex_linear = true;
    d->base.pipe_2d_pitch   = 64u;

    d->base.pipe_caps           = i965_pipe_caps;
    d->base.pipe_shader_create  = i965_shader_create;
    d->base.pipe_shader_destroy = i965_shader_destroy;
    d->base.pipe_draw_supported = i965_draw_supported;
    d->base.pipe_draw           = i965_draw;
    d->base.pipe_clear          = i965_clear;
    d->base.pipe_blit           = i965_blit;
    d->base.pipe_write          = i965_write;
    d->base.pipe_copy           = i965_copy;
}

} // namespace fb::i965
