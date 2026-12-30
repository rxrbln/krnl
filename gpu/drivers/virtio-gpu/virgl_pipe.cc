// Native VirtIO-GPU VirGL programmable pipeline (gpu::pipe) backend
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/virtio-gpu/virgl_internal.h"
#include "abi/endian.h"

namespace fb::virgl {
namespace {

using namespace gpu::pipe;
using abi::PipeFmt;

// Dedicated reusable VirGL object handles for dynamic pipe state
constexpr uint32_t kPipeObjBlend      = kPipeObjBase + 0u;
constexpr uint32_t kPipeObjRs         = kPipeObjBase + 1u;
constexpr uint32_t kPipeObjDsa        = kPipeObjBase + 2u;
constexpr uint32_t kPipeObjVe         = kPipeObjBase + 3u;
constexpr uint32_t kPipeObjSampBase   = kPipeObjBase + 16u;  // 32 slots (16..47)

struct VirglShader {
    uint32_t handle = 0u;
    uint32_t stage  = kPipeShaderVertex;
};

struct PipeTexEntry {
    uint64_t vram = 0u, size = 0u;
    uint32_t width = 0u, height = 0u, depth = 1u, levels = 1u;
    PipeFmt  fmt = PipeFmt::kNone;
    abi::PipeTexTarget target = abi::PipeTexTarget::k2D;
    uint32_t swz_packed = 0u;
    uint32_t res_id = 0u, sview_id = 0u;
    bool     dirty = true;
};

struct PipeRtEntry {
    uint64_t vram = 0u;
    uint32_t width = 0u, height = 0u;
    PipeFmt  fmt = PipeFmt::kNone;
    uint32_t res_id = 0u, surf_id = 0u;
};

struct PipeBufEntry {
    uint64_t vram = 0u;
    uint32_t size = 0u;
    uint32_t bind = 0u;
    uint32_t res_id = 0u;
    bool     dirty = true;
    uint32_t idx_bytes = 0u, idx_first = 0u, idx_count = 0u;
    uint32_t min_idx = 0u, max_idx = 0u;
    bool     idx_bounds_valid = false;
};

constexpr size_t kMaxBufCache = 64;

struct VirglPipeState {
    uint32_t vb_res = 0u, vb_cap = 0u, vb_pos = 0u;
    uint32_t ib_res = 0u, ib_cap = 0u;

    // Reusable scratch texture for overlapping self-blits
    uint32_t blit_tmp_res = 0u, blit_tmp_w = 0u, blit_tmp_h = 0u, blit_tmp_fmt = 0u;

    // Dirty-tracked VirGL object & dynamic state caches
    bool     fb_valid = false;
    uint32_t fb_ncb = 0u, fb_zsurf = 0u, fb_csurfs[kMaxTargets]{};

    bool     blend_valid = false, blend_bound = false;
    uint32_t blend_s0 = 0u, blend_rt[8]{};
    bool     blend_col_valid = false;
    uint32_t blend_col[4]{};

    bool     rs_valid = false, rs_bound = false;
    uint32_t rs_words[8]{};

    bool     vp_valid = false;
    uint32_t vp_words[6]{};

    bool     scissor_valid = false;
    uint32_t scissor_words[2]{};

    bool     dsa_valid = false, dsa_bound = false;
    uint32_t dsa_s0 = 0u, dsa_s1 = 0u, dsa_s2 = 0u;
    bool     st_ref_valid = false;
    uint32_t st_ref = 0u;

    bool     vs_valid = false, fs_valid = false;
    uint32_t bound_vs = 0u, bound_fs = 0u;

    bool     ve_valid = false, ve_bound = false;
    uint32_t ve_n = 0u;
    uint32_t ve_words[kMaxAttribs * 4u]{};

    bool     samp_valid[kMaxUnits]{};
    uint32_t samp_words[kMaxUnits][8]{};

    gpu::Vec<PipeTexEntry> tex_cache;
    gpu::Vec<PipeRtEntry>  rt_cache;
    gpu::Vec<PipeBufEntry> buf_cache;
};

VirglPipeState* g_vp_ptr = nullptr;
inline VirglPipeState& vp() { return *g_vp_ptr; }

void reset_bound_state() {
    auto& s = vp();
    s.fb_valid = false;
    s.blend_bound = false;
    s.blend_col_valid = false;
    s.rs_bound = false;
    s.vp_valid = false;
    s.scissor_valid = false;
    s.dsa_bound = false;
    s.st_ref_valid = false;
    s.vs_valid = s.fs_valid = false;
    s.ve_bound = false;
}

void enter_pipe(FbDev* dev) {
    if (flush_legacy_for_pipe(dev)) reset_bound_state();
}

void destroy_pipe_obj(FbDev* dev, uint32_t obj_type, uint32_t handle, bool unbind = true) {
    if (unbind) {
        cb_reserve(dev, 4u);
        cb_push(dev, cmd0(kCcmdBindObject, obj_type, 1u));
        cb_push(dev, 0u);
    } else {
        cb_reserve(dev, 2u);
    }
    cb_push(dev, cmd0(kCcmdDestroyObject, obj_type, 1u));
    cb_push(dev, handle);
}

uint32_t map_virgl_fmt(PipeFmt f) {
    switch (f) {
        case PipeFmt::kB8G8R8A8Unorm:      return 1u;
        case PipeFmt::kR8G8B8A8Unorm:      return 67u;
        case PipeFmt::kB5G6R5Unorm:        return 7u;
        case PipeFmt::kB4G4R4A4Unorm:      return 6u;
        case PipeFmt::kB5G5R5A1Unorm:      return 5u;
        case PipeFmt::kR8Unorm:            return 64u;
        case PipeFmt::kR8G8Unorm:          return 65u;
        case PipeFmt::kR16G16B16A16Float:  return 94u;
        case PipeFmt::kR32G32B32A32Float:  return 31u;
        case PipeFmt::kR32Float:           return 28u;
        case PipeFmt::kR32G32Float:        return 29u;
        case PipeFmt::kR32G32B32Float:     return 30u;
        case PipeFmt::kR16Float:           return 91u;
        case PipeFmt::kR16G16Float:        return 92u;
        case PipeFmt::kR10G10B10A2Unorm:   return 8u;
        case PipeFmt::kZ16Unorm:           return 16u;
        case PipeFmt::kZ24UnormS8Uint:     return 20u; // VIRGL_FORMAT_S8_UINT_Z24_UNORM
        case PipeFmt::kZ32Float:           return 18u;
        case PipeFmt::kR8G8B8A8Snorm:      return 77u;
        case PipeFmt::kR8G8B8A8Uint:       return 180u;
        case PipeFmt::kR8G8B8A8Sint:       return 184u;
        case PipeFmt::kR16G16Unorm:        return 49u;
        case PipeFmt::kR16G16Snorm:        return 57u;
        case PipeFmt::kR16G16B16A16Unorm:  return 51u;
        case PipeFmt::kR16G16B16A16Snorm:  return 59u;
        case PipeFmt::kR16G16Sint:         return 190u;
        case PipeFmt::kR16G16B16A16Sint:   return 192u;
        case PipeFmt::kR32Uint:            return 193u;
        case PipeFmt::kR32G32Uint:         return 194u;
        case PipeFmt::kR32G32B32Uint:      return 195u;
        case PipeFmt::kR32G32B32A32Uint:   return 196u;
        case PipeFmt::kR32Sint:            return 197u;
        case PipeFmt::kR32G32Sint:         return 198u;
        case PipeFmt::kR32G32B32Sint:      return 199u;
        case PipeFmt::kR32G32B32A32Sint:   return 200u;
        case PipeFmt::kR8G8B8A8Uscaled:    return 72u;
        case PipeFmt::kR16G16Sscaled:      return 61u;
        case PipeFmt::kR16G16B16A16Sscaled:return 63u;
        default:                           return 0u;
    }
}

uint32_t map_blend_factor(abi::PipeBlendFactor f) {
    using F = abi::PipeBlendFactor;
    switch (f) {
        case F::kZero:               return 0x11u;
        case F::kOne:                return 0x01u;
        case F::kSrcColor:           return 0x02u;
        case F::kOneMinusSrcColor:   return 0x12u;
        case F::kDstColor:           return 0x05u;
        case F::kOneMinusDstColor:   return 0x15u;
        case F::kSrcAlpha:           return 0x03u;
        case F::kOneMinusSrcAlpha:   return 0x13u;
        case F::kDstAlpha:           return 0x04u;
        case F::kOneMinusDstAlpha:   return 0x14u;
        case F::kConstColor:         return 0x07u;
        case F::kOneMinusConstColor: return 0x17u;
        case F::kConstAlpha:         return 0x08u;
        case F::kOneMinusConstAlpha: return 0x18u;
        case F::kSrcAlphaSaturate:   return 0x06u;
        default:                     return 0x01u;
    }
}

uint32_t map_stencil_op(abi::PipeStencilOp op) {
    using O = abi::PipeStencilOp;
    switch (op) {
        case O::kKeep:     return 0u;
        case O::kZero:     return 1u;
        case O::kReplace:  return 2u;
        case O::kIncrSat:  return 3u;
        case O::kDecrSat:  return 4u;
        case O::kIncrWrap: return 5u;
        case O::kDecrWrap: return 6u;
        case O::kInvert:   return 7u;
        default:           return 0u;
    }
}

uint32_t map_wrap(abi::PipeWrap w) {
    using W = abi::PipeWrap;
    switch (w) {
        case W::kRepeat:            return 0u;
        case W::kClampToEdge:       return 2u;
        case W::kClampToBorder:     return 3u;
        case W::kMirroredRepeat:    return 4u;
        case W::kMirrorClampToEdge: return 6u;
        case W::kClamp:             return 1u; // PIPE_TEX_WRAP_CLAMP
        default:                    return 0u;
    }
}

uint32_t map_mip_filter(abi::PipeMipFilter m) {
    using M = abi::PipeMipFilter;
    switch (m) {
        case M::kNearest: return 0u;
        case M::kLinear:  return 1u;
        default:          return 2u; // PIPE_TEX_MIPFILTER_NONE
    }
}

uint32_t map_tex_target(abi::PipeTexTarget t) {
    using T = abi::PipeTexTarget;
    switch (t) {
        case T::k1D:       return kPipeTexture1d;
        case T::k2D:       return kPipeTexture2d;
        case T::k3D:       return kPipeTexture3d;
        case T::kCube:     return kPipeTextureCube;
        case T::kRect:     return kPipeTextureRect;
        case T::k1DArray:  return 6u; // PIPE_TEXTURE_1D_ARRAY
        case T::k2DArray:  return 7u; // PIPE_TEXTURE_2D_ARRAY
        case T::kCubeArray:return 8u; // PIPE_TEXTURE_CUBE_ARRAY
        default:           return kPipeTexture2d;
    }
}

void inline_write_buf(FbDev* dev, uint32_t res_id, uint32_t dst_off, const uint8_t* src, uint32_t bytes) {
    constexpr uint32_t kChunk = 32768u;
    uint32_t pos = 0u;
    while (pos < bytes) {
        const uint32_t n = (bytes - pos < kChunk) ? (bytes - pos) : kChunk;
        const uint32_t dwords = (n + 3u) / 4u;
        cb_reserve(dev, 12u + dwords);
        cb_push(dev, cmd0(kCcmdResourceInlineWrite, 0u, 11u + dwords));
        cb_push(dev, res_id);
        cb_push(dev, 0u); // level
        cb_push(dev, 0u); // usage
        cb_push(dev, 0u); // stride
        cb_push(dev, 0u); // layer_stride
        cb_push(dev, dst_off + pos); // x
        cb_push(dev, 0u); // y
        cb_push(dev, 0u); // z
        cb_push(dev, n);  // w
        cb_push(dev, 1u); // h
        cb_push(dev, 1u); // d
        cb_push_bytes(dev, src + pos, n);
        pos += n;
    }
}

bool ensure_dyn_buf(FbDev* dev, uint32_t& res_id, uint32_t bind, uint32_t& cap, uint32_t need) {
    if (need == 0u) need = 256u;
    if (need > (256u << 20)) return false;
    if (cap >= need && res_id != 0u) return true;
    uint32_t ncap = (cap > 0u) ? cap : 65536u;
    while (ncap < need && ncap <= (UINT32_MAX / 2u)) ncap *= 2u;
    if (ncap < need) ncap = need;
    submit_cb(dev);
    const uint32_t old_res = res_id;
    const uint32_t new_res = alloc_res_id(dev);
    if (!create_res_3d(dev, new_res, kPipeBuffer, 64u /*R8_UNORM*/, bind, ncap, 1u, 1u, 1u, 0u, 0u)) {
        return false;
    }
    if (old_res != 0u) destroy_res_3d(dev, old_res);
    res_id = new_res;
    cap = ncap;
    return true;
}

// Resolve a static VRAM buffer (VBO or IBO) to a cached VirGL PIPE_BUFFER resource.
PipeBufEntry* resolve_cached_buf(FbDev* dev, uint64_t vram, uint32_t size, uint32_t bind, const uint8_t* vram_base) {
    if (!size) return nullptr;
    for (PipeBufEntry& e : vp().buf_cache) {
        if (e.vram == vram && e.size >= size && e.bind == bind) {
            if (e.dirty) {
                inline_write_buf(dev, e.res_id, 0u, vram_base + vram, e.size);
                e.dirty = false;
                e.idx_bounds_valid = false;
            }
            return &e;
        }
    }
    if (vp().buf_cache.size() >= kMaxBufCache) {
        submit_cb(dev);
        destroy_res_3d(dev, vp().buf_cache[0].res_id);
        for (size_t i = 1; i < vp().buf_cache.size(); ++i) vp().buf_cache[i - 1] = vp().buf_cache[i];
        vp().buf_cache.pop();
    }
    submit_cb(dev);
    const uint32_t res_id = alloc_res_id(dev);
    if (!create_res_3d(dev, res_id, kPipeBuffer, 64u /*R8_UNORM*/, bind, size, 1u, 1u, 1u, 0u, 0u)) {
        return nullptr;
    }
    inline_write_buf(dev, res_id, 0u, vram_base + vram, size);
    if (!vp().buf_cache.push(PipeBufEntry{vram, size, bind, res_id, false, 0u, 0u, 0u, 0u, 0u, false})) {
        destroy_res_3d(dev, res_id);
        return nullptr;
    }
    return &vp().buf_cache.back();
}

uint32_t resolve_surface(FbDev* dev, const Surface& s, bool is_depth) {
    if (!s.valid()) return 0u;
    if (s.width == dev->width && s.height == dev->height) {
        if (is_depth) return kSurfDepth;
        return (s.mem.vram == 0u) ? kSurfFront : kSurfBack;
    }
    for (const PipeRtEntry& e : vp().rt_cache) {
        if (e.vram == s.mem.vram && e.width == s.width && e.height == s.height && e.fmt == s.fmt) {
            return e.surf_id;
        }
    }
    const uint32_t vfmt = map_virgl_fmt(s.fmt);
    if (vfmt == 0u) return 0u;
    submit_cb(dev);
    const uint32_t res_id = alloc_res_id(dev);
    const uint32_t surf_id = alloc_obj_id(dev);
    const uint32_t bind = is_depth ? kBindDepthStencil : (kBindRenderTarget | kBindSamplerView);
    if (!create_res_3d(dev, res_id, kPipeTexture2d, vfmt, bind, s.width, s.height, 1u, 1u, 0u, kVgpuResFlagY0Top)) {
        return 0u;
    }
    cb_reserve(dev, 6u);
    cb_push(dev, cmd0(kCcmdCreateObject, kObjTypeSurface, 5u));
    cb_push(dev, surf_id);
    cb_push(dev, res_id);
    cb_push(dev, vfmt);
    cb_push(dev, 0u);
    cb_push(dev, 0u);
    if (!submit_cb(dev)) return 0u;
    vp().rt_cache.push(PipeRtEntry{s.mem.vram, s.width, s.height, s.fmt, res_id, surf_id});
    return surf_id;
}

uint32_t resolve_texture_sview(FbDev* dev, const Texture& tex) {
    const uint32_t vfmt = map_virgl_fmt(tex.fmt);
    if (vfmt == 0u || tex.width == 0u || tex.height == 0u) return 0u;
    const uint32_t swz_p = (static_cast<uint32_t>(tex.swizzle[0]) & 7u) |
                           ((static_cast<uint32_t>(tex.swizzle[1]) & 7u) << 3) |
                           ((static_cast<uint32_t>(tex.swizzle[2]) & 7u) << 6) |
                           ((static_cast<uint32_t>(tex.swizzle[3]) & 7u) << 9);
    PipeTexEntry* entry = nullptr;
    for (PipeTexEntry& e : vp().tex_cache) {
        if (e.vram == tex.mem.vram && e.width == tex.width && e.height == tex.height &&
            e.depth == tex.depth && e.levels == tex.levels && e.fmt == tex.fmt &&
            e.target == tex.target && e.swz_packed == swz_p) {
            entry = &e;
            break;
        }
    }
    if (!entry) {
        submit_cb(dev);
        const uint32_t res_id = alloc_res_id(dev);
        const uint32_t sview_id = alloc_obj_id(dev);
        const uint32_t vtgt = map_tex_target(tex.target);
        const uint32_t is_3d = (tex.target == abi::PipeTexTarget::k3D);
        const uint32_t d = is_3d ? tex.depth : 1u;
        const uint32_t arr = is_3d ? 1u : tex.depth;
        const uint32_t last_lvl = (tex.levels > 0u) ? (tex.levels - 1u) : 0u;
        if (!create_res_3d(dev, res_id, vtgt, vfmt, kBindSamplerView,
                           tex.width, tex.height, d, arr, last_lvl, 0u)) {
            return 0u;
        }
        cb_reserve(dev, 7u);
        cb_push(dev, cmd0(kCcmdCreateObject, kObjTypeSamplerView, 6u));
        cb_push(dev, sview_id);
        cb_push(dev, res_id);
        cb_push(dev, vfmt);
        cb_push(dev, 0u | (((arr > 0u ? arr - 1u : 0u) & 0xFFFFu) << 16)); // first_layer | last_layer<<16
        cb_push(dev, (tex.base_level & 0xFFu) | ((last_lvl & 0xFFu) << 8)); // first_level | last_level<<8
        cb_push(dev, swz_p);
        if (!submit_cb(dev)) return 0u;
        if (!vp().tex_cache.push(PipeTexEntry{tex.mem.vram, tex.mem.size, tex.width, tex.height,
                                              tex.depth, tex.levels, tex.fmt, tex.target,
                                              swz_p, res_id, sview_id, true})) {
            return 0u;
        }
        entry = &vp().tex_cache.back();
    }

    if (entry->dirty && dev->pixels) {
        const uint8_t* vram_base = reinterpret_cast<const uint8_t*>(const_cast<const uint32_t*>(dev->pixels));
        const FmtInfo& fi = fmt_info(tex.fmt);
        const uint32_t bpp = fi.bytes;
        const bool is_3d = (tex.target == abi::PipeTexTarget::k3D);
        for (uint32_t lvl = 0u; lvl < tex.levels; ++lvl) {
            const uint32_t lw = (tex.width >> lvl) ? (tex.width >> lvl) : 1u;
            const uint32_t lh = (tex.height >> lvl) ? (tex.height >> lvl) : 1u;
            const uint32_t layers = is_3d ? ((tex.depth >> lvl) ? (tex.depth >> lvl) : 1u) : tex.depth;
            const uint32_t row_bytes = lw * bpp;
            const uint32_t max_rows = (row_bytes > 0u && row_bytes <= 8192u) ? (8192u / row_bytes) : 1u;
            for (uint32_t layer = 0u; layer < layers; ++layer) {
                const uint64_t off = tex.mem.vram + linear_offset(tex, lvl, layer);
                if (off + static_cast<uint64_t>(row_bytes) * lh > dev->vram_bytes) continue;
                const uint8_t* src = vram_base + off;
                for (uint32_t y = 0u; y < lh; y += max_rows) {
                    const uint32_t rh = (y + max_rows <= lh) ? max_rows : (lh - y);
                    const uint32_t nbytes = row_bytes * rh;
                    const uint32_t dwords = (nbytes + 3u) / 4u;
                    cb_reserve(dev, 12u + dwords);
                    cb_push(dev, cmd0(kCcmdResourceInlineWrite, 0u, 11u + dwords));
                    cb_push(dev, entry->res_id);
                    cb_push(dev, lvl);
                    cb_push(dev, 0u); // usage
                    cb_push(dev, row_bytes);
                    cb_push(dev, 0u); // layer_stride
                    cb_push(dev, 0u); // x
                    cb_push(dev, y);  // y
                    cb_push(dev, layer); // z
                    cb_push(dev, lw);
                    cb_push(dev, rh);
                    cb_push(dev, 1u);
                    const uint8_t* p = src + static_cast<size_t>(y) * row_bytes;
                    cb_push_bytes(dev, p, nbytes);
                }
            }
        }
        entry->dirty = false;
    }
    return entry->sview_id;
}

bool invalidate_vram_range(uint64_t dst, uint64_t bytes) {
    const uint64_t end = dst + bytes;
    bool hit = false;
    for (PipeTexEntry& e : vp().tex_cache) {
        if (dst < e.vram + e.size && end > e.vram) { e.dirty = true; hit = true; }
    }
    for (PipeBufEntry& e : vp().buf_cache) {
        if (dst < e.vram + e.size && end > e.vram) { e.dirty = true; e.idx_bounds_valid = false; hit = true; }
    }
    return hit;
}

void emit_pipe_fb(FbDev* dev, const State& st, uint32_t& out_w, uint32_t& out_h) {
    uint32_t csurfs[kMaxTargets]{};
    uint32_t ncb = 0u;
    out_w = out_h = 0u;
    auto clip = [&](const Surface& s) { // the render area is what all targets have
        out_w = out_w && out_w < s.width ? out_w : s.width;
        out_h = out_h && out_h < s.height ? out_h : s.height;
    };
    for (uint32_t i = 0u; i < st.ncolor && i < kMaxTargets; ++i) {
        csurfs[i] = resolve_surface(dev, st.color[i], false);
        if (csurfs[i] != 0u) {
            clip(st.color[i]);
            ncb = i + 1u;
            if (csurfs[i] == kSurfFront) mark_front_back_dirty(dev, 0u);
            else if (csurfs[i] == kSurfBack) mark_front_back_dirty(dev, 1u);
        }
    }
    const uint32_t zsurf = st.zs.valid() ? resolve_surface(dev, st.zs, true) : 0u;
    if (zsurf != 0u) clip(st.zs);
    if (!out_w || !out_h) out_w = dev->width, out_h = dev->height;
    auto& s = vp();
    bool same = s.fb_valid && s.fb_ncb == ncb && s.fb_zsurf == zsurf;
    for (uint32_t i = 0u; same && i < ncb; ++i) same = s.fb_csurfs[i] == csurfs[i];
    if (same) return;
    cb_reserve(dev, 3u + ncb);
    cb_push(dev, cmd0(kCcmdSetFramebufferState, 0u, 2u + ncb));
    cb_push(dev, ncb);
    cb_push(dev, zsurf);
    for (uint32_t i = 0u; i < ncb; ++i) cb_push(dev, csurfs[i]);
    s.fb_valid = true;
    s.fb_ncb = ncb;
    s.fb_zsurf = zsurf;
    for (uint32_t i = 0u; i < ncb; ++i) s.fb_csurfs[i] = csurfs[i];
}

// --- FbDev::pipe_* hooks ---

void vgpu_pipe_caps(FbDev* /*self*/, abi::PipeCaps& caps) {
    caps.hw_level = static_cast<uint32_t>(abi::PipeLevel::kSm4);
    caps.level    = static_cast<uint32_t>(abi::PipeLevel::kSm4);
    caps.features = abi::kPipeFeatHw | abi::kPipeFeatVertexHw | abi::kPipeFeatFallback |
                    abi::kPipeFeatFlowControl | abi::kPipeFeatVsTexture | abi::kPipeFeatInteger |
                    abi::kPipeFeatNpot | abi::kPipeFeatTex3d | abi::kPipeFeatTexCube |
                    abi::kPipeFeatTexArray | abi::kPipeFeatInstancing | abi::kPipeFeatIndepBlend |
                    abi::kPipeFeatDepthClamp | abi::kPipeFeatShadow | abi::kPipeFeatTexCubeArray;
    caps.features2 |= abi::kPipeFeat2Tex3dTarget;
    caps.max_tex_size   = 4096u;
    caps.max_tex3d_size = 512u;
    caps.max_cube_size  = 4096u;
    caps.max_layers     = 256u;
    caps.max_fs_units   = 16u;
    caps.max_vs_units   = 16u;
    caps.max_targets    = kMaxTargets;
    caps.max_attribs    = kMaxAttribs;
    caps.max_varyings   = 16u;
    caps.max_cbuf_vec4s = 1024u;
    caps.max_vs_insts   = 4096u;
    caps.max_fs_insts   = 4096u;
    caps.max_temps      = 128u;
    caps.max_point_size = f32_bits(64.0f);
    caps.max_line_width = f32_bits(8.0f);
}

Shader* vgpu_pipe_shader_create(FbDev* self, const gpu::shader::Module& ir) {
    gpu::Vec<char> tgsi;
    if (!compile_ir_to_tgsi(ir, tgsi) || tgsi.size() < 4u || tgsi.size() > 11000u) return nullptr;
    auto* sh = static_cast<VirglShader*>(usr::malloc(sizeof(VirglShader)));
    if (!sh) return nullptr;
    *sh = VirglShader{};
    enter_pipe(self);
    sh->handle = alloc_obj_id(self);
    sh->stage  = (ir.stage == gpu::shader::Stage::kVertex) ? kPipeShaderVertex : kPipeShaderFrag;
    emit_create_shader_text(self, sh->handle, sh->stage, tgsi.data());
    return reinterpret_cast<Shader*>(sh);
}

void vgpu_pipe_shader_destroy(FbDev* self, Shader* s) {
    auto* sh = reinterpret_cast<VirglShader*>(s);
    if (!sh) return;
    enter_pipe(self);
    if (vp().vs_valid && vp().bound_vs == sh->handle) vp().vs_valid = false;
    if (vp().fs_valid && vp().bound_fs == sh->handle) vp().fs_valid = false;
    cb_reserve(self, 2u);
    cb_push(self, cmd0(kCcmdDestroyObject, kObjTypeShader, 1u));
    cb_push(self, sh->handle);
    usr::free(sh);
}

void emit_pipe_rs(FbDev* self, const uint32_t words[8]) {
    auto& s = vp();
    if (s.rs_valid && __builtin_memcmp(s.rs_words, words, 32) == 0) {
        if (!s.rs_bound) {
            cb_reserve(self, 2u);
            cb_push(self, cmd0(kCcmdBindObject, kObjTypeRasterizer, 1u));
            cb_push(self, kPipeObjRs);
            s.rs_bound = true;
        }
        return;
    }
    if (s.rs_valid) destroy_pipe_obj(self, kObjTypeRasterizer, kPipeObjRs);
    cb_reserve(self, 12u);
    cb_push(self, cmd0(kCcmdCreateObject, kObjTypeRasterizer, 9u));
    cb_push(self, kPipeObjRs);
    for (int i = 0; i < 8; ++i) cb_push(self, words[i]);
    cb_push(self, cmd0(kCcmdBindObject, kObjTypeRasterizer, 1u));
    cb_push(self, kPipeObjRs);
    __builtin_memcpy(s.rs_words, words, 32);
    s.rs_valid = s.rs_bound = true;
}

void emit_pipe_blend(FbDev* self, uint32_t s0, const uint32_t rt_words[8]) {
    auto& s = vp();
    if (s.blend_valid && s.blend_s0 == s0 && __builtin_memcmp(s.blend_rt, rt_words, 32) == 0) {
        if (!s.blend_bound) {
            cb_reserve(self, 2u);
            cb_push(self, cmd0(kCcmdBindObject, kObjTypeBlend, 1u));
            cb_push(self, kPipeObjBlend);
            s.blend_bound = true;
        }
        return;
    }
    if (s.blend_valid) destroy_pipe_obj(self, kObjTypeBlend, kPipeObjBlend);
    cb_reserve(self, 14u);
    cb_push(self, cmd0(kCcmdCreateObject, kObjTypeBlend, 11u));
    cb_push(self, kPipeObjBlend);
    cb_push(self, s0);
    cb_push(self, 0u);
    for (int i = 0; i < 8; ++i) cb_push(self, rt_words[i]);
    cb_push(self, cmd0(kCcmdBindObject, kObjTypeBlend, 1u));
    cb_push(self, kPipeObjBlend);
    s.blend_s0 = s0;
    __builtin_memcpy(s.blend_rt, rt_words, 32);
    s.blend_valid = s.blend_bound = true;
}

void emit_pipe_scissor(FbDev* self, const State& st, uint32_t fb_w, uint32_t fb_h) {
    const uint32_t x0 = (st.scissor.x < fb_w) ? st.scissor.x : fb_w;
    const uint32_t y0 = (st.scissor.y < fb_h) ? st.scissor.y : fb_h;
    const uint32_t x1 = (st.scissor.x + st.scissor.w <= fb_w) ? (st.scissor.x + st.scissor.w) : fb_w;
    const uint32_t y1 = (st.scissor.y + st.scissor.h <= fb_h) ? (st.scissor.y + st.scissor.h) : fb_h;
    const uint32_t fy0 = fb_h - y1;
    const uint32_t fy1 = fb_h - y0;
    const uint32_t w0 = (x0 & 0xFFFFu) | ((fy0 & 0xFFFFu) << 16);
    const uint32_t w1 = (x1 & 0xFFFFu) | ((fy1 & 0xFFFFu) << 16);
    auto& s = vp();
    if (s.scissor_valid && s.scissor_words[0] == w0 && s.scissor_words[1] == w1) return;
    cb_reserve(self, 4u);
    cb_push(self, cmd0(kCcmdSetScissorState, 0u, 3u));
    cb_push(self, 0u);
    cb_push(self, w0);
    cb_push(self, w1);
    s.scissor_words[0] = w0;
    s.scissor_words[1] = w1;
    s.scissor_valid = true;
}

bool vgpu_pipe_clear(FbDev* self, State& st, const Clear& clear) {
    enter_pipe(self);
    uint32_t fb_w = self->width, fb_h = self->height;
    emit_pipe_fb(self, st, fb_w, fb_h);

    uint32_t bufs = 0u;
    if ((clear.mask & abi::kPipeClearColor) != 0u && st.ncolor > 0u) bufs |= kPipeClearColor0;
    if ((clear.mask & abi::kPipeClearDepth) != 0u && st.zs.valid())  bufs |= kPipeClearDepth;
    if ((clear.mask & abi::kPipeClearStencil) != 0u && st.zs.valid()) bufs |= kPipeClearStencil;
    if (bufs == 0u) return true;

    const uint32_t rs_w[8] = {
        (1u << 1) | (st.scissor_en ? (1u << 14) : 0u) | (1u << 29) | (1u << 30),
        f32_bits(1.0f), 0u, 0u, f32_bits(1.0f), 0u, 0u, 0u,
    };
    emit_pipe_rs(self, rs_w);
    if (st.scissor_en) emit_pipe_scissor(self, st, fb_w, fb_h);

    if ((clear.mask & abi::kPipeClearNoMasks) != 0u) {
        const uint32_t rt_w[8] = {0xFu << 27, 0u, 0u, 0u, 0u, 0u, 0u, 0u};
        emit_pipe_blend(self, 0u, rt_w);
    }

    union { double dv; uint32_t u[2]; } dp;
    dp.dv = static_cast<double>(clear.depth);
    cb_reserve(self, 9u);
    cb_push(self, cmd0(kCcmdClear, 0u, 8u));
    cb_push(self, bufs);
    cb_push(self, f32_bits(clear.color[0]));
    cb_push(self, f32_bits(clear.color[1]));
    cb_push(self, f32_bits(clear.color[2]));
    cb_push(self, f32_bits(clear.color[3]));
    cb_push(self, dp.u[0]);
    cb_push(self, dp.u[1]);
    cb_push(self, static_cast<uint32_t>(clear.stencil));
    return true;
}

bool vgpu_pipe_draw(FbDev* self, State& st, const Draw& d) {
    auto* vs = reinterpret_cast<VirglShader*>(st.vs);
    auto* fs = reinterpret_cast<VirglShader*>(st.fs);
    if (!vs || !st.vs_ir || !self->pixels) return false;

    enter_pipe(self);

    // 1. Framebuffer (dirty-checked)
    uint32_t fb_w = self->width, fb_h = self->height;
    emit_pipe_fb(self, st, fb_w, fb_h);

    // 2. Blend state + blend color (dirty-checked)
    const uint32_t blend_s0 = (st.ncolor > 1u) ? (1u << 0) : 0u;
    uint32_t blend_rt[8];
    for (uint32_t i = 0u; i < 8u; ++i) {
        const Blend& b = st.blend[(i < st.ncolor) ? i : 0u];
        blend_rt[i] = (b.enable ? 1u : 0u) |
                      ((static_cast<uint32_t>(b.eq_rgb) & 7u) << 1) |
                      ((map_blend_factor(b.src_rgb) & 0x1Fu) << 4) |
                      ((map_blend_factor(b.dst_rgb) & 0x1Fu) << 9) |
                      ((static_cast<uint32_t>(b.eq_a) & 7u) << 14) |
                      ((map_blend_factor(b.src_a) & 0x1Fu) << 17) |
                      ((map_blend_factor(b.dst_a) & 0x1Fu) << 22) |
                      ((static_cast<uint32_t>(b.color_mask) & 0xFu) << 27);
    }
    emit_pipe_blend(self, blend_s0, blend_rt);

    uint32_t bcol[4];
    for (int i = 0; i < 4; ++i) bcol[i] = f32_bits(st.blend_color[i]);
    if (!vp().blend_col_valid || __builtin_memcmp(vp().blend_col, bcol, 16) != 0) {
        cb_reserve(self, 5u);
        cb_push(self, cmd0(kCcmdSetBlendColor, 0u, 4u));
        for (int i = 0; i < 4; ++i) cb_push(self, bcol[i]);
        __builtin_memcpy(vp().blend_col, bcol, 16);
        vp().blend_col_valid = true;
    }

    // 3. Depth-stencil state + stencil ref (dirty-checked)
    const bool has_zs = st.zs.valid();
    uint32_t dsa_s0 = 0u, dsa_s1 = 0u, dsa_s2 = 0u;
    if (has_zs && st.ds.depth_test) {
        dsa_s0 = 1u | (st.ds.depth_write ? 2u : 0u) |
                 ((static_cast<uint32_t>(st.ds.depth_func) & 7u) << 2);
    }
    if (has_zs && st.ds.stencil) {
        auto pack_st = [](const Stencil& s) -> uint32_t {
            return 1u |
                   ((static_cast<uint32_t>(s.func) & 7u) << 1) |
                   (map_stencil_op(s.fail) << 4) |
                   (map_stencil_op(s.zpass) << 7) |
                   (map_stencil_op(s.zfail) << 10) |
                   (static_cast<uint32_t>(s.mask) << 13) |
                   (static_cast<uint32_t>(s.writemask) << 21);
        };
        dsa_s1 = pack_st(st.ds.front);
        dsa_s2 = pack_st(st.ds.back);
    }
    if (!vp().dsa_valid || vp().dsa_s0 != dsa_s0 || vp().dsa_s1 != dsa_s1 || vp().dsa_s2 != dsa_s2) {
        if (vp().dsa_valid) destroy_pipe_obj(self, kObjTypeDsa, kPipeObjDsa);
        cb_reserve(self, 10u);
        cb_push(self, cmd0(kCcmdCreateObject, kObjTypeDsa, 5u));
        cb_push(self, kPipeObjDsa);
        cb_push(self, dsa_s0);
        cb_push(self, dsa_s1);
        cb_push(self, dsa_s2);
        cb_push(self, 0u);
        cb_push(self, cmd0(kCcmdBindObject, kObjTypeDsa, 1u));
        cb_push(self, kPipeObjDsa);
        vp().dsa_s0 = dsa_s0; vp().dsa_s1 = dsa_s1; vp().dsa_s2 = dsa_s2;
        vp().dsa_valid = vp().dsa_bound = true;
    } else if (!vp().dsa_bound) {
        cb_reserve(self, 2u);
        cb_push(self, cmd0(kCcmdBindObject, kObjTypeDsa, 1u));
        cb_push(self, kPipeObjDsa);
        vp().dsa_bound = true;
    }

    if (has_zs && st.ds.stencil) {
        const uint32_t sref = static_cast<uint32_t>(st.ds.front.ref) |
                              (static_cast<uint32_t>(st.ds.back.ref) << 8);
        if (!vp().st_ref_valid || vp().st_ref != sref) {
            cb_reserve(self, 2u);
            cb_push(self, cmd0(kCcmdSetStencilRef, 0u, 1u));
            cb_push(self, sref);
            vp().st_ref = sref;
            vp().st_ref_valid = true;
        }
    }

    // 4. Rasterizer + Viewport + Scissor (dirty-checked)
    const uint32_t rf = st.rs.flags;
    const bool halfz = (rf & abi::kPipeRsClipHalfZ) != 0u;
    const uint32_t rs_s0 = ((rf & abi::kPipeRsDepthClamp) ? 0u : (1u << 1)) |
                           (halfz ? (1u << 2) : 0u) |
                           ((rf & abi::kPipeRsFlatFirst) ? (1u << 4) : 0u) |
                           ((rf & abi::kPipeRsPointSprite) ? (1u << 7) : 0u) |
                           ((static_cast<uint32_t>(st.rs.cull) & 3u) << 8) |
                           ((static_cast<uint32_t>(st.rs.poly_front) & 3u) << 10) |
                           ((static_cast<uint32_t>(st.rs.poly_back) & 3u) << 12) |
                           (st.scissor_en ? (1u << 14) : 0u) |
                           ((rf & abi::kPipeRsFrontCcw) ? (1u << 15) : 0u) |
                           ((rf & abi::kPipeRsOffsetLine) ? (1u << 18) : 0u) |
                           ((rf & abi::kPipeRsOffsetPoint) ? (1u << 19) : 0u) |
                           ((rf & abi::kPipeRsOffsetFill) ? (1u << 20) : 0u) |
                           ((rf & abi::kPipeRsProgPointSize) ? (1u << 24) : 0u) |
                           (1u << 29) | (1u << 30);
    const uint32_t rs_w[8] = {
        rs_s0, f32_bits(st.rs.point_size), 0u, st.rs.clip_mask & 0xFFu,
        f32_bits(st.rs.line_width), f32_bits(st.rs.offset_units),
        f32_bits(st.rs.offset_factor), f32_bits(st.rs.offset_clamp),
    };
    emit_pipe_rs(self, rs_w);

    const float sx = st.vp.w * 0.5f;
    const float tx = st.vp.x + sx;
    const float sy = -st.vp.h * 0.5f;
    const float ty = static_cast<float>(fb_h) - (st.vp.y + st.vp.h * 0.5f);
    const float sz = halfz ? (st.vp.zfar - st.vp.znear) : ((st.vp.zfar - st.vp.znear) * 0.5f);
    const float tz = halfz ? st.vp.znear : ((st.vp.zfar + st.vp.znear) * 0.5f);
    const uint32_t vp_w[6] = {f32_bits(sx), f32_bits(sy), f32_bits(sz), f32_bits(tx), f32_bits(ty), f32_bits(tz)};
    if (!vp().vp_valid || __builtin_memcmp(vp().vp_words, vp_w, 24) != 0) {
        cb_reserve(self, 8u);
        cb_push(self, cmd0(kCcmdSetViewportState, 0u, 7u));
        cb_push(self, 0u);
        for (int i = 0; i < 6; ++i) cb_push(self, vp_w[i]);
        __builtin_memcpy(vp().vp_words, vp_w, 24);
        vp().vp_valid = true;
    }

    if (st.scissor_en) emit_pipe_scissor(self, st, fb_w, fb_h);

    // 5. Bind VS + FS shaders (dirty-checked)
    const uint32_t fs_h = fs ? fs->handle : 0u;
    if (!vp().vs_valid || vp().bound_vs != vs->handle) {
        cb_reserve(self, 3u);
        cb_push(self, cmd0(kCcmdBindShader, 0u, 2u));
        cb_push(self, vs->handle);
        cb_push(self, kPipeShaderVertex);
        vp().bound_vs = vs->handle;
        vp().vs_valid = true;
    }
    if (!vp().fs_valid || vp().bound_fs != fs_h) {
        cb_reserve(self, 3u);
        cb_push(self, cmd0(kCcmdBindShader, 0u, 2u));
        cb_push(self, fs_h);
        cb_push(self, kPipeShaderFrag);
        vp().bound_fs = fs_h;
        vp().fs_valid = true;
    }

    // 6. Constant buffers (inline VIRGL_CCMD_SET_CONSTANT_BUFFER with memcpy)
    const uint8_t* vram_base = reinterpret_cast<const uint8_t*>(const_cast<const uint32_t*>(self->pixels));
    for (uint32_t s = 0u; s < kGfxStages; ++s) {
        const gpu::shader::Module* mod = (s == 0u) ? st.vs_ir : st.fs_ir;
        if (!mod) continue;
        for (const gpu::shader::ConstBuf& cdecl : mod->cbufs) {
            if (cdecl.binding >= kMaxCbufs) continue;
            const CBuf& cb = st.cb[s][cdecl.binding];
            if (cb.bytes == 0u) continue;
            const uint8_t* src = cb.cpu ? cb.cpu : ((cb.mem.vram + cb.bytes <= self->vram_bytes) ? (vram_base + cb.mem.vram) : nullptr);
            if (!src) continue;
            const uint32_t dwords = (cb.bytes + 3u) / 4u;
            if (dwords > 2048u) continue;
            cb_reserve(self, 3u + dwords);
            cb_push(self, cmd0(kCcmdSetConstantBuffer, 0u, 2u + dwords));
            cb_push(self, (s == 0u) ? kPipeShaderVertex : kPipeShaderFrag);
            cb_push(self, cdecl.binding);
            cb_push_bytes(self, src, cb.bytes);
        }
    }

    // 7. Textures & Samplers (dirty-checked SamplerState creation)
    for (uint32_t s = 0u; s < kGfxStages; ++s) {
        const gpu::shader::Module* mod = (s == 0u) ? st.vs_ir : st.fs_ir;
        if (!mod || mod->samplers.empty()) continue;
        uint32_t max_u = 0u;
        for (const gpu::shader::Sampler& sm : mod->samplers) {
            if (sm.unit < kMaxUnits && sm.unit + 1u > max_u) max_u = sm.unit + 1u;
        }
        if (max_u == 0u) continue;
        uint32_t sviews[kMaxUnits]{};
        uint32_t samps[kMaxUnits]{};
        for (uint32_t u = 0u; u < max_u; ++u) {
            const TexBinding& tb = st.tex[s][u];
            if (!tb.bound()) continue;
            sviews[u] = resolve_texture_sview(self, tb.tex);
            const uint32_t sh = kPipeObjSampBase + u;
            const Sampler& sp = tb.samp;
            const uint32_t ss0 = (map_wrap(sp.wrap[0]) << 0) |
                                 (map_wrap(sp.wrap[1]) << 3) |
                                 (map_wrap(sp.wrap[2]) << 6) |
                                 ((sp.min == abi::PipeFilter::kLinear ? 1u : 0u) << 9) |
                                 (map_mip_filter(sp.mip) << 11) |
                                 ((sp.mag == abi::PipeFilter::kLinear ? 1u : 0u) << 13) |
                                 ((sp.compare != abi::kPipeNone ? 1u : 0u) << 15) |
                                 (((sp.compare != abi::kPipeNone ? sp.compare : 0u) & 7u) << 16);
            const uint32_t sw[8] = {
                ss0, f32_bits(sp.lod_bias), f32_bits(sp.min_lod), f32_bits(sp.max_lod),
                f32_bits(sp.border[0]), f32_bits(sp.border[1]), f32_bits(sp.border[2]), f32_bits(sp.border[3]),
            };
            if (!vp().samp_valid[u] || __builtin_memcmp(vp().samp_words[u], sw, 32) != 0) {
                if (vp().samp_valid[u]) destroy_pipe_obj(self, kObjTypeSamplerState, sh, false);
                cb_reserve(self, 10u);
                cb_push(self, cmd0(kCcmdCreateObject, kObjTypeSamplerState, 9u));
                cb_push(self, sh);
                for (int i = 0; i < 8; ++i) cb_push(self, sw[i]);
                __builtin_memcpy(vp().samp_words[u], sw, 32);
                vp().samp_valid[u] = true;
            }
            samps[u] = sh;
        }
        const uint32_t pstage = (s == 0u) ? kPipeShaderVertex : kPipeShaderFrag;
        cb_reserve(self, 3u + max_u);
        cb_push(self, cmd0(kCcmdSetSamplerViews, 0u, 2u + max_u));
        cb_push(self, pstage);
        cb_push(self, 0u);
        for (uint32_t u = 0u; u < max_u; ++u) cb_push(self, sviews[u]);

        cb_reserve(self, 3u + max_u);
        cb_push(self, cmd0(kCcmdBindSamplerStates, 0u, 2u + max_u));
        cb_push(self, pstage);
        cb_push(self, 0u);
        for (uint32_t u = 0u; u < max_u; ++u) cb_push(self, samps[u]);
    }

    // 8. Index buffer (cached static IBO resource + cached min/max bounds)
    uint32_t min_idx = 0u, max_idx = (d.first + d.count > 0u) ? (d.first + d.count - 1u) : 0u;
    if (d.indexed) {
        const uint32_t ib_bytes = st.ib.index_bytes;
        if (ib_bytes == 0u || d.first > UINT32_MAX - d.count) return false;
        const uint64_t need_ib64 = static_cast<uint64_t>(d.first + d.count) * ib_bytes;
        if (need_ib64 > UINT32_MAX || need_ib64 > st.ib.mem.size ||
            st.ib.mem.vram > self->vram_bytes || st.ib.mem.size > self->vram_bytes - st.ib.mem.vram) {
            return false;
        }
        const uint32_t need_ib = static_cast<uint32_t>(need_ib64);
        const uint32_t ib_total = static_cast<uint32_t>(st.ib.mem.size);
        PipeBufEntry* ib_ent = resolve_cached_buf(self, st.ib.mem.vram, ib_total, kBindIndexBuffer, vram_base);
        uint32_t ib_res = 0u;
        if (ib_ent) {
            ib_res = ib_ent->res_id;
            if (ib_ent->idx_bounds_valid && ib_ent->idx_bytes == ib_bytes &&
                ib_ent->idx_first == d.first && ib_ent->idx_count == d.count) {
                min_idx = ib_ent->min_idx;
                max_idx = ib_ent->max_idx;
            } else {
                const uint8_t* ib_src = vram_base + st.ib.mem.vram;
                min_idx = 0xFFFFFFFFu;
                max_idx = 0u;
                for (uint32_t i = 0u; i < d.count; ++i) {
                    const uint32_t off = (d.first + i) * ib_bytes;
                    uint32_t idx = 0u;
                    if (ib_bytes == 1u) idx = ib_src[off];
                    else if (ib_bytes == 2u) idx = abi::rd_le16(ib_src + off);
                    else idx = abi::rd_le32(ib_src + off);
                    if (st.ib.restart && idx == st.ib.restart_index) continue;
                    if (idx < min_idx) min_idx = idx;
                    if (idx > max_idx) max_idx = idx;
                }
                if (min_idx == 0xFFFFFFFFu) { min_idx = 0u; max_idx = 0u; }
                ib_ent->idx_bytes = ib_bytes;
                ib_ent->idx_first = d.first;
                ib_ent->idx_count = d.count;
                ib_ent->min_idx = min_idx;
                ib_ent->max_idx = max_idx;
                ib_ent->idx_bounds_valid = true;
            }
        } else {
            if (!ensure_dyn_buf(self, vp().ib_res, kBindIndexBuffer, vp().ib_cap, need_ib)) return false;
            const uint8_t* ib_src = vram_base + st.ib.mem.vram;
            min_idx = 0xFFFFFFFFu;
            max_idx = 0u;
            for (uint32_t i = 0u; i < d.count; ++i) {
                const uint32_t off = (d.first + i) * ib_bytes;
                uint32_t idx = 0u;
                if (ib_bytes == 1u) idx = ib_src[off];
                else if (ib_bytes == 2u) idx = abi::rd_le16(ib_src + off);
                else idx = abi::rd_le32(ib_src + off);
                if (st.ib.restart && idx == st.ib.restart_index) continue;
                if (idx < min_idx) min_idx = idx;
                if (idx > max_idx) max_idx = idx;
            }
            if (min_idx == 0xFFFFFFFFu) { min_idx = 0u; max_idx = 0u; }
            inline_write_buf(self, vp().ib_res, 0u, ib_src, need_ib);
            ib_res = vp().ib_res;
        }
        cb_reserve(self, 4u);
        cb_push(self, cmd0(kCcmdSetIndexBuffer, 0u, 3u));
        cb_push(self, ib_res);
        cb_push(self, ib_bytes);
        cb_push(self, 0u);
    }

    // 9. Vertex elements & vertex buffers (cached static VBOs + bump-allocated dynamic const-attrib buffer)
    struct VeDesc {
        uint32_t src_off;
        uint32_t divisor;
        uint32_t vb_idx;
        uint32_t fmt;
    };
    struct VbBind {
        uint32_t stride;
        uint32_t buf_off;
        uint32_t res_id;
        bool     is_const;
        uint32_t const_val[4];
    };
    VeDesc ves[kMaxAttribs]{};
    VbBind vbs[kMaxAttribs]{};
    uint32_t slot_to_vb[kMaxVertexBuffers];
    for (uint32_t i = 0u; i < kMaxVertexBuffers; ++i) slot_to_vb[i] = 0xFFFFFFFFu;
    uint32_t nve = 0u, nvb = 0u, const_bytes = 0u;

    for (const gpu::shader::Io& io : st.vs_ir->inputs) {
        if (io.sem == gpu::shader::Sem::kVertexId || io.sem == gpu::shader::Sem::kInstanceId) continue;
        if (nve >= kMaxAttribs) break;
        const uint8_t loc = io.index;
        const Attrib* found = nullptr;
        for (uint32_t a = 0u; a < st.nattrib; ++a) {
            if (st.attrib[a].location == loc) { found = &st.attrib[a]; break; }
        }
        if (found && found->slot < kMaxVertexBuffers && st.vb[found->slot].mem.size > 0u) {
            const VertexBuffer& vb = st.vb[found->slot];
            const uint32_t vfmt = map_virgl_fmt(found->fmt);
            if (vfmt == 0u) return false;
            uint32_t slot_idx = slot_to_vb[found->slot];
            if (slot_idx == 0xFFFFFFFFu) {
                const uint32_t slice_bytes = static_cast<uint32_t>(vb.mem.size);
                if (vb.mem.vram + slice_bytes > self->vram_bytes) return false;
                PipeBufEntry* ent = resolve_cached_buf(self, vb.mem.vram, slice_bytes, kBindVertexBuffer, vram_base);
                if (!ent) return false;
                slot_idx = nvb++;
                slot_to_vb[found->slot] = slot_idx;
                vbs[slot_idx] = VbBind{vb.stride, 0u, ent->res_id, false, {}};
            }
            ves[nve++] = VeDesc{found->offset, vb.divisor, slot_idx, vfmt};
        } else {
            // Constant vertex attribute (e.g. glColor4f) -> stride=0 16-byte slice in bump-allocated vb_res
            const uint32_t slot_idx = nvb++;
            VbBind sl{0u, const_bytes, 0u, true, {0u, 0u, 0u, f32_bits(1.0f)}};
            if (loc < kMaxAttribs) {
                for (int c = 0; c < 4; ++c) sl.const_val[c] = st.attrib_value[loc][c];
            }
            vbs[slot_idx] = sl;
            const_bytes += 16u;
            ves[nve++] = VeDesc{0u, 0u, slot_idx, 31u /*R32G32B32A32_FLOAT*/};
        }
    }

    if (const_bytes > 0u) {
        if (!ensure_dyn_buf(self, vp().vb_res, kBindVertexBuffer, vp().vb_cap, const_bytes)) return false;
        if (vp().vb_pos + const_bytes > vp().vb_cap) {
            submit_cb(self);
            vp().vb_pos = 0u;
        }
        const uint32_t base_off = vp().vb_pos;
        vp().vb_pos += const_bytes;
        for (uint32_t i = 0u; i < nvb; ++i) {
            if (vbs[i].is_const) {
                vbs[i].buf_off += base_off;
                vbs[i].res_id = vp().vb_res;
                inline_write_buf(self, vp().vb_res, vbs[i].buf_off,
                                 reinterpret_cast<const uint8_t*>(vbs[i].const_val), 16u);
            }
        }
    }

    uint32_t ve_w[kMaxAttribs * 4u];
    for (uint32_t i = 0u; i < nve; ++i) {
        ve_w[i * 4u + 0u] = ves[i].src_off;
        ve_w[i * 4u + 1u] = ves[i].divisor;
        ve_w[i * 4u + 2u] = ves[i].vb_idx;
        ve_w[i * 4u + 3u] = ves[i].fmt;
    }
    if (!vp().ve_valid || vp().ve_n != nve || (nve > 0u && __builtin_memcmp(vp().ve_words, ve_w, nve * 16u) != 0)) {
        if (vp().ve_valid) destroy_pipe_obj(self, kObjTypeVertexElements, kPipeObjVe);
        cb_reserve(self, 4u + nve * 4u);
        cb_push(self, cmd0(kCcmdCreateObject, kObjTypeVertexElements, 1u + nve * 4u));
        cb_push(self, kPipeObjVe);
        for (uint32_t i = 0u; i < nve * 4u; ++i) cb_push(self, ve_w[i]);
        cb_push(self, cmd0(kCcmdBindObject, kObjTypeVertexElements, 1u));
        cb_push(self, kPipeObjVe);
        vp().ve_n = nve;
        if (nve > 0u) __builtin_memcpy(vp().ve_words, ve_w, nve * 16u);
        vp().ve_valid = vp().ve_bound = true;
    } else if (!vp().ve_bound) {
        cb_reserve(self, 2u);
        cb_push(self, cmd0(kCcmdBindObject, kObjTypeVertexElements, 1u));
        cb_push(self, kPipeObjVe);
        vp().ve_bound = true;
    }

    if (nvb > 0u) {
        cb_reserve(self, 1u + nvb * 3u);
        cb_push(self, cmd0(kCcmdSetVertexBuffers, 0u, nvb * 3u));
        for (uint32_t i = 0u; i < nvb; ++i) {
            cb_push(self, vbs[i].stride);
            cb_push(self, vbs[i].buf_off);
            cb_push(self, vbs[i].res_id);
        }
    }

    // 10. Draw! (batched in d->cb[] — no synchronous per-draw submit)
    cb_reserve(self, 13u);
    cb_push(self, cmd0(kCcmdDrawVbo, 0u, 12u));
    cb_push(self, d.first);
    cb_push(self, d.count);
    cb_push(self, static_cast<uint32_t>(d.prim));
    cb_push(self, d.indexed ? 1u : 0u);
    cb_push(self, d.instances);
    cb_push(self, static_cast<uint32_t>(d.base_vertex));
    cb_push(self, d.base_instance);
    cb_push(self, (d.indexed && st.ib.restart) ? 1u : 0u);
    cb_push(self, st.ib.restart_index);
    cb_push(self, min_idx);
    cb_push(self, max_idx);
    cb_push(self, 0u); // count_from_so
    return true;
}

bool vgpu_pipe_write(FbDev* self, uint64_t dst, const void* data, uint32_t bytes) {
    if (!self->pixels || !data || dst + bytes > self->vram_bytes) return false;
    if (invalidate_vram_range(dst, bytes) && self->hw_wait_idle) self->hw_wait_idle(self);
    auto* d = reinterpret_cast<uint8_t*>(const_cast<uint32_t*>(self->pixels)) + dst;
    __builtin_memcpy(d, data, bytes);
    return true;
}

void vgpu_pipe_cpu_wrote(FbDev*, uint64_t off, uint64_t bytes) {
    invalidate_vram_range(off, bytes);
}

bool vgpu_pipe_copy(FbDev* self, uint64_t dst, uint64_t src, uint64_t bytes) {
    if (!self->pixels || dst + bytes > self->vram_bytes || src + bytes > self->vram_bytes) return false;
    if (invalidate_vram_range(dst, bytes) && self->hw_wait_idle) self->hw_wait_idle(self);
    auto* base = reinterpret_cast<uint8_t*>(const_cast<uint32_t*>(self->pixels));
    __builtin_memmove(base + dst, base + src, static_cast<size_t>(bytes));
    return true;
}

bool resolve_blit_res(FbDev* dev, const Surface& s, bool is_dst, uint32_t& out_res, uint32_t& out_fmt) {
    if (!s.valid() || s.width == 0u || s.height == 0u) return false;
    if (s.width == dev->width && s.height == dev->height && s.level == 0u && s.layer == 0u) {
        out_res = (s.mem.vram == 0u) ? kResFront : kResBack;
        out_fmt = 2u; // VIRGL_FORMAT_B8G8R8X8_UNORM
        if (is_dst) mark_front_back_dirty(dev, (out_res == kResBack) ? 1u : 0u);
        return true;
    }
    for (const PipeRtEntry& e : vp().rt_cache) {
        if (e.vram == s.mem.vram && e.width == s.width && e.height == s.height && e.fmt == s.fmt) {
            out_res = e.res_id;
            out_fmt = map_virgl_fmt(e.fmt);
            return out_fmt != 0u;
        }
    }
    const uint32_t vfmt = map_virgl_fmt(s.fmt);
    if (vfmt == 0u) return false;
    if (is_dst) {
        if (resolve_surface(dev, s, false) == 0u) return false;
        for (const PipeRtEntry& e : vp().rt_cache) {
            if (e.vram == s.mem.vram && e.width == s.width && e.height == s.height && e.fmt == s.fmt) {
                out_res = e.res_id;
                out_fmt = vfmt;
                return true;
            }
        }
        return false;
    }
    // Source surface not in rt_cache -> upload via tex_cache so CPU-written images can be blitted.
    Texture t{};
    t.mem    = s.mem;
    t.fmt    = s.fmt;
    t.target = abi::PipeTexTarget::k2D;
    t.width  = s.width;
    t.height = s.height;
    t.depth  = 1u;
    t.levels = 1u;
    if (resolve_texture_sview(dev, t) == 0u) return false;
    for (const PipeTexEntry& e : vp().tex_cache) {
        if (e.vram == s.mem.vram && e.width == s.width && e.height == s.height && e.fmt == s.fmt) {
            out_res = e.res_id;
            out_fmt = vfmt;
            return true;
        }
    }
    return false;
}

bool vgpu_pipe_blit(FbDev* self, const Surface& dst, const Rect& dr,
                    const Surface& src, const Rect& sr, abi::PipeFilter filter, bool mirror_x, bool mirror_y) {
    if (mirror_x || mirror_y) return false;
    if (dr.w == 0u || dr.h == 0u || sr.w == 0u || sr.h == 0u) return true;
    enter_pipe(self);
    uint32_t dst_res = 0u, dst_fmt = 0u, src_res = 0u, src_fmt = 0u;
    if (!resolve_blit_res(self, dst, true, dst_res, dst_fmt) ||
        !resolve_blit_res(self, src, false, src_res, src_fmt)) {
        return false;
    }
    const uint32_t vflt = (filter == abi::PipeFilter::kLinear) ? 1u : 0u;
    const bool overlap = (dst_res == src_res) &&
                         (dr.x < sr.x + sr.w) && (sr.x < dr.x + dr.w) &&
                         (dr.y < sr.y + sr.h) && (sr.y < dr.y + dr.h);
    if (overlap) {
        auto& s = vp();
        if (!s.blit_tmp_res || s.blit_tmp_w < dr.w || s.blit_tmp_h < dr.h || s.blit_tmp_fmt != dst_fmt) {
            submit_cb(self);
            if (s.blit_tmp_res) destroy_res_3d(self, s.blit_tmp_res);
            const uint32_t nw = dr.w > s.blit_tmp_w ? dr.w : s.blit_tmp_w;
            const uint32_t nh = dr.h > s.blit_tmp_h ? dr.h : s.blit_tmp_h;
            const uint32_t tmp_res = alloc_res_id(self);
            if (!create_res_3d(self, tmp_res, kPipeTexture2d, dst_fmt,
                               kBindRenderTarget | kBindSamplerView, nw, nh, 1u, 1u, 0u, kVgpuResFlagY0Top)) {
                s.blit_tmp_res = 0u;
                return false;
            }
            s.blit_tmp_res = tmp_res;
            s.blit_tmp_w = nw;
            s.blit_tmp_h = nh;
            s.blit_tmp_fmt = dst_fmt;
        }
        emit_blit(self, s.blit_tmp_res, 0u, dst_fmt, 0u, 0u, 0u, dr.w, dr.h,
                  src_res, 0u, src_fmt, sr.x, sr.y, 0u, sr.w, sr.h, 0xFu, vflt);
        emit_blit(self, dst_res, 0u, dst_fmt, dr.x, dr.y, 0u, dr.w, dr.h,
                  s.blit_tmp_res, 0u, dst_fmt, 0u, 0u, 0u, dr.w, dr.h, 0xFu, 0u);
        return true;
    }
    emit_blit(self, dst_res, 0u, dst_fmt, dr.x, dr.y, 0u, dr.w, dr.h,
              src_res, 0u, src_fmt, sr.x, sr.y, 0u, sr.w, sr.h, 0xFu, vflt);
    return true;
}

} // namespace

void attach_pipe_hooks(FbDev* dev) {
    if (!g_vp_ptr) {
        g_vp_ptr = static_cast<VirglPipeState*>(usr::malloc(sizeof(VirglPipeState)));
        if (!g_vp_ptr) return;
        __builtin_memset(static_cast<void*>(g_vp_ptr), 0, sizeof(VirglPipeState));
    }
    dev->pipe_caps           = vgpu_pipe_caps;
    dev->pipe_shader_create  = vgpu_pipe_shader_create;
    dev->pipe_shader_destroy = vgpu_pipe_shader_destroy;
    dev->pipe_draw           = vgpu_pipe_draw;
    dev->pipe_clear          = vgpu_pipe_clear;
    dev->pipe_write          = vgpu_pipe_write;
    dev->pipe_copy           = vgpu_pipe_copy;
    dev->pipe_blit           = vgpu_pipe_blit;
    dev->pipe_2d_pitch       = 4u;
    dev->pipe_2d_host        = true;
    dev->pipe_cpu_wrote      = vgpu_pipe_cpu_wrote;
}

} // namespace fb::virgl
