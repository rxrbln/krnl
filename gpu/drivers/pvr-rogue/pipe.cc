// PowerVR Rogue BXE-4-32 gpu-srv hardware pipe backend: TQ_3D clears and
// host-addressed BOs with software fallback for unsupported state.
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/pvr-rogue/pipe.h"
#include "abi/endian.h"
#include "core/util/sw_pipe.h"
#include "drivers/fb_drv.h"
#include "drivers/pvr-rogue/rt.h"
#include "drivers/pvr-rogue/raster.h"

namespace {

namespace P = gpu::pipe;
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
    if (b.enable || b.logic || b.color_mask != 0xfu) return decline("blending or colour mask");
    if (st.ds.stencil) return decline("stencil test");
    if (st.ds.bounds) return decline("depth bounds");
    pvr::rogue::raster::Target tgt{gva, s.width, s.height, s.pitch,
                                   s.fmt == abi::PipeFmt::kB8G8R8A8Unorm};
    if (st.ds.depth_test) {
        uint64_t zgva = 0, zbytes = 0;
        pvr::rogue::raster::DepthFormat zfmt = pvr::rogue::raster::DepthFormat::kNone;
        if (!depth_surface_va(st.zs, zgva, zbytes, zfmt)) return decline("depth target layout or format");
        if (st.zs.width != s.width || st.zs.height != s.height) return decline("depth target size");
        tgt.depth_va = zgva;
        tgt.depth_width = st.zs.width;
        tgt.depth_height = st.zs.height;
        tgt.depth_pitch = st.zs.pitch;
        tgt.depth_fmt = zfmt;
        tgt.depth_test = true;
        tgt.depth_write = st.ds.depth_write;
        tgt.depth_func = static_cast<uint8_t>(st.ds.depth_func);
    }
    if (st.ms.min_shading > 0.0f) return decline("multisampling or min shading");
    const uint32_t nin = static_cast<uint32_t>(st.fs_ir->inputs.size());
    if (nin == 0u || nin > gpu::sw::kMaxRasterInputs) return decline("fragment shader inputs");
    for (const auto& io : st.fs_ir->inputs) {
        if (io.sem != gpu::shader::Sem::kGeneric && io.sem != gpu::shader::Sem::kColor &&
            io.sem != gpu::shader::Sem::kTexCoord && io.sem != gpu::shader::Sem::kFog)
            return decline("fragment shader inputs");
    }
    static gpu::sw::RasterBatch batch{};
    batch.input = 0u;
    batch.ninputs = nin;
    batch.limit = pvr::rogue::raster::kMaxVertices;
    if (!gpu::sw::prepare_triangles(st, d, batch)) return decline("vertex or primitive setup");
    if (batch.vertices.empty()) return Result::kSubmitted;
    if (batch.clip.x != 0u || batch.clip.y != 0u || batch.clip.w != s.width || batch.clip.h != s.height)
        return decline("scissor or clipping");
    const uint32_t nverts = static_cast<uint32_t>(batch.vertices.size());
    if ((nverts % 3u) != 0u || nverts > pvr::rogue::raster::kMaxVertices) return decline("vertex batch size");
    const float* extra = nin > 1u ? batch.extra.data() : nullptr;
    if (nin > 1u && (!extra || batch.extra.size() != size_t(nverts) * (nin - 1u) * 4u))
        return decline("varying or vertex range");
    if (!draw_vertices_supported(batch.vertices.data(), nverts, extra, nin)) return decline("varying or vertex range");
    pvr::rogue::usc::FragProgram frag{};
    if (!pvr::rogue::usc::compile_fragment(*st.fs_ir, frag, batch.perspective))
        return decline(frag.why ? frag.why : "fragment shader");
    if (frag.input_count != nin) return decline("fragment shader inputs");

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
    if (!(bits & (abi::kPipeClearColor | abi::kPipeClearDepth)))
        return decline("non-colour clear");
    if (bits & ~(abi::kPipeClearColor | abi::kPipeClearDepth)) return decline("depth/stencil clear bits");
    const bool nomask = (c.mask & abi::kPipeClearNoMasks) != 0u;
    if (bits & abi::kPipeClearColor) {
        if (!pvr::rogue::rt::ready()) return decline("runtime not ready");
        if (st.ncolor != 1u) return decline("multiple render targets");
        if (!clear_surface_supported(st, st.color[0])) return decline("clear target layout or format");
    }
    // Validate a depth clear before any side effects.  The RGB clear goes
    // through TQ_3D; depth is cleared through the host mapping of the BO.
    pvr::rogue::raster::DepthFormat zfmt = pvr::rogue::raster::DepthFormat::kNone;
    const P::Surface* zs = nullptr;
    uint32_t clipx = 0, clipy = 0, clipw = 0, cliph = 0;
    if (bits & abi::kPipeClearDepth) {
        const bool cd = st.ds.depth_write || nomask;
        if (cd) {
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
            if (z.width == 0u || z.height == 0u || z.pitch < z.width * bpp || (z.pitch % bpp) != 0u)
                return decline("depth clear layout");
            const uint64_t bytes = uint64_t{z.pitch} * z.height;
            uint64_t zgva = 0;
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
    }
    if (bits & abi::kPipeClearColor) {
        const P::Surface& s = st.color[0];
        uint8_t px[16]{};
        if (!gpu::sw::sw_pack_clear(s.fmt, c, px)) return decline("clear format pack");
        uint32_t word = 0;
        __builtin_memcpy(&word, px, sizeof(word));
        const uint64_t bytes = uint64_t{s.pitch} * s.height;
        uint64_t gva = 0;
        if (!pvr::rogue::rt::host_to_gpu(s.mem.vram, bytes, gva)) return decline("clear target mapping");
        if (!pvr::rogue::rt::submit_clear_rgba8(gva, s.width, s.height, s.pitch, word)) {
            self->pipe_reason = "TQ_3D clear failed";
            return Result::kFailed;
        }
    }
    if (zs) {
        const P::Surface& z = *zs;
        const float d = close_f(c.depth, c.depth) ? (c.depth < 0.0f ? 0.0f : c.depth > 1.0f ? 1.0f : c.depth) : 0.0f;
        uint8_t* const base = reinterpret_cast<uint8_t*>(static_cast<uintptr_t>(z.mem.vram));
        const uint32_t bpp = zfmt == pvr::rogue::raster::DepthFormat::kZ16Unorm ? 2u : 4u;
        uint32_t bits24 = 0;
        if (zfmt == pvr::rogue::raster::DepthFormat::kZ24Unorm || zfmt == pvr::rogue::raster::DepthFormat::kZ32Float) {
            const float dc = d <= 0.0f ? 0.0f : d >= 1.0f ? 1.0f : d;
            if (zfmt == pvr::rogue::raster::DepthFormat::kZ24Unorm)
                bits24 = static_cast<uint32_t>(static_cast<uint64_t>(dc * 16777215.0f + 0.5f)) & 0xffffffu;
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
                    w = (w & 0xff000000u) | bits24;
                    __builtin_memcpy(row + x * 4u, &w, 4u);
                }
            } else {
                for (uint32_t x = 0; x < clipw; ++x)
                    __builtin_memcpy(row + x * 4u, &bits24, 4u);
            }
        }
        const uint64_t bytes = uint64_t{z.pitch} * z.height;
        uint64_t zgva = 0;
        if (!pvr::rogue::rt::host_to_gpu(z.mem.vram, bytes, zgva) ||
            !pvr::rogue::rt::flush_gpu_range(zgva, bytes)) {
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
    display.sys_used           = 0;
    display.sys_max_addr       = uint64_t{1} << 40;
    display.sys_reach          = rt::sys_va_size();
    display.hw_3d_accel        = true;
    display.hw_info            = "pvr-rogue-raster";
}

} // namespace pvr::rogue
