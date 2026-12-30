// mali-400: mali_render
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "mali_internal.h"

namespace fb::mali {

VertexJob vertex{};
ColorClear color_clear{};
PpAux pp_aux{};

namespace {

struct Mali400Shader {
    pp::CompiledFragment compiled;
    bool in_use = false;
};

constexpr uint32_t kMaxPpShaders = 64u;
Mali400Shader g_pp_shaders[kMaxPpShaders]{};

const Mali400Shader* find_pp_shader(const P::Shader* ptr) {
    if (!ptr) return nullptr;
    for (uint32_t i = 0u; i < kMaxPpShaders; ++i) {
        if (g_pp_shaders[i].in_use && reinterpret_cast<const P::Shader*>(&g_pp_shaders[i]) == ptr) {
            return &g_pp_shaders[i];
        }
    }
    return nullptr;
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

inline uint8_t swz_byte(const uint8_t rgba[4], uint8_t sel) {
    switch (sel) {
    case abi::kPipeSwzR: return rgba[0];
    case abi::kPipeSwzG: return rgba[1];
    case abi::kPipeSwzB: return rgba[2];
    case abi::kPipeSwzA: return rgba[3];
    case abi::kPipeSwz0: return 0u;
    case abi::kPipeSwz1: return 255u;
    default:             return rgba[0];
    }
}

bool prepare_custom_pp(bool write_z) {
    if (!pp_aux.ensure(device)) return false;
    auto& m = *pp_aux.mem;
    const auto& fs = pass.fs;

    // 1. Upload compiled PP VLIW shader words
    __builtin_memcpy(m.shader, fs.program.words, fs.program.word_count * sizeof(uint32_t));

    // 2. Upload FP16 uniforms and pointer table
    const uint32_t uni_bytes = uint32_t(fs.uniform_vec4s) * 8u;
    if (uni_bytes) {
        for (uint32_t i = 0u; i < uint32_t(fs.uniform_vec4s) * 4u; ++i) {
            m.uniforms[i] = abi::cpu_to_le16(pass.fp16_uniforms[i]);
        }
        m.uniform_ptrs[0] = cpu_to_le32(pp_aux.va(m.uniforms));
    }

    // 3. Upload bound 2D textures & pack Texture Descriptors
    uint32_t tex_off = 0u;
    for (uint32_t i = 0u; i < pass.tex_count; ++i) {
        const auto& t = pass.tex[i];
        const auto& s = pass.samp[i];
        const uint32_t pitch = (t.width * 4u + 15u) & ~15u;
        const uint32_t bytes = pitch * t.height;
        tex_off = (tex_off + 255u) & ~255u;
        if (tex_off + bytes > PpAux::kTexMaxBytes) return false;

        const uint8_t* src_base = reinterpret_cast<const uint8_t*>(static_cast<uintptr_t>(t.mem.vram));
        const uint32_t src_pitch = P::linear_pitch(t, t.base_level);
        const uint64_t src_off = P::linear_offset(t, t.base_level, t.first_layer);
        const auto& fi = P::fmt_info(t.fmt);
        if (fi.compressed || !fi.bytes) return false;
        if (src_off + uint64_t(t.height - 1u) * src_pitch + uint64_t(t.width) * fi.bytes > t.mem.size) {
            return false;
        }

        uint8_t* dst = pp_aux.tex_data + tex_off;
        for (uint32_t y = 0u; y < t.height; ++y) {
            const uint8_t* srow = src_base + src_off + uint64_t(y) * src_pitch;
            uint8_t* drow = dst + uint64_t(y) * pitch;
            for (uint32_t x = 0u; x < t.width; ++x) {
                uint8_t raw[4]{};
                if (!unpack_texel_rgba8(t.fmt, srow + uint64_t(x) * fi.bytes, raw)) return false;
                for (uint32_t c = 0u; c < 4u; ++c) drow[x * 4u + c] = swz_byte(raw, t.swizzle[c]);
            }
        }

        pp::pack_texture_desc(m.tex_descs[i], PpAux::kTexDataVa + tex_off, t.width, t.height, pitch, s, true);
        m.tex_ptrs[i] = cpu_to_le32(pp_aux.va(m.tex_descs[i]));
        tex_off += bytes;
    }

    // 4. Pack per-vertex multi-varyings into PpAux::varyings
    const uint32_t vcount = static_cast<uint32_t>(pass.batch.vertices.size());
    const uint32_t nvars = fs.varying_count ? fs.varying_count : 1u;
    const uint32_t stride = nvars * 16u;
    for (uint32_t i = 0u; i < vcount; ++i) {
        const Vertex& v = pass.batch.vertices[i];
        uint8_t* dst = pp_aux.varyings + uint64_t(i) * stride;
        for (uint32_t k = 0u; k < 4u; ++k) abi::wr_le32(dst + k * 4u, bits(v.value[k]));
        for (uint32_t vi = 1u; vi < nvars; ++vi) {
            const float* ex = pass.batch.extra.data() + (i * (nvars - 1u) + (vi - 1u)) * 4u;
            for (uint32_t k = 0u; k < 4u; ++k) abi::wr_le32(dst + vi * 16u + k * 4u, bits(ex[k]));
        }
    }

    // 5. Pack 64-byte PP Render State Descriptor
    pp::RenderStateConfig rsc{};
    rsc.blend = pass.blend;
    for (unsigned k = 0; k < 4u; ++k) rsc.blend_color[k] = pass.blend_color[k];
    rsc.depth_func = pass.compare;
    rsc.depth_write = write_z;
    rsc.shader_va = pp_aux.va(m.shader);
    rsc.first_instr_words = fs.program.first_instr_words;
    rsc.varying_count = nvars;
    rsc.varyings_va = PpAux::kVaryingVa;
    rsc.uniform_ptrs_va = uni_bytes ? pp_aux.va(m.uniform_ptrs) : 0u;
    rsc.uniform_bytes = uni_bytes;
    rsc.tex_ptrs_va = pass.tex_count ? pp_aux.va(m.tex_ptrs) : 0u;
    rsc.sampler_count = pass.tex_count;
    rsc.uses_discard = fs.uses_discard;
    return pp::pack_render_state(rsc, m.custom_state);
}

} // namespace

P::Shader* pp_shader_create(FbDev*, const S::Module& ir) {
    if (ir.stage != S::Stage::kFragment) return nullptr;
    uint32_t slot = kMaxPpShaders;
    for (uint32_t i = 0u; i < kMaxPpShaders; ++i) {
        if (!g_pp_shaders[i].in_use) { slot = i; break; }
    }
    if (slot == kMaxPpShaders) return nullptr;
    if (!pp::compile_fragment(ir, g_pp_shaders[slot].compiled)) return nullptr;
    g_pp_shaders[slot].in_use = true;
    return reinterpret_cast<P::Shader*>(&g_pp_shaders[slot]);
}

void pp_shader_destroy(FbDev*, P::Shader* ptr) {
    if (!ptr) return;
    for (uint32_t i = 0u; i < kMaxPpShaders; ++i) {
        if (g_pp_shaders[i].in_use && reinterpret_cast<P::Shader*>(&g_pp_shaders[i]) == ptr) {
            g_pp_shaders[i].in_use = false;
            return;
        }
    }
}


// Host surfaces can be scanout memory or ordinary server allocations with
// no DMA page list. Only transfer the clipped draw region.
void transfer(const P::Surface& s, uint8_t* dma, const P::Rect& box, uint32_t pitch,
              const Coverage& coverage, bool store) {
    for (unsigned y = 0; y < box.h; y += kTileSize) {
        uint32_t row = coverage.rows[y / kTileSize];
        while (row) {
            const unsigned first = __builtin_ctz(row);
            const unsigned last = first + __builtin_ctz(~(row >> first));
            row &= ~0u << last;
            const unsigned x = first * kTileSize;
            const unsigned end = last * kTileSize;
            const unsigned bytes = 4 * ((end < box.w ? end : box.w) - x);
            for (unsigned i = y; i < y + kTileSize && i < box.h; ++i) {
                auto* host = raster32::at(s, box.x + x, box.y + i);
                auto* tile = dma + i * pitch + 4 * x;
                if (store) __builtin_memcpy(host, tile, bytes);
                else __builtin_memcpy(tile, host, bytes);
            }
        }
    }
}

bool overlaps(const P::Mem& m, uintptr_t start, uint64_t bytes) {
    return m.size && bytes && (start <= m.vram ? m.vram - start < bytes : start - m.vram < m.size);
}

bool contains(const P::Rect& outer, const P::Rect& inner) {
    return inner.x >= outer.x && inner.y >= outer.y && inner.x + inner.w <= outer.x + outer.w &&
           inner.y + inner.h <= outer.y + outer.h;
}

// A constant plane can start in the PP clear registers without a texture
// upload. Check every relevant bit, including stencil for packed Z.
bool uniform_stencil(const P::Surface& s, const P::Rect& r, uint32_t& value) {
    constexpr uint32_t mask = 0xff000000u;
    value = abi::rd_le32(raster32::at(s, r.x, r.y));
    const auto expected = gpu::splat(cpu_to_le32(value));
    for (unsigned y = 0; y < r.h; ++y) {
        const auto* row = raster32::at(s, r.x, r.y + y);
        gpu::VU different{};
        unsigned x = 0;
        for (; x + 4 <= r.w; x += 4) {
            gpu::VU pixels;
            __builtin_memcpy(&pixels, row + 4 * x, 16);
            different |= pixels ^ expected;
        }
        if ((different[0] | different[1] | different[2] | different[3]) & cpu_to_le32(mask)) return false;
        for (; x < r.w; ++x) if ((abi::rd_le32(row + x * 4) ^ value) & mask) return false;
    }
    return true;
}

#include "drivers/mali-400/present.h"

// The two optional DE2 frames share the uncached DMA pool with retained
// tiles. Release idle windows before trying to find contiguous frames.
// Jobs are synchronous here. Never evict a tile with pending contents.
bool reclaim_tiles(FbDev*) {
    if (!device.ready || device.halted) return false;
    bool freed = false;
    auto release = [&](auto& slot) {
        if (slot.cpu && !usr::ring_call(*device.io, usr::make_sqe(abi::OpCode::kUnmap, 0,
                reinterpret_cast<uintptr_t>(slot.cpu), kDmaSize, 0, 113))) {
            slot = {};
            freed = true;
        }
    };
    for (auto& t : colors)
        for (unsigned i = t.count; i < t.slots.size(); ++i) release(t.slots[i]);
    for (unsigned i = depth_cache.count; i < DepthCache::kSlots; ++i) release(depth_cache.slots[i]);
    if (freed) {
        // Both apertures are rebound by the next job that needs them.
        for (unsigned off = DepthCache::kAperture; off < kScreenAperture; off += kPageBytes)
            device.job->table[(off - kGpuVa) / kPageBytes] = 0;
    }
    return freed;
}

void status(FbDev* display, gpu::Vec<char>& out) {
    auto field = [&](const char* key, uint64_t value) {
        char buf[24];
        (void)out.append(key, usr::cstr_len(key));
        (void)out.append(buf, usr::append_uint(buf, 0, value));
    };
    field(" pp=", device.cores);
    field(" gp_vs=", vertex_draws);
    field(" host_vs=", host_draws);
    field(" pp_fs=", pp_draws);
    field(" geo_hits=", vertex.hits);
    field(" geo_uploads=", vertex.uploads);
    field(" fb_dma=", display->fb_dma != 0);
    field(" scanout_dma=", display->scanout_dma != 0);
    field(" direct_frames=", direct_frames);
    field(" color_readbacks=", color_readbacks);
    field(" depth_readbacks=", depth_cache.readbacks);
}

bool execute(FbDev* display) {
    const auto& batch = pass.batch;
    const auto& box = pass.box;
    const auto& c = pass.color;
    const auto& zs = pass.zs;
    const bool z = zs.valid(), write_z = pass.write_z, rgba = c.fmt == abi::PipeFmt::kR8G8B8A8Unorm;
    const bool cleared = RenderPass::same(c, color_clear.surface) && contains(color_clear.region, box);
    auto& cache = depth_cache;
    if (z && (cache.count || !RenderPass::same(zs, cache.surface) || !contains(cache.region, box))) cache.store();
    auto* target = retain_color(c, cleared && contains(batch.clip, color_clear.region));
    const auto area = target ? target->region : box;
    const bool native = vertex.draws != 0;
    const bool custom = !native && pass.custom_pp;
    if (custom && !prepare_custom_pp(write_z)) return false;
    DirectFrame frame;
    const bool direct = native && target && frame.bind(device, *display, c, area);
    if (direct) {
        target->discard();
        target = nullptr;
    }
    Mali400::Batch jobs{device};
    if (native && !vertex.run(device, &jobs)) {
        display->hw_info = "mali400-vertex-failed";
        device.ready = false;
        return false;
    }
    bool binned = false;
    for (unsigned y = 0; y < area.h; y += kWindow) {
        for (unsigned x = 0; x < area.w; x += kWindow) {
            const P::Rect r{area.x + x, area.y + y, area.w - x < kWindow ? area.w - x : kWindow,
                            area.h - y < kWindow ? area.h - y : kWindow};
            const unsigned w = (r.w + 15) & ~15u, h = (r.h + 15) & ~15u;
            Coverage coverage;
            if (native) {
                // Direct writeback must also clear every empty tile.
                if (!direct && !vertex.intersects(x, y, w, h)) continue;
                for (unsigned i = 0; i < h / kTileSize; ++i) coverage.rows[i] = (1u << (w / kTileSize)) - 1;
            } else if (!coverage.mark(batch, r.x, r.y, r.w, r.h)) continue;
            Commands cmd{device};
            if (target && !target->bind(cmd, r)) {
                target->store();
                target = nullptr;
            }
            if (native) cmd.begin(area.w, area.h, nullptr, x, y, w, h);
            else cmd.begin(w, h, target ? nullptr : &coverage);
            if (!cleared) {
                transfer(c, device.color, r, w * 4, coverage, false);
                cmd.reload(w, h, false, rgba);
            }
            if (z && (native || cache.surface.valid())) {
                cmd.clear_zs = cache.value;
                if (write_z && cache.surface.valid() && !cache.reserve(cmd, r, w * 4, coverage)) cache.store();
            } else if (z) {
                transfer(zs, device.depth, r, w * 4, coverage, false);
                cmd.reload(w, h, true, false);
            }
            if (native) {
                // Only this window's tiles occur in either PP stream. Bias
                // the writeback addresses to their global tile coordinates.
                const unsigned offset = (y * w + x) * 4;
                cmd.depth_pitch = w * 4;
                cmd.color_pitch = direct ? c.pitch : w * 4;
                cmd.color_va = direct ? DirectFrame::kVa : cmd.color_va - offset;
                cmd.depth_va -= offset;
                cmd.reuse_bins = binned;
                cmd.draw(vertex.indices, pass.compare, write_z, vertex.cull, true);
                binned = true;
            } else if (custom) {
                cmd.triangles_pp(batch.vertices.data(), batch.vertices.size(), r.x, r.y,
                                 pp_aux.va(pp_aux.mem->custom_state));
            } else cmd.triangles(batch.vertices.data(), batch.vertices.size(), r.x, r.y, pass.compare, write_z);
            if (!cmd.run(native ? area.w : w, native ? area.h : h, write_z, rgba,
                         cleared ? color_clear.rgba : 0, &jobs)) {
                display->hw_info = "mali400-job-failed";
                device.ready = false;
                return false;
            }
            if (target) ++target->count;
            else if (!direct) {
                transfer(c, device.color, r, w * 4, coverage, true);
                ++color_readbacks;
            }
            if (write_z && cache.surface.valid()) ++cache.count;
            else if (write_z) {
                transfer(zs, device.depth, r, w * 4, coverage, true);
                ++cache.readbacks;
            }
        }
    }
    if (!jobs.finish()) {
        display->hw_info = "mali400-mmu-failed";
        device.ready = false;
        return false;
    }
    if (direct) ++direct_frames;
    return true;
}

bool flush(FbDev* display, bool slice_end) {
    // Large streams split between draws. All vertex inputs, programs and
    // uniforms have already been copied. Only unshared, offscreen BOs can
    // remain pending until presentation or a conflicting access.
    if (slice_end && vertex.draws) {
        for (const auto& t : colors)
            if (t.surface.valid() && RenderPass::same(pass.color, t.surface)) return true;
    }
    if (!vertex.draws && pass.batch.vertices.empty()) {
        // Creating a client buffer may end an otherwise empty command
        // stream. A private, unmapped clear is still valid after that.
        const auto& m = color_clear.surface.mem;
        if (m.size <= kPageBytes || overlaps(m, reinterpret_cast<uintptr_t>(display->pixels), display->fb_bytes))
            color_clear.surface = {};
        return true;
    }
    const bool ok = execute(display);
    if (ok) vertex_draws += vertex.draws;
    vertex.clear();
    color_clear.surface = {};
    pass.custom_pp = false;
    pass.batch.vertices.clear();
    pass.batch.extra.clear();
    return ok;
}

bool resolve(FbDev* display, uintptr_t start, uint64_t bytes) {
    if ((vertex.draws || !pass.batch.vertices.empty()) && (overlaps(pass.color.mem, start, bytes) || overlaps(pass.zs.mem, start, bytes)) &&
        !flush(display)) return false;
    resolve_colors(start, bytes);
    if (overlaps(color_clear.surface.mem, start, bytes)) color_clear.surface = {};
    if (overlaps(depth_cache.surface.mem, start, bytes)) depth_cache.store();
    return true;
}

Result clear(FbDev* display, const P::State& st, const P::Clear& op) {
    const auto& z = st.zs;
    // Client-mapped depth surfaces can be modified without bo_view.
    // The server only permits such surfaces in its one-page SHM path.
    if (!device.ready || !raster32::valid_surface(z) || z.fmt != abi::PipeFmt::kZ24UnormS8Uint ||
        P::target_samples(st) != 1 || st.stencil.valid() || !(op.mask & abi::kPipeClearDepth) ||
        (!(op.mask & abi::kPipeClearNoMasks) && !st.ds.depth_write) || (op.mask & abi::kPipeClearStencil) ||
        z.mem.size <= kPageBytes) return Result::kDeclined;
    P::Rect r{0, 0, z.width, z.height};
    if (st.scissor_en) {
        const auto& sc = st.scissor;
        if (!sc.w || !sc.h || sc.x >= r.w || sc.y >= r.h || sc.w > r.w - sc.x || sc.h > r.h - sc.y)
            return Result::kDeclined;
        r = sc;
    }
    if (!flush(display)) return Result::kFailed;
    auto& cache = depth_cache;
    uint32_t stencil;
    if (RenderPass::same(z, cache.surface) && contains(cache.region, r) && contains(r, cache.region)) {
        stencil = cache.value;
    } else {
        cache.store();
        if (!uniform_stencil(z, r, stencil)) return Result::kDeclined;
    }
    // Other aspects use the same packing and write masks as software draws.
    color_clear.surface = {};
    prepare_color_clear(st, op, r);
    if (op.mask & abi::kPipeClearColor) {
        P::Clear color = op;
        color.mask &= ~abi::kPipeClearDepth;
        const auto& c = st.color[0];
        uint8_t pixel[16];
        if (st.ncolor == 1 && c.width == z.width && c.height == z.height &&
            (c.fmt == abi::PipeFmt::kB8G8R8A8Unorm || c.fmt == abi::PipeFmt::kR8G8B8A8Unorm) &&
            ((op.mask & abi::kPipeClearNoMasks) || st.blend[0].color_mask == 15) &&
            gpu::sw::sw_pack_clear(abi::PipeFmt::kR8G8B8A8Unorm, color, pixel))
            color_clear = {c, r, abi::rd_le32(pixel)};
        if ((!color_clear.surface.valid() || !defer_color(display, c, color)) &&
            !gpu::sw::sw_pipe_clear(nullptr, UINT64_MAX, st, color)) return Result::kFailed;
    }
    cache.surface = z;
    cache.region = r;
    cache.value = (stencil & 0xff000000u) | gpu::sw::unorm24(op.depth);
    cache.count = 0;
    return Result::kSubmitted;
}

// Accept a cleared pass only when all of its geometry can remain in
// GP output buffers through binning. Unsupported state uses shared T&L.
bool shade(const P::State& st, const P::Draw& draw, const S::Io& input) {
    const auto& c = st.color[0];
    const auto& area = color_clear.region;
    const auto& vp = st.vp;
    const bool z = st.ds.depth_test && st.zs.valid();
    const auto depth = z ? st.zs : P::Surface{};
    const auto func = z ? st.ds.depth_func : abi::PipeCompare::kAlways;
    const bool write = z && st.ds.depth_write;
    if (!vertex.ready || !pass.batch.vertices.empty() || !st.vs_ir || !gpu::sw::can_prepare_triangles(st, draw) ||
        !RenderPass::same(c, color_clear.surface) || !area.w || !area.h || area.w > 4096 || area.h > 4096 ||
        (z && (depth_cache.count || !RenderPass::same(depth, depth_cache.surface) || !contains(depth_cache.region, area))) ||
        (st.rs.flags & abi::kPipeRsTwoSide) || input.interp == S::Interp::kNoPerspective ||
        vertex.draws == VertexJob::kDraws) return false;
    const auto sc = st.scissor_en ? st.scissor : P::Rect{0, 0, c.width, c.height};
    if (sc.x != area.x || sc.y != area.y || sc.w != area.w || sc.h != area.h || !(vp.w > 0 && (vp.h > 0 || vp.h < 0) &&
        vp.znear >= 0 && vp.znear <= 1 && vp.zfar >= 0 && vp.zfar <= 1)) return false;
    namespace fm = gpu::fmath;
    const float x0 = fm::max(0, fm::ceil(vp.x - 0.5f) - area.x);
    const float y0 = fm::max(0, fm::ceil(fm::min(vp.y, vp.y + vp.h) - 0.5f) - area.y);
    const float x1 = fm::min(float(area.w), fm::ceil(vp.x + vp.w - 0.5f) - area.x);
    const float y1 = fm::min(float(area.h), fm::ceil(fm::max(vp.y, vp.y + vp.h) - 0.5f) - area.y);
    if (!(x0 < x1 && y0 < y1)) return false;
    const P::Rect clip{uint32_t(x0), uint32_t(y0), uint32_t(x1 - x0), uint32_t(y1 - y0)};
    const bool ccw = st.rs.flags & abi::kPipeRsFrontCcw;
    uint32_t cull = 0;
    if (st.rs.cull == abi::PipeCull::kBack) cull = ccw ? 0x20000 : 0x40000;
    if (st.rs.cull == abi::PipeCull::kFront) cull = ccw ? 0x40000 : 0x20000;
    if (st.rs.cull == abi::PipeCull::kFrontAndBack) return false;
    if (vertex.draws && (vertex.cull != cull || !RenderPass::same(pass.zs, depth) || pass.compare != func ||
        pass.write_z != write || !contains(vertex.clip, clip) || !contains(clip, vertex.clip))) return false;
    const bool flat = input.interp == S::Interp::kFlat ||
                      (input.sem == S::Sem::kColor && (st.rs.flags & abi::kPipeRsFlatShade));
    static mali::Inputs in;
    static gp::Compiler variants[2];
    auto& compiler = variants[flat];
    auto& cache = vertex.resident;
    P::GeometryKey key;
    const bool cacheable = key.capture(st, draw, flat) &&
                           (vertex.draws < cache.size() || cache.resize(vertex.draws + 1));
    auto* entry = vertex.draws < cache.size() ? &cache[vertex.draws] : nullptr;
    const bool hit = cacheable && entry->valid && entry->key == key;
    gp::AttributeBounds measured;
    if (!hit && (!in.prepare(st, draw, flat, VertexJob::kCapacity - vertex.indices) ||
                 !measured.measure(in, flat) || !vertex.reserve(device, in.data.size() * sizeof(float)))) return false;
    const auto& attributes = hit ? entry->attributes : measured;
    const unsigned n = hit ? entry->vertices : in.data.size() / (attributes.attribs * 4);
    if (n > VertexJob::kCapacity - vertex.vertices || !compiler.compile(st, attributes, input, flat, area)) return false;
    if (!vertex.draws) {
        pass.color = c;
        pass.zs = depth;
        pass.compare = func;
        pass.write_z = write;
        pass.box = pass.batch.clip = area;
        vertex.cull = cull;
        vertex.clip = clip;
    }
    for (unsigned k = 0; k < 2; ++k) vertex.bounds[vertex.draws][k] = compiler.bounds[k];
    if (hit) {
        vertex.indices += entry->indices;
        ++vertex.hits;
    } else {
        for (unsigned i : in.indices) vertex.mem->elements[vertex.indices++] = abi::cpu_to_le16(vertex.vertices + i);
        if (entry) {
            if (!cacheable || !entry->valid || entry->vertices != n || entry->attributes.attribs != attributes.attribs ||
                entry->indices != in.indices.size()) cache.resize(vertex.draws + 1);
            entry->valid = cacheable;
            if (cacheable) {
                entry->key = key;
                entry->attributes = measured;
                entry->vertices = n;
                entry->indices = in.indices.size();
            }
        }
        ++vertex.uploads;
    }
    vertex.append(compiler.program, compiler.words, compiler.nwords, hit ? nullptr : in.data.data(), attributes.attribs, n);
    return true;
}

Result raster(FbDev* display, const P::State& st, const P::Draw& draw) {
    using F = abi::PipeFmt;
    const auto& c = st.color[0];
    const bool rgba = c.fmt == F::kR8G8B8A8Unorm, z = st.ds.depth_test && st.zs.valid();
    const auto& blend = st.blend[0];
    if (!device.ready || !st.fs_ir || st.ncolor != 1 || !raster32::valid_surface(c) ||
        (!rgba && c.fmt != F::kB8G8R8A8Unorm) || blend.logic || blend.dual_source() ||
        st.ds.stencil || st.ds.bounds || (z && (!raster32::valid_surface(st.zs) || st.zs.fmt != F::kZ24UnormS8Uint ||
        st.zs.width != c.width || st.zs.height != c.height))) return Result::kDeclined;

    S::SimpleFragment fs;
    const bool fast_simple = !blend.enable && blend.color_mask == 15 &&
                             fs.match(*st.fs_ir) && fs.sampler == S::kNoRel;
    if (fast_simple) {
        if (shade(st, draw, st.fs_ir->inputs[fs.input])) return Result::kSubmitted;
        if (vertex.draws && !flush(display)) return Result::kFailed;
        gpu::sw::RasterBatch batch;
        batch.input = fs.input;
        batch.limit = kMaxVertices;
        P::Rect box;
        if (!gpu::sw::prepare_triangles(st, draw, batch) || !raster32::bounds(batch, box) ||
            box.x + box.w > c.width || box.y + box.h > c.height) return Result::kDeclined;

        const auto& clip = batch.clip;
        if (clip.w > 4096 || clip.h > 4096) return Result::kDeclined;
        for (const auto& v : batch.vertices) {
            if (!(v.x >= float(clip.x + clip.w) - 4096 && v.x < float(clip.x) + 4096 &&
                  v.y >= float(clip.y + clip.h) - 4096 && v.y < float(clip.y) + 4096 &&
                  v.inv_w > 0 && gpu::fmath::isfinite(v.inv_w))) return Result::kDeclined;
        }
        const P::Surface depth = z ? st.zs : P::Surface{};
        const auto func = z ? st.ds.depth_func : abi::PipeCompare::kAlways;
        const bool write = z && st.ds.depth_write;
        auto& vertices = pass.batch.vertices;
        if (!vertices.empty() && !pass.compatible(c, depth, func, write, batch) && !flush(display)) return Result::kFailed;
        if (vertices.empty()) {
            pass.color = c;
            pass.zs = depth;
            pass.compare = func;
            pass.write_z = write;
            pass.custom_pp = false;
            pass.box = box;
            pass.batch.clip = clip;
            vertices = static_cast<gpu::Vec<Vertex>&&>(batch.vertices);
        } else {
            if (!vertices.append(batch.vertices.data(), batch.vertices.size())) return Result::kDeclined;
            auto& r = pass.box;
            const unsigned x1 = r.x + r.w > box.x + box.w ? r.x + r.w : box.x + box.w;
            const unsigned y1 = r.y + r.h > box.y + box.h ? r.y + r.h : box.y + box.h;
            if (box.x < r.x) r.x = box.x;
            if (box.y < r.y) r.y = box.y;
            r.w = x1 - r.x;
            r.h = y1 - r.y;
        }
        ++host_draws;
        return Result::kSubmitted;
    }

    // Programmable PP fragment shader + textured + alpha-blended 3D path
    uint32_t tmp_blend[3]{};
    if (!pp::pack_blend_words(blend, st.blend_color, tmp_blend)) return Result::kDeclined;

    pp::CompiledFragment compiled{};
    if (const auto* cached = find_pp_shader(st.fs)) {
        compiled = cached->compiled;
    } else if (!pp::compile_fragment(*st.fs_ir, compiled)) {
        return Result::kDeclined;
    }
    if (compiled.varying_count > gpu::sw::kMaxRasterInputs) return Result::kDeclined;

    // Collect FP16 uniforms
    uint16_t fp16_u[pp::kMaxUniformVec4s * 4]{};
    for (uint8_t i = 0u; i < compiled.uniform_vec4s; ++i) {
        const auto& u = compiled.uniforms[i];
        if (u.buf >= P::kMaxCbufs) return Result::kDeclined;
        const auto& cb = st.cb[P::kStageFs][u.buf];
        const auto* base = cb.cpu ? cb.cpu : gpu::sw::mem_at(static_cast<const uint8_t*>(nullptr), cb.mem.vram);
        const uint64_t sz = cb.cpu || (cb.bytes && cb.bytes < cb.mem.size) ? cb.bytes : cb.mem.size;
        if (!base || uint64_t(u.vec4_index) * 16u + 16u > sz) return Result::kDeclined;
        for (uint32_t k = 0u; k < 4u; ++k) {
            fp16_u[i * 4u + k] = pp::f32_bits_to_f16(abi::rd_le32(base + uint64_t(u.vec4_index) * 16u + k * 4u));
        }
    }

    // Validate bound 2D textures
    P::Texture bound_tex[pp::kMaxTextures]{};
    P::Sampler bound_samp[pp::kMaxTextures]{};
    for (uint8_t i = 0u; i < compiled.texture_count; ++i) {
        const uint8_t unit = compiled.tex_units[i];
        if (unit >= P::kMaxUnits || !st.tex[P::kStageFs][unit].bound()) return Result::kDeclined;
        const auto& tb = st.tex[P::kStageFs][unit];
        if (tb.tex.target != abi::PipeTexTarget::k2D || tb.tex.driver_layout || tb.tex.driver_zs ||
            tb.tex.samples != 1u || !tb.tex.width || !tb.tex.height ||
            tb.tex.width > 256u || tb.tex.height > 256u) {
            return Result::kDeclined;
        }
        bound_tex[i] = tb.tex;
        bound_samp[i] = tb.samp;
    }

    // Flush any pending simple/GP batch before submitting programmable PP draw
    if ((vertex.draws || !pass.batch.vertices.empty()) && !flush(display)) return Result::kFailed;

    gpu::sw::RasterBatch batch;
    batch.limit = kMaxVertices;
    if (compiled.varying_count > 0u) {
        batch.input = compiled.varying_inputs[0];
        if (compiled.varying_count > 1u) {
            batch.ninputs = compiled.varying_count;
            for (uint32_t i = 0u; i < compiled.varying_count; ++i) {
                const uint8_t idx = compiled.varying_inputs[i];
                batch.inputs[i] = {idx, idx, compiled.varying_flat[i], false};
            }
        }
    }
    P::Rect box;
    P::State sw_st = st;
    if (find_pp_shader(sw_st.fs)) sw_st.fs = nullptr;
    if (!gpu::sw::prepare_triangles(sw_st, draw, batch) || !raster32::bounds(batch, box) ||
        box.x + box.w > c.width || box.y + box.h > c.height) return Result::kDeclined;

    const auto& clip = batch.clip;
    if (clip.w > 4096 || clip.h > 4096) return Result::kDeclined;
    for (const auto& v : batch.vertices) {
        if (!(v.x >= float(clip.x + clip.w) - 4096 && v.x < float(clip.x) + 4096 &&
              v.y >= float(clip.y + clip.h) - 4096 && v.y < float(clip.y) + 4096 &&
              v.inv_w > 0 && gpu::fmath::isfinite(v.inv_w))) return Result::kDeclined;
    }

    pass.color = c;
    pass.zs = z ? st.zs : P::Surface{};
    pass.compare = z ? st.ds.depth_func : abi::PipeCompare::kAlways;
    pass.write_z = z && st.ds.depth_write;
    pass.custom_pp = true;
    pass.fs = compiled;
    pass.blend = blend;
    for (unsigned k = 0; k < 4u; ++k) pass.blend_color[k] = st.blend_color[k];
    for (unsigned k = 0; k < uint32_t(compiled.uniform_vec4s) * 4u; ++k) pass.fp16_uniforms[k] = fp16_u[k];
    pass.tex_count = compiled.texture_count;
    for (unsigned k = 0; k < compiled.texture_count; ++k) {
        pass.tex[k] = bound_tex[k];
        pass.samp[k] = bound_samp[k];
    }
    pass.box = box;
    pass.batch = static_cast<gpu::sw::RasterBatch&&>(batch);

    if (!flush(display)) return Result::kFailed;
    ++pp_draws;
    return Result::kSubmitted;
}

bool triangle_covers(unsigned x, unsigned y) {
    return x >= 2 && y >= 2 && x + y < 15;
}

bool pixel_matches(uint32_t pixel, unsigned x, unsigned y, uint32_t clear) {
    if (!triangle_covers(x, y)) return pixel == clear;

    // The triangle legs span 12 pixels. Use twice the barycentric numerators for pixel centres.
    const unsigned green = 2 * (x - 2) + 1, blue = 2 * (y - 2) + 1;
    const unsigned weights[] = {24 - green - blue, green, blue};
    if ((pixel >> 24) != 255) return false;
    for (unsigned channel = 0; channel < 3; ++channel) {
        const unsigned actual = (pixel >> (8 * channel)) & 0xff;
        const unsigned expected = (weights[channel] * 255 + 12) / 24;
        if (actual + 1 < expected || actual > expected + 1) return false;
    }
    return true;
}

bool depth_matches(uint32_t sample, unsigned x, unsigned y) {
    if (!triangle_covers(x, y)) return sample == 0x00ffffff;
    return sample == 0x003fffff || sample == 0x00400000; // Z=1/4, allowing UNORM rounding.
}

// Use separate submissions to catch stale color, depth or page tables.
bool verify(Mali400& gpu) {
    auto& ring = *gpu.io;
    if (!gpu.reset_engines(ring) || !gpu.flush_l2(ring) || !gpu.allocate(ring)) return false;
    gpu.write(kL2 + 0x1c, 3);
    gpu.write(kL2 + 0x18, 0x1c);
    init_job(*gpu.job);
    if (!verify_present(gpu)) return false;
    usr::KlogLine(ring).s("[mali400] copy test partial=").u(partial_height);
    vertex.ready = vertex.verify(gpu);
    usr::KlogLine(ring).s("[mali400] vertex processor=").u(vertex.ready);
    constexpr uint32_t clear = 0xc35a5a5au;
    // Exercise both writeback units, a gap in the tile list, channel
    // order and a nonzero clear stencil before enabling rasterization.
    Coverage sparse;
    sparse.rows[0] = 5;
    Commands pair{gpu};
    pair.begin(48, 16, &sparse);
    pair.clear_zs = 0xa53fffffu;
    if (!pair.run(48, 16, true, false, 0xff123456u)) return false;
    for (unsigned i = 0; i < 48 * 16; ++i) {
        const bool active = i % 48 / 16 != 1;
        if (abi::rd_le32(gpu.color + 4 * i) != (active ? 0xff563412u : 0u) ||
            abi::rd_le32(gpu.depth + 4 * i) != (active ? pair.clear_zs : 0u)) return false;
    }
    Commands first{gpu};
    first.begin(16, 16);
    if (!first.run(16, 16, true, true, clear)) return false;
    for (unsigned i = 0; i < 256; ++i)
        if (abi::rd_le32(gpu.color + 4 * i) != clear || abi::rd_le32(gpu.depth + 4 * i) != 0xffffff) return false;
    for (unsigned i = 0; i < 256; ++i) abi::wr_le32(gpu.depth + 4 * i, (i << 24) | 0xffffffu);
    Vertex v[] = {{14, 2, 0.25f, 1, {0, 1, 0, 1}}, {2, 2, 0.25f, 1, {1, 0, 0, 1}},
                  {2, 14, 0.25f, 1, {0, 0, 1, 1}}};
    for (unsigned pass = 0; pass < 2; ++pass) {
        Commands cmd{gpu};
        cmd.begin(16, 16);
        cmd.reload(16, 16, false, true);
        cmd.reload(16, 16, true, false);
        cmd.triangles(v, 3, 0, 0, abi::PipeCompare::kLess, true);
        if (!cmd.run(16, 16, true, true)) return false;
        unsigned pixels = 0, depth = 0;
        for (unsigned i = 0; i < 256; ++i) {
            pixels += pixel_matches(abi::rd_le32(gpu.color + 4 * i), i % 16, i / 16, clear);
            const uint32_t zs = abi::rd_le32(gpu.depth + 4 * i);
            depth += (zs >> 24) == i && depth_matches(zs & 0xffffffu, i % 16, i / 16);
        }
        usr::KlogLine(ring).s("[mali400] pass=").u(pass).s(" color=").u(pixels).s("/256 depth=").u(depth)
            .s("/256 sample=").x(abi::rd_le32(gpu.color + 340), 8).s(" z=").x(abi::rd_le32(gpu.depth + 340), 8)
            .s(" outside=").x(abi::rd_le32(gpu.color), 8).s(" z=").x(abi::rd_le32(gpu.depth), 8);
        if (pixels != 256 || depth != 256) return false;
        for (auto& vert : v) {
            vert.z = 0.75f;
            vert.value[0] = vert.value[2] = 0;
            vert.value[1] = 1;
        }
    }
    return true;
}

void discard_host(FbDev* dev, uintptr_t start, uint64_t bytes) {
    // The other attachment can survive this buffer's release.
    if (vertex.draws && (overlaps(pass.color.mem, start, bytes) || overlaps(pass.zs.mem, start, bytes)))
        (void)flush(dev);
    if (overlaps(color_clear.surface.mem, start, bytes)) color_clear.surface = {};
    discard_colors(start, bytes);
    if (overlaps(depth_cache.surface.mem, start, bytes)) depth_cache.discard();
}

} // namespace fb::mali
