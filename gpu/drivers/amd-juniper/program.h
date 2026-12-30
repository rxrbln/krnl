// Experimental programmable draws on Juniper. Shader linkage happens at draw time.
// SPDX-License-Identifier: GPL-2.0-only
#pragma once

#include "blit.h"
#include "compute.h"
#include "program_vertices.h"
#include "programmable.h"

namespace fb::juniper {

constexpr uint32_t kPrograms3 = 256u << 10;
static_assert(kPrograms3 > kTarget + 64 * 64 * 4 && kPrograms3 + 65536 <= kVertices);

constexpr uint32_t kProgramBytes = 65536;
constexpr uint32_t kBatchSlots = (kVertices - kPrograms3) / kProgramBytes;

inline bool flush_programs(FbDev* self, bool) {
    auto& d = *static_cast<Device*>(self);
    if (!d.batch.draws) return true;
    Commands c{d, d.batch.words};
    const auto count = d.batch.draws;
    c.sync(0x06004040); // Write back color and depth once per batch.
    d.texture_hits += d.batch.textures_cache.hits;
    d.batch = {};
    if (!c.finish()) {
        d.tested = false;
        ++d.rejects;
        return pipe_decline(d, "program fence");
    }
    ++d.batches;
    if (count > d.max_batch) d.max_batch = count;
    return true;
}

// The server drains at attachment changes. When reading the current
// attachments as textures, finish prior draws before DMA staging.
inline bool reads_target(const gpu::pipe::State& st) {
    auto alias = [&](gpu::pipe::Mem m) {
        auto overlaps = [m](gpu::pipe::Mem t) {
            return m.size && t.size && (m.vram < t.vram ? t.vram - m.vram < m.size : m.vram - t.vram < t.size);
        };
        return overlaps(st.color[0].mem) || overlaps(st.zs.mem);
    };
    for (const auto& t : st.tex[1]) if (t.bound() && alias(t.tex.mem)) return true;
    return false;
}

inline bool program_draw(FbDev* self, gpu::pipe::State& st, const gpu::pipe::Draw& draw) {
    auto& d = *static_cast<Device*>(self);
    auto reject = [&](const char* why) { ++d.rejects; return pipe_decline(d, why); };
    if (!d.tested || !d.hw_2d_accel) return reject("Juniper offline");
    if (!st.vs_ir || !st.fs_ir || st.gs_ir || st.tes_ir || st.tcs_ir || st.ff || st.so.nbuf || st.gfx_stores)
        return reject("program stages");
    const auto& color = st.color[0];
    const bool depth = st.ds.depth_test && st.zs.valid();
    if (!plane(d, color, color.pitch, true)) return reject("program color");
    if (depth && (!st.zs.driver_zs || !plane(d, st.zs, color.pitch, true) ||
                  st.zs.width != color.width || st.zs.height != color.height)) return reject("program depth");
    auto& batch = d.batch;
    const uint64_t bytes = uint64_t{draw.count} * 16 * st.vs_ir->inputs.size();
    constexpr uint32_t capacity = kTextures - kVertices;
    if (bytes > capacity) return reject("program vertices");
    const bool feedback = reads_target(st);
    if (batch.draws && (batch.draws == kBatchSlots || batch.words > kCpWords - 1024 ||
                        bytes > capacity - batch.vertices || feedback))
        if (!flush_programs(self, false)) return false;
    uint32_t units;
    for (;;) {
        const uint32_t vb = kVertices + batch.vertices;
        const uint32_t code = kPrograms3 + kProgramBytes * batch.draws;
        const uint32_t tex = kTextures + batch.textures;
        uint32_t primitive, used = 0;
        if (!program_vertices(d, st, draw, d.queue + vb / 4, kTextures - vb, primitive))
            return reject("program vertices");
        // The tail stays private until finish. Commit the new length only
        // after a complete draw so a rejected suffix cannot reach the GPU.
        Commands c{d, batch.words};
        // All uploads land before the single doorbell write. Each draw
        // has private storage and feedback is isolated on both sides.
        if (!batch.draws) begin_draw(c);
        const auto base = d.mc + d.boot_offset;
        if (!raster_state(c, st, base + color.mem.vram, base + st.zs.mem.vram,
                          color.width, color.height, color.pitch, 0, 0, batch.draws != 0))
            return reject("program raster");
        if (!fixed_textures(c, st, d.queue + tex / 4, address(d, tex), kHeap - tex, units, true, &used,
                            &batch.textures_cache)) {
            if (!batch.textures || !d.hw_2d_accel) return reject("program textures");
            if (!flush_programs(self, false)) return false;
            continue;
        }
        if (const char* error = programmable(c, d.queue + code / 4, address(d, code),
                                             address(d, vb), draw.count, st, d.cache)) return reject(error);
        fixed_viewport(c, st);
        draw_list(c, draw.count, primitive, false);
        // Reserve SURFACE_SYNC, EVENT_WRITE_EOP and alignment padding, never fill the ring.
        if (c.invalid || c.count > kCpWords - 27) return reject("program ring");
        batch.words = c.count;
        batch.vertices += uint32_t(bytes);
        batch.textures += used;
        batch.textures_cache.commit();
        ++batch.draws;
        break;
    }
    if (feedback && !flush_programs(self, false)) return false;
    ++d.programs;
    ++d.draws;
    if (units) ++d.sampled;
    return true;
}

inline bool program_dispatch(FbDev* self, gpu::pipe::State& st, const gpu::pipe::Dispatch& dp) {
    auto& d = *static_cast<Device*>(self);
    auto reject = [&](const char* why) { ++d.rejects; return pipe_decline(d, why); };
    if (!d.tested || !d.hw_2d_accel) return reject("Juniper offline");
    if (!st.cs_ir || st.cs_ir->stage != gpu::shader::Stage::kCompute) return reject("compute shader");
    if (!flush_programs(self, false)) return false;

    uint32_t g[3] = {dp.groups[0], dp.groups[1], dp.groups[2]};
    if (dp.indirect.size >= 12) {
        if (dp.indirect.vram < d.vram_heap_start || dp.indirect.vram > d.vram_bytes ||
            dp.indirect.size > d.vram_bytes - dp.indirect.vram || (dp.indirect.vram & 3u))
            return reject("indirect dispatch buffer");
        for (uint32_t i = 0; i < 3; ++i)
            g[i] = abi::le32_to_cpu(d.pixels[(dp.indirect.vram + i * 4) / 4]);
    }
    if (!g[0] || !g[1] || !g[2]) return true;
    for (uint32_t& n : g) n = n > gpu::pipe::kMaxGroups ? gpu::pipe::kMaxGroups : n;

    volatile uint32_t* code_cpu = d.queue + kPrograms3 / 4;
    const uint64_t code_mc = address(d, kPrograms3);
    compute::ComputeCompiler cc{code_cpu, kProgramBytes / 8, *st.cs_ir, st.cb[2], g, d.pixels, d.vram_bytes,
                                d.vram_heap_start};
    const compute::CompileResult cr = cc.run();
    if (cr.error) return reject(cr.error);

    uint64_t sbuf_mc[compute::kMaxComputeSbufs]{};
    uint32_t sbuf_bytes[compute::kMaxComputeSbufs]{};
    const uint32_t used_mask = cr.sbuf_read_mask | cr.sbuf_write_mask;
    const uint64_t base = d.mc + d.boot_offset;
    for (uint32_t i = 0; i < compute::kMaxComputeSbufs; ++i) {
        if (!((used_mask >> i) & 1u)) continue;
        const auto& m = st.sbuf[i];
        if (!m.size || m.vram > d.vram_bytes || m.size > d.vram_bytes - m.vram || (m.vram & 255u))
            return reject("compute storage buffer");
        sbuf_mc[i] = base + m.vram;
        sbuf_bytes[i] = static_cast<uint32_t>(m.size);
    }

    Commands c{d};
    if (!compute::emit_dispatch(c, code_mc, cr, st.cs_ir->local_size, g, sbuf_mc, sbuf_bytes,
                                compute::kMaxComputeSbufs))
        return reject("compute dispatch");
    if (c.invalid || !c.finish()) {
        d.tested = false;
        return reject("compute fence");
    }
    return true;
}

inline void enable_programs(Device& d) {
    // One Juniper device. Keep the template store out of the probe stack.
    static ShaderCache cache{};
    for (auto& e : cache.entries) e.vs = e.ps = nullptr;
    cache.hits = cache.misses = cache.next = 0;
    d.cache = &cache;
    d.draw_fixed = nullptr;
    // The CPU packs these inputs into each draw's private GPU upload.
    // Keep source buffers cached instead of reading them back over PCIe.
    d.pipe_buf_sys = true;
    d.pipe_native_only = true;
    d.pipe_draw = program_draw;
    d.pipe_dispatch = program_dispatch;
    d.pipe_raster_flush = flush_programs;
    d.pipe_caps = [](FbDev*, abi::PipeCaps& c) {
        c.level = uint32_t(abi::PipeLevel::kSm2);
        c.features = abi::kPipeFeatHw | abi::kPipeFeatVertexHw | abi::kPipeFeatNpot | abi::kPipeFeatCompute;
        c.features2 = abi::kPipeFeat2Glsl150 | abi::kPipeFeat2ProgramBatch;
        c.max_tex_size = 2048;
        c.max_fs_units = 8;
        c.max_targets = 1;
        c.max_attribs = 8;
        c.max_varyings = 8;
        c.max_cbuf_vec4s = 256;
        c.max_point_size = 0x43800000; // 256 pixels
        c.max_line_width = 0x3f800000;
        c.max_aniso = 1;
        c.target_align = 64;
        c.max_cs_threads = compute::kMaxWorkgroupThreads;
        c.max_cs_size_x = 1024;
        c.max_cs_size_y = 1024;
        c.max_cs_size_z = 64;
        c.max_cs_shared = compute::kMaxSharedBytes;
        c.max_cs_storage_bufs = compute::kMaxComputeSbufs;
    };
    // The server owns this IR until shader_free. No async work retains it.
    // The final code depends on the linked pair and bound vertex layout.
    d.pipe_shader_destroy = [](FbDev* fb, gpu::pipe::Shader* shader) {
        static_cast<Device*>(fb)->cache->invalidate(reinterpret_cast<const gpu::shader::Module*>(shader));
    };
    d.pipe_shader_create = [](FbDev* fb, const gpu::shader::Module& m) -> gpu::pipe::Shader* {
        using Stage = gpu::shader::Stage;
        if (m.stage == Stage::kCompute) {
            if (!m.images.empty() || !m.samplers.empty() || m.shared_bytes > compute::kMaxSharedBytes) {
                pipe_decline(*fb, "compute resources");
                return nullptr;
            }
            ++static_cast<Device*>(fb)->shaders;
            return reinterpret_cast<gpu::pipe::Shader*>(const_cast<gpu::shader::Module*>(&m));
        }
        if ((m.stage != Stage::kVertex && m.stage != Stage::kFragment) ||
            (m.stage == Stage::kVertex && !m.samplers.empty()) || !m.images.empty() || !m.sbufs.empty()) {
            pipe_decline(*fb, "program resources");
            return nullptr;
        }
        ++static_cast<Device*>(fb)->shaders;
        return reinterpret_cast<gpu::pipe::Shader*>(const_cast<gpu::shader::Module*>(&m));
    };
}

} // namespace fb::juniper
