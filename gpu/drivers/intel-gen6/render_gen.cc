// Intel Gen6 to Gen7.5: limits of the generations, choice of the 3D pipeline state and scratch memory
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "render_gen.h"

namespace fb::gen6 {

namespace {

const StateGen& gen(const Device& d) { return d.snb() ? kState60 : d.hsw() ? hsw::kState7 : ivb::kState7; }

} // namespace

const HwCaps& hw_caps(const Device& d) {
    static constexpr HwCaps kGen75 = {.samples = 1 | 4 | 8, .system_copies = true, .polygon_ids = false, .storage_range = 1u << 30,
                                      .raw_images = 4, .raw_range = 1u << 30, .gfx_stores = true, .late_sample_count = true, .sample_shading = true,
                                      .multi_viewport = true, .cull_distance = true, .stencil_views = true, .empty_samples = true, .stencil_target = true,
                                      .doubles = true, .double_fma = true, .statistics = true, .ps_count_shift = 2,
                                      .tessellation = true, .tess_domain = true, .vertex_streams = gpu::shader::kMaxVertexStreams,
                                      .native_layout = true, .color_shadows = false, .max_store = 1024};
    constexpr uint32_t kGt1Threads = 24, kGt2Threads = 60; // PRM volume 1 part 1, 3.2.1
    // PRM volume 4 part 1, 2.2.1 and 2.11.2.1.1 (surfaces), 2.12 (samplers, gather4), 3.9.2.1.1 (messages), volume 2 part 1,
    // 1.4.7 (a vertex URB entry has at most 5 x 128 bytes), 2.2.1 (restart), 8.1.11 (logic operations); gx60 for field widths
    static constexpr HwCaps kGen60 = {
        .max_dim = 8192, .max_layers = 512, .max_pitch = 1u << 17, .max_vs_rows = 10,
        .max_units = 16, .max_tiled_bytes = 8, .samples = 1 | 4,
        .surface_swizzle = false, .copy_consts = false, .system_copies = true,
        .int_borders = false, .edge_quads = false, .any_restart = false, .zs_combined = true, .zs_apart = true, .any_hiz = false,
        .logic_int = false, .gather = false, .ms_blocks = true,
        .polygon_ids = false, .raw_images = 16, .raw_range = 1u << 27, .vertex_storage = false, .early_rejects = true, .sample_shading = true, .multi_viewport = true,
        .cs_threads = kGt2Threads, .cs_indirect = false, .cull_distance = true, .stencil_views = true, .empty_samples = true, .statistics = true, .gs_loops = true, .gs_streams = true,
        .native_layout = true, .color_shadows = false, .max_store = 2048, .level_targets = false,
    };
    static constexpr HwCaps kGen60Gt1 = [] {
        HwCaps c = kGen60;
        c.cs_threads = kGt1Threads;
        return c;
    }();
    constexpr auto linear = [](HwCaps c) {
        c.native_layout = false;
        return c;
    };
    // Ivy Bridge (crocus_screen.c, IVB PRM): no channel selects or integer borders in surface and sampler states, restart
    // with all ones (volume 2 part 1, 3DSTATE_INDEX_BUFFER), no command streamer math for indirect counts, 16 samplers
    constexpr auto ivb = [](HwCaps c, uint32_t threads) {
        c.max_units = 16, c.surface_swizzle = c.int_borders = c.any_restart = c.cs_indirect = false;
        c.late_sample_count = c.tessellation = c.tess_domain = false, c.ps_count_shift = 0, c.cs_threads = threads;
        return c;
    };
    static constexpr HwCaps kGen70Gt1 = ivb(kGen75, 36), kGen70 = ivb(kGen75, 64); // max_cs_threads of the GT
    static constexpr HwCaps kCaps[5][2] = {{kGen75, linear(kGen75)}, {kGen60Gt1, linear(kGen60Gt1)}, {kGen60, linear(kGen60)},
                                           {kGen70Gt1, linear(kGen70Gt1)}, {kGen70, linear(kGen70)}};
    const uint32_t gt2 = d.chip->gt > 1;
    return kCaps[d.hsw() ? 0 : d.snb() ? 1 + gt2 : 3 + gt2][d.swizzled];
}

bool emit_draw(Device& d, Batch& b, const DrawSetup& s, bool next, const UrbRows& rows) { return gen(d).draw(d, b, s, next, rows); }

bool emit_compute(Device& d, Batch& b, const ComputeSetup& s) {
    return d.snb() ? compute60(d, b, s) : d.hsw() ? hsw::compute7(d, b, s) : ivb::compute7(d, b, s);
}

bool emit_hiz(Device& d, Batch& b, const HwSurf& depth, HizOp op, const HwSurf* stencil, uint8_t value, bool) {
    if (d.snb()) return emit_hiz60(d, b, depth, op, stencil, value);
    return d.hsw() ? hsw::emit_hiz7(d, b, depth, op, stencil, value) : ivb::emit_hiz7(d, b, depth, op, stencil, value);
}

void emit_finish(Device&, Batch&) {} // the fence behind every batch flushes

void timestamp(Device& d, Batch& b, uint64_t addr) { gen(d).timestamp(b, addr); }

bool emit_store(Device& d, Batch& b, uint64_t va, uint64_t pitch, const void* data, uint32_t row, uint32_t rows, bool first) {
    constexpr uint32_t kStore = 0x20u << 23 | 1u << 22; // MI_STORE_DATA_IMM to the global GTT
    if (first) gen(d).end_of_pipe(b);
    const auto* s = static_cast<const uint8_t*>(data);
    for (uint32_t r = 0; r < rows; ++r, va += pitch) {
        uint64_t at = va;
        for (uint32_t bytes = row, n; bytes; at += n * 4, bytes -= n * 4) {
            n = !(at & 7) && bytes >= 8 ? 2 : 1;
            uint32_t* p = b.dw(3 + n);
            if (!p) return false;
            p[0] = kStore | (1 + n), p[2] = static_cast<uint32_t>(at);
            for (uint32_t i = 0; i < n; ++i, s += 4) p[3 + i] = abi::rd_le32(s);
        }
    }
    return !b.oom;
}

// Grows a stage's scratch memory to what a program needs, before its batch is built. Haswell compute threads find theirs by
// subslice, 16 units in it and 8 threads in a unit, whether they exist or not (WaCSScratchSize), and have 2 KiB at least; on
// Ivy Bridge by thread (Mesa init_max_scratch_ids). On Gfx6 it is the same without subslices, and shared memory is a part
// for each workgroup that can run at the same time.
bool scratch_grow(Device& d, ScratchStage k, uint32_t need) {
    Render& r = *d.r3d;
    if (need <= r.scratch_thread[k]) return true;
    uint32_t threads[kScratchStages] = {}, bytes = k == kScratchCs ? 2048 : 1024;
    gen(d).threads(d, threads);
    threads[kScratchCs] = d.snb() ? eu::kCsScratchSlots : d.hsw() ? 128u * subslices(d) : hw_caps(d).cs_threads;
    threads[kScratchShared] = hw_caps(d).cs_threads;
    while (bytes < need) bytes *= 2;
    if (r.scratch[k]) {
        if (!gpu_idle(d)) return false;
        mem_free(d, r.scratch[k]);
        r.scratch_thread[k] = 0;
    }
    r.scratch[k] = driver_alloc(d, uint64_t{bytes} * threads[k]);
    if (!r.scratch[k]) return false;
    r.scratch_thread[k] = bytes;
    return true;
}

bool scratch_ready(Device& d, const DrawSetup& s) {
    return scratch_grow(d, kScratchVs, s.vs->prog.scratch) && scratch_grow(d, kScratchFs, s.fs->prog.scratch) &&
           scratch_grow(d, kScratchGs, s.gs ? s.gs->prog.scratch : 0) &&
           scratch_grow(d, kScratchHs, s.tcs ? s.tcs->prog.scratch : 0) &&
           scratch_grow(d, kScratchDs, s.tes ? s.tes->prog.scratch : 0);
}

} // namespace fb::gen6
