// Intel Gen6 to Gen7.5: limits of the generations, choice of the 3D pipeline state and scratch memory
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "render_gen.h"

namespace fb::gen6 {

namespace {

const StateGen& gen(const Device& d) { return d.snb() ? kState60 : kState75; }

} // namespace

const HwCaps& hw_caps(const Device& d) {
    static constexpr HwCaps kGen75 = {.samples = 1 | 4 | 8, .system_copies = true, .polygon_ids = false, .storage_range = 1u << 30,
                                      .raw_images = 4, .raw_range = 1u << 30, .gfx_stores = true, .stencil_views = true,
                                      .empty_samples = true, .native_layout = true, .max_store = 1024};
    constexpr uint32_t kGt1Threads = 24, kGt2Threads = 60; // PRM volume 1 part 1, 3.2.1
    // crocus_screen.c, genxml field widths; a vertex URB entry has at most 5 x 128 bytes
    static constexpr HwCaps kGen60 = {
        .max_dim = 8192, .max_layers = 512, .max_pitch = 1u << 17, .max_vs_rows = 10,
        .max_units = 16, .max_tiled_bytes = 8, .samples = 1 | 4,
        .cube_arrays = false, .surface_swizzle = false, .copy_consts = false, .system_copies = true,
        .any_restart = false, .zs_combined = true, .logic_int = false, .gather = false, .ms_blocks = true,
        .polygon_ids = false, .raw_images = 16, .cs_threads = kGt2Threads, .cs_indirect = false, .stencil_views = true,
        .empty_samples = true, .gs_streams = true, .max_store = 2048,
    };
    static constexpr HwCaps kGen60Gt1 = [] {
        HwCaps c = kGen60;
        c.cs_threads = kGt1Threads;
        return c;
    }();
    return !d.snb() ? kGen75 : d.chip->gt == 1 ? kGen60Gt1 : kGen60;
}

bool emit_draw(Device& d, Batch& b, const DrawSetup& s, bool next, const UrbRows& rows) { return gen(d).draw(d, b, s, next, rows); }

bool emit_compute(Device& d, Batch& b, const ComputeSetup& s) { return d.snb() ? compute60(d, b, s) : compute75(d, b, s); }

bool emit_hiz(Device& d, Batch& b, const HwSurf& depth, HizOp op, const HwSurf* stencil, uint8_t value, bool) {
    return !d.snb() && emit_hiz75(d, b, depth, op, stencil, value);
}

void emit_finish(Batch&) {} // the fence behind every batch flushes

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

// Grows a stage's scratch memory to what a program needs, before its batch is built. Compute threads find theirs by subslice,
// 16 units in it and 8 threads in a unit, whether they exist or not (WaCSScratchSize), and have 2 KiB at least. On Gfx6 it is
// the same without subslices, and shared memory is a part for each workgroup that can run at the same time.
bool scratch_grow(Device& d, ScratchStage k, uint32_t need) {
    Render& r = *d.r3d;
    if (need <= r.scratch_thread[k]) return true;
    uint32_t threads[kScratchStages] = {}, bytes = k == kScratchCs ? 2048 : 1024;
    gen(d).threads(d, threads);
    threads[kScratchCs] = d.snb() ? eu::kCsScratchSlots : 128u * subslices(d), threads[kScratchShared] = hw_caps(d).cs_threads;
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
           scratch_grow(d, kScratchGs, s.gs ? s.gs->prog.scratch : 0);
}

} // namespace fb::gen6
