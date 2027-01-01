// Indexed GP vertex jobs within a programmable Mali-400 render pass
// Copyright (C) 2026-2027 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#pragma once

// Included in mali_render.cc inside the device namespace. CPU and GP draws share
// the PP state array. Keep the index range and face culling per draw.
struct TextureVertex {
    static_assert(PpAux::kVertices <= VertexJob::kCapacity);
    // Textured draws send all varyings to PpAux, leaving the simple
    // color output bank free for their 16-bit PLBU indices. The bank
    // is reusable as soon as binning retires, just like the GP inputs.
    static constexpr unsigned kIndices = kDmaSize / sizeof(uint16_t);
    struct Range {
        unsigned index, count, vertices, cull;
    } ranges[kMaxPpDraws]{};
    Inputs in;
    P::Rect grid{};
    // Switching between one and several textures often changes the VS.
    // Each entry still verifies the entire shader and folded uniforms.
    static constexpr unsigned kLayouts = gp::Compiler::kMaxVaryings;
    gp::Compiler variants[2 * kLayouts];
    unsigned active[kLayouts]{};
    struct Upload { uint64_t revision; uint32_t va; } uploads[2 * kLayouts]{};
    // A perspective draw spanning a broad depth range usually requires
    // clipping. After repeated failures, periodically sample this layout
    // again instead of assembling both GP and CPU geometry for every draw.
    unsigned misses[2 * kLayouts]{};
    gpu::Vec<Vertex> vertices;
    gpu::Vec<float> extra;

    bool prepare(const P::State& st, const P::Draw& draw, const pp::CompiledFragment& fs,
                 gpu::sw::RasterBatch& batch) {
        namespace fm = gpu::fmath;
        const auto& vp = st.vp;
        if (!vertex.ready || vertex.draws >= VertexJob::kDraws || !st.vs_ir || !st.fs_ir || st.count_stats ||
            !fs.varying_count || fs.varying_count > gp::Compiler::kMaxVaryings ||
            fs.varying_count != (batch.selected ? batch.selected : st.fs_ir->inputs.size()) ||
            (st.rs.flags & abi::kPipeRsTwoSide) || st.rs.cull == abi::PipeCull::kFrontAndBack ||
            !(vp.w > 0 && (vp.h > 0 || vp.h < 0) && vp.znear >= 0 && vp.znear <= 1 && vp.zfar >= 0 && vp.zfar <= 1))
            return false;

        // Keep a second program per layout for interleaved shaders. The
        // selector is only a hint. specialize() still checks all bindings.
        const auto layout = fs.varying_count - 1;
        auto& slot = active[layout];
        const auto& last = variants[layout + slot];
        if (last.cached && !gp::Compiler::same(last.code, st.vs_ir->code))
            slot ^= kLayouts;
        auto& compiler = variants[layout + slot];
        const auto& c = st.color[0];
        const P::Rect sc = st.scissor_en ? st.scissor : P::Rect{0, 0, c.width, c.height};
        if (sc.x >= c.width || sc.y >= c.height || sc.w > c.width - sc.x || sc.h > c.height - sc.y) return false;
        const float x0 = fm::max(sc.x, fm::ceil(vp.x - 0.5f));
        const float y0 = fm::max(sc.y, fm::ceil(fm::min(vp.y, vp.y + vp.h) - 0.5f));
        const float x1 = fm::min(sc.x + sc.w, fm::ceil(vp.x + vp.w - 0.5f));
        const float y1 = fm::min(sc.y + sc.h, fm::ceil(fm::max(vp.y, vp.y + vp.h) - 0.5f));
        if (!(x0 < x1 && y0 < y1 && x1 - x0 <= 4096 && y1 - y0 <= 4096)) return false;
        const P::Rect clip{uint32_t(x0), uint32_t(y0), uint32_t(x1 - x0), uint32_t(y1 - y0)};
        // Transform into the enclosing tile grid. The viewport and PLBU
        // scissor still bound this draw, even if the pass splits before it.
        grid = clip;
        if (pass.draws && RenderPass::same(pass.color, c) && contains(pass.batch.clip, clip)) {
            grid = pass.batch.clip;
        } else {
            for (const auto& t : colors)
                if (t.linear && RenderPass::same(t.surface, c) && contains(t.region, clip)) grid = t.region;
        }
        unsigned flat = 0;
        // Match the same ordered subset used by the shared geometry path.
        // The original shader may also export flat integer flags that the
        // fragment specializer has already resolved for this draw.
        S::Io inputs[gp::Compiler::kMaxVaryings]{};
        for (unsigned i = 0; i < fs.varying_count; ++i) {
            const unsigned index = batch.selected ? batch.selection[i] : i;
            if (index >= st.fs_ir->inputs.size()) return false;
            inputs[i] = st.fs_ir->inputs[index];
            const auto& io = inputs[i];
            if (fs.varying_inputs[i] != i || io.interp == S::Interp::kNoPerspective) return false;
            if (io.interp == S::Interp::kFlat || (io.sem == S::Sem::kColor && (st.rs.flags & abi::kPipeRsFlatShade)))
                flat |= 1u << i;
        }
        if (flat && (st.rs.flags & abi::kPipeRsFlatFirst) &&
            (draw.prim == abi::PipePrim::kQuads || draw.prim == abi::PipePrim::kQuadStrip)) return false;

        const unsigned remaining = kIndices - ((vertex.indices + 31u) & ~31u);
        const unsigned limit = remaining < PpAux::kVertices ? remaining : PpAux::kVertices;
        if (limit < 3 || draw.instances != 1 || draw.count < 3 || draw.count > UINT16_MAX ||
            !compiler.specialize(st, inputs, fs.varying_count, flat != 0, grid, flat) || !vertex.fits(compiler)) return false;

        auto& rejected = misses[layout + slot];
        const bool perspective = !compiler.constant(compiler.position[3]);
        if (perspective && rejected >= 3) {
            if (++rejected < 6) return false;
            rejected = 3;
        }
        auto prove = [&](const P::Draw& part) {
            if (!in.prepare(st, part, flat != 0, limit, compiler.used_inputs)) return false;
            if (compiler.projective()) return compiler.prove_matrix(in);
            gp::AttributeBounds measured;
            return measured.measure(in, flat != 0) && compiler.prove(measured);
        };
        // Only pay for a prefix probe after a recent clipping failure.
        // A successful prefix never replaces the complete draw proof.
        if (rejected && draw.count >= 64 && (!draw.indexed || !st.ib.restart) && perspective) {
            auto prefix = draw;
            prefix.count = 6;
            if (!prove(prefix)) {
                ++rejected;
                return false;
            }
        }
        if (!prove(draw) || !vertex.reserve(device, in.data.size() * sizeof(float))) {
            if (perspective) ++rejected;
            return false;
        }
        if (perspective) rejected = 0;

        // A bounding triangle feeds only Coverage::mark and raster32::bounds.
        // The PLBU consumes the actual GP positions and indices, never this
        // conservative envelope. Leave one pixel for GP rounding at each edge.
        const auto& bx = compiler.bounds[0];
        const auto& by = compiler.bounds[1];
        if (bx.lo < float(grid.w) - 4096 || by.lo < float(grid.h) - 4096) return false;
        const float l = fm::max(x0, grid.x + bx.lo - 1), t = fm::max(y0, grid.y + by.lo - 1);
        const float r = fm::min(x1, grid.x + bx.hi + 1), b = fm::min(y1, grid.y + by.hi + 1);
        // A proven envelope wholly outside the scissor has no samples.
        // Signal an empty draw without running the vertex shader again
        // on the CPU. Keep unordered bounds on the fallback path.
        if (l >= r || t >= b) {
            batch.vertices.clear();
            return true;
        }
        if (!(l < r && t < b) || !batch.vertices.resize(3)) return false;
        batch.clip = clip;
        batch.vertices[0] = {l, t, 0, 1, {}};
        batch.vertices[1] = {r, t, 0, 1, {}};
        batch.vertices[2] = {l, b, 0, 1, {}};
        return true;
    }

    unsigned size() const { return in.data.size() / (4 * in.attribs); }

    void append(const P::State& st, unsigned first, unsigned nvars) {
        const bool ccw = st.rs.flags & abi::kPipeRsFrontCcw;
        unsigned cull = 0;
        if (st.rs.cull == abi::PipeCull::kBack) cull = ccw ? 0x20000 : 0x40000;
        if (st.rs.cull == abi::PipeCull::kFront) cull = ccw ? 0x40000 : 0x20000;
        vertex.resident.clear(); // the simple path caches the same input and element storage
        vertex.indices = (vertex.indices + 31u) & ~31u;
        ranges[pass.draws] = {vertex.indices, unsigned(in.indices.size()), size(), cull};
        auto* dst = reinterpret_cast<uint8_t*>(vertex.colors);
        for (unsigned i : in.indices) abi::wr_le16(dst + 2 * vertex.indices++, i);
        ++vertex.uploads;
        // PP reserves a maximum-width span for each draw. GP output within
        // the span is tightly interleaved with the draw's actual stride.
        vertex.vertices = first;
        const auto base = PpAux::kVaryingVa + first * (pp::kMaxVaryings - nvars) * 16u;
        // Keep code addresses local to this GP submission. Rebinding
        // uniforms leaves code intact, but specialization may replace it
        // even on a draw that later falls back to CPU clipping.
        if (!vertex.draws) for (auto& u : uploads) u = {};
        const auto slot = nvars - 1 + active[nvars - 1];
        const auto& compiler = variants[slot];
        auto& upload = uploads[slot];
        // Pixel processing can still consume positions after binning.
        // Keep them in the same staging set as their varyings so the
        // next GP job cannot overwrite the preceding frame's vertices.
        upload.va = vertex.append(compiler.program, compiler.words, compiler.nwords, in.data.data(), in.attribs,
                                  size(), nvars, base, pp_aux.va(pp_aux.mem->positions),
                                  upload.revision == compiler.revision ? upload.va : 0);
        upload.revision = compiler.revision;
    }
};

TextureVertex texture_vertex;

void emit_textured(Commands& cmd, unsigned i, const P::Rect& area) {
    const auto x = area.x, y = area.y;
    // Reload rectangles use the entire target. Apply each draw's scissor
    // afterwards, including when a nested viewport returns to full size.
    if (pass.draws) {
        const auto& r = pass.clips[i];
        const unsigned l = r.x > x ? r.x : x, t = r.y > y ? r.y : y;
        const unsigned right = r.x + r.w < x + area.w ? r.x + r.w : x + area.w;
        const unsigned bottom = r.y + r.h < y + area.h ? r.y + r.h : y + area.h;
        if (right <= l || bottom <= t) return;
        cmd.scissor({l - x, t - y, right - l, bottom - t});
    }
    const uint32_t state = pp_aux.va(pp_aux.mem->states[i].custom_state);
    const unsigned first = pass.draws ? pass.positions[i] : 0;
    const auto& g = texture_vertex.ranges[i];
    if (!pass.draws || !g.count) {
        const unsigned start = pass.draws ? pass.starts[i] : 0;
        const unsigned end = pass.draws ? pass.starts[i + 1] : pass.batch.vertices.size();
        cmd.triangles_pp(pass.batch.vertices.data() + start, end - start, x, y, state, first);
        return;
    }
    uint32_t pos = pp_aux.va(pp_aux.mem->positions[first]);
    const auto& clip = pass.batch.clip;
    if (clip.x != x || clip.y != y) {
        // Window-local binning only changes the origin. Retain the original
        // GP positions for subsequent windows, and keep varyings on the GPU.
        const float dx = float(clip.x) - x, dy = float(clip.y) - y;
        for (unsigned j = first; j < first + g.vertices; ++j) {
            const auto* src = pp_aux.mem->positions[j];
            auto* dst = vertex.positions[j];
            dst[0] = cpu_to_le32(bits(gpu::fmath::from_bits(abi::le32_to_cpu(src[0])) + dx));
            dst[1] = cpu_to_le32(bits(gpu::fmath::from_bits(abi::le32_to_cpu(src[1])) + dy));
            dst[2] = src[2];
            dst[3] = src[3];
        }
        pos = VertexJob::kPosition + first * 16u;
    }
    cmd.draw_pp(g.count, g.cull, state, pos, VertexJob::kColorOut + 2 * g.index);
}
