// Intel Gen3 indirect triangle lists for the Pineview fixed-function pipe.
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#pragma once

namespace fb::i915 {

// A slab is fenced once, after its last draw. Never infer completion from
// PRB0_HEAD. If the next slab is busy, continue submitting inline triangles.
inline bool vertex_space(I915Dev* d, uint32_t bytes) {
    if (!d->ring_ready || d->base.hw_lost || bytes > d->kVertexBytes) return false;
    if (bytes <= d->kVertexBytes - d->vertex_used) return true;
    const auto next = (d->vertex_slot + 1u) % d->kVertexSlabs;
    if (d->vertex_fence[next] && !pineview_passed(&d->base, d->vertex_fence[next])) return false;
    // The smaller command stream no longer throttles render-ahead. When
    // requested, limit outstanding vertex data by checking an older slab
    // before issuing the next fence. Always retain the physical reuse check.
    const unsigned depth = (pnvtime::options >> 14) & 3u;
    if (depth) {
        const auto prior = (d->vertex_slot + d->kVertexSlabs - depth) % d->kVertexSlabs;
        const uint64_t token = d->vertex_fence[prior];
        if (token && !pineview_passed(&d->base, token)) {
            if (pnvtime::s.running) ++pnvtime::s.vertex_waits;
            pnvtime::Scope waiting(pnvtime::Space);
            for (unsigned spin = 0; !pineview_passed(&d->base, token); ++spin) {
                if (spin == 40000) return false; // fall back to inline commands
            }
        }
    }
    const uint64_t seq = submit_fence(d);
    if (!seq) return false;
    d->vertex_fence[d->vertex_slot] = seq;
    d->vertex_slot = next;
    d->vertex_used = 0;
    return true;
}

// Index only byte-identical transformed attributes. The cache is local to a
// single draw so a changed projection, colour or texture seam cannot alias.
// Keep the lookup in CPU memory, never read the write-combining aperture.
struct VertexRemap {
    static constexpr unsigned kWidth = 40, kCount = 3072;
    uint32_t rows[32][kWidth];
    uint16_t tag[32], index[kCount];

    uint32_t append(uint32_t* row, uint32_t stride, uint32_t i, uint32_t unique,
                    volatile uint32_t* dst, uint32_t& live) {
        const uint32_t slot = ((row[0] ^ (row[1] >> 7)) * 2654435761u) >> 27;
        if ((live & (1u << slot)) && !__builtin_memcmp(rows[slot], row, stride * 4u)) {
            index[i] = tag[slot];
            return unique;
        }
        live |= 1u << slot;
        index[i] = tag[slot] = static_cast<uint16_t>(unique);
        for (unsigned j = 0; j < stride; ++j)
            dst[unique * stride + j] = abi::cpu_to_le32(rows[slot][j] = row[j]);
        return unique + 1;
    }
};

template <typename F>
bool pineview_vertices(I915Dev* d, const Commands& c, uint32_t state, uint32_t stride,
                       uint32_t first, uint32_t n, F& vertex) {
    if (!n || stride < 5 || stride > VertexRemap::kWidth || n > VertexRemap::kCount ||
        n > d->kVertexBytes / (4u * stride) || (!d->vertex_probe && n * stride < 128)) return false;
    if (!vertex_space(d, n * stride * 4u)) return false;
    const uint32_t base = d->vertex_base + d->vertex_slot * d->kVertexBytes + d->vertex_used;
    auto* dst = d->base.pixels + base / 4u;
    const bool indexed = d->vertex_indexed && (pnvtime::options & 8192u);
    static VertexRemap remap; // single GPU service thread
    uint32_t unique = 0, live = 0;
    if (indexed) {
        uint32_t row[VertexRemap::kWidth];
        for (uint32_t i = 0; i < n; ++i) {
            uint32_t j = 0;
            auto put = [&](uint32_t value) { if (j < stride) row[j] = value; ++j; };
            vertex(first + i, put);
            if (j != stride) return false;
            unique = remap.append(row, stride, i, unique, dst, live);
        }
    } else {
        uint32_t j = 0;
        auto put = [&](uint32_t value) { if (j < n * stride) dst[j] = abi::cpu_to_le32(value); ++j; };
        for (uint32_t i = 0; i < n; ++i) vertex(first + i, put);
        if (j != n * stride) return false;
        unique = n;
    }
    const uint32_t bytes = unique * stride * 4u;
    if (!i915_ring_wait_space(d, state + 4u + (indexed ? (n + 1u) / 2u : 1u))) return false;
    i915_pipe_state(d, c);
    // LOAD_STATE_IMMEDIATE_1 S0/S1. S0 bit zero stays clear so changing
    // the vertex base also invalidates the hardware vertex cache.
    i915_ring_emit(d, 0x7d040031u);
    i915_ring_emit(d, base);
    i915_ring_emit(d, stride << 24 | stride << 16);
    i915_ring_emit(d, k3dCmdPrimitive | (1u << 23) | (indexed ? 1u << 17 : 0u) | n);
    if (indexed) {
        for (uint32_t i = 0; i < n; i += 2u)
            i915_ring_emit(d, remap.index[i] | (i + 1 < n ? uint32_t{remap.index[i + 1]} << 16 : 0u));
    } else i915_ring_emit(d, 0); // first vertex relative to S0
    i915_ring_commit(d); // publishes both WC uploads and ring commands
    d->vertex_used += (bytes + 63u) & ~63u;
    if (d->vertex_probe) ++d->vertex_probe_draws;
    if (pnvtime::s.running) {
        ++pnvtime::s.vbo_draws;
        pnvtime::s.vbo_bytes += bytes;
        pnvtime::s.vbo_reused += n - unique;
    }
    return true;
}

} // namespace fb::i915
