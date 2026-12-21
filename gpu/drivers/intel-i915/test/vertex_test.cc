// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
// Host-only command tests. Build with -Iinclude -Iuser -Igpu -Ii2c.
#include "drivers/intel-i915/i915_internal.h"
#include <cassert>
#include <cstdio>

namespace fb::i915 {
static uint32_t kicks, reserved;
static uint64_t retired;

bool i915_ring_wait_space(I915Dev*, uint32_t dw) { reserved = dw; return true; }
void i915_ring_commit(I915Dev*) { ++kicks; }
bool pineview_passed(FbDev*, uint64_t seq) { return seq <= retired; }
uint64_t submit_fence(I915Dev* d) { return ++d->fence_seq; }
void i915_pipe_state(I915Dev*, const Commands&) {}
} // namespace fb::i915

int main() {
    using namespace fb::i915;
    static I915Dev d;
    static uint32_t aperture[(4096 + d.kVertexSlabs * d.kVertexBytes) / 4];
    static uint32_t commands[kRingDwords];
    d.base.pixels = aperture;
    d.gen = I915Gen::kPnv;
    d.ring_ready = d.lvds_active = d.vertex_probe = true;
    d.ring_va = reinterpret_cast<uintptr_t>(commands);
    d.vertex_base = 4096;
    Commands state{};
    auto vertex = [](unsigned i, auto& put) {
        // 0 and 2 are byte identical. 1 has the same position but differs in colour.
        put(1u), put(2u), put(3u), put(4u), put(5u + (i & 1u));
    };
    auto command = [](unsigned i) { return abi::le32_to_cpu(commands[i]); };
    pnvtime::s.running = true;
    pnvtime::options = 1024;
    assert(pineview_vertices(&d, state, 0, 5, 0, 3, vertex));
    assert(kicks == 1 && reserved == 5 && d.vertex_used == 64);
    assert(command(0) == 0x7d040031u && command(1) == 4096 && command(2) == 0x05050000u);
    assert(command(3) == 0x7f800003u && command(4) == 0);
    assert(abi::le32_to_cpu(aperture[1024 + 9]) == 6);
    // Two different positions hash to different entries. Check duplicate
    // reuse and the zero high half of the final odd packed index.
    auto indexed = [](unsigned i, auto& put) {
        put(i & 1u), put(2u), put(3u), put(4u), put(5u);
    };
    d.vertex_indexed = true;
    pnvtime::options |= 8192u;
    assert(pineview_vertices(&d, state, 0, 5, 0, 3, indexed));
    assert(kicks == 2 && reserved == 6 && d.vertex_used == 128);
    assert(command(6) == 4160 && command(8) == 0x7f820003u);
    assert(command(9) == 0x10000u && command(10) == 0 && pnvtime::s.vbo_reused == 1);
    assert(pineview_vertices(&d, state, 0, 5, 0, 3, vertex));
    assert(command(15) == 0x10000u && command(16) == 2 && pnvtime::s.vbo_reused == 1);
    assert(!pineview_vertices(&d, state, 0, 40, 0, 3000, vertex));
    assert(!pineview_vertices(&d, state, 0, 6, 0, 3, vertex));
    assert(kicks == 3 && d.vertex_used == 192);
    d.vertex_slot = d.kVertexSlabs - 1;
    d.vertex_used = d.kVertexBytes;
    d.vertex_fence[0] = d.fence_seq = 7;
    assert(!vertex_space(&d, 64) && d.vertex_used == d.kVertexBytes);
    retired = 7;
    assert(vertex_space(&d, 64) && !d.vertex_used && !d.vertex_slot);
    assert(d.vertex_fence[d.kVertexSlabs - 1] == 8);
    pnvtime::options |= 16384u;
    d.vertex_used = d.kVertexBytes;
    assert(!vertex_space(&d, 64) && d.vertex_slot == 0 && d.fence_seq == 8);
    assert(pnvtime::s.vertex_waits == 1);
    retired = 8;
    assert(vertex_space(&d, 64) && d.vertex_slot == 1 && d.vertex_fence[0] == 9);
    puts("Pineview vertex stream tests passed");
}
