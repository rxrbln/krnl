// Host test of Intel VT-d legacy root and context tables.
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include <cassert>
#include <cstring>

#include "../hal/common/x86_vtd.h"

namespace {
using Vtd = hal::x86::IntelVtd;
alignas(4096) uint64_t pages[12][512];
size_t used, limit = 12;

hal::PhysAddr allocate() {
    if (used == limit) return 0;
    auto* page = pages[used++];
    std::memset(page, 0xff, 4096);
    return reinterpret_cast<uintptr_t>(page);
}

uint64_t* root(const Vtd::Unit& u) {
    return reinterpret_cast<uint64_t*>(u.root_pa);
}

uint64_t* context(const Vtd::Unit& u, unsigned bus) {
    const auto entry = root(u)[bus * 2];
    assert((entry & 4095) == 1 && root(u)[bus * 2 + 1] == 0);
    return reinterpret_cast<uint64_t*>(entry - 1);
}
} // namespace

int main() {
    Vtd v{};
    v.alloc_page = allocate;
    v.unit_count = 2;
    v.ready = true;
    for (unsigned i = 0; i < v.unit_count; ++i) {
        auto& u = v.units[i];
        u.coherent = u.has_pt = u.te_enabled = true;
        u.agaw48 = i == 0;
        u.root_pa = allocate();
        assert(v.init_root(u, false));
        for (unsigned bus = 0; bus < 256; ++bus) {
            auto* ctx = context(u, bus);
            assert(ctx == context(u, 0));
            for (unsigned df = 0; df < 256; ++df) {
                assert(ctx[df * 2] == 9);
                assert(ctx[df * 2 + 1] == (u.agaw48 ? 0x102u : 0x101u));
            }
        }
    }
    assert(used == 4);
    // Fail the second unit's allocation. Neither unit may have switched
    // the requester into a domain, and retry must still be possible.
    const auto dom = v.create_domain();
    assert(dom >= 0);
    limit = used + 1;
    assert(!v.attach_device(dom, 0x6c00));
    assert(!v.is_device_attached(0x6c00));
    for (unsigned i = 0; i < v.unit_count; ++i) assert(context(v.units[i], 0x6c)[0] == 9);
    limit = 12;
    // Use scratch memory for the command registers. Only table contents
    // are tested here, not hardware completion of invalidations.
    for (unsigned i = 0; i < v.unit_count; ++i) v.units[i].mmio_pa = allocate();
    assert(v.attach_device(dom, 0x6c00));
    for (unsigned i = 0; i < v.unit_count; ++i) {
        auto& u = v.units[i];
        assert(context(u, 0x6c)[0] == (v.domains[dom].root_pa | 1));
        assert(context(u, 0x6c)[2] == 9);
        assert(context(u, 0)[0] == 9 && context(u, 0xff)[0] == 9);
    }
    v.detach_device(0x6c00);
    for (unsigned i = 0; i < v.unit_count; ++i) assert(context(v.units[i], 0x6c)[0] == 9);

    Vtd::Unit u{};
    u.coherent = u.has_pt = true;
    u.root_pa = allocate();
    limit = used;
    assert(!v.init_root(u, false));
    limit = 12;
    assert(v.init_root(u, true));
    assert(context(u, 0)[0] == 9);
    for (unsigned bus = 1; bus < 256; ++bus) assert(root(u)[bus * 2] == 0);
    u.has_pt = false;
    assert(v.init_root(u, false));
    for (unsigned i = 0; i < 512; ++i) assert(root(u)[i] == 0);
}
