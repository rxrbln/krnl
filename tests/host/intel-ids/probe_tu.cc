// Host test helper: the PCI driver tables of probe.cc
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#include "common/ring_client.h"
#include "drivers/probe.cc"
#include "ids.h"
#include <stdio.h>

// The kernel side of the ring: every request succeeds except kDevMap, whose BAR mask is kept, so no probe runs
static uint64_t g_devmap_wc = ~0ull;
intptr_t abi::sys_ring_enter(IoRing* ring, uintptr_t) {
    for (; ring->sq_head != ring->sq_tail; ++ring->sq_head) {
        const Sqe& q = ring->sq[ring->sq_head & ring->mask];
        const bool map = q.opcode == static_cast<uint8_t>(OpCode::kDevMap);
        if (map) g_devmap_wc = q.aux[1];
        ring->cq[ring->cq_tail & ring->mask] = Cqe{};
        ring->cq[ring->cq_tail & ring->mask].user_data = q.user_data;
        ring->cq[ring->cq_tail & ring->mask].result = map ? kErrInval : 0;
        ++ring->cq_tail;
    }
    return 0;
}

namespace fb {
size_t intel_table(IntelEntry* out, size_t max) {
    size_t n = 0;
    for (const auto& e : kNativeGpuDrivers)
        if (e.vendor == abi::kPciVendIntel && n < max) out[n++] = {e.device, e.probe};
    return n;
}
Probe intel_dispatch(uint16_t device) { return intel_probe_for(device); }
Probe nvidia_dispatch() { return probe_nv_pci; }
uint32_t wc_mask(uint16_t vendor, uint16_t device, Probe probe) {
    abi::IoRing ring{};
    usr::ring_init(ring);
    char ln[32];
    snprintf(ln, sizeof(ln), "00:02.0 %04x %04x", vendor, device);
    g_devmap_wc = ~0ull;
    (void)map_and_probe(ring, ln, probe);
    return static_cast<uint32_t>(g_devmap_wc);
}
} // namespace fb
