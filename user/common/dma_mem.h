// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
// Memory for DMA
#pragma once

#include "ring_client.h"

namespace usr {

constexpr uint64_t kDma32 = uint64_t{1} << 32; // limit for devices with 32-bit addresses

// Contiguous and cleared memory for a device, at an address that the kernel chooses.
struct DmaMem {
    uintptr_t va = 0;
    uint64_t  pa = 0;
    uint32_t  bytes = 0;

    bool alloc(abi::IoRing& ring, uint32_t n, uint64_t limit = 0, uint32_t flags = 0) {
        uint64_t at = 0;
        abi::Sqe q = make_sqe(abi::OpCode::kDmaAlloc, 0, 0, n, flags, 101);
        q.aux[0] = reinterpret_cast<uintptr_t>(&pa);
        q.aux[1] = reinterpret_cast<uintptr_t>(&at);
        q.aux[2] = limit;
        if (ring_call(ring, q) != 0 || !pa) return false;
        va = static_cast<uintptr_t>(at);
        bytes = n;
        return true;
    }
    // Only once the device has stopped
    void free(abi::IoRing& ring) {
        if (bytes) ring_call(ring, make_sqe(abi::OpCode::kUnmap, 0, va, bytes, 0, 101));
        *this = DmaMem{};
    }
};

} // namespace usr
