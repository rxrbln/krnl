// Shared contiguous DMA buffer allocation helper for userspace drivers
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "abi/ring.h"
#include "common/ring_client.h"

#include <stddef.h>
#include <stdint.h>

namespace usr {

struct DmaBuf {
    uint8_t* va    = nullptr;
    uint64_t pa    = 0;
    size_t   bytes = 0;

    explicit operator bool() const { return va != nullptr && bytes > 0; }
};

inline bool dma_alloc(abi::IoRing& ring, size_t bytes, DmaBuf& out,
                      uint32_t bdf = 0, uint32_t flags = 0) {
    out = {};
    if (bytes == 0 || bytes > 0x7FFFF000u) return false;
    uint64_t va = 0, pa = 0;
    abi::Sqe sq = make_sqe(abi::OpCode::kDmaAlloc, bdf, 0, static_cast<uint32_t>(bytes), flags, 72);
    sq.aux[0] = reinterpret_cast<uintptr_t>(&va);
    sq.aux[1] = reinterpret_cast<uintptr_t>(&pa);
    if (ring_call(ring, sq) != abi::kErrOk || va == 0) return false;
    out.va = reinterpret_cast<uint8_t*>(static_cast<uintptr_t>(va));
    out.pa = pa;
    out.bytes = bytes;
    return true;
}

inline void dma_free(abi::IoRing& ring, DmaBuf& buf) {
    if (!buf.va || buf.bytes == 0) return;
    (void)ring_call(ring, make_sqe(abi::OpCode::kUnmap, 0,
                                   reinterpret_cast<uintptr_t>(buf.va),
                                   static_cast<uint32_t>(buf.bytes), 0, 73));
    buf = {};
}

} // namespace usr
