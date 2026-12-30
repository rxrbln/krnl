// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
// A DMA ring of the kernel (abi::DmaRing) with its memory: a device fills or empties it part by part and does not stop
#pragma once

#include "ring_client.h"

namespace usr {

struct DmaStream {
    uint8_t* mem = nullptr;
    const volatile abi::DmaRingState* state = nullptr; // behind the parts
    uint32_t part = 0, parts = 0, channel = 0, shm = 0;
    uint32_t seen = 0, pos = 0;
    uint32_t lost = 0; // parts that the program came too late for

    // channel: its interrupt, which the caller has claimed. flags: abi::DmaRingFlags. Cached memory is for data from the device
    // that the program reads itself. Data for the device goes to mem first.
    int32_t open(abi::IoRing& ring, uint32_t irq, uint32_t flags, uint32_t part_bytes, uint32_t count, bool cached = false) {
        const uint32_t at = (part_bytes * count + 31u) & ~31u;
        uint64_t phys = 0; // only the kernel needs it
        abi::Sqe q = make_sqe(abi::OpCode::kShmCreate, 0, 0, at + sizeof(abi::DmaRingState), abi::kShmDma, 199);
        q.aux[0] = reinterpret_cast<uintptr_t>(&phys);
        const int32_t id = ring_call(ring, q);
        if (id <= 0) return id ? id : abi::kErrNoMem;
        shm = static_cast<uint32_t>(id), channel = irq, part = part_bytes, parts = count;
        mem = reinterpret_cast<uint8_t*>(shm_map(ring, shm, 0, cached ? 0u : uint32_t{abi::kMapWc}));
        state = reinterpret_cast<const volatile abi::DmaRingState*>(mem + at);
        how = flags;
        if (mem) return abi::kErrOk;
        shm_unmap(ring, shm);
        return abi::kErrNoMem;
    }
    int32_t start(abi::IoRing& ring) {
        const abi::DmaRing a{shm, how, 0, part, parts, static_cast<uint32_t>(reinterpret_cast<uintptr_t>(state) - reinterpret_cast<uintptr_t>(mem))};
        seen = pos = lost = 0;
        return ring_call(ring, make_sqe(abi::OpCode::kDmaRing, channel, reinterpret_cast<uintptr_t>(&a), sizeof(a), abi::kDmaRingOpen, 199));
    }
    void stop(abi::IoRing& ring) { ring_call(ring, make_sqe(abi::OpCode::kDmaRing, channel, 0, 0, abi::kDmaRingClose, 199)); }
    void close(abi::IoRing& ring) {
        stop(ring);
        shm_unmap(ring, shm);
        *this = {};
    }

    // Until the next interrupt: > 0, or kErrAgain after so many ms
    int32_t wait(abi::IoRing& ring, uint32_t ms) { return ring_call(ring, make_sqe(abi::OpCode::kIrqWait, channel, 0, 0, ms, 199)); }
    // The oldest part that the device is through with, once each; nullptr: none. It has parts - 1 times the time of a part to be used.
    uint8_t* next() {
        const uint32_t ready = __atomic_load_n(&state->done, __ATOMIC_ACQUIRE) - seen;
        if (ready == 0) return nullptr;
        const uint32_t skip = ready < parts ? 0u : ready - parts + 1u;
        lost += skip, seen += skip + 1u;
        uint8_t* const p = mem + (pos + skip) % parts * part;
        pos = (pos + skip + 1u) % parts;
        return p;
    }

private:
    uint32_t how = 0;
};

} // namespace usr
