// Memory for a ring of samples, which programs and the hardware can share
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "common/ring_client.h"
#include "drivers/snd_drv.h"

namespace snd {

using usr::RingSize;

constexpr uint32_t kRingRoom = 64u * 1024u;

inline void init_ring(uintptr_t va, uint32_t bits) {
    *reinterpret_cast<abi::PcmRing*>(va) = abi::PcmRing{};
    pcm_fill_silence(reinterpret_cast<void*>(va + abi::kPcmRingData), kRingRoom, bits);
}

class RingMem {
public:
    RingMem() = default;
    RingMem(const RingMem&) = delete;
    RingMem& operator=(const RingMem&) = delete;

    // For the hardware if dma is set, else for the server only; client: the process that may map it, too
    bool create(abi::IoRing& ring, bool dma, uint64_t limit, uint32_t bits, uint32_t client = 0) {
        constexpr uint32_t kBytes = abi::kPcmRingData + kRingRoom;
        int32_t id = 0;
        if (dma) {
            abi::Sqe s = usr::make_sqe(abi::OpCode::kShmCreate, client, 0, kBytes, abi::kShmDma, 270);
            s.aux[0] = reinterpret_cast<uintptr_t>(&_pa), s.aux[2] = limit;
            id = usr::ring_call(ring, s);
        }
        if (id <= 0) _pa = 0, id = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kShmCreate, client, 0, kBytes, abi::kShmPrivate, 271));
        if (id <= 0) return false;
        _id = static_cast<uint32_t>(id);
        _va = usr::shm_map(ring, _id);
        if (!_va) return release(ring), false;
        init_ring(_va, bits);
        return true;
    }
    void release(abi::IoRing& ring) {
        if (_id) (void)usr::shm_unmap(ring, _id);
        _id = 0, _va = 0, _pa = 0;
    }

    explicit operator bool() const { return _va != 0; }
    uint32_t id() const { return _id; }
    abi::PcmRing& header() const { return *reinterpret_cast<abi::PcmRing*>(_va); }
    uint8_t* data() const { return reinterpret_cast<uint8_t*>(_va + abi::kPcmRingData); }
    uint64_t pa() const { return _pa ? _pa + abi::kPcmRingData : 0; } // 0: not for the hardware

private:
    uint32_t _id = 0;
    uintptr_t _va = 0;
    uint64_t _pa = 0;
};

} // namespace snd
