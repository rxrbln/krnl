// Ingenic JZ4780 PDMA: a channel that goes round a ring of memory for a device FIFO
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
//
// JZ4780 Programming Manual chapter 23; Linux drivers/dma/dma-jz4780.c. The HAL switches the controller on. A channel
// has registers of its own and the doorbell takes set bits only, so drivers in several processes can share it.

#pragma once

#include <stdint.h>

#include "abi/endian.h"

namespace usr::pdma {

// Channels of all drivers. 0 and 1 are special ones of the BCH engine and the NEMC; below 4 comes the highest priority.
enum Channel : uint32_t { kChannelAicTx = 4, kChannelAicRx = 5 };
enum Request : uint32_t { kRequestAicTx = 6, kRequestAicRx = 7 }; // table 23-3

struct Io {
    uint32_t (*read)(uintptr_t addr) = nullptr; // little endian
    void (*write)(uintptr_t addr, uint32_t v) = nullptr;
    void (*delay_us)(uint32_t us) = nullptr;
};

inline constexpr uint32_t kDsa = 0x00, kDta = 0x04, kDtc = 0x08, kDrt = 0x0C, kDcs = 0x10, kDcm = 0x14, kDda = 0x18;
inline constexpr uint32_t kChannelStep = 0x20, kDoorbellSet = 0x100C;
inline constexpr uint32_t kDcsEnable = 1u << 0, kDcsHalt = 1u << 2, kDcsEnd = 1u << 3, kDcsAddressError = 1u << 4;
inline constexpr uint32_t kDcmLink = 1u << 0, kDcmUnit32 = 4u << 8, kDcmPorts16 = 2u << 14 | 2u << 12;
inline constexpr uint32_t kDcmSourceMoves = 1u << 23, kDcmTargetMoves = 1u << 22;
inline constexpr uint32_t kCountMask = 0xFFFFFFu;

// 16-bit samples, 32 bytes for each request of the device. Ring and offsets are multiples of kUnit.
class Ring {
public:
    static constexpr uint32_t kUnit = 32, kDescBytes = 32; // two descriptors, not over a 4 KiB boundary

    struct Setup {
        uintptr_t regs = 0;
        Channel channel = kChannelAicTx;
        Request request = kRequestAicTx;
        bool to_device = true;
        uint32_t fifo = 0; // physical
        volatile uint32_t* desc = nullptr;
        uint32_t desc_pa = 0;
    };

    void init(const Io& io, const Setup& s) { _io = io, _s = s, _at = s.regs + s.channel * kChannelStep; }

    // Both descriptors end where the ring ends, so that the count alone tells the position whichever of them runs.
    void start(uint32_t ring, uint32_t bytes, uint32_t from) {
        _bytes = bytes;
        describe(0, ring, from), describe(1, ring, 0);
        __atomic_thread_fence(__ATOMIC_SEQ_CST); // the descriptors are in memory
        w(kDcs, 0);
        w(kDrt, _s.request);
        w(kDtc, (bytes - from) / kUnit); // the controller sets it late
        w(kDda, _s.desc_pa);
        _io.write(_s.regs + kDoorbellSet, 1u << _s.channel);
        w(kDcs, kDcsEnable);
    }

    // The offset that is transferred next
    uint32_t position() const { return (_bytes - (r(kDtc) & kCountMask) * kUnit) % _bytes; }
    bool failed() const { return r(kDcs) & (kDcsHalt | kDcsAddressError); }

    bool stop() {
        w(kDcs, r(kDcs) & ~kDcsEnable);
        bool ended = false;
        for (uint32_t us = 0; us < kStopUs && !ended; ++us) {
            ended = !(r(kDcs) & kDcsEnable); // manual 23.4.5, note 2
            if (!ended) _io.delay_us(1);
        }
        w(kDcs, 0);
        return ended;
    }

private:
    static constexpr uint32_t kStopUs = 1000;

    uint32_t r(uint32_t reg) const { return _io.read(_at + reg); }
    void w(uint32_t reg, uint32_t v) const { _io.write(_at + reg, v); }

    void describe(uint32_t i, uint32_t ring, uint32_t from) const {
        const uint32_t next = (_s.desc_pa + 16u) & 0xFFFu, mem = ring + from;
        const uint32_t dcm = kDcmLink | kDcmUnit32 | kDcmPorts16 | (_s.to_device ? kDcmSourceMoves : kDcmTargetMoves);
        const uint32_t words[4] = {dcm, _s.to_device ? mem : _s.fifo, _s.to_device ? _s.fifo : mem,
                                   (_bytes - from) / kUnit | (next >> 4) << 24};
        for (uint32_t k = 0; k < 4; ++k) _s.desc[i * 4 + k] = abi::cpu_to_le32(words[k]);
    }

    Io _io{};
    Setup _s{};
    uintptr_t _at = 0;
    uint32_t _bytes = kUnit;
};

} // namespace usr::pdma
