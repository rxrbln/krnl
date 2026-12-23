// BCM5709 single-queue L2 descriptor pages (little-endian host).
// SPDX-License-Identifier: GPL-2.0-only
#pragma once
#include <stdint.h>

namespace net::bnx2 {
constexpr unsigned kStride = 2048, kRxOffset = 18, kDepth = 255;

struct Descriptor {
    uint32_t hi, lo, length, flags;
    void set(uint64_t pa, uint32_t bytes, uint32_t bits) {
        hi = pa >> 32;
        lo = static_cast<uint32_t>(pa);
        length = bytes;
        flags = bits;
    }
};
static_assert(sizeof(Descriptor) * 256 == 4096);

// The final entry of each page links to the next page (here, itself).
// Hardware can report the link slot briefly before following the pointer.
inline uint16_t normalize(uint16_t index) {
    return static_cast<uint16_t>(index + ((index & 255u) == 255u));
}
inline uint16_t next(uint16_t index) { return normalize(static_cast<uint16_t>(index + 1)); }

struct Queue {
    Descriptor* desc;
    uint8_t* data;
    uint64_t data_pa;
    uint16_t producer, consumer;
    uint32_t sequence;

    void post(uint32_t bytes, uint32_t flags) {
        desc[producer & 255].set(data_pa + (producer & 255) * kStride, bytes, flags);
        sequence += bytes;
        producer = next(producer);
    }

    // Keep the 16-bit generation bits, including across a full page.
    bool tx_room(uint16_t completed) const {
        return static_cast<uint16_t>(producer - normalize(completed)) < 256;
    }
};

inline uint32_t frame_size(uint32_t status, uint32_t bytes) {
    // Split header, CRC, PHY, alignment, runt or giant. Ignore checksum
    // offload indications: the stack verifies IP and transport checksums.
    if ((status & 0x003f0000u) || bytes < 18 || bytes > 1522) return 0;
    return bytes - 4; // strip FCS
}
} // namespace net::bnx2
