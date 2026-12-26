// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#include "annexb.h"

namespace gpu::video {
uint32_t Bits::read(unsigned count) {
    uint32_t result = 0;
    while (count--) {
        if (!remaining) {
            if (zeros == 2 && p < end && *p == 3) {
                ++p;
                zeros = 0;
                if (p == end || *p > 3) ok = false;
            }
            if (p == end || !ok) {
                ok = false;
                return 0;
            }
            byte = *p++;
            if (zeros == 2 && !byte) ok = false;
            zeros = byte ? 0 : zeros + 1;
            remaining = 8;
        }
        ++consumed;
        result = (result << 1) | ((byte >> --remaining) & 1);
    }
    return result;
}

uint32_t Bits::ue(uint32_t limit) {
    unsigned n = 0;
    while (ok && !read()) {
        if (++n > 24) ok = false;
    }
    if (!ok) return 0;
    uint32_t value = (1u << n) - 1 + read(n);
    if (value > limit) ok = false;
    return ok ? value : 0;
}

int32_t Bits::se(uint32_t limit) {
    int32_t value = ue(limit * 2);
    return value & 1 ? (value + 1) / 2 : -value / 2;
}

bool Bits::trailing() const {
    if (!remaining) return ok && p < end && p + 1 == end && *p == 0x80;
    return ok && p == end && remaining && (byte & ((1u << remaining) - 1)) == (1u << (remaining - 1));
}

uint32_t start_code(const uint8_t* data, uint32_t at, uint32_t size) {
    for (; at + 2 < size; ++at)
        if (!data[at] && !data[at + 1] && data[at + 2] == 1) return at;
    return size;
}
} // namespace gpu::video
