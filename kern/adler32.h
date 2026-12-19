// SPDX-License-Identifier: GPL-2.0-only
#pragma once

#include <stdint.h>

namespace kern {

inline uint32_t adler32(const uint8_t* data, uint32_t len) {
    uint32_t a = 1, b = 0;
    while (len) {
        const uint32_t count = len > 4096 ? 4096 : len; // keep the partial sums within uint32_t
        for (uint32_t i = 0; i < count; ++i) {
            a += *data++;
            b += a;
        }
        a %= 65521;
        b %= 65521;
        len -= count;
    }
    return (b << 16) | a;
}

} // namespace kern
