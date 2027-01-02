// VP9 v0.7 Annex B. Split a container packet into individual coded frames.
// Copyright (C) 2027 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#pragma once
#include <stdint.h>

namespace abi {
class Vp9Packet {
    const uint8_t* current = nullptr;
    uint32_t lengths[8]{};
    unsigned index = 0, count = 0;

public:
    bool split(const uint8_t* p, uint32_t n) {
        index = count = 0;
        if (!p || !n) return false;
        current = p;
        unsigned marker = p[n - 1];
        unsigned frames = (marker & 7) + 1;
        unsigned bytes = ((marker >> 3) & 3) + 1;
        unsigned tail = 2 + frames * bytes;
        if ((marker >> 5) != 6 || n < tail || p[n - tail] != marker) {
            lengths[0] = n;
            count = 1;
            return true;
        }
        unsigned left = n - tail;
        const auto* sizes = p + left + 1;
        for (unsigned i = 0; i < frames; ++i) {
            uint32_t size = 0;
            for (unsigned j = 0; j < bytes; ++j) size |= uint32_t(*sizes++) << (8 * j);
            if (!size || size > left) return false;
            left -= size;
            lengths[i] = size;
        }
        if (left) return false;
        count = frames;
        return true;
    }

    const uint8_t* data() const { return index < count ? current : nullptr; }
    uint32_t size() const { return index < count ? lengths[index] : 0; }
    // Advance only after a successful submission. Keep the input alive
    // until next() returns false.
    bool next() {
        if (index == count) return false;
        current += lengths[index++];
        return index < count;
    }
};
} // namespace abi
