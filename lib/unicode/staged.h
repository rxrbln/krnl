// Tables with a value for each character, in which equal blocks are stored once
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "copy.h"

#ifndef LIB_UNICODE_STAGED_H
#define LIB_UNICODE_STAGED_H

#include "utf8.h"

namespace utf8::data {

template <const auto& Top, const auto& Mid, const auto& Low, unsigned MidBits, unsigned LowBits> struct Staged {
    // What is no character counts as U+FFFD
    static constexpr auto at(uint32_t c) {
        if (c > 0x10FFFFu) c = kReplacement;
        const size_t mid = Mid[size_t{Top[c >> (MidBits + LowBits)]} << MidBits | (c >> LowBits & ((1u << MidBits) - 1u))];
        return Low[mid << LowBits | (c & ((1u << LowBits) - 1u))];
    }
    // Calls put(first, last, value) for all characters in order; goes over equal blocks that have one value
    template <class Put> static constexpr void runs(Put&& put) {
        uint32_t first = 0, c = 0;
        auto value = at(0);
        for (size_t top = 0; top < sizeof(Top) / sizeof(Top[0]); ++top) {
            const uint32_t block = c;
            if (top != 0 && Top[top] == Top[top - 1] && first + (1u << (MidBits + LowBits)) <= c) {
                c += 1u << (MidBits + LowBits);
                continue;
            }
            for (size_t mid = size_t{Top[top]} << MidBits; c < block + (1u << (MidBits + LowBits)); ++mid) {
                if (c != block && Mid[mid] == Mid[mid - 1] && first + (1u << LowBits) <= c) {
                    c += 1u << LowBits;
                    continue;
                }
                for (size_t low = size_t{Mid[mid]} << LowBits, end = low + (1u << LowBits); low < end; ++low, ++c) {
                    if (Low[low] == value) continue;
                    put(first, c - 1, value);
                    first = c, value = Low[low];
                }
            }
        }
        put(first, c - 1, value);
    }
};

} // namespace utf8::data

#endif
