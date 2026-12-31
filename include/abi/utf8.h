// UTF-8 text (lib/unicode/utf8.h), and the columns of characters on a terminal
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "../../lib/unicode/utf8.h"
#include "abi/utf8_width.h"

namespace utf8 {

// 0 for combining marks and the like, 2 for the wide characters of East Asia and Emoji
constexpr uint32_t width(uint32_t c) {
    if (c < 0x300u) return 1;
    size_t lo = 0, hi = sizeof(kZeroWidth) / sizeof(kZeroWidth[0]);
    while (lo < hi) {
        const size_t mid = (lo + hi) / 2;
        const uint32_t first = kZeroWidth[mid] >> 11;
        if (c < first) hi = mid;
        else if (c > first + (kZeroWidth[mid] & 0x7FFu)) lo = mid + 1;
        else return 0;
    }
    for (lo = 0, hi = sizeof(kDoubleWidth) / sizeof(kDoubleWidth[0]) / 2; lo < hi;) {
        const size_t mid = (lo + hi) / 2;
        if (c < kDoubleWidth[mid * 2]) hi = mid;
        else if (c > kDoubleWidth[mid * 2 + 1]) lo = mid + 1;
        else return 2;
    }
    return 1;
}

constexpr size_t columns(const char* s, size_t n) {
    size_t sum = 0;
    decode(s, n, [&](uint32_t c) { sum += width(c); });
    return sum;
}

// The bytes of the character at the start of the text, with the marks on it
constexpr size_t next(const char* s, size_t n) {
    size_t i = n != 0;
    for (size_t end = i; end < n; i = end) {
        do ++end; while (end < n && is_tail(s[end]));
        if (is_tail(s[i])) continue;
        if (columns(s + i, end - i) != 0) break;
    }
    return i;
}

// The bytes of the last character of the text, with the marks on it
constexpr size_t last(const char* s, size_t n) {
    size_t i = n;
    while (i > 0) {
        const size_t end = i;
        do --i; while (i > 0 && is_tail(s[i]));
        if (columns(s + i, end - i) != 0) break;
    }
    return n - i;
}

} // namespace utf8
