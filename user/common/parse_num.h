// Numbers of command lines
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "libc/stdlib.h"

#include <stdint.h>

namespace usr {

template <class T> struct SameType { using Type = T; };

// The whole of s as a number from lo to hi, neither negative; decimal, 0x or octal
template <class T> bool parse_num(const char* s, typename SameType<T>::Type lo, typename SameType<T>::Type hi, T* out) {
    char* end = nullptr;
    const unsigned long long v = strtoull(s, &end, 0);
    if (end == s || *end || v < static_cast<unsigned long long>(lo) || v > static_cast<unsigned long long>(hi)) return false;
    *out = static_cast<T>(v);
    return true;
}

// A non-zero number, with optional K, M, G or T suffix scaling to bytes.
inline bool parse_size(const char* s, uint64_t* out, bool* is_bytes = nullptr) {
    char* end = nullptr;
    const unsigned long long v = strtoull(s, &end, 0);
    if (end == s || v == 0) return false;
    if (is_bytes) *is_bytes = (*end != '\0');
    unsigned shift = 0;
    switch (*end) {
    case '\0': break;
    case 'k': case 'K': shift = 10; break;
    case 'm': case 'M': shift = 20; break;
    case 'g': case 'G': shift = 30; break;
    case 't': case 'T': shift = 40; break;
    default: return false;
    }
    if ((*end && end[1]) || v > (~0ull >> shift)) return false;
    *out = v << shift;
    return true;
}

} // namespace usr
