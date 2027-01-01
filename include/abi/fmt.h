// Freestanding printf-style formatter shared by kernel and user space
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stdarg.h>
#include <stddef.h>
#include <stdint.h>

namespace abi {

inline size_t format_uint(uint64_t v, char* out) {
    size_t n = 0;
    if (v == 0) {
        out[n++] = '0';
        return n;
    }
    // Avoid __udivdi3/__umoddi3 on 32-bit freestanding targets.
    while (v > 0xFFFFFFFFULL) {
        uint64_t q = 0;
        uint32_t rem = 0;
        for (int bit = 63; bit >= 0; --bit) {
            rem = (rem << 1) | static_cast<uint32_t>((v >> bit) & 1u);
            if (rem >= 10u) {
                rem -= 10u;
                q |= (1ULL << bit);
            }
        }
        out[n++] = static_cast<char>('0' + rem);
        v = q;
    }
    uint32_t v32 = static_cast<uint32_t>(v);
    while (v32 > 0) {
        out[n++] = static_cast<char>('0' + (v32 % 10u));
        v32 /= 10u;
    }
    for (size_t i = 0; i < n / 2; ++i) {
        const char t = out[i];
        out[i] = out[n - 1 - i];
        out[n - 1 - i] = t;
    }
    return n;
}

inline size_t format_hex(uint64_t v, bool upper, char* out) {
    const char* digits = upper ? "0123456789ABCDEF" : "0123456789abcdef";
    size_t n = 0;
    bool started = false;
    for (int s = 60; s >= 0; s -= 4) {
        const uint32_t d = static_cast<uint32_t>((v >> s) & 0xFu);
        if (d != 0 || started || s == 0) {
            out[n++] = digits[d];
            started = true;
        }
    }
    return n;
}

// Freestanding printf-style formatter emitting into any callable `emit(const char*, size_t)`.
// Supports flags ('-', '0', '#'), width (decimal or '*'), precision ('.digits' or '.*'),
// length modifiers ('hh', 'h', 'l', 'll', 'z'), and conversions (%s, %c, %d, %i, %u, %x, %X, %p, %%).
template <typename Emit>
inline void vformat(Emit&& emit, const char* pattern, va_list ap) {
    if (!pattern) return;
    auto emit_pad = [&](char pad, size_t n) {
        char buf[16];
        for (size_t i = 0; i < sizeof(buf); ++i) buf[i] = pad;
        while (n > 0) {
            const size_t chunk = n < sizeof(buf) ? n : sizeof(buf);
            emit(buf, chunk);
            n -= chunk;
        }
    };
    auto emit_num = [&](const char* prefix, size_t prefix_len, const char* num, size_t num_len,
                        size_t width, bool left, bool zero_pad) {
        const size_t total = prefix_len + num_len;
        const size_t pad_len = (width > total) ? (width - total) : 0;
        if (!left && !zero_pad && pad_len > 0) emit_pad(' ', pad_len);
        if (prefix_len > 0) emit(prefix, prefix_len);
        if (!left && zero_pad && pad_len > 0) emit_pad('0', pad_len);
        emit(num, num_len);
        if (left && pad_len > 0) emit_pad(' ', pad_len);
    };

    size_t lit_start = 0;
    size_t i = 0;
    while (pattern[i] != '\0') {
        if (pattern[i] != '%') {
            ++i;
            continue;
        }
        if (i > lit_start) emit(pattern + lit_start, i - lit_start);
        ++i;
        if (pattern[i] == '\0') {
            lit_start = i;
            break;
        }
        if (pattern[i] == '%') {
            const char pct = '%';
            emit(&pct, 1);
            ++i;
            lit_start = i;
            continue;
        }

        bool left = false;
        bool zero_pad = false;
        bool alt = false;
        for (;;) {
            if (pattern[i] == '-') { left = true; ++i; }
            else if (pattern[i] == '0') { zero_pad = true; ++i; }
            else if (pattern[i] == '#') { alt = true; ++i; }
            else break;
        }
        if (left) zero_pad = false;

        size_t width = 0;
        if (pattern[i] == '*') {
            int w = va_arg(ap, int);
            if (w < 0) {
                left = true;
                zero_pad = false;
                width = static_cast<size_t>(-w);
            } else {
                width = static_cast<size_t>(w);
            }
            ++i;
        } else {
            while (pattern[i] >= '0' && pattern[i] <= '9') {
                width = width * 10u + static_cast<size_t>(pattern[i] - '0');
                ++i;
            }
        }

        bool has_prec = false;
        size_t prec = 0;
        if (pattern[i] == '.') {
            has_prec = true;
            ++i;
            if (pattern[i] == '*') {
                int p = va_arg(ap, int);
                if (p < 0) has_prec = false;
                else prec = static_cast<size_t>(p);
                ++i;
            } else {
                while (pattern[i] >= '0' && pattern[i] <= '9') {
                    prec = prec * 10u + static_cast<size_t>(pattern[i] - '0');
                    ++i;
                }
            }
        }

        int lcount = 0;
        bool is_size = false;
        if (pattern[i] == 'z') {
            is_size = true;
            ++i;
        } else if (pattern[i] == 'h') {
            ++i;
            if (pattern[i] == 'h') ++i;
        } else {
            while (pattern[i] == 'l') { ++lcount; ++i; }
        }

        if (pattern[i] == '\0') {
            lit_start = i;
            break;
        }

        const char spec = pattern[i++];
        lit_start = i;
        switch (spec) {
            case 's': {
                const char* s = va_arg(ap, const char*);
                if (!s) s = "(null)";
                size_t n = 0;
                while (s[n] != '\0' && (!has_prec || n < prec)) ++n;
                const size_t pad_len = (width > n) ? (width - n) : 0;
                if (!left && pad_len > 0) emit_pad(' ', pad_len);
                if (n > 0) emit(s, n);
                if (left && pad_len > 0) emit_pad(' ', pad_len);
                break;
            }
            case 'c': {
                const char c = static_cast<char>(va_arg(ap, int));
                const size_t pad_len = (width > 1) ? (width - 1) : 0;
                if (!left && pad_len > 0) emit_pad(' ', pad_len);
                emit(&c, 1);
                if (left && pad_len > 0) emit_pad(' ', pad_len);
                break;
            }
            case 'u': {
                uint64_t v = 0;
                if (is_size) v = va_arg(ap, size_t);
                else if (lcount >= 2) v = va_arg(ap, unsigned long long);
                else if (lcount == 1) v = va_arg(ap, unsigned long);
                else v = va_arg(ap, unsigned int);
                char tmp[24];
                const size_t n = format_uint(v, tmp);
                emit_num("", 0, tmp, n, width, left, zero_pad);
                break;
            }
            case 'd':
            case 'i': {
                int64_t v = 0;
                if (is_size) v = va_arg(ap, ptrdiff_t);
                else if (lcount >= 2) v = va_arg(ap, long long);
                else if (lcount == 1) v = va_arg(ap, long);
                else v = va_arg(ap, int);
                char tmp[24];
                if (v < 0) {
                    const uint64_t mag = static_cast<uint64_t>(-(v + 1)) + 1u;
                    const size_t n = format_uint(mag, tmp);
                    emit_num("-", 1, tmp, n, width, left, zero_pad);
                } else {
                    const size_t n = format_uint(static_cast<uint64_t>(v), tmp);
                    emit_num("", 0, tmp, n, width, left, zero_pad);
                }
                break;
            }
            case 'x':
            case 'X': {
                uint64_t v = 0;
                if (is_size) v = va_arg(ap, size_t);
                else if (lcount >= 2) v = va_arg(ap, unsigned long long);
                else if (lcount == 1) v = va_arg(ap, unsigned long);
                else v = va_arg(ap, unsigned int);
                char tmp[16];
                const bool upper = (spec == 'X');
                const size_t n = format_hex(v, upper, tmp);
                const char* prefix = (alt && v != 0) ? (upper ? "0X" : "0x") : "";
                emit_num(prefix, (alt && v != 0) ? 2u : 0u, tmp, n, width, left, zero_pad);
                break;
            }
            case 'p': {
                const uint64_t v = static_cast<uint64_t>(reinterpret_cast<uintptr_t>(va_arg(ap, const void*)));
                char tmp[16];
                const size_t n = format_hex(v, false, tmp);
                emit_num("0x", 2, tmp, n, width, left, zero_pad);
                break;
            }
            default: {
                const char unknown[2] = {'%', spec};
                emit(unknown, 2);
                break;
            }
        }
    }
    if (i > lit_start) emit(pattern + lit_start, i - lit_start);
}

// Append formatted text at `pos` in `dst[0..cap-1]`, always NUL-terminating when `cap > 0`.
// Returns the new position (excluding the trailing NUL).
inline size_t vfmt_append(char* dst, size_t cap, size_t pos, const char* pattern, va_list ap) {
    if (cap == 0) return 0;
    const size_t limit = cap - 1;
    if (pos > limit) pos = limit;
    vformat([&](const char* s, size_t n) {
        const size_t avail = limit - pos;
        const size_t take = n < avail ? n : avail;
        for (size_t i = 0; i < take; ++i) dst[pos++] = s[i];
    }, pattern, ap);
    dst[pos] = '\0';
    return pos;
}

[[gnu::format(printf, 4, 5)]] inline size_t fmt_append(char* dst, size_t cap, size_t pos, const char* pattern, ...) {
    va_list ap;
    va_start(ap, pattern);
    const size_t n = vfmt_append(dst, cap, pos, pattern, ap);
    va_end(ap);
    return n;
}

[[gnu::format(printf, 3, 4)]] inline size_t fmt_buf(char* dst, size_t cap, const char* pattern, ...) {
    va_list ap;
    va_start(ap, pattern);
    const size_t n = vfmt_append(dst, cap, 0, pattern, ap);
    va_end(ap);
    return n;
}

template <size_t N>
[[gnu::format(printf, 2, 3)]] inline size_t fmt_buf(char (&dst)[N], const char* pattern, ...) {
    va_list ap;
    va_start(ap, pattern);
    const size_t n = vfmt_append(dst, N, 0, pattern, ap);
    va_end(ap);
    return n;
}

template <size_t N>
[[gnu::format(printf, 3, 4)]] inline size_t fmt_append(char (&dst)[N], size_t pos, const char* pattern, ...) {
    va_list ap;
    va_start(ap, pattern);
    const size_t n = vfmt_append(dst, N, pos, pattern, ap);
    va_end(ap);
    return n;
}

} // namespace abi
