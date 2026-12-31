// Memory copied, filled and compared by words, for the kernel, libusr and libc
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stddef.h>
#include <stdint.h>

namespace memwords {

using Word [[gnu::may_alias]] = uintptr_t;
using LooseWord [[gnu::may_alias, gnu::aligned(1)]] = uintptr_t; // at any address
constexpr size_t kW = sizeof(uintptr_t);

// Whether the CPU takes words at any address of cached memory
#if defined(__i386__) || defined(__x86_64__) || defined(__powerpc__) || defined(__ARM_FEATURE_UNALIGNED) || defined(__mc68030__) || defined(__mc68040__)
constexpr bool kAnyAddress = true;
#else
constexpr bool kAnyAddress = false;
#endif

#if defined(__i386__) || defined(__x86_64__)
constexpr bool kAnyMemory = true; // and also of uncached memory
constexpr size_t kStringBytes = 128 * kW; // from this size on rep movs and rep stos win over the loops
#else
constexpr bool kAnyMemory = false;
#endif

inline size_t offset(const void* p) { return reinterpret_cast<uintptr_t>(p) & (kW - 1); }

template <bool kAny>
struct WordAt { using Type = LooseWord; };
template <>
struct WordAt<false> { using Type = Word; };

// The word at off bytes after the start of the first of two aligned ones
inline uintptr_t join(uintptr_t first, uintptr_t second, size_t off) {
#if __BYTE_ORDER__ == __ORDER_BIG_ENDIAN__
    return first << 8u * off | second >> 8u * (kW - off);
#else
    return first >> 8u * off | second << 8u * (kW - off);
#endif
}

// kAny = false: only aligned words, as for memory that is not cached. Where source and destination are not aligned
// alike, two words of the source make one of the destination; none is read without a byte to copy.
template <bool kAny = kAnyAddress>
inline void copy_up(void* dst, const void* src, size_t n) {
    using W = typename WordAt<kAny>::Type;
    auto* d = static_cast<uint8_t*>(dst);
    const auto* s = static_cast<const uint8_t*>(src);
#if defined(__i386__) || defined(__x86_64__)
    if (n >= kStringBytes) {
        // CPUs copy whole cache lines if the destination is aligned to 8
        for (; reinterpret_cast<uintptr_t>(d) & 7u; --n) *d++ = *s++;
        size_t words = n / kW;
#if defined(__i386__)
        asm volatile("rep movsl" : "+D"(d), "+S"(s), "+c"(words) : : "memory");
#else
        asm volatile("rep movsq" : "+D"(d), "+S"(s), "+c"(words) : : "memory");
#endif
        n &= kW - 1;
    }
#endif
    if (!kAny && n >= 2 * kW) {
        for (; offset(d); --n) *d++ = *s++;
        if (const size_t off = offset(s)) {
            const auto* from = reinterpret_cast<const Word*>(s - off);
            for (uintptr_t a = *from; n >= 2 * kW; n -= 2 * kW, d += 2 * kW) {
                const uintptr_t b = from[1], c = from[2];
                auto* t = reinterpret_cast<Word*>(d);
                t[0] = join(a, b, off), t[1] = join(b, c, off);
                a = c, from += 2;
            }
            if (n >= kW) {
                *reinterpret_cast<Word*>(d) = join(from[0], from[1], off);
                d += kW, from++, n -= kW;
            }
            s = reinterpret_cast<const uint8_t*>(from) + off;
        }
    }
    if (kAny || (offset(d) | offset(s)) == 0) {
        for (; n >= 4 * kW; n -= 4 * kW, d += 4 * kW, s += 4 * kW) {
            const auto* f = reinterpret_cast<const W*>(s);
            const uintptr_t a = f[0], b = f[1], c = f[2], e = f[3];
            auto* t = reinterpret_cast<W*>(d);
            t[0] = a, t[1] = b, t[2] = c, t[3] = e;
        }
        for (; n >= kW; n -= kW, d += kW, s += kW) *reinterpret_cast<W*>(d) = *reinterpret_cast<const W*>(s);
    }
    while (n--) *d++ = *s++;
}

// From the end on, for a destination that overlaps the source's end
template <bool kAny = kAnyAddress>
inline void copy_down(void* dst, const void* src, size_t n) {
    using W = typename WordAt<kAny>::Type;
    auto* d = static_cast<uint8_t*>(dst) + n;
    const auto* s = static_cast<const uint8_t*>(src) + n;
    if (!kAny && n >= 2 * kW) {
        for (; offset(d); --n) *--d = *--s;
        if (const size_t off = offset(s)) {
            const auto* from = reinterpret_cast<const Word*>(s - off);
            for (uintptr_t c = *from; n >= 2 * kW; n -= 2 * kW) {
                d -= 2 * kW, from -= 2;
                const uintptr_t a = from[0], b = from[1];
                auto* t = reinterpret_cast<Word*>(d);
                t[1] = join(b, c, off), t[0] = join(a, b, off);
                c = a;
            }
            if (n >= kW) {
                d -= kW, from--, n -= kW;
                *reinterpret_cast<Word*>(d) = join(from[0], from[1], off);
            }
            s = reinterpret_cast<const uint8_t*>(from) + off;
        }
    }
    if (kAny || (offset(d) | offset(s)) == 0) {
        while (n >= 4 * kW) {
            n -= 4 * kW, d -= 4 * kW, s -= 4 * kW;
            const auto* f = reinterpret_cast<const W*>(s);
            const uintptr_t a = f[0], b = f[1], c = f[2], e = f[3];
            auto* t = reinterpret_cast<W*>(d);
            t[0] = a, t[1] = b, t[2] = c, t[3] = e;
        }
        for (; n >= kW; n -= kW) d -= kW, s -= kW, *reinterpret_cast<W*>(d) = *reinterpret_cast<const W*>(s);
    }
    while (n--) *--d = *--s;
}

inline void fill(void* dst, uint8_t v, size_t n) {
    auto* d = static_cast<uint8_t*>(dst);
    uintptr_t w = ~uintptr_t{0} / 0xffu * v; // v in every byte
    if (n >= 2 * kW) {
        for (; offset(d); --n) *d++ = v;
#if defined(__i386__) || defined(__x86_64__)
        if (n >= kStringBytes) {
            size_t words = n / kW;
#if defined(__i386__)
            asm volatile("rep stosl" : "+D"(d), "+c"(words) : "a"(w) : "memory");
#else
            asm volatile("rep stosq" : "+D"(d), "+c"(words) : "a"(w) : "memory");
#endif
            n &= kW - 1;
        }
#endif
        for (; n >= 4 * kW; n -= 4 * kW, d += 4 * kW) {
            auto* t = reinterpret_cast<Word*>(d);
            t[0] = w, t[1] = w, t[2] = w, t[3] = w;
        }
        for (; n >= kW; n -= kW, d += kW) *reinterpret_cast<Word*>(d) = w;
    }
    while (n--) *d++ = v;
}

template <bool kAny = kAnyAddress>
inline int compare(const void* a, const void* b, size_t n) {
    using W = typename WordAt<kAny>::Type;
    const auto* x = static_cast<const uint8_t*>(a);
    const auto* y = static_cast<const uint8_t*>(b);
    if (!kAny)
        for (; n && offset(x) && *x == *y; --n) ++x, ++y;
    if (kAny || (offset(x) | offset(y)) == 0)
        for (; n >= kW && *reinterpret_cast<const W*>(x) == *reinterpret_cast<const W*>(y); n -= kW) x += kW, y += kW;
    for (; n; --n, ++x, ++y)
        if (*x != *y) return static_cast<int>(*x) - static_cast<int>(*y);
    return 0;
}

} // namespace memwords
