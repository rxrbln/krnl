// The atomic operations that compilers call, made of two of the program that includes this file:
//   uint32_t word_cas(volatile uint32_t* p, uint32_t is, uint32_t now): compare and exchange of a word, returns what it saw
//   T two_words<T>(volatile void* p, Op op): op changes a T of two words, or returns false; returns the old one
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

namespace {

// An operation on a word or a part of one: compare and exchange of the whole
template <typename T, typename Op>
inline T part(volatile void* p, Op op) {
    if constexpr (sizeof(T) > sizeof(uint32_t)) {
        return two_words<T>(p, op);
    } else {
        const auto at = reinterpret_cast<uintptr_t>(p);
        auto* const word = reinterpret_cast<volatile uint32_t*>(at & ~uintptr_t{3});
        const unsigned from = sizeof(T) == sizeof(uint32_t) ? 0u : at & 3u;
#if __BYTE_ORDER__ == __ORDER_BIG_ENDIAN__
        const unsigned shift = (4u - sizeof(T) - from) * 8u;
#else
        const unsigned shift = from * 8u;
#endif
        const uint32_t mask = static_cast<uint32_t>(static_cast<T>(~T{0})) << shift;
        for (uint32_t is = *word;;) {
            const T old = static_cast<T>(is >> shift);
            T now = old;
            if (!op(now)) return old;
            const uint32_t seen = word_cas(word, is, (is & ~mask) | static_cast<uint32_t>(now) << shift);
            if (seen == is) return old;
            is = seen;
        }
    }
}

} // namespace

#define ATOMIC_FETCH(size, type, name, op)                                                                           \
    extern "C" type __atomic_fetch_##name##_##size(volatile void* p, type v, int) {                                  \
        return part<type>(p, [v](type& x) { return x = static_cast<type>(x op v), true; });                          \
    }
#define ATOMIC_FETCHES(size, type)                                                                                   \
    ATOMIC_FETCH(size, type, add, +)                                                                                 \
    ATOMIC_FETCH(size, type, sub, -)                                                                                 \
    ATOMIC_FETCH(size, type, and, &)                                                                                 \
    ATOMIC_FETCH(size, type, or, |)                                                                                  \
    ATOMIC_FETCH(size, type, xor, ^)
#define ATOMIC_EXCHANGE(size, type)                                                                                  \
    extern "C" type __atomic_exchange_##size(volatile void* p, type v, int) {                                        \
        return part<type>(p, [v](type& x) { return x = v, true; });                                                  \
    }
#define ATOMIC_COMPARE_EXCHANGE(size, type)                                                                          \
    extern "C" bool __atomic_compare_exchange_##size(volatile void* p, void* expected, type v, bool, int, int) {     \
        auto* const e = static_cast<type*>(expected);                                                                \
        const type want = *e;                                                                                        \
        *e = part<type>(p, [v, want](type& x) { return x == want ? (x = v, true) : false; });                        \
        return *e == want;                                                                                           \
    }
#define ATOMIC_PART(size, type)                                                                                      \
    ATOMIC_EXCHANGE(size, type)                                                                                      \
    ATOMIC_COMPARE_EXCHANGE(size, type)                                                                              \
    ATOMIC_FETCHES(size, type)
