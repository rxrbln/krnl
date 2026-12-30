// The atomic operations that GCC calls, for Blackfin programs
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include <stdint.h>

#include "abi/bfin.h"
#include "common/ring_client.h"

namespace {

template <uintptr_t kCode>
inline unsigned at_page(volatile void* p, unsigned r1, unsigned r2 = 0) {
    register unsigned a asm("R1") = r1;
    register unsigned b asm("R2") = r2;
    register volatile void* word asm("P0") = p;
    register unsigned old asm("R0");
    asm volatile("CALL (%4);" : "=d"(old), "+d"(b) : "a"(word), "d"(a), "a"(kCode) : "RETS", "CC", "memory");
    return old;
}

// The threads of a process share one CPU: whoever finds the lock taken has interrupted the holder, perhaps with a higher priority.
[[gnu::noinline]] void let_holder_run() {
    abi::IoRing ring;
    usr::ring_init(ring);
    usr::sleep_ms(ring, 1);
}

// Two words change together under a lock
volatile unsigned g_lock;
template <typename T, typename Op>
inline T two_words(volatile void* p, Op op) {
    while (at_page<KRNL_BFIN_EXCHANGE>(&g_lock, 1u)) let_holder_run();
    auto* const at = static_cast<volatile T*>(p);
    const T old = *at;
    T now = old;
    if (op(now)) *at = now;
    asm volatile("" ::: "memory");
    g_lock = 0;
    return old;
}

// An operation on a part of a word: compare and exchange of the whole
template <typename T, typename Op>
inline T part(volatile void* p, Op op) {
    if constexpr (sizeof(T) > sizeof(unsigned)) return two_words<T>(p, op);
    const auto at = reinterpret_cast<uintptr_t>(p);
    auto* const word = reinterpret_cast<volatile unsigned*>(at & ~uintptr_t{3});
    const unsigned shift = (at & 3u) * 8u, mask = static_cast<unsigned>(static_cast<T>(~T{0})) << shift;
    for (unsigned is = *word;;) {
        const T old = static_cast<T>(is >> shift);
        T now = old;
        if (!op(now)) return old;
        const unsigned seen = at_page<KRNL_BFIN_COMPARE_EXCHANGE>(word, is, (is & ~mask) | static_cast<unsigned>(now) << shift);
        if (seen == is) return old;
        is = seen;
    }
}

} // namespace

#define FETCH_WORD(name, code) \
    extern "C" unsigned __atomic_fetch_##name##_4(volatile void* p, unsigned v, int) { return at_page<code>(p, v); }
FETCH_WORD(add, KRNL_BFIN_ADD)
FETCH_WORD(and, KRNL_BFIN_AND)
FETCH_WORD(or, KRNL_BFIN_OR)
FETCH_WORD(xor, KRNL_BFIN_XOR)
extern "C" unsigned __atomic_fetch_sub_4(volatile void* p, unsigned v, int) { return at_page<KRNL_BFIN_ADD>(p, 0u - v); }
extern "C" unsigned __atomic_exchange_4(volatile void* p, unsigned v, int) { return at_page<KRNL_BFIN_EXCHANGE>(p, v); }
extern "C" bool __atomic_compare_exchange_4(volatile void* p, void* expected, unsigned v, bool, int, int) {
    auto* const e = static_cast<unsigned*>(expected);
    const unsigned old = at_page<KRNL_BFIN_COMPARE_EXCHANGE>(p, *e, v);
    if (old == *e) return true;
    *e = old;
    return false;
}

#define PART(size, type)                                                                                             \
    extern "C" type __atomic_exchange_##size(volatile void* p, type v, int) {                                       \
        return part<type>(p, [v](type& x) { return x = v, true; });                                                  \
    }                                                                                                                \
    extern "C" bool __atomic_compare_exchange_##size(volatile void* p, void* expected, type v, bool, int, int) {     \
        auto* const e = static_cast<type*>(expected);                                                                \
        const type want = *e;                                                                                        \
        *e = part<type>(p, [v, want](type& x) { return x == want ? (x = v, true) : false; });                        \
        return *e == want;                                                                                           \
    }                                                                                                                \
    PART_FETCH(size, type, add, +)                                                                                   \
    PART_FETCH(size, type, sub, -)                                                                                   \
    PART_FETCH(size, type, and, &)                                                                                   \
    PART_FETCH(size, type, or, |)                                                                                    \
    PART_FETCH(size, type, xor, ^)
#define PART_FETCH(size, type, name, op)                                                                             \
    extern "C" type __atomic_fetch_##name##_##size(volatile void* p, type v, int) {                                 \
        return part<type>(p, [v](type& x) { return x = static_cast<type>(x op v), true; });                          \
    }
PART(1, unsigned char)
PART(2, unsigned short)
PART(8, unsigned long long)
extern "C" unsigned long long __atomic_load_8(const volatile void* p, int) {
    return two_words<unsigned long long>(const_cast<volatile void*>(p), [](unsigned long long&) { return false; });
}
extern "C" void __atomic_store_8(volatile void* p, unsigned long long v, int) { (void)__atomic_exchange_8(p, v, 0); }
extern "C" bool __atomic_test_and_set(volatile void* p, int) {
    return part<unsigned char>(p, [](unsigned char& x) { return x = 1u, true; });
}
