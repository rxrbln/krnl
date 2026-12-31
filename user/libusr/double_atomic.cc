// The atomic operations on two words that compilers call where the CPU's are of one (MIPS32, RV32, 32-bit PowerPC)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include <stdint.h>

namespace {

[[maybe_unused]] inline uint32_t word_cas(volatile uint32_t* p, uint32_t is, uint32_t now) {
    __atomic_compare_exchange_n(p, &is, now, false, __ATOMIC_SEQ_CST, __ATOMIC_SEQ_CST);
    return is;
}

// One at a time in the process, for a few instructions
template <typename T, typename Op>
inline T two_words(volatile void* p, Op op) {
    static volatile uint32_t lock;
    while (__atomic_exchange_n(&lock, 1u, __ATOMIC_ACQUIRE)) {}
    auto* const at = static_cast<volatile T*>(p);
    const T old = *at;
    T now = old;
    if (op(now)) *at = now;
    __atomic_store_n(&lock, 0u, __ATOMIC_RELEASE);
    return old;
}

} // namespace

#include "word_atomic.h"

ATOMIC_PART(8, uint64_t)

extern "C" uint64_t __atomic_load_8(const volatile void* p, int) {
    return part<uint64_t>(const_cast<volatile void*>(p), [](uint64_t&) { return false; });
}
extern "C" void __atomic_store_8(volatile void* p, uint64_t v, int) { (void)__atomic_exchange_8(p, v, 0); }
