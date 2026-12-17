// setjmp and longjmp: values, the registers a function has to keep, deep stacks
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "libc/fenv.h"
#include "libc/setjmp.h"
#include "libc/stdio.h"

#include <stdint.h>

namespace {

constexpr int kLive = 24; // more than any ABI keeps, of each kind

// Hidden from the optimizer, which else keeps what all frames have in common in the registers
[[gnu::noinline, clang::optnone]] unsigned long whole(unsigned long v) { return v * 3; }
[[gnu::noinline, clang::optnone]] double real(unsigned long v) { return static_cast<double>(v) * 0.5; }

struct Env {
    jmp_buf env;
    uint64_t guard[4];
} g_env;

// Calls fn while kLive integers and doubles are in use: those in registers have to survive it.
template <int... N> struct List {};
template <int N, int... R> struct Make : Make<N - 1, N - 1, R...> {};
template <int... R> struct Make<0, R...> { using Type = List<R...>; };

template <class Fn, int... N> [[gnu::noinline]] bool live_across(Fn fn, unsigned long tag, List<N...>) {
    const unsigned long i[] = {whole(tag + N)...};
    const double f[] = {real(tag + N)...};
    // the compiler sees single values, not the arrays
    const bool ok = fn();
    return ((i[N] == whole(tag + N) && f[N] == real(tag + N)) && ...) && ok;
}

[[gnu::noinline]] int down(int depth, int value) {
    volatile int here[8] = {depth};
    if (!depth) longjmp(g_env.env, value);
    return down(depth - 1, value) + here[0];
}

// Every frame between setjmp and longjmp has its own values in the registers.
template <int kDepth> [[gnu::noinline]] bool leave(int value) {
    return live_across([value]() -> bool { return leave<kDepth - 1>(value); }, 1000 + kDepth, Make<kLive>::Type{});
}
template <> [[gnu::noinline]] bool leave<0>(int value) { return down(40, value) != 0; }

volatile int g_value, g_expected, g_count;

// Keeps nothing in registers: it would restore those itself and hide that longjmp does not.
[[gnu::noinline]] bool jump() {
    const int r = setjmp(g_env.env);
    if (g_count == 1) return r == g_expected;
    if (r != 0) return false;
    g_count = 1;
    (void)leave<3>(g_value);
    return false;
}

// Both in one function, whose own registers have to survive.
[[gnu::noinline]] bool within(unsigned long tag) {
    const unsigned long a = whole(tag), b = whole(tag + 1), c = whole(tag + 2), d = whole(tag + 3);
    const int r = setjmp(g_env.env);
    if (!r) longjmp(g_env.env, 5);
    return r == 5 && a == whole(tag) && b == whole(tag + 1) && c == whole(tag + 2) && d == whole(tag + 3);
}

} // namespace

bool jump_ok() {
    if (!within(7)) return printf("[libctest] longjmp within a function failed\n"), false;
    for (uint64_t& g : g_env.guard) g = 0x5a5a5a5a5a5a5a5aull;
    static constexpr int kValues[][2] = {{1, 1}, {0, 1}, {-5, -5}, {0x7fffffff, 0x7fffffff}};
    for (const auto& v : kValues) {
        g_value = v[0];
        g_expected = v[1];
        g_count = 0;
        if (!live_across([] { return jump(); }, 1, Make<kLive>::Type{})) return printf("[libctest] longjmp %d failed\n", v[0]), false;
    }
    for (const uint64_t g : g_env.guard)
        if (g != 0x5a5a5a5a5a5a5a5aull) return printf("[libctest] jmp_buf is too small\n"), false;
#if defined(__x86_64__) || defined(__i386__)
    // the control words belong to the registers a function keeps
    fesetround(FE_UPWARD);
    volatile double one = 1, three = 3;
    volatile double up = one / three, now; // in memory, as the x87 computes with more bits
    volatile bool back = false;
    if (setjmp(g_env.env) == 0) {
        fesetround(FE_DOWNWARD);
        longjmp(g_env.env, 1);
    }
    now = one / three;
    back = fegetround() == FE_UPWARD && now == up;
    fesetround(FE_TONEAREST);
    now = one / three;
    if (!back || now == up) return printf("[libctest] longjmp: rounding mode lost\n"), false;
#endif
    printf("[libctest] setjmp OK\n");
    return true;
}
