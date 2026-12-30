// C99/POSIX stdlib extensions: integer/float string conversion, atexit/exit, div, long long helpers
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "libc/errno.h"
#include "libc/inttypes.h"
#include "libc/stdio.h"
#include "libc/stdlib.h"
#include "libc/string.h"
#include "libc/unistd.h"
#include "fltconv.h"
#include "internal.h"

#include <limits.h>
#include <stdint.h>

namespace {

inline bool is_space(char c) { return c == ' ' || c == '\t' || c == '\n' || c == '\v' || c == '\f' || c == '\r'; }

inline int digit_value(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'z') return c - 'a' + 10;
    if (c >= 'A' && c <= 'Z') return c - 'A' + 10;
    return 99;
}

// Shared core of strto(u)l(l): parses magnitude up to `limit`; returns saturated value and flags.
uint64_t parse_uint(const char* nptr, char** endptr, int base, uint64_t limit, bool* neg_out, bool* overflow) {
    const char* s = nptr;
    while (is_space(*s)) ++s;
    bool neg = false;
    if (*s == '+' || *s == '-') { neg = (*s == '-'); ++s; }
    if (base < 0 || base == 1 || base > 36) {
        errno = EINVAL;
        if (endptr) *endptr = const_cast<char*>(nptr);
        return 0;
    }
    const char* zero_x = nullptr; // "0x" without hex digits parses as "0"
    if ((base == 0 || base == 16) && s[0] == '0' && (s[1] == 'x' || s[1] == 'X')) {
        if (digit_value(s[2]) < 16) {
            s += 2;
            base = 16;
        } else {
            zero_x = s + 1;
            if (base == 0) base = 16;
        }
    } else if (base == 0) {
        base = (s[0] == '0') ? 8 : 10;
    }
    const uint64_t ubase = static_cast<uint64_t>(base);
    const uint64_t cutoff = limit / ubase;
    const uint64_t cutlim = limit - cutoff * ubase;
    uint64_t acc = 0;
    bool any = false, ovf = false;
    for (;; ++s) {
        const int d = digit_value(*s);
        if (d >= base) break;
        any = true;
        if (ovf) continue;
        if (acc > cutoff || (acc == cutoff && static_cast<uint64_t>(d) > cutlim)) {
            ovf = true;
            acc = limit;
        } else {
            acc = acc * ubase + static_cast<uint64_t>(d);
        }
    }
    if (endptr) *endptr = const_cast<char*>(any ? s : (zero_x ? zero_x : nptr));
    *neg_out = neg;
    *overflow = ovf;
    return acc;
}

int64_t to_signed(const char* nptr, char** endptr, int base, int64_t min, int64_t max) {
    bool neg = false, ovf = false;
    const uint64_t lim_pos = static_cast<uint64_t>(max);
    const uint64_t lim_neg = static_cast<uint64_t>(-(min + 1)) + 1u;
    // Parse against the larger (negative) magnitude, then range check by sign.
    const uint64_t v = parse_uint(nptr, endptr, base, lim_neg, &neg, &ovf);
    if (!neg && v > lim_pos) { errno = ERANGE; return max; }
    if (ovf) { errno = ERANGE; return neg ? min : max; }
    if (neg) return (v == lim_neg) ? min : -static_cast<int64_t>(v);
    return static_cast<int64_t>(v);
}

uint64_t to_unsigned(const char* nptr, char** endptr, int base, uint64_t max) {
    bool neg = false, ovf = false;
    const uint64_t v = parse_uint(nptr, endptr, base, max, &neg, &ovf);
    if (ovf) { errno = ERANGE; return max; }
    return neg ? (0u - v) & max : v;
}

// atexit() and __cxa_atexit() handlers share one list so they run in reverse registration order.
struct ExitHandler {
    void (*fn)(void);
    void (*fn_arg)(void*);
    void* arg;
    void* dso;
};
ExitHandler* g_exit_handlers = nullptr;
size_t g_exit_count = 0, g_exit_cap = 0;

int push_exit_handler(const ExitHandler& h) {
    const krnl_libc::Guard g(krnl_libc::g_exit_list_lock);
    if (g_exit_count == g_exit_cap) {
        const size_t ncap = g_exit_cap ? g_exit_cap * 2u : 32u;
        auto* n = static_cast<ExitHandler*>(realloc(g_exit_handlers, ncap * sizeof(ExitHandler)));
        if (!n) return -1;
        g_exit_handlers = n;
        g_exit_cap = ncap;
    }
    g_exit_handlers[g_exit_count++] = h;
    return 0;
}

} // namespace

krnl_libc::Lock krnl_libc::g_exit_list_lock, krnl_libc::g_exiting;
krnl_libc::Thread* krnl_libc::g_exiting_thread = nullptr;

void krnl_libc::run_thread_dtors() {
    Thread* t = t_self;
    if (!t) return;
    while (t->thread_dtors) {
        Thread::ThreadDtor* node = t->thread_dtors;
        t->thread_dtors = node->next;
        void (*fn)(void*) = node->fn;
        void* arg = node->arg;
        free(node);
        if (fn) fn(arg);
    }
}

extern "C" {

long strtol(const char* nptr, char** endptr, int base) {
    return static_cast<long>(to_signed(nptr, endptr, base, LONG_MIN, LONG_MAX));
}

unsigned long strtoul(const char* nptr, char** endptr, int base) {
    return static_cast<unsigned long>(to_unsigned(nptr, endptr, base, ULONG_MAX));
}

long long strtoll(const char* nptr, char** endptr, int base) {
    return static_cast<long long>(to_signed(nptr, endptr, base, LLONG_MIN, LLONG_MAX));
}

unsigned long long strtoull(const char* nptr, char** endptr, int base) {
    return static_cast<unsigned long long>(to_unsigned(nptr, endptr, base, ULLONG_MAX));
}

intmax_t strtoimax(const char* nptr, char** endptr, int base) {
    return static_cast<intmax_t>(to_signed(nptr, endptr, base, INTMAX_MIN, INTMAX_MAX));
}

uintmax_t strtoumax(const char* nptr, char** endptr, int base) {
    return static_cast<uintmax_t>(to_unsigned(nptr, endptr, base, UINTMAX_MAX));
}

int atoi(const char* s) { return static_cast<int>(strtol(s, nullptr, 10)); }
long atol(const char* s) { return strtol(s, nullptr, 10); }
long long atoll(const char* s) { return strtoll(s, nullptr, 10); }

double strtod(const char* nptr, char** endptr) {
    bool range = false;
    const double v = libc_flt::parse_double(nptr, endptr, &range);
    if (range) errno = ERANGE;
    return v;
}

float strtof(const char* nptr, char** endptr) {
    bool range = false;
    const float v = libc_flt::parse_float(nptr, endptr, &range);
    if (range) errno = ERANGE;
    return v;
}

long double strtold(const char* nptr, char** endptr) {
    return static_cast<long double>(strtod(nptr, endptr));
}

double atof(const char* s) { return strtod(s, nullptr); }

int abs(int j) { return (j < 0) ? -j : j; }
long labs(long j) { return (j < 0) ? -j : j; }
long long llabs(long long j) { return (j < 0) ? -j : j; }
intmax_t imaxabs(intmax_t j) { return (j < 0) ? -j : j; }

div_t div(int num, int den) { return div_t{num / den, num % den}; }
ldiv_t ldiv(long num, long den) { return ldiv_t{num / den, num % den}; }
lldiv_t lldiv(long long num, long long den) { return lldiv_t{num / den, num % den}; }
imaxdiv_t imaxdiv(intmax_t num, intmax_t den) { return imaxdiv_t{num / den, num % den}; }

int atexit(void (*func)(void)) {
    if (!func) return -1;
    return push_exit_handler(ExitHandler{func, nullptr, nullptr, nullptr});
}

// Itanium C++ ABI hook registering static object destructors (run by exit() like atexit handlers).
int __cxa_atexit(void (*func)(void*), void* arg, void* dso) {
    if (!func) return -1;
    return push_exit_handler(ExitHandler{nullptr, func, arg, dso});
}

// Thread-local destructor hook emitted by GCC for thread_local objects with non-trivial destructors.
int __cxa_thread_atexit(void (*func)(void*), void* arg, void* dso) {
    if (!func) return -1;
    krnl_libc::Thread* t = krnl_libc::t_self;
    if (!t) return push_exit_handler(ExitHandler{nullptr, func, arg, dso});
    auto* node = static_cast<krnl_libc::Thread::ThreadDtor*>(malloc(sizeof(krnl_libc::Thread::ThreadDtor)));
    if (!node) return -1;
    node->fn = func;
    node->arg = arg;
    node->dso = dso;
    node->next = t->thread_dtors;
    t->thread_dtors = node;
    return 0;
}

void __cxa_finalize(void* dso) {
    for (;;) {
        ExitHandler h{};
        bool found = false;
        {
            const krnl_libc::Guard g(krnl_libc::g_exit_list_lock);
            for (size_t i = g_exit_count; i > 0; --i) {
                ExitHandler& e = g_exit_handlers[i - 1];
                if (!e.fn && !e.fn_arg) continue;
                if (dso != nullptr && e.dso != dso) continue;
                h = e;
                e.fn = nullptr;
                e.fn_arg = nullptr;
                e.arg = nullptr;
                e.dso = nullptr;
                found = true;
                break;
            }
            while (g_exit_count > 0 && !g_exit_handlers[g_exit_count - 1].fn && !g_exit_handlers[g_exit_count - 1].fn_arg) {
                --g_exit_count;
            }
        }
        if (!found) break;
        if (h.fn) h.fn();
        else if (h.fn_arg) h.fn_arg(h.arg);
    }
}

void* __dso_handle = &__dso_handle;

extern void (*__fini_array_start[])(void) __attribute__((weak, visibility("hidden")));
extern void (*__fini_array_end[])(void) __attribute__((weak, visibility("hidden")));

void exit(int status) {
    if (__atomic_load_n(&krnl_libc::g_exiting_thread, __ATOMIC_RELAXED) != krnl_libc::t_self) {
        krnl_libc::g_exiting.lock();
        __atomic_store_n(&krnl_libc::g_exiting_thread, krnl_libc::t_self, __ATOMIC_RELAXED);
        krnl_libc::run_thread_dtors();
        __cxa_finalize(nullptr);
        if (__fini_array_start && __fini_array_end) {
            for (size_t i = static_cast<size_t>(__fini_array_end - __fini_array_start); i > 0; --i)
                __fini_array_start[i - 1]();
        }
        krnl_libc::sync_streams();
    }
    _exit(status);
}

void _Exit(int status) { _exit(status); }

} // extern "C"
