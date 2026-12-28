// User-space freestanding runtime memory allocator declarations
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stddef.h>
#include <stdint.h>

#include "abi/ring.h"
#include "abi/syscall.h"

namespace usr {

// Initialize the dynamic user-space heap allocator (backed by OpCode::kMap); later calls are no-ops.
void init_heap(abi::IoRing* ring);

// The ring with which the calling thread grows the heap and waits for its lock: that of init_heap in programs with one
// thread; libc replaces the function by one that returns the ring of each thread.
abi::IoRing* heap_ring();

// For fork: nobody else is in the heap between the two calls.
void heap_fork_begin();
void heap_fork_end(bool child);

// Freestanding 16-byte-aligned allocator, O(1) per call (two-level segregated fit), for all threads.
void*  malloc(size_t size);
void   free(void* ptr);
void*  realloc(void* ptr, size_t size);
size_t usable_size(const void* ptr);

// String utilities.
size_t str_len(const char* s);
bool   str_eq(const char* a, const char* b);

inline bool str_eq(const char* a, size_t alen, const char* b, size_t blen) {
    return alen == blen && (alen == 0 || __builtin_memcmp(a, b, alen) == 0);
}

template <size_t N>
inline bool str_eq(const char* s, size_t n, const char (&lit)[N]) {
    return n == N - 1 && __builtin_memcmp(s, lit, N - 1) == 0;
}

template <size_t N>
inline bool starts_with(const char* s, size_t n, const char (&lit)[N]) {
    return n >= N - 1 && __builtin_memcmp(s, lit, N - 1) == 0;
}

template <size_t N>
inline bool starts_with(const uint8_t* s, size_t n, const char (&lit)[N]) {
    return n >= N - 1 && __builtin_memcmp(s, lit, N - 1) == 0;
}

template <size_t N>
inline bool starts_with(const char* s, const char (&lit)[N]) {
    for (size_t i = 0; i < N - 1; ++i) {
        if (s[i] != lit[i]) return false;
    }
    return true;
}

template <size_t N>
inline bool starts_with(const uint8_t* s, const char (&lit)[N]) {
    for (size_t i = 0; i < N - 1; ++i) {
        if (s[i] != static_cast<uint8_t>(lit[i])) return false;
    }
    return true;
}

// Plan 9 / microkernel convenience wrappers.
int32_t open(abi::IoRing& ring, const char* path, uint32_t flags);
int32_t read(abi::IoRing& ring, int32_t fd, void* buf, size_t len);
int32_t write(abi::IoRing& ring, int32_t fd, const void* buf, size_t len);
int32_t close(abi::IoRing& ring, int32_t fd);
int32_t bind(abi::IoRing& ring, const char* alias, const char* target);
int32_t unlink(abi::IoRing& ring, const char* path);
int32_t pipe(abi::IoRing& ring, int32_t fds[2]);
int32_t spawn(abi::IoRing& ring, const char* mod_name, uint32_t flags = 0);
int32_t wait(abi::IoRing& ring, int32_t task_id);
void*   map_pages(abi::IoRing& ring, size_t bytes);
[[noreturn]] void exit(abi::IoRing& ring, uint32_t code);

} // namespace usr
