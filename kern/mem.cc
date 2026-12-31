// Freestanding kernel memcpy, memmove, memset, and memcmp routines
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#define KRNL_MEM_IMPL
#include "kern/mem.h"

#include <stddef.h>
#include <stdint.h>

#include "hw/memwords.h"

using memwords::kAnyMemory;

extern "C" {

void* memset(void* dst, int c, size_t n) {
    memwords::fill(dst, static_cast<uint8_t>(c), n);
    return dst;
}

void* memcpy(void* dst, const void* src, size_t n) {
    memwords::copy_up<kAnyMemory>(dst, src, n);
    return dst;
}

void* memmove(void* dst, const void* src, size_t n) {
    if (dst < src) memwords::copy_up<kAnyMemory>(dst, src, n);
    else if (dst > src) memwords::copy_down<kAnyMemory>(dst, src, n);
    return dst;
}

int memcmp(const void* a, const void* b, size_t n) { return memwords::compare<kAnyMemory>(a, b, n); }

} // extern "C"
