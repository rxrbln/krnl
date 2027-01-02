// Standard C non-local jump (setjmp/longjmp) declarations
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// The registers of libusr/context.S; ppc64 needs the most.
typedef uint64_t jmp_buf[42] __attribute__((aligned(16)));

int  setjmp(jmp_buf env) __attribute__((returns_twice));
int  _setjmp(jmp_buf env) __attribute__((returns_twice)); // the same: neither keeps the signal mask
void longjmp(jmp_buf env, int val) __attribute__((noreturn));

#ifdef __cplusplus
}
#endif
