// Minimal POSIX/Linux random bytes API (<sys/random.h>)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "types.h"
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

#ifndef _KRNL_SSIZE_T_DEFINED
#define _KRNL_SSIZE_T_DEFINED
typedef intptr_t ssize_t;
#endif

#define GRND_NONBLOCK 0x0001u
#define GRND_RANDOM   0x0002u

ssize_t getrandom(void* buf, size_t buflen, unsigned int flags);

#ifdef __cplusplus
}
#endif
