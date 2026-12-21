// Standard POSIX memory mapping (mmap/munmap/mprotect) declarations
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stddef.h>
#include "types.h"

#ifdef __cplusplus
extern "C" {
#endif

#define PROT_NONE  0x0
#define PROT_READ  0x1
#define PROT_WRITE 0x2
#define PROT_EXEC  0x4

#define MAP_SHARED    0x01
#define MAP_PRIVATE   0x02
#define MAP_FIXED     0x10
#define MAP_ANONYMOUS 0x20
#define MAP_ANON      MAP_ANONYMOUS
#define MAP_FAILED    ((void*)-1)

void* mmap(void* addr, size_t length, int prot, int flags, int fd, off_t offset);
#define MS_ASYNC 1
#define MS_SYNC 4
int   msync(void* addr, size_t length, int flags);
int   munmap(void* addr, size_t length);
int   mprotect(void* addr, size_t len, int prot);

#ifdef __cplusplus
}
#endif
