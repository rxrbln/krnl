// Standard POSIX timeval, gettimeofday, and select declarations
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stdint.h>
#include "types.h"
#include "../time.h"

#ifdef __cplusplus
extern "C" {
#endif

struct timeval {
    time_t      tv_sec;
    suseconds_t tv_usec;
};

struct timezone {
    int tz_minuteswest;
    int tz_dsttime;
};

#define FD_SETSIZE 1024

typedef struct {
    uint32_t bits[FD_SETSIZE / 32];
} fd_set;

#define FD_ZERO(set)      do { for (int fd_i_ = 0; fd_i_ < FD_SETSIZE / 32; ++fd_i_) (set)->bits[fd_i_] = 0; } while (0)
#define FD_SET(fd, set)   ((set)->bits[(fd) / 32] |= (1u << ((fd) & 31)))
#define FD_CLR(fd, set)   ((set)->bits[(fd) / 32] &= ~(1u << ((fd) & 31)))
#define FD_ISSET(fd, set) (((set)->bits[(fd) / 32] >> ((fd) & 31)) & 1u)

int utimes(const char* path, const struct timeval times[2]);
int gettimeofday(struct timeval* tv, struct timezone* tz);
int select(int nfds, fd_set* readfds, fd_set* writefds, fd_set* exceptfds, struct timeval* timeout);

#ifdef __cplusplus
}
#endif
