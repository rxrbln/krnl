// Minimal POSIX poll() interface declarations
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef unsigned int nfds_t;

#define POLLIN   0x0001
#define POLLOUT  0x0002
#define POLLHUP  0x0004
#define POLLNVAL 0x0008
#define POLLERR  0x0010

struct pollfd {
    int   fd;
    short events;
    short revents;
};

int poll(struct pollfd* fds, nfds_t nfds, int timeout_ms);

#ifdef __cplusplus
}
#endif
