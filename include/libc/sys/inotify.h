// Minimal Linux-compatible <sys/inotify.h> stub (returns ENOSYS -> callers fall back to stat)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <errno.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define IN_ACCESS        0x00000001u
#define IN_MODIFY        0x00000002u
#define IN_ATTRIB        0x00000004u
#define IN_CLOSE_WRITE   0x00000008u
#define IN_CLOSE_NOWRITE 0x00000010u
#define IN_OPEN          0x00000020u
#define IN_MOVED_FROM    0x00000040u
#define IN_MOVED_TO      0x00000080u
#define IN_CREATE        0x00000100u
#define IN_DELETE        0x00000200u
#define IN_DELETE_SELF   0x00000400u
#define IN_MOVE_SELF     0x00000800u
#define IN_NONBLOCK      0x00000800
#define IN_CLOEXEC       0x00080000

struct inotify_event {
    int      wd;
    uint32_t mask;
    uint32_t cookie;
    uint32_t len;
    char     name[];
};

static inline int inotify_init(void) { errno = ENOSYS; return -1; }
static inline int inotify_init1(int flags) { (void)flags; errno = ENOSYS; return -1; }
static inline int inotify_add_watch(int fd, const char* path, uint32_t mask) {
    (void)fd; (void)path; (void)mask; errno = ENOSYS; return -1;
}
static inline int inotify_rm_watch(int fd, int wd) {
    (void)fd; (void)wd; errno = ENOSYS; return -1;
}

#ifdef __cplusplus
}
#endif
