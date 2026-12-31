// Minimal POSIX file control flags and open() declarations
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "sys/types.h"
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#ifndef _KRNL_SSIZE_T_DEFINED
#define _KRNL_SSIZE_T_DEFINED
typedef intptr_t ssize_t;
#endif

#define AT_FDCWD            (-100)
#define AT_SYMLINK_NOFOLLOW 0x100

#define O_RDONLY    0x01
#define O_WRONLY    0x02
#define O_RDWR      0x03
#define O_ACCMODE   0x03
#define O_CREAT     0x04
#define O_APPEND    0x08
#define O_TRUNC     0x10
#define O_DIRECTORY 0x20
#define O_NONBLOCK  0x40
#define O_NDELAY    O_NONBLOCK
#define O_EXCL      0x80
#define O_CLOEXEC   0x100
#define O_NOFOLLOW  0x200
#define O_SYNC      0x400

#define F_DUPFD     0
#define F_GETFD     1
#define F_SETFD     2
#define F_GETFL     3
#define F_SETFL     4
#define F_DUPFD_CLOEXEC 5
#define F_GETLK 6
#define F_SETLK 7
#define F_SETLKW 8
#define F_RDLCK 0
#define F_WRLCK 1
#define F_UNLCK 2
struct flock {
    short l_type, l_whence;
    off_t l_start, l_len;
    pid_t l_pid;
};
#define FD_CLOEXEC  1

int     open(const char* path, int flags, ...);
int     openat(int dirfd, const char* path, int flags, ...);
int     fcntl(int fd, int cmd, ...);
ssize_t readfile(int dirfd, const char* pathname, void* buf, size_t count, int flags);
ssize_t writefile(int dirfd, const char* pathname, const void* buf, size_t count, int flags);

#ifdef __cplusplus
}
#endif
