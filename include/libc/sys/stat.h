// Minimal POSIX file status structure and stat() declarations
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stdint.h>
#include "../time.h"

#ifdef __cplusplus
extern "C" {
#endif

#ifndef _KRNL_MODE_T_DEFINED
#define _KRNL_MODE_T_DEFINED
typedef uint32_t mode_t;
#endif
#ifndef _KRNL_TIME_T_DEFINED
#define _KRNL_TIME_T_DEFINED
typedef int64_t time_t;
#endif

#define S_IFMT   0xF000u
#define S_IFREG  0x8000u
#define S_IFDIR  0x4000u
#define S_IFCHR  0x2000u
#define S_IFBLK  0x6000u
#define S_IFIFO  0x1000u
#define S_IFLNK  0xA000u
#define S_IFSOCK 0xC000u
#define S_ISREG(m)  (((m) & S_IFMT) == S_IFREG)
#define S_ISDIR(m)  (((m) & S_IFMT) == S_IFDIR)
#define S_ISCHR(m)  (((m) & S_IFMT) == S_IFCHR)
#define S_ISBLK(m)  (((m) & S_IFMT) == S_IFBLK)
#define S_ISFIFO(m) (((m) & S_IFMT) == S_IFIFO)
#define S_ISLNK(m)  (((m) & S_IFMT) == S_IFLNK)
#define S_ISSOCK(m) (((m) & S_IFMT) == S_IFSOCK)

#define S_IRWXU 0700u
#define S_IRUSR 0400u
#define S_IWUSR 0200u
#define S_IXUSR 0100u
#define S_IRWXG 0070u
#define S_IRGRP 0040u
#define S_IWGRP 0020u
#define S_IXGRP 0010u
#define S_IRWXO 0007u
#define S_IROTH 0004u
#define S_IWOTH 0002u
#define S_IXOTH 0001u

struct stat {
    uint32_t        st_ino;
    uint32_t        st_dev, st_nlink, st_uid, st_gid, st_blksize;
    uint32_t        st_mode;
    uint32_t        st_size;
    uint32_t        st_blocks;
    struct timespec st_atim;
    struct timespec st_mtim;
    struct timespec st_ctim;
};

#define st_atime st_atim.tv_sec
#define st_mtime st_mtim.tv_sec
#define st_ctime st_ctim.tv_sec

int fchmod(int fd, mode_t mode);
mode_t umask(mode_t mask);
int stat(const char* path, struct stat* st);
int fstat(int fd, struct stat* st);
int lstat(const char* path, struct stat* st);
int fstatat(int dirfd, const char* path, struct stat* st, int flags);
int mkdir(const char* path, uint32_t mode);
int chmod(const char* path, uint32_t mode);

#ifdef __cplusplus
}
#endif
