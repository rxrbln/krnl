// Minimal POSIX directory traversal header (DIR, dirent)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define DT_UNKNOWN 0
#define DT_DIR     4
#define DT_REG     8

struct dirent {
    uint8_t d_type;
    char d_name[256];
};

typedef struct krnl_dir DIR;

DIR* opendir(const char* path);
struct dirent* readdir(DIR* dirp);
void rewinddir(DIR* dirp);
int closedir(DIR* dirp);
int dirfd(DIR* dirp);

#ifdef __cplusplus
}
#endif
