// Minimal POSIX ioctl constants and declaration
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define TIOCGWINSZ    0x5413u
#define TIOCSWINSZ    0x5414u
#define TIOCSCTTY     0x540eu
#define TIOCNOTTY     0x5422u

struct winsize {
    uint16_t ws_row, ws_col, ws_xpixel, ws_ypixel;
};

#define FIONBIO       0x5421u
#define FIONREAD      0x541Bu
#define SIOCGIFCONF   0x8912u
#define SIOCGIFFLAGS  0x8913u
#define SIOCGIFADDR   0x8915u
#define SIOCGIFNETMASK 0x891Bu

int ioctl(int fd, unsigned long request, ...);

#ifdef __cplusplus
}
#endif
