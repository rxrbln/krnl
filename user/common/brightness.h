// Adjust a framebuffer backlight in five percentage point steps.
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "read_all.h"

namespace usr {

inline void step_brightness(abi::IoRing& ring, int direction) {
    constexpr char ctl[] = "/dev/fb0/ctl";
    constexpr char key[] = " brightness=";
    Vec<char> status;
    if (!read_all(ring, ctl, status)) return;
    for (size_t i = 0; i + sizeof(key) < status.size(); ++i) {
        if (__builtin_memcmp(status.data() + i, key, sizeof(key) - 1)) continue;
        const char* q = status.data() + i + sizeof(key) - 1;
        if (*q < '0' || *q > '9') return;
        int level = 0;
        while (*q >= '0' && *q <= '9') {
            level = level * 10 + *q++ - '0';
            if (level > 100) return;
        }
        if (*q > ' ' || level < 5) return;
        const int next = level + direction * 5;
        char cmd[32] = "set brightness ";
        const size_t n = append_uint(cmd, sizeof("set brightness ") - 1, next < 5 ? 5 : next > 100 ? 100 : next);
        const int32_t fd = p9_open(ring, ctl, abi::kOpenWrite);
        if (fd >= 0) {
            (void)write(ring, fd, cmd, n);
            (void)close(ring, fd);
        }
        return;
    }
}

} // namespace usr
