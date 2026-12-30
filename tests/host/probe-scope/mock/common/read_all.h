// Host-test replacement for user/common/read_all.h: /dev/pci and /proc/cmdline come from the test
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "common/ring_client.h"
#include "common/vec.h"

namespace usr {

inline const char* g_test_pci = "";
inline const char* g_test_cmdline = "";

inline bool read_all(abi::IoRing&, const char* path, Vec<char>& out) {
    out.clear();
    const char* text = !__builtin_strcmp(path, "/dev/pci") ? g_test_pci : !__builtin_strcmp(path, "/proc/cmdline") ? g_test_cmdline : nullptr;
    if (!text || !*text) return false;
    for (const char* c = text; *c; ++c)
        if (!out.push(*c)) return false;
    return out.push('\0');
}

} // namespace usr
