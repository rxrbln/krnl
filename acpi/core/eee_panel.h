// Eee PC 1001P BIOS brightness quirk.
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#pragma once
#include <stdint.h>
#include <stddef.h>
namespace acpi {
// This DSDT uses indices 0..15 for _BQC and _BCM, even though _BCL
// advertises percentages. Do not infer that convention from a model name.
inline bool eee_indexed_panel(const uint8_t* h, size_t n) {
    static constexpr uint8_t id[] = {'D','S','D','T',0x96,0x8c,0,0,2,0x93,'A','1','4','1','4',0,'A','1','4','1','4','0','0','0',0,0,0,0};
    return n >= sizeof(id) && !__builtin_memcmp(h, id, sizeof(id));
}
inline int eee_panel_step(uint8_t query, uint64_t level) {
    if (level > 15) return -1;
    if (query == 0x0b && level) return static_cast<int>(level) - 1;
    if (query == 0x0d && level < 15) return static_cast<int>(level) + 1;
    return -1;
}
}
