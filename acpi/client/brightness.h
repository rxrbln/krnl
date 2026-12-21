// ACPI video brightness and Eee PC WMI notifications
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "acpi/client/value.h"
#include "acpi/core/device.h"
#include "acpi/core/aml_util.h"

namespace acpi {

// The first two entries are AC and battery defaults. Firmware may list
// the remaining levels in either order, with duplicates.
struct Brightness {
    bool supported[101]{};

    bool load(Reader r) {
        Reader::Item package;
        uint64_t level;
        if (!r.next(package) || package.type != abi::kAcpiPackage || package.len < 3) return false;
        for (uint32_t i = 0; i < package.len; ++i) {
            if (!r.next_int(level) || level > 100) return false;
            if (i >= 2) supported[level] = true;
        }
        return true;
    }

    int step(int current, int direction) const {
        if (direction != 1 && direction != -1) return current;
        for (int i = current + direction; i >= 0 && i <= 100; i += direction)
            if (supported[i]) return i;
        return current;
    }
};

inline bool notification(const char* line, const char* end, const char* path, uint64_t& code) {
    size_t len = 0;
    while (path[len]) ++len;
    if (static_cast<size_t>(end - line) <= len + 3 || __builtin_memcmp(line, path, len) || __builtin_memcmp(line + len, " 0x", 3)) return false;
    code = 0;
    for (const char* q = line + len + 3; q < end; ++q) {
        const int d = acpi::digit(*q);
        if (d < 0 || code > 0xf) return false;
        code = code * 16 + d;
    }
    return true;
}

// WMI descriptors contain a GUID, two identifier bytes, instance count and flags.
inline int eeepc_event(Reader r) {
    Reader::Item wdg;
    if (!r.next(wdg) || wdg.type != abi::kAcpiBuffer || wdg.len % 20) return -1;
    uint8_t guid[16];
    if (!uuid("ABBC0F72-8EA1-11D1-00A0-C90629100000", guid)) return -1;
    for (uint32_t i = 0; i < wdg.len; i += 20) {
        const uint8_t* p = wdg.data + i;
        if ((p[19] & 8) && p[18] && !__builtin_memcmp(p, guid, 16)) return p[16];
    }
    return -1;
}

inline int brightness_direction(bool wmi, uint64_t code) {
    if (!wmi) return code == 0x86 ? 1 : code == 0x87 ? -1 : 0;
    if (code >= 0x11 && code <= 0x1f) return 1;
    if (code >= 0x20 && code <= 0x2e) return -1;
    return 0;
}

// Some systems report the same press via both video and WMI. Follow only
// the first brightness source. If the BIOS handles a press, stay passive.
struct BrightnessKeys {
    int last;
    bool apply;
    int source = -1;

    int target(const Brightness& levels, bool wmi, uint64_t code, int now) {
        const int direction = brightness_direction(wmi, code);
        if (!direction || (source >= 0 && source != wmi)) return now;
        source = wmi;
        if (now != last) apply = false;
        return apply ? levels.step(now, direction) : now;
    }
};

} // namespace acpi
