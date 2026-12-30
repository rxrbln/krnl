// USB host controllers that are not on PCI
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "common/read_all.h"
#include "common/vec.h"

namespace usr {

// In /dev/bus/platform/*/compatible. The USB service is started for these, and its clients wait for it.
inline constexpr const char* kBoardUsbHosts[] = {
    "allwinner,sun20i-d1-ehci", "allwinner,sun20i-d1-ohci", "allwinner,sun50i-a64-ehci", "allwinner,sun50i-a64-ohci",
    "brcm,bcm2708-usb", "brcm,bcm2835-usb", "generic-ehci", "generic-ohci",
    "ingenic,jz4780-ehci", "ingenic,jz4780-ohci", "ingenic,jz4780-otg", "rockchip,rk3066-usb", "rockchip,rk3326-usb",
    "snps,dwc2", "snps,dwc3", "usb-dwc2", "usb-ehci", "usb-ohci",
};

// Whether /dev/bus/platform has a device that is one of `compatibles`
template <size_t N>
inline bool board_has(abi::IoRing& ring, const char* const (&compatibles)[N]) {
    constexpr char kDir[] = "/dev/bus/platform/", kAttr[] = "compatible";
    Vec<char> names, path, compat;
    if (!read_all(ring, "/dev/bus/platform", names)) return false;
    for (size_t at = 0; at < names.size();) {
        const char* const name = names.data() + at;
        const size_t len = cstr_len(name);
        at += len + 1u;
        if (!len) continue;
        path.clear();
        const bool slash = name[len - 1u] == '/';
        if (!path.append(kDir, sizeof(kDir) - 1u) || !path.append(name, len) || (!slash && !path.push('/')) || !path.append(kAttr, sizeof(kAttr))) return false;
        if (!read_all(ring, path.data(), compat)) continue;
        size_t n = 0;
        while (n < compat.size() && compat[n] != '\0' && compat[n] != '\n') ++n;
        for (const char* c : compatibles) {
            if (cstr_len(c) == n && __builtin_memcmp(c, compat.data(), n) == 0) return true;
        }
    }
    return false;
}

inline bool board_has_usb(abi::IoRing& ring) { return board_has(ring, kBoardUsbHosts); }

} // namespace usr
