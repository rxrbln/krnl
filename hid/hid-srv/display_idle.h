// Firmware console idle policy. The event queues keep the wake event.
// SPDX-License-Identifier: GPL-2.0-only
#pragma once

#include "abi/input.h"
#include <stddef.h>

namespace hid {

struct DisplayIdle {
    uint32_t seconds = 600;
    uint64_t last = 0;
    bool activity = true;
    bool dark = false;

    void input(const abi::InputEvent& ev) {
        const auto type = static_cast<abi::InputEvType>(ev.type);
        if (type == abi::InputEvType::kKey || type == abi::InputEvType::kBtn || type == abi::InputEvType::kAbs ||
            (type == abi::InputEvType::kRel && ev.value)) activity = true;
    }

    bool configure(const char* value, size_t n) {
        if (n && value[n - 1] == '\n') --n;
        if (!n) return false;
        uint32_t s = 0;
        for (size_t i = 0; i < n; ++i) {
            if (value[i] < '0' || value[i] > '9') return false;
            s = s * 10 + (value[i] - '0');
            if (s > 86400) return false;
        }
        seconds = s;
        activity = true;
        return true;
    }

    // Return the next deadline in ms, or zero to wait for input indefinitely.
    template <class Set> uint32_t update(uint64_t now, Set set_dark) {
        if (activity || now < last) {
            last = now;
            if (dark && !set_dark(false)) return 100; // retry wake even without more input
            dark = activity = false;
        }
        if (!seconds || dark) return 0;
        const uint32_t limit = seconds * 1000;
        if (now - last < limit) return limit - static_cast<uint32_t>(now - last);
        if (set_dark(true)) dark = true;
        else last = now;
        return dark ? 0 : limit;
    }
};

} // namespace hid
