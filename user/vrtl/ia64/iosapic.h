// vrtl: virtual IA-64 IOSAPIC (24 redirection entries, level/edge delivery, EOI)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stdint.h>

namespace vrtl::ia64 {

class Iosapic {
public:
    static constexpr uint32_t kPins = 24u;

    struct Delivery {
        bool     fire = false;
        uint32_t dest_vcpu = 0;
        uint8_t  vector = 0;
    };

    Iosapic();

    uint32_t read(uint64_t offset) const;
    Delivery write(uint64_t offset, uint32_t val);
    Delivery set_level(uint32_t pin, bool level);

private:
    uint32_t _regsel = 0;
    uint32_t _level = 0;
    uint32_t _irr = 0;
    uint64_t _redtbl[kPins]{};
};

} // namespace vrtl::ia64
