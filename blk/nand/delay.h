// Delays of some ns between bus cycles, by steps that were counted against the clock
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "common/ring_client.h"

namespace blk::nand {

// step() takes its time: a register read, or a short loop
class Delay {
public:
    // The fastest of some rounds, as others may run in between
    template <class Step> bool calibrate(abi::IoRing& ring, Step step) {
        for (uint32_t round = 0; round < 8u; ++round) {
            const uint64_t start = usr::clock_us(ring);
            uint32_t steps = 0;
            uint64_t us = 0;
            while (start && us < 100u && steps < 1'000'000u) {
                for (uint32_t i = 0; i < 200u; ++i, ++steps) step();
                us = usr::clock_us(ring) - start;
            }
            const uint32_t rate = us ? static_cast<uint32_t>(uint64_t{steps} * 1250u / us) : 0u; // and a quarter to be safe
            if (rate > _per_ms) _per_ms = rate;
        }
        return _per_ms != 0;
    }
    template <class Step> void wait_ns(uint32_t ns, Step step) const {
        for (uint32_t n = static_cast<uint32_t>(uint64_t{ns} * _per_ms / 1'000'000u) + 2u; n; --n) step();
    }

private:
    uint32_t _per_ms = 0;
};

} // namespace blk::nand
