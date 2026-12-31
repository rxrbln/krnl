// vrtl: a converter that programs write sample by sample: the Sound Blaster's direct mode, a Covox at the printer port
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stddef.h>
#include <stdint.h>

#include <vector>

namespace vrtl {

// The output is mixed later than the program writes, so the levels are kept with their times.
class DirectDac {
public:
    void write(int32_t level, uint64_t now) {
        if (_changes.size() == kMost) _changes.clear(); // nothing plays them
        _changes.push_back({now, level}), _last = now;
    }
    void stop() { _changes.clear(), _level = 0; }
    bool active() const { return _level || !_changes.empty(); }

    // Adds frames of `step` ns from t0 on, each the average of the levels in its time; gain in 1 / 65536
    void mix(int32_t* sides, size_t frames, uint64_t t0, uint32_t step, const int32_t* gain) {
        const uint32_t per_ns = ~0u / step; // in 1 / 2^32
        size_t next = 0;
        for (size_t f = 0; f < frames; ++f, t0 += step) {
            const uint64_t end = t0 + step;
            uint64_t at = t0;
            int64_t sum = 0;
            for (; next < _changes.size() && _changes[next].time < end; ++next) {
                const Change& c = _changes[next];
                if (c.time > at) sum += int64_t{_level} * static_cast<uint32_t>(c.time - at), at = c.time;
                _level = c.level;
            }
            const int32_t v = at == t0 ? _level : static_cast<int32_t>((sum + int64_t{_level} * static_cast<uint32_t>(end - at)) * per_ns >> 32);
            for (uint32_t side = 0; side < 2; ++side) sides[f * 2u + side] += static_cast<int32_t>(int64_t{v} * gain[side] >> 16);
            if (_level && t0 > _last + kHeld) _level -= (_level + (_level < 0 ? 1 - kDecay : kDecay - 1)) / kDecay; // silence without a click
        }
        _changes.erase(_changes.begin(), _changes.begin() + static_cast<ptrdiff_t>(next));
    }

private:
    static constexpr size_t kMost = 16384;
    static constexpr uint64_t kHeld = 250'000'000;
    static constexpr int32_t kDecay = 1024;
    struct Change {
        uint64_t time;
        int32_t level;
    };
    std::vector<Change> _changes{};
    uint64_t _last = 0;
    int32_t _level = 0;
};

} // namespace vrtl
