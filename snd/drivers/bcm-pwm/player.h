// Samples through a PWM block of the BCM2835 to BCM2711
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "drivers/bcm-common/ring_player.h"

namespace snd::bcm {

class PwmPlayer : public RingPlayer<PwmPlayer> {
public:
    // clock_hz: input of the block. right_first: its first channel is the right side. False without the hardware
    bool init(const Dma& dma, uintptr_t pwm, uint32_t clock_hz, bool right_first);
    bool set_rate(uint32_t hz);

private:
    friend class RingPlayer<PwmPlayer>;
    void stop();
    void start();
    uint32_t lead() const { return _rate * 20u / 1000u; } // a ramp from 0 V to the middle, against the click
    void lead_in(uint32_t at, uint32_t n, uint32_t (&v)[2]) const { v[0] = v[1] = static_cast<uint32_t>(uint64_t{_range / 2u} * at / n); }
    void convert(uint32_t at, const int32_t (&s)[2], uint32_t (&v)[2]);
    void silent(uint32_t, uint32_t (&v)[2]) const { v[0] = v[1] = _range / 2u; }

    uintptr_t _pwm = 0;
    uint32_t _clock_hz = 0, _range = 0;
    uint32_t _error[2]{};       // of the rounding, goes into the next sample
    bool _right_first = false;
};

} // namespace snd::bcm
