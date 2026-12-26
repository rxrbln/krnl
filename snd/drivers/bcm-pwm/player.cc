// Samples through a PWM block of the BCM2835 to BCM2711
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
//
// Registers: BCM2835 ARM Peripherals 9.6, BCM2711 ARM Peripherals 8.6

#include "drivers/bcm-pwm/player.h"

namespace snd::bcm {
namespace {

constexpr uint32_t kControl = 0x00, kStatus = 0x04, kRequests = 0x08, kRange1 = 0x10, kRange2 = 0x20;
constexpr uint32_t kPlay = 1u << 0 | 1u << 5 | 1u << 8 | 1u << 13; // both channels, from the FIFO
constexpr uint32_t kClearFifo = 1u << 6, kErrors = 0x13Cu;
constexpr uint32_t kRequestsOn = 1u << 31 | 7u << 8 | 7u; // panic and request below 8 words

} // namespace

bool PwmPlayer::init(const Dma& dma, uintptr_t pwm, uint32_t clock_hz, bool right_first) {
    _dma = dma, _pwm = pwm, _clock_hz = clock_hz, _right_first = right_first;
    // QEMU has no such block, some of its machines have RAM there: the bit that clears the FIFO always reads as 0.
    usr::mmio_le_w32(_pwm + kRange1, 1234u);
    usr::mmio_le_w32(_pwm + kControl, kClearFifo);
    return usr::mmio_le_r32(_pwm + kRange1) == 1234u && !(usr::mmio_le_r32(_pwm + kControl) & kClearFifo) && set_rate(48000u);
}

bool PwmPlayer::set_rate(uint32_t hz) {
    if (hz < 8000u || hz > 48000u) return false;
    if (hz == _rate) return true;
    _rate = hz, _range = (_clock_hz + hz / 2u) / hz;
    restart();
    return true;
}

void PwmPlayer::stop() {
    usr::mmio_le_w32(_pwm + kRequests, 0u);
    usr::mmio_le_w32(_pwm + kControl, 0u);
    _error[0] = _error[1] = 0;
}

void PwmPlayer::start() {
    usr::mmio_le_w32(_pwm + kRange1, _range);
    usr::mmio_le_w32(_pwm + kRange2, _range);
    usr::mmio_le_w32(_pwm + kStatus, kErrors);
    usr::mmio_le_w32(_pwm + kControl, kPlay | kClearFifo);
    usr::mmio_le_w32(_pwm + kRequests, kRequestsOn);
}

void PwmPlayer::convert(uint32_t, const int32_t (&s)[2], uint32_t (&v)[2]) {
    for (uint32_t ch = 0; ch < 2u; ++ch) {
        const uint32_t x = static_cast<uint32_t>(s[ch] + 32768) * _range + _error[ch];
        v[ch != uint32_t{_right_first}] = x >> 16, _error[ch] = x & 0xFFFFu;
    }
}

} // namespace snd::bcm
