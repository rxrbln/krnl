// SYS_CLK of the JZ4780 audio controller: EPLL settings and the sequence that changes them
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#pragma once

#include <stdint.h>

#include "abi/ring.h"

namespace ci20 {

// Registers: JZ4780 Programming Manual 18.1.2.5 (I2SCDR), 18.1.2.29 (CPEPCR); Linux jz4780-cgu.c:304,412-423
constexpr uint32_t kI2sCdr = 0x10000060u, kEpllCtl = 0x10000018u;
constexpr uint32_t kI2sFromPll = 1u << 31, kI2sPllEpll = 1u << 30, kI2sCe = 1u << 29, kI2sBusy = 1u << 28, kI2sStop = 1u << 27;
constexpr uint32_t kEpllM = 0x1FFFu << 19, kEpllN = 0x3Fu << 13, kEpllOd = 0xFu << 9;
constexpr uint32_t kEpllOn = 1u << 4, kEpllBypass = 1u << 1, kEpllEnable = 1u << 0;
constexpr uint32_t kAiccr = 0x10020004u, kAicPlays = 1u << 1, kAicRecords = 1u << 0;

// 48 MHz / 25 is a divisor of both 48000 * 256 * 40 and 44100 * 256 * 50, so every audio rate is met exactly. Manual 18.1.3.1:
// the reference has at least 183 kHz, the oscillator 300 to 1500 MHz, the faster the better; as for the VPLL up to 1200 MHz are used.
constexpr uint32_t kEpllExtHz = 48'000'000u, kEpllRefDiv = 25u, kEpllStepHz = kEpllExtHz / kEpllRefDiv;
constexpr uint32_t kEpllMinHz = 300'000'000u, kEpllMaxHz = 1'200'000'000u, kI2sDivMax = 256u;

struct AudioPll {
    uint32_t m = 0, div = 0;
};

inline bool audio_pll(uint32_t hz, AudioPll& out) {
    if (!hz || hz > kEpllMaxHz) return false;
    uint32_t div = kEpllMaxHz / hz;
    if (div > kI2sDivMax) div = kI2sDivMax;
    for (; div && hz * div >= kEpllMinHz; --div) {
        if (hz * div % kEpllStepHz) continue;
        out = {hz * div / kEpllStepHz, div};
        return true;
    }
    return false;
}

template <typename Io>
bool i2s_divider(Io& io, uint32_t cdr) {
    io.write(kI2sCdr, cdr);
    for (uint32_t us = 0; us < 1000u; ++us) {
        if (!(io.read(kI2sCdr) & kI2sBusy)) return true;
        io.delay_us(1);
    }
    return false;
}

// Io as for set_pixel_clock. The multiplexers are not free of glitches: the clock stands still while the PLL and the source
// change. Bounded, as it runs with interrupts off.
template <typename Io>
int32_t set_audio_clock(Io& io, uint32_t hz) {
    AudioPll p;
    if (hz && !audio_pll(hz, p)) return abi::kErrInval;
    if (io.read(kAiccr) & (kAicPlays | kAicRecords)) return abi::kErrBusy;
    const uint32_t old = io.read(kI2sCdr) & ~kI2sBusy;
    (void)i2s_divider(io, old | kI2sCe | kI2sStop); // stays busy without a running source
    const uint32_t keep = io.read(kEpllCtl) & ~(kEpllM | kEpllN | kEpllOd | kEpllBypass | kEpllEnable | kEpllOn);
    if (!hz) {
        io.write(kEpllCtl, keep);
        return 0;
    }
    const uint32_t ctl = keep | (p.m - 1u) << 19 | (kEpllRefDiv - 1u) << 13;
    io.write(kEpllCtl, ctl);
    io.write(kEpllCtl, ctl | kEpllEnable);
    for (uint32_t us = 0; !(io.read(kEpllCtl) & kEpllOn); us += 10u) {
        if (us == 10000u) return abi::kErrIo;
        io.delay_us(10);
    }
    const uint32_t cdr = kI2sFromPll | kI2sPllEpll | kI2sCe | (p.div - 1u);
    if (i2s_divider(io, cdr | kI2sStop) && i2s_divider(io, cdr)) return 0;
    io.write(kI2sCdr, cdr | kI2sStop);
    return abi::kErrIo;
}

} // namespace ci20
