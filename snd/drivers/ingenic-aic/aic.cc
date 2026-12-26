// Ingenic JZ4780 AIC: the I2S link to the on-chip codec or the HDMI transmitter, its FIFOs and the codec's register port
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/ingenic-aic/aic.h"

namespace snd::ingenic {
namespace {

// JZ4780 Programming Manual 12.2 and 14.3
constexpr uint32_t kAicfr = 0x00, kAiccr = 0x04, kI2scr = 0x10, kAicsr = 0x14, kI2ssr = 0x1C, kI2sdiv = 0x30;
constexpr uint32_t kRgadw = 0xA4, kRgdata = 0xA8;

constexpr uint32_t kCfrEnable = 1u << 0, kCfrSyncOut = 1u << 1, kCfrBitClockOut = 1u << 2, kCfrI2s = 1u << 4, kCfrInternalCodec = 1u << 5;
// The DMA moves 16 samples for a request: at 16 or more received ones, at 32 or fewer of 64 to send
constexpr uint32_t kCfrThresholds = 7u << 24 | 16u << 16;

constexpr uint32_t kCcrRecord = 1u << 0, kCcrReplay = 1u << 1, kCcrRxFlush = 1u << 7, kCcrTxFlush = 1u << 8, kCcrRxDma = 1u << 15;
constexpr uint32_t kCcrStereo16 = 1u << 24 | 1u << 19 | 1u << 16;

constexpr uint32_t kScrSysClock = 1u << 4, kScrStopBitClock = 1u << 12;
constexpr uint32_t kSrUnderrun = 1u << 5, kSrOverrun = 1u << 6, kSsrBusy = 1u << 2;
constexpr uint32_t kRgWrite = 1u << 16;

constexpr uint32_t kFrameUs = 250; // two frames at 8 kHz

} // namespace

void Aic::control(uint32_t clear, uint32_t set) const { w(kAiccr, (r(kAiccr) & ~clear) | set); }

bool Aic::wait_clear(uint32_t reg, uint32_t bits, uint32_t us) const {
    for (; r(reg) & bits; --us) {
        if (!us) return false;
        _io.delay_us(1);
    }
    return true;
}

void Aic::off() {
    control(kCcrReplay | kCcrRecord | kTxDma | kCcrRxDma, 0);
    (void)wait_clear(kI2ssr, kSsrBusy, kFrameUs);
    w(kI2scr, r(kI2scr) | kScrStopBitClock);
    w(kAicfr, r(kAicfr) & ~kCfrEnable);
}

// Directions change only while the bit clock is stopped (12.2.1)
void Aic::link(uint32_t config) {
    w(kAicfr, kCfrThresholds | kCfrI2s | config);
    w(kAiccr, kCcrStereo16);
    w(kAicsr, 0);
    w(kAicfr, kCfrThresholds | kCfrI2s | config | kCfrEnable);
    w(kI2scr, kScrSysClock);
}

void Aic::use_codec() { link(kCfrInternalCodec); }

void Aic::use_hdmi(uint32_t clocks_per_bit) {
    w(kI2sdiv, clocks_per_bit - 1u);
    link(kCfrBitClockOut | kCfrSyncOut);
}

// 12.4.5: a first frame that runs out keeps the codec from exchanging left and right
void Aic::replay_start() {
    control(kTxDma, kCcrTxFlush);
    w(kAicsr, r(kAicsr) & ~kSrUnderrun);
    w(kFifoPort, 0), w(kFifoPort, 0);
    control(0, kCcrReplay);
    for (uint32_t us = 0; us < 2 * kFrameUs && !(r(kAicsr) & kSrUnderrun); ++us) _io.delay_us(1);
}

void Aic::replay_stop() {
    control(kTxDma | kCcrReplay, 0);
    if (!(r(kAiccr) & kCcrRecord)) (void)wait_clear(kI2ssr, kSsrBusy, kFrameUs);
}

bool Aic::underrun() {
    const uint32_t v = r(kAicsr);
    if (!(v & kSrUnderrun)) return false;
    w(kAicsr, v & ~kSrUnderrun);
    return true;
}

void Aic::record_start() {
    control(0, kCcrRxFlush);
    w(kAicsr, r(kAicsr) & ~kSrOverrun);
    control(0, kCcrRecord | kCcrRxDma);
}

void Aic::record_stop() { control(kCcrRecord | kCcrRxDma, 0); }

// 14.4.1; both need SYS_CLK
void Aic::codec_write(uint8_t reg, uint8_t v) {
    (void)wait_clear(kRgadw, kRgWrite, kFrameUs);
    const uint32_t word = uint32_t{reg} << 8 | v;
    w(kRgadw, word);
    w(kRgadw, word | kRgWrite);
    (void)wait_clear(kRgadw, kRgWrite, kFrameUs);
}

uint8_t Aic::codec_read(uint8_t reg) {
    (void)wait_clear(kRgadw, kRgWrite, kFrameUs);
    w(kRgadw, uint32_t{reg} << 8);
    return static_cast<uint8_t>(r(kRgdata));
}

} // namespace snd::ingenic
