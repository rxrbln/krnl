// vrtl: sound of a device that makes its samples by the clock, as a stream of the host
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "common/pcm_stream.h"

namespace vrtl {

inline constexpr char kSoundPath[] = "/dev/snd/pcmC0D0p";

class SoundOut {
public:
    explicit SoundOut(abi::IoRing& ring) : _ring(ring) {}
    ~SoundOut() { _stream.close(_ring); }
    static bool available();

    // Stereo samples of 16 bits at a rate, after a pause with some silence before them
    void start(uint32_t rate);
    void play(const int16_t* samples, uint32_t frames); // nullptr: silence
    // How many frames to make for so much time: the clock of the host's card differs from ours.
    uint32_t frames_in(uint64_t ns);
    uint32_t effective_rate(uint32_t rate) const;

private:
    static constexpr uint32_t kStartMs = 100, kRecoverMs = 24, kLeastMs = 50, kMostMs = 160; // that are queued
    static constexpr uint32_t kFrame = 4;
    uint32_t bytes(uint32_t ms) const { return _rate * ms / 1000u * kFrame; }

    abi::IoRing& _ring;
    usr::PcmStream _stream{};
    uint32_t _rate = 0;
    uint64_t _rest = 0; // of a frame, in 1 / 10^9
};

} // namespace vrtl
