// vrtl: sound of a device that makes its samples by the clock, as a stream of the host
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "sound_out.h"

#include "libc/unistd.h"

namespace vrtl {

bool SoundOut::available() {
#ifdef __linux__
    return false;
#else
    return access(kSoundPath, F_OK) == 0;
#endif
}

void SoundOut::start(uint32_t rate) {
    if (rate != _rate) {
        _stream.close(_ring); // which plays the rest
        _rate = rate, _rest = 0;
        if (available()) (void)_stream.open(_ring, kSoundPath, {rate, 2, 16});
    }
    const uint32_t have = _stream ? _stream.queued() : 0u;
    if (have < bytes(kStartMs)) play(nullptr, (bytes(kStartMs) - have) / kFrame);
}

void SoundOut::play(const int16_t* samples, uint32_t frames) {
    if (samples && _stream && _stream.queued() == 0u) {
        // Recover from an underrun immediately with a fresh cushion instead of staying on the cliff edge.
        const uint32_t pad = bytes(kStartMs > 20u ? kStartMs - 20u : kStartMs) / kFrame;
        if (pad) play(nullptr, pad);
    }
    const uint8_t* from = reinterpret_cast<const uint8_t*>(samples);
    for (uint32_t left = frames * kFrame; left && _stream;) {
        uint32_t n = left;
        uint8_t* const to = _stream.room(n);
        if (!n) return; // the host's card has stopped
        if (from) __builtin_memcpy(to, from, n), from += n;
        else __builtin_memset(to, 0, n);
        if (!_stream.commit(_ring, n)) return;
        left -= n;
    }
}

uint32_t SoundOut::frames_in(uint64_t ns) {
    constexpr uint64_t kSecond = 1'000'000'000;
    uint64_t rate = _rate;
    if (_stream) {
        const uint32_t queued = _stream.queued();
        if (queued < bytes(kLeastMs / 2u)) rate += rate / 50u;
        else if (queued < bytes(kLeastMs)) rate += rate / 200u;
        else if (queued > bytes(kMostMs)) rate -= rate / 200u;
    }
    _rest += ns * rate;
    const uint32_t frames = static_cast<uint32_t>(_rest / kSecond);
    _rest %= kSecond;
    return frames;
}

} // namespace vrtl
