// vrtl: what the host records, for a device that takes its samples by the clock
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "common/byte_queue.h"
#include "common/pcm_convert.h"
#include "sync.h"

namespace vrtl {

// A thread of its own waits for the samples and stops cleanly on destruction.
class SoundIn {
public:
    ~SoundIn();
    // The next frame at a rate, both sides; silence while the host has none
    void frame(uint32_t rate, int16_t (&sides)[2]);

private:
    bool open();
    void work();
    void fill(uint32_t rate);

    static constexpr size_t kFrames = 64;
    int _fd = -1;
    bool _started = false, _ready = false; // _ready: the format is known
    bool _stopping = false;
    Waker _waker;
    Thread _thread;
    Mutex _mutex; // for _ready, the samples and their format
    usr::ByteQueue _recorded;
    snd::PcmFormat _format{};
    snd::PcmReader _reader{};
    uint32_t _rate = 0;
    uint8_t _raw[4096];
    size_t _have = 0;
    int32_t _made[kFrames * 2];
    size_t _count = 0, _next = 0;
    uint32_t _wait = 0; // frames of silence until it looks again
};

} // namespace vrtl
