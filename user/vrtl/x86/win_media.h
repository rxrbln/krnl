// vrtl: Win16 multimedia devices
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "avi.h"
#include <stdint.h>
#include <memory>
#include <string>
#include <vector>

namespace vrtl {

class Win;

class WinMedia {
public:
    uint32_t dispatch(Win&, uint16_t ordinal, uint32_t args);
    void pump(Win&);
    void beep(Win&);
    // The Win audio worker invokes these under _dsound_mutex.
    bool active(const Win&) const;
    void mix(Win&, int32_t* dst, uint32_t frames);
    void wave_done(uint32_t header);
    void advance_wave(uint32_t n) { wave_frames += n; }

private:
    struct Device {
        uint16_t id = 0, callback = 0;
        uint32_t format = 0, position = 0, data = 0;
        std::string alias;
    } cd, movie;
    std::unique_ptr<Avi> avi;
    int x = 0, y = 0, width = 0, height = 0;
    uint16_t window = 0, child = 0, avi_probe = 0;
    uint32_t movie_start = 0, movie_end = 0, last_frame = ~0u;
    bool cd_playing = false;
    bool playing = false, paused = false, drawing = false;
    // Mixer-visible state only changes under the audio lock.
    struct Pcm {
        std::vector<uint8_t> data;
        uint64_t cursor = 0;
        uint32_t channels = 0, bytes = 0, rate = 0;
        bool loop = false, running = false;
        void mix(const std::vector<uint8_t>& samples, int32_t*, uint32_t);
    } effect, soundtrack;
    uint16_t wave_callback = 0;
    uint64_t wave_frames = 0;
    uint32_t traced_second = ~0u;
    struct Header { uint32_t va, farptr; };
    std::vector<Header> pending;
    std::vector<uint32_t> completed;
    struct Stream {
        std::vector<uint8_t> data;
        uint32_t pos = 0, buffer = 0, capacity = 0, next = 0;
        uint32_t owned = 0;
        bool used = false, memory = false;
    };
    std::vector<Stream> streams;
    uint32_t command(Win&, uint16_t id, uint16_t msg, uint32_t flags, uint32_t params);
    uint32_t play_sound(Win&, uint32_t ptr, uint16_t flags);
    uint32_t wave(Win&, uint16_t ordinal, uint32_t args);
    uint32_t mmio(Win&, uint16_t ordinal, uint32_t args);
    void wake(Win&);
    void notify(Win&, Device&, uint16_t result);
    void draw(Win&);
};

} // namespace vrtl
