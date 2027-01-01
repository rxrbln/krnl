// vrtl: RIFF AVI player for Video for Windows
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#pragma once

#include <stdint.h>
#include <vector>

namespace vrtl {

class Indeo4;

class Avi {
public:
    Avi() = default;
    ~Avi();
    Avi(const Avi&) = delete;
    Avi& operator=(const Avi&) = delete;

    bool open(int fd); // consumes fd even on error
    bool open(std::vector<uint8_t>&& bytes);
    uint32_t width() const { return _width; }
    uint32_t height() const { return _height; }
    uint32_t frames() const { return static_cast<uint32_t>(_frames.size()); }
    uint32_t frame_ms(uint32_t frame) const { return _fps ? static_cast<uint32_t>(uint64_t{frame} * _scale * 1000 / _fps) : 0; }
    uint32_t duration_ms() const { return frame_ms(frames()); }
    uint32_t frame_at(uint32_t ms) const;
    bool decode(uint32_t frame);
    const uint32_t* pixels() const { return _pixels.data(); }
    const std::vector<uint8_t>& pcm() const { return _pcm; } // unsigned 8-bit interleaved
    uint32_t rate() const { return _rate; }
    uint32_t channels() const { return _channels; }

private:
    friend class WinAvi;
    void clear();
    bool keyframe(uint32_t frame) const;
    struct Packet { uint32_t offset, size; };
    bool scan(uint32_t begin, uint32_t end, unsigned depth, uint32_t list);
    uint32_t _width = 0, _height = 0, _fps = 0, _scale = 0, _next = 0;
    uint32_t _rate = 0, _channels = 0;
    uint32_t _stream = 0, _video = ~0u, _audio = ~0u;
    std::vector<uint8_t> _bytes, _pcm;
    std::vector<Packet> _frames;
    std::vector<uint32_t> _pixels;
    Indeo4* _decoder = nullptr;
};

} // namespace vrtl
