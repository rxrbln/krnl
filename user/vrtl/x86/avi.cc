// vrtl: RIFF AVI player for Video for Windows
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "avi.h"
#include "indeo4.h"
#include <unistd.h>
#include <string.h>

namespace vrtl {
namespace {
uint16_t word(const uint8_t* p) { return static_cast<uint16_t>(p[0] | (p[1] << 8)); }
uint32_t dword(const uint8_t* p) { return word(p) | (uint32_t{word(p + 2)} << 16); }
bool tag(const uint8_t* p, const char* s) { return !memcmp(p, s, 4); }
}

Avi::~Avi() { delete _decoder; }

void Avi::clear() {
    delete _decoder;
    _decoder = nullptr;
    _width = _height = _fps = _scale = _next = 0;
    _rate = _channels = _stream = 0;
    _video = _audio = ~0u;
    _bytes.clear();
    _pcm.clear();
    _frames.clear();
    _pixels.clear();
}

bool Avi::open(int fd) {
    if (fd < 0) return false;
    const auto bytes = lseek(fd, 0, SEEK_END);
    if (!_bytes.empty() || bytes < 12 || bytes > 128 * 1024 * 1024) {
        close(fd);
        return false;
    }
    // Short interleaved movies. Read sequentially once to avoid per-packet
    // seeks over network filesystems, then index compressed frames in place.
    std::vector<uint8_t> data(static_cast<size_t>(bytes));
    size_t done = 0;
    while (done < data.size()) {
        const auto n = pread(fd, data.data() + done, data.size() - done, static_cast<off_t>(done));
        if (n <= 0) break;
        done += static_cast<size_t>(n);
    }
    close(fd);
    return done == data.size() && open(std::move(data));
}

bool Avi::open(std::vector<uint8_t>&& bytes) {
    const size_t done = bytes.size();
    if (!_bytes.empty() || done < 12 || done > 128 * 1024 * 1024) return false;
    _bytes = std::move(bytes);
    const auto* p = _bytes.data();
    if (!tag(p, "RIFF") || !tag(p + 8, "AVI ")) { clear(); return false; }
    const uint32_t length = dword(p + 4);
    if (length < 4 || length > done - 8 || !scan(12, 8 + length, 0, 0) || !_width || _frames.empty()) {
        clear();
        return false;
    }
    if (uint64_t{frames()} * _scale * 1000 / _fps > UINT32_MAX) {
        clear();
        return false;
    }
    _pixels.resize(static_cast<size_t>(_width) * _height, 0xff000000u);
    return true;
}

bool Avi::scan(uint32_t begin, uint32_t end, unsigned depth, uint32_t list) {
    if (depth > 8) return false;
    uint32_t type = 0, scale = 0, fps = 0;
    for (uint32_t pos = begin; pos + 8 <= end;) {
        const uint8_t* id = _bytes.data() + pos;
        const uint32_t size = dword(id + 4), start = pos + 8;
        if (size > end - start) return false;
        const auto* p = id + 8;
        if (tag(id, "LIST")) {
            if (size < 4) return false;
            if (tag(p, "hdrl") || tag(p, "strl") || tag(p, "movi") || tag(p, "rec ")) {
                if (!scan(start + 4, start + size, depth + 1, dword(p))) return false;
                if (tag(p, "strl")) ++_stream;
            }
        } else if (list == 0x6c727473u) { // strl
            if (tag(id, "strh") && size >= 28) {
                type = dword(p);
                scale = dword(p + 20);
                fps = dword(p + 24);
            } else if (tag(id, "strf") && type == 0x73646976u && _video == ~0u) { // vids
                if (size < 40 || !tag(p + 16, "IV41") || !scale || !fps || scale > 1000000) return false;
                _width = dword(p + 4);
                _height = dword(p + 8);
                if (!_width || !_height || _width > 2048 || _height > 2048) return false;
                _video = _stream;
                _scale = scale;
                _fps = fps;
            } else if (tag(id, "strf") && type == 0x73647561u && _audio == ~0u) { // auds
                if (size >= 16 && word(p) == 1 && word(p + 14) == 8 &&
                    word(p + 2) >= 1 && word(p + 2) <= 2 && dword(p + 4) && dword(p + 4) <= 192000) {
                    _channels = word(p + 2);
                    _rate = dword(p + 4);
                    _audio = _stream;
                }
            }
        } else if (list == 0x69766f6du || list == 0x20636572u) { // movi or rec
            if (id[0] >= '0' && id[0] <= '9' && id[1] >= '0' && id[1] <= '9') {
                const uint32_t stream = static_cast<uint32_t>((id[0] - '0') * 10 + id[1] - '0');
                if (stream == _video && ((id[2] == 'd' && (id[3] == 'c' || id[3] == 'b')) || (id[2] == '4' && id[3] == '1'))) {
                    if (_frames.size() >= 100000 || size > 16 * 1024 * 1024) return false;
                    _frames.push_back({start, size});
                } else if (stream == _audio && id[2] == 'w' && id[3] == 'b') {
                    _pcm.insert(_pcm.end(), p, p + size);
                }
            }
        }
        pos = start + size + (size & 1);
    }
    return true;
}

uint32_t Avi::frame_at(uint32_t ms) const {
    if (!_scale || !frames()) return 0;
    const uint64_t n = ((uint64_t{ms} + 1) * _fps - 1) / (uint64_t{_scale} * 1000);
    return n < frames() ? static_cast<uint32_t>(n) : frames() - 1;
}

bool Avi::keyframe(uint32_t frame) const {
    const auto& pkt = _frames[frame];
    // IV41 has an 18-bit sync word followed by a three-bit frame type.
    return pkt.size >= 3 && ((_bytes[pkt.offset + 2] >> 2) & 7) == 0;
}

bool Avi::decode(uint32_t frame) {
    if (frame >= frames()) return false;
    if (frame < _next) {
        uint32_t key = frame;
        while (key && !keyframe(key)) --key;
        delete _decoder;
        _decoder = nullptr;
        _next = key;
    }
    while (_next <= frame) {
        const auto& pkt = _frames[_next];
        if (!_decoder && keyframe(_next)) _decoder = new Indeo4(_width, _height);
        if (_decoder && pkt.size && !_decoder->decode(_bytes.data() + pkt.offset, pkt.size, _pixels.data())) {
            delete _decoder;
            _decoder = nullptr;
            if (!_next) return false;
        }
        ++_next;
    }
    return true;
}

} // namespace vrtl
