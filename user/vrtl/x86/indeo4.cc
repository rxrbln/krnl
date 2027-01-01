// vrtl: IV41 packet decoder wired to shared lib/media Indeo 4 decoder
// Copyright (C) 2026-2027 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "indeo4.h"
#include "media/video_indeo4.h"

namespace vrtl {

struct Indeo4::State {
    media::Indeo4VideoDecoder dec;
    bool ready = false;

    State(uint32_t w, uint32_t h) {
        if (w > 0 && h > 0 && w <= media::Indeo4VideoDecoder::kMaxDim &&
            h <= media::Indeo4VideoDecoder::kMaxDim) {
            ready = dec.open(w, h);
        }
    }
};

Indeo4::Indeo4(uint32_t width, uint32_t height) : _state(new State(width, height)) {}
Indeo4::~Indeo4() { delete _state; }

bool Indeo4::decode(const uint8_t* packet, uint32_t size, uint32_t* pixels) {
    if (!_state || !_state->ready || !packet || !pixels) return false;
    if (!_state->dec.decode_argb(packet, size, pixels)) {
        _state->ready = false;
        return false;
    }
    return true;
}

} // namespace vrtl
