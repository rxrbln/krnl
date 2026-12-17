// PCM conversion between the format of a program and that of the hardware
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stddef.h>
#include <stdint.h>

#include "common/vec.h"

namespace snd {

struct PcmFormat {
    uint32_t rate = 48000;
    uint32_t channels = 2;
    uint32_t bits = 16; // 8 unsigned, 16, 24 in 3 bytes or 32 signed, little-endian
    uint32_t frame() const { return channels * (bits / 8u); }
    bool operator==(const PcmFormat& o) const { return rate == o.rate && channels == o.channels && bits == o.bits; }
};

// Works on a stream: what a write leaves of a frame and the position between two frames stay for the next.
class PcmConvert {
public:
    void set(const PcmFormat& in, const PcmFormat& out) {
        if (in == in_ && out == out_) return;
        in_ = in, out_ = out;
        part_.clear(), last_.clear(), at_ = 0;
    }
    bool same() const { return in_ == out_ && part_.empty(); }

    // Appends p[0, n) in the format of the hardware, with a gain in percent
    bool run(const uint8_t* p, size_t n, uint32_t gain, usr::Vec<uint8_t>& out) {
        const size_t size = in_.frame();
        if (!part_.append(p, n)) return false;
        size_t at = 0;
        usr::Vec<int32_t> cur;
        if (!cur.resize(out_.channels)) return false;
        for (; at + size <= part_.size(); at += size) {
            for (uint32_t c = 0; c < out_.channels; ++c) cur[c] = sample(part_.data() + at, c);
            if (in_.rate == out_.rate) {
                for (uint32_t c = 0; c < out_.channels; ++c) put(cur[c], gain, out);
                continue;
            }
            // Linear between the last frame and this one; at_ counts from the last in 1 / out_.rate
            for (; last_.size() && at_ < out_.rate; at_ += in_.rate)
                for (uint32_t c = 0; c < out_.channels; ++c)
                    put(static_cast<int32_t>(last_[c] + (int64_t{cur[c]} - last_[c]) * static_cast<int64_t>(at_) / out_.rate), gain, out);
            if (last_.size()) at_ -= out_.rate;
            if (!last_.copy_from(cur)) return false;
        }
        const size_t rest = part_.size() - at;
        for (size_t i = 0; i < rest; ++i) part_[i] = part_[at + i];
        return part_.resize(rest) && !out.failed();
    }

private:
    int32_t decode(const uint8_t* s) const {
        uint32_t v = 0;
        for (uint32_t i = 0; i < in_.bits / 8u; ++i) v |= static_cast<uint32_t>(s[i]) << (32u - in_.bits + 8u * i);
        return static_cast<int32_t>(in_.bits == 8u ? v ^ 0x80000000u : v);
    }
    // One channel goes to all, two are mixed for one, others without a counterpart are silent
    int32_t sample(const uint8_t* frame, uint32_t c) const {
        const uint32_t size = in_.bits / 8u;
        if (in_.channels == 1) return decode(frame);
        if (out_.channels == 1) return decode(frame) / 2 + decode(frame + size) / 2;
        return c < in_.channels ? decode(frame + c * size) : 0;
    }
    void put(int32_t s, uint32_t gain, usr::Vec<uint8_t>& out) const {
        uint32_t v = static_cast<uint32_t>(gain == 100u ? s : static_cast<int32_t>(int64_t{s} * gain / 100));
        if (out_.bits == 8u) v ^= 0x80000000u;
        for (uint32_t i = 0; i < out_.bits / 8u; ++i) (void)out.push(static_cast<uint8_t>(v >> (32u - out_.bits + 8u * i)));
    }

    PcmFormat in_{}, out_{};
    usr::Vec<uint8_t> part_{};
    usr::Vec<int32_t> last_{};
    uint64_t at_ = 0;
};

} // namespace snd
