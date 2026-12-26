// A synthesizer whose input has times: what the mixer asks for at once is made with each change at its place
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "common/vec.h"
#include "common/pcm_convert.h"
#include "snd-srv/opl3.h"
#include "snd-srv/source.h"

namespace snd {

// Item has the member at_us, a time from any start: the distances count. Synth has
//   void take(const Item&);
//   void make(int16_t* out, size_t frames); // stereo at Opl3Synth::kRate
//   bool silent() const;
template <class Item, class Synth> class TimedSynth : public Source {
public:
    bool add(const Item* items, size_t n) {
        if (!n) return true;
        if (_next == _items.size()) _items.clear(), _next = 0;
        // The first one, one that comes too late, and one from a clock that runs ahead set the time.
        const int32_t ahead = static_cast<int32_t>(items[0].at_us - _now_us);
        if (!playing || ahead < 0 || ahead > static_cast<int32_t>(4 * kDelayUs)) _now_us = items[0].at_us - kDelayUs;
        return _items.append(items, n);
    }

    bool begin(uint32_t rate, uint32_t channels) override {
        _channels = channels, _at = kBlock;
        return playing = _reader.set({Opl3Synth::kRate, 2, 16}, rate, channels);
    }

    bool mix(int32_t* sum, size_t frames, uint32_t gain) override {
        while (frames) {
            if (_at == kBlock) render(), _at = 0;
            size_t used = 0;
            const size_t n = _reader.add(reinterpret_cast<const uint8_t*>(_block + _at * 2u), (kBlock - _at) * 4u, gain, sum, frames, used);
            _at += used / 4u, sum += n * _channels, frames -= n;
        }
        return playing = _next < _items.size() || !synth().silent();
    }

protected:
    ~TimedSynth() = default;
    void drop() { _items.clear(), _next = 0; }

private:
    Synth& synth() { return *static_cast<Synth*>(this); }

    static constexpr uint32_t kDelayUs = 25'000; // of an item, as the mixer asks for several ms at once
    static constexpr size_t kBlock = 256;        // frames (~5.1 ms)

    void render() {
        constexpr uint64_t kFramesPerUsQ32 = (uint64_t{Opl3Synth::kRate} << 32) / 1'000'000u;
        constexpr uint64_t kUsPerFrameQ32 = (uint64_t{1'000'000u} << 32) / Opl3Synth::kRate;
        int16_t* out = _block;
        for (size_t frames = kBlock; frames;) {
            size_t n = frames;
            for (; _next < _items.size(); ++_next) {
                const int32_t left = static_cast<int32_t>(_items[_next].at_us - _now_us);
                if (left > 0) {
                    const uint64_t until = ((uint64_t{static_cast<uint32_t>(left)} * kFramesPerUsQ32) >> 32) + 1u;
                    if (until < n) n = static_cast<size_t>(until);
                    break;
                }
                synth().take(_items[_next]);
            }
            synth().make(out, n);
            out += n * 2u, frames -= n;
            const uint64_t delta_q32 = uint64_t{n} * kUsPerFrameQ32 + _part;
            _now_us += static_cast<uint32_t>(delta_q32 >> 32), _part = static_cast<uint32_t>(delta_q32);
        }
    }

    PcmReader _reader{};
    uint32_t _channels = 2;
    usr::Vec<Item> _items{};
    size_t _next = 0;                // of them
    uint32_t _now_us = 0, _part = 0; // time of the next frame, and its fraction in 1 / kRate us
    int16_t _block[kBlock * 2] = {};
    size_t _at = kBlock; // in it
};

} // namespace snd
