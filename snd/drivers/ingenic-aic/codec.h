// On-chip codec of the Ingenic JZ4780: headphone output and microphone input, switched without audible pops
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "drivers/ingenic-aic/aic.h"

namespace snd::ingenic {

inline constexpr uint32_t kCodecHz = 12'000'000; // SYS_CLK

// Waking up and the ramps of the outputs take up to hundreds of milliseconds, so advance() does what is due and never waits.
class Codec {
public:
    void init(Aic& aic, void (*mute)(void* ctx, bool on), void* ctx) { _aic = &aic, _mute = mute, _ctx = ctx; }

    static int32_t rate_code(uint32_t hz); // -1 for a rate it does not have

    void wake(bool on) { _want_awake = on; } // on: SYS_CLK runs. It may stop when asleep() after wake(false).
    void play(bool on) { _want_play = on; }
    void record(bool on) { _want_record = on; }
    void set_rate(uint32_t hz); // of the playback; the DMA stands still
    void set_boost(uint32_t db);

    void advance(uint64_t now);
    uint32_t wait_ms(uint64_t now) const; // until something is due, 0 when nothing is
    bool asleep() const { return _state == State::kDown || _state == State::kSleep; }
    bool playing() const { return _state == State::kUnmuting || _state == State::kPlaying; } // it takes samples
    bool recording() const { return _record == Record::kOn; }
    uint32_t timeouts() const { return _timeouts; }

private:
    enum class State : uint8_t { kDown, kReference, kSleep, kWaking, kIdle, kDacOn, kGainMax, kRampUp, kUnmuting, kPlaying, kMuting, kRampDown, kDacOff };
    enum class Record : uint8_t { kOff, kSettling, kUnmuting, kOn, kMuting };

    void w(uint8_t reg, uint8_t v) { _aic->codec_write(reg, v); }
    void go(State s, uint64_t now, uint32_t us) { _state = s, _due = now + us; }
    bool settled(uint64_t now, bool done); // else looks again later, and goes on without it after a while
    void expect(State s, uint64_t now, uint8_t event);
    void configure();
    void headphone_gain(uint8_t code);
    void capture_gain();
    bool advance_play(uint64_t now);
    bool advance_record(uint64_t now);

    Aic* _aic = nullptr;
    void (*_mute)(void* ctx, bool on) = nullptr;
    void* _ctx = nullptr;
    State _state = State::kDown;
    Record _record = Record::kOff;
    bool _want_awake = false, _want_play = false, _want_record = false;
    uint8_t _rate = 8, _boost_db = 20;
    uint64_t _due = 0, _record_due = 0, _give_up = 0;
    uint32_t _timeouts = 0;
};

} // namespace snd::ingenic
