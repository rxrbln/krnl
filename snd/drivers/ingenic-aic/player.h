// CI20 sound card: samples from memory to the headphone jack or over HDMI, and from the microphone
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "drivers/ingenic-aic/codec.h"

namespace snd::ingenic {

enum class Output : uint8_t { kAuto, kJack, kHdmi }; // kAuto: the jack with a plug in it, else HDMI

// What the board and other services do
struct Board {
    virtual uint64_t now_us() = 0;
    virtual void sleep_ms(uint32_t ms) = 0;
    virtual bool clock(uint32_t hz) = 0; // SYS_CLK, 0: off
    virtual void mute(bool on) = 0;      // of the headphone jack
    virtual bool jack() = 0;             // a plug is in it
    virtual uint32_t hdmi_rates() = 0;   // of a monitor that takes stereo sound: bits as in hdmi_rate_bit(), 0 without one
    virtual bool hdmi_stream(uint32_t rate) = 0; // 0: off
};

uint32_t hdmi_rate_bit(uint32_t hz); // as in the CEA-861 audio descriptor, 0 for a rate it does not have

struct Memory {
    uint8_t* play = nullptr; // for the CPU to write
    uint32_t play_pa = 0, play_bytes = 0;
    volatile uint32_t* desc = nullptr; // 2 * usr::pdma::Ring::kDescBytes
    uint32_t desc_pa = 0;
    const volatile uint32_t* record = nullptr; // uncached
    uint32_t record_pa = 0, record_bytes = 0;
};

class Player {
public:
    void init(const Io& io, uintptr_t aic, uintptr_t pdma, uint32_t aic_pa, Board& board, const Memory& mem);

    // Playback of 16-bit stereo from a ring, whose samples are copied to memory that the DMA sees
    bool open(uint32_t rate, const uint8_t* ring, uint32_t bytes, uint32_t& from);
    void run(bool on);
    uint32_t position(uint32_t ready);

    int32_t record(uint8_t* out, uint32_t bytes); // 48 kHz stereo; starts it
    void record_stop();
    void set_boost(uint32_t db) { _codec.set_boost(db); }

    uint32_t step(); // to be called again after so many ms, 0: with the next request

    void prefer(Output o) { _prefer = o; }
    Output preferred() const { return _prefer; }
    const char* link_name() const { return _link == Link::kCodec ? "jack" : _link == Link::kHdmi ? "hdmi" : "off"; }
    bool plugged() const { return _plugged; }
    uint32_t hdmi_rates() const { return _board->hdmi_rates(); }
    uint32_t underruns() const { return _underruns; }
    uint32_t codec_timeouts() const { return _codec.timeouts(); }

private:
    enum class Link : uint8_t { kNone, kCodec, kHdmi };
    enum class Dma : uint8_t { kStopped, kRunning, kFading };

    uint32_t bytes_of_ms(uint32_t ms) const { return _rate * ms / 1000u * 4u; }
    bool active(uint64_t now) const { return _want || _dma != Dma::kStopped || _recording || now < _hold_until; }
    Link route() const;  // for any rate
    Link target() const; // for the one that plays
    void look_at_jack(uint64_t now);
    void follow_link(uint64_t now);
    void link_down();
    void link_up(Link to, uint64_t now);
    bool link_ready() const { return _link == Link::kHdmi || (_link == Link::kCodec && _codec.playing()); }
    void refill(uint32_t ready);
    void consume();
    void start_dma(uint64_t now);
    void fade_out(uint64_t now);
    void halt_dma();

    Board* _board = nullptr;
    Memory _mem{};
    Aic _aic{};
    Codec _codec{};
    usr::pdma::Ring _tx{}, _rx{};

    Output _prefer = Output::kAuto;
    Link _link = Link::kNone;
    Dma _dma = Dma::kStopped;
    bool _want = false, _primed = false, _plugged = false, _unplug_seen = false;
    const uint8_t* _ring = nullptr;
    uint32_t _bytes = 0, _at = 0, _rate = 48000, _link_rate = 0;
    uint32_t _heard = 0;  // bytes since the start of the DMA, while it fades in
    uint32_t _underruns = 0;
    uint64_t _hold_until = 0, _fade_end = 0, _jack_due = 0, _primed_us = 0, _retry = 0;

    bool _recording = false, _record_dma = false;
    uint32_t _record_at = 0;
    uint64_t _record_us = 0;
};

} // namespace snd::ingenic
