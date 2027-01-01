// Emulated Yamaha YMF262 (OPL3), which is also a YM3812 (OPL2) until software sets its NEW bit
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stddef.h>
#include <stdint.h>

namespace snd {

// By the YMF262 and YM3812 application manuals, and the ROM contents and rhythm phases that Matthew Gambrell and Olli
// Niemitalo have read from the chip ("OPLx decapsulated")
class Opl3Synth {
public:
    static constexpr uint32_t kRate = 49716; // 14.31818 MHz / 288

    void write(uint32_t bank, uint8_t reg, uint8_t v);
    void render(int16_t* out, size_t frames); // stereo
    bool silent() const;                      // nothing sounds until the next write

private:
    static constexpr uint32_t kBanks = 2, kBankChannels = 9, kChannels = kBanks * kBankChannels, kOperators = 2 * kChannels;
    static constexpr uint32_t kOff = 0x1FF; // of the envelope, in steps of 0.1875 dB
    enum Phase : uint8_t { kAttack, kDecay, kSustain, kRelease };

    struct Operator {
        uint32_t phase = 0, step = 0;
        uint16_t envelope = kOff, level = 0, env_total = kOff; // env_total = envelope + level
        uint16_t wait_mask = 0;                                // (_count & wait_mask) == 0 -> envelope may step
        int16_t out = 0, before = 0;
        Phase state = kRelease;
        uint8_t keys = 0; // by the channel and by the rhythm register
        uint8_t mult = 0, wave = 0, ksl = 0, total = 0, sustain = 0, rates[4] = {}; // rates: by Phase
        uint8_t effective[4] = {};                                                 // with key scaling
        bool tremolo = false, vibrato = false, held = false, ksr = false;
    };
    struct Channel {
        uint16_t fnum = 0;
        uint8_t block = 0, feedback = 0, pan = 0x30;
        bool additive = false;
    };

    static constexpr uint32_t modulator(uint32_t channel) { return channel * 2u; }
    Operator* by_offset(uint32_t bank, uint32_t offset, uint32_t& channel);
    void update_channel(uint32_t channel);
    void update_operator(uint32_t index, const Channel& c);
    void refresh_env(uint32_t index);
    void key(uint32_t op, bool on, uint8_t source);
    void rhythm(uint8_t v);
    void run_envelope(uint32_t index);
    uint32_t next_phase(Operator& op, const Channel& c);
    int32_t play(const Operator& op, uint32_t phase, int32_t modulation) const;
    int32_t play_feedback(uint32_t op, const Channel& c);
    int32_t play_channel(uint32_t channel, bool is_four);
    int32_t play_rhythm();
    bool four(uint32_t channel) const { return channel % kBankChannels < 3u && (_four >> (channel / kBankChannels * 3u + channel % kBankChannels) & 1u); }

    Operator _ops[kOperators]{}; // modulator and carrier of each channel
    Channel _channels[kChannels]{};
    uint32_t _active_lo = 0, _active_hi = 0; // operators with keys != 0 or envelope < kOff (bits 0..31, 32..35)
    uint32_t _env_lo = 0, _env_hi = 0;       // subset of active operators whose envelope can still change
    uint32_t _count = 0, _noise = 1;
    uint32_t _tremolo = 0, _trem_idx = 0, _vibrato = 0; // where these oscillators are
    uint8_t _four = 0, _rhythm = 0, _wave_mask = 0;
    bool _new = false, _wse = false, _split = false, _deep_tremolo = false, _deep_vibrato = false;
};

} // namespace snd
