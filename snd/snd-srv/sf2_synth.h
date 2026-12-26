// Shared SoundFont 2 (.sf2) bank loader and 32-voice General MIDI wavetable synthesizer
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "common/vec.h"
#include "snd-srv/opl3.h"

namespace snd {

class Sf2Bank {
public:
    struct Preset {
        uint16_t program, bank;
        uint16_t bag_start, bag_end;
    };
    struct Bag {
        uint16_t gen_start, gen_end;
    };
    struct Gen {
        uint16_t oper;
        int16_t amount;
    };
    struct Inst {
        uint16_t bag_start, bag_end;
    };
    struct Sample {
        uint32_t start, end, loop_start, loop_end, rate;
        uint8_t root_key;
        int8_t pitch_corr;
        uint16_t type;
    };

    Sf2Bank() = default;
    Sf2Bank(const Sf2Bank&) = delete;
    Sf2Bank& operator=(const Sf2Bank&) = delete;

    bool load_memory(const uint8_t* data, size_t size);
    bool load(const char* path);
    bool load_default();
#if !__STDC_HOSTED__
    bool load(abi::IoRing& ring, const char* path);
    bool load_default(abi::IoRing& ring);
    static bool probe_shared(abi::IoRing& ring);
#endif
    void clear();

    bool loaded() const { return !_samples.empty() && !_presets.empty(); }
    const Preset* find_preset(uint16_t bank, uint16_t program, bool drums) const;

    const int16_t* samples() const { return _samples.data(); }
    size_t sample_count() const { return _samples.size(); }
    const usr::Vec<Preset>& presets() const { return _presets; }
    const usr::Vec<Bag>& pbags() const { return _pbags; }
    const usr::Vec<Gen>& pgens() const { return _pgens; }
    const usr::Vec<Inst>& insts() const { return _insts; }
    const usr::Vec<Bag>& ibags() const { return _ibags; }
    const usr::Vec<Gen>& igens() const { return _igens; }
    const usr::Vec<Sample>& shdrs() const { return _shdrs; }

    static const Sf2Bank* shared() { return _shared; }
    static void set_shared(const Sf2Bank* bank) { _shared = bank; }

private:
    static const Sf2Bank* _shared;

    usr::Vec<int16_t> _samples{};
    usr::Vec<Preset> _presets{};
    usr::Vec<Bag> _pbags{};
    usr::Vec<Gen> _pgens{};
    usr::Vec<Inst> _insts{};
    usr::Vec<Bag> _ibags{};
    usr::Vec<Gen> _igens{};
    usr::Vec<Sample> _shdrs{};
};

class Sf2Synth {
public:
    static constexpr uint32_t kRate = Opl3Synth::kRate;
    static constexpr uint32_t kVoices = 32;

    explicit Sf2Synth(const Sf2Bank* bank = nullptr) { set_bank(bank); }

    void set_bank(const Sf2Bank* bank);
    bool loaded() const { return _bank && _bank->loaded(); }
    void reset();
    void write(uint8_t byte);
    void render(int16_t* out, size_t frames);
    bool silent() const { return _active == 0; }

private:
    static constexpr uint32_t kChannels = 16, kDrums = 9;
    enum Stage : uint8_t { kDelay, kAttack, kHold, kDecay, kSustain, kRelease };

    struct Channel {
        uint8_t bank_msb = 0, bank_lsb = 0, program = 0;
        uint8_t volume = 100, expression = 127, pan = 64, modulation = 0;
        uint8_t rpn_msb = 127, rpn_lsb = 127, bend_semi = 2, bend_cents = 0;
        int16_t bend = 0; // -8192..8191
        bool sustain = false;
    };
    struct Voice {
        uint64_t pos = 0; // 48.16 fixed-point sample index
        uint32_t start = 0, end = 0, loop_start = 0, loop_end = 0, rate = 44100;
        uint32_t delay_rem = 0, hold_rem = 0, age = 0, note_id = 0;
        uint32_t env_amp = 0, att_step = 0;          // Q24 attack amplitude
        uint32_t env_cb = 0, dec_step = 0, rel_step = 0; // Q16 centibels
        uint32_t lfo_phase = 0, lfo_step = 0;
        int32_t base_cents = 0, cur_l = 0, cur_r = 0;
        int16_t pan = 0, vib_depth = 0;
        uint16_t init_atten = 0, sustain_cb = 0;
        uint8_t channel = 0, note = 0, velocity = 0, loop_mode = 0, excl_class = 0;
        Stage stage = kRelease;
        bool active = false, sustained = false;
    };

    void message();
    void note_on(uint32_t channel, uint8_t note, uint8_t velocity);
    void note_off(uint32_t channel, uint8_t note);
    void control(uint32_t channel, uint8_t number, uint8_t value);
    void release_voice(Voice& v);
    void deactivate(Voice& v);
    Voice& alloc_voice();
    void target_gains(const Voice& v, int32_t& gl, int32_t& gr) const;
    void advance_env(Voice& v, uint32_t frames);
    uint32_t voice_step(Voice& v, uint32_t frames);

    const Sf2Bank* _bank = nullptr;
    Channel _channels[kChannels]{};
    Voice _voices[kVoices]{};
    uint32_t _active = 0, _seq = 0, _note_seq = 0;
    uint8_t _status = 0, _data[2] = {};
    uint32_t _have = 0;
};

} // namespace snd
