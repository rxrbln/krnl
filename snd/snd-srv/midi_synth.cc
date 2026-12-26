// A General MIDI synthesizer of 18 voices on an emulated OPL3
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "snd-srv/midi_synth.h"

namespace snd {

namespace {

constexpr double kLn2 = 0.693147180559945309;

consteval double exp_of(double x) {
    double sum = 1, term = 1;
    for (int i = 1; i < 30; ++i) term *= x / i, sum += term;
    return sum;
}

consteval double ln_of(double x) {
    double v = 0;
    while (x > 1.5) x /= 2, v += kLn2;
    while (x < 0.75) x *= 2, v -= kLn2;
    const double y = (x - 1) / (x + 1);
    double term = y, sum = 0;
    for (int i = 1; i < 60; i += 2) sum += term / i, term *= y * y;
    return v + 2 * sum;
}

// Attenuation of a velocity, volume or expression in steps of 0.75 dB: the amplitude goes with its square.
struct Attenuation {
    uint8_t steps[128];
    consteval Attenuation() : steps{} {
        steps[0] = 63;
        for (int i = 1; i < 128; ++i) steps[i] = static_cast<uint8_t>(40 / 2.302585092994046 * ln_of(127.0 / i) / 0.75 + 0.5);
    }
};
constexpr Attenuation kAttenuation{};

// F-numbers of the lowest octave in block 0, in 1/64, by 1/64 semitones
constexpr int32_t kOctave = 12 * 64;
struct Frequencies {
    uint16_t f[kOctave];
    consteval Frequencies() : f{} {
        const double lowest = 440 * exp_of(-kLn2 * 69 / 12); // note 0
        for (int i = 0; i < kOctave; ++i) f[i] = static_cast<uint16_t>(lowest * exp_of(kLn2 * i / kOctave) * (1 << 20) / Opl3Synth::kRate * 64 + 0.5);
    }
};
constexpr Frequencies kFrequencies{};

} // namespace

MidiSynth::MidiSynth(const Sf2Bank* bank) : _sf2(bank) {
    if (!_sf2.loaded()) reset();
}

void MidiSynth::reset() {
    _chip = Opl3Synth{};
    _chip.write(1, 0x05, 1); // the 18 channels and the sides of an OPL3
    for (Channel& c : _channels) c = {};
    for (Voice& v : _voices) v = {};
}

// --- Messages ---

void MidiSynth::write(uint8_t b) {
    if (_sf2.loaded()) {
        _sf2.write(b);
        return;
    }
    if (b >= 0xF8) { // may come within other messages
        if (b == 0xFF) reset();
        return;
    }
    if (b & 0x80u) {
        _status = b, _have = 0;
        return;
    }
    if (_status < 0x80 || _status >= 0xF0) return; // of a system message
    _data[_have++] = b;
    const uint32_t kind = _status >> 4;
    if (_have < (kind == 0xC || kind == 0xD ? 1u : 2u)) return;
    _have = 0; // the status goes on for the next one
    message();
}

void MidiSynth::message() {
    const uint32_t channel = _status & 15u;
    Channel& c = _channels[channel];
    switch (_status >> 4) {
    case 0x8: return note_off(channel, _data[0]);
    case 0x9: return _data[1] ? note_on(channel, _data[0], _data[1]) : note_off(channel, _data[0]);
    case 0xB: return control(channel, _data[0], _data[1]);
    case 0xC: c.program = _data[0]; return;
    case 0xE:
        c.bend = static_cast<int16_t>((_data[0] | _data[1] << 7) - 8192);
        return each_voice(channel, [this](uint32_t v) { set_pitch(v, true); });
    default: return; // pressure
    }
}

void MidiSynth::control(uint32_t channel, uint8_t number, uint8_t value) {
    enum { kModulation = 1, kDataEntry = 6, kVolume = 7, kPan = 10, kExpression = 11, kSustain = 64, kParameterLow = 100, kParameterHigh = 101, kSoundOff = 120, kResetControls = 121, kNotesOff = 123 };
    Channel& c = _channels[channel];
    switch (number) {
    case kModulation:
        c.modulation = value;
        return each_voice(channel, [this](uint32_t v) { put_operator(v, true, 0x20, _voices[v].patch->car[0] | (_channels[_voices[v].channel].modulation >= 32u ? 0x40u : 0u)); });
    case kDataEntry:
        if (!c.parameter[0] && !c.parameter[1]) c.bend_range = value < 24u ? value : 24u;
        return;
    case kVolume:
    case kExpression:
        (number == kVolume ? c.volume : c.expression) = value;
        return each_voice(channel, [this](uint32_t v) { set_level(v); });
    case kPan: c.pan = value; return; // for the next notes
    case kSustain:
        c.sustain = value >= 64u;
        if (!c.sustain)
            each_voice(channel, [this](uint32_t v) {
                if (_voices[v].held) release(v);
            });
        return;
    case kParameterLow: c.parameter[1] = value; return;
    case kParameterHigh: c.parameter[0] = value; return;
    case kSoundOff:
        return each_voice(channel, [this](uint32_t v) {
            put_operator(v, false, 0x80, 0x0F), put_operator(v, true, 0x80, 0x0F);
            release(v);
        });
    case kResetControls:
        c.modulation = 0, c.expression = 127, c.bend = 0, c.parameter[0] = c.parameter[1] = 127;
        control(channel, kSustain, 0);
        return each_voice(channel, [this](uint32_t v) { set_level(v), set_pitch(v, true); });
    default:
        if (number >= kNotesOff) each_voice(channel, [this](uint32_t v) { release(v); });
    }
}

// --- Voices ---

void MidiSynth::note_on(uint32_t channel, uint8_t note, uint8_t velocity) {
    const GmPatch* patch = &kGmPatches[_channels[channel].program];
    int32_t pitch = note;
    if (channel == kDrums) {
        const uint32_t drum = note - uint32_t{kGmFirstDrum};
        if (drum >= sizeof(kGmDrumMap) / sizeof(kGmDrumMap[0])) return;
        patch = &kGmDrums[kGmDrumMap[drum].patch], pitch = kGmDrumMap[drum].note;
    }
    pitch += patch->transpose;
    note_off(channel, note);
    // A free voice, the one that is free for the longest, else the oldest
    uint32_t best = 0;
    for (uint32_t i = 1; i < kVoices; ++i) {
        const Voice &a = _voices[i], &b = _voices[best];
        if (a.on != b.on ? !a.on : a.since < b.since) best = i;
    }
    if (_voices[best].on) release(best);
    const Channel& c = _channels[channel];
    _voices[best] = {patch, static_cast<uint8_t>(channel), note, velocity, static_cast<int16_t>(pitch), true, false, ++_count};
    constexpr uint8_t kRegs[] = {0x20, 0x40, 0x60, 0x80, 0xE0};
    for (uint32_t i = 0; i < sizeof(kRegs); ++i) {
        put_operator(best, false, kRegs[i], patch->mod[i]);
        put_operator(best, true, kRegs[i], patch->car[i] | (i == 0 && c.modulation >= 32u ? 0x40u : 0u));
    }
    put(best, 0xC0, patch->feedback | (c.pan < 43u ? 0x10u : c.pan > 85u ? 0x20u : 0x30u));
    set_level(best);
    set_pitch(best, true);
}

void MidiSynth::note_off(uint32_t channel, uint8_t note) {
    each_voice(channel, [this, note](uint32_t i) {
        Voice& v = _voices[i];
        if (v.note != note || v.held) return;
        if (_channels[v.channel].sustain) v.held = true;
        else release(i);
    });
}

void MidiSynth::release(uint32_t i) {
    set_pitch(i, false);
    _voices[i].on = _voices[i].held = false, _voices[i].since = ++_count;
}

void MidiSynth::set_level(uint32_t i) {
    const Voice& v = _voices[i];
    const Channel& c = _channels[v.channel];
    const uint32_t less = kAttenuation.steps[v.velocity] + kAttenuation.steps[c.volume] + kAttenuation.steps[c.expression];
    const auto set = [&](bool carrier, uint8_t reg) {
        const uint32_t level = (reg & 63u) + less;
        put_operator(i, carrier, 0x40, (reg & 0xC0u) | (level < 63u ? level : 63u));
    };
    set(true, v.patch->car[1]);
    if (v.patch->feedback & 1u) set(false, v.patch->mod[1]); // both are heard
}

void MidiSynth::set_pitch(uint32_t i, bool on) {
    const Voice& v = _voices[i];
    const Channel& c = _channels[v.channel];
    int32_t at = v.pitch * kNote + (v.channel == kDrums ? 0 : c.bend * c.bend_range * kNote / 8192);
    constexpr int32_t kHighest = 127 * kNote;
    at = at < 0 ? 0 : at > kHighest ? kHighest : at;
    uint32_t f = uint32_t{kFrequencies.f[at % kOctave]} << (at / kOctave), block = 0;
    for (; f >= 1024u * 64u; f >>= 1) ++block;
    if (block > 7u) block = 7, f = 1023u * 64u;
    f = (f + 32u) / 64u;
    if (f > 1023u) f = 1023u;
    put(i, 0xA0, f & 0xFFu);
    put(i, 0xB0, (on ? 0x20u : 0u) | block << 2 | f >> 8);
}

} // namespace snd
