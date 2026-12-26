// Emulated Yamaha YMF262 (OPL3): registers, envelopes and operators
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "snd-srv/opl3.h"

namespace snd {
namespace {

// The ROMs hold -log2(sin(x)) of a quarter of a wave and 2^x - 1. The series only run in the compiler.
constexpr double kPi = 3.14159265358979323846, kLn2 = 0.69314718055994530942;

constexpr double sine(double x) {
    double term = x, sum = x;
    for (int i = 1; i < 14; ++i) term *= -x * x / ((2 * i) * (2 * i + 1)), sum += term;
    return sum;
}
constexpr double log2_of(double x) { // 0 < x <= 1
    double whole = 0;
    while (x < 0.75) x *= 2, whole -= 1;
    const double y = (x - 1) / (x + 1);
    double power = y, sum = 0;
    for (int i = 1; i < 30; i += 2) sum += power / i, power *= y * y;
    return whole + 2 * sum / kLn2;
}
constexpr double exp2_of(double x) {
    double term = 1, sum = 1;
    for (int i = 1; i < 20; ++i) term *= x * kLn2 / i, sum += term;
    return sum;
}

constexpr uint32_t kQuarter = 256;
struct Roms {
    uint16_t log_sine[kQuarter], power[kQuarter];
};
constexpr Roms make_roms() {
    Roms r{};
    for (uint32_t i = 0; i < kQuarter; ++i) {
        r.log_sine[i] = static_cast<uint16_t>(-log2_of(sine((i + 0.5) * kPi / (2 * kQuarter))) * 256 + 0.5);
        r.power[i] = static_cast<uint16_t>((exp2_of(i / 256.0) - 1) * 1024 + 0.5);
    }
    return r;
}
constexpr Roms kRoms = make_roms();
static_assert(kRoms.log_sine[0] == 2137 && kRoms.log_sine[kQuarter - 1] == 0 && kRoms.power[kQuarter - 1] == 1018);

constexpr uint32_t kSilence = 0x1000; // attenuation in steps of 1/256 octave
constexpr uint8_t kMultiples[16] = {1, 2, 4, 6, 8, 10, 12, 14, 16, 18, 20, 20, 24, 24, 30, 30}; // in halves
constexpr uint8_t kKeyScale[16] = {0, 32, 40, 45, 48, 51, 53, 55, 56, 58, 59, 60, 61, 62, 63, 64}; // in 0.75 dB, in the highest octave
constexpr uint8_t kKeyScaleShift[4] = {16, 1, 2, 0};                                                // none, 3, 1.5 and 6 dB per octave
constexpr uint32_t kFastest = 60, kTremoloSteps = 210, kTremoloSamples = 64, kVibratoShift = 10;

// How much an envelope moves in each of 8 turns, by the lower two bits of its rate. The upper ones double the speed; the
// fastest move with every sample, with an addition in some of 4 turns.
constexpr uint8_t kTurns[4][8] = {{0, 1, 0, 1, 0, 1, 0, 1}, {0, 1, 0, 1, 1, 1, 0, 1}, {0, 1, 1, 1, 0, 1, 1, 1}, {0, 1, 1, 1, 1, 1, 1, 1}};
constexpr uint8_t kFastTurns[4][4] = {{0, 0, 0, 0}, {1, 0, 0, 0}, {1, 0, 1, 0}, {1, 1, 1, 0}};

enum : uint8_t { kByChannel = 1, kByRhythm = 2 };
constexpr uint32_t kBassDrum = 6, kHiHat = 14, kSnare = 15, kTom = 16, kCymbal = 17; // channel, and operators of channels 7 and 8

} // namespace

Opl3Synth::Operator* Opl3Synth::by_offset(uint32_t bank, uint32_t offset, uint32_t& channel) {
    const uint32_t group = offset / 8u, slot = offset % 8u;
    if (group >= 3u || slot >= 6u) return nullptr;
    channel = bank * kBankChannels + group * 3u + slot % 3u;
    return &_ops[modulator(channel) + slot / 3u];
}

void Opl3Synth::update_operator(Operator& op, const Channel& c) {
    const uint32_t code = c.block * 2u + (c.fnum >> (_split ? 8u : 9u) & 1u);
    for (uint32_t i = 0; i < 4; ++i) {
        const uint32_t rate = op.rates[i] ? op.rates[i] * 4u + (op.ksr ? code : code / 4u) : 0u;
        op.effective[i] = static_cast<uint8_t>(rate < 63u ? rate : 63u);
    }
    const int32_t scale = kKeyScale[c.fnum >> 6] * 4 - (8 - c.block) * 32;
    op.level = static_cast<uint16_t>(op.total * 4u + (scale > 0 ? static_cast<uint32_t>(scale) >> kKeyScaleShift[op.ksl] : 0u));
    op.step = ((c.fnum << c.block) >> 1) * kMultiples[op.mult] >> 1;
}

void Opl3Synth::update_channel(uint32_t channel) {
    // The second half of a 4-operator voice follows the frequency of the first.
    if (channel % kBankChannels >= 3u && channel % kBankChannels < 6u && _new && four(channel - 3u)) channel -= 3u;
    const Channel& c = _channels[channel];
    const uint32_t last = channel + (_new && four(channel) ? 3u : 0u);
    for (uint32_t ch = channel; ch <= last; ch += 3u)
        for (uint32_t i = 0; i < 2u; ++i) update_operator(_ops[modulator(ch) + i], c);
}

void Opl3Synth::key(uint32_t index, bool on, uint8_t source) {
    Operator& op = _ops[index];
    const uint8_t keys = static_cast<uint8_t>(on ? op.keys | source : op.keys & ~source);
    if (keys && !op.keys) op.state = kAttack, op.phase = 0, _active_mask |= uint64_t{1} << index;
    if (!keys && op.keys) op.state = kRelease;
    op.keys = keys;
}

void Opl3Synth::rhythm(uint8_t v) {
    _deep_tremolo = v & 0x80u, _deep_vibrato = v & 0x40u;
    _rhythm = v & 0x3Fu;
    const uint8_t drums = v & 0x20u ? v : 0u;
    for (uint32_t i = 0; i < 2u; ++i) key(modulator(kBassDrum) + i, drums & 0x10u, kByRhythm);
    key(kSnare, drums & 0x08u, kByRhythm), key(kTom, drums & 0x04u, kByRhythm);
    key(kCymbal, drums & 0x02u, kByRhythm), key(kHiHat, drums & 0x01u, kByRhythm);
}

void Opl3Synth::write(uint32_t bank, uint8_t reg, uint8_t v) {
    if (bank && reg == 0x05u) _new = v & 1u;
    else if (bank && reg == 0x04u) _four = v & 0x3Fu;
    else if (!bank && reg == 0x08u) _split = v & 0x40u;
    else if (!bank && reg == 0xBDu) rhythm(v);
    if (bank >= kBanks) return;

    uint32_t channel = 0;
    const uint8_t group = reg & 0xE0u;
    if ((reg >= 0x20u && reg < 0xA0u) || group == 0xE0u) {
        Operator* const op = by_offset(bank, reg & 0x1Fu, channel);
        if (!op) return;
        switch (group) {
        case 0x20u:
            op->tremolo = v & 0x80u, op->vibrato = v & 0x40u, op->held = v & 0x20u, op->ksr = v & 0x10u, op->mult = v & 0x0Fu;
            break;
        case 0x40u: op->ksl = v >> 6, op->total = v & 0x3Fu; break;
        case 0x60u: op->rates[kAttack] = v >> 4, op->rates[kDecay] = v & 0x0Fu; break;
        case 0x80u:
            op->sustain = static_cast<uint8_t>(v >> 4 == 15u ? 31u : v >> 4);
            op->rates[kSustain] = op->rates[kRelease] = v & 0x0Fu;
            break;
        default: op->wave = v & (_new ? 7u : 3u); break;
        }
        return update_channel(channel);
    }
    channel = bank * kBankChannels + (reg & 0x0Fu);
    if (reg < 0xA0u || (reg & 0x0Fu) >= kBankChannels) return;
    Channel& c = _channels[channel];
    if (reg < 0xB0u) c.fnum = static_cast<uint16_t>((c.fnum & 0x300u) | v);
    else if (reg < 0xC0u) {
        c.fnum = static_cast<uint16_t>((c.fnum & 0xFFu) | (v & 3u) << 8), c.block = v >> 2 & 7u;
        const uint32_t part = channel % kBankChannels;
        if (_new && part >= 3u && part < 6u && four(channel - 3u)) return;
        for (uint32_t i = 0; i < (_new && four(channel) ? 4u : 2u); ++i) key(modulator(channel + i / 2u * 3u) + i % 2u, v & 0x20u, kByChannel);
    } else if (reg < 0xD0u) c.additive = v & 1u, c.feedback = v >> 1 & 7u, c.pan = v & 0x30u;
    if (reg < 0xC0u) update_channel(channel);
}

void Opl3Synth::run_envelope(Operator& op) {
    const uint32_t rate = op.state == kSustain && op.held ? 0u : op.effective[op.state];
    uint32_t step = 0;
    if (rate) {
        const uint32_t speed = rate / 4u, wait = speed < 12u ? 12u - speed : 0u;
        if (!(_count & ((1u << wait) - 1u))) step = kTurns[rate % 4u][_count >> wait & 7u];
        if (speed > 12u) step = speed == 15u ? 4u : (1u + kFastTurns[rate % 4u][_count & 3u]) << (speed - 13u);
    }
    switch (op.state) {
    case kAttack:
        if (rate >= kFastest) op.envelope = 0;
        else if (step) op.envelope = static_cast<uint16_t>(op.envelope + ((~static_cast<int32_t>(op.envelope) * static_cast<int32_t>(step)) >> 3));
        if (!op.envelope) op.state = kDecay;
        return;
    case kDecay:
        if (op.envelope >> 4 >= op.sustain) {
            op.state = kSustain;
            return;
        }
        [[fallthrough]];
    default: op.envelope = static_cast<uint16_t>(op.envelope + step < kOff - 7u ? op.envelope + step : kOff);
    }
}

// The phase in 1/1024 of a wave
uint32_t Opl3Synth::next_phase(Operator& op, const Channel& c) {
    const uint32_t phase = op.phase >> 9 & 0x3FFu;
    if (!op.vibrato) {
        op.phase += op.step;
        return phase;
    }
    uint32_t fnum = c.fnum;
    const uint32_t part = _vibrato & 3u, depth = (fnum >> 7) >> (part & 1u) >> (_deep_vibrato ? 0u : 1u);
    if (part) fnum = _vibrato & 4u ? fnum - depth : fnum + depth;
    op.phase += ((fnum << c.block) >> 1) * kMultiples[op.mult] >> 1;
    return phase;
}

int32_t Opl3Synth::play(Operator& op, uint32_t phase, int32_t modulation) const {
    const uint32_t envelope = op.envelope + op.level + (op.tremolo ? _tremolo : 0u);
    if (op.envelope >= kOff || envelope >= kOff) return 0;
    const uint32_t p = (phase + static_cast<uint32_t>(modulation)) & 0x3FFu, twice = p * 2u & 0x1FFu;
    const auto log_sine = [](uint32_t half) { return uint32_t{kRoms.log_sine[half & 0x100u ? ~half & 0xFFu : half & 0xFFu]}; };
    bool negative = p & 0x200u;
    uint32_t level = kSilence;
    switch (op.wave) {
    case 0: level = log_sine(p & 0x1FFu); break;
    case 1: level = negative ? kSilence : log_sine(p), negative = false; break;
    case 2: level = log_sine(p & 0x1FFu), negative = false; break;
    case 3: level = p & 0x100u ? kSilence : log_sine(p & 0xFFu), negative = false; break;
    case 4: level = negative ? kSilence : log_sine(twice), negative = !negative && (p & 0x100u); break;
    case 5: level = negative ? kSilence : log_sine(twice), negative = false; break;
    case 6: level = 0; break;
    default: level = (negative ? ~p & 0x1FFu : p) * 8u;
    }
    level += envelope * 8u;
    const uint32_t shift = level >> 8;
    if (shift > 12u) return 0;
    const int32_t v = static_cast<int32_t>((kRoms.power[~level & 0xFFu] | 0x400u) << 1 >> shift);
    return negative ? ~v : v;
}

int32_t Opl3Synth::play_feedback(uint32_t index, const Channel& c) {
    Operator& op = _ops[index];
    const int32_t modulation = c.feedback ? (op.out + op.before) >> (9 - c.feedback) : 0;
    op.before = op.out;
    return op.out = static_cast<int16_t>(play(op, next_phase(op, c), modulation));
}

int32_t Opl3Synth::play_channel(uint32_t channel, bool is_four) {
    const Channel& c = _channels[channel];
    const uint32_t index = modulator(channel);
    const auto next = [&](uint32_t op, int32_t modulation) { return play(_ops[op], next_phase(_ops[op], c), modulation); };
    const int32_t first = play_feedback(index, c);
    if (!is_four) return c.additive ? first + next(index + 1u, 0) : next(index + 1u, first);
    const bool second = _channels[channel + 3u].additive;
    const uint32_t more = modulator(channel + 3u);
    if (!c.additive) {
        const int32_t two = next(index + 1u, first);
        return second ? two + next(more + 1u, next(more, 0)) : next(more + 1u, next(more, two));
    }
    const int32_t three = next(more, next(index + 1u, 0));
    return second ? first + three + next(more + 1u, 0) : first + next(more + 1u, three);
}

// Hi-hat, snare drum and cymbal get their phases from bits of two of them and noise.
int32_t Opl3Synth::play_rhythm() {
    const Channel &seven = _channels[7], &eight = _channels[8];
    const uint32_t hat = next_phase(_ops[kHiHat], seven), cymbal = next_phase(_ops[kCymbal], eight);
    const uint32_t noise = _noise & 1u, mixed = ((hat >> 2 ^ hat >> 7) | (hat >> 3 ^ cymbal >> 5) | (cymbal >> 3 ^ cymbal >> 5)) & 1u, half = hat >> 8 & 1u;
    int32_t sum = play_channel(kBassDrum, false);
    if (_channels[kBassDrum].additive) sum -= _ops[modulator(kBassDrum)].out; // only the carrier is heard
    sum += play(_ops[kHiHat], mixed << 9 | (mixed ^ noise ? 0xD0u : 0x34u), 0);
    sum += play(_ops[kSnare], half << 9 | (half ^ noise) << 8, 0);
    sum += play(_ops[kTom], next_phase(_ops[kTom], eight), 0);
    sum += play(_ops[kCymbal], mixed << 9 | 0x80u, 0);
    return sum * 2;
}

void Opl3Synth::render(int16_t* out, size_t frames) {
    if (!_active_mask) {
        __builtin_memset(out, 0, frames * 4u);
        const uint32_t prev = _count >> 6;
        _count += static_cast<uint32_t>(frames);
        _trem_idx = (_trem_idx + ((_count >> 6) - prev)) % kTremoloSteps;
        return;
    }
    const uint32_t trem_shift = _deep_tremolo ? 2u : 4u;
    const auto update_trem = [&] {
        const uint32_t slope = _trem_idx < kTremoloSteps / 2u ? _trem_idx : kTremoloSteps - _trem_idx;
        _tremolo = slope >> trem_shift;
    };
    update_trem();
    struct ActiveCh {
        uint8_t ch, pan, is_four, is_rhythm;
    };
    ActiveCh active_list[kChannels];
    uint32_t n_active = 0;
    const bool drums = (_rhythm & 0x20u) != 0u;
    auto rebuild_active = [&] {
        n_active = 0;
        const uint64_t active = _active_mask;
        for (uint32_t ch = 0; ch < kChannels; ++ch) {
            const uint32_t part = ch < kBankChannels ? ch : ch - kBankChannels;
            if ((_new && part >= 3u && part < 6u && four(ch - 3u)) || (drums && (ch == 7u || ch == 8u))) continue;
            const bool is_four = _new && four(ch);
            const bool is_rhythm = drums && ch == kBassDrum;
            const uint64_t ch_mask = is_rhythm
                ? ((uint64_t{3} << (kBassDrum * 2u)) | (uint64_t{0xF} << kHiHat))
                : is_four ? ((uint64_t{3} << (ch * 2u)) | (uint64_t{3} << ((ch + 3u) * 2u)))
                          : (uint64_t{3} << (ch * 2u));
            if (!(active & ch_mask)) continue;
            const uint8_t pan = _new ? _channels[is_four ? ch + 3u : ch].pan : 0x30u;
            active_list[n_active++] = {static_cast<uint8_t>(ch), pan, static_cast<uint8_t>(is_four), static_cast<uint8_t>(is_rhythm)};
        }
    };
    rebuild_active();
    for (; frames; --frames, out += 2) {
        if (!n_active) {
            __builtin_memset(out, 0, frames * 4u);
            const uint32_t prev = _count >> 6;
            _count += static_cast<uint32_t>(frames);
            _trem_idx = (_trem_idx + ((_count >> 6) - prev)) % kTremoloSteps;
            return;
        }
        _vibrato = (_count >> kVibratoShift) & 7u;
        int32_t left = 0, right = 0;
        for (uint32_t i = 0; i < n_active; ++i) {
            const ActiveCh& a = active_list[i];
            const int32_t v = a.is_rhythm ? play_rhythm() : play_channel(a.ch, a.is_four != 0u);
            if (a.pan & 0x10u) left += v;
            if (a.pan & 0x20u) right += v;
        }
        const auto limit = [](int32_t v) { return static_cast<int16_t>(v > 32767 ? 32767 : v < -32768 ? -32768 : v); };
        out[0] = limit(left), out[1] = limit(right);
        bool dropped = false;
        for (uint64_t m = _active_mask; m; m &= m - 1u) {
            const uint32_t idx = static_cast<uint32_t>(__builtin_ctzll(m));
            Operator& op = _ops[idx];
            if (op.state != kRelease || op.envelope < kOff) run_envelope(op);
            if (!op.keys && op.state == kRelease && op.envelope >= kOff) {
                op.out = op.before = 0;
                _active_mask &= ~(uint64_t{1} << idx);
                dropped = true;
            }
        }
        if (dropped) rebuild_active();
        _noise = _noise >> 1 | ((_noise ^ _noise >> 14) & 1u) << 22;
        if ((++_count & (kTremoloSamples - 1u)) == 0u) {
            if (++_trem_idx >= kTremoloSteps) _trem_idx = 0u;
            update_trem();
        }
    }
}

bool Opl3Synth::silent() const { return _active_mask == 0u; }

} // namespace snd
