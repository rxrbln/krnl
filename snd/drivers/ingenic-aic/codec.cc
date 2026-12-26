// On-chip codec of the Ingenic JZ4780: headphone output and microphone input, switched without audible pops
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/ingenic-aic/codec.h"

namespace snd::ingenic {
namespace {

// JZ4780 Programming Manual 14.7
constexpr uint8_t kMr = 0x07, kAicrDac = 0x08, kAicrAdc = 0x09, kCrLo = 0x0B, kCrHp = 0x0D, kCrMic1 = 0x11, kCrMic2 = 0x12;
constexpr uint8_t kCrDac = 0x17, kCrAdc = 0x18, kCrMix = 0x19, kDrMix = 0x1A, kCrVic = 0x1B, kCrCk = 0x1C, kFcrDac = 0x1D, kFcrAdc = 0x20;
constexpr uint8_t kImr = 0x24, kIfr = 0x25, kImr2 = 0x26, kGcrHpl = 0x28, kGcrHpr = 0x29, kGcrMic1 = 0x2E, kGcrAdcl = 0x30, kGcrAdcr = 0x31;

constexpr uint8_t kMrDacUpdating = 1u << 2, kMrDacMute = 3u, kDacAudible = 0, kDacMuted = 3;
constexpr uint8_t kIfrDacMode = 1u << 1, kIfrDacMute = 1u << 0;
constexpr uint8_t kI2sOn = 0x03, kI2sOff = 0x13;            // 16 bits, the codec has the clocks
constexpr uint8_t kStageMute = 1u << 7, kStageOff = 1u << 4; // of CR_HP, CR_DAC and CR_ADC
constexpr uint8_t kMicOff = 0x30, kMic1Aip2 = 0x01;          // mono, single ended on AIP2: vendor Linux 3.18 ci20.c:89
constexpr uint8_t kLineOff = 0x90;
constexpr uint8_t kVicSleep = 1u << 1;
constexpr uint8_t kMixEnable = 1u << 7, kMixLoad = 1u << 6, kMixStraight = 0x50;
constexpr uint8_t kAdcHighPass = 1u << 6, kAdc48k = 8;
constexpr uint8_t kGainMax = 0, kGainStart = 1; // GCR_HP: +6 dB and down by 1 dB for each step
constexpr uint8_t kGainPlay = 9;                // -3 dB: full scale into 16 Ohm without clipping (14.23.2)

// Settling times: 14.5 typical values, as both vendor kernels wait
constexpr uint32_t kReferenceUs = 250'000, kDacWakeUs = 400'000, kAdcWakeUs = 200'000, kSoftMuteUs = 25'000;
constexpr uint32_t kStepUs = 1000, kLookUs = 2000, kGiveUpUs = 300'000;
constexpr uint32_t kMicStepDb = 4, kMicMaxDb = 20;

} // namespace

int32_t Codec::rate_code(uint32_t hz) {
    static constexpr uint32_t kRates[] = {8000, 11025, 12000, 16000, 22050, 24000, 32000, 44100, 48000, 88200, 96000}; // 14.12
    for (size_t i = 0; i < sizeof(kRates) / sizeof(kRates[0]); ++i)
        if (kRates[i] == hz) return static_cast<int32_t>(i);
    return -1;
}

void Codec::headphone_gain(uint8_t code) { w(kGcrHpl, code), w(kGcrHpr, code); }

// The amplifier of the microphone input first, the rest in the digital part
void Codec::capture_gain() {
    const uint32_t db = _boost_db, mic = (db < kMicMaxDb ? db : kMicMaxDb) / kMicStepDb;
    w(kGcrMic1, static_cast<uint8_t>(mic));
    w(kGcrAdcl, static_cast<uint8_t>(db - mic * kMicStepDb)), w(kGcrAdcr, static_cast<uint8_t>(db - mic * kMicStepDb));
}

void Codec::set_boost(uint32_t db) {
    _boost_db = static_cast<uint8_t>(db);
    if (_record != Record::kOff) capture_gain();
}

void Codec::set_rate(uint32_t hz) {
    const int32_t code = rate_code(hz);
    if (code < 0 || code == _rate) return;
    _rate = static_cast<uint8_t>(code);
    if (!playing() && _state != State::kMuting) return; // set with the next start
    _aic->replay_stop();
    w(kFcrDac, _rate);
    _aic->replay_start();
}

void Codec::configure() {
    w(kImr, 0xFF), w(kImr2, 0xFF); // it is polled
    w(kCrCk, 0);                   // 12 MHz
    w(kCrLo, kLineOff), w(kCrHp, kStageMute | kStageOff);
    w(kCrDac, kStageMute | kStageOff), w(kCrAdc, kStageMute | kStageOff);
    w(kCrMic1, kMicOff), w(kCrMic2, kMicOff);
    w(kAicrDac, kI2sOff), w(kAicrAdc, kI2sOff);
    // Out of reset the unused mixer exchanges left and right (14.16, table of AIDACL_SEL)
    w(kDrMix, kMixStraight), w(kCrMix, kMixEnable | kMixLoad), w(kCrMix, 0);
    headphone_gain(kGainStart); // 14.18.5: another value first, the one that is wanted 10 ms later
}

void Codec::expect(State s, uint64_t now, uint8_t event) {
    w(kIfr, event); // cleared by a 1
    _give_up = now + kGiveUpUs;
    _state = s;
}

bool Codec::settled(uint64_t now, bool done) {
    if (done) return true;
    if (now >= _give_up) return ++_timeouts, true;
    _due = now + kLookUs;
    return false;
}

// 14.21.2 and 14.21.3: the output stage ramps with the DAC muted and its gain at the maximum. The board's own mute covers
// the ramps. True when it went on to another state.
bool Codec::advance_play(uint64_t now) {
    if (now < _due) return false;
    const auto ramp_ended = [&] { return (_aic->codec_read(kIfr) & kIfrDacMode) && !(_aic->codec_read(kMr) & kMrDacUpdating); };
    const auto dac_state = [&] { return static_cast<uint8_t>(_aic->codec_read(kMr) & kMrDacMute); };
    const bool on = _want_awake && _want_play;
    switch (_state) {
    case State::kDown:
        if (!_want_awake) return false;
        w(kCrVic, kVicSleep);
        return go(State::kReference, now, kReferenceUs), true;
    case State::kReference: return go(State::kSleep, now, 0), true;
    case State::kSleep:
        if (!_want_awake) return false;
        w(kCrVic, 0);
        configure();
        return go(State::kWaking, now, kDacWakeUs), true;
    case State::kWaking:
        headphone_gain(kGainPlay);
        return go(State::kIdle, now, 0), true;
    case State::kIdle:
        if (!_want_awake) {
            if (_record != Record::kOff) return false;
            w(kCrVic, kVicSleep);
            return go(State::kSleep, now, 0), true;
        }
        if (!on) return false;
        w(kAicrDac, kI2sOn), w(kFcrDac, _rate);
        w(kCrDac, kStageMute);
        if (_record == Record::kOff) w(kCrAdc, kStageMute); // 12.4.5, note: its bit clock resets a circuit
        return go(State::kDacOn, now, kStepUs), true;
    case State::kDacOn:
        if (_record == Record::kOff) w(kCrAdc, kStageMute | kStageOff);
        w(kCrHp, kStageOff);
        headphone_gain(kGainMax);
        return go(State::kGainMax, now, kStepUs), true;
    case State::kGainMax:
        expect(State::kRampUp, now, kIfrDacMode);
        w(kCrHp, 0);
        _due = now + kStepUs;
        return true;
    case State::kRampUp:
        if (!settled(now, ramp_ended())) return false;
        headphone_gain(kGainPlay);
        w(kFcrDac, _rate); // it may have changed since the start
        _aic->replay_start();
        _mute(_ctx, false);
        expect(State::kUnmuting, now, kIfrDacMute);
        w(kCrDac, 0);
        _due = now + kStepUs;
        return true;
    case State::kUnmuting: // DAC_MUTE must not change before its last change has ended
        if (!settled(now, dac_state() == kDacAudible)) return false;
        return go(State::kPlaying, now, 0), true;
    case State::kPlaying:
        if (on) return false;
        expect(State::kMuting, now, kIfrDacMute);
        w(kCrDac, kStageMute);
        _due = now + kStepUs;
        return true;
    case State::kMuting:
        if (!settled(now, dac_state() == kDacMuted)) return false;
        _mute(_ctx, true);
        headphone_gain(kGainMax);
        expect(State::kRampDown, now, kIfrDacMode);
        w(kCrHp, kStageOff);
        _due = now + kStepUs;
        return true;
    case State::kRampDown:
        if (!settled(now, ramp_ended())) return false;
        w(kCrHp, kStageMute | kStageOff);
        return go(State::kDacOff, now, kStepUs), true;
    case State::kDacOff:
        _aic->replay_stop(); // its bit clock ends with the DAC
        w(kCrDac, kStageMute | kStageOff);
        w(kAicrDac, kI2sOff);
        return go(State::kIdle, now, 0), true;
    }
    return false;
}

bool Codec::advance_record(uint64_t now) {
    if (now < _record_due) return false;
    const auto to = [&](Record r, uint32_t us) { return _record = r, _record_due = now + us, true; };
    const bool on = _want_awake && _want_record;
    switch (_record) {
    case Record::kOff:
        if (!on || _state < State::kIdle || _state == State::kDacOn) return false;
        w(kCrMic1, kMic1Aip2);
        capture_gain();
        w(kFcrAdc, kAdcHighPass | kAdc48k), w(kAicrAdc, kI2sOn);
        w(kCrAdc, kStageMute); // input 1 on the left channel, silence on the right one
        return to(Record::kSettling, kAdcWakeUs);
    case Record::kSettling:
        w(kCrAdc, 0);
        return to(Record::kUnmuting, kSoftMuteUs);
    case Record::kUnmuting: return to(Record::kOn, 0);
    case Record::kOn:
        if (on) return false;
        w(kCrAdc, kStageMute);
        return to(Record::kMuting, kSoftMuteUs);
    case Record::kMuting:
        w(kCrAdc, kStageMute | kStageOff);
        w(kAicrAdc, kI2sOff), w(kCrMic1, kMicOff);
        return to(Record::kOff, 0);
    }
    return false;
}

void Codec::advance(uint64_t now) {
    while (advance_play(now)) {}
    while (advance_record(now)) {}
    while (advance_play(now)) {} // sleep waits for the end of a recording
}

uint32_t Codec::wait_ms(uint64_t now) const {
    uint64_t next = ~uint64_t{0};
    if (now < _due) next = _due;
    if (now < _record_due && _record_due < next) next = _record_due;
    return next == ~uint64_t{0} ? 0 : static_cast<uint32_t>((next - now + 999u) / 1000u);
}

} // namespace snd::ingenic
