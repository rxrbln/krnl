// vrtl: a Sound Blaster 16 with DSP 4.05
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "sb16.h"
#include "machine.h"

namespace vrtl {

using namespace hw;

constexpr uint64_t kNsPerSecond = 1'000'000'000;

Sb16::Sb16(Vm& /*vm*/, Dma& dma, Pit* pit, Gus* gus, Firmware* fw, Machine* machine)
    : _dma(dma), _pit(pit), _gus(gus), _fw(fw), _machine(machine), _out(_audio_ring) {
    usr::ring_init(_audio_ring);
    _mixer[kSbMixerIrq] = 0x02, _mixer[kSbMixerDma] = 0x22; // interrupt 5, channels 1 and 5
    mixer_defaults();
    refresh_atomics_locked();
}

Sb16::~Sb16() {
    stop_worker();
}

void Sb16::stop_worker() {
    bool join = false;
    {
        Guard guard(_audio_mutex);
        if (_worker_started) {
            _worker_quit = true;
            join = true;
        }
    }
    if (join) {
        _wake.signal();
        _thread.join();
    }
    Guard guard(_audio_mutex);
    _worker_started = false;
    _worker_quit = false;
}

void Sb16::ensure_worker_locked() {
    if (_worker_started || _worker_quit) return;
    _worker_started = _thread.start<Sb16, &Sb16::audio_loop>(*this);
}

void Sb16::refresh_atomics_locked() {
    store_due(compute_due_locked());
    __atomic_store_n(&_irq_flag, irq_locked(), __ATOMIC_RELEASE);
    __atomic_store_n(&_gus_irq_flag, _gus && _gus->irq(), __ATOMIC_RELEASE);
    __atomic_store_n(&_gus_irq_line, _gus ? _gus->irq_line() : 11u, __ATOMIC_RELEASE);
    __atomic_store_n(&_dma_active_flag, _active && _transfer.on && !_transfer.paused, __ATOMIC_RELEASE);
    __atomic_store_n(&_dma_channel, channel(_transfer.wide), __ATOMIC_RELEASE);
    __atomic_store_n(&_opl_timers_flag, _opl.timers_active(), __ATOMIC_RELEASE);
    __atomic_store_n(&_single_irq_flag, _single_irq, __ATOMIC_RELEASE);
}

void Sb16::notify_extra_locked(uint64_t now) {
    _now = now;
    if (!_active) activate(_rate ? _rate : 44100u);
    _last_sound = now;
    refresh_atomics_locked();
}

void Sb16::notify_extra(uint64_t now) {
    {
        Guard guard(_audio_mutex);
        notify_extra_locked(now);
    }
    _wake.signal(1);
}

void Sb16::covox_write(uint8_t v, uint64_t now) {
    bool wake = false;
    {
        Guard guard(_audio_mutex);
        _now = now;
        wake = !_active;
        write_direct(_covox, (static_cast<int32_t>(v) - 128) * 192, now);
        if (wake) refresh_atomics_locked();
    }
    if (wake) _wake.signal(1);
}

void Sb16::write_direct(DirectDac& dac, int32_t level, uint64_t now) {
    dac.write(level, now);
    if (!_active) activate(_rate ? _rate : 44100u);
    _last_sound = now;
}

bool Sb16::notify_speaker_locked(uint64_t now) {
    _now = now;
    if (_pit && _pit->speaker_active()) {
        const bool was = _active;
        if (!_active) activate(_rate ? _rate : 44100u);
        _last_sound = now;
        if (!was) refresh_atomics_locked();
        return !was && _active;
    }
    return false;
}

void Sb16::notify_speaker(uint64_t now) {
    bool wake = false;
    {
        Guard guard(_audio_mutex);
        wake = notify_speaker_locked(now);
    }
    if (wake) _wake.signal(1);
}

// --- Ports ---

void Sb16::io(uint16_t port, bool in, uint8_t& v, uint64_t now) {
    bool wake = false;
    {
        Guard guard(_audio_mutex);
        if (port >= kAdLibBase) {
            _opl.io(port - kAdLibBase, in, v, now);
            if (!in && !_active && _opl.active()) notify_extra_locked(now ? now : now_ns()), wake = true;
            else refresh_atomics_locked();
        } else if (Mpu401::has(port)) {
            _mpu.io(port, in, v, now);
            if (!in && !_active && _midi.active()) notify_extra_locked(now), wake = true;
            else refresh_atomics_locked();
        } else {
            const uint32_t reg = port - kBase;
            if (reg < kOplPorts) {
                _opl.io(reg, in, v, now);
                if (!in && !_active && _opl.active()) notify_extra_locked(now ? now : now_ns()), wake = true;
                else refresh_atomics_locked();
            } else if (reg >= 8u && reg < 10u) {
                _opl.io(reg - 8u, in, v, now);
                if (!in && !_active && _opl.active()) notify_extra_locked(now ? now : now_ns()), wake = true;
                else refresh_atomics_locked();
            } else {
                const bool was_active = _active;
                const bool mutating = !in && (reg == kSbDspReset || reg == kSbDspWrite || reg == kSbMixerData);
                _now = now;
                if (mutating && _active && _transfer.on && !_transfer.paused) {
                    mix_into_buffer_locked(now, _rate ? _rate : 22050u, _pcm_queue, true);
                }
                if (_midi_reads || _mpu.due() != kNever) take_midi();
                if (in) v = 0xFF;
                switch (reg) {
                case kSbMixerAddr:
                    if (in) v = _mixer_index;
                    else _mixer_index = v;
                    break;
                case kSbMixerData:
                    if (!in) mixer_write(v);
                    else v = _mixer_index == kSbMixerIrqStatus ? _interrupts | (_mpu_irq ? kSbIrqMpu : 0) : _mixer[_mixer_index];
                    break;
                case kSbDspReset:
                    if (in) break;
                    if (!(v & 1u) && _resetting) reset(), answer(kSbDspReady);
                    _resetting = v & 1u;
                    break;
                case kSbDspRead:
                    if (!in) break;
                    if (_answers.size()) _last_answer = *_answers.data(), _answers.consume(1);
                    v = _last_answer;
                    break;
                case kSbDspWrite:
                    if (in) v = 0x7F; // ready
                    else command(v);
                    break;
                case kSbDspStat:
                    if (in) v = _answers.size() ? 0xFF : 0x7F, _interrupts &= static_cast<uint8_t>(~kSbIrq8);
                    break;
                case kSbDspAck16:
                    if (in) _interrupts &= static_cast<uint8_t>(~kSbIrq16);
                    break;
                default: break;
                }
                constexpr size_t kWakeSamples = 512u * 2u;
                if ((!was_active && _active) || _need_start || _pcm_queue.size() >= kWakeSamples) wake = true;
                refresh_atomics_locked();
            }
        }
    }
    if (wake) _wake.signal(1);
}

// --- Mixer ---

void Sb16::mixer_defaults() {
    _mixer[kSbMixerOutput] = 0;
    constexpr uint8_t kLevel = 24u << 3;
    for (const uint8_t reg : {kSbMixerMasterLeft, kSbMixerVoiceLeft, kSbMixerFmLeft}) _mixer[reg] = _mixer[reg + 1] = kLevel;
    _mixer[kSbMixerMaster] = _mixer[kSbMixerVoice] = _mixer[kSbMixerFm] = 0xCC;
    _mixer[kSbMixerGainLeft] = _mixer[kSbMixerGainLeft + 1] = 0;
    set_gains();
}

void Sb16::mixer_write(uint8_t v) {
    const uint8_t reg = _mixer_index;
    if (reg == kSbMixerReset) return mixer_defaults();
    if (reg == kSbMixerIrqStatus) return;
    _mixer[reg] = v;
    if (reg == kSbMixerOutput) _right = false;
    // The registers of the Sound Blaster Pro and the new ones set the same levels.
    constexpr uint8_t kPairs[][2] = {{kSbMixerMaster, kSbMixerMasterLeft}, {kSbMixerVoice, kSbMixerVoiceLeft}, {kSbMixerFm, kSbMixerFmLeft}};
    for (const auto& [both, left] : kPairs) {
        if (reg == both) _mixer[left] = static_cast<uint8_t>((v & 0xF0u) | (v >> 1 & 8u)), _mixer[left + 1] = static_cast<uint8_t>(v << 4 | (v & 8u));
        if (reg == left) _mixer[both] = static_cast<uint8_t>((_mixer[both] & 0x0Fu) | (v & 0xF0u));
        if (reg == left + 1) _mixer[both] = static_cast<uint8_t>((_mixer[both] & 0xF0u) | v >> 4);
    }
    if (reg == kSbMixerIrq)
        for (uint32_t i = 0; i < sizeof(kSbIrqs) / sizeof(kSbIrqs[0]); ++i)
            if (v >> i & 1u) __atomic_store_n(&_irq_line, kSbIrqs[i], __ATOMIC_RELEASE);
    set_gains();
}

// The levels at reset are the full volume of the host here: the card has an amplifier behind them.
int32_t Sb16::gain(uint32_t source, uint32_t side) const {
    constexpr int32_t kUnit = 65536, kNormal = 24, kGainSteps = 3; // of 2 dB
    const int32_t master = _mixer[kSbMixerMasterLeft + side] >> 3, level = _mixer[source + side] >> 3, more = (_mixer[kSbMixerGainLeft + side] >> 6) * kGainSteps;
    if (!master || !level) return 0;
    int32_t v = kUnit;
    for (int32_t steps = 2 * kNormal - master - level - more; steps > 0; --steps) v = v * 794 / 1000; // -2 dB
    return v;
}

void Sb16::set_gains() {
    uint8_t fm[2];
    for (uint32_t side = 0; side < 2; ++side) _gain[side] = gain(kSbMixerVoiceLeft, side), fm[side] = static_cast<uint8_t>(gain(kSbMixerFmLeft, side) * 255 / 65536);
    _opl.set_level(fm[0], fm[1], _now);
}

uint32_t Sb16::channel(bool wide) const {
    const uint32_t set = _mixer[kSbMixerDma], high = set & 0xE0u, low = set & 0x0Bu;
    const uint32_t from = wide && high ? high : low;
    return from ? static_cast<uint32_t>(__builtin_ctz(from)) : 1u;
}

// --- DSP ---

void Sb16::reset() {
    _single_irq = false;
    _answers.consume(_answers.size());
    _missing = 0, _transfer = {}, _interrupts = 0, _end_grace_until = 0, _speaker = _right = _midi_uart = _midi_reads = _midi_interrupts = _midi_stamps = false, _adpcm = {};
    _e2_value = 0xAA, _e2_count = 0;
}

uint32_t Sb16::arguments(uint8_t c) const {
    if (c >= kSbDma16 && c < kSbPause8) return 3;
    switch (c) {
    case kSbDirectOut:
    case kSbMidiOut:
    case kSbTimeConstant:
    case kSbIdentify:
    case kSbDmaId:
    case kSbWriteTest: return 1;
    case kSbPlay8:
    case kSbPlay8 + 1:
    case kSbPlayAdpcm2:
    case kSbPlayAdpcm2 + 1:
    case kSbRecord8:
    case kSbPlayRate:
    case kSbRecordRate:
    case kSbBlockSize:
    case kSbPlayAdpcm4:
    case kSbPlayAdpcm4 + 1:
    case kSbPlayAdpcm3:
    case kSbPlayAdpcm3 + 1:
    case kSbSilence: return 2;
    default: return 0;
    }
}

void Sb16::command(uint8_t v) {
    if (_midi_uart) {
        _midi.put(v, _now);
        if (!_active && _midi.active()) notify_extra_locked(_now);
        return;
    }
    if (_missing) {
        _args[_arg_count++] = v;
        if (--_missing) return;
    } else {
        _command = v, _arg_count = 0, _missing = arguments(v);
        if (_missing) return;
    }
    carry_out(_now);
}

void Sb16::carry_out(uint64_t now) {
    static constexpr char kOwner[] = "COPYRIGHT (C) CREATIVE TECHNOLOGY LTD, 1992.";
    const uint32_t size = (_args[0] | static_cast<uint32_t>(_args[1]) << 8) + 1u;
    const auto play = [&](bool automatic, bool record, uint32_t units) {
        // A Sound Blaster 16 has no such switch, but programs that set it send both sides.
        const bool stereo = _mixer[kSbMixerOutput] & kSbProStereo;
        begin({.record = record, .automatic = automatic, .stereo = stereo}, units, stereo ? _sample_rate / 2u : _sample_rate);
    };
    const auto unpack = [&](uint32_t packed, bool automatic) { // by commands that have the reference byte in bit 0
        _adpcm.start(packed, _command & 1u);
        begin({.automatic = automatic, .packed = packed}, automatic ? _block : size, _sample_rate);
    };
    if (_command >= kSbDma16 && _command < kSbPause8) {
        const uint32_t units = (_args[1] | static_cast<uint32_t>(_args[2]) << 8) + 1u;
        Transfer t{};
        t.wide = _command < kSbDma8, t.automatic = _command & kSbDmaAuto, t.record = _command & kSbDmaRecord;
        t.is_signed = _args[0] & kSbFormatSigned, t.stereo = _args[0] & kSbFormatStereo;
        // SB16 Bx/Cx commands use the programmed frame rate for both mono and stereo.
        // Only the older SB Pro commands split the rate between channels.
        return begin(t, units, _sample_rate);
    }
    switch (_command) {
    case kSbDirectOut: write_direct(_direct, (_args[0] - 128) * 256, now); break;
    case kSbDirectIn: answer(0x80); break;
    case kSbPlay8:
    case kSbPlay8 + 1: play(false, false, size); break;
    case kSbPlay8Auto: play(true, false, _block); break;
    case kSbPlay8FastAuto: play(true, false, _block); break;
    case kSbPlay8Fast: play(false, false, _block); break;
    case kSbRecord8: play(false, true, size); break;
    case kSbRecord8Auto:
    case kSbRecord8FastAuto: play(true, true, _block); break;
    case kSbRecord8Fast: play(false, true, _block); break;
    case kSbPlayAdpcm2:
    case kSbPlayAdpcm2 + 1: unpack(4, false); break;
    case kSbPlayAdpcm2Auto: unpack(4, true); break;
    case kSbPlayAdpcm3:
    case kSbPlayAdpcm3 + 1: unpack(3, false); break;
    case kSbPlayAdpcm3Auto: unpack(3, true); break;
    case kSbPlayAdpcm4:
    case kSbPlayAdpcm4 + 1: unpack(2, false); break;
    case kSbPlayAdpcm4Auto: unpack(2, true); break;
    case kSbMidiIn:
    case kSbMidiIn + 1:
        _midi_reads = _command == kSbMidiIn || !_midi_interrupts, _midi_interrupts = _midi_reads && _command != kSbMidiIn;
        _midi.listen();
        break;
    case kSbMidiUart:
    case kSbMidiUart + 1:
    case kSbMidiUart + 2:
    case kSbMidiUart + 3:
        _midi_uart = _midi_reads = true, _midi_interrupts = _command & 1u, _midi_stamps = _command & 2u, _midi_since = now;
        _midi.listen();
        break;
    case kSbMidiOut:
        _midi.put(_args[0], now);
        if (!_active && _midi.active()) notify_extra_locked(now);
        break;
    case kSbTimeConstant: {
        const uint32_t rate = 1'000'000u / (256u - _args[0]);
        _sample_rate = rate < 5000u ? 5000u : rate > 45454u ? 45454u : rate;
        break;
    }
    case kSbPlayRate:
    case kSbRecordRate: {
        const uint32_t rate = static_cast<uint32_t>(_args[0]) << 8 | _args[1];
        _sample_rate = rate < 5000u ? 5000u : rate > 45454u ? 45454u : rate;
        break;
    }
    case kSbBlockSize: _block = size; break;
    case kSbSilence: { // a block without DMA
        Transfer t{};
        t.packed = 0;
        begin(t, size, _sample_rate);
        break;
    }
    case kSbPause8:
    case kSbPause16: _transfer.paused = true; break;
    case kSbContinue8:
    case kSbContinue16:
        _transfer.paused = false;
        if (_transfer.on) activate(_rate);
        break;
    case kSbSpeakerOn: _speaker = true; break;
    case kSbSpeakerOff: _speaker = false; break;
    case kSbSpeaker: answer(_speaker ? 0xFF : 0); break;
    case kSbEndAuto16:
    case kSbEndAuto8: _transfer.automatic = false; break;
    case kSbIdentify: answer(static_cast<uint8_t>(~_args[0])); break;
    case kSbVersion: answer(4), answer(5); break;
    case kSbDmaId: {
        static constexpr uint8_t kTable[4][9] = {
            {0x01, 0xFE, 0xFC, 0x08, 0xF0, 0x20, 0x40, 0x80, 0x96},
            {0xFF, 0x02, 0xFC, 0x08, 0x10, 0xE0, 0x40, 0x80, 0xA5},
            {0xFF, 0x02, 0x04, 0xF8, 0x10, 0x20, 0xC0, 0x80, 0x69},
            {0x01, 0xFE, 0x04, 0xF8, 0xF0, 0x20, 0xC0, 0x80, 0x5A},
        };
        const uint8_t* const row = kTable[_e2_count++ & 3u];
        for (uint32_t i = 0; i < 8; ++i)
            if (_args[0] >> i & 1u) _e2_value = static_cast<uint8_t>(_e2_value + row[i]);
        _e2_value = static_cast<uint8_t>(_e2_value + row[8]);
        _dma.write(channel(false), &_e2_value, 1);
        break;
    }
    case kSbCopyright:
        for (const char c : kOwner) answer(static_cast<uint8_t>(c));
        break;
    case kSbWriteTest: _test = _args[0]; break;
    case kSbReadTest: answer(_test); break;
    case kSbInterrupt8: _interrupts |= kSbIrq8; break;
    case kSbInterrupt16: _interrupts |= kSbIrq16; break;
    case 0xF8: answer(0); break;
    default: break; // MIDI input, and what the card does not have
    }
}

// --- Playing ---

void Sb16::activate(uint32_t rate) {
    if (_active && rate == _rate) {
        ensure_worker_locked();
        return;
    }
    if (rate != _rate) _mix_rest = 0;
    _rate = rate, _active = true, _time = _last_sound = _now, _need_start = true;
    ensure_worker_locked();
}

void Sb16::begin(const Transfer& t, uint32_t units, uint32_t rate) {
    if (rate < abi::kPcmMinRate) rate = abi::kPcmMinRate;
    _transfer = t;
    _transfer.on = true, _transfer.paused = false;
    _end_grace_until = 0;
    _direct.stop();
    if (t.packed < 2u) _adpcm = {};
    _transfer.block = _transfer.left = units;
    // Fetch a single sample immediately, but signal completion on the next device tick.
    // Sierra drivers clear their IRQ flag just after writing the final DSP parameter.
    if (!t.automatic && !t.record && t.packed == 1u && units == 1u) {
        const uint32_t dma = channel(t.wide);
        const uint32_t need = t.wide && dma < kDmaPerController ? 2u : 1u;
        uint8_t bytes[2] = {};
        if (_dma.read(dma, bytes, need) == need) {
            const uint16_t raw = static_cast<uint16_t>(bytes[0] | bytes[1] << 8);
            const int32_t v = t.wide ? static_cast<int16_t>(t.is_signed ? raw : raw ^ 0x8000u) : static_cast<int16_t>((t.is_signed ? raw : raw ^ 0x80u) << 8);
            // IRQ probes can transfer an arbitrary byte with the DSP speaker off.
            _level[0] = _level[1] = _speaker ? v : 0;
            _right = false;
            _transfer.left = 0;
            if (t.wide) {
                end_block();
            } else {
                _transfer.on = false;
                _single_irq = true;
                if (_machine) _machine->request_tick();
            }
            return;
        }
    }
    activate(rate);
}

void Sb16::end_block() {
    _interrupts |= _transfer.wide ? kSbIrq16 : kSbIrq8;
    if (_transfer.automatic) _transfer.left = _transfer.block;
    else _transfer.on = false;
}

void Sb16::frame(int32_t* sides) {
    Transfer& t = _transfer;
    const uint32_t dma = channel(t.wide);
    if (t.record) return sides[0] = sides[1] = 0, record();
    if (t.packed > 1u) {
        uint8_t byte = 0;
        if (_adpcm.empty()) {
            if (_dma.read(dma, &byte, 1) != 1) return;
            _adpcm.put(byte);
            if (--t.left == 0) end_block();
        }
        sides[0] = sides[1] = (_adpcm.next() - 128) * 256;
        return;
    }
    for (uint32_t i = t.stereo && _right; i < t.samples(); ++i) {
        if (!t.on) {
            _right = t.block > 1; // a single byte is what programs send first to begin with the left side
            return;
        }
        _right = i == 1;
        uint16_t raw = 0;
        if (t.packed) {
            uint8_t bytes[2] = {};
            // 16 bits by an 8-bit channel take two transfers.
            const uint32_t need = t.wide && dma < kDmaPerController ? 2 : 1;
            if (_dma.read(dma, bytes, need) != need) return;
            raw = static_cast<uint16_t>(bytes[0] | bytes[1] << 8);
        }
        if (--t.left == 0) end_block();
        if (!t.packed) {
            sides[0] = sides[1] = 0;
            continue;
        }
        const int32_t v = t.wide ? static_cast<int16_t>(t.is_signed ? raw : raw ^ 0x8000u) : static_cast<int16_t>((t.is_signed ? raw : raw ^ 0x80u) << 8);
        sides[i] = v;
        if (!t.stereo) sides[1] = v;
    }
    _right = false;
}

// A frame of what the host records into the program's memory
void Sb16::record() {
    Transfer& t = _transfer;
    const uint32_t dma = channel(t.wide), need = t.wide && dma < kDmaPerController ? 2 : 1;
    int16_t in[2];
    _in.frame(_rate, in);
    for (uint32_t i = 0; i < t.samples() && t.on; ++i) {
        const int32_t v = t.stereo ? in[i] : (in[0] + in[1]) / 2;
        const uint16_t raw = t.wide ? static_cast<uint16_t>(t.is_signed ? v : v ^ 0x8000) : static_cast<uint8_t>((v >> 8) ^ (t.is_signed ? 0 : 0x80));
        const uint8_t bytes[2] = {static_cast<uint8_t>(raw), static_cast<uint8_t>(raw >> 8)};
        if (_dma.write(dma, bytes, need) != need) return;
        if (--t.left == 0) end_block();
    }
}

// What has come in, as answers of the DSP: with their times in ms where the program asked for them
void Sb16::take_midi() {
    _mpu_irq = _mpu.irq(_now);
    uint8_t byte = 0;
    while (_midi_reads && _midi.take(byte, _now)) {
        const uint64_t ms = (_now - _midi_since) / 1'000'000u;
        for (uint32_t shift = 0; _midi_stamps && shift < 24; shift += 8) answer(static_cast<uint8_t>(ms >> shift));
        answer(byte);
        if (_midi_interrupts) _interrupts |= kSbIrq8;
    }
}

void Sb16::make(int16_t* to, uint32_t frames) {
    uint32_t i = 0;
    while (i < frames) {
        Transfer& t = _transfer;
        const uint32_t samples_per_frame = t.samples();
        if (t.on && !t.paused && !t.record && t.packed == 1u && !_right && t.left >= samples_per_frame) {
            constexpr uint32_t kBatch = 128;
            const uint32_t dma = channel(t.wide);
            const uint32_t sample_units = t.wide && dma < kDmaPerController ? 2u : 1u;
            const uint32_t max_frames = t.left / samples_per_frame;
            uint32_t batch = frames - i;
            if (batch > kBatch) batch = kBatch;
            if (batch > max_frames) batch = max_frames;
            uint8_t buf[kBatch * 4];
            const uint32_t want_units = batch * samples_per_frame * sample_units;
            const uint32_t got_units = _dma.read(dma, buf, want_units);
            const uint32_t got_samples = got_units / sample_units;
            const uint32_t got_frames = got_samples / samples_per_frame;
            auto decode = [&](const uint8_t* p) -> int32_t {
                if (t.wide) {
                    const uint16_t raw = static_cast<uint16_t>(p[0] | static_cast<uint16_t>(p[1]) << 8);
                    return static_cast<int16_t>(t.is_signed ? raw : raw ^ 0x8000u);
                }
                return static_cast<int16_t>((t.is_signed ? p[0] : p[0] ^ 0x80u) << 8);
            };
            const uint32_t step = t.wide ? 2u : 1u;
            const int32_t g0 = _gain[0] >> 1, g1 = _gain[1] >> 1;
            const uint8_t* p = buf;
            if (got_frames) {
                int32_t l0 = _level[0], l1 = _level[1];
                if (!t.wide && !t.is_signed && !t.stereo) {
                    for (uint32_t k = 0; k < got_frames; ++k) {
                        l0 = l1 = static_cast<int16_t>((p[k] ^ 0x80u) << 8);
                        *to++ = static_cast<int16_t>((l0 * g0) >> 15);
                        *to++ = static_cast<int16_t>((l1 * g1) >> 15);
                    }
                    p += got_frames;
                } else if (!t.wide && !t.is_signed && t.stereo) {
                    for (uint32_t k = 0; k < got_frames; ++k, p += 2u) {
                        l0 = static_cast<int16_t>((p[0] ^ 0x80u) << 8);
                        l1 = static_cast<int16_t>((p[1] ^ 0x80u) << 8);
                        *to++ = static_cast<int16_t>((l0 * g0) >> 15);
                        *to++ = static_cast<int16_t>((l1 * g1) >> 15);
                    }
                } else if (t.wide && t.is_signed && t.stereo) {
                    for (uint32_t k = 0; k < got_frames; ++k, p += 4u) {
                        l0 = static_cast<int16_t>(static_cast<uint16_t>(p[0] | static_cast<uint16_t>(p[1]) << 8));
                        l1 = static_cast<int16_t>(static_cast<uint16_t>(p[2] | static_cast<uint16_t>(p[3]) << 8));
                        *to++ = static_cast<int16_t>((l0 * g0) >> 15);
                        *to++ = static_cast<int16_t>((l1 * g1) >> 15);
                    }
                } else if (t.wide && t.is_signed && !t.stereo) {
                    for (uint32_t k = 0; k < got_frames; ++k, p += 2u) {
                        l0 = l1 = static_cast<int16_t>(static_cast<uint16_t>(p[0] | static_cast<uint16_t>(p[1]) << 8));
                        *to++ = static_cast<int16_t>((l0 * g0) >> 15);
                        *to++ = static_cast<int16_t>((l1 * g1) >> 15);
                    }
                } else {
                    for (uint32_t k = 0; k < got_frames; ++k) {
                        l0 = decode(p);
                        p += step;
                        l1 = t.stereo ? decode(p) : l0;
                        if (t.stereo) p += step;
                        *to++ = static_cast<int16_t>((l0 * g0) >> 15);
                        *to++ = static_cast<int16_t>((l1 * g1) >> 15);
                    }
                }
                _level[0] = l0, _level[1] = l1;
            }
            const uint32_t consumed_samples = got_frames * samples_per_frame;
            t.left -= consumed_samples;
            if (t.left == 0) end_block();
            i += got_frames;
            if (got_frames < batch) {
                if (t.stereo && got_samples > consumed_samples) {
                    _level[0] = decode(p);
                    _right = true;
                    if (--t.left == 0) end_block();
                    if (!t.on) _right = t.block > 1;
                    *to++ = static_cast<int16_t>(static_cast<int64_t>(_level[0]) * _gain[0] >> 16);
                    *to++ = static_cast<int16_t>(static_cast<int64_t>(_level[1]) * _gain[1] >> 16);
                    ++i;
                    if (!t.on) continue;
                }
                for (; i < frames; ++i) {
                    *to++ = static_cast<int16_t>(static_cast<int64_t>(_level[0]) * _gain[0] >> 16);
                    *to++ = static_cast<int16_t>(static_cast<int64_t>(_level[1]) * _gain[1] >> 16);
                }
            }
            continue;
        }
        const bool plays = (_transfer.on || !_adpcm.empty()) && !_transfer.paused;
        if (plays) frame(_level);
        for (uint32_t side = 0; side < 2; ++side) {
            if (!plays) {
                // Round away from zero so the fade cannot stall at a DC offset.
                constexpr int32_t kDecay = 1024;
                int32_t& level = _level[side];
                level -= (level + (level < 0 ? 1 - kDecay : kDecay - 1)) / kDecay;
            }
            *to++ = static_cast<int16_t>(static_cast<int64_t>(_level[side]) * _gain[side] >> 16);
        }
        ++i;
    }
}

void Sb16::mix_into_buffer_locked(uint64_t now, uint32_t eff_rate, std::vector<int16_t>& dst, bool sync_dma_now) {
    constexpr uint64_t kLongest = kNsPerSecond / 10, kPause = kNsPerSecond / 2, kIrqGrace = kNsPerSecond / 125;
    _now = now;
    _opl.run(now), _midi.run(now), _mpu.tick(now);
    if (_gus) _gus->tick(now);
    take_midi();
    const bool mix_spk = _pit && _pit->speaker_active();
    const bool mix_gus = _gus && _gus->active();
    const bool mix_cd = _fw && _fw->audio_active();
    const bool mix_opl = _opl.active();
    const bool mix_midi = _midi.active();
    const bool mix_direct = _direct.active() || _covox.active();
    if (!_active && (mix_spk || mix_gus || mix_cd || mix_opl || mix_midi || mix_direct)) activate(_rate ? _rate : 44100u), _last_sound = now;
    if (!_active || now <= _time) return;
    if (now - _time > kLongest) _time = now - kLongest; // the guest was stopped
    if (!_transfer.on && _end_grace_until && now < _end_grace_until) return; // let IRQ handler restart single-cycle DMA without injecting silence
    _end_grace_until = 0;
    const bool single_active = _transfer.on && !_transfer.paused && !_transfer.automatic && _transfer.packed >= 1u;
    const uint32_t cur_rate = _rate ? _rate : 22050u;
    uint64_t dt = now - _time;
    uint32_t max_frames = ~0u;
    bool ending = false;
    if (single_active) {
        const uint64_t bf = (uint64_t{_transfer.left} * _transfer.packed + _transfer.samples() - 1u) / _transfer.samples();
        const uint64_t end_dt = (bf * kNsPerSecond + cur_rate - 1u) / cur_rate;
        if (dt >= end_dt) dt = end_dt, ending = true;
        if (bf < ~0u) max_frames = static_cast<uint32_t>(bf);
    }
    if (!ending && !sync_dma_now && dt < (64ull * kNsPerSecond) / cur_rate) return;
    const uint32_t rate_for_frames = eff_rate ? eff_rate : cur_rate;
    _mix_rest += dt * rate_for_frames;
    const uint32_t want = static_cast<uint32_t>(_mix_rest / kNsPerSecond);
    _mix_rest %= kNsPerSecond;
    const uint32_t todo = want < max_frames ? want : max_frames;
    int16_t samples[1024 * 2];
    int32_t accum[1024 * 2];
    constexpr uint32_t kMost = sizeof(samples) / sizeof(samples[0]) / 2u;
    uint64_t cur_t = _time;
    const uint64_t step_ns = kNsPerSecond / cur_rate;
    // Cap queued buffer to ~100 ms to avoid unbounded growth if host audio stalls
    constexpr size_t kMaxQueueSamples = 8192u * 2u;
    for (uint32_t left = todo; left;) {
        const uint32_t n = left < kMost ? left : kMost;
        make(samples, n);
        if (mix_spk || mix_direct || mix_gus || mix_cd || mix_opl || mix_midi) {
            for (uint32_t k = 0; k < n * 2u; ++k) accum[k] = samples[k];
            if (mix_spk) _pit->mix_speaker(accum, n, cur_t, step_ns);
            if (mix_gus) _gus->mix(accum, n, cur_rate);
            if (mix_cd) _fw->mix_audio(accum, n, cur_rate);
            if (mix_opl) _opl.mix(accum, n, cur_rate, cur_t, step_ns);
            if (mix_midi) _midi.mix(accum, n, cur_rate);
            if (mix_direct) {
                constexpr int32_t kUnity[2] = {65536, 65536};
                _direct.mix(accum, n, cur_t, static_cast<uint32_t>(step_ns), _gain);
                _covox.mix(accum, n, cur_t, static_cast<uint32_t>(step_ns), kUnity);
            }
            for (uint32_t k = 0; k < n; ++k) {
                for (uint32_t s = 0; s < 2; ++s) {
                    int32_t v = accum[k * 2u + s];
                    if (v > 32767) v = 32767;
                    else if (v < -32768) v = -32768;
                    samples[k * 2u + s] = static_cast<int16_t>(v);
                }
            }
            cur_t += uint64_t{n} * step_ns;
        }
        if (dst.size() < kMaxQueueSamples) {
            dst.insert(dst.end(), samples, samples + size_t{n} * 2u);
        }
        left -= n;
    }
    _time += dt;
    if (single_active && !_transfer.on) {
        _end_grace_until = now + kIrqGrace;
        _last_sound = now;
        return;
    }
    if ((_transfer.on && !_transfer.paused) || mix_spk || mix_direct || mix_gus || mix_cd || mix_opl || mix_midi) _last_sound = now;
    if (now - _last_sound > kPause) _active = false, _level[0] = _level[1] = 0;
}

void Sb16::sync_dma_locked(uint64_t now, bool force) {
    if (_active && _transfer.on && !_transfer.paused) {
        // Coalesce back-to-back DMA count/address reads (e.g. 4x IN 0x03 in drivers polling play position)
        // within 200 us so they observe a consistent position without redundant mixing or worker wakeups.
        if (!force && now <= _time + 200'000ull) return;
        mix_into_buffer_locked(now, _rate ? _rate : 22050u, _pcm_queue, true);
        refresh_atomics_locked();
        constexpr size_t kWakeSamples = 512u * 2u;
        if (_pcm_queue.size() >= kWakeSamples) _wake.signal(1);
    }
}

void Sb16::audio_loop() {
    constexpr uint64_t kCadenceNs = 8'000'000ull; // ~8 ms real-time audio cadence
    std::vector<int16_t> out_buf;
    out_buf.reserve(2048u * 2u);
    for (;;) {
        const uint32_t seen = _wake.count();
        out_buf.clear();
        uint32_t start_rate = 0u;
        bool active = false;
        bool raise_irq = false;
        {
            Guard guard(_audio_mutex);
            if (_worker_quit) break;
            if (!_pcm_queue.empty()) out_buf.swap(_pcm_queue);
            const uint64_t now = now_ns();
            const bool prev_irq = irq_locked() || (_gus && _gus->irq());
            if (_active || (_pit && _pit->speaker_active()) || (_gus && _gus->active()) ||
                (_fw && _fw->audio_active()) || _opl.active() || _midi.active()) {
                const uint32_t base_rate = _rate ? _rate : 22050u;
                mix_into_buffer_locked(now, _out.effective_rate(base_rate), out_buf, false);
            }
            if (_need_start && _rate) {
                start_rate = _rate;
                _need_start = false;
            }
            active = _active;
            refresh_atomics_locked();
            const bool now_irq = irq_locked() || (_gus && _gus->irq());
            raise_irq = now_irq && !prev_irq;
        }
        // Submit PCM stream to snd-srv strictly OUTSIDE _audio_mutex so vCPU never stalls on audio IPC!
        if (start_rate) _out.start(start_rate);
        if (!out_buf.empty()) _out.play(out_buf.data(), static_cast<uint32_t>(out_buf.size() / 2u));
        if (raise_irq && _machine) _machine->wake_vcpu_irq();
        _wake.wait(seen, active ? kCadenceNs : kNever);
    }
}

void Sb16::run(uint64_t now) {
    // Runs on the vCPU thread: ONLY handles guest-visible timer/IRQ ticks and exact DMA block-end boundaries;
    // steady-state OPL/GUS/MIDI/PCM mixing & snd-srv IPC execute on the decoupled audio_loop() worker thread!
    bool wake = false;
    std::vector<int16_t> fallback_pcm;
    uint32_t fallback_start = 0u;
    {
        Guard guard(_audio_mutex);
        _now = now;
        if (_single_irq) {
            _single_irq = false;
            _interrupts |= kSbIrq8;
        }
        _mpu.tick(now);
        if (_gus) _gus->tick(now);
        take_midi();

        bool dma_due = false;
        if (_active && _transfer.on && !_transfer.paused && now > _time) {
            const uint32_t cur_rate = _rate ? _rate : 22050u;
            const uint32_t pack = _transfer.packed ? _transfer.packed : 1u;
            const uint64_t bf = (uint64_t{_transfer.left} * pack + _transfer.samples() - 1u) / _transfer.samples();
            const uint64_t end_dt = (bf * kNsPerSecond + cur_rate - 1u) / cur_rate;
            dma_due = (now - _time) >= end_dt;
        }
        if (dma_due) {
            if (_worker_started) {
                mix_into_buffer_locked(now, _rate ? _rate : 22050u, _pcm_queue, true);
                constexpr size_t kWakeSamples = 512u * 2u;
                wake = _need_start || _pcm_queue.size() >= kWakeSamples;
            } else {
                mix_into_buffer_locked(now, _rate ? _rate : 22050u, fallback_pcm, true);
                if (_need_start && _rate) fallback_start = _rate, _need_start = false;
            }
        } else if (!_worker_started && _active) {
            // Fallback synchronous mode only if worker thread failed to spawn
            mix_into_buffer_locked(now, _rate ? _rate : 22050u, fallback_pcm, false);
            if (_need_start && _rate) fallback_start = _rate, _need_start = false;
        }
        refresh_atomics_locked();
    }
    if (wake) _wake.signal(1);
    if (fallback_start) _out.start(fallback_start);
    if (!fallback_pcm.empty()) _out.play(fallback_pcm.data(), static_cast<uint32_t>(fallback_pcm.size() / 2u));
}

uint64_t Sb16::compute_due_locked() const {
    if (_single_irq) return 0u;
    // Only wake the vCPU for guest-visible IRQs / timers (DMA TC, GUS timers, MPU-401 clock, MIDI-in polling).
    // No artificial 10 ms vCPU wakeup while OPL/GUS/MIDI/PC-speaker run on the decoupled audio worker thread!
    uint64_t at = kNever;
    if (_active && _transfer.on && !_transfer.paused) {
        const uint32_t cur_rate = _rate ? _rate : 22050u;
        const uint64_t frames = uint64_t{_transfer.left} * (_transfer.packed ? _transfer.packed : 1u) / _transfer.samples() + 1u;
        const uint64_t end = _time + frames * kNsPerSecond / cur_rate;
        if (end < at) at = end;
    } else if (_active && _end_grace_until && _end_grace_until < at) {
        at = _end_grace_until;
    }
    if (_midi_reads && _midi.due() < at) at = _midi.due();
    if (_mpu.due() < at) at = _mpu.due();
    if (_gus && _gus->due() < at) at = _gus->due();
    if (!_worker_started && _active) {
        constexpr uint64_t kStep = kNsPerSecond / 100;
        if (_time + kStep < at) at = _time + kStep;
    }
    return at;
}

} // namespace vrtl
