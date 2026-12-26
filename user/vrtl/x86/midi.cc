// vrtl: MIDI of the guest, by the sound server of the host, and the MPU-401 in front of it
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "midi.h"

#include "libc/fcntl.h"
#include "libc/string.h"
#include "libc/unistd.h"
#include "snd/synth_plugin.h"

namespace vrtl {

using namespace hw;

namespace {

const void* cached_sf2_bank(const KrnlSynthOps* ops) {
    static bool probed = false;
    static void* bank = nullptr;
    if (!probed) {
        probed = true;
        if (ops && ops->sf2_load) bank = ops->sf2_load(nullptr);
    }
    return bank;
}

} // namespace

MidiPort::~MidiPort() {
    if (_fd >= 0) close(_fd);
    if (_synth && _ops && _ops->midi_destroy) _ops->midi_destroy(_synth);
}

bool MidiPort::active() const { return _synth && _ops && _ops->midi_silent && !_ops->midi_silent(_synth); }

void MidiPort::mix(int32_t* accum, size_t frames, uint32_t rate) {
    if (_synth && _ops && _ops->midi_mix) _ops->midi_mix(_synth, accum, frames, rate);
}

bool MidiPort::open_hw() {
    if (!_hw_tried) {
        _hw_tried = true;
        _fd = ::open(kMidiPath, O_RDWR | O_CLOEXEC);
    }
    return _fd >= 0;
}

bool MidiPort::ensure_out() {
    if (_fd >= 0 || _synth) return true;
    if (_failed) return false;
    if (open_hw()) return true;
    _ops = krnl_load_synth_plugin();
    if (_ops && _ops->midi_create) {
        _synth = _ops->midi_create(0, cached_sf2_bank(_ops));
        if (_synth) return true;
    }
    _failed = true;
    return false;
}

void MidiPort::put(uint8_t byte, uint64_t now) {
    if (!ensure_out()) return;
    if (_synth) {
        if (_ops->midi_write) _ops->midi_write(_synth, byte);
        return;
    }
    if (!_bytes.size()) _due = now + kCollectNs;
    constexpr size_t kMost = 512;
    if (_bytes.size() < kMost) (void)_bytes.append(&byte, 1);
    if (_bytes.size() >= kMost) flush();
}

void MidiPort::flush() {
    const ssize_t n = static_cast<ssize_t>(_bytes.size());
    if (_fd >= 0 && n > 0) _failed = write(_fd, _bytes.data(), static_cast<size_t>(n)) != n;
    _bytes.clear();
    _due = kNever;
}

void MidiPort::poll(uint64_t now) {
    if (!_listens || now < _next_poll) return;
    _next_poll = now + kPollNs;
    if (!open_hw()) return;
    uint8_t bytes[64];
    const ssize_t n = read(_fd, bytes, sizeof(bytes));
    if (n > 0) (void)_in.append(bytes, static_cast<size_t>(n));
}

bool MidiPort::take(uint8_t& byte, uint64_t now) {
    if (!pending(now)) return false;
    byte = *_in.data();
    _in.consume(1);
    return true;
}

// --- MPU-401 ---

void Mpu401::reset_intelligent() {
    _uart = false, _irq = false;
    _playing = false, _recording = false, _clock_to_host = false;
    _midi_thru = true, _conductor = false, _metro = false, _measure_end = false;
    _realtime_affection = false, _active_sensing = false, _send_sysex = false;
    _tempo = 100, _rel_tempo = 0x40, _grad = 0;
    _metro_beats = 12, _metro_measure = 8, _clock_div = 0;
    _active_tracks = 0, _pending_param = 0;
    _send_track = 0, _send_expected = 0, _rec_counter = 0;
    _timebase = 120;
    _send_mode = SendMode::kNone;
    memset(_play_counters, 0, sizeof(_play_counters));
    memset(_running_status, 0, sizeof(_running_status));
    _next_clock = kNever;
}

void Mpu401::queue_out(uint8_t b) {
    constexpr size_t kMaxOut = 256;
    if (_out_q.size() < kMaxOut) (void)_out_q.append(&b, 1);
    if (!_uart) _irq = true;
}

uint8_t Mpu401::midi_data_bytes(uint8_t status) {
    if (status < 0x80u) return 0;
    if (status < 0xC0u) return 2; // Note Off, Note On, Poly Pressure, Control Change
    if (status < 0xE0u) return 1; // Program Change, Channel Pressure
    if (status < 0xF0u) return 2; // Pitch Bend
    if (status == 0xF1u || status == 0xF3u) return 1;
    if (status == 0xF2u) return 2;
    return 0;
}

uint64_t Mpu401::clock_interval_ns() const {
    const uint64_t bpm = _tempo >= 8u ? _tempo : 8u;
    const uint64_t tb = _timebase ? _timebase : 120u;
    // Standard MIDI/MPU clock-to-host is 24 PPQ (scaled by 0xE7 divisor if programmed)
    const uint64_t mult = _clock_div ? uint64_t{_clock_div} : (tb / 24u ? tb / 24u : 1u);
    const uint64_t interval = (60'000'000'000ull * mult) / (bpm * tb);
    return interval >= 500'000ull ? interval : 500'000ull;
}

void Mpu401::tick(uint64_t now) {
    if (_uart) {
        _irq = _port.pending(now);
        return;
    }
    if (!_clock_to_host && !_playing) {
        _next_clock = kNever;
        return;
    }
    const uint64_t step = clock_interval_ns();
    if (_next_clock == kNever) {
        _next_clock = now + step;
        return;
    }
    if (now < _next_clock) return;
    if (now - _next_clock > step * 8u) _next_clock = now + step;
    else _next_clock += step;
    if (_clock_to_host && _out_q.size() < 64u) queue_out(0xFDu); // Clock-to-host
    if (_playing) {
        for (uint8_t t = 0; t < 8u; ++t) {
            if (!(_active_tracks & (1u << t))) continue;
            if (++_play_counters[t] >= 0xF0u) {
                _play_counters[t] = 0;
                if (_out_q.size() < 64u) queue_out(static_cast<uint8_t>(0xF0u + t));
            }
        }
    }
}

void Mpu401::command(uint8_t cmd, uint64_t now) {
    if (cmd == kMpuReset) {
        reset_intelligent();
        _out_q.clear();
        queue_out(kMpuAck);
        return;
    }
    if (_uart) return; // only 0xFF is accepted on command port in UART mode
    if (cmd == kMpuUart) {
        _out_q.clear();
        _uart = true, _irq = false;
        _pending_param = 0, _send_mode = SendMode::kNone, _send_sysex = false;
        _playing = false, _recording = false, _clock_to_host = false, _next_clock = kNever;
        _port.listen();
        (void)_out_q.append(&kMpuAck, 1);
        return;
    }

    // Cancel any incomplete data/parameter write on new command
    _pending_param = 0;
    _send_mode = SendMode::kNone;
    _send_sysex = false;
    _send_expected = 0;

    // Intelligent mode always queues 0xFE ACK first
    queue_out(kMpuAck);

    switch (cmd) {
    // Transport: stop/start/continue play & record/overdub
    case 0x05: _playing = false; break;
    case 0x0A:
        _playing = true;
        memset(_play_counters, 0, sizeof(_play_counters));
        _next_clock = now + clock_interval_ns();
        break;
    case 0x0B:
        _playing = true;
        if (_next_clock == kNever) _next_clock = now + clock_interval_ns();
        break;
    case 0x15: _recording = false; break;
    case 0x22: _recording = true; break;
    case 0x2A:
        _recording = true, _playing = true;
        memset(_play_counters, 0, sizeof(_play_counters));
        _next_clock = now + clock_interval_ns();
        break;

    // 0x30..0x39: all notes off / real-time / clear play counters
    case 0x30:
        for (uint8_t ch = 0; ch < 16u; ++ch) {
            _port.put(static_cast<uint8_t>(0xB0u | ch), now);
            _port.put(0x7Bu, now);
            _port.put(0x00u, now);
        }
        break;
    case 0x32: _realtime_affection = false; break;
    case 0x33: memset(_play_counters, 0, sizeof(_play_counters)); break;
    case 0x34: _clock_to_host = false; break;
    case 0x38: _active_tracks = 0; break;
    case 0x39: _rec_counter = 0; break;

    // 0x80..0x8F: clock / metronome / thru / measure-end / conductor
    case 0x80: case 0x81: case 0x82: break;
    case 0x83: case 0x85: _metro = true; break;
    case 0x84: _metro = false; break;
    case 0x86: case 0x87: break;
    case 0x88: _midi_thru = false; break;
    case 0x89: _midi_thru = true; break;
    case 0x8A: case 0x8B: break;
    case 0x8C: _measure_end = false; break;
    case 0x8D: _measure_end = true; break;
    case 0x8E: _conductor = false; break;
    case 0x8F: _conductor = true; break;

    // 0x90..0x99: real-time affection / clock-to-host / active sensing
    case 0x90: _realtime_affection = false; break;
    case 0x91: _realtime_affection = true; break;
    case 0x92: case 0x93: break;
    case 0x94: _clock_to_host = false; break;
    case 0x95:
        _clock_to_host = true;
        _next_clock = now + clock_interval_ns();
        break;
    case 0x98: _active_sensing = false; break;
    case 0x99: _active_sensing = true; break;

    // 0xA0..0xAF: queries
    case 0xA0: case 0xA1: case 0xA2: case 0xA3:
    case 0xA4: case 0xA5: case 0xA6: case 0xA7:
        queue_out(_play_counters[cmd & 7u]);
        break;
    case 0xAB:
        queue_out(_rec_counter);
        _rec_counter = 0;
        break;
    case 0xAC: queue_out(0x15u); break; // version 1.5
    case 0xAD: queue_out(0x01u); break; // revision 0.1
    case 0xAF: queue_out(_tempo); break;

    case 0xB8: memset(_play_counters, 0, sizeof(_play_counters)); break;
    case 0xB9: _active_tracks = 0; break;

    // 0xC2..0xC8: internal timebase (48..192 ppq)
    case 0xC2: case 0xC3: case 0xC4: case 0xC5:
    case 0xC6: case 0xC7: case 0xC8:
        _timebase = static_cast<uint16_t>((cmd - 0xC0u) * 24u);
        break;

    // 0xD0..0xD7: want to send data on track 0..7
    case 0xD0: case 0xD1: case 0xD2: case 0xD3:
    case 0xD4: case 0xD5: case 0xD6: case 0xD7:
        _send_mode = SendMode::kTrack;
        _send_track = static_cast<uint8_t>(cmd & 7u);
        break;

    // 0xDF: want to send system message
    case 0xDF:
        _send_mode = SendMode::kSystem;
        break;

    // 0xE0..0xEF: parameter commands consuming 1 data byte
    case 0xE0: case 0xE1: case 0xE2: case 0xE4:
    case 0xE6: case 0xE7: case 0xEC: case 0xED:
    case 0xEE: case 0xEF:
        _pending_param = cmd;
        break;

    default: break;
    }
}

void Mpu401::data_write(uint8_t v, uint64_t now) {
    if (_uart) {
        _port.put(v, now);
        return;
    }
    if (_pending_param) {
        switch (_pending_param) {
        case 0xE0: _tempo = v >= 8u ? v : 8u; break;
        case 0xE1: _rel_tempo = v; break;
        case 0xE2: _grad = v; break;
        case 0xE4: _metro_beats = v; break;
        case 0xE6: _metro_measure = v; break;
        case 0xE7: _clock_div = v; break;
        case 0xEC: _active_tracks = v; break;
        default: break;
        }
        _pending_param = 0;
        return;
    }
    if (_send_mode == SendMode::kNone) return;

    if (_send_sysex) {
        _port.put(v, now);
        if (v == 0xF7u) _send_sysex = false, _send_mode = SendMode::kNone;
        else if (v >= 0x80u && v < 0xF8u) _send_sysex = false, _send_mode = SendMode::kNone;
        return;
    }

    if (_send_expected > 0) {
        if (v >= 0xF8u) { // real-time interleaved
            _port.put(v, now);
            return;
        }
        _port.put(v, now);
        if (--_send_expected == 0) _send_mode = SendMode::kNone;
        return;
    }

    // First byte of an immediate MIDI message for 0xD0..0xD7 or 0xDF
    if (v >= 0xF8u) {
        _port.put(v, now);
        _send_mode = SendMode::kNone;
        return;
    }
    if (v == 0xF0u) {
        _port.put(v, now);
        _send_sysex = true;
        return;
    }
    if (v >= 0x80u) {
        if (_send_mode == SendMode::kTrack && v < 0xF0u) _running_status[_send_track] = v;
        _port.put(v, now);
        _send_expected = midi_data_bytes(v);
        if (_send_expected == 0) _send_mode = SendMode::kNone;
        return;
    }
    // Data byte (< 0x80) using running status on track
    if (_send_mode == SendMode::kTrack) {
        const uint8_t rs = _running_status[_send_track];
        if (rs >= 0x80u && rs < 0xF0u) {
            const uint8_t need = midi_data_bytes(rs);
            _port.put(rs, now);
            _port.put(v, now);
            _send_expected = need > 1u ? static_cast<uint8_t>(need - 1u) : 0u;
            if (_send_expected == 0) _send_mode = SendMode::kNone;
            return;
        }
    }
    _send_mode = SendMode::kNone;
}

void Mpu401::io(uint16_t port, bool in, uint8_t& v, uint64_t now) {
    tick(now);
    const bool data = port - kMpuBase == kMpuData;
    if (in && data) {
        if (_out_q.size()) {
            v = *_out_q.data();
            _out_q.consume(1);
            if (!_out_q.size() && !_uart) _irq = false;
        } else if (!_uart || !_port.take(v, now)) {
            v = 0;
        } else {
            _irq = _port.pending(now);
        }
    } else if (in) {
        const bool ready = _out_q.size() != 0 || (_uart && _port.pending(now));
        v = ready ? 0u : kMpuNoInput;
    } else if (data) {
        data_write(v, now);
    } else {
        command(v, now);
    }
}

} // namespace vrtl
