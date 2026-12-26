// vrtl: MIDI of the guest, by the sound server of the host, and the MPU-401 in front of it
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "clock.h"
#include "common/byte_queue.h"
#include "hw/mpu401.h"

struct KrnlSynthOps;

namespace vrtl {

inline constexpr char kMidiPath[] = "/dev/snd/midi";

class MidiPort {
public:
    ~MidiPort();
    void put(uint8_t byte, uint64_t now);
    // What comes in, once the guest listens: only a real port of the host has something
    void listen() { _listens = true; }
    bool pending(uint64_t now) { return poll(now), _in.size() != 0; }
    bool take(uint8_t& byte, uint64_t now);
    void run(uint64_t now) {
        if (now >= _due) flush();
    }
    // Bytes are collected until then, and the host is asked for more
    uint64_t due() const { return _due < _next_poll || !_listens || (_hw_tried && _fd < 0) ? _due : _next_poll; }
    bool active() const;
    void mix(int32_t* accum, size_t frames, uint32_t rate);

private:
    bool open_hw();
    bool ensure_out();
    void flush();
    void poll(uint64_t now);

    static constexpr uint64_t kCollectNs = 2'000'000, kPollNs = 1'000'000;
    int _fd = -1;
    const KrnlSynthOps* _ops = nullptr;
    void* _synth = nullptr;
    bool _hw_tried = false, _failed = false, _listens = false;
    usr::ByteQueue _bytes, _in;
    uint64_t _due = kNever, _next_poll = 0;
};

// Roland MPU-401 MIDI interface: UART mode (0x3F) and Intelligent Mode (reset 0xFF).
class Mpu401 {
public:
    explicit Mpu401(MidiPort& port) : _port(port) {}
    static bool has(uint16_t port) { return port >= hw::kMpuBase && port < hw::kMpuBase + hw::kMpuPorts; }
    void io(uint16_t port, bool in, uint8_t& v, uint64_t now);
    void tick(uint64_t now);
    bool irq() const { return _irq || (!_uart && _out_q.size() != 0); }
    bool irq(uint64_t now) {
        tick(now);
        return _uart ? _port.pending(now) : irq();
    }
    uint64_t due() const { return !_uart && (_clock_to_host || _playing) ? _next_clock : kNever; }
    bool intelligent() const { return !_uart; }

private:
    enum class SendMode : uint8_t { kNone, kTrack, kSystem };

    void reset_intelligent();
    void queue_out(uint8_t b);
    void command(uint8_t cmd, uint64_t now);
    void data_write(uint8_t v, uint64_t now);
    uint64_t clock_interval_ns() const;
    static uint8_t midi_data_bytes(uint8_t status);

    MidiPort& _port;
    usr::ByteQueue _out_q;
    bool _uart = false, _irq = false;
    bool _playing = false, _recording = false, _clock_to_host = false;
    bool _midi_thru = true, _conductor = false, _metro = false, _measure_end = false;
    bool _realtime_affection = false, _active_sensing = false, _send_sysex = false;
    uint8_t _tempo = 100, _rel_tempo = 0x40, _grad = 0;
    uint8_t _metro_beats = 12, _metro_measure = 8, _clock_div = 0;
    uint8_t _active_tracks = 0, _pending_param = 0;
    uint8_t _send_track = 0, _send_expected = 0, _rec_counter = 0;
    uint16_t _timebase = 120;
    SendMode _send_mode = SendMode::kNone;
    uint8_t _play_counters[8] = {};
    uint8_t _running_status[8] = {};
    uint64_t _next_clock = kNever;
};

} // namespace vrtl
