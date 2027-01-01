// vrtl: the ports of an OPL3. Uses real /dev/snd/opl3 when present, else renders in-process via libsndsynth
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "abi/audio.h"
#include "clock.h"
#include "common/vec.h"
#include "hw/opl3.h"

#include <vector>

struct KrnlSynthOps;

namespace vrtl {

inline constexpr char kOplPath[] = "/dev/snd/opl3";

class Opl {
public:
    ~Opl();
    static bool available();

    void io(uint32_t reg, bool in, uint8_t& v, uint64_t now); // reg: 0 to hw::kOplPorts - 1
    void set_level(uint8_t left, uint8_t right, uint64_t now); // 255: full
    void run(uint64_t now) {
        if (now >= _due) flush();
    }
    uint64_t due() const { return _due; } // writes are collected until then
    bool timers_active() const { return _timers[0].start != kNever || _timers[1].start != kNever; }
    bool active() const;
    void mix(int32_t* accum, size_t frames, uint32_t rate, uint64_t t0 = 0, uint64_t step_ns = 0);

private:
    struct Timer {
        uint64_t start = kNever; // stopped
        uint8_t value = 0;
        bool masked = false;
        bool ended(uint64_t now, uint32_t step_us) const { return !masked && start != kNever && now - start >= uint64_t{256u - value} * step_us * 1000u; }
    };
    struct Event {
        uint64_t time = 0;
        uint8_t bank = 0, reg = 0, val = 0;
    };
    uint8_t status(uint64_t now) const;
    void timer_control(uint8_t v, uint64_t now);
    bool ensure_open();
    void push_event(uint64_t time, uint8_t bank, uint8_t reg, uint8_t val);
    void apply_event(const Event& e);
    void send(const abi::OplWrite& w, uint64_t now);
    void flush();

    static constexpr size_t kMost = 512; // writes
    static constexpr uint32_t kEvCap = 4096; // power-of-two timestamped write ring (~500 ms at 8 kHz PCM)
    static constexpr uint64_t kCollectNs = 5'000'000;
    int _fd = -1;
    const KrnlSynthOps* _ops = nullptr;
    void* _synth = nullptr;
    bool _failed = false;
    uint8_t _bank = 0, _reg = 0, _level[2] = {255, 255};
    bool _new_level = false; // has not been sent
    Timer _timers[2];
    usr::Vec<abi::OplWrite> _writes;
    std::vector<Event> _ev_ring;
    uint32_t _ev_head = 0, _ev_count = 0;
    uint64_t _due = kNever;
};

} // namespace vrtl
