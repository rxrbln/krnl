// vrtl: the 8254 timer with the speaker port
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "pit.h"

#include "hw/i8254.h"

namespace vrtl {

using namespace hw;

constexpr uint64_t kSecond = 1'000'000'000ull;
uint64_t to_ticks(uint64_t ns) { return ns / kSecond * kPitBaseHz + ns % kSecond * kPitBaseHz / kSecond; }
uint64_t to_ns(uint64_t ticks) { return ticks / kPitBaseHz * kSecond + (ticks % kPitBaseHz * kSecond + kPitBaseHz - 1u) / kPitBaseHz; }

uint64_t Pit::Channel::ticks(uint64_t now) const { return gate ? to_ticks(now - start) : start; }

uint16_t Pit::Channel::count(uint64_t now) const {
    if (!counting) return held;
    const uint64_t t = ticks(now);
    if (mode == 2) return static_cast<uint16_t>(reload - t % reload);
    if (mode == 3) return static_cast<uint16_t>(reload - 2u * t % reload);
    return static_cast<uint16_t>(reload - t);
}

bool Pit::Channel::out(uint64_t now) const {
    if (!counting) return mode != 0;
    const uint64_t t = ticks(now);
    if (mode == 2) return t % reload != reload - 1u;
    if (mode == 3) return t % reload < (reload + 1u) / 2u;
    return t >= reload;
}

void Pit::Channel::load(uint32_t value, uint64_t now) {
    reload = value ? value : 65536u;
    counting = true;
    start = gate ? now : 0;
    due = gate ? now + to_ns(reload) : kNever;
}

void Pit::Channel::set_gate(bool on, uint64_t now) {
    if (on == gate) return;
    const uint64_t done = ticks(now);
    gate = on;
    const bool restart = mode != 0 && mode != 4; // these go on where the gate has stopped them
    start = on ? now - (restart ? 0 : to_ns(done)) : done;
}

uint8_t Pit::Channel::read(uint64_t now) {
    const uint16_t v = latched ? latch : count(now);
    const bool high = access == 2 || (access == 3 && high_next);
    if (access == 3) high_next = !high_next;
    if (access != 3 || high) latched = false;
    return static_cast<uint8_t>(high ? v >> 8 : v);
}

void Pit::Channel::write(uint8_t v, uint64_t now) {
    if (access == 1) return load(v, now);
    if (access == 2) return load(static_cast<uint32_t>(v) << 8, now);
    if (!high_next) low = v;
    else load(static_cast<uint32_t>(v) << 8 | low, now);
    high_next = !high_next;
}

bool Pit::io(uint16_t port, bool in, uint8_t& v, uint64_t now) {
    if (port == kPort61) {
        if (in) {
            const bool refresh = now / 15'000u % 2u;
            v = static_cast<uint8_t>((_port61 & (kPort61Gate2 | kPort61Speaker)) | (refresh ? kPort61Refresh : 0u) | (_channels[2].out(now) ? kPort61Out2 : 0u));
        } else {
            if ((_port61 ^ v) & (kPort61Gate2 | kPort61Speaker)) _speaker_touched = true;
            _port61 = v;
            _channels[2].set_gate(v & kPort61Gate2, now);
        }
        return true;
    }
    if (port < kPitCh0 || port > kPitCmd) return false;
    if (port != kPitCmd) {
        Channel& c = _channels[port - kPitCh0];
        if (in) v = c.read(now);
        else {
            c.write(v, now);
            if (port == kPitCh0 + 2u && (_port61 & kPort61Speaker)) _speaker_touched = true;
        }
        return true;
    }
    if (in) {
        v = 0xFF;
        return true;
    }
    if ((v & kPitReadBack) == kPitReadBack) {
        for (uint32_t i = 0; i < 3; ++i) {
            Channel& c = _channels[i];
            if ((v & (2u << i)) && !(v & 0x20u) && !c.latched) c.latch = c.count(now), c.latched = true;
        }
        return true;
    }
    Channel& c = _channels[v >> 6];
    if ((v & kPitLowHigh) == kPitLatch) {
        if (!c.latched) c.latch = c.count(now), c.latched = true;
        return true;
    }
    c.held = c.count(now);
    c.access = (v >> 4) & 3u;
    c.mode = (v >> 1) & 7u;
    if (c.mode > 5) c.mode &= 3u;
    c.counting = c.high_next = c.latched = false;
    c.due = kNever;
    return true;
}

bool Pit::irq_due(uint64_t now) {
    Channel& c = _channels[0];
    if (now < c.due) return false;
    if (c.mode != 2 && c.mode != 3) {
        c.due = kNever;
        return true;
    }
    const uint64_t periods = (to_ticks(now - c.start) + 1u) / c.reload; // missed ones are lost, as with interrupts off
    c.due = c.start + to_ns((periods + 1u) * c.reload);
    return true;
}

bool Pit::speaker_on() const { return (_port61 & kPort61Speaker) != 0; }

int32_t Pit::speaker_sample(uint64_t now) const {
    if (!(_port61 & kPort61Speaker)) return 0;
    if (!(_port61 & kPort61Gate2)) return 6144; // direct port 61h PWM pulse high
    return _channels[2].out(now) ? 6144 : -6144;
}

} // namespace vrtl
