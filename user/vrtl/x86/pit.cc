// vrtl: the 8254 timer with the speaker port
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "pit.h"

#include "hw/i8254.h"

namespace vrtl {

using namespace hw;

constexpr uint64_t kSecond = 1'000'000'000ull;
constexpr uint64_t kMinIrqPeriodNs = 20'000ull; // 50 kHz cap against tiny-divider PIT IRQ0 storm DoS
constexpr uint64_t kPitFpPerNs = 5'124'676ull; // (1193182 << 32) / 1e9; (dt_ns * kPitFpPerNs) >> 16 = 48.16 PIT ticks
constexpr uint8_t kSpkEvCounting = 1u << 0, kSpkEvReload = 1u << 1, kSpkEvCmd = 1u << 2;

static inline uint64_t ns_to_pit_fp(uint64_t ns) {
    if (ns <= (1ull << 40)) return (ns * kPitFpPerNs) >> 16;
    const uint64_t sec = ns / kSecond, rem = ns % kSecond;
    return ((sec * kPitBaseHz) << 16) + ((rem * kPitFpPerNs) >> 16);
}

static inline uint64_t half_period_fp(uint8_t mode, uint32_t reload, bool high) {
    if (!reload) reload = 65536u;
    if (mode == 2) return uint64_t{high ? (reload > 1u ? reload - 1u : 1u) : 1u} << 16;
    const uint32_t ticks = high ? (reload + 1u) / 2u : reload / 2u;
    return uint64_t{ticks ? ticks : 1u} << 16;
}

uint64_t to_ticks(uint64_t ns) {
    constexpr uint32_t kTicksPerNsQ32 = static_cast<uint32_t>(kPitFpPerNs);
    return (ns >> 32) * kTicksPerNsQ32 + (((ns & 0xFFFFFFFFull) * kTicksPerNsQ32) >> 32);
}

uint64_t to_ns(uint64_t ticks) {
    // Q32 ceiling reciprocal of (1e9 / 1193182): matches ceil(ticks * 1e9 / 1193182) with zero 64-bit divisions.
    constexpr uint64_t kNsPerTickQ32 = ((kSecond << 32) + kPitBaseHz - 1u) / kPitBaseHz;
    constexpr uint32_t kHi = static_cast<uint32_t>(kNsPerTickQ32 >> 32);
    constexpr uint32_t kLo = static_cast<uint32_t>(kNsPerTickQ32);
    const uint64_t t_lo = ticks & 0xFFFFFFFFull;
    const uint64_t t_hi = ticks >> 32;
    return ticks * kHi + t_hi * kLo + ((t_lo * kLo + 0xFFFFFFFFull) >> 32);
}

static inline uint32_t mod_reload(uint64_t t, uint32_t r) {
    if (r == 65536u) return static_cast<uint32_t>(t) & 0xFFFFu;
    if (__builtin_expect(t <= 0xFFFFFFFFull, 1)) return static_cast<uint32_t>(t) % r;
    const uint32_t hi_mod = static_cast<uint32_t>(t >> 32) % r;
    uint32_t base_mod = (0xFFFFFFFFu % r) + 1u;
    if (base_mod == r) base_mod = 0u;
    const uint32_t lo_mod = static_cast<uint32_t>(t) % r;
    uint32_t res = (hi_mod * base_mod) % r + lo_mod;
    if (res >= r) res -= r;
    return res;
}

uint64_t Pit::Channel::ticks(uint64_t now) const { return gate ? (now > start ? to_ticks(now - start) : 0u) : start; }

uint16_t Pit::Channel::count(uint64_t now) const {
    if (!counting) return held;
    const uint32_t r = reload ? reload : 65536u;
    const uint64_t t = ticks(now);
    if (mode == 2) return static_cast<uint16_t>(r - mod_reload(t, r));
    if (mode == 3) {
        uint32_t m = mod_reload(t, r);
        m += m;
        if (m >= r) m -= r;
        return static_cast<uint16_t>(r - m);
    }
    return static_cast<uint16_t>(r - t);
}

bool Pit::Channel::out(uint64_t now) const {
    if (!counting) return mode != 0;
    const uint32_t r = reload ? reload : 65536u;
    const uint64_t t = ticks(now);
    if (mode == 2) return mod_reload(t, r) != r - 1u;
    if (mode == 3) return mod_reload(t, r) < (r + 1u) / 2u;
    return t >= r;
}

void Pit::Channel::load(uint32_t value, uint64_t now) {
    reload = value ? value : 65536u;
    counting = true;
    start = gate ? now : 0;
    if (!gate) {
        due = kNever;
        return;
    }
    uint64_t delta = to_ns(reload);
    if ((mode == 2 || mode == 3) && delta < kMinIrqPeriodNs) delta = kMinIrqPeriodNs;
    due = delta >= kNever - now ? kNever : now + delta;
}

void Pit::Channel::set_gate(bool on, uint64_t now) {
    if (on == gate) return;
    const uint64_t done = ticks(now);
    gate = on;
    const bool restart = mode != 0 && mode != 4; // these go on where the gate has stopped them
    const uint64_t back = restart ? 0 : to_ns(done);
    start = on ? (now > back ? now - back : 0u) : done;
}

uint8_t Pit::Channel::read(uint64_t now) {
    const uint16_t v = latched ? latch : count(now);
    const bool high = access == 2 || (access == 3 && high_next);
    if (access == 3) high_next = !high_next;
    if (access != 3 || high) latched = false;
    return static_cast<uint8_t>(high ? v >> 8 : v);
}

bool Pit::Channel::write(uint8_t v, uint64_t now) {
    if (access == 1) { load(v, now); return true; }
    if (access == 2) { load(static_cast<uint32_t>(v) << 8, now); return true; }
    if (!high_next) {
        low = v;
        high_next = true;
        return false;
    }
    load(static_cast<uint32_t>(v) << 8 | low, now);
    high_next = false;
    return true;
}

void Pit::push_speaker_event(uint64_t now, uint8_t extra_flags) {
    if (_spk_ring.empty()) _spk_ring.resize(kSpkCap);
    const Channel& c2 = _channels[2];
    const SpeakerEvent ev{
        now,
        c2.reload,
        static_cast<uint8_t>(_port61 & (kPort61Gate2 | kPort61Speaker)),
        c2.mode,
        static_cast<uint8_t>((c2.counting ? kSpkEvCounting : 0u) | extra_flags),
    };
    if (_spk_count == kSpkCap) {
        apply_speaker_event(_spk_ring[_spk_head]);
        _spk_head = (_spk_head + 1u) & (kSpkCap - 1u);
        --_spk_count;
    }
    _spk_ring[(_spk_head + _spk_count) & (kSpkCap - 1u)] = ev;
    ++_spk_count;
}

void Pit::apply_speaker_event(const SpeakerEvent& e) {
    const bool gate_was = (_spk.port61 & kPort61Gate2) != 0;
    const bool gate_now = (e.port61 & kPort61Gate2) != 0;
    _spk.port61 = e.port61;
    _spk.mode = e.mode;
    _spk.counting = (e.flags & kSpkEvCounting) != 0;
    if (e.flags & kSpkEvCmd) {
        _spk.out = e.mode != 0;
        _spk.cur_reload = 0;
        _spk.next_reload = 0;
        _spk.rem_fp = 0;
        return;
    }
    if (e.flags & kSpkEvReload) {
        _spk.next_reload = e.reload;
        if (e.mode == 0) {
            _spk.out = false;
            _spk.cur_reload = e.reload;
            _spk.rem_fp = uint64_t{e.reload ? e.reload : 65536u} << 16;
        } else if (_spk.cur_reload <= 2u || _spk.rem_fp == 0) {
            _spk.cur_reload = e.reload;
            _spk.out = true;
            _spk.rem_fp = half_period_fp(e.mode, e.reload, true);
        }
    }
    if (!gate_was && gate_now && _spk.counting) {
        if (!_spk.next_reload) _spk.next_reload = e.reload;
        if (_spk.mode == 0) {
            _spk.out = false;
            _spk.cur_reload = _spk.next_reload;
            _spk.rem_fp = uint64_t{_spk.cur_reload ? _spk.cur_reload : 65536u} << 16;
        } else if (_spk.next_reload) {
            _spk.cur_reload = _spk.next_reload;
            _spk.out = true;
            _spk.rem_fp = half_period_fp(_spk.mode, _spk.cur_reload, true);
        }
    } else if (!_spk.cur_reload && _spk.counting && e.reload) {
        _spk.cur_reload = _spk.next_reload = e.reload;
        _spk.out = e.mode != 0;
        _spk.rem_fp = e.mode == 0 ? (uint64_t{e.reload} << 16) : half_period_fp(e.mode, e.reload, _spk.out);
    }
}

bool Pit::io(uint16_t port, bool in, uint8_t& v, uint64_t now) {
    if (port == kPort61) {
        if (in) {
            // Q32 reciprocal of 1875 for (now >> 3) / 1875 = now / 15000: works for all 64-bit now with zero 64-bit division.
            const uint64_t x = now >> 3;
            constexpr uint32_t kRcp1875Q32 = 2'290'649u;
            const uint64_t q = (x >> 32) * kRcp1875Q32 + (((x & 0xFFFFFFFFull) * kRcp1875Q32) >> 32);
            const bool refresh = (q & 1u) != 0;
            v = static_cast<uint8_t>((_port61 & (kPort61Gate2 | kPort61Speaker)) | (refresh ? kPort61Refresh : 0u) | (_channels[2].out(now) ? kPort61Out2 : 0u));
        } else {
            const uint8_t changed = static_cast<uint8_t>((_port61 ^ v) & (kPort61Gate2 | kPort61Speaker));
            _port61 = v;
            _channels[2].set_gate(v & kPort61Gate2, now);
            if (changed) {
                if (v & kPort61Speaker) _spk_ever_on = true;
                if (_spk_ever_on) push_speaker_event(now, 0);
                _speaker_touched = true;
            }
        }
        return true;
    }
    if (port < kPitCh0 || port > kPitCmd) return false;
    if (port != kPitCmd) {
        Channel& c = _channels[port - kPitCh0];
        if (in) v = c.read(now);
        else {
            const bool loaded = c.write(v, now);
            if (port == kPitCh0 + 2u && loaded) {
                if (_spk_ever_on) push_speaker_event(now, kSpkEvReload);
                if (_port61 & kPort61Speaker) _speaker_touched = true;
            }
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
    const uint32_t ch = v >> 6;
    Channel& c = _channels[ch];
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
    if (ch == 2u && _spk_ever_on) push_speaker_event(now, kSpkEvCmd);
    return true;
}

bool Pit::irq_due(uint64_t now) {
    Channel& c = _channels[0];
    if (now < c.due) return false;
    if (c.mode != 2 && c.mode != 3) {
        c.due = kNever;
        return true;
    }
    if (!c.reload) {
        c.due = kNever;
        return false;
    }
    // Match the rounded-up deadlines from to_ns(). The fixed-point counter
    // approximation can lag by several ticks and schedule the same IRQ twice.
    const uint64_t ns = now > c.start ? now - c.start : 0;
    const uint64_t elapsed = ns / kSecond * kPitBaseHz + ns % kSecond * kPitBaseHz / kSecond;
    const uint32_t r = c.reload;
    uint64_t periods = 0;
    if (r == 65536u) {
        periods = elapsed >> 16;
    } else if (__builtin_expect(elapsed < 0xFFFFFFFFull, 1)) {
        periods = static_cast<uint32_t>(elapsed) / r;
    } else {
        periods = elapsed / r;
    }
    uint64_t next_ticks = (periods + 1u) * r;
    if (elapsed >= 0x40000000ull && periods > 0u) {
        // Rebase c.start well before 32-bit tick wrap (~15 min) so count()/out()/irq_due() stay on the 32-bit fast path.
        const uint64_t adv_ns = to_ns(periods * r);
        if (adv_ns < kNever - c.start) {
            c.start += adv_ns;
            next_ticks = r;
        }
    }
    const uint64_t next_delta = to_ns(next_ticks);
    uint64_t next_due = next_delta >= kNever - c.start ? kNever : c.start + next_delta;
    const uint64_t floor_due = kMinIrqPeriodNs >= kNever - now ? kNever : now + kMinIrqPeriodNs;
    if (next_due < floor_due) next_due = floor_due;
    c.due = next_due;
    return true;
}

bool Pit::speaker_on() const { return (_port61 & kPort61Speaker) != 0; }

int32_t Pit::speaker_sample(uint64_t now) const {
    if (!(_port61 & kPort61Speaker)) return 0;
    if (!(_port61 & kPort61Gate2)) return 6144; // direct port 61h PWM pulse high
    return _channels[2].out(now) ? 6144 : -6144;
}

void Pit::mix_speaker(int32_t* stereo_accum, size_t frames, uint64_t t0, uint64_t step_ns) {
    if (!frames || !step_ns) return;
    const uint64_t sample_fp = ns_to_pit_fp(step_ns);
    if (!sample_fp) return;
    // Precompute fixed-point scale so sample = (acc_fp * gain_mul) >> 16 with zero divisions in the loop.
    const uint64_t gain_mul = (6144ull << 16) / sample_fp;

    auto advance = [&](uint64_t dt_ns, int64_t& acc_fp) {
        if (!dt_ns) return;
        const uint64_t dt_fp = ns_to_pit_fp(dt_ns);
        if (!dt_fp) return;
        const bool spk_en = (_spk.port61 & kPort61Speaker) != 0;
        const bool gate = (_spk.port61 & kPort61Gate2) != 0;
        if (!gate) {
            if (spk_en) acc_fp += static_cast<int64_t>(dt_fp);
            return;
        }
        if (!_spk.counting || (!_spk.cur_reload && !_spk.next_reload)) {
            if (spk_en) acc_fp += _spk.out ? static_cast<int64_t>(dt_fp) : -static_cast<int64_t>(dt_fp);
            return;
        }
        if (_spk.mode == 0) { // Mode 0 one-shot PWM (RealSound / digital audio)
            const uint64_t low_fp = dt_fp < _spk.rem_fp ? dt_fp : _spk.rem_fp;
            _spk.rem_fp -= low_fp;
            if (_spk.rem_fp == 0) _spk.out = true;
            const uint64_t high_fp = dt_fp - low_fp;
            if (spk_en) acc_fp += static_cast<int64_t>(high_fp) - static_cast<int64_t>(low_fp);
            return;
        }
        // Mode 3 (square wave) / Mode 2 (rate generator): phase-continuous reload at cycle boundaries.
        if (_spk.cur_reload <= 2u && _spk.next_reload <= 2u) return; // ultrasonic mute (e.g. reload=1 in SCUMM)
        uint64_t rem = dt_fp;
        for (int it = 0; rem > 0 && it < 64; ++it) {
            if (_spk.rem_fp == 0) {
                if (_spk.next_reload) _spk.cur_reload = _spk.next_reload;
                if (_spk.cur_reload <= 2u) break;
                _spk.out = !_spk.out;
                _spk.rem_fp = half_period_fp(_spk.mode, _spk.cur_reload, _spk.out);
            }
            const uint64_t take = rem < _spk.rem_fp ? rem : _spk.rem_fp;
            if (spk_en) acc_fp += _spk.out ? static_cast<int64_t>(take) : -static_cast<int64_t>(take);
            _spk.rem_fp -= take;
            rem -= take;
            if (_spk.rem_fp == 0) {
                if (_spk.next_reload) _spk.cur_reload = _spk.next_reload;
                if (_spk.cur_reload <= 2u) break;
                _spk.out = !_spk.out;
                _spk.rem_fp = half_period_fp(_spk.mode, _spk.cur_reload, _spk.out);
            }
        }
    };

    while (_spk_count && _spk_ring[_spk_head].time <= t0) {
        apply_speaker_event(_spk_ring[_spk_head]);
        _spk_head = (_spk_head + 1u) & (kSpkCap - 1u);
        --_spk_count;
    }
    uint64_t s0 = t0;
    for (size_t f = 0; f < frames; ++f, s0 += step_ns) {
        const uint64_t s1 = s0 + step_ns;
        uint64_t cur = s0;
        int64_t acc_fp = 0;
        while (_spk_count && _spk_ring[_spk_head].time < s1) {
            const SpeakerEvent& ev = _spk_ring[_spk_head];
            if (ev.time > cur) {
                advance(ev.time - cur, acc_fp);
                cur = ev.time;
            }
            apply_speaker_event(ev);
            _spk_head = (_spk_head + 1u) & (kSpkCap - 1u);
            --_spk_count;
        }
        if (s1 > cur) advance(s1 - cur, acc_fp);
        if (acc_fp) {
            const int32_t sample = static_cast<int32_t>((acc_fp * static_cast<int64_t>(gain_mul)) >> 16);
            stereo_accum[f * 2u] += sample;
            stereo_accum[f * 2u + 1u] += sample;
        }
    }
}

} // namespace vrtl
