// vrtl: the CMOS clock
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "rtc.h"

#include "hw/mc146818.h"
#include "libc/time.h"

namespace vrtl {

using namespace hw;

void Rtc::set_memory(uint64_t ram_bytes) {
    const uint16_t base_kib = ram_bytes >= 640u * 1024u ? 640u : static_cast<uint16_t>(ram_bytes >> 10);
    const uint64_t ext = ram_bytes > 0x100000u ? (ram_bytes - 0x100000u) >> 10 : 0u;
    const uint16_t ext_kib = ext < 0xFC00u ? static_cast<uint16_t>(ext) : 0xFC00u;
    _ram[0x15] = static_cast<uint8_t>(base_kib), _ram[0x16] = static_cast<uint8_t>(base_kib >> 8);
    _ram[0x17] = static_cast<uint8_t>(ext_kib), _ram[0x18] = static_cast<uint8_t>(ext_kib >> 8);
    _ram[0x30] = static_cast<uint8_t>(ext_kib), _ram[0x31] = static_cast<uint8_t>(ext_kib >> 8);
}

void Rtc::schedule(uint64_t now) {
    constexpr uint8_t kPie = 0x40;
    const uint8_t rs = _reg_a & 0x0Fu;
    if (!(_reg_b & kPie) || rs == 0) {
        _next_pie = kNever;
        return;
    }
    const uint32_t shift = rs < 3u ? static_cast<uint32_t>(rs + 7u) : static_cast<uint32_t>(rs); // MC146818A: RS=1->256 Hz (8), RS=2->128 Hz (9), RS=3->8192 Hz .. RS=15->2 Hz
    const uint64_t period_ns = (uint64_t{1} << (shift - 1u)) * 1'000'000'000ull / 32768ull;
    const uint64_t base = now ? now : now_ns();
    _next_pie = period_ns >= kNever - base ? kNever : base + period_ns;
}

bool Rtc::tick(uint64_t now) {
    if (now < _next_pie) return false;
    _reg_c |= 0xC0u; // IRQF | PF
    _irq = true;
    schedule(now);
    return true;
}

void Rtc::io(uint16_t port, bool in, uint8_t& v, uint64_t now) {
    if (port == kCmosIndex) {
        if (in) v = 0xFF;
        else _index = v & 0x7Fu;
        return;
    }
    if (!in) {
        if (_index == kRtcRegA) {
            const uint8_t next = v & 0x7Fu;
            const bool rate_changed = ((_reg_a ^ next) & 0x0Fu) != 0;
            _reg_a = next;
            if (rate_changed) schedule(now);
        } else if (_index == kRtcRegB) {
            const bool pie_changed = ((_reg_b ^ v) & 0x40u) != 0;
            _reg_b = v;
            if (pie_changed) schedule(now);
        } else if (_index != kRtcRegC && _index != kRtcRegD) {
            _ram[_index] = v;
        }
        return;
    }
    switch (_index) {
    case kRtcRegA: v = _reg_a; return;
    case kRtcRegB: v = _reg_b; return;
    case kRtcRegC: v = _reg_c, _reg_c = 0, _irq = false; return;
    case kRtcRegD: v = kRtcDValid; return;
    case kRtcSeconds:
    case kRtcMinutes:
    case kRtcHours:
    case kRtcDay:
    case kRtcMonth:
    case kRtcYear: {
        const time_t sec = time(nullptr);
        tm t{};
        gmtime_r(&sec, &t);
        auto fmt = [&](int n) -> uint8_t {
            if (_reg_b & kRtcBBinary) return static_cast<uint8_t>(n);
            return static_cast<uint8_t>((n / 10) << 4 | (n % 10));
        };
        switch (_index) {
        case kRtcSeconds: v = fmt(t.tm_sec); return;
        case kRtcMinutes: v = fmt(t.tm_min); return;
        case kRtcHours: v = fmt(t.tm_hour); return;
        case kRtcDay: v = fmt(t.tm_mday); return;
        case kRtcMonth: v = fmt(t.tm_mon + 1); return;
        case kRtcYear: v = fmt(t.tm_year % 100); return;
        default: return;
        }
    }
    default: v = _ram[_index]; return;
    }
}

} // namespace vrtl
