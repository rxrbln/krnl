// vrtl: the local APIC of a vCPU (Intel SDM 3A, chapter 12)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "lapic.h"

#include "hw/x86_regs.h"
#include "libc/string.h"
#include "machine.h"

namespace vrtl {

using namespace hw;

// The timer counts nanoseconds.
constexpr uint32_t kVersion = 0x14, kLvtTimer = 0, kLvtLint0 = 2;

// INIT leaves its mode and what follows from the ID.
void Lapic::reset() {
    for (uint32_t i = 0; i < kWords; ++i) {
        __atomic_store_n(&_irr[i], 0u, __ATOMIC_RELAXED);
        __atomic_store_n(&_tmr[i], 0u, __ATOMIC_RELAXED);
        _isr[i] = 0u;
    }
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
    _tpr = _esr = _esr_pending = _icr_high = _icr_low = _initial = _divide = 0;
    _svr = 0xFF, _dfr = ~0u;
    for (uint32_t& v : _lvts) v = kApicLvtMasked;
    if (_id == 0) _lvts[kLvtLint0] = kApicExtInt << kApicModeShift; // as a BIOS leaves it
    _due = kNever, _tsc_deadline = 0;
    set_mode(_base);
}

void Lapic::set_mode(uint64_t v) {
    __atomic_store_n(&_base, static_cast<uint32_t>(v & (kApicBaseEnable | kApicBaseX2)) | kLapicBase | (_id == 0 ? static_cast<uint32_t>(kApicBaseBsp) : 0u), __ATOMIC_RELAXED);
    __atomic_store_n(&_ldr, x2() ? _id >> 4 << 16 | 1u << (_id & 15u) : 0u, __ATOMIC_RELAXED);
}

int32_t Lapic::highest_atomic(const uint32_t (&bits)[kWords]) {
    uint32_t any = 0;
    for (uint32_t i = 0; i < kWords; ++i) any |= __atomic_load_n(&bits[i], __ATOMIC_RELAXED);
    if (__builtin_expect(any == 0, 1)) return -1;
    __atomic_thread_fence(__ATOMIC_ACQUIRE);
    for (int32_t i = kWords; i-- > 0;)
        if (const uint32_t w = __atomic_load_n(&bits[i], __ATOMIC_RELAXED)) return i * 32 + 31 - __builtin_clz(w);
    return -1;
}

int32_t Lapic::highest_local(const uint32_t (&bits)[kWords]) {
    for (int32_t i = kWords; i-- > 0;)
        if (const uint32_t w = bits[i]) return i * 32 + 31 - __builtin_clz(w);
    return -1;
}

bool Lapic::raise(uint32_t vector, bool level) {
    if (vector < 16u || vector >= 256u) {
        __atomic_or_fetch(&_esr_pending, 1u << 6, __ATOMIC_RELAXED); // receive illegal vector
        return false;
    }
    const uint32_t bit = 1u << (vector % 32u);
    level ? __atomic_or_fetch(&_tmr[vector / 32u], bit, __ATOMIC_RELEASE) : __atomic_and_fetch(&_tmr[vector / 32u], ~bit, __ATOMIC_RELEASE);
    return !(__atomic_fetch_or(&_irr[vector / 32u], bit, __ATOMIC_ACQ_REL) & bit);
}

bool Lapic::accepts(uint32_t dest, bool logical) const {
    const bool is_x2 = x2();
    const uint32_t ldr = __atomic_load_n(&_ldr, __ATOMIC_RELAXED);
    if (!logical) return dest == _id || dest == (is_x2 ? ~0u : 0xFFu);
    if (is_x2) return dest == ~0u || (dest >> 16 == ldr >> 16 && (dest & ldr & 0xFFFFu));
    const bool flat = __atomic_load_n(&_dfr, __ATOMIC_RELAXED) >> 28 == 15u;
    return flat ? (ldr >> 24 & dest) != 0 : (dest >> 4 == ldr >> 28 || dest >> 4 == 15u) && (dest & ldr >> 24 & 15u);
}

uint32_t Lapic::priority() const {
    const int32_t serving = highest_local(_isr);
    const uint32_t in_service = serving < 0 ? 0u : static_cast<uint32_t>(serving) & 0xF0u;
    return (_tpr & 0xF0u) >= in_service ? _tpr : in_service;
}

int32_t Lapic::pending() const {
    const int32_t vector = enabled() ? highest_atomic(_irr) : -1;
    return vector >= 0 && static_cast<uint32_t>(vector) >> 4 > priority() >> 4 ? vector : -1;
}

void Lapic::ack(uint32_t vector) {
    if (vector < 16u || vector >= 256u) return;
    __atomic_and_fetch(&_irr[vector / 32u], ~(1u << (vector % 32u)), __ATOMIC_ACQ_REL);
    _isr[vector / 32u] |= 1u << (vector % 32u);
}

bool Lapic::takes_pic() const {
    if (!(_base & kApicBaseEnable)) return true;
    const uint32_t lint0 = _lvts[kLvtLint0];
    return !(lint0 & kApicLvtMasked) && (lint0 & kApicModeMask) == kApicExtInt << kApicModeShift;
}

void Lapic::eoi() {
    const int32_t vector = highest_local(_isr);
    if (vector < 0) return;
    const uint32_t word = static_cast<uint32_t>(vector) / 32u, bit = 1u << (vector % 32);
    _isr[word] &= ~bit;
    if (__atomic_load_n(&_tmr[word], __ATOMIC_ACQUIRE) & bit) _machine.end_of_interrupt(static_cast<uint32_t>(vector));
}

void Lapic::command(uint64_t icr) {
    const uint32_t low = static_cast<uint32_t>(icr), dest = static_cast<uint32_t>(icr >> 32), mode = (low & kApicModeMask) >> kApicModeShift;
    if (mode == kApicInit && (low & kApicLevel) && !(low & kApicAssert)) return; // INIT de-assert
    if ((mode == kApicFixed || mode == kApicLowest) && (low & 0xFFu) < 16u) {
        __atomic_or_fetch(&_esr_pending, 1u << 5, __ATOMIC_RELAXED); // send illegal vector
        return;
    }
    const Interrupt i{.dest = dest, .vector = low & 0xFFu, .mode = static_cast<ApicMode>(mode), .logical = (low & kApicLogical) != 0, .level = false};
    _machine.interrupt(i, low >> kApicShorthandShift & 3u, _id);
}

uint32_t* Lapic::lvt(uint32_t reg) {
    constexpr uint32_t kRegs[kLvts] = {kApicLvtTimer, kApicLvtPerf, kApicLvtLint0, kApicLvtLint1, kApicLvtError, kApicLvtThermal};
    for (uint32_t i = 0; i < kLvts; ++i)
        if (kRegs[i] == reg) return &_lvts[i];
    return nullptr;
}

uint32_t Lapic::divisor() const { return 1u << (((_divide & 3u) | (_divide >> 1 & 4u)) + 1u & 7u); }

void Lapic::start_timer(uint64_t now) {
    if (tsc_deadline_mode()) return;
    if (!_initial) {
        _due = kNever;
        return;
    }
    uint64_t period = static_cast<uint64_t>(_initial) * divisor();
    if (((_lvts[kLvtTimer] >> 17) & 3u) == 1u && period < kMinPeriodicNs) period = kMinPeriodicNs;
    _due = period >= kNever - now ? kNever : now + period;
}

void Lapic::tick(uint64_t now) {
    if (now < _due) return;
    if (tsc_deadline_mode() && _tsc_deadline != 0) {
        const uint64_t tsc = rdtsc();
        if (tsc < _tsc_deadline) {
            const uint64_t left = _tsc_deadline - tsc;
            const uint64_t khz = _tsc_khz ? _tsc_khz : 1u, room = kNever - now;
            const uint64_t q = left / khz, r = left % khz;
            if (q > room / 1'000'000u) {
                _due = kNever;
            } else {
                const uint64_t hi = q * 1'000'000u, lo = r * 1'000'000u / khz;
                const uint64_t delta = lo >= room - hi ? room : hi + lo;
                _due = delta == 0 ? (now < kNever ? now + 1u : kNever) : (delta >= room ? kNever : now + delta);
            }
            return;
        }
    }
    const uint32_t timer = _lvts[kLvtTimer];
    if (!(timer & kApicLvtMasked)) raise(timer & 0xFFu, false);
    _tsc_deadline = 0;
    uint64_t period = static_cast<uint64_t>(_initial) * divisor();
    if (((timer >> 17) & 3u) == 1u && period) {
        if (period < kMinPeriodicNs) period = kMinPeriodicNs;
        const uint64_t steps = (now - _due) / period + 1u;
        const uint64_t advance = steps > (kNever - _due) / period ? kNever - _due : steps * period;
        _due = advance >= kNever - _due ? kNever : _due + advance;
    } else {
        _due = kNever;
    }
}

uint32_t Lapic::read(uint32_t reg) const {
    if (reg >= kApicIsr && reg < kApicIsr + kWords * 16u) return _isr[(reg - kApicIsr) / 16u];
    if (reg >= kApicTmr && reg < kApicTmr + kWords * 16u) return __atomic_load_n(&_tmr[(reg - kApicTmr) / 16u], __ATOMIC_ACQUIRE);
    if (reg >= kApicIrr && reg < kApicIrr + kWords * 16u) return __atomic_load_n(&_irr[(reg - kApicIrr) / 16u], __ATOMIC_ACQUIRE);
    switch (reg) {
    case kApicId: return x2() ? _id : _id << 24;
    case kApicVersion: return kVersion | (kLvts - 1u) << 16;
    case kApicTpr: return _tpr;
    case kApicPpr: return priority();
    case kApicLdr: return _ldr;
    case kApicDfr: return _dfr;
    case kApicSvr: return _svr;
    case kApicEsr: return _esr;
    case kApicIcrLow: return _icr_low;
    case kApicIcrHigh: return _icr_high;
    case kApicTimerInit: return _initial;
    case kApicTimerDiv: return _divide;
    case kApicTimerCount: {
        if (_due == kNever || tsc_deadline_mode()) return 0;
        const uint64_t now = now_ns();
        if (_due <= now) return 0;
        const uint64_t cnt = (_due - now) / divisor();
        return cnt > 0xFFFFFFFFull ? 0xFFFFFFFFu : static_cast<uint32_t>(cnt);
    }
    default: {
        const uint32_t* v = const_cast<Lapic*>(this)->lvt(reg);
        return v ? *v : 0;
    }
    }
}

void Lapic::write(uint32_t reg, uint32_t v) {
    switch (reg) {
    case kApicTpr: _tpr = v & 0xFFu; break;
    case kApicEoi: eoi(); break;
    case kApicLdr:
        if (!x2()) __atomic_store_n(&_ldr, v & 0xFF000000u, __ATOMIC_RELAXED);
        break;
    case kApicDfr: __atomic_store_n(&_dfr, v | 0x0FFFFFFFu, __ATOMIC_RELAXED); break;
    case kApicSvr:
        if ((_svr & kApicSvrEnable) && !(v & kApicSvrEnable))
            for (uint32_t& l : _lvts) l |= kApicLvtMasked;
        _svr = v & 0x1FFu;
        break;
    case kApicEsr:
        _esr = __atomic_exchange_n(&_esr_pending, 0u, __ATOMIC_RELAXED);
        break;
    case kApicIcrHigh: _icr_high = v; break;
    case kApicIcrLow:
        _icr_low = v & ~kApicPending;
        command(static_cast<uint64_t>(x2() ? _icr_high : _icr_high >> 24) << 32 | v);
        break;
    case kApicTimerInit:
        _initial = v;
        start_timer(now_ns());
        break;
    case kApicTimerDiv: _divide = v & 0xBu; break;
    case kApicSelfIpi:
        if (x2()) raise(v & 0xFFu, false);
        break;
    default:
        if (uint32_t* entry = lvt(reg)) {
            if (entry == &_lvts[kLvtTimer] && (tsc_deadline_mode() != (((v >> 17) & 3u) == 2u))) _due = kNever, _tsc_deadline = 0;
            *entry = v & 0x7FFFFu & ~kApicPending;
        }
        break;
    }
}

bool Lapic::msr(uint32_t index, bool read, uint64_t& v) {
    if (index == kMsrApicBase) {
        if (read) {
            v = _base;
            return true;
        }
        if ((v & 0x2FFu) != 0 || (v >> 52) != 0) return false; // reserved bits
        if ((v & kApicBaseX2) && !(v & kApicBaseEnable)) return false; // illegal EXTD=1, EN=0
        if (x2() && (v & kApicBaseEnable) && !(v & kApicBaseX2)) return false; // cannot switch x2APIC -> xAPIC directly
        set_mode(v);
        return true;
    }
    if (index == kMsrTscDeadline) {
        if (read) {
            v = _tsc_deadline;
            return true;
        }
        if (!tsc_deadline_mode()) return true;
        _tsc_deadline = v;
        if (v == 0) {
            _due = kNever;
            return true;
        }
        const uint64_t now = now_ns(), tsc = rdtsc(), left = v > tsc ? v - tsc : 0;
        const uint64_t khz = _tsc_khz ? _tsc_khz : 1u, room = kNever - now;
        const uint64_t q = left / khz, r = left % khz;
        if (q > room / 1'000'000u) _due = kNever;
        else {
            const uint64_t hi = q * 1'000'000u, lo = r * 1'000'000u / khz;
            _due = lo >= room - hi ? kNever : now + hi + lo;
        }
        return true;
    }
    if (!x2() || index < kMsrX2Apic || index >= kMsrX2ApicEnd) return false;
    const uint32_t reg = (index - kMsrX2Apic) * 16u;
    if (reg == kApicIcrHigh || reg == kApicDfr) return false;
    if (read) {
        if (reg == kApicEoi || reg == kApicSelfIpi) return false; // write-only in x2APIC
        v = this->read(reg);
        if (reg == kApicIcrLow) v |= static_cast<uint64_t>(_icr_high) << 32;
        return true;
    }
    if (reg == kApicId || reg == kApicVersion || reg == kApicPpr || reg == kApicLdr || reg == kApicTimerCount ||
        (reg >= kApicIsr && reg < kApicIrr + kWords * 16u))
        return false; // read-only in x2APIC
    if (reg == kApicEoi && v != 0) return false; // non-zero EOI faults in x2APIC
    if (reg != kApicIcrLow && (v >> 32) != 0) return false;
    if (reg == kApicSelfIpi && (v >> 8) != 0) return false;
    if (reg == kApicIcrLow) _icr_high = static_cast<uint32_t>(v >> 32);
    write(reg, static_cast<uint32_t>(v));
    return true;
}

} // namespace vrtl
