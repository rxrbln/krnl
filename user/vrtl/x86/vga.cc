// vrtl: the VGA's ports
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "vga.h"

namespace vrtl {

using namespace hw;

uint32_t Vga::lines() const { return (_crtc[kVgaCrtcLines] | (_crtc[kVgaCrtcOverflow] & 0x02u) << 7 | (_crtc[kVgaCrtcOverflow] & 0x40u) << 3) + 1u; }

// 25.175 or 28.322 MHz, and the CRTC's counters
Vga::Beam Vga::beam() const {
    const uint64_t dots = (_seq[kVgaSeqClock] & kVgaSeqDots8 ? 8u : 9u) * (_seq[kVgaSeqClock] & kVgaSeqHalfClock ? 2u : 1u), khz = _misc & kVgaMiscClock28 ? 28'322 : 25'175;
    const uint8_t over = _crtc[kVgaCrtcOverflow];
    const uint32_t columns = _crtc[kVgaCrtcTotal] + 5u > 100u ? 100u : _crtc[kVgaCrtcTotal] + 5u; // wider ones have a faster clock
    Beam b{.line_ns = columns * dots * 1'000'000u / khz, .shown_ns = 0, .frame_ns = 0, .total = (_crtc[kVgaCrtcLineTotal] | (over & 1u) << 8 | (over & 0x20u) << 4) + 2u, .shown = lines(),
           .retrace = _crtc[kVgaCrtcRetrace] | (over & 4u) << 6 | (over & 0x80u) << 2, .retrace_end = 0,
           .line_ns32 = 0, .line_rcp = 0, .shown_ns32 = 0, .shown_end_ns = 0, .retrace_start_ns = 0, .retrace_end_ns = 0};
    b.shown_ns = b.line_ns * 4u / 5u;
    b.frame_ns = b.line_ns * b.total;
    b.retrace_end = b.retrace + ((_crtc[kVgaCrtcRetraceEnd] - b.retrace) & 15u);
    b.line_ns32 = static_cast<uint32_t>(b.line_ns);
    b.line_rcp = b.line_ns32 > 1u ? static_cast<uint32_t>((1ull << 32) / b.line_ns32) : 0u;
    b.shown_ns32 = static_cast<uint32_t>(b.shown_ns);
    b.shown_end_ns = static_cast<uint32_t>(b.line_ns * b.shown);
    b.retrace_start_ns = static_cast<uint32_t>(b.line_ns * b.retrace);
    b.retrace_end_ns = static_cast<uint32_t>(b.line_ns * b.retrace_end);
    return b;
}

void Vga::sync_latch() const {
    _latched_start = _pending_start = start();
    _latched_preset = _pending_preset = _crtc[kVgaCrtcPreset];
    _latched_pan = _attr[kVgaAttrPan];
    _vblank_pending = false;
}

void Vga::commit_pending() const {
    if (!_vblank_pending) return;
    _vblank_pending = false;
    const uint8_t next_pan = _attr[kVgaAttrPan];
    if (_pending_start != _latched_start || _pending_preset != _latched_preset || next_pan != _latched_pan) {
        _latched_start = _pending_start;
        _latched_preset = _pending_preset;
        _latched_pan = next_pan;
        ++_dirty_gen;
        ++_reg_gen;
    }
}

void Vga::update_beam() {
    _beam = beam();
    _frame_base = 0;
    _frame_index = 0;
    _crtc_hi_ns = 0;
    _latched_frame = ~0ull;
    _retrace_seen_frame = ~0ull;
    _poll_frame = ~0ull;
    _retrace_hold_until = 0;
    _poll_before_retrace = false;
    _vblank_pending = false;
}

uint32_t Vga::advance_beam(uint64_t now) const {
    const Beam& b = _beam;
    if (!b.frame_ns || !now) return 0;
    uint64_t d = now >= _frame_base ? now - _frame_base : 0;
    if (_frame_base == 0 || d >= b.frame_ns) {
        if (_frame_base != 0 && d < b.frame_ns * 2u) {
            _frame_base += b.frame_ns;
            ++_frame_index;
            d -= b.frame_ns;
        } else {
            _frame_index = now / b.frame_ns;
            d = now - _frame_index * b.frame_ns;
            _frame_base = now - d;
        }
    }
    const uint32_t t = static_cast<uint32_t>(d);
    // Real EGA/VGA CRTC latches Start Address (0x0C/0x0D) and Preset Row Scan (0x08) at VRetrace start,
    // while Horizontal Pel Panning (0x3C0/0x13) is applied atomically with it as active scanout starts
    // (or immediately when written during VRetrace by VSync-locked scrollers like Commander Keen).
    const uint64_t target_latch = t >= b.retrace_start_ns ? _frame_index : (_frame_index > 0 ? _frame_index - 1u : ~0ull);
    if (target_latch != ~0ull && (_latched_frame == ~0ull || _latched_frame < target_latch)) {
        // Avoid latching a half-written 0x0C/0x0D pair within 50 us of a 0x0C write.
        if (_crtc_hi_ns == 0 || now >= _crtc_hi_ns + 50'000u) {
            _pending_start = start();
            _pending_preset = _crtc[kVgaCrtcPreset];
            _vblank_pending = true;
            _latched_frame = target_latch;
        }
    }
    if (_vblank_pending) {
        const bool in_nat = (t >= b.retrace_start_ns && t < b.retrace_end_ns);
        const bool in_hold = (_retrace_hold_until != 0 && now < _retrace_hold_until);
        const bool catchup_due = _poll_before_retrace && _poll_frame != ~0ull && _frame_index <= _poll_frame + 1u && _retrace_seen_frame < _frame_index;
        if (!in_nat && !in_hold && !catchup_due) commit_pending();
    }
    return t;
}

uint8_t Vga::status(uint64_t now) const {
    const Beam& b = _beam;
    if (!b.frame_ns) return 0;
    const uint32_t t = advance_beam(now);
    if (_retrace_hold_until != 0) {
        if (now < _retrace_hold_until) return kVgaStatusBlank | kVgaStatusRetrace;
        _retrace_hold_until = 0;
        commit_pending();
    }
    if (t >= b.retrace_start_ns && t < b.retrace_end_ns) {
        _retrace_seen_frame = _frame_index;
        _poll_frame = _frame_index;
        _poll_before_retrace = false;
        return kVgaStatusBlank | kVgaStatusRetrace;
    }
    // If poll()/scheduling stepped past the ~63 us VRetrace pulse while the guest was polling 0x3DA,
    // deliver one brief 60 us catch-up retrace pulse so VSync-locked scrollers never drop a flip
    // or miss writing 0x3C0/0x13 pel pan in sync with CRTC start address.
    const bool missed_same = (_poll_frame == _frame_index && _poll_before_retrace && t >= b.retrace_end_ns && _retrace_seen_frame != _frame_index);
    const bool missed_prev = (_poll_frame != ~0ull && _poll_frame < _frame_index && _poll_before_retrace && _retrace_seen_frame < _frame_index);
    if (missed_same || missed_prev) {
        _retrace_seen_frame = _frame_index;
        _poll_frame = _frame_index;
        _poll_before_retrace = false;
        if (!_vblank_pending) {
            _pending_start = start();
            _pending_preset = _crtc[kVgaCrtcPreset];
            _vblank_pending = true;
            _latched_frame = _frame_index;
        }
        _retrace_hold_until = now + 60'000u;
        return kVgaStatusBlank | kVgaStatusRetrace;
    }
    _poll_frame = _frame_index;
    _poll_before_retrace = (t < b.retrace_start_ns);
    if (t >= b.shown_end_ns) return kVgaStatusBlank;
    uint32_t rem = b.line_rcp ? t - static_cast<uint32_t>((uint64_t{t} * b.line_rcp) >> 32) * b.line_ns32 : (b.line_ns32 ? t % b.line_ns32 : 0u);
    if (rem >= b.line_ns32) rem -= b.line_ns32;
    return rem >= b.shown_ns32 ? kVgaStatusBlank : 0;
}

uint64_t Vga::retrace(uint64_t now) const {
    const Beam& b = _beam;
    if (!b.frame_ns) return now;
    const uint64_t at = b.line_ns * b.retrace, t = now % b.frame_ns;
    return now - t + at + (t < at ? 0 : b.frame_ns);
}

uint64_t Vga::retrace_edge(uint64_t now) const {
    const Beam& b = _beam;
    if (!b.frame_ns) return now;
    const uint32_t t = advance_beam(now);
    if (_retrace_hold_until > now) return _retrace_hold_until;
    if (t < b.retrace_start_ns) return _frame_base + b.retrace_start_ns;
    if (t < b.retrace_end_ns) return _frame_base + b.retrace_end_ns;
    return _frame_base + b.frame_ns + b.retrace_start_ns;
}

bool Vga::in_retrace(uint64_t now) const {
    const Beam& b = _beam;
    if (!b.frame_ns) return false;
    const uint32_t t = advance_beam(now);
    if (_retrace_hold_until > now) return true;
    if (t >= b.retrace_start_ns && t < b.retrace_end_ns) return true;
    return _poll_before_retrace && _poll_frame != ~0ull && _frame_index <= _poll_frame + 1u && _retrace_seen_frame < _frame_index;
}

uint64_t Vga::next_present(uint64_t now) const {
    const Beam& b = _beam;
    if (!b.frame_ns) return now + 16'666'666u;
    const uint32_t t = advance_beam(now);
    if (_retrace_hold_until > now) return _retrace_hold_until + 50'000u;
    uint32_t post = b.retrace_end_ns + 50'000u;
    if (post >= b.frame_ns) post = static_cast<uint32_t>(b.frame_ns - 50'000u);
    if (t < post) return _frame_base + post;
    return _frame_base + b.frame_ns + post;
}

void Vga::io(uint16_t port, bool in, uint8_t& v, uint64_t now) {
    if (in) v = 0xFF;
    const bool mono = port < kVgaAttrIndex;
    if (mono || port >= kVgaColorFirst) { // these move with misc output bit 0
        if (mono == ((_misc & kVgaMiscColor) != 0)) return;
        if (mono) port += kVgaColorFirst - kVgaFirst;
    }
    auto reg = [&](uint8_t* regs, uint32_t count, uint8_t index) {
        if (index >= count) return;
        if (in) v = regs[index];
        else if (regs[index] != v) regs[index] = v, ++_dirty_gen, ++_reg_gen;
    };
    switch (port) {
    case kVgaAttrIndex:
        if (in) {
            v = _attr_index;
        } else if (_attr_data) {
            const uint8_t idx = _attr_index & 0x1Fu;
            if (idx == kVgaAttrPan) {
                if (now) (void)advance_beam(now);
                _attr[kVgaAttrPan] = v;
                if (_vblank_pending) {
                    // Atomic commit of VRetrace-latched CRTC start/preset together with the new pel pan!
                    commit_pending();
                    _retrace_hold_until = 0;
                } else if (!graphics() || start() == _latched_start) {
                    if (_latched_pan != v) _latched_pan = v, ++_dirty_gen, ++_reg_gen;
                }
            } else {
                reg(_attr, kVgaAttrRegs, idx);
            }
            _attr_data = false;
        } else {
            _attr_index = v & 0x3Fu, _attr_data = true;
        }
        return;
    case kVgaAttrRead:
        if (in) reg(_attr, kVgaAttrRegs, _attr_index & 0x1Fu);
        return;
    case kVgaMiscWrite:
        if (in) v = 0x10; // a color monitor
        else if (_misc != v) _misc = v, ++_dirty_gen, ++_reg_gen, update_beam();
        return;
    case kVgaMiscRead:
        if (in) v = _misc;
        return;
    case kVgaSeqIndex: return in ? void(v = _seq_index) : void(_seq_index = v);
    case kVgaSeqData:
        reg(_seq, kVgaSeqRegs, _seq_index);
        if (!in) {
            update_direct();
            if (_seq_index == kVgaSeqClock) update_beam();
        }
        return;
    case kVgaGcIndex: return in ? void(v = _gc_index) : void(_gc_index = v);
    case kVgaGcData:
        reg(_gc, kVgaGcRegs, _gc_index);
        if (!in) update_direct();
        return;
    case kVgaCrtcIndex: return in ? void(v = _crtc_index) : void(_crtc_index = v);
    case kVgaCrtcData:
        if (!in && _crtc_index <= kVgaCrtcOverflow && (_crtc[kVgaCrtcRetraceEnd] & kVgaCrtcProtect)) {
            if (_crtc_index == kVgaCrtcOverflow) {
                const uint8_t next = static_cast<uint8_t>((_crtc[kVgaCrtcOverflow] & ~0x10u) | (v & 0x10u));
                if (_crtc[kVgaCrtcOverflow] != next) _crtc[kVgaCrtcOverflow] = next, ++_dirty_gen, ++_reg_gen, update_beam();
            }
            return;
        }
        if (!in && (_crtc_index == kVgaCrtcStartHigh || _crtc_index == kVgaCrtcStartLow || _crtc_index == kVgaCrtcPreset)) {
            // Advance beam BEFORE modifying CRTC so a write inside VRetrace latches the prior complete address,
            // and track 0x0C timestamp so 0x0D never splits a 16-bit start address update.
            if (now && _crtc_index != kVgaCrtcStartLow) (void)advance_beam(now);
            _crtc[_crtc_index] = v;
            if (_crtc_index == kVgaCrtcStartHigh) _crtc_hi_ns = now;
            else if (_crtc_index == kVgaCrtcStartLow) _crtc_hi_ns = 0;
            if (!graphics()) {
                sync_latch();
                ++_dirty_gen, ++_reg_gen;
            }
            return;
        }
        reg(_crtc, kVgaCrtcRegs, _crtc_index);
        if (!in && (_crtc_index == kVgaCrtcTotal || _crtc_index == kVgaCrtcLineTotal || _crtc_index == kVgaCrtcOverflow ||
                    _crtc_index == kVgaCrtcRetrace || _crtc_index == kVgaCrtcRetraceEnd || _crtc_index == kVgaCrtcLines))
            update_beam();
        return;
    case kVgaStatus:
        if (in) v = status(now), _attr_data = false;
        return;
    case kVgaDacMask: return in ? void(v = _dac_mask) : _dac_mask != v ? void((_dac_mask = v, ++_dirty_gen, ++_reg_gen, _dac_dirty = true)) : void();
    case kVgaDacRead:
        if (!in) _dac_read = v, _dac_part = 0;
        else v = 0;
        return;
    case kVgaDacWrite:
        if (in) v = _dac_write;
        else _dac_write = v, _dac_part = 0;
        return;
    case kVgaDacData: {
        uint8_t& index = in ? _dac_read : _dac_write;
        uint8_t& part = _dac[index][_dac_part];
        if (in) {
            v = part;
        } else {
            const uint8_t next = _dac_bits == 8 ? v : v & 0x3Fu;
            if (part != next) part = next, ++_dirty_gen, ++_reg_gen, _dac_dirty = true;
        }
        if (++_dac_part == 3) _dac_part = 0, ++index;
        return;
    }
    default: return;
    }
}

} // namespace vrtl
