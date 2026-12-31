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
    const uint32_t hw_end = b.retrace + ((_crtc[kVgaCrtcRetraceEnd] - b.retrace) & 15u);
    // Widen the virtual VRetrace pulse within the vertical blanking interval (~1 ms vs 63 us)
    // so OS/GPU/audio scheduling jitter doesn't cause guests to miss VBlank and halve FPS (70 -> 35).
    const uint32_t wide_end = b.total > 2u && b.retrace + 32u < b.total ? b.retrace + 32u : (b.total > 2u ? b.total - 2u : hw_end);
    b.retrace_end = wide_end > hw_end ? wide_end : hw_end;
    b.line_ns32 = static_cast<uint32_t>(b.line_ns);
    b.line_rcp = b.line_ns32 > 1u ? static_cast<uint32_t>((1ull << 32) / b.line_ns32) : 0u;
    b.shown_ns32 = static_cast<uint32_t>(b.shown_ns);
    b.shown_end_ns = static_cast<uint32_t>(b.line_ns * b.shown);
    b.retrace_start_ns = static_cast<uint32_t>(b.line_ns * b.retrace);
    b.retrace_end_ns = static_cast<uint32_t>(b.line_ns * b.retrace_end);
    return b;
}

void Vga::sync_latch() const {
    _latched_start = start();
    _latched_preset = _crtc[kVgaCrtcPreset];
    _latched_pan = _attr[kVgaAttrPan];
    _pel_pan_used = false;
    _crtc_latch_frame = 0;
    _last_pan_ns = 0;
    _last_status_ns = 0;
}

void Vga::update_beam() { _beam = beam(), _frame_base = 0, _crtc_latch_frame = 0; }

// Hardware-accurate VGA latching: CRTC Start Address (0x0C/0x0D) and Preset Row Scan (0x08) are latched
// once per frame at the start of Vertical Retrace (retrace_start_ns), NOT at frame_ns rollover after
// VRetrace ends. Games that wait for VRetrace end (0x3DA bit 3 == 0) and immediately pre-program the next
// frame's CRTC Start before drawing the back buffer therefore keep displaying the completed front buffer
// until the next retrace_start_ns.
uint64_t Vga::latch_frame(uint64_t now) const {
    const Beam& b = _beam;
    if (__builtin_expect(!b.frame_ns || !now, 0)) return 0;
    if (__builtin_expect(_frame_base != 0 && now >= _frame_base, 1)) {
        const uint64_t d = now - _frame_base;
        if (__builtin_expect(d < b.frame_ns, 1)) {
            if (__builtin_expect(d < b.retrace_start_ns || _crtc_latch_frame == _frame_base, 1)) return d;
        }
    } else {
        const uint64_t d = now % b.frame_ns;
        _frame_base = now - d;
        _crtc_latch_frame = d >= b.retrace_start_ns ? _frame_base : 0u;
        return d;
    }
    uint64_t d = now - _frame_base;
    bool crossed_retrace = false;
    if (d >= b.frame_ns) {
        if (_crtc_latch_frame != _frame_base) crossed_retrace = true;
        if (__builtin_expect(d < b.frame_ns * 2u, 1)) {
            _frame_base += b.frame_ns;
            d -= b.frame_ns;
        } else {
            d = now % b.frame_ns;
            _frame_base = now - d;
            _crtc_latch_frame = d >= b.retrace_start_ns ? _frame_base : 0u;
            crossed_retrace = true;
        }
    }
    if (d >= b.retrace_start_ns && _crtc_latch_frame != _frame_base) {
        _crtc_latch_frame = _frame_base;
        crossed_retrace = true;
    }
    if (crossed_retrace) {
        const uint32_t next_start = start();
        const uint8_t next_preset = _crtc[kVgaCrtcPreset];
        const uint8_t next_pan = _attr[kVgaAttrPan];
        if (next_start != _latched_start || next_preset != _latched_preset || next_pan != _latched_pan) {
            _latched_start = next_start;
            _latched_preset = next_preset;
            _latched_pan = next_pan;
            ++_dirty_gen, ++_reg_gen;
        }
    }
    return d;
}

uint64_t Vga::next_frame_ns(uint64_t now) const {
    const Beam& b = _beam;
    constexpr uint64_t kMinNs = 1'000'000'000ull / 75u, kMaxNs = 1'000'000'000ull / 30u;
    if (_vbe.mode() || !graphics() || !now || b.frame_ns < kMinNs || b.frame_ns > kMaxNs || !_frame_base) return 0;
    (void)latch_frame(now);
    const uint64_t phase = b.retrace_end_ns && b.retrace_end_ns < b.frame_ns ? b.retrace_end_ns : b.frame_ns;
    uint64_t next = _frame_base + phase;
    if (next <= now + 500'000u) next += b.frame_ns;
    return next;
}

uint8_t Vga::status(uint64_t now) const {
    const Beam& b = _beam;
    if (!b.frame_ns) return 0;
    if (now) _last_status_ns = now;
    const uint32_t t = static_cast<uint32_t>(latch_frame(now));
    if (t >= b.retrace_start_ns && t < b.retrace_end_ns) return kVgaStatusBlank | kVgaStatusRetrace;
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
    uint64_t d = now - _frame_base;
    uint64_t base = _frame_base;
    if (d >= b.frame_ns) {
        if (d < b.frame_ns * 2u) base += b.frame_ns, d -= b.frame_ns;
        else d = now % b.frame_ns, base = now - d;
    }
    const uint32_t t = static_cast<uint32_t>(d);
    if (t < b.retrace_start_ns) return base + b.retrace_start_ns;
    if (t < b.retrace_end_ns) return base + b.retrace_end_ns;
    return base + b.frame_ns + b.retrace_start_ns;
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
                if (now) (void)latch_frame(now);
                _attr[kVgaAttrPan] = v;
                if (v != 0 && graphics()) _pel_pan_used = true;
                if (_pel_pan_used && now) _last_pan_ns = now;
                const bool vblank_synced = graphics() && _beam.frame_ns && _last_status_ns && now >= _last_status_ns &&
                                           now - _last_status_ns < _beam.frame_ns * 2u;
                if (!vblank_synced) {
                    const uint32_t next_start = start();
                    const uint8_t next_preset = _crtc[kVgaCrtcPreset];
                    if (next_start != _latched_start || next_preset != _latched_preset || v != _latched_pan) {
                        _latched_start = next_start;
                        _latched_preset = next_preset;
                        _latched_pan = v;
                        ++_dirty_gen, ++_reg_gen;
                    }
                } else if (start() == _latched_start && _crtc[kVgaCrtcPreset] == _latched_preset) {
                    if (v != _latched_pan) _latched_pan = v, ++_dirty_gen, ++_reg_gen;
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
        if (in) {
            if (_seq_index < kVgaSeqRegs) v = _seq[_seq_index];
            return;
        }
        if (_seq_index == kVgaSeqMap) {
            if (_seq[kVgaSeqMap] != v) {
                _seq[kVgaSeqMap] = v;
                const uint8_t map = v & 15u;
                _write_mask = ((map * 0x00204081u) & 0x01010101u) * 0xFFu;
                const bool single_plane = map != 0u && (map & (map - 1u)) == 0u;
                const bool all_planes = map == 0x0Fu;
                if (_simple_write0 && (single_plane || all_planes) && is_planes_view() &&
                    _cells.size() >= kPlane && _bank < _cells.size() / kPlane) {
                    _direct.base = reinterpret_cast<uint8_t*>(&_cells[static_cast<size_t>(_bank) * kPlane]) + (single_plane ? __builtin_ctz(map) : 0);
                    _direct.limit[0] = kPlane;
                    _direct.limit[1] = kPlane - 1u;
                    _direct.limit[2] = kPlane - 3u;
                    _direct.all_planes = all_planes ? 1u : 0u;
                } else {
                    _direct.base = nullptr;
                    _direct.limit[0] = _direct.limit[1] = _direct.limit[2] = 0u;
                    _direct.all_planes = 0u;
                }
            }
            return;
        }
        if (_seq_index < kVgaSeqRegs && _seq[_seq_index] != v) {
            _seq[_seq_index] = v;
            if (_seq_index == kVgaSeqClock || _seq_index == kVgaSeqFont || _seq_index == kVgaSeqMemory) {
                ++_dirty_gen, ++_reg_gen;
            }
            if (_seq_index == kVgaSeqMemory) update_direct();
            else if (_seq_index == kVgaSeqClock) update_beam();
        }
        return;
    case kVgaGcIndex: return in ? void(v = _gc_index) : void(_gc_index = v);
    case kVgaGcData:
        if (in) {
            if (_gc_index < kVgaGcRegs) v = _gc[_gc_index];
            return;
        }
        if (_gc_index < kVgaGcRegs && _gc[_gc_index] != v) {
            const uint8_t prev = _gc[_gc_index];
            _gc[_gc_index] = v;
            if (_gc_index == kVgaGcMisc || (_gc_index == kVgaGcMode && ((prev ^ v) & (kVgaGcShift2 | kVgaGcShift256)) != 0u)) {
                ++_dirty_gen, ++_reg_gen;
            }
            if (_gc_index != kVgaGcCompare && _gc_index != kVgaGcReadMap && _gc_index != kVgaGcCare) {
                update_direct();
            }
        }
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
            if (now) (void)latch_frame(now);
            _crtc[_crtc_index] = v;
            // Hold CRTC start/preset until the frame's pel-pan write (non-VBlank) or VRetrace start whenever
            // the guest uses smooth pel panning or is actively VRetrace-synced in graphics mode.
            if (_pel_pan_used && _beam.frame_ns && _last_pan_ns && now >= _last_pan_ns && now - _last_pan_ns >= _beam.frame_ns * 4u)
                _pel_pan_used = false;
            const bool vblank_synced = graphics() && _beam.frame_ns && _last_status_ns && now >= _last_status_ns &&
                                       now - _last_status_ns < _beam.frame_ns * 2u;
            if (!graphics() || (!_pel_pan_used && !vblank_synced)) {
                const uint32_t next_start = start();
                const uint8_t next_preset = _crtc[kVgaCrtcPreset];
                if (next_start != _latched_start || next_preset != _latched_preset) {
                    _latched_start = next_start;
                    _latched_preset = next_preset;
                    ++_dirty_gen, ++_reg_gen;
                }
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
        if (!in) _dac_read = v, _dac_part = 0, _dac_state = 0;
        else v = _dac_state;
        return;
    case kVgaDacWrite:
        if (in) v = _dac_write;
        else _dac_write = v, _dac_part = 0, _dac_state = 3;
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

void Vga::write_dac_bulk(const uint8_t* src, uint32_t count) {
    if (!count || !src) return;
    bool changed = false;
    const uint8_t mask = _dac_bits == 8u ? 0xFFu : 0x3Fu;
    uint8_t idx = _dac_write;
    uint8_t part = _dac_part;
    uint32_t i = 0;
    while (i < count && part != 0u) {
        const uint8_t next = src[i++] & mask;
        if (_dac[idx][part] != next) _dac[idx][part] = next, changed = true;
        if (++part == 3u) part = 0u, ++idx;
    }
    while (i + 3u <= count) {
        const uint8_t r = src[i] & mask;
        const uint8_t g = src[i + 1u] & mask;
        const uint8_t b = src[i + 2u] & mask;
        uint8_t* const d = _dac[idx];
        if (d[0] != r || d[1] != g || d[2] != b) {
            d[0] = r, d[1] = g, d[2] = b;
            changed = true;
        }
        ++idx;
        i += 3u;
    }
    while (i < count) {
        const uint8_t next = src[i++] & mask;
        if (_dac[idx][part] != next) _dac[idx][part] = next, changed = true;
        if (++part == 3u) part = 0u, ++idx;
    }
    _dac_write = idx;
    _dac_part = part;
    if (changed) ++_dirty_gen, ++_reg_gen, _dac_dirty = true;
}

} // namespace vrtl
