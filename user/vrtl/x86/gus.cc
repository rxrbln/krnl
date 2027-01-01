// vrtl: Gravis UltraSound (GUS) GF1 32-voice wavetable synthesizer
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "gus.h"

#include "libc/string.h"

namespace vrtl {

namespace {

constexpr uint8_t kIrqTimer1 = 0x04, kIrqTimer2 = 0x08, kIrqWave = 0x20, kIrqRamp = 0x40, kIrqDma = 0x80;

// Smooth equal-power-ish stereo pan weights (0..256) for pan 0..15
constexpr int32_t kPanWeight[16] = {
    0, 48, 72, 92, 110, 126, 141, 156,
    170, 184, 197, 210, 222, 234, 245, 256,
};

constexpr uint8_t kDmaMap[8] = {0, 1, 3, 5, 6, 7, 0, 0};
constexpr uint8_t kIrqMap[8] = {0, 9, 5, 3, 7, 11, 12, 15};

} // namespace

void Gus::ensure_dram() {
    if (_dram.empty()) _dram.assign(kDramBytes, 0);
}

void Gus::reset_chip() {
    for (Voice& vc : _voices) vc = {};
    _irq_status = 0;
    _dma_ctrl = 0;
    _dma_tc = false;
    _sample_ctrl = 0;
    _timer_ctrl = 0;
    _timer_stat = 0;
    _timer_run = 0;
    _active = false;
    _deadline_changed = true;
    _timer1_due = _timer2_due = kNever;
}

int32_t Gus::vol_gain(uint16_t vol12) {
    if (vol12 < 0x100u) return 0;
    const uint32_t exp = (vol12 >> 8) & 0x0Fu;
    const uint32_t mant = vol12 & 0xFFu;
    return static_cast<int32_t>(((256u + mant) << exp) >> 9);
}

int32_t Gus::sample_at(uint32_t addr, bool wide16) const {
    if (wide16) {
        // GF1 16-bit addressing keeps bits 19..18 (256K bank) and shifts bits 16..0 left by 1
        const uint32_t b = (addr & 0xC0000u) | ((addr & 0x1FFFFu) << 1);
        const uint16_t raw = static_cast<uint16_t>(_dram[b] | static_cast<uint16_t>(_dram[(b + 1u) & (kDramBytes - 1u)]) << 8);
        return static_cast<int16_t>(raw);
    }
    return static_cast<int32_t>(static_cast<int8_t>(_dram[addr & (kDramBytes - 1u)])) << 8;
}

void Gus::refresh_voice_irqs() {
    bool wave = false, ramp = false;
    for (uint32_t i = 0; i < 32u; ++i) {
        if (_voices[i].ctrl & 0x80u) wave = true;
        if (_voices[i].ramp_ctrl & 0x80u) ramp = true;
    }
    if (wave) _irq_status |= kIrqWave;
    else _irq_status &= static_cast<uint8_t>(~kIrqWave);
    if (ramp) _irq_status |= kIrqRamp;
    else _irq_status &= static_cast<uint8_t>(~kIrqRamp);
}

uint8_t Gus::read_irq_source() {
    for (uint32_t i = 0; i < 32u; ++i) {
        Voice& vc = _voices[i];
        const bool wave = (vc.ctrl & 0x80u) != 0;
        const bool ramp = (vc.ramp_ctrl & 0x80u) != 0;
        if (!wave && !ramp) continue;
        // Bits 7 (wave) and 6 (ramp) are active-low on GF1 reg 0x8F
        uint8_t r = static_cast<uint8_t>((i & 0x1Fu) | 0x20u);
        if (!wave) r |= 0x80u;
        if (!ramp) r |= 0x40u;
        vc.ctrl &= 0x7Fu;
        vc.ramp_ctrl &= 0x7Fu;
        refresh_voice_irqs();
        return r;
    }
    return 0xFFu;
}

void Gus::run_dma(Dma& dma) {
    ensure_dram();
    const bool to_pc = (_dma_ctrl & 0x02u) != 0;
    const bool dma16 = _dma_ch >= 4u;
    const bool data16 = (_dma_ctrl & 0x40u) != 0;
    const bool invert_msb = (_dma_ctrl & 0x80u) != 0;
    uint32_t addr = dma16 ? ((static_cast<uint32_t>(_dma_addr) & 0xC000u) << 4) | ((static_cast<uint32_t>(_dma_addr) & 0x3FFFu) << 5)
                          : static_cast<uint32_t>(_dma_addr) << 4;
    const uint32_t unit = dma16 ? 2u : 1u;
    uint8_t buf[512];
    const uint32_t max_units = sizeof(buf) / unit;
    uint32_t total = 0;
    constexpr uint32_t kLimit = kDramBytes;
    while (total < kLimit) {
        if (!to_pc) {
            const uint32_t got = dma.read(_dma_ch, buf, max_units);
            if (!got) break;
            const uint32_t nbytes = got * unit;
            for (uint32_t i = 0; i < nbytes; ++i) {
                uint8_t b = buf[i];
                if (invert_msb && (!data16 || ((addr & 1u) != 0))) b ^= 0x80u;
                _dram[addr & (kDramBytes - 1u)] = b;
                ++addr;
            }
            total += nbytes;
        } else {
            const uint32_t nbytes = max_units * unit;
            for (uint32_t i = 0; i < nbytes; ++i) {
                uint8_t b = _dram[(addr + i) & (kDramBytes - 1u)];
                if (invert_msb && (!data16 || (((addr + i) & 1u) != 0))) b ^= 0x80u;
                buf[i] = b;
            }
            const uint32_t put = dma.write(_dma_ch, buf, max_units);
            if (!put) break;
            addr += put * unit;
            total += put * unit;
        }
    }
    _dma_ctrl &= static_cast<uint8_t>(~0x01u);
    _dma_tc = true;
    if (_dma_ctrl & 0x20u) _irq_status |= kIrqDma;
}

void Gus::write_reg(uint8_t reg, uint16_t val, bool wide, Dma& dma, uint64_t now) {
    const uint8_t b = static_cast<uint8_t>(wide ? val >> 8 : val);
    Voice& vc = _voices[_voice];
    switch (reg) {
    // Per-voice registers
    case 0x00:
        vc.ctrl = static_cast<uint8_t>((vc.ctrl & 0x80u) | (b & 0x7Fu));
        if (b & 0x02u) vc.ctrl |= 0x01u;
        refresh_active();
        break;
    case 0x01: vc.freq = val; break;
    case 0x02: vc.start = (vc.start & 0x0000FFFFu) | (static_cast<uint32_t>(val & 0x1FFFu) << 16); break;
    case 0x03: vc.start = (vc.start & 0x1FFF0000u) | val; break;
    case 0x04: vc.end = (vc.end & 0x0000FFFFu) | (static_cast<uint32_t>(val & 0x1FFFu) << 16); break;
    case 0x05: vc.end = (vc.end & 0x1FFF0000u) | val; break;
    case 0x06:
        vc.ramp_rate = b;
        refresh_active();
        break;
    case 0x07: vc.ramp_start = b; break;
    case 0x08: vc.ramp_end = b; break;
    case 0x09: vc.vol = val; break;
    case 0x0A: vc.pos = (vc.pos & 0x0000FFFFu) | (static_cast<uint32_t>(val & 0x1FFFu) << 16); break;
    case 0x0B: vc.pos = (vc.pos & 0x1FFF0000u) | val; break;
    case 0x0C: vc.pan = static_cast<uint8_t>(b & 0x0Fu); break;
    case 0x0D:
        vc.ramp_ctrl = static_cast<uint8_t>((vc.ramp_ctrl & 0x80u) | (b & 0x7Fu));
        if (b & 0x02u) vc.ramp_ctrl |= 0x01u;
        refresh_active();
        break;
    case 0x0E: {
        uint8_t n = static_cast<uint8_t>((b & 0x1Fu) + 1u);
        if (n < 14u) n = 14u;
        if (n > 32u) n = 32u;
        _active_voices = n;
        refresh_active();
        break;
    }

    // Global GF1 registers
    case 0x41:
        _dma_ctrl = b;
        if (b & 0x01u) run_dma(dma);
        break;
    case 0x42: _dma_addr = val; break;
    case 0x43: _dram_addr = (_dram_addr & 0xF0000u) | val; break;
    case 0x44: _dram_addr = (_dram_addr & 0x0FFFFu) | (static_cast<uint32_t>(b & 0x0Fu) << 16); break;
    case 0x45:
        _timer_ctrl = b;
        if (!(b & 0x04u)) _irq_status &= static_cast<uint8_t>(~kIrqTimer1);
        if (!(b & 0x08u)) _irq_status &= static_cast<uint8_t>(~kIrqTimer2);
        break;
    case 0x46:
        _timer1_val = b;
        if (_timer_run & 0x01u) _timer1_due = now + static_cast<uint64_t>(256u - _timer1_val) * 80'000ull, _deadline_changed = true;
        break;
    case 0x47:
        _timer2_val = b;
        if (_timer_run & 0x02u) _timer2_due = now + static_cast<uint64_t>(256u - _timer2_val) * 320'000ull, _deadline_changed = true;
        break;
    case 0x49: _sample_ctrl = static_cast<uint8_t>(b & ~0x01u); break;
    case 0x4B: _joy_trim = b; break;
    case 0x4C: {
        const bool was_reset = (_reset & 0x01u) == 0;
        _reset = static_cast<uint8_t>(b & 0x07u);
        if ((_reset & 0x01u) == 0 && !was_reset) reset_chip();
        else refresh_active();
        break;
    }
    default: break;
    }
}

uint16_t Gus::read_reg(uint8_t reg) {
    const Voice& vc = _voices[_voice];
    switch (reg) {
    case 0x80: return static_cast<uint16_t>(vc.ctrl) << 8;
    case 0x81: return vc.freq;
    case 0x82: return static_cast<uint16_t>((vc.start >> 16) & 0x1FFFu);
    case 0x83: return static_cast<uint16_t>(vc.start & 0xFFFFu);
    case 0x84: return static_cast<uint16_t>((vc.end >> 16) & 0x1FFFu);
    case 0x85: return static_cast<uint16_t>(vc.end & 0xFFFFu);
    case 0x86: return static_cast<uint16_t>(vc.ramp_rate) << 8;
    case 0x87: return static_cast<uint16_t>(vc.ramp_start) << 8;
    case 0x88: return static_cast<uint16_t>(vc.ramp_end) << 8;
    case 0x89: return vc.vol;
    case 0x8A: return static_cast<uint16_t>((vc.pos >> 16) & 0x1FFFu);
    case 0x8B: return static_cast<uint16_t>(vc.pos & 0xFFFFu);
    case 0x8C: return static_cast<uint16_t>(vc.pan) << 8;
    case 0x8D: return static_cast<uint16_t>(vc.ramp_ctrl) << 8;
    case 0x8E: return static_cast<uint16_t>(((_active_voices - 1u) | 0xC0u) << 8);
    case 0x8F: return static_cast<uint16_t>(read_irq_source()) << 8;
    case 0x41: {
        const uint8_t r = static_cast<uint8_t>((_dma_ctrl & ~0x40u) | (_dma_tc ? 0x40u : 0u));
        _dma_tc = false;
        _irq_status &= static_cast<uint8_t>(~kIrqDma);
        return static_cast<uint16_t>(r) << 8;
    }
    case 0x45: return static_cast<uint16_t>(_timer_ctrl) << 8;
    case 0x49: return static_cast<uint16_t>(_sample_ctrl) << 8;
    case 0x4C: return static_cast<uint16_t>(_reset) << 8;
    default: return 0;
    }
}

void Gus::tick(uint64_t now) {
    if ((_timer_run & 0x01u) && now >= _timer1_due) {
        _timer_stat |= 0xC0u;
        if (_timer_ctrl & 0x04u) _irq_status |= kIrqTimer1;
        const uint64_t step = static_cast<uint64_t>(256u - _timer1_val) * 80'000ull;
        _timer1_due = now + (step ? step : 80'000ull);
    }
    if ((_timer_run & 0x02u) && now >= _timer2_due) {
        _timer_stat |= 0xA0u;
        if (_timer_ctrl & 0x08u) _irq_status |= kIrqTimer2;
        const uint64_t step = static_cast<uint64_t>(256u - _timer2_val) * 320'000ull;
        _timer2_due = now + (step ? step : 320'000ull);
    }
}

uint64_t Gus::due() const {
    uint64_t at = kNever;
    if ((_timer_run & 0x01u) && _timer1_due < at) at = _timer1_due;
    if ((_timer_run & 0x02u) && _timer2_due < at) at = _timer2_due;
    return at;
}

void Gus::refresh_active() {
    if (_dram.empty() || (_reset & 0x03u) != 0x03u) {
        _active = false;
        return;
    }
    for (uint32_t i = 0; i < _active_voices; ++i) {
        // Drivers can wait for a volume ramp to finish before starting the waveform.
        const Voice& vc = _voices[i];
        const bool ramp = (vc.ramp_ctrl & 0x03u) == 0 && (vc.ramp_rate & 0x3Fu);
        if ((vc.ctrl & 0x03u) == 0 || ramp) {
            _active = true;
            return;
        }
    }
    _active = false;
}

bool Gus::io(uint16_t port, bool in, uint8_t& v, Dma& dma, uint64_t now) {
    if (!has(port)) return false;
    if (_timer_run) tick(now);
    if (!in && _dram.empty()) ensure_dram();

    if (port < kBase + 0x10u) {
        switch (port - kBase) {
        case 0x00: // Mix Control
            if (in) v = 0xFFu;
            else _mix_ctrl = v;
            return true;
        case 0x06: // IRQ Status
            if (in) v = _irq_status;
            return true;
        case 0x08: // AdLib-compatible Timer Status / Control Index
            if (in) v = _timer_stat;
            else _timer_idx = v;
            return true;
        case 0x09: // Timer Control Data
            if (in) {
                v = 0xFFu;
            } else if (_timer_idx == 0x04u) {
                if (v & 0x80u) {
                    _timer_stat = 0;
                    _irq_status &= static_cast<uint8_t>(~(kIrqTimer1 | kIrqTimer2));
                } else {
                    const bool t1 = (v & 0x01u) != 0, t2 = (v & 0x02u) != 0;
                    if (t1 && !(_timer_run & 0x01u)) _timer1_due = now + static_cast<uint64_t>(256u - _timer1_val) * 80'000ull;
                    if (t2 && !(_timer_run & 0x02u)) _timer2_due = now + static_cast<uint64_t>(256u - _timer2_val) * 320'000ull;
                    _timer_run = static_cast<uint8_t>((t1 ? 1u : 0u) | (t2 ? 2u : 0u));
                    if (!t1) _timer1_due = kNever;
                    if (!t2) _timer2_due = kNever;
                    _deadline_changed = true;
                }
            }
            return true;
        case 0x0B: // DMA / IRQ Control Latch (gated by _reg_ctrl on GUS 2.4+)
            if (in) {
                v = 0xFFu;
            } else {
                const uint8_t ctl = _reg_ctrl & 0x07u;
                if (ctl == 0u) {
                    if ((_mix_ctrl & 0x40u) == 0) {
                        const uint8_t ch = kDmaMap[v & 0x07u];
                        if (ch) _dma_ch = ch;
                    } else {
                        const uint8_t irq = kIrqMap[v & 0x07u];
                        const uint8_t mirq = (v & 0x40u) ? irq : kIrqMap[(v >> 3) & 0x07u];
                        if (irq) _gf1_irq = irq;
                        if (mirq) _midi_irq = mirq;
                    }
                } else if (ctl == 5u) {
                    // Clear IRQ latches (used during GUS driver init, e.g. MASI MDRV003D.MUS)
                    _irq_status = 0;
                    _dma_tc = false;
                }
            }
            return true;
        case 0x0F: // Register Control
            if (in) v = _reg_ctrl;
            else _reg_ctrl = v;
            return true;
        default:
            if (in) v = 0xFFu;
            return true;
        }
    }

    // High ports 0x340..0x347
    switch (port - (kBase + 0x100u)) {
    case 0x00: // MIDI Control / Status
        if (in) v = 0x02u; // TX ready
        else _midi_ctrl = v;
        return true;
    case 0x01: // MIDI Data
        if (in) v = 0;
        return true;
    case 0x02: // Active Voice Select
        if (in) v = _voice;
        else _voice = static_cast<uint8_t>(v & 0x1Fu);
        return true;
    case 0x03: // Global / Voice Register Select (write-only on GF1; reads back last GF1 port bus byte)
        if (in) v = _bus_latch;
        else _reg_sel = v, _data_lo_valid = false, _bus_latch = v;
        return true;
    case 0x04: // Data Low Byte
        if (in) {
            v = static_cast<uint8_t>(read_reg(_reg_sel) & 0xFFu);
            _bus_latch = v;
        } else {
            _bus_latch = v;
            _data_lo = v;
            _data_lo_valid = true;
            // Also immediately update low byte for 16-bit registers written byte-by-byte
            if (_reg_sel == 0x01u || _reg_sel == 0x02u || _reg_sel == 0x03u || _reg_sel == 0x04u || _reg_sel == 0x05u ||
                _reg_sel == 0x09u || _reg_sel == 0x0Au || _reg_sel == 0x0Bu || _reg_sel == 0x42u || _reg_sel == 0x43u) {
                const uint16_t cur = _reg_sel == 0x42u ? _dma_addr : _reg_sel == 0x43u ? static_cast<uint16_t>(_dram_addr & 0xFFFFu) : read_reg(static_cast<uint8_t>(_reg_sel | 0x80u));
                write_reg(_reg_sel, static_cast<uint16_t>((cur & 0xFF00u) | v), true, dma, now);
            }
        }
        return true;
    case 0x05: // Data High Byte (or 8-bit register)
        if (in) {
            v = static_cast<uint8_t>(read_reg(_reg_sel) >> 8);
            _bus_latch = v;
        } else {
            _bus_latch = v;
            const bool is16 = _reg_sel == 0x01u || _reg_sel == 0x02u || _reg_sel == 0x03u || _reg_sel == 0x04u || _reg_sel == 0x05u ||
                              _reg_sel == 0x09u || _reg_sel == 0x0Au || _reg_sel == 0x0Bu || _reg_sel == 0x42u || _reg_sel == 0x43u;
            uint8_t lo = _data_lo;
            if (is16 && !_data_lo_valid) {
                const uint16_t cur = _reg_sel == 0x42u ? _dma_addr : _reg_sel == 0x43u ? static_cast<uint16_t>(_dram_addr & 0xFFFFu) : read_reg(static_cast<uint8_t>(_reg_sel | 0x80u));
                lo = static_cast<uint8_t>(cur & 0xFFu);
            }
            _data_lo_valid = false;
            const uint16_t word = static_cast<uint16_t>(lo | (static_cast<uint16_t>(v) << 8));
            write_reg(_reg_sel, is16 ? word : v, is16, dma, now);
        }
        return true;
    case 0x06: // Board Version (0xFF = Classic GUS 2.4 without ICS2101 mixer)
        if (in) v = 0xFFu;
        return true;
    case 0x07: // DRAM Direct Peek / Poke
        if (in) v = _dram.empty() ? 0u : _dram[_dram_addr & (kDramBytes - 1u)];
        else _dram[_dram_addr & (kDramBytes - 1u)] = v;
        return true;
    default:
        if (in) v = 0xFFu;
        return true;
    }
}

void Gus::mix(int32_t* stereo_accum, size_t frames, uint32_t rate) {
    if (_dram.empty() || (_reset & 0x03u) != 0x03u || !rate || !frames) return;
    const uint32_t gf1_rate = 617'400u / _active_voices; // 14 voices = 44100 Hz, 32 voices = 19293 Hz
    const uint8_t* const dram = _dram.data();
    constexpr uint32_t kMask = kDramBytes - 1u;

    auto read8 = [dram](uint32_t addr) -> int32_t {
        return static_cast<int32_t>(static_cast<int8_t>(dram[addr & kMask])) << 8;
    };
    auto read16 = [dram](uint32_t addr) -> int32_t {
        const uint32_t b = (addr & 0xC0000u) | ((addr & 0x1FFFFu) << 1);
        const uint16_t raw = static_cast<uint16_t>(dram[b] | static_cast<uint16_t>(dram[(b + 1u) & kMask]) << 8);
        return static_cast<int16_t>(raw);
    };

    for (uint32_t i = 0; i < _active_voices; ++i) {
        Voice& vc = _voices[i];
        const bool wave_on = (vc.ctrl & 0x03u) == 0;
        const bool ramp_on = (vc.ramp_ctrl & 0x03u) == 0;
        if (!wave_on && !ramp_on) continue;

        const bool wide16 = (vc.ctrl & 0x04u) != 0;
        const uint32_t delta = static_cast<uint32_t>((static_cast<uint64_t>(vc.freq >> 1) * gf1_rate) / rate);
        const int32_t lpan = kPanWeight[15u - (vc.pan & 0x0Fu)];
        const int32_t rpan = kPanWeight[vc.pan & 0x0Fu];

        int32_t gain = vol_gain(static_cast<uint16_t>(vc.vol >> 4));
        int32_t lgain = (gain * lpan) >> 9;
        int32_t rgain = (gain * rpan) >> 9;
        const uint32_t len = vc.end > vc.start ? vc.end - vc.start : 1u;

        // O(1) fast path for silent steady voices: advance position without DRAM reads or per-frame loops.
        if (!ramp_on && lgain == 0 && rgain == 0) {
            const uint64_t total = uint64_t{delta} * frames;
            if (!total) continue;
            const bool loop = (vc.ctrl & 0x08u) != 0, bidir = (vc.ctrl & 0x10u) != 0;
            const bool wave_irq = (vc.ctrl & 0x20u) != 0, rollover = (vc.ramp_ctrl & 0x04u) != 0;
            if ((vc.ctrl & 0x40u) == 0) { // forward
                const uint64_t next = uint64_t{vc.pos} + total;
                if (next < vc.end) {
                    vc.pos = static_cast<uint32_t>(next);
                } else {
                    if (wave_irq) vc.ctrl |= 0x80u, _irq_status |= kIrqWave;
                    if (!loop) {
                        if (!rollover) {
                            vc.pos = vc.end;
                            vc.ctrl |= 0x01u;
                            refresh_active();
                        } else {
                            vc.pos = static_cast<uint32_t>(next);
                        }
                    } else if (!bidir) {
                        vc.pos = static_cast<uint32_t>(vc.start + ((next - vc.end) % len));
                    } else {
                        const uint64_t rem = (next - vc.end) % (2ull * len);
                        if (rem < len) {
                            vc.ctrl ^= 0x40u;
                            vc.pos = vc.end > rem ? static_cast<uint32_t>(vc.end - rem) : vc.start;
                        } else {
                            vc.pos = static_cast<uint32_t>(vc.start + (rem - len));
                        }
                    }
                }
            } else { // backward
                if (vc.pos > vc.start && uint64_t{vc.pos} - vc.start > total) {
                    vc.pos = static_cast<uint32_t>(vc.pos - total);
                } else {
                    if (wave_irq) vc.ctrl |= 0x80u, _irq_status |= kIrqWave;
                    if (!loop) {
                        if (!rollover) {
                            vc.pos = vc.start;
                            vc.ctrl |= 0x01u;
                            refresh_active();
                        } else if (vc.pos > vc.start) {
                            const uint64_t steps = (uint64_t{vc.pos} - vc.start - 1u) / delta;
                            vc.pos = static_cast<uint32_t>(vc.pos - steps * delta);
                        }
                    } else if (!bidir) {
                        const uint64_t under = (uint64_t{vc.start} + total - vc.pos) % len;
                        vc.pos = vc.end > under ? static_cast<uint32_t>(vc.end - under) : vc.start;
                    } else {
                        const uint64_t rem = (uint64_t{vc.start} + total - vc.pos) % (2ull * len);
                        if (rem < len) {
                            vc.ctrl ^= 0x40u;
                            vc.pos = static_cast<uint32_t>(vc.start + rem);
                        } else {
                            const uint64_t back = rem - len;
                            vc.pos = vc.end > back ? static_cast<uint32_t>(vc.end - back) : vc.start;
                        }
                    }
                }
            }
            continue;
        }

        // Fast path: steady volume (no ramp active), forward wave playback (>95% of S3M/MOD playback).
        if (!ramp_on && (vc.ctrl & 0x40u) == 0) {
            uint32_t pos = vc.pos;
            const uint32_t end = vc.end, start = vc.start;
            const bool loop = (vc.ctrl & 0x08u) != 0, bidir = (vc.ctrl & 0x10u) != 0;
            const bool wave_irq = (vc.ctrl & 0x20u) != 0, rollover = (vc.ramp_ctrl & 0x04u) != 0;
            if (!wide16) {
                for (size_t f = 0; f < frames;) {
                    size_t safe = frames - f;
                    if (pos < end) {
                        if (delta) {
                            const uint64_t avail = (uint64_t{end} - pos + delta - 1u) / delta;
                            if (avail < safe) safe = static_cast<size_t>(avail);
                        }
                    } else {
                        safe = 1u;
                    }
                    const size_t stop = f + safe;
                    for (; f < stop; ++f, pos += delta) {
                        const uint32_t idx = pos >> 9;
                        const int32_t frac = static_cast<int32_t>(pos & 0x1FFu);
                        const int32_t s0 = read8(idx), s1 = read8(idx + 1u);
                        const int32_t sample = s0 + (((s1 - s0) * frac) >> 9);
                        stereo_accum[f * 2u] += (sample * lgain) >> 15;
                        stereo_accum[f * 2u + 1u] += (sample * rgain) >> 15;
                    }
                    if (pos >= end) {
                        if (wave_irq) vc.ctrl |= 0x80u, _irq_status |= kIrqWave;
                        if (loop) {
                            const uint32_t over = (pos - end) % len;
                            if (bidir) {
                                vc.ctrl ^= 0x40u;
                                vc.pos = end > over ? end - over : start;
                                // Finish remaining frames via general path after direction flip.
                                for (size_t g = f; g < frames; ++g) {
                                    if ((vc.ctrl & 0x03u) != 0) break;
                                    const uint32_t j = vc.pos >> 9;
                                    const int32_t fr = static_cast<int32_t>(vc.pos & 0x1FFu);
                                    const int32_t a0 = read8(j), a1 = read8(j + 1u);
                                    const int32_t smp = a0 + (((a1 - a0) * fr) >> 9);
                                    stereo_accum[g * 2u] += (smp * lgain) >> 15;
                                    stereo_accum[g * 2u + 1u] += (smp * rgain) >> 15;
                                    if ((vc.ctrl & 0x40u) == 0) {
                                        vc.pos += delta;
                                        if (vc.pos >= end) {
                                            if (wave_irq) vc.ctrl |= 0x80u, _irq_status |= kIrqWave;
                                            const uint32_t ov = (vc.pos - end) % len;
                                            vc.ctrl ^= 0x40u;
                                            vc.pos = end > ov ? end - ov : start;
                                        }
                                    } else if (vc.pos <= start + delta) {
                                        if (wave_irq) vc.ctrl |= 0x80u, _irq_status |= kIrqWave;
                                        const uint32_t un = (start + delta - vc.pos) % len;
                                        vc.ctrl ^= 0x40u;
                                        vc.pos = start + un;
                                    } else {
                                        vc.pos -= delta;
                                    }
                                }
                                pos = vc.pos;
                                break;
                            }
                            pos = start + over;
                        } else if (!rollover) {
                            pos = end;
                            vc.ctrl |= 0x01u;
                            refresh_active();
                            break;
                        }
                    }
                }
            } else {
                for (size_t f = 0; f < frames;) {
                    size_t safe = frames - f;
                    if (pos < end) {
                        if (delta) {
                            const uint64_t avail = (uint64_t{end} - pos + delta - 1u) / delta;
                            if (avail < safe) safe = static_cast<size_t>(avail);
                        }
                    } else {
                        safe = 1u;
                    }
                    const size_t stop = f + safe;
                    for (; f < stop; ++f, pos += delta) {
                        const uint32_t idx = pos >> 9;
                        const int32_t frac = static_cast<int32_t>(pos & 0x1FFu);
                        const int32_t s0 = read16(idx), s1 = read16(idx + 1u);
                        const int32_t sample = s0 + (((s1 - s0) * frac) >> 9);
                        stereo_accum[f * 2u] += (sample * lgain) >> 15;
                        stereo_accum[f * 2u + 1u] += (sample * rgain) >> 15;
                    }
                    if (pos >= end) {
                        if (wave_irq) vc.ctrl |= 0x80u, _irq_status |= kIrqWave;
                        if (loop) {
                            const uint32_t over = (pos - end) % len;
                            if (bidir) {
                                vc.ctrl ^= 0x40u;
                                vc.pos = end > over ? end - over : start;
                                for (size_t g = f; g < frames; ++g) {
                                    if ((vc.ctrl & 0x03u) != 0) break;
                                    const uint32_t j = vc.pos >> 9;
                                    const int32_t fr = static_cast<int32_t>(vc.pos & 0x1FFu);
                                    const int32_t a0 = read16(j), a1 = read16(j + 1u);
                                    const int32_t smp = a0 + (((a1 - a0) * fr) >> 9);
                                    stereo_accum[g * 2u] += (smp * lgain) >> 15;
                                    stereo_accum[g * 2u + 1u] += (smp * rgain) >> 15;
                                    if ((vc.ctrl & 0x40u) == 0) {
                                        vc.pos += delta;
                                        if (vc.pos >= end) {
                                            if (wave_irq) vc.ctrl |= 0x80u, _irq_status |= kIrqWave;
                                            const uint32_t ov = (vc.pos - end) % len;
                                            vc.ctrl ^= 0x40u;
                                            vc.pos = end > ov ? end - ov : start;
                                        }
                                    } else if (vc.pos <= start + delta) {
                                        if (wave_irq) vc.ctrl |= 0x80u, _irq_status |= kIrqWave;
                                        const uint32_t un = (start + delta - vc.pos) % len;
                                        vc.ctrl ^= 0x40u;
                                        vc.pos = start + un;
                                    } else {
                                        vc.pos -= delta;
                                    }
                                }
                                pos = vc.pos;
                                break;
                            }
                            pos = start + over;
                        } else if (!rollover) {
                            pos = end;
                            vc.ctrl |= 0x01u;
                            refresh_active();
                            break;
                        }
                    }
                }
            }
            vc.pos = pos;
            continue;
        }

        // General path: active volume ramping or backward playback (division-free single-step ramp).
        static constexpr uint32_t kRampDiv[4] = {1, 8, 64, 512};
        const uint32_t r_inc = vc.ramp_rate & 0x3Fu;
        const uint32_t r_div = kRampDiv[(vc.ramp_rate >> 6) & 0x03u];
        const uint32_t r_step_num = r_inc * gf1_rate;
        const uint32_t r_step_den = r_div * rate;
        const uint32_t r_lo = static_cast<uint32_t>(vc.ramp_start) << 8;
        const uint32_t r_hi = static_cast<uint32_t>(vc.ramp_end) << 8;

        for (size_t f = 0; f < frames; ++f) {
            if ((vc.ramp_ctrl & 0x03u) == 0 && r_step_num && r_step_den) {
                vc.ramp_accum += r_step_num;
                if (vc.ramp_accum >= r_step_den) {
                    uint32_t dv = 1u;
                    if (vc.ramp_accum < r_step_den * 2u) {
                        vc.ramp_accum -= r_step_den;
                    } else {
                        dv = vc.ramp_accum / r_step_den;
                        vc.ramp_accum -= dv * r_step_den;
                    }
                    if ((vc.ramp_ctrl & 0x40u) == 0) { // ramp up
                        const uint32_t nv = uint32_t{vc.vol} + dv;
                        if (nv >= r_hi) {
                            if (vc.ramp_ctrl & 0x20u) vc.ramp_ctrl |= 0x80u, _irq_status |= kIrqRamp;
                            if (vc.ramp_ctrl & 0x08u) {
                                if (vc.ramp_ctrl & 0x10u) vc.ramp_ctrl ^= 0x40u, vc.vol = static_cast<uint16_t>(r_hi);
                                else vc.vol = static_cast<uint16_t>(r_lo);
                            } else {
                                vc.vol = static_cast<uint16_t>(r_hi);
                                vc.ramp_ctrl |= 0x01u;
                                refresh_active();
                            }
                        } else {
                            vc.vol = static_cast<uint16_t>(nv);
                        }
                    } else { // ramp down
                        if (vc.vol <= r_lo + dv) {
                            if (vc.ramp_ctrl & 0x20u) vc.ramp_ctrl |= 0x80u, _irq_status |= kIrqRamp;
                            if (vc.ramp_ctrl & 0x08u) {
                                if (vc.ramp_ctrl & 0x10u) vc.ramp_ctrl ^= 0x40u, vc.vol = static_cast<uint16_t>(r_lo);
                                else vc.vol = static_cast<uint16_t>(r_hi);
                            } else {
                                vc.vol = static_cast<uint16_t>(r_lo);
                                vc.ramp_ctrl |= 0x01u;
                                refresh_active();
                            }
                        } else {
                            vc.vol = static_cast<uint16_t>(vc.vol - dv);
                        }
                    }
                    gain = vol_gain(static_cast<uint16_t>(vc.vol >> 4));
                    lgain = (gain * lpan) >> 9;
                    rgain = (gain * rpan) >> 9;
                }
            }

            if ((vc.ctrl & 0x03u) != 0) continue;

            const uint32_t idx = vc.pos >> 9;
            const int32_t frac = static_cast<int32_t>(vc.pos & 0x1FFu);
            const int32_t s0 = wide16 ? read16(idx) : read8(idx);
            const int32_t s1 = wide16 ? read16(idx + 1u) : read8(idx + 1u);
            const int32_t sample = s0 + (((s1 - s0) * frac) >> 9);
            stereo_accum[f * 2u] += (sample * lgain) >> 15;
            stereo_accum[f * 2u + 1u] += (sample * rgain) >> 15;

            if ((vc.ctrl & 0x40u) == 0) { // forward
                vc.pos += delta;
                if (vc.pos >= vc.end) {
                    if (vc.ctrl & 0x20u) vc.ctrl |= 0x80u, _irq_status |= kIrqWave;
                    if (vc.ctrl & 0x08u) {
                        const uint32_t over = (vc.pos - vc.end) % len;
                        if (vc.ctrl & 0x10u) vc.ctrl ^= 0x40u, vc.pos = vc.end > over ? vc.end - over : vc.start;
                        else vc.pos = vc.start + over;
                    } else if (!(vc.ramp_ctrl & 0x04u)) {
                        vc.pos = vc.end;
                        vc.ctrl |= 0x01u;
                        refresh_active();
                    }
                }
            } else { // backward
                if (vc.pos <= vc.start + delta) {
                    const uint32_t under = (vc.start + delta - vc.pos) % len;
                    if (vc.ctrl & 0x20u) vc.ctrl |= 0x80u, _irq_status |= kIrqWave;
                    if (vc.ctrl & 0x08u) {
                        if (vc.ctrl & 0x10u) vc.ctrl ^= 0x40u, vc.pos = vc.start + under;
                        else vc.pos = vc.end > under ? vc.end - under : vc.start;
                    } else if (!(vc.ramp_ctrl & 0x04u)) {
                        vc.pos = vc.start;
                        vc.ctrl |= 0x01u;
                        refresh_active();
                    } else {
                        vc.pos = (vc.pos - delta) & ((kDramBytes << 9) - 1u);
                    }
                } else {
                    vc.pos -= delta;
                }
            }
        }
    }
}

} // namespace vrtl
