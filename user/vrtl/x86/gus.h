// vrtl: Gravis UltraSound (GUS) GF1 32-voice wavetable synthesizer
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "clock.h"
#include "dma.h"

#include <stddef.h>
#include <stdint.h>
#include <vector>

namespace vrtl {

class Gus {
public:
    static constexpr uint16_t kBase = 0x240;
    static constexpr uint32_t kDramBytes = 1024u * 1024u;
    static constexpr char kUltrasnd[] = "ULTRASND=240,1,1,11,5";

    static bool has(uint16_t port) {
        return (port >= kBase && port < kBase + 0x10u) || (port >= kBase + 0x100u && port < kBase + 0x108u);
    }

    bool io(uint16_t port, bool in, uint8_t& v, Dma& dma, uint64_t now);
    void tick(uint64_t now);
    uint64_t due() const;
    bool active() const { return _active; }
    bool needs_now(uint16_t port, bool in) const {
        if (_timer_run) return true;
        if (in) return false;
        if (port == kBase + 0x09u) return true;
        return port == kBase + 0x105u && (_reg_sel == 0x46u || _reg_sel == 0x47u);
    }
    bool take_deadline_changed() {
        const bool c = _deadline_changed;
        _deadline_changed = false;
        return c;
    }
    bool irq() const { return (_reset & 0x04u) != 0 && _irq_status != 0; }
    uint32_t irq_line() const { return _gf1_irq; }
    void mix(int32_t* stereo_accum, size_t frames, uint32_t rate);

private:
    struct Voice {
        uint8_t ctrl = 0x03;      // bits 0-1 stopped
        uint8_t ramp_rate = 0;
        uint8_t ramp_start = 0;
        uint8_t ramp_end = 0;
        uint8_t ramp_ctrl = 0x03; // bits 0-1 stopped
        uint8_t pan = 7;          // center
        uint16_t freq = 0;        // 6.10 fixed-point (0x0400 = 1.0)
        uint16_t vol = 0;         // 12.4 logarithmic volume
        uint32_t start = 0;       // 20.9 fixed-point sample address
        uint32_t end = 0;         // 20.9 fixed-point sample address
        uint32_t pos = 0;         // 20.9 fixed-point current position
        uint32_t ramp_accum = 0;  // sub-step accumulator for volume ramps
    };

    void ensure_dram();
    void reset_chip();
    void write_reg(uint8_t reg, uint16_t val, bool wide, Dma& dma, uint64_t now);
    uint16_t read_reg(uint8_t reg);
    uint8_t read_irq_source();
    void refresh_voice_irqs();
    void refresh_active();
    void run_dma(Dma& dma);
    int32_t sample_at(uint32_t addr, bool wide16) const;
    static int32_t vol_gain(uint16_t vol12);

    std::vector<uint8_t> _dram; // lazily allocated 1 MiB on first GUS port write
    Voice _voices[32]{};
    uint8_t _active_voices = 14;
    uint8_t _voice = 0;
    uint8_t _reg_sel = 0;
    uint8_t _data_lo = 0;
    uint8_t _bus_latch = 0xFF;
    bool _data_lo_valid = false;
    uint8_t _mix_ctrl = 0x0B;
    uint8_t _reg_ctrl = 0;
    uint8_t _reset = 0;
    uint8_t _irq_status = 0;
    uint8_t _dma_ctrl = 0;
    uint8_t _sample_ctrl = 0;
    uint8_t _joy_trim = 0;
    uint8_t _midi_ctrl = 0;
    uint8_t _timer_idx = 0;
    uint8_t _timer_ctrl = 0;
    uint8_t _timer_stat = 0;
    uint8_t _timer1_val = 0, _timer2_val = 0;
    uint8_t _timer_run = 0; // bit 0 = T1 running, bit 1 = T2 running
    uint16_t _dma_addr = 0;
    uint32_t _dram_addr = 0;
    uint32_t _dma_ch = 1;
    uint32_t _gf1_irq = 11;
    uint32_t _midi_irq = 5;
    bool _dma_tc = false;
    bool _active = false;
    bool _deadline_changed = false;
    uint64_t _timer1_due = kNever, _timer2_due = kNever;
};

} // namespace vrtl
