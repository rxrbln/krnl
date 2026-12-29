// vrtl: a Sound Blaster 16 with DSP 4.05
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "common/byte_queue.h"
#include "dma.h"
#include "gus.h"
#include "hw/sb16.h"
#include "midi.h"
#include "opl.h"
#include "pit.h"
#include "sb_adpcm.h"
#include "sound_in.h"
#include "sound_out.h"

namespace vrtl {

class Firmware;

class Sb16 {
public:
    static constexpr uint16_t kBase = 0x220;
    static constexpr char kBlaster[] = "BLASTER=A220 I5 D1 H5 P330 T6"; // for DOS programs

    Sb16(Vm& vm, Dma& dma, Pit* pit = nullptr, Gus* gus = nullptr, Firmware* fw = nullptr);
    static bool available() { return SoundOut::available() || Opl::available(); } // the host has something to play it

    static bool has(uint16_t port) { return (port >= kBase && port < kBase + hw::kSbPorts) || (port >= hw::kAdLibBase && port < hw::kAdLibBase + hw::kOplPorts) || Mpu401::has(port); }
    static bool is_opl(uint16_t port) {
        return (port >= hw::kAdLibBase && port < hw::kAdLibBase + hw::kOplPorts) ||
               (port >= kBase && port < kBase + hw::kOplPorts) || (port == kBase + 8u || port == kBase + 9u);
    }
    bool opl_timers_active() const { return _opl.timers_active(); }
    bool dma_active() const { return _active && _transfer.on && !_transfer.paused; }
    bool single_irq_pending() const { return _single_irq; }
    void io(uint16_t port, bool in, uint8_t& v, uint64_t now);
    void covox_write(uint8_t v, uint64_t now);
    void notify_speaker(uint64_t now);
    void notify_extra(uint64_t now);

    // Plays until now. The next call is due when a block ends.
    void run(uint64_t now);
    uint64_t due() const;
    uint32_t irq_line() const { return _irq_line; }
    bool irq() const { return _interrupts || _mpu_irq || _mpu.irq(); }

private:
    struct Transfer {
        bool on = false, paused = false, record = false, automatic = false, wide = false, is_signed = false, stereo = false;
        uint32_t packed = 1;           // samples in a byte, more than one of ADPCM; 0: silence without data
        uint32_t block = 0, left = 0;  // units of the DMA channel
        uint32_t samples() const { return stereo ? 2 : 1; }
    };

    void reset();
    void command(uint8_t v);
    uint32_t arguments(uint8_t command) const;
    void carry_out(uint64_t now);
    void begin(const Transfer& t, uint32_t units, uint32_t rate);
    void activate(uint32_t rate);
    static constexpr size_t kMaxAnswers = 256;
    void answer(uint8_t v) {
        if (_answers.size() < kMaxAnswers) (void)_answers.append(&v, 1);
    }
    void end_block();
    void make(int16_t* to, uint32_t frames);
    void frame(int32_t* sides); // the next one by DMA
    void record();
    void take_midi();
    uint32_t channel(bool wide) const;
    void mixer_write(uint8_t v);
    void mixer_defaults();
    void set_gains();
    int32_t gain(uint32_t source, uint32_t side) const; // source: the register of its left side

    Dma& _dma;
    Pit* _pit = nullptr;
    Gus* _gus = nullptr;
    Firmware* _fw = nullptr;
    SoundOut _out;
    Opl _opl;
    MidiPort _midi;
    SoundIn _in;
    Mpu401 _mpu{_midi};
    SbAdpcm _adpcm;
    uint64_t _now = 0, _time = 0, _last_sound = 0, _end_grace_until = 0, _covox_until = 0; // _time: played until then
    bool _active = false;
    uint32_t _rate = 0; // of the output
    int32_t _covox_level = 0;

    usr::ByteQueue _answers;
    uint8_t _last_answer = 0, _command = 0, _args[4] = {}, _test = 0;
    uint8_t _e2_value = 0xAA, _e2_count = 0;
    uint32_t _missing = 0, _arg_count = 0;
    bool _resetting = false, _speaker = false, _midi_uart = false;
    bool _midi_reads = false, _midi_interrupts = false, _midi_stamps = false, _mpu_irq = false; // of what comes in
    uint64_t _midi_since = 0;
    uint32_t _sample_rate = 11025;
    bool _by_constant = false; // set by a time constant, for all channels together
    uint32_t _block = 1;
    Transfer _transfer;
    bool _right = false; // the next sample is of that side, also when a block has ended between the two
    int32_t _level[2] = {}; // of both sides: the converter holds it between blocks
    bool _single_irq = false;
    uint8_t _interrupts = 0;
    uint32_t _irq_line = 5;

    uint8_t _mixer_index = 0, _mixer[256] = {};
    int32_t _gain[2] = {}; // in 1 / 65536
};

} // namespace vrtl
