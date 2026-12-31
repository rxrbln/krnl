// vrtl: a Sound Blaster 16 with DSP 4.05
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "abi/ring.h"
#include "common/byte_queue.h"
#include "direct_dac.h"
#include "dma.h"
#include "gus.h"
#include "hw/sb16.h"
#include "midi.h"
#include "opl.h"
#include "pit.h"
#include "sb_adpcm.h"
#include "sound_in.h"
#include "sound_out.h"
#include "sync.h"

#include <vector>

namespace vrtl {

class Firmware;
class Machine;

class Sb16 {
public:
    static constexpr uint16_t kBase = 0x220;
    static constexpr char kBlaster[] = "BLASTER=A220 I5 D1 H5 P330 T6"; // for DOS programs

    Sb16(Vm& vm, Dma& dma, Pit* pit = nullptr, Gus* gus = nullptr, Firmware* fw = nullptr, Machine* machine = nullptr);
    ~Sb16();
    static bool available() { return SoundOut::available() || Opl::available(); } // the host has something to play it

    static bool has(uint16_t port) { return (port >= kBase && port < kBase + hw::kSbPorts) || (port >= hw::kAdLibBase && port < hw::kAdLibBase + hw::kOplPorts) || Mpu401::has(port); }
    static bool is_opl(uint16_t port) {
        return (port >= hw::kAdLibBase && port < hw::kAdLibBase + hw::kOplPorts) ||
               (port >= kBase && port < kBase + hw::kOplPorts) || (port == kBase + 8u || port == kBase + 9u);
    }
    static bool is_opl_data(uint16_t port) { return is_opl(port) && (port & 1u) != 0u; }
    bool opl_timers_active() const { return __atomic_load_n(&_opl_timers_flag, __ATOMIC_ACQUIRE); }
    bool dma_active() const { return __atomic_load_n(&_dma_active_flag, __ATOMIC_ACQUIRE); }
    uint32_t dma_channel() const { return __atomic_load_n(&_dma_channel, __ATOMIC_ACQUIRE); }
    void io(uint16_t port, bool in, uint8_t& v, uint64_t now);
    void covox_write(uint8_t v, uint64_t now);
    void write_direct(DirectDac& dac, int32_t level, uint64_t now);
    void notify_speaker(uint64_t now);
    bool notify_speaker_locked(uint64_t now);
    void notify_extra(uint64_t now);
    void notify_extra_locked(uint64_t now);
    void refresh_due_locked() { refresh_atomics_locked(); }
    void wake_worker() { _wake.signal(1); }
    void sync_dma_locked(uint64_t now, bool force = false);
    void stop_worker();

    // Advances guest-visible timers and DMA TC IRQs up to now (software mixing + snd-srv IPC run on audio worker thread).
    void run(uint64_t now);
    uint64_t due() const {
#if defined(__i386__)
        // Avoid x87 fildll/fistpll (which triggers lazy-FPU #NM in VM86) on 32-bit x86.
        uint32_t lo = 0, hi = 0;
        asm volatile("lock cmpxchg8b %2"
                     : "+a"(lo), "+d"(hi)
                     : "m"(*const_cast<uint64_t*>(&_cached_due)), "b"(0u), "c"(0u)
                     : "memory", "cc");
        return (static_cast<uint64_t>(hi) << 32) | lo;
#else
        return __atomic_load_n(&_cached_due, __ATOMIC_ACQUIRE);
#endif
    }
    uint32_t irq_line() const { return __atomic_load_n(&_irq_line, __ATOMIC_ACQUIRE); }
    bool irq() const { return __atomic_load_n(&_irq_flag, __ATOMIC_ACQUIRE); }
    bool single_irq_pending() const { return __atomic_load_n(&_single_irq_flag, __ATOMIC_ACQUIRE); }
    bool gus_irq() const { return __atomic_load_n(&_gus_irq_flag, __ATOMIC_ACQUIRE); }
    uint32_t gus_irq_line() const { return __atomic_load_n(&_gus_irq_line, __ATOMIC_ACQUIRE); }
    Mutex& mutex() { return _audio_mutex; }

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
    void ensure_worker_locked();
    void audio_loop();
    void mix_into_buffer_locked(uint64_t now, uint32_t eff_rate, std::vector<int16_t>& dst, bool sync_dma_now);
    void store_due(uint64_t v) {
#if defined(__i386__)
        // Avoid x87 fildll/fistpll (which triggers lazy-FPU #NM in VM86) on 32-bit x86.
        const uint32_t new_lo = static_cast<uint32_t>(v), new_hi = static_cast<uint32_t>(v >> 32);
        uint32_t old_lo = static_cast<uint32_t>(_cached_due), old_hi = static_cast<uint32_t>(_cached_due >> 32);
        asm volatile("1:\n\t"
                     "lock cmpxchg8b %2\n\t"
                     "jnz 1b"
                     : "+a"(old_lo), "+d"(old_hi), "+m"(_cached_due)
                     : "b"(new_lo), "c"(new_hi)
                     : "memory", "cc");
#else
        __atomic_store_n(&_cached_due, v, __ATOMIC_RELEASE);
#endif
    }
    void refresh_atomics_locked();
    uint64_t compute_due_locked() const;
    bool irq_locked() const { return _interrupts || _mpu_irq || _mpu.irq(); }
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
    Machine* _machine = nullptr;
    abi::IoRing _audio_ring{};
    SoundOut _out;
    Opl _opl;
    MidiPort _midi;
    SoundIn _in;
    Mpu401 _mpu{_midi};
    SbAdpcm _adpcm;
    Mutex _audio_mutex{};
    Event _wake{};
    Thread _thread{};
    bool _worker_started = false;
    bool _worker_quit = false;
    bool _need_start = false;
    std::vector<int16_t> _pcm_queue;
    uint64_t _mix_rest = 0;
    uint64_t _now = 0, _time = 0, _last_sound = 0, _end_grace_until = 0; // _time: played until then
    bool _active = false;
    uint32_t _rate = 0; // of the output
    DirectDac _direct, _covox;

    usr::ByteQueue _answers;
    uint8_t _last_answer = 0, _command = 0, _args[4] = {}, _test = 0;
    uint8_t _e2_value = 0xAA, _e2_count = 0;
    uint32_t _missing = 0, _arg_count = 0;
    bool _resetting = false, _speaker = false, _midi_uart = false;
    bool _midi_reads = false, _midi_interrupts = false, _midi_stamps = false, _mpu_irq = false; // of what comes in
    uint64_t _midi_since = 0;
    uint32_t _sample_rate = 11025;
    uint32_t _block = 1;
    Transfer _transfer;
    bool _right = false; // the next sample is of that side, also when a block has ended between the two
    int32_t _level[2] = {}; // of both sides: the converter holds it between blocks
    bool _single_irq = false;
    uint8_t _interrupts = 0;
    uint32_t _irq_line = 5;

    uint8_t _mixer_index = 0, _mixer[256] = {};
    int32_t _gain[2] = {}; // in 1 / 65536

    alignas(8) uint64_t _cached_due = kNever;
    uint32_t _gus_irq_line = 11;
    uint32_t _dma_channel = 1;
    bool _irq_flag = false;
    bool _gus_irq_flag = false;
    bool _dma_active_flag = false;
    bool _opl_timers_flag = false;
    bool _single_irq_flag = false;
};

} // namespace vrtl
