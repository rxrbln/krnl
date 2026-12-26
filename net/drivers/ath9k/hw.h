// Atheros AR9280 (Merlin 2.0): reset, channel, power and calibration, without DMA rings
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stdint.h>

#include "abi/endian.h"
#include "drivers/ath9k/eeprom.h"
#include "drivers/ath9k/regs.h"

namespace net::ath9k {

#ifdef KRNL_HOST_TEST // tests/host/ath9k-test models the registers
uint32_t r32(uintptr_t b, uintptr_t o);
void w32(uintptr_t b, uintptr_t o, uint32_t v);
void delay_us(uint32_t us);
#else
inline uint32_t r32(uintptr_t b, uintptr_t o) {
    return abi::le32_to_cpu(*reinterpret_cast<const volatile uint32_t*>(b + o));
}
inline void w32(uintptr_t b, uintptr_t o, uint32_t v) {
    *reinterpret_cast<volatile uint32_t*>(b + o) = abi::cpu_to_le32(v);
}
inline void delay_us(uint32_t us) {
    for (uint32_t i = 0; i < us * 100u; ++i) {
#if defined(__i386__) || defined(__x86_64__)
        asm volatile("pause" ::: "memory");
#else
        asm volatile("" ::: "memory");
#endif
    }
}
#endif

struct RegVal;

struct Hw {
    uintptr_t mmio = 0;
    uint32_t  srev = 0;
    Eeprom    eep;
    uint8_t   mac[6]{};
    uint8_t   tx_chainmask = 0, rx_chainmask = 0;
    bool      has_2ghz = false, has_5ghz = false;
    uint16_t  freq = 0;          // primary 20 MHz channel
    int8_t    secondary = 0;     // direction of the second one with 40 MHz, or 0
    uint8_t   tx_trigger = 8;    // FIFO level that starts a frame, in 64 bytes
    int       max_power = 0;     // half dB, highest rate on this channel
    bool      cal_failed = false;

    // noise floor of each chain, then of each on the secondary channel; median of the last readings
    static constexpr unsigned kNfHistory = 5;
    int16_t   nf_history[4][kNfHistory]{};
    int16_t   nf[4]{};
    uint8_t   nf_next = 0, nf_ignore = 0;

    // open loop power control
    static constexpr unsigned kGainSteps = 22;
    uint8_t   gain[kGainSteps]{};
    int       init_pdadc = 0, pdadc_delta = 0;

    // Wakes the chip up and reads its EEPROM. Returns nullptr or what failed.
    const char* start(uintptr_t regs);
    // Resets the chip onto a channel; receive and transmit DMA are off afterwards.
    bool set_channel(uint16_t freq_mhz, int second = 0);
    // To be called every 30 s: noise floor and temperature
    void calibrate();
    // Receiver mismatch, measured on the frames that arrive. To be called about once a second, true if all is done.
    bool run_calibration();
    void start_calibration() { start_cal(secondary ? Cal::AdcGain : Cal::Iq); }
    // After a frame ran out of data. False at the highest level
    bool raise_tx_trigger();
    // Level of the radio switch, if the board connects one to the chip
    bool has_rfkill() const { return eep.d.base.rf_silent.get() & 1; }
    bool rfkill_blocked() const;

private:
    enum class Cal : uint8_t { Iq, AdcGain, AdcDc, Done }; // the first three as in kArPhyCalMode
    Cal       cal = Cal::Done;
    uint8_t   cal_waits = 0;
    bool      nf_pending = false; // the first one after a reset

    uint32_t rd(uintptr_t r) const { return r32(mmio, r); }
    void wr(uintptr_t r, uint32_t v) const { w32(mmio, r, v); }
    void rmw(uintptr_t r, uint32_t clear, uint32_t set) const { wr(r, (rd(r) & ~clear) | set); }
    void field(uintptr_t r, uint32_t mask, uint32_t v) const { rmw(r, mask, v * (mask & -mask) & mask); }
    void analog(uintptr_t r, uint32_t mask, uint32_t v) const { field(r, mask, v); delay_us(100); }
    uint16_t center() const { return static_cast<uint16_t>(freq + 10 * secondary); }
    int clock() const { return secondary ? 88 : 44; } // MHz in both bands, 5 GHz runs with the fast clock
    bool wait(uintptr_t r, uint32_t mask, uint32_t val, uint32_t timeout_us) const;
    template <unsigned N> void table(const RegVal (&t)[N]) const;

    bool awake() const;
    bool reset_power_on() const;
    bool reset_mac(bool cold) const;
    void init_tables(bool is_2g);
    void set_chain_masks() const;
    void set_power(bool is_2g);
    void set_delta_slope() const;
    void mitigate_spur(bool is_2g) const;
    void set_board(bool is_2g) const;
    void set_synth(bool is_2g) const;
    void init_mac(bool is_2g) const;
    void init_queues() const;
    void load_nf(const int16_t (&value)[4]) const;
    void take_nf();
    void start_cal(Cal kind);
    void correct_iq(unsigned chain, const uint32_t (&m)[4]) const;
    void correct_adc_gain(unsigned chain, const uint32_t (&m)[4]) const;
    void correct_adc_dc(unsigned chain, const uint32_t (&m)[4]) const;
    void start_nf(bool update) const;
};

} // namespace net::ath9k
