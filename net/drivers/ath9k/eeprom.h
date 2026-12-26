// AR5416-type EEPROM of the AR9280: layout, band data and transmit power calculation
// Constants and rules from Linux drivers/net/wireless/ath/ath9k/{eeprom.h,eeprom.c,eeprom_def.c}
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stddef.h>
#include <stdint.h>

namespace net::ath9k {

constexpr unsigned kMaxChains = 3;      // the layout is the one of the three chain AR5416
constexpr unsigned kPdGains = 4;
constexpr unsigned kPdPoints = 5;
constexpr unsigned kPdadcValues = 128;
constexpr unsigned kEdges = 8;
constexpr unsigned kCtls = 24;
constexpr uint8_t kChanUnused = 0xFF;
constexpr int kMaxRatePower = 63;       // half dB steps
constexpr int kDefaultPwrTableOffset = -5; // dB
constexpr uint16_t kNoSpur = 0x8000;

struct Le16 {
    uint8_t b[2];
    uint16_t get() const { return static_cast<uint16_t>(b[0] | b[1] << 8); }
};
struct Le32 {
    uint8_t b[4];
    uint32_t get() const { return b[0] | b[1] << 8 | b[2] << 16 | static_cast<uint32_t>(b[3]) << 24; }
};

struct EepBase {
    Le16 length, checksum, version;
    uint8_t op_flags, misc; // op_flags bit 0: 5 GHz, bit 1: 2.4 GHz
    Le16 regdomain[2];
    uint8_t mac[6], rx_mask, tx_mask;
    Le16 rf_silent, bluetooth, device_cap;
    Le32 build;
    uint8_t device_type, pwd_clk_ind, fast_clk_5g, div_chain, rx_gain_type, dac_high_power_5g, open_loop, dac_low_power;
    uint8_t tx_gain_type, rc_chain_mask, desired_scale_cck, pwr_table_offset, frac_n_5g, reserved[21];
};
struct EepModal {
    Le32 ant_ctrl_chain[kMaxChains], ant_ctrl_common;
    uint8_t antenna_gain[kMaxChains], switch_settling, txrx_atten[kMaxChains], rxtx_margin[kMaxChains], adc_desired, pga_desired;
    uint8_t xlna_gain[kMaxChains], tx_end_to_xpa_off, tx_end_to_rx_on, tx_frame_to_xpa_on, thresh62, nf_thresh[kMaxChains];
    uint8_t xpd_gain, xpd, iq_cal_i[kMaxChains], iq_cal_q[kMaxChains], pd_gain_overlap, ob, db, xpa_bias, pwr_decrease_2chain, pwr_decrease_3chain;
    uint8_t tx_frame_to_data, tx_frame_to_pa_on, ht40_power_inc, bsw_atten[kMaxChains], bsw_margin[kMaxChains], settle_ht40;
    uint8_t xatten2_db[kMaxChains], xatten2_margin[kMaxChains], ob_ch1, db_ch1, lna_ctl, misc_bits;
    Le16 xpa_bias_freq[3];
    uint8_t reserved[6];
    struct { Le16 chan; uint8_t low, high; } spur[5];
};
struct EepPier { uint8_t pwr[kPdGains][kPdPoints], vpd[kPdGains][kPdPoints]; };
struct EepOpenLoop { uint8_t pwr[2][kPdPoints], vpd[2][kPdPoints], pcdac[2][kPdPoints], unused[2][kPdPoints]; };
static_assert(sizeof(EepOpenLoop) == sizeof(EepPier));
template <unsigned N> struct EepTarget { uint8_t chan, pwr[N]; };
struct EepEdge { uint8_t chan, ctl; };
struct EepromData {
    EepBase base;
    uint8_t customer[64];
    EepModal modal[2]; // 5 GHz, 2.4 GHz
    uint8_t piers_5g[8], piers_2g[4];
    EepPier cal_5g[kMaxChains][8], cal_2g[kMaxChains][4];
    EepTarget<4> target_5g[8];
    EepTarget<8> target_5g_ht20[8], target_5g_ht40[8];
    EepTarget<4> target_cck[3], target_2g[4];
    EepTarget<8> target_2g_ht20[4], target_2g_ht40[4];
    uint8_t ctl_index[kCtls];
    EepEdge ctl[kCtls][kMaxChains][kEdges];
    uint8_t padding;
};
static_assert(sizeof(EepBase) == 64 && sizeof(EepModal) == 104 && alignof(EepromData) == 1);

// Per chain power of the rates in half dB, before the table offset of the chip is applied.
struct RatePower {
    int ofdm[4];  // 6..24, 36, 48, 54 Mbit/s
    int cck[4];   // 1, 2, 5.5, 11 Mbit/s
    int ht20[8];
    int ht40[8];  // the following only with a secondary channel
    int ext_ofdm, ext_cck; // lowest rate on the secondary channel
};

struct Eeprom {
    EepromData d;

    uint16_t minor() const { return d.base.version.get() & 0xFFF; }
    const EepModal& modal(bool is_2g) const { return d.modal[is_2g]; }
    bool open_loop() const { return minor() >= 19 && d.base.open_loop; }
    bool dac_high_power_5g() const { return minor() >= 20 && d.base.dac_high_power_5g; }
    bool frac_n_5g() const { return minor() >= 22 && d.base.frac_n_5g; }
    int pwr_table_offset() const { return minor() >= 21 ? static_cast<int8_t>(d.base.pwr_table_offset) : kDefaultPwrTableOffset; }

    // read(word index, &value) reads the device. Returns nullptr or what is wrong.
    template <class Read> const char* load(Read&& read) {
        constexpr size_t kStart = 256, kWords = sizeof(EepromData) / 2;
        uint16_t magic = 0;
        if (!read(0, &magic)) return "read error";
        const bool swap = magic == 0x5AA5;
        if (!swap && magic != 0xA55A) return "bad magic";
        auto* p = reinterpret_cast<uint8_t*>(&d);
        for (size_t i = 0; i < kWords; ++i) {
            uint16_t w = 0;
            if (!read(kStart + i, &w)) return "read error";
            p[2 * i + swap] = static_cast<uint8_t>(w);
            p[2 * i + !swap] = static_cast<uint8_t>(w >> 8);
        }
        if (d.base.misc & 1) swap_fields();
        size_t n = d.base.length.get() / 2u;
        if (n > kWords) n = kWords;
        uint16_t sum = 0;
        for (size_t i = 0; i < n; ++i) sum = static_cast<uint16_t>(sum ^ (p[2 * i] | p[2 * i + 1] << 8));
        if (sum != 0xFFFF) return "bad checksum";
        if (d.base.version.get() >> 12 != 0xE || minor() < 1) return "unknown version";
        return nullptr;
    }

    // `limit` is the radiated power in half dB, `chains` the number of transmitting chains, `secondary` the
    // direction of the second 20 MHz channel or 0. The functions below take the center of both channels.
    RatePower rate_power(uint16_t freq, int secondary, unsigned chains, int limit) const;
    // PDADC table and gain boundaries of the power detector for one chain
    void pdadc(uint16_t freq, unsigned chain, uint8_t out[kPdadcValues], uint16_t bounds[kPdGains]) const;
    // Open loop control: power in half dB and the wanted gain of the nearest calibrated channel
    void open_loop_pier(uint16_t freq, unsigned chain, uint8_t* pwr, uint8_t* gain) const;
    unsigned pd_gains(bool is_2g, uint8_t which[kPdGains]) const;

private:
    void swap_fields();
};

} // namespace net::ath9k
