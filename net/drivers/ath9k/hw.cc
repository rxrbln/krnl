// Atheros AR9280 (Merlin 2.0): reset, channel, power and calibration
// Sequence and values from Linux drivers/net/wireless/ath/ath9k/{hw.c,ar5008_phy.c,ar9002_*.c,calib.c,eeprom_def.c};
// tests/host/ath9k-test holds the register state that Linux reaches.
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/ath9k/hw.h"
#include "drivers/ath9k/initvals.h"

namespace net::ath9k {
namespace {

constexpr uintptr_t kChain = 0x1000; // from the registers of one chain to those of the next
constexpr int kPowerLimit = 40;      // 20 dBm, allowed everywhere on the channels that are used
constexpr int16_t kNfNominal = -112;
constexpr uintptr_t kNfReg[4] = {kArPhyCca, kArPhyCh1Cca, kArPhyExtCca, kArPhyCh1ExtCca};

uint32_t rates(int a, int b, int c, int d) {
    auto f = [](int v) { return static_cast<uint32_t>(v & 0x3F); };
    return f(a) | f(b) << 8 | f(c) << 16 | f(d) << 24;
}

} // namespace

bool Hw::wait(uintptr_t r, uint32_t mask, uint32_t val, uint32_t timeout_us) const {
    for (uint32_t i = 0; i < timeout_us; i += 10u) {
        if ((rd(r) & mask) == val) return true;
        delay_us(10);
    }
    return (rd(r) & mask) == val;
}

template <unsigned N> void Hw::table(const RegVal (&t)[N]) const {
    for (const RegVal& e : t) {
        wr(e.reg, e.val);
        if (e.reg >= 0x7800u && e.reg < 0x78A0u) delay_us(100);
    }
}

bool Hw::awake() const {
    rmw(kArRtcForceWake, 0, kArRtcForceWakeEn);
    delay_us(50);
    if (!wait(kArRtcStatus, kArRtcStatusMask, kArRtcStatusOn, 10000u)) return false;
    rmw(kArStaId1, kArStaId1PwrSav, 0);
    return true;
}

bool Hw::reset_mac(bool cold) const {
    wr(kArRtcForceWake, kArRtcForceWakeEn | kArRtcForceWakeInt);
    if (rd(kArIntrSyncCause) & (kArSyncLocalTimeout | kArSyncCplTimeout)) {
        wr(kArIntrSyncEnable, 0);
        wr(kArRc, kArRcHostif | kArRcAhb);
    } else {
        wr(kArRc, kArRcAhb);
    }
    wr(kArRtcRc, kArRtcRcMacWarm | (cold ? kArRtcRcMacCold : 0u));
    delay_us(100);
    wr(kArRtcRc, 0);
    if (!wait(kArRtcRc, kArRtcRcMacWarm | kArRtcRcMacCold, 0, 100000u)) return false;
    wr(kArRc, 0);
    return true;
}

bool Hw::reset_power_on() const {
    wr(kArRtcForceWake, kArRtcForceWakeEn | kArRtcForceWakeInt);
    wr(kArRc, kArRcAhb);
    wr(kArRtcReset, 0);
    delay_us(10);
    wr(kArRc, 0);
    wr(kArRtcReset, 1);
    return wait(kArRtcStatus, kArRtcStatusMask, kArRtcStatusOn, 100000u) && reset_mac(false);
}

const char* Hw::start(uintptr_t regs) {
    mmio = regs;
    srev = rd(kArSrev);
    if (srev == 0xFFFFFFFFu) return "no answer";
    if (!reset_power_on() || !awake()) return "reset failed";
    wr(kArWa, kAr9280WaDefault);
    table(kAr9280PcieSerdes);
    delay_us(1000);

    const char* err = eep.load([&](size_t word, uint16_t* out) {
        (void)rd(kAr5416EepromOff + (word << 2));
        if (!wait(kArEepromStData, kArEepromStBusy | kArEepromStProt, 0, 100000u)) return false;
        *out = static_cast<uint16_t>(rd(kArEepromStData) & kArEepromStValMask);
        return true;
    });
    if (err) return err;
    const EepBase& b = eep.d.base;
    __builtin_memcpy(mac, b.mac, sizeof(mac));
    has_5ghz = b.op_flags & 1;
    has_2ghz = b.op_flags & 2;
    rx_chainmask = b.rx_mask & 3 ? b.rx_mask & 3 : 1;
    tx_chainmask = b.tx_mask & 3 ? b.tx_mask & 3 : 1;
    return has_2ghz || has_5ghz ? nullptr : "both bands disabled";
}

bool Hw::rfkill_blocked() const {
    const uint16_t v = eep.d.base.rf_silent.get();
    const unsigned pin = v >> 2 & 7;
    const bool level = rd(kArGpioInOut) >> (kArGpioInShift + pin) & 1;
    return (v & 1) && level == !!(v & 2);
}

void Hw::init_tables(bool is_2g) {
    const EepBase& b = eep.d.base;
    wr(kArPhyTest, 7u);
    wr(kArPhyAdcSerCtl, 1u);
    wr(kArPhyAdcSerCtl, 0u);
    // The 5 GHz receive gain is the same for all types.
    const uint8_t rx_type = eep.minor() >= 17 ? b.rx_gain_type : 2;
    const bool high_power = eep.minor() >= 19 && b.tx_gain_type == 1;
    if (is_2g) {
        table(kAr9280Modes2g);
        if (rx_type == 0) table(kAr9280RxGain23dB2g);
        else if (rx_type == 1) table(kAr9280RxGain13dB2g);
        else table(kAr9280RxGain2g);
        if (high_power) table(kAr9280TxGainHigh2g);
        else table(kAr9280TxGain2g);
    } else {
        table(kAr9280Modes5g);
        table(kAr9280RxGain5g);
        if (high_power) table(kAr9280TxGainHigh5g);
        else table(kAr9280TxGain5g);
    }
    table(kAr9280Common);
    if (!is_2g) table(kAr9280FastClock5g);
    if (secondary && is_2g) table(kAr9280Ht40At2g);
    if (secondary && !is_2g) table(kAr9280Ht40At5g);
}

void Hw::set_chain_masks() const {
    wr(kArPhyRxChainmask, rx_chainmask);
    wr(kArPhyCalChainmask, rx_chainmask);
    wr(kArSelfGenMask, tx_chainmask);
}

void Hw::set_power(bool is_2g) {
    const EepModal& m = eep.modal(is_2g);
    const unsigned chains = tx_chainmask == 3 ? 2 : 1;
    RatePower p = eep.rate_power(freq, secondary, chains, kPowerLimit);

    uint8_t which[kPdGains]{};
    const unsigned gains = eep.pd_gains(is_2g, which);
    field(kArPhyTpcrg1, 0x0000C000u, (gains - 1) & 3u);
    field(kArPhyTpcrg1, 0x00030000u, which[0]);
    field(kArPhyTpcrg1, 0x000C0000u, which[1]);
    field(kArPhyTpcrg1, 0x00300000u, which[2]);

    const bool open_loop = eep.open_loop();
    if (open_loop) {
        for (unsigned i = 0; i < kGainSteps; ++i) gain[i] = static_cast<uint8_t>(rd(kArPhyTxGainTbl + i * 4) >> 12 & 0x7F);
        pdadc_delta = 0;
        if (is_2g) init_pdadc = reinterpret_cast<const EepOpenLoop*>(eep.d.cal_2g[0])->vpd[0][0];
    }
    for (unsigned chain = 0; chain < 2; ++chain) {
        if (!(eep.d.base.tx_mask >> chain & 1)) continue;
        uint8_t curve[kPdadcValues];
        uint32_t bounds32;
        if (open_loop) {
            uint8_t pwr, want, step = 0;
            eep.open_loop_pier(center(), chain, &pwr, &want);
            while (step < kGainSteps - 1 && want > gain[step]) ++step;
            field(kArPhyTxPwrCtrl6, 0x03000000u, 3);
            field(kArPhyTxPwrCtrl6 + kChain, 0x03000000u, 3);
            field(kArPhyTxPwrCtrl7, 0x01F80000u, step);
            const int shift = (eep.pwr_table_offset() - kDefaultPwrTableOffset) * 2;
            for (int i = 0; i < static_cast<int>(kPdadcValues); ++i) curve[i] = i + (i < static_cast<int>(kPdadcValues) - shift ? shift : 0) < pwr / 2 ? 0 : 0xFF;
            bounds32 = 6u | 0x38u << 4 | 0x38u << 10 | 0x38u << 16 | 0x38u << 22;
        } else {
            uint16_t b[kPdGains];
            eep.pdadc(center(), chain, curve, b);
            bounds32 = (m.pd_gain_overlap & 0xFu) | (b[0] & 0x3Fu) << 4 | (b[1] & 0x3Fu) << 10 | (b[2] & 0x3Fu) << 16 | (b[3] & 0x3Fu) << 22;
        }
        wr(kArPhyTpcrg5 + chain * kChain, bounds32);
        for (unsigned i = 0; i < kPdadcValues; i += 4)
            wr(kArPhyPdadc + chain * kChain + i, curve[i] | curve[i + 1] << 8 | curve[i + 2] << 16 | static_cast<uint32_t>(curve[i + 3]) << 24);
    }

    max_power = 0;
    const int offset = -2 * eep.pwr_table_offset();
    auto finish = [&](int& v, int less) {
        if (v > max_power) max_power = v;
        v += offset - less;
    };
    for (int& v : p.ofdm) finish(v, 0);
    for (int& v : p.ht20) finish(v, 0);
    for (int& v : p.cck) finish(v, open_loop ? 2 : 0);
    if (secondary) {
        for (int& v : p.ht40) finish(v, 0);
        finish(p.ext_ofdm, 0);
        const int less = open_loop && is_2g ? 2 : 0, more = eep.minor() >= 2 ? m.ht40_power_inc : 2;
        finish(p.ext_cck, less);
        wr(kArPhyPowerRate7, rates(p.ht40[0] + more, p.ht40[1] + more, p.ht40[2] + more, p.ht40[3] + more));
        wr(kArPhyPowerRate8, rates(p.ht40[4] + more, p.ht40[5] + more, p.ht40[6] + more, p.ht40[7] + more));
        wr(kArPhyPowerRate9, rates(p.ht40[0] - less, p.ht40[0], p.ext_cck, p.ext_ofdm));
    }
    wr(kArPhyPowerRate1, rates(p.ofdm[0], p.ofdm[0], p.ofdm[0], p.ofdm[0]));
    wr(kArPhyPowerRate2, rates(p.ofdm[0], p.ofdm[1], p.ofdm[2], p.ofdm[3]));
    if (is_2g) {
        wr(kArPhyPowerRate3, rates(p.cck[0], p.ofdm[0], p.cck[1], p.cck[1]));
        wr(kArPhyPowerRate4, rates(p.cck[2], p.cck[2], p.cck[3], p.cck[3]));
    }
    wr(kArPhyPowerRate5, rates(p.ht20[0], p.ht20[1], p.ht20[2], p.ht20[3]));
    wr(kArPhyPowerRate6, rates(p.ht20[4], p.ht20[5], p.ht20[6], p.ht20[7]));
    wr(kArPhyPowerSub, (m.pwr_decrease_3chain & 0x3Fu) << 6 | (m.pwr_decrease_2chain & 0x3Fu));
    wr(kArPhyPowerRateMax, kMaxRatePower);
}

void Hw::set_delta_slope() const {
    auto split = [](uint32_t coef, uint32_t* man, uint32_t* exp) {
        const int e = 14 - ((31 - __builtin_clz(coef)) - 24);
        *man = (coef + (1u << (24 - e - 1))) >> (24 - e);
        *exp = static_cast<uint32_t>(e - 16);
    };
    uint32_t man, exp;
    const uint32_t coef = 0x64000000u / center();
    split(coef, &man, &exp);
    field(kArPhyTiming3, 0xFFFE0000u, man);
    field(kArPhyTiming3, 0x0001E000u, exp);
    split(9u * coef / 10u, &man, &exp);
    field(kArPhyHalfGi, 0x0007FFF0u, man);
    field(kArPhyHalfGi, 0x0000000Fu, exp);
}

void Hw::mitigate_spur(bool is_2g) const {
    rmw(kArPhyForceClkenCck, 0x40u, 0);
    const int reach = secondary ? 19 : 10;
    int spur = 0;
    bool found = false;
    for (const auto& s : eep.modal(is_2g).spur) {
        if (s.chan.get() == kNoSpur) break;
        spur = s.chan.get() / 10 + (is_2g ? 2300 : 4900) - center();
        if ((found = spur > -reach && spur < reach)) break;
    }
    if (!found) return;

    rmw(kArPhyTimingCtrl4, 0, 0xF0000000u); // spur RSSI and filter, channel and pilot mask
    wr(kArPhySpurReg, 0xFFu << 18 | 0x20000u | 0xFFu << 9 | 0x100u | 40u);
    const uint32_t phase = static_cast<uint32_t>(spur * (secondary ? 262144 : 524288) / 10) & 0xFFFFFu;
    const int offset = !secondary ? spur : spur < 0 ? spur + 10 : spur - 10; // from the center of its 20 MHz
    const uint32_t step = static_cast<uint32_t>(offset * 2048 / (is_2g ? 44 : 40)) & 0x3FFu;
    wr(kArPhyTiming11, 0x40000000u | step << 20 | phase);
    wr(kArPhySfcorrExt, secondary && spur < 0 ? 1u << 28 : 0u);

    // Carriers within one bin of the spur are masked, positions in 1/100 carrier.
    const int bin = spur * 320;
    static constexpr uint16_t kPilot[4] = {0x9980, 0x9984, 0xA3B0, 0xA3B4}, kChannel[4] = {0x9998, 0x999C, 0x99D4, 0x99D8};
    int at = -6000;
    for (unsigned i = 0; i < 4; ++i) {
        uint32_t mask = 0;
        for (unsigned bit = 0; bit < 30; ++bit, at += 100)
            if (at > bin - 100 && at < bin + 100) mask |= 1u << bit;
        if (i == 1) at += 100; // carrier 0
        wr(kPilot[i], mask);
        wr(kChannel[i], mask);
    }
    auto near = [&](int carrier) -> uint32_t { // of the Viterbi decoder
        const int off = carrier * 100 - bin;
        return off > -75 && off < 75;
    };
    // Each register holds two bits for up to 16 carriers, the first one in the highest place.
    auto mask = [&](uint16_t r1, uint16_t r2, unsigned top, auto&& carrier) {
        uint32_t v = 0;
        for (unsigned i = 0; i <= top; ++i) v |= near(carrier(static_cast<int>(i))) << (2 * (top - i));
        wr(r1, v);
        wr(r2, v);
    };
    mask(0x9900, 0xA3A0, 15, [](int i) { return -(46 + i); });
    // Two of the following registers repeat carriers, as in the vendor code.
    mask(0x9904, 0xA3A4, 14, [](int i) { return i == 7 ? -48 : -(31 + i); });
    static constexpr int8_t kM16[16] = {16, 16, 18, 18, 20, 20, 22, 22, 24, 24, 25, 26, 27, 28, 29, 30};
    mask(0x9908, 0xA3A8, 15, [](int i) { return -kM16[i]; });
    mask(0x990C, 0xA3AC, 15, [&](int i) { return i ? -i : 1000; }); // carrier 0 counts as positive
    mask(0x9988, 0xA3B8, 14, [](int i) { return 15 - i; });
    mask(0x998C, 0xA3BC, 14, [](int i) { return 30 - i; });
    mask(0x9990, 0xA3C0, 14, [](int i) { return 45 - i; });
    mask(0x9994, 0xA3C4, 15, [](int i) { return 61 - i; });
}

void Hw::set_board(bool is_2g) const {
    const EepModal& m = eep.modal(is_2g);
    const unsigned minor = eep.minor();
    wr(kArPhySwitchCom, m.ant_ctrl_common.get() & 0xFFFFu);
    for (unsigned c = 0; c < 2; ++c) {
        const uintptr_t o = c * kChain;
        wr(kArPhySwitchCh0 + o, m.ant_ctrl_chain[c].get());
        field(kArPhyTimingCtrl4 + o, 0x7E0u, m.iq_cal_i[c]);
        field(kArPhyTimingCtrl4 + o, 0x01Fu, m.iq_cal_q[c]);
        uint32_t atten = is_2g ? 23 : 44;
        if (minor >= 3) {
            atten = m.txrx_atten[c];
            field(kArPhyGain2Ghz + o, 0x0001F000u, m.bsw_margin[c]);
            field(kArPhyGain2Ghz + o, 0x0000003Fu, m.bsw_atten[c]);
            field(kArPhyGain2Ghz + o, 0x003E0000u, m.xatten2_margin[c]);
            field(kArPhyGain2Ghz + o, 0x00000FC0u, m.xatten2_db[c]);
        }
        field(kArPhyRxGain + o, 0x00003F80u, atten);
        field(kArPhyRxGain + o, 0x001FC000u, m.rxtx_margin[c]);
    }
    // output stage bias of both chains
    if (is_2g) {
        analog(kArAnRf2g1Ch0, 0x03800000u, m.ob);
        analog(kArAnRf2g1Ch0, 0x1C000000u, m.db);
        analog(kArAnRf2g1Ch1, 0x03800000u, m.ob_ch1);
        analog(kArAnRf2g1Ch1, 0x1C000000u, m.db_ch1);
    } else {
        analog(kArAnRf5g1Ch0, 0x00070000u, m.ob);
        analog(kArAnRf5g1Ch0, 0x00380000u, m.db);
        analog(kArAnRf5g1Ch1, 0x00070000u, m.ob_ch1);
        analog(kArAnRf5g1Ch1, 0x00380000u, m.db_ch1);
    }
    analog(kArAnTop2, 0xC0000000u, m.xpa_bias);
    analog(kArAnTop2, kArAnTop2LocalBias, m.lna_ctl >> 5 & 1);
    field(kArPhyXpaCfg, 1u, m.lna_ctl >> 6 & 1);

    field(kArPhySettling, 0x00003F80u, secondary && minor >= 3 ? m.settle_ht40 : m.switch_settling);
    field(kArPhyDesiredSz, 0x000000FFu, m.adc_desired);
    wr(kArPhyRfCtl4, m.tx_end_to_xpa_off * 0x01010000u | m.tx_frame_to_xpa_on * 0x00000101u);
    field(kArPhyRfCtl3, 0x00FF0000u, m.tx_end_to_rx_on);
    field(kArPhyCca, 0x000FF000u, m.thresh62);
    field(kArPhyExtCca0, 0x000000FFu, m.thresh62);
    if (minor >= 2) {
        field(kArPhyRfCtl2, 0x000000FFu, m.tx_frame_to_data);
        field(kArPhyRfCtl2, 0x0000FF00u, m.tx_frame_to_pa_on);
    }
    if (minor >= 19) field(kArPhyCckTxCtrl, 0x0000000Cu, m.misc_bits);
    if (minor >= 20) {
        const EepBase& b = eep.d.base;
        field(kArAnTop1, 0x00040000u, !is_2g && b.dac_high_power_5g ? 0 : b.dac_low_power);
        delay_us(100);
        field(kArPhyFrameCtl, 0x00000038u, m.misc_bits >> 2);
        field(kArPhyTxPwrCtrl9, 0x00007C00u, b.desired_scale_cck);
    }
}

void Hw::set_synth(bool is_2g) const {
    const uint32_t mhz = center();
    uint32_t v = rd(kArPhySynthCtrl) & 0xC0000000u;
    if (is_2g) {
        const uint32_t cck = rd(kArPhyCckTxCtrl) & ~0x10u;
        wr(kArPhyCckTxCtrl, mhz == 2484 ? cck | 0x10u : cck);
        v |= kArPhySynthBmode | kArPhySynthFrac | (mhz << 16) / 15u;
    } else {
        const uint32_t sel = eep.frac_n_5g() ? 0 : mhz % 20 == 0 ? 3 : mhz % 10 == 0 ? 2 : 0;
        uint32_t ref_div = 1;
        if (sel) {
            ref_div = 24;
            const uint32_t ndiv = mhz * (ref_div >> sel) / 60u;
            v |= sel << 26 | (ndiv & 0x1FFu) << 17 | (ndiv & ~0x1FFu) * 2;
        } else {
            v |= kArPhySynthFrac | (mhz << 15) / 15u;
        }
        analog(kArAnSynth9, kArAnSynth9RefdivaMask, ref_div);
    }
    wr(kArPhySynthCtrl, v);
}

void Hw::init_queues() const {
    for (uint32_t i = 0; i < 10; ++i) wr(kArDQcuMaskBase + i * 4, 1u << i);
    wr(kArDLclIfsBase, 2u << 20 | 1023u << 10 | 15u); // AIFS, CWmax, CWmin
    wr(kArDRetryLimBase, 32u << 14 | 32u << 8 | 10u);  // long, short per station, short per frame
    wr(kArQMiscBase, 0x800u);                          // early termination
    wr(kArDMiscBase, 0x1102u);                         // backoff per fragment
    wr(kArDChntmBase, 0);
    wr(kArQCbrcfgBase, 0);
    wr(kArQRdytimeBase, 0);
}

void Hw::init_mac(bool is_2g) const {
    const uint32_t lo = mac[0] | mac[1] << 8 | mac[2] << 16 | static_cast<uint32_t>(mac[3]) << 24;
    wr(kArStaId0, lo);
    wr(kArStaId1, mac[4] | mac[5] << 8 | kArStaId1RtsUseDef | kArStaId1KsrchMode | kArStaId1CrptMic | kArStaId1PreserveSeq | kArStaId1McastKsrch);
    wr(kArBssMskL, 0xFFFFFFFFu);
    wr(kArBssMskU, 0x0000FFFFu);
    wr(kArBssId0, 0);
    wr(kArBssId1, 0);
    wr(kArDefAntenna, 1);
    wr(kArIsr, 0xFFFFFFFFu);
    wr(kArRssiThr, 0x700u);
    wr(kArMcastFil0, 0xFFFFFFFFu);
    wr(kArMcastFil1, 0xFFFFFFFFu);
    // net/wifi does the encryption: no keys
    for (uint32_t i = 0; i < 128u * 8u; ++i) wr(kArKeyTable0 + i * 4, i % 8 == 5 ? kArKeyTypeNone : 0);

    // Atheros quality of service defaults
    wr(kArMicQosControl, 0x100AAu);
    wr(kArMicQosSelect, 0x3210u);
    wr(kArQosNoAck, 0x52u);
    wr(kArTxopX, 0xFFu);
    for (uintptr_t r = kArTxop0To3; r <= kArTxop0To3 + 12; r += 4) wr(r, 0xFFFFFFFFu);

    // SIFS, slot and timeouts in clocks; 64 us for the acknowledge at 2.4 GHz avoids early timeouts
    rmw(kArPcuMisc, 0, kArPcuMicNewLoc);
    const uint32_t mhz = static_cast<uint32_t>(clock()), eifs = rd(kArDGblIfsEifs) / mhz, slot = 9, sifs = is_2g ? 10 : 16;
    const uint32_t ack = is_2g ? 64 : slot + sifs, cts = is_2g ? 48 : slot + sifs;
    wr(kArDGblIfsSifs, (sifs - 2) * mhz);
    wr(kArDGblIfsSlot, slot * mhz);
    wr(kArDGblIfsEifs, eifs * mhz);
    wr(kArTimeOut, cts * mhz << 16 | ack * mhz);
    rmw(kArUsec, 0x7Fu, mhz - 1);

    rmw(kArAhbMode, 0, kArAhbPrefetchRd);
    rmw(kArTxcfg, 0x3F7u, kArDmaSz128B | static_cast<uint32_t>(tx_trigger) << 4);
    rmw(kArRxcfg, 7u, kArDmaSz128B);
    wr(kArRxFifoCfg, 0x200u);
    wr(kArPcuTxbufCtrl, 0x700u);
    wr(kArObs, 8u);
    if (abi::is_big_endian()) wr(kArCfg, kArCfgSwtd | kArCfgSwtb | kArCfgSwrd | kArCfgSwrb);
}

void Hw::load_nf(const int16_t (&value)[4]) const {
    auto put = [&](const int16_t* v) {
        for (unsigned i = 0; i < (secondary ? 4u : 2u); ++i)
            if (rx_chainmask >> (i & 1) & 1) rmw(kNfReg[i], 0x1FFu, static_cast<uint32_t>((v ? v[i] : -50) * 2) & 0x1FFu);
    };
    put(value);
    if (rd(kArPhyAgcCtrl) & kArPhyAgcNf) rmw(kArPhyAgcCtrl, kArPhyAgcNf, 0);
    rmw(kArPhyAgcCtrl, kArPhyAgcEnableNf | kArPhyAgcNoUpdNf, kArPhyAgcNf);
    // Writing the limit while the load runs makes the receiver deaf: keep the loaded one then.
    if (wait(kArPhyAgcCtrl, kArPhyAgcNf, 0, 25000u)) put(nullptr);
}

void Hw::start_nf(bool update) const {
    rmw(kArPhyAgcCtrl, kArPhyAgcNoUpdNf, kArPhyAgcEnableNf | (update ? 0u : kArPhyAgcNoUpdNf));
    rmw(kArPhyAgcCtrl, 0, kArPhyAgcNf);
}

bool Hw::set_channel(uint16_t freq_mhz, int second) {
    const bool is_2g = freq_mhz < 4800;
    freq = freq_mhz;
    secondary = static_cast<int8_t>(second);
    wr(kArIer, kArIerDisable);
    wr(kArPhyActive, 0);
    delay_us(10);
    if (!(eep.open_loop() ? reset_power_on() : reset_mac(true)) || !awake()) return false;
    wr(kArRtcPllCtrl, 0x142Cu); // 40 MHz / 5 * 0x2C / 8
    delay_us(1000);
    wr(kArRtcSleepClk, kArRtcForceDerClk);
    rmw(kArGpioInputEnVal, 0, kArGpioJtagDisable);

    init_tables(is_2g);
    // No reception before the DMA runs, or the first descriptors get a wrong status
    rmw(kArDiagSw, 0, kArDiagRxDis | kArDiagRxAbort);
    rmw(kArPcuMiscMode2, kArPcuAdhocMcastKeyId | kArPcuHwWar1, kArPcuCfpIgnore);
    wr(kArPhyTurbo, kArPhyFcHt20 | (second ? kArPhyFcHt40 : 0u) | (second > 0 ? kArPhyFcHt40Plus : 0u));
    wr(kArMac2040Mode, second ? 1u : 0u); // busy if one of both channels is
    wr(kArGtxto, 25u << 16);
    wr(kArCst, 0xFu << 16);
    set_chain_masks();
    set_power(is_2g);
    wr(kArPhyMode, is_2g ? kArPhyModeDynamic : kArPhyModeOfdm | kArPhyModeDynamic | kArPhyModeCckOff);
    field(kArAesMuteMask1, 0xFFFF0000u, 0xC7FFu);
    set_delta_slope();
    mitigate_spur(is_2g);
    set_board(is_2g);
    init_mac(is_2g);
    set_synth(is_2g);
    init_queues();

    const uint32_t settle = (rd(kArPhyRxDelay) & 0x3FFFu) * (is_2g ? 4 : 10) / (is_2g ? 22 : 10);
    wr(kArPhyActive, kArPhyActiveEn);
    delay_us(settle + 100);

    rmw(kArPhyAdcCtl, kArPhyAdcOffPwdAdc, 0);
    rmw(kArPhyAgcCtrl, 0, kArPhyAgcFltrCal);
    rmw(kArPhyAgcCtrl, 0, kArPhyAgcCal);
    cal_failed = !wait(kArPhyAgcCtrl, kArPhyAgcCal, 0, 100000u);
    rmw(kArPhyAdcCtl, 0, kArPhyAdcOffPwdAdc);
    rmw(kArPhyAgcCtrl, kArPhyAgcFltrCal, 0);

    for (unsigned c = 0; c < 4; ++c) {
        nf[c] = kNfNominal;
        for (int16_t& v : nf_history[c]) v = kNfNominal;
    }
    nf_next = 0;
    nf_ignore = 3;
    load_nf(nf);
    start_nf(true);
    nf_pending = true;
    start_calibration();
    set_chain_masks();
    wr(kArCfgLed, kArCfgSclk32Khz);
    return !cal_failed;
}

// Loads what was measured since the last start_nf().
void Hw::take_nf() {
    nf_pending = false;
    const bool is_2g = freq < 4800;
    const int most = is_2g ? -97 : -102, least = is_2g ? -127 : -122;
    for (unsigned c = 0; c < (secondary ? 4u : 2u); ++c) {
        if (!(rx_chainmask >> (c & 1) & 1)) continue;
        int v = static_cast<int32_t>(rd(kNfReg[c]) << (c < 2 ? 3 : 7)) >> 23;
        v = v > most ? most : v < least ? kNfNominal : v;
        nf_history[c][nf_next] = static_cast<int16_t>(v);
        int16_t sorted[kNfHistory];
        for (unsigned i = 0; i < kNfHistory; ++i) {
            unsigned j = i;
            for (; j && sorted[j - 1] > nf_history[c][i]; --j) sorted[j] = sorted[j - 1];
            sorted[j] = nf_history[c][i];
        }
        nf[c] = nf_ignore ? static_cast<int16_t>(v) : sorted[kNfHistory / 2];
    }
    nf_next = static_cast<uint8_t>((nf_next + 1) % kNfHistory);
    if (nf_ignore) --nf_ignore;
    load_nf(nf);
}

void Hw::calibrate() {
    if (rd(kArPhyAgcCtrl) & kArPhyAgcNf) return; // still measuring
    take_nf();
    start_nf(false);

    if (!eep.open_loop()) return;
    const int now = rd(kArPhyTxPwrCtrl4) >> 1 & 0xFF;
    if (!init_pdadc || !now) return;
    const int delta = eep.dac_high_power_5g() ? (now - init_pdadc + 4) / 8 : (now - init_pdadc + 5) / 10;
    if (delta == pdadc_delta) return;
    pdadc_delta = delta;
    for (unsigned i = 1; i < kGainSteps; ++i)
        field(kArPhyTxGainTbl + i * 4, 0x0007F000u, static_cast<uint32_t>(gain[i] > delta ? gain[i] - delta : 0));
}

void Hw::start_cal(Cal kind) {
    cal = kind;
    cal_waits = 0;
    if (kind == Cal::Done) return;
    field(kArPhyTimingCtrl4, kArPhyCalLogCount, 10); // 2^15 samples
    wr(kArPhyCalMode, static_cast<uint32_t>(kind));
    rmw(kArPhyTimingCtrl4, 0, kArPhyDoCal);
}

bool Hw::run_calibration() {
    if (cal == Cal::Done) return true;
    if (rd(kArPhyAgcCtrl) & kArPhyAgcNf) return false; // one measurement at a time
    if (rd(kArPhyTimingCtrl4) & kArPhyDoCal) {
        if (++cal_waits < 30) return false;
        rmw(kArPhyTimingCtrl4, kArPhyDoCal, 0);
        start_cal(cal);
        return false;
    }
    for (unsigned c = 0; c < 2; ++c) {
        if (!(rx_chainmask >> c & 1)) continue;
        uint32_t m[4];
        for (unsigned i = 0; i < 4; ++i) m[i] = rd(kArPhyCalMeas + c * kChain + i * 4);
        if (cal == Cal::Iq) correct_iq(c, m);
        else if (cal == Cal::AdcGain) correct_adc_gain(c, m);
        else correct_adc_dc(c, m);
    }
    if (cal == Cal::Iq) rmw(kArPhyTimingCtrl4, 0, kArPhyIqCorrEnable);
    else rmw(kArPhyAdcCorr, 0, cal == Cal::AdcGain ? kArPhyAdcGainCorr : kArPhyAdcDcCorr);
    start_cal(cal == Cal::AdcGain ? Cal::AdcDc : cal == Cal::AdcDc ? Cal::Iq : Cal::Done);
    if (cal != Cal::Done) return false;
    if (nf_pending) take_nf();
    return true;
}

void Hw::correct_iq(unsigned chain, const uint32_t (&m)[4]) const {
    const uint32_t power_i = m[0], power_q = m[1];
    const bool negative = m[2] > 0x80000000u;
    const uint32_t corr = negative ? 0u - m[2] : m[2];
    const uint32_t div_i = (power_i / 2 + power_q / 2) / 128, div_q = power_q / 64;
    if (!div_i || !div_q) return;
    uint32_t i = corr / div_i & 0x3Fu;
    if (!negative) i = 0x40u - i;
    int q = static_cast<int>(power_i / div_q) - 64;
    q = q > 15 ? 15 : q < -16 ? -16 : q;
    field(kArPhyTimingCtrl4 + chain * kChain, 0x7E0u, i);
    field(kArPhyTimingCtrl4 + chain * kChain, 0x01Fu, static_cast<uint32_t>(q));
}

// The converters work in pairs, the measured values are of the odd and the even samples of I, then of Q.
void Hw::correct_adc_gain(unsigned chain, const uint32_t (&m)[4]) const {
    if (!m[0] || !m[3]) return;
    const uint32_t i = m[1] * 32u / m[0] & 0x3Fu, q = m[2] * 32u / m[3] & 0x3Fu;
    rmw(kArPhyAdcCorr + chain * kChain, 0xFFFu, q | i << 6);
}

void Hw::correct_adc_dc(unsigned chain, const uint32_t (&m)[4]) const {
    const uint32_t i = (m[1] - m[0]) * 2u >> 15 & 0x1FFu, q = (m[2] - m[3]) * 2u >> 15 & 0x1FFu;
    rmw(kArPhyAdcCorr + chain * kChain, 0x3FFFF000u, q << 12 | i << 21);
}

bool Hw::raise_tx_trigger() {
    if (tx_trigger >= 63) return false;
    ++tx_trigger;
    field(kArTxcfg, kArFtrig, tx_trigger);
    return true;
}

} // namespace net::ath9k
