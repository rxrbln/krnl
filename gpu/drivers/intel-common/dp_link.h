// Intel DDI DisplayPort link: sink capabilities, data rate, M/N values and link training (Gen8 to Xe)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "dp_aux.h"

namespace fb::intel {

struct DpLink {
    uint8_t dpcd[16]{};      // DPCD receiver capabilities 0x000-0x00f
    uint32_t rate = 0;        // link symbol clock kHz (162000, 270000, 540000, 810000)
    uint32_t lanes = 0;
    uint8_t vswing[4]{}, preemph[4]{};
    bool enhanced = false;
};

struct DpMn {
    uint32_t data_m = 0, data_n = 0, link_m = 0, link_n = 0, tu = 0;
};

// drm_dp_bw_overhead() and intel_dp_effective_data_rate() for 8b/10b SST without FEC; returns kB/s.
inline uint32_t dp_required_rate(uint32_t pixel_khz, uint32_t hdisplay, uint32_t lanes, uint32_t bpp) {
    const uint32_t bpp16 = bpp * 16, den = hdisplay * bpp16;
    const uint32_t cycles = (den + 16 * 8 * lanes - 1) / (16 * 8 * lanes);
    const uint64_t num = static_cast<uint64_t>(cycles) * 8 * lanes * 1000000 * 16;
    const uint64_t overhead = (num + den - 1) / den;
    const uint64_t rate_num = static_cast<uint64_t>(pixel_khz) * bpp16 * overhead;
    constexpr uint32_t kDen = 1000000u * 16 * 8;
    return static_cast<uint32_t>((rate_num + kDen - 1) / kDen);
}

// intel_link_compute_m_n() with the fixed N values (intel_display.c:2520-2567).
inline void dp_m_n(uint32_t pixel_khz, uint32_t bpp, uint32_t lanes, uint32_t rate, DpMn& out) {
    auto reduce = [](uint64_t m, uint32_t n, uint32_t& om, uint32_t& on) {
        while (m > 0xffffff || n > 0xffffff) m >>= 1, n >>= 1;
        om = static_cast<uint32_t>(m), on = n;
    };
    const uint64_t data_m = (static_cast<uint64_t>(pixel_khz) * bpp * 16 + 16 * 8 - 1) >> 7;
    const uint32_t data_n = static_cast<uint32_t>((static_cast<uint64_t>(rate) * 10 * lanes * 800000) / 8000000);
    reduce((data_m * 0x8000000) / data_n, 0x8000000, out.data_m, out.data_n);
    reduce((static_cast<uint64_t>(pixel_khz) * 0x80000) / rate, 0x80000, out.link_m, out.link_n);
    out.tu = 64;
}

namespace dp {

// DPCD addresses and bits (DisplayPort 1.4, include/drm/display/drm_dp.h).
constexpr uint32_t kLinkBwSet = 0x100, kTrainingPatternSet = 0x102, kDownspreadCtrl = 0x107;
constexpr uint32_t kLaneStatus = 0x202, kSetPower = 0x600;
constexpr uint8_t kTpsScramblingDisable = 0x20, kMaxSwingReached = 0x04, kMaxPreemphReached = 0x20;
constexpr uint8_t kLaneCrDone = 1, kLaneEqDone = 2, kLaneSymbolLocked = 4, kInterlaneAlignDone = 1;

// The source's highest levels: Port::max_swing() and max_preemph(vs) if it has them, else the DP maximum
template <class Port> uint8_t max_swing(const Port& port) {
    if constexpr (requires { port.max_swing(); }) return port.max_swing();
    else return 3;
}
template <class Port> uint8_t max_preemph(const Port& port, uint8_t vs) {
    if constexpr (requires { port.max_preemph(vs); }) return port.max_preemph(vs);
    else return static_cast<uint8_t>(3 - vs);
}

// The flags mark the source's own maximum (DisplayPort 1.2 section 3.5.1.3)
template <class D, class Port> bool write_train_set(D& d, const AuxCh& ch, const DpLink& l, const Port& port, uint8_t pattern) {
    uint8_t buf[5];
    buf[0] = pattern;
    for (uint32_t ln = 0; ln < l.lanes; ++ln) {
        buf[1 + ln] = static_cast<uint8_t>(l.vswing[ln] | l.preemph[ln] << 3);
        if (l.vswing[ln] >= max_swing(port)) buf[1 + ln] |= kMaxSwingReached;
        if (l.preemph[ln] >= max_preemph(port, l.vswing[ln])) buf[1 + ln] |= kMaxPreemphReached;
    }
    return dpcd_write(d, ch, kTrainingPatternSet, buf, 1 + l.lanes);
}

// intel_dp_get_adjust_train(): the highest request of all lanes, capped by the source's levels (intel_dp_link_training.c).
template <class Port> void adjust_train(DpLink& l, const Port& port, const uint8_t* status) {
    uint8_t vs = 0, pe = 0;
    for (uint32_t ln = 0; ln < l.lanes; ++ln) {
        const uint8_t req = status[4 + ln / 2] >> (ln & 1) * 4;
        if ((req & 3) > vs) vs = req & 3;
        if ((req >> 2 & 3) > pe) pe = req >> 2 & 3;
    }
    if (vs > max_swing(port)) vs = max_swing(port);
    if (pe > max_preemph(port, vs)) pe = max_preemph(port, vs);
    for (uint32_t ln = 0; ln < 4; ++ln) l.vswing[ln] = vs, l.preemph[ln] = pe;
}

inline bool lanes_ok(const uint8_t* status, uint32_t lanes, uint8_t mask) {
    for (uint32_t ln = 0; ln < lanes; ++ln)
        if (((status[ln / 2] >> (ln & 1) * 4) & mask) != mask) return false;
    return true;
}

} // namespace dp

template <class D> bool dp_sink_power_on(D& d, const AuxCh& ch) {
    const uint8_t d0 = 1;
    for (uint32_t i = 0; i < 3; ++i) {
        if (dpcd_write(d, ch, dp::kSetPower, &d0, 1)) {
            d.delay_us(1000);
            return true;
        }
        d.delay_us(1000);
    }
    return false;
}

// Clock recovery and channel equalization (intel_dp_link_train_phy(); DisplayPort 1.4 section 3.5.1.2). Port is
// the platform side: levels(l) programs l.vswing/l.preemph, lanes_up(l) powers the PHY lanes, enable(l) starts
// DP_TP_CTL with pattern 1 and the DDI buffer, pattern(n) selects source pattern 1-4, 0 for normal. Optional:
// max_swing() and max_preemph(vs), the highest levels the source drives.
template <class D, class Port> bool dp_link_train(D& d, const AuxCh& ch, DpLink& l, Port& port, uint8_t rate_index = 0xff) {
    using namespace dp;
    const uint32_t lanes = l.lanes;
    for (uint32_t ln = 0; ln < 4; ++ln) l.vswing[ln] = l.preemph[ln] = 0;
    port.levels(l);
    port.lanes_up(l);
    (void)dp_sink_power_on(d, ch);

    uint8_t cfg[2] = {static_cast<uint8_t>(l.rate / 27000), static_cast<uint8_t>(lanes | (l.enhanced ? 0x80 : 0))};
    const uint8_t spread[2] = {0, 1}; // DOWNSPREAD_CTRL 0, MAIN_LINK_CHANNEL_CODING_SET 8b/10b
    // eDP 1.4 indexed rates must leave LINK_BW_SET untouched.
    const bool configured = rate_index == 0xff ? dpcd_write(d, ch, kLinkBwSet, cfg, 2) :
        rate_index < 8 && dpcd_write(d, ch, kLinkBwSet + 1, cfg + 1, 1) &&
        dpcd_write(d, ch, 0x115, &rate_index, 1);
    if (!configured || !dpcd_write(d, ch, kDownspreadCtrl, spread, 2))
        return d.fail("dp: link configuration write failed");
    port.enable(l);

    uint8_t st[6];
    bool cr = false;
    uint8_t last_vs = 0xff;
    for (uint32_t loop = 0, same = 0; loop < 10 && same < 5; ++loop) {
        if (!write_train_set(d, ch, l, port, 1 | kTpsScramblingDisable)) return d.fail("dp: TPS1 write failed");
        d.delay_us(100);
        if (!dpcd_read(d, ch, kLaneStatus, st, 6)) return d.fail("dp: lane status read failed");
        if (lanes_ok(st, lanes, kLaneCrDone)) {
            cr = true;
            break;
        }
        adjust_train(l, port, st);
        same = l.vswing[0] == last_vs ? same + 1 : 0;
        last_vs = l.vswing[0];
        port.levels(l);
    }
    if (!cr) return d.fail("dp: clock recovery failed");

    // Channel equalization pattern: TPS4 (HBR3, scrambled), TPS3 (HBR2) or TPS2 (intel_dp_training_pattern()).
    uint8_t pattern = 2;
    uint32_t src_pat = 2;
    if (l.rate >= 810000 && (l.dpcd[3] & 0x80)) pattern = 7, src_pat = 4;
    else if (l.rate >= 540000 && (l.dpcd[2] & 0x40)) pattern = 3, src_pat = 3;
    port.pattern(src_pat);
    const uint32_t interval = l.dpcd[0xe] & 0x7f;
    bool eq = false;
    for (uint32_t loop = 0; loop < 6; ++loop) {
        if (!write_train_set(d, ch, l, port, static_cast<uint8_t>(pattern | (pattern == 7 ? 0 : kTpsScramblingDisable))))
            return d.fail("dp: training pattern write failed");
        d.delay_us(interval ? interval * 4000 : 400);
        if (!dpcd_read(d, ch, kLaneStatus, st, 6)) return d.fail("dp: lane status read failed");
        if (!lanes_ok(st, lanes, kLaneCrDone)) break;
        if (lanes_ok(st, lanes, kLaneCrDone | kLaneEqDone | kLaneSymbolLocked) && (st[2] & kInterlaneAlignDone)) {
            eq = true;
            break;
        }
        adjust_train(l, port, st);
        port.levels(l);
    }
    const uint8_t off = 0;
    (void)dpcd_write(d, ch, kTrainingPatternSet, &off, 1);
    if (!eq) return d.fail("dp: channel equalization failed");
    port.pattern(0);
    d.log("dp: link trained, rate kHz ", l.rate, " lanes ", lanes);
    return true;
}

} // namespace fb::intel
