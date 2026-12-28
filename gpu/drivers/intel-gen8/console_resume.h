// Restore an unclaimed Gen9 firmware eDP console after S3.
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#pragma once

#include "watermarks.h"
#include "../intel-common/ddi.h"

namespace fb::gen8 {
struct ConsoleResume {
    static constexpr uint32_t trans = reg::kPipeConf + reg::kTransEdp;
    static constexpr uint32_t timings[] = {
        reg::kHtotal, reg::kHblank, reg::kHsync, reg::kVtotal, reg::kVblank, reg::kVsync,
        reg::kVsyncShift, reg::kDataM1, reg::kDataN1, reg::kLinkM1, reg::kLinkN1,
        0x60410 // TRANS_MSA_MISC
    };
    static constexpr uint32_t plane[] = {
        reg::kPipeSrc, reg::kWmLinetime, reg::kPlaneBufCfg, reg::kCurBufCfg, reg::kPlaneWmTrans,
        reg::kPlaneStride, reg::kPlaneSize, reg::kPlaneOffset, reg::kPlanePos, 0x70030, // PIPE_MISC_A
        reg::kPsCtrl, reg::kPsWinPos, reg::kPsWinSize
    };
    uint32_t timing[sizeof(timings) / 4]{}, config[sizeof(plane) / 4]{}, levels[8]{}, table[18]{};
    uint32_t pp{}, on{}, off{}, divisor{}, pwm{}, period{}, duty{};
    uint32_t pll{}, buf{}, tp{}, func{}, conf{}, surface{}, boost{}, cdclk{};
    bool cnp{};

    template <class D> bool save(D& d, uint16_t device) {
        using namespace reg;
        namespace ddi = intel::ddi;
        wm::Firmware mode{};
        if (!wm::supported(device) || !mode.read(d)) return false;
        cnp = device == 0x3ea0;
        pp = d.rd(kPpControl);
        pwm = d.rd(kPwmCtl);
        period = d.rd(kPwmPeriodDuty);
        duty = cnp ? d.rd(kPwmPeriodDuty + 4) : period & 0xffff;
        const uint32_t ticks = cnp ? period : period >> 16;
        if (!(pp & kPpOn) || !(pwm & kPwmEnable) || !ticks || duty > ticks) return false;
        on = d.rd(kPpOnDelays);
        off = d.rd(kPpOffDelays);
        divisor = cnp ? 0 : d.rd(kPpDivisor);
        cdclk = d.rd(kCdclkCtl);
        const auto mapping = d.rd(ddi::kDpllCtrl2);
        const unsigned source = (mapping >> 1) & 3;
        pll = (d.rd(ddi::kDpllCtrl1) >> ddi::ctrl1_shift(source)) & 63;
        buf = d.rd(ddi::buf_ctl(0));
        tp = d.rd(ddi::dp_tp_ctl(0));
        func = d.rd(kDdiFuncCtlEdp);
        conf = d.rd(trans);
        surface = mode.surf;
        boost = d.rd(ddi::kDispioCrTxBmuCr0);
        // DDI A, SST on DPLL0 or the dedicated eDP clock from a previous resume. Do not guess a different link clock or port.
        if ((mapping & (ddi::ctrl2_off(0) | 1)) != 1 || source > 1 ||
            !(pll & 1) || (pll & ddi::kCtrl1Hdmi) || ((pll >> 1) & 7) > 5 ||
            !(buf & ddi::kBufEnable) || !(tp & ddi::kTpEnable) || (tp & ddi::kTpMst)) return false;
        const auto width = (buf >> 1) & 7;
        if (width != 0 && width != 1 && width != 3) return false;
        for (unsigned i = 0; i < 18; ++i) table[i] = d.rd(ddi::buf_trans(0, 0) + 4 * i);
        for (unsigned i = 0; i < 8; ++i) levels[i] = d.rd(kPlaneWm + 4 * i);
        unsigned n = 0;
        for (auto r : timings) timing[n++] = d.rd(r + kTransEdp);
        n = 0;
        for (auto r : plane) config[n++] = d.rd(r);
        return true;
    }

    template <class D> bool restore_backlight(D& d) const {
        using namespace reg;
        d.wr(kPwmPeriodDuty, period);
        if (cnp) d.wr(kPwmPeriodDuty + 4, duty);
        d.wr(kPwmCtl, pwm);
        d.wr(kPpControl, pp | kPpBacklight);
        return (d.rd(kPpControl) & kPpBacklight) != 0;
    }

    template <class D> bool restore(D& d) const {
        using namespace reg;
        namespace ddi = intel::ddi;
        if (d.rd(trans) & kTransEnable) {
            const auto frame = d.rd(kFrameCount);
            if (!d.wait_for([&] { return d.rd(kFrameCount) != frame; }, 100000)) return false;
            const uint32_t cur_period = d.rd(kPwmPeriodDuty);
            const uint32_t cur_duty = cnp ? d.rd(kPwmPeriodDuty + 4) : cur_period & 0xffff;
            if (!(d.rd(kPpControl) & kPpBacklight) || cur_period != period || cur_duty != duty)
                return restore_backlight(d);
            return true;
        }
        if ((d.rd(ddi::buf_ctl(0)) & ddi::kBufEnable) || (d.rd(kPlaneCtl) & kPlaneEnable))
            return d.fail("partially active display");
        // S3 firmware may leave CDCLK running at a higher rate with DBUF off.
        // Keep DPLL0 untouched while it clocks CDCLK; reuse it read-only if its
        // rate matches, otherwise allocate a free DPLL1 for the eDP link.
        const auto core = d.rd(kCdclkCtl);
        if (core == ~0u || ddi::skl_cdclk_khz(core) < ddi::skl_cdclk_khz(cdclk) ||
            !(d.rd(ddi::kDpllStatus) & ddi::dpll_lock(0))) return d.fail("core display clock unavailable");
        const bool reuse_dpll0 = ((pll >> 1) & 7) < 3 && (d.rd(ddi::kDpllCtrl1) & 0x3eu) == (pll & 0x3eu);
        const unsigned source = reuse_dpll0 ? 0u : 1u;
        if (source && (d.rd(ddi::kSklPllCtl[source]) & ddi::kSklPllEnable))
            return d.fail("eDP clock in use");
        d.rmw(kDbufCtlS1, 0, kDbufReq);
        if (!d.wait(kDbufCtlS1, kDbufState, kDbufState, 20000)) return d.fail("display buffer unavailable");
        d.rmw(kPwrWellCtl2, 0, kPw2Req | io_power_req(0));
        constexpr uint32_t powered = kPw2State | (io_power_req(0) >> 1);
        if (!d.wait(kPwrWellCtl2, powered, powered, 20000)) return d.fail("DDI power unavailable");
        d.wr(kPpOnDelays, on);
        d.wr(kPpOffDelays, off);
        if (!cnp) d.wr(kPpDivisor, divisor);
        d.wr(kPpControl, pp & ~kPpBacklight);
        const auto cycle = (cnp ? pp >> kPpCycleShift : divisor) & 31;
        if (!d.wait(kPpStatus, kPpStatusOn | kPpSeqMask, kPpStatusOn,
                    cycle * 100000 + ((on >> 16) & 0x1fff) * 100 + 100000)) return d.fail("panel power timeout");
        // Some firmware leaves T3 zero. AUX can answer before the main
        // link receiver is ready, so allow the panel time to start.
        if (!(on & 0x1fff0000)) d.delay_us(210000);
        bool dpll1_on = false;
        bool trans_on = false;
        bool plane_on = false;
        const auto cleanup = [&](const char* msg) {
            if (plane_on) {
                d.wr(kPlaneCtl, 0);
                d.wr(kPlaneSurf, surface);
            }
            if (trans_on) {
                d.rmw(trans, kTransEnable, 0);
                (void)d.wait(trans, kTransState, 0, 100000);
                d.wr(kDdiFuncCtlEdp, 0);
            }
            if (d.rd(ddi::buf_ctl(0)) & ddi::kBufEnable) {
                d.rmw(ddi::buf_ctl(0), ddi::kBufEnable, 0);
                d.rmw(ddi::dp_tp_ctl(0), ddi::kTpEnable | ddi::kTpPatMask, ddi::kTpPat1);
                (void)d.wait(ddi::buf_ctl(0), ddi::kBufIdle, ddi::kBufIdle, 20000);
            }
            if (dpll1_on) {
                d.rmw(ddi::kDpllCtrl2, 0, ddi::ctrl2_off(0));
                d.rmw(ddi::kSklPllCtl[1], ddi::kSklPllEnable, 0);
                (void)d.wait(ddi::kDpllStatus, ddi::dpll_lock(1), 0, 5000);
            }
            return msg ? d.fail(msg) : false;
        };
        if (source) {
            const auto shift = ddi::ctrl1_shift(source);
            d.rmw(ddi::kDpllCtrl1, 63u << shift, pll << shift);
            (void)d.rd(ddi::kDpllCtrl1);
            d.rmw(ddi::kSklPllCtl[source], 0, ddi::kSklPllEnable);
            dpll1_on = true;
            const auto lock = ddi::dpll_lock(source);
            if (!d.wait(ddi::kDpllStatus, lock, lock, 5000)) return cleanup("eDP clock failed to lock");
        }
        d.rmw(ddi::kDpllCtrl2, ddi::ctrl2_off(0) | 7, ddi::ctrl2_map(0, source));
        d.rmw(ddi::kDispioCrTxBmuCr0, 7u << 8, boost & (7u << 8));
        for (unsigned i = 0; i < 18; ++i) d.wr(ddi::buf_trans(0, 0) + i * 4, table[i]);
        intel::DpLink link{};
        const intel::AuxCh aux{intel::dp_aux_ctl(0), kAuxSendGen9};
        // PP_STATUS can report power before the sink is ready for AUX,
        // particularly with zero firmware power-up delay.
        for (unsigned attempt = 0; ; ++attempt) {
            if (intel::dpcd_read(d, aux, 0, link.dpcd, 16) && link.dpcd[0]) break;
            if (attempt == 20) return cleanup("no DPCD response");
            d.delay_us(10000);
        }
        constexpr uint32_t rates[] = {540000, 270000, 162000, 324000, 216000, 432000};
        link.rate = rates[(pll >> 1) & 7];
        uint8_t rate_index = 0xff;
        if (((pll >> 1) & 7) >= 3) {
            uint8_t rates_le[16]{};
            if (!intel::dpcd_read(d, aux, 0x10, rates_le, sizeof(rates_le)))
                return cleanup("cannot read eDP link rates");
            for (uint8_t i = 0; i < 8; ++i) {
                const uint32_t units = rates_le[2 * i] | (rates_le[2 * i + 1] << 8);
                if (!units) break;
                if (units * 20 == link.rate) {
                    rate_index = i;
                    break;
                }
            }
            if (rate_index == 0xff) return cleanup("firmware link rate missing from eDP table");
        }
        link.lanes = ((buf >> 1) & 7) + 1;
        link.enhanced = tp & ddi::kTpEnhanced;
        intel::ddi::DpPort<D> port{d, 0, buf & (ddi::kBufLaneCapA | 1u)};
        port.edp_late_normal = false;
        for (unsigned attempt = 0; ; ++attempt) {
            if (intel::dp_link_train(d, aux, link, port, rate_index)) break;
            d.rmw(ddi::buf_ctl(0), ddi::kBufEnable, 0);
            d.rmw(ddi::dp_tp_ctl(0), ddi::kTpEnable | ddi::kTpPatMask, ddi::kTpPat1);
            if (!d.wait(ddi::buf_ctl(0), ddi::kBufIdle, ddi::kBufIdle, 20000) || attempt) return cleanup(nullptr);
            d.delay_us(100000);
        }
        unsigned n = 0;
        for (auto r : timings) d.wr(r + kTransEdp, timing[n++]);
        n = 0;
        for (auto r : plane) d.wr(r, config[n++]);
        for (unsigned i = 0; i < 8; ++i) d.wr(kPlaneWm + i * 4, levels[i]);
        d.wr(kDdiFuncCtlEdp, func);
        d.wr(trans, conf & ~kTransState);
        trans_on = true;
        if (!d.wait(trans, kTransState, kTransState, 100000)) return cleanup("transcoder timeout");
        d.wr(kPlaneCtl, kPlaneEnable | kFmtXrgb8888Gen9);
        d.wr(kPlaneSurf, surface);
        plane_on = true;
        const auto frame = d.rd(kFrameCount);
        if (!d.wait_for([&] { return d.rd(kFrameCount) != frame && (d.rd(kPlaneSurfLive) & ~4095u) == surface; },
                        100000)) return cleanup("scanout timeout");
        d.delay_us((on & 0x1fff) * 100);
        return restore_backlight(d);
    }
};
} // namespace fb::gen8
