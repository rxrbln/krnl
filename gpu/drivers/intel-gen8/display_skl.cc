// Intel Skylake, Kaby Lake and Coffee Lake DDI mode set parts: power wells, DPLLs, buffer translations, display
// buffer allocation, watermarks and SAGV
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "gen8.h"
#include "regs.h"
#include "drivers/intel-common/ddi.h"

namespace fb::gen8 {

namespace ddi = intel::ddi;

namespace {

constexpr uint32_t kDdbBlocks = 892;          // vol 12 p.164: blocks 0-891 for the driver
constexpr uint32_t kCursorBlocks = 32;        // p.165 single pipe
constexpr uint32_t kMinBlocks = 8;            // linear and X tiled planes
constexpr uint32_t kLockUs = 5000;            // the PRM gives no lock timeout

// A DPLL that another enabled DDI takes its clock from
bool dpll_used(const Device& d, uint32_t n, uint32_t port) {
    const uint32_t ctrl2 = d.rd(ddi::kDpllCtrl2);
    for (uint32_t p = 0; p < 5; ++p)
        if (p != port && (ctrl2 >> p * 3 & 1) && !(ctrl2 & ddi::ctrl2_off(p)) && (ctrl2 >> (p * 3 + 1) & 3) == n) return true;
    return false;
}

} // namespace

bool skl_watermarks(const uint16_t lat10[8], const modes::ModeTiming& m, uint32_t alloc, SklWm& out) {
    return wm::linear(lat10, m.clock, m.htotal, m.hdisplay, alloc, out);
}

bool skl_latencies(Device& d, uint16_t lat10[8]) {
    return wm::latencies(d, lat10);
}

// Off before planes that cannot hide its 30 us block time, else on (vol 12 p.197-198)
void skl_sagv(Device& d, bool on) {
    if (on) {
        uint32_t v = 3;
        if (d.wait(reg::kPcodeMailbox, reg::kPcodeBusy, 0, wm::kPcodeUs)) {
            d.wr(reg::kPcodeData0, v);
            d.wr(reg::kPcodeData1, 0);
            d.wr(reg::kPcodeMailbox, reg::kPcodeBusy | reg::kPcodeSagv); // no wait for completion
        }
        return;
    }
    const uint64_t end = d.sys.now_us() + wm::kSagvUs;
    do {
        uint32_t v = 0;
        if (wm::pcode(d, reg::kPcodeSagv, v, wm::kPcodeUs) && (v & 1)) return;
    } while (d.sys.now_us() < end);
    d.log("modeset: SAGV did not disable");
}

// The display buffer of the pipe's plane 1: all but the cursor's blocks with one pipe (vol 12 p.165), else the
// firmware's share as it stands; false if below the minimum
bool skl_ddb(const Device& d, bool one_pipe, uint32_t& buf_cfg, uint32_t& alloc) {
    if (one_pipe) {
        alloc = kDdbBlocks - kCursorBlocks, buf_cfg = (alloc - 1) << 16;
        return true;
    }
    buf_cfg = d.rd(reg::kPlaneBufCfg + d.disp.pipe);
    const uint32_t start = buf_cfg & 0x3ff, end = buf_cfg >> 16 & 0x3ff;
    alloc = end >= start ? end - start + 1 : 0;
    return alloc >= kMinBlocks;
}

// Buffer, watermarks and line time before the plane turns on; PLANE_SURF arms them (vol 12 p.195 step 5C)
void skl_wm_write(Device& d, const SklWm& wm, uint32_t buf_cfg, bool one_pipe) {
    const uint32_t pipe = d.disp.pipe;
    d.wr(reg::kWmLinetime + pipe / reg::kPipeStride * 4, wm.linetime);
    d.wr(reg::kPlaneBufCfg + pipe, buf_cfg);
    if (one_pipe) d.wr(reg::kCurBufCfg + pipe, (kDdbBlocks - 1) << 16 | (kDdbBlocks - kCursorBlocks));
    for (uint32_t l = 0; l < 8; ++l) d.wr(reg::kPlaneWm + pipe + l * 4, wm.level[l]);
    d.wr(reg::kPlaneWmTrans + pipe, 0); // the driver does not enable IPC
}

// Power well 2 for transcoders A-C (vol 12 p.111 step 1), left on: AUX of DDI B-D is in it too
bool skl_power_on(Device& d) {
    if ((d.rd(reg::kPwrWellCtl2) & (reg::kPw2Req | reg::kPw2State)) != (reg::kPw2Req | reg::kPw2State)) {
        d.rmw(reg::kPwrWellCtl2, 0, reg::kPw2Req);
        if (!d.wait(reg::kPwrWellCtl2, reg::kPw2State, reg::kPw2State, 20)) return d.fail("modeset: power well 2 did not enable");
    }
    if (!d.wait(reg::kFuseStatus, reg::kFusePg2Done, reg::kFusePg2Done, 1)) return d.fail("modeset: power gate 2 fuses not distributed");
    return true;
}

// DDI IO power (step 4), after the port PLL
bool skl_io_power_on(Device& d, uint32_t port) {
    const uint32_t req = reg::io_power_req(port);
    d.rmw(reg::kPwrWellCtl2, 0, req);
    if (!d.wait(reg::kPwrWellCtl2, req >> 1, req >> 1, 20)) return d.fail("modeset: DDI IO power did not enable");
    return true;
}

// A DPLL for `port` (vol 12 p.127-131): DPLL0 for eDP at its link rate, else one another DDI runs with the same
// setup, else a free one, in the order DPLL1, 3, 2. DPLL0 clocks cdclk and is never reprogrammed. cfgcr1/2 only for
// HDMI mode.
bool skl_dpll_on(Device& d, uint32_t port, uint32_t ctrl1, uint32_t cfgcr1, uint32_t cfgcr2) {
    const bool hdmi = ctrl1 & ddi::kCtrl1Hdmi;
    uint32_t n = 0;
    const uint32_t dpll0 = d.rd(ddi::kDpllCtrl1) >> ddi::ctrl1_shift(0) & 0x3f;
    const bool on0 = port == 0 && !hdmi && (dpll0 & 0x3e) == (ctrl1 & 0x3e) && (d.rd(ddi::kSklPllCtl[0]) & ddi::kSklPllEnable);
    for (uint32_t i = 0; i < 3 && !n && !on0; ++i) {
        const uint32_t c = ddi::kSklDpOrder[i];
        if (!dpll_used(d, c, port)) continue;
        const bool same = (d.rd(ddi::kDpllCtrl1) >> ddi::ctrl1_shift(c) & 0x3f) == ctrl1 &&
                          (!hdmi || (d.rd(ddi::dpll_cfgcr1(c)) == cfgcr1 && d.rd(ddi::dpll_cfgcr2(c)) == cfgcr2));
        if (same && (d.rd(ddi::kSklPllCtl[c]) & ddi::kSklPllEnable)) n = c;
    }
    for (uint32_t i = 0; i < 3 && !n && !on0; ++i)
        if (!dpll_used(d, ddi::kSklDpOrder[i], port)) n = ddi::kSklDpOrder[i];
    if (!n && !on0) return d.fail("modeset: no free DPLL");
    if (n && (!(d.rd(ddi::kSklPllCtl[n]) & ddi::kSklPllEnable) || !dpll_used(d, n, port))) {
        d.rmw(ddi::kSklPllCtl[n], ddi::kSklPllEnable, 0); // reprogrammed only while off
        d.rmw(ddi::kDpllCtrl1, 0x3fu << ddi::ctrl1_shift(n), ctrl1 << ddi::ctrl1_shift(n));
        (void)d.rd(ddi::kDpllCtrl1);
        if (hdmi) {
            d.wr(ddi::dpll_cfgcr1(n), cfgcr1);
            d.wr(ddi::dpll_cfgcr2(n), cfgcr2);
            (void)d.rd(ddi::dpll_cfgcr1(n)), (void)d.rd(ddi::dpll_cfgcr2(n));
        }
        d.rmw(ddi::kSklPllCtl[n], 0, ddi::kSklPllEnable);
        if (!d.wait(ddi::kDpllStatus, ddi::dpll_lock(n), ddi::dpll_lock(n), kLockUs)) return d.fail("modeset: DPLL did not lock");
    }
    d.rmw(ddi::kDpllCtrl2, ddi::ctrl2_mask(port) | ddi::ctrl2_off(port), ddi::ctrl2_map(port, n));
    return true;
}

// The port's clock off; its DPLL too unless another DDI uses it or it is DPLL0 (vol 12 p.130)
void skl_dpll_off(Device& d, uint32_t port) {
    const uint32_t ctrl2 = d.rd(ddi::kDpllCtrl2);
    d.wr(ddi::kDpllCtrl2, ctrl2 | ddi::ctrl2_off(port));
    if (!(ctrl2 >> port * 3 & 1) || (ctrl2 & ddi::ctrl2_off(port))) return;
    const uint32_t n = ctrl2 >> (port * 3 + 1) & 3;
    if (n && !dpll_used(d, n, port)) d.rmw(ddi::kSklPllCtl[n], ddi::kSklPllEnable, 0);
}

// DP entries 0-8, the HDMI entry 9 and the I_boost of the port's mode (vol 12 p.181-183, KBL vol 12 p.187-188).
// CFL takes the KBL values as i915 does (intel_ddi_buf_trans.c:1826-1838); eDP low swing waits for the VBT.
void skl_buf_trans(Device& d, uint32_t port, bool hdmi) {
    const Segment seg = segment_for(d.chip.device);
    const bool kbl = d.chip.platform == Platform::kKbl || d.chip.platform == Platform::kCfl;
    const ddi::SklDpTrans& dp = seg == Segment::kY ? (kbl ? ddi::kKblDpY : ddi::kSklDpY)
                              : seg == Segment::kU ? (kbl ? ddi::kKblDpU : ddi::kSklDpU)
                                                   : (kbl ? ddi::kKblDpHs : ddi::kSklDpHs);
    const ddi::BufTrans& h = seg == Segment::kY ? ddi::kSklHdmiY[ddi::kSklHdmiDefault] : ddi::kSklHdmi[ddi::kSklHdmiDefault];
    ddi::load_buf_trans(d, port, dp.e, h);
    const uint32_t hdmi_iboost = seg == Segment::kY ? ddi::kSklHdmiYIboost : ddi::kSklHdmiIboost;
    ddi::skl_iboost(d, port, hdmi ? hdmi_iboost : dp.iboost, port == 0 && (d.rd(ddi::buf_ctl(0)) & ddi::kBufLaneCapA));
}

} // namespace fb::gen8
