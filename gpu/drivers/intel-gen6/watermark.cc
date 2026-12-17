// Intel Gen6 to Gen7.5 watermarks for memory self refresh
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "gen6.h"
#include "regs.h"

namespace fb::gen6 {

namespace {

constexpr uint32_t kCpp = 4, kRegs = 3, kCursor = 64;

struct Timing {
    uint32_t khz, htotal, width;
};

uint32_t div_up(uint32_t a, uint32_t b) { return (a + b - 1) / b; }

// FIFO entries of 64 bytes that last for a latency in 0.1 us: ilk_compute_pri_wm() and ilk_compute_cur_wm() of i915
uint32_t line_entries(const Timing& t, uint32_t width, uint32_t latency) {
    const auto lines = static_cast<uint32_t>(abi::divmod_u64_u32(uint64_t{latency} * t.khz, t.htotal * 10000)) + 1;
    return div_up(lines * width * kCpp, 64) + 2;
}
uint32_t plane_entries(const Timing& t, uint32_t latency) {
    const auto bytes = static_cast<uint32_t>(abi::divmod_u64_u32(uint64_t{t.khz} * kCpp * latency + 9999, 10000));
    const uint32_t by_rate = div_up(bytes, 64) + 2, by_line = line_entries(t, t.width, latency);
    return by_rate < by_line ? by_rate : by_line;
}

struct Levels {
    uint32_t latency[4]; // of LP1 to LP4 in steps of 0.5 us
    uint32_t count;
    uint32_t entries;    // most for the plane
    uint32_t cursor;     // and for the cursor
};

Levels levels(const Device& d) {
    const uint32_t lo = d.rd(reg::kMemLatency);
    if (d.hsw()) return {{lo >> 4 & 0xff, lo >> 12 & 0xff, lo >> 20 & 0x1ff, d.rd(reg::kMemLatency + 4) & 0x1ff}, 4, 768, 255};
    Levels l{{lo >> 8 & 0x3f, lo >> 16 & 0x3f, 0, 0}, 2, 511, 63}; // i915 leaves LP3 off, it can lose interrupts
    for (uint32_t i = 0; i < l.count && (lo & 0x3f) < 12; ++i)
        if (l.latency[i] && l.latency[i] < 3) l.latency[i] = 3; // snb_wm_latency_quirk()
    return l;
}

uint32_t underrun_bit(const Device& d) { return 1u << (d.hsw() ? 3 : 8) * (d.disp.pipe / reg::kPipeStride); }
uint32_t underrun_reg(const Device& d) { return d.hsw() ? reg::kErrInt : reg::kDeIir; }

// The identity register latches underruns once they are unmasked, also without an interrupt.
void underruns_watch(Device& d) {
    const uint32_t bit = underrun_bit(d);
    if (d.snb()) d.rmw(reg::kDeIer, bit, 0);
    d.wr(underrun_reg(d), bit);
    if (d.snb()) d.rmw(reg::kDeImr, bit, 0);
    d.disp.underrun = false;
}

// What decides about self refresh, as the registers have it
void log_state(const Device& d) {
    const uint32_t n = d.disp.pipe / reg::kPipeStride;
    d.log("display: LP1 ", d.rd(reg::kWmLp1), " LP2 ", d.rd(reg::kWmLp1 + 4));
    d.log("display: LP3 ", d.rd(reg::kWmLp1 + 8), " LP1 sprite ", d.rd(reg::kWmLpSprite));
    d.log("display: WM0 ", d.rd(n == 0 ? reg::kWm0A : n == 1 ? reg::kWm0B : reg::kWm0C));
    d.log("display: FBC ", d.rd(reg::kDpfcCtl), " arbiter ", d.rd(reg::kArbCtl));
    if (!d.snb()) return;
    d.log("display: planes A ", d.rd(reg::kDspCntr), " B ", d.rd(reg::kDspCntr + reg::kPipeStride));
    d.log("display: chicken bits ", d.rd(reg::kDispChicken1), " ", d.rd(reg::kDispChicken2));
    d.log("display: clock gates ", d.rd(reg::kDispClockGate));
    d.log("display: memory self refresh ", d.rd(reg::kMemSelfRefresh), " latencies ", d.rd(reg::kMemLatency));
}

bool one_plain_pipe(const Device& d) {
    uint32_t pipes = 0;
    // On Haswell the transcoders have the enable bit, and only pipe A works without the power well.
    const bool well = (d.rd(reg::kPowerWellBios) | d.rd(reg::kPowerWellDriver)) & reg::kPowerWellOn;
    for (uint32_t i = 0; i < (d.snb() ? 2u : well ? 3u : 1u); ++i)
        pipes += d.rd(i * reg::kPipeStride + (d.snb() ? reg::kPipeConf : reg::kDspCntr)) >> 31;
    const uint32_t fitter = reg::kPfCtl + d.disp.pipe / reg::kPipeStride * reg::kPfStride;
    return pipes == 1 && !(d.rd(fitter) >> 31) && !(d.rd(d.disp.pipe + (d.snb() ? reg::kDvsCntr : reg::kSprCntr)) >> 31);
}

} // namespace

bool underrun_seen(Device& d) {
    const uint32_t bit = underrun_bit(d);
    if (d.rd(underrun_reg(d)) & bit) d.disp.underrun = true, d.wr(underrun_reg(d), bit);
    return d.disp.underrun;
}

void watermarks(Device& d, bool on) {
    constexpr uint32_t kMaxFbc = 15;
    if (!d.snb() && !d.hsw()) return d.log("display: no self refresh for this GPU");
    for (uint32_t i = 3; i--;) d.rmw(reg::kWmLp1 + 4 * i, reg::kWmLpEnable, 0);
    d.disp.self_refresh = false;
    if (!on) return;
    const Display& s = d.disp;
    if (!s.refresh || !one_plain_pipe(d)) return d.log("display: no self refresh in this configuration");
    const uint32_t htotal = (d.rd(s.trans + reg::kHtotal) >> 16) + 1, vtotal = (d.rd(s.trans + reg::kVtotal) >> 16) + 1;
    const Timing t{div_up((s.refresh + 1) * htotal * vtotal, 1000), htotal, s.width};
    const Levels l = levels(d);
    uint32_t level[4]{}, n = 0;
    for (; n < l.count && l.latency[n]; ++n) {
        const uint32_t latency = l.latency[n] * 5, entries = plane_entries(t, latency), fbc = div_up(entries * 64, t.width * kCpp) + 2;
        const uint32_t cursor = line_entries(t, kCursor, latency);
        if (entries > l.entries || cursor > l.cursor) break;
        level[n] = reg::kWmLpEnable | (d.hsw() ? 2 * (n + 1) : l.latency[n]) << 24 | (fbc > kMaxFbc ? 0 : fbc) << 20 | entries << 8 | cursor;
    }
    if (n < (d.snb() ? l.count : 1)) return d.log("display: no self refresh, latencies ", d.rd(reg::kMemLatency));
    if (n == 4) level[1] = level[2], level[2] = level[3]; // three registers: LP1, LP3 and LP4
    underruns_watch(d);
    if (d.snb()) {
        d.rmw(reg::kDispChicken1, 0, 3u << 21);
        d.rmw(reg::kDispChicken2, 0, 3u << 21);
        d.rmw(reg::kDispClockGate, 0, 1u << 5 | 1u << 7);
        for (uint32_t at = reg::kDspCntr; at < reg::kDspCntr + 2 * reg::kPipeStride; at += reg::kPipeStride) {
            if (d.rd(at) & reg::kNoTrickle) continue; // also needed in a plane that is off
            d.rmw(at, 0, reg::kNoTrickle);
            d.wr(at + reg::kPlaneSurf, d.rd(at + reg::kPlaneSurf));
        }
    }
    for (uint32_t i = 0; i < kRegs; ++i) if (level[i]) d.wr(reg::kWmLp1 + 4 * i, level[i]);
    d.disp.self_refresh = true;
    log_state(d);
}

} // namespace fb::gen6
