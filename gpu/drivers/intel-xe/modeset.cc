// Intel Xe (DG1) pipe A modeset: DPLL, DDI, transcoder timings, universal plane 1, cursor, DDB and watermarks
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "display.h"
#include "xe_tables.h"

namespace fb::xe {

namespace {

using namespace reg;

// Pipe A / transcoder A only; per-pipe instances are +0x1000 (intel_display_device.c:79-101).
constexpr uint32_t kTrans = 0;
constexpr uint32_t kTransHtotal = 0x60000, kTransHblank = 0x60004, kTransHsync = 0x60008, kTransVtotal = 0x6000c;
constexpr uint32_t kTransVblank = 0x60010, kTransVsync = 0x60014, kPipeSrc = 0x6001c, kTransVsyncShift = 0x60028;
constexpr uint32_t kTransMult = 0x6002c, kTransConf = 0x70008, kPipeMisc = 0x70030, kPipeChicken = 0x70038;
constexpr uint32_t kPipeMbusDboxCtl = 0x7003c, kPipeFrmCount = 0x70040, kChickenTrans = 0x420c0, kWmLinetime = 0x45270;
constexpr uint32_t kTransConfEnable = 1u << 31, kTransConfState = 1u << 30, kFrameStartDelayMask = 3u << 27;
constexpr uint32_t kPipeMiscRoundingTrunc = 1u << 8, kPipeChickenBits = 1u << 15 | 1u << 7;
constexpr uint32_t kMbusDboxValue = 0x01038c02; // B2B 16, delay 1, regulate, BW 2, B 12, A 2 (skl_watermark.c:3394-3440)
constexpr uint32_t kPsCtrl[] = {0x68180, 0x68280}, kPsWinPos[] = {0x68170, 0x68270}, kPsWinSz[] = {0x68174, 0x68274};

// Universal plane 1 and cursor of pipe A (skl_universal_plane_regs.h, intel_cursor_regs.h).
constexpr uint32_t kPlaneCtl = 0x70180, kPlaneStride = 0x70188, kPlanePos = 0x7018c, kPlaneSize = 0x70190;
constexpr uint32_t kPlaneKeyval = 0x70194, kPlaneKeymsk = 0x70198, kPlaneSurf = 0x7019c, kPlaneKeymax = 0x701a0;
constexpr uint32_t kPlaneOffset = 0x701a4, kPlaneAuxDist = 0x701c0, kPlaneCusCtl = 0x701c8, kPlaneColorCtl = 0x701cc;
constexpr uint32_t kPlaneWm0 = 0x70240, kPlaneWmTrans = 0x70268, kPlaneBufCfg = 0x7027c;
constexpr uint32_t kPlaneCtlEnable = 1u << 31, kPlaneCtlXrgb8888 = 4u << 24, kPlaneGammaDisable = 1u << 13;
constexpr uint32_t kPlaneCtlTiledY = 4u << 10, kPlaneSurfLive = 0x701ac;
constexpr uint32_t kCurCntr = 0x70080, kCurBase = 0x70084, kCurPos = 0x70088, kCurFbcCtl = 0x700a0;
constexpr uint32_t kCurWm0 = 0x70140, kCurWmTrans = 0x70168, kCurBufCfg = 0x7017c, kCurMode64Argb = 0x27;
constexpr uint32_t kWmEnable = 1u << 31, kWmLinesShift = 14;

constexpr uint32_t kDbufBlocks = 2048, kDbufBlockSize = 512, kCursorWidth = 64, kCursorDdbWidth = 256;

struct WmLevel {
    bool enable = false;
    uint32_t blocks = 0, lines = 0, min_ddb = 0;
};
constexpr uint32_t kRejected = 0xffff;

// skl_compute_wm_params() for an unrotated plane, linear or in Y tiles; blocks per line in 16.16 fixed point.
struct WmParams {
    uint32_t cpp, pbpl_fx, bytes_per_line, linetime_us, pixel_rate, htotal;
    bool y_tiled;
};

constexpr uint32_t kYMinScanlines = 4;

WmParams wm_params(const ModeTiming& m, uint32_t width, uint32_t cpp, bool y_tiled = false) {
    WmParams p{};
    p.cpp = cpp, p.y_tiled = y_tiled;
    p.bytes_per_line = width * cpp;
    p.pbpl_fx = ((p.bytes_per_line + kDbufBlockSize - 1) / kDbufBlockSize + 1) << 16;
    if (y_tiled) p.pbpl_fx = (((p.bytes_per_line * kYMinScanlines + kDbufBlockSize - 1) / kDbufBlockSize + 1) << 16) / kYMinScanlines;
    p.pixel_rate = m.clock;
    p.htotal = m.htotal;
    p.linetime_us = (m.htotal * 1000 + m.clock - 1) / m.clock;
    return p;
}

// skl_compute_plane_wm() for display version 12 (skl_watermark.c:1618-1940).
void compute_wm(const WmParams& p, uint32_t latency, const WmLevel& prev, WmLevel& out) {
    out = WmLevel{};
    if (!latency) {
        out.min_ddb = kRejected;
        return;
    }
    const uint64_t m1_num = static_cast<uint64_t>(latency * p.pixel_rate * p.cpp) << 16;
    const uint64_t method1 = div64(m1_num + 1000 * kDbufBlockSize - 1, 1000 * kDbufBlockSize) + (1u << 16);
    const uint32_t lines_lat = (latency * p.pixel_rate + p.htotal * 1000 - 1) / (p.htotal * 1000);
    const uint64_t method2 = static_cast<uint64_t>(lines_lat) * p.pbpl_fx;
    uint64_t sel;
    if (p.y_tiled) sel = method2 > kYMinScanlines * uint64_t{p.pbpl_fx} ? method2 : kYMinScanlines * uint64_t{p.pbpl_fx};
    else if (p.cpp * p.htotal / kDbufBlockSize < 1 && p.bytes_per_line / kDbufBlockSize < 1) sel = method2;
    else if (latency >= p.linetime_us) sel = method2;
    else sel = method1;
    if (sel > 0xffffffffull) sel = 0xffffffffull;

    uint32_t blocks = static_cast<uint32_t>((sel + 0xffff) >> 16) + 1;
    const uint32_t pbpl = (p.pbpl_fx + 0xffff) >> 16;
    if (blocks < pbpl) blocks = pbpl;
    uint32_t lines = static_cast<uint32_t>(div64(sel + p.pbpl_fx - 1, p.pbpl_fx));
    if (blocks < prev.blocks) blocks = prev.blocks;
    if (lines < prev.lines) lines = prev.lines;
    uint32_t min_ddb = blocks + (blocks + 9) / 10;
    if (p.y_tiled) {
        const uint32_t all = lines + kYMinScanlines + (kYMinScanlines - lines % kYMinScanlines) % kYMinScanlines;
        min_ddb = static_cast<uint32_t>((uint64_t{all} * p.pbpl_fx + 0xffff) >> 16);
    }
    if (lines > 31) {
        out.min_ddb = kRejected;
        return;
    }
    out.enable = true;
    out.blocks = blocks;
    out.lines = lines;
    out.min_ddb = (min_ddb > blocks ? min_ddb : blocks) + 1;
}

void compute_levels(const Display& ds, const WmParams& p, uint32_t add_us, WmLevel* lv) {
    WmLevel prev{};
    for (uint32_t l = 0; l < ds.wm_levels; ++l) {
        const uint32_t lat = ds.mem_latency_us[l] ? ds.mem_latency_us[l] + add_us : 0;
        compute_wm(p, lat, prev, lv[l]);
        if (lv[l].min_ddb != kRejected) prev = lv[l];
    }
}

uint32_t wm_reg(const WmLevel& w) {
    return (w.enable ? kWmEnable : 0) | w.lines << kWmLinesShift | w.blocks;
}

// skl_crtc_allocate_plane_ddb() for one pipe with the primary plane and the cursor (skl_watermark.c:1433-1617).
bool allocate_ddb(Display& ds, const ModeTiming& m) {
    WmLevel prim[8], tiled[8], cur[8], cur_alloc[8];
    compute_levels(ds, wm_params(m, m.hdisplay, 4), 0, prim);
    compute_levels(ds, wm_params(m, m.hdisplay, 4, true), 0, tiled);
    compute_levels(ds, wm_params(m, kCursorWidth, 4), 0, cur);
    compute_levels(ds, wm_params(m, kCursorDdbWidth, 4), 0, cur_alloc);

    uint32_t cursor_size = 32; // skl_cursor_allocation(): 32 blocks with one active pipe
    for (uint32_t l = 0; l < ds.wm_levels && cur_alloc[l].min_ddb != kRejected; ++l)
        if (cur_alloc[l].min_ddb > cursor_size) cursor_size = cur_alloc[l].min_ddb;
    const uint32_t size = kDbufBlocks - cursor_size;
    int32_t level = static_cast<int32_t>(ds.wm_levels) - 1;
    for (; level >= 0; --level)
        if (cur[level].min_ddb <= cursor_size && prim[level].min_ddb <= size && tiled[level].min_ddb <= size) break;
    if (level < 0) return false;

    ds.primary.ddb_start = 0, ds.primary.ddb_end = size;
    ds.cursor.ddb_start = size, ds.cursor.ddb_end = kDbufBlocks;
    for (uint32_t l = 0; l < 8; ++l) {
        WmLevel* sets[3] = {prim, tiled, cur};
        const uint32_t alloc[3] = {size, size, cursor_size};
        uint32_t* regs[3] = {ds.primary.wm, ds.wm_tiled, ds.cursor.wm};
        for (uint32_t s = 0; s < 3; ++s) {
            WmLevel w = l < ds.wm_levels ? sets[s][l] : WmLevel{};
            if (static_cast<int32_t>(l) > level || w.min_ddb > alloc[s]) w.enable = false;
            if (l > 0 && !w.enable) { // Wa_14012656716 / Wa_14017868169: copy the level below (skl_watermark.c:1365-1380)
                const uint32_t below = regs[s][l - 1];
                w.blocks = below & 0x1fff, w.lines = below >> kWmLinesShift & 0x1fff;
            }
            if (!w.enable && l == 0) w.blocks = w.lines = 0;
            regs[s][l] = wm_reg(w);
        }
    }
    // SAGV level 0: latency + block time where it fits (skl_watermark.c:1964-1981, 2947-2950).
    if (ds.sagv_block_us && ds.mem_latency_us[0]) {
        for (uint32_t t = 0; t < 2; ++t) {
            WmLevel s{}, none{};
            compute_wm(wm_params(m, m.hdisplay, 4, t), ds.mem_latency_us[0] + ds.sagv_block_us, none, s);
            if (s.min_ddb <= size) (t ? ds.wm_tiled : ds.primary.wm)[0] = wm_reg(s);
        }
    }
    // Transition watermarks stay disabled: IPC (DISP_ARB_CTL2) is left off (skl_watermark.c:1983-2044).
    ds.primary.wm_trans = ds.cursor.wm_trans = 0;
    return true;
}

// PLANE_STRIDE counts 64 bytes for linear planes, tiles for tiled ones.
uint32_t stride_unit(const PlaneFb& fb) { return fb.tiled_y ? 128 : 64; }
uint32_t plane_ctl(const PlaneFb& fb) { return kPlaneCtlEnable | kPlaneCtlXrgb8888 | (fb.tiled_y ? kPlaneCtlTiledY : 0); }

void write_plane_wm(Device& d) {
    Display& ds = disp(d);
    for (uint32_t l = 0; l < 8; ++l) d.wr(kPlaneWm0 + 4 * l, (ds.shown.tiled_y ? ds.wm_tiled : ds.primary.wm)[l]);
    d.wr(kPlaneWmTrans, ds.primary.wm_trans);
    d.wr(kPlaneBufCfg, (ds.primary.ddb_end - 1) << 16 | ds.primary.ddb_start);
}

void write_cursor_wm(Device& d) {
    Display& ds = disp(d);
    for (uint32_t l = 0; l < 8; ++l) d.wr(kCurWm0 + 4 * l, ds.cursor.wm[l]);
    d.wr(kCurWmTrans, ds.cursor.wm_trans);
    d.wr(kCurBufCfg, (ds.cursor.ddb_end - 1) << 16 | ds.cursor.ddb_start);
}

void write_timings(Device& d, const ModeTiming& m) {
    d.wr(kTransHtotal, uint32_t(m.htotal - 1) << 16 | uint32_t(m.hdisplay - 1));
    d.wr(kTransHblank, uint32_t(m.htotal - 1) << 16 | uint32_t(m.hdisplay - 1));
    d.wr(kTransHsync, uint32_t(m.hsync_end - 1) << 16 | uint32_t(m.hsync_start - 1));
    d.wr(kTransVtotal, uint32_t(m.vtotal - 1) << 16 | uint32_t(m.vdisplay - 1));
    d.wr(kTransVblank, uint32_t(m.vtotal - 1) << 16 | uint32_t(m.vdisplay - 1));
    d.wr(kTransVsync, uint32_t(m.vsync_end - 1) << 16 | uint32_t(m.vsync_start - 1));
    d.wr(kTransVsyncShift, 0);
    d.wr(kTransMult, 0);
}

uint32_t func_ctl(const Output& o, const ModeTiming& m) {
    uint32_t v = kTransDdiEnable | tgl_trans_ddi_port(o.port->port) | kTransDdiBpc8;
    if (m.flags & modes::kModePVSync) v |= kTransDdiPvsync;
    if (m.flags & modes::kModePHSync) v |= kTransDdiPhsync;
    if (o.type == OutType::kDp) v |= kTransDdiModeDpSst | ddi_port_width(o.dp.lanes);
    else v |= o.type == OutType::kHdmi ? kTransDdiModeHdmi : kTransDdiModeDvi;
    return v;
}

// Link rate and lane count: the lowest configuration with enough bandwidth (intel_dp_compute_link_config_wide()).
// DP sinks take only the DPCD max-rate ladder; intermediate rates are eDP only (intel_dp_set_dpcd_sink_rates()).
bool dp_pick_link(Output& o, const ModeTiming& m, uint32_t start_rate) {
    static constexpr uint32_t kRates[] = {162000, 270000, 540000, 810000};
    const uint32_t sink_max = o.dp.dpcd[1] * 27000u, sink_lanes = o.dp.dpcd[2] & 0x1f;
    for (uint32_t rate : kRates) {
        if (rate < start_rate || rate > sink_max || rate > 810000) continue;
        for (uint32_t lanes = 1; lanes <= sink_lanes && lanes <= 4; lanes <<= 1)
            if (dp_required_rate(m.clock, m.hdisplay, lanes, 24) <= rate * lanes) {
                o.dp.rate = rate, o.dp.lanes = lanes;
                return true;
            }
    }
    return false;
}

void disable_planes(Device& d) {
    d.wr(kCurCntr, 0);
    d.wr(kCurBase, 0);
    d.wr(kPlaneCtl, 0);
    d.wr(kPlaneSurf, 0);
}

bool enable_output(Device& d, Output& o, const ModeTiming& m) {
    Display& ds = disp(d);
    const PortInfo& p = *o.port;
    ds.pll = p.pll0;
    if (o.type == OutType::kDp ? !dp_pll_calc(o.dp.rate, ds.ref_khz, ds.pll_state)
                               : !wrpll_calc(m.clock, ds.ref_khz, ds.pll_state))
        return d.fail("modeset: no DPLL dividers for the clock");
    ds.port_clock = o.type == OutType::kDp ? o.dp.rate : m.clock;
    if (!cdclk_set(d, cdclk_for_pixclk(m.clock))) return false;
    if (!dpll_enable(d, ds.pll, ds.pll_state)) return false;
    ddi_clock_enable(d, p.phy, ds.pll);
    if (!power_well_enable(d, kPwrWellCtlDdi, p.port, 0)) return d.fail("modeset: DDI IO power well failed");
    d.wr(trans_clk_sel(kTrans), tgl_trans_clk_sel_port(p.port));

    if (o.type == OutType::kDp) {
        d.wr(trans_ddi_func_ctl(kTrans), func_ctl(o, m) & ~kTransDdiEnable); // intel_ddi_config_transcoder_func()
        if (!dp_link_train(d, o, kTrans)) return false;
    }

    d.wr(kPipeSrc, uint32_t(m.hdisplay - 1) << 16 | uint32_t(m.vdisplay - 1));
    d.wr(kPipeMisc, kPipeMiscRoundingTrunc); // 8 bpc, no dithering
    if (o.type == OutType::kDp) {
        DpMn mn;
        dp_m_n(m.clock, 24, o.dp.lanes, o.dp.rate, mn);
        d.wr(trans_data_m1(kTrans), (mn.tu - 1) << kTuSizeShift | mn.data_m);
        d.wr(trans_data_n1(kTrans), mn.data_n);
        d.wr(trans_link_m1(kTrans), mn.link_m);
        d.wr(trans_link_n1(kTrans), mn.link_n); // arms the M/N update, written last
    }
    write_timings(d, m);
    d.rmw(kChickenTrans, kFrameStartDelayMask, 0);
    d.wr(kTransConf, 0); // progressive
    for (uint32_t i = 0; i < 2; ++i) d.wr(kPsCtrl[i], 0), d.wr(kPsWinPos[i], 0), d.wr(kPsWinSz[i], 0);
    uint32_t linetime = (m.htotal * 8000 + m.clock - 1) / m.clock;
    d.wr(kWmLinetime, linetime > 0x1ff ? 0x1ff : linetime);
    d.rmw(kPipeChicken, 0, kPipeChickenBits);

    d.wr(trans_ddi_func_ctl2(kTrans), 0);
    d.wr(trans_ddi_func_ctl(kTrans), func_ctl(o, m));
    d.rmw(kTransConf, 0, kTransConfEnable);
    (void)d.rd(kTransConf);

    if (o.type != OutType::kDp) { // intel_ddi_enable_hdmi()
        uint32_t levels[4];
        for (uint32_t& l : levels) l = tables::kHdmiTransDefault; // no VBT HDMI level override
        combo_phy_set_levels(d, p, o.type, m.clock, 4, levels);
        combo_phy_power_up_lanes(d, p, 4);
        d.wr(ddi_buf_ctl(p.port), kDdiBufEnable);
        (void)d.rd(ddi_buf_ctl(p.port));
        if (!d.wait(ddi_buf_ctl(p.port), kDdiBufIsIdle, 0, 10000)) d.log("modeset: DDI buffer did not become active");
    }
    d.wr(kPipeMbusDboxCtl, kMbusDboxValue);
    return true;
}

} // namespace

// skl_read_wm_latency() and adjust_wm_latency() (skl_watermark.c:3151-3313).
void wm_read_latency(Device& d) {
    Display& ds = disp(d);
    ds.wm_levels = 8;
    for (uint32_t half = 0; half < 2; ++half) {
        uint32_t v = half;
        if (!pcode_rw(d, kPcodeReadMemLatency, v, nullptr, 20)) {
            d.log("display: pcode memory latency read failed, half ", half);
            v = 0;
        }
        for (uint32_t i = 0; i < 4; ++i) ds.mem_latency_us[half * 4 + i] = v >> (8 * i) & 0xff;
    }
    uint32_t* wm = ds.mem_latency_us;
    for (uint32_t l = 1; l < 8; ++l)
        if (!wm[l]) {
            for (uint32_t k = l + 1; k < 8; ++k) wm[k] = 0;
            break;
        }
    for (uint32_t l = 1; l < 8 && wm[l]; ++l)
        if (wm[l] < wm[l - 1]) wm[l] = wm[l - 1];
    if (!wm[0]) { // WaWmMemoryReadLatency: 3 us on display version 12
        wm[0] += 3;
        for (uint32_t l = 1; l < 8 && wm[l]; ++l) wm[l] += 3;
    }
    uint32_t sagv = 0;
    ds.sagv_block_us = pcode_rw(d, kPcodeReadSagvBlockTime, sagv, nullptr, 20) ? sagv : 0;
    d.log("display: WM latency us L0 ", wm[0], " L1 ", wm[1]);
}

bool modeset(Device& d, Output& o, const ModeTiming& m) {
    Display& ds = disp(d);
    if (!m.clock || !m.htotal || !m.vtotal) return d.fail("modeset: invalid timing");
    if (ds.pipe_on) modeset_off(d);
    if (o.type == OutType::kDp) {
        bool trained = false;
        for (uint32_t start = 0; !trained && dp_pick_link(o, m, start); start = o.dp.rate + 1) {
            trained = enable_output(d, o, m);
            if (!trained) modeset_off(d);
        }
        if (!trained) return d.fail("modeset: DP link training failed at every link rate");
    } else if (m.clock > o.max_clock) {
        return d.fail("modeset: pixel clock above the TMDS limit");
    } else if (!enable_output(d, o, m)) {
        modeset_off(d);
        return false;
    }
    ds.active = &o;
    ds.mode = m;
    ds.pipe_on = true;
    if (!allocate_ddb(ds, m)) d.log("modeset: DDB allocation failed, watermarks level 0 only");
    return true;
}

void modeset_off(Device& d) {
    Display& ds = disp(d);
    disable_planes(d);
    d.rmw(kTransConf, kTransConfEnable, 0);
    (void)d.wait(kTransConf, kTransConfState, 0, 100000);
    d.rmw(trans_ddi_func_ctl(kTrans), kTransDdiEnable | kTransDdiPortMask | kTransDdiModeMask, 0);
    for (const PortInfo& p : kPorts) {
        if (!(d.rd(ddi_buf_ctl(p.port)) & kDdiBufEnable)) continue;
        d.rmw(ddi_buf_ctl(p.port), kDdiBufEnable, 0);
        d.rmw(dp_tp_ctl(kTrans), kDpTpEnable, 0);
        (void)d.wait(ddi_buf_ctl(p.port), kDdiBufIsIdle, kDdiBufIsIdle, 10000);
        ddi_clock_disable(d, p.phy);
        power_well_disable(d, kPwrWellCtlDdi, p.port);
    }
    d.wr(trans_clk_sel(kTrans), 0);
    if (ds.port_clock) dpll_disable(d, ds.pll);
    ds.port_clock = 0;
    ds.pipe_on = false;
    ds.active = nullptr;
}

bool fb_ok(const Display& ds, const PlaneFb& fb) { return ds.pipe_on && !(fb.gtt & 0xfff) && fb.pitch && !(fb.pitch % stride_unit(fb)); }

// Universal plane 1: XRGB8888, programmed in icl_plane_update_noarm/arm order (skl_universal_plane.c:1549-1693).
bool plane_enable(Device& d, const PlaneFb& fb) {
    Display& ds = disp(d);
    if (!fb_ok(ds, fb)) return false;
    ds.shown = fb;
    const ModeTiming& m = ds.mode;
    d.wr(kPlaneStride, fb.pitch / stride_unit(fb));
    d.wr(kPlanePos, 0);
    d.wr(kPlaneSize, uint32_t(m.vdisplay - 1) << 16 | uint32_t(m.hdisplay - 1));
    d.wr(kPlaneKeyval, 0);
    d.wr(kPlaneKeymsk, 0);
    d.wr(kPlaneKeymax, 0xffu << 24);
    d.wr(kPlaneOffset, 0);
    d.wr(kPlaneAuxDist, 0);
    d.wr(kPlaneCusCtl, 0);
    d.wr(kPlaneColorCtl, kPlaneGammaDisable);
    write_plane_wm(d);
    write_cursor_wm(d);
    d.wr(kPlaneCtl, plane_ctl(fb));
    d.wr(kPlaneSurf, static_cast<uint32_t>(fb.gtt));
    return true;
}

// PLANE_SURF arms the flip at the next vblank start; vsync waits for the frame counter to advance. Another layout waits for
// the flip before, which would else take the new stride with the old address.
bool plane_flip(Device& d, const PlaneFb& fb, bool vsync) {
    Display& ds = disp(d);
    if (!fb_ok(ds, fb)) return false;
    const PlaneFb old = ds.shown;
    ds.shown = fb;
    if (old.tiled_y != fb.tiled_y || old.pitch != fb.pitch) {
        if (!d.wait(kPlaneSurfLive, 0xfffff000, static_cast<uint32_t>(old.gtt), 100000)) d.log("display: flip before did not complete");
        d.wr(kPlaneStride, fb.pitch / stride_unit(fb));
        write_plane_wm(d);
        d.wr(kPlaneCtl, plane_ctl(fb));
    }
    const uint32_t frame = d.rd(kPipeFrmCount);
    d.wr(kPlaneSurf, static_cast<uint32_t>(fb.gtt));
    if (vsync) (void)d.wait_for([&] { return d.rd(kPipeFrmCount) != frame; }, 100000);
    return true;
}

// 64x64 ARGB cursor: CURPOS then CURBASE arms; enabling from off is armed by CURCNTR (intel_cursor.c:652-719).
bool cursor_update(Device& d, int32_t x, int32_t y, bool visible) {
    Display& ds = disp(d);
    if (!ds.pipe_on || !ds.cursor.mem.gtt) return false;
    x -= static_cast<int32_t>(ds.cur_hot_x);
    y -= static_cast<int32_t>(ds.cur_hot_y);
    const uint32_t pos = (y < 0 ? 1u << 31 | static_cast<uint32_t>(-y) << 16 : static_cast<uint32_t>(y) << 16) |
                         (x < 0 ? 1u << 15 | static_cast<uint32_t>(-x) : static_cast<uint32_t>(x));
    const bool on = visible && x > -64 && y > -64 && x < ds.mode.hdisplay && y < ds.mode.vdisplay;
    if (on != ds.cur_visible) {
        write_cursor_wm(d);
        d.wr(kCurFbcCtl, 0);
        d.wr(kCurCntr, on ? kCurMode64Argb : 0);
        ds.cur_visible = on;
    }
    d.wr(kCurPos, pos);
    d.wr(kCurBase, on ? static_cast<uint32_t>(ds.cursor.mem.gtt) : 0);
    return true;
}

} // namespace fb::xe
