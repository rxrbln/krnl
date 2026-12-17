// Intel Xe (DG1) display engine state: ports, PLLs, CDCLK, outputs, pipe A and its planes
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "xe.h"
#include "regs.h"
#include "drivers/common/mode.h"

namespace fb::xe {

using modes::ModeTiming;

// DG1 ports A, B, TC1 (= D) and TC2 (= E); all four PHYs are combo PHYs (intel_display_device.c:1047-1057).
struct PortInfo {
    uint8_t port;  // PORT_* enum value: register index of DDI_BUF_CTL, AUX, TRANS_DDI_FUNC_CTL port select
    uint8_t phy;   // combo PHY A..D
    uint8_t pll0;  // first of the two DPLLs the PHY may use (intel_dpll_mgr.c:3386-3395)
    uint8_t ddc;   // GMBUS pin, phy + 1 (intel_hdmi.c:2942-2945)
    uint8_t hpd;   // SDE hotplug pin index (hpd_sde_dg1)
    char name;
};
inline constexpr PortInfo kPorts[] = {
    {0, 0, 0, 1, 0, 'A'},
    {1, 1, 0, 2, 1, 'B'},
    {3, 2, 2, 3, 2, 'D'},
    {4, 3, 2, 4, 3, 'E'},
};
inline constexpr uint32_t kNumPorts = sizeof(kPorts) / sizeof(kPorts[0]);

enum class OutType : uint8_t { kNone, kHdmi, kDvi, kDp };

struct PllState {
    uint32_t cfgcr0 = 0, cfgcr1 = 0;
};

struct DpLink {
    uint8_t dpcd[16]{};      // DPCD receiver capabilities 0x000-0x00f
    uint32_t rate = 0;        // link symbol clock kHz (162000, 270000, 540000, 810000)
    uint32_t lanes = 0;
    uint8_t vswing[4]{}, preemph[4]{};
    bool enhanced = false;
};

struct Output {
    const PortInfo* port = nullptr;
    OutType type = OutType::kNone;
    modes::EdidInfo edid;
    DpLink dp;
    uint32_t max_clock = 0; // kHz: TMDS limit for HDMI/DVI, max link rate x lanes data rate for DP
};

struct DpMn {
    uint32_t data_m = 0, data_n = 0, link_m = 0, link_n = 0, tu = 0;
};

struct Plane {
    Mem mem;            // LMEM + GGTT mapping
    uint32_t ddb_start = 0, ddb_end = 0; // DBUF blocks, end exclusive
    uint32_t wm[8]{};   // PLANE_WM / CUR_WM level values
    uint32_t wm_trans = 0;
};

// What the primary plane shows: linear rows or Y tiles
struct PlaneFb {
    uint64_t gtt = 0;
    uint32_t pitch = 0;
    bool tiled_y = false;
};

struct Display {
    uint32_t ref_khz = 0;      // CDCLK / DPLL reference (DSSM)
    uint32_t cdclk_khz = 0, cdclk_vco = 0, voltage = 0;
    bool core_ok = false;
    Output outputs[kNumPorts]; // per kPorts entry, type kNone if nothing answered
    Output* active = nullptr;
    uint32_t pll = 0;          // DPLL id driving the active port
    PllState pll_state;
    uint32_t port_clock = 0;   // kHz: TMDS character rate or DP link rate
    ModeTiming mode;
    bool pipe_on = false;
    uint32_t mem_latency_us[8]{}; // WM latency per level from pcode, 0 = level unusable
    uint32_t wm_levels = 0;
    uint32_t sagv_block_us = 0;
    Plane primary, cursor;
    uint32_t wm_tiled[8]{}; // PLANE_WM for Y tiles
    PlaneFb shown;
    uint64_t fb_gtt = 0;       // GGTT address of FbDev::pixels (offset 0 of the gpu-srv pool)
    uint32_t cur_hot_x = 0, cur_hot_y = 0;
    bool cur_visible = false;
};

// dpll.cc: pure computations, then programming.
bool wrpll_calc(uint32_t port_clock, uint32_t ref_khz, PllState& out);
bool dp_pll_calc(uint32_t link_rate, uint32_t ref_khz, PllState& out);
uint32_t pll_freq(const PllState& s, uint32_t ref_khz); // port clock in kHz
bool dpll_enable(Device& d, uint32_t pll, const PllState& s);
void dpll_disable(Device& d, uint32_t pll);
void ddi_clock_enable(Device& d, uint32_t phy, uint32_t pll);
void ddi_clock_disable(Device& d, uint32_t phy);

// disp_core.cc
bool display_core_init(Device& d);
bool power_well_enable(Device& d, uint32_t ctl, uint32_t idx, uint32_t fuse_pg);
void power_well_disable(Device& d, uint32_t ctl, uint32_t idx);
bool cdclk_set(Device& d, uint32_t min_khz);
uint32_t cdclk_for_pixclk(uint32_t pixel_khz);
void combo_phy_init(Device& d);

// ddi.cc
void combo_phy_set_levels(Device& d, const PortInfo& p, OutType t, uint32_t port_clock, uint32_t lanes,
                          const uint32_t* levels);
void combo_phy_power_up_lanes(Device& d, const PortInfo& p, uint32_t lanes);
bool dp_sink_power_on(Device& d, const PortInfo& p);
uint32_t dp_required_rate(uint32_t pixel_khz, uint32_t hdisplay, uint32_t lanes, uint32_t bpp);
void dp_m_n(uint32_t pixel_khz, uint32_t bpp, uint32_t lanes, uint32_t rate, DpMn& out);
bool hpd_connected(Device& d, const PortInfo& p);
void hpd_init(Device& d);
bool aux_xfer(Device& d, const PortInfo& p, const uint8_t* tx, uint32_t tx_len, uint8_t* rx, uint32_t& rx_len);
bool dpcd_read(Device& d, const PortInfo& p, uint32_t addr, uint8_t* buf, uint32_t len);
bool dpcd_write(Device& d, const PortInfo& p, uint32_t addr, const uint8_t* buf, uint32_t len);
bool aux_edid(Device& d, const PortInfo& p, gpu::Vec<uint8_t>& out);
bool dp_link_train(Device& d, Output& o, uint32_t trans);

// gmbus.cc
bool gmbus_edid(Device& d, uint32_t pin, gpu::Vec<uint8_t>& out);

// modeset.cc
bool modeset(Device& d, Output& o, const ModeTiming& m);
void modeset_off(Device& d);
bool plane_enable(Device& d, const PlaneFb& fb);
bool plane_flip(Device& d, const PlaneFb& fb, bool vsync);
bool cursor_update(Device& d, int32_t x, int32_t y, bool visible);
void wm_read_latency(Device& d);

inline Display& disp(Device& d) { return *d.disp; }

} // namespace fb::xe
