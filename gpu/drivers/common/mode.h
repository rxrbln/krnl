// Vendor-neutral display modes: EDID parsing, VESA DMT/CVT timings and mode selection
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
//
// Shared by the NVIDIA (nv-common/disp.cc) and Intel Xe display code; DMT table from gen/dmtgen.cc.

#pragma once

#include "core/vec.h"
#include <stddef.h>
#include <stdint.h>

namespace fb::modes {

inline constexpr uint16_t kModePHSync = 0x01, kModeNHSync = 0x02, kModePVSync = 0x04, kModeNVSync = 0x08;
inline constexpr uint16_t kModeInterlace = 0x10;

struct ModeTiming {
    uint32_t clock = 0; // kHz
    uint16_t hdisplay = 0, hsync_start = 0, hsync_end = 0, htotal = 0;
    uint16_t vdisplay = 0, vsync_start = 0, vsync_end = 0, vtotal = 0;
    uint16_t flags = 0;
    bool preferred = false;
};

struct DmtRow {
    uint32_t clock;
    uint16_t hd, hss, hse, ht, vd, vss, vse, vt, flags;
    bool rb;
};
struct Est3Row {
    uint16_t w, h, hz;
    bool rb;
};

struct EdidInfo {
    gpu::Vec<ModeTiming> modes; // detailed timings first, the preferred one at index 0
    gpu::Vec<uint8_t> raw;      // raw EDID bytes (128 * N)
    uint32_t max_clock = 0;     // kHz from the range limits descriptor, 0 if absent
    uint32_t min_vhz = 0, max_vhz = 0, min_hkhz = 0, max_hkhz = 0;
    uint8_t revision = 0;
    uint8_t pcm_rates = 0; // 16-bit stereo PCM the sink plays: 32, 44.1, 48, 88.2, 96, 176.4, 192 kHz from bit 0 on
    bool valid = false, digital = false, hdmi = false, has_range = false, cvt_std = false;
};

bool edid_parse(const uint8_t* data, size_t len, EdidInfo& out);
[[nodiscard]] uint32_t mode_refresh(const ModeTiming& m); // Hz, rounded
bool mode_dmt(uint32_t w, uint32_t h, uint32_t hz, bool rb, ModeTiming& out);
bool mode_cvt(uint32_t w, uint32_t h, uint32_t hz, bool reduced, ModeTiming& out);
[[nodiscard]] bool mode_in_range(const EdidInfo& e, const ModeTiming& m);
// Best timing for w x h: EDID modes first; DMT/CVT fallbacks only without EDID or within its range limits.
bool mode_pick(const EdidInfo* edid, uint32_t w, uint32_t h, uint32_t max_clock, ModeTiming& out);
// Preferred EDID mode within max_clock, else the largest usable one; false without usable EDID modes.
bool mode_preferred(const EdidInfo& e, uint32_t max_clock, ModeTiming& out);
// CEA-861 video code of a progressive timing up to 148.5 MHz, 0 without one; aspect: 1 4:3, 2 16:9, 0 no picture aspect.
uint8_t mode_cea_vic(const ModeTiming& m, uint8_t* aspect);

} // namespace fb::modes
