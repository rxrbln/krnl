// NVIDIA GF119+ EVO display: core/cursor channels, supervisor, TMDS/CRT/DP modesetting, flips and cursor
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "drivers/nv-common/disp.h"
#include "drivers/nv-common/dpaux.h"

namespace fb::nv {

// Per class differences of the GF119 display family (open-gpu-doc classes/display/README.txt).
struct DispGf119Class {
    const char* name;
    uint16_t core;     // core channel class: 0x917d (DISP021X, GK104-GK107) or 0x927d (DISP022X, GK110, GK208)
    uint8_t bl_kind;   // storage kind of block-linear colour surfaces in the scanout context DMA
    uint32_t hdmi_khz; // nouveau get_tmds_link_bandwidth() for HDMI sinks on Kepler
};
extern const DispGf119Class kDispGk104, kDispGk110, kDispGm107, kDispGm200, kDispGp100, kDispGp102;

// Armed or assembly state of one DAC/SOR (nouveau gf119_dac_state / gf119_sor_state).
struct Gf119Ior {
    uint8_t head = 0, proto_evo = 0xff, link = 0;
    int8_t outp = -1; // DCB index attached by software
};

// Assembly head state the supervisor works with (gf119_head_state).
struct Gf119Head {
    uint32_t hz = 0;
    uint16_t htotal = 0, vtotal = 0, hblanke = 0, vblanke = 0, hblanks = 0, vblanks = 0;
    uint8_t depth = 18;
};

// Trained DisplayPort link of the managed SOR.
struct Gf119Dp {
    AuxCh aux;
    DpOutp info;
    uint8_t dpcd[16]{};  // receiver capability field 0x000-0x00f
    uint8_t bw = 0, nr = 0;
    bool ef = false, up = false;
};

struct DispGf119 {
    const DispGf119Class* cls = nullptr;
    Bios bios;
    gpu::Vec<DcbOutput> outs;
    EdidInfo edid;
    int outp = -1; // managed DCB output
    uint32_t head = 0;
    uint32_t head_mask = 0, dac_mask = 0, sor_mask = 0;
    gpu::Vec<Gf119Ior> dac_arm, dac_asy, sor_arm, sor_asy; // sized by the OR counts of the chip
    gpu::Vec<Gf119Head> head_asy;                         // sized by the head count of the chip
    Gf119Dp dp;

    Mem inst, push, sync, curs;         // instance (RAMHT + ctxdmas), core push buffer, notifier, 2 cursor images
    uint32_t cur = 0, put = 0, max = 0; // push buffer positions in dwords
    gpu::Vec<uint32_t> batch;           // methods queued for the next kick
    bool evo = false, curs_chan = false;

    ModeTiming mode; // timing on the managed head
    uint64_t surf = 0;
    uint32_t pitch = 0;      // bytes per row of the scanned-out surface
    uint8_t block_h = 0;     // block-linear: log2 GOBs per block
    bool blocklinear = false;
    bool curs_on = false;
    uint32_t curs_idx = 0, hot_x = 0, hot_y = 0;
    int32_t curs_x = 0, curs_y = 0;
    uint32_t errors = 0, last_error = 0, supers = 0;
    const char* status = "probe";
    char status_buf[96]{};
};

// Shadows the VBIOS, finds the lit output and takes the display over; false leaves the boot framebuffer as is.
bool gf119_disp_init(Gpu& g, const DispGf119Class& cls);
void gf119_disp_hook(Gpu& g);
bool gf119_disp_set_mode(Gpu& g, uint32_t w, uint32_t h);
// Scans out `surf` at the current mode: pitch layout, or block-linear of `pitch` bytes (GOB multiple) and 2^block_h
// GOBs high blocks in the class' block-linear kind.
bool gf119_disp_flip(Gpu& g, uint64_t surf, uint32_t pitch, bool blocklinear, uint8_t block_h, bool vsync);
const char* gf119_disp_status(const Gpu& g);
// The armed scanout as " scanout=offset:pitch" from scanout_vram; block-linear as " scanout_blocklinear=<vram>"
// unless copy() names the pitch surface it is copied from (then with " scanout_copy=1").
void gf119_disp_scanout_status(Gpu& g, gpu::Vec<char>& out,
                               bool (*copy)(Gpu& g, uint64_t surf, uint64_t& key, uint32_t& pitch));

} // namespace fb::nv
