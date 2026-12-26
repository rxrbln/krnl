// NVIDIA Tesla/Fermi EVO display: core/cursor channels, supervisor, modesetting, flips and cursor
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "drivers/nv-common/bios.h"
#include "drivers/common/mode.h"
#include "core/vec.h"

namespace fb::nv {

using modes::EdidInfo;
using modes::ModeTiming;

// EVO raster fields as derived by nouveau dispnv50/head.c nv50_head_atomic_check_mode().
struct EvoRaster {
    uint32_t clock = 0; // kHz
    uint32_t h_active = 0, h_synce = 0, h_blanke = 0, h_blanks = 0;
    uint32_t v_active = 0, v_synce = 0, v_blanke = 0, v_blanks = 0, v_blank2s = 0, v_blank2e = 0;
    uint32_t blankus = 0;
    bool interlace = false;
};
bool evo_raster(const ModeTiming& m, EvoRaster& r);

// Per display class differences of the NV50 display family (nouveau nvkm/engine/disp/{nv50,g84,g94,gt200,
// gt215,mcp77,mcp89}.c, dispnv50/{core507d,core827d,head507d,head827d}.c).
struct DispClass {
    const char* name;
    uint16_t core;      // core channel class; 507d methods, or 827d from G84 on (GT214 class on GF100)
    bool m827d;         // HEAD_SET_CONTEXT_DMA_CURSOR/LUT exist; PARAMS carries no KIND/PART_STRIDE
    uint8_t sors;       // nv50_sor_cnt (2, mask 0x03000000) or g94_sor_cnt (4, mask 0x0f000000)
    uint32_t sor_state; // nv50_sor_state 0x610b70 or g94_sor_state 0x610794 (adds DP protocols 8/9)
    uint32_t dma_part;  // context DMA word 5: NV50 PART_256 (1 << 16), GF100 (2 << 16)
    uint32_t hdmi_khz;  // nouveau get_tmds_link_bandwidth() for HDMI sinks
    bool sor_war;       // g94_sor_war_2/war_3 around TMDS clock changes
};

extern const DispClass kDispNv50, kDispG84, kDispG94, kDispGt200, kDispMcp77, kDispGt215, kDispMcp89,
    kDispGf100;

inline constexpr uint32_t kDispHeads = 2, kDispDacs = 3, kDispSors = 4;
inline constexpr uint32_t kCursorSize = 64 * 64 * 4;

struct IorState {
    uint8_t head = 0, proto_evo = 0xff, link = 0;
    int8_t outp = -1; // DCB index attached by software (nouveau ior->arm/asy.outp)
};

struct Disp {
    const DispClass* cls = nullptr;
    Bios bios;
    gpu::Vec<DcbOutput> outs;
    EdidInfo edid;
    int outp = -1; // managed DCB output
    uint32_t head = 0;
    uint32_t dac_mask = 0, sor_mask = 0;
    IorState dac_arm[kDispDacs], dac_asy[kDispDacs], sor_arm[kDispSors], sor_asy[kDispSors];
    uint32_t head_khz[kDispHeads]{}; // assembly pixel clock captured at supervisor 1

    Mem inst, push, sync, curs;         // instance (RAMHT + ctxdmas), core push buffer, notifier, 2 cursor images
    uint32_t cur = 0, put = 0, max = 0; // push buffer positions in dwords
    gpu::Vec<uint32_t> batch;           // methods queued for the next kick
    uint32_t dp_control = 0; // armed SOR control for a firmware-trained DP link
    bool evo = false;
    bool curs_chan = false;

    ModeTiming mode;      // timing on the managed head
    bool flip_pending = false; // EVO owns notifier word zero until the queued UPDATE completes
    uint64_t surf = 0;    // VRAM address of the scanned-out surface
    uint32_t pitch = 0, fb_w = 0, fb_h = 0;
    uint32_t blocks = 0;  // block-linear scanout: row pitch in 64 byte GOBs (0: pitch layout)
    bool curs_on = false; // cursor enabled in the core channel
    uint32_t curs_idx = 0;
    uint32_t hot_x = 0, hot_y = 0;
    int32_t curs_x = 0, curs_y = 0;
    uint32_t errors = 0, last_error = 0;
    const char* status = "probe";
    char status_buf[96]{};
    const char* why = nullptr; // reason of the last disp_init failure
};

// Core channel method stream, also used by the host test.
inline constexpr uint32_t evo_mthd_hdr(uint32_t mthd, uint32_t count) { return count << 18 | (mthd & 0xffc); }
inline constexpr uint32_t evo_jump(uint32_t byte_off) { return 0x20000000 | (byte_off & 0xffc); }

// Shadows the VBIOS, finds the lit output and takes the display over; false leaves the boot framebuffer as is.
bool disp_init(Gpu& g, const DispClass& cls);
void disp_hook(Gpu& g);
bool disp_set_mode(Gpu& g, uint32_t w, uint32_t h);
// Scans out `surf` at the current mode: pitch layout (blocks 0) or one-GOB-high block-linear kind 0x70 surfaces.
bool disp_flip(Gpu& g, uint64_t surf, uint32_t blocks, bool vsync, bool queue = false);
bool disp_pending(Gpu& d);
const char* disp_status(const Gpu& g);
// What the display reads, as offset:pitch from scanout_vram, appended as " scanout=" to a status line. It comes
// from the armed head state; a block-linear surface counts as the pitch surface copy() names (scanout_copy=1)
void disp_scanout_status(Gpu& g, gpu::Vec<char>& out, bool (*copy)(Gpu& g, uint64_t surf, uint64_t& key, uint32_t& pitch));

} // namespace fb::nv
