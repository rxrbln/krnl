// 3Dlabs Permedia 2 / 2v / 3 / GLINT R4 driver: device state shared by its parts
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "common/klog.h"
#include "drivers/3dlabs-common/glint.h"
#include "drivers/3dlabs-permedia/pm_regs.h"
#include "drivers/common/fixed_util.h"
#include "drivers/common/mode.h"
#include "drivers/fb_drv.h"

namespace fb::pm {

namespace pipe = gpu::pipe;
using abi::PipeFmt;

enum class Chip : uint8_t { kPm2, kPm2v, kPm3, kR4 };

// Video timing and RAMDAC values of a mode, computed without the hardware (pm_display.cc)
struct VideoRegs {
    uint32_t htotal = 0, hg_end = 0, hb_end = 0, hs_start = 0, hs_end = 0, vtotal = 0, vb_end = 0, vs_start = 0,
             vs_end = 0, stride = 0, video_control = 0;
    uint8_t pll[3] = {}; // TVP4020: M, N, P; RD: pre, feedback, post
    uint32_t clock = 0;  // kHz the PLL makes
    uint8_t cmr = 0, mcr = 0;                         // TVP4020
    uint8_t misc = 0, sync = 0, pixel_size = 0, color_format = 0; // RD
};

// A texture on one hardware unit (pm_3d.cc)
constexpr uint32_t kMaxLevels = 12; // 2048 texels, the largest map of both chips
struct TexUnit {
    uint32_t unit = 0;                                      // state unit
    uint32_t cpp = 4, fmt = 0, wl = 0, hl = 0, levels = 1; // levels from the base level, log2 of its map size
    uint64_t addr[kMaxLevels] = {};
    uint32_t pitch[kMaxLevels] = {}; // texels
    bool tiled[kMaxLevels] = {};
    bool alpha = true, mip = false, mip_linear = false, min_linear = false, mag_linear = false;
    uint32_t wrap[2] = {};
    float scale[2] = {1, 1}, period[2] = {}; // coordinates to map units, repeat period in map units (0: clamped)
    float w = 1, h = 1;                     // base level size for the level of detail
    float bias = 0, min_lod = 0, max_lod = 0;
};

// Render target or depth buffer of a draw
struct Target {
    uint64_t off = 0;
    uint32_t pitch = 0, cpp = 0, w = 0, h = 0; // pitch in pixels
};

// Register values of a draw derived from the state (pm_3d.cc), cached per state generation
struct Draw {
    Target fb, lb;
    bool color = false, depth = false, fog = false, sum = false;
    pipe::Rect clip;
    uint32_t delta = 0, render = 0, fog_color = 0, fb_read = 0, fb_write = 0, fb_mask = ~0u, dither = 0, blend = 0,
             blend_alpha = 0, logic = 0, lb_read = 0, lb_write = 0, lb_format = 0, window = 0, depth_mode = 0,
             stencil_mode = 0, stencil_data = 0, alpha_test = 0, pixel_size = 0;
    uint32_t ntex = 0;
    TexUnit tex[2];
    // Permedia 2: TextureColorMode, TextureDataFormat; alpha per primitive (no alpha interpolation, no alpha test)
    uint32_t tcm = 0, tdf = 0;
    bool alpha_flat = false;        // vertex alpha that matters: one value per primitive
    uint8_t alpha_mode = 0;         // 0 off, 1 vertex alpha on the CPU, 2 texel alpha by the chroma test
    bool alpha_modulate = false;    // chroma bounds scaled by the vertex alpha
    abi::PipeCompare alpha_func = abi::PipeCompare::kAlways;
    uint8_t alpha_ref = 0;
    // Permedia 3
    uint32_t coord_mode = 0, index_mode[2] = {}, filter_mode = 0, app_mode = 0, composite = 0, comp_color[2] = {},
             comp_alpha[2] = {}, comp_factor[2] = {}, env_color = 0, border[2] = {}, lod_bias = 0, lod_range = 0;
    bool lod_tri = false; // levels of detail per primitive (two units)
};

struct PmDev {
    FbDev base;
    abi::IoRing* io = nullptr;
    uintptr_t mmio = 0;
    volatile uint8_t* vram = nullptr;
    Chip chip = Chip::kPm2;
    uint32_t bdf = 0, irq = 0;
    glint::Ring ring;
    uintptr_t dma_va = 0;
    // memory setup restored after a reset
    uint32_t mem_control = 0, boot_address = 0, mem_config = 0, local_mem[kPm3LocalMemRegs] = {};
    bool reset_enabled = true; // Permedia 3: off by default, it was never tried
    // display
    uint32_t ref_khz = kTvpRefKhz;
    modes::EdidInfo edid;
    modes::ModeTiming mode;
    uint32_t scanout = 0;
    uint64_t flip_batch = 0, flip_done_us = 0; // batch of the last SuspendUntilFrameBlank, when it was seen done
    uint32_t flip_starts = 0, flip_line = 0;
    bool flip_pending = false, flip_seen = false;
    uint32_t cursor_hot_x = 0, cursor_hot_y = 0;
    bool cursor_loaded = false;
    // 3D: the engine state after the last draw, and the derived state of the last draw's pipe state
    bool engine_dirty = true, engine_3d = false; // 3D state to send again; units left set that 2D needs off
    const pipe::State* prep_st = nullptr;
    uint32_t prep_gen = 0, prep_fill = 0, prep_id = 0, sent_id = 0; // sent_id: the prepared state the engine has
    bool prep_ok = false, prep_failed = false;
    Draw prep;
    uint32_t tex_level = ~0u; // PM2: the level and filter bound now, ~0 none
    bool tex_bilinear = false;
    uint32_t alpha_scaled = 255; // PM2: vertex alpha the chroma bounds are for
    uint32_t lod[2] = {~0u, ~0u}; // PM3: LOD, LOD1 sent
    float tex_k[2] = {1, 1};  // PM3: scale of S, T, Q of the primitive
    float tex_off[2][2] = {}; // whole periods taken off the coordinates
    bool query = false;       // triangles only for their notes (FbDev::fixed_batch_exact), nothing is sent
    glint::DeltaStores stores;
    uint64_t draws = 0, tris = 0, tex_uploads = 0, resets = 0;
};

extern PmDev g_pm;
inline PmDev* dev_of(FbDev* f) { return reinterpret_cast<PmDev*>(f); }
inline const PmDev* dev_of(const FbDev* f) { return reinterpret_cast<const PmDev*>(f); }
inline bool is_pm3_chip(Chip c) { return c == Chip::kPm3 || c == Chip::kR4; }
inline bool is_pm3(const PmDev* d) { return is_pm3_chip(d->chip); }

// Commands of the next batch: room for n words, then the writes
inline bool room(PmDev* d, uint32_t n) { return glint::ring_room(d->ring, n); }
inline void reg(PmDev* d, uint32_t tag, uint32_t v) { glint::ring_reg(d->ring, tag, v); }

// driver.cc
Chip chip_of_device(uint16_t device);
void emit_reset(PmDev* d);
void pm_wait_idle(FbDev* self);
bool pm_flush_wait(PmDev* d);

// pm_display.cc
bool video_regs(Chip chip, uint32_t ref_khz, const modes::ModeTiming& m, uint32_t depth, uint32_t pitch, VideoRegs& out);
uint32_t max_clock(Chip chip);
uint32_t tvp_pll(uint32_t khz, uint32_t ref, uint8_t& m, uint8_t& n, uint8_t& p);
uint32_t pm2v_pll(uint32_t khz, uint32_t ref, uint8_t& pre, uint8_t& fb, uint8_t& post);
uint32_t pm3_pll(uint32_t khz, uint32_t ref, uint8_t& pre, uint8_t& fb, uint8_t& post);
uint32_t pm4_pll(uint32_t khz, uint32_t ref, uint8_t& pre, uint8_t& fb, uint8_t& post);
bool pm_hw_set_mode(FbDev* self, uint32_t w, uint32_t h, uint32_t depth);
bool pm_hw_set_scanout(FbDev* self, uint32_t off, bool vsync);
bool pm_hw_scanout_pending(FbDev* self);
bool pm_hw_queue_scanout(FbDev* self, uint32_t off);
bool pm_hw_cursor_set(FbDev* self, const uint32_t* argb, uint32_t hot_x, uint32_t hot_y);
bool pm_hw_cursor_move(FbDev* self, int32_t x, int32_t y, bool visible);
void pm_read_edid(PmDev* d);
uint32_t screen_pitch(Chip chip, uint32_t w, uint32_t bpp);

// pm_2d.cc
void pm_init_2d(FbDev& b);
bool fill(PmDev* d, uint64_t off, uint32_t pitch_px, uint32_t cpp, const pipe::Rect& r, uint32_t pixel, uint32_t mask);

// pm_3d.cc
void pm_init_pipe(FbDev& b);

} // namespace fb::pm
