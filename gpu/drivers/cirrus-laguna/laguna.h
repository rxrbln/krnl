// Cirrus Logic CL-GD5464 / 5464BD / 5465 (Laguna3D) driver internals
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "core/vec.h"
#include "drivers/cirrus-laguna/laguna_regs.h"
#include "drivers/cirrus-laguna/mmio.h"
#include "drivers/common/mode.h"
#include "drivers/common/tnl.h"
#include "drivers/common/vga_io.h"
#include "drivers/fb_drv.h"

namespace fb::laguna {

namespace pipe = gpu::pipe;
using abi::PipeFmt;

constexpr uint32_t kMaxLevels = kMaxTexLog2 + 1;

// A texture in video memory: a rectangle of the global pitch, its levels inside it. The engine samples levels of at least
// 16 texels in each direction: smaller power of two levels are stored scaled up, others padded with their edge texels.
struct TexLayout {
    uint32_t cpp = 0, levels = 0;
    uint32_t w = 0, h = 0;                               // of the rectangle, bytes and lines
    uint32_t lw[kMaxLevels] = {}, lh[kMaxLevels] = {};   // size of a level, texels
    uint32_t sw[kMaxLevels] = {}, sh[kMaxLevels] = {};   // stored size, texels
    uint32_t x[kMaxLevels] = {}, y[kMaxLevels] = {};     // origin of a level in the rectangle, bytes and lines
    bool init(PipeFmt fmt, abi::PipeTexTarget target, uint32_t width, uint32_t height, uint32_t levels, uint32_t pitch);
    bool init_zs(uint32_t width, uint32_t height, uint32_t pitch); // Z16: lines of the whole pitch from byte 0
    uint32_t kx(uint32_t l) const { return fixed_pow2(lw[l]) ? sw[l] / lw[l] : 1u; } // texel repeats when scaled up
    uint32_t ky(uint32_t l) const { return fixed_pow2(lh[l]) ? sh[l] / lh[l] : 1u; }
    static bool fixed_pow2(uint32_t v) { return !(v & (v - 1u)); }
};

// Video memory of the texture heap: whole rows of the global pitch, 16 line aligned
struct Page {
    uint64_t off = 0;
    uint32_t rows = 0, used = 0; // rows the shelves took
    bool live = false;
};
// Rows of a page that hold rectangles of up to h lines
struct Shelf {
    uint32_t page = 0, y = 0, h = 0, live = 0;
};
// A free byte range of a shelf
struct Span {
    uint32_t shelf = 0, x = 0, w = 0;
};
// A placed texture (hw_bo_place); the slot in LgDev::tex is its key
struct TexEntry {
    bool live = false, lost = false; // lost: no room after a change of the pitch, the key stays until hw_bo_unplace
    bool dirty_pad = false; // drawn to: the padding of its levels is stale
    uint32_t serial = 0, width = 0, height = 0, levels = 0;
    PipeFmt fmt = PipeFmt::kNone;
    abi::PipeTexTarget target = abi::PipeTexTarget::k2D;
    TexLayout lay;
    uint32_t page = 0, shelf = 0, sx = 0; // where in the heap
    uint32_t x = 0, y = 0;                // origin of the rectangle in the aperture: bytes, lines
};

struct LgDev {
    FbDev base;
    abi::IoRing* ring = nullptr;
    uintptr_t mmio = 0;
    uint16_t device = 0;
    uint8_t rev = 0;
    bool is_5465() const { return device == kDev5465; }
    bool is_5464() const { return device == kDev5464 || device == kDev5464Bd; }
    uint32_t vram = 0, il = 0; // bytes; memory interleave code of TILE, DTTC and TILECTRL
    uint32_t pitch = 0;        // global pitch of the tiled frame buffer, 0 before the first mode
    // Engines
    uint32_t last = 0; // the engine used last: 1 BitBLT, 2 3D
    uint32_t qfree = 0; // queue slots known free
    uint32_t bitmask = ~0u; // plane mask of the BitBLT engine
    bool dead = false;
    uint32_t shadow[(kRegLast - k3dParam) / 4 + 1] = {};
    bool shadow_ok[(kRegLast - k3dParam) / 4 + 1] = {};
    bool tex_wait = false; // textured primitives wait for the texture unit (mipmapped textures, as the vendor)
    // Textures
    gpu::Vec<TexEntry> tex;
    gpu::Vec<Page> pages;
    gpu::Vec<Shelf> shelves;
    gpu::Vec<Span> spans;
    // Display
    vga::Io legacy; // the VGA ports of SR07 and GR06-0B, where the platform has them
    uint32_t scan_off = 0;
    gpu::Vec<uint8_t> edid;
    // Counters
    uint64_t triangles = 0, prims = 0, packets = 0, fills = 0, copies = 0, lockups = 0, tex_bytes = 0;
};

extern LgDev g_lg;

inline LgDev* dev_of(FbDev* self) { return reinterpret_cast<LgDev*>(self); }

void sleep_ms(LgDev* d, uint32_t ms);
uint64_t now_us(LgDev* d);

// Engines (driver.cc)
bool supported_device(uint16_t device);
void bar_indices(uint16_t device, uint32_t& fb_bar, uint32_t& mmio_bar);
uint32_t min_mmio_size(uint16_t device);
const char* chip_name(uint16_t device);
bool wait_status(LgDev* d, uint32_t mask);
bool use_2d(LgDev* d);
bool use_3d(LgDev* d);
bool queue(LgDev* d, uint32_t slots);
bool port_packet(LgDev* d, const uint32_t* w, uint32_t n);
bool port_reg(LgDev* d, uint32_t reg, uint32_t v);
void shadow_reset(LgDev* d);
bool engine_idle(LgDev* d);
void lg_wait_idle(FbDev* self);

// Display (laguna_display.cc)
bool pll_values(uint32_t khz, uint32_t& n, uint32_t& den, uint32_t& post, uint32_t& out_khz);
uint32_t fifo_threshold(uint32_t khz, uint32_t bytes_pp);
uint32_t global_pitch(uint32_t width, uint32_t cpp);
uint32_t tile_phys_addr(const LgDev* d, uint32_t x, uint32_t y);
bool lg_hw_set_mode(FbDev* self, uint32_t width, uint32_t height, uint32_t depth);
bool lg_hw_set_scanout(FbDev* self, uint32_t vram_off, bool vsync);
bool lg_display_init(LgDev* d);
bool wait_vretrace(LgDev* d);

// BitBLT engine (laguna_2d.cc): rectangles of the global pitch in bytes; ranges of other pitches row by row
bool fill_rect(LgDev* d, uint32_t x, uint32_t y, uint32_t w, uint32_t h, uint32_t pattern, uint32_t mask);
bool copy_rect(LgDev* d, uint32_t dx, uint32_t dy, uint32_t sx, uint32_t sy, uint32_t w, uint32_t h);
struct Surf2d {
    uint64_t off;
    uint32_t pitch, cpp;
};
bool fill_2d(LgDev* d, const Surf2d& s, uint32_t x, uint32_t y, uint32_t w, uint32_t h, uint32_t value, uint32_t mask);
bool copy_2d(LgDev* d, const Surf2d& dst, uint32_t dx, uint32_t dy, const Surf2d& src, uint32_t sx, uint32_t sy, uint32_t w, uint32_t h);
bool replicate(uint32_t value, uint32_t cpp, uint32_t& out);
void init_2d(FbDev& b);

// Textures (laguna_tex.cc)
uint32_t texel_format(PipeFmt fmt);
TexEntry* tex_find(LgDev* d, const pipe::Texture& t);
TexEntry* tex_of_surface(LgDev* d, const pipe::Surface& s);
TexEntry* zs_of_surface(LgDev* d, const pipe::Surface& s);
uint32_t tex_count(const LgDev* d);
bool tex_repad(LgDev* d, TexEntry& e);
bool heap_reclaim(LgDev* d);
void init_tex(FbDev& b);
uint64_t zs_bytes(const LgDev* d, uint32_t height);
bool tex_save(LgDev* d, gpu::Vec<uint8_t>& out);
void tex_restore(LgDev* d, uint32_t old_pitch, const gpu::Vec<uint8_t>& saved);

// 3D (laguna_3d.cc)
void init_pipe(FbDev& b);
bool lg_draw_tris(FbDev* self, const pipe::State& st, const tnl::Batch& b);

} // namespace fb::laguna
