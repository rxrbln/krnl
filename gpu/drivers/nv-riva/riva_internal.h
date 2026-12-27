// NVIDIA RIVA TNT to GeForce4 (NV04-NV2x) driver internals
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "core/vec.h"
#include "drivers/common/mode.h"
#include "drivers/common/tnl.h"
#include "drivers/fb_drv.h"
#include "drivers/nv-riva/mmio.h"
#include "drivers/nv-riva/riva_regs.h"

namespace fb::vga { struct Io; }
namespace fb::modes { struct EdidInfo; }

namespace fb::riva {

namespace pipe = gpu::pipe;
using abi::PipeFmt;

// A buffer that may get a tile region on its first use, or has one (region >= 0)
struct TiledRange {
    uint32_t off, bytes;
    int region;
    uint32_t tag = 0, tags = 0; // NV2x depth buffers: the tags of Z compression
};

struct RivaDev {
    FbDev base;
    abi::IoRing* ring = nullptr;
    uintptr_t regs = 0;    // BAR0
    uint32_t chipset = 0;  // 0x03, 0x04, 0x05, 0x10 .. 0x2f
    uint32_t vram = 0;     // bytes
    uint32_t crystal = 0;  // kHz
    uint32_t push_off = 0; // push buffer in video memory, below the instance memory
    uint32_t scratch_off = 0; // texture levels the 3D engine finds 128 byte aligned there
    uint32_t cursor_off = 0;  // 64x64 ARGB, unused; the usable memory ends here
    uint32_t bar1 = 0;     // bytes of the framebuffer aperture
    uint32_t hierz_off = 0; // NV25 and later: the hierarchical depth buffer of the driver
    bool has_3d = false;   // the DX6 triangle classes (NV04, NV05), celsius (NV1x) or kelvin (NV2x)
    // Push buffer state as the X driver keeps it, in words
    uint32_t put = 0, cur = 0, free = 0;
    bool dead = false;     // the engine locked up and did not recover
    uint32_t scan_off = 0;
    nv04::State2d s2d;     // what the 2D objects were last sent
    gpu::Vec<uint8_t> edid;
    gpu::Vec<TiledRange> tiled; // buffers used since they were allocated
    uint32_t tile_used = 0;     // regions, a bit each
    uint64_t tile_regions = 0;
    uint64_t transformed = 0, lit_vertices = 0, host_vertices = 0;
    uint64_t kicks = 0, words = 0, triangles = 0, fills = 0, blits = 0, lockups = 0, clears_3d = 0;
};

extern RivaDev g_riva;

inline RivaDev* dev_of(FbDev* self) { return reinterpret_cast<RivaDev*>(self); }
inline uint32_t rd(const RivaDev* d, uint32_t off) { return r32(d->regs, off); }
inline void wr(RivaDev* d, uint32_t off, uint32_t v) { w32(d->regs, off, v); }
inline uint32_t riva_pll_khz(uint32_t pll, uint32_t crystal) {
    const uint32_t m = pll & 0xffu, n = pll >> 8 & 0xffu, p = pll >> 16 & 0x0fu;
    return m ? (n * crystal / m) >> p : 0;
}

inline bool is_nv10(const RivaDev* d) { return d->chipset >= 0x10; }
inline bool is_kelvin(const RivaDev* d) { return d->chipset >= 0x20; }
inline bool is_celsius(const RivaDev* d) { return d->chipset >= 0x10 && d->chipset < 0x20; }
// The 3D class of NV1x and NV2x as nouveau has them (nvkm/engine/gr nv10.c:1212, nv15.c:50, nv17.c:50, nv20.c, nv25.c)
inline uint32_t tcl_class(const RivaDev* d) {
    return d->chipset >= 0x25 ? 0x0597 : d->chipset >= 0x20 ? 0x0097 : d->chipset >= 0x17 && d->chipset != 0x1a ? 0x0099 : d->chipset >= 0x11 ? 0x0096 : 0x0056;
}
inline uint32_t cls_surf2d(const RivaDev* d) { return is_nv10(d) ? kClsSurf2d10 : kClsSurf2d04; }
void sleep_ms(RivaDev* d, uint32_t ms);
uint64_t now_us(RivaDev* d);
void lockup(RivaDev* d, const char* where);

// Channel 0 of the push buffer for nv04_chan.h (driver.cc)
uint32_t ring_get(RivaDev* d);
void ring_put(RivaDev* d, uint32_t words);
void ring_word(RivaDev* d, uint32_t v);
uint32_t ring_words(const RivaDev* d);
void init_channel(RivaDev* d);
void init_card(RivaDev* d, uint32_t tnt1_bus);
bool engine_idle(RivaDev* d);
void riva_flush(FbDev* self);
void riva_wait_idle(FbDev* self);
void riva_hw_status(FbDev* self, gpu::Vec<char>& out);
void vram_bytes(RivaDev* d, uint32_t at, uint8_t* data, uint32_t n, bool write);
uint32_t vram_usable(const RivaDev* d);

// Display (riva_display.cc)
bool riva_hw_set_mode(FbDev* self, uint32_t width, uint32_t height, uint32_t depth);
bool riva_hw_set_scanout(FbDev* self, uint32_t vram_off, bool vsync);
uint32_t vpll_calc(uint32_t khz, uint32_t crystal, uint32_t& pll);
bool riva_display_init(RivaDev* d);
vga::Io vga_of(RivaDev* d);
void unlock(const RivaDev* d, const vga::Io& io, bool on);
void read_edid(RivaDev* d);
const modes::EdidInfo& riva_edid();

// 2D: nv04_chan.h on the objects of init_objects
inline void init_2d(FbDev& b) { nv04::Hooks2d<RivaDev>::attach(b); }

// Tile regions (riva_tile.cc): row bytes of colour and depth buffers, their size, and the region on first use
uint32_t tile_pitch(const RivaDev* d, uint32_t row_bytes);
uint64_t tile_bytes(const RivaDev* d, uint32_t pitch, uint32_t height);
void tile_touch(RivaDev* d, uint64_t off, uint64_t bytes, uint32_t pitch, uint32_t zeta = 0); // zeta: kZetaZ16 or kZetaZ24s8
void tile_free(FbDev* self, uint64_t off, uint64_t bytes);
void init_tiles(RivaDev* d);

// 3D (riva_3d.cc): the hooks of NV04 to NV2x, clears of linear buffers by 2D fills and of swizzled ones by the
// triangles of the 3D class
void init_pipe(FbDev& b);
using ClearTris = bool (*)(RivaDev* d, const pipe::State& st, const pipe::Clear& clr, bool color, bool depth, bool stencil);
bool riva_clear(FbDev* self, pipe::State& st, const pipe::Clear& clr, ClearTris tris);
void clear_state(const pipe::State& st, const pipe::Clear& clr, bool color, bool depth, bool stencil, pipe::State& s, pipe::Fixed& f, float* data,
                 tnl::Batch& b);

// Celsius 3D of NV1x (riva_celsius.cc): PGRAPH and the transform pipe of channel 0, the 3D state of the channel, the hooks
void celsius_pgraph(RivaDev* d);
void celsius_channel(RivaDev* d);
void celsius_pipe(FbDev& b);

// Kelvin 3D of NV2x (riva_kelvin.cc): PGRAPH with the context of channel 0, the 3D state of the channel, the hooks
void kelvin_pgraph(RivaDev* d);
void kelvin_channel(RivaDev* d);
void kelvin_pipe(FbDev& b);
bool kelvin_rect_copy(RivaDev* d, const pipe::Surface& ds, const pipe::Rect& dr, const pipe::Surface& ss, const pipe::Rect& sr, bool mirror_y);
uint32_t kelvin_hierz_bytes(const RivaDev* d);

// The register combiner words the draw path emits for the environment of the units, into methods[method / 4]
void nv04_combiner_methods(const FbDev* dev, const pipe::Fixed& f, uint32_t units, uint32_t* methods);
namespace celsius {
void combiner_methods(const FbDev* dev, const pipe::Fixed& f, uint32_t units, uint32_t* methods);
}
namespace kelvin {
void combiner_methods(const FbDev* dev, const pipe::Fixed& f, uint32_t units, uint32_t* methods);
}

} // namespace fb::riva
