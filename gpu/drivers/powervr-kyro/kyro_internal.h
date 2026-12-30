// STMicro KYRO / KYRO II driver internals: the device, its reserved video memory, display and render state
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "core/algo_bit.h"
#include "core/vec.h"
#include "drivers/common/mode.h"
#include "drivers/fb_drv.h"
#include "drivers/powervr-kyro/kyro_regs.h"
#include "drivers/powervr-kyro/kyro_state.h"
#include "drivers/powervr-kyro/mmio.h"

namespace fb::kyro {

// The DAC as one of its outputs drives it
enum class Output : uint8_t { kCrt, kDvi };

struct DisplayState {
    modes::ModeTiming mode;
    uint32_t depth = 0, pll = 0, pll_khz = 0;
    uint32_t sync = 0;  // 0x147C of the mode: polarity and VTG enable
    uint32_t dpms = 0;  // 0 on, 1 standby, 2 suspend, 3 off
    uint32_t scan_off = 0;
    Output out = Output::kCrt;
    bool lcd = false; // the encoder drives the panel
};

struct I2cBus {
    struct KyroDev* d = nullptr;
    uint32_t port = 0;
    i2c::BitBang bb;
};

struct CursorState {
    uint8_t image[kCursorSize * kCursorSize]{}; // the shape as the DAC takes it, before a shift off the top or left
    uint32_t hot_x = 0, hot_y = 0;
    uint32_t slot = 0;           // slot the DAC fetches
    int32_t shift_x = -1, shift_y = -1; // shift of the shape in that slot
    bool loaded = false, on = false;
};

// The colour rows a scene renders into
struct Target {
    uint64_t vram = 0;
    uint32_t pitch = 0, width = 0, height = 0;
    abi::PipeFmt fmt = abi::PipeFmt::kNone;
    bool valid() const { return fmt != abi::PipeFmt::kNone; }
    bool same(const Target& o) const { return vram == o.vram && pitch == o.pitch && width == o.width && height == o.height && fmt == o.fmt; }
};
// D28S4 depth and stencil of a scene: rows of the target's tile count times 32 words (§20.2)
struct ZsTarget {
    uint64_t vram = 0;
    uint32_t width = 0, height = 0;
    abi::PipeFmt fmt = abi::PipeFmt::kNone;
    bool valid() const { return fmt != abi::PipeFmt::kNone; }
};

// Triangles of one state: a chain scene of the merged ISP scene, its textures by VRAM address
struct SceneItem {
    drm_kyro_chain_scene scene{};
    uint32_t first = 0;
    uint32_t tex[2] = {};
    uint32_t tex_format[2] = {}, tex_w[2] = {}, tex_h[2] = {}; // of the stages, for the scene's texture table
    uint32_t cursor = 0;         // the state block of its last records
};

// The open ISP scene: everything drawn into the target since its last render
struct Scene {
    Target target;
    ZsTarget zs;
    gpu::Vec<drm_kyro_triangle_state> tris;
    gpu::Vec<drm_kyro_triangle_uv> uv; // the second stage's coordinates of each triangle
    gpu::Vec<drm_kyro_triangle_specular> spec;
    gpu::Vec<SceneItem> items;
    gpu::Vec<drm_kyro_chain_texture> table; // two per item
    gpu::Vec<kyro_merge_item> merge;
    gpu::Vec<uint32_t> lists;   // list entries of each tile so far, at most as many as the build makes
    gpu::Vec<uint32_t> scratch; // KYRO_MERGE_SCRATCH words per tile for the build
    gpu::Vec<uint32_t> build;   // region array and parameter block before the upload
    uint32_t cols = 0, rows = 0;
    uint64_t list_dw = 0;   // parameter DWORDs of the tile lists
    uint32_t cursor = KYRO_MERGE_STATE_DWORD; // bound of the object DWORDs
    bool clear = false;     // the background clears the colour to clear_argb
    uint32_t clear_argb = 0;
    bool zclear = false;    // the depth / stencil clear is to be written
    uint32_t zclear_depth = 0, zclear_stencil = 0;
    bool ds = false;        // an item tests or writes depth or stencil
    bool empty() const { return items.empty(); }
};

struct RenderStats {
    uint64_t scenes = 0, input = 0, tris = 0, items = 0, full = 0, waits = 0, timeouts = 0, upload_kib = 0, clipped = 0;
};

// PMX2 firmware (kyro_ucode.cc): from kUcodeBase to 16 MiB, its rings, status and the BG3D render packet state
constexpr uint32_t kUcodeBase = 0x00f80000u, kUcFiles = 4;
struct UcSymbol {
    uint32_t module, name, value; // module and name: offsets into Ucode::names; value: device address or register
};
struct UcFile {
    const uint8_t* data = nullptr;
    size_t size = 0;
};
struct Ucode {
    bool on = false;                // BG3D renders the scenes
    bool d2_on = false;             // pbPMX22DCode (pmx22dpc) loaded on T0 for 2D CCB fills/blits
    uint32_t fb_phys = 0, reg_phys = 0; // bus addresses of BAR0 and BAR1
    struct Heap {
        uint32_t next, end;
    } heap[3] = {};
    uint8_t used[2][32] = {}, tshared[2][2][32] = {};
    uint32_t free[2] = {}, tcount[2][2] = {};
    gpu::Vec<UcSymbol> symbols, regs;
    gpu::Vec<char> names;
    uint32_t t0_entry = 0, rt3d_api[4] = {}, bg3d_api[20] = {}, d2_api[15] = {};
    uint32_t render_regs[30] = {}, fog_table[128] = {}, render_mapping[4] = {};
    uint32_t comif[3] = {}, ring_dev[2] = {}, ctl_dev[2] = {}, ring_write[2] = {};
    uint32_t ta_status_dev = 0, vbuffer_dev = 0, pb_ring_dev = 0, pb_list_dev = 0, event_mask = 0;
    uint32_t d2_fence_dev = 0, d2_fence_seq = 0;
    uint64_t d2_fills = 0, d2_blits = 0;
};

struct KyroDev {
    FbDev base;
    abi::IoRing* ring = nullptr;
    uint32_t bdf = 0;
    uintptr_t regs = 0;
    uint8_t rev = 0;
    uint16_t subsys = 0, subsys_vendor = 0; // the device id selects the SDRAM configuration
    uint32_t vram = 0;      // detected bytes
    uint32_t reserved = 0;  // driver memory at the top: cursor slots, scene, firmware
    uint32_t cursor_off = 0;
    bool core_175 = false;  // core and memory at 175 MHz
    // Display
    DisplayState disp;
    I2cBus ddc, enc;
    bool ch7009 = false; // the encoder answered on the 0x064 bus
    gpu::Vec<uint8_t> edid;
    modes::EdidInfo edid_info;
    CursorState cursor;
    // Rendering: region array and parameter block below the cursor slots
    uint32_t scene_off = 0, pb_dwords = 0;
    Scene scene;
    bool running = false; // a render was started and not waited for
    bool dead = false;    // a render did not finish
    uint32_t reset_bits = 0;
    RenderStats rstats;
    Ucode uc;
    // Counters
    uint64_t modesets = 0, flips = 0;
};

extern KyroDev g_kyro;
inline KyroDev* dev_of(FbDev* self) { return reinterpret_cast<KyroDev*>(self); }

inline uint32_t rd(const KyroDev* d, uint32_t off) { return r32(d->regs, off); }
inline void wr(KyroDev* d, uint32_t off, uint32_t v) { w32(d->regs, off, v); }

// driver.cc
bool core_init(KyroDev* d);
uint32_t vram_detect(KyroDev* d, uint32_t mapped);
bool attach(KyroDev* d);

// kyro_display.cc
struct PllWord {
    uint32_t word = 0, hz = 0;
};
bool pll_search(uint32_t hz, PllWord& out);
uint32_t vtg_h0(const modes::ModeTiming& m), vtg_h1(const modes::ModeTiming& m), vtg_h2(const modes::ModeTiming& m);
uint32_t vtg_v0(const modes::ModeTiming& m), vtg_v1(const modes::ModeTiming& m), vtg_v2(const modes::ModeTiming& m);
bool mode_fits(const KyroDev* d, const modes::ModeTiming& m, uint32_t depth);
bool kyro_hw_set_mode(FbDev* self, uint32_t width, uint32_t height, uint32_t depth);
bool kyro_hw_set_scanout(FbDev* self, uint32_t vram_off, bool vsync);
bool kyro_cursor_set(FbDev* self, const uint32_t* argb, uint32_t hot_x, uint32_t hot_y);
bool kyro_cursor_move(FbDev* self, int32_t x, int32_t y, bool visible);
void set_dpms(KyroDev* d, uint32_t state);
bool display_init(KyroDev* d);
bool ch7009_write(KyroDev* d, uint8_t reg, uint8_t v);
bool ch7009_read(KyroDev* d, uint8_t reg, uint8_t& v);

// kyro_render.cc
constexpr uint32_t kBlock = 1024;      // largest side of the texture a background loads the target through
constexpr uint32_t kMaxRender = 2016;  // 63 tiles across, as the region array's six bits of x hold them
uint32_t scene_bytes(uint32_t vram);
void scene_reset(KyroDev* d);
bool scene_target(KyroDev* d, const Target& t, const ZsTarget& zs);
bool scene_room(KyroDev* d, const drm_kyro_chain_scene& s, bool open, uint32_t span_tiles);
bool scene_open_item(KyroDev* d, const SceneItem& it);
bool scene_add_tri(KyroDev* d, const drm_kyro_triangle_state& t, const drm_kyro_triangle_uv& uv, const drm_kyro_triangle_specular& sp);
bool render_scene(KyroDev* d, bool wait);
bool render_wait(KyroDev* d);
uint32_t pack_mode(abi::PipeFmt f);
void zs_fill(KyroDev* d, const ZsTarget& z, uint32_t word);

// kyro_ucode.cc
int ucode_operands(uint32_t word, int* shift, int* bank);
bool ucode_start(KyroDev* d, const UcFile* files, const char*& why);
bool ucode_start_with_2d(KyroDev* d, const UcFile* files, const UcFile* vsync, const UcFile* d2, const char*& why);
bool ucode_load(KyroDev* d, const char*& why);
void ucode_stop(KyroDev* d);
bool ucode_capture(KyroDev* d, uint32_t reg, uint32_t value);
bool ucode_render_submit(KyroDev* d);
bool ucode_render_wait(KyroDev* d);
bool kyro_hw_fill_area(FbDev* self, const Area& dst, uint32_t w, uint32_t h, uint32_t bytes, uint32_t pixel);
bool kyro_hw_copy_area(FbDev* self, const Area& dst, const Area& src, uint32_t w, uint32_t h, uint32_t bytes);
bool kyro_hw_fill_rect(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                       uint32_t x, uint32_t y, uint32_t w, uint32_t h, uint32_t rgb);
bool kyro_hw_blit_2d(FbDev* self, uint32_t dst_vram_off, uint32_t src_vram_off, uint32_t pitch_px,
                     uint32_t dx, uint32_t dy, uint32_t sx, uint32_t sy, uint32_t w, uint32_t h);

// kyro_3d.cc
uint32_t zs_pitch(uint32_t width);
uint32_t zs_rows(uint32_t height);
// The texture environments of the units in use as combiners of the stages; false: a note names what is missing
bool env_combiners(const gpu::pipe::Fixed& f, const uint32_t* unit, uint32_t stages, drm_kyro_combiner* out, uint32_t& constant,
                   const char*& why);
void init_pipe(KyroDev* d);

} // namespace fb::kyro
