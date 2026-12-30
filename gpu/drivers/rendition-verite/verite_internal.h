// Rendition Verite driver internals
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "core/vec.h"
#include "drivers/common/mode.h"
#include "drivers/common/tnl.h"
#include "drivers/fb_drv.h"
#include "drivers/rendition-verite/mmio.h"
#include "drivers/rendition-verite/verite_regs.h"

namespace fb::verite {

namespace pipe = gpu::pipe;
using abi::PipeFmt;

constexpr uint32_t kDmaBufBytes = 64u * 1024u; // each of the two halves the command lists alternate in

struct VeriteDev {
    FbDev base;
    abi::IoRing* ring = nullptr;
    uintptr_t regs = 0;     // control registers (BAR2 + kRegBase)
    uintptr_t fifo_out = 0; // output FIFO pops
    uint16_t io_port = 0;   // I/O BAR, 0: none
    uint16_t device = 0;
    uint8_t revision = 0;
    bool has_3d = false; // V2x00 with the triangle engine and the GL microcode
    uint32_t uc_reserve = kUcReserve; // 0 on V1000 (no GL microcode reserve), kUcReserve on V2x00
    bool is_v1000() const { return device == kDevV1000; }
    volatile uint32_t* mem = nullptr; // all of local memory; base.pixels begins behind the microcode reserve
    uint32_t vram = 0;
    uint32_t aperture = 0; // MemEndian mode of CPU accesses, chosen per screen depth
    // Bus master command lists: the pair block, then two halves for the words
    uintptr_t dma_va = 0;
    uint32_t dma_pa = 0, half = 0;
    bool dma_running = false;
    gpu::Vec<uint32_t> words; // microcode words of the next list
    bool uc_running = false, dead = false;
    // Pixel engine registers as the microcode has them, for writes left out
    uint32_t pe[kPeRegs] = {};
    uint32_t pe_valid = 0, pe_valid_hi = 0;
    uint32_t uv_scale[2] = {}, prev_cmd = 0;
    bool uv_valid = false, uv_offset_zero = false;
    // Scanout
    uint32_t scan_off = 0;
    gpu::Vec<uint8_t> edid;
    // Counters
    uint64_t lists = 0, list_words = 0, state_skips = 0, triangles = 0, fills = 0, blits = 0, lockups = 0;
};

extern VeriteDev g_verite;

inline VeriteDev* dev_of(FbDev* self) { return reinterpret_cast<VeriteDev*>(self); }
inline uint8_t reg8(const VeriteDev* d, uint32_t r) { return d->regs ? r8(d->regs, r) : io_r8(d->io_port, r); }
inline uint16_t reg16(const VeriteDev* d, uint32_t r) { return d->regs ? r16(d->regs, r) : io_r16(d->io_port, r); }
inline uint32_t reg32(const VeriteDev* d, uint32_t r) { return d->regs ? r32(d->regs, r) : io_r32(d->io_port, r); }
inline void wreg8(const VeriteDev* d, uint32_t r, uint8_t v) {
    if (d->regs) w8(d->regs, r, v);
    else io_w8(d->io_port, r, v);
}
inline void wreg16(const VeriteDev* d, uint32_t r, uint16_t v) {
    if (d->regs) w16(d->regs, r, v);
    else io_w16(d->io_port, r, v);
}
inline void wreg32(const VeriteDev* d, uint32_t r, uint32_t v) {
    if (d->regs) w32(d->regs, r, v);
    else io_w32(d->io_port, r, v);
}
void sleep_ms(VeriteDev* d, uint32_t ms);
uint64_t now_us(VeriteDev* d);

// Engine word as the CPU sees it through the aperture in MemEndian mode m (all modes are involutions)
uint32_t aperture_word(uint32_t m, uint32_t v);
// MemEndian mode under which pixels of cpp bytes read as host values in memory order
uint32_t aperture_for(uint32_t cpp);
void set_aperture(VeriteDev* d, uint32_t m);

// RISC and microcode (driver.cc)
bool risc_hold(VeriteDev* d);
bool ucode_install(VeriteDev* d, const uint8_t* img, size_t len);
// Command words (driver.cc)
void cmd(VeriteDev* d, uint32_t w);
void cmd_words(VeriteDev* d, const uint32_t* w, uint32_t n);
void spr(VeriteDev* d, uint32_t reg, uint32_t v);
void uv_scale(VeriteDev* d, uint32_t u, uint32_t v);
void pe_forget(VeriteDev* d);
void list_kick(VeriteDev* d);
bool engine_idle(VeriteDev* d);
void verite_wait_idle(FbDev* self);
void verite_flush(FbDev* self);

// Display (verite_display.cc)
bool pll_value(uint32_t khz, uint32_t& value, uint32_t& out_khz);
bool v1000_pll_value(uint32_t khz, uint32_t& value, uint32_t& out_khz, bool& double_clock);
uint32_t screen_pitch(uint32_t row, bool v1000 = false);
bool verite_hw_set_mode(FbDev* self, uint32_t width, uint32_t height, uint32_t depth);
bool verite_hw_set_scanout(FbDev* self, uint32_t vram_off, bool vsync);
bool verite_display_init(VeriteDev* d);

// Local memory address of an offset gpu-srv uses
inline uint32_t local(uint64_t off) { return static_cast<uint32_t>(off) + kUcReserve; }
inline uint32_t local_addr(const VeriteDev* d, uint64_t off) { return static_cast<uint32_t>(off) + d->uc_reserve; }
// The CPU's word of local memory at addr: the microcode reserve, then gpu-srv's part
inline volatile uint32_t* word_at(VeriteDev* d, uint32_t addr) {
    return addr < kUcReserve ? d->mem + addr / 4 : d->base.pixels + (addr - kUcReserve) / 4;
}

// Drawing (verite_2d.cc, verite_3d.cc): fills and copies are pixel engine primitives, the Fill Engine locks up under scanout
struct Surf {
    uint32_t off, pitch, fmt, cpp; // fmt: DstFmt
};
uint32_t expand_pixel(uint32_t fmt, uint32_t px); // ARGB8888 the engine converts back to px
bool fill_rect(VeriteDev* d, const Surf& s, uint32_t x, uint32_t y, uint32_t w, uint32_t h, uint32_t argb, uint32_t pmask);
bool copy_rect(VeriteDev* d, const Surf& dst, uint32_t dx, uint32_t dy, const Surf& src, uint32_t sx, uint32_t sy, uint32_t w, uint32_t h);
// Linear surfaces as the CPU sees them: in engine order only for the pixel size of the aperture mode
inline bool native(const VeriteDev* d, uint32_t cpp) { return aperture_for(cpp) == d->aperture; }
uint32_t fmt_of_cpp(uint32_t cpp);
bool fill_cpu(VeriteDev* d, uint32_t addr, uint32_t pitch, uint32_t cpp, uint32_t x, uint32_t y, uint32_t w, uint32_t h, uint32_t px, uint32_t pmask);
bool copy_cpu(VeriteDev* d, uint32_t daddr, uint32_t dpitch, uint32_t dx, uint32_t dy, uint32_t saddr, uint32_t spitch, uint32_t sx,
              uint32_t sy, uint32_t w, uint32_t h, uint32_t cpp);
void init_2d(FbDev& b);
void init_pipe(FbDev& b);
bool verite_draw_tris(FbDev* self, const pipe::State& st, const tnl::Batch& b);

} // namespace fb::verite
