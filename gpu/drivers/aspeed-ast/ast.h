// ASPEED AST2000-AST2600 internal driver state and declarations
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "drivers/aspeed-ast/ast_regs.h"
#include "drivers/aspeed-ast/mmio.h"
#include "drivers/common/mode.h"
#include "drivers/common/vga_io.h"
#include "drivers/fb_drv.h"
#include "core/algo_bit.h"

namespace fb::ast {

enum class Chip : uint8_t {
    kAst2000 = 0, // Gen 1
    kAst1100,     // Gen 2
    kAst2100,     // Gen 2
    kAst2150,     // Gen 3
    kAst2200,     // Gen 3
    kAst1300,     // Gen 4
    kAst2300,     // Gen 4
    kAst1400,     // Gen 5
    kAst2400,     // Gen 5
    kAst2500,     // Gen 6
    kAst2510,     // Gen 6
    kAst2600,     // Gen 7
};

enum class TxChip : uint8_t {
    kVga = 0,
    kSil164,
    kDp501,
    kAstDp,
};

struct Quirks {
    uint8_t mem_req_low = 0x30u;
    uint8_t mem_req_high = 0x40u;
    bool hsync_precatch = false;
    bool hsync_add4 = false;
    bool dclk_2500 = false;
};

struct DclkParams {
    uint8_t param1 = 0; // CRC0
    uint8_t param2 = 0; // CRC1
    uint8_t param3 = 0; // CRBB encoding
};

struct AstDev {
    FbDev base{};
    abi::IoRing* ring = nullptr;
    uintptr_t mmio = 0;
    uintptr_t vram = 0;
    vga::Io io{};
    uint16_t device = 0;
    uint8_t rev = 0;
    Chip chip = Chip::kAst2400;
    uint8_t gen = 5;
    TxChip tx = TxChip::kVga;
    Quirks quirks{};
    bool use_p2a = false;
    bool support_widescreen = true;
    bool support_fullhd = true;
    bool support_wuxga = false;

    uint32_t vram_total = 0;   // Detected total VRAM in bytes
    uint32_t vram_usable = 0;  // Usable VRAM excluding top cursor reservation
    uint32_t cursor_off = 0;   // Byte offset in VRAM of 64x64 ARGB4444 + 32B signature
    bool cursor_ready = false;
    bool cursor_visible = false;
    uint32_t cursor_hot_x = 0;
    uint32_t cursor_hot_y = 0;
    int32_t cursor_x = 0;
    int32_t cursor_y = 0;

    modes::EdidInfo edid{};
    bool has_edid = false;

    // 2D engine state & counters
    bool eng2d_ready = false;
    bool cmdq_mode = false;
    uint32_t cmdq_off = 0;
    uint32_t cmdq_size = 0;
    uint32_t cmdq_wr = 0;
    uint64_t fills = 0;
    uint64_t copies = 0;
    uint64_t waits = 0;
};

inline AstDev* dev_of(FbDev* f) { return reinterpret_cast<AstDev*>(f); }
inline const AstDev* dev_of(const FbDev* f) { return reinterpret_cast<const AstDev*>(f); }

// Chip / P2A / timing helpers (ast_display.cc)
uint8_t chip_gen(Chip c);
const char* chip_name(Chip c);
const char* tx_name(TxChip t);
Quirks chip_quirks(Chip c);
bool ast_p2a_read32(AstDev* d, uint32_t ahb_addr, uint32_t& out);
void ast_unlock(AstDev* d);
void ast_detect_chip(AstDev* d);
uint32_t ast_detect_vram_size(AstDev* d, uint64_t bar0_map_size);
void ast_detect_tx_chip(AstDev* d);
bool ast_compute_dclk(bool is_2500_plus, uint32_t khz, DclkParams& out);
uint16_t ast_argb8888_to_argb4444(uint32_t px);
uint32_t ast_cursor_checksum(const uint16_t* argb4444, uint32_t w, uint32_t h);
bool ast_read_edid(AstDev* d);

bool ast_display_init(AstDev* d, uint32_t init_w, uint32_t init_h, uint32_t init_depth);
bool ast_hw_set_mode(FbDev* self, uint32_t width, uint32_t height, uint32_t depth);
void ast_hw_get_modes(FbDev* self, gpu::Vec<abi::DrmModeInfo>& out);
bool ast_hw_set_scanout(FbDev* self, uint32_t vram_off, bool vsync);
bool ast_hw_cursor_set(FbDev* self, const uint32_t* argb64x64, uint32_t hot_x, uint32_t hot_y);
bool ast_hw_cursor_move(FbDev* self, int32_t x, int32_t y, bool visible);

// 2D engine / CMDQ (ast_2d.cc)
void ast_2d_init(AstDev* d);
bool ast_2d_wait_idle(AstDev* d);
void ast_cmdq_encode_reg(uint32_t reg, uint32_t val, uint32_t out_pkt[2]);
bool ast_2d_fill(AstDev* d, uint32_t dst_off, uint32_t dst_pitch, uint32_t x, uint32_t y,
                 uint32_t w, uint32_t h, uint32_t cpp, uint32_t pixel);
bool ast_2d_copy(AstDev* d, uint32_t dst_off, uint32_t dst_pitch, uint32_t dx, uint32_t dy,
                 uint32_t src_off, uint32_t src_pitch, uint32_t sx, uint32_t sy,
                 uint32_t w, uint32_t h, uint32_t cpp);
void ast_hw_wait_idle(FbDev* self);
void ast_hw_flush(FbDev* self);

extern AstDev g_ast;

} // namespace fb::ast
