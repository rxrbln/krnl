// ASPEED AST2400/2500/2600 host test suite (ASan + UBSan)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/aspeed-ast/ast.h"
#include "drivers/aspeed-ast/test/emu.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <vector>

static ast_emu::AstEmu* g_emu = nullptr;

namespace fb::ast {
uint8_t r8(uintptr_t, uintptr_t off) { return g_emu->mmio_r8(off); }
uint32_t r32(uintptr_t, uintptr_t off) { return g_emu->mmio_r32(off); }
void w8(uintptr_t, uintptr_t off, uint8_t v) { g_emu->mmio_w8(off, v); }
void w32(uintptr_t, uintptr_t off, uint32_t v) { g_emu->mmio_w32(off, v); }
} // namespace fb::ast

// Host allocator & I2C clock stubs
namespace usr {
void* malloc(size_t n) { return ::malloc(n); }
void free(void* p) { ::free(p); }
} // namespace usr
namespace i2c {
uint64_t now_us() { static uint64_t t = 0; t += 10u; return t; }
void udelay(uint32_t) {}
} // namespace i2c

namespace {

int g_fails = 0;
int g_checks = 0;

void check(bool cond, const char* msg) {
    ++g_checks;
    if (!cond) {
        fprintf(stderr, "FAIL: %s\n", msg);
        ++g_fails;
    }
}

uint8_t host_vga_in(void*, uintptr_t addr) { return g_emu->mmio_r8(addr); }
void host_vga_out(void*, uintptr_t addr, uint8_t v) { g_emu->mmio_w8(addr, v); }

void make_edid_1280x1024(uint8_t edid[128]) {
    memset(edid, 0, 128);
    edid[0] = 0x00; edid[1] = 0xFF; edid[2] = 0xFF; edid[3] = 0xFF;
    edid[4] = 0xFF; edid[5] = 0xFF; edid[6] = 0xFF; edid[7] = 0x00;
    edid[18] = 1; edid[19] = 3; // EDID 1.3
    // DTD #1: 1280x1024@60Hz (108.00 MHz -> 10800 in 10kHz units)
    const uint16_t pclk = 10800u;
    edid[54] = static_cast<uint8_t>(pclk & 0xFFu);
    edid[55] = static_cast<uint8_t>(pclk >> 8);
    const uint16_t ha = 1280u, hb = 408u; // htotal 1688
    edid[56] = static_cast<uint8_t>(ha & 0xFFu);
    edid[57] = static_cast<uint8_t>(hb & 0xFFu);
    edid[58] = static_cast<uint8_t>(((ha >> 4) & 0xF0u) | ((hb >> 8) & 0x0Fu));
    const uint16_t va = 1024u, vb = 42u; // vtotal 1066
    edid[59] = static_cast<uint8_t>(va & 0xFFu);
    edid[60] = static_cast<uint8_t>(vb & 0xFFu);
    edid[61] = static_cast<uint8_t>(((va >> 4) & 0xF0u) | ((vb >> 8) & 0x0Fu));
    // HSO=48, HSPW=112, VSO=1, VSPW=3
    edid[62] = 48u;
    edid[63] = 112u;
    edid[64] = (1u << 4) | 3u;
    edid[65] = 0u;
    edid[71] = 0x1Eu; // digital separate +H +V
    uint8_t sum = 0;
    for (int i = 0; i < 127; ++i) sum = static_cast<uint8_t>(sum + edid[i]);
    edid[127] = static_cast<uint8_t>(0u - sum);
}

void setup_dev(fb::ast::AstDev& d, ast_emu::AstEmu& emu, uint16_t dev_id, uint8_t rev) {
    g_emu = &emu;
    d = fb::ast::AstDev{};
    d.mmio = 0x100000u;
    d.vram = reinterpret_cast<uintptr_t>(emu.vram.data());
    d.device = dev_id;
    d.rev = rev;
    d.io.ctx = &d;
    d.io.base = fb::ast::kIoMmVga3c0;
    d.io.in = host_vga_in;
    d.io.out = host_vga_out;
    d.base.name = "aspeed-ast";
    d.base.hw_present = true;
    d.base.pixels = reinterpret_cast<volatile uint32_t*>(emu.vram.data());
    d.base.depths = fb::kDepth8 | fb::kDepth15 | fb::kDepth16 | fb::kDepth32;
    d.base.hw_set_mode = fb::ast::ast_hw_set_mode;
    d.base.hw_get_modes = fb::ast::ast_hw_get_modes;
    d.base.hw_set_scanout = fb::ast::ast_hw_set_scanout;
}

void test_unlock_chip_vram_tx() {
    using namespace fb::ast;

    // Test extended CRTC protection before unlock
    {
        ast_emu::AstEmu emu(16u << 20);
        AstDev d;
        setup_dev(d, emu, abi::kPciDevAspeedAst2000, 0x30u);
        d.io.cr(kCrIoCtrl, 0x55u);
        check(emu.cr[kCrIoCtrl] == 0x00u, "AST: extended CRTC blocked before CR80=0xA8");
        ast_unlock(&d);
        check(emu.cr[kCrKey] == 0xA8u, "AST: CR80 unlocked to 0xA8");
        check((emu.cr[kCrIoCtrl] & kCrA1MmioEn) != 0u, "AST: CRA1 MMIO enabled");
    }

    // Chip generation detection across AST2000..AST2600
    struct Case { uint8_t rev; uint32_t scu07c; Chip expect; uint8_t gen; };
    constexpr Case kCases[] = {
        {0x00u, 0x0000u, Chip::kAst2000, 1u},
        {0x10u, 0x0300u, Chip::kAst2100, 2u},
        {0x10u, 0x0200u, Chip::kAst1100, 2u},
        {0x10u, 0x0100u, Chip::kAst2200, 3u},
        {0x20u, 0x0100u, Chip::kAst2300, 4u},
        {0x30u, 0x0000u, Chip::kAst2400, 5u},
        {0x30u, 0x0100u, Chip::kAst1400, 5u},
        {0x40u, 0x0000u, Chip::kAst2500, 6u},
        {0x40u, 0x0100u, Chip::kAst2510, 6u},
        {0x50u, 0x0000u, Chip::kAst2600, 7u},
    };
    for (const auto& c : kCases) {
        ast_emu::AstEmu emu(8u << 20);
        emu.scu07c = c.scu07c;
        AstDev d;
        setup_dev(d, emu, abi::kPciDevAspeedAst2000, c.rev);
        ast_unlock(&d);
        ast_detect_chip(&d);
        check(d.chip == c.expect && d.gen == c.gen, "AST: chip generation detection");
    }

    // VRAM size detection (CRAA - CR99, clamped to BAR0)
    {
        ast_emu::AstEmu emu(16u << 20);
        emu.cr[kCrVramSize] = 0x01u; // 16M
        emu.cr[kCrVramRsrv] = 0x02u; // -2M reserved = 14M
        AstDev d;
        setup_dev(d, emu, abi::kPciDevAspeedAst2000, 0x40u);
        ast_unlock(&d);
        const uint32_t sz = ast_detect_vram_size(&d, 16u << 20);
        check(sz == (14u << 20), "AST: VRAM size 16M - 2M reserved = 14M");
        const uint32_t clamped = ast_detect_vram_size(&d, 8u << 20);
        check(clamped == (8u << 20), "AST: VRAM size clamped to BAR0");
    }

    // TX detection: VGA, SIL164, DP501, ASTDP
    {
        ast_emu::AstEmu emu(8u << 20);
        AstDev d;
        setup_dev(d, emu, abi::kPciDevAspeedAst2000, 0x50u);
        ast_unlock(&d);
        ast_detect_chip(&d);

        emu.cr[kCrSocScratch1] = kCrD1TxNone;
        ast_detect_tx_chip(&d);
        check(d.tx == TxChip::kVga, "AST: TX VGA");

        emu.cr[kCrSocScratch1] = kCrD1TxSil164;
        ast_detect_tx_chip(&d);
        check(d.tx == TxChip::kSil164, "AST: TX SIL164");

        emu.cr[kCrSocScratch1] = kCrD1TxDp501;
        ast_detect_tx_chip(&d);
        check(d.tx == TxChip::kDp501, "AST: TX DP501");

        emu.cr[kCrSocScratch1] = kCrD1TxAstDp;
        ast_detect_tx_chip(&d);
        check(d.tx == TxChip::kAstDp, "AST: TX ASTDP");
    }
}

void test_edid_and_modeset() {
    using namespace fb::ast;

    // Test DDC I2C EDID on CRB7 (AST2500 + VGA)
    {
        ast_emu::AstEmu emu(16u << 20);
        emu.cr[kCrVramSize] = 0x01u; // 16M
        make_edid_1280x1024(emu.ddc.edid);
        emu.ddc.present = true;

        AstDev d;
        setup_dev(d, emu, abi::kPciDevAspeedAst2000, 0x40u);
        ast_unlock(&d);
        ast_detect_chip(&d);
        d.vram_total = ast_detect_vram_size(&d, emu.vram.size());
        ast_detect_tx_chip(&d);
        ast_2d_init(&d);
        check(ast_display_init(&d, 0, 0, 32u), "AST2500: display_init with DDC EDID");
        check(d.has_edid, "AST2500: DDC I2C CRB7 EDID read succeeded");
        check(d.base.width == 1280u && d.base.height == 1024u && d.base.bpp == 32u,
              "AST2500: preferred EDID mode 1280x1024x32 selected");

        // Verify modes list
        gpu::Vec<abi::DrmModeInfo> modes;
        d.base.hw_get_modes(&d.base, modes);
        check(modes.size() >= 4u, "AST2500: hw_get_modes returns multiple modes");

        // Verify modeset across depths (8, 15, 16, 32) and 1920x1080
        check(d.base.hw_set_mode(&d.base, 1920u, 1080u, 32u), "AST2500: set 1920x1080x32");
        check((emu.cr[kCrColorMode] & kCrA3Bpp32) != 0u, "AST2500: CRA3 32bpp");
        check(emu.cr[kCrDclk1] == 0x1Fu && emu.cr[kCrDclk2] == 0x45u, "AST2500: DPLL 148.5 MHz");
        check(d.base.hw_set_mode(&d.base, 800u, 600u, 16u), "AST2500: set 800x600x16");
        check((emu.cr[kCrColorMode] & kCrA3Bpp16) != 0u, "AST2500: CRA3 16bpp");
        check(d.base.hw_set_mode(&d.base, 640u, 480u, 15u), "AST2500: set 640x480x15");
        check((emu.cr[kCrColorMode] & kCrA3Bpp15) != 0u, "AST2500: CRA3 15bpp");
        check(d.base.hw_set_mode(&d.base, 640u, 480u, 8u), "AST2500: set 640x480x8");
        check((emu.cr[kCrColorMode] & kCrA3Bpp8) != 0u, "AST2500: CRA3 8bpp");

        // Verify scanout start address (CR0D / CR0C / CRAF)
        check(d.base.hw_set_scanout(&d.base, 0x00123400u, true), "AST2500: hw_set_scanout");
        const uint32_t addr = 0x00123400u >> 2;
        check(emu.cr[0x0Du] == (addr & 0xFFu) &&
              emu.cr[0x0Cu] == ((addr >> 8) & 0xFFu) &&
              emu.cr[kCrStartHi] == ((addr >> 16) & 0xFFu),
              "AST2500: CR0C/CR0D/CRAF scanout address matches");
    }

    // Test AST2600 + ASTDP EDID mailbox + mode index programming
    {
        ast_emu::AstEmu emu(16u << 20);
        emu.cr[kCrVramSize] = 0x01u;
        emu.cr[kCrSocScratch1] = kCrD1TxAstDp | kCrD1McuExecuting;
        emu.cr[kCrDpHpdStat] = kCrDfHpd;
        emu.cr[kCrDpLinkStat] = kCrDcLinkSuccess;
        make_edid_1280x1024(emu.astdp_edid);

        AstDev d;
        setup_dev(d, emu, abi::kPciDevAspeedAst2000, 0x50u);
        ast_unlock(&d);
        ast_detect_chip(&d);
        d.vram_total = ast_detect_vram_size(&d, emu.vram.size());
        ast_detect_tx_chip(&d);
        ast_2d_init(&d);
        check(ast_display_init(&d, 0, 0, 32u), "AST2600: display_init with ASTDP");
        check(d.tx == TxChip::kAstDp && d.has_edid, "AST2600: ASTDP EDID read succeeded");
        check(emu.cr[kCrDpModeIdx] == 0x0Du, "AST2600: ASTDP mode index 1280x1024 (0x0D)");
        check((emu.cr[kCrDpCtrl] & kCrE3VideoEn) != 0u, "AST2600: ASTDP video enabled");
        check(d.base.hw_set_mode(&d.base, 1920u, 1080u, 32u), "AST2600: set 1920x1080x32");
        check((emu.cr[kCrHsyncAdd4] & 0x02u) != 0u, "AST2600: CRFC HSync +4 quirk set for 1080p");
    }

    // Verify DPLL difference between AST2400 and AST2500 on 119 MHz
    {
        DclkParams p24{}, p25{};
        check(ast_compute_dclk(false, 119000u, p24) && ast_compute_dclk(true, 119000u, p25),
              "AST: DCLK 119 MHz computed");
        check(p24.param1 == 0x77u && p25.param1 == 0x58u, "AST: AST2400 vs AST2500 DPLL tables distinct");
        DclkParams p_dyn{};
        check(ast_compute_dclk(true, 130000u, p_dyn) && (p_dyn.param3 & 0x80u) != 0u,
              "AST: dynamic PLL fallback for non-table clock");
    }
}

void test_2d_fills_and_overlapping_copies() {
    using namespace fb::ast;

    ast_emu::AstEmu emu(8u << 20);
    AstDev d;
    setup_dev(d, emu, abi::kPciDevAspeedAst2000, 0x40u);
    ast_unlock(&d);
    ast_detect_chip(&d);
    d.vram_total = ast_detect_vram_size(&d, emu.vram.size());
    ast_2d_init(&d);
    check(ast_display_init(&d, 320u, 240u, 32u), "AST 2D: init 320x240x32");

    // Verify CMDQ packet encoding
    uint32_t pkt[2]{};
    ast_cmdq_encode_reg(k2dFg, 0x11223344u, pkt);
    check(pkt[0] == (kCmdqPktSingleHdr | (0x1Cu << 16)) && pkt[1] == 0x11223344u,
          "AST 2D: CMDQ single-register packet encoding");

    const uint32_t W = 320u, H = 240u, pitch = W * 4u;
    std::vector<uint8_t> ref(H * pitch, 0u);

    auto ref_fill = [&](uint32_t x, uint32_t y, uint32_t w, uint32_t h, uint32_t color) {
        for (uint32_t j = 0; j < h; ++j)
            for (uint32_t i = 0; i < w; ++i)
                memcpy(ref.data() + (y + j) * pitch + (x + i) * 4u, &color, 4u);
    };
    auto ref_copy = [&](uint32_t dx, uint32_t dy, uint32_t sx, uint32_t sy, uint32_t w, uint32_t h) {
        std::vector<uint8_t> tmp(w * h * 4u);
        for (uint32_t j = 0; j < h; ++j)
            memcpy(tmp.data() + j * w * 4u, ref.data() + (sy + j) * pitch + sx * 4u, w * 4u);
        for (uint32_t j = 0; j < h; ++j)
            memcpy(ref.data() + (dy + j) * pitch + dx * 4u, tmp.data() + j * w * 4u, w * 4u);
    };

    // 1. Solid fills via hw_fill_rect and hw_fill_area
    check(d.base.hw_fill_rect(&d.base, 0, W, 0, 0, W, H, 0x00102030u), "AST 2D: full fill");
    ref_fill(0, 0, W, H, 0x00102030u);
    for (uint32_t k = 0; k < 16u; ++k) {
        const uint32_t x = 10u + k * 7u, y = 12u + k * 5u, color = 0xFF000000u | (k * 0x011107u);
        check(d.base.hw_fill_rect(&d.base, 0, W, x, y, 24u, 18u, color), "AST 2D: subrect fill");
        ref_fill(x, y, 24u, 18u, color);
    }
    check(memcmp(emu.vram.data(), ref.data(), ref.size()) == 0, "AST 2D: 32bpp fills match reference");

    // 2. Non-overlapping & all 8 overlapping copy directions!
    struct CopyCase { uint32_t dx, dy, sx, sy, w, h; const char* name; };
    constexpr CopyCase kCopies[] = {
        {180u, 120u, 20u, 20u, 60u, 50u, "non-overlapping"},
        {30u,  20u,  20u, 20u, 64u, 48u, "overlap right (+X)"},
        {16u,  20u,  26u, 20u, 64u, 48u, "overlap left (-X)"},
        {20u,  32u,  20u, 20u, 64u, 48u, "overlap down (+Y)"},
        {20u,  14u,  20u, 24u, 64u, 48u, "overlap up (-Y)"},
        {35u,  33u,  20u, 20u, 64u, 48u, "overlap down-right (+X,+Y)"},
        {12u,  33u,  24u, 20u, 64u, 48u, "overlap down-left (-X,+Y)"},
        {35u,  12u,  20u, 24u, 64u, 48u, "overlap up-right (+X,-Y)"},
        {12u,  12u,  24u, 24u, 64u, 48u, "overlap up-left (-X,-Y)"},
    };
    for (const auto& c : kCopies) {
        check(d.base.hw_blit_2d(&d.base, 0, 0, W, c.dx, c.dy, c.sx, c.sy, c.w, c.h), c.name);
        ref_copy(c.dx, c.dy, c.sx, c.sy, c.w, c.h);
        check(memcmp(emu.vram.data(), ref.data(), ref.size()) == 0, c.name);
    }

    // 3. hw_fill_area & hw_copy_area at 16bpp on offscreen surface
    const uint32_t off = 512u << 10;
    const uint32_t p16 = 256u * 2u;
    fb::Area a16{off, p16, 16u, 8u};
    check(d.base.hw_fill_area(&d.base, a16, 32u, 24u, 2u, 0xF81Fu), "AST 2D: 16bpp fill_area");
    fb::Area b16{off, p16, 24u, 12u};
    check(d.base.hw_copy_area(&d.base, b16, a16, 32u, 24u, 2u), "AST 2D: 16bpp overlapping copy_area");
    uint16_t px = 0;
    memcpy(&px, emu.vram.data() + off + 12u * p16 + 24u * 2u, 2u);
    check(px == 0xF81Fu, "AST 2D: 16bpp copied pixel matches");
}

void test_cursor() {
    using namespace fb::ast;

    ast_emu::AstEmu emu(8u << 20);
    AstDev d;
    setup_dev(d, emu, abi::kPciDevAspeedAst2000, 0x40u);
    ast_unlock(&d);
    ast_detect_chip(&d);
    d.vram_total = ast_detect_vram_size(&d, emu.vram.size());
    ast_2d_init(&d);
    check(ast_display_init(&d, 1024u, 768u, 32u), "AST cursor: display init");
    check(d.base.hw_cursor && d.base.hw_cursor_set && d.base.hw_cursor_move, "AST cursor: hooks set");

    std::vector<uint32_t> img(64u * 64u, 0u);
    img[0] = 0xFFFFFFFFu;          // ARGB4444 = 0xFFFF
    img[1] = 0x80F08040u;          // ARGB4444 = 0x8F84
    img[64u * 5u + 7u] = 0xFF102030u; // ARGB4444 = 0xF123

    check(d.base.hw_cursor_set(&d.base, img.data(), 4u, 6u), "AST cursor: set 64x64 image");
    check(d.base.hw_cursor_move(&d.base, 100, 200, true), "AST cursor: move (100, 200) visible");

    // Verify ARGB4444 pixels in VRAM
    uint16_t p0 = 0, p1 = 0, p57 = 0;
    memcpy(&p0, emu.vram.data() + d.cursor_off, 2u);
    memcpy(&p1, emu.vram.data() + d.cursor_off + 2u, 2u);
    memcpy(&p57, emu.vram.data() + d.cursor_off + (64u * 5u + 7u) * 2u, 2u);
    check(p0 == 0xFFFFu && p1 == 0x8F84u && p57 == 0xF123u, "AST cursor: ARGB4444 conversion exact");

    // Verify signature block checksum & geometry
    uint32_t sig[8]{};
    memcpy(sig, emu.vram.data() + d.cursor_off + kHwcSize, sizeof(sig));
    check(sig[kHwcSigSizeX / 4u] == 64u && sig[kHwcSigSizeY / 4u] == 64u, "AST cursor: signature 64x64");
    check(sig[kHwcSigHotX / 4u] == 4u && sig[kHwcSigHotY / 4u] == 6u, "AST cursor: signature hotspot");
    check(sig[kHwcSigChecksum / 4u] != 0u, "AST cursor: signature checksum non-zero");

    // Verify position registers (100-4 = 96, 200-6 = 194)
    const uint16_t hw_x = static_cast<uint16_t>(emu.cr[kCrHwcXLo] | ((emu.cr[kCrHwcXHi] & 0x0Fu) << 8));
    const uint16_t hw_y = static_cast<uint16_t>(emu.cr[kCrHwcYLo] | ((emu.cr[kCrHwcYHi] & 0x07u) << 8));
    check(hw_x == 96u && hw_y == 194u, "AST cursor: position registers match (x-hot_x, y-hot_y)");
    check((emu.cr[kCrHwcCtrl] & (kCrCbHwc16bpp | kCrCbHwcEn)) == (kCrCbHwc16bpp | kCrCbHwcEn),
          "AST cursor: CRCB enabled ARGB4444");

    // Negative coordinates after hotspot subtraction -> x_off/y_off clipping
    check(d.base.hw_cursor_move(&d.base, 1, 2, true), "AST cursor: negative screen origin clip");
    check(emu.cr[kCrHwcXLo] == 0u && emu.cr[kCrHwcXOff] == 3u &&
          emu.cr[kCrHwcYLo] == 0u && emu.cr[kCrHwcYOff] == 4u,
          "AST cursor: negative hotspot x_off=3, y_off=4");

    // Hide cursor
    check(d.base.hw_cursor_move(&d.base, 100, 200, false), "AST cursor: hide");
    check((emu.cr[kCrHwcCtrl] & kCrCbHwcEn) == 0u, "AST cursor: CRCB disabled");
}

} // namespace

int main() {
    test_unlock_chip_vram_tx();
    test_edid_and_modeset();
    test_2d_fills_and_overlapping_copies();
    test_cursor();
    printf("aspeed-ast host test: %d checks, %d failures\n", g_checks, g_fails);
    return g_fails ? 1 : 0;
}
