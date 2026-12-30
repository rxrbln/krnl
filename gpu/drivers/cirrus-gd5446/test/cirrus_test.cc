// Cirrus Logic CL-GD5446 / 543x host test suite (ASan + UBSan)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/cirrus-gd5446/cirrus.h"
#include "drivers/cirrus-gd5446/test/emu.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <vector>

namespace usr {
void* malloc(size_t n) { return ::malloc(n); }
void free(void* p) { ::free(p); }
} // namespace usr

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

uint8_t emu_vga_in(void* ctx, uintptr_t addr) {
    return static_cast<cirrus_emu::CirrusEmu*>(ctx)->vga_in(addr);
}
void emu_vga_out(void* ctx, uintptr_t addr, uint8_t v) {
    static_cast<cirrus_emu::CirrusEmu*>(ctx)->vga_out(addr, v);
}
void emu_blt_write(void* ctx, uint8_t v) {
    static_cast<cirrus_emu::CirrusEmu*>(ctx)->blt_stream_byte(v);
}

void setup_cirrus(fb::cirrus::CirrusDev& d, cirrus_emu::CirrusEmu& emu, uint16_t dev_id) {
    d = fb::cirrus::CirrusDev{};
    d.io.ctx = &emu;
    d.io.base = 0u;
    d.io.in = emu_vga_in;
    d.io.out = emu_vga_out;
    d.vram = reinterpret_cast<uintptr_t>(emu.vram.data());
    d.blt_ctx = &emu;
    d.blt_write_byte = emu_blt_write;
    d.device = dev_id;
    d.has_solidfill = true;

    d.base.name = "cirrus-gd5446";
    d.base.hw_present = true;
    d.base.pixels = reinterpret_cast<volatile uint32_t*>(emu.vram.data());
    d.base.depths = fb::kDepth8 | fb::kDepth15 | fb::kDepth16 | fb::kDepth24 | fb::kDepth32;
    d.base.hw_set_mode = fb::cirrus::cirrus_hw_set_mode;
    d.base.hw_get_modes = fb::cirrus::cirrus_hw_get_modes;
    d.base.hw_set_scanout = fb::cirrus::cirrus_hw_set_scanout;
}

void test_ids_unlock_pll_modeset() {
    using namespace fb::cirrus;

    // Supported device IDs
    check(cirrus_supported_device(0x00B8u), "Cirrus: 5446 supported");
    check(cirrus_supported_device(0x00A0u), "Cirrus: 5430 supported");
    check(cirrus_supported_device(0x00A8u), "Cirrus: 5434 supported");
    check(cirrus_supported_device(0x00ACu), "Cirrus: 5436 supported");
    check(cirrus_supported_device(0x00BCu), "Cirrus: 5480 supported");
    check(!cirrus_supported_device(0x00D6u), "Cirrus: Laguna 5465 not claimed by gd5446");

    // VCLK PLL accuracy
    constexpr uint32_t kClocks[] = {25175u, 40000u, 65000u, 108000u};
    for (uint32_t target : kClocks) {
        Vclk vc{};
        check(cirrus_vclk_compute(target, vc), "Cirrus: VCLK computed");
        const uint32_t err = vc.khz > target ? vc.khz - target : target - vc.khz;
        check(err * 200u <= target, "Cirrus: VCLK within 0.5%");
    }

    // Full modeset across 8/15/16/24/32 bpp
    cirrus_emu::CirrusEmu emu(4u << 20);
    CirrusDev d;
    setup_cirrus(d, emu, abi::kPciDevCirrus5446);
    check(cirrus_unlock(&d), "Cirrus: SR06 unlocked to 0x12");
    d.vram_total = cirrus_detect_vram(&d, emu.vram.size());
    check(d.vram_total == (4u << 20), "Cirrus: 4 MiB VRAM detected");
    cirrus_2d_init(&d);
    // 1024x768x32 exceeds CIRRUS_MAX_PITCH (4096 > 4088), so display_init picks 1024x768x16
    check(cirrus_display_init(&d, 1024u, 768u, 32u), "Cirrus: display init falls back to 1024x768x16");
    check(d.base.width == 1024u && d.base.height == 768u && d.base.bpp == 16u,
          "Cirrus: 1024x768x16 active (pitch 2048 <= 4088)");
    check(!d.base.hw_set_mode(&d.base, 1024u, 768u, 32u),
          "Cirrus: 1024x768x32 rejected (pitch 4096 > max 4088)");

    // Modes list
    gpu::Vec<abi::DrmModeInfo> modes;
    d.base.hw_get_modes(&d.base, modes);
    check(modes.size() == 4u, "Cirrus: 4 standard modes fit in 4 MiB");

    struct DepthCheck { uint32_t w, h, depth; uint8_t sr07_bpp, hdr; };
    constexpr DepthCheck kDepths[] = {
        {800u,  600u,  32u, kSr07Bpp32, kHdrBpp24_32},
        {1024u, 768u,  24u, kSr07Bpp24, kHdrBpp24_32},
        {1280u, 1024u, 16u, kSr07Bpp16, kHdrBpp16},
        {800u,  600u,  15u, kSr07Bpp16, kHdrBpp15},
        {640u,  480u,   8u, kSr07Bpp8,  kHdrBpp8},
    };
    for (const auto& dc : kDepths) {
        check(d.base.hw_set_mode(&d.base, dc.w, dc.h, dc.depth), "Cirrus: hw_set_mode");
        check((emu.sr[kSrExtMode] & 0x1Fu) == (kSr07SvgaEnable | kSr07LinearAddr | dc.sr07_bpp),
              "Cirrus: SR07 linear + bpp bits");
        check(emu.hidden_dac == dc.hdr, "Cirrus: Hidden DAC matches depth");
        check((emu.cr[0x01u] + 1u) * 8u == dc.w, "Cirrus: CRTC width matches");
        const uint32_t h = (emu.cr[0x12u] | ((emu.cr[0x07u] & 0x02u) << 7) | ((emu.cr[0x07u] & 0x40u) << 3)) + 1u;
        check(h == dc.h, "Cirrus: CRTC height matches");
        check((emu.misc & 0x0Cu) == 0x0Cu, "Cirrus: MISC selects VCLK3");
    }

    // Scanout start address encoding (CR0C/CR0D/CR1B/CR1D)
    check(d.base.hw_set_mode(&d.base, 640u, 480u, 16u), "Cirrus: 640x480x16 for scanout");
    check(d.base.hw_set_scanout(&d.base, 0x00154320u, true), "Cirrus: hw_set_scanout(0x154320)");
    check(emu.decoded_start_addr() == 0x00154320u, "Cirrus: CR0C/0D/1B/1D decoded address exact");
}

void test_bitblt_fills_copies_and_mono() {
    using namespace fb::cirrus;

    cirrus_emu::CirrusEmu emu(4u << 20);
    CirrusDev d;
    setup_cirrus(d, emu, abi::kPciDevCirrus5446);
    check(cirrus_unlock(&d), "Cirrus 2D: unlock");
    d.vram_total = cirrus_detect_vram(&d, emu.vram.size());
    cirrus_2d_init(&d);
    check(cirrus_display_init(&d, 640u, 480u, 32u), "Cirrus 2D: init 640x480x32");
    check(d.base.width == 640u && d.base.height == 480u && d.base.bpp == 32u,
          "Cirrus 2D: 640x480x32 active");

    const uint32_t W = 640u, H = 480u, pitch = W * 4u;
    std::vector<uint8_t> ref(H * pitch, 0u);

    auto ref_fill = [&](uint32_t x, uint32_t y, uint32_t w, uint32_t h, uint32_t col) {
        for (uint32_t j = 0; j < h; ++j)
            for (uint32_t i = 0; i < w; ++i)
                memcpy(ref.data() + (y + j) * pitch + (x + i) * 4u, &col, 4u);
    };
    auto ref_copy = [&](uint32_t dx, uint32_t dy, uint32_t sx, uint32_t sy, uint32_t w, uint32_t h) {
        std::vector<uint8_t> tmp(w * h * 4u);
        for (uint32_t j = 0; j < h; ++j)
            memcpy(tmp.data() + j * w * 4u, ref.data() + (sy + j) * pitch + sx * 4u, w * 4u);
        for (uint32_t j = 0; j < h; ++j)
            memcpy(ref.data() + (dy + j) * pitch + dx * 4u, tmp.data() + j * w * 4u, w * 4u);
    };

    // 1. Solid fills at 32bpp
    check(d.base.hw_fill_rect(&d.base, 0, W, 0, 0, W, H, 0x00102030u), "Cirrus 2D: full fill");
    ref_fill(0, 0, W, H, 0x00102030u);
    for (uint32_t k = 0; k < 16u; ++k) {
        const uint32_t x = 10u + k * 7u, y = 10u + k * 6u, col = 0x00800000u | (k * 0x01090Du);
        check(d.base.hw_fill_rect(&d.base, 0, W, x, y, 24u, 18u, col), "Cirrus 2D: rect fill");
        ref_fill(x, y, 24u, 18u, col);
    }
    check(memcmp(emu.vram.data(), ref.data(), ref.size()) == 0, "Cirrus 2D: 32bpp fills match");

    // 2. Non-overlapping & all 8 overlapping copy directions!
    struct CopyCase { uint32_t dx, dy, sx, sy, w, h; const char* name; };
    constexpr CopyCase kCopies[] = {
        {180u, 120u, 16u, 16u, 60u, 48u, "Cirrus copy non-overlapping"},
        {28u,  16u,  16u, 16u, 60u, 48u, "Cirrus copy overlap right (backward)"},
        {10u,  16u,  22u, 16u, 60u, 48u, "Cirrus copy overlap left (forward)"},
        {16u,  30u,  16u, 16u, 60u, 48u, "Cirrus copy overlap down (backward)"},
        {16u,  10u,  16u, 22u, 60u, 48u, "Cirrus copy overlap up (forward)"},
        {30u,  30u,  16u, 16u, 60u, 48u, "Cirrus copy overlap down-right (backward)"},
        {10u,  30u,  22u, 16u, 60u, 48u, "Cirrus copy overlap down-left (backward)"},
        {30u,  10u,  16u, 22u, 60u, 48u, "Cirrus copy overlap up-right (forward)"},
        {10u,  10u,  22u, 22u, 60u, 48u, "Cirrus copy overlap up-left (forward)"},
    };
    for (const auto& c : kCopies) {
        check(d.base.hw_blit_2d(&d.base, 0, 0, W, c.dx, c.dy, c.sx, c.sy, c.w, c.h), c.name);
        ref_copy(c.dx, c.dy, c.sx, c.sy, c.w, c.h);
        check(memcmp(emu.vram.data(), ref.data(), ref.size()) == 0, c.name);
    }
    check(emu.copies_fwd == 5u && emu.copies_bwd == 4u, "Cirrus 2D: 5 forward + 4 backward blits");

    // 3. 16bpp & 24bpp fills and overlapping copies via hw_fill_area / hw_copy_area
    const uint32_t off24 = 2u << 20;
    const uint32_t p24 = 128u * 3u;
    fb::Area a24{off24, p24, 8u, 4u};
    check(d.base.hw_fill_area(&d.base, a24, 20u, 16u, 3u, 0x00A1B2C3u), "Cirrus 2D: 24bpp fill_area");
    fb::Area b24{off24, p24, 14u, 8u};
    check(d.base.hw_copy_area(&d.base, b24, a24, 20u, 16u, 3u), "Cirrus 2D: 24bpp overlapping copy");
    const uint8_t* p24_got = emu.vram.data() + off24 + 8u * p24 + 14u * 3u;
    check(p24_got[0] == 0xC3u && p24_got[1] == 0xB2u && p24_got[2] == 0xA1u, "Cirrus 2D: 24bpp pixel exact");

    // 4. Mono 1bpp color expansion (8x16 glyph) at 32bpp
    uint8_t glyph[16]{};
    for (uint32_t r = 0; r < 16u; ++r) glyph[r] = (r & 1u) ? 0xAAu : 0x55u;
    const uint32_t fg = 0x00FFFFFFu, bg = 0x00123456u;
    check(d.base.hw_blit_mono1bpp(&d.base, 0, W, 200u, 160u, 8u, 16u, fg, bg, glyph, sizeof(glyph)),
          "Cirrus 2D: mono 1bpp expansion");
    check(emu.monos == 1u, "Cirrus 2D: mono expansion executed");
    for (uint32_t r = 0; r < 16u; ++r) {
        for (uint32_t c = 0; c < 8u; ++c) {
            const uint32_t expect = (glyph[r] & (0x80u >> c)) ? fg : bg;
            uint32_t got = 0;
            memcpy(&got, emu.vram.data() + (160u + r) * pitch + (200u + c) * 4u, 4u);
            if (got != expect) {
                check(false, "Cirrus 2D: mono 1bpp pixel mismatch");
                return;
            }
        }
    }
    check(true, "Cirrus 2D: all 128 mono 1bpp pixels match");
}

void test_cursor_64x64() {
    using namespace fb::cirrus;

    cirrus_emu::CirrusEmu emu(4u << 20);
    CirrusDev d;
    setup_cirrus(d, emu, abi::kPciDevCirrus5446);
    check(cirrus_unlock(&d), "Cirrus cursor: unlock");
    d.vram_total = cirrus_detect_vram(&d, emu.vram.size());
    cirrus_2d_init(&d);
    check(cirrus_display_init(&d, 1024u, 768u, 32u), "Cirrus cursor: init");
    check(d.base.hw_cursor && d.base.hw_cursor_set && d.base.hw_cursor_move, "Cirrus cursor: hooks set");

    // Pixel (0,0) = transparent, (1,0) = black opaque, (2,0) = white opaque
    std::vector<uint32_t> img(64u * 64u, 0u);
    img[0] = 0x00000000u;
    img[1] = 0xFF000000u;
    img[2] = 0xFFFFFFFFu;

    check(d.base.hw_cursor_set(&d.base, img.data(), 3u, 5u), "Cirrus cursor: set 64x64");
    const uint8_t p0_byte = emu.vram[d.cursor_off + 0u];
    const uint8_t p1_byte = emu.vram[d.cursor_off + 8u];
    // Bit 7 (x=0): p1=0,p0=0 (transparent); Bit 6 (x=1): p1=1,p0=0 (black); Bit 5 (x=2): p1=1,p0=1 (white)
    check(p0_byte == 0x20u && p1_byte == 0x60u, "Cirrus cursor: 2-plane 64x64 bitmap encoding exact");
    check(emu.cursor_dac[0] == 0x00u && emu.cursor_dac[0x0Fu * 3u] == 0x3Fu,
          "Cirrus cursor: extra DAC palette 0=black 15=white");

    // Verify all low 3-bit positions encoded into SR10/SR11 index bits [7:5]
    for (int32_t off = 0; off < 8; ++off) {
        const int32_t x = 100 + off + 3; // after hot_x=3 -> 100 + off
        const int32_t y = 200 + off + 5; // after hot_y=5 -> 200 + off
        check(d.base.hw_cursor_move(&d.base, x, y, true), "Cirrus cursor: move");
        check(emu.hw_cursor_x == static_cast<uint32_t>(100 + off) &&
              emu.hw_cursor_y == static_cast<uint32_t>(200 + off),
              "Cirrus cursor: SR10/SR11 11-bit X/Y position exact");
        check((emu.sr[kSrCursorAttr] & (kSr12Cursor64x64 | kSr12CursorShow)) ==
                  (kSr12Cursor64x64 | kSr12CursorShow),
              "Cirrus cursor: SR12 64x64 shown");
    }

    // Hide cursor
    check(d.base.hw_cursor_move(&d.base, 100, 200, false), "Cirrus cursor: hide");
    check((emu.sr[kSrCursorAttr] & kSr12CursorShow) == 0u, "Cirrus cursor: SR12 hidden");
}

} // namespace

int main() {
    test_ids_unlock_pll_modeset();
    test_bitblt_fills_copies_and_mono();
    test_cursor_64x64();
    printf("cirrus-gd5446 host test: %d checks, %d failures\n", g_checks, g_fails);
    return g_fails ? 1 : 0;
}
