// Host ASan+UBSan unit test for SGI Newport (NG1) driver
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/sgi-newport/test/emu.h"
#include "drivers/sgi-newport/driver.cc"
#include "drivers/sgi-newport/newport_2d.cc"
#include "drivers/sgi-newport/newport_display.cc"

#include <stdio.h>
#include <stdlib.h>

namespace usr {
void* malloc(size_t n) { return ::malloc(n); }
void free(void* p) { ::free(p); }
} // namespace usr

#define CHECK(cond)                                                                                \
    do {                                                                                           \
        if (!(cond)) {                                                                             \
            fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);                        \
            exit(1);                                                                               \
        }                                                                                          \
    } while (0)

static void test_24bit_board() {
    fb::newport::Emu emu;
    emu.init(1280, 1024, 24);
    fb::newport::g_emu = &emu;

    std::vector<uint32_t> shadow(1280u * 1024u, 0u);
    fb::FbDev* dev = fb::newport::attach(nullptr, 0x1000u, shadow.data(), shadow.size() * 4u);
    CHECK(dev != nullptr);
    CHECK(dev->hw_present);
    CHECK(dev->hw_2d_accel);
    CHECK(dev->hw_cursor);
    CHECK(dev->width == 1280u && dev->height == 1024u);
    CHECK(dev->depth() == 32u);
    CHECK((dev->depths & (fb::kDepth8 | fb::kDepth32)) == (fb::kDepth8 | fb::kDepth32));
    CHECK(emu.xmap9_modes[0] == fb::newport::kXm9ModeRgb24);
    CHECK((emu.xmap9_cfg[0] & fb::newport::kXm9CfgPupMode) == 0u);
    CHECK(emu.cmap[128] == 0x808080u);

    // 1. Solid fill in 24-bit RGB mode (0x00RRGGBB -> REX3 0x00BBGGRR)
    CHECK(dev->hw_fill_rect(dev, 0, 1280, 10, 20, 40, 30, 0x00112233u));
    CHECK(emu.px(10, 20) == 0x00332211u);
    CHECK(emu.px(49, 49) == 0x00332211u);
    CHECK(emu.px(9, 20) == 0u);
    CHECK(shadow[20u * 1280u + 10u] == 0x00112233u);

    // 2. Overlapping S2S copy (shift right & down by +5,+4)
    CHECK(dev->hw_fill_rect(dev, 0, 1280, 10, 20, 5, 5, 0x00AABBCCu));
    CHECK(dev->hw_blit_2d(dev, 0, 0, 1280, 15, 24, 10, 20, 20, 20));
    CHECK(emu.px(15, 24) == 0x00CCBBAAu);
    CHECK(emu.px(19, 28) == 0x00CCBBAAu);
    CHECK(emu.px(20, 29) == 0x00332211u);
    CHECK(emu.go_s2s == 1u);

    // 3. 1bpp color-expand span (width 40 -> 2 vertical strips: 32 + 8)
    uint8_t bits[2 * 5] = {
        0xAA, 0x55, 0xF0, 0x0F, 0x80,
        0x55, 0xAA, 0x0F, 0xF0, 0x01,
    };
    CHECK(dev->hw_blit_mono1bpp(dev, 0, 1280, 100, 50, 40, 2, 0x00FF0000u, 0x000000FFu, bits, sizeof(bits)));
    CHECK(emu.px(100, 50) == 0x000000FFu); // bit 7 of 0xAA == 1 -> fg (0x00FF0000 -> BGR 0x000000FF)
    CHECK(emu.px(101, 50) == 0x00FF0000u); // bit 6 of 0xAA == 0 -> bg (0x000000FF -> BGR 0x00FF0000)
    CHECK(emu.px(132, 50) == 0x000000FFu); // strip 2 bit 0 (0x80 MSB) -> fg
    CHECK(emu.px(139, 51) == 0x000000FFu); // strip 2 bit 7 (0x01 LSB) -> fg
    CHECK(emu.go_zpat == 4u);

    // 4. VC2 64x64 hardware cursor
    uint32_t cursor[64 * 64]{};
    cursor[0] = 0xFFFFFFFFu;       // white opaque at (0,0)
    cursor[1] = 0xFF000000u;       // black opaque at (1,0)
    cursor[64 + 15] = 0xFFFFFFFFu; // white opaque at (15,1)
    CHECK(dev->hw_cursor_set(dev, cursor, 3, 5));
    CHECK((emu.vc2_iregs[fb::newport::kVc2IRegControl] & fb::newport::kVc2CtrlECG64) != 0u);
    CHECK(emu.vc2_ram[0x0500u + 0u] == 0x8000u);       // plane0 row0 word0: bit15=1 (white)
    CHECK(emu.vc2_ram[0x0500u + 256u + 0u] == 0xC000u); // plane1 row0 word0: bit15+14=1 (opaque)
    CHECK(emu.vc2_ram[0x0500u + 4u] == 0x0001u);       // plane0 row1 word0: bit0=1 (x=15)

    CHECK(dev->hw_cursor_move(dev, 200, 150, true));
    CHECK((emu.vc2_iregs[fb::newport::kVc2IRegControl] & fb::newport::kVc2CtrlECurs) != 0u);
    CHECK(emu.vc2_iregs[fb::newport::kVc2IRegCursX] == 200u - 3u + 29u);
    CHECK(emu.vc2_iregs[fb::newport::kVc2IRegCursY] == 150u - 5u + 31u);

    CHECK(dev->hw_cursor_move(dev, 200, 150, false));
    CHECK((emu.vc2_iregs[fb::newport::kVc2IRegControl] & fb::newport::kVc2CtrlECurs) == 0u);

    // 5. Switch to 8-bit CI mode and test CMAP RGB332 palette + host upload
    CHECK(dev->hw_set_mode(dev, 1280, 1024, 8));
    CHECK(dev->depth() == 8u);
    CHECK(emu.xmap9_modes[0] == fb::newport::kXm9ModeCi8);
    CHECK(emu.cmap[0xE0] == 0xFF0000u); // RGB332 pure red
    CHECK(emu.cmap[0x1C] == 0x00FF00u); // RGB332 pure green
    CHECK(emu.cmap[0x03] == 0x0000FFu); // RGB332 pure blue

    reinterpret_cast<uint8_t*>(shadow.data())[10u * 1280u + 20u] = 0xE3u;
    CHECK(fb::newport::newport_upload_rect(fb::newport::dev_of(dev), 20, 10, 4, 2));
    CHECK(emu.px(20, 10) == 0xE3u);
    CHECK(emu.go_host == 8u);
}

static void test_8bit_board_rev3() {
    fb::newport::Emu emu;
    emu.board_rev = 3;
    emu.init(1024, 768, 8);
    fb::newport::g_emu = &emu;

    std::vector<uint32_t> shadow(1024u * 768u, 0u);
    fb::FbDev* dev = fb::newport::attach(nullptr, 0x1000u, shadow.data(), shadow.size() * 4u);
    CHECK(dev != nullptr);
    CHECK(dev->width == 1024u && dev->height == 768u);
    CHECK(dev->depth() == 8u);
    CHECK(dev->depths == fb::kDepth8);
    CHECK(!dev->hw_set_mode(dev, 1024, 768, 32)); // 8-bitplane board rejects 32bpp
    CHECK((emu.xmap9_cfg[0] & fb::newport::kXm9Cfg8BitPlanes) != 0u);
    // rev 3 xcurs_corr == 21
    CHECK(dev->hw_cursor_move(dev, 50, 60, true));
    CHECK(emu.vc2_iregs[fb::newport::kVc2IRegCursX] == 50u + 21u);
}

int main() {
    test_24bit_board();
    test_8bit_board_rev3();
    printf("sgi-newport host tests passed!\n");
    return 0;
}
