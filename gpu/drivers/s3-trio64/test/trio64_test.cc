// Host ASan+UBSan unit test for S3 Trio64 / Vision864 / Vision968 driver
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/s3-trio64/test/emu.h"
#include "drivers/s3-trio64/driver.cc"
#include "drivers/s3-trio64/trio64_2d.cc"
#include "drivers/s3-trio64/trio64_display.cc"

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

static void test_modeset_all_depths() {
    using namespace fb::trio64;
    Emu emu;
    emu.init(4u << 20);
    g_emu = &emu;

    fb::FbDev* dev = attach(nullptr, abi::kPciDevS3Trio64, reinterpret_cast<uintptr_t>(emu.vram.data()),
                            0xE0000000ull, emu.vram.size(), 0x10000u, emu.make_io());
    CHECK(dev != nullptr);
    CHECK(dev->hw_present && dev->hw_2d_accel && dev->hw_cursor);
    CHECK(emu.cr[0x38] == 0x48u && emu.cr[0x39] == 0xA5u && emu.sr[0x08] == 0x06u);
    CHECK((emu.advfunc & kAdvEnhanced) != 0u);
    CHECK(emu.pll_strobes >= 1u);

    // Test all 5 depths: 8, 15, 16, 24, 32 bpp
    const uint32_t depths[] = {8, 15, 16, 24, 32};
    const uint8_t expect_cr67[] = {0x00, 0x30, 0x50, 0x70, 0xD0};
    for (size_t i = 0; i < 5; ++i) {
        CHECK(dev->hw_set_mode(dev, 800, 600, depths[i]));
        CHECK(dev->width == 800u && dev->height == 600u && dev->depth() == depths[i]);
        CHECK(emu.cr[0x67] == expect_cr67[i]);
        // Verify SR12/SR13 PLL produces ~40 MHz for 800x600@60 within 0.5%
        const uint32_t m = emu.sr[0x13] & 0x7Fu;
        const uint32_t n = emu.sr[0x12] & 0x1Fu;
        const uint32_t r = (emu.sr[0x12] >> 5) & 3u;
        const uint64_t f_khz = fb::s3::kRefHz * (m + 2u) / ((n + 2u) << r) / 1000u;
        CHECK(f_khz >= 39500u && f_khz <= 40500u);
    }

    // 2D solid fill at 32 bpp
    CHECK(dev->hw_fill_rect(dev, 0, 800, 10, 20, 40, 25, 0x00123456u));
    CHECK(emu.read_pixel(10, 20) == 0x00123456u);
    CHECK(emu.read_pixel(49, 44) == 0x00123456u);
    CHECK(emu.read_pixel(9, 20) == 0u);

    // Clipping scissors test
    trio64_set_scissor(dev_of(dev), 100, 100, 109, 109);
    CHECK(dev->hw_fill_rect(dev, 0, 800, 95, 95, 30, 30, 0x00ABCDEFu));
    CHECK(emu.read_pixel(99, 100) == 0u);
    CHECK(emu.read_pixel(100, 100) == 0x00ABCDEFu);
    CHECK(emu.read_pixel(109, 109) == 0x00ABCDEFu);
    CHECK(emu.read_pixel(110, 109) == 0u);
    trio64_set_scissor(dev_of(dev), 0, 0, 799, 599);

    // Overlapping BitBLT: right+down (must scan bottom-to-top) and right-only (must scan right-to-left)
    CHECK(dev->hw_fill_rect(dev, 0, 800, 10, 20, 8, 8, 0x00FFEEDDu));
    CHECK(dev->hw_blit_2d(dev, 0, 0, 800, 14, 24, 10, 20, 16, 16));
    CHECK(emu.read_pixel(14, 24) == 0x00FFEEDDu);
    CHECK(emu.read_pixel(21, 31) == 0x00FFEEDDu);
    CHECK(emu.read_pixel(22, 32) == 0x00123456u);

    // Horizontal right-only overlap (dy == sy, dx > sx)
    CHECK(dev->hw_fill_rect(dev, 0, 800, 200, 200, 4, 4, 0x00AA0000u));
    CHECK(dev->hw_fill_rect(dev, 0, 800, 204, 200, 4, 4, 0x0000BB00u));
    CHECK(dev->hw_blit_2d(dev, 0, 0, 800, 202, 200, 200, 200, 8, 4));
    CHECK(emu.read_pixel(202, 200) == 0x00AA0000u);
    CHECK(emu.read_pixel(205, 200) == 0x00AA0000u);
    CHECK(emu.read_pixel(206, 200) == 0x0000BB00u);
    CHECK(emu.read_pixel(209, 200) == 0x0000BB00u);

    // 1bpp mono color expansion
    uint8_t bits[2 * 3] = {0xF0, 0x0F, 0x80, 0x0F, 0xF0, 0x40};
    CHECK(dev->hw_blit_mono1bpp(dev, 0, 800, 300, 100, 20, 2, 0x00FFFFFFu, 0x00111111u, bits, sizeof(bits)));
    CHECK(emu.read_pixel(300, 100) == 0x00FFFFFFu);
    CHECK(emu.read_pixel(304, 100) == 0x00111111u);
    CHECK(emu.read_pixel(316, 100) == 0x00FFFFFFu);
    CHECK(emu.read_pixel(317, 101) == 0x00FFFFFFu);

    // Scanout flip
    CHECK(dev->hw_set_scanout(dev, 4096u, true));
    CHECK(emu.cr[0x0Du] == 0x00u && emu.cr[0x0Cu] == 0x04u); // 4096 >> 2 == 0x400

    // Hardware cursor
    uint32_t cursor[64 * 64]{};
    cursor[0] = 0xFFFFFFFFu; // white opaque (AND=0, XOR=1)
    cursor[1] = 0xFF000000u; // black opaque (AND=0, XOR=0)
    CHECK(dev->hw_cursor_set(dev, cursor, 4, 8));
    const uint32_t coff = dev_of(dev)->cursor_off;
    CHECK(emu.vram[coff + 0] == 0x3Fu && emu.vram[coff + 1] == 0xFFu); // top 2 bits cleared in AND
    CHECK(emu.vram[coff + 2] == 0x80u && emu.vram[coff + 3] == 0x00u); // top 1 bit set in XOR
    CHECK(dev->hw_cursor_move(dev, 250, 180, true));
    CHECK((emu.cr[kCrHgcMode] & 1u) != 0u);
    CHECK((((uint32_t{emu.cr[kCrHgcOrgXHi]} & 7u) << 8) | emu.cr[kCrHgcOrgXLo]) == 246u);
    CHECK((((uint32_t{emu.cr[kCrHgcOrgYHi]} & 7u) << 8) | emu.cr[kCrHgcOrgYLo]) == 172u);
    CHECK(dev->hw_cursor_move(dev, 250, 180, false));
    CHECK((emu.cr[kCrHgcMode] & 1u) == 0u);
}

static void test_vision968() {
    using namespace fb::trio64;
    Emu emu;
    emu.init(2u << 20);
    g_emu = &emu;

    fb::FbDev* dev = attach(nullptr, abi::kPciDevS3Vision968, reinterpret_cast<uintptr_t>(emu.vram.data()),
                            0xE0000000ull, emu.vram.size(), 0x10000u, emu.make_io());
    CHECK(dev != nullptr);
    CHECK(dev->set_depth(16));
    CHECK(dev->hw_set_mode(dev, 1024, 768, 16));
    CHECK(dev->hw_fill_rect(dev, 0, 1024, 0, 0, 16, 16, 0xF800u));
    CHECK(emu.read_pixel(0, 0) == 0xF800u);
}

int main() {
    test_modeset_all_depths();
    test_vision968();
    printf("s3-trio64 host tests passed!\n");
    return 0;
}
