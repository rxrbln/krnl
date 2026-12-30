// Host ASan+UBSan unit test for ATI Mach32 (68800AX) driver
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/ati-mach32/test/emu.h"
#include "drivers/ati-mach32/driver.cc"
#include "drivers/ati-mach32/mach32_2d.cc"
#include "drivers/ati-mach32/mach32_display.cc"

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

static void test_mach32_modeset_and_2d() {
    using namespace fb::mach32;
    Emu emu;
    emu.init(2u << 20);

    fb::FbDev* dev = attach(nullptr, reinterpret_cast<uintptr_t>(emu.vram.data()), 0xE2000000ull, emu.vram.size(),
                            emu.make_io());
    CHECK(dev != nullptr);
    CHECK(dev->hw_present && dev->hw_2d_accel);
    CHECK(dev->width == 1024u && dev->height == 768u && dev->depth() == 16u);
    CHECK(emu.mem_bndry == 0u);
    CHECK(emu.mem_cfg == (((0xE20u & 0x0FFFu) << 4) | kMemCfg4M));
    CHECK(emu.advfunc == kAdvEnable8514);
    CHECK((emu.clock_sel & kClockPass8514) != 0u);
    CHECK(emu.disp_cntl == kDispEnable);
    CHECK(emu.ext_ge_cfg == kExtGeDepth16);
    CHECK(emu.h_disp == (1024u / 8u - 1u));

    // Switch to 800x600x16 and test solid fill + overlapping BitBLT + scissors + 1bpp expand
    CHECK(dev->hw_set_mode(dev, 800, 600, 16));
    CHECK(dev->width == 800u && dev->height == 600u && dev->pitch == 1600u);
    CHECK(emu.crt_pitch == 100u && emu.ge_pitch == 100u);

    // Solid fill
    CHECK(dev->hw_fill_rect(dev, 0, 800, 10, 20, 32, 24, 0xF800u));
    CHECK(emu.read_pixel(10, 20) == 0xF800u);
    CHECK(emu.read_pixel(41, 43) == 0xF800u);
    CHECK(emu.read_pixel(9, 20) == 0x0000u);
    CHECK(emu.fill_ops == 1u);

    // Overlapping BitBLT (down & right)
    CHECK(dev->hw_fill_rect(dev, 0, 800, 10, 20, 8, 8, 0x07E0u));
    CHECK(dev->hw_blit_2d(dev, 0, 0, 800, 14, 24, 10, 20, 16, 16));
    CHECK(emu.read_pixel(14, 24) == 0x07E0u);
    CHECK(emu.read_pixel(21, 31) == 0x07E0u);
    CHECK(emu.read_pixel(22, 32) == 0xF800u);
    CHECK(emu.blt_ops == 1u);

    // Scissors clipping
    mach32_set_scissor(dev_of(dev), 100, 100, 105, 105);
    CHECK(dev->hw_fill_rect(dev, 0, 800, 95, 95, 20, 20, 0x001Fu));
    CHECK(emu.read_pixel(99, 100) == 0u);
    CHECK(emu.read_pixel(100, 100) == 0x001Fu);
    CHECK(emu.read_pixel(105, 105) == 0x001Fu);
    CHECK(emu.read_pixel(106, 105) == 0u);
    mach32_set_scissor(dev_of(dev), 0, 0, 799, 599);

    // 1bpp color expansion
    uint8_t bits[2 * 2] = {0xAA, 0x55, 0x55, 0xAA};
    CHECK(dev->hw_blit_mono1bpp(dev, 0, 800, 200, 100, 16, 2, 0xFFFFu, 0x001Fu, bits, sizeof(bits)));
    CHECK(emu.read_pixel(200, 100) == 0xFFFFu);
    CHECK(emu.read_pixel(201, 100) == 0x001Fu);
    CHECK(emu.read_pixel(208, 100) == 0x001Fu);
    CHECK(emu.read_pixel(215, 100) == 0xFFFFu);
    CHECK(emu.mono_ops == 1u);

    // Scanout flip & non-zero GE_OFFSET fill
    const uint32_t page2 = 800u * 600u * 2u; // 960000 bytes (4-byte aligned, fits in 2 MiB)
    CHECK(dev->hw_set_scanout(dev, page2, true));
    CHECK(emu.crt_off_lo == static_cast<uint16_t>((page2 >> 2) & 0xFFFFu));
    CHECK(emu.crt_off_hi == static_cast<uint16_t>((page2 >> 18) & 0x000Fu));
    CHECK(dev->hw_fill_rect(dev, page2, 800, 4, 4, 8, 8, 0x1234u));
    CHECK(emu.ge_base() == page2);
    CHECK(emu.read_pixel(4, 4) == 0x1234u);

    // 8bpp RGB332 palette and 24bpp modeset
    CHECK(dev->hw_set_mode(dev, 640, 480, 8));
    CHECK(emu.ext_ge_cfg == kExtGeDepth8);
    CHECK(emu.dac[0xE0 * 3 + 0] == 0x3Fu && emu.dac[0xE0 * 3 + 1] == 0x00u);
    CHECK(dev->hw_set_mode(dev, 640, 480, 24));
    CHECK(emu.ext_ge_cfg == (kExtGeDepth24 | kExtGeDac8Bit));
    CHECK(emu.dac[128 * 3 + 0] == 128u);
}

int main() {
    test_mach32_modeset_and_2d();
    printf("ati-mach32 host tests passed!\n");
    return 0;
}
