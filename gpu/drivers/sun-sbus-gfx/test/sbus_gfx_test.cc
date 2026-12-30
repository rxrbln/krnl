// Host ASan+UBSan unit test for Sun SBus cg6 (TurboGX) and TCX (S24) drivers
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/sun-sbus-gfx/test/emu.h"
#include "drivers/sun-sbus-gfx/cg6.cc"
#include "drivers/sun-sbus-gfx/tcx.cc"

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

static void test_cg6() {
    using namespace fb::sun_sbus;
    Emu emu;
    emu.init(1152, 900);
    emu.fhc = (11u << kFhcRevShift) | kFhcRes1152;
    g_emu = &emu;

    fb::FbDev* dev = attach_cg6(nullptr, kBaseBt, kBaseFhc, kBaseThc, kBaseFbc, kBaseTec,
                                reinterpret_cast<volatile uint32_t*>(emu.ram8.data()), emu.ram8.size(), 0u, 0u);
    CHECK(dev != nullptr);
    CHECK(dev->hw_present && dev->hw_2d_accel && dev->hw_cursor);
    CHECK(dev->width == 1152u && dev->height == 900u && dev->depth() == 8u);
    CHECK(emu.tec[0] == 0u && emu.tec[1] == 0u && emu.tec[2] == 0u);
    CHECK((emu.thc_misc & kThcMiscVideo) != 0u);
    CHECK(emu.bt_ctrl[4] == 0xFFu && emu.bt_ctrl[6] == 0x73u);
    CHECK(emu.bt_lut[0xE0] == 0xFF0000u && emu.bt_lut[0x1C] == 0x00FF00u && emu.bt_lut[0x03] == 0x0000FFu);

    // FBC solid fill
    CHECK(dev->hw_fill_rect(dev, 0, 1152, 16, 24, 32, 16, 0xE0u));
    CHECK(emu.ram8[24u * 1152u + 16u] == 0xE0u);
    CHECK(emu.ram8[39u * 1152u + 47u] == 0xE0u);
    CHECK(emu.ram8[24u * 1152u + 15u] == 0x00u);
    CHECK(emu.draw_ops == 1u);

    // FBC overlapping copy
    CHECK(dev->hw_fill_rect(dev, 0, 1152, 16, 24, 8, 8, 0x1Cu));
    CHECK(dev->hw_blit_2d(dev, 0, 0, 1152, 20, 28, 16, 24, 16, 12));
    CHECK(emu.ram8[28u * 1152u + 20u] == 0x1Cu);
    CHECK(emu.ram8[35u * 1152u + 27u] == 0x1Cu);
    CHECK(emu.ram8[36u * 1152u + 28u] == 0xE0u);
    CHECK(emu.blit_ops == 1u);

    // FBC 1bpp font color-expand (40 pixels wide -> 32 + 8)
    uint8_t bits[2 * 5] = {0xF0, 0x0F, 0xAA, 0x55, 0x80, 0x0F, 0xF0, 0x55, 0xAA, 0x01};
    CHECK(dev->hw_blit_mono1bpp(dev, 0, 1152, 200, 100, 40, 2, 0xFFu, 0x03u, bits, sizeof(bits)));
    CHECK(emu.ram8[100u * 1152u + 200u] == 0xFFu);
    CHECK(emu.ram8[100u * 1152u + 204u] == 0x03u);
    CHECK(emu.ram8[100u * 1152u + 232u] == 0xFFu);
    CHECK(emu.ram8[101u * 1152u + 239u] == 0xFFu);
    CHECK((emu.fbc_mode & kFbcModeColor8) != 0u); // restored to COLOR8

    // THC 32x32 hardware cursor
    uint32_t cursor[64 * 64]{};
    cursor[0] = 0xFFFFFFFFu;
    cursor[1] = 0xFF000000u;
    CHECK(dev->hw_cursor_set(dev, cursor, 4, 6));
    CHECK(emu.thc_cursmask[0] == 0xC0000000u);
    CHECK(emu.thc_cursbits[0] == 0x80000000u);
    CHECK(dev->hw_cursor_move(dev, 300, 200, true));
    CHECK(emu.thc_cursxy == (((300u - 4u) << 16) | (200u - 6u)));
    CHECK(dev->hw_cursor_move(dev, 300, 200, false));
    CHECK(emu.thc_cursxy == kThcCursOff);
}

static void test_tcx() {
    using namespace fb::sun_sbus;
    Emu emu;
    emu.init(1024, 768);
    g_emu = &emu;

    // 24-bit TCX / S24
    fb::FbDev* dev = attach_tcx(nullptr, kBaseBt, kBaseThc, kBaseTec,
                                reinterpret_cast<uintptr_t>(emu.ram8.data()), emu.ram8.size(),
                                reinterpret_cast<uintptr_t>(emu.ram24.data()), emu.ram24.size() * 4u,
                                kBaseCPlane, 1024, 768, false);
    CHECK(dev != nullptr);
    CHECK(dev->hw_present && dev->hw_cursor);
    CHECK(dev->width == 1024u && dev->height == 768u && dev->depth() == 32u);
    CHECK(dev->fmt == abi::Fmt2d::kXbgr8888);
    CHECK(dev->pixels == reinterpret_cast<volatile uint32_t*>(emu.ram24.data()));
    CHECK((emu.thc_misc & (kThcMiscVSyncDis | kThcMiscHSyncDis)) == 0u);
    CHECK((emu.thc_misc & kThcMiscVideo) != 0u);
    CHECK(emu.cplane[0] == kTcxCPlane24Bit);
    CHECK(emu.cplane[1024u * 768u - 1u] == kTcxCPlane24Bit);
    CHECK(emu.bt_lut[128] == 0x808080u); // identity LUT in 24-bit mode

    // Switch to 8-bit mode: CPlane switches to 8-bit WID and Bt458 loads RGB332
    CHECK(dev->hw_set_mode(dev, 1024, 768, 8));
    CHECK(dev->depth() == 8u && dev->fmt == abi::Fmt2d::kRgb332);
    CHECK(dev->pixels == reinterpret_cast<volatile uint32_t*>(emu.ram8.data()));
    CHECK(emu.cplane[0] == kTcxCPlane8Bit);
    CHECK(emu.bt_lut[0xE0] == 0xFF0000u);

    // THC cursor on TCX
    uint32_t cursor[64 * 64]{};
    cursor[64 + 3] = 0xFFFFFFFFu;
    CHECK(dev->hw_cursor_set(dev, cursor, 1, 2));
    CHECK(emu.thc_cursmask[1] == (0x80000000u >> 3));
    CHECK(emu.thc_cursbits[1] == (0x80000000u >> 3));
    CHECK(dev->hw_cursor_move(dev, 100, 80, true));
    CHECK(emu.thc_cursxy == ((99u << 16) | 78u));

    // Low-depth 8-bit-only TCX rejects 32bpp
    fb::FbDev* dev8 = attach_tcx(nullptr, kBaseBt, kBaseThc, kBaseTec,
                                 reinterpret_cast<uintptr_t>(emu.ram8.data()), emu.ram8.size(),
                                 0u, 0u, 0u, 1024, 768, true);
    CHECK(dev8 != nullptr && dev8->depth() == 8u && dev8->depths == fb::kDepth8);
    CHECK(!dev8->hw_set_mode(dev8, 1024, 768, 32));
}

int main() {
    test_cg6();
    test_tcx();
    printf("sun-sbus-gfx (cg6 + tcx) host tests passed!\n");
    return 0;
}
