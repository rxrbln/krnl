// SPICE QXL host test suite (ASan + UBSan)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/qemu-qxl/qxl.h"
#include "drivers/qemu-qxl/test/emu.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <vector>

static qxl_emu::QxlEmu* g_emu = nullptr;

namespace fb::qxl {
void io_out8(uint16_t port, uint8_t v) { g_emu->out8(port, v); }
uint8_t io_in8(uint16_t) { return 0u; }
} // namespace fb::qxl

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

void setup_qxl(fb::qxl::QxlDev& d, qxl_emu::QxlEmu& emu) {
    g_emu = &emu;
    d = fb::qxl::QxlDev{};
    d.ram_va = reinterpret_cast<uintptr_t>(emu.ram.data());
    d.ram_phys = emu.ram_phys;
    d.ram_size = emu.ram.size();
    d.vram_va = reinterpret_cast<uintptr_t>(emu.vram.data());
    d.vram_phys = emu.vram_phys;
    d.vram_size = emu.vram.size();
    d.rom_va = reinterpret_cast<uintptr_t>(emu.rom.data());
    d.rom_size = emu.rom.size();
    d.io_base = emu.io_base;
}

void test_init_and_modeset() {
    using namespace fb::qxl;

    qxl_emu::QxlEmu emu;
    QxlDev d;
    setup_qxl(d, emu);

    check(qxl_init_device(&d, 1024u, 768u, 32u), "QXL: qxl_init_device 1024x768x32");
    check(emu.resets == 1u, "QXL: QXL_IO_RESET issued");
    check(emu.memslot_adds == 2u, "QXL: main + vram memslots registered");
    check(emu.primary_creates == 1u && emu.primary_active, "QXL: primary surface created");
    check(emu.prim_w == 1024u && emu.prim_h == 768u && emu.prim_fmt == kSurfFmt32xRGB,
          "QXL: primary geometry 1024x768 xRGB");

    // ROM modes table enumeration
    gpu::Vec<abi::DrmModeInfo> modes;
    d.base.hw_get_modes(&d.base, modes);
    check(modes.size() == 5u, "QXL: hw_get_modes deduplicated 5 ROM resolutions");

    // Modeset to 800x600x16 (RGB565) and 640x480x15 (XRGB1555)
    check(d.base.hw_set_mode(&d.base, 800u, 600u, 16u), "QXL: set 800x600x16");
    check(emu.primary_destroys == 1u && emu.primary_creates == 2u, "QXL: destroy+create primary");
    check(emu.prim_w == 800u && emu.prim_h == 600u && emu.prim_fmt == kSurfFmt16_565,
          "QXL: primary 800x600 RGB565");

    check(d.base.hw_set_mode(&d.base, 640u, 480u, 15u), "QXL: set 640x480x15");
    check(emu.prim_fmt == kSurfFmt16_555, "QXL: primary 640x480 XRGB1555");

    // Scanout triggers QXL_IO_UPDATE_AREA
    const uint32_t prev_upd = emu.update_areas;
    check(d.base.hw_set_scanout(&d.base, 0u, false), "QXL: hw_set_scanout(0)");
    check(emu.update_areas == prev_upd + 1u, "QXL: hw_set_scanout triggered QXL_IO_UPDATE_AREA");
    check(emu.last_update.right == 640 && emu.last_update.bottom == 480,
          "QXL: update_area covers full primary");
    check(!d.base.hw_set_scanout(&d.base, 4096u, false), "QXL: non-zero scanout rejected");
}

void test_2d_ring_fills_and_copies() {
    using namespace fb::qxl;

    qxl_emu::QxlEmu emu;
    QxlDev d;
    setup_qxl(d, emu);
    check(qxl_init_device(&d, 320u, 240u, 32u), "QXL 2D: init 320x240x32");

    const uint32_t W = 320u, H = 240u, pitch = W * 4u;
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

    // 1. Solid fills via QXL_DRAW_FILL
    check(d.base.hw_fill_rect(&d.base, 0, W, 0, 0, W, H, 0x00223344u), "QXL 2D: background fill");
    ref_fill(0, 0, W, H, 0x00223344u);
    for (uint32_t k = 0; k < 20u; ++k) {
        const uint32_t x = 8u + k * 6u, y = 10u + k * 5u, col = 0x00A00000u | (k * 0x000711u);
        check(d.base.hw_fill_rect(&d.base, 0, W, x, y, 22u, 16u, col), "QXL 2D: rect fill");
        ref_fill(x, y, 22u, 16u, col);
    }
    check(memcmp(emu.ram.data(), ref.data(), ref.size()) == 0, "QXL 2D: fills match reference");
    check(emu.draw_fills == 21u, "QXL 2D: 21 QXL_DRAW_FILL executed");

    // 2. Non-overlapping & overlapping copies (all 8 directions) via QXL_DRAW_COPY (SURFACE)
    struct CopyCase { uint32_t dx, dy, sx, sy, w, h; const char* name; };
    constexpr CopyCase kCopies[] = {
        {170u, 110u, 16u, 16u, 64u, 48u, "QXL copy non-overlapping"},
        {28u,  16u,  16u, 16u, 64u, 48u, "QXL copy overlap right"},
        {10u,  16u,  22u, 16u, 64u, 48u, "QXL copy overlap left"},
        {16u,  28u,  16u, 16u, 64u, 48u, "QXL copy overlap down"},
        {16u,  10u,  16u, 22u, 64u, 48u, "QXL copy overlap up"},
        {30u,  30u,  16u, 16u, 64u, 48u, "QXL copy overlap down-right"},
        {10u,  30u,  22u, 16u, 64u, 48u, "QXL copy overlap down-left"},
        {30u,  10u,  16u, 22u, 64u, 48u, "QXL copy overlap up-right"},
        {10u,  10u,  22u, 22u, 64u, 48u, "QXL copy overlap up-left"},
    };
    for (const auto& c : kCopies) {
        check(d.base.hw_blit_2d(&d.base, 0, 0, W, c.dx, c.dy, c.sx, c.sy, c.w, c.h), c.name);
        ref_copy(c.dx, c.dy, c.sx, c.sy, c.w, c.h);
        check(memcmp(emu.ram.data(), ref.data(), ref.size()) == 0, c.name);
    }
    check(emu.draw_copies_surf == 9u, "QXL 2D: 9 QXL_DRAW_COPY (surface) executed");

    // 3. Offscreen-to-primary copy via QXL_DRAW_COPY (BITMAP)
    const uint32_t src_off = 1u << 20;
    const uint32_t src_pitch = 64u * 4u;
    for (uint32_t j = 0; j < 20u; ++j) {
        for (uint32_t i = 0; i < 32u; ++i) {
            const uint32_t px = 0x00550000u | (j << 8) | i;
            memcpy(emu.ram.data() + src_off + j * src_pitch + i * 4u, &px, 4u);
        }
    }
    fb::Area dst_a{0u, pitch, 100u, 150u};
    fb::Area src_a{src_off, src_pitch, 4u, 2u};
    check(d.base.hw_copy_area(&d.base, dst_a, src_a, 16u, 12u, 4u), "QXL 2D: offscreen bitmap copy");
    check(emu.draw_copies_bmp == 1u, "QXL 2D: QXL_DRAW_COPY (bitmap) executed");
    uint32_t got_px = 0;
    memcpy(&got_px, emu.ram.data() + 150u * pitch + 100u * 4u, 4u);
    check(got_px == (0x00550000u | (2u << 8) | 4u), "QXL 2D: offscreen bitmap pixel matches");

    // 4. Stress command ring & pool wraparound (> 200 commands)
    for (uint32_t i = 0; i < 200u; ++i) {
        check(d.base.hw_fill_rect(&d.base, 0, W, i % 200u, i % 150u, 8u, 8u, 0x00112233u + i),
              "QXL 2D: ring stress fill");
    }
    d.base.hw_flush(&d.base);
    check(emu.draw_fills == 221u, "QXL 2D: all 221 fills completed across ring wraps");
}

void test_cursor_ring() {
    using namespace fb::qxl;

    qxl_emu::QxlEmu emu;
    QxlDev d;
    setup_qxl(d, emu);
    check(qxl_init_device(&d, 1024u, 768u, 32u), "QXL cursor: init");
    check(d.base.hw_cursor && d.base.hw_cursor_set && d.base.hw_cursor_move, "QXL cursor: hooks set");

    std::vector<uint32_t> img(64u * 64u, 0u);
    img[0] = 0xFF112233u;
    img[64u * 10u + 15u] = 0x80AABBCCu;

    check(d.base.hw_cursor_set(&d.base, img.data(), 5u, 7u), "QXL cursor: set 64x64 alpha");
    check(emu.cursor_sets == 1u && emu.cursor_visible, "QXL cursor: QXL_CURSOR_SET executed");
    check(emu.cursor_type == kCursorTypeAlpha && emu.cursor_w == 64u && emu.cursor_h == 64u,
          "QXL cursor: 64x64 ALPHA format");
    check(emu.cursor_hot_x == 5u && emu.cursor_hot_y == 7u, "QXL cursor: hotspot matches");
    check(emu.cursor_pixels.size() == 64u * 64u &&
          emu.cursor_pixels[0] == 0xFF112233u &&
          emu.cursor_pixels[64u * 10u + 15u] == 0x80AABBCCu,
          "QXL cursor: pixel payload exact");

    check(d.base.hw_cursor_move(&d.base, 320, 240, true), "QXL cursor: move (320, 240)");
    check(emu.cursor_moves == 1u && emu.cursor_x == 320 && emu.cursor_y == 240,
          "QXL cursor: QXL_CURSOR_MOVE coordinates match");

    check(d.base.hw_cursor_move(&d.base, 320, 240, false), "QXL cursor: hide");
    check(emu.cursor_hides == 1u && !emu.cursor_visible, "QXL cursor: QXL_CURSOR_HIDE executed");

    // Re-show re-emits QXL_CURSOR_SET
    check(d.base.hw_cursor_move(&d.base, 400, 300, true), "QXL cursor: re-show");
    check(emu.cursor_sets == 2u && emu.cursor_visible && emu.cursor_x == 400 && emu.cursor_y == 300,
          "QXL cursor: re-show emitted QXL_CURSOR_SET at new pos");
}

} // namespace

int main() {
    test_init_and_modeset();
    test_2d_ring_fills_and_copies();
    test_cursor_ring();
    printf("qemu-qxl host test: %d checks, %d failures\n", g_checks, g_fails);
    return g_fails ? 1 : 0;
}
