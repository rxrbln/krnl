// Host ASan+UBSan unit test for XGI Volari (Z7/Z9/Z11 2D + V3/V3XT/V5/V8 3D)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/xgi-volari/test/emu.h"
#include "drivers/xgi-volari/driver.cc"
#include "drivers/xgi-volari/volari_3d.cc"

#include <stdio.h>
#include <stdlib.h>

namespace usr {
void* malloc(size_t n) { return ::malloc(n); }
void free(void* p) { ::free(p); }
} // namespace usr
namespace i2c {
void udelay(unsigned) {}
} // namespace i2c

#define CHECK(cond)                                                                                \
    do {                                                                                           \
        if (!(cond)) {                                                                             \
            fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);                        \
            exit(1);                                                                               \
        }                                                                                          \
    } while (0)

static void test_volari_v8_2d_3d_cursor() {
    using namespace fb::volari;
    Emu emu;
    emu.init(32u << 20);
    g_emu = &emu;

    fb::FbDev* dev = attach(nullptr, abi::kPciDevXgiVolariV, reinterpret_cast<uintptr_t>(emu.vram.data()),
                            emu.vram.size(), 0x10000u, emu.make_io(), false);
    CHECK(dev != nullptr);
    CHECK(dev->hw_present && dev->hw_2d_accel && dev->hw_3d_accel && dev->hw_cursor);
    CHECK(dev->width == 1024u && dev->height == 768u && dev->depth() == 32u);
    CHECK(emu.unlocked);
    CHECK(emu.qbase == (32u << 20) - kQueueBytes);

    // Modeset to 800x600 at 8, 16, 32 bpp
    CHECK(dev->hw_set_mode(dev, 800, 600, 8));
    CHECK(dev->depth() == 8u && emu.dac[0xE0 * 3] == 0x3Fu);
    CHECK(dev->hw_set_mode(dev, 800, 600, 16));
    CHECK(dev->depth() == 16u);
    CHECK(dev->hw_set_mode(dev, 800, 600, 32));
    CHECK(dev->depth() == 32u && dev->pitch == 3200u);

    // 2D command queue fill & overlapping copy
    CHECK(dev->hw_fill_rect(dev, 0, 800, 10, 20, 40, 30, 0x00112233u));
    CHECK(dev->hw_fill_rect(dev, 0, 800, 10, 20, 8, 8, 0x00AABBCCu));
    CHECK(dev->hw_blit_2d(dev, 0, 0, 800, 14, 24, 10, 20, 20, 20));
    const uint64_t f1 = dev->hw_fence(dev);
    CHECK(f1 != 0u && dev->hw_fence_passed(dev, f1));
    CHECK(emu.ops_2d_fill == 2u && emu.ops_2d_copy == 1u);
    CHECK(emu.read_vram_px(0, 3200, 4, 14, 24) == 0x00AABBCCu);
    CHECK(emu.read_vram_px(0, 3200, 4, 21, 31) == 0x00AABBCCu);
    CHECK(emu.read_vram_px(0, 3200, 4, 22, 32) == 0x00112233u);

    // 64x64 ARGB HW cursor
    uint32_t cursor[64 * 64]{};
    cursor[0] = 0xFF123456u;
    CHECK(dev->hw_cursor_set(dev, cursor, 5, 7));
    CHECK(dev->hw_cursor_move(dev, 200, 150, true));
    CHECK((emu.curs_ctrl & kCursEnArgb64) != 0u);
    CHECK((emu.curs_x & 0x0FFFu) == 195u && (emu.curs_y & 0x0FFFu) == 143u);
    CHECK(emu.read_vram_px(dev_of(dev).cursor_off, 256, 4, 0, 0) == 0xFF123456u);
    CHECK(dev->hw_cursor_move(dev, 200, 150, false));
    CHECK((emu.curs_ctrl & kCursEnArgb64) == 0u);

    // 3D: pipe_caps, texture upload/readback, pipe_clear, and draw_tris rasterization
    abi::PipeCaps caps{};
    dev->pipe_caps(dev, caps);
    CHECK(caps.level == static_cast<uint32_t>(abi::PipeLevel::kFixed));
    CHECK((caps.features & abi::kPipeFeatHw) != 0u && caps.max_tex_size == 2048u);

    pipe::Texture tex{};
    tex.target = PipeTexTarget::k2D;
    tex.fmt = PipeFmt::kB8G8R8A8Unorm;
    tex.width = 16;
    tex.height = 16;
    tex.depth = 1;
    tex.levels = 1;
    tex.samples = 1;
    tex.mem.vram = 4u << 20;
    const uint64_t tsz = dev->pipe_tex_size(dev, tex);
    CHECK(tsz == 16u * 16u * 4u);
    tex.mem.size = tsz;
    uint32_t tsrc[16 * 16], tdst[16 * 16]{};
    for (uint32_t i = 0; i < 256u; ++i) tsrc[i] = 0xFF000000u | (i * 0x010101u);
    CHECK(dev->pipe_tex_write(dev, tex, 0, 0, 0, 0, 16, 16, tsrc));
    CHECK(dev->pipe_tex_read(dev, tex, 0, 0, 0, 0, 16, 16, tdst));
    CHECK(memcmp(tsrc, tdst, sizeof(tsrc)) == 0);

    // Render target at VRAM offset 0x200000 (64x64 BGRA8888)
    pipe::State st{};
    st.ncolor = 1;
    st.color[0].mem.vram = 0x200000u;
    st.color[0].mem.size = 64u * 64u * 4u;
    st.color[0].fmt = PipeFmt::kB8G8R8A8Unorm;
    st.color[0].width = 64;
    st.color[0].height = 64;
    st.color[0].pitch = 64u * 4u;
    st.color[0].samples = 1;
    st.color[0].layers = 1;
    st.blend[0].color_mask = 0xFu;

    pipe::Clear clr{};
    clr.mask = abi::kPipeClearColor | abi::kPipeClearNoMasks;
    clr.color[0] = 0.0f;
    clr.color[1] = 0.0f;
    clr.color[2] = 1.0f;
    clr.color[3] = 1.0f;
    CHECK(dev->pipe_clear(dev, st, clr));
    dev->hw_wait_idle(dev);
    CHECK(emu.read_vram_px(0x200000u, 256, 4, 32, 32) == 0xFF0000FFu);

    // Emit a red triangle covering (10,10)-(50,10)-(10,50) through draw_tris
    fb::tnl::Batch batch{};
    batch.fill = true;
    batch.verts = 3;
    batch.stride = sizeof(fb::tnl::Vertex) / sizeof(float);
    fb::tnl::Vertex verts[3]{};
    verts[0].x = 10.0f; verts[0].y = 10.0f; verts[0].z = 0.5f; verts[0].rhw = 1.0f; verts[0].argb = 0xFFFF0000u;
    verts[1].x = 50.0f; verts[1].y = 10.0f; verts[1].z = 0.5f; verts[1].rhw = 1.0f; verts[1].argb = 0xFFFF0000u;
    verts[2].x = 10.0f; verts[2].y = 50.0f; verts[2].z = 0.5f; verts[2].rhw = 1.0f; verts[2].argb = 0xFFFF0000u;
    batch.data = reinterpret_cast<const float*>(verts);

    CHECK(dev->draw_tris(dev, st, batch));
    const uint64_t f2 = dev->hw_fence(dev);
    CHECK(dev->hw_fence_passed(dev, f2));
    CHECK(emu.ops_3d_bursts >= 1u && emu.ops_3d_tris == 1u);
    CHECK(emu.read_vram_px(0x200000u, 256, 4, 20, 20) == 0xFFFF0000u); // inside triangle -> red
    CHECK(emu.read_vram_px(0x200000u, 256, 4, 45, 45) == 0xFF0000FFu); // outside triangle -> clear blue
}

static void test_volari_z9_2d_only() {
    using namespace fb::volari;
    Emu emu;
    emu.init(8u << 20);
    g_emu = &emu;

    fb::FbDev* dev = attach(nullptr, abi::kPciDevXgiVolariZ, reinterpret_cast<uintptr_t>(emu.vram.data()),
                            emu.vram.size(), 0x10000u, emu.make_io(), false);
    CHECK(dev != nullptr);
    CHECK(dev->hw_present && dev->hw_2d_accel && !dev->hw_3d_accel);
    CHECK(dev->draw_tris == nullptr);
    CHECK(dev->hw_fill_rect(dev, 0, dev->width, 0, 0, 16, 16, 0x0000FF00u));
    dev->hw_wait_idle(dev);
    CHECK(emu.ops_2d_fill == 1u);
}

int main() {
    test_volari_v8_2d_3d_cursor();
    test_volari_z9_2d_only();
    printf("xgi-volari host tests passed!\n");
    return 0;
}
