// Host unit test for Rockchip VOP2 (RK3588 / RK3568) display scanout, VP discovery, window adoption & page flip
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "fake-kernel.h"
#include "drivers/rockchip-vop/driver.cc"

#include <cstring>

namespace {

alignas(4096) uint32_t g_mmio[0x4000 / 4];

void test_vop2_rk3588() {
    std::memset(g_mmio, 0, sizeof(g_mmio));
    // RK3588 VOP2 VERSION_INFO at +0x0004
    g_mmio[0x0004 / 4] = 0x40176786u;
    // VP0 & VP1 in standby (bit 31), VP2 active with 1920x1080 timings
    g_mmio[(0x0C00 + 0x00) / 4] = 1u << 31;
    g_mmio[(0x0D00 + 0x00) / 4] = 1u << 31;
    g_mmio[(0x0E00 + 0x00) / 4] = 0u; // VP2 active
    // Htotal=2200, HS=44; Hact: 192..2112 (1920)
    g_mmio[(0x0E00 + 0x48) / 4] = (2200u << 16) | 44u;
    g_mmio[(0x0E00 + 0x4C) / 4] = (192u << 16) | 2112u;
    // Vtotal=1125, VS=5; Vact: 41..1121 (1080)
    g_mmio[(0x0E00 + 0x50) / 4] = (1125u << 16) | 5u;
    g_mmio[(0x0E00 + 0x54) / 4] = (41u << 16) | 1121u;
    // OVL_PORT_SEL: route Esmart1 (bits 27:26) to VP2 (2)
    g_mmio[0x0608 / 4] = (2u << 26);
    // Mark Esmart1 REGION0_CTRL enabled (0x1A00 + 0x10)
    g_mmio[(0x1A00 + 0x10) / 4] = 1u;

    abi::IoRing ring{};
    usr::ring_init(ring);
    abi::PlatformDevInfo dev{};
    dev.kind = abi::kPlatformRkVop;
    dev.mmio_va = reinterpret_cast<uintptr_t>(g_mmio);
    dev.mmio_size = sizeof(g_mmio);
    std::strcpy(dev.compat, "rockchip,rk3588-vop");

    fb::FbDev* fbdev = fb::probe_rk_vop(ring, dev);
    CHECK(fbdev != nullptr);
    CHECK(std::strcmp(fbdev->name, "rockchip-vop2") == 0);
    CHECK(fbdev->hw_set_scanout != nullptr);
    CHECK(fbdev->hw_set_mode != nullptr);
    CHECK(fbdev->hw_get_modes != nullptr);
    CHECK(fbdev->bpp == 32u);
    CHECK(fbdev->fb_dma != 0u);

    // Adopted Esmart1 on VP2: check YRGB_MST, REG_CFG_DONE (GLB | VP2 | VP2<<16)
    CHECK(g_mmio[(0x1A00 + 0x14) / 4] == uint32_t(fbdev->fb_dma));
    CHECK(g_mmio[0x0000 / 4] == ((1u << 15) | (1u << 2) | (1u << 18)));

    // Verify hw_get_modes reads live 1920x1080 VP2 timings
    gpu::Vec<abi::DrmModeInfo> modes;
    fbdev->hw_get_modes(fbdev, modes);
    CHECK(modes.size() == 1u);
    CHECK(modes[0].width == 1920u && modes[0].height == 1080u);
    CHECK(modes[0].htotal == 2200u && modes[0].vtotal == 1125u);

    // Verify hw_set_mode switches to 320x200x32 and commits to Esmart1
    CHECK(fbdev->hw_set_mode(fbdev, 320u, 200u, 32u));
    CHECK(fbdev->width == 320u && fbdev->height == 200u);
    CHECK(g_mmio[(0x1A00 + 0x20) / 4] == ((199u << 16) | 319u)); // ACT_INFO
    CHECK(g_mmio[(0x1A00 + 0x24) / 4] == ((199u << 16) | 319u)); // DSP_INFO

    // Verify page flip (hw_set_scanout) updates YRGB_MST + REG_CFG_DONE
    g_mmio[0x0000 / 4] = 0u;
    CHECK(fbdev->hw_set_scanout(fbdev, 4096u, false));
    CHECK(g_mmio[(0x1A00 + 0x14) / 4] == uint32_t(fbdev->fb_dma + 4096u));
    CHECK(g_mmio[0x0000 / 4] == ((1u << 15) | (1u << 2) | (1u << 18)));

    // Verify status string includes vop2_vp=2 win=esmart1
    gpu::Vec<char> st;
    fbdev->hw_status(fbdev, st);
    (void)st.push('\0');
    CHECK(std::strstr(st.data(), "vop2_vp=2") != nullptr);
    CHECK(std::strstr(st.data(), "win=esmart1") != nullptr);
}

} // namespace

int main() {
    test_vop2_rk3588();
    return fake::result("rockchip-vop2");
}
