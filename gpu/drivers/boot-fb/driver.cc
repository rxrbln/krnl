// Generic pre-initialized boot framebuffer driver
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/fb_drv.h"
#include "drivers/boot-fb/de2.h"

namespace fb {
namespace {

FbDev g_boot_fb{};

} // namespace

FbDev* probe_boot_fb(abi::IoRing& ring) {
    abi::FbBootInfo info{};
    auto request = [&](uint32_t len) {
        return usr::ring_call(ring, usr::make_sqe(abi::OpCode::kDevMap, 0,
                                                  reinterpret_cast<uintptr_t>(&info), len, 6, 111));
    };
    int32_t rc = request(sizeof(info));
    if (rc == abi::kErrInval) rc = request(offsetof(abi::FbBootInfo, scanout_dma));
    if (rc == abi::kErrInval) rc = request(offsetof(abi::FbBootInfo, fb_dma));
    if (rc) return nullptr;
    if (info.present == 0 || info.fb_va == 0 || info.width == 0 || info.height == 0) {
        return nullptr;
    }
    g_boot_fb = FbDev{};
    g_boot_fb.name = "boot-fb";
    g_boot_fb.hw_present = true;
    g_boot_fb.width = info.width;
    g_boot_fb.height = info.height;
    g_boot_fb.pitch = info.pitch;
    g_boot_fb.bpp = info.bpp;
    g_boot_fb.pixels = reinterpret_cast<volatile uint32_t*>(static_cast<uintptr_t>(info.fb_va));
    g_boot_fb.fb_bytes = info.mapped_bytes;
    g_boot_fb.fb_dma = info.fb_dma;
    if (info.scanout_dma) de2::attach(ring, g_boot_fb, info.scanout_dma, info.scanout_span,
                                      info.scanout_count ? info.scanout_count : 2);
    return &g_boot_fb;
}

} // namespace fb
