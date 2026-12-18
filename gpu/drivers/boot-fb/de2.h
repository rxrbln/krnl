// Allwinner A64 Display Engine 2.0, inherited HDMI scanout
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "abi/platform.h"
#include "common/klog.h"
#include "drivers/fb_drv.h"

namespace fb::de2 {

// DE2.0 specification §5.10.6 and §5.10.8. U-Boot routes mixer 1's
// first UI channel to blender input 0. Leave timing and routing intact.
struct Mixer {
    static constexpr uint32_t kControl = 0, kDoubleBuffer = 8, kSize = 12;
    static constexpr uint32_t kBlend = 0x1000, kRoute = 0x1080, kOutput = 0x108c, kOutControl = 0x10fc;
    static constexpr uint32_t kUi = 0x3000, kAddress = kUi + 0x10, kHigh = kUi + 0x80, kOverlay = kUi + 0x88;
    static constexpr uint32_t kXrgb8888 = 4u << 8;

    volatile uint32_t* regs;
    abi::IoRing* ring;
    bool failed;

    uint32_t read(uint32_t offset) const { return abi::le32_to_cpu(regs[offset / 4]); }
    void write(uint32_t offset, uint32_t value) { regs[offset / 4] = abi::cpu_to_le32(value); }

    bool idle() const {
        for (unsigned ms = 0; ms < 100; ++ms) {
            if (!(read(kDoubleBuffer) & 1u)) return true;
            usr::sleep_ms(*ring, 1);
        }
        return !(read(kDoubleBuffer) & 1u);
    }

    bool matches(const FbDev& fb, uint64_t spare, uint32_t span) const {
        const uint32_t size = (fb.width - 1) | ((fb.height - 1) << 16);
        if (!idle() || !(read(kControl) & 1u) || read(kSize) != size ||
            (read(kBlend) & 0x1f00u) != 0x100u || (read(kRoute) & 15u) != 1 ||
            read(kOutput) != size || (read(kOutControl) & 2u) ||
            read(kUi) != (kXrgb8888 | 1u) || read(kUi + 4) != size || read(kUi + 8) ||
            read(kUi + 12) != fb.pitch || (read(kHigh) & 0xffu) || read(kOverlay) != size)
            return false;
        for (unsigned layer = 1; layer < 4; ++layer)
            if (read(kUi + 32 * layer) & 1u) return false;
        // A previous gpu-srv can have exited while scanning out a spare.
        const uint32_t addr = read(kAddress);
        return addr == fb.fb_dma || addr == spare || addr == spare + span;
    }

    // The mixer latches shadow registers at a frame boundary. Even a
    // non-vsync request cannot release the old frame before that latch.
    bool latch(uint32_t addr) {
#if defined(__aarch64__)
        asm volatile("dsb oshst" ::: "memory");
#endif
        write(kAddress, addr);
        write(kDoubleBuffer, 1);
        return idle() && read(kAddress) == addr;
    }

    bool show(const FbDev& fb, uint32_t offset) {
        if (offset && (failed || (offset != fb.fb_bytes && offset != fb.fb_bytes + fb.scanout_span))) return false;
        const uint32_t addr = offset ? fb.scanout_dma + offset - fb.fb_bytes : fb.fb_dma;
        if (latch(addr)) return true;
        failed = true;
        // Limit recovery to the known firmware plane. Never point a stuck
        // mixer at a new buffer or change its clocks, route or timing.
        const bool restored = latch(fb.fb_dma);
        usr::KlogLine(*ring).s("[de2] latch timeout, boot scanout restored=").u(restored);
        return !offset && restored;
    }
};

inline Mixer mixer{};

inline void attach(abi::IoRing& ring, FbDev& fb, uint64_t spare, uint32_t span) {
    constexpr uint64_t limit = 1ULL << 32;
    if (!fb.fb_dma || !spare || fb.bpp != 32 || fb.width > 4096 || fb.height > 2160 || fb.pitch != fb.width * 4 ||
        fb.fb_bytes != ((uint64_t{fb.pitch} * fb.height + 4095u) & ~4095ULL) ||
        span < fb.fb_bytes || span > (limit - fb.fb_bytes) / 2 || ((fb.fb_dma | spare | span) & 4095u) ||
        fb.fb_dma > limit - fb.fb_bytes || spare > limit - 2 * span ||
        (spare < fb.fb_dma + fb.fb_bytes && spare + 2 * span > fb.fb_dma)) return;

    for (uint32_t i = 0;; ++i) {
        abi::PlatformDevInfo info{};
        auto sqe = usr::make_sqe(abi::OpCode::kDevMap, 0, reinterpret_cast<uintptr_t>(&info),
                                 sizeof(info), abi::kDevMapPlatform, 112);
        sqe.aux[0] = i;
        const int32_t rc = usr::ring_call(ring, sqe);
        if (rc == abi::kErrNoEnt) return;
        if (rc || info.kind != abi::kPlatformA64De2Mixer1) continue;
        if (!info.mmio_va || info.mmio_size < Mixer::kOverlay + 4) return;
        mixer = {reinterpret_cast<volatile uint32_t*>(static_cast<uintptr_t>(info.mmio_va)), &ring, false};
        // A no-change commit also verifies DBUFFER clears before we lend
        // either frame to a client. Reclaim the boot image on service reload.
        if (!mixer.matches(fb, spare, span) || !mixer.latch(fb.fb_dma)) {
            usr::KlogLine(ring).s("[de2] incompatible boot scanout or latch timeout");
            return;
        }
        fb.scanout_dma = spare;
        fb.scanout_span = span;
        fb.vram_bytes = fb.fb_bytes + 2 * span;
        fb.hw_set_scanout = [](FbDev* self, uint32_t off, bool) { return mixer.show(*self, off); };
        usr::KlogLine(ring).s("[de2] mixer 1 HDMI page flips enabled");
        return;
    }
}

} // namespace fb::de2
