// Allwinner A64 Display Engine 2.0, inherited HDMI scanout
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "abi/platform.h"
#include "common/klog.h"
#include "drivers/common/sunxi_de2.h"
#include "drivers/fb_drv.h"

namespace fb::de2 {

// DE2.0 specification §5.10.6 and §5.10.8. U-Boot routes mixer 1's
// first UI channel to blender input 0. Leave timing and routing intact.
struct Mixer {
    static constexpr uint32_t kControl = sunxi_de2::kGlbCtl;
    static constexpr uint32_t kDoubleBuffer = sunxi_de2::kGlbDbuffer;
    static constexpr uint32_t kSize = sunxi_de2::kGlbSize;
    static constexpr uint32_t kBlend = sunxi_de2::kBldFillCtl;
    static constexpr uint32_t kRoute = sunxi_de2::kBldRoute;
    static constexpr uint32_t kOutput = sunxi_de2::kBldOutSize;
    static constexpr uint32_t kOutControl = sunxi_de2::kBldOutCtl;
    static constexpr uint32_t kUi = sunxi_de2::kUiBase;
    static constexpr uint32_t kAddress = sunxi_de2::kUiTopLaddr;
    static constexpr uint32_t kHigh = sunxi_de2::kUiTopHaddr;
    static constexpr uint32_t kOverlay = sunxi_de2::kUiOvlSize;
    static constexpr uint32_t kXrgb8888 = sunxi_de2::kXrgb8888;

    volatile uint32_t* regs;
    abi::IoRing* ring;
    bool failed;
    bool queued = false;
    uint32_t queued_offset = 0;
    bool (*restore_overlay)(void*) = nullptr;
    void* overlay_ctx = nullptr;

    uint32_t read(uint32_t offset) const { return sunxi_de2::rd32(regs, offset); }
    void write(uint32_t offset, uint32_t value) { sunxi_de2::wr32(regs, offset, value); }

    bool idle() const {
        return sunxi_de2::wait_dbuffer_idle(regs, ring, 100u);
    }

    bool frame(unsigned slot, abi::ScanoutOp op, uint64_t& address) {
        uint64_t dma = 0;
        auto sqe = usr::make_sqe(abi::OpCode::kDevMap, 0, reinterpret_cast<uintptr_t>(&dma),
                                 sizeof(dma), abi::kDevMapScanout, 112);
        sqe.aux[0] = slot;
        sqe.aux[1] = static_cast<uint32_t>(op);
        if (usr::ring_call(*ring, sqe)) return false;
        address = op == abi::ScanoutOp::Release ? 0 : dma;
        return true;
    }

    bool resize(FbDev& fb, unsigned slot, bool acquire) {
        auto& dma = fb.scanout_extra[slot];
        if (failed || acquire == bool(dma)) return false;
        // Never return pages while the mixer could still be reading them.
        if (!acquire && (!idle() || read(kAddress) == dma)) return false;
        return frame(slot, acquire ? abi::ScanoutOp::Acquire : abi::ScanoutOp::Release, dma);
    }

    bool matches(const FbDev& fb, uint64_t spare, uint32_t span, uint32_t count) const {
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
        return addr == fb.fb_dma || (addr && (addr == fb.scanout_extra[0] || addr == fb.scanout_extra[1])) ||
               (addr >= spare && addr < spare + count * span && (addr - spare) % span == 0);
    }

    // The mixer latches shadow registers at a frame boundary. Even a
    // non-vsync request cannot release the old frame before that latch.
    void submit(uint32_t addr) {
        sunxi_de2::commit_scanout(regs, addr, false);
    }

    bool latch(uint32_t addr) {
        submit(addr);
        return idle() && read(kAddress) == addr;
    }

    bool valid(const FbDev& fb, uint32_t off) const {
        return !failed && off >= fb.fb_bytes && off < fb.vram_bytes && fb.scanout_address(off - fb.fb_bytes);
    }

    bool queue(const FbDev& fb, uint32_t off) {
        if (failed || queued || (off && !valid(fb, off))) return false;
        if (restore_overlay && !restore_overlay(overlay_ctx)) return false;
        queued_offset = off;
        queued = true;
        submit(off ? fb.scanout_address(off - fb.fb_bytes) : fb.fb_dma);
        return true;
    }

    bool show(const FbDev& fb, uint32_t offset) {
        if (offset && !valid(fb, offset)) return false;
        if (restore_overlay && !restore_overlay(overlay_ctx)) return false;
        const uint32_t addr = offset ? fb.scanout_address(offset - fb.fb_bytes) : fb.fb_dma;
        const bool submitted = queued && queued_offset == offset;
        queued = false;
        if (submitted ? idle() && read(kAddress) == addr : latch(addr)) return true;
        failed = true;
        // Limit recovery to the known firmware plane. Never point a stuck
        // mixer at a new buffer or change its clocks, route or timing.
        const bool restored = latch(fb.fb_dma);
        usr::KlogLine(*ring).s("[de2] latch timeout, boot scanout restored=").u(restored);
        return !offset && restored;
    }
};

inline Mixer mixer{};

inline void attach(abi::IoRing& ring, FbDev& fb, uint64_t spare, uint32_t span, uint32_t count) {
    constexpr uint64_t limit = 1ULL << 32;
    if ((count < 2 || count > 4) || !fb.fb_dma || !spare || fb.bpp != 32 || fb.width > 4096 || fb.height > 2160 || fb.pitch != fb.width * 4 ||
        fb.fb_bytes != ((uint64_t{fb.pitch} * fb.height + 4095u) & ~4095ULL) ||
        span < fb.fb_bytes || span > (limit - fb.fb_bytes) / count || ((fb.fb_dma | spare | span) & 4095u) ||
        fb.fb_dma > limit - fb.fb_bytes || spare > limit - count * span ||
        (spare < fb.fb_dma + fb.fb_bytes && spare + count * span > fb.fb_dma)) return;

    for (uint32_t i = 0;; ++i) {
        abi::PlatformDevInfo info{};
        auto sqe = usr::make_sqe(abi::OpCode::kDevMap, 0, reinterpret_cast<uintptr_t>(&info),
                                 sizeof(info), abi::kDevMapPlatform, 112);
        sqe.aux[0] = i;
        sqe.aux[1] = abi::kPlatformA64De2Mixer1;
        const int32_t rc = usr::ring_call(ring, sqe);
        if (rc == abi::kErrNoEnt) return;
        if (rc || info.kind != abi::kPlatformA64De2Mixer1) continue;
        if (!info.mmio_va || info.mmio_size < Mixer::kOverlay + 4) return;
        mixer = {reinterpret_cast<volatile uint32_t*>(static_cast<uintptr_t>(info.mmio_va)), &ring, false};
        const bool dynamic = count == 2 && mixer.frame(0, abi::ScanoutOp::Query, fb.scanout_extra[0]) &&
                             mixer.frame(1, abi::ScanoutOp::Query, fb.scanout_extra[1]);
        // A no-change commit also verifies DBUFFER clears before we lend
        // any frame to a client. Reclaim the boot image on service reload.
        if (!mixer.matches(fb, spare, span, count) || !mixer.latch(fb.fb_dma)) {
            usr::KlogLine(ring).s("[de2] incompatible boot scanout or latch timeout");
            return;
        }
        fb.scanout_dma = spare;
        fb.scanout_span = span;
        fb.scanout_count = count;
        if (dynamic) {
            for (unsigned i = 0; i < 2; ++i)
                if (fb.scanout_extra[i]) mixer.resize(fb, i, false);
            fb.hw_scanout_frame = [](FbDev* self, unsigned slot, bool acquire) {
                return mixer.resize(*self, slot, acquire);
            };
        }
        if (count >= 3 || dynamic) {
            fb.hw_queue_scanout = [](FbDev* self, uint32_t off) { return mixer.queue(*self, off); };
            fb.hw_scanout_pending = [](FbDev*) { return (mixer.read(Mixer::kDoubleBuffer) & 1u) != 0; };
        }
        fb.vram_bytes = fb.fb_bytes + (dynamic ? 4 : count) * span;
        fb.hw_set_scanout = [](FbDev* self, uint32_t off, bool) { return mixer.show(*self, off); };
        usr::KlogLine(ring).s("[de2] mixer 1 HDMI page flips enabled");
        return;
    }
}

} // namespace fb::de2
