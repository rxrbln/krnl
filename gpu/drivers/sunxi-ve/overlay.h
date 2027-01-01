// A64 DE2 mixer 1 video plane for full-screen NV12.
// Copyright (C) 2027 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
// Register layout follows the Linux sun4i DE2 VI, VSU and CCSC drivers.

#pragma once
#include "drivers/boot-fb/de2.h"
#include "present.h"

namespace fb::ve {
struct Overlay {
    static constexpr unsigned kVi = 0x2000;
    static constexpr unsigned kAttr = kVi, kY = kVi + 0x18, kUV = kVi + 0x1c;
    static constexpr unsigned kNv12 = (8u << 8) | 1;
    static constexpr unsigned none = gpu::video::Decoder::sessions;
    volatile uint32_t* scaler{};
    volatile uint32_t* csc{};
    unsigned owner = none, bank{};
    uint64_t surface{};
    bool failed{};
    uint32_t scanning{}, copied{}, direct{};
    gpu::video::FrameInfo config{};
    // Separate bursts of uncached reads and writes on the copy fallback.
    alignas(16) uint8_t tile[8192];

    bool attach(abi::IoRing& ring, unsigned index, const FbDev& fb) {
        if (!fb.scanout_dma || !fb.hw_set_scanout || fb.hw_vram_free || !de2::mixer.regs) return false;
        auto region = [&](unsigned n, uint64_t pa) -> volatile uint32_t* {
            abi::PlatformDevInfo info{};
            auto req = usr::make_sqe(abi::OpCode::kDevMap, 0, reinterpret_cast<uintptr_t>(&info),
                                     sizeof(info), abi::kDevMapPlatform, 0);
            req.aux[0] = index;
            req.aux[1] = abi::kPlatformA64Ve;
            req.aux[2] = n;
            if (usr::ring_call(ring, req) || info.mmio_phys != pa || info.mmio_size != 4096) return nullptr;
            return reinterpret_cast<volatile uint32_t*>(uintptr_t(info.mmio_va));
        };
        scaler = region(1, 0x01220000);
        csc = region(2, 0x012a0000);
        return scaler && csc;
    }

    static uint32_t dimensions(uint32_t w, uint32_t h) { return ((h - 1) << 16) | (w - 1); }

    void setup(const gpu::video::nv12::Params& p, const gpu::video::FrameInfo& h) {
        auto& m = de2::mixer;
        const uint32_t in = dimensions(h.visible_width, h.visible_height);
        m.write(kVi + 4, in);
        m.write(kVi + 8, 0);
        m.write(kVi + 12, h.width);
        m.write(kVi + 16, h.width);
        m.write(kVi + 0xe8, in);
        for (unsigned r = 0xf0; r < 0x100; r += 4) m.write(kVi + r, 0); // no coarse scaling

        // 4:2:0 requires the chroma scaler even at native resolution.
        auto scale = [&](unsigned off, uint32_t v) { sunxi_de2::wr32(scaler, off, v); };
        scale(0x40, dimensions(p.w, p.h));
        scale(0x80, in);
        scale(0x88, p.dx);
        scale(0x8c, p.dy);
        scale(0x90, 0);
        scale(0x98, 0);
        scale(0xc0, dimensions(h.visible_width / 2, h.visible_height / 2));
        scale(0xc8, p.dx / 2);
        scale(0xcc, p.dy / 2);
        scale(0xd0, 0);
        scale(0xd8, 0u - (1u << 18)); // vertically centered chroma
        // Bilinear filter, 32 phases. Central taps add up to 64.
        for (unsigned i = 0; i < 32; ++i) {
            const unsigned a = 64 - i * 2, b = i * 2;
            for (unsigned base = 0x200; base <= 0x600; base += 0x400) {
                scale(base + 4 * i, a << 24);
                scale(base + 0x100 + 4 * i, b);
                scale(base + 0x200 + 4 * i, (a << 8) | (b << 16));
            }
        }
        scale(0, 0x11); // coefficient ready and enable
        auto matrix = [&](unsigned i, int u, int v) {
            const unsigned base = 0x10 + i * 16;
            sunxi_de2::wr32(csc, base, p.gain);
            sunxi_de2::wr32(csc, base + 4, u);
            sunxi_de2::wr32(csc, base + 8, v);
            sunxi_de2::wr32(csc, base + 12, 512 - int(p.gain * p.bias) - 128 * (u + v));
        };
        matrix(0, 0, p.rv);
        matrix(1, p.gu, p.gv);
        matrix(2, p.bu, 0);
        sunxi_de2::wr32(csc, 0, 1);
    }

    bool restore() {
        if (owner == none) return !failed;
        auto& m = de2::mixer;
        // Keep the inherited UI channel and its address intact throughout.
        // Even after a lost latch request, queue the UI for the next vblank.
        m.write(de2::Mixer::kRoute, 1);
        m.write(kAttr, 0);
        sunxi_de2::wr32(scaler, 0, 0);
        sunxi_de2::wr32(csc, 0, 0);
        sunxi_de2::dma_fence();
        m.write(de2::Mixer::kDoubleBuffer, 1);
        if (!m.idle() || m.read(de2::Mixer::kRoute) != 1 || (m.read(kAttr) & 1)) {
            failed = true;
            m.restore_overlay = nullptr;
            m.overlay_ctx = nullptr;
            usr::KlogLine(*m.ring).s("[sunxi-ve] UI restore latch timeout");
            return false;
        }
        usr::KlogLine(*m.ring).s("[sunxi-ve] overlay direct=").u(direct).s(" copied=").u(copied);
        scanning = direct = copied = 0;
        owner = none;
        surface = 0;
        m.restore_overlay = nullptr;
        m.overlay_ctx = nullptr;
        return true;
    }

    int32_t show(FbDev& fb, unsigned stream, const uint8_t* src, const gpu::video::Output& out,
                 const gpu::video::FrameInfo& h, uint32_t address = 0) {
        auto& m = de2::mixer;
        if (!scaler || !csc || failed || m.failed || m.queued) return abi::kErrNotImpl;
        if (owner != none && (owner != stream || out.gpu != surface)) return abi::kErrBusy;
        // An IDR can change the pitch, bank layout or color conversion.
        // Stop scanning the old banks before reusing any part of them.
        if (owner != none && (config.width != h.width || config.height != h.height ||
            config.visible_width != h.visible_width || config.visible_height != h.visible_height ||
            config.matrix != h.matrix || config.full_range != h.full_range) && !restore()) return abi::kErrIo;
        // A single permanent, pre-reserved DE2 spare holds two fallback NV12 frames.
        // Never point the display at reclaimable decoder or process pages.
        const unsigned ybytes = h.width * h.height;
        const unsigned frame_bytes = ybytes + ybytes / 2;
        const unsigned span = (frame_bytes + 4095u) & ~4095u;
        if (out.gpu < fb.fb_bytes || out.width != fb.width || out.height != fb.height ||
            out.pitch != fb.pitch || 2ull * span > fb.fb_bytes || !fb.scanout_span ||
            out.gpu - fb.fb_bytes >= fb.scanout_span * fb.scanout_count) return abi::kErrNotImpl;
        const uint64_t pa = fb.scanout_address(out.gpu - fb.fb_bytes);
        if (!pa || pa + 2ull * span > (1ull << 32) || !m.idle() || m.read(de2::Mixer::kAddress) == pa)
            return abi::kErrBusy;
        if (owner == none) {
            if (m.read(de2::Mixer::kRoute) != 1 || (m.read(de2::Mixer::kBlend) & 0x1f00) != 0x100 ||
                m.read(sunxi_de2::kBldChIsize0) != dimensions(fb.width, fb.height) ||
                m.read(sunxi_de2::kBldChOff0) || (m.read(kVi + 0xd0) & 255) || (m.read(kVi + 0xd4) & 255) ||
                (sunxi_de2::rd32(scaler, 0) & 1) || (sunxi_de2::rd32(csc, 0) & 1)) return abi::kErrBusy;
            for (unsigned l = 0; l < 4; ++l) if (m.read(kVi + l * 0x30) & 1) return abi::kErrBusy;
            gpu::video::nv12::Params p{};
            if (!gpu::video::nv12::setup(p, out.width, out.height, out.pitch, h.visible_width,
                h.visible_height, h.width, ybytes, h.matrix, h.full_range) || p.w != fb.width || p.h != fb.height ||
                h.visible_width > fb.width || h.visible_height > fb.height) return abi::kErrNotImpl;
            setup(p, h);
            config = h;
            owner = stream;
            surface = out.gpu;
            bank = 0;
        }
        uint32_t addr = address;
        if (address) {
            ++direct;
        } else {
            auto* dst = reinterpret_cast<uint8_t*>(const_cast<uint32_t*>(fb.pixels)) + surface + bank * span;
            for (unsigned pos = 0; pos < frame_bytes;) {
                const unsigned left = frame_bytes - pos;
                const unsigned n = left < sizeof(tile) ? left : sizeof(tile);
                Rows::stage(tile, src + pos, n);
                Rows::stage(dst + pos, tile, n);
                pos += n;
            }
            addr = uint32_t(pa + bank * span);
            bank ^= 1;
            ++copied;
        }
        sunxi_de2::dma_fence();
        m.write(kY, addr);
        m.write(kUV, addr + ybytes);
        m.write(kAttr, kNv12);
        m.write(de2::Mixer::kRoute, 0); // input 0 from VI, UI remains configured but hidden
        m.write(de2::Mixer::kDoubleBuffer, 1);
        if (!m.idle() || m.read(kY) != addr || m.read(de2::Mixer::kRoute) != 0) {
            restore();
            return abi::kErrIo;
        }
        // DE2 has latched this frame. Only now may VE recycle the last one.
        m.restore_overlay = [](void* p) { return static_cast<Overlay*>(p)->restore(); };
        m.overlay_ctx = this;
        scanning = address;
        return 0;
    }
};
} // namespace fb::ve
