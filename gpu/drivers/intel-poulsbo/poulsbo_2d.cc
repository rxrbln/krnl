// intel-poulsbo: poulsbo_2d
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "poulsbo_internal.h"

namespace fb::poulsbo {


bool psb_hw_blit_2d(FbDev* self, uint32_t dst_vram_off, uint32_t src_vram_off, uint32_t pitch_px,
                    uint32_t dx, uint32_t dy, uint32_t sx, uint32_t sy, uint32_t w, uint32_t h) {
    auto* d = reinterpret_cast<PoulsboDev*>(self);
    if (!d->sgx_vram_mapped || !d->sgx.twod_ready() || pitch_px == 0u) return false;
    const uint32_t pitch_bytes = pitch_px * 4u;
    if (static_cast<uint64_t>(dst_vram_off) + static_cast<uint64_t>(dy + h) * pitch_bytes > d->sgx_mapped_bytes) {
        return false;
    }
    if (static_cast<uint64_t>(src_vram_off) + static_cast<uint64_t>(sy + h) * pitch_bytes > d->sgx_mapped_bytes) {
        return false;
    }
    return d->sgx.twod_copy(dst_vram_off, pitch_bytes, src_vram_off, pitch_bytes, dx, dy, sx, sy, w, h, 4u);
}

bool psb_hw_fill_area(FbDev* self, const Area& dst, uint32_t w, uint32_t h, uint32_t bytes, uint32_t pixel) {
    auto* d = reinterpret_cast<PoulsboDev*>(self);
    if (!d->sgx_vram_mapped || !d->sgx.twod_ready()) return false;
    if (dst.off + static_cast<uint64_t>(dst.y + h) * dst.pitch > d->sgx_mapped_bytes) return false;
    return d->sgx.twod_fill(static_cast<uint32_t>(dst.off), dst.pitch, dst.x, dst.y, w, h, bytes, pixel);
}

bool psb_hw_copy_area(FbDev* self, const Area& dst, const Area& src, uint32_t w, uint32_t h, uint32_t bytes) {
    auto* d = reinterpret_cast<PoulsboDev*>(self);
    if (!d->sgx_vram_mapped || !d->sgx.twod_ready()) return false;
    if (dst.off + static_cast<uint64_t>(dst.y + h) * dst.pitch > d->sgx_mapped_bytes) return false;
    if (src.off + static_cast<uint64_t>(src.y + h) * src.pitch > d->sgx_mapped_bytes) return false;
    return d->sgx.twod_copy(static_cast<uint32_t>(dst.off), dst.pitch,
                            static_cast<uint32_t>(src.off), src.pitch,
                            dst.x, dst.y, src.x, src.y, w, h, bytes);
}

// --- Diagnostics Status Hook (/dev/fb0/ctl) ---
void psb_hw_status(FbDev* self, gpu::Vec<char>& out) {
    const auto* d = reinterpret_cast<const PoulsboDev*>(self);
    (void)out.fmt(" pipe=%s gtt_pages=%u", d->active_pipe == Pipe::kB ? "B" : "A", static_cast<uint32_t>(d->vram_pas.size()));
    PsbIo io{d->mmio, d->ring};
    (void)out.fmt(" plane=%08x base=%08x stat=%08x pipeconf=%08x pfit=%08x pp=%08x pwm=%08x fw3=%08x first=%08x", io.rd(kRegDspBCntr),
                  io.rd(kRegDspBAddr), io.rd(pipe_stat_reg(Pipe::kB)), io.rd(kRegPipeBConf), io.rd(kRegPfitCtrl), io.rd(kRegPpStatus),
                  io.rd(kRegBlcPwm), io.rd(kRegFwBlc3), self->pixels[d->scanout_vram_off / 4u]);
    if (d->sdvo.present) {
        (void)out.fmt(" sdvo=%s:%s:%s:%ux%u", d->sdvo.name, d->sdvo.connected ? "conn" : "disc",
                      d->sdvo.enabled ? "on" : "off", d->sdvo.width, d->sdvo.height);
    }
    pvr::sgx::append_status(out, d->sgx, d->sgx_pipe);
    psb_msvdx_status(*d, out);
}

void psb_init_sgx(PoulsboDev& d) {
    if (!d.ring || d.mmio_size <= kPsbSgxOffset + 0x5000u) return;

    pvr::sgx::PlatformOps ops{};
    ops.mmio_base        = d.mmio + kPsbSgxOffset;
    ops.mmio_size        = (d.mmio_size - kPsbSgxOffset < kPsbSgxMaxSize)
                         ? (d.mmio_size - kPsbSgxOffset)
                         : kPsbSgxMaxSize;
    pvr::sgx::ring_host_ops(ops, *d.ring, true);
    ops.delay_us         = psb_sgx_delay_us;

    if (!d.sgx.init(ops)) {
        if (d.ring) usr::KlogLine(*d.ring).s("[poulsbo] PowerVR SGX init failed; falling back to display-only");
        return;
    }

    // Mirror every valid GTT page from BAR3 into the SGX linear surface window (0x80000000+)
    // so CPU, display scanout (GTT), and SGX 2D/3D all share the exact same physical pages.
    if (d.gtt_enabled && d.gtt_va != 0 && d.base.vram_bytes >= 4096u) {
        const uint32_t pages = static_cast<uint32_t>(d.base.vram_bytes >> 12);
        uint32_t mapped = 0u;
        for (uint32_t p = 0; p < pages && p < d.gtt_max_entries; ++p) {
            const uint32_t pte = mmio_r32(d.gtt_va, static_cast<uintptr_t>(p) * 4u);
            if ((pte & kGttPteValid) == 0u) break;
            if (!d.sgx.map_surface_page(p * 4096u, pte & 0xFFFFF000u, false)) break;
            ++mapped;
        }
        if (mapped > 0u) {
            d.sgx.commit_mmu();
            d.sgx_vram_mapped = true;
            d.sgx_mapped_bytes = mapped * 4096u;
        }
    }

    if (d.sgx.twod_ready() && d.sgx_vram_mapped) {
        d.base.hw_2d_accel  = true;
        d.base.hw_fill_rect = psb_hw_fill_rect;
        d.base.hw_blit_2d   = psb_hw_blit_2d;
        d.base.hw_fill_area = psb_hw_fill_area;
        d.base.hw_copy_area = psb_hw_copy_area;
        d.base.hw_info      = "poulsbo-sgx535-2d";
    } else {
        d.base.hw_info      = "poulsbo-sgx535-disp";
    }

    // Bring up SGX535 3D TA/ISP/TSP/USSE pipeline and attach hardware rasterizer to FbDev.
    if (d.sgx.init_3d() && d.sgx_pipe.init(&d.sgx, d.sgx_vram_mapped)) {
        d.sgx_pipe.attach(d.base);
        d.base.hw_info = "poulsbo-sgx535-3d";
    }

    if (d.ring) {
        usr::KlogLine(*d.ring)
            .s("[poulsbo] ").s(d.sgx.core_name())
            .s(" id=0x").x(d.sgx.core_id(), 8)
            .s(" rev=0x").x(d.sgx.core_rev(), 8)
            .s(" twod=").u(d.sgx.twod_ready() ? 1u : 0u)
            .s(" threed=").u(d.sgx.threed_ready() ? 1u : 0u)
            .s(" out=0x").x(d.sgx.self_test_outside(), 8)
            .s(" in=0x").x(d.sgx.self_test_inside(), 8)
            .s(" mapped_kb=").u(d.sgx_mapped_bytes >> 10);
    }
}

} // namespace fb::poulsbo
