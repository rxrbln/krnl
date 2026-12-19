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
void append_str(gpu::Vec<char>& out, const char* s) {
    while (*s) (void)out.push(*s++);
}

void append_u32(gpu::Vec<char>& out, uint32_t v) {
    char buf[16];
    uint32_t n = 0;
    if (v == 0u) {
        buf[n++] = '0';
    } else {
        while (v > 0u) {
            buf[n++] = static_cast<char>('0' + (v % 10u));
            v /= 10u;
        }
    }
    while (n > 0u) (void)out.push(buf[--n]);
}

void append_hex32(gpu::Vec<char>& out, uint32_t v) {
    append_str(out, "0x");
    for (int shift = 28; shift >= 0; shift -= 4) {
        (void)out.push("0123456789abcdef"[(v >> shift) & 0xFu]);
    }
}

void psb_hw_status(FbDev* self, gpu::Vec<char>& out) {
    const auto* d = reinterpret_cast<const PoulsboDev*>(self);
    append_str(out, " pipe=");
    append_str(out, d->active_pipe == Pipe::kB ? "B" : "A");
    append_str(out, " gtt_pages=");
    append_u32(out, d->gtt_valid_pages);
    if (d->sgx.ready()) {
        append_str(out, " sgx=");
        append_str(out, d->sgx.core_name());
        append_str(out, " rev=");
        append_hex32(out, d->sgx.core_rev());
        append_str(out, " twod=");
        append_u32(out, d->sgx.twod_ready() ? 1u : 0u);
        append_str(out, " threed=");
        append_u32(out, d->sgx.threed_ready() ? 1u : 0u);
        append_str(out, " jobs=");
        append_u32(out, d->sgx.twod_jobs());
        append_str(out, " frames=");
        append_u32(out, d->sgx.threed_frames());
        append_str(out, " oom=");
        append_u32(out, d->sgx.threed_ooms());
        if (d->sgx.last_3d_err()) {
            append_str(out, " err3d=");
            append_u32(out, d->sgx.last_3d_err());
        }
        append_str(out, " faults=");
        append_u32(out, d->sgx.fault_count());
        if (d->sgx_pipe.decline_mask()) {
            append_str(out, " dec=");
            append_hex32(out, d->sgx_pipe.decline_mask());
            append_str(out, "/");
            append_hex32(out, d->sgx_pipe.decline_detail());
        }
        if (d->sgx_pipe.prof_frames()) {
            append_str(out, " prof=");
            append_u32(out, d->sgx_pipe.prof_geom_avg_us());
            append_str(out, "(");
            append_u32(out, d->sgx_pipe.prof_vs_avg_us());
            append_str(out, ")/");
            append_u32(out, d->sgx_pipe.prof_tex_avg_us());
            append_str(out, "/");
            append_u32(out, d->sgx_pipe.prof_submit_avg_us());
            append_str(out, "/");
            append_u32(out, d->sgx_pipe.prof_present_avg_us());
            append_str(out, "/");
            append_u32(out, d->sgx_pipe.prof_zup_avg_us());
            append_str(out, " sgx=");
            append_u32(out, d->sgx.prof_ta_avg_us());
            append_str(out, "/");
            append_u32(out, d->sgx.prof_ras_avg_us());
            append_str(out, "/");
            append_u32(out, d->sgx.prof_max_ntemps());
            append_str(out, " wait3d=");
            append_u32(out, d->sgx_pipe.prof_wait3d_avg_us());
            append_str(out, "/");
            append_hex32(out, d->sgx_pipe.prof_wait3d_who());
            append_str(out, " fs=");
            append_u32(out, d->sgx.prof_fast_draws());
            append_str(out, "/");
            append_u32(out, d->sgx.prof_slow_draws());
            append_str(out, "/");
            append_u32(out, d->sgx.prof_rmw_draws());
            append_str(out, " zls=");
            append_u32(out, d->sgx.prof_load_col());
            append_str(out, "/");
            append_u32(out, d->sgx.prof_load_z());
            append_str(out, "/");
            append_u32(out, d->sgx.prof_store_z());
            append_str(out, " rb=");
            append_u32(out, d->sgx.prof_rb_w());
            append_str(out, "x");
            append_u32(out, d->sgx.prof_rb_h());
            append_str(out, " tcl=");
            append_u32(out, d->sgx_pipe.prof_tcl_hw());
            append_str(out, "/");
            append_u32(out, d->sgx_pipe.prof_tcl_sw());
            if (d->sgx.prof_max_vs_insns()) {
                append_str(out, " vs=");
                append_u32(out, d->sgx.prof_max_vs_insns());
                append_str(out, "/");
                append_u32(out, d->sgx.prof_max_vs_ntemps());
                append_str(out, " mvp=");
                append_u32(out, d->sgx_pipe.prof_mvp_hits());
                append_str(out, "/");
                append_u32(out, d->sgx_pipe.prof_mvp_misses());
            }
            if (d->sgx_pipe.prof_tcl_bail()) {
                append_str(out, " tb=");
                append_hex32(out, d->sgx_pipe.prof_tcl_bail());
            }
            append_str(out, " fvs=");
            append_u32(out, d->sgx_pipe.prof_fvs_hits());
            append_str(out, "/");
            append_u32(out, d->sgx_pipe.prof_fvs_misses());
            if (d->sgx_pipe.prof_slow_bail()) {
                append_str(out, " bail=");
                append_hex32(out, d->sgx_pipe.prof_slow_bail());
            }
        }
    }
}

void psb_init_sgx(PoulsboDev& d) {
    if (d.mmio_size <= kPsbSgxOffset + 0x5000u) return;

    pvr::sgx::PlatformOps ops{};
    ops.mmio_base        = d.mmio + kPsbSgxOffset;
    ops.mmio_size        = (d.mmio_size - kPsbSgxOffset < kPsbSgxMaxSize)
                         ? (d.mmio_size - kPsbSgxOffset)
                         : kPsbSgxMaxSize;
    ops.ctx              = &d;
    ops.now_us           = psb_sgx_now_us;
    ops.delay_us         = psb_sgx_delay_us;
    ops.dma_alloc_page   = psb_sgx_dma_alloc_page;
    ops.dma_free_page    = psb_sgx_dma_free_page;
    ops.dma_alloc_buf    = psb_sgx_dma_alloc_buf;
    ops.dma_free_buf     = psb_sgx_dma_free_buf;
    ops.cache_clean      = psb_sgx_cache_flush;
    ops.cache_invalidate = psb_sgx_cache_flush;

    if (!d.sgx.init(ops)) {
        if (d.ring) usr::KlogLine(*d.ring).s("[poulsbo] PowerVR SGX init failed; falling back to display-only");
        return;
    }

    // Mirror every valid GTT page from BAR3 into the SGX linear surface window (0x80000000+)
    // so CPU (BAR2), display scanout (GTT), and SGX 2D/3D all share the exact same physical pages.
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
