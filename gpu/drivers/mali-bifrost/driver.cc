// ARM Mali-G31 MP2 (Bifrost JM v7) 3D GPU driver for Rockchip RK3326 / R36S
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/mali-bifrost/bifrost_internal.h"

namespace fb::bifrost {

MaliBifrost g_gpu{};
PageTable g_tables;

[[gnu::weak]] void attach_render_hooks(FbDev&);

namespace {

void append_str(gpu::Vec<char>& out, const char* s) {
    while (s && *s) (void)out.push(*s++);
}

void append_u64(gpu::Vec<char>& out, uint64_t v) {
    char buf[24];
    unsigned n = 0;
    do {
        buf[n++] = static_cast<char>('0' + (v % 10u));
        v /= 10u;
    } while (v && n < sizeof(buf));
    while (n) (void)out.push(buf[--n]);
}

void append_hex32(gpu::Vec<char>& out, uint32_t v) {
    static constexpr char kHex[] = "0123456789abcdef";
    for (int shift = 28; shift >= 0; shift -= 4) {
        (void)out.push(kHex[(v >> shift) & 0xFu]);
    }
}

void bifrost_wait_idle(FbDev*) {
    if (!g_gpu.ready || !g_gpu.mmio.base) return;
    g_gpu.flush_caches();
}

void bifrost_status(FbDev*, gpu::Vec<char>& out) {
    append_str(out, " gpu=mali-g31 id=0x");
    append_hex32(out, g_gpu.gpu_id);
    append_str(out, " cores=");
    append_u64(out, g_gpu.shader_cores);
    append_str(out, " l2_kb=");
    append_u64(out, g_gpu.l2_bytes / 1024u);
    append_str(out, " jobs=");
    append_u64(out, g_gpu.jobs_submitted);
    append_str(out, " draws=");
    append_u64(out, g_gpu.draws_done);
    append_str(out, " pipe_draws=");
    append_u64(out, g_gpu.pipe_draws_done);
    append_str(out, " dispatches=");
    append_u64(out, g_gpu.dispatches_done);
}

// Hardware-accelerated Bifrost v7 MFBD tile clear on JS0 for linear 32-bit targets mapped in AS0.
FbDev::RasterResult bifrost_raster_clear(FbDev*, const gpu::pipe::State& st, const gpu::pipe::Clear& cl) {
    if (!g_gpu.ready || !g_gpu.fb_pa) return FbDev::RasterResult::kDeclined;
    if ((cl.mask & abi::kPipeClearColor) == 0 || (cl.mask & ~abi::kPipeClearColor) != 0) {
        return FbDev::RasterResult::kDeclined;
    }
    if (st.ncolor != 1u || !raster32::valid_surface(st.color[0])) {
        return FbDev::RasterResult::kDeclined;
    }
    const auto& rt = st.color[0];
    if (rt.fmt != abi::PipeFmt::kB8G8R8A8Unorm && rt.fmt != abi::PipeFmt::kR8G8B8A8Unorm) {
        return FbDev::RasterResult::kDeclined;
    }
    if (rt.width > 1024u || rt.height > 1024u) return FbDev::RasterResult::kDeclined;
    const uint32_t tile_w = (rt.width + 15u) / 16u;
    const uint32_t tile_h = (rt.height + 15u) / 16u;
    if (!tile_w || !tile_h) return FbDev::RasterResult::kDeclined;

    auto* fjob = reinterpret_cast<FragmentJob*>(g_gpu.dma_va + kOffFragJob);
    auto* mfbd = reinterpret_cast<MfbdDescriptor*>(g_gpu.dma_va + kOffMfbd);
    auto* rtd  = reinterpret_cast<RenderTargetDescriptor*>(g_gpu.dma_va + kOffZsOrRt0);

    // Pack RGBA8 clear color (internal tilebuffer is R8G8B8A8; writeback swizzle handles BGRA).
    auto to_u8 = [](float f) -> uint32_t {
        if (f <= 0.0f) return 0u;
        if (f >= 1.0f) return 255u;
        return static_cast<uint32_t>(f * 255.0f + 0.5f);
    };
    const uint32_t r = to_u8(cl.color[0]);
    const uint32_t g = to_u8(cl.color[1]);
    const uint32_t b = to_u8(cl.color[2]);
    const uint32_t a = to_u8(cl.color[3]);
    const bool bgra = (rt.fmt == abi::PipeFmt::kB8G8R8A8Unorm);
    const uint32_t clear_rgba = (a << 24) | (b << 16) | (g << 8) | r;

    // Empty tiler context (no geometry, clean tile writeback clears all tiles to RT Clear color).
    auto* theap = reinterpret_cast<TilerHeapDesc*>(g_gpu.dma_va + kOffTilerHeap);
    auto* tctx  = reinterpret_cast<TilerContextDesc*>(g_gpu.dma_va + kOffTilerCtx);
    pack_tiler_heap(*theap, g_gpu.dma_pa + kOffTilerHeapBuf, kTilerHeapBytes);
    pack_tiler_context(*tctx, g_gpu.dma_pa + kOffPolyList, g_gpu.dma_pa + kOffTilerHeap,
                       rt.width, rt.height);

    MfbdConfig fb_cfg{};
    fb_cfg.width = rt.width;
    fb_cfg.height = rt.height;
    fb_cfg.bound_min_x = 0u;
    fb_cfg.bound_min_y = 0u;
    fb_cfg.bound_max_x = rt.width - 1u;
    fb_cfg.bound_max_y = rt.height - 1u;
    fb_cfg.rt_count = 1u;
    fb_cfg.tile_size_px = 256u;
    fb_cfg.color_buf_alloc = 1024u;
    fb_cfg.sample_locations_va = g_gpu.dma_pa + kOffSampleLocs;
    fb_cfg.tiler_va = g_gpu.dma_pa + kOffTilerCtx;
    pack_mfbd(*mfbd, fb_cfg);

    RtConfig rt_cfg{};
    rt_cfg.base_va = g_gpu.fb_pa;
    rt_cfg.row_stride = rt.pitch;
    rt_cfg.swizzle = bgra ? kSwizzleBgra : kSwizzleRgba;
    rt_cfg.clear_rgba = clear_rgba;
    rt_cfg.internal_fmt = kInternalFmtR8G8B8A8;
    rt_cfg.writeback_fmt = kColorFmtR8G8B8A8;
    rt_cfg.block_fmt = kBlockFormatLinear;
    rt_cfg.write_enable = true;
    rt_cfg.clean_tile_write = true;
    pack_render_target(*rtd, rt_cfg);

    pack_fragment_job(*fjob, 1u, 0u, 0u, tile_w - 1u, tile_h - 1u,
                      pack_fbd_pointer(g_gpu.dma_pa + kOffMfbd, 1u, false));

    if (!g_gpu.submit_job_sync(0u, g_gpu.dma_pa + kOffFragJob)) {
        return FbDev::RasterResult::kDeclined;
    }
    ++g_gpu.clears_done;
    return FbDev::RasterResult::kSubmitted;
}

} // namespace
} // namespace fb::bifrost

namespace fb {

void attach_mali_bifrost(abi::IoRing& ring, FbDev& display) {
    using namespace bifrost;
    for (uint32_t i = 0; i < 4u; ++i) {
        abi::PlatformDevInfo info{};
        abi::Sqe map = usr::make_sqe(abi::OpCode::kDevMap, 0, reinterpret_cast<uintptr_t>(&info),
                                     sizeof(info), abi::kDevMapPlatform, 152);
        map.aux[0] = i;
        map.aux[1] = abi::kPlatformMaliBifrost;
        const int32_t rc = usr::ring_call(ring, map);
        if (rc == abi::kErrNoEnt) return;
        if (rc != 0 || info.kind != abi::kPlatformMaliBifrost || info.mmio_size < 0x3000u) continue;

        g_gpu = MaliBifrost{};
        g_gpu.ring = &ring;
        g_gpu.mmio.base = reinterpret_cast<volatile uint32_t*>(static_cast<uintptr_t>(info.mmio_va));

        const uint32_t gpu_id = g_gpu.rd32(kGpuId);
        const uint32_t arch_major = gpu_arch_major(gpu_id);
        const uint32_t arch_minor = gpu_arch_minor(gpu_id);
        const uint32_t arch_rev   = gpu_arch_rev(gpu_id);
        g_gpu.gpu_id = gpu_id;

        if (arch_major < 6u || gpu_id == 0xFFFFFFFFu) {
            usr::KlogLine(ring).s("[mali-bifrost] unexpected GPU_ID=0x").x(gpu_id, 8);
            return;
        }

        usr::KlogLine(ring).s("[mali-bifrost] found Bifrost GPU_ID=0x").x(gpu_id, 8)
            .s(" arch=").u(arch_major).s(".").u(arch_minor).s(".").u(arch_rev);

        if (!g_gpu.soft_reset()) {
            usr::KlogLine(ring).s("[mali-bifrost] soft reset timeout");
            return;
        }
        if (!g_gpu.power_on_cores()) {
            usr::KlogLine(ring).s("[mali-bifrost] core power-on failed");
            return;
        }

        if (!dma_alloc_pool(ring, kDmaPoolBytes, g_gpu.dma_pa, g_gpu.dma_va)) {
            usr::KlogLine(ring).s("[mali-bifrost] DMA pool alloc failed");
            return;
        }
        if (!g_gpu.init_mmu_as0(g_tables, display.fb_dma, display.vram_bytes)) {
            usr::KlogLine(ring).s("[mali-bifrost] MMU AS0 setup failed");
            return;
        }
        g_gpu.fb_bytes = display.vram_bytes;
        g_gpu.fb_cpu = reinterpret_cast<uint8_t*>(const_cast<uint32_t*>(display.pixels));

        display.hw_info = "mali-g31-detected";
        if (g_gpu.verify_jm()) {
            g_gpu.ready = true;
            display.hw_info = "mali-g31-bifrost";
            display.hw_wait_idle = bifrost_wait_idle;
            display.pipe_raster_clear = bifrost_raster_clear;
            if (!display.hw_status) display.hw_status = bifrost_status;
            if (attach_render_hooks) attach_render_hooks(display);
            usr::KlogLine(ring).s("[mali-bifrost] JM+MMU verified, cores=").u(g_gpu.shader_cores)
                .s(" L2=").u(g_gpu.l2_bytes / 1024u).s("KiB va_bits=").u(g_gpu.va_bits);
        } else {
            usr::KlogLine(ring).s("[mali-bifrost] JM verification failed");
        }
        return;
    }
}

} // namespace fb
