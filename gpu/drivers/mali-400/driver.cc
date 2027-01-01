// mali-400: probe and core glue
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "mali_internal.h"

namespace fb::mali {


void dma_barrier() {
#if defined(__aarch64__)
    asm volatile("dsb osh" ::: "memory");
#else
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
#endif
}

Mali400 device{};

void init_job(Job& j) {
    for (unsigned i = 0; i < 8; ++i) {
        j.clear_shader[i] = cpu_to_le32(kClearProgram[i]);
        j.reload_shader[i] = cpu_to_le32(kReloadProgram[i]);
    }
    j.render_state[8] = cpu_to_le32(0xf008);
    j.render_state[9] = cpu_to_le32(address(offsetof(Job, clear_shader)));
    j.render_state[13] = cpu_to_le32(0x100);

    // SimpleFragment's identity output lowers to one PP interpolator load
    // into the RGBA output register. The third word is zero padding.
    constexpr uint32_t kWords = 3, kStop = 1u << 5, kVaryingSlot = 1u << 7;
    constexpr uint32_t kVec4 = 3u << 5, kDirectOffset = 15u << 10, kWriteRgba = 15u << 28;
    j.fragment[0] = cpu_to_le32(kWords | kStop | kVaryingSlot);
    j.fragment[1] = cpu_to_le32(kVec4 | kDirectOffset | kWriteRgba);
    j.state[2] = cpu_to_le32(0xfc000000u | kReplaceColor);
    j.state[4] = cpu_to_le32(0xffff0000u);
    j.state[5] = j.state[6] = cpu_to_le32(kAlways);
    j.state[8] = cpu_to_le32(0xf000u | (2u << 10) | kAlways);
    j.state[9] = cpu_to_le32(address(offsetof(Job, fragment)) | kWords);
    j.state[13] = cpu_to_le32(16u / 8u);
    for (unsigned i = 0; i < kMaxVertices; ++i) j.indices[i] = abi::cpu_to_le16(i);
    for (unsigned i = 0; i < 3; ++i) {
        j.rect_indices[i] = i;
        j.rect[0][i][3] = j.rect[1][i][3] = cpu_to_le32(bits(1));
    }
    for (unsigned i = 0; i < kBlocks; ++i)
        j.plb_addresses[i] = cpu_to_le32(address(offsetof(Job, plb)) + 512 * i);
}

RenderPass pass{};

DepthCache depth_cache{};

uint64_t vertex_draws, host_draws, pp_draws, pipe_draws, direct_frames;

} // namespace fb::mali

namespace fb {
using namespace mali;

static void configure_pipeline(FbDev& display, const char* compat) {
    // Keep the A64 on the raster hook so mixed hardware and software
    // draws share CPU-visible surfaces and the DE2 presentation path.
    constexpr char a64[] = "allwinner,sun50i-a64-mali";
    if (__builtin_strcmp(compat, a64) == 0) {
        display.hw_info = "mali400-raster";
        display.pipe_post_present = post_tiles;
    } else {
        display.hw_info = "mali400-pipe";
        display.pipe_caps = mali_pipe_caps;
        display.pipe_fmt_caps = mali_pipe_fmt_caps;
        display.pipe_draw_supported = mali_pipe_draw_supported;
        display.pipe_draw = mali_pipe_draw;
        display.pipe_clear = mali_pipe_clear;
        display.pipe_write = mali_pipe_write;
        display.pipe_copy = mali_pipe_copy;
        display.hw_wait_idle = mali_wait_idle;
        display.hw_flush = mali_wait_idle;
        display.hw_sys_take = mali_sys_take;
        display.hw_sys_give = mali_sys_give;
        display.hw_sys_cpu = mali_sys_cpu;
        display.sys_reach = Mali400::kSysSpan;
        display.sys_max_addr = 0;
        display.pipe_2d_pitch = 64u;
        display.pipe_tex_linear = true;
    }
    display.pipe_shader_create = pp_shader_create;
    display.pipe_shader_destroy = pp_shader_destroy;
    display.pipe_raster = raster;
    display.pipe_raster_present = present_tiles;
    display.pipe_present_writeback = true;
    display.hw_status = status;
    if (display.hw_scanout_frame) display.hw_vram_reclaim = reclaim_tiles;
    display.pipe_raster_flush = flush;
    display.pipe_resolve_host = resolve;
    display.pipe_raster_clear = clear;
    display.pipe_discard_host = discard_host;
    display.hw_3d_accel = true;
    display.hw_depth24 = true;
}

void attach_mali400(abi::IoRing& ring, FbDev& display) {
    for (uint32_t i = 0;; ++i) {
        abi::PlatformDevInfo info{};
        abi::Sqe map = usr::make_sqe(abi::OpCode::kDevMap, 0, reinterpret_cast<uintptr_t>(&info),
                                    sizeof(info), abi::kDevMapPlatform, 110);
        map.aux[0] = i;
        map.aux[1] = abi::kPlatformMali400;
        const int32_t rc = usr::ring_call(ring, map);
        if (rc == abi::kErrNoEnt) return;
        if (rc != 0 || info.kind != abi::kPlatformMali400 ||
            info.mmio_size < kPixelVersion + sizeof(uint32_t)) continue;
        auto& gpu = device;
        gpu.mmio = reinterpret_cast<volatile uint32_t*>(static_cast<uintptr_t>(info.mmio_va));
        gpu.io = &ring;
        if (!gpu.power_on(ring)) {
            usr::KlogLine(ring).s("[mali400] PMU power-up failed");
            return;
        }
        const uint32_t gp = gpu.read(kGeometryVersion), pp = gpu.read(kPixelVersion);
        if (gp >> 16 != 0x0b07u || pp >> 16 != 0xcd07u) {
            usr::KlogLine(ring).s("[mali400] unexpected core versions gp=").x(gp, 8).s(" pp=").x(pp, 8);
            return;
        }
        if (info.mmio_size >= kPixelVersion + kPixelStride + sizeof(uint32_t) &&
            gpu.read(kPixelVersion + kPixelStride) == pp) gpu.cores = 2;
        usr::KlogLine(ring).s("[mali400] found Utgard core versions gp=").x(gp, 8).s(" pp=").x(pp, 8)
            .s(" pixel processors=").u(gpu.cores);
        display.hw_info = "mali400-detected";
        if (verify(gpu)) {
            gpu.ready = true;
            configure_pipeline(display, info.compat);
        } else usr::KlogLine(ring).s("[mali400] raster verification failed");
        return;
    }
}

} // namespace fb
