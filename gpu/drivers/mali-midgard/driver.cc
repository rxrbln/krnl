// ARM Mali Midgard (JM v4/v5: T6xx / T7xx / T8xx) 3D & compute GPU driver attachment
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/fb_drv.h"
#include "drivers/mali-midgard/midgard_device.h"
#include "drivers/mali-midgard/pipe.h"

namespace fb::midgard {

namespace {

MidgardDevice g_dev;
MidgardPipe   g_midgard_pipe;

void append_str(gpu::Vec<char>& out, const char* s) {
    while (s && *s) (void)out.push(*s++);
}

void append_u64(gpu::Vec<char>& out, uint64_t v) {
    char buf[24];
    uint32_t n = 0;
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

void midgard_wait_idle(FbDev*) {
    if (!g_dev.ready || !g_dev.mmio.base) return;
    g_dev.flush_caches();
}

void midgard_status(FbDev*, gpu::Vec<char>& out) {
    append_str(out, " gpu=");
    append_str(out, g_dev.model.name);
    append_str(out, " id=0x");
    append_hex32(out, g_dev.gpu_id);
    append_str(out, " arch=v");
    append_u64(out, g_dev.model.arch);
    append_str(out, " cores=");
    append_u64(out, g_dev.shader_cores);
    append_str(out, " l2_kb=");
    append_u64(out, g_dev.l2_bytes / 1024u);
    append_str(out, " jobs=");
    append_u64(out, g_dev.jobs_submitted);
    if (g_midgard_pipe.ready()) {
        append_str(out, " draws=");
        append_u64(out, g_midgard_pipe.draws);
        append_str(out, " clears=");
        append_u64(out, g_midgard_pipe.clears);
        append_str(out, " dispatches=");
        append_u64(out, g_midgard_pipe.dispatches);
        append_str(out, " shaders=");
        append_u64(out, g_midgard_pipe.shaders_live);
    }
    if (g_dev.last_fault_status) {
        append_str(out, " fault=0x");
        append_hex32(out, g_dev.last_fault_status);
    }
}

} // namespace

} // namespace fb::midgard

namespace fb {

void attach_mali_midgard(abi::IoRing& ring, FbDev& display) {
    using namespace midgard;
    for (uint32_t i = 0; i < 4u; ++i) {
        abi::PlatformDevInfo info{};
        abi::Sqe map = usr::make_sqe(abi::OpCode::kDevMap, 0, reinterpret_cast<uintptr_t>(&info),
                                     sizeof(info), abi::kDevMapPlatform, 165);
        map.aux[0] = i;
        map.aux[1] = abi::kPlatformMaliMidgard;
        const int32_t rc = usr::ring_call(ring, map);
        if (rc == abi::kErrNoEnt) return;
        if (rc != 0 || info.kind != abi::kPlatformMaliMidgard || info.mmio_size < 0x3000u) continue;

        g_dev.shutdown();
        g_dev.ring = &ring;
        g_dev.mmio.base = reinterpret_cast<volatile uint32_t*>(static_cast<uintptr_t>(info.mmio_va));
        g_dev.error = nullptr;

        if (!g_dev.probe()) {
            usr::KlogLine(ring).s("[mali-midgard] probe failed: ").s(g_dev.error ? g_dev.error : "?")
                .s(" GPU_ID=0x").x(g_dev.gpu_id, 8);
            return;
        }
        usr::KlogLine(ring).s("[mali-midgard] found ").s(g_dev.model.name)
            .s(" GPU_ID=0x").x(g_dev.gpu_id, 8)
            .s(" arch=v").u(g_dev.model.arch)
            .s(g_dev.model.has_mfbd ? " (MFBD)" : " (SFBD)");

        if (!g_dev.soft_reset()) {
            usr::KlogLine(ring).s("[mali-midgard] soft reset failed");
            return;
        }
        if (!g_dev.power_on_cores()) {
            usr::KlogLine(ring).s("[mali-midgard] power-on failed: ").s(g_dev.error ? g_dev.error : "?");
            return;
        }
        if (!g_dev.init_mmu_as0()) {
            usr::KlogLine(ring).s("[mali-midgard] AS0 LPAE MMU init failed: ").s(g_dev.error ? g_dev.error : "?");
            return;
        }

        display.hw_info = "mali-midgard-detected";
        if (!g_dev.verify_jm()) {
            usr::KlogLine(ring).s("[mali-midgard] JM verification failed: ").s(g_dev.error ? g_dev.error : "?");
            return;
        }

        g_dev.ready = true;
        display.hw_info = g_dev.model.has_mfbd ? "mali-midgard-v5" : "mali-midgard-v4";
        display.hw_wait_idle = midgard_wait_idle;
        if (!display.hw_status) display.hw_status = midgard_status;

        if (g_midgard_pipe.init(g_dev, display)) {
            g_midgard_pipe.attach(display);
            display.hw_info = g_dev.model.has_mfbd ? "mali-midgard-v5-3d" : "mali-midgard-v4-3d";
            usr::KlogLine(ring).s("[mali-midgard] JM+LPAE+3D/compute pipe verified, cores=").u(g_dev.shader_cores)
                .s(" L2=").u(g_dev.l2_bytes / 1024u).s("KiB va_bits=").u(g_dev.va_bits);
        } else {
            usr::KlogLine(ring).s("[mali-midgard] JM verified, pipe init skipped: ")
                .s(g_midgard_pipe.reason ? g_midgard_pipe.reason : "?");
        }
        return;
    }
}

} // namespace fb
