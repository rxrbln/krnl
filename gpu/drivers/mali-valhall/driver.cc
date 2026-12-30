// Arm Mali Valhall CSF (Mali-G610 in RK3588) render-only GPU: attaches to the display FbDev
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "abi/platform.h"
#include "common/klog.h"
#include "drivers/fb_drv.h"
#include "drivers/mali-valhall/cs.h"
#include "drivers/mali-valhall/device.h"
#include "drivers/mali-valhall/pipe.h"

namespace fb {

namespace {

using valhall::Device;

struct Valhall {
    Device dev;
    valhall::Group* group = nullptr; // one queue: engine 0
    valhall::ValhallPipe pipe;
    uint64_t fence_token = 0;
    bool ready = false;
};

Valhall g_vh;

void append(gpu::Vec<char>& out, const char* s) {
    while (*s) (void)out.push(*s++);
}
void append_u64(gpu::Vec<char>& out, uint64_t v) {
    char b[24];
    uint32_t n = 0;
    do b[n++] = char('0' + v % 10); while (v /= 10);
    while (n) (void)out.push(b[--n]);
}
void append_hex(gpu::Vec<char>& out, uint32_t v) {
    for (int i = 28; i >= 0; i -= 4) (void)out.push("0123456789abcdef"[(v >> i) & 15u]);
}

void vh_status(FbDev*, gpu::Vec<char>& out) {
    const Device& d = g_vh.dev;
    append(out, " gpu=mali-valhall id=0x");
    append_hex(out, d.info.gpu_id);
    append(out, " cores=");
    append_u64(out, d.info.shader_cores());
    append(out, " fw_iface=0x");
    append_hex(out, d.iface_version);
    append(out, " csg=");
    append_u64(out, d.group_slots());
    append(out, " resets=");
    append_u64(out, d.resets);
    append(out, " faults=");
    append_u64(out, d.faults);
    if (g_vh.pipe.ready()) {
        append(out, " draws=");
        append_u64(out, g_vh.pipe.draws);
        append(out, " clears=");
        append_u64(out, g_vh.pipe.clears);
        append(out, " dispatches=");
        append_u64(out, g_vh.pipe.dispatches);
        append(out, " shaders=");
        append_u64(out, g_vh.pipe.shaders_live);
    }
    if (d.mmu_fault_status) {
        append(out, " mmu_fault=as");
        append_u64(out, d.mmu_fault_as);
        append(out, ":0x");
        append_hex(out, mali_common::as_fault_exception(d.mmu_fault_status));
        append(out, "/");
        append_u64(out, mali_common::as_fault_access(d.mmu_fault_status));
        append(out, "@0x");
        append_hex(out, uint32_t(d.mmu_fault_addr >> 32));
        append_hex(out, uint32_t(d.mmu_fault_addr));
    }
    if (d.gpu_fault_status) {
        append(out, " gpu_fault=0x");
        append_hex(out, d.gpu_fault_status);
    }
    if (d.error) append(out, " error="), append(out, d.error);
}

uint64_t vh_fence(FbDev*) { return g_vh.ready ? g_vh.group->queues[0].submitted : 0; }

bool vh_fence_passed(FbDev*, uint64_t token) {
    if (!g_vh.ready) return true;
    g_vh.dev.poll();
    return g_vh.dev.completed(*g_vh.group, 0) >= token;
}

void vh_wait_idle(FbDev*) {
    if (!g_vh.ready) return;
    (void)g_vh.dev.wait(*g_vh.group, 0, g_vh.group->queues[0].submitted, 2000);
}

void vh_work(void* ctx, const valhall::Group& g, uint32_t q, uint64_t hung, uint64_t last, bool ok) {
    auto* display = static_cast<FbDev*>(ctx);
    if (&g != g_vh.group || q != 0) return;
    if (!ok) display->hw_lost = true;
    if (display->gpu_reset) display->gpu_reset(display, {ok, true, 0u, uint32_t(hung), uint32_t(last)});
}

bool vh_hw_work(FbDev*, uint32_t n, GpuWork& w) {
    if (n != 0 || !g_vh.ready) return false;
    const auto& q = g_vh.group->queues[0];
    w.count = uint32_t(q.submitted);
    w.next = uint32_t(q.submitted + 1);
    w.last = uint32_t(q.submitted);
    w.done = uint32_t(g_vh.dev.completed(*g_vh.group, 0));
    return true;
}

// A stream of the kernel's own that stores a word: proves the MCU, both MMUs, the ring and the fence
bool self_test(Device& d, valhall::Group& g) {
    namespace cs = valhall::cs;
    valhall::Bo cmd, dst;
    bool ok = d.alloc(d.gpu_vm, 4096, valhall::kMapReadOnly, cmd) && d.alloc(d.gpu_vm, 4096, valhall::kMapUncached, dst);
    if (ok) {
        const uint64_t words[] = {cs::move48(0, dst.va), cs::move32(2, 0x5A5A1234u), cs::store_multiple(2, 0, 1, 0),
                                  cs::wait(0xFFu)};
        for (uint32_t i = 0; i < 4; ++i) reinterpret_cast<volatile uint64_t*>(cmd.at(0, 32))[i] = abi::cpu_to_le64(words[i]);
        const uint64_t seq = d.submit(g, 0, cmd.va, sizeof(words));
        ok = seq && d.wait(g, 0, seq, 1000) &&
             abi::le32_to_cpu(*reinterpret_cast<volatile uint32_t*>(dst.at(0, 4))) == 0x5A5A1234u;
    }
    d.free(d.gpu_vm, cmd);
    d.free(d.gpu_vm, dst);
    return ok;
}

} // namespace

void attach_mali_valhall(abi::IoRing& ring, FbDev& display) {
    for (uint32_t i = 0; i < 4u; ++i) {
        abi::PlatformDevInfo info{};
        abi::Sqe map = usr::make_sqe(abi::OpCode::kDevMap, 0, reinterpret_cast<uintptr_t>(&info), sizeof(info),
                                     abi::kDevMapPlatform, 170);
        map.aux[0] = i;
        map.aux[1] = abi::kPlatformMaliValhall;
        const int32_t rc = usr::ring_call(ring, map);
        if (rc == abi::kErrNoEnt) return;
        // The window has to reach the doorbell page of the first group slot.
        if (rc != 0 || info.kind != abi::kPlatformMaliValhall || info.mmio_size < 0xA0000u) continue;

        Device& d = g_vh.dev;
        d.ring = &ring;
        d.mmio.base = reinterpret_cast<volatile uint32_t*>(static_cast<uintptr_t>(info.mmio_va));
        d.mmio_bytes = info.mmio_size;
        d.clock_hz = info.clock_hz;
        if (!d.probe()) {
            usr::KlogLine(ring).s("[mali-valhall] ").s(d.error);
            return;
        }
        const uint32_t id = d.info.gpu_id;
        usr::KlogLine(ring).s("[mali-valhall] GPU_ID=0x").x(id, 8).s(" arch ").u(mali_common::gpu_arch_major(id)).s(".")
            .u(mali_common::gpu_arch_minor(id)).s(" product ").u(mali_common::gpu_prod_major(id)).s(" r")
            .u(mali_common::gpu_ver_major(id)).s("p").u(mali_common::gpu_ver_minor(id)).s(" cores=").u(d.info.shader_cores())
            .s(" shader_present=0x").x(uint32_t(d.info.shader_present), 8);
        display.hw_info = "mali-valhall-detected";
        if (!d.start()) {
            usr::KlogLine(ring).s("[mali-valhall] bring-up failed: ").s(d.error ? d.error : "?");
            return;
        }
        usr::KlogLine(ring).s("[mali-valhall] firmware interface 0x").x(d.iface_version, 8).s(" groups=")
            .u(d.group_slots()).s(" regs=").u(d.cs_regs);
        g_vh.group = d.create_group(1, 64u * 1024u);
        if (!g_vh.group || !self_test(d, *g_vh.group)) {
            usr::KlogLine(ring).s("[mali-valhall] queue self test failed: ").s(d.error ? d.error : "?");
            return;
        }
        d.on_reset = vh_work;
        d.reset_ctx = &display;
        g_vh.ready = true;
        display.hw_info = "mali-valhall-csf";
        display.hw_wait_idle = vh_wait_idle;
        display.hw_fence = vh_fence;
        display.hw_fence_passed = vh_fence_passed;
        display.hw_work = vh_hw_work;
        if (!display.hw_status) display.hw_status = vh_status;
        if (g_vh.pipe.init(d, *g_vh.group, display)) {
            g_vh.pipe.attach(display);
            display.hw_info = "mali-valhall-csf-3d";
            usr::KlogLine(ring).s("[mali-valhall] CSF queue + v10 3D/compute pipe verified");
        } else {
            usr::KlogLine(ring).s("[mali-valhall] CSF queue verified (pipe init skipped: ")
                .s(g_vh.pipe.reason ? g_vh.pipe.reason : "?").s(")");
        }
        return;
    }
}

} // namespace fb
