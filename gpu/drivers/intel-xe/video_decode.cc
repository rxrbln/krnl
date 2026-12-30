// Intel Gen12/Xe VDBOX0/MFX H.264 video decode over the VCS0 execlists ring
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/intel-xe/video_decode.h"
#include "drivers/intel-xe/xe_tables.h"
#include "core/mem.h"

namespace fb::xe {

namespace {
constexpr uint32_t kVcsLrcPages = 3;
constexpr uint32_t kVcsRingBytes = 4 * kPage;
inline void wmb() { __atomic_thread_fence(__ATOMIC_SEQ_CST); }
} // namespace

bool sysmem_alloc(Device& d, VideoMem& vm, uint64_t bytes) {
    vm = {};
    Mem m = mem_alloc(d, bytes, true);
    if (!m || !m.gtt || m.gtt + m.size > UINT32_MAX) {
        if (m) lmem_free(d, m);
        return false;
    }
    vm.m = m;
    vm.cpu = const_cast<uint8_t*>(reinterpret_cast<const volatile uint8_t*>(cpu_ptr(d, m.lmem)));
    vm.gtt = m.gtt;
    vm.size = m.size;
    return vm.cpu != nullptr;
}

void sysmem_free(Device& d, VideoMem& vm) {
    if (vm.m) lmem_free(d, vm.m);
    vm = {};
}

bool vcs_start(Device& d) {
    if (d.vcs && d.vcs->ok) return true;
    // Standalone media GT (12.70+) places VCS0 at kMediaGsi + kVcsBase and needs kFwMediaGt
    const uint32_t fw = d.media ? (kFwMediaGt | kFwVdbox0) : kFwVdbox0;
    if (!d.vf && (d.fw_present & fw) == fw && !fw_get(d, fw)) return false;
    auto* e = gpu::make<Engine>();
    if (!e) return false;
    e->name = "vcs0";
    e->kind = EngineKind::kVideo;
    e->base = d.media ? kMediaGsi + kVcsBase : kVcsBase;
    e->tlb_inv = d.media ? kMediaGsi + kVdTlbInv : kVdTlbInv;
    e->ctx_id = 3;
    e->offsets = d.bmg ? tables::kXe2BcsOffsets : d.gfx >= 1250 ? tables::kDg2XcsOffsets : tables::kGen12XcsOffsets;
    e->lrc_pages = d.bmg ? 2 : kVcsLrcPages;
    e->ring_bytes = kVcsRingBytes;
    d.vcs = e;
    if (!engine_start(d, *e)) {
        e->ok = false;
        return false;
    }
    d.log("vcs: VCS0 up, base ", e->base);
    return true;
}

bool vcs_submit(Device& d, uint32_t batch, uint32_t& fence) {
    if (!d.vcs || !d.vcs->ok) return false;
    if (!request_batch(*d.vcs, batch)) return false;
    fence = request_seqno(*d.vcs);
    return request_flush(*d.vcs);
}

int32_t vcs_poll(Device& d, uint32_t fence) {
    if (!d.vcs || !d.vcs->ok) return abi::kErrIo;
    return engine_wait(*d.vcs, fence) ? 0 : abi::kErrIo;
}

} // namespace fb::xe

#define INTEL_NS xe
#define INTEL_XE 1
#include "drivers/intel-common/video_decode.h"

namespace fb::xe {

int32_t decode::Stream::retire(Device& d) {
    if (pending == depth) return 0;
    if (auto rc = vcs_poll(d, fence)) return rc;
    pending = depth;
    return 0;
}

bool decode::Stream::run(Device& d, uint32_t batch, unsigned slot) {
    if (!vcs_submit(d, batch, fence)) return false;
    pending = slot;
    return true;
}

bool decode::Stream::done(Device& d) {
    return pending == depth || (d.vcs && engine_idle(*d.vcs) && !vcs_poll(d, fence));
}

} // namespace fb::xe
