// Kaby Lake video command streamer. Only driver-built batches in the PPGTT mirror of the GGTT.
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "vcs.h"
#include "gen8.h"

namespace fb::gen8 {

bool vcs_start(Device& d) {
    if (!d.video_requested || d.chip.device != 0x5916 || d.vcs || !d.ppgtt.ready() || (!d.awake && !d.wake())) return false;
    Engine* e = gpu::make<Engine>();
    if (!e) return false;
    e->name = "vcs";
    e->cls = EngineClass::kVideo;
    e->base = kVcsBase;
    e->reset = kGdrstMedia;
    d.vcs = e;
    // Verify an actual submission before advertising the engine.
    if (!engine_start(d, *e) || !ring_begin(*e, 0) || !request_end(*e) || !engine_idle(*e)) {
        e->ok = false;
        return false;
    }
    return true;
}

bool vcs_submit(Device& d, uint64_t batch_gtt, uint32_t& fence) {
    if (!d.vcs || !d.vcs->ok || d.hw_lost || !batch_gtt || (batch_gtt & 7) || (batch_gtt >> 32)) return false;
    if (!d.awake && !d.wake()) return false;
    d.request_render_clock(); // VCS-only streams never submit a render batch.
    d.vcs->stale_tlb = true; // invalidate the BSD cache too, even when reusing the same mappings
    if (!request_batch(*d.vcs, batch_gtt)) return false;
    fence = d.vcs->seqno;
    return true;
}

int32_t vcs_poll(Device& d, uint32_t fence) {
    if (!d.vcs || !d.vcs->ok || d.hw_lost) return abi::kErrIo;
    if (!engine_poll(*d.vcs, fence)) return abi::kErrAgain;
    return d.vcs->ok && seqno_passed(*d.vcs, fence) ? 0 : abi::kErrIo;
}

} // namespace fb::gen8
