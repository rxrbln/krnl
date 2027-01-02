// Kaby Lake asynchronous video submission and video registration
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "gen8.h"
#include "vp9_packets.h"
#include "vcs.h"
#include "video_decode.h"
#include "drivers/intel-common/video_decode.h"

namespace fb::gen8 {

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
    return pending == depth || (engine_idle(*d.vcs) && !vcs_poll(d, fence));
}

void decode::enable_hcp(Device& d, Decoder& decoder) {
    // KBL PRM Vol 2c, FUSE1 Media Decode and FUSE2 VDBOX0 configuration.
    // vcs_start has already verified 5916 and completed a VCS0 fence.
    if ((d.rd(0x911c) & 0x60) || (d.topo.raw[0] & (1u << 18))) return;
    decoder.vp9_slots = depth;
    decoder.vp9_10 = true;
}

int32_t decode::submit_hcp(Device& d, Stream& s, unsigned index, const AccessUnit& pic,
                           const AccessUnit& prev, const uint8_t* data) {
    if (pic.codec == Codec::Vp9) {
        const auto& h = pic.vp9;
        const unsigned segments = avc::page(((h.width + 63) / 64) * ((h.height + 63) / 64) * 64);
        constexpr unsigned contexts = (vp9::scratch + 1) * vp9::stride;
        hcp::Job job(h, hcp::Standard::Vp9, h.slot, h.mv_slot, 9, contexts + segments);
        if (h.slot >= job.pictures) return abi::kErrInval;
        if (h.show_existing) {
            if (!s.mem || s.mem.size < job.bytes()) return abi::kErrInval;
            s.frames[index].tiled = s.mem.cpu + job.surface(h.slot);
            return 0;
        }
        for (unsigned i = 0; i < 3; ++i) job.refs[i] = h.refs[i];
        for (auto& mv : job.collocated) mv = prev.vp9.mv_slot;
        return queue(d, s, index, job.image, job.bytes(), job.surface(h.slot), data, pic.size, h.show_frame,
                     [&](uint32_t* dst, uint32_t base) {
                         hcp::Batch b{dst, 1024};
                         auto* addr = job.begin(b, base);
                         if (!addr || vp9::context(h) > vp9::scratch) return false;
                         addr[83] = base + job.aux() + vp9::context(h) * vp9::stride;
                         addr[86] = base + job.aux() + contexts;
                         auto* probs = s.mem.cpu + job.aux();
                         if (h.key_frame || h.intra_only || h.error_resilient)
                             __builtin_memset(probs + contexts, 0, segments);
                         return vp9::emit(b, pic, prev, data, probs) && b.finish();
                     });
    }
    return abi::kErrNotImpl;
}
} // namespace fb::gen8
