// Kaby Lake asynchronous video submission and video registration
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "gen8.h"
#include "hevc_packets.h"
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
    decoder.hevc_slots = depth;
    decoder.hevc10 = true;
}

int32_t decode::submit_hcp(Device& d, Stream& s, unsigned index, const AccessUnit& pic,
                           const AccessUnit& prev, const uint8_t* data) {
    if (pic.codec == Codec::Hevc) {
        const auto& h = pic.hevc;
        constexpr unsigned count = max_hevc_refs + 1;
        hcp::Job job(h, hcp::Standard::Hevc, h.slot, h.slot, count);
        for (unsigned i = 0; i < count; ++i) job.refs[i] = job.collocated[i] = i;
        return queue(d, s, index, job.image, job.bytes(), job.surface(h.slot), data, pic.size, true,
                     [&](uint32_t* dst, uint32_t base) {
                         hcp::Batch b{dst, 1024};
                         return job.begin(b, base) && hevc::emit(b, pic, prev, data) && b.finish();
                     });
    }
    return abi::kErrNotImpl;
}
} // namespace fb::gen8
