// Kaby Lake asynchronous AVC submission and video registration
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "gen8.h"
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
} // namespace fb::gen8
