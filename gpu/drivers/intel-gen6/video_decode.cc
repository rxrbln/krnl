// Haswell AVC decode on the legacy video ring
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "gen6.h"
#include "drivers/intel-common/video_decode.h"

namespace fb::gen6 {
// Haswell waits for the video fence in vcs_submit. Keep a failed job
// quarantined if an engine reset could not establish completion.
int32_t decode::Stream::retire(Device&) {
    return pending == depth ? 0 : abi::kErrIo;
}

bool decode::Stream::run(Device& d, uint32_t batch, unsigned slot) {
    if (vcs_submit(d, batch)) return true;
    if (d.vcs->lost) pending = slot;
    return false;
}

bool decode::Stream::done(Device&) {
    return pending == depth;
}
} // namespace fb::gen6
