// Broadcom V3D control lists in per-job memory
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/bcm-v3d/arena.h"

namespace fb::v3d {

bool ClStream::begin(Device& d, Arena& a, uint32_t ver) {
    d_ = &d, a_ = &a, ver_ = ver, ok_ = true;
    w_ = {};
    if (!chunk(64)) return ok_ = false;
    start_ = w_.start();
    return true;
}

bool ClStream::chunk(uint32_t n) {
    constexpr uint32_t kList = 16u * 1024u;
    const uint32_t bytes = n + kBranchBytes > kList ? n + kBranchBytes : kList;
    uint8_t* cpu = nullptr;
    uint32_t gpu = 0;
    if (!a_->alloc(*d_, bytes, 16, cpu, gpu)) return false;
    if (w_.start()) {
        // Every chunk keeps room for the branch behind its packets
        cl::Writer tail(w_.cursor(), w_.here(), kBranchBytes);
        cl::branch(tail, ver_, cl::kBranch, gpu);
    }
    w_ = cl::Writer(cpu, gpu, bytes - kBranchBytes);
    return true;
}

cl::Writer& ClStream::w(uint32_t n) {
    if (ok_ && w_.ok() && w_.left() < n && !chunk(n)) ok_ = false;
    if (!ok_) w_.packet(0, 0); // makes the writer refuse what follows
    return w_;
}

} // namespace fb::v3d
