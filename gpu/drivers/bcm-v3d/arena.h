// Broadcom V3D per-job memory: control lists, shader records and uniforms, returned once the job passed
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "drivers/bcm-common/arena.h"
#include "drivers/bcm-v3d/cl.h"
#include "drivers/bcm-v3d/job.h"

namespace fb::v3d {

using Arena = bcm::Arena<Device, Bo, Queue, 256u * 1024u>;

// A control list in arena chunks; it branches to the next chunk when one is full
class ClStream {
public:
    static constexpr uint32_t kBranchBytes = 5;
    bool begin(Device& d, Arena& a, uint32_t ver);
    // Room for n bytes of packets in a row
    cl::Writer& w(uint32_t n = 64);
    uint32_t start() const { return start_; }
    uint32_t end() const { return w_.here(); }
    bool ok() const { return ok_ && w_.ok(); }

private:
    bool chunk(uint32_t n);
    Device* d_ = nullptr;
    Arena* a_ = nullptr;
    uint32_t ver_ = 0, start_ = 0;
    bool ok_ = false;
    cl::Writer w_;
};

} // namespace fb::v3d
