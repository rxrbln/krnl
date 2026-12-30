// Intel Gen12/Xe VDBOX/MFX H.264 decode interface
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "drivers/intel-xe/gt.h"

namespace fb::xe {

struct VideoMem {
    Mem m;
    uint8_t* cpu = nullptr;
    uint64_t gtt = 0;
    uint64_t size = 0;
    explicit operator bool() const { return size != 0; }
};

bool vcs_start(Device& d);
bool vcs_submit(Device& d, uint32_t batch, uint32_t& fence);
int32_t vcs_poll(Device& d, uint32_t fence);
bool sysmem_alloc(Device& d, VideoMem& vm, uint64_t bytes);
void sysmem_free(Device& d, VideoMem& vm);

} // namespace fb::xe
