// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#pragma once
#include "core/vec.h"

namespace fb::rdna {
struct Device;

// GC 9.3 address geometry shared by the color and depth metadata layouts.
constexpr uint32_t kGbAddrConfig = 0x263e, kGbAddrConfigRead = 0x2642;
constexpr uint32_t kRenoirGeometry = 0x24000042; // four pipes, 256-byte interleave

// Start after PSP authentication and before exporting the client VRAM heap.
bool renoir_cp_start(Device& d);
void renoir_cp_stop(Device& d);
void renoir_cp_status(Device& d, gpu::Vec<char>& out);

// Driver-generated, native endian PM4 only. Returns after a cache-flushing
// RELEASE_MEM fence. The caller owns per-draw state and shader invalidation.
constexpr uint32_t kRenoirMaxDwords = 8192;
// Publish prefixes of one batch while building its tail. Keep all
// resources pinned until renoir_cp_submit retires it (possibly empty).
// Publish the clear and first draws early enough to overlap later uploads.
constexpr uint32_t kRenoirPushWords = 320;
bool renoir_cp_push(Device& d, const uint32_t* pm4, uint32_t count);
bool renoir_cp_submit(Device& d, const uint32_t* pm4, uint32_t count);
}
