// Kaby Lake video command streamer
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stdint.h>

namespace fb::gen8 {

struct Device;

inline constexpr uint32_t kVcsBase = 0x12000, kGdrstMedia = 1u << 2;

bool vcs_start(Device& d);
bool vcs_submit(Device& d, uint64_t batch_gtt, uint32_t& fence);
int32_t vcs_poll(Device& d, uint32_t fence); // 0 on completion, kErrAgain while busy, kErrIo on engine loss

} // namespace fb::gen8
