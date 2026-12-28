// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#pragma once
#include "core/vec.h"
namespace fb::rdna {
struct Device;
void sdma_start(Device& d, uint32_t visible);
void sdma_stop(Device& d);
void sdma_status(Device& d, gpu::Vec<char>& out);
}
