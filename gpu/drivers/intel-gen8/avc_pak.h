// Kaby Lake AVC encoder batch interface
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "drivers/intel-common/avc_pak.h"
#include "avc_packets.h"
#include "regs.h"

namespace fb::gen8::pak {
using intel::pak::Layout;
using intel::pak::EncodeJob;

struct Batch : intel::pak::Batch {
    void build(const Layout& l, const EncodeJob& j, uint32_t base);
};
} // namespace fb::gen8::pak
