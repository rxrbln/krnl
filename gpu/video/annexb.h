// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
// Shared AVC and HEVC Annex B start codes and RBSP bit reader.
#pragma once
#include "video/frame.h"

namespace gpu::video {
class Bits {
    const uint8_t* p;
    const uint8_t* end;
    unsigned remaining = 0, zeros = 0, byte = 0;
public:
    bool ok = true;
    unsigned consumed = 0;
    Bits(const uint8_t* begin, const uint8_t* limit) : p(begin), end(limit) {}
    uint32_t read(unsigned count = 1);
    uint32_t ue(uint32_t limit);
    int32_t se(uint32_t limit);
    bool trailing() const;
    // At byte alignment this points past the original header, including
    // any emulation-prevention bytes skipped when counting RBSP bits.
    const uint8_t* next_byte() const { return p; }
};

uint32_t start_code(const uint8_t* data, uint32_t at, uint32_t size);
} // namespace gpu::video
