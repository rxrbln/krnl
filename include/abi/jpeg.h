// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
// Minimal framing for concatenated single-scan JPEGs. Skip marker payloads
// by length so an embedded Exif thumbnail cannot terminate its parent.
#pragma once
#include <stdint.h>

namespace abi {
namespace jpeg {
inline unsigned word(const uint8_t* p) { return p[0] * 256u + p[1]; }

struct Segment {
    unsigned marker;
    const uint8_t* payload;
    unsigned length;
};

bool next(const uint8_t* data, unsigned size, unsigned& pos, Segment& s);

unsigned scan_end(const uint8_t* data, unsigned size, unsigned pos, bool restart);
} // namespace jpeg

uint32_t jpeg_size(const uint8_t* data, uint32_t size);
} // namespace abi
