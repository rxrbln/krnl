// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#pragma once
#include "abi/ring.h"
#include "abi/video.h"

namespace gpu::video {
// The server serializes calls. Both pointers are client SHM, valid only until
// return. Drivers stage pixels in private storage and never submit client GPU
// addresses or use mutable pixels as control data.
struct EncodeJob {
    const uint8_t* nv12;
    uint8_t* output;
    uint32_t width, height, qp, capacity;
};

struct Encoder {
    void* device = nullptr;
    int32_t (*encode)(void*, const EncodeJob&, uint32_t& written) = nullptr;
    uint32_t height_align = 16;

    int32_t submit(uint8_t* data, uint32_t bytes, uint32_t width, uint32_t height,
                   uint32_t qp, uint32_t& written) const;
};
} // namespace gpu::video
