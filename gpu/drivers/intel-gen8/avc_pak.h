// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
// Gen9 AVC PAK, I16x16 with fixed DC prediction. Command fields follow
// Intel's i965_avc_encoder.c and gen8_mfc_avc_pak_object_intra.
#pragma once
#include "video/encode.h"
#include "video/avc_headers.h"
#include "avc_packets.h"
#include "regs.h"

namespace fb::gen8::pak {
using gpu::video::EncodeJob;
using gpu::video::H264;

struct Layout {
    H264 h{};
    uint32_t mbw, mbh, raw, recon, mv, batch, stream, guard, bytes;
    explicit Layout(const EncodeJob& j);

    void tile(uint8_t* mem, const EncodeJob& j) const;
};

struct Header {
    uint8_t data[32]{0,0,0,1};
    unsigned bits = 32;
    void put(uint32_t value, unsigned n = 1);
    void ue(unsigned v) { ++v; put(v, 1 + 2 * (31 - __builtin_clz(v))); }
    void se(int v) { ue(v > 0 ? 2 * v - 1 : -2 * v); }
};

struct Batch {
    uint32_t* dst;
    uint32_t* cmd(uint32_t op, unsigned n);
    void insert(const Header& h, bool slice = false);
    void headers(const EncodeJob& j);
    void build(const Layout& l, const EncodeJob& j, uint32_t base);
};
} // namespace fb::gen8::pak
