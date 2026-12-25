// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#pragma once
#include "drivers/amd-rdna/rdna_cg.h"
#include "drivers/amd-rdna/rdna_vcn_packets.h"
#include "video/decode.h"
#include "video/encode.h"
#include "drivers/amd-rdna/rdna_jpeg.h"

namespace fb::rdna {
static_assert(vcn::slots == gpu::video::Session::capacity && vcn::streams == gpu::video::Decoder::sessions);
struct Device;
struct Vcn {
    gpu::video::Decoder decoder;
    JpegEngine jpeg;
    struct Encode {
        gpu::video::Encoder api;
        uint32_t stage = 0, offset = 0, bytes = 0;
    } enc;
    bool firmware = false, jpeg_idle = false;
    uint32_t soc_min = 0, soc_max = 0, soc_floor = 0;
    uint32_t psp_queue = 0, psp_seq = 0, allocation = 0, base = 0, tail = 0;
    struct Stream {
        vcn::Layout mem{};
        uint32_t start = 0, bytes = 0;
        uint64_t high = 0;
        uint32_t session = 0, retiring = 0;
        uint32_t last_page = 0, last_seq = 0;
        bool jpeg = false;
        uint64_t submitted[vcn::slots]{}, closed = 0;
    } streams[vcn::streams];
    uint32_t page(unsigned index) const {
        const auto& s = streams[index / vcn::slots];
        return s.start + s.mem.slot(index % vcn::slots);
    }
    bool requested = false, lost = false;
    uint32_t stage = 0;
};
bool vcn_load_sram(Device&, uint64_t, uint32_t);
bool video_output(Device&, uint32_t, uint32_t, gpu::video::Output, const gpu::video::FrameInfo&);
void vcn_start(Device&);
} // namespace fb::rdna
