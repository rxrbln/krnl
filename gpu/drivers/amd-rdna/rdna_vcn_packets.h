// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
// VCN 3 decode ABI. See AMD ac_vcn_dec.h, vcn_v2_0.c and vcn_v3_0.c.
// All addresses and packet sizes come from the private allocation below.
#pragma once
#include "video/h264.h"

namespace fb::rdna::vcn {
constexpr uint32_t mib = 1u << 20;
constexpr uint32_t stack = 0, context = 128u << 10, shared = 640u << 10;
constexpr uint32_t ring = 0xb0000, ring_words = 4096;
// Only the firmware, ring, test page and restart marker persist at idle.
constexpr uint32_t probe = 0xc0000, live = 0xf0000, live_magic = 0x56434e33, allocation_bytes = mib;
constexpr uint32_t create = 0, destroy = 0x10000, session = 0x20000, hardware = 0x40000;
constexpr uint32_t references = gpu::video::max_h264_refs, slots = 8, av1_slots = 2, streams = 2;
constexpr uint32_t ib = 0x1000, fence = 0x1200, feedback = 0x2000, scaling = 0x3000;
constexpr uint32_t bitstream = 0x9000, output = bitstream + mib;
constexpr uint32_t av1_context = 36416512;
constexpr uint32_t pitch(uint32_t width) { return (width + 255) & ~255u; }
constexpr uint32_t align64k(uint32_t size) { return (size + 65535) & ~65535u; }

// VCN3 static DPB. Use a fixed reference capacity across sequence headers,
// with a separately sized output queue for display reordering.
struct Layout {
    uint32_t context_bytes, dpb_bytes, stride, pages;
    constexpr uint32_t slot(unsigned i) const { return hardware + context_bytes + i * stride; }
    constexpr uint32_t bytes() const { return slot(pages); }
};
Layout layout(uint32_t stream, const gpu::video::FrameInfo& h);
static_assert(gpu::video::max_access_unit <= output - bitstream);
static_assert(streams * (slots + 2) * 32 < ring_words);

struct Buffer {
    uint32_t words[64]{};
    uint32_t count = 0;
    void reg(uint32_t addr, uint32_t value) {
        words[count++] = addr;
        words[count++] = value;
    }
    void bind(uint32_t cmd, uint64_t addr) {
        reg(0x10, uint32_t(addr));
        reg(0x11, addr >> 32);
        reg(0x0f, cmd << 1);
    }
    void pad(unsigned target) {
        while (count < target) reg(0x29, 0);
    }
};

Buffer commands(uint64_t base, uint32_t page, uint64_t dpb = 0, bool av1 = false);

Buffer dispatch(uint64_t page, uint32_t length, uint32_t seq);

struct Index { uint32_t id, offset, size, filled; };
struct Header {
    uint32_t header_size, total, count, type, handle, sequence;
    Index first;
};
struct Avc {
    uint32_t profile, level, sps, pps;
    uint8_t chroma, luma_depth, chroma_depth, frame_bits, poc_type, poc_bits, refs, reserved;
    int8_t qp, qs, cb, cr;
    uint8_t slice_groups, map_type, l0_minus_one, l1_minus_one;
    uint16_t group_change_rate, reserved16;
    uint8_t scaling_lists[224];
    uint32_t frame, frames[16];
    int32_t poc[2], orders[16][2];
    uint32_t current, references;
    uint8_t slots[16];
    uint32_t reserved_mvc[157];
    uint32_t missing, used;
};
struct Decode {
    uint32_t stream, flags, width, height;
    uint32_t bitstream_bytes, dpb_size, target_size, unused0[2], context_size, session_size;
    uint32_t unused1[7];
    uint32_t db_pitch, db_height, db_layout[5];
    uint32_t target_pitch, target_uv_pitch, target_layout[9];
    uint32_t chroma_offset, unused2[3], write_combining, db_uv_pitch, reserved[5];
};
static_assert(sizeof(Decode) == 47 * 4);

struct Message {
    Header header;
    Index codec;
    Decode decode;
    Avc avc;
};
static_assert(sizeof(Header) == 40 && sizeof(Avc) == 1124 && sizeof(Message) == 1368);
constexpr uint32_t row_pitch(const gpu::video::FrameInfo& h) { return pitch(h.width) * h.sample_bytes(); }
constexpr uint32_t uv_offset(const gpu::video::FrameInfo& h) { return row_pitch(h) * h.height; }

Decode common_decode(uint32_t stream, const gpu::video::FrameInfo& h, uint32_t bytes);

Message picture(uint32_t handle, uint32_t seq, const gpu::video::Picture& pic,
                const gpu::video::H264& prev);
} // namespace fb::rdna::vcn
