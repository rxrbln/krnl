// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#include "avc_packets.h"
#include "video/annexb.h"

namespace fb::gen8::avc {
unsigned build(uint32_t* dst, unsigned capacity, uint32_t base, const gpu::video::Picture& pic,
               const H264& prev, const uint8_t* data) {
    const auto& h = pic.state;
    const unsigned refs = pic.idr ? 0 : prev.num_refs;
    if (!dst || !data || !h.valid_extent() || ((h.width | h.height) & 15) || h.ten_bit ||
        h.native() != gpu::video::Format::NV12 || h.slot >= slots || refs >= slots ||
        (base & 4095) || bytes(h) > UINT32_MAX - base || pic.size > gpu::video::max_access_unit ||
        pic.size < 5 || gpu::video::start_code(data, 0, pic.size) != 0) return 0;
    for (unsigned i = 0; i < refs; ++i)
        if (prev.refs[i].slot >= slots || prev.refs[i].slot == h.slot || prev.refs[i].long_term) return 0;

    // 316 fixed words, seven for each slice, four for each lookahead,
    // plus MI_BATCH_BUFFER_END and optional padding to a QWord.
    if (capacity < 324) return 0;
    unsigned n = 0;
    auto command = [&](uint32_t op, unsigned count) {
        auto* p = dst + n;
        __builtin_memset(p, 0, count * 4);
        p[0] = op | (count - 2);
        n += count;
        return p;
    };
    auto* mode = command(0x70000000, 5); // MFX_PIPE_MODE_SELECT
    mode[1] = 2 | (1u << 9); // AVC, short format, post-deblock output
    auto* surf = command(0x70010000, 6);
    surf[2] = ((h.height - 1) << 18) | ((h.width - 1) << 4);
    surf[3] = (4u << 28) | (1u << 27) | ((pitch(h) - 1) << 3) | 3; // NV12, tiled Y
    surf[4] = surf[5] = (h.height + 31) & ~31u;
    auto* pipes = command(0x70020000, 68); // MFX_PIPE_BUF_ADDR_STATE
    pipes[4] = base + surface(h, h.slot);
    pipes[13] = base + scratch; // intra
    pipes[16] = base + scratch + row(h); // deblocking
    auto* indirect = command(0x70030000, 26);
    indirect[1] = base + bitstream;
    indirect[4] = base + bitstream + gpu::video::max_access_unit - 4096;
    auto* bsp = command(0x70040000, 10);
    bsp[1] = base + scratch + 5 * row(h); // BSD/MPC
    bsp[4] = base + scratch + 7 * row(h); // MPR

    auto* dpb = command(0x71260000, 27); // MFD_AVC_DPB_STATE
    auto* ids = command(0x71250000, 10);
    ids[1] = 1; // use stable frame store IDs, no remapping
    auto* img = command(0x71000000, 21);
    img[1] = (h.width / 16) * (h.height / 16);
    img[2] = ((h.height / 16 - 1) << 16) | (h.width / 16 - 1);
    img[3] = ((uint32_t(h.second_chroma) & 31) << 24) | ((uint32_t(h.chroma) & 31) << 16) |
             (h.weighted_pred << 12) | (h.weighted_bipred << 10);
    img[4] = (1u << 10) | (h.cabac << 7) | (!h.reference << 6) | (h.constrained << 5) |
             (h.direct << 4) | (h.transform8 << 3) | (1u << 2);
    img[5] = 1u << 27;
    img[13] = (refs << 24) | (h.l1 << 16) | (h.l0 << 8) | (uint32_t(h.qp) & 255);
    img[14] = ((h.poc_type ? 0 : h.poc_bits - 4) << 24) | ((h.frame_bits - 4) << 16) |
              (h.deblock << 15) | (h.poc_type << 2);
    img[15] = h.frame << 16;
    for (unsigned matrix = 0; matrix < 4; ++matrix) {
        auto* qm = command(0x70070000, 18);
        qm[1] = matrix;
        __builtin_memset(qm + 2, 16, matrix < 2 ? 48 : 64);
    }
    auto* direct = command(0x71020000, 71);
    direct[34] = base + mv(h, h.slot);
    direct[69] = direct[70] = h.poc;
    // Fill unused addresses too, so error concealment stays in this session.
    const unsigned fallback = refs ? prev.refs[0].slot : h.slot;
    for (unsigned i = 0; i < 16; ++i) {
        pipes[19 + 2*i] = base + surface(h, fallback);
        direct[1 + 2*i] = base + mv(h, fallback);
    }
    for (unsigned i = 0; i < refs; ++i) {
        const auto& ref = prev.refs[i];
        const auto s = ref.slot;
        pipes[19 + 2*s] = base + surface(h, s);
        direct[1 + 2*s] = base + mv(h, s);
        direct[37 + 2*s] = direct[38 + 2*s] = ref.poc;
        dpb[2] |= 3u << (2*s);
        dpb[3 + s/2] |= (ref.frame & 65535u) << (16*(s & 1));
    }

    // The parser validated the slices. MFD starts at each NAL header
    // and needs the next slice address to establish the macroblock extent.
    uint32_t pos = 3, end = gpu::video::start_code(data, pos + 1, pic.size);
    while (true) {
        const bool last = end == pic.size;
        if (end < pos + 2 || capacity - n < (last ? 8u : 19u)) return 0;
        uint32_t next = end;
        if (!last) {
            if (end + 5 > pic.size) return 0;
            next = gpu::video::start_code(data, end + 4, pic.size);
            auto* look = command(0x71270000, 4);
            look[1] = next - end - 3;
            look[2] = end + 3;
        }
        auto* bsd = command(0x71280000, 7);
        bsd[1] = end - pos;
        bsd[2] = pos;
        bsd[3] = 1u << 29;
        bsd[4] = (1u << 7) | (last << 3);
        bsd[5] = 0x80000003;
        if (last) break;
        pos = end + 3;
        end = next;
    }
    dst[n++] = 0x05000000; // MI_BATCH_BUFFER_END
    if (n & 1) {
        if (n == capacity) return 0;
        dst[n++] = 0;
    }
    return n;
}
} // namespace fb::gen8::avc
