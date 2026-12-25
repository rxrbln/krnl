// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#include "rdna_vcn_packets.h"

namespace fb::rdna::vcn {
Layout layout(uint32_t stream, const gpu::video::FrameInfo& h) {
    const uint32_t w = (h.width + 15) & ~15u, y = (h.height + 15) & ~15u;
    const uint32_t surface = pitch(w) * ((y + 63) & ~63u) * 3 / 2;
    const uint32_t count = stream == 0x13 ? 9 : references + 1;
    // AMD ac_vcn_dec.c calc_ctx_size_avc/hevc and VCN3 AV1 probability banks.
    uint32_t ctx = av1_context;
    if (stream == 7) ctx = count * ((w / 16 * ((y + 31) / 32 * 2) * 192 + 255) & ~255u);
    if (stream == 0x10) ctx = count * ((w + 255) / 16) * ((y + 255) / 16) * 16 + 52 * 1024;
    if (stream == 0x10 && h.ten_bit) {
        // Main 10 uses 64x64 CTBs and separate left-tile filter storage.
        const uint32_t ctb_pitch = pitch(((w + 63) / 64) * 16 * 16);
        ctx = count * ctb_pitch * ((y + 63) / 64) + 4096 + 2048 + ((y + 255) / 256) * 8192;
    }
    // VCN packs 10-bit reconstructed frames at 1.5x the NV12 allocation.
    // Exported P010 uses two bytes per sample.
    const uint32_t reference = h.ten_bit ? surface * 3 / 2 : surface;
    return {align64k(ctx), align64k(reference * count), align64k(output + surface * h.sample_bytes()),
            h.queue_depth(stream == 0x13 ? av1_slots : slots)};
}

Buffer commands(uint64_t base, uint32_t page, uint64_t dpb, bool av1) {
    Buffer b;
    b.bind(5, base + session);
    b.bind(0, base + page);
    if (dpb) {
        b.bind(1, dpb);
        b.bind(0x206, base + hardware);
        b.bind(av1 ? 4 : 0x204, base + page + scaling);
        b.bind(3, base + page + feedback);
        b.bind(0x100, base + page + bitstream);
        b.bind(2, base + page + output);
        b.reg(0x26d, 1);
    }
    b.pad(dpb ? 64 : 16);
    return b;
}

Buffer dispatch(uint64_t page, uint32_t length, uint32_t seq) {
    Buffer b;
    b.reg(0x10, 0);
    b.reg(0x0f, 0x80000014); // KMD packet start
    b.reg(0x431, 0); // VMID 0
    b.reg(0x3b4, uint32_t(page + ib));
    b.reg(0x3b5, (page + ib) >> 32);
    b.reg(0x25c, length);
    b.reg(0x27, seq);
    b.reg(0x10, uint32_t(page + fence));
    b.reg(0x11, (page + fence) >> 32);
    b.reg(0x0f, 0x80000000); // write completion fence
    b.reg(0x0f, 0x80000016); // end
    b.pad(32);
    return b;
}

Decode common_decode(uint32_t stream, const gpu::video::FrameInfo& h, uint32_t bytes) {
    Decode d{};
    d.stream = stream;
    d.width = h.width;
    d.height = h.height;
    d.bitstream_bytes = (bytes + 127) & ~127u;
    const auto mem = layout(stream, h);
    d.dpb_size = mem.dpb_bytes;
    d.target_size = uv_offset(h) * 3 / 2;
    d.context_size = stream == 0x13 ? av1_context : mem.context_bytes;
    d.session_size = hardware - session;
    const uint32_t mask = h.ten_bit || stream == 0x13 ? 63u : 31u;
    d.db_pitch = (h.width + mask) & ~mask;
    d.db_height = (h.height + 63) & ~63u;
    d.target_pitch = pitch(h.width);
    d.target_uv_pitch = d.target_pitch / 2;
    d.chroma_offset = uv_offset(h);
    d.write_combining = 1; // MIF write combining
    d.db_uv_pitch = (h.width / 2 + mask) & ~mask;
    return d;
}

Message picture(uint32_t handle, uint32_t seq, const gpu::video::Picture& pic,
                const gpu::video::H264& prev) {
    const auto& h = pic.state;
    Message m{};
    m.header = {40, sizeof(m), 2, 1, handle, seq, {2, 56, sizeof(m.decode), 0}};
    m.codec = {6, 56 + sizeof(m.decode), sizeof(m.avc), 0};
    m.decode = common_decode(7, h, pic.size); // H264_PERF
    auto& a = m.avc;
    a.profile = h.profile == 100 ? 2 : h.profile == 77 ? 1 : 0;
    a.level = h.level;
    a.sps = 0x84 | h.direct; // progressive, static DPB
    a.pps = h.transform8 | (h.constrained << 2) | (h.deblock << 3) |
            (h.weighted_bipred << 4) | (h.weighted_pred << 6) | (h.cabac << 8);
    a.chroma = 1;
    a.frame_bits = h.frame_bits - 4;
    a.poc_type = h.poc_type;
    a.poc_bits = h.poc_bits ? h.poc_bits - 4 : 0;
    a.refs = h.max_refs;
    a.l0_minus_one = h.l0 - 1;
    a.l1_minus_one = h.l1 - 1;
    a.qp = h.qp;
    a.cb = h.chroma;
    a.cr = h.second_chroma;
    a.frame = h.frame;
    a.poc[0] = a.poc[1] = h.poc;
    a.current = h.slot;
    __builtin_memset(a.slots, 0xff, sizeof(a.slots));
    // The firmware builds L0/L1 from the DPB before this picture's
    // marking operations. Both fields of each progressive frame are used.
    a.references = pic.idr ? 0 : prev.num_refs;
    for (unsigned i = 0; i < a.references; ++i) {
        const auto& ref = prev.refs[i];
        a.frames[i] = ref.frame;
        a.orders[i][0] = a.orders[i][1] = ref.poc;
        a.slots[i] = ref.slot;
        a.used |= 3u << (2 * i);
    }
    return m;
}
} // namespace fb::rdna::vcn
