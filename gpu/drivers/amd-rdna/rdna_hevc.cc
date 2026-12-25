// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#include "rdna_hevc.h"

namespace fb::rdna::vcn {
HevcMessage hevc_picture(uint32_t handle, uint32_t seq, const gpu::video::Hevc& h,
                         const gpu::video::Hevc&, uint32_t bytes) {
    HevcMessage m{};
    m.header = {40, sizeof(m), 2, 1, handle, seq, {2, 56, sizeof(m.decode), 0}};
    m.codec = {0x0d, 56 + sizeof(m.decode), sizeof(m.hevc), 0};
    m.decode = common_decode(0x10, h, bytes);
    auto& a = m.hevc;
    a.sps = (h.amp << 1) | (h.sao << 2) | (h.temporal_mvp << 6) | (h.smoothing << 7) |
            ((h.rps_bits != 0) << 11);
    a.pps = (h.sign_hiding << 2) | (h.cabac_init << 3) | (h.constrained << 4) |
            (h.transform_skip << 5) | (h.cu_qp_delta << 6) | (h.chroma_offsets << 7) |
            (h.weighted_pred << 8) | (h.weighted_bipred << 9) | (h.bypass << 10) |
            (h.wpp << 12) | (h.loop_filter << 15) | (h.deblock_override << 16) |
            (h.deblock_disabled << 17);
    a.chroma = 1;
    a.luma_depth = a.chroma_depth = h.ten_bit ? 2 : 0;
    a.p010_mode = a.msb_mode = h.ten_bit;
    a.poc_bits = h.poc_bits - 4;
    a.buffering = h.max_refs;
    a.min_cb = h.min_cb - 3;
    a.diff_cb = h.diff_cb;
    a.min_tb = h.min_tb - 2;
    a.diff_tb = h.diff_tb;
    a.inter_depth = h.inter_depth;
    a.intra_depth = h.intra_depth;
    a.extra_bits = h.extra_bits;
    a.l0 = h.l0;
    a.l1 = h.l1;
    a.cb = h.cb;
    a.cr = h.cr;
    a.beta = h.beta;
    a.tc = h.tc;
    a.qp_depth = h.qp_depth;
    a.parallel_merge = h.parallel_merge;
    a.qp = h.qp;
    a.current = h.slot;
    a.poc = h.poc;
    a.highest_tid = 0xff;
    a.non_reference = !h.reference;
    a.rps_bits = h.rps_bits;
    __builtin_memset(a.scaling_dc, 16, sizeof(a.scaling_dc));
    __builtin_memset(a.slots, 0x7f, sizeof(a.slots));
    __builtin_memset(a.before, 0xff, sizeof(a.before));
    __builtin_memset(a.after, 0xff, sizeof(a.after));
    __builtin_memset(a.long_term, 0xff, sizeof(a.long_term));
    // The RPS arrays index the compact list, which in turn names DPB slots.
    // The parser appended the current picture only for subsequent users.
    unsigned before = 0, after = 0;
    for (unsigned i = 0; i < h.num_refs; ++i) {
        const auto& ref = h.refs[i];
        if (ref.slot == h.slot) continue;
        a.slots[i] = ref.slot;
        a.orders[i] = ref.poc;
        if (!ref.used) continue;
        if (ref.poc < h.poc) a.before[before++] = i;
        else a.after[after++] = i;
    }
    return m;
}
} // namespace fb::rdna::vcn
