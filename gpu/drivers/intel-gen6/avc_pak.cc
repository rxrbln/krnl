// Haswell B-step and newer AVC PAK commands, fields from Intel's gen75_mfc.c
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "avc_pak.h"

namespace fb::gen6::pak {
void Batch::build(const Layout& l, const EncodeJob& j, uint32_t base) {
    picture(l, base);
    auto* img = cmd(0x71000000, 16);
    img[1] = l.mbw * l.mbh - 1;
    img[2] = ((l.mbh - 1) << 16) | (l.mbw - 1);
    img[4] = 0x1484; // frame only, CABAC, 4:2:0, unpacked motion vectors
    img[6] = (3000 << 16) | 3816; // inter and intra macroblock bit limits
    img[10] = 0x8c000000;
    img[11] = 1 << 16;
    img[13] = 0x02010100;
    matrices();
    cmd(0x71020000, 71)[34] = base + l.mv;
    auto* slice = cmd(0x71030000, 11);
    slice[1] = 2;
    slice[3] = (1 << 27) | (j.qp << 16); // no deblocking
    slice[5] = l.mbh << 16;
    slice[6] = 0x440ba000; // final slice, headers, data and explicit tail
    headers(j, 0x5c); // escape after the four-byte prefix and NAL header
    macroblocks(l, j);
    cmd(0x70480000, 4)[1] = 0x826; // end of slice, five zero bytes
    cmd(0x13000080, 4); // MI_FLUSH_DW with video cache invalidate
    auto* status = cmd(0x12400000, 3); // MI_STORE_REGISTER_MEM, GGTT
    status[1] = 0x124a0; // MFC_BITSTREAM_BYTECOUNT_FRAME
    status[2] = base;
    *dst++ = reg::kBatchEnd;
}
} // namespace fb::gen6::pak
