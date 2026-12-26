// Kaby Lake AVC PAK commands following Intel's i965_avc_encoder.c
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "avc_pak.h"

namespace fb::gen8::pak {
void Batch::build(const Layout& l, const EncodeJob& j, uint32_t base) {
    picture(l, base);
    auto* img = cmd(0x71000000, 21);
    img[1] = l.mbw * l.mbh;
    img[2] = ((l.mbh - 1) << 16) | (l.mbw - 1);
    img[4] = 0x1594; // frame only, 4:2:0, unpacked motion vectors
    img[5] = 0x0800008f; // allow PCM for oversized blocks
    img[6] = (4095 << 16) | 2700;
    img[10] = 0xffffc000;
    img[12] = 1 << 18;
    matrices();
    cmd(0x71020000, 71)[34] = base + l.mv;
    auto* slice = cmd(0x71030000, 11);
    slice[1] = 2;
    slice[3] = (1 << 27) | (j.qp << 16);
    slice[5] = l.mbh << 16;
    slice[6] = 0x604b3000; // final slice, headers and data, RBSP
    slice[9] = 0x0d000000;
    headers(j, 0x405c);
    macroblocks(l, j);
    cmd(0x13000080, 4); // MI_FLUSH_DW with video cache invalidate
    auto* status = cmd(0x12000000, 4); // MI_STORE_REGISTER_MEM, PPGTT
    status[1] = 0x128a0; // MFC_BITSTREAM_BYTECOUNT_FRAME
    status[2] = base;
    *dst++ = reg::kMiBatchEnd;
}
} // namespace fb::gen8::pak
