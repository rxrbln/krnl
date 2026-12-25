// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#include "avc_pak.h"

namespace fb::gen8::pak {
Layout::Layout(const EncodeJob& j) {
    h.width = j.width;
    h.height = (j.height + 15) & ~15u;
    mbw = h.width / 16;
    mbh = h.height / 16;
    // Keep generated commands before all variable-length bitstream writes.
    raw = 4096 + 9 * avc::row(h);
    recon = raw + avc::image(h);
    mv = recon + avc::image(h);
    batch = mv + avc::page(mbw * mbh * 128);
    stream = batch + 4096 + avc::page(48 * mbw * mbh);
    // Let even a low-QP high-entropy picture finish privately when it
    // exceeds the client limit. Budget 1 KiB per 384-byte macroblock,
    // plus header space. The upper bound excludes the final page.
    guard = stream + 4096 + avc::page(1024 * mbw * mbh);
    bytes = guard + 4096;
}

void Layout::tile(uint8_t* mem, const EncodeJob& j) const {
    for (unsigned plane = 0; plane < 2; ++plane) {
        const auto* src = j.nv12 + plane * j.width * j.height;
        auto* dst = mem + raw + plane * avc::uv_offset(h);
        unsigned rows = j.height >> plane;
        for (unsigned y = 0; y < (h.height >> plane); ++y) {
            auto* row = dst + (y & ~31u) * avc::pitch(h) + (y & 31) * 16;
            const auto* line = src + (y < rows ? y : rows - 1) * j.width;
            for (unsigned x = 0; x < j.width; x += 16)
                __builtin_memcpy(row + x * 32, line + x, 16);
        }
    }
}

void Header::put(uint32_t value, unsigned n) {
    while (n) {
        data[bits >> 3] |= ((value >> --n) & 1) << (7 - (bits & 7));
        ++bits;
    }
}

uint32_t* Batch::cmd(uint32_t op, unsigned n) {
    auto* p = dst;
    dst += n;
    __builtin_memset(p, 0, n * sizeof(*p));
    p[0] = op | (n - 2);
    return p;
}

void Batch::insert(const Header& h, bool slice) {
    auto* p = cmd(0x70480000, 2 + (h.bits + 31) / 32);
    p[1] = (((h.bits - 1) % 32 + 1) << 8) | (slice ? 0x405c : 0);
    __builtin_memcpy(p + 2, h.data, (h.bits + 7) / 8);
}

void Batch::headers(const EncodeJob& j) {
    Header sets;
    constexpr unsigned prefix = sizeof(gpu::video::avc_aud);
    __builtin_memcpy(sets.data, gpu::video::avc_aud, prefix);
    sets.bits = 8 * (prefix + gpu::video::avc_headers(sets.data + prefix, sizeof(sets.data) - prefix,
                                                    j.width, j.height, true));
    insert(sets);
    Header idr;
    idr.put(0x65, 8); idr.ue(0); idr.ue(2); idr.ue(0);
    idr.put(0, 4); idr.ue(0); idr.put(0, 6);
    idr.se(int(j.qp) - 26); idr.ue(1); // no deblocking
    while (idr.bits & 7) idr.put(1); // CABAC alignment
    insert(idr, true);
}

void Batch::build(const Layout& l, const EncodeJob& j, uint32_t base) {
    auto* mode = cmd(0x70000000, 5);
    mode[1] = (1 << 17) | (1 << 8) | (1 << 4) | 2; // long, pre-deblock, encode, AVC
    for (unsigned id = 0; id <= 4; id += 4) {
        auto* p = cmd(0x70010000, 6);
        p[1] = id;
        p[2] = ((l.h.height - 1) << 18) | ((l.h.width - 1) << 4);
        p[3] = 0x48000003 | ((avc::pitch(l.h) - 1) << 3);
        p[4] = p[5] = (l.h.height + 31) & ~31u;
    }
    auto* pipes = cmd(0x70020000, 65);
    pipes[1] = base + l.recon;
    pipes[7] = base + l.raw;
    pipes[13] = base + 4096;
    pipes[16] = pipes[13] + avc::row(l.h);
    auto* ind = cmd(0x70030000, 26);
    ind[6] = base + l.mv;
    ind[9] = base + l.batch - 4096;
    ind[21] = base + l.stream;
    ind[24] = base + l.guard - 4096;
    auto* bsp = cmd(0x70040000, 10);
    bsp[1] = pipes[13] + 5 * avc::row(l.h);
    auto* img = cmd(0x71000000, 21);
    img[1] = l.mbw * l.mbh;
    img[2] = ((l.mbh - 1) << 16) | (l.mbw - 1);
    img[4] = 0x1594; // frame only, 4:2:0, unpacked motion vectors
    img[5] = 0x0800008f; // allow PCM for oversized blocks
    img[6] = (4095 << 16) | 2700;
    img[10] = 0xffffc000;
    img[12] = 1 << 18;
    for (unsigned i = 0; i < 4; ++i) {
        auto* p = cmd(0x70070000, 18);
        p[1] = i;
        __builtin_memset(p + 2, 16, i < 2 ? 48 : 64);
    }
    for (unsigned i = 0; i < 4; ++i) {
        auto* p = cmd(0x70080000, 34);
        p[1] = i;
        for (unsigned k = 0; k < (i < 2 ? 24u : 32u); ++k) p[2+k] = 0x10001000;
    }
    cmd(0x71020000, 71)[34] = base + l.mv;
    auto* slice = cmd(0x71030000, 11);
    slice[1] = 2;
    slice[3] = (1 << 27) | (j.qp << 16);
    slice[5] = l.mbh << 16;
    slice[6] = 0x604b3000; // final slice, headers and data, RBSP
    slice[9] = 0x0d000000;
    headers(j);
    for (unsigned y = 0; y < l.mbh; ++y) for (unsigned x = 0; x < l.mbw; ++x) {
        auto* p = cmd(0x71490000, 12);
        p[3] = 0xe2000 | (23 << 8); // intra16 DC, all coded block flags
        p[4] = 0xffff0000 | (y << 8) | x;
        p[5] = 0x000f000f;
        p[6] = j.qp | ((x + 1 == l.mbw && y + 1 == l.mbh) << 26);
        p[7] = 2; // DC prediction
        // Both left halves, top, top-right and top-left neighbours in this slice.
        p[9] = (x ? 0x60 : 0) | (y ? 0x10 : 0) | (y && x + 1 < l.mbw ? 8 : 0) | (x && y ? 4 : 0);
    }
    cmd(0x13000080, 4); // MI_FLUSH_DW with video cache invalidate
    auto* status = cmd(0x12000000, 4); // MI_STORE_REGISTER_MEM, PPGTT
    status[1] = 0x128a0; // MFC_BITSTREAM_BYTECOUNT_FRAME
    status[2] = base;
    *dst++ = reg::kMiBatchEnd;
}
} // namespace fb::gen8::pak
