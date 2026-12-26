// Intel AVC PAK storage, CABAC IDR headers and fixed-DC intra macroblocks
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "avc_layout.h"
#include "abi/endian.h"
#include "video/encode.h"
#include "video/avc_headers.h"

namespace fb::intel::pak {
using gpu::video::EncodeJob;
using gpu::video::H264;

struct Layout {
    H264 h{};
    uint32_t mbw, mbh, raw, recon, mv, status, batch, stream, guard, bytes;
    bool haswell;
    explicit Layout(const EncodeJob& j, bool hsw = false);

    void prepare(uint8_t* mem, const EncodeJob& j) const;
    int32_t finish(const uint8_t* mem, const EncodeJob& j, uint32_t& written) const;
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
    void insert(const Header& h, unsigned flags);
    void headers(const EncodeJob& j, unsigned slice_flags);
    void picture(const Layout& l, uint32_t base);
    void matrices();
    void macroblocks(const Layout& l, const EncodeJob& j);
};

inline Layout::Layout(const EncodeJob& j, bool hsw) : haswell(hsw) {
    h.width = j.width;
    h.height = (j.height + 15) & ~15u;
    mbw = h.width / 16;
    mbh = h.height / 16;
    // Keep generated commands before all variable-length bitstream writes.
    raw = 4096 + 9 * avc::row(h);
    recon = raw + avc::image(h);
    mv = recon + avc::image(h);
    status = mv + avc::page(mbw * mbh * 128);
    batch = status + (haswell ? avc::page(mbw * mbh * 16) : 0);
    stream = batch + 4096 + avc::page(48 * mbw * mbh);
    // Let even a low-QP high-entropy picture finish privately when it
    // exceeds the client limit. Budget 1 KiB per 384-byte macroblock,
    // plus header space. The upper bound excludes the final page.
    guard = stream + 4096 + avc::page(1024 * mbw * mbh);
    bytes = guard + 4096;
}

inline void Layout::prepare(uint8_t* mem, const EncodeJob& j) const {
    __builtin_memset(mem, 0, sizeof(uint32_t));
    __builtin_memset(mem + guard, 0xa5, 4096);
    tile(mem, j);
}

inline int32_t Layout::finish(const uint8_t* mem, const EncodeJob& j, uint32_t& written) const {
    const uint32_t n = abi::rd_le32(mem);
    const auto* data = mem + stream;
    for (unsigned i = guard; i < bytes; ++i) if (mem[i] != 0xa5) return abi::kErrIo;
    if (n > guard - stream) return abi::kErrIo;
    if (n > j.capacity) return abi::kErrTooBig;
    if (n < 16 || __builtin_memcmp(data, gpu::video::avc_aud, sizeof(gpu::video::avc_aud))) return abi::kErrIo;
    __builtin_memcpy(j.output, data, n);
    written = n;
    return 0;
}

inline void Layout::tile(uint8_t* mem, const EncodeJob& j) const {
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

inline void Header::put(uint32_t value, unsigned n) {
    while (n) {
        data[bits >> 3] |= ((value >> --n) & 1) << (7 - (bits & 7));
        ++bits;
    }
}

inline uint32_t* Batch::cmd(uint32_t op, unsigned n) {
    auto* p = dst;
    dst += n;
    __builtin_memset(p, 0, n * sizeof(*p));
    p[0] = op | (n - 2);
    return p;
}

inline void Batch::insert(const Header& h, unsigned flags) {
    auto* p = cmd(0x70480000, 2 + (h.bits + 31) / 32);
    p[1] = (((h.bits - 1) % 32 + 1) << 8) | flags;
    __builtin_memcpy(p + 2, h.data, (h.bits + 7) / 8);
}

inline void Batch::headers(const EncodeJob& j, unsigned slice_flags) {
    Header sets;
    constexpr unsigned prefix = sizeof(gpu::video::avc_aud);
    __builtin_memcpy(sets.data, gpu::video::avc_aud, prefix);
    sets.bits = 8 * (prefix + gpu::video::avc_headers(sets.data + prefix, sizeof(sets.data) - prefix,
                                                    j.width, j.height, true));
    insert(sets, 0);
    Header idr;
    idr.put(0x65, 8); idr.ue(0); idr.ue(2); idr.ue(0);
    idr.put(0, 4); idr.ue(0); idr.put(0, 6);
    idr.se(int(j.qp) - 26); idr.ue(1); // no deblocking
    while (idr.bits & 7) idr.put(1); // CABAC alignment
    insert(idr, slice_flags);
}

inline void Batch::picture(const Layout& l, uint32_t base) {
    auto* mode = cmd(0x70000000, 5);
    mode[1] = (1 << 17) | (1 << 8) | (1 << 4) | 2; // long, pre-deblock, encode, AVC
    // Haswell uses one surface descriptor and a macroblock status buffer.
    // Kaby Lake describes the source separately and has longer pipe state.
    for (unsigned id = 0; id <= (l.haswell ? 0u : 4u); id += 4) {
        auto* p = cmd(0x70010000, 6);
        p[1] = id;
        p[2] = ((l.h.height - 1) << 18) | ((l.h.width - 1) << 4);
        p[3] = 0x48000003 | ((avc::pitch(l.h) - 1) << 3);
        p[4] = (l.h.height + 31) & ~31u;
        if (!l.haswell) p[5] = p[4];
    }
    auto* pipes = cmd(0x70020000, l.haswell ? 61 : 65);
    pipes[1] = base + l.recon;
    pipes[7] = base + l.raw;
    if (l.haswell) pipes[10] = pipes[52] = base + l.status;
    pipes[13] = base + 4096;
    pipes[16] = pipes[13] + avc::row(l.h);
    auto* ind = cmd(0x70030000, 26);
    ind[6] = base + l.mv;
    ind[9] = base + l.status - 4096;
    ind[21] = base + l.stream;
    ind[24] = base + l.guard - 4096;
    auto* bsp = cmd(0x70040000, 10);
    bsp[1] = pipes[13] + 5 * avc::row(l.h);
}

inline void Batch::matrices() {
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
}

inline void Batch::macroblocks(const Layout& l, const EncodeJob& j) {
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
}
} // namespace fb::intel::pak
