// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#include "rdna_enc_packets.h"

namespace fb::rdna::venc {
bool build(uint32_t* dst, unsigned max_dw, unsigned& used_dw, uint64_t base, const Layout& mem,
           uint32_t width, uint32_t height, uint32_t qp, uint32_t capacity, unsigned* counts) {
    used_dw = 0;
    const auto l = layout(width, height, capacity);
    if (!dst || !l.bytes || !qp || qp > 51 || (base & 255) || base > UINT64_MAX - l.bytes ||
        mem.bytes != l.bytes || mem.input != l.input || mem.pitch != l.pitch || mem.uv != l.uv ||
        mem.output != l.output || mem.feedback != l.feedback || mem.dpb != l.dpb || mem.luma != l.luma) return false;
    unsigned n = 0, start = 0, size_field = 0;
    auto word = [&](uint32_t value) {
        if (n < max_dw) dst[n] = value;
        ++n;
    };
    auto addr = [&](uint32_t offset) {
        word((base + offset) >> 32);
        word(uint32_t(base + offset));
    };
    auto packet = [&](uint32_t id, auto... args) {
        word(4 * (2 + sizeof...(args)));
        word(id);
        (word(args), ...);
    };
    auto begin = [&](unsigned id) {
        start = n;
        word(24); word(1); word(0x10014); addr(0); word(0);
        size_field = n + 2;
        packet(2, 0, id, id == 2); // feedback only for encode
    };
    auto finish = [&](unsigned index) {
        if (size_field < max_dw) dst[size_field] = (n - size_field + 2) * 4;
        if (counts) counts[index] = n - start;
    };
    const uint32_t rows = (height + 15) & ~15u;
    begin(1);
    packet(0x01000001); // initialize
    packet(3, 1, width, rows, 0, rows - height, 0, 0, 0, 0);
    packet(0x00200001, 0, (width / 16) * (rows / 16)); // one slice
    packet(0x00200002, 0, 1, 0, 1, 1, 77, 42, 0, 0); // Main, CABAC
    packet(0x00200004, 0, 0, 0, 0, 0); // deblocking enabled
    packet(4, 1, 1); // one temporal layer
    packet(6, 0, 0); // constant QP
    packet(9, 0, 0, 0, 0, 0);
    packet(5, 0);
    packet(7, 0, 0, 30, 1, 0, 0, 0, 0);
    packet(5, 0);
    packet(8, qp, 0, 51, 0, 0, 0, 0);
    packet(0x01000004); // initialize rate control
    packet(0x01000005); // initialize VBV
    finish(0);

    begin(2);
    // DIRECT_OUTPUT_NALU carries Annex B bytes MSB first in each dword.
    auto nal = [&](unsigned type, const uint8_t* data, unsigned bytes) {
        const unsigned words = (bytes + 3) / 4;
        word(4 * (4 + words)); word(10); word(type); word(bytes);
        for (unsigned i = 0; i < words; ++i) {
            uint32_t packed = 0;
            for (unsigned j = 0; j < 4 && 4*i+j < bytes; ++j)
                packed |= uint32_t(data[4*i+j]) << (24 - 8*j);
            word(packed);
        }
    };
    constexpr auto& aud = gpu::video::avc_aud;
    nal(0, aud, sizeof(aud));
    uint8_t headers[64];
    const unsigned len = gpu::video::avc_headers(headers, sizeof(headers), width, height, true);
    unsigned split = 5;
    while (split + 4 < len && __builtin_memcmp(headers + split, "\0\0\0\1\x68", 5)) ++split;
    if (split + 4 >= len) return false;
    nal(2, headers, split);
    nal(3, headers + split, len - split);

    // Slice template: each COPY begins on a dword boundary. The firmware
    // inserts first_mb_in_slice and slice_qp_delta as Exp-Golomb codes.
    word(50 * 4); word(11);
    word(0x65000000); // IDR NAL
    word(0x11080000); // ue(7), ue(0), frame_num=0, ue(0), POC=0, marking=00
    word(0xe0000000); // deblock idc, alpha and beta all zero
    for (unsigned i = 3; i < 16; ++i) word(0);
    word(1); word(8);
    word(0x20000); word(0);
    word(1); word(19);
    word(0x20001); word(0);
    word(1); word(3);
    for (unsigned i = 5; i < 16; ++i) { word(0); word(0); }

    word(13 * 4); word(15); word(2); word(capacity);
    addr(l.input); addr(l.uv);
    word(l.pitch); word(l.pitch / 2); // pitch in Y samples and UV pairs
    word(0); word(UINT32_MAX); word(0); // linear input, no reference, reconstruct slot 0
    packet(0x00200003, 0, 0, 0, 0, 0, 0, 0, UINT32_MAX, 0, 0, 0, 0, UINT32_MAX, 0, 0, 0, 0, 1);

    // CONTEXT_BUFFER has two fixed arrays of 34 plane-offset pairs.
    word(153 * 4); word(17); addr(l.dpb);
    word(1); word(l.pitch); word(l.pitch); word(2);
    word(0); word(l.luma); word(3 * l.luma / 2); word(5 * l.luma / 2);
    for (unsigned i = 2; i < 34; ++i) { word(0); word(0); }
    word(0); word(l.pitch); word(l.pitch);
    for (unsigned i = 0; i < 68 + 6; ++i) word(0);
    word(28); word(18); word(0); addr(l.output); word(capacity); word(0);
    word(28); word(21); word(0); addr(l.feedback); word(16); word(40);
    packet(16, 0, 0, 0); // intra refresh off
    packet(12, 0, 0, 1, 0, 0, 0, 0); // limited-range NV12
    packet(13, 0, 1, 0, 0);
    packet(0x01000007); // balanced preset
    packet(0x01000003); // encode
    finish(1);
    begin(3);
    packet(0x01000002); // close
    finish(2);
    if (n > max_dw) return false;
    used_dw = n;
    return true;
}
} // namespace fb::rdna::venc
