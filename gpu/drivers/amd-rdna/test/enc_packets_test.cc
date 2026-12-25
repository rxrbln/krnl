// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#include "drivers/amd-rdna/rdna_enc_packets.h"
#include "video/h264.h"
#include <cassert>
#include <cstdio>

using namespace fb::rdna::venc;

// Emulate the firmware's slice-header COPY operations at QP 26. Both
// first_mb_in_slice and slice_qp_delta are Exp-Golomb zero in this test.
static void check(unsigned w, unsigned h) {
    constexpr uint64_t base = 0x12ffff0000ull;
    constexpr uint32_t capacity = abi::kAvcOutputBytes;
    auto l = layout(w, h, capacity);
    assert(l.uv == l.input + l.pitch * ((h + 15) & ~15u));
    assert(l.output >= l.uv + (l.uv - l.input) / 2 && l.output + capacity <= l.feedback);
    assert(l.dpb >= l.feedback + 64 && l.dpb + 3*l.luma <= l.bytes);
    uint32_t batch[1024]{};
    unsigned n, counts[3];
    assert(build(batch, 1024, n, base, l, w, h, 26, capacity, counts));
    assert(n == counts[0] + counts[1] + counts[2]);
    uint8_t stream[128]{};
    unsigned bits = 0;
    auto copy = [&](uint32_t v, unsigned count) {
        assert(count <= 32 && bits + count <= sizeof(stream)*8);
        for (unsigned j = 0; j < count; ++j, ++bits)
            stream[bits/8] |= ((v >> (31-j)) & 1) << (7 - bits%8);
    };
    auto address = [](const uint32_t* p) { return (uint64_t(p[0]) << 32) | p[1]; };
    unsigned off = 0, units = 0;
    for (unsigned i = 0; i < 3; ++i) {
        const auto* p = batch + off;
        off += counts[i];
        assert(p[0] == 24 && p[1] == 1 && p[2] == 0x10014 && address(p+3) == base);
        assert(p[6] == 20 && p[7] == 2 && p[8] == (counts[i]-6)*4 && p[9] == i+1 && p[10] == (i==1));
        while (p < batch + off) {
            assert(p[0] >= 8 && !(p[0] & 3) && p[0]/4 <= unsigned(batch + off - p));
            switch (p[1]) {
            case 10:
                assert(p[0] == 16 + ((p[3]+3) & ~3u));
                for (unsigned b = 0; b < p[3]; ++b) copy(p[4+b/4] << (8*(b%4)), 8);
                ++units;
                break;
            case 11: {
                assert(p[0] == 200 && units == 3);
                copy(1, 32);
                unsigned src = 2;
                for (unsigned j = 18; j < 50 && p[j]; j += 2) {
                    if (p[j] == 1) copy(p[src++], p[j+1]);
                    else {
                        assert(p[j] == 0x20000 || p[j] == 0x20001);
                        copy(0x80000000, 1);
                    }
                }
                while (bits % 8) copy(0x80000000, 1);
                break;
            }
            case 15: assert(address(p+4) == base+l.input && address(p+6) == base+l.uv); break;
            case 17: assert(p[0] == 612 && address(p+2) == base+l.dpb); break;
            case 18: assert(address(p+3) == base+l.output && p[5] == capacity); break;
            case 21: assert(address(p+3) == base+l.feedback); break;
            }
            p += p[0]/4;
        }
        assert(p == batch + off);
    }
    gpu::video::Picture pic{};
    assert(gpu::video::parse({}, stream, bits/8, pic));
    assert(pic.idr && pic.state.visible_width == w && pic.state.visible_height == h);
    assert(pic.state.cabac && pic.state.deblock && pic.state.profile == 77);
    unsigned limit = n - 1;
    batch[limit] = 0xcafe;
    assert(!build(batch, limit, n, base, l, w, h, 26, capacity) && !n && batch[limit] == 0xcafe);
    assert(!build(batch, 1024, n, base, l, w, h, 52, capacity));
    l.output = l.input;
    assert(!build(batch, 1024, n, base, l, w, h, 26, capacity));
}

int main() {
    check(320, 238);
    check(1280, 720);
    check(1920, 1080);
    check(1920, 1088);
    uint32_t feedback[16]{};
    assert(!output_bytes(feedback));
    feedback[1] = 1;
    feedback[6] = 42;
    feedback[8] = 12;
    assert(output_bytes(feedback) == 30);
    feedback[8] = 43;
    assert(!output_bytes(feedback));
    puts("VCN3 AVC encode packets and IDR headers passed");
}
