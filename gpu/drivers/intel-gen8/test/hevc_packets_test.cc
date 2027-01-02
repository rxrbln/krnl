// Copyright (C) 2027 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#include "drivers/intel-gen8/hevc_packets.h"
#include "video/annexb.h"
#include <cassert>
#include <cstdio>
#include <vector>

using namespace gpu::video;
using fb::gen8::hcp::Batch;
using fb::gen8::hevc::emit;

static void weighted_b() {
    // A single B slice header at POC 4 between two references, one byte
    // of dummy slice data. The longer L0 list must wrap to the past again.
    const uint8_t data[] = {0,0,1,0,1,0xe0,0x84,0x89,0x27,0x5a,0xa4,0xc8,0x56,0x61,0x47,8,2,0x24,0x80};
    AccessUnit prev{}, pic{};
    auto& p = prev.hevc;
    p.width = p.visible_width = 320;
    p.height = p.visible_height = 240;
    p.min_cb = 3;
    p.min_tb = 2;
    p.diff_cb = p.diff_tb = 3;
    p.poc_bits = p.prev_tid0 = 8;
    p.max_refs = 3;
    p.sao = p.temporal_mvp = p.weighted_bipred = true;
    p.num_refs = 2;
    p.refs[0] = {0, 2, false};
    p.refs[1] = {8, 4, false};
    auto& h = pic.hevc;
    assert(parse_hevc(p, data, sizeof(data), h, pic.offset, pic.size, pic.idr));
    assert(h.poc == 4 && !pic.idr && h.slice.type == 0 && h.slice.header_bytes == sizeof(data) - 1);
    uint32_t words[510];
    Batch b{words, 509};
    assert(emit(b, pic, prev, data) && b.used == 509);
    for (unsigned i = 0; i < 20; ++i) {
        auto* matrix = words + i * 18;
        assert(matrix[0] == 0x73840010 && matrix[2] == 0x10101010);
        assert((matrix[1] >> 5) == (i < 12 ? 0u : 16u));
        assert(matrix[17] == (i < 6 ? 0u : 0x10101010u));
    }
    auto* picture = words + 360;
    assert(picture[0] == 0x7390001d && picture[1] == (29 << 16 | 39) && picture[2] == 0xcc);
    auto* slice = picture + 31;
    assert(slice[0] == 0x73940009 && slice[3] == (28 << 6 | 0x24) && slice[5] == 18);
    assert(slice[4] == (4 << 26 | 3 << 23 | 3 << 19 | 3 << 16 | 0x3000));
    auto* l0 = slice + 11;
    auto* l1 = l0 + 18;
    assert(l0[0] == 0x73920010 && l0[1] == 4 && l1[1] == 3);
    assert(l0[2] == 0x1a04 && l0[3] == 0x4fc && l0[4] == 0x204);
    assert(l1[2] == 0x4fc && l1[3] == 0x204);
    auto* wp = l1 + 18;
    assert(wp[0] == 0x73930020 && !wp[1] && wp[2] == 0xfffe && wp[18] == 0x38fdd503);
    assert(wp[34] == 0x73930020 && wp[35] == 1 && !wp[36] && !wp[52]);
    assert(wp[68] == 0x73a00001 && wp[69] == sizeof(data) && !wp[70]);
    for (unsigned n = 0; n < b.used; ++n) {
        words[n] = 0xdeadbeef;
        Batch short_batch{words, n};
        assert(!emit(short_batch, pic, prev, data) && words[n] == 0xdeadbeef);
    }
    b.used = 0;
    h.slice.qp = -1;
    assert(!emit(b, pic, prev, data));
    h.slice.qp = 28;
    h.slot = 4;
    assert(!emit(b, pic, prev, data));
    h.slot = 0;
    h.slice.collocated = 2;
    assert(!emit(b, pic, prev, data));

    // IDR with a WPP entry point containing an emulation-prevention byte.
    // Byte counts given to HCP include both 00 00 01 and the skipped 03.
    const uint8_t idr[] = {0,0,1,40,1,0xae,0x81,0,0,3,0,0,4,0x80};
    p.wpp = true;
    p.sao = false;
    assert(parse_hevc(p, idr, sizeof(idr), h, pic.offset, pic.size, pic.idr));
    assert(emit(b, pic, prev, idr) && b.used == 405 && slice[5] == sizeof(idr) - 1);
    assert(!parse_hevc(p, idr, sizeof(idr) - 1, h, pic.offset, pic.size, pic.idr));
}

static void main10() {
    // IDR without SAO, slice_qp_delta = 0. Vary the PPS init_qp_minus26.
    const uint8_t data[] = {0,0,1,40,1,0xaf,0x80};
    AccessUnit prev{}, pic{};
    auto& p = prev.hevc;
    p.width = p.visible_width = 320;
    p.height = p.visible_height = 240;
    p.min_cb = 3;
    p.min_tb = 2;
    p.diff_cb = p.diff_tb = 3;
    p.ten_bit = true;
    uint32_t words[405];
    for (int qp : {-12, -1, 0, 51}) {
        p.qp = qp - 26;
        assert(parse_hevc(p, data, sizeof(data), pic.hevc, pic.offset, pic.size, pic.idr));
        assert(pic.idr && pic.hevc.slice.qp == qp && pic.hevc.native() == Format::P010);
        Batch b{words, 405};
        assert(emit(b, pic, prev, data));
        assert(words[360 + 5] == 0x12000000);
        const unsigned magnitude = qp < 0 ? -qp : qp;
        assert(words[360 + 31 + 3] == ((magnitude << 6) | (qp < 0 ? 0xeu : 6u)));
    }
    for (int qp : {-13, 52}) {
        pic.hevc.slice.qp = qp;
        Batch b{words, 405};
        assert(!emit(b, pic, prev, data));
    }
}

int main(int argc, char** argv) {
    weighted_b();
    main10();
    for (int arg = 1; arg < argc; ++arg) {
        FILE* f = std::fopen(argv[arg], "rb");
        assert(f);
        std::vector<uint8_t> data(max_access_unit);
        unsigned n = std::fread(data.data(), 1, data.size(), f);
        assert(n && std::feof(f));
        std::fclose(f);
        AccessUnit prev{};
        unsigned frames = 0, types = 0;
        for (unsigned pos = 0; pos < n;) {
            unsigned end = start_code(data.data(), pos + 4, n);
            while (end + 3 < n && data[end + 3] != 70)
                end = start_code(data.data(), end + 3, n);
            AccessUnit pic{};
            auto& h = pic.hevc;
            assert(parse_hevc(prev.hevc, data.data() + pos, end - pos, h, pic.offset, pic.size, pic.idr));
            uint32_t words[509];
            Batch b{words, 509};
            assert(emit(b, pic, prev, data.data() + pos + pic.offset));
            assert(words[b.used - 3] == 0x73a00001 && words[b.used - 2] == pic.size);
            types |= 1u << h.slice.type;
            prev = pic;
            ++frames;
            pos = end;
        }
        assert(types == 7);
        std::printf("%s: %u HEVC I/P/B pictures passed\n", argv[arg], frames);
    }
}
