// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#include "drivers/intel-gen8/avc_packets.h"
#include <cassert>
#include <cstdio>
#include <vector>

using namespace gpu::video;
namespace avc = fb::gen8::avc;

static unsigned check(const Picture& pic, const H264& prev, const uint8_t* data) {
    constexpr unsigned base = 0x1000000;
    uint32_t batch[1024];
    const auto& h = pic.state;
    const auto n = avc::build(batch, 1024, base, pic, prev, data);
    assert(n && !(n & 1) && n <= 1024);
    assert(!avc::build(batch, 1024, base + 1, pic, prev, data));
    assert(!avc::build(batch, 1024, 0xfffff000, pic, prev, data));
    assert(batch[0] == 0x70000003 && batch[1] == 0x202);
    assert(batch[5] == 0x70010004 && batch[9] * avc::pitch(h) == avc::uv_offset(h));
    assert(batch[11] == 0x70020042 && batch[15] == base + avc::surface(h, h.slot));
    assert(batch[79] == 0x70030018 && batch[80] == base + avc::bitstream);
    assert(batch[105] == 0x70040008 && batch[115] == 0x71260019);
    assert(batch[142] == 0x71250008 && batch[152] == 0x71000013);
    for (unsigned i = 0; i < 4; ++i) assert(batch[173 + 18*i] == 0x70070010);
    assert(batch[245] == 0x71020045 && batch[279] == base + avc::mv(h, h.slot));
    assert(batch[314] == uint32_t(h.poc));
    unsigned mask = 0;
    for (unsigned i = 0; !pic.idr && i < prev.num_refs; ++i) {
        const auto s = prev.refs[i].slot;
        mask |= 3u << (2*s);
        assert(batch[30 + 2*s] == base + avc::surface(h, s));
        assert(batch[246 + 2*s] == base + avc::mv(h, s));
        assert(batch[282 + 2*s] == uint32_t(prev.refs[i].poc));
        assert(((batch[118 + s/2] >> (16*(s & 1))) & 65535) == prev.refs[i].frame);
    }
    assert(batch[117] == mask);
    unsigned at = 316, slices = 0, next = 3;
    while (true) {
        const bool last = batch[at] != 0x71270002;
        const auto* bsd = batch + at + (last ? 0 : 4);
        assert(bsd[0] == 0x71280005 && bsd[2] == next && bool(bsd[4] & 8) == last);
        assert(next + bsd[1] <= pic.size && (data[next] & 31) == (pic.idr ? 5 : 1));
        ++slices;
        if (last) {
            assert(next + bsd[1] == pic.size && bsd[7] == 0x05000000);
            break;
        }
        next += bsd[1] + 3;
        assert(batch[at + 2] == next);
        at += 11;
    }
    batch[n-1] = 0xdeadbeef;
    assert(!avc::build(batch, n-1, base, pic, prev, data) && batch[n-1] == 0xdeadbeef);
    return slices;
}

int main(int argc, char** argv) {
    H264 h{};
    h.width = h.visible_width = 3840;
    h.height = h.visible_height = 2160;
    assert(avc::surface(h,0) >= max_access_unit && avc::bytes(h) < (128u << 20));
    assert(!(avc::uv_offset(h) & 4095) && !(avc::bytes(h) & 4095));
    uint8_t sample[] = {0,0,1,0x65,1,0,0,1,0x65,2};
    h.frame_bits = h.poc_bits = 4;
    assert(check({h,0,sizeof(sample),true},{},sample) == 2);
    H264 refs = h;
    refs.num_refs = 2;
    refs.refs[0] = {15, 1, -2};
    refs.refs[1] = {1, max_h264_refs, 2};
    uint8_t inter[] = {0,0,1,0x41,1};
    Picture pic{h,0,sizeof(inter),false};
    assert(check(pic, refs, inter) == 1);
    uint32_t batch[324];
    assert(avc::build(batch, 324, 0, pic, refs, inter) == 324);
    pic.state.ten_bit = true;
    assert(!avc::build(batch, 324, 0, pic, refs, inter));
    pic.state.ten_bit = false;
    pic.state.slot = refs.refs[0].slot;
    assert(!avc::build(batch, 324, 0, pic, refs, inter));
    for (int arg = 1; arg < argc; ++arg) {
        auto* file = std::fopen(argv[arg], "rb");
        assert(file);
        std::vector<uint8_t> data(max_access_unit);
        const auto n = std::fread(data.data(),1,data.size(),file);
        assert(n && std::feof(file));
        std::fclose(file);
        H264 prev{};
        unsigned frames = 0, slices = 0;
        for (unsigned pos = 0; pos < n;) {
            unsigned end = pos + 1;
            while (end + 5 <= n && __builtin_memcmp(data.data()+end, "\0\0\0\1\11", 5)) ++end;
            if (end + 5 > n) end = n;
            Picture pic{};
            assert(parse(prev, data.data()+pos, end-pos, pic));
            slices += check(pic, prev, data.data()+pos+pic.offset);
            prev = pic.state;
            ++frames;
            pos = end;
        }
        std::printf("%s: %u pictures, %u slices passed\n", argv[arg], frames, slices);
    }
}
