// Haswell GT2 short-format AVC picture commands and slice lookahead
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "abi/endian.h"
#include "drivers/intel-gen6/avc_packets.h"
#include <cassert>
#include <cstdio>
#include <vector>

using namespace gpu::video;
namespace avc = fb::gen6::avc;

static unsigned check(const Picture& pic, const H264& prev, const uint8_t* data) {
    constexpr uint32_t base = 0x04000000;
    uint32_t batch[1024];
    const auto n = avc::build(batch, 1024, base, pic, prev, data);
    assert(n && n <= 1024 && !(n & 1));
    for (unsigned i = 0; i < n; ++i) batch[i] = abi::le32_to_cpu(batch[i]);

    unsigned at = 0;
    auto take = [&](uint32_t op, unsigned words) {
        assert(at + words <= n && batch[at] == (op | (words - 2)));
        at += words;
        return batch + at - words;
    };
    const auto& h = pic.state;
    assert(take(0x70000000, 5)[1] == 0x202);
    const auto* surf = take(0x70010000, 6);
    assert(surf[4] * avc::pitch(h) == avc::uv_offset(h) && !surf[5]);
    const auto* pipes = take(0x70020000, 61);
    assert(pipes[4] == base + avc::surface(h, h.slot));
    assert(take(0x70030000, 26)[1] == base + avc::bitstream);
    assert(take(0x70040000, 10)[1] == base + avc::scratch + 5 * avc::row(h));
    const auto* dpb = take(0x71260000, 27);
    for (unsigned i = 11; i < 27; ++i) assert(!dpb[i]);
    assert(take(0x71250000, 10)[1] == 1);
    const auto* img = take(0x71000000, 17);
    assert(img[1] == h.width * h.height / 256 - 1);
    for (unsigned i = 0; i < 4; ++i) assert(take(0x70070000, 18)[1] == i);
    const auto* direct = take(0x71020000, 71);
    assert(direct[34] == base + avc::mv(h, h.slot) && direct[69] == uint32_t(h.poc));
    uint32_t mask = 0;
    for (unsigned i = 0; !pic.idr && i < prev.num_refs; ++i) {
        const auto& r = prev.refs[i];
        mask |= 3u << (2 * r.slot);
        assert(pipes[19 + 2*r.slot] == base + avc::surface(h, r.slot));
        assert(direct[1 + 2*r.slot] == base + avc::mv(h, r.slot));
        assert(direct[37 + 2*r.slot] == uint32_t(r.poc));
        assert(((dpb[3 + r.slot/2] >> (16 * (r.slot & 1))) & 65535) == r.frame);
    }
    assert(dpb[2] == mask);
    unsigned pos = 3, slices = 0;
    while (true) {
        assert(at < n);
        const auto* next = batch[at] == 0x71270001 ? take(0x71270000, 3) : nullptr;
        const auto* bsd = take(0x71280000, 6);
        assert(bsd[2] == pos && bool(bsd[4] & 8) == !next);
        assert(pos + bsd[1] <= pic.size && (data[pos] & 31) == (pic.idr ? 5 : 1));
        ++slices;
        pos += bsd[1];
        if (!next) break;
        pos += 3;
        assert(next[2] == pos && next[1] > 0 && next[1] <= 5 && pos + next[1] <= pic.size);
    }
    assert(pos == pic.size && at < n && batch[at++] == 0x05000000);
    if (at & 1) assert(at < n && batch[at++] == 0);
    assert(at == n);
    batch[n-1] = 0xdeadbeef;
    assert(!avc::build(batch, n-1, base, pic, prev, data) && batch[n-1] == 0xdeadbeef);
    return slices;
}

int main(int argc, char** argv) {
    H264 h{};
    h.width = h.visible_width = 1920;
    h.height = 1088;
    h.visible_height = 1080;
    h.frame_bits = h.poc_bits = 4;
    h.l0 = h.l1 = 1;
    std::vector<uint8_t> data;
    for (unsigned i = 0; i < 64; ++i) data.insert(data.end(), {0,0,1,0x65,1,2,3,4,5,6});
    assert(check({h,0,uint32_t(data.size()),true},{},data.data()) == 64);
    H264 prev = h;
    prev.num_refs = 2;
    prev.refs[0] = {15, 1, -2};
    prev.refs[1] = {1, max_h264_refs, 2};
    data[3] = 0x41;
    Picture pic{h,0,10,false};
    assert(check(pic, prev, data.data()) == 1);
    uint32_t batch[1024];
    assert(!avc::build(batch, 1024, 1, pic, prev, data.data()));
    assert(!avc::build(batch, 1024, 0xfffff000, pic, prev, data.data()));
    prev.refs[1].long_term = true;
    assert(!avc::build(batch, 1024, 0, pic, prev, data.data()));
    for (int arg = 1; arg < argc; ++arg) {
        auto* file = std::fopen(argv[arg], "rb");
        assert(file);
        assert(!std::fseek(file, 0, SEEK_END));
        const auto length = std::ftell(file);
        assert(length > 0 && length <= UINT32_MAX - 5);
        std::rewind(file);
        data.resize(length);
        const auto n = std::fread(data.data(), 1, data.size(), file);
        assert(n == data.size());
        std::fclose(file);
        prev = {};
        unsigned frames = 0, slices = 0;
        for (unsigned pos = 0; pos < n;) {
            unsigned end = pos + 1;
            while (end + 5 <= n && __builtin_memcmp(data.data()+end, "\0\0\0\1\11", 5)) ++end;
            if (end + 5 > n) end = n;
            assert(parse(prev, data.data()+pos, end-pos, pic));
            slices += check(pic, prev, data.data()+pos+pic.offset);
            prev = pic.state;
            ++frames;
            pos = end;
        }
        std::printf("%s: %u pictures, %u slices passed\n", argv[arg], frames, slices);
    }
}
