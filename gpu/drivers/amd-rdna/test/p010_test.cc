// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#include "host_alloc.h"
#include "video/decode.h"
#include "drivers/amd-rdna/rdna_av1.h"
#include "drivers/amd-rdna/rdna_hevc.h"
#include <cassert>
#include <cstdio>
#include <cstring>
#include <vector>

using namespace gpu::video;
namespace v = fb::rdna::vcn;

static std::vector<uint8_t> first(const char* name, Codec codec) {
    auto* f = fopen(name, "rb");
    assert(f);
    std::vector<uint8_t> data(max_access_unit);
    const unsigned size = fread(data.data(), 1, data.size(), f);
    fclose(f);
    if (codec == Codec::Av1) {
        assert(size > 44 && !memcmp(data.data(), "DKIF", 4));
        uint32_t n;
        memcpy(&n, data.data() + 32, 4);
        assert(n && n <= size - 44);
        return {data.begin() + 44, data.begin() + 44 + n};
    }
    unsigned end = 1;
    while (end + 5 <= size && memcmp(data.data() + end, "\0\0\0\1\106", 5)) ++end;
    data.resize(end + 5 <= size ? end : size);
    return data;
}

int main(int argc, char** argv) {
    assert(argc == 7);
    for (int i = 0; i < 2; ++i) {
        Codec codec = i ? Codec::Av1 : Codec::Hevc;
        Decoder d{};
        d.av1_slots = 2;
        d.hevc_slots = 8;
        d.submit = [](void*, unsigned, const AccessUnit& pic, const AccessUnit& prev,
                      const uint8_t*, uint32_t seq) -> int32_t {
            assert(pic.info().ten_bit && seq == 1);
            v::Decode dec;
            if (pic.codec == Codec::Av1) {
                auto m = v::av1_picture(1, seq, pic.av1, prev.av1, pic.size);
                assert(m.av1.luma_depth == 2 && m.av1.chroma_depth == 2 && m.av1.p010_mode && m.av1.msb_mode);
                dec = m.decode;
            } else {
                auto m = v::hevc_picture(1, seq, pic.hevc, prev.hevc, pic.size);
                assert(m.hevc.luma_depth == 2 && m.hevc.chroma_depth == 2 && m.hevc.p010_mode && m.hevc.msb_mode);
                dec = m.decode;
            }
            const auto mem = v::layout(dec.stream, pic.info());
            assert(dec.chroma_offset == dec.target_pitch * dec.height * 2);
            assert(dec.target_size == dec.chroma_offset * 3 / 2 && mem.stride >= v::output + dec.target_size);
            assert(dec.context_size <= mem.context_bytes && dec.dpb_size == mem.dpb_bytes);
            return 0;
        };
        d.complete = [](void*, unsigned, uint32_t, Output, const FrameInfo& h) -> int32_t {
            assert(h.ten_bit);
            return 0;
        };
        Result r{};
        auto submit = [&](const auto& data, bool allow) {
            return d.decode(&d, data.data(), data.size(), r, codec, allow);
        };
        auto p010 = first(argv[i+1], codec);
        assert(submit(p010, true) == abi::kErrNotImpl);
        d.hevc10 = d.av1_10 = true;
        assert(submit(p010, false) == abi::kErrNotImpl);
        assert(submit(first(argv[i+3], codec), true) == abi::kErrInval); // 4:4:4
        assert(!d.find(&d) && !submit(p010, true));
        assert(r.frame.bits_per_pixel() == 24 && r.frame.row_bytes() == 640 && r.frame.packed_size() == 320*240*3);
        assert(submit(first(argv[i+5], codec), true) == abi::kErrNotImpl);
        assert(d.receive(&d, 1, {.gpu = 4096}, r.frame.packed_size() - 1, false, r) == abi::kErrInval);
        assert(!d.receive(&d, 1, {.gpu = 4096}, r.frame.packed_size(), false, r) && r.frame.bits_per_pixel() == 24);
    }
    puts("HEVC and AV1 P010 negotiation, packets and 4:4:4 rejection passed");
}
