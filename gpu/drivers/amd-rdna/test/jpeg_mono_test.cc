// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#include "drivers/amd-rdna/rdna_av1.h"
#include "host_alloc.h"
#include "video/decode.h"
#include <cassert>
#include <cstdio>
#include <cstring>
#include <vector>

using namespace gpu::video;

static int32_t submit(void*, unsigned, const AccessUnit&, const AccessUnit&, const uint8_t*, uint32_t) {
    return 0;
}

static void mono(const char* file) {
    auto* in = std::fopen(file, "rb");
    uint8_t header[32];
    assert(in && std::fread(header, 1, 32, in) == 32);
    assert(!std::memcmp(header, "DKIF", 4) && !std::memcmp(header + 8, "AV01", 4));
    Av1 prev{};
    for (unsigned i = 0; i < 40; ++i) {
        assert(std::fread(header, 1, 12, in) == 12);
        uint32_t n;
        std::memcpy(&n, header, sizeof(n));
        assert(n && n <= max_access_unit);
        std::vector<uint8_t> data(n);
        assert(std::fread(data.data(), 1, n, in) == n);
        if (!i) {
            Decoder decoder{};
            decoder.av1_slots = 2;
            decoder.submit = submit;
            Result resp{};
            assert(decoder.decode(&decoder, data.data(), n, resp, Codec::Av1, false, true) == abi::kErrNotImpl);
            decoder.av1_mono = true;
            assert(decoder.decode(&decoder, data.data(), n, resp, Codec::Av1) == abi::kErrNotImpl);
            assert(!decoder.decode(&decoder, data.data(), n, resp, Codec::Av1, false, true));
            assert(resp.frame.native() == Format::Y8 && resp.frame.row_bytes() == 320 && resp.frame.packed_size() == 320 * 240);
        }
        Av1 h{};
        uint32_t offset, bytes;
        bool key;
        assert(parse_av1(prev, data.data(), n, h, offset, bytes, key));
        assert(h.format == Format::Y8 && !h.ten_bit && key == (i % 20 == 0));
        assert(h.packed_size() == 320 * 240 && h.planes() == 1 && h.row_bytes() == 320);
        auto msg = fb::rdna::vcn::av1_picture(1, i + 1, h, prev, bytes);
        assert((msg.av1.flags & (1u << 6)) && !msg.av1.chroma_format);
        assert(msg.av1.tile_info[0].size + msg.av1.tile_info[0].offset == bytes && offset + bytes <= n);
        assert(!msg.av1.filter_level_u && !msg.av1.filter_level_v);
        prev = h;
    }
    assert(std::fgetc(in) == EOF);
    std::fclose(in);
}

static void baseline(const char* file, Format expected, unsigned expected_bytes) {
    auto* in = std::fopen(file, "rb");
    std::vector<uint8_t> data(max_access_unit);
    assert(in);
    const unsigned n = std::fread(data.data(), 1, data.size(), in);
    assert(n && std::feof(in));
    std::fclose(in);
    data.resize(n);
    auto* p = data.data();
    FrameInfo h{};
    assert(abi::jpeg_size(p, n) == n && parse_jpeg(p, n, h));
    assert(h.format == expected && h.width == 320 && h.height == 240 && h.full_range);
    assert(h.packed_size() == expected_bytes);
    Decoder decoder{};
    decoder.jpeg_slots = 2;
    decoder.submit = submit;
    Result resp{};
    assert(!decoder.decode(&decoder, p, n, resp, Codec::Jpeg));
    assert(resp.depth == 2 && resp.frame.native() == expected && resp.frame.packed_size() == expected_bytes);
    assert(resp.frame.row_bytes() == (expected == Format::YUYV ? 640u : 320u));
    assert(resp.frame.bits_per_pixel() == expected_bytes * 8 / (320 * 240));
    if (h.planes() == 3)
        assert(h.plane_offset(2, resp.frame.row_bytes(), resp.frame.visible_height) == (expected == Format::YUV440 ? 115200u : 153600u));
    if (expected != Format::NV12) return;
    for (unsigned i = 0; i < n; ++i) {
        assert(!parse_jpeg(p, i, h));
        assert(!abi::jpeg_size(p, i));
    }
    unsigned pos = 2, sof = 0, sos = 0;
    abi::jpeg::Segment s{};
    while (abi::jpeg::next(p, n, pos, s)) {
        if (s.marker == 0xc0) sof = s.payload - p;
        if (s.marker == 0xda) {
            sos = s.payload - p;
            break;
        }
    }
    assert(sof && sos);
    p[sof + 7] = 0x11;
    assert(decoder.decode(&decoder, p, n, resp, Codec::Jpeg) == abi::kErrNotImpl);
    p[sof + 7] = 0x41; // unsupported 4:1:1
    assert(!parse_jpeg(p, n, h));
    p[sof + 7] = p[sof + 10] = p[sof + 13] = 0x12;
    assert(!parse_jpeg(p, n, h));
    p[sof + 10] = p[sof + 13] = 0x11;
    p[sof + 7] = 0x22;
    p[sof - 3] = 0xc2; // progressive
    assert(!parse_jpeg(p, n, h));
    p[sof - 3] = 0xc0;
    p[sos + 2] = 0x22; // absent Huffman tables
    assert(!parse_jpeg(p, n, h));
    p[sos + 2] = 0;
    // A thumbnail EOI inside an APP segment cannot split an MJPEG frame.
    data.insert(data.begin() + 2, {0xff, 0xe1, 0, 6, 0xff, 0xd8, 0xff, 0xd9});
    const auto first = data;
    data.insert(data.end(), first.begin(), first.end());
    assert(abi::jpeg_size(data.data(), data.size()) == first.size());
    assert(parse_jpeg(data.data(), first.size(), h));
    assert(!parse_jpeg(data.data(), data.size(), h));
}

int main(int argc, char** argv) {
    assert(argc == 7);
    mono(argv[1]);
    constexpr unsigned pixels = 320 * 240;
    baseline(argv[2], Format::Y8, pixels);
    baseline(argv[3], Format::NV12, pixels * 3 / 2);
    baseline(argv[4], Format::YUYV, pixels * 2);
    baseline(argv[5], Format::YUV440, pixels * 2);
    baseline(argv[6], Format::YUV444, pixels * 3);
    std::puts("AV1 monochrome, JPEG sampling and MJPEG boundaries passed");
}
