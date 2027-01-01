// Test the exact MP4 samples handed to the DRM hardware decoder.
// Copyright (C) 2027 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "avc_input.h"
#include "media/demux.h"
#include "video/h264.h"

#include <cassert>
#include <cstdio>
#include <fstream>
#include <iterator>

int main(int argc, char** argv) {
    if (argc != 3) return 1;
    videoplay::AvcInput input;
    std::vector<uint8_t> out;
    assert(!input.open({1, 2}));
    assert(!input.open({1, 66, 0, 30, 255, 225, 255, 255}));
    assert(input.open({1, 66, 0, 30, 255, 225, 0, 1, 103, 1, 0, 1, 104}));
    assert(!input.packet({0, 0, 0, 5, 1}, out));
    assert(!input.packet({0, 0, 0, 0}, out));
    assert(!input.packet({255, 255, 255, 255}, out));
    std::vector<uint8_t> ambiguous(260, 0x41);
    ambiguous[0] = ambiguous[1] = ambiguous[3] = 0;
    ambiguous[2] = 1;
    assert(input.packet(ambiguous, out) && out.size() == 270 && out[13] == 1);
    assert(input.packet(ambiguous, out) && out.size() == 260 && out[2] == 0 && out[3] == 1);
    std::ifstream file(argv[1], std::ios::binary);
    std::ofstream result(argv[2], std::ios::binary);
    std::vector<uint8_t> bytes(std::istreambuf_iterator<char>{file}, {});
    auto demux = media::open_demuxer(bytes.data(), bytes.size());
    assert(demux);
    const int index = demux->find_stream(media::MediaType::Video);
    assert(index >= 0);
    const auto& stream = demux->streams()[index];
    assert(stream.codec == media::CodecId::H264 && input.open(stream.extradata));
    media::Packet sample;
    gpu::video::H264 previous{};
    unsigned count = 0;
    while (demux->read_packet(sample)) {
        if (int(sample.stream_index) != index) continue;
        assert(input.packet(sample.data, out));
        gpu::video::Picture picture{};
        if (!gpu::video::parse(previous, out.data(), out.size(), picture)) { std::fprintf(stderr, "%s failed sample %u\n",argv[1],count); return 1; }
        previous = picture.state;
        result.write(reinterpret_cast<const char*>(out.data()), out.size());
        ++count;
    }
    assert(count && result);
    std::printf("Validated %u H.264 access units\n", count);
}
