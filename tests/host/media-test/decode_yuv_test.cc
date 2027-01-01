// Compare every decoded pixel with FFmpeg using a scalar YUV conversion.
// Copyright (C) 2027 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "media/demux.h"
#include "media/video.h"

#include <algorithm>
#include <cstdio>
#include <fstream>
#include <iterator>

int main(int argc, char** argv) {
    if (argc != 4 && argc != 5) return 1;
    const bool ten_bit = argc == 5 && std::strcmp(argv[4], "10") == 0;
    std::ifstream input(argv[1], std::ios::binary);
    std::ifstream reference(argv[2], std::ios::binary);
    if (!input || !reference) return 2;
    std::vector<uint8_t> bytes(std::istreambuf_iterator<char>{input}, {});
    auto demux = media::open_demuxer(bytes.data(), bytes.size());
    if (!demux) return 3;
    int id = demux->find_stream(media::MediaType::Video);
    if (id < 0) return 4;
    const auto codec = demux->streams()[id].codec;
    if (codec != media::CodecId::Vp9 && codec != media::CodecId::Av1) return 4;
    auto decoder = media::create_video_decoder(demux->streams()[id]);
    if (!decoder) return 5;

    auto cs = std::strcmp(argv[3], "709") == 0 ? media::ColorSpace::Bt709 : media::ColorSpace::Bt601;
    media::Packet packet;
    media::VideoFrame frame;
    media::Packet first;
    std::vector<uint8_t> first_pixels;
    uint64_t frames = 0, pixels = 0, mismatches = 0;
    while (demux->read_packet(packet)) {
        if (packet.stream_index != static_cast<uint32_t>(id)) continue;
        if (!decoder->decode(packet, frame) || !frame.valid() ||
            frame.pts_us != packet.pts_us || frame.duration_us != packet.duration_us) {
            std::fprintf(stderr, "Failed to decode frame %llu\n", static_cast<unsigned long long>(frames));
            return 6;
        }
        if (frames == 0) {
            first = packet;
            first_pixels = frame.rgba;
        }
        const size_t w = frame.width, h = frame.height, cw = (w + 1) / 2, ch = (h + 1) / 2;
        std::vector<uint8_t> yuv((w * h + 2 * cw * ch) * (ten_bit ? 2 : 1));
        if (!reference.read(reinterpret_cast<char*>(yuv.data()), yuv.size())) return 7;
        auto sample = [&](size_t i) -> uint8_t {
            if (!ten_bit) return yuv[i];
            const unsigned value = yuv[2 * i] | (yuv[2 * i + 1] << 8);
            return static_cast<uint8_t>(std::min(255u, (value + 2) >> 2));
        };
        for (size_t y = 0; y < h; ++y) {
            for (size_t x = 0; x < w; ++x) {
                const size_t i = y * w + x, j = w * h + (y / 2) * cw + x / 2;
                uint8_t expected[4];
                media::yuv_pixel_to_rgba(sample(i), sample(j), sample(j + cw * ch), cs, expected);
                if (std::memcmp(frame.rgba.data() + 4 * i, expected, 4)) {
                    if (mismatches == 0) std::fprintf(stderr, "First mismatch at frame %zu, (%zu,%zu)\n",
                                                     static_cast<size_t>(frames), x, y);
                    ++mismatches;
                }
                ++pixels;
            }
        }
        ++frames;
    }
    std::printf("%s: %llu frames, %llu of %llu pixels disagree with FFmpeg\n", argv[1],
                static_cast<unsigned long long>(frames), static_cast<unsigned long long>(mismatches),
                static_cast<unsigned long long>(pixels));
    if (!frames || mismatches || reference.peek() != EOF) return 8;
    decoder->reset();
    if (!decoder->decode(first, frame) || frame.rgba != first_pixels) return 9;
    return 0;
}
