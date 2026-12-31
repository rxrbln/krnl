// Decodes a VP9 file and compares all planes of each frame bit by bit with raw video of another decoder
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
// Usage: vp9_cmp clip [reference.yuv | -time | -rgba]
// Reference: ffmpeg -i clip -fps_mode passthrough -noautoscale -f rawvideo reference.yuv

#include "media/media.h"

#include <chrono>
#include <cstdio>
#include <cstring>
#include <vector>

using media::vp9_detail::Picture;

static bool read_file(const char* name, std::vector<uint8_t>& d) {
    FILE* f = std::fopen(name, "rb");
    if (!f) return false;
    uint8_t buf[65536];
    for (size_t n; (n = std::fread(buf, 1, sizeof(buf), f)) > 0;) d.insert(d.end(), buf, buf + n);
    std::fclose(f);
    return true;
}

struct Compare {
    FILE* ref = nullptr;
    size_t frames = 0, bad_frames = 0, missing = 0;
    uint64_t samples = 0, bad_samples = 0;
    std::vector<uint8_t> line;

    void operator()(const Picture& p) {
        ++frames;
        if (!ref) return;
        const size_t bytes = p.bit_depth > 8 ? 2 : 1;
        uint64_t bad = 0;
        int first[3] = {-1, -1, -1};
        for (int pl = 0; pl < 3; ++pl) {
            const size_t w = p.plane_width(pl), h = p.plane_height(pl);
            line.resize(w * bytes);
            for (size_t y = 0; y < h; ++y) {
                if (std::fread(line.data(), 1, line.size(), ref) != line.size()) {
                    ++missing;
                    return;
                }
                const uint8_t* own = p.data.data() + (p.offset[pl] + y * static_cast<size_t>(p.stride[pl])) * bytes;
                samples += w;
                if (std::memcmp(own, line.data(), line.size()) == 0) continue;
                for (size_t x = 0; x < w; ++x) {
                    if (std::memcmp(own + x * bytes, &line[x * bytes], bytes) == 0) continue;
                    ++bad;
                    if (first[0] < 0) first[0] = pl, first[1] = static_cast<int>(x), first[2] = static_cast<int>(y);
                }
            }
        }
        if (!bad) return;
        bad_samples += bad;
        if (bad_frames++ < 3)
            std::printf("  frame %zu (%ux%u): %llu samples differ, first in plane %d at %d,%d\n", frames - 1, p.width,
                        p.height, static_cast<unsigned long long>(bad), first[0], first[1], first[2]);
    }
};

int main(int argc, char** argv) {
    std::vector<uint8_t> d;
    if (argc < 2 || !read_file(argv[1], d)) return 2;
    const char* mode = argc > 2 ? argv[2] : "";
    auto demux = media::open_demuxer(d.data(), d.size());
    const int vi = demux ? demux->find_stream(media::MediaType::Video) : -1;
    if (vi < 0 || demux->streams()[static_cast<size_t>(vi)].codec != media::CodecId::Vp9) {
        std::printf("%s: no VP9 stream\n", argv[1]);
        return 2;
    }
    Compare cmp;
    const bool time = !std::strcmp(mode, "-time"), rgba = !std::strcmp(mode, "-rgba");
    if (*mode && !time && !rgba && !(cmp.ref = std::fopen(mode, "rb"))) return 2;

    media::Vp9VideoDecoder dec;
    if (!dec.open(demux->streams()[static_cast<size_t>(vi)])) return 2;
    size_t packets = 0, damaged = 0;
    double seconds = 0;
    media::Packet pkt;
    media::VideoFrame out;
    while (demux->read_packet(pkt)) {
        if (static_cast<int>(pkt.stream_index) != vi) continue;
        ++packets;
        const auto t = std::chrono::steady_clock::now();
        if (rgba) cmp.frames += dec.decode(pkt, out);
        else if (!dec.decode_pictures(pkt.data.data(), pkt.data.size(), cmp)) ++damaged;
        seconds += std::chrono::duration<double>(std::chrono::steady_clock::now() - t).count();
    }
    size_t extra = 0;
    if (cmp.ref) {
        uint8_t b;
        extra = std::fread(&b, 1, 1, cmp.ref);
        std::fclose(cmp.ref);
    }
    const bool ok = !damaged && !cmp.bad_frames && !cmp.missing && !extra && cmp.frames;
    std::printf("%s %s: %zu packets, %zu frames, %zu damaged, %zu frames differ, %llu of %llu samples%s%s",
                ok ? "OK  " : "FAIL", argv[1], packets, cmp.frames, damaged, cmp.bad_frames,
                static_cast<unsigned long long>(cmp.bad_samples), static_cast<unsigned long long>(cmp.samples),
                cmp.missing ? ", reference too short" : "", extra ? ", reference has more frames" : "");
    if (time || rgba) std::printf(", %.1f fps", static_cast<double>(cmp.frames) / seconds);
    std::printf("\n");
    return ok ? 0 : 1;
}
