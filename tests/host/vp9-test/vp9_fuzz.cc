// Decodes changed and cut VP9 streams; meant for a build with -fsanitize=address,undefined
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
// Usage: vp9_fuzz first-seed count clip...

#include "media/media.h"

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <random>
#include <vector>

#include <unistd.h>

using Bytes = std::vector<uint8_t>;
using media::vp9_detail::Picture;

static constexpr size_t kMaxPackets = 8;
static constexpr unsigned kSeconds = 20; // limit of one input, ended by SIGALRM

struct Clip {
    const char* name;
    std::vector<Bytes> packets;
    uint64_t hash;
};

struct Hash {
    uint64_t value = 0xcbf29ce484222325u;
    size_t frames = 0;
    void operator()(const Picture& p) {
        ++frames;
        const size_t bytes = p.bit_depth > 8 ? 2 : 1;
        for (int pl = 0; pl < 3; ++pl)
            for (size_t y = 0; y < p.plane_height(pl); ++y) {
                const uint8_t* s = p.data.data() + (p.offset[pl] + y * static_cast<size_t>(p.stride[pl])) * bytes;
                for (size_t x = 0; x < p.plane_width(pl) * bytes; ++x) value = (value ^ s[x]) * 0x100000001b3u;
            }
    }
};

static bool load(const char* name, Clip& clip) {
    FILE* f = std::fopen(name, "rb");
    if (!f) return false;
    Bytes d;
    uint8_t buf[65536];
    for (size_t n; (n = std::fread(buf, 1, sizeof(buf), f)) > 0;) d.insert(d.end(), buf, buf + n);
    std::fclose(f);
    auto demux = media::open_demuxer(d.data(), d.size());
    if (!demux) return false;
    clip.name = name;
    media::Packet pkt;
    while (clip.packets.size() < kMaxPackets && demux->read_packet(pkt)) clip.packets.emplace_back(pkt.data);
    Hash h;
    media::Vp9VideoDecoder dec;
    for (const Bytes& p : clip.packets)
        if (!dec.decode_pictures(p.data(), p.size(), h)) return false;
    clip.hash = h.value;
    return h.frames > 0;
}

int main(int argc, char** argv) {
    if (argc < 4) return 2;
    const unsigned first = static_cast<unsigned>(std::atoi(argv[1])), count = static_cast<unsigned>(std::atoi(argv[2]));
    std::vector<Clip> clips(static_cast<size_t>(argc - 3));
    for (size_t i = 0; i < clips.size(); ++i)
        if (!load(argv[i + 3], clips[i])) {
            std::printf("%s: cannot be used\n", argv[i + 3]);
            return 2;
        }

    size_t rejected = 0, accepted = 0, pictures = 0, not_recovered = 0;
    double slowest = 0;
    unsigned slowest_seed = 0;
    media::VideoFrame rgba;
    for (unsigned seed = first; seed < first + count; ++seed) {
        std::mt19937 rng(seed);
        const auto pick = [&](size_t n) { return static_cast<size_t>(rng() % n); };
        std::vector<Bytes> in = clips[pick(clips.size())].packets;
        for (size_t n = 1 + pick(3); n-- > 0;) {
            const size_t at = pick(in.size());
            Bytes& b = in[at];
            if (b.empty()) continue;
            switch (pick(10)) {
            case 0: b.resize(pick(b.size() + 1)); break;
            case 1: b.erase(b.begin(), b.begin() + static_cast<ptrdiff_t>(pick(b.size()))); break;
            case 2: in.erase(in.begin() + static_cast<ptrdiff_t>(at)); break;
            case 3: { // a frame of another clip
                const Clip& other = clips[pick(clips.size())];
                in.insert(in.begin() + static_cast<ptrdiff_t>(at), other.packets[pick(other.packets.size())]);
                break;
            }
            case 4: // noise
                for (size_t i = pick(b.size()), e = std::min(b.size(), i + 1 + pick(64)); i < e; ++i) b[i] = static_cast<uint8_t>(rng());
                break;
            case 5: // end of the packet, where a superframe index is
                b[b.size() - 1 - pick(std::min<size_t>(b.size(), 12))] = static_cast<uint8_t>(rng());
                break;
            case 6:
            case 7: // headers
                for (size_t k = 1 + pick(3); k-- > 0;) b[pick(std::min<size_t>(b.size(), 24))] ^= static_cast<uint8_t>(1u << pick(8));
                break;
            default:
                for (size_t k = 1 + pick(8); k-- > 0;) b[pick(b.size())] ^= static_cast<uint8_t>(1u << pick(8));
            }
            if (in.empty()) break;
        }

        alarm(kSeconds);
        const auto t = std::chrono::steady_clock::now();
        media::Vp9VideoDecoder dec;
        Hash h;
        for (size_t i = 0; i < in.size(); ++i) {
            const Bytes exact(in[i].begin(), in[i].end()); // no spare capacity, so that every overread is seen
            if (seed % 8 == 0) {
                media::Packet pkt;
                pkt.data = exact;
                (dec.decode(pkt, rgba) ? accepted : rejected)++;
            } else {
                (dec.decode_pictures(exact.data(), exact.size(), h) ? accepted : rejected)++;
            }
        }
        const double s = std::chrono::duration<double>(std::chrono::steady_clock::now() - t).count();
        if (s > slowest) slowest = s, slowest_seed = seed;
        pictures += h.frames;

        // The next key frame has to make everything good again
        const Clip& clean = clips[pick(clips.size())];
        Hash after;
        bool ok = true;
        for (const Bytes& p : clean.packets) ok &= dec.decode_pictures(p.data(), p.size(), after);
        if (!ok || after.value != clean.hash) {
            ++not_recovered;
            std::printf("seed %u: %s is not decoded correctly afterwards\n", seed, clean.name);
        }
        alarm(0);
    }
    std::printf("%s seeds %u to %u: %zu packets accepted, %zu rejected, %zu pictures, %zu not recovered, slowest %.2f s (seed %u)\n",
                not_recovered ? "FAIL" : "OK  ", first, first + count - 1, accepted, rejected, pictures, not_recovered, slowest,
                slowest_seed);
    return not_recovered != 0;
}
