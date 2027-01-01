// Decodes cut and changed AV1 pictures, to be built with -fsanitize=address,undefined
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
// Usage: av1_fuzz first-seed last-seed picture.obu...

#include "media/media.h"

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <random>
#include <vector>

static bool read_file(const char* name, std::vector<uint8_t>& d) {
    FILE* f = std::fopen(name, "rb");
    if (!f) return false;
    uint8_t buf[65536];
    for (size_t n; (n = std::fread(buf, 1, sizeof(buf), f)) > 0;) d.insert(d.end(), buf, buf + n);
    std::fclose(f);
    return true;
}

int main(int argc, char** argv) {
    if (argc < 4) return 2;
    std::vector<std::vector<uint8_t>> files(static_cast<size_t>(argc - 3));
    for (size_t i = 0; i < files.size(); ++i)
        if (!read_file(argv[i + 3], files[i]) || files[i].empty()) return 2;

    const unsigned long first = std::strtoul(argv[1], nullptr, 10), last = std::strtoul(argv[2], nullptr, 10);
    size_t shown = 0;
    double slowest = 0;
    unsigned long slowest_seed = 0;
    for (unsigned long seed = first; seed <= last; ++seed) {
        std::mt19937 rng(static_cast<uint32_t>(seed));
        const auto pick = [&](size_t n) { return static_cast<size_t>(rng()) % n; };
        // One decoder for three pictures, so that state of a damaged one meets the next
        media::Av1VideoDecoder dec;
        media::StreamInfo info;
        info.type = media::MediaType::Video;
        info.codec = media::CodecId::Av1;
        if (!dec.open(info)) return 1;
        for (int round = 0; round < 3; ++round) {
            std::vector<uint8_t> d = files[pick(files.size())];
            const size_t head = std::min<size_t>(d.size(), 48);
            switch (pick(5)) {
            case 0: d.resize(pick(d.size())); break;
            case 1: // bits of the headers
                for (size_t n = 1 + pick(4); n--;) d[pick(head)] ^= static_cast<uint8_t>(1u << pick(8));
                break;
            case 2: // bits anywhere
                for (size_t n = 1 + pick(20); n--;) d[pick(d.size())] ^= static_cast<uint8_t>(1u << pick(8));
                break;
            case 3: { // a random range
                const size_t at = pick(d.size()), n = std::min(d.size() - at, 1 + pick(200));
                for (size_t i = 0; i < n; ++i) d[at + i] = static_cast<uint8_t>(rng());
                break;
            }
            default: { // a part is missing
                const size_t at = pick(d.size()), n = std::min(d.size() - at, 1 + pick(64));
                d.erase(d.begin() + static_cast<std::ptrdiff_t>(at), d.begin() + static_cast<std::ptrdiff_t>(at + n));
            }
            }
            media::Packet pkt;
            pkt.data = std::vector<uint8_t>(d.begin(), d.end()); // of exactly this size, so that reads behind its end are found
            media::VideoFrame out;
            const auto from = std::chrono::steady_clock::now();
            if (dec.decode(pkt, out)) {
                ++shown;
                if (out.rgba.size() < static_cast<size_t>(out.width) * out.height * 4) return std::printf("FAIL seed %lu: picture too small\n", seed), 1;
            }
            const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - from).count();
            if (ms > slowest) slowest = ms, slowest_seed = seed;
        }
    }
    std::printf("OK damaged pictures, seeds %lu to %lu: %zu shown, slowest %.0f ms (seed %lu)\n", first, last, shown, slowest, slowest_seed);
    return 0;
}
