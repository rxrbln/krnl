// SPDX-License-Identifier: GPL-2.0-only
#pragma once

#include <stdint.h>

namespace reference {

constexpr unsigned kSide = 120;
constexpr unsigned kGrid = 24;
constexpr unsigned kStep = kSide / kGrid;
constexpr unsigned kMaxMismatches = 20;

// Top-down boot-fb reference samples at the centres of 5x5 cells. The
// 0 and 9 degree poses differ at 42 cells, so the two tolerances cannot overlap.
constexpr char kPose[2][kGrid][kGrid + 1] = {
    {
        "........................",
        "........................",
        ".......B.B..............",
        ".......BBBBB............",
        "......BB..B.............",
        "......B...BBB...........",
        ".....BB...BB............",
        "......BB..BB............",
        "......BBBB..............",
        "......RBBRRRR...........",
        "......RRRRRRRR..GG......",
        "....RRRRRRRRRRRGGGGG....",
        "...RRRRRRRRRRRRGGGGGG...",
        "....RRRRRRRRRRRGGGGGG...",
        "..RRRRRRR.RRRRRGGGGGG...",
        "...RRRRR..RRRRRGGGGG....",
        "..RRRRRR.RRRRRRGGG.G....",
        "..RRRRRRRRRRRR..........",
        "..RRRRRRRRRRRR..........",
        "...RRRRRRRRRR...........",
        "....RRRRRRRR............",
        ".....RRR.R..............",
        "........................",
        "........................",
    },
    {
        "........................",
        "........................",
        "......B.B.B.............",
        "......BBBBB.............",
        ".....BBB..BB............",
        ".....BB...BB............",
        "......B...BBB...........",
        ".....BBB.BB.............",
        "......BBBBB.............",
        ".......RRBRR............",
        ".....RRRRRRRRR.G.G......",
        "....RRRRRRRRRRRGGGGG....",
        "....RRRRRRRRRRRGGGGG....",
        "...RRRRRRRRRRRRGGGGGG...",
        "...RRRRRR.RRRRRGGGGG....",
        "..RRRRRR..RRRRRGGGGG....",
        "..RRRRRR.RRRRR.GGGG.....",
        "..RRRRRRRRRRRRR.........",
        "..RRRRRRRRRRR...........",
        "...RRRRRRRRR............",
        "....RRRRRRR.............",
        "......RRR.R.............",
        "........................",
        "........................",
    }
};

struct Pixel { uint8_t r, g, b, a; };

struct Result {
    uint32_t hash = 2166136261u;
    unsigned red = 0, green = 0, blue = 0, unread = 0, mismatches = 0;

    const char* failure() const {
        if (unread) return "readback";
        if (red < 2700 || red > 3600) return "red";
        if (green < 700 || green > 980) return "green";
        if (blue < 600 || blue > 850) return "blue";
        if (mismatches > kMaxMismatches) return "pose";
        return nullptr;
    }
};

inline char classify(Pixel p) {
    if (p.r > 32 && p.r > p.g && p.r > p.b) return 'R';
    if (p.g > 32 && p.g > p.r && p.g > p.b) return 'G';
    if (p.b > 32 && p.b > p.r && p.b > p.g) return 'B';
    return '.';
}

// glReadPixels supplies bottom-up RGBA. Compare shapes across rasterizers,
// and use the full RGB hash only for repeatability within one run.
inline Result inspect(const Pixel* pixels, bool rotated) {
    Result result;
    for (unsigned y = 0; y < kSide; ++y) {
        for (unsigned x = 0; x < kSide; ++x) {
            const Pixel p = pixels[(kSide - 1 - y) * kSide + x];
            if (!p.a) ++result.unread;
            result.hash = (result.hash ^ p.r) * 16777619u;
            result.hash = (result.hash ^ p.g) * 16777619u;
            result.hash = (result.hash ^ p.b) * 16777619u;
            const char color = classify(p);
            result.red += color == 'R';
            result.green += color == 'G';
            result.blue += color == 'B';
            if (x % kStep == kStep / 2 && y % kStep == kStep / 2 &&
                color != kPose[rotated][y / kStep][x / kStep]) ++result.mismatches;
        }
    }
    return result;
}

} // namespace reference
