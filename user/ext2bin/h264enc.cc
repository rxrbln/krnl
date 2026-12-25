// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
// Encode packed NV12 frames from a file using the selected GPU.
#include "common/video.h"
#include "libc/stdio.h"
#include "libc/stdlib.h"
#include "libc/string.h"

namespace {
abi::IoRing ring;
unsigned number(const char* s) {
    char* end = nullptr;
    auto v = strtoul(s, &end, 10);
    return *s && !*end && v <= 1920 ? unsigned(v) : 0;
}
}

extern "C" int main(int argc, char** argv) {
    if (argc < 5 || argc > 6 || !strcmp(argv[3], argv[4]))
        return puts("usage: h264enc width height input.nv12 output.h264 [qp 1..51]"), 1;
    const unsigned qp = argc == 6 ? number(argv[5]) : 26;
    if (!qp || qp > 51) return puts("invalid QP"), 1;
    usr::ring_init(ring);
    video::Encoder encoder(ring);
    if (int rc = encoder.open(number(argv[1]), number(argv[2])))
        return printf("encoder open failed %d\n", rc), 1;
    FILE* in = fopen(argv[3], "rb");
    if (!in) return puts("input unavailable"), 1;
    FILE* out = nullptr;
    unsigned count = 0;
    for (;;) {
        const auto n = fread(encoder.input(), 1, encoder.input_size(), in);
        if (!n && !ferror(in)) break;
        if (n != encoder.input_size()) return puts("incomplete NV12 frame"), 1;
        const uint8_t* packet;
        uint32_t size;
        if (int rc = encoder.encode(packet, size, qp))
            return printf("encode frame %u failed %d\n", count, rc), 1;
        if (!out) out = fopen(argv[4], "wb");
        if (!out || fwrite(packet, 1, size, out) != size) return puts("output failed"), 1;
        ++count;
    }
    fclose(in);
    if (!out || fclose(out)) return puts("empty input or output error"), 1;
    printf("encoded %u H.264 frames\n", count);
    return 0;
}
