// vrtl: synthetic Indeo 4 AVI, interleaved PCM, timing and repeat frames
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "x86/avi.h"
#include "x86/indeo4.h"
#include "x86/movie_overlay.h"
#include <cassert>
#include <cstdio>
#include <cstring>
#include <fcntl.h>
#include <utility>
#include <vector>

namespace {

using Bytes = std::vector<uint8_t>;

void add(Bytes& dst, const char* tag, const Bytes& src) {
    const uint32_t n = static_cast<uint32_t>(src.size());
    const size_t start = dst.size();
    dst.resize(start + 8 + n + (n & 1));
    memcpy(dst.data() + start, tag, 4);
    memcpy(dst.data() + start + 4, &n, 4);
    if (n) memcpy(dst.data() + start + 8, src.data(), n);
}

Bytes movie() {
    Bytes header{'h','d','r','l'}, video{'s','t','r','l'}, audio = video;
    Bytes stream(56), bitmap(40), wave(16);
    memcpy(stream.data(), "vidsIV41", 8);
    stream[20] = 1;
    stream[24] = 15;
    bitmap[0] = 40;
    bitmap[4] = bitmap[8] = 16;
    bitmap[12] = 1;
    bitmap[14] = 24;
    memcpy(bitmap.data() + 16, "IV41", 4);
    add(video, "strh", stream);
    add(video, "strf", bitmap);
    memcpy(stream.data(), "auds", 4);
    wave[0] = wave[2] = 1;
    wave[4] = 0x40;
    wave[5] = 0x1f;
    wave[14] = 8;
    add(audio, "strh", stream);
    add(audio, "strf", wave);
    add(header, "LIST", video);
    add(header, "LIST", audio);
    Bytes data{'m','o','v','i'}, group{'r','e','c',' '};
    // Hand-packed gray 16x16 I frame. One uncoded macroblock each for
    // luma (8x8 transforms) and two chroma planes (4x4 transforms).
    add(group, "0041", {248,255,3,14,1,0,1,128,7,0,0,
                        0,0,0,0,0,14,0,0, 1,16,64,213,3,14,0,0, 2,16,64,213,3,14,0,0,
                        0,0,0,0,0,0,0,0,0,0});
    add(group, "01wb", {64,128,192});
    add(group, "00dc", {});
    add(group, "01wb", {128});
    add(data, "LIST", group);
    Bytes body{'A','V','I',' '}, file;
    add(body, "LIST", header);
    add(body, "LIST", data);
    add(file, "RIFF", body);
    return file;
}
}

int main(int argc, char** argv) {
    vrtl::Avi a;
    assert(a.open(movie()));
    assert(a.width() == 16 && a.height() == 16 && a.frames() == 2);
    assert(a.rate() == 8000 && a.channels() == 1 && a.pcm() == Bytes({64,128,192,128}));
    assert(a.frame_ms(1) == 66 && a.frame_at(66) == 1 && a.duration_ms() == 133);
    assert(a.decode(1) && !a.decode(2) && a.decode(0));
    for (unsigned i = 0; i < 256; ++i) assert(a.pixels()[i] == 0xff828282u);
    // Same gray image with an IV41 mask. The first eight pixels are
    // transparent, the next eight opaque, then 496 transparent including
    // the padding of each 32-bit mask row. Use one eight-bit Huffman row.
    Bytes packet{248,255,35,14,1,0,1,128,7,0,0,
                 0,0,0,0,0,14,0,0, 1,16,64,213,3,14,0,0, 2,16,64,213,3,14,0,0};
    packet.resize(35 + 14, 0);
    packet[35] = 0x23;
    packet[47] = 0x80;
    packet[48] = 0x40;
    packet.insert(packet.end(), {30,0,32,32,0,30,1});
    packet.resize(packet.size() + 10, 0);
    uint32_t pixels[256]{};
    vrtl::Indeo4 decoder(16, 16);
    assert(decoder.decode(packet.data(), static_cast<uint32_t>(packet.size()), pixels));
    for (unsigned i = 0; i < 256; ++i)
        assert(pixels[i] == (i >= 8 && i < 16 ? 0xff828282u : 0x00828282u));
    // Encode the same mask with an extended tile length. After the
    // empty and size flags, 0xff is followed by 256 in 24 LSB-first bits.
    Bytes extended(packet.begin(), packet.begin() + 49);
    extended.insert(extended.end(), {0xfe, 0x03, 0x04, 0, 0});
    extended.insert(extended.end(), packet.begin() + 51, packet.begin() + 56);
    extended.resize(49 + 256 + 10, 0);
    vrtl::Indeo4 large(16, 16);
    assert(large.decode(extended.data(), extended.size(), pixels));
    for (unsigned i = 0; i < 256; ++i)
        assert(pixels[i] == (i >= 8 && i < 16 ? 0xff828282u : 0x00828282u));
    // A truncated mask must not leave a partially transparent frame.
    packet[49] = 22; // five-byte tile instead of seven
    vrtl::Indeo4 damaged(16, 16);
    assert(damaged.decode(packet.data(), static_cast<uint32_t>(packet.size()), pixels));
    for (auto color : pixels) assert(color == 0xff828282u);

    vrtl::MovieOverlay::Pixel pixel;
    pixel.opaque = true;
    assert(pixel.composite(0xff123456, 0xff000000) == 0xff000000);
    pixel.opaque = false;
    assert(pixel.composite(0xff000000, 0xff000000) == 0xff123456);
    assert(pixel.composite(0xffaaaaaa, 0xff000000) == 0xffaaaaaa);

    auto bad = movie();
    bad.pop_back();
    assert(!vrtl::Avi().open(std::move(bad)));
    bad = movie();
    memset(bad.data() + 16, 255, 4);
    assert(!vrtl::Avi().open(std::move(bad)));

    // Optional local IV41 clips for testing full-length interframe decode.
    uint32_t count = 0;
    for (int i = 1; i < argc; ++i) {
        vrtl::Avi clip;
        assert(clip.open(open(argv[i], O_RDONLY)));
        for (uint32_t n = 0; n < clip.frames(); ++n) assert(clip.decode(n));
        count += clip.frames();
    }
    printf("AVI tests passed (%d extra clips, %u frames)\n", argc - 1, count);
}
