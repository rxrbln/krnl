// Writes opus_streams.h, the streams of opus_test.cc: short synthetic sounds coded by libopus, with the final state of its
// range coder for each packet and some of the samples that it decodes. opus_gen > opus_streams.h
// Copyright (C) 2027 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include <opus/opus.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <vector>

namespace {

struct Stream {
    const char* name;
    int application, channels, kbps, units; // frame in 2.5 ms
    int bandwidth, mode;                    // 1000 SILK, 1001 hybrid, 1002 CELT, 0: every 60 ms another
    bool cbr;
    int ms;
    int pad = 0;  // bytes of padding
    int lose = 0; // every so many packets
    int output = 0; // channels of the decoder, 0: as coded
};

const Stream kStreams[] = {
    {"celt-fb-stereo-20ms", OPUS_APPLICATION_AUDIO, 2, 128, 8, OPUS_BANDWIDTH_FULLBAND, 1002, false, 160},
    {"celt-fb-stereo-low", OPUS_APPLICATION_AUDIO, 2, 32, 8, OPUS_BANDWIDTH_FULLBAND, 1002, false, 160},
    {"celt-fb-mono-2.5ms", OPUS_APPLICATION_RESTRICTED_LOWDELAY, 1, 96, 1, OPUS_BANDWIDTH_FULLBAND, 1002, true, 50},
    {"celt-swb-stereo-5ms", OPUS_APPLICATION_RESTRICTED_LOWDELAY, 2, 96, 2, OPUS_BANDWIDTH_SUPERWIDEBAND, 1002, false, 80},
    {"celt-wb-mono-10ms", OPUS_APPLICATION_AUDIO, 1, 24, 4, OPUS_BANDWIDTH_WIDEBAND, 1002, true, 100},
    {"celt-nb-stereo-40ms", OPUS_APPLICATION_AUDIO, 2, 24, 16, OPUS_BANDWIDTH_NARROWBAND, 1002, false, 160},
    {"celt-fb-stereo-60ms-pad", OPUS_APPLICATION_AUDIO, 2, 64, 24, OPUS_BANDWIDTH_FULLBAND, 1002, true, 120, 300},
    {"celt-fb-mono-lost", OPUS_APPLICATION_AUDIO, 1, 48, 8, OPUS_BANDWIDTH_FULLBAND, 1002, false, 200, 0, 5},
    {"celt-fb-stereo-to-mono", OPUS_APPLICATION_AUDIO, 2, 40, 8, OPUS_BANDWIDTH_FULLBAND, 1002, false, 120, 0, 0, 1},
    {"silk-nb-mono-20ms", OPUS_APPLICATION_VOIP, 1, 12, 8, OPUS_BANDWIDTH_NARROWBAND, 1000, false, 200},
    {"silk-mb-stereo-10ms", OPUS_APPLICATION_VOIP, 2, 28, 4, OPUS_BANDWIDTH_MEDIUMBAND, 1000, false, 120},
    {"silk-wb-stereo-60ms", OPUS_APPLICATION_VOIP, 2, 32, 24, OPUS_BANDWIDTH_WIDEBAND, 1000, false, 240},
    {"silk-wb-mono-40ms-low", OPUS_APPLICATION_VOIP, 1, 9, 16, OPUS_BANDWIDTH_WIDEBAND, 1000, true, 240},
    {"silk-wb-stereo-to-mono", OPUS_APPLICATION_VOIP, 2, 28, 8, OPUS_BANDWIDTH_WIDEBAND, 1000, false, 160, 0, 0, 1},
    {"hybrid-swb-mono-10ms", OPUS_APPLICATION_VOIP, 1, 28, 4, OPUS_BANDWIDTH_SUPERWIDEBAND, 1001, false, 120},
    {"hybrid-fb-stereo-20ms", OPUS_APPLICATION_VOIP, 2, 56, 8, OPUS_BANDWIDTH_FULLBAND, 1001, false, 160},
    {"all-modes-stereo", OPUS_APPLICATION_AUDIO, 2, 64, 8, OPUS_BANDWIDTH_FULLBAND, 0, false, 480},
    {"all-modes-mono", OPUS_APPLICATION_VOIP, 1, 32, 8, OPUS_BANDWIDTH_FULLBAND, 0, true, 480},
    {"silk-wb-mono-lost", OPUS_APPLICATION_VOIP, 1, 20, 8, OPUS_BANDWIDTH_WIDEBAND, 1000, false, 200, 0, 5},
    {"hybrid-fb-stereo-lost", OPUS_APPLICATION_VOIP, 2, 56, 8, OPUS_BANDWIDTH_FULLBAND, 1001, false, 200, 0, 5},
    {"all-modes-stereo-lost", OPUS_APPLICATION_AUDIO, 2, 64, 8, OPUS_BANDWIDTH_FULLBAND, 0, false, 480, 0, 3},
};

// A rising tone, another one in the other channel, and a burst of noise every 50 ms
std::vector<float> sound(int frames) {
    std::vector<float> s(size_t(frames) * 2);
    uint32_t seed = 1;
    for (int i = 0; i < frames; i++) {
        const double t = i / 48000.;
        seed = seed * 1664525 + 1013904223;
        const double noise = int32_t(seed) / 2147483648. * std::exp(-double(i % 2400) / 150) * .5;
        const double voice = .2 * std::sin(6.2831853 * (200 * t + 3000 * t * t)) + .1 * std::sin(6.2831853 * 620 * t);
        s[size_t(2 * i)] = float(voice + noise);
        s[size_t(2 * i + 1)] = float(.5 * voice - .7 * noise + .1 * std::sin(6.2831853 * 1500 * t));
    }
    return s;
}

} // namespace

int main() {
    std::puts("// Streams of opus_test.cc, written by opus_gen.cc with libopus\n"
              "// Copyright (C) 2027 René Rebe <rene@exactco.de>\n"
              "// SPDX-License-Identifier: GPL-2.0-only\n\n#pragma once\n\n"
              "struct OpusStream {\n    const char* name;\n    int channels;\n    bool whole; // no packet is missing\n"
              "    const char* packets; // size, final range and data of each in hexadecimal digits, spaces between them\n"
              "    const short* samples; // every 37th of all channels\n    int count;\n};\n");
    std::vector<unsigned char> packet(8000);
    int index = 0;
    for (const Stream& s : kStreams) {
        int e;
        OpusEncoder* enc = opus_encoder_create(48000, s.channels, s.application, &e);
        const int output = s.output ? s.output : s.channels;
        OpusDecoder* dec = opus_decoder_create(48000, output, &e);
        opus_encoder_ctl(enc, OPUS_SET_BITRATE(s.kbps * 1000));
        opus_encoder_ctl(enc, OPUS_SET_VBR(!s.cbr));
        opus_encoder_ctl(enc, OPUS_SET_BANDWIDTH(s.bandwidth));
        const int n = s.units * 120, total = s.ms * 48;
        const std::vector<float> in = sound(total + n);
        std::vector<float> part(size_t(n * s.channels)), out(size_t(5760 * output)), all;
        std::printf("constexpr char kPackets%d[] =\n", index);
        for (int at = 0, k = 0; at < total; at += n, k++) {
            static constexpr int kOrder[] = {0, 1, 2, 0, 2, 1}; // every change from one mode to another
            const int mode = s.mode ? s.mode : 1000 + kOrder[at / 2880 % 6];
            opus_encoder_ctl(enc, 11002, mode);
            if (!s.mode) opus_encoder_ctl(enc, OPUS_SET_BANDWIDTH(mode == 1000 ? OPUS_BANDWIDTH_WIDEBAND : s.bandwidth));
            for (int i = 0; i < n * s.channels; i++) part[size_t(i)] = in[size_t((at * s.channels + i) * (s.channels == 1 ? 2 : 1))];
            int size = opus_encode_float(enc, part.data(), n, packet.data(), 4000);
            if (size < 0) return std::fprintf(stderr, "%s: %s\n", s.name, opus_strerror(size)), 1;
            opus_uint32 range;
            if (s.pad) opus_packet_pad(packet.data(), size, size + s.pad), size += s.pad;
            if (s.lose && k % s.lose == s.lose - 1) size = 0;
            const int got = opus_decode_float(dec, size ? packet.data() : nullptr, size, out.data(), size ? 5760 : n, 0);
            if (got != n) return std::fprintf(stderr, "%s: %d samples\n", s.name, got), 1;
            opus_decoder_ctl(dec, OPUS_GET_FINAL_RANGE(&range));
            all.insert(all.end(), out.begin(), out.begin() + n * output);
            std::printf("    \"%x %x ", unsigned(size), unsigned(range));
            for (int i = 0; i < size; i++) std::printf("%s%02x", i && i % 56 == 0 ? "\"\n    \"" : "", packet[size_t(i)]);
            std::puts(" \"");
        }
        std::printf(";\nconstexpr short kSamples%d[] = {", index);
        int count = 0;
        for (size_t i = 0; i < all.size(); i += 37, count++)
            std::printf("%s%ld,", count % 20 ? " " : "\n    ", std::clamp(std::lrint(all[i] * 32768), -32768l, 32767l));
        std::puts("\n};\n");
        opus_encoder_destroy(enc);
        opus_decoder_destroy(dec);
        index++;
    }
    std::puts("constexpr OpusStream kOpusStreams[] = {");
    for (int i = 0; i < index; i++)
        std::printf("    {\"%s\", %d, %s, kPackets%d, kSamples%d, int(sizeof(kSamples%d) / sizeof(short))},\n", kStreams[i].name,
                    kStreams[i].output ? kStreams[i].output : kStreams[i].channels, kStreams[i].lose ? "false" : "true", i, i, i);
    std::puts("};");
}
