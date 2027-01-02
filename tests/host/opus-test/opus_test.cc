// Tests of the Opus decoder without libopus: streams of opus_gen.cc, packets that are not valid, damaged ones
// Copyright (C) 2027 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "media/audio.h"
#include "opus_streams.h"

#include <cstdio>
#include <cstdlib>

namespace {

int g_failed = 0, g_passed = 0;

void check(bool ok, const char* name, const char* what) {
    ok ? ++g_passed : ++g_failed;
    if (!ok) std::printf("FAIL %s: %s\n", name, what);
}

struct Coded {
    uint32_t range;
    std::vector<uint8_t> data;
};

std::vector<Coded> parse(const char* p) {
    std::vector<Coded> v;
    while (*p) {
        char* e;
        const size_t size = std::strtoul(p, &e, 16);
        Coded c{uint32_t(std::strtoul(e, &e, 16)), {}};
        p = e + 1;
        for (size_t i = 0; i < size; i++, p += 2) {
            const char d[3] = {p[0], p[1], 0};
            c.data.push_back(uint8_t(std::strtoul(d, nullptr, 16)));
        }
        while (*p == ' ') p++;
        v.push_back(std::move(c));
    }
    return v;
}

media::StreamInfo info(std::vector<uint8_t> head) {
    media::StreamInfo s;
    s.type = media::MediaType::Audio;
    s.codec = media::CodecId::Opus;
    s.extradata = std::move(head);
    return s;
}
std::vector<uint8_t> head(int channels, int skip = 0, int gain = 0) {
    return {'O', 'p', 'u', 's', 'H', 'e', 'a', 'd', 1, uint8_t(channels), uint8_t(skip), uint8_t(skip >> 8),
            0x80, 0xbb, 0, 0, uint8_t(gain), uint8_t(gain >> 8), 0};
}

std::vector<float> decode(media::OpusAudioDecoder& d, const std::vector<Coded>& in, int* wrong = nullptr) {
    std::vector<float> all;
    media::Packet p;
    media::AudioFrame f;
    for (const Coded& c : in) {
        p.data = c.data;
        const bool ok = d.decode(p, f);
        if (wrong) *wrong += !ok || d.final_range() != c.range;
        if (ok) all.insert(all.end(), f.samples.begin(), f.samples.end());
    }
    return all;
}

void test_streams() {
    for (const OpusStream& s : kOpusStreams) {
        media::OpusAudioDecoder d;
        check(d.open(info(head(s.channels))), s.name, "open");
        const auto packets = parse(s.packets);
        int wrong = 0;
        const auto all = decode(d, packets, &wrong);
        check(!wrong, s.name, "final range");
        check(int((all.size() + 36) / 37) == s.count, s.name, "length");
        int far = 0;
        for (size_t i = 0; i * 37 < all.size() && int(i) < s.count; i++) far += std::abs(all[i * 37] * 32768 - float(s.samples[i])) > 1.5f;
        check(!s.whole || !far, s.name, "samples");

        // The same after a reset, and what is heard of a loss
        d.reset();
        check(decode(d, packets) == all, s.name, "after a reset");
        if (!s.whole) {
            float loudest = 0, lost = 0;
            const size_t n = all.size() / packets.size();
            for (size_t i = 0; i < all.size(); i++)
                (packets[i / n].data.empty() ? lost : loudest) = std::max(packets[i / n].data.empty() ? lost : loudest, std::abs(all[i]));
            check(lost > .1f * loudest && lost < 2 * loudest, s.name, "concealment");
        }
    }
}

void test_header() {
    const OpusStream& s = kOpusStreams[0];
    const auto packets = parse(s.packets);
    media::OpusAudioDecoder plain, d;
    plain.open(info(head(2)));
    const auto all = decode(plain, packets);

    check(d.open(info(head(2, 1100, -1541))), "header", "open");
    const auto less = decode(d, packets);
    const float gain = std::pow(10.f, -1541 / 5120.f);
    bool same = less.size() + 2200 == all.size();
    for (size_t i = 0; same && i < less.size(); i++) same = std::abs(less[i] - gain * all[i + 2200]) < 1e-6f;
    check(same, "header", "pre-skip over more than a packet, output gain");

    // After a seek nothing is skipped.
    d.reset();
    media::Packet p;
    media::AudioFrame f;
    p.data = packets[0].data, p.pts_us = 5000000;
    check(d.decode(p, f) && f.frames == 960, "header", "no pre-skip after a seek");

    // The same in the big endian box of MP4
    check(d.open(info({0, 2, 1100 >> 8, 1100 & 255, 0, 0, 0xbb, 0x80, uint8_t(-1541 >> 8), uint8_t(-1541 & 255), 0})) &&
              decode(d, packets) == less, "header", "dOps");

    // Family 1: two streams for three channels, the middle one alone; the streams but the last have a length.
    auto h = head(3);
    h[18] = 1;
    for (const int v : {2, 1, 1, 2, 0}) h.push_back(uint8_t(v));
    check(d.open(info(h)), "multistream", "open");
    const OpusStream* mono = nullptr;
    for (const OpusStream& t : kOpusStreams)
        if (t.channels == 1 && !t.whole) mono = &t;
    const auto single = parse(mono->packets);
    media::OpusAudioDecoder one;
    one.open(info(head(1)));
    const auto middle = decode(one, single);
    bool good = true;
    for (size_t k = 0; k < 4 && good; k++) {
        const auto& a = packets[k].data;
        p.data = {a[0]};
        const size_t n = a.size() - 1;
        if (n >= 252) p.data.push_back(uint8_t(252 + (n & 3))), p.data.push_back(uint8_t((n - 252 - (n & 3)) / 4));
        else p.data.push_back(uint8_t(n));
        p.data.insert(p.data.end(), a.begin() + 1, a.end());
        p.data.insert(p.data.end(), single[k].data.begin(), single[k].data.end());
        good = (a[0] & 3) == 0 && d.decode(p, f) && f.channels == 3 && f.frames == 960 &&
               d.final_range() == (packets[k].range ^ single[k].range);
        for (size_t i = 0; i < 960 && good; i++)
            good = f.samples[3 * i] == all[2 * (960 * k + i) + 1] && f.samples[3 * i + 1] == middle[960 * k + i] &&
                   f.samples[3 * i + 2] == all[2 * (960 * k + i)];
    }
    check(good, "multistream", "channels in their order");
    h[21] = 3;
    check(!d.open(info(h)), "multistream", "a channel that no stream has");
    check(!d.open(info(head(3))), "header", "three channels without a mapping");
    check(!d.open(info(head(0))), "header", "no channels");
    h = head(2);
    h.pop_back();
    check(!d.open(info(h)), "header", "cut");
}

void test_invalid() {
    media::OpusAudioDecoder d;
    d.open(info(head(2)));
    media::Packet p;
    media::AudioFrame f;
    const auto refuse = [&](std::vector<uint8_t> v, const char* what) {
        p.data = std::move(v);
        check(!d.decode(p, f), "section 3.4", what);
    };
    refuse({0xfd, 1, 2, 3}, "two equal frames of an odd size");
    refuse({0xfe}, "no length");
    refuse({0xfe, 252}, "half a length");
    refuse({0xfe, 5, 1, 2}, "a length beyond the end");
    refuse({0xff}, "no count");
    refuse({0xff, 0}, "no frames");
    refuse({0xff, 7, 1, 2, 3, 4, 5, 6, 7}, "more than 120 ms");
    refuse({0xff, 2, 1, 2, 3}, "equal frames that do not fit");
    refuse({0xff, 0x41, 200, 1}, "padding beyond the end");
    refuse({0xff, 0x41, 255, 255}, "padding without an end");
    refuse({0xff, 0x82, 100, 1}, "a frame beyond the end");
    refuse(std::vector<uint8_t>(1277, 0xfc), "a frame of more than 1275 bytes");
}

// Whatever comes: no access outside, no undefined arithmetic, finite samples
void test_damaged() {
    uint32_t seed = 7;
    const auto random = [&] { return (seed = seed * 1664525 + 1013904223) >> 8; };
    bool good = true;
    for (const OpusStream& s : kOpusStreams) {
        const auto packets = parse(s.packets);
        for (int round = 0; round < 40; round++) {
            media::OpusAudioDecoder d;
            d.open(info(head(1 + int(random() & 1))));
            media::Packet p;
            media::AudioFrame f;
            for (const Coded& c : packets) {
                p.data = c.data;
                if (random() % 4 == 0) p.data.resize(random() % (p.data.size() + 1));
                if (random() % 8 == 0) for (uint8_t& b : p.data) b = uint8_t(random());
                for (size_t k = random() % 8; k-- && !p.data.empty();) p.data[random() % p.data.size()] ^= uint8_t(1 << (random() & 7));
                if (d.decode(p, f))
                    for (const float v : f.samples) good &= std::isfinite(v) && std::abs(v) <= 1;
            }
        }
    }
    check(good, "damaged packets", "samples in range");
}

} // namespace

int main() {
    test_streams();
    test_header();
    test_invalid();
    test_damaged();
    std::printf("Opus decoder tests: %d passed, %d failed\n", g_passed, g_failed);
    return g_failed != 0;
}
