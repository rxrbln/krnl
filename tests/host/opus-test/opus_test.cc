// Tests of the Opus decoder without libopus: streams of opus_gen.cc, what containers say of start and end, packets that
// are not valid, damaged ones; the encoder against the decoder
// Copyright (C) 2027 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "media/encode.h"
#include "media/media.h"
#include "media/mux.h"
#include "opus_streams.h"

#include <cmath>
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

using Bytes = std::vector<uint8_t>;

void put(Bytes& to, uint64_t v, int bytes) {
    while (bytes--) to.push_back(uint8_t(v >> 8 * bytes));
}
Bytes join(const std::vector<Bytes>& parts) {
    Bytes all;
    for (const Bytes& b : parts) all.insert(all.end(), b.begin(), b.end());
    return all;
}
Bytes number(uint64_t v, int bytes) {
    Bytes b;
    put(b, v, bytes);
    return b;
}
Bytes text(const char* s) { return Bytes(s, s + std::strlen(s)); }

// 6.5 ms of delay at the start, 500 samples too many at the end
constexpr int kDelay = 312, kPadding = 500;

Bytes webm(const char* codec, const Bytes& extra, const std::vector<Bytes>& packets, bool laced = false) {
    const auto element = [](uint32_t id, const Bytes& body) {
        Bytes b = number(id, id >> 24 ? 4 : id >> 8 ? 2 : 1);
        put(b, 1ull << 28 | body.size(), 4);
        return join({b, body});
    };
    const Bytes audio = element(0xe1, join({element(0xb5, number(0x473b8000, 4)), element(0x9f, {2})}));
    const Bytes track = element(0xae, join({element(0xd7, {1}), element(0x83, {2}), element(0x86, text(codec)),
                                            element(0x56aa, number(6500000, 4)), element(0x63a2, extra), audio}));
    std::vector<Bytes> blocks = {element(0xe7, {0})};
    for (size_t i = 0; i < packets.size(); i += laced ? 2 : 1) {
        Bytes b = {0x81, 0, uint8_t(20 * i), 0};
        if (laced) { // sizes of Xiph: the one of the last is what is left
            b[3] = 2, b.push_back(1);
            for (size_t n = packets[i].size();; n -= 255) {
                b.push_back(uint8_t(std::min<size_t>(n, 255)));
                if (n < 255) break;
            }
            b.insert(b.end(), packets[i].begin(), packets[i].end());
        }
        const bool last = i + (laced ? 2 : 1) >= packets.size();
        b = element(0xa1, join({b, packets[i + laced]}));
        blocks.push_back(element(0xa0, last ? join({b, element(0x75a2, number(kPadding * 1000000000ull / 48000, 4))}) : b));
    }
    return join({element(0x1a45dfa3, {}), element(0x18538067, join({element(0x1654ae6b, track), element(0x1f43b675, join(blocks))}))});
}

Bytes ogg(const Bytes& head, const std::vector<Bytes>& packets) {
    const auto page = [](int flags, int64_t granule, const std::vector<Bytes>& in) {
        Bytes lacing;
        for (const Bytes& p : in) {
            lacing.insert(lacing.end(), p.size() / 255, 255);
            lacing.push_back(uint8_t(p.size() % 255));
        }
        Bytes b = join({text("OggS"), {0, uint8_t(flags)}});
        for (int i = 0; i < 8; i++) b.push_back(uint8_t(granule >> 8 * i));
        b.insert(b.end(), 12, 1); // serial, sequence, checksum
        b.push_back(uint8_t(lacing.size()));
        return join({b, lacing, join(in)});
    };
    Bytes file = join({page(2, 0, {head}), page(0, 0, {text("OpusTags")})});
    const size_t half = packets.size() / 2;
    const auto at = packets.begin();
    return join({file, page(0, int64_t(half) * 960, {at, at + long(half)}),
                 page(4, int64_t(packets.size()) * 960 - kPadding, {at + long(half), packets.end()})});
}

Bytes mp4(const std::vector<Bytes>& packets) {
    const auto box = [](const char* type, const Bytes& body) { return join({number(body.size() + 8, 4), text(type), body}); };
    const auto words = [](const std::vector<uint32_t>& v) {
        Bytes b;
        for (const uint32_t w : v) put(b, w, 4);
        return b;
    };
    const uint32_t n = uint32_t(packets.size());
    const Bytes mdat = box("mdat", join(packets)), ftyp = box("ftyp", text("isom"));
    std::vector<uint32_t> sizes = {0, 0, n};
    for (const Bytes& p : packets) sizes.push_back(uint32_t(p.size()));
    const Bytes dops = box("dOps", {0, 2, kDelay >> 8, kDelay & 255, 0, 0, 0xbb, 0x80, 0, 0, 0});
    const Bytes entry = box("Opus", join({words({0, 1, 0, 0, 2 << 16 | 16, 0, 48000u << 16}), dops}));
    const Bytes stbl = join({box("stsd", join({words({0, 1}), entry})), box("stts", words({0, 1, n, 960})),
                             box("stsc", words({0, 1, 1, n, 1})), box("stsz", words(sizes)),
                             box("stco", words({0, 1, uint32_t(ftyp.size() + 8)}))});
    const Bytes mdia = join({box("mdhd", words({0, 0, 0, 48000, n * 960, 0})), box("hdlr", join({words({0, 0}), text("soun")})),
                             box("minf", box("stbl", stbl))});
    const Bytes edit = box("edts", box("elst", words({0, 1, n * 960 - kDelay - kPadding, kDelay, 1 << 16})));
    const Bytes trak = box("trak", join({box("tkhd", words({0, 0, 0, 1, 0, 0})), edit, box("mdia", mdia)}));
    return join({ftyp, mdat, box("moov", join({box("mvhd", words({0, 0, 0, 48000, n * 960, 0})), trak}))});
}

// Start and end as the file says, and the same if it is opened again when there is more of it
void test_containers() {
    const auto coded = parse(kOpusStreams[0].packets);
    std::vector<Bytes> packets;
    for (const Coded& c : coded) packets.push_back(c.data);
    media::OpusAudioDecoder d;
    d.open(info(head(2)));
    auto all = decode(d, coded);
    all.erase(all.end() - 2 * kPadding, all.end());
    all.erase(all.begin(), all.begin() + 2 * kDelay);

    const auto compare = [&](const char* name, const Bytes& file) {
        media::MediaPipeline whole;
        media::AudioFrame f;
        check(whole.open(file.data(), file.size()) && whole.decode_all_audio(f) && f.samples == all, name, "start and end");
        check(f.pts_us == 0, name, "time of the first sample");

        std::vector<float> grown;
        media::MediaPipeline a, b;
        bool got = false, in_time = true;
        const auto run = [&](media::MediaPipeline& p) {
            while (p.step(&f, &got, nullptr, nullptr)) {
                in_time &= std::abs(f.pts_us - int64_t(grown.size() / 2) * 1000000 / 48000) <= 1000;
                grown.insert(grown.end(), f.samples.begin(), f.samples.end());
            }
        };
        if (a.open(file.data(), file.size() * 2 / 3)) run(a); // the index of the MP4 is at its end
        b.open(file.data(), file.size());
        b.continue_audio(a);
        run(b);
        check(grown == all, name, "opened again with more data");
        check(in_time, name, "time of the packets");

        // New in the whole file, after its first two thirds: what these did not have, without a hole
        const size_t known = file.size() * 2 / 3;
        const auto times = b.new_packet_times(media::MediaType::Audio, 0), late = b.new_packet_times(media::MediaType::Audio, known);
        const auto early = a.is_open() ? a.new_packet_times(media::MediaType::Audio, 0) : std::vector<media::PacketTime>{};
        bool joined = times.size() == packets.size() && std::abs(times.back().to_us - int64_t(all.size() / 2) * 1000000 / 48000) <= 1000;
        for (size_t i = 1; i < times.size(); i++) joined &= std::abs(times[i].from_us - times[i - 1].to_us) <= 1000;
        check(joined, name, "times without a hole");
        if (a.is_open()) check(!early.empty() && !late.empty() && early.size() + late.size() == times.size(), name, "times of the new packets");
    };
    compare("webm", webm("A_OPUS", head(2, kDelay), packets));
    compare("webm, two packets in a block", webm("A_OPUS", head(2, kDelay), packets, true));
    compare("ogg", ogg(head(2, kDelay), packets));
    compare("mp4", mp4(packets));

    // The same for a codec that does not know of it
    std::vector<float> pcm(2 * 960 * 2);
    for (size_t i = 0; i < pcm.size(); i++) pcm[i] = float(i) / 4096;
    const auto* raw = reinterpret_cast<const uint8_t*>(pcm.data());
    const Bytes file = webm("A_PCM/FLOAT/IEEE", {}, {Bytes(raw, raw + 960 * 8), Bytes(raw + 960 * 8, raw + 2 * 960 * 8)});
    media::MediaPipeline p;
    media::AudioFrame f;
    check(p.open(file.data(), file.size()) && p.decode_all_audio(f) &&
              f.samples == std::vector<float>(pcm.begin() + 2 * kDelay, pcm.end() - 2 * kPadding), "pcm in webm", "start and end");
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

// The distance in dB of what was decoded to what was encoded, from a sample on
double distance(const std::vector<float>& in, const std::vector<float>& out, size_t from) {
    double signal = 1e-12, noise = 1e-12;
    for (size_t i = from; i < std::min(in.size(), out.size()); i++) {
        signal += double(in[i]) * in[i];
        noise += double(in[i] - out[i]) * (in[i] - out[i]);
    }
    return 10 * std::log10(signal / noise);
}

std::vector<float> sound(int kind, int channels, int samples) {
    std::vector<float> v;
    uint32_t seed = 1;
    for (int i = 0; i < samples; i++)
        for (int c = 0; c < channels; c++) {
            seed = seed * 1664525 + 1013904223;
            const double t = i / 48000., noise = int32_t(seed) / 2147483648.;
            double x = 0;
            switch (kind) {
            case 0: x = .3 * std::sin((2765 + 3475 * c) * t) + .1 * std::sin(700 * t); break;
            case 1: x = .5 * noise; break;
            case 2: x = .8 * noise * std::exp(-(i % 12000) / 300.); break;
            case 3: x = c ? 0 : .4 * std::sin(3000 * t); break;
            case 4: x = (c ? -.3 : .3) * std::sin(5000 * t); break;
            case 5: x = 1.9 * noise; break; // has to be limited
            case 6: x = i / 9600 % 2 ? .4 * std::sin(2000 * t) : 0; break;
            }
            v.push_back(float(x));
        }
    return v;
}

void test_encoder() {
    constexpr int kFrame = media::OpusAudioEncoder::kFrameSamples;
    // At 128 kbit/s for each channel; noise at the top of the spectrum is lost in every encoder
    constexpr double kLeast[] = {25, 5, 5, 25, 25, 4, 20};
    for (int kind = 0; kind < 7; kind++)
        for (int channels = 1; channels <= 2; channels++)
            for (const uint32_t kbps : {16u, 24u, 48u, 96u, 128u * uint32_t(channels), 510u}) {
                char name[64];
                std::snprintf(name, sizeof name, "encoder, sound %d, %d channels, %u kbit/s", kind, channels, kbps);
                media::OpusAudioEncoder e;
                check(e.open({48000, uint32_t(channels), kbps}), name, "open");
                media::OpusAudioDecoder d;
                check(d.open(info(e.extradata())), name, "header");
                std::vector<float> in = sound(kind, channels, 25 * kFrame), out;
                bool same = true, sized = true;
                media::Packet p;
                media::AudioFrame f;
                for (int i = 0; i < 25; i++) {
                    same &= e.encode(in.data() + i * kFrame * channels, kFrame, i * 20000, p) && d.decode(p, f) &&
                            d.final_range() == e.final_range();
                    sized &= p.data.size() <= std::min(kbps * 20 / 8, 1276u);
                    out.insert(out.end(), f.samples.begin(), f.samples.end());
                }
                check(same, name, "final range");
                check(sized, name, "size");
                for (float& v : in) v = std::clamp(v, -1.f, 1.f);
                if (kbps == 128u * uint32_t(channels))
                    check(distance(in, out, 0) > kLeast[kind], name, "sound");
            }

    media::OpusAudioEncoder e;
    media::Packet p, again;
    check(!e.encode(nullptr, 0, 0, p), "encoder", "not open");
    check(!e.open({48000, 3, 96}), "encoder", "three channels");
    check(e.open({48000, 2, 96}), "encoder", "open");
    const std::vector<float> in = sound(0, 2, kFrame), none(size_t(2 * kFrame));
    check(e.encode(in.data(), 100, 0, p) && p.duration_us == 20000, "encoder", "a short frame");
    e.reset();
    check(e.encode(in.data(), 100, 0, again) && again.data == p.data, "encoder", "after a reset");
    e.reset();
    check(e.encode(none.data(), kFrame, 0, p) && p.data.size() <= 3, "encoder", "silence is small");
}

void test_muxer() {
    constexpr int kFrame = media::OpusAudioEncoder::kFrameSamples;
    media::OpusAudioEncoder e;
    e.open({48000, 2, 256});
    media::WebmMuxer mux;
    const uint32_t track = mux.add_audio_track(media::CodecId::Opus, 48000, 2, e.extradata());
    mux.write_header();
    const std::vector<float> in = sound(0, 2, 10 * kFrame);
    media::Packet p;
    for (int i = 0; i < 10; i++) {
        e.encode(in.data() + i * kFrame * 2, kFrame, i * 20000, p);
        mux.write_packet(track, p.data.data(), p.data.size(), p.pts_us, true);
    }
    mux.finalize();
    const std::vector<uint8_t> file = mux.buffer();
    media::MediaPipeline whole;
    media::AudioFrame f;
    check(whole.open(file.data(), file.size()) && whole.decode_all_audio(f), "muxer", "open");
    check(f.pts_us == 0, "muxer", "time of the first sample");
    check(distance(in, f.samples, 0) > 25, "muxer", "samples in their place");
}

} // namespace

int main() {
    test_encoder();
    test_muxer();
    test_streams();
    test_header();
    test_containers();
    test_invalid();
    test_damaged();
    std::printf("Opus tests: %d passed, %d failed\n", g_passed, g_failed);
    return g_failed != 0;
}
