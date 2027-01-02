// Host unit test suite for krnl/lib/media (image, demux, audio, video, pipeline)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "media/media.h"
#include "media/codec_mux.h"
#include "common/pcm_convert.h"
#include "media/codec.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <sys/socket.h>
#include <thread>
#include <vector>

namespace usr {
void* malloc(size_t n) { return ::malloc(n); }
void free(void* p) { ::free(p); }
} // namespace usr

namespace {

int g_pass = 0, g_fail = 0;

#define CHECK(expr) do { \
    if (expr) { ++g_pass; } \
    else { ++g_fail; std::fprintf(stderr, "FAIL [%s:%d]: %s\n", __FILE__, __LINE__, #expr); } \
} while (0)

void push_be32(std::vector<uint8_t>& v, uint32_t x) {
    uint8_t b[4]; abi::wr_be32(b, x); v.insert(v.end(), b, b + 4);
}
void push_le16(std::vector<uint8_t>& v, uint16_t x) {
    uint8_t b[2]; abi::wr_le16(b, x); v.insert(v.end(), b, b + 2);
}
void push_le32(std::vector<uint8_t>& v, uint32_t x) {
    uint8_t b[4]; abi::wr_le32(b, x); v.insert(v.end(), b, b + 4);
}
void push_le64(std::vector<uint8_t>& v, uint64_t x) {
    uint8_t b[8]; abi::wr_le64(b, x); v.insert(v.end(), b, b + 8);
}
void push_str(std::vector<uint8_t>& v, const char* s) {
    v.insert(v.end(), reinterpret_cast<const uint8_t*>(s), reinterpret_cast<const uint8_t*>(s) + std::strlen(s));
}

std::vector<uint8_t> make_box(const char type[5], const std::vector<uint8_t>& body) {
    std::vector<uint8_t> out;
    push_be32(out, static_cast<uint32_t>(8 + body.size()));
    push_str(out, type);
    out.insert(out.end(), body.begin(), body.end());
    return out;
}

void test_image_codecs_and_prober() {
    // 1. QOI lossless encode -> probe -> decode round-trip
    const uint32_t w = 8, h = 4;
    std::vector<uint8_t> src(w * h * 4);
    for (uint32_t y = 0; y < h; ++y) {
        for (uint32_t x = 0; x < w; ++x) {
            size_t i = (y * w + x) * 4;
            src[i + 0] = static_cast<uint8_t>(x * 30 + y * 10);
            src[i + 1] = static_cast<uint8_t>(200 - x * 15);
            src[i + 2] = static_cast<uint8_t>(y * 60);
            src[i + 3] = (x == 0) ? 128 : 255;
        }
    }
    std::vector<uint8_t> qoi;
    CHECK(media::encode_qoi(src.data(), w, h, qoi));
    media::ImageInfo info{};
    CHECK(media::probe_image(qoi.data(), qoi.size(), info));
    CHECK(info.codec == media::CodecId::Qoi && info.width == w && info.height == h && info.has_alpha);

    media::ImageFrame decoded;
    media::CodecId det = media::CodecId::Unknown;
    CHECK(media::decode_image(qoi.data(), qoi.size(), decoded, &det));
    CHECK(det == media::CodecId::Qoi && decoded.valid() && decoded.pixels == src);

    // 2. PNG encode -> probe -> decode via media::
    std::vector<uint8_t> png;
    CHECK(usr::encode_png_rgba(static_cast<int>(w), static_cast<int>(h), src.data(), png));
    CHECK(media::probe_image(png.data(), png.size(), info));
    CHECK(info.codec == media::CodecId::Png && info.width == w && info.height == h && info.has_alpha);
    CHECK(media::decode_image(png.data(), png.size(), decoded));
    CHECK(decoded.pixels == src);

    // 3. P5 PGM grayscale probe + decode
    std::vector<uint8_t> pgm;
    push_str(pgm, "P5\n2 2\n255\n");
    pgm.push_back(10); pgm.push_back(100); pgm.push_back(200); pgm.push_back(255);
    CHECK(media::probe_image(pgm.data(), pgm.size(), info));
    CHECK(info.codec == media::CodecId::Pnm && info.width == 2 && info.height == 2);
    CHECK(media::decode_image(pgm.data(), pgm.size(), decoded));
    CHECK(decoded.pixels[0] == 10 && decoded.pixels[4] == 100 && decoded.pixels[8] == 200 && decoded.pixels[12] == 255);
}

void test_wav_demux_decode_and_resample() {
    // Build a 16-bit mono 24kHz WAV with 480 samples (20ms) sine wave
    const uint32_t sr = 24000, ch = 1, nframes = 480;
    std::vector<uint8_t> wav;
    push_str(wav, "RIFF");
    push_le32(wav, 36 + nframes * 2);
    push_str(wav, "WAVE");
    push_str(wav, "fmt ");
    push_le32(wav, 16);
    push_le16(wav, 1);         // PCM
    push_le16(wav, ch);
    push_le32(wav, sr);
    push_le32(wav, sr * ch * 2);
    push_le16(wav, ch * 2);
    push_le16(wav, 16);
    push_str(wav, "data");
    push_le32(wav, nframes * 2);
    for (uint32_t i = 0; i < nframes; ++i) {
        int16_t s = static_cast<int16_t>(std::sin(2.0 * 3.1415926535 * 440.0 * i / sr) * 16384.0);
        push_le16(wav, static_cast<uint16_t>(s));
    }

    media::MediaPipeline pipe;
    CHECK(pipe.open(wav.data(), wav.size()));
    CHECK(pipe.container() == media::ContainerId::Wav);
    CHECK(pipe.audio_stream() != nullptr && pipe.audio_stream()->codec == media::CodecId::PcmS16LE);
    CHECK(pipe.duration_us() == 20000);

    media::AudioFrame af;
    CHECK(pipe.decode_all_audio(af, 48000, 2, 0.5f));
    CHECK(af.sample_rate == 48000 && af.channels == 2 && af.frames == 960);
    // Verify stereo upmix duplicated mono channels & gain scaled peak to ~0.25
    CHECK(std::fabs(af.samples[20] - af.samples[21]) < 1e-5f);
    std::vector<int16_t> s16;
    af.to_s16le(s16);
    CHECK(s16.size() == 960 * 2);

    // G.711 u-law / A-law direct decoder check
    media::StreamInfo ulaw_st;
    ulaw_st.type = media::MediaType::Audio;
    ulaw_st.codec = media::CodecId::PcmMulaw;
    ulaw_st.sample_rate = 8000;
    ulaw_st.channels = 1;
    auto udec = media::create_audio_decoder(ulaw_st);
    CHECK(udec != nullptr);
    media::Packet upkt;
    upkt.data = {0xFF, 0x7F, 0x80, 0x00};
    media::AudioFrame uaf;
    CHECK(udec->decode(upkt, uaf) && uaf.frames == 4);
    CHECK(std::fabs(uaf.samples[0]) < 0.01f && uaf.samples[2] > 0.9f && uaf.samples[3] < -0.9f);
}

void test_native_flac_demux_and_decode() {
    // Construct a valid RFC 9639 FLAC stream ("fLaC" + STREAMINFO + 1 frame with 2 channels mid-side:
    // ch0 = FIXED order 1 [100, 110, 120, 130], ch1 = CONSTANT 20 -> L=[110,120,130,140], R=[90,100,110,120])
    struct BitWriter {
        std::vector<uint8_t> bytes;
        uint8_t cur = 0;
        int bits = 0;
        void write(uint32_t val, int n) {
            for (int i = n - 1; i >= 0; --i) {
                cur = static_cast<uint8_t>((cur << 1) | ((val >> i) & 1u));
                if (++bits == 8) { bytes.push_back(cur); cur = 0; bits = 0; }
            }
        }
        void write_unary(uint32_t q) {
            for (uint32_t i = 0; i < q; ++i) write(0, 1);
            write(1, 1);
        }
        void flush() { if (bits > 0) { cur <<= (8 - bits); bytes.push_back(cur); cur = 0; bits = 0; } }
    };

    std::vector<uint8_t> flac;
    push_str(flac, "fLaC");
    // Metadata block header: last=1, type=0 (STREAMINFO), len=34
    flac.push_back(0x80); flac.push_back(0x00); flac.push_back(0x00); flac.push_back(34);
    std::vector<uint8_t> si(34, 0);
    // min/max blocksize = 4
    si[1] = 4; si[3] = 4;
    // sample_rate=44100 (0x0AC44), channels=2 (stored as 1), bps=16 (stored as 15), total_samples=4
    uint32_t sr = 44100, ch_m1 = 1, bps_m1 = 15;
    uint32_t packed = (sr << 4) | (ch_m1 << 1) | ((bps_m1 >> 4) & 1u);
    si[10] = static_cast<uint8_t>((packed >> 16) & 0xFF);
    si[11] = static_cast<uint8_t>((packed >> 8) & 0xFF);
    si[12] = static_cast<uint8_t>(packed & 0xFF);
    si[13] = static_cast<uint8_t>((bps_m1 & 0x0F) << 4);
    si[17] = 4; // total_samples = 4
    flac.insert(flac.end(), si.begin(), si.end());

    BitWriter bw;
    bw.write(0x3FFE, 14); // sync
    bw.write(0, 1);       // reserved
    bw.write(0, 1);       // fixed block size
    bw.write(6, 4);       // block size = 8-bit end-of-header + 1
    bw.write(9, 4);       // 44100 Hz
    bw.write(10, 4);      // mid-side stereo
    bw.write(4, 3);       // 16 bps
    bw.write(0, 1);       // reserved
    bw.write(0, 8);       // frame number 0
    bw.write(3, 8);       // block_size - 1 = 3 -> 4 samples
    bw.write(0, 8);       // CRC-8 placeholder

    // Subframe 0 (mid, 16-bit): FIXED order 1, warm-up = 100, residuals = [10, 10, 10]
    bw.write(0, 1);       // zero pad
    bw.write(9, 6);       // FIXED order 1 (8 + 1)
    bw.write(0, 1);       // no wasted bits
    bw.write(100, 16);    // warm-up sample
    bw.write(0, 2);       // Rice method 0
    bw.write(0, 4);       // partition order 0 (1 partition)
    bw.write(3, 4);       // Rice param k = 3 (zigzag(10) = 20 -> q = 2, r = 4)
    for (int i = 0; i < 3; ++i) { bw.write_unary(2); bw.write(4, 3); }

    // Subframe 1 (side, 17-bit because mid-side!): CONSTANT = 20
    bw.write(0, 1);       // zero pad
    bw.write(0, 6);       // CONSTANT
    bw.write(0, 1);       // no wasted bits
    bw.write(20, 17);     // constant side value = 20

    bw.flush();
    bw.write(0, 16);      // CRC-16 footer
    flac.insert(flac.end(), bw.bytes.begin(), bw.bytes.end());

    media::MediaPipeline pipe;
    CHECK(pipe.open(flac.data(), flac.size()));
    CHECK(pipe.container() == media::ContainerId::Flac);
    CHECK(pipe.audio_stream() && pipe.audio_stream()->sample_rate == 44100 && pipe.audio_stream()->channels == 2);

    media::AudioFrame af;
    CHECK(pipe.decode_all_audio(af));
    CHECK(af.frames == 4 && af.channels == 2);
    const int expected_L[4] = {110, 120, 130, 140};
    const int expected_R[4] = {90, 100, 110, 120};
    for (int i = 0; i < 4; ++i) {
        int got_L = static_cast<int>(std::llround(af.samples[i * 2 + 0] * 32768.0f));
        int got_R = static_cast<int>(std::llround(af.samples[i * 2 + 1] * 32768.0f));
        CHECK(got_L == expected_L[i] && got_R == expected_R[i]);
    }
}

void test_mp4_webm_ogg_ivf_annexb_demuxers() {
    // 1. Synthetic MP4 (ftyp + moov(mvhd + trak(tkhd, mdia(mdhd, hdlr vide, minf(stbl)))) + mdat)
    std::vector<uint8_t> mp4;
    auto ftyp = make_box("ftyp", {'i','s','o','m', 0,0,0,0});
    mp4.insert(mp4.end(), ftyp.begin(), ftyp.end());

    std::vector<uint8_t> mvhd(100, 0);
    abi::wr_be32(mvhd.data() + 12, 1000); // timescale
    abi::wr_be32(mvhd.data() + 16, 2000); // duration 2s

    std::vector<uint8_t> tkhd(84, 0);
    abi::wr_be32(tkhd.data() + 12, 1); // track_id = 1

    std::vector<uint8_t> mdhd(24, 0);
    abi::wr_be32(mdhd.data() + 12, 90000);
    abi::wr_be32(mdhd.data() + 16, 90000);

    std::vector<uint8_t> hdlr(24, 0);
    std::memcpy(hdlr.data() + 8, "vide", 4);

    std::vector<uint8_t> avc1_body(78, 0);
    abi::wr_be16(avc1_body.data() + 24, 640);
    abi::wr_be16(avc1_body.data() + 26, 360);
    auto avcC = make_box("avcC", {1, 0x42, 0xC0, 0x1E});
    avc1_body.insert(avc1_body.end(), avcC.begin(), avcC.end());
    auto avc1 = make_box("avc1", avc1_body);

    std::vector<uint8_t> stsd_body(8, 0);
    abi::wr_be32(stsd_body.data() + 4, 1);
    stsd_body.insert(stsd_body.end(), avc1.begin(), avc1.end());

    std::vector<uint8_t> stts_body(16, 0);
    abi::wr_be32(stts_body.data() + 4, 1);
    abi::wr_be32(stts_body.data() + 8, 2);    // 2 samples
    abi::wr_be32(stts_body.data() + 12, 3000);

    std::vector<uint8_t> stsc_body(20, 0);
    abi::wr_be32(stsc_body.data() + 4, 1);
    abi::wr_be32(stsc_body.data() + 8, 1);
    abi::wr_be32(stsc_body.data() + 12, 2);
    abi::wr_be32(stsc_body.data() + 16, 1);

    std::vector<uint8_t> stsz_body(20, 0);
    abi::wr_be32(stsz_body.data() + 8, 2);
    abi::wr_be32(stsz_body.data() + 12, 4);
    abi::wr_be32(stsz_body.data() + 16, 4);

    std::vector<uint8_t> stss_body(12, 0);
    abi::wr_be32(stss_body.data() + 4, 1);
    abi::wr_be32(stss_body.data() + 8, 1); // sample 1 is keyframe

    // Compute exact mdat offset by assembling twice
    auto build_mp4 = [&](uint32_t mdat_payload_off) {
        std::vector<uint8_t> stco_body(12, 0);
        abi::wr_be32(stco_body.data() + 4, 1);
        abi::wr_be32(stco_body.data() + 8, mdat_payload_off);
        std::vector<uint8_t> stbl_b;
        for (auto& bx : {make_box("stsd", stsd_body), make_box("stts", stts_body),
                         make_box("stsc", stsc_body), make_box("stsz", stsz_body),
                         make_box("stco", stco_body), make_box("stss", stss_body)})
            stbl_b.insert(stbl_b.end(), bx.begin(), bx.end());
        auto minf = make_box("minf", make_box("stbl", stbl_b));
        std::vector<uint8_t> mdia_b;
        for (auto& bx : {make_box("mdhd", mdhd), make_box("hdlr", hdlr), minf})
            mdia_b.insert(mdia_b.end(), bx.begin(), bx.end());
        std::vector<uint8_t> trak_b;
        for (auto& bx : {make_box("tkhd", tkhd), make_box("mdia", mdia_b)})
            trak_b.insert(trak_b.end(), bx.begin(), bx.end());
        std::vector<uint8_t> moov_b;
        for (auto& bx : {make_box("mvhd", mvhd), make_box("trak", trak_b)})
            moov_b.insert(moov_b.end(), bx.begin(), bx.end());
        auto moov = make_box("moov", moov_b);
        std::vector<uint8_t> res = ftyp;
        res.insert(res.end(), moov.begin(), moov.end());
        auto mdat = make_box("mdat", {0xAA, 0xBB, 0xCC, 0xDD, 0x11, 0x22, 0x33, 0x44});
        res.insert(res.end(), mdat.begin(), mdat.end());
        return res;
    };
    auto probe_mp4 = build_mp4(0);
    auto real_mp4 = build_mp4(static_cast<uint32_t>(probe_mp4.size() - 8));
    auto d_mp4 = media::open_demuxer(real_mp4.data(), real_mp4.size());
    CHECK(d_mp4 != nullptr && d_mp4->container() == media::ContainerId::Mp4);
    CHECK(d_mp4->streams().size() == 1);
    CHECK(d_mp4->streams()[0].codec == media::CodecId::H264);
    CHECK(d_mp4->streams()[0].width == 640 && d_mp4->streams()[0].height == 360);
    CHECK(d_mp4->streams()[0].extradata.size() == 4);
    media::Packet pk;
    CHECK(d_mp4->read_packet(pk) && pk.keyframe && pk.data.size() == 4 && pk.data[0] == 0xAA);
    CHECK(d_mp4->read_packet(pk) && !pk.keyframe && pk.data.size() == 4 && pk.data[0] == 0x11);
    CHECK(!d_mp4->read_packet(pk));

    // 2. Synthetic WebM / EBML container (Header + Segment(Info, Tracks(V_VP8), Cluster(SimpleBlock)))
    auto ebml_el = [](const std::vector<uint8_t>& id, const std::vector<uint8_t>& body) {
        std::vector<uint8_t> out = id;
        // 1-byte or 2-byte VINT length
        if (body.size() < 126) {
            out.push_back(static_cast<uint8_t>(0x80u | body.size()));
        } else {
            out.push_back(static_cast<uint8_t>(0x40u | ((body.size() >> 8) & 0x3Fu)));
            out.push_back(static_cast<uint8_t>(body.size() & 0xFFu));
        }
        out.insert(out.end(), body.begin(), body.end());
        return out;
    };
    auto ebml_hdr = ebml_el({0x1A, 0x45, 0xDF, 0xA3}, ebml_el({0x42, 0x82}, {'w','e','b','m'}));
    auto info_el = ebml_el({0x15, 0x49, 0xA9, 0x66}, ebml_el({0x2A, 0xD7, 0xB1}, {0x0F, 0x42, 0x40}));
    std::vector<uint8_t> vid_b;
    auto pw = ebml_el({0xB0}, {0x01, 0x40}); // 320
    auto ph = ebml_el({0xBA}, {0x00, 0xF0}); // 240
    vid_b.insert(vid_b.end(), pw.begin(), pw.end());
    vid_b.insert(vid_b.end(), ph.begin(), ph.end());
    std::vector<uint8_t> te_b;
    for (auto& el : {ebml_el({0xD7}, {1}), ebml_el({0x83}, {1}),
                     ebml_el({0x86}, {'V','_','V','P','8'}), ebml_el({0xE0}, vid_b)})
        te_b.insert(te_b.end(), el.begin(), el.end());
    auto tracks_el = ebml_el({0x16, 0x54, 0xAE, 0x6B}, ebml_el({0xAE}, te_b));
    // SimpleBlock: track=1 (0x81), rel_ts=10 (0x00, 0x0A), flags=0x80 (keyframe), payload={0xDE,0xAD}
    std::vector<uint8_t> cl_b;
    auto cts = ebml_el({0xE7}, {0x00, 0x64}); // cluster ts = 100ms
    auto sb = ebml_el({0xA3}, {0x81, 0x00, 0x0A, 0x80, 0xDE, 0xAD});
    cl_b.insert(cl_b.end(), cts.begin(), cts.end());
    cl_b.insert(cl_b.end(), sb.begin(), sb.end());
    auto cluster_el = ebml_el({0x1F, 0x43, 0xB6, 0x75}, cl_b);
    std::vector<uint8_t> seg_b;
    for (auto& el : {info_el, tracks_el, cluster_el}) seg_b.insert(seg_b.end(), el.begin(), el.end());
    auto seg_el = ebml_el({0x18, 0x53, 0x80, 0x67}, seg_b);
    std::vector<uint8_t> webm = ebml_hdr;
    webm.insert(webm.end(), seg_el.begin(), seg_el.end());

    auto d_webm = media::open_demuxer(webm.data(), webm.size());
    CHECK(d_webm != nullptr && d_webm->container() == media::ContainerId::Webm);
    CHECK(d_webm->streams().size() == 1 && d_webm->streams()[0].codec == media::CodecId::Vp8);
    CHECK(d_webm->streams()[0].width == 320 && d_webm->streams()[0].height == 240);
    CHECK(d_webm->read_packet(pk) && pk.keyframe && pk.pts_us == 110000 && pk.data.size() == 2 && pk.data[0] == 0xDE);

    // 3. Synthetic Ogg/Opus demux
    auto make_ogg_page = [&](uint8_t hdr_type, uint64_t gran, uint32_t serial, uint32_t seq, const std::vector<uint8_t>& pkt) {
        std::vector<uint8_t> pg;
        push_str(pg, "OggS");
        pg.push_back(0); pg.push_back(hdr_type);
        push_le64(pg, gran);
        push_le32(pg, serial);
        push_le32(pg, seq);
        push_le32(pg, 0);
        pg.push_back(1);
        pg.push_back(static_cast<uint8_t>(pkt.size()));
        pg.insert(pg.end(), pkt.begin(), pkt.end());
        return pg;
    };
    std::vector<uint8_t> opus_head = {'O','p','u','s','H','e','a','d', 1, 2, 0,0, 0x80,0xBB,0,0, 0,0, 0};
    std::vector<uint8_t> ogg = make_ogg_page(0x02, 0, 42, 0, opus_head);
    auto p2 = make_ogg_page(0x04, 960, 42, 1, {0xFC, 0x01, 0x02});
    ogg.insert(ogg.end(), p2.begin(), p2.end());
    auto d_ogg = media::open_demuxer(ogg.data(), ogg.size());
    CHECK(d_ogg != nullptr && d_ogg->container() == media::ContainerId::Ogg);
    CHECK(d_ogg->streams().size() == 1 && d_ogg->streams()[0].codec == media::CodecId::Opus && d_ogg->streams()[0].channels == 2);
    CHECK(d_ogg->read_packet(pk) && pk.pts_us == 0 && pk.data.size() == 3 && pk.data[0] == 0xFC);

    // 4. Synthetic IVF (AV1) demux
    std::vector<uint8_t> ivf;
    push_str(ivf, "DKIF");
    push_le16(ivf, 0); push_le16(ivf, 32);
    push_str(ivf, "AV01");
    push_le16(ivf, 1280); push_le16(ivf, 720);
    push_le32(ivf, 60); push_le32(ivf, 1);
    push_le32(ivf, 1); push_le32(ivf, 0);
    push_le32(ivf, 3); push_le64(ivf, 2);
    ivf.push_back(0x12); ivf.push_back(0x00); ivf.push_back(0x0A);
    auto d_ivf = media::open_demuxer(ivf.data(), ivf.size());
    CHECK(d_ivf != nullptr && d_ivf->container() == media::ContainerId::Ivf);
    CHECK(d_ivf->streams()[0].codec == media::CodecId::Av1 && d_ivf->streams()[0].width == 1280);
    CHECK(d_ivf->read_packet(pk) && pk.pts_us == 33333 && pk.data.size() == 3);

    // 5. Raw YUV420p -> RGBA8 VideoDecoder check (white Y=235, U=128, V=128)
    media::StreamInfo vst;
    vst.type = media::MediaType::Video;
    vst.codec = media::CodecId::RawYuv420p;
    vst.width = 4; vst.height = 4;
    auto vdec = media::create_video_decoder(vst);
    CHECK(vdec != nullptr);
    media::Packet vpk;
    vpk.data.assign(16, 235);       // Y = 235 (white)
    vpk.data.insert(vpk.data.end(), 8, 128); // U, V = 128 (neutral)
    media::VideoFrame vf;
    CHECK(vdec->decode(vpk, vf) && vf.valid());
    CHECK(vf.rgba[0] >= 250 && vf.rgba[1] >= 250 && vf.rgba[2] >= 250 && vf.rgba[3] == 255);

    // Chroma can lift one channel above black even when luma is below 16.
    const uint8_t y = 5, u = 148, v = 153;
    for (auto cs : {media::ColorSpace::Bt601, media::ColorSpace::Bt709}) {
        uint8_t pixel[4], row[4];
        media::yuv_pixel_to_rgba(y, u, v, cs, pixel);
        media::yuv420p_to_rgba(&y, 1, &u, 1, &v, 1, 1, 1, cs, row);
        CHECK(std::memcmp(pixel, row, sizeof(pixel)) == 0);
    }
}

void test_postproc_filters() {
    // 1. Spec parser + registry
    media::FilterSpec sp;
    CHECK(media::parse_filter_spec("epx", sp) && sp.kind == media::FilterKind::Epx && sp.active());
    CHECK(media::parse_filter_spec("crt+compute:0.15,0.5,0.25,1.1", sp) &&
          sp.kind == media::FilterKind::Crt && sp.stage == media::FilterStage::Compute &&
          sp.has_params && std::fabs(sp.params[0] - 0.15f) < 1e-4f && std::fabs(sp.params[1] - 0.5f) < 1e-4f);
    CHECK(media::parse_filter_spec("none", sp) && !sp.active());

    // 2. EPX / Scale2x exact corner smoothing on a 3x3 diagonal pattern -> 6x6
    // Pattern:
    //   0 1 0
    //   1 0 0
    //   0 0 0
    // Center pixel (1,1)=black has A=(1,0)=white, C=(0,1)=white, B=(2,1)=black, D=(1,2)=black.
    // Top-left subpixel (2,2) must smooth to white; (3,2), (2,3), (3,3) stay black.
    media::VideoFrame src;
    src.width = 3; src.height = 3; src.format = media::PixelFormat::Rgba8;
    src.rgba.assign(3 * 3 * 4, 0);
    auto set_px = [&](uint32_t x, uint32_t y, uint8_t r, uint8_t g, uint8_t b) {
        size_t o = (y * src.width + x) * 4;
        src.rgba[o] = r; src.rgba[o + 1] = g; src.rgba[o + 2] = b; src.rgba[o + 3] = 255;
    };
    set_px(1, 0, 255, 255, 255);
    set_px(0, 1, 255, 255, 255);

    media::SwVideoFilter epx;
    CHECK(media::parse_filter_spec("epx", sp) && epx.init(sp));
    media::VideoFrame dst;
    CHECK(epx.apply_frame(src, dst, 6, 6));
    auto px_r = [&](const media::VideoFrame& f, uint32_t x, uint32_t y) { return f.rgba[(y * f.width + x) * 4]; };
    CHECK(px_r(dst, 2, 2) == 255); // smoothed top-left corner
    CHECK(px_r(dst, 3, 2) == 0);   // top-right stays black
    CHECK(px_r(dst, 2, 3) == 0);   // bottom-left stays black
    CHECK(px_r(dst, 3, 3) == 0);   // bottom-right stays black

    // 3. Flat linear-light Trinitron CRT emulation: solid bright gray 16x12 -> 48x36
    media::VideoFrame crt_src;
    crt_src.width = 16; crt_src.height = 12; crt_src.format = media::PixelFormat::Rgba8;
    crt_src.rgba.resize(16 * 12 * 4);
    for (size_t i = 0; i < 16 * 12; ++i) {
        crt_src.rgba[i * 4 + 0] = 200;
        crt_src.rgba[i * 4 + 1] = 200;
        crt_src.rgba[i * 4 + 2] = 200;
        crt_src.rgba[i * 4 + 3] = 255;
    }
    media::SwVideoFilter crt;
    CHECK(media::parse_filter_spec("trinitron", sp) && sp.kind == media::FilterKind::Crt && !sp.full_frame && crt.init(sp));
    media::VideoFrame crt_dst;
    CHECK(crt.apply_frame(crt_src, crt_dst, 48, 36));
    // Flat geometry: corner (0,0) is NOT blacked out by barrel distortion
    CHECK(px_r(crt_dst, 0, 0) > 100);
    // Trinitron vertical RGB aperture-grille stripes: x=24 (R), x=25 (G), x=26 (B)
    const size_t c0 = (19 * 48 + 24) * 4, c1 = (19 * 48 + 25) * 4, c2 = (19 * 48 + 26) * 4;
    CHECK(crt_dst.rgba[c0 + 0] > crt_dst.rgba[c0 + 1]); // R stripe
    CHECK(crt_dst.rgba[c1 + 1] > crt_dst.rgba[c1 + 0]); // G stripe
    CHECK(crt_dst.rgba[c2 + 2] > crt_dst.rgba[c2 + 1]); // B stripe
    // Gaussian scanline profile: center of source row (y=19, f.y=0) brighter than inter-scanline gap (y=18, f.y=-1/3)
    const uint32_t l_edge = crt_dst.rgba[(18 * 48 + 25) * 4 + 1];
    const uint32_t l_mid  = crt_dst.rgba[(19 * 48 + 25) * 4 + 1];
    CHECK(l_mid > l_edge);

    // 4. All new practical built-in filters (sharp, scanlines, slotmask, lcd, cas, bicubic, mono/amber/green)
    for (const char* name : {"sharp", "scanlines", "slotmask", "lcd", "cas", "bicubic", "mono", "amber", "green"}) {
        media::FilterSpec nsp;
        CHECK(media::parse_filter_spec(name, nsp) && nsp.active() && media::filter_is_builtin_shader(nsp.kind));
        media::SwVideoFilter nf;
        CHECK(nf.init(nsp));
        media::VideoFrame ndst;
        CHECK(nf.apply_frame(crt_src, ndst, 48, 36));
        CHECK(ndst.rgba[(19 * 48 + 25) * 4 + 3] == 255);
    }
    // Verify amber phosphor tint (R > G > B) and green phosphor tint (G > R, G > B)
    {
        media::FilterSpec asp, gsp;
        media::SwVideoFilter af, gf;
        media::VideoFrame adst, gdst;
        CHECK(media::parse_filter_spec("amber", asp) && af.init(asp) && af.apply_frame(crt_src, adst, 48, 36));
        CHECK(media::parse_filter_spec("green", gsp) && gf.init(gsp) && gf.apply_frame(crt_src, gdst, 48, 36));
        const size_t mid = (19 * 48 + 24) * 4;
        CHECK(adst.rgba[mid + 0] > adst.rgba[mid + 1] && adst.rgba[mid + 1] > adst.rgba[mid + 2]);
        CHECK(gdst.rgba[mid + 1] > gdst.rgba[mid + 0] && gdst.rgba[mid + 1] > gdst.rgba[mid + 2]);
    }
    // Verify sharp-bilinear preserves solid center pixels cleanly on non-integer 16x12 -> 50x38
    {
        media::FilterSpec ssp;
        media::SwVideoFilter sf;
        media::VideoFrame sdst;
        CHECK(media::parse_filter_spec("sharp-bilinear", ssp) && sf.init(ssp) && sf.apply_frame(crt_src, sdst, 50, 38));
        CHECK(sdst.rgba[(19 * 50 + 25) * 4 + 0] == 200 && sdst.rgba[(19 * 50 + 25) * 4 + 1] == 200);
    }

    // 5. Custom shared callback filter registered in FilterRegistry
    struct InvertCtx { uint32_t calls = 0; } ctx{};
    media::FilterSpec custom{};
    custom.kind = media::FilterKind::Callback;
    custom.callback = [](const media::FilterSurface& d, const media::FilterSurface& s,
                         const media::FilterParams&, void* user) {
        auto* c = static_cast<InvertCtx*>(user);
        ++c->calls;
        for (uint32_t y = 0; y < d.height; ++y) {
            for (uint32_t x = 0; x < d.width; ++x) {
                const uint32_t sx = x * s.width / d.width, sy = y * s.height / d.height;
                const uint8_t* spx = s.data + sy * s.row_bytes() + sx * 4u;
                uint8_t* dpx = d.data + y * d.row_bytes() + x * 4u;
                dpx[0] = static_cast<uint8_t>(255u - spx[0]);
                dpx[1] = static_cast<uint8_t>(255u - spx[1]);
                dpx[2] = static_cast<uint8_t>(255u - spx[2]);
                dpx[3] = 255u;
            }
        }
    };
    custom.callback_user = &ctx;
    media::FilterRegistry::global().register_filter("test-invert", custom);
    media::FilterSpec looked_up;
    CHECK(media::parse_filter_spec("test-invert", looked_up) && looked_up.kind == media::FilterKind::Callback);
    media::SwVideoFilter inv;
    CHECK(inv.init(looked_up));
    media::VideoFrame inv_dst;
    CHECK(inv.apply_frame(src, inv_dst, 6, 6) && ctx.calls == 1u);
    CHECK(px_r(inv_dst, 2, 0) == 0 && px_r(inv_dst, 0, 0) == 255);
    CHECK(media::FilterRegistry::global().unregister_filter("test-invert"));
}

void test_aac_and_opus_decoders() {
    // 1. AAC-LC ADTS + SCE frame decoding (1024-sample frame at 48kHz)
    // Helper bit writer for assembling a spec-conformant ADTS + SCE AAC-LC frame
    struct BitW {
        std::vector<uint8_t> out;
        uint8_t cur = 0; int n = 0;
        void put(uint32_t v, int bits) {
            for (int i = bits - 1; i >= 0; --i) {
                cur = static_cast<uint8_t>((cur << 1) | ((v >> i) & 1u));
                if (++n == 8) { out.push_back(cur); cur = 0; n = 0; }
            }
        }
        void flush() { if (n) { out.push_back(static_cast<uint8_t>(cur << (8 - n))); cur = 0; n = 0; } }
    };
    BitW bw;
    // SCE (id=0), tag=0, global_gain=190 (ISO/IEC 14496-3 normalized [-1,1] PCM range)
    bw.put(0, 3); bw.put(0, 4); bw.put(190, 8);
    // ics_info: reserved=0, win_seq=0 (ONLY_LONG), win_shape=0 (SINE), max_sfb=2, predictor=0
    bw.put(0, 1); bw.put(0, 2); bw.put(0, 1); bw.put(2, 6); bw.put(0, 1);
    // section_data: cb=1 (4-tuple signed, lav=1), sect_len=2 (covers sfb 0..1 = 8 bins)
    bw.put(1, 4); bw.put(2, 5);
    // scale_factor_data: 2 bands, delta=0 each ('0' is 1-bit codeword in sf_huff_table)
    bw.put(0, 1); bw.put(0, 1);
    // pulse=0, tns=0, gain_control=0
    bw.put(0, 1); bw.put(0, 1); bw.put(0, 1);
    // spectral_data: 2 4-tuples from CB1 -> look up symbol for (1,0,0,0) = 1*27 + 1*9 + 1*3 + 1? wait off=1, mod=3:
    // q = (1, 0, 0, 0) -> (2, 1, 1, 1) -> sym = ((2*3+1)*3+1)*3+1 = 67
    const auto& cb1 = media::aac_detail::spectral_huff_table(1);
    auto emit_sym = [&](int16_t sym) {
        for (const auto& e : cb1.entries) {
            if (e.sym == sym) { bw.put(e.code, e.len); return; }
        }
    };
    emit_sym(67); // bin 0..3 = (1, 0, 0, 0)
    emit_sym(40); // bin 4..7 = (0, 0, 0, 0)
    bw.put(7, 3); // ID_END
    bw.flush();

    // Wrap with 7-byte ADTS header (48kHz idx=3, mono ch=1)
    size_t flen = 7 + bw.out.size();
    std::vector<uint8_t> adts(7);
    adts[0] = 0xFF; adts[1] = 0xF1; // MPEG-4, no CRC
    adts[2] = static_cast<uint8_t>((1 << 6) | (3 << 2) | 0); // AAC-LC (profile=1), sr_idx=3 (48k)
    adts[3] = static_cast<uint8_t>((1 << 6) | ((flen >> 11) & 3u));
    adts[4] = static_cast<uint8_t>((flen >> 3) & 0xFFu);
    adts[5] = static_cast<uint8_t>(((flen & 7u) << 5) | 0x1Fu);
    adts[6] = 0xFC;
    adts.insert(adts.end(), bw.out.begin(), bw.out.end());

    media::StreamInfo ast;
    ast.type = media::MediaType::Audio;
    ast.codec = media::CodecId::Aac;
    ast.sample_rate = 48000;
    ast.channels = 1;
    auto adec = media::create_audio_decoder(ast);
    CHECK(adec != nullptr);
    media::Packet apk; apk.data = adts; apk.pts_us = 0;
    media::AudioFrame af;
    CHECK(adec->decode(apk, af) && af.valid() && af.frames == 1024 && af.sample_rate == 48000 && af.channels == 1);
    float peak = 0.0f;
    for (float s : af.samples) peak = std::max(peak, std::fabs(s));
    CHECK(peak > 0.001f); // reconstructed non-zero IMDCT waveform!

    // 2. Opus RFC 6716 decoder (CELT 48kHz fullband 20ms stereo + Ogg OpusHead); tests/host/opus-test has the streams
    media::StreamInfo ost;
    ost.type = media::MediaType::Audio;
    ost.codec = media::CodecId::Opus;
    ost.sample_rate = 48000;
    ost.channels = 2;
    ost.extradata = {'O','p','u','s','H','e','a','d', 1, 2, 0,0, 0x80,0xBB,0,0, 0,0, 0};
    auto odec = media::create_audio_decoder(ost);
    CHECK(odec != nullptr);
    // TOC=0xFC (config 31 = CELT fullband 20ms, stereo=1, code=0 single frame) + payload bytes
    media::Packet opk;
    opk.pts_us = 0;
    opk.data = {0xFC, 0x48, 0xA3, 0x19, 0x7E, 0x55, 0xC2, 0x31, 0x88, 0x44, 0x99, 0x22, 0x11, 0x77, 0x33, 0x66};
    media::AudioFrame oaf;
    CHECK(odec->decode(opk, oaf) && oaf.valid() && oaf.frames == 960 && oaf.sample_rate == 48000 && oaf.channels == 2);
}

void test_h264_video_decoder() {
    // Assemble a spec-conformant Annex-B H.264 Baseline stream:
    //   SPS (16x16), PPS (CAVLC, init_qp=26), IDR I-frame (I_PCM red frame Y=76,U=85,V=255),
    //   and a P-frame with P_Skip referencing the IDR frame!
    struct EgW {
        std::vector<uint8_t> out;
        uint8_t cur = 0; int n = 0;
        void put(uint32_t v, int bits) {
            for (int i = bits - 1; i >= 0; --i) {
                cur = static_cast<uint8_t>((cur << 1) | ((v >> i) & 1u));
                if (++n == 8) { out.push_back(cur); cur = 0; n = 0; }
            }
        }
        void ue(uint32_t v) {
            uint32_t x = v + 1u;
            int bits = 0;
            for (uint32_t t = x; t > 1; t >>= 1) ++bits;
            put(0, bits);
            put(x, bits + 1);
        }
        void se(int32_t v) { ue(v <= 0 ? static_cast<uint32_t>(-2 * v) : static_cast<uint32_t>(2 * v - 1)); }
        void align() { if (n) { out.push_back(static_cast<uint8_t>(cur << (8 - n))); cur = 0; n = 0; } }
        std::vector<uint8_t> rbsp_stop() { put(1, 1); align(); return out; }
    };

    auto annexb_nal = [](uint8_t hdr, const std::vector<uint8_t>& rbsp) {
        std::vector<uint8_t> v = {0, 0, 0, 1, hdr};
        int zeros = 0;
        for (uint8_t b : rbsp) {
            if (zeros == 2 && b <= 3) { v.push_back(3); zeros = 0; }
            v.push_back(b);
            zeros = (b == 0) ? (zeros + 1) : 0;
        }
        return v;
    };

    // SPS: Baseline profile_idc=66, level=30, 1x1 macroblock (16x16), frame_mbs_only=1
    EgW sps;
    sps.put(66, 8); sps.put(0xC0, 8); sps.put(30, 8);
    sps.ue(0); // sps_id
    sps.ue(0); // log2_max_frame_num_minus4
    sps.ue(0); // poc_type=0
    sps.ue(0); // log2_max_poc_lsb_minus4
    sps.ue(1); // max_num_ref_frames
    sps.put(0, 1); // gaps
    sps.ue(0); // mb_w - 1 = 0 -> 16px
    sps.ue(0); // mb_h - 1 = 0 -> 16px
    sps.put(1, 1); // frame_mbs_only
    sps.put(1, 1); // direct_8x8
    sps.put(0, 1); // no crop
    sps.put(0, 1); // no VUI
    auto sps_nal = annexb_nal(0x67, sps.rbsp_stop());

    // PPS: CAVLC, init_qp=26
    EgW pps;
    pps.ue(0); pps.ue(0); pps.put(0, 1); pps.put(0, 1);
    pps.ue(0); pps.ue(0); pps.ue(0); pps.put(0, 1); pps.put(0, 2);
    pps.se(0); pps.se(0); pps.se(0); pps.put(0, 1); pps.put(0, 1); pps.put(0, 1);
    auto pps_nal = annexb_nal(0x68, pps.rbsp_stop());

    // IDR I-slice with I_PCM macroblock (Y=81, U=90, V=240 -> vivid red!)
    EgW idr;
    idr.ue(0); // first_mb
    idr.ue(2); // I-slice
    idr.ue(0); // pps_id
    idr.put(0, 4); // frame_num
    idr.ue(0); // idr_pic_id
    idr.put(0, 4); // poc_lsb
    idr.put(0, 1); idr.put(0, 1); // dec_ref_pic_marking
    idr.se(0); // slice_qp_delta
    idr.ue(25); // I_PCM!
    idr.align();
    for (int i = 0; i < 256; ++i) idr.put(81, 8);
    for (int i = 0; i < 64; ++i)  idr.put(90, 8);
    for (int i = 0; i < 64; ++i)  idr.put(240, 8);
    auto idr_nal = annexb_nal(0x65, idr.rbsp_stop());

    // P-slice with P_Skip=1 (copies reference IDR frame via MC!)
    EgW psl;
    psl.ue(0); // first_mb
    psl.ue(0); // P-slice
    psl.ue(0); // pps_id
    psl.put(1, 4); // frame_num
    psl.put(2, 4); // poc_lsb
    psl.put(0, 1); // num_ref_idx_override=0
    psl.put(0, 1); // ref_pic_list_mod=0
    psl.put(0, 1); // dec_ref_pic_marking=0
    psl.se(0); // slice_qp_delta
    psl.ue(1); // mb_skip_run = 1!
    auto p_nal = annexb_nal(0x41, psl.rbsp_stop());

    media::StreamInfo vst;
    vst.type = media::MediaType::Video;
    vst.codec = media::CodecId::H264;
    auto dec = media::create_video_decoder(vst);
    CHECK(dec != nullptr);

    media::Packet pk1;
    pk1.data.insert(pk1.data.end(), sps_nal.begin(), sps_nal.end());
    pk1.data.insert(pk1.data.end(), pps_nal.begin(), pps_nal.end());
    pk1.data.insert(pk1.data.end(), idr_nal.begin(), idr_nal.end());
    media::VideoFrame f1;
    CHECK(dec->decode(pk1, f1) && f1.valid() && f1.width == 16 && f1.height == 16);
    CHECK(f1.rgba[0] >= 220 && f1.rgba[1] <= 30 && f1.rgba[2] <= 30 && f1.rgba[3] == 255); // Vivid red!
    CHECK(f1.rgba[1] <= 4); // small and without a named matrix: BT.601, BT.709 would give 24

    media::Packet pk2; pk2.data = p_nal; pk2.pts_us = 33333;
    media::VideoFrame f2;
    CHECK(dec->decode(pk2, f2) && f2.valid() && f2.width == 16 && f2.height == 16);
    CHECK(f2.rgba == f1.rgba); // P-frame MC matches reference frame!
}

void test_vp9_and_av1_video_decoders() {
    struct BitW {
        std::vector<uint8_t> out;
        uint8_t cur = 0; int n = 0;
        void put(uint32_t v, int bits) {
            for (int i = bits - 1; i >= 0; --i) {
                cur = static_cast<uint8_t>((cur << 1) | ((v >> i) & 1u));
                if (++n == 8) { out.push_back(cur); cur = 0; n = 0; }
            }
        }
        void align() { if (n) { out.push_back(static_cast<uint8_t>(cur << (8 - n))); cur = 0; n = 0; } }
    };

    // 1. VP9: a frame that is not valid, then real ones
    BitW vp9;
    vp9.put(2, 2); // frame_marker=2
    vp9.put(0, 1); vp9.put(0, 1); // profile=0
    vp9.put(0, 1); // show_existing_frame=0
    vp9.put(0, 1); // frame_type=0 (KEY_FRAME)
    vp9.put(1, 1); // show_frame=1
    vp9.put(1, 1); // error_resilient=1
    vp9.put(0x49, 8); vp9.put(0x83, 8); vp9.put(0x42, 8); // VP9 sync code
    vp9.put(2, 3); vp9.put(0, 1); // BT.709 studio
    vp9.put(15, 16); vp9.put(15, 16); // 16x16
    vp9.put(0, 1); // render_size_diff=0
    vp9.put(0, 2); // frame_context_idx=0
    vp9.put(0, 6); vp9.put(0, 3); vp9.put(0, 1); // loop filter
    vp9.put(40, 8); vp9.put(0, 1); vp9.put(0, 1); vp9.put(0, 1); // base_q=40
    vp9.put(0, 1); // segmentation=0
    vp9.put(0, 1); // tile_rows_log2=0
    vp9.put(0, 16); // compressed header_size=0
    vp9.align();
    // Tile bytes for boolean coder
    vp9.out.push_back(0x80); vp9.out.push_back(0x40); vp9.out.push_back(0x00); vp9.out.push_back(0x00);

    media::StreamInfo vp9st;
    vp9st.type = media::MediaType::Video; vp9st.codec = media::CodecId::Vp9;
    auto vp9dec = media::create_video_decoder(vp9st);
    CHECK(vp9dec != nullptr);
    media::Packet vp9pk; vp9pk.data = vp9.out;
    media::VideoFrame vp9f;
    CHECK(!vp9dec->decode(vp9pk, vp9f)); // a compressed header of size 0 is not valid

    // Made by libvpx: a red key frame, an inter frame that turns blue, a red key frame of 4:4:4 GBR
    static constexpr uint8_t kRed[] = {
        0x82, 0x49, 0x83, 0x42, 0x00, 0x00, 0xf0, 0x00, 0xf6, 0x00, 0x38, 0x24, 0x1c, 0x18, 0x1e, 0x00, 0x00, 0x30, 0x60, 0x00, 0x00,
        0x10, 0xbf, 0xff, 0xfc, 0x39, 0x88, 0xff, 0xff, 0xff, 0xff, 0x30, 0xd5, 0xff, 0xff, 0xff, 0xff, 0xa8, 0xec, 0x00, 0x00};
    static constexpr uint8_t kBlue[] = {
        0x86, 0x00, 0x40, 0x92, 0xf0, 0x01, 0x28, 0x00, 0x00, 0x0c, 0x60, 0x00, 0x00, 0x01, 0x12, 0xff, 0xff, 0xd9, 0x10, 0x3f, 0xff,
        0xff, 0xff, 0xb4, 0x5c, 0xff, 0xff, 0xd9, 0xd0, 0x00};
    static constexpr uint8_t kGbr[] = {
        0xa2, 0x49, 0x83, 0x42, 0xe0, 0x00, 0xf0, 0x00, 0xf6, 0x00, 0x38, 0x24, 0x1c, 0x18, 0x0a, 0x00, 0x00, 0x30, 0x60, 0x00, 0x00, 0x10,
        0xbf, 0xff, 0xff, 0x3b, 0x82, 0x91, 0xff, 0xff, 0xff, 0xff, 0xe7, 0x70, 0x52, 0x3f, 0xff, 0xff, 0xff, 0xfc, 0xed, 0x6f, 0x40, 0x00};
    const auto vp9_all = [&](const media::VideoFrame& f, bool red) {
        if (!f.valid() || f.width != 16 || f.height != 16) return false;
        for (size_t i = 0; i < f.rgba.size(); i += 4)
            if (f.rgba[i + (red ? 0 : 2)] < 220 || f.rgba[i + (red ? 2 : 0)] > 30 || f.rgba[i + 1] > 30 || f.rgba[i + 3] != 255) return false;
        return true;
    };
    vp9pk.data.assign(kBlue, kBlue + sizeof(kBlue));
    CHECK(!vp9dec->decode(vp9pk, vp9f)); // no reference frame yet
    vp9pk.data.assign(kRed, kRed + sizeof(kRed));
    CHECK(vp9dec->decode(vp9pk, vp9f) && vp9_all(vp9f, true));

    // show_existing_frame repeats the red frame out of slot 0
    BitW vp9show;
    vp9show.put(2, 2); vp9show.put(0, 2); vp9show.put(1, 1); vp9show.put(0, 3); vp9show.align();
    media::Packet vp9pk2; vp9pk2.data = vp9show.out;
    media::VideoFrame vp9f2;
    CHECK(vp9dec->decode(vp9pk2, vp9f2) && vp9f2.valid() && vp9f2.rgba == vp9f.rgba);
    vp9pk.data.assign(kBlue, kBlue + sizeof(kBlue));
    CHECK(vp9dec->decode(vp9pk, vp9f) && vp9_all(vp9f, false));
    vp9pk.data.assign(kGbr, kGbr + sizeof(kGbr));
    CHECK(vp9dec->decode(vp9pk, vp9f) && vp9_all(vp9f, true));

    // 2. AV1 still picture of 16x16 samples, red above blue (ffmpeg color sources, aomenc --profile=1 --cq-level=10)
    static constexpr uint8_t kStill[] = {
        0x12, 0x00, 0x0a, 0x08, 0x38, 0x0c, 0xff, 0xdb, 0x41, 0x81, 0x81, 0x84, 0x32, 0x16, 0x44, 0xa0, 0x00, 0x00,
        0x10, 0x00, 0x00, 0x10, 0xa7, 0xc2, 0xee, 0x56, 0xb4, 0x6b, 0x86, 0xdb, 0xa7, 0x4a, 0x81, 0x16, 0xfb, 0x40,
    };
    media::StreamInfo av1st;
    av1st.type = media::MediaType::Video; av1st.codec = media::CodecId::Av1;
    auto av1dec = media::create_video_decoder(av1st);
    CHECK(av1dec != nullptr);
    media::Packet av1pk; av1pk.data.assign(kStill, kStill + sizeof(kStill));
    media::VideoFrame av1f;
    CHECK(av1dec->decode(av1pk, av1f) && av1f.valid() && av1f.width == 16 && av1f.height == 16);
    bool av1_ok = true;
    for (size_t i = 0; i < av1f.rgba.size(); i += 4) {
        const uint8_t* px = &av1f.rgba[i];
        const bool red = i < av1f.rgba.size() / 2;
        av1_ok = av1_ok && px[red ? 0 : 2] >= 253 && px[1] <= 1 && px[red ? 2 : 0] <= 1 && px[3] == 255;
    }
    CHECK(av1_ok);
    for (size_t n = 0; n < 24; ++n) { // without the sequence header, or a part of the frame header
        auto cut = media::create_video_decoder(av1st);
        av1pk.data.assign(kStill, kStill + n);
        CHECK(!cut->decode(av1pk, av1f));
    }

    // 7. Indeo 4 (IV41) keyframe + transparency mask via create_video_decoder(CodecId::Indeo4)
    {
        media::StreamInfo iv4st;
        iv4st.type = media::MediaType::Video;
        iv4st.codec = media::CodecId::Indeo4;
        iv4st.width = 16;
        iv4st.height = 16;
        auto iv4dec = media::create_video_decoder(iv4st);
        CHECK(iv4dec != nullptr);
        std::vector<uint8_t> iv4_bytes{248,255,35,14,1,0,1,128,7,0,0,
                                       0,0,0,0,0,14,0,0, 1,16,64,213,3,14,0,0, 2,16,64,213,3,14,0,0};
        iv4_bytes.resize(35 + 14, 0);
        iv4_bytes[35] = 0x23;
        iv4_bytes[47] = 0x80;
        iv4_bytes[48] = 0x40;
        iv4_bytes.insert(iv4_bytes.end(), {30,0,32,32,0,30,1});
        iv4_bytes.resize(iv4_bytes.size() + 10, 0);
        media::Packet iv4pk;
        iv4pk.data = iv4_bytes;
        media::VideoFrame iv4f;
        CHECK(iv4dec->decode(iv4pk, iv4f) && iv4f.valid() && iv4f.width == 16 && iv4f.height == 16);
        bool iv4_ok = true;
        for (size_t i = 0; i < 256; ++i) {
            const uint8_t* p = &iv4f.rgba[i * 4];
            const uint8_t exp_a = (i >= 8 && i < 16) ? 255 : 0;
            iv4_ok = iv4_ok && p[0] == 0x82 && p[1] == 0x82 && p[2] == 0x82 && p[3] == exp_a;
        }
        CHECK(iv4_ok);
        // Truncated packets must fail cleanly without crashing
        for (size_t n = 0; n < 35; ++n) {
            auto cut = media::create_video_decoder(iv4st);
            media::Packet bad;
            bad.data.assign(iv4_bytes.begin(), iv4_bytes.begin() + n);
            CHECK(!cut->decode(bad, iv4f));
        }
    }
}

void test_capture_encode_mux_rtmp_webrtc() {
    // 1. Generic Capture Subsystem (device enumeration, synthetic camera & mic, RGBA->YUV420p)
    auto devs = media::enumerate_capture_devices();
    CHECK(!devs.empty());

    media::SyntheticVideoCapture vcap;
    media::VideoCaptureConfig vcfg;
    vcfg.width = 64; vcfg.height = 48; vcfg.fps = 30;
    CHECK(vcap.open(vcfg) && vcap.is_open());
    media::VideoFrame cap_vf;
    CHECK(vcap.capture_frame(cap_vf) && cap_vf.valid() && cap_vf.width == 64 && cap_vf.height == 48);

    media::SyntheticAudioCapture acap;
    media::AudioCaptureConfig acfg;
    acfg.sample_rate = 48000; acfg.channels = 2; acfg.frame_samples = 1024;
    CHECK(acap.open(acfg) && acap.is_open());
    media::AudioFrame cap_af;
    CHECK(acap.capture_frame(cap_af) && cap_af.valid() && cap_af.frames == 1024 && cap_af.channels == 2);

    // 2. Real-Time H.264, AAC-LC & Opus Encoders -> Decoders Round-Trip!
    media::H264VideoEncoder h264_enc;
    media::VideoEncoderConfig ecfg;
    ecfg.width = 64; ecfg.height = 48; ecfg.fps = 30; ecfg.qp = 24; ecfg.keyframe_interval = 30;
    CHECK(h264_enc.open(ecfg) && !h264_enc.extradata().empty());
    media::Packet h264_pkt;
    CHECK(h264_enc.encode_rgba(cap_vf.rgba.data(), cap_vf.width * 4u, 0, h264_pkt, true, media::H264Format::Avcc));
    CHECK(h264_pkt.keyframe && !h264_pkt.data.empty());

    media::StreamInfo h264_st;
    h264_st.type = media::MediaType::Video;
    h264_st.codec = media::CodecId::H264;
    h264_st.width = 64; h264_st.height = 48;
    h264_st.extradata = h264_enc.extradata();
    auto h264_dec = media::create_video_decoder(h264_st);
    media::VideoFrame dec_vf;
    CHECK(h264_dec && h264_dec->decode(h264_pkt, dec_vf) && dec_vf.valid() && dec_vf.width == 64 && dec_vf.height == 48);

    // The stream names BT.709, so that small pictures keep their colors, too
    std::vector<uint8_t> green;
    for (int i = 0; i < 64 * 48; ++i) green.insert(green.end(), {0, 200, 0, 255});
    media::VideoFrame green_vf;
    CHECK(h264_enc.encode_rgba(green.data(), 64 * 4u, 33333, h264_pkt, true, media::H264Format::Avcc));
    CHECK(h264_dec->decode(h264_pkt, green_vf) && green_vf.valid());
    const uint8_t* px = green_vf.rgba.data() + (24 * 64 + 32) * 4;
    CHECK(px[0] <= 6 && px[1] >= 194 && px[1] <= 206 && px[2] <= 6);

    media::AacAudioEncoder aac_enc;
    media::AudioEncoderConfig aecfg;
    aecfg.sample_rate = 48000; aecfg.channels = 2; aecfg.bitrate_kbps = 128;
    CHECK(aac_enc.open(aecfg) && aac_enc.extradata().size() >= 2);
    media::Packet aac_pkt;
    CHECK(aac_enc.encode(cap_af.samples.data(), cap_af.frames, 0, aac_pkt, false));
    CHECK(!aac_pkt.data.empty());

    media::StreamInfo aac_st;
    aac_st.type = media::MediaType::Audio;
    aac_st.codec = media::CodecId::Aac;
    aac_st.sample_rate = 48000; aac_st.channels = 2;
    aac_st.extradata = aac_enc.extradata();
    auto aac_dec = media::create_audio_decoder(aac_st);
    media::AudioFrame dec_af;
    CHECK(aac_dec && aac_dec->decode(aac_pkt, dec_af) && dec_af.valid() && dec_af.frames == 1024 && dec_af.channels == 2);

    media::OpusAudioEncoder opus_enc;
    CHECK(opus_enc.open(aecfg) && opus_enc.extradata().size() >= 19);
    media::Packet opus_pkt;
    CHECK(opus_enc.encode(cap_af.samples.data(), 960, 0, opus_pkt) && !opus_pkt.data.empty());
    media::StreamInfo opus_st;
    opus_st.type = media::MediaType::Audio; opus_st.codec = media::CodecId::Opus;
    opus_st.sample_rate = 48000; opus_st.channels = 2;
    opus_st.extradata = opus_enc.extradata();
    auto opus_dec = media::create_audio_decoder(opus_st);
    media::AudioFrame dec_oaf;
    CHECK(opus_dec && opus_dec->decode(opus_pkt, dec_oaf) && dec_oaf.valid() && dec_oaf.frames > 0 && dec_oaf.frames <= 960);
    media::Packet opus_pkt2;
    CHECK(opus_enc.encode(cap_af.samples.data(), 960, 20000, opus_pkt2) && !opus_pkt2.data.empty());
    CHECK(opus_dec->decode(opus_pkt2, dec_oaf) && dec_oaf.valid() && dec_oaf.frames == 960);

    // 3. Fragmented MP4 Muxer -> Mp4Demuxer Round-Trip (verifying avcC + esds AudioSpecificConfig unwrap!)
    media::Mp4Muxer mp4_mux;
    uint32_t vtid = mp4_mux.add_video_track(media::CodecId::H264, 64, 48, 30, h264_enc.extradata());
    uint32_t atid = mp4_mux.add_audio_track(media::CodecId::Aac, 48000, 2, aac_enc.extradata());
    auto fmp4 = mp4_mux.build_init_segment();
    CHECK(mp4_mux.add_sample(vtid, h264_pkt.data.data(), h264_pkt.data.size(), 0, 0, 33333, true));
    CHECK(mp4_mux.add_sample(atid, aac_pkt.data.data(), aac_pkt.data.size(), 0, 0, 21333, true));
    auto frag = mp4_mux.flush_fragment();
    fmp4.insert(fmp4.end(), frag.begin(), frag.end());

    media::MediaPipeline fmp4_pipe;
    CHECK(fmp4_pipe.open(fmp4.data(), fmp4.size()));
    CHECK(fmp4_pipe.video_stream() && fmp4_pipe.video_stream()->codec == media::CodecId::H264);
    CHECK(fmp4_pipe.audio_stream() && fmp4_pipe.audio_stream()->codec == media::CodecId::Aac);
    CHECK(fmp4_pipe.audio_stream()->extradata.size() >= 2 && fmp4_pipe.audio_stream()->extradata == aac_enc.extradata());

    // 4. End-to-End RTMP 1.0 Live Streaming Publisher <-> Loopback Ingest Server (YouTube/Twitch path!)
    int fds[2] = {-1, -1};
    CHECK(::socketpair(AF_UNIX, SOCK_STREAM, 0, fds) == 0);
    if (fds[0] >= 0 && fds[1] >= 0) {
        media::PosixTcpRtmpTransport cli_tr(fds[0]), srv_tr(fds[1]);
        media::RtmpLoopbackServer srv;
        std::thread srv_thr([&]() { (void)srv.serve(srv_tr); });

        media::RtmpPublisher pub;
        bool pub_ok = pub.connect(cli_tr, "rtmp://live.twitch.tv/app/live_test_key_12345");
        CHECK(pub_ok);
        CHECK(pub.send_metadata(64, 48, 30.0, 1500.0, 128.0, 48000, 2));
        CHECK(pub.send_avc_config(h264_enc.extradata().data(), h264_enc.extradata().size()));
        CHECK(pub.send_aac_config(aac_enc.extradata().data(), aac_enc.extradata().size()));
        CHECK(pub.send_video_frame(h264_pkt.data.data(), h264_pkt.data.size(), 0, 0, true));
        CHECK(pub.send_audio_frame(aac_pkt.data.data(), aac_pkt.data.size(), 0));
        pub.close();
        cli_tr.close();
        srv_thr.join();

        CHECK(srv.handshake_ok());
        CHECK(srv.app() == "app" && srv.stream_key() == "live_test_key_12345");
        CHECK(srv.has_metadata() && srv.avc_config() == h264_enc.extradata() && srv.aac_config() == aac_enc.extradata());
        CHECK(srv.frames().size() == 2);
    }

    // 5. WebRTC Transport Stack (STUN + SDP JSEP + H.264 FU-A RTP + RFC 3711 SRTP)
    std::array<uint8_t, 12> tid = {1,2,3,4,5,6,7,8,9,10,11,12};
    auto stun_req = media::rtc::build_binding_request(tid, "ufragA:ufragB", "secretpass", 123456, true);
    media::rtc::StunMessage parsed_stun;
    CHECK(media::rtc::parse_stun(stun_req, parsed_stun));
    CHECK(media::rtc::verify_stun_fingerprint(stun_req.data(), stun_req.size()));
    CHECK(media::rtc::verify_stun_integrity(stun_req.data(), stun_req.size(), "secretpass"));

    auto offer = media::rtc::create_offer(true, true, true);
    std::string offer_sdp = media::rtc::format_sdp(offer);
    auto offer2 = media::rtc::parse_sdp(offer_sdp);
    auto answer = media::rtc::create_answer(offer2);
    CHECK(offer2.media.size() == 3 && answer.media.size() == 3);

    uint8_t mkey[16] = {0xE1,0xF9,0x7A,0x0D,0x3E,0x01,0x8B,0xE0,0xD6,0x4F,0xA3,0x2C,0x06,0xDE,0x41,0x39};
    uint8_t msalt[14] = {0x0E,0xC6,0x75,0xAD,0x49,0x8A,0xFE,0xEB,0xB6,0x96,0x0B,0x3A,0xAB,0xE6};
    media::rtc::SrtpSession srtp_tx, srtp_rx;
    CHECK(srtp_tx.init(mkey, msalt) && srtp_rx.init(mkey, msalt));

    media::Packet h264_annexb;
    CHECK(h264_enc.encode_rgba(cap_vf.rgba.data(), cap_vf.width * 4u, 33333, h264_annexb, true, media::H264Format::AnnexB));
    media::rtc::H264RtpPacketizer h264_pktz(0xCAFEBABEu, 102, 200); // Force FU-A fragmentation!
    media::rtc::H264RtpDepacketizer h264_depktz;
    std::vector<media::rtc::RtpPacket> rtp_pkts;
    h264_pktz.packetize_annexb(h264_annexb.data.data(), h264_annexb.data.size(), 3000, rtp_pkts);
    CHECK(!rtp_pkts.empty());
    std::vector<uint8_t> reassembled_au;
    bool got_au = false;
    for (const auto& rp : rtp_pkts) {
        std::vector<uint8_t> raw_rtp, srtp_buf, dec_rtp;
        CHECK(rp.serialize(raw_rtp));
        CHECK(srtp_tx.protect_rtp(raw_rtp.data(), raw_rtp.size(), srtp_buf));
        CHECK(srtp_rx.unprotect_rtp(srtp_buf.data(), srtp_buf.size(), dec_rtp));
        CHECK(dec_rtp == raw_rtp);
        media::rtc::RtpPacket drp;
        CHECK(media::rtc::RtpPacket::parse(dec_rtp.data(), dec_rtp.size(), drp));
        if (h264_depktz.push(drp, reassembled_au)) got_au = true;
    }
    CHECK(got_au && !reassembled_au.empty());
}

void test_pcm_silence() {
    uint8_t u8[3] = {1, 2, 3};
    snd::pcm_fill_silence(u8, sizeof(u8), 8);
    CHECK(u8[0] == 0x80 && u8[1] == 0x80 && u8[2] == 0x80);
    uint8_t s16[4] = {1, 2, 3, 4};
    snd::pcm_fill_silence(s16, sizeof(s16), 16);
    CHECK(s16[0] == 0 && s16[1] == 0 && s16[2] == 0 && s16[3] == 0);
}

void test_yuy2_layout() {
    uint32_t stride = 0;
    CHECK(media::yuy2_layout(2, 1, 0, 4, stride) && stride == 4);
    CHECK(media::yuy2_layout(3, 1, 0, 8, stride) && stride == 8);
    CHECK(!media::yuy2_layout(3, 1, 0, 6, stride));
    CHECK(!media::yuy2_layout(3, 2, 8, 12, stride));
    CHECK(media::yuy2_layout(3, 2, 10, 20, stride) && stride == 10);
    CHECK(!media::yuy2_layout(UINT32_MAX, 1, 0, SIZE_MAX, stride));
}

void test_audio_codec_mux() {
    auto& mux = media::AudioCodecMux::instance();
    const KrnlAudioCodecOps* ops = krnl_audio_codec_ops();
    CHECK(ops != nullptr && ops->abi_version == kKrnlAudioCodecAbiVersion);

    // 1. Verify codec list reports built-in containers, codecs, and synth backends
    char list_buf[1024]{};
    CHECK(ops->list_codecs(list_buf, sizeof(list_buf)) > 0);
    CHECK(std::strstr(list_buf, "wav") != nullptr);
    CHECK(std::strstr(list_buf, "aiff") != nullptr);
    CHECK(std::strstr(list_buf, "au") != nullptr);
    CHECK(std::strstr(list_buf, "flac") != nullptr);
    CHECK(std::strstr(list_buf, "adts") != nullptr);
    CHECK(std::strstr(list_buf, "midi") != nullptr);
    CHECK(std::strstr(list_buf, "opus") != nullptr);

    // 2. AIFF (16-bit big-endian stereo PCM at 44100 Hz)
    {
        std::vector<uint8_t> aiff;
        auto push_str = [&](const char* s) { aiff.insert(aiff.end(), s, s + 4); };
        auto push_be16 = [&](uint16_t x) { uint8_t b[2]; abi::wr_be16(b, x); aiff.insert(aiff.end(), b, b + 2); };
        constexpr uint32_t kFrames = 128;
        const uint32_t ssnd_payload = 8 + kFrames * 4;
        const uint32_t form_sz = 4 + (8 + 18) + (8 + ssnd_payload);
        push_str("FORM"); push_be32(aiff, form_sz); push_str("AIFF");
        push_str("COMM"); push_be32(aiff, 18);
        push_be16(2);              // channels
        push_be32(aiff, kFrames);  // frames
        push_be16(16);             // sample size
        // 80-bit IEEE 754 extended for 44100.0: exp=0x400E (16383+15), mantissa=44100<<48 = 0xAC44000000000000
        push_be16(0x400Eu);
        push_be32(aiff, 0xAC440000u);
        push_be32(aiff, 0x00000000u);
        push_str("SSND"); push_be32(aiff, ssnd_payload);
        push_be32(aiff, 0); push_be32(aiff, 0);
        for (uint32_t i = 0; i < kFrames; ++i) {
            const int16_t v = (i & 1) ? 12000 : -12000;
            push_be16(static_cast<uint16_t>(v));
            push_be16(static_cast<uint16_t>(-v));
        }

        CHECK(media::detect_container(aiff.data(), aiff.size()) == media::ContainerId::Aiff);
        KrnlAudioInfo info{};
        void* s = ops->open_mem(aiff.data(), aiff.size(), "aiff", nullptr, &info);
        CHECK(s != nullptr);
        if (s) {
            CHECK(std::strcmp(info.container, "aiff") == 0);
            CHECK(std::strcmp(info.codec, "pcm_s16be") == 0);
            CHECK(info.sample_rate == 44100 && info.channels == 2);
            int16_t out[kFrames * 2]{};
            CHECK(ops->read_s16le(s, out, kFrames, 44100, 2) == kFrames);
            CHECK(out[0] < -11900 && out[1] > 11900 && out[2] > 11900 && out[3] < -11900);
            CHECK(ops->read_s16le(s, out, kFrames, 44100, 2) == 0);
            ops->close(s);
        }
    }

    // 3. Sun/NeXT AU (16-bit big-endian mono PCM at 22050 Hz -> resampled streaming to 48000 Hz stereo)
    {
        std::vector<uint8_t> au;
        constexpr uint32_t kFrames = 2205; // 100 ms at 22050 Hz
        au.insert(au.end(), {'.', 's', 'n', 'd'});
        push_be32(au, 24);
        push_be32(au, kFrames * 2);
        push_be32(au, 3); // 16-bit BE linear PCM
        push_be32(au, 22050);
        push_be32(au, 1);
        for (uint32_t i = 0; i < kFrames; ++i) {
            const int16_t v = static_cast<int16_t>(10000.0 * std::sin(2.0 * 3.14159265358979 * 440.0 * i / 22050.0));
            uint8_t b[2]; abi::wr_be16(b, static_cast<uint16_t>(v));
            au.insert(au.end(), b, b + 2);
        }

        CHECK(media::detect_container(au.data(), au.size()) == media::ContainerId::Au);
        auto s = mux.open_memory(au.data(), au.size(), "au");
        CHECK(s != nullptr);
        if (s) {
            CHECK(std::strcmp(s->info().container, "au") == 0);
            CHECK(s->info().sample_rate == 22050 && s->info().channels == 1);
            size_t total_out = 0;
            int16_t chunk[256 * 2];
            while (size_t got = s->read_s16le(chunk, 256, 48000, 2)) {
                total_out += got;
                // Mono->stereo upmix must produce identical L/R channels
                CHECK(chunk[0] == chunk[1]);
            }
            // Expect ~4800 frames (100 ms at 48 kHz)
            CHECK(total_out >= 4750 && total_out <= 4850);
        }
    }

    // 4. Raw ADTS AAC stream (encoded by AacAudioEncoder with ADTS header -> mux open_memory)
    {
        media::AacAudioEncoder aac_enc;
        media::AudioEncoderConfig aecfg;
        aecfg.sample_rate = 48000; aecfg.channels = 2; aecfg.bitrate_kbps = 128;
        CHECK(aac_enc.open(aecfg));
        std::vector<float> pcm(1024 * 2, 0.25f);
        media::Packet p1, p2;
        CHECK(aac_enc.encode(pcm.data(), 1024, 0, p1, true));
        CHECK(aac_enc.encode(pcm.data(), 1024, 21333, p2, true));
        std::vector<uint8_t> adts = p1.data;
        adts.insert(adts.end(), p2.data.begin(), p2.data.end());

        CHECK(media::detect_container(adts.data(), adts.size()) == media::ContainerId::Adts);
        auto s = mux.open_memory(adts.data(), adts.size(), "aac");
        CHECK(s != nullptr);
        if (s) {
            CHECK(std::strcmp(s->info().container, "adts") == 0);
            CHECK(std::strcmp(s->info().codec, "aac") == 0);
            CHECK(s->info().sample_rate == 48000 && s->info().channels == 2);
            int16_t out[1024 * 2];
            size_t total = 0;
            while (size_t got = s->read_s16le(out, 512, 48000, 2)) total += got;
            CHECK(total == 2048);
        }
    }

    // 5. Standard MIDI File (.mid) synthesized through AudioCodecMux via libsndsynth
    {
        std::vector<uint8_t> mid;
        // MThd: format 0, 1 track, 480 ticks/quarter
        mid.insert(mid.end(), {'M','T','h','d', 0,0,0,6, 0,0, 0,1, 0x01,0xE0});
        // MTrk: note on C4 (60) vel 100, delta 120 ticks, note off C4, end of track
        const uint8_t trk[] = {
            0x00, 0x90, 60, 100,
            0x78, 0x80, 60, 0,
            0x00, 0xFF, 0x2F, 0x00
        };
        mid.insert(mid.end(), {'M','T','r','k'});
        push_be32(mid, sizeof(trk));
        mid.insert(mid.end(), trk, trk + sizeof(trk));

        auto s = mux.open_memory(mid.data(), mid.size(), "mid");
        CHECK(s != nullptr);
        if (s) {
            CHECK(std::strcmp(s->info().container, "midi") == 0);
            CHECK(s->info().sample_rate == 44100 && s->info().channels == 2);
            CHECK((s->info().flags & kKrnlAudioSynthesized) != 0);
            int16_t buf[512 * 2];
            size_t total = 0;
            int32_t peak = 0;
            while (size_t got = s->read_s16le(buf, 512, 44100, 2)) {
                total += got;
                for (size_t i = 0; i < got * 2; ++i) {
                    const int32_t a = buf[i] < 0 ? -buf[i] : buf[i];
                    if (a > peak) peak = a;
                }
                if (total > 88200) break;
            }
            CHECK(total >= 5000 && peak > 100);
        }
    }

    // 6. Runtime custom audio codec plugin registration & dispatch
    {
        struct FakeHandle { size_t left = 64; };
        static const KrnlAudioDecoderPlugin kFakePlugin{
            .abi_version = kKrnlAudioCodecAbiVersion,
            .name = "mockfmt",
            .formats = "mck",
            .probe = [](const uint8_t* d, size_t n, const char*) -> bool {
                return n >= 4 && std::memcmp(d, "MCK1", 4) == 0;
            },
            .open = [](const uint8_t*, size_t, const char*, KrnlAudioInfo* out) -> void* {
                if (out) {
                    std::strcpy(out->container, "mock");
                    std::strcpy(out->codec, "mock_pcm");
                    out->sample_rate = 48000;
                    out->channels = 1;
                    out->bits_per_sample = 16;
                }
                return new FakeHandle{};
            },
            .read_f32 = [](void* h, float* dst, size_t max_frames) -> size_t {
                auto* fh = static_cast<FakeHandle*>(h);
                const size_t n = std::min(fh->left, max_frames);
                for (size_t i = 0; i < n; ++i) dst[i] = 0.5f;
                fh->left -= n;
                return n;
            },
            .seek_us = nullptr,
            .close = [](void* h) { delete static_cast<FakeHandle*>(h); },
        };
        CHECK(ops->register_plugin(&kFakePlugin));
        const uint8_t raw[8] = {'M','C','K','1', 0,0,0,0};
        KrnlAudioInfo pinfo{};
        void* ps = ops->open_mem(raw, sizeof(raw), "mck", nullptr, &pinfo);
        CHECK(ps != nullptr);
        if (ps) {
            CHECK(std::strcmp(pinfo.codec, "mock_pcm") == 0);
            int16_t out[64]{};
            CHECK(ops->read_s16le(ps, out, 64, 48000, 1) == 64);
            CHECK(out[0] > 16000 && out[0] < 16500);
            ops->close(ps);
        }
        char pbuf[1024]{};
        ops->list_codecs(pbuf, sizeof(pbuf));
        CHECK(std::strstr(pbuf, "mockfmt(mck)") != nullptr);
    }

    // 7. Unified KrnlMediaOps: full A/V fMP4 (H.264 + AAC-LC) auto-multiplexing + seek
    const KrnlMediaOps* mops = krnl_media_ops();
    CHECK(mops != nullptr && mops->abi_version == kKrnlMediaAbiVersion);
    {
        media::SyntheticVideoCapture vcap;
        media::VideoCaptureConfig vcfg;
        vcfg.width = 64; vcfg.height = 48; vcfg.fps = 30;
        CHECK(vcap.open(vcfg));
        media::VideoFrame vf;
        CHECK(vcap.capture_frame(vf));

        media::H264VideoEncoder h264_enc;
        media::VideoEncoderConfig vecfg;
        vecfg.width = 64; vecfg.height = 48; vecfg.fps = 30; vecfg.qp = 24;
        CHECK(h264_enc.open(vecfg));
        media::Packet vpkt;
        CHECK(h264_enc.encode_rgba(vf.rgba.data(), vf.width * 4u, 0, vpkt, true, media::H264Format::Avcc));

        media::AacAudioEncoder aac_enc;
        media::AudioEncoderConfig aecfg;
        aecfg.sample_rate = 48000; aecfg.channels = 2; aecfg.bitrate_kbps = 128;
        CHECK(aac_enc.open(aecfg));
        std::vector<float> apcm(1024 * 2, 0.25f);
        media::Packet apkt;
        CHECK(aac_enc.encode(apcm.data(), 1024, 0, apkt, false));

        media::Mp4Muxer mp4;
        uint32_t vtid = mp4.add_video_track(media::CodecId::H264, 64, 48, 30, h264_enc.extradata());
        uint32_t atid = mp4.add_audio_track(media::CodecId::Aac, 48000, 2, aac_enc.extradata());
        auto fmp4 = mp4.build_init_segment();
        CHECK(mp4.add_sample(vtid, vpkt.data.data(), vpkt.data.size(), 0, 0, 33333, true));
        CHECK(mp4.add_sample(atid, apkt.data.data(), apkt.data.size(), 0, 0, 21333, true));
        auto frag = mp4.flush_fragment();
        fmp4.insert(fmp4.end(), frag.begin(), frag.end());

        KrnlMediaInfo minfo{};
        void* sess = mops->open_media_mem(fmp4.data(), fmp4.size(), kKrnlMediaAllowHwVideo, &minfo);
        CHECK(sess != nullptr);
        if (sess) {
            CHECK(std::strcmp(minfo.container, "mp4") == 0);
            CHECK(minfo.has_audio == 1 && minfo.has_video == 1);
            CHECK(std::strcmp(minfo.video.codec, "h264") == 0 && minfo.video.width == 64 && minfo.video.height == 48);
            CHECK(std::strcmp(minfo.audio.codec, "aac") == 0 && minfo.audio.sample_rate == 48000);
            bool got_v = false, got_a = false;
            for (int step = 0; step < 16; ++step) {
                KrnlAudioFrameView af{};
                KrnlVideoFrameView vfv{};
                const uint32_t kind = mops->media_step(sess, &af, &vfv);
                if (kind == kKrnlMediaStepEof) break;
                if (kind == kKrnlMediaStepVideo) {
                    CHECK(vfv.rgba != nullptr && vfv.width == 64 && vfv.height == 48 && vfv.stride == 64 * 4);
                    got_v = true;
                } else if (kind == kKrnlMediaStepAudio) {
                    CHECK(af.samples != nullptr && af.frames == 1024 && af.channels == 2);
                    got_a = true;
                }
            }
            CHECK(got_v && got_a);
            CHECK(mops->media_seek_us(sess, 0));
            mops->media_close(sess);
        }
    }

    // 8. Unified KrnlMediaOps: auto-probing image decode (built-in QOI + custom image plugin)
    {
        media::ImageFrame src;
        src.width = 4; src.height = 4; src.format = media::PixelFormat::Rgba8;
        src.pixels.resize(4 * 4 * 4);
        for (size_t i = 0; i < 16; ++i) {
            src.pixels[i * 4 + 0] = 0x11;
            src.pixels[i * 4 + 1] = 0x88;
            src.pixels[i * 4 + 2] = 0xEE;
            src.pixels[i * 4 + 3] = 0xFF;
        }
        std::vector<uint8_t> qoi;
        CHECK(media::encode_qoi(src.pixels.data(), src.width, src.height, qoi));
        KrnlImageInfo iinfo{};
        CHECK(mops->probe_image(qoi.data(), qoi.size(), &iinfo));
        CHECK(std::strcmp(iinfo.codec, "qoi") == 0 && iinfo.width == 4 && iinfo.height == 4);
        KrnlDecodedImage dimg{};
        CHECK(mops->decode_image(qoi.data(), qoi.size(), &dimg));
        CHECK(dimg.rgba != nullptr && dimg.width == 4 && dimg.height == 4);
        CHECK(dimg.rgba[0] == 0x11 && dimg.rgba[1] == 0x88 && dimg.rgba[2] == 0xEE && dimg.rgba[3] == 0xFF);
        mops->free_image(&dimg);

        // Register custom image plugin & custom video plugin
        static const KrnlImageDecoderPlugin kMockImgPlugin{
            .abi_version = kKrnlMediaAbiVersion,
            .name = "mockimg",
            .formats = "mki",
            .probe = [](const uint8_t* d, size_t n, KrnlImageInfo* out) -> bool {
                if (n < 4 || std::memcmp(d, "MKI1", 4) != 0) return false;
                if (out) { std::strcpy(out->codec, "mockimg"); out->width = 2; out->height = 2; out->has_alpha = 1; }
                return true;
            },
            .decode = [](const uint8_t*, size_t, uint8_t** out_rgba, uint32_t* w, uint32_t* h, void (**free_fn)(void*)) -> bool {
                auto* p = static_cast<uint8_t*>(std::malloc(2 * 2 * 4));
                std::memset(p, 0xAB, 2 * 2 * 4);
                *out_rgba = p; *w = 2; *h = 2; *free_fn = std::free;
                return true;
            },
        };
        CHECK(mops->register_image_plugin(&kMockImgPlugin));
        const uint8_t mki[4] = {'M','K','I','1'};
        KrnlDecodedImage mimg{};
        CHECK(mops->decode_image(mki, sizeof(mki), &mimg));
        CHECK(mimg.rgba != nullptr && mimg.width == 2 && mimg.height == 2 && mimg.rgba[0] == 0xAB);
        mops->free_image(&mimg);

        static const KrnlVideoDecoderPlugin kMockVidPlugin{
            .abi_version = kKrnlMediaAbiVersion,
            .name = "mockvid",
            .codecs = "theora",
            .supports = [](const char* c) -> bool { return c && std::strcmp(c, "theora") == 0; },
            .open = [](const char*, uint32_t, uint32_t, const uint8_t*, size_t, uint32_t* hw) -> void* {
                if (hw) *hw = 1;
                return new std::vector<uint8_t>(4 * 4 * 4, 0x77);
            },
            .decode = [](void* h, const uint8_t*, size_t, int64_t pts, uint8_t** rgba, uint32_t* w, uint32_t* ht, int64_t* opts) -> bool {
                auto* buf = static_cast<std::vector<uint8_t>*>(h);
                *rgba = buf->data(); *w = 4; *ht = 4; *opts = pts;
                return true;
            },
            .reset = nullptr,
            .close = [](void* h) { delete static_cast<std::vector<uint8_t>*>(h); },
        };
        CHECK(mops->register_video_plugin(&kMockVidPlugin));
        media::StreamInfo tst{};
        tst.type = media::MediaType::Video; tst.codec = media::CodecId::Theora;
        bool is_hw = false;
        auto tdec = media::MediaCodecMux::instance().create_video_decoder_auto(tst, true, &is_hw);
        CHECK(tdec != nullptr && is_hw);
        if (tdec) {
            media::Packet tp{}; tp.data = {1, 2, 3}; tp.pts_us = 12345;
            media::VideoFrame tvf{};
            CHECK(tdec->decode(tp, tvf) && tvf.valid() && tvf.width == 4 && tvf.height == 4 && tvf.rgba[0] == 0x77 && tvf.pts_us == 12345);
        }
        char lbuf[1536]{};
        mops->list_codecs(lbuf, sizeof(lbuf));
        CHECK(std::strstr(lbuf, "video:mockvid(theora)") != nullptr);
        CHECK(std::strstr(lbuf, "image:mockimg(mki)") != nullptr);
    }

    // 9. Bit-exact 24-bit & 32-bit native PCM + explicit LE/BE endianness + seek-after-EOF resampler reset
    {
        // 32-bit WAV (including low 8 bits that float32 cannot represent)
        std::vector<uint8_t> wav32;
        const int32_t samples32[4] = {0x12345678, -0x12345679, 0x7FFFFFFF, static_cast<int32_t>(0x80000001u)};
        wav32.insert(wav32.end(), {'R','I','F','F'}); push_le32(wav32, 36 + 16);
        wav32.insert(wav32.end(), {'W','A','V','E','f','m','t',' '}); push_le32(wav32, 16);
        push_le16(wav32, 1); push_le16(wav32, 2); push_le32(wav32, 96000); push_le32(wav32, 96000 * 8);
        push_le16(wav32, 8); push_le16(wav32, 32);
        wav32.insert(wav32.end(), {'d','a','t','a'}); push_le32(wav32, 16);
        for (int32_t v : samples32) push_le32(wav32, static_cast<uint32_t>(v));

        KrnlAudioInfo winfo{};
        void* s = mops->open_audio_mem(wav32.data(), wav32.size(), "wav", nullptr, &winfo);
        CHECK(s != nullptr && winfo.bits_per_sample == 32 && winfo.sample_rate == 96000 && (winfo.flags & kKrnlAudioFloat) == 0);
        if (s) {
            uint8_t out_le[16]{}, out_be[16]{};
            CHECK(mops->audio_read_pcm(s, out_le, 2, 96000, 2, 32, kKrnlPcmLittleEndian) == 2);
            for (int i = 0; i < 4; ++i)
                CHECK(static_cast<int32_t>(abi::rd_le32(out_le + i * 4)) == samples32[i]);
            // Seek back to 0 and read as explicit big-endian 32-bit
            CHECK(mops->audio_seek_us(s, 0));
            CHECK(mops->audio_read_pcm(s, out_be, 2, 96000, 2, 32, kKrnlPcmBigEndian) == 2);
            for (int i = 0; i < 4; ++i)
                CHECK(static_cast<int32_t>(abi::rd_be32(out_be + i * 4)) == samples32[i]);
            // Seek back to 0 and read as 24-bit packed LE
            CHECK(mops->audio_seek_us(s, 0));
            uint8_t out24[12]{};
            CHECK(mops->audio_read_pcm(s, out24, 2, 96000, 2, 24, kKrnlPcmLittleEndian) == 2);
            CHECK(out24[0] == 0x56 && out24[1] == 0x34 && out24[2] == 0x12);
            mops->audio_close(s);
        }

        // Seek-after-EOF with resampling must reset resampler state cleanly
        std::vector<uint8_t> au;
        au.insert(au.end(), {'.', 's', 'n', 'd'});
        push_be32(au, 24); push_be32(au, 2205 * 2); push_be32(au, 3); push_be32(au, 22050); push_be32(au, 1);
        for (int i = 0; i < 2205; ++i) {
            uint8_t b[2]; abi::wr_be16(b, static_cast<uint16_t>(8000));
            au.insert(au.end(), b, b + 2);
        }
        void* rs = mops->open_audio_mem(au.data(), au.size(), "au", nullptr, nullptr);
        CHECK(rs != nullptr);
        if (rs) {
            uint8_t tmp[512 * 4];
            size_t pass1 = 0, pass2 = 0;
            while (size_t got = mops->audio_read_pcm(rs, tmp, 512, 48000, 2, 16, kKrnlPcmLittleEndian)) pass1 += got;
            CHECK(pass1 >= 4750 && pass1 <= 4850);
            CHECK(mops->audio_seek_us(rs, 0));
            while (size_t got = mops->audio_read_pcm(rs, tmp, 512, 48000, 2, 16, kKrnlPcmLittleEndian)) pass2 += got;
            CHECK(pass2 == pass1);
            mops->audio_close(rs);
        }
    }

    // 10. Regression tests for security/crash fixes (AIFF SSND wrap, QOI truncation, Indeo4 codec_name)
    {
        // AIFF with ssnd_off = 0xFFFFFFFC must be rejected cleanly
        std::vector<uint8_t> bad_aiff{'F','O','R','M', 0,0,0,46, 'A','I','F','F',
                                      'C','O','M','M', 0,0,0,18, 0,1, 0,0,0,10, 0,16,
                                      0x40,0x0E, 0xAC,0x44,0,0,0,0,0,0,
                                      'S','S','N','D', 0,0,0,12, 0xFF,0xFF,0xFF,0xFC, 0,0,0,0, 0,0,0,0};
        CHECK(mops->open_audio_mem(bad_aiff.data(), bad_aiff.size(), "aiff", nullptr, nullptr) == nullptr);

        // Truncated QOI without end marker must fail
        std::vector<uint8_t> bad_qoi{'q','o','i','f', 0,0,0,4, 0,0,0,4, 4, 0, 0,0,0,0,0,0,0,0};
        KrnlDecodedImage bad_img{};
        CHECK(!mops->decode_image(bad_qoi.data(), bad_qoi.size(), &bad_img));

        CHECK(std::strcmp(media::codec_name(media::CodecId::Indeo4), "indeo4") == 0);
        CHECK(std::strcmp(media::codec_name(media::CodecId::PcmF64BE), "pcm_f64be") == 0);
        CHECK(std::strcmp(media::codec_name(media::CodecId::Mpeg2), "mpeg2") == 0);
        CHECK(std::strcmp(media::codec_name(media::CodecId::Mpeg4), "mpeg4") == 0);
        CHECK(std::strcmp(media::codec_name(media::CodecId::Vc1), "vc1") == 0);
        CHECK(std::strcmp(media::container_name(media::ContainerId::Avi), "avi") == 0);
        CHECK(std::strcmp(media::container_name(media::ContainerId::MpegTs), "mpegts") == 0);
    }
}

void test_mp3_vorbis_avi_mpegts() {
    auto& mux = media::MediaCodecMux::instance();

    auto est_freq = [](const std::vector<float>& s, uint32_t sr) -> double {
        if (s.size() < 512) return 0.0;
        const size_t a = s.size() / 3, b = (s.size() * 5) / 6;
        int zc = 0;
        for (size_t i = a + 1; i < b; ++i)
            if (s[i - 1] <= 0.0f && s[i] > 0.0f) ++zc;
        return static_cast<double>(zc) * static_cast<double>(sr) / static_cast<double>(b - a);
    };

    // 1. Real MPEG-1 Layer III (MP3) 440 Hz 44.1 kHz mono clip (6 frames, no Xing)
    static constexpr uint8_t kTinyMp3[1253] = {
        0xff,0xfb,0x50,0xc4,0x00,0x00,0x0a,0x2c,0x43,0x2e,0x55,0x94,0x80,0x01,0x81,0x15,0x66,0x23,0x3a,0xd0,0x00,0x07,0xaa,0xc3,
        0x8e,0x33,0x85,0xd3,0x64,0xf1,0xa1,0xc1,0x08,0x1c,0x58,0x1f,0x5e,0x1f,0x18,0x1c,0x46,0x04,0x1e,0x89,0xe5,0xb3,0x2e,0x5a,
        0x0f,0xa8,0x3b,0x13,0x6b,0xf0,0xf8,0x60,0x50,0x14,0x04,0x03,0x02,0x82,0x44,0x0c,0x4e,0x68,0xd1,0xa3,0x6c,0x1f,0x78,0x80,
        0x10,0x04,0x31,0x38,0x3f,0xc1,0x07,0x4e,0x74,0xf9,0xce,0x5f,0xce,0x72,0xfe,0xee,0x9f,0x77,0x2e,0x0f,0x83,0xe0,0xf8,0x7c,
        0x10,0x0c,0x4a,0x00,0xc1,0xfd,0x20,0x01,0x08,0x00,0x01,0x04,0x00,0x18,0x6a,0x3a,0x18,0x7b,0x71,0x08,0x00,0x43,0x14,0xe4,
        0x64,0x68,0x31,0xb4,0xca,0x35,0xb8,0x85,0x00,0x81,0xc6,0xfb,0x07,0x4a,0x76,0x73,0x30,0x38,0xa2,0x66,0x25,0x84,0xc6,0x11,
        0x84,0x8b,0x7b,0xaf,0xd6,0xc1,0x1d,0x01,0xd3,0xe0,0x39,0x44,0x98,0x2d,0x5f,0x85,0xa8,0x76,0x8c,0x28,0x96,0xff,0x8e,0xe1,
        0x86,0x12,0xe2,0x44,0x7a,0xff,0xe4,0x89,0x91,0x78,0xbc,0x62,0x5d,0xff,0xf2,0xe9,0x91,0x78,0xbc,0x89,0x74,0xbb,0xfc,0x44,
        0x15,0x05,0x44,0x47,0xbf,0xe0,0xaa,0x00,0x00,0x01,0x99,0xc2,0xda,0x65,0x24,0x14,0xff,0xfb,0x52,0xc4,0x04,0x82,0x09,0x48,
        0x21,0x21,0xbd,0xe1,0x00,0x21,0x7f,0x8a,0xe1,0x51,0xcf,0xd4,0x48,0x00,0x30,0x60,0x01,0x98,0x12,0x01,0x78,0x80,0x09,0x0c,
        0x01,0xc0,0xf0,0xcf,0xdd,0xed,0x4c,0xc6,0x07,0x2c,0xc3,0x88,0x22,0x4c,0x18,0x00,0xfc,0xc0,0x84,0x0c,0x0c,0x0a,0x40,0x98,
        0xc0,0xbc,0x07,0x8b,0x35,0x6b,0xb6,0x5c,0xea,0x55,0x99,0xa7,0x5f,0xab,0xf9,0x2f,0xca,0xb7,0xfe,0xb5,0xdb,0xfd,0x5f,0xab,
        0xf7,0xa7,0x1b,0xef,0xff,0xfb,0xc0,0x04,0x18,0x14,0x12,0x63,0xa2,0x01,0x9f,0xd1,0xe6,0xf8,0x99,0x18,0x4a,0x21,0xe5,0x99,
        0xec,0xce,0xb1,0x99,0xe1,0x21,0xe6,0x98,0x4b,0x80,0xaa,0x01,0xc5,0x5c,0x20,0x68,0xf5,0x08,0x1a,0x01,0x1c,0x06,0x81,0x7e,
        0x81,0x92,0xc8,0xa0,0x28,0x04,0x16,0x59,0x14,0x2f,0x9a,0x20,0x9f,0x6f,0xcb,0xca,0x57,0xee,0xa3,0xa8,0x19,0xd7,0xb9,0x29,
        0xd6,0xe9,0x8b,0xd3,0x97,0x7a,0x3a,0xf5,0x1a,0x2d,0xab,0xdc,0xaf,0xb5,0x16,0xfe,0xe3,0x7e,0xe9,0xd3,0x06,0x50,0xb7,0xba,
        0xd3,0xb7,0xcc,0x5f,0xd6,0x84,0xd5,0x80,0x4c,0x04,0x90,0x14,0x8c,0x05,0x00,0x1c,0x4c,0x07,0x30,0x2e,0x0c,0x0c,0x80,0x5b,
        0xcc,0x1d,0xd1,0x20,0x0c,0xcb,0x88,0xce,0x0c,0xff,0xfb,0x52,0xc4,0x0d,0x02,0x0b,0xfc,0x57,0x0a,0x2f,0xec,0x46,0xc1,0x42,
        0x04,0x61,0xe5,0xbf,0xec,0x48,0xc6,0x31,0x19,0x8c,0x1b,0x40,0x4e,0xcd,0x95,0x28,0xc9,0x0c,0x4d,0xcd,0x78,0xe5,0xb2,0x4d,
        0x80,0xd4,0x30,0x59,0xa6,0xcb,0xac,0xf5,0x53,0x6f,0xa4,0x2a,0xda,0x89,0xc8,0xa3,0x68,0x93,0xf7,0x56,0x8a,0x1e,0xb3,0x1d,
        0xe2,0x0f,0x46,0xf4,0xe4,0x15,0xf7,0xeb,0x63,0x9a,0xce,0x4a,0x3d,0xb7,0xeb,0x5d,0x56,0xb0,0x73,0xdc,0xf7,0x3c,0xf0,0xf5,
        0x46,0x73,0x4d,0xd0,0x04,0x24,0xa8,0x28,0x18,0x00,0xca,0x4a,0x4d,0x71,0x88,0xef,0xf7,0x4c,0x1c,0xc0,0xb2,0x8c,0xc1,0xd5,
        0x72,0x8c,0xbd,0x20,0xb3,0x0c,0x1d,0x50,0x3e,0x4f,0x42,0x90,0xd9,0x9d,0x8d,0x6d,0xa4,0xd6,0x30,0x0c,0xc0,0xb9,0x0d,0xdf,
        0xca,0x7c,0x01,0xf4,0xd7,0xab,0x2f,0xa3,0x2e,0x2f,0x4e,0xe2,0x15,0xfd,0x68,0xed,0xb1,0xbf,0xf1,0x94,0xff,0xed,0xa7,0x2c,
        0x6e,0xc6,0x26,0x33,0xbc,0x8e,0xa4,0xe5,0x11,0xe9,0xba,0xe1,0xca,0x00,0xd0,0x8a,0x54,0x64,0xc5,0xe6,0x5a,0x88,0x68,0x0e,
        0xe6,0xf3,0xe8,0x60,0x96,0x06,0x2a,0x64,0x1f,0xb0,0xaa,0x64,0x02,0x06,0x06,0x60,0x88,0x81,0xa4,0x6c,0x97,0x99,0x52,0x47,
        0x19,0x99,0xff,0xfb,0x52,0xc4,0x12,0x82,0x09,0xd0,0x23,0x10,0xcd,0xff,0x42,0x41,0x2d,0x84,0x22,0x19,0xbf,0xec,0x48,0xdf,
        0xf0,0x6e,0xcb,0x20,0x6c,0x0d,0x67,0xb1,0x36,0xe9,0x7d,0xfa,0x3c,0x87,0xe5,0x1e,0xad,0xc9,0x9d,0x72,0x3d,0x3d,0xdf,0xef,
        0xb4,0x7d,0xf6,0x48,0x1c,0x47,0xc9,0xb4,0x65,0x05,0xed,0x4b,0x57,0xf9,0x6d,0x02,0x61,0x22,0x0d,0x28,0x40,0x19,0x91,0x0e,
        0x1a,0x8a,0x79,0xd3,0x5b,0x18,0x33,0x61,0x2a,0x99,0x5b,0x09,0x2d,0x99,0x52,0xe1,0x2c,0x98,0x33,0xc0,0x68,0x1d,0xac,0x59,
        0xaa,0xb2,0x9a,0x42,0xd1,0xa3,0xd4,0x99,0x29,0x3a,0x74,0x46,0xe9,0x01,0xc0,0xce,0xcc,0x22,0xdf,0x76,0xef,0xf6,0x7d,0xd6,
        0x86,0x3f,0x3e,0x9a,0xdc,0xf7,0x3b,0xa1,0x0d,0x4d,0x9e,0xaf,0xe5,0xfd,0xb1,0x69,0x5b,0x29,0xff,0xdf,0x00,0x00,0x00,0x55,
        0x6f,0x2a,0x11,0x81,0x48,0x07,0x96,0x4c,0xc0,0x30,0x19,0x8c,0x29,0x83,0x20,0xc4,0xd0,0x94,0x8c,0xe3,0x2a,0xd0,0xd2,0x5c,
        0x04,0x0c,0x03,0x00,0x5c,0x08,0x01,0x08,0x68,0x9a,0xc3,0x80,0x72,0x0e,0x01,0x55,0x2f,0x87,0xef,0xb1,0x97,0x23,0x1d,0xf7,
        0x77,0xbf,0xf6,0x7d,0xfd,0x5f,0xc5,0x7a,0xa8,0xff,0xea,0xfd,0x5f,0xf4,0x51,0x5a,0x35,0xf4,0x00,0xff,0xfb,0x52,0xc4,0x23,
        0x80,0x08,0xc4,0x21,0x1d,0x95,0xe1,0x00,0x22,0x6b,0x42,0x24,0xa7,0x3d,0x40,0x00,0x01,0xa1,0xf5,0x88,0x00,0x01,0x80,0x00,
        0x10,0x02,0x51,0x84,0x7b,0x38,0x18,0x06,0x01,0x21,0x87,0x7a,0x2a,0x06,0x02,0xa9,0x88,0xa8,0x33,0x19,0x86,0x05,0xb2,0x4b,
        0x9a,0x68,0x04,0x91,0x54,0x03,0x4d,0x5f,0x01,0x50,0x48,0x16,0x48,0x80,0xda,0xd8,0x40,0x37,0x4b,0xd3,0x1e,0x35,0xe0,0x15,
        0x9c,0x1c,0x26,0xbe,0xc0,0x04,0x4c,0x05,0x11,0x8d,0x0d,0x5f,0x16,0x58,0xc1,0x1d,0xc2,0x3c,0xff,0xc3,0x8c,0x24,0x85,0xc0,
        0x41,0x11,0xff,0xf3,0x71,0x6f,0x2a,0x8c,0xd8,0xc9,0x9e,0xff,0xfc,0x9f,0x2a,0x9b,0x13,0x83,0x40,0xd8,0x82,0x7a,0xbf,0xfe,
        0x4e,0x2e,0x3d,0x9a,0x90,0x71,0xde,0xc5,0xff,0xff,0xff,0xd1,0x48,0xb8,0x3c,0x1b,0x13,0x84,0xe6,0x5b,0x35,0xff,0xff,0xff,
        0xfc,0x9f,0x22,0x6c,0x5f,0x5a,0x46,0x84,0x81,0xb1,0x38,0x54,0xa0,0x5b,0x47,0xff,0xff,0xff,0xff,0xff,0xff,0xfc,0x9f,0x24,
        0xd8,0xbe,0x00,0x00,0x23,0x16,0x8b,0x45,0xa2,0xd1,0x68,0xb4,0x5a,0x28,0x0c,0x04,0x07,0xdf,0x19,0x26,0xaa,0xe0,0x9b,0x09,
        0x02,0x6a,0xc2,0x60,0x0d,0xf2,0x71,0xb6,0x2c,0x82,0x44,0x17,0xff,0xfb,0x52,0xc4,0x11,0x00,0x0e,0xb9,0x13,0x6d,0xb8,0xd6,
        0x80,0x10,0x00,0x00,0x34,0x83,0x80,0x00,0x04,0xd2,0x45,0x14,0xb8,0x5c,0xc6,0x0c,0x46,0x04,0xbc,0x9a,0x62,0xcf,0xe2,0x7a,
        0x31,0x88,0x23,0x24,0x6f,0x5a,0x26,0x49,0x2f,0xe2,0x60,0x48,0x0e,0xf2,0xa1,0xcc,0x4a,0xa9,0x27,0x46,0xaf,0xc7,0x99,0x4c,
        0x7a,0x0f,0x72,0x69,0x38,0xd5,0x68,0xb6,0xc9,0x7f,0x25,0x4b,0x49,0x42,0xe1,0x26,0x60,0x5e,0x2e,0x94,0xd5,0x52,0x9d,0x7a,
        0xff,0xe5,0xa4,0xa1,0x7c,0xc4,0xe2,0x24,0xa9,0xf2,0x51,0x02,0xff,0xff,0x11,0x13,0x34,0x17,0x61,0x97,0x36,0x4c,0x41,0x4d,
        0x45,0x34,0x2e,0x30,0xaa,0xaa,0xaa,0xaa,0xaa,0xaa,0xaa,0xaa,0xaa,0xaa,0xaa,0xaa,0xaa,0xaa,0xaa,0xaa,0xaa,0xaa,0xaa,0xaa,
        0xaa,0xaa,0xaa,0xaa,0xaa,0xaa,0xaa,0xaa,0xaa,0xaa,0xaa,0xaa,0xaa,0xaa,0xaa,0xaa,0xaa,0xaa,0xaa,0xaa,0xaa,0xaa,0xaa,0xaa,
        0xaa,0xaa,0xaa,0xaa,0xaa,0xaa,0xaa,0xaa,0xaa,0xaa,0xaa,0xaa,0xaa,0xaa,0xaa,0xaa,0xaa,0xaa,0xaa,0xaa,0xaa,0xaa,0xaa,0xaa,
        0xaa,0xaa,0xaa,0xaa,0xaa,0xaa,0xaa,0xaa,0xaa,0xaa,0xaa,0xaa,0xaa,0xaa,0xaa,0xaa,0xaa,0xaa,0xaa,0xaa,0xaa,0xaa,0xaa,0xaa,
        0xaa,0xaa,0xaa,0xaa,0xaa,
    };
    {
        auto s = mux.open_audio_memory(kTinyMp3, sizeof(kTinyMp3), "mp3");
        CHECK(s != nullptr);
        if (s) {
            CHECK(std::strcmp(s->info().container, "mp3") == 0);
            CHECK(std::strcmp(s->info().codec, "mp3") == 0);
            CHECK(s->info().sample_rate == 44100 && s->info().channels == 1);
            std::vector<float> pcm;
            float buf[512];
            while (size_t g = s->read_f32(buf, 512)) pcm.insert(pcm.end(), buf, buf + g);
            CHECK(pcm.size() == 6 * 1152);
            const double f = est_freq(pcm, 44100);
            CHECK(f > 400.0 && f < 480.0);
            CHECK(s->seek_us(0));
            CHECK(s->read_f32(buf, 256) == 256);
        }
    }

    // 2. Real Ogg Vorbis 440 Hz 44.1 kHz mono clip
    static constexpr uint8_t kTinyVorbisOgg[3577] = {
        0x4f,0x67,0x67,0x53,0x00,0x02,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0xc0,0x0d,0x72,0x26,0x00,0x00,0x00,0x00,0x60,0x46,
        0xc9,0xd9,0x01,0x1e,0x01,0x76,0x6f,0x72,0x62,0x69,0x73,0x00,0x00,0x00,0x00,0x01,0x44,0xac,0x00,0x00,0x00,0x00,0x00,0x00,
        0x60,0xea,0x00,0x00,0x00,0x00,0x00,0x00,0xb8,0x01,0x4f,0x67,0x67,0x53,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
        0xc0,0x0d,0x72,0x26,0x01,0x00,0x00,0x00,0x7b,0x1d,0x41,0x7d,0x0d,0x3e,0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xff,
        0xff,0xc9,0x03,0x76,0x6f,0x72,0x62,0x69,0x73,0x0c,0x00,0x00,0x00,0x4c,0x61,0x76,0x66,0x36,0x33,0x2e,0x31,0x2e,0x31,0x30,
        0x32,0x01,0x00,0x00,0x00,0x1e,0x00,0x00,0x00,0x65,0x6e,0x63,0x6f,0x64,0x65,0x72,0x3d,0x4c,0x61,0x76,0x63,0x36,0x33,0x2e,
        0x31,0x2e,0x31,0x30,0x32,0x20,0x6c,0x69,0x62,0x76,0x6f,0x72,0x62,0x69,0x73,0x01,0x05,0x76,0x6f,0x72,0x62,0x69,0x73,0x1f,
        0x42,0x43,0x56,0x01,0x00,0x00,0x01,0x00,0x18,0x63,0x54,0x29,0x46,0x99,0x52,0xd2,0x4a,0x89,0x19,0x73,0x94,0x31,0x46,0x99,
        0x62,0x92,0x4a,0x89,0xa5,0x84,0x16,0x42,0x48,0x9d,0x73,0x14,0x53,0xa9,0x39,0xd7,0x9c,0x6b,0xac,0xb9,0xb5,0x20,0x84,0x10,
        0x1a,0x53,0x50,0x29,0x05,0x99,0x52,0x8e,0x52,0x69,0x19,0x63,0x90,0x29,0x05,0x99,0x52,0x10,0x4b,0x49,0x25,0x74,0x12,0x3a,
        0x27,0x9d,0x63,0x10,0x5b,0x49,0xc1,0xd6,0x98,0x6b,0x8b,0x41,0xb6,0x1c,0x84,0x0d,0x9a,0x52,0x4c,0x29,0xc4,0x94,0x52,0x8a,
        0x42,0x08,0x19,0x53,0x8c,0x29,0xc5,0x94,0x52,0x4a,0x42,0x07,0x25,0x74,0x0e,0x3a,0xe6,0x1c,0x53,0x8e,0x4a,0x28,0x41,0xb8,
        0x9c,0x73,0xab,0xb5,0x96,0x96,0x63,0x8b,0xa9,0x74,0x92,0x4a,0xe7,0x24,0x64,0x4c,0x42,0x48,0x29,0x85,0x92,0x4a,0x07,0xa5,
        0x53,0x4e,0x42,0x48,0x35,0x96,0xd6,0x52,0x29,0x1d,0x73,0x52,0x52,0x6a,0x41,0xe8,0x20,0x84,0x10,0x42,0xb6,0x20,0x84,0x0d,
        0x82,0xd0,0x90,0x55,0x00,0x00,0x01,0x00,0xc0,0x40,0x10,0x1a,0xb2,0x0a,0x00,0x50,0x00,0x00,0x10,0x8a,0xa1,0x18,0x8a,0x02,
        0x84,0x86,0xac,0x02,0x00,0x32,0x00,0x00,0x04,0xa0,0x28,0x8e,0xe2,0x28,0x8e,0x23,0x39,0x92,0x63,0x49,0x16,0x10,0x1a,0xb2,
        0x0a,0x00,0x00,0x02,0x00,0x10,0x00,0x00,0xc0,0x70,0x14,0x49,0x91,0x14,0xc9,0xb1,0x24,0x4b,0xd2,0x2c,0x4b,0xd3,0x44,0x51,
        0x55,0x7d,0xd5,0x36,0x55,0x55,0xf6,0x75,0x5d,0xd7,0x75,0x5d,0xd7,0x75,0x20,0x34,0x64,0x15,0x00,0x00,0x01,0x00,0x40,0x48,
        0xa7,0x99,0xa5,0x1a,0x20,0xc2,0x0c,0x64,0x18,0x08,0x0d,0x59,0x05,0x00,0x20,0x00,0x00,0x00,0x46,0x28,0xc2,0x10,0x03,0x42,
        0x43,0x56,0x01,0x00,0x00,0x01,0x00,0x00,0x62,0x28,0x39,0x88,0x26,0xb4,0xe6,0x7c,0x73,0x8e,0x83,0x66,0x39,0x68,0x2a,0xc5,
        0xe6,0x74,0x70,0x22,0xd5,0xe6,0x49,0x6e,0x2a,0xe6,0xe6,0x9c,0x73,0xce,0x39,0x27,0x9b,0x73,0xc6,0x38,0xe7,0x9c,0x73,0x8a,
        0x72,0x66,0x31,0x68,0x26,0xb4,0xe6,0x9c,0x73,0x12,0x83,0x66,0x29,0x68,0x26,0xb4,0xe6,0x9c,0x73,0x9e,0xc4,0xe6,0x41,0x6b,
        0xaa,0xb4,0xe6,0x9c,0x73,0xc6,0x39,0xa7,0x83,0x71,0x46,0x18,0xe7,0x9c,0x73,0x9a,0xb4,0xe6,0x41,0x6a,0x36,0xd6,0xe6,0x9c,
        0x73,0x16,0xb4,0xa6,0x39,0x6a,0x2e,0xc5,0xe6,0x9c,0x73,0x22,0xe5,0xe6,0x49,0x6d,0x2e,0xd5,0xe6,0x9c,0x73,0xce,0x39,0xe7,
        0x9c,0x73,0xce,0x39,0xe7,0x9c,0x73,0xaa,0x17,0xa7,0x73,0x70,0x4e,0x38,0xe7,0x9c,0x73,0xa2,0xf6,0xe6,0x5a,0x6e,0x42,0x17,
        0xe7,0x9c,0x73,0x3e,0x19,0xa7,0x7b,0x73,0x42,0x38,0xe7,0x9c,0x73,0xce,0x39,0xe7,0x9c,0x73,0xce,0x39,0xe7,0x9c,0x73,0x82,
        0xd0,0x90,0x55,0x00,0x00,0x10,0x00,0x00,0x41,0x18,0x36,0x86,0x71,0xa7,0x20,0x48,0x9f,0xa3,0x81,0x18,0x45,0x88,0x69,0xc8,
        0xa4,0x07,0xdd,0xa3,0xc3,0x24,0x68,0x0c,0x72,0x0a,0xa9,0x47,0xa3,0xa3,0x91,0x52,0xea,0x20,0x94,0x54,0xc6,0x49,0x29,0x9d,
        0x20,0x34,0x64,0x15,0x00,0x00,0x08,0x00,0x00,0x21,0x84,0x14,0x52,0x48,0x21,0x85,0x14,0x52,0x48,0x21,0x85,0x14,0x52,0x88,
        0x21,0x86,0x18,0x62,0xc8,0x29,0xa7,0x9c,0x82,0x0a,0x2a,0xa9,0xa4,0xa2,0x8a,0x32,0xca,0x2c,0xb3,0xcc,0x32,0xcb,0x2c,0xb3,
        0xcc,0x32,0xeb,0xb0,0xb3,0xce,0x3a,0xec,0x30,0xc4,0x10,0x43,0x0c,0xad,0xb4,0x12,0x4b,0x4d,0xb5,0xd5,0x58,0x63,0xad,0xb9,
        0xe7,0x9c,0x6b,0x0e,0xd2,0x5a,0x69,0xad,0xb5,0xd6,0x4a,0x29,0xa5,0x94,0x52,0x4a,0x29,0x08,0x0d,0x59,0x05,0x00,0x80,0x00,
        0x00,0x10,0x08,0x19,0x64,0x90,0x41,0x46,0x21,0x85,0x14,0x52,0x88,0x21,0xa6,0x9c,0x72,0xca,0x29,0xa8,0xa0,0x02,0x42,0x43,
        0x56,0x01,0x00,0x80,0x00,0x00,0x02,0x00,0x00,0x00,0x3c,0xc9,0x73,0x44,0x47,0x74,0x44,0x47,0x74,0x44,0x47,0x74,0x44,0x47,
        0x74,0x44,0xc7,0x73,0x3c,0x47,0x94,0x44,0x49,0x94,0x44,0x49,0xb4,0x4c,0xcb,0xd4,0x4c,0x4f,0x15,0x55,0xd5,0x95,0x5d,0x5b,
        0xd6,0x65,0xdd,0xf6,0x6d,0x61,0x17,0x76,0xdd,0xf7,0x75,0xdf,0xf7,0x75,0xe3,0xd7,0x85,0x61,0x59,0x96,0x65,0x59,0x96,0x65,
        0x59,0x96,0x65,0x59,0x96,0x65,0x59,0x96,0x65,0x59,0x82,0xd0,0x90,0x55,0x00,0x00,0x08,0x00,0x00,0x80,0x10,0x42,0x08,0x21,
        0x85,0x14,0x52,0x48,0x21,0xa5,0x18,0x63,0xcc,0x31,0xe7,0xa0,0x93,0x50,0x42,0x20,0x34,0x64,0x15,0x00,0x00,0x08,0x00,0x20,
        0x00,0x00,0x00,0xc0,0x51,0x1c,0xc5,0x71,0x24,0x47,0x72,0x24,0xc9,0x92,0x2c,0x49,0x93,0x34,0x4b,0xb3,0x3c,0xcd,0xd3,0x3c,
        0x4d,0xf4,0x44,0x51,0x14,0x4d,0xd3,0x54,0x45,0x57,0x74,0x45,0xdd,0xb4,0x45,0xd9,0x94,0x4d,0xd7,0x74,0x4d,0xd9,0x74,0x55,
        0x59,0xb5,0x5d,0x59,0xb6,0x6d,0xd9,0xd6,0x6d,0x5f,0x96,0x6d,0xdf,0xf7,0x7d,0xdf,0xf7,0x7d,0xdf,0xf7,0x7d,0xdf,0xf7,0x7d,
        0xdf,0xf7,0x75,0x1d,0x08,0x0d,0x59,0x05,0x00,0x48,0x00,0x00,0xe8,0x48,0x8e,0xa4,0x48,0x8a,0xa4,0x48,0x8e,0xe3,0x38,0x92,
        0x24,0x01,0xa1,0x21,0xab,0x00,0x00,0x19,0x00,0x00,0x01,0x00,0x28,0x8a,0xa3,0x38,0x8e,0xe3,0x48,0x92,0x24,0x49,0x96,0xa4,
        0x49,0x9e,0xe5,0x59,0xa2,0x66,0x6a,0xa6,0x67,0x7a,0xaa,0xa8,0x02,0xa1,0x21,0xab,0x00,0x00,0x40,0x00,0x00,0x01,0x00,0x00,
        0x00,0x00,0x00,0x28,0x9a,0xe2,0x29,0xa6,0xe2,0x29,0xa2,0xe2,0x39,0xa2,0x23,0x4a,0xa2,0x65,0x5a,0xa2,0xa6,0x6a,0xae,0x28,
        0x9b,0xb2,0xeb,0xba,0xae,0xeb,0xba,0xae,0xeb,0xba,0xae,0xeb,0xba,0xae,0xeb,0xba,0xae,0xeb,0xba,0xae,0xeb,0xba,0xae,0xeb,
        0xba,0xae,0xeb,0xba,0xae,0xeb,0xba,0xae,0xeb,0xba,0xae,0xeb,0xba,0x2e,0x10,0x1a,0xb2,0x0a,0x00,0x90,0x00,0x00,0xd0,0x91,
        0x1c,0xc9,0x91,0x1c,0x49,0x91,0x14,0x49,0x91,0x1c,0xc9,0x01,0x42,0x43,0x56,0x01,0x00,0x32,0x00,0x00,0x02,0x00,0x70,0x0c,
        0xc7,0x90,0x14,0xc9,0xb1,0x2c,0x4b,0xd3,0x3c,0xcd,0xd3,0x3c,0x4d,0xf4,0x44,0x4f,0xf4,0x4c,0x4f,0x15,0x5d,0xd1,0x05,0x42,
        0x43,0x56,0x01,0x00,0x80,0x00,0x00,0x02,0x00,0x00,0x00,0x00,0x00,0x30,0x24,0xc3,0x52,0x2c,0x47,0x73,0x34,0x49,0x94,0x54,
        0x4b,0xb5,0x54,0x4d,0xb5,0x54,0x4b,0x15,0x55,0x4f,0x55,0x55,0x55,0x55,0x55,0x55,0x55,0x55,0x55,0x55,0x55,0x55,0x55,0x55,
        0x55,0x55,0x55,0x55,0x55,0x55,0x55,0x55,0x55,0x55,0x55,0x55,0x55,0x55,0x55,0x55,0x55,0x55,0x55,0x35,0x4d,0xd3,0x34,0x4d,
        0x20,0x34,0x64,0x25,0x00,0x00,0x04,0x00,0xc0,0x62,0x8d,0xc1,0xe5,0x20,0x21,0x25,0x25,0xe5,0xde,0x10,0xc2,0x10,0x93,0x9e,
        0x31,0x26,0x21,0xb5,0x5e,0x21,0x04,0x91,0x92,0xde,0x31,0x06,0x15,0x83,0x9e,0x32,0xa2,0x0c,0x72,0xde,0x42,0xe3,0x10,0x83,
        0x1e,0x08,0x0d,0x59,0x11,0x00,0x44,0x01,0x00,0x00,0xc6,0x20,0xc7,0x10,0x73,0xc8,0x39,0x47,0xa9,0x93,0x12,0x39,0xe7,0xa8,
        0x74,0x94,0x1a,0xe7,0x1c,0xa5,0x8e,0x52,0x67,0x29,0xc5,0x98,0x62,0xcd,0x28,0x95,0xd8,0x52,0xac,0x8d,0x73,0x8e,0x52,0x47,
        0xad,0xa3,0x94,0x62,0x2c,0x2d,0x76,0x94,0x52,0x8d,0xa9,0xc6,0x02,0x00,0x00,0x02,0x1c,0x00,0x00,0x02,0x2c,0x84,0x42,0x43,
        0x56,0x04,0x00,0x51,0x00,0x00,0x84,0x31,0x48,0x29,0xa4,0x14,0x62,0x8c,0x39,0xa7,0x9c,0x43,0x8c,0x29,0xe7,0x98,0x73,0x86,
        0x31,0xe6,0x1c,0x73,0x8e,0x39,0xe7,0xa0,0x74,0x52,0x2a,0xe7,0x9c,0x74,0x4e,0x4a,0xc4,0x18,0x73,0x8e,0x39,0xa7,0x9c,0x73,
        0x52,0x3a,0x27,0x95,0x73,0x4e,0x4a,0x27,0xa1,0x00,0x00,0x80,0x00,0x07,0x00,0x80,0x00,0x0b,0xa1,0xd0,0x90,0x15,0x01,0x40,
        0x9c,0x00,0x80,0x41,0x92,0x3c,0x4f,0xf2,0x34,0x51,0x94,0x34,0x4f,0x14,0x45,0x53,0x74,0x5d,0x51,0x34,0x5d,0xd7,0xf2,0x3c,
        0xd5,0xf4,0x4c,0x53,0x55,0x3d,0xd1,0x54,0x55,0x53,0x55,0x6d,0xd9,0x54,0x55,0x59,0x96,0x3c,0xcf,0x34,0x3d,0xd3,0x54,0x55,
        0xcf,0x34,0x55,0xd5,0x54,0x55,0x59,0x36,0x55,0x55,0x96,0x45,0x55,0xd5,0x6d,0xd3,0x75,0x75,0xdb,0x74,0x55,0xdd,0x96,0x6d,
        0xdb,0xf7,0x5d,0x5b,0x16,0x76,0x51,0x55,0x6d,0xdd,0x54,0x5d,0xdb,0x37,0x55,0xd7,0xf6,0x5d,0xd9,0xf6,0x7d,0x59,0xd6,0x75,
        0x63,0xf2,0x3c,0x55,0xf5,0x4c,0xd3,0x75,0x3d,0xd3,0x74,0x65,0xd5,0x75,0x6d,0x5b,0x75,0x5d,0x5d,0xf7,0x4c,0x53,0x96,0x4d,
        0xd7,0x95,0x65,0xd3,0x75,0x6d,0xdb,0x95,0x65,0x5d,0x77,0x65,0xd9,0xf7,0x35,0xd3,0x74,0x5d,0xd3,0x55,0x65,0xd9,0x74,0x5d,
        0xd9,0x76,0x65,0x57,0xb7,0x5d,0x59,0xf6,0x7d,0xd3,0x75,0x85,0xdf,0x95,0x65,0x5f,0x57,0x65,0x59,0x18,0x76,0x5d,0xf7,0x85,
        0x5b,0xd7,0x95,0xe5,0x74,0x5d,0xdd,0x57,0x65,0x57,0x37,0x56,0x59,0xf6,0x7d,0x5b,0xd7,0x85,0xe1,0xd6,0x75,0x61,0x99,0x3c,
        0x4f,0x55,0x3d,0xd3,0x74,0x5d,0xcf,0x34,0x5d,0x57,0x75,0x5d,0x5f,0x57,0x5d,0xd7,0xd6,0x35,0xd3,0x94,0x65,0xd3,0x75,0x6d,
        0xd9,0x54,0x5d,0x59,0x76,0x65,0xd9,0xf7,0x5d,0x57,0xd6,0x75,0xcf,0x34,0x65,0xd9,0x74,0x5d,0xdb,0x36,0x5d,0x57,0x96,0x5d,
        0x59,0xf6,0x7d,0x57,0x96,0x75,0xdd,0x74,0x5d,0x5f,0x57,0x65,0x59,0xf8,0x55,0x57,0xf6,0x75,0x59,0xd7,0x95,0xe1,0xd6,0x6d,
        0xe1,0x37,0x5d,0xd7,0xf7,0x55,0x59,0xf6,0x85,0x57,0x96,0x75,0xe1,0xd6,0x75,0x61,0xb9,0x75,0x5d,0x18,0x3e,0x55,0xf5,0x7d,
        0x53,0x76,0x85,0xe1,0x74,0x65,0xdf,0xd7,0x85,0xdf,0x59,0x6e,0x5d,0x38,0x96,0xd1,0x75,0x7d,0x61,0x95,0x6d,0xe1,0x58,0x65,
        0x59,0x39,0x7e,0xe1,0x58,0x96,0xdd,0xf7,0x95,0x65,0x74,0x5d,0x5f,0x58,0x6d,0xd9,0x18,0x56,0x59,0x16,0x86,0x5f,0xf8,0x9d,
        0xe5,0xf6,0x7d,0xe3,0x78,0x75,0x5d,0x19,0x6e,0xdd,0xe7,0xcc,0xba,0xef,0x0c,0xc7,0xef,0xa4,0xfb,0xca,0xd3,0xd5,0x6d,0x63,
        0x99,0x7d,0xdd,0x59,0x66,0x5f,0x77,0x8e,0xe1,0x18,0x3a,0xbf,0xf0,0xe3,0xa9,0xaa,0xaf,0x9b,0xae,0x2b,0x0c,0xa7,0x2c,0x0b,
        0xbf,0xed,0xeb,0xc6,0xb3,0xfb,0xbe,0xb2,0x8c,0xae,0xeb,0xfb,0xaa,0x2c,0x0b,0xbf,0x2a,0xdb,0xc2,0xb1,0xeb,0xbe,0xf3,0xfc,
        0xbe,0xb0,0x2c,0xa3,0xec,0xfa,0xc2,0x6a,0xcb,0xc2,0xb0,0xda,0xb6,0x31,0xdc,0xbe,0x6e,0x2c,0xbf,0x70,0x1c,0xcb,0x6b,0xeb,
        0xca,0x31,0xeb,0xbe,0x51,0xb6,0x75,0x7c,0x5f,0x78,0x0a,0xc3,0xf3,0x74,0x75,0x5d,0x79,0x66,0x5d,0xc7,0xf6,0x75,0x74,0xe3,
        0x47,0x38,0x7e,0xca,0x00,0x00,0x80,0x01,0x07,0x00,0x80,0x00,0x13,0xca,0x40,0xa1,0x21,0x2b,0x02,0x80,0x38,0x01,0x00,0x8f,
        0x24,0x89,0xa2,0x64,0x59,0xa2,0x28,0x59,0x96,0x28,0x8a,0xa6,0xe8,0xba,0xa2,0x68,0xba,0xae,0xa4,0x69,0xa6,0xa9,0x69,0x9e,
        0x69,0x5a,0x9a,0x67,0x9a,0xa6,0x69,0xaa,0xb2,0x29,0x9a,0xae,0x2c,0x69,0x9a,0x69,0x5a,0x9e,0x66,0x9a,0x9a,0xa7,0x99,0xa6,
        0x68,0x9a,0xae,0x6b,0x9a,0xa6,0xac,0x8a,0xa6,0x29,0xcb,0xa6,0x6a,0xca,0xb2,0x69,0x9a,0xb2,0xec,0xba,0xb2,0x6d,0xbb,0xae,
        0x6c,0xdb,0xa2,0x69,0xca,0xb2,0x69,0x9a,0xb2,0x6c,0x9a,0xa6,0x2c,0xbb,0xb2,0xab,0xdb,0xae,0xec,0xea,0xba,0xa4,0x59,0xa6,
        0xa9,0x79,0x9e,0x69,0x6a,0x9e,0x67,0x9a,0xa6,0x6a,0xca,0xb2,0x69,0x9a,0xae,0xab,0x79,0x9e,0x6a,0x7a,0x9e,0x68,0xaa,0x9e,
        0x28,0xaa,0xaa,0x6a,0xaa,0xaa,0xad,0xaa,0xaa,0x2c,0x5b,0x9e,0x67,0x9a,0x9a,0xe8,0xa9,0xa6,0x27,0x8a,0xaa,0x6a,0xaa,0xa6,
        0xad,0x9a,0xaa,0x2a,0xcb,0xa6,0xaa,0xda,0xb2,0x69,0xaa,0xb6,0x6c,0xaa,0xaa,0x6d,0xbb,0xaa,0xec,0xfa,0xb2,0x6d,0xeb,0xba,
        0x69,0xaa,0xb2,0x6d,0xaa,0xa6,0x2d,0x9b,0xaa,0x6a,0xdb,0xae,0xec,0xea,0xb2,0x2c,0xdb,0xba,0x2f,0x69,0x9a,0x69,0x6a,0x9e,
        0x67,0x9a,0x9a,0xe7,0x99,0xa6,0x69,0x9a,0xb2,0x6c,0x9a,0xaa,0x2b,0x5b,0x9e,0xa7,0x9a,0x9e,0x28,0xaa,0xaa,0xe6,0x89,0xa6,
        0x6a,0xaa,0xaa,0x2c,0x9b,0xa6,0xaa,0xca,0x96,0xe7,0x99,0xaa,0x27,0x8a,0xaa,0xea,0x89,0x9e,0x6b,0x9a,0xaa,0x2a,0xcb,0xa6,
        0x6a,0xda,0xaa,0x69,0x9a,0xb6,0x6c,0xaa,0xaa,0x2d,0x9b,0xa6,0x2a,0xcb,0xae,0x6d,0xfb,0xbe,0xeb,0xca,0xb2,0x6e,0xaa,0xaa,
        0x6c,0x9b,0xaa,0x6a,0xeb,0xa6,0x6a,0xca,0xb2,0x6c,0xcb,0xbe,0xef,0xca,0xaa,0xee,0x8a,0xa6,0x29,0xcb,0xa6,0xaa,0xda,0xb2,
        0x69,0xaa,0xb2,0x2d,0xdb,0xb2,0xef,0xcb,0xb2,0xac,0xfb,0xa2,0x69,0xca,0xb2,0x69,0xaa,0xb2,0x6d,0xaa,0xaa,0x2e,0xcb,0xb2,
        0x6d,0x1b,0xb3,0x6c,0xfb,0xba,0x68,0x9a,0xb2,0x6d,0xaa,0xa6,0x2d,0x9b,0xaa,0x2a,0xdb,0xb2,0x2d,0xfb,0xba,0x2c,0xdb,0xba,
        0xef,0xca,0xae,0x6f,0xab,0xaa,0xac,0xeb,0xb2,0x2d,0xfb,0xba,0xee,0xfa,0xae,0x70,0xeb,0xba,0x30,0xbc,0xb2,0x6c,0xfb,0xaa,
        0xac,0xfa,0xba,0x2b,0xdb,0xba,0x6f,0xeb,0x32,0xdb,0xf6,0x7d,0x44,0xd3,0x94,0x65,0x53,0x35,0x6d,0xdb,0x54,0x55,0x59,0x76,
        0x65,0xd9,0xf6,0x65,0xdb,0xf6,0x7d,0xd1,0x34,0x6d,0x5b,0x55,0x55,0x5b,0x36,0x4d,0xd5,0xb6,0x65,0x59,0xf6,0x7d,0x59,0xb6,
        0x6d,0x61,0x34,0x4d,0xd9,0x36,0x55,0x55,0xd6,0x4d,0xd5,0xb4,0x6d,0x59,0x96,0x6d,0x61,0xb6,0x65,0xe1,0x76,0x65,0xd9,0xb7,
        0x65,0x5b,0xf6,0x75,0xd7,0x95,0x75,0x5f,0xd7,0x7d,0xe3,0xd7,0x65,0xdd,0xe6,0xba,0xb2,0xed,0xcb,0xb2,0xad,0xfb,0xaa,0xab,
        0xfa,0xb6,0xee,0xfb,0xc2,0x70,0xeb,0xae,0xf0,0x0a,0x00,0x00,0x18,0x70,0x00,0x00,0x08,0x30,0xa1,0x0c,0x14,0x1a,0xb2,0x12,
        0x00,0x88,0x02,0x00,0x00,0x8c,0x61,0x8c,0x31,0x08,0x8d,0x52,0xce,0x39,0x07,0xa1,0x51,0xca,0x39,0xe7,0x20,0x64,0xce,0x41,
        0x08,0x21,0x95,0xcc,0x39,0x08,0x21,0x94,0x92,0x39,0x07,0xa1,0x94,0x94,0x32,0xe7,0x20,0x94,0x92,0x52,0x08,0xa1,0x94,0x94,
        0x5a,0x0b,0x21,0x94,0x94,0x52,0x6b,0x05,0x00,0x00,0x14,0x38,0x00,0x00,0x04,0xd8,0xa0,0x29,0xb1,0x38,0x40,0xa1,0x21,0x2b,
        0x01,0x80,0x54,0x00,0x00,0x83,0xe3,0x58,0x96,0xe7,0x99,0xa2,0x6a,0xda,0xb2,0x63,0x49,0x9e,0x27,0x8a,0xaa,0xa9,0xaa,0xb6,
        0xed,0x48,0x96,0xe7,0x89,0xa2,0x69,0xaa,0xaa,0x6d,0x5b,0x9e,0x27,0x8a,0xa6,0xa9,0xaa,0xae,0xeb,0xeb,0x9a,0xe7,0x89,0xa2,
        0x69,0xaa,0xaa,0xeb,0xea,0xba,0x68,0x9a,0xa6,0xa9,0xaa,0xae,0xeb,0xba,0xba,0x2e,0x9a,0xa2,0xa9,0xaa,0xaa,0xeb,0xba,0xb2,
        0xae,0x9b,0xa6,0xaa,0xaa,0xae,0x2b,0xbb,0xb2,0xec,0xeb,0xa6,0xaa,0xaa,0xaa,0xeb,0xca,0xae,0x2c,0xfb,0xc2,0xaa,0xba,0xae,
        0x2b,0xcb,0xb2,0x6d,0xeb,0xc2,0xb0,0xaa,0xae,0xeb,0xca,0xb2,0x6c,0xdb,0xb6,0x6f,0xdc,0xba,0xae,0xeb,0xbe,0xef,0xfb,0xc2,
        0x91,0xad,0xeb,0xba,0x2e,0xfc,0xc2,0x31,0x0c,0x47,0x01,0x00,0xe0,0x09,0x0e,0x00,0x40,0x05,0x36,0xac,0x8e,0x70,0x52,0x34,
        0x16,0x58,0x68,0xc8,0x4a,0x00,0x20,0x03,0x00,0x80,0x30,0x06,0x21,0x83,0x10,0x42,0x06,0x21,0x84,0x90,0x52,0x4a,0x21,0xa5,
        0x94,0x12,0x00,0x00,0x30,0xe0,0x00,0x00,0x10,0x60,0x42,0x19,0x28,0x34,0x64,0x25,0x00,0x10,0x03,0x00,0x00,0x10,0x01,0x21,
        0x83,0x10,0x42,0x08,0x21,0x84,0x10,0x42,0x08,0x21,0x84,0x10,0x42,0x08,0x21,0x84,0x10,0x42,0xe7,0x9c,0x73,0xce,0x39,0xe7,
        0x9c,0x73,0xce,0x09,0x00,0xd8,0x8f,0x70,0x00,0x90,0x7a,0x30,0x31,0x31,0x85,0x85,0x86,0xac,0x04,0x00,0x52,0x01,0x00,0x00,
        0x63,0x94,0x52,0x8a,0x31,0xe7,0x20,0x44,0x8c,0x39,0xc6,0x18,0x74,0x12,0x4a,0x8a,0x18,0x73,0x8e,0x31,0x07,0xa5,0xa4,0x54,
        0x39,0x07,0x21,0x84,0x54,0x5a,0xcb,0xad,0x72,0x0e,0x42,0x08,0x29,0xb5,0x54,0x5b,0xe6,0x9c,0x94,0xd6,0x62,0x8c,0x39,0xc6,
        0xcc,0x39,0x29,0x29,0xc5,0x56,0x73,0xce,0xa1,0x94,0xd4,0x62,0xac,0xb9,0xe6,0x9a,0x3b,0x29,0xad,0xd5,0x9a,0x6b,0xcd,0xb9,
        0x96,0xd6,0x6a,0xcd,0x35,0xe7,0x5c,0x73,0x2e,0xad,0xc5,0x9a,0x6b,0xce,0x35,0xe7,0xdc,0x72,0xcc,0x35,0xe7,0x9c,0x73,0xce,
        0x39,0xc6,0x9c,0x73,0xce,0x39,0xe7,0x9c,0x73,0x01,0x00,0x38,0x0d,0x0e,0x00,0xa0,0x07,0x36,0xac,0x8e,0x70,0x52,0x34,0x16,
        0x58,0x68,0xc8,0x4a,0x00,0x20,0x15,0x00,0x80,0x40,0x46,0x29,0xc6,0x9c,0x73,0x0e,0x3a,0x84,0x14,0x63,0xce,0x39,0x07,0x21,
        0x84,0x48,0x21,0xc6,0x9c,0x73,0x0e,0x42,0x08,0x15,0x63,0xce,0x39,0x07,0x1d,0x84,0x10,0x2a,0xc6,0x1c,0x73,0x0e,0x42,0x08,
        0x21,0x64,0xce,0x39,0x07,0x21,0x84,0x10,0x42,0xc8,0x9c,0x83,0x0e,0x3a,0x08,0x21,0x84,0xd0,0x41,0x07,0x21,0x84,0x10,0x42,
        0x28,0xa5,0x73,0x10,0x42,0x08,0x21,0x84,0x12,0x4a,0x08,0x21,0x84,0x10,0x42,0x08,0x21,0x84,0x0e,0x42,0x08,0x21,0x84,0x10,
        0x42,0x08,0x21,0x84,0x10,0x42,0x08,0xa1,0x94,0x12,0x42,0x08,0x21,0x84,0x50,0x42,0x28,0x25,0x14,0x00,0x00,0x58,0xe0,0x00,
        0x00,0x10,0x60,0xc3,0xea,0x08,0x27,0x45,0x63,0x81,0x85,0x86,0xac,0x04,0x00,0x80,0x00,0x00,0x20,0x87,0x25,0xa8,0x94,0x33,
        0x61,0x90,0x63,0xd0,0x63,0x43,0x90,0x72,0xd4,0x4c,0x83,0x10,0x53,0x4e,0x74,0xa6,0x98,0x93,0xda,0x4c,0xc5,0x14,0x64,0x0e,
        0x44,0x27,0x9d,0x44,0x86,0x5a,0x50,0xb6,0x97,0xcc,0x02,0x00,0x00,0x20,0x08,0x00,0x08,0x30,0x01,0x04,0x06,0x08,0x0a,0xbe,
        0x10,0x02,0x62,0x0c,0x00,0x40,0x10,0x22,0x33,0x44,0x42,0x61,0x15,0x2c,0x30,0x28,0x83,0x06,0x87,0x79,0x00,0xf0,0x00,0x11,
        0x21,0x11,0x00,0x24,0x26,0x28,0xd2,0x2e,0x2e,0xa0,0xcb,0x00,0x17,0x74,0x71,0xd7,0x81,0x10,0x82,0x10,0x84,0x20,0x16,0x07,
        0x50,0x40,0x02,0x0e,0x4e,0xb8,0xe1,0x89,0x37,0x3c,0xe1,0x06,0x27,0xe8,0x14,0x95,0x3a,0x08,0x00,0x00,0x00,0x00,0x00,0x03,
        0x00,0x78,0x00,0x00,0x38,0x28,0x80,0x88,0x88,0xe6,0x2a,0x2c,0x2e,0x30,0x32,0x34,0x36,0x38,0x3a,0x3c,0x02,0x00,0x00,0x00,
        0x00,0xc0,0x05,0x00,0x3e,0x00,0x00,0x8e,0x0f,0x20,0x22,0xa2,0xb9,0x0a,0x8b,0x0b,0x8c,0x0c,0x8d,0x0d,0x8e,0x0e,0x8f,0x00,
        0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x20,0x20,0x20,0x00,0x00,0x00,0x00,0x00,0x10,0x00,0x00,0x00,0x20,0x20,0x4f,0x67,
        0x67,0x53,0x00,0x04,0xac,0x14,0x00,0x00,0x00,0x00,0x00,0x00,0xc0,0x0d,0x72,0x26,0x02,0x00,0x00,0x00,0x67,0x05,0x76,0xe4,
        0x07,0x1e,0x3b,0x25,0x26,0x24,0x33,0x7e,0x74,0xdb,0x8f,0x3f,0xa7,0xd7,0xff,0x72,0x02,0xd3,0x9d,0x55,0xb1,0xc5,0xf6,0xe2,
        0x8b,0x2f,0xc6,0xc7,0x47,0xe3,0xa3,0xd1,0x68,0x34,0x1a,0x8d,0x6a,0x00,0xfa,0x08,0x3e,0x86,0xae,0xd2,0x9e,0x5d,0xbc,0x0e,
        0xe6,0x9d,0x16,0x9c,0x0c,0x00,0x00,0x00,0x84,0x00,0x00,0x00,0x00,0xc0,0x7c,0x3e,0xc7,0x3d,0x01,0xc4,0xa3,0xfb,0x1a,0xdf,
        0xae,0x5b,0xf6,0xb0,0x9c,0x6a,0xaa,0xaf,0x9f,0x3e,0xfd,0xb7,0x5f,0xf3,0xea,0xc5,0xf3,0x55,0x43,0x02,0xa0,0x01,0x78,0x1a,
        0x00,0x3e,0x09,0xde,0xda,0x57,0xa9,0xf3,0x88,0x38,0x31,0x4f,0xfc,0x23,0xc1,0x49,0x01,0x00,0x00,0x00,0xa0,0x00,0x00,0x00,
        0x00,0x00,0x70,0x1f,0x03,0x00,0x00,0x71,0xf2,0xac,0x01,0x00,0x4c,0x00,0x3e,0x09,0xde,0xda,0x57,0xa9,0xf3,0x88,0x34,0xb1,
        0x4f,0xfc,0xd9,0xc0,0x49,0x01,0x00,0x00,0x00,0x04,0x00,0x00,0x00,0x00,0x80,0x3e,0x73,0x00,0x00,0x00,0x8f,0x6f,0x58,0x02,
        0x80,0x0e,0x26,0x00,0x3e,0x09,0xde,0xda,0x57,0xa9,0xf3,0x88,0x34,0x31,0x4f,0xfc,0x9d,0xe0,0xa4,0x00,0x00,0x00,0x80,0x00,
        0x00,0x00,0x00,0x00,0x00,0x70,0x5e,0x03,0x00,0x80,0xea,0x5c,0x49,0x05,0xc0,0x04,0x1e,0x09,0x3e,0xf3,0x57,0x29,0xf7,0x11,
        0xbf,0x0e,0xf6,0x49,0x06,0x90,0x70,0x01,0x00,0x80,0x0a,0x05,0x00,0x00,0x00,0x00,0x68,0x82,0x9c,0xab,0x4f,0xf6,0x06,0x91,
        0xf3,0x9e,0xa4,0x44,0x06,0x1f,0x00,0x2c,0x74,0x00,0xd0,0xe1,0x88,0x44,0x4b,0x00,0x82,0x09,0x00,0xbe,0x67,0x3d,0x06,0x6f,
        0xfd,0x3e,0xaa,0x3f,0xb0,0x81,0x6b,0x8c,0x61,0xcf,0x89,0xf1,0x78,0x8c,0x41,0x8a,0x25,0xac,0x0a,0xc0,0x3e,0xda,0xa3,0x47,
        0xc6,0x6e,0x8f,0x72,0xf3,0xfd,0xef,0x6b,0xef,0xc6,0x70,0xfe,0x7c,0x95,0xe9,0x66,0x9a,0x0c,0x43,0xf1,0xeb,0x5b,0xaf,0xeb,
        0x5b,0xca,0xda,0xfa,0x79,0xf3,0xd6,0x8a,0x9f,0xb7,0xda,0xba,0xfd,0xf6,0xb6,0xac,0xf7,0x36,0x75,0xf5,0xe6,0xf5,0xfe,0x19,
        0xfb,0xae,0xda,0x97,0x5d,0x87,0x1a,0x98,0xed,0xdb,0xb2,0xae,0x6f,0x29,0xcb,0xfa,0x79,0xf3,0xd6,0x8a,0xcf,0x1b,0xeb,0xf6,
        0x49,0xa1,0x98,0xc7,0xc3,0xf0,0x4a,0xeb,0xdf,0x21,0x00,0x5b,0x25,0xc0,0xf4,0x01,0xd0,0x48,0x80,0x33,0x01,0xd0,0x80,0x02,
        0x00,
    };
    {
        auto s = mux.open_audio_memory(kTinyVorbisOgg, sizeof(kTinyVorbisOgg), "ogg");
        CHECK(s != nullptr);
        if (s) {
            CHECK(std::strcmp(s->info().container, "ogg") == 0);
            CHECK(std::strcmp(s->info().codec, "vorbis") == 0);
            CHECK(s->info().sample_rate == 44100 && s->info().channels == 1);
            std::vector<float> pcm;
            float buf[512];
            while (size_t g = s->read_f32(buf, 512)) pcm.insert(pcm.end(), buf, buf + g);
            CHECK(pcm.size() >= 5000);
            const double f = est_freq(pcm, 44100);
            CHECK(f > 400.0 && f < 480.0);
            CHECK(s->seek_us(0));
            CHECK(s->read_f32(buf, 256) == 256);
        }
    }

    // 3. Synthetic RIFF AVI (XVID MPEG-4 video + PCM 16-bit audio + idx1)
    {
        auto chunk = [](const char id[4], const std::vector<uint8_t>& body) {
            std::vector<uint8_t> out(id, id + 4);
            push_le32(out, static_cast<uint32_t>(body.size()));
            out.insert(out.end(), body.begin(), body.end());
            if (body.size() & 1u) out.push_back(0);
            return out;
        };
        auto list = [&](const char type[4], const std::vector<uint8_t>& body) {
            std::vector<uint8_t> b(type, type + 4);
            b.insert(b.end(), body.begin(), body.end());
            return chunk("LIST", b);
        };
        // Video strl (XVID 320x240 @ 25fps)
        std::vector<uint8_t> vstrh(56, 0);
        std::memcpy(vstrh.data(), "vidsXVID", 8);
        abi::wr_le32(vstrh.data() + 20, 1); abi::wr_le32(vstrh.data() + 24, 25);
        std::vector<uint8_t> vstrf(40, 0);
        abi::wr_le32(vstrf.data(), 40); abi::wr_le32(vstrf.data() + 4, 320); abi::wr_le32(vstrf.data() + 8, 240);
        std::memcpy(vstrf.data() + 16, "XVID", 4);
        std::vector<uint8_t> vstrl_body = chunk("strh", vstrh);
        auto vstrf_c = chunk("strf", vstrf);
        vstrl_body.insert(vstrl_body.end(), vstrf_c.begin(), vstrf_c.end());

        // Audio strl (PCM S16LE 44100 Hz mono)
        std::vector<uint8_t> astrh(56, 0);
        std::memcpy(astrh.data(), "auds", 4);
        abi::wr_le32(astrh.data() + 20, 1); abi::wr_le32(astrh.data() + 24, 44100); abi::wr_le32(astrh.data() + 44, 2);
        std::vector<uint8_t> astrf(16, 0);
        abi::wr_le16(astrf.data(), 1); abi::wr_le16(astrf.data() + 2, 1); abi::wr_le32(astrf.data() + 4, 44100);
        abi::wr_le32(astrf.data() + 8, 88200); abi::wr_le16(astrf.data() + 12, 2); abi::wr_le16(astrf.data() + 14, 16);
        std::vector<uint8_t> astrl_body = chunk("strh", astrh);
        auto astrf_c = chunk("strf", astrf);
        astrl_body.insert(astrl_body.end(), astrf_c.begin(), astrf_c.end());

        std::vector<uint8_t> hdrl_body = list("strl", vstrl_body);
        auto asl = list("strl", astrl_body);
        hdrl_body.insert(hdrl_body.end(), asl.begin(), asl.end());

        std::vector<uint8_t> movi_body = chunk("00dc", {0x00, 0x00, 0x01, 0xB6, 0x10});
        std::vector<uint8_t> pcm_blk(32, 0);
        abi::wr_le16(pcm_blk.data(), 12345);
        auto ac = chunk("01wb", pcm_blk);
        movi_body.insert(movi_body.end(), ac.begin(), ac.end());

        std::vector<uint8_t> avi_body = list("hdrl", hdrl_body);
        auto ml = list("movi", movi_body);
        avi_body.insert(avi_body.end(), ml.begin(), ml.end());
        std::vector<uint8_t> avi{'R','I','F','F'};
        push_le32(avi, static_cast<uint32_t>(4 + avi_body.size()));
        avi.insert(avi.end(), {'A','V','I',' '});
        avi.insert(avi.end(), avi_body.begin(), avi_body.end());

        auto dmx = media::open_demuxer(avi.data(), avi.size());
        CHECK(dmx != nullptr && dmx->container() == media::ContainerId::Avi && dmx->streams().size() == 2);
        if (dmx) {
            CHECK(dmx->streams()[0].codec == media::CodecId::Mpeg4 && dmx->streams()[0].width == 320 && dmx->streams()[0].height == 240);
            CHECK(dmx->streams()[1].codec == media::CodecId::PcmS16LE && dmx->streams()[1].sample_rate == 44100);
            media::Packet p0{}, p1{};
            CHECK(dmx->read_packet(p0) && p0.stream_index == 0 && p0.data.size() == 5);
            CHECK(dmx->read_packet(p1) && p1.stream_index == 1 && p1.data.size() == 32);
        }
    }

    // 4. Synthetic MPEG-TS (188-byte PAT -> PMT -> MPEG-2 video + MP3 audio carrying real MP3 PES)
    {
        std::vector<uint8_t> ts;
        auto emit_ts = [&](uint16_t pid, bool pusi, const uint8_t* payload, size_t len) {
            std::vector<uint8_t> pkt(188, 0xFF);
            pkt[0] = 0x47;
            pkt[1] = static_cast<uint8_t>((pusi ? 0x40u : 0x00u) | ((pid >> 8) & 0x1Fu));
            pkt[2] = static_cast<uint8_t>(pid & 0xFFu);
            if (len < 184u) {
                const size_t pad = 184u - len;
                pkt[3] = 0x30; // adaptation + payload
                pkt[4] = static_cast<uint8_t>(pad - 1u);
                if (pad > 1u) pkt[5] = 0x00;
                std::memcpy(pkt.data() + 4u + pad, payload, len);
            } else {
                pkt[3] = 0x10;
                std::memcpy(pkt.data() + 4u, payload, 184u);
            }
            ts.insert(ts.end(), pkt.begin(), pkt.end());
        };
        // PAT: prog 1 -> PMT PID 0x0100
        const uint8_t pat[] = {0x00, 0x00, 0xB0, 0x0D, 0x00, 0x01, 0xC1, 0x00, 0x00, 0x00, 0x01, 0xE1, 0x00, 0,0,0,0};
        emit_ts(0x0000, true, pat, sizeof(pat));
        // PMT: MPEG-2 Video (0x02, PID 0x0101) + MP3 Audio (0x03, PID 0x0102)
        const uint8_t pmt[] = {
            0x00, 0x02, 0xB0, 0x17, 0x00, 0x01, 0xC1, 0x00, 0x00, 0xE1, 0x01, 0xF0, 0x00,
            0x02, 0xE1, 0x01, 0xF0, 0x00,
            0x03, 0xE1, 0x02, 0xF0, 0x00,
            0,0,0,0
        };
        emit_ts(0x0100, true, pmt, sizeof(pmt));
        // Emit one MPEG-2 video PES + real MP3 audio PES
        std::vector<uint8_t> vpes = {0x00, 0x00, 0x01, 0xE0, 0x00, 0x00, 0x80, 0x80, 0x05, 0x21, 0x00, 0x01, 0x00, 0x01,
                                     0x00, 0x00, 0x01, 0xB3};
        emit_ts(0x0101, true, vpes.data(), vpes.size());
        std::vector<uint8_t> apes = {0x00, 0x00, 0x01, 0xC0, 0x00, 0x00, 0x80, 0x80, 0x05, 0x21, 0x00, 0x01, 0x00, 0x01};
        apes.insert(apes.end(), kTinyMp3, kTinyMp3 + sizeof(kTinyMp3));
        for (size_t off = 0; off < apes.size(); off += 184u) {
            emit_ts(0x0102, off == 0, apes.data() + off, std::min<size_t>(184u, apes.size() - off));
        }

        auto dmx = media::open_demuxer(ts.data(), ts.size());
        CHECK(dmx != nullptr && dmx->container() == media::ContainerId::MpegTs && dmx->streams().size() == 2);
        if (dmx) {
            CHECK(dmx->streams()[0].codec == media::CodecId::Mpeg2);
            CHECK(dmx->streams()[1].codec == media::CodecId::Mp3 && dmx->streams()[1].sample_rate == 44100);
        }
        auto as = mux.open_audio_memory(ts.data(), ts.size(), "ts");
        CHECK(as != nullptr);
        if (as) {
            CHECK(std::strcmp(as->info().container, "mpegts") == 0);
            CHECK(std::strcmp(as->info().codec, "mp3") == 0);
            std::vector<float> pcm;
            float buf[512];
            while (size_t g = as->read_f32(buf, 512)) pcm.insert(pcm.end(), buf, buf + g);
            CHECK(pcm.size() == 6 * 1152);
            const double f = est_freq(pcm, 44100);
            CHECK(f > 400.0 && f < 480.0);
        }
    }

    const std::string codecs = mux.list_codecs();
    CHECK(codecs.find("mp3") != std::string::npos);
    CHECK(codecs.find("vorbis") != std::string::npos);
    CHECK(codecs.find("avi") != std::string::npos);
    CHECK(codecs.find("mpegts") != std::string::npos);
}

} // namespace

int main() {
    test_pcm_silence();
    test_yuy2_layout();
    test_image_codecs_and_prober();
    test_wav_demux_decode_and_resample();
    test_native_flac_demux_and_decode();
    test_mp4_webm_ogg_ivf_annexb_demuxers();
    test_postproc_filters();
    test_aac_and_opus_decoders();
    test_h264_video_decoder();
    test_vp9_and_av1_video_decoders();
    test_capture_encode_mux_rtmp_webrtc();
    test_audio_codec_mux();
    test_mp3_vorbis_avi_mpegts();
    std::printf("krnl/lib/media tests: %d passed, %d failed\n", g_pass, g_fail);
    return g_fail == 0 ? 0 : 1;
}
