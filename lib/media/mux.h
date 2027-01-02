// Standards-conformant real-time container muxers (FLV, WebM/Matroska, fragmented MP4)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "abi/endian.h"
#include "media/types.h"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <string>
#include <string_view>
#include <vector>

namespace media {

namespace mux_detail {

inline void push_u8(std::vector<uint8_t>& b, uint8_t v) { b.push_back(v); }

inline void push_be16(std::vector<uint8_t>& b, uint16_t v) {
    uint8_t t[2];
    abi::wr_be16(t, v);
    b.insert(b.end(), t, t + 2);
}

inline void push_be24(std::vector<uint8_t>& b, uint32_t v) {
    b.push_back(static_cast<uint8_t>((v >> 16) & 0xFFu));
    b.push_back(static_cast<uint8_t>((v >> 8) & 0xFFu));
    b.push_back(static_cast<uint8_t>(v & 0xFFu));
}

inline void push_be32(std::vector<uint8_t>& b, uint32_t v) {
    uint8_t t[4];
    abi::wr_be32(t, v);
    b.insert(b.end(), t, t + 4);
}

inline void push_be64(std::vector<uint8_t>& b, uint64_t v) {
    uint8_t t[8];
    abi::wr_be64(t, v);
    b.insert(b.end(), t, t + 8);
}

inline void push_f64_be(std::vector<uint8_t>& b, double v) {
    uint64_t u = 0;
    std::memcpy(&u, &v, sizeof(u));
    push_be64(b, u);
}

inline void push_fourcc(std::vector<uint8_t>& b, const char s[5]) {
    b.push_back(static_cast<uint8_t>(s[0]));
    b.push_back(static_cast<uint8_t>(s[1]));
    b.push_back(static_cast<uint8_t>(s[2]));
    b.push_back(static_cast<uint8_t>(s[3]));
}

inline void push_bytes(std::vector<uint8_t>& b, const uint8_t* p, size_t n) {
    if (p && n > 0) b.insert(b.end(), p, p + n);
}

inline void push_str(std::vector<uint8_t>& b, std::string_view s) {
    b.insert(b.end(), reinterpret_cast<const uint8_t*>(s.data()),
             reinterpret_cast<const uint8_t*>(s.data()) + s.size());
}

// AMF0 encoding helpers for FLV/RTMP script tags
inline void amf0_string(std::vector<uint8_t>& b, std::string_view s) {
    push_u8(b, 0x02);
    push_be16(b, static_cast<uint16_t>(std::min<size_t>(s.size(), 65535u)));
    push_str(b, s.substr(0, 65535u));
}

inline void amf0_prop_name(std::vector<uint8_t>& b, std::string_view s) {
    push_be16(b, static_cast<uint16_t>(std::min<size_t>(s.size(), 65535u)));
    push_str(b, s.substr(0, 65535u));
}

inline void amf0_number(std::vector<uint8_t>& b, double v) {
    push_u8(b, 0x00);
    push_f64_be(b, v);
}

inline void amf0_bool(std::vector<uint8_t>& b, bool v) {
    push_u8(b, 0x01);
    push_u8(b, v ? 1u : 0u);
}

inline void amf0_prop_number(std::vector<uint8_t>& b, std::string_view name, double v) {
    amf0_prop_name(b, name);
    amf0_number(b, v);
}

inline void amf0_prop_bool(std::vector<uint8_t>& b, std::string_view name, bool v) {
    amf0_prop_name(b, name);
    amf0_bool(b, v);
}

inline void amf0_prop_string(std::vector<uint8_t>& b, std::string_view name, std::string_view v) {
    amf0_prop_name(b, name);
    amf0_string(b, v);
}

// EBML variable-length integer & element helpers for WebM/Matroska
inline void ebml_push_id(std::vector<uint8_t>& b, uint32_t id) {
    if (id > 0xFFFFFFu) {
        push_be32(b, id);
    } else if (id > 0xFFFFu) {
        push_be24(b, id);
    } else if (id > 0xFFu) {
        push_be16(b, static_cast<uint16_t>(id));
    } else {
        push_u8(b, static_cast<uint8_t>(id));
    }
}

inline void ebml_push_vint(std::vector<uint8_t>& b, uint64_t val) {
    // Avoid all-ones reserved "unknown size" values at each width
    if (val < 0x7Fu) {
        push_u8(b, static_cast<uint8_t>(0x80u | val));
    } else if (val < 0x3FFFu) {
        push_be16(b, static_cast<uint16_t>(0x4000u | val));
    } else if (val < 0x1FFFFFu) {
        push_be24(b, static_cast<uint32_t>(0x200000u | val));
    } else if (val < 0x0FFFFFFFu) {
        push_be32(b, static_cast<uint32_t>(0x10000000u | val));
    } else {
        uint64_t v = (uint64_t(1) << 56) | (val & 0x00FFFFFFFFFFFFFFULL);
        push_be64(b, v);
    }
}

inline void ebml_push_vint8(std::vector<uint8_t>& b, uint64_t val) {
    uint64_t v = (uint64_t(1) << 56) | (val & 0x00FFFFFFFFFFFFFFULL);
    push_be64(b, v);
}

inline void ebml_push_unknown_size(std::vector<uint8_t>& b) {
    push_be64(b, 0x01FFFFFFFFFFFFFFULL);
}

inline void ebml_push_uint(std::vector<uint8_t>& b, uint32_t id, uint64_t val) {
    ebml_push_id(b, id);
    uint8_t tmp[8];
    int len = 0;
    uint64_t t = val;
    do {
        tmp[len++] = static_cast<uint8_t>(t & 0xFFu);
        t >>= 8;
    } while (t > 0 && len < 8);
    ebml_push_vint(b, static_cast<uint64_t>(len));
    for (int i = len - 1; i >= 0; --i) push_u8(b, tmp[i]);
}

inline void ebml_push_float64(std::vector<uint8_t>& b, uint32_t id, double val) {
    ebml_push_id(b, id);
    ebml_push_vint(b, 8);
    push_f64_be(b, val);
}

inline void ebml_push_str(std::vector<uint8_t>& b, uint32_t id, std::string_view s) {
    ebml_push_id(b, id);
    ebml_push_vint(b, s.size());
    push_str(b, s);
}

inline void ebml_push_bin(std::vector<uint8_t>& b, uint32_t id, const uint8_t* p, size_t n) {
    ebml_push_id(b, id);
    ebml_push_vint(b, n);
    push_bytes(b, p, n);
}

inline void ebml_push_master(std::vector<uint8_t>& b, uint32_t id, const std::vector<uint8_t>& body) {
    ebml_push_id(b, id);
    ebml_push_vint(b, body.size());
    push_bytes(b, body.data(), body.size());
}

// MP4 box helper: writes 4-byte size + 4-byte fourcc + body
inline void mp4_push_box(std::vector<uint8_t>& out, const char type[5], const std::vector<uint8_t>& body) {
    push_be32(out, static_cast<uint32_t>(8u + body.size()));
    push_fourcc(out, type);
    push_bytes(out, body.data(), body.size());
}

inline void mp4_push_fullbox(std::vector<uint8_t>& out, const char type[5],
                             uint8_t version, uint32_t flags, const std::vector<uint8_t>& body) {
    push_be32(out, static_cast<uint32_t>(12u + body.size()));
    push_fourcc(out, type);
    push_be32(out, (static_cast<uint32_t>(version) << 24) | (flags & 0xFFFFFFu));
    push_bytes(out, body.data(), body.size());
}

inline void mp4_push_unity_matrix(std::vector<uint8_t>& b) {
    push_be32(b, 0x00010000u); push_be32(b, 0); push_be32(b, 0);
    push_be32(b, 0);           push_be32(b, 0x00010000u); push_be32(b, 0);
    push_be32(b, 0);           push_be32(b, 0); push_be32(b, 0x40000000u);
}

// Convert Annex-B H.264 stream into 4-byte big-endian length-prefixed AVCC NALUs (skipping SPS/PPS if requested)
inline std::vector<uint8_t> annexb_to_avcc_nalus(const uint8_t* data, size_t len, bool skip_param_sets = false) {
    std::vector<uint8_t> out;
    if (!data || len < 4) return out;
    size_t i = 0;
    while (i + 3 <= len) {
        size_t sc = 0;
        if (data[i] == 0 && data[i + 1] == 0 && data[i + 2] == 1) sc = 3;
        else if (i + 4 <= len && data[i] == 0 && data[i + 1] == 0 && data[i + 2] == 0 && data[i + 3] == 1) sc = 4;
        if (sc > 0) {
            size_t start = i + sc;
            size_t j = start;
            while (j + 3 <= len) {
                if (data[j] == 0 && data[j + 1] == 0 &&
                    (data[j + 2] == 1 || (j + 3 < len && data[j + 2] == 0 && data[j + 3] == 1)))
                    break;
                ++j;
            }
            if (j > start) {
                uint8_t nt = data[start] & 0x1Fu;
                if (!skip_param_sets || (nt != 7 && nt != 8)) {
                    push_be32(out, static_cast<uint32_t>(j - start));
                    push_bytes(out, data + start, j - start);
                }
            }
            i = j;
        } else {
            ++i;
        }
    }
    return out;
}

} // namespace mux_detail

// ============================================================================
// 1. Adobe FLV v1 Muxer (file/stream muxing + RTMP/RTMPS tag payload builders)
// ============================================================================
struct FlvConfig {
    bool     has_video = true;
    bool     has_audio = true;
    uint32_t width = 640;
    uint32_t height = 360;
    double   fps = 30.0;
    double   video_bitrate_kbps = 1500.0;
    double   audio_bitrate_kbps = 128.0;
    uint32_t audio_sample_rate = 48000;
    uint32_t audio_channels = 2;
    double   duration_sec = 0.0;
};

class FlvMuxer {
public:
    static constexpr uint8_t kTagAudio  = 8;
    static constexpr uint8_t kTagVideo  = 9;
    static constexpr uint8_t kTagScript = 18;

    // Build AMF0 "onMetaData" payload (usable directly in FLV ScriptData tag or RTMP @setDataFrame)
    static std::vector<uint8_t> make_metadata_payload(const FlvConfig& cfg) {
        std::vector<uint8_t> p;
        p.reserve(256);
        mux_detail::amf0_string(p, "onMetaData");

        uint32_t prop_count = 2; // duration + encoder
        if (cfg.has_video) prop_count += 5;
        if (cfg.has_audio) prop_count += 5;

        mux_detail::push_u8(p, 0x08); // AMF0 ECMA Array
        mux_detail::push_be32(p, prop_count);
        mux_detail::amf0_prop_number(p, "duration", cfg.duration_sec);
        if (cfg.has_video) {
            mux_detail::amf0_prop_number(p, "width", static_cast<double>(cfg.width));
            mux_detail::amf0_prop_number(p, "height", static_cast<double>(cfg.height));
            mux_detail::amf0_prop_number(p, "framerate", cfg.fps);
            mux_detail::amf0_prop_number(p, "videodatarate", cfg.video_bitrate_kbps);
            mux_detail::amf0_prop_number(p, "videocodecid", 7.0); // AVC / H.264
        }
        if (cfg.has_audio) {
            mux_detail::amf0_prop_number(p, "audiodatarate", cfg.audio_bitrate_kbps);
            mux_detail::amf0_prop_number(p, "audiosamplerate", static_cast<double>(cfg.audio_sample_rate));
            mux_detail::amf0_prop_number(p, "audiosamplesize", 16.0);
            mux_detail::amf0_prop_bool(p, "stereo", cfg.audio_channels >= 2);
            mux_detail::amf0_prop_number(p, "audiocodecid", 10.0); // AAC
        }
        mux_detail::amf0_prop_string(p, "encoder", "brwsr/media");
        // AMF0 Object End Marker (0x00 0x00 0x09)
        mux_detail::push_u8(p, 0x00);
        mux_detail::push_u8(p, 0x00);
        mux_detail::push_u8(p, 0x09);
        return p;
    }

    // Build FLV/RTMP AVC sequence header payload (codecId=7, avcPacketType=0, avcC extradata)
    static std::vector<uint8_t> make_video_seq_header_payload(const uint8_t* avcc, size_t len) {
        std::vector<uint8_t> p;
        p.reserve(5 + len);
        mux_detail::push_u8(p, 0x17); // FrameType=1 (keyframe), CodecID=7 (AVC)
        mux_detail::push_u8(p, 0x00); // AVCPacketType=0 (AVC sequence header)
        mux_detail::push_be24(p, 0);  // CompositionTimeOffset=0
        mux_detail::push_bytes(p, avcc, len);
        return p;
    }

    // Build FLV/RTMP AVC NALU video tag payload (codecId=7, avcPacketType=1, AVCC length-prefixed NALUs)
    static std::vector<uint8_t> make_video_tag_payload(const uint8_t* avcc_nalus, size_t len,
                                                       bool keyframe, int32_t composition_time_ms = 0) {
        std::vector<uint8_t> p;
        p.reserve(5 + len);
        const uint8_t ft = keyframe ? 0x10u : 0x20u; // 1=keyframe, 2=inter
        mux_detail::push_u8(p, static_cast<uint8_t>(ft | 0x07u)); // CodecID=7 (AVC)
        mux_detail::push_u8(p, 0x01); // AVCPacketType=1 (AVC NALU)
        const uint32_t cts24 = static_cast<uint32_t>(composition_time_ms) & 0xFFFFFFu;
        mux_detail::push_be24(p, cts24);
        mux_detail::push_bytes(p, avcc_nalus, len);
        return p;
    }

    // Build FLV/RTMP AAC AudioSpecificConfig sequence header payload (soundFormat=10, aacPacketType=0)
    static std::vector<uint8_t> make_audio_seq_header_payload(const uint8_t* asc, size_t len) {
        std::vector<uint8_t> p;
        p.reserve(2 + len);
        // FLV spec §E.4.2.1: AAC always uses SoundFormat=10, SoundRate=3, SoundSize=1, SoundType=1 -> 0xAF
        mux_detail::push_u8(p, 0xAF);
        mux_detail::push_u8(p, 0x00); // AACPacketType=0 (AAC sequence header)
        mux_detail::push_bytes(p, asc, len);
        return p;
    }

    // Build FLV/RTMP raw AAC audio tag payload (soundFormat=10, aacPacketType=1)
    static std::vector<uint8_t> make_audio_tag_payload(const uint8_t* raw_aac, size_t len) {
        std::vector<uint8_t> p;
        p.reserve(2 + len);
        mux_detail::push_u8(p, 0xAF);
        mux_detail::push_u8(p, 0x01); // AACPacketType=1 (AAC raw)
        mux_detail::push_bytes(p, raw_aac, len);
        return p;
    }

    void reset() {
        buf_.clear();
        started_ = false;
    }

    void begin(const FlvConfig& cfg) {
        reset();
        cfg_ = cfg;
        // 9-byte FLV v1 Header + 4-byte PreviousTagSize0
        buf_.push_back('F');
        buf_.push_back('L');
        buf_.push_back('V');
        buf_.push_back(0x01); // Version 1
        uint8_t flags = 0;
        if (cfg.has_audio) flags |= 0x04u;
        if (cfg.has_video) flags |= 0x01u;
        buf_.push_back(flags);
        mux_detail::push_be32(buf_, 9u); // DataOffset
        mux_detail::push_be32(buf_, 0u); // PreviousTagSize0
        started_ = true;

        auto meta = make_metadata_payload(cfg);
        write_tag(kTagScript, meta.data(), meta.size(), 0);
    }

    void write_video_seq_header(const uint8_t* avcc, size_t len, uint32_t ts_ms = 0) {
        if (!started_ || !avcc || len == 0) return;
        auto p = make_video_seq_header_payload(avcc, len);
        write_tag(kTagVideo, p.data(), p.size(), ts_ms);
    }

    void write_audio_seq_header(const uint8_t* asc, size_t len, uint32_t ts_ms = 0) {
        if (!started_ || !asc || len == 0) return;
        auto p = make_audio_seq_header_payload(asc, len);
        write_tag(kTagAudio, p.data(), p.size(), ts_ms);
    }

    void write_video_frame(const uint8_t* avcc_nalus, size_t len, uint32_t dts_ms,
                           bool keyframe, int32_t composition_time_ms = 0) {
        if (!started_ || !avcc_nalus || len == 0) return;
        // If caller passed Annex-B by mistake, convert transparently to AVCC
        if (len >= 4 && avcc_nalus[0] == 0 && avcc_nalus[1] == 0 &&
            (avcc_nalus[2] == 1 || (avcc_nalus[2] == 0 && avcc_nalus[3] == 1))) {
            auto conv = mux_detail::annexb_to_avcc_nalus(avcc_nalus, len, true);
            if (conv.empty()) return;
            auto p = make_video_tag_payload(conv.data(), conv.size(), keyframe, composition_time_ms);
            write_tag(kTagVideo, p.data(), p.size(), dts_ms);
            return;
        }
        auto p = make_video_tag_payload(avcc_nalus, len, keyframe, composition_time_ms);
        write_tag(kTagVideo, p.data(), p.size(), dts_ms);
    }

    void write_audio_frame(const uint8_t* raw_aac, size_t len, uint32_t ts_ms) {
        if (!started_ || !raw_aac || len == 0) return;
        // Strip optional 7/9-byte ADTS header so FLV carries raw AAC access unit
        if (len > 7 && raw_aac[0] == 0xFF && (raw_aac[1] & 0xF0u) == 0xF0u) {
            const size_t hdr = (raw_aac[1] & 1u) ? 7u : 9u;
            if (len > hdr) { raw_aac += hdr; len -= hdr; }
        }
        auto p = make_audio_tag_payload(raw_aac, len);
        write_tag(kTagAudio, p.data(), p.size(), ts_ms);
    }

    void write_tag(uint8_t tag_type, const uint8_t* payload, size_t len, uint32_t ts_ms) {
        if (!started_ || len > 0xFFFFFFu) return;
        const uint32_t sz = static_cast<uint32_t>(len);
        mux_detail::push_u8(buf_, tag_type);
        mux_detail::push_be24(buf_, sz);
        mux_detail::push_be24(buf_, ts_ms & 0xFFFFFFu);
        mux_detail::push_u8(buf_, static_cast<uint8_t>((ts_ms >> 24) & 0xFFu)); // TimestampExtended
        mux_detail::push_be24(buf_, 0u); // StreamID = 0
        mux_detail::push_bytes(buf_, payload, len);
        mux_detail::push_be32(buf_, 11u + sz); // PreviousTagSize
    }

    const std::vector<uint8_t>& buffer() const { return buf_; }

    std::vector<uint8_t> take_buffer() {
        std::vector<uint8_t> out;
        out.swap(buf_);
        return out;
    }

private:
    FlvConfig cfg_{};
    std::vector<uint8_t> buf_;
    bool started_ = false;
};

// ============================================================================
// 2. WebM / Matroska (EBML) Muxer (W3C MediaRecorder & WebmDemuxer compatible)
// ============================================================================
struct WebmTrack {
    uint32_t track_number = 0; // 1-based
    MediaType type = MediaType::Unknown;
    CodecId codec = CodecId::Unknown;
    uint32_t width = 0;
    uint32_t height = 0;
    uint32_t sample_rate = 0;
    uint32_t channels = 0;
    uint32_t bits_per_sample = 16;
    std::vector<uint8_t> codec_private;
};

class WebmMuxer {
public:
    void reset() {
        tracks_.clear();
        buf_.clear();
        cluster_body_.clear();
        header_written_ = false;
        in_cluster_ = false;
        cluster_ts_ms_ = 0;
        seg_size_pos_ = 0;
        seg_body_start_ = 0;
        streamed_out_ = false;
    }

    uint32_t add_video_track(CodecId codec, uint32_t width, uint32_t height,
                             const std::vector<uint8_t>& codec_private = {}) {
        WebmTrack t;
        t.track_number = static_cast<uint32_t>(tracks_.size() + 1u);
        t.type = MediaType::Video;
        t.codec = codec;
        t.width = width;
        t.height = height;
        t.codec_private = codec_private;
        tracks_.push_back(std::move(t));
        return tracks_.back().track_number;
    }

    uint32_t add_audio_track(CodecId codec, uint32_t sample_rate, uint32_t channels,
                             const std::vector<uint8_t>& codec_private = {},
                             uint32_t bits_per_sample = 16) {
        WebmTrack t;
        t.track_number = static_cast<uint32_t>(tracks_.size() + 1u);
        t.type = MediaType::Audio;
        t.codec = codec;
        t.sample_rate = sample_rate;
        t.channels = channels;
        t.bits_per_sample = bits_per_sample;
        t.codec_private = codec_private;
        tracks_.push_back(std::move(t));
        return tracks_.back().track_number;
    }

    bool write_header(std::string_view doctype = "webm") {
        if (tracks_.empty() || header_written_) return false;
        buf_.clear();

        // 1. EBML Header (0x1A45DFA3)
        std::vector<uint8_t> ebml;
        mux_detail::ebml_push_uint(ebml, 0x4286, 1); // EBMLVersion
        mux_detail::ebml_push_uint(ebml, 0x42F7, 1); // EBMLReadVersion
        mux_detail::ebml_push_uint(ebml, 0x42F2, 4); // EBMLMaxIDLength
        mux_detail::ebml_push_uint(ebml, 0x42F3, 8); // EBMLMaxSizeLength
        mux_detail::ebml_push_str(ebml, 0x4282, doctype);
        mux_detail::ebml_push_uint(ebml, 0x4287, 4); // DocTypeVersion
        mux_detail::ebml_push_uint(ebml, 0x4285, 2); // DocTypeReadVersion
        mux_detail::ebml_push_master(buf_, 0x1A45DFA3u, ebml);

        // 2. Segment (0x18538067) with 8-byte unknown size (patched on finalize() if not streamed out)
        mux_detail::ebml_push_id(buf_, 0x18538067u);
        seg_size_pos_ = buf_.size();
        mux_detail::ebml_push_unknown_size(buf_);
        seg_body_start_ = buf_.size();

        // 3. Info (0x1549A966): TimecodeScale = 1,000,000 ns (1 ms)
        std::vector<uint8_t> info;
        mux_detail::ebml_push_uint(info, 0x2AD7B1u, 1000000ULL);
        mux_detail::ebml_push_str(info, 0x4D80u, "brwsr");
        mux_detail::ebml_push_str(info, 0x5741u, "brwsr/media");
        mux_detail::ebml_push_master(buf_, 0x1549A966u, info);

        // 4. Tracks (0x1654AE6B)
        std::vector<uint8_t> tracks_body;
        for (const auto& tr : tracks_) {
            std::vector<uint8_t> te;
            mux_detail::ebml_push_uint(te, 0xD7u, tr.track_number);
            mux_detail::ebml_push_uint(te, 0x73C5u, tr.track_number); // TrackUID
            mux_detail::ebml_push_uint(te, 0x83u, tr.type == MediaType::Video ? 1u : 2u);
            mux_detail::ebml_push_str(te, 0x86u, ebml_codec_id(tr.codec));
            if (!tr.codec_private.empty()) {
                mux_detail::ebml_push_bin(te, 0x63A2u, tr.codec_private.data(), tr.codec_private.size());
            }
            if (tr.codec == CodecId::Opus && tr.codec_private.size() >= 12) {
                const uint64_t skip = abi::rd_le16(tr.codec_private.data() + 10);
                mux_detail::ebml_push_uint(te, 0x56AAu, skip * 1000000000ULL / 48000); // CodecDelay
                mux_detail::ebml_push_uint(te, 0x56BBu, 80000000ULL);                  // SeekPreRoll
            }
            if (tr.type == MediaType::Video) {
                std::vector<uint8_t> vid;
                mux_detail::ebml_push_uint(vid, 0xB0u, tr.width);
                mux_detail::ebml_push_uint(vid, 0xBAu, tr.height);
                mux_detail::ebml_push_master(te, 0xE0u, vid);
            } else if (tr.type == MediaType::Audio) {
                std::vector<uint8_t> aud;
                mux_detail::ebml_push_float64(aud, 0xB5u, static_cast<double>(tr.sample_rate));
                mux_detail::ebml_push_uint(aud, 0x9Fu, tr.channels);
                mux_detail::ebml_push_uint(aud, 0x6264u, tr.bits_per_sample);
                mux_detail::ebml_push_master(te, 0xE1u, aud);
            }
            mux_detail::ebml_push_master(tracks_body, 0xAEu, te);
        }
        mux_detail::ebml_push_master(buf_, 0x1654AE6Bu, tracks_body);

        header_written_ = true;
        return true;
    }

    bool write_packet(uint32_t track_number, const uint8_t* data, size_t len,
                      int64_t pts_us, bool keyframe) {
        if (!header_written_ || !data || len == 0 || track_number == 0 || track_number > tracks_.size())
            return false;

        const bool is_video = tracks_[track_number - 1u].type == MediaType::Video;
        const int64_t ts_ms = std::max<int64_t>(0, pts_us / 1000LL);
        const int64_t rel = ts_ms - static_cast<int64_t>(cluster_ts_ms_);

        const bool need_new_cluster = !in_cluster_ ||
                                      (is_video && keyframe && !cluster_body_.empty()) ||
                                      rel < -32768 || rel > 32767;
        if (need_new_cluster) {
            flush_cluster();
            cluster_ts_ms_ = static_cast<uint64_t>(ts_ms);
            cluster_body_.clear();
            mux_detail::ebml_push_uint(cluster_body_, 0xE7u, cluster_ts_ms_); // Cluster Timecode
            in_cluster_ = true;
        }

        const int16_t rel_ts = static_cast<int16_t>(
            std::clamp<int64_t>(ts_ms - static_cast<int64_t>(cluster_ts_ms_), -32768, 32767));

        // Build SimpleBlock (0xA3): track_vint + rel_ts (be16) + flags + payload
        std::vector<uint8_t> blk;
        blk.reserve(4 + len);
        mux_detail::ebml_push_vint(blk, track_number);
        mux_detail::push_be16(blk, static_cast<uint16_t>(rel_ts));
        mux_detail::push_u8(blk, keyframe ? 0x80u : 0x00u);
        mux_detail::push_bytes(blk, data, len);
        mux_detail::ebml_push_bin(cluster_body_, 0xA3u, blk.data(), blk.size());
        return true;
    }

    bool write_packet(const Packet& pkt) {
        if (pkt.stream_index >= tracks_.size()) return false;
        const int64_t ts = (pkt.pts_us != kNoPts) ? pkt.pts_us : 0;
        return write_packet(tracks_[pkt.stream_index].track_number,
                            pkt.data.data(), pkt.data.size(), ts, pkt.keyframe);
    }

    void flush_cluster() {
        if (!in_cluster_ || cluster_body_.empty()) {
            in_cluster_ = false;
            cluster_body_.clear();
            return;
        }
        mux_detail::ebml_push_master(buf_, 0x1F43B675u, cluster_body_);
        cluster_body_.clear();
        in_cluster_ = false;
    }

    void finalize() {
        flush_cluster();
        if (header_written_ && !streamed_out_ && seg_body_start_ <= buf_.size() &&
            seg_size_pos_ + 8 <= buf_.size()) {
            const uint64_t seg_size = buf_.size() - seg_body_start_;
            const uint64_t encoded = (uint64_t(1) << 56) | (seg_size & 0x00FFFFFFFFFFFFFFULL);
            abi::wr_be64(buf_.data() + seg_size_pos_, encoded);
        }
    }

    const std::vector<uint8_t>& buffer() const { return buf_; }

    std::vector<uint8_t> take_buffer() {
        flush_cluster();
        streamed_out_ = true;
        std::vector<uint8_t> out;
        out.swap(buf_);
        return out;
    }

private:
    static std::string_view ebml_codec_id(CodecId c) {
        switch (c) {
        case CodecId::Vp8:   return "V_VP8";
        case CodecId::Vp9:   return "V_VP9";
        case CodecId::Av1:   return "V_AV1";
        case CodecId::H264:  return "V_MPEG4/ISO/AVC";
        case CodecId::Hevc:  return "V_MPEGH/ISO/HEVC";
        case CodecId::Mjpeg: return "V_MJPEG";
        case CodecId::Opus:  return "A_OPUS";
        case CodecId::Aac:   return "A_AAC";
        case CodecId::Vorbis:return "A_VORBIS";
        case CodecId::Flac:  return "A_FLAC";
        default:             return "V_VP8";
        }
    }

    std::vector<WebmTrack> tracks_;
    std::vector<uint8_t> buf_;
    std::vector<uint8_t> cluster_body_;
    bool header_written_ = false;
    bool in_cluster_ = false;
    uint64_t cluster_ts_ms_ = 0;
    size_t seg_size_pos_ = 0;
    size_t seg_body_start_ = 0;
    bool streamed_out_ = false;
};

// ============================================================================
// 3. Fragmented MP4 (fMP4 / ISO BMFF) Muxer (MSE SourceBuffer & Mp4Demuxer)
// ============================================================================
struct Mp4Track {
    uint32_t track_id = 0; // 1-based
    MediaType type = MediaType::Unknown;
    CodecId codec = CodecId::Unknown;
    uint32_t timescale = 90000;
    uint32_t default_sample_duration = 3000;
    uint32_t width = 0;
    uint32_t height = 0;
    uint32_t sample_rate = 0;
    uint32_t channels = 0;
    std::vector<uint8_t> extradata; // avcC for H.264, raw ASC for AAC, OpusHead for Opus
};

class Mp4Muxer {
public:
    void reset() {
        tracks_.clear();
        queued_.clear();
        next_dts_.clear();
        seq_num_ = 1;
    }

    uint32_t add_video_track(CodecId codec, uint32_t width, uint32_t height, uint32_t fps,
                             const std::vector<uint8_t>& extradata, uint32_t timescale = 90000) {
        Mp4Track t;
        t.track_id = static_cast<uint32_t>(tracks_.size() + 1u);
        t.type = MediaType::Video;
        t.codec = codec;
        t.timescale = timescale ? timescale : 90000u;
        t.default_sample_duration = fps ? (t.timescale / fps) : (t.timescale / 30u);
        t.width = width;
        t.height = height;
        t.extradata = extradata;
        tracks_.push_back(std::move(t));
        queued_.emplace_back();
        next_dts_.push_back(0);
        return tracks_.back().track_id;
    }

    uint32_t add_audio_track(CodecId codec, uint32_t sample_rate, uint32_t channels,
                             const std::vector<uint8_t>& extradata, uint32_t frame_samples = 1024) {
        Mp4Track t;
        t.track_id = static_cast<uint32_t>(tracks_.size() + 1u);
        t.type = MediaType::Audio;
        t.codec = codec;
        t.timescale = sample_rate ? sample_rate : 48000u;
        t.default_sample_duration = frame_samples ? frame_samples : 1024u;
        t.sample_rate = t.timescale;
        t.channels = channels ? channels : 2u;
        t.extradata = extradata;
        tracks_.push_back(std::move(t));
        queued_.emplace_back();
        next_dts_.push_back(0);
        return tracks_.back().track_id;
    }

    // Build fMP4 initialization segment: ftyp + moov (MSE SourceBuffer compatible)
    std::vector<uint8_t> build_init_segment() const {
        std::vector<uint8_t> out;
        if (tracks_.empty()) return out;

        // 1. ftyp box
        {
            std::vector<uint8_t> ftyp;
            mux_detail::push_fourcc(ftyp, "isom");
            mux_detail::push_be32(ftyp, 0x00000200u);
            mux_detail::push_fourcc(ftyp, "isom");
            mux_detail::push_fourcc(ftyp, "iso2");
            mux_detail::push_fourcc(ftyp, "avc1");
            mux_detail::push_fourcc(ftyp, "mp41");
            mux_detail::push_fourcc(ftyp, "dash");
            mux_detail::mp4_push_box(out, "ftyp", ftyp);
        }

        // 2. moov box
        std::vector<uint8_t> moov;
        // 2a. mvhd (version 0)
        {
            std::vector<uint8_t> mvhd;
            mux_detail::push_be32(mvhd, 0); // creation_time
            mux_detail::push_be32(mvhd, 0); // modification_time
            mux_detail::push_be32(mvhd, 1000u); // timescale = 1000
            mux_detail::push_be32(mvhd, 0); // duration = 0 (fragmented)
            mux_detail::push_be32(mvhd, 0x00010000u); // rate 1.0
            mux_detail::push_be16(mvhd, 0x0100u);     // volume 1.0
            mux_detail::push_be16(mvhd, 0);           // reserved
            mux_detail::push_be32(mvhd, 0);
            mux_detail::push_be32(mvhd, 0);
            mux_detail::mp4_push_unity_matrix(mvhd);
            for (int i = 0; i < 6; ++i) mux_detail::push_be32(mvhd, 0); // pre_defined
            mux_detail::push_be32(mvhd, static_cast<uint32_t>(tracks_.size() + 1u)); // next_track_ID
            mux_detail::mp4_push_fullbox(moov, "mvhd", 0, 0, mvhd);
        }

        // 2b. trak boxes
        for (const auto& tr : tracks_) {
            moov_append_trak(moov, tr);
        }

        // 2c. mvex box with trex per track
        {
            std::vector<uint8_t> mvex;
            for (const auto& tr : tracks_) {
                std::vector<uint8_t> trex;
                mux_detail::push_be32(trex, tr.track_id);
                mux_detail::push_be32(trex, 1u); // default_sample_description_index
                mux_detail::push_be32(trex, tr.default_sample_duration);
                mux_detail::push_be32(trex, 0u); // default_sample_size
                mux_detail::push_be32(trex, 0u); // default_sample_flags
                mux_detail::mp4_push_fullbox(mvex, "trex", 0, 0, trex);
            }
            mux_detail::mp4_push_box(moov, "mvex", mvex);
        }

        mux_detail::mp4_push_box(out, "moov", moov);
        return out;
    }

    void write_init_to(std::vector<uint8_t>& out) const {
        auto init = build_init_segment();
        mux_detail::push_bytes(out, init.data(), init.size());
    }

    bool add_sample(uint32_t track_id, const uint8_t* data, size_t len,
                    int64_t pts_us, int64_t dts_us, int64_t duration_us, bool keyframe) {
        if (track_id == 0 || track_id > tracks_.size() || !data || len == 0) return false;
        const size_t idx = track_id - 1u;
        const auto& tr = tracks_[idx];

        Sample s;
        if (tr.codec == CodecId::H264 && len >= 4 && data[0] == 0 && data[1] == 0 &&
            (data[2] == 1 || (data[2] == 0 && data[3] == 1))) {
            s.data = mux_detail::annexb_to_avcc_nalus(data, len, true);
        } else if (tr.codec == CodecId::Aac && len > 7 && data[0] == 0xFF && (data[1] & 0xF0u) == 0xF0u) {
            const size_t hdr = (data[1] & 1u) ? 7u : 9u;
            if (len > hdr) s.data.assign(data + hdr, data + len);
        } else {
            s.data.assign(data, data + len);
        }
        if (s.data.empty()) return false;

        const int64_t use_dts_us = (dts_us != kNoPts) ? dts_us : ((pts_us != kNoPts) ? pts_us : -1);
        const uint64_t dts_ticks = (use_dts_us >= 0)
            ? static_cast<uint64_t>(use_dts_us) * tr.timescale / 1000000ULL
            : next_dts_[idx];
        const int64_t use_pts_us = (pts_us != kNoPts) ? pts_us : use_dts_us;
        const int64_t pts_ticks = (use_pts_us >= 0)
            ? static_cast<int64_t>(static_cast<uint64_t>(use_pts_us) * tr.timescale / 1000000ULL)
            : static_cast<int64_t>(dts_ticks);

        s.dts = dts_ticks;
        s.cto = static_cast<int32_t>(pts_ticks - static_cast<int64_t>(dts_ticks));
        s.duration = (duration_us > 0)
            ? static_cast<uint32_t>(std::max<uint64_t>(1ULL, static_cast<uint64_t>(duration_us) * tr.timescale / 1000000ULL))
            : tr.default_sample_duration;
        s.keyframe = keyframe || (tr.type == MediaType::Audio);

        next_dts_[idx] = s.dts + s.duration;
        queued_[idx].push_back(std::move(s));
        return true;
    }

    bool add_packet(const Packet& pkt) {
        if (pkt.stream_index >= tracks_.size()) return false;
        return add_sample(tracks_[pkt.stream_index].track_id, pkt.data.data(), pkt.data.size(),
                          pkt.pts_us, pkt.dts_us, pkt.duration_us, pkt.keyframe);
    }

    bool has_queued_samples() const {
        for (const auto& q : queued_) if (!q.empty()) return true;
        return false;
    }

    // Flush queued samples into one fMP4 media segment (moof + mdat)
    std::vector<uint8_t> flush_fragment() {
        std::vector<uint8_t> out;
        if (!has_queued_samples()) return out;

        // Collect active tracks and compute mdat offsets per track
        struct ActiveTrack {
            size_t idx;
            size_t mdat_rel_off;
            bool has_cto;
        };
        std::vector<ActiveTrack> active;
        size_t mdat_payload_size = 0;
        for (size_t i = 0; i < tracks_.size(); ++i) {
            if (queued_[i].empty()) continue;
            bool has_cto = false;
            size_t track_bytes = 0;
            for (const auto& s : queued_[i]) {
                track_bytes += s.data.size();
                if (s.cto != 0) has_cto = true;
            }
            active.push_back(ActiveTrack{i, mdat_payload_size, has_cto});
            mdat_payload_size += track_bytes;
        }

        // Build moof twice? Better: record data_offset patch positions inside moof!
        std::vector<uint8_t> moof_body;
        // mfhd (version 0)
        {
            std::vector<uint8_t> mfhd;
            mux_detail::push_be32(mfhd, seq_num_++);
            mux_detail::mp4_push_fullbox(moof_body, "mfhd", 0, 0, mfhd);
        }

        struct PatchInfo { size_t pos_in_moof_body; size_t mdat_rel_off; };
        std::vector<PatchInfo> patches;

        for (const auto& act : active) {
            const auto& tr = tracks_[act.idx];
            const auto& samples = queued_[act.idx];

            std::vector<uint8_t> traf;
            // tfhd: flags = 0x020000 (default-base-is-moof)
            {
                std::vector<uint8_t> tfhd;
                mux_detail::push_be32(tfhd, tr.track_id);
                mux_detail::mp4_push_fullbox(traf, "tfhd", 0, 0x020000u, tfhd);
            }
            // tfdt (version 1: 64-bit baseMediaDecodeTime)
            {
                std::vector<uint8_t> tfdt;
                mux_detail::push_be64(tfdt, samples.front().dts);
                mux_detail::mp4_push_fullbox(traf, "tfdt", 1, 0, tfdt);
            }
            // trun: data_offset (0x001) | duration (0x100) | size (0x200) | flags (0x400) [| cto (0x800)]
            const uint32_t trun_flags = 0x000701u | (act.has_cto ? 0x000800u : 0u);
            const uint8_t trun_ver = act.has_cto ? 1u : 0u; // signed cto in v1
            std::vector<uint8_t> trun;
            mux_detail::push_be32(trun, static_cast<uint32_t>(samples.size()));
            const size_t data_off_in_trun = trun.size();
            mux_detail::push_be32(trun, 0); // patched once moof size is known
            for (const auto& s : samples) {
                mux_detail::push_be32(trun, s.duration);
                mux_detail::push_be32(trun, static_cast<uint32_t>(s.data.size()));
                // ISO 14496-12 §8.8.3.1 sample_flags:
                // sync/keyframe: sample_depends_on=2 (0x02000000), non_sync=0
                // inter/non-key: sample_depends_on=1 (0x01000000), non_sync=1 (0x00010000)
                const uint32_t sflags = s.keyframe ? 0x02000000u : 0x01010000u;
                mux_detail::push_be32(trun, sflags);
                if (act.has_cto) {
                    mux_detail::push_be32(trun, static_cast<uint32_t>(s.cto));
                }
            }
            const size_t traf_start_in_moof_body = moof_body.size();
            const size_t trun_start_in_traf = traf.size();
            mux_detail::mp4_push_fullbox(traf, "trun", trun_ver, trun_flags, trun);
            mux_detail::mp4_push_box(moof_body, "traf", traf);

            // Offset of data_offset field inside moof_body:
            // traf header (8) + trun_start_in_traf + trun fullbox header (12) + data_off_in_trun
            patches.push_back(PatchInfo{
                traf_start_in_moof_body + 8u + trun_start_in_traf + 12u + data_off_in_trun,
                act.mdat_rel_off
            });
        }

        const uint32_t moof_total_size = static_cast<uint32_t>(8u + moof_body.size());
        for (const auto& pt : patches) {
            // data_offset relative to start of moof = moof_total_size + 8 (mdat hdr) + mdat_rel_off
            const uint32_t off = moof_total_size + 8u + static_cast<uint32_t>(pt.mdat_rel_off);
            abi::wr_be32(moof_body.data() + pt.pos_in_moof_body, off);
        }

        out.reserve(moof_total_size + 8u + mdat_payload_size);
        mux_detail::mp4_push_box(out, "moof", moof_body);

        // mdat box
        mux_detail::push_be32(out, static_cast<uint32_t>(8u + mdat_payload_size));
        mux_detail::push_fourcc(out, "mdat");
        for (const auto& act : active) {
            for (const auto& s : queued_[act.idx]) {
                mux_detail::push_bytes(out, s.data.data(), s.data.size());
            }
            queued_[act.idx].clear();
        }
        return out;
    }

    bool flush_fragment_to(std::vector<uint8_t>& out) {
        auto frag = flush_fragment();
        if (frag.empty()) return false;
        mux_detail::push_bytes(out, frag.data(), frag.size());
        return true;
    }

private:
    struct Sample {
        std::vector<uint8_t> data;
        uint64_t dts = 0;
        int32_t  cto = 0;
        uint32_t duration = 0;
        bool     keyframe = false;
    };

    static void push_esds_box(std::vector<uint8_t>& out, uint32_t track_id,
                              const std::vector<uint8_t>& asc) {
        // ISO/IEC 14496-1 ES_Descriptor wrapping AudioSpecificConfig
        std::vector<uint8_t> dec_spec;
        if (!asc.empty()) {
            mux_detail::push_u8(dec_spec, 0x05); // DecoderSpecificInfoTag
            mux_detail::push_u8(dec_spec, static_cast<uint8_t>(std::min<size_t>(asc.size(), 127u)));
            mux_detail::push_bytes(dec_spec, asc.data(), std::min<size_t>(asc.size(), 127u));
        }

        std::vector<uint8_t> dec_cfg;
        mux_detail::push_u8(dec_cfg, 0x40); // objectTypeIndication = Audio ISO/IEC 14496-3 (AAC)
        mux_detail::push_u8(dec_cfg, 0x15); // streamType=5 (audio) << 2 | upstream=0 | reserved=1
        mux_detail::push_be24(dec_cfg, 0);  // bufferSizeDB
        mux_detail::push_be32(dec_cfg, 128000u); // maxBitrate
        mux_detail::push_be32(dec_cfg, 128000u); // avgBitrate
        mux_detail::push_bytes(dec_cfg, dec_spec.data(), dec_spec.size());

        std::vector<uint8_t> es_descr;
        mux_detail::push_be16(es_descr, static_cast<uint16_t>(track_id));
        mux_detail::push_u8(es_descr, 0x00); // flags
        mux_detail::push_u8(es_descr, 0x04); // DecoderConfigDescrTag
        mux_detail::push_u8(es_descr, static_cast<uint8_t>(dec_cfg.size()));
        mux_detail::push_bytes(es_descr, dec_cfg.data(), dec_cfg.size());
        // SLConfigDescriptor
        mux_detail::push_u8(es_descr, 0x06); // SLConfigDescrTag
        mux_detail::push_u8(es_descr, 0x01); // length 1
        mux_detail::push_u8(es_descr, 0x02); // predefined = MP4

        std::vector<uint8_t> body;
        mux_detail::push_u8(body, 0x03); // ES_DescrTag
        mux_detail::push_u8(body, static_cast<uint8_t>(es_descr.size()));
        mux_detail::push_bytes(body, es_descr.data(), es_descr.size());
        mux_detail::mp4_push_fullbox(out, "esds", 0, 0, body);
    }

    static void push_dops_box(std::vector<uint8_t>& out, const Mp4Track& tr) {
        // ISO/IEC 14496-12 OpusSpecificBox (dOps)
        std::vector<uint8_t> dops;
        if (tr.extradata.size() >= 19 && std::memcmp(tr.extradata.data(), "OpusHead", 8) == 0) {
            const uint8_t* h = tr.extradata.data();
            mux_detail::push_u8(dops, 0); // Version = 0
            mux_detail::push_u8(dops, h[9]); // OutputChannelCount
            mux_detail::push_be16(dops, abi::rd_le16(h + 10)); // PreSkip (BE in dOps!)
            mux_detail::push_be32(dops, abi::rd_le32(h + 12)); // InputSampleRate (BE)
            mux_detail::push_be16(dops, abi::rd_le16(h + 16)); // OutputGain (BE)
            mux_detail::push_u8(dops, h[18]); // ChannelMappingFamily
        } else {
            mux_detail::push_u8(dops, 0);
            mux_detail::push_u8(dops, static_cast<uint8_t>(tr.channels));
            mux_detail::push_be16(dops, 312u);
            mux_detail::push_be32(dops, tr.sample_rate);
            mux_detail::push_be16(dops, 0);
            mux_detail::push_u8(dops, 0);
        }
        mux_detail::mp4_push_box(out, "dOps", dops);
    }

    static void moov_append_trak(std::vector<uint8_t>& moov, const Mp4Track& tr) {
        std::vector<uint8_t> trak;

        // tkhd (version 0, flags=3: track_enabled | track_in_movie)
        {
            std::vector<uint8_t> tkhd;
            mux_detail::push_be32(tkhd, 0); // creation_time
            mux_detail::push_be32(tkhd, 0); // modification_time
            mux_detail::push_be32(tkhd, tr.track_id);
            mux_detail::push_be32(tkhd, 0); // reserved
            mux_detail::push_be32(tkhd, 0); // duration = 0
            mux_detail::push_be32(tkhd, 0);
            mux_detail::push_be32(tkhd, 0);
            mux_detail::push_be16(tkhd, 0); // layer
            mux_detail::push_be16(tkhd, tr.type == MediaType::Audio ? 1u : 0u); // alternate_group
            mux_detail::push_be16(tkhd, tr.type == MediaType::Audio ? 0x0100u : 0u); // volume
            mux_detail::push_be16(tkhd, 0); // reserved
            mux_detail::mp4_push_unity_matrix(tkhd);
            mux_detail::push_be32(tkhd, tr.type == MediaType::Video ? (tr.width << 16) : 0u);
            mux_detail::push_be32(tkhd, tr.type == MediaType::Video ? (tr.height << 16) : 0u);
            mux_detail::mp4_push_fullbox(trak, "tkhd", 0, 3u, tkhd);
        }

        // mdia
        std::vector<uint8_t> mdia;
        // mdhd (version 0)
        {
            std::vector<uint8_t> mdhd;
            mux_detail::push_be32(mdhd, 0); // creation_time
            mux_detail::push_be32(mdhd, 0); // modification_time
            mux_detail::push_be32(mdhd, tr.timescale);
            mux_detail::push_be32(mdhd, 0); // duration = 0
            mux_detail::push_be16(mdhd, 0x55C4u); // language = "und"
            mux_detail::push_be16(mdhd, 0); // pre_defined
            mux_detail::mp4_push_fullbox(mdia, "mdhd", 0, 0, mdhd);
        }
        // hdlr (version 0)
        {
            std::vector<uint8_t> hdlr;
            mux_detail::push_be32(hdlr, 0); // pre_defined
            mux_detail::push_fourcc(hdlr, tr.type == MediaType::Video ? "vide" : "soun");
            mux_detail::push_be32(hdlr, 0);
            mux_detail::push_be32(hdlr, 0);
            mux_detail::push_be32(hdlr, 0);
            const char* name = (tr.type == MediaType::Video) ? "VideoHandler" : "SoundHandler";
            mux_detail::push_str(hdlr, name);
            mux_detail::push_u8(hdlr, 0); // NUL terminator
            mux_detail::mp4_push_fullbox(mdia, "hdlr", 0, 0, hdlr);
        }
        // minf
        std::vector<uint8_t> minf;
        if (tr.type == MediaType::Video) {
            std::vector<uint8_t> vmhd(8, 0);
            mux_detail::mp4_push_fullbox(minf, "vmhd", 0, 1u, vmhd);
        } else {
            std::vector<uint8_t> smhd(4, 0);
            mux_detail::mp4_push_fullbox(minf, "smhd", 0, 0, smhd);
        }
        // dinf -> dref -> url
        {
            std::vector<uint8_t> url_body;
            std::vector<uint8_t> dref;
            mux_detail::push_be32(dref, 1u); // entry_count
            mux_detail::mp4_push_fullbox(dref, "url ", 0, 1u, url_body);
            std::vector<uint8_t> dinf;
            mux_detail::mp4_push_fullbox(dinf, "dref", 0, 0, dref);
            mux_detail::mp4_push_box(minf, "dinf", dinf);
        }
        // stbl
        {
            std::vector<uint8_t> stbl;
            // stsd
            std::vector<uint8_t> stsd;
            mux_detail::push_be32(stsd, 1u); // entry_count
            if (tr.type == MediaType::Video) {
                std::vector<uint8_t> entry;
                for (int i = 0; i < 6; ++i) mux_detail::push_u8(entry, 0); // reserved
                mux_detail::push_be16(entry, 1u); // data_reference_index
                for (int i = 0; i < 16; ++i) mux_detail::push_u8(entry, 0); // pre_defined + reserved
                mux_detail::push_be16(entry, static_cast<uint16_t>(tr.width));
                mux_detail::push_be16(entry, static_cast<uint16_t>(tr.height));
                mux_detail::push_be32(entry, 0x00480000u); // horizresolution 72 dpi
                mux_detail::push_be32(entry, 0x00480000u); // vertresolution 72 dpi
                mux_detail::push_be32(entry, 0u);          // reserved
                mux_detail::push_be16(entry, 1u);          // frame_count
                for (int i = 0; i < 32; ++i) mux_detail::push_u8(entry, 0); // compressorname
                mux_detail::push_be16(entry, 0x0018u);     // depth = 24
                mux_detail::push_be16(entry, 0xFFFFu);     // pre_defined = -1
                if (!tr.extradata.empty()) {
                    const char* cfg_box = (tr.codec == CodecId::Hevc) ? "hvcC"
                                        : (tr.codec == CodecId::Av1)  ? "av1C"
                                        : (tr.codec == CodecId::Vp9)  ? "vpcC"
                                        : "avcC";
                    mux_detail::mp4_push_box(entry, cfg_box, tr.extradata);
                }
                const char* sample_type = (tr.codec == CodecId::Hevc) ? "hvc1"
                                        : (tr.codec == CodecId::Av1)  ? "av01"
                                        : (tr.codec == CodecId::Vp9)  ? "vp09"
                                        : (tr.codec == CodecId::Mjpeg)? "mjpg"
                                        : "avc1";
                mux_detail::mp4_push_box(stsd, sample_type, entry);
            } else {
                std::vector<uint8_t> entry;
                for (int i = 0; i < 6; ++i) mux_detail::push_u8(entry, 0); // reserved
                mux_detail::push_be16(entry, 1u); // data_reference_index
                mux_detail::push_be32(entry, 0u); // reserved[0]
                mux_detail::push_be32(entry, 0u); // reserved[1]
                mux_detail::push_be16(entry, static_cast<uint16_t>(tr.channels));
                mux_detail::push_be16(entry, 16u); // sampleSize = 16
                mux_detail::push_be16(entry, 0u);  // pre_defined
                mux_detail::push_be16(entry, 0u);  // reserved
                mux_detail::push_be32(entry, tr.sample_rate << 16); // 16.16 fixed-point
                if (tr.codec == CodecId::Opus) {
                    push_dops_box(entry, tr);
                    mux_detail::mp4_push_box(stsd, "Opus", entry);
                } else {
                    push_esds_box(entry, tr.track_id, tr.extradata);
                    mux_detail::mp4_push_box(stsd, "mp4a", entry);
                }
            }
            mux_detail::mp4_push_fullbox(stbl, "stsd", 0, 0, stsd);

            // Empty required sample tables for fMP4
            std::vector<uint8_t> zero4(4, 0);
            std::vector<uint8_t> zero8(8, 0);
            mux_detail::mp4_push_fullbox(stbl, "stts", 0, 0, zero4);
            mux_detail::mp4_push_fullbox(stbl, "stsc", 0, 0, zero4);
            mux_detail::mp4_push_fullbox(stbl, "stsz", 0, 0, zero8);
            mux_detail::mp4_push_fullbox(stbl, "stco", 0, 0, zero4);
            mux_detail::mp4_push_box(minf, "stbl", stbl);
        }
        mux_detail::mp4_push_box(mdia, "minf", minf);
        mux_detail::mp4_push_box(trak, "mdia", mdia);
        mux_detail::mp4_push_box(moov, "trak", trak);
    }

    std::vector<Mp4Track> tracks_;
    std::vector<std::vector<Sample>> queued_;
    std::vector<uint64_t> next_dts_;
    uint32_t seq_num_ = 1;
};

} // namespace media
