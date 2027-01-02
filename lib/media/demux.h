// Generic shared container demuxers (WAV, MP4/fMP4, WebM/MKV, Ogg, IVF, FLAC, Annex-B, MJPEG)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "media/audio_opus_packet.h"
#include "media/image.h"
#include "media/types.h"

#include <algorithm>
#include <cstring>
#include <memory>
#include <unordered_map>
#include <vector>

namespace media {

inline ContainerId detect_container(const uint8_t* data, size_t len) {
    if (!data || len < 4) return ContainerId::Unknown;
    if (len >= 12 && std::memcmp(data, "RIFF", 4) == 0 && std::memcmp(data + 8, "WAVE", 4) == 0)
        return ContainerId::Wav;
    if (len >= 12 && std::memcmp(data, "RIFF", 4) == 0 && std::memcmp(data + 8, "AVI ", 4) == 0)
        return ContainerId::Avi;
    if (len >= 12 && std::memcmp(data, "FORM", 4) == 0 &&
        (std::memcmp(data + 8, "AIFF", 4) == 0 || std::memcmp(data + 8, "AIFC", 4) == 0))
        return ContainerId::Aiff;
    if (len >= 24 && std::memcmp(data, ".snd", 4) == 0)
        return ContainerId::Au;
    if (len >= 8 && (std::memcmp(data + 4, "ftyp", 4) == 0 ||
                     std::memcmp(data + 4, "moov", 4) == 0 ||
                     std::memcmp(data + 4, "moof", 4) == 0 ||
                     std::memcmp(data + 4, "styp", 4) == 0))
        return ContainerId::Mp4;
    if (len >= 4 && data[0] == 0x1A && data[1] == 0x45 && data[2] == 0xDF && data[3] == 0xA3)
        return ContainerId::Webm;
    if (len >= 4 && std::memcmp(data, "OggS", 4) == 0)
        return ContainerId::Ogg;
    if (len >= 32 && std::memcmp(data, "DKIF", 4) == 0)
        return ContainerId::Ivf;
    if (len >= 4 && std::memcmp(data, "fLaC", 4) == 0)
        return ContainerId::Flac;
    if (len >= 3 && data[0] == 0xFF && data[1] == 0xD8 && data[2] == 0xFF)
        return ContainerId::Mjpeg;
    if ((len >= 4 && data[0] == 0 && data[1] == 0 && data[2] == 0 && data[3] == 1) ||
        (len >= 3 && data[0] == 0 && data[1] == 0 && data[2] == 1))
        return ContainerId::AnnexB;
    if ((len >= 377 && data[0] == 0x47 && data[188] == 0x47 && data[376] == 0x47) ||
        (len >= 389 && data[4] == 0x47 && data[196] == 0x47 && data[388] == 0x47))
        return ContainerId::MpegTs;
    size_t off = 0;
    bool has_id3 = false;
    if (len >= 10 && std::memcmp(data, "ID3", 3) == 0 &&
        (data[6] & 0x80u) == 0 && (data[7] & 0x80u) == 0 &&
        (data[8] & 0x80u) == 0 && (data[9] & 0x80u) == 0) {
        has_id3 = true;
        off = 10u + ((static_cast<size_t>(data[6]) << 21) | (static_cast<size_t>(data[7]) << 14) |
                     (static_cast<size_t>(data[8]) << 7) | static_cast<size_t>(data[9])) +
              ((data[5] & 0x10u) ? 10u : 0u);
    }
    if (off + 4 <= len && std::memcmp(data + off, "fLaC", 4) == 0)
        return ContainerId::Flac;
    if (off + 7 <= len && data[off] == 0xFF && (data[off + 1] & 0xF6u) == 0xF0u) {
        const size_t min_hdr = (data[off + 1] & 1u) ? 7u : 9u;
        const size_t flen = ((static_cast<size_t>(data[off + 3] & 0x03u) << 11) |
                             (static_cast<size_t>(data[off + 4]) << 3) |
                             static_cast<size_t>((data[off + 5] >> 5) & 0x07u));
        const uint8_t sr_idx = (data[off + 2] >> 2) & 0x0Fu;
        if (flen >= min_hdr && sr_idx < 13 && flen <= len - off) return ContainerId::Adts;
    }
    if (has_id3) return ContainerId::Mp3;
    if (len >= 4 && data[0] == 0xFF && (data[1] & 0xE0u) == 0xE0u &&
        ((data[1] >> 3) & 3u) != 1u && ((data[1] >> 1) & 3u) == 1u &&
        ((data[2] >> 4) & 0x0Fu) != 0u && ((data[2] >> 4) & 0x0Fu) != 15u &&
        ((data[2] >> 2) & 3u) != 3u)
        return ContainerId::Mp3;
    return ContainerId::Unknown;
}

struct PacketTime {
    int64_t from_us = 0, to_us = 0;
};

class Demuxer {
public:
    virtual ~Demuxer() = default;

    virtual ContainerId container() const = 0;
    virtual bool open(const uint8_t* data, size_t size) = 0;
    virtual const std::vector<StreamInfo>& streams() const = 0;
    virtual int64_t duration_us() const = 0;
    virtual bool read_packet(Packet& out) = 0;
    virtual bool seek_us(int64_t pts_us) = 0;
    // For a file that grows: when the packets of a stream play that are there in whole, but were not in its first
    // `known_bytes`, in the order of time
    virtual std::vector<PacketTime> new_packet_times(uint32_t stream, size_t known_bytes) const {
        (void)stream, (void)known_bytes;
        return {};
    }

    int find_stream(MediaType type) const {
        const auto& ss = streams();
        for (size_t i = 0; i < ss.size(); ++i)
            if (ss[i].type == type) return static_cast<int>(i);
        return -1;
    }
};

// ============================================================================
// Indexed Packet Base Demuxer (shared by MP4, WebM, Ogg, FLAC, Annex-B, MJPEG)
// ============================================================================
class IndexedDemuxer : public Demuxer {
public:
    const std::vector<StreamInfo>& streams() const override { return streams_; }
    int64_t duration_us() const override { return duration_us_; }

    bool read_packet(Packet& out) override {
        if (cursor_ >= index_.size()) return false;
        const Entry& e = index_[cursor_++];
        if (e.offset > size_ || e.size > size_ - e.offset) return false;
        out.stream_index = e.stream_index;
        out.pts_us = e.pts_us;
        out.dts_us = e.dts_us;
        out.duration_us = e.duration_us;
        out.keyframe = e.keyframe;
        out.trim_us = e.trim_us;
        if (!e.inline_data.empty()) {
            out.data = e.inline_data;
        } else {
            out.data.assign(data_ + e.offset, data_ + e.offset + e.size);
        }
        return true;
    }

    bool seek_us(int64_t pts_us) override {
        if (index_.empty()) return false;
        if (pts_us <= 0) {
            cursor_ = 0;
            return true;
        }
        size_t best = 0;
        for (size_t i = 0; i < index_.size(); ++i) {
            if (index_[i].pts_us <= pts_us) {
                if (index_[i].keyframe || best == 0) best = i;
            } else {
                break;
            }
        }
        cursor_ = best;
        return true;
    }

    std::vector<PacketTime> new_packet_times(uint32_t stream, size_t known_bytes) const override {
        std::vector<const Entry*> all;
        for (const Entry& e : index_)
            if (e.stream_index == stream && e.pts_us != kNoPts && e.offset + e.size <= size_) all.push_back(&e);
        std::stable_sort(all.begin(), all.end(), [](const Entry* a, const Entry* b) { return a->pts_us < b->pts_us; });
        static constexpr int64_t kLongestUs = 1000000; // of a packet that does not say how long it is
        std::vector<PacketTime> out;
        int64_t last_us = 0;
        for (size_t i = 0; i < all.size(); ++i) {
            const int64_t to_next = i + 1 < all.size() ? all[i + 1]->pts_us - all[i]->pts_us : 0;
            const int64_t us = all[i]->duration_us > 0 ? all[i]->duration_us : to_next > 0 && to_next <= kLongestUs ? to_next : last_us;
            if (us > 0) last_us = us;
            if (std::max(all[i]->offset + all[i]->size, all[i]->end) > known_bytes) out.push_back({all[i]->pts_us, all[i]->pts_us + us - std::max<int64_t>(all[i]->trim_us, 0)});
        }
        return out;
    }

protected:
    struct Entry {
        uint32_t stream_index = 0;
        size_t   offset = 0;
        size_t   size = 0;
        size_t   end = 0; // in the file, of a packet that is in inline_data
        int64_t  pts_us = kNoPts;
        int64_t  dts_us = kNoPts;
        int64_t  duration_us = 0;
        bool     keyframe = false;
        int64_t  trim_us = 0;
        std::vector<uint8_t> inline_data; // used when packet spans non-contiguous pages (e.g. Ogg)
    };

    void reset_index(const uint8_t* data, size_t size) {
        data_ = data;
        size_ = size;
        streams_.clear();
        index_.clear();
        duration_us_ = 0;
        cursor_ = 0;
    }

    const uint8_t*          data_ = nullptr;
    size_t                  size_ = 0;
    std::vector<StreamInfo> streams_;
    std::vector<Entry>      index_;
    int64_t                 duration_us_ = 0;
    size_t                  cursor_ = 0;
};

// ============================================================================
// 1. WAV / RIFF Demuxer
// ============================================================================
class WavDemuxer final : public Demuxer {
public:
    ContainerId container() const override { return ContainerId::Wav; }

    bool open(const uint8_t* data, size_t size) override {
        data_ = data;
        size_ = size;
        streams_.clear();
        data_off_ = data_len_ = pos_ = 0;
        duration_us_ = 0;
        if (!data || size < 44 || std::memcmp(data, "RIFF", 4) != 0 ||
            std::memcmp(data + 8, "WAVE", 4) != 0)
            return false;

        StreamInfo st;
        st.index = 0;
        st.type = MediaType::Audio;
        bool have_fmt = false;
        size_t p = 12;
        while (p + 8 <= size) {
            uint32_t csz = abi::rd_le32(data + p + 4);
            size_t body = p + 8;
            if (body > size) break;
            size_t avail = std::min(static_cast<size_t>(csz), size - body);

            if (std::memcmp(data + p, "fmt ", 4) == 0 && avail >= 16) {
                uint16_t fmt_tag = abi::rd_le16(data + body);
                st.channels = abi::rd_le16(data + body + 2);
                st.sample_rate = abi::rd_le32(data + body + 4);
                st.block_align = abi::rd_le16(data + body + 12);
                st.bits_per_sample = abi::rd_le16(data + body + 14);
                if (fmt_tag == 0xFFFE && avail >= 40) {
                    fmt_tag = abi::rd_le16(data + body + 24); // SubFormat GUID first u16
                }
                if (fmt_tag == 1) { // PCM
                    if (st.bits_per_sample == 8) st.codec = CodecId::PcmU8;
                    else if (st.bits_per_sample == 16) st.codec = CodecId::PcmS16LE;
                    else if (st.bits_per_sample == 24) st.codec = CodecId::PcmS24LE;
                    else if (st.bits_per_sample == 32) st.codec = CodecId::PcmS32LE;
                } else if (fmt_tag == 3) { // IEEE float
                    if (st.bits_per_sample == 32) st.codec = CodecId::PcmF32LE;
                    else if (st.bits_per_sample == 64) st.codec = CodecId::PcmF64LE;
                } else if (fmt_tag == 6) {
                    st.codec = CodecId::PcmAlaw;
                    st.bits_per_sample = 8;
                } else if (fmt_tag == 7) {
                    st.codec = CodecId::PcmMulaw;
                    st.bits_per_sample = 8;
                } else if (fmt_tag == 0x0011) {
                    st.codec = CodecId::AdpcmImaWav;
                }
                have_fmt = (st.codec != CodecId::Unknown && st.channels > 0 && st.channels <= 32u &&
                            st.sample_rate > 0 && st.sample_rate <= 768000u);
            } else if (std::memcmp(data + p, "data", 4) == 0) {
                data_off_ = body;
                data_len_ = avail;
            }
            p = body + avail + (avail & 1u);
        }
        if (!have_fmt || data_len_ == 0) return false;

        const uint32_t min_align = st.channels * std::max<uint32_t>(1u, st.bits_per_sample / 8u);
        if (st.codec == CodecId::AdpcmImaWav) {
            if (st.channels > 2u || st.block_align <= 4u * st.channels) return false;
        } else if (st.block_align < min_align) {
            st.block_align = min_align;
        }
        st.time_base = {1, static_cast<int64_t>(st.sample_rate)};
        if (st.codec == CodecId::AdpcmImaWav && st.block_align > 4 * st.channels) {
            uint32_t blocks = static_cast<uint32_t>(data_len_ / st.block_align);
            uint32_t spb = 1u + ((st.block_align - 4u * st.channels) * 2u) / st.channels;
            duration_us_ = static_cast<int64_t>(blocks) * spb * 1000000LL / st.sample_rate;
        } else if (st.block_align > 0) {
            uint64_t total_frames = data_len_ / st.block_align;
            duration_us_ = static_cast<int64_t>(total_frames * 1000000ULL / st.sample_rate);
        }
        st.duration_us = duration_us_;
        streams_.push_back(std::move(st));
        return true;
    }

    const std::vector<StreamInfo>& streams() const override { return streams_; }
    int64_t duration_us() const override { return duration_us_; }

    bool read_packet(Packet& out) override {
        if (streams_.empty() || pos_ >= data_len_) return false;
        const auto& st = streams_[0];
        size_t chunk_bytes = 0;
        if (st.codec == CodecId::AdpcmImaWav) {
            chunk_bytes = st.block_align;
        } else {
            // ~20ms per packet aligned to frame boundary
            size_t frames = std::max<size_t>(256, st.sample_rate / 50u);
            chunk_bytes = frames * st.block_align;
        }
        chunk_bytes = std::min(chunk_bytes, data_len_ - pos_);
        if (chunk_bytes == 0) return false;

        int64_t cur_samples = 0;
        int64_t pkt_samples = 0;
        if (st.codec == CodecId::AdpcmImaWav && st.block_align > 4 * st.channels) {
            uint32_t spb = 1u + ((st.block_align - 4u * st.channels) * 2u) / st.channels;
            cur_samples = static_cast<int64_t>(pos_ / st.block_align) * spb;
            pkt_samples = spb;
        } else {
            cur_samples = static_cast<int64_t>(pos_ / st.block_align);
            pkt_samples = static_cast<int64_t>(chunk_bytes / st.block_align);
        }

        out.stream_index = 0;
        out.pts_us = cur_samples * 1000000LL / st.sample_rate;
        out.dts_us = out.pts_us;
        out.duration_us = pkt_samples * 1000000LL / st.sample_rate;
        out.keyframe = true;
        out.data.assign(data_ + data_off_ + pos_, data_ + data_off_ + pos_ + chunk_bytes);
        pos_ += chunk_bytes;
        return true;
    }

    bool seek_us(int64_t pts_us) override {
        if (streams_.empty()) return false;
        const auto& st = streams_[0];
        if (pts_us <= 0) { pos_ = 0; return true; }
        const uint64_t secs = static_cast<uint64_t>(pts_us) / 1000000ULL;
        const uint64_t rem = static_cast<uint64_t>(pts_us) % 1000000ULL;
        const uint64_t target_samples = secs * st.sample_rate + (rem * st.sample_rate) / 1000000ULL;
        if (st.codec == CodecId::AdpcmImaWav && st.block_align > 4 * st.channels) {
            uint32_t spb = 1u + ((st.block_align - 4u * st.channels) * 2u) / st.channels;
            uint64_t bytes = (target_samples / spb) * st.block_align;
            pos_ = (bytes >= data_len_) ? data_len_ : static_cast<size_t>(bytes);
        } else {
            uint64_t bytes = target_samples * st.block_align;
            pos_ = (bytes >= data_len_) ? data_len_ : static_cast<size_t>(bytes);
        }
        return true;
    }

    std::vector<PacketTime> new_packet_times(uint32_t stream, size_t known_bytes) const override {
        if (streams_.empty() || stream || !streams_[0].block_align || !streams_[0].sample_rate) return {};
        const StreamInfo& st = streams_[0];
        const bool adpcm = st.codec == CodecId::AdpcmImaWav && st.block_align > 4 * st.channels;
        const int64_t spb = adpcm ? 1 + ((st.block_align - 4u * st.channels) * 2u) / st.channels : 1;
        const auto at = [&](size_t bytes) { return static_cast<int64_t>(bytes / st.block_align) * spb * 1000000 / st.sample_rate; };
        const size_t known = known_bytes > data_off_ ? std::min(known_bytes - data_off_, data_len_) : 0;
        if (at(known) >= at(data_len_)) return {};
        return {{at(known), at(data_len_)}};
    }

private:
    const uint8_t*          data_ = nullptr;
    size_t                  size_ = 0;
    size_t                  data_off_ = 0;
    size_t                  data_len_ = 0;
    size_t                  pos_ = 0;
    int64_t                 duration_us_ = 0;
    std::vector<StreamInfo> streams_;
};

// ============================================================================
// 2. ISO BMFF / MP4 / fMP4 Demuxer
// ============================================================================
class Mp4Demuxer final : public IndexedDemuxer {
public:
    ContainerId container() const override { return ContainerId::Mp4; }

    bool open(const uint8_t* data, size_t size) override {
        reset_index(data, size);
        if (!data || size < 8) return false;

        std::vector<TrackData> tracks;
        std::unordered_map<uint32_t, uint32_t> default_sample_dur;
        std::unordered_map<uint32_t, uint32_t> default_sample_sz;
        uint32_t movie_timescale = 1000;
        uint64_t movie_duration = 0;

        auto read_box = [&](size_t pos, size_t limit, uint32_t& type, size_t& body, size_t& end) -> bool {
            if (pos + 8 > limit) return false;
            uint64_t sz = abi::rd_be32(data + pos);
            type = abi::rd_be32(data + pos + 4);
            size_t hdr = 8;
            if (sz == 1) {
                if (pos + 16 > limit) return false;
                sz = abi::rd_be64(data + pos + 8);
                hdr = 16;
            } else if (sz == 0) {
                sz = limit - pos;
            }
            if (sz < hdr || sz > limit - pos) return false;
            body = pos + hdr;
            end = pos + static_cast<size_t>(sz);
            return true;
        };

        auto fourcc = [](const char s[5]) -> uint32_t {
            return (static_cast<uint32_t>(static_cast<uint8_t>(s[0])) << 24) |
                   (static_cast<uint32_t>(static_cast<uint8_t>(s[1])) << 16) |
                   (static_cast<uint32_t>(static_cast<uint8_t>(s[2])) << 8) |
                   static_cast<uint32_t>(static_cast<uint8_t>(s[3]));
        };

        auto parse_stsd = [&](size_t b, size_t e, TrackData& td) {
            if (b + 8 > e) return;
            uint32_t entry_count = abi::rd_be32(data + b + 4);
            size_t p = b + 8;
            if (entry_count == 0 || p + 8 > e) return;
            uint32_t etype = 0;
            size_t eb = 0, ee = 0;
            if (!read_box(p, e, etype, eb, ee)) return;

            if (etype == fourcc("avc1") || etype == fourcc("avc3")) td.info.codec = CodecId::H264;
            else if (etype == fourcc("hvc1") || etype == fourcc("hev1")) td.info.codec = CodecId::Hevc;
            else if (etype == fourcc("av01")) td.info.codec = CodecId::Av1;
            else if (etype == fourcc("vp08")) td.info.codec = CodecId::Vp8;
            else if (etype == fourcc("vp09")) td.info.codec = CodecId::Vp9;
            else if (etype == fourcc("mp4v")) td.info.codec = CodecId::Mpeg4;
            else if (etype == fourcc("mp2v") || etype == fourcc("m2v1") || etype == fourcc("mpeg") || etype == fourcc("hdv2")) td.info.codec = CodecId::Mpeg2;
            else if (etype == fourcc("vc-1")) td.info.codec = CodecId::Vc1;
            else if (etype == fourcc("mp4a")) td.info.codec = CodecId::Aac;
            else if (etype == fourcc(".mp3")) td.info.codec = CodecId::Mp3;
            else if (etype == fourcc("Opus")) td.info.codec = CodecId::Opus;
            else if (etype == fourcc("fLaC")) td.info.codec = CodecId::Flac;
            else if (etype == fourcc("sowt")) td.info.codec = CodecId::PcmS16LE;
            else if (etype == fourcc("twos")) td.info.codec = CodecId::PcmS16BE;
            else if (etype == fourcc("in24")) { td.info.codec = CodecId::PcmS24BE; td.info.bits_per_sample = 24; }
            else if (etype == fourcc("in32")) { td.info.codec = CodecId::PcmS32BE; td.info.bits_per_sample = 32; }
            else if (etype == fourcc("fl32")) { td.info.codec = CodecId::PcmF32BE; td.info.bits_per_sample = 32; }
            else if (etype == fourcc("fl64")) { td.info.codec = CodecId::PcmF64BE; td.info.bits_per_sample = 64; }
            else if (etype == fourcc("ulaw")) { td.info.codec = CodecId::PcmMulaw; td.info.bits_per_sample = 8; }
            else if (etype == fourcc("alaw")) { td.info.codec = CodecId::PcmAlaw; td.info.bits_per_sample = 8; }
            else if (etype == fourcc("raw ")) { td.info.codec = CodecId::PcmU8; td.info.bits_per_sample = 8; }
            else if (etype == fourcc("mjpg") || etype == fourcc("jpeg")) td.info.codec = CodecId::Mjpeg;

            if (td.info.type == MediaType::Video && eb + 78 <= ee) {
                td.info.width = abi::rd_be16(data + eb + 24);
                td.info.height = abi::rd_be16(data + eb + 26);
                size_t cp = eb + 78;
                while (cp + 8 <= ee) {
                    uint32_t ct = 0; size_t cb = 0, ce = 0;
                    if (!read_box(cp, ee, ct, cb, ce)) break;
                    if (ct == fourcc("avcC") || ct == fourcc("hvcC") || ct == fourcc("av1C") || ct == fourcc("vpcC")) {
                        td.info.extradata.assign(data + cb, data + ce);
                    }
                    cp = ce;
                }
            } else if (td.info.type == MediaType::Audio && eb + 28 <= ee) {
                uint16_t audio_ver = abi::rd_be16(data + eb + 8);
                td.info.channels = abi::rd_be16(data + eb + 16);
                if (td.info.bits_per_sample == 0) td.info.bits_per_sample = abi::rd_be16(data + eb + 18);
                td.info.sample_rate = abi::rd_be32(data + eb + 24) >> 16;
                if (etype == fourcc("sowt")) {
                    if (td.info.bits_per_sample == 8) td.info.codec = CodecId::PcmS8;
                    else if (td.info.bits_per_sample == 24) td.info.codec = CodecId::PcmS24LE;
                    else if (td.info.bits_per_sample == 32) td.info.codec = CodecId::PcmS32LE;
                    else { td.info.codec = CodecId::PcmS16LE; td.info.bits_per_sample = 16; }
                } else if (etype == fourcc("twos")) {
                    if (td.info.bits_per_sample == 8) td.info.codec = CodecId::PcmS8;
                    else if (td.info.bits_per_sample == 24) td.info.codec = CodecId::PcmS24BE;
                    else if (td.info.bits_per_sample == 32) td.info.codec = CodecId::PcmS32BE;
                    else { td.info.codec = CodecId::PcmS16BE; td.info.bits_per_sample = 16; }
                }
                size_t cp = eb + 28;
                if (audio_ver == 1 && eb + 44 <= ee) cp = eb + 44;
                else if (audio_ver == 2 && eb + 64 <= ee) cp = eb + 64;
                while (cp + 8 <= ee) {
                    uint32_t ct = 0; size_t cb = 0, ce = 0;
                    if (!read_box(cp, ee, ct, cb, ce)) break;
                    if (ct == fourcc("esds")) {
                        // Unwrap FullBox (version + flags) -> MPEG-4 descriptors:
                        // 0x03 ES_Descriptor -> 0x04 DecoderConfigDescriptor -> 0x05 DecoderSpecificInfo
                        auto read_mp4_desc = [&](size_t& pos, size_t limit, uint8_t& tag,
                                                 size_t& dbody, size_t& dend) -> bool {
                            if (pos >= limit) return false;
                            tag = data[pos++];
                            uint32_t dlen = 0;
                            int nb = 0;
                            while (pos < limit && nb < 4) {
                                uint8_t b = data[pos++];
                                dlen = (dlen << 7) | (b & 0x7Fu);
                                ++nb;
                                if ((b & 0x80u) == 0) break;
                            }
                            if (nb == 0) return false;
                            dbody = pos;
                            dend = (dlen <= limit - pos) ? (pos + dlen) : limit;
                            pos = dend;
                            return true;
                        };
                        auto parse_dcd = [&](size_t b4, size_t e4) -> bool {
                            if (b4 + 13 > e4) return false;
                            const uint8_t oti = data[b4];
                            if (oti == 0x69u || oti == 0x6Bu) td.info.codec = CodecId::Mp3;
                            else if (oti == 0xDDu) td.info.codec = CodecId::Vorbis;
                            size_t q = b4 + 13;
                            while (q < e4) {
                                uint8_t t5 = 0; size_t b5 = 0, e5 = 0;
                                if (!read_mp4_desc(q, e4, t5, b5, e5)) break;
                                if (t5 == 0x05u && e5 > b5) {
                                    td.info.extradata.assign(data + b5, data + e5);
                                    return true;
                                }
                            }
                            return false;
                        };
                        bool extracted = false;
                        if (cb + 4 < ce) {
                            size_t dp = cb + 4; // skip 4-byte FullBox version + flags
                            while (dp < ce && !extracted) {
                                uint8_t tag = 0; size_t db = 0, de = 0;
                                if (!read_mp4_desc(dp, ce, tag, db, de)) break;
                                if (tag == 0x03u && db + 3 <= de) {
                                    size_t q = db + 2; // skip 2-byte ES_ID
                                    uint8_t flags = data[q++];
                                    if (flags & 0x80u) { if (q + 2 > de) continue; q += 2; } // streamDependenceFlag
                                    if (flags & 0x40u) { if (q >= de) continue; uint8_t ul = data[q++]; if (ul > de - q) continue; q += ul; } // URL_Flag
                                    if (flags & 0x20u) { if (q + 2 > de) continue; q += 2; } // OCRstreamFlag
                                    while (q < de && !extracted) {
                                        uint8_t t4 = 0; size_t b4 = 0, e4 = 0;
                                        if (!read_mp4_desc(q, de, t4, b4, e4)) break;
                                        if (t4 == 0x04u) extracted = parse_dcd(b4, e4);
                                    }
                                } else if (tag == 0x04u) {
                                    extracted = parse_dcd(db, de);
                                }
                            }
                        }
                        if (!extracted) {
                            td.info.extradata.assign(data + cb, data + ce);
                        }
                    } else if (ct == fourcc("dOps") || ct == fourcc("dfLa")) {
                        td.info.extradata.assign(data + cb, data + ce);
                    }
                    cp = ce;
                }
            }
        };

        auto parse_stbl = [&](size_t b, size_t e, TrackData& td) {
            size_t p = b;
            while (p + 8 <= e) {
                uint32_t t = 0; size_t cb = 0, ce = 0;
                if (!read_box(p, e, t, cb, ce)) break;
                constexpr uint32_t kMaxMp4TableEntries = 2000000u;
                if (t == fourcc("stsd")) {
                    parse_stsd(cb, ce, td);
                } else if (t == fourcc("stts") && cb + 8 <= ce) {
                    uint32_t n = abi::rd_be32(data + cb + 4);
                    if (n > kMaxMp4TableEntries) n = kMaxMp4TableEntries;
                    const size_t avail = (ce - cb - 8) / 8;
                    if (n > avail) n = static_cast<uint32_t>(avail);
                    for (uint32_t i = 0; i < n; ++i) {
                        const size_t off = cb + 8 + static_cast<size_t>(i) * 8;
                        td.stts.push_back({abi::rd_be32(data + off), abi::rd_be32(data + off + 4)});
                    }
                } else if (t == fourcc("ctts") && cb + 8 <= ce) {
                    uint32_t n = abi::rd_be32(data + cb + 4);
                    if (n > kMaxMp4TableEntries) n = kMaxMp4TableEntries;
                    const size_t avail = (ce - cb - 8) / 8;
                    if (n > avail) n = static_cast<uint32_t>(avail);
                    for (uint32_t i = 0; i < n; ++i) {
                        const size_t off = cb + 8 + static_cast<size_t>(i) * 8;
                        td.ctts.push_back({abi::rd_be32(data + off), static_cast<int32_t>(abi::rd_be32(data + off + 4))});
                    }
                } else if (t == fourcc("stsc") && cb + 8 <= ce) {
                    uint32_t n = abi::rd_be32(data + cb + 4);
                    if (n > kMaxMp4TableEntries) n = kMaxMp4TableEntries;
                    const size_t avail = (ce - cb - 8) / 12;
                    if (n > avail) n = static_cast<uint32_t>(avail);
                    for (uint32_t i = 0; i < n; ++i) {
                        const size_t off = cb + 8 + static_cast<size_t>(i) * 12;
                        td.stsc.push_back({abi::rd_be32(data + off), abi::rd_be32(data + off + 4)});
                    }
                } else if (t == fourcc("stsz") && cb + 12 <= ce) {
                    td.fixed_sample_size = abi::rd_be32(data + cb + 4);
                    td.sample_count = abi::rd_be32(data + cb + 8);
                    if (td.sample_count > kMaxMp4TableEntries) td.sample_count = kMaxMp4TableEntries;
                    if (td.fixed_sample_size == 0) {
                        const size_t avail = (ce - cb - 12) / 4;
                        if (td.sample_count > avail) td.sample_count = static_cast<uint32_t>(avail);
                        for (uint32_t i = 0; i < td.sample_count; ++i) {
                            td.sample_sizes.push_back(abi::rd_be32(data + cb + 12 + static_cast<size_t>(i) * 4));
                        }
                        td.sample_count = static_cast<uint32_t>(td.sample_sizes.size());
                    }
                } else if (t == fourcc("stco") && cb + 8 <= ce) {
                    uint32_t n = abi::rd_be32(data + cb + 4);
                    if (n > kMaxMp4TableEntries) n = kMaxMp4TableEntries;
                    const size_t avail = (ce - cb - 8) / 4;
                    if (n > avail) n = static_cast<uint32_t>(avail);
                    for (uint32_t i = 0; i < n; ++i) {
                        td.chunk_offsets.push_back(abi::rd_be32(data + cb + 8 + static_cast<size_t>(i) * 4));
                    }
                } else if (t == fourcc("co64") && cb + 8 <= ce) {
                    uint32_t n = abi::rd_be32(data + cb + 4);
                    if (n > kMaxMp4TableEntries) n = kMaxMp4TableEntries;
                    const size_t avail = (ce - cb - 8) / 8;
                    if (n > avail) n = static_cast<uint32_t>(avail);
                    for (uint32_t i = 0; i < n; ++i) {
                        td.chunk_offsets.push_back(abi::rd_be64(data + cb + 8 + static_cast<size_t>(i) * 8));
                    }
                } else if (t == fourcc("stss") && cb + 8 <= ce) {
                    td.has_stss = true;
                    uint32_t n = abi::rd_be32(data + cb + 4);
                    if (n > kMaxMp4TableEntries) n = kMaxMp4TableEntries;
                    const size_t avail = (ce - cb - 8) / 4;
                    if (n > avail) n = static_cast<uint32_t>(avail);
                    for (uint32_t i = 0; i < n; ++i) {
                        td.sync_samples.push_back(abi::rd_be32(data + cb + 8 + static_cast<size_t>(i) * 4));
                    }
                }
                p = ce;
            }
        };

        // Empty edits delay a track, the first other one says where in the media it begins. Of more edits only the first counts.
        auto parse_elst = [&](size_t b, size_t e, TrackData& td) {
            if (b + 8 > e) return;
            const bool wide = data[b] == 1;
            const size_t step = wide ? 20 : 12;
            bool found = false;
            size_t p = b + 8;
            for (uint32_t n = abi::rd_be32(data + b + 4); n && step <= e - p; --n, p += step) {
                const uint64_t length = wide ? abi::rd_be64(data + p) : abi::rd_be32(data + p);
                const int64_t at = wide ? int64_t(abi::rd_be64(data + p + 8)) : int32_t(abi::rd_be32(data + p + 4));
                if (found) { td.edit_length = 0; break; }
                if (at < 0) td.edit_delay += length;
                else td.edit_start = at, td.edit_length = length, found = true;
            }
        };
        // Time of the media to that of the presentation
        auto to_us = [&](const TrackData& td, int64_t t) -> int64_t {
            constexpr int64_t kLimit = INT64_MAX / 2000000; // damaged files
            return (std::clamp(t, -kLimit, kLimit) - std::min(td.edit_start, kLimit)) * 1000000LL / td.timescale +
                   (movie_timescale ? static_cast<int64_t>(td.edit_delay * 1000000ULL / movie_timescale) : 0);
        };

        auto parse_trak = [&](size_t b, size_t e) {
            TrackData td;
            td.info.index = static_cast<uint32_t>(tracks.size());
            size_t p = b;
            while (p + 8 <= e) {
                uint32_t t = 0; size_t cb = 0, ce = 0;
                if (!read_box(p, e, t, cb, ce)) break;
                if (t == fourcc("tkhd") && cb + 24 <= ce) {
                    uint8_t ver = data[cb];
                    td.info.track_id = (ver == 1 && cb + 32 <= ce)
                        ? abi::rd_be32(data + cb + 20)
                        : abi::rd_be32(data + cb + 12);
                } else if (t == fourcc("edts")) {
                    uint32_t et = 0; size_t eb = 0, ee = 0;
                    if (read_box(cb, ce, et, eb, ee) && et == fourcc("elst")) parse_elst(eb, ee, td);
                } else if (t == fourcc("mdia")) {
                    size_t mp = cb;
                    while (mp + 8 <= ce) {
                        uint32_t mt = 0; size_t mb = 0, me = 0;
                        if (!read_box(mp, ce, mt, mb, me)) break;
                        if (mt == fourcc("mdhd") && mb + 24 <= me) {
                            uint8_t ver = data[mb];
                            if (ver == 1 && mb + 32 <= me) {
                                td.timescale = abi::rd_be32(data + mb + 20);
                                td.duration = abi::rd_be64(data + mb + 24);
                            } else {
                                td.timescale = abi::rd_be32(data + mb + 12);
                                td.duration = abi::rd_be32(data + mb + 16);
                            }
                        } else if (mt == fourcc("hdlr") && mb + 12 <= me) {
                            uint32_t htype = abi::rd_be32(data + mb + 8);
                            if (htype == fourcc("vide")) td.info.type = MediaType::Video;
                            else if (htype == fourcc("soun")) td.info.type = MediaType::Audio;
                            else if (htype == fourcc("subt") || htype == fourcc("text")) td.info.type = MediaType::Subtitle;
                        } else if (mt == fourcc("minf")) {
                            size_t np = mb;
                            while (np + 8 <= me) {
                                uint32_t nt = 0; size_t nb = 0, ne = 0;
                                if (!read_box(np, me, nt, nb, ne)) break;
                                if (nt == fourcc("stbl")) parse_stbl(nb, ne, td);
                                np = ne;
                            }
                        }
                        mp = me;
                    }
                }
                p = ce;
            }
            if (td.timescale == 0) td.timescale = 1000;
            td.info.time_base = {1, static_cast<int64_t>(td.timescale)};
            if (td.duration > 0) td.info.duration_us = static_cast<int64_t>(td.duration * 1000000ULL / td.timescale);
            if (td.info.type != MediaType::Unknown) tracks.push_back(std::move(td));
        };

        auto parse_moof = [&](size_t moof_pos, size_t b, size_t e) {
            size_t p = b;
            while (p + 8 <= e) {
                uint32_t t = 0; size_t cb = 0, ce = 0;
                if (!read_box(p, e, t, cb, ce)) break;
                if (t == fourcc("traf")) {
                    uint32_t track_id = 0;
                    uint64_t base_data_off = moof_pos;
                    uint32_t def_dur = 0, def_sz = 0, def_flags = 0;
                    uint64_t base_dts = 0;
                    bool has_base_dts = false;
                    size_t tp = cb;
                    while (tp + 8 <= ce) {
                        uint32_t tt = 0; size_t tb = 0, te = 0;
                        if (!read_box(tp, ce, tt, tb, te)) break;
                        if (tt == fourcc("tfhd") && tb + 8 <= te) {
                            uint32_t flags = abi::rd_be32(data + tb) & 0xFFFFFFu;
                            track_id = abi::rd_be32(data + tb + 4);
                            size_t fp = tb + 8;
                            if ((flags & 0x01u) && fp + 8 <= te) { base_data_off = abi::rd_be64(data + fp); fp += 8; }
                            if ((flags & 0x02u) && fp + 4 <= te) fp += 4; // sample_description_index
                            if ((flags & 0x08u) && fp + 4 <= te) { def_dur = abi::rd_be32(data + fp); fp += 4; }
                            if ((flags & 0x10u) && fp + 4 <= te) { def_sz = abi::rd_be32(data + fp); fp += 4; }
                            if ((flags & 0x20u) && fp + 4 <= te) { def_flags = abi::rd_be32(data + fp); fp += 4; }
                            if (def_dur == 0 && default_sample_dur.count(track_id)) def_dur = default_sample_dur[track_id];
                            if (def_sz == 0 && default_sample_sz.count(track_id)) def_sz = default_sample_sz[track_id];
                        } else if (tt == fourcc("tfdt") && tb + 8 <= te) {
                            uint8_t ver = data[tb];
                            base_dts = (ver == 1 && tb + 12 <= te) ? abi::rd_be64(data + tb + 4) : abi::rd_be32(data + tb + 4);
                            has_base_dts = true;
                        } else if (tt == fourcc("trun") && tb + 8 <= te) {
                            TrackData* trk = nullptr;
                            for (auto& tr : tracks) if (tr.info.track_id == track_id) { trk = &tr; break; }
                            if (trk) {
                                uint32_t flags = abi::rd_be32(data + tb) & 0xFFFFFFu;
                                uint32_t count = abi::rd_be32(data + tb + 4);
                                size_t fp = tb + 8;
                                int64_t data_off = 0;
                                if ((flags & 0x001u) && fp + 4 <= te) {
                                    data_off = static_cast<int32_t>(abi::rd_be32(data + fp));
                                    fp += 4;
                                }
                                uint32_t first_flags = def_flags;
                                if ((flags & 0x004u) && fp + 4 <= te) {
                                    first_flags = abi::rd_be32(data + fp);
                                    fp += 4;
                                }
                                uint64_t cur_off = static_cast<uint64_t>(base_data_off + static_cast<uint64_t>(data_off));
                                uint64_t dts = has_base_dts ? base_dts : trk->frag_dts;
                                constexpr uint32_t kMaxTrunSamples = 1000000u;
                                if (count > kMaxTrunSamples) count = kMaxTrunSamples;
                                const size_t row_bytes = ((flags & 0x100u) ? 4u : 0u) + ((flags & 0x200u) ? 4u : 0u) +
                                                         ((flags & 0x400u) ? 4u : 0u) + ((flags & 0x800u) ? 4u : 0u);
                                for (uint32_t i = 0; i < count && index_.size() < 2000000u; ++i) {
                                    if (row_bytes > te - fp) break;
                                    uint32_t sdur = def_dur;
                                    uint32_t ssz = def_sz;
                                    uint32_t sflg = (i == 0 && (flags & 0x004u)) ? first_flags : def_flags;
                                    int32_t cto = 0;
                                    if (flags & 0x100u) { sdur = abi::rd_be32(data + fp); fp += 4; }
                                    if (flags & 0x200u) { ssz = abi::rd_be32(data + fp); fp += 4; }
                                    if (flags & 0x400u) { sflg = abi::rd_be32(data + fp); fp += 4; }
                                    if (flags & 0x800u) { cto = static_cast<int32_t>(abi::rd_be32(data + fp)); fp += 4; }
                                    if (cur_off <= size && ssz <= size - cur_off) {
                                        Entry en;
                                        en.stream_index = trk->info.index;
                                        en.offset = static_cast<size_t>(cur_off);
                                        en.size = ssz;
                                        en.dts_us = to_us(*trk, static_cast<int64_t>(dts));
                                        en.pts_us = to_us(*trk, static_cast<int64_t>(dts) + static_cast<int64_t>(cto));
                                        en.duration_us = Rational{1, static_cast<int64_t>(trk->timescale)}.to_us(static_cast<int64_t>(sdur));
                                        en.keyframe = (trk->info.type == MediaType::Audio) || ((sflg & 0x00010000u) == 0);
                                        index_.push_back(std::move(en));
                                    }
                                    if (ssz > ~uint64_t{0} - cur_off) break;
                                    cur_off += ssz;
                                    dts += sdur;
                                }
                                trk->frag_dts = dts;
                            }
                        }
                        tp = te;
                    }
                }
                p = ce;
            }
        };

        // Top-level box scan
        size_t pos = 0;
        while (pos + 8 <= size) {
            uint32_t type = 0; size_t body = 0, end = 0;
            if (!read_box(pos, size, type, body, end)) break;
            if (type == fourcc("moov")) {
                size_t mp = body;
                while (mp + 8 <= end) {
                    uint32_t mt = 0; size_t mb = 0, me = 0;
                    if (!read_box(mp, end, mt, mb, me)) break;
                    if (mt == fourcc("mvhd") && mb + 24 <= me) {
                        uint8_t ver = data[mb];
                        if (ver == 1 && mb + 32 <= me) {
                            movie_timescale = abi::rd_be32(data + mb + 20);
                            movie_duration = abi::rd_be64(data + mb + 24);
                        } else {
                            movie_timescale = abi::rd_be32(data + mb + 12);
                            movie_duration = abi::rd_be32(data + mb + 16);
                        }
                    } else if (mt == fourcc("trak")) {
                        parse_trak(mb, me);
                    } else if (mt == fourcc("mvex")) {
                        size_t xp = mb;
                        while (xp + 8 <= me) {
                            uint32_t xt = 0; size_t xb = 0, xe = 0;
                            if (!read_box(xp, me, xt, xb, xe)) break;
                            if (xt == fourcc("trex") && xb + 24 <= xe) {
                                uint32_t tid = abi::rd_be32(data + xb + 4);
                                default_sample_dur[tid] = abi::rd_be32(data + xb + 12);
                                default_sample_sz[tid] = abi::rd_be32(data + xb + 16);
                            }
                            xp = xe;
                        }
                    }
                    mp = me;
                }
            } else if (type == fourcc("moof")) {
                parse_moof(pos, body, end);
            }
            pos = end;
        }

        if (tracks.empty()) return false;
        if (movie_timescale > 0 && movie_duration > 0) {
            duration_us_ = static_cast<int64_t>(movie_duration * 1000000ULL / movie_timescale);
        }

        // What a packet decodes to. Those of AAC all have the same length.
        auto coded_length = [](const TrackData& td, uint32_t duration, uint32_t first, const uint8_t* packet, size_t n) -> uint64_t {
            if (td.info.codec == CodecId::Aac) return std::max(first, duration);
            if (td.info.codec == CodecId::Opus)
                return static_cast<uint64_t>(opus::packet_samples(packet, n)) * td.timescale / 48000u;
            return duration;
        };

        // Expand classic moov sample tables (stsc/stco/stsz/stts/ctts/stss) into unified index
        for (size_t ti = 0; ti < tracks.size(); ++ti) {
            auto& td = tracks[ti];
            td.info.index = static_cast<uint32_t>(ti);
            streams_.push_back(td.info);
            duration_us_ = std::max(duration_us_, td.info.duration_us);
            if (td.sample_count == 0 || td.chunk_offsets.empty() || td.stsc.empty()) continue;

            // Build per-sample DTS & duration from stts
            std::vector<uint64_t> dts(td.sample_count, 0);
            std::vector<uint32_t> dur(td.sample_count, 0);
            size_t si = 0;
            uint64_t cur_dts = 0;
            for (const auto& run : td.stts) {
                for (uint32_t k = 0; k < run.first && si < td.sample_count; ++k, ++si) {
                    dts[si] = cur_dts;
                    dur[si] = run.second;
                    cur_dts += run.second;
                }
            }

            // Where the sound ends: with the edit, or with the last packet, which decodes to more than its duration
            uint64_t audio_end = cur_dts;
            if (td.edit_length && movie_timescale)
                audio_end = std::min(audio_end, static_cast<uint64_t>(td.edit_start) + td.edit_length * td.timescale / movie_timescale);

            // Build composition time offsets from ctts
            std::vector<int32_t> cto(td.sample_count, 0);
            si = 0;
            for (const auto& run : td.ctts) {
                for (uint32_t k = 0; k < run.first && si < td.sample_count; ++k, ++si) {
                    cto[si] = run.second;
                }
            }

            size_t sync_ptr = 0;
            size_t stsc_idx = 0;
            uint32_t sample_idx = 0;
            const Rational tb{1, static_cast<int64_t>(td.timescale)};
            for (size_t ci = 0; ci < td.chunk_offsets.size() && sample_idx < td.sample_count; ++ci) {
                uint32_t chunk_1 = static_cast<uint32_t>(ci + 1);
                while (stsc_idx + 1 < td.stsc.size() && td.stsc[stsc_idx + 1].first <= chunk_1)
                    ++stsc_idx;
                uint32_t spc = td.stsc[stsc_idx].second;
                uint64_t off = td.chunk_offsets[ci];
                for (uint32_t k = 0; k < spc && sample_idx < td.sample_count; ++k, ++sample_idx) {
                    uint32_t ssz = td.fixed_sample_size ? td.fixed_sample_size
                                 : (sample_idx < td.sample_sizes.size() ? td.sample_sizes[sample_idx] : 0);
                    bool kf = !td.has_stss || (td.info.type == MediaType::Audio);
                    if (td.has_stss) {
                        while (sync_ptr < td.sync_samples.size() && td.sync_samples[sync_ptr] < sample_idx + 1)
                            ++sync_ptr;
                        kf = (sync_ptr < td.sync_samples.size() && td.sync_samples[sync_ptr] == sample_idx + 1);
                    }
                    if (off <= size && ssz <= size - off && index_.size() < 2000000u) {
                        Entry en;
                        en.stream_index = static_cast<uint32_t>(ti);
                        en.offset = static_cast<size_t>(off);
                        en.size = ssz;
                        en.dts_us = to_us(td, static_cast<int64_t>(dts[sample_idx]));
                        en.pts_us = to_us(td, static_cast<int64_t>(dts[sample_idx]) + static_cast<int64_t>(cto[sample_idx]));
                        en.duration_us = tb.to_us(static_cast<int64_t>(dur[sample_idx]));
                        if (td.info.type == MediaType::Audio) {
                            const uint64_t length = coded_length(td, dur[sample_idx], dur[0], data + off, ssz);
                            const uint64_t coded_end = dts[sample_idx] + length;
                            if (coded_end > audio_end)
                                en.trim_us = tb.to_us(static_cast<int64_t>(std::min(length, coded_end - audio_end)));
                        }
                        en.keyframe = kf;
                        index_.push_back(std::move(en));
                    }
                    if (ssz > ~uint64_t{0} - off) break;
                    off += ssz;
                }
            }
        }

        std::stable_sort(index_.begin(), index_.end(), [](const Entry& a, const Entry& b) {
            return a.dts_us < b.dts_us;
        });
        for (const auto& en : index_) {
            duration_us_ = std::max(duration_us_, en.pts_us + en.duration_us);
        }
        return !streams_.empty();
    }

private:
    struct TrackData {
        StreamInfo info;
        uint32_t timescale = 1000;
        uint64_t duration = 0;
        uint64_t frag_dts = 0;
        uint64_t edit_delay = 0, edit_length = 0; // in the time scale of the movie, length 0: to the end
        int64_t  edit_start = 0;                  // in that of the track
        uint32_t fixed_sample_size = 0;
        uint32_t sample_count = 0;
        bool has_stss = false;
        std::vector<std::pair<uint32_t, uint32_t>> stts;
        std::vector<std::pair<uint32_t, int32_t>>  ctts;
        std::vector<std::pair<uint32_t, uint32_t>> stsc;
        std::vector<uint32_t> sample_sizes;
        std::vector<uint64_t> chunk_offsets;
        std::vector<uint32_t> sync_samples;
    };
};

// ============================================================================
// 3. WebM / Matroska (EBML) Demuxer
// ============================================================================
class WebmDemuxer final : public IndexedDemuxer {
public:
    ContainerId container() const override { return ContainerId::Webm; }

    bool open(const uint8_t* data, size_t size) override {
        reset_index(data, size);
        if (!data || size < 12 || data[0] != 0x1A || data[1] != 0x45 || data[2] != 0xDF || data[3] != 0xA3)
            return false;

        auto read_id = [&](size_t& p, size_t limit, uint32_t& id) -> bool {
            if (p >= limit) return false;
            uint8_t b0 = data[p];
            if (b0 == 0) return false;
            int len = 1;
            uint8_t mask = 0x80u;
            while (len <= 4 && (b0 & mask) == 0) { ++len; mask >>= 1; }
            if (len > 4 || p + static_cast<size_t>(len) > limit) return false;
            id = 0;
            for (int i = 0; i < len; ++i) id = (id << 8) | data[p++];
            return true;
        };

        auto read_vint = [&](size_t& p, size_t limit, uint64_t& val, bool* unknown = nullptr) -> bool {
            if (p >= limit) return false;
            uint8_t b0 = data[p];
            if (b0 == 0) return false;
            int len = 1;
            uint8_t mask = 0x80u;
            while (len <= 8 && (b0 & mask) == 0) { ++len; mask >>= 1; }
            if (len > 8 || p + static_cast<size_t>(len) > limit) return false;
            val = b0 & (mask - 1u);
            uint64_t all_ones = mask - 1u;
            ++p;
            for (int i = 1; i < len; ++i) {
                val = (val << 8) | data[p++];
                all_ones = (all_ones << 8) | 0xFFu;
            }
            if (unknown) *unknown = (val == all_ones);
            return true;
        };

        auto read_uint = [&](size_t p, size_t n) -> uint64_t {
            uint64_t v = 0;
            for (size_t i = 0; i < n && i < 8; ++i) v = (v << 8) | data[p + i];
            return v;
        };

        auto read_float = [&](size_t p, size_t n) -> double {
            if (n == 4) {
                uint32_t u = abi::rd_be32(data + p);
                float f = 0.0f;
                std::memcpy(&f, &u, 4);
                return static_cast<double>(f);
            }
            if (n == 8) {
                uint64_t u = abi::rd_be64(data + p);
                double d = 0.0;
                std::memcpy(&d, &u, 8);
                return d;
            }
            return 0.0;
        };

        uint64_t ts_scale_ns = 1000000ULL; // default 1ms per tick
        double seg_duration_ticks = 0.0;
        std::unordered_map<uint64_t, uint32_t> track_to_stream;
        std::vector<int64_t> delay_ns; // CodecDelay of each stream

        auto parse_block = [&](size_t b, size_t e, uint64_t cluster_ts, bool simple_block) {
            size_t p = b;
            uint64_t track_num = 0;
            if (!read_vint(p, e, track_num)) return;
            if (p + 3 > e) return;
            int16_t rel_ts = static_cast<int16_t>(abi::rd_be16(data + p));
            uint8_t flags = data[p + 2];
            p += 3;
            auto it = track_to_stream.find(track_num);
            if (it == track_to_stream.end()) return;
            uint32_t sidx = it->second;
            const int64_t ts_ticks = static_cast<int64_t>(cluster_ts) + static_cast<int64_t>(rel_ts);
            const Rational ns_tb{static_cast<int64_t>(ts_scale_ns), 1000000000LL};
            int64_t pts_us = ns_tb.to_us(ts_ticks) - delay_ns[sidx] / 1000LL;
            bool kf = simple_block ? ((flags & 0x80u) != 0) : (streams_[sidx].type == MediaType::Audio);

            uint8_t lacing = (flags >> 1) & 0x03u;
            if (lacing == 0) {
                Entry en;
                en.stream_index = sidx;
                en.offset = p;
                en.size = e - p;
                en.pts_us = en.dts_us = pts_us;
                en.keyframe = kf;
                if (streams_[sidx].codec == CodecId::Opus) en.duration_us = opus::packet_samples(data + p, e - p) * 1000000LL / 48000;
                index_.push_back(std::move(en));
            } else if (p < e) {
                const uint32_t num_frames = static_cast<uint32_t>(data[p++]) + 1u;
                std::vector<size_t> fsizes(num_frames, 0);
                if (lacing == 2) { // Fixed-size lacing
                    size_t each = (e - p) / num_frames;
                    for (uint32_t i = 0; i < num_frames; ++i) fsizes[i] = each;
                } else if (lacing == 1) { // Xiph lacing
                    size_t sum = 0;
                    for (uint32_t i = 0; i + 1 < num_frames; ++i) {
                        if (p >= e) return;
                        size_t s = 0;
                        while (p < e) {
                            uint8_t b1 = data[p++];
                            if (s > (e - p) + 255u) return;
                            s += b1;
                            if (b1 < 255) break;
                        }
                        if (s > e - p || sum > (e - p) - s) return;
                        fsizes[i] = s;
                        sum += s;
                    }
                    if (sum > e - p) return;
                    fsizes[num_frames - 1] = e - p - sum;
                } else if (lacing == 3) { // EBML lacing
                    uint64_t first = 0;
                    if (!read_vint(p, e, first) || first > e - p) return;
                    fsizes[0] = static_cast<size_t>(first);
                    int64_t prev = static_cast<int64_t>(first);
                    size_t sum = fsizes[0];
                    for (uint32_t i = 1; i + 1 < num_frames; ++i) {
                        size_t before = p;
                        uint64_t raw = 0;
                        if (!read_vint(p, e, raw)) return;
                        int bits = static_cast<int>((p - before) * 7);
                        int64_t bias = (1LL << (bits - 1)) - 1;
                        prev += static_cast<int64_t>(raw) - bias;
                        if (prev < 0 || static_cast<uint64_t>(prev) > e - p) return;
                        const size_t cur = static_cast<size_t>(prev);
                        if (sum > (e - p) - cur) return;
                        fsizes[i] = cur;
                        sum += cur;
                    }
                    if (sum > e - p) return;
                    fsizes[num_frames - 1] = e - p - sum;
                }
                for (uint32_t i = 0; i < num_frames && p <= e && index_.size() < 2000000u; ++i) {
                    size_t sz = std::min(fsizes[i], e - p);
                    Entry en;
                    en.stream_index = sidx;
                    en.offset = p;
                    en.size = sz;
                    en.pts_us = en.dts_us = pts_us;
                    en.keyframe = kf && (i == 0);
                    if (streams_[sidx].codec == CodecId::Opus)
                        en.duration_us = opus::packet_samples(data + p, sz) * 1000000LL / 48000;
                    pts_us += en.duration_us;
                    index_.push_back(std::move(en));
                    p += sz;
                }
            }
        };

        auto elem_end = [](size_t p, size_t limit, uint64_t len, bool unk) -> size_t {
            if (unk || len > static_cast<uint64_t>(limit - p)) return limit;
            return p + static_cast<size_t>(len);
        };

        auto parse_track_entry = [&](size_t b, size_t e) {
            StreamInfo st;
            st.index = static_cast<uint32_t>(streams_.size());
            uint64_t track_num = 0;
            int64_t delay = 0;
            std::string cid;
            size_t p = b;
            while (p < e) {
                uint32_t id = 0; uint64_t len = 0; bool unk = false;
                if (!read_id(p, e, id) || !read_vint(p, e, len, &unk)) break;
                size_t ce = elem_end(p, e, len, unk);
                if (id == 0xD7) track_num = read_uint(p, ce - p);
                else if (id == 0x83) {
                    uint64_t tt = read_uint(p, ce - p);
                    if (tt == 1) st.type = MediaType::Video;
                    else if (tt == 2) st.type = MediaType::Audio;
                    else if (tt == 17) st.type = MediaType::Subtitle;
                } else if (id == 0x86) {
                    cid.assign(reinterpret_cast<const char*>(data + p), ce - p);
                } else if (id == 0x63A2) {
                    st.extradata.assign(data + p, data + ce);
                } else if (id == 0x56AA) {
                    delay = static_cast<int64_t>(read_uint(p, ce - p));
                } else if (id == 0xE0) { // Video
                    size_t vp = p;
                    while (vp < ce) {
                        uint32_t vid = 0; uint64_t vlen = 0;
                        if (!read_id(vp, ce, vid) || !read_vint(vp, ce, vlen)) break;
                        size_t ve = elem_end(vp, ce, vlen, false);
                        if (vid == 0xB0) st.width = static_cast<uint32_t>(read_uint(vp, ve - vp));
                        else if (vid == 0xBA) st.height = static_cast<uint32_t>(read_uint(vp, ve - vp));
                        vp = ve;
                    }
                } else if (id == 0xE1) { // Audio
                    size_t ap = p;
                    while (ap < ce) {
                        uint32_t aid = 0; uint64_t alen = 0;
                        if (!read_id(ap, ce, aid) || !read_vint(ap, ce, alen)) break;
                        size_t ae = elem_end(ap, ce, alen, false);
                        if (aid == 0xB5) {
                            double sr = read_float(ap, ae - ap);
                            if (sr > 0.0 && sr <= 768000.0) st.sample_rate = static_cast<uint32_t>(sr + 0.5);
                        } else if (aid == 0x9F) st.channels = static_cast<uint32_t>(read_uint(ap, ae - ap));
                        else if (aid == 0x6264) st.bits_per_sample = static_cast<uint32_t>(read_uint(ap, ae - ap));
                        ap = ae;
                    }
                }
                p = ce;
            }
            if (cid == "V_VP8") st.codec = CodecId::Vp8;
            else if (cid == "V_VP9") st.codec = CodecId::Vp9;
            else if (cid == "V_AV1") st.codec = CodecId::Av1;
            else if (cid == "V_MPEG4/ISO/AVC") st.codec = CodecId::H264;
            else if (cid == "V_MPEGH/ISO/HEVC") st.codec = CodecId::Hevc;
            else if (cid == "V_MPEG2" || cid == "V_MPEG1") st.codec = CodecId::Mpeg2;
            else if (cid == "V_MPEG4/ISO/SP" || cid == "V_MPEG4/ISO/ASP" || cid == "V_MPEG4/ISO/AP") st.codec = CodecId::Mpeg4;
            else if (cid == "V_MS/VFW/FOURCC" && st.extradata.size() >= 20) {
                char fcc[4]{};
                for (int k = 0; k < 4; ++k) {
                    char ch = static_cast<char>(st.extradata[16 + k]);
                    if (ch >= 'a' && ch <= 'z') ch = static_cast<char>(ch - 'a' + 'A');
                    fcc[k] = ch;
                }
                if (std::memcmp(fcc, "WVC1", 4) == 0 || std::memcmp(fcc, "WMV3", 4) == 0) st.codec = CodecId::Vc1;
                else if (std::memcmp(fcc, "XVID", 4) == 0 || std::memcmp(fcc, "DIVX", 4) == 0 ||
                         std::memcmp(fcc, "DX50", 4) == 0 || std::memcmp(fcc, "MP4V", 4) == 0 ||
                         std::memcmp(fcc, "FMP4", 4) == 0) st.codec = CodecId::Mpeg4;
                else if (std::memcmp(fcc, "MPG2", 4) == 0 || std::memcmp(fcc, "MPEG", 4) == 0) st.codec = CodecId::Mpeg2;
                else if (std::memcmp(fcc, "H264", 4) == 0 || std::memcmp(fcc, "AVC1", 4) == 0) st.codec = CodecId::H264;
                else if (std::memcmp(fcc, "MJPG", 4) == 0) st.codec = CodecId::Mjpeg;
                else if (std::memcmp(fcc, "IV41", 4) == 0) st.codec = CodecId::Indeo4;
            }
            else if (cid == "V_MJPEG") st.codec = CodecId::Mjpeg;
            else if (cid == "A_OPUS") st.codec = CodecId::Opus;
            else if (cid == "A_VORBIS") st.codec = CodecId::Vorbis;
            else if (cid == "A_AAC" || cid.rfind("A_AAC/", 0) == 0) st.codec = CodecId::Aac;
            else if (cid == "A_FLAC") st.codec = CodecId::Flac;
            else if (cid == "A_MPEG/L3") st.codec = CodecId::Mp3;
            else if (cid == "A_PCM/INT/LIT") {
                st.codec = (st.bits_per_sample == 8) ? CodecId::PcmU8
                         : (st.bits_per_sample == 24) ? CodecId::PcmS24LE
                         : (st.bits_per_sample == 32) ? CodecId::PcmS32LE
                         : CodecId::PcmS16LE;
            } else if (cid == "A_PCM/INT/BIG") {
                st.codec = (st.bits_per_sample == 8) ? CodecId::PcmS8
                         : (st.bits_per_sample == 24) ? CodecId::PcmS24BE
                         : (st.bits_per_sample == 32) ? CodecId::PcmS32BE
                         : CodecId::PcmS16BE;
            } else if (cid == "A_PCM/FLOAT/IEEE") {
                st.codec = (st.bits_per_sample == 64) ? CodecId::PcmF64LE : CodecId::PcmF32LE;
            }
            if (track_num > 0 && st.type != MediaType::Unknown) {
                st.track_id = static_cast<uint32_t>(track_num);
                track_to_stream[track_num] = st.index;
                delay_ns.push_back(delay);
                streams_.push_back(std::move(st));
            }
        };

        size_t pos = 0;
        while (pos < size) {
            uint32_t id = 0; uint64_t len = 0; bool unk = false;
            if (!read_id(pos, size, id) || !read_vint(pos, size, len, &unk)) break;
            size_t end = elem_end(pos, size, len, unk);
            if (id == 0x18538067) { // Segment
                size_t sp = pos;
                while (sp < end) {
                    uint32_t sid = 0; uint64_t slen = 0; bool sunk = false;
                    if (!read_id(sp, end, sid) || !read_vint(sp, end, slen, &sunk)) break;
                    size_t send = elem_end(sp, end, slen, sunk);
                    if (sid == 0x1549A966) { // Info
                        size_t ip = sp;
                        while (ip < send) {
                            uint32_t iid = 0; uint64_t ilen = 0;
                            if (!read_id(ip, send, iid) || !read_vint(ip, send, ilen)) break;
                            size_t iend = elem_end(ip, send, ilen, false);
                            if (iid == 0x2AD7B1) ts_scale_ns = read_uint(ip, iend - ip);
                            else if (iid == 0x4489) seg_duration_ticks = read_float(ip, iend - ip);
                            ip = iend;
                        }
                    } else if (sid == 0x1654AE6B) { // Tracks
                        size_t tp = sp;
                        while (tp < send) {
                            uint32_t tid = 0; uint64_t tlen = 0;
                            if (!read_id(tp, send, tid) || !read_vint(tp, send, tlen)) break;
                            size_t tend = elem_end(tp, send, tlen, false);
                            if (tid == 0xAE) parse_track_entry(tp, tend);
                            tp = tend;
                        }
                    } else if (sid == 0x1F43B675) { // Cluster
                        uint64_t cluster_ts = 0;
                        size_t cp = sp;
                        while (cp < send) {
                            uint32_t cid = 0; uint64_t clen = 0; bool cunk = false;
                            if (!read_id(cp, send, cid) || !read_vint(cp, send, clen, &cunk)) break;
                            if (!cunk && clen > send - cp) break; // the rest of it has not arrived yet
                            size_t cend = elem_end(cp, send, clen, cunk);
                            if (cid == 0xE7) cluster_ts = read_uint(cp, cend - cp);
                            else if (cid == 0xA3) parse_block(cp, cend, cluster_ts, true);
                            else if (cid == 0xA0) { // BlockGroup
                                const size_t before = index_.size();
                                int64_t discard_ns = 0;
                                size_t bp = cp;
                                while (bp < cend) {
                                    uint32_t bid = 0; uint64_t blen = 0;
                                    if (!read_id(bp, cend, bid) || !read_vint(bp, cend, blen)) break;
                                    size_t bend = elem_end(bp, cend, blen, false);
                                    if (bid == 0xA1) parse_block(bp, bend, cluster_ts, false);
                                    else if (bid == 0x75A2 && bend > bp) { // DiscardPadding, signed
                                        const unsigned unused = 64u - 8u * static_cast<unsigned>(std::min<size_t>(8, bend - bp));
                                        discard_ns = static_cast<int64_t>(read_uint(bp, bend - bp) << unused) >> unused;
                                    }
                                    bp = bend;
                                }
                                if (index_.size() > before) index_.back().trim_us = discard_ns / 1000;
                            }
                            cp = cend;
                        }
                    }
                    sp = send;
                }
            }
            pos = end;
        }

        if (seg_duration_ticks > 0.0 && seg_duration_ticks < 1e15) {
            const double dur_us = seg_duration_ticks * static_cast<double>(ts_scale_ns) / 1000.0;
            if (dur_us > 0.0 && dur_us < 1e18) duration_us_ = static_cast<int64_t>(dur_us);
        }
        for (auto& st : streams_) st.duration_us = duration_us_;
        return !streams_.empty();
    }
};

// ============================================================================
// 4. Ogg Container Demuxer (Opus / Vorbis / FLAC / Theora)
// ============================================================================
class OggDemuxer final : public IndexedDemuxer {
public:
    ContainerId container() const override { return ContainerId::Ogg; }

    bool open(const uint8_t* data, size_t size) override {
        reset_index(data, size);
        if (!data || size < 27 || std::memcmp(data, "OggS", 4) != 0) return false;

        struct LogicalStream {
            uint32_t stream_index = 0;
            uint32_t packet_count = 0;
            std::vector<uint8_t> cur_pkt;
            size_t page_begin = 0;  // entries from here on belong to the page
            int64_t granule = -1;   // of the page before
            std::vector<uint8_t> vorbis_hdr[3];
        };
        std::unordered_map<uint32_t, LogicalStream> serial_map;

        size_t p = 0;
        while (p + 27 <= size) {
            if (std::memcmp(data + p, "OggS", 4) != 0) { ++p; continue; }
            uint8_t hdr_type = data[p + 5];
            uint64_t granule = abi::rd_le64(data + p + 6);
            uint32_t serial = abi::rd_le32(data + p + 14);
            uint8_t nsegs = data[p + 26];
            if (p + 27 + nsegs > size) break;

            size_t body = p + 27 + nsegs;
            size_t body_len = 0;
            for (uint8_t i = 0; i < nsegs; ++i) body_len += data[p + 27 + i];
            if (body + body_len > size) break;

            auto it = serial_map.find(serial);
            if (it == serial_map.end()) {
                StreamInfo st;
                st.index = static_cast<uint32_t>(streams_.size());
                st.track_id = serial;
                streams_.push_back(std::move(st));
                LogicalStream nls{};
                nls.stream_index = streams_.back().index;
                it = serial_map.emplace(serial, std::move(nls)).first;
            }
            LogicalStream& ls = it->second;
            if ((hdr_type & 0x01u) == 0) ls.cur_pkt.clear(); // fresh packet

            size_t sp = body;
            ls.page_begin = index_.size();
            for (uint8_t i = 0; i < nsegs; ++i) {
                uint8_t slen = data[p + 27 + i];
                ls.cur_pkt.insert(ls.cur_pkt.end(), data + sp, data + sp + slen);
                sp += slen;
                if (slen < 255) {
                    // Complete logical packet
                    StreamInfo& st = streams_[ls.stream_index];
                    if (ls.packet_count == 0) {
                        // Identify codec from BOS header packet
                        const auto& pk = ls.cur_pkt;
                        if (pk.size() >= 19 && std::memcmp(pk.data(), "OpusHead", 8) == 0) {
                            st.type = MediaType::Audio;
                            st.codec = CodecId::Opus;
                            st.channels = pk[9];
                            st.sample_rate = 48000;
                            st.time_base = {1, 48000};
                            st.extradata = pk;
                        } else if (pk.size() >= 30 && pk[0] == 1 && std::memcmp(pk.data() + 1, "vorbis", 6) == 0) {
                            st.type = MediaType::Audio;
                            st.codec = CodecId::Vorbis;
                            st.channels = pk[11];
                            st.sample_rate = abi::rd_le32(pk.data() + 12);
                            st.time_base = {1, static_cast<int64_t>(std::max(1u, st.sample_rate))};
                            st.extradata = pk;
                            ls.vorbis_hdr[0] = pk;
                        } else if (pk.size() >= 51 && pk[0] == 0x7F && std::memcmp(pk.data() + 1, "FLAC", 4) == 0) {
                            st.type = MediaType::Audio;
                            st.codec = CodecId::Flac;
                            // 9-byte OggFLAC mapping header + 4-byte "fLaC" + 4-byte STREAMINFO hdr + 34-byte STREAMINFO
                            const uint8_t* si = pk.data() + 17;
                            uint32_t packed = (static_cast<uint32_t>(si[10]) << 16) |
                                              (static_cast<uint32_t>(si[11]) << 8) | si[12];
                            st.sample_rate = packed >> 4;
                            st.channels = ((packed >> 1) & 7u) + 1u;
                            st.bits_per_sample = (((packed & 1u) << 4) | (si[13] >> 4)) + 1u;
                            st.time_base = {1, static_cast<int64_t>(std::max(1u, st.sample_rate))};
                            st.extradata.assign(si, si + 34);
                        } else if (pk.size() >= 42 && pk[0] == 0x80 && std::memcmp(pk.data() + 1, "theora", 6) == 0) {
                            st.type = MediaType::Video;
                            st.codec = CodecId::Theora;
                            st.width = (static_cast<uint32_t>(pk[14]) << 16) | (static_cast<uint32_t>(pk[15]) << 8) | pk[16];
                            st.height = (static_cast<uint32_t>(pk[17]) << 16) | (static_cast<uint32_t>(pk[18]) << 8) | pk[19];
                            st.extradata = pk;
                        }
                    } else {
                        // Skip OpusTags, Vorbis comment/setup, and Ogg FLAC metadata packets
                        if (st.codec == CodecId::Vorbis && ls.cur_pkt.size() >= 7 &&
                            std::memcmp(ls.cur_pkt.data() + 1, "vorbis", 6) == 0 &&
                            (ls.cur_pkt[0] == 3u || ls.cur_pkt[0] == 5u)) {
                            if (ls.cur_pkt[0] == 3u) ls.vorbis_hdr[1] = ls.cur_pkt;
                            else if (ls.cur_pkt[0] == 5u) {
                                ls.vorbis_hdr[2] = ls.cur_pkt;
                                if (!ls.vorbis_hdr[0].empty() && !ls.vorbis_hdr[1].empty()) {
                                    // Pack 3 Vorbis headers with standard Xiph 0x02 lacing (matching MKV A_VORBIS)
                                    std::vector<uint8_t> ex;
                                    ex.push_back(2u);
                                    for (int h = 0; h < 2; ++h) {
                                        size_t rem = ls.vorbis_hdr[h].size();
                                        while (rem >= 255u) { ex.push_back(255u); rem -= 255u; }
                                        ex.push_back(static_cast<uint8_t>(rem));
                                    }
                                    for (int h = 0; h < 3; ++h) {
                                        ex.insert(ex.end(), ls.vorbis_hdr[h].begin(), ls.vorbis_hdr[h].end());
                                    }
                                    st.extradata = std::move(ex);
                                }
                            }
                        }
                        const bool is_flac_audio = (ls.cur_pkt.size() >= 2 && ls.cur_pkt[0] == 0xFF && (ls.cur_pkt[1] & 0xFCu) == 0xF8u);
                        bool is_meta = (st.codec == CodecId::Opus && ls.cur_pkt.size() >= 8 && std::memcmp(ls.cur_pkt.data(), "OpusTags", 8) == 0) ||
                                       (st.codec == CodecId::Vorbis && !ls.cur_pkt.empty() && (ls.cur_pkt[0] == 3 || ls.cur_pkt[0] == 5)) ||
                                       (st.codec == CodecId::Flac && !is_flac_audio);
                        if (!is_meta) {
                            Entry en;
                            en.stream_index = ls.stream_index;
                            en.keyframe = (st.type == MediaType::Audio);
                            if (st.codec != CodecId::Opus && granule != ~uint64_t{0} && st.sample_rate > 0) {
                                const Rational tb{1, static_cast<int64_t>(st.sample_rate)};
                                en.pts_us = tb.to_us(static_cast<int64_t>(granule));
                                en.dts_us = en.pts_us;
                                duration_us_ = std::max(duration_us_, en.pts_us);
                            }
                            en.inline_data = ls.cur_pkt;
                            en.end = body + body_len;
                            index_.push_back(std::move(en));
                        }
                    }
                    ++ls.packet_count;
                    ls.cur_pkt.clear();
                }
            }
            if (streams_[ls.stream_index].codec == CodecId::Opus && granule != ~uint64_t{0} && index_.size() > ls.page_begin) {
                const int64_t end = static_cast<int64_t>(std::min(granule, uint64_t{1} << 42));
                time_opus_page(streams_[ls.stream_index], ls.page_begin, end, ls.granule, hdr_type & 0x04u);
                ls.granule = end;
            }
            p = body + body_len;
        }
        for (auto& st : streams_) st.duration_us = duration_us_;
        return !streams_.empty();
    }

private:
    // RFC 7845, section 4: the granule position counts the samples up to the end of the page with those to skip at the start.
    // Only on the last page it may be less than the packets have.
    void time_opus_page(const StreamInfo& st, size_t from, int64_t granule, int64_t before, bool last) {
        int64_t sum = 0;
        for (size_t i = from; i < index_.size(); ++i)
            sum += opus::packet_samples(index_[i].inline_data.data(), index_[i].inline_data.size());
        int64_t at = last && (before >= 0 || granule < sum) ? std::max<int64_t>(before, 0) : granule - sum;
        const int64_t skip = abi::rd_le16(st.extradata.data() + 10);
        for (size_t i = from; i < index_.size(); ++i) {
            Entry& en = index_[i];
            const int64_t n = opus::packet_samples(en.inline_data.data(), en.inline_data.size());
            en.pts_us = en.dts_us = (at - skip) * 1000000 / 48000;
            en.duration_us = n * 1000000 / 48000;
            at += n;
            if (last && at > granule) en.trim_us = std::min(n, at - granule) * 1000000 / 48000;
            duration_us_ = std::max(duration_us_, en.pts_us + en.duration_us - en.trim_us);
        }
    }
};

// ============================================================================
// 5. Duck IVF Demuxer (AV1 / VP8 / VP9)
// ============================================================================
class IvfDemuxer final : public IndexedDemuxer {
public:
    ContainerId container() const override { return ContainerId::Ivf; }

    bool open(const uint8_t* data, size_t size) override {
        reset_index(data, size);
        if (!data || size < 32 || std::memcmp(data, "DKIF", 4) != 0) return false;
        uint16_t hdr_len = abi::rd_le16(data + 6);
        if (hdr_len < 32 || hdr_len > size) return false;

        StreamInfo st;
        st.index = 0;
        st.type = MediaType::Video;
        if (std::memcmp(data + 8, "AV01", 4) == 0) st.codec = CodecId::Av1;
        else if (std::memcmp(data + 8, "VP80", 4) == 0) st.codec = CodecId::Vp8;
        else if (std::memcmp(data + 8, "VP90", 4) == 0) st.codec = CodecId::Vp9;
        else return false;

        st.width = abi::rd_le16(data + 12);
        st.height = abi::rd_le16(data + 14);
        uint32_t rate = abi::rd_le32(data + 16);
        uint32_t scale = abi::rd_le32(data + 20);
        if (rate == 0) rate = 30;
        if (scale == 0) scale = 1;
        st.time_base = {static_cast<int64_t>(scale), static_cast<int64_t>(rate)};
        st.fps = {static_cast<int64_t>(rate), static_cast<int64_t>(scale)};

        size_t p = hdr_len;
        while (p + 12 <= size) {
            uint32_t fsz = abi::rd_le32(data + p);
            uint64_t pts = abi::rd_le64(data + p + 4);
            p += 12;
            if (fsz > size - p) break;
            Entry en;
            en.stream_index = 0;
            en.offset = p;
            en.size = fsz;
            en.pts_us = static_cast<int64_t>(pts * scale * 1000000ULL / rate);
            en.dts_us = en.pts_us;
            en.duration_us = static_cast<int64_t>(scale * 1000000ULL / rate);
            en.keyframe = (index_.empty()) || (st.codec == CodecId::Vp8 && fsz > 0 && (data[p] & 1u) == 0);
            duration_us_ = std::max(duration_us_, en.pts_us + en.duration_us);
            index_.push_back(std::move(en));
            p += fsz;
        }
        st.duration_us = duration_us_;
        streams_.push_back(std::move(st));
        return !index_.empty();
    }
};

// ============================================================================
// 6. Native FLAC Demuxer ("fLaC" RFC 9639)
// ============================================================================
class FlacDemuxer final : public IndexedDemuxer {
public:
    ContainerId container() const override { return ContainerId::Flac; }

    bool open(const uint8_t* data, size_t size) override {
        reset_index(data, size);
        if (!data || size < 42) return false;
        size_t p = 0;
        if (size >= 10 && std::memcmp(data, "ID3", 3) == 0 &&
            (data[6] & 0x80u) == 0 && (data[7] & 0x80u) == 0 &&
            (data[8] & 0x80u) == 0 && (data[9] & 0x80u) == 0) {
            p = 10u + ((static_cast<size_t>(data[6]) << 21) | (static_cast<size_t>(data[7]) << 14) |
                       (static_cast<size_t>(data[8]) << 7) | static_cast<size_t>(data[9])) +
                ((data[5] & 0x10u) ? 10u : 0u);
        }
        if (p + 42 > size || std::memcmp(data + p, "fLaC", 4) != 0) return false;

        StreamInfo st;
        st.index = 0;
        st.type = MediaType::Audio;
        st.codec = CodecId::Flac;
        uint64_t total_samples = 0;
        bool have_si = false;

        p += 4;
        while (p + 4 <= size) {
            uint8_t hdr = data[p];
            bool last = (hdr & 0x80u) != 0;
            uint8_t btype = hdr & 0x7Fu;
            uint32_t blen = (static_cast<uint32_t>(data[p + 1]) << 16) |
                            (static_cast<uint32_t>(data[p + 2]) << 8) | data[p + 3];
            p += 4;
            if (p + blen > size) return false;
            if (btype == 0 && blen >= 34) { // STREAMINFO
                const uint8_t* si = data + p;
                uint32_t packed = (static_cast<uint32_t>(si[10]) << 16) |
                                  (static_cast<uint32_t>(si[11]) << 8) | si[12];
                st.sample_rate = packed >> 4;
                st.channels = ((packed >> 1) & 7u) + 1u;
                st.bits_per_sample = (((packed & 1u) << 4) | (si[13] >> 4)) + 1u;
                total_samples = (static_cast<uint64_t>(si[13] & 0x0Fu) << 32) | abi::rd_be32(si + 14);
                st.extradata.assign(si, si + 34);
                have_si = (st.sample_rate > 0 && st.channels > 0);
            }
            p += blen;
            if (last) break;
        }
        if (!have_si || p >= size) return false;

        st.time_base = {1, static_cast<int64_t>(st.sample_rate)};
        if (total_samples > 0) {
            duration_us_ = static_cast<int64_t>(total_samples * 1000000ULL / st.sample_rate);
        }
        st.duration_us = duration_us_;
        streams_.push_back(std::move(st));

        // Emit complete audio bitstream as one or more frame packets; the FLAC decoder parses
        // exact frame boundaries (including CRC-8 header + CRC-16 footer verification).
        Entry en;
        en.stream_index = 0;
        en.offset = p;
        en.size = size - p;
        en.pts_us = en.dts_us = 0;
        en.duration_us = duration_us_;
        en.keyframe = true;
        index_.push_back(std::move(en));
        return true;
    }
};

// ============================================================================
// 7. Concatenated MJPEG Demuxer
// ============================================================================
class MjpegDemuxer final : public IndexedDemuxer {
public:
    ContainerId container() const override { return ContainerId::Mjpeg; }

    bool open(const uint8_t* data, size_t size) override {
        reset_index(data, size);
        if (!data || size < 4 || data[0] != 0xFF || data[1] != 0xD8) return false;

        ImageInfo info{};
        if (!probe_image(data, size, info) || info.codec != CodecId::Jpeg) return false;

        StreamInfo st;
        st.index = 0;
        st.type = MediaType::Video;
        st.codec = CodecId::Mjpeg;
        st.width = info.width;
        st.height = info.height;
        st.fps = {30, 1};
        st.time_base = {1, 30};

        size_t p = 0;
        int64_t frame_idx = 0;
        while (p + 2 <= size) {
            if (data[p] != 0xFF || data[p + 1] != 0xD8) { ++p; continue; }
            size_t start = p;
            p += 2;
            size_t end = size;
            while (p + 1 < size) {
                if (data[p] == 0xFF && data[p + 1] == 0xD9) {
                    end = p + 2;
                    break;
                }
                ++p;
            }
            Entry en;
            en.stream_index = 0;
            en.offset = start;
            en.size = end - start;
            en.pts_us = frame_idx * 33333LL;
            en.dts_us = en.pts_us;
            en.duration_us = 33333LL;
            en.keyframe = true;
            index_.push_back(std::move(en));
            p = end;
            ++frame_idx;
        }
        duration_us_ = frame_idx * 33333LL;
        st.duration_us = duration_us_;
        streams_.push_back(std::move(st));
        return !index_.empty();
    }
};

// ============================================================================
// 8. Annex-B H.264 / H.265 Elementary Stream Demuxer
// ============================================================================
class AnnexBDemuxer final : public IndexedDemuxer {
public:
    ContainerId container() const override { return ContainerId::AnnexB; }

    bool open(const uint8_t* data, size_t size) override {
        reset_index(data, size);
        if (!data || size < 5) return false;

        auto find_sc = [&](size_t from, size_t& sc_len) -> size_t {
            for (size_t i = from; i + 3 < size; ++i) {
                if (data[i] == 0 && data[i + 1] == 0) {
                    if (data[i + 2] == 1) { sc_len = 3; return i; }
                    if (i + 4 < size && data[i + 2] == 0 && data[i + 3] == 1) { sc_len = 4; return i; }
                }
            }
            sc_len = 0;
            return size;
        };

        size_t sc_len = 0;
        size_t first = find_sc(0, sc_len);
        if (first >= size || first + sc_len >= size) return false;

        // Detect HEVC (AUD=35 / VPS=32 / SPS=33) vs H.264 (AUD=9 / SPS=7 / IDR=5)
        uint8_t first_nal = data[first + sc_len];
        bool is_hevc = ((first_nal & 0x80u) == 0) &&
                       (((first_nal >> 1) & 0x3Fu) == 35 || ((first_nal >> 1) & 0x3Fu) == 32 ||
                        ((first_nal >> 1) & 0x3Fu) == 33);

        StreamInfo st;
        st.index = 0;
        st.type = MediaType::Video;
        st.codec = is_hevc ? CodecId::Hevc : CodecId::H264;
        st.fps = {30, 1};
        st.time_base = {1, 30};

        size_t au_start = first;
        size_t p = first + sc_len;
        bool has_vcl = false;
        bool is_kf = false;
        int64_t frame_idx = 0;

        auto flush_au = [&](size_t au_end) {
            if (au_end <= au_start) return;
            Entry en;
            en.stream_index = 0;
            en.offset = au_start;
            en.size = au_end - au_start;
            en.pts_us = frame_idx * 33333LL;
            en.dts_us = en.pts_us;
            en.duration_us = 33333LL;
            en.keyframe = is_kf || (frame_idx == 0);
            index_.push_back(std::move(en));
            ++frame_idx;
            has_vcl = false;
            is_kf = false;
        };

        while (p < size) {
            size_t nlen = 0;
            size_t next = find_sc(p, nlen);
            uint8_t nh = data[p];
            if (is_hevc) {
                uint8_t nt = (nh >> 1) & 0x3Fu;
                if (nt == 35 && has_vcl) { flush_au(p - sc_len); au_start = p - sc_len; }
                if (nt <= 31) has_vcl = true;
                if (nt >= 16 && nt <= 21) is_kf = true;
            } else {
                uint8_t nt = nh & 0x1Fu;
                if ((nt == 9 || nt == 7) && has_vcl) { flush_au(p - sc_len); au_start = p - sc_len; }
                if (nt >= 1 && nt <= 5) has_vcl = true;
                if (nt == 5) is_kf = true;
            }
            if (next >= size) break;
            sc_len = nlen;
            p = next + nlen;
        }
        flush_au(size);

        duration_us_ = frame_idx * 33333LL;
        st.duration_us = duration_us_;
        streams_.push_back(std::move(st));
        return !index_.empty();
    }
};

// ============================================================================
// 9. AIFF / AIFF-C Demuxer
// ============================================================================
class AiffDemuxer final : public Demuxer {
public:
    ContainerId container() const override { return ContainerId::Aiff; }

    bool open(const uint8_t* data, size_t size) override {
        data_ = data;
        size_ = size;
        streams_.clear();
        data_off_ = data_len_ = pos_ = 0;
        duration_us_ = 0;
        if (!data || size < 12 || std::memcmp(data, "FORM", 4) != 0) return false;
        const bool is_aifc = std::memcmp(data + 8, "AIFC", 4) == 0;
        if (!is_aifc && std::memcmp(data + 8, "AIFF", 4) != 0) return false;

        StreamInfo st;
        st.index = 0;
        st.type = MediaType::Audio;
        bool have_comm = false;
        uint32_t comm_frames = 0;
        size_t p = 12;
        while (p + 8 <= size) {
            const uint32_t csz = abi::rd_be32(data + p + 4);
            const size_t body = p + 8;
            if (body > size) break;
            const size_t avail = std::min(static_cast<size_t>(csz), size - body);

            if (std::memcmp(data + p, "COMM", 4) == 0 && avail >= 18) {
                st.channels = abi::rd_be16(data + body);
                comm_frames = abi::rd_be32(data + body + 2);
                st.bits_per_sample = abi::rd_be16(data + body + 6);
                st.sample_rate = decode_ext80(data + body + 8);
                uint32_t comp = 0x4E4F4E45u; // 'NONE'
                if (is_aifc && avail >= 22) comp = abi::rd_be32(data + body + 18);
                if (comp == 0x4E4F4E45u || comp == 0x74776F73u) { // NONE / twos
                    if (st.bits_per_sample == 8) st.codec = CodecId::PcmS8;
                    else if (st.bits_per_sample == 16) st.codec = CodecId::PcmS16BE;
                    else if (st.bits_per_sample == 24) st.codec = CodecId::PcmS24BE;
                    else if (st.bits_per_sample == 32) st.codec = CodecId::PcmS32BE;
                } else if (comp == 0x736F7774u) { // sowt (LE)
                    if (st.bits_per_sample == 8) st.codec = CodecId::PcmS8;
                    else if (st.bits_per_sample == 16) st.codec = CodecId::PcmS16LE;
                    else if (st.bits_per_sample == 24) st.codec = CodecId::PcmS24LE;
                    else if (st.bits_per_sample == 32) st.codec = CodecId::PcmS32LE;
                } else if (comp == 0x72617720u) { // raw  (unsigned 8-bit)
                    st.codec = CodecId::PcmU8;
                    st.bits_per_sample = 8;
                } else if (comp == 0x696E3234u) { // in24
                    st.codec = CodecId::PcmS24BE;
                    st.bits_per_sample = 24;
                } else if (comp == 0x696E3332u) { // in32
                    st.codec = CodecId::PcmS32BE;
                    st.bits_per_sample = 32;
                } else if (comp == 0x666C3332u || comp == 0x464C3332u) { // fl32 / FL32
                    st.codec = CodecId::PcmF32BE;
                    st.bits_per_sample = 32;
                } else if (comp == 0x666C3634u || comp == 0x464C3634u) { // fl64 / FL64
                    st.codec = CodecId::PcmF64BE;
                    st.bits_per_sample = 64;
                } else if (comp == 0x756C6177u || comp == 0x554C4157u) { // ulaw / ULAW
                    st.codec = CodecId::PcmMulaw;
                    st.bits_per_sample = 8;
                } else if (comp == 0x616C6177u || comp == 0x414C4157u) { // alaw / ALAW
                    st.codec = CodecId::PcmAlaw;
                    st.bits_per_sample = 8;
                }
                have_comm = (st.codec != CodecId::Unknown && st.channels > 0 && st.channels <= 32u &&
                             st.sample_rate > 0 && st.sample_rate <= 768000u);
            } else if (std::memcmp(data + p, "SSND", 4) == 0 && avail >= 8) {
                const uint32_t ssnd_off = abi::rd_be32(data + body);
                if (static_cast<size_t>(ssnd_off) <= avail - 8u) {
                    data_off_ = body + 8u + static_cast<size_t>(ssnd_off);
                    data_len_ = avail - 8u - static_cast<size_t>(ssnd_off);
                }
            }
            p = body + avail + (avail & 1u);
        }
        if (!have_comm || data_len_ == 0) return false;
        st.block_align = st.channels * std::max<uint32_t>(1u, st.bits_per_sample / 8u);
        if (comm_frames > 0) {
            const uint64_t expected_bytes = static_cast<uint64_t>(comm_frames) * st.block_align;
            if (expected_bytes > 0 && expected_bytes < data_len_)
                data_len_ = static_cast<size_t>(expected_bytes);
        }
        st.time_base = {1, static_cast<int64_t>(st.sample_rate)};
        duration_us_ = static_cast<int64_t>((data_len_ / st.block_align) * 1000000ULL / st.sample_rate);
        st.duration_us = duration_us_;
        streams_.push_back(std::move(st));
        return true;
    }

    const std::vector<StreamInfo>& streams() const override { return streams_; }
    int64_t duration_us() const override { return duration_us_; }

    bool read_packet(Packet& out) override {
        if (streams_.empty() || pos_ >= data_len_) return false;
        const auto& st = streams_[0];
        const size_t frames = std::max<size_t>(256, st.sample_rate / 50u);
        size_t chunk = std::min(frames * st.block_align, data_len_ - pos_);
        chunk -= chunk % st.block_align;
        if (chunk == 0) return false;
        out.stream_index = 0;
        out.pts_us = static_cast<int64_t>((pos_ / st.block_align) * 1000000ULL / st.sample_rate);
        out.dts_us = out.pts_us;
        out.duration_us = static_cast<int64_t>((chunk / st.block_align) * 1000000ULL / st.sample_rate);
        out.keyframe = true;
        out.data.assign(data_ + data_off_ + pos_, data_ + data_off_ + pos_ + chunk);
        pos_ += chunk;
        return true;
    }

    bool seek_us(int64_t pts_us) override {
        if (streams_.empty()) return false;
        if (pts_us <= 0) { pos_ = 0; return true; }
        const auto& st = streams_[0];
        const uint64_t secs = static_cast<uint64_t>(pts_us) / 1000000ULL;
        const uint64_t rem = static_cast<uint64_t>(pts_us) % 1000000ULL;
        const uint64_t target = secs * st.sample_rate + (rem * st.sample_rate) / 1000000ULL;
        const uint64_t bytes = target * st.block_align;
        pos_ = (bytes >= data_len_) ? data_len_ : static_cast<size_t>(bytes);
        return true;
    }

private:
    static uint32_t decode_ext80(const uint8_t b[10]) {
        if (b[0] & 0x80u) return 0; // reject negative sample rate
        const int exp = (static_cast<int>(b[0] & 0x7Fu) << 8) | b[1];
        const uint64_t mant = abi::rd_be64(b + 2);
        if (exp == 0 || exp == 0x7FFF || mant == 0) return 0;
        const int shift = 63 - (exp - 16383);
        if (shift < 32 || shift >= 64) return 0;
        return static_cast<uint32_t>(mant >> shift);
    }

    const uint8_t*          data_ = nullptr;
    size_t                  size_ = 0;
    size_t                  data_off_ = 0;
    size_t                  data_len_ = 0;
    size_t                  pos_ = 0;
    int64_t                 duration_us_ = 0;
    std::vector<StreamInfo> streams_;
};

// ============================================================================
// 10. Sun / NeXT AU (.au / .snd) Demuxer
// ============================================================================
class AuDemuxer final : public Demuxer {
public:
    ContainerId container() const override { return ContainerId::Au; }

    bool open(const uint8_t* data, size_t size) override {
        data_ = data;
        size_ = size;
        streams_.clear();
        data_off_ = data_len_ = pos_ = 0;
        duration_us_ = 0;
        if (!data || size < 24 || std::memcmp(data, ".snd", 4) != 0) return false;
        const uint32_t off = abi::rd_be32(data + 4);
        const uint32_t dsz = abi::rd_be32(data + 8);
        const uint32_t enc = abi::rd_be32(data + 12);
        const uint32_t sr  = abi::rd_be32(data + 16);
        const uint32_t ch  = abi::rd_be32(data + 20);
        if (off < 24 || off >= size || sr == 0 || sr > 768000u || ch == 0 || ch > 32) return false;

        StreamInfo st;
        st.index = 0;
        st.type = MediaType::Audio;
        st.sample_rate = sr;
        st.channels = ch;
        switch (enc) {
        case 1:  st.codec = CodecId::PcmMulaw; st.bits_per_sample = 8; break;
        case 2:  st.codec = CodecId::PcmS8;    st.bits_per_sample = 8; break;
        case 3:  st.codec = CodecId::PcmS16BE; st.bits_per_sample = 16; break;
        case 4:  st.codec = CodecId::PcmS24BE; st.bits_per_sample = 24; break;
        case 5:  st.codec = CodecId::PcmS32BE; st.bits_per_sample = 32; break;
        case 6:  st.codec = CodecId::PcmF32BE; st.bits_per_sample = 32; break;
        case 7:  st.codec = CodecId::PcmF64BE; st.bits_per_sample = 64; break;
        case 27: st.codec = CodecId::PcmAlaw;  st.bits_per_sample = 8; break;
        default: return false;
        }
        data_off_ = off;
        data_len_ = (dsz == 0xFFFFFFFFu) ? (size - off) : std::min<size_t>(dsz, size - off);
        if (data_len_ == 0) return false;
        st.block_align = st.channels * std::max<uint32_t>(1u, st.bits_per_sample / 8u);
        st.time_base = {1, static_cast<int64_t>(st.sample_rate)};
        duration_us_ = static_cast<int64_t>((data_len_ / st.block_align) * 1000000ULL / st.sample_rate);
        st.duration_us = duration_us_;
        streams_.push_back(std::move(st));
        return true;
    }

    const std::vector<StreamInfo>& streams() const override { return streams_; }
    int64_t duration_us() const override { return duration_us_; }

    bool read_packet(Packet& out) override {
        if (streams_.empty() || pos_ >= data_len_) return false;
        const auto& st = streams_[0];
        const size_t frames = std::max<size_t>(256, st.sample_rate / 50u);
        size_t chunk = std::min(frames * st.block_align, data_len_ - pos_);
        chunk -= chunk % st.block_align;
        if (chunk == 0) return false;
        out.stream_index = 0;
        out.pts_us = static_cast<int64_t>((pos_ / st.block_align) * 1000000ULL / st.sample_rate);
        out.dts_us = out.pts_us;
        out.duration_us = static_cast<int64_t>((chunk / st.block_align) * 1000000ULL / st.sample_rate);
        out.keyframe = true;
        out.data.assign(data_ + data_off_ + pos_, data_ + data_off_ + pos_ + chunk);
        pos_ += chunk;
        return true;
    }

    bool seek_us(int64_t pts_us) override {
        if (streams_.empty()) return false;
        if (pts_us <= 0) { pos_ = 0; return true; }
        const auto& st = streams_[0];
        const uint64_t secs = static_cast<uint64_t>(pts_us) / 1000000ULL;
        const uint64_t rem = static_cast<uint64_t>(pts_us) % 1000000ULL;
        const uint64_t target = secs * st.sample_rate + (rem * st.sample_rate) / 1000000ULL;
        const uint64_t bytes = target * st.block_align;
        pos_ = (bytes >= data_len_) ? data_len_ : static_cast<size_t>(bytes);
        return true;
    }

private:
    const uint8_t*          data_ = nullptr;
    size_t                  size_ = 0;
    size_t                  data_off_ = 0;
    size_t                  data_len_ = 0;
    size_t                  pos_ = 0;
    int64_t                 duration_us_ = 0;
    std::vector<StreamInfo> streams_;
};

// ============================================================================
// 11. Raw ADTS AAC (.aac) Demuxer
// ============================================================================
class AdtsDemuxer final : public IndexedDemuxer {
public:
    ContainerId container() const override { return ContainerId::Adts; }

    bool open(const uint8_t* data, size_t size) override {
        static constexpr uint32_t kRates[13] = {
            96000, 88200, 64000, 48000, 44100, 32000, 24000, 22050, 16000, 12000, 11025, 8000, 7350
        };
        reset_index(data, size);
        if (!data || size < 7) return false;
        size_t p = 0;
        if (size >= 10 && std::memcmp(data, "ID3", 3) == 0 &&
            (data[6] & 0x80u) == 0 && (data[7] & 0x80u) == 0 &&
            (data[8] & 0x80u) == 0 && (data[9] & 0x80u) == 0) {
            p = 10u + ((static_cast<size_t>(data[6]) << 21) | (static_cast<size_t>(data[7]) << 14) |
                       (static_cast<size_t>(data[8]) << 7) | static_cast<size_t>(data[9])) +
                ((data[5] & 0x10u) ? 10u : 0u);
        }
        StreamInfo st;
        st.index = 0;
        st.type = MediaType::Audio;
        st.codec = CodecId::Aac;
        int64_t sample_pos = 0;
        while (p + 7 <= size) {
            if (data[p] != 0xFF || (data[p + 1] & 0xF6u) != 0xF0u) break;
            const size_t min_hdr = (data[p + 1] & 1u) ? 7u : 9u;
            const uint8_t sr_idx = (data[p + 2] >> 2) & 0x0Fu;
            const uint8_t ch_cfg = static_cast<uint8_t>(((data[p + 2] & 1u) << 2) | ((data[p + 3] >> 6) & 3u));
            const size_t flen = ((static_cast<size_t>(data[p + 3] & 0x03u) << 11) |
                                 (static_cast<size_t>(data[p + 4]) << 3) |
                                 static_cast<size_t>((data[p + 5] >> 5) & 0x07u));
            if (sr_idx >= 13 || flen < min_hdr || flen > size - p) break;
            if (st.sample_rate == 0) {
                st.sample_rate = kRates[sr_idx];
                st.channels = (ch_cfg == 7u) ? 8u : (ch_cfg ? ch_cfg : 2u);
                st.time_base = {1, static_cast<int64_t>(st.sample_rate)};
            }
            const int64_t dur = (1024LL * 1000000LL) / st.sample_rate;
            Entry en;
            en.stream_index = 0;
            en.offset = p;
            en.size = flen;
            en.pts_us = (sample_pos * 1000000LL) / st.sample_rate;
            en.dts_us = en.pts_us;
            en.duration_us = dur;
            en.keyframe = true;
            index_.push_back(std::move(en));
            sample_pos += 1024;
            p += flen;
        }
        if (index_.empty() || st.sample_rate == 0) return false;
        duration_us_ = (sample_pos * 1000000LL) / st.sample_rate;
        st.duration_us = duration_us_;
        streams_.push_back(std::move(st));
        return true;
    }
};

// ============================================================================
// 12. MPEG-1/2/2.5 Layer III (.mp3) Elementary Stream Demuxer
// ============================================================================
class Mp3Demuxer final : public IndexedDemuxer {
public:
    ContainerId container() const override { return ContainerId::Mp3; }

    bool open(const uint8_t* data, size_t size) override {
        reset_index(data, size);
        if (!data || size < 24) return false;

        // Skip leading ID3v2 tag (with optional 10-byte footer)
        size_t start = 0;
        if (size >= 10 && std::memcmp(data, "ID3", 3) == 0 &&
            (data[6] & 0x80u) == 0 && (data[7] & 0x80u) == 0 &&
            (data[8] & 0x80u) == 0 && (data[9] & 0x80u) == 0) {
            start = 10u + ((static_cast<size_t>(data[6]) << 21) | (static_cast<size_t>(data[7]) << 14) |
                           (static_cast<size_t>(data[8]) << 7) | static_cast<size_t>(data[9])) +
                    ((data[5] & 0x10u) ? 10u : 0u);
        }
        // Strip trailing 128-byte ID3v1 tag if present
        size_t end = size;
        if (end >= start + 128u && std::memcmp(data + end - 128u, "TAG", 3) == 0) {
            end -= 128u;
        }
        if (start + 24u > end) return false;

        static constexpr uint16_t kBr[2][16] = {
            {0, 32, 40, 48, 56, 64, 80, 96, 112, 128, 160, 192, 224, 256, 320, 0},
            {0,  8, 16, 24, 32, 40, 48, 56,  64,  80,  96, 112, 128, 144, 160, 0},
        };
        static constexpr uint32_t kSr[3][4] = {
            {44100, 48000, 32000, 0},
            {22050, 24000, 16000, 0},
            {11025, 12000,  8000, 0},
        };

        auto parse_hdr = [&](size_t off, uint32_t& fbytes, uint32_t& sr, uint32_t& ch,
                             uint32_t& spf, uint8_t& ver, bool& has_crc) -> bool {
            if (off + 4u > end) return false;
            const uint8_t* h = data + off;
            if (h[0] != 0xFF || (h[1] & 0xE0u) != 0xE0u) return false;
            const uint8_t vb = (h[1] >> 3) & 3u;
            const uint8_t lb = (h[1] >> 1) & 3u;
            const uint8_t bi = (h[2] >> 4) & 0x0Fu;
            const uint8_t si = (h[2] >> 2) & 3u;
            if (vb == 1u || lb != 1u || bi == 0u || bi == 15u || si == 3u) return false;
            ver = (vb == 3u) ? 0u : ((vb == 2u) ? 1u : 2u);
            sr = kSr[ver][si];
            const uint32_t br = kBr[ver != 0u ? 1 : 0][bi];
            if (!sr || !br) return false;
            const uint32_t pad = (h[2] >> 1) & 1u;
            has_crc = (h[1] & 1u) == 0u;
            ch = (((h[3] >> 6) & 3u) == 3u) ? 1u : 2u;
            spf = (ver == 0u) ? 1152u : 576u;
            fbytes = ((ver == 0u ? 144000u : 72000u) * br) / sr + pad;
            return fbytes >= 24u && fbytes <= end - off;
        };

        // Locate first valid Layer III frame (require back-to-back sync when multiple frames exist)
        size_t p = start;
        const size_t scan_lim = std::min(end, start + 4096u);
        bool found = false;
        while (p + 24u <= scan_lim) {
            uint32_t fb = 0, sr = 0, ch = 0, spf = 0;
            uint8_t ver = 0;
            bool crc = false;
            if (parse_hdr(p, fb, sr, ch, spf, ver, crc)) {
                if (p + fb + 4u > end) { found = true; break; }
                uint32_t fb2 = 0, sr2 = 0, ch2 = 0, spf2 = 0;
                uint8_t ver2 = 0;
                bool crc2 = false;
                if (parse_hdr(p + fb, fb2, sr2, ch2, spf2, ver2, crc2) && sr2 == sr) {
                    found = true;
                    break;
                }
            }
            ++p;
        }
        if (!found) return false;

        StreamInfo st;
        st.index = 0;
        st.type = MediaType::Audio;
        st.codec = CodecId::Mp3;

        int64_t sample_pos = 0;
        bool checked_vbr = false;
        while (p + 4u <= end) {
            uint32_t fb = 0, sr = 0, ch = 0, spf = 0;
            uint8_t ver = 0;
            bool crc = false;
            if (!parse_hdr(p, fb, sr, ch, spf, ver, crc)) {
                // Allow brief resync over padding bytes
                ++p;
                continue;
            }
            if (!checked_vbr) {
                checked_vbr = true;
                st.sample_rate = sr;
                st.channels = ch;
                st.time_base = {1, static_cast<int64_t>(sr)};
                const size_t si_off = 4u + (crc ? 2u : 0u);
                const size_t si_sz = (ver == 0u) ? (ch == 1u ? 17u : 32u) : (ch == 1u ? 9u : 17u);
                const bool is_xing = (si_off + si_sz + 4u <= fb) &&
                    (std::memcmp(data + p + si_off + si_sz, "Xing", 4) == 0 ||
                     std::memcmp(data + p + si_off + si_sz, "Info", 4) == 0);
                const bool is_vbri = (fb >= 40u && std::memcmp(data + p + 36u, "VBRI", 4) == 0);
                if (is_xing || is_vbri) {
                    p += fb;
                    continue;
                }
            }
            if (sr != st.sample_rate) break;
            Entry en;
            en.stream_index = 0;
            en.offset = p;
            en.size = fb;
            en.pts_us = (sample_pos * 1000000LL) / st.sample_rate;
            en.dts_us = en.pts_us;
            en.duration_us = (static_cast<int64_t>(spf) * 1000000LL) / st.sample_rate;
            en.keyframe = true;
            index_.push_back(std::move(en));
            sample_pos += spf;
            p += fb;
        }
        if (index_.empty() || st.sample_rate == 0) return false;
        duration_us_ = (sample_pos * 1000000LL) / st.sample_rate;
        st.duration_us = duration_us_;
        streams_.push_back(std::move(st));
        return true;
    }
};

// ============================================================================
// 13. RIFF AVI Container Demuxer
// ============================================================================
class AviDemuxer final : public IndexedDemuxer {
public:
    ContainerId container() const override { return ContainerId::Avi; }

    bool open(const uint8_t* data, size_t size) override {
        reset_index(data, size);
        if (!data || size < 32 || std::memcmp(data, "RIFF", 4) != 0 || std::memcmp(data + 8, "AVI ", 4) != 0)
            return false;

        struct AviTrack {
            StreamInfo info;
            uint32_t   scale = 1;
            uint32_t   rate = 30;
            uint32_t   sample_size = 0;
            uint64_t   pos_units = 0; // frames for video/VBR, bytes for CBR audio
            uint32_t   chunk_num = 0;
        };
        std::vector<AviTrack> tracks;
        std::unordered_map<uint64_t, uint32_t> idx1_flags; // chunk offset relative to movi+4 (or absolute) -> flags
        size_t movi_body = 0, movi_end = 0;

        auto map_fourcc = [](const uint8_t f[4]) -> CodecId {
            char u[4]{};
            for (int i = 0; i < 4; ++i) {
                char c = static_cast<char>(f[i]);
                if (c >= 'a' && c <= 'z') c = static_cast<char>(c - 'a' + 'A');
                u[i] = c;
            }
            if (std::memcmp(u, "H264", 4) == 0 || std::memcmp(u, "AVC1", 4) == 0 || std::memcmp(u, "X264", 4) == 0)
                return CodecId::H264;
            if (std::memcmp(u, "HEVC", 4) == 0 || std::memcmp(u, "HVC1", 4) == 0) return CodecId::Hevc;
            if (std::memcmp(u, "VP80", 4) == 0) return CodecId::Vp8;
            if (std::memcmp(u, "VP90", 4) == 0) return CodecId::Vp9;
            if (std::memcmp(u, "AV01", 4) == 0) return CodecId::Av1;
            if (std::memcmp(u, "MJPG", 4) == 0 || std::memcmp(u, "JPEG", 4) == 0) return CodecId::Mjpeg;
            if (std::memcmp(u, "IV41", 4) == 0) return CodecId::Indeo4;
            if (std::memcmp(u, "XVID", 4) == 0 || std::memcmp(u, "DIVX", 4) == 0 ||
                std::memcmp(u, "DX50", 4) == 0 || std::memcmp(u, "MP4V", 4) == 0 ||
                std::memcmp(u, "FMP4", 4) == 0 || std::memcmp(u, "3IV2", 4) == 0)
                return CodecId::Mpeg4;
            if (std::memcmp(u, "MPG2", 4) == 0 || std::memcmp(u, "MPEG", 4) == 0 || std::memcmp(u, "M2V1", 4) == 0)
                return CodecId::Mpeg2;
            if (std::memcmp(u, "WVC1", 4) == 0 || std::memcmp(u, "WMV3", 4) == 0) return CodecId::Vc1;
            if (std::memcmp(u, "YUY2", 4) == 0) return CodecId::RawYuy2;
            if (std::memcmp(u, "I420", 4) == 0 || std::memcmp(u, "IYUV", 4) == 0) return CodecId::RawYuv420p;
            if (std::memcmp(u, "NV12", 4) == 0) return CodecId::RawNv12;
            return CodecId::Unknown;
        };

        auto parse_strl = [&](size_t b, size_t e) {
            AviTrack tr;
            tr.info.index = static_cast<uint32_t>(tracks.size());
            size_t p = b;
            while (p + 8 <= e) {
                const uint32_t csz = abi::rd_le32(data + p + 4);
                const size_t body = p + 8;
                const size_t avail = std::min<size_t>(csz, e - body);
                if (std::memcmp(data + p, "strh", 4) == 0 && avail >= 48) {
                    if (std::memcmp(data + body, "vids", 4) == 0) {
                        tr.info.type = MediaType::Video;
                        tr.info.codec = map_fourcc(data + body + 4);
                    } else if (std::memcmp(data + body, "auds", 4) == 0) {
                        tr.info.type = MediaType::Audio;
                    }
                    tr.scale = abi::rd_le32(data + body + 20);
                    tr.rate = abi::rd_le32(data + body + 24);
                    tr.sample_size = abi::rd_le32(data + body + 44);
                    if (tr.scale == 0) tr.scale = 1;
                    if (tr.rate == 0) tr.rate = 1;
                    if (tr.info.type == MediaType::Video) {
                        tr.info.fps = {static_cast<int64_t>(tr.rate), static_cast<int64_t>(tr.scale)};
                        tr.info.time_base = {static_cast<int64_t>(tr.scale), static_cast<int64_t>(tr.rate)};
                    }
                } else if (std::memcmp(data + p, "strf", 4) == 0) {
                    if (tr.info.type == MediaType::Video && avail >= 40) {
                        tr.info.width = abi::rd_le32(data + body + 4);
                        const int32_t bh = static_cast<int32_t>(abi::rd_le32(data + body + 8));
                        tr.info.height = static_cast<uint32_t>(bh < 0 ? -bh : bh);
                        const CodecId fc = map_fourcc(data + body + 16);
                        if (fc != CodecId::Unknown) tr.info.codec = fc;
                        else if (abi::rd_le32(data + body + 16) == 0u) {
                            const uint16_t bpp = abi::rd_le16(data + body + 14);
                            if (bpp == 24) tr.info.codec = CodecId::RawBgr24;
                            else if (bpp == 32) tr.info.codec = CodecId::RawBgra8;
                        }
                        if (avail > 40) tr.info.extradata.assign(data + body + 40, data + body + avail);
                    } else if (tr.info.type == MediaType::Audio && avail >= 16) {
                        uint16_t fmt = abi::rd_le16(data + body);
                        tr.info.channels = abi::rd_le16(data + body + 2);
                        tr.info.sample_rate = abi::rd_le32(data + body + 4);
                        tr.info.block_align = abi::rd_le16(data + body + 12);
                        tr.info.bits_per_sample = abi::rd_le16(data + body + 14);
                        if (fmt == 0xFFFEu && avail >= 40) fmt = abi::rd_le16(data + body + 24);
                        if (fmt == 1u) {
                            if (tr.info.bits_per_sample == 8) tr.info.codec = CodecId::PcmU8;
                            else if (tr.info.bits_per_sample == 16) tr.info.codec = CodecId::PcmS16LE;
                            else if (tr.info.bits_per_sample == 24) tr.info.codec = CodecId::PcmS24LE;
                            else if (tr.info.bits_per_sample == 32) tr.info.codec = CodecId::PcmS32LE;
                        } else if (fmt == 3u) {
                            tr.info.codec = (tr.info.bits_per_sample == 64) ? CodecId::PcmF64LE : CodecId::PcmF32LE;
                        } else if (fmt == 6u) {
                            tr.info.codec = CodecId::PcmAlaw;
                        } else if (fmt == 7u) {
                            tr.info.codec = CodecId::PcmMulaw;
                        } else if (fmt == 0x0011u) {
                            tr.info.codec = CodecId::AdpcmImaWav;
                        } else if (fmt == 0x0055u) {
                            tr.info.codec = CodecId::Mp3;
                        } else if (fmt == 0x00FFu || fmt == 0x706Du) {
                            tr.info.codec = CodecId::Aac;
                        }
                        if (tr.info.sample_rate > 0) tr.info.time_base = {1, static_cast<int64_t>(tr.info.sample_rate)};
                        if (avail >= 18) {
                            const uint16_t cb = abi::rd_le16(data + body + 16);
                            if (cb > 0 && 18u + cb <= avail)
                                tr.info.extradata.assign(data + body + 18, data + body + 18 + cb);
                        }
                    }
                } else if (std::memcmp(data + p, "strd", 4) == 0 && tr.info.extradata.empty() && avail > 0) {
                    tr.info.extradata.assign(data + body, data + body + avail);
                }
                p = body + avail + (avail & 1u);
            }
            tracks.push_back(std::move(tr));
        };

        // Parse top-level RIFF AVI chunks
        size_t p = 12;
        while (p + 8 <= size) {
            const uint32_t csz = abi::rd_le32(data + p + 4);
            const size_t body = p + 8;
            const size_t avail = std::min<size_t>(csz, size - body);
            if (std::memcmp(data + p, "LIST", 4) == 0 && avail >= 4) {
                if (std::memcmp(data + body, "hdrl", 4) == 0) {
                    size_t hp = body + 4;
                    const size_t he = body + avail;
                    while (hp + 8 <= he) {
                        const uint32_t hsz = abi::rd_le32(data + hp + 4);
                        const size_t hbody = hp + 8;
                        const size_t havail = std::min<size_t>(hsz, he - hbody);
                        if (std::memcmp(data + hp, "LIST", 4) == 0 && havail >= 4 &&
                            std::memcmp(data + hbody, "strl", 4) == 0) {
                            parse_strl(hbody + 4, hbody + havail);
                        }
                        hp = hbody + havail + (havail & 1u);
                    }
                } else if (std::memcmp(data + body, "movi", 4) == 0) {
                    movi_body = body + 4;
                    movi_end = body + avail;
                }
            } else if (std::memcmp(data + p, "idx1", 4) == 0) {
                for (size_t ip = body; ip + 16 <= body + avail; ip += 16) {
                    const uint32_t flags = abi::rd_le32(data + ip + 4);
                    const uint32_t off = abi::rd_le32(data + ip + 8);
                    idx1_flags[off] = flags;
                }
            }
            p = body + avail + (avail & 1u);
        }
        if (tracks.empty() || movi_body >= movi_end) return false;

        auto hex_digit = [](uint8_t c) -> int {
            if (c >= '0' && c <= '9') return c - '0';
            if (c >= 'a' && c <= 'f') return c - 'a' + 10;
            if (c >= 'A' && c <= 'F') return c - 'A' + 10;
            return -1;
        };

        auto scan_movi = [&](auto&& self, size_t b, size_t e) -> void {
            size_t mp = b;
            while (mp + 8 <= e) {
                const uint32_t csz = abi::rd_le32(data + mp + 4);
                const size_t body = mp + 8;
                const size_t avail = std::min<size_t>(csz, e - body);
                if (std::memcmp(data + mp, "LIST", 4) == 0 && avail >= 4 &&
                    std::memcmp(data + body, "rec ", 4) == 0) {
                    self(self, body + 4, body + avail);
                } else {
                    const int d0 = hex_digit(data[mp]);
                    const int d1 = hex_digit(data[mp + 1]);
                    const uint8_t t0 = data[mp + 2], t1 = data[mp + 3];
                    const bool is_media = (t0 == 'd' && (t1 == 'c' || t1 == 'b')) ||
                                          (t0 == 'w' && t1 == 'b');
                    if (d0 >= 0 && d1 >= 0 && is_media && avail > 0) {
                        const uint32_t tidx = static_cast<uint32_t>(d0 * 16 + d1);
                        if (tidx < tracks.size()) {
                            auto& tr = tracks[tidx];
                            Entry en;
                            en.stream_index = tidx;
                            en.offset = body;
                            en.size = avail;
                            const Rational tb{static_cast<int64_t>(tr.scale), static_cast<int64_t>(tr.rate)};
                            if (tr.info.type == MediaType::Video) {
                                en.pts_us = tb.to_us(static_cast<int64_t>(tr.pos_units));
                                en.dts_us = en.pts_us;
                                en.duration_us = tb.to_us(1);
                                ++tr.pos_units;
                            } else {
                                if (tr.sample_size > 0) {
                                    en.pts_us = tb.to_us(static_cast<int64_t>(tr.pos_units / tr.sample_size));
                                    en.duration_us = tb.to_us(static_cast<int64_t>(avail / tr.sample_size));
                                    tr.pos_units += avail;
                                } else if (tr.info.sample_rate > 0 && tr.info.block_align > 0 &&
                                           tr.info.codec != CodecId::Mp3 && tr.info.codec != CodecId::Aac) {
                                    const Rational atb{1, static_cast<int64_t>(tr.info.sample_rate)};
                                    en.pts_us = atb.to_us(static_cast<int64_t>(tr.pos_units / tr.info.block_align));
                                    en.duration_us = atb.to_us(static_cast<int64_t>(avail / tr.info.block_align));
                                    tr.pos_units += avail;
                                } else {
                                    en.pts_us = tb.to_us(static_cast<int64_t>(tr.pos_units));
                                    en.duration_us = tb.to_us(1);
                                    ++tr.pos_units;
                                }
                                en.dts_us = en.pts_us;
                            }
                            bool kf = (tr.info.type == MediaType::Audio || tr.chunk_num == 0);
                            if (!idx1_flags.empty()) {
                                const uint64_t rel_off = mp - (movi_body - 4u);
                                auto it = idx1_flags.find(rel_off);
                                if (it == idx1_flags.end()) it = idx1_flags.find(mp);
                                if (it != idx1_flags.end()) kf = (it->second & 0x10u) != 0u;
                            }
                            en.keyframe = kf;
                            duration_us_ = std::max(duration_us_, en.pts_us + en.duration_us);
                            index_.push_back(std::move(en));
                            ++tr.chunk_num;
                        }
                    }
                }
                mp = body + avail + (avail & 1u);
            }
        };
        scan_movi(scan_movi, movi_body, movi_end);
        if (index_.empty()) return false;
        for (auto& tr : tracks) {
            tr.info.duration_us = duration_us_;
            streams_.push_back(std::move(tr.info));
        }
        return true;
    }
};

// ============================================================================
// 14. MPEG-2 Transport Stream (.ts / .m2ts) Demuxer
// ============================================================================
class MpegTsDemuxer final : public IndexedDemuxer {
public:
    ContainerId container() const override { return ContainerId::MpegTs; }

    bool open(const uint8_t* data, size_t size) override {
        reset_index(data, size);
        if (!data || size < 377) return false;

        size_t pkt_stride = 0;
        size_t sync_off = 0;
        if (data[0] == 0x47 && data[188] == 0x47 && (size < 377 || data[376] == 0x47)) {
            pkt_stride = 188;
            sync_off = 0;
        } else if (size >= 389 && data[4] == 0x47 && data[196] == 0x47 && data[388] == 0x47) {
            pkt_stride = 192;
            sync_off = 4;
        } else {
            return false;
        }

        uint16_t pmt_pid = 0xFFFFu;
        struct PesState {
            uint32_t stream_index = 0;
            bool     active = false;
            int64_t  pts_us = kNoPts;
            int64_t  dts_us = kNoPts;
            bool     random_access = false;
            std::vector<uint8_t> buf;
        };
        std::unordered_map<uint16_t, PesState> pid_map;

        auto read_pts33 = [](const uint8_t* b) -> int64_t {
            const uint64_t p = (static_cast<uint64_t>(b[0] & 0x0Eu) << 29) |
                               (static_cast<uint64_t>(b[1]) << 22) |
                               (static_cast<uint64_t>(b[2] & 0xFEu) << 14) |
                               (static_cast<uint64_t>(b[3]) << 7) |
                               (static_cast<uint64_t>(b[4]) >> 1);
            return static_cast<int64_t>((p * 100ULL) / 9ULL); // 90 kHz -> microseconds
        };

        auto flush_pes = [&](PesState& ps) {
            if (!ps.active || ps.buf.empty()) { ps.buf.clear(); ps.active = false; return; }
            Entry en;
            en.stream_index = ps.stream_index;
            en.pts_us = ps.pts_us;
            en.dts_us = (ps.dts_us != kNoPts) ? ps.dts_us : ps.pts_us;
            en.keyframe = ps.random_access || (streams_[ps.stream_index].type == MediaType::Audio);
            en.inline_data = std::move(ps.buf);
            ps.buf.clear();
            ps.active = false;

            // Probe audio stream parameters from first audio packet if not yet known
            auto& st = streams_[ps.stream_index];
            if (st.type == MediaType::Audio && st.sample_rate == 0 && en.inline_data.size() >= 7) {
                const uint8_t* d = en.inline_data.data();
                if (st.codec == CodecId::Aac && d[0] == 0xFF && (d[1] & 0xF6u) == 0xF0u) {
                    static constexpr uint32_t kAacSr[13] = {
                        96000,88200,64000,48000,44100,32000,24000,22050,16000,12000,11025,8000,7350
                    };
                    const uint8_t si = (d[2] >> 2) & 0x0Fu;
                    const uint8_t cc = static_cast<uint8_t>(((d[2] & 1u) << 2) | ((d[3] >> 6) & 3u));
                    if (si < 13) {
                        st.sample_rate = kAacSr[si];
                        st.channels = (cc == 7u) ? 8u : (cc ? cc : 2u);
                    }
                } else if (st.codec == CodecId::Mp3 && d[0] == 0xFF && (d[1] & 0xE0u) == 0xE0u) {
                    static constexpr uint32_t kMp3Sr[3][4] = {
                        {44100,48000,32000,0},{22050,24000,16000,0},{11025,12000,8000,0}
                    };
                    const uint8_t vb = (d[1] >> 3) & 3u;
                    const uint8_t si = (d[2] >> 2) & 3u;
                    if (vb != 1u && si < 3u) {
                        const uint8_t v = (vb == 3u) ? 0u : ((vb == 2u) ? 1u : 2u);
                        st.sample_rate = kMp3Sr[v][si];
                        st.channels = (((d[3] >> 6) & 3u) == 3u) ? 1u : 2u;
                    }
                }
            }
            // Split concatenated ADTS AAC frames within a single PES payload so every packet is 1 AU
            if (st.codec == CodecId::Aac && en.inline_data.size() >= 7 &&
                en.inline_data[0] == 0xFF && (en.inline_data[1] & 0xF6u) == 0xF0u) {
                const uint32_t sr = st.sample_rate ? st.sample_rate : 48000u;
                const int64_t frame_dur = (1024LL * 1000000LL) / sr;
                size_t ap = 0;
                int64_t fidx = 0;
                bool emitted = false;
                while (ap + 7u <= en.inline_data.size()) {
                    const uint8_t* ad = en.inline_data.data() + ap;
                    if (ad[0] != 0xFF || (ad[1] & 0xF6u) != 0xF0u) break;
                    const size_t min_h = (ad[1] & 1u) ? 7u : 9u;
                    const size_t flen = ((static_cast<size_t>(ad[3] & 0x03u) << 11) |
                                         (static_cast<size_t>(ad[4]) << 3) |
                                         static_cast<size_t>((ad[5] >> 5) & 0x07u));
                    if (flen < min_h || flen > en.inline_data.size() - ap) break;
                    Entry sub;
                    sub.stream_index = en.stream_index;
                    sub.pts_us = (en.pts_us != kNoPts) ? (en.pts_us + fidx * frame_dur) : kNoPts;
                    sub.dts_us = sub.pts_us;
                    sub.duration_us = frame_dur;
                    sub.keyframe = true;
                    sub.inline_data.assign(ad, ad + flen);
                    index_.push_back(std::move(sub));
                    ap += flen;
                    ++fidx;
                    emitted = true;
                }
                if (emitted) return;
            }
            index_.push_back(std::move(en));
        };

        auto map_ts_stream = [](uint8_t stype, MediaType& mt, CodecId& cid) -> bool {
            switch (stype) {
            case 0x01: case 0x02: mt = MediaType::Video; cid = CodecId::Mpeg2; return true;
            case 0x03: case 0x04: mt = MediaType::Audio; cid = CodecId::Mp3;   return true;
            case 0x0F:            mt = MediaType::Audio; cid = CodecId::Aac;   return true;
            case 0x10:            mt = MediaType::Video; cid = CodecId::Mpeg4; return true;
            case 0x1B:            mt = MediaType::Video; cid = CodecId::H264;  return true;
            case 0x24:            mt = MediaType::Video; cid = CodecId::Hevc;  return true;
            case 0xEA:            mt = MediaType::Video; cid = CodecId::Vc1;   return true;
            default: return false;
            }
        };

        for (size_t off = 0; off + pkt_stride <= size; off += pkt_stride) {
            const uint8_t* pkt = data + off + sync_off;
            if (pkt[0] != 0x47) continue;
            const bool pusi = (pkt[1] & 0x40u) != 0u;
            const uint16_t pid = static_cast<uint16_t>(((pkt[1] & 0x1Fu) << 8) | pkt[2]);
            const uint8_t afc = (pkt[3] >> 4) & 3u;
            if (afc == 0u || afc == 2u) continue; // no payload

            size_t pos = 4;
            bool rai = false;
            if (afc == 3u) {
                const uint8_t afl = pkt[4];
                if (afl >= 1u && pos + 1u < 188u) rai = (pkt[5] & 0x40u) != 0u;
                pos += 1u + afl;
                if (pos >= 188u) continue;
            }

            if (pid == 0x0000u && pusi) { // PAT
                const uint8_t ptr = pkt[pos++];
                pos += ptr;
                if (pos + 8u > 188u || pkt[pos] != 0x00u) continue;
                const uint16_t slen = static_cast<uint16_t>(((pkt[pos + 1] & 0x0Fu) << 8) | pkt[pos + 2]);
                const size_t send = std::min<size_t>(188u, pos + 3u + slen);
                if (send < pos + 12u) continue;
                for (size_t sp = pos + 8u; sp + 4u <= send - 4u; sp += 4u) {
                    const uint16_t prog = abi::rd_be16(pkt + sp);
                    const uint16_t epid = static_cast<uint16_t>(((pkt[sp + 2] & 0x1Fu) << 8) | pkt[sp + 3]);
                    if (prog != 0u && pmt_pid == 0xFFFFu) {
                        pmt_pid = epid;
                        break;
                    }
                }
            } else if (pid == pmt_pid && pusi) { // PMT
                const uint8_t ptr = pkt[pos++];
                pos += ptr;
                if (pos + 12u > 188u || pkt[pos] != 0x02u) continue;
                const uint16_t slen = static_cast<uint16_t>(((pkt[pos + 1] & 0x0Fu) << 8) | pkt[pos + 2]);
                const size_t send = std::min<size_t>(188u, pos + 3u + slen);
                if (send < pos + 16u) continue;
                const uint16_t pilen = static_cast<uint16_t>(((pkt[pos + 10] & 0x0Fu) << 8) | pkt[pos + 11]);
                size_t sp = pos + 12u + pilen;
                while (sp + 5u <= send - 4u) {
                    const uint8_t stype = pkt[sp];
                    const uint16_t epid = static_cast<uint16_t>(((pkt[sp + 1] & 0x1Fu) << 8) | pkt[sp + 2]);
                    const uint16_t eslen = static_cast<uint16_t>(((pkt[sp + 3] & 0x0Fu) << 8) | pkt[sp + 4]);
                    sp += 5u + eslen;
                    if (pid_map.find(epid) == pid_map.end()) {
                        MediaType mt = MediaType::Unknown;
                        CodecId cid = CodecId::Unknown;
                        if (map_ts_stream(stype, mt, cid)) {
                            StreamInfo st;
                            st.index = static_cast<uint32_t>(streams_.size());
                            st.track_id = epid;
                            st.type = mt;
                            st.codec = cid;
                            st.time_base = {1, 90000};
                            streams_.push_back(std::move(st));
                            PesState ps{};
                            ps.stream_index = streams_.back().index;
                            pid_map.emplace(epid, std::move(ps));
                        }
                    }
                }
            } else {
                auto it = pid_map.find(pid);
                if (it == pid_map.end()) continue;
                auto& ps = it->second;
                if (pusi) {
                    flush_pes(ps);
                    // Parse PES packet start code 00 00 01 <stream_id>
                    if (pos + 9u <= 188u && pkt[pos] == 0x00 && pkt[pos + 1] == 0x00 && pkt[pos + 2] == 0x01) {
                        const uint8_t pts_dts = (pkt[pos + 7] >> 6) & 3u;
                        const uint8_t hlen = pkt[pos + 8];
                        ps.pts_us = kNoPts;
                        ps.dts_us = kNoPts;
                        if ((pts_dts == 2u || pts_dts == 3u) && pos + 14u <= 188u) {
                            ps.pts_us = read_pts33(pkt + pos + 9u);
                        }
                        if (pts_dts == 3u && pos + 19u <= 188u) {
                            ps.dts_us = read_pts33(pkt + pos + 14u);
                        }
                        const size_t hdr_total = 9u + hlen;
                        if (pos + hdr_total <= 188u) {
                            pos += hdr_total;
                            ps.active = true;
                            ps.random_access = rai;
                            if (pos < 188u) ps.buf.insert(ps.buf.end(), pkt + pos, pkt + 188u);
                        }
                    }
                } else if (ps.active && pos < 188u) {
                    if (ps.buf.size() < 4u * 1024u * 1024u) {
                        ps.buf.insert(ps.buf.end(), pkt + pos, pkt + 188u);
                    }
                }
            }
        }
        for (auto& kv : pid_map) flush_pes(kv.second);
        if (streams_.empty() || index_.empty()) return false;

        int64_t min_pts = INT64_MAX, max_pts = INT64_MIN;
        for (const auto& en : index_) {
            if (en.pts_us != kNoPts) {
                if (en.pts_us < min_pts) min_pts = en.pts_us;
                if (en.pts_us > max_pts) max_pts = en.pts_us;
            }
        }
        if (min_pts != INT64_MAX) {
            for (auto& en : index_) {
                if (en.pts_us != kNoPts) en.pts_us -= min_pts;
                if (en.dts_us != kNoPts) en.dts_us -= min_pts;
            }
            duration_us_ = (max_pts > min_pts) ? (max_pts - min_pts) : 0;
        }
        for (auto& st : streams_) st.duration_us = duration_us_;
        return true;
    }
};

// Generic factory: auto-detects container and opens the matching demuxer.
inline std::unique_ptr<Demuxer> open_demuxer(const uint8_t* data, size_t size) {
    std::unique_ptr<Demuxer> d;
    switch (detect_container(data, size)) {
    case ContainerId::Wav:    d = std::make_unique<WavDemuxer>(); break;
    case ContainerId::Aiff:   d = std::make_unique<AiffDemuxer>(); break;
    case ContainerId::Au:     d = std::make_unique<AuDemuxer>(); break;
    case ContainerId::Mp4:    d = std::make_unique<Mp4Demuxer>(); break;
    case ContainerId::Webm:   d = std::make_unique<WebmDemuxer>(); break;
    case ContainerId::Ogg:    d = std::make_unique<OggDemuxer>(); break;
    case ContainerId::Ivf:    d = std::make_unique<IvfDemuxer>(); break;
    case ContainerId::Flac:   d = std::make_unique<FlacDemuxer>(); break;
    case ContainerId::Adts:   d = std::make_unique<AdtsDemuxer>(); break;
    case ContainerId::Mp3:    d = std::make_unique<Mp3Demuxer>(); break;
    case ContainerId::Avi:    d = std::make_unique<AviDemuxer>(); break;
    case ContainerId::MpegTs: d = std::make_unique<MpegTsDemuxer>(); break;
    case ContainerId::Mjpeg:  d = std::make_unique<MjpegDemuxer>(); break;
    case ContainerId::AnnexB: d = std::make_unique<AnnexBDemuxer>(); break;
    default: return nullptr;
    }
    if (!d->open(data, size)) return nullptr;
    return d;
}

} // namespace media
