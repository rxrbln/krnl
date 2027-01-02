// Central system-wide media codec multiplexer (audio, video with auto GPU/DRM HW decode + SW fallback, images & plugins)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "media/codec_mux.h"
#include "media/audio.h"
#include "media/demux.h"
#include "media/image.h"
#include "media/video.h"

#include "abi/audio.h"
#include "abi/endian.h"

#if defined(KRNL_HAVE_SNDSYNTH) || !__STDC_HOSTED__
#include "snd/synth_plugin.h"
#define KRNL_MEDIA_MUX_SYNTH 1
#endif

#if !__STDC_HOSTED__
#include "common/video.h"
#include "libc/dirent.h"
#include "libc/dlfcn.h"
#include "usr/usr.h"
#define KRNL_MEDIA_MUX_DRM_HW 1
#else
#include <dirent.h>
#include <dlfcn.h>
#endif

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace media {

namespace {

constexpr uint64_t kMaxImagePixels = 64ULL * 1024u * 1024u;
constexpr size_t   kMaxFileBytes   = 512u * 1024u * 1024u;

void copy_str(char* dst, size_t cap, const char* src) {
    if (!dst || cap == 0) return;
    if (!src) { dst[0] = '\0'; return; }
    size_t n = std::strlen(src);
    if (n >= cap) n = cap - 1;
    std::memcpy(dst, src, n);
    dst[n] = '\0';
}

const char* file_extension(const char* path) {
    if (!path) return nullptr;
    const char* dot = nullptr;
    for (const char* p = path; *p; ++p) {
        if (*p == '/' || *p == '\\') dot = nullptr;
        else if (*p == '.') dot = p + 1;
    }
    return dot;
}

[[maybe_unused]] bool ext_eq_ci(const char* ext, const char* want) {
    if (!ext || !want) return false;
    while (*ext && *want) {
        if (std::tolower(static_cast<unsigned char>(*ext)) != std::tolower(static_cast<unsigned char>(*want)))
            return false;
        ++ext;
        ++want;
    }
    return *ext == '\0' && *want == '\0';
}

bool read_file_bytes(const char* path, std::vector<uint8_t>& out) {
    out.clear();
    if (!path || !path[0]) return false;
    FILE* f = std::fopen(path, "rb");
    if (!f) return false;
    uint8_t chunk[16384];
    bool ok = true;
    for (;;) {
        const size_t r = std::fread(chunk, 1, sizeof(chunk), f);
        if (r == 0) {
            if (std::ferror(f)) ok = false;
            break;
        }
        if (out.size() > kMaxFileBytes - r) { ok = false; break; }
        out.insert(out.end(), chunk, chunk + r);
    }
    std::fclose(f);
    if (!ok) out.clear();
    return ok && !out.empty();
}

bool valid_dims(uint32_t w, uint32_t h) {
    return w > 0 && h > 0 && w <= 16384u && h <= 16384u &&
           static_cast<uint64_t>(w) * static_cast<uint64_t>(h) <= kMaxImagePixels;
}

bool codec_is_lossless(CodecId c) {
    switch (c) {
    case CodecId::PcmU8:
    case CodecId::PcmS8:
    case CodecId::PcmS16LE:
    case CodecId::PcmS16BE:
    case CodecId::PcmS24LE:
    case CodecId::PcmS24BE:
    case CodecId::PcmS32LE:
    case CodecId::PcmS32BE:
    case CodecId::PcmF32LE:
    case CodecId::PcmF32BE:
    case CodecId::PcmF64LE:
    case CodecId::PcmF64BE:
    case CodecId::Flac:
        return true;
    default:
        return false;
    }
}

bool codec_is_float(CodecId c) {
    switch (c) {
    case CodecId::PcmF32LE:
    case CodecId::PcmF32BE:
    case CodecId::PcmF64LE:
    case CodecId::PcmF64BE:
    case CodecId::Aac:
    case CodecId::Opus:
    case CodecId::Vorbis:
    case CodecId::Mp3:
        return true;
    default:
        return false;
    }
}

uint32_t normalize_pcm_bits(uint32_t bits) {
    if (bits == 0) return 16u;
    if (bits <= 8u) return 8u;
    if (bits <= 16u) return 16u;
    if (bits <= 24u) return 24u;
    return 32u;
}

uint32_t default_bits_for_codec(CodecId c, uint32_t stream_bps) {
    if (stream_bps > 0) return normalize_pcm_bits(stream_bps);
    switch (c) {
    case CodecId::PcmU8:
    case CodecId::PcmS8:
        return 8u;
    case CodecId::PcmS24LE:
    case CodecId::PcmS24BE:
        return 24u;
    case CodecId::PcmS32LE:
    case CodecId::PcmS32BE:
    case CodecId::PcmF32LE:
    case CodecId::PcmF32BE:
    case CodecId::PcmF64LE:
    case CodecId::PcmF64BE:
        return 32u;
    default:
        return 16u;
    }
}

void fill_audio_info(const Demuxer& demuxer, const StreamInfo& st, KrnlAudioInfo& out) {
    out = KrnlAudioInfo{};
    copy_str(out.container, sizeof(out.container), container_name(demuxer.container()));
    copy_str(out.codec, sizeof(out.codec), codec_name(st.codec));
    out.sample_rate = st.sample_rate;
    out.channels = st.channels;
    out.bits_per_sample = default_bits_for_codec(st.codec, st.bits_per_sample);
    out.duration_us = st.duration_us ? st.duration_us : demuxer.duration_us();
    out.flags = (codec_is_lossless(st.codec) ? kKrnlAudioLossless : 0u) |
                (codec_is_float(st.codec) ? kKrnlAudioFloat : 0u);
}

void fill_video_info(const Demuxer& demuxer, const StreamInfo& st, bool hw, KrnlVideoInfo& out) {
    out = KrnlVideoInfo{};
    copy_str(out.container, sizeof(out.container), container_name(demuxer.container()));
    copy_str(out.codec, sizeof(out.codec), codec_name(st.codec));
    out.width = st.width;
    out.height = st.height;
    out.fps_num = st.fps.num > 0 ? static_cast<uint32_t>(st.fps.num) : 0u;
    out.fps_den = st.fps.den > 0 ? static_cast<uint32_t>(st.fps.den) : 1u;
    out.hw_accelerated = hw ? 1u : 0u;
    out.duration_us = st.duration_us ? st.duration_us : demuxer.duration_us();
}

bool want_big_endian(uint32_t pcm_flags) {
    const uint32_t end = pcm_flags & kKrnlPcmEndianMask;
    if (end == kKrnlPcmLittleEndian) return false;
    if (end == kKrnlPcmBigEndian) return true;
#if defined(__BYTE_ORDER__) && __BYTE_ORDER__ == __ORDER_BIG_ENDIAN__
    return true;
#else
    return false;
#endif
}

inline void pack_s32_sample(uint8_t* dst, int32_t s32, uint32_t out_bits, bool be) {
    const uint32_t u = static_cast<uint32_t>(s32);
    if (out_bits == 8u) {
        // Signed MSB-aligned int32 -> unsigned 8-bit [0..255]
        dst[0] = static_cast<uint8_t>((u >> 24) ^ 0x80u);
    } else if (out_bits == 16u) {
        const uint16_t v = static_cast<uint16_t>(u >> 16);
        if (be) abi::wr_be16(dst, v);
        else abi::wr_le16(dst, v);
    } else if (out_bits == 24u) {
        const uint32_t v = u >> 8;
        if (be) {
            dst[0] = static_cast<uint8_t>((v >> 16) & 0xFFu);
            dst[1] = static_cast<uint8_t>((v >> 8) & 0xFFu);
            dst[2] = static_cast<uint8_t>(v & 0xFFu);
        } else {
            dst[0] = static_cast<uint8_t>(v & 0xFFu);
            dst[1] = static_cast<uint8_t>((v >> 8) & 0xFFu);
            dst[2] = static_cast<uint8_t>((v >> 16) & 0xFFu);
        }
    } else {
        if (be) abi::wr_be32(dst, u);
        else abi::wr_le32(dst, u);
    }
}

inline void pack_f32_sample(uint8_t* dst, float v, uint32_t out_bits, uint32_t pcm_flags, bool be) {
    if (!std::isfinite(v)) v = 0.0f;
    if (pcm_flags & kKrnlPcmFloat) {
        uint32_t bits = 0;
        std::memcpy(&bits, &v, 4);
        if (be) abi::wr_be32(dst, bits);
        else abi::wr_le32(dst, bits);
        return;
    }
    const double d = std::clamp<double>(static_cast<double>(v), -1.0, 1.0);
    if (out_bits == 8u) {
        const int32_t s = static_cast<int32_t>(std::llround(d * 127.0 + 128.0));
        dst[0] = static_cast<uint8_t>(std::clamp<int32_t>(s, 0, 255));
    } else if (out_bits == 16u) {
        const double scaled = d * (d >= 0.0 ? 32767.0 : 32768.0);
        const int32_t s = static_cast<int32_t>(std::clamp<int64_t>(std::llround(scaled), -32768, 32767));
        const uint16_t u = static_cast<uint16_t>(static_cast<int16_t>(s));
        if (be) abi::wr_be16(dst, u);
        else abi::wr_le16(dst, u);
    } else if (out_bits == 24u) {
        const double scaled = d * (d >= 0.0 ? 8388607.0 : 8388608.0);
        const int32_t s = static_cast<int32_t>(std::clamp<int64_t>(std::llround(scaled), -8388608, 8388607));
        const uint32_t u = static_cast<uint32_t>(s);
        if (be) {
            dst[0] = static_cast<uint8_t>((u >> 16) & 0xFFu);
            dst[1] = static_cast<uint8_t>((u >> 8) & 0xFFu);
            dst[2] = static_cast<uint8_t>(u & 0xFFu);
        } else {
            dst[0] = static_cast<uint8_t>(u & 0xFFu);
            dst[1] = static_cast<uint8_t>((u >> 8) & 0xFFu);
            dst[2] = static_cast<uint8_t>((u >> 16) & 0xFFu);
        }
    } else {
        const double scaled = d * (d >= 0.0 ? 2147483647.0 : 2147483648.0);
        const int32_t s = static_cast<int32_t>(std::clamp<int64_t>(std::llround(scaled), INT32_MIN, INT32_MAX));
        const uint32_t u = static_cast<uint32_t>(s);
        if (be) abi::wr_be32(dst, u);
        else abi::wr_le32(dst, u);
    }
}

// ============================================================================
// 1. lib/media Container + AudioDecoder Streaming Adapter
// ============================================================================
class MediaAudioStream final : public AudioStream {
public:
    bool open(std::vector<uint8_t>&& bytes) {
        buf_ = std::move(bytes);
        demuxer_ = open_demuxer(buf_.data(), buf_.size());
        if (!demuxer_) return false;
        audio_idx_ = demuxer_->find_stream(MediaType::Audio);
        if (audio_idx_ < 0) return false;
        const auto& ss = demuxer_->streams();
        if (static_cast<size_t>(audio_idx_) >= ss.size()) return false;
        const StreamInfo& st = ss[static_cast<size_t>(audio_idx_)];
        decoder_ = MediaCodecMux::instance().create_audio_decoder_auto(st);
        if (!decoder_) return false;

        fill_audio_info(*demuxer_, st, info_);
        fifo_.clear();
        fifo_pos_ = 0;
        fifo_s32_.clear();
        fifo_s32_pos_ = 0;
        s32_capable_ = (info_.flags & kKrnlAudioFloat) == 0 && (info_.flags & kKrnlAudioLossless) != 0;

        if (info_.sample_rate == 0 || info_.channels == 0) {
            if (!refill_f32()) return false;
        }
        return info_.sample_rate > 0 && info_.channels > 0;
    }

    size_t read_f32(float* dst, size_t max_frames) override {
        if (!dst || max_frames == 0 || info_.channels == 0) return 0;
        const uint32_t ch = info_.channels;
        size_t written = 0;
        while (written < max_frames) {
            const size_t avail_samples = (fifo_pos_ <= fifo_.size()) ? (fifo_.size() - fifo_pos_) : 0;
            const size_t avail_frames = avail_samples / ch;
            if (avail_frames > 0) {
                const size_t take = std::min(max_frames - written, avail_frames);
                std::memcpy(dst + written * ch, fifo_.data() + fifo_pos_, take * ch * sizeof(float));
                fifo_pos_ += take * ch;
                written += take;
                if (fifo_pos_ >= fifo_.size()) {
                    fifo_.clear();
                    fifo_pos_ = 0;
                }
                continue;
            }
            if (!refill_f32()) break;
        }
        return written;
    }

    size_t read_s32(int32_t* dst, size_t max_frames) override {
        if (!s32_capable_ || !dst || max_frames == 0 || info_.channels == 0) return 0;
        // If float fifo already holds prefetched samples (e.g. from headerless probe), drain via f32 instead.
        if (fifo_pos_ < fifo_.size()) return 0;
        const uint32_t ch = info_.channels;
        size_t written = 0;
        while (written < max_frames) {
            const size_t avail_samples = (fifo_s32_pos_ <= fifo_s32_.size()) ? (fifo_s32_.size() - fifo_s32_pos_) : 0;
            const size_t avail_frames = avail_samples / ch;
            if (avail_frames > 0) {
                const size_t take = std::min(max_frames - written, avail_frames);
                std::memcpy(dst + written * ch, fifo_s32_.data() + fifo_s32_pos_, take * ch * sizeof(int32_t));
                fifo_s32_pos_ += take * ch;
                written += take;
                if (fifo_s32_pos_ >= fifo_s32_.size()) {
                    fifo_s32_.clear();
                    fifo_s32_pos_ = 0;
                }
                continue;
            }
            if (!refill_s32()) break;
        }
        return written;
    }

protected:
    bool seek_stream_us(int64_t pts_us) override {
        if (!demuxer_) return false;
        fifo_.clear();
        fifo_pos_ = 0;
        fifo_s32_.clear();
        fifo_s32_pos_ = 0;
        if (decoder_) decoder_->reset();
        return demuxer_->seek_us(pts_us);
    }

private:
    bool refill_f32() {
        Packet pkt;
        AudioFrame frame;
        while (demuxer_->read_packet(pkt)) {
            if (static_cast<int>(pkt.stream_index) != audio_idx_) continue;
            if (!decoder_->decode(pkt, frame) || !frame.valid()) continue;
            if (info_.sample_rate == 0) info_.sample_rate = frame.sample_rate;
            if (info_.channels == 0) info_.channels = frame.channels;
            if (frame.channels != info_.channels || frame.sample_rate != info_.sample_rate) {
                AudioFrame converted;
                AudioResampler::convert(frame, info_.sample_rate, info_.channels, 1.0f, converted);
                fifo_ = std::move(converted.samples);
            } else {
                fifo_ = std::move(frame.samples);
            }
            fifo_pos_ = 0;
            return !fifo_.empty();
        }
        return false;
    }

    bool refill_s32() {
        Packet pkt;
        std::vector<int32_t> tmp;
        uint32_t rate = 0, ch = 0, bits = 0;
        while (demuxer_->read_packet(pkt)) {
            if (static_cast<int>(pkt.stream_index) != audio_idx_) continue;
            if (!decoder_->decode_s32(pkt, tmp, rate, ch, bits) || tmp.empty()) {
                s32_capable_ = false;
                return false;
            }
            if (rate != info_.sample_rate || ch != info_.channels) {
                s32_capable_ = false;
                return false;
            }
            if (bits > 0) info_.bits_per_sample = normalize_pcm_bits(bits);
            fifo_s32_ = std::move(tmp);
            fifo_s32_pos_ = 0;
            return !fifo_s32_.empty();
        }
        return false;
    }

    std::vector<uint8_t>          buf_;
    std::unique_ptr<Demuxer>      demuxer_;
    std::unique_ptr<AudioDecoder> decoder_;
    int                           audio_idx_ = -1;
    bool                          s32_capable_ = false;
    std::vector<float>            fifo_;
    size_t                        fifo_pos_ = 0;
    std::vector<int32_t>          fifo_s32_;
    size_t                        fifo_s32_pos_ = 0;
};

#ifdef KRNL_MEDIA_MUX_SYNTH
// ============================================================================
// 2. Standard MIDI File (.mid) Streaming Synthesizer via libsndsynth
// ============================================================================
class MidiAudioStream final : public AudioStream {
public:
    ~MidiAudioStream() override { cleanup(); }

    static bool probe(const uint8_t* data, size_t size) {
        return data && size >= 14 && std::memcmp(data, "MThd", 4) == 0 && abi::rd_be32(data + 4) >= 6;
    }

    bool open(std::vector<uint8_t>&& bytes, const char* sf2_path) {
        cleanup();
        buf_ = std::move(bytes);
        if (!probe(buf_.data(), buf_.size())) return false;
        const uint32_t hdr_len = abi::rd_be32(buf_.data() + 4);
        if (hdr_len > buf_.size() - 8u) return false;
        const uint16_t ntracks = abi::rd_be16(buf_.data() + 10);
        div_ = abi::rd_be16(buf_.data() + 12);
        if (!ntracks || (div_ & 0x8000u) || !div_) return false;

        ops_ = krnl_load_synth_plugin();
        if (!ops_) return false;

        constexpr uint32_t kRate = 44100u;
        bank_ = ops_->sf2_load(sf2_path);
        synth_ = ops_->midi_create(kRate, bank_);
        if (!synth_) { cleanup(); return false; }

        size_t off = 8u + static_cast<size_t>(hdr_len);
        while (off <= buf_.size() && buf_.size() - off >= 8u && tracks_.size() < 64 && tracks_.size() < ntracks) {
            const uint32_t clen = abi::rd_be32(buf_.data() + off + 4u);
            if (clen > buf_.size() - off - 8u) break;
            if (std::memcmp(buf_.data() + off, "MTrk", 4) == 0) {
                Track t{};
                t.data = buf_.data() + off + 8u;
                t.pos = 0;
                t.end = clen;
                t.done = (clen == 0);
                if (!t.done) t.next_tick = rd_vlq(t.data, t.pos, t.end);
                tracks_.push_back(t);
            }
            off += 8u + static_cast<size_t>(clen);
        }
        if (tracks_.empty()) { cleanup(); return false; }

        copy_str(info_.container, sizeof(info_.container), "midi");
        copy_str(info_.codec, sizeof(info_.codec), bank_ ? "midi_sf2" : "midi_opl3");
        info_.sample_rate = kRate;
        info_.channels = 2;
        info_.bits_per_sample = 16;
        info_.duration_us = 0;
        info_.flags = kKrnlAudioSynthesized;
        tempo_us_ = 500000u;
        cur_tick_ = 0;
        frac_us_ = 0;
        pending_frames_ = 0;
        tail_left_ = kRate;
        eof_events_ = false;
        return true;
    }

    size_t read_f32(float* dst, size_t max_frames) override {
        if (!dst || max_frames == 0 || !synth_) return 0;
        size_t written = 0;
        int16_t tmp[512 * 2];
        while (written < max_frames) {
            if (pending_frames_ > 0) {
                const size_t n = std::min<size_t>({max_frames - written, static_cast<size_t>(pending_frames_), 512u});
                ops_->midi_render(synth_, tmp, n);
                for (size_t i = 0; i < n * 2; ++i)
                    dst[(written * 2) + i] = static_cast<float>(tmp[i]) / 32768.0f;
                written += n;
                pending_frames_ -= n;
                continue;
            }
            if (eof_events_) {
                if (tail_left_ == 0 || ops_->midi_silent(synth_)) break;
                const size_t n = std::min<size_t>({max_frames - written, tail_left_, 512u});
                pending_frames_ = n;
                tail_left_ -= n;
                continue;
            }
            if (!step_events()) eof_events_ = true;
        }
        return written;
    }

private:
    struct Track {
        const uint8_t* data = nullptr;
        size_t   pos = 0;
        size_t   end = 0;
        uint64_t next_tick = 0;
        uint8_t  running = 0;
        bool     done = true;
    };

    static uint32_t rd_vlq(const uint8_t* p, size_t& at, size_t end) {
        uint32_t v = 0;
        for (int i = 0; i < 4 && at < end; ++i) {
            const uint8_t b = p[at++];
            v = (v << 7) | (b & 0x7Fu);
            if (!(b & 0x80u)) break;
        }
        return v;
    }

    bool step_events() {
        for (;;) {
            size_t best = tracks_.size();
            for (size_t i = 0; i < tracks_.size(); ++i)
                if (!tracks_[i].done && (best == tracks_.size() || tracks_[i].next_tick < tracks_[best].next_tick))
                    best = i;
            if (best == tracks_.size()) return false;

            Track& t = tracks_[best];
            if (t.next_tick > cur_tick_) {
                const uint64_t dt_ticks = std::min<uint64_t>(t.next_tick - cur_tick_, 10000000ULL);
                const uint64_t dt_us = (dt_ticks * tempo_us_) / div_;
                cur_tick_ = t.next_tick;
                const uint64_t max_us = 60ULL * 1000000ULL;
                const uint64_t clamped_us = std::min(dt_us, max_us);
                const uint64_t total = clamped_us * info_.sample_rate + frac_us_;
                pending_frames_ = total / 1000000ULL;
                frac_us_ = total % 1000000ULL;
                if (pending_frames_ > 0) return true;
            }
            if (t.pos >= t.end) { t.done = true; continue; }

            uint8_t status = t.data[t.pos];
            if (status & 0x80u) {
                ++t.pos;
                if (status < 0xF0u) t.running = status;
            } else {
                status = t.running;
            }

            if (status == 0xFFu) {
                if (t.pos >= t.end) { t.done = true; continue; }
                const uint8_t meta = t.data[t.pos++];
                const uint32_t mlen = rd_vlq(t.data, t.pos, t.end);
                if (meta == 0x2Fu) { t.done = true; continue; }
                if (meta == 0x51u && mlen == 3u && t.end - t.pos >= 3u) {
                    tempo_us_ = (static_cast<uint32_t>(t.data[t.pos]) << 16) |
                                (static_cast<uint32_t>(t.data[t.pos + 1u]) << 8) | t.data[t.pos + 2u];
                    if (!tempo_us_) tempo_us_ = 500000u;
                }
                t.pos = (mlen <= t.end - t.pos) ? (t.pos + mlen) : t.end;
            } else if (status == 0xF0u || status == 0xF7u) {
                const uint32_t slen = rd_vlq(t.data, t.pos, t.end);
                t.pos = (slen <= t.end - t.pos) ? (t.pos + slen) : t.end;
            } else if (status >= 0x80u && status < 0xF0u) {
                const uint8_t hi = status & 0xF0u;
                const size_t need = (hi == 0xC0u || hi == 0xD0u) ? 1u : 2u;
                if (t.end - t.pos >= need) {
                    ops_->midi_write(synth_, status);
                    for (size_t k = 0; k < need; ++k) ops_->midi_write(synth_, t.data[t.pos++]);
                } else {
                    t.done = true;
                    continue;
                }
            }
            if (t.pos < t.end) t.next_tick += rd_vlq(t.data, t.pos, t.end);
            else t.done = true;
        }
    }

    void cleanup() {
        if (synth_ && ops_) ops_->midi_destroy(synth_);
        if (bank_ && ops_) ops_->sf2_free(bank_);
        synth_ = nullptr;
        bank_ = nullptr;
        ops_ = nullptr;
        tracks_.clear();
    }

    std::vector<uint8_t> buf_;
    std::vector<Track>   tracks_;
    const KrnlSynthOps*  ops_ = nullptr;
    void*                bank_ = nullptr;
    void*                synth_ = nullptr;
    uint16_t             div_ = 480;
    uint32_t             tempo_us_ = 500000u;
    uint64_t             cur_tick_ = 0;
    uint64_t             frac_us_ = 0;
    uint64_t             pending_frames_ = 0;
    size_t               tail_left_ = 0;
    bool                 eof_events_ = false;
};

// ============================================================================
// 3. Raw OPL3 Register Stream (.opl) Synthesizer via libsndsynth (LE wire format)
// ============================================================================
class OplAudioStream final : public AudioStream {
public:
    ~OplAudioStream() override { cleanup(); }

    static constexpr size_t kRecordBytes = 8u; // [bank, reg, value, reserved, le32 at_us]

    static bool probe(const uint8_t* data, size_t size, const char* hint_ext) {
        return data && size >= kRecordBytes && (size % kRecordBytes) == 0 && ext_eq_ci(hint_ext, "opl");
    }

    bool open(std::vector<uint8_t>&& bytes) {
        cleanup();
        buf_ = std::move(bytes);
        if (buf_.size() < kRecordBytes || (buf_.size() % kRecordBytes) != 0) return false;
        ops_ = krnl_load_synth_plugin();
        if (!ops_) return false;
        constexpr uint32_t kRate = 44100u;
        synth_ = ops_->opl3_create(kRate);
        if (!synth_) return false;
        copy_str(info_.container, sizeof(info_.container), "opl");
        copy_str(info_.codec, sizeof(info_.codec), "opl3");
        info_.sample_rate = kRate;
        info_.channels = 2;
        info_.bits_per_sample = 16;
        info_.duration_us = 0;
        info_.flags = kKrnlAudioSynthesized;
        idx_ = 0;
        count_ = buf_.size() / kRecordBytes;
        have_origin_ = false;
        origin_us_ = 0;
        rendered_ = 0;
        pending_ = 0;
        tail_left_ = kRate / 2u;
        return true;
    }

    size_t read_f32(float* dst, size_t max_frames) override {
        if (!dst || max_frames == 0 || !synth_) return 0;
        size_t written = 0;
        int16_t tmp[512 * 2];
        while (written < max_frames) {
            if (pending_ > 0) {
                const size_t n = std::min<size_t>({max_frames - written, static_cast<size_t>(pending_), 512u});
                ops_->opl3_render(synth_, tmp, n);
                for (size_t i = 0; i < n * 2; ++i)
                    dst[(written * 2) + i] = static_cast<float>(tmp[i]) / 32768.0f;
                written += n;
                pending_ -= n;
                rendered_ += n;
                continue;
            }
            if (idx_ >= count_) {
                if (tail_left_ == 0 || ops_->opl3_silent(synth_)) break;
                const size_t n = std::min<size_t>({max_frames - written, tail_left_, 512u});
                pending_ = n;
                tail_left_ -= n;
                continue;
            }
            while (idx_ < count_) {
                const uint8_t* rec = buf_.data() + idx_ * kRecordBytes;
                const uint8_t bank = rec[0];
                const uint8_t reg = rec[1];
                const uint8_t value = rec[2];
                const uint32_t at_us = abi::rd_le32(rec + 4);
                if (!have_origin_) { origin_us_ = at_us; have_origin_ = true; }
                const uint32_t dt_us = static_cast<uint32_t>(at_us - origin_us_);
                const uint64_t target = (static_cast<uint64_t>(dt_us) * info_.sample_rate) / 1000000ULL;
                if (target > rendered_) {
                    const uint64_t gap = target - rendered_;
                    pending_ = gap > info_.sample_rate ? info_.sample_rate : gap;
                    break;
                }
                if (bank == abi::kOplLevel) ops_->opl3_set_level(synth_, reg, value);
                else if (bank < 2u) ops_->opl3_write(synth_, bank, reg, value);
                ++idx_;
            }
        }
        return written;
    }

private:
    void cleanup() {
        if (synth_ && ops_) ops_->opl3_destroy(synth_);
        synth_ = nullptr;
        ops_ = nullptr;
    }

    std::vector<uint8_t> buf_;
    const KrnlSynthOps*  ops_ = nullptr;
    void*                synth_ = nullptr;
    size_t               idx_ = 0;
    size_t               count_ = 0;
    bool                 have_origin_ = false;
    uint32_t             origin_us_ = 0;
    uint64_t             rendered_ = 0;
    uint64_t             pending_ = 0;
    size_t               tail_left_ = 0;
};
#endif

// ============================================================================
// 4. Plugin Adapters (Audio & Video)
// ============================================================================
class PluginAudioStream final : public AudioStream {
public:
    PluginAudioStream(const KrnlAudioDecoderPlugin* plugin, std::vector<uint8_t>&& bytes,
                      void* handle, const KrnlAudioInfo& info)
        : plugin_(plugin), buf_(std::move(bytes)), handle_(handle) {
        info_ = info;
    }

    ~PluginAudioStream() override {
        if (handle_ && plugin_ && plugin_->close) plugin_->close(handle_);
    }

    size_t read_f32(float* dst, size_t max_frames) override {
        if (!handle_ || !plugin_ || !plugin_->read_f32) return 0;
        return plugin_->read_f32(handle_, dst, max_frames);
    }

protected:
    bool seek_stream_us(int64_t pts_us) override {
        if (!handle_ || !plugin_ || !plugin_->seek_us) return false;
        return plugin_->seek_us(handle_, pts_us);
    }

private:
    const KrnlAudioDecoderPlugin* plugin_ = nullptr;
    std::vector<uint8_t>          buf_;
    void*                         handle_ = nullptr;
};

class PluginVideoDecoder final : public VideoDecoder {
public:
    PluginVideoDecoder(const KrnlVideoDecoderPlugin* plugin, void* handle)
        : plugin_(plugin), handle_(handle) {}

    ~PluginVideoDecoder() override {
        if (handle_ && plugin_ && plugin_->close) plugin_->close(handle_);
    }

    bool open(const StreamInfo&) override { return handle_ != nullptr; }

    bool decode(const Packet& pkt, VideoFrame& out) override {
        if (!handle_ || !plugin_ || !plugin_->decode) return false;
        uint8_t* rgba = nullptr;
        uint32_t w = 0, h = 0;
        int64_t pts = pkt.pts_us;
        if (!plugin_->decode(handle_, pkt.data.data(), pkt.data.size(), pkt.pts_us, &rgba, &w, &h, &pts) ||
            !rgba || !valid_dims(w, h))
            return false;
        out.width = w;
        out.height = h;
        out.format = PixelFormat::Rgba8;
        out.pts_us = pts;
        out.duration_us = pkt.duration_us;
        const size_t bytes = static_cast<size_t>(w) * h * 4u;
        out.rgba.assign(rgba, rgba + bytes);
        return true;
    }

    void reset() override {
        if (handle_ && plugin_ && plugin_->reset) plugin_->reset(handle_);
    }

private:
    const KrnlVideoDecoderPlugin* plugin_ = nullptr;
    void*                         handle_ = nullptr;
};

#ifdef KRNL_MEDIA_MUX_DRM_HW
// ============================================================================
// 5. Automatic GPU/DRM Hardware Video Decoder (krnl DRM kH264/kHevc/kAv1/kJpeg)
// ============================================================================
class DrmHwVideoDecoder final : public VideoDecoder {
public:
    explicit DrmHwVideoDecoder(abi::IoRing& ring) : dec_(ring) {}

    bool open(const StreamInfo& stream) override {
        stream_ = stream;
        codec_ = stream.codec;
        switch (stream.codec) {
        case CodecId::H264:  vc_ = video::Codec::H264;  break;
        case CodecId::Hevc:  vc_ = video::Codec::Hevc;  break;
        case CodecId::Av1:   vc_ = video::Codec::Av1;   break;
        case CodecId::Mpeg2: vc_ = video::Codec::Mpeg2; break;
        case CodecId::Mpeg4: vc_ = video::Codec::Mpeg4; break;
        case CodecId::Vc1:   vc_ = video::Codec::Vc1;   break;
        case CodecId::Mjpeg:
        case CodecId::Jpeg:  vc_ = video::Codec::Jpeg;  break;
        default: return false;
        }
        if (dec_.open(vc_) != 0) return false;
        parse_extradata(stream);
        sent_headers_ = false;
        draining_ = false;
        next_seq_ = 1;
        pts_map_.clear();
        return true;
    }

    bool decode(const Packet& pkt, VideoFrame& out) override {
        if (pkt.data.empty()) return false;
        const uint8_t* payload = pkt.data.data();
        size_t payload_sz = pkt.data.size();
        if (codec_ == CodecId::H264 || codec_ == CodecId::Hevc ||
            codec_ == CodecId::Mpeg2 || codec_ == CodecId::Mpeg4 || codec_ == CodecId::Vc1) {
            build_annexb(pkt.data.data(), pkt.data.size());
            payload = annexb_.data();
            payload_sz = annexb_.size();
        }
        if (payload_sz == 0 || payload_sz > UINT32_MAX) return false;

        int rc = dec_.submit(payload, static_cast<uint32_t>(payload_sz));
        if (rc == abi::kErrAgain) {
            video::Frame f{};
            if (dec_.receive(f) == 0 && convert_frame(f, out)) {
                if (dec_.submit(payload, static_cast<uint32_t>(payload_sz)) == 0) {
                    sent_headers_ = true;
                    pts_map_.push_back({next_seq_++, pkt.pts_us});
                }
                return true;
            }
            return false;
        }
        if (rc != 0) return false;
        sent_headers_ = true;
        pts_map_.push_back({next_seq_++, pkt.pts_us});

        video::Frame f{};
        if (dec_.receive(f) == 0) return convert_frame(f, out);
        return false;
    }

    bool drain(VideoFrame& out) override {
        if (!draining_) {
            dec_.drain();
            draining_ = true;
        }
        if (dec_.pending() == 0) return false;
        video::Frame f{};
        if (dec_.receive(f) == 0) return convert_frame(f, out);
        return false;
    }

    void reset() override {
        sent_headers_ = false;
        draining_ = false;
        next_seq_ = 1;
        pts_map_.clear();
        (void)dec_.open(vc_);
    }

private:
    struct SeqPts { uint32_t seq; int64_t pts; };

    static bool has_start_code(const uint8_t* p, size_t n) {
        return (n >= 4 && p[0] == 0 && p[1] == 0 && p[2] == 0 && p[3] == 1) ||
               (n >= 3 && p[0] == 0 && p[1] == 0 && p[2] == 1);
    }

    static void push_sc(std::vector<uint8_t>& v) {
        v.push_back(0); v.push_back(0); v.push_back(0); v.push_back(1);
    }

    void parse_extradata(const StreamInfo& st) {
        headers_.clear();
        nal_len_size_ = 0;
        const auto& ex = st.extradata;
        if (ex.empty()) return;
        if (has_start_code(ex.data(), ex.size())) {
            headers_ = ex;
            return;
        }
        if (codec_ == CodecId::H264 && ex.size() >= 7 && ex[0] == 1) {
            nal_len_size_ = (ex[4] & 3u) + 1u;
            size_t pos = 5;
            const uint8_t nsps = ex[pos++] & 0x1Fu;
            for (uint8_t i = 0; i < nsps && pos + 2 <= ex.size(); ++i) {
                const uint16_t len = abi::rd_be16(ex.data() + pos);
                pos += 2;
                if (len > ex.size() - pos) return;
                push_sc(headers_);
                headers_.insert(headers_.end(), ex.begin() + static_cast<std::ptrdiff_t>(pos),
                                ex.begin() + static_cast<std::ptrdiff_t>(pos + len));
                pos += len;
            }
            if (pos < ex.size()) {
                const uint8_t npps = ex[pos++];
                for (uint8_t i = 0; i < npps && pos + 2 <= ex.size(); ++i) {
                    const uint16_t len = abi::rd_be16(ex.data() + pos);
                    pos += 2;
                    if (len > ex.size() - pos) return;
                    push_sc(headers_);
                    headers_.insert(headers_.end(), ex.begin() + static_cast<std::ptrdiff_t>(pos),
                                    ex.begin() + static_cast<std::ptrdiff_t>(pos + len));
                    pos += len;
                }
            }
        } else if (codec_ == CodecId::Hevc && ex.size() >= 23 && ex[0] == 1) {
            nal_len_size_ = (ex[21] & 3u) + 1u;
            const uint8_t narr = ex[22];
            size_t pos = 23;
            for (uint8_t a = 0; a < narr && pos + 3 <= ex.size(); ++a) {
                pos += 1;
                const uint16_t cnt = abi::rd_be16(ex.data() + pos);
                pos += 2;
                for (uint16_t i = 0; i < cnt && pos + 2 <= ex.size(); ++i) {
                    const uint16_t len = abi::rd_be16(ex.data() + pos);
                    pos += 2;
                    if (len > ex.size() - pos) return;
                    push_sc(headers_);
                    headers_.insert(headers_.end(), ex.begin() + static_cast<std::ptrdiff_t>(pos),
                                    ex.begin() + static_cast<std::ptrdiff_t>(pos + len));
                    pos += len;
                }
            }
        }
    }

    void build_annexb(const uint8_t* p, size_t n) {
        annexb_.clear();
        if (!sent_headers_ && !headers_.empty())
            annexb_.insert(annexb_.end(), headers_.begin(), headers_.end());
        // Only pass through raw bytes when stream is Annex-B (nal_len_size_ == 0).
        // Never use has_start_code() on AVCC/HVCC packets (a 4-byte length of 1..511 mimics a start code!).
        if (nal_len_size_ == 0) {
            annexb_.insert(annexb_.end(), p, p + n);
            return;
        }
        size_t pos = 0;
        while (pos + nal_len_size_ <= n) {
            uint32_t len = 0;
            for (uint32_t i = 0; i < nal_len_size_; ++i) len = (len << 8) | p[pos + i];
            pos += nal_len_size_;
            if (len == 0 || len > n - pos) break;
            push_sc(annexb_);
            annexb_.insert(annexb_.end(), p + pos, p + pos + len);
            pos += len;
        }
    }

    int64_t take_pts(uint32_t seq) {
        for (size_t i = 0; i < pts_map_.size(); ++i) {
            if (pts_map_[i].seq == seq) {
                const int64_t pts = pts_map_[i].pts;
                pts_map_.erase(pts_map_.begin() + static_cast<std::ptrdiff_t>(i));
                return pts;
            }
        }
        if (!pts_map_.empty()) {
            const int64_t pts = pts_map_.front().pts;
            pts_map_.erase(pts_map_.begin());
            return pts;
        }
        return 0;
    }

    bool convert_frame(const video::Frame& f, VideoFrame& out) {
        if (!f.pixels || !valid_dims(f.width, f.height) || f.pitch == 0 || f.size == 0) return false;
        out.width = f.width;
        out.height = f.height;
        out.format = PixelFormat::Rgba8;
        out.pts_us = take_pts(f.sequence);
        out.duration_us = f.duration_us;
        out.rgba.resize(static_cast<size_t>(f.width) * f.height * 4u);
        const ColorSpace cs = (codec_ == CodecId::Jpeg || codec_ == CodecId::Mjpeg)
                            ? ColorSpace::FullRangeBt601
                            : ((f.height >= 720) ? ColorSpace::Bt709 : ColorSpace::Bt601);

        const size_t y_bytes = static_cast<size_t>(f.pitch) * f.height;
        switch (f.format) {
        case abi::VideoFormat::NV12: {
            const size_t uv_h = (static_cast<size_t>(f.height) + 1u) >> 1;
            const size_t uv_bytes = static_cast<size_t>(f.pitch) * uv_h;
            if (f.pitch < f.width || f.size < y_bytes + uv_bytes) return false;
            nv12_to_rgba(f.pixels, f.pitch, f.pixels + y_bytes, f.pitch, f.width, f.height, cs, out.rgba.data());
            return true;
        }
        case abi::VideoFormat::YUYV: {
            uint32_t stride = 0;
            if (!yuy2_layout(f.width, f.height, f.pitch, f.size, stride)) return false;
            yuy2_to_rgba(f.pixels, stride, f.width, f.height, cs, out.rgba.data());
            return true;
        }
        case abi::VideoFormat::Y8:
            if (f.pitch < f.width || f.size < y_bytes) return false;
            for (uint32_t y = 0; y < f.height; ++y) {
                const uint8_t* yr = f.pixels + static_cast<size_t>(y) * f.pitch;
                uint8_t* dst = out.rgba.data() + static_cast<size_t>(y) * f.width * 4u;
                for (uint32_t x = 0; x < f.width; ++x)
                    yuv_pixel_to_rgba(yr[x], 128, 128, cs, dst + x * 4u);
            }
            return true;
        case abi::VideoFormat::P010: {
            const size_t uv_h = (static_cast<size_t>(f.height) + 1u) >> 1;
            const size_t uv_bytes = static_cast<size_t>(f.pitch) * uv_h;
            if (f.pitch < static_cast<size_t>(f.width) * 2u || f.size < y_bytes + uv_bytes) return false;
            const uint8_t* uv = f.pixels + y_bytes;
            for (uint32_t y = 0; y < f.height; ++y) {
                const uint8_t* yr = f.pixels + static_cast<size_t>(y) * f.pitch;
                const uint8_t* uvr = uv + static_cast<size_t>(y >> 1) * f.pitch;
                uint8_t* dst = out.rgba.data() + static_cast<size_t>(y) * f.width * 4u;
                for (uint32_t x = 0; x < f.width; ++x) {
                    const uint8_t lv = yr[x * 2u + 1u];
                    const uint32_t uvi = (x >> 1) * 4u;
                    yuv_pixel_to_rgba(lv, uvr[uvi + 1u], uvr[uvi + 3u], cs, dst + x * 4u);
                }
            }
            return true;
        }
        case abi::VideoFormat::YUV444:
        case abi::VideoFormat::YUV440: {
            const uint32_t ch_h = (f.format == abi::VideoFormat::YUV440) ? ((f.height + 1u) >> 1) : f.height;
            const size_t c_bytes = static_cast<size_t>(f.pitch) * ch_h;
            if (f.pitch < f.width || f.size < y_bytes + c_bytes * 2u) return false;
            const uint8_t* u_plane = f.pixels + y_bytes;
            const uint8_t* v_plane = u_plane + c_bytes;
            for (uint32_t y = 0; y < f.height; ++y) {
                const uint32_t cy = (f.format == abi::VideoFormat::YUV440) ? (y >> 1) : y;
                const uint8_t* yr = f.pixels + static_cast<size_t>(y) * f.pitch;
                const uint8_t* ur = u_plane + static_cast<size_t>(cy) * f.pitch;
                const uint8_t* vr = v_plane + static_cast<size_t>(cy) * f.pitch;
                uint8_t* dst = out.rgba.data() + static_cast<size_t>(y) * f.width * 4u;
                for (uint32_t x = 0; x < f.width; ++x)
                    yuv_pixel_to_rgba(yr[x], ur[x], vr[x], cs, dst + x * 4u);
            }
            return true;
        }
        default:
            return false;
        }
    }

    video::Decoder       dec_;
    StreamInfo           stream_{};
    CodecId              codec_ = CodecId::Unknown;
    video::Codec         vc_ = video::Codec::H264;
    uint32_t             nal_len_size_ = 0;
    bool                 sent_headers_ = false;
    bool                 draining_ = false;
    uint32_t             next_seq_ = 1;
    std::vector<uint8_t> headers_;
    std::vector<uint8_t> annexb_;
    std::vector<SeqPts>  pts_map_;
};

// Wraps DrmHwVideoDecoder with automatic transparent fallback to software if the GPU rejects the first packet.
class HwFallbackVideoDecoder final : public VideoDecoder {
public:
    HwFallbackVideoDecoder(std::unique_ptr<VideoDecoder> hw, const StreamInfo& st)
        : hw_(std::move(hw)), stream_(st) {}

    bool open(const StreamInfo&) override { return hw_ != nullptr; }

    bool decode(const Packet& pkt, VideoFrame& out) override {
        if (sw_) return sw_->decode(pkt, out);
        if (hw_ && hw_->decode(pkt, out)) {
            hw_worked_ = true;
            return true;
        }
        if (!hw_worked_) {
            if (auto sw = create_video_decoder(stream_)) {
                sw_ = std::move(sw);
                hw_.reset();
                return sw_->decode(pkt, out);
            }
        }
        return false;
    }

    bool drain(VideoFrame& out) override {
        if (sw_) return sw_->drain(out);
        return hw_ ? hw_->drain(out) : false;
    }

    void reset() override {
        if (sw_) sw_->reset();
        else if (hw_) hw_->reset();
    }

private:
    std::unique_ptr<VideoDecoder> hw_;
    std::unique_ptr<VideoDecoder> sw_;
    StreamInfo                    stream_;
    bool                          hw_worked_ = false;
};
#endif

} // namespace

// ============================================================================
// AudioStream::seek_us, read_pcm & read_s16le
// ============================================================================
bool AudioStream::seek_us(int64_t pts_us) {
    if (!seek_stream_us(pts_us)) return false;
    resamp_rate_ = 0;
    resamp_ch_ = 0;
    resamp_eof_ = false;
    resamp_fifo_.clear();
    resamp_pos_ = 0;
    return true;
}

size_t AudioStream::read_pcm(void* dst, size_t max_frames, uint32_t out_rate, uint32_t out_ch,
                             uint32_t out_bits, uint32_t pcm_flags) {
    if (!dst || max_frames == 0 || info_.sample_rate == 0 || info_.channels == 0) return 0;
    const uint32_t dr = out_rate ? out_rate : info_.sample_rate;
    const uint32_t dc = out_ch ? out_ch : info_.channels;
    const bool is_float = (pcm_flags & kKrnlPcmFloat) != 0;
    const uint32_t db = is_float ? 32u : normalize_pcm_bits(out_bits ? out_bits : info_.bits_per_sample);
    if (dr > 768000u || dc > 32u) return 0;

    const bool be = want_big_endian(pcm_flags);
    const size_t sample_bytes = db / 8u;
    uint8_t* out_bytes = static_cast<uint8_t*>(dst);

    // Fast lossless bit-exact integer path (preserves full 8/16/24/32-bit PCM & FLAC precision without float32 rounding)
    if (!is_float && dr == info_.sample_rate && dc == info_.channels) {
        scratch_s32_.resize(max_frames * dc);
        const size_t got = read_s32(scratch_s32_.data(), max_frames);
        if (got > 0) {
            const size_t total = got * dc;
            for (size_t i = 0; i < total; ++i)
                pack_s32_sample(out_bytes + i * sample_bytes, scratch_s32_[i], db, be);
            return got;
        }
    }

    // Native rate & channel float path (no resampling)
    if (dr == info_.sample_rate && dc == info_.channels) {
        scratch_f32_.resize(max_frames * dc);
        const size_t got = read_f32(scratch_f32_.data(), max_frames);
        const size_t total = got * dc;
        for (size_t i = 0; i < total; ++i)
            pack_f32_sample(out_bytes + i * sample_bytes, scratch_f32_[i], db, pcm_flags, be);
        return got;
    }

    // Seamless windowed-sinc resampling / channel mixing path
    if (resamp_rate_ != dr || resamp_ch_ != dc || !resampler_.is_for(info_.sample_rate, dr, dc)) {
        resampler_.start(info_.sample_rate, dr, dc);
        resamp_rate_ = dr;
        resamp_ch_ = dc;
        resamp_eof_ = false;
        resamp_fifo_.clear();
        resamp_pos_ = 0;
    }

    size_t written = 0;
    constexpr size_t kChunk = 512;
    while (written < max_frames) {
        const size_t avail = (resamp_pos_ <= resamp_fifo_.size()) ? ((resamp_fifo_.size() - resamp_pos_) / dc) : 0;
        if (avail > 0) {
            const size_t take = std::min(max_frames - written, avail);
            const size_t count = take * dc;
            uint8_t* ptr = out_bytes + (written * dc) * sample_bytes;
            for (size_t i = 0; i < count; ++i)
                pack_f32_sample(ptr + i * sample_bytes, resamp_fifo_[resamp_pos_ + i], db, pcm_flags, be);
            resamp_pos_ += count;
            written += take;
            if (resamp_pos_ >= resamp_fifo_.size()) {
                resamp_fifo_.clear();
                resamp_pos_ = 0;
            }
            continue;
        }
        if (resamp_eof_) break;

        AudioFrame chunk{};
        chunk.sample_rate = info_.sample_rate;
        chunk.channels = info_.channels;
        chunk.samples.resize(kChunk * info_.channels);
        const size_t got = read_f32(chunk.samples.data(), kChunk);
        resamp_fifo_.clear();
        resamp_pos_ = 0;
        if (got == 0) {
            resampler_.finish(resamp_fifo_);
            resamp_eof_ = true;
        } else {
            chunk.frames = static_cast<uint32_t>(got);
            chunk.samples.resize(got * info_.channels);
            resampler_.push(chunk, 1.0f, resamp_fifo_);
        }
    }
    return written;
}

size_t AudioStream::read_s16le(int16_t* dst, size_t max_frames, uint32_t out_rate, uint32_t out_ch) {
    return read_pcm(dst, max_frames, out_rate, out_ch, 16u, kKrnlPcmHostEndian);
}

// ============================================================================
// MediaSession (Unified A/V Demux + Auto Audio + Auto HW/SW Video)
// ============================================================================
bool MediaSession::open(std::vector<uint8_t>&& bytes, bool allow_hw_video) {
    demuxer_.reset();
    audio_dec_.reset();
    video_dec_.reset();
    audio_idx_ = -1;
    video_idx_ = -1;
    demux_eof_ = false;
    info_ = KrnlMediaInfo{};
    last_audio_ = AudioFrame{};
    last_video_ = VideoFrame{};

    buf_ = std::move(bytes);
    demuxer_ = open_demuxer(buf_.data(), buf_.size());
    if (!demuxer_) return false;

    copy_str(info_.container, sizeof(info_.container), container_name(demuxer_->container()));
    info_.duration_us = demuxer_->duration_us();

    audio_idx_ = demuxer_->find_stream(MediaType::Audio);
    video_idx_ = demuxer_->find_stream(MediaType::Video);
    const auto& ss = demuxer_->streams();

    auto& mux = MediaCodecMux::instance();
    if (audio_idx_ >= 0 && static_cast<size_t>(audio_idx_) < ss.size()) {
        const StreamInfo& st = ss[static_cast<size_t>(audio_idx_)];
        audio_dec_ = mux.create_audio_decoder_auto(st);
        if (audio_dec_) {
            info_.has_audio = 1;
            fill_audio_info(*demuxer_, st, info_.audio);
        }
    }
    if (video_idx_ >= 0 && static_cast<size_t>(video_idx_) < ss.size()) {
        const StreamInfo& st = ss[static_cast<size_t>(video_idx_)];
        bool hw = false;
        video_dec_ = mux.create_video_decoder_auto(st, allow_hw_video, &hw);
        if (video_dec_) {
            info_.has_video = 1;
            fill_video_info(*demuxer_, st, hw, info_.video);
        }
    }
    return info_.has_audio || info_.has_video;
}

uint32_t MediaSession::step(AudioFrame* out_audio, VideoFrame* out_video,
                            bool want_audio, bool want_video) {
    if (!demuxer_) return kKrnlMediaStepEof;
    if (!demux_eof_) {
        Packet pkt;
        while (demuxer_->read_packet(pkt)) {
            if (want_audio && static_cast<int>(pkt.stream_index) == audio_idx_ && audio_dec_) {
                AudioFrame& dst = out_audio ? *out_audio : last_audio_;
                if (audio_dec_->decode(pkt, dst) && dst.valid()) {
                    if (info_.audio.sample_rate == 0) info_.audio.sample_rate = dst.sample_rate;
                    if (info_.audio.channels == 0) info_.audio.channels = dst.channels;
                    return kKrnlMediaStepAudio;
                }
            } else if (want_video && static_cast<int>(pkt.stream_index) == video_idx_ && video_dec_) {
                VideoFrame& dst = out_video ? *out_video : last_video_;
                if (video_dec_->decode(pkt, dst) && dst.valid()) {
                    if (info_.video.width == 0) info_.video.width = dst.width;
                    if (info_.video.height == 0) info_.video.height = dst.height;
                    return kKrnlMediaStepVideo;
                }
            }
        }
        demux_eof_ = true;
    }
    if (want_video && video_dec_) {
        VideoFrame& dst = out_video ? *out_video : last_video_;
        if (video_dec_->drain(dst) && dst.valid()) {
            if (info_.video.width == 0) info_.video.width = dst.width;
            if (info_.video.height == 0) info_.video.height = dst.height;
            return kKrnlMediaStepVideo;
        }
    }
    return kKrnlMediaStepEof;
}

bool MediaSession::seek_us(int64_t pts_us) {
    if (!demuxer_) return false;
    demux_eof_ = false;
    last_audio_ = AudioFrame{};
    last_video_ = VideoFrame{};
    if (audio_dec_) audio_dec_->reset();
    if (video_dec_) video_dec_->reset();
    return demuxer_->seek_us(pts_us);
}

// ============================================================================
// MediaCodecMux
// ============================================================================
MediaCodecMux& MediaCodecMux::instance() {
    static MediaCodecMux* g_mux = nullptr;
    if (!g_mux) g_mux = new MediaCodecMux();
    return *g_mux;
}

bool MediaCodecMux::register_audio_plugin(const KrnlAudioDecoderPlugin* plugin) {
    if (!plugin || plugin->abi_version != kKrnlAudioCodecAbiVersion || !plugin->name ||
        !plugin->probe || !plugin->open || !plugin->read_f32 || !plugin->close)
        return false;
    for (const auto* existing : audio_plugins_)
        if (existing == plugin || std::strcmp(existing->name, plugin->name) == 0) return true;
    audio_plugins_.push_back(plugin);
    return true;
}

bool MediaCodecMux::register_video_plugin(const KrnlVideoDecoderPlugin* plugin) {
    if (!plugin || plugin->abi_version != kKrnlMediaAbiVersion || !plugin->name ||
        !plugin->supports || !plugin->open || !plugin->decode || !plugin->close)
        return false;
    for (const auto* existing : video_plugins_)
        if (existing == plugin || std::strcmp(existing->name, plugin->name) == 0) return true;
    video_plugins_.push_back(plugin);
    return true;
}

bool MediaCodecMux::register_image_plugin(const KrnlImageDecoderPlugin* plugin) {
    if (!plugin || plugin->abi_version != kKrnlMediaAbiVersion || !plugin->name ||
        !plugin->probe || !plugin->decode)
        return false;
    for (const auto* existing : image_plugins_)
        if (existing == plugin || std::strcmp(existing->name, plugin->name) == 0) return true;
    image_plugins_.push_back(plugin);
    return true;
}

size_t MediaCodecMux::scan_plugins(const char* dir_path) {
    auto scan_one = [&](const char* dir) -> size_t {
        if (!dir || !dir[0]) return 0;
        DIR* d = opendir(dir);
        if (!d) return 0;
        size_t loaded = 0;
        while (struct dirent* ent = readdir(d)) {
            const char* name = ent->d_name;
            const size_t nlen = std::strlen(name);
            if (nlen < 4 || std::strcmp(name + nlen - 3, ".so") != 0) continue;
            std::string full(dir);
            if (!full.empty() && full.back() != '/') full.push_back('/');
            full.append(name, nlen);
            if (void* h = dlopen(full.c_str(), RTLD_NOW)) {
                bool registered = false;
                using MediaFn = const KrnlMediaPlugin* (*)();
                if (MediaFn fn = reinterpret_cast<MediaFn>(dlsym(h, "krnl_media_plugin"))) {
                    if (const KrnlMediaPlugin* mp = fn(); mp && mp->abi_version == kKrnlMediaAbiVersion) {
                        if (mp->audio && register_audio_plugin(mp->audio)) registered = true;
                        if (mp->video && register_video_plugin(mp->video)) registered = true;
                        if (mp->image && register_image_plugin(mp->image)) registered = true;
                    }
                }
                using AudioFn = const KrnlAudioDecoderPlugin* (*)();
                if (AudioFn fn = reinterpret_cast<AudioFn>(dlsym(h, "krnl_audio_codec_plugin"))) {
                    if (const KrnlAudioDecoderPlugin* ap = fn(); register_audio_plugin(ap))
                        registered = true;
                }
                if (registered) ++loaded;
                else dlclose(h);
            }
        }
        closedir(d);
        return loaded;
    };

    if (dir_path && dir_path[0]) return scan_one(dir_path);
    return scan_one("/lib/media") + scan_one("/lib/audio");
}

void MediaCodecMux::ensure_default_plugins_scanned() {
    if (!scanned_default_dirs_) {
        scanned_default_dirs_ = true;
        (void)scan_plugins(nullptr);
    }
}

std::unique_ptr<AudioDecoder> MediaCodecMux::create_audio_decoder_auto(const StreamInfo& stream) {
    ensure_default_plugins_scanned();
    return create_audio_decoder(stream);
}

std::unique_ptr<VideoDecoder> MediaCodecMux::create_video_decoder_auto(const StreamInfo& stream,
                                                                       bool allow_hw,
                                                                       bool* out_hw) {
    ensure_default_plugins_scanned();
    if (out_hw) *out_hw = false;
    const char* cname = codec_name(stream.codec);

    // 1. Registered / drop-in video decoder plugins
    for (const KrnlVideoDecoderPlugin* p : video_plugins_) {
        if (!p->supports(cname)) continue;
        uint32_t hw = 0;
        if (void* h = p->open(cname, stream.width, stream.height,
                              stream.extradata.data(), stream.extradata.size(), &hw)) {
            if (out_hw) *out_hw = (hw != 0);
            return std::make_unique<PluginVideoDecoder>(p, h);
        }
    }

#ifdef KRNL_MEDIA_MUX_DRM_HW
    // 2. Automatic GPU/DRM hardware video decode (H.264, HEVC, AV1, JPEG) with automatic SW fallback
    if (allow_hw) {
        if (abi::IoRing* ring = usr::heap_ring()) {
            auto hw_dec = std::make_unique<DrmHwVideoDecoder>(*ring);
            if (hw_dec->open(stream)) {
                if (out_hw) *out_hw = true;
                return std::make_unique<HwFallbackVideoDecoder>(std::move(hw_dec), stream);
            }
        }
    }
#else
    (void)allow_hw;
#endif

    // 3. Built-in software video decoders (H.264, VP9, AV1, VP8, Indeo 4, MJPEG, Raw)
    return create_video_decoder(stream);
}

std::unique_ptr<AudioStream> MediaCodecMux::open_audio_memory(const uint8_t* data, size_t size,
                                                              const char* hint_ext,
                                                              const char* sf2_path) {
    if (!data || size == 0) return nullptr;
    ensure_default_plugins_scanned();

    // 1. Registered / drop-in audio codec plugins
    for (const KrnlAudioDecoderPlugin* p : audio_plugins_) {
        if (!p->probe(data, size, hint_ext)) continue;
        std::vector<uint8_t> copy(data, data + size);
        KrnlAudioInfo info{};
        if (void* h = p->open(copy.data(), copy.size(), hint_ext, &info)) {
            if (info.sample_rate == 0 || info.sample_rate > 768000u ||
                info.channels == 0 || info.channels > 32u) {
                p->close(h);
                continue;
            }
            if (!info.codec[0]) copy_str(info.codec, sizeof(info.codec), p->name);
            if (!info.container[0]) copy_str(info.container, sizeof(info.container), p->name);
            info.bits_per_sample = normalize_pcm_bits(info.bits_per_sample);
            return std::make_unique<PluginAudioStream>(p, std::move(copy), h, info);
        }
    }

    // 2. Built-in lib/media containers & decoders
    if (detect_container(data, size) != ContainerId::Unknown) {
        std::vector<uint8_t> copy(data, data + size);
        auto s = std::make_unique<MediaAudioStream>();
        if (s->open(std::move(copy))) return s;
    }

#ifdef KRNL_MEDIA_MUX_SYNTH
    // 3. Built-in libsndsynth renderers (MIDI, OPL3)
    if (MidiAudioStream::probe(data, size)) {
        std::vector<uint8_t> copy(data, data + size);
        auto s = std::make_unique<MidiAudioStream>();
        if (s->open(std::move(copy), sf2_path)) return s;
    }
    if (OplAudioStream::probe(data, size, hint_ext)) {
        std::vector<uint8_t> copy(data, data + size);
        auto s = std::make_unique<OplAudioStream>();
        if (s->open(std::move(copy))) return s;
    }
#else
    (void)sf2_path;
#endif

    return nullptr;
}

std::unique_ptr<AudioStream> MediaCodecMux::open_audio_file(const char* path, const char* sf2_path) {
    std::vector<uint8_t> data;
    if (!read_file_bytes(path, data)) return nullptr;
    return open_audio_memory(data.data(), data.size(), file_extension(path), sf2_path);
}

std::unique_ptr<MediaSession> MediaCodecMux::open_media_memory(const uint8_t* data, size_t size,
                                                               bool allow_hw_video) {
    if (!data || size == 0) return nullptr;
    ensure_default_plugins_scanned();
    std::vector<uint8_t> copy(data, data + size);
    auto session = std::make_unique<MediaSession>();
    if (!session->open(std::move(copy), allow_hw_video)) return nullptr;
    return session;
}

std::unique_ptr<MediaSession> MediaCodecMux::open_media_file(const char* path, bool allow_hw_video) {
    std::vector<uint8_t> data;
    if (!read_file_bytes(path, data)) return nullptr;
    return open_media_memory(data.data(), data.size(), allow_hw_video);
}

bool MediaCodecMux::probe_image(const uint8_t* data, size_t size, KrnlImageInfo& out_info) {
    out_info = KrnlImageInfo{};
    if (!data || size == 0) return false;
    ensure_default_plugins_scanned();

    for (const KrnlImageDecoderPlugin* p : image_plugins_) {
        if (p->probe(data, size, &out_info)) {
            if (!out_info.codec[0]) copy_str(out_info.codec, sizeof(out_info.codec), p->name);
            return true;
        }
    }

    ImageInfo info{};
    if (!media::probe_image(data, size, info)) return false;
    copy_str(out_info.codec, sizeof(out_info.codec), codec_name(info.codec));
    out_info.width = info.width;
    out_info.height = info.height;
    out_info.has_alpha = info.has_alpha ? 1u : 0u;
    return true;
}

bool MediaCodecMux::decode_image(const uint8_t* data, size_t size, ImageFrame& out_frame, std::string* out_codec) {
    out_frame = ImageFrame{};
    if (!data || size == 0) return false;
    ensure_default_plugins_scanned();

    for (const KrnlImageDecoderPlugin* p : image_plugins_) {
        KrnlImageInfo pinfo{};
        if (!p->probe(data, size, &pinfo)) continue;
        uint8_t* rgba = nullptr;
        uint32_t w = 0, h = 0;
        void (*free_fn)(void*) = nullptr;
        if (p->decode(data, size, &rgba, &w, &h, &free_fn)) {
            if (rgba && valid_dims(w, h)) {
                out_frame.width = w;
                out_frame.height = h;
                out_frame.format = PixelFormat::Rgba8;
                out_frame.pixels.assign(rgba, rgba + static_cast<size_t>(w) * h * 4u);
                if (free_fn) free_fn(rgba);
                if (out_codec) *out_codec = pinfo.codec[0] ? pinfo.codec : p->name;
                return true;
            }
            if (rgba && free_fn) free_fn(rgba);
        }
    }

    CodecId detected = CodecId::Unknown;
    if (!media::decode_image(data, size, out_frame, &detected) || !out_frame.valid()) return false;
    if (out_codec) *out_codec = codec_name(detected);
    return true;
}

std::string MediaCodecMux::list_codecs() {
    ensure_default_plugins_scanned();
    std::string out = "containers: wav, aiff, au, flac, adts/aac, mp3, mp4/m4a, webm/mkv/mka, ogg, avi, mpegts, ivf, annexb, mjpeg";
#ifdef KRNL_MEDIA_MUX_SYNTH
    out += ", midi, opl";
#endif
    out += "\naudio: pcm (u8/s8/s16/s24/s32/f32/f64, le/be), mulaw, alaw, ima-adpcm, flac (8..32-bit), mp3, vorbis, aac-lc, opus";
#ifdef KRNL_MEDIA_MUX_SYNTH
    out += ", midi (sf2/opl3), opl3";
#endif
    out += "\nvideo: h264, vp9, av1, vp8, indeo4, mjpeg, raw";
#ifdef KRNL_MEDIA_MUX_DRM_HW
    if (abi::IoRing* ring = usr::heap_ring()) {
        usr::Drm2d drm(*ring);
        if (drm.open()) {
            std::string hw;
            if (drm.caps & abi::kDrmCapH264) hw += " h264";
            if (drm.caps & abi::kDrmCapHevc) hw += " hevc";
            if (drm.caps & abi::kDrmCapAv1)  hw += " av1";
            if (drm.caps & abi::kDrmCapJpeg) hw += " jpeg";
            auto probe_op = [&](abi::DrmOp op) -> bool {
                abi::DrmReq q{};
                q.op = uint32_t(op);
                abi::DrmResp r{};
                return drm.call(q, r) == 0 && r.handle > 0;
            };
            if (probe_op(abi::DrmOp::kMpeg2Submit)) hw += " mpeg2";
            if (probe_op(abi::DrmOp::kMpeg4Submit)) hw += " mpeg4";
            if (probe_op(abi::DrmOp::kVc1Submit))   hw += " vc1";
            out += "\nhw_video:";
            out += hw.empty() ? " none" : hw;
            if (drm.driver[0]) {
                out += " (";
                out += drm.driver;
                out += ")";
            }
            drm.close();
        }
    }
#endif
    out += "\nimages: png, jpeg, jxl, gif, webp, bmp, pnm, qoi";
    if (!audio_plugins_.empty() || !video_plugins_.empty() || !image_plugins_.empty()) {
        out += "\nplugins:";
        for (const KrnlAudioDecoderPlugin* p : audio_plugins_) {
            out += " audio:";
            out += p->name;
            if (p->formats && p->formats[0]) { out += "("; out += p->formats; out += ")"; }
        }
        for (const KrnlVideoDecoderPlugin* p : video_plugins_) {
            out += " video:";
            out += p->name;
            if (p->codecs && p->codecs[0]) { out += "("; out += p->codecs; out += ")"; }
        }
        for (const KrnlImageDecoderPlugin* p : image_plugins_) {
            out += " image:";
            out += p->name;
            if (p->formats && p->formats[0]) { out += "("; out += p->formats; out += ")"; }
        }
    }
    return out;
}

} // namespace media

// ============================================================================
// C ABI Exports (libmedia.so / libmedia.a — exports both krnl_media_ops and krnl_audio_codec_ops)
// ============================================================================
namespace {

void* c_open_audio_mem(const uint8_t* data, size_t size, const char* hint_ext,
                       const char* sf2_path, KrnlAudioInfo* out_info) {
    auto s = media::MediaCodecMux::instance().open_audio_memory(data, size, hint_ext, sf2_path);
    if (!s) return nullptr;
    if (out_info) *out_info = s->info();
    return s.release();
}

void* c_open_audio_file(const char* path, const char* sf2_path, KrnlAudioInfo* out_info) {
    auto s = media::MediaCodecMux::instance().open_audio_file(path, sf2_path);
    if (!s) return nullptr;
    if (out_info) *out_info = s->info();
    return s.release();
}

size_t c_audio_read_f32(void* stream, float* dst, size_t max_frames) {
    return stream ? static_cast<media::AudioStream*>(stream)->read_f32(dst, max_frames) : 0;
}

size_t c_audio_read_s16le(void* stream, int16_t* dst, size_t max_frames, uint32_t out_rate, uint32_t out_ch) {
    return stream ? static_cast<media::AudioStream*>(stream)->read_s16le(dst, max_frames, out_rate, out_ch) : 0;
}

size_t c_audio_read_pcm(void* stream, void* dst, size_t max_frames, uint32_t out_rate,
                        uint32_t out_ch, uint32_t out_bits, uint32_t pcm_flags) {
    return stream ? static_cast<media::AudioStream*>(stream)->read_pcm(dst, max_frames, out_rate, out_ch, out_bits, pcm_flags) : 0;
}

bool c_audio_seek_us(void* stream, int64_t pts_us) {
    return stream ? static_cast<media::AudioStream*>(stream)->seek_us(pts_us) : false;
}

void c_audio_close(void* stream) {
    delete static_cast<media::AudioStream*>(stream);
}

void* c_open_media_mem(const uint8_t* data, size_t size, uint32_t flags, KrnlMediaInfo* out_info) {
    const bool allow_hw = (flags & kKrnlMediaAllowHwVideo) != 0;
    auto s = media::MediaCodecMux::instance().open_media_memory(data, size, allow_hw);
    if (!s) return nullptr;
    if (out_info) *out_info = s->info();
    return s.release();
}

void* c_open_media_file(const char* path, uint32_t flags, KrnlMediaInfo* out_info) {
    const bool allow_hw = (flags & kKrnlMediaAllowHwVideo) != 0;
    auto s = media::MediaCodecMux::instance().open_media_file(path, allow_hw);
    if (!s) return nullptr;
    if (out_info) *out_info = s->info();
    return s.release();
}

uint32_t c_media_step(void* session_ptr, KrnlAudioFrameView* out_audio, KrnlVideoFrameView* out_video) {
    if (!session_ptr) return kKrnlMediaStepEof;
    auto* s = static_cast<media::MediaSession*>(session_ptr);
    const bool want_a = (out_audio != nullptr);
    const bool want_v = (out_video != nullptr);
    const uint32_t kind = s->step(nullptr, nullptr, want_a || !want_v, want_v || !want_a);
    if (kind == kKrnlMediaStepAudio && out_audio) {
        const auto& a = s->last_audio();
        out_audio->samples = a.samples.data();
        out_audio->frames = a.frames;
        out_audio->channels = a.channels;
        out_audio->sample_rate = a.sample_rate;
        out_audio->pts_us = a.pts_us;
    } else if (kind == kKrnlMediaStepVideo && out_video) {
        const auto& v = s->last_video();
        if (!media::valid_dims(v.width, v.height)) return kKrnlMediaStepEof;
        out_video->rgba = v.rgba.data();
        out_video->width = v.width;
        out_video->height = v.height;
        out_video->stride = v.width * 4u;
        out_video->pts_us = v.pts_us;
    }
    return kind;
}

bool c_media_seek_us(void* session_ptr, int64_t pts_us) {
    return session_ptr ? static_cast<media::MediaSession*>(session_ptr)->seek_us(pts_us) : false;
}

void c_media_close(void* session_ptr) {
    delete static_cast<media::MediaSession*>(session_ptr);
}

bool c_probe_image(const uint8_t* data, size_t size, KrnlImageInfo* out_info) {
    if (!out_info) return false;
    return media::MediaCodecMux::instance().probe_image(data, size, *out_info);
}

bool c_decode_image(const uint8_t* data, size_t size, KrnlDecodedImage* out_img) {
    if (!out_img) return false;
    *out_img = KrnlDecodedImage{};
    media::ImageFrame frame{};
    std::string cname;
    if (!media::MediaCodecMux::instance().decode_image(data, size, frame, &cname) ||
        !frame.valid() || !media::valid_dims(frame.width, frame.height))
        return false;
    const size_t bytes = frame.pixels.size();
    uint8_t* buf = static_cast<uint8_t*>(std::malloc(bytes));
    if (!buf) return false;
    std::memcpy(buf, frame.pixels.data(), bytes);
    out_img->rgba = buf;
    out_img->width = frame.width;
    out_img->height = frame.height;
    out_img->stride = frame.width * 4u;
    size_t n = std::min(cname.size(), sizeof(out_img->codec) - 1);
    std::memcpy(out_img->codec, cname.data(), n);
    out_img->codec[n] = '\0';
    return true;
}

void c_free_image(KrnlDecodedImage* img) {
    if (!img) return;
    std::free(img->rgba);
    *img = KrnlDecodedImage{};
}

bool c_register_audio_plugin(const KrnlAudioDecoderPlugin* plugin) {
    return media::MediaCodecMux::instance().register_audio_plugin(plugin);
}

bool c_register_video_plugin(const KrnlVideoDecoderPlugin* plugin) {
    return media::MediaCodecMux::instance().register_video_plugin(plugin);
}

bool c_register_image_plugin(const KrnlImageDecoderPlugin* plugin) {
    return media::MediaCodecMux::instance().register_image_plugin(plugin);
}

size_t c_scan_plugins(const char* dir_path) {
    return media::MediaCodecMux::instance().scan_plugins(dir_path);
}

size_t c_list_codecs(char* buf, size_t cap) {
    std::string s = media::MediaCodecMux::instance().list_codecs();
    if (!buf || cap == 0) return s.size();
    const size_t n = std::min(s.size(), cap - 1);
    std::memcpy(buf, s.data(), n);
    buf[n] = '\0';
    return n;
}

constexpr KrnlMediaOps kMediaOps{
    .abi_version           = kKrnlMediaAbiVersion,
    .open_audio_mem        = c_open_audio_mem,
    .open_audio_file       = c_open_audio_file,
    .audio_read_f32        = c_audio_read_f32,
    .audio_read_s16le      = c_audio_read_s16le,
    .audio_read_pcm        = c_audio_read_pcm,
    .audio_seek_us         = c_audio_seek_us,
    .audio_close           = c_audio_close,
    .open_media_mem        = c_open_media_mem,
    .open_media_file       = c_open_media_file,
    .media_step            = c_media_step,
    .media_seek_us         = c_media_seek_us,
    .media_close           = c_media_close,
    .probe_image           = c_probe_image,
    .decode_image          = c_decode_image,
    .free_image            = c_free_image,
    .register_audio_plugin = c_register_audio_plugin,
    .register_video_plugin = c_register_video_plugin,
    .register_image_plugin = c_register_image_plugin,
    .scan_plugins          = c_scan_plugins,
    .list_codecs           = c_list_codecs,
};

constexpr KrnlAudioCodecOps kAudioCodecOps{
    .abi_version     = kKrnlAudioCodecAbiVersion,
    .open_mem        = c_open_audio_mem,
    .open_file       = c_open_audio_file,
    .read_f32        = c_audio_read_f32,
    .read_s16le      = c_audio_read_s16le,
    .seek_us         = c_audio_seek_us,
    .close           = c_audio_close,
    .register_plugin = c_register_audio_plugin,
    .scan_plugins    = c_scan_plugins,
    .list_codecs     = c_list_codecs,
    .read_pcm        = c_audio_read_pcm,
};

} // namespace

extern "C" const KrnlMediaOps* krnl_media_ops(void) {
    return &kMediaOps;
}

extern "C" const KrnlAudioCodecOps* krnl_audio_codec_ops(void) {
    return &kAudioCodecOps;
}
