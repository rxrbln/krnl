// Central audio codec multiplexer implementation (lib/media containers+decoders, libsndsynth MIDI/OPL, dynamic plugins)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "media/audio_mux.h"
#include "media/audio.h"
#include "media/demux.h"

#include "abi/audio.h"
#include "abi/endian.h"

#if defined(KRNL_HAVE_SNDSYNTH) || !__STDC_HOSTED__
#include "snd/synth_plugin.h"
#define KRNL_AUDIO_MUX_SYNTH 1
#endif

#if __STDC_HOSTED__
#include <dirent.h>
#include <dlfcn.h>
#else
#include "libc/dirent.h"
#include "libc/dlfcn.h"
#endif

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstring>

namespace media {

namespace {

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

bool ext_eq_ci(const char* ext, const char* want) {
    if (!ext || !want) return false;
    while (*ext && *want) {
        if (std::tolower(static_cast<unsigned char>(*ext)) != std::tolower(static_cast<unsigned char>(*want)))
            return false;
        ++ext;
        ++want;
    }
    return *ext == '\0' && *want == '\0';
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
    case CodecId::Flac:
        return true;
    default:
        return false;
    }
}

uint32_t default_bits_for_codec(CodecId c, uint32_t stream_bps) {
    if (stream_bps == 8 || stream_bps == 16 || stream_bps == 24 || stream_bps == 32) return stream_bps;
    switch (c) {
    case CodecId::PcmU8:
    case CodecId::PcmS8:
        return 8;
    case CodecId::PcmS24LE:
    case CodecId::PcmS24BE:
        return 24;
    case CodecId::PcmS32LE:
    case CodecId::PcmS32BE:
    case CodecId::PcmF32LE:
    case CodecId::PcmF32BE:
    case CodecId::PcmF64LE:
        return 32;
    default:
        return 16;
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
        decoder_ = create_audio_decoder(st);
        if (!decoder_) return false;

        copy_str(info_.container, sizeof(info_.container), container_name(demuxer_->container()));
        copy_str(info_.codec, sizeof(info_.codec), codec_name(st.codec));
        info_.sample_rate = st.sample_rate;
        info_.channels = st.channels;
        info_.bits_per_sample = default_bits_for_codec(st.codec, st.bits_per_sample);
        info_.duration_us = st.duration_us ? st.duration_us : demuxer_->duration_us();
        info_.flags = codec_is_lossless(st.codec) ? kKrnlAudioLossless : 0u;
        fifo_.clear();
        fifo_pos_ = 0;

        // Probe first frame if container header omitted rate/channels (e.g. raw streams).
        if (info_.sample_rate == 0 || info_.channels == 0) {
            if (!refill()) return false;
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
            if (!refill()) break;
        }
        return written;
    }

    bool seek_us(int64_t pts_us) override {
        if (!demuxer_) return false;
        fifo_.clear();
        fifo_pos_ = 0;
        if (decoder_) decoder_->reset();
        return demuxer_->seek_us(pts_us);
    }

private:
    bool refill() {
        Packet pkt;
        AudioFrame frame;
        while (demuxer_->read_packet(pkt)) {
            if (static_cast<int>(pkt.stream_index) != audio_idx_) continue;
            if (!decoder_->decode(pkt, frame) || !frame.valid()) continue;
            if (info_.sample_rate == 0) info_.sample_rate = frame.sample_rate;
            if (info_.channels == 0) info_.channels = frame.channels;
            if (frame.channels != info_.channels) {
                AudioFrame converted;
                AudioResampler::convert(frame, info_.sample_rate, info_.channels, 1.0f, converted);
                fifo_.assign(converted.samples.begin(), converted.samples.end());
            } else {
                fifo_ = std::move(frame.samples);
            }
            fifo_pos_ = 0;
            return !fifo_.empty();
        }
        return false;
    }

    std::vector<uint8_t>          buf_;
    std::unique_ptr<Demuxer>      demuxer_;
    std::unique_ptr<AudioDecoder> decoder_;
    int                           audio_idx_ = -1;
    std::vector<float>            fifo_;
    size_t                        fifo_pos_ = 0;
};

#ifdef KRNL_AUDIO_MUX_SYNTH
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
        const uint16_t ntracks = abi::rd_be16(buf_.data() + 10);
        div_ = abi::rd_be16(buf_.data() + 12);
        if (!ntracks || (div_ & 0x8000u) || !div_) return false;

        ops_ = krnl_load_synth_plugin();
        if (!ops_) return false;

        constexpr uint32_t kRate = 44100u;
        bank_ = ops_->sf2_load(sf2_path);
        synth_ = ops_->midi_create(kRate, bank_);
        if (!synth_) { cleanup(); return false; }

        size_t off = 8u + hdr_len;
        while (off + 8u <= buf_.size() && tracks_.size() < 64 && tracks_.size() < ntracks) {
            const uint32_t clen = abi::rd_be32(buf_.data() + off + 4u);
            if (off + 8u + clen > buf_.size()) break;
            if (std::memcmp(buf_.data() + off, "MTrk", 4) == 0) {
                Track t{};
                t.data = buf_.data() + off + 8u;
                t.pos = 0;
                t.end = clen;
                t.done = (clen == 0);
                if (!t.done) t.next_tick = rd_vlq(t.data, t.pos, t.end);
                tracks_.push_back(t);
            }
            off += 8u + clen;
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
        tail_left_ = kRate; // up to 1s release tail after last MIDI event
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
                const uint64_t dt_us = ((t.next_tick - cur_tick_) * tempo_us_) / div_;
                cur_tick_ = t.next_tick;
                const uint64_t total = dt_us * info_.sample_rate + frac_us_;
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
                if (meta == 0x51u && mlen == 3u && t.pos + 3u <= t.end) {
                    tempo_us_ = (static_cast<uint32_t>(t.data[t.pos]) << 16) |
                                (static_cast<uint32_t>(t.data[t.pos + 1u]) << 8) | t.data[t.pos + 2u];
                    if (!tempo_us_) tempo_us_ = 500000u;
                }
                t.pos = (t.pos + mlen <= t.end) ? (t.pos + mlen) : t.end;
            } else if (status == 0xF0u || status == 0xF7u) {
                const uint32_t slen = rd_vlq(t.data, t.pos, t.end);
                t.pos = (t.pos + slen <= t.end) ? (t.pos + slen) : t.end;
            } else if (status >= 0x80u && status < 0xF0u) {
                const uint8_t hi = status & 0xF0u;
                const size_t need = (hi == 0xC0u || hi == 0xD0u) ? 1u : 2u;
                if (t.pos + need <= t.end) {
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
// 3. Raw OPL3 Register Stream (.opl) Synthesizer via libsndsynth
// ============================================================================
class OplAudioStream final : public AudioStream {
public:
    ~OplAudioStream() override { cleanup(); }

    static bool probe(const uint8_t* data, size_t size, const char* hint_ext) {
        return data && size >= sizeof(abi::OplWrite) && (size % sizeof(abi::OplWrite)) == 0 &&
               ext_eq_ci(hint_ext, "opl");
    }

    bool open(std::vector<uint8_t>&& bytes) {
        cleanup();
        buf_ = std::move(bytes);
        if (buf_.size() < sizeof(abi::OplWrite) || (buf_.size() % sizeof(abi::OplWrite)) != 0) return false;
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
        count_ = buf_.size() / sizeof(abi::OplWrite);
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
        const auto* recs = reinterpret_cast<const abi::OplWrite*>(buf_.data());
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
                const abi::OplWrite& w = recs[idx_];
                if (!have_origin_) { origin_us_ = w.at_us; have_origin_ = true; }
                const uint32_t dt_us = static_cast<uint32_t>(w.at_us - origin_us_);
                const uint64_t target = (static_cast<uint64_t>(dt_us) * info_.sample_rate) / 1000000ULL;
                if (target > rendered_) {
                    const uint64_t gap = target - rendered_;
                    pending_ = gap > info_.sample_rate ? info_.sample_rate : gap;
                    break;
                }
                if (w.bank == abi::kOplLevel) ops_->opl3_set_level(synth_, w.reg, w.value);
                else if (w.bank < 2u) ops_->opl3_write(synth_, w.bank, w.reg, w.value);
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
// 4. External / Pluggable Audio Codec Plugin Adapter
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

    bool seek_us(int64_t pts_us) override {
        if (!handle_ || !plugin_ || !plugin_->seek_us) return false;
        return plugin_->seek_us(handle_, pts_us);
    }

private:
    const KrnlAudioDecoderPlugin* plugin_ = nullptr;
    std::vector<uint8_t>          buf_;
    void*                         handle_ = nullptr;
};

} // namespace

// ============================================================================
// StreamResampler
// ============================================================================
void StreamResampler::reset(uint32_t src_rate, uint32_t src_ch, uint32_t dst_rate, uint32_t dst_ch) {
    src_rate_ = src_rate;
    src_ch_ = src_ch;
    dst_rate_ = dst_rate;
    dst_ch_ = dst_ch;
    phase_ = 0.0;
    have_prev_ = false;
    for (float& v : prev_) v = 0.0f;
}

void StreamResampler::push(const float* src, size_t src_frames, std::vector<float>& out) {
    if (!src || src_frames == 0 || src_rate_ == 0 || dst_rate_ == 0 || src_ch_ == 0 || dst_ch_ == 0)
        return;

    auto mix_frame = [&](const float* f, uint32_t out_c) -> float {
        if (src_ch_ == dst_ch_) return f[out_c];
        if (src_ch_ == 1) return f[0];
        if (dst_ch_ == 1) {
            float sum = 0.0f;
            for (uint32_t c = 0; c < src_ch_; ++c) sum += f[c];
            return sum / static_cast<float>(src_ch_);
        }
        return (out_c < src_ch_) ? f[out_c] : f[0];
    };

    if (src_rate_ == dst_rate_) {
        const size_t base = out.size();
        out.resize(base + src_frames * dst_ch_);
        for (size_t i = 0; i < src_frames; ++i) {
            const float* f = src + i * src_ch_;
            for (uint32_t c = 0; c < dst_ch_; ++c) out[base + i * dst_ch_ + c] = mix_frame(f, c);
        }
        return;
    }

    const double step = static_cast<double>(src_rate_) / static_cast<double>(dst_rate_);
    auto sample_at = [&](int64_t idx, uint32_t c) -> float {
        if (idx < 0) return have_prev_ ? prev_[c < 8 ? c : 0] : mix_frame(src, c);
        const size_t u = static_cast<size_t>(std::min<int64_t>(idx, static_cast<int64_t>(src_frames) - 1));
        return mix_frame(src + u * src_ch_, c);
    };

    while (phase_ < static_cast<double>(src_frames)) {
        const int64_t i0 = static_cast<int64_t>(std::floor(phase_));
        const float frac = static_cast<float>(phase_ - static_cast<double>(i0));
        for (uint32_t c = 0; c < dst_ch_; ++c) {
            const float s0 = sample_at(i0 - 1, c);
            const float s1 = sample_at(i0, c);
            out.push_back(std::clamp(s0 + (s1 - s0) * frac, -1.0f, 1.0f));
        }
        phase_ += step;
    }
    phase_ -= static_cast<double>(src_frames);
    const float* last = src + (src_frames - 1) * src_ch_;
    for (uint32_t c = 0; c < std::min<uint32_t>(dst_ch_, 8u); ++c) prev_[c] = mix_frame(last, c);
    have_prev_ = true;
}

// ============================================================================
// AudioStream::read_s16le
// ============================================================================
size_t AudioStream::read_s16le(int16_t* dst, size_t max_frames, uint32_t out_rate, uint32_t out_ch) {
    if (!dst || max_frames == 0 || info_.sample_rate == 0 || info_.channels == 0) return 0;
    const uint32_t dr = out_rate ? out_rate : info_.sample_rate;
    const uint32_t dc = out_ch ? out_ch : info_.channels;

    auto float_to_s16 = [](float v) -> int16_t {
        v = std::clamp(v, -1.0f, 1.0f);
        const int32_t s = static_cast<int32_t>(v * 32767.0f + (v >= 0.0f ? 0.5f : -0.5f));
        return static_cast<int16_t>(std::clamp<int32_t>(s, -32768, 32767));
    };

    if (dr == info_.sample_rate && dc == info_.channels) {
        scratch_f32_.resize(max_frames * dc);
        const size_t got = read_f32(scratch_f32_.data(), max_frames);
        for (size_t i = 0; i < got * dc; ++i) dst[i] = float_to_s16(scratch_f32_[i]);
        return got;
    }

    if (resamp_rate_ != dr || resamp_ch_ != dc) {
        resampler_.reset(info_.sample_rate, info_.channels, dr, dc);
        resamp_rate_ = dr;
        resamp_ch_ = dc;
        resamp_fifo_.clear();
        resamp_pos_ = 0;
    }

    size_t written = 0;
    constexpr size_t kChunk = 512;
    scratch_f32_.resize(kChunk * info_.channels);
    while (written < max_frames) {
        const size_t avail = (resamp_pos_ <= resamp_fifo_.size()) ? ((resamp_fifo_.size() - resamp_pos_) / dc) : 0;
        if (avail > 0) {
            const size_t take = std::min(max_frames - written, avail);
            for (size_t i = 0; i < take * dc; ++i)
                dst[(written * dc) + i] = float_to_s16(resamp_fifo_[resamp_pos_ + i]);
            resamp_pos_ += take * dc;
            written += take;
            if (resamp_pos_ >= resamp_fifo_.size()) {
                resamp_fifo_.clear();
                resamp_pos_ = 0;
            }
            continue;
        }
        const size_t got = read_f32(scratch_f32_.data(), kChunk);
        if (got == 0) break;
        resamp_fifo_.clear();
        resamp_pos_ = 0;
        resampler_.push(scratch_f32_.data(), got, resamp_fifo_);
    }
    return written;
}

// ============================================================================
// AudioCodecMux
// ============================================================================
AudioCodecMux& AudioCodecMux::instance() {
    static AudioCodecMux* g_mux = nullptr;
    if (!g_mux) g_mux = new AudioCodecMux();
    return *g_mux;
}

bool AudioCodecMux::register_plugin(const KrnlAudioDecoderPlugin* plugin) {
    if (!plugin || plugin->abi_version != kKrnlAudioCodecAbiVersion || !plugin->name ||
        !plugin->probe || !plugin->open || !plugin->read_f32 || !plugin->close)
        return false;
    for (const auto* existing : plugins_)
        if (existing == plugin || std::strcmp(existing->name, plugin->name) == 0) return true;
    plugins_.push_back(plugin);
    return true;
}

size_t AudioCodecMux::scan_plugins(const char* dir_path) {
    const char* dir = (dir_path && dir_path[0]) ? dir_path : "/lib/audio";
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
            using Fn = const KrnlAudioDecoderPlugin* (*)();
            if (Fn fn = reinterpret_cast<Fn>(dlsym(h, "krnl_audio_codec_plugin"))) {
                if (const KrnlAudioDecoderPlugin* p = fn(); register_plugin(p)) ++loaded;
            }
        }
    }
    closedir(d);
    return loaded;
}

std::unique_ptr<AudioStream> AudioCodecMux::open_memory(const uint8_t* data, size_t size,
                                                        const char* hint_ext,
                                                        const char* sf2_path) {
    if (!data || size == 0) return nullptr;
    if (!scanned_default_dir_) {
        scanned_default_dir_ = true;
        (void)scan_plugins("/lib/audio");
    }

    // 1. Registered / drop-in system audio codec plugins (highest priority, extensible).
    for (const KrnlAudioDecoderPlugin* p : plugins_) {
        if (!p->probe(data, size, hint_ext)) continue;
        std::vector<uint8_t> copy(data, data + size);
        KrnlAudioInfo info{};
        if (void* h = p->open(copy.data(), copy.size(), hint_ext, &info)) {
            if (!info.codec[0]) copy_str(info.codec, sizeof(info.codec), p->name);
            if (!info.container[0]) copy_str(info.container, sizeof(info.container), p->name);
            return std::make_unique<PluginAudioStream>(p, std::move(copy), h, info);
        }
    }

    // 2. Built-in lib/media containers & decoders (WAV, AIFF, AU, FLAC, ADTS AAC, MP4/M4A, WebM/MKV, Ogg/Opus/FLAC).
    if (detect_container(data, size) != ContainerId::Unknown) {
        std::vector<uint8_t> copy(data, data + size);
        auto s = std::make_unique<MediaAudioStream>();
        if (s->open(std::move(copy))) return s;
    }

#ifdef KRNL_AUDIO_MUX_SYNTH
    // 3. Built-in libsndsynth renderers (Standard MIDI File, OPL3 register stream).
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

std::unique_ptr<AudioStream> AudioCodecMux::open_file(const char* path, const char* sf2_path) {
    if (!path || !path[0]) return nullptr;
    FILE* f = std::fopen(path, "rb");
    if (!f) return nullptr;
    std::vector<uint8_t> data;
    uint8_t chunk[16384];
    for (;;) {
        const size_t r = std::fread(chunk, 1, sizeof(chunk), f);
        if (r == 0) break;
        data.insert(data.end(), chunk, chunk + r);
    }
    std::fclose(f);
    if (data.empty()) return nullptr;
    return open_memory(data.data(), data.size(), file_extension(path), sf2_path);
}

std::string AudioCodecMux::list_codecs() const {
    std::string out = "containers: wav, aiff, au, flac, adts/aac, mp4/m4a, webm/mkv/mka, ogg";
#ifdef KRNL_AUDIO_MUX_SYNTH
    out += ", midi, opl";
#endif
    out += "\ncodecs: pcm (u8/s8/s16/s24/s32/f32/f64), mulaw, alaw, ima-adpcm, flac, aac-lc, opus";
#ifdef KRNL_AUDIO_MUX_SYNTH
    out += ", midi (sf2/opl3), opl3";
#endif
    if (!plugins_.empty()) {
        out += "\nplugins:";
        for (const KrnlAudioDecoderPlugin* p : plugins_) {
            out += " ";
            out += p->name;
            if (p->formats && p->formats[0]) {
                out += "(";
                out += p->formats;
                out += ")";
            }
        }
    }
    return out;
}

} // namespace media

// ============================================================================
// C ABI Exports (libaudiocodec.so / libaudiocodec.a)
// ============================================================================
namespace {

void* c_open_mem(const uint8_t* data, size_t size, const char* hint_ext,
                 const char* sf2_path, KrnlAudioInfo* out_info) {
    auto s = media::AudioCodecMux::instance().open_memory(data, size, hint_ext, sf2_path);
    if (!s) return nullptr;
    if (out_info) *out_info = s->info();
    return s.release();
}

void* c_open_file(const char* path, const char* sf2_path, KrnlAudioInfo* out_info) {
    auto s = media::AudioCodecMux::instance().open_file(path, sf2_path);
    if (!s) return nullptr;
    if (out_info) *out_info = s->info();
    return s.release();
}

size_t c_read_f32(void* stream, float* dst, size_t max_frames) {
    return stream ? static_cast<media::AudioStream*>(stream)->read_f32(dst, max_frames) : 0;
}

size_t c_read_s16le(void* stream, int16_t* dst, size_t max_frames, uint32_t out_rate, uint32_t out_ch) {
    return stream ? static_cast<media::AudioStream*>(stream)->read_s16le(dst, max_frames, out_rate, out_ch) : 0;
}

bool c_seek_us(void* stream, int64_t pts_us) {
    return stream ? static_cast<media::AudioStream*>(stream)->seek_us(pts_us) : false;
}

void c_close(void* stream) {
    delete static_cast<media::AudioStream*>(stream);
}

bool c_register_plugin(const KrnlAudioDecoderPlugin* plugin) {
    return media::AudioCodecMux::instance().register_plugin(plugin);
}

size_t c_scan_plugins(const char* dir_path) {
    return media::AudioCodecMux::instance().scan_plugins(dir_path);
}

size_t c_list_codecs(char* buf, size_t cap) {
    auto& mux = media::AudioCodecMux::instance();
    (void)mux.scan_plugins("/lib/audio");
    std::string s = mux.list_codecs();
    if (!buf || cap == 0) return s.size();
    const size_t n = std::min(s.size(), cap - 1);
    std::memcpy(buf, s.data(), n);
    buf[n] = '\0';
    return n;
}

constexpr KrnlAudioCodecOps kAudioCodecOps{
    .abi_version     = kKrnlAudioCodecAbiVersion,
    .open_mem        = c_open_mem,
    .open_file       = c_open_file,
    .read_f32        = c_read_f32,
    .read_s16le      = c_read_s16le,
    .seek_us         = c_seek_us,
    .close           = c_close,
    .register_plugin = c_register_plugin,
    .scan_plugins    = c_scan_plugins,
    .list_codecs     = c_list_codecs,
};

} // namespace

extern "C" const KrnlAudioCodecOps* krnl_audio_codec_ops(void) {
    return &kAudioCodecOps;
}
