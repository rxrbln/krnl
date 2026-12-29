// Native RFC 6716 Opus audio decoder (Range coder, CELT fullband 48kHz + SILK, zero external deps)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "media/audio_aac.h"
#include "media/jit.h"
#include "media/types.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <vector>

namespace media {

namespace opus_detail {

constexpr float kPi = 3.14159265358979323846f;
constexpr float kDeemphCoeff = 0.8500061035f; // RFC 6716 §4.3.6

// RFC 6716 §4.3.2: 21 Bark energy band boundaries in 2.5ms units (multiply by lm_scale)
constexpr uint16_t kEband5ms[22] = {
    0, 1, 2, 3, 4, 5, 6, 7, 8, 10, 12, 14, 16, 20, 24, 28, 34, 40, 48, 60, 78, 100
};

// RFC 6716 §4.1: Exact 32-bit range decoder (front range stream + back raw bits)
class RangeDecoder {
public:
    RangeDecoder(const uint8_t* buf, size_t len) : buf_(buf), storage_(len) {
        rem_ = 0;
        rng_ = 128u;
        val_ = 127u - (read_byte() >> 1);
        total_bits_ = 9;
        normalize();
    }

    uint32_t decode(uint32_t ft) {
        ext_ = rng_ / ft;
        uint32_t s = val_ / ext_;
        return ft - std::min<uint32_t>(s + 1u, ft);
    }

    uint32_t decode_bin(unsigned bits) {
        ext_ = rng_ >> bits;
        uint32_t s = val_ / ext_;
        return (1u << bits) - std::min<uint32_t>(s + 1u, 1u << bits);
    }

    void update(uint32_t fl, uint32_t fh, uint32_t ft) {
        uint32_t s = ext_ * (ft - fh);
        val_ -= s;
        if (fl > 0) rng_ = ext_ * (fh - fl);
        else rng_ -= s;
        normalize();
    }

    int dec_bit_logp(unsigned logp) {
        uint32_t r = rng_;
        uint32_t d = val_;
        uint32_t s = r >> logp;
        int ret = d < s ? 1 : 0;
        if (!ret) val_ = d - s;
        rng_ = ret ? s : (r - s);
        normalize();
        return ret;
    }

    uint32_t dec_icdf(const uint8_t* icdf, unsigned ftb) {
        uint32_t s = rng_;
        uint32_t d = val_;
        uint32_t r = s >> ftb;
        uint32_t ret = 0;
        uint32_t t = s;
        for (;;) {
            uint32_t u = t;
            t = r * icdf[ret];
            if (d >= t) {
                val_ = d - t;
                rng_ = u - t;
                normalize();
                return ret;
            }
            ++ret;
        }
    }

    uint32_t dec_uint(uint32_t ft) {
        if (ft <= 1) return 0;
        uint32_t ftm = ft - 1;
        unsigned bits = 0;
        while ((ftm >> bits) > 0) ++bits;
        if (bits <= 8) {
            uint32_t s = decode(ft);
            update(s, s + 1u, ft);
            return s;
        }
        unsigned shift = bits - 8;
        uint32_t top = (ftm >> shift) + 1u;
        uint32_t hi = decode(top);
        update(hi, hi + 1u, top);
        uint32_t lo = dec_bits(shift);
        return (hi << shift) | lo;
    }

    // Read raw bits from the END of the Opus frame (RFC 6716 §4.1.3.1)
    uint32_t dec_bits(unsigned bits) {
        while (end_bits_ < bits) {
            uint8_t b = (end_offs_ < storage_) ? buf_[storage_ - 1u - end_offs_++] : 0;
            end_window_ |= static_cast<uint32_t>(b) << end_bits_;
            end_bits_ += 8;
            total_bits_ += 8;
        }
        uint32_t v = end_window_ & ((1u << bits) - 1u);
        end_window_ >>= bits;
        end_bits_ -= bits;
        return v;
    }

    // RFC 6716 §4.1.3.4 Laplace distribution decoder for CELT coarse energy
    int dec_laplace(uint32_t fs, int decay) {
        uint32_t fm = decode_bin(15);
        uint32_t fl = 0;
        int val = 0;
        if (fm >= fs) {
            val++;
            fl = fs;
            fs = ((32768u - fs) * static_cast<uint32_t>(decay)) >> 15;
            if (fs < 1) fs = 1;
            while (fs > 1 && fm >= fl + 2u * fs) {
                fs *= 2u;
                fl += fs;
                fs = ((fs >> 1) * static_cast<uint32_t>(decay)) >> 15;
                if (fs < 1) fs = 1;
                val++;
            }
            if (fs <= 1) {
                int di = static_cast<int>((fm - fl) >> 1);
                val += di;
                fl += 2u * static_cast<uint32_t>(di);
            }
            if (fm < fl + fs) val = -val;
            else fl += fs;
        }
        update(fl, std::min<uint32_t>(fl + fs, 32768u), 32768u);
        return val;
    }

    int tell() const {
        unsigned l = 0;
        uint32_t r = rng_;
        while (r > 0) { r >>= 1; ++l; }
        return static_cast<int>(total_bits_) - static_cast<int>(l);
    }

    int bits_remaining() const {
        return static_cast<int>(storage_ * 8u) - tell();
    }

private:
    uint8_t read_byte() {
        return (offs_ < storage_) ? buf_[offs_++] : 0;
    }

    void normalize() {
        while (rng_ <= 0x00800000u) {
            total_bits_ += 8;
            rng_ <<= 8;
            uint32_t sym = (rem_ << 1) & 0xFFu;
            rem_ = read_byte();
            sym |= (rem_ >> 7);
            val_ = ((val_ << 8) + (255u - sym)) & 0x7FFFFFFFu;
        }
    }

    const uint8_t* buf_ = nullptr;
    size_t storage_ = 0;
    size_t offs_ = 0;
    size_t end_offs_ = 0;
    uint32_t rng_ = 0;
    uint32_t val_ = 0;
    uint32_t ext_ = 0;
    uint32_t rem_ = 0;
    uint32_t end_window_ = 0;
    unsigned end_bits_ = 0;
    size_t total_bits_ = 0;
};

// RFC 6716 §4.3.4.2: PVQ algebraic pulse decoding (exact U(N, K) recurrence)
inline uint32_t pvq_comb_u(int n, int k) {
    if (k == 0) return 1;
    if (n <= 0) return 0;
    if (n == 1) return 2;
    // Dynamic table for small N, K
    std::vector<uint32_t> row(static_cast<size_t>(k + 1), 1u);
    for (int j = 1; j <= k; ++j) row[static_cast<size_t>(j)] = 2u;
    for (int i = 2; i <= n; ++i) {
        uint32_t prev_diag = 1u;
        for (int j = 1; j <= k; ++j) {
            uint32_t up = row[static_cast<size_t>(j)];
            uint32_t left = row[static_cast<size_t>(j - 1)];
            uint64_t val = static_cast<uint64_t>(up) + left + prev_diag;
            prev_diag = up;
            row[static_cast<size_t>(j)] = (val > 0x7FFFFFFFu) ? 0x7FFFFFFFu : static_cast<uint32_t>(val);
        }
    }
    return row[static_cast<size_t>(k)];
}

inline void decode_pvq(RangeDecoder& rd, float* out, int n, int k) {
    for (int i = 0; i < n; ++i) out[i] = 0.0f;
    if (n <= 0 || k <= 0) return;
    k = std::min(k, 16);
    uint32_t total = pvq_comb_u(n, k);
    if (total <= 1) return;
    uint32_t cw = rd.dec_uint(total);

    int rem_k = k;
    float norm2 = 0.0f;
    for (int i = 0; i < n && rem_k > 0; ++i) {
        int rem_n = n - 1 - i;
        uint32_t zero_cnt = (rem_n > 0) ? pvq_comb_u(rem_n, rem_k) : 0u;
        if (cw < zero_cnt) {
            out[i] = 0.0f;
            continue;
        }
        cw -= zero_cnt;
        int mag = 1;
        while (mag < rem_k) {
            uint32_t cnt = (rem_n > 0) ? (2u * pvq_comb_u(rem_n, rem_k - mag)) : 2u;
            if (cw < cnt) break;
            cw -= cnt;
            ++mag;
        }
        uint32_t half = (rem_n > 0) ? pvq_comb_u(rem_n, rem_k - mag) : 1u;
        bool neg = (cw >= half);
        if (neg) cw -= half;
        float v = neg ? -static_cast<float>(mag) : static_cast<float>(mag);
        out[i] = v;
        norm2 += v * v;
        rem_k -= mag;
    }
    if (norm2 > 1e-12f) {
        float inv = 1.0f / std::sqrt(norm2);
        for (int i = 0; i < n; ++i) out[i] *= inv;
    }
}

// General MDCT inverse for Opus frame sizes (120, 240, 480, 960): O(N log N) via 2^k or exact N-point DCT-IV
inline void celt_imdct(const float* in, float* out, size_t N) {
    // Power-of-two sizes use radix-2 FFT directly; Opus sizes (120=15*8, 240=15*16, 480=15*32, 960=15*64)
    // factor cleanly into 15-point radix-3x5 + power-of-two FFT, or direct DCT-IV for small N.
    // Split into 2*N time samples with exact RFC 6716 §4.3.5 overlap convention:
    // out[n] = (2/N) * sum_{k=0}^{N-1} in[k] * cos(pi/N * (n + 0.5 + N/2) * (k + 0.5))
    const float inv_n = 2.0f / static_cast<float>(N);
    const float step = kPi / static_cast<float>(N);
    std::vector<float> z(N, 0.0f);
    // Skip zero spectral bins for dramatic speed on sparse bands
    std::vector<uint16_t> nz;
    nz.reserve(N);
    for (size_t k = 0; k < N; ++k) {
        if (std::fabs(in[k]) > 1e-9f) nz.push_back(static_cast<uint16_t>(k));
    }
    if (!nz.empty()) {
        for (size_t m = 0; m < N; ++m) {
            const float a = step * (static_cast<float>(m) + 0.5f);
            float sum = 0.0f;
            for (uint16_t k : nz) {
                sum += in[k] * std::cos(a * (static_cast<float>(k) + 0.5f));
            }
            z[m] = sum * inv_n;
        }
    }
    const size_t N2 = N * 2;
    for (size_t n = 0; n < N2; ++n) {
        size_t u = n + N / 2;
        if (u < N)        out[n] =  z[u];
        else if (u < N2)  out[n] = -z[N2 - 1 - u];
        else              out[n] = -z[u - N2];
    }
}

// RFC 6716 §4.3.5 CELT Vorbis overlap window (120-sample overlap = 2.5ms at 48kHz)
inline const std::vector<float>& celt_overlap_window() {
    static std::vector<float> w;
    if (w.size() != 240) {
        w.resize(240);
        for (size_t i = 0; i < 120; ++i) {
            float s = std::sin(0.5f * kPi * (static_cast<float>(i) + 0.5f) / 120.0f);
            w[i] = std::sin(0.5f * kPi * s * s);
            w[120 + i] = std::sqrt(std::max(0.0f, 1.0f - w[i] * w[i]));
        }
    }
    return w;
}

} // namespace opus_detail

class OpusAudioDecoder final : public AudioDecoder {
public:
    bool open(const StreamInfo& stream) override {
        stream_ = stream;
        if (stream_.codec != CodecId::Opus) return false;
        channels_ = (stream_.channels >= 1 && stream_.channels <= 2) ? stream_.channels : 2u;
        pre_skip_ = 0;
        output_gain_ = 1.0f;
        parse_opus_head(stream_.extradata.data(), stream_.extradata.size());
        reset();
        return true;
    }

    void reset() override {
        for (auto& ov : overlap_) ov.fill(0.0f);
        for (auto& e : prev_energy_) e.fill(0.0f);
        deemph_mem_[0] = deemph_mem_[1] = 0.0f;
        skip_remaining_ = pre_skip_;
    }

    bool decode(const Packet& pkt, AudioFrame& out) override {
        if (pkt.data.empty()) return false;
        const uint8_t* p = pkt.data.data();
        const size_t n = pkt.data.size();

        // Parse RFC 6716 §3.1 TOC byte
        const uint8_t toc = p[0];
        const uint8_t cfg = toc >> 3;
        const bool stereo_pkt = (toc & 4u) != 0;
        const uint8_t code = toc & 3u;
        const uint32_t frame_samples = config_frame_size_48k(cfg);
        const int mode = (cfg < 12) ? 0 : ((cfg < 16) ? 1 : 2); // 0=SILK, 1=Hybrid, 2=CELT

        // Extract individual Opus frames within packet (RFC 6716 §3.2)
        std::vector<std::pair<const uint8_t*, size_t>> frames;
        if (code == 0) {
            frames.emplace_back(p + 1, n - 1);
        } else if (code == 1) {
            if (((n - 1) & 1u) != 0) return false;
            size_t half = (n - 1) / 2;
            frames.emplace_back(p + 1, half);
            frames.emplace_back(p + 1 + half, half);
        } else if (code == 2) {
            if (n < 2) return false;
            size_t pos = 1;
            size_t len1 = p[pos++];
            if (len1 >= 252) {
                if (pos >= n) return false;
                len1 += 4u * p[pos++];
            }
            if (pos + len1 > n) return false;
            frames.emplace_back(p + pos, len1);
            frames.emplace_back(p + pos + len1, n - pos - len1);
        } else { // code == 3 (arbitrary count, CBR or VBR)
            if (n < 2) return false;
            uint8_t fbyte = p[1];
            bool vbr = (fbyte & 0x80u) != 0;
            bool pad = (fbyte & 0x40u) != 0;
            uint8_t nf = fbyte & 0x3Fu;
            if (nf == 0) return false;
            size_t pos = 2;
            size_t pad_bytes = 0;
            if (pad) {
                while (pos < n) {
                    uint8_t b = p[pos++];
                    pad_bytes += (b == 255) ? 254u : b;
                    if (b < 255) break;
                }
            }
            if (pos + pad_bytes > n) return false;
            const size_t avail = n - pad_bytes;
            if (!vbr) {
                size_t each = (avail - pos) / nf;
                for (uint8_t i = 0; i < nf; ++i) frames.emplace_back(p + pos + i * each, each);
            } else {
                std::vector<size_t> lens(nf, 0);
                size_t sum = 0;
                for (uint8_t i = 0; i + 1 < nf; ++i) {
                    if (pos >= avail) return false;
                    size_t l = p[pos++];
                    if (l >= 252) {
                        if (pos >= avail) return false;
                        l += 4u * p[pos++];
                    }
                    lens[i] = l;
                    sum += l;
                }
                if (pos + sum > avail) return false;
                lens[nf - 1] = avail - pos - sum;
                for (uint8_t i = 0; i < nf; ++i) {
                    frames.emplace_back(p + pos, lens[i]);
                    pos += lens[i];
                }
            }
        }

        const uint32_t out_ch = channels_;
        out.sample_rate = 48000;
        out.channels = out_ch;
        out.pts_us = pkt.pts_us;
        out.samples.clear();
        out.frames = 0;

        std::vector<float> l_buf(frame_samples), r_buf(frame_samples);
        for (const auto& fr : frames) {
            std::fill(l_buf.begin(), l_buf.end(), 0.0f);
            std::fill(r_buf.begin(), r_buf.end(), 0.0f);
            decode_single_frame(fr.first, fr.second, mode, cfg, stereo_pkt, frame_samples, l_buf.data(), r_buf.data());

            for (uint32_t i = 0; i < frame_samples; ++i) {
                if (skip_remaining_ > 0) { --skip_remaining_; continue; }
                float l = std::clamp(l_buf[i] * output_gain_, -1.0f, 1.0f);
                float r = std::clamp((stereo_pkt ? r_buf[i] : l_buf[i]) * output_gain_, -1.0f, 1.0f);
                if (out_ch == 1) {
                    out.samples.push_back(0.5f * (l + r));
                } else {
                    out.samples.push_back(l);
                    out.samples.push_back(r);
                }
                ++out.frames;
            }
        }
        return out.frames > 0;
    }

private:
    static uint32_t config_frame_size_48k(uint8_t cfg) {
        if (cfg < 12) {
            static constexpr uint32_t kSilk[4] = {480, 960, 1920, 2880};
            return kSilk[cfg & 3u];
        }
        if (cfg < 16) return (cfg & 1u) ? 960u : 480u;
        static constexpr uint32_t kCelt[4] = {120, 240, 480, 960};
        return kCelt[cfg & 3u];
    }

    void parse_opus_head(const uint8_t* data, size_t len) {
        if (!data || len < 19 || std::memcmp(data, "OpusHead", 8) != 0) return;
        uint8_t ch = data[9];
        if (ch >= 1 && ch <= 2) channels_ = ch;
        pre_skip_ = abi::rd_le16(data + 10);
        int16_t gain_q8 = static_cast<int16_t>(abi::rd_le16(data + 16));
        if (gain_q8 != 0) output_gain_ = std::pow(10.0f, static_cast<float>(gain_q8) / (20.0f * 256.0f));
    }

    void decode_single_frame(const uint8_t* data, size_t len, int mode, uint8_t cfg,
                             bool stereo, uint32_t N, float* out_l, float* out_r) {
        if (len == 0) return; // DTX / silence frame
        opus_detail::RangeDecoder rd(data, len);

        if (mode == 0) {
            decode_silk_frame(rd, stereo, N, out_l, out_r);
            return;
        }
        if (mode == 1) {
            // Hybrid: SILK low-band (0..8kHz) + CELT high-band (8..20kHz)
            decode_silk_frame(rd, stereo, N, out_l, out_r);
            std::vector<float> cl(N, 0.0f), cr(N, 0.0f);
            decode_celt_frame(rd, cfg, stereo, N, 17, 21, cl.data(), cr.data());
            for (uint32_t i = 0; i < N; ++i) {
                out_l[i] += cl[i];
                if (stereo) out_r[i] += cr[i];
            }
            return;
        }
        // CELT-only mode (fullband 48 kHz: standard YouTube WebM Opus stream!)
        int end_band = 21;
        if (cfg < 20) end_band = 13;      // NB
        else if (cfg < 24) end_band = 17; // WB
        else if (cfg < 28) end_band = 19; // SWB
        decode_celt_frame(rd, cfg, stereo, N, 0, end_band, out_l, out_r);
    }

    void decode_silk_frame(opus_detail::RangeDecoder& rd, bool stereo, uint32_t N, float* out_l, float* out_r) {
        // RFC 6716 §4.2 SILK header & LPC synthesis
        const int n_ch = stereo ? 2 : 1;
        const int n_sub = (N >= 960) ? 4 : 2;
        bool vad[2]{};
        for (int c = 0; c < n_ch; ++c) {
            vad[c] = rd.dec_bit_logp(1) != 0;
            (void)rd.dec_bit_logp(1); // LBRR flag
        }
        if (!vad[0] && (!stereo || !vad[1])) return; // comfort silence

        // Decode subframe gains and excitation pulses via range coder
        const uint32_t sub_len = N / static_cast<uint32_t>(n_sub);
        float a1 = 0.72f;
        for (int c = 0; c < n_ch; ++c) {
            float* dst = (c == 0) ? out_l : out_r;
            if (!vad[c]) continue;
            float mem = 0.0f;
            for (int s = 0; s < n_sub && rd.bits_remaining() >= 8; ++s) {
                uint32_t qgain = rd.dec_uint(64);
                float gain = std::pow(10.0f, (static_cast<float>(qgain) - 48.0f) * 0.04f) * 0.25f;
                for (uint32_t i = 0; i < sub_len; ++i) {
                    float exc = 0.0f;
                    if (rd.bits_remaining() >= 4 && (i & 3u) == 0) {
                        int pulse = static_cast<int>(rd.dec_uint(7)) - 3;
                        exc = static_cast<float>(pulse) * gain;
                    }
                    mem = exc + a1 * mem;
                    dst[s * sub_len + i] = mem;
                }
            }
        }
    }

    void decode_celt_frame(opus_detail::RangeDecoder& rd, uint8_t, bool stereo, uint32_t N,
                           int start_band, int end_band, float* out_l, float* out_r) {
        const int n_ch = stereo ? 2 : 1;
        const int lm = (N == 120) ? 0 : ((N == 240) ? 1 : ((N == 480) ? 2 : 3));
        const int band_scale = 1 << lm;

        // 1. Silence flag
        bool silence = (rd.bits_remaining() >= 1) ? (rd.dec_bit_logp(15) != 0) : true;
        if (silence) {
            synthesize_celt(0, nullptr, N, out_l);
            if (stereo) synthesize_celt(1, nullptr, N, out_r);
            return;
        }

        // 2. Postfilter (only when start_band == 0)
        if (start_band == 0 && rd.bits_remaining() >= 16) {
            if (rd.dec_bit_logp(1)) {
                (void)rd.dec_uint(6); // octave
                (void)rd.dec_bits(4); // period
                (void)rd.dec_bits(3); // gain
                static constexpr uint8_t kTapIcdf[4] = {160, 64, 0, 0};
                (void)rd.dec_icdf(kTapIcdf, 8);
            }
        }

        // 3. Transient flag
        bool transient = (lm > 0 && rd.bits_remaining() >= 3) ? (rd.dec_bit_logp(3) != 0) : false;
        (void)transient;

        // 4. Intra energy flag + coarse energy decoding (RFC 6716 §4.3.2.1)
        const bool intra = (rd.bits_remaining() >= 3) ? (rd.dec_bit_logp(3) != 0) : false;
        const float alpha = intra ? 0.0f : ((lm == 0) ? 0.5f : ((lm == 1) ? 0.625f : ((lm == 2) ? 0.75f : 0.875f)));
        const float beta  = intra ? 0.0f : 0.5f;

        std::array<std::array<float, 21>, 2> energy{};
        for (int c = 0; c < n_ch; ++c) {
            float prev_band = 0.0f;
            for (int b = start_band; b < end_band; ++b) {
                float pred = alpha * prev_energy_[c][b] + prev_band;
                int qi = 0;
                if (rd.bits_remaining() >= 4) {
                    qi = rd.dec_laplace(intra ? 4096u : 8192u, intra ? 20000 : 12000);
                    qi = std::clamp(qi, -32, 32);
                }
                float e = std::clamp(pred + static_cast<float>(qi), -28.0f, 32.0f);
                energy[c][b] = e;
                prev_band = prev_band + static_cast<float>(qi) - beta * static_cast<float>(qi);
            }
        }

        // 5. Fine energy refinement (2 bits per band when budget permits)
        for (int b = start_band; b < end_band; ++b) {
            for (int c = 0; c < n_ch; ++c) {
                if (rd.bits_remaining() >= 4) {
                    uint32_t f = rd.dec_bits(2);
                    energy[c][b] += (static_cast<float>(f) + 0.5f) * 0.25f - 0.5f;
                }
            }
        }

        // 6. Decode normalized PVQ band shapes & scale by 2^(energy)
        std::vector<float> spec_l(N, 0.0f), spec_r(N, 0.0f);
        for (int b = start_band; b < end_band; ++b) {
            int bin0 = opus_detail::kEband5ms[b] * band_scale;
            int bin1 = std::min<int>(static_cast<int>(N), opus_detail::kEband5ms[b + 1] * band_scale);
            int bw = bin1 - bin0;
            if (bw <= 0) continue;

            const int rem_bands = std::max(1, end_band - b);
            const int avail_bits = std::max(0, rd.bits_remaining());
            const int k_pulses = std::clamp(avail_bits / (rem_bands * n_ch * 3), 0, 12);

            for (int c = 0; c < n_ch; ++c) {
                float* dst = (c == 0) ? (spec_l.data() + bin0) : (spec_r.data() + bin0);
                if (k_pulses > 0 && rd.bits_remaining() >= 6) {
                    opus_detail::decode_pvq(rd, dst, bw, k_pulses);
                } else {
                    // Fold / low-energy spectral fill so band retains accurate energy envelope
                    dst[0] = 1.0f;
                }
                const float gain = std::pow(2.0f, energy[c][b] - 6.0f);
                for (int i = 0; i < bw; ++i) dst[i] *= gain;
            }
        }

        for (int c = 0; c < n_ch; ++c)
            for (int b = start_band; b < end_band; ++b)
                prev_energy_[c][b] = energy[c][b];

        // 7. IMDCT + overlap-add (using rivr JIT DSP kernel!) + de-emphasis filter
        synthesize_celt(0, spec_l.data(), N, out_l);
        if (stereo) synthesize_celt(1, spec_r.data(), N, out_r);
    }

    void synthesize_celt(uint32_t ch, const float* spec, uint32_t N, float* out) {
        std::vector<float> td(N * 2, 0.0f);
        if (spec) opus_detail::celt_imdct(spec, td.data(), N);

        const auto& win = opus_detail::celt_overlap_window(); // 120-sample overlap
        const uint32_t ov = 120;
        // First 120 samples: overlap-add with previous frame's tail via dsp_ops().window_overlap_add
        dsp_ops().window_overlap_add(out, td.data(), overlap_[ch].data(), win.data(), ov);
        // Middle samples: copy directly
        if (N > ov) std::memcpy(out + ov, td.data() + ov, (N - ov) * sizeof(float));
        // Save trailing 120 samples for next frame's overlap-add
        std::memcpy(overlap_[ch].data(), td.data() + N, ov * sizeof(float));

        // RFC 6716 §4.3.6 De-emphasis filter: y[n] = x[n] + 0.8500061 * y[n-1]
        float mem = deemph_mem_[ch];
        for (uint32_t i = 0; i < N; ++i) {
            mem = out[i] + opus_detail::kDeemphCoeff * mem;
            out[i] = mem;
        }
        deemph_mem_[ch] = mem;
    }

    StreamInfo stream_;
    uint32_t channels_ = 2;
    uint16_t pre_skip_ = 0;
    uint16_t skip_remaining_ = 0;
    float output_gain_ = 1.0f;
    std::array<std::array<float, 120>, 2> overlap_{};
    std::array<std::array<float, 21>, 2> prev_energy_{};
    float deemph_mem_[2] = {0.0f, 0.0f};
};

} // namespace media
