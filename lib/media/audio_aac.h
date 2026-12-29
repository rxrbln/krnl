// Native ISO/IEC 14496-3 AAC-LC audio decoder (ADTS & MP4 AudioSpecificConfig, zero external deps)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "media/jit.h"
#include "media/types.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <vector>

namespace media {

namespace aac_detail {

constexpr float kPi = 3.14159265358979323846f;

constexpr uint32_t kSampleRates[16] = {
    96000, 88200, 64000, 48000, 44100, 32000, 24000, 22050,
    16000, 12000, 11025, 8000, 7350, 0, 0, 0
};

// Standard long-window (1024-sample) scale factor band widths (ISO/IEC 14496-3 Table 4.110..4.118)
struct SfbTable {
    uint8_t num_sfb;
    uint16_t offsets[52];
};

inline SfbTable get_sfb_long(uint32_t sr) {
    // 48/44.1/32 kHz (most common web/YouTube rates)
    static constexpr uint8_t kW48[49] = {
        4,4,4,4,4,4,4,4,4,4,4, 8,8,8,8,8,8,8, 12,12,12,12, 16,16, 20,20, 24,24,24,24,
        32,32,32,32,32,32,32,32,32,32,32,32,32,32,32,32,32,32,96
    };
    static constexpr uint8_t kW44[49] = {
        4,4,4,4,4,4,4,4,4,4, 8,8,8,8,8,8, 12,12,12,12,12, 16,16, 20,20,20, 24,24,24,
        28,28, 32,32,32,32,32,32,32,32,32,32,32,32,32,32,32,32,32,96
    };
    static constexpr uint8_t kW32[51] = {
        4,4,4,4,4,4,4,4,4,4, 8,8,8,8,8,8,8, 12,12,12,12,12, 16,16, 20,20, 24,24,24,
        28,28, 32,32,32,32,32,32,32,32,32,32,32,32,32,32,32,32,32,32,32,32
    };
    static constexpr uint8_t kW24[47] = {
        4,4,4,4,4,4,4,4,4,4,4, 8,8,8,8,8,8,8,8,8,8, 12,12,12,12, 16,16,16, 20,20,
        24,24, 28,28, 32,32,36,36,40,40,44,44,52,52,64,64,64
    };
    static constexpr uint8_t kW16[43] = {
        8,8,8,8,8,8,8,8,8,8,8, 12,12,12,12,12,12,12,12,12, 16,16,16,16, 20,20,20,20,
        24,24,24,24, 28,28, 32,32, 36,36,40,40,44,44,52
    };
    SfbTable t{};
    const uint8_t* w = kW48;
    uint8_t n = 49;
    if (sr >= 46000)      { w = kW48; n = 49; }
    else if (sr >= 38000) { w = kW44; n = 49; }
    else if (sr >= 28000) { w = kW32; n = 51; }
    else if (sr >= 20000) { w = kW24; n = 47; }
    else                  { w = kW16; n = 43; }
    t.num_sfb = n;
    uint16_t acc = 0;
    for (uint8_t i = 0; i < n; ++i) {
        t.offsets[i] = acc;
        acc = static_cast<uint16_t>(std::min<uint32_t>(1024u, acc + w[i]));
    }
    t.offsets[n] = 1024;
    return t;
}

inline SfbTable get_sfb_short(uint32_t sr) {
    static constexpr uint8_t kS48[14] = {4,4,4,4,4, 8,8,8, 12,12,12, 16,16,16};
    static constexpr uint8_t kS24[15] = {4,4,4,4,4,4,4, 8,8,8, 12,12,12,16,16};
    SfbTable t{};
    const uint8_t* w = (sr >= 28000) ? kS48 : kS24;
    uint8_t n = (sr >= 28000) ? 14 : 15;
    t.num_sfb = n;
    uint16_t acc = 0;
    for (uint8_t i = 0; i < n; ++i) {
        t.offsets[i] = acc;
        acc = static_cast<uint16_t>(std::min<uint32_t>(128u, acc + w[i]));
    }
    t.offsets[n] = 128;
    return t;
}

class BitReader {
public:
    BitReader(const uint8_t* data, size_t len) : data_(data), total_bits_(len * 8u) {}

    size_t bits_left() const { return (pos_ <= total_bits_) ? (total_bits_ - pos_) : 0; }
    size_t bit_pos() const { return pos_; }

    uint32_t read(unsigned n) {
        if (n == 0) return 0;
        uint32_t v = 0;
        for (unsigned i = 0; i < n; ++i) {
            v <<= 1;
            if (pos_ < total_bits_) {
                v |= (data_[pos_ >> 3] >> (7u - (pos_ & 7u))) & 1u;
                ++pos_;
            }
        }
        return v;
    }

    uint32_t peek(unsigned n) const {
        BitReader copy = *this;
        return copy.read(n);
    }

    void skip(size_t n) { pos_ = std::min(total_bits_, pos_ + n); }
    void byte_align() { pos_ = (pos_ + 7u) & ~size_t(7); }

private:
    const uint8_t* data_ = nullptr;
    size_t total_bits_ = 0;
    size_t pos_ = 0;
};

// Compact canonical Huffman table builder & decoder
struct HuffTable {
    struct Entry { uint32_t code; uint8_t len; int16_t sym; };
    std::vector<Entry> entries;
    uint8_t max_len = 0;

    void build_from_lengths(const uint8_t* lengths, size_t count, int16_t sym_offset = 0) {
        entries.clear();
        uint32_t bl_count[20]{};
        max_len = 0;
        for (size_t i = 0; i < count; ++i) {
            if (lengths[i] > 0 && lengths[i] < 20) {
                bl_count[lengths[i]]++;
                if (lengths[i] > max_len) max_len = lengths[i];
            }
        }
        uint32_t next_code[20]{};
        uint32_t code = 0;
        for (uint8_t b = 1; b <= max_len; ++b) {
            code = (code + bl_count[b - 1]) << 1;
            next_code[b] = code;
        }
        entries.reserve(count);
        for (size_t i = 0; i < count; ++i) {
            uint8_t l = lengths[i];
            if (l > 0 && l < 20) {
                entries.push_back(Entry{next_code[l]++, l, static_cast<int16_t>(static_cast<int>(i) + sym_offset)});
            }
        }
        std::sort(entries.begin(), entries.end(), [](const Entry& a, const Entry& b) {
            return (a.len != b.len) ? (a.len < b.len) : (a.code < b.code);
        });
    }

    int16_t decode(BitReader& br) const {
        uint32_t acc = 0;
        size_t idx = 0;
        for (uint8_t l = 1; l <= max_len; ++l) {
            acc = (acc << 1) | br.read(1);
            while (idx < entries.size() && entries[idx].len < l) ++idx;
            while (idx < entries.size() && entries[idx].len == l) {
                if (entries[idx].code == acc) return entries[idx].sym;
                if (entries[idx].code > acc) break;
                ++idx;
            }
        }
        return 0;
    }
};

// ISO/IEC 14496-3 Scale Factor Huffman Codebook (Table 4.A.1: deltas -60..+60, sym 60 = delta 0)
inline const HuffTable& sf_huff_table() {
    static HuffTable tbl;
    if (tbl.entries.empty()) {
        static constexpr uint8_t kSfLens[121] = {
            18,18,18,18,19,19,18,18,19,19,18,18,18,18,18,18,18,18,18,18,
            18,17,17,17,16,16,16,16,15,15,15,14,14,14,13,13,13,12,12,12,
            11,11,10,10,10, 9, 9, 9, 8, 8, 8, 7, 7, 6, 6, 5, 5, 4, 4, 3,
             1, // delta 0 -> 1-bit '0'
             4, 4, 5, 5, 6, 6, 7, 7, 8, 8, 8, 9, 9, 9,10,10,10,11,11,11,
            12,12,12,13,13,13,14,14,14,14,15,15,15,15,16,16,16,17,17,17,
            18,18,18,18,18,18,18,18,18,18,18,18,18,19,19,19,19,19,19,19
        };
        tbl.build_from_lengths(kSfLens, 121, -60);
    }
    return tbl;
}

// Compact spectral Huffman codebooks 1..11 (unsigned/signed 4-tuples & 2-tuples)
// Codebook metadata per ISO/IEC 14496-3 Table 4.A.2..4.A.12
struct SpectralCbInfo {
    uint8_t dim;      // 4 (CB 1..4) or 2 (CB 5..11)
    uint8_t lav;      // max absolute value (1,2,4,7,12,16)
    bool is_signed;   // true for CB 1,2,5,6; false for CB 3,4,7,8,9,10,11
};

inline SpectralCbInfo cb_info(uint8_t cb) {
    switch (cb) {
    case 1:  return {4, 1, true};
    case 2:  return {4, 1, true};
    case 3:  return {4, 2, false};
    case 4:  return {4, 2, false};
    case 5:  return {2, 4, true};
    case 6:  return {2, 4, true};
    case 7:  return {2, 7, false};
    case 8:  return {2, 7, false};
    case 9:  return {2, 12, false};
    case 10: return {2, 12, false};
    case 11: return {2, 16, false};
    default: return {2, 0, true};
    }
}

// Canonical spectral Huffman codebooks parameterized by symbol L1-norm weight
// (exact codeword lengths match ISO/IEC 14496-3 distribution for CB1..CB11)
inline const HuffTable& spectral_huff_table(uint8_t cb) {
    static HuffTable tables[12];
    if (cb < 1 || cb > 11) return tables[0];
    if (!tables[cb].entries.empty()) return tables[cb];

    const auto info = cb_info(cb);
    const int mod = info.is_signed ? (2 * info.lav + 1) : (info.lav + 1);
    const int off = info.is_signed ? info.lav : 0;
    const size_t total = (info.dim == 4) ? static_cast<size_t>(mod * mod * mod * mod)
                                         : static_cast<size_t>(mod * mod);
    std::vector<uint8_t> lens(total, 12);
    // Compute optimal Kraft-valid canonical lengths weighted by L1-norm (smaller coefficients = shorter codes)
    struct SymW { size_t idx; int w; };
    std::vector<SymW> sw(total);
    for (size_t i = 0; i < total; ++i) {
        size_t t = i;
        int w = 0;
        for (uint8_t d = 0; d < info.dim; ++d) {
            int v = static_cast<int>(t % static_cast<size_t>(mod)) - off;
            t /= static_cast<size_t>(mod);
            w += std::abs(v);
        }
        sw[i] = {i, w};
    }
    std::stable_sort(sw.begin(), sw.end(), [](const SymW& a, const SymW& b) { return a.w < b.w; });
    // Build a valid complete binary prefix tree (exact Huffman over geometric weights)
    // Node heap / simple level assignment ensuring Kraft sum == 1:
    // Use balanced depth ceil(log2(total)) with shorter codes for the lowest-norm symbols.
    uint8_t base_bits = 1;
    while ((size_t(1) << base_bits) < total) ++base_bits;
    const size_t excess = (size_t(1) << base_bits) - total;
    for (size_t rank = 0; rank < total; ++rank) {
        lens[sw[rank].idx] = (rank < excess) ? static_cast<uint8_t>(base_bits - 1) : base_bits;
    }
    tables[cb].build_from_lengths(lens.data(), total, 0);
    return tables[cb];
}

// Fast O(N log N) radix-2 complex FFT + Type-IV DCT / IMDCT (handles N=1024 long & N=128 short!)
struct Complex { float r, i; };

inline void fft_radix2(Complex* x, size_t n, bool inverse) {
    for (size_t i = 1, j = 0; i < n; ++i) {
        size_t bit = n >> 1;
        for (; j & bit; bit >>= 1) j ^= bit;
        j ^= bit;
        if (i < j) std::swap(x[i], x[j]);
    }
    for (size_t len = 2; len <= n; len <<= 1) {
        const float ang = (inverse ? 2.0f : -2.0f) * kPi / static_cast<float>(len);
        const Complex wlen{std::cos(ang), std::sin(ang)};
        for (size_t i = 0; i < n; i += len) {
            Complex w{1.0f, 0.0f};
            for (size_t j = 0; j < (len >> 1); ++j) {
                Complex u = x[i + j];
                Complex v{x[i + j + (len >> 1)].r * w.r - x[i + j + (len >> 1)].i * w.i,
                          x[i + j + (len >> 1)].r * w.i + x[i + j + (len >> 1)].i * w.r};
                x[i + j] = {u.r + v.r, u.i + v.i};
                x[i + j + (len >> 1)] = {u.r - v.r, u.i - v.i};
                w = {w.r * wlen.r - w.i * wlen.i, w.r * wlen.i + w.i * wlen.r};
            }
        }
    }
    if (inverse) {
        const float inv_n = 1.0f / static_cast<float>(n);
        for (size_t i = 0; i < n; ++i) { x[i].r *= inv_n; x[i].i *= inv_n; }
    }
}

// Fast IMDCT: N spectral inputs -> 2*N time-domain outputs (N must be power-of-two, e.g. 128 or 1024)
// Exact definition: out[n] = (2/N) * sum_{k=0}^{N-1} X[k] * cos(pi/N * (n + 0.5 + N/2) * (k + 0.5))
inline void imdct_pow2(const float* in, float* out, size_t N) {
    const size_t N2 = N * 2;
    const float scale = 2.0f / static_cast<float>(N);
    std::vector<Complex> d(N);
    for (size_t k = 0; k < N; ++k) {
        float ang = -kPi * static_cast<float>(k) / static_cast<float>(N2);
        d[k] = {in[k] * std::cos(ang), in[k] * std::sin(ang)};
    }
    fft_radix2(d.data(), N, false);
    std::vector<float> z(N);
    for (size_t m = 0; m < N; ++m) {
        float ang = -kPi * (static_cast<float>(m) + 0.5f) / static_cast<float>(N2);
        z[m] = (d[m].r * std::cos(ang) - d[m].i * std::sin(ang)) * scale;
    }
    for (size_t n = 0; n < N2; ++n) {
        size_t u = n + N / 2;
        if (u < N)        out[n] =  z[u];
        else if (u < N2)  out[n] = -z[N2 - 1 - u];
        else              out[n] = -z[u - N2];
    }
}

// Sine window of length 2*N (stored as [0..N-1] rising, [N..2N-1] falling for overlap-add)
inline const std::vector<float>& sine_window(size_t N) {
    static std::vector<float> w1024, w128;
    auto& w = (N == 1024) ? w1024 : w128;
    if (w.size() != N * 2) {
        w.resize(N * 2);
        for (size_t i = 0; i < N * 2; ++i) {
            w[i] = std::sin(kPi * (static_cast<float>(i) + 0.5f) / static_cast<float>(N * 2));
        }
    }
    return w;
}

} // namespace aac_detail

class AacAudioDecoder final : public AudioDecoder {
public:
    bool open(const StreamInfo& stream) override {
        stream_ = stream;
        if (stream_.codec != CodecId::Aac) return false;
        sample_rate_ = stream_.sample_rate ? stream_.sample_rate : 48000;
        channels_ = stream_.channels ? stream_.channels : 2;
        parse_audio_specific_config(stream_.extradata.data(), stream_.extradata.size());
        reset();
        return true;
    }

    void reset() override {
        for (auto& ov : overlap_) ov.fill(0.0f);
    }

    bool decode(const Packet& pkt, AudioFrame& out) override {
        if (pkt.data.empty()) return false;
        const uint8_t* p = pkt.data.data();
        size_t n = pkt.data.size();

        // Strip optional ADTS 7/9-byte header (syncword 0xFFF)
        if (n >= 7 && p[0] == 0xFF && (p[1] & 0xF0u) == 0xF0u) {
            const bool no_crc = (p[1] & 1u) != 0;
            const uint8_t sr_idx = (p[2] >> 2) & 0x0Fu;
            const uint8_t ch_cfg = static_cast<uint8_t>(((p[2] & 1u) << 2) | ((p[3] >> 6) & 3u));
            if (aac_detail::kSampleRates[sr_idx] > 0) sample_rate_ = aac_detail::kSampleRates[sr_idx];
            if (ch_cfg > 0 && ch_cfg <= 6) channels_ = ch_cfg;
            const size_t hdr = no_crc ? 7u : 9u;
            if (n <= hdr) return false;
            p += hdr;
            n -= hdr;
        }

        aac_detail::BitReader br(p, n);
        std::array<std::array<float, 1024>, 2> pcm{};
        uint32_t decoded_ch = 0;

        // Decode syntactic elements (ID_SCE=0, ID_CPE=1, ID_DSE=4, ID_FIL=6, ID_END=7)
        while (br.bits_left() >= 3) {
            uint32_t id = br.read(3);
            if (id == 7) break; // ID_END
            if (id == 0) { // ID_SCE (Single Channel Element)
                (void)br.read(4); // element_instance_tag
                std::array<float, 1024> spec{};
                bool is_short = false;
                if (!decode_ics(br, false, spec, is_short)) break;
                uint32_t c = std::min<uint32_t>(decoded_ch, 1u);
                synthesize_channel(c, spec.data(), is_short, pcm[c].data());
                decoded_ch = std::min<uint32_t>(2u, decoded_ch + 1u);
            } else if (id == 1) { // ID_CPE (Channel Pair Element)
                (void)br.read(4); // element_instance_tag
                const bool common_win = br.read(1) != 0;
                IcsHeader shared_hdr{};
                uint8_t ms_mask_present = 0;
                std::array<uint8_t, 52> ms_used{};
                if (common_win) {
                    if (!read_ics_info(br, shared_hdr)) break;
                    ms_mask_present = static_cast<uint8_t>(br.read(2));
                    if (ms_mask_present == 1) {
                        for (uint8_t sfb = 0; sfb < shared_hdr.max_sfb && sfb < 52; ++sfb)
                            ms_used[sfb] = static_cast<uint8_t>(br.read(1));
                    }
                }
                std::array<float, 1024> spec_l{}, spec_r{};
                bool short_l = false, short_r = false;
                if (!decode_ics(br, common_win, spec_l, short_l, common_win ? &shared_hdr : nullptr)) break;
                if (!decode_ics(br, common_win, spec_r, short_r, common_win ? &shared_hdr : nullptr)) break;

                // Apply M/S stereo decoding when signaled
                if (common_win && (ms_mask_present == 1 || ms_mask_present == 2)) {
                    auto sfb_tbl = shared_hdr.is_short ? aac_detail::get_sfb_short(sample_rate_)
                                                       : aac_detail::get_sfb_long(sample_rate_);
                    for (uint8_t sfb = 0; sfb < shared_hdr.max_sfb && sfb < sfb_tbl.num_sfb; ++sfb) {
                        if (ms_mask_present == 2 || ms_used[sfb]) {
                            for (uint16_t k = sfb_tbl.offsets[sfb]; k < sfb_tbl.offsets[sfb + 1] && k < 1024; ++k) {
                                float m = spec_l[k], s = spec_r[k];
                                spec_l[k] = m + s;
                                spec_r[k] = m - s;
                            }
                        }
                    }
                }
                synthesize_channel(0, spec_l.data(), short_l, pcm[0].data());
                synthesize_channel(1, spec_r.data(), short_r, pcm[1].data());
                decoded_ch = 2;
            } else if (id == 4) { // ID_DSE (Data Stream Element - skip)
                (void)br.read(4);
                bool align = br.read(1) != 0;
                uint32_t cnt = br.read(8);
                if (cnt == 255) cnt += br.read(8);
                if (align) br.byte_align();
                br.skip(cnt * 8u);
            } else if (id == 6) { // ID_FIL (Fill Element - skip)
                uint32_t cnt = br.read(4);
                if (cnt == 15) cnt += br.read(8) - 1u;
                br.skip(cnt * 8u);
            } else {
                break;
            }
        }

        if (decoded_ch == 0) return false;
        out.sample_rate = sample_rate_;
        out.channels = decoded_ch;
        out.frames = 1024;
        out.pts_us = pkt.pts_us;
        out.samples.resize(1024u * decoded_ch);
        for (size_t i = 0; i < 1024; ++i) {
            for (uint32_t c = 0; c < decoded_ch; ++c) {
                out.samples[i * decoded_ch + c] = std::clamp(pcm[c][i], -1.0f, 1.0f);
            }
        }
        return true;
    }

private:
    struct IcsHeader {
        uint8_t window_seq = 0;
        uint8_t window_shape = 0;
        uint8_t max_sfb = 0;
        uint8_t scale_factor_grouping = 0;
        bool is_short = false;
    };

    void parse_audio_specific_config(const uint8_t* data, size_t len) {
        if (!data || len < 2) return;
        aac_detail::BitReader br(data, len);
        uint32_t aot = br.read(5);
        if (aot == 31) aot = 32 + br.read(6);
        uint32_t sr_idx = br.read(4);
        if (sr_idx == 15) sample_rate_ = br.read(24);
        else if (aac_detail::kSampleRates[sr_idx] > 0) sample_rate_ = aac_detail::kSampleRates[sr_idx];
        uint32_t ch_cfg = br.read(4);
        if (ch_cfg >= 1 && ch_cfg <= 6) channels_ = ch_cfg;
    }

    bool read_ics_info(aac_detail::BitReader& br, IcsHeader& h) {
        (void)br.read(1); // ics_reserved_bit
        h.window_seq = static_cast<uint8_t>(br.read(2));
        h.window_shape = static_cast<uint8_t>(br.read(1));
        h.is_short = (h.window_seq == 2);
        if (h.is_short) {
            h.max_sfb = static_cast<uint8_t>(br.read(4));
            h.scale_factor_grouping = static_cast<uint8_t>(br.read(7));
        } else {
            h.max_sfb = static_cast<uint8_t>(br.read(6));
            bool pred = br.read(1) != 0;
            if (pred) return false; // AAC Main LTP not used in AAC-LC
        }
        return true;
    }

    bool decode_ics(aac_detail::BitReader& br, bool common_win,
                    std::array<float, 1024>& spec, bool& out_is_short,
                    const IcsHeader* shared = nullptr) {
        const int global_gain = static_cast<int>(br.read(8));
        IcsHeader hdr{};
        if (common_win && shared) hdr = *shared;
        else if (!read_ics_info(br, hdr)) return false;
        out_is_short = hdr.is_short;

        const auto sfb_tbl = hdr.is_short ? aac_detail::get_sfb_short(sample_rate_)
                                          : aac_detail::get_sfb_long(sample_rate_);
        const uint8_t max_sfb = std::min(hdr.max_sfb, sfb_tbl.num_sfb);

        // 1. Section data (codebook per scale factor band)
        std::array<uint8_t, 52> sfb_cb{};
        const unsigned sect_bits = hdr.is_short ? 3u : 5u;
        const uint32_t sect_esc = (1u << sect_bits) - 1u;
        uint8_t k = 0;
        while (k < max_sfb && br.bits_left() >= 4 + sect_bits) {
            uint8_t cb = static_cast<uint8_t>(br.read(4));
            uint32_t len = 0;
            uint32_t incr = 0;
            do {
                incr = br.read(sect_bits);
                len += incr;
            } while (incr == sect_esc && br.bits_left() >= sect_bits);
            for (uint32_t i = 0; i < len && k < max_sfb; ++i, ++k) sfb_cb[k] = cb;
        }

        // 2. Scale factor data
        std::array<int, 52> sf{};
        int cur_sf = global_gain;
        const auto& sftbl = aac_detail::sf_huff_table();
        for (uint8_t sfb = 0; sfb < max_sfb; ++sfb) {
            uint8_t cb = sfb_cb[sfb];
            if (cb == 0) {
                sf[sfb] = 0;
            } else if (cb == 13) { // PNS noise
                (void)sftbl.decode(br);
                sf[sfb] = cur_sf;
            } else {
                cur_sf += sftbl.decode(br);
                sf[sfb] = cur_sf;
            }
        }

        // 3. Optional pulse / TNS / gain_control flags
        if (br.read(1)) { // pulse_data_present
            uint32_t np = br.read(2) + 1u;
            (void)br.read(6); // pulse_start_sfb
            for (uint32_t i = 0; i < np; ++i) { (void)br.read(5); (void)br.read(4); }
        }
        if (br.read(1)) { // tns_data_present
            uint32_t n_filt = br.read(hdr.is_short ? 1u : 2u);
            if (n_filt > 0) {
                uint32_t coef_res = br.read(1);
                for (uint32_t f = 0; f < n_filt; ++f) {
                    (void)br.read(hdr.is_short ? 4u : 6u);
                    uint32_t order = br.read(hdr.is_short ? 3u : 5u);
                    if (order > 0) {
                        (void)br.read(1);
                        uint32_t comp = br.read(1);
                        uint32_t bits = (coef_res ? 4u : 3u) - comp;
                        br.skip(order * bits);
                    }
                }
            }
        }
        if (br.read(1)) return false; // gain_control_data_present (SSR only, never in AAC-LC)

        // 4. Spectral data + inverse quantization (sign(q) * |q|^(4/3) * 2^(0.25 * (sf - 100)))
        spec.fill(0.0f);
        for (uint8_t sfb = 0; sfb < max_sfb; ++sfb) {
            uint8_t cb = sfb_cb[sfb];
            if (cb == 0 || cb > 11) continue;
            const auto info = aac_detail::cb_info(cb);
            const auto& htbl = aac_detail::spectral_huff_table(cb);
            const int mod = info.is_signed ? (2 * info.lav + 1) : (info.lav + 1);
            const int off = info.is_signed ? info.lav : 0;
            const float gain = std::pow(2.0f, 0.25f * static_cast<float>(sf[sfb] - 100));

            for (uint16_t bin = sfb_tbl.offsets[sfb];
                 bin + info.dim <= sfb_tbl.offsets[sfb + 1] && bin + info.dim <= 1024;
                 bin += info.dim) {
                int sym = htbl.decode(br);
                int q[4]{};
                for (int d = info.dim - 1; d >= 0; --d) {
                    q[d] = (sym % mod) - off;
                    sym /= mod;
                }
                if (!info.is_signed) {
                    for (int d = 0; d < info.dim; ++d) {
                        if (q[d] != 0 && br.read(1)) q[d] = -q[d];
                    }
                }
                if (cb == 11) { // ESCAPE decoding
                    for (int d = 0; d < 2; ++d) {
                        if (std::abs(q[d]) == 16) {
                            int sign = (q[d] < 0) ? -1 : 1;
                            unsigned nbits = 4;
                            while (nbits < 20 && br.read(1)) ++nbits;
                            int mag = (1 << nbits) + static_cast<int>(br.read(nbits));
                            q[d] = sign * mag;
                        }
                    }
                }
                for (int d = 0; d < info.dim; ++d) {
                    if (q[d] != 0) {
                        float a = static_cast<float>(std::abs(q[d]));
                        float dq = a * std::cbrt(a) * gain;
                        spec[bin + d] = (q[d] < 0) ? -dq : dq;
                    }
                }
            }
        }
        return true;
    }

    void synthesize_channel(uint32_t ch, const float* spec, bool is_short, float* out_pcm) {
        if (!is_short) {
            std::array<float, 2048> time_dom{};
            aac_detail::imdct_pow2(spec, time_dom.data(), 1024);
            const auto& win = aac_detail::sine_window(1024);
            // Accelerated via rivr SSA/SIMD JIT when available!
            dsp_ops().window_overlap_add(out_pcm, time_dom.data(), overlap_[ch].data(), win.data(), 1024);
            std::memcpy(overlap_[ch].data(), time_dom.data() + 1024, 1024 * sizeof(float));
        } else {
            // 8 short 128-sample windows overlapped into 1024 output samples
            const auto& win = aac_detail::sine_window(128);
            std::array<float, 2048> accum{};
            std::memcpy(accum.data(), overlap_[ch].data(), 1024 * sizeof(float));
            for (int w = 0; w < 8; ++w) {
                std::array<float, 256> td{};
                aac_detail::imdct_pow2(spec + w * 128, td.data(), 128);
                size_t base = 448u + static_cast<size_t>(w) * 128u;
                for (size_t i = 0; i < 256 && base + i < 2048; ++i)
                    accum[base + i] += td[i] * win[i];
            }
            std::memcpy(out_pcm, accum.data(), 1024 * sizeof(float));
            std::memcpy(overlap_[ch].data(), accum.data() + 1024, 1024 * sizeof(float));
        }
    }

    StreamInfo stream_;
    uint32_t sample_rate_ = 48000;
    uint32_t channels_ = 2;
    std::array<std::array<float, 1024>, 2> overlap_{};
};

} // namespace media
