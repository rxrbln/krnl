// Generic shared audio decoders (PCM, G.711, IMA-ADPCM, native FLAC) and PCM resampler/mixer
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "media/types.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <memory>
#include <vector>

namespace media {

class AudioDecoder {
public:
    virtual ~AudioDecoder() = default;
    virtual bool open(const StreamInfo& stream) = 0;
    virtual bool decode(const Packet& pkt, AudioFrame& out) = 0;
    // Optional bit-exact MSB-aligned signed 32-bit integer decode for lossless PCM/FLAC
    // (preserves full 24/32-bit precision without float32 24-bit mantissa truncation).
    virtual bool decode_s32(const Packet&, std::vector<int32_t>&, uint32_t&, uint32_t&, uint32_t&) {
        return false;
    }
    virtual void reset() {}
};

// ============================================================================
// 1. PCM, G.711 (u-law / A-law), and IMA-WAV ADPCM Decoder
// ============================================================================
class PcmAudioDecoder final : public AudioDecoder {
public:
    bool open(const StreamInfo& stream) override {
        stream_ = stream;
        if (stream_.channels == 0 || stream_.channels > 32u ||
            stream_.sample_rate == 0 || stream_.sample_rate > 768000u)
            return false;
        switch (stream_.codec) {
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
        case CodecId::PcmMulaw:
        case CodecId::PcmAlaw:
        case CodecId::AdpcmImaWav:
            return true;
        default:
            return false;
        }
    }

    bool decode_s32(const Packet& pkt, std::vector<int32_t>& out, uint32_t& out_rate,
                    uint32_t& out_ch, uint32_t& out_bits) override {
        out.clear();
        if (pkt.data.empty()) return false;
        const uint8_t* p = pkt.data.data();
        const size_t n = pkt.data.size();
        const uint32_t ch = stream_.channels;
        out_rate = stream_.sample_rate;
        out_ch = ch;

        auto push_int = [&](size_t bps, uint32_t bits, auto decode_fn) -> bool {
            const size_t frame_bytes = bps * ch;
            if (frame_bytes == 0 || n < frame_bytes) return false;
            const size_t frames = n / frame_bytes;
            if (frames > SIZE_MAX / ch) return false;
            const size_t total = frames * ch;
            out_bits = bits;
            out.resize(total);
            for (size_t i = 0; i < total; ++i) out[i] = decode_fn(p + i * bps);
            return true;
        };

        switch (stream_.codec) {
        case CodecId::PcmU8:
            return push_int(1, 8, [](const uint8_t* s) -> int32_t {
                return static_cast<int32_t>(static_cast<uint32_t>(static_cast<int32_t>(s[0]) - 128) << 24);
            });
        case CodecId::PcmS8:
            return push_int(1, 8, [](const uint8_t* s) -> int32_t {
                return static_cast<int32_t>(static_cast<uint32_t>(static_cast<int8_t>(s[0])) << 24);
            });
        case CodecId::PcmS16LE:
            return push_int(2, 16, [](const uint8_t* s) -> int32_t {
                return static_cast<int32_t>(static_cast<uint32_t>(abi::rd_le16(s)) << 16);
            });
        case CodecId::PcmS16BE:
            return push_int(2, 16, [](const uint8_t* s) -> int32_t {
                return static_cast<int32_t>(static_cast<uint32_t>(abi::rd_be16(s)) << 16);
            });
        case CodecId::PcmS24LE:
            return push_int(3, 24, [](const uint8_t* s) -> int32_t {
                const uint32_t u = (static_cast<uint32_t>(s[0]) << 8) |
                                   (static_cast<uint32_t>(s[1]) << 16) |
                                   (static_cast<uint32_t>(s[2]) << 24);
                return static_cast<int32_t>(u);
            });
        case CodecId::PcmS24BE:
            return push_int(3, 24, [](const uint8_t* s) -> int32_t {
                const uint32_t u = (static_cast<uint32_t>(s[0]) << 24) |
                                   (static_cast<uint32_t>(s[1]) << 16) |
                                   (static_cast<uint32_t>(s[2]) << 8);
                return static_cast<int32_t>(u);
            });
        case CodecId::PcmS32LE:
            return push_int(4, 32, [](const uint8_t* s) -> int32_t {
                return static_cast<int32_t>(abi::rd_le32(s));
            });
        case CodecId::PcmS32BE:
            return push_int(4, 32, [](const uint8_t* s) -> int32_t {
                return static_cast<int32_t>(abi::rd_be32(s));
            });
        default:
            return false;
        }
    }

    bool decode(const Packet& pkt, AudioFrame& out) override {
        out.sample_rate = stream_.sample_rate;
        out.channels = stream_.channels;
        out.pts_us = pkt.pts_us;
        out.samples.clear();
        out.frames = 0;
        if (pkt.data.empty()) return false;

        const uint8_t* p = pkt.data.data();
        const size_t n = pkt.data.size();
        const uint32_t ch = stream_.channels;

        if (stream_.codec == CodecId::AdpcmImaWav) {
            return decode_ima_adpcm(p, n, out);
        }

        auto push_sample_bytes = [&](size_t bps, auto decode_fn) -> bool {
            size_t frame_bytes = bps * ch;
            if (frame_bytes == 0 || n < frame_bytes) return false;
            size_t frames = n / frame_bytes;
            if (frames > SIZE_MAX / ch) return false;
            out.frames = static_cast<uint32_t>(frames);
            out.samples.resize(frames * ch);
            for (size_t i = 0; i < frames * ch; ++i) {
                out.samples[i] = decode_fn(p + i * bps);
            }
            return true;
        };

        switch (stream_.codec) {
        case CodecId::PcmU8:
            return push_sample_bytes(1, [](const uint8_t* s) -> float {
                return (static_cast<int>(s[0]) - 128) / 128.0f;
            });
        case CodecId::PcmS8:
            return push_sample_bytes(1, [](const uint8_t* s) -> float {
                return static_cast<float>(static_cast<int8_t>(s[0])) / 128.0f;
            });
        case CodecId::PcmS16LE:
            return push_sample_bytes(2, [](const uint8_t* s) -> float {
                int16_t v = static_cast<int16_t>(abi::rd_le16(s));
                return static_cast<float>(v) / 32768.0f;
            });
        case CodecId::PcmS16BE:
            return push_sample_bytes(2, [](const uint8_t* s) -> float {
                int16_t v = static_cast<int16_t>(abi::rd_be16(s));
                return static_cast<float>(v) / 32768.0f;
            });
        case CodecId::PcmS24LE:
            return push_sample_bytes(3, [](const uint8_t* s) -> float {
                int32_t v = static_cast<int32_t>(s[0]) | (static_cast<int32_t>(s[1]) << 8) | (static_cast<int32_t>(s[2]) << 16);
                if (v & 0x800000) v |= ~0xFFFFFF;
                return static_cast<float>(v) / 8388608.0f;
            });
        case CodecId::PcmS24BE:
            return push_sample_bytes(3, [](const uint8_t* s) -> float {
                int32_t v = (static_cast<int32_t>(s[0]) << 16) | (static_cast<int32_t>(s[1]) << 8) | static_cast<int32_t>(s[2]);
                if (v & 0x800000) v |= ~0xFFFFFF;
                return static_cast<float>(v) / 8388608.0f;
            });
        case CodecId::PcmS32LE:
            return push_sample_bytes(4, [](const uint8_t* s) -> float {
                int32_t v = static_cast<int32_t>(abi::rd_le32(s));
                return static_cast<float>(static_cast<double>(v) / 2147483648.0);
            });
        case CodecId::PcmS32BE:
            return push_sample_bytes(4, [](const uint8_t* s) -> float {
                int32_t v = static_cast<int32_t>(abi::rd_be32(s));
                return static_cast<float>(static_cast<double>(v) / 2147483648.0);
            });
        case CodecId::PcmF32LE:
            return push_sample_bytes(4, [](const uint8_t* s) -> float {
                uint32_t u = abi::rd_le32(s);
                float f = 0.0f;
                std::memcpy(&f, &u, 4);
                return std::isfinite(f) ? f : 0.0f;
            });
        case CodecId::PcmF32BE:
            return push_sample_bytes(4, [](const uint8_t* s) -> float {
                uint32_t u = abi::rd_be32(s);
                float f = 0.0f;
                std::memcpy(&f, &u, 4);
                return std::isfinite(f) ? f : 0.0f;
            });
        case CodecId::PcmF64LE:
            return push_sample_bytes(8, [](const uint8_t* s) -> float {
                uint64_t u = abi::rd_le64(s);
                double d = 0.0;
                std::memcpy(&d, &u, 8);
                return std::isfinite(d) ? static_cast<float>(d) : 0.0f;
            });
        case CodecId::PcmF64BE:
            return push_sample_bytes(8, [](const uint8_t* s) -> float {
                uint64_t u = abi::rd_be64(s);
                double d = 0.0;
                std::memcpy(&d, &u, 8);
                return std::isfinite(d) ? static_cast<float>(d) : 0.0f;
            });
        case CodecId::PcmMulaw:
            return push_sample_bytes(1, [](const uint8_t* s) -> float {
                uint8_t u = static_cast<uint8_t>(~s[0]);
                int t = ((u & 0x0F) << 3) + 0x84;
                t <<= (u & 0x70) >> 4;
                int16_t pcm = static_cast<int16_t>((u & 0x80) ? (0x84 - t) : (t - 0x84));
                return static_cast<float>(pcm) / 32768.0f;
            });
        case CodecId::PcmAlaw:
            return push_sample_bytes(1, [](const uint8_t* s) -> float {
                uint8_t a = static_cast<uint8_t>(s[0] ^ 0x55u);
                int t = (a & 0x0F) << 4;
                int seg = (a & 0x70) >> 4;
                if (seg == 0) t += 8;
                else if (seg == 1) t += 0x108;
                else t = (t + 0x108) << (seg - 1);
                int16_t pcm = static_cast<int16_t>((a & 0x80) ? t : -t);
                return static_cast<float>(pcm) / 32768.0f;
            });
        default:
            return false;
        }
    }

private:
    bool decode_ima_adpcm(const uint8_t* data, size_t len, AudioFrame& out) {
        static const int16_t kStepTable[89] = {
            7,8,9,10,11,12,13,14,16,17,19,21,23,25,28,31,34,37,41,45,50,55,60,66,73,80,88,97,
            107,118,130,143,157,173,190,209,230,253,279,307,337,371,408,449,494,544,598,658,
            724,796,876,963,1060,1166,1282,1411,1552,1707,1878,2066,2272,2499,2749,3024,3327,
            3660,4026,4428,4871,5358,5894,6484,7132,7845,8630,9493,10442,11487,12635,13899,
            15289,16818,18500,20350,22385,24623,27086,29794,32767
        };
        static const int8_t kIndexTable[16] = {-1,-1,-1,-1,2,4,6,8,-1,-1,-1,-1,2,4,6,8};

        const uint32_t ch = stream_.channels;
        if (ch == 0 || ch > 2 || len < 4u * ch) return false;
        int32_t pred[2]{};
        int32_t idx[2]{};
        size_t pos = 0;
        for (uint32_t c = 0; c < ch; ++c) {
            pred[c] = static_cast<int16_t>(abi::rd_le16(data + pos));
            idx[c] = std::clamp<int32_t>(data[pos + 2], 0, 88);
            pos += 4;
            out.samples.push_back(static_cast<float>(pred[c]) / 32768.0f);
        }
        auto step_nibble = [&](uint32_t c, uint8_t nib) -> float {
            int32_t step = kStepTable[idx[c]];
            int32_t diff = step >> 3;
            if (nib & 1) diff += step >> 2;
            if (nib & 2) diff += step >> 1;
            if (nib & 4) diff += step;
            if (nib & 8) diff = -diff;
            pred[c] = std::clamp<int32_t>(pred[c] + diff, -32768, 32767);
            idx[c] = std::clamp<int32_t>(idx[c] + kIndexTable[nib & 15], 0, 88);
            return static_cast<float>(pred[c]) / 32768.0f;
        };

        while (pos + 4u * ch <= len) {
            float blk[2][8]{};
            for (uint32_t c = 0; c < ch; ++c) {
                for (int b = 0; b < 4; ++b) {
                    uint8_t byte = data[pos++];
                    blk[c][b * 2]     = step_nibble(c, byte & 0x0Fu);
                    blk[c][b * 2 + 1] = step_nibble(c, byte >> 4);
                }
            }
            for (int i = 0; i < 8; ++i) {
                for (uint32_t c = 0; c < ch; ++c) out.samples.push_back(blk[c][i]);
            }
        }
        if (ch == 1u) {
            while (pos < len) {
                uint8_t byte = data[pos++];
                out.samples.push_back(step_nibble(0, byte & 0x0Fu));
                out.samples.push_back(step_nibble(0, byte >> 4));
            }
        }
        out.frames = static_cast<uint32_t>(out.samples.size() / ch);
        return out.frames > 0;
    }

    StreamInfo stream_;
};

// ============================================================================
// 2. Native Zero-Dependency FLAC Decoder (RFC 9639)
// ============================================================================
class FlacAudioDecoder final : public AudioDecoder {
public:
    bool open(const StreamInfo& stream) override {
        stream_ = stream;
        if (stream_.codec != CodecId::Flac) return false;
        // Locate raw 34-byte STREAMINFO in:
        // - raw STREAMINFO (34 bytes, from native FLAC / Ogg FLAC)
        // - MKV A_FLAC CodecPrivate ("fLaC" + 4-byte block header + 34-byte STREAMINFO = 42+ bytes)
        // - MP4 dfLa FullBox body (4-byte version/flags + 4-byte block header + 34-byte STREAMINFO = 42+ bytes)
        const uint8_t* si = nullptr;
        const auto& ex = stream_.extradata;
        if (ex.size() >= 42 && std::memcmp(ex.data(), "fLaC", 4) == 0 && (ex[4] & 0x7Fu) == 0) {
            si = ex.data() + 8;
        } else if (ex.size() >= 42 && ex[0] == 0 && ex[1] == 0 && ex[2] == 0 && ex[3] == 0 &&
                   (ex[4] & 0x7Fu) == 0 && ((static_cast<uint32_t>(ex[5]) << 16) | (static_cast<uint32_t>(ex[6]) << 8) | ex[7]) == 34u) {
            si = ex.data() + 8;
        } else if (ex.size() >= 34) {
            si = ex.data();
        }
        if (si) {
            uint32_t packed = (static_cast<uint32_t>(si[10]) << 16) |
                              (static_cast<uint32_t>(si[11]) << 8) | si[12];
            default_rate_ = packed >> 4;
            default_ch_ = ((packed >> 1) & 7u) + 1u;
            default_bps_ = (((packed & 1u) << 4) | (si[13] >> 4)) + 1u;
        } else {
            default_rate_ = stream_.sample_rate;
            default_ch_ = stream_.channels;
            default_bps_ = stream_.bits_per_sample ? stream_.bits_per_sample : 16;
        }
        return default_rate_ > 0 && default_rate_ <= 768000u && default_ch_ > 0 && default_ch_ <= 8;
    }

    bool decode(const Packet& pkt, AudioFrame& out) override {
        out.sample_rate = default_rate_;
        out.channels = default_ch_;
        out.pts_us = pkt.pts_us;
        out.samples.clear();
        out.frames = 0;
        if (pkt.data.size() < 6) return false;

        BitReader br(pkt.data.data(), pkt.data.size());
        uint32_t first_rate = 0, first_ch = 0;
        while (br.bits_left() >= 48) {
            if (!decode_frame(br, &out, nullptr, first_rate, first_ch)) break;
        }
        if (out.channels > 0) out.frames = static_cast<uint32_t>(out.samples.size() / out.channels);
        return out.frames > 0;
    }

    bool decode_s32(const Packet& pkt, std::vector<int32_t>& out, uint32_t& out_rate,
                    uint32_t& out_ch, uint32_t& out_bits) override {
        out.clear();
        out_rate = default_rate_;
        out_ch = default_ch_;
        out_bits = default_bps_;
        if (pkt.data.size() < 6) return false;

        BitReader br(pkt.data.data(), pkt.data.size());
        uint32_t first_rate = 0, first_ch = 0;
        while (br.bits_left() >= 48) {
            if (!decode_frame(br, nullptr, &out, first_rate, first_ch, &out_bits)) break;
        }
        if (first_rate) out_rate = first_rate;
        if (first_ch) out_ch = first_ch;
        return !out.empty() && out_ch > 0;
    }

private:
    class BitReader {
    public:
        BitReader(const uint8_t* d, size_t n) : data_(d), size_(n), bit_pos_(0) {}

        size_t bits_left() const { return (bit_pos_ <= size_ * 8) ? (size_ * 8 - bit_pos_) : 0; }
        size_t byte_pos() const { return bit_pos_ >> 3; }

        bool read_bits(uint32_t n, uint32_t& out) {
            if (n == 0) { out = 0; return true; }
            if (n > 32 || bits_left() < n) return false;
            uint64_t val = 0;
            uint32_t rem = n;
            while (rem > 0) {
                size_t bi = bit_pos_ >> 3;
                uint32_t off = static_cast<uint32_t>(bit_pos_ & 7u);
                uint32_t take = std::min(rem, 8u - off);
                uint32_t shift = 8u - off - take;
                uint32_t mask = (1u << take) - 1u;
                val = (val << take) | ((data_[bi] >> shift) & mask);
                bit_pos_ += take;
                rem -= take;
            }
            out = static_cast<uint32_t>(val);
            return true;
        }

        bool read_signed64(uint32_t n, int64_t& out) {
            if (n == 0 || n > 33u || bits_left() < n) return false;
            uint64_t u = 0;
            if (n <= 32u) {
                uint32_t lo = 0;
                if (!read_bits(n, lo)) return false;
                u = lo;
            } else {
                uint32_t hi = 0, lo = 0;
                if (!read_bits(1, hi) || !read_bits(32, lo)) return false;
                u = (static_cast<uint64_t>(hi) << 32) | lo;
            }
            if (u & (uint64_t{1} << (n - 1u))) {
                u |= ~((uint64_t{1} << n) - 1u);
            }
            out = static_cast<int64_t>(u);
            return true;
        }

        bool read_unary(uint32_t& out) {
            uint32_t count = 0;
            while (bit_pos_ < size_ * 8) {
                uint8_t bit = (data_[bit_pos_ >> 3] >> (7u - (bit_pos_ & 7u))) & 1u;
                ++bit_pos_;
                if (bit) { out = count; return true; }
                ++count;
                if (count > 65536u) return false;
            }
            return false;
        }

        bool read_utf8_uint(uint64_t& out) {
            uint32_t b0 = 0;
            if (!read_bits(8, b0)) return false;
            if ((b0 & 0x80u) == 0) { out = b0; return true; }
            int extra = 0;
            if ((b0 & 0xE0u) == 0xC0u) { out = b0 & 0x1Fu; extra = 1; }
            else if ((b0 & 0xF0u) == 0xE0u) { out = b0 & 0x0Fu; extra = 2; }
            else if ((b0 & 0xF8u) == 0xF0u) { out = b0 & 0x07u; extra = 3; }
            else if ((b0 & 0xFCu) == 0xF8u) { out = b0 & 0x03u; extra = 4; }
            else if ((b0 & 0xFEu) == 0xFCu) { out = b0 & 0x01u; extra = 5; }
            else if (b0 == 0xFEu) { out = 0; extra = 6; }
            else return false;
            for (int i = 0; i < extra; ++i) {
                uint32_t bx = 0;
                if (!read_bits(8, bx) || (bx & 0xC0u) != 0x80u) return false;
                out = (out << 6) | (bx & 0x3Fu);
            }
            return true;
        }

        void align_byte() {
            size_t rem = bit_pos_ & 7u;
            if (rem != 0) bit_pos_ += (8u - rem);
        }

    private:
        const uint8_t* data_;
        size_t         size_;
        size_t         bit_pos_;
    };

    bool decode_residual(BitReader& br, uint32_t block_size, uint32_t pred_order, std::vector<int64_t>& out) {
        uint32_t method = 0, part_order = 0;
        if (!br.read_bits(2, method) || method > 1) return false;
        if (!br.read_bits(4, part_order)) return false;
        const uint32_t num_parts = 1u << part_order;
        const uint32_t part_samples = block_size >> part_order;
        if (block_size < pred_order || (block_size % num_parts) != 0 || part_samples < pred_order)
            return false;
        const uint32_t param_bits = (method == 0) ? 4u : 5u;
        const uint32_t esc_param = (method == 0) ? 15u : 31u;

        uint32_t idx = pred_order;
        for (uint32_t p = 0; p < num_parts; ++p) {
            uint32_t n_samples = part_samples - (p == 0 ? pred_order : 0);
            uint32_t param = 0;
            if (!br.read_bits(param_bits, param)) return false;
            if (param == esc_param) {
                uint32_t raw_bits = 0;
                if (!br.read_bits(5, raw_bits)) return false;
                if (raw_bits > 33u) return false;
                for (uint32_t i = 0; i < n_samples; ++i) {
                    int64_t v = 0;
                    if (raw_bits > 0 && !br.read_signed64(raw_bits, v)) return false;
                    out[idx++] = v;
                }
            } else {
                if (param >= 32u) return false;
                for (uint32_t i = 0; i < n_samples; ++i) {
                    uint32_t q = 0, r = 0;
                    if (!br.read_unary(q) || !br.read_bits(param, r)) return false;
                    if (param > 0u && q >= (1u << (32u - param))) return false;
                    uint64_t u = (static_cast<uint64_t>(q) << param) | r;
                    out[idx++] = (u & 1u) ? -static_cast<int64_t>((u >> 1) + 1u) : static_cast<int64_t>(u >> 1);
                }
            }
        }
        return true;
    }

    bool decode_subframe(BitReader& br, uint32_t block_size, uint32_t bps, std::vector<int64_t>& buf) {
        uint32_t zero_bit = 0, stype = 0, wasted_flag = 0;
        if (!br.read_bits(1, zero_bit) || zero_bit != 0) return false;
        if (!br.read_bits(6, stype)) return false;
        if (!br.read_bits(1, wasted_flag)) return false;
        uint32_t wasted = 0;
        if (wasted_flag) {
            if (!br.read_unary(wasted)) return false;
            ++wasted;
        }
        if (bps == 0 || bps > 33u || wasted >= bps) return false;
        const uint32_t eff_bps = bps - wasted;
        buf.assign(block_size, 0);

        if (stype == 0) { // CONSTANT
            int64_t val = 0;
            if (!br.read_signed64(eff_bps, val)) return false;
            for (uint32_t i = 0; i < block_size; ++i) buf[i] = val;
        } else if (stype == 1) { // VERBATIM
            for (uint32_t i = 0; i < block_size; ++i) {
                if (!br.read_signed64(eff_bps, buf[i])) return false;
            }
        } else if (stype >= 8 && stype <= 12) { // FIXED
            uint32_t order = stype - 8;
            if (order > block_size) return false;
            for (uint32_t i = 0; i < order; ++i) {
                if (!br.read_signed64(eff_bps, buf[i])) return false;
            }
            if (!decode_residual(br, block_size, order, buf)) return false;
            for (uint32_t i = order; i < block_size; ++i) {
                int64_t pred = 0;
                if (order == 1) pred = buf[i - 1];
                else if (order == 2) pred = 2LL * buf[i - 1] - buf[i - 2];
                else if (order == 3) pred = 3LL * buf[i - 1] - 3LL * buf[i - 2] + buf[i - 3];
                else if (order == 4) pred = 4LL * buf[i - 1] - 6LL * buf[i - 2] + 4LL * buf[i - 3] - buf[i - 4];
                buf[i] = static_cast<int64_t>(static_cast<uint64_t>(buf[i]) + static_cast<uint64_t>(pred));
            }
        } else if (stype >= 32) { // LPC
            uint32_t order = (stype & 31u) + 1u;
            if (order > block_size) return false;
            for (uint32_t i = 0; i < order; ++i) {
                if (!br.read_signed64(eff_bps, buf[i])) return false;
            }
            uint32_t prec = 0;
            int64_t shift64 = 0;
            if (!br.read_bits(4, prec) || prec == 15) return false;
            ++prec;
            if (!br.read_signed64(5, shift64) || shift64 < 0 || shift64 >= 64) return false;
            const uint32_t shift = static_cast<uint32_t>(shift64);
            int64_t coeffs[32]{};
            for (uint32_t i = 0; i < order; ++i) {
                if (!br.read_signed64(prec, coeffs[i])) return false;
            }
            if (!decode_residual(br, block_size, order, buf)) return false;
            for (uint32_t i = order; i < block_size; ++i) {
                int64_t sum = 0;
                for (uint32_t j = 0; j < order; ++j) sum += coeffs[j] * buf[i - 1 - j];
                buf[i] = static_cast<int64_t>(static_cast<uint64_t>(buf[i]) + static_cast<uint64_t>(sum >> shift));
            }
        } else {
            return false;
        }

        if (wasted > 0 && wasted < 33u) {
            for (uint32_t i = 0; i < block_size; ++i)
                buf[i] = static_cast<int64_t>(static_cast<uint64_t>(buf[i]) << wasted);
        }
        return true;
    }

    bool decode_frame(BitReader& br, AudioFrame* out_f32, std::vector<int32_t>* out_s32,
                      uint32_t& first_rate, uint32_t& first_ch, uint32_t* out_bps = nullptr) {
        uint32_t sync = 0, res0 = 0, blk_strat = 0;
        if (!br.read_bits(14, sync) || sync != 0x3FFEu) return false;
        if (!br.read_bits(1, res0) || res0 != 0) return false;
        if (!br.read_bits(1, blk_strat)) return false;

        uint32_t bs_code = 0, sr_code = 0, ch_code = 0, ss_code = 0, res1 = 0;
        if (!br.read_bits(4, bs_code) || !br.read_bits(4, sr_code) ||
            !br.read_bits(4, ch_code) || !br.read_bits(3, ss_code) ||
            !br.read_bits(1, res1) || res1 != 0)
            return false;

        uint64_t frame_or_sample_num = 0;
        if (!br.read_utf8_uint(frame_or_sample_num)) return false;
        (void)frame_or_sample_num;

        uint32_t block_size = 0;
        if (bs_code == 1) block_size = 192;
        else if (bs_code >= 2 && bs_code <= 5) block_size = 576u << (bs_code - 2);
        else if (bs_code == 6) { uint32_t v = 0; if (!br.read_bits(8, v)) return false; block_size = v + 1u; }
        else if (bs_code == 7) { uint32_t v = 0; if (!br.read_bits(16, v)) return false; block_size = v + 1u; }
        else if (bs_code >= 8) block_size = 256u << (bs_code - 8);
        else return false;

        static const uint32_t kRates[12] = {0, 88200, 176400, 192000, 8000, 16000, 22050, 24000, 32000, 44100, 48000, 96000};
        uint32_t rate = default_rate_;
        if (sr_code >= 1 && sr_code <= 11) rate = kRates[sr_code];
        else if (sr_code == 12) { uint32_t v = 0; if (!br.read_bits(8, v)) return false; rate = v * 1000u; }
        else if (sr_code == 13) { uint32_t v = 0; if (!br.read_bits(16, v)) return false; rate = v; }
        else if (sr_code == 14) { uint32_t v = 0; if (!br.read_bits(16, v)) return false; rate = v * 10u; }
        else if (sr_code == 15) return false;
        if (rate == 0 || rate > 768000u) return false;

        static const uint32_t kBps[8] = {0, 8, 12, 0, 16, 20, 24, 32};
        uint32_t bps = (ss_code == 0) ? default_bps_ : kBps[ss_code];
        if (bps == 0 || bps > 32u) return false;

        uint32_t channels = (ch_code <= 7) ? (ch_code + 1u) : ((ch_code <= 10) ? 2u : 0u);
        if (channels == 0) return false;
        if (first_rate == 0) { first_rate = rate; first_ch = channels; }
        else if (rate != first_rate || channels != first_ch) return false;

        uint32_t crc8 = 0;
        if (!br.read_bits(8, crc8)) return false;
        (void)crc8;

        std::vector<int64_t> ch_buf[8];
        for (uint32_t c = 0; c < channels; ++c) {
            uint32_t sub_bps = bps;
            if ((ch_code == 8 && c == 1) || (ch_code == 9 && c == 0) || (ch_code == 10 && c == 1))
                ++sub_bps; // side channel requires +1 bit (up to 33 bits for 32-bit stereo FLAC)
            if (!decode_subframe(br, block_size, sub_bps, ch_buf[c])) return false;
        }

        // Stereo decorrelation (RFC 9639 §9.1.4) in 64-bit to prevent signed overflow UB
        if (ch_code == 8) { // left-side
            for (uint32_t i = 0; i < block_size; ++i) ch_buf[1][i] = ch_buf[0][i] - ch_buf[1][i];
        } else if (ch_code == 9) { // right-side
            for (uint32_t i = 0; i < block_size; ++i) ch_buf[0][i] = ch_buf[0][i] + ch_buf[1][i];
        } else if (ch_code == 10) { // mid-side
            for (uint32_t i = 0; i < block_size; ++i) {
                int64_t mid = ch_buf[0][i] * 2 + (ch_buf[1][i] & 1);
                int64_t side = ch_buf[1][i];
                ch_buf[0][i] = (mid + side) >> 1;
                ch_buf[1][i] = (mid - side) >> 1;
            }
        }

        br.align_byte();
        uint32_t crc16 = 0;
        if (!br.read_bits(16, crc16)) return false;
        (void)crc16;

        if (out_bps) *out_bps = bps;
        if (out_f32) {
            out_f32->sample_rate = rate;
            out_f32->channels = channels;
            const double inv_scale = 1.0 / static_cast<double>(uint64_t{1} << (bps - 1u));
            const size_t base = out_f32->samples.size();
            out_f32->samples.resize(base + static_cast<size_t>(block_size) * channels);
            for (uint32_t i = 0; i < block_size; ++i) {
                for (uint32_t c = 0; c < channels; ++c) {
                    out_f32->samples[base + static_cast<size_t>(i) * channels + c] =
                        static_cast<float>(static_cast<double>(ch_buf[c][i]) * inv_scale);
                }
            }
        }
        if (out_s32) {
            const uint32_t shift = 32u - bps;
            const size_t base = out_s32->size();
            out_s32->resize(base + static_cast<size_t>(block_size) * channels);
            for (uint32_t i = 0; i < block_size; ++i) {
                for (uint32_t c = 0; c < channels; ++c) {
                    const int64_t clamped = std::clamp<int64_t>(ch_buf[c][i], INT32_MIN, INT32_MAX);
                    (*out_s32)[base + static_cast<size_t>(i) * channels + c] =
                        static_cast<int32_t>(static_cast<uint32_t>(static_cast<int32_t>(clamped)) << shift);
                }
            }
        }
        return true;
    }

    StreamInfo stream_;
    uint32_t   default_rate_ = 0;
    uint32_t   default_ch_ = 0;
    uint32_t   default_bps_ = 16;
};

// Changes the rate of a stream of sound: a windowed sinc, continued from packet to packet
class AudioResampler {
public:
    void start(uint32_t src_rate, uint32_t dst_rate, uint32_t channels) {
        src_ = src_rate, dst_ = dst_rate, channels_ = channels;
        taken_ = first_ = made_ = 0;
        in_.clear();
        make_table();
    }
    bool is_for(uint32_t src_rate, uint32_t dst_rate, uint32_t channels) const {
        return src_ == src_rate && dst_ == dst_rate && channels_ == channels && src_ && channels_;
    }

    // `out` gets what is complete; some of the last frames wait for what follows them
    void push(const AudioFrame& src, float gain, std::vector<float>& out) {
        if (!src_ || !dst_ || !channels_ || !src.valid()) return;
        const size_t at = in_.size();
        in_.resize(at + size_t(src.frames) * channels_);
        for (size_t i = 0; i < src.frames; ++i) map_channels(src.samples.data() + i * src.channels, src.channels, gain, &in_[at + i * channels_]);
        taken_ += src.frames;
        make(taken_, out);
    }
    // The end of the stream: silence follows
    void finish(std::vector<float>& out) {
        if (!src_ || !dst_ || !channels_) return;
        in_.resize(in_.size() + half_ * channels_);
        const uint64_t all = (taken_ * dst_ + src_ / 2) / src_;
        make(taken_ + half_, out, all);
        taken_ = first_ = made_ = 0;
        in_.clear();
    }

    static void convert(const AudioFrame& src, uint32_t dst_rate, uint32_t dst_channels, float gain, AudioFrame& dst) {
        dst.sample_rate = dst_rate;
        dst.channels = dst_channels;
        dst.pts_us = src.pts_us;
        dst.samples.clear();
        dst.frames = 0;
        if (!src.valid() || dst_rate == 0 || dst_channels == 0) return;
        AudioResampler r;
        r.start(src.sample_rate, dst_rate, dst_channels);
        r.push(src, gain, dst.samples);
        r.finish(dst.samples);
        dst.frames = static_cast<uint32_t>(dst.samples.size() / dst_channels);
    }

private:
    static constexpr size_t kHalf = 24, kPhases = 512; // zero crossings on each side; positions between two samples
    uint32_t src_ = 0, dst_ = 0, channels_ = 0;
    size_t half_ = 0;
    std::vector<float> table_;
    std::vector<float> in_;                   // from frame first_ of the input on
    uint64_t taken_ = 0, first_ = 0, made_ = 0; // frames

    void map_channels(const float* f, uint32_t n, float gain, float* to) const {
        if (channels_ == 2 && n >= 3) {
            // Standard ITU-R BS.775 / surround -> stereo fold-down
            constexpr float kSqrtHalf = 0.70710678f;
            float l = f[0], r = f[1];
            if (n == 3) { // L, R, C
                l += f[2] * kSqrtHalf;
                r += f[2] * kSqrtHalf;
            } else if (n == 4) { // L, R, Ls, Rs
                l += f[2] * kSqrtHalf;
                r += f[3] * kSqrtHalf;
            } else { // 5.1+ (L, R, C, LFE, Ls, Rs, ...)
                l += f[2] * kSqrtHalf + f[4] * kSqrtHalf;
                r += f[2] * kSqrtHalf + (n >= 6 ? f[5] : f[4]) * kSqrtHalf;
                if (n >= 8) {
                    l += f[6] * 0.5f;
                    r += f[7] * 0.5f;
                }
            }
            to[0] = l * gain;
            to[1] = r * gain;
            return;
        }
        for (uint32_t c = 0; c < channels_; ++c) {
            float v = f[c < n ? c : 0];
            if (channels_ == 1 && n > 1) {
                for (uint32_t k = 1; k < n; ++k) v += f[k];
                v /= static_cast<float>(n);
            }
            to[c] = v * gain;
        }
    }

    static double bessel0(double x) {
        double sum = 1, term = 1;
        for (int k = 1; term > sum * 1e-12; ++k) term *= (x / (2 * k)) * (x / (2 * k)), sum += term;
        return sum;
    }

    void make_table() {
        if (src_ == dst_ || !src_ || !dst_ || src_ > 768000u || dst_ > 768000u) {
            half_ = 0;
            table_.clear();
            return;
        }
        constexpr double kPi = 3.14159265358979323846, kBeta = 9.0;
        const double scale = std::min(32.0, std::max(1.0, double(src_) / dst_)), cut = 0.95 / scale;
        half_ = std::min<size_t>(1024u, static_cast<size_t>(std::ceil(kHalf * scale)));
        table_.assign((kPhases + 1) * 2 * half_, 0.0f);
        for (size_t p = 0; p <= kPhases; ++p) {
            float* row = &table_[p * 2 * half_];
            double sum = 0;
            std::vector<double> h(2 * half_);
            for (size_t j = 0; j < 2 * half_; ++j) {
                const double x = double(j) - double(half_ - 1) - double(p) / kPhases, w = x / double(half_);
                const double s = x == 0 ? 1.0 : std::sin(kPi * x * cut) / (kPi * x * cut);
                h[j] = w * w >= 1 ? 0.0 : s * bessel0(kBeta * std::sqrt(1 - w * w));
                sum += h[j];
            }
            for (size_t j = 0; j < 2 * half_; ++j) row[j] = static_cast<float>(h[j] / sum);
        }
    }

    // Frames whose input is there up to frame `end`
    void make(uint64_t end, std::vector<float>& out, uint64_t limit = ~uint64_t(0)) {
        const size_t taps = 2 * half_;
        for (; made_ < limit; ++made_) {
            const uint64_t num = made_ * src_, at = num / dst_;
            if (at + half_ >= end) break;
            if (!half_) {
                const float* f = &in_[size_t(at - first_) * channels_];
                for (uint32_t c = 0; c < channels_; ++c) out.push_back(std::clamp(f[c], -1.0f, 1.0f));
                continue;
            }
            const double phase = double(num % dst_) * kPhases / dst_;
            const size_t p = static_cast<size_t>(phase);
            const float mix = static_cast<float>(phase - double(p));
            const float *a = &table_[p * taps], *b = a + taps;
            const int64_t from = int64_t(at) - int64_t(half_) + 1;
            for (uint32_t c = 0; c < channels_; ++c) {
                float sum = 0;
                for (size_t j = from < 0 ? size_t(-from) : 0; j < taps; ++j)
                    sum += in_[size_t(from + int64_t(j) - int64_t(first_)) * channels_ + c] * (a[j] + (b[j] - a[j]) * mix);
                out.push_back(std::clamp(sum, -1.0f, 1.0f));
            }
        }
        const uint64_t next = made_ * src_ / dst_, keep = next > half_ ? next - half_ : 0;
        if (keep > first_) {
            const size_t drop = std::min<size_t>(size_t(keep - first_), in_.size() / channels_);
            in_.erase(in_.begin(), in_.begin() + static_cast<std::ptrdiff_t>(drop * channels_));
            first_ += drop;
        }
    }
};

} // namespace media

#include "media/audio_aac.h"
#include "media/audio_mp3.h"
#include "media/audio_opus.h"
#include "media/audio_vorbis.h"

namespace media {

inline std::unique_ptr<AudioDecoder> create_audio_decoder(const StreamInfo& stream) {
    std::unique_ptr<AudioDecoder> dec;
    if (stream.codec == CodecId::Flac) {
        dec = std::make_unique<FlacAudioDecoder>();
    } else if (stream.codec == CodecId::Aac) {
        dec = std::make_unique<AacAudioDecoder>();
    } else if (stream.codec == CodecId::Opus) {
        dec = std::make_unique<OpusAudioDecoder>();
    } else if (stream.codec == CodecId::Mp3) {
        dec = std::make_unique<Mp3AudioDecoder>();
    } else if (stream.codec == CodecId::Vorbis) {
        dec = std::make_unique<VorbisAudioDecoder>();
    } else {
        dec = std::make_unique<PcmAudioDecoder>();
    }
    if (!dec->open(stream)) return nullptr;
    return dec;
}

} // namespace media
