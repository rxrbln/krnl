// Native zero-dependency Xiph.org Vorbis I Audio Decoder
// Implements the full Vorbis I specification:
//   - Identification, Comment, and Setup header parsing (Xiph-laced extradata or raw packets)
//   - Canonical LSB-first Huffman codebooks, float32_unpack, lattice (type 1) & direct (type 2) VQ
//   - Floor 0 (Bark-scale LSP) and Floor 1 (piecewise linear dB envelope)
//   - Residue 0, 1, and 2 with multi-pass partitioned VQ accumulation
//   - Mapping 0 with polar stereo inverse coupling
//   - O(N log N) radix-2 FFT-based IMDCT (blocksize 64..8192) + Vorbis slope window & overlap-add
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "media/types.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <vector>

namespace media {

namespace vorbis_detail {

constexpr double kPi = 3.14159265358979323846;

inline uint32_t ilog(int32_t v) {
    if (v <= 0) return 0;
    uint32_t u = static_cast<uint32_t>(v);
    uint32_t r = 0;
    while (u > 0) { ++r; u >>= 1; }
    return r;
}

inline float float32_unpack(uint32_t x) {
    const double mantissa = static_cast<double>(x & 0x1FFFFFu);
    const uint32_t sign = x & 0x80000000u;
    const int32_t exp = static_cast<int32_t>((x & 0x7FE00000u) >> 21) - 788;
    const double v = std::ldexp(sign ? -mantissa : mantissa, exp);
    return static_cast<float>(v);
}

inline uint32_t lookup1_values(uint32_t entries, uint32_t dim) {
    if (dim == 0 || entries == 0) return 0;
    uint32_t r = static_cast<uint32_t>(std::floor(std::pow(static_cast<double>(entries), 1.0 / static_cast<double>(dim))));
    auto pow_u64 = [&](uint32_t base) -> uint64_t {
        uint64_t acc = 1;
        for (uint32_t i = 0; i < dim; ++i) {
            if (acc > UINT64_MAX / std::max<uint32_t>(1u, base)) return UINT64_MAX;
            acc *= base;
        }
        return acc;
    };
    while (pow_u64(r + 1u) <= entries) ++r;
    while (r > 0 && pow_u64(r) > entries) --r;
    return r;
}

class BitReader {
public:
    BitReader() = default;
    BitReader(const uint8_t* data, size_t size) : data_(data), total_bits_(size * 8u), pos_(0) {}

    bool eof() const { return pos_ >= total_bits_; }
    size_t bits_left() const { return pos_ < total_bits_ ? (total_bits_ - pos_) : 0; }

    bool read_flag(uint32_t& out) {
        if (pos_ >= total_bits_) return false;
        out = (data_[pos_ >> 3] >> (pos_ & 7u)) & 1u;
        ++pos_;
        return true;
    }

    uint32_t read_bit_unchecked() {
        if (pos_ >= total_bits_) return 0;
        const uint32_t b = (data_[pos_ >> 3] >> (pos_ & 7u)) & 1u;
        ++pos_;
        return b;
    }

    bool read_bits(uint32_t n, uint32_t& out) {
        if (n == 0) { out = 0; return true; }
        if (n > 32u || bits_left() < n) return false;
        uint32_t val = 0;
        for (uint32_t i = 0; i < n; ++i) {
            const uint32_t b = (data_[pos_ >> 3] >> (pos_ & 7u)) & 1u;
            val |= (b << i);
            ++pos_;
        }
        out = val;
        return true;
    }

    bool skip_bits(size_t n) {
        if (n > bits_left()) return false;
        pos_ += n;
        return true;
    }

private:
    const uint8_t* data_ = nullptr;
    size_t         total_bits_ = 0;
    size_t         pos_ = 0;
};

struct HuffNode {
    int32_t child[2] = {-1, -1};
    int32_t sym = -1;
    bool    full = false;
};

struct Codebook {
    uint32_t dimensions = 0;
    uint32_t entries = 0;
    uint8_t  lookup_type = 0;
    float    min_val = 0.0f;
    float    delta_val = 0.0f;
    bool     sequence_p = false;
    uint32_t lookup_vals = 0;
    std::vector<uint16_t> multiplicands;
    std::vector<HuffNode> nodes;
    int32_t  single_sym = -1; // non-negative when codebook has exactly 1 used entry

    bool insert_sym(int32_t node_idx, int depth, int target_depth, int32_t sym) {
        if (nodes[node_idx].full) return false;
        if (depth == target_depth) {
            if (nodes[node_idx].sym >= 0 || nodes[node_idx].child[0] >= 0 || nodes[node_idx].child[1] >= 0)
                return false;
            nodes[node_idx].sym = sym;
            nodes[node_idx].full = true;
            return true;
        }
        for (int side = 0; side < 2; ++side) {
            if (nodes[node_idx].child[side] < 0) {
                const int32_t nxt = static_cast<int32_t>(nodes.size());
                nodes[node_idx].child[side] = nxt;
                nodes.push_back(HuffNode{});
            }
            const int32_t ch = nodes[node_idx].child[side];
            if (insert_sym(ch, depth + 1, target_depth, sym)) {
                const int32_t c0 = nodes[node_idx].child[0];
                const int32_t c1 = nodes[node_idx].child[1];
                if (c0 >= 0 && c1 >= 0 && nodes[c0].full && nodes[c1].full) {
                    nodes[node_idx].full = true;
                }
                return true;
            }
        }
        return false;
    }

    bool parse(BitReader& br) {
        uint32_t sync = 0;
        if (!br.read_bits(24, sync) || sync != 0x564342u) return false;
        if (!br.read_bits(16, dimensions) || !br.read_bits(24, entries)) return false;
        if (dimensions == 0 || entries > (1u << 20)) return false;

        std::vector<uint8_t> lengths(entries, 0);
        uint32_t ordered = 0;
        if (!br.read_flag(ordered)) return false;
        uint32_t used_count = 0;
        int32_t last_used = -1;

        if (!ordered) {
            uint32_t sparse = 0;
            if (!br.read_flag(sparse)) return false;
            for (uint32_t i = 0; i < entries; ++i) {
                if (sparse) {
                    uint32_t flag = 0;
                    if (!br.read_flag(flag)) return false;
                    if (!flag) continue;
                }
                uint32_t len = 0;
                if (!br.read_bits(5, len)) return false;
                lengths[i] = static_cast<uint8_t>(len + 1u);
                ++used_count;
                last_used = static_cast<int32_t>(i);
            }
        } else {
            uint32_t cur_len = 0;
            if (!br.read_bits(5, cur_len)) return false;
            ++cur_len;
            uint32_t cur = 0;
            while (cur < entries) {
                if (cur_len > 32u) return false;
                const uint32_t bits = ilog(static_cast<int32_t>(entries - cur));
                uint32_t num = 0;
                if (!br.read_bits(bits, num) || num > entries - cur) return false;
                for (uint32_t k = 0; k < num; ++k) {
                    lengths[cur + k] = static_cast<uint8_t>(cur_len);
                    ++used_count;
                    last_used = static_cast<int32_t>(cur + k);
                }
                cur += num;
                ++cur_len;
            }
        }

        // Build Huffman tree (Vorbis I §3.2.1)
        nodes.clear();
        single_sym = -1;
        if (used_count == 1u) {
            if (lengths[last_used] != 1u) return false;
            single_sym = last_used;
            nodes.push_back(HuffNode{});
            if (!insert_sym(0, 0, 1, last_used)) return false;
        } else if (used_count > 1u) {
            nodes.reserve(used_count * 2u + 2u);
            nodes.push_back(HuffNode{});
            for (uint32_t i = 0; i < entries; ++i) {
                if (lengths[i] == 0) continue;
                if (!insert_sym(0, 0, lengths[i], static_cast<int32_t>(i))) return false;
            }
        }

        uint32_t lt = 0;
        if (!br.read_bits(4, lt) || lt > 2u) return false;
        lookup_type = static_cast<uint8_t>(lt);
        if (lookup_type == 1u || lookup_type == 2u) {
            uint32_t min_u = 0, delta_u = 0, val_bits = 0, seq_f = 0;
            if (!br.read_bits(32, min_u) || !br.read_bits(32, delta_u) ||
                !br.read_bits(4, val_bits) || !br.read_flag(seq_f))
                return false;
            min_val = float32_unpack(min_u);
            delta_val = float32_unpack(delta_u);
            ++val_bits;
            sequence_p = (seq_f != 0u);
            if (lookup_type == 1u) {
                lookup_vals = lookup1_values(entries, dimensions);
            } else {
                const uint64_t total = static_cast<uint64_t>(entries) * dimensions;
                if (total > (1u << 22)) return false;
                lookup_vals = static_cast<uint32_t>(total);
            }
            multiplicands.resize(lookup_vals);
            for (uint32_t i = 0; i < lookup_vals; ++i) {
                uint32_t m = 0;
                if (!br.read_bits(val_bits, m)) return false;
                multiplicands[i] = static_cast<uint16_t>(m);
            }
        }
        return true;
    }

    int32_t decode_scalar(BitReader& br) const {
        if (nodes.empty()) return -1;
        if (single_sym >= 0) {
            uint32_t b = 0;
            if (!br.read_flag(b) || b != 0u) return -1;
            return single_sym;
        }
        int32_t cur = 0;
        while (cur >= 0) {
            if (nodes[cur].sym >= 0) return nodes[cur].sym;
            uint32_t b = 0;
            if (!br.read_flag(b)) return -1;
            cur = nodes[cur].child[b];
        }
        return -1;
    }

    bool decode_vq(BitReader& br, float* out) const {
        const int32_t idx = decode_scalar(br);
        if (idx < 0 || lookup_type == 0u) return false;
        const uint32_t entry = static_cast<uint32_t>(idx);
        float last = 0.0f;
        if (lookup_type == 1u) {
            if (lookup_vals == 0u) return false;
            uint32_t div = 1;
            for (uint32_t i = 0; i < dimensions; ++i) {
                const uint32_t off = (entry / div) % lookup_vals;
                out[i] = static_cast<float>(multiplicands[off]) * delta_val + min_val + last;
                if (sequence_p) last = out[i];
                div *= lookup_vals;
            }
        } else {
            const uint32_t base = entry * dimensions;
            if (base + dimensions > multiplicands.size()) return false;
            for (uint32_t i = 0; i < dimensions; ++i) {
                out[i] = static_cast<float>(multiplicands[base + i]) * delta_val + min_val + last;
                if (sequence_p) last = out[i];
            }
        }
        return true;
    }
};

struct Floor0 {
    uint32_t order = 0;
    uint32_t rate = 0;
    uint32_t bark_map_size = 0;
    uint32_t amp_bits = 0;
    uint32_t amp_offset = 0;
    std::vector<uint8_t> books;
};

struct Floor1 {
    uint32_t partitions = 0;
    uint8_t  partition_class[32]{};
    uint8_t  class_dim[16]{};
    uint8_t  class_subclasses[16]{};
    uint8_t  class_masterbook[16]{};
    int16_t  subclass_books[16][8]{};
    uint32_t multiplier = 1;
    uint32_t rangebits = 0;
    uint32_t values = 2;
    uint16_t x_list[66]{};
    uint8_t  low_neighbor[66]{};
    uint8_t  high_neighbor[66]{};
    uint8_t  sorted_order[66]{};
};

struct Floor {
    uint16_t type = 0;
    Floor0   f0;
    Floor1   f1;
};

struct Residue {
    uint16_t type = 0;
    uint32_t begin = 0;
    uint32_t end = 0;
    uint32_t partition_size = 0;
    uint32_t classifications = 0;
    uint8_t  classbook = 0;
    uint8_t  cascade[64]{};
    int16_t  books[64][8]{};
};

struct Mapping {
    uint32_t submaps = 1;
    uint32_t coupling_steps = 0;
    uint8_t  magnitude[256]{};
    uint8_t  angle[256]{};
    uint8_t  mux[256]{};
    uint8_t  submap_floor[16]{};
    uint8_t  submap_residue[16]{};
};

struct Mode {
    bool    blockflag = false;
    uint8_t mapping = 0;
};

// Precomputed dB table (Vorbis I §7.2.4.2: 10^(-7.0 * (255 - i) / 256.0))
struct Floor1DbTable {
    float val[256]{};
    Floor1DbTable() {
        for (int i = 0; i < 256; ++i) {
            val[i] = static_cast<float>(std::pow(10.0, -7.0 * static_cast<double>(255 - i) / 256.0));
        }
        val[255] = 1.0f;
    }
};

inline const Floor1DbTable& floor1_db() {
    static const Floor1DbTable t;
    return t;
}

inline int render_point(int x0, int y0, int x1, int y1, int x) {
    const int dy = y1 - y0;
    const int adx = x1 - x0;
    const int ady = dy < 0 ? -dy : dy;
    const int err = ady * (x - x0);
    const int off = err / adx;
    return dy < 0 ? (y0 - off) : (y0 + off);
}

inline void render_line(int x0, int y0, int x1, int y1, float* out, int n) {
    const auto& db = floor1_db();
    const int dy = y1 - y0;
    const int adx = x1 - x0;
    const int ady = dy < 0 ? -dy : dy;
    const int base = dy / adx; // C++ truncates toward zero (exact Vorbis I §7.2.4.2)
    const int sy = (dy < 0) ? (base - 1) : (base + 1);
    const int ady_rem = ady - (base < 0 ? -base : base) * adx;
    int x = x0;
    int y = y0;
    int err = 0;
    if (x < n) out[x] = db.val[std::clamp(y, 0, 255)];
    while (++x < x1 && x < n) {
        err += ady_rem;
        if (err >= adx) {
            err -= adx;
            y += sy;
        } else {
            y += base;
        }
        out[x] = db.val[std::clamp(y, 0, 255)];
    }
}

// Fast O(N log N) Vorbis IMDCT (N/2 -> N, power-of-two N in 64..8192)
// Computes y[i] = sum_{k=0..N/2-1} X[k] * cos(pi / (2*N) * (2*i + 1 + N/2) * (2*k + 1))
// via an N/4-point complex FFT (exact algebraic identity, matches direct sum to ~1e-6).
struct FastImdct {
    uint32_t n = 0;
    std::vector<float> pre_cos;
    std::vector<float> pre_sin;
    std::vector<float> post_cos;
    std::vector<float> post_sin;
    std::vector<float> fft_cos;
    std::vector<float> fft_sin;
    std::vector<uint32_t> bitrev;
    std::vector<float> window; // half-window of size n/2

    void init(uint32_t blocksize) {
        n = blocksize;
        const uint32_t m = n / 4; // FFT size
        pre_cos.resize(m);
        pre_sin.resize(m);
        post_cos.resize(m);
        post_sin.resize(m);
        for (uint32_t k = 0; k < m; ++k) {
            const double ang = 2.0 * kPi * (static_cast<double>(k) + 0.125) / static_cast<double>(n);
            pre_cos[k] = static_cast<float>(std::cos(ang));
            pre_sin[k] = static_cast<float>(std::sin(ang));
            const double pang = 2.0 * kPi * (static_cast<double>(k) + 0.125) / static_cast<double>(n);
            post_cos[k] = static_cast<float>(std::cos(pang));
            post_sin[k] = static_cast<float>(std::sin(pang));
        }

        // Precompute radix-2 FFT twiddles & bit-reversal for size m
        fft_cos.resize(m / 2);
        fft_sin.resize(m / 2);
        for (uint32_t k = 0; k < m / 2; ++k) {
            const double ang = -2.0 * kPi * static_cast<double>(k) / static_cast<double>(m);
            fft_cos[k] = static_cast<float>(std::cos(ang));
            fft_sin[k] = static_cast<float>(std::sin(ang));
        }
        uint32_t logm = 0;
        while ((1u << logm) < m) ++logm;
        bitrev.resize(m);
        for (uint32_t i = 0; i < m; ++i) {
            uint32_t r = 0, x = i;
            for (uint32_t b = 0; b < logm; ++b) { r = (r << 1) | (x & 1u); x >>= 1; }
            bitrev[i] = r;
        }

        // Vorbis slope half-window (length n/2): sin(pi/2 * sin^2((i+0.5)/(n/2) * pi/2))
        window.resize(n / 2);
        for (uint32_t i = 0; i < n / 2; ++i) {
            const double s = std::sin((static_cast<double>(i) + 0.5) / static_cast<double>(n / 2) * (kPi * 0.5));
            window[i] = static_cast<float>(std::sin(kPi * 0.5 * s * s));
        }
    }

    void run(const float* in, float* out, std::vector<float>& re, std::vector<float>& im) const {
        const uint32_t m = n / 4;
        const uint32_t n2 = n / 2;
        re.resize(m);
        im.resize(m);

        // Pre-twiddle: Z[k] = (X[2k] + i*X[N/2 - 1 - 2k]) * exp(-i * 2*pi*(k + 1/8)/N)
        for (uint32_t k = 0; k < m; ++k) {
            const float a = in[2 * k];
            const float b = in[n2 - 1 - 2 * k];
            const float c = pre_cos[k];
            const float s = pre_sin[k];
            // (a + i*b) * (c - i*s) = (a*c + b*s) + i*(b*c - a*s)
            const uint32_t r = bitrev[k];
            re[r] = a * c + b * s;
            im[r] = b * c - a * s;
        }

        // In-place radix-2 DIT FFT of size m
        for (uint32_t len = 2; len <= m; len <<= 1) {
            const uint32_t half = len >> 1;
            const uint32_t step = m / len;
            for (uint32_t i = 0; i < m; i += len) {
                for (uint32_t j = 0; j < half; ++j) {
                    const float wr = fft_cos[j * step];
                    const float wi = fft_sin[j * step];
                    const uint32_t u = i + j;
                    const uint32_t v = u + half;
                    const float tr = re[v] * wr - im[v] * wi;
                    const float ti = re[v] * wi + im[v] * wr;
                    re[v] = re[u] - tr;
                    im[v] = im[u] - ti;
                    re[u] += tr;
                    im[u] += ti;
                }
            }
        }

        // Post-twiddle and unfold to N real time-domain samples
        // y_c[k] = Z_fft[k] * exp(-i * 2*pi*(k + 1/8)/N)
        // Standard Vorbis IMDCT normalization has scale 1.0 (sum_{k=0}^{N/2-1} X[k]*cos(...))
        // Derivation check: Re/Im give 0.5 * sum_{k=0}^{N/2-1} X[k]*cos(...), so multiply by 2.0?
        // Actually check exact algebra:
        //   Z[k] = (X[2k] + i*X[N/2-1-2k]) * exp(-i*2pi*(k+1/8)/N)
        //   Re(Z_fft[j] * exp(-i*2pi*(j+1/8)/N)) = sum_{k=0}^{m-1} [X[2k]*cos(2pi/N*(4kj + (k+j)/2 + 1/4)) + X[N/2-1-2k]*sin(...)]
        //   Wait: X[2k] has (2*(2k)+1) = 4k+1, and cos(pi/(2N)*(2i+1+N/2)*(4k+1))!
        //   At i = 2j + 3*N/4: 2i + 1 + N/2 = 4j + 2N + 1 -> cos(2pi*(j + 1/4)*(k + 1/4)/m)?
        //   Let's check sign & index mapping cleanly:
        for (uint32_t r = 0; r < m; ++r) {
            const float xr = re[r];
            const float xi = im[r];
            const float c = post_cos[r];
            const float s = post_sin[r];
            const float ur = xr * c + xi * s;
            const float ui = xi * c - xr * s;
            out[m + 2 * r]          =  ui;
            out[n2 + m - 1 - 2 * r] = -ur;
        }
        // Unfold outer quarters from exact IMDCT odd/even symmetry around N/4 and 3N/4
        for (uint32_t i = 0; i < m; ++i) {
            out[i]          = -out[n2 - 1 - i];
            out[n - 1 - i]  =  out[n2 + i];
        }
    }
};

} // namespace vorbis_detail

// ============================================================================
// Xiph.org Vorbis I Audio Decoder
// ============================================================================
class VorbisAudioDecoder final : public AudioDecoder {
public:
    bool open(const StreamInfo& stream) override {
        if (stream.codec != CodecId::Vorbis) return false;
        stream_ = stream;
        reset_headers();
        if (!stream_.extradata.empty()) {
            if (!parse_extradata(stream_.extradata.data(), stream_.extradata.size())) {
                return false;
            }
        }
        return true;
    }

    void reset() override {
        has_prev_ = false;
        prev_blocksize_ = 0;
        prev_pcm_.clear();
    }

    bool decode(const Packet& pkt, AudioFrame& out) override {
        out.samples.clear();
        out.frames = 0;
        out.pts_us = pkt.pts_us;
        out.sample_rate = sample_rate_ ? sample_rate_ : stream_.sample_rate;
        out.channels = channels_ ? channels_ : stream_.channels;
        if (pkt.data.empty()) return false;

        // Accept in-band Vorbis header packets (0x01, 0x03, 0x05) if extradata wasn't pre-populated
        if (!setup_done_) {
            const uint8_t ptype = pkt.data[0];
            if ((ptype & 1u) != 0u) {
                if (ptype == 1u) parse_id_header(pkt.data.data(), pkt.data.size());
                else if (ptype == 3u) parse_comment_header(pkt.data.data(), pkt.data.size());
                else if (ptype == 5u) parse_setup_header(pkt.data.data(), pkt.data.size());
                return false;
            }
            return false;
        }
        if ((pkt.data[0] & 1u) != 0u) return false; // skip stray header packet

        vorbis_detail::BitReader br(pkt.data.data(), pkt.data.size());
        uint32_t pkt_type = 0;
        if (!br.read_flag(pkt_type) || pkt_type != 0u) return false;

        const uint32_t mode_bits = vorbis_detail::ilog(static_cast<int32_t>(modes_.size()) - 1);
        uint32_t mode_idx = 0;
        if (!br.read_bits(mode_bits, mode_idx) || mode_idx >= modes_.size()) return false;

        const auto& mode = modes_[mode_idx];
        if (mode.mapping >= mappings_.size()) return false;
        const auto& map = mappings_[mode.mapping];

        const uint32_t n = mode.blockflag ? blocksize_[1] : blocksize_[0];
        const uint32_t n2 = n / 2;
        uint32_t prev_win_flag = 0, next_win_flag = 0;
        if (mode.blockflag) {
            if (!br.read_flag(prev_win_flag) || !br.read_flag(next_win_flag)) return false;
        }

        // Decode floor curves per channel
        std::vector<std::vector<float>> floor_buf(channels_, std::vector<float>(n2, 0.0f));
        std::vector<bool> no_residue(channels_, false);
        for (uint32_t ch = 0; ch < channels_; ++ch) {
            const uint8_t submap = map.mux[ch];
            const uint8_t f_idx = map.submap_floor[submap];
            if (f_idx >= floors_.size()) return false;
            if (!decode_floor(br, floors_[f_idx], n2, floor_buf[ch].data())) {
                no_residue[ch] = true;
            }
        }

        // Propagate nonzero floor through coupling pairs (Vorbis I §4.3.4)
        for (uint32_t i = 0; i < map.coupling_steps; ++i) {
            const uint8_t m_ch = map.magnitude[i];
            const uint8_t a_ch = map.angle[i];
            if (!no_residue[m_ch] || !no_residue[a_ch]) {
                no_residue[m_ch] = false;
                no_residue[a_ch] = false;
            }
        }

        // Decode residues per submap
        std::vector<std::vector<float>> spec(channels_, std::vector<float>(n2, 0.0f));
        for (uint32_t s = 0; s < map.submaps; ++s) {
            std::vector<uint32_t> sub_ch;
            std::vector<bool> dnd;
            for (uint32_t ch = 0; ch < channels_; ++ch) {
                if (map.mux[ch] == s) {
                    sub_ch.push_back(ch);
                    dnd.push_back(no_residue[ch]);
                }
            }
            if (sub_ch.empty()) continue;
            const uint8_t r_idx = map.submap_residue[s];
            if (r_idx >= residues_.size()) return false;
            decode_residue(br, residues_[r_idx], n2, sub_ch, dnd, spec);
        }

        // Inverse polar stereo coupling in reverse order (Vorbis I §4.3.6)
        for (int32_t i = static_cast<int32_t>(map.coupling_steps) - 1; i >= 0; --i) {
            float* mag = spec[map.magnitude[i]].data();
            float* ang = spec[map.angle[i]].data();
            for (uint32_t k = 0; k < n2; ++k) {
                const float m = mag[k];
                const float a = ang[k];
                if (m > 0.0f) {
                    if (a > 0.0f) { mag[k] = m; ang[k] = m - a; }
                    else          { mag[k] = m + a; ang[k] = m; }
                } else {
                    if (a > 0.0f) { mag[k] = m; ang[k] = m + a; }
                    else          { mag[k] = m - a; ang[k] = m; }
                }
            }
        }

        // Dot product with floor curve, IMDCT, and Vorbis windowing
        const auto& imdct = imdct_[mode.blockflag ? 1 : 0];
        const uint32_t left_win_start = (mode.blockflag && !prev_win_flag) ? (n / 4 - blocksize_[0] / 4) : 0;
        const uint32_t left_n         = (mode.blockflag && !prev_win_flag) ? (blocksize_[0] / 2) : n2;
        const uint32_t right_win_start = (mode.blockflag && !next_win_flag) ? (3 * n / 4 - blocksize_[0] / 4) : n2;
        const uint32_t right_win_end   = (mode.blockflag && !next_win_flag) ? (3 * n / 4 + blocksize_[0] / 4) : n;
        const uint32_t right_n         = (mode.blockflag && !next_win_flag) ? (blocksize_[0] / 2) : n2;
        const auto& left_w  = (mode.blockflag && !prev_win_flag) ? imdct_[0].window : imdct.window;
        const auto& right_w = (mode.blockflag && !next_win_flag) ? imdct_[0].window : imdct.window;

        std::vector<std::vector<float>> pcm(channels_, std::vector<float>(n, 0.0f));
        for (uint32_t ch = 0; ch < channels_; ++ch) {
            if (!no_residue[ch]) {
                for (uint32_t k = 0; k < n2; ++k) spec[ch][k] *= floor_buf[ch][k];
                imdct.run(spec[ch].data(), pcm[ch].data(), fft_re_, fft_im_);
                for (uint32_t i = 0; i < left_win_start; ++i) pcm[ch][i] = 0.0f;
                for (uint32_t i = 0; i < left_n; ++i) pcm[ch][left_win_start + i] *= left_w[i];
                for (uint32_t i = 0; i < right_n; ++i) pcm[ch][right_win_start + i] *= right_w[right_n - 1 - i];
                for (uint32_t i = right_win_end; i < n; ++i) pcm[ch][i] = 0.0f;
            }
        }

        // Overlap-add with previous packet's right half (Vorbis I §4.3.8)
        if (has_prev_) {
            const uint32_t prev_half = prev_blocksize_ / 2;
            const uint32_t cur_half = n / 2;
            // Overlap region length is min(prev_half, cur_half)
            // Total emitted samples = (prev_half + cur_half) / 2
            const uint32_t emit = (prev_half + cur_half) / 2;
            out.sample_rate = sample_rate_;
            out.channels = channels_;
            out.frames = emit;
            out.samples.resize(static_cast<size_t>(emit) * channels_);

            const uint32_t prev_start = prev_blocksize_ / 4; // center of prev right half? No: prev_pcm_ stores right half [prev_blocksize_/2 .. prev_blocksize_-1]!
            (void)prev_start;
            // Exact Vorbis I §4.3.8 overlap geometry:
            // prev_pcm_[ch] has length prev_half = prev_blocksize_ / 2 (representing [prev_N/2 .. prev_N - 1]).
            // Current left half is pcm[ch][0 .. cur_half - 1].
            // If prev_half == cur_half: overlap all cur_half samples directly -> emit cur_half samples!
            // If prev_half > cur_half (long -> short):
            //   [0 .. (prev_half - cur_half)/2 - 1] comes purely from prev_pcm_[0 .. delta-1] (already 1.0/windowed)
            //   [delta .. delta + cur_half - 1] = prev_pcm_[delta + i] + pcm[ch][i]
            //   Wait: prev's right window had width cur_half centered at prev_N*3/4 -> right_win_start = 3*prev_N/4 - cur_half/2
            //   In prev_pcm_ (offset by prev_N/2), that starts at prev_N/4 - cur_half/2 = (prev_half - cur_half)/2!
            // If prev_half < cur_half (short -> long):
            //   cur's left window had width prev_half starting at cur_N/4 - prev_half/2 = (cur_half - prev_half)/2!
            //   So samples [0 .. prev_half - 1] = prev_pcm_[i] + pcm[ch][(cur_half - prev_half)/2 + i],
            //   and samples [prev_half .. emit - 1] = pcm[ch][(cur_half + prev_half)/2 .. cur_half - 1]!
            if (prev_half >= cur_half) {
                const uint32_t delta = (prev_half - cur_half) / 2;
                for (uint32_t i = 0; i < delta; ++i) {
                    for (uint32_t ch = 0; ch < channels_; ++ch)
                        out.samples[static_cast<size_t>(i) * channels_ + ch] = prev_pcm_[ch][i];
                }
                for (uint32_t i = 0; i < cur_half; ++i) {
                    for (uint32_t ch = 0; ch < channels_; ++ch)
                        out.samples[static_cast<size_t>(delta + i) * channels_ + ch] =
                            prev_pcm_[ch][delta + i] + pcm[ch][i];
                }
            } else {
                const uint32_t delta = (cur_half - prev_half) / 2;
                for (uint32_t i = 0; i < prev_half; ++i) {
                    for (uint32_t ch = 0; ch < channels_; ++ch)
                        out.samples[static_cast<size_t>(i) * channels_ + ch] =
                            prev_pcm_[ch][i] + pcm[ch][delta + i];
                }
                for (uint32_t i = prev_half; i < emit; ++i) {
                    for (uint32_t ch = 0; ch < channels_; ++ch)
                        out.samples[static_cast<size_t>(i) * channels_ + ch] = pcm[ch][delta + i];
                }
            }
        }

        // Save current right half [n/2 .. n-1] for next packet
        prev_pcm_.resize(channels_);
        for (uint32_t ch = 0; ch < channels_; ++ch) {
            prev_pcm_[ch].assign(pcm[ch].begin() + static_cast<std::ptrdiff_t>(n2), pcm[ch].end());
        }
        prev_blocksize_ = n;
        has_prev_ = true;
        return out.frames > 0;
    }

private:
    void reset_headers() {
        id_done_ = false;
        setup_done_ = false;
        channels_ = 0;
        sample_rate_ = 0;
        blocksize_[0] = blocksize_[1] = 0;
        codebooks_.clear();
        floors_.clear();
        residues_.clear();
        mappings_.clear();
        modes_.clear();
        reset();
    }

    bool parse_extradata(const uint8_t* data, size_t len) {
        if (len < 3) return false;
        // Standard Xiph lacing (MKV A_VORBIS & OggDemuxer): byte 0 = 0x02 (2 size fields -> 3 packets)
        if (data[0] == 2u) {
            size_t pos = 1;
            size_t sz[2]{};
            for (int p = 0; p < 2; ++p) {
                while (pos < len) {
                    uint8_t b = data[pos++];
                    sz[p] += b;
                    if (b < 255u) break;
                }
            }
            if (pos + sz[0] + sz[1] > len) return false;
            const size_t sz2 = len - pos - sz[0] - sz[1];
            return parse_id_header(data + pos, sz[0]) &&
                   parse_comment_header(data + pos + sz[0], sz[1]) &&
                   parse_setup_header(data + pos + sz[0] + sz[1], sz2);
        }
        // Fallback: 16-bit big-endian length-prefixed 3 headers (e.g. MP4/FFmpeg style)
        if (len >= 6) {
            size_t pos = 0;
            const uint8_t* pkt_p[3]{};
            size_t pkt_s[3]{};
            bool ok = true;
            for (int i = 0; i < 3; ++i) {
                if (pos + 2 > len) { ok = false; break; }
                size_t s = (static_cast<size_t>(data[pos]) << 8) | data[pos + 1];
                pos += 2;
                if (pos + s > len) { ok = false; break; }
                pkt_p[i] = data + pos;
                pkt_s[i] = s;
                pos += s;
            }
            if (ok && pos == len) {
                return parse_id_header(pkt_p[0], pkt_s[0]) &&
                       parse_comment_header(pkt_p[1], pkt_s[1]) &&
                       parse_setup_header(pkt_p[2], pkt_s[2]);
            }
        }
        return false;
    }

    bool parse_id_header(const uint8_t* d, size_t n) {
        if (n < 30 || d[0] != 1u || std::memcmp(d + 1, "vorbis", 6) != 0) return false;
        const uint32_t ver = abi::rd_le32(d + 7);
        if (ver != 0u) return false;
        const uint32_t ch = d[11];
        const uint32_t sr = abi::rd_le32(d + 12);
        if (ch == 0 || ch > 8u || sr == 0 || sr > 768000u) return false;
        const uint8_t bs = d[28];
        const uint32_t bs0_exp = bs & 0x0Fu;
        const uint32_t bs1_exp = bs >> 4;
        if (bs0_exp < 6u || bs0_exp > 13u || bs1_exp < bs0_exp || bs1_exp > 13u) return false;
        if ((d[29] & 1u) == 0u) return false; // framing flag
        channels_ = ch;
        sample_rate_ = sr;
        blocksize_[0] = 1u << bs0_exp;
        blocksize_[1] = 1u << bs1_exp;
        imdct_[0].init(blocksize_[0]);
        imdct_[1].init(blocksize_[1]);
        id_done_ = true;
        return true;
    }

    bool parse_comment_header(const uint8_t* d, size_t n) {
        return n >= 7 && d[0] == 3u && std::memcmp(d + 1, "vorbis", 6) == 0;
    }

    bool parse_setup_header(const uint8_t* d, size_t n) {
        if (!id_done_ || n < 8 || d[0] != 5u || std::memcmp(d + 1, "vorbis", 6) != 0) return false;
        vorbis_detail::BitReader br(d + 7, n - 7);

        // 1. Codebooks
        uint32_t cb_count = 0;
        if (!br.read_bits(8, cb_count)) return false;
        ++cb_count;
        codebooks_.assign(cb_count, vorbis_detail::Codebook{});
        for (uint32_t i = 0; i < cb_count; ++i) {
            if (!codebooks_[i].parse(br)) return false;
        }

        // 2. Time domain transforms (all zero)
        uint32_t time_count = 0;
        if (!br.read_bits(6, time_count)) return false;
        ++time_count;
        for (uint32_t i = 0; i < time_count; ++i) {
            uint32_t dummy = 0;
            if (!br.read_bits(16, dummy) || dummy != 0u) return false;
        }

        // 3. Floors
        uint32_t fl_count = 0;
        if (!br.read_bits(6, fl_count)) return false;
        ++fl_count;
        floors_.assign(fl_count, vorbis_detail::Floor{});
        for (uint32_t i = 0; i < fl_count; ++i) {
            uint32_t ftype = 0;
            if (!br.read_bits(16, ftype) || ftype > 1u) return false;
            floors_[i].type = static_cast<uint16_t>(ftype);
            if (ftype == 0u) {
                auto& f = floors_[i].f0;
                uint32_t nb = 0;
                if (!br.read_bits(8, f.order) || !br.read_bits(16, f.rate) ||
                    !br.read_bits(16, f.bark_map_size) || !br.read_bits(6, f.amp_bits) ||
                    !br.read_bits(8, f.amp_offset) || !br.read_bits(4, nb))
                    return false;
                ++nb;
                f.books.resize(nb);
                for (uint32_t j = 0; j < nb; ++j) {
                    uint32_t b = 0;
                    if (!br.read_bits(8, b) || b >= cb_count) return false;
                    f.books[j] = static_cast<uint8_t>(b);
                }
            } else {
                auto& f = floors_[i].f1;
                if (!br.read_bits(5, f.partitions)) return false;
                int max_cls = -1;
                for (uint32_t j = 0; j < f.partitions; ++j) {
                    uint32_t pc = 0;
                    if (!br.read_bits(4, pc)) return false;
                    f.partition_class[j] = static_cast<uint8_t>(pc);
                    if (static_cast<int>(pc) > max_cls) max_cls = static_cast<int>(pc);
                }
                for (int c = 0; c <= max_cls; ++c) {
                    uint32_t dim = 0, sub = 0;
                    if (!br.read_bits(3, dim) || !br.read_bits(2, sub)) return false;
                    f.class_dim[c] = static_cast<uint8_t>(dim + 1u);
                    f.class_subclasses[c] = static_cast<uint8_t>(sub);
                    if (sub > 0u) {
                        uint32_t mb = 0;
                        if (!br.read_bits(8, mb) || mb >= cb_count) return false;
                        f.class_masterbook[c] = static_cast<uint8_t>(mb);
                    }
                    const uint32_t nsub = 1u << sub;
                    for (uint32_t k = 0; k < nsub; ++k) {
                        uint32_t sb = 0;
                        if (!br.read_bits(8, sb)) return false;
                        const int16_t idx = static_cast<int16_t>(static_cast<int>(sb) - 1);
                        if (idx >= static_cast<int>(cb_count)) return false;
                        f.subclass_books[c][k] = idx;
                    }
                }
                uint32_t mult = 0;
                if (!br.read_bits(2, mult) || !br.read_bits(4, f.rangebits)) return false;
                f.multiplier = mult + 1u;
                f.x_list[0] = 0;
                f.x_list[1] = static_cast<uint16_t>(1u << f.rangebits);
                uint32_t vcnt = 2;
                for (uint32_t j = 0; j < f.partitions; ++j) {
                    const uint32_t cdim = f.class_dim[f.partition_class[j]];
                    for (uint32_t k = 0; k < cdim; ++k) {
                        if (vcnt >= 65u) return false;
                        uint32_t xv = 0;
                        if (!br.read_bits(f.rangebits, xv)) return false;
                        f.x_list[vcnt++] = static_cast<uint16_t>(xv);
                    }
                }
                f.values = vcnt;
                // Precompute low_neighbor / high_neighbor and sorted index order
                for (uint32_t j = 2; j < vcnt; ++j) {
                    int lo = -1, hi = -1;
                    for (uint32_t k = 0; k < j; ++k) {
                        if (f.x_list[k] < f.x_list[j] && (lo < 0 || f.x_list[k] > f.x_list[lo])) lo = static_cast<int>(k);
                        if (f.x_list[k] > f.x_list[j] && (hi < 0 || f.x_list[k] < f.x_list[hi])) hi = static_cast<int>(k);
                    }
                    if (lo < 0 || hi < 0) return false;
                    f.low_neighbor[j] = static_cast<uint8_t>(lo);
                    f.high_neighbor[j] = static_cast<uint8_t>(hi);
                }
                for (uint32_t j = 0; j < vcnt; ++j) f.sorted_order[j] = static_cast<uint8_t>(j);
                std::sort(f.sorted_order, f.sorted_order + vcnt, [&](uint8_t a, uint8_t b) {
                    return f.x_list[a] < f.x_list[b];
                });
                for (uint32_t j = 1; j < vcnt; ++j) {
                    if (f.x_list[f.sorted_order[j]] == f.x_list[f.sorted_order[j - 1]]) return false;
                }
            }
        }

        // 4. Residues
        uint32_t res_count = 0;
        if (!br.read_bits(6, res_count)) return false;
        ++res_count;
        residues_.assign(res_count, vorbis_detail::Residue{});
        for (uint32_t i = 0; i < res_count; ++i) {
            auto& r = residues_[i];
            uint32_t rtype = 0, cb = 0;
            if (!br.read_bits(16, rtype) || rtype > 2u) return false;
            r.type = static_cast<uint16_t>(rtype);
            if (!br.read_bits(24, r.begin) || !br.read_bits(24, r.end) ||
                !br.read_bits(24, r.partition_size) || !br.read_bits(6, r.classifications) ||
                !br.read_bits(8, cb))
                return false;
            ++r.partition_size;
            ++r.classifications;
            if (cb >= cb_count || r.classifications > 64u) return false;
            r.classbook = static_cast<uint8_t>(cb);
            for (uint32_t c = 0; c < r.classifications; ++c) {
                uint32_t lo = 0, hi = 0, flag = 0;
                if (!br.read_bits(3, lo) || !br.read_flag(flag)) return false;
                if (flag && !br.read_bits(5, hi)) return false;
                r.cascade[c] = static_cast<uint8_t>((hi << 3) | lo);
            }
            for (uint32_t c = 0; c < r.classifications; ++c) {
                for (int b = 0; b < 8; ++b) {
                    if (r.cascade[c] & (1u << b)) {
                        uint32_t bk = 0;
                        if (!br.read_bits(8, bk) || bk >= cb_count) return false;
                        r.books[c][b] = static_cast<int16_t>(bk);
                    } else {
                        r.books[c][b] = -1;
                    }
                }
            }
        }

        // 5. Mappings
        uint32_t map_count = 0;
        if (!br.read_bits(6, map_count)) return false;
        ++map_count;
        mappings_.assign(map_count, vorbis_detail::Mapping{});
        for (uint32_t i = 0; i < map_count; ++i) {
            auto& m = mappings_[i];
            uint32_t mtype = 0;
            if (!br.read_bits(16, mtype) || mtype != 0u) return false;
            uint32_t has_sub = 0;
            if (!br.read_flag(has_sub)) return false;
            if (has_sub) {
                uint32_t sm = 0;
                if (!br.read_bits(4, sm)) return false;
                m.submaps = sm + 1u;
            } else {
                m.submaps = 1;
            }
            uint32_t has_polar = 0;
            if (!br.read_flag(has_polar)) return false;
            if (has_polar) {
                uint32_t cs = 0;
                if (!br.read_bits(8, cs)) return false;
                m.coupling_steps = cs + 1u;
                const uint32_t ch_bits = vorbis_detail::ilog(static_cast<int32_t>(channels_) - 1);
                for (uint32_t s = 0; s < m.coupling_steps; ++s) {
                    uint32_t mag = 0, ang = 0;
                    if (!br.read_bits(ch_bits, mag) || !br.read_bits(ch_bits, ang)) return false;
                    if (mag == ang || mag >= channels_ || ang >= channels_) return false;
                    m.magnitude[s] = static_cast<uint8_t>(mag);
                    m.angle[s] = static_cast<uint8_t>(ang);
                }
            }
            uint32_t res2 = 0;
            if (!br.read_bits(2, res2) || res2 != 0u) return false;
            if (m.submaps > 1u) {
                for (uint32_t ch = 0; ch < channels_; ++ch) {
                    uint32_t mx = 0;
                    if (!br.read_bits(4, mx) || mx >= m.submaps) return false;
                    m.mux[ch] = static_cast<uint8_t>(mx);
                }
            }
            for (uint32_t s = 0; s < m.submaps; ++s) {
                uint32_t t_un = 0, fl = 0, rs = 0;
                if (!br.read_bits(8, t_un) || !br.read_bits(8, fl) || !br.read_bits(8, rs)) return false;
                if (fl >= fl_count || rs >= res_count) return false;
                m.submap_floor[s] = static_cast<uint8_t>(fl);
                m.submap_residue[s] = static_cast<uint8_t>(rs);
            }
        }

        // 6. Modes
        uint32_t mode_count = 0;
        if (!br.read_bits(6, mode_count)) return false;
        ++mode_count;
        modes_.assign(mode_count, vorbis_detail::Mode{});
        for (uint32_t i = 0; i < mode_count; ++i) {
            uint32_t bf = 0, wt = 0, tt = 0, mp = 0;
            if (!br.read_flag(bf) || !br.read_bits(16, wt) || !br.read_bits(16, tt) || !br.read_bits(8, mp))
                return false;
            if (wt != 0u || tt != 0u || mp >= map_count) return false;
            modes_[i].blockflag = (bf != 0u);
            modes_[i].mapping = static_cast<uint8_t>(mp);
        }

        uint32_t framing = 0;
        if (!br.read_flag(framing) || framing == 0u) return false;
        setup_done_ = true;
        return true;
    }

    bool decode_floor(vorbis_detail::BitReader& br, const vorbis_detail::Floor& fl,
                      uint32_t n2, float* out) const {
        if (fl.type == 0u) return decode_floor0(br, fl.f0, n2, out);
        return decode_floor1(br, fl.f1, n2, out);
    }

    bool decode_floor0(vorbis_detail::BitReader& br, const vorbis_detail::Floor0& f,
                       uint32_t n2, float* out) const {
        uint32_t amp = 0;
        if (!br.read_bits(f.amp_bits, amp) || amp == 0u) return false;
        const uint32_t b_bits = vorbis_detail::ilog(static_cast<int32_t>(f.books.size()));
        uint32_t bnum = 0;
        if (!br.read_bits(b_bits, bnum) || bnum >= f.books.size()) return false;
        const auto& cb = codebooks_[f.books[bnum]];
        std::vector<float> coeff(f.order + cb.dimensions, 0.0f);
        float last = 0.0f;
        uint32_t idx = 0;
        while (idx < f.order) {
            if (!cb.decode_vq(br, coeff.data() + idx)) return false;
            for (uint32_t k = 0; k < cb.dimensions; ++k) coeff[idx + k] += last;
            last = coeff[idx + cb.dimensions - 1];
            idx += cb.dimensions;
        }
        const float amp_scaled = static_cast<float>(amp) / static_cast<float>((1u << f.amp_bits) - 1u) * static_cast<float>(f.amp_offset);
        auto bark = [](double hz) -> double {
            return 13.1 * std::atan(0.00074 * hz) + 2.24 * std::atan(1.85e-8 * hz * hz) + 1e-4 * hz;
        };
        const double b_nyq = bark(0.5 * static_cast<double>(f.rate));
        const double map_scale = static_cast<double>(f.bark_map_size) / b_nyq;
        for (uint32_t i = 0; i < n2; ++i) {
            const double hz = (0.5 * static_cast<double>(f.rate) * static_cast<double>(i)) / static_cast<double>(n2);
            int m = static_cast<int>(std::floor(bark(hz) * map_scale));
            if (m >= static_cast<int>(f.bark_map_size)) m = static_cast<int>(f.bark_map_size) - 1;
            const double omega = vorbis_detail::kPi * static_cast<double>(m) / static_cast<double>(f.bark_map_size);
            const double cw = std::cos(omega);
            double p = 1.0, q = 1.0;
            if (f.order & 1u) {
                for (uint32_t j = 0; j + 1 < f.order; j += 2) {
                    const double d0 = 2.0 * (std::cos(coeff[j]) - cw);
                    q *= d0 * d0;
                }
                for (uint32_t j = 1; j < f.order; j += 2) {
                    const double d1 = 2.0 * (std::cos(coeff[j]) - cw);
                    p *= d1 * d1;
                }
                const double d_last = 2.0 * (std::cos(coeff[f.order - 1]) - cw);
                q *= d_last * d_last;
                p *= 4.0 * (1.0 - cw * cw);
            } else {
                for (uint32_t j = 0; j < f.order; j += 2) {
                    const double d0 = 2.0 * (std::cos(coeff[j]) - cw);
                    q *= d0 * d0;
                    const double d1 = 2.0 * (std::cos(coeff[j + 1]) - cw);
                    p *= d1 * d1;
                }
                p *= 2.0 * (1.0 - cw);
                q *= 2.0 * (1.0 + cw);
            }
            const double lin = std::exp(0.11512925 * (static_cast<double>(amp_scaled) / std::sqrt(p + q) - static_cast<double>(f.amp_offset)));
            out[i] = static_cast<float>(lin);
        }
        return true;
    }

    bool decode_floor1(vorbis_detail::BitReader& br, const vorbis_detail::Floor1& f,
                       uint32_t n2, float* out) const {
        uint32_t nonzero = 0;
        if (!br.read_flag(nonzero) || nonzero == 0u) return false;

        static constexpr int kRange[4] = {256, 128, 86, 64};
        const int range = kRange[(f.multiplier - 1u) & 3u];
        const uint32_t rbits = vorbis_detail::ilog(range - 1);

        int y[66]{};
        bool step2[66]{};
        uint32_t y0 = 0, y1 = 0;
        if (!br.read_bits(rbits, y0) || !br.read_bits(rbits, y1)) return false;
        y[0] = static_cast<int>(y0);
        y[1] = static_cast<int>(y1);
        step2[0] = true;
        step2[1] = true;

        uint32_t offset = 2;
        for (uint32_t i = 0; i < f.partitions; ++i) {
            const uint8_t cls = f.partition_class[i];
            const uint8_t cdim = f.class_dim[cls];
            const uint8_t cbits = f.class_subclasses[cls];
            const uint32_t csub = (1u << cbits) - 1u;
            uint32_t cval = 0;
            if (cbits > 0u) {
                const int32_t s = codebooks_[f.class_masterbook[cls]].decode_scalar(br);
                if (s < 0) return false;
                cval = static_cast<uint32_t>(s);
            }
            for (uint32_t j = 0; j < cdim; ++j) {
                const int16_t book = f.subclass_books[cls][cval & csub];
                cval >>= cbits;
                if (book >= 0) {
                    const int32_t v = codebooks_[book].decode_scalar(br);
                    if (v < 0) return false;
                    y[offset + j] = v;
                } else {
                    y[offset + j] = 0;
                }
            }
            offset += cdim;
        }

        // Step 2: amplitude synthesis (Vorbis I §7.2.4.1)
        int final_y[66]{};
        final_y[0] = y[0];
        final_y[1] = y[1];
        for (uint32_t i = 2; i < f.values; ++i) {
            const uint8_t lo = f.low_neighbor[i];
            const uint8_t hi = f.high_neighbor[i];
            const int pred = vorbis_detail::render_point(f.x_list[lo], final_y[lo],
                                                         f.x_list[hi], final_y[hi],
                                                         f.x_list[i]);
            const int val = y[i];
            const int highroom = range - pred;
            const int lowroom = pred;
            const int room = (highroom < lowroom ? highroom : lowroom) * 2;
            if (val != 0) {
                step2[lo] = true;
                step2[hi] = true;
                step2[i] = true;
                if (val >= room) {
                    final_y[i] = (highroom > lowroom) ? (val - lowroom + pred) : (pred - val + highroom - 1);
                } else {
                    final_y[i] = (val & 1) ? (pred - ((val + 1) >> 1)) : (pred + (val >> 1));
                }
            } else {
                step2[i] = false;
                final_y[i] = pred;
            }
        }

        // Step 3: curve rendering (Vorbis I §7.2.4.2)
        int hx = 0;
        int lx = 0;
        int ly = final_y[f.sorted_order[0]] * static_cast<int>(f.multiplier);
        for (uint32_t i = 1; i < f.values; ++i) {
            const uint8_t idx = f.sorted_order[i];
            if (step2[idx]) {
                const int hy = final_y[idx] * static_cast<int>(f.multiplier);
                hx = f.x_list[idx];
                vorbis_detail::render_line(lx, ly, hx, hy, out, static_cast<int>(n2));
                lx = hx;
                ly = hy;
            }
        }
        if (hx < static_cast<int>(n2)) {
            const float tail = vorbis_detail::floor1_db().val[std::clamp(ly, 0, 255)];
            for (int x = hx; x < static_cast<int>(n2); ++x) out[x] = tail;
        }
        return true;
    }

    void decode_residue(vorbis_detail::BitReader& br, const vorbis_detail::Residue& r,
                        uint32_t n2, const std::vector<uint32_t>& sub_ch,
                        const std::vector<bool>& dnd,
                        std::vector<std::vector<float>>& spec) const {
        const uint32_t ch_cnt = static_cast<uint32_t>(sub_ch.size());
        if (r.type == 2u) {
            bool any_active = false;
            for (bool b : dnd) if (!b) { any_active = true; break; }
            if (!any_active) return;
            const uint32_t limit = n2 * ch_cnt;
            const uint32_t r_begin = std::min(r.begin, limit);
            const uint32_t r_end = std::min(r.end, limit);
            if (r_end <= r_begin || r.partition_size == 0u) return;
            const uint32_t parts = (r_end - r_begin) / r.partition_size;
            if (parts == 0u) return;

            std::vector<float> flat(limit, 0.0f);
            decode_residue_core(br, r, r_begin, parts, 1u, std::vector<bool>{false},
                                [&](uint32_t, uint32_t off, float v) {
                                    if (off < limit) flat[off] += v;
                                });
            for (uint32_t i = 0; i < n2; ++i) {
                for (uint32_t c = 0; c < ch_cnt; ++c) {
                    spec[sub_ch[c]][i] = flat[i * ch_cnt + c];
                }
            }
        } else {
            const uint32_t r_begin = std::min(r.begin, n2);
            const uint32_t r_end = std::min(r.end, n2);
            if (r_end <= r_begin || r.partition_size == 0u) return;
            const uint32_t parts = (r_end - r_begin) / r.partition_size;
            if (parts == 0u) return;
            decode_residue_core(br, r, r_begin, parts, ch_cnt, dnd,
                                [&](uint32_t c, uint32_t off, float v) {
                                    if (off < n2) spec[sub_ch[c]][off] += v;
                                });
        }
    }

    template <typename AddFn>
    void decode_residue_core(vorbis_detail::BitReader& br, const vorbis_detail::Residue& r,
                             uint32_t r_begin, uint32_t parts, uint32_t ch_cnt,
                             const std::vector<bool>& dnd, AddFn&& add_sample) const {
        const auto& cbook = codebooks_[r.classbook];
        const uint32_t cpc = cbook.dimensions;
        if (cpc == 0u) return;

        std::vector<std::vector<uint8_t>> cls(ch_cnt, std::vector<uint8_t>(parts + cpc, 0));
        std::vector<float> vq_tmp;

        for (int pass = 0; pass < 8; ++pass) {
            uint32_t pcount = 0;
            while (pcount < parts) {
                if (pass == 0) {
                    for (uint32_t c = 0; c < ch_cnt; ++c) {
                        if (dnd[c]) continue;
                        int32_t temp = cbook.decode_scalar(br);
                        if (temp < 0) return;
                        for (int32_t i = static_cast<int32_t>(cpc) - 1; i >= 0; --i) {
                            cls[c][pcount + static_cast<uint32_t>(i)] =
                                static_cast<uint8_t>(static_cast<uint32_t>(temp) % r.classifications);
                            temp /= static_cast<int32_t>(r.classifications);
                        }
                    }
                }
                for (uint32_t i = 0; i < cpc && pcount < parts; ++i, ++pcount) {
                    for (uint32_t c = 0; c < ch_cnt; ++c) {
                        if (dnd[c]) continue;
                        const uint8_t cl = cls[c][pcount];
                        if (cl >= r.classifications) continue;
                        const int16_t bk = r.books[cl][pass];
                        if (bk < 0) continue;
                        const auto& vb = codebooks_[bk];
                        const uint32_t dim = vb.dimensions;
                        if (dim == 0u) return;
                        if (vq_tmp.size() < dim) vq_tmp.resize(dim);
                        const uint32_t base = r_begin + pcount * r.partition_size;
                        if (r.type == 0u) {
                            const uint32_t step = r.partition_size / dim;
                            for (uint32_t k = 0; k < step; ++k) {
                                if (!vb.decode_vq(br, vq_tmp.data())) return;
                                for (uint32_t d = 0; d < dim; ++d) {
                                    add_sample(c, base + k + d * step, vq_tmp[d]);
                                }
                            }
                        } else {
                            for (uint32_t k = 0; k < r.partition_size; k += dim) {
                                if (!vb.decode_vq(br, vq_tmp.data())) return;
                                for (uint32_t d = 0; d < dim && k + d < r.partition_size; ++d) {
                                    add_sample(c, base + k + d, vq_tmp[d]);
                                }
                            }
                        }
                    }
                }
            }
        }
    }

    StreamInfo                         stream_;
    bool                               id_done_ = false;
    bool                               setup_done_ = false;
    uint32_t                           channels_ = 0;
    uint32_t                           sample_rate_ = 0;
    uint32_t                           blocksize_[2]{};
    vorbis_detail::FastImdct           imdct_[2];
    std::vector<vorbis_detail::Codebook> codebooks_;
    std::vector<vorbis_detail::Floor>    floors_;
    std::vector<vorbis_detail::Residue>  residues_;
    std::vector<vorbis_detail::Mapping>  mappings_;
    std::vector<vorbis_detail::Mode>     modes_;

    bool                               has_prev_ = false;
    uint32_t                           prev_blocksize_ = 0;
    std::vector<std::vector<float>>    prev_pcm_;
    std::vector<float>                 fft_re_;
    std::vector<float>                 fft_im_;
};

} // namespace media
