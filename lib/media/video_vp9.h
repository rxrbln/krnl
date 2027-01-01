// VP9 video decoder, all profiles, written from the VP9 Bitstream & Decoding Process Specification v0.7
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "abi/endian.h"
#include "media/jit.h"
#include "media/types.h"
#include "media/video_vp9_dsp.h"
#include "media/video_vp9_tables.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <type_traits>
#include <vector>

namespace media {

namespace vp9_detail {

// 8 bit quantizers, also used by AV1
inline int16_t dc_qlookup(int q) { return tab::dc_qlookup[0][std::clamp(q, 0, 255)]; }
inline int16_t ac_qlookup(int q) { return tab::ac_qlookup[0][std::clamp(q, 0, 255)]; }

class BitReader {
public:
    BitReader(const uint8_t* data, size_t len) : data_(data), total_(len * 8u) {}

    size_t bits_left() const { return (pos_ <= total_) ? (total_ - pos_) : 0; }
    size_t byte_pos() const { return (pos_ + 7u) >> 3; }
    bool overrun() const { return overrun_; }

    uint32_t read(unsigned n) {
        uint32_t v = 0;
        for (unsigned i = 0; i < n; ++i) {
            v <<= 1;
            if (pos_ < total_) {
                v |= (data_[pos_ >> 3] >> (7u - (pos_ & 7u))) & 1u;
                ++pos_;
            } else {
                overrun_ = true;
            }
        }
        return v;
    }

    int32_t read_signed(unsigned n) {
        int32_t v = static_cast<int32_t>(read(n));
        return read(1) ? -v : v;
    }

    // Two's complement signed integer of width n (AV1 su(n))
    int32_t read_su(unsigned n) {
        if (n == 0 || n > 31) return 0;
        uint32_t v = read(n);
        uint32_t sign_mask = 1u << (n - 1u);
        if (v & sign_mask) return static_cast<int32_t>(v) - static_cast<int32_t>(sign_mask << 1);
        return static_cast<int32_t>(v);
    }

    // Non-symmetric unsigned integer in [0, n-1] (AV1 ns(n))
    uint32_t read_ns(uint32_t n) {
        if (n <= 1) return 0;
        unsigned w = 0;
        for (uint32_t t = n; t > 0; t >>= 1) ++w;
        uint32_t m = (1u << w) - n;
        uint32_t v = read(w - 1u);
        if (v < m) return v;
        uint32_t extra = read(1);
        return (v << 1) - m + extra;
    }

    // Unsigned variable-length integer (AV1 uvlc())
    uint32_t read_uvlc() {
        unsigned zeros = 0;
        while (zeros < 32 && read(1) == 0) ++zeros;
        if (zeros >= 32) return 0xFFFFFFFFu;
        return read(zeros) + ((1u << zeros) - 1u);
    }

    void byte_align() { pos_ = (pos_ + 7u) & ~size_t(7); }

private:
    const uint8_t* data_ = nullptr;
    size_t total_ = 0;
    size_t pos_ = 0;
    bool overrun_ = false;
};


inline int inv_recenter_nonneg(int v, int m) {
    if (v > 2 * m) return v;
    if (v & 1) return m - ((v + 1) >> 1);
    return m + (v >> 1);
}

// Section 9.2
class BoolDecoder {
public:
    // False if there are no data or the marker bit is set
    bool init(const uint8_t* data, size_t size) {
        p_ = data;
        end_ = data + size;
        value_ = 0;
        bits_ = 0;
        range_ = 255;
        return size > 0 && read(128) == 0;
    }

    inline __attribute__((always_inline)) int read(int prob) {
        if (bits_ < 8) fill();
        const uint32_t split = 1 + (((range_ - 1) * static_cast<uint32_t>(prob)) >> 8);
        const uint64_t limit = static_cast<uint64_t>(split) << 56;
        const int bit = value_ >= limit;
        if (bit) {
            range_ -= split;
            value_ -= limit;
        } else {
            range_ = split;
        }
        const int shift = __builtin_clz(range_) - 24;
        range_ <<= shift;
        value_ <<= shift;
        bits_ -= shift;
        return bit;
    }

    int literal(int n) {
        int x = 0;
        while (n-- > 0) x = 2 * x + read(128);
        return x;
    }

    // Section 9.3.3 for trees whose probabilities are stored in the order of the nodes
    int tree(const int8_t* t, const uint8_t* probs) {
        int n = 0;
        do n = t[n + read(probs[n >> 1])]; while (n > 0);
        return -n;
    }

    // True if more bits were used than the data contain, which no valid stream does
    bool overrun() const { return bits_ > kPadding / 2 && bits_ < kPadding + 8; }

private:
    static constexpr int kPadding = 1 << 30;

    void fill() {
        if (end_ - p_ >= 8) {
            // Bits below the counted ones are the true next bits, so that they may be set again
            value_ |= abi::rd_be64(p_) >> bits_;
            const int n = (63 - bits_) >> 3;
            p_ += n;
            bits_ += n * 8;
            return;
        }
        while (bits_ <= 56 && p_ < end_) {
            value_ |= static_cast<uint64_t>(*p_++) << (56 - bits_);
            bits_ += 8;
        }
        if (p_ == end_ && bits_ < 8) bits_ += kPadding;
    }

    const uint8_t* p_ = nullptr;
    const uint8_t* end_ = nullptr;
    uint64_t value_ = 0;
    uint32_t range_ = 255;
    int bits_ = 0;
};

enum : int { TX_4X4 = 0, TX_8X8, TX_16X16, TX_32X32 };
enum : int { ONLY_4X4 = 0, ALLOW_32X32 = 3, TX_MODE_SELECT = 4 };
enum : int { BLOCK_8X8 = 3, BLOCK_16X16 = 6, BLOCK_64X64 = 12, BLOCK_SIZES = 13 };
enum : int { NEARESTMV = 10, NEARMV, ZEROMV, NEWMV };
enum : int { INTRA_FRAME = 0, LAST_FRAME, GOLDEN_FRAME, ALTREF_FRAME }; // 0 as second reference: none
enum : int { SINGLE_REFERENCE = 0, COMPOUND_REFERENCE, REFERENCE_MODE_SELECT };
enum : int { SEG_LVL_ALT_Q = 0, SEG_LVL_ALT_L, SEG_LVL_REF_FRAME, SEG_LVL_SKIP };
inline constexpr int SWITCHABLE = 4;
inline constexpr int CS_RGB = 7;

// The largest luma picture of any level in Annex A, bounds the memory that a stream can ask for
inline constexpr uint64_t kMaxPictureSamples = 35651584;

// Section 10.5: all probabilities that a frame context keeps
struct Probs {
    uint8_t coef[4][2][2][6][6][3];
    uint8_t partition[16][3];
    uint8_t y_mode[4][9];
    uint8_t uv_mode[10][9];
    uint8_t is_inter[4];
    uint8_t comp_mode[5];
    uint8_t comp_ref[5];
    uint8_t single_ref[5][2];
    uint8_t inter_mode[7][3];
    uint8_t interp_filter[4][2];
    uint8_t mv_joint[3];
    uint8_t mv_sign[2];
    uint8_t mv_class[2][10];
    uint8_t mv_class0_bit[2];
    uint8_t mv_bits[2][10];
    uint8_t mv_class0_fr[2][2][3];
    uint8_t mv_fr[2][3];
    uint8_t mv_class0_hp[2];
    uint8_t mv_hp[2];
    // Section 7.1.2 loads these two apart from the others
    struct TxSkip {
        uint8_t tx[4][2][3];
        uint8_t skip[3];
    } ts;

    void set_defaults() {
        const auto copy = [](auto& to, const auto& from) {
            static_assert(sizeof(to) == sizeof(from));
            std::memcpy(&to, &from, sizeof(to));
        };
        copy(coef, tab::default_coef_probs);
        copy(partition, tab::default_partition_probs);
        copy(y_mode, tab::default_y_mode_probs);
        copy(uv_mode, tab::default_uv_mode_probs);
        copy(is_inter, tab::default_is_inter_prob);
        copy(comp_mode, tab::default_comp_mode_prob);
        copy(comp_ref, tab::default_comp_ref_prob);
        copy(single_ref, tab::default_single_ref_prob);
        copy(inter_mode, tab::default_inter_mode_probs);
        copy(interp_filter, tab::default_interp_filter_probs);
        copy(mv_joint, tab::default_mv_joint_probs);
        copy(mv_sign, tab::default_mv_sign_prob);
        copy(mv_class, tab::default_mv_class_probs);
        copy(mv_class0_bit, tab::default_mv_class0_bit_prob);
        copy(mv_bits, tab::default_mv_bits_prob);
        copy(mv_class0_fr, tab::default_mv_class0_fr_probs);
        copy(mv_fr, tab::default_mv_fr_probs);
        copy(mv_class0_hp, tab::default_mv_class0_hp_prob);
        copy(mv_hp, tab::default_mv_hp_prob);
        copy(ts.tx, tab::default_tx_probs);
        copy(ts.skip, tab::default_skip_prob);
    }
};

// Section 8.3
struct Counts {
    uint32_t token[4][2][2][6][6][3];
    uint32_t more_coefs[4][2][2][6][6][2];
    uint32_t partition[16][4];
    uint32_t y_mode[4][10];
    uint32_t uv_mode[10][10];
    uint32_t is_inter[4][2];
    uint32_t comp_mode[5][2];
    uint32_t comp_ref[5][2];
    uint32_t single_ref[5][2][2];
    uint32_t inter_mode[7][4];
    uint32_t interp_filter[4][3];
    uint32_t tx[4][2][4];
    uint32_t skip[3][2];
    uint32_t mv_joint[4];
    uint32_t mv_sign[2][2];
    uint32_t mv_class[2][11];
    uint32_t mv_class0_bit[2][2];
    uint32_t mv_bits[2][10][2];
    uint32_t mv_class0_fr[2][2][4];
    uint32_t mv_fr[2][4];
    uint32_t mv_class0_hp[2][2];
    uint32_t mv_hp[2][2];
};

// Section 8.4.1
inline uint8_t merge_prob(uint8_t pre, uint32_t ct0, uint32_t ct1, uint32_t sat, uint32_t max_update) {
    const uint64_t den = static_cast<uint64_t>(ct0) + ct1;
    if (den == 0) return pre;
    const uint32_t prob = static_cast<uint32_t>(std::clamp<uint64_t>((ct0 * uint64_t(256) + (den >> 1)) / den, 1, 255));
    const uint32_t factor = max_update * static_cast<uint32_t>(std::min<uint64_t>(den, sat)) / sat;
    return static_cast<uint8_t>((pre * (256 - factor) + prob * factor + 128) >> 8);
}
inline uint32_t merge_probs(const int8_t* tree, int i, uint8_t* probs, const uint32_t* counts) {
    const int s = tree[i], r = tree[i + 1];
    const uint32_t left = s <= 0 ? counts[-s] : merge_probs(tree, s, probs, counts);
    const uint32_t right = r <= 0 ? counts[-r] : merge_probs(tree, r, probs, counts);
    probs[i >> 1] = merge_prob(probs[i >> 1], left, right, 20, 128);
    return left + right;
}
inline void adapt_prob(uint8_t& p, const uint32_t (&c)[2]) { p = merge_prob(p, c[0], c[1], 20, 128); }

struct Mv {
    int16_t row = 0, col = 0;
    bool operator==(const Mv& o) const { return row == o.row && col == o.col; }
    bool operator!=(const Mv& o) const { return !(*this == o); }
};

// What later blocks, the next frame and the loop filter need to know about 8x8 luma samples
struct ModeInfo {
    uint8_t size, tx_size, skip, segment;
    uint8_t y_mode, filter, level;
    uint8_t ref[2];
    uint8_t sub_modes[4];
    Mv mv[2][4];
};

struct Picture {
    uint32_t width = 0, height = 0;
    uint8_t ss_x = 0, ss_y = 0, bit_depth = 0;
    uint8_t color_space = 0;
    bool full_range = false;
    ptrdiff_t stride[3] = {}; // in samples
    size_t offset[3] = {};    // in samples
    std::vector<uint8_t> data;
    bool in_use = false;

    template<class Px> Px* plane(int p) { return reinterpret_cast<Px*>(data.data()) + offset[p]; }
    template<class Px> const Px* plane(int p) const { return reinterpret_cast<const Px*>(data.data()) + offset[p]; }
    uint32_t plane_width(int p) const { return p ? (width + ss_x) >> ss_x : width; }
    uint32_t plane_height(int p) const { return p ? (height + ss_y) >> ss_y : height; }

    // Whole superblocks, and room for vector accesses that start inside the picture
    void allocate(uint32_t w, uint32_t h) {
        width = w;
        height = h;
        const size_t aw = (static_cast<size_t>(w) + 63) & ~size_t(63), ah = (static_cast<size_t>(h) + 63) & ~size_t(63);
        size_t total = 0;
        for (int p = 0; p < 3; ++p) {
            stride[p] = static_cast<ptrdiff_t>((p ? aw >> ss_x : aw) + 32);
            offset[p] = total;
            total += static_cast<size_t>(stride[p]) * ((p ? ah >> ss_y : ah) + 8);
        }
        data.resize(total * (bit_depth > 8 ? 2 : 1));
    }
};

// Bool is BoolDecoder, or the stream generator of tests/host/vp9-test
template<class Bool> class BasicDecoder {
    friend Bool;

public:
    BasicDecoder() {
        for (int t = 0; t < 4; ++t)
            for (int k = 0; k < 3; ++k) build_scan(t, k);
        for (int p = 1; p < 256; ++p) {
            const int x = (p - 1) / 2;
            for (int i = 0; i < 8; ++i)
                pareto_[p][i] = (p & 1) ? tab::pareto_table[x][i]
                                        : static_cast<uint8_t>((tab::pareto_table[x][i] + tab::pareto_table[x + 1][i]) >> 1);
        }
        std::memset(pareto_[0], 1, 8);
        reset();
    }

    void reset() {
        lose_everything();
        last_width_ = last_height_ = 0;
    }

    // Annex B. Calls sink(const Picture&) for each shown frame; false if any frame was damaged.
    template<class Sink> bool decode_chunk(const uint8_t* data, size_t size, Sink&& sink) {
        if (size == 0) return false;
        const uint8_t last = data[size - 1];
        if ((last & 0xe0) == 0xc0) {
            const size_t bytes = ((last >> 3) & 3) + 1u, frames = (last & 7) + 1u, index = 2 + bytes * frames;
            if (size >= index && data[size - index] == last) {
                const uint8_t* p = data + size - index + 1;
                size_t left = size - index;
                bool ok = true;
                for (size_t i = 0; i < frames; ++i) {
                    size_t n = 0;
                    for (size_t b = 0; b < bytes; ++b) n |= static_cast<size_t>(*p++) << (8 * b);
                    if (n == 0) continue;
                    if (n > left) {
                        lose_everything();
                        return false;
                    }
                    ok &= decode_one(data, n, sink);
                    data += n;
                    left -= n;
                }
                return ok;
            }
        }
        return decode_one(data, size, sink);
    }

private:
    // ------------------------------------------------------------------------
    // Frame level
    // ------------------------------------------------------------------------
    template<class Sink> bool decode_one(const uint8_t* data, size_t size, Sink& sink) {
        shown_ = nullptr;
        const bool ok = decode_frame(data, size);
        if (ok && shown_) {
            output_ = shown_;
            sink(static_cast<const Picture&>(*shown_));
        }
        return ok;
    }

    // After damage nothing that a frame would have stored may be used until it is stored again
    void lose_everything() {
        for (auto& s : slots_) s = nullptr;
        for (bool& v : saved_valid_) v = false;
        prev_mvs_valid_ = prev_segments_valid_ = false;
    }

    bool decode_frame(const uint8_t* data, size_t size) {
        BitReader br(data, size);
        refresh_flags_ = 0;
        cur_ = nullptr;
        bool existing = false;
        if (!read_uncompressed_header(br, existing)) {
            lose_everything();
            return false;
        }
        if (existing) return true;

        const size_t start = br.byte_pos();
        const bool ok = start + header_size_ <= size && prepare_frame() &&
                        read_compressed_header(data + start, header_size_) &&
                        (bit_depth_ == 8 ? decode_tiles<uint8_t>(data + start + header_size_, size - start - header_size_)
                                         : decode_tiles<uint16_t>(data + start + header_size_, size - start - header_size_));
        if (ok) {
            if (lf_level_) {
                if (bit_depth_ == 8) loop_filter<uint8_t>();
                else loop_filter<uint16_t>();
            }
            refresh_probs();
        } else {
            if (refresh_context_) saved_valid_[context_idx_] = false;
            cur_ = nullptr;
        }
        // Sections 8.1 step 3 and 8.10
        if (seg_enabled_ && seg_update_map_) {
            std::swap(prev_segments_, cur_segments_);
            prev_segments_valid_ = ok;
        }
        std::swap(prev_mi_, mi_);
        prev_mvs_valid_ = ok;
        for (int i = 0; i < 8; ++i)
            if ((refresh_flags_ >> i) & 1) slots_[i] = cur_;
        if (ok && show_frame_) shown_ = cur_;
        return ok;
    }

    // Section 6.2
    bool read_uncompressed_header(BitReader& br, bool& existing) {
        if (br.read(2) != 2) return false;
        profile_ = static_cast<int>(br.read(1));
        profile_ |= static_cast<int>(br.read(1)) << 1;
        if (profile_ == 3 && br.read(1)) return false;
        if (br.read(1)) { // show_existing_frame
            Picture* p = slots_[br.read(3)];
            if (!p || br.overrun()) return false;
            shown_ = p;
            existing = true;
            return true;
        }
        last_key_frame_ = key_frame_;
        key_frame_ = br.read(1) == 0;
        show_frame_ = br.read(1) != 0;
        error_resilient_ = br.read(1) != 0;
        intra_only_ = false;
        uint32_t reset_context = 0;
        if (key_frame_) {
            if (!read_sync_code(br) || !read_color_config(br)) return false;
            refresh_flags_ = 0xff;
            intra_frame_ = true;
            if (!read_frame_size(br)) return false;
            read_render_size(br);
        } else {
            intra_only_ = !show_frame_ && br.read(1);
            intra_frame_ = intra_only_;
            reset_context = error_resilient_ ? 0 : br.read(2);
            if (intra_only_) {
                if (!read_sync_code(br)) return false;
                if (profile_ > 0) {
                    if (!read_color_config(br)) return false;
                } else {
                    color_space_ = 1;
                    full_range_ = false;
                    ss_x_ = ss_y_ = 1;
                    bit_depth_ = 8;
                }
                refresh_flags_ = br.read(8);
                if (!read_frame_size(br)) return false;
                read_render_size(br);
            } else {
                refresh_flags_ = br.read(8);
                for (int i = 0; i < 3; ++i) {
                    refs_[i].pic = slots_[br.read(3)];
                    sign_bias_[LAST_FRAME + i] = static_cast<uint8_t>(br.read(1));
                    if (!refs_[i].pic) return false;
                }
                if (!read_frame_size_with_refs(br)) return false;
                high_precision_mv_ = br.read(1) != 0;
                static constexpr uint8_t kLiteralToType[4] = {1, 0, 2, 3}; // smooth, regular, sharp, bilinear
                frame_filter_ = br.read(1) ? SWITCHABLE : kLiteralToType[br.read(2)];
            }
        }
        refresh_context_ = error_resilient_ ? false : br.read(1) != 0;
        parallel_mode_ = error_resilient_ ? true : br.read(1) != 0;
        context_idx_ = br.read(2);
        if (intra_frame_ || error_resilient_) {
            setup_past_independence();
            if (key_frame_ || error_resilient_ || reset_context == 3) {
                for (int i = 0; i < 4; ++i) save_probs(i);
            } else if (reset_context == 2) {
                save_probs(context_idx_);
            }
            context_idx_ = 0;
        }
        read_loop_filter_params(br);
        base_q_ = static_cast<int>(br.read(8));
        const auto delta_q = [&] { return br.read(1) ? br.read_signed(4) : 0; };
        delta_q_y_dc_ = delta_q();
        delta_q_uv_dc_ = delta_q();
        delta_q_uv_ac_ = delta_q();
        lossless_ = !base_q_ && !delta_q_y_dc_ && !delta_q_uv_dc_ && !delta_q_uv_ac_;
        read_segmentation_params(br);
        // Section 6.2.13
        const uint32_t sb_cols = (mi_cols_ + 7) >> 3;
        int min_log2 = 0, max_log2 = 1;
        while ((64u << min_log2) < sb_cols) ++min_log2;
        while ((sb_cols >> max_log2) >= 4) ++max_log2;
        --max_log2;
        tile_cols_log2_ = min_log2;
        while (tile_cols_log2_ < max_log2 && br.read(1)) ++tile_cols_log2_;
        tile_rows_log2_ = static_cast<int>(br.read(1));
        if (tile_rows_log2_) tile_rows_log2_ += static_cast<int>(br.read(1));
        header_size_ = br.read(16);
        return !br.overrun() && header_size_ > 0;
    }

    static bool read_sync_code(BitReader& br) { return br.read(24) == 0x498342; }

    bool read_color_config(BitReader& br) {
        bit_depth_ = profile_ >= 2 ? (br.read(1) ? 12 : 10) : 8;
        color_space_ = static_cast<uint8_t>(br.read(3));
        ss_x_ = ss_y_ = 1;
        if (color_space_ != CS_RGB) {
            full_range_ = br.read(1) != 0;
            if (profile_ & 1) {
                ss_x_ = static_cast<uint8_t>(br.read(1));
                ss_y_ = static_cast<uint8_t>(br.read(1));
                if (br.read(1) || (ss_x_ && ss_y_)) return false;
            }
        } else {
            full_range_ = true;
            if (!(profile_ & 1)) return false;
            ss_x_ = ss_y_ = 0;
            if (br.read(1)) return false;
        }
        return true;
    }

    bool read_frame_size(BitReader& br) {
        const uint32_t w = br.read(16) + 1, h = br.read(16) + 1;
        return compute_image_size(w, h);
    }
    static void read_render_size(BitReader& br) {
        if (br.read(1)) br.read(32);
    }

    bool read_frame_size_with_refs(BitReader& br) {
        bool found = false;
        for (int i = 0; i < 3 && !found; ++i) {
            found = br.read(1) != 0;
            if (found && !compute_image_size(refs_[i].pic->width, refs_[i].pic->height)) return false;
        }
        if (!found && !read_frame_size(br)) return false;
        read_render_size(br);
        // Sections 7.2.5 and 8.5.2.3
        bool usable = false;
        for (auto& r : refs_) {
            const Picture& p = *r.pic;
            if (p.bit_depth != bit_depth_ || p.ss_x != ss_x_ || p.ss_y != ss_y_) return false;
            r.usable = 2 * width_ >= p.width && 2 * height_ >= p.height && width_ <= 16 * p.width &&
                       height_ <= 16 * p.height;
            r.scale_x = static_cast<int>((p.width << 14) / width_);
            r.scale_y = static_cast<int>((p.height << 14) / height_);
            usable |= r.usable;
        }
        return usable;
    }

    // Section 7.2.6
    bool compute_image_size(uint32_t w, uint32_t h) {
        if (static_cast<uint64_t>(w) * h > kMaxPictureSamples) return false;
        width_ = w;
        height_ = h;
        mi_cols_ = (w + 7) >> 3;
        mi_rows_ = (h + 7) >> 3;
        const bool same = w == last_width_ && h == last_height_;
        const size_t n = static_cast<size_t>(mi_cols_) * mi_rows_;
        if (!same) {
            prev_segments_.assign(n, 0);
            prev_segments_valid_ = true;
        }
        prev_segments_.resize(n);
        use_prev_mvs_ = same && last_show_frame_ && !error_resilient_ && !intra_frame_;
        last_width_ = w;
        last_height_ = h;
        last_show_frame_ = show_frame_;
        return true;
    }

    void setup_past_independence() {
        std::memset(seg_feature_enabled_, 0, sizeof(seg_feature_enabled_));
        std::memset(seg_feature_data_, 0, sizeof(seg_feature_data_));
        seg_abs_ = false;
        std::fill(prev_segments_.begin(), prev_segments_.end(), uint8_t(0));
        prev_segments_valid_ = true;
        lf_ref_deltas_[INTRA_FRAME] = 1;
        lf_ref_deltas_[LAST_FRAME] = 0;
        lf_ref_deltas_[GOLDEN_FRAME] = -1;
        lf_ref_deltas_[ALTREF_FRAME] = -1;
        lf_mode_deltas_[0] = lf_mode_deltas_[1] = 0;
        std::memset(sign_bias_, 0, sizeof(sign_bias_));
        probs_.set_defaults();
    }

    void save_probs(uint32_t i) {
        saved_[i] = probs_;
        saved_valid_[i] = true;
    }

    void read_loop_filter_params(BitReader& br) {
        lf_level_ = static_cast<int>(br.read(6));
        lf_sharpness_ = static_cast<int>(br.read(3));
        lf_delta_enabled_ = br.read(1) != 0;
        if (lf_delta_enabled_ && br.read(1)) {
            for (int& d : lf_ref_deltas_) if (br.read(1)) d = br.read_signed(6);
            for (int& d : lf_mode_deltas_) if (br.read(1)) d = br.read_signed(6);
        }
    }

    // Section 6.2.11
    void read_segmentation_params(BitReader& br) {
        seg_enabled_ = br.read(1) != 0;
        seg_update_map_ = seg_temporal_ = false;
        if (!seg_enabled_) return;
        const auto prob = [&] { return br.read(1) ? static_cast<uint8_t>(br.read(8)) : uint8_t(255); };
        seg_update_map_ = br.read(1) != 0;
        if (seg_update_map_) {
            for (uint8_t& p : seg_tree_probs_) p = prob();
            seg_temporal_ = br.read(1) != 0;
            for (uint8_t& p : seg_pred_probs_) p = seg_temporal_ ? prob() : uint8_t(255);
        }
        if (br.read(1)) { // segmentation_update_data
            static constexpr uint8_t kBits[4] = {8, 6, 2, 0};
            seg_abs_ = br.read(1) != 0;
            for (int i = 0; i < 8; ++i)
                for (int j = 0; j < 4; ++j) {
                    int v = 0;
                    seg_feature_enabled_[i][j] = br.read(1) != 0;
                    if (seg_feature_enabled_[i][j]) {
                        v = static_cast<int>(br.read(kBits[j]));
                        if (j < SEG_LVL_REF_FRAME && br.read(1)) v = -v;
                    }
                    seg_feature_data_[i][j] = static_cast<int16_t>(v);
                }
        }
    }
    bool seg_feature(int segment, int feature) const {
        return seg_enabled_ && seg_feature_enabled_[segment][feature];
    }

    bool prepare_frame() {
        if (!saved_valid_[context_idx_]) return false;
        if (use_prev_mvs_ && !prev_mvs_valid_) return false;
        const size_t n = static_cast<size_t>(mi_cols_) * mi_rows_;
        if (seg_enabled_ && !prev_segments_valid_ && !intra_frame_) return false;
        mi_.resize(n);
        cur_segments_.resize(n);
        const size_t cols8 = (static_cast<size_t>(mi_cols_) + 7) & ~size_t(7);
        for (auto& a : above_nonzero_) a.resize(cols8 * 2);
        above_partition_.resize(cols8);
        above_seg_pred_.resize(cols8);

        cur_ = free_picture();
        cur_->ss_x = ss_x_;
        cur_->ss_y = ss_y_;
        cur_->bit_depth = static_cast<uint8_t>(bit_depth_);
        cur_->color_space = color_space_;
        cur_->full_range = full_range_;
        cur_->allocate(width_, height_);

        // Section 8.6.1
        const int b = (bit_depth_ - 8) >> 1;
        const auto dc = [&](int q) { return tab::dc_qlookup[b][std::clamp(q, 0, 255)]; };
        const auto ac = [&](int q) { return tab::ac_qlookup[b][std::clamp(q, 0, 255)]; };
        for (int s = 0; s < 8; ++s) {
            int q = base_q_;
            if (seg_feature(s, SEG_LVL_ALT_Q))
                q = std::clamp(seg_feature_data_[s][SEG_LVL_ALT_Q] + (seg_abs_ ? 0 : base_q_), 0, 255);
            quant_[s][0][0] = dc(q + delta_q_y_dc_);
            quant_[s][0][1] = ac(q);
            quant_[s][1][0] = dc(q + delta_q_uv_dc_);
            quant_[s][1][1] = ac(q + delta_q_uv_ac_);
        }
        setup_filter_levels();
        return true;
    }

    // A picture that neither a slot nor the caller refers to; at most 10 exist
    Picture* free_picture() {
        for (auto& p : pool_) p->in_use = false;
        for (Picture* s : slots_) if (s) s->in_use = true;
        if (output_) output_->in_use = true;
        for (auto& p : pool_) if (!p->in_use) return p.get();
        pool_.push_back(std::make_unique<Picture>());
        return pool_.back().get();
    }

    // Section 8.8.1
    void setup_filter_levels() {
        const int shift = lf_level_ >> 5;
        for (int s = 0; s < 8; ++s) {
            int level = lf_level_;
            if (seg_feature(s, SEG_LVL_ALT_L))
                level = std::clamp(seg_feature_data_[s][SEG_LVL_ALT_L] + (seg_abs_ ? 0 : lf_level_), 0, 63);
            for (int ref = 0; ref < 4; ++ref)
                for (int mode = 0; mode < 2; ++mode) {
                    int v = level;
                    if (lf_delta_enabled_) {
                        v += lf_ref_deltas_[ref] * (1 << shift);
                        if (ref != INTRA_FRAME) v += lf_mode_deltas_[mode] * (1 << shift);
                        v = std::clamp(v, 0, 63);
                    }
                    filter_level_[s][ref][mode] = static_cast<uint8_t>(v);
                }
        }
    }

    // ------------------------------------------------------------------------
    // Compressed header, section 6.3
    // ------------------------------------------------------------------------
    static void diff_update(Bool& bd, uint8_t& prob) {
        if (!bd.read(252)) return;
        int d;
        if (!bd.read(128)) d = bd.literal(4);
        else if (!bd.read(128)) d = bd.literal(4) + 16;
        else if (!bd.read(128)) d = bd.literal(5) + 32;
        else {
            d = bd.literal(7);
            d = d < 65 ? d + 64 : (d << 1) - 1 + bd.read(128);
        }
        const int v = tab::inv_map_table[std::min(d, 254)], m = prob - 1;
        prob = static_cast<uint8_t>((m << 1) <= 255 ? 1 + inv_recenter_nonneg(v, m)
                                                    : 255 - inv_recenter_nonneg(v, 254 - m));
    }
    template<size_t N> static void diff_update(Bool& bd, uint8_t (&p)[N]) { for (uint8_t& v : p) diff_update(bd, v); }
    template<size_t M, size_t N> static void diff_update(Bool& bd, uint8_t (&p)[M][N]) {
        for (auto& r : p) diff_update(bd, r);
    }
    static void update_mv(Bool& bd, uint8_t& prob) {
        if (bd.read(252)) prob = static_cast<uint8_t>((bd.literal(7) << 1) | 1);
    }
    template<size_t N> static void update_mv(Bool& bd, uint8_t (&p)[N]) { for (uint8_t& v : p) update_mv(bd, v); }

    bool read_compressed_header(const uint8_t* data, size_t size) {
        probs_ = saved_[context_idx_];
        std::memset(&counts_, 0, sizeof(counts_));
        Bool bd;
        if (!bd.init(data, size)) return false;
        tx_mode_ = ONLY_4X4;
        if (!lossless_) {
            tx_mode_ = bd.literal(2);
            if (tx_mode_ == ALLOW_32X32) tx_mode_ += bd.literal(1);
        }
        if (tx_mode_ == TX_MODE_SELECT)
            for (int t = TX_8X8; t <= TX_32X32; ++t)
                for (int i = 0; i < 2; ++i)
                    for (int j = 0; j < t; ++j) diff_update(bd, probs_.ts.tx[t][i][j]);
        for (int t = 0; t <= tab::tx_mode_to_biggest_tx_size[tx_mode_]; ++t)
            if (bd.literal(1))
                for (int i = 0; i < 2; ++i)
                    for (int j = 0; j < 2; ++j)
                        for (int k = 0; k < 6; ++k)
                            for (int l = 0; l < (k == 0 ? 3 : 6); ++l) diff_update(bd, probs_.coef[t][i][j][k][l]);
        diff_update(bd, probs_.ts.skip);
        if (!intra_frame_) {
            diff_update(bd, probs_.inter_mode);
            if (frame_filter_ == SWITCHABLE) diff_update(bd, probs_.interp_filter);
            diff_update(bd, probs_.is_inter);
            read_reference_mode(bd);
            diff_update(bd, probs_.y_mode);
            diff_update(bd, probs_.partition);
            update_mv(bd, probs_.mv_joint);
            for (int i = 0; i < 2; ++i) {
                update_mv(bd, probs_.mv_sign[i]);
                update_mv(bd, probs_.mv_class[i]);
                update_mv(bd, probs_.mv_class0_bit[i]);
                update_mv(bd, probs_.mv_bits[i]);
            }
            for (int i = 0; i < 2; ++i) {
                for (auto& p : probs_.mv_class0_fr[i]) update_mv(bd, p);
                update_mv(bd, probs_.mv_fr[i]);
            }
            if (high_precision_mv_)
                for (int i = 0; i < 2; ++i) {
                    update_mv(bd, probs_.mv_class0_hp[i]);
                    update_mv(bd, probs_.mv_hp[i]);
                }
        }
        return !bd.overrun();
    }

    void read_reference_mode(Bool& bd) {
        reference_mode_ = SINGLE_REFERENCE;
        const uint8_t* sb = sign_bias_;
        if (sb[GOLDEN_FRAME] != sb[LAST_FRAME] || sb[ALTREF_FRAME] != sb[LAST_FRAME]) {
            if (bd.literal(1)) reference_mode_ = bd.literal(1) ? REFERENCE_MODE_SELECT : COMPOUND_REFERENCE;
            // Section 6.3.18
            if (sb[LAST_FRAME] == sb[GOLDEN_FRAME]) {
                comp_fixed_ = ALTREF_FRAME;
                comp_var_[0] = LAST_FRAME;
                comp_var_[1] = GOLDEN_FRAME;
            } else if (sb[LAST_FRAME] == sb[ALTREF_FRAME]) {
                comp_fixed_ = GOLDEN_FRAME;
                comp_var_[0] = LAST_FRAME;
                comp_var_[1] = ALTREF_FRAME;
            } else {
                comp_fixed_ = LAST_FRAME;
                comp_var_[0] = GOLDEN_FRAME;
                comp_var_[1] = ALTREF_FRAME;
            }
        }
        if (reference_mode_ == REFERENCE_MODE_SELECT) diff_update(bd, probs_.comp_mode);
        if (reference_mode_ != COMPOUND_REFERENCE) diff_update(bd, probs_.single_ref);
        if (reference_mode_ != SINGLE_REFERENCE) diff_update(bd, probs_.comp_ref);
    }

    // Sections 6.1.2 and 8.4
    void refresh_probs() {
        if (!error_resilient_ && !parallel_mode_) {
            const Probs::TxSkip ts = probs_.ts;
            probs_ = saved_[context_idx_];
            const uint32_t update = !intra_frame_ && last_key_frame_ ? 128 : 112;
            for (int t = 0; t < 4; ++t)
                for (int i = 0; i < 2; ++i)
                    for (int j = 0; j < 2; ++j)
                        for (int k = 0; k < 6; ++k)
                            for (int l = 0; l < (k == 0 ? 3 : 6); ++l) {
                                uint8_t* p = probs_.coef[t][i][j][k][l];
                                const uint32_t* c = counts_.token[t][i][j][k][l];
                                const uint32_t* m = counts_.more_coefs[t][i][j][k][l];
                                p[0] = merge_prob(p[0], m[0], m[1], 24, update);
                                p[1] = merge_prob(p[1], c[0], c[1] + c[2], 24, update);
                                p[2] = merge_prob(p[2], c[1], c[2], 24, update);
                            }
            if (intra_frame_) probs_.ts = ts;
            else adapt_noncoef_probs();
        }
        if (refresh_context_) save_probs(context_idx_);
    }

    // Section 8.4.4
    void adapt_noncoef_probs() {
        Probs& p = probs_;
        const Counts& c = counts_;
        const auto tree = [](const int8_t* t, uint8_t* pr, const uint32_t* ct) { merge_probs(t, 0, pr, ct); };
        for (int i = 0; i < 4; ++i) adapt_prob(p.is_inter[i], c.is_inter[i]);
        for (int i = 0; i < 5; ++i) {
            adapt_prob(p.comp_mode[i], c.comp_mode[i]);
            adapt_prob(p.comp_ref[i], c.comp_ref[i]);
            adapt_prob(p.single_ref[i][0], c.single_ref[i][0]);
            adapt_prob(p.single_ref[i][1], c.single_ref[i][1]);
        }
        for (int i = 0; i < 7; ++i) tree(tab::inter_mode_tree, p.inter_mode[i], c.inter_mode[i]);
        for (int i = 0; i < 4; ++i) tree(tab::intra_mode_tree, p.y_mode[i], c.y_mode[i]);
        for (int i = 0; i < 10; ++i) tree(tab::intra_mode_tree, p.uv_mode[i], c.uv_mode[i]);
        for (int i = 0; i < 16; ++i) tree(tab::partition_tree, p.partition[i], c.partition[i]);
        for (int i = 0; i < 3; ++i) adapt_prob(p.ts.skip[i], c.skip[i]);
        if (frame_filter_ == SWITCHABLE)
            for (int i = 0; i < 4; ++i) tree(tab::interp_filter_tree, p.interp_filter[i], c.interp_filter[i]);
        if (tx_mode_ == TX_MODE_SELECT)
            for (int i = 0; i < 2; ++i) {
                tree(tab::tx_size_8_tree, p.ts.tx[TX_8X8][i], c.tx[TX_8X8][i]);
                tree(tab::tx_size_16_tree, p.ts.tx[TX_16X16][i], c.tx[TX_16X16][i]);
                tree(tab::tx_size_32_tree, p.ts.tx[TX_32X32][i], c.tx[TX_32X32][i]);
            }
        tree(tab::mv_joint_tree, p.mv_joint, c.mv_joint);
        for (int i = 0; i < 2; ++i) {
            adapt_prob(p.mv_sign[i], c.mv_sign[i]);
            tree(tab::mv_class_tree, p.mv_class[i], c.mv_class[i]);
            adapt_prob(p.mv_class0_bit[i], c.mv_class0_bit[i]);
            for (int j = 0; j < 10; ++j) adapt_prob(p.mv_bits[i][j], c.mv_bits[i][j]);
            for (int j = 0; j < 2; ++j) tree(tab::mv_fr_tree, p.mv_class0_fr[i][j], c.mv_class0_fr[i][j]);
            tree(tab::mv_fr_tree, p.mv_fr[i], c.mv_fr[i]);
            if (high_precision_mv_) {
                adapt_prob(p.mv_class0_hp[i], c.mv_class0_hp[i]);
                adapt_prob(p.mv_hp[i], c.mv_hp[i]);
            }
        }
    }

    // ------------------------------------------------------------------------
    // Tiles and blocks, section 6.4
    // ------------------------------------------------------------------------
    template<class Px> bool decode_tiles(const uint8_t* data, size_t size) {
        const uint32_t rows = 1u << tile_rows_log2_, cols = 1u << tile_cols_log2_;
        const auto offset = [](uint32_t n, uint32_t mis, int log2) {
            return std::min(((n * ((mis + 7) >> 3)) >> log2) << 3, mis);
        };
        clear_above_context();
        for (uint32_t r = 0; r < rows; ++r)
            for (uint32_t c = 0; c < cols; ++c) {
                size_t tile_size = size;
                if (r + 1 < rows || c + 1 < cols) {
                    if (size < 4) return false;
                    tile_size = abi::rd_be32(data);
                    data += 4;
                    size -= 4;
                    if (tile_size > size) return false;
                }
                if (!bd_.init(data, tile_size)) return false;
                data += tile_size;
                size -= tile_size;
                tile_col_start_ = static_cast<int>(offset(c, mi_cols_, tile_cols_log2_));
                tile_col_end_ = static_cast<int>(offset(c + 1, mi_cols_, tile_cols_log2_));
                const int row_end = static_cast<int>(offset(r + 1, mi_rows_, tile_rows_log2_));
                for (int y = static_cast<int>(offset(r, mi_rows_, tile_rows_log2_)); y < row_end; y += 8) {
                    std::memset(left_nonzero_, 0, sizeof(left_nonzero_));
                    std::memset(left_partition_, 0, sizeof(left_partition_));
                    std::memset(left_seg_pred_, 0, sizeof(left_seg_pred_));
                    for (int x = tile_col_start_; x < tile_col_end_; x += 8)
                        if (!decode_partition<Px>(y, x, BLOCK_64X64) || bd_.overrun()) return false;
                }
            }
        return true;
    }

    void clear_above_context() {
        for (auto& a : above_nonzero_) std::fill(a.begin(), a.end(), uint8_t(0));
        std::fill(above_partition_.begin(), above_partition_.end(), uint8_t(0));
        std::fill(above_seg_pred_.begin(), above_seg_pred_.end(), uint8_t(0));
    }

    // At most 4 levels deep: 64x64 to 8x8
    template<class Px> bool decode_partition(int r, int c, int bsize) {
        if (r >= static_cast<int>(mi_rows_) || c >= static_cast<int>(mi_cols_)) return true;
        const int num8x8 = tab::num_8x8_blocks_wide_lookup[bsize], half = num8x8 >> 1;
        const bool has_rows = r + half < static_cast<int>(mi_rows_), has_cols = c + half < static_cast<int>(mi_cols_);

        const int bsl = tab::mi_width_log2_lookup[bsize];
        uint8_t above = 0, left = 0;
        for (int i = 0; i < num8x8; ++i) {
            above |= above_partition_[static_cast<size_t>(c + i)];
            left |= left_partition_[(r + i) & 7];
        }
        const int bit = 1 << (3 - bsl);
        const int ctx = bsl * 4 + ((left & bit) ? 2 : 0) + ((above & bit) ? 1 : 0);
        const uint8_t* probs = intra_frame_ ? tab::kf_partition_probs[ctx] : probs_.partition[ctx];
        int partition = 3; // PARTITION_SPLIT
        if (has_rows && has_cols) partition = bd_.tree(tab::partition_tree, probs);
        else if (has_cols) partition = bd_.read(probs[1]) ? 3 : 1;
        else if (has_rows) partition = bd_.read(probs[2]) ? 3 : 2;
        ++counts_.partition[ctx][partition];

        const int subsize = tab::subsize_lookup[partition][bsize];
        // Section 7.4.3
        if (subsize >= BLOCK_8X8 && tab::ss_size_lookup[subsize][ss_x_][ss_y_] >= BLOCK_SIZES) return false;
        bool ok = true;
        if (subsize < BLOCK_8X8 || partition == 0) {
            ok = decode_block<Px>(r, c, subsize);
        } else if (partition == 1) {
            ok = decode_block<Px>(r, c, subsize) && (!has_rows || decode_block<Px>(r + half, c, subsize));
        } else if (partition == 2) {
            ok = decode_block<Px>(r, c, subsize) && (!has_cols || decode_block<Px>(r, c + half, subsize));
        } else {
            ok = decode_partition<Px>(r, c, subsize) && decode_partition<Px>(r, c + half, subsize) &&
                 decode_partition<Px>(r + half, c, subsize) && decode_partition<Px>(r + half, c + half, subsize);
        }
        if (bsize == BLOCK_8X8 || partition != 3)
            for (int i = 0; i < num8x8; ++i) {
                above_partition_[static_cast<size_t>(c + i)] = static_cast<uint8_t>(15 >> tab::b_width_log2_lookup[subsize]);
                left_partition_[(r + i) & 7] = static_cast<uint8_t>(15 >> tab::b_height_log2_lookup[subsize]);
            }
        return ok;
    }

    ModeInfo& mode_info(int r, int c) { return mi_[static_cast<size_t>(r) * mi_cols_ + static_cast<size_t>(c)]; }

    template<class Px> bool decode_block(int r, int c, int size) {
        mi_row_ = r;
        mi_col_ = c;
        mi_size_ = size;
        bw8_ = tab::num_8x8_blocks_wide_lookup[size];
        bh8_ = tab::num_8x8_blocks_high_lookup[size];
        const int xmis = std::min(static_cast<int>(mi_cols_) - c, bw8_), ymis = std::min(static_cast<int>(mi_rows_) - r, bh8_);
        above_ = r > 0 ? &mode_info(r - 1, c) : nullptr;
        left_ = c > tile_col_start_ ? &mode_info(r, c - 1) : nullptr;

        b_ = ModeInfo{};
        b_.size = static_cast<uint8_t>(size);
        if (!(intra_frame_ ? intra_frame_mode_info() : inter_frame_mode_info(xmis, ymis))) return false;
        const bool inter = b_.ref[0] > INTRA_FRAME;
        const int mode_type = b_.y_mode == NEARESTMV || b_.y_mode == NEARMV || b_.y_mode == NEWMV;
        b_.level = filter_level_[b_.segment][b_.ref[0]][mode_type];

        if (inter && !predict_inter<Px>(std::max<int>(size, BLOCK_8X8))) return false;
        const bool any = residual<Px>();
        if (inter && size >= BLOCK_8X8 && !any) b_.skip = 1;
        for (int y = 0; y < ymis; ++y) {
            std::fill_n(&mode_info(r + y, c), xmis, b_);
            std::memset(&cur_segments_[static_cast<size_t>(r + y) * mi_cols_ + static_cast<size_t>(c)], b_.segment,
                        static_cast<size_t>(xmis));
        }
        return true;
    }

    // Section 6.4.6
    bool intra_frame_mode_info() {
        if (seg_enabled_ && seg_update_map_) b_.segment = static_cast<uint8_t>(bd_.tree(tab::segment_tree, seg_tree_probs_));
        read_skip();
        read_tx_size(true);
        const int w = tab::num_4x4_blocks_wide_lookup[mi_size_], h = tab::num_4x4_blocks_high_lookup[mi_size_];
        const auto mode = [&](int above, int left) {
            return static_cast<uint8_t>(bd_.tree(tab::intra_mode_tree, tab::kf_y_mode_probs[above][left]));
        };
        uint8_t* sub = b_.sub_modes;
        if (mi_size_ >= BLOCK_8X8) {
            b_.y_mode = mode(above_ ? above_->sub_modes[2] : +DC_PRED, left_ ? left_->sub_modes[1] : +DC_PRED);
            std::memset(sub, b_.y_mode, 4);
        } else {
            for (int y = 0; y < 2; y += h)
                for (int x = 0; x < 2; x += w) {
                    const int a = y ? sub[x] : above_ ? above_->sub_modes[2 + x] : +DC_PRED;
                    const int l = x ? sub[y * 2] : left_ ? left_->sub_modes[1 + y * 2] : +DC_PRED;
                    set_sub_mode(y, x, h, w, mode(a, l));
                }
            b_.y_mode = sub[3];
        }
        uv_mode_ = bd_.tree(tab::intra_mode_tree, tab::kf_uv_mode_probs[b_.y_mode]);
        return true;
    }
    void set_sub_mode(int y, int x, int h, int w, uint8_t mode) {
        for (int y2 = 0; y2 < h; ++y2)
            for (int x2 = 0; x2 < w; ++x2) b_.sub_modes[(y + y2) * 2 + x + x2] = mode;
    }

    void read_skip() {
        if (seg_feature(b_.segment, SEG_LVL_SKIP)) {
            b_.skip = 1;
            return;
        }
        const int ctx = (above_ ? above_->skip : 0) + (left_ ? left_->skip : 0);
        b_.skip = static_cast<uint8_t>(bd_.read(probs_.ts.skip[ctx]));
        ++counts_.skip[ctx][b_.skip];
    }

    void read_tx_size(bool allow_select) {
        const int max = tab::max_txsize_lookup[mi_size_];
        if (!allow_select || tx_mode_ != TX_MODE_SELECT || mi_size_ < BLOCK_8X8) {
            b_.tx_size = static_cast<uint8_t>(std::min<int>(max, tab::tx_mode_to_biggest_tx_size[tx_mode_]));
            return;
        }
        int above = above_ && !above_->skip ? above_->tx_size : max;
        int left = left_ && !left_->skip ? left_->tx_size : max;
        if (!left_) left = above;
        if (!above_) above = left;
        const int ctx = above + left > max;
        static constexpr const int8_t* kTrees[4] = {nullptr, tab::tx_size_8_tree, tab::tx_size_16_tree, tab::tx_size_32_tree};
        b_.tx_size = static_cast<uint8_t>(bd_.tree(kTrees[max], probs_.ts.tx[max][ctx]));
        ++counts_.tx[max][ctx][b_.tx_size];
    }

    // Section 6.4.11
    bool inter_frame_mode_info(int xmis, int ymis) {
        left_ref_[0] = left_ ? left_->ref[0] : 0;
        left_ref_[1] = left_ ? left_->ref[1] : 0;
        above_ref_[0] = above_ ? above_->ref[0] : 0;
        above_ref_[1] = above_ ? above_->ref[1] : 0;
        inter_segment_id(xmis, ymis);
        read_skip();
        bool inter;
        if (seg_feature(b_.segment, SEG_LVL_REF_FRAME)) {
            inter = seg_feature_data_[b_.segment][SEG_LVL_REF_FRAME] != INTRA_FRAME;
        } else {
            const bool ai = above_ref_[0] == 0, li = left_ref_[0] == 0;
            int ctx = 0;
            if (above_ && left_) ctx = ai && li ? 3 : (ai || li);
            else if (above_ || left_) ctx = 2 * (above_ ? ai : li);
            inter = bd_.read(probs_.is_inter[ctx]);
            ++counts_.is_inter[ctx][inter];
        }
        read_tx_size(!b_.skip || !inter);
        if (inter) return inter_block_mode_info();

        // Section 6.4.15
        const auto mode = [&](int ctx) {
            const int m = bd_.tree(tab::intra_mode_tree, probs_.y_mode[ctx]);
            ++counts_.y_mode[ctx][m];
            return static_cast<uint8_t>(m);
        };
        if (mi_size_ >= BLOCK_8X8) {
            b_.y_mode = mode(tab::size_group_lookup[mi_size_]);
            std::memset(b_.sub_modes, b_.y_mode, 4);
        } else {
            const int w = tab::num_4x4_blocks_wide_lookup[mi_size_], h = tab::num_4x4_blocks_high_lookup[mi_size_];
            for (int y = 0; y < 2; y += h)
                for (int x = 0; x < 2; x += w) set_sub_mode(y, x, h, w, mode(0));
            b_.y_mode = b_.sub_modes[3];
        }
        uv_mode_ = bd_.tree(tab::intra_mode_tree, probs_.uv_mode[b_.y_mode]);
        ++counts_.uv_mode[b_.y_mode][uv_mode_];
        return true;
    }

    // Section 6.4.12
    void inter_segment_id(int xmis, int ymis) {
        if (!seg_enabled_) return;
        int predicted = 7;
        for (int y = 0; y < ymis; ++y) {
            const uint8_t* p = &prev_segments_[static_cast<size_t>(mi_row_ + y) * mi_cols_ + static_cast<size_t>(mi_col_)];
            for (int x = 0; x < xmis; ++x) predicted = std::min<int>(predicted, p[x]);
        }
        b_.segment = static_cast<uint8_t>(predicted);
        if (!seg_update_map_) return;
        if (seg_temporal_) {
            const int ctx = left_seg_pred_[mi_row_ & 7] + above_seg_pred_[static_cast<size_t>(mi_col_)];
            const int flag = bd_.read(seg_pred_probs_[ctx]);
            if (!flag) b_.segment = static_cast<uint8_t>(bd_.tree(tab::segment_tree, seg_tree_probs_));
            std::memset(&above_seg_pred_[static_cast<size_t>(mi_col_)], flag, static_cast<size_t>(bw8_));
            std::memset(&left_seg_pred_[mi_row_ & 7], flag, static_cast<size_t>(bh8_));
        } else {
            b_.segment = static_cast<uint8_t>(bd_.tree(tab::segment_tree, seg_tree_probs_));
        }
    }

    // Section 6.4.16
    bool inter_block_mode_info() {
        read_ref_frames();
        compound_ = b_.ref[1] > INTRA_FRAME;
        for (int j = 0; j < 1 + compound_; ++j) {
            find_mv_refs(b_.ref[j], -1);
            find_best_ref_mvs(j);
        }
        const auto inter_mode = [&] {
            const int ctx = mode_context_[b_.ref[0]];
            const int m = bd_.tree(tab::inter_mode_tree, probs_.inter_mode[ctx]);
            ++counts_.inter_mode[ctx][m];
            return static_cast<uint8_t>(NEARESTMV + m);
        };
        if (seg_feature(b_.segment, SEG_LVL_SKIP)) {
            b_.y_mode = ZEROMV;
            if (mi_size_ < BLOCK_8X8) return false; // section 7.4.11
        } else if (mi_size_ >= BLOCK_8X8) {
            b_.y_mode = inter_mode();
        }
        b_.filter = static_cast<uint8_t>(frame_filter_);
        if (frame_filter_ == SWITCHABLE) {
            const int l = left_ref_[0] > INTRA_FRAME ? left_->filter : 3, a = above_ref_[0] > INTRA_FRAME ? above_->filter : 3;
            const int ctx = l == a ? l : l == 3 ? a : a == 3 ? l : 3;
            b_.filter = static_cast<uint8_t>(bd_.tree(tab::interp_filter_tree, probs_.interp_filter[ctx]));
            ++counts_.interp_filter[ctx][b_.filter];
        }
        Mv mv[2];
        if (mi_size_ >= BLOCK_8X8) {
            if (!assign_mv(mv)) return false;
            for (int l = 0; l < 1 + compound_; ++l) std::fill_n(b_.mv[l], 4, mv[l]);
            return true;
        }
        const int w = tab::num_4x4_blocks_wide_lookup[mi_size_], h = tab::num_4x4_blocks_high_lookup[mi_size_];
        for (int y = 0; y < 2; y += h)
            for (int x = 0; x < 2; x += w) {
                b_.y_mode = inter_mode();
                if (b_.y_mode == NEARESTMV || b_.y_mode == NEARMV)
                    for (int j = 0; j < 1 + compound_; ++j) append_sub8x8_mvs(y * 2 + x, j);
                if (!assign_mv(mv)) return false;
                for (int y2 = 0; y2 < h; ++y2)
                    for (int x2 = 0; x2 < w; ++x2)
                        for (int l = 0; l < 1 + compound_; ++l) b_.mv[l][(y + y2) * 2 + x + x2] = mv[l];
            }
        return true;
    }

    // Section 6.4.17
    void read_ref_frames() {
        if (seg_feature(b_.segment, SEG_LVL_REF_FRAME)) {
            b_.ref[0] = static_cast<uint8_t>(seg_feature_data_[b_.segment][SEG_LVL_REF_FRAME]);
            return;
        }
        int comp = reference_mode_;
        if (reference_mode_ == REFERENCE_MODE_SELECT) {
            const int ctx = comp_mode_context();
            comp = bd_.read(probs_.comp_mode[ctx]);
            ++counts_.comp_mode[ctx][comp];
        }
        if (comp == COMPOUND_REFERENCE) {
            const int idx = sign_bias_[comp_fixed_], ctx = comp_ref_context();
            const int var = bd_.read(probs_.comp_ref[ctx]);
            ++counts_.comp_ref[ctx][var];
            b_.ref[idx] = static_cast<uint8_t>(comp_fixed_);
            b_.ref[!idx] = static_cast<uint8_t>(comp_var_[var]);
            return;
        }
        int ctx = single_ref_p1_context();
        const int p1 = bd_.read(probs_.single_ref[ctx][0]);
        ++counts_.single_ref[ctx][0][p1];
        b_.ref[0] = LAST_FRAME;
        if (p1) {
            ctx = single_ref_p2_context();
            const int p2 = bd_.read(probs_.single_ref[ctx][1]);
            ++counts_.single_ref[ctx][1][p2];
            b_.ref[0] = p2 ? ALTREF_FRAME : GOLDEN_FRAME;
        }
    }

    // The contexts of section 9.3.2
    int comp_mode_context() const {
        const uint8_t *a = above_ref_, *l = left_ref_;
        const int fix = comp_fixed_;
        const bool as = !a[1], ls = !l[1];
        if (above_ && left_) {
            if (as && ls) return (a[0] == fix) ^ (l[0] == fix);
            if (as) return 2 + (a[0] == fix || !a[0]);
            if (ls) return 2 + (l[0] == fix || !l[0]);
            return 4;
        }
        if (above_) return as ? a[0] == fix : 3;
        if (left_) return ls ? l[0] == fix : 3;
        return 1;
    }

    int comp_ref_context() const {
        const uint8_t *a = above_ref_, *l = left_ref_;
        const int fix = comp_fixed_, var = !sign_bias_[comp_fixed_], v0 = comp_var_[0], v1 = comp_var_[1];
        const bool as = !a[1], ls = !l[1], ai = !a[0], li = !l[0];
        const auto one = [&](const uint8_t* n, bool single) { return n[single ? 0 : var]; };
        if (above_ && left_) {
            if (ai && li) return 2;
            if (li) return 1 + 2 * (one(a, as) != v1);
            if (ai) return 1 + 2 * (one(l, ls) != v1);
            const int vrfa = one(a, as), vrfl = one(l, ls);
            if (vrfa == vrfl && v1 == vrfa) return 0;
            if (ls && as) {
                if ((vrfa == fix && vrfl == v0) || (vrfl == fix && vrfa == v0)) return 4;
                return vrfa == vrfl ? 3 : 1;
            }
            if (ls || as) {
                const int vrfc = ls ? vrfa : vrfl, rfs = as ? vrfa : vrfl;
                if (vrfc == v1 && rfs != v1) return 1;
                if (rfs == v1 && vrfc != v1) return 2;
                return 4;
            }
            return vrfa == vrfl ? 4 : 2;
        }
        if (!above_ && !left_) return 2;
        const uint8_t* n = above_ ? a : l;
        const bool single = above_ ? as : ls;
        if (!n[0]) return 2;
        return (single ? 3 : 4) * (one(n, single) != v1);
    }

    int single_ref_p1_context() const {
        const uint8_t *a = above_ref_, *l = left_ref_;
        const bool as = !a[1], ls = !l[1], ai = !a[0], li = !l[0];
        const auto has_last = [](const uint8_t* n) { return n[0] == LAST_FRAME || n[1] == LAST_FRAME; };
        const auto one = [&](const uint8_t* n, bool single) { return single ? 4 * (n[0] == LAST_FRAME) : 1 + has_last(n); };
        if (above_ && left_) {
            if (ai && li) return 2;
            if (li) return one(a, as);
            if (ai) return one(l, ls);
            if (as && ls) return 2 * (a[0] == LAST_FRAME) + 2 * (l[0] == LAST_FRAME);
            if (!as && !ls) return 1 + (has_last(a) || has_last(l));
            const int rfs = as ? a[0] : l[0];
            const bool crf = has_last(as ? l : a);
            return rfs == LAST_FRAME ? 3 + crf : crf;
        }
        if (above_) return ai ? 2 : one(a, as);
        if (left_) return li ? 2 : one(l, ls);
        return 2;
    }

    int single_ref_p2_context() const {
        const uint8_t *a = above_ref_, *l = left_ref_;
        const bool as = !a[1], ls = !l[1], ai = !a[0], li = !l[0];
        const auto has_golden = [](const uint8_t* n) { return n[0] == GOLDEN_FRAME || n[1] == GOLDEN_FRAME; };
        const auto one = [&](const uint8_t* n, bool single) {
            if (single) return n[0] == LAST_FRAME ? 3 : 4 * (n[0] == GOLDEN_FRAME);
            return 1 + 2 * has_golden(n);
        };
        if (above_ && left_) {
            if (ai && li) return 2;
            if (li) return one(a, as);
            if (ai) return one(l, ls);
            if (as && ls) {
                if (a[0] == LAST_FRAME && l[0] == LAST_FRAME) return 3;
                if (a[0] == LAST_FRAME) return 4 * (l[0] == GOLDEN_FRAME);
                if (l[0] == LAST_FRAME) return 4 * (a[0] == GOLDEN_FRAME);
                return 2 * (a[0] == GOLDEN_FRAME) + 2 * (l[0] == GOLDEN_FRAME);
            }
            if (!as && !ls) return a[0] == l[0] && a[1] == l[1] ? 3 * has_golden(a) : 2;
            const int rfs = as ? a[0] : l[0];
            const bool crf = has_golden(as ? l : a);
            if (rfs == GOLDEN_FRAME) return 3 + crf;
            if (rfs == ALTREF_FRAME) return crf;
            return 1 + 2 * crf;
        }
        if (!above_ && !left_) return 2;
        const uint8_t* n = above_ ? a : l;
        const bool single = above_ ? as : ls;
        if (!n[0] || (n[0] == LAST_FRAME && single)) return 2;
        return single ? 4 * (n[0] == GOLDEN_FRAME) : 3 * has_golden(n);
    }

    // ------------------------------------------------------------------------
    // Motion vectors, sections 6.4.18 to 6.4.20 and 6.5
    // ------------------------------------------------------------------------
    bool assign_mv(Mv (&mv)[2]) {
        for (int i = 0; i < 1 + compound_; ++i) {
            if (b_.y_mode == NEWMV) {
                if (!read_mv(i, mv[i])) return false;
            } else {
                mv[i] = b_.y_mode == NEARESTMV ? nearest_mv_[i] : b_.y_mode == NEARMV ? near_mv_[i] : Mv{};
            }
        }
        return true;
    }

    static bool use_mv_hp(const Mv& mv) { return (std::abs(mv.row) >> 3) < 8 && (std::abs(mv.col) >> 3) < 8; }

    bool read_mv(int ref, Mv& mv) {
        const Mv best = best_mv_[ref];
        const bool hp = high_precision_mv_ && use_mv_hp(best);
        const int joint = bd_.tree(tab::mv_joint_tree, probs_.mv_joint);
        ++counts_.mv_joint[joint];
        const int row = best.row + ((joint & 2) ? read_mv_component(0, hp) : 0);
        const int col = best.col + ((joint & 1) ? read_mv_component(1, hp) : 0);
        // Section 7.4.13
        if (std::abs(row) >= (1 << 14) || std::abs(col) >= (1 << 14)) return false;
        mv.row = static_cast<int16_t>(row);
        mv.col = static_cast<int16_t>(col);
        return true;
    }

    int read_mv_component(int comp, bool use_hp) {
        const Probs& p = probs_;
        Counts& n = counts_;
        const int sign = bd_.read(p.mv_sign[comp]);
        ++n.mv_sign[comp][sign];
        const int cls = bd_.tree(tab::mv_class_tree, p.mv_class[comp]);
        ++n.mv_class[comp][cls];
        int mag;
        if (cls == 0) {
            const int bit = bd_.read(p.mv_class0_bit[comp]);
            ++n.mv_class0_bit[comp][bit];
            const int fr = bd_.tree(tab::mv_fr_tree, p.mv_class0_fr[comp][bit]);
            ++n.mv_class0_fr[comp][bit][fr];
            const int hp = use_hp ? bd_.read(p.mv_class0_hp[comp]) : 1;
            ++n.mv_class0_hp[comp][hp];
            mag = ((bit << 3) | (fr << 1) | hp) + 1;
        } else {
            int d = 0;
            for (int i = 0; i < cls; ++i) {
                const int bit = bd_.read(p.mv_bits[comp][i]);
                ++n.mv_bits[comp][i][bit];
                d |= bit << i;
            }
            const int fr = bd_.tree(tab::mv_fr_tree, p.mv_fr[comp]);
            ++n.mv_fr[comp][fr];
            const int hp = use_hp ? bd_.read(p.mv_hp[comp]) : 1;
            ++n.mv_hp[comp][hp];
            mag = (2 << (cls + 2)) + ((d << 3) | (fr << 1) | hp) + 1;
        }
        return sign ? -mag : mag;
    }

    Mv clamp_mv(int row, int col, int border) const {
        const int top = -(mi_row_ * 64), bottom = (static_cast<int>(mi_rows_) - bh8_ - mi_row_) * 64;
        const int left = -(mi_col_ * 64), right = (static_cast<int>(mi_cols_) - bw8_ - mi_col_) * 64;
        Mv m;
        m.row = static_cast<int16_t>(std::clamp(row, top - border, bottom + border));
        m.col = static_cast<int16_t>(std::clamp(col, left - border, right + border));
        return m;
    }

    void add_mv_ref(const Mv& mv) {
        if (ref_mv_count_ >= 2 || (ref_mv_count_ > 0 && mv == ref_list_[0])) return;
        ref_list_[ref_mv_count_++] = mv;
    }

    void add_same_ref(const ModeInfo& c, int ref) {
        for (int j = 0; j < 2; ++j)
            if (c.ref[j] == ref) {
                add_mv_ref(c.mv[j][3]);
                return;
            }
    }

    void add_diff_ref(const ModeInfo& c, int ref) {
        const auto scaled = [&](int j) {
            Mv m = c.mv[j][3];
            if (sign_bias_[c.ref[j]] != sign_bias_[ref]) {
                m.row = static_cast<int16_t>(-m.row);
                m.col = static_cast<int16_t>(-m.col);
            }
            return m;
        };
        const bool same = c.mv[0][3] == c.mv[1][3];
        if (c.ref[0] > INTRA_FRAME && c.ref[0] != ref) add_mv_ref(scaled(0));
        if (c.ref[1] > INTRA_FRAME && c.ref[1] != ref && !same) add_mv_ref(scaled(1));
    }

    // Section 6.5.1
    void find_mv_refs(int ref, int block) {
        ref_mv_count_ = 0;
        ref_list_[0] = ref_list_[1] = Mv{};
        const ModeInfo* cand[8];
        int counter = 0;
        bool found = false;
        for (int i = 0; i < 8; ++i) {
            const int r = mi_row_ + tab::mv_ref_blocks[mi_size_][i][0], c = mi_col_ + tab::mv_ref_blocks[mi_size_][i][1];
            const bool inside = r >= 0 && r < static_cast<int>(mi_rows_) && c >= tile_col_start_ && c < tile_col_end_;
            cand[i] = inside ? &mode_info(r, c) : nullptr;
            if (!inside) continue;
            found = true;
            if (i >= 2) {
                add_same_ref(*cand[i], ref);
                continue;
            }
            counter += tab::mode_2_counter[cand[i]->y_mode];
            for (int j = 0; j < 2; ++j)
                if (cand[i]->ref[j] == ref) {
                    const int k = block >= 0 ? tab::idx_n_column_to_subblock[block][tab::mv_ref_blocks[mi_size_][i][1] == 0] : 3;
                    add_mv_ref(cand[i]->mv[j][k]);
                    break;
                }
        }
        const ModeInfo* prev =
            use_prev_mvs_ ? &prev_mi_[static_cast<size_t>(mi_row_) * mi_cols_ + static_cast<size_t>(mi_col_)] : nullptr;
        if (prev) add_same_ref(*prev, ref);
        if (found)
            for (const ModeInfo* c : cand) if (c) add_diff_ref(*c, ref);
        if (prev) add_diff_ref(*prev, ref);
        mode_context_[ref] = tab::counter_to_context[counter];
        for (Mv& m : ref_list_) m = clamp_mv(m.row, m.col, 128);
    }

    // Section 6.5.12
    void find_best_ref_mvs(int list) {
        for (Mv& m : ref_list_) {
            int row = m.row, col = m.col;
            if (!high_precision_mv_ || !use_mv_hp(m)) {
                if (row & 1) row += row > 0 ? -1 : 1;
                if (col & 1) col += col > 0 ? -1 : 1;
            }
            m = clamp_mv(row, col, (160 - 4) << 3);
        }
        nearest_mv_[list] = best_mv_[list] = ref_list_[0];
        near_mv_[list] = ref_list_[1];
    }

    // Section 6.5.14
    void append_sub8x8_mvs(int block, int list) {
        find_mv_refs(b_.ref[list], block);
        const Mv* done = b_.mv[list];
        Mv out[2];
        int n = 0;
        if (block == 0) {
            out[n++] = ref_list_[0];
            out[n++] = ref_list_[1];
        } else if (block <= 2) {
            out[n++] = done[0];
        } else {
            out[n++] = done[2];
            for (int i = 1; i >= 0 && n < 2; --i) if (done[i] != out[0]) out[n++] = done[i];
        }
        for (int i = 0; i < 2 && n < 2; ++i) if (ref_list_[i] != out[0]) out[n++] = ref_list_[i];
        nearest_mv_[list] = out[0];
        near_mv_[list] = out[1];
    }

    // ------------------------------------------------------------------------
    // Residual, sections 6.4.21 to 6.4.26
    // ------------------------------------------------------------------------
    int uv_tx_size(int size, int tx) const {
        if (size < BLOCK_8X8) return TX_4X4;
        return std::min<int>(tx, tab::max_txsize_lookup[tab::ss_size_lookup[size][ss_x_][ss_y_]]);
    }

    // Returns whether any transform block has coefficients
    template<class Px> bool residual() {
        const int bsize = std::max<int>(mi_size_, BLOCK_8X8);
        const bool inter = b_.ref[0] > INTRA_FRAME;
        bool any = false;
        for (int plane = 0; plane < 3; ++plane) {
            const int tx = plane ? uv_tx_size(mi_size_, b_.tx_size) : b_.tx_size, step = 1 << tx;
            const int sx = plane ? ss_x_ : 0, sy = plane ? ss_y_ : 0;
            const int psize = tab::ss_size_lookup[bsize][sx][sy];
            const int w4 = tab::num_4x4_blocks_wide_lookup[psize], h4 = tab::num_4x4_blocks_high_lookup[psize];
            // In units of 4 samples of the plane
            const int x4 = (mi_col_ * 2) >> sx, y4 = (mi_row_ * 2) >> sy;
            const int max_x = static_cast<int>(mi_cols_ * 2) >> sx, max_y = static_cast<int>(mi_rows_ * 2) >> sy;
            uint8_t* above = &above_nonzero_[plane][static_cast<size_t>(x4)];
            uint8_t* left = &left_nonzero_[plane][y4 & 15];
            if (inter && b_.skip) {
                std::memset(above, 0, static_cast<size_t>(w4));
                std::memset(left, 0, static_cast<size_t>(h4));
                continue;
            }
            const ptrdiff_t stride = cur_->stride[plane];
            Px* dst = cur_->plane<Px>(plane) + 4 * (y4 * stride + x4);
            int block = 0;
            for (int y = 0; y < h4; y += step)
                for (int x = 0; x < w4; x += step, ++block) {
                    int nonzero = 0;
                    if (x4 + x < max_x && y4 + y < max_y) {
                        Px* d = dst + 4 * (y * stride + x);
                        if (!inter)
                            predict_intra<Px>(d, stride, plane, 4 * (x4 + x), 4 * (y4 + y), left_ || x > 0,
                                              above_ || y > 0, x + step < w4, tx, block);
                        if (!b_.skip) {
                            int a = 0, l = 0;
                            for (int i = 0; i < step; ++i) {
                                if (x4 + x + i < max_x) a |= above[x + i];
                                if (y4 + y + i < max_y) l |= left[y + i];
                            }
                            nonzero = transform_block<Px>(d, stride, plane, tx, block, inter, a + l);
                            any |= nonzero != 0;
                        }
                    }
                    std::memset(above + x, nonzero, static_cast<size_t>(step));
                    std::memset(left + y, nonzero, static_cast<size_t>(step));
                }
        }
        return any;
    }

    struct Scan {
        const uint16_t* pos;
        std::vector<uint16_t> at;       // where the coefficient is stored, by columns
        std::vector<uint16_t> near;     // pairs of positions for the context
        std::vector<uint8_t> rows, cols; // extent of the first n coefficients
    };

    // kind: 0 default, 1 rows first (ADST_DCT), 2 columns first (DCT_ADST)
    void build_scan(int tx, int kind) {
        static constexpr const uint16_t* kPos[4][3] = {
            {tab::default_scan_4x4, tab::row_scan_4x4, tab::col_scan_4x4},
            {tab::default_scan_8x8, tab::row_scan_8x8, tab::col_scan_8x8},
            {tab::default_scan_16x16, tab::row_scan_16x16, tab::col_scan_16x16},
            {tab::default_scan_32x32, tab::default_scan_32x32, tab::default_scan_32x32},
        };
        if (tx == TX_32X32) kind = 0;
        Scan& s = scans_[tx][kind];
        const int n = 4 << tx;
        s.pos = kPos[tx][kind];
        s.at.resize(static_cast<size_t>(n) * n);
        s.near.resize(static_cast<size_t>(n) * n * 2);
        s.rows.assign(static_cast<size_t>(n) * n + 1, 0);
        s.cols.assign(static_cast<size_t>(n) * n + 1, 0);
        for (size_t c = 0; c < s.at.size(); ++c) {
            const int pos = s.pos[c], i = pos / n, j = pos % n;
            s.at[c] = static_cast<uint16_t>(j * n + i);
            s.rows[c + 1] = std::max(s.rows[c], static_cast<uint8_t>(i + 1));
            s.cols[c + 1] = std::max(s.cols[c], static_cast<uint8_t>(j + 1));
            int a = i > 0 ? pos - n : pos - 1, b = j > 0 ? pos - 1 : pos - n;
            if (i > 0 && j > 0 && kind == 1) a = b;
            if (i > 0 && j > 0 && kind == 2) b = a;
            s.near[2 * c] = static_cast<uint16_t>(c ? a : 0);
            s.near[2 * c + 1] = static_cast<uint16_t>(c ? b : 0);
        }
    }

    template<class Px> int transform_block(Px* dst, ptrdiff_t stride, int plane, int tx, int block, bool inter, int ctx) {
        using L = std::conditional_t<sizeof(Px) == 1, LanesI16, LanesI32>;
        using Coef = typename L::Coef;
        // Section 6.4.25
        int type = 0;
        if (plane == 0 && tx != TX_32X32) {
            if (tx == TX_4X4)
                type = lossless_ || inter ? 0 : tab::mode2txfm_map[mi_size_ < BLOCK_8X8 ? b_.sub_modes[block] : b_.y_mode];
            else
                type = tab::mode2txfm_map[b_.y_mode];
        }
        const Scan& scan = scans_[tx][type == 3 ? 0 : type];
        Coef* coef = reinterpret_cast<Coef*>(coefs_);
        const int eob = read_tokens(coef, scan, plane > 0, tx, inter, ctx);
        if (eob == 0) return 0;
        const int rows = scan.rows[static_cast<size_t>(eob)], cols = scan.cols[static_cast<size_t>(eob)];
        const int max = (1 << bit_depth_) - 1;
        if (lossless_) inverse_wht_add(dst, stride, coef, max);
        else reconstruct_add<L>(dst, stride, coef, tx, type, rows, cols, max);
        std::memset(coef, 0, static_cast<size_t>(cols) * (static_cast<size_t>(4) << tx) * sizeof(Coef));
        return 1;
    }

    // Sections 6.4.24 and 6.4.26, returns the number of tokens. The values are already dequantized.
    template<class Coef> int read_tokens(Coef* coef, const Scan& scan, bool uv, int tx, bool inter, int ctx) {
        const auto& probs = probs_.coef[tx][uv][inter];
        auto& n_token = counts_.token[tx][uv][inter];
        auto& n_more = counts_.more_coefs[tx][uv][inter];
        const uint8_t* bands = tx == TX_4X4 ? tab::coefband_4x4 : tab::coefband_8x8plus;
        const uint16_t *pos = scan.pos, *near = scan.near.data(), *at = scan.at.data();
        const int count = 16 << (2 * tx), half = tx == TX_32X32;
        const int16_t* quant = quant_[b_.segment][uv];
        Bool bd = bd_; // a local copy stays in registers
        uint8_t cache[1024];
        bool check = true;
        int c = 0;
        for (; c < count; ++c) {
            if (c) ctx = (1 + cache[near[2 * c]] + cache[near[2 * c + 1]]) >> 1;
            const int band = bands[c];
            const uint8_t* p = probs[band][ctx];
            if (check) {
                const int more = bd.read(p[0]);
                ++n_more[band][ctx][more];
                if (!more) break;
            }
            if (!bd.read(p[1])) {
                ++n_token[band][ctx][0];
                cache[pos[c]] = 0;
                check = false;
                continue;
            }
            check = true;
            int val = 1, energy = 1;
            if (!bd.read(p[2])) {
                ++n_token[band][ctx][1];
            } else {
                ++n_token[band][ctx][2];
                val = read_large_token(bd, pareto_[p[2]], energy);
            }
            cache[pos[c]] = static_cast<uint8_t>(energy);
            const int64_t v = (static_cast<int64_t>(val) * quant[c > 0]) >> half;
            if constexpr (requires { bd.check_coefficient(v); }) bd.check_coefficient(v);
            coef[at[c]] = static_cast<Coef>(bd.read(128) ? -v : v);
        }
        bd_ = bd;
        return c;
    }

    // The part of token_tree below TWO_TOKEN
    int read_large_token(Bool& bd, const uint8_t* p, int& energy) const {
        const auto extra = [&](int cat, int n, int base) {
            int v = 0;
            for (int i = 0; i < n; ++i) v = 2 * v + bd.read(tab::cat_probs[cat][i]);
            return base + v;
        };
        if (!bd.read(p[0])) {
            if (!bd.read(p[1])) {
                energy = tab::energy_class[2];
                return 2;
            }
            energy = tab::energy_class[3];
            return 3 + bd.read(p[2]);
        }
        if (!bd.read(p[3])) {
            energy = tab::energy_class[5];
            return bd.read(p[4]) ? extra(2, 2, 7) : extra(1, 1, 5);
        }
        energy = tab::energy_class[7];
        if (!bd.read(p[5])) return bd.read(p[6]) ? extra(4, 4, 19) : extra(3, 3, 11);
        if (!bd.read(p[7])) return extra(5, 5, 35);
        int high = 0;
        for (int i = 0; i < bit_depth_ - 8; ++i) high = 2 * high + bd.read(255);
        return extra(6, 14, 67) + (high << 14);
    }

    // ------------------------------------------------------------------------
    // Prediction
    // ------------------------------------------------------------------------
    template<class Px> void predict_intra(Px* dst, ptrdiff_t stride, int plane, int x, int y, bool have_left, bool have_above,
                                          bool not_on_right, int tx, int block) {
        const int mode = plane ? uv_mode_ : mi_size_ >= BLOCK_8X8 ? b_.y_mode : b_.sub_modes[block];
        const int size = 4 << tx, base = 1 << (bit_depth_ - 1);
        const int max_x = (static_cast<int>(mi_cols_ * 8) >> (plane ? ss_x_ : 0)) - 1;
        const int max_y = (static_cast<int>(mi_rows_ * 8) >> (plane ? ss_y_ : 0)) - 1;
        Px edge[16 + 64], left[32];
        Px* above = edge + 16;
        if (have_above) {
            const Px* src = dst - stride;
            const int want = not_on_right && tx == TX_4X4 ? 2 * size : size, have = std::min(want, max_x - x + 1);
            std::memcpy(above, src, static_cast<size_t>(have) * sizeof(Px));
            std::fill(above + have, above + 2 * size, above[have - 1]);
            above[-1] = have_left ? src[-1] : static_cast<Px>(base + 1);
        } else {
            std::fill(above - 1, above + 2 * size, static_cast<Px>(base - 1));
        }
        if (have_left) for (int i = 0; i < size; ++i) left[i] = dst[std::min(i, max_y - y) * stride - 1];
        else std::fill_n(left, size, static_cast<Px>(base + 1));
        intra_predict(dst, stride, mode, size, above, left, have_left, have_above, 2 * base - 1);
    }

    // Section 8.5.2 for all planes of a block; false if a reference cannot be used
    template<class Px> bool predict_inter(int bsize) {
        const bool sub8x8 = mi_size_ < BLOCK_8X8;
        for (int list = 0; list < 1 + compound_; ++list)
            if (!refs_[b_.ref[list] - LAST_FRAME].usable) return false;
        for (int plane = 0; plane < 3; ++plane) {
            const int sx = plane ? ss_x_ : 0, sy = plane ? ss_y_ : 0;
            const int psize = tab::ss_size_lookup[bsize][sx][sy];
            const int w4 = tab::num_4x4_blocks_wide_lookup[psize], h4 = tab::num_4x4_blocks_high_lookup[psize];
            const int x = (mi_col_ * 8) >> sx, y = (mi_row_ * 8) >> sy;
            for (int list = 0; list < 1 + compound_; ++list) {
                if (!sub8x8) {
                    predict_block<Px>(plane, list, x, y, 4 * w4, 4 * h4, b_.mv[list][0]);
                    continue;
                }
                for (int j = 0; j < h4; ++j)
                    for (int i = 0; i < w4; ++i)
                        predict_block<Px>(plane, list, x + 4 * i, y + 4 * j, 4, 4, sub8x8_mv(plane, list, j * w4 + i));
            }
        }
        return true;
    }

    // Section 8.5.2.1
    Mv sub8x8_mv(int plane, int list, int block) const {
        const Mv* m = b_.mv[list];
        if (plane == 0 || (!ss_x_ && !ss_y_)) return m[block];
        const auto div = [](int v, int d) { return static_cast<int16_t>((v < 0 ? v - d / 2 : v + d / 2) / d); };
        Mv r;
        if (ss_x_ && ss_y_) {
            r.row = div(m[0].row + m[1].row + m[2].row + m[3].row, 4);
            r.col = div(m[0].col + m[1].col + m[2].col + m[3].col, 4);
        } else {
            const Mv &a = m[block], &b = m[block + (ss_x_ ? 1 : 2)];
            r.row = div(a.row + b.row, 2);
            r.col = div(a.col + b.col, 2);
        }
        return r;
    }

    template<class Px> void predict_block(int plane, int list, int x, int y, int w, int h, Mv mv) {
        const Reference& ref = refs_[b_.ref[list] - LAST_FRAME];
        const int sx = plane ? ss_x_ : 0, sy = plane ? ss_y_ : 0;
        // Section 8.5.2.2, in 1/16 samples
        const int spel_x = (4 + ((bw8_ * 8) >> sx)) << 4, spel_y = (4 + ((bh8_ * 8) >> sy)) << 4;
        const int mv_row = std::clamp((2 * mv.row) >> sy, (-(mi_row_ * 128) >> sy) - spel_y,
                                      (((static_cast<int>(mi_rows_) - bh8_ - mi_row_) * 128) >> sy) + spel_y - 16);
        const int mv_col = std::clamp((2 * mv.col) >> sx, (-(mi_col_ * 128) >> sx) - spel_x,
                                      (((static_cast<int>(mi_cols_) - bw8_ - mi_col_) * 128) >> sx) + spel_x - 16);
        // Section 8.5.2.3
        const auto scale = [](int64_t v, int s) { return static_cast<int>((v * s) >> 14); };
        const int frac_x = scale(static_cast<int64_t>(x << sx) * 16, ref.scale_x) & 15;
        const int frac_y = scale(static_cast<int64_t>(y << sy) * 16, ref.scale_y) & 15;
        const int start_x = scale(x, ref.scale_x) * 16 + scale(mv_col, ref.scale_x) + frac_x;
        const int start_y = scale(y, ref.scale_y) * 16 + scale(mv_row, ref.scale_y) + frac_y;
        const int step_x = scale(16, ref.scale_x), step_y = scale(16, ref.scale_y);

        const Picture& pic = *ref.pic;
        const Px* src = pic.plane<Px>(plane);
        ptrdiff_t src_stride = pic.stride[plane];
        const int last_x = static_cast<int>(pic.plane_width(plane)) - 1, last_y = static_cast<int>(pic.plane_height(plane)) - 1;
        const ptrdiff_t stride = cur_->stride[plane];
        Px* dst = cur_->plane<Px>(plane) + y * stride + x;
        const int x0 = start_x >> 4, y0 = start_y >> 4, fx = start_x & 15, fy = start_y & 15;
        // The samples that the filters can reach, from (x0 - 3, y0 - 3)
        const int need_w = ((fx + (w - 1) * step_x) >> 4) + 8, need_h = ((fy + (h - 1) * step_y) >> 4) + 8;
        if (x0 >= 3 && y0 >= 3 && x0 - 3 + need_w - 1 <= last_x && y0 - 3 + need_h - 1 <= last_y) {
            src += y0 * src_stride + x0;
        } else {
            const ptrdiff_t es = (need_w + 16 + 15) & ~15;
            edge_.resize(static_cast<size_t>(es) * static_cast<size_t>(need_h) * sizeof(Px));
            Px* e = reinterpret_cast<Px*>(edge_.data());
            const int before = std::clamp(3 - x0, 0, need_w), inside = std::clamp(last_x + 1 - (x0 - 3 + before), 0, need_w - before);
            for (int r = 0; r < need_h; ++r) {
                const Px* line = src + std::clamp(y0 - 3 + r, 0, last_y) * src_stride;
                Px* o = e + r * es;
                std::fill_n(o, before, line[0]);
                if (inside) std::memcpy(o + before, line + x0 - 3 + before, static_cast<size_t>(inside) * sizeof(Px));
                std::fill_n(o + before + inside, need_w - before - inside, line[last_x]);
            }
            src = e + 3 * es + 3;
            src_stride = es;
        }
        const int16_t (*filters)[8] = tab::subpel_filters[b_.filter];
        const int max = (1 << bit_depth_) - 1;
        if (step_x == 16 && step_y == 16) {
            if (list) predict_unscaled<true>(src, src_stride, dst, stride, w, h, fx, fy, filters, max);
            else predict_unscaled<false>(src, src_stride, dst, stride, w, h, fx, fy, filters, max);
            return;
        }
        // Section 8.5.2.4 as written
        scaled_.resize(static_cast<size_t>(need_h) * static_cast<size_t>(w));
        for (int r = 0; r < need_h; ++r) {
            const Px* s = src + (r - 3) * src_stride;
            for (int c = 0; c < w; ++c) {
                const int p = fx + step_x * c;
                const int16_t* f = filters[p & 15];
                int sum = 64;
                for (int t = 0; t < 8; ++t) sum += f[t] * s[(p >> 4) + t - 3];
                scaled_[static_cast<size_t>(r * w + c)] = static_cast<uint16_t>(clip_px(sum >> 7, max));
            }
        }
        for (int r = 0; r < h; ++r, dst += stride) {
            const int p = fy + step_y * r;
            const int16_t* f = filters[p & 15];
            const uint16_t* s = &scaled_[static_cast<size_t>((p >> 4) * w)];
            for (int c = 0; c < w; ++c) {
                int sum = 64;
                for (int t = 0; t < 8; ++t) sum += f[t] * s[t * w + c];
                const int v = clip_px(sum >> 7, max);
                dst[c] = static_cast<Px>(list ? (dst[c] + v + 1) >> 1 : v);
            }
        }
    }

    // ------------------------------------------------------------------------
    // Loop filter control, sections 8.8.2 to 8.8.4
    // ------------------------------------------------------------------------
    template<class Px> void loop_filter() {
        const int shift = lf_sharpness_ > 4 ? 2 : lf_sharpness_ > 0 ? 1 : 0;
        for (int l = 0; l < 64; ++l) {
            EdgeLimits& e = limits_[l];
            e.limit = lf_sharpness_ > 0 ? std::clamp(l >> shift, 1, 9 - lf_sharpness_) : std::max(1, l >> shift);
            e.blimit = 2 * (l + 2) + e.limit;
            e.thresh = l >> 4;
            e.bit_depth = bit_depth_;
        }
        setup_edges();
        for (int row = 0; row < static_cast<int>(mi_rows_); row += 8)
            for (int col = 0; col < static_cast<int>(mi_cols_); col += 8)
                for (int plane = 0; plane < 3; ++plane) {
                    filter_superblock<Px>(plane, true, row, col);
                    filter_superblock<Px>(plane, false, row, col);
                }
    }

    // The filter sizes of all 16 edges of a superblock for each kind of block, 2 bits each, 3: not filtered.
    // An edge counts 4 samples of the plane.
    void setup_edges() {
        for (int plane = 0; plane < 2; ++plane)
            for (int vertical = 0; vertical < 2; ++vertical) {
                const int sub = plane ? (vertical ? ss_x_ : ss_y_) : 0;
                for (int size = 0; size < BLOCK_SIZES; ++size)
                    for (int tx_size = 0; tx_size < 4; ++tx_size) {
                        uint32_t all = 0, skipped = 0;
                        if (tx_size <= tab::max_txsize_lookup[size] &&
                            (size < BLOCK_8X8 || tab::ss_size_lookup[size][ss_x_][ss_y_] < BLOCK_SIZES)) {
                            const int tx = plane ? uv_tx_size(size, tx_size) : tx_size;
                            const int sb_size = sub ? std::max<int>(BLOCK_16X16, size) : size;
                            const int block = 8 * (vertical ? tab::num_8x8_blocks_wide_lookup[sb_size]
                                                            : tab::num_8x8_blocks_high_lookup[sb_size]);
                            for (int edge = 15; edge >= 0; --edge) {
                                const bool block_edge = edge * (4 << sub) % block == 0;
                                const uint32_t f = tx == TX_4X4 && (edge & 7) == 0 ? TX_8X8 : std::min<int>(TX_16X16, tx);
                                all = all << 2 | (block_edge || (edge & ((1 << tx) - 1)) == 0 ? f : 3);
                                skipped = skipped << 2 | (block_edge ? f : 3);
                            }
                        }
                        edges_[plane][vertical][size][tx_size][0] = all;
                        edges_[plane][vertical][size][tx_size][1] = skipped;
                    }
            }
    }

    // All edges of one direction. Lines across the edges are independent of each other, so that both edges
    // of a unit of 8 samples can be handled together, as long as the units follow in the order of the picture.
    template<class Px> void filter_superblock(int plane, bool vertical, int row, int col) {
        const int sx = plane ? ss_x_ : 0, sy = plane ? ss_y_ : 0;
        const int w = std::min(8, static_cast<int>(mi_cols_) - col), h = std::min(8, static_cast<int>(mi_rows_) - row);
        const ptrdiff_t stride = cur_->stride[plane];
        Px* base = cur_->plane<Px>(plane) + ((row * 8) >> sy) * stride + ((col * 8) >> sx);
        const auto& kinds = edges_[plane > 0][vertical];
        const int first = (vertical ? col : row) == 0; // no filter at the edge of the picture
        for (int y = 0; y < h; y += 1 + sy) {
            const ModeInfo* m = &mode_info(row + y, col);
            for (int x = 0; x < w; x += 1 + sx) {
                const ModeInfo& b = m[x];
                const int unit = (vertical ? x >> sx : y >> sy) * 2;
                const uint32_t kind = kinds[b.size][b.tx_size][b.skip && b.ref[0] > INTRA_FRAME] >> (2 * unit);
                if ((kind & 15) == 15 || !b.level) continue;
                Px* p = base + ((y * 8) >> sy) * stride + ((x * 8) >> sx);
                for (int k = unit == 0 ? first : 0; k < 2; ++k) {
                    const int size = (kind >> (2 * k)) & 3;
                    if (size == 3) continue;
                    Px* q = p + (vertical ? 4 * k : 4 * k * stride);
                    if (plane == 0) filter_edge_samples(q, stride, vertical, size, limits_[b.level], 8);
                    else filter_chroma_edge(q, stride, vertical, size, k, row + y, col + x, b.level);
                }
            }
        }
    }

    // With subsampling the 8 samples belong to two luma blocks, which may be handled differently at the
    // right and lower edge of the picture
    template<class Px> void filter_chroma_edge(Px* p, ptrdiff_t stride, bool vertical, int size, int k, int r, int c, int level) {
        const int sub = vertical ? ss_x_ : ss_y_, along = vertical ? ss_y_ : ss_x_;
        const int last_r = static_cast<int>(mi_rows_) - 1, last_c = static_cast<int>(mi_cols_) - 1;
        if (vertical ? c + (k & sub) > last_c : r + (k & sub) > last_r) return;
        if (size == TX_16X16 && sub && (vertical ? c == last_c : r == last_r)) size = TX_8X8;
        // Section 8.8.2: no filter inside of the last 8 samples if only one luma block is left there
        if (!vertical && ss_x_ && k && c == last_c) return;
        const int count = along && (vertical ? r == last_r : c == last_c) ? 4 : 8;
        filter_edge_samples(p, stride, vertical, size, limits_[level], count);
    }

    // ------------------------------------------------------------------------
    struct Reference {
        const Picture* pic = nullptr;
        bool usable = false;
        int scale_x = 0, scale_y = 0;
    };

    // Kept from frame to frame
    std::vector<std::unique_ptr<Picture>> pool_;
    Picture* slots_[8] = {};
    Probs saved_[4];
    bool saved_valid_[4] = {};
    std::vector<ModeInfo> prev_mi_;
    std::vector<uint8_t> prev_segments_;
    bool prev_mvs_valid_ = false, prev_segments_valid_ = false;
    uint32_t last_width_ = 0, last_height_ = 0;
    bool last_show_frame_ = false, last_key_frame_ = false;
    int lf_ref_deltas_[4] = {1, 0, -1, -1}, lf_mode_deltas_[2] = {};
    bool seg_feature_enabled_[8][4] = {};
    int16_t seg_feature_data_[8][4] = {};
    bool seg_abs_ = false;
    uint8_t seg_tree_probs_[7] = {}, seg_pred_probs_[3] = {};
    uint8_t ss_x_ = 1, ss_y_ = 1, color_space_ = 0;
    bool full_range_ = false;
    int bit_depth_ = 8;

    // The current frame
    Picture *shown_ = nullptr, *output_ = nullptr;
    Picture* cur_ = nullptr;
    int profile_ = 0;
    bool key_frame_ = false, show_frame_ = false, error_resilient_ = false, intra_only_ = false, intra_frame_ = false;
    bool refresh_context_ = false, parallel_mode_ = false, high_precision_mv_ = false, use_prev_mvs_ = false;
    uint32_t refresh_flags_ = 0, context_idx_ = 0;
    size_t header_size_ = 0;
    uint32_t width_ = 0, height_ = 0, mi_cols_ = 0, mi_rows_ = 0;
    Reference refs_[3];
    uint8_t sign_bias_[4] = {};
    int frame_filter_ = 0;
    int lf_level_ = 0, lf_sharpness_ = 0;
    bool lf_delta_enabled_ = false;
    int base_q_ = 0, delta_q_y_dc_ = 0, delta_q_uv_dc_ = 0, delta_q_uv_ac_ = 0;
    bool lossless_ = false;
    bool seg_enabled_ = false, seg_update_map_ = false, seg_temporal_ = false;
    int tile_cols_log2_ = 0, tile_rows_log2_ = 0;
    int tx_mode_ = 0, reference_mode_ = 0, comp_fixed_ = 0, comp_var_[2] = {};
    Probs probs_;
    Counts counts_;
    int16_t quant_[8][2][2] = {};
    uint8_t filter_level_[8][4][2] = {};
    EdgeLimits limits_[64] = {};
    uint32_t edges_[2][2][BLOCK_SIZES][4][2] = {}; // luma or chroma, vertical, block and transform size, skipped
    std::vector<ModeInfo> mi_;
    std::vector<uint8_t> cur_segments_;
    std::vector<uint8_t> above_nonzero_[3], above_partition_, above_seg_pred_;

    // The current tile and block
    Bool bd_;
    int tile_col_start_ = 0, tile_col_end_ = 0;
    uint8_t left_nonzero_[3][16] = {}, left_partition_[8] = {}, left_seg_pred_[8] = {};
    int mi_row_ = 0, mi_col_ = 0, mi_size_ = 0, bw8_ = 0, bh8_ = 0;
    const ModeInfo *above_ = nullptr, *left_ = nullptr;
    ModeInfo b_ = {};
    int uv_mode_ = 0, compound_ = 0;
    uint8_t left_ref_[2] = {}, above_ref_[2] = {};
    int mode_context_[4] = {};
    int ref_mv_count_ = 0;
    Mv ref_list_[2], nearest_mv_[2], near_mv_[2], best_mv_[2];

    // Fixed tables and scratch memory
    Scan scans_[4][3];
    uint8_t pareto_[256][8];
    alignas(16) int32_t coefs_[1024] = {};
    std::vector<uint8_t> edge_;
    std::vector<uint16_t> scaled_;
};
using Decoder = BasicDecoder<BoolDecoder>;

} // namespace vp9_detail

class Vp9VideoDecoder final : public VideoDecoder {
public:
    bool open(const StreamInfo& stream) override {
        if (stream.codec != CodecId::Vp9) return false;
        reset();
        return true;
    }

    void reset() override {
        if (!dec_) dec_ = std::make_unique<vp9_detail::Decoder>();
        else dec_->reset();
    }

    // One packet gives at most one frame: of several shown frames in a superframe the last one
    bool decode(const Packet& pkt, VideoFrame& out) override {
        const vp9_detail::Picture* shown = nullptr;
        decode_pictures(pkt.data.data(), pkt.data.size(), [&](const vp9_detail::Picture& p) { shown = &p; });
        if (!shown) return false;
        out.width = shown->width;
        out.height = shown->height;
        out.format = PixelFormat::Rgba8;
        out.pts_us = pkt.pts_us;
        out.duration_us = pkt.duration_us;
        out.rgba.resize(static_cast<size_t>(shown->width) * shown->height * 4u);
        to_rgba(*shown, out.rgba.data());
        return true;
    }

    // The planes of all shown frames as they were decoded; false if a frame was damaged. The last
    // picture stays valid until the next call.
    template<class Sink> bool decode_pictures(const uint8_t* data, size_t size, Sink&& sink) {
        if (!dec_) reset();
        return dec_->decode_chunk(data, size, sink);
    }

private:
    static void to_rgba(const vp9_detail::Picture& p, uint8_t* rgba) {
        // SMPTE-170 has the matrix of BT.601, and Chromium takes it for unknown ones of any size. SMPTE-240 and BT.2020 are shown as BT.709.
        const bool bt601 = p.color_space == 0 || p.color_space == 1 || p.color_space == 3;
        if (p.bit_depth == 8 && p.ss_x && p.ss_y && (!p.full_range || bt601)) {
            const ColorSpace cs = p.full_range ? ColorSpace::FullRangeBt601 : bt601 ? ColorSpace::Bt601 : ColorSpace::Bt709;
            yuv420p_to_rgba(p.plane<uint8_t>(0), static_cast<uint32_t>(p.stride[0]), p.plane<uint8_t>(1),
                            static_cast<uint32_t>(p.stride[1]), p.plane<uint8_t>(2), static_cast<uint32_t>(p.stride[2]),
                            p.width, p.height, cs, rgba);
        } else if (p.bit_depth == 8) {
            convert<uint8_t>(p, bt601, rgba);
        } else {
            convert<uint16_t>(p, bt601, rgba);
        }
    }

    // All other formats, with the same integer matrices as yuv_pixel_to_rgba
    template<class Px> static void convert(const vp9_detail::Picture& p, bool bt601, uint8_t* out) {
        const int down = p.bit_depth - 8;
        const bool rgb = p.color_space == vp9_detail::CS_RGB;
        for (uint32_t y = 0; y < p.height; ++y) {
            const Px* yr = p.plane<Px>(0) + static_cast<ptrdiff_t>(y) * p.stride[0];
            const Px* ur = p.plane<Px>(1) + static_cast<ptrdiff_t>(y >> p.ss_y) * p.stride[1];
            const Px* vr = p.plane<Px>(2) + static_cast<ptrdiff_t>(y >> p.ss_y) * p.stride[2];
            for (uint32_t x = 0; x < p.width; ++x, out += 4) {
                const int a = yr[x] >> down, b = ur[x >> p.ss_x] >> down, c = vr[x >> p.ss_x] >> down;
                if (rgb) { // the planes are green, blue, red
                    out[0] = static_cast<uint8_t>(c);
                    out[1] = static_cast<uint8_t>(a);
                    out[2] = static_cast<uint8_t>(b);
                    out[3] = 255;
                } else if (p.full_range && !bt601) {
                    const int d = b - 128, e = c - 128;
                    out[0] = clamp_u8(a + ((403 * e + 128) >> 8));
                    out[1] = clamp_u8(a - ((48 * d + 120 * e + 128) >> 8));
                    out[2] = clamp_u8(a + ((475 * d + 128) >> 8));
                    out[3] = 255;
                } else {
                    yuv_pixel_to_rgba(a, b, c, p.full_range ? ColorSpace::FullRangeBt601 : bt601 ? ColorSpace::Bt601
                                                                                               : ColorSpace::Bt709, out);
                }
            }
        }
    }

    std::unique_ptr<vp9_detail::Decoder> dec_;
};

} // namespace media
