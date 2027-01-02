// Indeo 4 (IV41) video decoder, written cleanly from the Indeo 4 bitstream specification.
// Supports I, I1, P, B (with embedded P-frame reordering), P2, and NULL frames,
// 8x8/4x4 Slant/Haar/identity transforms, 1-band and 4-band scalable wavelet recomposition,
// full-pel/half-pel/bidirectional motion compensation, and 1-bit transparency masks.
// Copyright (C) 2027 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "media/types.h"
#include "media/video_indeo4_dsp.h"
#include "media/video_indeo4_tables.h"

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <memory>
#include <vector>

namespace media {

namespace indeo4_detail {

// ============================================================================
// LSB-first bitstream reader
// ============================================================================
class LsbBitReader {
public:
    void init(const uint8_t* data, size_t size_bytes) {
        data_ = data;
        total_bits_ = size_bytes * 8u;
        pos_ = 0;
        overrun_ = false;
    }

    void limit_bits(size_t new_total_bits) {
        if (new_total_bits < total_bits_) total_bits_ = new_total_bits;
    }

    size_t bit_pos() const { return pos_; }
    size_t total_bits() const { return total_bits_; }
    size_t bits_left() const { return pos_ <= total_bits_ ? (total_bits_ - pos_) : 0; }
    bool overrun() const { return overrun_; }

    uint32_t peek(unsigned n) const {
        if (n == 0 || pos_ >= total_bits_) return 0;
        const size_t byte_off = pos_ >> 3;
        const size_t total_bytes = (total_bits_ + 7u) >> 3;
        const size_t avail = byte_off < total_bytes ? (total_bytes - byte_off) : 0;
        uint32_t word = 0;
        if (avail >= 4) {
            word = abi::rd_le32(data_ + byte_off);
        } else {
            for (size_t i = 0; i < avail; ++i)
                word |= static_cast<uint32_t>(data_[byte_off + i]) << (i * 8u);
        }
        return (word >> (pos_ & 7u)) & ((1u << n) - 1u);
    }

    void skip(size_t n) {
        if (n > total_bits_ - std::min(pos_, total_bits_)) {
            pos_ = total_bits_ + 1;
            overrun_ = true;
            return;
        }
        pos_ += n;
    }

    uint32_t read(unsigned n) {
        if (n == 0) return 0;
        if (pos_ + n > total_bits_) {
            pos_ = total_bits_ + 1;
            overrun_ = true;
            return 0;
        }
        const uint32_t v = peek(n);
        pos_ += n;
        return v;
    }

    uint32_t bit() { return read(1); }

    void align_byte() {
        const size_t pad = (8u - (pos_ & 7u)) & 7u;
        if (pad) skip(pad);
    }

    void seek_bit(size_t bit_offset) {
        if (bit_offset > total_bits_) {
            pos_ = total_bits_ + 1;
            overrun_ = true;
        } else {
            pos_ = bit_offset;
            overrun_ = false;
        }
    }

private:
    const uint8_t* data_ = nullptr;
    size_t total_bits_ = 0;
    size_t pos_ = 0;
    bool overrun_ = false;
};

// ============================================================================
// Canonical LSB-first Huffman Codebook (max code length 13 bits)
// ============================================================================
class Codebook {
public:
    static constexpr unsigned kMaxBits = 13;
    static constexpr size_t kTableSize = 1u << kMaxBits;

    struct Entry {
        uint8_t symbol;
        uint8_t len;
    };

    bool build(const CodebookSpec& spec) {
        if (spec.num_rows == 0 || spec.num_rows > 16) return false;
        spec_ = spec;
        valid_ = false;
        table_.assign(kTableSize, Entry{0, 0});

        uint32_t sym = 0;
        for (unsigned row = 0; row < spec.num_rows; ++row) {
            const unsigned suffix_bits = spec.suffix_bits[row];
            const bool last = (row + 1u == spec.num_rows);
            const unsigned prefix_len = row + (last ? 0u : 1u);
            const unsigned total_len = prefix_len + suffix_bits;
            if (total_len == 0 || total_len > kMaxBits) return false;
            const uint32_t prefix = last ? ((1u << row) - 1u) : (((1u << row) - 1u) << 1u);
            const uint32_t count = 1u << suffix_bits;
            for (uint32_t s = 0; s < count && sym < 256u; ++s, ++sym) {
                const uint32_t msb_code = (prefix << suffix_bits) | s;
                uint32_t lsb_code = 0;
                for (unsigned b = 0; b < total_len; ++b)
                    lsb_code = (lsb_code << 1u) | ((msb_code >> b) & 1u);
                const uint32_t step = 1u << total_len;
                for (uint32_t idx = lsb_code; idx < kTableSize; idx += step)
                    table_[idx] = {static_cast<uint8_t>(sym), static_cast<uint8_t>(total_len)};
            }
        }
        valid_ = (sym > 0);
        return valid_;
    }

    bool valid() const { return valid_; }
    const CodebookSpec& spec() const { return spec_; }

    bool same_spec(const CodebookSpec& other) const {
        if (!valid_ || spec_.num_rows != other.num_rows) return false;
        for (unsigned i = 0; i < spec_.num_rows; ++i)
            if (spec_.suffix_bits[i] != other.suffix_bits[i]) return false;
        return true;
    }

    int decode(LsbBitReader& br) const {
        if (!valid_ || br.overrun()) return -1;
        const Entry e = table_[br.peek(kMaxBits)];
        if (e.len == 0 || e.len > br.bits_left()) {
            br.skip(br.bits_left() + 1);
            return -1;
        }
        br.skip(e.len);
        return e.symbol;
    }

private:
    CodebookSpec spec_{};
    std::vector<Entry> table_;
    bool valid_ = false;
};

struct StaticCodebooks {
    Codebook mb[8];
    Codebook blk[8];

    StaticCodebooks() {
        for (int i = 0; i < 8; ++i) {
            mb[i].build(kStdMbCodebooks[i]);
            blk[i].build(kStdBlkCodebooks[i]);
        }
    }
};

inline const StaticCodebooks& static_codebooks() {
    static const StaticCodebooks kBooks;
    return kBooks;
}

struct CodebookSlot {
    uint8_t selector = 7;
    const Codebook* active = nullptr;
    Codebook custom;
};

inline bool parse_codebook(LsbBitReader& br, bool described, bool is_blk, CodebookSlot& slot) {
    const auto& books = static_codebooks();
    if (!described) {
        slot.selector = 7;
        slot.active = is_blk ? &books.blk[7] : &books.mb[7];
        return true;
    }
    const uint32_t sel = br.read(3);
    if (br.overrun()) return false;
    slot.selector = static_cast<uint8_t>(sel);
    if (sel == 7) {
        CodebookSpec spec{};
        spec.num_rows = static_cast<uint8_t>(br.read(4));
        if (br.overrun() || spec.num_rows == 0 || spec.num_rows > 16) return false;
        for (unsigned i = 0; i < spec.num_rows; ++i)
            spec.suffix_bits[i] = static_cast<uint8_t>(br.read(4));
        if (br.overrun()) return false;
        if (!slot.custom.same_spec(spec)) {
            if (!slot.custom.build(spec)) return false;
        }
        slot.active = &slot.custom;
        return true;
    }
    slot.active = is_blk ? &books.blk[sel] : &books.mb[sel];
    return true;
}

// ============================================================================
// Indeo 4 Decoder Core Structures
// ============================================================================

enum class FrameType : uint8_t {
    Intra = 0,
    Intra1 = 1,
    Inter = 2,
    Bidir = 3,
    InterNoRef = 4,
    NullFirst = 5,
    NullLast = 6,
    Invalid = 7,
};

inline bool is_reference_frame(FrameType t) {
    return t == FrameType::Intra || t == FrameType::Intra1 || t == FrameType::Inter;
}

inline int32_t zigzag_signed(int32_t v) {
    return -((v >> 1) ^ -(v & 1));
}

inline int32_t scale_mv(int32_t mv, uint32_t shift) {
    return (mv + (mv > 0 ? 1 : 0) + static_cast<int32_t>(shift - 1u)) >> shift;
}

inline uint32_t decode_tile_size(LsbBitReader& br) {
    uint32_t len = br.bit() ? br.read(8) : br.read(24);
    br.align_byte();
    return len;
}

inline uint32_t tile_dim_from_factor(uint32_t full_dim, uint32_t factor) {
    return factor == 15u ? full_dim : ((factor + 1u) << 5);
}

struct PictureConfig {
    uint32_t width = 0;
    uint32_t height = 0;
    uint32_t chroma_width = 0;
    uint32_t chroma_height = 0;
    uint32_t tile_width = 0;
    uint32_t tile_height = 0;
    uint8_t luma_bands = 0;
    uint8_t chroma_bands = 0;

    bool operator==(const PictureConfig& o) const = default;
};

struct Macroblock {
    uint32_t xpos = 0;
    uint32_t ypos = 0;
    uint32_t buf_offs = 0;
    uint8_t type = 0;
    uint8_t cbp = 0;
    int8_t q_delta = 0;
    int16_t mv_x = 0;
    int16_t mv_y = 0;
    int16_t b_mv_x = 0;
    int16_t b_mv_y = 0;
};

struct Tile {
    uint32_t xpos = 0;
    uint32_t ypos = 0;
    uint32_t width = 0;
    uint32_t height = 0;
    bool is_empty = false;
    uint32_t data_size = 0;
    uint32_t num_mbs = 0;
    std::vector<Macroblock> mbs;
    std::vector<Macroblock>* ref_mbs = nullptr;
};

struct Band {
    uint8_t plane = 0;
    uint8_t band_num = 0;
    uint32_t width = 0;
    uint32_t height = 0;
    uint32_t aheight = 0;
    uint32_t pitch = 0;
    bool is_empty = false;
    uint8_t mb_size = 0;
    uint8_t blk_size = 0;
    uint8_t is_halfpel = 0;
    bool inherit_mv = false;
    bool inherit_qdelta = false;
    bool qdelta_present = false;
    uint8_t quant_mat = 0;
    uint8_t glob_quant = 0;
    const uint8_t* scan = nullptr;
    uint8_t scan_size = 0;
    uint8_t transform_size = 0;
    TransformKind transform = TransformKind::Invalid;
    bool is_2d_trans = false;
    bool checksum_present = false;
    uint16_t checksum = 0;
    const uint16_t* intra_base = nullptr;
    const uint16_t* inter_base = nullptr;
    uint8_t rvmap_sel = 8;
    uint8_t num_corr = 0;
    uint8_t corr[122]{};
    CodebookSlot blk_cb;

    std::vector<int16_t> bufs[4];
    std::vector<Tile> tiles;
    uint32_t num_tiles = 0;
};

struct Plane {
    uint32_t width = 0;
    uint32_t height = 0;
    uint8_t num_bands = 0;
    std::vector<Band> bands;
};

struct YuvFrame {
    uint32_t width = 0;
    uint32_t height = 0;
    uint32_t y_stride = 0;
    uint32_t c_stride = 0;
    std::vector<uint8_t> y;
    std::vector<uint8_t> u;
    std::vector<uint8_t> v;
    bool has_alpha = false;
    std::vector<uint8_t> alpha; // 0 = transparent, 255 = opaque (width * height)
};

// Decode single-tile IV41 transparency plane into a width*height alpha mask (0 or 255).
inline bool decode_transparency_mask(const uint8_t* data, size_t size_bytes, size_t bit_offset,
                                     uint32_t width, uint32_t height, std::vector<uint8_t>& alpha_out,
                                     size_t* end_bit_out = nullptr) {
    if (!data || width == 0 || height == 0 || bit_offset >= size_bytes * 8u) return false;
    LsbBitReader br;
    br.init(data, size_bytes);
    br.seek_bit(bit_offset);
    if (br.bits_left() < 107 || br.read(8) != 0x23u) return false;
    br.skip(95); // bounding box + key color
    const uint32_t rows = br.read(4);
    if (br.overrun() || rows == 0 || rows > 16) return false;
    uint32_t base[16]{};
    uint32_t extra[16]{};
    uint32_t total_syms = 0;
    for (uint32_t i = 0; i < rows; ++i) {
        extra[i] = br.read(4);
        base[i] = total_syms;
        total_syms += 1u << extra[i];
    }
    br.align_byte();
    if (br.overrun() || total_syms < 256u || br.bits_left() < 40u) return false;

    const size_t tile_start = br.bit_pos();
    if (br.bit()) return false; // empty transparency tile
    const uint32_t tile_bytes = decode_tile_size(br);
    if (br.overrun() || tile_bytes < 1u || tile_bytes > (br.total_bits() - tile_start) / 8u)
        return false;
    const size_t tile_end = tile_start + static_cast<size_t>(tile_bytes) * 8u;
    if (tile_end <= br.bit_pos()) return false;
    br.limit_bits(tile_end);

    bool opaque = br.bit() != 0;
    if (br.overrun()) return false;

    // Each mask scanline is padded to a 32-bit DWORD boundary.
    const uint64_t pitch = (static_cast<uint64_t>(width) + 31u) & ~uint64_t{31};
    const uint64_t total_bits = pitch * height;
    alpha_out.assign(static_cast<size_t>(width) * height, 255u);

    uint64_t pos = 0;
    while (pos < total_bits) {
        uint32_t row = 0;
        while (row + 1u < rows && br.bit()) ++row;
        uint32_t suffix = 0;
        for (uint32_t j = 0; j < extra[row]; ++j) suffix = (suffix << 1u) | br.bit();
        if (br.overrun()) return false;
        const uint32_t sym = base[row] + suffix;
        if (sym > 255u) return false;
        const uint32_t run = sym ? sym : 255u;
        if (run > total_bits - pos) return false;
        if (!opaque) {
            for (uint64_t i = pos; i < pos + run; ++i) {
                const uint64_t x = i % pitch;
                if (x < width) alpha_out[static_cast<size_t>((i / pitch) * width + x)] = 0u;
            }
        }
        pos += run;
        if (sym) opaque = !opaque;
    }
    if (end_bit_out) *end_bit_out = tile_end;
    return true;
}

} // namespace indeo4_detail

// ============================================================================
// Indeo4VideoDecoder (implements media::VideoDecoder + direct ARGB fast path)
// ============================================================================
#ifndef MEDIA_VIDEO_DECODER_BASE_DEFINED
#define MEDIA_VIDEO_DECODER_BASE_DEFINED
class VideoDecoder {
public:
    virtual ~VideoDecoder() = default;
    virtual bool open(const StreamInfo& stream) = 0;
    virtual bool decode(const Packet& pkt, VideoFrame& out) = 0;
    virtual void reset() {}
};
#endif

class Indeo4VideoDecoder final : public VideoDecoder {
public:
    static constexpr uint32_t kMaxDim = 2048;
    static constexpr size_t kMaxPacketBytes = 16u * 1024u * 1024u;

    Indeo4VideoDecoder() { reset(); }

    bool open(const StreamInfo& stream) override {
        if (stream.codec != CodecId::Indeo4) return false;
        return open(stream.width, stream.height);
    }

    bool open(uint32_t width, uint32_t height) {
        reset();
        if (width > kMaxDim || height > kMaxDim) return false;
        expected_w_ = width;
        expected_h_ = height;
        opened_ = true;
        return true;
    }

    void reset() override {
        using namespace indeo4_detail;
        for (int i = 0; i < 9; ++i) rvmaps_[i] = kStdRunValueTables[i];
        pic_conf_ = {};
        for (auto& p : planes_) p = {};
        mb_cb_ = {};
        blk_cb_ = {};
        frame_type_ = FrameType::Invalid;
        prev_frame_type_ = FrameType::Invalid;
        dst_buf_ = 0;
        ref_buf_ = 1;
        b_ref_buf_ = 3;
        has_transp_ = false;
        uses_tiling_ = false;
        is_scalable_ = false;
        rvmap_sel_ = 8;
        pic_glob_quant_ = 0;
        has_deferred_ = false;
        deferred_ = {};
        current_ = {};
        has_current_ = false;
        damaged_ = false;
    }

    bool decode(const Packet& pkt, VideoFrame& out) override {
        if (!decode_packet(pkt.data.data(), pkt.data.size())) return false;
        if (!has_current_) return false;
        out.width = current_.width;
        out.height = current_.height;
        out.format = PixelFormat::Rgba8;
        out.pts_us = pkt.pts_us;
        out.duration_us = pkt.duration_us;
        out.rgba.resize(static_cast<size_t>(current_.width) * current_.height * 4u);
        convert_to_rgba(current_, out.rgba.data());
        return true;
    }

    // Direct 0xAARRGGBB output for Video-for-Windows / WinG consumers (no intermediate buffer).
    // Returns true on valid packets (including repeat/NULL frames that leave pixels intact).
    bool decode_argb(const uint8_t* packet, size_t size, uint32_t* argb_out) {
        if (!argb_out) return false;
        bool produced = false;
        if (!decode_packet_internal(packet, size, produced)) return false;
        if (!produced) return true;
        convert_to_argb(current_, argb_out);
        return true;
    }

    bool has_frame() const { return has_current_; }
    uint32_t width() const { return current_.width; }
    uint32_t height() const { return current_.height; }

private:
    using BitReader = indeo4_detail::LsbBitReader;
    using FrameType = indeo4_detail::FrameType;
    using Band = indeo4_detail::Band;
    using Tile = indeo4_detail::Tile;
    using Macroblock = indeo4_detail::Macroblock;

    static int parse_plane_subdivision(BitReader& br) {
        const uint32_t code = br.read(2);
        if (br.overrun()) return 0;
        if (code == 3u) return 1;
        if (code == 2u) {
            for (int i = 0; i < 4; ++i)
                if (br.read(2) != 3u || br.overrun()) return 0;
            return 4;
        }
        return 0;
    }

    bool init_planes(const indeo4_detail::PictureConfig& cfg) {
        const uint32_t w_aligned = (cfg.width + 15u) & ~15u;
        const uint32_t h_aligned = (cfg.height + 15u) & ~15u;
        const uint32_t cw_aligned = ((cfg.chroma_width + 15u) & ~15u);
        const uint32_t ch_aligned = ((cfg.chroma_height + 15u) & ~15u);
        if (w_aligned == 0 || h_aligned == 0 || w_aligned > kMaxDim || h_aligned > kMaxDim)
            return false;

        for (int p = 0; p < 3; ++p) {
            auto& pl = planes_[p];
            pl.width = (p == 0) ? cfg.width : cfg.chroma_width;
            pl.height = (p == 0) ? cfg.height : cfg.chroma_height;
            pl.num_bands = (p == 0) ? cfg.luma_bands : cfg.chroma_bands;
            pl.bands.assign(pl.num_bands, Band{});

            const uint32_t base_w = (p == 0) ? w_aligned : cw_aligned;
            const uint32_t base_h = (p == 0) ? h_aligned : ch_aligned;
            const uint32_t b_width = (pl.num_bands == 1) ? base_w : ((base_w + 1u) >> 1);
            const uint32_t b_height = (pl.num_bands == 1) ? base_h : ((base_h + 1u) >> 1);
            const uint32_t pitch = (b_width + 15u) & ~15u;
            const uint32_t aheight = (b_height + 15u) & ~15u;
            const size_t buf_elems = static_cast<size_t>(pitch) * aheight;
            if (buf_elems == 0 || buf_elems > 8u * 1024u * 1024u) return false;

            for (uint8_t b = 0; b < pl.num_bands; ++b) {
                Band& band = pl.bands[b];
                band.plane = static_cast<uint8_t>(p);
                band.band_num = b;
                band.width = (pl.num_bands == 1) ? pl.width : ((pl.width + 1u) >> 1);
                band.height = (pl.num_bands == 1) ? pl.height : ((pl.height + 1u) >> 1);
                band.aheight = aheight;
                band.pitch = pitch;
                band.mb_size = (p == 0) ? (is_scalable_ ? 8u : 16u) : 4u;
                band.blk_size = (p == 0) ? 8u : 4u;
                for (int k = 0; k < 4; ++k) band.bufs[k].assign(buf_elems, 0);
            }
        }
        return true;
    }

    bool init_tiles(uint32_t tile_w, uint32_t tile_h) {
        if (tile_w == 0 || tile_h == 0) return false;
        for (int p = 0; p < 3; ++p) {
            uint32_t tw = (p == 0) ? tile_w : ((tile_w + 3u) >> 2);
            uint32_t th = (p == 0) ? tile_h : ((tile_h + 3u) >> 2);
            if (planes_[p].num_bands == 4) {
                tw = (tw + 1u) >> 1;
                th = (th + 1u) >> 1;
            }
            if (tw == 0) tw = 1;
            if (th == 0) th = 1;

            for (uint8_t b = 0; b < planes_[p].num_bands; ++b) {
                Band& band = planes_[p].bands[b];
                const uint32_t x_tiles = (band.width + tw - 1u) / tw;
                const uint32_t y_tiles = (band.height + th - 1u) / th;
                if (x_tiles == 0 || y_tiles == 0 || static_cast<uint64_t>(x_tiles) * y_tiles > 65536u)
                    return false;
                band.num_tiles = x_tiles * y_tiles;
                band.tiles.assign(band.num_tiles, Tile{});

                uint32_t idx = 0;
                for (uint32_t y = 0; y < band.height; y += th) {
                    for (uint32_t x = 0; x < band.width; x += tw) {
                        Tile& t = band.tiles[idx];
                        t.xpos = x;
                        t.ypos = y;
                        t.width = std::min(band.width - x, tw);
                        t.height = std::min(band.height - y, th);
                        const uint32_t mb_cols = (t.width + band.mb_size - 1u) / band.mb_size;
                        const uint32_t mb_rows = (t.height + band.mb_size - 1u) / band.mb_size;
                        t.num_mbs = mb_cols * mb_rows;
                        t.mbs.assign(t.num_mbs, Macroblock{});
                        if (p == 0 && b == 0) {
                            t.ref_mbs = nullptr;
                        } else if (idx < planes_[0].bands[0].tiles.size()) {
                            t.ref_mbs = &planes_[0].bands[0].tiles[idx].mbs;
                        } else {
                            t.ref_mbs = nullptr;
                        }
                        ++idx;
                    }
                }
            }
        }
        return true;
    }

    bool parse_picture_header(BitReader& br) {
        using namespace indeo4_detail;
        if (br.read(18) != 0x3FFF8u || br.overrun()) return false;

        prev_frame_type_ = frame_type_;
        const uint32_t ft = br.read(3);
        if (br.overrun() || ft >= 7u) return false;
        frame_type_ = static_cast<FrameType>(ft);

        has_transp_ = br.bit() != 0;
        if (br.bit() != 0) return false; // reserved sync bit must be 0
        if (br.bit() != 0) (void)br.read(24); // optional data_size
        if (br.overrun()) return false;

        if (frame_type_ == FrameType::NullFirst || frame_type_ == FrameType::NullLast)
            return true;

        if (br.bit() != 0) return false; // password-protected clips unsupported

        PictureConfig cfg{};
        const uint32_t size_idx = br.read(3);
        if (size_idx == 7u) {
            cfg.height = br.read(16);
            cfg.width = br.read(16);
        } else {
            cfg.width = kStdDimensions[size_idx].width;
            cfg.height = kStdDimensions[size_idx].height;
        }
        if (br.overrun() || cfg.width == 0 || cfg.height == 0 ||
            cfg.width > kMaxDim || cfg.height > kMaxDim)
            return false;
        if ((expected_w_ && cfg.width != expected_w_) || (expected_h_ && cfg.height != expected_h_))
            return false;

        uses_tiling_ = br.bit() != 0;
        if (uses_tiling_) {
            cfg.tile_height = tile_dim_from_factor(cfg.height, br.read(4));
            cfg.tile_width = tile_dim_from_factor(cfg.width, br.read(4));
        } else {
            cfg.tile_height = cfg.height;
            cfg.tile_width = cfg.width;
        }

        if (br.read(2) != 0u) return false; // only YVU9 (4:1:0)
        cfg.chroma_height = (cfg.height + 3u) >> 2;
        cfg.chroma_width = (cfg.width + 3u) >> 2;

        const int luma_bands = parse_plane_subdivision(br);
        const int chroma_bands = luma_bands ? parse_plane_subdivision(br) : 0;
        if (br.overrun() || luma_bands == 0 || chroma_bands == 0) return false;
        cfg.luma_bands = static_cast<uint8_t>(luma_bands);
        cfg.chroma_bands = static_cast<uint8_t>(chroma_bands);

        is_scalable_ = (cfg.luma_bands != 1 || cfg.chroma_bands != 1);
        if (is_scalable_ && (cfg.luma_bands != 4 || cfg.chroma_bands != 1)) return false;

        if (!(cfg == pic_conf_)) {
            if (!init_planes(cfg) || !init_tiles(cfg.tile_width, cfg.tile_height)) {
                pic_conf_ = {};
                return false;
            }
            pic_conf_ = cfg;
        }

        if (br.bit()) (void)br.read(20); // frame_num
        if (br.bit()) br.skip(8);        // decTimeEst
        if (br.overrun()) return false;

        if (!parse_codebook(br, br.bit() != 0, false, mb_cb_) ||
            !parse_codebook(br, br.bit() != 0, true, blk_cb_))
            return false;

        rvmap_sel_ = static_cast<uint8_t>(br.bit() ? br.read(3) : 8u);
        (void)br.bit(); // in_imf
        in_q_ = br.bit() != 0;
        pic_glob_quant_ = static_cast<uint8_t>(br.read(5));
        if (br.bit()) br.skip(3);  // unknown1
        if (br.bit()) br.skip(16); // checksum

        while (br.bit()) {
            if (br.bits_left() < 10) return false;
            br.skip(8);
        }
        (void)br.bit(); // bad blocks flag
        br.align_byte();
        return !br.overrun();
    }

    bool parse_band_header(BitReader& br, Band& band) {
        using namespace indeo4_detail;
        const uint32_t plane = br.read(2);
        const uint32_t bnum = br.read(4);
        if (br.overrun() || plane != band.plane || bnum != band.band_num) return false;

        band.is_empty = br.bit() != 0;
        if (!band.is_empty) {
            const uint8_t old_blk_size = band.blk_size;
            const uint8_t old_mb_size = band.mb_size;
            if (br.bit()) br.skip(16); // header size

            const uint32_t hp = br.read(2);
            if (br.overrun() || hp >= 2u) return false;
            band.is_halfpel = static_cast<uint8_t>(hp);

            band.checksum_present = br.bit() != 0;
            if (band.checksum_present) band.checksum = static_cast<uint16_t>(br.read(16));

            const uint32_t sz_idx = br.read(2);
            if (br.overrun() || sz_idx == 3u) return false;
            band.mb_size = static_cast<uint8_t>(16u >> sz_idx);
            band.blk_size = static_cast<uint8_t>(8u >> (sz_idx >> 1u));
            if (band.mb_size != old_mb_size) {
                for (Tile& t : band.tiles) {
                    const uint32_t cols = (t.width + band.mb_size - 1u) / band.mb_size;
                    const uint32_t rows = (t.height + band.mb_size - 1u) / band.mb_size;
                    t.num_mbs = cols * rows;
                    t.mbs.assign(t.num_mbs, Macroblock{});
                }
            }

            band.inherit_mv = br.bit() != 0;
            band.inherit_qdelta = br.bit() != 0;
            band.glob_quant = static_cast<uint8_t>(br.read(5));

            if (!br.bit() || frame_type_ == FrameType::Intra) {
                const uint32_t tid = br.read(5);
                if (br.overrun() || tid >= 18u || kTransformTable[tid].kind == TransformKind::Invalid)
                    return false;
                const auto& td = kTransformTable[tid];
                if (td.blk_size != band.blk_size) return false;
                band.transform = td.kind;
                band.is_2d_trans = td.is_2d;
                band.transform_size = td.blk_size;

                const uint32_t scan_idx = br.read(4);
                if (br.overrun() || scan_idx >= 15u) return false;
                const uint8_t expected_blk = (scan_idx > 4u && scan_idx < 10u) ? 4u : 8u;
                if (band.blk_size != expected_blk) return false;
                band.scan = kScanTables[scan_idx];
                band.scan_size = band.blk_size;

                const uint32_t qmat = br.read(5);
                if (br.overrun() || qmat >= 22u) return false;
                band.quant_mat = static_cast<uint8_t>(qmat);
            } else {
                if (old_blk_size != band.blk_size) return false;
            }

            if (kQuantIndexMap[band.quant_mat] > 4u && band.blk_size == 4u) return false;
            if (band.scan_size != band.blk_size || band.transform_size != band.blk_size) return false;

            if (!br.bit()) {
                band.blk_cb.active = blk_cb_.active;
            } else {
                if (!parse_codebook(br, true, true, band.blk_cb)) return false;
            }

            band.rvmap_sel = static_cast<uint8_t>(br.bit() ? br.read(3) : 8u);
            band.num_corr = 0;
            if (br.bit()) {
                const uint32_t nc = br.read(8);
                if (br.overrun() || nc > 61u) return false;
                band.num_corr = static_cast<uint8_t>(nc);
                for (uint32_t i = 0; i < nc * 2u; ++i)
                    band.corr[i] = static_cast<uint8_t>(br.read(8));
            }
        }

        const uint8_t qidx = kQuantIndexMap[band.quant_mat];
        if (band.blk_size == 8u) {
            band.intra_base = kQuant8x8Intra[qidx];
            band.inter_base = kQuant8x8Inter[qidx];
        } else {
            band.intra_base = kQuant4x4Intra[qidx];
            band.inter_base = kQuant4x4Inter[qidx];
        }

        br.align_byte();
        if (br.overrun()) return false;
        if (!band.is_empty && (!band.scan || !band.blk_cb.active)) return false;
        return true;
    }

    bool parse_mb_info(BitReader& br, Band& band, Tile& tile) {
        using namespace indeo4_detail;
        const bool is_intra = (frame_type_ == FrameType::Intra || frame_type_ == FrameType::Intra1);
        const uint32_t blks_per_mb = (band.mb_size != band.blk_size) ? 4u : 1u;
        const uint32_t mb_type_bits = (frame_type_ == FrameType::Bidir) ? 2u : 1u;
        const uint32_t mv_scale = (planes_[0].bands[0].mb_size > band.mb_size)
                                      ? static_cast<uint32_t>(planes_[0].bands[0].mb_size / band.mb_size)
                                      : 0u;
        uint32_t mv_shift = 0;
        if (mv_scale == 2u) mv_shift = 1u;
        else if (mv_scale == 4u) mv_shift = 2u;

        int32_t mv_x = 0, mv_y = 0;
        uint32_t offs = tile.ypos * band.pitch + tile.xpos;
        const uint32_t row_step = band.mb_size * band.pitch;

        size_t mb_idx = 0;
        const auto* ref_vec = (band.inherit_mv || band.inherit_qdelta) ? tile.ref_mbs : nullptr;
        const size_t ref_count = ref_vec ? ref_vec->size() : 0;
        const size_t buf_elems = band.bufs[0].size();

        for (uint32_t y = tile.ypos; y < tile.ypos + tile.height; y += band.mb_size) {
            uint32_t mb_offset = offs;
            for (uint32_t x = tile.xpos; x < tile.xpos + tile.width; x += band.mb_size) {
                if (mb_idx >= tile.mbs.size() || br.bits_left() < 1) return false;
                Macroblock& mb = tile.mbs[mb_idx];
                const Macroblock* ref_mb = (ref_vec && mb_idx < ref_count) ? &(*ref_vec)[mb_idx] : nullptr;

                mb.xpos = x;
                mb.ypos = y;
                mb.buf_offs = mb_offset;
                mb.mv_x = mb.mv_y = mb.b_mv_x = mb.b_mv_y = 0;
                mb.q_delta = 0;

                if (br.bit()) { // empty macroblock
                    mb.type = is_intra ? 0u : 1u;
                    mb.cbp = 0;
                    if (!is_intra && band.inherit_mv && ref_mb) {
                        if (mv_shift) {
                            mb.mv_x = static_cast<int16_t>(scale_mv(ref_mb->mv_x, mv_shift));
                            mb.mv_y = static_cast<int16_t>(scale_mv(ref_mb->mv_y, mv_shift));
                        } else {
                            mb.mv_x = ref_mb->mv_x;
                            mb.mv_y = ref_mb->mv_y;
                        }
                    }
                    if (band.inherit_qdelta && ref_mb) mb.q_delta = ref_mb->q_delta;
                } else {
                    if (is_intra) {
                        mb.type = 0;
                        mb.cbp = static_cast<uint8_t>(br.read(blks_per_mb));
                    } else {
                        if (band.inherit_mv) {
                            if (!ref_mb) return false;
                            mb.type = ref_mb->type;
                        } else {
                            mb.type = static_cast<uint8_t>(br.read(mb_type_bits));
                        }
                        mb.cbp = static_cast<uint8_t>(br.read(blks_per_mb));
                    }
                    if (br.overrun()) return false;

                    if (band.inherit_qdelta) {
                        if (ref_mb) mb.q_delta = ref_mb->q_delta;
                    } else if (mb.cbp || (!band.plane && !band.band_num && in_q_)) {
                        if (!mb_cb_.active) return false;
                        const int qd = mb_cb_.active->decode(br);
                        if (qd < 0) return false;
                        mb.q_delta = static_cast<int8_t>(zigzag_signed(qd));
                    }

                    if (mb.type != 0) {
                        if (band.inherit_mv) {
                            if (ref_mb) {
                                if (mv_shift) {
                                    mb.mv_x = static_cast<int16_t>(scale_mv(ref_mb->mv_x, mv_shift));
                                    mb.mv_y = static_cast<int16_t>(scale_mv(ref_mb->mv_y, mv_shift));
                                    mb.b_mv_x = static_cast<int16_t>(scale_mv(ref_mb->b_mv_x, mv_shift));
                                    mb.b_mv_y = static_cast<int16_t>(scale_mv(ref_mb->b_mv_y, mv_shift));
                                } else {
                                    mb.mv_x = ref_mb->mv_x;
                                    mb.mv_y = ref_mb->mv_y;
                                    mb.b_mv_x = ref_mb->b_mv_x;
                                    mb.b_mv_y = ref_mb->b_mv_y;
                                }
                            }
                        } else {
                            if (!mb_cb_.active) return false;
                            const int dy = mb_cb_.active->decode(br);
                            const int dx = mb_cb_.active->decode(br);
                            if (dy < 0 || dx < 0) return false;
                            mv_y += zigzag_signed(dy);
                            mv_x += zigzag_signed(dx);
                            mb.mv_x = static_cast<int16_t>(mv_x);
                            mb.mv_y = static_cast<int16_t>(mv_y);
                            if (mb.type == 3) {
                                const int bdy = mb_cb_.active->decode(br);
                                const int bdx = mb_cb_.active->decode(br);
                                if (bdy < 0 || bdx < 0) return false;
                                mv_y += zigzag_signed(bdy);
                                mv_x += zigzag_signed(bdx);
                                mb.b_mv_x = static_cast<int16_t>(-mv_x);
                                mb.b_mv_y = static_cast<int16_t>(-mv_y);
                            }
                        }
                        if (mb.type == 2 && !band.inherit_mv) {
                            mb.b_mv_x = static_cast<int16_t>(-mb.mv_x);
                            mb.b_mv_y = static_cast<int16_t>(-mb.mv_y);
                            mb.mv_x = 0;
                            mb.mv_y = 0;
                        }
                    }
                }

                // Bounds-check motion vectors (both forward and backward, including half-pel +1).
                auto check_mv = [&](int16_t mx, int16_t my) -> bool {
                    const int s = band.is_halfpel;
                    const int64_t x0 = static_cast<int64_t>(x) + (mx >> s);
                    const int64_t y0 = static_cast<int64_t>(y) + (my >> s);
                    const int64_t x1 = static_cast<int64_t>(x) + ((mx + s) >> s) + band.mb_size - 1;
                    const int64_t y1 = static_cast<int64_t>(y) + ((my + s) >> s) + band.mb_size - 1;
                    if (x0 < 0 || y0 < 0) return false;
                    const int64_t start = y0 * static_cast<int64_t>(band.pitch) + x0;
                    const int64_t end = y1 * static_cast<int64_t>(band.pitch) + x1;
                    return start >= 0 && end >= 0 && static_cast<size_t>(end) < buf_elems;
                };
                if (mb.type == 1 || mb.type == 3) {
                    if (!check_mv(mb.mv_x, mb.mv_y)) return false;
                }
                if (mb.type == 2 || mb.type == 3) {
                    if (!check_mv(mb.b_mv_x, mb.b_mv_y)) return false;
                }

                ++mb_idx;
                mb_offset += band.mb_size;
            }
            offs += row_step;
        }
        br.align_byte();
        return !br.overrun();
    }

    int fwd_ref_idx() const {
        return frame_type_ == FrameType::Bidir ? b_ref_buf_ : ref_buf_;
    }

    int bwd_ref_idx() const {
        return frame_type_ == FrameType::Bidir ? ref_buf_ : b_ref_buf_;
    }

    template <bool AddDelta>
    bool apply_mc(const Band& band, uint32_t offs,
                  int32_t mv_x, int32_t mv_y, int32_t b_mv_x, int32_t b_mv_y,
                  int mc_type, int mc_type2) {
        using namespace indeo4_detail;
        const int16_t* ref1 = band.bufs[fwd_ref_idx()].data();
        const int16_t* ref2 = band.bufs[bwd_ref_idx()].data();
        int16_t* dst = const_cast<int16_t*>(band.bufs[dst_buf_].data());
        const size_t total = band.bufs[0].size();
        const ptrdiff_t pitch = static_cast<ptrdiff_t>(band.pitch);
        const int blk = band.blk_size;
        const int64_t dst_end = static_cast<int64_t>(offs) + static_cast<int64_t>(blk - 1) * pitch + (blk - 1);
        if (dst_end < 0 || static_cast<size_t>(dst_end) >= total) return false;

        int64_t roff1 = 0, roff2 = 0;
        if (mc_type >= 0) {
            const int64_t extra = ((mc_type > 1) ? pitch : 0) + (mc_type & 1);
            roff1 = static_cast<int64_t>(offs) + static_cast<int64_t>(mv_y) * pitch + mv_x;
            const int64_t rend = roff1 + static_cast<int64_t>(blk - 1) * pitch + (blk - 1) + extra;
            if (roff1 < 0 || rend < 0 || static_cast<size_t>(rend) >= total) return false;
        }
        if (mc_type2 >= 0) {
            const int64_t extra = ((mc_type2 > 1) ? pitch : 0) + (mc_type2 & 1);
            roff2 = static_cast<int64_t>(offs) + static_cast<int64_t>(b_mv_y) * pitch + b_mv_x;
            const int64_t rend = roff2 + static_cast<int64_t>(blk - 1) * pitch + (blk - 1) + extra;
            if (roff2 < 0 || rend < 0 || static_cast<size_t>(rend) >= total) return false;
        }

        if (blk == 8) {
            if (mc_type >= 0 && mc_type2 < 0)
                mc_block<8, AddDelta>(dst + offs, pitch, ref1 + roff1, pitch, mc_type);
            else if (mc_type < 0 && mc_type2 >= 0)
                mc_block<8, AddDelta>(dst + offs, pitch, ref2 + roff2, pitch, mc_type2);
            else if (mc_type >= 0 && mc_type2 >= 0)
                mc_block_bidir<8, AddDelta>(dst + offs, pitch, ref1 + roff1, mc_type, ref2 + roff2, mc_type2);
        } else {
            if (mc_type >= 0 && mc_type2 < 0)
                mc_block<4, AddDelta>(dst + offs, pitch, ref1 + roff1, pitch, mc_type);
            else if (mc_type < 0 && mc_type2 >= 0)
                mc_block<4, AddDelta>(dst + offs, pitch, ref2 + roff2, pitch, mc_type2);
            else if (mc_type >= 0 && mc_type2 >= 0)
                mc_block_bidir<4, AddDelta>(dst + offs, pitch, ref1 + roff1, mc_type, ref2 + roff2, mc_type2);
        }
        return true;
    }

    bool decode_coded_block(BitReader& br, Band& band, uint32_t offs,
                            bool is_intra, uint32_t quant,
                            int32_t mv_x, int32_t mv_y, int32_t b_mv_x, int32_t b_mv_y,
                            int mc_type, int mc_type2, int32_t& prev_dc) {
        using namespace indeo4_detail;
        const uint32_t blk_size = band.blk_size;
        const uint32_t num_coeffs = blk_size * blk_size;
        const uint32_t col_mask = blk_size - 1u;
        const uint16_t* base_tab = is_intra ? band.intra_base : band.inter_base;
        const auto& rvmap = rvmaps_[band.rvmap_sel];

        int32_t coeffs[64]{};
        uint8_t col_flags[8]{};
        int32_t scan_pos = -1;
        uint32_t coeff_count = 0;

        while (true) {
            const int sym = band.blk_cb.active->decode(br);
            if (sym < 0) return false;
            if (static_cast<uint8_t>(sym) == rvmap.eob_symbol) break;

            int32_t run = 0;
            int32_t val = 0;
            if (static_cast<uint8_t>(sym) == rvmap.esc_symbol) {
                const int r = band.blk_cb.active->decode(br);
                const int lo = band.blk_cb.active->decode(br);
                const int hi = band.blk_cb.active->decode(br);
                if (r < 0 || lo < 0 || hi < 0) return false;
                run = r + 1;
                val = zigzag_signed((hi << 6) | lo);
            } else {
                run = rvmap.run[sym];
                val = rvmap.val[sym];
            }

            scan_pos += run;
            if (scan_pos < 0 || static_cast<uint32_t>(scan_pos) >= num_coeffs) return false;

            const uint8_t pos = band.scan[scan_pos];
            const int32_t q = (static_cast<int32_t>(base_tab[pos]) * static_cast<int32_t>(quant)) >> 9;
            if (q > 1) {
                const int32_t sign = (val > 0) ? 1 : -1;
                val = val * q + sign * (((q ^ 1) - 1) >> 1);
            }
            coeffs[pos] = val;
            col_flags[pos & col_mask] |= (val != 0) ? 1u : 0u;
            ++coeff_count;
        }

        if (is_intra && band.is_2d_trans) {
            const int64_t next_dc = static_cast<int64_t>(prev_dc) + static_cast<int64_t>(coeffs[0]);
            prev_dc = static_cast<int32_t>(std::clamp<int64_t>(next_dc, -1048576, 1048576));
            coeffs[0] = prev_dc;
            col_flags[0] |= (prev_dc != 0) ? 1u : 0u;
        }

        const size_t buf_total = band.bufs[dst_buf_].size();
        const size_t need_end = static_cast<size_t>(offs) + static_cast<size_t>(blk_size - 1u) * band.pitch + blk_size;
        if (blk_size == 0 || band.pitch < blk_size || need_end > buf_total) return false;

        int16_t* dst = band.bufs[dst_buf_].data() + offs;
        const ptrdiff_t pitch = static_cast<ptrdiff_t>(band.pitch);
        if (band.is_2d_trans && coeff_count <= 1 && coeffs[0] != 0 &&
            (coeff_count == 0 || scan_pos == 0)) {
            apply_dc_transform(band.transform, coeffs[0], dst, pitch);
        } else if (coeff_count == 0 && (!is_intra || prev_dc == 0)) {
            for (uint32_t r = 0; r < blk_size; ++r)
                std::memset(dst + r * pitch, 0, blk_size * sizeof(int16_t));
        } else {
            apply_transform(band.transform, coeffs, dst, pitch, col_flags);
        }

        if (!is_intra) {
            if (!apply_mc<true>(band, offs, mv_x, mv_y, b_mv_x, b_mv_y, mc_type, mc_type2))
                return false;
        }
        return true;
    }

    bool decode_tile_blocks(BitReader& br, Band& band, Tile& tile) {
        const uint32_t blk_size = band.blk_size;
        const uint32_t blks_per_mb = (band.mb_size != blk_size) ? 4u : 1u;
        const uint32_t pitch = band.pitch;
        const uint32_t blk_offs[4] = {0, blk_size, blk_size * pitch, blk_size * pitch + blk_size};
        int32_t prev_dc = 0;

        for (const Macroblock& mb : tile.mbs) {
            const bool is_intra = (mb.type == 0);
            int32_t quant = static_cast<int32_t>(band.glob_quant) + static_cast<int32_t>(mb.q_delta);
            quant = std::clamp(quant, 0, 31);

            int32_t mv_x = mb.mv_x, mv_y = mb.mv_y;
            int32_t b_mv_x = mb.b_mv_x, b_mv_y = mb.b_mv_y;
            int mc_type = 0, mc_type2 = -1;
            if (!is_intra) {
                if (band.is_halfpel) {
                    mc_type = ((mv_y & 1) << 1) | (mv_x & 1);
                    mc_type2 = ((b_mv_y & 1) << 1) | (b_mv_x & 1);
                    mv_x >>= 1;
                    mv_y >>= 1;
                    b_mv_x >>= 1;
                    b_mv_y >>= 1;
                } else {
                    mc_type = 0;
                    mc_type2 = 0;
                }
                if (mb.type == 1) mc_type2 = -1;
                else if (mb.type == 2) mc_type = -1;
            }

            uint8_t cbp = mb.cbp;
            for (uint32_t b = 0; b < blks_per_mb; ++b, cbp >>= 1) {
                const uint32_t offs = mb.buf_offs + blk_offs[b];
                if (cbp & 1u) {
                    if (!decode_coded_block(br, band, offs, is_intra, static_cast<uint32_t>(quant),
                                            mv_x, mv_y, b_mv_x, b_mv_y, mc_type, mc_type2, prev_dc))
                        return false;
                } else if (is_intra) {
                    int16_t* dst = band.bufs[dst_buf_].data() + offs;
                    if (band.is_2d_trans) {
                        indeo4_detail::apply_dc_transform(band.transform, prev_dc, dst, static_cast<ptrdiff_t>(pitch));
                    } else {
                        for (uint32_t r = 0; r < blk_size; ++r)
                            std::memset(dst + r * pitch, 0, blk_size * sizeof(int16_t));
                    }
                } else {
                    if (!apply_mc<false>(band, offs, mv_x, mv_y, b_mv_x, b_mv_y, mc_type, mc_type2))
                        return false;
                }
            }
        }
        br.align_byte();
        return !br.overrun();
    }

    bool fill_empty_tile(Band& band, const Tile& tile) {
        const uint32_t blk_size = band.blk_size;
        const uint32_t pitch = band.pitch;
        const bool is_intra = (frame_type_ == FrameType::Intra || frame_type_ == FrameType::Intra1);
        const bool need_mc = !is_intra && band.inherit_mv && tile.ref_mbs != nullptr;
        const uint32_t mv_scale = (planes_[0].bands[0].mb_size > band.mb_size)
                                      ? static_cast<uint32_t>(planes_[0].bands[0].mb_size / band.mb_size)
                                      : 0u;
        uint32_t mv_shift = 0;
        if (mv_scale == 2u) mv_shift = 1u;
        else if (mv_scale == 4u) mv_shift = 2u;

        if (!need_mc) {
            int16_t* dst = band.bufs[dst_buf_].data();
            const int16_t* ref = band.bufs[fwd_ref_idx()].data();
            for (uint32_t y = tile.ypos; y < tile.ypos + tile.height; ++y) {
                if (is_intra) {
                    std::memset(dst + y * pitch + tile.xpos, 0, tile.width * sizeof(int16_t));
                } else {
                    std::memcpy(dst + y * pitch + tile.xpos, ref + y * pitch + tile.xpos,
                                tile.width * sizeof(int16_t));
                }
            }
            return true;
        }

        const uint32_t blks_per_mb = (band.mb_size != blk_size) ? 4u : 1u;
        const uint32_t blk_offs[4] = {0, blk_size, blk_size * pitch, blk_size * pitch + blk_size};
        size_t mb_idx = 0;
        for (uint32_t y = tile.ypos; y < tile.ypos + tile.height; y += band.mb_size) {
            for (uint32_t x = tile.xpos; x < tile.xpos + tile.width; x += band.mb_size) {
                if (mb_idx >= tile.ref_mbs->size()) return false;
                const Macroblock& ref_mb = (*tile.ref_mbs)[mb_idx++];
                int32_t mx = mv_shift ? indeo4_detail::scale_mv(ref_mb.mv_x, mv_shift) : ref_mb.mv_x;
                int32_t my = mv_shift ? indeo4_detail::scale_mv(ref_mb.mv_y, mv_shift) : ref_mb.mv_y;
                int mc_type = 0;
                if (band.is_halfpel) {
                    mc_type = ((my & 1) << 1) | (mx & 1);
                    mx >>= 1;
                    my >>= 1;
                }
                const uint32_t base = y * pitch + x;
                for (uint32_t b = 0; b < blks_per_mb; ++b) {
                    if (!apply_mc<false>(band, base + blk_offs[b], mx, my, 0, 0, mc_type, -1))
                        return false;
                }
            }
        }
        return true;
    }

    bool decode_band(BitReader& br, Band& band) {
        if (!parse_band_header(br, band)) return false;

        if (band.is_empty) {
            if (frame_type_ == FrameType::Intra || frame_type_ == FrameType::Intra1) {
                std::fill(band.bufs[dst_buf_].begin(), band.bufs[dst_buf_].end(), int16_t{0});
            } else {
                band.bufs[dst_buf_] = band.bufs[fwd_ref_idx()];
            }
            return true;
        }

        // Apply temporary RVMAP probability swaps with RAII undo on exit.
        auto& rvmap = rvmaps_[band.rvmap_sel];
        auto swap_rvmap = [&](bool forward) {
            for (int k = 0; k < band.num_corr; ++k) {
                const int i = forward ? k : (band.num_corr - 1 - k);
                const uint8_t a = band.corr[i * 2];
                const uint8_t b = band.corr[i * 2 + 1];
                std::swap(rvmap.run[a], rvmap.run[b]);
                std::swap(rvmap.val[a], rvmap.val[b]);
                if (rvmap.eob_symbol == a) rvmap.eob_symbol = b;
                else if (rvmap.eob_symbol == b) rvmap.eob_symbol = a;
                if (rvmap.esc_symbol == a) rvmap.esc_symbol = b;
                else if (rvmap.esc_symbol == b) rvmap.esc_symbol = a;
            }
        };
        swap_rvmap(true);
        struct RvUndo {
            decltype(swap_rvmap)& fn;
            ~RvUndo() { fn(false); }
        } undo{swap_rvmap};

        for (Tile& tile : band.tiles) {
            const size_t tile_start = br.bit_pos();
            tile.is_empty = br.bit() != 0;
            if (br.overrun()) return false;
            if (tile.is_empty) {
                if (!fill_empty_tile(band, tile)) return false;
                tile.data_size = 0;
                continue;
            }

            tile.data_size = indeo4_detail::decode_tile_size(br);
            if (br.overrun()) return false;
            if (tile.data_size) {
                const size_t consumed = (br.bit_pos() - tile_start) >> 3;
                if (tile.data_size < consumed ||
                    tile_start + static_cast<size_t>(tile.data_size) * 8u > br.total_bits())
                    return false;
            }

            if (!parse_mb_info(br, band, tile)) return false;
            if (!decode_tile_blocks(br, band, tile)) return false;

            if (tile.data_size) {
                const size_t target_bit = tile_start + static_cast<size_t>(tile.data_size) * 8u;
                if (br.bit_pos() > target_bit) return false;
                if (br.bit_pos() < target_bit) br.seek_bit(target_bit);
            }
        }
        br.align_byte();
        return !br.overrun();
    }

    void rotate_buffers() {
        const bool prev_ref = indeo4_detail::is_reference_frame(prev_frame_type_);
        const bool cur_ref = indeo4_detail::is_reference_frame(frame_type_);
        if (prev_ref && cur_ref) {
            std::swap(dst_buf_, ref_buf_);
        } else if (prev_ref) {
            std::swap(ref_buf_, b_ref_buf_);
            std::swap(dst_buf_, ref_buf_);
        }
    }

    void build_yuv_frame(indeo4_detail::YuvFrame& dst) const {
        dst.width = pic_conf_.width;
        dst.height = pic_conf_.height;
        dst.y_stride = (dst.width + 15u) & ~15u;
        dst.c_stride = ((pic_conf_.chroma_width + 15u) & ~15u);
        dst.y.assign(static_cast<size_t>(dst.y_stride) * dst.height, 128u);
        dst.u.assign(static_cast<size_t>(dst.c_stride) * pic_conf_.chroma_height, 128u);
        dst.v.assign(static_cast<size_t>(dst.c_stride) * pic_conf_.chroma_height, 128u);
        dst.has_alpha = false;
        dst.alpha.clear();

        // Plane 0: Y (1-band or 4-band Haar wavelet)
        if (planes_[0].num_bands == 4) {
            indeo4_detail::recompose_haar_4band(
                planes_[0].bands[0].bufs[dst_buf_].data(),
                planes_[0].bands[1].bufs[dst_buf_].data(),
                planes_[0].bands[2].bufs[dst_buf_].data(),
                planes_[0].bands[3].bufs[dst_buf_].data(),
                static_cast<ptrdiff_t>(planes_[0].bands[0].pitch),
                dst.y.data(), static_cast<ptrdiff_t>(dst.y_stride),
                dst.width, dst.height);
        } else {
            indeo4_detail::output_single_band(
                planes_[0].bands[0].bufs[dst_buf_].data(),
                static_cast<ptrdiff_t>(planes_[0].bands[0].pitch),
                dst.y.data(), static_cast<ptrdiff_t>(dst.y_stride),
                dst.width, dst.height);
        }

        // Indeo 4 stores planes in Y, V, U order (plane 1 = V/Cr, plane 2 = U/Cb).
        indeo4_detail::output_single_band(
            planes_[1].bands[0].bufs[dst_buf_].data(),
            static_cast<ptrdiff_t>(planes_[1].bands[0].pitch),
            dst.v.data(), static_cast<ptrdiff_t>(dst.c_stride),
            pic_conf_.chroma_width, pic_conf_.chroma_height);
        indeo4_detail::output_single_band(
            planes_[2].bands[0].bufs[dst_buf_].data(),
            static_cast<ptrdiff_t>(planes_[2].bands[0].pitch),
            dst.u.data(), static_cast<ptrdiff_t>(dst.c_stride),
            pic_conf_.chroma_width, pic_conf_.chroma_height);
    }

    static void convert_to_rgba(const indeo4_detail::YuvFrame& f, uint8_t* dst) {
        const uint32_t w = f.width, h = f.height;
        const bool has_a = f.has_alpha && f.alpha.size() == static_cast<size_t>(w) * h;
        for (uint32_t y = 0; y < h; ++y) {
            const uint8_t* yp = f.y.data() + static_cast<size_t>(y) * f.y_stride;
            const uint8_t* up = f.u.data() + static_cast<size_t>(y >> 2) * f.c_stride;
            const uint8_t* vp = f.v.data() + static_cast<size_t>(y >> 2) * f.c_stride;
            uint8_t* out = dst + static_cast<size_t>(y) * w * 4u;
            const uint8_t* ap = has_a ? (f.alpha.data() + static_cast<size_t>(y) * w) : nullptr;
            for (uint32_t x = 0; x < w; ++x) {
                yuv_pixel_to_rgba(yp[x], up[x >> 2], vp[x >> 2], ColorSpace::Bt601, out + x * 4u);
                if (ap) out[x * 4u + 3u] = ap[x];
            }
        }
    }

    static void convert_to_argb(const indeo4_detail::YuvFrame& f, uint32_t* dst) {
        const uint32_t w = f.width, h = f.height;
        const bool has_a = f.has_alpha && f.alpha.size() == static_cast<size_t>(w) * h;
        for (uint32_t y = 0; y < h; ++y) {
            const uint8_t* yp = f.y.data() + static_cast<size_t>(y) * f.y_stride;
            const uint8_t* up = f.u.data() + static_cast<size_t>(y >> 2) * f.c_stride;
            const uint8_t* vp = f.v.data() + static_cast<size_t>(y >> 2) * f.c_stride;
            uint32_t* out = dst + static_cast<size_t>(y) * w;
            const uint8_t* ap = has_a ? (f.alpha.data() + static_cast<size_t>(y) * w) : nullptr;
            for (uint32_t x = 0; x < w; ++x) {
                uint8_t rgba[4];
                yuv_pixel_to_rgba(yp[x], up[x >> 2], vp[x >> 2], ColorSpace::Bt601, rgba);
                const uint32_t a = ap ? ap[x] : 255u;
                out[x] = (a << 24) | (static_cast<uint32_t>(rgba[0]) << 16) |
                         (static_cast<uint32_t>(rgba[1]) << 8) | static_cast<uint32_t>(rgba[2]);
            }
        }
    }

    bool decode_single_frame(const uint8_t* data, size_t size, indeo4_detail::YuvFrame& out_yuv,
                             bool& produced, bool allow_embedded) {
        produced = false;
        if (!data || size == 0 || size > kMaxPacketBytes) return false;

        BitReader br;
        br.init(data, size);
        if (!parse_picture_header(br)) return false;

        if (frame_type_ == FrameType::NullFirst) return true;
        if (frame_type_ == FrameType::NullLast) {
            if (has_deferred_) {
                out_yuv = std::move(deferred_);
                has_deferred_ = false;
                produced = true;
            }
            return true;
        }

        rotate_buffers();

        // Decode Luma (plane 0), V (plane 1), U (plane 2).
        for (int p = 0; p < 3; ++p) {
            for (uint8_t b = 0; b < planes_[p].num_bands; ++b) {
                if (!decode_band(br, planes_[p].bands[b])) return false;
            }
        }

        build_yuv_frame(out_yuv);
        if (has_transp_) {
            size_t mask_end_bit = br.bit_pos();
            if (indeo4_detail::decode_transparency_mask(data, size, br.bit_pos(),
                                                        out_yuv.width, out_yuv.height, out_yuv.alpha, &mask_end_bit)) {
                out_yuv.has_alpha = true;
                br.seek_bit(mask_end_bit);
            } else {
                out_yuv.has_alpha = false;
                out_yuv.alpha.clear();
            }
        }
        produced = true;

        // An I-frame or P-frame may carry a trailing embedded P-frame before B-frames.
        // Decode it now (preserving its own transparency mask!) and output it on NullLast.
        if (allow_embedded && is_reference_frame(frame_type_)) {
            while (br.bits_left() >= 8u && br.read(8) != 0u) {}
            if (!br.overrun() && br.bits_left() >= 64u) {
                const size_t align_pad = 64u - (br.bit_pos() & 0x18u);
                br.skip(align_pad);
                if (!br.overrun() && br.bits_left() > 18u && br.peek(18) == 0x3FFF8u) {
                    const size_t byte_off = br.bit_pos() >> 3;
                    bool got_deferred = false;
                    if (!decode_single_frame(data + byte_off, size - byte_off, deferred_, got_deferred, false))
                        return false;
                    has_deferred_ = got_deferred;
                }
            }
        }
        return true;
    }

    bool decode_packet_internal(const uint8_t* data, size_t size, bool& produced) {
        if (damaged_) {
            // Allow recovery on a clean intra frame (Indeo 4 sync 0x3FFF8, frame_type == 0)
            if (!data || size < 6) return false;
            damaged_ = false;
        }
        if (!decode_single_frame(data, size, current_, produced, true)) {
            damaged_ = true;
            return false;
        }
        if (produced) has_current_ = true;
        return true;
    }

    bool decode_packet(const uint8_t* data, size_t size) {
        bool produced = false;
        return decode_packet_internal(data, size, produced);
    }

    uint32_t expected_w_ = 0;
    uint32_t expected_h_ = 0;
    bool opened_ = false;
    bool damaged_ = false;

    indeo4_detail::PictureConfig pic_conf_{};
    indeo4_detail::Plane planes_[3]{};
    indeo4_detail::CodebookSlot mb_cb_{};
    indeo4_detail::CodebookSlot blk_cb_{};
    indeo4_detail::RunValueTable rvmaps_[9]{};

    FrameType frame_type_ = FrameType::Invalid;
    FrameType prev_frame_type_ = FrameType::Invalid;
    int dst_buf_ = 0;
    int ref_buf_ = 1;
    int b_ref_buf_ = 3;

    bool has_transp_ = false;
    bool uses_tiling_ = false;
    bool is_scalable_ = false;
    bool in_q_ = false;
    uint8_t rvmap_sel_ = 8;
    uint8_t pic_glob_quant_ = 0;

    bool has_deferred_ = false;
    indeo4_detail::YuvFrame deferred_{};
    bool has_current_ = false;
    indeo4_detail::YuvFrame current_{};
};

} // namespace media
