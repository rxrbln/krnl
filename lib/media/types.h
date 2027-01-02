// Shared media core types, pixel/sample formats, YUV conversion, and endian-safe ByteReader
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "abi/endian.h"
#include "media/jit.h"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <string>
#include <string_view>
#include <vector>

namespace media {

enum class MediaType : uint8_t {
    Unknown = 0,
    Audio,
    Video,
    Subtitle,
    Image,
};

enum class ContainerId : uint8_t {
    Unknown = 0,
    Wav,
    Aiff,     // AIFF / AIFF-C (IFF FORM)
    Au,       // Sun / NeXT .au / .snd
    Mp4,      // ISO BMFF (MP4 / M4A / MOV / fMP4)
    Webm,     // EBML WebM / Matroska (MKV)
    Ogg,      // Ogg framing (Opus / Vorbis / FLAC / Theora)
    Ivf,      // Duck IVF (AV1 / VP8 / VP9)
    Flac,     // Native FLAC stream ("fLaC")
    Adts,     // Raw ADTS AAC elementary stream
    Mp3,      // MPEG Audio elementary stream
    Avi,      // RIFF AVI container
    MpegTs,   // MPEG-2 Transport Stream (188/192-byte packets)
    AnnexB,   // Raw H.264 / H.265 Annex-B elementary stream
    Mjpeg,    // Concatenated JPEG frames
};

enum class CodecId : uint16_t {
    Unknown = 0,
    // Audio codecs
    PcmU8,
    PcmS8,
    PcmS16LE,
    PcmS16BE,
    PcmS24LE,
    PcmS24BE,
    PcmS32LE,
    PcmS32BE,
    PcmF32LE,
    PcmF32BE,
    PcmF64LE,
    PcmF64BE,
    PcmMulaw,
    PcmAlaw,
    AdpcmImaWav,
    Flac,
    Opus,
    Vorbis,
    Aac,
    Mp3,
    // Video codecs
    RawRgba8,
    RawBgra8,
    RawRgb24,
    RawBgr24,
    RawYuv420p,
    RawNv12,
    RawYuy2,
    Mjpeg,
    Vp8,
    Vp9,
    Av1,
    H264,
    Hevc,
    Mpeg2,
    Mpeg4,
    Vc1,
    Theora,
    Indeo4,
    // Image codecs
    Png,
    Jpeg,
    Jxl,
    Gif,
    Webp,
    Bmp,
    Pnm,
    Qoi,
};

enum class PixelFormat : uint8_t {
    Unknown = 0,
    Rgba8,    // Byte-order R, G, B, A (endian-independent)
    Bgra8,
    Rgb24,
    Yuv420p,  // Planar Y, U (w/2 x h/2), V (w/2 x h/2)
    Nv12,     // Planar Y + interleaved UV (w/2 x h/2)
};

enum class SampleFormat : uint8_t {
    Unknown = 0,
    U8,       // Interleaved unsigned 8-bit PCM
    S16,      // Interleaved signed 16-bit host-endian PCM
    S24,      // Interleaved signed 24-bit packed 3-byte PCM
    S32,      // Interleaved signed 32-bit host-endian PCM
    F32,      // Interleaved 32-bit IEEE float [-1.0, 1.0]
    F64,      // Interleaved 64-bit IEEE float [-1.0, 1.0]
};

enum class ColorSpace : uint8_t {
    Bt601 = 0,
    Bt709,
    FullRangeBt601,
};

struct Rational {
    int64_t num = 0;
    int64_t den = 1;

    double to_double() const {
        return den ? (static_cast<double>(num) / static_cast<double>(den)) : 0.0;
    }
    int64_t to_us(int64_t ticks) const {
        if (den <= 0 || num <= 0) return 0;
        const bool neg = ticks < 0;
        const uint64_t ut = neg ? (0ULL - static_cast<uint64_t>(ticks)) : static_cast<uint64_t>(ticks);
        const uint64_t un = static_cast<uint64_t>(num);
        const uint64_t ud = static_cast<uint64_t>(den);
        const uint64_t q = ut / ud;
        const uint64_t r = ut % ud;
        uint64_t res = 0;
        const uint64_t max_i64 = static_cast<uint64_t>(INT64_MAX);
        if (un > max_i64 / 1000000ULL || q > max_i64 / (un * 1000000ULL)) {
            const double d = (static_cast<double>(ut) * static_cast<double>(un) * 1000000.0) / static_cast<double>(ud);
            res = (d >= static_cast<double>(max_i64)) ? max_i64 : static_cast<uint64_t>(d);
        } else {
            const uint64_t scale = un * 1000000ULL;
            const uint64_t hi = q * scale;
            uint64_t lo = 0;
            if (r <= UINT64_MAX / scale) {
                lo = (r * scale) / ud;
            } else {
                const double frac = (static_cast<double>(r) * static_cast<double>(scale)) / static_cast<double>(ud);
                lo = (frac >= static_cast<double>(max_i64)) ? max_i64 : static_cast<uint64_t>(frac);
            }
            res = (hi > max_i64 - lo) ? max_i64 : (hi + lo);
        }
        return neg ? -static_cast<int64_t>(res) : static_cast<int64_t>(res);
    }
};

constexpr int64_t kNoPts = INT64_MIN;

struct StreamInfo {
    uint32_t    index = 0;
    uint32_t    track_id = 0;
    MediaType   type = MediaType::Unknown;
    CodecId     codec = CodecId::Unknown;
    Rational    time_base{1, 1000000}; // ticks -> seconds
    int64_t     duration_us = 0;       // 0 if unknown/live

    // Video parameters
    uint32_t    width = 0;
    uint32_t    height = 0;
    Rational    fps{0, 1};

    // Audio parameters
    uint32_t    sample_rate = 0;
    uint32_t    channels = 0;
    uint32_t    bits_per_sample = 0;
    uint32_t    block_align = 0;

    // Codec-specific initialization data (e.g. avcC, hvcC, av1C, esds/ASC, OpusHead, FLAC STREAMINFO)
    std::vector<uint8_t> extradata;
    std::string language;
};

struct Packet {
    uint32_t             stream_index = 0;
    int64_t              pts_us = kNoPts;
    int64_t              dts_us = kNoPts;
    int64_t              duration_us = 0;
    bool                 keyframe = false;
    int64_t              trim_us = 0; // decoded sound not to be heard at the end, negative: at the start
    std::vector<uint8_t> data;
};

struct ImageFrame {
    uint32_t             width = 0;
    uint32_t             height = 0;
    PixelFormat          format = PixelFormat::Rgba8;
    std::vector<uint8_t> pixels; // For Rgba8: width * height * 4 byte-order RGBA8

    bool valid() const {
        if (width == 0 || height == 0) return false;
        if (format == PixelFormat::Rgba8 || format == PixelFormat::Bgra8)
            return pixels.size() == static_cast<size_t>(width) * height * 4;
        if (format == PixelFormat::Rgb24)
            return pixels.size() == static_cast<size_t>(width) * height * 3;
        return !pixels.empty();
    }
};

struct AudioFrame {
    uint32_t           sample_rate = 0;
    uint32_t           channels = 0;
    uint32_t           frames = 0;      // samples per channel
    int64_t            pts_us = kNoPts;
    std::vector<float> samples;         // interleaved float32 [-1.0, 1.0], size == frames * channels

    bool valid() const {
        return sample_rate > 0 && channels > 0 && frames > 0 &&
               samples.size() == static_cast<size_t>(frames) * channels;
    }

    // Drops this time at the start and the end.
    void cut(int64_t front_us, int64_t back_us) {
        const auto count = [&](int64_t us) { return uint32_t(std::clamp<int64_t>((us * sample_rate + 500000) / 1000000, 0, frames)); };
        const uint32_t front = count(front_us), back = std::min(count(back_us), frames - front);
        samples.resize(size_t(frames - back) * channels);
        samples.erase(samples.begin(), samples.begin() + std::ptrdiff_t(size_t(front) * channels));
        frames -= front + back;
        if (pts_us != kNoPts && front) pts_us += front_us;
    }

    void to_s16le(std::vector<int16_t>& out) const {
        out.resize(samples.size());
        for (size_t i = 0; i < samples.size(); ++i) {
            float v = samples[i];
            if (!(v == v)) v = 0.0f; // NaN-safe without needing <cmath>
            if (v > 1.0f) v = 1.0f;
            else if (v < -1.0f) v = -1.0f;
            const double scaled = static_cast<double>(v) * (v >= 0.0f ? 32767.0 : 32768.0);
            int32_t s = static_cast<int32_t>(scaled + (scaled >= 0.0 ? 0.5 : -0.5));
            out[i] = static_cast<int16_t>(std::clamp<int32_t>(s, -32768, 32767));
        }
    }
};

struct VideoFrame {
    uint32_t             width = 0;
    uint32_t             height = 0;
    PixelFormat          format = PixelFormat::Rgba8;
    int64_t              pts_us = kNoPts;
    int64_t              duration_us = 0;
    std::vector<uint8_t> rgba; // width * height * 4 byte-order RGBA8

    bool valid() const {
        return width > 0 && height > 0 && rgba.size() == static_cast<size_t>(width) * height * 4;
    }
};

// Big-endian-safe bounds-checked sequential byte reader for container/codec parsers.
class ByteReader {
public:
    ByteReader() = default;
    ByteReader(const uint8_t* data, size_t size) : data_(data), size_(size), pos_(0) {}

    const uint8_t* data() const { return data_; }
    size_t size() const { return size_; }
    size_t pos() const { return pos_; }
    size_t remaining() const { return pos_ <= size_ ? (size_ - pos_) : 0; }
    bool eof() const { return pos_ >= size_; }

    bool seek(size_t offset) {
        if (offset > size_) return false;
        pos_ = offset;
        return true;
    }
    bool skip(size_t n) {
        if (n > remaining()) return false;
        pos_ += n;
        return true;
    }

    bool read_u8(uint8_t& out) {
        if (remaining() < 1) return false;
        out = data_[pos_++];
        return true;
    }
    bool read_le16(uint16_t& out) {
        if (remaining() < 2) return false;
        out = abi::rd_le16(data_ + pos_);
        pos_ += 2;
        return true;
    }
    bool read_le32(uint32_t& out) {
        if (remaining() < 4) return false;
        out = abi::rd_le32(data_ + pos_);
        pos_ += 4;
        return true;
    }
    bool read_le64(uint64_t& out) {
        if (remaining() < 8) return false;
        out = abi::rd_le64(data_ + pos_);
        pos_ += 8;
        return true;
    }
    bool read_be16(uint16_t& out) {
        if (remaining() < 2) return false;
        out = abi::rd_be16(data_ + pos_);
        pos_ += 2;
        return true;
    }
    bool read_be24(uint32_t& out) {
        if (remaining() < 3) return false;
        out = (static_cast<uint32_t>(data_[pos_]) << 16) |
              (static_cast<uint32_t>(data_[pos_ + 1]) << 8) |
              static_cast<uint32_t>(data_[pos_ + 2]);
        pos_ += 3;
        return true;
    }
    bool read_be32(uint32_t& out) {
        if (remaining() < 4) return false;
        out = abi::rd_be32(data_ + pos_);
        pos_ += 4;
        return true;
    }
    bool read_be64(uint64_t& out) {
        if (remaining() < 8) return false;
        out = abi::rd_be64(data_ + pos_);
        pos_ += 8;
        return true;
    }
    bool read_bytes(uint8_t* dst, size_t n) {
        if (n > remaining()) return false;
        if (n > 0) std::memcpy(dst, data_ + pos_, n);
        pos_ += n;
        return true;
    }

private:
    const uint8_t* data_ = nullptr;
    size_t         size_ = 0;
    size_t         pos_ = 0;
};

// Endian-safe integer YUV -> byte-order RGBA8 color space conversion helpers.
inline uint8_t clamp_u8(int32_t v) {
    return static_cast<uint8_t>(v < 0 ? 0 : (v > 255 ? 255 : v));
}

inline void yuv_pixel_to_rgba(int32_t y, int32_t u, int32_t v, ColorSpace cs, uint8_t out[4]) {
    int32_t r = 0, g = 0, b = 0;
    if (cs == ColorSpace::FullRangeBt601) {
        int32_t c = y;
        int32_t d = u - 128;
        int32_t e = v - 128;
        r = c + ((359 * e + 128) >> 8);
        g = c - ((88 * d + 183 * e + 128) >> 8);
        b = c + ((454 * d + 128) >> 8);
    } else if (cs == ColorSpace::Bt709) {
        int32_t c = (y - 16) * 298;
        int32_t d = u - 128;
        int32_t e = v - 128;
        r = (c + 459 * e + 128) >> 8;
        g = (c - 55 * d - 136 * e + 128) >> 8;
        b = (c + 541 * d + 128) >> 8;
    } else { // BT.601 studio range (16..235)
        int32_t c = (y - 16) * 298;
        int32_t d = u - 128;
        int32_t e = v - 128;
        r = (c + 409 * e + 128) >> 8;
        g = (c - 100 * d - 208 * e + 128) >> 8;
        b = (c + 516 * d + 128) >> 8;
    }
    out[0] = clamp_u8(r);
    out[1] = clamp_u8(g);
    out[2] = clamp_u8(b);
    out[3] = 255;
}

inline void yuv420p_to_rgba(const uint8_t* y_plane, uint32_t y_stride,
                            const uint8_t* u_plane, uint32_t u_stride,
                            const uint8_t* v_plane, uint32_t v_stride,
                            uint32_t width, uint32_t height, ColorSpace cs,
                            uint8_t* dst_rgba) {
    const auto row_fn = dsp_ops().yuv420p_to_rgba_row;
    const int cs_i = static_cast<int>(cs);
    for (uint32_t y = 0; y < height; ++y) {
        const uint8_t* yr = y_plane + static_cast<size_t>(y) * y_stride;
        const uint8_t* ur = u_plane + static_cast<size_t>(y >> 1) * u_stride;
        const uint8_t* vr = v_plane + static_cast<size_t>(y >> 1) * v_stride;
        uint8_t* out = dst_rgba + static_cast<size_t>(y) * width * 4;
        row_fn(yr, ur, vr, out, width, cs_i);
    }
}

inline void nv12_to_rgba(const uint8_t* y_plane, uint32_t y_stride,
                         const uint8_t* uv_plane, uint32_t uv_stride,
                         uint32_t width, uint32_t height, ColorSpace cs,
                         uint8_t* dst_rgba) {
    for (uint32_t y = 0; y < height; ++y) {
        const uint8_t* yr = y_plane + static_cast<size_t>(y) * y_stride;
        const uint8_t* uvr = uv_plane + static_cast<size_t>(y >> 1) * uv_stride;
        uint8_t* out = dst_rgba + static_cast<size_t>(y) * width * 4;
        for (uint32_t x = 0; x < width; ++x) {
            uint32_t uv_idx = (x >> 1) * 2;
            yuv_pixel_to_rgba(yr[x], uvr[uv_idx], uvr[uv_idx + 1], cs, out + x * 4);
        }
    }
}

inline bool yuy2_layout(uint32_t width, uint32_t height, uint32_t stride, size_t nbytes, uint32_t& out_stride) {
    const uint64_t packed_stride = ((static_cast<uint64_t>(width) + 1u) & ~uint64_t{1}) * 2u;
    if (packed_stride > UINT32_MAX) return false;
    out_stride = stride < packed_stride ? static_cast<uint32_t>(packed_stride) : stride;
    if (height != 0u && out_stride > SIZE_MAX / height) return false;
    return nbytes >= static_cast<size_t>(out_stride) * height;
}

inline void yuy2_to_rgba(const uint8_t* src, uint32_t stride,
                         uint32_t width, uint32_t height, ColorSpace cs,
                         uint8_t* dst_rgba) {
    for (uint32_t y = 0; y < height; ++y) {
        const uint8_t* row = src + static_cast<size_t>(y) * stride;
        uint8_t* out = dst_rgba + static_cast<size_t>(y) * width * 4;
        for (uint32_t x = 0; x + 1 < width; x += 2) {
            const uint8_t* p = row + x * 2;
            yuv_pixel_to_rgba(p[0], p[1], p[3], cs, out + x * 4);
            yuv_pixel_to_rgba(p[2], p[1], p[3], cs, out + (x + 1) * 4);
        }
        if (width & 1u) {
            const uint8_t* p = row + (width - 1) * 2;
            yuv_pixel_to_rgba(p[0], p[1], p[3], cs, out + (width - 1) * 4);
        }
    }
}

inline const char* codec_name(CodecId id) {
    switch (id) {
    case CodecId::PcmU8:       return "pcm_u8";
    case CodecId::PcmS8:       return "pcm_s8";
    case CodecId::PcmS16LE:    return "pcm_s16le";
    case CodecId::PcmS16BE:    return "pcm_s16be";
    case CodecId::PcmS24LE:    return "pcm_s24le";
    case CodecId::PcmS24BE:    return "pcm_s24be";
    case CodecId::PcmS32LE:    return "pcm_s32le";
    case CodecId::PcmS32BE:    return "pcm_s32be";
    case CodecId::PcmF32LE:    return "pcm_f32le";
    case CodecId::PcmF32BE:    return "pcm_f32be";
    case CodecId::PcmF64LE:    return "pcm_f64le";
    case CodecId::PcmF64BE:    return "pcm_f64be";
    case CodecId::PcmMulaw:    return "pcm_mulaw";
    case CodecId::PcmAlaw:     return "pcm_alaw";
    case CodecId::AdpcmImaWav: return "adpcm_ima_wav";
    case CodecId::Flac:        return "flac";
    case CodecId::Opus:        return "opus";
    case CodecId::Vorbis:      return "vorbis";
    case CodecId::Aac:         return "aac";
    case CodecId::Mp3:         return "mp3";
    case CodecId::RawRgba8:    return "rgba8";
    case CodecId::RawBgra8:    return "bgra8";
    case CodecId::RawRgb24:    return "rgb24";
    case CodecId::RawBgr24:    return "bgr24";
    case CodecId::RawYuv420p:  return "yuv420p";
    case CodecId::RawNv12:     return "nv12";
    case CodecId::RawYuy2:     return "yuy2";
    case CodecId::Mjpeg:       return "mjpeg";
    case CodecId::Vp8:         return "vp8";
    case CodecId::Vp9:         return "vp9";
    case CodecId::Av1:         return "av1";
    case CodecId::H264:        return "h264";
    case CodecId::Hevc:        return "hevc";
    case CodecId::Mpeg2:       return "mpeg2";
    case CodecId::Mpeg4:       return "mpeg4";
    case CodecId::Vc1:         return "vc1";
    case CodecId::Theora:      return "theora";
    case CodecId::Indeo4:      return "indeo4";
    case CodecId::Png:         return "png";
    case CodecId::Jpeg:        return "jpeg";
    case CodecId::Jxl:         return "jxl";
    case CodecId::Gif:         return "gif";
    case CodecId::Webp:        return "webp";
    case CodecId::Bmp:         return "bmp";
    case CodecId::Pnm:         return "pnm";
    case CodecId::Qoi:         return "qoi";
    default:                   return "unknown";
    }
}

inline const char* container_name(ContainerId id) {
    switch (id) {
    case ContainerId::Wav:    return "wav";
    case ContainerId::Aiff:   return "aiff";
    case ContainerId::Au:     return "au";
    case ContainerId::Mp4:    return "mp4";
    case ContainerId::Webm:   return "webm";
    case ContainerId::Ogg:    return "ogg";
    case ContainerId::Ivf:    return "ivf";
    case ContainerId::Flac:   return "flac";
    case ContainerId::Adts:   return "adts";
    case ContainerId::Mp3:    return "mp3";
    case ContainerId::Avi:    return "avi";
    case ContainerId::MpegTs: return "mpegts";
    case ContainerId::AnnexB: return "annexb";
    case ContainerId::Mjpeg:  return "mjpeg";
    default:                  return "unknown";
    }
}

} // namespace media
