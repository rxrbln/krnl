// Generic shared video decoders (Raw YUV/RGB, MJPEG, VP8 keyframe, plus HW decoder extension hook)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "media/image.h"
#include "media/types.h"

#include <cstring>
#include <memory>
#include <vector>

namespace media {

#ifndef MEDIA_VIDEO_DECODER_BASE_DEFINED
#define MEDIA_VIDEO_DECODER_BASE_DEFINED
class VideoDecoder {
public:
    virtual ~VideoDecoder() = default;
    virtual bool open(const StreamInfo& stream) = 0;
    virtual bool decode(const Packet& pkt, VideoFrame& out) = 0;
    // Optional EOF drain for reordering / buffered (e.g. GPU HW) decoders.
    virtual bool drain(VideoFrame&) { return false; }
    virtual void reset() {}
};
#endif

// ============================================================================
// 1. Raw Uncompressed Video Frame Decoder (RGBA/BGRA/RGB24/BGR24/YUV420p/NV12/YUY2)
// ============================================================================
class RawVideoDecoder final : public VideoDecoder {
public:
    explicit RawVideoDecoder(ColorSpace cs = ColorSpace::Bt601) : cs_(cs) {}

    bool open(const StreamInfo& stream) override {
        stream_ = stream;
        if (stream_.width == 0 || stream_.height == 0 || stream_.width > 16384 || stream_.height > 16384 ||
            static_cast<uint64_t>(stream_.width) * stream_.height > 64ULL * 1024u * 1024u)
            return false;
        switch (stream_.codec) {
        case CodecId::RawRgba8:
        case CodecId::RawBgra8:
        case CodecId::RawRgb24:
        case CodecId::RawBgr24:
        case CodecId::RawYuv420p:
        case CodecId::RawNv12:
        case CodecId::RawYuy2:
            return true;
        default:
            return false;
        }
    }

    bool decode(const Packet& pkt, VideoFrame& out) override {
        const uint32_t w = stream_.width;
        const uint32_t h = stream_.height;
        const size_t n_px = static_cast<size_t>(w) * h;
        const uint8_t* src = pkt.data.data();
        const size_t n = pkt.data.size();

        auto prepare_out = [&]() {
            out.width = w;
            out.height = h;
            out.format = PixelFormat::Rgba8;
            out.pts_us = pkt.pts_us;
            out.duration_us = pkt.duration_us;
            out.rgba.resize(n_px * 4);
        };

        switch (stream_.codec) {
        case CodecId::RawRgba8:
            if (n < n_px * 4) return false;
            prepare_out();
            std::memcpy(out.rgba.data(), src, n_px * 4);
            return true;
        case CodecId::RawBgra8:
            if (n < n_px * 4) return false;
            prepare_out();
            for (size_t i = 0; i < n_px; ++i) {
                out.rgba[i * 4 + 0] = src[i * 4 + 2];
                out.rgba[i * 4 + 1] = src[i * 4 + 1];
                out.rgba[i * 4 + 2] = src[i * 4 + 0];
                out.rgba[i * 4 + 3] = src[i * 4 + 3];
            }
            return true;
        case CodecId::RawRgb24:
            if (n < n_px * 3) return false;
            prepare_out();
            for (size_t i = 0; i < n_px; ++i) {
                out.rgba[i * 4 + 0] = src[i * 3 + 0];
                out.rgba[i * 4 + 1] = src[i * 3 + 1];
                out.rgba[i * 4 + 2] = src[i * 3 + 2];
                out.rgba[i * 4 + 3] = 255;
            }
            return true;
        case CodecId::RawBgr24:
            if (n < n_px * 3) return false;
            prepare_out();
            for (size_t i = 0; i < n_px; ++i) {
                out.rgba[i * 4 + 0] = src[i * 3 + 2];
                out.rgba[i * 4 + 1] = src[i * 3 + 1];
                out.rgba[i * 4 + 2] = src[i * 3 + 0];
                out.rgba[i * 4 + 3] = 255;
            }
            return true;
        case CodecId::RawYuv420p: {
            const uint32_t cw = (w + 1u) >> 1;
            const uint32_t ch = (h + 1u) >> 1;
            const size_t y_sz = n_px;
            const size_t c_sz = static_cast<size_t>(cw) * ch;
            if (n < y_sz + c_sz * 2) return false;
            prepare_out();
            yuv420p_to_rgba(src, w, src + y_sz, cw, src + y_sz + c_sz, cw, w, h, cs_, out.rgba.data());
            return true;
        }
        case CodecId::RawNv12: {
            const uint32_t cw = (w + 1u) >> 1;
            const uint32_t ch = (h + 1u) >> 1;
            const size_t y_sz = n_px;
            const size_t uv_sz = static_cast<size_t>(cw) * 2 * ch;
            if (n < y_sz + uv_sz) return false;
            prepare_out();
            nv12_to_rgba(src, w, src + y_sz, cw * 2, w, h, cs_, out.rgba.data());
            return true;
        }
        case CodecId::RawYuy2: {
            uint32_t stride = 0;
            if (!yuy2_layout(w, h, 0, n, stride)) return false;
            prepare_out();
            yuy2_to_rgba(src, stride, w, h, cs_, out.rgba.data());
            return true;
        }
        default:
            return false;
        }
    }

private:
    StreamInfo stream_;
    ColorSpace cs_ = ColorSpace::Bt601;
};

// ============================================================================
// 2. MJPEG Video Decoder (reuses krnl's native JPEG decoder)
// ============================================================================
class MjpegVideoDecoder final : public VideoDecoder {
public:
    bool open(const StreamInfo& stream) override {
        stream_ = stream;
        return stream_.codec == CodecId::Mjpeg || stream_.codec == CodecId::Jpeg;
    }

    bool decode(const Packet& pkt, VideoFrame& out) override {
        if (pkt.data.empty()) return false;
        ImageFrame img;
        if (!decode_image(pkt.data.data(), pkt.data.size(), img) || !img.valid()) return false;
        out.width = img.width;
        out.height = img.height;
        out.format = PixelFormat::Rgba8;
        out.pts_us = pkt.pts_us;
        out.duration_us = pkt.duration_us;
        out.rgba = std::move(img.pixels);
        return true;
    }

private:
    StreamInfo stream_;
};

// ============================================================================
// 3. VP8 Keyframe Software Decoder (reuses krnl/user/common/image_webp.h VP8 core)
// ============================================================================
class Vp8KeyframeVideoDecoder final : public VideoDecoder {
public:
    bool open(const StreamInfo& stream) override {
        stream_ = stream;
        return stream_.codec == CodecId::Vp8;
    }

    bool decode(const Packet& pkt, VideoFrame& out) override {
        // VP8 RFC 6386 §9.1: bit 0 == 0 indicates intra/keyframe
        if (pkt.data.size() < 10 || pkt.data.size() > (64u << 20) || (pkt.data[0] & 1u) != 0) return false;
        // Wrap VP8 bitstream in a minimal 20-byte RIFF/WEBP/VP8 container header
        const uint32_t vp8_sz = static_cast<uint32_t>(pkt.data.size());
        const uint32_t pad = vp8_sz & 1u;
        const uint32_t riff_sz = 12u + vp8_sz + pad;
        std::vector<uint8_t> webp(20u + vp8_sz + pad, 0);
        std::memcpy(webp.data() + 0, "RIFF", 4);
        abi::wr_le32(webp.data() + 4, riff_sz);
        std::memcpy(webp.data() + 8, "WEBP", 4);
        std::memcpy(webp.data() + 12, "VP8 ", 4);
        abi::wr_le32(webp.data() + 16, vp8_sz);
        std::memcpy(webp.data() + 20, pkt.data.data(), vp8_sz);

        usr::ImageRgba img;
        if (!usr::decode_webp(webp.data(), webp.size(), img) || !img.valid()) return false;
        out.width = static_cast<uint32_t>(img.width);
        out.height = static_cast<uint32_t>(img.height);
        out.format = PixelFormat::Rgba8;
        out.pts_us = pkt.pts_us;
        out.duration_us = pkt.duration_us;
        out.rgba = std::move(img.rgba);
        return true;
    }

private:
    StreamInfo stream_;
};

} // namespace media

#include "media/video_h264.h"
#include "media/video_vp9.h"
#include "media/video_av1.h"
#include "media/video_indeo4.h"

namespace media {

// Optional external / hardware decoder factory hook (e.g. krnl DRM H.264/HEVC/AV1).
using VideoDecoderFactory = std::unique_ptr<VideoDecoder>(*)(const StreamInfo&);

inline std::unique_ptr<VideoDecoder> create_video_decoder(const StreamInfo& stream,
                                                          VideoDecoderFactory hw_factory = nullptr) {
    if (hw_factory) {
        if (auto hw = hw_factory(stream)) return hw;
    }
    std::unique_ptr<VideoDecoder> dec;
    switch (stream.codec) {
    case CodecId::Mjpeg:
    case CodecId::Jpeg:
        dec = std::make_unique<MjpegVideoDecoder>();
        break;
    case CodecId::Vp8:
        dec = std::make_unique<Vp8KeyframeVideoDecoder>();
        break;
    case CodecId::H264:
        dec = std::make_unique<H264VideoDecoder>();
        break;
    case CodecId::Vp9:
        dec = std::make_unique<Vp9VideoDecoder>();
        break;
    case CodecId::Av1:
        dec = std::make_unique<Av1VideoDecoder>();
        break;
    case CodecId::Indeo4:
        dec = std::make_unique<Indeo4VideoDecoder>();
        break;
    case CodecId::RawRgba8:
    case CodecId::RawBgra8:
    case CodecId::RawRgb24:
    case CodecId::RawBgr24:
    case CodecId::RawYuv420p:
    case CodecId::RawNv12:
    case CodecId::RawYuy2:
        dec = std::make_unique<RawVideoDecoder>();
        break;
    default:
        return nullptr;
    }
    if (!dec->open(stream)) return nullptr;
    return dec;
}

} // namespace media
