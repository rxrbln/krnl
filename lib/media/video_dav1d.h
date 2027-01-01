// Optional AV1 software decoder for builds linked with dav1d.
// Copyright (C) 2027 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <dav1d/dav1d.h>

namespace media {

// The media API consumes one temporal unit and returns one visible picture.
// Single-thread operation avoids frame delay and keeps DPB ownership in dav1d.
class Dav1dVideoDecoder final : public VideoDecoder {
public:
    Dav1dVideoDecoder() = default;
    Dav1dVideoDecoder(const Dav1dVideoDecoder&) = delete;
    Dav1dVideoDecoder& operator=(const Dav1dVideoDecoder&) = delete;

    ~Dav1dVideoDecoder() override {
        if (ctx_) dav1d_close(&ctx_);
    }

    bool open(const StreamInfo& stream) override {
        if (ctx_) dav1d_close(&ctx_);
        if (stream.codec != CodecId::Av1) return false;
        Dav1dSettings opts{};
        dav1d_default_settings(&opts);
        opts.n_threads = 1;
        opts.max_frame_delay = 1;
        opts.all_layers = 0;
        opts.frame_size_limit = 8192u * 4320u;
        if (dav1d_open(&ctx_, &opts) < 0) return false;

        config_.clear();
        if (stream.extradata.size() > 4 && stream.extradata[0] == 0x81) {
            config_.assign(stream.extradata.begin() + 4, stream.extradata.end());
        }
        need_config_ = true;
        return true;
    }

    void reset() override {
        if (ctx_) dav1d_flush(ctx_);
        need_config_ = true;
    }

    bool decode(const Packet& pkt, VideoFrame& out) override {
        if (!ctx_ || pkt.data.empty()) return false;
        const size_t prefix = need_config_ ? config_.size() : 0;
        if (pkt.data.size() > SIZE_MAX - prefix) return false;
        Dav1dData input{};
        auto* dst = dav1d_data_create(&input, prefix + pkt.data.size());
        if (!dst) return false;
        if (prefix) std::memcpy(dst, config_.data(), prefix);
        std::memcpy(dst + prefix, pkt.data.data(), pkt.data.size());
        if (dav1d_send_data(ctx_, &input) < 0) {
            dav1d_data_unref(&input);
            return false;
        }
        need_config_ = false;
        Dav1dPicture pic{};
        if (dav1d_get_picture(ctx_, &pic) < 0) return false;
        const bool ok = pic.p.bpc == 8 ? emit<uint8_t>(pic, pkt, out)
                                      : emit<uint16_t>(pic, pkt, out);
        dav1d_picture_unref(&pic);
        return ok;
    }

private:
    template<class Sample>
    static bool emit(const Dav1dPicture& pic, const Packet& pkt, VideoFrame& out) {
        Av1VideoDecoder::FrameFormat f{};
        f.w = pic.p.w;
        f.h = pic.p.h;
        f.y_stride = pic.stride[0] / sizeof(Sample);
        f.c_stride = pic.stride[1] / sizeof(Sample);
        f.bit_depth = pic.p.bpc;
        f.mono = pic.p.layout == DAV1D_PIXEL_LAYOUT_I400;
        f.subsampling_x = pic.p.layout != DAV1D_PIXEL_LAYOUT_I444;
        f.subsampling_y = pic.p.layout == DAV1D_PIXEL_LAYOUT_I420;
        f.mc = pic.seq_hdr->mtrx;
        f.full_range = pic.seq_hdr->color_range != 0;
        return Av1VideoDecoder::convert_planes(f, static_cast<const Sample*>(pic.data[0]),
                                              static_cast<const Sample*>(pic.data[1]),
                                              static_cast<const Sample*>(pic.data[2]), pkt, out);
    }

    Dav1dContext* ctx_ = nullptr;
    std::vector<uint8_t> config_;
    bool need_config_ = true;
};

} // namespace media
