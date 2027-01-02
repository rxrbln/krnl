// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
// One decoder per open DRM file. The caller owns the initialized I/O ring.
#pragma once
#include "drm2d.h"

namespace video {
using Format = abi::VideoFormat;
enum class Codec { H264, Hevc, Av1, Jpeg, Vp9 };

// Synchronous independent AVC pictures. Fill input() directly with tightly
// packed NV12. Packet bytes remain valid until encode() or close().
class Encoder {
public:
    explicit Encoder(abi::IoRing& ring) : ring_(ring), drm_(ring) {}
    Encoder(const Encoder&) = delete;
    Encoder& operator=(const Encoder&) = delete;
    ~Encoder() { close(); }

    int open(uint32_t width, uint32_t height);

    uint8_t* input() const { return base_ ? base_ + req_.cs_shm_off : nullptr; }
    uint32_t input_size() const { return bytes_; }
    int encode(const uint8_t*& packet, uint32_t& size, uint32_t qp = 26);

    void close();
private:
    int fail(int error) { close(); return error; }
    abi::IoRing& ring_;
    usr::Drm2d drm_;
    abi::DrmReq req_{};
    uint8_t* base_ = nullptr;
    uint32_t bytes_ = 0;
};

struct Frame {
    // Native pixels are borrowed until the next native receive or close.
    // Direct presentation and discard return metadata with null pixels.
    const uint8_t* pixels = nullptr;
    Format format{};
    uint32_t width = 0, height = 0, pitch = 0, size = 0, sequence = 0, duration_us = 0;
};

class Decoder {
public:
    explicit Decoder(abi::IoRing& ring) : ring_(ring), drm_(ring) {}
    Decoder(const Decoder&) = delete;
    Decoder& operator=(const Decoder&) = delete;
    ~Decoder() { close(); }

    int open(Codec codec);

    void close();

    // Surface handles must belong to this file or be imported into it.
    usr::Drm2d& device() { return drm_; }
    // Keep the ordinary linear VRAM layout for flip and bulk readback.
    uint32_t display_surface();

    bool can_submit() const { return input_.data && !draining_ && pending_ < depth_; }
    unsigned pending() const { return pending_; }
    bool shared_buffer() const { return buffer_ != 0; }
    void drain() { draining_ = true; }

    // Submit one complete access unit in decode order. On kErrAgain the
    // input was not consumed. Receive queued output before retrying.
    // Use abi::Vp9Packet to split VP9 superframes first. A successful
    // hidden VP9 submission leaves pending() unchanged.
    int submit(const void* data, uint32_t size);

    // All output paths select display order. kErrAgain leaves the queue intact.
    int receive(Frame& frame);
    int receive_into(Frame& frame, uint32_t surface) { return take(frame, surface, true, false); }
    int display(Frame& frame, uint32_t surface) { return take(frame, surface, false, false, true); }
    int discard(Frame& frame) { return take(frame, 0, false, false); }

    // Read an XRGB surface in bands using the idle input mapping.
    template<class Write>
    bool read_xrgb(uint32_t surface, uint32_t width, uint32_t height, Write write) {
        if (!input_.data || !width || width > capacity / 4 || !height) return false;
        abi::DrmReq q{};
        q.op = uint32_t(abi::DrmOp::kReadPixels);
        q.handle = surface;
        q.width = width;
        q.cs_shm_id = input_.id;
        q.cs_shm_off = prefix;
        const unsigned rows = capacity / (4 * width);
        for (; q.y < height; q.y += q.height) {
            q.height = height - q.y < rows ? height - q.y : rows;
            abi::DrmResp r{};
            if (drm_.call_shm(q, r, input_.data, input_.id) || r.size != q.width * q.height * 4 ||
                !write(input_.data + prefix, r.size)) return false;
        }
        return true;
    }

private:
    struct Mapping { uint32_t id = 0; uint8_t* data = nullptr; };
    static constexpr uint32_t prefix = 4096, capacity = 1u << 20;
    int fail(int rc) { close(); return rc; }

    bool allocate(Mapping& m, uint32_t size);

    int take(Frame& frame, uint32_t target, bool xrgb, bool native, bool display = false);

    abi::IoRing& ring_;
    usr::Drm2d drm_;
    Mapping input_, output_;
    abi::DrmOp op_{};
    uint32_t pending_ = 0, depth_ = 1, flags_ = 0, buffer_ = 0, bytes_ = 0, pitch_ = 0;
    bool draining_ = false;
};
} // namespace video
