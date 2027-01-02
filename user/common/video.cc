// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#include "video.h"

namespace video {
int Encoder::open(uint32_t width, uint32_t height) {
    close();
    const auto bytes = abi::avc_input_bytes(width, height);
    if (!bytes) return abi::kErrInval;
    if (!drm_.open()) return fail(abi::kErrIo);
    abi::DrmResp r{};
    req_.op = uint32_t(abi::DrmOp::kH264Encode);
    if (int rc = drm_.call(req_, r)) return fail(rc);
    if (!r.handle || height % r.handle) return fail(abi::kErrNotImpl);
    req_.width = width;
    req_.height = height;
    req_.cs_shm_off = 4096;
    req_.cs_bytes = bytes + abi::kAvcOutputBytes;
    const uint32_t total = req_.cs_shm_off + req_.cs_bytes;
    const int id = usr::ring_call(ring_, usr::make_sqe(abi::OpCode::kShmCreate, 0, 0, total, 0, 1));
    if (id <= 0) return fail(abi::kErrNoMem);
    req_.cs_shm_id = uint32_t(id);
    base_ = reinterpret_cast<uint8_t*>(usr::shm_map(ring_, id, total));
    if (!base_) return fail(abi::kErrNoMem);
    bytes_ = bytes;
    return 0;
}

int Encoder::encode(const uint8_t*& packet, uint32_t& size, uint32_t qp) {
    packet = nullptr;
    size = 0;
    if (!base_ || !qp || qp > 51) return abi::kErrInval;
    req_.x = qp;
    abi::DrmResp r{};
    if (int rc = drm_.call_shm(req_, r, base_, req_.cs_shm_id)) return rc;
    if (!r.size || r.size > abi::kAvcOutputBytes) return abi::kErrIo;
    size = r.size;
    packet = input() + bytes_;
    return 0;
}

void Encoder::close() {
    drm_.close();
    if (req_.cs_shm_id) usr::shm_unmap(ring_, req_.cs_shm_id);
    req_ = {};
    base_ = nullptr;
    bytes_ = 0;
}

int Decoder::open(Codec codec) {
    close();
    if (!drm_.open()) return fail(abi::kErrIo);
    uint32_t cap = 0;
    bool probe_op = false;
    switch (codec) {
    case Codec::H264: cap = abi::kDrmCapH264; op_ = abi::DrmOp::kH264Submit; break;
    case Codec::Jpeg: cap = abi::kDrmCapJpeg; op_ = abi::DrmOp::kJpegSubmit; break;
    case Codec::Hevc:
        cap = abi::kDrmCapHevc;
        op_ = abi::DrmOp::kHevcSubmit;
        if (drm_.caps & abi::kDrmCapHevcP010) flags_ |= abi::kVideoAllowP010;
        break;
    case Codec::Av1:
        cap = abi::kDrmCapAv1;
        op_ = abi::DrmOp::kAv1Submit;
        if (drm_.caps & abi::kDrmCapAv1P010) flags_ |= abi::kVideoAllowP010;
        if (drm_.caps & abi::kDrmCapAv1Mono) flags_ |= abi::kVideoAllowMono;
        break;
    case Codec::Mpeg2: op_ = abi::DrmOp::kMpeg2Submit; probe_op = true; break;
    case Codec::Mpeg4: op_ = abi::DrmOp::kMpeg4Submit; probe_op = true; break;
    case Codec::Vc1:   op_ = abi::DrmOp::kVc1Submit;   probe_op = true; break;
    default: return fail(abi::kErrInval);
    }
    if (probe_op) {
        abi::DrmReq q{};
        q.op = uint32_t(op_);
        abi::DrmResp r{};
        if (int rc = drm_.call(q, r)) return fail(rc);
    } else if (!(drm_.caps & cap)) {
        return fail(abi::kErrNotImpl);
    }
    if (!allocate(input_, capacity + prefix)) return fail(abi::kErrNoMem);
    return 0;
}

void Decoder::close() {
    drm_.close();
    if (input_.id) usr::shm_unmap(ring_, input_.id);
    if (output_.id) usr::shm_unmap(ring_, output_.id);
    input_ = output_ = {};
    pending_ = flags_ = buffer_ = bytes_ = pitch_ = 0;
    depth_ = 1;
    draining_ = false;
}

uint32_t Decoder::display_surface() {
    abi::DrmReq q{};
    q.op = uint32_t(abi::DrmOp::kGemCreate);
    q.width = drm_.width;
    q.height = drm_.height;
    q.x = abi::kTexUseScanout;
    q.flags = abi::kGemFlagVram;
    abi::DrmResp r{};
    if (drm_.call(q, r)) return 0;
    if (r.pitch == drm_.pitch && r.vram_off) return r.handle;
    drm_.destroy(r.handle);
    return 0;
}

int Decoder::submit(const void* data, uint32_t size) {
    if (!input_.data || draining_ || !data || !size) return abi::kErrInval;
    if (size > capacity) return abi::kErrTooBig;
    if (!can_submit()) return abi::kErrAgain;
    __builtin_memcpy(input_.data + prefix, data, size);
    abi::DrmReq q{};
    q.op = uint32_t(op_);
    q.flags = flags_;
    q.cs_shm_id = input_.id;
    q.cs_shm_off = prefix;
    q.cs_bytes = size;
    abi::DrmResp r{};
    if (int rc = drm_.call_shm(q, r, input_.data, input_.id)) return rc;
    ++pending_;
    depth_ = r.handle;
    bytes_ = r.size;
    pitch_ = r.pitch;
    return 0;
}

int Decoder::receive(Frame& frame) {
    if (!pending_) return abi::kErrAgain;
    if (!output_.data) {
        if ((drm_.caps & abi::kDrmCapShmBuffer) && !(pitch_ & 3)) {
            abi::DrmReq q{};
            q.op = uint32_t(abi::DrmOp::kGemCreate);
            q.width = bytes_;
            q.flags = abi::kGemFlagBuffer | abi::kGemFlagShm;
            abi::DrmResp r{};
            if (!drm_.call(q, r)) {
                if (r.shm_id) {
                    output_.data = reinterpret_cast<uint8_t*>(usr::shm_map(ring_, r.shm_id, bytes_));
                    if (output_.data) output_.id = r.shm_id, buffer_ = r.handle;
                }
                if (!buffer_) drm_.destroy(r.handle);
            }
        }
        if (!buffer_ && !allocate(output_, prefix + bytes_)) return abi::kErrNoMem;
    }
    return take(frame, buffer_, false, true);
}

bool Decoder::allocate(Mapping& m, uint32_t size) {
    int id = usr::ring_call(ring_, usr::make_sqe(abi::OpCode::kShmCreate, 0, 0, size, 0, 1));
    if (id <= 0) return false;
    auto* data = reinterpret_cast<uint8_t*>(usr::shm_map(ring_, id, size));
    if (!data) { usr::shm_unmap(ring_, id); return false; }
    m = {uint32_t(id), data};
    return true;
}

int Decoder::take(Frame& frame, uint32_t target, bool xrgb, bool native, bool display) {
    if (!pending_) return abi::kErrAgain;
    abi::DrmReq q{};
    q.op = uint32_t(abi::DrmOp::kVideoReceive);
    q.flags = (draining_ ? abi::kVideoDrain : 0u) | (xrgb ? abi::kVideoXrgb : 0u) |
              (display ? abi::kVideoDisplay : 0u);
    q.x = target;
    const bool direct = native && !target;
    if (direct) {
        q.cs_shm_id = output_.id;
        q.cs_shm_off = prefix;
        q.cs_bytes = bytes_;
    }
    abi::DrmResp r{};
    int rc = direct ? drm_.call_shm(q, r, output_.data, output_.id) : drm_.call(q, r);
    if (rc) return rc;
    --pending_;
    frame = {native ? output_.data + (direct ? prefix : 0) : nullptr, r.video_format,
             r.width, r.height, r.pitch, r.size, r.fence_seq, r.handle};
    return 0;
}
} // namespace video
