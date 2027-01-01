// Header-only client of the gpu-srv 2D commands: surfaces, uploads, read-back and command submission
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "abi/drm.h"
#include "abi/endian.h"
#include "gpu_card.h"
#include "ring_client.h"
#include "shm_map.h"

namespace usr {

constexpr uint32_t fmt2d_bits(abi::Fmt2d f) {
    if (f == abi::Fmt2d::kA1) return 1;
    if (f == abi::Fmt2d::kA8 || f == abi::Fmt2d::kRgb332) return 8;
    return f <= abi::Fmt2d::kArgb4444 ? 16 : f <= abi::Fmt2d::kBgr888 ? 24 : 32;
}
constexpr uint32_t fmt2d_row(abi::Fmt2d f, uint32_t w) { return (w * fmt2d_bits(f) + 7) / 8; }

// Commands are built in shared memory behind the request: begin(), put()..., end(), then submit().
class Drm2d {
public:
    static constexpr uint32_t kMaxWords = (abi::kDrmShmMaxBytes - sizeof(abi::DrmReq)) / 4;

    static constexpr uint32_t kMaxCmdBytes = (0xFFFFu - 9u) * 4u; // 16-bit gpu_cmd_hdr word count limit

    uint32_t width = 0, height = 0, pitch = 0, caps = 0;
    abi::Fmt2d fmt = abi::Fmt2d::kXrgb8888; // of the screen
    char driver[17]{};

    explicit Drm2d(abi::IoRing& ring) : ring_(ring) {}
    Drm2d(const Drm2d&) = delete;
    Drm2d& operator=(const Drm2d&) = delete;
    ~Drm2d() { close(); }

    bool open(uint32_t shm_bytes = abi::kDrmShmMaxBytes) {
        if (fd_ >= 0) return true;
        if (shm_bytes < abi::kDrmShmMaxBytes) shm_bytes = abi::kDrmShmMaxBytes;
        if (shm_bytes > abi::kDrmShmBulkBytes) shm_bytes = abi::kDrmShmBulkBytes;
        shm_ = ring_call(ring_, make_sqe(abi::OpCode::kShmCreate, 0, 0, shm_bytes, 0, 1));
        if (shm_ <= 0 && shm_bytes > abi::kDrmShmMaxBytes) {
            shm_bytes = abi::kDrmShmMaxBytes;
            shm_ = ring_call(ring_, make_sqe(abi::OpCode::kShmCreate, 0, 0, shm_bytes, 0, 1));
        }
        buf_ = shm_ > 0 ? reinterpret_cast<uint8_t*>(shm_map(ring_, static_cast<uint32_t>(shm_), shm_bytes)) : nullptr;
        if (!buf_) return false;
        shm_bytes_ = shm_bytes;
        max_words_ = (shm_bytes_ - static_cast<uint32_t>(sizeof(abi::DrmReq))) / 4u;
        const GpuPaths paths(gpu_card(ring_));
        do fd_ = p9_open(ring_, paths.drm, abi::kOpenRead | abi::kOpenWrite);
        while (fd_ == abi::kErrAgain);
        abi::DrmReq q{};
        q.op = static_cast<uint32_t>(abi::DrmOp::kGetResources);
        abi::DrmResp r{};
        if (fd_ < 0 || call(q, r) != 0) return false;
        width = r.width, height = r.height, pitch = r.pitch, caps = r.caps;
        if (r.shm_id && r.shm_id < static_cast<uint32_t>(abi::Fmt2d::kCount)) fmt = static_cast<abi::Fmt2d>(r.shm_id);
        for (uint32_t i = 0; i < 16; ++i) driver[i] = r.driver[i];
        return true;
    }
    void close() {
        if (fd_ >= 0) (void)ring_call(ring_, make_sqe(abi::OpCode::kClose, static_cast<uint32_t>(fd_), 0, 0, 0, 2));
        if (shm_ > 0) shm_unmap(ring_, static_cast<uint32_t>(shm_));
        fd_ = shm_ = -1, buf_ = nullptr;
        pos_ = start_ = 0;
    }

    // 2D surface; 0 on failure.
    uint32_t create(abi::Fmt2d f, uint32_t w, uint32_t h, uint32_t pitch = 0, uint32_t flags = 0) {
        abi::DrmReq q{};
        q.op = static_cast<uint32_t>(abi::DrmOp::kGemCreate), q.flags = abi::kGemFlag2d | flags;
        q.width = w, q.height = h, q.fmt = static_cast<uint32_t>(f), q.pitch = pitch;
        abi::DrmResp r{};
        return call(q, r) == 0 ? r.handle : 0;
    }
    void destroy(uint32_t handle) {
        if (!handle) return;
        abi::DrmReq q{};
        q.op = static_cast<uint32_t>(abi::DrmOp::kGemClose), q.handle = handle;
        abi::DrmResp r{};
        (void)call(q, r);
    }
    int32_t export_bo(uint32_t handle) {
        if (!handle || fd_ < 0 || !buf_) return abi::kErrInval;
        abi::DrmReq q{};
        q.op = static_cast<uint32_t>(abi::DrmOp::kGemExport), q.handle = handle;
        __builtin_memcpy(buf_, &q, sizeof(q));
        abi::Sqe w = make_sqe(abi::OpCode::kWrite, static_cast<uint32_t>(fd_), 0, sizeof(q), 0, 3);
        w.flags = abi::kSqeFlagShm | abi::kSqeFlagWaitReply;
        w.aux[0] = static_cast<uint64_t>(shm_);
        uint32_t cflags = 0;
        int32_t wr = abi::kErrAgain;
        while (wr == abi::kErrAgain) wr = ring_call_cqe(ring_, w, &cflags);
        if (wr < 0) return wr;
        return cflags > 0 ? static_cast<int32_t>(cflags - 1u) : abi::kErrNoMem;
    }
    uint32_t import_bo(int32_t cap_fd, abi::DrmResp* out_resp = nullptr) {
        if (cap_fd < 0 || fd_ < 0 || !buf_) return 0;
        abi::DrmReq q{};
        q.op = static_cast<uint32_t>(abi::DrmOp::kGemImport);
        __builtin_memcpy(buf_, &q, sizeof(q));
        abi::Sqe w = make_sqe(abi::OpCode::kWrite, static_cast<uint32_t>(fd_), 0, sizeof(q), 0, 3);
        w.flags = abi::kSqeFlagShm | abi::kSqeFlagWaitReply | abi::kSqeFlagPassFd;
        w.aux[0] = static_cast<uint64_t>(shm_);
        w.aux[2] = static_cast<uint64_t>(cap_fd);
        int32_t wr = abi::kErrAgain;
        while (wr == abi::kErrAgain) wr = ring_call(ring_, w);
        if (wr < 0) return 0;
        abi::Sqe r = make_sqe(abi::OpCode::kRead, static_cast<uint32_t>(fd_), 0, sizeof(abi::DrmResp), 0, 4);
        r.flags = abi::kSqeFlagShm;
        r.aux[0] = static_cast<uint64_t>(shm_);
        int32_t rr = abi::kErrAgain;
        while (rr == abi::kErrAgain) rr = ring_call(ring_, r);
        if (rr < static_cast<int32_t>(sizeof(abi::DrmResp))) return 0;
        abi::DrmResp resp{};
        __builtin_memcpy(&resp, buf_, sizeof(resp));
        if (out_resp) *out_resp = resp;
        return resp.status == 0 ? resp.handle : 0;
    }
    int32_t page_flip(uint32_t handle, bool vsync = true) {
        abi::DrmReq q{};
        q.op = static_cast<uint32_t>(abi::DrmOp::kPageFlip), q.handle = handle;
        q.flags = vsync ? abi::kPageFlipFlagVsync : 0u;
        abi::DrmResp r{};
        return call(q, r);
    }

    void begin(abi::GpuCmdOp op) { op_ = op, start_ = pos_, put(0); }
    void put(uint32_t v) {
        if (pos_ < max_words_) abi::wr_le32(cs() + pos_ * 4, v);
        ++pos_;
    }
    template <class... T> void put(uint32_t v, T... more) { put(v), put(static_cast<uint32_t>(more)...); }
    void end() {
        if (pos_ <= max_words_) abi::wr_le32(cs() + start_ * 4, abi::gpu_cmd_hdr(op_, static_cast<uint16_t>(pos_ - start_)));
    }
    uint32_t room() const { return pos_ < max_words_ ? max_words_ - pos_ : 0; }

    // Runs the commands built so far; 0 or a negative error.
    int32_t submit() {
        const uint32_t n = pos_;
        pos_ = 0;
        if (!n || fd_ < 0) return n ? abi::kErrInval : 0;
        if (n > max_words_) return abi::kErrNoMem;
        abi::DrmReq q{};
        q.op = static_cast<uint32_t>(abi::DrmOp::kCsSubmit), q.cs_bytes = n * 4;
        abi::DrmResp r{};
        return call(q, r);
    }

    uint32_t max_tex_write_bytes() const {
        const uint32_t cap_bytes = max_words_ > 32u ? (max_words_ - 32u) * 4u : 0u;
        return cap_bytes < kMaxCmdBytes ? cap_bytes : kMaxCmdBytes;
    }

    // Reserves a kTexWrite command directly in the SHM command stream (flushing prior commands if needed).
    // Caller writes `h` packed rows into the returned pointer; `h` is clamped to fit kMaxCmdBytes/SHM and aligned to h_align.
    uint8_t* begin_tex_write(uint32_t handle, abi::Fmt2d f, uint32_t x, uint32_t y, uint32_t w, uint32_t& h, uint32_t h_align = 1) {
        const uint32_t row = fmt2d_row(f, w);
        const uint32_t cmd_limit = max_tex_write_bytes();
        uint32_t max_h = row ? cmd_limit / row : 0u;
        if (h_align > 1u) max_h -= max_h % h_align;
        if (!max_h) return nullptr;
        if (h > max_h) h = max_h;
        const uint32_t bytes = row * h, words = 8u + (bytes + 3u) / 4u;
        if (room() < words + 24u && submit() != 0) return nullptr;
        begin(abi::GpuCmdOp::kTexWrite);
        put(handle, 0u, 0u, x, y, w, h);
        uint8_t* const dst = cs() + pos_ * 4u;
        pos_ += (bytes + 3u) / 4u;
        end();
        return dst;
    }

    // Uploads and reads pixels in the surface's own format; pitch in bytes of the client rows. kA1: x and w multiples of 8.
    bool write(uint32_t handle, abi::Fmt2d f, uint32_t x, uint32_t y, uint32_t w, uint32_t h, const void* rows, uint32_t pitch) {
        const uint32_t row = fmt2d_row(f, w);
        if (!row) return false;
        for (uint32_t at = 0; at < h;) {
            uint32_t n = h - at;
            uint8_t* const dst = begin_tex_write(handle, f, x, y + at, w, n);
            if (!dst) return false;
            if (pitch == row) __builtin_memcpy(dst, static_cast<const uint8_t*>(rows) + at * pitch, row * n);
            else
                for (uint32_t i = 0; i < n; ++i)
                    __builtin_memcpy(dst + i * row, static_cast<const uint8_t*>(rows) + (at + i) * pitch, row);
            at += n;
        }
        return submit() == 0;
    }
    bool read(uint32_t handle, abi::Fmt2d f, uint32_t x, uint32_t y, uint32_t w, uint32_t h, void* rows, uint32_t pitch) {
        constexpr uint32_t kAt = 128;
        const uint32_t row = fmt2d_row(f, w), from = (row + 3) & ~3u, band = from ? (abi::kDrmShmMaxBytes - kAt) / from : 0;
        if (!band || submit() != 0) return false;
        for (uint32_t at = 0; at < h; at += band) {
            const uint32_t n = h - at < band ? h - at : band;
            abi::DrmReq q{};
            q.op = static_cast<uint32_t>(abi::DrmOp::kReadPixels), q.flags = abi::kReadPixelsRaw, q.handle = handle;
            q.x = x, q.y = y + at, q.width = w, q.height = n;
            q.cs_shm_id = static_cast<uint32_t>(shm_), q.cs_shm_off = kAt, q.cs_bytes = from * n;
            abi::DrmResp r{};
            if (call(q, r) != 0 || r.width != w || r.height != n) return false;
            for (uint32_t i = 0; i < n; ++i)
                __builtin_memcpy(static_cast<uint8_t*>(rows) + (at + i) * pitch, buf_ + kAt + i * from, row);
        }
        return true;
    }

    // Sends q, with the command stream behind it, and waits for the answer.
    int32_t call(const abi::DrmReq& q, abi::DrmResp& r) {
        return call_shm(q, r, buf_, static_cast<uint32_t>(shm_));
    }

    // Use the payload's mapping for IPC so gpu-srv gets access to it.
    // Reserve a request/reply prefix before the caller's payload.
    int32_t call_shm(const abi::DrmReq& q, abi::DrmResp& r, uint8_t* message, uint32_t id) {
        if (fd_ < 0 || !message || !id) return abi::kErrBadFd;
        __builtin_memcpy(message, &q, sizeof(q));
        const uint32_t stream = q.op == static_cast<uint32_t>(abi::DrmOp::kCsSubmit) ? q.cs_bytes : 0;
        int32_t n = transfer(abi::OpCode::kWrite, static_cast<uint32_t>(sizeof(q)) + stream, id);
        if (n < 0) return n;
        n = transfer(abi::OpCode::kRead, sizeof(r), id);
        if (n < static_cast<int32_t>(sizeof(r))) return n < 0 ? n : abi::kErrIo;
        __builtin_memcpy(&r, message, sizeof(r));
        return r.status;
    }

private:
    uint8_t* cs() const { return buf_ + sizeof(abi::DrmReq); }
    int32_t transfer(abi::OpCode op, uint32_t bytes, uint32_t id) {
        abi::Sqe s = make_sqe(op, static_cast<uint32_t>(fd_), 0, bytes, 0, 3);
        s.flags = abi::kSqeFlagShm, s.aux[0] = id;
        int32_t r;
        do r = ring_call(ring_, s);
        while (r == abi::kErrAgain);
        return r;
    }

    abi::IoRing& ring_;
    int32_t fd_ = -1, shm_ = -1;
    uint8_t* buf_ = nullptr;
    uint32_t shm_bytes_ = 0, max_words_ = kMaxWords;
    abi::GpuCmdOp op_{};
    uint32_t pos_ = 0, start_ = 0;
};

} // namespace usr
