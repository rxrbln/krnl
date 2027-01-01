// OpenGL client DRM transport: requests and command stream submission through the shared memory window
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "gl/gl_int.h"

namespace glint {

static bool read_response(GlContext& g) {
    abi::Sqe rd = usr::make_sqe(abi::OpCode::kRead, static_cast<uint32_t>(g.drm_fd), 0, sizeof(abi::DrmResp), 0, 11);
    rd.flags = abi::kSqeFlagShm;
    rd.aux[0] = static_cast<uint32_t>(g.shm_id);
    int32_t rres = abi::kErrAgain;
    while (rres == abi::kErrAgain) rres = usr::ring_call(g.ring, rd);
    return rres == static_cast<int32_t>(sizeof(abi::DrmResp));
}

// A DRM file has one last_resp. Read it before the next write, which would
// replace it. The server holds reads behind all continuations of the CS.
// Only the header is overwritten, so the next batch may already be ready.
static bool drain_cs(GlContext& g) {
    if (!g.cs_pending) return true;
    if (!read_response(g)) return false;
    abi::DrmResp resp{};
    __builtin_memcpy(&resp, g.shm_buf, sizeof(resp));
    if (resp.op != static_cast<uint32_t>(abi::DrmOp::kCsSubmit)) return false;
    g.cs_pending = false;
    // Only a superseded frame can be reused immediately. Otherwise
    // release the oldest protected surface and advance the display queue.
    if (g.pending_front) {
        if (resp.handle == g.pending_front) {
            g.render_spare = g.pending_front;
        } else {
            g.render_spare = g.spare_bo;
            g.spare_bo = g.mailbox_bo;
            g.mailbox_bo = g.pending_front;
        }
        g.pending_front = 0;
    }
    if (resp.status || resp.vram_off) set_err(GL_INVALID_OPERATION);
    return true;
}

bool drm_call(const abi::DrmReq& req, abi::DrmResp* resp_out) {
    GlContext& g = ctx();
    if (!drain_cs(g)) return false;
    const auto* rb = reinterpret_cast<const uint8_t*>(&req);
    for (size_t i = 0; i < sizeof(req); ++i) g.shm_buf[i] = static_cast<char>(rb[i]);
    abi::Sqe wr = usr::make_sqe(abi::OpCode::kWrite, static_cast<uint32_t>(g.drm_fd), 0, sizeof(req), 0, 10);
    wr.flags = abi::kSqeFlagShm;
    wr.aux[0] = static_cast<uint32_t>(g.shm_id);
    int32_t wres = abi::kErrAgain;
    while (wres == abi::kErrAgain) wres = usr::ring_call(g.ring, wr);
    if (wres < 0) return false;
    if (!read_response(g)) return false;
    if (resp_out) {
        auto* db = reinterpret_cast<uint8_t*>(resp_out);
        for (size_t i = 0; i < sizeof(abi::DrmResp); ++i) db[i] = static_cast<uint8_t>(g.shm_buf[i]);
        if (resp_out->status == abi::kErrNoMem && req.op == static_cast<uint32_t>(abi::DrmOp::kGemCreate) && glsl_trim_spares())
            return drm_call(req, resp_out);
        return resp_out->status == 0;
    }
    return true;
}

int32_t drm_export_bo(uint32_t handle) {
    GlContext& g = ctx();
    if (!handle || !drain_cs(g)) return abi::kErrInval;
    abi::DrmReq req{};
    req.op = static_cast<uint32_t>(abi::DrmOp::kGemExport);
    req.handle = handle;
    __builtin_memcpy(g.shm_buf, &req, sizeof(req));
    abi::Sqe wr = usr::make_sqe(abi::OpCode::kWrite, static_cast<uint32_t>(g.drm_fd), 0, sizeof(req), 0, 15);
    wr.flags = abi::kSqeFlagShm | abi::kSqeFlagWaitReply;
    wr.aux[0] = static_cast<uint32_t>(g.shm_id);
    int32_t wres = abi::kErrAgain;
    uint32_t cflags = 0u;
    while (wres == abi::kErrAgain) wres = usr::ring_call_cqe(g.ring, wr, &cflags);
    if (wres < 0) return wres;
    if (cflags == 0u) return abi::kErrInval;
    return static_cast<int32_t>(cflags - 1u);
}

static bool resize_window(GlContext& g, size_t n, int32_t& window_id, char*& buf, size_t& capacity) {
    const auto len = static_cast<uint32_t>(n);
    const int32_t id = usr::ring_call(g.ring, usr::make_sqe(abi::OpCode::kShmCreate, 0, 0, len, 0, 1));
    const uintptr_t va = id > 0 ? usr::shm_map(g.ring, static_cast<uint32_t>(id), len) : 0u;
    if (!va) {
        if (id > 0) usr::shm_unmap(g.ring, static_cast<uint32_t>(id));
        return false;
    }
    const int32_t old = window_id;
    window_id = id, buf = reinterpret_cast<char*>(va), capacity = n;
    if (old > 0) {
        // Tell the server via the new or active window, never the retired one.
        abi::DrmReq r{};
        r.op = static_cast<uint32_t>(abi::DrmOp::kShmRelease);
        r.cs_shm_id = static_cast<uint32_t>(old);
        (void)drm_call(r, nullptr);
        usr::shm_unmap(g.ring, static_cast<uint32_t>(old));
    }
    return true;
}

static bool submit_cs(const uint8_t* cs, size_t cs_bytes, bool wait) {
    GlContext& g = ctx();
    if (cs_bytes == 0u || sizeof(abi::DrmReq) + cs_bytes > g.shm_bytes || !drain_cs(g)) return false;
    // Keep the same payload capacity across a flush: a large command may
    // have already reserved room. Allocation failure keeps synchronous I/O.
    const bool async = !wait && ((g.spare_bo && has_glsl(g)) || private_window(g)) &&
        (g.other_bytes == g.shm_bytes || resize_window(g, g.shm_bytes, g.other_id, g.other_buf, g.other_bytes));
    g.gpu_idle = false;
    abi::DrmReq req{};
    req.op = static_cast<uint32_t>(abi::DrmOp::kCsSubmit);
    req.cs_bytes = static_cast<uint32_t>(cs_bytes);
    const auto* rb = reinterpret_cast<const uint8_t*>(&req);
    for (size_t i = 0; i < sizeof(req); ++i) g.shm_buf[i] = static_cast<char>(rb[i]);
    if (cs != reinterpret_cast<const uint8_t*>(g.shm_buf + sizeof(req))) __builtin_memcpy(g.shm_buf + sizeof(req), cs, cs_bytes);
    abi::Sqe wr = usr::make_sqe(abi::OpCode::kWrite, static_cast<uint32_t>(g.drm_fd),
                                0, static_cast<uint32_t>(sizeof(req) + cs_bytes), 0, 12);
    wr.flags = abi::kSqeFlagShm;
    if (!async) wr.flags |= abi::kSqeFlagWaitReply;
    wr.aux[0] = static_cast<uint32_t>(g.shm_id);
    int32_t r = abi::kErrAgain;
    while (r == abi::kErrAgain) r = usr::ring_call(g.ring, wr);
    if (r < 0) return false;
    if (async) {
        const int32_t id = g.shm_id;
        char* const buf = g.shm_buf;
        g.shm_id = g.other_id, g.shm_buf = g.other_buf;
        g.other_id = id, g.other_buf = buf;
        g.cs_pending = true;
    }
    ++g.submissions;
    return true;
}

bool drm_submit_cs(const uint8_t* cs, size_t cs_bytes) {
    return submit_cs(cs, cs_bytes, true);
}

bool shm_reserve(size_t bytes) {
    GlContext& g = ctx();
    if (bytes <= g.shm_bytes) return true;
    size_t n = g.shm_bytes ? g.shm_bytes : kGlShmBytes;
    while (n < bytes) n *= 2u;
    return resize_window(g, n, g.shm_id, g.shm_buf, g.shm_bytes);
}

void drm_release_cs() {
    GlContext& g = ctx();
    if (!drain_cs(g)) set_err(GL_INVALID_OPERATION);
    if (g.other_id > 0) usr::shm_unmap(g.ring, static_cast<uint32_t>(g.other_id));
    if (g.shm_id > 0) usr::shm_unmap(g.ring, static_cast<uint32_t>(g.shm_id));
    if (g.up_id > 0) usr::shm_unmap(g.ring, static_cast<uint32_t>(g.up_id));
    g.up_id = g.other_id = g.shm_id = 0;
    g.up_buf = g.other_buf = g.shm_buf = nullptr;
    g.up_bytes = g.other_bytes = g.shm_bytes = 0;
}

uint8_t* shm_buf_map(uint32_t shm_id, uint32_t bytes) {
    if (!shm_id || !bytes) return nullptr;
    const uintptr_t va = usr::shm_map(ctx().ring, shm_id, bytes);
    return reinterpret_cast<uint8_t*>(va);
}

void shm_buf_unmap(uint32_t shm_id) {
    if (shm_id) usr::shm_unmap(ctx().ring, shm_id);
}

RectReader::RectReader(uint32_t handle, uint32_t level, uint32_t x, uint32_t y, uint32_t w, uint32_t h, uint32_t words)
    : handle_(handle), level_(level), x_(x), y_(y), w_(w), h_(h), words_(words) {
    sync_finish(); // the server would block on the GPU
    const size_t bytes = size_t{words} * 4u, want = kOff + size_t{w} * h * bytes;
    (void)shm_reserve(want < kMaxReadBytes ? want : kMaxReadBytes); // smaller tiles otherwise
    const auto cap = static_cast<uint32_t>((ctx().shm_bytes - kOff) / bytes);
    tile_w_ = w < cap ? w : cap, tile_h_ = tile_w_ ? cap / tile_w_ : 0u;
}

bool RectReader::next(ReadTile& t) {
    GlContext& g = ctx();
    while (tile_w_ && tile_h_ && at_y_ < h_) {
        const uint32_t x = at_x_, y = at_y_;
        sync_finish(); // commands between the tiles
        if ((at_x_ += tile_w_) >= w_) at_x_ = 0u, at_y_ += tile_h_;
        abi::DrmReq rp{};
        rp.op = static_cast<uint32_t>(abi::DrmOp::kReadPixels);
        rp.handle = handle_, rp.levels = level_;
        rp.x = x_ + x, rp.y = y_ + y;
        rp.width = w_ - x < tile_w_ ? w_ - x : tile_w_, rp.height = h_ - y < tile_h_ ? h_ - y : tile_h_;
        rp.cs_shm_id = static_cast<uint32_t>(g.shm_id), rp.cs_shm_off = kOff, rp.cs_bytes = rp.width * rp.height * words_ * 4u;
        abi::DrmResp resp{};
        const bool ok = drm_call(rp, &resp);
        if (!ok && !resp.status) set_err(GL_OUT_OF_MEMORY); // no reply
        if (!ok || !resp.width || resp.width > rp.width || resp.height > rp.height) continue;
        t = {x, y, resp.width, resp.height, reinterpret_cast<const uint32_t*>(g.shm_buf + kOff), words_};
        return true;
    }
    return false;
}

uint8_t* upload_cs(size_t want, size_t& avail) {
    GlContext& g = ctx();
    flush_cs();
    constexpr size_t kMin = 256u * 1024u, kCap = abi::kDrmShmBulkBytes;
    const size_t need = sizeof(abi::DrmReq) + want;
    if (need > kCap) return nullptr;
    if (g.up_bytes < need) {
        size_t sz = g.up_bytes ? g.up_bytes * 2u : kMin;
        while (sz < need) sz *= 2u;
        if (sz > kCap) sz = kCap;
        const int32_t id = usr::ring_call(g.ring, usr::make_sqe(abi::OpCode::kShmCreate, 0, 0, static_cast<uint32_t>(sz), 0, 13));
        const uintptr_t va = id > 0 ? usr::shm_map(g.ring, static_cast<uint32_t>(id), static_cast<uint32_t>(sz)) : 0;
        if (!va) {
            if (id > 0) usr::shm_unmap(g.ring, static_cast<uint32_t>(id));
            return nullptr;
        }
        if (g.up_id > 0) { // the server maps each SHM it saw until told otherwise
            abi::DrmReq r{};
            r.op = static_cast<uint32_t>(abi::DrmOp::kShmRelease);
            r.cs_shm_id = static_cast<uint32_t>(g.up_id);
            (void)drm_call(r, nullptr);
            usr::shm_unmap(g.ring, static_cast<uint32_t>(g.up_id));
        }
        g.up_id = id, g.up_buf = reinterpret_cast<char*>(va), g.up_bytes = sz;
    }
    avail = g.up_bytes - sizeof(abi::DrmReq);
    return reinterpret_cast<uint8_t*>(g.up_buf + sizeof(abi::DrmReq));
}

bool upload_submit(size_t cs_bytes) {
    GlContext& g = ctx();
    if (!cs_bytes) return true;
    if (!drain_cs(g)) return set_err(GL_INVALID_OPERATION), false;
    g.gpu_idle = false;
    abi::DrmReq req{};
    req.op = static_cast<uint32_t>(abi::DrmOp::kCsSubmit);
    req.cs_bytes = static_cast<uint32_t>(cs_bytes);
    __builtin_memcpy(g.up_buf, &req, sizeof(req));
    abi::Sqe wr = usr::make_sqe(abi::OpCode::kWrite, static_cast<uint32_t>(g.drm_fd), 0,
                                static_cast<uint32_t>(sizeof(req) + cs_bytes), 0, 14);
    wr.flags = abi::kSqeFlagShm | abi::kSqeFlagWaitReply;
    wr.aux[0] = static_cast<uint32_t>(g.up_id);
    int32_t r = abi::kErrAgain;
    while (r == abi::kErrAgain) r = usr::ring_call(g.ring, wr);
    ++g.submissions;
    if (r < 0) set_err(GL_OUT_OF_MEMORY);
    return r >= 0;
}

void sleep_ms(uint32_t ms) { usr::sleep_ms(ctx().ring, ms); }

uint64_t now_us() { return usr::clock_us(ctx().ring); }

void PollWait::pause() {
    constexpr uint32_t kYieldUs = 20000, kClockPolls = 16;
    const bool sleep = elapsed_us() >= kYieldUs;
    if (sleep) sleep_ms(1u);
    else if (++polls % kClockPolls) return;
    const uint64_t t = now_us();
    now = t ? t : now + 100u;
}

// The kernel copies a standalone kPresent inline. The caller can keep
// building in the current SHM window while the preceding draw stream owns
// the other one. One read after both writes retires the pair.
static bool present_after_flush(GlContext& g) {
    constexpr size_t bytes = 7u * sizeof(uint32_t);
    uint8_t msg[sizeof(abi::DrmReq) + bytes];
    static_assert(sizeof(msg) <= sizeof(abi::IpcMsg::data));
    abi::DrmReq req{};
    req.op = static_cast<uint32_t>(abi::DrmOp::kCsSubmit);
    req.flags = abi::kCsSubmitPrevious;
    req.cs_bytes = bytes;
    __builtin_memcpy(msg, &req, sizeof(req));
    __builtin_memcpy(msg + sizeof(req), cs_buf(), bytes);
    auto wr = usr::make_sqe(abi::OpCode::kWrite, static_cast<uint32_t>(g.drm_fd),
                            reinterpret_cast<uintptr_t>(msg), sizeof(msg), 0, 12);
    int32_t r = abi::kErrAgain;
    while (r == abi::kErrAgain) r = usr::ring_call(g.ring, wr);
    if (r != static_cast<int32_t>(sizeof(msg))) return false;
    ++g.submissions;
    return true;
}

bool flush_cs(bool wait, uint32_t* dropped) {
    GlContext& g = ctx();
    if (g.imm_pending) glsl_imm_flush();
    if (g.cs_pos == 0u) {
        if (!wait || drain_cs(g)) return true;
        set_err(GL_INVALID_OPERATION);
        return false;
    }
    // dropped is requested only for a mailbox swap. A prior swap still
    // needs its own reply to determine which display buffer is free.
    const bool pair = !wait && dropped && g.cs_pending && !g.pending_front &&
                      (g.caps & abi::kDrmCapCsPrevious) && g.cs_pos == 7u * sizeof(uint32_t);
    bool ok = pair ? present_after_flush(g) : submit_cs(cs_buf(), g.cs_pos, wait);
    // submit_cs can fall back to synchronous I/O if the alternate
    // command window is unavailable. Consume the mailbox reply here.
    if (ok && dropped && !g.cs_pending) {
        abi::DrmResp resp{};
        if (read_response(g)) __builtin_memcpy(&resp, g.shm_buf, sizeof(resp));
        if (resp.op == static_cast<uint32_t>(abi::DrmOp::kCsSubmit) && !resp.status)
            *dropped = resp.handle;
        else
            ok = false;
    }
    if (!ok) set_err(GL_INVALID_OPERATION);
    g.cs_pos = 0u;
    return ok;
}

// Commands larger than the batch limit travel alone after their sender grows the window.
void cs_reserve(size_t bytes) {
    if (ctx().imm_pending) glsl_imm_flush();
    if (ctx().cs_pos + bytes > cs_capacity(ctx())) flush_cs();
}

void cs_push(uint32_t v) {
    GlContext& g = ctx();
    if (g.imm_pending) glsl_imm_flush();
    abi::wr_le32(cs_buf() + g.cs_pos, v);
    g.cs_pos += 4u;
}

} // namespace glint
