// libvk transport: /dev/dri/card0 requests through a shared memory window
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "vk/vk_int.h"
#include "abi/endian.h"
#include "common/ring_client.h"
#include "usr/usr.h"

namespace vki {

namespace {

constexpr size_t kShmBytes = 64u * 1024u;

struct Transport {
    uint32_t refs = 0;
    abi::IoRing ring{};
    bool ring_ready = false;
    int32_t fd = -1, shm_id = -1;
    uint8_t* shm = nullptr;
    Conn conn;
};
Transport g_tp;

int32_t ring_retry(const abi::Sqe& s) {
    int32_t r = usr::ring_call(g_tp.ring, s);
    while (r == abi::kErrAgain) r = usr::ring_call(g_tp.ring, s);
    return r;
}

// "[libvk] <what> <code>" on the console: why no device is available.
void log_fail(const char* what, int32_t code) {
    char m[96];
    size_t n = 0;
    auto put = [&](const char* s) {
        while (*s && n + 1 < sizeof(m)) m[n++] = *s++;
    };
    put("[libvk] "), put(what), put(" ");
    char d[12];
    size_t k = 0;
    uint32_t v = code < 0 ? 0u - static_cast<uint32_t>(code) : static_cast<uint32_t>(code);
    do d[k++] = static_cast<char>('0' + v % 10), v /= 10;
    while (v);
    if (code < 0) put("-");
    while (k && n + 1 < sizeof(m)) m[n++] = d[--k];
    put("\n");
    int32_t fd = usr::p9_open(g_tp.ring, "/dev/cons", abi::kOpenWrite);
    while (fd == abi::kErrAgain) fd = usr::p9_open(g_tp.ring, "/dev/cons", abi::kOpenWrite);
    if (fd < 0) return;
    ring_retry(usr::make_sqe(abi::OpCode::kWrite, static_cast<uint32_t>(fd), reinterpret_cast<uintptr_t>(m),
                             static_cast<uint32_t>(n), 0, 206));
    ring_retry(usr::make_sqe(abi::OpCode::kClose, static_cast<uint32_t>(fd), 0, 0, 0, 207));
}

void teardown() {
    if (g_tp.fd >= 0) ring_retry(usr::make_sqe(abi::OpCode::kClose, static_cast<uint32_t>(g_tp.fd), 0, 0, 0, 205));
    if (g_tp.shm_id > 0) usr::shm_unmap(g_tp.ring, static_cast<uint32_t>(g_tp.shm_id));
    g_tp.fd = g_tp.shm_id = -1;
    g_tp.shm = nullptr;
}

} // namespace

bool drm_call(const abi::DrmReq& req, abi::DrmResp* out) {
    if (g_tp.fd < 0 || !g_tp.shm) return false;
    __builtin_memcpy(g_tp.shm, &req, sizeof(req));
    abi::Sqe wr = usr::make_sqe(abi::OpCode::kWrite, static_cast<uint32_t>(g_tp.fd), 0, sizeof(req), 0, 201);
    wr.flags = abi::kSqeFlagShm;
    wr.aux[0] = static_cast<uint32_t>(g_tp.shm_id);
    if (ring_retry(wr) < 0) return false;
    abi::Sqe rd = usr::make_sqe(abi::OpCode::kRead, static_cast<uint32_t>(g_tp.fd), 0, sizeof(abi::DrmResp), 0, 202);
    rd.flags = abi::kSqeFlagShm;
    rd.aux[0] = static_cast<uint32_t>(g_tp.shm_id);
    if (ring_retry(rd) < static_cast<int32_t>(sizeof(abi::DrmResp))) return false;
    abi::DrmResp r;
    __builtin_memcpy(&r, g_tp.shm, sizeof(r));
    if (out) *out = r;
    return r.status == 0;
}

uint8_t* drm_shm(uint32_t& shm_id, size_t& bytes) {
    shm_id = static_cast<uint32_t>(g_tp.shm_id);
    bytes = kShmBytes;
    return g_tp.shm;
}

bool drm_open(Conn& c) {
    if (g_tp.refs) {
        ++g_tp.refs;
        c = g_tp.conn;
        return true;
    }
    if (!g_tp.ring_ready) {
        usr::ring_init(g_tp.ring);
        usr::init_heap(&g_tp.ring);
        g_tp.ring_ready = true;
    }
    const int32_t id = usr::ring_call(g_tp.ring, usr::make_sqe(abi::OpCode::kShmCreate, 0, 0, kShmBytes, 0, 200));
    const uintptr_t va = id > 0 ? usr::shm_map(g_tp.ring, static_cast<uint32_t>(id), kShmBytes) : 0;
    if (!va) {
        log_fail("shared memory window failed:", id);
        if (id > 0) usr::shm_unmap(g_tp.ring, static_cast<uint32_t>(id));
        return false;
    }
    g_tp.shm_id = id;
    g_tp.shm = reinterpret_cast<uint8_t*>(va);
    int32_t fd = usr::p9_open(g_tp.ring, "/dev/dri/card0", abi::kOpenRead | abi::kOpenWrite);
    while (fd == abi::kErrAgain) fd = usr::p9_open(g_tp.ring, "/dev/dri/card0", abi::kOpenRead | abi::kOpenWrite);
    if (fd < 0) return log_fail("open /dev/dri/card0 failed:", fd), teardown(), false;
    g_tp.fd = fd;

    Conn n;
    abi::DrmReq q{};
    q.op = static_cast<uint32_t>(abi::DrmOp::kGetResources);
    abi::DrmResp r{};
    if (!drm_call(q, &r)) return log_fail("DRM resources query failed, status", r.status), teardown(), false;
    n.width = r.width, n.height = r.height, n.caps = r.caps, n.vram_bytes = r.size;
    for (size_t i = 0; i + 1 < sizeof(n.driver); ++i) n.driver[i] = r.driver[i];
    if (n.caps & abi::kDrmCapPipe) {
        abi::DrmReq pc{};
        pc.op = static_cast<uint32_t>(abi::DrmOp::kPipeCaps);
        pc.cs_shm_id = static_cast<uint32_t>(g_tp.shm_id);
        pc.cs_shm_off = sizeof(abi::DrmReq);
        pc.cs_bytes = sizeof(abi::PipeCaps);
        abi::DrmResp pr{};
        if (drm_call(pc, &pr)) __builtin_memcpy(&n.pipe, g_tp.shm + sizeof(abi::DrmReq), sizeof(n.pipe));
        else log_fail("pipe caps query failed, status", pr.status);
        // per format capabilities: the entry count, then one word per PipeFmt
        abi::DrmReq fq{};
        fq.op = static_cast<uint32_t>(abi::DrmOp::kFormatCaps);
        fq.cs_shm_id = static_cast<uint32_t>(g_tp.shm_id);
        fq.cs_shm_off = sizeof(abi::DrmReq);
        fq.cs_bytes = static_cast<uint32_t>(kShmBytes - sizeof(abi::DrmReq));
        abi::DrmResp fr{};
        if (drm_call(fq, &fr) && fr.size >= 4) {
            const uint8_t* fc = g_tp.shm + sizeof(abi::DrmReq);
            const uint32_t cnt = abi::rd_le32(fc), got = (fr.size - 4) / 4, have = got < cnt ? got : cnt;
            constexpr uint32_t kN = static_cast<uint32_t>(abi::PipeFmt::kCount);
            for (uint32_t i = 0; i < have && i < kN; ++i) n.fmt_caps[i] = abi::rd_le32(fc + 4 + i * 4);
            n.has_fmt_caps = true;
        }
    } else {
        log_fail("no programmable pipe on this display device, caps", static_cast<int32_t>(n.caps));
    }
    g_tp.conn = n;
    g_tp.refs = 1;
    c = n;
    return true;
}

void drm_close() {
    if (g_tp.refs && --g_tp.refs == 0) teardown();
}

uint64_t host_now_us() { return g_tp.ring_ready ? usr::clock_us(g_tp.ring) : 0; }

void host_sleep_ms(uint32_t ms) {
    if (g_tp.ring_ready) (void)ring_retry(usr::make_sqe(abi::OpCode::kSleep, 0, 0, 0, ms, 0));
}

} // namespace vki
