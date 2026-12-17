// libvk transport: /dev/dri/card0 requests through shared memory windows, one per concurrent caller
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "vk/vk_int.h"
#include "abi/endian.h"
#include "common/mem.h"
#include "common/ring_client.h"
#include "usr/usr.h"

namespace vki {

namespace {

constexpr size_t kShmBytes = kWindowBytes;

// A ring and a request window, used by one thread at a time; the ring stays within one page
struct alignas(2048) Slot {
    abi::IoRing ring{};
    int32_t shm_id = -1;
    uint8_t* shm = nullptr;
    Slot* next_free = nullptr;
    Slot* next_all = nullptr;
    void* mem = nullptr; // what usr::malloc returned
};

} // namespace

// An open of /dev/dri/card0: a client of gpu-srv with its own objects
struct DrmFile {
    int32_t fd = -1;
    Lock lock; // a request and its answer: gpu-srv answers the descriptor, not the window
};

namespace {

struct Transport {
    uint32_t refs = 0;
    abi::IoRing ring{}; // the heap's
    bool ring_ready = false;
    DrmFile file;       // the instance's
    Conn conn;
    Slot* free = nullptr;  // idle slots
    Slot* all = nullptr;   // every slot, for teardown
    volatile uint32_t pool = 0; // spin lock of the two lists: held without system calls
    Lock open_lock;        // drm_open / drm_close
};
Transport g_tp;

void pool_lock() {
    while (__atomic_exchange_n(&g_tp.pool, 1u, __ATOMIC_ACQUIRE)) {
        while (__atomic_load_n(&g_tp.pool, __ATOMIC_RELAXED)) {
        }
    }
}
void pool_unlock() { __atomic_store_n(&g_tp.pool, 0u, __ATOMIC_RELEASE); }

int32_t ring_retry(abi::IoRing& ring, const abi::Sqe& s) {
    int32_t r = usr::ring_call(ring, s);
    while (r == abi::kErrAgain) r = usr::ring_call(ring, s);
    return r;
}

Slot* slot_new() {
    void* m = usr::malloc(sizeof(Slot) + alignof(Slot));
    if (!m) return nullptr;
    auto* s = new (reinterpret_cast<void*>((reinterpret_cast<uintptr_t>(m) + alignof(Slot) - 1) & ~(uintptr_t{alignof(Slot)} - 1))) Slot();
    s->mem = m;
    usr::ring_init(s->ring);
    const int32_t id = usr::ring_call(s->ring, usr::make_sqe(abi::OpCode::kShmCreate, 0, 0, kShmBytes, 0, 200));
    const uintptr_t va = id > 0 ? usr::shm_map(s->ring, static_cast<uint32_t>(id), kShmBytes) : 0;
    if (!va) {
        if (id > 0) usr::shm_unmap(s->ring, static_cast<uint32_t>(id));
        usr::free(m);
        return nullptr;
    }
    s->shm_id = id, s->shm = reinterpret_cast<uint8_t*>(va);
    pool_lock();
    s->next_all = g_tp.all, g_tp.all = s;
    pool_unlock();
    return s;
}

Slot* slot_get() {
    pool_lock();
    Slot* s = g_tp.free;
    if (s) g_tp.free = s->next_free;
    pool_unlock();
    return s ? s : slot_new();
}

void slot_put(Slot* s) {
    if (!s) return;
    pool_lock();
    s->next_free = g_tp.free, g_tp.free = s;
    pool_unlock();
}

// Unmaps and frees every slot; none may be in use
void slots_release() {
    pool_lock();
    Slot* s = g_tp.all;
    g_tp.all = g_tp.free = nullptr;
    pool_unlock();
    while (s) {
        Slot* n = s->next_all;
        usr::shm_unmap(s->ring, static_cast<uint32_t>(s->shm_id));
        usr::free(s->mem);
        s = n;
    }
}

bool slot_call(Slot& s, DrmFile& f, const abi::DrmReq& req, abi::DrmResp* out) {
    if (f.fd < 0) return false;
    __builtin_memcpy(s.shm, &req, sizeof(req));
    abi::Sqe wr = usr::make_sqe(abi::OpCode::kWrite, static_cast<uint32_t>(f.fd), 0, sizeof(req), 0, 201);
    wr.flags = abi::kSqeFlagShm;
    wr.aux[0] = static_cast<uint32_t>(s.shm_id);
    abi::Sqe rd = usr::make_sqe(abi::OpCode::kRead, static_cast<uint32_t>(f.fd), 0, sizeof(abi::DrmResp), 0, 202);
    rd.flags = abi::kSqeFlagShm;
    rd.aux[0] = static_cast<uint32_t>(s.shm_id);
    f.lock.lock();
    const bool ok = ring_retry(s.ring, wr) >= 0 && ring_retry(s.ring, rd) >= static_cast<int32_t>(sizeof(abi::DrmResp));
    f.lock.unlock();
    if (!ok) return false;
    abi::DrmResp r;
    __builtin_memcpy(&r, s.shm, sizeof(r));
    if (out) *out = r;
    return r.status == 0;
}

// "[libvk] <what> <code>" on the console: why no device is available.
void log_fail(abi::IoRing& ring, const char* what, int32_t code) {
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
    int32_t fd = usr::p9_open(ring, "/dev/cons", abi::kOpenWrite);
    while (fd == abi::kErrAgain) fd = usr::p9_open(ring, "/dev/cons", abi::kOpenWrite);
    if (fd < 0) return;
    ring_retry(ring, usr::make_sqe(abi::OpCode::kWrite, static_cast<uint32_t>(fd), reinterpret_cast<uintptr_t>(m),
                                   static_cast<uint32_t>(n), 0, 206));
    ring_retry(ring, usr::make_sqe(abi::OpCode::kClose, static_cast<uint32_t>(fd), 0, 0, 0, 207));
}

int32_t open_card(abi::IoRing& ring) {
    int32_t fd = usr::p9_open(ring, "/dev/dri/card0", abi::kOpenRead | abi::kOpenWrite);
    while (fd == abi::kErrAgain) fd = usr::p9_open(ring, "/dev/dri/card0", abi::kOpenRead | abi::kOpenWrite);
    return fd;
}

void teardown(Slot* s) {
    if (g_tp.file.fd >= 0) ring_retry(s->ring, usr::make_sqe(abi::OpCode::kClose, static_cast<uint32_t>(g_tp.file.fd), 0, 0, 0, 205));
    g_tp.file.fd = -1;
    slots_release(); // s too
}

} // namespace

void* window_get(uint8_t*& data, uint32_t& id, size_t& bytes) {
    Slot* s = slot_get();
    data = s ? s->shm : nullptr, id = s ? static_cast<uint32_t>(s->shm_id) : 0, bytes = s ? kShmBytes : 0;
    return s;
}

void window_put(void* slot) { slot_put(static_cast<Slot*>(slot)); }

bool window_call(void* slot, DrmFile* f, const abi::DrmReq& req, abi::DrmResp* resp) {
    return slot && slot_call(*static_cast<Slot*>(slot), f ? *f : g_tp.file, req, resp);
}

bool drm_call(const abi::DrmReq& req, abi::DrmResp* out, DrmFile* f) {
    Window w(f);
    return w.call(req, out);
}

DrmFile* drm_file_open() {
    DrmFile* f = usr::make<DrmFile>();
    Slot* s = f ? slot_get() : nullptr;
    if (s) f->fd = open_card(s->ring);
    slot_put(s);
    if (f && f->fd < 0) usr::destroy(f), f = nullptr;
    return f;
}

void drm_file_close(DrmFile* f) {
    if (!f) return;
    Slot* s = slot_get();
    if (s) ring_retry(s->ring, usr::make_sqe(abi::OpCode::kClose, static_cast<uint32_t>(f->fd), 0, 0, 0, 208));
    slot_put(s);
    usr::destroy(f);
}

// The calling thread's ring, as the heap lock uses it (libc's per thread ring, else the heap's)
void lock_wait(volatile uint32_t* w, uint32_t v) {
    if (abi::IoRing* r = usr::heap_ring()) usr::futex_wait(*r, w, v);
}

void lock_wake(volatile uint32_t* w) {
    if (abi::IoRing* r = usr::heap_ring()) usr::futex_wake(*r, w, 1);
}

uint8_t* buf_map(uint32_t shm_id, size_t bytes) {
    Slot* s = slot_get();
    const uintptr_t va = s ? usr::shm_map(s->ring, shm_id, static_cast<uint32_t>(bytes)) : 0;
    slot_put(s);
    return reinterpret_cast<uint8_t*>(va);
}

void buf_unmap(uint32_t shm_id) {
    Slot* s = slot_get();
    if (s) usr::shm_unmap(s->ring, shm_id);
    slot_put(s);
}

bool drm_open(Conn& c) {
    if (!__atomic_load_n(&g_tp.ring_ready, __ATOMIC_ACQUIRE)) {
        // the first call of the process comes before any other thread uses libvk
        usr::ring_init(g_tp.ring);
        usr::init_heap(&g_tp.ring);
        __atomic_store_n(&g_tp.ring_ready, true, __ATOMIC_RELEASE);
    }
    Guard g(g_tp.open_lock);
    if (g_tp.refs) {
        ++g_tp.refs;
        c = g_tp.conn;
        return true;
    }
    Slot* s = slot_get();
    if (!s) return log_fail(g_tp.ring, "shared memory window failed:", 0), false;
    const int32_t fd = open_card(s->ring);
    if (fd < 0) return log_fail(s->ring, "open /dev/dri/card0 failed:", fd), teardown(s), false;
    g_tp.file.fd = fd;

    Conn n;
    abi::DrmReq q{};
    q.op = static_cast<uint32_t>(abi::DrmOp::kGetResources);
    abi::DrmResp r{};
    if (!slot_call(*s, g_tp.file, q, &r)) return log_fail(s->ring, "DRM resources query failed, status", r.status), teardown(s), false;
    n.width = r.width, n.height = r.height, n.caps = r.caps, n.vram_bytes = r.size;
    if ((n.caps & abi::kDrmCapShmBuffer) && r.vram_off) n.host_bytes = uint64_t{r.vram_off} << 20;
    for (size_t i = 0; i + 1 < sizeof(n.driver); ++i) n.driver[i] = r.driver[i];
    if (n.caps & abi::kDrmCapPipe) {
        abi::DrmReq pc{};
        pc.op = static_cast<uint32_t>(abi::DrmOp::kPipeCaps);
        pc.cs_shm_id = static_cast<uint32_t>(s->shm_id);
        pc.cs_shm_off = sizeof(abi::DrmReq);
        pc.cs_bytes = sizeof(abi::PipeCaps);
        abi::DrmResp pr{};
        if (slot_call(*s, g_tp.file, pc, &pr)) __builtin_memcpy(&n.pipe, s->shm + sizeof(abi::DrmReq), sizeof(n.pipe));
        else log_fail(s->ring, "pipe caps query failed, status", pr.status);
        // per format capabilities: the entry count, then one word per PipeFmt
        abi::DrmReq fq{};
        fq.op = static_cast<uint32_t>(abi::DrmOp::kFormatCaps);
        fq.cs_shm_id = static_cast<uint32_t>(s->shm_id);
        fq.cs_shm_off = sizeof(abi::DrmReq);
        fq.cs_bytes = static_cast<uint32_t>(kShmBytes - sizeof(abi::DrmReq));
        abi::DrmResp fr{};
        if (slot_call(*s, g_tp.file, fq, &fr) && fr.size >= 4) {
            const uint8_t* fc = s->shm + sizeof(abi::DrmReq);
            const uint32_t cnt = abi::rd_le32(fc), got = (fr.size - 4) / 4, have = got < cnt ? got : cnt;
            constexpr uint32_t kN = static_cast<uint32_t>(abi::PipeFmt::kCount);
            for (uint32_t i = 0; i < have && i < kN; ++i) n.fmt_caps[i] = abi::rd_le32(fc + 4 + i * 4);
            n.has_fmt_caps = true;
        }
    } else {
        log_fail(s->ring, "no programmable pipe on this display device, caps", static_cast<int32_t>(n.caps));
    }
    slot_put(s);
    g_tp.conn = n;
    g_tp.refs = 1;
    c = n;
    return true;
}

void drm_close() {
    Guard g(g_tp.open_lock);
    if (!g_tp.refs || --g_tp.refs) return;
    Slot* s = slot_get();
    if (s) teardown(s);
}

uint64_t host_now_us() {
    if (!__atomic_load_n(&g_tp.ring_ready, __ATOMIC_ACQUIRE)) return 0;
    Slot* s = slot_get();
    const uint64_t t = s ? usr::clock_us(s->ring) : 0;
    slot_put(s);
    return t;
}

void host_sleep_ms(uint32_t ms) {
    if (!__atomic_load_n(&g_tp.ring_ready, __ATOMIC_ACQUIRE)) return;
    Slot* s = slot_get();
    if (s) (void)ring_retry(s->ring, usr::make_sqe(abi::OpCode::kSleep, 0, 0, 0, ms, 0));
    slot_put(s);
}

} // namespace vki
