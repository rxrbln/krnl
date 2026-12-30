// User-space freestanding heap: TLSF pools over OpCode::kMap
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "usr/usr.h"
#include "../common/ring_client.h"
#include "../common/session.h"
#include "../common/tlsf.h"

namespace usr {

namespace {

abi::IoRing* g_heap_ring = nullptr;
Session*     g_session = nullptr;
Mutex        g_heap_lock;
heap::Tlsf   g_heap;
size_t       g_heap_mapped = 0;

class HeapGuard {
    abi::IoRing* ring_ = heap_ring();

public:
    HeapGuard() { if (ring_) g_heap_lock.lock(*ring_); }
    ~HeapGuard() { if (ring_) g_heap_lock.unlock(*ring_); }
    HeapGuard(const HeapGuard&) = delete;
    HeapGuard& operator=(const HeapGuard&) = delete;
    abi::IoRing* ring() const { return ring_; }
};

// Each pool costs the task a VMA: grow by half the heap, at least 16 KiB. Heap pages are mapped
// eagerly because kernel copies into user buffers do not fault in lazy pages.
bool grow_heap(abi::IoRing* ring, size_t n) {
    if (!ring) return false;
    const size_t need = heap::Tlsf::pool_bytes_for(n);
    if (!need) return false;
    const size_t step = g_heap_mapped / 2u > 16384u ? g_heap_mapped / 2u : 16384u;
    const size_t exact = (need + 4095u) & ~static_cast<size_t>(4095u);
    size_t map_len = exact > step ? exact : (step + 4095u) & ~static_cast<size_t>(4095u);
    void* mem = map_pages(*ring, map_len);
    if (!mem && map_len > exact) mem = map_pages(*ring, map_len = exact);
    if (!mem) return false;
    if (!g_heap.add_pool(mem, map_len)) {
        ring_call(*ring, make_sqe(abi::OpCode::kUnmap, 0, reinterpret_cast<uintptr_t>(mem), static_cast<uint32_t>(map_len), 0, 907));
        return false;
    }
    g_heap_mapped += map_len;
    return true;
}

void* allocate(const HeapGuard& g, size_t size, heap::Tlsf::List* list, void*& idle_out, size_t& idle_bytes) {
    void* p = g_heap.alloc(size, list);
    if (!p && grow_heap(g.ring(), size)) p = g_heap.alloc(size, list);
    if (g.ring() && g_heap.take_idle(idle_out, idle_bytes)) {
        g_heap_mapped -= idle_bytes;
    } else {
        idle_out = nullptr;
        idle_bytes = 0;
    }
    return p;
}

void unmap_idle(abi::IoRing* ring, void* idle, size_t bytes) {
    if (ring && idle && bytes) {
        ring_call(*ring, make_sqe(abi::OpCode::kUnmap, 0, reinterpret_cast<uintptr_t>(idle), static_cast<uint32_t>(bytes), 0, 907));
    }
}

} // namespace

// Idempotent so libraries can make sure the heap exists without dropping the caller's blocks.
void init_heap(abi::IoRing* ring) {
    if (!g_heap_ring) g_heap_ring = ring;
}

[[gnu::weak]] abi::IoRing* heap_ring() { return g_heap_ring; }
[[gnu::weak]] Session*& heap_session() { return g_session; }

void Session::open() {
    Session*& current = heap_session();
    outer_ = current, current = this;
}

void Session::close() {
    heap_session() = outer_;
    const HeapGuard g;
    g_heap.keep(blocks_, outer_ ? &outer_->blocks_ : nullptr);
}

void Session::fail() {
    heap_session() = outer_;
    {
        const HeapGuard g;
        g_heap.release_all(blocks_);
    }
    longjmp(env_, 1);
}

void heap_fork_begin() { if (abi::IoRing* r = heap_ring()) g_heap_lock.lock(*r); }
void heap_fork_end(bool child) {
    if (child) g_heap_lock.reset();
    else if (abi::IoRing* r = heap_ring()) g_heap_lock.unlock(*r);
}

void* malloc(size_t size) {
    if (size == 0) return nullptr;
    Session* const s = heap_session();
    void* p;
    void* idle = nullptr;
    size_t idle_bytes = 0;
    abi::IoRing* ring = nullptr;
    {
        const HeapGuard g;
        ring = g.ring();
        p = allocate(g, size, s ? &s->blocks_ : nullptr, idle, idle_bytes);
    }
    unmap_idle(ring, idle, idle_bytes);
    if (!p && s) s->fail();
    return p;
}

void free(void* ptr) {
    if (!ptr) return;
    void* idle = nullptr;
    size_t idle_bytes = 0;
    abi::IoRing* ring = nullptr;
    {
        const HeapGuard g;
        ring = g.ring();
        g_heap.release(ptr);
        if (ring && g_heap.take_idle(idle, idle_bytes)) g_heap_mapped -= idle_bytes;
    }
    while (idle) {
        unmap_idle(ring, idle, idle_bytes);
        idle = nullptr;
        idle_bytes = 0;
        const HeapGuard g;
        ring = g.ring();
        if (ring && g_heap.take_idle(idle, idle_bytes)) g_heap_mapped -= idle_bytes;
    }
}

void* realloc(void* ptr, size_t size) {
    if (!ptr) return malloc(size);
    if (size == 0) {
        free(ptr);
        return nullptr;
    }
    Session* const s = heap_session();
    void* np = nullptr;
    void* idle = nullptr;
    size_t idle_bytes = 0;
    abi::IoRing* ring = nullptr;
    {
        const HeapGuard g;
        ring = g.ring();
        if (void* p = g_heap.resize(ptr, size)) return p;
        const size_t old = g_heap.usable(ptr);
        if (!old) return nullptr;
        if ((np = allocate(g, size, s ? &s->blocks_ : nullptr, idle, idle_bytes))) {
            __builtin_memcpy(np, ptr, old < size ? old : size);
            g_heap.release(ptr);
        }
    }
    unmap_idle(ring, idle, idle_bytes);
    if (np) return np;
    if (s) s->fail();
    return nullptr;
}

size_t usable_size(const void* ptr) {
    const HeapGuard g;
    return g_heap.usable(ptr);
}

size_t str_len(const char* s) {
    size_t n = 0;
    while (s[n] != '\0') ++n;
    return n;
}

bool str_eq(const char* a, const char* b) {
    size_t i = 0;
    while (a[i] != '\0' && b[i] != '\0') {
        if (a[i] != b[i]) return false;
        ++i;
    }
    return a[i] == '\0' && b[i] == '\0';
}

int32_t open(abi::IoRing& ring, const char* path, uint32_t flags) {
    int32_t r = abi::kErrAgain;
    while (r == abi::kErrAgain) {
        r = p9_open(ring, path, flags);
    }
    return r;
}

int32_t read(abi::IoRing& ring, int32_t fd, void* buf, size_t len) {
    return p9_read(ring, fd, buf, len);
}

int32_t write(abi::IoRing& ring, int32_t fd, const void* buf, size_t len) {
    return ring_call(ring, make_sqe(abi::OpCode::kWrite, static_cast<uint32_t>(fd),
                                    reinterpret_cast<uintptr_t>(buf),
                                    static_cast<uint32_t>(len), 0, 901));
}

int32_t close(abi::IoRing& ring, int32_t fd) {
    return ring_call(ring, make_sqe(abi::OpCode::kClose, static_cast<uint32_t>(fd), 0, 0, 0, 902));
}

int32_t bind(abi::IoRing& ring, const char* alias, const char* target) {
    abi::Sqe sqe = make_sqe(abi::OpCode::kBind, 0,
                            reinterpret_cast<uintptr_t>(alias),
                            static_cast<uint32_t>(str_len(alias)), 0, 903);
    sqe.aux[0] = reinterpret_cast<uintptr_t>(target);
    sqe.aux[1] = static_cast<uint64_t>(str_len(target));
    return ring_call(ring, sqe);
}

int32_t unlink(abi::IoRing& ring, const char* path) {
    int32_t r = abi::kErrAgain;
    while (r == abi::kErrAgain) {
        r = ring_call(ring, make_sqe(abi::OpCode::kUnlink, 0,
                                     reinterpret_cast<uintptr_t>(path),
                                     static_cast<uint32_t>(str_len(path)), 0, 908));
    }
    return r;
}

int32_t pipe(abi::IoRing& ring, int32_t fds[2]) {
    return ring_call(ring, make_sqe(abi::OpCode::kPipe, 0,
                                    reinterpret_cast<uintptr_t>(fds),
                                    sizeof(int32_t) * 2, 0, 904));
}

int32_t spawn(abi::IoRing& ring, const char* mod_name, uint32_t flags) {
    return ring_call(ring, make_sqe(abi::OpCode::kSpawn, 0,
                                    reinterpret_cast<uintptr_t>(mod_name),
                                    static_cast<uint32_t>(str_len(mod_name)), flags, 905));
}

int32_t wait(abi::IoRing& ring, int32_t task_id) {
    int32_t code = abi::kErrAgain;
    while (code == abi::kErrAgain) {
        code = ring_call(ring, make_sqe(abi::OpCode::kWait, static_cast<uint32_t>(task_id), 0, 0, 0, 906));
    }
    return code;
}

void* map_pages(abi::IoRing& ring, size_t bytes) {
    if (static_cast<uint32_t>(bytes) != bytes) return nullptr;
    uint64_t va = 0;
    abi::Sqe sqe = make_sqe(abi::OpCode::kMap, 0, 0, static_cast<uint32_t>(bytes), 0, 907);
    sqe.aux[0] = reinterpret_cast<uintptr_t>(&va);
    if (ring_call(ring, sqe) != 0 || va == 0) return nullptr;
    return reinterpret_cast<void*>(static_cast<uintptr_t>(va));
}

[[noreturn]] void exit(abi::IoRing& ring, uint32_t code) {
    queue_exit(ring, code);
    abi::sys_ring_enter(&ring, 0);
    for (;;) {}
}

} // namespace usr
