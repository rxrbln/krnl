// Buffers whose pages a client shares with the GPU (kGemFlagShm with kGemFlagBuffer, docs/gpu-shared-memory.md)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "abi/ring.h"
#include "common/shm_map.h"
#include "core/vec.h"
#include "drivers/fb_drv.h"

namespace gpusrv {

struct SharedBuf {
    uint32_t shm_id = 0, pid = 0; // pid: the client it was made for
    uint64_t bytes = 0, off = 0;  // off: where the GPU reaches it, 0: only the CPU does
    uint8_t* cpu = nullptr;
    bool closed = false; // waits for a reset that works
};

class SharedBufs {
public:
    static bool offered(const fb::FbDev* d) {
        return d && d->pixels && (!d->pipe_draw || (d->hw_sys_map && d->hw_sys_unmap && d->hw_fence && d->hw_fence_passed));
    }
    static uint64_t client_limit(const fb::FbDev* d) { return offered(d) ? d->sys_limit / 2 : 0; }
    bool has(uint32_t shm_id) const { return all_.find(shm_id); }
    uint64_t bytes(uint32_t pid = 0) const { // of one client or of all
        uint64_t n = 0;
        for (size_t i = 0; i < all_.size(); ++i) if (!pid || all_[i].val.pid == pid) n += all_[i].val.bytes;
        return n;
    }

    // Zeroed pages for at least `bytes`, which only gpu-srv and the client can map
    int32_t create(abi::IoRing& ring, fb::FbDev* d, uint32_t pid, uint64_t bytes, SharedBuf& out) {
        const uint32_t page = page_bytes(ring);
        if (!page) return abi::kErrNoMem;
        bytes = (bytes + page - 1u) & ~uint64_t{page - 1u};
        if (bytes > ~uint32_t{0} || d->sys_used + bytes > d->sys_limit || this->bytes(pid) + bytes > client_limit(d)) return abi::kErrNoMem;
        const auto len = static_cast<uint32_t>(bytes);
        abi::Sqe q = usr::make_sqe(abi::OpCode::kShmCreate, pid, 0, len, abi::kShmDmaPages, 201);
        q.aux[2] = d->pipe_draw ? d->sys_max_addr : 0;
        const int32_t id = usr::ring_call(ring, q);
        if (id <= 0) return abi::kErrNoMem;
        SharedBuf b;
        b.shm_id = static_cast<uint32_t>(id), b.pid = pid, b.bytes = bytes;
        uint64_t va = 0;
        q = usr::make_sqe(abi::OpCode::kShmMap, b.shm_id, 0, 0, 0, 201);
        q.aux[0] = reinterpret_cast<uintptr_t>(&va);
        if (usr::ring_call(ring, q) == 0) b.cpu = reinterpret_cast<uint8_t*>(static_cast<uintptr_t>(va));
        if (!b.cpu || (d->pipe_draw && !map(ring, d, b, page)) || !all_.insert(ring, b.shm_id, b)) {
            if (b.off) d->hw_sys_unmap(d, b.off);
            return give(ring, b), abi::kErrNoMem;
        }
        d->sys_used += bytes;
        return out = b, 0;
    }

    // No queued work uses it. After a reset that failed the GPU may still do so: reap() frees it later.
    void release(abi::IoRing& ring, fb::FbDev* d, uint32_t shm_id) {
        SharedBuf* held = all_.find(shm_id);
        if (!held) return;
        if (down_ && held->off) return void(held->closed = true);
        const SharedBuf b = *held;
        all_.erase(shm_id);
        if (b.off) d->hw_sys_unmap(d, b.off);
        d->sys_used -= b.bytes;
        give(ring, b);
    }
    void reset(const fb::GpuReset& r) {
        const uint32_t bit = 1u << (r.engine & 31u);
        down_ = r.ok ? down_ & ~bit : down_ | bit;
    }
    void reap(abi::IoRing& ring, fb::FbDev* d) {
        for (size_t i = down_ ? 0 : all_.size(); i-- > 0;)
            if (all_[i].val.closed) release(ring, d, all_[i].id);
    }

private:
    usr::IdMap<SharedBuf> all_;
    uint32_t page_ = 0;
    uint32_t down_ = 0; // engines that the last reset did not bring back

    uint32_t page_bytes(abi::IoRing& ring) { // of the kernel: what it maps of the smallest object
        if (page_) return page_;
        const int32_t id = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kShmCreate, 0, 0, 1, 0, 201));
        if (id <= 0) return 0;
        uint64_t va = 0, bytes = 0;
        abi::Sqe q = usr::make_sqe(abi::OpCode::kShmMap, static_cast<uint32_t>(id), 0, 0, 0, 201);
        q.aux[0] = reinterpret_cast<uintptr_t>(&va), q.aux[1] = reinterpret_cast<uintptr_t>(&bytes);
        if (usr::ring_call(ring, q) == 0) page_ = static_cast<uint32_t>(bytes);
        (void)usr::ring_call(ring, usr::make_sqe(abi::OpCode::kShmUnmap, static_cast<uint32_t>(id), 0, 0, 0, 201));
        return page_;
    }
    static bool map(abi::IoRing& ring, fb::FbDev* d, SharedBuf& b, uint32_t page) {
        const auto n = static_cast<uint32_t>(b.bytes / page);
        gpu::Vec<uint64_t> bus;
        if (!bus.resize(n)) return false;
        abi::Sqe q = usr::make_sqe(abi::OpCode::kDmaAlloc, b.shm_id, 0, static_cast<uint32_t>(b.bytes), abi::kDmaShmPages, 201);
        q.aux[0] = reinterpret_cast<uintptr_t>(bus.data());
        return usr::ring_call(ring, q) == 0 && d->hw_sys_map(d, bus.data(), n, page, b.cpu, b.off);
    }
    static void give(abi::IoRing& ring, const SharedBuf& b) {
        (void)usr::ring_call(ring, usr::make_sqe(abi::OpCode::kShmUnmap, b.shm_id, 0, 0, 0, 201));
    }
};

} // namespace gpusrv
