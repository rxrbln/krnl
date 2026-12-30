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
    // The GPU reads them: pipe_draw drivers, and draw_tris drivers with hw_sys_map
    static bool gpu_reads(const fb::FbDev* d) { return d->pipe_draw || (d->draw_tris && d->hw_sys_map); }
    static bool offered(const fb::FbDev* d) {
        return d && !d->hw_lost && d->pixels && (!gpu_reads(d) || (d->hw_sys_map && d->hw_sys_unmap && d->hw_fence && d->hw_fence_passed));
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
        if (d->hw_lost) return abi::kErrReset;
        const uint32_t page = page_bytes(ring);
        if (!page || bytes == 0 || bytes > ~uint64_t{0} - page) return abi::kErrNoMem;
        bytes = (bytes + page - 1u) & ~uint64_t{page - 1u};
        const uint64_t cli_lim = client_limit(d);
        const uint64_t cli_used = this->bytes(pid);
        if (bytes > ~uint32_t{0} || d->sys_used > d->sys_limit || bytes > d->sys_limit - d->sys_used ||
            cli_used > cli_lim || bytes > cli_lim - cli_used) return abi::kErrNoMem;
        const auto len = static_cast<uint32_t>(bytes);
        abi::Sqe q = usr::make_sqe(abi::OpCode::kShmCreate, pid, 0, len, abi::kShmDmaPages, 201);
        q.aux[2] = gpu_reads(d) ? d->sys_max_addr : 0;
        const int32_t id = usr::ring_call(ring, q);
        if (id <= 0) return abi::kErrNoMem;
        SharedBuf b;
        b.shm_id = static_cast<uint32_t>(id), b.pid = pid, b.bytes = bytes;
        uint64_t va = 0;
        q = usr::make_sqe(abi::OpCode::kShmMap, b.shm_id, 0, 0, 0, 201);
        q.aux[0] = reinterpret_cast<uintptr_t>(&va);
        if (usr::ring_call(ring, q) == 0) b.cpu = reinterpret_cast<uint8_t*>(static_cast<uintptr_t>(va));
        // Reserve accounting before exposing any DMA address. Even a failed
        // map can leave translations live until a device reset.
        SharedBuf* held = b.cpu ? all_.insert(ring, b.shm_id, b) : nullptr;
        if (!held) return give(ring, b), abi::kErrNoMem;
        d->sys_used += bytes;
        if (gpu_reads(d) && !map(ring, d, *held, page)) {
            release(ring, d, b.shm_id);
            return d->hw_lost ? abi::kErrReset : abi::kErrNoMem;
        }
        return out = *held, 0;
    }

    // No queued work uses it. After a reset that failed the GPU may still do so: reap() frees it later.
    void release(abi::IoRing& ring, fb::FbDev* d, uint32_t shm_id) {
        SharedBuf* held = all_.find(shm_id);
        if (!held) return;
        if (d->hw_lost || (down_ && held->off)) return void(held->closed = true);
        const SharedBuf b = *held;
        if (b.off) d->hw_sys_unmap(d, b.off);
        // A failed TLB invalidation leaves the device able to DMA into these pages.
        if (b.off && d->hw_lost) return void(held->closed = true);
        all_.erase(shm_id);
        d->sys_used -= b.bytes;
        give(ring, b);
    }
    void reset(const fb::GpuReset& r) {
        const uint32_t bit = 1u << (r.engine & 31u);
        down_ = r.ok ? down_ & ~bit : down_ | bit;
    }
    void revive() { down_ = 0; } // the driver has a new ring: nothing from before runs
    void reap(abi::IoRing& ring, fb::FbDev* d) {
        if (d->hw_lost || down_) return;
        for (size_t i = all_.size(); i-- > 0;)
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
