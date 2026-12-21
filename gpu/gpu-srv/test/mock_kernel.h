// Runs gpu/gpu-srv/main.cc in a thread of a host test, with the kernel calls it needs
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "abi/ring.h"
#include "abi/syscall.h"
#include "abi/vdso.h"
#include <chrono>
#include <condition_variable>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <map>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace mock {

struct Request {
    abi::IpcMsg msg{};
    int32_t result = 0;
    bool done = false;
};

struct Kernel {
    std::mutex m;
    std::condition_variable wake, answered;
    std::deque<Request*> queue;
    std::map<uint32_t, Request*> open; // received, not answered
    std::map<uint32_t, std::vector<uint8_t>> shm;
    std::map<uint32_t, uint32_t> granted; // objects of the server: the client that may map them
    uint32_t next_shm = 5000;
    std::map<std::string, uint32_t> endpoints;
    uint32_t next_req = 1;
    std::string log;            // /dev/cons
    uint32_t polls = 0;         // receives that did not wait
    std::vector<uint32_t> order; // clients in the order their requests were answered
    std::map<uint32_t, uint32_t> files; // /dev/dri/card0 of each process when post() names no file
    std::vector<uint32_t> shm_unmapped; // objects the server unmapped, in order
    uint32_t dma_client_pages = 0;      // pages of objects the server made reachable by the device
    static constexpr const char* kDrm = "/dev/dri/card0";

    int32_t call(const abi::Sqe& s) {
        const auto op = static_cast<abi::OpCode>(s.opcode);
        const auto* addr = reinterpret_cast<const char*>(static_cast<uintptr_t>(s.addr));
        std::unique_lock<std::mutex> lock(m);
        switch (op) {
        case abi::OpCode::kServe: {
            const auto n = static_cast<uint32_t>(endpoints.size());
            endpoints[std::string(addr, s.len)] = n;
            wake.notify_all();
            return static_cast<int32_t>(n);
        }
        case abi::OpCode::kIpcRecv: {
            if (s.op_flags & abi::kIpcRecvNoWait) {
                ++polls;
                if (queue.empty()) return abi::kErrAgain;
            }
            if (s.op_flags & abi::kIpcRecvTimeout) {
                if (!wake.wait_for(lock, std::chrono::milliseconds(s.aux[1]), [&] { return !queue.empty(); })) return abi::kErrAgain;
            }
            wake.wait(lock, [&] { return !queue.empty(); });
            Request* r = queue.front();
            queue.pop_front();
            r->msg.req_id = next_req++, open[r->msg.req_id] = r;
            memcpy(reinterpret_cast<void*>(static_cast<uintptr_t>(s.addr)), &r->msg, sizeof(r->msg));
            return static_cast<int32_t>(r->msg.req_id);
        }
        case abi::OpCode::kIpcReply: {
            if (s.aux[0] == abi::kReplyWorking) return 0;
            const auto it = open.find(s.handle);
            if (it == open.end()) printf("reply to unknown request %u\n", s.handle), abort();
            it->second->result = static_cast<int32_t>(s.op_flags), it->second->done = true;
            order.push_back(it->second->msg.client_id);
            open.erase(it);
            answered.notify_all();
            return 0;
        }
        case abi::OpCode::kShmMap: {
            const auto it = shm.find(s.handle);
            if (it == shm.end()) return abi::kErrNoEnt;
            *reinterpret_cast<uint64_t*>(static_cast<uintptr_t>(s.aux[0])) = reinterpret_cast<uintptr_t>(it->second.data());
            if (s.aux[1]) *reinterpret_cast<uint64_t*>(static_cast<uintptr_t>(s.aux[1])) = it->second.size();
            return 0;
        }
        case abi::OpCode::kShmCreate:
            shm[next_shm].resize((size_t{s.len} + 4095) & ~size_t{4095}), granted[next_shm] = s.handle;
            return static_cast<int32_t>(next_shm++);
        case abi::OpCode::kShmUnmap: return shm_unmapped.push_back(s.handle), granted.erase(s.handle) ? shm.erase(s.handle), 0 : 0;
        case abi::OpCode::kDmaAlloc: { // pages at the addresses of the host
            const auto it = shm.find(s.handle);
            if (it == shm.end() || s.op_flags != abi::kDmaShmPages || s.len > it->second.size()) return abi::kErrInval;
            for (uint32_t i = 0; i < s.len / 4096; ++i)
                reinterpret_cast<uint64_t*>(static_cast<uintptr_t>(s.aux[0]))[i] = reinterpret_cast<uintptr_t>(it->second.data()) + i * 4096;
            dma_client_pages += s.len / 4096;
            return 0;
        }
        case abi::OpCode::kMap: {
            const size_t n = (size_t{s.len} + 4095) & ~size_t{4095};
            void* p = aligned_alloc(4096, n);
            if (p) memset(p, 0, n);
            *reinterpret_cast<uint64_t*>(static_cast<uintptr_t>(s.aux[0])) = reinterpret_cast<uintptr_t>(p);
            return p ? 0 : abi::kErrNoMem;
        }
        case abi::OpCode::kUnmap: free(reinterpret_cast<void*>(static_cast<uintptr_t>(s.addr))); return 0;
        case abi::OpCode::kOpen: return 3;
        case abi::OpCode::kWrite: log.append(addr, s.len); return static_cast<int32_t>(s.len);
        default: return 0;
        }
    }

    // A client's blocking request with the payload at the start of its object. Requests of the DRM device go to
    // the process' own open of it (opened on first use, closed by kClose) or, fid != 0, to that one.
    void post(Request& r, uint32_t pid, abi::OpCode op, uint32_t shm_id, uint32_t len, const char* file = kDrm, uint64_t offset = 0,
              uint32_t fid = 0, uint16_t uid = 0) {
        const bool drm = !strcmp(file, kDrm) && op != abi::OpCode::kOpen;
        if (drm && !fid) {
            std::unique_lock<std::mutex> lock(m);
            const auto it = files.find(pid);
            fid = it != files.end() ? it->second : 0;
            if (op == abi::OpCode::kClose && it != files.end()) files.erase(it);
        }
        if (drm && !fid) {
            const int32_t f = open_drm(pid, uid);
            if (f <= 0) printf("open of %s refused: %d\n", kDrm, f), abort();
            std::unique_lock<std::mutex> lock(m);
            fid = files[pid] = static_cast<uint32_t>(f);
        }
        std::unique_lock<std::mutex> lock(m);
        wake.wait(lock, [&] { return endpoints.count(file); });
        r = {};
        r.msg.client_id = pid, r.msg.op = static_cast<uint32_t>(op), r.msg.len = len, r.msg.shm_id = shm_id;
        r.msg.reserved = endpoints[file], r.msg.file_offset = offset, r.msg.fid = fid, r.msg.client_uid = uid;
        queue.push_back(&r);
        wake.notify_all();
    }
    // A new open of the DRM device (the server tracks opens): its fid, or an error
    int32_t open_drm(uint32_t pid, uint16_t uid = 0) {
        Request r;
        post(r, pid, abi::OpCode::kOpen, 0, 1, kDrm, 0, 0, uid);
        return wait(r);
    }
    // The last descriptor of the open went; sender: the process that closed it, maybe not the opener
    void close_drm(uint32_t sender, uint32_t fid) {
        Request r;
        post(r, sender, abi::OpCode::kClose, 0, 0, kDrm, 0, fid);
        (void)wait(r);
    }
    int32_t wait(Request& r) {
        std::unique_lock<std::mutex> lock(m);
        answered.wait(lock, [&] { return r.done; });
        return r.result;
    }
};
inline Kernel g_kernel;

} // namespace mock

namespace abi {
// Host processes have no krnl vDSO page. Give the server the same
// monotonic clock interface without reading a guest virtual address.
inline bool mock_vdso_monotonic_timespec(uint64_t* sec, uint32_t* nsec) {
    using namespace std::chrono;
    const auto ns = duration_cast<nanoseconds>(steady_clock::now().time_since_epoch()).count();
    *sec = ns / 1000000000;
    *nsec = ns % 1000000000;
    return true;
}

inline intptr_t mock_ring_enter(IoRing* ring, uintptr_t) {
    while (ring->sq_head != ring->sq_tail) {
        const Sqe s = ring->sq[ring->sq_head & ring->mask];
        Cqe c{};
        c.user_data = s.user_data, c.result = mock::g_kernel.call(s);
        ring->cq[ring->cq_tail & ring->mask] = c;
        ++ring->cq_tail, ++ring->sq_head;
    }
    return 0;
}
} // namespace abi

namespace usr {
void init_heap(abi::IoRing*) {}
void* malloc(size_t n) { return std::malloc(n); }
void free(void* p) { std::free(p); }
void* map_pages(abi::IoRing&, size_t bytes) { // as libusr: kMap
    uint64_t va = 0;
    abi::Sqe sqe{};
    sqe.opcode = static_cast<uint8_t>(abi::OpCode::kMap), sqe.len = static_cast<uint32_t>(bytes), sqe.aux[0] = reinterpret_cast<uintptr_t>(&va);
    return mock::g_kernel.call(sqe) == 0 ? reinterpret_cast<void*>(static_cast<uintptr_t>(va)) : nullptr;
}
} // namespace usr
namespace i2c {
void clock_init(abi::IoRing&) {}
} // namespace i2c

#define vdso_monotonic_timespec mock_vdso_monotonic_timespec
#define sys_ring_enter mock_ring_enter
#define _start server_main
#include "gpu-srv/main.cc"
#include "gpu-srv/drm_cs.cc"
#include "gpu-srv/drm_ctl.cc"
#undef _start
#undef vdso_monotonic_timespec

#ifndef GPU_TEST_REAL_I915
// This server has no Pineview display. Decline device-specific operations
// so the tests exercise the generic presentation and scheduling paths.
namespace fb::i915 {
bool pnv_upload;
uintptr_t idle_pc[16];
uint64_t idle_ticks[16], idle_calls[16];
bool pineview_options(FbDev*, bool, bool, bool) { return false; }
void pineview_sync_copy(FbDev*) {}
bool pineview_padded_flip(FbDev*, uint64_t, bool) { return false; }
bool pineview_finish_latch() { return false; }
bool pineview_latch_pending() { return false; }
} // namespace fb::i915
#endif
