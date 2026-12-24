// Host tests of drivers: answers the calls of the driver with a clock of its own and lets a device model work in between
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <sys/mman.h>

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <functional>
#include <string>

#define sys_ring_enter host_sys_ring_enter // the system call of the host is not ours
#include "abi/syscall.h"
#undef sys_ring_enter
#include "abi/pci.h"
#include "abi/ring.h"

namespace fake {

inline uint64_t now_us = 1;
inline std::function<void()> device;       // looks at its registers and memory, at every call and after the time has moved
inline bool irq_pending = false;           // set by the device
inline bool irq_works = true;
inline uint64_t sleep_until = 0;
inline bool dma_on = false;                // the driver has asked for DMA
inline uint64_t dma_bytes = 0; // allocated and not freed
inline uint32_t served = 0, unserved = 0;
inline uint32_t working = 0;               // calls of usr::still_working()
inline std::string log;
inline std::function<bool(const abi::Sqe&, int32_t&)> handler; // a test's own answer to a call, before the defaults

inline void pass(uint64_t us) {
    now_us += us;
    if (device) device();
}

// A call that blocks returns kErrAgain first, as in the kernel; the repeated one tells what ended the wait.
inline int32_t timed(uint32_t ms, bool wakes_on_irq) {
    if (wakes_on_irq && irq_pending && irq_works) {
        irq_pending = false;
        sleep_until = 0;
        return 1;
    }
    if (sleep_until && now_us >= sleep_until) {
        sleep_until = 0;
        return 0;
    }
    if (!sleep_until) sleep_until = now_us + ms * 1000u;
    while (now_us < sleep_until && !(wakes_on_irq && irq_pending && irq_works)) pass(100);
    return abi::kErrAgain;
}

inline int32_t call(const abi::Sqe& q) {
    pass(1);
    if (int32_t r = 0; handler && handler(q, r)) return r;
    auto* at = reinterpret_cast<char*>(static_cast<uintptr_t>(q.addr));
    switch (static_cast<abi::OpCode>(q.opcode)) {
    case abi::OpCode::kClock:
        *reinterpret_cast<abi::ClockTime*>(at) = {now_us / 1000000, static_cast<uint32_t>(now_us % 1000000) * 1000, 0};
        return 0;
    case abi::OpCode::kYield: pass(5); return 0;
    case abi::OpCode::kIrqClaim: return 0;
    case abi::OpCode::kDevMap: return q.op_flags == abi::kDevMapPciDmaOn ? (dma_on = true, 0) : abi::kErrInval;
    case abi::OpCode::kSleep: return timed(q.op_flags, false);
    case abi::OpCode::kIrqPoll: {
        const bool pending = irq_pending && irq_works;
        irq_pending = false;
        return pending ? 1 : 0;
    }
    case abi::OpCode::kIrqWait: return timed(q.op_flags, true);
    case abi::OpCode::kServe: return static_cast<int32_t>(++served);
    case abi::OpCode::kUnserve: ++unserved; return 0;
    case abi::OpCode::kIpcReply: ++working; return 0;
    case abi::OpCode::kOpen: return std::string(at, q.len) == "/dev/time" ? 3 : 4;
    case abi::OpCode::kClose: return 0;
    case abi::OpCode::kRead: return snprintf(at, q.len, "uptime_ms=0 ticks=0 us=%llu", static_cast<unsigned long long>(now_us));
    case abi::OpCode::kWrite: log.append(at, q.len); return static_cast<int32_t>(q.len);
    case abi::OpCode::kDmaAlloc: {
        void* p = mmap(at, (q.len + 4095u) & ~4095u, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS | (at ? MAP_FIXED : 0), -1, 0);
        if (p == MAP_FAILED) return abi::kErrNoMem;
        if (!at) *reinterpret_cast<uint64_t*>(static_cast<uintptr_t>(q.aux[1])) = reinterpret_cast<uintptr_t>(p);
        dma_bytes += q.len;
        *reinterpret_cast<uint64_t*>(static_cast<uintptr_t>(q.aux[0])) = reinterpret_cast<uintptr_t>(p);
        return 0;
    }
    case abi::OpCode::kUnmap: dma_bytes -= q.len; return munmap(at, q.len) ? abi::kErrInval : 0;
    default: fprintf(stderr, "unexpected call %u\n", static_cast<unsigned>(q.opcode)); abort();
    }
}

} // namespace fake

namespace abi {
inline intptr_t sys_ring_enter(IoRing* ring, uintptr_t) {
    while (ring->sq_head != ring->sq_tail) {
        const Sqe q = ring->sq[ring->sq_head & ring->mask];
        ring->sq_head = ring->sq_head + 1u;
        Cqe& c = ring->cq[ring->cq_tail & ring->mask];
        c.user_data = q.user_data;
        c.result = fake::call(q);
        ring->cq_tail = ring->cq_tail + 1u;
    }
    return 0;
}
} // namespace abi

#include "usr/usr.h"

namespace usr {
void init_heap(abi::IoRing*) {}
void* malloc(size_t n) { return ::malloc(n); }
void* realloc(void* p, size_t n) { return ::realloc(p, n); }
void free(void* p) { ::free(p); }
} // namespace usr

namespace fake {
inline unsigned checks = 0, failed = 0;
inline void check(bool ok, const char* what, int line) {
    ++checks;
    if (ok) return;
    ++failed;
    fprintf(stderr, "line %d: %s\n", line, what);
}
inline int result(const char* name) {
    printf("%s: %u checks, %u failed\n", name, checks, failed);
    return failed ? 1 : 0;
}
} // namespace fake
#define CHECK(x) fake::check((x), #x, __LINE__)
