// IoRing validation and shared unsigned integer formatting
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include <cstdio>
#include <cstring>
#include <functional>

#define sys_ring_enter host_sys_ring_enter
#include "abi/syscall.h"
#undef sys_ring_enter
namespace abi {
intptr_t sys_ring_enter(IoRing* ring, uintptr_t flags);
}
#include "user/common/ring_client.h"

namespace {

std::function<intptr_t(abi::IoRing*)> on_enter;
unsigned checks = 0, failed = 0;

void check(bool ok, const char* what) {
    ++checks;
    if (!ok) {
        ++failed;
        std::printf("FAIL: %s\n", what);
    }
}

void test_counters() {
    check(abi::ring_counters_valid(0, abi::kRingCapacity, 0, abi::kRingCapacity), "full queues are valid");
    check(!abi::ring_counters_valid(0, abi::kRingCapacity + 1, 0, 0), "excess SQ occupancy is invalid");
    check(!abi::ring_counters_valid(0, 0, 0, abi::kRingCapacity + 1), "excess CQ occupancy is invalid");
    check(abi::ring_counters_valid(~0u - 15u, 0, 0, 0), "wrapped SQ counters are valid");
    check(!abi::ring_counters_valid(~0u - 15u, 1, 0, 0), "wrapped excess SQ occupancy is invalid");
}

void test_format_uint() {
    struct Case { uint64_t value; const char* text; };
    static constexpr Case cases[] = {
        {0, "0"}, {9, "9"}, {10, "10"}, {UINT32_MAX, "4294967295"},
        {uint64_t{UINT32_MAX} + 1u, "4294967296"}, {999999999999ULL, "999999999999"},
        {UINT64_MAX, "18446744073709551615"},
    };
    for (const Case& c : cases) {
        char tmp[24]{};
        const size_t n = abi::format_uint(c.value, tmp);
        check(std::strcmp(tmp, c.text) == 0 && n == std::strlen(c.text), "shared decimal conversion");
        char out[32]{};
        const size_t pos = usr::append_uint(out, 0, c.value);
        check(pos == n && std::strcmp(out, c.text) == 0, "userspace decimal conversion");
    }
    char hex[24]{};
    check(abi::format_hex(0, false, hex) == 1 && std::strcmp(hex, "0") == 0, "zero hexadecimal conversion");
    check(abi::format_hex(0xABCDEF, true, hex) == 6 && std::strcmp(hex, "ABCDEF") == 0, "uppercase hexadecimal conversion");
    check(abi::format_hex(UINT64_MAX, false, hex) == 16 && std::strcmp(hex, "ffffffffffffffff") == 0,
          "64-bit hexadecimal conversion");
}

void test_full_submission() {
    abi::IoRing ring{};
    usr::ring_init(ring);
    ring.sq_tail = abi::kRingCapacity;
    ring.cq_tail = abi::kRingCapacity;
    ring.sq[0].user_data = 0xDEADBEEFu;
    on_enter = [](abi::IoRing*) { return intptr_t{0}; };
    const abi::Sqe sqe = usr::make_sqe(abi::OpCode::kNop, 0, 0, 0, 0, 42);
    check(!usr::ring_push(ring, sqe), "an undrained full SQ rejects the push");
    check(ring.sq_tail == abi::kRingCapacity && ring.sq[0].user_data == 0xDEADBEEFu,
          "a failed push preserves the existing SQE and tail");
    check(usr::ring_call(ring, sqe) == abi::kErrWouldBlock, "a synchronous call reports the full SQ");

    usr::ring_init(ring);
    ring.sq_tail = abi::kRingCapacity;
    ring.cq_tail = abi::kRingCapacity;
    on_enter = [](abi::IoRing* r) {
        r->sq_head = 1;
        r->cq_head = 1;
        return intptr_t{1};
    };
    check(usr::ring_push(ring, sqe), "a push retries after entry makes room");
    check(ring.sq_tail == abi::kRingCapacity + 1 && ring.sq[0].user_data == 42,
          "the recovered push writes once at the wrapped tail");

    usr::ring_init(ring);
    ring.sq_tail = abi::kRingCapacity;
    ring.cq_tail = abi::kRingCapacity;
    on_enter = [](abi::IoRing*) { return intptr_t{abi::kErrPerm}; };
    check(usr::ring_call(ring, sqe) == abi::kErrPerm, "the error of an entry for room reaches the caller");
}

// Completes every request with the address it asks for as the result
void complete(abi::IoRing* r) {
    while (r->sq_head != r->sq_tail && r->cq_tail - r->cq_head < r->capacity) {
        const abi::Sqe q = r->sq[r->sq_head++ & r->mask];
        r->cq[r->cq_tail++ & r->mask] = abi::Cqe{.user_data = q.user_data, .result = static_cast<int32_t>(q.addr), .flags = 9};
    }
}

void test_correlated_call() {
    abi::IoRing ring{};
    usr::ring_init(ring);
    ring.cq[0] = abi::Cqe{.user_data = 99, .result = 111, .flags = 1};
    ring.cq[1] = abi::Cqe{.user_data = 100, .result = 222, .flags = 2};
    ring.cq_tail = 2;
    on_enter = [](abi::IoRing* r) { return complete(r), intptr_t{1}; };
    const abi::Sqe sqe = usr::make_sqe(abi::OpCode::kNop, 0, 7, 0, 0, 42);
    uint32_t flags = 0;
    check(usr::ring_call_cqe(ring, sqe, &flags) == 7 && flags == 9,
          "a synchronous call takes its own out-of-order CQE");
    check(ring.cq_head == 1 && ring.cq_tail == 3, "only the matching CQE is consumed");
    abi::Cqe cqe{};
    check(usr::ring_pop_cqe(ring, cqe) && cqe.user_data == 99 && cqe.result == 111,
          "the first unrelated CQE stays first");
    check(usr::ring_pop_cqe(ring, cqe) && cqe.user_data == 100 && cqe.result == 222,
          "the second unrelated CQE keeps its order");
    check(!usr::ring_pop_cqe(ring, cqe), "no stale CQE remains");
}

// All calls of libc use one ring and few tags, those of a signal handler, too.
void test_calls_of_handlers() {
    static abi::IoRing ring;
    usr::ring_init(ring);
    static int depth;
    depth = 0;
    static int32_t inner;
    on_enter = [](abi::IoRing* r) {
        complete(r);
        if (!depth++) inner = usr::ring_call(*r, usr::make_sqe(abi::OpCode::kNop, 0, 2, 0, 0, 42));
        return intptr_t{1};
    };
    const int32_t outer = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kNop, 0, 1, 0, 0, 42));
    check(inner == 2 && outer == 1, "a handler's call and the one it interrupted get their own results");
    check(ring.cq_head == ring.cq_tail, "nothing remains of them");

    on_enter = [](abi::IoRing* r) { return complete(r), intptr_t{1}; };
    bool own = true;
    for (int32_t n = 0; n < 40; ++n) {
        usr::ring_push(ring, usr::make_sqe(abi::OpCode::kNop, 0, 1000, 0, 0, 42)); // a handler left it by siglongjmp()
        (void)usr::ring_enter(ring);
        own &= usr::ring_call(ring, usr::make_sqe(abi::OpCode::kNop, 0, static_cast<uintptr_t>(n), 0, 0, 42)) == n;
    }
    check(own, "calls after one that never took its result get their own");
}

} // namespace

namespace abi {
intptr_t sys_ring_enter(IoRing* ring, uintptr_t) { return on_enter(ring); }
}

int main() {
    test_counters();
    test_format_uint();
    test_full_submission();
    test_correlated_call();
    test_calls_of_handlers();
    std::printf("ring: %u checks, %u failed\n", checks, failed);
    return failed != 0;
}
