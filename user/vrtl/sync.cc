// vrtl: threads and what they wait for
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "sync.h"

#include "common/ring_client.h"
#include "libc/fcntl.h"
#include "libc/unistd.h"

namespace vrtl {

namespace {

abi::IoRing& thread_ring() {
    thread_local abi::IoRing ring{};
    thread_local bool ready = false;
    if (!ready) {
        usr::ring_init(ring);
        ready = true;
    }
    return ring;
}

} // namespace

void futex_wait(uint32_t& word, uint32_t value, uint64_t ns) {
    if (ns == 0) return;
    abi::Sqe s = usr::make_sqe(abi::OpCode::kFutexWait, 0, reinterpret_cast<uintptr_t>(&word), sizeof(word), value, 1);
    if (ns != kNever) s.aux[1] = ns / 1000u + 1u;
    usr::ring_call(thread_ring(), s);
}

void futex_wake(uint32_t& word, uint32_t count) {
    usr::futex_wake(thread_ring(), &word, count);
}

void Event::signal(uint32_t threads) {
    __atomic_add_fetch(&_count, 1u, __ATOMIC_SEQ_CST);
    if (__atomic_load_n(&_waiting, __ATOMIC_SEQ_CST)) futex_wake(_count, threads);
}

void Event::wait(uint32_t seen, uint64_t ns) {
    __atomic_add_fetch(&_waiting, 1u, __ATOMIC_SEQ_CST);
    while (count() == seen) {
        futex_wait(_count, seen, ns);
        if (ns != kNever) break;
    }
    __atomic_sub_fetch(&_waiting, 1u, __ATOMIC_SEQ_CST);
}

Waker::~Waker() {
    for (const int fd : _fds)
        if (fd >= 0) close(fd);
}

bool Waker::open() {
    if (pipe(_fds) != 0) return false;
    for (const int fd : _fds) fcntl(fd, F_SETFL, O_NONBLOCK);
    return true;
}

void Waker::wake() {
    if (__atomic_exchange_n(&_woken, true, __ATOMIC_SEQ_CST)) return;
    const uint8_t one = 1;
    (void)!write(_fds[1], &one, sizeof(one));
}

void Waker::clear(bool force) {
    if (!force && !__atomic_load_n(&_woken, __ATOMIC_SEQ_CST)) return;
    uint8_t bytes[8];
    for (;;) {
        const ssize_t r = read(_fds[0], bytes, sizeof(bytes));
        if (r < static_cast<ssize_t>(sizeof(bytes))) break;
    }
    __atomic_store_n(&_woken, false, __ATOMIC_SEQ_CST);
}

} // namespace vrtl
