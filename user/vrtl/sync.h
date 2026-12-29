// vrtl: threads and what they wait for
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "clock.h"
#include "libc/pthread.h"

#include <stdint.h>

namespace vrtl {

class Mutex {
public:
    bool try_lock() { return pthread_mutex_trylock(&_mutex) == 0; }
    void lock() { pthread_mutex_lock(&_mutex); }
    void unlock() { pthread_mutex_unlock(&_mutex); }

private:
    pthread_mutex_t _mutex = PTHREAD_MUTEX_INITIALIZER;
};

class Guard {
public:
    explicit Guard(Mutex& mutex) : _mutex(mutex) { _mutex.lock(); }
    ~Guard() { _mutex.unlock(); }
    Guard(const Guard&) = delete;
    Guard& operator=(const Guard&) = delete;

private:
    Mutex& _mutex;
};

// Waits while the word has the value, up to ns; it may return early.
void futex_wait(uint32_t& word, uint32_t value, uint64_t ns = kNever);
void futex_wake(uint32_t& word, uint32_t count = 0); // 0: all

// Counts signals. A thread takes the count, looks for work, and waits for another count if there is none.
class Event {
public:
    uint32_t count() const { return __atomic_load_n(&_count, __ATOMIC_SEQ_CST); }
    void signal(uint32_t threads = 0); // wakes that many, 0: all
    void wait(uint32_t seen, uint64_t ns = kNever); // up to ns; it may return early then

private:
    uint32_t _count = 0, _waiting = 0;
};

// A signal for a thread that waits in poll()
class Waker {
public:
    ~Waker();
    bool open();
    int fd() const { return _fds[0]; }
    void wake();
    void clear(bool force = false); // before the thread looks for work; force=true when poll saw POLLIN

private:
    int _fds[2] = {-1, -1};
    bool _woken = false;
};

class Thread {
public:
    template <class T, void (T::*run)()> bool start(T& object) {
        return _running = pthread_create(&_thread, nullptr, [](void* o) -> void* { return (static_cast<T*>(o)->*run)(), nullptr; }, &object) == 0;
    }
    void join() {
        if (_running) pthread_join(_thread, nullptr);
        _running = false;
    }

private:
    pthread_t _thread{};
    bool _running = false;
};

} // namespace vrtl
