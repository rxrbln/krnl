// Persistent lightweight SMP worker pool for 2D/3D software rendering
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <atomic>
#include <pthread.h>
#include <stdint.h>
#include <unistd.h>

namespace gpu::sw_pool {

constexpr int kMaxThreads = 4;

namespace detail {

struct Pool {
    pthread_mutex_t dispatch_mu = PTHREAD_MUTEX_INITIALIZER;
    pthread_mutex_t mu = PTHREAD_MUTEX_INITIALIZER;
    pthread_cond_t cv_go = PTHREAD_COND_INITIALIZER;
    pthread_cond_t cv_done = PTHREAD_COND_INITIALIZER;
    void (*fn)(int tid, void* ctx) = nullptr;
    void* ctx = nullptr;
    int nt = 1;
    uint32_t gen = 0;
    std::atomic<int> remaining{0};
    int ncpus = 0;
    int started = 0;
    pthread_t tids[kMaxThreads] = {};

    static void* worker_main(void* arg) {
        const int tid = static_cast<int>(reinterpret_cast<uintptr_t>(arg));
        Pool& p = instance();
        uint32_t seen = 0;
        for (;;) {
            pthread_mutex_lock(&p.mu);
            while (p.gen == seen) pthread_cond_wait(&p.cv_go, &p.mu);
            seen = p.gen;
            auto* f = p.fn;
            void* c = p.ctx;
            const int n = p.nt;
            pthread_mutex_unlock(&p.mu);

            if (tid < n && f) f(tid, c);

            if (p.remaining.fetch_sub(1, std::memory_order_acq_rel) == 1) {
                pthread_mutex_lock(&p.mu);
                pthread_cond_signal(&p.cv_done);
                pthread_mutex_unlock(&p.mu);
            }
        }
        return nullptr;
    }

    static Pool& instance() {
        static Pool pool;
        return pool;
    }

    int init() {
        int cur = __atomic_load_n(&ncpus, __ATOMIC_ACQUIRE);
        if (cur) return cur;
        pthread_mutex_lock(&dispatch_mu);
        cur = __atomic_load_n(&ncpus, __ATOMIC_RELAXED);
        if (!cur) {
            const long n = sysconf(_SC_NPROCESSORS_ONLN);
            const int want = n > kMaxThreads ? kMaxThreads : (n > 1 ? static_cast<int>(n) : 1);
            int ok = 1;
            for (int i = 1; i < want; ++i) {
                if (pthread_create(&tids[i], nullptr, worker_main, reinterpret_cast<void*>(static_cast<uintptr_t>(i))) == 0) {
                    pthread_detach(tids[i]);
                    ++ok;
                } else {
                    break;
                }
            }
            started = ok;
            cur = ok;
            __atomic_store_n(&ncpus, ok, __ATOMIC_RELEASE);
        }
        pthread_mutex_unlock(&dispatch_mu);
        return cur;
    }

    void run(int want_nt, void (*f)(int tid, void* ctx), void* c) {
        const int max_n = init();
        const int n = want_nt < max_n ? want_nt : max_n;
        if (n <= 1) {
            f(0, c);
            return;
        }
        pthread_mutex_lock(&dispatch_mu);
        pthread_mutex_lock(&mu);
        fn = f;
        ctx = c;
        nt = n;
        remaining.store(started - 1, std::memory_order_relaxed);
        ++gen;
        pthread_cond_broadcast(&cv_go);
        pthread_mutex_unlock(&mu);

        f(0, c);

        // Brief spin before sleeping on condvar for ~1 us latency on short bands.
        for (int spin = 0; spin < 2000 && remaining.load(std::memory_order_acquire) > 0; ++spin) {
#if defined(__x86_64__) || defined(__i386__)
            __builtin_ia32_pause();
#elif defined(__aarch64__)
            __asm__ volatile("yield");
#endif
        }
        if (remaining.load(std::memory_order_acquire) > 0) {
            pthread_mutex_lock(&mu);
            while (remaining.load(std::memory_order_acquire) > 0) pthread_cond_wait(&cv_done, &mu);
            pthread_mutex_unlock(&mu);
        }
        pthread_mutex_unlock(&dispatch_mu);
    }
};

} // namespace detail

inline int ncpus() { return detail::Pool::instance().init(); }

template <class Fn> inline void parallel(int nt, Fn&& fn) {
    struct Wrap {
        Fn* f;
    } w{&fn};
    auto thunk = [](int tid, void* p) { (*static_cast<Wrap*>(p)->f)(tid); };
    detail::Pool::instance().run(nt, thunk, &w);
}

} // namespace gpu::sw_pool
