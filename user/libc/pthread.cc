// POSIX threads over kernel threads and futexes
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "libc/errno.h"
#include "libc/pthread.h"
#include "libc/semaphore.h"
#include "libc/stdlib.h"
#include "libc/string.h"
#include "libc/sys/mman.h"
#include "../common/ring_client.h"
#include "internal.h"

namespace {

using krnl_libc::Fork;
using krnl_libc::futex_wait;
using krnl_libc::futex_wake;
using krnl_libc::Guard;
using krnl_libc::Lock;
using krnl_libc::ring;
using krnl_libc::t_self;
using krnl_libc::Thread;

constexpr size_t kPage = 8192; // a multiple of every page size
#ifdef __mips64
constexpr size_t kDefaultStack = 64 * 1024; // a process has 4 MiB of address space there
#else
constexpr size_t kDefaultStack = 256 * 1024;
#endif
enum State : uint32_t { kJoinable, kDetached, kExited, kJoined };

size_t round_up(size_t n, size_t to) { return (n + to - 1) & ~(to - 1); }

Lock g_lock;               // of the lists and tables below
Thread* g_dead = nullptr;  // exited detached threads whose stacks are still there

struct Key {
    void (*destructor)(void*);
    uint32_t generation; // odd while in use
};
Key* g_keys = nullptr;
size_t g_key_count = 0;
constexpr uint32_t kKeyIndexBits = 16;

struct AtFork {
    void (*call[3])(void);
};
AtFork* g_atfork = nullptr;
size_t g_atfork_count = 0;

template <typename T>
bool append(T*& list, size_t& count, const T& item) {
    if ((count & (count - 1)) == 0) { // full at each power of two
        auto* bigger = static_cast<T*>(realloc(list, (count ? 2 * count : 1) * sizeof(T)));
        if (!bigger) return false;
        list = bigger;
    }
    list[count++] = item;
    return true;
}

void at_fork(Fork phase) {
    if (phase == Fork::kPrepare) {
        for (size_t i = g_atfork_count; i > 0; --i) if (g_atfork[i - 1].call[0]) g_atfork[i - 1].call[0]();
        g_lock.lock();
        return;
    }
    if (phase == Fork::kChild) {
        g_dead = nullptr; // some may never have left their stacks
        g_lock.reset();
    } else {
        g_lock.unlock();
    }
    const int which = phase == Fork::kParent ? 1 : 2;
    for (size_t i = 0; i < g_atfork_count; ++i) if (g_atfork[i].call[which]) g_atfork[i].call[which]();
}

void release(Thread* t) {
    free(t->values);
    if (t->map) munmap(t->map, t->map_size);
}

// Frees the stacks of the detached threads that have left them.
void reap() {
    if (!__atomic_load_n(&g_dead, __ATOMIC_RELAXED)) return;
    Thread* gone = nullptr;
    {
        const Guard g(g_lock);
        for (Thread** at = &g_dead; *at;) {
            Thread* const t = *at;
            if (__atomic_load_n(&t->tid, __ATOMIC_ACQUIRE)) {
                at = &t->next;
                continue;
            }
            *at = t->next;
            t->next = gone;
            gone = t;
        }
    }
    while (gone) {
        Thread* const t = gone;
        gone = t->next;
        release(t);
    }
}

void bury(Thread* t) {
    const Guard g(g_lock);
    t->next = g_dead;
    g_dead = t;
}

void run_destructors() {
    Thread& t = *t_self;
    for (int round = 0; round < PTHREAD_DESTRUCTOR_ITERATIONS; ++round) {
        bool any = false;
        for (size_t i = 0; i < t.value_count; ++i) {
            const Thread::Value v = t.values[i];
            if (!v.ptr) continue;
            t.values[i].ptr = nullptr;
            void (*destructor)(void*) = nullptr;
            {
                const Guard g(g_lock);
                if (i < g_key_count && g_keys[i].generation == v.key >> kKeyIndexBits) destructor = g_keys[i].destructor;
            }
            if (!destructor) continue;
            destructor(v.ptr);
            any = true;
        }
        if (!any) return;
    }
}

extern "C" [[noreturn]] void thread_entry(uintptr_t arg) {
    auto* const t = reinterpret_cast<Thread*>(arg);
    t_self = t;
    pthread_exit(t->entry(t->arg));
}

bool valid(const timespec* t) { return t->tv_nsec >= 0 && t->tv_nsec < 1000000000L; }

// Milliseconds to the time, rounded up, 0 when it has passed.
uint32_t ms_until(clockid_t clock, const timespec& until) {
    timespec now{};
    clock_gettime(clock, &now);
    const int64_t seconds = until.tv_sec - now.tv_sec;
    if (seconds > 1000000) return 1000000000u;
    if (seconds < -1) return 0;
    const int64_t us = seconds * 1000000 + (until.tv_nsec + 999) / 1000 - now.tv_nsec / 1000;
    return us <= 0 ? 0 : static_cast<uint32_t>((static_cast<uint64_t>(us) + 999u) / 1000u);
}

// Waits while the word has the value; false once the time has passed.
bool wait_until(uint32_t* at, uint32_t value, clockid_t clock, const timespec* until) {
    if (!until) {
        futex_wait(at, value);
        return true;
    }
    const uint32_t ms = ms_until(clock, *until);
    if (ms) futex_wait(at, value, ms);
    return ms != 0;
}

int lock_mutex(pthread_mutex_t* m, const timespec* until, bool wait) {
    if (m->kind != PTHREAD_MUTEX_NORMAL && __atomic_load_n(&m->owner, __ATOMIC_RELAXED) == t_self) {
        if (m->kind != PTHREAD_MUTEX_RECURSIVE) return wait ? EDEADLK : EBUSY;
        if (m->depth == ~0u) return EAGAIN;
        ++m->depth;
        return 0;
    }
    if (!krnl_libc::word_try_lock(&m->word)) {
        if (!wait) return EBUSY;
        if (until && !valid(until)) return EINVAL;
        while (__atomic_exchange_n(&m->word, 2u, __ATOMIC_ACQUIRE) != 0)
            if (!wait_until(&m->word, 2u, CLOCK_REALTIME, until)) return ETIMEDOUT;
    }
    if (m->kind != PTHREAD_MUTEX_NORMAL) {
        __atomic_store_n(&m->owner, t_self, __ATOMIC_RELAXED);
        m->depth = 1;
    }
    return 0;
}

int wait_cond(pthread_cond_t* c, pthread_mutex_t* m, const timespec* until) {
    if (until && !valid(until)) return EINVAL;
    __atomic_fetch_add(&c->waiters, 1u, __ATOMIC_SEQ_CST);
    const uint32_t seen = __atomic_load_n(&c->sequence, __ATOMIC_SEQ_CST);
    int r = pthread_mutex_unlock(m);
    const bool released = r == 0;
    while (r == 0 && __atomic_load_n(&c->sequence, __ATOMIC_ACQUIRE) == seen)
        if (!wait_until(&c->sequence, seen, c->clock, until)) r = ETIMEDOUT;
    __atomic_fetch_sub(&c->waiters, 1u, __ATOMIC_SEQ_CST);
    if (released) pthread_mutex_lock(m);
    return r;
}

int wake_cond(pthread_cond_t* c, uint32_t count) {
    if (__atomic_load_n(&c->waiters, __ATOMIC_SEQ_CST) == 0) return 0;
    __atomic_fetch_add(&c->sequence, 1u, __ATOMIC_SEQ_CST);
    futex_wake(&c->sequence, count);
    return 0;
}

constexpr uint32_t kWriter = ~0u;

bool try_read(pthread_rwlock_t* l, uint32_t* is) {
    *is = __atomic_load_n(&l->state, __ATOMIC_RELAXED);
    while (*is < kWriter - 1)
        if (__atomic_compare_exchange_n(&l->state, is, *is + 1, true, __ATOMIC_ACQUIRE, __ATOMIC_RELAXED)) return true;
    return false;
}

bool try_write(pthread_rwlock_t* l, uint32_t* is) {
    *is = 0;
    return __atomic_compare_exchange_n(&l->state, is, kWriter, false, __ATOMIC_ACQUIRE, __ATOMIC_RELAXED);
}

int lock_rw(pthread_rwlock_t* l, bool (*take)(pthread_rwlock_t*, uint32_t*)) {
    uint32_t is;
    if (take(l, &is)) return 0;
    __atomic_fetch_add(&l->waiters, 1u, __ATOMIC_SEQ_CST);
    while (!take(l, &is)) futex_wait(&l->state, is);
    __atomic_fetch_sub(&l->waiters, 1u, __ATOMIC_SEQ_CST);
    return 0;
}

int sem_fail(int e) {
    errno = e;
    return -1;
}

int wait_sem(sem_t* s, const timespec* until) {
    if (sem_trywait(s) == 0) return 0;
    if (until && !valid(until)) return sem_fail(EINVAL);
    __atomic_fetch_add(&s->waiters, 1u, __ATOMIC_SEQ_CST);
    int r;
    while ((r = sem_trywait(s)) != 0) if (!wait_until(&s->value, 0u, CLOCK_REALTIME, until)) break;
    __atomic_fetch_sub(&s->waiters, 1u, __ATOMIC_SEQ_CST);
    return r ? sem_fail(ETIMEDOUT) : 0;
}

} // namespace

extern "C" {

int sched_yield(void) {
    usr::ring_call(ring(), usr::make_sqe(abi::OpCode::kYield, 0, 0, 0, 0, 0));
    return 0;
}

int pthread_create(pthread_t* thread, const pthread_attr_t* attr, void* (*entry)(void*), void* arg) {
    reap();
    pthread_attr_t a;
    if (attr) a = *attr;
    else pthread_attr_init(&a);
    const size_t tls = krnl_libc::tls_room();
    const size_t guard = a.stack ? 0 : round_up(a.guard_size, kPage);
    if (!a.stack && guard < a.guard_size) return EAGAIN;
    size_t size = a.stack_size;
    if (a.stack && size < tls + 2 * sizeof(Thread) + PTHREAD_STACK_MIN / 2) return EINVAL;
    auto* base = static_cast<uint8_t*>(a.stack);
    if (!base) { // the control block and the thread-local block come on top of the size asked for
#ifdef __hppa__
        const size_t overhead = tls + sizeof(Thread) + 128u;
#else
        const size_t overhead = tls + sizeof(Thread);
#endif
        if (guard > SIZE_MAX - size || guard + size > SIZE_MAX - overhead ||
            guard + size + overhead > SIZE_MAX - (kPage - 1u)) {
            return EAGAIN;
        }
        size = round_up(guard + size + overhead, kPage);
        void* const map = mmap(nullptr, size, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);
        if (map == MAP_FAILED) return EAGAIN;
        base = static_cast<uint8_t*>(map);
#ifdef __hppa__
        if (guard && mprotect(base + size - guard, guard, PROT_NONE) != 0) {
            munmap(map, size);
            return EAGAIN;
        }
#else
        if (guard && mprotect(base, guard, PROT_NONE) != 0) {
            munmap(map, size);
            return EAGAIN;
        }
#endif
    }
#ifdef __hppa__
    auto* const t = reinterpret_cast<Thread*>((reinterpret_cast<uintptr_t>(base) + alignof(Thread) - 1u) & ~(alignof(Thread) - 1u));
#else
    auto* const t = reinterpret_cast<Thread*>((reinterpret_cast<uintptr_t>(base) + size - sizeof(Thread)) & ~(alignof(Thread) - 1));
#endif
    memset(static_cast<void*>(t), 0, sizeof(*t));
    usr::ring_init(t->ring);
    t->tid = ~0u; // until the kernel writes it
    t->state = a.detached ? kDetached : kJoinable;
    t->entry = entry;
    t->arg = arg;
    t->map = a.stack ? nullptr : base;
    t->map_size = size;
#ifdef __hppa__
    const uintptr_t block = reinterpret_cast<uintptr_t>(t + 1), tp = krnl_libc::make_tls(block);
#else
    const uintptr_t block = reinterpret_cast<uintptr_t>(t) - tls, tp = krnl_libc::make_tls(block);
#endif
    *thread = t;
    __atomic_store_n(&krnl_libc::g_threaded, true, __ATOMIC_RELEASE);
    __atomic_store_n(&krnl_libc::g_thread_fork, &at_fork, __ATOMIC_RELEASE);
    __atomic_fetch_add(&krnl_libc::g_others, 1u, __ATOMIC_RELAXED);
#ifdef __hppa__
    auto* const stack_base = reinterpret_cast<uint8_t*>(block + tls);
    const uintptr_t sp = usr::stack_start(stack_base, static_cast<size_t>((base + size - guard) - stack_base));
#else
    const uintptr_t sp = usr::stack_start(base + guard, block - reinterpret_cast<uintptr_t>(base + guard));
#endif
    if (usr::thread_spawn(ring(), reinterpret_cast<uintptr_t>(&thread_entry), sp, reinterpret_cast<uintptr_t>(t), tp, &t->tid) >= 0) return 0;
    __atomic_fetch_sub(&krnl_libc::g_others, 1u, __ATOMIC_RELAXED);
    release(t);
    return EAGAIN;
}

void pthread_exit(void* result) {
    Thread* const t = t_self;
    while (t->cleanup) __pthread_cleanup_pop(t->cleanup, 1);
    krnl_libc::run_thread_dtors();
    run_destructors();
    t->arg = result;
    if (t == krnl_libc::g_first) { // the process ends with its last thread
        __atomic_store_n(&t->tid, 0u, __ATOMIC_RELEASE);
        futex_wake(&t->tid, 0);
        while (const uint32_t n = __atomic_load_n(&krnl_libc::g_others, __ATOMIC_ACQUIRE)) futex_wait(&krnl_libc::g_others, n);
        exit(0);
    }
    krnl_libc::release_buffers();
    reap();
    uint32_t st = __atomic_load_n(&t->state, __ATOMIC_ACQUIRE);
    while (st == kJoinable && !__atomic_compare_exchange_n(&t->state, &st, kExited, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {}
    if (st == kDetached) bury(t);
    if (__atomic_sub_fetch(&krnl_libc::g_others, 1u, __ATOMIC_ACQ_REL) == 0) futex_wake(&krnl_libc::g_others, 0);
    usr::thread_exit(t->ring, &t->tid);
}

int pthread_join(pthread_t t, void** result) {
    if (!t) return EINVAL;
    if (t == t_self) return EDEADLK;
    uint32_t st = __atomic_load_n(&t->state, __ATOMIC_ACQUIRE);
    for (;;) {
        if (st == kDetached || st == kJoined) return EINVAL;
        if (__atomic_compare_exchange_n(&t->state, &st, kJoined, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) break;
    }
    while (const uint32_t tid = __atomic_load_n(&t->tid, __ATOMIC_ACQUIRE)) futex_wait(&t->tid, tid);
    if (result) *result = t->arg;
    if (t != krnl_libc::g_first) release(t);
    return 0;
}

int pthread_detach(pthread_t t) {
    if (!t) return EINVAL;
    uint32_t was = kJoinable;
    if (__atomic_compare_exchange_n(&t->state, &was, kDetached, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) return 0;
    if (was == kExited && __atomic_compare_exchange_n(&t->state, &was, kDetached, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
        bury(t);
        reap();
        return 0;
    }
    return EINVAL;
}

pthread_t pthread_self(void) { return t_self; }
int pthread_equal(pthread_t a, pthread_t b) { return a == b; }

int pthread_kill(pthread_t t, int sig) {
    const uint32_t tid = __atomic_load_n(&t->tid, __ATOMIC_ACQUIRE);
    if (sig < 0 || sig > 31) return EINVAL;
    if (!tid) return ESRCH;
    if (!sig) return 0;
    return usr::ring_call(ring(), usr::make_sqe(abi::OpCode::kSignal, tid, 0, 0, static_cast<uint32_t>(sig), 0)) == 0 ? 0 : ESRCH;
}

int pthread_once(pthread_once_t* once, void (*init)(void)) {
    enum : uint32_t { kNew, kRunning, kDone };
    while (__atomic_load_n(&once->state, __ATOMIC_ACQUIRE) != kDone) {
        uint32_t was = kNew;
        if (__atomic_compare_exchange_n(&once->state, &was, kRunning, false, __ATOMIC_ACQUIRE, __ATOMIC_ACQUIRE)) {
            init();
            __atomic_store_n(&once->state, kDone, __ATOMIC_RELEASE);
            futex_wake(&once->state, 0);
        } else if (was == kRunning) {
            futex_wait(&once->state, kRunning);
        }
    }
    return 0;
}

int pthread_atfork(void (*prepare)(void), void (*parent)(void), void (*child)(void)) {
    const Guard g(g_lock);
    krnl_libc::g_thread_fork = &at_fork;
    return append(g_atfork, g_atfork_count, AtFork{{prepare, parent, child}}) ? 0 : ENOMEM;
}

int pthread_attr_init(pthread_attr_t* attr) {
    *attr = pthread_attr_t{kDefaultStack, kPage, nullptr, PTHREAD_CREATE_JOINABLE};
    return 0;
}
int pthread_attr_destroy(pthread_attr_t*) { return 0; }
int pthread_attr_setdetachstate(pthread_attr_t* attr, int state) {
    if (state != PTHREAD_CREATE_JOINABLE && state != PTHREAD_CREATE_DETACHED) return EINVAL;
    attr->detached = state;
    return 0;
}
int pthread_attr_getdetachstate(const pthread_attr_t* attr, int* state) { return *state = attr->detached, 0; }
int pthread_attr_setstacksize(pthread_attr_t* attr, size_t size) {
    if (size < PTHREAD_STACK_MIN) return EINVAL;
    attr->stack_size = size;
    return 0;
}
int pthread_attr_getstacksize(const pthread_attr_t* attr, size_t* size) { return *size = attr->stack_size, 0; }
int pthread_attr_setguardsize(pthread_attr_t* attr, size_t size) { return attr->guard_size = size, 0; }
int pthread_attr_getguardsize(const pthread_attr_t* attr, size_t* size) { return *size = attr->guard_size, 0; }
int pthread_attr_setstack(pthread_attr_t* attr, void* stack, size_t size) {
    if (!stack || size < PTHREAD_STACK_MIN) return EINVAL;
    attr->stack = stack;
    attr->stack_size = size;
    return 0;
}
int pthread_attr_getstack(const pthread_attr_t* attr, void** stack, size_t* size) {
    *stack = attr->stack;
    *size = attr->stack_size;
    return 0;
}

int pthread_mutexattr_init(pthread_mutexattr_t* attr) { return attr->kind = PTHREAD_MUTEX_DEFAULT, 0; }
int pthread_mutexattr_destroy(pthread_mutexattr_t*) { return 0; }
int pthread_mutexattr_settype(pthread_mutexattr_t* attr, int kind) {
    if (kind < PTHREAD_MUTEX_NORMAL || kind > PTHREAD_MUTEX_ERRORCHECK) return EINVAL;
    attr->kind = kind;
    return 0;
}
int pthread_mutexattr_gettype(const pthread_mutexattr_t* attr, int* kind) { return *kind = attr->kind, 0; }
int pthread_mutexattr_setpshared(pthread_mutexattr_t*, int shared) {
    return shared == PTHREAD_PROCESS_PRIVATE ? 0 : shared == PTHREAD_PROCESS_SHARED ? ENOTSUP : EINVAL;
}
int pthread_mutex_init(pthread_mutex_t* m, const pthread_mutexattr_t* attr) {
    *m = pthread_mutex_t{0, attr ? attr->kind : PTHREAD_MUTEX_DEFAULT, nullptr, 0};
    return 0;
}
int pthread_mutex_destroy(pthread_mutex_t* m) { return __atomic_load_n(&m->word, __ATOMIC_RELAXED) ? EBUSY : 0; }
int pthread_mutex_lock(pthread_mutex_t* m) { return lock_mutex(m, nullptr, true); }
int pthread_mutex_trylock(pthread_mutex_t* m) { return lock_mutex(m, nullptr, false); }
int pthread_mutex_timedlock(pthread_mutex_t* m, const struct timespec* until) { return lock_mutex(m, until, true); }
int pthread_mutex_unlock(pthread_mutex_t* m) {
    if (m->kind != PTHREAD_MUTEX_NORMAL) {
        if (__atomic_load_n(&m->owner, __ATOMIC_RELAXED) != t_self) return EPERM;
        if (--m->depth) return 0;
        __atomic_store_n(&m->owner, nullptr, __ATOMIC_RELAXED);
    }
    krnl_libc::word_unlock(&m->word);
    return 0;
}

int pthread_condattr_init(pthread_condattr_t* attr) { return attr->clock = CLOCK_REALTIME, 0; }
int pthread_condattr_destroy(pthread_condattr_t*) { return 0; }
int pthread_condattr_setclock(pthread_condattr_t* attr, clockid_t clock) {
    if (clock != CLOCK_REALTIME && clock != CLOCK_MONOTONIC) return EINVAL;
    attr->clock = clock;
    return 0;
}
int pthread_condattr_getclock(const pthread_condattr_t* attr, clockid_t* clock) { return *clock = attr->clock, 0; }
int pthread_cond_init(pthread_cond_t* c, const pthread_condattr_t* attr) {
    *c = pthread_cond_t{0, 0, attr ? attr->clock : CLOCK_REALTIME};
    return 0;
}
// POSIX allows this right after a broadcast, so the woken threads leave first.
int pthread_cond_destroy(pthread_cond_t* c) {
    while (__atomic_load_n(&c->waiters, __ATOMIC_ACQUIRE)) {
        wake_cond(c, 0);
        sched_yield();
    }
    return 0;
}
int pthread_cond_wait(pthread_cond_t* c, pthread_mutex_t* m) { return wait_cond(c, m, nullptr); }
int pthread_cond_timedwait(pthread_cond_t* c, pthread_mutex_t* m, const struct timespec* until) { return wait_cond(c, m, until); }
int pthread_cond_signal(pthread_cond_t* c) { return wake_cond(c, 1); }
int pthread_cond_broadcast(pthread_cond_t* c) { return wake_cond(c, 0); }

int pthread_rwlock_init(pthread_rwlock_t* l, const pthread_rwlockattr_t*) {
    *l = pthread_rwlock_t{0, 0};
    return 0;
}
int pthread_rwlock_destroy(pthread_rwlock_t* l) { return __atomic_load_n(&l->state, __ATOMIC_RELAXED) ? EBUSY : 0; }
int pthread_rwlock_rdlock(pthread_rwlock_t* l) { return lock_rw(l, try_read); }
int pthread_rwlock_wrlock(pthread_rwlock_t* l) { return lock_rw(l, try_write); }
int pthread_rwlock_tryrdlock(pthread_rwlock_t* l) {
    uint32_t is;
    return try_read(l, &is) ? 0 : EBUSY;
}
int pthread_rwlock_trywrlock(pthread_rwlock_t* l) {
    uint32_t is;
    return try_write(l, &is) ? 0 : EBUSY;
}
int pthread_rwlock_unlock(pthread_rwlock_t* l) {
    const bool writer = __atomic_load_n(&l->state, __ATOMIC_RELAXED) == kWriter;
    const uint32_t left = writer ? __atomic_and_fetch(&l->state, 0u, __ATOMIC_SEQ_CST) : __atomic_sub_fetch(&l->state, 1u, __ATOMIC_SEQ_CST);
    if (left == 0 && __atomic_load_n(&l->waiters, __ATOMIC_SEQ_CST)) futex_wake(&l->state, 0);
    return 0;
}

int pthread_barrier_init(pthread_barrier_t* b, const pthread_barrierattr_t*, unsigned count) {
    if (count == 0) return EINVAL;
    *b = pthread_barrier_t{PTHREAD_MUTEX_INITIALIZER, count, 0, 0, 0};
    return 0;
}
// One of the released threads may call this while others are still on their way out.
int pthread_barrier_destroy(pthread_barrier_t* b) {
    if (__atomic_load_n(&b->arrived, __ATOMIC_ACQUIRE)) return EBUSY;
    while (__atomic_load_n(&b->inside, __ATOMIC_ACQUIRE)) sched_yield();
    return 0;
}
int pthread_barrier_wait(pthread_barrier_t* b) {
    pthread_mutex_lock(&b->lock);
    const uint32_t round = b->round;
    __atomic_fetch_add(&b->inside, 1u, __ATOMIC_RELAXED);
    if (++b->arrived == b->count) {
        b->arrived = 0;
        __atomic_store_n(&b->round, round + 1, __ATOMIC_RELEASE);
        pthread_mutex_unlock(&b->lock);
        futex_wake(&b->round, 0);
        __atomic_fetch_sub(&b->inside, 1u, __ATOMIC_RELEASE);
        return PTHREAD_BARRIER_SERIAL_THREAD;
    }
    pthread_mutex_unlock(&b->lock);
    while (__atomic_load_n(&b->round, __ATOMIC_ACQUIRE) == round) futex_wait(&b->round, round);
    __atomic_fetch_sub(&b->inside, 1u, __ATOMIC_RELEASE);
    return 0;
}

int pthread_spin_init(pthread_spinlock_t* l, int) { return l->word = 0, 0; }
int pthread_spin_destroy(pthread_spinlock_t*) { return 0; }
int pthread_spin_trylock(pthread_spinlock_t* l) { return __atomic_exchange_n(&l->word, 1u, __ATOMIC_ACQUIRE) ? EBUSY : 0; }
int pthread_spin_lock(pthread_spinlock_t* l) {
    for (uint32_t i = 1; pthread_spin_trylock(l) != 0; ++i) if (i % 128 == 0) sched_yield(); // the holder may wait for this CPU
    return 0;
}
int pthread_spin_unlock(pthread_spinlock_t* l) { return __atomic_store_n(&l->word, 0u, __ATOMIC_RELEASE), 0; }

int pthread_key_create(pthread_key_t* key, void (*destructor)(void*)) {
    const Guard g(g_lock);
    size_t i = 0;
    while (i < g_key_count && (g_keys[i].generation & 1u)) ++i;
    if (i >> kKeyIndexBits) return EAGAIN;
    if (i == g_key_count && !append(g_keys, g_key_count, Key{})) return ENOMEM;
    g_keys[i].destructor = destructor;
    g_keys[i].generation = (g_keys[i].generation + 1) & (~0u >> kKeyIndexBits);
    *key = static_cast<uint32_t>(i) | g_keys[i].generation << kKeyIndexBits;
    return 0;
}

int pthread_key_delete(pthread_key_t key) {
    const Guard g(g_lock);
    const size_t i = key & ((1u << kKeyIndexBits) - 1);
    if (i >= g_key_count || g_keys[i].generation != key >> kKeyIndexBits) return EINVAL;
    g_keys[i].generation = (g_keys[i].generation + 1u) & (~0u >> kKeyIndexBits);
    return 0;
}

void* pthread_getspecific(pthread_key_t key) {
    const Thread& t = *t_self;
    const size_t i = key & ((1u << kKeyIndexBits) - 1);
    return i < t.value_count && t.values[i].key == key ? t.values[i].ptr : nullptr;
}

int pthread_setspecific(pthread_key_t key, const void* value) {
    Thread& t = *t_self;
    const size_t i = key & ((1u << kKeyIndexBits) - 1);
    {
        const Guard g(g_lock);
        if (i >= g_key_count || g_keys[i].generation != (key >> kKeyIndexBits) || (g_keys[i].generation & 1u) == 0u) {
            return EINVAL;
        }
    }
    if (i >= t.value_count) {
        if (!value) return 0;
        const size_t n = i + 8;
        auto* bigger = static_cast<Thread::Value*>(realloc(t.values, n * sizeof(Thread::Value)));
        if (!bigger) return ENOMEM;
        memset(bigger + t.value_count, 0, (n - t.value_count) * sizeof(Thread::Value));
        t.values = bigger;
        t.value_count = n;
    }
    t.values[i] = Thread::Value{key, const_cast<void*>(value)};
    return 0;
}

void __pthread_cleanup_push(struct __pthread_cleanup* c) {
    c->next = t_self->cleanup;
    t_self->cleanup = c;
}

void __pthread_cleanup_pop(struct __pthread_cleanup* c, int run) {
    t_self->cleanup = c->next;
    if (run) c->fn(c->arg);
}

int sem_init(sem_t* s, int shared, unsigned value) {
    if (shared) return sem_fail(ENOSYS);
    if (value > SEM_VALUE_MAX) return sem_fail(EINVAL);
    *s = sem_t{value, 0};
    return 0;
}
int sem_destroy(sem_t*) { return 0; }
int sem_trywait(sem_t* s) {
    uint32_t v = __atomic_load_n(&s->value, __ATOMIC_RELAXED);
    while (v) if (__atomic_compare_exchange_n(&s->value, &v, v - 1, true, __ATOMIC_ACQUIRE, __ATOMIC_RELAXED)) return 0;
    return sem_fail(EAGAIN);
}
int sem_wait(sem_t* s) { return wait_sem(s, nullptr); }
int sem_timedwait(sem_t* s, const struct timespec* until) { return wait_sem(s, until); }
int sem_post(sem_t* s) {
    uint32_t v = __atomic_load_n(&s->value, __ATOMIC_RELAXED);
    do if (v >= SEM_VALUE_MAX) return sem_fail(EOVERFLOW);
    while (!__atomic_compare_exchange_n(&s->value, &v, v + 1, true, __ATOMIC_SEQ_CST, __ATOMIC_RELAXED));
    if (__atomic_load_n(&s->waiters, __ATOMIC_SEQ_CST)) futex_wake(&s->value, 1);
    return 0;
}
int sem_getvalue(sem_t* s, int* value) { return *value = static_cast<int>(__atomic_load_n(&s->value, __ATOMIC_RELAXED)), 0; }

} // extern "C"
