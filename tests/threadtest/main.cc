// POSIX threads: thread-local data, shared files, locks, and process operations from any thread
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "libc/errno.h"
#include "libc/fcntl.h"
#include "libc/pthread.h"
#include "libc/semaphore.h"
#include "libc/signal.h"
#include "libc/stdio.h"
#include "libc/stdlib.h"
#include "libc/string.h"
#include "libc/sys/mman.h"
#include "libc/sys/stat.h"
#include "libc/sys/wait.h"
#include "libc/unistd.h"
#include "usr/usr.h"
#include "common/ring_client.h"
#include "common/session.h"

namespace {

constexpr char kFile[] = "/var/tmp/threads.txt", kProgram[] = "/boot/hello";
int g_bad = 0;

bool check(bool ok, const char* what, long value = 0) {
    if (ok) return true;
    if (__atomic_add_fetch(&g_bad, 1, __ATOMIC_RELAXED) <= 20) printf("[threadtest] %s failed (%ld)\n", what, value);
    return false;
}

long ms_now(clockid_t clock = CLOCK_MONOTONIC) {
    timespec t{};
    clock_gettime(clock, &t);
    return static_cast<long>(t.tv_sec % 1000000) * 1000 + t.tv_nsec / 1000000;
}

// A group of threads running the same function with their number
struct Group {
    static constexpr int kMax = 16;
    pthread_t thread[kMax];
    int n;
    Group(int count, void* (*fn)(void*)) : n(0) {
        while (n < count && check(pthread_create(&thread[n], nullptr, fn, reinterpret_cast<void*>(static_cast<uintptr_t>(n))) == 0, "create", n)) ++n;
    }
    uintptr_t join() {
        uintptr_t sum = 0;
        for (int i = 0; i < n; ++i) {
            void* r = nullptr;
            check(pthread_join(thread[i], &r) == 0, "join", i);
            sum += reinterpret_cast<uintptr_t>(r);
        }
        return sum;
    }
};

uintptr_t number(void* arg) { return reinterpret_cast<uintptr_t>(arg); }
void* result(uintptr_t v) { return reinterpret_cast<void*>(v); }

// Thread-local data, errno and values by key
__thread int t_seven = 7;
__thread int t_zero;
alignas(64) __thread char t_aligned[100];
pthread_key_t g_key;
int g_destroyed = 0;

void* local_data(void* arg) {
    const int me = static_cast<int>(number(arg));
    check(t_seven == 7 && t_zero == 0 && t_aligned[99] == 0, "initial thread-local data", t_seven);
    check((reinterpret_cast<uintptr_t>(t_aligned) & 63u) == 0, "alignment of thread-local data");
    check(pthread_getspecific(g_key) == nullptr, "key without a value");
    pthread_setspecific(g_key, result(static_cast<uintptr_t>(me) + 1));
    for (int i = 0; i < 20; ++i) {
        t_seven = t_zero = me;
        memset(t_aligned, me, sizeof(t_aligned));
        errno = 0;
        if (me & 1) close(-1);
        sched_yield();
        check(errno == (me & 1 ? EBADF : 0), "errno of the thread", errno);
        check(t_seven == me && t_zero == me && t_aligned[0] == me && t_aligned[99] == me, "thread-local data", t_seven);
    }
    check(number(pthread_getspecific(g_key)) == static_cast<uintptr_t>(me) + 1, "value of the key");
    return result(static_cast<uintptr_t>(me));
}

void test_local_data() {
    pthread_key_create(&g_key, [](void* v) { __atomic_fetch_add(&g_destroyed, static_cast<int>(number(v)), __ATOMIC_RELAXED); });
    t_seven = 70;
    check(Group(16, local_data).join() == 120, "thread results");
    check(g_destroyed == 136, "destructors", g_destroyed);
    check(t_seven == 70 && t_zero == 0, "thread-local data of the first thread", t_seven);
    pthread_key_delete(g_key);
    pthread_key_t next;
    pthread_key_create(&next, nullptr);
    check(next != g_key && pthread_getspecific(g_key) == nullptr, "deleted key");
    pthread_key_delete(next);
}

// Locks
pthread_mutex_t g_mutex = PTHREAD_MUTEX_INITIALIZER;
pthread_rwlock_t g_rwlock = PTHREAD_RWLOCK_INITIALIZER;
pthread_spinlock_t g_spin;
pthread_barrier_t g_barrier;
pthread_once_t g_once = PTHREAD_ONCE_INIT;
long g_counter = 0, g_spun = 0, g_pair[2];
int g_inits = 0, g_serial = 0;

void* locks(void* arg) {
    pthread_once(&g_once, [] { usleep(20000); ++g_inits; });
    check(g_inits == 1, "once", g_inits);
    for (int round = 0; round < 10; ++round)
        if (pthread_barrier_wait(&g_barrier) == PTHREAD_BARRIER_SERIAL_THREAD) __atomic_fetch_add(&g_serial, 1, __ATOMIC_RELAXED);
    for (int i = 0; i < 2000; ++i) {
        pthread_mutex_lock(&g_mutex);
        const long v = g_counter;
        if (i % 100 == 0) sched_yield(); // with the lock held
        g_counter = v + 1;
        pthread_mutex_unlock(&g_mutex);
        pthread_spin_lock(&g_spin);
        ++g_spun;
        pthread_spin_unlock(&g_spin);
        if (i % 8 == static_cast<int>(number(arg))) {
            pthread_rwlock_wrlock(&g_rwlock);
            ++g_pair[0];
            if (i % 16 == 0) sched_yield();
            ++g_pair[1];
            pthread_rwlock_unlock(&g_rwlock);
        } else {
            pthread_rwlock_rdlock(&g_rwlock);
            check(g_pair[0] == g_pair[1], "read lock");
            pthread_rwlock_unlock(&g_rwlock);
        }
    }
    return nullptr;
}

void test_locks() {
    pthread_barrier_init(&g_barrier, nullptr, 8);
    pthread_spin_init(&g_spin, PTHREAD_PROCESS_PRIVATE);
    Group(8, locks).join();
    check(g_counter == 16000 && g_spun == 16000, "counter", g_counter);
    check(g_pair[0] == 2000 && g_pair[1] == 2000, "write lock", g_pair[0]);
    check(g_serial == 10, "barrier", g_serial);
    check(pthread_barrier_destroy(&g_barrier) == 0, "barrier destroy");

    pthread_mutexattr_t kind;
    pthread_mutex_t m;
    pthread_mutexattr_init(&kind);
    pthread_mutexattr_settype(&kind, PTHREAD_MUTEX_RECURSIVE);
    pthread_mutex_init(&m, &kind);
    check(pthread_mutex_lock(&m) == 0 && pthread_mutex_lock(&m) == 0 && pthread_mutex_trylock(&m) == 0, "recursive lock");
    pthread_mutex_unlock(&m);
    pthread_mutex_unlock(&m);
    pthread_t t;
    void* r = nullptr;
    auto try_it = [](void* at) { return result(static_cast<uintptr_t>(pthread_mutex_trylock(static_cast<pthread_mutex_t*>(at)))); };
    pthread_create(&t, nullptr, try_it, &m);
    pthread_join(t, &r);
    check(number(r) == EBUSY, "recursive lock still held", static_cast<long>(number(r)));
    pthread_mutex_unlock(&m);
    check(pthread_mutex_unlock(&m) == EPERM, "unlock of another's lock");
    pthread_mutexattr_settype(&kind, PTHREAD_MUTEX_ERRORCHECK);
    pthread_mutex_init(&m, &kind);
    check(pthread_mutex_lock(&m) == 0 && pthread_mutex_lock(&m) == EDEADLK, "error checking lock");
    pthread_mutex_unlock(&m);
}

// A bounded queue, and waits that end in time
struct Queue {
    pthread_mutex_t lock = PTHREAD_MUTEX_INITIALIZER;
    pthread_cond_t filled = PTHREAD_COND_INITIALIZER, drained = PTHREAD_COND_INITIALIZER;
    int item[4], count = 0;
} g_queue;
sem_t g_sem;

void* queue_worker(void* arg) {
    const bool producer = number(arg) < 4;
    uintptr_t sum = 0;
    for (int i = 1; i <= 500; ++i) {
        pthread_mutex_lock(&g_queue.lock);
        while (g_queue.count == (producer ? 4 : 0)) pthread_cond_wait(producer ? &g_queue.drained : &g_queue.filled, &g_queue.lock);
        if (producer) g_queue.item[g_queue.count++] = i;
        else sum += static_cast<uintptr_t>(g_queue.item[--g_queue.count]);
        pthread_mutex_unlock(&g_queue.lock);
        pthread_cond_signal(producer ? &g_queue.filled : &g_queue.drained);
    }
    sem_post(&g_sem);
    return result(sum);
}

void test_waits() {
    sem_init(&g_sem, 0, 0);
    Group g(8, queue_worker);
    for (int i = 0; i < g.n; ++i) check(sem_wait(&g_sem) == 0, "semaphore");
    check(g.join() == 4u * 500u * 501u / 2u, "queue");
    check(sem_trywait(&g_sem) == -1 && errno == EAGAIN, "empty semaphore", errno);
    const clockid_t clocks[] = {CLOCK_REALTIME, CLOCK_MONOTONIC};
    for (const clockid_t clock : clocks) {
        pthread_condattr_t attr;
        pthread_condattr_init(&attr);
        pthread_condattr_setclock(&attr, clock);
        pthread_cond_t c;
        pthread_cond_init(&c, &attr);
        timespec until{};
        clock_gettime(clock, &until);
        until.tv_nsec += 150000000;
        if (until.tv_nsec >= 1000000000) {
            until.tv_nsec -= 1000000000;
            ++until.tv_sec;
        }
        pthread_mutex_lock(&g_mutex);
        check(pthread_cond_timedwait(&c, &g_mutex, &until) == ETIMEDOUT, "timed wait");
        pthread_mutex_unlock(&g_mutex);
        timespec now{};
        clock_gettime(clock, &now);
        const long late = static_cast<long>(now.tv_sec - until.tv_sec) * 1000000 + (now.tv_nsec - until.tv_nsec) / 1000;
        check(late >= 0 && late < 2000000, "end of the timed wait, us late:", late);
        pthread_cond_destroy(&c);
        if (clock == CLOCK_REALTIME) check(sem_timedwait(&g_sem, &until) == -1 && errno == ETIMEDOUT, "timed semaphore", errno);
    }
}

// Descriptors, file positions and streams belong to the process.
int g_fd = -1;
FILE* g_stream = nullptr;
constexpr int kLines = 512;

void* open_file(void*) {
    g_fd = open(kFile, O_RDONLY);
    return chdir("/var/tmp") == 0 ? nullptr : result(1);
}

void* read_file(void*) {
    uintptr_t sum = 0;
    char line[8];
    while (read(g_fd, line, sizeof(line)) == sizeof(line)) sum += static_cast<uintptr_t>(atoi(line));
    return result(sum);
}

void* write_lines(void* arg) {
    for (int i = 0; i < 40; ++i) fprintf(g_stream, "%02d %s\n", static_cast<int>(number(arg)), "abcdefghijklmnopqrstuvwxyz");
    return nullptr;
}

void test_files() {
    const int out = open(kFile, O_CREAT | O_WRONLY | O_TRUNC, 0644);
    auto* text = static_cast<char*>(malloc(kLines * 8 + 1));
    for (int i = 0; text && i < kLines; ++i) snprintf(text + i * 8, 9, "%07d\n", i);
    check(write(out, text, kLines * 8) == kLines * 8, "write");
    free(text);
    close(out);
    check(Group(1, open_file).join() == 0 && g_fd >= 0, "file opened by a thread", errno);
    char where[32] = "";
    getcwd(where, sizeof(where));
    check(strcmp(where, "/var/tmp") == 0, "working directory set by a thread");
    chdir("/");
    const uintptr_t sum = Group(4, read_file).join();
    check(sum == static_cast<uintptr_t>(kLines) * (kLines - 1) / 2, "concurrent reads", static_cast<long>(sum));
    close(g_fd);

    g_stream = fopen(kFile, "w");
    if (!check(g_stream != nullptr, "fopen")) return;
    Group(4, write_lines).join();
    fclose(g_stream);
    FILE* in = fopen(kFile, "r");
    char* line = nullptr;
    size_t cap = 0;
    int lines = 0, whole = 0;
    while (in && getline(&line, &cap, in) > 0) {
        ++lines;
        if (strlen(line) == 30 && strcmp(line + 3, "abcdefghijklmnopqrstuvwxyz\n") == 0) ++whole;
    }
    check(lines == 160 && whole == 160, "lines of concurrent fprintf", whole);
    free(line);
    if (in) fclose(in);
    unlink(kFile);
}

// The heaps of libc and libusr, with blocks passed between threads
void* volatile g_slots[32];

template <void* (*get)(size_t), void (*put)(void*)> void* heap_worker(void* arg) {
    uint32_t seed = static_cast<uint32_t>(number(arg)) + 1;
    for (int i = 0; i < 100000; ++i) {
        seed = seed * 1103515245u + 12345u;
        const size_t size = 16 + (seed >> 8) % 750 * 4;
        auto* p = static_cast<uint32_t*>(get(size));
        if (!check(p != nullptr, "malloc", i)) break;
        p[0] = static_cast<uint32_t>(size);
        p[size / 4 - 1] = ~static_cast<uint32_t>(size);
        p = static_cast<uint32_t*>(__atomic_exchange_n(&g_slots[(seed >> 20) % 32], p, __ATOMIC_ACQ_REL));
        if (p) check(p[p[0] / 4 - 1] == ~p[0], "heap block", static_cast<long>(p[0]));
        put(p);
    }
    return nullptr;
}

template <void* (*get)(size_t), void (*put)(void*)> void run_heap() {
    Group(8, heap_worker<get, put>).join();
    for (void* volatile& p : g_slots) {
        put(p);
        p = nullptr;
    }
}

void test_heap() { run_heap<malloc, free>(); }

// The heap of libusr: every thread grows it with its own ring, and a fork child finds it unlocked.
volatile bool g_heap_stop = false;

void test_usr_heap() {
    constexpr int kPairs = 200000;
    const uint64_t t0 = usr::clock_us(*usr::heap_ring());
    for (int i = 0; i < kPairs; ++i) {
        void* volatile p = usr::malloc(100);
        usr::free(p);
    }
    const uint64_t us = usr::clock_us(*usr::heap_ring()) - t0;
    printf("[threadtest] usr::malloc and free: %lu ns\n", static_cast<unsigned long>(us * 1000u / kPairs));

    pthread_t t;
    void* other = nullptr;
    pthread_create(&t, nullptr, [](void*) { return static_cast<void*>(usr::heap_ring()); }, nullptr);
    pthread_join(t, &other);
    check(other && other != usr::heap_ring(), "ring of the thread");
    run_heap<usr::malloc, usr::free>();

    Group busy(4, [](void*) -> void* {
        while (!g_heap_stop) usr::free(usr::malloc(64));
        return nullptr;
    });
    for (int i = 0; i < 20; ++i) {
        const pid_t pid = fork();
        if (pid == 0) {
            void* const p = usr::malloc(64);
            usr::free(p);
            _exit(p ? 0 : 1);
        }
        int status = -1;
        const long start = ms_now();
        while (waitpid(pid, &status, WNOHANG) == 0) {
            if (ms_now() - start > 3000) kill(pid, SIGKILL);
            usleep(1000);
        }
        if (!check(status == 0, "heap in a fork child", status)) break;
    }
    g_heap_stop = true;
    busy.join();
}

// Sessions: what a piece of work allocated is gone when one of its allocations fails.
constexpr size_t kTooMuch = ~size_t{0} / 8 * 7; // more than any address space has for a program

// Blocks of many sizes, some freed or resized; then one that fails or not
void work(unsigned seed, bool fail, void** out) {
    uint8_t* p[40];
    for (unsigned i = 0; i < 40; ++i) {
        p[i] = static_cast<uint8_t*>(usr::malloc(1 + (seed = seed * 1103515245u + 12345u) % 3000));
        p[i][0] = static_cast<uint8_t>(i);
    }
    for (unsigned i = 0; i < 40; i += 3) usr::free(p[i]);
    for (unsigned i = 1; i < 40; i += 3) p[i] = static_cast<uint8_t*>(usr::realloc(p[i], 100 * i));
    for (unsigned i = 1; i < 40; i += 3) check(p[i][0] == i, "block resized in a session", i);
    if (fail) (void)usr::realloc(p[1], kTooMuch), check(false, "an allocation that cannot succeed came back");
    for (unsigned i = 1; i < 40; ++i)
        if (i % 3) out ? void(out[i] = p[i]) : usr::free(p[i]);
}

void* session_worker(void* arg) {
    const auto me = static_cast<unsigned>(number(arg));
    for (unsigned i = 0; i < 400; ++i) {
        const bool fail = (i + me) % 3 == 0;
        check(usr::Session::run([&] { work(i * 8 + me, fail, nullptr); }) == !fail, "session of a thread", i);
        check(!usr::heap_session(), "session left open", i);
    }
    return nullptr;
}

void test_sessions() {
    void* kept[40] = {};
    check(usr::Session::run([&] { work(1, false, kept); }), "session");
    for (void* p : kept) usr::free(p); // ordinary blocks now

    // 3 GiB in all if nothing came back
    for (int i = 0; i < 3000; ++i) check(!usr::Session::run([] { usr::malloc(1u << 20), usr::malloc(kTooMuch); }), "failure", i);
    void* const big = usr::malloc(1u << 20);
    check(big != nullptr, "memory of failed sessions");
    usr::free(big);

    // nested: a failure inside ends only the inner one; its blocks belong to the outer one otherwise
    for (int inner = 0; inner < 2; ++inner)
        for (int outer = 0; outer < 2; ++outer) {
            bool inside = false, after = false;
            char* volatile text = nullptr;
            const bool done = usr::Session::run([&] {
                char* const mine = static_cast<char*>(usr::malloc(500));
                strcpy(mine, "outer");
                inside = usr::Session::run([&] { text = static_cast<char*>(usr::malloc(50)), strcpy(text, "inner"), work(2, inner, nullptr); });
                after = strcmp(mine, "outer") == 0 && (inner || strcmp(text, "inner") == 0);
                if (outer) usr::malloc(kTooMuch);
                usr::free(mine);
            });
            check(inside == !inner && after && done == !outer, "nested sessions", inner * 2 + outer);
            if (!inner && !outer) usr::free(text);
        }

    // another thread frees a block while the session goes on
    for (int fail = 0; fail < 2; ++fail)
        check(usr::Session::run([&] {
            void* p[3];
            for (void*& q : p) q = usr::malloc(1000);
            pthread_t t;
            pthread_create(&t, nullptr, [](void* q) { return usr::free(q), q; }, p[1]);
            pthread_join(t, nullptr);
            usr::free(p[0]);
            if (fail) usr::malloc(kTooMuch);
            usr::free(p[2]);
        }) == !fail, "block freed by another thread", fail);

    Group(8, session_worker).join();
    check(!usr::heap_session(), "session of the first thread");
}

// Detached threads come and go without using up the address space.
void* leave(void*) {
    sem_post(&g_sem);
    return nullptr;
}

void test_detached() {
    pthread_attr_t a;
    pthread_attr_init(&a);
    pthread_attr_setdetachstate(&a, PTHREAD_CREATE_DETACHED);
    pthread_attr_setstacksize(&a, 128 * 1024);
    pthread_t t;
    for (int i = 0; i < 2000; ++i) {
        if (!check(pthread_create(&t, &a, leave, nullptr) == 0, "create detached", i)) break;
        sem_wait(&g_sem);
    }
    for (int i = 0; i < 100; ++i) {
        if (!check(pthread_create(&t, nullptr, leave, nullptr) == 0, "create", i)) break;
        if (i & 1) sem_wait(&g_sem);
        check(pthread_detach(t) == 0, "detach", i);
        if (!(i & 1)) sem_wait(&g_sem);
    }
    alignas(64) static char stack[65536];
    pthread_attr_init(&a);
    pthread_attr_setstack(&a, stack, sizeof(stack));
    auto within = [](void*) {
        char here;
        return result(&here > stack && &here < stack + sizeof(stack));
    };
    void* r = nullptr;
    if (check(pthread_create(&t, &a, within, nullptr) == 0, "create on a given stack")) pthread_join(t, &r);
    check(number(r) == 1, "given stack");
}

void cleanup_count(void* n) { ++*static_cast<int*>(n); }
[[gnu::noinline]] void leave_deep(int* n) {
    pthread_cleanup_push(cleanup_count, n);
    pthread_exit(result(5));
    pthread_cleanup_pop(0);
}

void test_exit() {
    int cleaned = 0;
    pthread_t t;
    void* r = nullptr;
    pthread_create(&t, nullptr, [](void* n) {
        pthread_cleanup_push(cleanup_count, n);
        leave_deep(static_cast<int*>(n));
        pthread_cleanup_pop(0);
        return result(6);
    }, &cleaned);
    check(pthread_join(t, &r) == 0 && number(r) == 5 && cleaned == 2, "pthread_exit", cleaned);
    check(pthread_join(pthread_self(), &r) == EDEADLK, "join of oneself");
}

// Runs fn in a child process and returns its exit code.
int child(void (*fn)()) {
    const pid_t pid = fork();
    if (pid == 0) {
        fn();
        _exit(99);
    }
    int status = -1;
    check(pid > 0 && waitpid(pid, &status, 0) == pid, "child", pid);
    return WIFSIGNALED(status) ? 128 + WTERMSIG(status) : WEXITSTATUS(status);
}

void sleep_long() { for (;;) sleep(60); }
void* sleeper(void*) { return sleep_long(), nullptr; }
void start(void* (*fn)(void*)) {
    pthread_t t;
    if (pthread_create(&t, nullptr, fn, nullptr) != 0) _exit(98);
}

volatile bool g_stop = false;
void* busy(void*) {
    while (!g_stop) {
        free(malloc(500));
        getenv("HOME");
        if (FILE* f = fopen("/dev/null", "w")) {
            fputs("x", f);
            fclose(f);
        }
    }
    return nullptr;
}

int g_forks[3];
void* fork_worker(void*) {
    for (int i = 0; i < 10; ++i) {
        const pid_t parent = getpid();
        const pid_t pid = fork();
        if (pid == 0) { // the only thread here; the locks of the others are free
            void* p = malloc(1000);
            FILE* f = fopen("/dev/null", "w");
            void* r = nullptr;
            pthread_t t;
            const bool ok = p && f && fputs("child", f) > 0 && getpid() != parent && pthread_create(&t, nullptr, leave, nullptr) == 0 && pthread_join(t, &r) == 0;
            exit(ok && g_forks[2] == i + 1 ? 7 : 1);
        }
        int status = -1;
        check(pid > 0 && waitpid(pid, &status, 0) == pid && WIFEXITED(status) && WEXITSTATUS(status) == 7, "fork in a thread", pid > 0 ? status : -2);
        if (pid < 0) break;
    }
    return nullptr;
}

void test_processes() {
    pthread_atfork([] { ++g_forks[0]; }, [] { ++g_forks[1]; }, [] { g_forks[2] = g_forks[0]; });
    {
        Group others(3, busy);
        Group(1, fork_worker).join();
        g_stop = true;
        others.join();
        check(g_forks[0] == 10 && g_forks[1] == 10, "atfork", g_forks[0]);
    }
    int r = child([] {
        start([](void*) { return exit(42), result(0); });
        pthread_join(pthread_self(), nullptr);
        sleep_long();
    });
    check(r == 42, "exit in a thread", r);
    r = child([] {
        start([](void*) {
            usleep(50000);
            return exit(43), result(0);
        });
        pthread_exit(nullptr);
    });
    check(r == 43, "thread that outlives the first", r);
    r = child([] {
        start([](void*) { return usleep(20000), result(0); });
        pthread_exit(nullptr);
    });
    check(r == 0, "end of the last thread", r);
    r = child([] {
        start(sleeper);
        start([](void*) {
            auto down = [](auto&& self, int n) -> int {
                volatile char use[4096];
                use[n % 4096] = 1;
                return n ? self(self, n - 1) + use[n % 4096] : 0;
            };
            return result(static_cast<uintptr_t>(down(down, 1000)));
        });
        sleep_long();
    });
    check(r >= 128, "stack overflow ends the process", r);

    const pid_t pid = fork();
    if (pid == 0) {
        for (int i = 0; i < 5; ++i) start(i & 1 ? sleeper : busy);
        sleep_long();
    }
    usleep(50000);
    int status = -1;
    check(kill(pid, SIGKILL) == 0 && waitpid(pid, &status, 0) == pid && WIFSIGNALED(status) && WTERMSIG(status) == SIGKILL, "kill of a process with threads", status);

    struct stat st;
    if (stat(kProgram, &st) != 0) return;
    r = child([] {
        start(sleeper);
        start([](void*) {
            char* const argv[] = {const_cast<char*>("hello"), nullptr};
            execv(kProgram, argv);
            return exit(97), result(0);
        });
        sleep_long();
    });
    check(r == 0, "exec in a thread", r);
    for (int i = 0; i < 10 && r == 0; ++i) {
        r = child([] {
            static pthread_barrier_t both;
            pthread_barrier_init(&both, nullptr, 2);
            const auto run = [](void*) -> void* {
                char* const argv[] = {const_cast<char*>(kProgram), nullptr};
                pthread_barrier_wait(&both);
                execv(kProgram, argv);
                return sleep_long(), nullptr;
            };
            start(run);
            run(nullptr);
        });
    }
    check(r == 0, "exec in two threads", r);
}

// One thread in system calls all the time while another one sends it signals and changes the memory map
void test_calls() {
    static volatile sig_atomic_t signals = 0;
    static bool stop = false;
    signal(SIGUSR1, [](int) { signals = signals + 1; });
    pthread_t t;
    if (!check(pthread_create(&t, nullptr, [](void*) {
            uintptr_t bad = 0;
            while (!__atomic_load_n(&stop, __ATOMIC_RELAXED))
                bad += usr::ring_call(*usr::heap_ring(), usr::make_sqe(abi::OpCode::kGetId, 0, 0, 0, 0, 1)) != getpid();
            return result(bad);
        }, nullptr) == 0, "create")) return;
    int maps = 0;
    for (const long t0 = ms_now(); ms_now() - t0 < 1000; ++maps) {
        pthread_kill(t, SIGUSR1);
        void* const p = mmap(nullptr, 16384, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);
        if (!check(p != MAP_FAILED, "mmap", maps)) break;
        *static_cast<volatile char*>(p) = 1;
        munmap(p, 16384);
    }
    __atomic_store_n(&stop, true, __ATOMIC_RELAXED);
    void* bad = nullptr;
    pthread_join(t, &bad);
    signal(SIGUSR1, SIG_DFL);
    check(number(bad) == 0, "calls between signals", static_cast<long>(number(bad)));
    check(signals != 0, "signals", maps);
}

// Another process sends signals to this one, which sleeps while its threads want all CPUs, then reads and writes a file
void test_signals() {
    static volatile sig_atomic_t signals = 0;
    signal(SIGUSR1, [](int) { signals = signals + 1; });
    const int fd = open(kFile, O_CREAT | O_TRUNC | O_RDWR, 0600);
    check(fd >= 0 && pwrite(fd, "1234567", 8, 0) == 8, "file for signals", errno);
    const pid_t me = getpid(), from = fork();
    if (from == 0) {
        for (const long t0 = ms_now(); ms_now() - t0 < 1000; usleep(200)) if (kill(me, SIGUSR1) != 0) _exit(1);
        _exit(0);
    }
    if (!check(from > 0, "fork", errno)) return;
    g_stop = false;
    {
        const long cpus = sysconf(_SC_NPROCESSORS_ONLN), t0 = ms_now();
        Group others(cpus < Group::kMax ? static_cast<int>(cpus) : Group::kMax, [](void*) -> void* {
            while (!g_stop) {}
            return nullptr;
        });
        for (int i = 0; i < 10; ++i) usleep(20000);
        const long ms = ms_now() - t0;
        check(ms >= 200 && ms < 5000, "sleep between signals", ms);
        g_stop = true;
        others.join();
    }
    int broken = 0;
    for (const long t0 = ms_now(); ms_now() - t0 < 900;) {
        char buf[8] = "1234567";
        const ssize_t w = pwrite(fd, buf, 8, 0), e = errno, r = pread(fd, buf, 8, 0);
        check(w == 8 || (w < 0 && e == EINTR), "write between signals", w < 0 ? -e : w);
        check(r == 8 || (r < 0 && errno == EINTR), "read between signals", r < 0 ? -errno : r);
        broken += w < 0 || r < 0;
    }
    int status = 1;
    pid_t r;
    while ((r = waitpid(from, &status, 0)) < 0 && errno == EINTR) {}
    check(r == from && status == 0, "sender", status);
    signal(SIGUSR1, SIG_DFL);
    close(fd);
    unlink(kFile);
    check(signals >= 20, "signals of a process", signals);
    printf("[threadtest] %d signals, %d calls interrupted\n", static_cast<int>(signals), broken);
}

// Forks with the stack pointer near the given distance from the start of a page
[[gnu::noinline]] bool fork_at(unsigned below) {
    char* const here = static_cast<char*>(alloca(16));
    void* const p = alloca(((reinterpret_cast<uintptr_t>(here) - below) & 4095u) + 16u);
    asm volatile("" : : "r"(p) : "memory");
    const pid_t pid = fork();
    if (pid == 0) _exit(getpid() > 0 ? 7 : 1);
    int status = 0;
    waitpid(pid, &status, 0);
    asm volatile("" : : "r"(p) : "memory");
    return WIFEXITED(status) && WEXITSTATUS(status) == 7;
}

// The first signal after a fork, at every place of a page of the stack: some CPUs have the handler's argument there
void test_shared_stack() {
    static volatile sig_atomic_t got = 0;
    const auto note = [](int sig) { got = sig; };
    signal(SIGUSR1, note);
    signal(SIGUSR2, note);
    int good = 0;
    for (int i = 0; i < 32; ++i) {
        void* const deeper = alloca(256);
        asm volatile("" : : "r"(deeper));
        raise(SIGUSR2);
        const pid_t pid = fork();
        if (pid == 0) _exit(0);
        raise(SIGUSR1);
        good += got == SIGUSR1;
        if (pid > 0) waitpid(pid, nullptr, 0);
    }
    signal(SIGUSR1, SIG_DFL);
    signal(SIGUSR2, SIG_DFL);
    check(good == 32, "signals on a shared stack", good);

    // Frames across the end of a page, both pages shared: a SPARC CPU saves registers there
    good = 0;
    for (unsigned below = 0; below < 256; below += 8) good += fork_at(below);
    check(good == 32, "frames across shared pages", good);
}

// Processes that share memory and their signal handlers change the same words
#if __GCC_ATOMIC_LLONG_LOCK_FREE == 2 || defined(__sparc__) // others have no such operation
#pragma clang diagnostic ignored "-Watomic-alignment"
constexpr bool kDoubles = true;
#else
constexpr bool kDoubles = false;
#endif
struct SharedWords {
    uint8_t byte;
    uint16_t half;
    uint32_t word;
    alignas(8) uint64_t pair;
    uint32_t signals, stop, rounds[3];
    void add() {
        __atomic_fetch_add(&byte, 1, __ATOMIC_SEQ_CST);
        __atomic_fetch_add(&half, 1, __ATOMIC_SEQ_CST);
        uint32_t w = __atomic_load_n(&word, __ATOMIC_SEQ_CST);
        while (!__atomic_compare_exchange_n(&word, &w, w + 1, true, __ATOMIC_SEQ_CST, __ATOMIC_SEQ_CST)) {}
        if constexpr (kDoubles) __atomic_fetch_add(&pair, 0x1'0000'0001ull, __ATOMIC_SEQ_CST);
    }
};
SharedWords* g_words;

void test_shared_words() {
    void* const m = mmap(nullptr, 4096, PROT_READ | PROT_WRITE, MAP_SHARED | MAP_ANONYMOUS, -1, 0);
    if (!check(m != MAP_FAILED, "shared page")) return;
    g_words = static_cast<SharedWords*>(m);
    signal(SIGUSR1, [](int) {
        g_words->add();
        __atomic_fetch_add(&g_words->signals, 1, __ATOMIC_SEQ_CST);
    });
    pid_t pids[3];
    for (int i = 0; i < 3; ++i) {
        pids[i] = fork();
        if (pids[i] != 0) continue;
        uint32_t n = 0;
        for (; !__atomic_load_n(&g_words->stop, __ATOMIC_SEQ_CST); ++n) g_words->add();
        g_words->rounds[i] = n;
        _exit(0);
    }
    for (int i = 0; i < 50; ++i) {
        for (const pid_t to : pids) kill(to, SIGUSR1);
        usleep(1000);
    }
    __atomic_store_n(&g_words->stop, 1u, __ATOMIC_SEQ_CST);
    for (const pid_t pid : pids) {
        int status = 1;
        waitpid(pid, &status, 0);
        check(status == 0, "process with shared words", status);
    }
    signal(SIGUSR1, SIG_DFL);
    const uint32_t n = g_words->rounds[0] + g_words->rounds[1] + g_words->rounds[2] + g_words->signals;
    const uint64_t pair = g_words->pair;
    check(g_words->signals != 0, "signals beside shared words");
    check(g_words->word == n, "shared word", static_cast<int>(g_words->word - n));
    check(g_words->byte == (n & 0xffu) && g_words->half == (n & 0xffffu), "shared parts of a word");
    check(!kDoubles || (static_cast<uint32_t>(pair) == n && pair >> 32 == n), "shared pair of words", static_cast<int>(static_cast<uint32_t>(pair) - n));
    munmap(m, 4096);
}

#if defined(__hppa__)
// A compare and exchange that the kernel starts again (abi/hppa.h), its load at the end of a page and its store on the next one,
// whose translation is missing at first
asm(".section .text.two_pages, \"ax\", @progbits\n\t.align 4096\n\t.skip 4076\n\t.type cas_on_two_pages, @function\n"
    "cas_on_two_pages:\n\tldil L%0x4b520000, %r29\n\tbl 1f, %r31\n\tldo 12(%r29), %r29\n"
    "1:\tldw 0(%r26), %r28\n\tcomb,<>,n %r28, %r25, 2f\n\tstw %r24, 0(%r26)\n2:\tcopy %r0, %r29\n\tbv,n %r0(%r2)\n\tnop\n\t.text\n");
extern "C" uint32_t cas_on_two_pages(volatile uint32_t* p, uint32_t is, uint32_t now);

void test_two_pages() {
    volatile uint32_t word = 5;
    check(cas_on_two_pages(&word, 5, 6) == 5 && word == 6, "operation on two pages", static_cast<int>(word));
}
#endif

} // namespace

extern "C" int main() {
    struct {
        const char* name;
        void (*run)();
    } const tests[] = {{"local", test_local_data}, {"locks", test_locks}, {"waits", test_waits}, {"files", test_files}, {"heap", test_heap},
                       {"usr heap", test_usr_heap}, {"sessions", test_sessions},
                       {"detached", test_detached}, {"exit", test_exit}, {"calls", test_calls}, {"signals", test_signals},
                       {"shared stack", test_shared_stack}, {"shared words", test_shared_words},
#if defined(__hppa__)
                       {"two pages", test_two_pages},
#endif
                       {"processes", test_processes}};
    for (const auto& t : tests) {
        const long t0 = ms_now();
        t.run();
        printf("[threadtest] %s ms=%ld failed=%d\n", t.name, ms_now() - t0, g_bad);
    }
    return g_bad ? 1 : 0;
}
