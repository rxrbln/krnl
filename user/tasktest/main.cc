// Many tasks at once: blocking, wakeups, file access over shared memory and exit codes
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "libc/errno.h"
#include "libc/fcntl.h"
#include "libc/signal.h"
#include "libc/stdio.h"
#include "libc/stdlib.h"
#include "libc/string.h"
#include "libc/sys/wait.h"
#include "libc/time.h"
#include "libc/unistd.h"
#include "abi/pci.h"
#include "common/pci_client.h"
#include "common/ring_client.h"
#include "common/stop.h"

namespace {

constexpr char kFile[] = "/fs/tasktest.txt"; // read through the file server, which needs access to the caller's buffer

unsigned now_us() {
    timespec t{};
    clock_gettime(CLOCK_MONOTONIC, &t);
    return static_cast<unsigned>(t.tv_sec) * 1000000u + static_cast<unsigned>(t.tv_nsec / 1000);
}

ssize_t read_file(char* buf, size_t cap) {
    const int fd = open(kFile, O_RDONLY);
    if (fd < 0) return -2;
    const ssize_t n = read(fd, buf, cap);
    close(fd);
    return n;
}

bool create_file() {
    static constexpr char kText[] = "read by every task\n";
    const int fd = open(kFile, O_CREAT | O_WRONLY | O_TRUNC, 0644);
    if (fd < 0) return false;
    const bool ok = write(fd, kText, sizeof(kText) - 1) == static_cast<ssize_t>(sizeof(kText) - 1);
    return close(fd) == 0 && ok;
}

// Nanoseconds per open, read and close, the best of a few rounds.
unsigned file_cost() {
    unsigned best = ~0u;
    char buf[256];
    for (int round = 0; round < 5; ++round) {
        const unsigned t0 = now_us();
        for (int i = 0; i < 200; ++i) if (read_file(buf, sizeof(buf)) <= 0) return 0;
        const unsigned dt = now_us() - t0;
        if (dt < best) best = dt;
    }
    return best * 5u;
}

int child(unsigned i, int ready, int go, const char* want, ssize_t want_len) {
    char c = 1, buf[256];
    if (write(ready, &c, 1) != 1) return 120;
    if (read(go, &c, 1) != 0) return 121; // all wait here until the parent closes the pipe
    for (int round = 0; round < 3; ++round) {
        errno = 0;
        const ssize_t got = read_file(buf, sizeof(buf));
        if (got == want_len && memcmp(buf, want, static_cast<size_t>(want_len)) == 0) continue;
        printf("[tasktest] task %u round %d: read %d of %d bytes, errno=%d\n", i, round,
               static_cast<int>(got), static_cast<int>(want_len), errno);
        return 122;
    }
    return static_cast<int>(i % 100u);
}

// Busy programs that run until a common end, beside one that wakes up with every tick: all must get their turn.
bool busy_tasks_share() {
    constexpr int kBusy = 4;
    constexpr unsigned kRunUs = 600000;
    int out[2];
    if (pipe(out) != 0) return false;
    const unsigned t0 = now_us();
    pid_t pid[kBusy + 1];
    for (int i = 0; i <= kBusy; ++i) {
        pid[i] = fork();
        if (pid[i] != 0) continue;
        unsigned count = 0;
        for (; now_us() - t0 < kRunUs; ++count) if (i == kBusy) usleep(1000);
        if (i < kBusy) write(out[1], &count, sizeof(count));
        _exit(0);
    }
    close(out[1]);
    unsigned low = ~0u, high = 0, got = 0;
    for (unsigned c; read(out[0], &c, sizeof(c)) == static_cast<ssize_t>(sizeof(c)); ++got) {
        if (c < low) low = c;
        if (c > high) high = c;
    }
    close(out[0]);
    for (const pid_t p : pid) if (p > 0) waitpid(p, nullptr, 0);
    const bool ok = got == kBusy && low > high / 20u;
    printf("[tasktest] busy tasks=%u least=%u most=%u %s\n", got, low, high, ok ? "ok" : "FAILED");
    return ok;
}

// Two programs that answer each other through pipes must not wait for the slices of busy ones every time.
bool answers_beside_busy_tasks() {
    constexpr int kBusy = 8, kRounds = 100;
    int to[2], from[2];
    if (pipe(to) != 0 || pipe(from) != 0) return false;
    pid_t busy[kBusy];
    for (pid_t& p : busy) {
        p = fork();
        if (p == 0) for (volatile unsigned i = 0;;) i = i + 1;
    }
    const pid_t peer = fork();
    if (peer == 0) {
        close(to[1]);
        for (char c; read(to[0], &c, 1) == 1;) write(from[1], &c, 1);
        _exit(0);
    }
    const unsigned t0 = now_us();
    int rounds = 0;
    for (char c = 1; rounds < kRounds && write(to[1], &c, 1) == 1 && read(from[0], &c, 1) == 1;) ++rounds;
    const unsigned ms = (now_us() - t0) / 1000u;
    for (const pid_t p : busy) if (p > 0) { kill(p, SIGKILL); waitpid(p, nullptr, 0); }
    const int fds[] = {to[0], to[1], from[0], from[1]};
    for (const int fd : fds) close(fd);
    if (peer > 0) waitpid(peer, nullptr, 0);
    const bool ok = rounds == kRounds && ms < 1000u;
    printf("[tasktest] answers=%d beside %d busy tasks in %u ms %s\n", rounds, kBusy, ms, ok ? "ok" : "FAILED");
    return ok;
}

// Wakeups of the quietest CPU so far; the number of CPUs in cpus.
unsigned quietest_cpu(const unsigned* before, unsigned* now, unsigned* cpus) {
    constexpr size_t kCap = 65536;
    char* const text = static_cast<char*>(malloc(kCap));
    *cpus = 0;
    if (!text) return ~0u;
    const int fd = open("/proc/cpuidle", O_RDONLY);
    size_t len = 0;
    for (ssize_t n; fd >= 0 && (n = read(fd, text + len, kCap - 1 - len)) > 0;) len += static_cast<size_t>(n);
    if (fd >= 0) close(fd);
    text[len] = 0;
    unsigned least = ~0u;
    for (const char* p = text; (p = strstr(p, " wake=")) && *cpus < 256; ++*cpus) {
        now[*cpus] = static_cast<unsigned>(strtoul(p += 6, nullptr, 10));
        const unsigned woken = now[*cpus] - (before ? before[*cpus] : 0);
        if (woken < least) least = woken;
    }
    free(text);
    return least;
}

// A CPU without work stops its tick, which would wake it 100 times a second.
bool idle_cpus_sleep() {
    static unsigned before[256], after[256];
    unsigned cpus = 0, least = ~0u;
    for (int round = 0; round < 3 && least >= 50; ++round) {
        (void)quietest_cpu(nullptr, before, &cpus);
        if (cpus < 2) return true; // the only CPU has the programs that poll
        sleep(1);
        least = quietest_cpu(before, after, &cpus);
    }
    printf("[tasktest] idle cpus=%u, quietest woke up %u times in 1 s %s\n", cpus, least, least < 50 ? "ok" : "FAILED");
    return least < 50;
}

// Sleeps end at their time and not with a tick of 10 ms, beside a busy program too.
bool short_sleeps() {
    constexpr unsigned kSleeps = 50, kUs = 1000;
    unsigned took[2];
    for (unsigned& us : took) {
        const pid_t busy = &us == took ? -1 : fork();
        if (busy == 0) for (volatile unsigned i = 0;;) i = i + 1;
        const unsigned t0 = now_us();
        for (unsigned i = 0; i < kSleeps; ++i) usleep(kUs);
        us = now_us() - t0;
        if (busy > 0) { kill(busy, SIGKILL); waitpid(busy, nullptr, 0); }
    }
#if defined(__mips__)
    constexpr unsigned kLongest = 20u * kUs; // GXemul's timer does not fire more often than every 10 ms
#else
    constexpr unsigned kLongest = 8u * kUs;
#endif
    const bool ok = took[0] >= kSleeps * kUs && took[1] >= kSleeps * kUs && took[0] < kSleeps * kLongest;
    printf("[tasktest] %u sleeps of 1 ms took %u us, beside a busy task %u us %s\n", kSleeps, took[0], took[1], ok ? "ok" : "FAILED");
    return ok;
}

abi::IoRing g_ring;
// Across two pages, for the path of the kernel that copies rings.
constexpr size_t kMaxPage = 8192, kRingAt = kMaxPage - 8 * alignof(abi::IoRing);
alignas(kMaxPage) unsigned char g_ring_pages[2 * kMaxPage];
static_assert(sizeof(abi::IoRing) > 8 * alignof(abi::IoRing));
abi::IoRing& handler_ring() { return *reinterpret_cast<abi::IoRing*>(g_ring_pages + kRingAt); }
abi::OpCode g_wait_op; // kSleep or kPoll without files
volatile unsigned g_handler_us = 0;

int32_t sleep_for(abi::IoRing& ring, uint32_t ms) { return usr::ring_call(ring, usr::make_sqe(g_wait_op, 0, 0, 0, ms, 1)); }

unsigned timed_sleep(abi::IoRing& ring, uint32_t ms) {
    const unsigned t0 = now_us();
    while (sleep_for(ring, ms) == abi::kErrAgain) {}
    return now_us() - t0;
}

[[noreturn]] void sleep_in_handler(uintptr_t) {
    g_handler_us = timed_sleep(handler_ring(), 120);
    for (;;) (void)usr::ring_call(handler_ring(), usr::make_sqe(abi::OpCode::kSigReturn, 0, 0, 0, 0, 1));
}

// Each wait has its own timeout, also after one that was given up and around a signal handler that waits.
bool own_timeouts() {
    usr::ring_init(g_ring);
    usr::ring_init(handler_ring());
    bool ok = true;
    const auto check = [&](bool good, const char* what, unsigned us) {
        if (!good) printf("[tasktest] timeouts: %s, %s took %u us FAILED\n", g_wait_op == abi::OpCode::kPoll ? "poll" : "sleep", what, us);
        ok = ok && good;
    };
    const auto handle = [](uintptr_t handler) {
        return usr::ring_call(g_ring, usr::make_sqe(abi::OpCode::kSigAction, abi::kSigUsr1, handler, 0, 0, 1));
    };
    if (handle(reinterpret_cast<uintptr_t>(sleep_in_handler)) != abi::kErrOk) return check(false, "setting a signal handler", 0), false;
    constexpr abi::OpCode kOps[] = {abi::OpCode::kSleep, abi::OpCode::kPoll};
    for (const abi::OpCode op : kOps) {
        g_wait_op = op;
        // No other system call between the waits, it would end the first one.
        unsigned from = now_us();
        (void)sleep_for(g_ring, 40);
        while (sleep_for(g_ring, 100) == abi::kErrAgain) {}
        unsigned us = now_us() - from;
        check(us >= 135000u, "40 ms without a repetition and then 100 ms", us);

        const pid_t self = getpid(), pid = fork();
        if (pid == 0) {
            usleep(400000);
            kill(self, abi::kSigUsr1);
            _exit(0);
        }
        g_handler_us = 0;
        from = now_us();
        int32_t r;
        while ((r = sleep_for(g_ring, 600)) == abi::kErrAgain) {}
        us = now_us() - from;
        waitpid(pid, nullptr, 0);
        const bool poll = op == abi::OpCode::kPoll; // ends with the handler
        check(g_handler_us >= 115000u && g_handler_us < 400000u, "120 ms in a signal handler", g_handler_us);
        check(r == (poll ? abi::kErrIntr : abi::kErrOk) && us >= (poll ? 515000u : 595000u) && us < 900000u, "600 ms interrupted by it", us);
    }
    (void)handle(abi::kSigDfl);

    static volatile uint32_t word = 0;
    unsigned from = now_us();
    for (unsigned i = 0; i < 4; ++i) (void)usr::futex_wait(g_ring, &word, 0, 50);
    unsigned us = now_us() - from;
    check(us >= 195000u, "four futex waits of 50 ms", us);

    static abi::IpcMsg msg;
    abi::Sqe lazy = usr::make_sqe(abi::OpCode::kIpcRecv, abi::kIpcRecvAny, reinterpret_cast<uintptr_t>(&msg), sizeof(msg),
                                  abi::kIpcRecvTimeout | abi::kIpcRecvLazy, 1);
    lazy.aux[1] = 1;
    const pid_t busy = fork(); // the lazy timeout waits for a CPU with work
    if (busy == 0) for (volatile unsigned i = 0;;) i = i + 1;
    if (busy > 0) {
        (void)usr::ring_call(g_ring, lazy);
        kill(busy, SIGKILL);
        waitpid(busy, nullptr, 0);
    }
    from = now_us();
    for (unsigned i = 0; i < 5; ++i) (void)sleep_for(g_ring, 50);
    us = now_us() - from;
    check(busy > 0 && us >= 245000u && us < 350000u, "five times 50 ms after a lazy wait", us);
    printf("[tasktest] timeouts %s\n", ok ? "ok" : "FAILED");
    return ok;
}

// The end of .data and the begin of a large .bss are in one page, which must not be freed twice.
volatile unsigned g_set = 7;
volatile char g_large[400 * 1024];
bool forks_keep_data() {
    const uintptr_t page = reinterpret_cast<uintptr_t>(&g_set) & ~uintptr_t{4095}, size = 4096;
    bool ok = true;
    for (unsigned i = 0; i < 24 && ok; ++i) {
        const pid_t pid = fork();
        if (pid == 0) {
            const bool same = g_set == 7u + i && g_large[i * size] == 0;
            g_set = 0;
            g_large[i * size] = 1;
            char* const other = static_cast<char*>(malloc(1u << 18)); // takes what was freed by mistake
            if (other) memset(other, 0xAA, 1u << 18);
            _exit(same && other && g_set == 0 ? 0 : 1);
        }
        int st = -1;
        if (pid < 0) printf("[tasktest] fork %u: errno=%d FAILED\n", i, errno);
        ok = pid > 0 && waitpid(pid, &st, 0) == pid && st == 0 && g_set == 7u + i && g_large[i * size] == 0;
        g_set = g_set + 1u;
    }
    printf("[tasktest] data page %lx after forks %s\n", static_cast<unsigned long>(page), ok ? "ok" : "FAILED");
    return ok;
}

// waitpid() tells an exit code from a signal.
bool exit_statuses() {
    struct Case { int code, signal, seen; } constexpr kCases[] = {
        {0, 0, 0}, {7, 0, 7}, {137, 0, 137}, {255, 0, 255}, {300, 0, 44}, {-1, 0, 255},
        {0, SIGKILL, SIGKILL}, {0, SIGTERM, SIGTERM}, {0, SIGSEGV, SIGSEGV}};
    bool ok = true;
    for (unsigned i = 0; i < 2 * sizeof(kCases) / sizeof(kCases[0]); ++i) {
        const Case& c = kCases[i / 2];
        const pid_t pid = fork();
        if (pid == 0) {
            if (c.signal == SIGSEGV) *reinterpret_cast<volatile int*>(8) = 1;
            while (c.signal) usleep(100000);
            _exit(c.code);
        }
        if (c.signal && c.signal != SIGSEGV) kill(pid, c.signal);
        int st = -1;
        const bool waited = waitpid(i % 2 ? pid : -1, &st, 0) == pid;
        const bool good = waited && (c.signal ? WIFSIGNALED(st) && !WIFEXITED(st) && WTERMSIG(st) == c.seen
                                              : WIFEXITED(st) && !WIFSIGNALED(st) && WEXITSTATUS(st) == c.seen);
        if (!good) printf("[tasktest] exit code %d, signal %d: status 0x%x FAILED\n", c.code, c.signal, static_cast<unsigned>(st));
        ok = ok && good;
    }
    printf("[tasktest] exit statuses %s\n", ok ? "ok" : "FAILED");
    return ok;
}

abi::IoRing g_signal_ring;
volatile unsigned g_signals = 0;
pid_t g_test; // the process that runs the tests
[[noreturn]] void end_handler() {
    g_signals = g_signals + 1u;
    (void)usr::ring_call(g_signal_ring, usr::make_sqe(abi::OpCode::kSigReturn, 0, 0, 0, 0, 0));
    for (;;) {}
}
[[noreturn]] void on_signal(uintptr_t) { end_handler(); }
[[noreturn]] void abort_in_handler(uintptr_t) { abort(); }

bool set_handler(int sig, uintptr_t handler) {
    return usr::ring_call(g_signal_ring, usr::make_sqe(abi::OpCode::kSigAction, static_cast<uint32_t>(sig), handler, 0, 0, 0)) == abi::kErrOk;
}

// A process may signal itself whatever its rights are, and no other one by that. abort() always ends it.
bool signals_to_itself() {
    struct Case {
        const char* what;
        int ended_by;
        bool (*run)();
    } constexpr kCases[] = {
        {"abort", SIGABRT, [] { abort(); return false; }},
        {"abort with SIG_IGN", SIGABRT, [] { if (set_handler(SIGABRT, abi::kSigIgn)) abort(); return false; }},
        {"abort with a handler", SIGABRT, [] { if (set_handler(SIGABRT, reinterpret_cast<uintptr_t>(on_signal))) abort(); return false; }},
        {"abort in a handler", SIGABRT, [] { (void)(set_handler(SIGABRT, reinterpret_cast<uintptr_t>(abort_in_handler)) && raise(SIGABRT)); return false; }},
        {"raise", SIGTERM, [] { (void)raise(SIGTERM); return false; }},
        {"kill of itself", SIGKILL, [] { (void)kill(getpid(), SIGKILL); return false; }},
        {"raise with a handler", 0, [] {
            if (!set_handler(SIGTERM, reinterpret_cast<uintptr_t>(on_signal))) return false;
            for (unsigned i = 1; i <= 100; ++i) if (raise(SIGTERM) != 0 || g_signals != i) return false; // it has run by then
            return set_handler(SIGTERM, abi::kSigIgn) && raise(SIGTERM) == 0 && g_signals == 100;
        }},
        {"without rights", SIGTERM, [] {
            if (usr::ring_call(g_signal_ring, usr::make_sqe(abi::OpCode::kSetUid, 1000, 0, 0, 1000, 0)) < 0) return false;
            errno = 0;
            if (kill(g_test, SIGTERM) != -1 || errno != EPERM) return false;
            (void)raise(SIGTERM);
            return false;
        }},
    };
    usr::ring_init(g_signal_ring);
    g_test = getpid();
    bool ok = true;
    for (const Case& c : kCases) {
        const pid_t pid = fork();
        if (pid == 0) _exit(c.run() ? 0 : 1);
        int st = -1;
        const bool good = waitpid(pid, &st, 0) == pid &&
                          (c.ended_by ? WIFSIGNALED(st) && WTERMSIG(st) == c.ended_by : WIFEXITED(st) && WEXITSTATUS(st) == 0);
        if (!good) printf("[tasktest] %s: pid %d status 0x%x errno=%d FAILED\n", c.what, static_cast<int>(pid), static_cast<unsigned>(st), errno);
        ok = ok && good;
    }
    printf("[tasktest] signals to itself %s\n", ok ? "ok" : "FAILED");
    return ok;
}

// A lazy timeout ends a wait while some CPU has work.
bool lazy_wait_ends() {
    const pid_t waiter = fork();
    if (waiter == 0) {
        static abi::IoRing ring;
        static abi::IpcMsg msg;
        usr::ring_init(ring);
        abi::Sqe sqe = usr::make_sqe(abi::OpCode::kIpcRecv, abi::kIpcRecvAny, reinterpret_cast<uintptr_t>(&msg), sizeof(msg),
                                     abi::kIpcRecvTimeout | abi::kIpcRecvLazy, 1);
        sqe.aux[1] = 50;
        const unsigned t0 = now_us();
        const int32_t got = usr::ring_call(ring, sqe);
        _exit(got != abi::kErrAgain ? 1 : now_us() - t0 < 40000u ? 2 : 0);
    }
    int st = -1;
    pid_t done = 0;
    for (const unsigned t0 = now_us(); done == 0 && now_us() - t0 < 2000000u;) done = waitpid(waiter, &st, WNOHANG);
    if (waiter > 0 && done != waiter) {
        kill(waiter, SIGKILL);
        waitpid(waiter, nullptr, 0);
    }
    const bool ok = waiter > 0 && done == waiter && st == 0;
    printf("[tasktest] lazy timeout %s (status %d)\n", ok ? "ok" : "FAILED", st);
    return ok;
}

// A server that waits for requests ends in its own way, also when the signal comes just as it starts to wait.
bool servers_stop() {
    unsigned good = 0;
    constexpr unsigned kRounds = 80;
    int ready[2];
    if (pipe(ready) != 0) return false;
    for (unsigned i = 0; i < kRounds; ++i) {
        const unsigned at = now_us() + 3000u;
        const pid_t server = fork();
        if (server == 0) {
            static abi::IoRing ring;
            static abi::IpcMsg msg;
            usr::ring_init(ring);
            const char up = usr::take_stop_requests(ring) ? 1 : 0;
            if (write(ready[1], &up, 1) != 1) _exit(1);
            while (static_cast<int>(now_us() - at) < static_cast<int>(i / 4u * 2u) - 20) {}
            while (!usr::stop_requested()) {
                abi::Sqe recv = usr::make_sqe(abi::OpCode::kIpcRecv, abi::kIpcRecvAny, reinterpret_cast<uintptr_t>(&msg), sizeof(msg), 0, 1);
                if (i % 4u == 1) recv.op_flags = abi::kIpcRecvTimeout | abi::kIpcRecvLazy, recv.aux[1] = 20;
                usr::stop_ends_wait(recv);
                (void)usr::ipc_recv(ring, recv);
            }
            _exit(42);
        }
        char up = 0;
        int st = -1;
        if (server < 0 || read(ready[0], &up, 1) != 1 || !up) break;
        while (static_cast<int>(now_us() - at) < 0) {}
        // Stopped in that moment it must stay so, and continue with the signal that came before or after.
        const bool stopped = i % 4u >= 2, early = i % 4u == 3;
        bool ok = !stopped || (kill(server, abi::kSigTstp) == 0 && (!early || kill(server, SIGTERM) == 0));
        if (stopped) {
            usleep(2000);
            ok = waitpid(server, &st, WNOHANG) == 0 && ok && kill(server, abi::kSigCont) == 0;
        }
        ok = (early || kill(server, SIGTERM) == 0) && waitpid(server, &st, 0) == server && ok && WIFEXITED(st) && WEXITSTATUS(st) == 42;
        if (!ok) printf("[tasktest] stop of a server, round %u: status 0x%x FAILED\n", i, static_cast<unsigned>(st));
        good += ok;
    }
    printf("[tasktest] servers stopped: %u of %u %s\n", good, kRounds, good == kRounds ? "ok" : "FAILED");
    return good == kRounds;
}

constexpr char kTestDev[] = " 1b36:0005 "; // pci-testdev of QEMU, which nobody drives
constexpr unsigned kClientKib = 512, kDmaKib = 8u * 256u + 1024u + kClientKib;

// A value behind `key` in the first line of a file with `line`, or `none`
unsigned value_in(const char* file, const char* line, const char* key, unsigned none) {
    char text[4096];
    const int fd = open(file, O_RDONLY);
    size_t len = 0;
    for (ssize_t n; fd >= 0 && (n = read(fd, text + len, sizeof(text) - 1 - len)) > 0;) len += static_cast<size_t>(n);
    if (fd >= 0) close(fd);
    text[len] = 0;
    char* const at = strstr(text, line);
    if (!at) return none;
    if (char* const end = strchr(at, '\n')) *end = 0;
    const char* const v = strstr(at, key);
    return v ? static_cast<unsigned>(strtoul(v + strlen(key), nullptr, 10)) : none;
}
unsigned dma_kib() { return value_in("/dev/pci", kTestDev, " kept_kib=", 0); }
unsigned free_pages() { return value_in("/proc/meminfo", "free_pages=", "free_pages=", 0); }

int32_t dma_keep(abi::IoRing& ring, uint32_t bdf, bool keep) {
    abi::Sqe q = usr::make_sqe(abi::OpCode::kDevMap, 0, 0, 0, abi::kDevMapPciDmaKeep, 1);
    q.aux[0] = bdf, q.aux[1] = keep;
    return usr::ring_call(ring, q);
}

// Bus addresses of shared memory made of single pages, without a limit and with one that the first object was above
bool dma_pages(abi::IoRing& ring) {
    const uint32_t page = static_cast<uint32_t>(sysconf(_SC_PAGESIZE)), most = 4u * 1024u * 1024u / page;
    auto* pa = static_cast<uint64_t*>(calloc(most + 1u, sizeof(uint64_t)));
    const auto pin = [&](int32_t id, uint32_t how, uint64_t off, uint32_t len, uint64_t* out) {
        abi::Sqe q = usr::make_sqe(abi::OpCode::kDmaAlloc, static_cast<uint32_t>(id), 0, len, how, 1);
        q.offset = off, q.aux[0] = reinterpret_cast<uintptr_t>(out);
        return usr::ring_call(ring, q);
    };
    bool ok = pa != nullptr;
    uint64_t limit = 0;
    for (unsigned round = 0; ok && round < 2; ++round) {
        const uint32_t n = round ? most / 2u : most; // so that enough pages below the limit are free
        abi::Sqe q = usr::make_sqe(abi::OpCode::kShmCreate, 0, 0, n * page, abi::kShmDmaPages, 1);
        q.aux[2] = limit;
        const int32_t id = usr::ring_call(ring, q);
        pa[n] = 1;
        ok = id > 0 && pin(id, abi::kDmaShmPages, 0, n * page, pa) == 0 && pa[n] == 1;
        uint64_t top = 0, one = 0;
        for (unsigned i = 0; ok && i < n; ++i) {
            ok = pa[i] && pa[i] % page == 0 && (!limit || pa[i] + page <= limit) &&
                 pin(id, abi::kDmaShm, uint64_t{i} * page + 8u, 8, &one) == 0 && one == pa[i] + 8u;
            for (unsigned k = 0; ok && k < i; ++k) ok = pa[k] != pa[i];
            if (pa[i] > top) top = pa[i];
        }
        uint64_t two[2] = {};
        ok = ok && pin(id, abi::kDmaShmPages, uint64_t{n - 2u} * page, 2u * page, two) == 0 && two[0] == pa[n - 2u] && two[1] == pa[n - 1u] &&
             pin(id, abi::kDmaShmPages, 8, page, two) == abi::kErrInval && pin(id, abi::kDmaShmPages, 0, page + 8u, two) == abi::kErrInval &&
             pin(id, abi::kDmaShmPages, uint64_t{n - 1u} * page, 2u * page, two) == abi::kErrInval &&
             pin(id, abi::kDmaShmPages, 0, 0, two) == abi::kErrInval && pin(id, abi::kDmaShm, page - 8u, 16, two) == abi::kErrInval;
        ok = id > 0 && usr::ring_call(ring, usr::make_sqe(abi::OpCode::kShmUnmap, static_cast<uint32_t>(id), 0, 0, 0, 1)) == 0 && ok;
        limit = top; // without the highest page
    }
    free(pa);
    return ok;
}

// Gives the device memory in both ways, then ends: how 0 = with the device stopped, 1 = without, 2 = waits to be killed.
int dma_driver(uint32_t bdf, int how, uint32_t client, int bound, int ready) {
    static abi::IoRing ring;
    usr::ring_init(ring);
    char up;
    if (read(bound, &up, 1) != 1) return 7;
    abi::PciDevInfo info{};
    abi::Sqe map = usr::make_sqe(abi::OpCode::kDevMap, 0, reinterpret_cast<uintptr_t>(&info), sizeof(info), 3, 1);
    map.aux[0] = bdf;
    if (usr::ring_call(ring, map) != 0 || dma_keep(ring, bdf, true) != 0) return 1;
    uint64_t va = 0, pa = 0;
    for (unsigned i = 0; i < 8; ++i) {
        abi::Sqe q = usr::make_sqe(abi::OpCode::kDmaAlloc, 0, 0, 256u * 1024u, 0, 1);
        q.aux[0] = reinterpret_cast<uintptr_t>(&pa), q.aux[1] = reinterpret_cast<uintptr_t>(&va);
        if (usr::ring_call(ring, q) != 0) return 2;
    }
    const int32_t id = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kShmCreate, 0, 0, 1024u * 1024u, 0, 1));
    const int32_t other = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kShmCreate, 0, 0, 1024u * 1024u, 0, 1)); // no bus address
    if (id <= 0 || other <= 0) return 3;
    abi::Sqe pin = usr::make_sqe(abi::OpCode::kDmaAlloc, static_cast<uint32_t>(id), 0, 4096u, 1u, 1);
    pin.aux[0] = reinterpret_cast<uintptr_t>(&pa);
    if (usr::ring_call(ring, pin) != 0) return 4;
    if (!dma_pages(ring)) return 8;
    const int32_t shared = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kShmCreate, client, 0, kClientKib * 1024u, abi::kShmDmaPages, 1));
    uint64_t page[kClientKib / 4u];
    pin = usr::make_sqe(abi::OpCode::kDmaAlloc, static_cast<uint32_t>(shared), 0, kClientKib * 1024u, abi::kDmaShmPages, 1);
    pin.aux[0] = reinterpret_cast<uintptr_t>(page);
    if (shared <= 0 || usr::ring_call(ring, pin) != 0) return 9;
    if (how == 0 && dma_keep(ring, bdf, false) != 0) return 5;
    if (write(ready, &shared, sizeof(shared)) != sizeof(shared) || read(bound, &up, 1) != 1) return 6; // the client has it mapped
    while (how == 2) sleep(1);
    return 0;
}

// A device that nobody stopped keeps the memory of its driver until the next driver says that it stands still.
bool dma_memory_stays() {
    char row[4096];
    const int fd = open("/dev/pci", O_RDONLY);
    size_t len = 0;
    for (ssize_t n; fd >= 0 && (n = read(fd, row + len, sizeof(row) - 1 - len)) > 0;) len += static_cast<size_t>(n);
    if (fd >= 0) close(fd);
    row[len] = 0;
    const char* const at = strstr(row, kTestDev);
    if (!at || at - row < 7) return printf("[tasktest] dma memory: no test device, skipped\n"), true;
    const auto hex = [&](int i) { return strtoul((const char[]){at[i], at[i + 1], 0}, nullptr, 16); };
    const uint32_t bdf = abi::pci_encode_bdf(static_cast<uint8_t>(hex(-7)), static_cast<uint8_t>(hex(-4)), static_cast<uint8_t>(at[-1] - '0'));
    static abi::IoRing ring;
    usr::ring_init(ring);
    bool ok = dma_keep(ring, bdf, false) == abi::kErrPerm; // not its driver
    const unsigned before = free_pages();
    const pid_t client = getpid();
    static constexpr int kHow[] = {1, 2, 1, 2, 0, 0, 1, 0};
    for (const int how : kHow) {
        int bound[2], ready[2];
        if (pipe(bound) != 0 || pipe(ready) != 0) return false;
        const pid_t driver = fork(); // without the rights of this process
        if (driver == 0) close(bound[1]), _exit(dma_driver(bdf, how, static_cast<uint32_t>(client), bound[0], ready[1]));
        close(bound[0]), close(ready[1]);
        char up = 0;
        int st = -1;
        int32_t shared = 0;
        uint64_t va = 0;
        const bool runs = driver > 0 && usr::pci_bind(ring, at - 7, "tasktest", static_cast<uint32_t>(driver)) >= 0 &&
                          write(bound[1], &up, 1) == 1 && read(ready[0], &shared, sizeof(shared)) == sizeof(shared);
        abi::Sqe map = usr::make_sqe(abi::OpCode::kShmMap, static_cast<uint32_t>(shared), 0, 0, 0, 1);
        map.aux[0] = reinterpret_cast<uintptr_t>(&va);
        const bool mapped = runs && usr::ring_call(ring, map) == 0;
        auto* const mem = reinterpret_cast<uint32_t*>(static_cast<uintptr_t>(va));
        for (unsigned i = 0; mapped && i < kClientKib * 256u; ++i) mem[i] = i ^ static_cast<uint32_t>(shared);
        if (runs && write(bound[1], &up, 1) != 1) ok = false;
        close(bound[1]), close(ready[0]);
        if (runs && how == 2) kill(driver, SIGKILL);
        if (driver < 0 || waitpid(driver, &st, 0) != driver) return false;
        const unsigned kept = dma_kib(), want = how == 0 ? 0 : kDmaKib;
        bool same = mapped; // the pages stay those of the client, whatever the driver did
        for (unsigned i = 0; same && i < kClientKib * 256u; ++i) same = mem[i] == (i ^ static_cast<uint32_t>(shared));
        same = same && usr::ring_call(ring, usr::make_sqe(abi::OpCode::kShmUnmap, static_cast<uint32_t>(shared), 0, 0, 0, 1)) == 0;
        if (!same || dma_kib() != want) printf("[tasktest] dma memory: shared with a client, %u KiB kept after %d FAILED\n", dma_kib(), how), ok = false;
        if (kept != want || (how != 2 && st != 0)) printf("[tasktest] dma memory: %u KiB kept after %d, status 0x%x FAILED\n", kept, how, static_cast<unsigned>(st)), ok = false;
    }
    const unsigned after = free_pages();
    if (after + 256u < before) printf("[tasktest] dma memory: %u free pages, then %u FAILED\n", before, after), ok = false;
    printf("[tasktest] dma memory of a driver that did not stop its device %s\n", ok ? "ok" : "FAILED");
    return ok;
}

// Only drivers get memory that devices can reach, and the bus addresses of it.
bool dma_needs_rights() {
    static abi::IoRing ring;
    usr::ring_init(ring);
    uint64_t pa = 0;
    const int32_t id = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kShmCreate, 0, 0, 4096u, 0, 1));
    abi::Sqe pin = usr::make_sqe(abi::OpCode::kDmaAlloc, static_cast<uint32_t>(id), 0, 4096u, abi::kDmaShmPages, 1);
    pin.aux[0] = reinterpret_cast<uintptr_t>(&pa);
    const bool ok = id > 0 && usr::ring_call(ring, pin) == abi::kErrPerm && pa == 0 &&
                    usr::ring_call(ring, usr::make_sqe(abi::OpCode::kShmCreate, 0, 0, 4096u, abi::kShmDmaPages, 1)) == abi::kErrPerm;
    printf("[tasktest] dma memory needs the rights of a driver %s\n", ok ? "ok" : "FAILED");
    return ok;
}

// Runs a test in a process of its own and ends one that takes too long.
bool in_time(const char* name, bool (*test)()) {
    const pid_t pid = fork();
    if (pid == 0) _exit(test() ? 0 : 1);
    const pid_t limit = fork(); // one late deadline, so that no other timer hides a lost one
    if (limit == 0) {
        sleep(15);
        kill(pid, SIGKILL);
        _exit(0);
    }
    int st = -1;
    const bool ended = pid > 0 && waitpid(pid, &st, 0) == pid;
    if (limit > 0) {
        kill(limit, SIGKILL);
        waitpid(limit, nullptr, 0);
    }
    if (!ended || WIFSIGNALED(st)) printf("[tasktest] %s: no end in time FAILED\n", name);
    return ended && limit > 0 && WIFEXITED(st) && WEXITSTATUS(st) == 0;
}

} // namespace

// tasktest [tasks]
extern "C" int main(int argc, char** argv) {
    if (argc > 1 && !strcmp(argv[1], "super")) return dma_memory_stays() ? 0 : 1;
    const unsigned n = argc > 1 ? static_cast<unsigned>(strtoul(argv[1], nullptr, 0)) : 150u;
    pid_t* pid = static_cast<pid_t*>(calloc(n ? n : 1u, sizeof(pid_t)));
    char want[256];
    const ssize_t want_len = !create_file() ? -1 : read_file(want, sizeof(want));
    int ready[2], go[2];
    if (!pid || want_len <= 0 || pipe(ready) != 0 || pipe(go) != 0) {
        printf("[tasktest] setup failed, errno=%d\n", errno);
        return 2;
    }
    const unsigned cost_few = file_cost();
    unsigned made = 0;
    for (; made < n; ++made) {
        pid[made] = fork();
        if (pid[made] < 0) break;
        if (pid[made] == 0) {
            close(ready[0]);
            close(go[1]);
            _exit(child(made, ready[1], go[0], want, want_len));
        }
    }
    const int fork_errno = made < n ? errno : 0;
    close(ready[1]);
    close(go[0]);
    unsigned up = 0;
    for (char c; up < made && read(ready[0], &c, 1) == 1;) ++up;
    const unsigned cost_many = file_cost();
    close(go[1]);
    unsigned good = 0;
    const unsigned named = made > 100 ? 100 : made; // the others follow in any order
    for (unsigned i = 0; i < named; ++i) {
        int st = 0;
        const bool ok = waitpid(pid[i], &st, 0) == pid[i] && WIFEXITED(st) && WEXITSTATUS(st) == static_cast<int>(i % 100u);
        if (!ok) printf("[tasktest] task %u pid %d status 0x%x\n", i, static_cast<int>(pid[i]), st);
        good += ok;
    }
    for (unsigned left = made - named; left; --left) {
        int st = 0;
        const pid_t got = waitpid(-1, &st, 0);
        unsigned i = named;
        while (i < made && pid[i] != got) ++i;
        if (got > 0 && i < made && WIFEXITED(st) && WEXITSTATUS(st) == static_cast<int>(i % 100u)) ++good;
        else printf("[tasktest] wait for any: pid %d status 0x%x errno=%d\n", static_cast<int>(got), st, errno);
        if (i < made) pid[i] = -1;
    }
    const bool none_left = waitpid(-1, nullptr, 0) == -1 && errno == ECHILD;
    if (!none_left) printf("[tasktest] wait without children: errno=%d\n", errno);
    printf("[tasktest] tasks=%u started=%u good=%u fork_errno=%d file_ns=%u with_all_waiting=%u\n",
           made, up, good, fork_errno, cost_few, cost_many);
    unlink(kFile);
    const bool shared = busy_tasks_share(), answered = answers_beside_busy_tasks(), slept = idle_cpus_sleep();
    const bool exact = short_sleeps(), lazy = lazy_wait_ends();
    const bool data = in_time("data page", forks_keep_data), own = in_time("timeouts", own_timeouts), statuses = in_time("exit statuses", exit_statuses);
    const bool itself = in_time("signals", signals_to_itself), stopped = in_time("servers stop", servers_stop), rights = dma_needs_rights();
    return made == n && up == n && good == n && none_left && shared && answered && slept && exact && lazy && data && own && statuses && itself && stopped && rights ? 0 : 1;
}
