// poll() and select(): readiness, timeouts, wakeups and ends of waits, non-blocking files and wakeup latency
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "abi/ring.h"
#include "abi/syscall.h"
#include "common/ring_client.h"
#include "libc/arpa/inet.h"
#include "libc/errno.h"
#include "libc/fcntl.h"
#include "libc/limits.h"
#include "libc/netinet/in.h"
#include "libc/poll.h"
#include "libc/pthread.h"
#include "libc/signal.h"
#include "libc/stdio.h"
#include "libc/stdlib.h"
#include "libc/string.h"
#include "libc/sys/resource.h"
#include "libc/sys/socket.h"
#include "libc/sys/time.h"
#include "libc/sys/wait.h"
#include "libc/time.h"
#include "libc/unistd.h"

namespace {

constexpr int kLong = 5000; // ms, the end of waits that something else has to end
constexpr unsigned kStep = 50000; // us until the other side surely waits

uint64_t now_us() {
    timespec t{};
    clock_gettime(CLOCK_MONOTONIC, &t);
    return static_cast<uint64_t>(t.tv_sec) * 1000000u + static_cast<uint64_t>(t.tv_nsec / 1000);
}

int32_t ring_op(abi::OpCode op, uint32_t handle, uint32_t op_flags, uintptr_t addr = 0, uint64_t aux = 0) {
    abi::IoRing ring;
    usr::ring_init(ring);
    abi::Sqe sq = usr::make_sqe(op, handle, addr, 0, op_flags, 0);
    sq.aux[0] = aux;
    return usr::ring_call(ring, sq);
}

// poll() that counts as failed if only the timeout of a long wait ended it.
int wait_all(struct pollfd* p, nfds_t n, int ms) {
    const uint64_t t0 = now_us();
    const int r = poll(p, n, ms);
    return ms == kLong && now_us() - t0 >= uint64_t{kLong} * 1000u ? -1 : r;
}

int wait_for(int fd, short events, int ms, short* revents = nullptr) {
    struct pollfd p{fd, events, 0};
    const int r = wait_all(&p, 1, ms);
    if (revents) *revents = p.revents;
    return r;
}

template <class Fn> pid_t child(Fn fn) {
    const pid_t pid = fork();
    if (pid == 0) _exit(fn() ? 0 : 1);
    return pid;
}

bool succeeded(pid_t pid) {
    int st = -1;
    return pid > 0 && waitpid(pid, &st, 0) == pid && st == 0;
}

struct Pipe {
    int fd[2] = {-1, -1};
    Pipe() { (void)pipe(fd); }
    ~Pipe() { end(0), end(1); }
    void end(int i) {
        if (fd[i] >= 0) close(fd[i]);
        fd[i] = -1;
    }
    int in() const { return fd[0]; }
    int out() const { return fd[1]; }
};

// Does something after a while and stays until the end, as its exit would close files and end waits too.
class Later {
    Pipe done_;
    pid_t pid_;

public:
    template <class Fn> explicit Later(Fn fn) {
        pid_ = child([&] {
            done_.end(1);
            usleep(kStep);
            const bool ok = fn();
            char c;
            return read(done_.in(), &c, 1) == 0 && ok;
        });
    }
    bool good() {
        done_.end(1);
        return succeeded(pid_);
    }
};

bool ready_now() {
    Pipe p;
    short rev = 0;
    char c = 1;
    return wait_for(p.in(), POLLIN, 0) == 0 && wait_for(p.out(), POLLOUT, -1, &rev) == 1 && rev == POLLOUT &&
           write(p.out(), &c, 1) == 1 && wait_for(p.in(), POLLIN, -1, &rev) == 1 && rev == POLLIN;
}

bool timeouts() {
    Pipe p;
    constexpr int kMs[] = {1, 7, 30, 120};
    for (const int ms : kMs) {
        uint64_t t0 = now_us();
        if (wait_for(p.in(), POLLIN, ms) != 0) return false;
        const uint64_t took = now_us() - t0;
        t0 = now_us();
        if (poll(nullptr, 0, ms) != 0) return false;
        const uint64_t alone = now_us() - t0, least = static_cast<uint64_t>(ms) * 1000u;
        if (took >= least && took < least + 500000u && alone >= least) continue;
        printf("[polltest] timeout of %d ms took %u us, without files %u us\n", ms, static_cast<unsigned>(took), static_cast<unsigned>(alone));
        return false;
    }
    return true;
}

bool woken_by_write() {
    Pipe p;
    Later writer([&] { return write(p.out(), "x", 1) == 1; });
    short rev = 0;
    const bool ok = wait_for(p.in(), POLLIN, kLong, &rev) == 1 && rev == POLLIN;
    return writer.good() && ok;
}

// A full pipe can be written to again when PIPE_BUF bytes were read, not before.
bool woken_by_read() {
    Pipe p;
    static char buf[PIPE_BUF];
    if (fcntl(p.out(), F_SETFL, O_NONBLOCK) != 0) return false;
    while (write(p.out(), buf, sizeof(buf)) == PIPE_BUF) {}
    if (errno != EAGAIN || wait_for(p.out(), POLLOUT, 0) != 0) return false;
    // With room for 100 bytes a write of PIPE_BUF does nothing and a shorter one fits.
    if (read(p.in(), buf, 100) != 100 || write(p.out(), buf, PIPE_BUF) != -1 || errno != EAGAIN) return false;
    if (wait_for(p.out(), POLLOUT, 0) != 0 || write(p.out(), buf, 100) != 100) return false;
    const uint64_t t0 = now_us();
    Later reader([&] {
        if (read(p.in(), buf, 100) != 100) return false;
        usleep(kStep);
        return read(p.in(), buf, PIPE_BUF - 100) == PIPE_BUF - 100;
    });
    const bool ok = wait_for(p.out(), POLLOUT, kLong) == 1 && now_us() - t0 >= kStep;
    return reader.good() && ok && write(p.out(), buf, PIPE_BUF) == PIPE_BUF;
}

bool hang_up() {
    Pipe p, q;
    const pid_t pid = child([&] { usleep(kStep); return true; });
    p.end(1), q.end(0); // the child has the last ones
    short rev = 0;
    bool ok = wait_for(p.in(), 0, kLong, &rev) == 1 && rev == POLLHUP;
    ok = ok && wait_for(q.out(), 0, kLong, &rev) == 1 && rev == POLLHUP;
    fd_set in;
    FD_ZERO(&in);
    FD_SET(p.in(), &in);
    struct timeval tv{5, 0};
    ok = ok && select(p.in() + 1, &in, nullptr, nullptr, &tv) == 1 && FD_ISSET(p.in(), &in);
    char c;
    return succeeded(pid) && ok && read(p.in(), &c, 1) == 0;
}

// More files than one look copies at a time, some of them twice and some skipped.
bool many_files() {
    constexpr int kPipes = 40;
    Pipe p[kPipes];
    struct pollfd set[2 * kPipes];
    for (int i = 0; i < 2 * kPipes; ++i) set[i] = {i < kPipes ? p[i].in() : i % 2 ? p[i - kPipes].in() : -1, POLLIN, 0};
    Later writer([&] { return write(p[kPipes - 1].out(), "x", 1) == 1; });
    const int got = wait_all(set, 2 * kPipes, kLong);
    bool ok = got == 2 && set[kPipes - 1].revents == POLLIN && set[2 * kPipes - 1].revents == POLLIN && set[0].revents == 0;
    ok = writer.good() && ok;
    char c;
    ok = ok && read(p[kPipes - 1].in(), &c, 1) == 1 && poll(set, 2 * kPipes, 20) == 0; // nothing is left of the first wait
    struct pollfd bad{p[0].in() + 1000, POLLIN, 0};
    return ok && wait_all(&bad, 1, kLong) == 1 && bad.revents == POLLNVAL;
}

alignas(16) char g_signal_stack[8192];
volatile unsigned g_signals = 0;

void on_signal(uintptr_t) {
    g_signals = g_signals + 1;
    (void)ring_op(abi::OpCode::kSigReturn, 0, 0);
}

bool ended_by_signal() {
    Pipe p, go;
    const pid_t pid = child([&] {
        if (ring_op(abi::OpCode::kSigAction, abi::kSigUsr1, 0, reinterpret_cast<uintptr_t>(&on_signal),
                    reinterpret_cast<uintptr_t>(g_signal_stack + sizeof(g_signal_stack))) != 0) return false;
        for (unsigned i = 1; i <= 3; ++i) {
            if (write(go.out(), "x", 1) != 1) return false;
            const uint64_t t0 = now_us();
            errno = 0;
            if (wait_for(p.in(), POLLIN, i == 3 ? -1 : kLong) != -1 || errno != EINTR || g_signals != i) return false;
            if (now_us() - t0 > 2000000u) return false;
        }
        return wait_for(p.in(), POLLIN, 10) == 0; // the next one is not affected
    });
    char c;
    for (int i = 0; i < 3 && wait_for(go.in(), POLLIN, kLong) == 1 && read(go.in(), &c, 1) == 1; ++i) {
        usleep(kStep);
        (void)ring_op(abi::OpCode::kSignal, static_cast<uint32_t>(pid), abi::kSigUsr1);
    }
    return succeeded(pid);
}

// A killed task leaves nothing behind in the lists of the pipe; a stopped one goes on with its wait.
bool killed_and_stopped() {
    Pipe p;
    pid_t pid = child([&] { return wait_for(p.in(), POLLIN, -1) == 1; });
    usleep(kStep);
    int st = 0;
    if (pid <= 0 || kill(pid, SIGKILL) != 0 || waitpid(pid, &st, 0) != pid || st == 0) return false;
    char c;
    if (write(p.out(), "x", 1) != 1 || read(p.in(), &c, 1) != 1) return false;
    pid = child([&] { return wait_for(p.in(), POLLIN, kLong) == 1 && read(p.in(), &c, 1) == 1; });
    usleep(kStep);
    (void)ring_op(abi::OpCode::kSignal, static_cast<uint32_t>(pid), abi::kSigTstp);
    const bool wrote = write(p.out(), "x", 1) == 1;
    usleep(kStep);
    const bool unread = wait_for(p.in(), POLLIN, 0) == 1;
    (void)ring_op(abi::OpCode::kSignal, static_cast<uint32_t>(pid), abi::kSigCont);
    return succeeded(pid) && wrote && unread && wait_for(p.in(), POLLIN, 0) == 0;
}

unsigned free_pages() {
    char text[160] = {};
    const int fd = open("/proc/meminfo", O_RDONLY);
    const ssize_t n = read(fd, text, sizeof(text) - 1);
    close(fd);
    const char* at = n > 0 ? strstr(text, "free_pages=") : nullptr;
    return at ? static_cast<unsigned>(strtoul(at + 11, nullptr, 10)) : 0u;
}

// What the kernel has allocated for the waits of killed tasks is used again.
bool memory_of_waits() {
    constexpr unsigned kKills = 10, kNodeSize = 24; // bytes at least
    struct rlimit rl{};
    if (getrlimit(RLIMIT_NOFILE, &rl) != 0) return false;
    const unsigned n = rl.rlim_cur < 8192u ? static_cast<unsigned>(rl.rlim_cur) : 8192u;
    auto* set = static_cast<struct pollfd*>(malloc(n * sizeof(struct pollfd)));
    if (!set) return false;
    Pipe p, go;
    for (unsigned i = 0; i < n; ++i) set[i] = {p.in(), POLLIN, 0};
    unsigned before = 0;
    for (unsigned i = 0; i <= kKills; ++i) {
        const pid_t pid = child([&] { return write(go.out(), "x", 1) == 1 && poll(set, n, -1) >= 0; });
        char c;
        int st = 0;
        if (read(go.in(), &c, 1) != 1) return false;
        usleep(kStep);
        if (pid <= 0 || kill(pid, SIGKILL) != 0 || waitpid(pid, &st, 0) != pid) return false;
        if (i == 0) before = free_pages();
    }
    const unsigned after = free_pages();
    free(set);
    if (before && after + kKills * n / 4096u * kNodeSize / 2u >= before) return true;
    printf("[polltest] free pages before %u, after %u\n", before, after);
    return false;
}

struct Poller {
    int fd, result = -2;
    short revents = 0;
    pthread_t thread{};
    static void* run(void* self) {
        auto* p = static_cast<Poller*>(self);
        p->result = wait_for(p->fd, POLLIN, kLong, &p->revents);
        return nullptr;
    }
    bool start(int from) {
        fd = from;
        return pthread_create(&thread, nullptr, run, this) == 0;
    }
    void join() { pthread_join(thread, nullptr); }
};

bool two_threads() {
    Pipe p;
    Poller a, b, c;
    if (!a.start(p.in()) || !b.start(p.in())) return false;
    usleep(kStep);
    const bool wrote = write(p.out(), "x", 1) == 1;
    a.join(), b.join();
    char ch;
    if (!wrote || a.result != 1 || b.result != 1 || a.revents != POLLIN || b.revents != POLLIN || read(p.in(), &ch, 1) != 1) return false;
    const int copy = dup(p.in());
    if (!c.start(copy)) return false;
    usleep(kStep);
    close(copy); // by another thread than the one that waits
    c.join();
    return c.result == 1 && c.revents == POLLNVAL;
}

// The status file of a process hangs up when the process ends, and not with one of its threads.
bool process_end() {
    enum End { kReturn, kOtherThread, kFault, kKill, kWaiting, kEnds };
    for (int end = 0; end < kEnds; ++end) {
        Pipe go;
        const pid_t pid = child([&] {
            pthread_t t;
            const auto work = [](void* arg) -> void* {
                if (arg) _exit(5);
                return nullptr;
            };
            if (pthread_create(&t, nullptr, work, nullptr) != 0 || pthread_join(t, nullptr) != 0) return false;
            if (end == kWaiting) usleep(4 * kStep);
            else if (char c; wait_for(go.in(), POLLIN, kLong) != 1 || read(go.in(), &c, 1) != 1) return false;
            if (end == kFault) *reinterpret_cast<volatile int*>(8) = 1;
            if (end == kOtherThread && pthread_create(&t, nullptr, work, &t) != 0) return false;
            if (end == kOtherThread || end == kKill) sleep(10);
            return true;
        });
        char path[32];
        snprintf(path, sizeof(path), "/proc/%d/status", static_cast<int>(pid));
        const int fd = open(path, O_RDONLY);
        short revents = 0;
        if (fd < 0 || (end != kWaiting && wait_for(fd, 0, kStep / 1000 * 2) != 0)) return false;
        if (end == kKill ? kill(pid, SIGKILL) != 0 : end != kWaiting && write(go.out(), "x", 1) != 1) return false;
        if (wait_for(fd, 0, kLong, &revents) != 1 || revents != POLLHUP) return false;
        int st = 0;
        if (waitpid(pid, &st, WNOHANG) != pid) return false;
        const bool as_told = end == kKill ? WIFSIGNALED(st) && WTERMSIG(st) == SIGKILL
                           : end == kFault ? WIFSIGNALED(st) && WTERMSIG(st) == SIGSEGV
                           : WIFEXITED(st) && WEXITSTATUS(st) == (end == kOtherThread ? 5 : 0);
        if (!as_told || wait_for(fd, 0, 0, &revents) != 1 || revents != POLLHUP) return false; // collected
        close(fd);
    }
    return true;
}

// Writers and pollers on all CPUs: a lost wakeup would end a wait with its timeout.
bool no_lost_wakeups() {
    constexpr int kPairs = 4, kRounds = 400;
    pid_t pid[kPairs];
    for (pid_t& one : pid) one = child([] {
        Pipe to, from;
        const pid_t peer = child([&] {
            to.end(1), from.end(0);
            for (char c; wait_for(to.in(), POLLIN, kLong) == 1 && read(to.in(), &c, 1) == 1;) if (write(from.out(), &c, 1) != 1) return false;
            return true;
        });
        to.end(0), from.end(1);
        int i = 0;
        for (char c = 0; i < kRounds && write(to.out(), &c, 1) == 1 && wait_for(from.in(), POLLIN, kLong) == 1 && read(from.in(), &c, 1) == 1;) ++i;
        to.end(1);
        return succeeded(peer) && i == kRounds;
    });
    bool ok = true;
    for (const pid_t one : pid) ok = succeeded(one) && ok;
    return ok;
}

bool nonblocking_pipe() {
    Pipe p;
    char c;
    const int copy = dup(p.in());
    if (fcntl(p.in(), F_GETFL) != O_RDONLY || fcntl(p.in(), F_SETFL, O_RDONLY | O_NONBLOCK) != 0) return false;
    const pid_t pid = child([&] { return read(p.in(), &c, 1) == -1 && errno == EAGAIN; });
    bool ok = succeeded(pid) && fcntl(copy, F_GETFL) == (O_RDONLY | O_NONBLOCK) && fcntl(p.out(), F_GETFL) == O_WRONLY;
    errno = 0;
    ok = ok && read(copy, &c, 1) == -1 && errno == EAGAIN && write(p.out(), "x", 1) == 1 && read(copy, &c, 1) == 1;
    ok = ok && fcntl(copy, F_SETFL, 0) == 0 && fcntl(p.in(), F_GETFL) == O_RDONLY;
    close(copy);
    const pid_t writer = child([&] { usleep(kStep); return write(p.out(), "y", 1) == 1; });
    ok = ok && read(p.in(), &c, 1) == 1 && c == 'y'; // waits again
    return succeeded(writer) && ok;
}

// A look at a file of a server never gives kErrAgain, though the first one has to wait for the server.
bool first_look() {
    const int s = socket(AF_INET, SOCK_DGRAM, 0);
    abi::PollFd p{s, abi::kPollIn | abi::kPollOut, 0};
    abi::IoRing ring;
    usr::ring_init(ring);
    const int32_t r = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kPoll, 0, reinterpret_cast<uintptr_t>(&p), 1, 0, 0));
    close(s);
    return r == 1 && p.revents == abi::kPollOut;
}

bool fcntl_errors() {
    Pipe p;
    const auto fails = [](int r, int e) { return r == -1 && errno == e; };
    if (!fails(fcntl(p.in() + 1000, F_GETFL), EBADF) || !fails(fcntl(-1, F_SETFL, 0), EBADF) || !fails(fcntl(p.in(), 12345), EINVAL)) return false;
    if (!fails(fcntl(p.in(), F_DUPFD, -1), EINVAL)) return false;
    const int high = fcntl(p.in(), F_DUPFD, 100), next = fcntl(p.in(), F_DUPFD, 100);
    const bool ok = high == 100 && next == 101 && fcntl(high, F_GETFD) == 0 && fcntl(high, F_SETFD, 0) == 0 && write(p.out(), "x", 1) == 1;
    char c;
    const bool same = read(next, &c, 1) == 1;
    close(high), close(next);
    fd_set in;
    FD_ZERO(&in);
    FD_SET(high, &in);
    return ok && same && fails(select(high + 1, &in, nullptr, nullptr, nullptr), EBADF);
}

// Two writers of PIPE_BUF bytes each time and a slow reader: the blocks must not mix.
bool whole_blocks() {
    constexpr int kBlocks = 24;
    Pipe p;
    static char buf[PIPE_BUF];
    pid_t pid[2];
    for (int w = 0; w < 2; ++w) pid[w] = child([&] {
        p.end(0);
        memset(buf, 'a' + w, sizeof(buf));
        for (int i = 0; i < kBlocks; ++i) if (write(p.out(), buf, sizeof(buf)) != PIPE_BUF) return false;
        return true;
    });
    p.end(1);
    size_t total = 0;
    bool whole = true;
    char first = 0, part[1000];
    for (ssize_t n; (n = read(p.in(), part, sizeof(part))) > 0; total += static_cast<size_t>(n))
        for (ssize_t i = 0; i < n; ++i) {
            if ((total + static_cast<size_t>(i)) % PIPE_BUF == 0) first = part[i];
            whole = whole && part[i] == first;
        }
    const bool wrote = succeeded(pid[0]);
    return succeeded(pid[1]) && wrote && whole && total == size_t{2} * kBlocks * PIPE_BUF;
}

sockaddr_in local(uint16_t port) {
    sockaddr_in a{};
    a.sin_family = AF_INET;
    a.sin_port = htons(port);
    a.sin_addr.s_addr = htonl(0x7F000001u);
    return a;
}
const sockaddr* generic(const sockaddr_in& a) { return reinterpret_cast<const sockaddr*>(&a); }

struct Tcp {
    int listener = -1, a = -1, b = -1;
    bool listen_on(uint16_t port) {
        const sockaddr_in at = local(port);
        listener = socket(AF_INET, SOCK_STREAM, 0);
        return listener >= 0 && bind(listener, generic(at), sizeof(at)) == 0 && listen(listener, 4) == 0;
    }
    bool connect_to(uint16_t port) {
        const sockaddr_in at = local(port);
        a = socket(AF_INET, SOCK_STREAM, 0);
        return a >= 0 && connect(a, generic(at), sizeof(at)) == 0 && wait_for(listener, POLLIN, kLong) == 1 &&
               (b = accept(listener, nullptr, nullptr)) >= 0;
    }
    ~Tcp() {
        const int all[] = {listener, a, b};
        for (const int fd : all) if (fd >= 0) close(fd);
    }
};

bool nonblocking_tcp() {
    constexpr uint16_t kPort = 7301;
    Tcp t;
    char c = 0;
    short rev = 0;
    if (!t.listen_on(kPort) || fcntl(t.listener, F_SETFL, O_NONBLOCK) != 0 || accept(t.listener, nullptr, nullptr) != -1 || errno != EAGAIN) return false;
    if (wait_for(t.listener, POLLIN, 20) != 0 || !t.connect_to(kPort)) return false;
    if (fcntl(t.a, F_SETFL, O_RDWR | O_NONBLOCK) != 0 || fcntl(t.a, F_GETFL) != (O_RDWR | O_NONBLOCK) || fcntl(t.b, F_GETFL) != O_RDWR) return false;
    if (recv(t.a, &c, 1, 0) != -1 || errno != EAGAIN || recv(t.b, &c, 1, MSG_DONTWAIT) != -1 || errno != EAGAIN) return false;
    if (wait_for(t.a, POLLIN | POLLOUT, 0, &rev) != 1 || rev != POLLOUT || wait_for(t.a, POLLIN, 20) != 0) return false;
    static char block[16384];
    size_t sent = 0;
    for (ssize_t n; (n = send(t.a, block, sizeof(block), 0)) > 0;) sent += static_cast<size_t>(n);
    if (errno != EAGAIN || sent == 0) return false;
    const pid_t pid = child([&] { // takes everything after a while
        usleep(kStep);
        size_t got = 0;
        for (ssize_t n; got < sent && (n = recv(t.b, block, sizeof(block), 0)) > 0;) got += static_cast<size_t>(n);
        return got == sent && send(t.b, "x", 1, 0) == 1;
    });
    const bool writable = wait_for(t.a, POLLOUT, kLong) == 1, readable = wait_for(t.a, POLLIN, kLong) == 1 && recv(t.a, &c, 1, 0) == 1;
    const bool drained = wait_for(t.a, POLLIN, 0) == 0;
    if (!succeeded(pid) || !writable || !readable || !drained) return false;
    close(t.b), t.b = -1;
    return wait_for(t.a, POLLIN, kLong) == 1 && recv(t.a, &c, 1, 0) == 0; // the end of the stream
}

bool nonblocking_connect() {
    const sockaddr_in at = local(7302), none = local(7303);
    Tcp t;
    if (!t.listen_on(7302)) return false;
    const int s = socket(AF_INET, SOCK_STREAM, 0), refused = socket(AF_INET, SOCK_STREAM, 0);
    bool ok = fcntl(s, F_SETFL, O_NONBLOCK) == 0 && connect(s, generic(at), sizeof(at)) == -1 && errno == EINPROGRESS;
    int err = -1;
    socklen_t len = sizeof(err);
    ok = ok && wait_for(s, POLLOUT, kLong) == 1 && getsockopt(s, SOL_SOCKET, SO_ERROR, &err, &len) == 0 && err == 0;
    ok = ok && fcntl(s, F_GETFL) == (O_RDWR | O_NONBLOCK);
    ok = ok && fcntl(refused, F_SETFL, O_NONBLOCK) == 0 && connect(refused, generic(none), sizeof(none)) == -1;
    if (ok && errno == EINPROGRESS) ok = wait_for(refused, POLLOUT, kLong) == 1 && getsockopt(refused, SOL_SOCKET, SO_ERROR, &err, &len) == 0 && err == ECONNREFUSED;
    close(s), close(refused);
    return ok;
}

bool udp_wakeup() {
    const sockaddr_in at = local(7304);
    const int in = socket(AF_INET, SOCK_DGRAM, 0), out = socket(AF_INET, SOCK_DGRAM, 0);
    char c = 0;
    bool ok = bind(in, generic(at), sizeof(at)) == 0 && fcntl(in, F_SETFL, O_NONBLOCK) == 0 && recv(in, &c, 1, 0) == -1 && errno == EAGAIN;
    ok = ok && wait_for(in, POLLIN, 20) == 0 && fcntl(in, F_SETFL, 0) == 0;
    Later sender([&] {
        for (int i = 0; i < 2; ++i) if (usleep(kStep) != 0 || sendto(out, "x", 1, 0, generic(at), sizeof(at)) != 1) return false;
        return true;
    });
    ok = ok && wait_for(in, POLLIN, kLong) == 1 && recv(in, &c, 1, 0) == 1 && recv(in, &c, 1, 0) == 1 && c == 'x';
    close(in), close(out);
    return sender.good() && ok;
}

// The terminal server tells when a line is there.
bool terminal() {
    const int ctl = open("/dev/pts/1/ctl", O_WRONLY), master = open("/dev/pts/1/master", O_RDWR), slave = open("/dev/pts/1/slave", O_RDWR | O_NONBLOCK);
    if (ctl < 0 || master < 0 || slave < 0 || write(ctl, "reset", 5) != 5) return false;
    char text[16];
    errno = 0;
    bool ok = read(slave, text, sizeof(text)) == -1 && errno == EAGAIN && wait_for(slave, POLLIN, 0) == 0;
    const uint64_t t0 = now_us();
    Later typist([&] {
        if (write(master, "o", 1) != 1) return false;
        usleep(kStep);
        return write(master, "k\n", 2) == 2;
    });
    ok = ok && wait_for(slave, POLLIN, kLong) == 1 && now_us() - t0 >= 2 * kStep && read(slave, text, sizeof(text)) == 3 && memcmp(text, "ok\n", 3) == 0;
    ok = typist.good() && ok && wait_for(slave, POLLIN, 0) == 0;
    ok = ok && write(slave, "out", 3) == 3 && wait_for(master, POLLIN, kLong) == 1 && read(master, text, sizeof(text)) == 3;
    write(ctl, "reset", 5);
    close(ctl), close(master), close(slave);
    return ok;
}

// Reads of a terminal in line mode end at lines and at Ctrl-D. `type` enters text.
template <class Type> bool lines(int fd, Type type) {
    char text[4000]; // more than one request
    const auto gets = [&](const char* want) {
        const ssize_t n = read(fd, text, sizeof(text)), len = static_cast<ssize_t>(strlen(want));
        if (n == len && memcmp(text, want, strlen(want)) == 0) return true;
        printf("[polltest] read gave %d instead of %d\n", static_cast<int>(n), static_cast<int>(len));
        return false;
    };
    const auto nothing = [&] {
        errno = 0;
        return read(fd, text, sizeof(text)) == -1 && errno == EAGAIN && wait_for(fd, POLLIN, 0) == 0;
    };
    const int flags = fcntl(fd, F_GETFL);
    if (fcntl(fd, F_SETFL, flags | O_NONBLOCK) != 0 || !nothing()) return false;
    if (!type("one") || !nothing() || !type("\ntwo\n") || !gets("one\n") || !gets("two\n") || !nothing()) return false;
    if (!type("\x04") || wait_for(fd, POLLIN, 0) != 1 || !gets("") || !nothing()) return false;
    if (!type("part\x04") || wait_for(fd, POLLIN, 0) != 1 || !gets("part") || !nothing()) return false;
    if (!type("x\n\x04y\x04\x04") || !gets("x\n") || !gets("") || !gets("y") || !gets("") || !nothing()) return false;
    if (!type("ab\x04\b\bc\n") || !gets("ab") || !gets("c\n") || !nothing()) return false; // what was sent cannot be erased
    if (fcntl(fd, F_SETFL, flags) != 0) return false;
    constexpr const char* kTyped[] = {"late\n", "\x04"};
    constexpr const char* kGot[] = {"late\n", ""};
    for (int i = 0; i < 2; ++i) {
        const uint64_t t0 = now_us();
        Later typist([&] { return type(kTyped[i]); });
        const bool ok = gets(kGot[i]) && now_us() - t0 >= kStep;
        if (!typist.good() || !ok) return false;
    }
    return true;
}

// Standard input of a program is a stream of lines that does not end where nothing is typed.
template <class Type> bool stdin_lines(int fd, Type type) {
    if (dup2(fd, 0) != 0) return false;
    Later typist([&] { return type("first\n") && usleep(kStep) == 0 && type("second 2\nthird\n") && usleep(kStep) == 0 && type("\x04"); });
    char text[100], word[20];
    int n = 0;
    bool ok = fgets(text, sizeof(text), stdin) == text && strcmp(text, "first\n") == 0;
    ok = ok && scanf("%19s %d", word, &n) == 2 && strcmp(word, "second") == 0 && n == 2 && getchar() == '\n' && getchar() == 't';
    ok = ok && fread(text, 1, sizeof(text), stdin) == 5 && memcmp(text, "hird\n", 5) == 0 && feof(stdin) && getchar() == EOF;
    clearerr(stdin);
    if (!typist.good() || !ok || fcntl(0, F_SETFL, O_NONBLOCK) != 0) return false;
    errno = 0;
    ok = getchar() == EOF && errno == EAGAIN && ferror(stdin) && !feof(stdin);
    clearerr(stdin);
    return fcntl(0, F_SETFL, 0) == 0 && ok && type("last\n") && fgets(text, sizeof(text), stdin) && strcmp(text, "last\n") == 0;
}

bool pty_input() {
    const int ctl = open("/dev/pts/1/ctl", O_WRONLY), master = open("/dev/pts/1/master", O_RDWR), slave = open("/dev/pts/1/slave", O_RDWR);
    if (ctl < 0 || master < 0 || slave < 0 || write(ctl, "reset", 5) != 5) return false;
    const auto type = [&](const char* s) { return write(master, s, strlen(s)) == static_cast<ssize_t>(strlen(s)); };
    const bool ok = lines(slave, type) && stdin_lines(slave, type);
    Later operator_([&] { return write(ctl, "hangup", 6) == 6; });
    char c;
    const bool ended = read(slave, &c, 1) == 0 && read(slave, &c, 1) == 0;
    const bool good = operator_.good() && ok && ended;
    write(ctl, "reset", 5);
    return good;
}

bool console_input() {
    const int ctl = open("/dev/consctl", O_WRONLY), in = open("/dev/cons", O_RDONLY);
    const auto type = [&](const char* s) {
        char cmd[64];
        const int n = snprintf(cmd, sizeof(cmd), "inject %s", s);
        return write(ctl, cmd, static_cast<size_t>(n)) == n;
    };
    return ctl >= 0 && in >= 0 && write(ctl, "rawoff", 6) == 6 && lines(in, type) && stdin_lines(in, type);
}

// Microseconds from a write until the other side has polled, read and answered, and the same back.
unsigned round_trip(int a, int b, int rounds) {
    const pid_t pid = child([&] {
        char c;
        for (int i = 0; i < rounds; ++i) if (wait_for(b, POLLIN, kLong) != 1 || recv(b, &c, 1, 0) != 1 || send(b, &c, 1, 0) != 1) return false;
        return true;
    });
    const uint64_t t0 = now_us();
    char c = 0;
    int i = 0;
    while (i < rounds && send(a, &c, 1, 0) == 1 && wait_for(a, POLLIN, kLong) == 1 && recv(a, &c, 1, 0) == 1) ++i;
    const uint64_t took = now_us() - t0;
    return succeeded(pid) && i == rounds ? static_cast<unsigned>(took / static_cast<unsigned>(rounds)) : 0u;
}

unsigned pipe_round_trip(int rounds) {
    Pipe to, from;
    const pid_t pid = child([&] {
        char c;
        for (int i = 0; i < rounds; ++i) if (wait_for(to.in(), POLLIN, kLong) != 1 || read(to.in(), &c, 1) != 1 || write(from.out(), &c, 1) != 1) return false;
        return true;
    });
    const uint64_t t0 = now_us();
    char c = 0;
    int i = 0;
    while (i < rounds && write(to.out(), &c, 1) == 1 && wait_for(from.in(), POLLIN, kLong) == 1 && read(from.in(), &c, 1) == 1) ++i;
    const uint64_t took = now_us() - t0;
    return succeeded(pid) && i == rounds ? static_cast<unsigned>(took / static_cast<unsigned>(rounds)) : 0u;
}

// Each test is a process of its own, so one that never ends is a failure too.
bool run_limited(bool (*test)()) {
    constexpr int kLimit = 20000;
    const pid_t pid = child([&] {
        errno = 0;
        const bool ok = test();
        if (!ok) printf("[polltest] errno=%d\n", errno);
        return ok;
    });
    int st = -1;
    for (int ms = 0; pid > 0 && ms < kLimit; ms += 10) {
        if (waitpid(pid, &st, WNOHANG) == pid) return st == 0;
        usleep(10000);
    }
    if (pid > 0) { kill(pid, SIGKILL); waitpid(pid, &st, 0); }
    return false;
}

// Opt-in on a serial console after "svc start hid-srv". This injects input.
bool exclusive_input() {
    const int ctl = open("/dev/hidctl", O_WRONLY);
    if (ctl < 0) return false;
    const auto check = [ctl](const char* path, const char* packet) {
        const int other = open(path, O_RDONLY | O_NONBLOCK);
        const int owner = open(path, O_RDONLY | O_EXCL | O_NONBLOCK);
        if (other < 0 || owner < 0) return false;
        const int copy = dup(owner);
        if (copy < 0 || close(owner) || open(path, O_RDONLY | O_EXCL) >= 0 || errno != EBUSY) return false;
        const auto inject = [&]() { return write(ctl, packet, strlen(packet)) == static_cast<ssize_t>(strlen(packet)); };
        char buf[128];
        pollfd fds[] = {{other, POLLIN, 0}, {copy, POLLIN, 0}};
        if (!inject() || poll(fds, 2, 500) != 1 || fds[0].revents || fds[1].revents != POLLIN) return false;
        if (read(other, buf, sizeof(buf)) > 0 || read(copy, buf, sizeof(buf)) <= 0) return false;
        // Pending input must not leak to other readers when the grab ends.
        if (!inject() || close(copy) || read(other, buf, sizeof(buf)) > 0) return false;
        if (!inject() || poll(fds, 1, 500) != 1 || read(other, buf, sizeof(buf)) <= 0) return false;
        close(other);
        // Leave this one to process exit. The next run must be able to grab it.
        return open(path, O_RDONLY | O_EXCL) >= 0;
    };
    return check("/dev/kbd", "sc 1E 9E") && check("/dev/mouse", "ms 08 05 02");
}

struct Test {
    const char* name;
    bool (*run)();
};
constexpr Test kTests[] = {
    {"ready", ready_now}, {"timeout", timeouts}, {"write", woken_by_write}, {"read", woken_by_read}, {"hang-up", hang_up},
    {"many files", many_files}, {"signal", ended_by_signal}, {"kill and stop", killed_and_stopped}, {"memory", memory_of_waits}, {"threads", two_threads},
    {"wakeups", no_lost_wakeups}, {"non-blocking pipe", nonblocking_pipe}, {"fcntl", fcntl_errors}, {"PIPE_BUF", whole_blocks},
    {"first look", first_look}, {"tcp", nonblocking_tcp}, {"connect", nonblocking_connect}, {"udp", udp_wakeup}, {"terminal", terminal},
    {"process end", process_end}, {"pty input", pty_input}, {"console input", console_input},
};

} // namespace

// polltest [test]...
extern "C" int main(int argc, char** argv) {
    if (argc == 2 && strcmp(argv[1], "hid") == 0) {
        const bool ok = run_limited(exclusive_input) && run_limited(exclusive_input);
        printf("[polltest] exclusive HID %s\n", ok ? "OK" : "FAILED");
        return ok ? 0 : 1;
    }
    unsigned run = 0, good = 0;
    for (const Test& t : kTests) {
        bool wanted = argc < 2;
        for (int i = 1; i < argc; ++i) wanted = wanted || strcmp(argv[i], t.name) == 0;
        if (!wanted) continue;
        ++run;
        const bool ok = run_limited(t.run);
        good += ok;
        if (!ok) printf("[polltest] %s FAILED\n", t.name);
    }
    unsigned us[2] = {};
    if (argc < 2) {
        us[0] = pipe_round_trip(200);
        if (Tcp t; t.listen_on(7305) && t.connect_to(7305)) us[1] = round_trip(t.a, t.b, 50);
        printf("[polltest] there and back: pipe %u us, tcp %u us\n", us[0], us[1]);
    }
    printf("[polltest] tests=%u good=%u\n", run, good);
    return run == good && (argc >= 2 || (us[0] && us[1])) ? 0 : 1;
}
