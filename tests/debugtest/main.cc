// Debugging of processes: events, memory, registers, breakpoints and what happens when one side ends
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "common/ring_client.h"
#include "libc/errno.h"
#include "libc/fcntl.h"
#include "libc/poll.h"
#include "libc/pthread.h"
#include "libc/signal.h"
#include "libc/stdio.h"
#include "libc/stdlib.h"
#include "libc/string.h"
#include "libc/sys/mman.h"
#include "libc/sys/wait.h"
#include "libc/time.h"
#include "libc/unistd.h"
#include "libdbg/dbg.h"
#include "libdbg/insn.h"

namespace {

// Seen by all processes of the test
struct Shared {
    volatile uint32_t go, count[8], value, signals;
};

abi::IoRing g_ring;
Shared* g_shared;
int g_bad = 0, g_checks = 0;
uint32_t g_parent = 0; // process id
volatile uint32_t g_private = 1111;
extern const volatile uint32_t kReadOnly;
const volatile uint32_t kReadOnly = 2222;
uint8_t g_untouched[32768];

bool check(bool ok, const char* what, long value = 0) {
    ++g_checks;
    if (ok) return true;
    ++g_bad;
    printf("[debugtest] %s failed (%ld)\n", what, value);
    return false;
}

void sleep_ms(long ms) {
    const timespec t{ms / 1000, ms % 1000 * 1000000};
    nanosleep(&t, nullptr);
}

// Waits a limited time for another process.
template <class Fn>
bool soon(Fn fn) {
    for (int i = 0; i < 300; ++i) {
        if (fn()) return true;
        sleep_ms(10);
    }
    return false;
}

[[gnu::noinline, gnu::aligned(64)]] uint32_t answer() {
    asm volatile("" ::: "memory");
    return 41;
}
[[gnu::noinline, gnu::aligned(64)]] uint32_t other_answer() {
    asm volatile("" ::: "memory");
    return 42;
}
[[noreturn, gnu::noinline]] void landing() {
    g_shared->value = 77;
    _exit(77);
}
uint32_t (*volatile g_answer)() = answer; // the compiler must not know the result
template <class Fn>
uintptr_t fn_code(Fn fn) {
    const auto p = reinterpret_cast<uintptr_t>(fn);
#if defined(__hppa__) && defined(__LP64__)
    return reinterpret_cast<const uintptr_t*>(p)[2];
#else
    return p;
#endif
}
uintptr_t code(uint32_t (*fn)()) { return fn_code(fn); }

[[noreturn]] void busy(uint32_t i) {
    while (g_shared->go == 0) g_shared->count[i] = g_shared->count[i] + 1;
    _exit(static_cast<int>(g_private == 1111 && kReadOnly == 2222 ? g_answer() : 90));
}

template <class Fn>
pid_t start(Fn fn) {
    memset(const_cast<uint32_t*>(g_shared->count), 0, sizeof(g_shared->count));
    g_shared->go = 0;
    g_shared->value = 0;
    g_shared->signals = 0;
    const pid_t pid = fork();
    if (pid == 0) {
        fn();
        _exit(99);
    }
    check(pid > 0, "fork", errno);
    return pid;
}

bool moves(const volatile uint32_t& n) {
    const uint32_t before = n;
    return soon([&] { return n != before; });
}
bool stands(const volatile uint32_t& n) {
    const uint32_t before = n;
    sleep_ms(30);
    return n == before;
}

unsigned now_us() {
    timespec t{};
    clock_gettime(CLOCK_MONOTONIC, &t);
    return static_cast<unsigned>(t.tv_sec) * 1000000u + static_cast<unsigned>(t.tv_nsec / 1000);
}

// 128 + the signal for a process that one has ended
int exit_code(pid_t pid) {
    int st = -1;
    if (waitpid(pid, &st, 0) != pid) return -1;
    return WIFSIGNALED(st) ? 128 + WTERMSIG(st) : WEXITSTATUS(st);
}

bool expect(dbg::Process& p, uint32_t kind, abi::DebugEvent& ev, const char* what) {
    ev = {};
    const int32_t rc = p.wait(ev, 3000);
    return check(rc == 0 && ev.kind == kind, what, rc != 0 ? rc : static_cast<long>(ev.kind));
}

bool attach(dbg::Process& p, abi::DebugEvent& ev) {
    const int32_t rc = p.attach();
    return check(rc == 0, "attach", rc) && expect(p, abi::kDebugStopped, ev, "stop after attach") && check(ev.pid == p.pid(), "event pid", ev.pid);
}

void running_process() {
    const pid_t pid = start([] { busy(0); });
    check(moves(g_shared->count[0]), "child runs");
    dbg::Process p(g_ring, static_cast<uint32_t>(pid));
    abi::DebugEvent ev{};
    check(p.stop() == abi::kErrPerm, "stop without attaching");
    if (!attach(p, ev)) return;
    check(stands(g_shared->count[0]), "stopped process stands");
    check(p.attach() == abi::kErrBusy, "attach twice");
    check(p.wait(ev, 20) == abi::kErrTimedOut, "time limit of wait");

    // Its CPU sleeps by now and has to be woken.
    unsigned slowest = 0;
    for (int i = 0; i < 5; ++i) {
        sleep_ms(15);
        const uint32_t before = g_shared->count[0];
        const unsigned t0 = now_us();
        check(p.cont() == 0, "continue");
        while (g_shared->count[0] == before && now_us() - t0 < 1000000u)
            for (volatile int spin = 0; spin < 1000;) spin = spin + 1;
        const unsigned dt = now_us() - t0;
        if (dt > slowest) slowest = dt;
        if (!(p.stop() == 0 && expect(p, abi::kDebugStopped, ev, "stop again"))) return;
    }
    check(slowest < 200000u, "time to continue", slowest);
    printf("[debugtest] continued within %u us\n", slowest);

    const pid_t sibling = fork(); // shares pages with the process, over their parent
    if (sibling == 0) busy(1);
    abi::DebugInfo info{};
    usr::Vec<abi::DebugThread> threads;
    check(p.info(info, &threads) == 1 && info.pid == static_cast<uint32_t>(pid) && info.parent == static_cast<uint32_t>(getpid()), "info");
    check(threads.size() == 1 && threads[0].tid == info.pid && threads[0].state == 'T', "thread state", threads.empty() ? 0 : threads[0].state);
    check(usr::str_eq(info.name, "debugtest"), "name");

    usr::Vec<abi::DebugReg> regs;
    const int32_t n = p.regs(p.pid(), regs), pc = dbg::find_reg(regs, abi::kDebugRegPc), sp = dbg::find_reg(regs, abi::kDebugRegSp);
    check(n > 8 && pc >= 0 && sp >= 0, "registers", n);
    if (pc >= 0) check(regs[pc].value >= info.code_lo && regs[pc].value < info.code_hi && regs[pc].value == ev.pc, "pc in the program");

    // Memory: changes are private to the process, also in pages it shares with parent and sibling
    const auto priv = reinterpret_cast<uintptr_t>(&g_private), ro = reinterpret_cast<uintptr_t>(&kReadOnly);
    uint32_t v = 0;
    check(p.read(priv, &v, sizeof(v)) == sizeof(v) && v == 1111, "read data", v);
    v = 3333;
    check(p.write(priv, &v, sizeof(v)) == sizeof(v), "write data");
    check(p.write(ro, &v, sizeof(v)) == sizeof(v), "write read-only data");
    v = 0;
    check(p.read(ro, &v, sizeof(v)) == sizeof(v) && v == 3333, "read back", v);
    check(g_private == 1111 && kReadOnly == 2222, "own memory unchanged");
    v = 1111;
    p.write(priv, &v, sizeof(v));
    v = 2222;
    p.write(ro, &v, sizeof(v));
    uint8_t text[32];
    check(p.read(code(other_answer), text, sizeof(text)) == sizeof(text) && memcmp(text, reinterpret_cast<void*>(code(other_answer)), sizeof(text)) == 0, "read code");
    check(p.write(code(answer), text, sizeof(text)) == sizeof(text), "write code");
    check(g_answer() == 41, "own code unchanged");

    uint8_t block[8192];
    const auto blank = ((reinterpret_cast<uintptr_t>(g_untouched) + 16383u) & ~uintptr_t{8191}) - 100u; // across two pages
    memset(block, 1, sizeof(block));
    check(p.read(blank, block, sizeof(block)) == sizeof(block) && block[0] == 0 && block[sizeof(block) - 1] == 0, "read untouched memory");
    memset(block, 5, sizeof(block));
    check(p.write(blank, block, sizeof(block)) == sizeof(block), "write untouched memory");
    memset(block, 1, sizeof(block));
    check(p.read(blank, block, sizeof(block)) == sizeof(block) && block[0] == 5 && block[sizeof(block) - 1] == 5, "read it back");
    check(*reinterpret_cast<uint8_t*>(blank + 100u) == 0, "own untouched memory unchanged");
    check(p.read(16, block, 4) == 0, "read unmapped memory");
    const auto shared = reinterpret_cast<uintptr_t>(g_shared);
    const uint32_t count = g_shared->count[0];
    check(p.read(shared + __builtin_offsetof(Shared, count), &v, sizeof(v)) == sizeof(v) && v == count, "read shared memory");
    check(p.write(shared + __builtin_offsetof(Shared, value), &v, sizeof(v)) == 0, "shared memory is not written");

    check(p.cont() == 0, "continue");
    check(moves(g_shared->count[0]), "continued process runs");
    g_shared->go = 1;
    if (expect(p, abi::kDebugExit, ev, "exit event")) check(ev.code == 42, "exit code in the event", ev.code);
    check(p.wait(ev, 20) == abi::kErrNoEnt, "wait after the exit");
    check(exit_code(pid) == 42, "changed code ran");
    check(exit_code(sibling) == 41, "code of the sibling unchanged");
}

// A process in a system call: what it waits for may come while it is stopped, and is not lost.
void blocked_process() {
    int data[2];
    if (!check(pipe(data) == 0, "pipe")) return;
    const pid_t pid = start([&] {
        char c = 0;
        g_shared->count[0] = 1;
        const ssize_t n = read(data[0], &c, 1);
        _exit(n == 1 ? c : 98);
    });
    dbg::Process p(g_ring, static_cast<uint32_t>(pid));
    abi::DebugInfo info{};
    usr::Vec<abi::DebugThread> threads;
    abi::DebugEvent ev{};
    soon([] { return g_shared->count[0] != 0; });
    sleep_ms(20);
    if (!attach(p, ev)) return;
    check(p.info(info, &threads) == 1 && threads[0].state == 'B', "blocked state", threads.empty() ? 0 : threads[0].state);
    p.cont();
    sleep_ms(20);
    // The wait ends in time, also after a receive with a lazy timeout.
    static abi::IpcMsg msg;
    abi::Sqe lazy = usr::make_sqe(abi::OpCode::kIpcRecv, abi::kIpcRecvAny, reinterpret_cast<uintptr_t>(&msg), sizeof(msg),
                                  abi::kIpcRecvTimeout | abi::kIpcRecvLazy, 1);
    lazy.aux[1] = 10;
    const pid_t busy = fork(); // the lazy timeout waits for a CPU with work
    if (busy == 0) for (volatile unsigned i = 0;;) i = i + 1;
    if (check(busy > 0, "fork of the busy process")) {
        check(usr::ring_call(g_ring, lazy) == abi::kErrAgain, "lazy receive");
        kill(busy, SIGKILL);
        check(exit_code(busy) >= 0, "end of the busy process");
    }
    unsigned longest = 0;
    for (int i = 0; i < 20; ++i) {
        const unsigned t0 = now_us();
        check(p.wait(ev, 15) == abi::kErrTimedOut, "still blocked");
        if (const unsigned us = now_us() - t0; us > longest) longest = us;
    }
    printf("[debugtest] waits of 15 ms took up to %u us\n", longest);
    check(longest >= 15000 && longest < 200000, "time of the waits", longest);
    check(p.stop() == 0 && expect(p, abi::kDebugStopped, ev, "stop again"), "stop");
    const char c = 55;
    check(write(data[1], &c, 1) == 1, "write");
    sleep_ms(30);
    check(waitpid(pid, nullptr, WNOHANG) == 0, "stopped reader stays");
    check(p.detach() == 0, "detach");
    check(exit_code(pid) == 55, "read result after the stop");
    close(data[0]);
    close(data[1]);
}

// Registers: any address of the program can be continued at, but no privilege gained.
// A process that waits in poll is stopped and goes on: for an event during the stop, for a later one and until its time.
void polling_process() {
    constexpr int kMs = 300;
    for (int round = 0; round < 3; ++round) {
        int data[2];
        if (!check(pipe(data) == 0, "pipe")) return;
        const pid_t pid = start([&] {
            pollfd p{data[0], POLLIN, 0};
            g_shared->count[0] = 1;
            const unsigned t0 = now_us();
            const int n = poll(&p, 1, round == 2 ? kMs : 10000);
            const unsigned ms = (now_us() - t0) / 1000u;
            char c = 0;
            if (round == 2) _exit(n == 0 && ms >= kMs ? 60 : 97);
            _exit(n == 1 && p.revents == POLLIN && ms < 8000 && read(data[0], &c, 1) == 1 ? c : 98);
        });
        dbg::Process p(g_ring, static_cast<uint32_t>(pid));
        abi::DebugInfo info{};
        usr::Vec<abi::DebugThread> threads;
        abi::DebugEvent ev{};
        soon([] { return g_shared->count[0] != 0; });
        sleep_ms(20);
        if (!attach(p, ev)) return;
        check(p.info(info, &threads) == 1 && threads[0].state == 'B', "state in poll", threads.empty() ? 0 : threads[0].state);
        for (int i = 0; i < 3; ++i) check(p.cont() == 0 && p.stop() == 0 && expect(p, abi::kDebugStopped, ev, "stop in poll"), "stop and go on", i);
        const char c = 60;
        if (round == 0) check(write(data[1], &c, 1) == 1, "write during the stop");
        sleep_ms(round == 2 ? 2 * kMs : 30);
        check(waitpid(pid, nullptr, WNOHANG) == 0, "stopped poller stays", round);
        check(round == 1 ? p.cont() == 0 : p.detach() == 0, "go on", round);
        sleep_ms(20);
        if (round == 1) check(p.wait(ev, 10) == abi::kErrTimedOut && write(data[1], &c, 1) == 1 && expect(p, abi::kDebugExit, ev, "exit after poll"), "write after the stop");
        const int st = exit_code(pid);
        check(st == 60, "poll after a stop", st);
        close(data[0]), close(data[1]);
    }
}

void registers() {
    const pid_t pid = start([] { busy(0); });
    dbg::Process p(g_ring, static_cast<uint32_t>(pid));
    abi::DebugEvent ev{};
    moves(g_shared->count[0]);
    if (!attach(p, ev)) return;
#if defined(__x86_64__) || defined(__i386__)
    constexpr uint64_t kOpen = 0xCD5;
#elif defined(__aarch64__) || defined(__arm__)
    constexpr uint64_t kOpen = 0xF0000000;
#elif defined(__sparc__) && defined(__arch64__)
    constexpr uint64_t kOpen = 0xFF00000000;
#elif defined(__sparc__)
    constexpr uint64_t kOpen = 0x00F00000; // psr: icc
#elif defined(__i860__)
    constexpr uint64_t kOpen = 0xFFFEE00D; // psr: CC, LCC, DS, DIM, KNF, SC, PS, PM; fsr: FZ, RM
#else
    constexpr uint64_t kOpen = 0;
#endif
    usr::Vec<abi::DebugReg> regs, after;
    p.regs(p.pid(), regs);
    for (uint32_t i = 0; i < regs.size(); ++i) {
        if (regs[i].role != abi::kDebugRegStatus || usr::str_eq(regs[i].name, "cr") || usr::str_eq(regs[i].name, "xer")) continue;
        (void)p.set_reg(p.pid(), i, static_cast<uintptr_t>(~regs[i].value));
        p.regs(p.pid(), after);
        check((((after[i].value ^ regs[i].value) & ~kOpen)) == 0, regs[i].name, static_cast<long>(after[i].value));
        (void)p.set_reg(p.pid(), i, regs[i].value);
    }
    const int32_t pc = dbg::find_reg(regs, abi::kDebugRegPc);
    check(p.set_reg(p.pid(), static_cast<uint32_t>(pc), 64) == abi::kErrInval, "pc outside of user space");
    check(p.set_reg(p.pid(), static_cast<uint32_t>(regs.size()), 0) == abi::kErrInval, "register index");
    check(p.enter(p.pid(), reinterpret_cast<uintptr_t>(landing)) == 0, "set pc");
    p.cont();
    if (expect(p, abi::kDebugExit, ev, "exit after the jump")) check(ev.code == 77 && g_shared->value == 77, "jump", ev.code);
    exit_code(pid);
}

#if defined(__sparc__)
constexpr bool kPageFaults = true; // the CPU reports the page of a fault
#else
constexpr bool kPageFaults = false;
#endif

void faults() {
    auto fault = [] {
        *reinterpret_cast<volatile uint32_t*>(uintptr_t{64}) = 1;
        _exit(97);
    };
    auto held = [&] {
        while (g_shared->go == 0) sleep_ms(1);
        fault();
    };
    for (int round = 0; round < 2; ++round) {
        const pid_t pid = start(held);
        dbg::Process p(g_ring, static_cast<uint32_t>(pid));
        abi::DebugEvent ev{};
        if (!attach(p, ev)) return;
        p.cont();
        g_shared->go = 1;
        if (!expect(p, abi::kDebugFault, ev, "fault event")) return;
        check(ev.addr == (kPageFaults ? 0 : 64) && ev.tid == ev.pid, "fault address", static_cast<long>(ev.addr));
        if (round == 0) {
            check(p.enter(p.pid(), reinterpret_cast<uintptr_t>(landing)) == 0 && p.cont() == 0, "continue elsewhere");
            if (expect(p, abi::kDebugExit, ev, "exit after the fault")) check(ev.code == 77, "exit code", ev.code);
            exit_code(pid);
        } else {
            check(p.detach() == 0, "detach");
            const int st = exit_code(pid);
            check(st != 97 && st > 0, "fault without debugger", st);
        }
    }
}

// The debugger ends without detaching, in the second round by a fault.
void debugger_ends() {
    for (int round = 0; round < 2; ++round) {
        const pid_t debugger = start([&] {
            const pid_t target = fork();
            if (target == 0) busy(0);
            g_shared->value = static_cast<uint32_t>(target);
            usr::ring_init(g_ring);
            dbg::Process p(g_ring, static_cast<uint32_t>(target));
            abi::DebugEvent ev{};
            if (!moves(g_shared->count[0]) || !attach(p, ev)) _exit(1);
            if (!stands(g_shared->count[0])) _exit(2);
            g_shared->signals = 1;
            sleep_ms(30);
            if (round == 1) *reinterpret_cast<volatile uint32_t*>(uintptr_t{64}) = 1;
            _exit(0);
        });
        check(soon([] { return g_shared->signals == 1; }), "second debugger attaches");
        dbg::Process p(g_ring, g_shared->value);
        const int32_t rc = p.attach();
        check(rc == abi::kErrPerm || rc == abi::kErrBusy, "process of another", rc);
        const int st = exit_code(debugger);
        check(round == 0 ? st == 0 : st > 2, "debugger", st);
        check(moves(g_shared->count[0]), "process runs after its debugger ended");
        g_shared->go = 1;
        check(soon([] { return stands(g_shared->count[0]); }), "it ends");
    }
}

void refused(bool super) {
    dbg::Process me(g_ring, static_cast<uint32_t>(getpid())), none(g_ring, 0x3FFFFFFF), init(g_ring, 0), service(g_ring, 5);
    check(me.attach() == abi::kErrInval, "attach to oneself");
    check(init.attach() == abi::kErrInval, "attach to init");
    check(none.attach() == abi::kErrNoEnt, "attach to nobody");
    abi::DebugEvent ev{};
    if (!super) check(service.attach() == abi::kErrPerm, "attach to a service");
    // A child cannot debug its parent, and no process its debugger.
    const pid_t pid = start([] {
        while (g_shared->go == 0) sleep_ms(1);
        usr::ring_init(g_ring);
        _exit(dbg::Process(g_ring, g_parent).attach() == abi::kErrPerm ? 1 : 2);
    });
    dbg::Process p(g_ring, static_cast<uint32_t>(pid));
    if (!attach(p, ev)) return;
    p.cont();
    g_shared->go = 1;
    if (expect(p, abi::kDebugExit, ev, "exit of the child")) check(ev.code == 1, "attach to the parent", ev.code);
    exit_code(pid);
    if (!super) return;

    char mod[] = "debugtest", args[48];
    const int len = snprintf(args, sizeof(args), "debugtest attach %u", g_parent);
    abi::Sqe sp = usr::make_sqe(abi::OpCode::kSpawn, abi::kCapSuper, reinterpret_cast<uintptr_t>(mod), sizeof(mod) - 1, abi::kSpawnStopped, 0);
    sp.aux[0] = reinterpret_cast<uintptr_t>(args);
    sp.aux[1] = static_cast<uint64_t>(len);
    const int32_t id = usr::ring_call(g_ring, sp);
    dbg::Process other(g_ring, static_cast<uint32_t>(id));
    if (!check(id > 0, "spawn", id) || !attach(other, ev)) return;
    other.cont();
    check(other.wait(ev, 30) == abi::kErrTimedOut, "stopped by the spawn flag");
    kill(id, abi::kSigCont);
    if (expect(other, abi::kDebugExit, ev, "exit of the other")) check(ev.code == 1, "attach to the debugger", ev.code);
    exit_code(id);

    // A request to a stopped service is answered after it continues.
    const pid_t client = start([] {
        while (g_shared->go == 0) sleep_ms(1);
        const int fd = open("/var/tmp/debugtest", O_CREAT | O_RDWR | O_TRUNC, 0644);
        g_shared->value = 1;
        const bool ok = fd >= 0 && write(fd, "held", 4) == 4 && close(fd) == 0 && unlink("/var/tmp/debugtest") == 0;
        _exit(ok ? 12 : 13);
    });
    abi::DebugInfo info{};
    uint32_t server = 0;
    for (uint32_t id = 1; id < 4000 && server == 0; ++id) {
        dbg::Process s(g_ring, id);
        if (s.attach() != 0) continue;
        s.info(info);
        if (usr::str_eq(info.name, "ext2-srv")) server = id;
        else s.detach();
    }
    dbg::Process s(g_ring, server);
    if (!check(server != 0, "find the service") || !expect(s, abi::kDebugStopped, ev, "stop the service")) return;
    g_shared->go = 1;
    sleep_ms(50);
    check(g_shared->value == 0, "client waits for the stopped service");
    check(s.detach() == 0 && exit_code(client) == 12, "client is answered");
}

void* count_thread(void* arg) {
    const auto i = reinterpret_cast<uintptr_t>(arg);
    while (g_shared->go == 0) g_shared->count[i] = g_shared->count[i] + 1;
    return nullptr;
}

void threads() {
    const pid_t pid = start([] {
        pthread_t t[3];
        for (uintptr_t i = 0; i < 3; ++i) pthread_create(&t[i], nullptr, count_thread, reinterpret_cast<void*>(i + 1u));
        count_thread(nullptr);
        for (pthread_t& th : t) pthread_join(th, nullptr);
        _exit(33);
    });
    auto all = [] { return g_shared->count[0] && g_shared->count[1] && g_shared->count[2] && g_shared->count[3]; };
    check(soon(all), "threads run");
    dbg::Process p(g_ring, static_cast<uint32_t>(pid));
    abi::DebugEvent ev{};
    if (!attach(p, ev)) return;
    uint32_t sum = 0;
    for (int i = 0; i < 4; ++i) sum += g_shared->count[i];
    sleep_ms(30);
    for (int i = 0; i < 4; ++i) sum -= g_shared->count[i];
    check(sum == 0, "all threads stand");
    abi::DebugInfo info{};
    usr::Vec<abi::DebugThread> list;
    usr::Vec<abi::DebugReg> regs;
    check(p.info(info, &list) == 4 && list.size() == 4, "thread list", static_cast<long>(list.size()));
    for (size_t i = 0; i < list.size(); ++i) check(p.regs(list[i].tid, regs) > 8, "thread registers");
    if (list.size() == 4) {
        uint32_t before[4], moved = 0;
        for (int i = 0; i < 4; ++i) before[i] = g_shared->count[i];
        check(p.cont_thread(list[1].tid) == 0, "continue a thread");
        check(soon([&] {
            moved = 0;
            for (int i = 0; i < 4; ++i) moved += g_shared->count[i] != before[i];
            return moved != 0;
        }) && moved == 1, "one thread runs", moved);
        check(p.regs(list[1].tid, regs) == abi::kErrBusy, "registers of a running thread");
    }
    check(p.stop() == 0 && expect(p, abi::kDebugStopped, ev, "stop the threads"), "stop");
    p.cont();
    check(moves(g_shared->count[0]) && moves(g_shared->count[2]), "all threads run");
    g_shared->go = 1;
    if (expect(p, abi::kDebugExit, ev, "exit with threads")) check(ev.code == 33, "exit code", ev.code);
    exit_code(pid);
}

void fork_and_exec() {
    const pid_t pid = start([] {
        while (g_shared->go == 0) sleep_ms(1);
        const pid_t child = fork();
        if (child == 0) {
            g_shared->count[1] = 1;
            _exit(static_cast<int>(g_private - 1111u));
        }
        const int st = exit_code(child);
        if (st != 5) _exit(st);
        char* const argv[] = {const_cast<char*>("hello"), nullptr};
        execv("/boot/hello", argv);
        _exit(96);
    });
    dbg::Process p(g_ring, static_cast<uint32_t>(pid)), any(g_ring, 0);
    abi::DebugEvent ev{};
    if (!attach(p, ev)) return;
    uint32_t v = 1116;
    p.write(reinterpret_cast<uintptr_t>(&g_private), &v, sizeof(v));
    p.cont();
    g_shared->go = 1;
    if (!expect(any, abi::kDebugFork, ev, "fork event")) return;
    check(ev.code == p.pid() && ev.pid != p.pid() && g_shared->count[1] == 0, "child before it runs", ev.code);
    dbg::Process child(g_ring, ev.pid);
    v = 0;
    check(child.read(reinterpret_cast<uintptr_t>(&g_private), &v, sizeof(v)) == sizeof(v) && v == 1116, "memory of the child", v);
    check(child.detach() == 0, "detach the child");
    if (!expect(p, abi::kDebugExec, ev, "exec event")) return;
    abi::DebugInfo info{};
    p.info(info);
    check(ev.pc >= info.code_lo && ev.pc < info.code_hi && !usr::str_eq(info.name, "debugtest"), "new program", static_cast<long>(ev.pc));
    p.cont();
    if (expect(p, abi::kDebugExit, ev, "exit of the new program")) check(ev.code == 0, "its exit code", ev.code);
    exit_code(pid);
}

void count_signal(uintptr_t) {
    g_shared->signals = g_shared->signals + 1;
    abi::IoRing ring;
    usr::ring_init(ring);
    usr::ring_push(ring, usr::make_sqe(abi::OpCode::kSigReturn, 0, 0, 0, 0, 0));
    abi::sys_ring_enter(&ring, 0);
    for (;;) {}
}

void signals() {
    const pid_t pid = start([] {
        usr::ring_call(g_ring, usr::make_sqe(abi::OpCode::kSigAction, abi::kSigUsr1, reinterpret_cast<uintptr_t>(count_signal), 0, 0, 0));
        g_shared->value = 1;
        busy(0);
    });
    soon([] { return g_shared->value == 1; });
    dbg::Process p(g_ring, static_cast<uint32_t>(pid));
    abi::DebugEvent ev{};
    if (!attach(p, ev)) return;
    kill(pid, abi::kSigUsr1);
    kill(pid, abi::kSigCont);
    check(stands(g_shared->count[0]) && g_shared->signals == 0, "signals wait");
    p.cont();
    check(soon([] { return g_shared->signals == 1; }) && moves(g_shared->count[0]), "signal after the stop");
    p.stop();
    if (!expect(p, abi::kDebugStopped, ev, "stop")) return;
    kill(pid, SIGKILL);
    expect(p, abi::kDebugExit, ev, "killed while stopped");
    const int st = exit_code(pid);
    check(st != 41 && st > 0, "status of the killed process", st);
}

// Counts the calls of a thread
[[gnu::noinline, gnu::aligned(64)]] uint32_t work(uint32_t i) {
    g_shared->count[i] = g_shared->count[i] + 1;
    return g_shared->count[i];
}
uint32_t (*volatile g_work)(uint32_t) = work;

void* work_thread(void* arg) {
    while (g_shared->go == 0) g_work(static_cast<uint32_t>(reinterpret_cast<uintptr_t>(arg)));
    return nullptr;
}
uintptr_t work_address() { return fn_code(work); }

void breakpoints() {
    const pid_t pid = start([] {
        work_thread(nullptr);
        _exit(21);
    });
    const pid_t sibling = fork();
    if (sibling == 0) {
        work_thread(reinterpret_cast<void*>(uintptr_t{1}));
        _exit(22);
    }
    dbg::Session s(g_ring, static_cast<uint32_t>(pid));
    abi::DebugEvent ev{};
    check(moves(g_shared->count[0]), "process works");
    if (!attach(s, ev)) return;
    uint8_t before[8], after[8];
    s.memory(work_address(), before, sizeof(before));
    check(s.set_break(work_address()) == 0 && s.set_break(work_address()) == abi::kErrExists, "set a breakpoint");
    check(s.set_break(64) == abi::kErrPerm, "breakpoint in unmapped memory");
    check(s.memory(work_address(), after, sizeof(after)) == sizeof(after) && memcmp(before, after, sizeof(after)) == 0, "breakpoint is hidden");
    check(s.read(work_address(), after, sizeof(after)) == sizeof(after) && memcmp(dbg::kBreak, after, sizeof(dbg::kBreak)) == 0, "breakpoint is there");
    uint32_t count = 0;
    for (uint32_t i = 0; i < 6; ++i) {
        const int32_t rc = s.resume();
        if (!check(rc == 0 && s.next(ev, 3000) == 0 && ev.kind == abi::kDebugBreak, "hit", rc ? rc : static_cast<long>(ev.kind))) return;
        check(ev.pc == work_address(), "address of the hit", static_cast<long>(ev.pc));
        if (i > 0) check(g_shared->count[0] == count + 1, "one call for a hit", static_cast<long>(g_shared->count[0] - count));
        count = g_shared->count[0];
    }
    check(moves(g_shared->count[1]), "sibling without breakpoints works");
    check(s.clear_break(work_address()) == 0 && s.clear_break(work_address()) == abi::kErrNoEnt, "clear the breakpoint");
    s.read(work_address(), after, sizeof(after));
    check(memcmp(before, after, sizeof(after)) == 0, "old instruction is back");
    check(s.resume() == 0 && moves(g_shared->count[0]), "no more hits");
    check(s.stop() == 0 && s.next(ev, 3000) == 0 && s.set_break(work_address()) == 0 && s.resume() == 0 && s.next(ev, 3000) == 0, "set it again");
    check(s.release() == 0 && moves(g_shared->count[0]), "runs on without its debugger");
    g_shared->go = 1;
    check(exit_code(pid) == 21 && exit_code(sibling) == 22, "both end");
}

#if defined(__arm__)
// All ways to load or compute pc, taken and not taken; every wrong turn is undefined. Returns 0.
extern "C" uint32_t arm_jumps();
extern "C" char arm_jumps_end[];
constexpr uint32_t kArmJumpSteps = 36; // instructions on the way
asm(R"(
    .text
    .arm
    .balign 4
    .globl arm_jumps, arm_jumps_end
arm_jumps:
    push {r4, r5, lr}
    adr r4, 1f
    mov pc, r4
    udf #0
1:  adr r4, 2f
    push {r3, r4}
    pop {r3, pc}
    udf #0
2:  adr r4, 3f
    str r4, [sp, #-4]!
    ldr pc, [sp], #4
    udf #0
3:  cmp r4, r4
    movne pc, r4
    popne {r3, pc}
    ldrne pc, [sp]
    adr r4, 4f
    moveq pc, r4
    udf #0
4:  mov r3, #1
    add pc, pc, r3, lsl #2
    udf #0
    udf #0
    adr r4, 5f
    push {r4, r5}
    sub r12, sp, #4
    ldmib r12, {pc}
    udf #0
5:  mov r3, #-2
    adr r4, 6f
    str r4, [sp, #4]
    add r12, sp, #12
    ldr pc, [r12, r3, lsl #2]
    udf #0
6:  adr r4, 7f
    str r4, [sp, #4]
    add r12, sp, #4
    ldmda r12, {r3, pc}
    udf #0
7:  add sp, sp, #8
    mov r0, #0
    subs r12, r0, #0
    adr r4, 8f - 1
    adc pc, r4, r0
    udf #0
8:  pop {r4, r5, pc}
arm_jumps_end:
)");
#endif

// Loop, branches, calls, an atomic sequence and system calls
[[gnu::noinline, gnu::aligned(64)]] uint32_t mixed(uint32_t n) {
    uint32_t sum = 0;
    for (uint32_t i = 1; i <= n; ++i) sum += (i & 1u) != 0 ? i * 3u : g_answer();
#if defined(__arm__)
    sum += arm_jumps();
#endif
    __atomic_fetch_add(const_cast<uint32_t*>(&g_shared->count[2]), sum, __ATOMIC_SEQ_CST);
#if defined(__riscv)
    uint32_t old = 0, failed = 0; // the compiler uses AMOs, which are single instructions
    asm volatile("1: lr.w %0, (%2)\n bltz %0, 2f\n add %0, %0, %3\n sc.w %1, %0, (%2)\n bnez %1, 1b\n2:"
                 : "=&r"(old), "=&r"(failed) : "r"(&g_shared->count[3]), "r"(sum) : "memory");
#else
    __atomic_fetch_add(const_cast<uint32_t*>(&g_shared->count[3]), sum, __ATOMIC_SEQ_CST);
#endif
    abi::Sqe yield = usr::make_sqe(abi::OpCode::kGetId, 0, 0, 0, 0, 0);
    return sum + (usr::ring_call(g_ring, yield) == getpid() ? 1000u : 0u);
}
#if defined(__x86_64__) || defined(__i386__)
constexpr bool kRepeats = true; // REP is stepped round by round
#else
constexpr bool kRepeats = false;
#endif
uint32_t (*volatile g_mixed)(uint32_t) = mixed;

void steps() {
    const pid_t pid = start([] {
        usr::ring_init(g_ring);
        while (g_shared->go == 0) sleep_ms(1);
        g_shared->value = g_mixed(7);
        _exit(static_cast<int>(g_answer()));
    });
    dbg::Session s(g_ring, static_cast<uint32_t>(pid));
    abi::DebugEvent ev{};
    if (!attach(s, ev)) return;
    check(s.set_break(fn_code(mixed)) == 0 && s.set_break(code(answer)) == 0 && s.resume() == 0, "start");
    g_shared->go = 1;
    if (!check(s.next(ev, 3000) == 0 && ev.kind == abi::kDebugBreak && ev.pc == fn_code(mixed), "hit", ev.kind)) return;
    abi::DebugInfo info{};
    s.info(info);
    check(s.cont_thread(s.pid() + 100000u, true) == abi::kErrNoEnt, "step nobody");
    const uint32_t want = (1 + 3 + 5 + 7) * 3u + 3 * 41u + 1000u, t0 = now_us();
    uint32_t n = 0, calls = 0;
    [[maybe_unused]] uint32_t jumps = 0;
    uint64_t pc = ev.pc;
    for (; n < 5000 && g_shared->value == 0; ++n) {
        const int32_t rc = s.step(s.pid(), ev);
        if (!check(rc == 0 && ev.kind == abi::kDebugStepped, "step", rc ? rc : static_cast<long>(ev.kind))) return;
        const bool in_code = (ev.pc >= info.code_lo && ev.pc < info.code_hi)
#if defined(__i386__)
            || (ev.pc >= 0xFF000000u && ev.pc < 0xFF001000u) // 32-bit x86 syscall vDSO page
#endif
            ;
        if (!check((ev.pc != pc || kRepeats) && in_code, "pc after a step", static_cast<long>(ev.pc - info.code_lo))) return;
        pc = ev.pc;
        calls += pc == code(answer);
#if defined(__arm__)
        jumps += pc >= reinterpret_cast<uintptr_t>(arm_jumps) && pc < reinterpret_cast<uintptr_t>(arm_jumps_end);
#endif
    }
#if defined(__arm__)
    check(jumps == kArmJumpSteps, "steps through every kind of jump", jumps);
#endif
    check(g_shared->value == want && g_shared->count[2] == want - 1000u && g_shared->count[3] == want - 1000u, "result of stepped code", static_cast<long>(g_shared->value));
    check(calls == 3 && n > 60, "steps into a function", calls);
    printf("[debugtest] %u steps, %u us each\n", n, n ? (now_us() - t0) / n : 0);
    check(s.resume() == 0 && s.next(ev, 3000) == 0 && ev.kind == abi::kDebugBreak && ev.pc == code(answer), "hit after steps", ev.kind);
    for (n = 0; n < 5000 && ev.kind != abi::kDebugExit; ++n) // up to and over the exit
        if (!check(s.step(s.pid(), ev, 100) == 0, "step to the end")) return;
    check(ev.kind == abi::kDebugExit && ev.code == 41 && s.break_count() == 0, "stepped to the exit", ev.code);
    exit_code(pid);
}

void breaks_in_threads() {
    const pid_t pid = start([] {
        pthread_t t[2];
        for (uintptr_t i = 0; i < 2; ++i) pthread_create(&t[i], nullptr, work_thread, reinterpret_cast<void*>(i + 1u));
        work_thread(nullptr);
        for (pthread_t& th : t) pthread_join(th, nullptr);
        _exit(33);
    });
    check(soon([] { return g_shared->count[0] && g_shared->count[1] && g_shared->count[2]; }), "threads work");
    dbg::Session s(g_ring, static_cast<uint32_t>(pid));
    abi::DebugEvent ev{};
    if (!attach(s, ev) || !check(s.set_break(work_address()) == 0, "set a breakpoint")) return;
    auto sum = [] { return g_shared->count[0] + g_shared->count[1] + g_shared->count[2]; };
    const uint32_t first = sum();
    uint32_t tids[3]{}, seen = 0;
    for (uint32_t i = 0; i < 60; ++i) {
        if (!check(s.resume() == 0 && s.next(ev, 3000) == 0 && ev.kind == abi::kDebugBreak && ev.pc == work_address(), "hit by a thread", ev.kind)) return;
        uint32_t k = 0;
        while (k < seen && tids[k] != ev.tid) ++k;
        if (k == seen && seen < 3) tids[seen++] = ev.tid;
        // One call for each hit so far; every thread can have been in one at the start, and be in one now.
        const uint32_t calls = sum() - first;
        check(calls <= i + 3 && calls + 3 >= i, "calls of all threads", static_cast<long>(calls) - static_cast<long>(i));
    }
    check(seen == 3, "all threads hit", seen);
    g_shared->go = 1;
    check(s.clear_break(work_address()) == 0 && s.resume() == 0, "continue without");
    if (check(s.next(ev, 3000) == 0 && ev.kind == abi::kDebugExit, "exit of the threads", ev.kind)) check(ev.code == 33, "exit code", ev.code);
    exit_code(pid);
}

void breaks_and_fork() {
    const pid_t pid = start([] {
        while (g_shared->go == 0) sleep_ms(1);
        const pid_t child = fork();
        if (child == 0) _exit(g_work(3) == 1 ? 6 : 7);
        const int st = exit_code(child);
        asm volatile(
#if defined(__x86_64__) || defined(__i386__)
            "int3"
#elif defined(__aarch64__)
            "brk #7"
#elif defined(__arm__)
            "bkpt #7"
#elif defined(__riscv)
            "ebreak"
#elif defined(__powerpc__)
            "trap"
#elif defined(__mips__)
            "break"
#elif defined(__ia64__)
            "break 0"
#elif defined(__alpha__)
            "call_pal 0x80"
#elif defined(__hppa__)
            "break 0, 0"
#elif defined(__m68k__)
            "trap #1"
#elif defined(__i860__)
            "trap %r0,%r0,%r1"
#else
            "ta 1"
#endif
        );
        _exit(st + static_cast<int>(g_work(4)));
    });
    dbg::Session s(g_ring, static_cast<uint32_t>(pid));
    abi::DebugEvent ev{};
    if (!attach(s, ev)) return;
    check(s.set_break(work_address()) == 0 && s.resume() == 0, "set a breakpoint");
    g_shared->go = 1;
    if (!check(s.next(ev, 3000) == 0 && ev.kind == abi::kDebugBreak && ev.pc != work_address(), "breakpoint of the program", ev.kind)) return;
    check(g_shared->count[3] == 1, "child without breakpoints", g_shared->count[3]);
    check(s.resume() == 0 && s.next(ev, 3000) == 0 && ev.kind == abi::kDebugBreak && ev.pc == work_address(), "continue after it", ev.kind);
    check(s.resume() == 0 && s.next(ev, 3000) == 0 && ev.kind == abi::kDebugExit && ev.code == 7, "exit", ev.code);
    exit_code(pid);
}

#if defined(__x86_64__)
#define SET_TRAP_FLAG "pushfq; orl $0x100, (%%rsp); popfq"
#else
#define SET_TRAP_FLAG "pushfl; orl $0x100, (%%esp); popfl"
#endif

// Without a debugger a breakpoint ends the program, as does a trap flag it sets itself.
void traps_alone() {
    pid_t pid = start([] {
        *reinterpret_cast<uint32_t volatile*>(g_shared) = 1;
        __builtin_trap();
    });
    int st = exit_code(pid);
    check(st > 99, "trap instruction", st);
#if defined(__sparc__) && defined(__arch64__)
    for (int kind = 0; kind < 3; ++kind) {
        pid = start([kind] {
            if (kind == 0) asm volatile("ta 127");
            if (kind == 1) asm volatile("sdivx %%g0, %%g0, %%g0" ::: "memory");
            if (kind == 2) asm volatile("taddcctv %0, 1, %%g0" :: "r"(1l) : "cc");
            _exit(1);
        });
        st = exit_code(pid);
        check(st > 99, "trap of the CPU", kind);
    }
#endif
#if defined(__x86_64__) || defined(__i386__)
    pid = start([] {
        asm volatile(SET_TRAP_FLAG ::: "memory", "cc");
        getpid();
        _exit(1);
    });
    st = exit_code(pid);
    check(st > 99, "trap flag", st);
#endif
}

// The command-line tool on a process that is not its child
// The debugger as a program. Its output goes to out, the result is its exit status.
int run_tool(const char* args, size_t len, int in, char* out, size_t cap) {
    int ends[2];
    if (!check(pipe(ends) == 0, "pipe", errno)) return -1;
    static constexpr char kMod[] = "dbg";
    abi::Sqe sp = usr::make_sqe(abi::OpCode::kSpawn, abi::kCapSuper, reinterpret_cast<uintptr_t>(kMod), sizeof(kMod) - 1, abi::kSpawnArgv, 0);
    sp.aux[0] = reinterpret_cast<uintptr_t>(args), sp.aux[1] = len;
    sp.aux[2] = abi::spawn_stdio(in, ends[1], ends[1]);
    const int32_t started = usr::ring_call(g_ring, sp);
    close(ends[1]);
    size_t n = 0;
    for (ssize_t got = 1; got > 0 && n + 1 < cap; n += got > 0 ? static_cast<size_t>(got) : 0u) got = read(ends[0], out + n, cap - 1 - n);
    out[n] = '\0';
    close(ends[0]);
    return started > 0 ? exit_code(started) : started;
}

void tool() {
    const pid_t pid = start([] {
        work_thread(nullptr);
        _exit(51);
    });
    check(moves(g_shared->count[0]), "process works");
    const auto at = static_cast<unsigned long long>(work_address());
    char args[256];
    size_t len = 0;
    auto add = [&](const char* format, auto value) {
        len += static_cast<size_t>(snprintf(args + len, sizeof(args) - len, format, value)) + 1u;
        if (len > sizeof(args)) len = sizeof(args);
    };
    add("%s", "dbg");
    static constexpr const char* kCommands[] = {"b 0x%llx", "c", "x 0x%llx 4", "s 3", "bt", "d 0x%llx", "d 0x%llx", "q"};
    for (const char* c : kCommands) add("%s", "-c"), add(c, at);
    add("%s", "-p"), add("%d", static_cast<int>(pid));
    static char out[4096];
    int st = run_tool(args, len, -1, out, sizeof(out));
    check(st == 1, "the second delete fails", st); // as the only command
    char want[64];
    auto has = [&](const char* format, unsigned long long value) {
        snprintf(want, sizeof(want), format, value);
        check(strstr(out, want) != nullptr, want);
    };
    has("breakpoint at 0x%llx", at);
    has(": breakpoint at 0x%llx\n", at);
    has(": step at 0x%llx", at >> 12); // the same page
    has("pc    0x%llx", at >> 12);
    has("0x%llx: does not exist", at);
    has("process %llu continues", static_cast<unsigned long long>(pid));

    // The same from a pipe, whose last line has no end
    int script[2];
    if (check(pipe(script) == 0, "pipe", errno)) {
        char text[96];
        const int size = snprintf(text, sizeof(text), "b 0x%llx\nc\n\nd 0x%llx\nx 0x%llx 4", at, at, at);
        check(write(script[1], text, static_cast<size_t>(size)) == size, "write of the commands");
        close(script[1]);
        len = 0;
        add("%s", "dbg"), add("%s", "-p"), add("%d", static_cast<int>(pid));
        st = run_tool(args, len, script[0], out, sizeof(out));
        close(script[0]);
        check(st == 0, "commands from a pipe", st);
        has(": breakpoint at 0x%llx\n", at);
        has(sizeof(uintptr_t) == 8 ? "0x%016llx  " : "0x%08llx  ", at);
        check(strstr(out, "(dbg)") == nullptr, "no prompt without a terminal");
    }
    if (g_bad != 0) printf("%s\n", out);
    check(moves(g_shared->count[0]), "process goes on");
    g_shared->go = 1;
    check(exit_code(pid) == 51, "exit");
}

} // namespace

// debugtest [super]: the argument tells that it has kCapSuper, and "attach" that it runs under another debugtest
extern "C" int main(int argc, char** argv) {
    const bool super = argc > 1 && strcmp(argv[1], "super") == 0;
    usr::ring_init(g_ring);
    usr::init_heap(&g_ring);
    g_parent = static_cast<uint32_t>(getpid());
    if (argc > 2 && strcmp(argv[1], "attach") == 0)
        return dbg::Process(g_ring, static_cast<uint32_t>(strtoul(argv[2], nullptr, 10))).attach() == abi::kErrInval ? 1 : 2;
    g_shared = static_cast<Shared*>(mmap(nullptr, sizeof(Shared), PROT_READ | PROT_WRITE, MAP_SHARED | MAP_ANONYMOUS, -1, 0));
    if (g_shared == MAP_FAILED) {
        printf("[debugtest] setup failed, errno=%d\n", errno);
        return 2;
    }
    refused(super);
    debugger_ends();
    if (super) {
        tool();
    } else {
        running_process();
        blocked_process();
        polling_process();
        registers();
        faults();
        threads();
        fork_and_exec();
        signals();
        breakpoints();
        steps();
        breaks_in_threads();
        breaks_and_fork();
        traps_alone();
    }
    printf("[debugtest] %s: checks=%d failed=%d\n", super ? "super" : "parent", g_checks, g_bad);
    return g_bad == 0 ? 0 : 1;
}
