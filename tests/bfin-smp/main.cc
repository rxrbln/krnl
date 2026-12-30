// What the second core gives: the time for a call, a page's descriptor and work on each CPU, and for two programs at once.
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "libc/pthread.h"
#include "libc/signal.h"
#include "libc/stdio.h"
#include "libc/stdlib.h"
#include "libc/sys/mman.h"
#include "libc/sys/wait.h"
#include "libc/time.h"
#include "libc/unistd.h"
#include "common/ring_client.h"

namespace {

abi::IoRing g_ring;

uint32_t now_us() {
    timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return static_cast<uint32_t>(t.tv_sec) * 1000000u + static_cast<uint32_t>(t.tv_nsec) / 1000u;
}

int32_t affinity(uint32_t cpus) { return usr::ring_call(g_ring, usr::make_sqe(abi::OpCode::kSetAffinity, 0, 0, 0, cpus, 1)); }

// About a second in registers
uint32_t work() {
    uint32_t x = 1;
    for (uint32_t i = 0; i < 60000000u; ++i) x = x * 1664525u + 1013904223u;
    return x;
}

// Hardware loops of one to three instructions whose accesses all miss a descriptor (anomaly 05000257)
bool short_loops(uint32_t cpu) {
    constexpr uint32_t kPages = 64, kStep = 4096 + 4, kRounds = 300;
    (void)affinity(1u << cpu);
    auto* const m = static_cast<uint32_t*>(mmap(nullptr, (kPages + 1) * 4096, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS, -1, 0));
    uint32_t want = 0, bad = 0;
    for (uint32_t i = 0; i < kPages; ++i) want += m[i * kStep / 4u] = i * 7u + 1u;
    for (uint32_t n = 0; n < kRounds; ++n) {
        uint32_t *p = m, sum = 0, v = 0, count = 0;
        asm volatile("LSETUP (1f, 2f) LC0 = %3; 1: %1 = [%0 ++ %4]; 2: %2 = %2 + %1;" : "+a"(p), "=&d"(v), "+d"(sum) : "a"(kPages), "a"(kStep) : "LC0", "LT0", "LB0");
        bad += sum != want;
        p = m, sum = v = 0;
        asm volatile("LSETUP (1f, 2f) LC0 = %3; 1: %2 = %2 + %1; 2: %1 = [%0 ++ %4]; %2 = %2 + %1;" : "+a"(p), "+d"(v), "+d"(sum) : "a"(kPages), "a"(kStep) : "LC0", "LT0", "LB0");
        bad += sum != want;
        p = m, sum = 0;
        asm volatile("LSETUP (1f, 2f) LC1 = %4; 1: %1 = [%0 ++ %5]; %2 = %2 + %1; 2: %3 += 1;" : "+a"(p), "=&d"(v), "+d"(sum), "+d"(count) : "a"(kPages), "a"(kStep) : "LC1", "LT1", "LB1");
        bad += sum != want || count != kPages;
        p = m;
        asm volatile("LSETUP (1f, 1f) LC0 = %2; 1: %1 = [%0 ++ %3];" : "+a"(p), "=&d"(v) : "a"(kPages), "a"(kStep) : "LC0", "LT0", "LB0");
        bad += p != m + kPages * kStep / 4u || v != (kPages - 1u) * 7u + 1u;
    }
    printf("[bfin-smp] cpu %u: short loops, %u of %u wrong\n", static_cast<unsigned>(cpu), static_cast<unsigned>(bad), static_cast<unsigned>(kRounds * 4u));
    return bad == 0;
}

bool measure(uint32_t cpu) {
    constexpr uint32_t kCalls = 5000, kPages = 64, kPage = 4096;
    if (affinity(1u << cpu) != 0) return printf("[bfin-smp] cpu %u: not there\n", static_cast<unsigned>(cpu)), false;
    uint32_t t = now_us();
    for (uint32_t i = 0; i < kCalls; ++i) (void)affinity(0);
    const uint32_t call = (now_us() - t) / (kCalls / 1000u);
    auto* const pages = static_cast<volatile uint32_t*>(mmap(nullptr, kPages * kPage, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS, -1, 0));
    uint32_t sum = 0;
    t = now_us();
    for (uint32_t n = 0; n < 100u; ++n) for (uint32_t i = 0; i < kPages; ++i) sum += pages[i * (kPage / 4u + 8u) % (kPages * kPage / 4u)];
    const uint32_t miss = (now_us() - t) * 10u / kPages;
    t = now_us();
    sum += work();
    printf("[bfin-smp] cpu %u: call %u ns, descriptor %u ns, work %u ms%s\n", static_cast<unsigned>(cpu), static_cast<unsigned>(call),
           static_cast<unsigned>(miss), static_cast<unsigned>((now_us() - t) / 1000u), sum ? "" : ".");
    return short_loops(cpu);
}

pid_t start(const char* what) {
    char args[32];
    const int n = snprintf(args, sizeof(args), "bfin-smp%c%s", 0, what) + 1;
    abi::Sqe sp = usr::make_sqe(abi::OpCode::kSpawn, 0, reinterpret_cast<uintptr_t>("bfin-smp"), 8, static_cast<uint32_t>(abi::kSpawnArgv), 1);
    sp.aux[0] = reinterpret_cast<uintptr_t>(args), sp.aux[1] = static_cast<uint32_t>(n);
    return usr::ring_call(g_ring, sp);
}

// This process calls the kernel from core B all the time while one on core A sends its other thread signals: the kernel then looks into its pages
constexpr uint32_t kSignalTo = 1000u; // plus the process
volatile sig_atomic_t g_signals = 0;
uint32_t g_calls = 0, g_wrong = 0;
bool g_stop = false;

// A time before the last one, or long after it
bool odd(uint32_t& last, uint32_t us) {
    const bool wrong = last && us - last > 1000000u;
    last = us;
    return wrong;
}

bool signals() {
    (void)affinity(2u);
    signal(SIGUSR1, [](int) { g_signals = g_signals + 1; });
    char to[16];
    snprintf(to, sizeof(to), "%u", static_cast<unsigned>(kSignalTo + static_cast<uint32_t>(getpid())));
    pthread_t t;
    if (pthread_create(&t, nullptr, [](void*) -> void* {
            abi::IoRing ring;
            usr::ring_init(ring);
            for (uint32_t last = 0; !__atomic_load_n(&g_stop, __ATOMIC_RELAXED); __atomic_store_n(&g_calls, g_calls + 1u, __ATOMIC_RELAXED)) {
                abi::ClockTime now{};
                const auto clock = usr::make_sqe(abi::OpCode::kClock, 0, reinterpret_cast<uintptr_t>(&now), sizeof(now), 0, 1);
                g_wrong += usr::ring_call(ring, usr::make_sqe(abi::OpCode::kGetId, 0, 0, 0, 0, 1)) != getpid() || usr::ring_call(ring, clock) != 0;
                const uint32_t us = static_cast<uint32_t>(now.sec) * 1000000u + static_cast<uint32_t>(now.nsec) / 1000u;
                g_wrong += odd(last, us);
            }
            return nullptr;
        }, nullptr) != 0) return false;
    const pid_t from = start(to);
    uint32_t seen = 0, still = 0, wrong = 0, us = now_us();
    for (uint32_t i = 0, last = us; i < 40u && still < 20u; ++i) {
        for (const uint32_t t = us; us - t < 50000u; wrong += odd(last, us = now_us())) usleep(20000); // a signal ends it early
        const uint32_t calls = __atomic_load_n(&g_calls, __ATOMIC_RELAXED);
        still = calls == seen ? still + 1u : 0u;
        seen = calls;
    }
    if (!still) {
        __atomic_store_n(&g_stop, true, __ATOMIC_RELAXED);
        pthread_join(t, nullptr);
    }
    const bool good = !still && g_signals >= 40 && !g_wrong && !wrong;
    printf("[bfin-smp] signals %u, calls %u, %u and %u wrong%s: %s\n", static_cast<unsigned>(g_signals), static_cast<unsigned>(seen),
           static_cast<unsigned>(g_wrong), static_cast<unsigned>(wrong), still ? ", then none" : "", good ? "OK" : "FAILED");
    if (still) _exit(1);
    int status = 1;
    return waitpid(from, &status, 0) == from && status == 0 && good;
}

uint32_t together(const char* a, const char* b, int* failed = nullptr) {
    const uint32_t t = now_us();
    const pid_t first = start(a), second = b ? start(b) : 0;
    int status;
    waitpid(first, &status, 0);
    if (failed) *failed |= status;
    if (b) waitpid(second, &status, 0);
    return (now_us() - t) / 1000u;
}

} // namespace

extern "C" int main(int argc, char** argv) {
    usr::ring_init(g_ring);
    if (argc > 1) {
        const uint32_t what = strtoul(argv[1], nullptr, 0);
        if (what < 2) return measure(what) ? 0 : 1;
        if (what == 5) return signals() ? 0 : 1;
        if (what >= kSignalTo) {
            (void)affinity(1u);
            for (const uint32_t t0 = now_us(); now_us() - t0 < 1800000u; usleep(200))
                if (kill(static_cast<pid_t>(what - kSignalTo), SIGUSR1) != 0) return 1;
            return 0;
        }
        if (what < 4) (void)affinity(1u << (what - 2u));
        return work() == 0;
    }
    int failed = 0;
    (void)together("0", nullptr, &failed);
    (void)together("1", nullptr, &failed);
    (void)together("5", nullptr, &failed);
    const unsigned one = together("4", nullptr), two = together("4", "4"), same = together("2", "2"), apart = together("2", "3");
    printf("[bfin-smp] one program %u ms, two %u ms; two bound to one CPU %u ms, to two %u ms\n", one, two, same, apart);
    return failed != 0;
}
