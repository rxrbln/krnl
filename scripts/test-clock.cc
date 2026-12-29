// Host test of the x86 system clock: rate, corrections, counters out of step, the way back to the HPET
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <thread>
#include <vector>

#include "../hal/common/x86_clock.h"

namespace {

int g_failed = 0;

#define CHECK(x) ((x) ? (void)0 : (void)(++g_failed, printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #x)))

constexpr uint64_t kHpetHz = 14318180;

// Time goes on with each access, in cycles of a CPU whose counter is right.
struct Model {
    mutable uint64_t time = 5'000'000'000;
    double hz = 3'493'000'000.0;
    int64_t skew = 0;                 // of the CPU that reads
    mutable uint32_t noise = 1;
    mutable uint32_t interrupted = 0; // readings of the reference that take long
    uint64_t start = 0x1'2345'6789;   // of the reference
    uint64_t cycles() const { return (time += 30) + static_cast<uint64_t>(skew); }
    uint64_t reference() const {
        const uint32_t before = (noise = noise * 1103515245u + 12345u) >> 20; // the access takes 4096 cycles, read somewhere in it
        time += before;
        if (interrupted) --interrupted, time += 5'000'000;
        const uint64_t v = truth();
        time += 4096u - before;
        return v;
    }
    uint64_t truth() const { return start + static_cast<uint64_t>(static_cast<double>(time) * static_cast<double>(kHpetHz) / hz); }
    void pass(double s) { time += static_cast<uint64_t>(s * hz); }
    static void relax() {}
};

using Clock = hal::x86::CycleClock<Model>;

int64_t access_ticks(const Model& m) { return static_cast<int64_t>(4096.0 * static_cast<double>(kHpetHz) / m.hz) + 3; }
int64_t off(const Clock& c, const Model& m) { return static_cast<int64_t>(c.now() - m.truth()); }
template <class C> bool source_is(const C& c, const char* s) { return !strncmp(c.source(), s, strlen(s)); }

uint64_t g_checked = 0;

void boot(Clock& c, Model& m) {
    g_checked = 0;
    c.begin();
    m.pass(0.010);
    c.start(kHpetHz);
}

void test_rate() {
    for (double hz : {150e6, 999e6, 2.0e9, 3.493e9, 5.7e9, 9.1e9}) {
        Model m;
        m.hz = hz;
        Clock c(m);
        CHECK(llabs(off(c, m)) < access_ticks(m)); // the reference before start()
        boot(c, m);
        CHECK(source_is(c, "tsc"));
        uint64_t last = c.now();
        for (int i = 0; i < 20000; ++i) {
            m.pass(i % 7 ? 0.0101 : 1.3);
            c.check(g_checked);
            const uint64_t t = c.now();
            CHECK(t > last);
            last = t;
        }
        // One tick each of 20000 corrections at most, over an hour.
        CHECK(source_is(c, "tsc") && llabs(off(c, m)) < static_cast<int64_t>(kHpetHz / 100));
    }
}

void test_unusable() {
    Model m;
    m.hz = 10e6; // slower than the reference
    Clock c(m);
    boot(c, m);
    CHECK(!source_is(c, "tsc") && llabs(off(c, m)) < access_ticks(m));
}

// Steps of time over a change of the source, in ticks: forward only and small.
void test_drift(int64_t skew) {
    Model m;
    Clock c(m);
    boot(c, m);
    for (int i = 0; i < 100; ++i) m.pass(1.1), c.check(g_checked);
    const uint64_t before = c.now(), from = m.truth();
    m.skew = skew;
    for (int i = 0; i < 4 && source_is(c, "tsc"); ++i) m.pass(0.55), c.check(g_checked); // noticed within two seconds
    const uint64_t expected = before + (m.truth() - from);
    CHECK(source_is(c, "hpet"));
    const int64_t step = static_cast<int64_t>(c.now() - expected);
    CHECK(step >= 0 && step < static_cast<int64_t>(kHpetHz / 1000));
    m.skew = 0;
    uint64_t last = c.now();
    for (int i = 0; i < 1000; ++i) {
        m.pass(0.01);
        c.check(g_checked);
        const uint64_t t = c.now();
        CHECK(t > last && t - last < kHpetHz / 50);
        last = t;
    }
}

void test_interrupted_reading() {
    Model m;
    Clock c(m);
    boot(c, m);
    m.pass(1.1);
    m.interrupted = 5;
    c.check(g_checked);
    CHECK(source_is(c, "tsc") && llabs(off(c, m)) < static_cast<int64_t>(kHpetHz / 1000));
    m.pass(1.0); // at the rate from before
    CHECK(source_is(c, "tsc") && llabs(off(c, m)) < static_cast<int64_t>(kHpetHz / 5000));
}

// The rate is least exact in the first second, when the other CPUs start: giving up the counters then must not go back.
void test_early_change() {
    for (uint32_t seed = 1; seed < 200; ++seed) {
        Model m;
        m.noise = seed * 7919u;
        Clock c(m);
        boot(c, m);
        m.pass(0.005 * seed);
        c.expect_cpu();
        const uint64_t before = c.now();
        c.compare(true); // nobody answers for a second
        CHECK(source_is(c, "hpet"));
        const int64_t step = static_cast<int64_t>(c.now() - before) - static_cast<int64_t>(kHpetHz);
        CHECK(step >= 0 && step < static_cast<int64_t>(kHpetHz / 500));
    }
}

uint64_t ns() { return static_cast<uint64_t>(std::chrono::steady_clock::now().time_since_epoch().count()); }

thread_local int64_t t_skew = 0;

struct Real {
    static uint64_t cycles() { return ns() * 3 + static_cast<uint64_t>(t_skew); }
    static uint64_t reference() { return ns() * 3 / 200 + 77; }
    static void relax() { std::this_thread::yield(); }
};
using RealClock = hal::x86::CycleClock<Real>;
constexpr uint64_t kRealHz = 15'000'000;

void test_compare(int64_t skew, bool in_step) {
    Real hw;
    RealClock c(hw);
    c.begin();
    c.start(kRealHz);
    const uint64_t before = c.now();
    c.expect_cpu();
    uint64_t offset = 0;
    std::thread ap([&] { t_skew = skew; offset = c.compare(false); });
    c.compare(true);
    ap.join();
    CHECK(in_step ? offset == 0 : llabs(static_cast<int64_t>(offset + skew)) < 300'000);
    if (!in_step) {
        // The first AP forced HPET fallback. A later AP can have a different skew.
        c.expect_cpu();
        std::thread next([&] { t_skew = -skew; offset = c.compare(false); });
        c.compare(true);
        next.join();
        CHECK(llabs(static_cast<int64_t>(offset - skew)) < 300'000);
    }
    if (!source_is(c, in_step ? "tsc" : "hpet")) ++g_failed, printf("FAIL compare skew=%lld: %s\n", static_cast<long long>(skew), c.source());
    const uint64_t after = c.now();
    CHECK(after >= before && after - before < 3 * kRealHz);
    CHECK(llabs(static_cast<int64_t>(after - hw.reference())) < static_cast<int64_t>(kRealHz / 100));
}

// The other CPU never comes: no endless wait, and no trust.
void test_missing_cpu() {
    Real hw;
    RealClock c(hw);
    c.begin();
    c.start(kRealHz);
    c.expect_cpu();
    c.compare(true);
    CHECK(source_is(c, "hpet"));
}

// No thread may see a time before one that another has seen, also while corrections and the change of source happen.
void test_threads() {
    Real hw;
    RealClock c(hw);
    c.begin();
    c.start(kRealHz);
    std::atomic<uint64_t> latest{0};
    std::atomic<uint32_t> back{0};
    std::atomic<bool> stop{false};
    std::vector<std::thread> threads;
    for (int i = 0; i < 6; ++i) threads.emplace_back([&] {
            uint64_t checked = 0;
        while (!stop) {
            uint64_t seen = latest.load();
            const uint64_t t = c.now();
            if (t < seen) ++back;
            while (seen < t && !latest.compare_exchange_weak(seen, t)) {}
            c.check(checked);
        }
    });
    std::this_thread::sleep_for(std::chrono::milliseconds(4500));
    CHECK(source_is(c, "tsc"));
    std::thread off_cpu([&] {
        t_skew = -1'000'000'000;
        for (uint64_t checked = 0; checked == 0;) c.check(checked);
    });
    off_cpu.join();
    CHECK(source_is(c, "hpet"));
    std::this_thread::sleep_for(std::chrono::milliseconds(300));
    stop = true;
    for (auto& t : threads) t.join();
    if (back) printf("%u readings went back\n", back.load());
    CHECK(back == 0);
}

// Which CPUs may use their counter on 32-bit x86, two of them running
struct CpuModel {
    uint32_t signature, power; // leaf 1 EAX, leaf 8000_0007 EDX
    static hal::x86::CpuidRegs cpuid(void* ctx, uint32_t leaf, uint32_t) {
        const CpuModel& m = *static_cast<const CpuModel*>(ctx);
        hal::x86::CpuidRegs r{};
        if (leaf == 0) r.a = 10u, r.b = 0x756E6547u, r.d = 0x49656E69u, r.c = 0x6C65746Eu; // GenuineIntel
        else if (leaf == 1) r.a = m.signature, r.d = 1u << 4 | 1u << 26;
        else if (leaf == 0x80000000u) r.a = 0x80000008u;
        else if (leaf == 0x80000007u) r.d = m.power;
        return r;
    }
};

bool selected(CpuModel m, const char* cmdline, uint32_t cpus = 2) {
    hal::HpetState hpet{};
    hpet.active = true;
    const hal::PmTimerState pm{};
    hal::x86::TscAndRef hw{hpet, pm};
    hal::x86::TscRefClock clock{hw};
    hal::x86::CpuidSource src{};
    src.cpuid = CpuModel::cpuid, src.ctx = &m;
    const bool use = hal::x86::use_cycles_ref(clock, hw, src, cmdline, cpus);
    CHECK(source_is(clock, use || !strcmp(cmdline, "notsc") ? "hpet" : "hpet, cycle counter not invariant"));
    return use;
}

void test_selection() {
    CHECK(!selected({0x00695, 0}, "", 1)); // Banias and Dothan change TSC rate with SpeedStep
    CHECK(!selected({0x006D8, 0}, "", 1));
    CHECK(selected({0x00695, 0}, "tsc", 1));
    CHECK(selected({0x00683, 0}, "", 1));  // Pentium III
    CHECK(selected({0x106C2, 0}, ""));       // Atom Z530
    CHECK(!selected({0x106C2, 0}, "notsc"));
    CHECK(selected({0x006FB, 0}, ""));       // Core 2
    CHECK(selected({0x00F41, 0}, ""));       // Pentium 4 Prescott
    CHECK(!selected({0x00F29, 0}, ""));      // Pentium 4 Northwood
    CHECK(!selected({0x006D8, 0}, ""));      // Pentium M
    CHECK(selected({0x006D8, 0}, "tsc"));
    CHECK(selected({0x006D8, 0x100}, ""));
}

} // namespace

int main() {
    test_selection();
    test_rate();
    test_unusable();
    for (int64_t skew : {50'000'000LL, -50'000'000LL, 3'493'000'000LL * 3600, -3'493'000'000LL * 100, -3'000'000'000LL}) test_drift(skew);
    test_interrupted_reading();
    test_early_change();
    test_compare(0, true);
    for (int64_t skew : {3'000'000LL, -3'000'000LL, 30'000'000'000LL, -30'000'000'000LL}) test_compare(skew, false);
    test_missing_cpu();
    test_threads();
    printf("%s\n", g_failed ? "FAILED" : "ok: clock");
    return g_failed != 0;
}
