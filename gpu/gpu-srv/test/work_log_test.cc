// Host test: who is told what after a GPU reset (WorkLog), which work of a driver it took (ResetLog), and when there is one (HangWatch)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "gpu-srv/work_log.h"
#include "drivers/intel-common/hang.h"

#include <cstdio>
#include <cstdlib>
#include <initializer_list>

namespace usr {
void* malloc(size_t n) { return std::malloc(n); }
void free(void* p) { std::free(p); }
} // namespace usr

namespace {

int g_checks = 0, g_failed = 0;

void check(bool ok, const char* what) {
    ++g_checks;
    if (!ok) ++g_failed, std::printf("FAIL %s\n", what);
}

// Two engines; a request is open until submit()
struct Gpu {
    fb::FbDev dev;
    fb::GpuWork e[2];
    gpusrv::WorkLog log;
    static inline Gpu* self = nullptr;

    explicit Gpu(uint32_t seqno = 0) {
        self = this;
        for (fb::GpuWork& w : e) w = {0, seqno + 1, seqno, seqno};
        dev.hw_work = [](fb::FbDev*, uint32_t n, fb::GpuWork& w) { return n < 2 && (w = self->e[n], true); };
        dev.gpu_reset = [](fb::FbDev* d, const fb::GpuReset& r) { self->log.reset(d, r); };
    }
    void add(uint32_t n) { ++e[n].count, e[n].last = e[n].next; }
    void submit(uint32_t n) { e[n].last = e[n].next++; }
    void work(gpusrv::Losses& c, uint32_t n, bool send = true) {
        log.enter(&dev, c);
        add(n);
        if (send) submit(n);
        log.leave(&dev);
    }
    void look(gpusrv::Losses& c) { log.enter(&dev, c), log.leave(&dev); } // a request without work
    void hang(uint32_t n, bool ok = true) {
        const uint32_t hung = e[n].done + 1, last = e[n].last;
        e[n].next = last + 1, e[n].done = last;
        dev.gpu_reset(&dev, {ok, true, n, hung, last});
    }
};

bool is(const gpusrv::Losses& c, uint32_t guilty, uint32_t innocent, uint32_t unknown) {
    return c.guilty == guilty && c.innocent == innocent && c.unknown == unknown;
}

void attribution(uint32_t seqno) {
    {
        Gpu g(seqno);
        gpusrv::Losses a, b, c;
        g.look(c), g.work(a, 0), g.work(b, 0), g.hang(0);
        check(is(a, 1, 0, 0), "the client of the hung request is guilty");
        check(is(b, 0, 1, 0), "the client behind it is innocent");
        check(is(c, 0, 0, 0) && !c.since(0), "a client without work has lost nothing");
        check(g.log.size() == 0, "no work is left after the reset");
        g.work(b, 0), g.hang(0);
        check(is(a, 1, 0, 0) && is(b, 1, 1, 0), "the next reset counts for the next client only");
    }
    {
        Gpu g(seqno);
        gpusrv::Losses a, b;
        g.work(a, 0, false), g.work(b, 0), g.hang(0);
        check(is(a, 0, 0, 1) && is(b, 0, 0, 1), "a shared request hangs: unknown for both");
    }
    {
        Gpu g(seqno);
        gpusrv::Losses a, b;
        g.work(a, 0), g.e[0].done = g.e[0].last;
        g.work(b, 0), g.hang(0);
        check(is(a, 0, 0, 0) && is(b, 1, 0, 0), "finished work is not lost");
    }
    {
        Gpu g(seqno);
        gpusrv::Losses a, b;
        g.work(a, 1), g.work(b, 0), g.hang(0);
        check(is(a, 0, 0, 0) && is(b, 1, 0, 0), "the other engine goes on");
    }
    {
        Gpu g(seqno);
        gpusrv::Losses a, b;
        g.work(b, 0);
        g.log.enter(&g.dev, a);
        g.add(0), g.submit(0), g.hang(0), g.add(0), g.submit(0);
        g.log.leave(&g.dev);
        check(is(b, 1, 0, 0) && is(a, 0, 1, 0), "a reset during a request counts what was added before");
        g.hang(0);
        check(is(a, 1, 1, 0) && is(b, 1, 0, 0), "and later what was added after it");
    }
    {
        Gpu g(seqno);
        gpusrv::Losses a, b;
        g.work(a, 0, false), g.work(b, 0);
        g.log.forget(a), g.hang(0);
        check(is(a, 0, 0, 0) && is(b, 0, 0, 1), "a client that is gone still shares the request");
    }
    {
        Gpu g(seqno);
        gpusrv::Losses a;
        for (int i = 0; i < 1000; ++i) g.work(a, 0);
        check(g.log.size() == 1, "consecutive work of one client takes one entry");
    }
}

void failures() {
    Gpu g;
    gpusrv::Losses a, b, idle, late;
    g.look(idle), g.work(a, 0), g.work(b, 0), g.hang(0, false);
    check(is(a, 1, 0, 0) && is(b, 0, 1, 0) && is(idle, 0, 1, 0), "a failed reset reaches every client");
    check(a.since(a.total()) && idle.since(idle.total()), "and everything after it is lost");
    g.look(late);
    check(late.down && late.total() == 0, "also for a client that comes later");

    Gpu h;
    h.dev.hw_work = nullptr;
    gpusrv::Losses c, d;
    h.look(c), h.look(d), h.dev.gpu_reset(&h.dev, {});
    check(is(c, 0, 0, 1) && is(d, 0, 0, 1), "a driver that cannot tell: unknown for all");
}

void refusal() {
    Gpu g;
    gpusrv::Losses a, b;
    for (uint32_t i = 0; i < gpusrv::kMaxGuilty; ++i) {
        check(!a.refused(), "not refused before the last reset");
        g.work(a, 0), g.work(b, 0), g.hang(0);
    }
    check(a.refused() && !b.refused(), "only the process that caused them is refused");
    gpusrv::Losses c, d;
    for (uint32_t i = 0; i < 3 * gpusrv::kMaxGuilty; ++i) g.work(c, 0, false), g.work(d, 0), g.hang(0);
    check(c.unknown == 3 * gpusrv::kMaxGuilty && !c.refused() && !d.refused(), "requests of several clients count for none");

    gpusrv::Offenders o;
    const auto all = [](uint32_t) { return true; };
    o.keep(7, 2, all), o.keep(9, 1, all), o.keep(7, 3, all), o.keep(5, 0, all);
    check(o.guilty(7) == 3 && o.guilty(9) == 1 && !o.guilty(5) && o.size() == 2, "the count outlives the open device");
    o.keep(11, 1, [](uint32_t pid) { return pid != 7; });
    check(!o.guilty(7) && o.guilty(9) == 1 && o.size() == 2, "but not the process");
}

void reset_log() {
    fb::intel::ResetLog l;
    check(!l.lost(0, 5), "no reset, nothing lost");
    l.add(10), l.add(20);
    check(!l.lost(0, 9) && l.lost(0, 10) && l.lost(0, 11), "the first reset took the requests from 10");
    check(!l.lost(1, 19) && l.lost(1, 20), "work begun after it is judged by the second");
    check(!l.lost(2, 30), "and work begun after both by none");
    fb::intel::ResetLog w;
    w.add(0xfffffffeu);
    check(!w.lost(0, 0xfffffffdu) && w.lost(0, 1), "numbers wrap");
}

// An engine whose registers move, or not, while the clock runs
struct Busy {
    struct {
        const uint64_t* t;
        uint64_t now_us() const { return *t; }
    } sys{&now};
    uint64_t now = 1;
    bool moves = true;
    uint32_t rd(uint32_t) const { return moves ? static_cast<uint32_t>(now) : 7; }

    // Time until the watch gives up the request behind fence, 0: never within a minute
    template <class Ask> uint64_t given_up(uint32_t step, Ask&& ask) {
        for (const uint64_t from = now; now < from + 60000000; now += step)
            if (ask()) return now - from;
        return 0;
    }
};

void hang_watch() {
    using namespace fb::intel;
    for (const bool polls : {false, true}) {
        const uint32_t step = polls ? 50000 : kHangLookUs;
        Busy b;
        HangWatch w;
        uint32_t fence = 5, want = 100;
        const auto ask = [&] { return polls ? w.poll(b, 0x2000, true, fence, want) : w.look(b, 0x2000, true, fence, want); };
        const auto near = [&](uint64_t t, uint64_t want) { return t >= want && t <= want + 4 * step; };
        check(near(b.given_up(step, ask), kRequestUs) && w.overtime(), "a request that makes progress without end");
        w.restart();
        check(near(b.given_up(step, ask), kRequestUs), "the next one has the same time");
        w.restart(), b.moves = false;
        check(near(b.given_up(step, ask), kHangUs) && !w.overtime(), "no progress: the short limit");
        w.restart(), b.moves = true;
        uint64_t last = b.now;
        check(!b.given_up(step, [&] { return b.now - last > 9000000 ? ++fence, last = b.now, ask() : ask(); }), "long requests one after the other");
        w.restart();
        check(!ask(), "a new request");
        b.now += 3600000000ull, ++fence;
        check(!ask() && near(b.given_up(step, ask), kRequestUs), "time without work does not count");
        w.restart(), want = fence;
        check(!ask(), "a request reached between two looks");
        b.now += 3600000000ull, ++want;
        check(!ask() && near(b.given_up(step, ask), kRequestUs), "nor does it after such a request");
    }
}

} // namespace

int main() {
    attribution(0);
    attribution(0xfffffffdu);
    failures();
    refusal();
    reset_log();
    hang_watch();
    std::printf("work_log_test: %d checks, %d failed\n", g_checks, g_failed);
    return g_failed != 0;
}
