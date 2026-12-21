// Host test: the limit for unfinished GPU work of a client (Pace), and how the server holds a client back and goes on
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "mock_kernel.h"
#include "soft_card.h"
#include "gpu-srv/pace.h"
#include <atomic>

using abi::GpuCmdOp;
using gpusrv::Pace;
using gpusrv::WorkKind;

namespace {

int g_checks, g_failed;
void check(bool ok, const char* what) {
    ++g_checks;
    if (!ok) ++g_failed, printf("FAIL %s\n", what);
}

constexpr uint64_t kUs = 1000, kMs = 1000 * kUs;

// --- Pace alone: a GPU that runs commands in order, in simulated time ---

struct Sim {
    static inline Sim* self = nullptr;
    fb::FbDev dev;
    Pace pace;
    uint64_t now = kMs, end = 0, idle = 0; // end: when the GPU finishes what is queued
    uint64_t last = 0;                     // end of the newest command
    std::vector<uint64_t> done;            // per token
    uint64_t longest = 0;                  // most unfinished work

    Sim() {
        self = this;
        dev.hw_fence = [](fb::FbDev*) { return self->done.push_back(self->last), uint64_t{self->done.size()}; };
        dev.hw_fence_passed = [](fb::FbDev*, uint64_t t) { return self->done[t - 1] <= self->now; };
    }
    bool submit(Pace::Client& c, uint64_t cost, WorkKind kind = WorkKind::kDraw) { // one command stream with one command
        if (!pace.next(&dev, c, kind, [&] { return now; })) return false;
        if (end < now) idle += now - end, end = now;
        end += cost, last = end;
        longest = std::max(longest, end - now);
        return true;
    }
    // Submits each `gap` ns until `until`, looks again after 1 ms while held like the server
    void run(Pace::Client& c, uint64_t cost, uint64_t gap, uint64_t until, WorkKind kind = WorkKind::kDraw) {
        while (now < until) now += submit(c, cost, kind) ? gap : kMs;
    }
};

void client_limit() {
    Sim s;
    Pace::Client c;
    // Model a known draw cost without depending on the estimator warmup.
    auto& draw = c.kind[static_cast<size_t>(WorkKind::kDraw)];
    draw.start = 0, draw.count = 1, draw.time = 12 * kMs;
    c.fresh.all = c.fresh.n[static_cast<size_t>(WorkKind::kDraw)] = 1;
    check(s.pace.ready(c), "normal allowance");
    s.pace.client_limit(12 * kMs);
    check(!s.pace.ready(c), "hold at ceiling");
    s.pace.client_limit(0);
    check(s.pace.ready(c), "restore normal allowance");
    s.pace.client_limit(2 * Pace::kLimit);
    draw.time = Pace::kLimit;
    check(!s.pace.ready(c), "never exceed fair share");
}

void one_client() {
    for (uint64_t cost : {13 * kMs, 2 * kMs, 200 * kUs, 5 * kUs, 100 * kMs}) {
        Sim s;
        Pace::Client c;
        s.end = s.now;
        s.run(c, cost, 2 * kUs, s.now + 2000 * kMs);
        const bool one = cost >= Pace::kLimit;
        printf("commands of %llu us: up to %llu us queued, GPU idle for %llu us of 2 s\n", (unsigned long long)(cost / kUs),
               (unsigned long long)(s.longest / kUs), (unsigned long long)(s.idle / kUs));
        check(s.longest <= Pace::kLimit + cost + kMs && s.idle <= (one ? 30 : 10) * kMs, "one client");
    }
}

void change() { // cheap commands, then costly ones
    for (WorkKind kind : {WorkKind::kCopy, WorkKind::kDraw}) {
        Sim s;
        Pace::Client c;
        s.run(c, 20 * kUs, 10 * kUs, 1000 * kMs);
        s.longest = 0;
        s.run(c, 13 * kMs, 20 * kUs, 1100 * kMs, kind);
        printf("after 20 us to 13 ms a command, %s kind: up to %llu ms queued\n", kind == WorkKind::kDraw ? "the same" : "another",
               (unsigned long long)(s.longest / kMs));
        check(kind == WorkKind::kDraw || s.longest < 70 * kMs, "costly commands of another kind");
        s.run(c, 13 * kMs, 20 * kUs, s.end + 100 * kMs, kind); // of the same kind: what was let in has to run once
        s.longest = 0;
        s.run(c, 13 * kMs, 20 * kUs, s.now + 2000 * kMs, kind);
        check(s.longest < 60 * kMs, "after that the limit holds");
    }
}

// A GPU that hangs while a client is held: no driver has to notice it in hw_fence_passed
void hang() {
    static unsigned waits;
    static bool gives_up;
    for (bool gone : {false, true}) {
        Sim s;
        Pace::Client c, other;
        waits = 0, gives_up = false;
        s.dev.hw_wait_idle = [](fb::FbDev* d) { ++waits, Sim::self->now += 2000 * kMs, d->hw_lost = gives_up; };
        s.run(c, 1000 * kMs, 2 * kUs, 20'000 * kMs); // slow, but each fence passes in time
        check(!waits, "slow work is no stall");
        const uint64_t since = s.now;
        s.run(c, ~0ull / 4, 2 * kUs, since + 1500 * kMs);
        if (gone) s.pace.forget(c);
        Pace::Client& held = gone ? other : c;
        while (!waits && s.now < since + 30'000 * kMs) s.now += s.submit(held, 20 * kUs) ? 2 * kUs : kMs;
        check(waits == 1 && s.now - since < 10'000 * kMs, "the driver has to look at a stall");
        s.run(held, 20 * kUs, 2 * kUs, s.now + 2500 * kMs); // kStall from the begin of the wait of 2 s
        check(waits == 1, "not all the time");
        gives_up = true;
        while (Pace::works(&s.dev) && s.now < since + 60'000 * kMs) s.now += s.submit(held, 20 * kUs) ? 2 * kUs : kMs;
        check(s.dev.hw_lost && waits == 2, "a lost GPU ends the wait");
    }
}

void two_clients() {
    Sim s;
    Pace::Client heavy, light;
    unsigned held = 0, frames = 0;
    s.longest = 0;
    while (s.now < 4000 * kMs) { // the light one: 100 commands of 20 us in a frame, waits for each
        for (int i = 0; i < 100;) {
            while (s.submit(heavy, 13 * kMs)) s.now += 20 * kUs;
            if (s.submit(light, 20 * kUs)) ++i, s.now += 5 * kUs;
            else ++held, s.now += kMs;
        }
        while (s.now < s.end && light.queued.all) s.now += kMs, s.pace.poll(&s.dev, s.now);
        ++frames;
    }
    check(s.longest < 80 * kMs && frames > 40, "a light and a heavy client");
    printf("light client next to a heavy one: %u frames in 4 s, held %u times, up to %llu ms queued\n", frames, held, (unsigned long long)(s.longest / kMs));
    s.pace.forget(heavy);
    s.now = s.end;
    s.pace.poll(&s.dev, s.now);
    check(!light.queued.all && s.pace.ready(light), "a client is gone");
}

// --- the server ---

constexpr size_t kVram = 16u << 20;
std::vector<uint32_t> g_vram(kVram / 4);
fb::FbDev g_card;
std::atomic<uint64_t> g_token, g_done;

struct Client {
    uint32_t pid, shm;
    mock::Request req;
    explicit Client(uint32_t p) : pid(p), shm(100 + p) { mock::g_kernel.shm[shm].resize(1u << 20); }
    uint8_t* mem() { return mock::g_kernel.shm[shm].data(); }
    void fills(uint32_t n, uint32_t rgb) { // a stream of n fills, not waited for
        std::vector<uint32_t> cmd;
        for (uint32_t i = 0; i < n; ++i)
            for (uint32_t w : {static_cast<uint32_t>(GpuCmdOp::kFillRect) | 7u << 16, 0u, pid, 0u, 1u, 1u, rgb + i}) cmd.push_back(w);
        abi::DrmReq r{};
        r.op = static_cast<uint32_t>(abi::DrmOp::kCsSubmit), r.cs_bytes = static_cast<uint32_t>(cmd.size() * 4);
        memcpy(mem(), &r, sizeof(r)), memcpy(mem() + sizeof(r), cmd.data(), cmd.size() * 4);
        mock::g_kernel.post(req, pid, abi::OpCode::kWrite, shm, static_cast<uint32_t>(sizeof(r) + cmd.size() * 4));
    }
    int32_t wait() { return mock::g_kernel.wait(req); }
    uint32_t pixel() const { return g_vram[pid] & 0xffffff; }
};

bool answered(const mock::Request& r) {
    std::lock_guard<std::mutex> l(mock::g_kernel.m);
    return r.done;
}
bool stays(const mock::Request& r) { return std::this_thread::sleep_for(std::chrono::milliseconds(30)), !answered(r); }

void server() {
    Client a(10), b(11); // without a clock a client starts with one command and gets one more for each that finished
    a.fills(6, 0x200);
    check(stays(a.req) && a.pixel() == 0x200, "the second command waits for the GPU");
    b.fills(1, 0x300);
    check(b.wait() > 0 && b.pixel() == 0x300, "another client goes on meanwhile");
    mock::Request late;
    mock::g_kernel.post(late, a.pid, abi::OpCode::kRead, a.shm, sizeof(abi::DrmResp));
    check(stays(late), "a later request of the held file keeps its order");
    g_done = 2;
    check(stays(a.req) && a.pixel() > 0x200 && a.pixel() < 0x205, "the GPU finished some: some more");
    while (!answered(a.req)) g_done = g_token.load(), std::this_thread::yield();
    check(a.wait() > 0 && a.pixel() == 0x205 && mock::g_kernel.wait(late) >= 0, "the GPU finished all: so does the stream, then the later request");

    g_done = g_token.load();
    a.fills(200, 0x400);
    check(stays(a.req), "held again");
    mock::g_kernel.post(late, a.pid, abi::OpCode::kRead, a.shm, sizeof(abi::DrmResp));
    mock::Request close;
    mock::g_kernel.post(close, a.pid, abi::OpCode::kClose, 0, 0);
    check(mock::g_kernel.wait(close) == 0 && a.wait() < 0 && mock::g_kernel.wait(late) < 0, "closed while held: all its requests are answered");

    g_done = g_token.load();
    b.fills(200, 0x500);
    check(stays(b.req), "held");
    g_card.hw_lost = true;
    check(b.wait() < 0, "a lost ring ends the wait");
    g_card.hw_lost = false;
}

} // namespace

fb::FbDev* fb::probe_fb(abi::IoRing&) {
    fb::FbDev& d = g_card;
    d.name = "mock", d.pixels = g_vram.data(), d.hw_present = true;
    d.width = 320, d.height = 200, d.pitch = 1280, d.bpp = 32, d.fb_bytes = 1280 * 200, d.vram_bytes = kVram;
    d.hw_wait_idle = [](fb::FbDev*) { g_done = g_token.load(); };
    d.hw_rest = [](fb::FbDev*) { return true; };
    d.hw_fill_rect = [](fb::FbDev*, uint32_t off, uint32_t pitch, uint32_t x, uint32_t y, uint32_t w, uint32_t h, uint32_t rgb) {
        for (uint32_t i = 0; i < w * h; ++i) g_vram[off / 4 + (y + i / w) * pitch + x + i % w] = rgb;
        return true;
    };
    d.hw_fence = [](fb::FbDev*) -> uint64_t { return ++g_token; };
    d.hw_fence_passed = [](fb::FbDev*, uint64_t t) { return t <= g_done; };
    return &d;
}

int main() {
    client_limit();
    one_client();
    change();
    two_clients();
    hang();
    std::thread(server_main, 0).detach();
    server();
    printf("pace_test: %d checks, %d failed\n", g_checks, g_failed);
    fflush(stdout);
    _Exit(g_failed != 0);
}
