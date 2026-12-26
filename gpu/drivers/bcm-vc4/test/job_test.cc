// Host test of the bcm-vc4 job queue, power and binner memory on a scripted register model
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/bcm-vc4/job.h"
#include "hal/bcm_mbox.h"

#include <cstdio>
#include <cstdlib>
#include <map>
#include <string>
#include <vector>

namespace usr {
void* malloc(size_t n) { return std::malloc(n); }
void free(void* p) { std::free(p); }
} // namespace usr

using namespace fb::vc4;

namespace {

int g_fail = 0, g_checks = 0;
#define CHECK(c) \
    do { \
        ++g_checks; \
        if (!(c)) ++g_fail, std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); \
    } while (0)

// Lists are numbers here: a binning list 0x1000 + n, its rendering list 0x2000 + n
struct Hw {
    uint32_t ident0 = 0x02443356u, ident1 = 0xc1012431u;
    uint32_t intctl = 0, intena = 0, ca[2] = {}, ra[2] = {};
    bool busy[2] = {};
    std::vector<std::string> log;
    uint64_t us = 0, step = 100;
    std::map<uint32_t, uint32_t> pages; // physical address, bytes
    std::vector<uint32_t> places;       // free places, all there is unless empty
    uint32_t next = 0x100000, allocs_left = ~0u;
    std::vector<std::string> fw;
    bool domains = true, fw_fails = false, moves = false;
    int early = 0, storms = 0, told = 0;

    void done(uint32_t t) { busy[t] = false, intctl |= t ? 1u : 2u; }
    void out_of_memory() { intctl |= 4; }
    // The line is up while an enabled interrupt is pending
    bool line() const { return intctl & intena; }
    std::string take() {
        std::string s;
        for (auto& l : log) s += l + " ";
        return log.clear(), s;
    }
} hw;

bool firmware(void*, uint32_t tag, uint32_t* v, uint32_t n) {
    char b[64];
    std::snprintf(b, sizeof b, "%x(%u,%u)", tag, v[0], tag == hal::bcm::kTagGetMaxClockRate || tag == hal::bcm::kTagGetDomainState ? 0 : v[1]);
    hw.fw.push_back(b);
    (void)n;
    if (hw.fw_fails) return false;
    if (tag == hal::bcm::kTagGetDomainState) {
        if (hw.domains) v[1] = 1;
        return hw.domains;
    }
    if (tag == hal::bcm::kTagGetMaxClockRate) v[1] = 300000000;
    return true;
}
std::string firmware_log() {
    std::string s;
    for (auto& l : hw.fw) s += l + " ";
    return hw.fw.clear(), s;
}

} // namespace

namespace fb::vc4 {
uint32_t Device::rd(uint32_t r) const {
    switch (r) {
    case reg::kIdent0: return hw.ident0;
    case reg::kIdent1: return hw.ident1;
    case reg::kIntCtl: return hw.intctl;
    case reg::ct_ca(0): return hw.ca[0];
    case reg::ct_ca(1): return hw.ca[1];
    case reg::ct_ra0(0): return hw.ra[0];
    case reg::ct_ra0(1): return hw.ra[1];
    default: return 0;
    }
}
void Device::wr(uint32_t r, uint32_t v) const {
    char b[64];
    switch (r) {
    case reg::kIntCtl: hw.intctl &= ~v; return;
    case reg::kIntEna: hw.intena |= v; return;
    case reg::kIntDis: hw.intena &= ~v; return;
    case reg::ct_ca(0): hw.ca[0] = v; return;
    case reg::ct_ca(1): hw.ca[1] = v; return;
    case reg::ct_ea(0): case reg::ct_ea(1): {
        const uint32_t t = r == reg::ct_ea(1);
        if (hw.busy[t]) ++hw.early;
        hw.busy[t] = true;
        std::snprintf(b, sizeof b, "%s%u", t ? "R" : "B", hw.ca[t] & 0xfff);
        hw.log.push_back(b);
        return;
    }
    case reg::kBpos:
        hw.log.push_back("M");
        return;
    default: return;
    }
}
uint64_t Device::now_us() const { return hw.us += hw.step; }
void write_barrier() {}
void read_barrier() {}
void pause(Device&, uint32_t ms) {
    if (hw.line()) ++hw.storms; // a pending line would not let the caller sleep
    hw.us += ms * 1000, hw.ca[0] += hw.moves;
}
void log_ident(const Device&) {}
void still_working(Device&) { ++hw.told; }
void report(const Device&, const char*, uint32_t, uint32_t) {}
void report(const Device&, const char*) {}
bool pages_alloc(Device& d, uint32_t bytes, uint32_t below, Bo& out) {
    if (!hw.allocs_left) return false;
    --hw.allocs_left;
    const uint32_t size = (bytes + 4095u) & ~4095u;
    uint32_t at = 0;
    if (hw.places.empty()) at = hw.next, hw.next += size;
    for (uint32_t p : hw.places)
        if (!at && p + size <= below && !hw.pages.count(p)) at = p;
    if (!at) return ++hw.allocs_left, false;
    hw.pages[at] = size;
    out = {reinterpret_cast<uint8_t*>(uintptr_t{0x10000}), at | d.alias, size, 1};
    return true;
}
void bo_free(Device& d, Bo& bo) {
    if (bo.shm) {
        CHECK(hw.pages.erase(bo.gpu & ~d.alias) == 1);
        hw.allocs_left += hw.allocs_left != ~0u;
    }
    bo = {};
}
} // namespace fb::vc4

namespace {

Device fresh() {
    hw = Hw{};
    Device d;
    d.alias = 0xc0000000u, d.firmware = firmware, d.ready = true;
    return d;
}
Job job(uint32_t n, uint32_t mem, uint64_t after = 0, bool* lost = nullptr) {
    Job j;
    j.bin_start = 0x1000 + n, j.bin_end = 0x1800 + n, j.render_start = 0x2000 + n, j.render_end = 0x2800 + n;
    j.tile_mem = mem, j.bin_after = after, j.lost = lost;
    return j;
}

void overlap() {
    Device d = fresh();
    Queue q;
    CHECK(submit(d, q, job(1, 0xa)) == 1);
    CHECK(submit(d, q, job(2, 0xb)) == 2);
    CHECK(submit(d, q, job(3, 0xa)) == 3);
    CHECK(submit(d, q, job(4, 0xb, 3)) == 4);
    CHECK(hw.take() == "M B1 ");
    hw.done(0), progress(d, q);
    CHECK(hw.take() == "R1 B2 "); // the second bins while the first renders
    hw.done(0), progress(d, q);
    CHECK(hw.take() == ""); // the third needs the tile memory of the first
    hw.done(1), progress(d, q);
    CHECK(passed(q, 1) && !passed(q, 2));
    CHECK(hw.take() == "R2 B3 ");
    hw.done(0), hw.done(1), progress(d, q);
    CHECK(hw.take() == "R3 "); // the fourth reads what the third writes
    hw.done(1), progress(d, q);
    CHECK(hw.take() == "B4 ");
    hw.done(0), progress(d, q), hw.done(1), progress(d, q);
    CHECK(passed(q, 4) && q.jobs.empty() && hw.take() == "R4 ");
    Job clear = job(5, 0);
    clear.bin_end = 0;
    CHECK(submit(d, q, clear) == 5 && hw.take() == "R5 ");
    hw.done(1);
    CHECK(wait(d, q, 5, 1000) && last_seq(q) == 5 && !hw.early && !q.hangs);
}

void memory() {
    Device d = fresh();
    hw_init(d);
    CHECK(hw.intena == (reg::kIntFrameDone | reg::kIntFlushDone));
    hw.out_of_memory();
    CHECK(!hw.line()); // pending from the start: no storm before there is a block
    Queue q;
    submit(d, q, job(1, 0xa)), submit(d, q, job(2, 0xb));
    CHECK(hw.intena & reg::kIntOutOfMem);
    hw.take();
    const size_t before = hw.pages.size();
    hw.out_of_memory(), progress(d, q);
    CHECK(hw.take() == "M " && hw.pages.size() == before + 1);
    hw.done(0), progress(d, q);
    CHECK(hw.pages.size() == before + 1); // its rendering reads the lists
    hw.done(1), progress(d, q);
    CHECK(hw.pages.size() == before);
    // nothing left: the line is quiet until a job gives memory back
    hw.take(), hw.out_of_memory(), progress(d, q);
    hw.allocs_left = 0;
    hw.out_of_memory(), progress(d, q);
    CHECK(!hw.line() && q.starved);
    const size_t held = q.spills.size();
    CHECK(held == 2);
    hw.done(0), progress(d, q), hw.done(1), progress(d, q);
    CHECK(q.spills.empty() && passed(q, 2));
    progress(d, q);
    CHECK(!q.starved && q.offered.valid());
    CHECK(d.bin_bos == 1 && hw.pages.size() == 1);
}

void hangs() {
    Device d = fresh();
    Queue q;
    bool lost[4] = {};
    submit(d, q, job(1, 0xa, 0, &lost[1])), hw.done(0), progress(d, q);
    submit(d, q, job(2, 0xb, 0, &lost[2])), submit(d, q, job(3, 0xa, 0, &lost[3]));
    hw.take(), firmware_log();
    // the rendering of the first makes no progress: the binning beside it runs again
    hw.busy[0] = hw.busy[1] = false;
    for (int i = 0; i < 30 && !q.hangs; ++i) hw.us += 100000, hw.ra[0] = uint32_t(i), progress(d, q);
    CHECK(q.hangs == 1 && lost[1] && !lost[2] && passed(q, 1) && !passed(q, 2) && d.resets == 1);
    CHECK(hw.take().find("B2") != std::string::npos);
    CHECK(firmware_log().find("38030(11,0)") != std::string::npos);
    hw.done(0), progress(d, q), hw.done(1), progress(d, q);
    CHECK(passed(q, 2) && !lost[2]);
    // a binning without end is stopped though it moves
    hw.busy[0] = hw.busy[1] = false;
    for (int i = 0; i < 300 && q.hangs == 1; ++i) hw.us += 100000, hw.ca[0] = uint32_t(i), progress(d, q);
    CHECK(q.hangs == 2 && lost[3] && passed(q, 3) && q.jobs.empty());
    // waits do not block past their time
    submit(d, q, job(4, 0xa));
    CHECK(!wait(d, q, 4, 20000) && !hw.told);
    hw.moves = true;
    CHECK(!wait(d, q, 4, 2500000));
    hw.moves = false;
    CHECK(hw.told == 1 || hw.told == 2); // about every second
    CHECK(!hw.storms);
    hw.busy[0] = hw.busy[1] = false;
    stop_all(d, q);
    CHECK(passed(q, 4) && !q.lost);
    hw.busy[0] = false;
    submit(d, q, job(5, 0xa));
    hw.ident0 = 0; // gone
    for (int i = 0; i < 30 && !q.lost; ++i) hw.us += 100000, progress(d, q);
    CHECK(q.lost && passed(q, 5) && !submit(d, q, job(6, 0xa)));
}

void power_and_ident() {
    Device d = fresh();
    CHECK(power(d, true));
    CHECK(firmware_log() == "30030(22,0) 38030(11,1) 38001(5,1) 30004(5,0) 38002(5,300000000) ");
    CHECK(power(d, false));
    CHECK(firmware_log() == "38001(5,0) 30030(22,0) 38030(11,0) ");
    hw.domains = false; // firmware without domains
    CHECK(power(d, true));
    CHECK(firmware_log() == "30030(22,0) 28001(10,1) 38001(5,1) 30004(5,0) 38002(5,300000000) ");
    hw.fw_fails = true;
    CHECK(!power(d, true));
    CHECK(read_ident(d) && d.id.rev == 1 && d.id.slices == 3 && d.id.qpus == 12 && d.id.tmus == 6 && d.id.vpm_bytes == 12288);
    for (uint32_t bad : {0u, ~0u, 0x04443356u, 0x02443357u}) {
        hw.ident0 = bad;
        CHECK(!read_ident(d));
    }
    hw.ident0 = 0x02443356u, hw.ident1 = 0; // RAM that echoes one word is no V3D
    CHECK(!read_ident(d));
}

void window() {
    Device d = fresh();
    Bo a, b, c;
    hw.places = {0x0fff0000u, 0x20000000u, 0x1fff0000u, 0x12000000u}; // across both borders of the second window, and inside
    CHECK(bin_alloc(d, 0x40000, a) && (a.gpu & ~d.alias) == 0x12000000u && d.bin_window == 1 && hw.pages.size() == 1);
    CHECK(!bin_alloc(d, 0x40000, b) && hw.pages.size() == 1); // the rest lies in others
    hw.places.push_back(0x13000000u);
    CHECK(bin_alloc(d, 0x40000, b) && (b.gpu & ~d.alias) == 0x13000000u);
    bin_free(d, a), bin_free(d, b);
    // without memory in use the window may move
    hw.places = {0x05000000u};
    CHECK(bin_alloc(d, 0x40000, c) && d.bin_window == 0);
    bin_free(d, c);
    hw.allocs_left = 0;
    CHECK(!bin_alloc(d, 0x1000, c) && !d.bin_bos && hw.pages.empty());
}

} // namespace

int main() {
    overlap(), memory(), hangs(), power_and_ident(), window();
    std::printf("%s: %d checks, %d failures\n", g_fail ? "FAIL" : "PASS", g_checks, g_fail);
    return g_fail != 0;
}
