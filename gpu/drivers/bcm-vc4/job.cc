// VideoCore IV job queue: binning and rendering side by side, binner memory, hang recovery
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/bcm-vc4/job.h"
#include "drivers/bcm-vc4/cl.h"

// Register use after Linux drivers/gpu/drm/vc4/vc4_gem.c and vc4_irq.c
namespace fb::vc4 {

namespace {

constexpr uint32_t kBin = 0, kRender = 1;

void run(Device& d, Queue& q, uint32_t t, uint32_t start, uint32_t end) {
    write_barrier();
    d.wr(reg::kL2CaCtl, reg::kL2Clear);
    // The other thread may be running: only a new binning list needs the caches of vertices, uniforms and code clean
    d.wr(reg::kSlCaCtl, t == kBin ? reg::kSlClearAll : reg::kSlClearTmu);
    d.wr(reg::ct_ca(t), start);
    d.wr(reg::ct_ea(t), end);
    const uint64_t now = d.now_us();
    q.thread[t] = {true, now, now, 0, 0};
}

bool may_bin(const Queue& q, uint32_t i) {
    if (!passed(q, q.jobs[i].bin_after)) return false;
    for (uint32_t k = 0; k < i; ++k)
        if (q.jobs[k].stage != Job::kDropped && q.jobs[k].bin_end && q.jobs[k].tile_mem == q.jobs[i].tile_mem) return false;
    return true;
}

void free_spills(Device& d, Queue& q) {
    uint32_t n = 0;
    for (uint32_t i = 0; i < q.spills.size(); ++i) {
        if (passed(q, q.spills[i].seq)) bin_free(d, q.spills[i].bo);
        else q.spills[n++] = q.spills[i];
    }
    q.spills.resize(n);
}

void finish_first(Device& d, Queue& q) {
    q.done_seq = q.jobs[0].seq;
    for (uint32_t i = 1; i < q.jobs.size(); ++i) q.jobs[i - 1] = q.jobs[i];
    q.jobs.resize(q.jobs.size() - 1);
    free_spills(d, q);
}

void start(Device& d, Queue& q) {
    while (q.jobs.size() && q.jobs[0].stage == Job::kDropped) finish_first(d, q);
    if (q.lost) return;
    if (q.jobs.size() && !q.thread[kRender].busy) {
        Job& j = q.jobs[0];
        if (j.stage == Job::kBinned || (j.stage == Job::kQueued && !j.bin_end)) {
            j.stage = Job::kRendering;
            run(d, q, kRender, j.render_start, j.render_end);
        }
    }
    for (uint32_t i = 0; i < q.jobs.size() && !q.thread[kBin].busy; ++i) {
        Job& j = q.jobs[i];
        if (j.stage != Job::kQueued || !j.bin_end) continue;
        if (!may_bin(q, i)) break;
        j.stage = Job::kBinning;
        run(d, q, kBin, j.bin_start, j.bin_end);
    }
}

// The binner took the block on offer: it is the running job's from now on, and a new one goes on offer
void feed(Device& d, Queue& q) {
    if (q.offered.valid()) {
        uint64_t seq = 0;
        for (uint32_t i = 0; i < q.jobs.size(); ++i)
            if (q.jobs[i].stage == Job::kBinning || q.jobs[i].stage == Job::kBinned || q.jobs[i].stage == Job::kRendering) seq = q.jobs[i].seq;
        retire_bin(d, q, q.offered, seq);
    }
    if (!bin_alloc(d, kSpillBytes, q.offered)) return; // again when a job has finished
    d.wr(reg::kBpoa, q.offered.gpu);
    d.wr(reg::kBpos, q.offered.bytes);
    d.wr(reg::kIntCtl, reg::kIntOutOfMem);
    d.wr(reg::kIntEna, reg::kIntOutOfMem);
    q.starved = false;
}

void drop(Job& j) {
    if (j.lost) *j.lost = true;
    j.stage = Job::kDropped;
}

void drop_all(Device& d, Queue& q) {
    for (uint32_t i = 0; i < q.jobs.size(); ++i) drop(q.jobs[i]);
    while (q.jobs.size()) finish_first(d, q);
    q.thread[0] = q.thread[1] = {};
}

// The packets at the current address of the stuck control list
void report_cl(Device& d, const Queue& q, uint32_t t) {
    const uint32_t ca = d.rd(reg::ct_ca(t));
    report(d, t == kBin ? "binning list at, end" : "rendering list at, end", ca, d.rd(reg::ct_ea(t)));
    report(d, "status, errors", d.rd(reg::ct_cs(t)), d.rd(reg::kErrStat));
    uint32_t avail = 0;
    const uint8_t* at = q.cl_cpu ? q.cl_cpu(q.cl_ctx, ca, &avail) : nullptr;
    for (uint32_t n = 0; at && n < 4 && avail; ++n) {
        const uint32_t len = cl::length(at[0]);
        if (!len || len > avail) break;
        char line[160];
        cl::dump_packet(at, line, sizeof(line));
        report(d, line);
        at += len, avail -= len;
    }
}

// The reset stops both threads: what rendered is lost, as is a binning that hangs, else it starts again
void recover(Device& d, Queue& q, uint32_t t, const char* why) {
    ++q.hangs;
    report(d, why);
    report_cl(d, q, t);
    for (uint32_t i = 0; i < q.jobs.size(); ++i) {
        Job& j = q.jobs[i];
        if (j.stage == Job::kRendering || (j.stage == Job::kBinning && t == kBin)) drop(j);
        else if (j.stage == Job::kBinning) j.stage = Job::kQueued;
    }
    q.thread[0] = q.thread[1] = {};
    if (!reset(d)) {
        report(d, "reset failed, device lost");
        q.lost = true;
        return drop_all(d, q);
    }
    q.starved = true;
    if (q.offered.valid()) bin_free(d, q.offered);
    start(d, q), feed(d, q);
}

bool hung(Device& d, Queue& q, uint32_t t, uint64_t now) {
    Thread& r = q.thread[t];
    if (!r.busy || now - r.checked_us < kHangCheckUs) return false;
    r.checked_us = now;
    const uint32_t ca = d.rd(reg::ct_ca(t)), ra = d.rd(reg::ct_ra0(t));
    const bool same = ca == r.seen_ca && ra == r.seen_ra;
    r.seen_ca = ca, r.seen_ra = ra;
    // a binner without memory goes on when the job that renders gives its own back
    if (t == kBin && q.starved && q.thread[kRender].busy) return false;
    return same;
}

} // namespace

void retire_bin(Device& d, Queue& q, Bo& bo, uint64_t seq) {
    if (passed(q, seq)) return bin_free(d, bo);
    if (!q.spills.push({bo, seq})) { // no room for the note: nothing uses it once the queue is empty
        (void)wait(d, q, seq, 2 * kJobLimitUs);
        return bin_free(d, bo);
    }
    bo = {};
}

uint64_t submit(Device& d, Queue& q, const Job& job) {
    if (q.lost || !d.ready) return 0;
    Job j = job;
    j.seq = q.next_seq, j.stage = Job::kQueued;
    if (j.bin_end && !q.offered.valid() && !q.starved) q.starved = true, feed(d, q);
    if (!q.jobs.push(j)) return 0;
    ++q.next_seq;
    progress(d, q);
    return j.seq;
}

void progress(Device& d, Queue& q) {
    if (q.lost) return;
    const uint32_t irq = d.rd(reg::kIntCtl) & reg::kIrqs;
    if (irq) d.wr(reg::kIntCtl, irq);
    if (irq & reg::kIntOutOfMem) {
        d.wr(reg::kIntDis, reg::kIntOutOfMem); // it stays pending until there is memory
        q.starved = true;
    }
    if (irq & reg::kIntFrameDone && q.thread[kRender].busy) {
        q.thread[kRender].busy = false;
        finish_first(d, q);
    }
    if (irq & reg::kIntFlushDone && q.thread[kBin].busy) {
        q.thread[kBin].busy = false;
        for (uint32_t i = 0; i < q.jobs.size(); ++i)
            if (q.jobs[i].stage == Job::kBinning) q.jobs[i].stage = Job::kBinned;
    }
    if (q.starved) feed(d, q);
    start(d, q);
    const uint64_t now = d.now_us();
    for (uint32_t t = 0; t < 2; ++t) {
        if (q.thread[t].busy && now - q.thread[t].started_us > kJobLimitUs) return recover(d, q, t, "job time limit, reset");
        if (hung(d, q, t, now)) return recover(d, q, t, "no progress, reset");
    }
}

void stop_all(Device& d, Queue& q) {
    q.lost = !reset(d);
    drop_all(d, q);
    q.starved = true;
    if (q.offered.valid()) bin_free(d, q.offered);
    if (!q.lost) feed(d, q);
}

bool wait(Device& d, Queue& q, uint64_t seq, uint64_t timeout_us) {
    const uint64_t t0 = d.now_us();
    uint64_t told = t0;
    for (;;) {
        progress(d, q);
        if (passed(q, seq)) return read_barrier(), !q.lost;
        const uint64_t now = d.now_us();
        if (q.lost || now - t0 >= timeout_us) return false;
        if (now - told >= 1000000u) still_working(d), told = now;
        const uint64_t left = (timeout_us - (now - t0)) / 1000u + 1u;
        pause(d, left > 100 ? 100 : static_cast<uint32_t>(left)); // hang checks run while the line is quiet
    }
}

} // namespace fb::vc4
