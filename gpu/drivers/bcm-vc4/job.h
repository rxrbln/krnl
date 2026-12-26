// VideoCore IV job queue: binning and rendering side by side, binner memory, hang recovery
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "core/vec.h"
#include "drivers/bcm-vc4/device.h"

namespace fb::vc4 {

// A binning list (optional) and the rendering list that draws what it binned
struct Job {
    uint32_t bin_start = 0, bin_end = 0; // bin_end 0: nothing to bin
    uint32_t render_start = 0, render_end = 0;
    uint32_t tile_mem = 0;    // address of its tile lists: a job behind it with the same waits with its binning
    uint64_t bin_after = 0;   // job that writes what the binning reads
    bool* lost = nullptr;     // set when a reset dropped the job, if given
    uint64_t seq = 0;
    enum Stage : uint8_t { kQueued, kBinning, kBinned, kRendering, kDropped } stage = kQueued;
};

struct Thread { // of the control list executor: 0 bins, 1 renders
    bool busy = false;
    uint64_t started_us = 0, checked_us = 0;
    uint32_t seen_ca = 0, seen_ra = 0;
};

// In-order queue; seq numbers pass in submission order. While one job renders, the next one may bin.
struct Queue {
    gpu::Vec<Job> jobs; // unfinished
    uint64_t next_seq = 1, done_seq = 0; // 64 bits: they never wrap
    Thread thread[2];
    // Memory for tile lists beyond a job's own: one block is always on offer, those taken belong to a job
    struct Spill {
        Bo bo;
        uint64_t seq;
    };
    Bo offered;
    gpu::Vec<Spill> spills;
    bool starved = false; // the binner waits for a block
    uint32_t hangs = 0;
    bool lost = false; // the last reset failed
    // CPU view of control list memory for hang reports, optional
    const uint8_t* (*cl_cpu)(void* ctx, uint32_t gpu, uint32_t* avail) = nullptr;
    void* cl_ctx = nullptr;
};

constexpr uint32_t kSpillBytes = 256u * 1024u;
constexpr uint32_t kHangCheckUs = 500000;  // no progress in this time: hung
constexpr uint32_t kJobLimitUs = 10000000; // progress without end is stopped, too

// 0 when the queue cannot take it
uint64_t submit(Device& d, Queue& q, const Job& job);
// Advances the queue on finished work, missing binner memory and hangs; never blocks
void progress(Device& d, Queue& q);
// Waits until seq passed, at most timeout_us; false on timeout or a lost device
bool wait(Device& d, Queue& q, uint64_t seq, uint64_t timeout_us);
// Reset; all queued jobs count as done
void stop_all(Device& d, Queue& q);
// Binner memory that goes back once job seq passed
void retire_bin(Device& d, Queue& q, Bo& bo, uint64_t seq);
inline bool passed(const Queue& q, uint64_t seq) { return q.done_seq >= seq; }
// The last job queued, 0 for none
inline uint64_t last_seq(const Queue& q) { return q.next_seq - 1; }

} // namespace fb::vc4
