// VideoCore IV queries: fences. The tile buffer has no counter of samples
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "core/mem.h"
#include "drivers/bcm-vc4/pipe.h"

namespace fb::vc4 {

namespace P = gpu::pipe;

namespace {

struct FenceObj {
    uint64_t seq = 0;
    uint32_t hangs = 0; // Queue::hangs when it was set
    bool open = false;
};
FenceObj& obj(P::Query* q) { return *reinterpret_cast<FenceObj*>(q); }

P::Query* create(FbDev*, abi::PipeQueryType type, uint32_t stream) {
    if (stream || type != abi::PipeQueryType::kFence) return nullptr;
    return reinterpret_cast<P::Query*>(gpu::make<FenceObj>());
}

void destroy(FbDev*, P::Query* q) {
    if (q) gpu::destroy(&obj(q));
}

bool begin(FbDev*, P::Query* q) {
    FenceObj& o = obj(q);
    if (o.open) return false;
    o.open = true;
    return true;
}

bool end(FbDev*, P::Query* q) {
    FenceObj& o = obj(q);
    if (!o.open) return false;
    o.open = false, o.hangs = g_pipe.queue.hangs;
    if (!batch_flush()) return false;
    o.seq = last_seq(g_pipe.queue);
    return true;
}

QueryState result(FbDev*, P::Query* q, bool block, uint64_t& value) {
    const FenceObj& o = obj(q);
    progress(*g_pipe.dev, g_pipe.queue);
    if (!passed(g_pipe.queue, o.seq)) {
        if (!block) return QueryState::kPending;
        if (!wait(*g_pipe.dev, g_pipe.queue, o.seq, kIdleUs)) return QueryState::kLost;
    }
    if (g_pipe.queue.hangs != o.hangs) return QueryState::kLost;
    return value = 1, QueryState::kReady;
}

} // namespace

void attach_queries(FbDev& fb) {
    fb.pipe_query_create = create, fb.pipe_query_destroy = destroy, fb.pipe_query_begin = begin;
    fb.pipe_query_end = end, fb.pipe_query_result = result;
}

} // namespace fb::vc4
