// Intel queries: PS_DEPTH_COUNT snapshots around the counted draws, timestamps for elapsed time
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
//
// Primitives and pipeline statistics work the same way with the counters of the command streamer.
// Only draws with StatisticsEnable advance the counters. The driver's own rectangles and HiZ operations never have it.
// The first counted draw of an interval stores the begin value in its own batch and every counted draw stores
// the end value, which makes begin and end free of GPU work; the last draw's seqno completes the interval.

#include "render.h"
#include "core/mem.h"

namespace fb::INTEL_NS {

namespace {

namespace P = gpu::pipe;

constexpr uint64_t kSlotBytes = 16; // begin and end counter values

HwQuery* xq(P::Query* q) { return reinterpret_cast<HwQuery*>(q); }

} // namespace

// A slot may be reused while older batches still write it: the engine runs in order and its new values come last.
bool slot_alloc(Device& d, QuerySlot& s) {
    Render& r = *d.r3d;
    if (r.qfree.empty()) {
        Mem m = mem_alloc(d, kPage, true);
        if (!m) return false;
        if (!r.qfree.reserve(kPage / kSlotBytes)) return mem_free(d, m), false;
        for (uint64_t off = kPage; off; off -= kSlotBytes)
            (void)r.qfree.push({m.gtt + off - kSlotBytes, reinterpret_cast<volatile uint32_t*>(mem_cpu(d, m) + off - kSlotBytes)});
    }
    s = r.qfree.back();
    r.qfree.pop();
    s.weight = 1;
    return true;
}

uint32_t stat_register(uint32_t kind) {
    static constexpr uint32_t kRegs[abi::kPipeQueryStats] = {
        0x2310, 0x2318, 0x2320, 0x2328, 0x2330, 0x2338, 0x2340, 0x2348, // IA vertices, primitives, VS, GS, GS primitives, CL, CL primitives, PS
        0x2300, 0x2308, 0x2290};                                        // HS, DS, active channels of compute threads
    return kRegs[kind - kCountStats];
}

bool query_cut(Device& d, HwQuery& h) {
    if (!h.counted) return true;
    QuerySlot next;
    if (!h.pend.reserve(h.pend.size() + 2) || !slot_alloc(d, next)) return false;
    (void)h.pend.push(h.open);
    h.open = next, h.counted = false;
    return true;
}

namespace {

uint64_t slot_value(const volatile uint32_t* p) { return uint64_t{abi::le32_to_cpu(p[1])} << 32 | abi::le32_to_cpu(p[0]); }
uint64_t slot_end(const QuerySlot& s) { return slot_value(s.cpu + 2); }
uint64_t slot_count(const QuerySlot& s) { return (slot_end(s) - slot_value(s.cpu)) * s.weight; }

// Timestamps have 36 valid bits (TIMESTAMP_BITS in Mesa's iris_query.c)
constexpr uint64_t kTimeMask = (uint64_t{1} << 36) - 1;

uint64_t ticks_ns(uint64_t ticks, uint32_t hz) {
    if (!hz) return 0;
    const uint64_t s = ticks / hz;
    const uint64_t part = ticks % hz;
    return s * 1000000000u + (part * 1000000000u) / hz;
}

bool clock_init(Render& r, Device& d) { return r.clock_hz || (r.clock_hz = clock_hz(d)); }

// The 64-bit value with the low 36 bits of raw that is nearest to near
uint64_t extend(uint64_t raw, uint64_t near) {
    const uint64_t ahead = (raw - near) & kTimeMask;
    if (ahead <= kTimeMask / 2) return near + ahead;
    const uint64_t back = kTimeMask + 1 - ahead;
    return near >= back ? near - back : near + ahead;
}

// Current timestamp; the CPU clock tells how often the 36 bits wrapped since the last one, which takes an hour
uint64_t ticks_now(Device& d) {
    Render& r = *d.r3d;
    uint64_t raw = 0;
    if (!clock_read(d, raw)) return r.clock_ticks;
    const uint64_t us = d.sys.now_us();
    raw &= kTimeMask;
    const uint64_t dt = us - r.clock_cpu_us;
    const uint64_t s = dt / 1000000u;
    const uint64_t part = dt % 1000000u;
    const uint64_t passed = s * r.clock_hz + (part * r.clock_hz) / 1000000u;
    r.clock_ticks = r.clock_ticks ? extend(raw, r.clock_ticks + passed) : raw;
    r.clock_cpu_us = us;
    return r.clock_ticks;
}

uint64_t timestamp_hook(FbDev* self) {
    Device& d = dev(self);
    return d.r3d && clock_init(*d.r3d, d) ? ticks_ns(ticks_now(d), d.r3d->clock_hz) : 0;
}

bool store_time(Device& d, uint64_t addr) {
    Batch b;
    timestamp(d, b, addr);
    return render_submit(d, b);
}

// Later resets may take what the query waits for
void mark_resets(const Device& d, HwQuery& h) {
    if (d.rcs) h.since = d.rcs->reset_log.count();
    if (d.bcs) h.blt_since = d.bcs->reset_log.count();
}

P::Query* create_hook(FbDev* self, abi::PipeQueryType type, uint32_t stream) {
    const bool stamp = type == abi::PipeQueryType::kTimestamp, timer = stamp || type == abi::PipeQueryType::kTimeElapsed;
    Device& d = dev(self);
    const bool fence = type == abi::PipeQueryType::kFence;
    const CountKind kind = type == abi::PipeQueryType::kSamplesPassed     ? kCountSamples
                           : type == abi::PipeQueryType::kPrimsGenerated ? kCountGenerated
                           : type == abi::PipeQueryType::kPrimsWritten   ? kCountWritten
                           : type >= abi::PipeQueryType::kIaVertices && d.r3d && hw_caps(d).statistics
                               ? static_cast<CountKind>(stat_kind(type))
                               : kNoCount;
    if (!d.r3d || (!timer && !fence && kind == kNoCount)) return nullptr;
    if (stream && (stream >= hw_caps(d).vertex_streams || (kind != kCountGenerated && kind != kCountWritten))) return nullptr;
    if (timer && !clock_init(*d.r3d, d)) return nullptr;
    HwQuery* h = gpu::make<HwQuery>();
    if (h) mark_resets(d, *h);
    if (h) h->timer = timer, h->fence = fence, h->stamp = stamp, h->kind = static_cast<uint8_t>(kind + stream);
    return reinterpret_cast<P::Query*>(h);
}

void destroy_hook(FbDev* self, P::Query* q) {
    HwQuery* h = xq(q);
    if (!h) return;
    Render* r = dev(self).r3d;
    for (const QuerySlot& s : h->pend) (void)r->qfree.push(s);
    if (h->active && !h->fence) (void)r->qfree.push(h->open);
    if (h->kind < kNoCount && r->query[h->kind] == h) r->query[h->kind] = nullptr;
    gpu::destroy(h);
}

bool begin_hook(FbDev* self, P::Query* q) {
    Device& d = dev(self);
    HwQuery* h = xq(q);
    if (h->fence) return !h->active && (mark_resets(d, *h), h->active = true);
    if (h->active || (!h->timer && d.r3d->query[h->kind]) || !h->pend.reserve(h->pend.size() + 1) || !slot_alloc(d, h->open)) return false;
    if (h->timer && !h->stamp && !store_time(d, h->open.gtt)) return (void)d.r3d->qfree.push(h->open), false;
    h->active = true, h->counted = h->timer;
    if (!h->timer) d.r3d->query[h->kind] = h;
    return true;
}

bool end_hook(FbDev* self, P::Query* q) {
    Render& r = *dev(self).r3d;
    HwQuery* h = xq(q);
    if (!h->active) return false;
    if (h->fence) {
        Device& d = dev(self);
        h->active = false;
        if (!d.rcs || !draws_submit(d)) return false;
        h->end_seqno = request_seqno(*d.rcs), h->blt_seqno = d.bcs ? request_seqno(*d.bcs) : 0;
        return true;
    }
    if (h->timer) {
        if (h->stamp) h->expected = ticks_now(dev(self));
        h->counted = store_time(dev(self), h->open.gtt + 8);
    }
    if (h->counted) (void)h->pend.push(h->open); // reserved at begin
    else (void)r.qfree.push(h->open);
    h->active = false;
    if (!h->timer) r.query[h->kind] = nullptr;
    if (dev(self).rcs) h->end_seqno = request_seqno(*dev(self).rcs);
    return true;
}

// Asks an engine about work that began after `since` resets; with wait it blocks, else a locked up one is found by asking again
QueryState reached(Engine& e, uint32_t since, uint32_t seqno, bool wait) {
    if (wait) (void)(seqno_passed(e, seqno) || engine_wait(e, seqno));
    else if (!engine_poll(e, seqno)) return QueryState::kPending;
    return e.reset_log.lost(since, seqno) || !seqno_passed(e, seqno) ? QueryState::kLost : QueryState::kReady;
}

QueryState result_hook(FbDev* self, P::Query* q, bool wait, uint64_t& value) {
    Device& d = dev(self);
    HwQuery* h = xq(q);
    QueryState state = reached(*d.rcs, h->since, h->end_seqno, wait);
    if (state == QueryState::kReady && h->fence && d.bcs) state = reached(*d.bcs, h->blt_since, h->blt_seqno, wait);
    if (state != QueryState::kReady) return state;
    for (size_t i = 0; i < h->pend.size();) {
        const QuerySlot s = h->pend[i];
        if (h->stamp) h->total = ticks_ns(extend(slot_end(s) & kTimeMask, h->expected), d.r3d->clock_hz);
        else if (h->timer) h->total += ticks_ns(slot_count(s) & kTimeMask, d.r3d->clock_hz);
        else h->total += slot_count(s) >> (h->kind == stat_kind(abi::PipeQueryType::kFsInvocations) ? hw_caps(d).ps_count_shift : 0);
        (void)d.r3d->qfree.push(s);
        h->pend[i] = h->pend.back();
        h->pend.pop();
    }
    value = h->total;
    return QueryState::kReady;
}

} // namespace

void query_hook(Device& d) {
    FbDev& b = fbdev(d);
    b.pipe_query_create = create_hook;
    b.pipe_query_destroy = destroy_hook;
    b.pipe_query_begin = begin_hook;
    b.pipe_query_end = end_hook;
    b.pipe_query_result = result_hook;
    b.pipe_timestamp = timestamp_hook;
}

} // namespace fb::INTEL_NS
