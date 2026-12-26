// Intel Gen6 to Gen7.5 ring buffer engines: start, commands, fences and recovery
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "gen6.h"
#include "regs.h"

namespace fb::gen6 {

namespace {

constexpr uint32_t kRingBytes = 128 * 1024;
constexpr uint32_t kGap = 128;            // between tail and head
constexpr uint32_t kMaxCommand = kRingBytes / 8, kMaxUnfenced = kRingBytes / 4;
using intel::kHangLookUs;
constexpr uint32_t kFenceRepeats = 32;    // Gen7 may announce a flush before its write landed (GEN7_XCS_WA)
constexpr uint32_t kFenceDwords = 3 + kFenceRepeats * 3 + 4 + 2;
constexpr uint32_t kInvalidateDwords = 3 * kPipeControlDwords;

uint32_t rd(const Engine& e, uint32_t r) { return e.d->rd(e.base + r); }
void wr(const Engine& e, uint32_t r, uint32_t v) { e.d->wr(e.base + r, v); }

void dump(const Engine& e) {
    Device& d = *e.d;
    d.log(e.name, ~0ull, e.watch.overtime() ? ": request takes too long" : ": locked up");
    d.log("  head ", rd(e, reg::kRingHead), " tail ", rd(e, reg::kRingTail));
    d.log("  ctl ", rd(e, reg::kRingCtl), " acthd ", rd(e, reg::kActhd));
    d.log("  ipehr ", rd(e, reg::kIpehr), " ipeir ", rd(e, reg::kIpeir));
    d.log("  instdone ", rd(e, reg::kInstdone), " eir ", rd(e, reg::kEir));
    d.log("  fence ", seqno_done(e), " of ", e.seqno);
    d.log("  request ran ms ", e.watch.ran_us() / 1000, " without progress ", e.watch.still_us() / 1000);
    d.log("  looks ", e.watch.looks(), " sleeps ", d.irq.sleeps);
}

// xcs_resume(): an empty, disabled ring first, then the status page, then the ring.
bool ring_start(Engine& e) {
    Device& d = *e.d;
    wr(e, reg::kRingHead, rd(e, reg::kRingTail));
    (void)rd(e, reg::kRingHead);
    wr(e, reg::kRingCtl, 0);
    (void)rd(e, reg::kRingCtl);
    wr(e, reg::kRingHead, 0);
    wr(e, reg::kRingTail, 0);
    if (!d.wait(e.base + reg::kRingHead, reg::kHeadAddr, 0, 1000)) return d.fail("ring: does not stop");

    d.wr(e.hws_pga, static_cast<uint32_t>(e.hws.gtt));
    (void)d.rd(e.hws_pga);
    wr(e, reg::kHwstam, ~0u);
    wr(e, reg::kImr, ~0u);
    wr(e, reg::kInstpm, intel::masked_en(reg::kTlbInvalidate | reg::kSyncFlush));
    if (!d.wait(e.base + reg::kInstpm, reg::kSyncFlush, 0, 2000)) d.log(e.name, ~0ull, ": TLB flush timed out");

    wr(e, reg::kRingStart, static_cast<uint32_t>(e.ring.gtt));
    if (!d.wait_for([&] {
            wr(e, reg::kRingHead, 0);
            return rd(e, reg::kRingHead) == 0;
        }, 50000)) return d.fail("ring: head does not reset");
    wr(e, reg::kRingTail, 0);
    wr(e, reg::kRingCtl, (static_cast<uint32_t>(e.ring.size) - kPage) | reg::kRingValid);
    if (!d.wait(e.base + reg::kRingCtl, reg::kRingValid, reg::kRingValid, 5000)) return d.fail("ring: does not start");
    wr(e, reg::kMiMode, intel::masked_dis(reg::kStopRing));
    e.tail = e.submitted = e.fenced = 0;
    e.marks.clear(), e.first_mark = 0;
    e.space = static_cast<uint32_t>(e.ring.size) - kGap;
    e.dirty = e.rest_saved = false;
    return true;
}

// Sandy Bridge: ahead of flushes a stall and then a write (gen6_emit_post_sync_nonzero_flush)
void emit_before_flush(Engine& e) {
    pipe_control(e, reg::kPcCsStall | reg::kPcScoreboardStall);
    if (e.d->snb()) pipe_control(e, reg::kPcWrite | reg::kPcGtt, static_cast<uint32_t>(e.hws.gtt) + kHwsScratch);
}

// Nothing the caches hold from before may be used. The stall before it ends earlier work (gen7_emit_flush_rcs).
void emit_invalidate(Engine& e) {
    const auto scratch = static_cast<uint32_t>(e.hws.gtt) + kHwsScratch;
    emit_before_flush(e);
    pipe_control(e, reg::kPcCsStall | reg::kPcTlbInvalidate | reg::kPcInvalidate | reg::kPcMediaClear | reg::kPcWrite | reg::kPcGtt, scratch);
    e.stale_tlb = false;
}

void emit_fence(Engine& e) {
    ++e.seqno, e.fenced = e.tail;
    (void)e.marks.push({e.seqno, e.tail}); // without memory for it a later one counts
    if (e.render) {
        if (e.d->snb()) emit_before_flush(e);
        pipe_control(e, reg::kPcCsStall | reg::kPcFlush | reg::kPcWrite | reg::kPcGtt, static_cast<uint32_t>(e.hws.gtt) + kHwsSeqno, e.seqno);
        ring_emit(e, reg::kMiUserInterrupt);
        return;
    }
    ring_emit(e, reg::kMiFlushDw | reg::kFlushInvalidateTlb | reg::kFlushStoreDw | reg::kFlushStoreIndex);
    ring_emit(e, kHwsSeqno | reg::kFlushUseGtt);
    ring_emit(e, e.seqno);
    if (e.d->snb()) {
        // SNB PRM 2.2.5: write NOP_ID after the last MI_FLUSH_DW before the ring empties.
        ring_emit(e, reg::kNoopWriteId);
        return;
    }
    for (uint32_t i = 0; i < kFenceRepeats; ++i) {
        ring_emit(e, reg::kMiStoreDwordIndex);
        ring_emit(e, kHwsSeqno);
        ring_emit(e, e.seqno);
    }
    ring_emit(e, reg::kMiFlushDw);
    ring_emit(e, 0);
    ring_emit(e, 0);
    ring_emit(e, reg::kMiUserInterrupt);
}

// The space comes from the fences: Sandy Bridge sometimes returns a wrong RING_HEAD while the ring is busy.
bool make_space(Engine& e, uint32_t bytes) {
    while (e.space < bytes) {
        const bool last = e.first_mark >= e.marks.size();
        const RingMark m = last ? RingMark{e.seqno, e.fenced} : e.marks[e.first_mark];
        if (!engine_wait(e, m.seqno)) return false;
        e.space = (m.at - e.tail - kGap) & (static_cast<uint32_t>(e.ring.size) - 1);
        if (last) return e.space >= bytes;
        ++e.first_mark;
    }
    // drop the finished half of the list
    if (const size_t n = e.first_mark; n >= 64 && n * 2 >= e.marks.size()) {
        for (size_t k = n; k < e.marks.size(); ++k) e.marks[k - n] = e.marks[k];
        for (size_t k = 0; k < n; ++k) e.marks.pop();
        e.first_mark = 0;
    }
    return true;
}

// Commands behind the last fence get one when somebody asks for it.
bool close_fence(Engine& e, uint32_t seqno) {
    if (static_cast<int32_t>(seqno - e.seqno) <= 0 || !e.dirty) return true;
    if (!ring_begin(e, 0)) return false;
    emit_fence(e);
    ring_submit(e);
    e.dirty = false;
    return true;
}

// Resets the engine. It counts as back when its empty ring answers a fence.
bool restart(Engine& e) {
    constexpr uint32_t kAnswerUs = 100000;
    Device& d = *e.d;
    const uint32_t work = e.work;
    d.wr(reg::kGdrst, e.reset);
    if (!d.wait(reg::kGdrst, e.reset, 0, 5000)) return d.fail("ring: engine reset timed out");
    *reinterpret_cast<volatile uint32_t*>(e.hws.cpu + kHwsSeqno) = abi::cpu_to_le32(e.seqno);
    e.ok = ring_start(e); // the setup needs a running ring
    e.ok = e.ok && (!e.setup || e.setup(d));
    e.dirty = true;
    e.ok = e.ok && close_fence(e, request_seqno(e)) && d.wait_for([&] { return seqno_passed(e, e.seqno); }, kAnswerUs);
    e.dirty = false, e.work = work;
    return e.ok;
}

// The work in the ring is lost; its fences count as reached.
bool recover(Engine& e) {
    Device& d = *e.d;
    if (!e.ok) return false; // again during the restart
    dump(e);
    e.ok = false;
    e.watch.restart();
    if (e.dirty) ++e.seqno, e.dirty = false; // commands that had no fence yet
    const uint32_t hung = seqno_done(e) + 1, last = e.seqno;
    const bool back = restart(e);
    e.reset_log.add(hung);
    d.log(e.name, ~0ull, back ? ": restarted" : ": disabled");
    e.lost = !back;
    if (d.hw_lost) return false; // the server was told
    d.hw_lost = !back && d.gpu_reset;
    if (d.gpu_reset) d.gpu_reset(&d, {back, true, e.render ? 0u : e.base == reg::kVcsBase ? 2u : 1u, hung, last});
    return false;
}

} // namespace

// An earlier instance of the driver may have left engines running on memory that is gone.
bool engines_stop(Device& d) {
    bool stopped = true;
    static constexpr uint32_t kEngines[][2] = {{reg::kRcsBase, reg::kResetRender}, {reg::kBcsBase, reg::kResetBlt},
                                               {reg::kVcsBase, reg::kResetMedia}};
    for (const auto& [base, reset] : kEngines) {
        if (base == reg::kVcsBase && !d.vcs) continue;
        // Shaders may still run when the ring is empty or disabled.
        d.wr(base + reg::kMiMode, intel::masked_en(reg::kStopRing));
        const bool idle = d.wait(base + reg::kMiMode, reg::kModeIdle, reg::kModeIdle, 5000);
        // An idle engine keeps state, too, that the next commands would meet.
        d.wr(reg::kGdrst, reset);
        const bool done = d.wait(reg::kGdrst, reset, 0, 5000);
        stopped = stopped && (idle || done);
        if (!idle || !done) d.log(idle ? "ring: reset of engine " : "ring: reset of a busy engine ", base, " done ", done);
        d.wr(base + reg::kRingCtl, 0);
        if (base == reg::kRcsBase && d.hsw()) d.wr(reg::kCcid, 0); // the GT saves to it when it sleeps
        (void)d.rd(base + reg::kRingCtl);
    }
    return stopped;
}

void ring_emit(Engine& e, uint32_t v) {
    *reinterpret_cast<volatile uint32_t*>(e.ring.cpu + e.tail) = abi::cpu_to_le32(v);
    e.tail = (e.tail + 4) & (static_cast<uint32_t>(e.ring.size) - 1);
    e.space -= 4;
}

bool ring_begin(Engine& e, uint32_t dwords) {
    if (!e.ok) return false;
    if (e.setup_due) {
        e.setup_due = false;
        if (!e.setup(*e.d)) return false;
    }
    // Fences need to lie close enough to find space for the next commands.
    const uint32_t unfenced = (e.tail - e.fenced) & (static_cast<uint32_t>(e.ring.size) - 1);
    if (dwords && unfenced >= kMaxUnfenced && !close_fence(e, request_seqno(e))) return false;
    // Commands do not cross the end; room for the fence remains, and for the padding to 8 bytes.
    const uint32_t bytes = (dwords + (e.empty_batch ? 2u : 0u) + (e.stale_tlb ? kInvalidateDwords : 0u) + kFenceDwords + 2u) * 4u;
    const uint32_t size = static_cast<uint32_t>(e.ring.size), left = size - e.tail;
    if (bytes > kMaxCommand || !make_space(e, left < bytes ? left + bytes : bytes)) return false;
    e.work += dwords != 0;
    // SNB PRM vol. 1 part 5, 2.1.5: the first instruction after every
    // tail update must start a batch, even when padding to wrap the ring.
    if (e.empty_batch) {
        ring_emit(e, reg::kBatchStart);
        ring_emit(e, static_cast<uint32_t>(e.empty_batch.gtt));
    }
    if (left < bytes) while (e.tail) ring_emit(e, reg::kMiNoop);
    if (e.stale_tlb && e.render) {
        emit_invalidate(e);
    } else if (e.stale_tlb) {
        const uint32_t bsd = e.base == reg::kVcsBase ? reg::kFlushInvalidateBsd : 0;
        ring_emit(e, reg::kMiFlushDw | bsd | reg::kFlushInvalidateTlb | reg::kFlushStoreDw | reg::kFlushStoreIndex);
        ring_emit(e, kHwsScratch | reg::kFlushUseGtt);
        ring_emit(e, 0);
        ring_emit(e, e.d->snb() ? reg::kNoopWriteId : reg::kMiNoop);
        e.stale_tlb = false;
    }
    return true;
}

void ring_submit(Engine& e) {
    clock_request(*e.d, e.d->power.rp0);
    if (e.tail & 4) ring_emit(e, reg::kMiNoop);
    if (e.empty_batch) {
        // The Gen6 ring is uncached to the GPU. Include partial cache lines.
        uint32_t first = e.submitted & ~63u;
        if (e.tail < e.submitted) {
            cache_flush(e.ring.cpu + first, static_cast<size_t>(e.ring.size) - first);
            first = 0;
        }
        cache_flush(e.ring.cpu + first, e.tail - first);
        e.submitted = e.tail;
    } else {
        wmb();
    }
    wr(e, reg::kRingTail, e.tail);
    e.dirty = true;
}

uint32_t seqno_done(const Engine& e) {
    return abi::le32_to_cpu(*reinterpret_cast<volatile uint32_t*>(e.hws.cpu + kHwsSeqno));
}

bool seqno_passed(const Engine& e, uint32_t seqno) { return static_cast<int32_t>(seqno_done(e) - seqno) >= 0; }

bool engine_wait(Engine& e, uint32_t seqno) {
    if (!e.ok || !close_fence(e, seqno)) return false;
    const auto wait = [&] {
        if (e.d->irq.on && e.base != reg::kVcsBase) return irq_sleep(e, seqno, kHangLookUs);
        return e.d->wait_for([&] { return seqno_passed(e, seqno) || e.d->sys.stopping(); }, kHangLookUs);
    };
    while (!wait())
        if (e.watch.look(*e.d, e.base, e.render, seqno_done(e), seqno)) return recover(e);
    return seqno_passed(e, seqno);
}

bool engine_finish(Engine& e, uint32_t limit_us) {
    const uint32_t seqno = request_seqno(e);
    if (!e.ok || !close_fence(e, seqno)) return false;
    return e.d->wait_for([&] { return seqno_passed(e, seqno); }, limit_us) || recover(e);
}

bool engine_poll(Engine& e, uint32_t seqno) {
    if (!e.ok || seqno_passed(e, seqno) || !close_fence(e, seqno)) return true;
    if (!e.watch.poll(*e.d, e.base, e.render, seqno_done(e), seqno)) return false;
    (void)recover(e);
    return true;
}

bool engine_idle(Engine& e) { return engine_wait(e, request_seqno(e)); }

bool engines_return(Device& d) {
    Engine* const engines[] = {d.rcs, d.bcs, d.vcs};
    for (Engine* e : engines) {
        if (!e || (!e->ok && !e->lost)) continue;
        if (e->lost ? !restart(*e) : !engine_idle(*e)) return false;
        e->lost = false;
    }
    d.hw_lost = false, d.log("gt: the engines answer again");
    return true;
}

bool request_batch(Engine& e, uint64_t gtt) {
    if (const uint64_t first = e.prologue; first && e.ok) { // all work goes on without it, too
        constexpr uint32_t kLimitUs = 1000000;
        e.prologue = 0;
        e.d->log("rcs: the draw after power up");
        if (!request_batch(e, first) || !engine_finish(e, kLimitUs)) e.d->log("rcs: it failed, going on without it");
    }
    if (!ring_begin(e, 2 + kInvalidateDwords)) return false;
    emit_invalidate(e);
    ring_emit(e, reg::kMiBatchBufferStart);
    ring_emit(e, static_cast<uint32_t>(gtt));
    emit_fence(e);
    ring_submit(e);
    e.dirty = false;
    return true;
}

bool engine_start(Device& d, Engine& e) {
    e.d = &d;
    const bool snb_blt = d.snb() && !e.render;
    if (!sysmem_alloc(d, e.ring, kRingBytes, snb_blt ? Cache::kNone : Cache::kLlc) ||
        !sysmem_alloc(d, e.hws, kPage)) return d.fail("ring: out of memory");
    if (snb_blt) {
        if (e.ring.gtt >= (1u << 29)) return d.fail("ring: Gen6 ring above 512 MiB");
        if (!sysmem_alloc(d, e.empty_batch, kPage, Cache::kNone)) return d.fail("ring: no empty batch");
        abi::wr_le32(e.empty_batch.cpu, reg::kBatchEnd);
        cache_flush(e.empty_batch.cpu, 4);
    }
    e.ok = ring_start(e);
    return e.ok && (!e.setup || e.setup(d)) && engine_idle(e);
}

bool vcs_start(Device& d) {
    Engine& e = *d.vcs;
    e.name = "vcs", e.base = reg::kVcsBase, e.reset = reg::kResetMedia;
    e.hws_pga = reg::kVcsHwsPgaGen7;
    if (!d.swizzled && engine_start(d, e) && ring_begin(e, 1)) {
        ring_emit(e, reg::kMiNoop);
        emit_fence(e);
        ring_submit(e);
        e.dirty = false;
        if (engine_finish(e, 100000)) return true;
    }
    e.ok = e.lost = false;
    return false;
}

bool vcs_submit(Device& d, uint32_t batch_gtt) {
    if (!d.vcs || !d.vcs->ok || d.hw_lost || !batch_gtt || (batch_gtt & 7)) return false;
    if (!d.power.awake && !d.wake()) return false;
    Engine& e = *d.vcs;
    // Also invalidate the BSD cache when reusing mappings for another picture.
    e.stale_tlb = true;
    if (!ring_begin(e, 2)) return false;
    ring_emit(e, reg::kMiBatchBufferStart);
    ring_emit(e, batch_gtt);
    emit_fence(e);
    ring_submit(e);
    e.dirty = false;
    return engine_finish(e, 1000000);
}

} // namespace fb::gen6
