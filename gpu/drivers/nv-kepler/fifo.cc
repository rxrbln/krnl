// NVIDIA Kepler PFIFO: device info table, PBDMAs, runlists, GPFIFO channels and host semaphore fences
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "kep.h"
#include "drivers/nv-common/fifo_fence.h"
#include "drivers/nv-common/vm_gf100.h"

namespace fb::kep {
namespace {

constexpr uint32_t kGpEntries = 1024;
constexpr uint64_t kPushBytes = 512 * 1024;
constexpr uint32_t kUserdSize = 0x200; // per channel (nouveau gk104_chan_userd)
constexpr uint32_t kUserdGpGet = 0x88, kUserdGpPut = 0x8c;
constexpr uint32_t kFenceWords = 5; // two fences always fit in the ring tail kept free by push_reserve
constexpr uint32_t kRunlistEntries = 0x1000 / 8;

constexpr uint32_t pbdma(uint32_t i, uint32_t reg) { return 0x040000 + i * 0x2000 + reg; }
constexpr uint32_t chan_inst(uint32_t id) { return 0x800000 + id * 8; }
constexpr uint32_t chan_ctrl(uint32_t id) { return 0x800004 + id * 8; }

uint64_t userd_at(const Device& d, const Chan& c) { return d.userd.vram + uint64_t{c.id} * kUserdSize; }
uint32_t userd_rd(Device& d, const Chan& c, uint32_t off) { return d.vrd32(userd_at(d, c) + off); }
void userd_wr(Device& d, const Chan& c, uint32_t off, uint32_t v) { d.vwr32(userd_at(d, c) + off, v); }

// Runlist entries (nouveau gk104_runl_insert_chan): channel id, then a zero word.
bool runlist_commit(Device& d, Chan& c) {
    const Mmio& m = d.mmio;
    uint32_t n = 0;
    for (const Chan& o : d.chans) {
        if (o.runl != c.runl || n >= kRunlistEntries) continue;
        d.vwr32(c.runlist.vram + n * 8, o.id);
        d.vwr32(c.runlist.vram + n * 8 + 4, 0);
        ++n;
    }
    d.bar_flush();
    m.wr(0x002270, static_cast<uint32_t>(c.runlist.vram >> 12)); // target 0: VRAM
    m.wr(0x002274, c.runl << 20 | n);
    return nv::wait_working(m, d.sys, 10000 * kMsec, [&] { return !(m.rd(0x002284 + c.runl * 8) & 0x00100000); });
}

void pbdma_intr(Device& d, uint32_t i) {
    const Mmio& m = d.mmio;
    const uint32_t stat = m.rd(pbdma(i, 0x108)) & m.rd(pbdma(i, 0x10c));
    const uint32_t hce = m.rd(pbdma(i, 0x148));
    if (stat & 0x00800000) d.fail("fifo: method on empty subchannel");
    else if (stat & 0x00200000) d.fail("fifo: illegal method");
    else if (stat || hce) d.fail("fifo: pbdma error");
    m.wr(pbdma(i, 0x108), stat);
    m.wr(pbdma(i, 0x148), hce);
}

// Host semaphore release after all prior work (NVA06F_SEMAPHORED: RELEASE, WFI, 16-byte report).
void write_fence(Ring& r) {
    Chan& c = r.chan;
    const uint64_t va = c.fence.va();
    const uint32_t words[kFenceWords] = {nv::pb_hdr(nv::kPbIncr, 0, 0x0010, 4), static_cast<uint32_t>(va >> 32) & 0xff,
                                         static_cast<uint32_t>(va), c.seq + 1, 0x00000002};
    for (uint32_t i = 0; i < kFenceWords; ++i) *r.cpu32(c.push.vram + (c.push_put + i) * 4ull) = abi::cpu_to_le32(words[i]);
    c.push_put += kFenceWords;
    ++c.seq;
    c.work = false;
    push_kick(r);
}

} // namespace

// nouveau gk104_top_parse: entries chain (bit 31) into one engine; type 3 names it, type 2 has the indices.
bool top_parse(const Mmio& m, gpu::Vec<Engine>& out) {
    Engine e;
    uint32_t type = ~0u;
    for (uint32_t i = 0; i < 64; ++i) {
        const uint32_t v = m.rd(0x022700 + i * 4);
        switch (v & 3) {
        case 0: continue;
        case 1:
            e.addr = v & 0x00fff000;
            if (v & 0x4) e.fault = static_cast<int8_t>((v >> 3) & 0x7f);
            break;
        case 2:
            if (v & 0x20) e.engine = static_cast<int8_t>((v >> 26) & 0xf);
            if (v & 0x10) e.runlist = static_cast<int8_t>((v >> 21) & 0xf);
            if (v & 0x08) e.intr = static_cast<int8_t>((v >> 15) & 0x1f);
            if (v & 0x04) e.reset = static_cast<int8_t>((v >> 9) & 0x1f);
            break;
        case 3: type = (v >> 2) & 0x1fffffff; break;
        }
        if (v & 0x80000000) continue;
        e.type = (type <= 3 || type == 8 || type == 16) ? static_cast<EngType>(type) : EngType::kOther;
        if (!out.push(e)) return false;
        e = Engine{};
        type = ~0u;
    }
    return out.size() != 0;
}

bool fifo_init(Device& d) {
    const Mmio& m = d.mmio;
    if (!top_parse(m, d.engines)) return d.fail("fifo: no device info table");
    uint32_t runlists = 0;
    for (const Engine& e : d.engines)
        if (e.runlist >= 0) runlists |= 1u << e.runlist;

    m.mask(0x200, 0x100, 0);
    m.mask(0x200, 0x100, 0x100);
    (void)m.rd(0x200);

    // nouveau gf100_fifo_runq_nr: the enable bits that stick are the PBDMAs.
    const uint32_t save = m.rd(0x204);
    m.wr(0x204, 0xffffffff);
    d.pbdma_mask = m.rd(0x204);
    m.wr(0x204, save);
    if (!d.pbdma_mask) return d.fail("fifo: no pbdma");

    m.wr(0x000204, d.pbdma_mask);
    m.mask(0x002a04, 0xbfffffff, 0xbfffffff);
    for (uint32_t i = 0; i < 32; ++i) {
        if (!(d.pbdma_mask & (1u << i))) continue;
        m.mask(pbdma(i, 0x13c), 0x10000100, 0);
        m.wr(pbdma(i, 0x108), 0xffffffff);
        m.wr(pbdma(i, 0x10c), 0xfffffeff);
        m.wr(pbdma(i, 0x148), 0xffffffff);
        m.wr(pbdma(i, 0x14c), 0xffffffff);
        if (d.chip->pbdma_timeout) m.wr(pbdma(i, 0x12c), d.chip->pbdma_timeout);
    }

    // One channel per runlist at most, ids from 0.
    d.userd_chans = static_cast<uint32_t>(__builtin_popcount(runlists));
    d.userd = d.alloc(d.cpu_heap, (uint64_t{d.userd_chans} * kUserdSize + 0xfff) & ~0xfffull);
    if (!d.userd) return d.fail("fifo: no vram for userd");
    d.vfill(d.userd);
    m.wr(0x002254, 0x10000000 | static_cast<uint32_t>(d.userd.vram >> 12)); // BAR1 VA == VRAM
    m.wr(0x002100, 0xffffffff);
    m.wr(0x002140, 0x7fffffff);
    return true;
}

int32_t chan_new(Device& d, const Engine& e) {
    const Mmio& m = d.mmio;
    if (e.runlist < 0 || d.chans.size() >= d.userd_chans) return d.fail("fifo: no channel slot"), -1;
    for (const Chan& o : d.chans)
        if (o.runl == static_cast<uint32_t>(e.runlist)) return d.fail("fifo: runlist has a channel"), -1;
    Chan c;
    c.id = static_cast<uint32_t>(d.chans.size());
    c.runl = static_cast<uint32_t>(e.runlist);
    c.inst = d.alloc(d.gpu_heap, 0x1000);
    c.runlist = d.alloc(d.gpu_heap, 0x1000);
    c.gpfifo = d.alloc(d.cpu_heap, kGpEntries * 8);
    c.push = d.alloc(d.cpu_heap, kPushBytes);
    c.fence = d.alloc(d.cpu_heap, 0x100, 0x100);
    if (!c.inst || !c.runlist || !c.gpfifo || !c.push || !c.fence) return d.fail("fifo: no vram for channel"), -1;
    d.vfill(c.inst);
    d.vfill(c.fence);
    c.gp_entries = kGpEntries;
    c.push_words = static_cast<uint32_t>(kPushBytes / 4);
    nv::gf100::join(d, c.inst, d.vm_pd, 1ull << 40);

    // RAMFC as nouveau gk104_chan_ramfc_write fills it; the constants without a name are undocumented.
    const uint64_t inst = c.inst.vram, userd = userd_at(d, c), gp = c.gpfifo.va();
    struct { uint32_t off, val; } const ramfc[] = {
        {0x08, static_cast<uint32_t>(userd)}, {0x0c, static_cast<uint32_t>(userd >> 32)},
        {0x10, 0x0000face}, {0x30, 0xfffff902},
        {0x48, static_cast<uint32_t>(gp)},
        {0x4c, static_cast<uint32_t>(gp >> 32) | (static_cast<uint32_t>(__builtin_ctz(kGpEntries)) << 16)},
        {0x84, 0x20400000}, {0x94, 0x30000fff}, {0x9c, 0x00000100}, {0xac, 0x0000001f},
        {0xe4, 0x00000020}, // privileged channel
        {0xe8, c.id}, {0xb8, 0xf8000000}, {0xf8, 0x10003080}, {0xfc, 0x10000010},
    };
    for (const auto& r : ramfc) d.vwr32(inst + r.off, r.val);
    constexpr uint32_t kUserdClear[] = {0x40, 0x44, 0x48, 0x4c, 0x50, 0x58, 0x5c, 0x60, 0x88, 0x8c};
    for (uint32_t off : kUserdClear) userd_wr(d, c, off, 0);
    vm_flush(d);

    // nouveau gk104_chan_bind, gk104_chan_start, then the runlist update
    m.mask(chan_ctrl(c.id), 0x000f0000, c.runl << 16);
    m.wr(chan_inst(c.id), 0x80000000 | static_cast<uint32_t>(inst >> 12));
    m.mask(chan_ctrl(c.id), 0x00000400, 0x00000400);
    if (!d.chans.push(c)) return d.fail("fifo: no memory"), -1;
    Chan& added = d.chans[d.chans.size() - 1];
    if (!runlist_commit(d, added)) return d.fail("fifo: runlist update timeout"), -1;
    return static_cast<int32_t>(added.id);
}

namespace {

// NVA06F_SEMAPHORED: ACQ_GEQ, with ACQUIRE_SWITCH the PBDMA may serve another channel while it waits
constexpr uint32_t kSemAcqGeq = 4, kSemAcquireSwitch = 1u << 12;
constexpr uint32_t kOrderWords = 5;

volatile uint32_t* ring_reserve(Ring& r, uint32_t words) {
    return nv::push_ring_reserve(
        r, words, kFenceWords, fence_emit, [](Ring& rr, uint32_t seq) { return fence_wait(rr, seq); });
}

// Work queued on another channel since channel t last waited for it runs first: t acquires that channel's fence
// on the GPU. The acquire goes straight into the ring, without push_reserve.
bool chan_order(Ring& r) {
    Device& d = r.dev;
    const size_t n = d.chans.size(), t = static_cast<size_t>(&r.chan - d.chans.data());
    if (n < 2 || t >= n) return true;
    if (d.synced.size() != n * n && (d.synced.clear(), !d.synced.resize(n * n))) return false;
    for (size_t s = 0; s < n; ++s) {
        Chan& sc = d.chans[s];
        uint32_t& seen = d.synced[t * n + s];
        if (s == t || sc.lost || seen == sc.work_count) continue;
        seen = sc.work_count;
        Ring rs(d, sc);
        const uint32_t seq = sc.work ? fence_emit(rs) : sc.seq;
        if (fence_done(rs, seq)) continue;
        volatile uint32_t* p = ring_reserve(r, kOrderWords);
        if (!p) return false;
        const uint64_t va = sc.fence.va();
        const uint32_t w[kOrderWords] = {nv::pb_hdr(nv::kPbIncr, 0, 0x0010, 4), static_cast<uint32_t>(va >> 32) & 0xff,
                                         static_cast<uint32_t>(va), seq, kSemAcqGeq | kSemAcquireSwitch};
        for (uint32_t i = 0; i < kOrderWords; ++i) p[i] = abi::cpu_to_le32(w[i]);
        nv::push_ring_commit(r, p + kOrderWords);
    }
    return true;
}

} // namespace

volatile uint32_t* push_reserve(Ring& r, uint32_t words) { return chan_order(r) ? ring_reserve(r, words) : nullptr; }

void chans_idle(Device& d) {
    for (Chan& c : d.chans) {
        Ring r(d, c);
        if (!c.lost && (c.work || !fence_done(r, c.seq))) (void)fence_wait(r, fence_emit(r));
    }
}

void push_commit(Ring& r, volatile uint32_t* end) { nv::push_ring_commit(r, end); }

void push_kick(Ring& r) {
    Device& d = r.dev;
    Chan& c = r.chan;
    if (c.push_put == c.push_start) return;
    const uint32_t next = (c.gp_put + 1) & (c.gp_entries - 1);
    if (!nv::wait_working(d.mmio, d.sys, 2000 * kMsec, [&] { return userd_rd(d, c, kUserdGpGet) != next; })) {
        d.fail("fifo: gpfifo full timeout");
        chan_lost(r);
        return;
    }
    const uint64_t va = c.push.va() + c.push_start * 4ull;
    const uint32_t len = c.push_put - c.push_start;
    d.vwr32(c.gpfifo.vram + c.gp_put * 8ull, static_cast<uint32_t>(va) & ~3u);
    d.vwr32(c.gpfifo.vram + c.gp_put * 8ull + 4, static_cast<uint32_t>(va >> 32 & 0xff) | len << 10);
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
    (void)d.vrd32(c.gpfifo.vram + c.gp_put * 8ull);
    c.gp_put = next;
    c.push_start = c.push_put;
    c.seq_kicked = c.seq;
    userd_wr(d, c, kUserdGpPut, c.gp_put);
}

uint32_t fence_value(Ring& r) { return r.dev.vrd32(r.chan.fence.vram); }

uint32_t fence_emit(Ring& r) {
    return nv::fence_ring_emit(
        r, kFenceWords, write_fence,
        [](Ring& rr, uint32_t seq) {
            return nv::wait_working(rr.dev.mmio, rr.dev.sys, 2000 * kMsec, [&] { return fence_done(rr, seq); });
        },
        chan_lost);
}

bool fence_done(Ring& r, uint32_t seq) { return r.chan.lost || static_cast<int32_t>(fence_value(r) - seq) >= 0; }

bool fence_wait(Ring& r, uint32_t seq, uint64_t timeout_ns) {
    return nv::fence_ring_wait(
        r, seq, fence_emit, push_kick,
        [&](Ring& rr, uint32_t s) {
            return nv::wait_working(rr.dev.mmio, rr.dev.sys, timeout_ns, [&] { return fence_done(rr, s); });
        },
        [](Ring& rr) { (void)fifo_poll_errors(rr.dev); },
        [](Ring& rr, uint32_t s) { rr.dev.log("fifo: timeout on seq ", s, " reached ", fence_value(rr)); }, chan_lost);
}

// Once per channel: queued work is lost, the channel is disabled and the device reports it (FbDev::gpu_reset).
void chan_lost(Ring& r) {
    Device& d = r.dev;
    Chan& c = r.chan;
    if (c.lost) return;
    c.lost = true;
    d.base.hw_lost = true;
    d.mmio.mask(chan_ctrl(c.id), 0x00000800, 0x00000800);
    const uint32_t hung = fence_value(r) + 1;
    if (c.work) ++c.seq, c.work = false;
    const bool named = static_cast<int32_t>(c.seq - hung) >= 0;
    if (d.base.gpu_reset) d.base.gpu_reset(&d.base, {false, named, c.id, hung, c.seq});
    if (d.ce_chan >= 0 && &d.chans[static_cast<size_t>(d.ce_chan)] == &c) ce_lost(d);
}

// nouveau gk104_fifo_intr, polled; true when nothing was pending.
bool fifo_poll_errors(Device& d) {
    const Mmio& m = d.mmio;
    const uint32_t stat = m.rd(0x002100);
    if (!stat) return true;
    if (stat & 0x00000001) d.log("fifo: bind error ", m.rd(0x00252c));
    if (stat & 0x00000100) d.fail("fifo: sched error");
    if (stat & 0x00010000) {
        const uint32_t v = m.rd(0x00256c);
        d.log("fifo: ctxsw error ", v);
        m.wr(0x00256c, v);
    }
    if (stat & 0x08000000) d.log("fifo: dropped mmu fault ", m.rd(0x00259c));
    if (stat & 0x10000000) {
        const uint32_t units = m.rd(0x00259c);
        for (uint32_t u = 0; u < 32; ++u)
            if (units & (1u << u)) d.log("fifo: mmu fault unit ", u, " info ", m.rd(0x002800 + u * 0x10 + 0xc));
        d.fail("fifo: mmu fault");
        m.wr(0x00259c, units);
    }
    if (stat & 0x20000000) {
        const uint32_t mask = m.rd(0x0025a0);
        for (uint32_t i = 0; i < 32; ++i)
            if (mask & d.pbdma_mask & (1u << i)) pbdma_intr(d, i);
        m.wr(0x0025a0, mask);
    }
    if (stat & 0x40000000) m.wr(0x002a00, m.rd(0x002a00));
    m.wr(0x002100, stat & ~0x30000000u);
    return false;
}

} // namespace fb::kep
