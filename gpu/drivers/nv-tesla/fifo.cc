// NVIDIA Tesla PFIFO: runlist, GPFIFO channel with RAMFC/RAMHT, push buffer submission and reference fences
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
//
// nouveau nvkm/engine/fifo/{nv50,g84}.c, dma/usernv50.c (context DMAs), core/ramht.c, nvif/chan506f.c and
// nv10_fence.c (SET_REFERENCE fences, used by nouveau on all NV50 family channels).

#include "nvt.h"

namespace fb::nvt {
namespace {

constexpr uint32_t kGpEntries = 1024; // NV50_DMA_IB_MAX + 1
constexpr uint64_t kPushBytes = 1ull << 20;
constexpr uint32_t kUserd = 0xc00000, kUserdStride = 0x2000; // nv50_chan_userd, BAR0
constexpr uint32_t kUserdRef = 0x48, kUserdGpGet = 0x88, kUserdGpPut = 0x8c;
constexpr uint32_t kMthdSetReference = 0x50; // NV06E_SET_REFERENCE
constexpr uint32_t kFenceWords = 2;
constexpr uint64_t kVmLimit = (1ull << 40) - 1; // nv50 VMM: 40-bit address space

uint32_t userd(const Device& d, uint32_t off) { return kUserd + d.chan.id * kUserdStride + off; }

// nv50_dmaobj_bind(): flags0, limit, start, upper bits, 0, flags5.
void dmaobj(Device& d, uint64_t at, uint32_t flags0, uint64_t start, uint64_t limit) {
    d.vwr32(at + 0x00, flags0);
    d.vwr32(at + 0x04, static_cast<uint32_t>(limit));
    d.vwr32(at + 0x08, static_cast<uint32_t>(start));
    d.vwr32(at + 0x0c, static_cast<uint32_t>(limit >> 32) << 24 | static_cast<uint32_t>(start >> 32));
    d.vwr32(at + 0x10, 0);
    d.vwr32(at + 0x14, 0);
}

// nvkm_ramht_insert() with nv50_eobj_ramht_add(): engine id << 20 | object offset in the instance >> 4.
bool ramht_insert(Device& d, uint32_t handle, uint32_t engn, uint32_t obj_off) {
    const Chan& c = d.chan;
    const uint32_t entries = kRamhtSize / 8;
    for (uint32_t i = 0, co = ramht_hash(handle, c.id); i < entries; ++i, co = (co + 1) % entries) {
        const uint64_t at = c.inst.vram + kRamhtOff + co * 8u;
        if (d.vrd32(at + 4)) continue;
        d.vwr32(at + 0, handle);
        d.vwr32(at + 4, engn << 20 | obj_off >> 4);
        return true;
    }
    return false;
}

// nv50_runl_update/commit: double-buffered 4 KiB segments of 4-byte channel ids.
bool runl_commit(Device& d, bool with_chan) {
    const Mmio& m = d.mmio;
    Chan& c = d.chan;
    const uint64_t seg = c.runlist.vram + c.runl_seg * 0x1000u;
    c.runl_seg ^= 1;
    if (with_chan) d.vwr32(seg, c.id);
    d.bar_flush();
    m.wr(0x0032f4, static_cast<uint32_t>(seg >> 12));
    m.wr(0x0032ec, with_chan ? 1 : 0);
    return m.wait_eq(0x0032ec, 0x00000100, 0);
}

void write_fence(Device& d) {
    Chan& c = d.chan;
    volatile uint32_t* p = d.cpu32(c.push.vram + c.push_put * 4ull);
    p[0] = abi::cpu_to_le32(1u << 18 | kMthdSetReference);
    p[1] = abi::cpu_to_le32(c.seq + 1);
    c.push_put += kFenceWords;
    ++c.seq;
    c.work = false;
    push_kick(d);
}

} // namespace

uint32_t ramht_hash(uint32_t handle, uint32_t chid) {
    uint32_t hash = 0;
    for (; handle; handle >>= kRamhtBits) hash ^= handle & ((1u << kRamhtBits) - 1);
    return hash ^ chid << (kRamhtBits - 4);
}

// nv50_fifo_init(); the runlist starts empty.
bool fifo_init(Device& d) {
    const Mmio& m = d.mmio;
    Chan& c = d.chan;
    c = Chan{};
    c.lay = d.chip->g84_fifo ? &kInstG84 : &kInstNv50;
    c.runlist = d.alloc(d.gpu_heap, 0x2000);
    if (!c.runlist) return d.fail("fifo: no vram for the runlist");
    d.vfill(c.runlist);

    m.mask(0x000200, 0x00000100, 0);
    m.mask(0x000200, 0x00000100, 0x00000100);
    m.wr(0x00250c, 0x6f3cfc34);
    m.wr(0x002044, 0x01003fff);
    m.wr(0x002100, 0xffffffff);
    m.wr(0x002140, 0xbfffffff);
    for (uint32_t i = 0; i < 128; ++i) m.wr(0x002600 + i * 4, 0);
    if (!runl_commit(d, false)) return d.fail("fifo: runlist update timeout");
    m.wr(0x003200, 1);
    m.wr(0x003250, 1);
    m.wr(0x002500, 1);
    return true;
}

// Channel instance, VM, context DMAs, RAMHT, RAMFC and the PGRAPH context (nv50/g84_chan_ramfc_write).
bool chan_init(Device& d) {
    Chan& c = d.chan;
    const InstLayout& l = *c.lay;
    c.inst = d.alloc(d.gpu_heap, kInstSize, 0x1000);
    c.gpfifo = d.alloc(d.cpu_heap, kGpEntries * 8, 0x1000);
    c.push = d.alloc(d.cpu_heap, kPushBytes, 0x1000);
    c.grctx = d.alloc(d.gpu_heap, d.gr.ctx_size, 0x1000);
    c.notify = d.alloc(d.gpu_heap, 0x1000, 0x1000);
    if (!c.inst || !c.gpfifo || !c.push || !c.grctx || !c.notify) return d.fail("fifo: no vram for the channel");
    d.vfill(c.notify);
    d.vfill(c.inst);
    d.vfill(c.grctx);
    c.gp_entries = kGpEntries;
    c.push_words = static_cast<uint32_t>(kPushBytes / 4);
    const uint64_t inst = c.inst.vram;
    vm_join(d, inst);

    // Push buffer DMA (NV_DMA_FROM_MEMORY) and NV_DMA_IN_MEMORY: VM target and access, VM kind/comp/priv
    // (nouveau_channel_prep / nv50_dmaobj_new defaults).
    dmaobj(d, inst + kObjPush, 0x7fc00000 | 0x02, 0, kVmLimit);
    dmaobj(d, inst + kObjVm, 0x7fc00000 | 0x3d, 0, kVmLimit);
    // M2MF notifies land at offset 0 of their DMA object, which the whole-VM object leaves unmapped (Mesa: screen->sync)
    dmaobj(d, inst + kObjNotify, 0x7fc00000 | 0x3d, kVmBase + c.notify.vram, kVmBase + c.notify.vram + 0xfff);
    // nv50_gr_object_bind: class in word 0 (g84_gr sclass: 0x502d, 0x5039, per-chipset 3D class)
    d.vwr32(inst + kObj2d, 0x502d);
    d.vwr32(inst + kObjM2mf, 0x5039);
    d.vwr32(inst + kObj3d, d.chip->cls_3d);
    d.vwr32(inst + kObjCp, cp_class(d.chip->chipset));
    if (!ramht_insert(d, kHandleVm, kEngnDma, kObjVm) || !ramht_insert(d, kHandleNotify, kEngnDma, kObjNotify) ||
        !ramht_insert(d, kHandle2d, kEngnGr, kObj2d) ||
        !ramht_insert(d, kHandleM2mf, kEngnGr, kObjM2mf) || !ramht_insert(d, kHandle3d, kEngnGr, kObj3d) ||
        !ramht_insert(d, kHandleCp, kEngnGr, kObjCp))
        return d.fail("fifo: ramht full");

    const uint64_t ramfc = inst + l.ramfc, ib = c.gpfifo.va();
    const uint32_t limit2 = static_cast<uint32_t>(__builtin_ctz(kGpEntries));
    d.vwr32(ramfc + 0x3c, 0x403f6078);
    d.vwr32(ramfc + 0x44, 0x01003fff);
    d.vwr32(ramfc + 0x48, kObjPush >> 4);
    d.vwr32(ramfc + 0x50, static_cast<uint32_t>(ib));
    d.vwr32(ramfc + 0x54, static_cast<uint32_t>(ib >> 32) | limit2 << 16);
    d.vwr32(ramfc + 0x60, 0x7fffffff);
    d.vwr32(ramfc + 0x78, 0x00000000);
    d.vwr32(ramfc + 0x7c, 0x30000000 | 0xfff);
    d.vwr32(ramfc + 0x80, (kRamhtBits - 9) << 27 | 4u << 24 | kRamhtOff >> 4);
    if (d.chip->g84_fifo) {
        d.vwr32(ramfc + 0x88, static_cast<uint32_t>((inst + l.cache) >> 10));
        d.vwr32(ramfc + 0x98, static_cast<uint32_t>(inst >> 12));
    }

    // nv50_gr_chan_bind + nv50/g84_ectx_bind: VRAM context object for PGRAPH.
    grctx_fill(d, c.grctx.vram);
    const uint64_t e = inst + l.eng + l.ectx, start = c.grctx.vram, limit = start + c.grctx.size - 1;
    d.vwr32(e + 0x00, 0x00190000);
    d.vwr32(e + 0x04, static_cast<uint32_t>(limit));
    d.vwr32(e + 0x08, static_cast<uint32_t>(start));
    // Low start bits in word 3 exactly as nouveau writes them (not the dmaobj upper-bits layout).
    d.vwr32(e + 0x0c, static_cast<uint32_t>(limit >> 32) << 24 | static_cast<uint32_t>(start));
    d.vwr32(e + 0x10, 0);
    d.vwr32(e + 0x14, 0);
    return true;
}

// nv50/g84_chan_bind, nv50_chan_start, then the runlist with this channel (nvkm_uchan_init order).
bool chan_start(Device& d) {
    const Mmio& m = d.mmio;
    Chan& c = d.chan;
    const uint64_t ramfc = c.inst.vram + c.lay->ramfc;
    d.bar_flush();
    vm_flush(d, 0x06);
    gr_tlb_flush(d);
    m.wr(0x002600 + c.id * 4, static_cast<uint32_t>(d.chip->g84_fifo ? ramfc >> 8 : ramfc >> 12));
    m.mask(0x002600 + c.id * 4, 0x80000000, 0x80000000);
    return runl_commit(d, true) || d.fail("fifo: runlist update timeout");
}

// Reserve contiguous ring space; on wrap the whole ring is drained first.
volatile uint32_t* push_reserve(Device& d, uint32_t words) {
    Chan& c = d.chan;
    if (c.lost || words + 2 * kFenceWords > c.push_words) return nullptr;
    if (c.push_put + words + 2 * kFenceWords > c.push_words) {
        if (!fence_wait(d, fence_emit(d))) return nullptr;
        c.push_put = c.push_start = 0;
    }
    return d.cpu32(c.push.vram + c.push_put * 4ull);
}

void push_commit(Device& d, volatile uint32_t* end) {
    Chan& c = d.chan;
    c.push_put = static_cast<uint32_t>((reinterpret_cast<volatile uint8_t*>(end) - d.bar1 - c.push.vram) / 4);
    c.work = true;
    ++c.work_count;
}

namespace {

// IB entry {address, upper | words << 10}. Tesla has no NO_PREFETCH flag (Fermi bit 31): G86 reads bit 31
// as length bit 21.
bool ib_entry(Device& d, uint64_t va, uint32_t len) {
    Chan& c = d.chan;
    const Mmio& m = d.mmio;
    const uint32_t next = (c.gp_put + 1) & (c.gp_entries - 1);
    if (!m.wait(2000 * kMsec, [&] { return m.rd(userd(d, kUserdGpGet)) != next; })) {
        d.fail("fifo: gpfifo full timeout");
        accel_lost(d);
        return false;
    }
    d.vwr32(c.gpfifo.vram + c.gp_put * 8ull, static_cast<uint32_t>(va));
    d.vwr32(c.gpfifo.vram + c.gp_put * 8ull + 4,
            static_cast<uint32_t>(va >> 32 & 0xff) | len << 10);
    c.gp_put = next;
    return true;
}

void gp_put(Device& d) {
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
    d.bar_flush();
    d.mmio.wr(userd(d, kUserdGpPut), d.chan.gp_put);
}

} // namespace

// The push buffer since the last kick as one IB entry, then GP_PUT in USERD (nvif_chan506f_gpfifo_kick).
void push_kick(Device& d) {
    Chan& c = d.chan;
    if (c.push_put == c.push_start) return;
    if (!ib_entry(d, c.push.va() + c.push_start * 4ull, c.push_put - c.push_start)) return;
    c.push_start = c.push_put;
    c.seq_kicked = c.seq;
    gp_put(d);
}

bool push_data(Device& d, uint64_t va, uint32_t words) {
    if (d.chan.lost || !words || words >= kIbMaxWords) return false;
    Chan& c = d.chan;
    if (c.push_put != c.push_start) {
        if (!ib_entry(d, c.push.va() + c.push_start * 4ull, c.push_put - c.push_start)) return false;
        c.push_start = c.push_put;
        c.seq_kicked = c.seq;
    }
    if (!ib_entry(d, va, words)) return false;
    gp_put(d);
    c.work = true;
    ++c.work_count;
    return true;
}

namespace {

// A fence landing in the reserved tail drains the ring and restarts it at the beginning.
uint32_t fence_write(Device& d) {
    Chan& c = d.chan;
    if (c.lost) return c.seq;
    if (c.push_put + 2 * kFenceWords > c.push_words) {
        if (c.push_put + kFenceWords <= c.push_words) write_fence(d);
        if (!fence_poll(d, c.seq, 2000 * kMsec)) {
            d.fail("fifo: fence timeout at ring wrap");
            accel_lost(d);
            return c.seq;
        }
        c.push_put = c.push_start = 0;
    }
    write_fence(d);
    return c.seq;
}

} // namespace

// Nothing pushed after the last fence: that fence covers all work (its passing means PFIFO handed the work to
// the engines, not that they finished it).
uint32_t fence_emit(Device& d) { return d.chan.work ? fence_write(d) : d.chan.seq; }

// Uncached MMIO reads are slow: only a sequence beyond the cached completion re-reads the reference counter.
// Spins briefly for short GPU work, then gives the CPU to other threads between polls
bool fence_poll(Device& d, uint32_t seq, uint64_t timeout_ns) {
    constexpr uint64_t kSpinNs = 20'000;
    if (fence_done(d, seq)) return true;
    Chan& c = d.chan;
    const uint64_t start = d.mmio.ns(), end = start + timeout_ns;
    auto done = [&](bool ok) {
        const uint64_t t = d.mmio.ns() - start;
        ++c.waits, c.wait_ns += t, c.slow += t > 1'000'000;
        return ok;
    };
    bool sampled = false;
    for (;;) {
        if (fence_done(d, seq)) return done(true);
        const uint64_t now = d.mmio.ns();
        if (now > end) return done(fence_done(d, seq));
        if (!sampled && now - start > 1'000'000) {
            sampled = true;
            const uint32_t gr = d.mmio.rd(0x400700);
            if (d.mmio.rd(userd(d, kUserdGpGet)) != c.gp_put) ++c.slow_fetch;
            else if (gr) ++c.slow_gr, c.slow_gr_status = gr, c.slow_gr_mthd = d.mmio.rd(0x400704);
            else ++c.slow_idle;
        }
        if (now - start > kSpinNs) d.sys.yield(), ++c.yields;
    }
}

bool fence_done(Device& d, uint32_t seq) {
    if (static_cast<int32_t>(d.chan.seq_done - seq) >= 0) return true;
    return static_cast<int32_t>(fence_reached(d) - seq) >= 0;
}

uint32_t fence_reached(Device& d) { return d.chan.seq_done = d.mmio.rd(userd(d, kUserdRef)); }

// One engine: requests are the fences; work after the newest one completes with the next
bool hw_work(FbDev* self, uint32_t n, GpuWork& w) {
    const Chan& c = dev(self).chan;
    if (n) return false;
    w = GpuWork{c.work_count, c.seq + 1, c.seq + (c.work ? 1u : 0u), c.seq_done};
    return true;
}

namespace {

// Every word of the entry PFIFO stopped in (up to kDumpWords); a push ring entry is walked as a method stream
// ('hdr': subc 15:13, method 12:2, count 28:18), others are data (index buffers, push_data). 'get': DMA get word.
void log_entry_words(Device& d, uint64_t va, uint64_t words, uint64_t dget) {
    constexpr uint64_t kDumpWords = 256;
    const Chan& c = d.chan;
    const uint64_t n = words < kDumpWords ? words : kDumpWords;
    const bool in_vram = va >= kVmBase && va - kVmBase + n * 4 <= d.vm_end;
    const bool in_sys = d.stage.cpu && va >= kVmSysBase && va - kVmSysBase + n * 4 <= d.stage.bytes;
    if (!in_vram && !in_sys) return d.log("fifo:  entry outside the VRAM and staging windows");
    bool stream = va >= c.push.va() && va + words * 4 <= c.push.va() + c.push.size;
    bool count_next = false; // the word after a long non-increasing header is its count
    for (uint64_t i = 0, next = 0; i < n; ++i) {
        uint32_t h;
        if (in_vram) h = d.vrd32(va - kVmBase + i * 4);
        else __builtin_memcpy(&h, const_cast<const uint8_t*>(d.stage.cpu) + (va - kVmSysBase + i * 4), 4);
        const bool inc = (h & 0xe0030003u) == 0, ni = (h & 0xe0030003u) == 0x40000000u;
        const bool lng = (h & 0xffff0003u) == 0x00030000u;
        bool hdr = false;
        if (count_next) next = i + 1 + h, count_next = false;
        else if (stream && i == next) {
            if (!inc && !ni && !lng) stream = false; // not a method header: the walk lost the stream
            else hdr = true, count_next = lng, next = i + 1 + (h >> 18 & 0x7ff);
        }
        const bool get = va + i * 4 == dget;
        d.log("fifo:  w", i, get ? (hdr ? " get hdr " : " get ") : hdr ? " hdr " : " ", h);
    }
    if (words > kDumpWords) d.log("fifo:  entry truncated at ", kDumpWords, " words");
}

// The last 2D and M2MF operations, oldest first; the VA window gives the storage kind (kVmZetaBase zeta,
// kVmColorBase block-linear colour, kVmSysBase system memory, kVmBase linear VRAM).
void log_engine_ops(Device& d) {
    static constexpr const char* kKind[] = {"fifo: blit ", "fifo: fill ", "fifo: sifc ", "fifo: m2mf "};
    const EngTrace& t = d.trace;
    for (uint32_t i = t.count > EngTrace::kOps ? t.count - EngTrace::kOps : 0; i < t.count; ++i) {
        const EngTrace::Op& o = t.ops[i % EngTrace::kOps];
        d.log(kKind[o.kind], o.seq);
        d.log("fifo:  fn ", ~0ull, o.fn);
        d.log("fifo:  dst ", o.dst, " src ", o.src);
        d.log("fifo:  size ", o.size, " formats ", o.fmt);
    }
}

// Method headers of the IB entry PFIFO stopped in, up to its DMA get pointer, and of the push ring entries before
// it; entries outside the ring are data (index buffers, push_data). Then a pending VM fault (nv50_fb_intr).
void log_stuck_entry(Device& d) {
    const Mmio& m = d.mmio;
    const Chan& c = d.chan;
    const uint32_t get = m.rd(userd(d, kUserdGpGet));
    const uint64_t dget = uint64_t{m.rd(0x003328)} << 32 | m.rd(0x003244);
    d.log("fifo: dma get ", dget, " trapped data ", m.rd(0x400708));
    for (uint32_t back = 1, rings = 0; back <= 8 && rings < 3; ++back) {
        const uint32_t e = (get - back) & (c.gp_entries - 1);
        const uint32_t w1 = d.vrd32(c.gpfifo.vram + e * 8ull + 4);
        const uint64_t va = d.vrd32(c.gpfifo.vram + e * 8ull) | uint64_t{w1 & 0xff} << 32, words = w1 >> 10;
        d.log("fifo: entry ", va, " words ", words);
        const bool ring = va >= c.push.va() && va + words * 4 <= c.push.va() + c.push.size;
        if (back == 1 || !ring) log_entry_words(d, va, words, dget); // data entries: index data of the stuck draw
        if (!ring) continue;
        ++rings;
        // NV50 headers: increasing, non-increasing (0x40000000), long non-increasing (0x00030000, count next)
        constexpr uint32_t kKeep = 16;
        uint32_t hdr[kKeep], val[kKeep], n = 0;
        auto rd = [&](uint64_t i) { return i < words ? d.vrd32(c.push.vram + (va + i * 4 - c.push.va())) : 0u; };
        for (uint64_t i = 0; i < words && !(back == 1 && va + i * 4 >= dget);) {
            const uint32_t h = rd(i);
            const bool inc = (h & 0xe0030003u) == 0, ni = (h & 0xe0030003u) == 0x40000000u;
            const bool lng = (h & 0xffff0003u) == 0x00030000u;
            hdr[n % kKeep] = h, val[n % kKeep] = rd(i + 1), ++n;
            if (!inc && !ni && !lng) break; // not a method header: the walk lost the stream
            i += lng ? 2 + rd(i + 1) : 1 + (h >> 18 & 0x7ff);
        }
        for (uint32_t k = n > kKeep ? n - kKeep : 0; k < n; ++k)
            d.log("fifo:  header ", hdr[k % kKeep], " data ", val[k % kKeep]);
    }
    log_engine_ops(d);
    const uint32_t vm = m.rd(0x100c90);
    if (!(vm & 0x80000000u)) return;
    for (uint32_t i = 0; i < 6; ++i) {
        m.wr(0x100c90, (vm & 0x00ffffffu) | i << 24);
        d.log("fifo: vm fault ", i, " ", m.rd(0x100c94));
    }
}

} // namespace

bool fence_wait(Device& d, uint32_t seq, uint64_t timeout_ns) {
    if (d.chan.lost) return false;
    if (static_cast<int32_t>(seq - d.chan.seq) > 0) (void)fence_write(d); // a sequence number handed out ahead
    if (static_cast<int32_t>(seq - d.chan.seq_kicked) > 0) push_kick(d);
    if (fence_poll(d, seq, timeout_ns)) return true;
    const char* before = d.status;
    fifo_poll_errors(d);
    gr_poll_errors(d);
    if (d.status == before) d.fail("fifo: fence timeout");
    const Mmio& m = d.mmio;
    d.log("fifo: timeout on seq ", seq, " reached ", m.rd(userd(d, kUserdRef)));
    d.log("fifo: gp get/put ", uint64_t{m.rd(userd(d, kUserdGpGet))} << 32 | m.rd(userd(d, kUserdGpPut)));
    d.log("fifo: pgraph status ", m.rd(0x400700), " last subc/method ", m.rd(0x400704));
    // nv50_gr_intr: INTR, TRAP units, DATA_ERROR code, class; INTR 0 means a stall, not a trap
    d.log("fifo: pgraph intr ", m.rd(0x400100), " trap ", m.rd(0x400108));
    d.log("fifo: pgraph data error ", m.rd(0x400110), " class ", m.rd(0x400814) & 0xffff);
    // Unit status, 3 bits per unit, 1 = busy (g84_gr_tlb_flush): VFETCH.., TPC_RAST.., RATTR..ROP
    d.log("fifo: pgraph vstatus ", m.rd(0x400380), " ", m.rd(0x400384));
    d.log("fifo: pgraph vstatus2 ", m.rd(0x400388));
    log_stuck_entry(d);
    accel_lost(d);
    return false;
}

// Reports PFIFO errors (nv04_fifo_intr bits); recovery is not attempted, the channel is considered lost.
void fifo_poll_errors(Device& d) {
    const Mmio& m = d.mmio;
    const uint32_t stat = m.rd(0x002100) & m.rd(0x002140);
    if (!stat) return;
    if (stat & 0x00000001) d.fail("fifo: cache error (method rejected)");
    else if (stat & 0x00001000) {
        d.fail("fifo: dma pusher error");
        // NV50 DMA_PUSHER state as nv04_fifo_intr_dma_pusher reports it
        d.log("fifo: dma get ", uint64_t{m.rd(0x003328)} << 32 | m.rd(0x003244), " put ",
              uint64_t{m.rd(0x003320)} << 32 | m.rd(0x003240));
        d.log("fifo: ib get ", m.rd(0x003334), " put ", m.rd(0x003330));
        d.log("fifo: state ", m.rd(0x003228), " push ", m.rd(0x003220));
    }
    else if (stat & 0x00100000) d.fail("fifo: semaphore error");
    else if (stat & ~0x40000010u) d.fail("fifo: error interrupt");
    m.wr(0x002100, stat);
}

} // namespace fb::nvt
