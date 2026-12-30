// PS3 RSX channel on the HAL's LV1 context: push ring in the XDR pool, FIFO setup, 3D + M2MF fences, M2MF copies,
// 3D solid fills, NV40/RSX 3D traits, register-page error recovery and system memory in the XDR pool
// Channel, transfer and error parts of René's ps3rsx DRM driver (ps3rsx_chan.c, ps3rsx_xfer.c, ps3rsx_error.c)
// on nv-common/nv04_chan.h and nv-common/nv40_3d.h
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "common/hwio.h"
#include "drivers/nv-common/nv04_chan.h"
#include "drivers/sony-rsx/rsx_dev.h"

namespace fb::rsx {

// dma_control words and LV1 objects of every context [ps3rsx_drv.h:121-165, docs/fifo-and-objects.md]
constexpr uint32_t kFifoPut = 0x40, kFifoGet = 0x44, kFifoRef = 0x48;
constexpr uint32_t kHandleDmaVram = 0xfeed0000, kHandleDmaXdr = 0xfeed0001, kHandleSwDriver = 0xcafebabe;
constexpr uint32_t kHandle3d = 0x31337000;      // NV4097 Curie 3D object
constexpr uint32_t kHandleM2mf = 0x3137c0de;    // NV0039 M2MF object
constexpr uint32_t kHandleDmaSem = 0x66606660;  // 3D semaphore DMA covering reports + 0x0000 (4 KiB)
constexpr uint32_t kHandleDmaReport = 0x66626660; // query report DMA covering reports + 0x1400 (32 KiB)
constexpr uint32_t kAttrFifoSetup = 0x001, kAttrFifoContinue = 0x003, kAttrGraphResume = 0x201;
constexpr uint32_t kRingBytes = 64u << 10;
constexpr uint32_t kFifoAddrLimit = 0x20000000; // jump and call offsets have 29 bits

constexpr uint32_t kSubcSw = 0, kSubcXfer = 6; // kSc3d = 7 (nv04_chan.h); Mesa nv30 never binds 6
constexpr uint32_t kMthdReference = 0x0050;
constexpr uint32_t kM2mfNop = 0x0100, kM2mfNotify = 0x0104, kM2mfDmaNotify = 0x0180, kM2mfOffsetIn = 0x030c;
// reports area layout (rpcs3 RsxReports, ps3rsx_drv.h:150-165): semaphores [0, 0x1000), notifiers [0x1000, 0x1400),
// reports [0x1400, 0x9400)
constexpr uint32_t kSemStride = 16, kSemSlots = 0x1000 / kSemStride, kSemFenceOff = (kSemSlots - 1) * kSemStride;
constexpr uint32_t kNotifyBase = 0x1000, kNotifyStride = 0x40, kNotifyHandle = 0x66604200, kNotifyCount = 8;
constexpr uint32_t kReportBase = 0x1400, kReportBytes = 0x8000;
constexpr uint32_t kM2mfMaxLines = 2047, kM2mfMaxPitch = 0x7fff;
constexpr uint32_t kFenceWaitMs = 2000;

// nv04_chan.h hooks
inline uint32_t ring_get(RsxDev* d) {
    const uint32_t get = rd_be32(d->dma_control, kFifoGet) - d->ring_gpu;
    if (get < d->ring_dw * 4) d->last_get = get / 4; // inside a CALLed buffer the last ring position bounds it
    return d->last_get;
}
inline void ring_put(RsxDev* d, uint32_t words) {
    usr::io_mb(); // the ring is coherent XDR: ordering only
    wr_be32(d->dma_control, kFifoPut, d->ring_gpu + words * 4);
    d->put = words, ++d->kicks;
}
inline void ring_word(RsxDev* d, uint32_t v) {
    d->ring_cpu[d->cur++] = abi::cpu_to_be32(v);
    ++d->words;
}
inline uint32_t ring_words(const RsxDev* d) { return d->ring_dw - 1; }
inline uint32_t ring_base(const RsxDev* d) { return d->ring_gpu; }
inline uint64_t now_us(RsxDev* d) { return d->ring ? usr::clock_us(*d->ring) : 0; }
inline void sleep_ms(RsxDev* d, uint32_t ms) {
    if (d->ring) usr::sleep_ms(*d->ring, ms);
}
inline void lockup(RsxDev* d, const char* where) {
    ++d->lockups;
    d->dead = d->base.hw_lost = true;
    if (d->ring)
        usr::KlogLine(*d->ring).s("sony-rsx: channel lockup ").s(where).s(": GET ").x(rd_be32(d->dma_control, kFifoGet))
            .s(" PUT ").x(d->ring_gpu + d->put * 4).s(" REF ").x(rd_be32(d->dma_control, kFifoRef));
}
inline uint64_t vram_usable(const RsxDev* d) { return d->base.vram_bytes; }

// nv40_3d.h / nv40_pipe.h hooks and RSX property traits (found by ADL)
inline bool curie(const RsxDev*) { return true; } // RSX is a G70 (NV47) derivative, class 0x4097
inline uint32_t obj_3d(const RsxDev*) { return kHandle3d; }
inline uint32_t dma_vram(const RsxDev*) { return kHandleDmaVram; }
inline uint32_t dma_gart(const RsxDev*) { return kHandleDmaXdr; }
inline uint32_t dma_sem(const RsxDev*) { return kHandleDmaSem; }
inline bool gpu_big_endian(const RsxDev*) { return true; }
inline bool vertex_fetch_be(const RsxDev*) { return true; }
inline bool rt_r8_as_b8(const RsxDev*) { return true; }
inline bool no_rt_broadcast(const RsxDev*) { return true; }
inline bool vp_psize_params(const RsxDev*) { return true; }
inline bool z16_reads_x16(const RsxDev*) { return true; }
inline bool stipple_rsx(const RsxDev*) { return true; }
inline bool identity_remap(const RsxDev*) { return true; }
inline bool x16_unsigned(const RsxDev*) { return true; }
inline bool in_gart(const RsxDev* d, uint64_t off) { return d->xdr && off >= d->sys_base; }
inline bool gart_addr(const RsxDev* d, uint64_t off, uint64_t bytes, uint32_t& io) {
    const uint64_t lo = d->sys_base + kRingBytes, hi = d->sys_base + d->xdr_size;
    if (!d->xdr || off < lo || off > hi || bytes > hi - off) return false;
    io = static_cast<uint32_t>(d->ring_gpu + (off - d->sys_base));
    return true;
}
inline volatile uint8_t* vram_cpu(RsxDev* d, uint32_t off) {
    if (d->xdr && off >= d->sys_base + kRingBytes && off < d->sys_base + d->xdr_size)
        return d->xdr + (off - d->sys_base);
    return reinterpret_cast<volatile uint8_t*>(d->vram + off);
}
inline void fp_arena(const RsxDev* d, uint32_t& off, uint32_t& bytes) {
    off = d->fp_off;
    bytes = d->fp_off ? kFpArenaBytes : 0u;
}
inline bool query_area(const RsxDev* d, uint32_t& dma, uint32_t& off, uint32_t& bytes) {
    if (!d->reports || d->reports_size < kReportBase + 16) return false;
    const uint32_t avail = d->reports_size - kReportBase;
    dma = kHandleDmaReport;
    off = kReportBase;
    bytes = (avail < kReportBytes ? avail : kReportBytes) & ~15u;
    return bytes != 0;
}
inline volatile uint8_t* query_cpu(RsxDev* d, uint32_t off) { return d->reports + off; }

// GPU register pages (ps3rsx_error.c:114-137): device id order of the HAL's regions 5-7, interrupt enable register,
// LV1's boot value of it and the minimum mapped size covering the registers we read/write
constexpr uint32_t kPgraphIntr = 0x0100, kPgraphIntrError = 0x00100000, kPgraphFifo = 0x0720;
constexpr uint32_t kPfifoDmaMode = 0x0504, kPfifoCache1Push0 = 0x1200, kPfifoCache1Push1 = 0x1204, kPfifoCache1Put = 0x1210;
constexpr uint32_t kPfifoCache1Pull0 = 0x1250, kPfifoCache1Get = 0x1270, kPbusIntr = 0x0100;
constexpr uint32_t kTrapDrainMax = 4096, kFifoContinueMax = 256;
struct RegsDesc {
    uint32_t region, intr_en, boot, min_size;
};
constexpr RegsDesc kRegsDesc[kRegsCount] = {
    {kRegionPgraph, 0x013c, 0xffffffff, kPgraphFifo + 4},
    {kRegionPfifo, 0x0140, 0x017d1111, kPfifoCache1Get + 4},
    {kRegionPbus, 0x0140, 0xfffbffef, 0x0144},
};

// Every LV1 error report clears the interrupt enables and only LV1's boot init sets them (ps3rsx_regs_init)
inline void regs_init(RsxDev& d) {
    for (uint32_t i = 0; i < kRegsCount; ++i) {
        d.regs[i] = map_region(d, static_cast<Region>(kRegsDesc[i].region), kRegsDesc[i].min_size);
        if (!d.regs[i]) {
            for (auto& r : d.regs) r = nullptr;
            return;
        }
        const uint32_t en = rd_be32(d.regs[i], kRegsDesc[i].intr_en);
        d.intr_en[i] = en ? en : kRegsDesc[i].boot; // zero after an error under an earlier instance
    }
}

// LV1 clears a faulting channel's DMA mode bit and does not set it again when the number is reused
inline void regs_chan_enable(RsxDev& d) {
    volatile uint8_t* fifo = d.regs[kRegsPfifo];
    if (fifo && d.hw_channel < 32) wr_be32(fifo, kPfifoDmaMode, rd_be32(fifo, kPfifoDmaMode) | 1u << d.hw_channel);
}

// Disables a foreign faulting channel (e.g. from an earlier instance) so resuming does not fault again (ps3rsx_regs_chan_disable)
inline void regs_chan_disable(RsxDev& d, uint32_t ch) {
    volatile uint8_t* fifo = d.regs[kRegsPfifo];
    if (fifo && ch < 32) wr_be32(fifo, kPfifoDmaMode, rd_be32(fifo, kPfifoDmaMode) & ~(1u << ch));
}

// A paused FIFO has CACHE1 PUSH0 or PULL0 bit 0 clear, which a continue sets; true if it was stopped (ps3rsx_fifo_unstall)
inline bool fifo_unstall(RsxDev& d) {
    volatile uint8_t* fifo = d.regs[kRegsPfifo];
    if (!fifo) return false;
    uint32_t n = 0;
    for (; n < kFifoContinueMax && !(rd_be32(fifo, kPfifoCache1Push0) & rd_be32(fifo, kPfifoCache1Pull0) & 1); ++n)
        (void)attribute(d, kAttrFifoContinue, 0, 0);
    return n != 0;
}

// Trapped methods dropped, PGRAPH's FIFO access back, a dead channel's methods out of CACHE1, the latched IOIF error
// acknowledged, the interrupt enables restored (ps3rsx_regs_recover)
inline void regs_recover(RsxDev& d) {
    volatile uint8_t* gr = d.regs[kRegsPgraph];
    volatile uint8_t* fifo = d.regs[kRegsPfifo];
    volatile uint8_t* bus = d.regs[kRegsPbus];
    for (uint32_t n = 0; n < kTrapDrainMax && (rd_be32(gr, kPgraphIntr) & kPgraphIntrError); ++n) {
        wr_be32(gr, kPgraphIntr, rd_be32(gr, kPgraphIntr));
        wr_be32(gr, kPgraphFifo, rd_be32(gr, kPgraphFifo) | 1);
        for (const uint64_t t = now_us(&d); d.ring && now_us(&d) - t < 10;) {}
    }
    wr_be32(gr, kPgraphFifo, rd_be32(gr, kPgraphFifo) | 1);
    const bool live = !d.dead && d.ring_cpu && (rd_be32(fifo, kPfifoCache1Push1) & 0xff) == d.hw_channel;
    if (!d.dead) regs_chan_enable(d);
    if (!live && rd_be32(fifo, kPfifoCache1Put) != rd_be32(fifo, kPfifoCache1Get)) {
        wr_be32(fifo, kPfifoCache1Pull0, 0);
        wr_be32(fifo, kPfifoCache1Get, rd_be32(fifo, kPfifoCache1Put));
        wr_be32(fifo, kPfifoCache1Pull0, 1);
    }
    wr_be32(bus, kPbusIntr, rd_be32(bus, kPbusIntr));
    const uint32_t pbus = rd_be32(bus, kPbusIntr);
    for (uint32_t i = 0; i < kRegsCount; ++i)
        wr_be32(d.regs[i], kRegsDesc[i].intr_en, d.intr_en[i] & (i == kRegsPbus ? ~pbus : ~0u));
}

// PGRAPH back on its FIFO (attribute 0x201); without the register pages one FIFO continue per error report LV1 may
// have paused it for: a continue on a running FIFO only enables it again (ps3rsx_gpu_resume)
inline void gpu_resume(RsxDev& d, uint32_t fifo_pauses) {
    if (d.regs[kRegsPgraph]) regs_recover(d);
    (void)attribute(d, kAttrGraphResume, 0, 0);
    if (d.regs[kRegsPfifo]) (void)fifo_unstall(d);
    else
        while (fifo_pauses--) (void)attribute(d, kAttrFifoContinue, 0, 0);
}

// The RSX 3D back-end semaphore release swaps bytes 0 and 2 (ps3rsx_chan.c:72, docs/spe-integration.md:18)
inline constexpr uint32_t sem_swap(uint32_t v) {
    return (v & 0xff00ff00u) | (v & 0xffu) << 16 | (v >> 16 & 0xffu);
}

// Drops cached 3D hardware state and marks in-flight occlusion queries lost after a channel reset
inline void pipe_reset(RsxDev& d) {
    nv40::PipeCtx& c = d.p3d;
    c.started = false;
    c.vp_id = 0, c.vp_known = 0;
    c.fp_last_var = nullptr, c.tex_on = 0;
    c.counting = false, c.rt_drawn = false;
    c.busy = false, c.wr_lo = ~0ull, c.wr_hi = 0;
    c.query_open = nullptr;
    for (size_t i = 0; i < c.queries.size(); ++i) c.queries[i]->lost = true;
    for (size_t i = 0; i < c.slot_used.size(); ++i) c.slot_used[i] = 0;
    for (uint32_t i = 0; i < nv40::PipeCtx::kParts; ++i) c.part_fence[i] = 0;
}

// GET = PUT = ring start, the skip words no-ops, then the SCE driver object on subchannel 0 (ps3rsx_chan_create)
inline bool chan_init(RsxDev& d) {
    uint32_t xdr_size = 0;
    volatile uint8_t* xdr = map_region(d, kRegionXdr, kRingBytes, &xdr_size);
    d.dma_control = map_region(d, kRegionDmaControl, 4096);
    d.reports = map_region(d, kRegionReports, kNotifyBase + kNotifyCount * kNotifyStride, &d.reports_size);
    if (!xdr || !d.dma_control || !d.reports || abi::kRsxIoBase + kRingBytes > kFifoAddrLimit) return false;
    d.xdr = const_cast<uint8_t*>(xdr), d.xdr_size = xdr_size;
    d.ring_cpu = reinterpret_cast<uint32_t*>(d.xdr);
    d.ring_gpu = abi::kRsxIoBase;
    d.ring_dw = kRingBytes / 4;
    for (uint32_t i = 0; i < d.ring_dw; ++i) d.ring_cpu[i] = 0;
    usr::io_mb();
    if (!attribute(d, kAttrFifoSetup, d.ring_gpu, d.ring_gpu)) return false;
    regs_chan_enable(d);
    (void)fifo_unstall(d);
    d.fence_seq = d.fence_done = rd_be32(d.dma_control, kFifoRef);
    wr_be32(d.reports, kSemFenceOff, sem_swap(d.fence_seq));
    for (uint32_t i = 0; i < kNotifyCount; ++i) d.notify_seq[i] = 0;
    d.last_get = 0, d.put = d.cur = nv04::kPushSkips, d.free = 0, d.dead = false;
    pipe_reset(d);
    nv04::push1(&d, kSubcSw, nv04::kMthdObject, kHandleSwDriver);
    nv04::push_kick(&d);
    return !d.dead;
}

// Kills a faulting channel before gpu_resume so the faulting method is not retried and CACHE1 is flushed (ps3rsx_chan_kill)
inline void chan_kill(RsxDev& d) {
    d.dead = true;
    if (d.ring_cpu) (void)attribute(d, kAttrFifoSetup, d.ring_gpu, d.ring_gpu);
}

// Revives the channel after gpu_resume with GET = PUT = ring start; prior fences count as passed and the SCE driver
// object is rebound (ps3rsx_chan_revive)
inline bool chan_reset(RsxDev& d) {
    if (!d.ring_cpu || !attribute(d, kAttrFifoSetup, d.ring_gpu, d.ring_gpu)) return false;
    regs_chan_enable(d);
    (void)fifo_unstall(d);
    d.last_get = 0, d.put = d.cur = nv04::kPushSkips, d.free = 0, d.dead = false;
    d.fence_done = d.fence_seq;
    if (d.reports) wr_be32(d.reports, kSemFenceOff, sem_swap(d.fence_seq));
    for (uint32_t i = 0; i < kNotifyCount; ++i) d.notify_seq[i] = 0;
    pipe_reset(d);
    ++d.resets;
    nv04::push1(&d, kSubcSw, nv04::kMthdObject, kHandleSwDriver);
    nv04::push_kick(&d);
    return !d.dead;
}

inline volatile uint8_t* notifier(RsxDev& d, uint32_t slot) { return d.reports + kNotifyBase + slot * kNotifyStride; }

// Done: PFIFO passed the reference, the 3D back-end released the semaphore (bytes 0 and 2 swapped) and M2MF wrote the
// fence's notifier (status word 3 = 0)
inline bool fence_passed(RsxDev& d, uint32_t seq) {
    if (d.dead || static_cast<int32_t>(d.fence_done - seq) >= 0) return true;
    if (static_cast<int32_t>(rd_be32(d.dma_control, kFifoRef) - seq) < 0) return false;
    const uint32_t sem = sem_swap(rd_be32(d.reports, kSemFenceOff));
    if (static_cast<int32_t>(sem - seq) < 0) return false;
    const uint32_t slot = seq % kNotifyCount;
    if (d.notify_seq[slot] == seq && rd_be32(notifier(d, slot), 12)) return false;
    d.fence_done = seq;
    return true;
}

inline bool fence_wait(RsxDev& d, uint32_t seq) {
    return nv04::wait_for(&d, [seq](RsxDev* x) { return fence_passed(*x, seq); }, "fence");
}

// The M2MF engine on its subchannel with notifier slot, both buffers in local memory
inline void m2mf_bind(RsxDev& d, uint32_t slot) {
    nv04::push1(&d, kSubcXfer, nv04::kMthdObject, kHandleM2mf);
    const uint32_t dma[3] = {kNotifyHandle + slot, kHandleDmaVram, kHandleDmaVram};
    nv04::push(&d, kSubcXfer, kM2mfDmaNotify, dma, 3);
}

// Orders M2MF (notifier after NOP), the 3D back end (NV4097 semaphore release into reports) and the PFIFO front end
// (NV406E reference) (ps3rsx_xfer_submit, ps3rsx_chan_fence_emit)
inline uint32_t fence_emit(RsxDev& d) {
    if (d.dead) return d.fence_seq;
    const uint32_t seq = d.fence_seq + 1, slot = seq % kNotifyCount;
    if (d.notify_seq[slot] && !fence_wait(d, d.notify_seq[slot])) return d.fence_seq;
    volatile uint8_t* n = notifier(d, slot);
    for (uint32_t i = 0; i < 4; ++i) wr_be32(n, i * 4, ~0u);
    usr::io_mb();
    m2mf_bind(d, slot);
    nv04::push1(&d, kSubcXfer, kM2mfNotify, 0);
    nv04::push1(&d, kSubcXfer, kM2mfNop, 0);
    if (!d.p3d.started) nv40::init_3d(&d), d.p3d.started = true;
    nv40::sem_release(&d, kSemFenceOff, seq);
    nv04::push1(&d, kSubcSw, kMthdReference, seq);
    nv04::push_kick(&d);
    if (d.dead) return d.fence_seq;
    d.notify_seq[slot] = seq, d.fence_seq = seq;
    return seq;
}

// Where a copy side lives for the RSX: its DMA object and the offset in it, and its bounds
struct XferSide {
    uint32_t dma;
    uint64_t start, end; // the side's first byte and end, in card offsets
    uint32_t base;       // card offset to DMA offset: added
};

// Local memory below vram_usable, or the system memory range (XDR after the ring) through the IO mapping
inline bool xfer_side(const RsxDev& d, uint64_t start, uint64_t end, XferSide& out) {
    if (end <= vram_usable(&d)) return out = {kHandleDmaVram, start, end, 0}, true;
    const uint64_t sys_lo = d.sys_base + kRingBytes, sys_hi = d.sys_base + d.xdr_size;
    if (!d.xdr || start < sys_lo || end > sys_hi) return false;
    out = {kHandleDmaXdr, start, end, static_cast<uint32_t>(d.ring_gpu - d.sys_base)};
    return true;
}

// Linear copies in local and system memory; the M2MF order within and between lines is undocumented: no overlap
inline bool m2mf_copy(RsxDev& d, const Area& dst, const Area& src, uint32_t w, uint32_t h, uint32_t bytes) {
    if (d.dead || !w || !h || !d.ring_cpu || dst.pitch > kM2mfMaxPitch || src.pitch > kM2mfMaxPitch) return false;
    const uint64_t line = uint64_t{w} * bytes;
    const uint64_t s0 = src.off + uint64_t{src.y} * src.pitch + uint64_t{src.x} * bytes;
    const uint64_t d0 = dst.off + uint64_t{dst.y} * dst.pitch + uint64_t{dst.x} * bytes;
    const uint64_t s_end = s0 + uint64_t{h - 1} * src.pitch + line, d_end = d0 + uint64_t{h - 1} * dst.pitch + line;
    XferSide in{}, out{};
    if (line > dst.pitch || line > src.pitch || !xfer_side(d, s0, s_end, in) || !xfer_side(d, d0, d_end, out)) return false;
    if (d0 < s_end && s0 < d_end) return false;
    nv04::push1(&d, kSubcXfer, nv04::kMthdObject, kHandleM2mf);
    const uint32_t dma[3] = {kNotifyHandle + (d.fence_seq + 1) % kNotifyCount, in.dma, out.dma};
    nv04::push(&d, kSubcXfer, kM2mfDmaNotify, dma, 3);
    for (uint32_t y = 0; y < h;) {
        const uint32_t n = h - y < kM2mfMaxLines ? h - y : kM2mfMaxLines;
        const uint32_t v[8] = {static_cast<uint32_t>(s0 + uint64_t{y} * src.pitch + in.base),
                               static_cast<uint32_t>(d0 + uint64_t{y} * dst.pitch + out.base),
                               src.pitch, dst.pitch, static_cast<uint32_t>(line), n, 1u << 8 | 1u, 0};
        nv04::push(&d, kSubcXfer, kM2mfOffsetIn, v, 8);
        y += n;
    }
    d.p3d.busy = true;
    nv04::push_kick(&d);
    ++d.copies;
    return !d.dead;
}

// Hardware 2D solid fill of 1, 2 or 4 byte linear surfaces in local VRAM via NV4097 CLEAR_BUFFERS (LV1 provides no
// NV04 GDI/Pattern 2D fill object): 64-byte pitch multiple, chunked by 4096 rows when taller
inline bool fill_area(RsxDev& d, const Area& dst, uint32_t w, uint32_t h, uint32_t bytes, uint32_t pixel) {
    if (d.dead || !w || !h || !d.ring_cpu || (bytes != 1 && bytes != 2 && bytes != 4)) return false;
    if (!dst.pitch || (dst.pitch & 63) || dst.pitch > 0xffc0 || (dst.off % bytes)) return false;
    const uint64_t base0 = (dst.off & ~uint64_t{63}) + uint64_t{dst.y} * dst.pitch;
    const uint32_t x = dst.x + static_cast<uint32_t>((dst.off & 63u) / bytes);
    const uint32_t rt_w = x + w;
    if (rt_w > nv40::kMaxTexSize || uint64_t{rt_w} * bytes > dst.pitch) return false;
    const uint64_t end = base0 + uint64_t{h - 1} * dst.pitch + uint64_t{rt_w} * bytes;
    if (end > vram_usable(&d) || base0 > 0xffffffffu) return false;
    if (!d.p3d.started) nv40::init_3d(&d), d.p3d.started = true;
    const uint32_t fmt = bytes == 4 ? nv40::kRtA8R8G8B8 : bytes == 2 ? nv40::kRtR5G6B5 : nv40::kRtB8;
    const uint32_t buffers = bytes == 1 ? nv40::kClearB : nv40::kClearRgba;
    const uint32_t color = bytes == 4 ? pixel : bytes == 2 ? (pixel & 0xffffu) : (pixel & 0xffu);
    for (uint32_t row = 0; row < h && !d.dead;) {
        const uint32_t n = h - row < nv40::kMaxTexSize ? h - row : nv40::kMaxTexSize;
        const uint64_t at = base0 + uint64_t{row} * dst.pitch;
        nv40::Targets t;
        t.colors = 1, t.width = rt_w, t.height = n;
        t.color[0] = {static_cast<uint32_t>(at), dst.pitch, fmt};
        nv40::change_targets(&d, t);
        nv40::set_scissor(&d, x, 0, w, n);
        nv40::m1(&d, nv40::kMultisampleControl, 0xffff0000u);
        nv40::clear(&d, buffers, color, 0);
        nv40::drew(&d);
        row += n;
    }
    if (base0 < d.p3d.wr_lo) d.p3d.wr_lo = base0;
    if (end > d.p3d.wr_hi) d.p3d.wr_hi = end;
    nv04::push_kick(&d);
    ++d.fills;
    return !d.dead;
}

// System memory for BOs in the XDR pool after the ring: zero copy, the RSX reads it coherently through the IO mapping
inline bool sys_init(RsxDev& d) {
    if (!d.xdr || d.xdr_size <= kRingBytes) return false;
    d.sys_base = (d.vram_size + 0xFFFFF) & ~uint64_t{0xFFFFF};
    if (!d.sys_heap.init(d.sys_base + kRingBytes, d.xdr_size - kRingBytes)) return false;
    d.base.sys_reach = d.xdr_size - kRingBytes;
    return true;
}

inline bool sys_take(RsxDev& d, uint64_t bytes, uint64_t& off, uint8_t*& cpu) {
    const uint64_t size = (bytes + 4095) & ~uint64_t{4095};
    if (!size || d.base.sys_used + size > d.base.sys_limit) return false;
    const uint64_t at = d.sys_heap.alloc(size, 4096);
    if (!at) return false;
    if (!d.sys_bos.push({at, size})) return d.sys_heap.release(at, size), false;
    cpu = d.xdr + (at - d.sys_base);
    for (uint64_t i = 0; i < size; ++i) cpu[i] = 0;
    d.base.sys_used += size;
    off = at;
    return true;
}

inline void sys_give(RsxDev& d, uint64_t off) {
    for (size_t i = 0; i < d.sys_bos.size(); ++i) {
        if (d.sys_bos[i].off != off) continue;
        d.sys_heap.release(off, d.sys_bos[i].size);
        d.base.sys_used -= d.sys_bos[i].size;
        d.sys_bos[i] = d.sys_bos[d.sys_bos.size() - 1];
        d.sys_bos.pop();
        return;
    }
}

inline uint8_t* sys_cpu(const RsxDev& d, uint64_t off, uint64_t bytes) {
    const uint64_t lo = d.sys_base + kRingBytes, hi = d.sys_base + d.xdr_size;
    return d.xdr && off >= lo && off <= hi && bytes <= hi - off ? d.xdr + (off - d.sys_base) : nullptr;
}

} // namespace fb::rsx
