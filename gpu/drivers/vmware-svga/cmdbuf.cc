// VMware SVGA3D command buffers: a ring of buffers in flight, their fences and the recovery after a refused command
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/vmware-svga/svga.h"

namespace fb::svga {
namespace {

constexpr uint32_t kRingSlots = Gb::kRingSlots;
constexpr uint32_t kSlotFirstBytes = 64u << 10;
constexpr uint32_t kCap2CbMax4Mb = 1u << 9; // S:438
constexpr uint32_t kCbMaxDefault = 512u << 10, kCbMax4Mb = 4u << 20, kDcCmdPreempt = 2; // S:254-255, S:317

uint32_t* header(CmdBuf& b) { return reinterpret_cast<uint32_t*>(b.mem.cpu); }
uint32_t status(CmdBuf& b) { return abi::le32_to_cpu(__atomic_load_n(&header(b)[kCbStatus], __ATOMIC_ACQUIRE)); }
uint32_t word(const uint32_t* w, uint32_t i) { return abi::le32_to_cpu(w[i]); }

// S:296-317 and vmwgfx_cmdbuf.c:303-318: HIGH, then LOW with the queue; QUEUE_FULL comes back at once
uint32_t send(SvgaDev& d, CmdBuf& b, uint32_t queue) {
    uint32_t* h = header(b);
    const uint64_t pa = b.mem.bus[0];
    __builtin_memset(h, 0, kCbHeaderBytes);
    ++d.gb.cb_id;
    const uint32_t v[] = {lo(d.gb.cb_id), hi(d.gb.cb_id), b.flags | kCbFlagNoIrq, b.bytes - b.start,
                          lo(pa + kCbHeaderBytes + b.start), hi(pa + kCbHeaderBytes + b.start)};
    for (uint32_t i = 0; i < 6; ++i) h[kCbIdLo + i] = abi::cpu_to_le32(v[i]);
    h[kCbDxContext] = abi::cpu_to_le32(b.cid);
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
    d.wr(kRegCommandHigh, hi(pa));
    d.wr(kRegCommandLow, lo(pa) | queue);
    return status(b);
}

// A command for the device queue (0x3f), done before it returns
bool device_command(SvgaDev& d, uint32_t id, uint32_t a, uint32_t b) {
    CmdBuf& c = d.gb.dc;
    if (!c.mem.shm && !d.sys.mem_alloc(kCbHeaderBytes + 16u, true, c.mem)) return false;
    auto* w = reinterpret_cast<uint32_t*>(c.mem.cpu + kCbHeaderBytes);
    w[0] = abi::cpu_to_le32(id), w[1] = abi::cpu_to_le32(a), w[2] = abi::cpu_to_le32(b);
    c.bytes = 12, c.start = 0, c.flags = 0, c.cid = 0;
    if (send(d, c, kCbContextDevice) != kCbStatusNone && status(c) != kCbStatusCompleted) return false;
    return d.wait_for([&] { return status(c) != kCbStatusNone; }) && status(c) == kCbStatusCompleted;
}

// Words of the command at w (n words left): SVGA3D commands carry their size (C:43), the FIFO ones of the driver not
uint32_t command_words(const uint32_t* w, uint32_t n) {
    if (!n) return 0;
    if (word(w, 0) >= kCmd3dBase) return n >= 2 ? 2u + word(w, 1) / 4u : 0u;
    switch (word(w, 0)) {
    case kCmdUpdate: return 5;
    case kCmdRectFill: return 6;
    case kCmdRectCopy: return 7;
    case kCmdFence: return 2;
    case kCmdDefineAlphaCursor: return n >= 6 ? 6u + word(w, 4) * word(w, 5) : 0u;
    case kCmdDefineCursor:
        return n >= 8 ? 8u + bitmap_words(word(w, 4), word(w, 5), word(w, 6)) + bitmap_words(word(w, 4), word(w, 5), word(w, 7)) : 0u;
    default: return 0;
    }
}

bool slot_free(const CmdBuf& b) { return b.state == CmdBuf::kFree; }

bool resend(SvgaDev& d, CmdBuf& b) {
    if (!d.wait_for([&] { return send(d, b, kCbContext0) != kCbStatusQueueFull; })) return d.gb.lost = true, false;
    b.state = CmdBuf::kSent;
    return true;
}

// vmwgfx_cmdbuf.c:515-620: the refused command is skipped; the device returns the buffers queued after it as
// PREEMPTED; the rest of the buffer and those run again, in order, once the context has been started again
bool recover(SvgaDev& d, uint32_t at) {
    Gb& g = d.gb;
    CmdBuf& bad = g.ring[at];
    const uint32_t err_off = abi::le32_to_cpu(header(bad)[kCbErrorOffset]);
    const uint32_t off = (err_off <= bad.bytes && bad.start <= bad.bytes - err_off) ? (bad.start + err_off) : bad.bytes;
    const auto* w = reinterpret_cast<const uint32_t*>(bad.mem.cpu + kCbHeaderBytes + off);
    const uint32_t left = off < bad.bytes ? (bad.bytes - off) / 4u : 0u, skip = command_words(w, left);
    ++g.errors, g.error_cmd = left ? word(w, 0) : 0;
    if (!device_command(d, kDcCmdPreempt, kCbContext0, 0)) return g.lost = true, false;
    for (uint32_t i = (at + 1) % kRingSlots; i != g.open; i = (i + 1) % kRingSlots) {
        CmdBuf& b = g.ring[i];
        if (b.state != CmdBuf::kSent) continue;
        if (!d.wait_for([&] { return status(b) != kCbStatusNone; })) return g.lost = true, false;
        if (status(b) != kCbStatusPreempted) b.state = CmdBuf::kDone;
    }
    if (!device_command(d, kDcCmdStartStopContext, 1u, kCbContext0)) return g.lost = true, false;
    bad.state = CmdBuf::kDone;
    if (skip && skip <= left && off + skip * 4u < bad.bytes) {
        bad.start = off + skip * 4u;
        if (!resend(d, bad)) return false;
    }
    for (uint32_t i = (at + 1) % kRingSlots; i != g.open; i = (i + 1) % kRingSlots)
        if (g.ring[i].state == CmdBuf::kSent && status(g.ring[i]) == kCbStatusPreempted && !resend(d, g.ring[i])) return false;
    return true;
}

// Retires the oldest buffers the device has finished, in order
void reap(SvgaDev& d) {
    Gb& g = d.gb;
    while (g.tail != g.open && !g.lost) {
        CmdBuf& b = g.ring[g.tail];
        if (b.state == CmdBuf::kQueued) return;
        if (b.state == CmdBuf::kSent) {
            const uint32_t s = status(b);
            if (s == kCbStatusNone) return;
            if (s == kCbStatusCommandError) {
                if (!recover(d, g.tail)) return;
                continue;
            }
            if (s != kCbStatusCompleted) ++g.errors, g.error_cmd = 0; // a header the device refused
        }
        b.state = CmdBuf::kFree;
        if (b.seq > g.seq_done) g.seq_done = b.seq;
        g.tail = (g.tail + 1) % kRingSlots;
    }
}

// Waits until the open slot may take new commands
bool open_ready(SvgaDev& d) {
    Gb& g = d.gb;
    CmdBuf& b = g.ring[g.open];
    if (slot_free(b)) return true;
    return d.wait_for([&] { return reap(d), slot_free(b) || g.lost; }) && !g.lost;
}

} // namespace

bool cb_init(SvgaDev& d) {
    Gb& g = d.gb;
    if (!(d.caps & kCapCommandBuffers)) return false;
    g.cb_max = (g.cap2 & kCap2CbMax4Mb) ? kCbMax4Mb : kCbMaxDefault;
    if (g.cb_max > abi::kDmaAllocMaxPages * kPage - kCbHeaderBytes) g.cb_max = abi::kDmaAllocMaxPages * kPage - kCbHeaderBytes;
    g.open = g.tail = 0, g.seq_done = g.seq_last = 1;
    if (!device_command(d, kDcCmdStartStopContext, 1u, kCbContext0)) return cb_fini(d), false; // vmwgfx_cmdbuf.c:1195-1210
    return g.cb = true;
}

void cb_fini(SvgaDev& d) {
    Gb& g = d.gb;
    if (g.cb) {
        (void)cb_idle(d);
        (void)device_command(d, kDcCmdStartStopContext, 0u, kCbContext0);
    }
    for (CmdBuf& b : g.ring) d.sys.mem_free(b.mem), b = CmdBuf{};
    d.sys.mem_free(g.dc.mem);
    g.cb = false;
}

uint32_t* cmd_space(SvgaDev& d, bool dx, uint32_t words) {
    Gb& g = d.gb;
    if (!g.cb || g.lost || words > g.cb_max / 4u) return nullptr;
    const uint32_t bytes = words * 4u;
    CmdBuf* b = &g.ring[g.open];
    const uint32_t flags = dx ? kCbFlagDxContext : 0u, cid = dx ? g.cid : 0u;
    const uint32_t cap = b->mem.bytes > kCbHeaderBytes ? b->mem.bytes - kCbHeaderBytes : 0u;
    if (b->bytes && (b->flags != flags || b->cid != cid || b->bytes > cap || bytes > cap - b->bytes)) {
        if (!cb_flush(d)) return nullptr;
        b = &g.ring[g.open];
    }
    if (!b->bytes) {
        if (!open_ready(d)) return nullptr;
        if (b->mem.bytes < kCbHeaderBytes + bytes) {
            uint32_t want = b->mem.bytes ? (b->mem.bytes - kCbHeaderBytes) * 2u : kSlotFirstBytes;
            while (want < bytes) want *= 2u;
            d.sys.mem_free(b->mem);
            if (!d.sys.mem_alloc(kCbHeaderBytes + (want < g.cb_max ? want : g.cb_max), true, b->mem)) return nullptr;
        }
        b->flags = flags, b->cid = cid, b->seq = 0, b->start = 0;
    }
    uint32_t* w = reinterpret_cast<uint32_t*>(b->mem.cpu + kCbHeaderBytes + b->bytes);
    b->bytes += bytes;
    return w;
}

bool cb_flush(SvgaDev& d) {
    Gb& g = d.gb;
    if (!g.cb || g.lost) return false;
    CmdBuf& b = g.ring[g.open];
    if (!b.bytes) return true;
    b.seq = ++g.seq_last;
    b.state = CmdBuf::kQueued;
    g.open = (g.open + 1) % kRingSlots;
    g.ring[g.open].bytes = 0;
    if (!d.wait_for([&] {
            if (send(d, b, kCbContext0) != kCbStatusQueueFull) return true;
            ++g.queue_full;
            return reap(d), g.lost;
        }) || g.lost)
        return g.lost = true, false;
    b.state = CmdBuf::kSent;
    return true;
}

bool cb_passed(SvgaDev& d, uint64_t seq) {
    if (seq <= d.gb.seq_done || d.gb.lost) return true;
    reap(d);
    return seq <= d.gb.seq_done || d.gb.lost;
}

bool cb_wait(SvgaDev& d, uint64_t seq) {
    Gb& g = d.gb;
    if (seq > g.seq_last && !cb_flush(d)) return false;
    if (!d.wait_for([&] { return cb_passed(d, seq); })) g.lost = true;
    return !g.lost;
}

bool cb_idle(SvgaDev& d) { return cb_flush(d) && cb_wait(d, d.gb.seq_last); }

uint64_t cb_fence(SvgaDev& d) {
    if (!cb_flush(d)) return 0;
    return d.gb.seq_last;
}

} // namespace fb::svga
