// Intel Xe SR-IOV VF: GuC command transport (CTB) and context submission through the PF's GuC
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
//
// A VF cannot drive the engines directly: it registers contexts with the PF's GuC and submits by publishing the ring
// tail in the LRC context image and sending H2G messages over the CTB rings (Linux xe_guc_ct.c, xe_guc_submit.c).

#include "gt.h"
#include "regs.h"

namespace fb::xe {
namespace {

using namespace reg;

constexpr uint32_t kHxgRequestMsg = kHxgTypeRequest << kHxgTypeShift, kHxgFastRequestMsg = kHxgTypeFastRequest << kHxgTypeShift;
constexpr uint32_t kHxgMsgMax = 8; // enough for every G2H event we process, longer messages are skipped

void wmb() { __atomic_thread_fence(__ATOMIC_SEQ_CST); }

volatile uint32_t* desc_word(Device& d, const Mem& m, uint32_t off) {
    return reinterpret_cast<volatile uint32_t*>(cpu_ptr(d, m.lmem + off));
}
volatile uint32_t* ring_words(Device& d, const Mem& m) {
    return reinterpret_cast<volatile uint32_t*>(cpu_ptr(d, m.lmem + kCtbBufOffset));
}

// One H2G message (h2g_write): CT header (fence, format HXG, dword count) then the HXG header and payload.
bool h2g_send(Device& d, uint32_t action, const uint32_t* data, uint32_t n) {
    const uint32_t hxg = 1 + n, full = 1 + hxg; // CT header + HXG header + payload
    if (!d.guc_ready || !n || hxg > 255) return false;
    volatile uint32_t* const desc = desc_word(d, d.guc_h2g, 0);
    volatile uint32_t* const cmds = ring_words(d, d.guc_h2g);
    uint32_t tail = d.guc_h2g_tail;
    if (tail + full > kCtbH2gDwords) { // a zero CT header is a NOP: pad to the end and wrap
        while (tail < kCtbH2gDwords) cmds[tail++] = 0;
        tail = 0;
    }
    const uint32_t fence = (d.guc_fence++ & 0x7fff) | kCtbFenceUntracked; // FAST_REQUEST replies are not tracked
    uint32_t pos = tail;
    cmds[pos++] = fence << 16 | hxg;
    cmds[pos++] = kHxgFastRequestMsg | action;
    for (uint32_t i = 0; i < n; ++i) cmds[pos++] = data[i];
    d.guc_h2g_tail = (tail + full) % kCtbH2gDwords;
    wmb();
    desc[1] = d.guc_h2g_tail;
    wmb();
    d.wr(kVfGucInterrupt, 0); // serialises the WC writes to LMEM and notifies the GuC
    return true;
}

void g2h_handle(Device& d, const uint32_t* msg, uint32_t n) {
    const uint32_t hxg = msg[1]; // msg[0] is the CT header
    const uint32_t type = (hxg >> kHxgTypeShift) & 7, action = hxg & 0xffff;
    if (type == kHxgTypeEvent) {
        if (action == kGucActionSchedContextModeDone) {
            const uint32_t id = n > 2 ? msg[2] : ~0u, state = n > 3 ? msg[3] : 0;
            if (state == kGucContextEnable) d.guc_sched_ack = id;
            d.log("guc: context ", id, state == kGucContextEnable ? " enabled" : " disabled");
        } else if (action == kGucActionTlbInvalidationDone) {
            d.guc_tlb_done = n > 2 ? msg[2] : 0;
        } else {
            d.log("guc: G2H event ", action, " len ", n - 1);
        }
    } else if (type == kHxgTypeFailure) {
        d.log("guc: H2G request failed error ", hxg & kHxgFailureError, " hint ", (hxg >> kHxgFailureHintShift) & 0xfff);
    } else if (type == kHxgTypeSuccess) {
        d.log("guc: G2H response ", hxg & kHxgData0Mask);
    } else {
        d.log("guc: G2H unexpected type ", type, " action ", action);
    }
}

bool self_cfg(Device& d, uint32_t key, uint32_t len, uint64_t val) {
    const uint32_t req[4] = {kHxgRequestMsg | kGucActionSelfCfg, key << 16 | len, static_cast<uint32_t>(val),
                             static_cast<uint32_t>(val >> 32)};
    uint32_t resp[4]{};
    // guc_self_cfg(): DATA0 is 1 when accepted, 0 for an unknown key
    return vf_guc_mmio_send(d, req, 4, resp) && (resp[0] & kHxgData0Mask) == 1;
}

bool control_ctb(Device& d, bool enable) {
    const uint32_t req[2] = {kHxgRequestMsg | kGucActionControlCtb, enable ? 1u : 0u};
    uint32_t resp[4]{};
    return vf_guc_mmio_send(d, req, 2, resp) && (resp[0] & kHxgData0Mask) == 0;
}

} // namespace

// Allocate the H2G/G2H CTB buffers in the GGTT, let the GuC find them and enable the channel (xe_guc_ct.c).
bool guc_ctb_init(Device& d) {
    d.guc_h2g = lmem_alloc(d, kCtbBufOffset + kCtbH2gDwords * 4, kPage, true);
    d.guc_g2h = lmem_alloc(d, kCtbBufOffset + kCtbG2hDwords * 4, kPage, true);
    if (!d.guc_h2g || !d.guc_g2h) return d.fail("guc: CTB allocation failed");
    if (!ggtt_map(d, d.guc_h2g, kPage) || !ggtt_map(d, d.guc_g2h, kPage)) return d.fail("guc: CTB GGTT mapping failed");
    Mem* const bufs[2] = {&d.guc_h2g, &d.guc_g2h};
    for (Mem* m : bufs) {
        volatile uint32_t* p = reinterpret_cast<volatile uint32_t*>(cpu_ptr(d, m->lmem));
        for (uint64_t i = 0; i < m->size / 4; ++i) p[i] = 0;
    }
    d.guc_h2g_tail = d.guc_g2h_head = 0;
    const uint64_t h2g = d.guc_h2g.gtt, g2h = d.guc_g2h.gtt;
    const bool ok = self_cfg(d, kKlvSelfCfgH2gCtbDesc, 2, h2g) &&
                    self_cfg(d, kKlvSelfCfgH2gCtbAddr, 2, h2g + kCtbBufOffset) &&
                    self_cfg(d, kKlvSelfCfgH2gCtbSize, 1, kCtbH2gDwords * 4) &&
                    self_cfg(d, kKlvSelfCfgG2hCtbDesc, 2, g2h + kCtbDescSize) &&
                    self_cfg(d, kKlvSelfCfgG2hCtbAddr, 2, g2h + kCtbBufOffset) &&
                    self_cfg(d, kKlvSelfCfgG2hCtbSize, 1, kCtbG2hDwords * 4);
    if (!ok) return d.fail("guc: CTB self-configuration failed");
    if (!control_ctb(d, true)) return d.fail("guc: CTB enable failed");
    d.guc_ready = true;
    d.log("guc: CTB h2g ", h2g, " g2h ", g2h);
    // GuC must see the GGTT mappings written before the channel came up (and this exercises the channel end to end)
    return guc_tlb_invalidate(d, kGucTlbInvalGuc) || false;
}

// A TLB invalidation request is acknowledged by a TLB_INVALIDATION_DONE G2H event carrying its seqno
// (xe_guc_tlb_inval.c): FULL drains the engine TLBs of this VF, GUC the GGTT lookups the GuC itself does.
bool guc_tlb_invalidate(Device& d, uint32_t type) {
    if (!d.guc_ready) return true;
    const uint32_t seqno = ++d.guc_tlb_seqno;
    const uint32_t data[2] = {seqno, type | kGucTlbInvalFlushCache};
    if (!h2g_send(d, kGucActionTlbInvalidation, data, 2)) return false;
    return d.wait_for([&] { guc_poll(d); return d.guc_tlb_done == seqno; }, 1000000) ||
           d.fail("guc: TLB invalidation timeout");
}

// Register the context with the GuC, set its scheduling policies and enable it (xe_guc_submit.c register_exec_queue,
// init_policies, enable_scheduling). The engine restores the ring state from the LRC context image.
bool guc_context_init(Device& d, Engine& e) {
    if (d.guc_next_id >= d.guc_ids) return d.fail("guc: out of context ids");
    e.guc_id = d.guc_next_id++;
    const uint64_t desc = (e.lrc.gtt & ~uint64_t{kPage - 1}) | kLrcDescValid | kLrcDescAddr64 | kLrcDescPrivilege;
    const uint32_t reg[11] = {
        kGucCtxFlagKmd,                                              // flags: KMD, GUC_CONTEXT_NORMAL
        e.guc_id,                                                    // context index
        e.kind == EngineKind::kRender ? kGucClassRender : kGucClassBlitter, // engine class
        1,                                                           // engine submit mask: instance 0
        0, 0, 0, 0, 0,                                               // WQ descriptor/base/size: unused for a single LRC
        static_cast<uint32_t>(desc), static_cast<uint32_t>(desc >> 32), // LRC (context descriptor) address
    };
    if (!h2g_send(d, kGucActionRegisterContext, reg, 11)) return d.fail("guc: context registration failed");
    // KMD normal priority, 1 ms timeslice, 640 ms preemption timeout (xe_hw_engine.c defaults)
    const uint32_t pol[9] = {
        e.guc_id,
        kGucKlvSchedulingPriority << 16 | 1, kGucClientPriorityKmdNormal,
        kGucKlvExecutionQuantum << 16 | 1, 1000,
        kGucKlvPreemptionTimeout << 16 | 1, 640 * 1000,
        kGucKlvSlpmGtFrequency << 16 | 1, 0,
    };
    if (!h2g_send(d, kGucActionUpdateContextPolicies, pol, 9)) return d.fail("guc: context policies failed");
    d.guc_sched_ack = 0xffffffffu;
    const uint32_t mode[2] = {e.guc_id, kGucContextEnable};
    if (!h2g_send(d, kGucActionSchedContextModeSet, mode, 2)) return d.fail("guc: context enable failed");
    if (!d.wait_for([&] { guc_poll(d); return d.guc_sched_ack == e.guc_id; }, 5000000))
        return d.fail("guc: context enable timeout");
    e.guc_enabled = true;
    d.log(e.name, ~0ull, ": GuC context ", e.guc_id);
    return true;
}

// After the ring tail was published in the LRC image: ask the GuC to schedule the context (SCHED_CONTEXT).
bool guc_submit(Device& d, Engine& e) {
    const uint32_t data = e.guc_id;
    return h2g_send(d, kGucActionSchedContext, &data, 1);
}

// Drain the G2H channel: read complete messages, handle them and advance the head in the descriptor (g2h_read).
void guc_poll(Device& d) {
    if (!d.guc_ready) return;
    volatile uint32_t* const desc = desc_word(d, d.guc_g2h, kCtbDescSize);
    const uint32_t status = desc[2];
    if (status && status != d.guc_g2h_status) {
        d.guc_g2h_status = status;
        d.log("guc: G2H status ", status);
    }
    const uint32_t tail = desc[1];
    if (tail >= kCtbG2hDwords) return;
    volatile uint32_t* const cmds = ring_words(d, d.guc_g2h);
    while (d.guc_g2h_head != tail) {
        uint32_t head = d.guc_g2h_head;
        const uint32_t total = (cmds[head] & 0xff) + 1; // CT header + HXG dwords
        uint32_t msg[kHxgMsgMax], n = 0;
        while (n < total && n < kHxgMsgMax) {
            msg[n++] = cmds[head];
            if (++head == kCtbG2hDwords) head = 0;
        }
        for (uint32_t skip = total - n; skip; --skip) // longer messages: only the head offset matters here
            if (++head == kCtbG2hDwords) head = 0;
        d.guc_g2h_head = head;
        if (n >= 2) g2h_handle(d, msg, n);
    }
    desc[0] = d.guc_g2h_head;
}

} // namespace fb::xe
