// Intel Xe (DG1) GT internals: shared PPGTT, execlists engines, requests and breadcrumbs
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "drivers/intel-common/hang.h"
#include "xe.h"

namespace fb::xe {

// HWSP layout (L/gt/intel_engine.h:188-205) and the PPHWSP scratch slot (L/gt/intel_lrc.h:30-31).
inline constexpr uint32_t kHwsCsb = 0x10, kHwsCsbWrite = 0x2f, kHwsSeqno = 0x40, kCsbEntries = 12;
inline constexpr uint32_t kPphwspScratch = 0x34 * 4;

// MI commands, MI_INSTR(op, len) = op << 23 | len (L/gt/intel_gpu_commands.h).
inline constexpr uint32_t kMiBatchEnd = 0x0a << 23;
inline constexpr uint32_t kMiNoop = 0, kMiUserInterrupt = 0x01000000, kMiArbCheck = 0x02800000;
inline constexpr uint32_t kMiArbOnOff = 0x04000000, kMiLri1 = 0x11000001;
inline constexpr uint32_t kMiFlushDw = 0x13000002, kFlushStoreIndex = 1u << 21, kFlushInvalidateTlb = 1u << 18;
inline constexpr uint32_t kFlushOpStoreDw = 1u << 14, kFlushUseGtt = 1u << 2;

struct PpgttPdp;
struct PpgttPml4;

// PPGTT shared by every context; GPU VA = GGTT address of each mapping.
// DG1 is 4-level (root = L3); Battlemage is 5-level (root = L4, vm_max_level = 4).
struct Ppgtt {
    Mem root;
    PpgttPml4* l3[512]{}; // BMG: L4 entries (VA bits 56:48) -> L3 directories
    PpgttPdp* pdp[512]{}; // DG1: L3 entries (VA bits 47:39) -> PDP directories
};

enum class EngineKind : uint8_t { kRender, kCopy, kVideo };
inline constexpr uint32_t kBcsBase = 0x22000;  // BLT_RING_BASE (L/i915_reg.h:262)
inline constexpr uint32_t kVcsBase = 0x1c0000; // GEN11_BSD_RING_BASE (L/i915_reg.h:244)
inline constexpr uint32_t kVdTlbInv = 0xcedc;  // GEN12_VD_TLB_INV_CR (L/gt/intel_gt_regs.h:1048)

// One execlists engine running a single context with a ring of `ring_bytes`.
// The Gfx12 counters stand still within a primitive. Below the 5 s after which the kernel ends a server call.
inline constexpr uint32_t kHangUs = 4000000;

struct Engine {
    Device* d = nullptr;
    const char* name = "";
    EngineKind kind = EngineKind::kCopy;
    uint32_t base = 0, tlb_inv = 0, ctx_id = 1, lrc_pages = 0, ring_bytes = 0;
    const uint8_t* offsets = nullptr; // LRC image layout (set_offsets() byte code)
    Mem hwsp, ring, lrc;
    uint32_t tail = 0, seqno = 0, csb_head = kCsbEntries - 1;
    uint32_t half_seqno[2]{}, touched = 0, half = 0; // last request in each ring half, halves of the open request, half of the tail
    uint32_t done = 0; // newest seqno seen complete, saves reads over the bus
    uint32_t open = 0; // batches in the request that is not submitted yet
    uint32_t resets = 0;
    bool (*setup)(Device&) = nullptr; // first request of a new context
    intel::HangWatch watch{kHangUs};
    intel::ResetLog reset_log;
    uint32_t work = 0; // GpuWork::count
    uint32_t guc_id = 0xffffffffu; // GuC context id (VF submission)
    bool guc_enabled = false, guc_reset_seen = false;
    bool pending = false, active = false, first = true, ok = false, resetting = false;
};

// engine.cc
bool gt_init(Device& d);
bool engines_stop(Device& d);
bool sysmem_alloc(Device& d, SysMem& m, uint64_t size, gpu::RangeHeap& space);
void sysmem_free(Device& d, SysMem& m, gpu::RangeHeap& space);
bool engine_start(Device& d, Engine& e);
bool ring_begin(Engine& e, uint32_t dwords);
void ring_emit(Engine& e, uint32_t v);
void emit_request_start(Engine& e);
bool request_end(Engine& e);
// Adds a batch buffer to the open request, which runs at request_flush(), any wait or when it is full
bool request_batch(Engine& e, uint64_t va);
bool request_flush(Engine& e);
inline uint32_t request_seqno(const Engine& e) { return e.seqno + (e.open ? 1u : 0u); } // of the newest batch
bool seqno_passed(Engine& e, uint32_t s);
uint32_t seqno_done(Engine& e); // newest one seen, rarely with a read over the bus
bool engine_wait(Engine& e, uint32_t s);
bool engine_poll(Engine& e, uint32_t s); // engine_wait() without waiting: whether the request completed or is lost
bool engine_idle(Engine& e);
void engine_dump(Engine& e);
void engine_tlb_invalidate(Engine& e);
volatile uint32_t* lrc_regs(Engine& e);
volatile uint32_t* hws(Engine& e);
// Per-request overhead in dwords of emit_request_start() + request_end().
uint32_t request_overhead(const Engine& e);

// MCR registers from 12.70 on: multicast write, read of instance 0
void mcr_multicast_write(Device& d, uint32_t reg, uint32_t v);
uint32_t mcr_multicast_read(Device& d, uint32_t reg);

// mtl.cc: PAT and MOCS of 12.70
bool mtl_pat(Device& d);
bool mtl_mocs(Device& d);

// LRC state page dword indices (L/gt/intel_lrc_reg.h:14-28, 0x42 + 1 for RCS RPCS).
inline constexpr uint32_t kCtxContextControl = 0x02, kCtxRingHead = 0x04, kCtxRingTail = 0x06, kCtxRingStart = 0x08;
inline constexpr uint32_t kCtxRingCtl = 0x0a, kCtxTimestamp = 0x22, kCtxPdp0Udw = 0x30, kCtxPdp0Ldw = 0x32;
inline constexpr uint32_t kCtxRPwrClkState = 0x42, kCtxMiMode = 0x60;

} // namespace fb::xe
