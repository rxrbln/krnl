// Binary format for system-wide trace captures
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once
#include <stdint.h>

namespace abi {
// Native byte order, fixed widths on all targets. State 0 empty, 1 running, 2 frozen.
struct TraceHeader {
    uint32_t magic, state;
    uint64_t hz, total, lost;
};
constexpr uint32_t kTraceMagic = 0x4b545201; // KTR, version 1
enum class TraceEvent : uint8_t {
    Switch = 1, Block, Wake, Submit, Receive, Reply, Timeout, Cancel, Async, Exit, Batch,
    IrqPending, IrqConsume, PageFault, FatalFault, SwapSubmit, SwapComplete,
    Storage, Network, IdleEnter, IdleLeave, ClockBegin, ClockEnd, Marker, SlowWake, FaultFreeze, IpcSample, Resume,
    // One slice ends at ticks. Compact triples use the three payload words:
    // task/duration/instructions, cycles/ref_cycles/LLC refs, LLC misses/branches/misses.
    // Wide records carry task and a 64-bit request:value, detail 0..7 (duration first).
    PmuSlice, PmuCycles, PmuBranches, PmuWide, PmuError
};
struct TraceRecord {
    uint64_t ticks, sequence;
    uint32_t tid, request, value;
    uint16_t cpu;
    TraceEvent event;
    uint8_t detail;
};
static_assert(sizeof(TraceRecord) == 32 && sizeof(TraceHeader) == 32);
}
