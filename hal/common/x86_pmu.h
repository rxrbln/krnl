// Intel performance events, Intel SDM vol. 3, Performance Monitoring
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#pragma once

#include "x86_hwreg.h"

namespace hal::x86 {

// Count user execution only. Never write the counters, measure deltas modulo each bank's width.
inline int32_t pmu_events(PmuOp op, PmuCounters& c, const CpuidSource& src, int (*write)(uint32_t, uint64_t)) {
    using P = PmuCounters;
    constexpr uint32_t sel = 0x186, pmc = 0xC1, fixed = 0x309, fixed_ctrl = 0x38D, global = 0x38F;
    constexpr uint64_t user = (1u << 22) | (1u << 16);
    using Op = PmuOp;
    // Intel perfmon SNB/events/sandybridge_core.json. Bits 31:24 hold the counter mask.
    using Events = uint32_t[P::kProgrammable];
    static constexpr Events general = {0x4F2E, 0x412E, 0x00C4, 0x00C5};
    static constexpr Events frontend = {0x0280, 0x0479, 0x0879, 0x019C};
    static constexpr Events memory = {0x0151, 0x07F1, 0x0208, 0x050005A3};
    static constexpr Events execution = {0x01C2, 0x010E, 0x01A2, 0x0114};
    static constexpr Events branch = {0x01C4, 0x01C5, 0xE489, 0x8889};
    // Issued FP uops by width. The final precision-specific slot counts FP assist cycles (CMASK=1).
    static constexpr Events simd = {0x4010, 0x1010, 0x0111, 0x0211};
    static constexpr Events fp32 = {0x2010, 0x4010, 0x0111, 0x01001ECA};
    static constexpr Events fp64 = {0x8010, 0x1010, 0x0211, 0x01001ECA};
    static constexpr Events alignment = {0x41D0, 0x42D0, 0x0203, 0x0107};
    static constexpr Events recovery = {0x02AB, 0x0100030D, 0x02C3, 0x3079};
    static constexpr Events transitions = {0x10C1, 0x20C1, 0x01001ECA, 0x08C1};
    static constexpr uint32_t ports[P::kPorts] = {0x01A1, 0x02A1, 0x0CA1, 0x30A1, 0x40A1, 0x80A1};
    // L1D_PEND_MISS.PENDING is restricted to PMC2.
    static constexpr Events mlp = {0x0160, 0x01B0, 0x0148, 0x01000248};
    const uint32_t* events = general;
    switch (op) {
        case Op::kFrontend:    events = frontend; break;
        case Op::kMemory:      events = memory; break;
        case Op::kExecution:   events = execution; break;
        case Op::kBranch:      events = branch; break;
        case Op::kSimd:        events = simd; break;
        case Op::kFp32:        events = fp32; break;
        case Op::kFp64:        events = fp64; break;
        case Op::kAlignment:   events = alignment; break;
        case Op::kRecovery:    events = recovery; break;
        case Op::kTransitions: events = transitions; break;
        case Op::kPorts:       events = ports; break;
        case Op::kMlp:         events = mlp; break;
        default: break;
    }
    const bool model = events != general;
    const bool start = model || op == Op::kStart || op == Op::kStartLlc;
    const bool full = start ? op != Op::kStartLlc : c.fixed_mask != 0;
    const unsigned n = P::selectors(start ? op : c.group);
    auto read = [&](uint32_t reg, uint64_t& v) { return src.rdmsr(src.ctx, reg, &v); };
    auto sample = [&](uint64_t* values) {
        for (unsigned i = 0; i < n; ++i)
            if (!read(pmc + i, values[i])) return false;
        if (full)
            for (unsigned i = P::kInstructions; i < P::kCount; ++i)
                if (!read(fixed + (i - P::kInstructions), values[i])) return false;
        return true;
    };
    auto release = [&]() {
        uint64_t ctrl;
        bool ok = true;
        for (unsigned i = 0; i < n; ++i)
            if (write(sel + i, 0)) ok = false;
        if (full && (!read(fixed_ctrl, ctrl) || write(fixed_ctrl, ctrl & ~0x222ULL))) ok = false;
        if (c.added && (!read(global, ctrl) || write(global, ctrl & ~c.added))) ok = false;
        if (ok) c = {};
        return ok;
    };
    if (start) {
        if (c.mask) return kHwRegBusy;
        const CpuIdent id = identify(src);
        if (id.vendor != Vendor::kIntel || id.max_leaf < 0xA || !(id.leaf1_edx & (1u << 5))) return kHwRegAbsent;
        if (model && (id.family != 6 || id.model != 0x2A)) return kHwRegAbsent;
        if ((op == Op::kSimd || op == Op::kFp32 || op == Op::kFp64 || op == Op::kTransitions) && !(id.leaf1_ecx & (1u << 28)))
            return kHwRegAbsent;
        const CpuidRegs p = src.cpuid(src.ctx, 0xA, 0);
        const unsigned width = (p.a >> 16) & 255, fw = (p.d >> 5) & 255;
        const unsigned required = model ? 3 : full ? 7 : 5;
        if ((p.a & 255) < 2 || ((p.a >> 8) & 255) < n || !width || width > 64 ||
            (p.a >> 24) < required || (p.b & (model ? 7 : full ? 0x7F : 0x18))) return kHwRegAbsent;
        if (full && ((p.d & 31) < 3 || !fw || fw > 64)) return kHwRegAbsent;

        uint64_t v, ctrl, fc = 0;
        for (unsigned i = 0; i < n; ++i) {
            if (!read(sel + i, v)) return kHwRegFault;
            if (v) return kHwRegBusy;
        }
        if (full) {
            if (!read(fixed_ctrl, fc)) return kHwRegFault;
            if (fc & 0xFFF) return kHwRegBusy;
        }
        if (!read(global, ctrl) || !sample(c.base)) return kHwRegFault;
        const uint64_t enable = ((1ULL << n) - 1) | (full ? 0x700000000ULL : 0);
        c.group = op;
        c.mask = ~uint64_t{0} >> (64 - width);
        c.fixed_mask = full ? ~uint64_t{0} >> (64 - fw) : 0;
        c.added = ~ctrl & enable;
        auto program = [&]() {
            for (unsigned i = 0; i < n; ++i)
                if (write(sel + i, user | events[i]) || !read(sel + i, v) || v != (user | events[i])) return false;
            if (full && (write(fixed_ctrl, fc | 0x222) || !read(fixed_ctrl, v) || v != (fc | 0x222))) return false;
            if (c.added && write(global, ctrl | enable)) return false;
            return read(global, v) && (v & enable) == enable;
        };
        if (!program()) {
            release();
            c = {};
            return kHwRegFault;
        }
        return kHwRegOk;
    }
    if (!c.mask) return kHwRegAbsent;
    if (op == PmuOp::kStop || op == PmuOp::kStopLlc) {
        if (full != (op == PmuOp::kStop)) return kHwRegBusy;
        return release() ? kHwRegOk : kHwRegFault;
    }
    if (op != PmuOp::kRead) return kHwRegDenied;
    uint64_t now[P::kCount];
    if (!sample(now)) return kHwRegFault;
    for (unsigned i = 0; i < n; ++i)
        c.value[i] = (now[i] - c.base[i]) & c.mask;
    if (full)
        for (unsigned i = P::kInstructions; i < P::kCount; ++i)
            c.value[i] = (now[i] - c.base[i]) & c.fixed_mask;
    return kHwRegOk;
}

inline int32_t pmu_op(PmuOp op, PmuCounters& c) {
    return pmu_events(op, c, native_source(), hal_wrmsr_safe);
}

} // namespace hal::x86
