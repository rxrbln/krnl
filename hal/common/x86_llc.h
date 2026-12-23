// Intel architectural last-level cache events, Intel SDM vol. 3, Performance Monitoring
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#pragma once

#include "x86_hwreg.h"

namespace hal::x86 {

// Count user requests only. Leave the PMCs untouched and subtract their initial values modulo the hardware width.
inline int32_t llc_events(LlcOp op, LlcCounters& c, const CpuidSource& src, int (*write)(uint32_t, uint64_t)) {
    constexpr uint32_t sel = 0x186, pmc = 0xC1, global = 0x38F;
    constexpr uint64_t user = (1u << 22) | (1u << 16), refs = user | 0x4F2E, misses = user | 0x412E;
    auto read = [&](uint32_t reg, uint64_t& v) { return src.rdmsr(src.ctx, reg, &v); };
    auto release = [&]() {
        uint64_t ctrl = 0;
        bool ok = write(sel, 0) == 0;
        if (write(sel + 1, 0)) ok = false;
        if (c.added && (!read(global, ctrl) || write(global, ctrl & ~c.added))) ok = false;
        if (ok) c = {};
        return ok;
    };
    if (op == LlcOp::kStart) {
        if (c.mask) return kHwRegBusy;
        const CpuIdent id = identify(src);
        if (id.vendor != Vendor::kIntel || id.max_leaf < 0xA || !(id.leaf1_edx & (1u << 5))) return kHwRegAbsent;
        const CpuidRegs p = src.cpuid(src.ctx, 0xA, 0);
        const uint32_t width = (p.a >> 16) & 255;
        if ((p.a & 255) < 2 || ((p.a >> 8) & 255) < 2 || !width || width > 64 ||
            (p.a >> 24) < 5 || (p.b & 0x18)) return kHwRegAbsent;
        uint64_t a, b, ctrl;
        if (!read(sel, a) || !read(sel + 1, b) || !read(global, ctrl)) return kHwRegFault;
        if (a || b) return kHwRegBusy;
        if (!read(pmc, c.base_refs) || !read(pmc + 1, c.base_misses)) return kHwRegFault;
        c.mask = ~uint64_t{0} >> (64 - width);
        c.added = ~ctrl & 3;
        if (write(sel, refs) || write(sel + 1, misses) || (c.added && write(global, ctrl | 3)) ||
            !read(sel, a) || !read(sel + 1, b) || a != refs || b != misses || !read(global, ctrl) || (ctrl & 3) != 3) {
            release();
            return kHwRegFault;
        }
        return kHwRegOk;
    }
    if (!c.mask) return kHwRegAbsent;
    if (op == LlcOp::kStop) return release() ? kHwRegOk : kHwRegFault;
    uint64_t a, b;
    if (!read(pmc, a) || !read(pmc + 1, b)) return kHwRegFault;
    c.refs = (a - c.base_refs) & c.mask;
    c.misses = (b - c.base_misses) & c.mask;
    return kHwRegOk;
}

inline int32_t llc_op(LlcOp op, LlcCounters& c) {
    return llc_events(op, c, native_source(), hal_wrmsr_safe);
}

} // namespace hal::x86
