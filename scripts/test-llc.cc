// Host checks of architectural performance event programming
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#include "hal/common/x86_pmu.h"
#include <cassert>
#include <cstdio>
#include <map>

using namespace hal;
using namespace hal::x86;

static uint32_t features;
static uint32_t signature = 0x206A7;
static CpuidRegs pmu{0x07300403, 0, 0, 0};
static CpuidRegs cpuid(void*, uint32_t leaf, uint32_t) {
    if (leaf == 0) return {0xD, 0x756e6547, 0x6c65746e, 0x49656e69};
    if (leaf == 1) return {signature, 0, features, 1u << 5};
    if (leaf == 0xA) return pmu;
    return {};
}

constexpr uint32_t sel = 0x186, pmc = 0xC1, fixed = 0x309, fc = 0x38D, global = 0x38F;
static std::map<uint32_t, uint64_t> msrs;
static uint32_t fault, writes, ignore;
static bool read_reg(void*, uint32_t r, uint64_t* value) {
    if (r == fault) return false;
    *value = msrs.at(r);
    return true;
}

static int write_reg(uint32_t r, uint64_t value) {
    assert((r >= sel && r < sel + PmuCounters::kPorts) || r == fc || r == global);
    if (++writes == fault) return 1;
    if (r != ignore) msrs.at(r) = value;
    return 0;
}

int main() {
    PmuCounters c{};
    auto run = [&](PmuOp op) { return pmu_events(op, c, {nullptr, cpuid, read_reg}, write_reg); };
    const auto start = PmuOp::kStartLlc, stop = PmuOp::kStopLlc;
    constexpr uint64_t other = (1ULL << 32) | 5;
    const std::map<uint32_t, uint64_t> initial = {{sel, 0}, {sel + 1, 0}, {global, other},
                                                  {pmc, (1ULL << 48) - 8}, {pmc + 1, 7}};
    const auto supported = pmu;
    for (auto unsupported : {CpuidRegs{}, CpuidRegs{0x07300103, 0, 0, 0}, CpuidRegs{0x04300403, 0, 0, 0},
                             CpuidRegs{supported.a, 8, 0, 0}, CpuidRegs{supported.a, 16, 0, 0}}) {
        pmu = unsupported;
        assert(run(start) == kHwRegAbsent && !writes);
    }
    pmu = supported;
    msrs = initial;
    msrs[sel + 1] = 1;
    assert(run(start) == kHwRegBusy && !writes);
    msrs = initial;
    for (fault = 1; fault <= 3; ++fault) {
        writes = 0;
        assert(run(start) == kHwRegFault && !c.mask && msrs == initial);
    }
    fault = 0;
    assert(run(start) == kHwRegOk && run(start) == kHwRegBusy);
    assert(msrs[sel] == 0x414F2E && msrs[sel + 1] == 0x41412E && msrs[global] == (other | 3));
    msrs[pmc] = 12;
    msrs[pmc + 1] = 9;
    assert(run(PmuOp::kRead) == kHwRegOk && c.value[PmuCounters::kRefs] == 20 && c.value[PmuCounters::kMisses] == 2);
    fault = pmc;
    assert(run(PmuOp::kRead) == kHwRegFault);
    fault = 0;
    msrs[global] |= 8;
    assert(run(stop) == kHwRegOk && !c.mask && !msrs[sel] && !msrs[sel + 1] && msrs[global] == (other | 8));
    assert(run(start) == kHwRegOk && run(PmuOp::kRead) == kHwRegOk);
    assert(!c.value[PmuCounters::kRefs] && !c.value[PmuCounters::kMisses]);
    assert(run(stop) == kHwRegOk);

    // Four programmable and three fixed counters, with independent widths.
    const auto on = PmuOp::kStart, off = PmuOp::kStop;
    auto all = initial;
    all[sel + 2] = all[sel + 3] = 0;
    all[pmc + 2] = 51;
    all[pmc + 3] = 22;
    all[fc] = 0x2000;
    all[fixed] = (1ULL << 40) - 5;
    all[fixed + 1] = 4;
    all[fixed + 2] = 5;
    writes = 0;
    const CpuidRegs seven{supported.a, 0, 0, (40u << 5) | 3};
    for (auto unsupported : {supported, CpuidRegs{0x07300303, 0, 0, seven.d}, CpuidRegs{0x06300403, 0, 0, seven.d},
                             CpuidRegs{seven.a, 32, 0, seven.d}, CpuidRegs{seven.a, 64, 0, seven.d},
                             CpuidRegs{seven.a, 0, 0, seven.d - 1}, CpuidRegs{seven.a, 0, 0, 3},
                             CpuidRegs{seven.a, 0, 0, (65u << 5) | 3}}) {
        pmu = unsupported;
        assert(run(on) == kHwRegAbsent && !writes);
    }
    pmu = seven;
    for (auto busy : {sel + 2, sel + 3, fc}) {
        msrs = all;
        msrs[busy] |= 1;
        assert(run(on) == kHwRegBusy && !writes);
    }
    msrs = all;
    for (fault = 1; fault <= 6; ++fault) {
        writes = 0;
        assert(run(on) == kHwRegFault && !c.mask && msrs == all);
    }
    fault = 0;
    for (auto reg : {sel + 3, fc, global}) {
        ignore = reg;
        assert(run(on) == kHwRegFault && !c.mask && msrs == all);
    }
    ignore = 0;
    fault = fixed + 2;
    writes = 0;
    assert(run(on) == kHwRegFault && !c.mask && !writes);
    fault = 0;
    assert(run(on) == kHwRegOk && run(start) == kHwRegBusy && run(stop) == kHwRegBusy);
    assert(msrs[sel] == 0x414F2E && msrs[sel + 1] == 0x41412E && msrs[sel + 2] == 0x4100C4 &&
           msrs[sel + 3] == 0x4100C5 && msrs[fc] == 0x2222 && msrs[global] == (other | 0x70000000FULL));
    for (unsigned i = 0; i < 4; ++i) msrs[pmc + i] = (msrs[pmc + i] + 10 + i) & ((1ULL << 48) - 1);
    for (unsigned i = 0; i < 3; ++i) msrs[fixed + i] = (msrs[fixed + i] + 14 + i) & ((1ULL << 40) - 1);
    assert(run(PmuOp::kRead) == kHwRegOk);
    for (unsigned i = 0; i < PmuCounters::kProgrammable; ++i) assert(c.value[i] == 10 + i);
    for (unsigned i = 0; i < 3; ++i) assert(c.value[PmuCounters::kInstructions + i] == 14 + i);
    fault = fixed + 2;
    ++msrs[pmc];
    assert(run(PmuOp::kRead) == kHwRegFault && c.value[0] == 10);
    writes = 0;
    fault = 5;
    assert(run(off) == kHwRegFault && c.mask);
    fault = 0;
    msrs[global] |= 16;
    msrs[fc] |= 0x4000;
    assert(run(off) == kHwRegOk && !c.mask && msrs[fc] == 0x6000 && msrs[global] == (other | 16));
    for (unsigned i = 0; i < 4; ++i) assert(!msrs[sel + i]);
    assert(run(PmuOp::kRead) == kHwRegAbsent);
    // The ports group needs six selectors. All model groups keep three fixed counters.
    using Op = PmuOp;
    struct Group { Op op; uint32_t events[PmuCounters::kPorts]; };
    const Group groups[] = {
        {Op::kFrontend, {0x0280, 0x0479, 0x0879, 0x019C}},
        {Op::kMemory, {0x0151, 0x07F1, 0x0208, 0x050005A3}},
        {Op::kExecution, {0x01C2, 0x010E, 0x01A2, 0x0114}},
        {Op::kBranch, {0x01C4, 0x01C5, 0xE489, 0x8889}},
        {Op::kSimd, {0x4010, 0x1010, 0x0111, 0x0211}},
        {Op::kFp32, {0x2010, 0x4010, 0x0111, 0x01001ECA}},
        {Op::kFp64, {0x8010, 0x1010, 0x0211, 0x01001ECA}},
        {Op::kAlignment, {0x41D0, 0x42D0, 0x0203, 0x0107}},
        {Op::kRecovery, {0x02AB, 0x0100030D, 0x02C3, 0x3079}},
        {Op::kTransitions, {0x10C1, 0x20C1, 0x01001ECA, 0x08C1}},
        {Op::kPorts, {0x01A1, 0x02A1, 0x0CA1, 0x30A1, 0x40A1, 0x80A1}},
        {Op::kMlp, {0x0160, 0x01B0, 0x0148, 0x01000248}},
    };
    all[sel + 4] = all[sel + 5] = all[pmc + 4] = all[pmc + 5] = 0;
    msrs = all;
    const CpuidRegs eleven{0x07300803, 0, 0, seven.d};
    for (const auto& g : groups) {
        pmu = eleven;
        features = writes = 0;
        if (g.op == Op::kSimd || g.op == Op::kFp32 || g.op == Op::kFp64 || g.op == Op::kTransitions) {
            assert(run(g.op) == kHwRegAbsent && !writes);
            features = 1u << 28;
        }
        signature = 0x306A9;
        writes = 0;
        assert(run(g.op) == kHwRegAbsent && !writes);
        signature = 0x206A7;
        pmu = {0x07300303, 0, 0, seven.d};
        assert(run(g.op) == kHwRegAbsent && !writes);
        const bool ports = g.op == Op::kPorts;
        if (ports) {
            pmu = seven;
            assert(run(g.op) == kHwRegAbsent && !writes);
            pmu = eleven;
            msrs[sel + 5] = 1;
            assert(run(g.op) == kHwRegBusy && !writes);
            msrs[sel + 5] = 0;
        } else pmu = seven;
        fault = ports ? 6 : 3;
        assert(run(g.op) == kHwRegFault && msrs == all && !c.mask);
        fault = 0;
        assert(run(g.op) == kHwRegOk && c.group == g.op);
        assert(run(on) == kHwRegBusy && run(start) == kHwRegBusy && run(stop) == kHwRegBusy);
        for (unsigned i = 0; i < PmuCounters::selectors(g.op); ++i)
            assert(msrs[sel + i] == (0x410000 | g.events[i]));
        assert(msrs[fc] == 0x2222 && msrs[global] == (other | (ports ? 0x70000003FULL : 0x70000000FULL)));
        msrs[pmc + 5] += 9;
        msrs[fixed] += 12;
        assert(run(Op::kRead) == kHwRegOk && c.group == g.op);
        assert(c.value[PmuCounters::kInstructions] == 12 && c.value[5] == (ports ? 9 : 0));
        msrs[pmc + 5] -= 9;
        msrs[fixed] -= 12;
        assert(run(off) == kHwRegOk && msrs == all && c.group == Op::kNone);
    }
    puts("ok test-llc");
}
