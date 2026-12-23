// Host checks of architectural last-level cache event programming
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#include "hal/common/x86_llc.h"
#include <cassert>
#include <cstdio>
#include <map>

using namespace hal;
using namespace hal::x86;

static CpuidRegs pmu{0x07300403, 0, 0, 0};
static CpuidRegs cpuid(void*, uint32_t leaf, uint32_t) {
    if (leaf == 0) return {0xD, 0x756e6547, 0x6c65746e, 0x49656e69};
    if (leaf == 1) return {0x206A7, 0, 0, 1u << 5};
    if (leaf == 0xA) return pmu;
    return {};
}

constexpr uint32_t sel = 0x186, pmc = 0xC1, global = 0x38F;
static std::map<uint32_t, uint64_t> msrs;
static uint32_t fault, writes;
static bool read_reg(void*, uint32_t r, uint64_t* value) {
    if (r == fault) return false;
    *value = msrs.at(r);
    return true;
}

static int write_reg(uint32_t r, uint64_t value) {
    assert(r == sel || r == sel + 1 || r == global);
    if (++writes == fault) return 1;
    msrs.at(r) = value;
    return 0;
}

int main() {
    LlcCounters c{};
    auto run = [&](LlcOp op) { return llc_events(op, c, {nullptr, cpuid, read_reg}, write_reg); };
    const auto start = LlcOp::kStart, stop = LlcOp::kStop;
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
    assert(run(LlcOp::kRead) == kHwRegOk && c.refs == 20 && c.misses == 2);
    fault = pmc;
    assert(run(LlcOp::kRead) == kHwRegFault);
    fault = 0;
    msrs[global] |= 8;
    assert(run(stop) == kHwRegOk && !c.mask && !msrs[sel] && !msrs[sel + 1] && msrs[global] == (other | 8));
    assert(run(start) == kHwRegOk && run(LlcOp::kRead) == kHwRegOk && !c.refs && !c.misses);
    assert(run(stop) == kHwRegOk);
    puts("ok test-llc");
}
