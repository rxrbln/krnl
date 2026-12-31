// vrtl: the platform-level interrupt controller of a RISC-V machine
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "plic.h"

#include "hw/riscv_plic.h"

namespace vrtl::riscv {

using namespace hw::plic;

// A level-sensitive gateway: a source is pending again once its handler has completed it and the line is still high.
void Plic::set_level(uint32_t source, bool on) {
    const uint64_t bit = uint64_t{1} << source;
    _level = on ? _level | bit : _level & ~bit;
    if (on && !(_claimed & bit)) _pending |= bit;
}

uint32_t Plic::best(const Context& c) const {
    uint32_t found = 0;
    for (uint64_t left = _pending & c.enabled; left; left &= left - 1u) {
        const uint32_t source = static_cast<uint32_t>(__builtin_ctzll(left));
        if (_priority[source] > c.threshold && _priority[source] > _priority[found]) found = source;
    }
    return found;
}

bool Plic::output(uint32_t context) const { return best(_contexts[context]) != 0; }

void Plic::io(uint32_t at, bool in, uint32_t& v) {
    if (in) v = 0;
    const uint32_t word = at / 4u;
    if (at < kPending) {
        if (word == 0 || word >= kSources) return;
        if (in) v = _priority[word];
        else _priority[word] = v & kMaxPriority;
    } else if (at < kEnable) {
        if (in && word - kPending / 4u < 2) v = static_cast<uint32_t>(_pending >> (word - kPending / 4u) * 32u);
    } else if (at < kContext) {
        const uint32_t context = (at - kEnable) / kEnablePerContext, half = (at - kEnable) % kEnablePerContext / 4u;
        if (context >= _contexts.size() || half >= 2) return;
        uint64_t& enabled = _contexts[context].enabled;
        if (in) v = static_cast<uint32_t>(enabled >> half * 32u);
        else enabled = ((enabled & ~(uint64_t{0xFFFFFFFF} << half * 32u)) | uint64_t{v} << half * 32u) & ~uint64_t{1};
    } else {
        const uint32_t context = (at - kContext) / kPerContext, reg = (at - kContext) % kPerContext;
        if (context >= _contexts.size()) return;
        Context& c = _contexts[context];
        if (reg == kThreshold) {
            if (in) v = c.threshold;
            else c.threshold = v & kMaxPriority;
        } else if (reg == kClaim && in) {
            v = best(c);
            _pending &= ~(uint64_t{1} << v);
            if (v) _claimed |= uint64_t{1} << v;
        } else if (reg == kClaim && v && v < kSources) {
            const uint64_t bit = uint64_t{1} << v;
            _claimed &= ~bit;
            if (_level & bit) _pending |= bit;
        }
    }
}

} // namespace vrtl::riscv
