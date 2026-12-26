// vrtl: 64-bit IEEE-754 double x87 FPU state for software execution on non-x86 hosts
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stdint.h>

namespace vrtl {

struct X87 {
    static constexpr uint16_t kDefaultCw = 0x037F;
    static constexpr uint16_t kExcInvalid = 1u << 0, kExcDenorm = 1u << 1, kExcZeroDiv = 1u << 2, kExcOverflow = 1u << 3, kExcUnderflow = 1u << 4, kExcPrecision = 1u << 5;
    static constexpr uint16_t kExcMask = 0x003Fu, kErrorSummary = 0x0080u, kBusy = 0x8000u;

    double st[8]{};
    uint16_t cw = kDefaultCw, sw = 0, tw = 0xFFFF;

    void reset() {
        cw = kDefaultCw, sw = 0, tw = 0xFFFF;
        for (double& v : st) v = 0.0;
    }
    uint32_t top() const { return (sw >> 11) & 7u; }
    void set_top(uint32_t t) { sw = static_cast<uint16_t>((sw & ~0x3800u) | ((t & 7u) << 11)); }
    double& reg(uint32_t i) { return st[(top() + i) & 7u]; }
    double reg(uint32_t i) const { return st[(top() + i) & 7u]; }
    void push(double v) {
        const uint32_t t = (top() - 1u) & 7u;
        set_top(t);
        st[t] = v;
        tw &= static_cast<uint16_t>(~(3u << (t * 2u)));
    }
    double pop() {
        const uint32_t t = top();
        const double v = st[t];
        tw |= static_cast<uint16_t>(3u << (t * 2u));
        set_top((t + 1u) & 7u);
        return v;
    }
    void clear_exceptions() { sw &= static_cast<uint16_t>(~(kExcMask | kErrorSummary | kBusy | 0x0040u)); }
    uint64_t mm(uint32_t i) const {
        uint64_t v = 0;
        __builtin_memcpy(&v, &st[i & 7u], sizeof(v));
        return v;
    }
    void set_mm(uint32_t i, uint64_t v) {
        __builtin_memcpy(&st[i & 7u], &v, sizeof(v));
        set_top(0);
        tw = 0;
    }
    void emms() { tw = 0xFFFF; }
    void raise(uint16_t exc) {
        sw |= exc;
        if (unmasked_error()) sw |= kErrorSummary | kBusy;
    }
    bool unmasked_error() const { return (sw & ~cw & kExcMask) != 0; }
};

} // namespace vrtl
