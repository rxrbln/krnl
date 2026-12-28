// vrtl: 64-bit IEEE-754 double x87 FPU state for software execution on non-x86 hosts
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stdint.h>

namespace vrtl {

struct X87 {
    static constexpr uint16_t kDefaultCw = 0x037F;
    static constexpr uint16_t kExcInvalid = 1u << 0, kExcDenorm = 1u << 1, kExcZeroDiv = 1u << 2, kExcOverflow = 1u << 3, kExcUnderflow = 1u << 4, kExcPrecision = 1u << 5;
    static constexpr uint16_t kExcStack = 1u << 6, kExcMask = 0x003Fu, kErrorSummary = 0x0080u, kC1Bit = 1u << 9, kBusy = 0x8000u;

    double st[8]{};
    uint16_t cw = kDefaultCw, sw = 0, tw = 0xFFFF;

    static uint16_t tag_for(double v) {
        uint64_t bits = 0;
        __builtin_memcpy(&bits, &v, sizeof(bits));
        const uint64_t exp = (bits >> 52) & 0x7FFu;
        const uint64_t frac = bits & 0x000FFFFFFFFFFFFFull;
        if (exp == 0) return frac == 0 ? 1u : 2u; // zero : subnormal
        return exp == 0x7FFu ? 2u : 0u;           // NaN/Inf : normal
    }
    static double qnan() {
        double v = 0.0;
        const uint64_t bits = 0xFFF8000000000000ull; // x87 indefinite QNaN
        __builtin_memcpy(&v, &bits, sizeof(v));
        return v;
    }

    void reset() {
        cw = kDefaultCw, sw = 0, tw = 0xFFFF;
        for (double& v : st) v = 0.0;
    }
    uint32_t top() const { return (sw >> 11) & 7u; }
    void set_top(uint32_t t) { sw = static_cast<uint16_t>((sw & ~0x3800u) | ((t & 7u) << 11)); }
    uint32_t phys(uint32_t i) const { return (top() + i) & 7u; }
    uint16_t tag(uint32_t i) const { return static_cast<uint16_t>((tw >> (phys(i) * 2u)) & 3u); }
    bool is_empty(uint32_t i) const { return tag(i) == 3u; }
    void set_tag_phys(uint32_t p, uint16_t t) {
        const uint32_t shift = (p & 7u) * 2u;
        tw = static_cast<uint16_t>((tw & ~(3u << shift)) | ((t & 3u) << shift));
    }
    void refresh_tag(uint32_t i) {
        const uint32_t p = phys(i);
        set_tag_phys(p, tag_for(st[p]));
    }
    double& reg(uint32_t i) { return st[phys(i)]; }
    double reg(uint32_t i) const { return st[phys(i)]; }
    void push(double v) {
        const uint32_t t = (top() - 1u) & 7u;
        if (((tw >> (t * 2u)) & 3u) != 3u) {
            sw |= kExcStack | kC1Bit;
            raise(kExcInvalid);
            if (cw & kExcInvalid) {
                set_top(t);
                st[t] = qnan();
                set_tag_phys(t, 2u);
            }
            return;
        }
        set_top(t);
        sw &= static_cast<uint16_t>(~kC1Bit);
        st[t] = v;
        set_tag_phys(t, tag_for(v));
    }
    double pop() {
        const uint32_t t = top();
        if (((tw >> (t * 2u)) & 3u) == 3u) {
            sw = static_cast<uint16_t>((sw | kExcStack) & ~kC1Bit);
            raise(kExcInvalid);
            set_top((t + 1u) & 7u);
            return qnan();
        }
        const double v = st[t];
        set_tag_phys(t, 3u);
        set_top((t + 1u) & 7u);
        return v;
    }
    void clear_exceptions() { sw &= static_cast<uint16_t>(~(kExcMask | kErrorSummary | kBusy | kExcStack)); }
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
