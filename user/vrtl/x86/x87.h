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
    int64_t i64[8]{};
    uint16_t cw = kDefaultCw, sw = 0, tw = 0xFFFF;
    uint8_t i64_mask = 0; // bit (p & 7) set when st[p] holds an exact int64_t from FILD m64int

    static void i64_to_f80(int64_t v, uint64_t& sig, uint16_t& se) {
        if (v == 0) {
            sig = 0, se = 0;
            return;
        }
        const uint16_t sign = v < 0 ? 0x8000u : 0u;
        const uint64_t mag = v < 0 ? (0ull - static_cast<uint64_t>(v)) : static_cast<uint64_t>(v);
        const uint32_t lz = static_cast<uint32_t>(__builtin_clzll(mag));
        sig = mag << lz;
        se = static_cast<uint16_t>(sign | (16383u + 63u - lz));
    }
    static bool f80_to_i64(uint64_t sig, uint16_t se, int64_t& out) {
        const bool sign = (se & 0x8000u) != 0u;
        const uint32_t exp = se & 0x7FFFu;
        if (exp == 0u && sig == 0u) {
            if (sign) return false; // -0.0
            out = 0;
            return true;
        }
        if ((sig & (1ull << 63)) == 0u || exp < 16383u || exp > 16383u + 63u) return false;
        const uint32_t e = exp - 16383u;
        if (e == 63u) {
            if (sign && sig == (1ull << 63)) {
                out = (-9223372036854775807ll - 1ll);
                return true;
            }
            return false;
        }
        const uint32_t shift = 63u - e;
        if (shift != 0u && (sig & ((1ull << shift) - 1ull)) != 0ull) return false;
        const uint64_t mag = sig >> shift;
        out = sign ? static_cast<int64_t>(0ull - mag) : static_cast<int64_t>(mag);
        return true;
    }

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
        cw = kDefaultCw, sw = 0, tw = 0xFFFF, i64_mask = 0;
        for (double& v : st) v = 0.0;
        for (int64_t& v : i64) v = 0;
    }
    uint32_t top() const { return (sw >> 11) & 7u; }
    void set_top(uint32_t t) { sw = static_cast<uint16_t>((sw & ~0x3800u) | ((t & 7u) << 11)); }
    uint32_t phys(uint32_t i) const { return (top() + i) & 7u; }
    uint16_t tag(uint32_t i) const { return static_cast<uint16_t>((tw >> (phys(i) * 2u)) & 3u); }
    bool is_empty(uint32_t i) const { return tag(i) == 3u; }
    bool has_i64_phys(uint32_t p) const { return (i64_mask & static_cast<uint8_t>(1u << (p & 7u))) != 0u; }
    bool has_i64(uint32_t i) const { return has_i64_phys(phys(i)); }
    int64_t reg_i64(uint32_t i) const { return i64[phys(i)]; }
    void clear_i64_phys(uint32_t p) { i64_mask &= static_cast<uint8_t>(~(1u << (p & 7u))); }
    void clear_i64(uint32_t i) { clear_i64_phys(phys(i)); }
    void set_i64_phys(uint32_t p, int64_t v) {
        i64[p & 7u] = v;
        i64_mask |= static_cast<uint8_t>(1u << (p & 7u));
    }
    void copy_i64_phys(uint32_t dst_p, uint32_t src_p) {
        if (has_i64_phys(src_p)) set_i64_phys(dst_p, i64[src_p & 7u]);
        else clear_i64_phys(dst_p);
    }
    void swap_i64_phys(uint32_t p0, uint32_t p1) {
        const bool h0 = has_i64_phys(p0), h1 = has_i64_phys(p1);
        const int64_t v0 = i64[p0 & 7u], v1 = i64[p1 & 7u];
        if (h1) set_i64_phys(p0, v1);
        else clear_i64_phys(p0);
        if (h0) set_i64_phys(p1, v0);
        else clear_i64_phys(p1);
    }
    void set_tag_phys(uint32_t p, uint16_t t) {
        const uint32_t shift = (p & 7u) * 2u;
        tw = static_cast<uint16_t>((tw & ~(3u << shift)) | ((t & 3u) << shift));
    }
    void refresh_tag(uint32_t i) {
        const uint32_t p = phys(i);
        set_tag_phys(p, tag_for(st[p]));
        clear_i64_phys(p);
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
                clear_i64_phys(t);
            }
            return;
        }
        set_top(t);
        sw &= static_cast<uint16_t>(~kC1Bit);
        st[t] = v;
        set_tag_phys(t, tag_for(v));
        clear_i64_phys(t);
    }
    void push_i64(int64_t v) {
        const uint32_t t = (top() - 1u) & 7u;
        if (((tw >> (t * 2u)) & 3u) != 3u) {
            push(static_cast<double>(v));
            return;
        }
        set_top(t);
        sw &= static_cast<uint16_t>(~kC1Bit);
        st[t] = static_cast<double>(v);
        set_tag_phys(t, v == 0 ? 1u : 0u);
        set_i64_phys(t, v);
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
        clear_i64_phys(t);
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
        clear_i64_phys(i & 7u);
        set_top(0);
        tw = 0;
    }
    void emms() { tw = 0xFFFF, i64_mask = 0; }
    void raise(uint16_t exc) {
        sw |= exc;
        if (unmasked_error()) sw |= kErrorSummary | kBusy;
    }
    bool unmasked_error() const { return (sw & ~cw & kExcMask) != 0; }
};

} // namespace vrtl
