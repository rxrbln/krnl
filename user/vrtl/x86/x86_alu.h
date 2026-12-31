// vrtl: x86 arithmetic with its flags
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "hw/x86_regs.h"

#include <stdint.h>

namespace vrtl {

// Works on operands of size bytes, which come zero extended.
struct Alu {
    uint64_t& flags;
    uint32_t size;

    static constexpr uint64_t kResult = hw::kEflagsPf | hw::kEflagsZf | hw::kEflagsSf, kAll = kResult | hw::kEflagsCf | hw::kEflagsAf | hw::kEflagsOf;

    uint32_t width() const { return size * 8u; }
    uint64_t mask() const { return size == 8 ? ~0ull : (1ull << width()) - 1u; }
    bool top(uint64_t v) const { return v >> (width() - 1u) & 1u; }
    int64_t extend(uint64_t v) const { return static_cast<int64_t>(v << (64u - width())) >> (64u - width()); }

    void set(uint64_t which, uint64_t v) { flags = (flags & ~which) | (v & which); }
    void carry_overflow(bool c, bool o) { set(hw::kEflagsCf | hw::kEflagsOf, (c ? hw::kEflagsCf : 0u) | (o ? hw::kEflagsOf : 0u)); }
    uint64_t result(uint64_t r) {
        r &= mask();
        const bool parity = 0x9669u >> ((r ^ r >> 4) & 15u) & 1u; // of the low byte, even
        set(kResult, (r == 0 ? hw::kEflagsZf : 0u) | (top(r) ? hw::kEflagsSf : 0u) | (parity ? hw::kEflagsPf : 0u));
        return r;
    }

    uint64_t add(uint64_t a, uint64_t b, bool carry = false) {
        const uint64_t r = result(a + b + carry);
        set(hw::kEflagsAf, a ^ b ^ r);
        carry_overflow(top((a & b) | ((a | b) & ~r)), top((a ^ r) & (b ^ r)));
        return r;
    }
    uint64_t sub(uint64_t a, uint64_t b, bool borrow = false) {
        const uint64_t r = result(a - b - borrow);
        set(hw::kEflagsAf, a ^ b ^ r);
        carry_overflow(top((~a & b) | ((~a | b) & r)), top((a ^ b) & (a ^ r)));
        return r;
    }
    uint64_t logic(uint64_t r) {
        carry_overflow(false, false);
        set(hw::kEflagsAf, 0);
        return result(r);
    }
    uint64_t step(uint64_t a, bool down) { // INC and DEC keep the carry
        const uint64_t c = flags;
        const uint64_t r = down ? sub(a, 1) : add(a, 1);
        set(hw::kEflagsCf, c);
        return r;
    }
    uint64_t neg(uint64_t a) { return sub(0, a); }
    void product(bool more) { set(kAll, more ? hw::kEflagsCf | hw::kEflagsOf : 0u); } // the others are undefined

    uint64_t shifted(uint64_t r) { // leaves AF undefined
        set(hw::kEflagsAf, 0);
        return result(r);
    }

    // The operations of the opcodes 00h to 3Fh and 80h to 83h; the last, CMP, has no result
    uint64_t op(uint32_t which, uint64_t a, uint64_t b) {
        const bool c = flags & hw::kEflagsCf;
        switch (which) {
        case 0: return add(a, b);
        case 1: return logic(a | b);
        case 2: return add(a, b, c);
        case 3: return sub(a, b, c);
        case 4: return logic(a & b);
        case 6: return logic(a ^ b);
        default: return sub(a, b);
        }
    }

    // The operations of C0h, C1h and D0h to D3h
    uint64_t shift(uint32_t which, uint64_t a, uint32_t count) {
        const uint32_t w = width();
        count &= size == 8 ? 63u : 31u;
        if (count == 0) return a;
        uint64_t r = a;
        bool c = flags & hw::kEflagsCf;
        switch (which) {
        case 0:
        case 1: {
            const uint32_t n = count % w, left = which == 0 ? n : (w - n) % w;
            if (left) r = (a << left | a >> (w - left)) & mask();
            c = which == 0 ? r & 1u : top(r);
            carry_overflow(c, which == 0 ? top(r) != c : top(r) != top(r << 1 & mask()));
            return r;
        }
        case 2:
        case 3:
            for (uint32_t n = count % (w + 1u); n; --n) {
                const bool out = which == 2 ? top(r) : r & 1u;
                r = which == 2 ? (r << 1 | c) & mask() : r >> 1 | static_cast<uint64_t>(c) << (w - 1u);
                c = out;
            }
            carry_overflow(c, which == 2 ? top(r) != c : top(r) != top(r << 1 & mask()));
            return r;
        case 5:
            c = count <= w && (a >> (count - 1u) & 1u);
            r = shifted(count < w ? a >> count : 0);
            carry_overflow(c, top(a));
            return r;
        case 7:
            c = extend(a) >> (count - 1u) & 1;
            r = shifted(static_cast<uint64_t>(extend(a) >> count));
            carry_overflow(c, false);
            return r;
        default:
            c = count <= w && (a >> (w - count) & 1u);
            r = shifted(count < w ? a << count : 0);
            carry_overflow(c, top(r) != c);
            return r;
        }
    }
    // SHLD and SHRD, for counts from 1 to the width
    uint64_t shift_double(bool right, uint64_t a, uint64_t b, uint32_t count) {
        const uint32_t w = width();
        if (count == 0 || count > w) return a;
        const uint32_t rest = w - count;
        const bool c = right ? a >> (count - 1u) & 1u : a >> rest & 1u;
        const uint64_t kept = rest == 0 ? 0 : right ? a >> count : a << count, in = right ? b << rest : b >> rest;
        const uint64_t r = shifted(kept | in);
        carry_overflow(c, top(a ^ r));
        return r;
    }

    bool condition(uint32_t cc) const {
        const bool c = flags & hw::kEflagsCf, z = flags & hw::kEflagsZf, less = !(flags & hw::kEflagsSf) != !(flags & hw::kEflagsOf);
        const bool is[] = {(flags & hw::kEflagsOf) != 0, c, z, c || z, (flags & hw::kEflagsSf) != 0, (flags & hw::kEflagsPf) != 0, less, z || less};
        return is[cc >> 1 & 7u] != static_cast<bool>(cc & 1u);
    }
};

} // namespace vrtl
