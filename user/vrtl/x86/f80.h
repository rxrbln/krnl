// vrtl: the arithmetic of the x87 on its 80-bit numbers, exact and with integers only
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stdint.h>

namespace vrtl {

// A number as in memory: the significand with its leading bit, sign and exponent.
struct F80 {
    uint64_t sig = 0;
    uint16_t se = 0;

    static constexpr uint16_t kSign = 0x8000u, kMaxExp = 0x7FFFu;
    static constexpr uint64_t kOne = 1ull << 63, kQuiet = 1ull << 62;

    bool neg() const { return (se & kSign) != 0; }
    uint32_t exp() const { return se & kMaxExp; }
    bool normal() const { return exp() - 1u < kMaxExp - 1u && sig >> 63; }
    bool zero() const { return exp() == 0 && sig == 0; }
    bool inf() const { return exp() == kMaxExp && sig == kOne; }
    bool nan() const { return exp() == kMaxExp && sig > kOne; }
    bool signalling() const { return nan() && !(sig & kQuiet); }
    bool unsupported() const { return exp() != 0 && !(sig & kOne); } // since the 387
    bool finite() const { return exp() != kMaxExp && !unsupported(); }

    static F80 indefinite() { return {3ull << 62, 0xFFFFu}; }
    static F80 from_f32(uint32_t bits);
    static F80 from_f64(uint64_t bits);
    static F80 from_i64(int64_t v);
    static F80 from_bcd(uint64_t low, uint16_t high);
    bool to_exact_f64(uint64_t& bits) const;
};

// Control in, exceptions out; the bits are those of the control and status words.
struct F80Unit {
    static constexpr uint16_t kInvalid = 1u << 0, kZeroDiv = 1u << 2, kOverflow = 1u << 3, kUnderflow = 1u << 4, kPrecision = 1u << 5;
    enum class Order : uint8_t { kLess, kEqual, kGreater, kNone };
    enum class Constant : uint8_t { kOne, kLog2Ten, kLog2E, kPi, kLog10Two, kLn2, kZero };

    uint32_t precision = 64, rounding = 0;
    uint16_t raised = 0;
    bool scales = false; // an overflow is not masked: the result of an operation on registers is divided by 2^24576

    explicit F80Unit(uint16_t cw) : rounding((cw >> 10) & 3u), scales(!(cw & kOverflow)) {
        const uint32_t pc = (cw >> 8) & 3u;
        precision = pc == 0 ? 24u : pc == 2 ? 53u : 64u;
    }

    F80 add(F80 a, F80 b, bool subtract = false);
    F80 mul(F80 a, F80 b);
    F80 div(F80 a, F80 b);
    F80 sqrt(F80 a);
    Order compare(F80 a, F80 b, bool quiet);
    F80 round_int(F80 a);
    F80 scale(F80 a, F80 by);
    F80 extract(F80 a, F80& exponent);
    F80 rem(F80 a, F80 b, bool nearest, uint32_t& quotient, bool& partial);

    F80 constant(Constant c);
    F80 exp2m1(F80 x);
    F80 ylog2(F80 y, F80 x);
    F80 ylog2p1(F80 y, F80 x);
    F80 atan2(F80 y, F80 x);
    static bool reducible(F80 x) { return x.exp() < 16383u + 63u || x.exp() == F80::kMaxExp; }
    F80 sin(F80 x);
    F80 cos(F80 x);
    F80 tan(F80 x);

    uint32_t to_f32(F80 a);
    uint64_t to_f64(F80 a);
    uint64_t to_int(F80 a, uint32_t bytes, bool truncate = false); // the smallest one if it does not fit
    void to_bcd(F80 a, uint64_t& low, uint16_t& high);

private:
    F80 invalid();
    bool special(F80 a, F80 b, F80& r);
};

} // namespace vrtl
