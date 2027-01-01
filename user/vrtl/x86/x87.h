// vrtl: the registers and instructions of the x87 for software execution
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "f80.h"

#include <stdint.h>

namespace vrtl {

// The precision exception, the denormal operand, C1 for a result rounded up and the use of an empty register other than
// by a push or a pop are not reported; translated code with doubles does not look at the tags at all.
struct X87 {
    static constexpr uint16_t kDefaultCw = 0x037F;
    static constexpr uint16_t kExcInvalid = 1u << 0, kExcDenorm = 1u << 1, kExcZeroDiv = 1u << 2, kExcOverflow = 1u << 3, kExcUnderflow = 1u << 4, kExcPrecision = 1u << 5;
    static constexpr uint16_t kExcStack = 1u << 6, kExcMask = 0x003Fu, kErrorSummary = 0x0080u, kBusy = 0x8000u;
    static constexpr uint16_t kReported = kExcInvalid | kExcZeroDiv | kExcOverflow | kExcUnderflow;
    static constexpr uint16_t kC0 = 1u << 8, kC1Bit = 1u << 9, kC2 = 1u << 10, kC3 = 1u << 14, kCondition = kC0 | kC1Bit | kC2 | kC3;

    struct Operand { // in memory, of up to 10 bytes
        uint64_t low = 0;
        uint16_t high = 0;
    };

    uint64_t st[8]{}; // the bits of a double, or the significand of a wide number, which MMX registers are
    uint16_t cw = kDefaultCw, sw = 0;
    uint16_t tw = 0xFFFF;  // 3 for an empty register, 0 for the others
    uint16_t pending = 0;  // the exceptions of store() until stored()
    uint16_t se[8]{};      // sign and exponent of a wide number, 0xFFFF where EMMS left the 64 bits of an MMX register
    uint8_t wide = 0;      // the registers that hold what a double cannot
    uint8_t unseen = 0;    // behind wide: numbers were loaded that may lack their leading bit, and extended() has not looked since
    uint32_t error_ip = 0; // of the instruction whose exception is not masked; only the interpreter does such ones

    void reset() { *this = X87{}; }
    uint32_t top() const { return (sw >> 11) & 7u; }
    void set_top(uint32_t t) { sw = static_cast<uint16_t>((sw & ~0x3800u) | ((t & 7u) << 11)); }
    uint32_t phys(uint32_t i) const { return (top() + i) & 7u; }
    bool is_empty(uint32_t i) const { return ((tw >> (phys(i) * 2u)) & 3u) == 3u; }
    void set_empty_phys(uint32_t p, bool empty) {
        tw = static_cast<uint16_t>(empty ? tw | 3u << (p * 2u) : tw & ~(3u << (p * 2u)));
        if (empty) wide = static_cast<uint8_t>(wide & ~(1u << p));
    }
    uint16_t tags() const;        // as FNSTENV has them
    void set_tags(uint16_t tags); // the registers first
    F80 get_phys(uint32_t p) const { return (wide >> p) & 1u ? F80{st[p], se[p]} : F80::from_f64(st[p]); }
    void set_phys(uint32_t p, F80 v) { // a double if it can be one, and more precision is not wanted
        if ((cw & 0x300u) != 0x300u && v.to_exact_f64(st[p])) se[p] = 0, wide = static_cast<uint8_t>(wide & ~(1u << p));
        else st[p] = v.sig, se[p] = v.se, wide = static_cast<uint8_t>(wide | 1u << p);
    }
    F80 get(uint32_t i) const { return get_phys(phys(i)); }
    bool left_by_mmx(uint32_t p) const { return !((wide >> p) & 1u) && se[p] == 0xFFFFu && ((tw >> (p * 2u)) & 3u) == 3u; }
    F80 contents(uint32_t p) const { return left_by_mmx(p) ? F80{st[p], se[p]} : get_phys(p); } // of an empty one, too
    void set(uint32_t i, F80 v) {
        const uint32_t p = phys(i);
        set_phys(p, v), set_empty_phys(p, false);
    }
    void narrow();               // to doubles what can be, if the precision is theirs or less
    bool extended(bool nearest); // whether Fpu::kExtended can do it, with all registers as wide ones
    void copy(uint32_t to, uint32_t from) { // with an empty one's tag
        const bool empty = is_empty(from);
        set(to, get(from)), set_empty_phys(phys(to), empty);
    }
    void push(F80 v);
    void pop();
    bool full(); // no register for a second result: both are indefinite, or nothing changes if the exception is not masked

    uint64_t mm(uint32_t i) const { return contents(i & 7u).sig; }
    void set_mm(uint32_t i, uint64_t v) {
        for (uint32_t p = 0; tw != 0 && p < 8; ++p)
            if (left_by_mmx(p)) wide = static_cast<uint8_t>(wide | 1u << p);
        st[i & 7u] = v, se[i & 7u] = 0xFFFF, wide = static_cast<uint8_t>(wide | 1u << (i & 7u));
        set_top(0);
        tw = 0;
    }
    void emms() { tw = 0xFFFF, wide = 0; }

    void clear_exceptions() { sw &= static_cast<uint16_t>(~(kExcMask | kErrorSummary | kBusy | kExcStack)); error_ip = 0; }
    void raise(uint16_t exc) {
        sw |= exc;
        if (unmasked_error()) sw |= kErrorSummary | kBusy;
    }
    bool masked() const { // each exception that is reported
        return (cw & kReported) == kReported;
    }
    uint16_t unmasked() const { return sw & static_cast<uint16_t>(~cw) & kExcMask; }
    bool unmasked_error() const { return unmasked() != 0; }
    // Whether the instruction first takes an exception that is pending: all but those with FN as their only name
    static bool waits(uint32_t op, bool mem, uint32_t reg, uint32_t rm) {
        return mem ? (op != 0xD9 && op != 0xDD) || reg < 6 : !(op == 0xDB && reg == 4) && !(op == 0xDF && reg == 4 && rm == 0);
    }

    // The instructions 0xD8 to 0xDF with the fields of the ModRM byte, but for those that load or store control words and whole
    // states. With an operand in memory: how many bytes it loads or stores, or 0, and what it does before and after that.
    static uint32_t loads(uint32_t op, uint32_t reg);
    static uint32_t stores(uint32_t op, uint32_t reg);
    void load(uint32_t op, uint32_t reg, Operand v);
    Operand store(uint32_t op, uint32_t reg);
    bool refused() const { return (pending & ~cw & kReported) != 0; } // after store(): nothing may be written
    void stored(uint32_t op, uint32_t reg);
    bool execute(uint32_t op, uint32_t reg, uint32_t rm); // of registers; false for FCMOV, FCOMI, FNSTSW and invalid ones
    static constexpr uint32_t kNoFlags = ~0u;
    uint32_t compare_flags(uint32_t rm, bool quiet); // ZF, PF and CF of FCOMI, kNoFlags for an exception that is not masked
    // FADD to FDIVR: kind as in the ModRM byte with ST(0) as the target, b the bits of a kind of number or the number of a register
    enum class Source : uint8_t { kRegister, kFloat, kDouble, kInt };
    void arithmetic(uint32_t kind, uint32_t to, Source source, uint64_t b, bool pops);

private:
    bool raise_from(const F80Unit& u) { // false if an exception that is not masked keeps the operands
        const uint16_t exc = u.raised & kReported;
        if (__builtin_expect(exc != 0, 0)) raise(exc);
        return (exc & ~cw & (kExcInvalid | kExcZeroDiv)) == 0;
    }
    bool arithmetic(uint32_t kind, uint32_t to, F80 b);
    bool compare(F80 b, bool quiet);
    bool function(uint32_t which);
};

} // namespace vrtl
