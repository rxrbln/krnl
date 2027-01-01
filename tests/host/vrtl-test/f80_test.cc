// Host test: vrtl's 80-bit arithmetic against the x87 of the machine it runs on (x86 only)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
//
// f80_test [rounds [seed]]: same bits and exceptions; within one unit of the last place for the transcendental ones.

#include "vrtl/x86/f80.h"

#include <chrono>
#include <random>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <vector>

#if defined(__x86_64__) || defined(__i386__)

using namespace vrtl;

namespace {

struct [[gnu::packed]] Mem {
    uint64_t sig;
    uint16_t se;
};

struct Result {
    F80 v{};
    uint64_t n = 0;
    uint16_t sw = 0;
};

constexpr uint16_t kC1 = 1u << 9, kC2 = 1u << 10;
std::mt19937_64 rng;

#define X87_OP(NAME, INSNS)                                                                                                          \
    Result NAME(F80 a, F80 b, uint16_t cw) {                                                                                         \
        const Mem ma{a.sig, a.se}, mb{b.sig, b.se};                                                                                  \
        Mem mr{};                                                                                                                    \
        uint16_t sw = 0;                                                                                                             \
        asm volatile("fninit; fldcw %2; fldt %4; fldt %3; fnclex; " INSNS "; fnstsw %1; fstpt %0; fninit"                            \
                     : "=m"(mr), "=m"(sw)                                                                                            \
                     : "m"(cw), "m"(ma), "m"(mb)                                                                                     \
                     : "st", "st(1)", "st(2)", "st(3)", "st(4)", "st(5)", "st(6)", "st(7)");                                         \
        return {{mr.sig, mr.se}, 0, sw};                                                                                             \
    }
X87_OP(cpu_add, "fadd %%st(1), %%st")
X87_OP(cpu_sub, "fsub %%st(1), %%st")
X87_OP(cpu_mul, "fmul %%st(1), %%st")
X87_OP(cpu_div, "fdiv %%st(1), %%st")
X87_OP(cpu_sqrt, "fsqrt")
X87_OP(cpu_rint, "frndint")
X87_OP(cpu_scale, "fscale")
X87_OP(cpu_prem, "fprem")
X87_OP(cpu_prem1, "fprem1")
X87_OP(cpu_significand, "fxtract")
X87_OP(cpu_exponent, "fxtract; fstp %%st")
X87_OP(cpu_compare, "fcom %%st(1)")
X87_OP(cpu_exp2m1, "f2xm1")
X87_OP(cpu_ylog2, "fyl2x")
X87_OP(cpu_ylog2p1, "fyl2xp1")
X87_OP(cpu_atan, "fpatan")
X87_OP(cpu_sin, "fsin")
X87_OP(cpu_cos, "fcos")
X87_OP(cpu_tan, "fptan; fstp %%st")

#define X87_STORE(NAME, TYPE, INSN)                                                                                                  \
    Result NAME(F80 a, uint16_t cw) {                                                                                                \
        const Mem ma{a.sig, a.se};                                                                                                   \
        TYPE r{};                                                                                                                    \
        uint16_t sw = 0;                                                                                                             \
        asm volatile("fninit; fldcw %2; fldt %3; fnclex; " INSN " %0; fnstsw %1; fninit" : "=m"(r), "=m"(sw) : "m"(cw), "m"(ma)      \
                     : "st", "st(1)", "st(2)", "st(3)", "st(4)", "st(5)", "st(6)", "st(7)");                                         \
        Result out{{}, 0, sw};                                                                                                       \
        memcpy(&out.n, &r, sizeof(r) < 8 ? sizeof(r) : 8);                                                                           \
        if (sizeof(r) > 8) memcpy(&out.v.se, reinterpret_cast<const char*>(&r) + 8, 2);                                              \
        return out;                                                                                                                  \
    }
X87_STORE(cpu_f32, uint32_t, "fstps")
X87_STORE(cpu_f64, uint64_t, "fstpl")
X87_STORE(cpu_i16, uint16_t, "fistps")
X87_STORE(cpu_i32, uint32_t, "fistpl")
X87_STORE(cpu_i64, uint64_t, "fistpll")
X87_STORE(cpu_bcd, Mem, "fbstp")

#define X87_LOAD(NAME, TYPE, INSN)                                                                                                   \
    Result NAME(TYPE n) {                                                                                                            \
        Mem mr{};                                                                                                                    \
        uint16_t sw = 0;                                                                                                             \
        asm volatile("fninit; " INSN " %2; fnstsw %1; fstpt %0; fninit" : "=m"(mr), "=m"(sw) : "m"(n)                                \
                     : "st", "st(1)", "st(2)", "st(3)", "st(4)", "st(5)", "st(6)", "st(7)");                                         \
        return {{mr.sig, mr.se}, 0, sw};                                                                                             \
    }
X87_LOAD(cpu_from_f32, uint32_t, "flds")
X87_LOAD(cpu_from_f64, uint64_t, "fldl")
X87_LOAD(cpu_from_i64, int64_t, "fildll")

uint32_t random(uint32_t n) { return static_cast<uint32_t>(rng() % n); }

F80 number() {
    static constexpr F80 kSpecial[] = {{0, 0}, {F80::kOne, 0x3FFF}, {F80::kOne, 0x7FFF}, {3ull << 62, 0x7FFF}, {F80::kOne | 5, 0x7FFF}, {1, 0}, {F80::kOne, 0},
                                       {F80::kOne, 1}, {~0ull, 0x7FFE}, {1, 0x3FFF}, {0, 0x7FFF}, {F80::kOne, 0x43FF}, {~0ull, 0x403E}, {F80::kOne, 0x403E}};
    F80 v{};
    if (random(12) == 0) v = kSpecial[random(sizeof(kSpecial) / sizeof(kSpecial[0]))];
    else {
        v.sig = rng() | F80::kOne;
        switch (random(6)) {
        case 0: v.sig = ~0ull << random(64); break;
        case 1: v.sig &= ~0ull << random(64); break;
        case 2: v.sig = F80::kOne | rng() >> random(64) >> 1; break;
        case 3: v.sig = F80::kOne >> random(64) | F80::kOne | rng() % 3; break;
        default: break;
        }
        v.sig |= F80::kOne;
        switch (random(8)) {
        case 0: v.se = static_cast<uint16_t>(rng() & 0x7FFF); break;
        case 1: v.se = static_cast<uint16_t>(random(70)); break;
        case 2: v.se = static_cast<uint16_t>(0x7FFE - random(70)); break;
        case 3: v.se = static_cast<uint16_t>(0x3FFF - 1080 + random(2160)); break;
        case 4: v.se = static_cast<uint16_t>(0x3FFF + random(70)); break;
        default: v.se = static_cast<uint16_t>(0x3FFF - 4 + random(8)); break;
        }
        if (v.se == 0x7FFF) v.se = 0x7FFE;
        if (v.se == 0) v.sig >>= random(64);
    }
    if (random(2)) v.se |= F80::kSign;
    return v;
}

F80 small(int32_t max_exp) {
    F80 v = number();
    v.sig |= F80::kOne;
    v.se = static_cast<uint16_t>((v.se & F80::kSign) | static_cast<uint32_t>(0x3FFF + max_exp - static_cast<int32_t>(random(random(4) ? 8 : 70))));
    return v;
}

struct Tally {
    const char* name;
    uint64_t bad = 0, near = 0;
};

void report(Tally& t, F80 a, F80 b, uint16_t cw, F80 got, F80 want, uint64_t gn, uint64_t wn, uint32_t gs, uint32_t ws) {
    if (++t.bad > 4) return;
    printf("%s cw %03X  %04X:%016llX  %04X:%016llX -> %04X:%016llX %llX, not %04X:%016llX %llX; status %X, not %X\n", t.name, cw, a.se, static_cast<unsigned long long>(a.sig), b.se,
           static_cast<unsigned long long>(b.sig), got.se, static_cast<unsigned long long>(got.sig), static_cast<unsigned long long>(gn), want.se,
           static_cast<unsigned long long>(want.sig), static_cast<unsigned long long>(wn), gs, ws);
}

constexpr uint16_t kFlags = F80Unit::kInvalid | F80Unit::kZeroDiv | F80Unit::kOverflow | F80Unit::kUnderflow | F80Unit::kPrecision;

template <class Cpu, class Unit> void exact(Tally& t, F80 a, F80 b, uint16_t cw, Cpu cpu, Unit unit) {
    const Result want = cpu(a, b, cw);
    F80Unit u(cw);
    const F80 got = unit(u, a, b);
    if (got.sig != want.v.sig || got.se != want.v.se || u.raised != (want.sw & kFlags)) report(t, a, b, cw, got, want.v, 0, 0, u.raised, want.sw & kFlags);
}

template <class Cpu, class Unit> void close(Tally& t, F80 a, F80 b, uint16_t cw, Cpu cpu, Unit unit) {
    constexpr uint16_t kMain = F80Unit::kInvalid | F80Unit::kZeroDiv | F80Unit::kOverflow;
    const Result want = cpu(a, b, cw);
    F80Unit u(cw);
    const F80 got = unit(u, a, b);
    if ((u.raised & kMain) == (want.sw & kMain) && !((got.se ^ want.v.se) & F80::kSign)) {
        if (got.sig == want.v.sig && got.se == want.v.se) return;
        const int64_t d = static_cast<int64_t>(got.sig - want.v.sig);
        const int32_t e = static_cast<int32_t>(got.exp()) - static_cast<int32_t>(want.v.exp());
        if (got.exp() != F80::kMaxExp && ((e == 0 && d >= -1 && d <= 1) || (e == 1 && got.sig == F80::kOne && want.v.sig == ~0ull) || (e == -1 && want.v.sig == F80::kOne && got.sig == ~0ull))) {
            ++t.near;
            return;
        }
    }
    report(t, a, b, cw, got, want.v, 0, 0, u.raised & kMain, want.sw & kMain);
}

template <class Cpu, class Unit> void stored(Tally& t, F80 a, uint16_t cw, Cpu cpu, Unit unit) {
    const Result want = cpu(a, cw);
    F80Unit u(cw);
    F80 high{};
    const uint64_t got = unit(u, a, high);
    if (got != want.n || high.se != want.v.se || u.raised != (want.sw & kFlags)) report(t, a, {}, cw, high, want.v, got, want.n, u.raised, want.sw & kFlags);
}

template <class Unit> double time_of(Unit unit) {
    std::vector<F80> v(1024);
    for (F80& x : v) x = small(2), x.se &= 0x7FFFu;
    uint64_t sum = 0;
    const auto start = std::chrono::steady_clock::now();
    constexpr uint32_t kCalls = 1u << 18;
    for (uint32_t i = 0; i < kCalls; ++i) sum += unit(v[i & 1023u], v[(i + 7u) & 1023u]).sig;
    const std::chrono::duration<double, std::nano> d = std::chrono::steady_clock::now() - start;
    asm volatile("" : : "r"(sum));
    return d.count() / kCalls;
}

} // namespace

int main(int argc, char** argv) {
    const uint64_t rounds = argc > 1 ? strtoull(argv[1], nullptr, 0) : 200000;
    rng.seed(argc > 2 ? strtoull(argv[2], nullptr, 0) : 1);
    Tally add{"fadd"}, sub{"fsub"}, mul{"fmul"}, div{"fdiv"}, sqrt{"fsqrt"}, rint{"frndint"}, scale{"fscale"}, prem{"fprem"}, prem1{"fprem1"}, quotient{"fprem's quotient"}, significand{"fxtract"},
        exponent{"fxtract's exponent"}, compare{"fcom"}, f32{"fst m32"}, f64{"fst m64"}, i16{"fist m16"}, i32{"fist m32"}, i64{"fistp m64"}, bcd{"fbstp"}, from32{"fld m32"}, from64{"fld m64"},
        from_int{"fild m64"}, narrow{"to_exact_f64"}, exp2m1{"f2xm1"}, ylog2{"fyl2x"}, ylog2p1{"fyl2xp1"}, atan{"fpatan"}, sin{"fsin"}, cos{"fcos"}, tan{"fptan"}, constant{"constants"};
    for (uint64_t i = 0; i < rounds; ++i) {
        const F80 a = number(), b = number();
        static constexpr uint16_t kPc[] = {0x000, 0x200, 0x300};
        const uint16_t cw = static_cast<uint16_t>(0x7Fu | kPc[random(3)] | random(4) << 10);
        exact(add, a, b, cw, cpu_add, [](F80Unit& u, F80 x, F80 y) { return u.add(x, y); });
        exact(sub, a, b, cw, cpu_sub, [](F80Unit& u, F80 x, F80 y) { return u.add(x, y, true); });
        exact(mul, a, b, cw, cpu_mul, [](F80Unit& u, F80 x, F80 y) { return u.mul(x, y); });
        exact(div, a, b, cw, cpu_div, [](F80Unit& u, F80 x, F80 y) { return u.div(x, y); });
        exact(sqrt, a, b, cw, cpu_sqrt, [](F80Unit& u, F80 x, F80) { return u.sqrt(x); });
        exact(rint, a, b, cw, cpu_rint, [](F80Unit& u, F80 x, F80) { return u.round_int(x); });
        exact(scale, a, b, cw, cpu_scale, [](F80Unit& u, F80 x, F80 y) { return u.scale(x, y); });
        exact(significand, a, b, cw, cpu_significand, [](F80Unit& u, F80 x, F80) { F80 e; return u.extract(x, e); });
        exact(exponent, a, b, cw, cpu_exponent, [](F80Unit& u, F80 x, F80) { F80 e; return u.extract(x, e), e; });
        for (const bool nearest : {false, true}) {
            uint32_t q = 0;
            bool partial = false;
            Tally& t = nearest ? prem1 : prem;
            const auto cpu = nearest ? cpu_prem1 : cpu_prem;
            exact(t, a, b, cw, cpu, [&](F80Unit& u, F80 x, F80 y) { return u.rem(x, y, nearest, q, partial); });
            const uint16_t sw = cpu(a, b, cw).sw;
            const uint32_t cc = partial ? kC2 : (q & 1u ? kC1 : 0u) | (q & 2u ? 1u << 14 : 0u) | (q & 4u ? 1u << 8 : 0u);
            if (!(sw & F80Unit::kInvalid) && !a.nan() && !b.nan() && ((sw ^ cc) & (partial ? kC2 : 0x4700u))) report(quotient, a, b, cw, {}, {}, q, 0, cc, sw & 0x4700u);
        }
        {
            F80Unit u(cw);
            const F80Unit::Order o = u.compare(a, b, false);
            static constexpr uint16_t kCc[] = {0x0100, 0x4000, 0x0000, 0x4500};
            const uint16_t sw = cpu_compare(a, b, cw).sw & (0x4500u | F80Unit::kInvalid), got = kCc[static_cast<uint32_t>(o)] | u.raised;
            if (sw != got) report(compare, a, b, cw, {}, {}, 0, 0, got, sw);
        }
        stored(f32, a, cw, cpu_f32, [](F80Unit& u, F80 x, F80&) { return u.to_f32(x); });
        stored(f64, a, cw, cpu_f64, [](F80Unit& u, F80 x, F80&) { return u.to_f64(x); });
        stored(i16, a, cw, cpu_i16, [](F80Unit& u, F80 x, F80&) { return u.to_int(x, 2); });
        stored(i32, a, cw, cpu_i32, [](F80Unit& u, F80 x, F80&) { return u.to_int(x, 4); });
        stored(i64, a, cw, cpu_i64, [](F80Unit& u, F80 x, F80&) { return u.to_int(x, 8); });
        stored(bcd, a, cw, cpu_bcd, [](F80Unit& u, F80 x, F80& high) {
            uint64_t low = 0;
            u.to_bcd(x, low, high.se);
            return low;
        });
        {
            const uint64_t n = rng() >> random(64);
            const F80 x = F80::from_i64(static_cast<int64_t>(n)), wx = cpu_from_i64(static_cast<int64_t>(n)).v;
            if (x.sig != wx.sig || x.se != wx.se) report(from_int, {}, {}, cw, x, wx, n, n, 0, 0);
            uint64_t bits = random(4) ? rng() : (rng() & 0x800FFFFFFFFFFFFFull) >> random(3);
            F80 y = F80::from_f64(bits), wy = cpu_from_f64(bits).v;
            uint64_t back = 0;
            if (!y.to_exact_f64(back) || back != bits) report(narrow, y, {}, cw, {}, {}, back, bits, 0, 0);
            if (y.nan()) y.sig |= F80::kQuiet;
            if (y.sig != wy.sig || y.se != wy.se) report(from64, {}, {}, cw, y, wy, bits, bits, 0, 0);
            const uint32_t low = static_cast<uint32_t>(bits >> 32);
            y = F80::from_f32(low), wy = cpu_from_f32(low).v;
            if (y.nan()) y.sig |= F80::kQuiet;
            if (y.sig != wy.sig || y.se != wy.se) report(from32, {}, {}, cw, y, wy, low, low, 0, 0);
            F80Unit u(0x37F);
            const bool fits = a.to_exact_f64(back);
            if (!a.nan() && !a.unsupported() && (u.to_f64(a), fits != !(u.raised & F80Unit::kPrecision))) report(narrow, a, {}, cw, {}, {}, fits, !fits, 0, 0);
        }
    }
    for (uint64_t i = 0; i < rounds; ++i) {
        const bool special = random(8) == 0;
        const uint16_t cw = static_cast<uint16_t>(0x37Fu | random(4) << 10);
        const F80 a = special ? number() : small(40), b = special ? number() : small(40), unit = small(-1);
        F80 positive = b;
        if (!special) positive.se &= 0x7FFFu;
        close(exp2m1, unit, b, cw, cpu_exp2m1, [](F80Unit& u, F80 x, F80) { return u.exp2m1(x); });
        close(ylog2, positive, a, cw, cpu_ylog2, [](F80Unit& u, F80 x, F80 y) { return u.ylog2(y, x); });
        close(ylog2p1, small(-2), a, cw, cpu_ylog2p1, [](F80Unit& u, F80 x, F80 y) { return u.ylog2p1(y, x); });
        close(atan, b, a, cw, cpu_atan, [](F80Unit& u, F80 x, F80 y) { return u.atan2(y, x); });
        if (F80Unit::reducible(a)) {
            close(sin, a, b, cw, cpu_sin, [](F80Unit& u, F80 x, F80) { return u.sin(x); });
            close(cos, a, b, cw, cpu_cos, [](F80Unit& u, F80 x, F80) { return u.cos(x); });
            close(tan, a, b, cw, cpu_tan, [](F80Unit& u, F80 x, F80) { return u.tan(x); });
        }
    }
    uint64_t bad = 0;
    { // Unmasked overflow in to_f32 / to_f64 must not apply the extended-only -24576 bias wrap
        F80Unit uo(0x377); // OM unmasked
        const F80 huge{0x8000000000000000ull, static_cast<uint16_t>(16383 + 1500)};
        if (uo.to_f32(huge) != 0x7F800000u || !(uo.raised & F80Unit::kOverflow)) ++bad, puts("to_f32 unmasked overflow: FAILED");
        uo.raised = 0;
        if (uo.to_f64(huge) != 0x7FF0000000000000ull || !(uo.raised & F80Unit::kOverflow)) ++bad, puts("to_f64 unmasked overflow: FAILED");
    }
    for (const Tally* t : {&add, &sub, &mul, &div, &sqrt, &rint, &scale, &prem, &prem1, &quotient, &significand, &exponent, &compare, &f32, &f64, &i16, &i32, &i64, &bcd, &from32, &from64, &from_int, &narrow,
                           &exp2m1, &ylog2, &ylog2p1, &atan, &sin, &cos, &tan, &constant}) {
        bad += t->bad;
        if (t->bad || t->near) printf("%s: %llu differ, %llu by the last bit\n", t->name, static_cast<unsigned long long>(t->bad), static_cast<unsigned long long>(t->near));
    }
    F80Unit u(0x37F);
#define TIME(NAME, UNIT, INSNS)                                                                                                      \
    printf("%-8s %7.1f ns, the machine's %6.1f ns\n", NAME, time_of([&](F80 a, [[maybe_unused]] F80 b) { return UNIT; }),             \
           time_of([](F80 a, F80 b) {                                                                                                \
               const Mem ma{a.sig, a.se}, mb{b.sig, b.se};                                                                           \
               Mem mr;                                                                                                               \
               asm volatile("fldt %2; fldt %1; " INSNS "; fstpt %0; fstp %%st" : "=m"(mr) : "m"(ma), "m"(mb) : "st", "st(1)");       \
               return F80{mr.sig, mr.se};                                                                                            \
           }))
    TIME("add", u.add(a, b), "fadd %%st(1), %%st");
    TIME("mul", u.mul(a, b), "fmul %%st(1), %%st");
    TIME("div", u.div(a, b), "fdiv %%st(1), %%st");
    TIME("sqrt", u.sqrt(a), "fsqrt");
    TIME("f2xm1", u.exp2m1(a), "f2xm1");
    TIME("sin", u.sin(a), "fsin");
    TIME("tan", u.tan(a), "fptan; fstp %%st");
    TIME("atan", u.atan2(a, b), "fld %%st(1); fpatan");
    TIME("log2", u.ylog2(b, a), "fld %%st(1); fxch; fyl2x");
    printf("f80_test: %s\n", bad ? "FAILED" : "OK");
    return bad != 0;
}

#else

int main() {
    puts("f80_test: no x87 to compare with");
    return 0;
}

#endif
