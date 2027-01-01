// vrtl: the arithmetic of the x87 on its 80-bit numbers, exact and with integers only
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "f80.h"

#include "libc/math.h"

namespace vrtl {

namespace {

constexpr int32_t kBias = 16383, kMinExp = -16382;
constexpr uint64_t kTop = F80::kOne;

struct Pair {
    uint64_t hi, lo;
};

Pair mul64(uint64_t a, uint64_t b) {
#ifdef __SIZEOF_INT128__
    const unsigned __int128 p = static_cast<unsigned __int128>(a) * b;
    return {static_cast<uint64_t>(p >> 64), static_cast<uint64_t>(p)};
#else
    const uint64_t ah = a >> 32, al = a & 0xFFFFFFFFu, bh = b >> 32, bl = b & 0xFFFFFFFFu;
    const uint64_t ll = al * bl, hl = ah * bl, mid = al * bh + (ll >> 32) + (hl & 0xFFFFFFFFu);
    return {ah * bh + (hl >> 32) + (mid >> 32), mid << 32 | (ll & 0xFFFFFFFFu)};
#endif
}

Pair add(Pair a, Pair b, bool& carry) {
    const uint64_t lo = a.lo + b.lo, c = lo < a.lo, hi = a.hi + b.hi + c;
    carry = c ? hi <= a.hi : hi < a.hi;
    return {hi, lo};
}

Pair sub(Pair a, Pair b) { return {a.hi - b.hi - (a.lo < b.lo), a.lo - b.lo}; }
bool less(Pair a, Pair b) { return a.hi < b.hi || (a.hi == b.hi && a.lo < b.lo); }

// n / d for n.hi < d with d's top bit set, in digits of 32 bits (Knuth, volume 2, 4.3.1, algorithm D).
uint64_t div64(Pair n, uint64_t d, uint64_t& rem) {
    const uint64_t dh = d >> 32, dl = d & 0xFFFFFFFFu;
    auto digit = [&](uint64_t top, uint64_t next) {
        uint64_t q = top / dh, r = top % dh;
        while (q >> 32 || q * dl > (r << 32 | next)) {
            --q, r += dh;
            if (r >> 32) break;
        }
        rem = (top << 32 | next) - q * d;
        return q;
    };
    const uint64_t q = digit(n.hi, n.lo >> 32);
    return q << 32 | digit(rem, n.lo & 0xFFFFFFFFu);
}

// v / 2^127 * 2^e with the top bit of v set, or zero; bit 0 also stands for all bits below it.
struct Num {
    Pair v{};
    int32_t e = 0;
    bool neg = false;

    bool zero() const { return v.hi == 0; }
    Num operator-() const { return {v, e, !neg}; }
    Num times2(int32_t n) const { return {v, e + n, neg}; }
};

constexpr Num kOne{{kTop, 0}, 0, false};
constexpr Num kThird{{0xAAAAAAAAAAAAAAAAull, 0xAAAAAAAAAAAAAAABull}, -2, false};
constexpr Num kPi{{0xC90FDAA22168C234ull, 0xC4C6628B80DC1CD1ull}, 1, false};
constexpr Num kLn2{{0xB17217F7D1CF79ABull, 0xC9E3B39803F2F6AFull}, -1, false};
constexpr Num kLog2E{{0xB8AA3B295C17F0BBull, 0xBE87FED0691D3E89ull}, 0, false};
constexpr Num kLog2Ten{{0xD49A784BCD1B8AFEull, 0x492BF6FF4DAFDB4Dull}, 1, false};
constexpr Num kLog10Two{{0x9A209A84FBCFF798ull, 0x8F8959AC0B7C9178ull}, -2, false};
constexpr Num kAtanQuarters[] = { // atan(i / 4)
    {},
    {{0xFADBAFC96406EB15ull, 0x6DC79EF5F7A217E6ull}, -3, false},
    {{0xED63382B0DDA7B45ull, 0x6FE445ECBC3A8D03ull}, -2, false},
    {{0xA4BC7D1934F70924ull, 0x19A87F2A457DAC9Full}, -1, false},
    {{0xC90FDAA22168C234ull, 0xC4C6628B80DC1CD1ull}, -1, false},
};

Pair shift_right(Pair v, uint32_t n) {
    if (n == 0) return v;
    if (n >= 128) return {0, (v.hi | v.lo) != 0};
    if (n == 64) return {0, v.hi | (v.lo != 0)};
    if (n > 64) return {0, v.hi >> (n - 64) | ((v.hi << (128 - n) | v.lo) != 0)};
    return {v.hi >> n, v.hi << (64 - n) | v.lo >> n | (v.lo << (64 - n) != 0)};
}

Num normal(Pair v, int32_t e, bool neg) {
    if (!v.hi) {
        if (!v.lo) return {};
        v = {v.lo, 0}, e -= 64;
    }
    if (const uint32_t n = static_cast<uint32_t>(__builtin_clzll(v.hi))) v = {v.hi << n | v.lo >> (64 - n), v.lo << n}, e -= static_cast<int32_t>(n);
    return {v, e, neg};
}

inline Num operator+(Num a, Num b) {
    if (a.zero()) return b;
    if (b.zero()) return a;
    if (a.e < b.e || (a.e == b.e && less(a.v, b.v))) {
        const Num t = a;
        a = b, b = t;
    }
    b.v = shift_right(b.v, static_cast<uint32_t>(a.e - b.e));
    if (a.neg != b.neg) return normal(sub(a.v, b.v), a.e, a.neg);
    bool carry = false;
    const Pair s = add(a.v, b.v, carry);
    if (!carry) return {s, a.e, a.neg};
    return {{kTop | s.hi >> 1, s.hi << 63 | s.lo >> 1 | (s.lo & 1u)}, a.e + 1, a.neg};
}

Num operator-(Num a, Num b) { return a + -b; }

// Exact for factors of 64 bits, else within some units of the last place.
Num operator*(Num a, Num b) {
    if (a.zero() || b.zero()) return {};
    Pair p = mul64(a.v.hi, b.v.hi);
    bool carry = false;
    if (b.v.lo) p = add(p, {0, mul64(a.v.hi, b.v.lo).hi}, carry);
    if (a.v.lo) p = add(p, {0, mul64(a.v.lo, b.v.hi).hi}, carry);
    return normal(p, a.e + b.e + 1, a.neg != b.neg);
}

// Exact but for the last bit for a divisor of 64 bits; b.lo by the first terms of 1 / (1 + b.lo / b.hi).
Num operator/(Num a, Num b) {
    if (a.zero()) return {};
    const uint64_t d = b.v.hi;
    int32_t e = a.e - b.e - 1;
    if (a.v.hi >= d) a.v = shift_right(a.v, 1), ++e;
    uint64_t rem = 0;
    Pair q{};
    q.hi = div64(a.v, d, rem);
    q.lo = div64({rem, 0}, d, rem);
    q.lo |= rem != 0;
    if (b.v.lo) {
        const uint64_t ratio = div64({b.v.lo >> 1, b.v.lo << 63}, d, rem);
        const Pair p = mul64(q.hi, ratio);
        q = sub(q, {p.hi >> 63, p.hi << 1 | p.lo >> 63});
    }
    return normal(q, e, a.neg != b.neg);
}

Num whole(int32_t n) { return normal({n < 0 ? 0ull - static_cast<uint64_t>(static_cast<int64_t>(n)) : static_cast<uint64_t>(n), 0}, 63, n < 0); }

Num unpack(F80 a) {
    if (a.normal()) return {{a.sig, 0}, static_cast<int32_t>(a.exp()) - kBias, a.neg()};
    return normal({a.sig, 0}, (a.exp() ? static_cast<int32_t>(a.exp()) : 1) - kBias, a.neg());
}

bool round_up(uint32_t rounding, bool neg, bool odd, uint64_t rest) {
    switch (rounding) {
    case 0: return rest > kTop || (rest == kTop && odd);
    case 1: return neg && rest;
    case 2: return !neg && rest;
    default: return false;
    }
}

struct Rounded {
    uint64_t sig;
    int32_t e;
    bool inf;
};

Rounded round(Num a, uint32_t precision, int32_t min_exp, F80Unit& u) {
    const uint32_t low = 64u - precision;
    const uint64_t kept = ~0ull << low;
    auto rest = [&] { return low ? a.v.hi << precision | (a.v.lo != 0) : a.v.lo; };
    bool tiny = a.e < min_exp;
    if (tiny) { // unless it rounds to the smallest normal number with an exponent of any size
        if (a.e == min_exp - 1 && (a.v.hi & kept) == kept && round_up(u.rounding, a.neg, true, rest())) tiny = false;
        a.v = shift_right(a.v, static_cast<uint32_t>(min_exp - a.e)), a.e = min_exp;
    }
    const uint64_t r = rest();
    uint64_t sig = a.v.hi & kept;
    if (r) u.raised |= tiny ? F80Unit::kPrecision | F80Unit::kUnderflow : F80Unit::kPrecision;
    if (round_up(u.rounding, a.neg, (sig >> low) & 1u, r)) {
        sig += 1ull << low;
        if (!sig) sig = kTop, ++a.e;
    }
    if (a.e <= 1 - min_exp) return {sig, a.e, false};
    u.raised |= F80Unit::kOverflow | F80Unit::kPrecision;
    if (u.scales && min_exp == kMinExp) return a.e - 24576 <= 1 - min_exp ? Rounded{sig, a.e - 24576, false} : Rounded{kTop, 0, true};
    if (u.rounding == 0 || u.rounding == (a.neg ? 1u : 2u)) return {kTop, 0, true};
    return {kept, 1 - min_exp, false};
}

inline F80 pack(Num a, uint32_t precision, F80Unit& u) {
    const uint16_t sign = a.neg ? F80::kSign : 0;
    if (precision == 64 && u.rounding == 0 && a.e > kMinExp && a.e < 1 - kMinExp && !a.zero()) { // the usual case, without branches
        uint64_t sig = a.v.hi + ((a.v.lo >> 63) & ((a.v.lo << 1 != 0) | (a.v.hi & 1u)));
        const bool over = !sig;
        sig |= static_cast<uint64_t>(over) << 63;
        u.raised |= a.v.lo ? F80Unit::kPrecision : uint16_t{0};
        return {sig, static_cast<uint16_t>(sign | static_cast<uint32_t>(a.e + over + kBias))};
    }
    if (a.zero()) return {0, sign};
    const Rounded r = round(a, precision, kMinExp, u);
    if (r.inf) return {kTop, static_cast<uint16_t>(sign | F80::kMaxExp)};
    return {r.sig, static_cast<uint16_t>(sign | (r.sig & kTop ? static_cast<uint32_t>(r.e + kBias) : 0u))};
}

// An IEEE format of `precision` bits (with the leading one) and `exp_bits` bits of exponent.
F80 from_ieee(uint64_t bits, uint32_t precision, uint32_t exp_bits) {
    const uint32_t max = (1u << exp_bits) - 1u, e = static_cast<uint32_t>(bits >> (precision - 1u)) & max;
    const uint16_t sign = (bits >> (precision - 1u + exp_bits)) & 1u ? F80::kSign : 0;
    const uint64_t frac = bits << (64u - precision) & ~kTop;
    if (e == max) return {kTop | frac, static_cast<uint16_t>(sign | F80::kMaxExp)};
    const uint32_t bias = static_cast<uint32_t>(kBias) - (max >> 1);
    if (e) return {kTop | frac, static_cast<uint16_t>(sign | (e + bias))};
    if (!frac) return {0, sign};
    const uint32_t n = static_cast<uint32_t>(__builtin_clzll(frac));
    return {frac << n, static_cast<uint16_t>(sign | (1u + bias - n))};
}

uint64_t to_ieee(F80 a, uint32_t precision, uint32_t exp_bits, F80Unit& u) {
    const uint32_t max = (1u << exp_bits) - 1u, low = 64u - precision;
    const uint64_t sign = static_cast<uint64_t>(a.neg()) << (precision - 1u + exp_bits), inf = static_cast<uint64_t>(max) << (precision - 1u);
    if (a.unsupported()) {
        u.raised |= F80Unit::kInvalid;
        return 1ull << (precision - 1u + exp_bits) | inf | 1ull << (precision - 2u);
    }
    if (a.nan()) {
        if (a.signalling()) u.raised |= F80Unit::kInvalid;
        return sign | inf | 1ull << (precision - 2u) | (a.sig & ~kTop) >> low;
    }
    if (a.inf()) return sign | inf;
    if (a.zero()) return sign;
    const int32_t bias = static_cast<int32_t>(max >> 1);
    const Rounded r = round(unpack(a), precision, 1 - bias, u);
    if (r.inf) return sign | inf;
    return sign | (static_cast<uint64_t>(r.sig & kTop ? r.e + bias : 0) << (precision - 1u)) | (r.sig & ~kTop) >> low;
}

// |a| as an integer; false from 2^64 on.
bool to_whole(F80 a, uint32_t rounding, uint64_t& n, bool& exact) {
    const int32_t e = static_cast<int32_t>(a.exp()) - kBias;
    exact = true;
    if (e > 63) return false;
    const Pair p = shift_right({a.sig, 0}, static_cast<uint32_t>(63 - e));
    n = p.hi, exact = p.lo == 0;
    if (round_up(rounding, a.neg(), n & 1u, p.lo) && ++n == 0) return false;
    return true;
}

// The series: the first terms with all bits, the others, a correction to them, with 64 bits behind the point.
uint64_t fraction(Num x) { return x.e < -64 || x.zero() ? 0 : x.v.hi >> (-1 - x.e); }
uint64_t high(uint64_t a, uint64_t b) { return mul64(a, b).hi; }
Num from_fraction(uint64_t f) { return normal({f, 0}, -1, false); }

struct Inverses {
    uint64_t of[28]{}, of_product[28]{}; // 1 / n and 1 / (n (n + 1))

    constexpr Inverses() {
        for (uint32_t n = 1; n < 28; ++n) of[n] = ~0ull / n, of_product[n] = ~0ull / (n * (n + 1u));
    }
};
constexpr Inverses kInverse;

// atan(x) for |x| <= 1/8, atanh(x) for |x| <= 0.172
Num arc_tangent(Num x, bool hyperbolic) {
    const Num square = x * x;
    const uint64_t x2 = fraction(square);
    uint64_t c = 0;
    for (uint32_t k = 27; k >= 3; k -= 2) c = hyperbolic ? kInverse.of[k] + high(x2, c) : kInverse.of[k] - high(x2, c);
    const Num rest = x * (square * from_fraction(c));
    return hyperbolic ? x + rest : x - rest;
}

// 1 - x2 / (n (n + 1)) * (1 - x2 / ((n + 2) (n + 3)) * ...)
Num alternating(Num square, uint32_t n) {
    const uint64_t x2 = fraction(square);
    uint64_t c = ~0ull;
    for (uint32_t k = n + 18; k >= n; k -= 2) c = ~0ull - high(high(x2, kInverse.of_product[k]), c);
    return from_fraction(c);
}

Num sine(Num r) {
    const Num square = r * r;
    return r - r * (square * alternating(square, 4)) * kThird.times2(-1);
}

Num cosine(Num r) {
    const Num square = r * r;
    return kOne - square.times2(-1) * alternating(square, 3);
}

// e^t - 1 for |t| <= 0.35
Num exponential(Num t) {
    Num size = t;
    size.neg = false;
    const uint64_t x = fraction(size);
    uint64_t c = kTop; // with 63 bits behind the point
    for (uint32_t k = 17; k >= 4; --k) {
        const uint64_t d = high(high(x, kInverse.of[k]), c);
        c = t.neg ? kTop - d : kTop + d;
    }
    return t + (t * t).times2(-1) * (kOne + t * kThird * normal({c, 0}, 0, false));
}

// |x| = n * pi / 2 + r with |r| <= pi / 4 and pi as the unit has it, of 66 bits; exact.
Num reduce(F80 x, uint32_t& n) {
    constexpr Pair kPi66{3, 0x243F6A8885A308D3ull};
    const int32_t e = static_cast<int32_t>(x.exp()) - kBias;
    Num a = unpack(x);
    a.neg = false, n = 0;
    if (e < -1) return a;
    Pair r{0, x.sig}; // in units of 2^-65
    for (int32_t i = -2;; ++i) {
        n <<= 1;
        if (!less(r, kPi66)) r = sub(r, kPi66), ++n;
        if (i == e) break;
        r = {r.hi << 1 | r.lo >> 63, r.lo << 1};
    }
    const Pair other = sub(kPi66, r);
    if (!less(other, r)) return normal(r, 62, false);
    ++n;
    return normal(other, 62, true);
}

// log2(x) for x = 1 + d; the logarithm of the significand is 2 atanh(d / (2 + d)).
Num log2_near(Num d) { return (arc_tangent(d / (d + kOne.times2(1)), true) * kLog2E).times2(1); }

Num log2_of(Num x) {
    int32_t e = x.e;
    if (x.v.hi > 0xB504F333F9DE6484ull) ++e; // above the root of 2
    x.e -= e;
    const Num d = x - kOne;
    return d.zero() ? whole(e) : whole(e) + log2_near(d);
}

} // namespace

F80 F80::from_f32(uint32_t bits) { return from_ieee(bits, 24, 8); }
F80 F80::from_f64(uint64_t bits) { return from_ieee(bits, 53, 11); }

F80 F80::from_i64(int64_t v) {
    if (!v) return {};
    const uint64_t m = v < 0 ? 0ull - static_cast<uint64_t>(v) : static_cast<uint64_t>(v);
    const uint32_t n = static_cast<uint32_t>(__builtin_clzll(m));
    return {m << n, static_cast<uint16_t>((v < 0 ? kSign : 0u) | (static_cast<uint32_t>(kBias) + 63u - n))};
}

F80 F80::from_bcd(uint64_t low, uint16_t high) {
    int64_t v = static_cast<int64_t>(((high >> 4) & 0xFu) * 10u + (high & 0xFu));
    for (int i = 60; i >= 0; i -= 4) v = v * 10 + static_cast<int64_t>((low >> i) & 0xFu);
    F80 r = from_i64(v);
    if (high & 0x8000u) r.se |= kSign;
    return r;
}

bool F80::to_exact_f64(uint64_t& bits) const {
    const uint64_t sign = static_cast<uint64_t>(neg()) << 63;
    const uint32_t e = exp();
    if (e == kMaxExp || (e > 16383u - 1023u && e < 16383u + 1024u)) {
        if (!(sig & kOne) || (sig & 0x7FFu)) return false;
        bits = sign | static_cast<uint64_t>(e == kMaxExp ? 0x7FFu : e - (16383u - 1023u)) << 52 | (sig & ~kOne) >> 11;
        return true;
    }
    if (e == 0) return sig ? false : (bits = sign, true);
    const uint32_t n = 12u + (16383u - 1023u) - e; // a subnormal double
    if (e > 16383u - 1023u || n > 63u || !(sig & kOne) || sig << (64u - n)) return false;
    bits = sign | sig >> n;
    return true;
}

F80 F80Unit::invalid() {
    raised |= kInvalid;
    return F80::indefinite();
}

// The operand that is not a number: the quiet one, else the one with the larger significand, else the positive one.
bool F80Unit::special(F80 a, F80 b, F80& r) {
    if (a.unsupported() || b.unsupported()) return r = invalid(), true;
    if (!a.nan() && !b.nan()) return false;
    if (a.signalling() || b.signalling()) raised |= kInvalid;
    if (!a.nan()) r = b;
    else if (!b.nan()) r = a;
    else if (a.signalling() != b.signalling()) r = a.signalling() ? b : a;
    else if (a.sig != b.sig) r = a.sig > b.sig ? a : b;
    else r = a.neg() ? b : a;
    r.sig |= F80::kQuiet;
    return true;
}

F80 F80Unit::add(F80 a, F80 b, bool subtract) {
    if (a.normal() && b.normal()) {
        const bool swap = a.exp() < b.exp() || (a.exp() == b.exp() && a.sig < b.sig);
        const uint16_t sb = static_cast<uint16_t>(b.se ^ (subtract ? F80::kSign : 0u)), se = swap ? sb : a.se;
        const uint64_t x = swap ? b.sig : a.sig, y = swap ? a.sig : b.sig;
        const uint32_t apart = (se & F80::kMaxExp) - (swap ? a.exp() : b.exp());
        const Pair low = apart < 64 ? Pair{y >> apart, y << 1 << (63u - apart)} : Pair{0, apart < 128 ? y >> (apart - 64u) | (apart > 64 && y << (128u - apart)) : 1u};
        const int32_t e = static_cast<int32_t>(se & F80::kMaxExp) - kBias;
        if (!((a.se ^ sb) & F80::kSign)) {
            const uint64_t sum = x + low.hi;
            const uint32_t carry = sum < x;
            const Num v{{sum >> carry | static_cast<uint64_t>(carry) << 63, carry ? sum << 63 | low.lo >> 1 | (low.lo & 1u) : low.lo}, e + static_cast<int32_t>(carry), (se & F80::kSign) != 0};
            return pack(v, precision, *this);
        }
        const Num v = normal(sub({x, 0}, low), e, (se & F80::kSign) != 0);
        if (!v.zero()) return pack(v, precision, *this);
    }
    F80 r;
    if (special(a, b, r)) return r;
    if (subtract) b.se ^= F80::kSign;
    if (a.inf()) return b.inf() && a.neg() != b.neg() ? invalid() : a;
    if (b.inf()) return b;
    const Num sum = unpack(a) + unpack(b);
    if (!sum.zero()) return pack(sum, precision, *this);
    const bool neg = a.neg() == b.neg() ? a.neg() : rounding == 1;
    return {0, neg ? F80::kSign : uint16_t{0}};
}

F80 F80Unit::mul(F80 a, F80 b) {
    if (a.normal() && b.normal()) {
        Pair p = mul64(a.sig, b.sig);
        int32_t e = static_cast<int32_t>(a.exp() + b.exp()) - 2 * kBias + 1;
        const uint32_t n = !(p.hi >> 63);
        p = {p.hi << n | (p.lo >> 63 & n), p.lo << n}, e -= static_cast<int32_t>(n);
        return pack({p, e, a.neg() != b.neg()}, precision, *this);
    }
    F80 r;
    if (special(a, b, r)) return r;
    const uint16_t sign = (a.se ^ b.se) & F80::kSign;
    if (a.inf() || b.inf()) return a.zero() || b.zero() ? invalid() : F80{kTop, static_cast<uint16_t>(sign | F80::kMaxExp)};
    if (a.zero() || b.zero()) return {0, sign};
    return pack(unpack(a) * unpack(b), precision, *this);
}

F80 F80Unit::div(F80 a, F80 b) {
    F80 r;
    if (special(a, b, r)) return r;
    const uint16_t sign = (a.se ^ b.se) & F80::kSign;
    if (a.inf()) return b.inf() ? invalid() : F80{kTop, static_cast<uint16_t>(sign | F80::kMaxExp)};
    if (b.inf()) return {0, sign};
    if (b.zero()) {
        if (a.zero()) return invalid();
        raised |= kZeroDiv;
        return {kTop, static_cast<uint16_t>(sign | F80::kMaxExp)};
    }
    if (a.zero()) return {0, sign};
    const Num x = unpack(a), y = unpack(b);
    const uint32_t n = x.v.hi >= y.v.hi;
    uint64_t rest = 0;
    const uint64_t q = div64({x.v.hi >> n, n ? x.v.hi << 63 : 0}, y.v.hi, rest);
    if (rest) rest = rest > y.v.hi - rest ? 3ull << 62 : rest == y.v.hi - rest ? kTop : 1;
    return pack({{q, rest}, x.e - y.e - 1 + static_cast<int32_t>(n), sign != 0}, precision, *this);
}

F80 F80Unit::sqrt(F80 a) {
    F80 r;
    if (special(a, a, r)) return r;
    if (a.zero()) return a;
    if (a.neg()) return invalid();
    if (a.inf()) return a;
    const Num x = unpack(a);
    const bool odd = x.e & 1;
    const Pair n = odd ? Pair{x.v.hi, 0} : Pair{x.v.hi >> 1, x.v.hi << 63};
    // An estimate of 50 bits, one step of Newton's method, then the last bit by the remainder.
    const double guess = ::sqrt(static_cast<double>(n.hi)) * 4294967296.0;
    uint64_t s = guess >= 18446744073709549568.0 ? ~0ull : guess <= 9223372036854775808.0 ? kTop : static_cast<uint64_t>(guess);
    Pair left = sub(n, mul64(s, s));
    s += static_cast<uint64_t>(static_cast<int64_t>((static_cast<double>(static_cast<int64_t>(left.hi)) * 18446744073709551616.0 + static_cast<double>(left.lo)) /
                                                    (2.0 * static_cast<double>(s))));
    left = sub(n, mul64(s, s));
    while (left.hi >> 63) --s, left = sub(n, mul64(s, s));
    while (left.hi || left.lo > s) {
        const Pair step = {s >> 63, s << 1 | 1u};
        if (less(left, step)) break;
        left = sub(left, step), ++s;
    }
    const uint64_t rest = left.hi || left.lo > s ? 3ull << 62 : left.lo != 0;
    return pack({{s, rest}, (x.e - odd) / 2, false}, precision, *this);
}

F80Unit::Order F80Unit::compare(F80 a, F80 b, bool quiet) {
    if (a.nan() || b.nan() || a.unsupported() || b.unsupported()) {
        if (!quiet || a.signalling() || b.signalling() || a.unsupported() || b.unsupported()) raised |= kInvalid;
        return Order::kNone;
    }
    if (a.zero() && b.zero()) return Order::kEqual;
    if (a.neg() != b.neg()) return a.neg() ? Order::kLess : Order::kGreater;
    const uint32_t ea = a.exp() ? a.exp() : 1u, eb = b.exp() ? b.exp() : 1u;
    if (ea == eb && a.sig == b.sig) return Order::kEqual;
    const bool smaller = ea != eb ? ea < eb : a.sig < b.sig;
    return smaller != a.neg() ? Order::kLess : Order::kGreater;
}

F80 F80Unit::round_int(F80 a) {
    F80 r;
    if (special(a, a, r)) return r;
    if (a.zero() || a.exp() >= static_cast<uint32_t>(kBias) + 63u) return a;
    uint64_t n = 0;
    bool exact = false;
    to_whole(a, rounding, n, exact);
    if (!exact) raised |= kPrecision;
    if (!n) return {0, static_cast<uint16_t>(a.se & F80::kSign)};
    const uint32_t s = static_cast<uint32_t>(__builtin_clzll(n));
    return {n << s, static_cast<uint16_t>((a.se & F80::kSign) | (static_cast<uint32_t>(kBias) + 63u - s))};
}

F80 F80Unit::scale(F80 a, F80 by) {
    F80 r;
    if (special(a, by, r)) return r;
    if (by.inf()) {
        if (by.neg()) return a.inf() ? invalid() : F80{0, static_cast<uint16_t>(a.se & F80::kSign)};
        return a.zero() ? invalid() : F80{kTop, static_cast<uint16_t>(a.se | F80::kMaxExp)};
    }
    if (a.zero() || a.inf()) return a;
    uint64_t n = 0;
    bool exact = false;
    if (!to_whole(by, 3, n, exact) || n > 0x10000u) n = 0x10000u;
    return pack(unpack(a).times2(by.neg() ? -static_cast<int32_t>(n) : static_cast<int32_t>(n)), 64, *this);
}

F80 F80Unit::extract(F80 a, F80& exponent) {
    F80 r;
    if (special(a, a, r)) return exponent = r;
    if (a.inf()) return exponent = {kTop, F80::kMaxExp}, a;
    if (a.zero()) {
        raised |= kZeroDiv;
        return exponent = {kTop, 0xFFFFu}, a;
    }
    const Num x = unpack(a);
    exponent = F80::from_i64(x.e);
    return {x.v.hi, static_cast<uint16_t>((a.se & F80::kSign) | static_cast<uint32_t>(kBias))};
}

F80 F80Unit::rem(F80 a, F80 b, bool nearest, uint32_t& quotient, bool& partial) {
    quotient = 0, partial = false;
    F80 r;
    if (special(a, b, r)) return r;
    if (a.inf() || b.zero()) return invalid();
    if (a.zero()) return a;
    if (!a.exp() && a.sig >> 63) a.se |= 1u;
    if (b.inf()) return a;
    const Num x = unpack(a), y = unpack(b);
    const int32_t apart = x.e - y.e;
    if (apart < -1 || (apart < 0 && !nearest)) return a;
    const uint32_t d = apart < 0 ? 0u : static_cast<uint32_t>(apart);
    partial = d >= 64u;
    const uint32_t steps = partial ? 32u + d % 32u : d; // the exponent's difference falls by 32 to 63 at a time
    uint64_t left = apart < 0 ? x.v.hi >> 1 : x.v.hi, q = 0;
    bool half = apart < 0 && (x.v.hi & 1u); // the bit below, for a number shorter than the divisor
    const uint64_t m = y.v.hi;
    bool over = false;
    for (uint32_t i = 0;; ++i) {
        q <<= 1;
        if (over || left >= m) left -= m, ++q;
        if (i == steps) break;
        over = left >> 63, left <<= 1;
    }
    const bool neg = a.neg();
    const int32_t e = y.e + static_cast<int32_t>(d - steps);
    if (nearest && !partial) {
        const uint64_t other = m - left - half;
        if (left > other || (left == other && (q & 1u))) {
            const Num rest = normal({other, half ? kTop : 0}, e, !neg);
            quotient = static_cast<uint32_t>(q + 1u);
            return pack(rest, 64, *this);
        }
    }
    quotient = static_cast<uint32_t>(q);
    const Num rest = normal({left, half ? kTop : 0}, e, neg);
    if (rest.zero()) return {0, static_cast<uint16_t>(neg ? F80::kSign : 0u)};
    return pack(rest, 64, *this);
}

F80 F80Unit::constant(Constant c) {
    switch (c) {
    case Constant::kOne: return pack(kOne, 64, *this);
    case Constant::kLog2Ten: return pack(kLog2Ten, 64, *this);
    case Constant::kLog2E: return pack(kLog2E, 64, *this);
    case Constant::kPi: return pack(kPi, 64, *this);
    case Constant::kLog10Two: return pack(kLog10Two, 64, *this);
    case Constant::kLn2: return pack(kLn2, 64, *this);
    default: return {};
    }
}

F80 F80Unit::exp2m1(F80 a) {
    F80 r;
    if (special(a, a, r)) return r;
    if (a.zero()) return a;
    if (a.inf()) return a.neg() ? F80{kTop, 0xBFFFu} : a;
    Num x = unpack(a);
    if (x.e > 14) return a.neg() ? F80{kTop, 0xBFFFu} : F80{kTop, F80::kMaxExp};
    uint64_t n = 0; // the documented range is -1 to 1
    bool exact = false;
    to_whole(a, 0, n, exact);
    const int32_t k = a.neg() ? -static_cast<int32_t>(n) : static_cast<int32_t>(n);
    x = x - whole(k);
    Num sum = exponential(x * kLn2);
    if (k) sum = (sum + kOne).times2(k) - kOne;
    return pack(sum, 64, *this);
}

F80 F80Unit::ylog2(F80 y, F80 x) {
    F80 r;
    if (special(y, x, r)) return r;
    if (x.zero()) {
        if (y.zero()) return invalid();
        if (y.inf()) return {kTop, static_cast<uint16_t>(y.se ^ F80::kSign)};
        raised |= kZeroDiv;
        return {kTop, static_cast<uint16_t>((y.se ^ F80::kSign) | F80::kMaxExp)};
    }
    if (x.neg()) return invalid();
    if (x.inf()) return y.zero() ? invalid() : F80{kTop, static_cast<uint16_t>(y.se | F80::kMaxExp)};
    const Num l = log2_of(unpack(x));
    const uint16_t sign = (y.se & F80::kSign) ^ (l.neg ? F80::kSign : 0u);
    if (y.inf()) return l.zero() ? invalid() : F80{kTop, static_cast<uint16_t>(sign | F80::kMaxExp)};
    if (y.zero() || l.zero()) return {0, sign};
    return pack(unpack(y) * l, 64, *this);
}

F80 F80Unit::ylog2p1(F80 y, F80 x) {
    F80 r;
    if (special(y, x, r)) return r;
    const uint16_t sign = (y.se ^ x.se) & F80::kSign;
    if (x.zero()) return y.inf() ? invalid() : F80{0, sign};
    if (x.inf()) return x.neg() || y.zero() ? invalid() : F80{kTop, static_cast<uint16_t>(sign | F80::kMaxExp)};
    const Num d = unpack(x), sum = d + kOne;
    if (sum.zero() && !y.zero() && !y.inf()) raised |= kZeroDiv;
    if (sum.neg || (sum.zero() && y.zero())) return invalid();
    if (sum.zero() || y.inf()) return {kTop, static_cast<uint16_t>(sign | F80::kMaxExp)};
    if (y.zero()) return {0, sign};
    return pack(unpack(y) * (d.e < -2 ? log2_near(d) : log2_of(sum)), 64, *this);
}

F80 F80Unit::atan2(F80 y, F80 x) {
    F80 r;
    if (special(y, x, r)) return r;
    Num a{};
    bool swapped = false;
    if (y.inf() || x.inf()) {
        if (y.inf() && x.inf()) a = kAtanQuarters[4];
        else swapped = y.inf();
    } else if (y.zero() || x.zero()) {
        swapped = !y.zero();
    } else {
        Num n = unpack(y), d = unpack(x);
        n.neg = d.neg = false;
        swapped = d.e < n.e || (d.e == n.e && less(d.v, n.v));
        if (swapped) {
            const Num t = n;
            n = d, d = t;
        }
        const int32_t apart = d.e - n.e; // i / 4 next to n / d
        const uint64_t i = apart > 3 ? 0 : ((n.v.hi >> 1 >> apart) / (d.v.hi >> 32) + (1u << 28)) >> 29;
        if (i) {
            const Num c = whole(static_cast<int32_t>(i)).times2(-2), top = n - c * d;
            a = kAtanQuarters[i] + arc_tangent(top / (d + c * n), false);
        } else {
            a = arc_tangent(n / d, false);
        }
    }
    if (swapped) a = kPi.times2(-1) - a;
    if (x.neg()) a = kPi - a;
    a.neg = y.neg();
    return pack(a, 64, *this);
}

F80 F80Unit::sin(F80 x) {
    F80 r;
    if (special(x, x, r)) return r;
    if (x.inf()) return invalid();
    if (x.zero()) return x;
    uint32_t n = 0;
    const Num a = reduce(x, n);
    Num s = n & 1u ? cosine(a) : sine(a);
    s.neg = s.neg != (((n >> 1) & 1u) != x.neg());
    return pack(s, 64, *this);
}

F80 F80Unit::cos(F80 x) {
    F80 r;
    if (special(x, x, r)) return r;
    if (x.inf()) return invalid();
    if (x.zero()) return {kTop, static_cast<uint16_t>(kBias)};
    uint32_t n = 0;
    const Num a = reduce(x, n);
    Num s = n & 1u ? sine(a) : cosine(a);
    s.neg = s.neg != (((n + 1u) >> 1) & 1u);
    return pack(s, 64, *this);
}

F80 F80Unit::tan(F80 x) {
    F80 r;
    if (special(x, x, r)) return r;
    if (x.inf()) return invalid();
    if (x.zero()) return x;
    uint32_t n = 0;
    const Num a = reduce(x, n);
    Num t = n & 1u ? -cosine(a) / sine(a) : sine(a) / cosine(a);
    t.neg = t.neg != x.neg();
    r = pack(t, 64, *this);
    if (!(r.se & F80::kMaxExp)) raised |= kUnderflow | kPrecision;
    return r;
}

uint32_t F80Unit::to_f32(F80 a) { return static_cast<uint32_t>(to_ieee(a, 24, 8, *this)); }
uint64_t F80Unit::to_f64(F80 a) { return to_ieee(a, 53, 11, *this); }

uint64_t F80Unit::to_int(F80 a, uint32_t bytes, bool truncate) {
    const uint64_t limit = 1ull << (bytes * 8u - 1u);
    uint64_t n = 0;
    bool exact = true;
    if (!a.finite() || !to_whole(a, truncate ? 3u : rounding, n, exact) || n > limit - !a.neg()) {
        raised |= kInvalid;
        return limit;
    }
    if (!exact) raised |= kPrecision;
    return (a.neg() ? 0ull - n : n) & (limit | (limit - 1u));
}

void F80Unit::to_bcd(F80 a, uint64_t& low, uint16_t& high) {
    uint64_t n = 0;
    bool exact = true;
    if (!a.finite() || !to_whole(a, rounding, n, exact) || n > 999999999999999999ull) {
        raised |= kInvalid;
        low = 3ull << 62, high = 0xFFFFu;
        return;
    }
    if (!exact) raised |= kPrecision;
    low = 0, high = static_cast<uint16_t>(a.neg() ? 0x8000u : 0u);
    for (uint32_t i = 0; i < 64; i += 4, n /= 10u) low |= n % 10u << i;
    high |= static_cast<uint16_t>(n / 10u << 4 | n % 10u);
}

} // namespace vrtl
