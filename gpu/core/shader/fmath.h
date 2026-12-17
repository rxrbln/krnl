// Freestanding IEEE single precision math for shader execution (no libm)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stdint.h>

// Transcendentals evaluate in double internally (about 1e-7 relative over normal ranges).
// Rounding helpers use integer bit manipulation, so they are exact under x87 excess precision.
namespace gpu::fmath {

inline uint32_t bits(float f) {
    uint32_t u;
    __builtin_memcpy(&u, &f, 4);
    return u;
}
inline float from_bits(uint32_t u) {
    float f;
    __builtin_memcpy(&f, &u, 4);
    return f;
}
inline uint64_t dbits(double d) {
    uint64_t u;
    __builtin_memcpy(&u, &d, 8);
    return u;
}
inline double from_dbits(uint64_t u) {
    double d;
    __builtin_memcpy(&d, &u, 8);
    return d;
}

inline float inf() { return from_bits(0x7f800000u); }
inline float nan() { return from_bits(0x7fc00000u); }
inline bool isnan(float f) { return (bits(f) & 0x7fffffffu) > 0x7f800000u; }
inline bool isinf(float f) { return (bits(f) & 0x7fffffffu) == 0x7f800000u; }
inline bool isfinite(float f) { return (bits(f) & 0x7f800000u) != 0x7f800000u; }
inline float fabs(float f) { return from_bits(bits(f) & 0x7fffffffu); }
inline float copysign(float m, float s) { return from_bits((bits(m) & 0x7fffffffu) | (bits(s) & 0x80000000u)); }

// IEEE minNum / maxNum: a NaN operand yields the other operand.
inline float min(float a, float b) {
    if (isnan(a)) return b;
    if (isnan(b)) return a;
    return b < a ? b : a;
}
inline float max(float a, float b) {
    if (isnan(a)) return b;
    if (isnan(b)) return a;
    return b > a ? b : a;
}
inline float clamp(float x, float lo, float hi) { return x > lo ? (x < hi ? x : hi) : lo; } // NaN -> lo

inline float trunc(float x) {
    const uint32_t u = bits(x);
    const int32_t e = static_cast<int32_t>((u >> 23) & 0xff) - 127;
    if (e >= 23) return x; // integral, Inf or NaN
    if (e < 0) return from_bits(u & 0x80000000u);
    return from_bits(u & ~(0x007fffffu >> e));
}
inline float floor(float x) {
    const float t = trunc(x);
    return x < t ? t - 1.0f : t;
}
inline float ceil(float x) {
    const float t = trunc(x);
    return x > t ? t + 1.0f : t;
}
inline float fract(float x) {
    const float r = x - floor(x);
    return r < 1.0f ? r : from_bits(0x3f7fffffu); // largest float below 1 for tiny negative x
}
inline float round_even(float x) {
    const float a = fabs(x);
    if (!(a < 8388608.0f)) return x; // already integral, Inf or NaN
    float t = trunc(a);
    const float d = a - t;
    if (d > 0.5f || (d == 0.5f && (static_cast<uint32_t>(t) & 1u))) t += 1.0f;
    return copysign(t, x);
}
// Nearest integer, halfway cases away from zero; |x| must be below 2^31.
inline int32_t iround(float x) { return static_cast<int32_t>(x < 0.0f ? x - 0.5f : x + 0.5f); }
inline int32_t ifloor(float x) {
    const int32_t i = static_cast<int32_t>(x);
    return static_cast<float>(i) > x ? i - 1 : i;
}

// 64-bit integer to float through two exact 32-bit halves: 32-bit targets have no int64 FP conversion
// helpers in the freestanding runtime. Exact for |v| < 2^53, then rounded once.
#if UINTPTR_MAX == 0xffffffffu
inline double i64d(int64_t v) {
    return static_cast<double>(static_cast<int32_t>(v >> 32)) * 4294967296.0 + static_cast<double>(static_cast<uint32_t>(v));
}
#else
inline double i64d(int64_t v) { return static_cast<double>(v); }
#endif
inline float i64f(int64_t v) { return static_cast<float>(i64d(v)); }

// Double truncation toward zero by bit manipulation (no int64 conversion).
inline double trunc_d(double x) {
    const uint64_t u = dbits(x);
    const int32_t e = static_cast<int32_t>((u >> 52) & 0x7ff) - 1023;
    if (e >= 52) return x;
    if (e < 0) return from_dbits(u & (uint64_t{1} << 63));
    return from_dbits(u & ~(((uint64_t{1} << 52) - 1) >> e));
}

inline double floor_d(double x) {
    const double t = trunc_d(x);
    return x < t ? t - 1.0 : t;
}
inline double ceil_d(double x) {
    const double t = trunc_d(x);
    return x > t ? t + 1.0 : t;
}
inline double fract_d(double x) {
    const double r = x - floor_d(x);
    return r < 1.0 ? r : r == r ? from_dbits(0x3fefffffffffffffu) : r; // largest double below 1 for tiny negative x
}
inline double round_even_d(double x) {
    const uint64_t sign = dbits(x) & uint64_t{1} << 63;
    const double a = from_dbits(dbits(x) & ~sign);
    if (!(a < 4503599627370496.0)) return x; // already integral, Inf or NaN
    double t = trunc_d(a);
    const double d = a - t, h = t * 0.5;
    if (d > 0.5 || (d == 0.5 && trunc_d(h) != h)) t += 1.0;
    return from_dbits(dbits(t) | sign);
}
inline int32_t d2i(double x) { // NaN -> 0
    if (!(x == x)) return 0;
    return x >= 2147483647.0 ? 0x7fffffff : x <= -2147483648.0 ? -0x7fffffff - 1 : static_cast<int32_t>(x);
}
inline uint32_t d2u(double x) { return !(x > 0.0) ? 0u : x >= 4294967295.0 ? 0xffffffffu : static_cast<uint32_t>(x); }

struct U128 {
    uint64_t hi, lo;
};
// v >> n, the lowest bit collects the bits shifted out
inline U128 shr_sticky(U128 v, uint32_t n) {
    if (!n) return v;
    if (n > 127) return {0, (v.hi | v.lo) != 0};
    if (n > 63) return {0, (n > 64 ? v.hi >> (n - 64) : v.hi) | ((v.lo | (n > 64 ? v.hi << (128 - n) : 0)) != 0)};
    return {v.hi >> n, v.hi << (64 - n) | v.lo >> n | ((v.lo << (64 - n)) != 0)};
}
// a * b + c rounded once, to nearest even, in integers: no target needs an instruction or a library for it
inline double fma(double a, double b, double c) {
    constexpr uint64_t kFrac = (uint64_t{1} << 52) - 1;
    const uint64_t u[3] = {dbits(a), dbits(b), dbits(c)};
    uint64_t m[3];
    int32_t e[3];
    for (uint32_t i = 0; i < 3; ++i) {
        m[i] = u[i] & kFrac, e[i] = static_cast<int32_t>(u[i] >> 52 & 0x7ff);
        if (e[i] == 0x7ff) return i < 2 ? a * b + c : c;
        if (e[i]) m[i] |= uint64_t{1} << 52;
        else ++e[i];
        while (m[i] && !(m[i] >> 52)) m[i] <<= 1, --e[i];
    }
    if (!m[0] || !m[1]) return a * b + c;
    const uint32_t al = static_cast<uint32_t>(m[0]), bl = static_cast<uint32_t>(m[1]);
    const uint64_t ah = m[0] >> 32, bh = m[1] >> 32, ll = uint64_t{al} * bl, mid = ah * bl + (ll >> 32), mid2 = al * bh + static_cast<uint32_t>(mid);
    U128 p{ah * bh + (mid >> 32) + (mid2 >> 32), mid2 << 32 | static_cast<uint32_t>(ll)}, q{m[2] << 8, 0};
    p = {p.hi << 20 | p.lo >> 44, p.lo << 20};
    int32_t ep = e[0] + e[1] - 2 * 1075 - 20, eq = m[2] ? e[2] - 1075 - 72 : ep;
    if (ep >= eq) q = shr_sticky(q, static_cast<uint32_t>(ep - eq));
    else p = shr_sticky(p, static_cast<uint32_t>(eq - ep)), ep = eq;
    uint64_t sign = (u[0] ^ u[1]) >> 63;
    U128 r;
    if (sign == u[2] >> 63) {
        r.lo = p.lo + q.lo, r.hi = p.hi + q.hi + (r.lo < p.lo);
    } else {
        if (p.hi < q.hi || (p.hi == q.hi && p.lo < q.lo)) {
            const U128 t = p;
            p = q, q = t, sign ^= 1;
        }
        r.lo = p.lo - q.lo, r.hi = p.hi - q.hi - (p.lo < q.lo);
        if (!(r.hi | r.lo)) return 0.0;
    }
    while (!(r.hi >> 63)) r = {r.hi << 1 | r.lo >> 63, r.lo << 1}, --ep;
    int32_t le = ep + 75; // exponent of the last place: 53 bits stay, fewer for denormals
    if (le < -1074) r = shr_sticky(r, static_cast<uint32_t>(-1074 - le)), le = -1074;
    uint64_t n = r.hi >> 11;
    const uint64_t rest = r.hi & 0x7ff;
    n += rest > 0x400 || (rest == 0x400 && (r.lo || (n & 1)));
    if (n >> 52) n += static_cast<uint64_t>(le + 1074) << 52;
    return from_dbits((le > 971 || n > uint64_t{0x7ff} << 52 ? uint64_t{0x7ff} << 52 : n) | sign << 63);
}

// Correctly rounded square root, two bits of the radicand at a time, for CPUs without an instruction
inline double sqrt_digits(double x) {
    const uint64_t u = dbits(x), one = uint64_t{1} << 52;
    if (!(u << 1) || u == uint64_t{0x7ff} << 52 || x != x) return x; // +-0, +Inf, NaN
    if (u >> 63) return from_dbits(uint64_t{0x7ff8} << 48);
    int32_t e = static_cast<int32_t>(u >> 52);
    uint64_t m = u & (one - 1);
    if (e) m |= one;
    else for (e = 1; !(m & one); --e) m <<= 1;
    e -= 1023;
    if (e & 1) m <<= 1, --e; // even exponent; m in [2^52, 2^54)
    // root = floor(sqrt(m * 2^54)): 53 bits and the round bit
    uint64_t root = 0, rest = 0;
    for (int32_t at = 52; at > -56; at -= 2) {
        rest = rest << 2 | (at >= 0 ? m >> at & 3 : 0);
        const uint64_t t = root << 2 | 1;
        root <<= 1;
        if (rest >= t) rest -= t, root |= 1;
    }
    const uint64_t q = (root >> 1) + (root & 1); // never halfway: an odd root is not exact
    return from_dbits((static_cast<uint64_t>(e / 2 + 1023) << 52) + (q - one));
}

#if defined(__powerpc__) && !defined(__powerpc64__) && !defined(_ARCH_PPCSQ)
// No fsqrt (e.g. G3/G4): correctly rounded digit-by-digit square root.
inline float sqrt(float x) {
    uint32_t u = bits(x);
    if ((u & 0x7fffffffu) == 0 || u == 0x7f800000u || isnan(x)) return x; // +-0, +Inf, NaN
    if (u & 0x80000000u) return nan();
    int32_t e = static_cast<int32_t>(u >> 23);
    uint32_t m = u & 0x007fffffu;
    if (!e) { // subnormal: normalize
        e = 1;
        while (!(m & 0x00800000u)) m <<= 1, --e;
    }
    m |= 0x00800000u;
    e -= 127;
    if (e & 1) m <<= 1, --e; // even exponent; m in [2^23, 2^25)
    // r = floor(sqrt(m * 2^25)) has 25 bits: 24 significant + round bit
    uint64_t rad = uint64_t{m} << 25, r = 0, bit = uint64_t{1} << 48;
    while (bit > rad) bit >>= 2;
    while (bit) {
        if (rad >= r + bit) rad -= r + bit, r = (r >> 1) + bit;
        else r >>= 1;
        bit >>= 2;
    }
    uint32_t q = static_cast<uint32_t>(r);
    const bool round = q & 1u, sticky = rad != 0;
    q >>= 1;
    if (round && (sticky || (q & 1u))) ++q;
    return from_bits(static_cast<uint32_t>(e / 2 + 127) * 0x00800000u + (q - 0x00800000u));
}
inline double sqrt(double x) { return sqrt_digits(x); }
#elif __has_builtin(__builtin_elementwise_sqrt)
// llvm.sqrt without errno (no libcall); other compilers use the builtin (sqrtss / fsqrt).
inline float sqrt(float x) { return __builtin_elementwise_sqrt(x); }
inline double sqrt(double x) { return __builtin_elementwise_sqrt(x); }
#else
inline float sqrt(float x) { return __builtin_sqrtf(x); }
inline double sqrt(double x) { return __builtin_sqrt(x); }
#endif
inline float rsqrt(float x) { return 1.0f / sqrt(x); }

// 2^x for |x| <= 1100, result in double precision (overflow / underflow saturate to Inf / 0).
inline double exp2_d(double x) {
    if (x != x) return x;
    if (x > 1023.0) return from_dbits(0x7ff0000000000000ull);
    if (x < -1074.0) return 0.0;
    const int32_t k = static_cast<int32_t>(x < 0.0 ? x - 0.5 : x + 0.5);
    const double f = (x - k) * 0.69314718055994530942; // |f| <= ln2 / 2
    const double p =
        1.0 + f * (1.0 + f * (1.0 / 2 + f * (1.0 / 6 + f * (1.0 / 24 + f * (1.0 / 120 + f * (1.0 / 720 +
              f * (1.0 / 5040 + f * (1.0 / 40320 + f * (1.0 / 362880 + f * (1.0 / 3628800))))))))));
    if (k > -1022) return p * from_dbits(static_cast<uint64_t>(k + 1023) << 52);
    return p * from_dbits(static_cast<uint64_t>(k + 1023 + 64) << 52) * from_dbits(static_cast<uint64_t>(1023 - 64) << 52);
}

// log2(x) for finite x > 0, in double precision.
inline double log2_d(float x) {
    uint32_t u = bits(x);
    int32_t e = 0;
    if (u < 0x00800000u) { // denormal
        x *= 8388608.0f;
        u = bits(x), e = -23;
    }
    e += static_cast<int32_t>((u >> 23) & 0xff) - 127;
    double m = from_bits((u & 0x007fffffu) | 0x3f800000u);
    if (m > 1.4142135623730951) m *= 0.5, ++e;
    const double s = (m - 1.0) / (m + 1.0), s2 = s * s; // |s| <= 0.1716
    const double ln = 2.0 * s *
                      (1.0 + s2 * (1.0 / 3 + s2 * (1.0 / 5 + s2 * (1.0 / 7 + s2 * (1.0 / 9 + s2 * (1.0 / 11 +
                       s2 * (1.0 / 13 + s2 * (1.0 / 15))))))));
    return e + ln * 1.4426950408889634074;
}

inline float exp2(float x) { return static_cast<float>(exp2_d(x)); }

inline float log2(float x) {
    if (isnan(x)) return x;
    if (x < 0.0f) return nan();
    if (x == 0.0f) return -inf();
    if (isinf(x)) return x;
    return static_cast<float>(log2_d(x));
}

inline float exp(float x) { return static_cast<float>(exp2_d(static_cast<double>(x) * 1.4426950408889634074)); }
inline float log(float x) {
    if (!(x > 0.0f) || isinf(x)) return log2(x);
    return static_cast<float>(log2_d(x) * 0.69314718055994530942);
}

// GLSL pow: undefined for x < 0 (NaN here); pow(x, 0) = 1.
inline float pow(float x, float y) {
    if (y == 0.0f) return 1.0f;
    if (isnan(x) || isnan(y) || x < 0.0f) return nan();
    if (x == 0.0f) return y > 0.0f ? 0.0f : inf();
    if (isinf(x)) return y > 0.0f ? x : 0.0f;
    if (isinf(y)) return (x > 1.0f) == (y > 0.0f) ? (x == 1.0f ? 1.0f : inf()) : (x == 1.0f ? 1.0f : 0.0f);
    return static_cast<float>(exp2_d(static_cast<double>(y) * log2_d(x)));
}

namespace detail {
inline double sin_poly(double r) {
    const double r2 = r * r;
    return r * (1.0 - r2 * (1.0 / 6 - r2 * (1.0 / 120 - r2 * (1.0 / 5040 - r2 * (1.0 / 362880 -
               r2 * (1.0 / 39916800 - r2 * (1.0 / 6227020800.0)))))));
}
inline double cos_poly(double r) {
    const double r2 = r * r;
    return 1.0 - r2 * (1.0 / 2 - r2 * (1.0 / 24 - r2 * (1.0 / 720 - r2 * (1.0 / 40320 - r2 * (1.0 / 3628800 -
                 r2 * (1.0 / 479001600 - r2 * (1.0 / 87178291200.0)))))));
}
// Reduces x by multiples of pi/2 (Cody-Waite); returns the quadrant in 0..3.
inline uint32_t reduce(float x, double& r) {
    const double xd = x;
    double kd = xd * 0.63661977236758134308;
    kd = kd < 0.0 ? kd - 0.5 : kd + 0.5;
    if (kd > 1e15 || kd < -1e15) { // precision exhausted; keep the result bounded
        r = 0.0;
        return 0;
    }
    const double kk = trunc_d(kd);
    r = (xd - kk * 1.57079632673412561417e+00) - kk * 6.07710050650619224932e-11;
    return static_cast<uint32_t>(static_cast<int32_t>(kk - 4.0 * trunc_d(kk * 0.25))) & 3u;
}
} // namespace detail

inline float sin(float x) {
    if (!isfinite(x)) return nan();
    double r;
    const uint32_t q = detail::reduce(x, r);
    const double v = (q & 1) ? detail::cos_poly(r) : detail::sin_poly(r);
    return static_cast<float>(q & 2 ? -v : v);
}

inline float cos(float x) {
    if (!isfinite(x)) return nan();
    double r;
    const uint32_t q = detail::reduce(x, r);
    const double v = (q & 1) ? detail::sin_poly(r) : detail::cos_poly(r);
    return static_cast<float>((q + 1) & 2 ? -v : v);
}

} // namespace gpu::fmath
