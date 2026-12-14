// Freestanding C99 floating-point math library (libm)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "libc/math.h"
#include <stdint.h>

namespace {

constexpr double kPi     = 3.1415926535897932384626433832795;
constexpr double kTwoPi  = 6.2831853071795864769252867665590;
constexpr double kHalfPi = 1.5707963267948966192313216916398;
constexpr double kLn2    = 0.6931471805599453094172321214582;
constexpr double kInvLn2 = 1.4426950408889634073599246810019;
constexpr double kLn10   = 2.3025850929940456840179914546844;

inline uint64_t dbl_to_u64(double d) {
    uint64_t u = 0;
    __builtin_memcpy(&u, &d, sizeof(u));
    return u;
}

inline double u64_to_dbl(uint64_t u) {
    double d = 0.0;
    __builtin_memcpy(&d, &u, sizeof(d));
    return d;
}

} // namespace

extern "C" {

double fabs(double x) {
    return u64_to_dbl(dbl_to_u64(x) & 0x7FFFFFFFFFFFFFFFULL);
}

double copysign(double x, double y) {
    const uint64_t ux = dbl_to_u64(x) & 0x7FFFFFFFFFFFFFFFULL;
    const uint64_t uy = dbl_to_u64(y) & 0x8000000000000000ULL;
    return u64_to_dbl(ux | uy);
}

double trunc(double x) {
    if (!isfinite(x) || fabs(x) >= 4503599627370496.0) return x;
    return static_cast<double>(static_cast<int64_t>(x));
}

double floor(double x) {
    if (!isfinite(x) || fabs(x) >= 4503599627370496.0) return x;
    const double t = trunc(x);
    return (t > x) ? (t - 1.0) : t;
}

double ceil(double x) {
    if (!isfinite(x) || fabs(x) >= 4503599627370496.0) return x;
    const double t = trunc(x);
    return (t < x) ? (t + 1.0) : t;
}

double round(double x) {
    return (x >= 0.0) ? floor(x + 0.5) : ceil(x - 0.5);
}

double fmod(double x, double y) {
    if (!isfinite(x) || y == 0.0 || isnan(y)) return NAN;
    const double q = trunc(x / y);
    return x - q * y;
}

double sqrt(double x) {
    if (x < 0.0) return NAN;
    if (x == 0.0 || !isfinite(x)) return x;
    uint64_t u = dbl_to_u64(x);
    // Add the bias before halving so inputs below one keep a positive seed.
    u = (u + (1023ULL << 52)) >> 1;
    double r = u64_to_dbl(u);
    for (int i = 0; i < 6; ++i) r = 0.5 * (r + x / r);
    return r;
}

double sin(double x) {
    if (!isfinite(x)) return NAN;
    // Range reduce to [-pi, pi]
    const double k = floor((x + kPi) / kTwoPi);
    x -= k * kTwoPi;
    // Reduce to [-pi/2, pi/2]
    if (x > kHalfPi)       x = kPi - x;
    else if (x < -kHalfPi) x = -kPi - x;
    const double x2 = x * x;
    // 11th-order minimax/Taylor series (accurate to ~1e-12 on [-pi/2, pi/2])
    double term = x;
    double sum = x;
    for (int n = 1; n <= 7; ++n) {
        term = -term * x2 / static_cast<double>((2 * n) * (2 * n + 1));
        sum += term;
    }
    return sum;
}

double cos(double x) {
    return sin(x + kHalfPi);
}

double tan(double x) {
    const double c = cos(x);
    if (c == 0.0) return (sin(x) >= 0.0) ? HUGE_VAL : -HUGE_VAL;
    return sin(x) / c;
}

double atan(double x) {
    if (isnan(x)) return NAN;
    bool neg = false;
    if (x < 0.0) { neg = true; x = -x; }
    bool inv = false;
    if (x > 1.0) { inv = true; x = 1.0 / x; }
    // Further reduce to [0, tan(pi/12)] using atan(x) = pi/6 + atan((x*sqrt(3)-1)/(x+sqrt(3)))
    constexpr double kTanPi12 = 0.26794919243112270647;
    constexpr double kSqrt3   = 1.73205080756887729353;
    constexpr double kPi6     = 0.52359877559829887308;
    bool shift = false;
    if (x > kTanPi12) {
        shift = true;
        x = (x * kSqrt3 - 1.0) / (x + kSqrt3);
    }
    const double x2 = x * x;
    double term = x, sum = x;
    for (int n = 1; n <= 9; ++n) {
        term = -term * x2;
        sum += term / static_cast<double>(2 * n + 1);
    }
    if (shift) sum += kPi6;
    if (inv)   sum = kHalfPi - sum;
    return neg ? -sum : sum;
}

double atan2(double y, double x) {
    if (isnan(x) || isnan(y)) return NAN;
    if (x > 0.0) return atan(y / x);
    if (x < 0.0) return (y >= 0.0) ? (atan(y / x) + kPi) : (atan(y / x) - kPi);
    if (y > 0.0) return kHalfPi;
    if (y < 0.0) return -kHalfPi;
    return 0.0;
}

double asin(double x) {
    if (x < -1.0 || x > 1.0 || isnan(x)) return NAN;
    if (x == 1.0)  return kHalfPi;
    if (x == -1.0) return -kHalfPi;
    return atan2(x, sqrt(1.0 - x * x));
}

double acos(double x) {
    if (x < -1.0 || x > 1.0 || isnan(x)) return NAN;
    return kHalfPi - asin(x);
}

double ldexp(double x, int e) {
    if (x == 0.0 || !isfinite(x) || e == 0) return x;
    while (e > 512)  { x *= 1.3407807929942597e154; e -= 512; }
    while (e < -512) { x *= 7.458340731200207e-155; e += 512; }
    const uint64_t scale_u = static_cast<uint64_t>(e + 1023) << 52;
    return x * u64_to_dbl(scale_u);
}

double frexp(double x, int* e) {
    if (!e) return 0.0;
    if (x == 0.0 || !isfinite(x)) { *e = 0; return x; }
    uint64_t u = dbl_to_u64(x);
    int exp = static_cast<int>((u >> 52) & 0x7FFu) - 1022;
    *e = exp;
    u = (u & 0x800FFFFFFFFFFFFFULL) | (1022ULL << 52);
    return u64_to_dbl(u);
}

double exp(double x) {
    if (isnan(x)) return NAN;
    if (x > 709.78)  return HUGE_VAL;
    if (x < -745.13) return 0.0;
    const int k = static_cast<int>(floor(x * kInvLn2 + 0.5));
    const double r = x - static_cast<double>(k) * kLn2;
    double term = 1.0, sum = 1.0;
    for (int n = 1; n <= 12; ++n) {
        term *= r / static_cast<double>(n);
        sum += term;
    }
    return ldexp(sum, k);
}

double log(double x) {
    if (x < 0.0 || isnan(x)) return NAN;
    if (x == 0.0) return -HUGE_VAL;
    if (!isfinite(x)) return x;
    int e = 0;
    double m = frexp(x, &e); // m in [0.5, 1.0)
    if (m < 0.7071067811865475) { m *= 2.0; --e; }
    const double t = (m - 1.0) / (m + 1.0);
    const double t2 = t * t;
    double term = t, sum = t;
    for (int n = 1; n <= 9; ++n) {
        term *= t2;
        sum += term / static_cast<double>(2 * n + 1);
    }
    return 2.0 * sum + static_cast<double>(e) * kLn2;
}

double log2(double x)  { return log(x) * kInvLn2; }
double log10(double x) { return log(x) / kLn10; }

double pow(double x, double y) {
    if (y == 0.0) return 1.0;
    if (x == 1.0) return 1.0;
    if (isnan(x) || isnan(y)) return NAN;
    if (x == 0.0) return (y > 0.0) ? 0.0 : HUGE_VAL;
    if (x < 0.0) {
        const double yi = trunc(y);
        if (yi != y) return NAN;
        const double r = exp(y * log(-x));
        return (static_cast<int64_t>(yi) & 1) ? -r : r;
    }
    return exp(y * log(x));
}

float sinf(float x)           { return static_cast<float>(sin(x)); }
float cosf(float x)           { return static_cast<float>(cos(x)); }
float tanf(float x)           { return static_cast<float>(tan(x)); }
float asinf(float x)          { return static_cast<float>(asin(x)); }
float acosf(float x)          { return static_cast<float>(acos(x)); }
float atanf(float x)          { return static_cast<float>(atan(x)); }
float atan2f(float y, float x){ return static_cast<float>(atan2(y, x)); }
float sqrtf(float x) {
#if defined(__mips__)
    float result;
    asm("sqrt.s %0, %1" : "=f"(result) : "f"(x));
    return result;
#else
    return static_cast<float>(sqrt(x));
#endif
}
float fabsf(float x)          { return static_cast<float>(fabs(x)); }
float floorf(float x)         { return static_cast<float>(floor(x)); }
float ceilf(float x)          { return static_cast<float>(ceil(x)); }
float roundf(float x)         { return static_cast<float>(round(x)); }
float truncf(float x)         { return static_cast<float>(trunc(x)); }
float fmodf(float x, float y) { return static_cast<float>(fmod(x, y)); }
float powf(float x, float y)  { return static_cast<float>(pow(x, y)); }
float expf(float x)           { return static_cast<float>(exp(x)); }
float logf(float x)           { return static_cast<float>(log(x)); }
float log2f(float x)          { return static_cast<float>(log2(x)); }
float log10f(float x)         { return static_cast<float>(log10(x)); }

double modf(double x, double* iptr) {
    const double i = trunc(x);
    if (iptr) *iptr = i;
    return x - i;
}

float modff(float x, float* iptr) {
    const float i = truncf(x);
    if (iptr) *iptr = i;
    return x - i;
}

} // extern "C"
