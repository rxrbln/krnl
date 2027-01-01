// What the spans need that tool/glsl2span.cc writes: a few pixels at once in vectors of the compiler
// Copyright (C) 2027 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <cstddef>
#include <cstdint>
#include <cstring>

namespace gfx::span {

// A uniform of an effect: `count` columns or elements of `rows` floats, at `offset` bytes of its numbers
struct Number {
    const char* name;
    int         rows, count;
    size_t      offset;
};
// What a caller of the GPU has to know of an effect
struct Shader {
    const char*   name;
    const char*   glsl; // a function of that name, which takes `inputs` premultiplied colours
    int           inputs;
    const Number* numbers;
    int           count;
};

constexpr int kLanes = 4;
typedef float    F __attribute__((vector_size(16)));
typedef int32_t  I __attribute__((vector_size(16)));
typedef uint32_t U __attribute__((vector_size(16)));

inline F all(float v) { return v - F{}; }
inline F bits(uint32_t v) { return reinterpret_cast<F>(v - U{}); }
inline F sel(I m, F a, F b) { return reinterpret_cast<F>((m & reinterpret_cast<I>(a)) | (~m & reinterpret_cast<I>(b))); }
inline F as(I v) { return reinterpret_cast<F>(v); }
inline I is(F v) { return reinterpret_cast<I>(v); }
// b if one is not a number, as MINPS and MAXPS; GCC does not find them in the comparison
#if defined(__has_builtin) && !defined(__clang__)
#if __has_builtin(__builtin_ia32_minps)
#define GFX_SSE_MIN 1
#endif
#endif
#ifdef GFX_SSE_MIN
inline F min(F a, F b) { return __builtin_ia32_minps(a, b); }
inline F max(F a, F b) { return __builtin_ia32_maxps(a, b); }
#else
inline F min(F a, F b) { return a < b ? a : b; }
inline F max(F a, F b) { return a > b ? a : b; }
#endif
inline F sat(F a) { return min(max(a, F{}), all(1.0f)); }
inline F abs(F a) { return as(is(a) & 0x7fffffff); }
template <class G> inline F each(F a, G g) {
    for (int i = 0; i < kLanes; ++i) a[i] = g(a[i]);
    return a;
}
inline F sqrt(F a) { return each(a, [](float v) { return __builtin_sqrtf(v); }); }
inline F floor(F a) { // for what fits into an int
    const F t = __builtin_convertvector(__builtin_convertvector(a, I), F);
    return t - as(is(all(1.0f)) & (t > a));
}

// By the exponent and a series for the rest, with a relative error of some 1e-7. What is not above 0 counts as the smallest number.
inline F log2(F a) {
    const I v = is(max(a, all(1.17549435e-38f))), e = (v - 0x3f3504f3) >> 23; // the rest lies around 1, from sqrt(1/2) to sqrt(2)
    const F m = as(v - (e << 23)), s = (m - 1.0f) / (m + 1.0f), q = s * s;
    return __builtin_convertvector(e, F) + s * (2.88539008f + q * (0.961796694f + q * (0.577078016f + q * (0.412198583f + q * 0.320598898f))));
}
inline F exp2(F a) {
    const F v = min(max(a, all(-126.0f)), all(127.99999f)), n = floor(v + 0.5f), r = v - n;
    const F p = 1.0f + r * (0.693147181f + r * (0.240226507f + r * (0.0555041087f + r * (0.00961812911f + r * (0.00133335581f + r * 0.000154035304f)))));
    return as(is(p) + (__builtin_convertvector(n, I) << 23));
}
inline F pow(F a, F b) { return exp2(b * log2(a)); }

struct Pixels { F c[4]; }; // R, G, B, A from 0 to 1

#if defined(__BYTE_ORDER__) && __BYTE_ORDER__ == __ORDER_BIG_ENDIAN__
constexpr int shift(int k) { return 24 - 8 * k; }
#else
constexpr int shift(int k) { return 8 * k; }
#endif

// Written out, as GCC does not unroll loops at -O2
template <int k> inline F channel(U v) { return __builtin_convertvector(reinterpret_cast<I>((v >> shift(k)) & 255u), F) * (1.0f / 255.0f); }
template <int k> inline U byte(F v) { return reinterpret_cast<U>(__builtin_convertvector(sat(v) * 255.0f + 0.5f, I)) << shift(k); }

inline Pixels load(const uint8_t* p) {
    U v;
    std::memcpy(&v, p, sizeof(v));
    return {{channel<0>(v), channel<1>(v), channel<2>(v), channel<3>(v)}};
}

inline void store(uint8_t* p, const Pixels& s) {
    const U v = byte<0>(s.c[0]) | byte<1>(s.c[1]) | byte<2>(s.c[2]) | byte<3>(s.c[3]);
    std::memcpy(p, &v, sizeof(v));
}

// Four pixels to four channels, and back
inline void turn(F (&v)[4]) {
    const F a = __builtin_shufflevector(v[0], v[1], 0, 4, 1, 5), b = __builtin_shufflevector(v[2], v[3], 0, 4, 1, 5);
    const F c = __builtin_shufflevector(v[0], v[1], 2, 6, 3, 7), d = __builtin_shufflevector(v[2], v[3], 2, 6, 3, 7);
    v[0] = __builtin_shufflevector(a, b, 0, 1, 4, 5);
    v[1] = __builtin_shufflevector(a, b, 2, 3, 6, 7);
    v[2] = __builtin_shufflevector(c, d, 0, 1, 4, 5);
    v[3] = __builtin_shufflevector(c, d, 2, 3, 6, 7);
}

inline Pixels load(const float* p) {
    Pixels r;
    std::memcpy(r.c, p, sizeof(r.c));
    turn(r.c);
    return r;
}

inline void store(float* p, Pixels s) {
    turn(s.c);
    std::memcpy(p, s.c, sizeof(s.c));
}

// Writes f(pixels of each input) for n pixels; the last ones go through a copy
template <class T, class G, class... In> inline void row(T* out, int n, G f, const In*... in) {
    int x = 0;
    for (; x + kLanes <= n; x += kLanes) store(out + x * 4, f(load(in + x * 4)...));
    if (x == n) return;
    T part[kLanes * 4] = {};
    const size_t bytes = static_cast<size_t>(n - x) * 4u * sizeof(T);
    const auto last = [&](const T* from) {
        std::memcpy(part, from + x * 4, bytes);
        return load(part);
    };
    store(part, f(last(in)...));
    std::memcpy(out + x * 4, part, bytes);
}

} // namespace gfx::span
