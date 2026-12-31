// VP9 sample processing: inverse transforms, intra and inter prediction, loop filter kernels
// (VP9 Bitstream & Decoding Process Specification v0.7, sections 8.5 to 8.8)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "media/video_vp9_tables.h"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cstring>

#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wpsabi" // the vector functions are all inline
#endif

#define VP9_INLINE inline __attribute__((always_inline))
#define VP9_INLINE_LAMBDA __attribute__((always_inline))

namespace media::vp9_detail {

typedef uint8_t  U8x8 __attribute__((vector_size(8)));
typedef int16_t  I16x8 __attribute__((vector_size(16)));
typedef uint16_t U16x8 __attribute__((vector_size(16)));
typedef int32_t  I32x4 __attribute__((vector_size(16)));
typedef int16_t  I16x4 __attribute__((vector_size(8)));

template<class V> VP9_INLINE V load(const void* p) {
    V v;
    __builtin_memcpy(&v, p, sizeof(v));
    return v;
}
template<class V> VP9_INLINE void store(void* p, const V& v) { __builtin_memcpy(p, &v, sizeof(v)); }

VP9_INLINE I16x8 splat(int v) {
    const int16_t s = static_cast<int16_t>(v);
    return I16x8{s, s, s, s, s, s, s, s};
}
VP9_INLINE I32x4 splat32(int v) { return I32x4{v, v, v, v}; }
VP9_INLINE I16x8 vmin(I16x8 a, I16x8 b) { return a < b ? a : b; }
VP9_INLINE I16x8 vmax(I16x8 a, I16x8 b) { return a > b ? a : b; }
VP9_INLINE I16x8 vclip(I16x8 v, I16x8 lo, I16x8 hi) { return vmin(vmax(v, lo), hi); }
VP9_INLINE I16x8 absdiff(I16x8 a, I16x8 b) { return vmax(a, b) - vmin(a, b); }
VP9_INLINE I16x8 select(I16x8 m, I16x8 a, I16x8 b) { return (a & m) | (b & ~m); }

VP9_INLINE I16x8 zip_lo(I16x8 a, I16x8 b) { return __builtin_shufflevector(a, b, 0, 8, 1, 9, 2, 10, 3, 11); }
VP9_INLINE I16x8 zip_hi(I16x8 a, I16x8 b) { return __builtin_shufflevector(a, b, 4, 12, 5, 13, 6, 14, 7, 15); }

// a[2i] * b[2i] + a[2i+1] * b[2i+1]
VP9_INLINE I32x4 madd(I16x8 a, I16x8 b) {
#if defined(__SSE2__)
    typedef short V8hi __attribute__((vector_size(16)));
    return reinterpret_cast<I32x4>(__builtin_ia32_pmaddwd128(reinterpret_cast<V8hi>(a), reinterpret_cast<V8hi>(b)));
#else
    I32x4 r;
    for (int i = 0; i < 4; ++i) r[i] = a[2 * i] * b[2 * i] + a[2 * i + 1] * b[2 * i + 1];
    return r;
#endif
}

VP9_INLINE I16x8 narrow(I32x4 lo, I32x4 hi) {
#if defined(__SSE2__)
    typedef int V4si __attribute__((vector_size(16)));
    return reinterpret_cast<I16x8>(__builtin_ia32_packssdw128(reinterpret_cast<V4si>(lo), reinterpret_cast<V4si>(hi)));
#else
    I16x8 r;
    for (int i = 0; i < 4; ++i) {
        r[i] = static_cast<int16_t>(std::clamp(lo[i], -32768, 32767));
        r[i + 4] = static_cast<int16_t>(std::clamp(hi[i], -32768, 32767));
    }
    return r;
#endif
}

VP9_INLINE I16x8 load_px(const uint8_t* p) { return __builtin_convertvector(load<U8x8>(p), I16x8); }
VP9_INLINE I16x8 load_px(const uint16_t* p) { return load<I16x8>(p); }
VP9_INLINE void store_px(uint8_t* p, I16x8 v) { store(p, __builtin_convertvector(v, U8x8)); }
VP9_INLINE void store_px(uint16_t* p, I16x8 v) { store(p, v); }
template<class Px> VP9_INLINE void store_px4(Px* p, I16x8 v) {
    Px t[8];
    store_px(t, v);
    __builtin_memcpy(p, t, 4 * sizeof(Px));
}

VP9_INLINE void transpose8(I16x8* t) {
    const I16x8 a0 = zip_lo(t[0], t[4]), a1 = zip_hi(t[0], t[4]), a2 = zip_lo(t[1], t[5]), a3 = zip_hi(t[1], t[5]);
    const I16x8 a4 = zip_lo(t[2], t[6]), a5 = zip_hi(t[2], t[6]), a6 = zip_lo(t[3], t[7]), a7 = zip_hi(t[3], t[7]);
    const I16x8 b0 = zip_lo(a0, a4), b1 = zip_hi(a0, a4), b2 = zip_lo(a1, a5), b3 = zip_hi(a1, a5);
    const I16x8 b4 = zip_lo(a2, a6), b5 = zip_hi(a2, a6), b6 = zip_lo(a3, a7), b7 = zip_hi(a3, a7);
    t[0] = zip_lo(b0, b4); t[1] = zip_hi(b0, b4); t[2] = zip_lo(b1, b5); t[3] = zip_hi(b1, b5);
    t[4] = zip_lo(b2, b6); t[5] = zip_hi(b2, b6); t[6] = zip_lo(b3, b7); t[7] = zip_hi(b3, b7);
}

// ============================================================================
// Inverse transforms (section 8.7), written once for 8 lanes of int16 and for single int32 values
// ============================================================================

// Compile time counter, so that all loops of the transforms are unrolled
template<int V> struct Ct { static constexpr int v = V; };
template<int I, int E, class F> VP9_INLINE void unroll(const F& f) {
    if constexpr (I < E) {
        f(Ct<I>{});
        unroll<I + 1, E>(f);
    }
}
template<int E, class F> VP9_INLINE void unroll(const F& f) { unroll<0, E>(f); }

constexpr int cos64(int angle) {
    const int a = angle & 127;
    if (a <= 32) return tab::cos64_lookup[a];
    if (a <= 64) return -tab::cos64_lookup[64 - a];
    if (a <= 96) return -tab::cos64_lookup[a - 64];
    return tab::cos64_lookup[128 - a];
}
constexpr int sin64(int angle) { return cos64(angle - 32); }
constexpr int brev(int bits, int x) {
    int t = 0;
    for (int i = 0; i < bits; ++i) t += ((x >> i) & 1) << (bits - 1 - i);
    return t;
}
inline constexpr int kSinPi1 = 5283, kSinPi2 = 9929, kSinPi3 = 13377, kSinPi4 = 15212;

// 8 bit samples: conforming streams keep all values of T within 16 bits
struct LanesI16 {
    using Coef = int16_t;
    using V = I16x8;
    struct S { I32x4 lo, hi; };
    static constexpr int kLanes = 8;

    static VP9_INLINE V load(const Coef* p) { return vp9_detail::load<V>(p); }
    static VP9_INLINE V load4(const Coef* p) {
        const I16x4 h = vp9_detail::load<I16x4>(p);
        return __builtin_shufflevector(h, h, 0, 1, 2, 3, 0, 1, 2, 3);
    }
    static VP9_INLINE V add(V a, V b) { return reinterpret_cast<V>(reinterpret_cast<U16x8>(a) + reinterpret_cast<U16x8>(b)); }
    static VP9_INLINE V sub(V a, V b) { return reinterpret_cast<V>(reinterpret_cast<U16x8>(a) - reinterpret_cast<U16x8>(b)); }
    static VP9_INLINE V neg(V a) { return sub(V{}, a); }
    // a * ca + b * cb
    template<int ca, int cb> static VP9_INLINE S mul2(V a, V b) {
        constexpr int16_t x = static_cast<int16_t>(ca), y = static_cast<int16_t>(cb);
        const V c{x, y, x, y, x, y, x, y};
        return {madd(zip_lo(a, b), c), madd(zip_hi(a, b), c)};
    }
    static VP9_INLINE S sadd(const S& a, const S& b) { return {a.lo + b.lo, a.hi + b.hi}; }
    static VP9_INLINE S ssub(const S& a, const S& b) { return {a.lo - b.lo, a.hi - b.hi}; }
    static VP9_INLINE V round14(const S& a) {
        const I32x4 r = splat32(1 << 13);
        return narrow((a.lo + r) >> 14, (a.hi + r) >> 14);
    }
};

// 10 and 12 bit samples
struct LanesI32 {
    using Coef = int32_t;
    using V = int32_t;
    using S = int64_t;
    static constexpr int kLanes = 1;

    static VP9_INLINE V load(const Coef* p) { return *p; }
    static VP9_INLINE V load4(const Coef* p) { return *p; }
    static VP9_INLINE V add(V a, V b) { return static_cast<V>(static_cast<uint32_t>(a) + static_cast<uint32_t>(b)); }
    static VP9_INLINE V sub(V a, V b) { return static_cast<V>(static_cast<uint32_t>(a) - static_cast<uint32_t>(b)); }
    static VP9_INLINE V neg(V a) { return sub(0, a); }
    template<int ca, int cb> static VP9_INLINE S mul2(V a, V b) { return static_cast<S>(a) * ca + static_cast<S>(b) * cb; }
    static VP9_INLINE S sadd(S a, S b) { return a + b; }
    static VP9_INLINE S ssub(S a, S b) { return a - b; }
    static VP9_INLINE V round14(S a) { return static_cast<V>((a + (1 << 13)) >> 14); }
};

template<class L> struct Transform {
    using V = typename L::V;
    using S = typename L::S;

    // Section 8.7.1.1
    template<int a, int b, int angle, int flip> static VP9_INLINE void B(V* T) {
        constexpr int c = cos64(angle), s = sin64(angle);
        const V x = L::round14(L::template mul2<c, -s>(T[a], T[b]));
        const V y = L::round14(L::template mul2<s, c>(T[a], T[b]));
        T[a] = flip ? y : x;
        T[b] = flip ? x : y;
    }
    template<int a, int b, int flip> static VP9_INLINE void H(V* T) {
        constexpr int p = flip ? b : a, q = flip ? a : b;
        const V x = T[p], y = T[q];
        T[p] = L::add(x, y);
        T[q] = L::sub(x, y);
    }
    template<int a, int b, int angle, int flip> static VP9_INLINE void SB(const V* T, S* s) {
        constexpr int c = cos64(angle), n = sin64(angle);
        s[flip ? b : a] = L::template mul2<c, -n>(T[a], T[b]);
        s[flip ? a : b] = L::template mul2<n, c>(T[a], T[b]);
    }
    template<int a, int b> static VP9_INLINE void SH(V* T, const S* s) {
        T[a] = L::round14(L::sadd(s[a], s[b]));
        T[b] = L::round14(L::ssub(s[a], s[b]));
    }

    // Section 8.7.1.3, the input is already permuted
    template<int n> static VP9_INLINE void dct_core(V* T) {
        constexpr int n0 = 1 << n, n1 = n0 >> 1, n2 = n0 >> 2, n3 = n0 >> 3;
        if constexpr (n == 2) B<0, 1, 16, 1>(T);
        else dct_core<n - 1>(T);
        unroll<n2>([&](auto i) VP9_INLINE_LAMBDA { B<n1 + i.v, n0 - 1 - i.v, 32 - brev(5, n1 + i.v), 0>(T); });
        if constexpr (n >= 3)
            unroll<n3>([&](auto i) VP9_INLINE_LAMBDA {
                unroll<2>([&](auto j) VP9_INLINE_LAMBDA {
                    H<n1 + 4 * i.v + 2 * j.v, n1 + 1 + 4 * i.v + 2 * j.v, j.v>(T);
                });
            });
        if constexpr (n == 5) {
            unroll<2>([&](auto i) VP9_INLINE_LAMBDA {
                unroll<2>([&](auto j) VP9_INLINE_LAMBDA {
                    B<n0 - n + 3 - n2 * j.v - 4 * i.v, n1 + n - 4 + n2 * j.v + 4 * i.v, 28 - 16 * i.v + 56 * j.v, 1>(T);
                });
            });
            unroll<2>([&](auto i) VP9_INLINE_LAMBDA {
                unroll<4>([&](auto j) VP9_INLINE_LAMBDA {
                    H<n1 + n3 * j.v + i.v, n1 + n2 - 5 + n3 * j.v - i.v, (j.v & 1)>(T);
                });
            });
        }
        if constexpr (n >= 4) {
            unroll<(n == 5) + 1>([&](auto i) VP9_INLINE_LAMBDA {
                unroll<2>([&](auto j) VP9_INLINE_LAMBDA {
                    B<n0 - n + 2 - i.v - n2 * j.v, n1 + n - 3 + i.v + n2 * j.v, 24 + 48 * j.v, 1>(T);
                });
            });
            unroll<2 * n - 6>([&](auto i) VP9_INLINE_LAMBDA {
                unroll<2>([&](auto j) VP9_INLINE_LAMBDA {
                    H<n1 + n2 * j.v + i.v, n1 + n2 - 1 + n2 * j.v - i.v, (j.v & 1)>(T);
                });
            });
        }
        if constexpr (n >= 3)
            unroll<n3>([&](auto i) VP9_INLINE_LAMBDA { B<n0 - n3 - 1 - i.v, n1 + n3 + i.v, 16, 1>(T); });
        unroll<n1>([&](auto i) VP9_INLINE_LAMBDA { H<i.v, n0 - 1 - i.v, 0>(T); });
    }
    template<int n> static VP9_INLINE void dct(V* T) {
        V P[1 << n];
        unroll<(1 << n)>([&](auto i) VP9_INLINE_LAMBDA { P[i.v] = T[brev(n, i.v)]; });
        dct_core<n>(P);
        unroll<(1 << n)>([&](auto i) VP9_INLINE_LAMBDA { T[i.v] = P[i.v]; });
    }

    // Section 8.7.1.6
    static VP9_INLINE void adst4(V* T) {
        const V a = T[0], b = T[1], c = T[2], d = T[3];
        const S r0 = L::sadd(L::template mul2<kSinPi1, kSinPi3>(a, b), L::template mul2<kSinPi4, kSinPi2>(c, d));
        const S r1 = L::sadd(L::template mul2<kSinPi2, kSinPi3>(a, b), L::template mul2<-kSinPi1, -kSinPi4>(c, d));
        const S r2 = L::sadd(L::template mul2<kSinPi3, 0>(a, b), L::template mul2<-kSinPi3, kSinPi3>(c, d));
        const S r3 = L::sadd(L::template mul2<kSinPi1 + kSinPi2, -kSinPi3>(a, b),
                             L::template mul2<kSinPi4 - kSinPi1, kSinPi2 - kSinPi4>(c, d));
        T[0] = L::round14(r0);
        T[1] = L::round14(r1);
        T[2] = L::round14(r2);
        T[3] = L::round14(r3);
    }

    // Section 8.7.1.4
    template<int n> static VP9_INLINE void adst_in(const V* T, V* P) {
        unroll<(1 << (n - 1))>([&](auto i) VP9_INLINE_LAMBDA {
            P[2 * i.v] = T[(1 << n) - 1 - 2 * i.v];
            P[2 * i.v + 1] = T[2 * i.v];
        });
    }

    // Section 8.7.1.7
    static VP9_INLINE void adst8(V* T) {
        V P[8];
        S s[8];
        adst_in<3>(T, P);
        unroll<4>([&](auto i) VP9_INLINE_LAMBDA { SB<2 * i.v, 1 + 2 * i.v, 30 - 8 * i.v, 1>(P, s); });
        unroll<4>([&](auto i) VP9_INLINE_LAMBDA { SH<i.v, 4 + i.v>(P, s); });
        unroll<2>([&](auto i) VP9_INLINE_LAMBDA { SB<4 + 3 * i.v, 5 + i.v, 24 - 16 * i.v, 1>(P, s); });
        unroll<2>([&](auto i) VP9_INLINE_LAMBDA { SH<4 + i.v, 6 + i.v>(P, s); });
        unroll<2>([&](auto i) VP9_INLINE_LAMBDA { H<i.v, 2 + i.v, 0>(P); });
        unroll<2>([&](auto i) VP9_INLINE_LAMBDA { B<2 + 4 * i.v, 3 + 4 * i.v, 16, 1>(P); });
        unroll<8>([&](auto i) VP9_INLINE_LAMBDA {
            constexpr int a = i.v >> 2, b = (i.v >> 1) & 1, c = i.v & 1;
            const V v = P[4 * (c ^ b) + 2 * (b ^ a) + a];
            T[i.v] = c ? L::neg(v) : v;
        });
    }

    // Section 8.7.1.8
    static VP9_INLINE void adst16(V* T) {
        V P[16];
        S s[16];
        adst_in<4>(T, P);
        unroll<8>([&](auto i) VP9_INLINE_LAMBDA { SB<2 * i.v, 1 + 2 * i.v, 31 - 4 * i.v, 1>(P, s); });
        unroll<8>([&](auto i) VP9_INLINE_LAMBDA { SH<i.v, 8 + i.v>(P, s); });
        unroll<4>([&](auto i) VP9_INLINE_LAMBDA { SB<8 + 2 * i.v, 9 + 2 * i.v, 28 - 16 * i.v, 1>(P, s); });
        unroll<4>([&](auto i) VP9_INLINE_LAMBDA { SH<8 + i.v, 12 + i.v>(P, s); });
        unroll<4>([&](auto i) VP9_INLINE_LAMBDA { H<i.v, 4 + i.v, 0>(P); });
        unroll<4>([&](auto k) VP9_INLINE_LAMBDA {
            constexpr int i = k.v >> 1, j = k.v & 1;
            SB<4 + 8 * i + 3 * j, 5 + 8 * i + j, 24 - 16 * j, 1>(P, s);
        });
        unroll<4>([&](auto k) VP9_INLINE_LAMBDA {
            constexpr int i = k.v >> 1, j = k.v & 1;
            SH<4 + 8 * j + i, 6 + 8 * j + i>(P, s);
        });
        unroll<4>([&](auto k) VP9_INLINE_LAMBDA {
            constexpr int i = k.v >> 1, j = k.v & 1;
            H<8 * j + i, 2 + 8 * j + i, 0>(P);
        });
        unroll<4>([&](auto k) VP9_INLINE_LAMBDA {
            constexpr int i = k.v >> 1, j = k.v & 1;
            B<2 + 4 * j + 8 * i, 3 + 4 * j + 8 * i, 48 + 64 * (i ^ j), 0>(P);
        });
        unroll<16>([&](auto k) VP9_INLINE_LAMBDA {
            constexpr int a = k.v >> 3, b = (k.v >> 2) & 1, c = (k.v >> 1) & 1, d = k.v & 1;
            const V v = P[8 * (d ^ c) + 4 * (c ^ b) + 2 * (b ^ a) + a];
            T[k.v] = (k.v == 1 || k.v == 3 || k.v == 13 || k.v == 15) ? L::neg(v) : v;
        });
    }

    template<int n, bool adst> static VP9_INLINE void run(V* T) {
        if constexpr (!adst) dct<n>(T);
        else if constexpr (n == 2) adst4(T);
        else if constexpr (n == 3) adst8(T);
        else adst16(T);
    }
};

VP9_INLINE int clip_px(int v, int max) { return v < 0 ? 0 : (v > max ? max : v); }

template<class L> struct PixelOf;
template<> struct PixelOf<LanesI16> { using type = uint8_t; };
template<> struct PixelOf<LanesI32> { using type = uint16_t; };

// Section 8.7.2 and step 4 of 8.6.2. The coefficients are stored by columns; only the first rows and
// cols of them can be different from 0.
template<class L, int n, bool row_adst, bool col_adst>
inline void inverse_transform_add(typename PixelOf<L>::type* dst, ptrdiff_t stride, const typename L::Coef* coef,
                                  int rows, int cols, int max) {
    using V = typename L::V;
    using Coef = typename L::Coef;
    constexpr int n0 = 1 << n, lanes = L::kLanes < n0 ? L::kLanes : n0, shift = n + 2 < 6 ? n + 2 : 6;
    alignas(16) Coef tmp[n0 * n0];
    V T[n0];
    const auto get = [](const Coef* p) VP9_INLINE_LAMBDA { return lanes == 4 ? L::load4(p) : L::load(p); };

    int done = 0;
    for (; done < rows; done += lanes) {
        for (int j = 0; j < n0; ++j) T[j] = j < cols ? get(coef + j * n0 + done) : V{};
        Transform<L>::template run<n, row_adst>(T);
        if constexpr (lanes == 1) {
            for (int j = 0; j < n0; ++j) tmp[done * n0 + j] = T[j];
        } else if constexpr (lanes == 4) {
            const V a = zip_lo(T[0], T[2]), b = zip_lo(T[1], T[3]);
            store(tmp, zip_lo(a, b));
            store(tmp + 8, zip_hi(a, b));
        } else {
            for (int j = 0; j < n0; j += 8) {
                transpose8(T + j);
                for (int r = 0; r < 8; ++r) store(tmp + (done + r) * n0 + j, T[j + r]);
            }
        }
    }
    for (int c = 0; c < n0; c += lanes) {
        for (int i = 0; i < n0; ++i) T[i] = i < done ? get(tmp + i * n0 + c) : V{};
        Transform<L>::template run<n, col_adst>(T);
        for (int i = 0; i < n0; ++i) {
            auto* d = dst + i * stride + c;
            if constexpr (lanes == 1) {
                *d = static_cast<uint16_t>(clip_px(*d + (((T[i] >> (shift - 1)) + 1) >> 1), max));
            } else {
                // The same as Round2, without the overflow of the addition
                const V r = ((T[i] >> (shift - 1)) + 1) >> 1;
                if constexpr (lanes == 4) {
                    uint8_t p[8] = {d[0], d[1], d[2], d[3], 0, 0, 0, 0};
                    store_px4(d, vclip(load_px(p) + r, splat(0), splat(255)));
                } else {
                    store_px(d, vclip(load_px(d) + r, splat(0), splat(255)));
                }
            }
        }
    }
}

// Section 8.7.1.10, both passes
template<class Px, class Coef> inline void inverse_wht_add(Px* dst, ptrdiff_t stride, const Coef* coef, int max) {
    int32_t t[4][4];
    const auto wht = [](int32_t a, int32_t c, int32_t d, int32_t b, int32_t* o, int step) VP9_INLINE_LAMBDA {
        a += c;
        d -= b;
        const int32_t e = (a - d) >> 1;
        b = e - b;
        c = e - c;
        o[0] = a - b;
        o[step] = b;
        o[2 * step] = c;
        o[3 * step] = d + c;
    };
    // Bounded, so that a damaged stream cannot overflow the additions
    const auto in = [](Coef v) VP9_INLINE_LAMBDA {
        return static_cast<int32_t>(std::clamp<int32_t>(v, -(1 << 24), 1 << 24)) >> 2;
    };
    for (int i = 0; i < 4; ++i) wht(in(coef[i]), in(coef[4 + i]), in(coef[8 + i]), in(coef[12 + i]), t[i], 1);
    for (int j = 0; j < 4; ++j) {
        int32_t o[4];
        wht(t[0][j], t[1][j], t[2][j], t[3][j], o, 1);
        for (int i = 0; i < 4; ++i) dst[i * stride + j] = static_cast<Px>(clip_px(dst[i * stride + j] + o[i], max));
    }
}

template<class L> inline void reconstruct_add(typename PixelOf<L>::type* dst, ptrdiff_t stride,
                                              const typename L::Coef* coef, int tx_size, int tx_type, int rows,
                                              int cols, int max) {
    using Fn = void (*)(typename PixelOf<L>::type*, ptrdiff_t, const typename L::Coef*, int, int, int);
    // tx_type: 0 DCT_DCT, 1 ADST_DCT (columns with ADST), 2 DCT_ADST (rows with ADST), 3 ADST_ADST
    static constexpr Fn kFn[4][4] = {
        {inverse_transform_add<L, 2, false, false>, inverse_transform_add<L, 2, false, true>,
         inverse_transform_add<L, 2, true, false>, inverse_transform_add<L, 2, true, true>},
        {inverse_transform_add<L, 3, false, false>, inverse_transform_add<L, 3, false, true>,
         inverse_transform_add<L, 3, true, false>, inverse_transform_add<L, 3, true, true>},
        {inverse_transform_add<L, 4, false, false>, inverse_transform_add<L, 4, false, true>,
         inverse_transform_add<L, 4, true, false>, inverse_transform_add<L, 4, true, true>},
        {inverse_transform_add<L, 5, false, false>, nullptr, nullptr, nullptr},
    };
    if (rows == 1 && cols == 1 && tx_type == 0) {
        // Only the DC coefficient: all samples get the same value
        const int64_t c = cos64(16);
        const int64_t a = (coef[0] * c + (1 << 13)) >> 14, b = (a * c + (1 << 13)) >> 14;
        const int shift = tx_size + 4 < 6 ? tx_size + 4 : 6, n0 = 4 << tx_size;
        const int r = static_cast<int>(std::clamp<int64_t>((b + (1 << (shift - 1))) >> shift, -max, max));
        for (int i = 0; i < n0; ++i, dst += stride) {
            if (n0 == 4) {
                for (int j = 0; j < 4; ++j) dst[j] = static_cast<typename PixelOf<L>::type>(clip_px(dst[j] + r, max));
            } else {
                for (int j = 0; j < n0; j += 8)
                    store_px(dst + j, vclip(load_px(dst + j) + splat(r), splat(0), splat(max)));
            }
        }
        return;
    }
    kFn[tx_size][tx_type](dst, stride, coef, rows, cols, max);
}

// ============================================================================
// Intra prediction (section 8.5.1)
// ============================================================================
enum IntraMode : int {
    DC_PRED = 0, V_PRED, H_PRED, D45_PRED, D135_PRED, D117_PRED, D153_PRED, D207_PRED, D63_PRED, TM_PRED,
};

// above[-1 .. 2 * size - 1], left[0 .. size - 1]
template<class Px> inline void intra_predict(Px* dst, ptrdiff_t stride, int mode, int size, const Px* above,
                                             const Px* left, bool have_left, bool have_above, int max) {
    const auto avg2 = [](int a, int b) VP9_INLINE_LAMBDA { return static_cast<Px>((a + b + 1) >> 1); };
    const auto avg3 = [](int a, int b, int c) VP9_INLINE_LAMBDA { return static_cast<Px>((a + 2 * b + c + 2) >> 2); };
    const auto at = [&](int i, int j) VP9_INLINE_LAMBDA -> Px& { return dst[i * stride + j]; };
    const size_t row_bytes = static_cast<size_t>(size) * sizeof(Px);

    switch (mode) {
    case V_PRED:
        for (int i = 0; i < size; ++i) std::memcpy(&at(i, 0), above, row_bytes);
        break;
    case H_PRED:
        for (int i = 0; i < size; ++i) std::fill_n(&at(i, 0), size, left[i]);
        break;
    case D207_PRED: {
        // pred[ i ][ j ] depends on i + j / 2 and on j & 1 alone
        Px e[32 * 3];
        for (int i = 0; i < size; ++i) {
            const int a = left[i], b = left[std::min(i + 1, size - 1)], c = left[std::min(i + 2, size - 1)];
            e[2 * i] = avg2(a, b);
            e[2 * i + 1] = avg3(a, b, c);
        }
        std::fill_n(e + 2 * size - 2, size + 2, left[size - 1]);
        for (int i = 0; i < size; ++i) std::memcpy(&at(i, 0), e + 2 * i, row_bytes);
        break;
    }
    case D45_PRED: {
        Px e[64];
        for (int k = 0; k < 2 * size - 2; ++k) e[k] = avg3(above[k], above[k + 1], above[k + 2]);
        e[2 * size - 2] = above[2 * size - 1];
        for (int i = 0; i < size; ++i) std::memcpy(&at(i, 0), e + i, row_bytes);
        break;
    }
    case D63_PRED: {
        Px e[2][48];
        for (int k = 0; k < size + size / 2; ++k) {
            e[0][k] = avg2(above[k], above[k + 1]);
            e[1][k] = avg3(above[k], above[k + 1], above[k + 2]);
        }
        for (int i = 0; i < size; ++i) std::memcpy(&at(i, 0), e[i & 1] + i / 2, row_bytes);
        break;
    }
    case D117_PRED:
        for (int j = 0; j < size; ++j) at(0, j) = avg2(above[j - 1], above[j]);
        at(1, 0) = avg3(left[0], above[-1], above[0]);
        for (int j = 1; j < size; ++j) at(1, j) = avg3(above[j - 2], above[j - 1], above[j]);
        at(2, 0) = avg3(above[-1], left[0], left[1]);
        for (int i = 3; i < size; ++i) at(i, 0) = avg3(left[i - 3], left[i - 2], left[i - 1]);
        for (int i = 2; i < size; ++i) std::memcpy(&at(i, 1), &at(i - 2, 0), row_bytes - sizeof(Px));
        break;
    case D135_PRED: {
        // One line along the edge, from the bottom left to the top right
        Px line[64 + 1], e[64];
        for (int i = 0; i < size; ++i) line[i] = left[size - 1 - i];
        for (int j = 0; j <= size; ++j) line[size + j] = above[j - 1];
        for (int k = 0; k < 2 * size - 1; ++k) e[k] = avg3(line[k], line[k + 1], line[k + 2]);
        for (int i = 0; i < size; ++i) std::memcpy(&at(i, 0), e + size - 1 - i, row_bytes);
        break;
    }
    case D153_PRED:
        at(0, 0) = avg2(left[0], above[-1]);
        for (int i = 1; i < size; ++i) at(i, 0) = avg2(left[i - 1], left[i]);
        at(0, 1) = avg3(left[0], above[-1], above[0]);
        at(1, 1) = avg3(above[-1], left[0], left[1]);
        for (int i = 2; i < size; ++i) at(i, 1) = avg3(left[i - 2], left[i - 1], left[i]);
        for (int j = 2; j < size; ++j) at(0, j) = avg3(above[j - 3], above[j - 2], above[j - 1]);
        for (int i = 1; i < size; ++i) std::memcpy(&at(i, 2), &at(i - 1, 0), row_bytes - 2 * sizeof(Px));
        break;
    case TM_PRED:
        for (int i = 0; i < size; ++i) {
            const int d = left[i] - above[-1];
            if (size == 4) {
                for (int j = 0; j < 4; ++j) at(i, j) = static_cast<Px>(clip_px(above[j] + d, max));
            } else {
                for (int j = 0; j < size; j += 8)
                    store_px(&at(i, j), vclip(load_px(above + j) + splat(d), splat(0), splat(max)));
            }
        }
        break;
    default: { // DC_PRED
        int sum = 0, avg = (max + 1) >> 1;
        if (have_left) for (int k = 0; k < size; ++k) sum += left[k];
        if (have_above) for (int k = 0; k < size; ++k) sum += above[k];
        if (have_left && have_above) avg = (sum + size) / (2 * size);
        else if (have_left || have_above) avg = (sum + size / 2) / size;
        for (int i = 0; i < size; ++i) std::fill_n(&at(i, 0), size, static_cast<Px>(avg));
        break;
    }
    }
}

// ============================================================================
// Inter prediction (section 8.5.2.4)
// ============================================================================
template<bool avg, class Px> VP9_INLINE void put_px(Px* d, I16x8 v, int w) {
    if (w >= 8) {
        if constexpr (avg) v = (v + load_px(d) + 1) >> 1;
        store_px(d, v);
    } else {
        if constexpr (avg) {
            Px t[8] = {d[0], d[1], d[2], d[3], 0, 0, 0, 0};
            v = ((v & I16x8{-1, -1, -1, -1, 0, 0, 0, 0}) + load_px(t) + 1) >> 1;
        }
        store_px4(d, v);
    }
}

// One 8 tap pass along step (1: horizontal, stride: vertical)
template<bool avg, class Px> inline void convolve(const Px* src, ptrdiff_t src_stride, ptrdiff_t step, Px* dst,
                                                  ptrdiff_t dst_stride, int w, int h, const int16_t* filter, int max) {
    if constexpr (sizeof(Px) == 1) {
        U16x8 f[8];
        for (int t = 0; t < 8; ++t) f[t] = reinterpret_cast<U16x8>(splat(filter[t]));
        // The sum lies in -14000..47000: with this offset it fits into 16 signed bits
        const U16x8 bias = reinterpret_cast<U16x8>(splat(64 - 16384));
        for (; h > 0; --h, src += src_stride, dst += dst_stride)
            for (int x = 0; x < w; x += 8) {
                const Px* s = src + x - 3 * step;
                U16x8 sum = bias;
                for (int t = 0; t < 8; ++t) sum += reinterpret_cast<U16x8>(load_px(s + t * step)) * f[t];
                const I16x8 v = (reinterpret_cast<I16x8>(sum) >> 7) + 128;
                put_px<avg>(dst + x, vclip(v, splat(0), splat(255)), w);
            }
    } else {
        I16x8 f[4];
        for (int t = 0; t < 4; ++t) f[t] = zip_lo(splat(filter[2 * t]), splat(filter[2 * t + 1]));
        for (; h > 0; --h, src += src_stride, dst += dst_stride)
            for (int x = 0; x < w; x += 8) {
                const Px* s = src + x - 3 * step;
                I32x4 lo = splat32(64), hi = splat32(64);
                for (int t = 0; t < 4; ++t) {
                    const I16x8 a = load_px(s + 2 * t * step), b = load_px(s + (2 * t + 1) * step);
                    lo += madd(zip_lo(a, b), f[t]);
                    hi += madd(zip_hi(a, b), f[t]);
                }
                put_px<avg>(dst + x, vclip(narrow(lo >> 7, hi >> 7), splat(0), splat(max)), w);
            }
    }
}

template<bool avg, class Px> inline void copy_block(const Px* src, ptrdiff_t src_stride, Px* dst,
                                                    ptrdiff_t dst_stride, int w, int h) {
    for (; h > 0; --h, src += src_stride, dst += dst_stride) {
        if constexpr (!avg) std::memcpy(dst, src, static_cast<size_t>(w) * sizeof(Px));
        else for (int x = 0; x < w; x += 8) put_px<true>(dst + x, load_px(src + x), w);
    }
}

// Prediction without scaling: src points to the sample at the whole part of the position
template<bool avg, class Px> inline void predict_unscaled(const Px* src, ptrdiff_t src_stride, Px* dst,
                                                          ptrdiff_t dst_stride, int w, int h, int fx, int fy,
                                                          const int16_t (*filters)[8], int max) {
    if (!fx && !fy) {
        copy_block<avg>(src, src_stride, dst, dst_stride, w, h);
    } else if (!fy) {
        convolve<avg>(src, src_stride, 1, dst, dst_stride, w, h, filters[fx], max);
    } else if (!fx) {
        convolve<avg>(src, src_stride, src_stride, dst, dst_stride, w, h, filters[fy], max);
    } else {
        alignas(16) Px tmp[(64 + 8) * 64];
        convolve<false>(src - 3 * src_stride, src_stride, 1, tmp, 64, w, h + 7, filters[fx], max);
        convolve<avg>(tmp + 3 * 64, 64, 64, dst, dst_stride, w, h, filters[fy], max);
    }
}

// ============================================================================
// Loop filter (section 8.8.5), 8 samples along the edge at once
// ============================================================================
struct EdgeLimits {
    int limit, blimit, thresh, bit_depth;
};

// s[0..7] = p7..p0, s[8..15] = q0..q7. size: 0 4 tap, 1 8 tap, 2 16 tap.
// Returns how many samples on each side may have changed.
template<int size> VP9_INLINE int filter_edge(I16x8* s, const EdgeLimits& e, I16x8 lanes) {
    const int bd = e.bit_depth - 8;
    I16x8 &p3 = s[4], &p2 = s[5], &p1 = s[6], &p0 = s[7], &q0 = s[8], &q1 = s[9], &q2 = s[10], &q3 = s[11];
    const auto any = [](I16x8 m) VP9_INLINE_LAMBDA {
        typedef uint64_t U64x2 __attribute__((vector_size(16)));
        const U64x2 b = reinterpret_cast<U64x2>(m);
        return (b[0] | b[1]) != 0;
    };
    const auto all = [&](I16x8 m) VP9_INLINE_LAMBDA { return !any(~m); };

    const I16x8 dp = absdiff(p1, p0), dq = absdiff(q1, q0);
    I16x8 d = vmax(vmax(vmax(absdiff(p3, p2), absdiff(p2, p1)), dp), vmax(vmax(dq, absdiff(q2, q1)), absdiff(q3, q2)));
    const I16x8 mask = lanes & (d <= splat(e.limit << bd)) &
                       (absdiff(p0, q0) * 2 + (absdiff(p1, q1) >> 1) <= splat(e.blimit << bd));
    if (!any(mask)) return 0;

    const I16x8 one = splat(1 << bd);
    I16x8 flat = splat(0), flat2 = splat(0);
    if constexpr (size >= 1) {
        d = vmax(vmax(vmax(dp, dq), vmax(absdiff(p2, p0), absdiff(q2, q0))), vmax(absdiff(p3, p0), absdiff(q3, q0)));
        flat = mask & (d <= one);
    }
    if constexpr (size >= 2) {
        if (any(flat)) {
            d = splat(0);
            for (int i = 0; i < 4; ++i) d = vmax(d, vmax(absdiff(s[i], p0), absdiff(s[15 - i], q0)));
            flat2 = flat & (d <= one);
        }
    }

    // All values are read before anything is written
    I16x8 o[16];
    for (int i = 0; i < 16; ++i) o[i] = s[i];

    if (!all(flat | ~mask)) { // section 8.8.5.2
        const I16x8 hev = vmax(dp, dq) > splat(e.thresh << bd);
        const I16x8 lo = splat(-(128 << bd)), hi = splat((128 << bd) - 1), off = splat(128 << bd);
        const I16x8 ps1 = o[6] - off, ps0 = o[7] - off, qs0 = o[8] - off, qs1 = o[9] - off;
        I16x8 f = vclip(ps1 - qs1, lo, hi) & hev;
        f = vclip(f + 3 * (qs0 - ps0), lo, hi);
        const I16x8 f1 = vclip(f + 4, lo, hi) >> 3, f2 = vclip(f + 3, lo, hi) >> 3;
        const I16x8 f3 = ((f1 + 1) >> 1) & ~hev;
        const I16x8 m = mask & ~flat;
        q0 = select(m, vclip(qs0 - f1, lo, hi) + off, q0);
        p0 = select(m, vclip(ps0 + f2, lo, hi) + off, p0);
        q1 = select(m, vclip(qs1 - f3, lo, hi) + off, q1);
        p1 = select(m, vclip(ps1 + f3, lo, hi) + off, p1);
    }
    // Section 8.8.5.3 with a running sum
    const auto wide = [&](int log2, I16x8 m) VP9_INLINE_LAMBDA {
        const int n = (1 << (log2 - 1)) - 1;
        const auto x = [&](int i) VP9_INLINE_LAMBDA {
            return reinterpret_cast<U16x8>(o[8 + std::clamp(i, -(n + 1), n)]);
        };
        U16x8 sum = reinterpret_cast<U16x8>(splat(1 << (log2 - 1)));
        for (int j = -n; j <= n; ++j) sum += x(j - n);
        for (int i = -n; i < n; ++i) {
            s[8 + i] = select(m, reinterpret_cast<I16x8>((sum + x(i)) >> log2), s[8 + i]);
            sum += x(i + 1 + n) - x(i - n);
        }
    };
    int changed = 2;
    if constexpr (size >= 1) {
        const I16x8 m = flat & ~flat2;
        if (any(m)) {
            wide(3, m);
            changed = 3;
        }
    }
    if constexpr (size >= 2) {
        if (any(flat2)) {
            wide(4, flat2);
            changed = 7;
        }
    }
    return changed;
}

// Filters count (at most 8) samples of an edge. p points to q0 of the first; vertical means that the
// boundary runs from top to bottom.
template<int size, bool vertical, class Px>
inline void filter_samples(Px* p, ptrdiff_t stride, const EdgeLimits& e, int count) {
    constexpr int reach = size == 2 ? 8 : 4;
    const I16x8 lanes = I16x8{0, 1, 2, 3, 4, 5, 6, 7} < splat(count);
    I16x8 s[16] = {};
    if constexpr (!vertical) {
        for (int i = -reach; i < reach; ++i) s[8 + i] = load_px(p + i * stride) & lanes;
        const int n = filter_edge<size>(s, e, lanes);
        if (count == 8) {
            for (int i = -n; i < n; ++i) store_px(p + i * stride, s[8 + i]);
            return;
        }
        for (int i = -n; i < n; ++i)
            for (int k = 0; k < count; ++k) p[i * stride + k] = static_cast<Px>(s[8 + i][k]);
    } else {
        for (int k = -reach; k < reach; k += 8) {
            for (int r = 0; r < 8; ++r) s[8 + k + r] = load_px(p + r * stride + k);
            transpose8(s + 8 + k);
            for (int r = 0; r < 8; ++r) s[8 + k + r] &= lanes;
        }
        const int n = filter_edge<size>(s, e, lanes);
        if (n == 0) return;
        if (n > 4) {
            for (int k = -8; k < 8; k += 8) {
                transpose8(s + 8 + k);
                for (int r = 0; r < count; ++r) store_px(p + r * stride + k, s[8 + k + r]);
            }
        } else {
            transpose8(s + 4);
            for (int r = 0; r < count; ++r) store_px(p + r * stride - 4, s[4 + r]);
        }
    }
}

template<class Px> inline void filter_edge_samples(Px* p, ptrdiff_t stride, bool vertical, int size,
                                                   const EdgeLimits& e, int count) {
    using Fn = void (*)(Px*, ptrdiff_t, const EdgeLimits&, int);
    static constexpr Fn kFn[2][3] = {
        {filter_samples<0, false, Px>, filter_samples<1, false, Px>, filter_samples<2, false, Px>},
        {filter_samples<0, true, Px>, filter_samples<1, true, Px>, filter_samples<2, true, Px>},
    };
    kFn[vertical][size](p, stride, e, count);
}

} // namespace media::vp9_detail

#undef VP9_INLINE_LAMBDA
#undef VP9_INLINE

#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC diagnostic pop
#endif
