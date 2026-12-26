// Software pipeline pixel format conversion: per-format pack/unpack templates and half floats
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "abi/endian.h"
#include "core/pipe.h"
#include "core/shader/fmath.h"
#include "core/shader/vec.h"

namespace gpu::sw {

// Base + Mem offset as integer arithmetic: a null base means Mem.vram holds CPU addresses.
template <class T> T* mem_at(T* base, uint64_t off) { return reinterpret_cast<T*>(reinterpret_cast<uintptr_t>(base) + off); }

using abi::PipeFmt;

inline uint16_t ld16(const uint8_t* p) {
    uint16_t v;
    __builtin_memcpy(&v, p, 2);
    return abi::le16_to_cpu(v);
}
inline uint32_t ld32(const uint8_t* p) {
    uint32_t v;
    __builtin_memcpy(&v, p, 4);
    return abi::le32_to_cpu(v);
}
inline VU le32(VU v) {
    // Per lane: LLVM's 32-bit SPARC backend runs out of memory legalizing a vector bswap
    if constexpr (__BYTE_ORDER__ == __ORDER_BIG_ENDIAN__)
        for (int l = 0; l < 4; ++l) v[l] = __builtin_bswap32(v[l]);
    return v;
}
inline float ldf(const uint8_t* p) { return fmath::from_bits(ld32(p)); }
inline void st16(uint8_t* p, uint16_t v) {
    v = abi::cpu_to_le16(v);
    __builtin_memcpy(p, &v, 2);
}
inline void st32(uint8_t* p, uint32_t v) {
    v = abi::cpu_to_le32(v);
    __builtin_memcpy(p, &v, 4);
}
inline void stf(uint8_t* p, float f) { st32(p, fmath::bits(f)); }

// Round to nearest even, Inf / NaN preserved, overflow to Inf, denormals produced.
inline uint16_t f2h(float f) {
    const uint32_t x = fmath::bits(f), s = (x >> 16) & 0x8000u, ax = x & 0x7fffffffu;
    if (ax >= 0x7f800000u) return static_cast<uint16_t>(s | 0x7c00u | (ax > 0x7f800000u ? 0x200u | (ax >> 13 & 0x3ffu) : 0u));
    if (ax >= 0x477ff000u) return static_cast<uint16_t>(s | 0x7c00u);
    if (ax < 0x38800000u) {
        if (ax < 0x33000000u) return static_cast<uint16_t>(s);
        const uint32_t m = (ax & 0x7fffffu) | 0x800000u, sh = 126u - (ax >> 23);
        uint32_t h = m >> sh;
        const uint32_t rem = m & ((1u << sh) - 1), half = 1u << (sh - 1);
        if (rem > half || (rem == half && (h & 1))) ++h;
        return static_cast<uint16_t>(s | h);
    }
    uint32_t h = (ax >> 13) - (112u << 10);
    const uint32_t rem = ax & 0x1fffu;
    if (rem > 0x1000u || (rem == 0x1000u && (h & 1))) ++h;
    return static_cast<uint16_t>(s | h);
}

inline float h2f(uint16_t h) {
    const uint32_t s = (h & 0x8000u) << 16, e = (h >> 10) & 0x1fu, m = h & 0x3ffu;
    if (!e) {
        const float v = static_cast<float>(m) * (1.0f / 16777216.0f);
        return s ? -v : v;
    }
    if (e == 31) return fmath::from_bits(s | 0x7f800000u | (m << 13));
    return fmath::from_bits(s | ((e + 112u) << 23) | (m << 13));
}

// Unsigned floats with a 5-bit exponent and M mantissa bits (EXT_packed_float): negative values become 0, values
// above the largest finite one saturate, rounding is to nearest even.
template <uint32_t M> inline uint32_t f2uf(float f) {
    const uint32_t x = fmath::bits(f), e = x >> 23, max = (31u << M) - 1u;
    if ((x & 0x7fffffffu) > 0x7f800000u) return max + 2u; // NaN
    if (x >> 31) return 0u;
    if (e == 255u) return max + 1u;
    const bool denorm = e < 113u;
    const uint32_t sh = denorm ? 136u - M - e : 23u - M;
    if (sh > 25u) return 0u;
    const uint32_t v = denorm ? (x & 0x7fffffu) | 0x800000u : x - (112u << 23), rem = v & ((1u << sh) - 1u), half = 1u << (sh - 1u);
    const uint32_t r = v >> sh, n = r + (rem > half || (rem == half && (r & 1u)) ? 1u : 0u);
    return n < max ? n : max;
}
template <uint32_t M> inline float uf2f(uint32_t v) {
    const uint32_t e = v >> M & 31u, m = v & ((1u << M) - 1u);
    if (!e) return static_cast<float>(m) * fmath::from_bits((113u - M) << 23);
    return fmath::from_bits((e == 31u ? 255u : e + 112u) << 23 | m << (23u - M));
}
inline uint32_t pack_r11g11b10f(const float c[3]) { return f2uf<6>(c[0]) | f2uf<6>(c[1]) << 11 | f2uf<5>(c[2]) << 22; }
inline void unpack_r11g11b10f(uint32_t v, float o[3]) { o[0] = uf2f<6>(v & 0x7ffu), o[1] = uf2f<6>(v >> 11 & 0x7ffu), o[2] = uf2f<5>(v >> 22); }

// Nine mantissa bits per component with a shared 5-bit exponent (EXT_texture_shared_exponent)
inline uint32_t pack_rgb9e5(const float c[3]) {
    float v[3], top = 0.0f;
    for (int i = 0; i < 3; ++i) {
        v[i] = !(c[i] > 0.0f) ? 0.0f : c[i] < 65408.0f ? c[i] : 65408.0f;
        top = v[i] > top ? v[i] : top;
    }
    const uint32_t te = fmath::bits(top) >> 23; // biased floor(log2(top))
    uint32_t e = te > 111u ? te - 111u : 0u;
    auto scale = [&e] { return fmath::from_bits((151u - e) << 23); }; // 2^(24 - e)
    if (static_cast<uint32_t>(top * scale() + 0.5f) == 512u) ++e;
    uint32_t r = e << 27;
    for (int i = 0; i < 3; ++i) r |= static_cast<uint32_t>(v[i] * scale() + 0.5f) << 9 * i;
    return r;
}
inline void unpack_rgb9e5(uint32_t v, float o[3]) {
    const float s = fmath::from_bits((103u + (v >> 27)) << 23); // 2^(e - 24)
    for (int i = 0; i < 3; ++i) o[i] = static_cast<float>(v >> 9 * i & 0x1ffu) * s;
}

namespace detail {
struct U8Table {
    float v[256];
};
constexpr U8Table make_u8() {
    U8Table t{};
    for (int i = 0; i < 256; ++i) t.v[i] = static_cast<float>(i) / 255.0f;
    return t;
}
inline constexpr U8Table kU8 = make_u8();
} // namespace detail

inline float un8(uint32_t v) { return detail::kU8.v[v & 0xff]; }
inline float unorm_f(uint32_t v, uint32_t max) { return static_cast<float>(v) / static_cast<float>(max); }
// Exact round to nearest (max < 2^24); without SSE2 in integer math, as x87 float to integer conversion is slow
inline uint32_t unorm(float f, uint32_t max) {
#ifdef __SSE2__
    return static_cast<uint32_t>(static_cast<int32_t>(static_cast<double>(fmath::clamp(f, 0.0f, 1.0f)) * max + 0.5));
#else
    const uint32_t u = fmath::bits(f), e = u >> 23;
    if (u >= 0x3f800000u) return u < 0x7f800001u ? max : 0; // >= 1, +Inf; NaN and negative give 0
    if (e < 127 - 33) return 0;
    const uint32_t sh = 150 - e;
    return static_cast<uint32_t>((static_cast<uint64_t>((u & 0x7fffffu) | 0x800000u) * max + (1ull << (sh - 1))) >> sh);
#endif
}
inline VU unorm(VF f, uint32_t max) {
#ifdef __SSE2__
    typedef double VD __attribute__((vector_size(32)));
    const VD d = __builtin_convertvector(vsat(f), VD) * static_cast<double>(max) + 0.5;
    return reinterpret_cast<VU>(__builtin_convertvector(d, VI));
#else
    return VU{unorm(f[0], max), unorm(f[1], max), unorm(f[2], max), unorm(f[3], max)};
#endif
}
inline uint32_t unorm24(float f) { return unorm(f, 16777215u); }

// Channels of four 8-bit unorm components at bit `shift` of words, as un8
inline VF un8(VU w, uint32_t shift) { return __builtin_convertvector(reinterpret_cast<VI>((w >> shift) & 255u), VF) / splat(255.0f); }

// Formats of four 8-bit unorm channels, moved as 32-bit words; red at bit kWordRed, blue at 16 - kWordRed
template <PipeFmt F> constexpr bool kWord8 = F == PipeFmt::kB8G8R8A8Unorm || F == PipeFmt::kR8G8B8A8Unorm;
template <PipeFmt F> constexpr uint32_t kWordRed = F == PipeFmt::kB8G8R8A8Unorm ? 16 : 0;

// Color render target formats (also sampled); missing components read as 0, alpha as 1.
template <PipeFmt F> struct Px;

template <> struct Px<PipeFmt::kB8G8R8A8Unorm> {
    static constexpr uint32_t kBytes = 4;
    static constexpr bool kUnorm = true;
    static void unpack(const uint8_t* p, float o[4]) { o[0] = un8(p[2]), o[1] = un8(p[1]), o[2] = un8(p[0]), o[3] = un8(p[3]); }
    static void pack(const float c[4], uint8_t* p) {
        p[0] = static_cast<uint8_t>(unorm(c[2], 255)), p[1] = static_cast<uint8_t>(unorm(c[1], 255));
        p[2] = static_cast<uint8_t>(unorm(c[0], 255)), p[3] = static_cast<uint8_t>(unorm(c[3], 255));
    }
};
template <> struct Px<PipeFmt::kR8G8B8A8Unorm> {
    static constexpr uint32_t kBytes = 4;
    static constexpr bool kUnorm = true;
    static void unpack(const uint8_t* p, float o[4]) { o[0] = un8(p[0]), o[1] = un8(p[1]), o[2] = un8(p[2]), o[3] = un8(p[3]); }
    static void pack(const float c[4], uint8_t* p) {
        for (int i = 0; i < 4; ++i) p[i] = static_cast<uint8_t>(unorm(c[i], 255));
    }
};
template <> struct Px<PipeFmt::kB5G6R5Unorm> {
    static constexpr uint32_t kBytes = 2;
    static constexpr bool kUnorm = true;
    static void unpack(const uint8_t* p, float o[4]) {
        const uint32_t v = ld16(p);
        o[0] = unorm_f(v >> 11, 31), o[1] = unorm_f((v >> 5) & 63, 63), o[2] = unorm_f(v & 31, 31), o[3] = 1.0f;
    }
    static void pack(const float c[4], uint8_t* p) {
        st16(p, static_cast<uint16_t>(unorm(c[0], 31) << 11 | unorm(c[1], 63) << 5 | unorm(c[2], 31)));
    }
};
template <> struct Px<PipeFmt::kB4G4R4A4Unorm> {
    static constexpr uint32_t kBytes = 2;
    static constexpr bool kUnorm = true;
    static void unpack(const uint8_t* p, float o[4]) {
        const uint32_t v = ld16(p);
        o[0] = unorm_f((v >> 8) & 15, 15), o[1] = unorm_f((v >> 4) & 15, 15), o[2] = unorm_f(v & 15, 15);
        o[3] = unorm_f(v >> 12, 15);
    }
    static void pack(const float c[4], uint8_t* p) {
        st16(p, static_cast<uint16_t>(unorm(c[3], 15) << 12 | unorm(c[0], 15) << 8 | unorm(c[1], 15) << 4 | unorm(c[2], 15)));
    }
};
template <> struct Px<PipeFmt::kB5G5R5A1Unorm> {
    static constexpr uint32_t kBytes = 2;
    static constexpr bool kUnorm = true;
    static void unpack(const uint8_t* p, float o[4]) {
        const uint32_t v = ld16(p);
        o[0] = unorm_f((v >> 10) & 31, 31), o[1] = unorm_f((v >> 5) & 31, 31), o[2] = unorm_f(v & 31, 31);
        o[3] = static_cast<float>(v >> 15);
    }
    static void pack(const float c[4], uint8_t* p) {
        st16(p, static_cast<uint16_t>(unorm(c[3], 1) << 15 | unorm(c[0], 31) << 10 | unorm(c[1], 31) << 5 | unorm(c[2], 31)));
    }
};
template <> struct Px<PipeFmt::kB8G8R8Unorm> {
    static constexpr uint32_t kBytes = 3;
    static constexpr bool kUnorm = true;
    static void unpack(const uint8_t* p, float o[4]) { o[0] = un8(p[2]), o[1] = un8(p[1]), o[2] = un8(p[0]), o[3] = 1.0f; }
    static void pack(const float c[4], uint8_t* p) {
        for (int i = 0; i < 3; ++i) p[2 - i] = static_cast<uint8_t>(unorm(c[i], 255));
    }
};
template <> struct Px<PipeFmt::kX8B8G8R8Unorm> {
    static constexpr uint32_t kBytes = 4;
    static constexpr bool kUnorm = true;
    static void unpack(const uint8_t* p, float o[4]) { o[0] = un8(p[3]), o[1] = un8(p[2]), o[2] = un8(p[1]), o[3] = 1.0f; }
    static void pack(const float c[4], uint8_t* p) { // p[0] is X
        for (int i = 0; i < 3; ++i) p[3 - i] = static_cast<uint8_t>(unorm(c[i], 255));
    }
};
template <> struct Px<PipeFmt::kB2G3R3Unorm> {
    static constexpr uint32_t kBytes = 1;
    static constexpr bool kUnorm = true;
    static void unpack(const uint8_t* p, float o[4]) {
        o[0] = unorm_f(p[0] >> 5, 7), o[1] = unorm_f((p[0] >> 2) & 7, 7), o[2] = unorm_f(p[0] & 3, 3), o[3] = 1.0f;
    }
    static void pack(const float c[4], uint8_t* p) { p[0] = static_cast<uint8_t>(unorm(c[0], 7) << 5 | unorm(c[1], 7) << 2 | unorm(c[2], 3)); }
};
template <> struct Px<PipeFmt::kR8Unorm> {
    static constexpr uint32_t kBytes = 1;
    static constexpr bool kUnorm = true;
    static void unpack(const uint8_t* p, float o[4]) { o[0] = un8(p[0]), o[1] = o[2] = 0.0f, o[3] = 1.0f; }
    static void pack(const float c[4], uint8_t* p) { p[0] = static_cast<uint8_t>(unorm(c[0], 255)); }
};
template <> struct Px<PipeFmt::kR8G8Unorm> {
    static constexpr uint32_t kBytes = 2;
    static constexpr bool kUnorm = true;
    static void unpack(const uint8_t* p, float o[4]) { o[0] = un8(p[0]), o[1] = un8(p[1]), o[2] = 0.0f, o[3] = 1.0f; }
    static void pack(const float c[4], uint8_t* p) {
        p[0] = static_cast<uint8_t>(unorm(c[0], 255)), p[1] = static_cast<uint8_t>(unorm(c[1], 255));
    }
};
template <> struct Px<PipeFmt::kR16G16B16A16Float> {
    static constexpr uint32_t kBytes = 8;
    static constexpr bool kUnorm = false;
    static void unpack(const uint8_t* p, float o[4]) {
        for (int i = 0; i < 4; ++i) o[i] = h2f(ld16(p + 2 * i));
    }
    static void pack(const float c[4], uint8_t* p) {
        for (int i = 0; i < 4; ++i) st16(p + 2 * i, f2h(c[i]));
    }
};
template <> struct Px<PipeFmt::kR32G32B32A32Float> {
    static constexpr uint32_t kBytes = 16;
    static constexpr bool kUnorm = false;
    static void unpack(const uint8_t* p, float o[4]) {
        for (int i = 0; i < 4; ++i) o[i] = ldf(p + 4 * i);
    }
    static void pack(const float c[4], uint8_t* p) {
        for (int i = 0; i < 4; ++i) stf(p + 4 * i, c[i]);
    }
};
template <> struct Px<PipeFmt::kR32Float> {
    static constexpr uint32_t kBytes = 4;
    static constexpr bool kUnorm = false;
    static void unpack(const uint8_t* p, float o[4]) { o[0] = ldf(p), o[1] = o[2] = 0.0f, o[3] = 1.0f; }
    static void pack(const float c[4], uint8_t* p) { stf(p, c[0]); }
};
template <> struct Px<PipeFmt::kR16Float> {
    static constexpr uint32_t kBytes = 2;
    static constexpr bool kUnorm = false;
    static void unpack(const uint8_t* p, float o[4]) { o[0] = h2f(ld16(p)), o[1] = o[2] = 0.0f, o[3] = 1.0f; }
    static void pack(const float c[4], uint8_t* p) { st16(p, f2h(c[0])); }
};
template <> struct Px<PipeFmt::kR10G10B10A2Unorm> {
    static constexpr uint32_t kBytes = 4;
    static constexpr bool kUnorm = true;
    static void unpack(const uint8_t* p, float o[4]) {
        const uint32_t v = ld32(p);
        o[0] = unorm_f(v & 1023, 1023), o[1] = unorm_f((v >> 10) & 1023, 1023), o[2] = unorm_f((v >> 20) & 1023, 1023);
        o[3] = unorm_f(v >> 30, 3);
    }
    static void pack(const float c[4], uint8_t* p) {
        st32(p, unorm(c[0], 1023) | unorm(c[1], 1023) << 10 | unorm(c[2], 1023) << 20 | unorm(c[3], 3) << 30);
    }
};
// Depth formats sampled as textures read (d, 0, 0, 1).
template <> struct Px<PipeFmt::kZ16Unorm> {
    static constexpr uint32_t kBytes = 2;
    static constexpr bool kUnorm = true;
    static void unpack(const uint8_t* p, float o[4]) { o[0] = unorm_f(ld16(p), 65535), o[1] = o[2] = 0.0f, o[3] = 1.0f; }
};
template <> struct Px<PipeFmt::kZ24UnormS8Uint> {
    static constexpr uint32_t kBytes = 4;
    static constexpr bool kUnorm = true;
    static void unpack(const uint8_t* p, float o[4]) {
        o[0] = static_cast<float>(static_cast<double>(ld32(p) & 0xffffffu) / 16777215.0), o[1] = o[2] = 0.0f, o[3] = 1.0f;
    }
};
template <> struct Px<PipeFmt::kZ32Float> {
    static constexpr uint32_t kBytes = 4;
    static constexpr bool kUnorm = false;
    static void unpack(const uint8_t* p, float o[4]) { o[0] = ldf(p), o[1] = o[2] = 0.0f, o[3] = 1.0f; }
};
template <> struct Px<PipeFmt::kZ32FloatS8X24Uint> : Px<PipeFmt::kZ32Float> {
    static constexpr uint32_t kBytes = 8;
};

// sRGB transfer functions (IEC 61966-2-1); decoding of 8-bit values through a table filled on first use.
inline float srgb_decode(float c) {
    return c <= 0.04045f ? c * (1.0f / 12.92f) : fmath::pow((c + 0.055f) * (1.0f / 1.055f), 2.4f);
}
inline float srgb8(uint32_t v) {
    static float t[256];
    static bool ready;
    if (!ready) {
        for (uint32_t i = 0; i < 256; ++i) t[i] = srgb_decode(un8(i));
        ready = true;
    }
    return t[v & 0xff];
}
inline float srgb_encode(float c) {
    if (!(c > 0.0031308f)) return c * 12.92f;
    return 1.055f * fmath::pow(c < 1.0f ? c : 1.0f, 1.0f / 2.4f) - 0.055f;
}
// 8-bit encode rounded to nearest from the exact transfer function: kSrgb8Up[k] is the smallest float that encodes to
// k (found with long double), a float of [2^-13, 1) starts at the entry of its exponent and top 7 mantissa bits
inline constexpr float kSrgb8Up[256] = {
    0x0p+0f, 0x1.3e4568p-13f, 0x1.dd681cp-12f, 0x1.8dd6c2p-11f, 0x1.167cbcp-10f, 0x1.660e16p-10f, 0x1.b59f7p-10f,
    0x1.029866p-9f, 0x1.2a6112p-9f, 0x1.5229bep-9f, 0x1.79f26cp-9f, 0x1.a1e5a2p-9f, 0x1.cbf736p-9f, 0x1.f86806p-9f,
    0x1.13a0cp-8f, 0x1.2c4666p-8f, 0x1.46297ap-8f, 0x1.614e62p-8f, 0x1.7db96ep-8f, 0x1.9b6edap-8f, 0x1.ba72cep-8f,
    0x1.dac95ep-8f, 0x1.fc768cp-8f, 0x1.0fbf22p-7f, 0x1.21f236p-7f, 0x1.34d664p-7f, 0x1.486d9p-7f, 0x1.5cb98ep-7f,
    0x1.71bc34p-7f, 0x1.877748p-7f, 0x1.9dec9p-7f, 0x1.b51dc8p-7f, 0x1.cd0ca8p-7f, 0x1.e5bae2p-7f, 0x1.ff2a1ep-7f,
    0x1.0cae04p-6f, 0x1.1a291ep-6f, 0x1.28072cp-6f, 0x1.3648f8p-6f, 0x1.44ef4cp-6f, 0x1.53fafp-6f, 0x1.636ca6p-6f,
    0x1.73453p-6f, 0x1.838552p-6f, 0x1.942dc6p-6f, 0x1.a53f48p-6f, 0x1.b6ba96p-6f, 0x1.c8a064p-6f, 0x1.daf16ap-6f,
    0x1.edae5cp-6f, 0x1.006bf8p-5f, 0x1.0a3768p-5f, 0x1.1439d8p-5f, 0x1.1e73ap-5f, 0x1.28e514p-5f, 0x1.338e8ap-5f,
    0x1.3e7058p-5f, 0x1.498acep-5f, 0x1.54de44p-5f, 0x1.606b08p-5f, 0x1.6c316ep-5f, 0x1.7831c8p-5f, 0x1.846c64p-5f,
    0x1.90e194p-5f, 0x1.9d91a4p-5f, 0x1.aa7ce6p-5f, 0x1.b7a3a6p-5f, 0x1.c5063p-5f, 0x1.d2a4d4p-5f, 0x1.e07fdcp-5f,
    0x1.ee9794p-5f, 0x1.fcec48p-5f, 0x1.05bf2p-4f, 0x1.0d26e4p-4f, 0x1.14ad96p-4f, 0x1.1c5356p-4f, 0x1.24184ep-4f,
    0x1.2bfc9ep-4f, 0x1.34006ap-4f, 0x1.3c23d8p-4f, 0x1.446708p-4f, 0x1.4cca2p-4f, 0x1.554d4p-4f, 0x1.5df08ep-4f,
    0x1.66b42ap-4f, 0x1.6f9836p-4f, 0x1.789cd6p-4f, 0x1.81c228p-4f, 0x1.8b0852p-4f, 0x1.946f72p-4f, 0x1.9df7acp-4f,
    0x1.a7a11ep-4f, 0x1.b16beap-4f, 0x1.bb5832p-4f, 0x1.c56614p-4f, 0x1.cf95b2p-4f, 0x1.d9e72ap-4f, 0x1.e45aap-4f,
    0x1.eef02ep-4f, 0x1.f9a7f8p-4f, 0x1.02410ep-3f, 0x1.07bf5cp-3f, 0x1.0d4ef6p-3f, 0x1.12efecp-3f, 0x1.18a24cp-3f,
    0x1.1e6628p-3f, 0x1.243b8ap-3f, 0x1.2a2286p-3f, 0x1.301b2ap-3f, 0x1.362584p-3f, 0x1.3c41a2p-3f, 0x1.426f96p-3f,
    0x1.48af6cp-3f, 0x1.4f0132p-3f, 0x1.5564fap-3f, 0x1.5bdadp-3f, 0x1.6262c2p-3f, 0x1.68fcep-3f, 0x1.6fa938p-3f,
    0x1.7667d8p-3f, 0x1.7d38cep-3f, 0x1.841c2ap-3f, 0x1.8b11f6p-3f, 0x1.921a44p-3f, 0x1.99352p-3f, 0x1.a06298p-3f,
    0x1.a7a2bap-3f, 0x1.aef594p-3f, 0x1.b65b34p-3f, 0x1.bdd3a8p-3f, 0x1.c55efcp-3f, 0x1.ccfd3ep-3f, 0x1.d4ae7cp-3f,
    0x1.dc72c4p-3f, 0x1.e44a22p-3f, 0x1.ec34a4p-3f, 0x1.f43258p-3f, 0x1.fc434ap-3f, 0x1.0233c4p-2f, 0x1.064f8ep-2f,
    0x1.0a750cp-2f, 0x1.0ea444p-2f, 0x1.12dd3ap-2f, 0x1.171ff8p-2f, 0x1.1b6c82p-2f, 0x1.1fc2ep-2f, 0x1.242316p-2f,
    0x1.288d2cp-2f, 0x1.2d012ap-2f, 0x1.317f12p-2f, 0x1.3606eep-2f, 0x1.3a98c4p-2f, 0x1.3f3498p-2f, 0x1.43da7p-2f,
    0x1.488a56p-2f, 0x1.4d444cp-2f, 0x1.52085cp-2f, 0x1.56d688p-2f, 0x1.5baedap-2f, 0x1.609154p-2f, 0x1.657ep-2f,
    0x1.6a74e2p-2f, 0x1.6f76p-2f, 0x1.748162p-2f, 0x1.79970ap-2f, 0x1.7eb702p-2f, 0x1.83e14ep-2f, 0x1.8915f2p-2f,
    0x1.8e54f8p-2f, 0x1.939e64p-2f, 0x1.98f23cp-2f, 0x1.9e5084p-2f, 0x1.a3b944p-2f, 0x1.a92c82p-2f, 0x1.aeaa42p-2f,
    0x1.b4328cp-2f, 0x1.b9c564p-2f, 0x1.bf62dp-2f, 0x1.c50ad4p-2f, 0x1.cabd7ap-2f, 0x1.d07ac6p-2f, 0x1.d642bap-2f,
    0x1.dc1562p-2f, 0x1.e1f2bep-2f, 0x1.e7dad6p-2f, 0x1.edcdbp-2f, 0x1.f3cb5p-2f, 0x1.f9d3bcp-2f, 0x1.ffe6fcp-2f,
    0x1.03028ap-1f, 0x1.061704p-1f, 0x1.0930eep-1f, 0x1.0c504ep-1f, 0x1.0f7524p-1f, 0x1.129f72p-1f, 0x1.15cf3ep-1f,
    0x1.190488p-1f, 0x1.1c3f54p-1f, 0x1.1f7fa4p-1f, 0x1.22c57cp-1f, 0x1.2610dcp-1f, 0x1.2961c8p-1f, 0x1.2cb844p-1f,
    0x1.301452p-1f, 0x1.3375f4p-1f, 0x1.36dd2cp-1f, 0x1.3a49fep-1f, 0x1.3dbc6cp-1f, 0x1.413478p-1f, 0x1.44b226p-1f,
    0x1.483578p-1f, 0x1.4bbe7p-1f, 0x1.4f4d12p-1f, 0x1.52e15ep-1f, 0x1.567b5ap-1f, 0x1.5a1b06p-1f, 0x1.5dc064p-1f,
    0x1.616b7ap-1f, 0x1.651c48p-1f, 0x1.68d2dp-1f, 0x1.6c8f16p-1f, 0x1.70511ep-1f, 0x1.7418e6p-1f, 0x1.77e674p-1f,
    0x1.7bb9cap-1f, 0x1.7f92eap-1f, 0x1.8371d6p-1f, 0x1.87569p-1f, 0x1.8b411ep-1f, 0x1.8f317ep-1f, 0x1.9327b6p-1f,
    0x1.9723c6p-1f, 0x1.9b25bp-1f, 0x1.9f2d7ap-1f, 0x1.a33b24p-1f, 0x1.a74ebp-1f, 0x1.ab6822p-1f, 0x1.af877cp-1f,
    0x1.b3acbep-1f, 0x1.b7d7eep-1f, 0x1.bc090cp-1f, 0x1.c0401cp-1f, 0x1.c47d2p-1f, 0x1.c8c018p-1f, 0x1.cd090ap-1f,
    0x1.d157f6p-1f, 0x1.d5acep-1f, 0x1.da07cap-1f, 0x1.de68b4p-1f, 0x1.e2cfa4p-1f, 0x1.e73c9ap-1f, 0x1.ebaf98p-1f,
    0x1.f028a2p-1f, 0x1.f4a7bap-1f, 0x1.f92ce2p-1f, 0x1.fdb81cp-1f,
};
struct Srgb8Start {
    uint8_t k[13 * 128] = {};
    constexpr Srgb8Start() {
        uint32_t e = 0;
        for (uint32_t i = 0; i < 13 * 128; ++i) {
            const float lo = __builtin_bit_cast(float, 0x39000000u + (i << 16));
            while (e < 255 && lo >= kSrgb8Up[e + 1]) ++e;
            k[i] = static_cast<uint8_t>(e);
        }
    }
};
inline constexpr Srgb8Start kSrgb8Start{};
inline uint32_t srgb_encode8(float c) {
    const uint32_t u = fmath::bits(c);
    if (u < 0x39000000u) return 0; // below 2^-13, +0
    if (u >= 0x3f800000u) return u <= 0x7f800000u ? 255 : 0; // >= 1, +Inf; NaN and negative give 0
    uint32_t k = kSrgb8Start.k[(u - 0x39000000u) >> 16];
    while (k < 255 && c >= kSrgb8Up[k + 1]) ++k;
    return k;
}

template <> struct Px<PipeFmt::kR8G8B8A8Srgb> {
    static constexpr uint32_t kBytes = 4;
    static constexpr bool kUnorm = true;
    static void unpack(const uint8_t* p, float o[4]) { o[0] = srgb8(p[0]), o[1] = srgb8(p[1]), o[2] = srgb8(p[2]), o[3] = un8(p[3]); }
    static void pack(const float c[4], uint8_t* p) {
        for (int i = 0; i < 3; ++i) p[i] = static_cast<uint8_t>(srgb_encode8(c[i]));
        p[3] = static_cast<uint8_t>(unorm(c[3], 255));
    }
};
template <> struct Px<PipeFmt::kB8G8R8A8Srgb> {
    static constexpr uint32_t kBytes = 4;
    static constexpr bool kUnorm = true;
    static void unpack(const uint8_t* p, float o[4]) { o[0] = srgb8(p[2]), o[1] = srgb8(p[1]), o[2] = srgb8(p[0]), o[3] = un8(p[3]); }
    static void pack(const float c[4], uint8_t* p) {
        p[0] = static_cast<uint8_t>(srgb_encode8(c[2])), p[1] = static_cast<uint8_t>(srgb_encode8(c[1]));
        p[2] = static_cast<uint8_t>(srgb_encode8(c[0])), p[3] = static_cast<uint8_t>(unorm(c[3], 255));
    }
};

// N components of B bytes each, little endian; S: signed. Missing components read as 0, alpha as 1.
template <uint32_t N, uint32_t B, bool S> struct PxComps {
    static constexpr uint32_t kBytes = N * B;
    static uint32_t ld(const uint8_t* p, uint32_t i) {
        const uint8_t* q = p + i * B;
        const uint32_t v = B == 1 ? q[0] : B == 2 ? ld16(q) : ld32(q);
        if (!S || B == 4) return v;
        const uint32_t sign = 1u << (8 * B - 1);
        return (v ^ sign) - sign;
    }
    static void st(uint8_t* p, uint32_t i, uint32_t v) {
        uint8_t* q = p + i * B;
        if (B == 1) q[0] = static_cast<uint8_t>(v);
        else if (B == 2) st16(q, static_cast<uint16_t>(v));
        else st32(q, v);
    }
};

// Normalized 8/16-bit components: unsigned [0, 1], signed [-1, 1] with the most negative value at -1.
template <uint32_t N, uint32_t B, bool S> struct PxNorm : PxComps<N, B, S> {
    using C = PxComps<N, B, S>;
    static constexpr uint32_t kMax = S ? (1u << (8 * B - 1)) - 1 : (1u << (8 * B)) - 1;
    static constexpr bool kUnorm = !S, kSnorm = S;
    static void unpack(const uint8_t* p, float o[4]) {
        for (uint32_t i = 0; i < 4; ++i) {
            if (i >= N) {
                o[i] = i == 3 ? 1.0f : 0.0f;
                continue;
            }
            const uint32_t v = C::ld(p, i);
            const float f = S ? static_cast<float>(static_cast<int32_t>(v)) / static_cast<float>(kMax) : unorm_f(v, kMax);
            o[i] = f < -1.0f ? -1.0f : f;
        }
    }
    static void pack(const float c[4], uint8_t* p) {
        for (uint32_t i = 0; i < N; ++i) {
            if (!S) {
                C::st(p, i, unorm(c[i], kMax));
                continue;
            }
            const float v = fmath::isnan(c[i]) ? 0.0f : fmath::clamp(c[i], -1.0f, 1.0f) * static_cast<float>(kMax);
            C::st(p, i, static_cast<uint32_t>(static_cast<int32_t>(fmath::floor(v + 0.5f))));
        }
    }
};

// Integer components: unpack_i / pack_i move raw (sign-extended) values, pack_i keeps the low bits.
template <uint32_t N, uint32_t B, bool S> struct PxInt : PxComps<N, B, S> {
    using C = PxComps<N, B, S>;
    static constexpr bool kUnorm = false, kInt = true;
    static void unpack_i(const uint8_t* p, uint32_t o[4]) {
        for (uint32_t i = 0; i < 4; ++i) o[i] = i < N ? C::ld(p, i) : i == 3 ? 1u : 0u;
    }
    static void pack_i(const uint32_t c[4], uint8_t* p) {
        for (uint32_t i = 0; i < N; ++i) C::st(p, i, c[i]);
    }
    static void unpack(const uint8_t* p, float o[4]) {
        uint32_t v[4];
        unpack_i(p, v);
        for (uint32_t i = 0; i < 4; ++i)
            o[i] = S ? static_cast<float>(static_cast<int32_t>(v[i])) : static_cast<float>(v[i]);
    }
    static void pack(const float c[4], uint8_t* p) {
        for (uint32_t i = 0; i < N; ++i) {
            const float v = fmath::isnan(c[i]) ? 0.0f : c[i];
            C::st(p, i, S ? static_cast<uint32_t>(static_cast<int32_t>(fmath::clamp(v, -2147483648.0f, 2147483520.0f)))
                          : static_cast<uint32_t>(fmath::clamp(v, 0.0f, 4294967040.0f)));
        }
    }
};

template <PipeFmt F> constexpr bool px_int() { return requires { Px<F>::kInt; }; }

template <> struct Px<PipeFmt::kR8Snorm> : PxNorm<1, 1, true> {};
template <> struct Px<PipeFmt::kR8G8Snorm> : PxNorm<2, 1, true> {};
template <> struct Px<PipeFmt::kR8G8B8A8Snorm> : PxNorm<4, 1, true> {};
template <> struct Px<PipeFmt::kR16Unorm> : PxNorm<1, 2, false> {};
template <> struct Px<PipeFmt::kR16Snorm> : PxNorm<1, 2, true> {};
template <> struct Px<PipeFmt::kR16G16Unorm> : PxNorm<2, 2, false> {};
template <> struct Px<PipeFmt::kR16G16B16A16Unorm> : PxNorm<4, 2, false> {};
template <> struct Px<PipeFmt::kR16G16Snorm> : PxNorm<2, 2, true> {};
template <> struct Px<PipeFmt::kR16G16B16A16Snorm> : PxNorm<4, 2, true> {};
template <> struct Px<PipeFmt::kR8Uint> : PxInt<1, 1, false> {};
template <> struct Px<PipeFmt::kR8Sint> : PxInt<1, 1, true> {};
template <> struct Px<PipeFmt::kR8G8Uint> : PxInt<2, 1, false> {};
template <> struct Px<PipeFmt::kR8G8Sint> : PxInt<2, 1, true> {};
template <> struct Px<PipeFmt::kR8G8B8A8Uint> : PxInt<4, 1, false> {};
template <> struct Px<PipeFmt::kR8G8B8A8Sint> : PxInt<4, 1, true> {};
template <> struct Px<PipeFmt::kR16Uint> : PxInt<1, 2, false> {};
template <> struct Px<PipeFmt::kR16Sint> : PxInt<1, 2, true> {};
template <> struct Px<PipeFmt::kR16G16Uint> : PxInt<2, 2, false> {};
template <> struct Px<PipeFmt::kR16G16Sint> : PxInt<2, 2, true> {};
template <> struct Px<PipeFmt::kR16G16B16A16Uint> : PxInt<4, 2, false> {};
template <> struct Px<PipeFmt::kR16G16B16A16Sint> : PxInt<4, 2, true> {};
template <> struct Px<PipeFmt::kR32Uint> : PxInt<1, 4, false> {};
template <> struct Px<PipeFmt::kR32Sint> : PxInt<1, 4, true> {};
template <> struct Px<PipeFmt::kR32G32Uint> : PxInt<2, 4, false> {};
template <> struct Px<PipeFmt::kR32G32Sint> : PxInt<2, 4, true> {};
template <> struct Px<PipeFmt::kR32G32B32A32Uint> : PxInt<4, 4, false> {};
template <> struct Px<PipeFmt::kR32G32B32A32Sint> : PxInt<4, 4, true> {};
// Three components: texel buffers only
template <> struct Px<PipeFmt::kR32G32B32Uint> : PxInt<3, 4, false> {};
template <> struct Px<PipeFmt::kR32G32B32Sint> : PxInt<3, 4, true> {};
template <> struct Px<PipeFmt::kR32G32B32Float> {
    static constexpr uint32_t kBytes = 12;
    static constexpr bool kUnorm = false;
    static void unpack(const uint8_t* p, float o[4]) { o[0] = ldf(p), o[1] = ldf(p + 4), o[2] = ldf(p + 8), o[3] = 1.0f; }
    static void pack(const float c[4], uint8_t* p) { stf(p, c[0]), stf(p + 4, c[1]), stf(p + 8, c[2]); }
};
template <> struct Px<PipeFmt::kR32G32Float> {
    static constexpr uint32_t kBytes = 8;
    static constexpr bool kUnorm = false;
    static void unpack(const uint8_t* p, float o[4]) { o[0] = ldf(p), o[1] = ldf(p + 4), o[2] = 0.0f, o[3] = 1.0f; }
    static void pack(const float c[4], uint8_t* p) { stf(p, c[0]), stf(p + 4, c[1]); }
};
template <> struct Px<PipeFmt::kR16G16Float> {
    static constexpr uint32_t kBytes = 4;
    static constexpr bool kUnorm = false;
    static void unpack(const uint8_t* p, float o[4]) { o[0] = h2f(ld16(p)), o[1] = h2f(ld16(p + 2)), o[2] = 0.0f, o[3] = 1.0f; }
    static void pack(const float c[4], uint8_t* p) { st16(p, f2h(c[0])), st16(p + 2, f2h(c[1])); }
};

template <> struct Px<PipeFmt::kR11G11B10Float> {
    static constexpr uint32_t kBytes = 4;
    static constexpr bool kUnorm = false;
    static void unpack(const uint8_t* p, float o[4]) { unpack_r11g11b10f(ld32(p), o), o[3] = 1.0f; }
    static void pack(const float c[4], uint8_t* p) { st32(p, pack_r11g11b10f(c)); }
};
template <> struct Px<PipeFmt::kR9G9B9E5Float> {
    static constexpr uint32_t kBytes = 4;
    static constexpr bool kUnorm = false;
    static void unpack(const uint8_t* p, float o[4]) { unpack_rgb9e5(ld32(p), o), o[3] = 1.0f; }
    static void pack(const float c[4], uint8_t* p) { st32(p, pack_rgb9e5(c)); }
};

template <> struct Px<PipeFmt::kR10G10B10A2Uint> {
    static constexpr uint32_t kBytes = 4;
    static constexpr bool kUnorm = false, kInt = true;
    static void unpack_i(const uint8_t* p, uint32_t o[4]) {
        const uint32_t v = ld32(p);
        o[0] = v & 1023, o[1] = (v >> 10) & 1023, o[2] = (v >> 20) & 1023, o[3] = v >> 30;
    }
    static void pack_i(const uint32_t c[4], uint8_t* p) { st32(p, (c[0] & 1023) | (c[1] & 1023) << 10 | (c[2] & 1023) << 20 | c[3] << 30); }
    static void unpack(const uint8_t* p, float o[4]) {
        uint32_t v[4];
        unpack_i(p, v);
        for (int i = 0; i < 4; ++i) o[i] = static_cast<float>(v[i]);
    }
    static void pack(const float c[4], uint8_t* p) {
        uint32_t v[4];
        for (int i = 0; i < 4; ++i) v[i] = fmath::isnan(c[i]) ? 0u : static_cast<uint32_t>(fmath::clamp(c[i], 0.0f, 1023.0f));
        pack_i(v, p);
    }
};

// Applies X(name) to every colour format with a Px specialization.
#define SW_COLOR_FORMATS(X)                                                                                            \
    X(kB8G8R8A8Unorm) X(kR8G8B8A8Unorm) X(kB5G6R5Unorm) X(kB4G4R4A4Unorm) X(kB5G5R5A1Unorm) X(kR8Unorm) X(kR8G8Unorm) \
    X(kR16G16B16A16Float) X(kR32G32B32A32Float) X(kR32Float) X(kR16Float) X(kR10G10B10A2Unorm) X(kR32G32Float)        \
    X(kR16G16Float) X(kR8Snorm) X(kR8G8Snorm) X(kR8G8B8A8Snorm) X(kR16G16Unorm) X(kR16G16B16A16Unorm)                 \
    X(kR16G16Snorm) X(kR16G16B16A16Snorm) X(kR8Uint) X(kR8Sint) X(kR8G8Uint) X(kR8G8Sint) X(kR8G8B8A8Uint)           \
    X(kR8G8B8A8Sint) X(kR16Uint) X(kR16Sint) X(kR16G16Uint) X(kR16G16Sint) X(kR16G16B16A16Uint) X(kR16G16B16A16Sint) \
    X(kR32Uint) X(kR32Sint) X(kR32G32Uint) X(kR32G32Sint) X(kR32G32B32A32Uint) X(kR32G32B32A32Sint) X(kR8G8B8A8Srgb)  \
    X(kB8G8R8A8Srgb) X(kR11G11B10Float) X(kR9G9B9E5Float) X(kR10G10B10A2Uint) X(kR16Unorm) X(kR16Snorm)            \
    X(kB8G8R8Unorm) X(kB2G3R3Unorm) X(kX8B8G8R8Unorm)

// Bit ranges of the R, G, B, A channels inside a pixel (width 0 = absent).
struct ChanLayout {
    uint8_t off[4], bits[4];
};
inline bool chan_layout(PipeFmt f, ChanLayout& l) {
    switch (f) {
    case PipeFmt::kB8G8R8A8Unorm: l = {{16, 8, 0, 24}, {8, 8, 8, 8}}; return true;
    case PipeFmt::kR8G8B8A8Unorm: l = {{0, 8, 16, 24}, {8, 8, 8, 8}}; return true;
    case PipeFmt::kB5G6R5Unorm: l = {{11, 5, 0, 0}, {5, 6, 5, 0}}; return true;
    case PipeFmt::kB4G4R4A4Unorm: l = {{8, 4, 0, 12}, {4, 4, 4, 4}}; return true;
    case PipeFmt::kB5G5R5A1Unorm: l = {{10, 5, 0, 15}, {5, 5, 5, 1}}; return true;
    case PipeFmt::kB8G8R8Unorm: l = {{16, 8, 0, 0}, {8, 8, 8, 0}}; return true;
    case PipeFmt::kB2G3R3Unorm: l = {{5, 2, 0, 0}, {3, 3, 2, 0}}; return true;
    case PipeFmt::kX8B8G8R8Unorm: l = {{24, 16, 8, 0}, {8, 8, 8, 0}}; return true;
    case PipeFmt::kR8Unorm: l = {{0, 0, 0, 0}, {8, 0, 0, 0}}; return true;
    case PipeFmt::kR8G8Unorm: l = {{0, 8, 0, 0}, {8, 8, 0, 0}}; return true;
    case PipeFmt::kR16G16B16A16Float: l = {{0, 16, 32, 48}, {16, 16, 16, 16}}; return true;
    case PipeFmt::kR32G32B32A32Float: l = {{0, 32, 64, 96}, {32, 32, 32, 32}}; return true;
    case PipeFmt::kR32Float: l = {{0, 0, 0, 0}, {32, 0, 0, 0}}; return true;
    case PipeFmt::kR16Float: l = {{0, 0, 0, 0}, {16, 0, 0, 0}}; return true;
    case PipeFmt::kR10G10B10A2Unorm: l = {{0, 10, 20, 30}, {10, 10, 10, 2}}; return true;
    case PipeFmt::kR11G11B10Float: l = {{0, 11, 22, 0}, {11, 11, 10, 0}}; return true;
    case PipeFmt::kB8G8R8A8Srgb: l = {{16, 8, 0, 24}, {8, 8, 8, 8}}; return true;
    case PipeFmt::kR10G10B10A2Uint: l = {{0, 10, 20, 30}, {10, 10, 10, 2}}; return true;
    case PipeFmt::kR9G9B9E5Float: return false; // channels share the exponent
    default: break;
    }
    // byte-aligned components in R, G, B, A order
    const pipe::FmtInfo& i = pipe::fmt_info(f);
    if (!pipe::fmt_is_texture(f) || i.compressed || i.kind == pipe::kDepth || !i.comps || i.bytes % i.comps) return false;
    const uint32_t b = i.bytes / i.comps * 8;
    for (uint32_t c = 0; c < 4; ++c)
        l.off[c] = static_cast<uint8_t>(c < i.comps ? c * b : 0), l.bits[c] = static_cast<uint8_t>(c < i.comps ? b : 0);
    return true;
}

// Little-endian byte mask of the channels selected by cmask (bit 0 = R .. bit 3 = A).
inline void chan_mask(const ChanLayout& l, uint8_t cmask, uint8_t out[16]) {
    for (int i = 0; i < 16; ++i) out[i] = 0;
    for (int c = 0; c < 4; ++c)
        if (cmask >> c & 1)
            for (uint32_t b = l.off[c]; b < uint32_t{l.off[c]} + l.bits[c]; ++b) out[b >> 3] |= static_cast<uint8_t>(1u << (b & 7));
}

// Vertex attribute at p as 32-bit floats or integers, (0, 0, 0, 1) filling up and for a null p
inline void fetch_attr(PipeFmt fmt, const uint8_t* p, uint32_t o[4]) {
    const pipe::FmtInfo& fi = pipe::fmt_info(fmt);
    const bool ints = fi.kind == pipe::kUint || fi.kind == pipe::kSint;
    o[0] = o[1] = o[2] = 0, o[3] = ints ? 1u : fmath::bits(1.0f);
    if (!p) return;
    if (fmt == PipeFmt::kR10G10B10A2Unorm) {
        const uint32_t v = ld32(p);
        o[0] = fmath::bits(unorm_f(v & 1023, 1023)), o[1] = fmath::bits(unorm_f((v >> 10) & 1023, 1023));
        o[2] = fmath::bits(unorm_f((v >> 20) & 1023, 1023)), o[3] = fmath::bits(unorm_f(v >> 30, 3));
        return;
    }
    if (fmt == PipeFmt::kR11G11B10Float) {
        float v[4];
        unpack_r11g11b10f(ld32(p), v);
        for (uint32_t c = 0; c < 3; ++c) o[c] = fmath::bits(v[c]);
        return;
    }
    const uint32_t sz = fi.bytes / fi.comps;
    for (uint32_t c = 0; c < fi.comps; ++c) {
        const uint8_t* q = p + c * sz;
        uint32_t raw = sz == 1 ? q[0] : sz == 2 ? ld16(q) : ld32(q);
        int32_t sraw = sz == 1 ? static_cast<int8_t>(raw) : sz == 2 ? static_cast<int16_t>(raw) : static_cast<int32_t>(raw);
        const float smax = sz == 1 ? 127.0f : sz == 2 ? 32767.0f : 2147483647.0f;
        uint32_t v;
        switch (fi.kind) {
        case pipe::kUnorm: v = fmath::bits(sz == 1 ? un8(raw) : sz == 2 ? unorm_f(raw, 65535) : static_cast<float>(raw / 4294967295.0)); break;
        case pipe::kSnorm: v = fmath::bits(fmath::max(static_cast<float>(sraw) / smax, -1.0f)); break;
        case pipe::kUint: v = raw; break;
        case pipe::kSint: v = static_cast<uint32_t>(sraw); break;
        case pipe::kFloat: v = sz == 2 ? fmath::bits(h2f(static_cast<uint16_t>(raw))) : raw; break;
        case pipe::kUscaled: v = fmath::bits(static_cast<float>(raw)); break;
        case pipe::kSscaled: v = fmath::bits(static_cast<float>(sraw)); break;
        default: v = 0; break;
        }
        o[c] = v;
    }
    if (fi.bgra) {
        const uint32_t t = o[0];
        o[0] = o[2], o[2] = t;
    }
}

} // namespace gpu::sw
