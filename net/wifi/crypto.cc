// Freestanding IEEE 802.11 cryptographic primitives
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "wifi/crypto.h"

#if !__STDC_HOSTED__ && (defined(__x86_64__) || defined(__aarch64__) || (defined(__riscv) && __riscv_xlen == 64))
#include "abi/vdso.h"
#endif
#if defined(__x86_64__)
#include <cpuid.h>
#include <wmmintrin.h>
#elif defined(__aarch64__)
#include <arm_neon.h>
#if __STDC_HOSTED__ && defined(__linux__)
#include <sys/auxv.h>
#include <asm/hwcap.h>
#endif
#endif

namespace net::wifi {
namespace {

inline uint32_t rol32(uint32_t v, unsigned n) { return (v << n) | (v >> (32u - n)); }
inline uint32_t ror32(uint32_t v, unsigned n) { return (v >> n) | (v << (32u - n)); }

inline uint16_t rd_le16(const uint8_t* p) {
    return static_cast<uint16_t>(p[0]) | (static_cast<uint16_t>(p[1]) << 8);
}
inline uint32_t rd_le32(const uint8_t* p) {
    return static_cast<uint32_t>(p[0]) | (static_cast<uint32_t>(p[1]) << 8) |
           (static_cast<uint32_t>(p[2]) << 16) | (static_cast<uint32_t>(p[3]) << 24);
}
inline void wr_le32(uint8_t* p, uint32_t v) {
    p[0] = static_cast<uint8_t>(v);
    p[1] = static_cast<uint8_t>(v >> 8);
    p[2] = static_cast<uint8_t>(v >> 16);
    p[3] = static_cast<uint8_t>(v >> 24);
}
inline uint32_t rd_be32(const uint8_t* p) {
    return (static_cast<uint32_t>(p[0]) << 24) | (static_cast<uint32_t>(p[1]) << 16) |
           (static_cast<uint32_t>(p[2]) << 8) | static_cast<uint32_t>(p[3]);
}
inline void wr_be32(uint8_t* p, uint32_t v) {
    p[0] = static_cast<uint8_t>(v >> 24);
    p[1] = static_cast<uint8_t>(v >> 16);
    p[2] = static_cast<uint8_t>(v >> 8);
    p[3] = static_cast<uint8_t>(v);
}

// --- SHA-1 ---

void sha1_transform(uint32_t state[5], const uint8_t block[64]) {
    uint32_t w[80];
    for (int i = 0; i < 16; ++i) w[i] = rd_be32(block + i * 4);
    for (int i = 16; i < 80; ++i) w[i] = rol32(w[i - 3] ^ w[i - 8] ^ w[i - 14] ^ w[i - 16], 1);

    uint32_t a = state[0], b = state[1], c = state[2], d = state[3], e = state[4];
    for (int i = 0; i < 80; ++i) {
        uint32_t f, k;
        if (i < 20) {
            f = (b & c) | ((~b) & d);
            k = 0x5A827999u;
        } else if (i < 40) {
            f = b ^ c ^ d;
            k = 0x6ED9EBA1u;
        } else if (i < 60) {
            f = (b & c) | (b & d) | (c & d);
            k = 0x8F1BBCDCu;
        } else {
            f = b ^ c ^ d;
            k = 0xCA62C1D6u;
        }
        const uint32_t tmp = rol32(a, 5) + f + e + k + w[i];
        e = d;
        d = c;
        c = rol32(b, 30);
        b = a;
        a = tmp;
    }
    state[0] += a;
    state[1] += b;
    state[2] += c;
    state[3] += d;
    state[4] += e;
}

// --- MD5 ---

constexpr uint32_t kMd5K[64] = {
    0xd76aa478u, 0xe8c7b756u, 0x242070dbu, 0xc1bdceeeu, 0xf57c0fafu, 0x4787c62au, 0xa8304613u, 0xfd469501u,
    0x698098d8u, 0x8b44f7afu, 0xffff5bb1u, 0x895cd7beu, 0x6b901122u, 0xfd987193u, 0xa679438eu, 0x49b40821u,
    0xf61e2562u, 0xc040b340u, 0x265e5a51u, 0xe9b6c7aau, 0xd62f105du, 0x02441453u, 0xd8a1e681u, 0xe7d3fbc8u,
    0x21e1cde6u, 0xc33707d6u, 0xf4d50d87u, 0x455a14edu, 0xa9e3e905u, 0xfcefa3f8u, 0x676f02d9u, 0x8d2a4c8au,
    0xfffa3942u, 0x8771f681u, 0x6d9d6122u, 0xfde5380cu, 0xa4beea44u, 0x4bdecfa9u, 0xf6bb4b60u, 0xbebfbc70u,
    0x289b7ec6u, 0xeaa127fau, 0xd4ef3085u, 0x04881d05u, 0xd9d4d039u, 0xe6db99e5u, 0x1fa27cf8u, 0xc4ac5665u,
    0xf4292244u, 0x432aff97u, 0xab9423a7u, 0xfc93a039u, 0x655b59c3u, 0x8f0ccc92u, 0xffeff47du, 0x85845dd1u,
    0x6fa87e4fu, 0xfe2ce6e0u, 0xa3014314u, 0x4e0811a1u, 0xf7537e82u, 0xbd3af235u, 0x2ad7d2bbu, 0xeb86d391u,
};

constexpr uint8_t kMd5S[64] = {
    7, 12, 17, 22, 7, 12, 17, 22, 7, 12, 17, 22, 7, 12, 17, 22,
    5,  9, 14, 20, 5,  9, 14, 20, 5,  9, 14, 20, 5,  9, 14, 20,
    4, 11, 16, 23, 4, 11, 16, 23, 4, 11, 16, 23, 4, 11, 16, 23,
    6, 10, 15, 21, 6, 10, 15, 21, 6, 10, 15, 21, 6, 10, 15, 21,
};

void md5_transform(uint32_t state[4], const uint8_t block[64]) {
    uint32_t m[16];
    for (int i = 0; i < 16; ++i) m[i] = rd_le32(block + i * 4);
    uint32_t a = state[0], b = state[1], c = state[2], d = state[3];
    for (int i = 0; i < 64; ++i) {
        uint32_t f, g;
        if (i < 16) {
            f = (b & c) | ((~b) & d);
            g = static_cast<uint32_t>(i);
        } else if (i < 32) {
            f = (d & b) | ((~d) & c);
            g = static_cast<uint32_t>((5 * i + 1) & 15);
        } else if (i < 48) {
            f = b ^ c ^ d;
            g = static_cast<uint32_t>((3 * i + 5) & 15);
        } else {
            f = c ^ (b | (~d));
            g = static_cast<uint32_t>((7 * i) & 15);
        }
        const uint32_t tmp = d;
        d = c;
        c = b;
        b = b + rol32(a + f + kMd5K[i] + m[g], kMd5S[i]);
        a = tmp;
    }
    state[0] += a;
    state[1] += b;
    state[2] += c;
    state[3] += d;
}

// --- AES-128 ---

constexpr uint8_t kAesSbox[256] = {
    0x63,0x7c,0x77,0x7b,0xf2,0x6b,0x6f,0xc5,0x30,0x01,0x67,0x2b,0xfe,0xd7,0xab,0x76,
    0xca,0x82,0xc9,0x7d,0xfa,0x59,0x47,0xf0,0xad,0xd4,0xa2,0xaf,0x9c,0xa4,0x72,0xc0,
    0xb7,0xfd,0x93,0x26,0x36,0x3f,0xf7,0xcc,0x34,0xa5,0xe5,0xf1,0x71,0xd8,0x31,0x15,
    0x04,0xc7,0x23,0xc3,0x18,0x96,0x05,0x9a,0x07,0x12,0x80,0xe2,0xeb,0x27,0xb2,0x75,
    0x09,0x83,0x2c,0x1a,0x1b,0x6e,0x5a,0xa0,0x52,0x3b,0xd6,0xb3,0x29,0xe3,0x2f,0x84,
    0x53,0xd1,0x00,0xed,0x20,0xfc,0xb1,0x5b,0x6a,0xcb,0xbe,0x39,0x4a,0x4c,0x58,0xcf,
    0xd0,0xef,0xaa,0xfb,0x43,0x4d,0x33,0x85,0x45,0xf9,0x02,0x7f,0x50,0x3c,0x9f,0xa8,
    0x51,0xa3,0x40,0x8f,0x92,0x9d,0x38,0xf5,0xbc,0xb6,0xda,0x21,0x10,0xff,0xf3,0xd2,
    0xcd,0x0c,0x13,0xec,0x5f,0x97,0x44,0x17,0xc4,0xa7,0x7e,0x3d,0x64,0x5d,0x19,0x73,
    0x60,0x81,0x4f,0xdc,0x22,0x2a,0x90,0x88,0x46,0xee,0xb8,0x14,0xde,0x5e,0x0b,0xdb,
    0xe0,0x32,0x3a,0x0a,0x49,0x06,0x24,0x5c,0xc2,0xd3,0xac,0x62,0x91,0x95,0xe4,0x79,
    0xe7,0xc8,0x37,0x6d,0x8d,0xd5,0x4e,0xa9,0x6c,0x56,0xf4,0xea,0x65,0x7a,0xae,0x08,
    0xba,0x78,0x25,0x2e,0x1c,0xa6,0xb4,0xc6,0xe8,0xdd,0x74,0x1f,0x4b,0xbd,0x8b,0x8a,
    0x70,0x3e,0xb5,0x66,0x48,0x03,0xf6,0x0e,0x61,0x35,0x57,0xb9,0x86,0xc1,0x1d,0x9e,
    0xe1,0xf8,0x98,0x11,0x69,0xd9,0x8e,0x94,0x9b,0x1e,0x87,0xe9,0xce,0x55,0x28,0xdf,
    0x8c,0xa1,0x89,0x0d,0xbf,0xe6,0x42,0x68,0x41,0x99,0x2d,0x0f,0xb0,0x54,0xbb,0x16,
};

constexpr uint8_t kAesInvSbox[256] = {
    0x52,0x09,0x6a,0xd5,0x30,0x36,0xa5,0x38,0xbf,0x40,0xa3,0x9e,0x81,0xf3,0xd7,0xfb,
    0x7c,0xe3,0x39,0x82,0x9b,0x2f,0xff,0x87,0x34,0x8e,0x43,0x44,0xc4,0xde,0xe9,0xcb,
    0x54,0x7b,0x94,0x32,0xa6,0xc2,0x23,0x3d,0xee,0x4c,0x95,0x0b,0x42,0xfa,0xc3,0x4e,
    0x08,0x2e,0xa1,0x66,0x28,0xd9,0x24,0xb2,0x76,0x5b,0xa2,0x49,0x6d,0x8b,0xd1,0x25,
    0x72,0xf8,0xf6,0x64,0x86,0x68,0x98,0x16,0xd4,0xa4,0x5c,0xcc,0x5d,0x65,0xb6,0x92,
    0x6c,0x70,0x48,0x50,0xfd,0xed,0xb9,0xda,0x5e,0x15,0x46,0x57,0xa7,0x8d,0x9d,0x84,
    0x90,0xd8,0xab,0x00,0x8c,0xbc,0xd3,0x0a,0xf7,0xe4,0x58,0x05,0xb8,0xb3,0x45,0x06,
    0xd0,0x2c,0x1e,0x8f,0xca,0x3f,0x0f,0x02,0xc1,0xaf,0xbd,0x03,0x01,0x13,0x8a,0x6b,
    0x3a,0x91,0x11,0x41,0x4f,0x67,0xdc,0xea,0x97,0xf2,0xcf,0xce,0xf0,0xb4,0xe6,0x73,
    0x96,0xac,0x74,0x22,0xe7,0xad,0x35,0x85,0xe2,0xf9,0x37,0xe8,0x1c,0x75,0xdf,0x6e,
    0x47,0xf1,0x1a,0x71,0x1d,0x29,0xc5,0x89,0x6f,0xb7,0x62,0x0e,0xaa,0x18,0xbe,0x1b,
    0xfc,0x56,0x3e,0x4b,0xc6,0xd2,0x79,0x20,0x9a,0xdb,0xc0,0xfe,0x78,0xcd,0x5a,0xf4,
    0x1f,0xdd,0xa8,0x33,0x88,0x07,0xc7,0x31,0xb1,0x12,0x10,0x59,0x27,0x80,0xec,0x5f,
    0x60,0x51,0x7f,0xa9,0x19,0xb5,0x4a,0x0d,0x2d,0xe5,0x7a,0x9f,0x93,0xc9,0x9c,0xef,
    0xa0,0xe0,0x3b,0x4d,0xae,0x2a,0xf5,0xb0,0xc8,0xeb,0xbb,0x3c,0x83,0x53,0x99,0x61,
    0x17,0x2b,0x04,0x7e,0xba,0x77,0xd6,0x26,0xe1,0x69,0x14,0x63,0x55,0x21,0x0c,0x7d,
};

constexpr uint8_t kAesRcon[10] = {0x01, 0x02, 0x04, 0x08, 0x10, 0x20, 0x40, 0x80, 0x1b, 0x36};

inline uint8_t xtime(uint8_t x) { return static_cast<uint8_t>((x << 1) ^ ((x & 0x80u) ? 0x1Bu : 0u)); }
inline uint8_t gf_mul(uint8_t a, uint8_t b) {
    uint8_t p = 0;
    for (int i = 0; i < 8; ++i) {
        if (b & 1u) p ^= a;
        a = xtime(a);
        b >>= 1;
    }
    return p;
}

inline void aes_add_round_key(uint8_t s[16], const uint8_t rk[16]) {
    for (int i = 0; i < 16; ++i) s[i] ^= rk[i];
}

#if defined(__x86_64__) || defined(__aarch64__)
bool has_aes() {
#if !__STDC_HOSTED__
    return (abi::vdso_cpu_features() & abi::kCpuAes) != 0;
#elif defined(__x86_64__)
    unsigned a, b, c, d;
    __cpuid(1, a, b, c, d);
    return (c & bit_AES) != 0;
#elif defined(__linux__)
    return (getauxval(AT_HWCAP) & HWCAP_AES) != 0;
#else
    return false;
#endif
}
#endif

#if defined(__x86_64__)
__attribute__((target("aes")))
void prepare_decrypt_keys(Aes128Ctx* ctx) {
    for (int r = 1; r < 10; ++r) {
        auto* key = reinterpret_cast<__m128i_u*>(ctx->dk[r]);
        _mm_storeu_si128(key, _mm_aesimc_si128(_mm_loadu_si128(key)));
    }
}

template<bool Decrypt>
__attribute__((target("aes")))
void aes_block_hw(const uint8_t keys[11][16], const uint8_t* in, uint8_t* out) {
    auto load = [](const uint8_t* p) { return _mm_loadu_si128(reinterpret_cast<const __m128i_u*>(p)); };
    auto block = _mm_xor_si128(load(in), load(keys[0]));
    for (int r = 1; r < 10; ++r) {
        const auto key = load(keys[r]);
        block = Decrypt ? _mm_aesdec_si128(block, key) : _mm_aesenc_si128(block, key);
    }
    const auto last = load(keys[10]);
    block = Decrypt ? _mm_aesdeclast_si128(block, last) : _mm_aesenclast_si128(block, last);
    _mm_storeu_si128(reinterpret_cast<__m128i_u*>(out), block);
}
#elif defined(__aarch64__)
__attribute__((target("+crypto")))
void prepare_decrypt_keys(Aes128Ctx* ctx) {
    for (int r = 1; r < 10; ++r)
        vst1q_u8(ctx->dk[r], vaesimcq_u8(vld1q_u8(ctx->dk[r])));
}

template<bool Decrypt>
__attribute__((target("+crypto")))
void aes_block_hw(const uint8_t keys[11][16], const uint8_t* in, uint8_t* out) {
    // AESE/AESD apply the key before the round, leaving the final XOR separate.
    auto block = vld1q_u8(in);
    for (int r = 0; r < 9; ++r) {
        const auto key = vld1q_u8(keys[r]);
        block = Decrypt ? vaesimcq_u8(vaesdq_u8(block, key)) : vaesmcq_u8(vaeseq_u8(block, key));
    }
    const auto last = vld1q_u8(keys[9]);
    block = Decrypt ? vaesdq_u8(block, last) : vaeseq_u8(block, last);
    vst1q_u8(out, veorq_u8(block, vld1q_u8(keys[10])));
}
#elif !__STDC_HOSTED__ && defined(__riscv) && __riscv_xlen == 64
inline uint64_t load_half(const uint8_t* p) {
    uint64_t v;
    __builtin_memcpy(&v, p, sizeof(v));
    return v;
}

__attribute__((target("arch=+zknd")))
void prepare_decrypt_keys(Aes128Ctx* ctx) {
    for (int r = 1; r < 10; ++r) {
        for (int i = 0; i < 16; i += 8) {
            auto* half = static_cast<uint8_t*>(__builtin_assume_aligned(ctx->dk[r] + i, 8));
            const uint64_t key = __builtin_riscv_aes64im(load_half(half));
            __builtin_memcpy(half, &key, sizeof(key));
        }
    }
}

template<bool Decrypt>
__attribute__((target("arch=+zkne,+zknd")))
void aes_block_hw(const uint8_t round_keys[11][16], const uint8_t* in, uint8_t* out) {
    // Only the schedules in Aes128Ctx are aligned. CCMP buffers may start at any byte.
    auto* keys = static_cast<const uint8_t (*)[16]>(__builtin_assume_aligned(round_keys, 8));
    uint64_t lo = load_half(in) ^ load_half(keys[0]);
    uint64_t hi = load_half(in + 8) ^ load_half(keys[0] + 8);
    // The same instruction with reversed operands computes the upper half.
    for (int r = 1; r < 10; ++r) {
        uint64_t l, h;
        if constexpr (Decrypt) {
            l = __builtin_riscv_aes64dsm(lo, hi);
            h = __builtin_riscv_aes64dsm(hi, lo);
        } else {
            l = __builtin_riscv_aes64esm(lo, hi);
            h = __builtin_riscv_aes64esm(hi, lo);
        }
        lo = l ^ load_half(keys[r]);
        hi = h ^ load_half(keys[r] + 8);
    }
    uint64_t l, h;
    if constexpr (Decrypt) {
        l = __builtin_riscv_aes64ds(lo, hi) ^ load_half(keys[10]);
        h = __builtin_riscv_aes64ds(hi, lo) ^ load_half(keys[10] + 8);
    } else {
        l = __builtin_riscv_aes64es(lo, hi) ^ load_half(keys[10]);
        h = __builtin_riscv_aes64es(hi, lo) ^ load_half(keys[10] + 8);
    }
    __builtin_memcpy(out, &l, 8);
    __builtin_memcpy(out + 8, &h, 8);
}
#endif

// --- TKIP S-box (IEEE 802.11i Table 12-5) ---
constexpr uint16_t kTkipSbox[2][256] = {
    {
        0xC6A5, 0xF884, 0xEE99, 0xF68D, 0xFF0D, 0xD6BD, 0xDEB1, 0x9154,
        0x6050, 0x0203, 0xCEA9, 0x567D, 0xE719, 0xB562, 0x4DE6, 0xEC9A,
        0x8F45, 0x1F9D, 0x8940, 0xFA87, 0xEF15, 0xB2EB, 0x8EC9, 0xFB0B,
        0x41EC, 0xB367, 0x5FFD, 0x45EA, 0x23BF, 0x53F7, 0xE496, 0x9B5B,
        0x75C2, 0xE11C, 0x3DAE, 0x4C6A, 0x6C5A, 0x7E41, 0xF502, 0x834F,
        0x685C, 0x51F4, 0xD134, 0xF908, 0xE293, 0xAB73, 0x6253, 0x2A3F,
        0x080C, 0x9552, 0x4665, 0x9D5E, 0x3028, 0x37A1, 0x0A0F, 0x2FB5,
        0x0E09, 0x2436, 0x1B9B, 0xDF3D, 0xCD26, 0x4E69, 0x7FCD, 0xEA9F,
        0x121B, 0x1D9E, 0x5874, 0x342E, 0x362D, 0xDCB2, 0xB4EE, 0x5BFB,
        0xA4F6, 0x764D, 0xB761, 0x7DCE, 0x527B, 0xDD3E, 0x5E71, 0x1397,
        0xA6F5, 0xB968, 0x0000, 0xC12C, 0x4060, 0xE31F, 0x79C8, 0xB6ED,
        0xD4BE, 0x8D46, 0x67D9, 0x724B, 0x94DE, 0x98D4, 0xB0E8, 0x854A,
        0xBB6B, 0xC52A, 0x4FE5, 0xED16, 0x86C5, 0x9AD7, 0x6655, 0x1194,
        0x8ACF, 0xE910, 0x0406, 0xFE81, 0xA0F0, 0x7844, 0x25BA, 0x4BE3,
        0xA2F3, 0x5DFE, 0x80C0, 0x058A, 0x3FAD, 0x21BC, 0x7048, 0xF104,
        0x63DF, 0x77C1, 0xAF75, 0x4263, 0x2030, 0xE51A, 0xFD0E, 0xBF6D,
        0x814C, 0x1814, 0x2635, 0xC32F, 0xBEE1, 0x35A2, 0x88CC, 0x2E39,
        0x9357, 0x55F2, 0xFC82, 0x7A47, 0xC8AC, 0xBAE7, 0x322B, 0xE695,
        0xC0A0, 0x1998, 0x9ED1, 0xA37F, 0x4466, 0x547E, 0x3BAB, 0x0B83,
        0x8CCA, 0xC729, 0x6BD3, 0x283C, 0xA779, 0xBCE2, 0x161D, 0xAD76,
        0xDB3B, 0x6456, 0x744E, 0x141E, 0x92DB, 0x0C0A, 0x486C, 0xB8E4,
        0x9F5D, 0xBD6E, 0x43EF, 0xC4A6, 0x39A8, 0x31A4, 0xD337, 0xF28B,
        0xD532, 0x8B43, 0x6E59, 0xDAB7, 0x018C, 0xB164, 0x9CD2, 0x49E0,
        0xD8B4, 0xACFA, 0xF307, 0xCF25, 0xCAAF, 0xF48E, 0x47E9, 0x1018,
        0x6FD5, 0xF088, 0x4A6F, 0x5C72, 0x3824, 0x57F1, 0x73C7, 0x9751,
        0xCB23, 0xA17C, 0xE89C, 0x3E21, 0x96DD, 0x61DC, 0x0D86, 0x0F85,
        0xE090, 0x7C42, 0x71C4, 0xCCAA, 0x90D8, 0x0605, 0xF701, 0x1C12,
        0xC2A3, 0x6A5F, 0xAEF9, 0x69D0, 0x1791, 0x9958, 0x3A27, 0x27B9,
        0xD938, 0xEB13, 0x2BB3, 0x2233, 0xD2BB, 0xA970, 0x0789, 0x33A7,
        0x2DB6, 0x3C22, 0x1592, 0xC920, 0x8749, 0xAAFF, 0x5078, 0xA57A,
        0x038F, 0x59F8, 0x0980, 0x1A17, 0x65DA, 0xD731, 0x84C6, 0xD0B8,
        0x82C3, 0x29B0, 0x5A77, 0x1E11, 0x7BCB, 0xA8FC, 0x6DD6, 0x2C3A,
    },
    {
        0xA5C6, 0x84F8, 0x99EE, 0x8DF6, 0x0DFF, 0xBDD6, 0xB1DE, 0x5491,
        0x5060, 0x0302, 0xA9CE, 0x7D56, 0x19E7, 0x62B5, 0xE64D, 0x9AEC,
        0x458F, 0x9D1F, 0x4089, 0x87FA, 0x15EF, 0xEBB2, 0xC98E, 0x0BFB,
        0xEC41, 0x67B3, 0xFD5F, 0xEA45, 0xBF23, 0xF753, 0x96E4, 0x5B9B,
        0xC275, 0x1CE1, 0xAE3D, 0x6A4C, 0x5A6C, 0x417E, 0x02F5, 0x4F83,
        0x5C68, 0xF451, 0x34D1, 0x08F9, 0x93E2, 0x73AB, 0x5362, 0x3F2A,
        0x0C08, 0x5295, 0x6546, 0x5E9D, 0x2830, 0xA137, 0x0F0A, 0xB52F,
        0x090E, 0x3624, 0x9B1B, 0x3DDF, 0x26CD, 0x694E, 0xCD7F, 0x9FEA,
        0x1B12, 0x9E1D, 0x7458, 0x2E34, 0x2D36, 0xB2DC, 0xEEB4, 0xFB5B,
        0xF6A4, 0x4D76, 0x61B7, 0xCE7D, 0x7B52, 0x3EDD, 0x715E, 0x9713,
        0xF5A6, 0x68B9, 0x0000, 0x2CC1, 0x6040, 0x1FE3, 0xC879, 0xEDB6,
        0xBED4, 0x468D, 0xD967, 0x4B72, 0xDE94, 0xD498, 0xE8B0, 0x4A85,
        0x6BBB, 0x2AC5, 0xE54F, 0x16ED, 0xC586, 0xD79A, 0x5566, 0x9411,
        0xCF8A, 0x10E9, 0x0604, 0x81FE, 0xF0A0, 0x4478, 0xBA25, 0xE34B,
        0xF3A2, 0xFE5D, 0xC080, 0x8A05, 0xAD3F, 0xBC21, 0x4870, 0x04F1,
        0xDF63, 0xC177, 0x75AF, 0x6342, 0x3020, 0x1AE5, 0x0EFD, 0x6DBF,
        0x4C81, 0x1418, 0x3526, 0x2FC3, 0xE1BE, 0xA235, 0xCC88, 0x392E,
        0x5793, 0xF255, 0x82FC, 0x477A, 0xACC8, 0xE7BA, 0x2B32, 0x95E6,
        0xA0C0, 0x9819, 0xD19E, 0x7FA3, 0x6644, 0x7E54, 0xAB3B, 0x830B,
        0xCA8C, 0x29C7, 0xD36B, 0x3C28, 0x79A7, 0xE2BC, 0x1D16, 0x76AD,
        0x3BDB, 0x5664, 0x4E74, 0x1E14, 0xDB92, 0x0A0C, 0x6C48, 0xE4B8,
        0x5D9F, 0x6EBD, 0xEF43, 0xA6C4, 0xA839, 0xA431, 0x37D3, 0x8BF2,
        0x32D5, 0x438B, 0x596E, 0xB7DA, 0x8C01, 0x64B1, 0xD29C, 0xE049,
        0xB4D8, 0xFAAC, 0x07F3, 0x25CF, 0xAFCA, 0x8EF4, 0xE947, 0x1810,
        0xD56F, 0x88F0, 0x6F4A, 0x725C, 0x2438, 0xF157, 0xC773, 0x5197,
        0x23CB, 0x7CA1, 0x9CE8, 0x213E, 0xDD96, 0xDC61, 0x860D, 0x850F,
        0x90E0, 0x427C, 0xC471, 0xAACC, 0xD890, 0x0506, 0x01F7, 0x121C,
        0xA3C2, 0x5F6A, 0xF9AE, 0xD069, 0x9117, 0x5899, 0x273A, 0xB927,
        0x38D9, 0x13EB, 0xB32B, 0x3322, 0xBBD2, 0x70A9, 0x8907, 0xA733,
        0xB62D, 0x223C, 0x9215, 0x20C9, 0x4987, 0xFFAA, 0x7850, 0x7AA5,
        0x8F03, 0xF859, 0x8009, 0x171A, 0xDA65, 0x31D7, 0xC684, 0xB8D0,
        0xC382, 0xB029, 0x775A, 0x111E, 0xCB7B, 0xFCA8, 0xD66D, 0x3A2C,
    }
};

inline uint16_t tkip_s(uint16_t v) {
    return static_cast<uint16_t>(kTkipSbox[0][v & 0xFFu] ^ kTkipSbox[1][v >> 8]);
}
inline uint16_t rotr1(uint16_t v) {
    return static_cast<uint16_t>((v >> 1) | (v << 15));
}

inline void michael_block(uint32_t& l, uint32_t& r) {
    r ^= rol32(l, 17); l += r;
    r ^= ((l & 0x00FF00FFu) << 8) | ((l & 0xFF00FF00u) >> 8); l += r;
    r ^= rol32(l, 3);  l += r;
    r ^= ror32(l, 2);  l += r;
}

size_t build_ccmp_aad_nonce(const uint8_t* hdr, size_t hdr_len, uint64_t pn,
                            uint8_t aad[30], uint8_t nonce[13]) {
    if (hdr_len < 24) return 0;
    const uint8_t fc0 = hdr[0];
    const uint8_t fc1 = hdr[1];
    const bool has_a4 = (fc1 & 0x03u) == 0x03u;
    const bool is_qos = ((fc0 & 0x0Cu) == 0x08u) && ((fc0 & 0x80u) != 0);
    const size_t min_len = 24u + (has_a4 ? 6u : 0u) + (is_qos ? 2u : 0u);
    if (hdr_len < min_len) return 0;

    // AAD
    size_t pos = 0;
    aad[pos++] = ((fc0 & 0x0Cu) == 0x08u) ? static_cast<uint8_t>(fc0 & 0x8Fu) : fc0;
    aad[pos++] = static_cast<uint8_t>((fc1 & (is_qos ? 0x47u : 0xC7u)) | 0x40u);
    __builtin_memcpy(aad + pos, hdr + 4, 18); // A1, A2, A3
    pos += 18;
    aad[pos++] = static_cast<uint8_t>(hdr[22] & 0x0Fu); // SC frag only
    aad[pos++] = 0;
    if (has_a4) {
        __builtin_memcpy(aad + pos, hdr + 24, 6);
        pos += 6;
    }
    uint8_t priority = 0;
    if (is_qos) {
        priority = static_cast<uint8_t>(hdr[has_a4 ? 30 : 24] & 0x0Fu);
        aad[pos++] = priority;
        aad[pos++] = 0;
    }

    // Nonce: priority (1) || A2 (6) || PN5..PN0 (6)
    nonce[0] = priority;
    __builtin_memcpy(nonce + 1, hdr + 10, 6);
    nonce[7]  = static_cast<uint8_t>(pn >> 40);
    nonce[8]  = static_cast<uint8_t>(pn >> 32);
    nonce[9]  = static_cast<uint8_t>(pn >> 24);
    nonce[10] = static_cast<uint8_t>(pn >> 16);
    nonce[11] = static_cast<uint8_t>(pn >> 8);
    nonce[12] = static_cast<uint8_t>(pn);
    return pos;
}

} // namespace

// --- SHA-1 ---

void sha1_init(Sha1Ctx* ctx) {
    ctx->state[0] = 0x67452301u;
    ctx->state[1] = 0xEFCDAB89u;
    ctx->state[2] = 0x98BADCFEu;
    ctx->state[3] = 0x10325476u;
    ctx->state[4] = 0xC3D2E1F0u;
    ctx->count = 0;
}

void sha1_update(Sha1Ctx* ctx, const uint8_t* data, size_t len) {
    size_t idx = static_cast<size_t>(ctx->count & 63u);
    ctx->count += len;
    if (idx > 0 && idx + len >= 64u) {
        const size_t fill = 64u - idx;
        __builtin_memcpy(ctx->buf + idx, data, fill);
        sha1_transform(ctx->state, ctx->buf);
        data += fill;
        len -= fill;
        idx = 0;
    }
    while (len >= 64u) {
        sha1_transform(ctx->state, data);
        data += 64u;
        len -= 64u;
    }
    if (len > 0) __builtin_memcpy(ctx->buf + idx, data, len);
}

void sha1_final(Sha1Ctx* ctx, uint8_t out[20]) {
    const uint64_t bits = ctx->count * 8u;
    const uint8_t pad = 0x80u;
    sha1_update(ctx, &pad, 1);
    const uint8_t zero = 0;
    while ((ctx->count & 63u) != 56u) sha1_update(ctx, &zero, 1);
    uint8_t len_be[8];
    wr_be32(len_be, static_cast<uint32_t>(bits >> 32));
    wr_be32(len_be + 4, static_cast<uint32_t>(bits));
    sha1_update(ctx, len_be, 8);
    for (int i = 0; i < 5; ++i) wr_be32(out + i * 4, ctx->state[i]);
}

void sha1(const uint8_t* data, size_t len, uint8_t out[20]) {
    Sha1Ctx ctx;
    sha1_init(&ctx);
    sha1_update(&ctx, data, len);
    sha1_final(&ctx, out);
}

// --- HMAC-SHA1 & PBKDF2-HMAC-SHA1 ---

void hmac_sha1_vec(const uint8_t* key, size_t key_len, size_t num_elem,
                   const uint8_t* const* addr, const size_t* len, uint8_t out[20]) {
    uint8_t kbuf[64]{};
    if (key_len > 64u) {
        sha1(key, key_len, kbuf);
    } else if (key_len > 0) {
        __builtin_memcpy(kbuf, key, key_len);
    }
    uint8_t pad[64];
    for (int i = 0; i < 64; ++i) pad[i] = kbuf[i] ^ 0x36u;

    Sha1Ctx ctx;
    sha1_init(&ctx);
    sha1_update(&ctx, pad, 64);
    for (size_t i = 0; i < num_elem; ++i) {
        if (len[i] > 0) sha1_update(&ctx, addr[i], len[i]);
    }
    uint8_t inner[20];
    sha1_final(&ctx, inner);

    for (int i = 0; i < 64; ++i) pad[i] = kbuf[i] ^ 0x5Cu;
    sha1_init(&ctx);
    sha1_update(&ctx, pad, 64);
    sha1_update(&ctx, inner, 20);
    sha1_final(&ctx, out);
}

void hmac_sha1(const uint8_t* key, size_t key_len, const uint8_t* data, size_t data_len, uint8_t out[20]) {
    hmac_sha1_vec(key, key_len, 1, &data, &data_len, out);
}

void pbkdf2_sha1(const char* passphrase, size_t pass_len, const uint8_t* ssid, size_t ssid_len,
                 uint32_t iterations, uint8_t* out, size_t out_len) {
    const auto* key = reinterpret_cast<const uint8_t*>(passphrase);
    uint32_t block = 1;
    size_t pos = 0;
    while (pos < out_len) {
        uint8_t cnt[4];
        wr_be32(cnt, block++);
        const uint8_t* addrs[2] = {ssid, cnt};
        const size_t lens[2] = {ssid_len, 4};
        uint8_t u[20], t[20];
        hmac_sha1_vec(key, pass_len, 2, addrs, lens, u);
        __builtin_memcpy(t, u, 20);
        for (uint32_t i = 1; i < iterations; ++i) {
            hmac_sha1(key, pass_len, u, 20, u);
            for (int j = 0; j < 20; ++j) t[j] ^= u[j];
        }
        const size_t take = (out_len - pos < 20u) ? (out_len - pos) : 20u;
        __builtin_memcpy(out + pos, t, take);
        pos += take;
    }
}

// --- MD5 & HMAC-MD5 ---

void md5_init(Md5Ctx* ctx) {
    ctx->state[0] = 0x67452301u;
    ctx->state[1] = 0xEFCDAB89u;
    ctx->state[2] = 0x98BADCFEu;
    ctx->state[3] = 0x10325476u;
    ctx->count = 0;
}

void md5_update(Md5Ctx* ctx, const uint8_t* data, size_t len) {
    size_t idx = static_cast<size_t>(ctx->count & 63u);
    ctx->count += len;
    if (idx > 0 && idx + len >= 64u) {
        const size_t fill = 64u - idx;
        __builtin_memcpy(ctx->buf + idx, data, fill);
        md5_transform(ctx->state, ctx->buf);
        data += fill;
        len -= fill;
        idx = 0;
    }
    while (len >= 64u) {
        md5_transform(ctx->state, data);
        data += 64u;
        len -= 64u;
    }
    if (len > 0) __builtin_memcpy(ctx->buf + idx, data, len);
}

void md5_final(Md5Ctx* ctx, uint8_t out[16]) {
    const uint64_t bits = ctx->count * 8u;
    const uint8_t pad = 0x80u;
    md5_update(ctx, &pad, 1);
    const uint8_t zero = 0;
    while ((ctx->count & 63u) != 56u) md5_update(ctx, &zero, 1);
    uint8_t len_le[8];
    wr_le32(len_le, static_cast<uint32_t>(bits));
    wr_le32(len_le + 4, static_cast<uint32_t>(bits >> 32));
    md5_update(ctx, len_le, 8);
    for (int i = 0; i < 4; ++i) wr_le32(out + i * 4, ctx->state[i]);
}

void md5(const uint8_t* data, size_t len, uint8_t out[16]) {
    Md5Ctx ctx;
    md5_init(&ctx);
    md5_update(&ctx, data, len);
    md5_final(&ctx, out);
}

void hmac_md5(const uint8_t* key, size_t key_len, const uint8_t* data, size_t data_len, uint8_t out[16]) {
    uint8_t kbuf[64]{};
    if (key_len > 64u) {
        md5(key, key_len, kbuf);
    } else if (key_len > 0) {
        __builtin_memcpy(kbuf, key, key_len);
    }
    uint8_t pad[64];
    for (int i = 0; i < 64; ++i) pad[i] = kbuf[i] ^ 0x36u;

    Md5Ctx ctx;
    md5_init(&ctx);
    md5_update(&ctx, pad, 64);
    if (data_len > 0) md5_update(&ctx, data, data_len);
    uint8_t inner[16];
    md5_final(&ctx, inner);

    for (int i = 0; i < 64; ++i) pad[i] = kbuf[i] ^ 0x5Cu;
    md5_init(&ctx);
    md5_update(&ctx, pad, 64);
    md5_update(&ctx, inner, 16);
    md5_final(&ctx, out);
}

// --- WPA PRF & PTK derivation ---

void wpa_prf(const uint8_t* key, size_t key_len, const char* label,
             const uint8_t* data, size_t data_len, uint8_t* out, size_t out_len) {
    size_t label_len = 0;
    while (label[label_len] != '\0') ++label_len;
    const uint8_t zero = 0;
    uint8_t ctr = 0;
    size_t pos = 0;
    while (pos < out_len) {
        const uint8_t* addrs[4] = {reinterpret_cast<const uint8_t*>(label), &zero, data, &ctr};
        const size_t lens[4] = {label_len, 1, data_len, 1};
        uint8_t hash[20];
        hmac_sha1_vec(key, key_len, 4, addrs, lens, hash);
        const size_t take = (out_len - pos < 20u) ? (out_len - pos) : 20u;
        __builtin_memcpy(out + pos, hash, take);
        pos += take;
        ++ctr;
    }
}

void wpa_derive_ptk(const uint8_t pmk[32], const uint8_t aa[6], const uint8_t spa[6],
                    const uint8_t anonce[32], const uint8_t snonce[32],
                    uint8_t* ptk_out, size_t ptk_len) {
    uint8_t data[76];
    if (__builtin_memcmp(aa, spa, 6) < 0) {
        __builtin_memcpy(data, aa, 6);
        __builtin_memcpy(data + 6, spa, 6);
    } else {
        __builtin_memcpy(data, spa, 6);
        __builtin_memcpy(data + 6, aa, 6);
    }
    if (__builtin_memcmp(anonce, snonce, 32) < 0) {
        __builtin_memcpy(data + 12, anonce, 32);
        __builtin_memcpy(data + 44, snonce, 32);
    } else {
        __builtin_memcpy(data + 12, snonce, 32);
        __builtin_memcpy(data + 44, anonce, 32);
    }
    wpa_prf(pmk, 32, "Pairwise key expansion", data, sizeof(data), ptk_out, ptk_len);
}

// --- AES-128 ---

void aes128_init(Aes128Ctx* ctx, const uint8_t key[16]) {
    __builtin_memcpy(ctx->ek[0], key, 16);
    for (int r = 1; r <= 10; ++r) {
        const auto* prev = ctx->ek[r - 1];
        auto* next = ctx->ek[r];
        uint32_t t = (static_cast<uint32_t>(kAesSbox[prev[13]]) << 24) |
                     (static_cast<uint32_t>(kAesSbox[prev[14]]) << 16) |
                     (static_cast<uint32_t>(kAesSbox[prev[15]]) << 8) |
                     static_cast<uint32_t>(kAesSbox[prev[12]]);
        t ^= static_cast<uint32_t>(kAesRcon[r - 1]) << 24;
        for (int i = 0; i < 16; i += 4) {
            t ^= rd_be32(prev + i);
            wr_be32(next + i, t);
        }
    }
    for (int r = 0; r <= 10; ++r)
        __builtin_memcpy(ctx->dk[r], ctx->ek[10 - r], 16);
#if defined(__x86_64__) || defined(__aarch64__)
    ctx->hardware = ctx->hardware_decrypt = has_aes();
#elif !__STDC_HOSTED__ && defined(__riscv) && __riscv_xlen == 64
    const uint32_t features = abi::vdso_cpu_features();
    ctx->hardware = (features & abi::kCpuAes) != 0;
    ctx->hardware_decrypt = (features & abi::kCpuAesDecrypt) != 0;
#else
    ctx->hardware = ctx->hardware_decrypt = false;
#endif
#if defined(__x86_64__) || defined(__aarch64__) || (!__STDC_HOSTED__ && defined(__riscv) && __riscv_xlen == 64)
    if (ctx->hardware_decrypt) prepare_decrypt_keys(ctx);
#endif
}

void aes128_encrypt_block(const Aes128Ctx* ctx, const uint8_t in[16], uint8_t out[16]) {
#if defined(__x86_64__) || defined(__aarch64__) || (!__STDC_HOSTED__ && defined(__riscv) && __riscv_xlen == 64)
    if (ctx->hardware) return aes_block_hw<false>(ctx->ek, in, out);
#endif
    uint8_t s[16];
    __builtin_memcpy(s, in, 16);
    aes_add_round_key(s, ctx->ek[0]);
    for (int r = 1; r <= 10; ++r) {
        for (int i = 0; i < 16; ++i) s[i] = kAesSbox[s[i]];
        // ShiftRows (column-major: index = col*4 + row)
        uint8_t t = s[1]; s[1] = s[5]; s[5] = s[9]; s[9] = s[13]; s[13] = t;
        t = s[2]; s[2] = s[10]; s[10] = t; t = s[6]; s[6] = s[14]; s[14] = t;
        t = s[15]; s[15] = s[11]; s[11] = s[7]; s[7] = s[3]; s[3] = t;
        if (r < 10) {
            for (int c = 0; c < 4; ++c) {
                uint8_t* col = s + c * 4;
                const uint8_t a0 = col[0], a1 = col[1], a2 = col[2], a3 = col[3];
                const uint8_t xr = a0 ^ a1 ^ a2 ^ a3;
                col[0] ^= xr ^ xtime(a0 ^ a1);
                col[1] ^= xr ^ xtime(a1 ^ a2);
                col[2] ^= xr ^ xtime(a2 ^ a3);
                col[3] ^= xr ^ xtime(a3 ^ a0);
            }
        }
        aes_add_round_key(s, ctx->ek[r]);
    }
    __builtin_memcpy(out, s, 16);
}

void aes128_decrypt_block(const Aes128Ctx* ctx, const uint8_t in[16], uint8_t out[16]) {
#if defined(__x86_64__) || defined(__aarch64__) || (!__STDC_HOSTED__ && defined(__riscv) && __riscv_xlen == 64)
    if (ctx->hardware_decrypt) return aes_block_hw<true>(ctx->dk, in, out);
#endif
    uint8_t s[16];
    __builtin_memcpy(s, in, 16);
    aes_add_round_key(s, ctx->dk[0]);
    for (int r = 1; r <= 10; ++r) {
        // InvShiftRows
        uint8_t t = s[13]; s[13] = s[9]; s[9] = s[5]; s[5] = s[1]; s[1] = t;
        t = s[2]; s[2] = s[10]; s[10] = t; t = s[6]; s[6] = s[14]; s[14] = t;
        t = s[3]; s[3] = s[7]; s[7] = s[11]; s[11] = s[15]; s[15] = t;
        for (int i = 0; i < 16; ++i) s[i] = kAesInvSbox[s[i]];
        aes_add_round_key(s, ctx->dk[r]);
        if (r < 10) {
            for (int c = 0; c < 4; ++c) {
                uint8_t* col = s + c * 4;
                const uint8_t a0 = col[0], a1 = col[1], a2 = col[2], a3 = col[3];
                col[0] = gf_mul(a0, 0x0e) ^ gf_mul(a1, 0x0b) ^ gf_mul(a2, 0x0d) ^ gf_mul(a3, 0x09);
                col[1] = gf_mul(a0, 0x09) ^ gf_mul(a1, 0x0e) ^ gf_mul(a2, 0x0b) ^ gf_mul(a3, 0x0d);
                col[2] = gf_mul(a0, 0x0d) ^ gf_mul(a1, 0x09) ^ gf_mul(a2, 0x0e) ^ gf_mul(a3, 0x0b);
                col[3] = gf_mul(a0, 0x0b) ^ gf_mul(a1, 0x0d) ^ gf_mul(a2, 0x09) ^ gf_mul(a3, 0x0e);
            }
        }
    }
    __builtin_memcpy(out, s, 16);
}

// --- AES Key Wrap / Unwrap (RFC 3394) ---

bool aes_key_wrap(const uint8_t kek[16], size_t n, const uint8_t* plain, uint8_t* cipher) {
    if (n < 2) return false;
    Aes128Ctx aes;
    aes128_init(&aes, kek);
    uint8_t a[8];
    __builtin_memset(a, 0xA6, 8);
    __builtin_memcpy(cipher + 8, plain, n * 8u);
    for (size_t j = 0; j < 6; ++j) {
        for (size_t i = 1; i <= n; ++i) {
            uint8_t b[16];
            __builtin_memcpy(b, a, 8);
            __builtin_memcpy(b + 8, cipher + i * 8u, 8);
            aes128_encrypt_block(&aes, b, b);
            const uint64_t t = static_cast<uint64_t>(n * j + i);
            for (int k = 0; k < 8; ++k) a[k] = b[k];
            a[7] ^= static_cast<uint8_t>(t);
            a[6] ^= static_cast<uint8_t>(t >> 8);
            a[5] ^= static_cast<uint8_t>(t >> 16);
            a[4] ^= static_cast<uint8_t>(t >> 24);
            __builtin_memcpy(cipher + i * 8u, b + 8, 8);
        }
    }
    __builtin_memcpy(cipher, a, 8);
    return true;
}

bool aes_key_unwrap(const uint8_t kek[16], size_t n, const uint8_t* cipher, uint8_t* plain) {
    if (n < 2) return false;
    Aes128Ctx aes;
    aes128_init(&aes, kek);
    uint8_t a[8];
    __builtin_memcpy(a, cipher, 8);
    __builtin_memcpy(plain, cipher + 8, n * 8u);
    for (size_t j = 6; j-- > 0;) {
        for (size_t i = n; i >= 1; --i) {
            uint8_t b[16];
            const uint64_t t = static_cast<uint64_t>(n * j + i);
            __builtin_memcpy(b, a, 8);
            b[7] ^= static_cast<uint8_t>(t);
            b[6] ^= static_cast<uint8_t>(t >> 8);
            b[5] ^= static_cast<uint8_t>(t >> 16);
            b[4] ^= static_cast<uint8_t>(t >> 24);
            __builtin_memcpy(b + 8, plain + (i - 1u) * 8u, 8);
            aes128_decrypt_block(&aes, b, b);
            __builtin_memcpy(a, b, 8);
            __builtin_memcpy(plain + (i - 1u) * 8u, b + 8, 8);
        }
    }
    uint8_t expected[8];
    __builtin_memset(expected, 0xA6, 8);
    return crypto_eq(a, expected, 8);
}

// --- AES-128-CCM (RFC 3610 / IEEE 802.11i, L=2, M=8) ---

namespace {

void ccm_cbc_mac(const Aes128Ctx* aes, const uint8_t nonce[13],
                 const uint8_t* aad, size_t aad_len,
                 const uint8_t* msg, size_t msg_len, uint8_t mac_out[8]) {
    uint8_t x[16]{};
    // B0
    x[0] = static_cast<uint8_t>((aad_len > 0 ? 0x40u : 0u) | (3u << 3) | 1u);
    __builtin_memcpy(x + 1, nonce, 13);
    x[14] = static_cast<uint8_t>(msg_len >> 8);
    x[15] = static_cast<uint8_t>(msg_len);
    aes128_encrypt_block(aes, x, x);

    // AAD (encoded with 2-byte length prefix; valid for aad_len < 0xFF00)
    if (aad_len > 0) {
        x[0] ^= static_cast<uint8_t>(aad_len >> 8);
        x[1] ^= static_cast<uint8_t>(aad_len);
        size_t pos = 0;
        size_t idx = 2;
        while (pos < aad_len) {
            x[idx++] ^= aad[pos++];
            if (idx == 16) {
                aes128_encrypt_block(aes, x, x);
                idx = 0;
            }
        }
        if (idx > 0) aes128_encrypt_block(aes, x, x);
    }

    // Payload
    size_t pos = 0;
    while (pos < msg_len) {
        const size_t n = (msg_len - pos < 16u) ? (msg_len - pos) : 16u;
        for (size_t i = 0; i < n; ++i) x[i] ^= msg[pos + i];
        aes128_encrypt_block(aes, x, x);
        pos += n;
    }
    __builtin_memcpy(mac_out, x, 8);
}

void ccm_ctr_crypt(const Aes128Ctx* aes, const uint8_t nonce[13],
                   const uint8_t* in, uint8_t* out, size_t len, uint8_t s0_out[8]) {
    uint8_t ctr[16];
    ctr[0] = 0x01u; // L - 1 = 1
    __builtin_memcpy(ctr + 1, nonce, 13);
    ctr[14] = 0;
    ctr[15] = 0;
    uint8_t s[16];
    aes128_encrypt_block(aes, ctr, s);
    __builtin_memcpy(s0_out, s, 8);

    uint16_t blk = 1;
    size_t pos = 0;
    while (pos < len) {
        ctr[14] = static_cast<uint8_t>(blk >> 8);
        ctr[15] = static_cast<uint8_t>(blk);
        ++blk;
        aes128_encrypt_block(aes, ctr, s);
        const size_t n = (len - pos < 16u) ? (len - pos) : 16u;
        for (size_t i = 0; i < n; ++i) out[pos + i] = in[pos + i] ^ s[i];
        pos += n;
    }
}

} // namespace

bool aes128_ccm_encrypt(const uint8_t key[16], const uint8_t nonce[13],
                        const uint8_t* aad, size_t aad_len,
                        const uint8_t* plain, size_t plain_len,
                        uint8_t* cipher_out, uint8_t mic_out[8]) {
    if (plain_len > 0xFFFFu || aad_len >= 0xFF00u) return false;
    Aes128Ctx aes;
    aes128_init(&aes, key);
    uint8_t t[8], s0[8];
    ccm_cbc_mac(&aes, nonce, aad, aad_len, plain, plain_len, t);
    ccm_ctr_crypt(&aes, nonce, plain, cipher_out, plain_len, s0);
    for (int i = 0; i < 8; ++i) mic_out[i] = t[i] ^ s0[i];
    return true;
}

bool aes128_ccm_decrypt(const uint8_t key[16], const uint8_t nonce[13],
                        const uint8_t* aad, size_t aad_len,
                        const uint8_t* cipher, size_t cipher_len,
                        const uint8_t mic[8], uint8_t* plain_out) {
    if (cipher_len > 0xFFFFu || aad_len >= 0xFF00u) return false;
    Aes128Ctx aes;
    aes128_init(&aes, key);
    uint8_t t[8], s0[8], calc[8];
    ccm_ctr_crypt(&aes, nonce, cipher, plain_out, cipher_len, s0);
    for (int i = 0; i < 8; ++i) t[i] = mic[i] ^ s0[i];
    ccm_cbc_mac(&aes, nonce, aad, aad_len, plain_out, cipher_len, calc);
    return crypto_eq(t, calc, 8);
}

size_t ccmp_encrypt_frame(const uint8_t tk[16], uint8_t key_id, uint64_t pn,
                          const uint8_t* hdr, size_t hdr_len,
                          const uint8_t* plain, size_t plain_len,
                          uint8_t* out) {
    uint8_t aad[30], nonce[13];
    const size_t aad_len = build_ccmp_aad_nonce(hdr, hdr_len, pn, aad, nonce);
    if (!aad_len) return 0;

    // 8-byte CCMP header
    out[0] = static_cast<uint8_t>(pn);
    out[1] = static_cast<uint8_t>(pn >> 8);
    out[2] = 0;
    out[3] = static_cast<uint8_t>(((key_id & 3u) << 6) | 0x20u); // ExtIV = 1
    out[4] = static_cast<uint8_t>(pn >> 16);
    out[5] = static_cast<uint8_t>(pn >> 24);
    out[6] = static_cast<uint8_t>(pn >> 32);
    out[7] = static_cast<uint8_t>(pn >> 40);

    if (!aes128_ccm_encrypt(tk, nonce, aad, aad_len, plain, plain_len, out + 8, out + 8 + plain_len)) return 0;
    return 8u + plain_len + 8u;
}

size_t ccmp_decrypt_frame(const uint8_t tk[16],
                          const uint8_t* hdr, size_t hdr_len,
                          const uint8_t* in, size_t in_len,
                          uint8_t* plain_out, uint64_t* pn_out, uint8_t* key_id_out) {
    if (in_len < 16u || (in[3] & 0x20u) == 0) return 0; // must have ExtIV
    const uint64_t pn = static_cast<uint64_t>(in[0]) |
                        (static_cast<uint64_t>(in[1]) << 8) |
                        (static_cast<uint64_t>(in[4]) << 16) |
                        (static_cast<uint64_t>(in[5]) << 24) |
                        (static_cast<uint64_t>(in[6]) << 32) |
                        (static_cast<uint64_t>(in[7]) << 40);
    if (pn_out) *pn_out = pn;
    if (key_id_out) *key_id_out = static_cast<uint8_t>((in[3] >> 6) & 3u);

    uint8_t aad[30], nonce[13];
    const size_t aad_len = build_ccmp_aad_nonce(hdr, hdr_len, pn, aad, nonce);
    if (!aad_len) return 0;

    const size_t data_len = in_len - 16u;
    if (!aes128_ccm_decrypt(tk, nonce, aad, aad_len, in + 8, data_len, in + 8 + data_len, plain_out)) return 0;
    return data_len;
}

// --- RC4 & CRC32 ---

void rc4_crypt(const uint8_t* key, size_t key_len, const uint8_t* in, uint8_t* out, size_t len) {
    uint8_t s[256];
    for (int i = 0; i < 256; ++i) s[i] = static_cast<uint8_t>(i);
    uint8_t j = 0;
    for (int i = 0; i < 256; ++i) {
        j = static_cast<uint8_t>(j + s[i] + key[static_cast<size_t>(i) % key_len]);
        const uint8_t t = s[i]; s[i] = s[j]; s[j] = t;
    }
    uint8_t i = 0;
    j = 0;
    for (size_t k = 0; k < len; ++k) {
        i = static_cast<uint8_t>(i + 1u);
        j = static_cast<uint8_t>(j + s[i]);
        const uint8_t t = s[i]; s[i] = s[j]; s[j] = t;
        out[k] = in[k] ^ s[static_cast<uint8_t>(s[i] + s[j])];
    }
}

uint32_t crc32_ieee(const uint8_t* data, size_t len) {
    uint32_t crc = 0xFFFFFFFFu;
    for (size_t i = 0; i < len; ++i) {
        crc ^= data[i];
        for (int b = 0; b < 8; ++b) {
            crc = (crc >> 1) ^ (0xEDB88320u & (0u - (crc & 1u)));
        }
    }
    return ~crc;
}

// --- WEP ---

size_t wep_encrypt(const uint8_t* key, size_t key_len, uint8_t key_id, const uint8_t iv[3],
                   const uint8_t* plain, size_t plain_len, uint8_t* out) {
    if (key_len != 5 && key_len != 13) return 0;
    out[0] = iv[0];
    out[1] = iv[1];
    out[2] = iv[2];
    out[3] = static_cast<uint8_t>((key_id & 3u) << 6);

    uint8_t rc4key[16];
    rc4key[0] = iv[0];
    rc4key[1] = iv[1];
    rc4key[2] = iv[2];
    __builtin_memcpy(rc4key + 3, key, key_len);

    // Copy plaintext + ICV into out+4, then encrypt in-place
    __builtin_memcpy(out + 4, plain, plain_len);
    const uint32_t icv = crc32_ieee(plain, plain_len);
    wr_le32(out + 4 + plain_len, icv);
    rc4_crypt(rc4key, 3u + key_len, out + 4, out + 4, plain_len + 4u);
    return 4u + plain_len + 4u;
}

size_t wep_decrypt(const uint8_t* key, size_t key_len,
                   const uint8_t* in, size_t in_len, uint8_t* plain_out) {
    if ((key_len != 5 && key_len != 13) || in_len < 8u) return 0;
    uint8_t rc4key[16];
    rc4key[0] = in[0];
    rc4key[1] = in[1];
    rc4key[2] = in[2];
    __builtin_memcpy(rc4key + 3, key, key_len);

    const size_t data_len = in_len - 8u;
    rc4_crypt(rc4key, 3u + key_len, in + 4, plain_out, data_len + 4u);
    const uint32_t rx_icv = rd_le32(plain_out + data_len);
    const uint32_t calc_icv = crc32_ieee(plain_out, data_len);
    return rx_icv == calc_icv ? data_len : 0;
}

// --- TKIP ---

void tkip_phase1(uint16_t p1k[5], const uint8_t tk[16], const uint8_t ta[6], uint32_t iv32) {
    p1k[0] = static_cast<uint16_t>(iv32 & 0xFFFFu);
    p1k[1] = static_cast<uint16_t>(iv32 >> 16);
    p1k[2] = rd_le16(ta + 0);
    p1k[3] = rd_le16(ta + 2);
    p1k[4] = rd_le16(ta + 4);

    for (int i = 0; i < 8; ++i) {
        const int j = 2 * (i & 1);
        p1k[0] = static_cast<uint16_t>(p1k[0] + tkip_s(static_cast<uint16_t>(p1k[4] ^ rd_le16(tk + 0 + j))));
        p1k[1] = static_cast<uint16_t>(p1k[1] + tkip_s(static_cast<uint16_t>(p1k[0] ^ rd_le16(tk + 4 + j))));
        p1k[2] = static_cast<uint16_t>(p1k[2] + tkip_s(static_cast<uint16_t>(p1k[1] ^ rd_le16(tk + 8 + j))));
        p1k[3] = static_cast<uint16_t>(p1k[3] + tkip_s(static_cast<uint16_t>(p1k[2] ^ rd_le16(tk + 12 + j))));
        p1k[4] = static_cast<uint16_t>(p1k[4] + tkip_s(static_cast<uint16_t>(p1k[3] ^ rd_le16(tk + 0 + j))) + static_cast<uint16_t>(i));
    }
}

void tkip_phase2(uint8_t rc4key[16], const uint8_t tk[16], const uint16_t p1k[5], uint16_t iv16) {
    uint16_t ppk[6];
    ppk[0] = p1k[0];
    ppk[1] = p1k[1];
    ppk[2] = p1k[2];
    ppk[3] = p1k[3];
    ppk[4] = p1k[4];
    ppk[5] = static_cast<uint16_t>(p1k[4] + iv16);

    ppk[0] = static_cast<uint16_t>(ppk[0] + tkip_s(static_cast<uint16_t>(ppk[5] ^ rd_le16(tk + 0))));
    ppk[1] = static_cast<uint16_t>(ppk[1] + tkip_s(static_cast<uint16_t>(ppk[0] ^ rd_le16(tk + 2))));
    ppk[2] = static_cast<uint16_t>(ppk[2] + tkip_s(static_cast<uint16_t>(ppk[1] ^ rd_le16(tk + 4))));
    ppk[3] = static_cast<uint16_t>(ppk[3] + tkip_s(static_cast<uint16_t>(ppk[2] ^ rd_le16(tk + 6))));
    ppk[4] = static_cast<uint16_t>(ppk[4] + tkip_s(static_cast<uint16_t>(ppk[3] ^ rd_le16(tk + 8))));
    ppk[5] = static_cast<uint16_t>(ppk[5] + tkip_s(static_cast<uint16_t>(ppk[4] ^ rd_le16(tk + 10))));

    ppk[0] = static_cast<uint16_t>(ppk[0] + rotr1(static_cast<uint16_t>(ppk[5] ^ rd_le16(tk + 12))));
    ppk[1] = static_cast<uint16_t>(ppk[1] + rotr1(static_cast<uint16_t>(ppk[0] ^ rd_le16(tk + 14))));
    ppk[2] = static_cast<uint16_t>(ppk[2] + rotr1(ppk[1]));
    ppk[3] = static_cast<uint16_t>(ppk[3] + rotr1(ppk[2]));
    ppk[4] = static_cast<uint16_t>(ppk[4] + rotr1(ppk[3]));
    ppk[5] = static_cast<uint16_t>(ppk[5] + rotr1(ppk[4]));

    rc4key[0] = static_cast<uint8_t>(iv16 >> 8);
    rc4key[1] = static_cast<uint8_t>((rc4key[0] | 0x20u) & 0x7Fu);
    rc4key[2] = static_cast<uint8_t>(iv16 & 0xFFu);
    rc4key[3] = static_cast<uint8_t>((static_cast<uint16_t>(ppk[5] ^ rd_le16(tk + 0)) >> 1) & 0xFFu);

    for (int i = 0; i < 6; ++i) {
        rc4key[4 + 2 * i]     = static_cast<uint8_t>(ppk[i] & 0xFFu);
        rc4key[4 + 2 * i + 1] = static_cast<uint8_t>(ppk[i] >> 8);
    }
}

void michael_mic(const uint8_t key[8], const uint8_t da[6], const uint8_t sa[6], uint8_t priority,
                 const uint8_t* data, size_t data_len, uint8_t mic_out[8]) {
    uint32_t l = rd_le32(key);
    uint32_t r = rd_le32(key + 4);

    uint8_t hdr[16]{};
    __builtin_memcpy(hdr, da, 6);
    __builtin_memcpy(hdr + 6, sa, 6);
    hdr[12] = priority;
    for (int i = 0; i < 4; ++i) {
        l ^= rd_le32(hdr + i * 4);
        michael_block(l, r);
    }

    size_t pos = 0;
    while (pos + 4u <= data_len) {
        l ^= rd_le32(data + pos);
        michael_block(l, r);
        pos += 4u;
    }

    uint8_t tail[8]{};
    const size_t rem = data_len - pos;
    if (rem > 0) __builtin_memcpy(tail, data + pos, rem);
    tail[rem] = 0x5Au;
    l ^= rd_le32(tail);
    michael_block(l, r);
    l ^= rd_le32(tail + 4);
    michael_block(l, r);

    wr_le32(mic_out, l);
    wr_le32(mic_out + 4, r);
}

size_t tkip_encrypt_frame(const uint8_t tk[16], const uint8_t mic_key[8], uint8_t key_id, uint64_t tsc,
                          const uint8_t ta[6], const uint8_t da[6], const uint8_t sa[6], uint8_t priority,
                          const uint8_t* plain, size_t plain_len, uint8_t* out) {
    const uint16_t iv16 = static_cast<uint16_t>(tsc & 0xFFFFu);
    const uint32_t iv32 = static_cast<uint32_t>(tsc >> 16);

    uint16_t p1k[5];
    uint8_t rc4key[16];
    tkip_phase1(p1k, tk, ta, iv32);
    tkip_phase2(rc4key, tk, p1k, iv16);

    // 8-byte TKIP IV/ExtIV header
    out[0] = static_cast<uint8_t>(iv16 >> 8);
    out[1] = static_cast<uint8_t>((out[0] | 0x20u) & 0x7Fu);
    out[2] = static_cast<uint8_t>(iv16 & 0xFFu);
    out[3] = static_cast<uint8_t>(((key_id & 3u) << 6) | 0x20u); // ExtIV = 1
    out[4] = static_cast<uint8_t>(iv32);
    out[5] = static_cast<uint8_t>(iv32 >> 8);
    out[6] = static_cast<uint8_t>(iv32 >> 16);
    out[7] = static_cast<uint8_t>(iv32 >> 24);

    // Plaintext || Michael MIC (8) || CRC32 ICV (4)
    __builtin_memcpy(out + 8, plain, plain_len);
    michael_mic(mic_key, da, sa, priority, plain, plain_len, out + 8 + plain_len);
    const uint32_t icv = crc32_ieee(out + 8, plain_len + 8u);
    wr_le32(out + 8 + plain_len + 8u, icv);

    rc4_crypt(rc4key, 16, out + 8, out + 8, plain_len + 12u);
    return 8u + plain_len + 12u;
}

size_t tkip_decrypt_frame(const uint8_t tk[16], const uint8_t mic_key[8],
                          const uint8_t ta[6], const uint8_t da[6], const uint8_t sa[6], uint8_t priority,
                          const uint8_t* in, size_t in_len,
                          uint8_t* plain_out, uint64_t* tsc_out, uint8_t* key_id_out) {
    if (in_len < 20u || (in[3] & 0x20u) == 0) return 0;
    const uint16_t iv16 = static_cast<uint16_t>((static_cast<uint16_t>(in[0]) << 8) | in[2]);
    const uint32_t iv32 = rd_le32(in + 4);
    if (tsc_out) *tsc_out = (static_cast<uint64_t>(iv32) << 16) | iv16;
    if (key_id_out) *key_id_out = static_cast<uint8_t>((in[3] >> 6) & 3u);

    uint16_t p1k[5];
    uint8_t rc4key[16];
    tkip_phase1(p1k, tk, ta, iv32);
    tkip_phase2(rc4key, tk, p1k, iv16);

    const size_t data_len = in_len - 20u;
    rc4_crypt(rc4key, 16, in + 8, plain_out, data_len + 12u);

    const uint32_t rx_icv = rd_le32(plain_out + data_len + 8u);
    const uint32_t calc_icv = crc32_ieee(plain_out, data_len + 8u);
    if (rx_icv != calc_icv) return 0;

    uint8_t calc_mic[8];
    michael_mic(mic_key, da, sa, priority, plain_out, data_len, calc_mic);
    if (!crypto_eq(calc_mic, plain_out + data_len, 8)) return 0;
    return data_len;
}

bool crypto_eq(const uint8_t* a, const uint8_t* b, size_t len) {
    uint8_t diff = 0;
    for (size_t i = 0; i < len; ++i) diff |= a[i] ^ b[i];
    return diff == 0;
}

} // namespace net::wifi
