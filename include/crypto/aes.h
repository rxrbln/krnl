// AES-128 and AES-256 block cipher (FIPS 197), with the instructions of the CPU where it has them
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "abi/endian.h"
#include "block_hash.h"
#include "wipe.h"

#if defined(__x86_64__) || defined(__aarch64__) || (!__STDC_HOSTED__ && defined(__riscv) && __riscv_xlen == 64)
#define CRYPTO_AES_HW 1
#endif
#if defined(CRYPTO_AES_HW) && !__STDC_HOSTED__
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

namespace crypto {

constexpr size_t kAesBlock = 16;

namespace aes {

inline constexpr uint8_t kSbox[256] = {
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

inline constexpr uint8_t kInvSbox[256] = {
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

struct alignas(8) Keys { // a round key per row, in the byte order of AES
    uint8_t k[15][kAesBlock];
    uint32_t rounds;
};

constexpr uint8_t xtime(uint8_t x) { return static_cast<uint8_t>((x << 1) ^ (0x1B & -(x >> 7))); }

// SubBytes and MixColumns, or their inverses, of a byte in row 0, as a little-endian column
template <bool Decrypt> struct RoundTable {
    uint32_t t[256]{};
    constexpr RoundTable() {
        for (size_t i = 0; i < 256; ++i) {
            const uint8_t x = Decrypt ? kInvSbox[i] : kSbox[i], x2 = xtime(x), x4 = xtime(x2), x8 = xtime(x4);
            const uint32_t a = Decrypt ? x8 ^ x4 ^ x2 : x2, b = Decrypt ? x8 ^ x : x, c = Decrypt ? x8 ^ x4 ^ x : x, d = Decrypt ? x8 ^ x2 ^ x : x2 ^ x;
            t[i] = a | b << 8 | c << 16 | d << 24;
        }
    }
};
template <bool Decrypt> inline constexpr RoundTable<Decrypt> kRoundTable{};

template <bool Decrypt> uint32_t mix_columns(const uint8_t* b) {
    const uint32_t* t = kRoundTable<Decrypt>.t;
    return t[b[0]] ^ rotl(t[b[1]], 8) ^ rotl(t[b[2]], 16) ^ rotl(t[b[3]], 24);
}

// `len` is 16, 24 or 32.
inline void expand(Keys& keys, const uint8_t* key, size_t len) {
    uint8_t *k = keys.k[0], rcon = 1, t[4];
    keys.rounds = static_cast<uint32_t>(len / 4 + 6);
    __builtin_memcpy(k, key, len);
    for (size_t i = len; i < kAesBlock * (keys.rounds + 1); i += 4) {
        const bool first = i % len == 0, sub = first || (len > 24 && i % len == 16);
        for (size_t j = 0; j < 4; ++j) t[j] = k[i - 4 + (first ? (j + 1) % 4 : j)];
        for (size_t j = 0; j < 4 && sub; ++j) t[j] = kSbox[t[j]];
        if (first) t[0] ^= rcon, rcon = xtime(rcon);
        for (size_t j = 0; j < 4; ++j) k[i + j] = k[i + j - len] ^ t[j];
    }
    wipe(t, sizeof(t));
}

// Reversed, and with InvMixColumns applied, so that decryption has the order of steps of encryption
inline void expand_decrypt(Keys& keys, const uint8_t* key, size_t len) {
    Keys forward;
    expand(forward, key, len);
    keys.rounds = forward.rounds;
    for (size_t r = 0; r <= keys.rounds; ++r) {
        const uint8_t* from = forward.k[keys.rounds - r];
        for (size_t c = 0; c < kAesBlock; c += 4) {
            uint8_t b[4];
            for (size_t i = 0; i < 4; ++i) b[i] = kSbox[from[c + i]];
            if (r == 0 || r == keys.rounds) __builtin_memcpy(keys.k[r] + c, from + c, 4);
            else abi::wr_le32(keys.k[r] + c, mix_columns<true>(b));
            wipe(b, sizeof(b));
        }
    }
    wipe(&forward, sizeof(forward));
}

template <bool Decrypt> void block_sw(const Keys& ks, const uint8_t* in, uint8_t* out) {
    const uint8_t* box = Decrypt ? kInvSbox : kSbox;
    uint32_t s[4], t[4];
    for (size_t c = 0; c < 4; ++c) s[c] = abi::rd_le32(in + 4 * c) ^ abi::rd_le32(ks.k[0] + 4 * c);
    for (size_t r = 1; r <= ks.rounds; ++r) {
        for (size_t c = 0; c < 4; ++c) {
            uint8_t b[4]; // with ShiftRows
            for (size_t i = 0; i < 4; ++i) b[i] = static_cast<uint8_t>(s[(Decrypt ? c - i : c + i) % 4] >> (8 * i));
            if (r < ks.rounds) t[c] = mix_columns<Decrypt>(b);
            else t[c] = box[b[0]] | static_cast<uint32_t>(box[b[1]]) << 8 | static_cast<uint32_t>(box[b[2]]) << 16 | static_cast<uint32_t>(box[b[3]]) << 24;
            t[c] ^= abi::rd_le32(ks.k[r] + 4 * c);
        }
        __builtin_memcpy(s, t, sizeof(s));
    }
    for (size_t c = 0; c < 4; ++c) abi::wr_le32(out + 4 * c, s[c]);
}

// Unlike encryption, decryption is an option of its own on RV64.
struct Cpu {
    bool encrypt = false, decrypt = false;
};
inline Cpu cpu() {
#if !defined(CRYPTO_AES_HW)
    return {};
#elif !__STDC_HOSTED__ && defined(__riscv)
    const uint32_t f = abi::vdso_cpu_features();
    return {(f & abi::kCpuAes) != 0, (f & abi::kCpuAesDecrypt) != 0};
#elif !__STDC_HOSTED__
    const bool has = (abi::vdso_cpu_features() & abi::kCpuAes) != 0;
    return {has, has};
#elif defined(__x86_64__)
    unsigned a, b, c, d;
    __cpuid(1, a, b, c, d);
    return {(c & bit_AES) != 0, (c & bit_AES) != 0};
#elif defined(__linux__)
    const bool has = (getauxval(AT_HWCAP) & HWCAP_AES) != 0;
    return {has, has};
#else
    return {};
#endif
}

// `N` blocks at once, as the instructions take several cycles but one or two start in each. With `mask`, a block
// per block, that is added before and after (XEX).
#if defined(__x86_64__)
template <bool Decrypt, size_t N>
__attribute__((target("aes")))
void blocks_hw(const Keys& ks, const uint8_t* in, uint8_t* out, const uint8_t* mask) {
    auto load = [](const uint8_t* p) { return _mm_loadu_si128(reinterpret_cast<const __m128i_u*>(p)); };
    __m128i b[N];
    const auto first = load(ks.k[0]), last = load(ks.k[ks.rounds]);
    for (size_t i = 0; i < N; ++i) {
        b[i] = _mm_xor_si128(load(in + 16 * i), first);
        if (mask) b[i] = _mm_xor_si128(b[i], load(mask + 16 * i));
    }
    for (size_t r = 1; r < ks.rounds; ++r) {
        const auto key = load(ks.k[r]);
        for (size_t i = 0; i < N; ++i) b[i] = Decrypt ? _mm_aesdec_si128(b[i], key) : _mm_aesenc_si128(b[i], key);
    }
    for (size_t i = 0; i < N; ++i) {
        b[i] = Decrypt ? _mm_aesdeclast_si128(b[i], last) : _mm_aesenclast_si128(b[i], last);
        if (mask) b[i] = _mm_xor_si128(b[i], load(mask + 16 * i));
        _mm_storeu_si128(reinterpret_cast<__m128i_u*>(out + 16 * i), b[i]);
    }
}
#elif defined(__aarch64__)
template <bool Decrypt, size_t N>
__attribute__((target("+crypto")))
void blocks_hw(const Keys& ks, const uint8_t* in, uint8_t* out, const uint8_t* mask) {
    // AESE/AESD apply the key before the round, leaving the final XOR separate.
    uint8x16_t b[N];
    for (size_t i = 0; i < N; ++i) {
        b[i] = vld1q_u8(in + 16 * i);
        if (mask) b[i] = veorq_u8(b[i], vld1q_u8(mask + 16 * i));
    }
    for (size_t r = 0; r + 1 < ks.rounds; ++r) {
        const auto key = vld1q_u8(ks.k[r]);
        for (size_t i = 0; i < N; ++i) b[i] = Decrypt ? vaesimcq_u8(vaesdq_u8(b[i], key)) : vaesmcq_u8(vaeseq_u8(b[i], key));
    }
    const auto key = vld1q_u8(ks.k[ks.rounds - 1]), last = vld1q_u8(ks.k[ks.rounds]);
    for (size_t i = 0; i < N; ++i) {
        b[i] = veorq_u8(Decrypt ? vaesdq_u8(b[i], key) : vaeseq_u8(b[i], key), last);
        if (mask) b[i] = veorq_u8(b[i], vld1q_u8(mask + 16 * i));
        vst1q_u8(out + 16 * i, b[i]);
    }
}
#elif !__STDC_HOSTED__ && defined(__riscv) && __riscv_xlen == 64
inline uint64_t load_half(const uint8_t* p) {
    uint64_t v;
    __builtin_memcpy(&v, p, sizeof(v));
    return v;
}

template <bool Decrypt, size_t N>
__attribute__((target("arch=+zkne,+zknd")))
void blocks_hw(const Keys& ks, const uint8_t* in, uint8_t* out, const uint8_t* mask) {
    // Only the key schedules are aligned, the blocks may start at any byte.
    uint64_t lo[N], hi[N];
    for (size_t i = 0; i < N; ++i) {
        lo[i] = load_half(in + 16 * i) ^ load_half(ks.k[0]), hi[i] = load_half(in + 16 * i + 8) ^ load_half(ks.k[0] + 8);
        if (mask) lo[i] ^= load_half(mask + 16 * i), hi[i] ^= load_half(mask + 16 * i + 8);
    }
    // The same instruction with reversed operands computes the upper half.
    for (size_t r = 1; r <= ks.rounds; ++r) {
        const uint64_t k0 = load_half(ks.k[r]), k1 = load_half(ks.k[r] + 8);
        for (size_t i = 0; i < N; ++i) {
            uint64_t l, h;
            if constexpr (Decrypt) {
                l = r < ks.rounds ? __builtin_riscv_aes64dsm(lo[i], hi[i]) : __builtin_riscv_aes64ds(lo[i], hi[i]);
                h = r < ks.rounds ? __builtin_riscv_aes64dsm(hi[i], lo[i]) : __builtin_riscv_aes64ds(hi[i], lo[i]);
            } else {
                l = r < ks.rounds ? __builtin_riscv_aes64esm(lo[i], hi[i]) : __builtin_riscv_aes64es(lo[i], hi[i]);
                h = r < ks.rounds ? __builtin_riscv_aes64esm(hi[i], lo[i]) : __builtin_riscv_aes64es(hi[i], lo[i]);
            }
            lo[i] = l ^ k0, hi[i] = h ^ k1;
        }
    }
    for (size_t i = 0; i < N; ++i) {
        if (mask) lo[i] ^= load_half(mask + 16 * i), hi[i] ^= load_half(mask + 16 * i + 8);
        __builtin_memcpy(out + 16 * i, &lo[i], 8);
        __builtin_memcpy(out + 16 * i + 8, &hi[i], 8);
    }
}
#endif

} // namespace aes

template <bool Decrypt> class AesCipher {
public:
    AesCipher(const uint8_t* key, size_t len, bool hardware) : hardware_(hardware) {
        if constexpr (Decrypt) aes::expand_decrypt(keys_, key, len);
        else aes::expand(keys_, key, len);
    }
    ~AesCipher() { wipe(this, sizeof(*this)); }
    AesCipher(const AesCipher&) = delete;
    AesCipher& operator=(const AesCipher&) = delete;

    // `N` blocks, each XORed with its block of `mask` before and after if there is one; `out` may be `in`.
    template <size_t N> void crypt(const uint8_t* in, uint8_t* out, const uint8_t* mask = nullptr) const {
#if defined(CRYPTO_AES_HW)
        if (hardware_) return aes::blocks_hw<Decrypt, N>(keys_, in, out, mask);
#endif
        for (size_t i = 0; i < N * kAesBlock; i += kAesBlock) {
            uint8_t b[kAesBlock];
            for (size_t j = 0; j < kAesBlock; ++j) b[j] = mask ? in[i + j] ^ mask[i + j] : in[i + j];
            aes::block_sw<Decrypt>(keys_, b, b);
            for (size_t j = 0; j < kAesBlock; ++j) out[i + j] = mask ? b[j] ^ mask[i + j] : b[j];
        }
    }

private:
    aes::Keys keys_;
    [[maybe_unused]] bool hardware_;
};

// Keys of 16, 24 or 32 bytes
class Aes : public AesCipher<false> {
public:
    Aes(const uint8_t* key, size_t len, bool hardware = aes::cpu().encrypt) : AesCipher(key, len, hardware) {}
    void encrypt(const uint8_t in[kAesBlock], uint8_t out[kAesBlock]) const { crypt<1>(in, out); }
};

// Only key unwrapping and XTS need the inverse cipher, the other modes encrypt in both directions.
class AesDecrypt : public AesCipher<true> {
public:
    AesDecrypt(const uint8_t* key, size_t len, bool hardware = aes::cpu().decrypt) : AesCipher(key, len, hardware) {}
    void decrypt(const uint8_t in[kAesBlock], uint8_t out[kAesBlock]) const { crypt<1>(in, out); }
};

struct Aes128 : Aes {
    explicit Aes128(const uint8_t key[16], bool hardware = aes::cpu().encrypt) : Aes(key, 16, hardware) {}
};
struct Aes128Decrypt : AesDecrypt {
    explicit Aes128Decrypt(const uint8_t key[16], bool hardware = aes::cpu().decrypt) : AesDecrypt(key, 16, hardware) {}
};

} // namespace crypto
