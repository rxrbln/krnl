// AES-128-GCM and AES-256-GCM authenticated encryption (NIST SP 800-38D)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "abi/endian.h"
#include "aes.h"
#include "wipe.h"

namespace crypto {

constexpr size_t kGcmTag   = 16;
constexpr size_t kGcmNonce = 12;

class AesGcm {
public:
    // `key_len` must be 16 (AES-128-GCM) or 32 (AES-256-GCM).
    AesGcm(const uint8_t* key, size_t key_len, bool hardware = aes::cpu().encrypt)
        : aes_(key, key_len, hardware) {
        uint8_t zero[kAesBlock]{};
        aes_.encrypt(zero, h_);
    }
    ~AesGcm() { wipe(h_, sizeof(h_)); }
    AesGcm(const AesGcm&) = delete;
    AesGcm& operator=(const AesGcm&) = delete;

    // Encrypts `n` bytes from `src` to `dst` (may alias) and writes the 16-byte tag.
    void seal(uint8_t* dst, uint8_t tag[kGcmTag], const uint8_t* nonce,
              const uint8_t* aad, size_t aad_len, const uint8_t* src, size_t n, size_t nonce_len = kGcmNonce) const {
        uint8_t j0[kAesBlock];
        start(j0, nonce, nonce_len);

        uint8_t ctr[kAesBlock];
        __builtin_memcpy(ctr, j0, kAesBlock);
        inc32(ctr);
        gctr(ctr, dst, src, n);

        uint8_t s[kAesBlock]{};
        ghash(s, aad, aad_len, dst, n);
        uint8_t ek0[kAesBlock];
        aes_.encrypt(j0, ek0);
        for (size_t i = 0; i < kGcmTag; ++i) tag[i] = s[i] ^ ek0[i];

        wipe(ek0, sizeof(ek0));
        wipe(s, sizeof(s));
        wipe(j0, sizeof(j0));
        wipe(ctr, sizeof(ctr));
    }

    // Decrypts `n` bytes from `src` to `dst` (may alias) if `tag` matches; wipes `dst` and returns false otherwise.
    // A tag may be cut to its first `tag_len` bytes.
    bool open(uint8_t* dst, const uint8_t* tag, const uint8_t* nonce,
              const uint8_t* aad, size_t aad_len, const uint8_t* src, size_t n, size_t nonce_len = kGcmNonce, size_t tag_len = kGcmTag) const {
        uint8_t j0[kAesBlock];
        start(j0, nonce, nonce_len);

        uint8_t s[kAesBlock]{};
        ghash(s, aad, aad_len, src, n);
        uint8_t ek0[kAesBlock], expected[kGcmTag];
        aes_.encrypt(j0, ek0);
        for (size_t i = 0; i < kGcmTag; ++i) expected[i] = s[i] ^ ek0[i];

        const bool ok = equal(expected, tag, tag_len);
        if (ok) {
            uint8_t ctr[kAesBlock];
            __builtin_memcpy(ctr, j0, kAesBlock);
            inc32(ctr);
            gctr(ctr, dst, src, n);
            wipe(ctr, sizeof(ctr));
        } else if (n) {
            wipe(dst, n);
        }

        wipe(expected, sizeof(expected));
        wipe(ek0, sizeof(ek0));
        wipe(s, sizeof(s));
        wipe(j0, sizeof(j0));
        return ok;
    }

private:
    // The first counter block (SP 800-38D, 7.1)
    void start(uint8_t j0[kAesBlock], const uint8_t* nonce, size_t len) const {
        if (len != kGcmNonce) return ghash(j0, nullptr, 0, nonce, len);
        __builtin_memcpy(j0, nonce, kGcmNonce);
        abi::wr_be32(j0 + kGcmNonce, 1u);
    }

    static void inc32(uint8_t ctr[kAesBlock]) {
        abi::wr_be32(ctr + 12, abi::rd_be32(ctr + 12) + 1u);
    }

    // Constant-time multiplication in GF(2^128) modulo x^128 + x^7 + x^2 + x + 1
    void ghash_mul(uint8_t y[kAesBlock]) const {
        uint64_t z0 = 0, z1 = 0;
        uint64_t v0 = abi::rd_be64(h_), v1 = abi::rd_be64(h_ + 8);

        for (size_t i = 0; i < kAesBlock; ++i) {
            const uint8_t x = y[i];
            for (int bit = 7; bit >= 0; --bit) {
                const uint64_t mask = 0ULL - static_cast<uint64_t>((x >> bit) & 1u);
                z0 ^= v0 & mask;
                z1 ^= v1 & mask;
                const uint64_t lsb = 0ULL - (v1 & 1ULL);
                v1 = (v1 >> 1) | (v0 << 63);
                v0 = (v0 >> 1) ^ (0xE100000000000000ULL & lsb);
            }
        }
        abi::wr_be64(y, z0);
        abi::wr_be64(y + 8, z1);
    }

    void ghash_update(uint8_t y[kAesBlock], const uint8_t* data, size_t len) const {
        while (len >= kAesBlock) {
            for (size_t i = 0; i < kAesBlock; ++i) y[i] ^= data[i];
            ghash_mul(y);
            data += kAesBlock;
            len -= kAesBlock;
        }
        if (len) {
            for (size_t i = 0; i < len; ++i) y[i] ^= data[i];
            ghash_mul(y);
        }
    }

    void ghash(uint8_t y[kAesBlock], const uint8_t* aad, size_t aad_len,
               const uint8_t* ct, size_t ct_len) const {
        __builtin_memset(y, 0, kAesBlock);
        ghash_update(y, aad, aad_len);
        ghash_update(y, ct, ct_len);
        uint8_t lens[kAesBlock];
        abi::wr_be64(lens, static_cast<uint64_t>(aad_len) * 8ULL);
        abi::wr_be64(lens + 8, static_cast<uint64_t>(ct_len) * 8ULL);
        ghash_update(y, lens, kAesBlock);
    }

    void gctr(uint8_t ctr[kAesBlock], uint8_t* dst, const uint8_t* src, size_t n) const {
        uint8_t ks[kAesBlock];
        while (n) {
            aes_.encrypt(ctr, ks);
            inc32(ctr);
            const size_t take = n < kAesBlock ? n : kAesBlock;
            for (size_t i = 0; i < take; ++i) dst[i] = src[i] ^ ks[i];
            dst += take;
            src += take;
            n -= take;
        }
        wipe(ks, sizeof(ks));
    }

    Aes     aes_;
    uint8_t h_[kAesBlock]{};
};

} // namespace crypto
