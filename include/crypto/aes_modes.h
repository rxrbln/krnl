// AES modes: CBC (SP 800-38A), CMAC (RFC 4493), CCM (RFC 3610) and key wrap (RFC 3394)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "aes.h"

namespace crypto {

inline void xor_block(uint8_t* dst, const uint8_t* a, const uint8_t* b) {
    uint64_t x[2], y[2];
    __builtin_memcpy(x, a, sizeof(x));
    __builtin_memcpy(y, b, sizeof(y));
    x[0] ^= y[0], x[1] ^= y[1];
    __builtin_memcpy(dst, x, sizeof(x));
}

// `dst` may be `src`, and `n` counts whole blocks. `iv` becomes the one of what follows.
inline void aes_cbc_encrypt(uint8_t* dst, const Aes& aes, uint8_t iv[kAesBlock], const uint8_t* src, size_t n) {
    for (; n; --n, dst += kAesBlock, src += kAesBlock) {
        xor_block(iv, iv, src);
        aes.encrypt(iv, iv);
        __builtin_memcpy(dst, iv, kAesBlock);
    }
}

inline void aes_cbc_decrypt(uint8_t* dst, const AesDecrypt& aes, uint8_t iv[kAesBlock], const uint8_t* src, size_t n) {
    constexpr size_t kMany = 4;
    uint8_t in[kMany * kAesBlock], b[kMany * kAesBlock];
    while (n) {
        const size_t part = n < kMany ? 1 : kMany, len = part * kAesBlock;
        __builtin_memcpy(in, src, len);
        if (part == kMany) aes.crypt<kMany>(in, b);
        else aes.decrypt(in, b);
        for (size_t i = 0; i < len; i += kAesBlock) xor_block(dst + i, b + i, i ? in + i - kAesBlock : iv);
        __builtin_memcpy(iv, in + len - kAesBlock, kAesBlock);
        dst += len, src += len, n -= part;
    }
    wipe(b, sizeof(b));
}

// PKCS #7: `n` bytes become whole blocks, one more if they already are. Returns the length.
inline size_t aes_cbc_seal(uint8_t* dst, const Aes& aes, uint8_t iv[kAesBlock], const uint8_t* src, size_t n) {
    const size_t whole = n / kAesBlock, rest = n % kAesBlock;
    uint8_t last[kAesBlock];
    __builtin_memset(last, static_cast<int>(kAesBlock - rest), sizeof(last));
    if (rest) __builtin_memcpy(last, src + whole * kAesBlock, rest);
    aes_cbc_encrypt(dst, aes, iv, src, whole);
    aes_cbc_encrypt(dst + whole * kAesBlock, aes, iv, last, 1);
    wipe(last, sizeof(last));
    return (whole + 1) * kAesBlock;
}

// `n` becomes the length without the padding. False, and `dst` erased, when that is not one.
inline bool aes_cbc_open(uint8_t* dst, const AesDecrypt& aes, uint8_t iv[kAesBlock], const uint8_t* src, size_t& n) {
    if (!n || n % kAesBlock) return false;
    aes_cbc_decrypt(dst, aes, iv, src, n / kAesBlock);
    const uint32_t pad = dst[n - 1];
    uint32_t wrong = (pad - 1) >> 4; // not 1 to 16
    for (uint32_t i = 1; i <= kAesBlock; ++i) wrong |= (dst[n - i] ^ pad) & ((i - pad - 1) >> 24);
    if (wrong) return wipe(dst, n), false;
    n -= pad;
    return true;
}

class CbcMac {
public:
    explicit CbcMac(const Aes128& aes) : aes_(aes) {}
    ~CbcMac() { wipe(x_, sizeof(x_)); }
    CbcMac(const CbcMac&) = delete;
    CbcMac& operator=(const CbcMac&) = delete;

    void update(const uint8_t* p, size_t len) {
        while (len) {
            if (!n_ && len >= kAesBlock) {
                xor_block(x_, x_, p);
                aes_.encrypt(x_, x_);
                p += kAesBlock, len -= kAesBlock;
                continue;
            }
            x_[n_++] ^= *p++, --len;
            if (n_ == kAesBlock) aes_.encrypt(x_, x_), n_ = 0;
        }
    }
    void pad() { // with zeros to a whole block
        if (n_) aes_.encrypt(x_, x_), n_ = 0;
    }
    const uint8_t* value() const { return x_; }

private:
    const Aes128& aes_;
    uint8_t x_[kAesBlock]{};
    size_t n_ = 0;
};

inline void aes_cmac(uint8_t tag[kAesBlock], const Aes128& aes, const uint8_t* msg, size_t len) {
    uint8_t last[kAesBlock]{};
    auto twice = [&] { // in GF(2^128)
        const uint8_t carry = last[0] >> 7;
        for (size_t i = 0; i < 15; ++i) last[i] = static_cast<uint8_t>(last[i] << 1 | last[i + 1] >> 7);
        last[15] = static_cast<uint8_t>((last[15] << 1) ^ (0x87 & -carry));
    };
    aes.encrypt(last, last);
    twice();
    const bool whole = len && len % kAesBlock == 0;
    const size_t rest = whole ? kAesBlock : len % kAesBlock;
    if (!whole) {
        twice();
        last[rest] ^= 0x80;
    }
    CbcMac mac(aes);
    mac.update(msg, len - rest);
    for (size_t i = 0; i < rest; ++i) last[i] ^= msg[len - rest + i];
    mac.update(last, sizeof(last));
    __builtin_memcpy(tag, mac.value(), kAesBlock);
    wipe(last, sizeof(last));
}

// CCM with a nonce of `N` bytes, which leaves 15 - N for the message length, and a tag of `T` bytes.
template <size_t N, size_t T> class AesCcm {
    static_assert(N >= 7 && N <= 13 && T >= 4 && T <= 16 && T % 2 == 0);

public:
    explicit AesCcm(const uint8_t key[16], bool hardware = aes::cpu().encrypt) : aes_(key, hardware) {}

    // `dst` may be `src`. False when a length does not fit.
    bool seal(uint8_t* dst, uint8_t tag[T], const uint8_t nonce[N], const uint8_t* aad, size_t aad_len, const uint8_t* src, size_t n) const {
        if (!fits(aad_len, n)) return false;
        authenticate(tag, nonce, aad, aad_len, src, n);
        crypt(dst, nonce, src, n);
        return true;
    }

    // `dst` may be `src`. False, and `dst` erased, when the tag is wrong.
    bool open(uint8_t* dst, const uint8_t tag[T], const uint8_t nonce[N], const uint8_t* aad, size_t aad_len, const uint8_t* src, size_t n) const {
        if (!fits(aad_len, n)) return false;
        uint8_t want[T];
        crypt(dst, nonce, src, n);
        authenticate(want, nonce, aad, aad_len, dst, n);
        const bool ok = equal(want, tag, T);
        wipe(want, sizeof(want));
        if (!ok) wipe(dst, n);
        return ok;
    }

private:
    static constexpr size_t kLen = 15 - N;

    static bool fits(size_t aad_len, uint64_t n) { return aad_len < 0xFF00 && (kLen >= 8 || !(n >> (8 * (kLen % 8)))); }

    static void block(uint8_t b[kAesBlock], uint8_t flags, const uint8_t nonce[N], uint64_t v) {
        b[0] = static_cast<uint8_t>(flags | (kLen - 1));
        __builtin_memcpy(b + 1, nonce, N);
        for (size_t i = 15; i > N; --i, v >>= 8) b[i] = static_cast<uint8_t>(v);
    }

    void authenticate(uint8_t tag[T], const uint8_t nonce[N], const uint8_t* aad, size_t aad_len, const uint8_t* msg, size_t n) const {
        uint8_t b[kAesBlock], len[2];
        block(b, static_cast<uint8_t>((aad_len ? 0x40 : 0) | (T - 2) / 2 << 3), nonce, n);
        CbcMac mac(aes_);
        mac.update(b, sizeof(b));
        if (aad_len) {
            abi::wr_be16(len, static_cast<uint16_t>(aad_len));
            mac.update(len, sizeof(len));
            mac.update(aad, aad_len);
            mac.pad();
        }
        mac.update(msg, n);
        mac.pad();
        block(b, 0, nonce, 0);
        aes_.encrypt(b, b);
        for (size_t i = 0; i < T; ++i) tag[i] = mac.value()[i] ^ b[i];
        wipe(b, sizeof(b));
    }

    void crypt(uint8_t* dst, const uint8_t nonce[N], const uint8_t* src, size_t n) const {
        uint8_t counter[kAesBlock], b[kAesBlock];
        block(counter, 0, nonce, 1);
        while (n) {
            aes_.encrypt(counter, b);
            for (size_t i = 15; i > N && !++counter[i]; --i) {}
            const size_t part = n < kAesBlock ? n : kAesBlock;
            if (part == kAesBlock) xor_block(dst, src, b);
            else for (size_t i = 0; i < part; ++i) dst[i] = src[i] ^ b[i];
            dst += part, src += part, n -= part;
        }
        wipe(b, sizeof(b));
    }

    Aes128 aes_;
};

// `n` counts the 8-byte halves of the plain key, at least two; the wrapped key has one more.
inline bool aes_key_wrap(uint8_t* dst, const uint8_t* kek, const uint8_t* src, size_t n, size_t kek_len = 16) {
    if (n < 2) return false;
    const Aes aes(kek, kek_len);
    uint8_t b[kAesBlock];
    __builtin_memset(b, 0xA6, 8);
    __builtin_memmove(dst + 8, src, 8 * n);
    for (size_t t = 1; t <= 6 * n; ++t) {
        uint8_t* half = dst + 8 * ((t - 1) % n + 1);
        __builtin_memcpy(b + 8, half, 8);
        aes.encrypt(b, b);
        __builtin_memcpy(half, b + 8, 8);
        abi::wr_be64(b, abi::rd_be64(b) ^ t);
    }
    __builtin_memcpy(dst, b, 8);
    wipe(b, sizeof(b));
    return true;
}

// False, and `dst` erased, when the check value is wrong.
inline bool aes_key_unwrap(uint8_t* dst, const uint8_t* kek, const uint8_t* src, size_t n, size_t kek_len = 16) {
    if (n < 2) return false;
    const AesDecrypt aes(kek, kek_len);
    uint8_t b[kAesBlock], check[8];
    __builtin_memset(check, 0xA6, sizeof(check));
    __builtin_memcpy(b, src, 8);
    __builtin_memmove(dst, src + 8, 8 * n);
    for (size_t t = 6 * n; t; --t) {
        uint8_t* half = dst + 8 * ((t - 1) % n);
        abi::wr_be64(b, abi::rd_be64(b) ^ t);
        __builtin_memcpy(b + 8, half, 8);
        aes.decrypt(b, b);
        __builtin_memcpy(half, b + 8, 8);
    }
    const bool ok = equal(b, check, sizeof(check));
    wipe(b, sizeof(b));
    if (!ok) wipe(dst, 8 * n);
    return ok;
}

} // namespace crypto
