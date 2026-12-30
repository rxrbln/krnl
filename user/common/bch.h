// Binary BCH codes over GF(2^13) for steps of 512 bytes: the ECC of flash without an engine for it
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stddef.h>
#include <stdint.h>

// S. Lin, D. J. Costello, "Error Control Coding", chapter 6. A step and its ECC are the coefficients of a polynomial, the
// highest one first and the highest bit of a byte first; alpha^1 to alpha^2T are roots of it.
namespace usr::bch {

inline constexpr uint32_t kM = 13u, kPoly = 0x201Bu, kStep = 512u, kMaxT = 8u; // x^13 + x^4 + x^3 + x + 1

constexpr uint32_t twice(uint32_t a) { return a << 1 ^ ((0u - (a >> (kM - 1u))) & kPoly); }
constexpr uint32_t mul(uint32_t a, uint32_t b) {
    uint32_t r = 0;
    for (; b; b >>= 1, a = twice(a)) r ^= (0u - (b & 1u)) & a;
    return r;
}

// The exponents of the wrong bits of a word of so many bits, from its remainder modulo the generator; -1: more than t
inline int32_t locate(const uint32_t* remainder, uint32_t t, uint32_t bits, uint32_t* at) {
    uint32_t s[2u * kMaxT + 1u]{};
    for (uint32_t j = 1, root = 2; j < 2u * t; j += 2u, root = mul(root, 4u))
        for (uint32_t i = 0; i < kM * t; ++i) s[j] = mul(s[j], root) ^ (remainder[i / 32u] >> (31u - i % 32u) & 1u);
    for (uint32_t j = 2; j <= 2u * t; j += 2u) s[j] = mul(s[j / 2u], s[j / 2u]);

    // Berlekamp and Massey without divisions: H. O. Burton, IEEE Trans. Inf. Theory 17(4), 1971
    uint32_t l[kMaxT + 1u]{1u}, b[kMaxT + 1u]{1u}, gamma = 1, len = 0;
    for (uint32_t r = 0; r < 2u * t; ++r) {
        uint32_t delta = 0;
        for (uint32_t i = 0; i <= len; ++i) delta ^= mul(l[i], s[r + 1u - i]);
        const bool longer = delta && 2u * len <= r;
        if (longer && r + 1u - len > t) return -1;
        const uint32_t scale = gamma;
        uint32_t below = 0; // b moves up by one, or becomes the old l
        for (uint32_t i = 0; i <= t; ++i) {
            const uint32_t old = l[i], up = below;
            below = b[i];
            l[i] = mul(scale, old) ^ mul(delta, up);
            b[i] = longer ? old : up;
        }
        if (longer) gamma = delta, len = r + 1u - len;
    }
    if (!l[len]) return -1;

    // Chien's search: bit e is wrong if l(alpha^-e) = 0, here times alpha^(e len)
    uint32_t found = 0, term[kMaxT + 1u];
    for (uint32_t i = 0; i <= len; ++i) term[i] = l[len - i];
    for (uint32_t e = 0; e < bits && found < len; ++e) {
        uint32_t sum = term[0];
        for (uint32_t i = 1; i <= len; ++i) sum ^= term[i];
        if (!sum) at[found++] = e;
        for (uint32_t i = 1; i <= len; ++i)
            for (uint32_t k = 0; k < i; ++k) term[i] = twice(term[i]);
    }
    return found == len ? static_cast<int32_t>(len) : -1;
}

// Corrects T bits of a step and its ECC
template <uint32_t T> class Code {
    static_assert(T && T <= kMaxT);
    static constexpr uint32_t kParity = kM * T, kWords = (kParity + 31u) / 32u, kBits = kStep * 8u + kParity;
    struct Remainder { uint32_t w[kWords]; }; // the highest power first

public:
    static constexpr uint32_t kBytes = (kParity + 7u) / 8u;

    constexpr Code() {
        uint32_t g[kParity + 1u]{1u}, degree = 0; // the generator: alpha^1, alpha^3 .. and their conjugates are its roots
        for (uint32_t j = 1, first = 2; j < 2u * T; j += 2u, first = mul(first, 4u)) {
            for (uint32_t k = 0, root = first; k < kM; ++k, root = mul(root, root)) {
                for (uint32_t i = ++degree; i; --i) g[i] = g[i - 1u] ^ mul(g[i], root);
                g[0] = mul(g[0], root);
            }
        }
        Remainder gen{};
        for (uint32_t i = 0; i < kParity; ++i) gen.w[i / 32u] |= g[kParity - 1u - i] << (31u - i % 32u);
        for (uint32_t v = 0; v < 256u; ++v) {
            Remainder r{{v << 24}};
            for (uint32_t k = 0; k < 8u; ++k) {
                const uint32_t top = 0u - (r.w[0] >> 31);
                for (uint32_t i = 0; i < kWords; ++i) r.w[i] = (r.w[i] << 1 | (i + 1u < kWords ? r.w[i + 1u] >> 31 : 0u)) ^ (top & gen.w[i]);
            }
            _table[v] = r;
        }
        uint8_t ff[kStep]{};
        for (auto& v : ff) v = 0xFFu;
        encode(ff, _erased);
        for (auto& v : _erased) v ^= 0xFFu;
    }

    constexpr void encode(const uint8_t* step, uint8_t* ecc) const {
        const Remainder r = divide(step);
        for (uint32_t i = 0; i < kBytes; ++i) ecc[i] = static_cast<uint8_t>(r.w[i / 4u] >> (24u - i % 4u * 8u) ^ _erased[i]);
    }

    // Bits corrected in both, of which only the step is written; -1 if there are more than T
    int32_t correct(uint8_t* step, const uint8_t* ecc) const {
        Remainder r = divide(step);
        for (uint32_t i = 0; i < kBytes; ++i) r.w[i / 4u] ^= static_cast<uint32_t>(ecc[i] ^ _erased[i]) << (24u - i % 4u * 8u);
        r.w[kWords - 1u] &= ~0u << (kWords * 32u - kParity); // what fills up the last byte
        uint32_t any = 0, at[T];
        for (const uint32_t w : r.w) any |= w;
        const int32_t n = any ? locate(r.w, T, kBits, at) : 0;
        for (int32_t i = 0; i < n; ++i)
            if (const uint32_t bit = kBits - 1u - at[i]; bit < kStep * 8u) step[bit / 8u] ^= static_cast<uint8_t>(0x80u >> bit % 8u);
        return n;
    }

private:
    constexpr Remainder divide(const uint8_t* step) const {
        Remainder r{};
        for (uint32_t k = 0; k < kStep; ++k) {
            const Remainder& t = _table[r.w[0] >> 24 ^ step[k]];
            for (uint32_t i = 0; i < kWords; ++i) r.w[i] = (r.w[i] << 8 | (i + 1u < kWords ? r.w[i + 1u] >> 24 : 0u)) ^ t.w[i];
        }
        return r;
    }

    Remainder _table[256]{};
    uint8_t   _erased[kBytes]{}; // on top of the ECC: an erased step is a word of the code
};

template <uint32_t T> inline constexpr Code<T> kCode{};

} // namespace usr::bch
