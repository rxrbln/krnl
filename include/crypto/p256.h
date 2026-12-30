// NIST P-256 (secp256r1) ECDH key agreement (FIPS 186-4 / SEC 1), freestanding without 128-bit arithmetic
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "abi/endian.h"
#include "wipe.h"

#include <stddef.h>
#include <stdint.h>

namespace crypto {

constexpr size_t kP256Priv = 32;
constexpr size_t kP256Pub  = 65; // uncompressed 0x04 || X(32) || Y(32)
constexpr size_t kP256Shared = 32;

namespace p256_detail {

// Prime p = 2^256 - 2^224 + 2^192 + 2^96 - 1 (8 x 32-bit little-endian limbs)
static constexpr uint32_t kP[8] = {
    0xFFFFFFFFu, 0xFFFFFFFFu, 0xFFFFFFFFu, 0x00000000u,
    0x00000000u, 0x00000000u, 0x00000001u, 0xFFFFFFFFu,
};
// Curve order n
static constexpr uint32_t kN[8] = {
    0xFC632551u, 0xF3B9CAC2u, 0xA7179E84u, 0xBCE6FAADu,
    0xFFFFFFFFu, 0xFFFFFFFFu, 0x00000000u, 0xFFFFFFFFu,
};
// Curve constant b (y^2 = x^3 - 3x + b)
static constexpr uint32_t kB[8] = {
    0x27D2604Bu, 0x3BCE3C3Eu, 0xCC53B0F6u, 0x651D06B0u,
    0x769886BCu, 0xB3EBBD55u, 0xAA3A93E7u, 0x5AC635D8u,
};
// Generator G = (Gx, Gy)
static constexpr uint32_t kGx[8] = {
    0xD898C296u, 0xF4A13945u, 0x2DEB33A0u, 0x77037D81u,
    0x63A440F2u, 0xF8BCE6E5u, 0xE12C4247u, 0x6B17D1F2u,
};
static constexpr uint32_t kGy[8] = {
    0x37BF51F5u, 0xCBB64068u, 0x6B315ECEu, 0x2BCE3357u,
    0x7C0F9E16u, 0x8EE7EB4Au, 0xFE1A7F9Bu, 0x4FE342E2u,
};

struct Fe {
    uint32_t v[8]{};
};

inline bool fe_is_zero(const Fe& a) {
    uint32_t d = 0;
    for (int i = 0; i < 8; ++i) d |= a.v[i];
    return d == 0;
}

inline int fe_cmp(const uint32_t a[8], const uint32_t b[8]) {
    for (int i = 7; i >= 0; --i) {
        if (a[i] < b[i]) return -1;
        if (a[i] > b[i]) return 1;
    }
    return 0;
}

inline void fe_from_be(Fe& out, const uint8_t b[32]) {
    for (int i = 0; i < 8; ++i) out.v[7 - i] = abi::rd_be32(b + i * 4);
}

inline void fe_to_be(uint8_t out[32], const Fe& a) {
    for (int i = 0; i < 8; ++i) abi::wr_be32(out + i * 4, a.v[7 - i]);
}

inline uint32_t u256_add(uint32_t r[8], const uint32_t a[8], const uint32_t b[8]) {
    uint64_t c = 0;
    for (int i = 0; i < 8; ++i) {
        c += static_cast<uint64_t>(a[i]) + b[i];
        r[i] = static_cast<uint32_t>(c);
        c >>= 32;
    }
    return static_cast<uint32_t>(c);
}

inline uint32_t u256_sub(uint32_t r[8], const uint32_t a[8], const uint32_t b[8]) {
    int64_t c = 0;
    for (int i = 0; i < 8; ++i) {
        c += static_cast<int64_t>(a[i]) - static_cast<int64_t>(b[i]);
        r[i] = static_cast<uint32_t>(c);
        c >>= 32;
    }
    return static_cast<uint32_t>(c != 0 ? 1u : 0u);
}

inline void fe_cselect(Fe& r, const Fe& a, const Fe& b, uint32_t take_b) {
    const uint32_t m = 0u - (take_b & 1u);
    for (int i = 0; i < 8; ++i) r.v[i] = (a.v[i] & ~m) | (b.v[i] & m);
}

inline Fe fe_add(const Fe& a, const Fe& b) {
    Fe s{}, t{};
    const uint32_t c = u256_add(s.v, a.v, b.v);
    const uint32_t borrow = u256_sub(t.v, s.v, kP);
    fe_cselect(s, s, t, c | (borrow ^ 1u));
    return s;
}

inline Fe fe_sub(const Fe& a, const Fe& b) {
    Fe d{}, t{};
    const uint32_t borrow = u256_sub(d.v, a.v, b.v);
    (void)u256_add(t.v, d.v, kP);
    fe_cselect(d, d, t, borrow);
    return d;
}

// Fast NIST P-256 Solinas reduction of a 512-bit product c[0..15] modulo p.
inline Fe fe_reduce(const uint32_t c[16]) {
    // FIPS 186-4 D.2.3:
    // T  = (c7, c6, c5, c4, c3, c2, c1, c0)
    // S1 = (c15, c14, c13, c12, c11, 0, 0, 0)
    // S2 = (0, c15, c14, c13, c12, 0, 0, 0)
    // S3 = (c15, c14, 0, 0, 0, c10, c9, c8)
    // S4 = (c8, c13, c15, c14, c13, c11, c10, c9)
    // D1 = (c10, c8, 0, 0, 0, c13, c12, c11)
    // D2 = (c11, c9, 0, 0, c15, c14, c13, c12)
    // D3 = (c12, 0, c10, c9, c8, c15, c14, c13)
    // D4 = (c13, 0, c11, c10, c9, 0, c15, c14)
    // result = T + 2*S1 + 2*S2 + S3 + S4 - D1 - D2 - D3 - D4 (mod p)
    int64_t acc[8];
    const int64_t c8 = c[8], c9 = c[9], c10 = c[10], c11 = c[11];
    const int64_t c12 = c[12], c13 = c[13], c14 = c[14], c15 = c[15];

    acc[0] = static_cast<int64_t>(c[0]) + c8 + c9 - c11 - c12 - c13 - c14;
    acc[1] = static_cast<int64_t>(c[1]) + c9 + c10 - c12 - c13 - c14 - c15;
    acc[2] = static_cast<int64_t>(c[2]) + c10 + c11 - c13 - c14 - c15;
    acc[3] = static_cast<int64_t>(c[3]) + 2 * c11 + 2 * c12 + c13 - c15 - c8 - c9;
    acc[4] = static_cast<int64_t>(c[4]) + 2 * c12 + 2 * c13 + c14 - c9 - c10;
    acc[5] = static_cast<int64_t>(c[5]) + 2 * c13 + 2 * c14 + c15 - c10 - c11;
    acc[6] = static_cast<int64_t>(c[6]) + 2 * c14 + 2 * c15 + c14 + c13 - c8 - c9;
    acc[7] = static_cast<int64_t>(c[7]) + 2 * c15 + c15 + c8 - c10 - c11 - c12 - c13;

    // Carry propagation across signed 64-bit accumulators.
    int64_t carry = 0;
    for (int i = 0; i < 8; ++i) {
        acc[i] += carry;
        carry = acc[i] >> 32;
        acc[i] &= 0xFFFFFFFFLL;
    }
    // Fold top signed carry using 2^256 == 2^224 - 2^192 - 2^96 + 1 (mod p).
    // Repeat twice so |carry| becomes 0 or 1.
    for (int pass = 0; pass < 2; ++pass) {
        const int64_t k = carry;
        carry = 0;
        acc[0] += k;
        acc[3] -= k;
        acc[6] -= k;
        acc[7] += k;
        for (int i = 0; i < 8; ++i) {
            acc[i] += carry;
            carry = acc[i] >> 32;
            acc[i] &= 0xFFFFFFFFLL;
        }
    }

    Fe r{};
    for (int i = 0; i < 8; ++i) r.v[i] = static_cast<uint32_t>(acc[i]);
    // Final normalization: carry is in {-1, 0, 1}.
    Fe tmp{};
    if (carry < 0) {
        (void)u256_add(r.v, r.v, kP);
    } else if (carry > 0) {
        (void)u256_sub(r.v, r.v, kP);
    }
    const uint32_t borrow = u256_sub(tmp.v, r.v, kP);
    fe_cselect(r, r, tmp, borrow ^ 1u);
    return r;
}

inline Fe fe_mul(const Fe& a, const Fe& b) {
    uint32_t c[16]{};
    for (int i = 0; i < 8; ++i) {
        uint64_t carry = 0;
        for (int j = 0; j < 8; ++j) {
            carry += static_cast<uint64_t>(a.v[i]) * b.v[j] + c[i + j];
            c[i + j] = static_cast<uint32_t>(carry);
            carry >>= 32;
        }
        c[i + 8] = static_cast<uint32_t>(carry);
    }
    return fe_reduce(c);
}

inline Fe fe_sqr(const Fe& a) { return fe_mul(a, a); }

// Modular inverse a^(p-2) mod p via binary square-and-multiply.
inline Fe fe_inv(const Fe& a) {
    // p - 2 = FFFFFFFF 00000001 00000000 00000000 00000000 FFFFFFFF FFFFFFFF FFFFFFFD
    static constexpr uint32_t kPm2[8] = {
        0xFFFFFFFDu, 0xFFFFFFFFu, 0xFFFFFFFFu, 0x00000000u,
        0x00000000u, 0x00000000u, 0x00000001u, 0xFFFFFFFFu,
    };
    Fe r{};
    r.v[0] = 1u;
    for (int i = 255; i >= 0; --i) {
        r = fe_sqr(r);
        if ((kPm2[i >> 5] >> (i & 31)) & 1u) r = fe_mul(r, a);
    }
    return r;
}

// Jacobian coordinates (X, Y, Z) representing affine (X/Z^2, Y/Z^3); Z=0 is point at infinity.
struct Jac {
    Fe x{}, y{}, z{};
};

inline Jac jac_double(const Jac& p) {
    if (fe_is_zero(p.z) || fe_is_zero(p.y)) return Jac{};
    // Since a = -3 mod p: M = 3*(X - Z^2)*(X + Z^2)
    const Fe z2 = fe_sqr(p.z);
    const Fe s1 = fe_sub(p.x, z2);
    const Fe s2 = fe_add(p.x, z2);
    const Fe d = fe_mul(s1, s2);
    const Fe m = fe_add(fe_add(d, d), d);
    const Fe y2 = fe_sqr(p.y);
    const Fe xy2 = fe_mul(p.x, y2);
    const Fe s = fe_add(fe_add(xy2, xy2), fe_add(xy2, xy2)); // 4*X*Y^2
    const Fe x3 = fe_sub(fe_sqr(m), fe_add(s, s));
    const Fe y4 = fe_sqr(y2);
    const Fe y4_2 = fe_add(y4, y4);
    const Fe y4_4 = fe_add(y4_2, y4_2);
    const Fe y4_8 = fe_add(y4_4, y4_4);
    const Fe y3 = fe_sub(fe_mul(m, fe_sub(s, x3)), y4_8);
    const Fe yz = fe_mul(p.y, p.z);
    const Fe z3 = fe_add(yz, yz);
    return Jac{x3, y3, z3};
}

inline Jac jac_add(const Jac& p, const Jac& q) {
    if (fe_is_zero(p.z)) return q;
    if (fe_is_zero(q.z)) return p;
    const Fe z1z1 = fe_sqr(p.z);
    const Fe z2z2 = fe_sqr(q.z);
    const Fe u1 = fe_mul(p.x, z2z2);
    const Fe u2 = fe_mul(q.x, z1z1);
    const Fe s1 = fe_mul(p.y, fe_mul(q.z, z2z2));
    const Fe s2 = fe_mul(q.y, fe_mul(p.z, z1z1));
    const Fe h = fe_sub(u2, u1);
    const Fe r = fe_sub(s2, s1);
    if (fe_is_zero(h)) {
        if (fe_is_zero(r)) return jac_double(p);
        return Jac{};
    }
    const Fe hh = fe_sqr(h);
    const Fe hhh = fe_mul(h, hh);
    const Fe v = fe_mul(u1, hh);
    const Fe x3 = fe_sub(fe_sub(fe_sqr(r), hhh), fe_add(v, v));
    const Fe y3 = fe_sub(fe_mul(r, fe_sub(v, x3)), fe_mul(s1, hhh));
    const Fe z3 = fe_mul(fe_mul(p.z, q.z), h);
    return Jac{x3, y3, z3};
}

inline void jac_cselect(Jac& dst, const Jac& a, const Jac& b, uint32_t take_b) {
    fe_cselect(dst.x, a.x, b.x, take_b);
    fe_cselect(dst.y, a.y, b.y, take_b);
    fe_cselect(dst.z, a.z, b.z, take_b);
}

inline Jac jac_mul(const Jac& base, const uint32_t k[8]) {
    Jac acc{};
    for (int i = 255; i >= 0; --i) {
        acc = jac_double(acc);
        const Jac sum = jac_add(acc, base);
        jac_cselect(acc, acc, sum, (k[i >> 5] >> (i & 31)) & 1u);
    }
    return acc;
}

inline bool on_curve(const Fe& x, const Fe& y) {
    if (fe_cmp(x.v, kP) >= 0 || fe_cmp(y.v, kP) >= 0) return false;
    const Fe y2 = fe_sqr(y);
    const Fe x2 = fe_sqr(x);
    const Fe x3 = fe_mul(x2, x);
    const Fe three_x = fe_add(fe_add(x, x), x);
    Fe b{};
    for (int i = 0; i < 8; ++i) b.v[i] = kB[i];
    const Fe rhs = fe_add(fe_sub(x3, three_x), b);
    return fe_cmp(y2.v, rhs.v) == 0;
}

inline bool load_scalar(uint32_t k[8], const uint8_t priv[32]) {
    for (int i = 0; i < 8; ++i) k[7 - i] = abi::rd_be32(priv + i * 4);
    // Reduce modulo n if >= n; reject 0.
    uint32_t tmp[8]{};
    while (fe_cmp(k, kN) >= 0) {
        (void)u256_sub(tmp, k, kN);
        __builtin_memcpy(k, tmp, sizeof(tmp));
    }
    uint32_t nz = 0;
    for (int i = 0; i < 8; ++i) nz |= k[i];
    return nz != 0;
}

} // namespace p256_detail

// Compute uncompressed P-256 public key (0x04 || X || Y) from 32-byte big-endian private scalar.
inline bool p256_public(uint8_t pub[kP256Pub], const uint8_t priv[kP256Priv]) {
    using namespace p256_detail;
    uint32_t k[8]{};
    if (!load_scalar(k, priv)) return false;
    Jac g{};
    for (int i = 0; i < 8; ++i) {
        g.x.v[i] = kGx[i];
        g.y.v[i] = kGy[i];
    }
    g.z.v[0] = 1u;
    const Jac r = jac_mul(g, k);
    wipe(k, sizeof(k));
    if (fe_is_zero(r.z)) return false;
    const Fe zi = fe_inv(r.z);
    const Fe zi2 = fe_sqr(zi);
    const Fe zi3 = fe_mul(zi2, zi);
    const Fe ax = fe_mul(r.x, zi2);
    const Fe ay = fe_mul(r.y, zi3);
    pub[0] = 0x04u;
    fe_to_be(pub + 1, ax);
    fe_to_be(pub + 33, ay);
    return true;
}

// Compute 32-byte X-coordinate ECDH shared secret with uncompressed peer public key (0x04 || X || Y).
inline bool p256_shared(uint8_t out[kP256Shared], const uint8_t priv[kP256Priv], const uint8_t peer_pub[kP256Pub]) {
    using namespace p256_detail;
    if (peer_pub[0] != 0x04u) return false;
    uint32_t k[8]{};
    if (!load_scalar(k, priv)) return false;
    Jac p{};
    fe_from_be(p.x, peer_pub + 1);
    fe_from_be(p.y, peer_pub + 33);
    p.z.v[0] = 1u;
    if (!on_curve(p.x, p.y)) {
        wipe(k, sizeof(k));
        return false;
    }
    const Jac r = jac_mul(p, k);
    wipe(k, sizeof(k));
    if (fe_is_zero(r.z)) return false;
    const Fe zi = fe_inv(r.z);
    const Fe zi2 = fe_sqr(zi);
    const Fe ax = fe_mul(r.x, zi2);
    fe_to_be(out, ax);
    return true;
}

} // namespace crypto
