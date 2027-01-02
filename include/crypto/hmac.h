// HMAC (RFC 2104), HKDF (RFC 5869) and PBKDF2 (RFC 8018) over any of the hashes
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "abi/endian.h"
#include "wipe.h"

namespace crypto {

template <class H> class Hmac {
public:
    static constexpr size_t kHash = H::kHash;

    Hmac(const void* key, size_t len) {
        uint8_t pad[H::kBlock]{};
        if (len > sizeof(pad)) H().update(key, len).final(pad);
        else if (len) __builtin_memcpy(pad, key, len);
        for (uint8_t& x : pad) x ^= 0x36;
        inner_.update(pad, sizeof(pad));
        for (uint8_t& x : pad) x ^= 0x36 ^ 0x5C;
        outer_.update(pad, sizeof(pad));
        wipe(pad, sizeof(pad));
    }

    ~Hmac() {
        wipe(&inner_, sizeof(inner_));
        wipe(&outer_, sizeof(outer_));
    }

    Hmac& update(const void* data, size_t len) {
        inner_.update(data, len);
        return *this;
    }

    void final(uint8_t out[kHash]) {
        uint8_t h[kHash];
        inner_.final(h);
        outer_.update(h, sizeof(h)).final(out);
        wipe(h, sizeof(h));
    }

private:
    H inner_, outer_;
};

template <class H> void hmac(uint8_t out[H::kHash], const void* key, size_t key_len, const void* data, size_t len) {
    Hmac<H>(key, key_len).update(data, len).final(out);
}

// An empty salt is one of zeros.
template <class H> void hkdf_extract(uint8_t prk[H::kHash], const void* salt, size_t salt_len, const void* key, size_t key_len) {
    hmac<H>(prk, salt, salt_len, key, key_len);
}

// False when more than 255 hashes are wanted.
template <class H> bool hkdf_expand(uint8_t* out, size_t out_len, const uint8_t prk[H::kHash], const void* info, size_t info_len) {
    if (out_len > 255 * H::kHash) return false;
    const Hmac<H> keyed(prk, H::kHash);
    uint8_t t[H::kHash];
    for (uint8_t n = 1; out_len; ++n) {
        Hmac<H> mac(keyed);
        if (n > 1) mac.update(t, sizeof(t));
        mac.update(info, info_len).update(&n, 1).final(t);
        const size_t part = out_len < sizeof(t) ? out_len : sizeof(t);
        __builtin_memcpy(out, t, part);
        out += part, out_len -= part;
    }
    wipe(t, sizeof(t));
    return true;
}

template <class H> void pbkdf2(uint8_t* out, size_t out_len, const void* pass, size_t pass_len, const void* salt, size_t salt_len, uint32_t rounds) {
    const Hmac<H> keyed(pass, pass_len); // copied for each use, so that the key is hashed only once
    uint8_t u[H::kHash], t[H::kHash], index[4];
    for (uint32_t n = 1; out_len; ++n) {
        abi::wr_be32(index, n);
        Hmac<H>(keyed).update(salt, salt_len).update(index, sizeof(index)).final(u);
        __builtin_memcpy(t, u, sizeof(t));
        for (uint32_t r = 1; r < rounds; ++r) {
            Hmac<H>(keyed).update(u, sizeof(u)).final(u);
            for (size_t i = 0; i < sizeof(t); ++i) t[i] ^= u[i];
        }
        const size_t part = out_len < sizeof(t) ? out_len : sizeof(t);
        __builtin_memcpy(out, t, part);
        out += part, out_len -= part;
    }
    wipe(u, sizeof(u));
    wipe(t, sizeof(t));
}

} // namespace crypto
