// SHA-512 password hashes as in /etc/shadow: $6$[rounds=N$]salt$hash
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "sha512.h"
#include "wipe.h"

namespace crypto {

class Sha512Crypt {
public:
    static constexpr size_t kSaltMax = 16, kHashLen = 86;
    static constexpr char kDigits[] = "./0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz";

    // The hash in base64, without NUL
    static void hash(char (&out)[kHashLen], const char* key, size_t key_len, const char* salt, size_t salt_len, uint32_t rounds) {
        uint8_t a[64], b[64], p[64], s[64];
        Sha512 h;
        h.update(key, key_len), h.update(salt, salt_len), h.update(key, key_len);
        h.final(b);

        h = {};
        h.update(key, key_len), h.update(salt, salt_len);
        repeat(h, b, key_len);
        for (size_t n = key_len; n; n >>= 1) {
            if (n & 1) h.update(b, sizeof(b));
            else h.update(key, key_len);
        }
        h.final(a);

        h = {};
        for (size_t i = 0; i < key_len; ++i) h.update(key, key_len);
        h.final(p);
        h = {};
        for (size_t i = 0; i < 16u + a[0]; ++i) h.update(salt, salt_len);
        h.final(s);

        for (uint32_t i = 0; i < rounds; ++i) {
            h = {};
            if (i & 1) repeat(h, p, key_len);
            else h.update(a, sizeof(a));
            if (i % 3) repeat(h, s, salt_len);
            if (i % 7) repeat(h, p, key_len);
            if (i & 1) h.update(a, sizeof(a));
            else repeat(h, p, key_len);
            h.final(a);
        }

        char* to = out;
        auto put = [&](uint32_t v, unsigned digits) { for (; digits; --digits, v >>= 6) *to++ = kDigits[v & 63]; };
        for (unsigned i = 0, x = 0, y = 21, z = 42; i < 21; ++i, x = (x + 22) % 63, y = (y + 22) % 63, z = (z + 22) % 63)
            put(static_cast<uint32_t>(a[x]) << 16 | static_cast<uint32_t>(a[y]) << 8 | a[z], 4);
        put(a[63], 2);
        wipe(&h, sizeof(h));
        wipe(a, sizeof(a)), wipe(b, sizeof(b)), wipe(p, sizeof(p)), wipe(s, sizeof(s));
    }

    // Whether the password has the hash of a line in /etc/shadow
    static bool verify(const char* key, size_t key_len, const char* text) {
        if (text[0] != '$' || text[1] != '6' || text[2] != '$') return false;
        const char* salt = text + 3;
        uint32_t rounds = 5000;
        static constexpr char kRounds[] = "rounds=";
        size_t i = 0;
        while (i < 7 && salt[i] == kRounds[i]) ++i;
        if (i == 7) {
            uint32_t n = 0;
            for (salt += 7; *salt >= '0' && *salt <= '9'; ++salt) n = n < 100000000u ? n * 10 + static_cast<uint32_t>(*salt - '0') : n;
            if (*salt++ != '$') return false;
            rounds = n < 1000u ? 1000u : n;
        }
        size_t salt_len = 0;
        while (salt[salt_len] && salt[salt_len] != '$') ++salt_len;
        const char* const want = salt + salt_len + 1;
        if (!salt[salt_len]) return false;
        size_t len = 0;
        while (want[len]) ++len;
        char got[kHashLen];
        if (len != sizeof(got)) return false;
        hash(got, key, key_len, salt, salt_len < kSaltMax ? salt_len : kSaltMax, rounds);
        const bool ok = equal(got, want, sizeof(got));
        wipe(got, sizeof(got));
        return ok;
    }

private:
    static void repeat(Sha512& h, const uint8_t (&digest)[64], size_t len) {
        for (; len > 64; len -= 64) h.update(digest, 64);
        h.update(digest, len);
    }
};

} // namespace crypto
