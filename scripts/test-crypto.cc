// Host unit test for the shared hashes, HMAC, Argon2, AES modes and RC4 in include/crypto (RFC, FIPS and IEEE vectors)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
//
// Build & run:
//   mkdir -p objs && g++ -std=c++20 -O2 -Wall -Wextra -Werror -Iinclude scripts/test-crypto.cc -o objs/test-crypto && objs/test-crypto
// With -DOPENSSL ... -lcrypto also random inputs against OpenSSL 3.2 or later, and "test-crypto bench".

#include <stdio.h>
#include <string.h>

#include "crypto/aes_modes.h"
#include "crypto/argon2.h"
#include "crypto/gcm.h"
#include "crypto/hmac.h"
#include "crypto/md4.h"
#include "crypto/md5.h"
#include "crypto/rc4.h"
#include "crypto/sha1.h"
#include "crypto/sha256.h"
#include "crypto/sha512.h"
#include "crypto/xts.h"

namespace {

int g_failed = 0, g_passed = 0;

#define CHECK(cond) \
    do { \
        if (cond) ++g_passed; \
        else ++g_failed, printf("FAIL line %d: %s\n", __LINE__, #cond); \
    } while (0)

struct Hex { // bytes of a hexadecimal string
    uint8_t b[128]{};
    size_t n = 0;
    Hex(const char* s) {
        auto digit = [](char c) { return c <= '9' ? c - '0' : (c | 32) - 'a' + 10; };
        for (; *s; s += 2) b[n++] = static_cast<uint8_t>(digit(s[0]) << 4 | digit(s[1]));
    }
    bool is(const void* p) const { return !memcmp(p, b, n); }
};

constexpr char kDigits[] = "12345678901234567890123456789012345678901234567890123456789012345678901234567890";
constexpr char kFourBlocks[] = "abcdefghbcdefghicdefghijdefghijkefghijklfghijklmghijklmnhijklmnoijklmnopjklmnopqklmnopqrlmnopqrsmnopqrstnopqrstu";
constexpr char kTwoBlocks[] = "abcdbcdecdefdefgefghfghighijhijkijkljklmklmnlmnomnopnopq";

template <class H> bool hashes(const char* text, const char* want) {
    uint8_t out[H::kHash];
    H().update(text, strlen(text)).final(out);
    return Hex(want).is(out);
}

// Every length, and every place to split it, gives the same hash.
template <class H> bool splits() {
    uint8_t data[300], whole[H::kHash], part[H::kHash];
    for (size_t i = 0; i < sizeof(data); ++i) data[i] = static_cast<uint8_t>(i * 7);
    for (size_t n = 0; n <= sizeof(data); ++n) {
        H().update(data, n).final(whole);
        for (size_t at = 0; at <= n; ++at) {
            H().update(data, at).update(data + at, n - at).final(part);
            if (memcmp(whole, part, sizeof(whole))) return false;
        }
    }
    return true;
}

void test_hashes() {
    using namespace crypto;
    CHECK(hashes<Md4>("", "31d6cfe0d16ae931b73c59d7e0c089c0")); // RFC 1320 A.5
    CHECK(hashes<Md4>("abc", "a448017aaf21d8525fc10ae87aa6729d"));
    CHECK(hashes<Md4>(kDigits, "e33b4ddc9c38f2199c3e7b164fcc0536"));
    CHECK(hashes<Md5>("", "d41d8cd98f00b204e9800998ecf8427e")); // RFC 1321 A.5
    CHECK(hashes<Md5>("abc", "900150983cd24fb0d6963f7d28e17f72"));
    CHECK(hashes<Md5>(kDigits, "57edf4a22be3c955ac49da2e2107b67a"));
    CHECK(hashes<Sha1>("abc", "a9993e364706816aba3e25717850c26c9cd0d89d")); // FIPS 180
    CHECK(hashes<Sha1>(kTwoBlocks, "84983e441c3bd26ebaae4aa1f95129e5e54670f1"));
    CHECK(hashes<Sha256>("abc", "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad"));
    CHECK(hashes<Sha256>(kTwoBlocks, "248d6a61d20638b8e5c026930c3e6039a33ce45964ff2167f6ecedd419db06c1"));
    CHECK(hashes<Sha512>("abc", "ddaf35a193617abacc417349ae20413112e6fa4e89a97ea20a9eeee64b55d39a"
                                "2192992a274fc1a836ba3c23a3feebbd454d4423643ce80e2a9ac94fa54ca49f"));
    CHECK(hashes<Sha512>(kFourBlocks, "8e959b75dae313da8cf4f72814fc143f8f7779c6eb9f7fa17299aeadb6889018"
                                      "501d289e4900f7e4331b99dec4b5433ac7d329eeb6dd26545e96e55b874be909"));
    CHECK(hashes<Blake2b>("abc", "ba80a53f981c4d0d6a2797b69f12f6e94c212f14685ac4b74b12bb6fdbffa2d1" // RFC 7693 A
                                 "7d87c5392aab792dc252d5de4533cc9518d38aa8dbf1925ab92386edd4009923"));
    CHECK(hashes<Blake2s>("abc", "508c5e8c327c14e2e1a72ba34eeb452f37458b209ed63a294d999b4c86675982")); // RFC 7693 B
    CHECK(splits<Md4>());
    CHECK(splits<Md5>());
    CHECK(splits<Sha1>());
    CHECK(splits<Sha256>());
    CHECK(splits<Sha512>());
    CHECK(splits<Blake2b>());
    CHECK(splits<Blake2s>());
}

// RFC 7693 E: a hash over the hashes of many lengths, plain and keyed
template <class H> bool blake2_grand(const size_t (&hashes)[4], const size_t (&inputs)[6], const char* want) {
    auto sequence = [](uint8_t* out, size_t len, uint32_t seed) {
        uint32_t a = 0xDEAD4BAD * seed, b = 1;
        for (size_t i = 0; i < len; ++i) {
            const uint32_t t = a + b;
            a = b, b = t;
            out[i] = static_cast<uint8_t>(t >> 24);
        }
    };
    uint8_t in[1024], md[64], key[64];
    H all(32);
    for (size_t out : hashes) {
        for (size_t n : inputs) {
            sequence(in, n, static_cast<uint32_t>(n));
            H(out).update(in, n).final(md);
            all.update(md, out);
            sequence(key, out, static_cast<uint32_t>(out));
            H(out, key, out).update(in, n).final(md);
            all.update(md, out);
        }
    }
    all.final(md);
    return Hex(want).is(md);
}

void test_blake2() {
    CHECK(blake2_grand<crypto::Blake2b>({20, 32, 48, 64}, {0, 3, 128, 129, 255, 1024}, "c23a7800d98123bd10f506c61e29da5603d763b8bbad2e737f5e765a7bccd475"));
    CHECK(blake2_grand<crypto::Blake2s>({16, 20, 28, 32}, {0, 3, 64, 65, 255, 1024}, "6a411f08ce25adcdfb02aba641451cec53c598b24f4fc787fbdc88797f4c1dfe"));
}

void test_argon2() { // RFC 9106 5.2 and 5.3
    alignas(8) static uint8_t work[32 << 10];
    uint8_t pass[32], salt[16], secret[8], data[12], out[32];
    memset(pass, 1, sizeof(pass)), memset(salt, 2, sizeof(salt)), memset(secret, 3, sizeof(secret)), memset(data, 4, sizeof(data));
    crypto::Argon2 a{crypto::Argon2::kI, 3, 32, 4, secret, sizeof(secret), data, sizeof(data)};
    CHECK(a.valid() && a.memory_bytes() == sizeof(work));
    a.derive(out, sizeof(out), pass, sizeof(pass), salt, sizeof(salt), work);
    CHECK(Hex("c814d9d1dc7f37aa13f0d77f2494bda1c8de6b016dd388d29952a4c4672b6ce8").is(out));
    a.type = crypto::Argon2::kId;
    a.derive(out, sizeof(out), pass, sizeof(pass), salt, sizeof(salt), work);
    CHECK(Hex("0d640df58d78766c08c037a34a8b53c9d01ef0452d75b65eb52520e96b01e659").is(out));
    CHECK(!work[0] && !memcmp(work, work + 1, sizeof(work) - 1));
}

void test_hmac() {
    using namespace crypto;
    constexpr char kText[] = "what do ya want for nothing?", kLong[] = "Test Using Larger Than Block-Size Key - Hash Key First";
    uint8_t out[32], key[80];
    memset(key, 0xAA, sizeof(key));
    hmac<Md5>(out, "Jefe", 4, kText, 28); // RFC 2202
    CHECK(Hex("750c783e6ab0b503eaa86e310a5db738").is(out));
    hmac<Md5>(out, key, sizeof(key), kLong, sizeof(kLong) - 1);
    CHECK(Hex("6b1ab7fe4bd7bf8f0b62e6ce61b9d0cd").is(out));
    hmac<Sha1>(out, "Jefe", 4, kText, 28);
    CHECK(Hex("effcdf6ae5eb2fa2d27416d5f184df9c259a7c79").is(out));
    hmac<Sha1>(out, key, sizeof(key), kLong, sizeof(kLong) - 1);
    CHECK(Hex("aa4ae5e15272d00e95705637ce8a3b55ed402112").is(out));
    hmac<Sha256>(out, "Jefe", 4, kText, 28); // RFC 4231
    CHECK(Hex("5bdcc146bf60754e6a042426089575c75a003f089d2739839dec58b964ec3843").is(out));
    // IEEE 802.11i H.4: the key of a WPA passphrase
    pbkdf2<Sha1>(out, 32, "password", 8, "IEEE", 4, 4096);
    CHECK(Hex("f42c6fc52df0ebef9ebb4b90b38a5f902e83fe1b135a70e23aed762e9710a12e").is(out));
}

void test_aes(bool hardware) {
    using namespace crypto;
    const Hex key("2b7e151628aed2a6abf7158809cf4f3c"), plain("3243f6a8885a308d313198a2e0370734"); // FIPS 197 B
    const Hex coded("3925841d02dc09fbdc118597196a0b32");
    uint8_t buf[17], *b = buf + 1; // in place and not aligned
    const Aes128 aes(key.b, hardware);
    memcpy(b, plain.b, 16);
    aes.encrypt(b, b);
    CHECK(coded.is(b));
    Aes128Decrypt(key.b, hardware).decrypt(b, b);
    CHECK(plain.is(b));

    // RFC 4493 4: lengths of 0, 16, 40 and 64
    const Hex msg("6bc1bee22e409f96e93d7e117393172aae2d8a571e03ac9c9eb76fac45af8e51"
                  "30c81c46a35ce411e5fbc1191a0a52eff69f2445df4f9b17ad2b417be66c3710");
    uint8_t tag[16];
    aes_cmac(tag, aes, nullptr, 0);
    CHECK(Hex("bb1d6929e95937287fa37d129b756746").is(tag));
    aes_cmac(tag, aes, msg.b, 16);
    CHECK(Hex("070a16b46b4d4144f79bdd9dd04a287c").is(tag));
    aes_cmac(tag, aes, msg.b, 40);
    CHECK(Hex("dfa66747de9ae63030ca32611497c827").is(tag));
    aes_cmac(tag, aes, msg.b, 64);
    CHECK(Hex("51f0bebf7e3b9d92fc49741779363cfe").is(tag));

    // RFC 3610 8, packet vector 1, with the sizes of CCMP
    const Hex packet("000102030405060708090a0b0c0d0e0f101112131415161718191a1b1c1d1e");
    const Hex sealed("588c979a61c663d2f066d0c2c0f989806d5f6b61dac38417"), nonce("00000003020100a0a1a2a3a4a5");
    const AesCcm<13, 8> ccm(Hex("c0c1c2c3c4c5c6c7c8c9cacbcccdcecf").b, hardware);
    uint8_t out[31];
    CHECK(ccm.seal(out, out + 23, nonce.b, packet.b, 8, packet.b + 8, 23));
    CHECK(!memcmp(out, sealed.b, 23) && !memcmp(out + 23, Hex("17e8d12cfdf926e0").b, 8));
    CHECK(ccm.open(out, out + 23, nonce.b, packet.b, 8, out, 23) && !memcmp(out, packet.b + 8, 23));
    CHECK(ccm.seal(out, out + 23, nonce.b, packet.b, 8, packet.b + 8, 23));
    out[5] ^= 1;
    CHECK(!ccm.open(out, out + 23, nonce.b, packet.b, 8, out, 23) && Hex("0000000000000000000000").is(out));
    CHECK(!ccm.seal(out, out, nonce.b, nullptr, 0, out, 0x10000)); // longer than two bytes can tell
}

void test_xts(bool hardware) {
    const crypto::aes::Cpu cpu{hardware, hardware};
    auto vector = [&](const char* key, uint64_t number, const char* plain, const char* cipher) {
        const Hex k(key), p(plain), c(cipher);
        const crypto::AesXts xts(k.b, k.n, cpu);
        uint8_t out[128];
        xts.unit(xts.encryption(), out, p.b, p.n, number);
        CHECK(c.is(out));
        xts.unit(xts.decryption(), out, out, p.n, number);
        CHECK(p.is(out));
    };
    // IEEE 1619 B, vectors 1 to 3, and the start of 4 and 10
    const char zeros[] = "0000000000000000000000000000000000000000000000000000000000000000";
    const char fours[] = "4444444444444444444444444444444444444444444444444444444444444444";
    const char counted[] = "000102030405060708090a0b0c0d0e0f101112131415161718191a1b1c1d1e1f";
    vector(zeros, 0, zeros, "917cf69ebd68b2ec9b9fe9a3eadda692cd43d2f59598ed858c02c2652fbf922e");
    vector("1111111111111111111111111111111122222222222222222222222222222222", 0x3333333333, fours,
           "c454185e6a16936e39334038acef838bfb186fff7480adc4289382ecd6d394f0");
    vector("fffefdfcfbfaf9f8f7f6f5f4f3f2f1f022222222222222222222222222222222", 0x3333333333, fours,
           "af85336b597afc1a900b2eb21ec949d292df4c047e0b21532186a5971a227a89");
    vector("2718281828459045235360287471352631415926535897932384626433832795", 0, counted,
           "27a7479befa1d476489f308cd4cfa6e2a96e4bbe3208ff25287dd3819616e89c");
    vector("27182818284590452353602874713526624977572470936999595749669676273141592653589793238462643383279502884197169399375105820974944592",
           0xFF, counted, "1c3b3a102f770386e4836c99e370cf9bea00803f5e482357a4ae12d414a3e63b");

    // Sectors in place, of any size, are the same as one by one.
    static uint8_t data[4 * 4096], copy[sizeof(data)], one[4096];
    for (size_t i = 0; i < sizeof(data); ++i) data[i] = static_cast<uint8_t>(i * 7 + (i >> 8));
    const crypto::AesXts xts(data + 5, 64, cpu);
    for (size_t size = 512; size <= 4096; size *= 2) {
        memcpy(copy, data, sizeof(copy));
        xts.encrypt(copy, copy, sizeof(copy), size, 77);
        bool same = true;
        for (size_t at = 0; at < sizeof(data); at += size) {
            xts.unit(xts.encryption(), one, data + at, size, 77 + at / 512);
            same &= !memcmp(one, copy + at, size);
        }
        CHECK(same);
        xts.decrypt(copy, copy, sizeof(copy), size, 77);
        CHECK(!memcmp(copy, data, sizeof(copy)));
    }
}

void test_key_wrap() {
    const Hex kek("000102030405060708090a0b0c0d0e0f"), key("00112233445566778899aabbccddeeff"); // RFC 3394 4.1
    uint8_t out[24], back[16];
    CHECK(crypto::aes_key_wrap(out, kek.b, key.b, 2));
    CHECK(Hex("1fa68b0a8112b447aef34bd8fb5a7b829d3e862371d2cfe5").is(out));
    CHECK(crypto::aes_key_unwrap(back, kek.b, out, 2) && key.is(back));
    out[0] ^= 1;
    CHECK(!crypto::aes_key_unwrap(back, kek.b, out, 2));
    const Hex kek32("000102030405060708090a0b0c0d0e0f101112131415161718191a1b1c1d1e1f"), key32("00112233445566778899aabbccddeeff000102030405060708090a0b0c0d0e0f"); // 4.6
    uint8_t out32[40], back32[32];
    CHECK(crypto::aes_key_wrap(out32, kek32.b, key32.b, 4, 32));
    CHECK(Hex("28c9f404c4b810f4cbccb35cfb87f8263f5786e2d80ed326cbc7f0e71a99f43bfb988b9b7a02dd21").is(out32));
    CHECK(crypto::aes_key_unwrap(back32, kek32.b, out32, 4, 32) && key32.is(back32));
}

// SP 800-38A F.2, and the answers of Chromium's Web Crypto for the padding
void test_cbc(bool cpu) {
    const Hex key("2b7e151628aed2a6abf7158809cf4f3c"), iv("000102030405060708090a0b0c0d0e0f"), plain("6bc1bee22e409f96e93d7e117393172aae2d8a571e03ac9c9eb76fac45af8e51");
    uint8_t at[16], out[32], count[100], sealed[112];
    memcpy(at, iv.b, 16);
    crypto::aes_cbc_encrypt(out, crypto::Aes(key.b, 16, cpu), at, plain.b, 2);
    CHECK(Hex("7649abac8119b246cee98e9b12e9197d5086cb9b507219ee95db113a917678b2").is(out));
    for (size_t i = 0; i < sizeof(count); ++i) count[i] = static_cast<uint8_t>(i);
    for (size_t len = 16; len <= 32; len += 16) {
        const crypto::Aes enc(count, len, cpu);
        const crypto::AesDecrypt dec(count, len, cpu);
        for (size_t n = 0; n < sizeof(count); ++n) {
            Hex start("6465666768696a6b6c6d6e6f70717273");
            size_t size = crypto::aes_cbc_seal(sealed, enc, start.b, count, n);
            CHECK(size == n / 16 * 16 + 16);
            if (n == 17) CHECK(Hex(len == 16 ? "c7bb70685ab7beedc87a3ecd1f2ac5c68f09c810929c033f0f6e729c0fedef71" : "1b4dd132a4c840a32931649f08e9c04211b5036510af76b529686e2f13d1fe87").is(sealed));
            start = Hex("6465666768696a6b6c6d6e6f70717273");
            CHECK(crypto::aes_cbc_open(sealed, dec, start.b, sealed, size) && size == n && !memcmp(sealed, count, n));
        }
        static constexpr uint8_t kNone[] = {0, 2, 17, 255};
        for (const uint8_t pad : kNone) { // after zeros: none of them is a padding
            uint8_t block[16]{}, start[16]{};
            block[15] = pad;
            crypto::aes_cbc_encrypt(block, enc, start, block, 1);
            memset(start, 0, 16);
            size_t size = 16;
            CHECK(!crypto::aes_cbc_open(block, dec, start, block, size));
        }
        size_t odd = 15, none = 0;
        CHECK(!crypto::aes_cbc_open(sealed, dec, at, sealed, odd) && !crypto::aes_cbc_open(sealed, dec, at, sealed, none));
    }
}

void test_aes192(bool cpu) {
    const Hex key("000102030405060708090a0b0c0d0e0f1011121314151617"), plain("00112233445566778899aabbccddeeff"); // FIPS 197 C.2
    uint8_t out[16];
    crypto::Aes(key.b, 24, cpu).encrypt(plain.b, out);
    CHECK(Hex("dda97ca4864cdfe06eaf70a0ec0d7191").is(out));
    crypto::AesDecrypt(key.b, 24, cpu).decrypt(out, out);
    CHECK(plain.is(out));
}

// Nonces that are not 12 bytes long, and short tags (answers of Chromium's Web Crypto)
void test_gcm(bool cpu) {
    uint8_t count[128], out[36], back[20];
    for (size_t i = 0; i < sizeof(count); ++i) count[i] = static_cast<uint8_t>(i);
    const crypto::AesGcm gcm(count, 32, cpu);
    const struct { size_t nonce; const char* want; } kCases[] = {
        {1, "be893e404a274260865fb161ffa43a990eafa3530358701e95b50cee29aec151e5628b3b"},
        {16, "676da2753de14c2f95f6d12259a922bc44a279b24bc8b15e121846a1e10b4b17d79ed73f"},
        {60, "4ec08c97bd76c0fee9082cd33e43eac4aa8eabb12b92f8dc59f7eae8b67d6ce36de3fba0"},
        {128, "9ad7e2273524ca5a0c4e2b14b490e7e59de105c303b16cd508fc6561d2e1fb8c9197a9eb"},
    };
    for (const auto& c : kCases) {
        gcm.seal(out, out + 20, count, count, 5, count, 20, c.nonce);
        CHECK(Hex(c.want).is(out));
        CHECK(gcm.open(back, out + 20, count, count, 5, out, 20, c.nonce) && !memcmp(back, count, 20));
        out[20 + 15] ^= 1;
        CHECK(!gcm.open(back, out + 20, count, count, 5, out, 20, c.nonce) && gcm.open(back, out + 20, count, count, 5, out, 20, c.nonce, 12));
    }
}

void test_hkdf() {
    const Hex key("0b0b0b0b0b0b0b0b0b0b0b0b0b0b0b0b0b0b0b0b0b0b"), salt("000102030405060708090a0b0c"), info("f0f1f2f3f4f5f6f7f8f9"); // RFC 5869 A.1
    uint8_t prk[64], out[42];
#define HKDF(H, want) crypto::hkdf_extract<H>(prk, salt.b, salt.n, key.b, key.n); CHECK(crypto::hkdf_expand<H>(out, 42, prk, info.b, info.n) && Hex(want).is(out))
    HKDF(crypto::Sha1, "d6000ffb5b50bd3970b260017798fb9c8df9ce2e2c16b6cd709cca07dc3cf9cf26d6c6d750d0aaf5ac94");
    HKDF(crypto::Sha256, "3cb25f25faacd57a90434f64d0362f2a2d2d0a90cf1a5a4c5db02d56ecc4c5bf34007208d5b887185865");
    HKDF(crypto::Sha384, "9b5097a86038b805309076a44b3a9f38063e25b516dcbf369f394cfab43685f748b6457763e4f0204fc5");
    HKDF(crypto::Sha512, "832390086cda71fb47625bb5ceb168e4c8e26a1a16ed34d9fc7fe92c1481579338da362cb8d9f925d7cb");
#undef HKDF
    CHECK(!crypto::hkdf_expand<crypto::Sha256>(nullptr, 255 * 32 + 1, prk, info.b, info.n));
}

void test_rc4() {
    const uint8_t key[5] = {1, 2, 3, 4, 5}; // RFC 6229
    uint8_t out[16]{};
    crypto::Rc4(key, 5).crypt(out, out, 16);
    CHECK(Hex("b2396305f03dc027ccc3524a0a1118a8").is(out));
    memset(out, 0, sizeof(out));
    crypto::Rc4 late(key, 5);
    late.skip(256);
    late.crypt(out, out, 16);
    CHECK(Hex("1cfcf62b03eddb641d77dfcf7f8d8c93").is(out));
}

} // namespace

#if defined(OPENSSL)
#include "test-crypto-openssl.h"
#endif

int main([[maybe_unused]] int argc, [[maybe_unused]] char** argv) {
#if defined(OPENSSL)
    if (argc > 1 && !strcmp(argv[1], "bench")) return openssl::bench();
    openssl::compare();
#endif
    test_hashes();
    test_blake2();
    test_hmac();
    test_argon2();
    test_aes(false);
    test_xts(false);
    test_cbc(false);
    test_aes192(false);
    test_gcm(false);
    test_hkdf();
    if (crypto::aes::cpu().encrypt) test_aes(true), test_xts(true), test_cbc(true), test_aes192(true), test_gcm(true);
    else printf("test-crypto: no AES instructions, only the software cipher is tested\n");
    test_key_wrap();
    test_rc4();
    printf("test-crypto: %d passed, %d failed\n", g_passed, g_failed);
    return g_failed != 0;
}
