// Freestanding IEEE 802.11 cryptographic primitives (SHA-1, MD5, HMAC, PBKDF2, PRF, AES-128, CCMP, RC4, CRC32, WEP, TKIP)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stddef.h>
#include <stdint.h>

namespace net::wifi {

// --- SHA-1 ---
struct Sha1Ctx {
    uint32_t state[5];
    uint64_t count;
    uint8_t  buf[64];
};

void sha1_init(Sha1Ctx* ctx);
void sha1_update(Sha1Ctx* ctx, const uint8_t* data, size_t len);
void sha1_final(Sha1Ctx* ctx, uint8_t out[20]);
void sha1(const uint8_t* data, size_t len, uint8_t out[20]);

// --- HMAC-SHA1 & PBKDF2-HMAC-SHA1 ---
void hmac_sha1(const uint8_t* key, size_t key_len, const uint8_t* data, size_t data_len, uint8_t out[20]);
void hmac_sha1_vec(const uint8_t* key, size_t key_len, size_t num_elem,
                   const uint8_t* const* addr, const size_t* len, uint8_t out[20]);
void pbkdf2_sha1(const char* passphrase, size_t pass_len, const uint8_t* ssid, size_t ssid_len,
                 uint32_t iterations, uint8_t* out, size_t out_len);

// --- MD5 & HMAC-MD5 (WPA1 EAPOL MIC) ---
struct Md5Ctx {
    uint32_t state[4];
    uint64_t count;
    uint8_t  buf[64];
};

void md5_init(Md5Ctx* ctx);
void md5_update(Md5Ctx* ctx, const uint8_t* data, size_t len);
void md5_final(Md5Ctx* ctx, uint8_t out[16]);
void md5(const uint8_t* data, size_t len, uint8_t out[16]);
void hmac_md5(const uint8_t* key, size_t key_len, const uint8_t* data, size_t data_len, uint8_t out[16]);

// --- WPA/WPA2 PRF-384 / PRF-512 (PTK derivation) ---
void wpa_prf(const uint8_t* key, size_t key_len, const char* label,
             const uint8_t* data, size_t data_len, uint8_t* out, size_t out_len);

// Derive PTK (48 bytes for CCMP, 64 bytes for TKIP) from PMK, AA (BSSID), SPA (STA MAC), ANonce, SNonce.
void wpa_derive_ptk(const uint8_t pmk[32], const uint8_t aa[6], const uint8_t spa[6],
                    const uint8_t anonce[32], const uint8_t snonce[32],
                    uint8_t* ptk_out, size_t ptk_len);

// --- AES-128 ---
struct alignas(8) Aes128Ctx {
    uint8_t ek[11][16]; // Round keys in AES byte order
    uint8_t dk[11][16]; // Reversed, with inverse MixColumns for hardware rounds 1..9
    bool hardware;
    bool hardware_decrypt; // Zknd and Zkne are independently optional on RV64
};

void aes128_init(Aes128Ctx* ctx, const uint8_t key[16]);
void aes128_encrypt_block(const Aes128Ctx* ctx, const uint8_t in[16], uint8_t out[16]);
void aes128_decrypt_block(const Aes128Ctx* ctx, const uint8_t in[16], uint8_t out[16]);

// --- AES Key Wrap / Unwrap (RFC 3394) ---
// `n` is the number of 64-bit blocks in the plaintext (plain_len = n * 8, cipher_len = (n + 1) * 8).
bool aes_key_wrap(const uint8_t kek[16], size_t n, const uint8_t* plain, uint8_t* cipher);
bool aes_key_unwrap(const uint8_t kek[16], size_t n, const uint8_t* cipher, uint8_t* plain);

// --- AES-128-CCM (CCMP, RFC 3610 / IEEE 802.11i) ---
// Generic CCM with 13-byte nonce (L=2) and 8-byte MIC (M=8).
bool aes128_ccm_encrypt(const uint8_t key[16], const uint8_t nonce[13],
                        const uint8_t* aad, size_t aad_len,
                        const uint8_t* plain, size_t plain_len,
                        uint8_t* cipher_out, uint8_t mic_out[8]);
bool aes128_ccm_decrypt(const uint8_t key[16], const uint8_t nonce[13],
                        const uint8_t* aad, size_t aad_len,
                        const uint8_t* cipher, size_t cipher_len,
                        const uint8_t mic[8], uint8_t* plain_out);

// IEEE 802.11i CCMP frame helpers:
// `hdr` is the 802.11 MAC header (24, 26, 30, or 32 bytes) with Protected bit already set.
// `out` must have room for `8 + plain_len + 8` bytes (CCMP hdr + ciphertext + 8-byte MIC).
size_t ccmp_encrypt_frame(const uint8_t tk[16], uint8_t key_id, uint64_t pn,
                          const uint8_t* hdr, size_t hdr_len,
                          const uint8_t* plain, size_t plain_len,
                          uint8_t* out);
// `in` is the body after the 802.11 MAC header (8-byte CCMP hdr + ciphertext + 8-byte MIC).
// Returns plaintext length on success, or 0 on MIC/format failure. Outputs parsed PN in `*pn_out` if non-null.
size_t ccmp_decrypt_frame(const uint8_t tk[16],
                          const uint8_t* hdr, size_t hdr_len,
                          const uint8_t* in, size_t in_len,
                          uint8_t* plain_out, uint64_t* pn_out, uint8_t* key_id_out);

// --- RC4 & IEEE 802.3 CRC32 ---
void rc4_crypt(const uint8_t* key, size_t key_len, const uint8_t* in, uint8_t* out, size_t len);
uint32_t crc32_ieee(const uint8_t* data, size_t len);

// --- WEP (WEP-40: 5-byte key, WEP-104: 13-byte key) ---
// `out` receives 4-byte IV/KeyID + ciphertext + 4-byte encrypted ICV.
size_t wep_encrypt(const uint8_t* key, size_t key_len, uint8_t key_id, const uint8_t iv[3],
                   const uint8_t* plain, size_t plain_len, uint8_t* out);
// `in` is 4-byte IV/KeyID + ciphertext + 4-byte encrypted ICV. Returns plaintext length or 0 on ICV mismatch.
size_t wep_decrypt(const uint8_t* key, size_t key_len,
                   const uint8_t* in, size_t in_len, uint8_t* plain_out);

// --- TKIP (Phase 1/2 key mixing + Michael MIC + frame encrypt/decrypt) ---
void tkip_phase1(uint16_t p1k[5], const uint8_t tk[16], const uint8_t ta[6], uint32_t iv32);
void tkip_phase2(uint8_t rc4key[16], const uint8_t tk[16], const uint16_t p1k[5], uint16_t iv16);

void michael_mic(const uint8_t key[8], const uint8_t da[6], const uint8_t sa[6], uint8_t priority,
                 const uint8_t* data, size_t data_len, uint8_t mic_out[8]);

// TKIP frame encrypt/decrypt (handles 8-byte IV/ExtIV + Michael MIC + CRC32 ICV + RC4).
// `out` must hold `8 + plain_len + 8 + 4` bytes.
size_t tkip_encrypt_frame(const uint8_t tk[16], const uint8_t mic_key[8], uint8_t key_id, uint64_t tsc,
                          const uint8_t ta[6], const uint8_t da[6], const uint8_t sa[6], uint8_t priority,
                          const uint8_t* plain, size_t plain_len, uint8_t* out);
size_t tkip_decrypt_frame(const uint8_t tk[16], const uint8_t mic_key[8],
                          const uint8_t ta[6], const uint8_t da[6], const uint8_t sa[6], uint8_t priority,
                          const uint8_t* in, size_t in_len,
                          uint8_t* plain_out, uint64_t* tsc_out, uint8_t* key_id_out);

// Constant-time byte comparison.
bool crypto_eq(const uint8_t* a, const uint8_t* b, size_t len);

} // namespace net::wifi
