// IEEE 802.11 key derivation and frame protection: WEP, TKIP and CCMP
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stddef.h>
#include <stdint.h>

namespace net::wifi {

// --- WPA/WPA2 PRF-384 / PRF-512 (PTK derivation) ---
void wpa_prf(const uint8_t* key, size_t key_len, const char* label,
             const uint8_t* data, size_t data_len, uint8_t* out, size_t out_len);

// Derive PTK (48 bytes for CCMP, 64 bytes for TKIP) from PMK, AA (BSSID), SPA (STA MAC), ANonce, SNonce.
void wpa_derive_ptk(const uint8_t pmk[32], const uint8_t aa[6], const uint8_t spa[6],
                    const uint8_t anonce[32], const uint8_t snonce[32],
                    uint8_t* ptk_out, size_t ptk_len);

uint64_t ccmp_pn(const uint8_t in[8]);
void ccmp_header(uint8_t out[8], uint8_t key_id, uint64_t pn);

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

} // namespace net::wifi
