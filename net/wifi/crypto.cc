// IEEE 802.11 key derivation and frame protection: WEP, TKIP and CCMP
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "wifi/crypto.h"

#include "abi/endian.h"
#include "crypto/aes_modes.h"
#include "crypto/hmac.h"
#include "crypto/rc4.h"
#include "crypto/sha1.h"

namespace net::wifi {
namespace {

using abi::rd_le16;
using abi::rd_le32;
using abi::wr_le32;
using CcmpCipher = crypto::AesCcm<13, 8>;

inline uint32_t rol32(uint32_t v, unsigned n) { return (v << n) | (v >> (32u - n)); }
inline uint32_t ror32(uint32_t v, unsigned n) { return (v >> n) | (v << (32u - n)); }

// --- TKIP S-box (IEEE 802.11i Table 12-5) ---
constexpr uint16_t kTkipSbox[2][256] = {
    {
        0xC6A5, 0xF884, 0xEE99, 0xF68D, 0xFF0D, 0xD6BD, 0xDEB1, 0x9154,
        0x6050, 0x0203, 0xCEA9, 0x567D, 0xE719, 0xB562, 0x4DE6, 0xEC9A,
        0x8F45, 0x1F9D, 0x8940, 0xFA87, 0xEF15, 0xB2EB, 0x8EC9, 0xFB0B,
        0x41EC, 0xB367, 0x5FFD, 0x45EA, 0x23BF, 0x53F7, 0xE496, 0x9B5B,
        0x75C2, 0xE11C, 0x3DAE, 0x4C6A, 0x6C5A, 0x7E41, 0xF502, 0x834F,
        0x685C, 0x51F4, 0xD134, 0xF908, 0xE293, 0xAB73, 0x6253, 0x2A3F,
        0x080C, 0x9552, 0x4665, 0x9D5E, 0x3028, 0x37A1, 0x0A0F, 0x2FB5,
        0x0E09, 0x2436, 0x1B9B, 0xDF3D, 0xCD26, 0x4E69, 0x7FCD, 0xEA9F,
        0x121B, 0x1D9E, 0x5874, 0x342E, 0x362D, 0xDCB2, 0xB4EE, 0x5BFB,
        0xA4F6, 0x764D, 0xB761, 0x7DCE, 0x527B, 0xDD3E, 0x5E71, 0x1397,
        0xA6F5, 0xB968, 0x0000, 0xC12C, 0x4060, 0xE31F, 0x79C8, 0xB6ED,
        0xD4BE, 0x8D46, 0x67D9, 0x724B, 0x94DE, 0x98D4, 0xB0E8, 0x854A,
        0xBB6B, 0xC52A, 0x4FE5, 0xED16, 0x86C5, 0x9AD7, 0x6655, 0x1194,
        0x8ACF, 0xE910, 0x0406, 0xFE81, 0xA0F0, 0x7844, 0x25BA, 0x4BE3,
        0xA2F3, 0x5DFE, 0x80C0, 0x058A, 0x3FAD, 0x21BC, 0x7048, 0xF104,
        0x63DF, 0x77C1, 0xAF75, 0x4263, 0x2030, 0xE51A, 0xFD0E, 0xBF6D,
        0x814C, 0x1814, 0x2635, 0xC32F, 0xBEE1, 0x35A2, 0x88CC, 0x2E39,
        0x9357, 0x55F2, 0xFC82, 0x7A47, 0xC8AC, 0xBAE7, 0x322B, 0xE695,
        0xC0A0, 0x1998, 0x9ED1, 0xA37F, 0x4466, 0x547E, 0x3BAB, 0x0B83,
        0x8CCA, 0xC729, 0x6BD3, 0x283C, 0xA779, 0xBCE2, 0x161D, 0xAD76,
        0xDB3B, 0x6456, 0x744E, 0x141E, 0x92DB, 0x0C0A, 0x486C, 0xB8E4,
        0x9F5D, 0xBD6E, 0x43EF, 0xC4A6, 0x39A8, 0x31A4, 0xD337, 0xF28B,
        0xD532, 0x8B43, 0x6E59, 0xDAB7, 0x018C, 0xB164, 0x9CD2, 0x49E0,
        0xD8B4, 0xACFA, 0xF307, 0xCF25, 0xCAAF, 0xF48E, 0x47E9, 0x1018,
        0x6FD5, 0xF088, 0x4A6F, 0x5C72, 0x3824, 0x57F1, 0x73C7, 0x9751,
        0xCB23, 0xA17C, 0xE89C, 0x3E21, 0x96DD, 0x61DC, 0x0D86, 0x0F85,
        0xE090, 0x7C42, 0x71C4, 0xCCAA, 0x90D8, 0x0605, 0xF701, 0x1C12,
        0xC2A3, 0x6A5F, 0xAEF9, 0x69D0, 0x1791, 0x9958, 0x3A27, 0x27B9,
        0xD938, 0xEB13, 0x2BB3, 0x2233, 0xD2BB, 0xA970, 0x0789, 0x33A7,
        0x2DB6, 0x3C22, 0x1592, 0xC920, 0x8749, 0xAAFF, 0x5078, 0xA57A,
        0x038F, 0x59F8, 0x0980, 0x1A17, 0x65DA, 0xD731, 0x84C6, 0xD0B8,
        0x82C3, 0x29B0, 0x5A77, 0x1E11, 0x7BCB, 0xA8FC, 0x6DD6, 0x2C3A,
    },
    {
        0xA5C6, 0x84F8, 0x99EE, 0x8DF6, 0x0DFF, 0xBDD6, 0xB1DE, 0x5491,
        0x5060, 0x0302, 0xA9CE, 0x7D56, 0x19E7, 0x62B5, 0xE64D, 0x9AEC,
        0x458F, 0x9D1F, 0x4089, 0x87FA, 0x15EF, 0xEBB2, 0xC98E, 0x0BFB,
        0xEC41, 0x67B3, 0xFD5F, 0xEA45, 0xBF23, 0xF753, 0x96E4, 0x5B9B,
        0xC275, 0x1CE1, 0xAE3D, 0x6A4C, 0x5A6C, 0x417E, 0x02F5, 0x4F83,
        0x5C68, 0xF451, 0x34D1, 0x08F9, 0x93E2, 0x73AB, 0x5362, 0x3F2A,
        0x0C08, 0x5295, 0x6546, 0x5E9D, 0x2830, 0xA137, 0x0F0A, 0xB52F,
        0x090E, 0x3624, 0x9B1B, 0x3DDF, 0x26CD, 0x694E, 0xCD7F, 0x9FEA,
        0x1B12, 0x9E1D, 0x7458, 0x2E34, 0x2D36, 0xB2DC, 0xEEB4, 0xFB5B,
        0xF6A4, 0x4D76, 0x61B7, 0xCE7D, 0x7B52, 0x3EDD, 0x715E, 0x9713,
        0xF5A6, 0x68B9, 0x0000, 0x2CC1, 0x6040, 0x1FE3, 0xC879, 0xEDB6,
        0xBED4, 0x468D, 0xD967, 0x4B72, 0xDE94, 0xD498, 0xE8B0, 0x4A85,
        0x6BBB, 0x2AC5, 0xE54F, 0x16ED, 0xC586, 0xD79A, 0x5566, 0x9411,
        0xCF8A, 0x10E9, 0x0604, 0x81FE, 0xF0A0, 0x4478, 0xBA25, 0xE34B,
        0xF3A2, 0xFE5D, 0xC080, 0x8A05, 0xAD3F, 0xBC21, 0x4870, 0x04F1,
        0xDF63, 0xC177, 0x75AF, 0x6342, 0x3020, 0x1AE5, 0x0EFD, 0x6DBF,
        0x4C81, 0x1418, 0x3526, 0x2FC3, 0xE1BE, 0xA235, 0xCC88, 0x392E,
        0x5793, 0xF255, 0x82FC, 0x477A, 0xACC8, 0xE7BA, 0x2B32, 0x95E6,
        0xA0C0, 0x9819, 0xD19E, 0x7FA3, 0x6644, 0x7E54, 0xAB3B, 0x830B,
        0xCA8C, 0x29C7, 0xD36B, 0x3C28, 0x79A7, 0xE2BC, 0x1D16, 0x76AD,
        0x3BDB, 0x5664, 0x4E74, 0x1E14, 0xDB92, 0x0A0C, 0x6C48, 0xE4B8,
        0x5D9F, 0x6EBD, 0xEF43, 0xA6C4, 0xA839, 0xA431, 0x37D3, 0x8BF2,
        0x32D5, 0x438B, 0x596E, 0xB7DA, 0x8C01, 0x64B1, 0xD29C, 0xE049,
        0xB4D8, 0xFAAC, 0x07F3, 0x25CF, 0xAFCA, 0x8EF4, 0xE947, 0x1810,
        0xD56F, 0x88F0, 0x6F4A, 0x725C, 0x2438, 0xF157, 0xC773, 0x5197,
        0x23CB, 0x7CA1, 0x9CE8, 0x213E, 0xDD96, 0xDC61, 0x860D, 0x850F,
        0x90E0, 0x427C, 0xC471, 0xAACC, 0xD890, 0x0506, 0x01F7, 0x121C,
        0xA3C2, 0x5F6A, 0xF9AE, 0xD069, 0x9117, 0x5899, 0x273A, 0xB927,
        0x38D9, 0x13EB, 0xB32B, 0x3322, 0xBBD2, 0x70A9, 0x8907, 0xA733,
        0xB62D, 0x223C, 0x9215, 0x20C9, 0x4987, 0xFFAA, 0x7850, 0x7AA5,
        0x8F03, 0xF859, 0x8009, 0x171A, 0xDA65, 0x31D7, 0xC684, 0xB8D0,
        0xC382, 0xB029, 0x775A, 0x111E, 0xCB7B, 0xFCA8, 0xD66D, 0x3A2C,
    }
};

inline uint16_t tkip_s(uint16_t v) {
    return static_cast<uint16_t>(kTkipSbox[0][v & 0xFFu] ^ kTkipSbox[1][v >> 8]);
}
inline uint16_t rotr1(uint16_t v) {
    return static_cast<uint16_t>((v >> 1) | (v << 15));
}

inline void michael_block(uint32_t& l, uint32_t& r) {
    r ^= rol32(l, 17); l += r;
    r ^= ((l & 0x00FF00FFu) << 8) | ((l & 0xFF00FF00u) >> 8); l += r;
    r ^= rol32(l, 3);  l += r;
    r ^= ror32(l, 2);  l += r;
}

size_t build_ccmp_aad_nonce(const uint8_t* hdr, size_t hdr_len, uint64_t pn,
                            uint8_t aad[30], uint8_t nonce[13]) {
    if (hdr_len < 24) return 0;
    const uint8_t fc0 = hdr[0];
    const uint8_t fc1 = hdr[1];
    const bool has_a4 = (fc1 & 0x03u) == 0x03u;
    const bool is_qos = ((fc0 & 0x0Cu) == 0x08u) && ((fc0 & 0x80u) != 0);
    const size_t min_len = 24u + (has_a4 ? 6u : 0u) + (is_qos ? 2u : 0u);
    if (hdr_len < min_len) return 0;

    // AAD
    size_t pos = 0;
    aad[pos++] = ((fc0 & 0x0Cu) == 0x08u) ? static_cast<uint8_t>(fc0 & 0x8Fu) : fc0;
    aad[pos++] = static_cast<uint8_t>((fc1 & (is_qos ? 0x47u : 0xC7u)) | 0x40u);
    __builtin_memcpy(aad + pos, hdr + 4, 18); // A1, A2, A3
    pos += 18;
    aad[pos++] = static_cast<uint8_t>(hdr[22] & 0x0Fu); // SC frag only
    aad[pos++] = 0;
    if (has_a4) {
        __builtin_memcpy(aad + pos, hdr + 24, 6);
        pos += 6;
    }
    uint8_t priority = 0;
    if (is_qos) {
        priority = static_cast<uint8_t>(hdr[has_a4 ? 30 : 24] & 0x0Fu);
        aad[pos++] = priority;
        aad[pos++] = 0;
    }

    // Nonce: priority (1) || A2 (6) || PN5..PN0 (6)
    nonce[0] = priority;
    __builtin_memcpy(nonce + 1, hdr + 10, 6);
    nonce[7]  = static_cast<uint8_t>(pn >> 40);
    nonce[8]  = static_cast<uint8_t>(pn >> 32);
    nonce[9]  = static_cast<uint8_t>(pn >> 24);
    nonce[10] = static_cast<uint8_t>(pn >> 16);
    nonce[11] = static_cast<uint8_t>(pn >> 8);
    nonce[12] = static_cast<uint8_t>(pn);
    return pos;
}

} // namespace

// --- WPA PRF & PTK derivation ---

void wpa_prf(const uint8_t* key, size_t key_len, const char* label,
             const uint8_t* data, size_t data_len, uint8_t* out, size_t out_len) {
    size_t label_len = 0;
    while (label[label_len] != '\0') ++label_len;
    const uint8_t zero = 0;
    uint8_t ctr = 0;
    size_t pos = 0;
    while (pos < out_len) {
        uint8_t hash[20];
        crypto::Hmac<crypto::Sha1>(key, key_len).update(label, label_len).update(&zero, 1).update(data, data_len).update(&ctr, 1).final(hash);
        const size_t take = (out_len - pos < 20u) ? (out_len - pos) : 20u;
        __builtin_memcpy(out + pos, hash, take);
        pos += take;
        ++ctr;
    }
}

void wpa_derive_ptk(const uint8_t pmk[32], const uint8_t aa[6], const uint8_t spa[6],
                    const uint8_t anonce[32], const uint8_t snonce[32],
                    uint8_t* ptk_out, size_t ptk_len) {
    uint8_t data[76];
    if (__builtin_memcmp(aa, spa, 6) < 0) {
        __builtin_memcpy(data, aa, 6);
        __builtin_memcpy(data + 6, spa, 6);
    } else {
        __builtin_memcpy(data, spa, 6);
        __builtin_memcpy(data + 6, aa, 6);
    }
    if (__builtin_memcmp(anonce, snonce, 32) < 0) {
        __builtin_memcpy(data + 12, anonce, 32);
        __builtin_memcpy(data + 44, snonce, 32);
    } else {
        __builtin_memcpy(data + 12, snonce, 32);
        __builtin_memcpy(data + 44, anonce, 32);
    }
    wpa_prf(pmk, 32, "Pairwise key expansion", data, sizeof(data), ptk_out, ptk_len);
}

// --- CCMP ---

void ccmp_header(uint8_t out[8], uint8_t key_id, uint64_t pn) {
    // 8-byte CCMP header
    out[0] = static_cast<uint8_t>(pn);
    out[1] = static_cast<uint8_t>(pn >> 8);
    out[2] = 0;
    out[3] = static_cast<uint8_t>(((key_id & 3u) << 6) | 0x20u); // ExtIV = 1
    out[4] = static_cast<uint8_t>(pn >> 16);
    out[5] = static_cast<uint8_t>(pn >> 24);
    out[6] = static_cast<uint8_t>(pn >> 32);
    out[7] = static_cast<uint8_t>(pn >> 40);
}

size_t ccmp_encrypt_frame(const uint8_t tk[16], uint8_t key_id, uint64_t pn,
                          const uint8_t* hdr, size_t hdr_len,
                          const uint8_t* plain, size_t plain_len,
                          uint8_t* out) {
    uint8_t aad[30], nonce[13];
    const size_t aad_len = build_ccmp_aad_nonce(hdr, hdr_len, pn, aad, nonce);
    if (!aad_len) return 0;

    ccmp_header(out, key_id, pn);
    if (!CcmpCipher(tk).seal(out + 8, out + 8 + plain_len, nonce, aad, aad_len, plain, plain_len)) return 0;
    return 8u + plain_len + 8u;
}

uint64_t ccmp_pn(const uint8_t in[8]) {
    return static_cast<uint64_t>(in[0]) |
           (static_cast<uint64_t>(in[1]) << 8) |
           (static_cast<uint64_t>(in[4]) << 16) |
           (static_cast<uint64_t>(in[5]) << 24) |
           (static_cast<uint64_t>(in[6]) << 32) |
           (static_cast<uint64_t>(in[7]) << 40);
}

size_t ccmp_decrypt_frame(const uint8_t tk[16],
                          const uint8_t* hdr, size_t hdr_len,
                          const uint8_t* in, size_t in_len,
                          uint8_t* plain_out, uint64_t* pn_out, uint8_t* key_id_out) {
    if (in_len < 16u || (in[3] & 0x20u) == 0) return 0; // must have ExtIV
    const uint64_t pn = ccmp_pn(in);
    if (pn_out) *pn_out = pn;
    if (key_id_out) *key_id_out = static_cast<uint8_t>((in[3] >> 6) & 3u);

    uint8_t aad[30], nonce[13];
    const size_t aad_len = build_ccmp_aad_nonce(hdr, hdr_len, pn, aad, nonce);
    if (!aad_len) return 0;

    const size_t data_len = in_len - 16u;
    if (!CcmpCipher(tk).open(plain_out, in + 8 + data_len, nonce, aad, aad_len, in + 8, data_len)) return 0;
    return data_len;
}

// --- WEP ---

static uint32_t crc32_ieee(const uint8_t* data, size_t len) {
    uint32_t crc = 0xFFFFFFFFu;
    for (size_t i = 0; i < len; ++i) {
        crc ^= data[i];
        for (int b = 0; b < 8; ++b) {
            crc = (crc >> 1) ^ (0xEDB88320u & (0u - (crc & 1u)));
        }
    }
    return ~crc;
}

size_t wep_encrypt(const uint8_t* key, size_t key_len, uint8_t key_id, const uint8_t iv[3],
                   const uint8_t* plain, size_t plain_len, uint8_t* out) {
    if (key_len != 5 && key_len != 13) return 0;
    out[0] = iv[0];
    out[1] = iv[1];
    out[2] = iv[2];
    out[3] = static_cast<uint8_t>((key_id & 3u) << 6);

    uint8_t rc4key[16];
    rc4key[0] = iv[0];
    rc4key[1] = iv[1];
    rc4key[2] = iv[2];
    __builtin_memcpy(rc4key + 3, key, key_len);

    // Copy plaintext + ICV into out+4, then encrypt in-place
    __builtin_memcpy(out + 4, plain, plain_len);
    const uint32_t icv = crc32_ieee(plain, plain_len);
    wr_le32(out + 4 + plain_len, icv);
    crypto::Rc4(rc4key, 3u + key_len).crypt(out + 4, out + 4, plain_len + 4u);
    return 4u + plain_len + 4u;
}

size_t wep_decrypt(const uint8_t* key, size_t key_len,
                   const uint8_t* in, size_t in_len, uint8_t* plain_out) {
    if ((key_len != 5 && key_len != 13) || in_len < 8u) return 0;
    uint8_t rc4key[16];
    rc4key[0] = in[0];
    rc4key[1] = in[1];
    rc4key[2] = in[2];
    __builtin_memcpy(rc4key + 3, key, key_len);

    const size_t data_len = in_len - 8u;
    crypto::Rc4(rc4key, 3u + key_len).crypt(plain_out, in + 4, data_len + 4u);
    const uint32_t rx_icv = rd_le32(plain_out + data_len);
    const uint32_t calc_icv = crc32_ieee(plain_out, data_len);
    return rx_icv == calc_icv ? data_len : 0;
}

// --- TKIP ---

void tkip_phase1(uint16_t p1k[5], const uint8_t tk[16], const uint8_t ta[6], uint32_t iv32) {
    p1k[0] = static_cast<uint16_t>(iv32 & 0xFFFFu);
    p1k[1] = static_cast<uint16_t>(iv32 >> 16);
    p1k[2] = rd_le16(ta + 0);
    p1k[3] = rd_le16(ta + 2);
    p1k[4] = rd_le16(ta + 4);

    for (int i = 0; i < 8; ++i) {
        const int j = 2 * (i & 1);
        p1k[0] = static_cast<uint16_t>(p1k[0] + tkip_s(static_cast<uint16_t>(p1k[4] ^ rd_le16(tk + 0 + j))));
        p1k[1] = static_cast<uint16_t>(p1k[1] + tkip_s(static_cast<uint16_t>(p1k[0] ^ rd_le16(tk + 4 + j))));
        p1k[2] = static_cast<uint16_t>(p1k[2] + tkip_s(static_cast<uint16_t>(p1k[1] ^ rd_le16(tk + 8 + j))));
        p1k[3] = static_cast<uint16_t>(p1k[3] + tkip_s(static_cast<uint16_t>(p1k[2] ^ rd_le16(tk + 12 + j))));
        p1k[4] = static_cast<uint16_t>(p1k[4] + tkip_s(static_cast<uint16_t>(p1k[3] ^ rd_le16(tk + 0 + j))) + static_cast<uint16_t>(i));
    }
}

void tkip_phase2(uint8_t rc4key[16], const uint8_t tk[16], const uint16_t p1k[5], uint16_t iv16) {
    uint16_t ppk[6];
    ppk[0] = p1k[0];
    ppk[1] = p1k[1];
    ppk[2] = p1k[2];
    ppk[3] = p1k[3];
    ppk[4] = p1k[4];
    ppk[5] = static_cast<uint16_t>(p1k[4] + iv16);

    ppk[0] = static_cast<uint16_t>(ppk[0] + tkip_s(static_cast<uint16_t>(ppk[5] ^ rd_le16(tk + 0))));
    ppk[1] = static_cast<uint16_t>(ppk[1] + tkip_s(static_cast<uint16_t>(ppk[0] ^ rd_le16(tk + 2))));
    ppk[2] = static_cast<uint16_t>(ppk[2] + tkip_s(static_cast<uint16_t>(ppk[1] ^ rd_le16(tk + 4))));
    ppk[3] = static_cast<uint16_t>(ppk[3] + tkip_s(static_cast<uint16_t>(ppk[2] ^ rd_le16(tk + 6))));
    ppk[4] = static_cast<uint16_t>(ppk[4] + tkip_s(static_cast<uint16_t>(ppk[3] ^ rd_le16(tk + 8))));
    ppk[5] = static_cast<uint16_t>(ppk[5] + tkip_s(static_cast<uint16_t>(ppk[4] ^ rd_le16(tk + 10))));

    ppk[0] = static_cast<uint16_t>(ppk[0] + rotr1(static_cast<uint16_t>(ppk[5] ^ rd_le16(tk + 12))));
    ppk[1] = static_cast<uint16_t>(ppk[1] + rotr1(static_cast<uint16_t>(ppk[0] ^ rd_le16(tk + 14))));
    ppk[2] = static_cast<uint16_t>(ppk[2] + rotr1(ppk[1]));
    ppk[3] = static_cast<uint16_t>(ppk[3] + rotr1(ppk[2]));
    ppk[4] = static_cast<uint16_t>(ppk[4] + rotr1(ppk[3]));
    ppk[5] = static_cast<uint16_t>(ppk[5] + rotr1(ppk[4]));

    rc4key[0] = static_cast<uint8_t>(iv16 >> 8);
    rc4key[1] = static_cast<uint8_t>((rc4key[0] | 0x20u) & 0x7Fu);
    rc4key[2] = static_cast<uint8_t>(iv16 & 0xFFu);
    rc4key[3] = static_cast<uint8_t>((static_cast<uint16_t>(ppk[5] ^ rd_le16(tk + 0)) >> 1) & 0xFFu);

    for (int i = 0; i < 6; ++i) {
        rc4key[4 + 2 * i]     = static_cast<uint8_t>(ppk[i] & 0xFFu);
        rc4key[4 + 2 * i + 1] = static_cast<uint8_t>(ppk[i] >> 8);
    }
}

void michael_mic(const uint8_t key[8], const uint8_t da[6], const uint8_t sa[6], uint8_t priority,
                 const uint8_t* data, size_t data_len, uint8_t mic_out[8]) {
    uint32_t l = rd_le32(key);
    uint32_t r = rd_le32(key + 4);

    uint8_t hdr[16]{};
    __builtin_memcpy(hdr, da, 6);
    __builtin_memcpy(hdr + 6, sa, 6);
    hdr[12] = priority;
    for (int i = 0; i < 4; ++i) {
        l ^= rd_le32(hdr + i * 4);
        michael_block(l, r);
    }

    size_t pos = 0;
    while (pos + 4u <= data_len) {
        l ^= rd_le32(data + pos);
        michael_block(l, r);
        pos += 4u;
    }

    uint8_t tail[8]{};
    const size_t rem = data_len - pos;
    if (rem > 0) __builtin_memcpy(tail, data + pos, rem);
    tail[rem] = 0x5Au;
    l ^= rd_le32(tail);
    michael_block(l, r);
    l ^= rd_le32(tail + 4);
    michael_block(l, r);

    wr_le32(mic_out, l);
    wr_le32(mic_out + 4, r);
}

size_t tkip_encrypt_frame(const uint8_t tk[16], const uint8_t mic_key[8], uint8_t key_id, uint64_t tsc,
                          const uint8_t ta[6], const uint8_t da[6], const uint8_t sa[6], uint8_t priority,
                          const uint8_t* plain, size_t plain_len, uint8_t* out) {
    const uint16_t iv16 = static_cast<uint16_t>(tsc & 0xFFFFu);
    const uint32_t iv32 = static_cast<uint32_t>(tsc >> 16);

    uint16_t p1k[5];
    uint8_t rc4key[16];
    tkip_phase1(p1k, tk, ta, iv32);
    tkip_phase2(rc4key, tk, p1k, iv16);

    // 8-byte TKIP IV/ExtIV header
    out[0] = static_cast<uint8_t>(iv16 >> 8);
    out[1] = static_cast<uint8_t>((out[0] | 0x20u) & 0x7Fu);
    out[2] = static_cast<uint8_t>(iv16 & 0xFFu);
    out[3] = static_cast<uint8_t>(((key_id & 3u) << 6) | 0x20u); // ExtIV = 1
    out[4] = static_cast<uint8_t>(iv32);
    out[5] = static_cast<uint8_t>(iv32 >> 8);
    out[6] = static_cast<uint8_t>(iv32 >> 16);
    out[7] = static_cast<uint8_t>(iv32 >> 24);

    // Plaintext || Michael MIC (8) || CRC32 ICV (4)
    __builtin_memcpy(out + 8, plain, plain_len);
    michael_mic(mic_key, da, sa, priority, plain, plain_len, out + 8 + plain_len);
    const uint32_t icv = crc32_ieee(out + 8, plain_len + 8u);
    wr_le32(out + 8 + plain_len + 8u, icv);

    crypto::Rc4(rc4key, 16).crypt(out + 8, out + 8, plain_len + 12u);
    return 8u + plain_len + 12u;
}

size_t tkip_decrypt_frame(const uint8_t tk[16], const uint8_t mic_key[8],
                          const uint8_t ta[6], const uint8_t da[6], const uint8_t sa[6], uint8_t priority,
                          const uint8_t* in, size_t in_len,
                          uint8_t* plain_out, uint64_t* tsc_out, uint8_t* key_id_out) {
    if (in_len < 20u || (in[3] & 0x20u) == 0) return 0;
    const uint16_t iv16 = static_cast<uint16_t>((static_cast<uint16_t>(in[0]) << 8) | in[2]);
    const uint32_t iv32 = rd_le32(in + 4);
    if (tsc_out) *tsc_out = (static_cast<uint64_t>(iv32) << 16) | iv16;
    if (key_id_out) *key_id_out = static_cast<uint8_t>((in[3] >> 6) & 3u);

    uint16_t p1k[5];
    uint8_t rc4key[16];
    tkip_phase1(p1k, tk, ta, iv32);
    tkip_phase2(rc4key, tk, p1k, iv16);

    const size_t data_len = in_len - 20u;
    crypto::Rc4(rc4key, 16).crypt(plain_out, in + 8, data_len + 12u);

    const uint32_t rx_icv = rd_le32(plain_out + data_len + 8u);
    const uint32_t calc_icv = crc32_ieee(plain_out, data_len + 8u);
    if (rx_icv != calc_icv) return 0;

    uint8_t calc_mic[8];
    michael_mic(mic_key, da, sa, priority, plain_out, data_len, calc_mic);
    if (!crypto::equal(calc_mic, plain_out + data_len, 8)) return 0;
    return data_len;
}

} // namespace net::wifi
