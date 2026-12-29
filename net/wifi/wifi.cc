// Hardware-agnostic IEEE 802.11 Wi-Fi subsystem and station state machine
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "wifi/wifi.h"
#include "wifi/crypto.h"

#include "crypto/aes_modes.h"
#include "crypto/hmac.h"
#include "crypto/md5.h"
#include "crypto/rc4.h"
#include "crypto/sha1.h"

#ifndef KRNL_WIFI_HOST_TEST
#include "common/klog.h"
#include "common/random.h"
#endif

namespace net::wifi {
namespace {

constexpr uint16_t kDefault2GhzFreqs[13] = {
    2412, 2417, 2422, 2427, 2432, 2437, 2442, 2447, 2452, 2457, 2462, 2467, 2472
};
constexpr uint16_t kDefaultDualFreqs[37] = {
    2412, 2417, 2422, 2427, 2432, 2437, 2442, 2447, 2452, 2457, 2462, 2467, 2472,
    5180, 5200, 5220, 5240, 5260, 5280, 5300, 5320,
    5500, 5520, 5540, 5560, 5580, 5600, 5620, 5640, 5660, 5680, 5700,
    5745, 5765, 5785, 5805, 5825
};

constexpr uint8_t kBroadcastMac[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
constexpr uint8_t kZeroMac[6]      = {0, 0, 0, 0, 0, 0};
constexpr uint8_t kRsnOui[3]       = {0x00, 0x0F, 0xAC};
constexpr uint8_t kWpaOui[4]       = {0x00, 0x50, 0xF2, 0x01};
constexpr uint8_t kSuppRates[8]    = {0x82, 0x84, 0x8B, 0x96, 0x0C, 0x12, 0x18, 0x24}; // 1,2,5.5,11(basic),6,9,12,18
constexpr uint8_t kExtSuppRates[4] = {0x30, 0x48, 0x60, 0x6C}; // 24,36,48,54
constexpr uint8_t kSuppRates5g[8]  = {0x8C, 0x12, 0x98, 0x24, 0xB0, 0x48, 0x60, 0x6C}; // 6(b),9,12(b),18,24(b),36,48,54

constexpr uint32_t kScanDwellMs     = 150;
constexpr uint32_t kAuthTimeoutMs   = 600;
constexpr uint32_t kAssocTimeoutMs  = 600;
constexpr uint32_t kEapolTimeoutMs  = 5000;
constexpr uint32_t kRandomRetryMs   = 20;
constexpr uint32_t kSilenceMs       = 5000; // of the access point before it is asked
constexpr uint32_t kUnheardMs       = 500;
constexpr uint8_t  kMaxUnheard      = 4;
constexpr uint32_t kReconnectMs     = 2000; // doubles up to
constexpr uint32_t kReconnectMaxMs  = 60000;
constexpr uint32_t kFullmacScanMs   = 10000; // both bands
constexpr uint32_t kFullmacJoinMs   = 5000;
constexpr uint8_t  kMaxMgmtRetries  = 3;

inline uint16_t rd_le16(const uint8_t* p) { return static_cast<uint16_t>(p[0]) | (static_cast<uint16_t>(p[1]) << 8); }
inline void     wr_le16(uint8_t* p, uint16_t v) { p[0] = static_cast<uint8_t>(v); p[1] = static_cast<uint8_t>(v >> 8); }
inline uint16_t rd_be16(const uint8_t* p) { return static_cast<uint16_t>((static_cast<uint16_t>(p[0]) << 8) | p[1]); }
inline void     wr_be16(uint8_t* p, uint16_t v) { p[0] = static_cast<uint8_t>(v >> 8); p[1] = static_cast<uint8_t>(v); }
inline uint64_t rd_be64(const uint8_t* p) {
    uint64_t v = 0;
    for (int i = 0; i < 8; ++i) v = (v << 8) | p[i];
    return v;
}

inline bool time_due(uint32_t now, uint32_t deadline) {
    return static_cast<int32_t>(now - deadline) >= 0;
}

int hex_nibble(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return 10 + (c - 'a');
    if (c >= 'A' && c <= 'F') return 10 + (c - 'A');
    return -1;
}

bool decode_hex(const char* s, size_t n, uint8_t* out, size_t out_len) {
    if (n != out_len * 2u) return false;
    for (size_t i = 0; i < out_len; ++i) {
        const int hi = hex_nibble(s[i * 2u]);
        const int lo = hex_nibble(s[i * 2u + 1u]);
        if (hi < 0 || lo < 0) return false;
        out[i] = static_cast<uint8_t>((hi << 4) | lo);
    }
    return true;
}

WifiCipher suite_to_cipher(uint8_t suite) {
    switch (suite) {
    case kCipherWep40:  return WifiCipher::kWep40;
    case kCipherWep104: return WifiCipher::kWep104;
    case kCipherTkip:   return WifiCipher::kTkip;
    case kCipherCcmp:   return WifiCipher::kCcmp;
    default:            return WifiCipher::kNone;
    }
}

uint8_t cipher_to_suite(WifiCipher c) {
    switch (c) {
    case WifiCipher::kWep40:  return kCipherWep40;
    case WifiCipher::kWep104: return kCipherWep104;
    case WifiCipher::kTkip:   return kCipherTkip;
    case WifiCipher::kCcmp:   return kCipherCcmp;
    default:                  return kCipherCcmp;
    }
}

void parse_rsn_or_wpa(const uint8_t* body, size_t len, const uint8_t oui[3],
                      WifiCipher* group_out, WifiCipher* pairwise_out) {
    if (len < 6) return;
    // Version (2 bytes, must be 1)
    if (rd_le16(body) != 1) return;
    size_t pos = 2;
    if (pos + 4 > len) return;
    if (__builtin_memcmp(body + pos, oui, 3) == 0) *group_out = suite_to_cipher(body[pos + 3]);
    pos += 4;
    if (pos + 2 > len) return;
    const uint16_t pw_count = rd_le16(body + pos);
    pos += 2;
    WifiCipher best = WifiCipher::kNone;
    for (uint16_t i = 0; i < pw_count && pos + 4 <= len; ++i, pos += 4) {
        if (__builtin_memcmp(body + pos, oui, 3) != 0) continue;
        const WifiCipher c = suite_to_cipher(body[pos + 3]);
        // Prefer CCMP over TKIP
        if (c == WifiCipher::kCcmp || (best == WifiCipher::kNone && c == WifiCipher::kTkip)) best = c;
    }
    if (best != WifiCipher::kNone) *pairwise_out = best;
}

void build_rsn_ie(WifiCipher group, WifiCipher pairwise, uint8_t out[32], size_t* out_len) {
    // RSN IE (ID=48, len=20)
    uint8_t* p = out;
    *p++ = kIeRsn;
    *p++ = 20;
    wr_le16(p, 1); p += 2;                                            // Version 1
    __builtin_memcpy(p, kRsnOui, 3); p[3] = cipher_to_suite(group); p += 4;    // Group cipher
    wr_le16(p, 1); p += 2;                                            // Pairwise count = 1
    __builtin_memcpy(p, kRsnOui, 3); p[3] = cipher_to_suite(pairwise); p += 4; // Pairwise cipher
    wr_le16(p, 1); p += 2;                                            // AKM count = 1
    __builtin_memcpy(p, kRsnOui, 3); p[3] = kAkmPsk; p += 4;          // AKM = PSK
    wr_le16(p, 0); p += 2;                                            // RSN Capabilities
    *out_len = static_cast<size_t>(p - out);
}

void build_wpa_ie(WifiCipher group, WifiCipher pairwise, uint8_t out[32], size_t* out_len) {
    // WPA Vendor IE (ID=221, len=22)
    uint8_t* p = out;
    *p++ = kIeVendor;
    *p++ = 22;
    __builtin_memcpy(p, kWpaOui, 4); p += 4;                          // 00:50:F2:01
    wr_le16(p, 1); p += 2;                                            // Version 1
    __builtin_memcpy(p, kWpaOui, 3); p[3] = cipher_to_suite(group); p += 4;
    wr_le16(p, 1); p += 2;
    __builtin_memcpy(p, kWpaOui, 3); p[3] = cipher_to_suite(pairwise); p += 4;
    wr_le16(p, 1); p += 2;
    __builtin_memcpy(p, kWpaOui, 3); p[3] = kAkmPsk; p += 4;
    *out_len = static_cast<size_t>(p - out);
}

bool fill_random(WifiSta* s, uint8_t* dst, size_t len) { return s->rng_fn && s->rng_fn(s->rng_ctx, dst, len); }

void build_mgmt_hdr(WifiSta* s, uint8_t* hdr, uint16_t fc, const uint8_t da[6], const uint8_t bssid[6]) {
    wr_le16(hdr + 0, fc);
    wr_le16(hdr + 2, 0);
    __builtin_memcpy(hdr + 4, da, 6);
    __builtin_memcpy(hdr + 10, s->radio.mac, 6);
    __builtin_memcpy(hdr + 16, bssid, 6);
    wr_le16(hdr + 22, static_cast<uint16_t>((s->tx_seq++ & 0x0FFFu) << 4));
}

void send_probe_req(WifiSta* s, const uint8_t* ssid, size_t ssid_len) {
    uint8_t f[128];
    build_mgmt_hdr(s, f, kFcTypeMgmt | kFcProbeReq, kBroadcastMac, kBroadcastMac);
    size_t pos = 24;
    f[pos++] = kIeSsid;
    f[pos++] = static_cast<uint8_t>(ssid_len);
    if (ssid_len) {
        __builtin_memcpy(f + pos, ssid, ssid_len);
        pos += ssid_len;
    }
    const bool is_5g = (s->cur_freq_mhz >= 4800u);
    if (is_5g) {
        f[pos++] = kIeSuppRates;
        f[pos++] = sizeof(kSuppRates5g);
        __builtin_memcpy(f + pos, kSuppRates5g, sizeof(kSuppRates5g));
        pos += sizeof(kSuppRates5g);
    } else {
        f[pos++] = kIeSuppRates;
        f[pos++] = sizeof(kSuppRates);
        __builtin_memcpy(f + pos, kSuppRates, sizeof(kSuppRates));
        pos += sizeof(kSuppRates);
        f[pos++] = kIeExtSuppRates;
        f[pos++] = sizeof(kExtSuppRates);
        __builtin_memcpy(f + pos, kExtSuppRates, sizeof(kExtSuppRates));
        pos += sizeof(kExtSuppRates);
    }
    if (s->radio.tx_80211 && s->radio.tx_80211(s->radio.ctx, f, pos, true)) ++s->tx_mgmt;
}

void send_auth(WifiSta* s, uint16_t alg, uint16_t seq, const uint8_t* challenge, size_t chal_len) {
    uint8_t f[256];
    const bool enc = (alg == kAuthSharedKey && seq == 3 && challenge && chal_len > 0);
    build_mgmt_hdr(s, f, static_cast<uint16_t>(kFcTypeMgmt | kFcAuth | (enc ? kFcProtected : 0u)), s->bssid, s->bssid);
    uint8_t plain[200];
    wr_le16(plain + 0, alg);
    wr_le16(plain + 2, seq);
    wr_le16(plain + 4, 0); // status = success
    size_t plen = 6;
    if (enc) {
        if (chal_len > 180) chal_len = 180;
        plain[plen++] = kIeChallenge;
        plain[plen++] = static_cast<uint8_t>(chal_len);
        __builtin_memcpy(plain + plen, challenge, chal_len);
        plen += chal_len;
        uint8_t iv[3] = {
            static_cast<uint8_t>(s->wep_iv),
            static_cast<uint8_t>(s->wep_iv >> 8),
            static_cast<uint8_t>(s->wep_iv >> 16),
        };
        ++s->wep_iv;
        const size_t elen = wep_encrypt(s->wep_key, s->wep_key_len, 0, iv, plain, plen, f + 24);
        if (elen && s->radio.tx_80211 && s->radio.tx_80211(s->radio.ctx, f, 24u + elen, true)) ++s->tx_mgmt;
        return;
    }
    __builtin_memcpy(f + 24, plain, plen);
    if (s->radio.tx_80211 && s->radio.tx_80211(s->radio.ctx, f, 24u + plen, true)) ++s->tx_mgmt;
}

// Require WMM and bidirectional support for MCS 0–7 before switching to QoS data.
Phy peer_phy(const uint8_t* ies, size_t len, uint16_t freq, Channel& channel) {
    channel = {};
    const bool five = freq >= 5000;
    const int primary = freq_to_channel(freq);
    const uint8_t *cap = nullptr, *op = nullptr, *vht_op = nullptr;
    bool vht_two = false;
    bool ht = false, vht = false, wmm = false;
    while (len >= 2) {
        unsigned n = ies[1];
        if (n + 2 > len) return Phy::Legacy;
        const auto* body = ies + 2;
        if (ies[0] == 45 && n == 26) {
            cap = body;
            ht = body[3] == 0xff;
        }
        if (ies[0] == 61 && n == 22) op = body;
        if (ies[0] == 192 && n == 5) vht_op = body;
        if (ies[0] == 191 && n == 12) {
            channel.large_mpdu = (body[0] & 3) == 1 || (body[0] & 3) == 2;
            vht = (body[4] & 3) != 3 && (body[8] & 3) != 3;
            channel.vht_ampdu_exponent = ((body[2] >> 7) | (body[3] << 1)) & 7;
            vht_two = (body[4] & 12) != 12 && (body[8] & 12) != 12;
            for (unsigned i = 0; i < 2; ++i) {
                const unsigned mcs = (body[4] >> (2 * i)) & 3;
                channel.vht_mcs[i] = mcs == 3 ? 0 : mcs;
            }
            channel.sgi80 = body[0] & 32;
            channel.ldpc = body[0] & 16;
        }
        if (ies[0] == 221 && n >= 7 && body[0] == 0 && body[1] == 0x50 &&
            body[2] == 0xf2 && body[3] == 2 && body[4] <= 1 && body[5] == 1) wmm = true;
        ies += n + 2;
        len -= n + 2;
    }
    if (len || !ht || !wmm) return Phy::Legacy;
    channel.ampdu_exponent = cap[2] & 3;
    channel.mpdu_spacing = (cap[2] >> 2) & 7;
    const Phy mode = five && vht ? Phy::Vht : Phy::Ht;
    // Require disabled SM power save and symmetric support for MCS 0-7.
    if ((cap[0] & 12) == 12 && cap[4] == 0xff && (cap[15] & 3) != 3 &&
        (mode != Phy::Vht || vht_two)) channel.streams = 2;
    channel.short_gi40 = cap[0] & 0x40;
    channel.ampdu = cap[2];

    if (!op || op[0] != primary || !(cap[0] & 2) || (cap[1] & 0x40) || !(op[1] & 4)) return mode;
    const int side = op[1] & 3;
    if (side != 1 && side != 3) return mode;
    const int dir = side == 1 ? 1 : -1;
    if (!five) {
        if (primary < 1 || primary > 13 || primary + 4 * dir < 1 || primary + 4 * dir > 13) return mode;
        channel.secondary = dir;
        channel.width = 40;
        return mode;
    }
    // Each 80 MHz block has two fixed primary/secondary pairs.
    constexpr int centers[] = {42, 58, 106, 122, 138, 155};
    for (int center : centers) {
        const int delta = center - primary;
        if (delta != 6 * dir && delta != -2 * dir) continue;
        channel.secondary = dir;
        channel.width = 40;
        if (mode == Phy::Vht && vht_op && vht_op[0] == 1 && vht_op[1] == center && !vht_op[2]) {
            channel.center80 = center;
            channel.width = 80;
        }
    }
    return mode;
}

void send_assoc_req(WifiSta* s) {
    uint8_t f[256];
    build_mgmt_hdr(s, f, kFcTypeMgmt | kFcAssocReq, s->bssid, s->bssid);
    size_t pos = 24;
    const bool is_5g = (s->cur_freq_mhz >= 4800u);
    uint16_t cap = is_5g ? kCapEss : static_cast<uint16_t>(kCapEss | kCapShortPre | kCapShortSlot);
    if (s->active_sec != WifiSec::kOpen) cap |= kCapPrivacy;
    wr_le16(f + pos, cap); pos += 2;
    wr_le16(f + pos, 10);  pos += 2; // listen interval
    f[pos++] = kIeSsid;
    f[pos++] = s->target_ssid_len;
    __builtin_memcpy(f + pos, s->target_ssid, s->target_ssid_len);
    pos += s->target_ssid_len;
    if (is_5g) {
        f[pos++] = kIeSuppRates;
        f[pos++] = sizeof(kSuppRates5g);
        __builtin_memcpy(f + pos, kSuppRates5g, sizeof(kSuppRates5g));
        pos += sizeof(kSuppRates5g);
    } else {
        f[pos++] = kIeSuppRates;
        f[pos++] = sizeof(kSuppRates);
        __builtin_memcpy(f + pos, kSuppRates, sizeof(kSuppRates));
        pos += sizeof(kSuppRates);
        f[pos++] = kIeExtSuppRates;
        f[pos++] = sizeof(kExtSuppRates);
        __builtin_memcpy(f + pos, kExtSuppRates, sizeof(kExtSuppRates));
        pos += sizeof(kExtSuppRates);
    }
    if (s->sec_ie_len > 0) {
        __builtin_memcpy(f + pos, s->sec_ie, s->sec_ie_len);
        pos += s->sec_ie_len;
    }
    if (s->phy != Phy::Legacy) {
        // Advertise only usable widths and chains.
        uint8_t ht[28] = {45, 26, static_cast<uint8_t>(s->radio.ht_caps), static_cast<uint8_t>(s->radio.ht_caps >> 8), s->radio.ampdu, 0xff};
        if (s->channel.width >= 40) ht[2] |= 2;
        if (s->channel.streams == 2) {
            ht[2] |= 12; // disable SM power save
            ht[6] = 0xff;
        }
        if (s->radio.ampdu_64k) ht[4] = 3 | (5 << 2); // 64 KiB, 4 us spacing
        ht[17] = 1; // TX MCS set defined, equal to RX
        __builtin_memcpy(f + pos, ht, sizeof(ht));
        pos += sizeof(ht);
        if (s->phy == Phy::Vht) {
            uint8_t vht[] = {191, 12, 0, 0, 0, 0, 0xfc, 0xff, 0, 0, 0xfc, 0xff, 0, 0};
            // Maximum A-MPDU length exponent occupies bits 23..25 of VHT Capabilities.
            if (s->radio.ampdu_64k) {
                vht[4] = 0x80;
                vht[5] = 0x01;
            }
            if (s->channel.width == 80) vht[2] = 1u << 5; // can receive short GI at 80 MHz
            if (s->channel.streams == 2) vht[6] = vht[10] = 0xf0;
            if (s->radio.vht_tx_mcs9 && s->channel.width == 80) {
                vht[10] = s->channel.streams == 2 ? 0xfa : 0xfe;
            }
            __builtin_memcpy(f + pos, vht, sizeof(vht));
            pos += sizeof(vht);
        }
        constexpr uint8_t wmm[] = {221, 7, 0, 0x50, 0xf2, 2, 0, 1, 0};
        __builtin_memcpy(f + pos, wmm, sizeof(wmm));
        pos += sizeof(wmm);
    }
    if (s->radio.tx_80211 && s->radio.tx_80211(s->radio.ctx, f, pos, true)) ++s->tx_mgmt;
}

void send_deauth(WifiSta* s, uint16_t reason) {
    if (__builtin_memcmp(s->bssid, kZeroMac, 6) == 0) return;
    if (s->radio.fullmac) return s->radio.fullmac->leave(s->radio.ctx, s->bssid, reason);
    uint8_t f[32];
    build_mgmt_hdr(s, f, kFcTypeMgmt | kFcDeauth, s->bssid, s->bssid);
    wr_le16(f + 24, reason);
    if (s->radio.tx_80211 && s->radio.tx_80211(s->radio.ctx, f, 26, true)) ++s->tx_mgmt;
}

bool send_data_80211(WifiSta* s, const uint8_t da[6], const uint8_t sa[6],
                     const uint8_t* plain, size_t plain_len, bool encrypt, bool amsdu = false) {
    if (!s->radio.tx_80211 || plain_len > (s->channel.large_mpdu ? kLargeAmsdu : kAmsduMax)) return false;
    const bool qos = s->phy != Phy::Legacy && s->state == WifiState::kConnected;
    const unsigned header = qos ? 26 : 24;
    uint8_t frame[26 + 20 + kLargeAmsdu];
    if (qos) {
        frame[24] = amsdu ? 0x80 : 0;
        frame[25] = 0;
    }
    const uint16_t fc = static_cast<uint16_t>(kFcTypeData | (qos ? kFcQosData : kFcData) | kFcToDs | (encrypt ? kFcProtected : 0u));
    wr_le16(frame + 0, fc);
    wr_le16(frame + 2, 0);
    __builtin_memcpy(frame + 4, s->bssid, 6); // A1 = BSSID
    __builtin_memcpy(frame + 10, sa, 6);      // A2 = SA
    __builtin_memcpy(frame + 16, da, 6);      // A3 = DA
    wr_le16(frame + 22, static_cast<uint16_t>(((qos ? s->qos_seq : s->tx_seq++) & 0x0FFFu) << 4));

    const uint8_t* tx_key = nullptr;
    size_t body_len = 0;
    if (!encrypt) {
        __builtin_memcpy(frame + header, plain, plain_len);
        body_len = plain_len;
    } else if (s->active_sec == WifiSec::kWep) {
        uint8_t iv[3] = {
            static_cast<uint8_t>(s->wep_iv),
            static_cast<uint8_t>(s->wep_iv >> 8),
            static_cast<uint8_t>(s->wep_iv >> 16),
        };
        ++s->wep_iv;
        body_len = wep_encrypt(s->wep_key, s->wep_key_len, 0, iv, plain, plain_len, frame + header);
    } else if (s->pairwise_cipher == WifiCipher::kCcmp && s->ptk_valid) {
        if (s->tx_pn >= (1ull << 48)) return false;
        const uint64_t pn = s->tx_pn++;
        if (s->radio.tx_ccmp) {
            tx_key = s->ptk + 32;
            const unsigned iv = s->radio.firmware_pn ? 0u : 8u;
            if (iv) ccmp_header(frame + header, 0, pn);
            __builtin_memcpy(frame + header + iv, plain, plain_len);
            body_len = plain_len + iv;
        } else {
            body_len = ccmp_encrypt_frame(s->ptk + 32, 0, pn, frame, header, plain, plain_len, frame + header);
        }
    } else if (s->pairwise_cipher == WifiCipher::kTkip && s->ptk_valid) {
        // PTK[32..47] = TK, PTK[56..63] = STA->AP TX Michael MIC key
        body_len = tkip_encrypt_frame(s->ptk + 32, s->ptk + 56, 0, s->tx_pn++,
                                      sa, da, sa, 0, plain, plain_len, frame + header);
    } else {
        ++s->tx_crypto_err;
        return false;
    }
    if (!body_len) {
        ++s->tx_crypto_err;
        return false;
    }
    ++s->tx_frames;
    const bool sent = tx_key ? s->radio.tx_ccmp(s->radio.ctx, frame, header + body_len, tx_key)
                             : s->radio.tx_80211(s->radio.ctx, frame, header + body_len, false);
    if (sent && qos) ++s->qos_seq;
    return sent;
}

void compute_eapol_mic(uint16_t key_ver, const uint8_t kck[16], const uint8_t* eapol, size_t len, uint8_t mic_out[16]) {
    if (key_ver == kKeyInfoVerHmacMd5) {
        crypto::hmac<crypto::Md5>(mic_out, kck, 16, eapol, len);
    } else {
        uint8_t full[20];
        crypto::hmac<crypto::Sha1>(full, kck, 16, eapol, len);
        __builtin_memcpy(mic_out, full, 16);
    }
}

void send_eapol_key(WifiSta* s, uint8_t desc_type, uint16_t key_info, uint16_t key_len,
                    const uint8_t replay[8], const uint8_t nonce[32],
                    const uint8_t* key_data, size_t key_data_len, bool encrypt_80211,
                    const uint8_t* mic_kck = nullptr) {
    uint8_t llc_buf[8 + 4 + 95 + 64]{};
    __builtin_memcpy(llc_buf, kLlcSnapHdr, 6);
    wr_be16(llc_buf + 6, kEtherTypeEapol);

    uint8_t* e = llc_buf + 8;
    const size_t body_len = 95u + key_data_len;
    e[0] = 1; // EAPOL version 1 (most compatible with both WPA1 and WPA2 APs)
    e[1] = kEapolTypeKey;
    wr_be16(e + 2, static_cast<uint16_t>(body_len));

    uint8_t* k = e + 4;
    k[0] = desc_type;
    wr_be16(k + 1, key_info);
    wr_be16(k + 3, key_len);
    __builtin_memcpy(k + 5, replay, 8);
    if (nonce) __builtin_memcpy(k + 13, nonce, 32);
    // key_iv (16), key_rsc (8), key_id (8), key_mic (16) are zeroed
    wr_be16(k + 93, static_cast<uint16_t>(key_data_len));
    if (key_data && key_data_len) __builtin_memcpy(k + 95, key_data, key_data_len);

    if (key_info & kKeyInfoMic) {
        uint8_t mic[16];
        compute_eapol_mic(key_info & kKeyInfoVerMask, mic_kck ? mic_kck : s->ptk, e, 4u + body_len, mic);
        __builtin_memcpy(k + 77, mic, 16);
    }

    if (s->radio.fullmac) {
        uint8_t frame[14 + sizeof(llc_buf)];
        const size_t n = WifiSta::llc_to_eth(s->bssid, s->radio.mac, llc_buf, 8u + 4u + body_len, frame, sizeof(frame), nullptr);
        (void)s->radio.fullmac->tx_eth(s->radio.ctx, frame, n);
        return;
    }
    (void)send_data_80211(s, s->bssid, s->radio.mac, llc_buf, 8u + 4u + body_len, encrypt_80211);
}

void fail(WifiSta* s, const char* error) {
    s->last_error = error;
    s->state = WifiState::kError;
    if (s->radio.fullmac) s->radio.fullmac->leave(s->radio.ctx, s->bssid, 3);
}

// A key that is in use must not be installed again, that would allow replays.
struct GroupKey {
    uint8_t key[32];
    uint8_t id;
    bool valid;
    explicit GroupKey(const WifiSta* s) : id(s->gtk_id), valid(s->gtk_valid) { __builtin_memcpy(key, s->gtk, sizeof(key)); }
    bool operator==(const GroupKey& o) const { return valid && o.valid && id == o.id && crypto::equal(key, o.key, sizeof(key)); }
};

bool install_key(WifiSta* s, bool group, uint64_t rx_pn) {
    if (!s->radio.fullmac) {
        if (group) {
            if (!s->radio.set_group_ccmp || s->group_cipher != WifiCipher::kCcmp) return true;
            if (!s->radio.set_group_ccmp(s->radio.ctx, s->gtk_id, s->gtk)) return false;
            s->rx_pn_group = rx_pn;
            s->rx_pn_group_init = true;
            return true;
        }
        if (!s->radio.set_rx_ccmp || s->pairwise_cipher != WifiCipher::kCcmp) return true;
        // Never deliver buffered plaintext from a previous pairwise key.
        if (s->radio.ba) s->radio.ba->clear_rx();
        return s->radio.set_rx_ccmp(s->radio.ctx, s->ptk + 32);
    }
    const WifiCipher cipher = group ? s->group_cipher : s->pairwise_cipher;
    const FullmacKey key{cipher, group ? s->gtk_id : uint8_t{0}, group ? nullptr : s->bssid, group ? s->gtk : s->ptk + 32,
                         cipher == WifiCipher::kTkip ? size_t{32} : size_t{16}, rx_pn};
    return s->radio.fullmac->set_key(s->radio.ctx, key);
}

bool extract_gtk_from_kde(const uint8_t* data, size_t len, uint8_t* gtk_out, size_t* gtk_len_out, uint8_t* key_id_out) {
    size_t pos = 0;
    while (pos + 2 <= len) {
        const uint8_t tag = data[pos];
        const uint8_t dlen = data[pos + 1];
        if (tag == 0xDD && dlen == 0) break; // padding
        if (pos + 2u + dlen > len) break;
        if (tag == 0xDD && dlen >= 6 &&
            data[pos + 2] == 0x00 && data[pos + 3] == 0x0F && data[pos + 4] == 0xAC && data[pos + 5] == 0x01) {
            const uint8_t kid = static_cast<uint8_t>(data[pos + 6] & 3u);
            const size_t klen = static_cast<size_t>(dlen - 6u);
            if (klen == 16u || klen == 32u) {
                __builtin_memcpy(gtk_out, data + pos + 8, klen);
                *gtk_len_out = klen;
                *key_id_out = kid;
                return true;
            }
        }
        pos += 2u + dlen;
    }
    return false;
}

void rc4_wpa1_key_decrypt(const uint8_t kek[16], const uint8_t iv[16], const uint8_t* in, uint8_t* out, size_t len) {
    uint8_t rc4key[32];
    __builtin_memcpy(rc4key, iv, 16);
    __builtin_memcpy(rc4key + 16, kek, 16);
    crypto::Rc4 rc4(rc4key, sizeof(rc4key));
    rc4.skip(256); // as WPA1 requires
    rc4.crypt(out, in, len);
}

void handle_eapol(WifiSta* s, const uint8_t* eapol, size_t len, bool was_encrypted, uint32_t now_ms) {
    if (len < 4u + 95u) return;
    if (eapol[1] != kEapolTypeKey) return;
    const size_t body_len = rd_be16(eapol + 2);
    if (4u + body_len > len || body_len < 95u) return;

    const uint8_t* k = eapol + 4;
    const uint8_t  desc_type = k[0];
    if (desc_type != kKeyDescRsn && desc_type != kKeyDescWpa) return;
    const uint16_t key_info  = rd_be16(k + 1);
    const uint16_t key_ver   = key_info & kKeyInfoVerMask;
    const uint16_t key_len   = rd_be16(k + 3);
    const uint8_t* replay    = k + 5;
    const uint8_t* nonce     = k + 13;
    const uint8_t* key_iv    = k + 45;
    const uint8_t* key_mic   = k + 77;
    const uint64_t key_rsc   = rd_le16(k + 61) | uint64_t{rd_le16(k + 63)} << 16 | uint64_t{rd_le16(k + 65)} << 32;
    const uint16_t kd_len    = rd_be16(k + 93);
    if (95u + kd_len > body_len) return;
    const uint8_t* kd        = k + 95;

    const uint64_t rc = rd_be64(replay);
    if (s->have_eapol_replay && rc <= s->last_eapol_replay && (key_info & kKeyInfoMic)) return;

    const bool is_pairwise = (key_info & kKeyInfoPairwise) != 0;
    const bool has_ack     = (key_info & kKeyInfoAck) != 0;
    const bool has_mic     = (key_info & kKeyInfoMic) != 0;
    const bool has_install = (key_info & kKeyInfoInstall) != 0;
    const bool has_secure  = (key_info & kKeyInfoSecure) != 0;
    const bool enc_kd      = (key_info & kKeyInfoEncKeyData) != 0;

    if (!has_ack) return; // AP always sets Ack

    // --- 4-Way Handshake Message 1: Pairwise + Ack, no MIC ---
    if (is_pairwise && !has_mic && !has_install) {
        if (!s->have_pmk) return;
        if (s->state == WifiState::kConnected && !was_encrypted) return;
        const bool repeated = s->ptk_fresh && crypto::equal(nonce, s->anonce, 32);
        if (!repeated && !fill_random(s, s->snonce, 32)) return; // the AP repeats the message
        __builtin_memcpy(s->anonce, nonce, 32);
        const size_t ptk_len = (s->pairwise_cipher == WifiCipher::kTkip) ? 64u : 48u;
        // Derive into pending_ptk so a spoofed/unauthenticated M1 never clobbers the active s->ptk.
        wpa_derive_ptk(s->pmk, s->bssid, s->radio.mac, s->anonce, s->snonce, s->pending_ptk, ptk_len);
        s->has_pending_ptk = true;
        if (s->state != WifiState::kConnected) s->ptk_valid = false; // install on Msg 3
        s->ptk_fresh = true;
        // Do not advance last_eapol_replay on unauthenticated M1; M3/G1 updates it after MIC verification.

        const uint16_t m2_info = static_cast<uint16_t>(key_ver | kKeyInfoPairwise | kKeyInfoMic);
        const uint16_t m2_klen = (desc_type == kKeyDescRsn) ? 0u : key_len;
        send_eapol_key(s, desc_type, m2_info, m2_klen, replay, s->snonce, s->sec_ie, s->sec_ie_len,
                       was_encrypted && s->ptk_valid, s->pending_ptk);
        s->state_deadline_ms = now_ms + kEapolTimeoutMs;
        return;
    }

    // All subsequent messages require MIC verification using KCK.
    if (!has_mic) return;
    if (!is_pairwise && !was_encrypted) return;
    const uint8_t* const verify_ptk = (is_pairwise && s->has_pending_ptk) ? s->pending_ptk : s->ptk;
    if (!is_pairwise && !s->ptk_valid) return;
    if (is_pairwise && !s->has_pending_ptk && !s->ptk_valid) return;
    uint8_t verify_buf[512];
    const size_t eapol_len = 4u + body_len;
    if (eapol_len > sizeof(verify_buf)) return;
    __builtin_memcpy(verify_buf, eapol, eapol_len);
    __builtin_memset(verify_buf + 4 + 77, 0, 16);
    uint8_t calc_mic[16];
    compute_eapol_mic(key_ver, verify_ptk, verify_buf, eapol_len, calc_mic);
    if (!crypto::equal(calc_mic, key_mic, 16)) {
        ++s->rx_crypto_err;
        if (s->state == WifiState::kHandshake) fail(s, "bad_psk");
        return;
    }
    s->last_eapol_replay = rc;
    s->have_eapol_replay = true;
    const GroupKey old_group(s);

    // --- 4-Way Handshake Message 3: Pairwise + Ack + MIC (+ Install) ---
    if (is_pairwise) {
        if (!crypto::equal(nonce, s->anonce, 32)) {
            ++s->rx_crypto_err;
            return;
        }
        if (enc_kd) {
            if (key_ver == kKeyInfoVerHmacSha1) {
                if (kd_len < 24 || (kd_len & 7u) != 0 || kd_len > 256) {
                    ++s->rx_crypto_err;
                    s->last_error = "gtk_unwrap";
                    return;
                }
                uint8_t unwrapped[256];
                if (!crypto::aes_key_unwrap(unwrapped, verify_ptk + 16, kd, (kd_len / 8u) - 1u)) {
                    crypto::wipe(unwrapped, sizeof(unwrapped));
                    ++s->rx_crypto_err;
                    s->last_error = "gtk_unwrap";
                    return;
                }
                size_t gtk_len = 0;
                uint8_t kid = 1;
                if (extract_gtk_from_kde(unwrapped, kd_len - 8u, s->gtk, &gtk_len, &kid)) {
                    s->gtk_id = kid;
                    s->gtk_valid = true;
                }
                crypto::wipe(unwrapped, sizeof(unwrapped));
            }
        }

        // Send Message 4 BEFORE installing PTK so Msg 4 uses the old 802.11 key (or unencrypted on initial connect).
        const uint16_t m4_info = static_cast<uint16_t>(key_ver | kKeyInfoPairwise | kKeyInfoMic |
                                                       (has_secure ? kKeyInfoSecure : 0u));
        send_eapol_key(s, desc_type, m4_info, 0, replay, nullptr, nullptr, 0,
                       was_encrypted && s->ptk_valid, verify_ptk);

        if (s->ptk_fresh) {
            if (s->has_pending_ptk) {
                __builtin_memcpy(s->ptk, s->pending_ptk, sizeof(s->ptk));
                crypto::wipe(s->pending_ptk, sizeof(s->pending_ptk));
                s->has_pending_ptk = false;
            }
            s->ptk_fresh = false;
            s->ptk_valid = true;
            s->tx_pn = 1;
            __builtin_memset(s->rx_pn_unicast, 0, sizeof(s->rx_pn_unicast));
            s->rx_pn_unicast_init_mask = 0;
            if (!install_key(s, false, 0)) {
                s->ptk_valid = false;
                return fail(s, "key");
            }
        }
        if (s->gtk_valid && !(GroupKey(s) == old_group)) {
            s->rx_pn_group = 0;
            s->rx_pn_group_init = false;
            if (!install_key(s, true, key_rsc)) return fail(s, "key");
        }
        s->state = WifiState::kConnected;
        s->last_error = nullptr;
        return;
    }

    // --- Group Key Handshake Message 1: !Pairwise + Ack + MIC + Secure ---
    if (!is_pairwise && has_secure && kd_len > 0 && kd_len <= 128) {
        if (!was_encrypted) return;
        bool unwrapped_ok = false;
        if (key_ver == kKeyInfoVerHmacSha1 && kd_len >= 24 && (kd_len & 7u) == 0) {
            uint8_t unwrapped[128];
            if (crypto::aes_key_unwrap(unwrapped, s->ptk + 16, kd, (kd_len / 8u) - 1u)) {
                size_t gtk_len = 0;
                uint8_t kid = static_cast<uint8_t>((key_info & kKeyInfoIdxMask) >> 4);
                if (extract_gtk_from_kde(unwrapped, kd_len - 8u, s->gtk, &gtk_len, &kid)) {
                    s->gtk_id = kid;
                    s->gtk_valid = true;
                    unwrapped_ok = true;
                } else if (kd_len - 8u == 16u || kd_len - 8u == 32u) {
                    __builtin_memcpy(s->gtk, unwrapped, kd_len - 8u);
                    s->gtk_id = kid;
                    s->gtk_valid = true;
                    unwrapped_ok = true;
                }
            }
            crypto::wipe(unwrapped, sizeof(unwrapped));
        } else if (key_ver == kKeyInfoVerHmacMd5 && (kd_len == 16u || kd_len == 32u)) {
            rc4_wpa1_key_decrypt(s->ptk + 16, key_iv, kd, s->gtk, kd_len);
            s->gtk_id = static_cast<uint8_t>((key_info & kKeyInfoIdxMask) >> 4);
            s->gtk_valid = true;
            unwrapped_ok = true;
        }
        if (!unwrapped_ok) {
            ++s->rx_crypto_err;
            s->last_error = "gtk_unwrap";
            return;
        }
        if (s->gtk_valid && !(GroupKey(s) == old_group)) {
            s->rx_pn_group = 0;
            s->rx_pn_group_init = false;
            if (!install_key(s, true, key_rsc)) return fail(s, "key");
        }
        const uint16_t gm2_info = static_cast<uint16_t>(key_ver | (key_info & kKeyInfoIdxMask) | kKeyInfoMic | kKeyInfoSecure);
        send_eapol_key(s, desc_type, gm2_info, 0, replay, nullptr, nullptr, 0, s->ptk_valid);
    }
}

void begin_connect_to_bss(WifiSta* s, const BssEntry& b, uint32_t now_ms) {
    __builtin_memcpy(s->bssid, b.info.bssid, 6);
    s->cur_freq_mhz = b.info.freq_mhz ? b.info.freq_mhz : 2412u;
    s->rssi_dbm = b.info.signal_dbm;
    s->assoc_id = 0;
    s->ptk_valid = false;
    s->has_pending_ptk = false;
    crypto::wipe(s->pending_ptk, sizeof(s->pending_ptk));
    s->gtk_valid = false;
    s->have_eapol_replay = false;
    s->last_eapol_replay = 0;
    s->wep_shared_key = false;
    s->sec_ie_len = 0;
    s->retries = 0;

    if (s->target_auth == TargetAuth::kOpen) {
        s->active_sec = WifiSec::kOpen;
        s->pairwise_cipher = WifiCipher::kNone;
        s->group_cipher = WifiCipher::kNone;
    } else if (s->target_auth == TargetAuth::kWep) {
        s->active_sec = WifiSec::kWep;
        s->pairwise_cipher = (s->wep_key_len == 5) ? WifiCipher::kWep40 : WifiCipher::kWep104;
        s->group_cipher = s->pairwise_cipher;
    } else if (s->target_auth == TargetAuth::kWpa) {
        // Automatic security negotiation: prefer WPA2-CCMP > WPA2-TKIP > WPA-CCMP > WPA-TKIP
        if (b.has_rsn) {
            s->use_wpa2 = true;
            s->active_sec = WifiSec::kWpa2;
            s->pairwise_cipher = (b.rsn_pairwise != WifiCipher::kNone) ? b.rsn_pairwise : WifiCipher::kCcmp;
            s->group_cipher = (b.rsn_group != WifiCipher::kNone) ? b.rsn_group : s->pairwise_cipher;
            build_rsn_ie(s->group_cipher, s->pairwise_cipher, s->sec_ie, &s->sec_ie_len);
        } else {
            s->use_wpa2 = false;
            s->active_sec = WifiSec::kWpa;
            s->pairwise_cipher = (b.wpa_pairwise != WifiCipher::kNone) ? b.wpa_pairwise : WifiCipher::kTkip;
            s->group_cipher = (b.wpa_group != WifiCipher::kNone) ? b.wpa_group : WifiCipher::kTkip;
            build_wpa_ie(s->group_cipher, s->pairwise_cipher, s->sec_ie, &s->sec_ie_len);
        }
    }

    if (s->radio.fullmac) {
        s->ptk_fresh = false;
        s->last_error = nullptr;
        s->state = WifiState::kAssoc;
        s->state_deadline_ms = now_ms + kFullmacJoinMs;
        const FullmacJoin join{s->bssid, b.info.ssid, b.info.ssid_len, s->cur_freq_mhz, s->active_sec, s->pairwise_cipher,
                               s->group_cipher, s->sec_ie, s->sec_ie_len, s->wep_key, s->wep_key_len};
        if (!s->radio.fullmac->join(s->radio.ctx, join)) fail(s, "join");
        return;
    }
    if (s->radio.set_freq && !s->radio.set_freq(s->radio.ctx, s->cur_freq_mhz)) {
        s->state = WifiState::kError;
        s->last_error = "channel";
        return;
    }
    s->phy = s->radio.set_phy && (s->active_sec == WifiSec::kOpen ||
        (s->active_sec == WifiSec::kWpa2 && s->pairwise_cipher == WifiCipher::kCcmp)) ? b.phy : Phy::Legacy;
    if (s->phy > s->radio.max_phy) s->phy = s->radio.max_phy;
    s->channel = s->phy == Phy::Legacy ? Channel{} : b.channel;
    if (s->radio.limit_channel) s->radio.limit_channel(s->radio.ctx, s->cur_freq_mhz, s->channel);
    // VHT implies 80 MHz receive capability. If local restrictions rule
    // out the advertised block, join as HT on the permitted primary pair.
    if (b.channel.width == 80 && s->channel.width < 80 && s->phy == Phy::Vht) s->phy = Phy::Ht;
    if (s->radio.set_ofdm_rates) s->radio.set_ofdm_rates(s->radio.ctx, b.ofdm_rates);
    if (s->radio.set_bssid) s->radio.set_bssid(s->radio.ctx, s->bssid);
    if (s->radio.set_filter) s->radio.set_filter(s->radio.ctx, false);

    s->state = WifiState::kAuth;
    s->last_error = nullptr;
    s->state_deadline_ms = now_ms + kAuthTimeoutMs;
    send_auth(s, kAuthOpen, 1, nullptr, 0);
}

// The AP gives up soon when message 1 of the handshake is not answered.
bool can_handshake(WifiSta* s) { return s->target_auth != TargetAuth::kWpa || fill_random(s, s->snonce, 32); }

const BssEntry* find_best_bss(const WifiSta* s, const uint8_t* ssid, size_t ssid_len, uint32_t now_ms) {
    const BssEntry* best = nullptr;
    auto score = [&](const WifiBss& b) {
        // Prefer a strong 5 GHz AP when both bands have similar signal.
        const bool prefer = s->radio.prefer_5ghz && b.signal_dbm >= -67 && freq_to_band(b.freq_mhz) == WifiBand::k5Ghz;
        if (prefer && s->radio.prefer_strong_5ghz && b.signal_dbm >= -55) return 100 + b.signal_dbm;
        // At close range either band has ample signal. Avoid letting a
        // few dB of additional 2.4 GHz power hide the VHT-capable band.
        return b.signal_dbm + (prefer ? (b.signal_dbm >= -50 ? 15 : 6) : 0);
    };
    for (size_t i = 0; i < s->bss_count; ++i) {
        const BssEntry& b = s->bss[i];
        if (b.info.ssid_len != ssid_len) continue;
        if (__builtin_memcmp(b.info.ssid, ssid, ssid_len) != 0) continue;
        if (s->radio.passive_scan && now_ms - b.last_seen_ms > 30000) continue;
        if (s->radio.ofdm_only && !b.ofdm_rates) continue;
        if (s->radio.prefer_5ghz) {
            // A band preference must not select a different security mode.
            const auto auth = (b.has_wpa || b.has_rsn) ? TargetAuth::kWpa :
                              b.info.secure ? TargetAuth::kWep : TargetAuth::kOpen;
            if (auth != s->target_auth) continue;
        }
        if (!best || score(b.info) > score(best->info)) best = &b;
    }
    return best;
}

// `f` are the elements of a beacon or probe response that was received on `heard_mhz`.
void store_bss(WifiSta* s, const uint8_t bssid[6], uint16_t cap, uint16_t heard_mhz, const uint8_t* f, size_t len,
               int16_t rssi_dbm, uint32_t now_ms) {

    // Update RSSI if this is our associated AP
    if (s->state == WifiState::kConnected && __builtin_memcmp(bssid, s->bssid, 6) == 0) {
        s->rssi_dbm = rssi_dbm;
    }

    uint8_t ssid[32]{};
    uint8_t ssid_len = 0;
    uint8_t ds_ch = 0, ofdm_rates = 0;
    bool has_rsn = false, has_wpa = false;
    WifiCipher rsn_pw = WifiCipher::kNone, rsn_grp = WifiCipher::kNone;
    WifiCipher wpa_pw = WifiCipher::kNone, wpa_grp = WifiCipher::kNone;

    size_t pos = 0;
    while (pos + 2 <= len) {
        const uint8_t id = f[pos];
        const uint8_t ilen = f[pos + 1];
        if (pos + 2u + ilen > len) break;
        const uint8_t* body = f + pos + 2;
        if (id == kIeSsid && ilen <= 32) {
            ssid_len = ilen;
            if (ilen) __builtin_memcpy(ssid, body, ilen);
        } else if (id == kIeSuppRates || id == kIeExtSuppRates) {
            constexpr uint8_t rates[] = {12, 18, 24, 36, 48, 72, 96, 108}; // half-Mbps units
            for (unsigned i = 0; i < ilen; ++i)
                for (unsigned j = 0; j < sizeof(rates); ++j)
                    if ((body[i] & 0x7f) == rates[j]) ofdm_rates |= 1u << j;
        } else if (id == kIeDsParamSet && ilen == 1) {
            ds_ch = body[0];
        } else if (id == kIeRsn && ilen >= 6) {
            has_rsn = true;
            parse_rsn_or_wpa(body, ilen, kRsnOui, &rsn_grp, &rsn_pw);
        } else if (id == kIeVendor && ilen >= 10 && __builtin_memcmp(body, kWpaOui, 4) == 0) {
            has_wpa = true;
            parse_rsn_or_wpa(body + 4, ilen - 4u, kWpaOui, &wpa_grp, &wpa_pw);
        }
        pos += 2u + ilen;
    }

    // Do not use an adjacent channel's weak copy of a beacon to authorize
    // a passive join or overwrite the AP's on-channel signal measurement.
    if (s->radio.passive_scan && ds_ch && ds_ch != freq_to_channel(heard_mhz)) return;

    // Find existing entry by BSSID or allocate/replace weakest
    size_t idx = s->bss_count;
    for (size_t i = 0; i < s->bss_count; ++i) {
        if (__builtin_memcmp(s->bss[i].info.bssid, bssid, 6) == 0) {
            idx = i;
            break;
        }
    }
    if (idx == s->bss_count) {
        if (s->bss_count < kMaxBss) {
            idx = s->bss_count++;
        } else {
            // Replace weakest signal entry
            size_t worst = 0;
            for (size_t i = 1; i < kMaxBss; ++i) {
                if (s->bss[i].info.signal_dbm < s->bss[worst].info.signal_dbm) worst = i;
            }
            if (rssi_dbm <= s->bss[worst].info.signal_dbm) return;
            idx = worst;
        }
        s->bss[idx] = BssEntry{};
        __builtin_memcpy(s->bss[idx].info.bssid, bssid, 6);
    }

    BssEntry& e = s->bss[idx];
    if (ssid_len > 0) {
        e.info.ssid_len = ssid_len;
        __builtin_memcpy(e.info.ssid, ssid, ssid_len);
    }
    const uint16_t freq = ds_ch ? channel_to_freq(ds_ch, freq_to_band(heard_mhz)) : heard_mhz;
    if (s->radio.set_phy) e.phy = peer_phy(f, len, freq, e.channel);
    e.ofdm_rates = ofdm_rates;
    e.info.freq_mhz = freq ? freq : heard_mhz;
    e.info.channel = ds_ch ? ds_ch : freq_to_channel(e.info.freq_mhz);
    e.info.signal_dbm = rssi_dbm;
    e.has_rsn = has_rsn;
    e.has_wpa = has_wpa;
    e.rsn_pairwise = rsn_pw;
    e.rsn_group = rsn_grp;
    e.wpa_pairwise = wpa_pw;
    e.wpa_group = wpa_grp;
    e.last_seen_ms = now_ms;

    if (has_rsn && has_wpa) {
        e.info.sec = WifiSec::kWpaWpa2;
        e.info.cipher = (rsn_pw != WifiCipher::kNone) ? rsn_pw : WifiCipher::kCcmp;
        e.info.secure = true;
    } else if (has_rsn) {
        e.info.sec = WifiSec::kWpa2;
        e.info.cipher = (rsn_pw != WifiCipher::kNone) ? rsn_pw : WifiCipher::kCcmp;
        e.info.secure = true;
    } else if (has_wpa) {
        e.info.sec = WifiSec::kWpa;
        e.info.cipher = (wpa_pw != WifiCipher::kNone) ? wpa_pw : WifiCipher::kTkip;
        e.info.secure = true;
    } else if (cap & kCapPrivacy) {
        e.info.sec = WifiSec::kWep;
        e.info.cipher = WifiCipher::kWep104;
        e.info.secure = true;
    } else {
        e.info.sec = WifiSec::kOpen;
        e.info.cipher = WifiCipher::kNone;
        e.info.secure = false;
    }
}

void handle_beacon_or_probe(WifiSta* s, const uint8_t* f, size_t len, int16_t rssi_dbm, uint32_t now_ms) {
    if (len < 24u + 12u) return;
    store_bss(s, f + 16, rd_le16(f + 24 + 10), s->cur_freq_mhz, f + 36, len - 36, rssi_dbm, now_ms);
}

void handle_data(WifiSta*, const uint8_t*, size_t, uint32_t, bool);

// Sequence numbers are 12-bit. Release holes on a window move, then drain
// contiguous MPDUs in sequence order before the normal CCMP replay checks.
void ba_advance(WifiSta* s, unsigned count, uint32_t now) {
    auto& ba = *s->radio.ba;
    while (count || ba.slot(ba.head).len) {
        auto& slot = ba.slot(ba.head);
        if (slot.len) {
            handle_data(s, slot.data, slot.len, now, slot.ccmp_verified);
            slot.len = 0;
        }
        ba.head = (ba.head + 1) & 4095;
        if (count) --count;
    }
}

void ba_stop(WifiSta* s, bool tx) {
    auto& ba = *s->radio.ba;
    bool& active = tx ? ba.tx : ba.rx;
    if (active) s->radio.configure_ba(s->radio.ctx, tx, 0, 0);
    active = false;
    if (tx) ba.pending = ba.tx_amsdu = false;
    else ba.clear_rx();
}

void ba_reset(WifiSta* s) {
    if (!s->radio.ba) return;
    ba_stop(s, true);
    ba_stop(s, false);
    s->radio.ba->requested = false;
}

bool ba_action(WifiSta* s, uint8_t action, uint8_t token, uint16_t status, uint16_t params) {
    uint8_t f[33]{};
    build_mgmt_hdr(s, f, 0xd0, s->bssid, s->bssid);
    f[24] = 3;
    f[25] = action;
    f[26] = token;
    if (!action) {
        wr_le16(f + 27, params);
        wr_le16(f + 31, s->qos_seq << 4);
    } else if (action == 1) {
        wr_le16(f + 27, status);
        wr_le16(f + 29, params);
    } else {
        wr_le16(f + 26, params);
        wr_le16(f + 28, status);
    }
    if (!s->radio.tx_80211(s->radio.ctx, f, action == 2 ? 30 : 33, true)) return false;
    ++s->tx_mgmt;
    return true;
}

void ba_receive(WifiSta* s, const uint8_t* f, size_t len, uint32_t now) {
    auto& ba = *s->radio.ba;
    if (len < 30 || f[24] != 3 || __builtin_memcmp(f + 10, s->bssid, 6)) return;
    if (f[25] == 2) {
        const unsigned params = rd_le16(f + 26);
        if (!(params >> 12)) ba_stop(s, !(params & 0x800));
        return;
    }
    if (len < 33 || f[25] > 1) return;
    const unsigned params = rd_le16(f + (f[25] ? 29 : 27));
    const unsigned tid = (params >> 2) & 15;
    const unsigned size = params >> 6;
    if (!f[25]) {
        const unsigned limit = ba.capacity();
        const unsigned win = size && size < limit ? size : limit;
        bool accept = false;
        if (!tid && (params & 2) && !(rd_le16(f + 31) & 15)) {
            ba_stop(s, false);
            ba.rx_window = win;
            ba.head = rd_le16(f + 31) >> 4;
            accept = ba.rx = s->radio.configure_ba(s->radio.ctx, false, ba.head, win);
        }
        if (!ba_action(s, 1, f[26], accept ? 0 : 37, (win << 6) | (tid << 2) | 2) && accept)
            ba_stop(s, false);
    } else if (ba.pending && !tid && f[26] == ba.token && !time_due(now, ba.deadline)) {
        ba.pending = false;
        if (rd_le16(f + 27)) return;
        if ((params & 2) && size >= 2 && !rd_le16(f + 31))
            ba.tx = s->radio.configure_ba(s->radio.ctx, true, s->qos_seq & 4095, size < ba.tx_window ? size : ba.tx_window);
        ba.tx_amsdu = ba.tx && (params & 1);
        if (!ba.tx) ba_action(s, 2, 0, 37, 0x800);
    }
}

void handle_mgmt(WifiSta* s, const uint8_t* f, size_t len, int16_t rssi_dbm, uint32_t now_ms) {
    if (len < 24) return;
    ++s->rx_mgmt;
    const uint16_t fc = rd_le16(f);
    const uint16_t subtype = fc & kFcSubtypeMask;
    if (subtype == kFcBeacon || subtype == kFcProbeResp) {
        if (!s->radio.passive_scan || subtype == kFcBeacon) handle_beacon_or_probe(s, f, len, rssi_dbm, now_ms);
        return;
    }
    // Remaining management frames must be addressed to us from our target BSSID
    if (__builtin_memcmp(f + 4, s->radio.mac, 6) != 0) return;
    if (__builtin_memcmp(f + 16, s->bssid, 6) != 0) return;

    if (subtype == 0xd0 && s->radio.ba && s->phy != Phy::Legacy && s->state == WifiState::kConnected) {
        ba_receive(s, f, len, now_ms);
        return;
    }
    if (subtype == kFcAuth && s->state == WifiState::kAuth && len >= 30) {
        const uint16_t alg = rd_le16(f + 24);
        const uint16_t seq = rd_le16(f + 26);
        const uint16_t status = rd_le16(f + 28);
        if (status != 0) {
            // If WEP Open System rejected with unsupported algorithm (13), try Shared Key
            if (s->active_sec == WifiSec::kWep && alg == kAuthOpen && !s->wep_shared_key) {
                s->wep_shared_key = true;
                s->state_deadline_ms = now_ms + kAuthTimeoutMs;
                send_auth(s, kAuthSharedKey, 1, nullptr, 0);
                return;
            }
            s->last_error = "auth_failed";
            s->state = WifiState::kError;
            return;
        }
        if (alg == kAuthSharedKey && seq == 2 && len >= 32 && f[30] == kIeChallenge) {
            const uint8_t clen = f[31];
            if (32u + clen <= len) {
                s->state_deadline_ms = now_ms + kAuthTimeoutMs;
                send_auth(s, kAuthSharedKey, 3, f + 32, clen);
            }
            return;
        }
        // Auth succeeded -> send Association Request
        s->state = WifiState::kAssoc;
        s->retries = 0;
        s->state_deadline_ms = now_ms + kAssocTimeoutMs;
        send_assoc_req(s);
    } else if ((subtype == kFcAssocResp || subtype == kFcReassocResp) && s->state == WifiState::kAssoc && len >= 30) {
        const uint16_t status = rd_le16(f + 26);
        if (status != 0) {
            s->last_error = "assoc_failed";
            s->state = WifiState::kError;
            return;
        }
        // DVM commits the association ID and negotiated PHY in the same RXON.
        s->assoc_id = rd_le16(f + 28) & 0x3FFFu;
        if (s->radio.set_aid) s->radio.set_aid(s->radio.ctx, s->assoc_id);
        if (s->radio.set_phy) {
            Channel accepted{};
            const auto reply = peer_phy(f + 30, len - 30, s->cur_freq_mhz, accepted);
            if (reply < s->phy) s->phy = reply;
            auto& ch = s->channel;
            if (ch.vht_ampdu_exponent > accepted.vht_ampdu_exponent) ch.vht_ampdu_exponent = accepted.vht_ampdu_exponent;
            if (accepted.streams < ch.streams) ch.streams = accepted.streams;
            for (unsigned i = 0; i < 2; ++i)
                if (ch.vht_mcs[i] > accepted.vht_mcs[i]) ch.vht_mcs[i] = accepted.vht_mcs[i];
            ch.sgi80 &= accepted.sgi80;
            ch.short_gi40 &= accepted.short_gi40;
            ch.ldpc &= accepted.ldpc;
            if (accepted.width < ch.width) ch.width = accepted.width;
            if (accepted.secondary != ch.secondary) ch.width = 20;
            ch.ampdu_exponent = accepted.ampdu_exponent;
            ch.mpdu_spacing = accepted.mpdu_spacing;
            if (ch.width == 80 && accepted.center80 != ch.center80) ch.width = 40;
            ch.large_mpdu = ch.large_mpdu && accepted.large_mpdu && s->phy == Phy::Vht && s->radio.large_amsdu_tx;
            if (!s->radio.set_phy(s->radio.ctx, s->phy, ch)) {
                s->state = WifiState::kError;
                s->last_error = "phy";
                return;
            }
        }
        if (s->active_sec == WifiSec::kOpen || s->active_sec == WifiSec::kWep) {
            s->state = WifiState::kConnected;
            s->last_error = nullptr;
        } else {
            s->state = WifiState::kHandshake;
            s->state_deadline_ms = now_ms + kEapolTimeoutMs;
        }
    } else if (subtype == kFcDeauth || subtype == kFcDisassoc) {
        // A reason-8 disassociation can finish the previous session while
        // the new authentication is pending. Keep its bounded retry timer.
        if (s->state == WifiState::kAuth && subtype == kFcDisassoc &&
            len >= 26 && rd_le16(f + 24) == 8) return;
        if (s->state == WifiState::kConnected || s->state == WifiState::kHandshake ||
            s->state == WifiState::kAssoc || s->state == WifiState::kAuth) {
            s->ptk_valid = false;
            s->gtk_valid = false;
            ba_reset(s);
            s->last_error = "deauth";
            s->state = WifiState::kError;
        }
    }
}

// Stage the entire aggregate before publishing any slots. Reject nested
// control traffic, foreign destinations and an LLC header posing as a DA.
void receive_amsdu(WifiSta* s, const uint8_t* p, size_t left) {
    if (!left || left > kAmsduMax) return;
    uint8_t tail = s->eth_rx_tail;
    while (left) {
        if (left < 22 || __builtin_memcmp(p, kLlcSnapHdr, 6) == 0 ||
            __builtin_memcmp(p, s->radio.mac, 6) || (p[6] & 1)) return;
        const unsigned n = rd_be16(p + 12);
        if (n < 8 || n > left - 14 || rd_be16(p + 20) == kEtherTypeEapol) return;
        const uint8_t next = (tail + 1) & (s->rx_slots() - 1);
        if (next == s->eth_rx_head) return;
        const size_t len = WifiSta::llc_to_eth(p, p + 6, p + 14, n, s->rx_buffer(tail), kEthMaxFrame, nullptr);
        if (!len) return;
        s->eth_rx_len[tail] = len;
        tail = next;
        if (left == n + 14) break;
        const unsigned span = (n + 17) & ~3u;
        if (span >= left) return;
        left -= span;
        p += span;
    }
    s->eth_rx_tail = tail;
    ++s->rx_amsdu;
}

void handle_data(WifiSta* s, const uint8_t* f, size_t len, uint32_t now_ms, bool verified) {
    if (s->state != WifiState::kConnected && s->state != WifiState::kHandshake) return;
    if (len < 24) return;
    const uint16_t fc = rd_le16(f);
    const uint16_t subtype = fc & kFcSubtypeMask;
    if (subtype == kFcNullData || subtype == kFcQosNull) return;
    // Infrastructure STA receives FromDS=1, ToDS=0: A1=DA, A2=BSSID, A3=SA
    if ((fc & (kFcToDs | kFcFromDs)) != kFcFromDs) return;
    if (__builtin_memcmp(f + 10, s->bssid, 6) != 0) return;

    const uint8_t* da = f + 4;
    const uint8_t* sa = f + 16;
    const bool is_group = (da[0] & 1u) != 0;
    if (!is_group && __builtin_memcmp(da, s->radio.mac, 6) != 0) return;
    const bool echo = is_group && __builtin_memcmp(sa, s->radio.mac, 6) == 0; // our own frame, sent on by the access point

    const size_t hdr_len = ieee80211_hdr_len(fc);
    if (len <= hdr_len) return;

    const uint8_t* body = f + hdr_len;
    size_t body_len = len - hdr_len;
    uint8_t plain_buf[kAmsduMax + 16];
    const uint8_t* plain = body;
    size_t plain_len = body_len;

    if (verified) {
        if (!(fc & kFcProtected) || s->active_sec == WifiSec::kWep) return;
        if (is_group && !s->radio.set_group_ccmp) return;
        if ((is_group ? s->group_cipher : s->pairwise_cipher) != WifiCipher::kCcmp) return;
    }
    if (fc & kFcProtected) {
        if (body_len > sizeof(plain_buf)) return;
        const bool is_qos = (fc & 0x0080u) != 0;
        const uint8_t prio = is_qos ? static_cast<uint8_t>(f[24] & 0x0Fu) : 0u;

        if (s->active_sec == WifiSec::kWep) {
            plain_len = wep_decrypt(s->wep_key, s->wep_key_len, body, body_len, plain_buf);
        } else {
            const WifiCipher cipher = is_group ? s->group_cipher : s->pairwise_cipher;
            const bool have_key = is_group ? s->gtk_valid : s->ptk_valid;
            if (!have_key) return;
            uint64_t pn = 0;
            uint8_t kid = 0;
            if (cipher == WifiCipher::kCcmp) {
                const uint8_t* tk = is_group ? s->gtk : (s->ptk + 32);
                if (verified) {
                    const unsigned overhead = !is_group && s->radio.rx_mic_stripped ? 8u : 16u;
                    const unsigned control = 0x20u | (is_group ? s->gtk_id << 6 : 0u);
                    if (body_len <= overhead || body[2] || body[3] != control) return;
                    pn = ccmp_pn(body);
                    plain = body + 8;
                    plain_len = body_len - overhead;
                } else {
                    plain_len = ccmp_decrypt_frame(tk, f, hdr_len, body, body_len, plain_buf, &pn, &kid);
                }
            } else if (cipher == WifiCipher::kTkip) {
                const uint8_t* tk = is_group ? s->gtk : (s->ptk + 32);
                // PTK[48..55] = AP->STA RX Michael MIC key; GTK[16..23] = group RX MIC key
                const uint8_t* mkey = is_group ? (s->gtk + 16) : (s->ptk + 48);
                plain_len = tkip_decrypt_frame(tk, mkey, f + 10, da, sa, prio, body, body_len, plain_buf, &pn, &kid);
            } else {
                plain_len = 0;
            }
            if (plain_len > 0) {
                // Replay protection (per-TID for unicast QoS/non-QoS per IEEE 802.11i)
                if (is_group) {
                    if (s->rx_pn_group_init && pn <= s->rx_pn_group) {
                        ++s->rx_group_pn;
                        ++s->rx_crypto_err;
                        return;
                    }
                    s->rx_pn_group = pn;
                    ++s->rx_group_ok;
                    s->rx_pn_group_init = true;
                } else {
                    const uint8_t tid = static_cast<uint8_t>(prio & 0x0Fu);
                    const uint16_t bit = static_cast<uint16_t>(1u << tid);
                    if ((s->rx_pn_unicast_init_mask & bit) != 0 && pn <= s->rx_pn_unicast[tid]) {
                        ++s->rx_unicast_pn;
                        ++s->rx_crypto_err;
                        return;
                    }
                    s->rx_pn_unicast[tid] = pn;
                    s->rx_pn_unicast_init_mask |= bit;
                }
            }
        }
        if (plain_len == 0) {
            if (is_group) ++s->rx_group_invalid;
            else ++s->rx_unicast_invalid;
            ++s->rx_crypto_err;
            return;
        }
        if (!verified) plain = plain_buf;
    }

    if (subtype == kFcQosData && (f[24] & 0x80)) {
        if (s->phy == Phy::Legacy || s->state != WifiState::kConnected || is_group ||
            (fc & kFcMoreFrag) || (f[22] & 15) || (s->active_sec != WifiSec::kOpen && !(fc & kFcProtected))) return;
        receive_amsdu(s, plain, plain_len);
        return;
    }
    // Check LLC/SNAP header
    if (plain_len < 8u || __builtin_memcmp(plain, kLlcSnapHdr, 6) != 0) return;
    const uint16_t ethertype = rd_be16(plain + 6);
    if (ethertype == kEtherTypeEapol) {
        handle_eapol(s, plain + 8, plain_len - 8u, (fc & kFcProtected) != 0, now_ms);
        return;
    }

    // Only deliver regular data frames to the IP stack once authorized (Connected)
    if (s->state != WifiState::kConnected || echo) return;
    // Drop unencrypted data frames on a secured network
    if (s->active_sec != WifiSec::kOpen && !(fc & kFcProtected)) return;

    const uint8_t next_tail = static_cast<uint8_t>((s->eth_rx_tail + 1u) & (s->rx_slots() - 1u));
    if (next_tail == s->eth_rx_head) return; // queue full
    const size_t eth_len = WifiSta::llc_to_eth(da, sa, plain, plain_len, s->rx_buffer(s->eth_rx_tail), kEthMaxFrame, nullptr);
    if (!eth_len) return;
    s->eth_rx_len[s->eth_rx_tail] = static_cast<uint16_t>(eth_len);
    s->eth_rx_tail = next_tail;
    ++s->rx_frames;
}

} // namespace

// --- WifiSta public methods ---

void WifiSta::init(const WifiRadio& r, bool (*rng)(void*, uint8_t*, size_t), void* rctx) {
    radio = r;
    if (!radio.freqs || !radio.freq_count) {
        if (radio.caps & kWifiCap5Ghz) {
            radio.freqs = kDefaultDualFreqs;
            radio.freq_count = sizeof(kDefaultDualFreqs) / sizeof(kDefaultDualFreqs[0]);
        } else {
            radio.freqs = kDefault2GhzFreqs;
            radio.freq_count = sizeof(kDefault2GhzFreqs) / sizeof(kDefault2GhzFreqs[0]);
        }
    }
    rng_fn = rng;
    rng_ctx = rctx;
    cur_freq_mhz = radio.freqs[0];
    state = WifiState::kIdle;
    last_error = nullptr;
    radio_on = true;
}

int32_t WifiSta::start_scan(uint32_t now_ms) {
    if (!radio_on || recovering) return -1;
    if (state == WifiState::kConnected) return 0; // avoid interrupting active link unless disconnected first
    ba_reset(this);
    bss_count = 0;
    scan_idx = 0;
    state = WifiState::kScanning;
    last_error = nullptr;
    if (radio.freqs && radio.freq_count) cur_freq_mhz = radio.freqs[0];
    if (radio.fullmac) {
        scan_done = false;
        scan_next_ms = now_ms + kFullmacScanMs;
        if (radio.fullmac->scan(radio.ctx, target_ssid, pending_connect ? target_ssid_len : 0u)) return 0;
        pending_connect = false;
        last_error = "scan";
        state = WifiState::kError;
        return -1;
    }
    if (radio.set_bssid) radio.set_bssid(radio.ctx, kZeroMac);
    if (radio.set_filter) radio.set_filter(radio.ctx, true);
    if (radio.set_freq) radio.set_freq(radio.ctx, cur_freq_mhz);
    if (!radio.passive_scan) send_probe_req(this, pending_connect ? target_ssid : nullptr, pending_connect ? target_ssid_len : 0);
    scan_next_ms = now_ms + kScanDwellMs;
    return 0;
}

static void prepare_connect(WifiSta* s) {
    if (s->state == WifiState::kConnected || s->state == WifiState::kHandshake ||
        s->state == WifiState::kAssoc || s->state == WifiState::kAuth) {
        send_deauth(s, 3);
    }
    ba_reset(s);
    s->aggregate_len = s->subframes = 0;
    s->phy = Phy::Legacy;
    s->channel = {};
    s->state = WifiState::kIdle;
    s->last_error = nullptr;
    s->want_link = true;
    s->reconnect_armed = false;
    s->ptk_valid = false;
    s->gtk_valid = false;
    __builtin_memset(s->rx_pn_unicast, 0, sizeof(s->rx_pn_unicast));
    s->rx_pn_unicast_init_mask = 0;
    s->rx_pn_group = 0;
    s->rx_pn_group_init = false;
}

int32_t WifiSta::connect_open(const uint8_t* ssid, size_t ssid_len, uint32_t now_ms) {
    if (!radio_on || !ssid || !ssid_len || ssid_len > 32) return -1;
    prepare_connect(this);
    reconnects = 0;
    target_auth = TargetAuth::kOpen;
    target_ssid_len = static_cast<uint8_t>(ssid_len);
    __builtin_memcpy(target_ssid, ssid, ssid_len);
    have_pmk = false;
    wep_key_len = 0;
    if (const BssEntry* b = find_best_bss(this, ssid, ssid_len, now_ms)) {
        pending_connect = false;
        begin_connect_to_bss(this, *b, now_ms);
    } else {
        pending_connect = true;
        return start_scan(now_ms);
    }
    return 0;
}

int32_t WifiSta::connect_wep(const uint8_t* ssid, size_t ssid_len, const uint8_t* key, size_t key_len, uint32_t now_ms) {
    if (!radio_on || !ssid || !ssid_len || ssid_len > 32) return -1;
    if (!key || (key_len != 5 && key_len != 13)) return -1;
    prepare_connect(this);
    reconnects = 0;
    target_auth = TargetAuth::kWep;
    target_ssid_len = static_cast<uint8_t>(ssid_len);
    __builtin_memcpy(target_ssid, ssid, ssid_len);
    __builtin_memcpy(wep_key, key, key_len);
    wep_key_len = key_len;
    have_pmk = false;
    if (const BssEntry* b = find_best_bss(this, ssid, ssid_len, now_ms)) {
        pending_connect = false;
        begin_connect_to_bss(this, *b, now_ms);
    } else {
        pending_connect = true;
        return start_scan(now_ms);
    }
    return 0;
}

int32_t WifiSta::connect_wpa(const uint8_t* ssid, size_t ssid_len, const char* pass, size_t pass_len, uint32_t now_ms) {
    if (!radio_on || !ssid || !ssid_len || ssid_len > 32) return -1;
    if (!pass || pass_len < 8 || pass_len > 64) return -1;
    if (pass_len == 64) {
        if (!decode_hex(pass, 64, pmk, 32)) return -1;
    } else {
        crypto::pbkdf2<crypto::Sha1>(pmk, 32, pass, pass_len, ssid, ssid_len, 4096);
    }
    prepare_connect(this);
    reconnects = 0;
    target_auth = TargetAuth::kWpa;
    target_ssid_len = static_cast<uint8_t>(ssid_len);
    __builtin_memcpy(target_ssid, ssid, ssid_len);
    have_pmk = true;
    wep_key_len = 0;
    if (const BssEntry* b = find_best_bss(this, ssid, ssid_len, now_ms); b && can_handshake(this)) {
        pending_connect = false;
        begin_connect_to_bss(this, *b, now_ms);
    } else {
        pending_connect = true;
        return start_scan(now_ms);
    }
    return 0;
}

int32_t WifiSta::disconnect() {
    want_link = false;
    ba_reset(this);
    aggregate_len = subframes = 0;
    if (state == WifiState::kConnected || state == WifiState::kHandshake ||
        state == WifiState::kAssoc || state == WifiState::kAuth) {
        send_deauth(this, 3);
    }
    state = WifiState::kIdle;
    last_error = nullptr;
    pending_connect = false;
    ptk_valid = false;
    gtk_valid = false;
    __builtin_memset(bssid, 0, 6);
    if (radio.set_bssid) radio.set_bssid(radio.ctx, kZeroMac);
    return 0;
}

int32_t WifiSta::set_radio_on(bool on) {
    if (!on) {
        const bool want = want_link;
        disconnect();
        want_link = want; // resumes with the radio
        reconnects = 0;
    }
    radio_on = on;
    if (radio.set_radio) return radio.set_radio(radio.ctx, on) ? 0 : -1;
    return 0;
}

int32_t WifiSta::set_freq_mhz(uint16_t freq_mhz) {
    if (!radio.set_freq) return -1;
    if (!radio.set_freq(radio.ctx, freq_mhz)) return -1;
    cur_freq_mhz = freq_mhz;
    return 0;
}

// What follows on the last channel: the connection the scan was for. Returns the ms to wait.
uint32_t WifiSta::end_scan(uint32_t now_ms) {
    if (pending_connect && !can_handshake(this)) {
        last_error = "waiting for random numbers";
        scan_next_ms = now_ms + kRandomRetryMs;
        return kRandomRetryMs;
    }
    // Scan complete: park on ch 6 (2437 MHz) when idle instead of edge ch 13
    if (radio.set_filter) radio.set_filter(radio.ctx, false);
    if (pending_connect) {
        pending_connect = false;
        if (const BssEntry* b = find_best_bss(this, target_ssid, target_ssid_len, now_ms)) {
            begin_connect_to_bss(this, *b, now_ms);
            return radio.fullmac ? kFullmacJoinMs : kAuthTimeoutMs;
        }
        last_error = "no_ap";
        state = WifiState::kError;
        return 0;
    }
    if (radio.set_freq && radio.freq_count >= 6) {
        cur_freq_mhz = radio.freqs[5];
        radio.set_freq(radio.ctx, cur_freq_mhz);
    }
    state = WifiState::kIdle;
    return 0;
}

uint32_t WifiSta::tick_fullmac(uint32_t now_ms) {
    const uint32_t radio_ms = radio.fullmac->poll(radio.ctx, *this, now_ms);
    uint32_t own_ms = 0;
    if (state == WifiState::kScanning) {
        // after the end of the scan only the random numbers can hold up the connection
        if ((scan_done && last_error == nullptr) || time_due(now_ms, scan_next_ms)) own_ms = end_scan(now_ms);
        else own_ms = scan_next_ms - now_ms;
    } else if (state == WifiState::kAssoc || state == WifiState::kHandshake) {
        if (time_due(now_ms, state_deadline_ms)) fail(this, "timeout");
        else own_ms = state_deadline_ms - now_ms;
    }
    return !own_ms || (radio_ms && radio_ms < own_ms) ? radio_ms : own_ms;
}

// Asks an access point that went silent for a sign of life.
uint32_t WifiSta::supervise(uint32_t now_ms) {
    if (!radio.hears_beacons || state != WifiState::kConnected) return 0;
    const uint32_t due = heard_ms + kSilenceMs + unheard * kUnheardMs;
    if (!time_due(now_ms, due)) return due - now_ms;
    if (unheard == kMaxUnheard) {
        ptk_valid = gtk_valid = false;
        ba_reset(this);
        fail(this, "beacon_loss");
        return 0;
    }
    ++unheard;
    send_probe_req(this, target_ssid, target_ssid_len);
    return kUnheardMs;
}

// Looks for the network again after a failed or lost connection.
uint32_t WifiSta::reconnect(uint32_t now_ms) {
    if (state == WifiState::kConnected) reconnects = 0;
    if (!want_link || !auto_reconnect || !radio_on || (state != WifiState::kError && state != WifiState::kIdle)) {
        reconnect_armed = false;
        return 0;
    }
    if (!reconnect_armed) {
        reconnect_armed = true;
        const uint32_t wait = kReconnectMs << reconnects;
        reconnect_ms = now_ms + (wait < kReconnectMaxMs ? wait : kReconnectMaxMs);
        if (wait < kReconnectMaxMs) ++reconnects;
    }
    if (!time_due(now_ms, reconnect_ms)) return reconnect_ms - now_ms;
    reconnect_armed = false;
    prepare_connect(this);
    pending_connect = true;
    (void)start_scan(now_ms);
    return state == WifiState::kScanning ? kScanDwellMs : kReconnectMs;
}

uint32_t WifiSta::recover_radio(uint32_t now_ms, bool resume) {
    // Do not send deauth or DELBA to a stopped transport. Keep only
    // the join target and its credentials for a new authentication.
    if (resume || !recovering) {
        pending_connect = reconnect_armed = false;
        state = WifiState::kError;
        last_error = "firmware";
        bss_count = aggregate_len = subframes = 0;
        eth_rx_head = eth_rx_tail = 0;
        assoc_id = qos_seq = 0;
        active_sec = WifiSec::kOpen;
        pairwise_cipher = group_cipher = WifiCipher::kNone;
        phy = Phy::Legacy;
        channel = {};
        __builtin_memset(bssid, 0, sizeof(bssid));
        __builtin_memset(ptk, 0, sizeof(ptk));
        __builtin_memset(gtk, 0, sizeof(gtk));
        ptk_valid = ptk_fresh = gtk_valid = have_eapol_replay = false;
        rx_pn_unicast_init_mask = 0;
        rx_pn_group_init = false;
        if (radio.ba) {
            radio.ba->rx = radio.ba->tx = radio.ba->requested = radio.ba->pending = false;
            radio.ba->clear_rx();
        }
        recovering = true;
        recovery_at = now_ms + 100;
    }
    // Boot the transport immediately on D0, even if the last crash was
    // rate limited. A disabled radio stays disconnected via reconnect().
    if (resume) {
        recovery_attempts = reconnects = 0;
        recovery_at = now_ms;
    }
    if ((!radio_on && !resume) || !radio.restart) return 0;
    if (!time_due(now_ms, recovery_at)) return recovery_at - now_ms;
    // Rate limit failed boots and repeated crashes after a successful boot.
    if (!recovery_attempts || time_due(now_ms, recovery_window)) {
        recovery_window = now_ms + 60000;
        recovery_attempts = 0;
    }
    if (recovery_attempts >= 3) return recovery_window - now_ms;
    ++recovery_attempts;
    if (!radio.restart(radio)) {
        const uint32_t delay = 1000u << (recovery_attempts - 1);
        recovery_at = now_ms + delay;
        return delay;
    }
    recovering = false;
    state = WifiState::kIdle;
    last_error = nullptr;
    if (radio.freqs && radio.freq_count) cur_freq_mhz = radio.freqs[0];
    // Let the normal reconnect policy decide whether the user still
    // wants this network. The firmware restart already delayed the join.
    reconnect_armed = true;
    reconnect_ms = now_ms;
    return reconnect(now_ms);
}

uint32_t WifiSta::tick(uint32_t now_ms) {
    last_now_ms = now_ms;
    if (radio.failed && radio.failed(radio.ctx)) return recover_radio(now_ms);
    if (radio.maintain) radio.maintain(radio.ctx, now_ms);
    uint32_t next = radio.fullmac ? tick_fullmac(now_ms) : tick_radio(now_ms);
    auto sooner = [&](uint32_t ms) { if (ms && (!next || ms < next)) next = ms; };
    sooner(supervise(now_ms));
    sooner(reconnect(now_ms));
    if (radio.maintain) sooner(1000);
    return next;
}

uint32_t WifiSta::tick_radio(uint32_t now_ms) {
    poll_rx(now_ms);

    if (radio.ba && state == WifiState::kConnected && phy != Phy::Legacy) {
        auto& ba = *radio.ba;
        if (!ba.rx_only && !ba.requested) {
            ba.requested = true;
            if (!++ba.token) ++ba.token;
            // Request immediate BA and permission to send A-MSDUs (bit 0).
            ba.pending = ba_action(this, 0, ba.token, 0, (ba.tx_window << 6) | 3);
            ba.deadline = now_ms + 500;
        }
        if (ba.pending && time_due(now_ms, ba.deadline)) ba.pending = false;
        if (ba.rx) {
            for (unsigned i = 1; i < ba.rx_window; ++i) {
                auto& slot = ba.slot(ba.head + i);
                if (slot.len && time_due(now_ms, slot.arrival + 50)) {
                    ba_advance(this, i, now_ms);
                    break;
                }
            }
        }
        return ba.rx || ba.pending ? 10 : 0;
    }
    if (state == WifiState::kScanning) {
        if (!time_due(now_ms, scan_next_ms)) return scan_next_ms - now_ms;
        while (++scan_idx < radio.freq_count) {
            const uint16_t next_freq = radio.freqs[scan_idx];
            if (radio.set_freq && !radio.set_freq(radio.ctx, next_freq)) continue;
            cur_freq_mhz = next_freq;
            if (!radio.passive_scan) send_probe_req(this, pending_connect ? target_ssid : nullptr, pending_connect ? target_ssid_len : 0);
            scan_next_ms = now_ms + kScanDwellMs;
            return kScanDwellMs;
        }
        return end_scan(now_ms);
    }

    if (state == WifiState::kAuth) {
        if (!time_due(now_ms, state_deadline_ms)) return state_deadline_ms - now_ms;
        if (++retries <= kMaxMgmtRetries) {
            state_deadline_ms = now_ms + kAuthTimeoutMs;
            send_auth(this, wep_shared_key ? kAuthSharedKey : kAuthOpen, 1, nullptr, 0);
            return kAuthTimeoutMs;
        }
        last_error = "timeout";
        state = WifiState::kError;
        return 0;
    }

    if (state == WifiState::kAssoc) {
        if (!time_due(now_ms, state_deadline_ms)) return state_deadline_ms - now_ms;
        if (++retries <= kMaxMgmtRetries) {
            state_deadline_ms = now_ms + kAssocTimeoutMs;
            send_assoc_req(this);
            return kAssocTimeoutMs;
        }
        last_error = "timeout";
        state = WifiState::kError;
        return 0;
    }

    if (state == WifiState::kHandshake) {
        if (!time_due(now_ms, state_deadline_ms)) return state_deadline_ms - now_ms;
        last_error = "timeout";
        state = WifiState::kError;
        return 0;
    }

    return 0;
}

void WifiSta::poll_rx(uint32_t now_ms) {
    last_now_ms = now_ms;
    if (radio.fullmac) (void)radio.fullmac->poll(radio.ctx, *this, now_ms);
    if (!radio.rx_80211 || (radio.failed && radio.failed(radio.ctx))) return;
    for (uint32_t budget = 0; budget < 32u; ++budget) {
        // A missing MPDU can release a whole Block Ack window at once.
        const unsigned queued = (eth_rx_tail - eth_rx_head) & (rx_slots() - 1);
        const unsigned reserve = radio.ba && radio.ba->rx ? radio.ba->rx_window : 1;
        if (queued + reserve >= rx_slots()) break;
        const uint8_t* frame = nullptr;
        uint32_t len = 0, token = 0;
        int16_t rssi = -60;
        if (!radio.rx_80211(radio.ctx, &frame, &len, &rssi, &token)) break;
        if (frame && len >= 16) {
            const auto crypto = radio.rx_crypto ? radio.rx_crypto(radio.ctx, frame, len) : RxCrypto::Software;
            if (crypto != RxCrypto::Reject)
                rx_80211_frame(frame, len, rssi, now_ms, crypto == RxCrypto::CcmpVerified);
            else {
                ++rx_crypto_err;
                if (frame[4] & 1u) ++rx_group_invalid;
                else ++rx_unicast_invalid;
            }
        }
        if (radio.rx_repost) radio.rx_repost(radio.ctx, token);
    }
}

void WifiSta::fullmac_bss(const uint8_t id[6], uint16_t capability, uint16_t freq_mhz, const uint8_t* ies, size_t len, int16_t rssi) {
    store_bss(this, id, capability, freq_mhz, ies, len, rssi, last_now_ms);
}

void WifiSta::fullmac_joined() {
    if (state != WifiState::kAssoc) return;
    last_error = nullptr;
    const bool keys = active_sec != WifiSec::kOpen && active_sec != WifiSec::kWep;
    state = keys ? WifiState::kHandshake : WifiState::kConnected;
    state_deadline_ms = last_now_ms + kEapolTimeoutMs;
}

void WifiSta::fullmac_link_lost(const char* why) {
    if (state != WifiState::kAssoc && state != WifiState::kHandshake && state != WifiState::kConnected) return;
    ptk_valid = gtk_valid = ptk_fresh = false;
    last_error = why;
    state = WifiState::kError;
}

void WifiSta::fullmac_rx_eth(const uint8_t* frame, size_t len) {
    if (len < 14u || len > kEthMaxFrame) return;
    if (rd_be16(frame + 12) == kEtherTypeEapol) {
        if (__builtin_memcmp(frame, radio.mac, 6) != 0 || __builtin_memcmp(frame + 6, bssid, 6) != 0) return;
        // the first message can overtake the end of the association
        fullmac_joined();
        if (state == WifiState::kHandshake || state == WifiState::kConnected)
            handle_eapol(this, frame + 14, len - 14u, state == WifiState::kConnected, last_now_ms);
        return;
    }
    if (state != WifiState::kConnected || !fullmac_rx_room()) return;
    __builtin_memcpy(rx_buffer(eth_rx_tail), frame, len);
    eth_rx_len[eth_rx_tail] = static_cast<uint16_t>(len);
    eth_rx_tail = static_cast<uint8_t>((eth_rx_tail + 1u) & (rx_slots() - 1u));
    ++rx_frames;
}

void WifiSta::rx_80211_frame(const uint8_t* frame, size_t len, int16_t rssi_dbm, uint32_t now_ms, bool verified) {
    if (len < 16) return;
    if (!__builtin_memcmp(frame + 10, bssid, 6)) {
        heard_ms = now_ms;
        unheard = 0;
    }
    const uint16_t fc = rd_le16(frame);
    const uint16_t type = fc & kFcTypeMask;
    if (radio.ba && radio.ba->rx && state == WifiState::kConnected &&
        !__builtin_memcmp(frame + 4, radio.mac, 6) && !__builtin_memcmp(frame + 10, bssid, 6)) {
        auto& ba = *radio.ba;
        const bool bar = (fc & 0xfc) == 0x84 && len >= 20 && !(rd_le16(frame + 16) & 0xf002);
        const bool data = (fc & (kFcTypeMask | kFcSubtypeMask | kFcToDs | kFcFromDs)) ==
                          (kFcTypeData | kFcQosData | kFcFromDs) && len >= 26 && !(frame[24] & 15);
        if (data && ((fc & kFcMoreFrag) || (frame[22] & 15) ||
            (active_sec != WifiSec::kOpen && !(fc & kFcProtected)))) return;
        if (bar || data) {
            const unsigned seq = rd_le16(frame + (bar ? 18 : 22)) >> 4;
            const unsigned delta = (seq - ba.head) & 4095;
            if (delta >= 2048) return;
            if (bar) { ba_advance(this, delta, now_ms); return; }
            auto& slot = ba.slot(seq);
            if (len > sizeof(slot.data)) return;
            if (delta >= ba.rx_window) ba_advance(this, delta - ba.rx_window + 1, now_ms);
            if (slot.len) return;
            __builtin_memcpy(slot.data, frame, len);
            slot.len = len;
            slot.ccmp_verified = verified;
            slot.arrival = now_ms;
            ++ba.rx_frames;
            ba_advance(this, 0, now_ms);
            return;
        }
    }
    if (type == kFcTypeMgmt) {
        handle_mgmt(this, frame, len, rssi_dbm, now_ms);
    } else if (type == kFcTypeData) {
        handle_data(this, frame, len, now_ms, verified);
    }
}

size_t WifiSta::eth_to_80211_plain(const uint8_t* eth, size_t eth_len, uint8_t* llc_out, size_t max_out) {
    if (eth_len < 14u || (eth_len - 12u + 6u) > max_out) return 0;
    __builtin_memcpy(llc_out, kLlcSnapHdr, 6);
    __builtin_memcpy(llc_out + 6, eth + 12, eth_len - 12u); // EtherType + payload
    return 6u + (eth_len - 12u);
}

size_t WifiSta::llc_to_eth(const uint8_t da[6], const uint8_t sa[6], const uint8_t* llc, size_t llc_len,
                           uint8_t* eth_out, size_t max_out, uint16_t* ethertype_out) {
    if (llc_len < 8u || __builtin_memcmp(llc, kLlcSnapHdr, 6) != 0) return 0;
    const size_t eth_len = 12u + (llc_len - 6u);
    if (eth_len > max_out) return 0;
    if (ethertype_out) *ethertype_out = rd_be16(llc + 6);
    __builtin_memcpy(eth_out, da, 6);
    __builtin_memcpy(eth_out + 6, sa, 6);
    __builtin_memcpy(eth_out + 12, llc + 6, llc_len - 6u);
    return eth_len;
}

bool WifiSta::flush_tx() {
    if (!subframes) return true;
    const bool multi = subframes > 1;
    const size_t len = aggregate_len;
    aggregate_len = subframes = 0;
    if (state != WifiState::kConnected || phy == Phy::Legacy) return false;
    // A single MSDU uses the normal QoS header. Aggregates use the BSSID
    // in address 3 and carry each Ethernet DA/SA in a subframe header.
    const bool ok = send_data_80211(this, multi ? bssid : aggregate, radio.mac,
        aggregate + (multi ? 0 : 14), multi ? len : len - 14, active_sec != WifiSec::kOpen, multi);
    if (multi && ok) ++tx_amsdu;
    return ok;
}

bool WifiSta::tx_eth(const uint8_t* eth_frame, size_t len) {
    if (state != WifiState::kConnected || !eth_frame || len < 14u || len > 1518u) return false;
    if (radio.fullmac) {
        const bool sent = radio.fullmac->tx_eth(radio.ctx, eth_frame, len);
        if (sent) ++tx_frames;
        return sent;
    }
    // Keep small packets (including TCP ACKs) independent on the BA queue.
    const bool allow_amsdu = !radio.ba || !radio.ba->tx || (radio.ba->tx_amsdu && len >= 1024);
    if (allow_amsdu && phy != Phy::Legacy && !(eth_frame[0] & 1) && !__builtin_memcmp(eth_frame + 6, radio.mac, 6) &&
        rd_be16(eth_frame + 12) != kEtherTypeEapol) {
        const size_t limit = channel.large_mpdu ? kLargeAmsdu : kAmsduMax;
        size_t start = (aggregate_len + 3) & ~size_t{3};
        if (start + len + 8 > limit || subframes == 8) {
            if (!flush_tx()) return false;
            start = 0;
        }
        if (!subframes) aggregate_since = last_now_ms;
        __builtin_memset(aggregate + aggregate_len, 0, start - aggregate_len);
        uint8_t* dst = aggregate + start;
        __builtin_memcpy(dst, eth_frame, 12);
        const size_t n = eth_to_80211_plain(eth_frame, len, dst + 14, limit - start - 14);
        if (!n) return false;
        wr_be16(dst + 12, n);
        aggregate_len = start + 14 + n;
        ++subframes;
        return true;
    }
    if (!flush_tx()) return false;
    uint8_t llc[1536];
    const size_t llc_len = eth_to_80211_plain(eth_frame, len, llc, sizeof(llc));
    if (!llc_len) return false;
    const bool enc = (active_sec != WifiSec::kOpen);
    return send_data_80211(this, eth_frame, eth_frame + 6, llc, llc_len, enc);
}

bool WifiSta::rx_eth_pop(const volatile uint8_t** frame_out, uint32_t* len_out, uint32_t* token_out) {
    if (eth_rx_head == eth_rx_tail) return false;
    const uint8_t slot = eth_rx_head;
    eth_rx_head = static_cast<uint8_t>((eth_rx_head + 1u) & (rx_slots() - 1u));
    *frame_out = rx_buffer(slot);
    *len_out   = eth_rx_len[slot];
    *token_out = slot;
    return true;
}

void WifiSta::rx_eth_repost(uint32_t /*token*/) {
    // Slots are static ring buffers; nothing to return to hardware.
}

bool WifiSta::get_bss(uint32_t index, WifiBss* out) const {
    if (index >= bss_count || !out) return false;
    // Build sorted index list by signal_dbm descending (bss_count <= 32)
    uint8_t order[kMaxBss];
    for (size_t i = 0; i < bss_count; ++i) order[i] = static_cast<uint8_t>(i);
    for (size_t i = 1; i < bss_count; ++i) {
        const uint8_t key = order[i];
        size_t j = i;
        while (j > 0 && bss[order[j - 1]].info.signal_dbm < bss[key].info.signal_dbm) {
            order[j] = order[j - 1];
            --j;
        }
        order[j] = key;
    }
    *out = bss[order[index]].info;
    return true;
}

void WifiSta::get_status(WifiStatus* out) const {
    if (!out) return;
    *out = WifiStatus{};
    out->state = state;
    out->error = last_error ? last_error : "none";
    out->ssid_len = target_ssid_len;
    if (target_ssid_len) __builtin_memcpy(out->ssid, target_ssid, target_ssid_len);
    __builtin_memcpy(out->bssid, bssid, 6);
    out->freq_mhz = cur_freq_mhz;
    out->channel = freq_to_channel(cur_freq_mhz);
    out->rssi_dbm = radio.fullmac && state == WifiState::kConnected ? radio.fullmac->rssi(radio.ctx) : rssi_dbm;
    out->sec = active_sec;
    out->cipher = pairwise_cipher;
    out->tx_rate_mbps = (state == WifiState::kConnected) ? (radio.tx_rate ? radio.tx_rate(radio.ctx) : 54u) : 0u;
    out->radio_on = radio_on;
    out->auto_reconnect = auto_reconnect;
    out->tx_frames = tx_frames;
    out->rx_frames = rx_frames;
    out->tx_mgmt = tx_mgmt;
    out->rx_mgmt = rx_mgmt;
    out->tx_crypto_err = tx_crypto_err;
    out->rx_crypto_err = rx_crypto_err;
    out->rx_group_pn = rx_group_pn;
    out->rx_unicast_pn = rx_unicast_pn;
    out->rx_group_invalid = rx_group_invalid;
    out->rx_group_ok = rx_group_ok;
    out->rx_unicast_invalid = rx_unicast_invalid;
    out->hw_diag[0] = '\0';
    if (radio.set_phy && state == WifiState::kConnected) {
        char* p = out->hw_diag;
        const auto* end = p + sizeof(out->hw_diag) - 1;
        auto append = [&](const char* str) { while (*str && p < end) *p++ = *str++; };
        auto number = [&](uint32_t n) {
            char digits[10];
            unsigned size = 0;
            do { digits[size++] = '0' + n % 10; n /= 10; } while (n);
            while (size && p < end) *p++ = digits[--size];
        };
        append(phy == Phy::Vht ? "VHT" : phy == Phy::Ht ? "HT" : "legacy");
        if (phy != Phy::Legacy) {
            number(channel.width);
            append(" nss="); number(channel.streams);
        }
        if (channel.large_mpdu) append(" amsdu_max=7935");
        append(" tx_amsdu="); number(tx_amsdu);
        append(" rx_amsdu="); number(rx_amsdu);
        if (radio.ba) {
            append(" ba="); append(radio.ba->tx ? "T" : "-"); append(radio.ba->rx ? "R" : "-");
            append(" ampdu="); number(radio.ba->tx_batches);
            append(" ack="); number(radio.ba->notifications);
            append(" reorder="); number(radio.ba->rx_frames);
        }
        if (radio.diag) {
            char detail[sizeof(out->hw_diag)]{};
            radio.diag(radio.ctx, detail, sizeof(detail));
            append(" ");
            append(detail);
        }
        *p = 0;
    } else if (radio.diag) radio.diag(radio.ctx, out->hw_diag, sizeof(out->hw_diag));
}

const char* wifi_state_str(WifiState s) {
    switch (s) {
    case WifiState::kIdle:      return "idle";
    case WifiState::kScanning:  return "scanning";
    case WifiState::kAuth:      return "auth";
    case WifiState::kAssoc:     return "assoc";
    case WifiState::kHandshake: return "handshake";
    case WifiState::kConnected: return "connected";
    case WifiState::kError:     return "error";
    default:                    return "unknown";
    }
}

const char* wifi_sec_str(WifiSec s) {
    switch (s) {
    case WifiSec::kOpen:    return "open";
    case WifiSec::kWep:     return "wep";
    case WifiSec::kWpa:     return "wpa";
    case WifiSec::kWpa2:    return "wpa2";
    case WifiSec::kWpaWpa2: return "wpa/wpa2";
    default:                return "unknown";
    }
}

const char* wifi_cipher_str(WifiCipher c) {
    switch (c) {
    case WifiCipher::kNone:   return "none";
    case WifiCipher::kWep40:  return "wep40";
    case WifiCipher::kWep104: return "wep104";
    case WifiCipher::kTkip:   return "tkip";
    case WifiCipher::kCcmp:   return "ccmp";
    default:                  return "none";
    }
}

#ifndef KRNL_WIFI_HOST_TEST

namespace {

struct WifiNic {
    NicDev base{}; // MUST be first member for NicProbe/nic_free
    WifiSta sta{};
    abi::IoRing* ring = nullptr;
    int32_t rng_fd = -1;
};

uint32_t wifi_now_ms(abi::IoRing& ring) {
    const uint64_t us = usr::clock_us(ring);
    return us ? static_cast<uint32_t>(us / 1000u) : 0u;
}

bool wifi_rng(void* ctx, uint8_t* out, size_t len) {
    auto* w = static_cast<WifiNic*>(ctx);
    return w->ring && usr::try_random(*w->ring, w->rng_fd, out, len);
}

void wnic_tx_frame(NicDev* self, abi::IoRing& ring, const uint8_t* frame, size_t len) {
    auto* w = reinterpret_cast<WifiNic*>(self);
    w->ring = &ring;
    (void)w->sta.tx_eth(frame, len);
}

bool wnic_rx_has_pending(const NicDev* self) {
    auto* w = const_cast<WifiNic*>(reinterpret_cast<const WifiNic*>(self));
    if (w->sta.radio.rx_has_pending && w->sta.radio.rx_has_pending(w->sta.radio.ctx)) {
        w->sta.poll_rx(w->ring ? wifi_now_ms(*w->ring) : w->sta.last_now_ms);
    }
    return w->sta.rx_eth_has_pending();
}

bool wnic_rx_pop(NicDev* self, const volatile uint8_t** frame_out, uint32_t* len_out, uint32_t* token_out) {
    auto* w = reinterpret_cast<WifiNic*>(self);
    w->sta.poll_rx(w->ring ? wifi_now_ms(*w->ring) : w->sta.last_now_ms);
    return w->sta.rx_eth_pop(frame_out, len_out, token_out);
}

void wnic_rx_repost(NicDev* self, uint32_t token) {
    auto* w = reinterpret_cast<WifiNic*>(self);
    w->sta.rx_eth_repost(token);
}

void wnic_ack_irq(NicDev* self) {
    auto* w = reinterpret_cast<WifiNic*>(self);
    if (w->sta.radio.ack_irq) w->sta.radio.ack_irq(w->sta.radio.ctx);
}

void wnic_tx_poll(NicDev* self) {
    auto* w = reinterpret_cast<WifiNic*>(self);
    if (w->sta.radio.tx_poll) w->sta.radio.tx_poll(w->sta.radio.ctx);
}

bool wnic_link_up(NicDev* self) {
    auto* w = reinterpret_cast<WifiNic*>(self);
    return w->sta.link_up();
}

void wnic_stop(NicDev* self, abi::IoRing& ring) {
    (void)ring;
    auto* w = reinterpret_cast<WifiNic*>(self);
    w->sta.disconnect();
    if (w->sta.radio.stop) w->sta.radio.stop(w->sta.radio.ctx);
    if (w->sta.radio.destroy) w->sta.radio.destroy(w->sta.radio.ctx);
    w->sta.radio.ctx = nullptr;
}

int32_t wops_scan(NicDev* self, abi::IoRing& ring) {
    auto* w = reinterpret_cast<WifiNic*>(self);
    w->ring = &ring;
    return w->sta.start_scan(wifi_now_ms(ring)) == 0 ? abi::kErrOk : abi::kErrInval;
}

bool wops_bss(NicDev* self, uint32_t index, WifiBss* out) {
    auto* w = reinterpret_cast<WifiNic*>(self);
    return w->sta.get_bss(index, out);
}

int32_t wops_join(NicDev* self, abi::IoRing& ring, const uint8_t* ssid, size_t ssid_len,
                  const char* passphrase, size_t passphrase_len) {
    auto* w = reinterpret_cast<WifiNic*>(self);
    w->ring = &ring;
    const uint32_t now = wifi_now_ms(ring);
    const int32_t rc = (passphrase && passphrase_len > 0)
                           ? w->sta.connect_wpa(ssid, ssid_len, passphrase, passphrase_len, now)
                           : w->sta.connect_open(ssid, ssid_len, now);
    return rc == 0 ? abi::kErrOk : abi::kErrInval;
}

int32_t wops_join_wep(NicDev* self, abi::IoRing& ring, const uint8_t* ssid, size_t ssid_len,
                      const uint8_t* key, size_t key_len) {
    auto* w = reinterpret_cast<WifiNic*>(self);
    w->ring = &ring;
    return w->sta.connect_wep(ssid, ssid_len, key, key_len, wifi_now_ms(ring)) == 0 ? abi::kErrOk : abi::kErrInval;
}

int32_t wops_leave(NicDev* self, abi::IoRing& ring) {
    auto* w = reinterpret_cast<WifiNic*>(self);
    w->ring = &ring;
    return w->sta.disconnect() == 0 ? abi::kErrOk : abi::kErrInval;
}

int32_t wops_set_radio(NicDev* self, abi::IoRing& ring, bool on) {
    auto* w = reinterpret_cast<WifiNic*>(self);
    w->ring = &ring;
    return w->sta.set_radio_on(on) == 0 ? abi::kErrOk : abi::kErrInval;
}

int32_t wops_set_freq(NicDev* self, abi::IoRing& ring, uint16_t freq_mhz) {
    auto* w = reinterpret_cast<WifiNic*>(self);
    w->ring = &ring;
    return w->sta.set_freq_mhz(freq_mhz) == 0 ? abi::kErrOk : abi::kErrInval;
}

int32_t wops_set_auto_reconnect(NicDev* self, bool on) {
    auto* w = reinterpret_cast<WifiNic*>(self);
    w->sta.set_auto_reconnect(on);
    return abi::kErrOk;
}

bool wops_status(NicDev* self, WifiStatus* out) {
    auto* w = reinterpret_cast<WifiNic*>(self);
    w->sta.get_status(out);
    return true;
}

uint32_t wops_tick(NicDev* self, abi::IoRing& ring, uint32_t now_ms) {
    auto* w = reinterpret_cast<WifiNic*>(self);
    w->ring = &ring;
    const uint32_t next = w->sta.tick(now_ms);
    __builtin_memcpy(self->mac, w->sta.radio.mac, 6); // a fullmac radio knows it once its firmware runs
    return next;
}

constexpr WifiOps kWifiOps = {
    wops_scan,
    wops_bss,
    wops_join,
    wops_join_wep,
    wops_leave,
    wops_set_radio,
    wops_set_freq,
    wops_set_auto_reconnect,
    wops_status,
    wops_tick,
};

} // namespace

NicDev* wifi_create_nic(abi::IoRing& ring, const WifiRadio& radio) {
    NicProbe<WifiNic> probe(ring);
    if (!probe.dev) return nullptr;
    WifiNic* w = probe.dev;
    w->ring = &ring;
    w->sta.init(radio, wifi_rng, w);

    w->base.name = radio.name ? radio.name : "wifi";
    __builtin_memcpy(w->base.mac, radio.mac, 6);
    w->base.mtu = 1500;
    w->base.wifi = &kWifiOps;
    w->base.rx_ring_size = kEthRxSlots;
    w->base.tx_frame = wnic_tx_frame;
    if (radio.tx_pending) w->base.defer_bulk_ack = [](const NicDev* n) {
        const auto& r = reinterpret_cast<const WifiNic*>(n)->sta.radio;
        return r.ba && r.ba->rx && r.tx_pending(r.ctx);
    };
    if (radio.set_phy) w->base.tx_kick = [](NicDev* n) {
        auto& sta = reinterpret_cast<WifiNic*>(n)->sta;
        // While earlier frames are in flight, let the next completion or write
        // fill a partial bulk A-MSDU. Never hold small ACKs or an idle queue.
        if (sta.channel.large_mpdu && sta.aggregate_len >= 1024 && sta.aggregate_len + 1526 <= kLargeAmsdu &&
            sta.last_now_ms == sta.aggregate_since && sta.radio.tx_busy && sta.radio.tx_busy(sta.radio.ctx)) {
            // A deferred partial frame must not hold up already queued MPDUs.
            if (sta.radio.kick_ba) sta.radio.kick_ba(sta.radio.ctx);
            return;
        }
        (void)sta.flush_tx();
        if (sta.radio.kick_ba) sta.radio.kick_ba(sta.radio.ctx);
    };
    if (radio.tx_congested) w->base.tx_congested = [](const NicDev* n) {
        const auto& r = reinterpret_cast<const WifiNic*>(n)->sta.radio;
        return r.tx_congested(r.ctx);
    };
    w->base.rx_has_pending = wnic_rx_has_pending;
    w->base.rx_pop = wnic_rx_pop;
    w->base.rx_repost = wnic_rx_repost;
    w->base.ack_irq = wnic_ack_irq;
    w->base.tx_poll = wnic_tx_poll;
    w->base.link_up = wnic_link_up;
    w->base.stop = wnic_stop;
    if (radio.suspend && radio.restart) {
        w->base.suspend = [](NicDev* n, abi::IoRing&) {
            auto& hw = reinterpret_cast<WifiNic*>(n)->sta.radio;
            hw.suspend(hw.ctx);
        };
        w->base.resume = [](NicDev* n, abi::IoRing& ring) {
            auto& sta = reinterpret_cast<WifiNic*>(n)->sta;
            (void)sta.recover_radio(wifi_now_ms(ring), true);
            return !sta.recovering;
        };
    }
    if (radio.irq) (void)nic_claim_irq(&w->base, ring, radio.irq);
    return probe.done();
}

#endif // KRNL_WIFI_HOST_TEST

} // namespace net::wifi
