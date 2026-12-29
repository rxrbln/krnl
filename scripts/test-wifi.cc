// Host unit test for IEEE 802.11 Wi-Fi crypto, Auth/Assoc IEs, WPA2-PSK 4-way handshake, CCMP/WEP & LLC/SNAP data path
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

// Build & run:
//   mkdir -p objs && g++ -std=c++20 -O2 -Wall -Wextra -Werror -DKRNL_WIFI_HOST_TEST -Iinclude -Inet scripts/test-wifi.cc net/wifi/crypto.cc net/wifi/wifi.cc -o objs/test-wifi && objs/test-wifi

#include <cstdio>
#include <utility>
#include <cstdlib>
#include <cstring>
#include <vector>

#include "crypto/aes_modes.h"
#include "crypto/hmac.h"
#include "crypto/sha1.h"
#include "drivers/intel-wifi/rate_8265.h"
#include "wifi/crypto.h"
#include "wifi/ieee80211.h"
#include "wifi/wifi.h"

namespace {

using namespace net;
using namespace net::wifi;

int g_failed = 0;
int g_passed = 0;

#define CHECK(cond)                                                              \
    do {                                                                         \
        if (cond) {                                                              \
            ++g_passed;                                                          \
        } else {                                                                 \
            ++g_failed;                                                          \
            std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);          \
        }                                                                        \
    } while (0)

uint16_t rd_le16(const uint8_t* p) { return static_cast<uint16_t>(p[0] | (p[1] << 8)); }
void wr_le16(uint8_t* p, uint16_t v) { p[0] = static_cast<uint8_t>(v); p[1] = static_cast<uint8_t>(v >> 8); }
uint16_t rd_be16(const uint8_t* p) { return static_cast<uint16_t>((p[0] << 8) | p[1]); }
void wr_be16(uint8_t* p, uint16_t v) { p[0] = static_cast<uint8_t>(v >> 8); p[1] = static_cast<uint8_t>(v); }
void wr_be64(uint8_t* p, uint64_t v) {
    for (int i = 7; i >= 0; --i) { p[i] = static_cast<uint8_t>(v); v >>= 8; }
}

// A state of 0 stands for a kernel without a seed.
bool det_rng(void* ctx, uint8_t* out, size_t len) {
    uint32_t& x = *static_cast<uint32_t*>(ctx);
    if (!x) return false;
    while (len--) {
        x ^= x << 13;
        x ^= x >> 17;
        x ^= x << 5;
        *out++ = static_cast<uint8_t>(x >> 24);
    }
    return true;
}

// --- 1. Frame Protection (scripts/test-crypto.cc has the ciphers and hashes) ---

void test_frame_protection() {
    // CCMP encrypt/decrypt (non-QoS 24B and QoS 26B) + tamper detection
    const uint8_t tk[16] = {1,2,3,4,5,6,7,8,9,10,11,12,13,14,15,16};
    uint8_t hdr24[24]{};
    wr_le16(hdr24, kFcTypeData | kFcData | kFcToDs | kFcProtected);
    const uint8_t a1[6] = {0xaa, 0xbb, 0xcc, 0xdd, 0xee, 0x01};
    const uint8_t a2[6] = {0x00, 0x24, 0x2b, 0xf2, 0xf2, 0x95};
    const uint8_t a3[6] = {0xff, 0xff, 0xff, 0xff, 0xff, 0xff};
    std::memcpy(hdr24 + 4, a1, 6);
    std::memcpy(hdr24 + 10, a2, 6);
    std::memcpy(hdr24 + 16, a3, 6);
    wr_le16(hdr24 + 22, 0x0120);
    const uint8_t msg[32] = "Hello IEEE 802.11i CCMP world!!";
    uint8_t enc[64]{}, dec[64]{};
    size_t elen = ccmp_encrypt_frame(tk, 0, 0x123456789ABCu, hdr24, 24, msg, sizeof(msg), enc);
    CHECK(elen == 8 + sizeof(msg) + 8);
    uint64_t pn_out = 0;
    uint8_t kid_out = 99;
    size_t dlen = ccmp_decrypt_frame(tk, hdr24, 24, enc, elen, dec, &pn_out, &kid_out);
    CHECK(dlen == sizeof(msg));
    CHECK(pn_out == 0x123456789ABCu);
    CHECK(kid_out == 0);
    CHECK(std::memcmp(dec, msg, sizeof(msg)) == 0);
    enc[12] ^= 0x80; // flip ciphertext bit -> MIC must fail
    CHECK(ccmp_decrypt_frame(tk, hdr24, 24, enc, elen, dec, &pn_out, &kid_out) == 0);

    // QoS 26B CCMP
    uint8_t hdr26[26]{};
    std::memcpy(hdr26, hdr24, 24);
    wr_le16(hdr26, kFcTypeData | kFcQosData | kFcFromDs | kFcProtected);
    hdr26[24] = 6; // TID = 6
    hdr26[25] = 0;
    elen = ccmp_encrypt_frame(tk, 1, 42, hdr26, 26, msg, sizeof(msg), enc);
    CHECK(elen == 8 + sizeof(msg) + 8);
    dlen = ccmp_decrypt_frame(tk, hdr26, 26, enc, elen, dec, &pn_out, &kid_out);
    CHECK(dlen == sizeof(msg) && pn_out == 42 && kid_out == 1 && std::memcmp(dec, msg, sizeof(msg)) == 0);

    // WEP-40 & WEP-104 round-trip + tamper
    const uint8_t wep40[5] = {'1','2','3','4','5'};
    const uint8_t wep104[13] = {'0','1','2','3','4','5','6','7','8','9','a','b','c'};
    const uint8_t iv[3] = {0x11, 0x22, 0x33};
    elen = wep_encrypt(wep40, 5, 0, iv, msg, sizeof(msg), enc);
    CHECK(elen == 4 + sizeof(msg) + 4);
    dlen = wep_decrypt(wep40, 5, enc, elen, dec);
    CHECK(dlen == sizeof(msg) && std::memcmp(dec, msg, sizeof(msg)) == 0);
    enc[6] ^= 0x01;
    CHECK(wep_decrypt(wep40, 5, enc, elen, dec) == 0);

    elen = wep_encrypt(wep104, 13, 0, iv, msg, sizeof(msg), enc);
    dlen = wep_decrypt(wep104, 13, enc, elen, dec);
    CHECK(dlen == sizeof(msg) && std::memcmp(dec, msg, sizeof(msg)) == 0);

    // LLC/SNAP <-> Ethernet round-trip
    uint8_t eth[60]{};
    std::memcpy(eth, a1, 6);
    std::memcpy(eth + 6, a2, 6);
    wr_be16(eth + 12, 0x0806); // ARP
    for (size_t i = 14; i < 60; ++i) eth[i] = static_cast<uint8_t>(i);
    uint8_t llc[128]{}, eth2[128]{};
    size_t llc_len = WifiSta::eth_to_80211_plain(eth, 60, llc, sizeof(llc));
    CHECK(llc_len == 54);
    CHECK(std::memcmp(llc, kLlcSnapHdr, 6) == 0);
    CHECK(rd_be16(llc + 6) == 0x0806);
    uint16_t etype = 0;
    size_t eth2_len = WifiSta::llc_to_eth(a1, a2, llc, llc_len, eth2, sizeof(eth2), &etype);
    CHECK(eth2_len == 60 && etype == 0x0806 && std::memcmp(eth, eth2, 60) == 0);
}

// --- 2. Simulated Radio + Virtual AP Harness ---

struct Frame {
    std::vector<uint8_t> data;
    bool is_mgmt = false;
};

struct MockRadio {
    unsigned aid = 0;
    uint16_t cur_freq = 2412;
    uint8_t  bssid[6]{};
    bool     promisc_mgmt = false;
    MockRadio* replacement = nullptr;
    uint8_t  rates = 0;
    unsigned tx_window = 0;
    std::vector<Frame> tx_log;

    static bool set_freq(void* ctx, uint16_t f) { static_cast<MockRadio*>(ctx)->cur_freq = f; return true; }
    static void set_bssid(void* ctx, const uint8_t b[6]) { std::memcpy(static_cast<MockRadio*>(ctx)->bssid, b, 6); }
    static void set_filter(void* ctx, bool p) { static_cast<MockRadio*>(ctx)->promisc_mgmt = p; }
    static bool tx_80211(void* ctx, const uint8_t* frame, size_t len, bool is_mgmt) {
        auto* r = static_cast<MockRadio*>(ctx);
        r->tx_log.push_back(Frame{std::vector<uint8_t>(frame, frame + len), is_mgmt});
        return true;
    }
};

std::vector<uint8_t> make_beacon(const uint8_t bssid[6], const char* ssid, uint8_t ch, bool privacy, bool rsn_ccmp) {
    std::vector<uint8_t> f(36, 0);
    wr_le16(&f[0], kFcTypeMgmt | kFcBeacon);
    std::memset(&f[4], 0xFF, 6);
    std::memcpy(&f[10], bssid, 6);
    std::memcpy(&f[16], bssid, 6);
    uint16_t cap = kCapEss | (privacy ? kCapPrivacy : 0u);
    wr_le16(&f[34], cap);
    // SSID IE
    size_t slen = std::strlen(ssid);
    f.push_back(kIeSsid);
    f.push_back(static_cast<uint8_t>(slen));
    f.insert(f.end(), ssid, ssid + slen);
    // DS Param Set
    f.push_back(kIeDsParamSet);
    f.push_back(1);
    f.push_back(ch);
    if (rsn_ccmp) {
        const uint8_t rsn[22] = {
            kIeRsn, 20, 1, 0,
            0x00, 0x0F, 0xAC, kCipherCcmp, // group
            1, 0,
            0x00, 0x0F, 0xAC, kCipherCcmp, // pairwise
            1, 0,
            0x00, 0x0F, 0xAC, kAkmPsk,     // AKM PSK
            0, 0
        };
        f.insert(f.end(), rsn, rsn + sizeof(rsn));
    }
    return f;
}

std::vector<uint8_t> make_auth_resp(const uint8_t bssid[6], const uint8_t sta_mac[6],
                                    uint16_t alg, uint16_t seq, uint16_t status,
                                    const uint8_t* chal = nullptr, size_t chal_len = 0) {
    std::vector<uint8_t> f(30, 0);
    wr_le16(&f[0], kFcTypeMgmt | kFcAuth);
    std::memcpy(&f[4], sta_mac, 6);
    std::memcpy(&f[10], bssid, 6);
    std::memcpy(&f[16], bssid, 6);
    wr_le16(&f[24], alg);
    wr_le16(&f[26], seq);
    wr_le16(&f[28], status);
    if (chal && chal_len) {
        f.push_back(kIeChallenge);
        f.push_back(static_cast<uint8_t>(chal_len));
        f.insert(f.end(), chal, chal + chal_len);
    }
    return f;
}

std::vector<uint8_t> make_assoc_resp(const uint8_t bssid[6], const uint8_t sta_mac[6], uint16_t status, uint16_t aid) {
    std::vector<uint8_t> f(30, 0);
    wr_le16(&f[0], kFcTypeMgmt | kFcAssocResp);
    std::memcpy(&f[4], sta_mac, 6);
    std::memcpy(&f[10], bssid, 6);
    std::memcpy(&f[16], bssid, 6);
    wr_le16(&f[24], kCapEss);
    wr_le16(&f[26], status);
    wr_le16(&f[28], static_cast<uint16_t>(0xC000u | (aid & 0x3FFFu)));
    return f;
}

std::vector<uint8_t> make_ap_data_plain(const uint8_t bssid[6], const uint8_t da[6], const uint8_t sa[6],
                                        const uint8_t* llc, size_t llc_len, bool qos = false, uint8_t tid = 0) {
    const size_t hlen = qos ? 26u : 24u;
    std::vector<uint8_t> f(hlen + llc_len, 0);
    wr_le16(&f[0], static_cast<uint16_t>(kFcTypeData | (qos ? kFcQosData : kFcData) | kFcFromDs));
    std::memcpy(&f[4], da, 6);
    std::memcpy(&f[10], bssid, 6);
    std::memcpy(&f[16], sa, 6);
    if (qos) f[24] = tid & 0x0Fu;
    std::memcpy(&f[hlen], llc, llc_len);
    return f;
}

std::vector<uint8_t> make_ap_data_ccmp(const uint8_t bssid[6], const uint8_t da[6], const uint8_t sa[6],
                                       const uint8_t tk[16], uint8_t key_id, uint64_t pn,
                                       const uint8_t* llc, size_t llc_len, bool qos = false, uint8_t tid = 0) {
    const size_t hlen = qos ? 26u : 24u;
    std::vector<uint8_t> f(hlen + 8u + llc_len + 8u, 0);
    wr_le16(&f[0], static_cast<uint16_t>(kFcTypeData | (qos ? kFcQosData : kFcData) | kFcFromDs | kFcProtected));
    std::memcpy(&f[4], da, 6);
    std::memcpy(&f[10], bssid, 6);
    std::memcpy(&f[16], sa, 6);
    if (qos) f[24] = tid & 0x0Fu;
    ccmp_encrypt_frame(tk, key_id, pn, &f[0], hlen, llc, llc_len, &f[hlen]);
    return f;
}

std::vector<uint8_t> make_eapol_key_llc(uint16_t key_info, uint16_t key_len, uint64_t replay,
                                        const uint8_t nonce[32], const uint8_t* kd, size_t kd_len,
                                        const uint8_t* kck_for_mic) {
    const size_t body_len = 95u + kd_len;
    std::vector<uint8_t> llc(8u + 4u + body_len, 0);
    std::memcpy(&llc[0], kLlcSnapHdr, 6);
    wr_be16(&llc[6], kEtherTypeEapol);
    uint8_t* e = &llc[8];
    e[0] = 2; // EAPOL v2 from AP
    e[1] = kEapolTypeKey;
    wr_be16(e + 2, static_cast<uint16_t>(body_len));
    uint8_t* k = e + 4;
    k[0] = kKeyDescRsn;
    wr_be16(k + 1, key_info);
    wr_be16(k + 3, key_len);
    wr_be64(k + 5, replay);
    if (nonce) std::memcpy(k + 13, nonce, 32);
    wr_be16(k + 93, static_cast<uint16_t>(kd_len));
    if (kd && kd_len) std::memcpy(k + 95, kd, kd_len);
    if (kck_for_mic && (key_info & kKeyInfoMic)) {
        uint8_t full[20];
        crypto::hmac<crypto::Sha1>(full, kck_for_mic, 16, e, 4u + body_len);
        std::memcpy(k + 77, full, 16);
    }
    return llc;
}

void init_sta(WifiSta& sta, MockRadio& mr, uint32_t& rng_state, const uint8_t sta_mac[6]) {
    WifiRadio r{};
    r.name = "mock";
    std::memcpy(r.mac, sta_mac, 6);
    r.ctx = &mr;
    r.set_freq = MockRadio::set_freq;
    r.set_bssid = MockRadio::set_bssid;
    r.set_filter = MockRadio::set_filter;
    r.tx_80211 = MockRadio::tx_80211;
    sta.init(r, det_rng, &rng_state);
}

// --- 3. Open AP Association + Data Path ---

void test_open_ap() {
    const uint8_t sta_mac[6] = {0x00, 0x24, 0x2b, 0xf2, 0xf2, 0x95};
    const uint8_t bssid[6]   = {0x10, 0x20, 0x30, 0x40, 0x50, 0x60};
    MockRadio mr;
    uint32_t rng = 0x12345678u;
    WifiSta sta;
    init_sta(sta, mr, rng, sta_mac);

    auto bcn = make_beacon(bssid, "OpenCafe", 6, false, false);
    sta.rx_80211_frame(bcn.data(), bcn.size(), -48, 100);
    CHECK(sta.bss_count == 1);

    CHECK(sta.connect_open(reinterpret_cast<const uint8_t*>("OpenCafe"), 8, 200) == 0);
    CHECK(sta.state == WifiState::kAuth);
    CHECK(mr.cur_freq == 2437); // ch 6
    CHECK(std::memcmp(mr.bssid, bssid, 6) == 0);
    CHECK(!mr.promisc_mgmt);
    CHECK(mr.tx_log.size() == 1);
    CHECK((rd_le16(mr.tx_log[0].data.data()) & (kFcTypeMask | kFcSubtypeMask)) == (kFcTypeMgmt | kFcAuth));
    CHECK(rd_le16(mr.tx_log[0].data.data() + 24) == kAuthOpen);

    // A warm reboot can leave an old association on the AP.
    auto leave = make_auth_resp(bssid, sta_mac, 8, 0, 0);
    leave.resize(26);
    wr_le16(leave.data(), kFcTypeMgmt | kFcDisassoc);
    sta.rx_80211_frame(leave.data(), leave.size(), -48, 205);
    CHECK(sta.state == WifiState::kAuth);

    // AP sends Auth Resp
    auto ar = make_auth_resp(bssid, sta_mac, kAuthOpen, 2, 0);
    sta.rx_80211_frame(ar.data(), ar.size(), -48, 210);
    CHECK(sta.state == WifiState::kAssoc);
    CHECK(mr.tx_log.size() == 2);
    const auto& assoc = mr.tx_log[1].data;
    CHECK((rd_le16(assoc.data()) & (kFcTypeMask | kFcSubtypeMask)) == (kFcTypeMgmt | kFcAssocReq));
    CHECK((rd_le16(assoc.data() + 24) & kCapPrivacy) == 0);

    // AP sends Assoc Resp
    auto asr = make_assoc_resp(bssid, sta_mac, 0, 7);
    sta.rx_80211_frame(asr.data(), asr.size(), -48, 220);
    CHECK(sta.state == WifiState::kConnected);
    CHECK(sta.link_up());

    // TX Ethernet frame -> verify 802.11 unencrypted LLC/SNAP
    uint8_t eth_tx[60]{};
    std::memset(eth_tx, 0xFF, 6);
    std::memcpy(eth_tx + 6, sta_mac, 6);
    wr_be16(eth_tx + 12, 0x0806);
    eth_tx[14] = 0xDE; eth_tx[15] = 0xAD;
    CHECK(sta.tx_eth(eth_tx, 60));
    CHECK(mr.tx_log.size() == 3);
    const auto& tx802 = mr.tx_log[2].data;
    CHECK((rd_le16(tx802.data()) & kFcProtected) == 0);
    CHECK(std::memcmp(tx802.data() + 24, kLlcSnapHdr, 6) == 0);
    CHECK(rd_be16(tx802.data() + 30) == 0x0806);

    // RX 802.11 Data frame -> verify Ethernet pop
    uint8_t llc_rx[54]{};
    std::memcpy(llc_rx, kLlcSnapHdr, 6);
    wr_be16(llc_rx + 6, 0x0800);
    llc_rx[8] = 0x45;
    auto rx802 = make_ap_data_plain(bssid, sta_mac, bssid, llc_rx, sizeof(llc_rx), false, 0);
    sta.rx_80211_frame(rx802.data(), rx802.size(), -48, 230);
    CHECK(sta.rx_eth_has_pending());
    const volatile uint8_t* eth_rx = nullptr;
    uint32_t eth_len = 0, tok = 0;
    CHECK(sta.rx_eth_pop(&eth_rx, &eth_len, &tok));
    CHECK(eth_len == 60 && eth_rx[12] == 0x08 && eth_rx[13] == 0x00 && eth_rx[14] == 0x45);
}

// --- 4. WEP Shared Key Association + Data Path ---

void test_wep_shared_key() {
    const uint8_t sta_mac[6] = {0x00, 0x24, 0x2b, 0xf2, 0xf2, 0x95};
    const uint8_t bssid[6]   = {0x22, 0x33, 0x44, 0x55, 0x66, 0x77};
    const uint8_t wep_key[5] = {0x10, 0x20, 0x30, 0x40, 0x50};
    MockRadio mr;
    uint32_t rng = 0xCAFEBABEu;
    WifiSta sta;
    init_sta(sta, mr, rng, sta_mac);

    auto bcn = make_beacon(bssid, "LegacyWEP", 11, true, false);
    sta.rx_80211_frame(bcn.data(), bcn.size(), -55, 100);
    CHECK(sta.connect_wep(reinterpret_cast<const uint8_t*>("LegacyWEP"), 9, wep_key, 5, 200) == 0);
    CHECK(sta.state == WifiState::kAuth);
    CHECK(mr.cur_freq == 2462); // ch 11

    // AP rejects Open System auth (status=13), forcing Shared Key fallback
    auto ar_rej = make_auth_resp(bssid, sta_mac, kAuthOpen, 2, 13);
    sta.rx_80211_frame(ar_rej.data(), ar_rej.size(), -55, 210);
    CHECK(sta.state == WifiState::kAuth);
    CHECK(mr.tx_log.size() == 2);
    CHECK(rd_le16(mr.tx_log[1].data.data() + 24) == kAuthSharedKey);
    CHECK(rd_le16(mr.tx_log[1].data.data() + 26) == 1);

    // AP sends Shared Key seq=2 with 16-byte challenge
    const uint8_t chal[16] = {1,2,3,4,5,6,7,8,9,10,11,12,13,14,15,16};
    auto ar_chal = make_auth_resp(bssid, sta_mac, kAuthSharedKey, 2, 0, chal, sizeof(chal));
    sta.rx_80211_frame(ar_chal.data(), ar_chal.size(), -55, 220);
    CHECK(mr.tx_log.size() == 3);
    const auto& seq3 = mr.tx_log[2].data;
    CHECK((rd_le16(seq3.data()) & kFcProtected) != 0);
    // AP decrypts STA's seq=3 challenge response and verifies it!
    uint8_t dec[128]{};
    size_t dlen = wep_decrypt(wep_key, 5, seq3.data() + 24, seq3.size() - 24, dec);
    CHECK(dlen == 6 + 2 + sizeof(chal));
    CHECK(rd_le16(dec) == kAuthSharedKey && rd_le16(dec + 2) == 3);
    CHECK(dec[6] == kIeChallenge && dec[7] == sizeof(chal) && std::memcmp(dec + 8, chal, sizeof(chal)) == 0);

    // AP sends Shared Key seq=4 success -> STA sends Assoc Req with Privacy bit
    auto ar_ok = make_auth_resp(bssid, sta_mac, kAuthSharedKey, 4, 0);
    sta.rx_80211_frame(ar_ok.data(), ar_ok.size(), -55, 230);
    CHECK(sta.state == WifiState::kAssoc);
    CHECK((rd_le16(mr.tx_log[3].data.data() + 24) & kCapPrivacy) != 0);

    auto asr = make_assoc_resp(bssid, sta_mac, 0, 3);
    sta.rx_80211_frame(asr.data(), asr.size(), -55, 240);
    CHECK(sta.state == WifiState::kConnected);

    // WEP TX -> AP decrypts
    uint8_t eth_tx[60]{};
    std::memcpy(eth_tx, bssid, 6);
    std::memcpy(eth_tx + 6, sta_mac, 6);
    wr_be16(eth_tx + 12, 0x0800);
    eth_tx[14] = 0x45;
    CHECK(sta.tx_eth(eth_tx, 60));
    const auto& wtx = mr.tx_log.back().data;
    CHECK((rd_le16(wtx.data()) & kFcProtected) != 0);
    dlen = wep_decrypt(wep_key, 5, wtx.data() + 24, wtx.size() - 24, dec);
    CHECK(dlen == 54 && std::memcmp(dec, kLlcSnapHdr, 6) == 0 && dec[8] == 0x45);
}

// --- 5. WPA2-PSK CCMP 4-Way Handshake + Data Path + Replay + Bad PSK ---

void test_wpa2_psk_ccmp() {
    const uint8_t sta_mac[6] = {0x00, 0x24, 0x2b, 0xf2, 0xf2, 0x95};
    const uint8_t bssid[6]   = {0xAA, 0xBB, 0xCC, 0x11, 0x22, 0x33};
    const char* ssid = "HomeWPA2";
    const char* pass = "SuperSecretPassphrase";
    MockRadio mr;
    uint32_t rng = 0x99887766u;
    WifiSta sta;
    init_sta(sta, mr, rng, sta_mac);

    auto bcn = make_beacon(bssid, ssid, 1, true, true);
    sta.rx_80211_frame(bcn.data(), bcn.size(), -42, 100);
    CHECK(sta.bss_count == 1 && sta.bss[0].info.sec == WifiSec::kWpa2 && sta.bss[0].info.cipher == WifiCipher::kCcmp);

    CHECK(sta.connect_wpa(reinterpret_cast<const uint8_t*>(ssid), std::strlen(ssid), pass, std::strlen(pass), 200) == 0);
    CHECK(sta.state == WifiState::kAuth);

    // Auth -> Assoc -> Handshake
    auto ar = make_auth_resp(bssid, sta_mac, kAuthOpen, 2, 0);
    sta.rx_80211_frame(ar.data(), ar.size(), -42, 210);
    CHECK(sta.state == WifiState::kAssoc);
    // Verify RSN IE is present in Assoc Req
    const auto& assoc = mr.tx_log[1].data;
    bool found_rsn = false;
    for (size_t pos = 28; pos + 2 <= assoc.size(); ) {
        uint8_t id = assoc[pos], ilen = assoc[pos + 1];
        if (id == kIeRsn && ilen == 20) found_rsn = true;
        pos += 2u + ilen;
    }
    CHECK(found_rsn);

    auto asr = make_assoc_resp(bssid, sta_mac, 0, 12);
    sta.rx_80211_frame(asr.data(), asr.size(), -42, 220);
    CHECK(sta.state == WifiState::kHandshake);
    CHECK(!sta.link_up());

    // AP computes PMK
    uint8_t ap_pmk[32]{};
    crypto::pbkdf2<crypto::Sha1>(ap_pmk, 32, pass, std::strlen(pass), ssid, std::strlen(ssid), 4096);

    // AP sends EAPOL-Key M1
    uint8_t anonce[32]{};
    for (int i = 0; i < 32; ++i) anonce[i] = static_cast<uint8_t>(0xA0 + i);
    auto m1_llc = make_eapol_key_llc(kKeyInfoVerHmacSha1 | kKeyInfoPairwise | kKeyInfoAck, 16, 1, anonce, nullptr, 0, nullptr);
    auto m1_frame = make_ap_data_plain(bssid, sta_mac, bssid, m1_llc.data(), m1_llc.size(), true, 0);
    sta.rx_80211_frame(m1_frame.data(), m1_frame.size(), -42, 230);
    CHECK(sta.state == WifiState::kHandshake);
    CHECK(mr.tx_log.size() == 3);

    // AP inspects M2: extract SNonce, derive PTK, verify M2 MIC
    const auto& m2 = mr.tx_log[2].data;
    CHECK((rd_le16(m2.data()) & kFcProtected) == 0);
    CHECK(std::memcmp(m2.data() + 24, kLlcSnapHdr, 6) == 0);
    CHECK(rd_be16(m2.data() + 30) == kEtherTypeEapol);
    const uint8_t* m2_eapol = m2.data() + 32;
    const size_t m2_eapol_len = 4u + rd_be16(m2_eapol + 2);
    const uint8_t* snonce = m2_eapol + 4 + 13;
    CHECK(rd_be16(m2_eapol + 4 + 3) == 0); // RSN M2 key_len == 0

    uint8_t ap_ptk[48]{};
    wpa_derive_ptk(ap_pmk, bssid, sta_mac, anonce, snonce, ap_ptk, 48);
    std::vector<uint8_t> m2_copy(m2_eapol, m2_eapol + m2_eapol_len);
    std::memset(m2_copy.data() + 4 + 77, 0, 16);
    uint8_t expected_mic[20]{};
    crypto::hmac<crypto::Sha1>(expected_mic, ap_ptk, 16, m2_copy.data(), m2_copy.size());
    CHECK(std::memcmp(expected_mic, m2_eapol + 4 + 77, 16) == 0);

    // AP builds M3 with AES-Key-Wrapped GTK KDE (key_id=1, 16-byte CCMP GTK)
    uint8_t gtk[16]{};
    for (int i = 0; i < 16; ++i) gtk[i] = static_cast<uint8_t>(0x50 + i);
    uint8_t kde_plain[24]{};
    kde_plain[0] = 0xDD; kde_plain[1] = 22;
    kde_plain[2] = 0x00; kde_plain[3] = 0x0F; kde_plain[4] = 0xAC; kde_plain[5] = 0x01; // GTK KDE
    kde_plain[6] = 1;    kde_plain[7] = 0; // KeyID=1
    std::memcpy(kde_plain + 8, gtk, 16);
    uint8_t kde_wrapped[32]{};
    CHECK(crypto::aes_key_wrap(kde_wrapped, ap_ptk + 16, kde_plain, 3));

    const uint16_t m3_info = kKeyInfoVerHmacSha1 | kKeyInfoPairwise | kKeyInfoInstall |
                             kKeyInfoAck | kKeyInfoMic | kKeyInfoSecure | kKeyInfoEncKeyData;
    auto m3_llc = make_eapol_key_llc(m3_info, 16, 2, anonce, kde_wrapped, sizeof(kde_wrapped), ap_ptk);
    auto m3_frame = make_ap_data_plain(bssid, sta_mac, bssid, m3_llc.data(), m3_llc.size(), true, 0);
    sta.rx_80211_frame(m3_frame.data(), m3_frame.size(), -42, 240);

    // STA must have sent unencrypted M4 with valid MIC and transitioned to kConnected!
    CHECK(sta.state == WifiState::kConnected);
    CHECK(sta.link_up());
    CHECK(sta.ptk_valid && sta.gtk_valid && sta.gtk_id == 1);
    CHECK(mr.tx_log.size() == 4);
    const auto& m4 = mr.tx_log[3].data;
    CHECK((rd_le16(m4.data()) & kFcProtected) == 0);
    const uint8_t* m4_eapol = m4.data() + 32;
    const size_t m4_eapol_len = 4u + rd_be16(m4_eapol + 2);
    std::vector<uint8_t> m4_copy(m4_eapol, m4_eapol + m4_eapol_len);
    std::memset(m4_copy.data() + 4 + 77, 0, 16);
    crypto::hmac<crypto::Sha1>(expected_mic, ap_ptk, 16, m4_copy.data(), m4_copy.size());
    CHECK(std::memcmp(expected_mic, m4_eapol + 4 + 77, 16) == 0);

    // Unicast CCMP Data TX (STA -> AP)
    uint8_t eth_tx[60]{};
    std::memcpy(eth_tx, bssid, 6);
    std::memcpy(eth_tx + 6, sta_mac, 6);
    wr_be16(eth_tx + 12, 0x0800);
    eth_tx[14] = 0x45; eth_tx[20] = 0x77;
    CHECK(sta.tx_eth(eth_tx, 60));
    const auto& ccmp_tx = mr.tx_log.back().data;
    CHECK((rd_le16(ccmp_tx.data()) & kFcProtected) != 0);
    uint8_t ap_dec[128]{};
    uint64_t tx_pn = 0;
    size_t dlen = ccmp_decrypt_frame(ap_ptk + 32, ccmp_tx.data(), 24, ccmp_tx.data() + 24, ccmp_tx.size() - 24, ap_dec, &tx_pn, nullptr);
    CHECK(dlen == 54 && tx_pn == 1 && std::memcmp(ap_dec, kLlcSnapHdr, 6) == 0 && ap_dec[8] == 0x45 && ap_dec[14] == 0x77);

    // Unicast CCMP QoS Data RX across TID 6 (PN=100) then TID 0 (PN=50) -> both must succeed!
    uint8_t llc_rx[54]{};
    std::memcpy(llc_rx, kLlcSnapHdr, 6);
    wr_be16(llc_rx + 6, 0x0800);
    llc_rx[8] = 0x45; llc_rx[9] = 0xA1;
    auto rx_tid6 = make_ap_data_ccmp(bssid, sta_mac, bssid, ap_ptk + 32, 0, 100, llc_rx, sizeof(llc_rx), true, 6);
    sta.rx_80211_frame(rx_tid6.data(), rx_tid6.size(), -42, 250);
    CHECK(sta.rx_eth_has_pending());
    const volatile uint8_t* eth_rx = nullptr;
    uint32_t eth_len = 0, tok = 0;
    CHECK(sta.rx_eth_pop(&eth_rx, &eth_len, &tok) && eth_len == 60 && eth_rx[15] == 0xA1);

    llc_rx[9] = 0xB2;
    auto rx_tid0 = make_ap_data_ccmp(bssid, sta_mac, bssid, ap_ptk + 32, 0, 50, llc_rx, sizeof(llc_rx), true, 0);
    sta.rx_80211_frame(rx_tid0.data(), rx_tid0.size(), -42, 251);
    CHECK(sta.rx_eth_pop(&eth_rx, &eth_len, &tok) && eth_len == 60 && eth_rx[15] == 0xB2);

    // Replay of TID 0 with PN=50 must be rejected!
    uint32_t err_before = sta.rx_crypto_err;
    sta.rx_80211_frame(rx_tid0.data(), rx_tid0.size(), -42, 252);
    CHECK(!sta.rx_eth_has_pending() && sta.rx_crypto_err == err_before + 1);

    CHECK(sta.rx_unicast_pn == 1 && sta.rx_unicast_invalid == 0);

    // Broadcast CCMP Data RX encrypted with GTK (e.g. ARP request / DHCP broadcast)
    const uint8_t bcast[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
    llc_rx[6] = 0x08; llc_rx[7] = 0x06; llc_rx[8] = 0xCC;
    auto rx_gtk = make_ap_data_ccmp(bssid, bcast, bssid, gtk, 1, 10, llc_rx, sizeof(llc_rx), false, 0);
    sta.rx_80211_frame(rx_gtk.data(), rx_gtk.size(), -42, 253);
    CHECK(sta.rx_eth_pop(&eth_rx, &eth_len, &tok) && eth_len == 60 && eth_rx[0] == 0xFF && eth_rx[14] == 0xCC);

    CHECK(sta.rx_group_ok == 1);
    sta.rx_80211_frame(rx_gtk.data(), rx_gtk.size(), -42, 254);
    CHECK(!sta.rx_eth_has_pending() && sta.rx_group_pn == 1);
    rx_gtk.back() ^= 1;
    sta.rx_80211_frame(rx_gtk.data(), rx_gtk.size(), -42, 255);
    WifiStatus status{};
    sta.get_status(&status);
    CHECK(!sta.rx_eth_has_pending() && status.rx_group_invalid == 1 && status.rx_group_ok == 1);
    CHECK(status.rx_group_pn == 1 && status.rx_unicast_pn == 1 && !status.rx_unicast_invalid);

    // Match the non-QoS group frame shape seen on the 8265, including More Data.
    uint8_t group_llc[208]{};
    std::memcpy(group_llc, llc_rx, sizeof(llc_rx));
    auto group = make_ap_data_ccmp(bssid, bcast, bssid, gtk, 1, 11, group_llc, sizeof(group_llc));
    group[1] |= 0x20;
    CHECK(group.size() == 24 + 224 && rd_le16(group.data()) == 0x6208);
    sta.rx_80211_frame(group.data(), group.size(), -42, 256);
    CHECK(sta.rx_eth_pop(&eth_rx, &eth_len, &tok) && eth_len == 214 && sta.rx_group_ok == 2);

    // The access point sends our own group frames back, which IPv6 would take for a duplicate address
    auto echo = make_ap_data_ccmp(bssid, bcast, sta_mac, gtk, 1, 12, group_llc, sizeof(group_llc));
    sta.rx_80211_frame(echo.data(), echo.size(), -42, 257);
    CHECK(!sta.rx_eth_has_pending() && sta.rx_group_ok == 3);
    // A repeated M3 is answered, but keeps the keys and their packet numbers: old frames stay old, no nonce comes twice.
    const size_t answers = mr.tx_log.size();
    auto again_llc = make_eapol_key_llc(m3_info, 16, 3, anonce, kde_wrapped, sizeof(kde_wrapped), ap_ptk);
    auto again = make_ap_data_plain(bssid, sta_mac, bssid, again_llc.data(), again_llc.size(), true, 0);
    sta.rx_80211_frame(again.data(), again.size(), -42, 257);
    CHECK(mr.tx_log.size() == answers + 1 && sta.state == WifiState::kConnected);
    sta.rx_80211_frame(group.data(), group.size(), -42, 258);
    sta.rx_80211_frame(rx_tid0.data(), rx_tid0.size(), -42, 259);
    CHECK(!sta.rx_eth_has_pending());
    CHECK(sta.tx_eth(eth_tx, 60));
    const auto& next_tx = mr.tx_log.back().data;
    dlen = ccmp_decrypt_frame(ap_ptk + 32, next_tx.data(), 24, next_tx.data() + 24, next_tx.size() - 24, ap_dec, &tx_pn, nullptr);
    CHECK(dlen == 54 && tx_pn == 2);

    // Offload owns only the cipher and MIC. Packet numbers still belong to the station.
    sta.radio.tx_ccmp = [](void* ctx, const uint8_t* f, size_t n, const uint8_t* tk) {
        CHECK(tk && n == 24 + 8 + 54 && (f[1] & 0x40));
        CHECK(ccmp_pn(f + 24) == 3 && f[27] == 0x20);
        CHECK(!std::memcmp(f + 32, kLlcSnapHdr, 6));
        return MockRadio::tx_80211(ctx, f, n, false);
    };
    CHECK(sta.tx_eth(eth_tx, 60));
    const auto ntx = mr.tx_log.size();
    sta.radio.tx_ccmp = [](void*, const uint8_t*, size_t, const uint8_t*) { return false; };
    CHECK(!sta.tx_eth(eth_tx, 60) && mr.tx_log.size() == ntx && sta.tx_pn == 5);
    sta.radio.tx_ccmp = nullptr;
    // AX200 firmware inserts both the packet number and the MIC.
    sta.radio.firmware_pn = true;
    sta.radio.tx_ccmp = [](void*, const uint8_t* f, size_t n, const uint8_t* tk) {
        CHECK(tk && n == 24 + 54 && (f[1] & 0x40) && !std::memcmp(f + 24, kLlcSnapHdr, 6));
        return true;
    };
    CHECK(sta.tx_eth(eth_tx, 60));
    sta.radio.tx_ccmp = nullptr;
    sta.radio.firmware_pn = false;

    // Firmware leaves the IV and MIC in place around the verified plaintext.
    ccmp_header(rx_tid0.data() + 26, 0, 51);
    std::memcpy(rx_tid0.data() + 34, llc_rx, sizeof(llc_rx));
    sta.rx_80211_frame(rx_tid0.data(), rx_tid0.size(), -42, 260);
    CHECK(!sta.rx_eth_has_pending());
    sta.rx_80211_frame(rx_tid0.data(), rx_tid0.size(), -42, 261, true);
    CHECK(sta.rx_eth_pop(&eth_rx, &eth_len, &tok) && eth_len == 60 && eth_rx[14] == 0xCC);
    sta.rx_80211_frame(rx_tid0.data(), rx_tid0.size(), -42, 262, true);
    CHECK(!sta.rx_eth_has_pending() && sta.rx_pn_unicast[0] == 51);

    // A verified MPDU queued behind a software-decrypted one retains its own status.
    BlockAck reorder{};
    reorder.rx = true;
    sta.radio.ba = &reorder;
    wr_le16(rx_tid0.data() + 22, 1 << 4);
    ccmp_header(rx_tid0.data() + 26, 0, 53);
    sta.rx_80211_frame(rx_tid0.data(), rx_tid0.size(), -42, 263, true);
    CHECK(!sta.rx_eth_has_pending());
    auto first = make_ap_data_ccmp(bssid, sta_mac, bssid, ap_ptk + 32, 0, 52, llc_rx, sizeof(llc_rx), true, 0);
    wr_le16(first.data() + 22, 0);
    sta.rx_80211_frame(first.data(), first.size(), -42, 264);
    CHECK(sta.rx_eth_pop(&eth_rx, &eth_len, &tok));
    CHECK(sta.rx_eth_pop(&eth_rx, &eth_len, &tok) && sta.rx_pn_unicast[0] == 53);
    sta.radio.ba = nullptr;

    // MQ strips the MIC but retains the packet number for replay protection.
    sta.radio.rx_mic_stripped = true;
    ccmp_header(rx_tid0.data() + 26, 0, 54);
    sta.rx_80211_frame(rx_tid0.data(), rx_tid0.size() - 8, -42, 265, true);
    CHECK(sta.rx_eth_pop(&eth_rx, &eth_len, &tok) && eth_len == 60);
    sta.rx_80211_frame(rx_tid0.data(), rx_tid0.size() - 8, -42, 266, true);
    CHECK(!sta.rx_eth_has_pending() && sta.rx_pn_unicast[0] == 54);
    sta.radio.rx_mic_stripped = false;

    // A verified group MPDU requires an opted-in radio and the current GTK ID.
    // Unlike pairwise-only devices, keep group replay state across offloaded frames.
    auto verified_group = group;
    std::memcpy(verified_group.data() + 32, group_llc, sizeof(group_llc));
    ccmp_header(verified_group.data() + 24, 1, 13);
    sta.rx_80211_frame(verified_group.data(), verified_group.size(), -42, 267, true);
    CHECK(!sta.rx_eth_has_pending() && sta.rx_pn_group == 12);
    sta.radio.set_group_ccmp = [](void*, uint8_t, const uint8_t*) { return true; };
    ccmp_header(verified_group.data() + 24, 2, 13);
    sta.rx_80211_frame(verified_group.data(), verified_group.size(), -42, 268, true);
    CHECK(!sta.rx_eth_has_pending() && sta.rx_pn_group == 12);
    ccmp_header(verified_group.data() + 24, 1, 13);
    sta.rx_80211_frame(verified_group.data(), verified_group.size(), -42, 269, true);
    CHECK(sta.rx_eth_pop(&eth_rx, &eth_len, &tok) && eth_len == 214 && sta.rx_pn_group == 13);
    sta.rx_80211_frame(verified_group.data(), verified_group.size(), -42, 270, true);
    CHECK(!sta.rx_eth_has_pending() && sta.rx_pn_group == 13);
    sta.radio.set_group_ccmp = nullptr;

    // Reconnect while connected to an uncached AP2 -> must deauth & scan!
    CHECK(sta.connect_open(reinterpret_cast<const uint8_t*>("OtherAP"), 7, 300) == 0);
    CHECK(sta.state == WifiState::kScanning);
    CHECK(sta.pending_connect);

    // Bad PSK detection
    MockRadio mr2;
    WifiSta sta2;
    init_sta(sta2, mr2, rng, sta_mac);
    sta2.rx_80211_frame(bcn.data(), bcn.size(), -42, 100);
    CHECK(sta2.connect_wpa(reinterpret_cast<const uint8_t*>(ssid), std::strlen(ssid), "WrongPassword123", 16, 200) == 0);
    sta2.rx_80211_frame(ar.data(), ar.size(), -42, 210);
    sta2.rx_80211_frame(asr.data(), asr.size(), -42, 220);
    sta2.rx_80211_frame(m1_frame.data(), m1_frame.size(), -42, 230);
    // AP sends M3 computed with AP's real PTK -> STA's MIC check must fail with bad_psk!
    sta2.rx_80211_frame(m3_frame.data(), m3_frame.size(), -42, 240);
    CHECK(sta2.state == WifiState::kError);
    CHECK(sta2.last_error && std::strcmp(sta2.last_error, "bad_psk") == 0);
}

// --- 5b. No connection to a WPA network and no answer to message 1 before there are random numbers ---

void test_no_random() {
    const uint8_t sta_mac[6] = {0x00, 0x24, 0x2b, 0xf2, 0xf2, 0x95};
    const uint8_t bssid[6]   = {0xAA, 0xBB, 0xCC, 0x11, 0x22, 0x33};
    const char* ssid = "HomeWPA2";
    MockRadio mr;
    uint32_t rng = 0;
    WifiSta sta;
    init_sta(sta, mr, rng, sta_mac);
    auto bcn = make_beacon(bssid, ssid, 1, true, true);
    sta.rx_80211_frame(bcn.data(), bcn.size(), -42, 100);
    CHECK(sta.connect_wpa(reinterpret_cast<const uint8_t*>(ssid), 8, "SuperSecretPassphrase", 21, 200) == 0);
    uint32_t now = 200;
    for (int i = 0; i < 100; ++i) {
        sta.rx_80211_frame(bcn.data(), bcn.size(), -42, now);
        const uint32_t next = sta.tick(now);
        CHECK(sta.state == WifiState::kScanning && next > 0 && next <= 150);
        now += next;
    }
    CHECK(sta.last_error != nullptr);
    rng = 0x13579BDFu;
    now += sta.tick(now);
    CHECK(sta.state == WifiState::kAuth && !sta.last_error);

    auto ar = make_auth_resp(bssid, sta_mac, kAuthOpen, 2, 0);
    sta.rx_80211_frame(ar.data(), ar.size(), -42, now);
    auto asr = make_assoc_resp(bssid, sta_mac, 0, 12);
    sta.rx_80211_frame(asr.data(), asr.size(), -42, now);
    CHECK(sta.state == WifiState::kHandshake);
    const uint8_t anonce[32] = {1, 2, 3};
    auto llc = make_eapol_key_llc(kKeyInfoVerHmacSha1 | kKeyInfoPairwise | kKeyInfoAck, 16, 1, anonce, nullptr, 0, nullptr);
    auto m1 = make_ap_data_plain(bssid, sta_mac, bssid, llc.data(), llc.size(), true, 0);
    const size_t sent = mr.tx_log.size();
    rng = 0;
    sta.rx_80211_frame(m1.data(), m1.size(), -42, now);
    CHECK(mr.tx_log.size() == sent);
    rng = 0x2468ACE1u;
    sta.rx_80211_frame(m1.data(), m1.size(), -42, now); // repeated by the AP
    CHECK(mr.tx_log.size() == sent + 1);

    // Networks without a key exchange do not wait.
    rng = 0;
    MockRadio mr2;
    WifiSta open;
    init_sta(open, mr2, rng, sta_mac);
    auto cafe = make_beacon(bssid, "OpenCafe", 6, false, false);
    open.rx_80211_frame(cafe.data(), cafe.size(), -48, 100);
    CHECK(open.connect_open(reinterpret_cast<const uint8_t*>("OpenCafe"), 8, 200) == 0);
    CHECK(open.state == WifiState::kAuth);
}

// --- 6. 5 GHz (802.11a/n HT20) Scan + OFDM Rates + Assoc ---

void test_rate_8265() {
    using namespace net::iwl::ac8265;
    RateControl r;
    CHECK(ctrl_pos(149, 155) == 1 && ctrl_pos(153, 155) == 0);
    CHECK(ctrl_pos(157, 155) == 4 && ctrl_pos(161, 155) == 5);
    CHECK(rate_word(true, 11, 80, 1) == 0x0400d017);
    CHECK(rate_word(false, 11, 40, 1) == 0xc90f);
    CHECK(rate_word(false, 7, 20, 2) == 0x8107);
    CHECK(mbps(11, 80) == 585 && mbps(11, 40) == 270 && mbps(11, 20) == 130);
    r.reset(0xfff);
    for (unsigned i = 0; i < 88; ++i) r.complete(r.index, true, 0);
    CHECK(r.index == 11);
    for (unsigned i = 0; i < 4; ++i) r.complete(r.index, false, 0);
    CHECK(r.index == 7);
    const uint16_t freqs[] = {5745, 5765, 5785, 5805};
    const uint16_t flags[] = {0x7c1, 0x7c1, 0x7c1, 0x7c1};
    Channel ch{.width = 80, .streams = 2, .secondary = 1, .center80 = 155};
    limit_channel(ch, 5745, 3, freqs, flags, 4);
    CHECK(ch.width == 80 && ch.streams == 2);
    limit_channel(ch, 5745, 1, freqs, flags, 3);
    CHECK(ch.width == 40 && ch.streams == 1);
    limit_channel(ch, 5745, 3, freqs, flags, 1);
    CHECK(ch.width == 20);
    r.reset(0x95); // 6, 12, 24, 54
    for (int i = 0; i < 7; ++i) r.complete(0, true, 0);
    CHECK(r.index == 0);
    r.complete(0, true, 0);
    CHECK(r.index == 2);
    r.complete(0, false, 7); // stale completion from the previous rate
    CHECK(r.index == 2);
    r.complete(2, true, 3); // first faster probe needed retries
    CHECK(r.index == 0);
    for (int i = 0; i < 40; ++i) r.complete(r.index, true, 0);
    CHECK(kMbps[r.index] == 54);
    r.complete(7, true, 2);
    CHECK(r.index == 7);
    r.complete(7, true, 2);
    CHECK(r.index == 4);
    r.complete(4, false, 7);
    CHECK(r.index == 2);
    r.reset(0x10);
    for (int i = 0; i < 16; ++i) r.complete(4, true, 0);
    r.complete(4, false, 7);
    CHECK(r.index == 4);
}

void test_passive_dual_band() {
    const uint8_t mac[6] = {2, 0, 0, 0, 0, 1};
    const uint8_t low[6] = {2, 0, 0, 0, 0, 2};
    const uint8_t high[6] = {2, 0, 0, 0, 0, 3};
    for (int signal : {-34, -49, -55, -75}) {
        MockRadio mr;
        WifiSta sta;
        uint32_t rng = 123;
        init_sta(sta, mr, rng, mac);
        sta.radio.passive_scan = sta.radio.prefer_5ghz = true;
        sta.radio.prefer_strong_5ghz = signal <= -55;
        sta.radio.set_ofdm_rates = [](void* ctx, uint8_t mask) { static_cast<MockRadio*>(ctx)->rates = mask; };
        auto a = make_beacon(low, "dual", 4, false, false);
        auto b = make_beacon(high, "dual", 149, false, false);
        a.insert(a.end(), {kIeSuppRates, 2, 0x82, 12});
        b.insert(b.end(), {kIeSuppRates, 2, 0x8c, 0x98, kIeExtSuppRates, 2, 48, 108});
        CHECK(sta.set_freq_mhz(2427) == 0);
        sta.rx_80211_frame(a.data(), a.size(), signal == -34 || signal == -55 ? -24 : -46, 100);
        sta.rx_80211_frame(b.data(), b.size(), signal, 101);
        CHECK(sta.bss_count == 1);
        CHECK(sta.set_freq_mhz(5745) == 0);
        sta.rx_80211_frame(b.data(), b.size(), signal, 102);
        const auto* ssid = reinterpret_cast<const uint8_t*>("dual");
        CHECK(sta.connect_open(ssid, 4, 200) == 0);
        CHECK(mr.cur_freq == (signal >= -55 ? 5745 : 2427));
        CHECK(mr.rates == (signal >= -55 ? 0x95 : 1));
        sta.disconnect();
        mr.tx_log.clear();
        CHECK(sta.connect_open(ssid, 4, 31000) == 0);
        CHECK(sta.state == WifiState::kScanning && mr.tx_log.empty());
    }
}

void test_rx_burst(bool wide) {
    const uint8_t mac[6] = {2, 0, 0, 0, 0, 1}, ap[6] = {2, 0, 0, 0, 0, 2};
    const uint8_t llc[] = {0xaa, 0xaa, 3, 0, 0, 0, 8, 0, 0};
    struct Burst {
        std::vector<uint8_t> frame;
        unsigned consumed = 0;
    } burst{make_ap_data_plain(ap, mac, ap, llc, sizeof(llc), true)};
    WifiSta sta;
    MockRadio mr;
    uint32_t rng = 123;
    init_sta(sta, mr, rng, mac);
    std::memcpy(sta.bssid, ap, 6);
    sta.state = WifiState::kConnected;
    sta.radio.ctx = &burst;
    sta.radio.rx_80211 = [](void* ctx, const uint8_t** f, uint32_t* n, int16_t*, uint32_t*) {
        auto& b = *static_cast<Burst*>(ctx);
        if (b.consumed == 192) return false;
        wr_le16(b.frame.data() + 22, b.consumed << 4);
        b.frame.back() = b.consumed++;
        *f = b.frame.data();
        *n = b.frame.size();
        return true;
    };
    BlockAck ba{};
    ba.rx = true;
    BlockAck::Extension extra{};
    if (wide) ba.extra = &extra;
    ba.rx_window = ba.capacity();
    CHECK(ba.rx_window == (wide ? 64u : 16u));
    sta.radio.ba = &ba;
    // Each call consumes at most 32 descriptors. Fill to the reserve limit.
    for (unsigned i = 0; i < 4; ++i) sta.poll_rx(0);
    CHECK(burst.consumed == sta.rx_slots() - ba.rx_window);
    // Disable reordering with packets still queued. Only the ring sentinel
    // needs to remain free once the agreement is gone.
    ba.rx = false;
    for (unsigned i = 0; i < 4; ++i) sta.poll_rx(1);
    CHECK(burst.consumed == sta.rx_slots() - 1);
    for (unsigned i = 0; i < 192; ++i) {
        sta.poll_rx(i + 2);
        const volatile uint8_t* frame;
        uint32_t len, token;
        CHECK(sta.rx_eth_pop(&frame, &len, &token) && len == 15 && frame[14] == i);
    }
    CHECK(!sta.rx_eth_has_pending() && burst.consumed == 192);
}

void test_block_ack() {
    const uint8_t mac[6] = {2, 0, 0, 0, 0, 1}, ap[6] = {2, 0, 0, 0, 0, 2};
    WifiSta sta;
    MockRadio mr;
    BlockAck ba{};
    uint32_t rng = 123;
    init_sta(sta, mr, rng, mac);
    std::memcpy(sta.bssid, ap, 6);
    sta.state = WifiState::kConnected;
    sta.phy = Phy::Vht;
    sta.radio.ba = &ba;
    sta.radio.configure_ba = [](void* ctx, bool tx, uint16_t, unsigned win) {
        if (tx) static_cast<MockRadio*>(ctx)->tx_window = win;
        return true;
    };
    sta.tick(1);
    CHECK(ba.pending && mr.tx_log.size() == 1);
    auto f = mr.tx_log.back().data;
    CHECK(f.size() == 33 && f[24] == 3 && f[25] == 0);
    std::memcpy(f.data() + 4, mac, 6);
    std::memcpy(f.data() + 10, ap, 6);
    auto send = [&]() { sta.rx_80211_frame(f.data(), f.size(), -40, 2); };
    f[25] = 1;
    wr_le16(f.data() + 27, 0);
    wr_le16(f.data() + 29, 0x402);
    ++f[26];
    send();
    CHECK(!ba.tx && ba.pending);
    --f[26];
    send();
    CHECK(ba.tx && !ba.pending && !ba.tx_amsdu);
    uint8_t eth[1514]{};
    std::memcpy(eth, ap, 6);
    std::memcpy(eth + 6, mac, 6);
    eth[12] = 8;
    CHECK(sta.tx_eth(eth, sizeof(eth)) && !sta.subframes);
    CHECK(!(mr.tx_log.back().data[24] & 0x80));
    f[25] = 0;
    wr_le16(f.data() + 27, 0x406); // unsupported TID
    wr_le16(f.data() + 31, 4094 << 4);
    send();
    CHECK(!ba.rx && mr.tx_log.back().data[27] == 37);
    wr_le16(f.data() + 27, 0x402);
    send();
    CHECK(ba.rx && ba.head == 4094);
    auto data = [&](unsigned seq, uint32_t now) {
        uint8_t llc[] = {0xaa, 0xaa, 3, 0, 0, 0, 8, 0, static_cast<uint8_t>(seq)};
        auto frame = make_ap_data_plain(ap, mac, ap, llc, sizeof(llc), true);
        wr_le16(frame.data() + 22, seq << 4);
        sta.rx_80211_frame(frame.data(), frame.size(), -40, now);
    };
    auto pop = [&](unsigned seq) {
        const volatile uint8_t* frame;
        uint32_t len, token;
        CHECK(sta.rx_eth_pop(&frame, &len, &token) && len == 15 && frame[14] == (seq & 255));
    };
    data(0, 10);
    data(4095, 11);
    data(4095, 12);
    CHECK(!sta.rx_eth_has_pending());
    data(4094, 13);
    pop(4094);
    pop(4095);
    pop(0);
    data(4095, 14);
    data(2, 15);
    sta.tick(64);
    CHECK(!sta.rx_eth_has_pending());
    sta.tick(65);
    pop(2);
    data(5, 66);
    auto bar = f;
    bar[0] = 0x84;
    wr_le16(bar.data() + 16, 4);
    wr_le16(bar.data() + 18, 5 << 4);
    sta.rx_80211_frame(bar.data(), 20, -40, 67);
    pop(5);
    f[25] = 2;
    wr_le16(f.data() + 26, 0x800);
    send();
    CHECK(!ba.rx && ba.tx);
    // Negotiate the extended receive window, hold a full burst behind a
    // hole across sequence wrap, then deliver it exactly once in order.
    BlockAck::Extension extra{};
    ba.extra = &extra;
    f[25] = 0;
    wr_le16(f.data() + 27, (64 << 6) | 2);
    wr_le16(f.data() + 31, 4064 << 4);
    send();
    CHECK(ba.rx && ba.rx_window == 64);
    for (unsigned i = 1; i < 64; ++i) data((4064 + i) & 4095, 68);
    CHECK(!sta.rx_eth_has_pending());
    data(4064, 69);
    for (unsigned i = 0; i < 64; ++i) pop((4064 + i) & 4095);
    CHECK(!sta.rx_eth_has_pending());
    f[25] = 2;
    wr_le16(f.data() + 26, 0x800);
    send();

    // An AP may offer a smaller receive window than the hardware limit.
    f[25] = 0;
    wr_le16(f.data() + 27, (4 << 6) | 2);
    wr_le16(f.data() + 31, 10 << 4);
    send();
    CHECK(ba.rx && ba.rx_window == 4);
    data(11, 70);
    data(14, 71);
    pop(11);
    CHECK(ba.head == 12);
    sta.disconnect();
    CHECK(!ba.tx && !ba.rx && !ba.requested);
    sta.state = WifiState::kConnected;
    std::memcpy(sta.bssid, ap, 6);
    sta.tick(100);
    CHECK(ba.pending);
    sta.tick(601);
    CHECK(!ba.tx && !ba.pending);
    f[25] = 1;
    f[26] = ba.token;
    wr_le16(f.data() + 27, 0);
    wr_le16(f.data() + 29, 0x402);
    wr_le16(f.data() + 31, 0);
    sta.rx_80211_frame(f.data(), f.size(), -40, 602);
    CHECK(!ba.tx);

    sta.disconnect();
    sta.state = WifiState::kConnected;
    std::memcpy(sta.bssid, ap, 6);
    sta.phy = Phy::Vht;
    ba.tx_window = 48;
    sta.tick(700);
    CHECK((rd_le16(mr.tx_log.back().data.data() + 27) >> 6) == 48);
    CHECK(ba.pending && (mr.tx_log.back().data[27] & 1));
    f[26] = ba.token;
    wr_le16(f.data() + 29, (64 << 6) | 3);
    sta.rx_80211_frame(f.data(), f.size(), -40, 701);
    CHECK(ba.tx && ba.tx_amsdu && mr.tx_window == 48 && ba.window == 16);
    CHECK(sta.tx_eth(eth, 60) && !sta.subframes);
    CHECK(sta.tx_eth(eth, sizeof(eth)) && sta.tx_eth(eth, sizeof(eth)));
    CHECK(sta.flush_tx() && (mr.tx_log.back().data[24] & 0x80));
    sta.disconnect();
    CHECK(!ba.tx && !ba.tx_amsdu);

    // A fixed TX queue must not prevent accepting an incoming ADDBA.
    ba.rx_only = true;
    std::memcpy(sta.bssid, ap, 6);
    sta.state = WifiState::kConnected;
    sta.phy = Phy::Vht;
    const auto before = mr.tx_log.size();
    sta.tick(800);
    CHECK(!ba.requested && !ba.pending && mr.tx_log.size() == before);
    f[25] = 0;
    wr_le16(f.data() + 27, 0x402);
    wr_le16(f.data() + 31, 8 << 4);
    sta.rx_80211_frame(f.data(), f.size(), -40, 801);
    CHECK(ba.rx && !ba.tx && ba.head == 8 && mr.tx_log.back().data[27] == 0);
    sta.disconnect();
    CHECK(!ba.rx && ba.rx_only);
}

void test_wide_channels() {
    const uint8_t mac[6] = {2, 0, 0, 0, 0, 1};
    const uint8_t ap[6] = {2, 0, 0, 0, 0, 2};
    struct Case {
        uint8_t primary, op, center, smps, reply_map, width, streams;
        uint8_t reply_op = 0xff;
    };
    constexpr Case cases[] = {
        {149, 5, 155, 12, 0xf0, 80, 2}, {161, 7, 155, 12, 0xf0, 80, 2},
        {149, 5, 155, 12, 0xfc, 80, 1}, {149, 5, 155, 0, 0xf0, 80, 1},
        {149, 5, 42, 12, 0xf0, 40, 2}, {149, 7, 155, 12, 0xf0, 20, 2},
        {149, 5, 155, 12, 0xf0, 20, 2, 0}, // narrower association reply
        {4, 5, 0, 12, 0xf0, 40, 2}, {4, 7, 0, 12, 0xf0, 20, 2},
    };
    for (bool mcs9 : {false, true})
    for (auto c : cases) {
        MockRadio mr;
        WifiSta sta;
        uint32_t rng = 123;
        init_sta(sta, mr, rng, mac);
        sta.radio.set_aid = [](void* ctx, uint16_t aid) { static_cast<MockRadio*>(ctx)->aid = aid; };
        sta.radio.set_phy = [](void*, Phy, const Channel&) { return true; };
        sta.radio.ampdu_64k = true;
        sta.radio.vht_tx_mcs9 = mcs9;
        CHECK(sta.set_freq_mhz(c.primary == 4 ? 2427 : 5000 + 5 * c.primary) == 0);
        auto beacon = make_beacon(ap, "test", c.primary, false, false);
        auto reply = make_assoc_resp(ap, mac, 0, 3);
        for (auto* frame : {&beacon, &reply}) {
            uint8_t ht[28] = {45, 26, uint8_t(2 | c.smps), 0, 0, 0xff, 0xff};
            if (frame == &reply) ht[4] = 3 | (5 << 2);
            uint8_t op[24] = {61, 22, c.primary, c.op};
            if (frame == &reply && c.reply_op != 0xff) op[3] = c.reply_op;
            uint8_t map = frame == &reply ? c.reply_map : 0xf0;
            frame->insert(frame->end(), ht, ht + sizeof(ht));
            frame->insert(frame->end(), op, op + sizeof(op));
            // Beacon offers exponent 7. The association response limits it to 1.
            const uint8_t high = frame == &reply ? 0 : 3;
            frame->insert(frame->end(), {191, 12, 0, 0, 0x80, high, map, 0xff, 0, 0, map, 0xff, 0, 0});
            frame->insert(frame->end(), {192, 5, 1, c.center, 0, 0xfc, 0xff});
            frame->insert(frame->end(), {221, 7, 0, 0x50, 0xf2, 2, 0, 1, 0});
        }
        sta.rx_80211_frame(beacon.data(), beacon.size(), -40, 1);
        CHECK(sta.connect_open(reinterpret_cast<const uint8_t*>("test"), 4, 2) == 0);
        auto auth = make_auth_resp(ap, mac, kAuthOpen, 2, 0);
        sta.rx_80211_frame(auth.data(), auth.size(), -40, 3);
        const auto& req = mr.tx_log.back().data;
        for (size_t i = 28; i + 2 <= req.size(); i += 2 + req[i + 1]) {
            if (req[i] == 45) CHECK(bool(req[i + 2] & 2) == (c.width >= 40 || c.reply_op == 0));
            if (req[i] == 191) {
                // A wider receive window must not imply MCS 8/9 transmit support.
                const bool fast = mcs9 && (c.width == 80 || c.reply_op == 0);
                CHECK(req[i + 6] == (c.smps ? 0xf0 : 0xfc));
                CHECK(req[i + 10] == (fast ? (c.smps ? 0xfa : 0xfe) : req[i + 6]));
                CHECK(req[i + 4] == 0x80 && req[i + 5] == 1);
                CHECK(bool(req[i + 2] & 32) == (c.width == 80 || c.reply_op == 0));
            }
        }
        sta.rx_80211_frame(reply.data(), reply.size(), -40, 4);
        if (sta.phy == Phy::Vht) CHECK(sta.channel.vht_ampdu_exponent == 1);
        CHECK(sta.channel.ampdu_exponent == 3 && sta.channel.mpdu_spacing == 5);
        CHECK(sta.state == WifiState::kConnected);
        CHECK(mr.aid == 3);
        CHECK(sta.channel.width == c.width && sta.channel.streams == c.streams);
    }
}

// A radio without VHT joins an 802.11ac access point with 40 MHz and tells what it can do.
void test_ht_radio(bool short_gi) {
    const uint8_t mac[6] = {2, 0, 0, 0, 0, 1};
    const uint8_t ap[6] = {2, 0, 0, 0, 0, 2};
    MockRadio mr;
    WifiSta sta;
    uint32_t rng = 123;
    init_sta(sta, mr, rng, mac);
    static Channel used;
    static Phy used_phy;
    static uint16_t aid;
    aid = 0;
    sta.radio.set_aid = [](void*, uint16_t value) { aid = value; };
    used = {};
    sta.radio.max_phy = Phy::Ht;
    sta.radio.ht_caps = 0x1140;
    sta.radio.ampdu = 0x1b;
    sta.radio.limit_channel = [](void*, uint16_t, Channel& ch) { if (ch.width > 40) ch.width = 40; };
    sta.radio.set_phy = [](void*, Phy mode, const Channel& ch) { CHECK(aid == 3); used_phy = mode; used = ch; return true; };
    CHECK(sta.set_freq_mhz(5745) == 0);
    auto beacon = make_beacon(ap, "test", 149, false, false);
    auto reply = make_assoc_resp(ap, mac, 0, 3);
    for (auto* frame : {&beacon, &reply}) {
        uint8_t ht[28] = {45, 26, 0x4e, 0, 0x17, 0xff, 0xff}, op[24] = {61, 22, 149, 5};
        if (frame == &reply && !short_gi) ht[2] &= ~0x40;
        frame->insert(frame->end(), ht, ht + sizeof(ht));
        frame->insert(frame->end(), op, op + sizeof(op));
        frame->insert(frame->end(), {191, 12, 0, 0, 0, 0, 0xf0, 0xff, 0, 0, 0xf0, 0xff, 0, 0});
        frame->insert(frame->end(), {192, 5, 1, 155, 0, 0xfc, 0xff});
        frame->insert(frame->end(), {221, 7, 0, 0x50, 0xf2, 2, 0, 1, 0});
    }
    sta.rx_80211_frame(beacon.data(), beacon.size(), -40, 1);
    CHECK(sta.connect_open(reinterpret_cast<const uint8_t*>("test"), 4, 2) == 0);
    auto auth = make_auth_resp(ap, mac, kAuthOpen, 2, 0);
    sta.rx_80211_frame(auth.data(), auth.size(), -40, 3);
    const auto& req = mr.tx_log.back().data;
    unsigned ht = 0;
    for (size_t i = 28; i + 2 <= req.size(); i += 2 + req[i + 1]) {
        CHECK(req[i] != 191);
        if (req[i] == 45) ht += req[i + 2] == 0x4e && req[i + 3] == 0x11 && req[i + 4] == 0x1b && req[i + 5] == 0xff && req[i + 6] == 0xff;
    }
    CHECK(ht == 1);
    sta.rx_80211_frame(reply.data(), reply.size(), -40, 4);
    CHECK(sta.state == WifiState::kConnected && sta.phy == Phy::Ht && used_phy == Phy::Ht);
    CHECK(used.width == 40 && used.secondary == 1 && used.streams == 2 && used.short_gi40 == short_gi && used.ampdu == 0x17);
}

void test_ht_amsdu() {
    const uint8_t mac[6] = {2, 0, 0, 0, 0, 1};
    const uint8_t ap[6] = {2, 0, 0, 0, 0, 2};
    for (int large : {0, 1, 2})
    for (Phy mode : {Phy::Legacy, Phy::Ht, Phy::Vht}) {
        MockRadio mr;
        WifiSta sta;
        uint32_t rng = 123;
        init_sta(sta, mr, rng, mac);
        sta.radio.set_phy = [](void*, Phy, const Channel&) { return true; };
        const bool five = mode == Phy::Vht;
        sta.radio.large_amsdu_tx = sta.radio.ampdu_64k = large != 0;
        CHECK(sta.set_freq_mhz(five ? 5745 : 2427) == 0);
        auto beacon = make_beacon(ap, "test", five ? 149 : 4, false, false);
        auto reply = make_assoc_resp(ap, mac, 0, 3);
        uint8_t ht[28] = {45, 26, 0, 0, 0, 0xff};
        uint8_t vht[14] = {191, 12, 0, 0, 0, 0, 0xfc, 0xff, 0, 0, 0xfc, 0xff};
        for (auto* frame : {&beacon, &reply}) {
            frame->insert(frame->end(), ht, ht + sizeof(ht));
            const bool limited = large == 2 && frame == &reply;
            vht[2] = limited ? 0 : 0x31;
            vht[4] = 0x80;
            vht[5] = limited ? 1 : 3;
            vht[6] = limited ? 0xfd : 0xfe;
            frame->insert(frame->end(), vht, vht + sizeof(vht));
            if (mode != Phy::Legacy) frame->insert(frame->end(), {221, 7, 0, 0x50, 0xf2, 2, 0, 1, 0});
        }
        sta.rx_80211_frame(beacon.data(), beacon.size(), -40, 1);
        CHECK(sta.connect_open(reinterpret_cast<const uint8_t*>("test"), 4, 2) == 0);
        auto auth = make_auth_resp(ap, mac, kAuthOpen, 2, 0);
        sta.rx_80211_frame(auth.data(), auth.size(), -40, 3);
        const auto& req = mr.tx_log.back().data;
        bool sent_ht = false, sent_vht = false;
        for (size_t i = 28; i + 2 <= req.size(); i += 2 + req[i + 1]) {
            if (req[i] == 45 && req[i + 1] == 26) CHECK(req[i + 4] == (large ? 23 : 28));
            sent_ht |= req[i] == 45 && req[i + 1] == 26;
            if (req[i] == 191 && req[i + 1] == 12) {
                const uint32_t caps = uint32_t(req[i + 2]) | (uint32_t(req[i + 3]) << 8) |
                                      (uint32_t(req[i + 4]) << 16) | (uint32_t(req[i + 5]) << 24);
                CHECK(((caps >> 23) & 7) == (large ? 3u : 0u));
                CHECK((caps & (3u << 19)) == 0);
                sent_vht = true;
            }
        }
        CHECK(sent_ht == (mode != Phy::Legacy) && sent_vht == five);
        sta.rx_80211_frame(reply.data(), reply.size(), -40, 4);
        CHECK(sta.state == WifiState::kConnected && sta.phy == mode);
        const bool enabled = five && large == 1;
        CHECK(sta.channel.large_mpdu == enabled);
        if (mode == Phy::Legacy) continue;
        if (five) {
            CHECK(sta.channel.sgi80 == (large != 2));
            CHECK(sta.channel.ldpc == (large != 2));
            CHECK(sta.channel.vht_mcs[0] == (large == 2 ? 1 : 2));
            CHECK(sta.channel.vht_ampdu_exponent == (large == 2 ? 3 : 7));
        }

        mr.tx_log.clear();
        std::vector<uint8_t> eth(1515, 0);
        std::memcpy(eth.data(), ap, 6);
        std::memcpy(eth.data() + 6, mac, 6);
        eth[12] = 8;
        CHECK(sta.tx_eth(eth.data(), eth.size()));
        eth[14] = 42;
        CHECK(sta.tx_eth(eth.data(), eth.size()));
        CHECK(mr.tx_log.empty() && sta.flush_tx() && mr.tx_log.size() == 1);
        const auto& tx = mr.tx_log.back().data;
        CHECK(tx.size() == 26 + 1524 + 1523 && tx[24] == 0x80 && tx[26 + 1523] == 0);
        std::vector<uint8_t> body(tx.begin() + 26, tx.end());
        for (unsigned offset : {0u, 1524u}) {
            std::memcpy(body.data() + offset, mac, 6);
            std::memcpy(body.data() + offset + 6, ap, 6);
        }
        auto rx = make_ap_data_plain(ap, mac, ap, body.data(), body.size(), true);
        rx[24] = 0x80;
        sta.rx_80211_frame(rx.data(), rx.size() - 1, -40, 5);
        CHECK(!sta.rx_eth_has_pending()); // malformed last subframe cannot publish the first
        sta.rx_80211_frame(rx.data(), rx.size(), -40, 6);
        const volatile uint8_t* frame;
        uint32_t len, token;
        CHECK(sta.rx_eth_pop(&frame, &len, &token) && len == eth.size() && frame[14] == 0);
        CHECK(sta.rx_eth_pop(&frame, &len, &token) && len == eth.size() && frame[14] == 42);
        CHECK(sta.rx_amsdu == 1 && sta.tx_amsdu == 1);
        CHECK(sta.tx_eth(eth.data(), eth.size()) && sta.flush_tx() && mr.tx_log.back().data[24] == 0);
        mr.tx_log.clear();
        for (unsigned n = 0; n < 5; ++n) CHECK(sta.tx_eth(eth.data(), eth.size()));
        CHECK(sta.flush_tx());
        CHECK(mr.tx_log.size() == (enabled ? 1u : 3u));
        if (enabled) CHECK(mr.tx_log.front().data.size() == 26 + 4 * 1524 + 1523);
    }
}

void test_5ghz_ap() {
    const uint8_t sta_mac[6] = {0x00, 0x24, 0x2b, 0xf2, 0xf2, 0x95};
    const uint8_t bssid[6]   = {0xDE, 0xAD, 0xBE, 0xEF, 0x51, 0x80};
    MockRadio mr;
    uint32_t rng = 0x51805180u;
    WifiSta sta;
    WifiRadio r{};
    r.name = "mock5g";
    std::memcpy(r.mac, sta_mac, 6);
    r.caps = kWifiCap2Ghz | kWifiCap5Ghz;
    r.ctx = &mr;
    r.set_freq = MockRadio::set_freq;
    r.set_bssid = MockRadio::set_bssid;
    r.set_filter = MockRadio::set_filter;
    r.tx_80211 = MockRadio::tx_80211;
    sta.init(r, det_rng, &rng);
    CHECK(sta.radio.freq_count == 37);

    // Tune to 5180 MHz (ch 36) and receive a 5 GHz beacon (no DS Param Set IE, like real 5GHz APs)
    CHECK(sta.set_freq_mhz(5180) == 0);
    std::vector<uint8_t> bcn(36, 0);
    wr_le16(&bcn[0], kFcTypeMgmt | kFcBeacon);
    std::memset(&bcn[4], 0xFF, 6);
    std::memcpy(&bcn[10], bssid, 6);
    std::memcpy(&bcn[16], bssid, 6);
    wr_le16(&bcn[34], kCapEss | kCapPrivacy);
    const char* ssid = "Fast5G";
    bcn.push_back(kIeSsid); bcn.push_back(6);
    bcn.insert(bcn.end(), ssid, ssid + 6);
    const uint8_t rsn[22] = {
        kIeRsn, 20, 1, 0,
        0x00, 0x0F, 0xAC, kCipherCcmp,
        1, 0, 0x00, 0x0F, 0xAC, kCipherCcmp,
        1, 0, 0x00, 0x0F, 0xAC, kAkmPsk, 0, 0
    };
    bcn.insert(bcn.end(), rsn, rsn + sizeof(rsn));
    sta.rx_80211_frame(bcn.data(), bcn.size(), -45, 100);
    CHECK(sta.bss_count == 1 && sta.bss[0].info.freq_mhz == 5180 && sta.bss[0].info.channel == 36);

    CHECK(sta.connect_wpa(reinterpret_cast<const uint8_t*>(ssid), 6, "TestPass5Ghz", 12, 200) == 0);
    CHECK(mr.cur_freq == 5180);
    auto ar = make_auth_resp(bssid, sta_mac, kAuthOpen, 2, 0);
    sta.rx_80211_frame(ar.data(), ar.size(), -45, 210);
    CHECK(sta.state == WifiState::kAssoc);
    const auto& assoc = mr.tx_log.back().data;
    CHECK((rd_le16(assoc.data() + 24) & kCapShortPre) == 0); // no CCK short preamble on 5 GHz
    // Verify OFDM-only Supported Rates IE and no Extended Supported Rates IE
    const uint8_t expected_5g_rates[8] = {0x8C, 0x12, 0x98, 0x24, 0xB0, 0x48, 0x60, 0x6C};
    bool found_5g_rates = false, found_ext_rates = false;
    for (size_t pos = 28; pos + 2 <= assoc.size(); ) {
        uint8_t id = assoc[pos], ilen = assoc[pos + 1];
        if (id == kIeSuppRates && ilen == 8 && std::memcmp(assoc.data() + pos + 2, expected_5g_rates, 8) == 0) {
            found_5g_rates = true;
        }
        if (id == kIeExtSuppRates) found_ext_rates = true;
        pos += 2u + ilen;
    }
    CHECK(found_5g_rates && !found_ext_rates);
}

void test_disassoc_during_auth() {
    const uint8_t mac[6] = {2, 1, 2, 3, 4, 5}, ap[6] = {2, 6, 7, 8, 9, 10};
    uint32_t rng = 42;
    MockRadio mr;
    WifiSta sta;
    init_sta(sta, mr, rng, mac);
    auto beacon = make_beacon(ap, "Cafe", 6, false, false);
    sta.rx_80211_frame(beacon.data(), beacon.size(), -42, 100);
    auto join = [&]() { return sta.connect_open(reinterpret_cast<const uint8_t*>("Cafe"), 4, 200); };
    CHECK(join() == 0);
    auto frame = make_auth_resp(ap, mac, kAuthOpen, 2, 0);
    frame.resize(26);
    wr_le16(frame.data(), kFcDisassoc);
    wr_le16(frame.data() + 24, 8);
    const auto deadline = sta.state_deadline_ms;
    const auto sent = mr.tx_log.size();
    sta.rx_80211_frame(frame.data(), frame.size(), -42, 210);
    CHECK(sta.state == WifiState::kAuth && sta.state_deadline_ms == deadline);
    sta.tick(deadline);
    CHECK(mr.tx_log.size() == sent + 1 && sta.retries == 1);
    auto auth = make_auth_resp(ap, mac, kAuthOpen, 2, 0);
    sta.rx_80211_frame(auth.data(), auth.size(), -42, deadline + 1);
    CHECK(sta.state == WifiState::kAssoc);
    sta.rx_80211_frame(frame.data(), frame.size(), -42, deadline + 2);
    CHECK(sta.state == WifiState::kError);
    CHECK(join() == 0);
    wr_le16(frame.data(), kFcDeauth);
    sta.rx_80211_frame(frame.data(), frame.size(), -42, 210);
    CHECK(sta.state == WifiState::kError);
}

// Time and an access point around the station: beacons, answers to probes and to an open association.
void run_ap(WifiSta& sta, MockRadio& mr, uint32_t& now, uint32_t ms, bool present) {
    const uint8_t ap[6]{0x10, 0x20, 0x30, 0x40, 0x50, 0x60};
    const auto beacon = make_beacon(ap, "Cafe", 6, false, false);
    for (const uint32_t end = now + ms; now != end; now += 50) {
        const auto sent = std::exchange(mr.tx_log, {});
        if (present && mr.cur_freq == 2437) {
            for (const Frame& f : sent) {
                const uint16_t type = rd_le16(f.data.data()) & (kFcTypeMask | kFcSubtypeMask);
                std::vector<uint8_t> reply;
                if (type == (kFcTypeMgmt | kFcAuth)) reply = make_auth_resp(ap, sta.radio.mac, kAuthOpen, 2, 0);
                else if (type == (kFcTypeMgmt | kFcAssocReq)) reply = make_assoc_resp(ap, sta.radio.mac, 0, 1);
                if (!reply.empty()) sta.rx_80211_frame(reply.data(), reply.size(), -42, now);
            }
            if (now % 100 == 0) sta.rx_80211_frame(beacon.data(), beacon.size(), -42, now);
        }
        sta.tick(now);
    }
}

void test_reconnect() {
    const uint8_t mac[6]{0, 0x24, 0x2b, 0xf2, 0xf2, 0x95};
    MockRadio mr;
    uint32_t rng = 5, now = 1000;
    WifiSta sta;
    init_sta(sta, mr, rng, mac);
    sta.radio.hears_beacons = true;
    // no network yet: the station keeps on looking
    CHECK(sta.connect_open(reinterpret_cast<const uint8_t*>("Cafe"), 4, now) == 0);
    run_ap(sta, mr, now, 20000, false);
    CHECK(sta.state != WifiState::kConnected && sta.reconnects >= 2);
    run_ap(sta, mr, now, 20000, true);
    CHECK(sta.state == WifiState::kConnected && sta.reconnects == 0);
    // an idle link stays up
    run_ap(sta, mr, now, 60000, true);
    CHECK(sta.state == WifiState::kConnected);
    // the access point disappears and comes back
    run_ap(sta, mr, now, 6000, false);
    CHECK(sta.state == WifiState::kConnected && sta.unheard > 0);
    run_ap(sta, mr, now, 2000, false);
    CHECK(sta.state == WifiState::kError && std::strcmp(sta.last_error, "beacon_loss") == 0);
    run_ap(sta, mr, now, 10000, true);
    CHECK(sta.state == WifiState::kConnected);
    // the end of a connection by the access point
    const uint8_t ap[6]{0x10, 0x20, 0x30, 0x40, 0x50, 0x60};
    auto deauth = make_auth_resp(ap, mac, 7, 0, 0);
    deauth.resize(26);
    wr_le16(deauth.data(), kFcTypeMgmt | kFcDeauth);
    sta.rx_80211_frame(deauth.data(), deauth.size(), -42, now);
    CHECK(sta.state == WifiState::kError);
    run_ap(sta, mr, now, 10000, true);
    CHECK(sta.state == WifiState::kConnected);
    // the radio off and on, then nothing more once the user leaves the network or does not want it
    CHECK(sta.set_radio_on(false) == 0);
    run_ap(sta, mr, now, 10000, true);
    CHECK(sta.state == WifiState::kIdle);
    CHECK(sta.set_radio_on(true) == 0);
    run_ap(sta, mr, now, 10000, true);
    CHECK(sta.state == WifiState::kConnected);
    sta.set_auto_reconnect(false);
    sta.rx_80211_frame(deauth.data(), deauth.size(), -42, now);
    run_ap(sta, mr, now, 70000, true);
    CHECK(sta.state == WifiState::kError);
    sta.set_auto_reconnect(true);
    sta.disconnect();
    run_ap(sta, mr, now, 70000, true);
    CHECK(sta.state == WifiState::kIdle);
}

void test_radio_replacement() {
    const uint8_t mac[6]{0, 0x24, 0x2b, 0xf2, 0xf2, 0x95};
    MockRadio first, next;
    uint32_t rng = 5, now = 1000;
    WifiSta sta;
    init_sta(sta, first, rng, mac);
    sta.radio.failed = [](void* ctx) { return static_cast<MockRadio*>(ctx)->replacement != nullptr; };
    sta.radio.restart = [](WifiRadio& r) {
        r.ctx = static_cast<MockRadio*>(r.ctx)->replacement;
        return true;
    };
    CHECK(sta.connect_open(reinterpret_cast<const uint8_t*>("Cafe"), 4, now) == 0);
    run_ap(sta, first, now, 10000, true);
    CHECK(sta.link_up());

    // All new traffic, including the scan and authentication, uses the replacement.
    first.tx_log.clear();
    first.replacement = &next;
    CHECK(sta.tick(now) == 100 && !sta.link_up());
    run_ap(sta, next, now, 10000, true);
    CHECK(sta.radio.ctx == &next && first.tx_log.empty() && sta.link_up());
}

void test_recovery() {
    static const uint16_t channels[]{2412, 5745};
    struct Test { bool dead = true; unsigned boots = 0, failures = 0; };
    Test t;
    WifiRadio radio{};
    radio.freqs = channels;
    radio.freq_count = 2;
    radio.ctx = &t;
    radio.failed = [](void* p) { return static_cast<Test*>(p)->dead; };
    radio.restart = [](WifiRadio& r) {
        auto* p = static_cast<Test*>(r.ctx);
        p->dead = ++p->boots <= p->failures;
        return !p->dead;
    };
    WifiSta s{};
    s.init(radio);
    s.state = WifiState::kConnected;
    s.want_link = true;
    s.target_ssid_len = 1;
    s.have_pmk = s.ptk_valid = s.gtk_valid = true;
    s.ptk[1] = s.gtk[2] = 1;
    s.eth_rx_tail = s.aggregate_len = s.subframes = 1;
    CHECK(s.tick(0xfffffff0u) == 100);
    CHECK(!s.link_up() && s.want_link && s.have_pmk);
    CHECK(!s.ptk_valid && !s.gtk_valid && !s.ptk[1] && !s.gtk[2]);
    CHECK(!s.aggregate_len && !s.eth_rx_tail && !t.boots);
    CHECK(s.tick(83) == 1);
    CHECK(s.tick(84) && t.boots == 1 && s.state == WifiState::kScanning);
    t.dead = true;
    s.tick(1000);
    s.disconnect();
    s.tick(1100);
    CHECK(t.boots == 2 && s.state == WifiState::kIdle && !s.pending_connect);
    t.dead = true;
    s.want_link = true;
    s.auto_reconnect = false;
    s.state = WifiState::kConnected;
    s.tick(1200);
    s.tick(1300);
    CHECK(s.state == WifiState::kIdle && !s.pending_connect && t.boots == 3);
    t.dead = true;
    t.failures = 10;
    s.tick(1500);
    CHECK(s.tick(1600) > 50000 && t.boots == 3);
    CHECK(s.tick(60100) == 1000 && t.boots == 4);
    CHECK(s.tick(61100) == 2000 && t.boots == 5);
    s.set_radio_on(false);
    CHECK(!s.tick(64000) && t.boots == 5);
    s.set_radio_on(true);
    t.failures = 5;
    s.tick(65000);
    CHECK(t.boots == 6 && s.state == WifiState::kIdle && !s.recovering);
    t.failures = 0;
    s.auto_reconnect = s.want_link = true;
    s.recover_radio(66000, true);
    CHECK(!s.recovering && s.pending_connect && s.state == WifiState::kScanning);
    s.auto_reconnect = false;
    s.recover_radio(66001, true);
    CHECK(!s.pending_connect && s.state == WifiState::kIdle);
}

} // namespace

int main() {
    test_radio_replacement();
    test_recovery();
    test_reconnect();
    test_frame_protection();
    test_open_ap();
    test_wep_shared_key();
    test_wpa2_psk_ccmp();
    test_no_random();
    test_5ghz_ap();
    test_disassoc_during_auth();
    test_wide_channels();
    test_ht_radio(true);
    test_ht_radio(false);
    test_ht_amsdu();
    test_rx_burst(false);
    test_rx_burst(true);
    test_block_ack();
    test_rate_8265();
    test_passive_dual_band();
    std::printf("test-wifi: %d passed, %d failed\n", g_passed, g_failed);
    return g_failed ? 1 : 0;
}
