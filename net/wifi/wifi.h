// Hardware-agnostic IEEE 802.11 Wi-Fi subsystem and station state machine
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stddef.h>
#include <stdint.h>
#include "wifi/ieee80211.h"

#ifndef KRNL_WIFI_HOST_TEST
#include "drivers/nic.h"
#else
// Minimal standalone definitions for host unit tests
namespace net {
enum class WifiSec : uint8_t { kOpen = 0, kWep, kWpa, kWpa2, kWpaWpa2 };
enum class WifiCipher : uint8_t { kNone = 0, kWep40, kWep104, kTkip, kCcmp };
enum class WifiState : uint8_t { kIdle = 0, kScanning, kAuth, kAssoc, kHandshake, kConnected, kError };
struct WifiBss {
    uint8_t    bssid[6]{};
    uint8_t    ssid_len = 0;
    uint8_t    ssid[32]{};
    uint16_t   freq_mhz = 0;
    uint8_t    channel = 0;
    int16_t    signal_dbm = 0;
    WifiSec    sec = WifiSec::kOpen;
    WifiCipher cipher = WifiCipher::kNone;
    bool       secure = false;
};
struct WifiStatus {
    WifiState  state = WifiState::kIdle;
    const char* error = nullptr;
    uint8_t    ssid_len = 0;
    uint8_t    ssid[32]{};
    uint8_t    bssid[6]{};
    uint16_t   freq_mhz = 0;
    uint8_t    channel = 0;
    int16_t    rssi_dbm = 0;
    WifiSec    sec = WifiSec::kOpen;
    WifiCipher cipher = WifiCipher::kNone;
    uint16_t   tx_rate_mbps = 0;
    bool       radio_on = true;
    bool       auto_reconnect = true;
    uint64_t   tx_frames = 0;
    uint64_t   rx_frames = 0;
    uint32_t   tx_mgmt = 0;
    uint32_t   rx_mgmt = 0;
    uint32_t   tx_crypto_err = 0;
    uint32_t   rx_crypto_err = 0;
    uint32_t   rx_group_pn = 0, rx_unicast_pn = 0;
    uint32_t   rx_group_invalid = 0, rx_unicast_invalid = 0;
    uint32_t   rx_group_ok = 0;
    char       hw_diag[320]{};
};
} // namespace net
#endif

namespace net::wifi {

// Radio capabilities advertised by hardware drivers (scales from 802.11b/g to 802.11ax/6GHz/fullmac)
constexpr uint32_t kWifiCap2Ghz     = 1u << 0;
constexpr uint32_t kWifiCap5Ghz     = 1u << 1;
constexpr uint32_t kWifiCap6Ghz     = 1u << 2;
constexpr uint32_t kWifiCapHwCrypto = 1u << 3; // hardware crypto offload (reserved)

// Minimal, orthogonal hardware driver interface.
// Drivers only implement radio primitives (freq, BSSID/filter, raw 802.11 TX/RX);
// all 802.11 MLME, scanning, security negotiation, and software crypto live in WifiSta.
enum class RxCrypto : uint8_t { Software, CcmpVerified, Reject };
enum class Phy : uint8_t { Legacy, Ht, Vht };

struct Channel {
    uint8_t vht_mcs[2]{};
    bool sgi80 = false;
    bool ldpc = false;
    uint8_t width = 20;
    bool large_mpdu = false;
    uint8_t streams = 1;
    uint8_t ampdu_exponent = 0, mpdu_spacing = 7; // Peer HT receive limits
    int8_t secondary = 0; // direction of the secondary 20 MHz channel
    uint8_t vht_ampdu_exponent = 0;
    uint8_t center80 = 0;
    bool short_gi40 = false; // the peer receives the short guard interval at 40 MHz
    uint8_t ampdu = 0;       // A-MPDU parameters of the peer
};

constexpr size_t kEthRxSlots = 32;
constexpr size_t kEthMaxFrame = 1536;

// One immediate Block Ack agreement per direction for best-effort (TID 0).
// Storage belongs to the radio so legacy drivers pay no reorder-buffer cost.
struct BlockAck {
    static constexpr unsigned window = 16;
    static constexpr unsigned max_window = 64;
    struct Slot {
        uint16_t len;
        bool ccmp_verified;
        uint32_t arrival;
        uint8_t data[3900];
    } slots[window]{};
    // Only radios negotiating a larger receive window need the additional
    // reorder slots and room to release a whole window into the Ethernet FIFO.
    struct Extension {
        Slot slots[max_window - window];
        uint8_t frames[2 * max_window - kEthRxSlots][kEthMaxFrame];
    };
    Extension* extra = nullptr;
    unsigned capacity() const { return extra ? max_window : window; }
    Slot& slot(unsigned seq) {
        const unsigned i = seq % capacity();
        return i < window ? slots[i] : extra->slots[i - window];
    }
    void clear_rx() {
        for (auto& s : slots) s.len = 0;
        if (extra) for (auto& s : extra->slots) s.len = 0;
    }

    uint16_t head = 0;
    unsigned rx_window = window;
    unsigned tx_window = window;
    bool rx = false, tx = false, requested = false, pending = false;
    bool rx_only = false;
    bool tx_amsdu = false;
    uint8_t token = 0;
    uint32_t deadline = 0;
    uint32_t tx_batches = 0, rx_frames = 0, notifications = 0;
};

struct WifiSta;

struct FullmacJoin {
    const uint8_t *bssid, *ssid;
    size_t ssid_len;
    uint16_t freq_mhz;
    WifiSec sec;
    WifiCipher pairwise, group;
    const uint8_t* ie; // RSN or WPA element of the association request
    size_t ie_len;
    const uint8_t* wep_key;
    size_t wep_key_len;
};

struct FullmacKey {
    WifiCipher cipher;
    uint8_t index;
    const uint8_t* peer; // null: the group key
    const uint8_t* key;  // TKIP: followed by the MIC keys of the AP and of the station
    size_t len;
    uint64_t rx_pn;      // of the last frame the AP has sent with it
};

// Radio whose firmware scans, associates and encrypts by itself. The key handshake and the choice of the AP stay in WifiSta.
struct FullmacOps {
    bool (*scan)(void* ctx, const uint8_t* ssid, size_t ssid_len) = nullptr; // no SSID: every network
    bool (*join)(void* ctx, const FullmacJoin& join) = nullptr;
    void (*leave)(void* ctx, const uint8_t bssid[6], uint16_t reason) = nullptr;
    bool (*set_key)(void* ctx, const FullmacKey& key) = nullptr; // after the frames sent before it
    bool (*tx_eth)(void* ctx, const uint8_t* frame, size_t len) = nullptr;
    // Hands events and frames to the fullmac_ functions of `sta`; ms until it has to be called again, 0 without a timer
    uint32_t (*poll)(void* ctx, WifiSta& sta, uint32_t now_ms) = nullptr;
    int16_t (*rssi)(void* ctx) = nullptr;
};

struct WifiRadio {
    const char*     name = nullptr;
    uint8_t         mac[6]{};
    uint32_t        caps = kWifiCap2Ghz;
    const uint16_t* freqs = nullptr;   // supported frequencies in MHz (null => 2.4GHz ch 1..13)
    size_t          freq_count = 0;
    uint32_t        irq = 0;           // PCI/platform IRQ line (0 = none)
    void*           ctx = nullptr;

    bool (*set_freq)(void* ctx, uint16_t freq_mhz) = nullptr;
    void (*set_bssid)(void* ctx, const uint8_t bssid[6]) = nullptr;
    void (*set_aid)(void* ctx, uint16_t aid) = nullptr;
    void (*set_filter)(void* ctx, bool promisc_mgmt) = nullptr;
    bool (*set_radio)(void* ctx, bool on) = nullptr; // optional
    bool firmware_pn = false; // Firmware supplies the CCMP header and advances the TX packet number.
    bool rx_mic_stripped = false; // Only for verified pairwise CCMP frames.
    bool (*tx_ccmp)(void* ctx, const uint8_t* frame, size_t len, const uint8_t tk[16]) = nullptr;
    bool (*tx_80211)(void* ctx, const uint8_t* frame, size_t len, bool is_mgmt) = nullptr;
    bool (*rx_has_pending)(void* ctx) = nullptr;
    bool (*rx_80211)(void* ctx, const uint8_t** frame_out, uint32_t* len_out,
                     int16_t* rssi_dbm_out, uint32_t* token_out) = nullptr;
    bool (*set_rx_ccmp)(void* ctx, const uint8_t tk[16]) = nullptr;
    // A driver that verifies group CCMP must retain the IV and MIC for the station.
    bool (*set_group_ccmp)(void* ctx, uint8_t id, const uint8_t gtk[16]) = nullptr;
    // Called only on the original receive buffer before repost or reordering.
    RxCrypto (*rx_crypto)(void* ctx, const uint8_t* frame, size_t len) = nullptr;
    void (*rx_repost)(void* ctx, uint32_t token) = nullptr;
    void (*ack_irq)(void* ctx) = nullptr;
    void (*tx_poll)(void* ctx) = nullptr;
    void (*maintain)(void* ctx, uint32_t now_ms) = nullptr; // optional, at least once a second
    void (*diag)(void* ctx, char* buf, size_t max_len) = nullptr; // optional one-line hardware diag
    void (*stop)(void* ctx) = nullptr;
    void (*destroy)(void* ctx) = nullptr;
    // Paired with restart for PCI D3/D0 transitions. Keep DMA buffers and the IRQ claim.
    void (*suspend)(void* ctx) = nullptr;
    // A failed radio may replace its context at a station timer boundary.
    bool (*failed)(void* ctx) = nullptr;
    bool (*restart)(WifiRadio& radio) = nullptr;
    uint16_t (*tx_rate)(void* ctx) = nullptr;
    void (*set_ofdm_rates)(void* ctx, uint8_t mask) = nullptr;
    bool large_amsdu_tx = false;
    bool (*tx_busy)(void* ctx) = nullptr;
    void (*limit_channel)(void* ctx, uint16_t freq, Channel& channel) = nullptr;
    bool vht_tx_mcs9 = false;
    bool (*set_phy)(void* ctx, Phy mode, const Channel& channel) = nullptr;
    bool ampdu_64k = false;
    bool (*tx_pending)(void* ctx) = nullptr;
    BlockAck* ba = nullptr;
    bool (*configure_ba)(void* ctx, bool tx, uint16_t ssn, unsigned window) = nullptr;
    void (*kick_ba)(void* ctx) = nullptr;
    Phy max_phy = Phy::Vht;
    uint16_t ht_caps = 0;    // more HT capabilities than width, power save and streams
    uint8_t ampdu = 0x1c;    // A-MPDU parameters: size in 8 KiB << bits 0-1, spacing in bits 2-4
    bool ofdm_only = false;  // cannot join an 802.11b access point
    bool prefer_5ghz = false;
    bool hears_beacons = false; // passes on every beacon of the own access point, silence means that it is gone
    bool passive_scan = false; // only join recently observed, on-channel beacons
    bool prefer_strong_5ghz = false;
    bool (*tx_congested)(void* ctx) = nullptr;
    const FullmacOps* fullmac = nullptr; // instead of the functions for 802.11 frames and channels
};

constexpr size_t kMaxBss      = 32;
constexpr size_t kLargeAmsdu = 7935;
constexpr size_t kAmsduMax = 3839;

// Internal BSS entry with full cipher/RSN metadata for automatic security negotiation.
struct BssEntry {
    WifiBss    info{};
    Phy phy = Phy::Legacy;
    Channel channel{};
    uint8_t    ofdm_rates = 0; // bits in order of increasing legacy OFDM rate
    WifiCipher group_cipher = WifiCipher::kNone;
    WifiCipher rsn_pairwise = WifiCipher::kNone;
    WifiCipher rsn_group    = WifiCipher::kNone;
    WifiCipher wpa_pairwise = WifiCipher::kNone;
    WifiCipher wpa_group    = WifiCipher::kNone;
    bool       has_rsn = false;
    bool       has_wpa = false;
    uint32_t   last_seen_ms = 0;
};

enum class TargetAuth : uint8_t { kNone = 0, kOpen, kWep, kWpa };

// Hardware-agnostic 802.11 Station (STA) engine.
struct WifiSta {
    WifiRadio radio{};
    bool (*rng_fn)(void* ctx, uint8_t* out, size_t len) = nullptr; // false while there are no good random numbers
    void* rng_ctx = nullptr;

    WifiState   state = WifiState::kIdle;
    const char* last_error = nullptr;
    bool        radio_on = true;
    bool        auto_reconnect = true;

    uint32_t recovery_at = 0, recovery_window = 0;
    unsigned recovery_attempts = 0;
    bool recovering = false;

    // Scan state
    BssEntry bss[kMaxBss]{};
    size_t   bss_count = 0;
    size_t   scan_idx = 0;
    uint32_t scan_next_ms = 0;
    bool     scan_done = false; // fullmac
    uint16_t cur_freq_mhz = 2412;

    // Pending / active target credentials
    TargetAuth target_auth = TargetAuth::kNone;
    uint8_t    target_ssid[32]{};
    uint8_t    target_ssid_len = 0;
    uint8_t    wep_key[13]{};
    size_t     wep_key_len = 0;
    uint8_t    pmk[32]{};
    bool       have_pmk = false;
    bool       pending_connect = false;
    bool       want_link = false;       // from connect_*() to disconnect()
    bool       reconnect_armed = false;
    uint32_t   reconnect_ms = 0;
    uint8_t    reconnects = 0;          // in a row
    uint32_t   heard_ms = 0;            // last frame of the access point
    uint8_t    unheard = 0;             // probes without an answer

    // Active association state
    uint8_t    bssid[6]{};
    uint16_t   assoc_id = 0;
    int16_t    rssi_dbm = 0;
    WifiSec    active_sec = WifiSec::kOpen;
    WifiCipher pairwise_cipher = WifiCipher::kNone;
    WifiCipher group_cipher = WifiCipher::kNone;
    bool       use_wpa2 = false;
    bool       wep_shared_key = false;
    Phy phy = Phy::Legacy;
    Channel channel{};
    uint8_t aggregate[kLargeAmsdu]{};
    size_t aggregate_len = 0;
    uint32_t aggregate_since = 0;
    unsigned subframes = 0;
    uint32_t tx_amsdu = 0, rx_amsdu = 0;
    uint16_t qos_seq = 0;
    uint16_t   tx_seq = 0;
    uint32_t   state_deadline_ms = 0;
    uint8_t    retries = 0;

    // Our advertised RSN / WPA IE (sent in Assoc Req and EAPOL Msg 2)
    uint8_t    sec_ie[32]{};
    size_t     sec_ie_len = 0;

    // Crypto keys & replay counters
    uint8_t    snonce[32]{};
    uint8_t    anonce[32]{};
    uint8_t    ptk[64]{}; // KCK[16], KEK[16], TK[16], RX_MIC[8], TX_MIC[8]
    uint8_t    pending_ptk[64]{}; // derived on EAPOL M1, committed only after M3 MIC verifies
    bool       has_pending_ptk = false;
    bool       ptk_valid = false;
    bool       ptk_fresh = false; // derived, but not installed yet
    uint8_t    gtk[32]{}; // TK[16], RX_MIC[8], TX_MIC[8]
    uint8_t    gtk_id = 1;
    bool       gtk_valid = false;
    uint64_t   tx_pn = 1;
    uint64_t   rx_pn_unicast[16]{};
    uint16_t   rx_pn_unicast_init_mask = 0;
    uint64_t   rx_pn_group = 0;
    bool       rx_pn_group_init = false;
    uint32_t   wep_iv = 1;
    uint64_t   last_eapol_replay = 0;
    bool       have_eapol_replay = false;

    // Stats
    uint64_t   tx_frames = 0;
    uint64_t   rx_frames = 0;
    uint32_t   tx_mgmt = 0;
    uint32_t   rx_mgmt = 0;
    uint32_t   tx_crypto_err = 0;
    uint32_t   rx_crypto_err = 0;
    uint32_t   rx_group_pn = 0, rx_unicast_pn = 0;
    uint32_t   rx_group_invalid = 0, rx_unicast_invalid = 0;
    uint32_t   rx_group_ok = 0;
    uint32_t   last_now_ms = 0;

    // Decrypted 802.3 Ethernet RX queue
    unsigned rx_slots() const {
        return radio.ba && radio.ba->extra ? 2 * BlockAck::max_window : kEthRxSlots;
    }
    uint8_t* rx_buffer(unsigned i) {
        return i < kEthRxSlots ? eth_rx_buf[i] : radio.ba->extra->frames[i - kEthRxSlots];
    }
    uint8_t    eth_rx_buf[kEthRxSlots][kEthMaxFrame]{};
    uint16_t   eth_rx_len[2 * BlockAck::max_window]{};
    uint8_t    eth_rx_head = 0;
    uint8_t    eth_rx_tail = 0;

    void init(const WifiRadio& r, bool (*rng)(void*, uint8_t*, size_t) = nullptr, void* rctx = nullptr);
    int32_t start_scan(uint32_t now_ms);
    int32_t connect_open(const uint8_t* ssid, size_t ssid_len, uint32_t now_ms);
    int32_t connect_wep(const uint8_t* ssid, size_t ssid_len, const uint8_t* key, size_t key_len, uint32_t now_ms);
    int32_t connect_wpa(const uint8_t* ssid, size_t ssid_len, const char* pass, size_t pass_len, uint32_t now_ms);
    int32_t disconnect();
    int32_t set_radio_on(bool on);
    int32_t set_freq_mhz(uint16_t freq_mhz);
    void    set_auto_reconnect(bool on) { auto_reconnect = on; }

    // Drives scan channel hopping and auth/assoc/handshake timers. Returns next wake delta in ms (0 = idle).
    uint32_t tick(uint32_t now_ms);
    uint32_t tick_radio(uint32_t now_ms);
    uint32_t recover_radio(uint32_t now_ms, bool resume = false);
    uint32_t tick_fullmac(uint32_t now_ms);
    uint32_t supervise(uint32_t now_ms);
    uint32_t reconnect(uint32_t now_ms);
    uint32_t end_scan(uint32_t now_ms);
    // Drains pending 802.11 frames from the radio.
    void poll_rx(uint32_t now_ms);
    // Feeds a single received 802.11 frame directly (useful for radio poll & host tests).
    void rx_80211_frame(const uint8_t* frame, size_t len, int16_t rssi_dbm, uint32_t now_ms, bool ccmp_verified = false);
    // Sends an 802.3 Ethernet frame (encapsulates to 802.11 + encrypts).
    bool flush_tx();
    bool tx_eth(const uint8_t* eth_frame, size_t len);

    bool rx_eth_has_pending() const { return eth_rx_head != eth_rx_tail; }
    bool rx_eth_pop(const volatile uint8_t** frame_out, uint32_t* len_out, uint32_t* token_out);
    void rx_eth_repost(uint32_t token);

    // From FullmacOps::poll
    void fullmac_bss(const uint8_t bssid[6], uint16_t capability, uint16_t freq_mhz, const uint8_t* ies, size_t len, int16_t rssi_dbm);
    void fullmac_scan_done() { scan_done = true; }
    void fullmac_joined();
    void fullmac_link_lost(const char* why);
    bool fullmac_rx_room() const { return ((eth_rx_tail + 1u) & (rx_slots() - 1u)) != eth_rx_head; }
    void fullmac_rx_eth(const uint8_t* frame, size_t len);

    bool link_up() const { return state == WifiState::kConnected; }
    bool get_bss(uint32_t index, WifiBss* out) const;
    void get_status(WifiStatus* out) const;

    // Helpers exposed for unit testing
    static size_t eth_to_80211_plain(const uint8_t* eth, size_t eth_len, uint8_t* llc_out, size_t max_out);
    static size_t llc_to_eth(const uint8_t da[6], const uint8_t sa[6], const uint8_t* llc, size_t llc_len,
                             uint8_t* eth_out, size_t max_out, uint16_t* ethertype_out);
};

// Human-readable name helpers for status/scan text formatting
const char* wifi_state_str(WifiState s);
const char* wifi_sec_str(WifiSec s);
const char* wifi_cipher_str(WifiCipher c);

#ifndef KRNL_WIFI_HOST_TEST
// Wraps a WifiRadio into a net-srv NicDev (with WifiOps populated).
NicDev* wifi_create_nic(abi::IoRing& ring, const WifiRadio& radio);
#endif

} // namespace net::wifi
