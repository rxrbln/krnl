// Freestanding Bluetooth HCI Core & State Machine for krnl bt-srv
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "bt/core/hci.h"

namespace bt {

namespace {

inline uint16_t get_le16(const uint8_t* p) {
    return static_cast<uint16_t>(p[0]) | (static_cast<uint16_t>(p[1]) << 8);
}

inline uint32_t get_le24(const uint8_t* p) {
    return static_cast<uint32_t>(p[0]) |
           (static_cast<uint32_t>(p[1]) << 8) |
           (static_cast<uint32_t>(p[2]) << 16);
}

inline uint32_t get_le32(const uint8_t* p) {
    return static_cast<uint32_t>(p[0]) |
           (static_cast<uint32_t>(p[1]) << 8) |
           (static_cast<uint32_t>(p[2]) << 16) |
           (static_cast<uint32_t>(p[3]) << 24);
}

inline void put_le16(uint8_t* p, uint16_t v) {
    p[0] = static_cast<uint8_t>(v & 0xFFu);
    p[1] = static_cast<uint8_t>((v >> 8) & 0xFFu);
}

inline void copy_bytes(uint8_t* dst, const uint8_t* src, size_t n) {
    for (size_t i = 0; i < n; ++i) dst[i] = src[i];
}

inline void zero_bytes(uint8_t* dst, size_t n) {
    for (size_t i = 0; i < n; ++i) dst[i] = 0u;
}

inline BdAddr read_bdaddr(const uint8_t* p) {
    BdAddr a{};
    for (int i = 0; i < 6; ++i) a.b[i] = p[i];
    return a;
}

inline void write_bdaddr(uint8_t* p, const BdAddr& a) {
    for (int i = 0; i < 6; ++i) p[i] = a.b[i];
}

inline void copy_name(char dst[64], const uint8_t* src, size_t len) {
    if (len == 0) return;
    size_t n = (len < 63u) ? len : 63u;
    size_t actual = 0;
    while (actual < n && src[actual] != 0u) {
        dst[actual] = static_cast<char>(src[actual]);
        ++actual;
    }
    dst[actual] = '\0';
}

inline void update_cod_flags(DeviceInfo* dev, uint32_t cod) {
    dev->cod = cod;
    const uint8_t major_dev = static_cast<uint8_t>((cod >> 8) & 0x1Fu);
    if (major_dev == 0x05u) {
        // Major Device Class: Peripheral (HID keyboard/mouse/gamepad)
        dev->has_hid = true;
    } else if (major_dev == 0x04u) {
        // Major Device Class: Audio/Video
        const uint8_t minor_dev = static_cast<uint8_t>((cod >> 2) & 0x3Fu);
        // Headset, Hands-free, Headphones, Portable Audio, HiFi Audio, Loudspeaker
        if (minor_dev == 0x01u || minor_dev == 0x02u || minor_dev == 0x05u ||
            minor_dev == 0x06u || minor_dev == 0x07u || minor_dev == 0x0Au) {
            dev->has_a2dp_sink = true;
        }
    }
}

constexpr uint32_t kInitCmdTimeoutMs = 2000u;
constexpr uint8_t  kMaxInitRetries   = 3u;

} // namespace

Hci::Hci(HciTransport* transport) : transport_(transport) {}

void Hci::set_transport(HciTransport* transport) {
    transport_ = transport;
}

void Hci::set_callbacks(const Callbacks& cb) {
    cb_ = cb;
}

void Hci::set_security_handler(const SecurityHandler& sec) {
    sec_ = sec;
}

void Hci::set_acl_rx_callback(void (*fn)(void* ctx, uint16_t conn_handle,
                                         const uint8_t* data, size_t len),
                              void* ctx) {
    acl_rx_fn_ = fn;
    acl_rx_ctx_ = ctx;
}

void Hci::set_disconnect_callback(void (*fn)(void* ctx, uint16_t conn_handle, uint8_t reason),
                                  void* ctx) {
    disconn_fn_ = fn;
    disconn_ctx_ = ctx;
}

bool Hci::init(uint32_t now_ms) {
    if (!transport_ || !transport_->is_up()) {
        init_state_ = InitState::kError;
        return false;
    }
    device_count_ = 0;
    for (size_t i = 0; i < kMaxConns; ++i) {
        conns_[i] = Connection{};
    }
    le_scan_pending_enable_ = false;
    classic_auth_handle_ = kNoClassicAuth;
    init_retries_ = 0;
    init_state_ = InitState::kReset;
    init_cmd_sent_ms_ = now_ms;
    return send_cmd(kHciOpReset, nullptr, 0);
}

void Hci::advance_init(uint32_t now_ms) {
    init_cmd_sent_ms_ = now_ms;
    init_retries_ = 0;
    switch (init_state_) {
    case InitState::kReset:
        init_state_ = InitState::kReadBdAddr;
        send_cmd(kHciOpReadBdAddr, nullptr, 0);
        break;
    case InitState::kReadBdAddr:
        init_state_ = InitState::kReadLocalVersion;
        send_cmd(kHciOpReadLocalVersionInfo, nullptr, 0);
        break;
    case InitState::kReadLocalVersion:
        init_state_ = InitState::kReadBufferSize;
        send_cmd(kHciOpReadBufferSize, nullptr, 0);
        break;
    case InitState::kReadBufferSize: {
        init_state_ = InitState::kSetEventMask;
        // Enable standard Classic + SSP + LE Meta events (bit 61 = LE Meta Event)
        const uint8_t mask[8] = {
            0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu, 0x1Fu, 0x20u
        };
        send_cmd(kHciOpSetEventMask, mask, 8);
        break;
    }
    case InitState::kSetEventMask: {
        init_state_ = InitState::kWriteSimplePairing;
        const uint8_t mode = 0x01u;
        send_cmd(kHciOpWriteSimplePairingMode, &mode, 1);
        break;
    }
    case InitState::kWriteSimplePairing: {
        init_state_ = InitState::kWriteLeHostSupported;
        const uint8_t params[2] = {0x01u, 0x00u}; // LE_Supported_Host=1, Simultaneous=0
        send_cmd(kHciOpWriteLeHostSupported, params, 2);
        break;
    }
    case InitState::kWriteLeHostSupported:
        init_state_ = InitState::kLeReadBufferSize;
        send_cmd(kHciOpLeReadBufferSize, nullptr, 0);
        break;
    case InitState::kLeReadBufferSize:
        init_state_ = InitState::kReady;
        if (cb_.on_ready) cb_.on_ready(cb_.ctx);
        break;
    default:
        break;
    }
}

void Hci::poll(uint32_t now_ms) {
    if (!transport_ || !transport_->is_up()) return;

    uint8_t evt_buf[kEventBufCap];
    for (int iter = 0; iter < 16; ++iter) {
        const size_t n = transport_->poll_event(evt_buf, sizeof(evt_buf));
        if (n == 0) break;
        handle_event(evt_buf, n, now_ms);
    }

    uint8_t acl_buf[kMaxAclFrag + 4];
    for (int iter = 0; iter < 32; ++iter) {
        const size_t n = transport_->poll_acl(acl_buf, sizeof(acl_buf));
        if (n == 0) break;
        handle_acl_packet(acl_buf, n);
    }

    uint8_t sco_buf[260];
    for (int iter = 0; iter < 16; ++iter) {
        const size_t n = transport_->poll_sco(sco_buf, sizeof(sco_buf));
        if (n < 3u) break;
        const uint16_t sco_handle = get_le16(sco_buf) & 0x0FFFu;
        const uint8_t sco_len = sco_buf[2];
        if (n >= static_cast<size_t>(3u + sco_len) && cb_.on_sco_rx) {
            cb_.on_sco_rx(cb_.ctx, sco_handle, sco_buf + 3, sco_len);
        }
    }

    // Periodic init timeout retry
    if (now_ms > 0 && init_state_ != InitState::kUninitialized &&
        init_state_ != InitState::kReady && init_state_ != InitState::kError) {
        if ((now_ms - init_cmd_sent_ms_) >= kInitCmdTimeoutMs) {
            if (init_retries_ < kMaxInitRetries) {
                ++init_retries_;
                init_cmd_sent_ms_ = now_ms;
                // Re-send current init step
                switch (init_state_) {
                case InitState::kReset:
                    send_cmd(kHciOpReset, nullptr, 0);
                    break;
                case InitState::kReadBdAddr:
                    send_cmd(kHciOpReadBdAddr, nullptr, 0);
                    break;
                case InitState::kReadLocalVersion:
                    send_cmd(kHciOpReadLocalVersionInfo, nullptr, 0);
                    break;
                case InitState::kReadBufferSize:
                    send_cmd(kHciOpReadBufferSize, nullptr, 0);
                    break;
                case InitState::kSetEventMask: {
                    const uint8_t mask[8] = {
                        0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu, 0x1Fu, 0x20u
                    };
                    send_cmd(kHciOpSetEventMask, mask, 8);
                    break;
                }
                case InitState::kWriteSimplePairing: {
                    const uint8_t mode = 0x01u;
                    send_cmd(kHciOpWriteSimplePairingMode, &mode, 1);
                    break;
                }
                case InitState::kWriteLeHostSupported: {
                    const uint8_t params[2] = {0x01u, 0x00u};
                    send_cmd(kHciOpWriteLeHostSupported, params, 2);
                    break;
                }
                case InitState::kLeReadBufferSize:
                    send_cmd(kHciOpLeReadBufferSize, nullptr, 0);
                    break;
                default:
                    break;
                }
            } else {
                init_state_ = InitState::kError;
            }
        }
    }
}

bool Hci::send_cmd(uint16_t opcode, const uint8_t* params, uint8_t param_len) {
    if (!transport_ || !transport_->is_up()) return false;
    uint8_t buf[3 + 255];
    put_le16(buf, opcode);
    buf[2] = param_len;
    if (param_len > 0 && params) {
        copy_bytes(buf + 3, params, param_len);
    }
    return transport_->send_cmd(buf, static_cast<size_t>(3u + param_len));
}

bool Hci::send_acl(uint16_t conn_handle, const uint8_t* data, size_t len) {
    if (!transport_ || !transport_->is_up() || !data || len == 0) return false;
    Connection* c = find_conn_mut(conn_handle);
    uint16_t mtu = acl_mtu_;
    if (c && c->link_type == LinkType::kLe && le_acl_mtu_ > 0) {
        mtu = le_acl_mtu_;
    }
    if (mtu == 0) mtu = 251;
    if (mtu > kMaxAclFrag) mtu = static_cast<uint16_t>(kMaxAclFrag);

    uint8_t pkt[4 + kMaxAclFrag];
    size_t offset = 0;
    bool first = true;
    while (offset < len) {
        size_t chunk = len - offset;
        if (chunk > mtu) chunk = mtu;
        // PB=0x02 (first auto-flushable) for first fragment, PB=0x01 (continuing) thereafter
        const uint16_t pb = first ? 0x2000u : 0x1000u;
        const uint16_t hdr_handle = static_cast<uint16_t>((conn_handle & 0x0FFFu) | pb);
        put_le16(pkt, hdr_handle);
        put_le16(pkt + 2, static_cast<uint16_t>(chunk));
        copy_bytes(pkt + 4, data + offset, chunk);
        if (!transport_->send_acl(pkt, 4u + chunk)) return false; // the peer drops a PDU without its end at the next start
        if (c) ++c->tx_inflight;
        offset += chunk;
        first = false;
    }
    return true;
}

bool Hci::send_sco(uint16_t sco_handle, const uint8_t* data, size_t len) {
    if (!transport_ || !transport_->is_up() || !data || len == 0u || len > 255u) return false;
    uint8_t pkt[3 + 255];
    put_le16(pkt, sco_handle & 0x0FFFu);
    pkt[2] = static_cast<uint8_t>(len);
    copy_bytes(pkt + 3, data, len);
    return transport_->send_sco(pkt, 3u + len);
}

bool Hci::setup_sco_connection(uint16_t acl_handle, bool transparent_msbc) {
    // HCI_Setup_Synchronous_Connection (17 bytes):
    // 8000 B/s TX/RX bandwidth, voice setting 0x0060 (CVSD) or 0x0003 (Transparent mSBC)
    uint8_t p[17]{};
    put_le16(p + 0, acl_handle & 0x0FFFu);
    // TX bandwidth = 8000 (0x00001F40)
    p[2] = 0x40u; p[3] = 0x1Fu; p[4] = 0x00u; p[5] = 0x00u;
    // RX bandwidth = 8000
    p[6] = 0x40u; p[7] = 0x1Fu; p[8] = 0x00u; p[9] = 0x00u;
    // Max latency (ms): 13 ms for mSBC T2, 10 ms for CVSD S3
    put_le16(p + 10, transparent_msbc ? 0x000Du : 0x000Au);
    // Voice setting: 0x0003 transparent (mSBC), 0x0060 CVSD 16-bit linear
    put_le16(p + 12, transparent_msbc ? 0x0003u : 0x0060u);
    // Retransmission effort: 0x02 (quality) for mSBC, 0x01 (power) for CVSD
    p[14] = transparent_msbc ? 0x02u : 0x01u;
    // Packet types: EV3/2-EV3 (0x0380 = exclude 3-EV3/2-EV5/3-EV5)
    put_le16(p + 15, 0x0380u);
    return send_cmd(kHciOpSetupSyncConn, p, sizeof(p));
}

bool Hci::accept_sco_connection(const BdAddr& addr, bool transparent_msbc) {
    // HCI_Accept_Synchronous_Connection_Request (21 bytes)
    uint8_t p[21]{};
    write_bdaddr(p + 0, addr);
    p[6] = 0x40u; p[7] = 0x1Fu; p[8] = 0x00u; p[9] = 0x00u;
    p[10] = 0x40u; p[11] = 0x1Fu; p[12] = 0x00u; p[13] = 0x00u;
    put_le16(p + 14, transparent_msbc ? 0x000Du : 0x000Au);
    put_le16(p + 16, transparent_msbc ? 0x0003u : 0x0060u);
    p[18] = transparent_msbc ? 0x02u : 0x01u;
    put_le16(p + 19, 0x0380u);
    return send_cmd(kHciOpAcceptSyncConnReq, p, sizeof(p));
}

// --- Discovery commands ---

bool Hci::start_inquiry(uint8_t length_1280ms, uint8_t max_responses) {
    // GIAC LAP = 0x9E8B33 (little-endian: 0x33, 0x8B, 0x9E)
    const uint8_t params[5] = {
        0x33u, 0x8Bu, 0x9Eu,
        length_1280ms,
        max_responses,
    };
    return send_cmd(kHciOpInquiry, params, sizeof(params));
}

bool Hci::cancel_inquiry() {
    return send_cmd(kHciOpInquiryCancel, nullptr, 0);
}

bool Hci::request_remote_name(const BdAddr& addr, uint8_t page_scan_rep_mode,
                              uint16_t clock_offset) {
    uint8_t params[10];
    write_bdaddr(params, addr);
    params[6] = page_scan_rep_mode;
    params[7] = 0x00u; // Reserved
    put_le16(params + 8, clock_offset);
    return send_cmd(kHciOpRemoteNameReq, params, sizeof(params));
}

bool Hci::set_le_scan_parameters(bool active, uint16_t interval, uint16_t window,
                                 uint8_t own_addr_type, uint8_t filter_policy) {
    uint8_t params[7];
    params[0] = active ? 0x01u : 0x00u;
    put_le16(params + 1, interval);
    put_le16(params + 3, window);
    params[5] = own_addr_type;
    params[6] = filter_policy;
    return send_cmd(kHciOpLeSetScanParameters, params, sizeof(params));
}

bool Hci::set_le_scan_enable(bool enable, bool filter_duplicates) {
    const uint8_t params[2] = {
        static_cast<uint8_t>(enable ? 0x01u : 0x00u),
        static_cast<uint8_t>(filter_duplicates ? 0x01u : 0x00u),
    };
    return send_cmd(kHciOpLeSetScanEnable, params, sizeof(params));
}

bool Hci::start_le_scan(bool active, uint16_t interval, uint16_t window) {
    // Ensure LE Meta subevents (ConnComplete, AdvReport, EnhConnComplete) are unmasked
    const uint8_t le_mask[8] = {0x1Fu, 0x02u, 0x00u, 0x00u, 0x00u, 0x00u, 0x00u, 0x00u};
    (void)send_cmd(kHciOpLeSetEventMask, le_mask, sizeof(le_mask));
    le_scan_pending_enable_ = true;
    if (!set_le_scan_parameters(active, interval, window)) {
        le_scan_pending_enable_ = false;
        return false;
    }
    return true;
}

bool Hci::stop_le_scan() {
    le_scan_pending_enable_ = false;
    return set_le_scan_enable(false, false);
}

// --- Connection commands ---

bool Hci::create_connection(const BdAddr& addr, uint16_t pkt_type,
                            uint8_t page_scan_rep, uint16_t clock_offset,
                            uint8_t allow_role_switch) {
    uint8_t params[13];
    write_bdaddr(params, addr);
    put_le16(params + 6, pkt_type);
    params[8] = page_scan_rep;
    params[9] = 0x00u; // Reserved
    put_le16(params + 10, clock_offset);
    params[12] = allow_role_switch;
    return send_cmd(kHciOpCreateConnection, params, sizeof(params));
}

bool Hci::disconnect(uint16_t conn_handle, uint8_t reason) {
    uint8_t params[3];
    put_le16(params, conn_handle);
    params[2] = reason;
    return send_cmd(kHciOpDisconnect, params, sizeof(params));
}

bool Hci::accept_connection_request(const BdAddr& addr, uint8_t role) {
    uint8_t params[7];
    write_bdaddr(params, addr);
    params[6] = role;
    return send_cmd(kHciOpAcceptConnectionReq, params, sizeof(params));
}

bool Hci::le_create_connection(const BdAddr& addr, AddrType peer_type,
                               uint16_t scan_interval, uint16_t scan_window,
                               uint16_t conn_interval_min, uint16_t conn_interval_max,
                               uint16_t latency, uint16_t supervision_timeout) {
    uint8_t params[25];
    put_le16(params + 0, scan_interval);
    put_le16(params + 2, scan_window);
    params[4] = 0x00u; // Initiator_Filter_Policy: use Peer_Address
    params[5] = static_cast<uint8_t>(peer_type);
    write_bdaddr(params + 6, addr);
    params[12] = 0x00u; // Own_Address_Type: Public
    put_le16(params + 13, conn_interval_min);
    put_le16(params + 15, conn_interval_max);
    put_le16(params + 17, latency);
    put_le16(params + 19, supervision_timeout);
    put_le16(params + 21, 0x0000u); // Min CE Length
    put_le16(params + 23, 0x0000u); // Max CE Length
    return send_cmd(kHciOpLeCreateConnection, params, sizeof(params));
}

bool Hci::le_create_connection_cancel() {
    return send_cmd(kHciOpLeCreateConnectionCancel, nullptr, 0);
}

// --- Security command helpers ---

bool Hci::send_pin_reply(const BdAddr& addr, const char* pin, uint8_t pin_len) {
    uint8_t params[23];
    zero_bytes(params, sizeof(params));
    write_bdaddr(params, addr);
    if (pin_len > 16u) pin_len = 16u;
    params[6] = pin_len;
    if (pin && pin_len > 0) {
        for (uint8_t i = 0; i < pin_len; ++i) {
            params[7 + i] = static_cast<uint8_t>(pin[i]);
        }
    }
    return send_cmd(kHciOpPinCodeReqReply, params, sizeof(params));
}

bool Hci::send_pin_neg_reply(const BdAddr& addr) {
    uint8_t params[6];
    write_bdaddr(params, addr);
    return send_cmd(kHciOpPinCodeReqNegReply, params, sizeof(params));
}

bool Hci::send_link_key_reply(const BdAddr& addr, const uint8_t key[16]) {
    uint8_t params[22];
    write_bdaddr(params, addr);
    copy_bytes(params + 6, key, 16);
    return send_cmd(kHciOpLinkKeyReqReply, params, sizeof(params));
}

bool Hci::send_link_key_neg_reply(const BdAddr& addr) {
    uint8_t params[6];
    write_bdaddr(params, addr);
    return send_cmd(kHciOpLinkKeyReqNegReply, params, sizeof(params));
}

bool Hci::send_io_cap_reply(const BdAddr& addr, uint8_t io_cap, uint8_t oob_present,
                            uint8_t auth_req) {
    uint8_t params[9];
    write_bdaddr(params, addr);
    params[6] = io_cap;
    params[7] = oob_present;
    params[8] = auth_req;
    return send_cmd(kHciOpIoCapReqReply, params, sizeof(params));
}

bool Hci::send_user_confirm_reply(const BdAddr& addr, bool accept) {
    uint8_t params[6];
    write_bdaddr(params, addr);
    return send_cmd(accept ? kHciOpUserConfirmReqReply : kHciOpUserConfirmReqNegReply,
                    params, sizeof(params));
}

bool Hci::pair_classic(uint16_t conn_handle) {
    const Connection* c = find_connection(conn_handle);
    if (!c || c->link_type != LinkType::kBrEdr) return false;
    if (c->encrypted || classic_auth_handle_ == c->handle) return true;
    if (classic_auth_handle_ != kNoClassicAuth) return false;
    uint8_t params[2];
    put_le16(params, c->handle);
    if (!send_cmd(kHciOpAuthenticationRequested, params, sizeof(params))) return false;
    classic_auth_handle_ = c->handle;
    return true;
}

bool Hci::send_set_conn_encryption(uint16_t conn_handle, bool enable) {
    uint8_t params[3];
    put_le16(params, conn_handle);
    params[2] = enable ? 0x01u : 0x00u;
    return send_cmd(kHciOpSetConnEncryption, params, sizeof(params));
}

bool Hci::send_le_start_encryption(uint16_t conn_handle, const uint8_t rand[8],
                                   uint16_t ediv, const uint8_t ltk[16]) {
    uint8_t params[28];
    put_le16(params + 0, conn_handle);
    copy_bytes(params + 2, rand, 8);
    put_le16(params + 10, ediv);
    copy_bytes(params + 12, ltk, 16);
    return send_cmd(kHciOpLeStartEncryption, params, sizeof(params));
}

// --- Device & connection lookups ---

const DeviceInfo* Hci::find_device(const BdAddr& addr) const {
    for (size_t i = 0; i < device_count_; ++i) {
        if (devices_[i].addr == addr) return &devices_[i];
    }
    return nullptr;
}

void Hci::clear_devices() {
    device_count_ = 0;
}

const Hci::Connection* Hci::find_connection(uint16_t handle) const {
    const uint16_t h = handle & 0x0FFFu;
    for (size_t i = 0; i < kMaxConns; ++i) {
        if (conns_[i].active && conns_[i].handle == h) return &conns_[i];
    }
    return nullptr;
}

const Hci::Connection* Hci::find_connection_by_addr(const BdAddr& addr) const {
    for (size_t i = 0; i < kMaxConns; ++i) {
        if (conns_[i].active && conns_[i].peer == addr) return &conns_[i];
    }
    return nullptr;
}

const Hci::Connection* Hci::find_connection_by_addr(const BdAddr& addr, AddrType peer_type) const {
    for (size_t i = 0; i < kMaxConns; ++i) {
        if (conns_[i].active && conns_[i].peer == addr && conns_[i].peer_addr_type == peer_type) return &conns_[i];
    }
    return nullptr;
}

Hci::Connection* Hci::find_conn_mut(uint16_t handle) {
    const uint16_t h = handle & 0x0FFFu;
    for (size_t i = 0; i < kMaxConns; ++i) {
        if (conns_[i].active && conns_[i].handle == h) return &conns_[i];
    }
    return nullptr;
}

Hci::Connection* Hci::alloc_connection(uint16_t handle, const BdAddr& peer,
                                       AddrType peer_type, LinkType link_type) {
    const uint16_t h = handle & 0x0FFFu;
    if (Connection* existing = find_conn_mut(h)) {
        existing->peer = peer;
        existing->peer_addr_type = peer_type;
        existing->link_type = link_type;
        existing->rx_len = 0;
        existing->rx_expected = 0;
        existing->tx_inflight = 0;
        return existing;
    }
    for (size_t i = 0; i < kMaxConns; ++i) {
        if (!conns_[i].active) {
            conns_[i] = Connection{};
            conns_[i].handle = h;
            conns_[i].peer = peer;
            conns_[i].peer_addr_type = peer_type;
            conns_[i].link_type = link_type;
            conns_[i].active = true;
            return &conns_[i];
        }
    }
    return nullptr;
}

DeviceInfo* Hci::upsert_device(const BdAddr& addr, LinkType link_type, AddrType addr_type) {
    for (size_t i = 0; i < device_count_; ++i) {
        if (devices_[i].addr == addr) {
            devices_[i].link_type = link_type;
            devices_[i].addr_type = addr_type;
            return &devices_[i];
        }
    }
    if (device_count_ >= kMaxDevices) return nullptr;
    DeviceInfo& d = devices_[device_count_++];
    d = DeviceInfo{};
    d.addr = addr;
    d.link_type = link_type;
    d.addr_type = addr_type;
    return &d;
}

void Hci::parse_ad_structures(DeviceInfo* dev, const uint8_t* data, size_t len) {
    size_t pos = 0;
    while (pos < len) {
        const uint8_t field_len = data[pos++];
        if (field_len == 0) break;
        if (pos + field_len > len) break;
        const uint8_t ad_type = data[pos];
        const uint8_t* val = data + pos + 1;
        const size_t val_len = static_cast<size_t>(field_len - 1u);

        switch (ad_type) {
        case 0x02u: // Incomplete List of 16-bit Service Class UUIDs
        case 0x03u: // Complete List of 16-bit Service Class UUIDs
            for (size_t i = 0; i + 1 < val_len; i += 2) {
                const uint16_t uuid = get_le16(val + i);
                if (uuid == kUuidSdpHid || uuid == kUuidGattHidSvc) {
                    dev->has_hid = true;
                } else if (uuid == kUuidSdpAudioSink) {
                    dev->has_a2dp_sink = true;
                } else if (uuid == kUuidSdpHfp || uuid == kUuidSdpHfpAg) {
                    dev->has_hfp = true;
                }
            }
            break;
        case 0x08u: // Shortened Local Name
            if (dev->name[0] == '\0') {
                copy_name(dev->name, val, val_len);
            }
            break;
        case 0x09u: // Complete Local Name
            copy_name(dev->name, val, val_len);
            break;
        case 0x19u: // Appearance (BLE GAP)
            if (val_len >= 2) {
                dev->appearance = get_le16(val);
                // Generic HID (0x03C0), Keyboard (0x03C1), Mouse (0x03C2),
                // Joystick (0x03C3), Gamepad (0x03C4)
                if ((dev->appearance & 0xFFC0u) == 0x03C0u) {
                    dev->has_hid = true;
                }
            }
            break;
        default:
            break;
        }
        pos += field_len;
    }
}

// --- HCI Event Dispatcher ---

void Hci::handle_event(const uint8_t* pkt, size_t len, uint32_t now_ms) {
    if (len < 2) return;
    const uint8_t evt_code = pkt[0];
    const uint8_t param_len = pkt[1];
    if (len < static_cast<size_t>(2u + param_len)) return;
    const uint8_t* p = pkt + 2;

    switch (evt_code) {
    case kHciEvtCommandComplete:
        handle_command_complete(p, param_len, now_ms);
        break;
    case kHciEvtCommandStatus:
        handle_command_status(p, param_len);
        break;
    case kHciEvtInquiryResult:
        handle_inquiry_result(p, param_len, false);
        break;
    case kHciEvtInquiryResultWithRssi:
        handle_inquiry_result(p, param_len, true);
        break;
    case kHciEvtExtendedInquiryResult:
        handle_extended_inquiry_result(p, param_len);
        break;
    case kHciEvtRemoteNameReqComplete:
        handle_remote_name_complete(p, param_len);
        break;
    case kHciEvtConnComplete:
        handle_conn_complete(p, param_len);
        break;
    case kHciEvtConnRequest:
        if (param_len >= 10) {
            const BdAddr addr = read_bdaddr(p);
            const uint8_t link_type = p[9];
            if (link_type == 0x01u) { // ACL connection
                if (!cb_.allow_incoming || cb_.allow_incoming(cb_.ctx, addr)) {
                    // On a bonded HID reconnect, request the central role.
                    // Xbox waits for the role switch before opening its channels.
                    accept_connection_request(addr, cb_.allow_incoming ? 0x00u : 0x01u);
                } else {
                    uint8_t reject[7]{};
                    write_bdaddr(reject, addr);
                    reject[6] = 0x0f; // Unacceptable BD_ADDR
                    send_cmd(kHciOpRejectConnectionReq, reject, sizeof(reject));
                }
            } else if (link_type == 0x00u || link_type == 0x02u) { // SCO / eSCO
                if (cb_.on_sco_request) {
                    cb_.on_sco_request(cb_.ctx, addr, link_type);
                } else {
                    accept_sco_connection(addr, false);
                }
            }
        }
        break;
    case kHciEvtSyncConnComplete:
        if (param_len >= 17 && p[0] == 0u) {
            const uint16_t sco_handle = get_le16(p + 1) & 0x0FFFu;
            const BdAddr peer = read_bdaddr(p + 3);
            const uint8_t link_type = p[9];
            const uint8_t air_mode = p[16];
            if (cb_.on_sco_connected) {
                cb_.on_sco_connected(cb_.ctx, sco_handle, peer, link_type, air_mode);
            }
        }
        break;
    case kHciEvtDisconnComplete:
        handle_disconn_complete(p, param_len);
        break;
    case kHciEvtNumCompletedPackets:
        handle_num_completed_packets(p, param_len);
        break;
    case kHciEvtAuthenticationComplete:
        if (param_len >= 3) {
            const uint16_t handle = get_le16(p + 1) & 0x0fffu;
            if (handle != classic_auth_handle_) break;
            classic_auth_handle_ = kNoClassicAuth;
            const Connection* c = find_connection(handle);
            if (!p[0] && c && !c->encrypted) (void)send_set_conn_encryption(handle, true);
        }
        break;
    case kHciEvtEncryptionChange:
        if (param_len >= 4) {
            const uint8_t status = p[0];
            const uint16_t handle = get_le16(p + 1) & 0x0FFFu;
            const uint8_t enabled = p[3];
            if (Connection* c = find_conn_mut(handle)) {
                if (status == 0) c->encrypted = (enabled != 0);
            }
            if (!status && enabled && cb_.on_encrypted) cb_.on_encrypted(cb_.ctx);
            if (sec_.on_encryption_change) {
                sec_.on_encryption_change(sec_.ctx, status, handle, enabled);
            }
        }
        break;
    case kHciEvtPinCodeRequest:
        if (param_len >= 6 && sec_.on_pin_code_request) {
            sec_.on_pin_code_request(sec_.ctx, read_bdaddr(p));
        }
        break;
    case kHciEvtLinkKeyRequest:
        if (param_len >= 6 && sec_.on_link_key_request) {
            sec_.on_link_key_request(sec_.ctx, read_bdaddr(p));
        }
        break;
    case kHciEvtLinkKeyNotification:
        if (param_len >= 23 && sec_.on_link_key_notification) {
            sec_.on_link_key_notification(sec_.ctx, read_bdaddr(p), p + 6, p[22]);
        }
        break;
    case kHciEvtIoCapRequest:
        if (param_len >= 6 && sec_.on_io_capability_request) {
            sec_.on_io_capability_request(sec_.ctx, read_bdaddr(p));
        }
        break;
    case kHciEvtUserConfirmRequest:
        if (param_len >= 10 && sec_.on_user_confirmation_request) {
            sec_.on_user_confirmation_request(sec_.ctx, read_bdaddr(p), get_le32(p + 6));
        }
        break;
    case kHciEvtSimplePairingComplete:
        if (param_len >= 7 && sec_.on_simple_pairing_complete) {
            sec_.on_simple_pairing_complete(sec_.ctx, p[0], read_bdaddr(p + 1));
        }
        break;
    case kHciEvtLeMeta:
        handle_le_meta(p, param_len);
        break;
    default:
        break;
    }
}

void Hci::handle_command_complete(const uint8_t* p, size_t len, uint32_t now_ms) {
    if (len < 3) return;
    // p[0] = Num_HCI_Command_Packets
    const uint16_t opcode = get_le16(p + 1);
    const uint8_t* ret = p + 3;
    const size_t ret_len = len - 3;
    const uint8_t status = (ret_len >= 1) ? ret[0] : 0xFFu;

    switch (opcode) {
    case kHciOpReset:
        if (init_state_ == InitState::kReset) {
            advance_init(now_ms);
        }
        break;
    case kHciOpReadBdAddr:
        if (status == 0 && ret_len >= 7) {
            local_addr_ = read_bdaddr(ret + 1);
        }
        if (init_state_ == InitState::kReadBdAddr) {
            advance_init(now_ms);
        }
        break;
    case kHciOpReadLocalVersionInfo:
        if (status == 0 && ret_len >= 9) {
            hci_version_ = ret[1];
            lmp_version_ = ret[4];
            manufacturer_ = get_le16(ret + 5);
        }
        if (init_state_ == InitState::kReadLocalVersion) {
            advance_init(now_ms);
        }
        break;
    case kHciOpReadBufferSize:
        if (status == 0 && ret_len >= 8) {
            const uint16_t mtu = get_le16(ret + 1);
            if (mtu > 0) acl_mtu_ = mtu;
            acl_max_pkts_ = get_le16(ret + 4);
        }
        if (init_state_ == InitState::kReadBufferSize) {
            advance_init(now_ms);
        }
        break;
    case kHciOpSetEventMask:
        if (init_state_ == InitState::kSetEventMask) {
            advance_init(now_ms);
        }
        break;
    case kHciOpWriteSimplePairingMode:
        if (init_state_ == InitState::kWriteSimplePairing) {
            advance_init(now_ms);
        }
        break;
    case kHciOpWriteLeHostSupported:
        if (status == 0) le_supported_ = true;
        if (init_state_ == InitState::kWriteLeHostSupported) {
            advance_init(now_ms);
        }
        break;
    case kHciOpLeReadBufferSize:
        if (status == 0 && ret_len >= 4) {
            le_supported_ = true;
            const uint16_t le_mtu = get_le16(ret + 1);
            if (le_mtu > 0) {
                le_acl_mtu_ = le_mtu;
                le_acl_max_pkts_ = ret[3];
            } else {
                // Controller shares Classic ACL buffers for LE
                le_acl_mtu_ = acl_mtu_;
                le_acl_max_pkts_ = static_cast<uint8_t>(acl_max_pkts_ > 255 ? 255 : acl_max_pkts_);
            }
        }
        if (init_state_ == InitState::kLeReadBufferSize) {
            advance_init(now_ms);
        }
        break;
    case kHciOpLeSetScanParameters:
        if (le_scan_pending_enable_) {
            le_scan_pending_enable_ = false;
            if (status == 0) {
                set_le_scan_enable(true, false);
            }
        }
        break;
    default:
        break;
    }
}

void Hci::handle_command_status(const uint8_t* p, size_t len) {
    if (len < 4) return;
    if (p[0] && get_le16(p + 2) == kHciOpAuthenticationRequested) classic_auth_handle_ = kNoClassicAuth;
}

void Hci::handle_inquiry_result(const uint8_t* p, size_t len, bool has_rssi) {
    if (len < 1) return;
    const uint8_t num_resp = p[0];
    const size_t entry_sz = 14u; // 6 addr + 1 psrm + 1 reserved + (1 ps_mode or 0) + 3 cod + 2 clk (+1 rssi)
    // Inquiry_Result: 6 addr + 1 psrm + 1 pspm + 1 psm + 3 cod + 2 clk = 14 bytes
    // Inquiry_Result_With_RSSI: 6 addr + 1 psrm + 1 res + 3 cod + 2 clk + 1 rssi = 14 bytes
    size_t pos = 1;
    for (uint8_t i = 0; i < num_resp; ++i) {
        if (pos + entry_sz > len) break;
        const BdAddr addr = read_bdaddr(p + pos);
        DeviceInfo* dev = upsert_device(addr, LinkType::kBrEdr, AddrType::kPublic);
        if (dev) {
            if (has_rssi) {
                update_cod_flags(dev, get_le24(p + pos + 8));
                dev->rssi = static_cast<int8_t>(p[pos + 13]);
            } else {
                update_cod_flags(dev, get_le24(p + pos + 9));
            }
            if (cb_.on_device_found) cb_.on_device_found(cb_.ctx, *dev);
        }
        pos += entry_sz;
    }
}

void Hci::handle_extended_inquiry_result(const uint8_t* p, size_t len) {
    // 1 num_resp + 6 addr + 1 psrm + 1 res + 3 cod + 2 clk + 1 rssi + up to 240 EIR
    if (len < 15) return;
    const BdAddr addr = read_bdaddr(p + 1);
    DeviceInfo* dev = upsert_device(addr, LinkType::kBrEdr, AddrType::kPublic);
    if (!dev) return;
    update_cod_flags(dev, get_le24(p + 9));
    dev->rssi = static_cast<int8_t>(p[14]);
    if (len > 15) {
        parse_ad_structures(dev, p + 15, len - 15);
    }
    if (cb_.on_device_found) cb_.on_device_found(cb_.ctx, *dev);
}

void Hci::handle_remote_name_complete(const uint8_t* p, size_t len) {
    if (len < 7) return;
    const uint8_t status = p[0];
    if (status != 0) return;
    const BdAddr addr = read_bdaddr(p + 1);
    DeviceInfo* dev = upsert_device(addr, LinkType::kBrEdr, AddrType::kPublic);
    if (!dev) return;
    copy_name(dev->name, p + 7, len - 7);
    if (cb_.on_device_found) cb_.on_device_found(cb_.ctx, *dev);
}

void Hci::handle_le_meta(const uint8_t* p, size_t len) {
    if (len < 1) return;
    const uint8_t subevent = p[0];
    switch (subevent) {
    case kHciLeSubevtConnComplete:
        handle_le_conn_complete(p + 1, len - 1, false);
        break;
    case kHciLeSubevtEnhConnComplete:
        handle_le_conn_complete(p + 1, len - 1, true);
        break;
    case kHciLeSubevtAdvReport:
        handle_le_adv_report(p + 1, len - 1);
        break;
    default:
        break;
    }
}

void Hci::handle_le_adv_report(const uint8_t* p, size_t len) {
    if (len < 1) return;
    const uint8_t num_reports = p[0];
    size_t pos = 1;
    for (uint8_t i = 0; i < num_reports; ++i) {
        if (pos + 9 > len) break;
        // p[pos + 0] = event_type
        const uint8_t addr_type_raw = p[pos + 1];
        const BdAddr addr = read_bdaddr(p + pos + 2);
        const uint8_t data_len = p[pos + 8];
        if (pos + 9u + data_len + 1u > len) break;
        const uint8_t* adv_data = p + pos + 9;
        const int8_t rssi = static_cast<int8_t>(p[pos + 9u + data_len]);

        const AddrType atype = (addr_type_raw & 1u) ? AddrType::kRandom : AddrType::kPublic;
        DeviceInfo* dev = upsert_device(addr, LinkType::kLe, atype);
        if (dev) {
            dev->rssi = rssi;
            parse_ad_structures(dev, adv_data, data_len);
            if (cb_.on_device_found) cb_.on_device_found(cb_.ctx, *dev);
        }
        pos += static_cast<size_t>(9u + data_len + 1u);
    }
}

void Hci::handle_conn_complete(const uint8_t* p, size_t len) {
    if (len < 11) return;
    const uint8_t status = p[0];
    if (status != 0) return;
    const uint16_t handle = get_le16(p + 1) & 0x0FFFu;
    const BdAddr peer = read_bdaddr(p + 3);
    const uint8_t link_type = p[9];
    if (link_type != 0x01u) return; // Only ACL
    Connection* c = alloc_connection(handle, peer, AddrType::kPublic, LinkType::kBrEdr);
    if (c) {
        c->encrypted = (p[10] != 0);
        if (cb_.on_connected) cb_.on_connected(cb_.ctx, *c);
    }
}

void Hci::handle_le_conn_complete(const uint8_t* p, size_t len, bool enhanced) {
    const size_t min_len = enhanced ? 30u : 18u;
    if (len < min_len) return;
    const uint8_t status = p[0];
    if (status != 0) return;
    const uint16_t handle = get_le16(p + 1) & 0x0FFFu;
    // p[3] = role
    const uint8_t peer_type_raw = p[4];
    const BdAddr peer = read_bdaddr(p + 5);
    const AddrType peer_type = (peer_type_raw & 1u) ? AddrType::kRandom : AddrType::kPublic;
    Connection* c = alloc_connection(handle, peer, peer_type, LinkType::kLe);
    if (c && cb_.on_connected) {
        cb_.on_connected(cb_.ctx, *c);
    }
}

void Hci::handle_disconn_complete(const uint8_t* p, size_t len) {
    if (len < 4) return;
    const uint8_t status = p[0];
    if (status != 0) return;
    const uint16_t handle = get_le16(p + 1) & 0x0FFFu;
    const uint8_t reason = p[3];
    if (classic_auth_handle_ == handle) classic_auth_handle_ = kNoClassicAuth;
    if (Connection* c = find_conn_mut(handle)) {
        c->active = false;
        c->rx_len = 0;
        c->rx_expected = 0;
        c->tx_inflight = 0;
    }
    if (disconn_fn_) disconn_fn_(disconn_ctx_, handle, reason);
    if (cb_.on_disconnected) cb_.on_disconnected(cb_.ctx, handle, reason);
}

void Hci::handle_num_completed_packets(const uint8_t* p, size_t len) {
    if (len < 1) return;
    const uint8_t num_handles = p[0];
    if (len < static_cast<size_t>(1u + num_handles * 4u)) return;
    for (uint8_t i = 0; i < num_handles; ++i) {
        const uint16_t handle = get_le16(p + 1 + i * 4) & 0x0FFFu;
        const uint16_t completed = get_le16(p + 3 + i * 4);
        if (Connection* c = find_conn_mut(handle)) {
            if (c->tx_inflight > completed) {
                c->tx_inflight = static_cast<uint16_t>(c->tx_inflight - completed);
            } else {
                c->tx_inflight = 0;
            }
        }
    }
}

void Hci::handle_acl_packet(const uint8_t* pkt, size_t len) {
    if (len < 4) return;
    const uint16_t hdr_handle = get_le16(pkt);
    const uint16_t handle = hdr_handle & 0x0FFFu;
    const uint8_t pb = static_cast<uint8_t>((hdr_handle >> 12) & 0x03u);
    const uint16_t data_len = get_le16(pkt + 2);
    if (len < static_cast<size_t>(4u + data_len)) return;
    const uint8_t* payload = pkt + 4;

    Connection* c = find_conn_mut(handle);
    if (!c) {
        // Allow ACL reassembly even if connection event was missed in test setups
        c = alloc_connection(handle, BdAddr{}, AddrType::kPublic, LinkType::kBrEdr);
        if (!c) return;
    }

    if (pb == 0x02u || pb == 0x00u) {
        // First fragment of an L2CAP PDU
        c->rx_len = 0;
        c->rx_expected = 0;
        if (data_len < 4 || data_len > kAclReasmCap) return;
        const uint16_t l2cap_len = get_le16(payload);
        const size_t total = static_cast<size_t>(l2cap_len) + 4u;
        if (total > kAclReasmCap) return;
        copy_bytes(c->rx_buf, payload, data_len);
        c->rx_len = data_len;
        c->rx_expected = total;
    } else if (pb == 0x01u) {
        // Continuation fragment
        if (c->rx_expected == 0) return;
        if (c->rx_len + data_len > kAclReasmCap) {
            c->rx_len = 0;
            c->rx_expected = 0;
            return;
        }
        copy_bytes(c->rx_buf + c->rx_len, payload, data_len);
        c->rx_len += data_len;
    } else {
        return;
    }

    if (c->rx_expected > 0 && c->rx_len >= c->rx_expected) {
        const size_t pdu_len = c->rx_expected;
        c->rx_len = 0;
        c->rx_expected = 0;
        if (acl_rx_fn_) acl_rx_fn_(acl_rx_ctx_, handle, c->rx_buf, pdu_len);
        if (cb_.on_acl_rx) cb_.on_acl_rx(cb_.ctx, handle, c->rx_buf, pdu_len);
    }
}

} // namespace bt
