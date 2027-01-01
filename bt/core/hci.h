// Freestanding Bluetooth HCI Core & State Machine for krnl bt-srv
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stddef.h>
#include <stdint.h>

#include "bt/core/bt_types.h"

namespace bt {

// Standard HCI Opcodes
constexpr uint16_t kHciOpInquiry                 = 0x0401u;
constexpr uint16_t kHciOpInquiryCancel           = 0x0402u;
constexpr uint16_t kHciOpCreateConnection        = 0x0405u;
constexpr uint16_t kHciOpDisconnect              = 0x0406u;
constexpr uint16_t kHciOpAcceptConnectionReq     = 0x0409u;
constexpr uint16_t kHciOpRejectConnectionReq     = 0x040Au;
constexpr uint16_t kHciOpIoCapReqNegReply        = 0x0434u;
constexpr uint16_t kHciOpWriteScanEnable         = 0x0C1Au;
constexpr uint16_t kHciOpLinkKeyReqReply         = 0x040Bu;
constexpr uint16_t kHciOpLinkKeyReqNegReply      = 0x040Cu;
constexpr uint16_t kHciOpPinCodeReqReply         = 0x040Du;
constexpr uint16_t kHciOpPinCodeReqNegReply      = 0x040Eu;
constexpr uint16_t kHciOpAuthenticationRequested = 0x0411u;
constexpr uint16_t kHciOpSetConnEncryption       = 0x0413u;
constexpr uint16_t kHciOpRemoteNameReq           = 0x0419u;
constexpr uint16_t kHciOpSetupSyncConn           = 0x0428u;
constexpr uint16_t kHciOpAcceptSyncConnReq       = 0x0429u;
constexpr uint16_t kHciOpRejectSyncConnReq       = 0x042Au;
constexpr uint16_t kHciOpIoCapReqReply           = 0x042Bu;
constexpr uint16_t kHciOpUserConfirmReqReply     = 0x042Cu;
constexpr uint16_t kHciOpUserConfirmReqNegReply  = 0x042Du;

constexpr uint16_t kHciOpSetEventMask            = 0x0C01u;
constexpr uint16_t kHciOpReset                   = 0x0C03u;
constexpr uint16_t kHciOpWriteSimplePairingMode  = 0x0C56u;
constexpr uint16_t kHciOpWriteLeHostSupported    = 0x0C6Du;

constexpr uint16_t kHciOpReadLocalVersionInfo    = 0x1001u;
constexpr uint16_t kHciOpReadBufferSize          = 0x1005u;
constexpr uint16_t kHciOpReadBdAddr              = 0x1009u;

constexpr uint16_t kHciOpLeSetEventMask          = 0x2001u;
constexpr uint16_t kHciOpLeReadBufferSize        = 0x2002u;
constexpr uint16_t kHciOpLeSetScanParameters     = 0x200Bu;
constexpr uint16_t kHciOpLeSetScanEnable         = 0x200Cu;
constexpr uint16_t kHciOpLeCreateConnection      = 0x200Du;
constexpr uint16_t kHciOpLeCreateConnectionCancel = 0x200Eu;
constexpr uint16_t kHciOpLeStartEncryption       = 0x2019u;

// Standard HCI Event Codes
constexpr uint8_t kHciEvtInquiryComplete         = 0x01u;
constexpr uint8_t kHciEvtInquiryResult           = 0x02u;
constexpr uint8_t kHciEvtConnComplete            = 0x03u;
constexpr uint8_t kHciEvtConnRequest             = 0x04u;
constexpr uint8_t kHciEvtDisconnComplete         = 0x05u;
constexpr uint8_t kHciEvtRemoteNameReqComplete   = 0x07u;
constexpr uint8_t kHciEvtAuthenticationComplete  = 0x06u;
constexpr uint8_t kHciEvtEncryptionChange        = 0x08u;
constexpr uint8_t kHciEvtCommandComplete         = 0x0Eu;
constexpr uint8_t kHciEvtCommandStatus           = 0x0Fu;
constexpr uint8_t kHciEvtNumCompletedPackets     = 0x13u;
constexpr uint8_t kHciEvtPinCodeRequest          = 0x16u;
constexpr uint8_t kHciEvtLinkKeyRequest          = 0x17u;
constexpr uint8_t kHciEvtLinkKeyNotification     = 0x18u;
constexpr uint8_t kHciEvtInquiryResultWithRssi   = 0x22u;
constexpr uint8_t kHciEvtSyncConnComplete        = 0x2Cu;
constexpr uint8_t kHciEvtExtendedInquiryResult   = 0x2Fu;
constexpr uint8_t kHciEvtIoCapRequest            = 0x31u;
constexpr uint8_t kHciEvtUserConfirmRequest      = 0x33u;
constexpr uint8_t kHciEvtSimplePairingComplete   = 0x36u;
constexpr uint8_t kHciEvtLeMeta                  = 0x3Eu;

// LE Meta Subevents
constexpr uint8_t kHciLeSubevtConnComplete       = 0x01u;
constexpr uint8_t kHciLeSubevtAdvReport          = 0x02u;
constexpr uint8_t kHciLeSubevtEnhConnComplete    = 0x0Au;

class Hci {
public:
    static constexpr size_t kMaxDevices    = 32;
    static constexpr size_t kMaxConns      = 8;
    static constexpr size_t kAclReasmCap   = 2048;
    static constexpr size_t kMaxAclFrag    = 1024;
    static constexpr size_t kEventBufCap   = 512;

    enum class InitState : uint8_t {
        kUninitialized = 0,
        kReset,
        kReadBdAddr,
        kReadLocalVersion,
        kReadBufferSize,
        kSetEventMask,
        kWriteSimplePairing,
        kWriteLeHostSupported,
        kLeReadBufferSize,
        kReady,
        kError,
    };

    struct Connection {
        uint16_t handle = 0;
        BdAddr   peer{};
        AddrType peer_addr_type = AddrType::kPublic;
        LinkType link_type = LinkType::kBrEdr;
        bool     active = false;
        bool     encrypted = false;
        uint16_t tx_inflight = 0;
        uint8_t  rx_buf[kAclReasmCap]{};
        size_t   rx_len = 0;
        size_t   rx_expected = 0;
    };

    struct SecurityHandler {
        void (*on_pin_code_request)(void* ctx, const BdAddr& addr) = nullptr;
        void (*on_link_key_request)(void* ctx, const BdAddr& addr) = nullptr;
        void (*on_link_key_notification)(void* ctx, const BdAddr& addr,
                                         const uint8_t key[16], uint8_t key_type) = nullptr;
        void (*on_io_capability_request)(void* ctx, const BdAddr& addr) = nullptr;
        void (*on_user_confirmation_request)(void* ctx, const BdAddr& addr,
                                             uint32_t numeric_value) = nullptr;
        void (*on_simple_pairing_complete)(void* ctx, uint8_t status, const BdAddr& addr) = nullptr;
        void (*on_encryption_change)(void* ctx, uint8_t status, uint16_t conn_handle,
                                     uint8_t enabled) = nullptr;
        void* ctx = nullptr;
    };

    struct Callbacks {
        void (*on_ready)(void* ctx) = nullptr;
        void (*on_encrypted)(void* ctx) = nullptr;
        bool (*allow_incoming)(void* ctx, const BdAddr& peer) = nullptr;
        void (*on_device_found)(void* ctx, const DeviceInfo& dev) = nullptr;
        void (*on_connected)(void* ctx, const Connection& conn) = nullptr;
        void (*on_disconnected)(void* ctx, uint16_t conn_handle, uint8_t reason) = nullptr;
        void (*on_acl_rx)(void* ctx, uint16_t conn_handle, const uint8_t* data, size_t len) = nullptr;
        void (*on_sco_request)(void* ctx, const BdAddr& peer, uint8_t link_type) = nullptr;
        void (*on_sco_connected)(void* ctx, uint16_t sco_handle, const BdAddr& peer,
                                 uint8_t link_type, uint8_t air_mode) = nullptr;
        void (*on_sco_rx)(void* ctx, uint16_t sco_handle, const uint8_t* data, size_t len) = nullptr;
        void* ctx = nullptr;
    };

    explicit Hci(HciTransport* transport = nullptr);

    void set_transport(HciTransport* transport);
    void set_callbacks(const Callbacks& cb);
    void set_security_handler(const SecurityHandler& sec);
    void set_acl_rx_callback(void (*fn)(void* ctx, uint16_t conn_handle,
                                        const uint8_t* data, size_t len),
                             void* ctx);
    void set_disconnect_callback(void (*fn)(void* ctx, uint16_t conn_handle, uint8_t reason),
                                 void* ctx);

    // Kick off controller initialization sequence
    bool init(uint32_t now_ms = 0);

    // Drive event & ACL RX dispatch and periodic timeouts
    void poll(uint32_t now_ms = 0);

    // Controller info
    InitState     init_state() const { return init_state_; }
    bool          is_ready() const { return init_state_ == InitState::kReady; }
    const BdAddr& local_addr() const { return local_addr_; }
    uint8_t       hci_version() const { return hci_version_; }
    uint8_t       lmp_version() const { return lmp_version_; }
    uint16_t      manufacturer() const { return manufacturer_; }
    uint16_t      acl_mtu() const { return acl_mtu_; }
    uint16_t      le_acl_mtu() const { return le_acl_mtu_; }
    bool          le_supported() const { return le_supported_; }

    // Discovery
    bool start_inquiry(uint8_t length_1280ms = 8, uint8_t max_responses = 0);
    bool cancel_inquiry();
    bool request_remote_name(const BdAddr& addr, uint8_t page_scan_rep_mode = 1,
                             uint16_t clock_offset = 0);
    bool set_le_scan_parameters(bool active = true, uint16_t interval = 0x0010u,
                                uint16_t window = 0x0010u, uint8_t own_addr_type = 0,
                                uint8_t filter_policy = 0);
    bool set_le_scan_enable(bool enable, bool filter_duplicates = false);
    bool start_le_scan(bool active = true, uint16_t interval = 0x0010u,
                       uint16_t window = 0x0010u);
    bool stop_le_scan();

    // Discovered devices table
    const DeviceInfo* devices() const { return devices_; }
    size_t            device_count() const { return device_count_; }
    const DeviceInfo* find_device(const BdAddr& addr) const;
    void              clear_devices();

    // Connections & ACL
    bool create_connection(const BdAddr& addr, uint16_t pkt_type = 0xCC18u,
                           uint8_t page_scan_rep = 0x01u, uint16_t clock_offset = 0,
                           uint8_t allow_role_switch = 0x01u);
    bool disconnect(uint16_t conn_handle, uint8_t reason = 0x13u);
    bool accept_connection_request(const BdAddr& addr, uint8_t role = 0x01u);
    bool le_create_connection(const BdAddr& addr, AddrType peer_type = AddrType::kPublic,
                              uint16_t scan_interval = 0x0060u, uint16_t scan_window = 0x0030u,
                              uint16_t conn_interval_min = 0x0018u,
                              uint16_t conn_interval_max = 0x0028u,
                              uint16_t latency = 0, uint16_t supervision_timeout = 0x0190u);
    bool le_create_connection_cancel();

    bool send_acl(uint16_t conn_handle, const uint8_t* data, size_t len);
    bool send_sco(uint16_t sco_handle, const uint8_t* data, size_t len);
    bool setup_sco_connection(uint16_t acl_handle, bool transparent_msbc = false);
    bool accept_sco_connection(const BdAddr& addr, bool transparent_msbc = false);
    bool send_cmd(uint16_t opcode, const uint8_t* params, uint8_t param_len);

    const Connection* find_connection(uint16_t handle) const;
    const Connection* find_connection_by_addr(const BdAddr& addr) const;
    const Connection* find_connection_by_addr(const BdAddr& addr, AddrType peer_type) const;
    const Connection* connections() const { return conns_; }

    // Security command helpers
    bool send_pin_reply(const BdAddr& addr, const char* pin, uint8_t pin_len);
    bool send_pin_neg_reply(const BdAddr& addr);
    bool send_link_key_reply(const BdAddr& addr, const uint8_t key[16]);
    bool send_link_key_neg_reply(const BdAddr& addr);
    bool send_io_cap_reply(const BdAddr& addr, uint8_t io_cap, uint8_t oob_present,
                           uint8_t auth_req);
    bool send_user_confirm_reply(const BdAddr& addr, bool accept = true);
    bool pair_classic(uint16_t conn_handle);
    bool send_set_conn_encryption(uint16_t conn_handle, bool enable);
    bool send_le_start_encryption(uint16_t conn_handle, const uint8_t rand[8],
                                  uint16_t ediv, const uint8_t ltk[16]);

private:
    void advance_init(uint32_t now_ms);
    void handle_event(const uint8_t* pkt, size_t len, uint32_t now_ms);
    void handle_command_complete(const uint8_t* p, size_t len, uint32_t now_ms);
    void handle_command_status(const uint8_t* p, size_t len);
    void handle_inquiry_result(const uint8_t* p, size_t len, bool has_rssi);
    void handle_extended_inquiry_result(const uint8_t* p, size_t len);
    void handle_remote_name_complete(const uint8_t* p, size_t len);
    void handle_le_meta(const uint8_t* p, size_t len);
    void handle_le_adv_report(const uint8_t* p, size_t len);
    void handle_conn_complete(const uint8_t* p, size_t len);
    void handle_disconn_complete(const uint8_t* p, size_t len);
    void handle_le_conn_complete(const uint8_t* p, size_t len, bool enhanced);
    void handle_num_completed_packets(const uint8_t* p, size_t len);
    void handle_acl_packet(const uint8_t* pkt, size_t len);

    DeviceInfo* upsert_device(const BdAddr& addr, LinkType link_type, AddrType addr_type);
    void parse_ad_structures(DeviceInfo* dev, const uint8_t* data, size_t len);
    Connection* alloc_connection(uint16_t handle, const BdAddr& peer,
                                 AddrType peer_type, LinkType link_type);
    Connection* find_conn_mut(uint16_t handle);

    HciTransport* transport_ = nullptr;
    Callbacks     cb_{};
    SecurityHandler sec_{};
    void (*acl_rx_fn_)(void* ctx, uint16_t conn_handle, const uint8_t* data, size_t len) = nullptr;
    void* acl_rx_ctx_ = nullptr;
    void (*disconn_fn_)(void* ctx, uint16_t conn_handle, uint8_t reason) = nullptr;
    void* disconn_ctx_ = nullptr;

    InitState init_state_ = InitState::kUninitialized;
    uint32_t  init_cmd_sent_ms_ = 0;
    uint8_t   init_retries_ = 0;

    BdAddr   local_addr_{};
    uint8_t  hci_version_ = 0;
    uint8_t  lmp_version_ = 0;
    uint16_t manufacturer_ = 0;
    uint16_t acl_mtu_ = 251;
    uint16_t acl_max_pkts_ = 4;
    uint16_t le_acl_mtu_ = 251;
    uint8_t  le_acl_max_pkts_ = 4;
    bool     le_supported_ = false;
    bool     le_scan_pending_enable_ = false;
    static constexpr uint16_t kNoClassicAuth = 0xffffu;
    uint16_t classic_auth_handle_ = kNoClassicAuth;

    DeviceInfo devices_[kMaxDevices]{};
    size_t     device_count_ = 0;
    Connection conns_[kMaxConns]{};
};

} // namespace bt
