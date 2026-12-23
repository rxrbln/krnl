// Freestanding Bluetooth L2CAP Multiplexer & Signaling for krnl bt-srv
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stddef.h>
#include <stdint.h>

#include "bt/core/bt_types.h"
#include "bt/core/hci.h"

namespace bt {

// L2CAP Signaling Command Codes (CID 0x0001)
constexpr uint8_t kL2capCmdReject      = 0x01u;
constexpr uint8_t kL2capConnReq        = 0x02u;
constexpr uint8_t kL2capConnRsp        = 0x03u;
constexpr uint8_t kL2capConfigReq      = 0x04u;
constexpr uint8_t kL2capConfigRsp      = 0x05u;
constexpr uint8_t kL2capDisconnReq     = 0x06u;
constexpr uint8_t kL2capDisconnRsp     = 0x07u;
constexpr uint8_t kL2capInfoReq        = 0x0Au;
constexpr uint8_t kL2capInfoRsp        = 0x0Bu;

struct L2capCallbacks {
    void (*on_open)(void* ctx, uint16_t local_cid, uint16_t conn_handle,
                    uint16_t psm, uint16_t remote_mtu) = nullptr;
    void (*on_data)(void* ctx, uint16_t local_cid, const uint8_t* data, size_t len) = nullptr;
    void (*on_close)(void* ctx, uint16_t local_cid) = nullptr;
    void* ctx = nullptr;
    bool (*accept)(void* ctx, uint16_t handle, uint16_t psm) = nullptr;
};

using FixedCidFn = void (*)(void* ctx, uint16_t conn_handle,
                            const uint8_t* data, size_t len);

class L2cap {
public:
    static constexpr size_t   kMaxChannels      = 16;
    static constexpr uint16_t kBaseDynCid       = 0x0040u;
    static constexpr size_t   kMaxPsmListeners  = 12;
    static constexpr size_t   kMaxFixedHandlers = 8;
    static constexpr uint16_t kDefaultMtu       = 672u;
    static constexpr size_t   kMaxPduSize       = 1536u;

    enum class ChannelState : uint8_t {
        kClosed = 0,
        kWaitConnect,
        kConfig,
        kOpen,
        kWaitDisconnect,
    };

    struct Channel {
        uint16_t       local_cid = 0;
        uint16_t       remote_cid = 0;
        uint16_t       conn_handle = 0;
        uint16_t       psm = 0;
        uint16_t       local_mtu = kDefaultMtu;
        uint16_t       remote_mtu = kDefaultMtu;
        ChannelState   state = ChannelState::kClosed;
        bool           local_cfg_done = false;
        bool           remote_cfg_done = false;
        uint8_t        pending_sig_id = 0;
        L2capCallbacks cb{};
    };

    explicit L2cap(Hci* hci = nullptr);

    // Attach to an Hci instance (wires ACL RX and disconnect callbacks)
    void attach(Hci* hci);

    bool register_psm(uint16_t psm, L2capCallbacks cb);
    bool register_fixed_cid(uint16_t cid, FixedCidFn fn, void* ctx);

    // Initiate an outgoing dynamic L2CAP channel; returns local_cid (0x0040..0x004F) or 0 on error.
    uint16_t connect(uint16_t conn_handle, uint16_t psm, uint16_t local_mtu, L2capCallbacks cb);
    bool     send(uint16_t local_cid, const uint8_t* data, size_t len);
    bool     send_fixed(uint16_t conn_handle, uint16_t cid, const uint8_t* data, size_t len);
    bool     disconnect(uint16_t local_cid);

    void on_acl_rx(uint16_t conn_handle, const uint8_t* data, size_t len);
    void on_disconnect(uint16_t conn_handle);

    const Channel* find_channel(uint16_t local_cid) const;

private:
    struct PsmEntry {
        uint16_t       psm = 0;
        bool           used = false;
        L2capCallbacks cb{};
    };

    struct FixedEntry {
        uint16_t   cid = 0;
        bool       used = false;
        FixedCidFn fn = nullptr;
        void*      ctx = nullptr;
    };

    Channel* alloc_channel();
    Channel* find_channel_mut(uint16_t local_cid);
    uint8_t  next_sig_id();

    void handle_signaling(uint16_t conn_handle, const uint8_t* data, size_t len);
    void handle_conn_req(uint16_t conn_handle, uint8_t id, const uint8_t* p, size_t len);
    void handle_conn_rsp(uint16_t conn_handle, uint8_t id, const uint8_t* p, size_t len);
    void handle_config_req(uint16_t conn_handle, uint8_t id, const uint8_t* p, size_t len);
    void handle_config_rsp(uint16_t conn_handle, uint8_t id, const uint8_t* p, size_t len);
    void handle_disconn_req(uint16_t conn_handle, uint8_t id, const uint8_t* p, size_t len);
    void handle_disconn_rsp(uint16_t conn_handle, uint8_t id, const uint8_t* p, size_t len);
    void handle_info_req(uint16_t conn_handle, uint8_t id, const uint8_t* p, size_t len);

    bool send_sig(uint16_t conn_handle, uint8_t code, uint8_t id,
                  const uint8_t* payload, uint16_t payload_len);
    void send_config_req(Channel* ch);
    void check_open(Channel* ch);
    void close_channel(Channel* ch, bool notify);

    Hci*       hci_ = nullptr;
    Channel    channels_[kMaxChannels]{};
    PsmEntry   psms_[kMaxPsmListeners]{};
    FixedEntry fixed_[kMaxFixedHandlers]{};
    uint8_t    sig_id_ = 1;
};

} // namespace bt
