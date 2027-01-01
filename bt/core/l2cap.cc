// Freestanding Bluetooth L2CAP Multiplexer & Signaling for krnl bt-srv
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "bt/core/l2cap.h"

namespace bt {

namespace {

inline uint16_t get_le16(const uint8_t* p) {
    return static_cast<uint16_t>(p[0]) | (static_cast<uint16_t>(p[1]) << 8);
}

inline void put_le16(uint8_t* p, uint16_t v) {
    p[0] = static_cast<uint8_t>(v & 0xFFu);
    p[1] = static_cast<uint8_t>((v >> 8) & 0xFFu);
}

inline void copy_bytes(uint8_t* dst, const uint8_t* src, size_t n) {
    for (size_t i = 0; i < n; ++i) dst[i] = src[i];
}

} // namespace

L2cap::L2cap(Hci* hci) : hci_(hci) {
    for (size_t i = 0; i < kMaxChannels; ++i) {
        channels_[i].local_cid = static_cast<uint16_t>(kBaseDynCid + i);
    }
    if (hci_) attach(hci_);
}

void L2cap::attach(Hci* hci) {
    hci_ = hci;
    if (!hci_) return;
    hci_->set_acl_rx_callback(
        [](void* ctx, uint16_t conn_handle, const uint8_t* data, size_t len) {
            static_cast<L2cap*>(ctx)->on_acl_rx(conn_handle, data, len);
        },
        this);
    hci_->set_disconnect_callback(
        [](void* ctx, uint16_t conn_handle, uint8_t /*reason*/) {
            static_cast<L2cap*>(ctx)->on_disconnect(conn_handle);
        },
        this);
}

bool L2cap::register_psm(uint16_t psm, L2capCallbacks cb) {
    for (size_t i = 0; i < kMaxPsmListeners; ++i) {
        if (psms_[i].used && psms_[i].psm == psm) {
            psms_[i].cb = cb;
            return true;
        }
    }
    for (size_t i = 0; i < kMaxPsmListeners; ++i) {
        if (!psms_[i].used) {
            psms_[i].psm = psm;
            psms_[i].cb = cb;
            psms_[i].used = true;
            return true;
        }
    }
    return false;
}

bool L2cap::register_fixed_cid(uint16_t cid, FixedCidFn fn, void* ctx) {
    for (size_t i = 0; i < kMaxFixedHandlers; ++i) {
        if (fixed_[i].used && fixed_[i].cid == cid) {
            fixed_[i].fn = fn;
            fixed_[i].ctx = ctx;
            return true;
        }
    }
    for (size_t i = 0; i < kMaxFixedHandlers; ++i) {
        if (!fixed_[i].used) {
            fixed_[i].cid = cid;
            fixed_[i].fn = fn;
            fixed_[i].ctx = ctx;
            fixed_[i].used = true;
            return true;
        }
    }
    return false;
}

uint8_t L2cap::next_sig_id() {
    uint8_t id = sig_id_++;
    if (sig_id_ == 0) sig_id_ = 1;
    return id;
}

L2cap::Channel* L2cap::alloc_channel() {
    for (size_t i = 0; i < kMaxChannels; ++i) {
        if (channels_[i].state == ChannelState::kClosed) {
            const uint16_t cid = static_cast<uint16_t>(kBaseDynCid + i);
            channels_[i] = Channel{};
            channels_[i].local_cid = cid;
            return &channels_[i];
        }
    }
    return nullptr;
}

L2cap::Channel* L2cap::find_channel_mut(uint16_t local_cid) {
    if (local_cid < kBaseDynCid || local_cid >= kBaseDynCid + kMaxChannels) return nullptr;
    Channel& ch = channels_[local_cid - kBaseDynCid];
    if (ch.state == ChannelState::kClosed) return nullptr;
    return &ch;
}

const L2cap::Channel* L2cap::find_channel(uint16_t local_cid) const {
    if (local_cid < kBaseDynCid || local_cid >= kBaseDynCid + kMaxChannels) return nullptr;
    const Channel& ch = channels_[local_cid - kBaseDynCid];
    if (ch.state == ChannelState::kClosed) return nullptr;
    return &ch;
}

uint16_t L2cap::connect(uint16_t conn_handle, uint16_t psm, uint16_t local_mtu,
                        L2capCallbacks cb) {
    if (!hci_) return 0;
    Channel* ch = alloc_channel();
    if (!ch) return 0;

    ch->conn_handle = conn_handle & 0x0FFFu;
    ch->psm = psm;
    ch->local_mtu = (local_mtu >= 48u) ? local_mtu : kDefaultMtu;
    ch->remote_mtu = kDefaultMtu;
    ch->state = ChannelState::kWaitConnect;
    ch->local_cfg_done = false;
    ch->remote_cfg_done = false;
    ch->cb = cb;
    if (!request(ch, kL2capConnReq)) {
        close_channel(ch, false);
        return 0;
    }
    return ch->local_cid;
}

bool L2cap::send(uint16_t local_cid, const uint8_t* data, size_t len) {
    Channel* ch = find_channel_mut(local_cid);
    if (!ch || ch->state != ChannelState::kOpen) return false;
    return send_fixed(ch->conn_handle, ch->remote_cid, data, len);
}

bool L2cap::send_fixed(uint16_t conn_handle, uint16_t cid, const uint8_t* data, size_t len) {
    if (!hci_ || len > kMaxPduSize) return false;
    uint8_t pdu[4 + kMaxPduSize];
    put_le16(pdu + 0, static_cast<uint16_t>(len));
    put_le16(pdu + 2, cid);
    if (len > 0 && data) {
        copy_bytes(pdu + 4, data, len);
    }
    return hci_->send_acl(conn_handle, pdu, 4u + len);
}

bool L2cap::disconnect(uint16_t local_cid) {
    Channel* ch = find_channel_mut(local_cid);
    if (!ch) return false;
    if (ch->state == ChannelState::kWaitDisconnect) return true;

    if (ch->remote_cid == 0) {
        close_channel(ch, true);
        return true;
    }

    ch->state = ChannelState::kWaitDisconnect;
    (void)request(ch, kL2capDisconnReq);
    return true;
}

bool L2cap::send_sig(uint16_t conn_handle, uint8_t code, uint8_t id,
                     const uint8_t* payload, uint16_t payload_len) {
    if (payload_len > 256u) return false;
    uint8_t buf[4 + 256];
    buf[0] = code;
    buf[1] = id;
    put_le16(buf + 2, payload_len);
    if (payload_len > 0 && payload) {
        copy_bytes(buf + 4, payload, payload_len);
    }
    return send_fixed(conn_handle, kCidL2capSig, buf, static_cast<size_t>(4u + payload_len));
}

// Sends the channel's request; a lost one is repeated by poll(), and what its loss closed is closed afterwards.
bool L2cap::send_request(const Channel& ch) {
    const bool config = ch.pending_code == kL2capConfigReq;
    uint8_t req[8];
    put_le16(req + 0, ch.pending_code == kL2capConnReq ? ch.psm : ch.remote_cid);
    put_le16(req + 2, config ? 0u : ch.local_cid); // flags 0: no continuation
    req[4] = 0x01u;                                // option: MTU
    req[5] = 0x02u;                                // its length
    put_le16(req + 6, ch.local_mtu);
    return send_sig(ch.conn_handle, ch.pending_code, ch.pending_sig_id, req, config ? 8u : 4u);
}

bool L2cap::request(Channel* ch, uint8_t code) {
    ch->pending_code = code;
    ch->pending_sig_id = next_sig_id();
    ch->pending_retries = 0;
    ch->pending_ext = 0;
    ch->pending_deadline = now_ms_ + kRtxMs;
    return send_request(*ch);
}

void L2cap::check_open(Channel* ch) {
    if (ch->state == ChannelState::kConfig && ch->local_cfg_done && ch->remote_cfg_done) {
        ch->state = ChannelState::kOpen;
        if (ch->cb.on_open) {
            ch->cb.on_open(ch->cb.ctx, ch->local_cid, ch->conn_handle, ch->psm, ch->remote_mtu);
        }
    }
}

void L2cap::close_channel(Channel* ch, bool notify) {
    const uint16_t cid = ch->local_cid;
    const L2capCallbacks cb = ch->cb;
    *ch = Channel{};
    ch->local_cid = cid;
    ch->state = ChannelState::kClosed;
    if (notify && cb.on_close) {
        cb.on_close(cb.ctx, cid);
    }
}

void L2cap::poll(uint32_t now_ms) {
    now_ms_ = now_ms;
    for (Channel& ch : channels_) {
        if (ch.pending_code == 0 || static_cast<int32_t>(now_ms - ch.pending_deadline) < 0) continue;
        if (ch.pending_retries == kMaxRetries) {
            close_channel(&ch, true);
            continue;
        }
        ch.pending_deadline = now_ms + (kRtxMs << ++ch.pending_retries);
        (void)send_request(ch);
    }
}

void L2cap::on_acl_rx(uint16_t conn_handle, const uint8_t* data, size_t len) {
    if (!data || len < 4) return;
    const uint16_t pdu_len = get_le16(data + 0);
    const uint16_t cid = get_le16(data + 2);
    if (static_cast<size_t>(4u + pdu_len) > len) return;
    const uint8_t* payload = data + 4;

    if (cid == kCidL2capSig) {
        handle_signaling(conn_handle, payload, pdu_len);
        return;
    }

    // Check registered fixed CID handlers (ATT 0x0004, SMP 0x0006, etc.)
    for (size_t i = 0; i < kMaxFixedHandlers; ++i) {
        if (fixed_[i].used && fixed_[i].cid == cid && fixed_[i].fn) {
            fixed_[i].fn(fixed_[i].ctx, conn_handle, payload, pdu_len);
            return;
        }
    }

    // Dynamic channel dispatch
    Channel* ch = find_channel_mut(cid);
    if (ch && ch->state == ChannelState::kOpen && ch->conn_handle == (conn_handle & 0x0FFFu)) {
        if (ch->cb.on_data) {
            ch->cb.on_data(ch->cb.ctx, ch->local_cid, payload, pdu_len);
        }
    }
}

void L2cap::on_disconnect(uint16_t conn_handle) {
    const uint16_t h = conn_handle & 0x0FFFu;
    for (size_t i = 0; i < kMaxChannels; ++i) {
        if (channels_[i].state != ChannelState::kClosed && channels_[i].conn_handle == h) {
            close_channel(&channels_[i], true);
        }
    }
    if (disconnect_listener_) disconnect_listener_(disconnect_listener_ctx_, h);
}

void L2cap::handle_signaling(uint16_t conn_handle, const uint8_t* data, size_t len) {
    size_t pos = 0;
    while (pos + 4 <= len) {
        const uint8_t code = data[pos + 0];
        const uint8_t id = data[pos + 1];
        const uint16_t cmd_len = get_le16(data + pos + 2);
        if (pos + 4u + cmd_len > len) break;
        const uint8_t* p = data + pos + 4;

        switch (code) {
        case kL2capConnReq:
            handle_conn_req(conn_handle, id, p, cmd_len);
            break;
        case kL2capConnRsp:
            handle_conn_rsp(conn_handle, id, p, cmd_len);
            break;
        case kL2capConfigReq:
            handle_config_req(conn_handle, id, p, cmd_len);
            break;
        case kL2capConfigRsp:
            handle_config_rsp(conn_handle, id, p, cmd_len);
            break;
        case kL2capDisconnReq:
            handle_disconn_req(conn_handle, id, p, cmd_len);
            break;
        case kL2capDisconnRsp:
            handle_disconn_rsp(conn_handle, id, p, cmd_len);
            break;
        case kL2capInfoReq:
            handle_info_req(conn_handle, id, p, cmd_len);
            break;
        default:
            break;
        }
        pos += static_cast<size_t>(4u + cmd_len);
    }
}

void L2cap::handle_conn_req(uint16_t conn_handle, uint8_t id, const uint8_t* p, size_t len) {
    if (len < 4) return;
    const uint16_t psm = get_le16(p + 0);
    const uint16_t scid = get_le16(p + 2);

    const PsmEntry* listener = nullptr;
    for (size_t i = 0; i < kMaxPsmListeners; ++i) {
        if (psms_[i].used && psms_[i].psm == psm) {
            listener = &psms_[i];
            break;
        }
    }

    uint8_t rsp[8];
    if (listener && listener->cb.accept) {
        if (!listener->cb.accept(listener->cb.ctx, conn_handle, psm)) listener = nullptr;
        for (const auto& c : channels_)
            if (c.state != ChannelState::kClosed && c.conn_handle == conn_handle && c.psm == psm)
                listener = nullptr;
    }
    if (!listener) {
        put_le16(rsp + 0, 0x0000u); // Dest CID
        put_le16(rsp + 2, scid);    // Source CID
        put_le16(rsp + 4, 0x0002u); // Result: PSM not supported
        put_le16(rsp + 6, 0x0000u); // Status
        send_sig(conn_handle, kL2capConnRsp, id, rsp, sizeof(rsp));
        return;
    }

    Channel* ch = alloc_channel();
    if (!ch) {
        put_le16(rsp + 0, 0x0000u);
        put_le16(rsp + 2, scid);
        put_le16(rsp + 4, 0x0004u); // Result: No resources available
        put_le16(rsp + 6, 0x0000u);
        send_sig(conn_handle, kL2capConnRsp, id, rsp, sizeof(rsp));
        return;
    }

    ch->conn_handle = conn_handle & 0x0FFFu;
    ch->psm = psm;
    ch->remote_cid = scid;
    ch->local_mtu = kDefaultMtu;
    ch->remote_mtu = kDefaultMtu;
    ch->state = ChannelState::kConfig;
    ch->local_cfg_done = false;
    ch->remote_cfg_done = false;
    ch->cb = listener->cb;

    put_le16(rsp + 0, ch->local_cid);
    put_le16(rsp + 2, scid);
    put_le16(rsp + 4, 0x0000u); // Success
    put_le16(rsp + 6, 0x0000u);
    send_sig(conn_handle, kL2capConnRsp, id, rsp, sizeof(rsp));

    (void)request(ch, kL2capConfigReq);
}

void L2cap::handle_conn_rsp(uint16_t conn_handle, uint8_t id, const uint8_t* p, size_t len) {
    if (len < 8) return;
    const uint16_t dcid = get_le16(p + 0);
    const uint16_t scid = get_le16(p + 2);
    const uint16_t result = get_le16(p + 4);

    Channel* ch = find_channel_mut(scid);
    if (!ch || ch->conn_handle != (conn_handle & 0x0FFFu)) return;
    if (ch->state != ChannelState::kWaitConnect || ch->pending_code != kL2capConnReq || id != ch->pending_sig_id) return;

    if (result == 0x0001u) {
        // Pending (e.g., authentication/authorization in progress); bound peer extensions
        if (++ch->pending_ext > 8u) {
            close_channel(ch, true);
            return;
        }
        if (dcid != 0) ch->remote_cid = dcid;
        ch->pending_deadline = now_ms_ + kErtxMs;
        ch->pending_retries = kMaxRetries;
        return;
    }
    ch->pending_code = 0;
    if (result != 0x0000u) {
        close_channel(ch, true);
        return;
    }

    ch->remote_cid = dcid;
    ch->state = ChannelState::kConfig;
    (void)request(ch, kL2capConfigReq);
}

void L2cap::handle_config_req(uint16_t conn_handle, uint8_t id, const uint8_t* p, size_t len) {
    if (len < 4) return;
    const uint16_t dcid = get_le16(p + 0);
    const uint16_t flags = get_le16(p + 2);

    Channel* ch = find_channel_mut(dcid);
    if (!ch || ch->conn_handle != (conn_handle & 0x0FFFu)) return;

    // Parse options (specifically MTU option 0x01)
    size_t pos = 4;
    bool has_mtu = false;
    while (pos + 2 <= len) {
        const uint8_t opt_type = p[pos + 0] & 0x7Fu;
        const uint8_t opt_len = p[pos + 1];
        if (pos + 2u + opt_len > len) break;
        if (opt_type == 0x01u && opt_len == 2u) {
            ch->remote_mtu = get_le16(p + pos + 2);
            has_mtu = true;
        }
        pos += static_cast<size_t>(2u + opt_len);
    }

    uint8_t rsp[10];
    put_le16(rsp + 0, ch->remote_cid);
    put_le16(rsp + 2, flags & 0x0001u); // Echo continuation flag
    put_le16(rsp + 4, 0x0000u);         // Result: Success
    uint16_t rsp_len = 6;
    if (has_mtu) {
        rsp[6] = 0x01u;
        rsp[7] = 0x02u;
        put_le16(rsp + 8, ch->remote_mtu);
        rsp_len = 10;
    }
    send_sig(conn_handle, kL2capConfigRsp, id, rsp, rsp_len);

    if ((flags & 0x0001u) == 0) {
        ch->remote_cfg_done = true;
        check_open(ch);
    }
}

void L2cap::handle_config_rsp(uint16_t conn_handle, uint8_t id, const uint8_t* p, size_t len) {
    if (len < 6) return;
    const uint16_t scid = get_le16(p + 0);
    const uint16_t flags = get_le16(p + 2);
    const uint16_t result = get_le16(p + 4);

    Channel* ch = find_channel_mut(scid);
    if (!ch || ch->conn_handle != (conn_handle & 0x0FFFu) || ch->state != ChannelState::kConfig ||
        ch->pending_code != kL2capConfigReq || id != ch->pending_sig_id) return;
    if (result != 0x0000u) {
        disconnect(ch->local_cid);
        return;
    }
    if (flags & 0x0001u) {
        if (++ch->pending_ext > 8u) {
            disconnect(ch->local_cid);
            return;
        }
        ch->pending_deadline = now_ms_ + kRtxMs;
        return;
    }
    ch->pending_code = 0;
    ch->local_cfg_done = true;
    check_open(ch);
}

void L2cap::handle_disconn_req(uint16_t conn_handle, uint8_t id, const uint8_t* p, size_t len) {
    if (len < 4) return;
    const uint16_t dcid = get_le16(p + 0);
    const uint16_t scid = get_le16(p + 2);

    uint8_t rsp[4];
    put_le16(rsp + 0, dcid);
    put_le16(rsp + 2, scid);
    send_sig(conn_handle, kL2capDisconnRsp, id, rsp, sizeof(rsp));

    Channel* ch = find_channel_mut(dcid);
    if (ch && ch->conn_handle == (conn_handle & 0x0FFFu)) {
        close_channel(ch, true);
    }
}

void L2cap::handle_disconn_rsp(uint16_t conn_handle, uint8_t id, const uint8_t* p, size_t len) {
    if (len < 4) return;
    const uint16_t scid = get_le16(p + 2);
    Channel* ch = find_channel_mut(scid);
    if (ch && ch->conn_handle == (conn_handle & 0x0FFFu) && ch->pending_code == kL2capDisconnReq && id == ch->pending_sig_id) {
        close_channel(ch, true);
    }
}

void L2cap::handle_info_req(uint16_t conn_handle, uint8_t id, const uint8_t* p, size_t len) {
    if (len < 2) return;
    const uint16_t info_type = get_le16(p + 0);
    if (info_type == 0x0002u) {
        // Extended Features Supported -> 0 (Basic mode)
        uint8_t rsp[8] = {};
        put_le16(rsp + 0, info_type);
        put_le16(rsp + 2, 0x0000u); // Success
        send_sig(conn_handle, kL2capInfoRsp, id, rsp, sizeof(rsp));
    } else if (info_type == 0x0003u) {
        // Fixed Channels Supported -> bit 1 (L2CAP Signaling)
        uint8_t rsp[12] = {};
        put_le16(rsp + 0, info_type);
        put_le16(rsp + 2, 0x0000u); // Success
        rsp[4] = 0x02u;
        send_sig(conn_handle, kL2capInfoRsp, id, rsp, sizeof(rsp));
    } else {
        uint8_t rsp[4];
        put_le16(rsp + 0, info_type);
        put_le16(rsp + 2, 0x0001u); // Not supported
        send_sig(conn_handle, kL2capInfoRsp, id, rsp, sizeof(rsp));
    }
}

} // namespace bt
