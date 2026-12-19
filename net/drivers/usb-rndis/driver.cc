// USB Remote NDIS framing (RNDIS 1.0; e.g. phone tethering): frames in packet messages, set up by control messages
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/usb-net.h"

namespace net {
namespace {

constexpr uint8_t  kReqSendCommand = 0x00u, kReqGetResponse = 0x01u;
constexpr uint32_t kMsgPacket = 1, kMsgInit = 2, kMsgHalt = 3, kMsgQuery = 4, kMsgSet = 5, kMsgIndicate = 7, kMsgKeepalive = 8;
constexpr uint32_t kCompletion = 0x80000000u;
constexpr uint32_t kStatusConnect = 0x4001000Bu, kStatusDisconnect = 0x4001000Cu;
constexpr uint32_t kOidPacketFilter = 0x0001010Eu, kOidConnectStatus = 0x00010114u, kOidPermanentAddress = 0x01010101u;
constexpr uint32_t kFilterDirected = 1u << 0, kFilterAllMulticast = 1u << 2, kFilterBroadcast = 1u << 3;

constexpr uint32_t kFilterPromisc = 1u << 5;
constexpr uint32_t kFilterNormal = kFilterDirected | kFilterAllMulticast | kFilterBroadcast;

constexpr uint32_t kPacketHeader = 44;
constexpr uint32_t kRequestHeader = 28;  // of query and set messages
constexpr uint32_t kMsgMax = 1025;       // a host takes responses of at least this size

bool send_msg(UsbNet* d, uint8_t* msg, uint32_t len) {
    return usb_net_request(d, 0x21u, kReqSendCommand, 0u, d->fn.ctrl_iface, msg, static_cast<uint16_t>(len)) >= 0;
}

// Reads a message into rndis.msg; returns its length or 0 if the device has none.
uint32_t get_msg(UsbNet* d) {
    uint8_t* m = d->rndis.msg.data();
    const int32_t n = usb_net_request(d, 0xA1u, kReqGetResponse, 0u, d->fn.ctrl_iface, m, kMsgMax);
    if (n < 12) return 0;
    const uint32_t len = abi::rd_le32(m + 4);
    return len >= 12u && len <= static_cast<uint32_t>(n) ? len : 0u;
}

// Messages the device sends on its own.
void handle_msg(UsbNet* d) {
    const uint8_t* m = d->rndis.msg.data();
    const uint32_t type = abi::rd_le32(m), arg = abi::rd_le32(m + 8);
    if (type == kMsgIndicate && (arg == kStatusConnect || arg == kStatusDisconnect)) d->link = arg == kStatusConnect;
    if (type != kMsgKeepalive) return;
    uint8_t reply[16]{};
    abi::wr_le32(reply, kMsgKeepalive | kCompletion);
    abi::wr_le32(reply + 4, sizeof(reply));
    abi::wr_le32(reply + 8, arg);
    (void)send_msg(d, reply, sizeof(reply));
}

// Sends the request in rndis.msg and waits for its completion, which replaces it; returns its length or 0.
uint32_t command(UsbNet* d, uint32_t type, uint32_t len, bool* refused = nullptr) {
    uint8_t* m = d->rndis.msg.data();
    const uint32_t id = ++d->rndis.id;
    abi::wr_le32(m, type);
    abi::wr_le32(m + 4, len);
    abi::wr_le32(m + 8, id);
    d->rndis.busy = true;
    uint32_t got = 0;
    bool waiting = send_msg(d, m, len);
    // Bound runtime filter changes separately from the longer probe handshake.
    const uint32_t tries = refused ? 20u : 120u;
    for (uint32_t t = 0; waiting && !d->gone && t < tries; ++t) {
        usb_net_poll_notify(d); // some devices answer only once their notification has been read
        got = get_msg(d);
        if (got >= 16u && abi::rd_le32(m) == (type | kCompletion) && abi::rd_le32(m + 8) == id) {
            if (abi::rd_le32(m + 12) != 0u) {
                if (refused) *refused = true;
                got = 0;
            }
            waiting = false;
        } else if (got) {
            handle_msg(d);
        } else {
            usb::usb_sleep_ms(*d->ring, t < 20u ? 2u : 40u);
        }
    }
    d->rndis.busy = false;
    return waiting ? 0u : got;
}

// Query and set messages carry `len` bytes behind their header; a query needs room for the answer there.
uint32_t oid_command(UsbNet* d, uint32_t type, uint32_t oid, uint32_t value, uint32_t len, bool* refused = nullptr) {
    uint8_t* m = d->rndis.msg.data();
    __builtin_memset(m, 0, kRequestHeader + len);
    abi::wr_le32(m + 12, oid);
    abi::wr_le32(m + 16, len);
    abi::wr_le32(m + 20, kRequestHeader - 8u); // offsets count from the request number
    abi::wr_le32(m + kRequestHeader, value);
    return command(d, type, kRequestHeader + len, refused);
}

const uint8_t* query(UsbNet* d, uint32_t oid, uint32_t room, uint32_t want) {
    const uint32_t n = oid_command(d, kMsgQuery, oid, 0u, room);
    if (n < 24u) return nullptr;
    const uint8_t* m = d->rndis.msg.data();
    const uint32_t len = abi::rd_le32(m + 16), at = abi::rd_le32(m + 20);
    return len >= want && at <= n - 8u && len <= n - 8u - at ? m + 8 + at : nullptr;
}

bool rndis_setup(UsbNet* d) {
    if (!d->rndis.msg.resize(kMsgMax)) return false;
    uint8_t* m = d->rndis.msg.data();
    d->rx_size = d->hcd->max_buf;
    abi::wr_le32(m + 12, 1u); // version 1.0
    abi::wr_le32(m + 16, 0u);
    abi::wr_le32(m + 20, d->rx_size);
    if (command(d, kMsgInit, 24u) < 44u || abi::rd_le32(m + 28) != 0u) return false; // medium 802.3
    const uint32_t frames = abi::rd_le32(m + 32), size = abi::rd_le32(m + 36), shift = abi::rd_le32(m + 40);
    if (size < kPacketHeader + kEthMin) return false;
    d->tx_size = size < d->hcd->max_buf ? size : d->hcd->max_buf;
    d->tx_max_frames = frames ? frames : 1u;
    d->rndis.align = 1u << (shift < 7u ? shift : 7u);
    if (d->max_frame > d->tx_size - kPacketHeader) d->max_frame = d->tx_size - kPacketHeader;

    const uint8_t* mac = query(d, kOidPermanentAddress, 48u, 6u);
    if (!mac || (mac[0] & 1u)) return false;
    __builtin_memcpy(d->base.mac, mac, 6);
    return true;
}

int32_t rndis_promisc(NicDev* n, abi::IoRing&, bool on) {
    auto* d = reinterpret_cast<UsbNet*>(n);
    if (d->gone) return abi::kErrReset;
    const uint32_t filter = kFilterNormal | (on ? kFilterPromisc : 0u);
    bool refused = false;
    if (oid_command(d, kMsgSet, kOidPacketFilter, filter, 4u, &refused)) return abi::kErrOk;
    return on && refused ? abi::kErrNotImpl : abi::kErrIo;
}

// A filter other than 0 starts the flow of packets.
bool rndis_start(UsbNet* d) {
    if (!oid_command(d, kMsgSet, kOidPacketFilter, kFilterNormal, 4u)) return false;
    d->base.set_promisc = rndis_promisc;
    if (const uint8_t* s = query(d, kOidConnectStatus, 4u, 4u)) d->link = abi::rd_le32(s) == 0u;
    for (uint32_t i = 0; i < 16u && get_msg(d); ++i) handle_msg(d); // sent while the requests were running
    return true;
}

bool rndis_rx_next(UsbNet* /*d*/, const uint8_t* data, UsbNetRx* rx, const uint8_t** frame, uint32_t* len) {
    while (rx->pos + 8u <= rx->len) {
        const uint8_t* m = data + rx->pos;
        const uint32_t size = abi::rd_le32(m + 4);
        if (size < 8u || size > rx->len - rx->pos) return false;
        rx->pos += size;
        if (abi::rd_le32(m) != kMsgPacket || size < kPacketHeader) continue;
        const uint32_t at = abi::rd_le32(m + 8), n = abi::rd_le32(m + 12);
        if (at > size - 8u || n > size - 8u - at) continue;
        *frame = m + 8 + at;
        *len = n;
        return true;
    }
    return false;
}

// Padding belongs to the message in front of it.
void pad_last(UsbNet* d, uint8_t* buf, uint32_t end) {
    __builtin_memset(buf + d->tx_len, 0, end - d->tx_len);
    d->tx_len = end;
    abi::wr_le32(buf + d->rndis.last + 4, end - d->rndis.last);
}

bool rndis_tx_add(UsbNet* d, uint8_t* buf, const uint8_t* frame, uint32_t len) {
    const uint32_t at = (d->tx_len + d->rndis.align - 1u) & ~(d->rndis.align - 1u);
    if (d->tx_frames == d->tx_max_frames || at + kPacketHeader + (len < kEthMin ? kEthMin : len) > d->tx_size) return false;
    if (d->tx_frames) pad_last(d, buf, at);
    uint8_t* m = buf + at;
    __builtin_memset(m, 0, kPacketHeader);
    const uint32_t n = usb_net_put_frame(m + kPacketHeader, frame, len);
    abi::wr_le32(m, kMsgPacket);
    abi::wr_le32(m + 4, kPacketHeader + n);
    abi::wr_le32(m + 8, kPacketHeader - 8u);
    abi::wr_le32(m + 12, n);
    d->rndis.last = at;
    d->tx_len = at + kPacketHeader + n;
    return true;
}

// Devices need not expect an empty packet, so the transfer itself ends in a short one.
void rndis_tx_end(UsbNet* d, uint8_t* buf) {
    if (d->tx_len % d->tx.max_pkt == 0u && d->tx_len < d->tx_size) pad_last(d, buf, d->tx_len + 1u);
}

// The only notification says that a message is waiting.
bool rndis_notify(UsbNet* d, const uint8_t* /*msg*/, uint32_t /*len*/) {
    if (!d->rndis.busy && get_msg(d)) handle_msg(d);
    return true;
}

void rndis_stop(UsbNet* d) {
    uint8_t halt[12]{};
    abi::wr_le32(halt, kMsgHalt);
    abi::wr_le32(halt + 4, sizeof(halt));
    abi::wr_le32(halt + 8, ++d->rndis.id);
    (void)send_msg(d, halt, sizeof(halt));
}

} // namespace

const UsbNetFraming kUsbRndis = {
    .name = "usb-rndis",
    .kind = usb::UsbNetKind::kRndis,
    .send_zlp = false,
    .setup = rndis_setup,
    .start = rndis_start,
    .rx_next = rndis_rx_next,
    .tx_add = rndis_tx_add,
    .tx_end = rndis_tx_end,
    .notify = rndis_notify,
    .stop = rndis_stop,
};

} // namespace net
