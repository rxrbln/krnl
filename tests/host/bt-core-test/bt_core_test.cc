// Bluetooth L2CAP pending state, ACL failure teardown, and LE identity checks
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "bt/core/hci.h"
#include "bt/core/l2cap.h"

#include <cstdio>
#include <cstring>
#include <vector>

namespace {

unsigned checks = 0, failed = 0;
#define CHECK(x) do { ++checks; if (!(x)) { ++failed; std::printf("FAIL line %d: %s\n", __LINE__, #x); } } while (0)

struct FakeTransport final : bt::HciTransport {
    std::vector<uint8_t> event;
    std::vector<uint8_t> last_cmd;
    unsigned acl_sent = 0;
    int fail_acl_at = -1;

    const char* driver_name() const override { return "fake"; }
    bool is_up() const override { return true; }
    bool send_cmd(const uint8_t* data, size_t len) override {
        last_cmd.assign(data, data + len);
        return true;
    }
    bool send_acl(const uint8_t*, size_t) override {
        const unsigned attempt = acl_sent++;
        if (fail_acl_at >= 0 && attempt >= static_cast<unsigned>(fail_acl_at)) return false;
        return true;
    }
    size_t poll_event(uint8_t* buf, size_t cap) override {
        if (event.empty()) return 0;
        const size_t n = event.size() < cap ? event.size() : cap;
        std::memcpy(buf, event.data(), n);
        event.clear();
        return n;
    }
    size_t poll_acl(uint8_t*, size_t) override { return 0; }
};

void put16(uint8_t* p, uint16_t v) {
    p[0] = static_cast<uint8_t>(v);
    p[1] = static_cast<uint8_t>(v >> 8);
}

void signal(bt::L2cap& l2cap, uint16_t handle, uint8_t code, uint8_t id, const uint8_t* payload, size_t len) {
    uint8_t packet[64]{};
    put16(packet, static_cast<uint16_t>(len + 4));
    put16(packet + 2, bt::kCidL2capSig);
    packet[4] = code;
    packet[5] = id;
    put16(packet + 6, static_cast<uint16_t>(len));
    if (len) std::memcpy(packet + 8, payload, len);
    l2cap.on_acl_rx(handle, packet, len + 8);
}

void connection_response(bt::L2cap& l2cap, uint16_t handle, uint16_t cid) {
    const bt::L2cap::Channel* ch = l2cap.find_channel(cid);
    CHECK(ch != nullptr);
    if (!ch) return;
    uint8_t response[8]{};
    put16(response, 0x70);
    put16(response + 2, cid);
    signal(l2cap, handle, bt::kL2capConnRsp, ch->pending_sig_id, response, sizeof(response));
}

void test_config_continuation() {
    FakeTransport transport;
    bt::Hci hci(&transport);
    bt::L2cap l2cap(&hci);
    const uint16_t cid = l2cap.connect(1, bt::kPsmHidCtrl, bt::L2cap::kDefaultMtu, {});
    CHECK(cid != 0);
    connection_response(l2cap, 1, cid);
    const bt::L2cap::Channel* ch = l2cap.find_channel(cid);
    CHECK(ch && ch->pending_code == bt::kL2capConfigReq);
    if (!ch) return;
    const uint8_t id = ch->pending_sig_id;

    l2cap.poll(500);
    uint8_t response[6]{};
    put16(response, cid);
    put16(response + 2, 1);
    signal(l2cap, 1, bt::kL2capConfigRsp, id, response, sizeof(response));
    ch = l2cap.find_channel(cid);
    CHECK(ch && ch->pending_code == bt::kL2capConfigReq && ch->pending_sig_id == id);
    CHECK(ch && !ch->local_cfg_done);
    const unsigned sent = transport.acl_sent;
    l2cap.poll(1001);
    CHECK(transport.acl_sent == sent);

    put16(response + 2, 0);
    signal(l2cap, 1, bt::kL2capConfigRsp, id, response, sizeof(response));
    ch = l2cap.find_channel(cid);
    CHECK(ch && ch->pending_code == 0 && ch->local_cfg_done);
}

// A request the controller had no room for is repeated, a peer that asks its user has a minute.
void test_lost_and_pending() {
    FakeTransport transport;
    bt::Hci hci(&transport);
    bt::L2cap l2cap(&hci);
    const uint16_t cid = l2cap.connect(1, bt::kPsmHidCtrl, bt::L2cap::kDefaultMtu, {});
    uint8_t wait[8]{};
    put16(wait + 2, cid);
    put16(wait + 4, 1);
    const bt::L2cap::Channel* ch = l2cap.find_channel(cid);
    CHECK(ch != nullptr);
    if (!ch) return;
    signal(l2cap, 1, bt::kL2capConnRsp, ch->pending_sig_id, wait, sizeof(wait));
    l2cap.poll(59000);
    CHECK(l2cap.find_channel(cid) != nullptr && transport.acl_sent == 1);

    transport.fail_acl_at = 1;
    connection_response(l2cap, 1, cid);
    CHECK(l2cap.find_channel(cid) != nullptr && transport.acl_sent == 2);
    transport.fail_acl_at = -1;
    l2cap.poll(60000);
    CHECK(ch->pending_code == bt::kL2capConfigReq && transport.acl_sent == 3);
    CHECK(l2cap.disconnect(cid) && ch->pending_code == bt::kL2capDisconnReq);
    l2cap.poll(61000);
    l2cap.poll(63000);
    CHECK(l2cap.find_channel(cid) != nullptr);
    l2cap.poll(67000);
    CHECK(l2cap.find_channel(cid) == nullptr && transport.acl_sent == 6);
}

void add_le_connection(FakeTransport& transport, bt::Hci& hci, uint16_t handle, const bt::BdAddr& addr, bt::AddrType type) {
    uint8_t event[2 + 1 + 18]{};
    event[0] = bt::kHciEvtLeMeta;
    event[1] = 19;
    event[2] = bt::kHciLeSubevtConnComplete;
    event[3] = 0;
    put16(event + 4, handle);
    event[6] = 0;
    event[7] = type == bt::AddrType::kRandom ? 1 : 0;
    std::memcpy(event + 8, addr.b, 6);
    transport.event.assign(event, event + sizeof(event));
    hci.poll();
}

void test_acl_disconnect_and_identity() {
    FakeTransport transport;
    bt::Hci hci(&transport);
    bt::BdAddr addr{};
    for (unsigned i = 0; i < 6; ++i) addr.b[i] = static_cast<uint8_t>(i + 1);
    add_le_connection(transport, hci, 1, addr, bt::AddrType::kPublic);
    add_le_connection(transport, hci, 2, addr, bt::AddrType::kRandom);
    const bt::Hci::Connection* pub = hci.find_connection_by_addr(addr, bt::AddrType::kPublic);
    const bt::Hci::Connection* random = hci.find_connection_by_addr(addr, bt::AddrType::kRandom);
    CHECK(pub && pub->handle == 1);
    CHECK(random && random->handle == 2);

    uint8_t data[300]{};
    transport.fail_acl_at = 0; // nothing sent yet: the link stays
    CHECK(!hci.send_acl(1, data, sizeof(data)) && hci.find_connection(1) != nullptr);
    transport.acl_sent = 0;
    transport.fail_acl_at = 1;
    CHECK(!hci.send_acl(1, data, sizeof(data)));
    CHECK(hci.find_connection(1) != nullptr); // a PDU is lost, not the link
}

} // namespace

int main() {
    test_config_continuation();
    test_lost_and_pending();
    test_acl_disconnect_and_identity();
    std::printf("Bluetooth core: %u checks, %u failed\n", checks, failed);
    return failed != 0;
}
