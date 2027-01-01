// NIC submission results, TCP state, and bounded fragment reassembly storage
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#define KRNL_HOST_TEST
#include "scripts/fake-kernel.h"

#include "../../../net/net-srv/addr.cc"
#include "../../../net/net-srv/iface.cc"
#include "../../../net/net-srv/ip.cc"
#include "../../../net/net-srv/tcp.cc"

namespace net {

abi::IoRing g_ring{};
uint32_t g_now = 0;
bool g_firewall = false, g_nat = false;
void bridge_output(Iface*, const uint8_t*, size_t) {}
bool route_find(const Ip&, const Ip&, Iface*, Hop*, bool) { return false; }
bool fw_out(const Hop&, const Ip&, const uint8_t*, size_t, size_t) { return true; }
bool nat_postrouting(Iface*, Iface*, uint8_t*, size_t, size_t, bool) { return true; }
uint8_t* vlan_tag(Iface*, const uint8_t* frame, size_t) { return const_cast<uint8_t*>(frame); }
void bond_tx(const Bond*, const uint8_t*, size_t, BondFlow) {}
void capture_packet(Iface*, const uint8_t*, size_t, abi::CaptureDirection) {}
void vdev_l2_tx(Iface*, const uint8_t*, size_t) {}
bool wg_output(Iface*, const uint8_t*, size_t) { return false; }
bool vdev_tun_tx(Iface*, const uint8_t*, size_t) { return false; }
void wake_at(uint32_t) {}
void ndp_solicit(Iface*, const Ip&, const uint8_t*) {}
bool fw_in(const Rx&, const uint8_t*, size_t) { return true; }
void nat_commit_local(const Rx&) {}
void udp_input(const Rx&, const uint8_t*, size_t) {}
void udp_error(const Ip&, uint16_t, const Ip&, uint16_t) {}
void query_echo(const Rx&, uint16_t, uint16_t) {}
bool ndp_input(const Rx&, const uint8_t*, size_t) { return false; }
uint32_t random32() {
    static uint32_t state = 0x51A7C0DEu;
    state ^= state << 13;
    state ^= state >> 17;
    state ^= state << 5;
    return state;
}
bool g_seeded = true;
bool secure_random(void* p, size_t n) {
    if (!g_seeded) return false;
    auto* bytes = static_cast<uint8_t*>(p);
    for (size_t i = 0; i < n; ++i) bytes[i] = static_cast<uint8_t>(random32());
    return true;
}

bool tx_ok = false;

size_t part_list_storage() { return g_parts.capacity() * sizeof(Reassembly*); }

void test_frame_result() {
    Iface ifc{};
    NicDev nic{};
    ifc.nic = &nic;
    nic.tx_frame_iov = [](NicDev*, abi::IoRing&, const uint8_t*, size_t,
                          const uint8_t*, size_t, const uint8_t*, size_t, const TxOffload*) {
        return tx_ok;
    };
    uint8_t hdr[64]{};
    const uint8_t dst[6] = {1, 2, 3, 4, 5, 6};
    CHECK(!send_frame_iov(&ifc, hdr, 14, nullptr, 0, nullptr, 0, dst, kTypeIp4, nullptr));
    CHECK(ifc.tx_frames == 0 && ifc.tx_bytes == 0);
    tx_ok = true;
    CHECK(send_frame_iov(&ifc, hdr, 14, nullptr, 0, nullptr, 0, dst, kTypeIp4, nullptr));
    CHECK(ifc.tx_frames == 1 && ifc.tx_bytes == kMinFrame);
}

void test_tcp_result() {
    Iface ifc{};
    NicDev nic{};
    ifc.nic = &nic;
    nic.tx_frame_iov = [](NicDev*, abi::IoRing&, const uint8_t*, size_t,
                          const uint8_t*, size_t, const uint8_t*, size_t, const TxOffload*) {
        return false;
    };
    Conn c{};
    c.remote = ip4(0xE0000001u);
    c.local = ip4(0x0A000002u);
    c.lport = 1234;
    c.rport = 80;
    c.mss = 536;
    c.fin_sent = false;
    c.ack_due = true;
    c.ack_segs = 2;
    c.ack_at = 7;
    c.acks = 3;
    Hop hop{};
    hop.ifc = &ifc;
    hop.next = c.remote;
    hop.src = c.local;
    CHECK(!send(&c, 0, 0, kFin | kAck, &hop));
    CHECK(!c.fin_sent && c.ack_due && c.ack_segs == 2 && c.ack_at == 7 && c.acks == 3);
    c.ack_segs = 0;
    CHECK(!send(&c, 0, 0, kAck, &hop)); // an ACK alone is due again after a moment
    CHECK(!c.ack_due && c.ack_segs == 1 && !due(c.ack_at) && due(c.ack_at - 11u) && c.acks == 3);
    const uint8_t udp[8]{};
    CHECK(ip_output_iov(hop, c.remote, kProtoUdp, udp, sizeof(udp), nullptr, 0, nullptr, 0, 1, false, nullptr));
}

void test_spans() {
    Spans spans;
    for (size_t i = 0; i < Spans::kMax; ++i) {
        const uint32_t at = static_cast<uint32_t>(i * 4);
        CHECK(spans.add(0, at, at + 1));
    }
    CHECK(spans.size() == Spans::kMax);
    CHECK(spans.list().capacity() * sizeof(Span) >= Spans::kMax * sizeof(Span));
    CHECK(!spans.add(0, Spans::kMax * 4, Spans::kMax * 4 + 1));
    CHECK(spans.add(0, 1, 4));
    CHECK(spans.size() == Spans::kMax - 1);
    CHECK(spans[0].from == 0 && spans[0].to == 5);
}

void clear_parts() {
    while (g_parts.size()) drop_part(g_parts.size() - 1u);
    CHECK(g_parts_bytes == part_list_storage());
    g_parts.reset();
    g_parts_bytes = 0;
}

void check_part_accounting() {
    size_t bytes = part_list_storage();
    for (Reassembly* r : g_parts) bytes += r->storage();
    CHECK(g_parts_bytes == bytes);
    CHECK(g_parts_bytes <= kMaxReassembly);
}

void test_reassembly_accounting() {
    Iface ifc{};
    uint8_t packet[64]{};
    const uint8_t payload[8] = {1, 2, 3, 4, 5, 6, 7, 8};
    Rx rx{};
    rx.ifc = &ifc;
    rx.src = ip4(0xC0000201u);
    rx.dst = ip4(0xC0000202u);
    rx.proto = 17;
    rx.pkt = packet;
    rx.pkt_len = sizeof(packet);

    fragment_input(rx, 7, 0, true, payload, sizeof(payload));
    CHECK(g_parts.size() == 1);
    Reassembly* r = g_parts[0];
    CHECK(r->first.size() == sizeof(packet));
    CHECK(r->have.list().capacity() != 0);
    CHECK(g_parts_bytes > sizeof(Reassembly) + r->data.size());
    check_part_accounting();
    fragment_input(rx, 7, 16, true, payload, sizeof(payload));
    CHECK(g_parts.size() == 1 && g_parts[0]->have.size() == 2);
    check_part_accounting();
    clear_parts();

    fragment_input(rx, 8, 0, false, payload, sizeof(payload));
    CHECK(g_parts.empty());
    check_part_accounting();
    clear_parts();

    const uint64_t delivered = g_stats.delivered;
    fragment_input(rx, 9, 0, true, payload, sizeof(payload));
    CHECK(g_parts.size() == 1);
    fragment_input(rx, 9, 0, true, payload, sizeof(payload));
    CHECK(g_parts.size() == 1);
    fragment_input(rx, 9, 8, false, payload, sizeof(payload));
    CHECK(g_parts.empty() && g_stats.delivered == delivered + 1);
    check_part_accounting();
    clear_parts();

    const uint8_t changed[8] = {9, 8, 7, 6, 5, 4, 3, 2};
    fragment_input(rx, 10, 0, true, payload, sizeof(payload));
    CHECK(g_parts.size() == 1);
    fragment_input(rx, 10, 4, true, changed, sizeof(changed));
    CHECK(g_parts.empty());
    check_part_accounting();
    clear_parts();

    for (uint32_t id = 0; id < kMaxReassemblyParts + 16; ++id)
        fragment_input(rx, id, 0, true, payload, sizeof(payload));
    CHECK(g_parts.size() == kMaxReassemblyParts);
    check_part_accounting();
    clear_parts();

    for (uint32_t i = 0; i <= Spans::kMax; ++i)
        fragment_input(rx, 9, i * 16, true, payload, sizeof(payload));
    CHECK(g_parts.empty());
    check_part_accounting();
    clear_parts();
}

// Sequence numbers of a guessed key end with the first good one.
void test_isn_key() {
    const auto isn = [] { return isn_for(ip4(0x0A000002u), 1234, ip4(0x0A000001u), 80); };
    g_seeded = false;
    const uint32_t a = isn(), b = isn();
    CHECK(a != b && !g_isn_keyed);
    g_seeded = true;
    const uint32_t c = isn();
    CHECK(c != b && g_isn_keyed && isn() == c);
}

} // namespace

int main() {
    net::test_isn_key();
    net::test_frame_result();
    net::test_tcp_result();
    net::test_spans();
    net::test_reassembly_accounting();
    return fake::result("network submission and fragment accounting");
}
