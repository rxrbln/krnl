// Host unit tests for NAT (SNAT/MASQUERADE/DNAT + RFC 1624 checksums) and tun/tap/veth virtual interfaces
// Compile & run on host:
//   clang++ -std=c++20 -Wall -Wextra -Werror -O2 -Iinclude -Iuser -Inet tests/nat_tun_test.cc \
//     net/net-srv/addr.cc net/net-srv/conntrack.cc net/net-srv/firewall.cc net/net-srv/nat.cc \
//     net/net-srv/ip.cc net/net-srv/route.cc net/net-srv/port.cc net/net-srv/vdev.cc \
//     net/net-srv/iface.cc net/net-srv/vlan.cc net/net-srv/ndp.cc net/net-srv/capture.cc \
//     -o /tmp/nat_tun_test && /tmp/nat_tun_test
// SPDX-License-Identifier: GPL-2.0-only

#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "net-srv/nat.h"

// --- Host stubs for usr / kernel / unrelated net-srv subsystems ---

namespace usr {
void* malloc(size_t n) { return ::malloc(n ? n : 1); }
void free(void* p) { ::free(p); }
void* calloc(size_t a, size_t b) { return ::calloc(a, b); }
void* realloc(void* p, size_t n) { return ::realloc(p, n); }
} // namespace usr

namespace net {

void release_nic(abi::IoRing&, NicDev*) {}
bool probe_nics(abi::IoRing&, uint32_t, usr::Vec<NicDev*>&, const char*) { return false; }
bool retry_bnx2(abi::IoRing&, uint32_t, usr::Vec<NicDev*>&) { return false; }
void probe_usb_nics(abi::IoRing&, usr::Vec<NicDev*>&) {}

abi::IoRing g_ring{};
uint32_t g_now = 1000;
uint32_t g_pid = 1;

static uint32_t g_rng = 0x12345678u;
void wake_at(uint32_t) {}
uint32_t random32() {
    g_rng ^= g_rng << 13;
    g_rng ^= g_rng >> 17;
    g_rng ^= g_rng << 5;
    return g_rng;
}
bool secure_random(void* p, size_t n) {
    auto* b = static_cast<uint8_t*>(p);
    for (size_t i = 0; i < n; ++i) b[i] = static_cast<uint8_t>(random32());
    return true;
}
bool utc_time(uint64_t* sec, uint32_t* nsec) { *sec = 1700000000ull; *nsec = 0; return true; }
uint64_t ram_bytes() { return 256ull * 1024ull * 1024ull; }

// Stubs for DHCP, DHCPv6, WireGuard, TCP, UDP, query, bond/LACP (not under test here)
void dhcp_start(Iface*) {}
void dhcp_stop(Iface*) {}
void dhcp_free(Iface*) {}
bool dhcp_bound(const Iface*) { return false; }
bool dhcp_waiting(const Iface*) { return false; }
void dhcp_input(Iface*, const uint8_t*, size_t) {}
void dhcp_timers(Iface*) {}
void dhcp_text(Iface*, Text& out) { out.str("off"); }

void dhcp6_configure(Iface*, const Dhcp6Opts&) {}
void dhcp6_start(Iface*) {}
void dhcp6_stop(Iface*, bool) {}
void dhcp6_free(Iface*) {}
void dhcp6_detach(const Iface*) {}
void dhcp6_on_ra(Iface*, bool, bool) {}
bool dhcp6_bound(const Iface*) { return false; }
bool dhcp6_has_dns(const Iface*, const Ip&) { return false; }
void dhcp6_input(Iface*, const Ip&, const uint8_t*, size_t) {}
void dhcp6_timers(Iface*) {}
void dhcp6_text(const Iface*, Text& out) { out.str("off"); }
void dhcp6_summary_text(Text& out) { out.str("dhcp6=off\n"); }
int32_t dhcp6_pd_bind(Iface*, const char*, size_t, bool, uint32_t, bool) { return abi::kErrNotImpl; }
void dhcp6_pd_unbind(Iface*) {}
void dhcp6_pd_text(const Iface*, Text&) {}
void dhcp6_pd_dns(const Iface*, Vec<Ip>&) {}
bool dhcp6_pd_preferred_s(const Iface*, const Ip&, uint32_t*) { return false; }

bool wg_output(Iface*, const uint8_t*, size_t) { return false; }
void wg_free(Iface*) {}
void wg_detach(const Iface*) {}

void tcp_input(const Rx&, const uint8_t*, size_t) {}
void tcp_refuse(const Rx&, const uint8_t*, size_t, bool) {}
bool tcp_known(const Ip&, uint16_t, const Ip&, uint16_t) { return false; }
bool tcp_has_listener(const Ip&, uint16_t) { return false; }
void tcp_icmp(const Ip&, uint16_t, const Ip&, uint16_t, uint32_t, IcmpErr, uint32_t) {}
void tcp_detach(const Iface*) {}

void udp_input(const Rx&, const uint8_t*, size_t) {}
void udp_error(const Ip&, uint16_t, const Ip&, uint16_t) {}
void udp_detach(const Iface*) {}
bool udp_port_in_use(const Ip&, uint16_t) { return false; }

void query_echo(const Rx&, uint16_t, uint16_t) {}

void bond_tx(const Bond*, const uint8_t*, size_t, BondFlow) {}
void lacp_input(Iface*, const uint8_t*, size_t) {}
void lacp_update(Iface*) {}
void lacp_withdraw(Iface*) {}
bool lacp_collecting(const Iface*) { return false; }
int32_t bond_port(Iface*, Iface*, bool) { return abi::kErrNotImpl; }
void bond_select(Iface*) {}

} // namespace net

// --- Test helpers ---

using namespace net;

static int g_failures = 0;

#define CHECK(cond)                                                                                   \
    do {                                                                                              \
        if (!(cond)) {                                                                                \
            std::fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);                      \
            ++g_failures;                                                                             \
        }                                                                                             \
    } while (0)

static Ip must_ip(const char* s) {
    Ip ip;
    CHECK(parse_ip(s, std::strlen(s), &ip));
    return ip;
}

static uint16_t ip4_hdr_csum_full(const uint8_t* pkt) {
    uint8_t tmp[60];
    const size_t hl = (pkt[0] & 15u) * 4u;
    std::memcpy(tmp, pkt, hl);
    tmp[10] = tmp[11] = 0;
    const uint16_t c = csum_end(csum_add(0, tmp, hl));
    uint8_t b[2];
    csum_store(b, c);
    return rd_be16(b);
}

static uint16_t l4_csum_full(const uint8_t* pkt, size_t len, bool is_udp) {
    const bool v4 = (pkt[0] >> 4) == 4;
    const size_t hl = v4 ? (pkt[0] & 15u) * 4u : 40u;
    if (len < hl + 8 || len - hl > 512) return 0xBAD0u;
    const uint8_t proto = v4 ? pkt[9] : pkt[6];
    const Ip src = ip_from(v4 ? pkt + 12 : pkt + 8, v4);
    const Ip dst = ip_from(v4 ? pkt + 16 : pkt + 24, v4);
    const size_t l4_len = len - hl;
    uint8_t copy[512];
    std::memcpy(copy, pkt + hl, l4_len);
    const size_t off = proto == kProtoTcp ? 16u : proto == kProtoUdp ? 6u : 2u;
    copy[off] = copy[off + 1] = 0;
    uint32_t acc = (proto == kProtoIcmp) ? 0u : csum_pseudo(src, dst, proto, l4_len);
    uint16_t c = csum_end(csum_add(acc, copy, l4_len));
    uint8_t b[2];
    csum_store(b, c);
    uint16_t be = rd_be16(b);
    if (is_udp && be == 0) be = 0xFFFFu;
    return be;
}

static size_t build_ip4_tcp(uint8_t* pkt, const Ip& src, const Ip& dst, uint16_t sport, uint16_t dport,
                            uint32_t seq, uint32_t ack, uint8_t flags, const char* payload = "") {
    const size_t plen = std::strlen(payload);
    const size_t total = 20 + 20 + plen;
    std::memset(pkt, 0, total);
    pkt[0] = 0x45;
    wr_be16(pkt + 2, static_cast<uint16_t>(total));
    wr_be16(pkt + 4, 0x1234);
    pkt[8] = 64;
    pkt[9] = kProtoTcp;
    std::memcpy(pkt + 12, src.wire(), 4);
    std::memcpy(pkt + 16, dst.wire(), 4);
    wr_be16(pkt + 10, ip4_hdr_csum_full(pkt));

    uint8_t* t = pkt + 20;
    wr_be16(t, sport);
    wr_be16(t + 2, dport);
    wr_be32(t + 4, seq);
    wr_be32(t + 8, ack);
    t[12] = 0x50;
    t[13] = flags;
    wr_be16(t + 14, 65535);
    std::memcpy(t + 20, payload, plen);
    wr_be16(t + 16, l4_csum_full(pkt, total, false));
    return total;
}

static size_t build_ip4_udp(uint8_t* pkt, const Ip& src, const Ip& dst, uint16_t sport, uint16_t dport,
                            const void* payload, size_t plen, bool zero_csum = false) {
    const size_t total = 20 + 8 + plen;
    std::memset(pkt, 0, total);
    pkt[0] = 0x45;
    wr_be16(pkt + 2, static_cast<uint16_t>(total));
    pkt[8] = 64;
    pkt[9] = kProtoUdp;
    std::memcpy(pkt + 12, src.wire(), 4);
    std::memcpy(pkt + 16, dst.wire(), 4);
    wr_be16(pkt + 10, ip4_hdr_csum_full(pkt));

    uint8_t* u = pkt + 20;
    wr_be16(u, sport);
    wr_be16(u + 2, dport);
    wr_be16(u + 4, static_cast<uint16_t>(8 + plen));
    if (plen) std::memcpy(u + 8, payload, plen);
    wr_be16(u + 6, zero_csum ? uint16_t{0} : l4_csum_full(pkt, total, true));
    return total;
}

static size_t build_ip4_icmp_echo(uint8_t* pkt, const Ip& src, const Ip& dst, uint8_t type, uint16_t id, uint16_t seq) {
    const size_t total = 20 + 8 + 16;
    std::memset(pkt, 0, total);
    pkt[0] = 0x45;
    wr_be16(pkt + 2, static_cast<uint16_t>(total));
    pkt[8] = 64;
    pkt[9] = kProtoIcmp;
    std::memcpy(pkt + 12, src.wire(), 4);
    std::memcpy(pkt + 16, dst.wire(), 4);
    wr_be16(pkt + 10, ip4_hdr_csum_full(pkt));

    uint8_t* m = pkt + 20;
    m[0] = type;
    m[1] = 0;
    wr_be16(m + 4, id);
    wr_be16(m + 6, seq);
    for (size_t i = 0; i < 16; ++i) m[8 + i] = static_cast<uint8_t>(0xA0 + i);
    wr_be16(m + 2, l4_csum_full(pkt, total, false));
    return total;
}

static size_t build_ip6_udp(uint8_t* pkt, const Ip& src, const Ip& dst, uint16_t sport, uint16_t dport, const char* payload) {
    const size_t plen = std::strlen(payload);
    const size_t total = 40 + 8 + plen;
    std::memset(pkt, 0, total);
    wr_be32(pkt, 6u << 28);
    wr_be16(pkt + 4, static_cast<uint16_t>(8 + plen));
    pkt[6] = kProtoUdp;
    pkt[7] = 64;
    std::memcpy(pkt + 8, src.wire(), 16);
    std::memcpy(pkt + 24, dst.wire(), 16);

    uint8_t* u = pkt + 40;
    wr_be16(u, sport);
    wr_be16(u + 2, dport);
    wr_be16(u + 4, static_cast<uint16_t>(8 + plen));
    std::memcpy(u + 8, payload, plen);
    wr_be16(u + 6, l4_csum_full(pkt, total, true));
    return total;
}

static size_t build_ip6_icmp_echo(uint8_t* pkt, const Ip& src, const Ip& dst, uint8_t type, uint16_t id, uint16_t seq) {
    const size_t total = 40 + 8 + 8;
    std::memset(pkt, 0, total);
    wr_be32(pkt, 6u << 28);
    wr_be16(pkt + 4, 16);
    pkt[6] = kProtoIcmp6;
    pkt[7] = 64;
    std::memcpy(pkt + 8, src.wire(), 16);
    std::memcpy(pkt + 24, dst.wire(), 16);

    uint8_t* m = pkt + 40;
    m[0] = type;
    wr_be16(m + 4, id);
    wr_be16(m + 6, seq);
    for (size_t i = 0; i < 8; ++i) m[8 + i] = static_cast<uint8_t>(i + 1);
    wr_be16(m + 2, l4_csum_full(pkt, total, false));
    return total;
}

static bool text_contains(const Text& t, const char* needle) {
    const size_t nl = std::strlen(needle);
    if (nl > t.v.size()) return false;
    for (size_t i = 0; i + nl <= t.v.size(); ++i)
        if (std::memcmp(t.v.data() + i, needle, nl) == 0) return true;
    return false;
}

// --- Test 1: RFC 1624 incremental checksums ---

static void test_rfc1624_checksums() {
    uint8_t pkt[256];

    // IPv4 TCP src + dst + sport + dport
    size_t len = build_ip4_tcp(pkt, must_ip("10.0.0.2"), must_ip("1.1.1.1"), 12345, 80, 1000, 0, 2, "hello world");
    CHECK(nat_rewrite_packet(pkt, len, len, true, must_ip("203.0.113.99"), true, 40001));
    CHECK(rd_be16(pkt + 10) == ip4_hdr_csum_full(pkt));
    CHECK(rd_be16(pkt + 20 + 16) == l4_csum_full(pkt, len, false));
    CHECK(nat_rewrite_packet(pkt, len, len, false, must_ip("192.168.50.10"), true, 8080));
    CHECK(rd_be16(pkt + 10) == ip4_hdr_csum_full(pkt));
    CHECK(rd_be16(pkt + 20 + 16) == l4_csum_full(pkt, len, false));

    // IPv4 UDP normal + zero-csum preservation + 0 -> 0xFFFF wrap
    len = build_ip4_udp(pkt, must_ip("10.0.0.2"), must_ip("8.8.8.8"), 5000, 53, "dns", 3, false);
    CHECK(nat_rewrite_packet(pkt, len, len, true, must_ip("198.51.100.5"), true, 60000));
    CHECK(rd_be16(pkt + 10) == ip4_hdr_csum_full(pkt));
    CHECK(rd_be16(pkt + 20 + 6) == l4_csum_full(pkt, len, true));

    // Zero UDP checksum in IPv4 must remain zero
    len = build_ip4_udp(pkt, must_ip("10.0.0.2"), must_ip("8.8.8.8"), 5000, 53, "dns", 3, true);
    CHECK(rd_be16(pkt + 20 + 6) == 0);
    CHECK(nat_rewrite_packet(pkt, len, len, true, must_ip("198.51.100.5"), true, 60000));
    CHECK(rd_be16(pkt + 10) == ip4_hdr_csum_full(pkt));
    CHECK(rd_be16(pkt + 20 + 6) == 0);

    // Craft a UDP packet whose updated checksum lands on 0 -> must become 0xFFFF
    uint8_t payload2[2] = {0, 0};
    len = build_ip4_udp(pkt, must_ip("10.0.0.2"), must_ip("8.8.8.8"), 1000, 53, payload2, 2, false);
    const uint16_t cur_csum = rd_be16(pkt + 20 + 6);
    // Changing sport from 1000 to (1000 + cur_csum) in 1's complement makes new checksum 0 -> 0xFFFF.
    uint32_t target_sport = 1000u + cur_csum;
    target_sport = (target_sport & 0xFFFFu) + (target_sport >> 16);
    if (target_sport == 0) target_sport = 0xFFFFu;
    CHECK(nat_rewrite_packet(pkt, len, len, true, must_ip("10.0.0.2"), true, static_cast<uint16_t>(target_sport)));
    CHECK(rd_be16(pkt + 20 + 6) == 0xFFFFu);
    CHECK(rd_be16(pkt + 20 + 6) == l4_csum_full(pkt, len, true));

    // IPv4 ICMP Echo: IP change doesn't alter ICMP csum, ID change does
    len = build_ip4_icmp_echo(pkt, must_ip("10.0.0.2"), must_ip("1.1.1.1"), 8, 0x1111, 1);
    const uint16_t orig_icmp_csum = rd_be16(pkt + 20 + 2);
    CHECK(nat_rewrite_packet(pkt, len, len, true, must_ip("203.0.113.1"), false, 0));
    CHECK(rd_be16(pkt + 10) == ip4_hdr_csum_full(pkt));
    CHECK(rd_be16(pkt + 20 + 2) == orig_icmp_csum);
    CHECK(nat_rewrite_packet(pkt, len, len, true, must_ip("203.0.113.1"), true, 0x2222));
    CHECK(rd_be16(pkt + 20 + 4) == 0x2222);
    CHECK(rd_be16(pkt + 20 + 2) == l4_csum_full(pkt, len, false));

    // IPv6 UDP and ICMPv6 Echo
    len = build_ip6_udp(pkt, must_ip("fd00:1::2"), must_ip("2001:db8:2::9"), 3333, 443, "quic-test");
    CHECK(nat_rewrite_packet(pkt, len, len, true, must_ip("2001:db8::1"), true, 55555));
    CHECK(rd_be16(pkt + 40 + 6) == l4_csum_full(pkt, len, true));

    len = build_ip6_icmp_echo(pkt, must_ip("fd00:1::2"), must_ip("2001:db8:2::9"), 128, 0x3456, 7);
    CHECK(nat_rewrite_packet(pkt, len, len, true, must_ip("2001:db8::1"), true, 0x789A));
    CHECK(rd_be16(pkt + 40 + 2) == l4_csum_full(pkt, len, false));
}

// --- Test 2: NAT rule parser & /net/nat management ---

static void test_nat_rules() {
    nat_flush();
    Text why;
    const char* rules =
        "# Sample NAT rules\n"
        "masquerade oif eth0 from 10.0.0.0/24\n"
        "add snat oif eth0 from 192.168.1.0/24 to 203.0.113.10:10000-20000\n"
        "dnat iif eth0 proto tcp dport 8080 to 10.0.0.5:80\n";
    CHECK(nat_write(rules, std::strlen(rules), why) == abi::kErrOk);
    CHECK(g_nat);

    Text out;
    nat_text(out);
    CHECK(text_contains(out, "1 masquerade oif eth0 from 10.0.0.0/24 # 0 packets 0 bytes"));
    CHECK(text_contains(out, "2 snat oif eth0 from 192.168.1.0/24 to 203.0.113.10:10000-20000"));
    CHECK(text_contains(out, "3 dnat iif eth0 proto tcp dport 8080 to 10.0.0.5:80"));
    CHECK(text_contains(out, "# 3 nat rules, 0 active translations"));

    // Invalid rules must fail cleanly without altering existing table
    why.v.clear();
    const char* bad1 = "dnat oif eth0 proto tcp dport 80 to 10.0.0.5:80\n";
    CHECK(nat_write(bad1, std::strlen(bad1), why) == abi::kErrInval);
    why.v.clear();
    const char* bad2 = "masquerade oif eth0 to 203.0.113.1\n";
    CHECK(nat_write(bad2, std::strlen(bad2), why) == abi::kErrInval);
    why.v.clear();
    const char* bad3 = "snat oif eth0 from 10.0.0.0/24 to 2001:db8::1\n";
    CHECK(nat_write(bad3, std::strlen(bad3), why) == abi::kErrInval);

    // Delete by ID and by spec
    why.v.clear();
    CHECK(nat_write("del 2", 5, why) == abi::kErrOk);
    CHECK(nat_write("del masquerade oif eth0 from 10.0.0.0/24", 40, why) == abi::kErrOk);
    out.v.clear();
    nat_text(out);
    CHECK(!text_contains(out, "masquerade"));
    CHECK(!text_contains(out, "203.0.113.10"));
    CHECK(text_contains(out, "3 dnat"));

    // Flush
    CHECK(nat_write("flush", 5, why) == abi::kErrOk);
    CHECK(!g_nat);
    out.v.clear();
    nat_text(out);
    CHECK(text_contains(out, "# 0 nat rules, 0 active translations"));
}

// --- Test 3: tun device L3 RX/TX, poll readiness, ICMPv4/ICMPv6 echo ---

static void test_tun_device() {
    CHECK(tun_add("tun0", 4) == abi::kErrOk);
    CHECK(tun_add("tun0", 4) == abi::kErrExists);
    CHECK(tun_add("ctl", 3) == abi::kErrInval);
    Iface* tun0 = iface_named("tun0", 4);
    CHECK(tun0 != nullptr && tun0->kind == IfKind::kTun && !tun0->ether() && tun0->online());
    CHECK(iface_add_addr(tun0, must_ip("10.10.0.1"), kV4Bits + 24, Origin::kStatic, kForever));
    CHECK(iface_add_addr(tun0, must_ip("fd10::1"), 64, Origin::kStatic, kForever));

    Vdev* d = nullptr;
    CHECK(vdev_open(tun0, &d) == abi::kErrOk);
    Vdev* dup = nullptr;
    CHECK(vdev_open(tun0, &dup) == abi::kErrBusy);
    CHECK((vdev_events(d) & (abi::kPollIn | abi::kPollOut | abi::kPollHup)) == abi::kPollOut);

    // Reject invalid writes
    uint8_t bad[10]{};
    CHECK(vdev_write(d, bad, sizeof(bad)) == abi::kErrInval);

    // IPv4 ICMP Echo Request -> stack replies on tun0
    uint8_t pkt[256], reply[256];
    size_t len = build_ip4_icmp_echo(pkt, must_ip("10.10.0.2"), must_ip("10.10.0.1"), 8, 0x4242, 3);
    CHECK(vdev_write(d, pkt, len) == static_cast<int32_t>(len));
    CHECK((vdev_events(d) & abi::kPollIn) != 0);
    int32_t rlen = vdev_read(d, reply, sizeof(reply));
    CHECK(rlen == static_cast<int32_t>(len));
    CHECK(ip_from(reply + 12, true) == must_ip("10.10.0.1"));
    CHECK(ip_from(reply + 16, true) == must_ip("10.10.0.2"));
    CHECK(reply[20] == 0); // Echo Reply
    CHECK(rd_be16(reply + 24) == 0x4242 && rd_be16(reply + 26) == 3);
    CHECK(rd_be16(reply + 10) == ip4_hdr_csum_full(reply));
    CHECK(rd_be16(reply + 22) == l4_csum_full(reply, static_cast<size_t>(rlen), false));
    CHECK((vdev_events(d) & abi::kPollIn) == 0);

    // IPv6 ICMPv6 Echo Request -> stack replies on tun0
    len = build_ip6_icmp_echo(pkt, must_ip("fd10::2"), must_ip("fd10::1"), 128, 0xBEEF, 9);
    CHECK(vdev_write(d, pkt, len) == static_cast<int32_t>(len));
    CHECK((vdev_events(d) & abi::kPollIn) != 0);
    rlen = vdev_read(d, reply, sizeof(reply));
    CHECK(rlen == static_cast<int32_t>(len));
    CHECK(ip_from(reply + 8, false) == must_ip("fd10::1"));
    CHECK(ip_from(reply + 24, false) == must_ip("fd10::2"));
    CHECK(reply[40] == 129); // ICMPv6 Echo Reply
    CHECK(rd_be16(reply + 44) == 0xBEEF && rd_be16(reply + 46) == 9);
    CHECK(rd_be16(reply + 42) == l4_csum_full(reply, static_cast<size_t>(rlen), false));

    // Detach while open -> kPollHup + kErrReset on write
    CHECK(iface_remove(tun0));
    CHECK((vdev_events(d) & abi::kPollHup) != 0);
    CHECK(vdev_write(d, pkt, len) == abi::kErrReset);
    vdev_close(d);
}

// --- Test 4: End-to-end SNAT, MASQUERADE, DNAT, Hairpin, ICMP Error, IPv6 NAT + Firewall ---

static void test_nat_forwarding() {
    nat_flush();
    g_forward = true;

    CHECK(tun_add("lan0", 4) == abi::kErrOk);
    CHECK(tun_add("wan0", 4) == abi::kErrOk);
    Iface* lan = iface_named("lan0", 4);
    Iface* wan = iface_named("wan0", 4);
    CHECK(lan && wan);
    CHECK(iface_add_addr(lan, must_ip("10.0.0.1"), kV4Bits + 24, Origin::kStatic, kForever));
    CHECK(iface_add_addr(wan, must_ip("203.0.113.1"), kV4Bits + 24, Origin::kStatic, kForever));
    CHECK(iface_add_addr(lan, must_ip("fd00:1::1"), 64, Origin::kStatic, kForever));
    CHECK(iface_add_addr(wan, must_ip("2001:db8::1"), 64, Origin::kStatic, kForever));
    CHECK(route_add(ip4(0), kV4Bits, Ip{}, wan, 100, Origin::kStatic, kForever));
    CHECK(route_add(Ip{}, 0, Ip{}, wan, 100, Origin::kStatic, kForever));

    Vdev *dlan = nullptr, *dwan = nullptr;
    CHECK(vdev_open(lan, &dlan) == abi::kErrOk);
    CHECK(vdev_open(wan, &dwan) == abi::kErrOk);

    Text why;
    uint8_t pkt[256], out[256];

    // 4A. MASQUERADE TCP + ICMP Error reverse NAT
    CHECK(nat_write("masquerade oif wan0 from 10.0.0.0/24\n", 37, why) == abi::kErrOk);

    size_t len = build_ip4_tcp(pkt, must_ip("10.0.0.2"), must_ip("1.1.1.1"), 41234, 80, 100, 0, 2);
    CHECK(vdev_write(dlan, pkt, len) == static_cast<int32_t>(len));
    int32_t n = vdev_read(dwan, out, sizeof(out));
    CHECK(n == static_cast<int32_t>(len));
    CHECK(ip_from(out + 12, true) == must_ip("203.0.113.1"));
    CHECK(ip_from(out + 16, true) == must_ip("1.1.1.1"));
    const uint16_t mapped_sport = rd_be16(out + 20);
    CHECK(rd_be16(out + 22) == 80);
    CHECK(rd_be16(out + 10) == ip4_hdr_csum_full(out));
    CHECK(rd_be16(out + 20 + 16) == l4_csum_full(out, static_cast<size_t>(n), false));

    // Reply SYN-ACK from 1.1.1.1:80 -> 203.0.113.1:mapped_sport
    uint8_t rep[256];
    size_t rlen = build_ip4_tcp(rep, must_ip("1.1.1.1"), must_ip("203.0.113.1"), 80, mapped_sport, 500, 101, 0x12);
    CHECK(vdev_write(dwan, rep, rlen) == static_cast<int32_t>(rlen));
    n = vdev_read(dlan, out, sizeof(out));
    CHECK(n == static_cast<int32_t>(rlen));
    CHECK(ip_from(out + 12, true) == must_ip("1.1.1.1"));
    CHECK(ip_from(out + 16, true) == must_ip("10.0.0.2"));
    CHECK(rd_be16(out + 20) == 80 && rd_be16(out + 22) == 41234);
    CHECK(rd_be16(out + 10) == ip4_hdr_csum_full(out));
    CHECK(rd_be16(out + 20 + 16) == l4_csum_full(out, static_cast<size_t>(n), false));

    // Check /net/connections lists the SNAT translation
    Text conns;
    fw_connections(conns);
    CHECK(text_contains(conns, "snat 203.0.113.1:"));

    // ICMP Time Exceeded from router 9.9.9.9 -> 203.0.113.1 quoting our masqueraded SYN
    uint8_t quoted_syn[64];
    size_t qlen = build_ip4_tcp(quoted_syn, must_ip("203.0.113.1"), must_ip("1.1.1.1"), mapped_sport, 80, 100, 0, 2);
    uint8_t icmp_err[128]{};
    const size_t elen = 20 + 8 + 28;
    icmp_err[0] = 0x45;
    wr_be16(icmp_err + 2, static_cast<uint16_t>(elen));
    icmp_err[8] = 64;
    icmp_err[9] = kProtoIcmp;
    std::memcpy(icmp_err + 12, must_ip("9.9.9.9").wire(), 4);
    std::memcpy(icmp_err + 16, must_ip("203.0.113.1").wire(), 4);
    wr_be16(icmp_err + 10, ip4_hdr_csum_full(icmp_err));
    icmp_err[20] = 11; // Time Exceeded
    icmp_err[21] = 0;
    std::memcpy(icmp_err + 28, quoted_syn, qlen < 28 ? qlen : 28);
    wr_be16(icmp_err + 22, l4_csum_full(icmp_err, elen, false));

    CHECK(vdev_write(dwan, icmp_err, elen) == static_cast<int32_t>(elen));
    n = vdev_read(dlan, out, sizeof(out));
    CHECK(n == static_cast<int32_t>(elen));
    CHECK(ip_from(out + 16, true) == must_ip("10.0.0.2"));
    CHECK(ip_from(out + 28 + 12, true) == must_ip("10.0.0.2"));
    CHECK(rd_be16(out + 28 + 20) == 41234);
    CHECK(rd_be16(out + 10) == ip4_hdr_csum_full(out));
    CHECK(rd_be16(out + 22) == l4_csum_full(out, static_cast<size_t>(n), false));
    CHECK(rd_be16(out + 28 + 10) == ip4_hdr_csum_full(out + 28));

    // 4B. SNAT with explicit IP + 2-port range + collision avoidance
    const char* snat_rule = "flush\nsnat oif wan0 proto udp from 10.0.0.0/24 to 198.51.100.77:20000-20001\n";
    CHECK(nat_write(snat_rule, std::strlen(snat_rule), why) == abi::kErrOk);

    uint8_t u1[128], u2[128];
    size_t ulen1 = build_ip4_udp(u1, must_ip("10.0.0.2"), must_ip("8.8.8.8"), 5555, 53, "q1", 2);
    size_t ulen2 = build_ip4_udp(u2, must_ip("10.0.0.3"), must_ip("8.8.8.8"), 5555, 53, "q2", 2);
    CHECK(vdev_write(dlan, u1, ulen1) == static_cast<int32_t>(ulen1));
    CHECK(vdev_write(dlan, u2, ulen2) == static_cast<int32_t>(ulen2));

    uint8_t o1[128], o2[128];
    int32_t n1 = vdev_read(dwan, o1, sizeof(o1));
    int32_t n2 = vdev_read(dwan, o2, sizeof(o2));
    CHECK(n1 == static_cast<int32_t>(ulen1) && n2 == static_cast<int32_t>(ulen2));
    CHECK(ip_from(o1 + 12, true) == must_ip("198.51.100.77"));
    CHECK(ip_from(o2 + 12, true) == must_ip("198.51.100.77"));
    const uint16_t p1 = rd_be16(o1 + 20), p2 = rd_be16(o2 + 20);
    CHECK(p1 >= 20000 && p1 <= 20001);
    CHECK(p2 >= 20000 && p2 <= 20001);
    CHECK(p1 != p2); // collision avoided!
    CHECK(rd_be16(o1 + 26) == l4_csum_full(o1, static_cast<size_t>(n1), true));
    CHECK(rd_be16(o2 + 26) == l4_csum_full(o2, static_cast<size_t>(n2), true));

    // Replies return to respective LAN hosts
    size_t r1l = build_ip4_udp(rep, must_ip("8.8.8.8"), must_ip("198.51.100.77"), 53, p1, "a1", 2);
    CHECK(vdev_write(dwan, rep, r1l) == static_cast<int32_t>(r1l));
    n = vdev_read(dlan, out, sizeof(out));
    CHECK(n == static_cast<int32_t>(r1l));
    CHECK(ip_from(out + 16, true) == must_ip("10.0.0.2") && rd_be16(out + 22) == 5555);
    CHECK(rd_be16(out + 26) == l4_csum_full(out, static_cast<size_t>(n), true));

    size_t r2l = build_ip4_udp(rep, must_ip("8.8.8.8"), must_ip("198.51.100.77"), 53, p2, "a2", 2);
    CHECK(vdev_write(dwan, rep, r2l) == static_cast<int32_t>(r2l));
    n = vdev_read(dlan, out, sizeof(out));
    CHECK(n == static_cast<int32_t>(r2l));
    CHECK(ip_from(out + 16, true) == must_ip("10.0.0.3") && rd_be16(out + 22) == 5555);
    CHECK(rd_be16(out + 26) == l4_csum_full(out, static_cast<size_t>(n), true));

    // 4C. DNAT / Port Forwarding + Stateful Firewall integration
    const char* fw_rules =
        "policy forward drop\n"
        "forward accept state established,related\n"
        "forward accept iif wan0 oif lan0 proto tcp dport 80 state new\n";
    why.v.clear();
    CHECK(fw_load(fw_rules, std::strlen(fw_rules), why) == abi::kErrOk);
    const char* dnat_rules =
        "flush\n"
        "dnat iif wan0 proto tcp dport 8080 to 10.0.0.50:80\n"
        "dnat iif wan0 proto tcp dport 2222 to 10.0.0.50:22\n";
    CHECK(nat_write(dnat_rules, std::strlen(dnat_rules), why) == abi::kErrOk);

    // Allowed port 8080 -> 10.0.0.50:80
    len = build_ip4_tcp(pkt, must_ip("198.51.100.9"), must_ip("203.0.113.1"), 60000, 8080, 777, 0, 2);
    CHECK(vdev_write(dwan, pkt, len) == static_cast<int32_t>(len));
    n = vdev_read(dlan, out, sizeof(out));
    CHECK(n == static_cast<int32_t>(len));
    CHECK(ip_from(out + 12, true) == must_ip("198.51.100.9"));
    CHECK(ip_from(out + 16, true) == must_ip("10.0.0.50"));
    CHECK(rd_be16(out + 20) == 60000 && rd_be16(out + 22) == 80);
    CHECK(rd_be16(out + 10) == ip4_hdr_csum_full(out));
    CHECK(rd_be16(out + 20 + 16) == l4_csum_full(out, static_cast<size_t>(n), false));

    // Reply from LAN server 10.0.0.50:80 -> 198.51.100.9:60000 gets un-DNAT'd to 203.0.113.1:8080
    rlen = build_ip4_tcp(rep, must_ip("10.0.0.50"), must_ip("198.51.100.9"), 80, 60000, 999, 778, 0x12);
    CHECK(vdev_write(dlan, rep, rlen) == static_cast<int32_t>(rlen));
    n = vdev_read(dwan, out, sizeof(out));
    CHECK(n == static_cast<int32_t>(rlen));
    CHECK(ip_from(out + 12, true) == must_ip("203.0.113.1"));
    CHECK(ip_from(out + 16, true) == must_ip("198.51.100.9"));
    CHECK(rd_be16(out + 20) == 8080 && rd_be16(out + 22) == 60000);
    CHECK(rd_be16(out + 10) == ip4_hdr_csum_full(out));
    CHECK(rd_be16(out + 20 + 16) == l4_csum_full(out, static_cast<size_t>(n), false));

    // Blocked port 2222 -> 10.0.0.50:22 must be dropped by firewall without leaking NAT state
    len = build_ip4_tcp(pkt, must_ip("198.51.100.9"), must_ip("203.0.113.1"), 60001, 2222, 1, 0, 2);
    CHECK(vdev_write(dwan, pkt, len) == static_cast<int32_t>(len));
    CHECK((vdev_events(dlan) & abi::kPollIn) == 0);
    Text nat_st;
    nat_text(nat_st);
    CHECK(text_contains(nat_st, "1 active translations")); // only the accepted port 8080 flow!

    // Disable firewall for remaining NAT tests
    CHECK(fw_load("policy forward accept\n", 22, why) == abi::kErrOk);

    // 4D. Combined DNAT + SNAT (hairpin / double NAT)
    const char* both_rules =
        "flush\n"
        "dnat iif wan0 proto udp dport 5353 to 10.0.0.50:53\n"
        "snat oif lan0 proto udp to 10.0.0.1:40000-40010\n";
    CHECK(nat_write(both_rules, std::strlen(both_rules), why) == abi::kErrOk);

    len = build_ip4_udp(pkt, must_ip("198.51.100.9"), must_ip("203.0.113.1"), 51000, 5353, "hi", 2);
    CHECK(vdev_write(dwan, pkt, len) == static_cast<int32_t>(len));
    n = vdev_read(dlan, out, sizeof(out));
    CHECK(n == static_cast<int32_t>(len));
    CHECK(ip_from(out + 12, true) == must_ip("10.0.0.1"));
    CHECK(ip_from(out + 16, true) == must_ip("10.0.0.50"));
    const uint16_t hp_sport = rd_be16(out + 20);
    CHECK(hp_sport >= 40000 && hp_sport <= 40010);
    CHECK(rd_be16(out + 22) == 53);
    CHECK(rd_be16(out + 10) == ip4_hdr_csum_full(out));
    CHECK(rd_be16(out + 26) == l4_csum_full(out, static_cast<size_t>(n), true));

    // Reply from 10.0.0.50:53 -> 10.0.0.1:hp_sport gets BOTH un-SNAT'd dst AND un-DNAT'd src
    rlen = build_ip4_udp(rep, must_ip("10.0.0.50"), must_ip("10.0.0.1"), 53, hp_sport, "ok", 2);
    CHECK(vdev_write(dlan, rep, rlen) == static_cast<int32_t>(rlen));
    n = vdev_read(dwan, out, sizeof(out));
    CHECK(n == static_cast<int32_t>(rlen));
    CHECK(ip_from(out + 12, true) == must_ip("203.0.113.1"));
    CHECK(ip_from(out + 16, true) == must_ip("198.51.100.9"));
    CHECK(rd_be16(out + 20) == 5353 && rd_be16(out + 22) == 51000);
    CHECK(rd_be16(out + 10) == ip4_hdr_csum_full(out));
    CHECK(rd_be16(out + 26) == l4_csum_full(out, static_cast<size_t>(n), true));

    // 4E. ICMPv4 Echo MASQUERADE with identical Echo IDs from two LAN hosts (ID collision avoidance!)
    const char* icmp_masq = "flush\nmasquerade oif wan0 from 10.0.0.0/24\n";
    CHECK(nat_write(icmp_masq, std::strlen(icmp_masq), why) == abi::kErrOk);
    uint8_t e1[128], e2[128];
    const size_t el1 = build_ip4_icmp_echo(e1, must_ip("10.0.0.2"), must_ip("1.1.1.1"), 8, 0x1234, 1);
    const size_t el2 = build_ip4_icmp_echo(e2, must_ip("10.0.0.3"), must_ip("1.1.1.1"), 8, 0x1234, 2);
    CHECK(vdev_write(dlan, e1, el1) == static_cast<int32_t>(el1));
    CHECK(vdev_write(dlan, e2, el2) == static_cast<int32_t>(el2));
    n1 = vdev_read(dwan, o1, sizeof(o1));
    n2 = vdev_read(dwan, o2, sizeof(o2));
    CHECK(n1 == static_cast<int32_t>(el1) && n2 == static_cast<int32_t>(el2));
    const uint16_t id1 = rd_be16(o1 + 24), id2 = rd_be16(o2 + 24);
    CHECK(id1 != id2); // Echo ID collision avoided!
    CHECK(rd_be16(o1 + 22) == l4_csum_full(o1, static_cast<size_t>(n1), false));
    CHECK(rd_be16(o2 + 22) == l4_csum_full(o2, static_cast<size_t>(n2), false));

    rlen = build_ip4_icmp_echo(rep, must_ip("1.1.1.1"), must_ip("203.0.113.1"), 0, id1, 1);
    CHECK(vdev_write(dwan, rep, rlen) == static_cast<int32_t>(rlen));
    n = vdev_read(dlan, out, sizeof(out));
    CHECK(n == static_cast<int32_t>(rlen));
    CHECK(ip_from(out + 16, true) == must_ip("10.0.0.2") && rd_be16(out + 24) == 0x1234);
    CHECK(rd_be16(out + 22) == l4_csum_full(out, static_cast<size_t>(n), false));

    rlen = build_ip4_icmp_echo(rep, must_ip("1.1.1.1"), must_ip("203.0.113.1"), 0, id2, 2);
    CHECK(vdev_write(dwan, rep, rlen) == static_cast<int32_t>(rlen));
    n = vdev_read(dlan, out, sizeof(out));
    CHECK(n == static_cast<int32_t>(rlen));
    CHECK(ip_from(out + 16, true) == must_ip("10.0.0.3") && rd_be16(out + 24) == 0x1234);
    CHECK(rd_be16(out + 22) == l4_csum_full(out, static_cast<size_t>(n), false));

    // Reloading a stateless firewall must preserve active NAT translations
    CHECK(fw_load("policy in accept\n", 17, why) == abi::kErrOk);
    nat_st.v.clear();
    nat_text(nat_st);
    CHECK(text_contains(nat_st, "2 active translations"));

    // Conntrack timeout expiry cleans up NAT translations automatically
    g_now += 120000; // > 60s ICMP kClosing timeout
    fw_timers();
    nat_st.v.clear();
    nat_text(nat_st);
    CHECK(text_contains(nat_st, "0 active translations"));

    // 4F. Local DNAT redirect (external -> 203.0.113.1:8080 redirected to local 203.0.113.1:80, ICMP echo reply test)
    const char* local_dnat = "flush\ndnat iif wan0 dst 203.0.113.99 to 203.0.113.1\n";
    CHECK(nat_write(local_dnat, std::strlen(local_dnat), why) == abi::kErrOk);
    len = build_ip4_icmp_echo(pkt, must_ip("198.51.100.5"), must_ip("203.0.113.99"), 8, 0xCAFE, 1);
    CHECK(vdev_write(dwan, pkt, len) == static_cast<int32_t>(len));
    // Local stack answers ICMP echo from 203.0.113.1 -> post-routing un-DNATs src back to 203.0.113.99!
    n = vdev_read(dwan, out, sizeof(out));
    CHECK(n == static_cast<int32_t>(len));
    CHECK(ip_from(out + 12, true) == must_ip("203.0.113.99"));
    CHECK(ip_from(out + 16, true) == must_ip("198.51.100.5"));
    CHECK(out[20] == 0 && rd_be16(out + 24) == 0xCAFE);
    CHECK(rd_be16(out + 10) == ip4_hdr_csum_full(out));
    CHECK(rd_be16(out + 22) == l4_csum_full(out, static_cast<size_t>(n), false));

    // 4G. DNAT ICMP Port Unreachable error un-DNAT on egress
    const char* dnat_udp = "flush\ndnat iif wan0 proto udp dport 9090 to 10.0.0.50:90\n";
    CHECK(nat_write(dnat_udp, std::strlen(dnat_udp), why) == abi::kErrOk);
    len = build_ip4_udp(pkt, must_ip("198.51.100.9"), must_ip("203.0.113.1"), 44444, 9090, "ping", 4);
    CHECK(vdev_write(dwan, pkt, len) == static_cast<int32_t>(len));
    n = vdev_read(dlan, out, sizeof(out));
    CHECK(n == static_cast<int32_t>(len));
    CHECK(ip_from(out + 16, true) == must_ip("10.0.0.50") && rd_be16(out + 22) == 90);

    // Internal server 10.0.0.50 sends ICMP Port Unreachable quoting the DNAT'd UDP packet
    uint8_t dnat_err[128]{};
    const size_t delen = 20 + 8 + 28;
    dnat_err[0] = 0x45;
    wr_be16(dnat_err + 2, static_cast<uint16_t>(delen));
    dnat_err[8] = 64;
    dnat_err[9] = kProtoIcmp;
    std::memcpy(dnat_err + 12, must_ip("10.0.0.50").wire(), 4);
    std::memcpy(dnat_err + 16, must_ip("198.51.100.9").wire(), 4);
    wr_be16(dnat_err + 10, ip4_hdr_csum_full(dnat_err));
    dnat_err[20] = 3; // Dest Unreachable
    dnat_err[21] = 3; // Port Unreachable
    std::memcpy(dnat_err + 28, out, 28);
    wr_be16(dnat_err + 22, l4_csum_full(dnat_err, delen, false));

    CHECK(vdev_write(dlan, dnat_err, delen) == static_cast<int32_t>(delen));
    n = vdev_read(dwan, out, sizeof(out));
    CHECK(n == static_cast<int32_t>(delen));
    CHECK(ip_from(out + 12, true) == must_ip("203.0.113.1"));
    CHECK(ip_from(out + 28 + 16, true) == must_ip("203.0.113.1"));
    CHECK(rd_be16(out + 28 + 22) == 9090);
    CHECK(rd_be16(out + 10) == ip4_hdr_csum_full(out));
    CHECK(rd_be16(out + 22) == l4_csum_full(out, static_cast<size_t>(n), false));
    CHECK(rd_be16(out + 28 + 10) == ip4_hdr_csum_full(out + 28));

    // 4H. IPv6 MASQUERADE + reverse translation
    const char* v6_rule = "flush\nmasquerade oif wan0 from fd00:1::/64\n";
    CHECK(nat_write(v6_rule, std::strlen(v6_rule), why) == abi::kErrOk);
    len = build_ip6_udp(pkt, must_ip("fd00:1::2"), must_ip("2001:db8:2::9"), 1234, 443, "v6nat");
    CHECK(vdev_write(dlan, pkt, len) == static_cast<int32_t>(len));
    n = vdev_read(dwan, out, sizeof(out));
    CHECK(n == static_cast<int32_t>(len));
    CHECK(ip_from(out + 8, false) == must_ip("2001:db8::1"));
    CHECK(ip_from(out + 24, false) == must_ip("2001:db8:2::9"));
    const uint16_t v6_sport = rd_be16(out + 40);
    CHECK(rd_be16(out + 46) == l4_csum_full(out, static_cast<size_t>(n), true));

    rlen = build_ip6_udp(rep, must_ip("2001:db8:2::9"), must_ip("2001:db8::1"), 443, v6_sport, "v6rep");
    CHECK(vdev_write(dwan, rep, rlen) == static_cast<int32_t>(rlen));
    n = vdev_read(dlan, out, sizeof(out));
    CHECK(n == static_cast<int32_t>(rlen));
    CHECK(ip_from(out + 8, false) == must_ip("2001:db8:2::9"));
    CHECK(ip_from(out + 24, false) == must_ip("fd00:1::2"));
    CHECK(rd_be16(out + 40) == 443 && rd_be16(out + 42) == 1234);
    CHECK(rd_be16(out + 46) == l4_csum_full(out, static_cast<size_t>(n), true));

    nat_flush();
    vdev_close(dlan);
    vdev_close(dwan);
    CHECK(iface_remove(lan));
    CHECK(iface_remove(wan));
}

// --- Test 5: tap + veth + bridge L2 Ethernet forwarding ---

static void test_tap_veth_bridge() {
    CHECK(bridge_add("br0", 3) == abi::kErrOk);
    CHECK(tap_add("tap0", 4) == abi::kErrOk);
    CHECK(veth_add("veth0", 5, "veth1", 5) == abi::kErrOk);
    CHECK(veth_add("veth2", 5, "veth2", 5) == abi::kErrInval);

    Iface* br0 = iface_named("br0", 3);
    Iface* tap0 = iface_named("tap0", 4);
    Iface* veth0 = iface_named("veth0", 5);
    Iface* veth1 = iface_named("veth1", 5);
    CHECK(br0 && tap0 && veth0 && veth1);
    CHECK(tap0->ether() && veth0->ether() && veth1->ether());
    CHECK((tap0->mac[0] & 3u) == 2u);
    CHECK((veth0->mac[0] & 3u) == 2u && (veth1->mac[0] & 3u) == 2u);
    CHECK(std::memcmp(veth0->mac, veth1->mac, 6) != 0);

    // Bridge tap0 and veth0 together on br0; give veth1 an IP address
    CHECK(bridge_join(tap0, br0) == abi::kErrOk);
    CHECK(bridge_join(veth0, br0) == abi::kErrOk);
    CHECK(iface_add_addr(veth1, must_ip("10.20.0.1"), kV4Bits + 24, Origin::kStatic, kForever));

    Vdev* dtap = nullptr;
    CHECK(vdev_open(tap0, &dtap) == abi::kErrOk);

    // Drain any initial unsolicited NDP/ARP frames queued on tap0
    uint8_t drain[256];
    while (vdev_events(dtap) & abi::kPollIn) (void)vdev_read(dtap, drain, sizeof(drain));

    // Craft Ethernet ARP request from VM (mac 02:aa:bb:cc:dd:ee, ip 10.20.0.2) for 10.20.0.1
    const uint8_t vm_mac[6] = {0x02, 0xAA, 0xBB, 0xCC, 0xDD, 0xEE};
    uint8_t arp[60]{};
    std::memset(arp, 0xFF, 6);
    std::memcpy(arp + 6, vm_mac, 6);
    wr_be16(arp + 12, 0x0806);
    uint8_t* a = arp + 14;
    wr_be16(a, 1);
    wr_be16(a + 2, 0x0800);
    a[4] = 6; a[5] = 4;
    wr_be16(a + 6, 1); // ARP request
    std::memcpy(a + 8, vm_mac, 6);
    std::memcpy(a + 14, must_ip("10.20.0.2").wire(), 4);
    std::memcpy(a + 24, must_ip("10.20.0.1").wire(), 4);

    CHECK(vdev_write(dtap, arp, sizeof(arp)) == static_cast<int32_t>(sizeof(arp)));
    // Pump veth delivery: tap0 -> br0 -> veth0 -> veth1 (ARP reply) -> veth0 -> br0 -> tap0
    for (int i = 0; i < 4 && poll_all(); ++i) {}

    bool got_arp_reply = false;
    uint8_t frame[256];
    while (vdev_events(dtap) & abi::kPollIn) {
        int32_t n = vdev_read(dtap, frame, sizeof(frame));
        if (n >= 42 && rd_be16(frame + 12) == 0x0806 && rd_be16(frame + 14 + 6) == 2) {
            CHECK(std::memcmp(frame, vm_mac, 6) == 0);
            CHECK(std::memcmp(frame + 6, veth1->mac, 6) == 0);
            CHECK(std::memcmp(frame + 14 + 8, veth1->mac, 6) == 0);
            CHECK(ip_from(frame + 14 + 14, true) == must_ip("10.20.0.1"));
            got_arp_reply = true;
        }
    }
    CHECK(got_arp_reply);

    // Now send an Ethernet IPv4 ICMP Echo Request from VM to veth1 (10.20.0.1)
    uint8_t ping_frame[128]{};
    std::memcpy(ping_frame, veth1->mac, 6);
    std::memcpy(ping_frame + 6, vm_mac, 6);
    wr_be16(ping_frame + 12, 0x0800);
    const size_t ip_len = build_ip4_icmp_echo(ping_frame + 14, must_ip("10.20.0.2"), must_ip("10.20.0.1"), 8, 0x7777, 5);
    CHECK(vdev_write(dtap, ping_frame, 14 + ip_len) == static_cast<int32_t>(14 + ip_len));
    for (int i = 0; i < 4 && poll_all(); ++i) {}

    bool got_echo_reply = false;
    while (vdev_events(dtap) & abi::kPollIn) {
        int32_t n = vdev_read(dtap, frame, sizeof(frame));
        if (n >= static_cast<int32_t>(14 + ip_len) && rd_be16(frame + 12) == 0x0800 && frame[14 + 9] == kProtoIcmp && frame[14 + 20] == 0) {
            CHECK(std::memcmp(frame, vm_mac, 6) == 0);
            CHECK(std::memcmp(frame + 6, veth1->mac, 6) == 0);
            CHECK(ip_from(frame + 14 + 12, true) == must_ip("10.20.0.1"));
            CHECK(ip_from(frame + 14 + 16, true) == must_ip("10.20.0.2"));
            CHECK(rd_be16(frame + 14 + 24) == 0x7777 && rd_be16(frame + 14 + 26) == 5);
            CHECK(rd_be16(frame + 14 + 10) == ip4_hdr_csum_full(frame + 14));
            CHECK(rd_be16(frame + 14 + 22) == l4_csum_full(frame + 14, ip_len, false));
            got_echo_reply = true;
        }
    }
    CHECK(got_echo_reply);

    // veth link-state propagation + paired deletion
    iface_set_up(veth0, false);
    CHECK(!veth0->up && !veth1->link);
    iface_set_up(veth0, true);
    CHECK(veth0->up && veth1->link);

    CHECK(iface_remove(veth0));
    CHECK(iface_named("veth0", 5) == nullptr);
    CHECK(iface_named("veth1", 5) == nullptr);

    vdev_close(dtap);
    CHECK(iface_remove(tap0));
    CHECK(iface_remove(br0));
}

int main() {
    CHECK(ifaces_init());
    test_rfc1624_checksums();
    test_nat_rules();
    test_tun_device();
    test_nat_forwarding();
    test_tap_veth_bridge();

    if (g_failures) {
        std::fprintf(stderr, "FAILED: %d assertion(s) failed\n", g_failures);
        return 1;
    }
    std::printf("PASS: all NAT (SNAT/MASQUERADE/DNAT/RFC1624) and tun/tap/veth tests passed!\n");
    return 0;
}
