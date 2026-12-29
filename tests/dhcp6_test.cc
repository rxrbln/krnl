// Host unit tests for DHCPv6 client (IA_NA, IA_PD, Rapid Commit, Information-Request),
// upstream accept_ra while forwarding, loop-prevention routes, and downstream RA server.
// Compile & run on host:
//   clang++ -std=c++20 -Wall -Wextra -Werror -O2 -Iinclude -Iuser -Inet tests/dhcp6_test.cc \
//     net/net-srv/addr.cc net/net-srv/conntrack.cc net/net-srv/firewall.cc net/net-srv/nat.cc \
//     net/net-srv/ip.cc net/net-srv/udp.cc net/net-srv/route.cc net/net-srv/port.cc \
//     net/net-srv/vdev.cc net/net-srv/iface.cc net/net-srv/vlan.cc net/net-srv/ndp.cc \
//     net/net-srv/dhcp6.cc net/net-srv/capture.cc \
//     -o /tmp/dhcp6_test && /tmp/dhcp6_test
// SPDX-License-Identifier: GPL-2.0-only

#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "net-srv/nat.h"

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
uint32_t g_now = 10000;
uint32_t g_pid = 1;

static uint32_t g_rng = 0x51A7C0DEu;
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

// Stubs for DHCPv4, WireGuard, TCP, query, bond/LACP
void dhcp_start(Iface*) {}
void dhcp_stop(Iface*) {}
void dhcp_free(Iface*) {}
bool dhcp_bound(const Iface*) { return false; }
bool dhcp_waiting(const Iface*) { return false; }
void dhcp_input(Iface*, const uint8_t*, size_t) {}
void dhcp_timers(Iface*) {}
void dhcp_text(Iface*, Text& out) { out.str("off"); }

bool wg_output(Iface*, const uint8_t*, size_t) { return false; }
void wg_free(Iface*) {}
void wg_detach(const Iface*) {}

void tcp_input(const Rx&, const uint8_t*, size_t) {}
void tcp_refuse(const Rx&, const uint8_t*, size_t, bool) {}
bool tcp_known(const Ip&, uint16_t, const Ip&, uint16_t) { return false; }
bool tcp_has_listener(const Ip&, uint16_t) { return false; }
void tcp_icmp(const Ip&, uint16_t, const Ip&, uint16_t, uint32_t, IcmpErr, uint32_t) {}
void tcp_detach(const Iface*) {}

void query_echo(const Rx&, uint16_t, uint16_t) {}

void bond_tx(const Bond*, const uint8_t*, size_t, BondFlow) {}
void lacp_input(Iface*, const uint8_t*, size_t) {}
void lacp_update(Iface*) {}
void lacp_withdraw(Iface*) {}
bool lacp_collecting(const Iface*) { return false; }
int32_t bond_port(Iface*, Iface*, bool) { return abi::kErrNotImpl; }
void bond_select(Iface*) {}

} // namespace net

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

static bool has_addr(const Iface* ifc, const Ip& ip, uint8_t pfx, Origin orig) {
    for (const IfAddr& a : ifc->addrs)
        if (a.ip == ip && a.prefix == pfx && a.origin == orig) return true;
    return false;
}

static bool has_any_addr(const Iface* ifc, const Ip& ip) {
    for (const IfAddr& a : ifc->addrs) if (a.ip == ip) return true;
    return false;
}

static bool has_dns(const Iface* ifc, const Ip& ip) {
    for (const Ip& s : ifc->dns) if (s == ip) return true;
    return false;
}

static Ip get_ll(const Iface* ifc) {
    for (const IfAddr& a : ifc->addrs) if (!a.ip.v4() && a.ip.link_local()) return a.ip;
    return Ip{};
}

// Frame capture helper using real tap devices
struct TapPeer {
    Iface* ifc = nullptr;
    Vdev* vdev = nullptr;

    void create(const char* name) {
        CHECK(tap_add(name, std::strlen(name)) == abi::kErrOk);
        ifc = iface_named(name, std::strlen(name));
        CHECK(ifc != nullptr);
        CHECK(vdev_open(ifc, &vdev) == abi::kErrOk);
        iface_set_up(ifc, true);
        drain();
    }

    int read_frame(uint8_t* dst, size_t max_len) {
        if (!(vdev_events(vdev) & abi::kPollIn)) return 0;
        const int32_t n = vdev_read(vdev, dst, max_len);
        return n > 0 ? n : 0;
    }

    void drain() {
        uint8_t buf[2048];
        while (read_frame(buf, sizeof(buf)) > 0) {}
    }

    void inject_frame(const uint8_t* frame, size_t len) {
        CHECK(vdev_write(vdev, frame, len) == static_cast<int32_t>(len));
    }

    void close() {
        if (vdev) vdev_close(vdev), vdev = nullptr;
    }
};

// Build Ethernet + IPv6 + UDP frame
static size_t build_eth_ip6_udp(uint8_t* f, const uint8_t dst_mac[6], const uint8_t src_mac[6],
                                const Ip& src, const Ip& dst, uint16_t sport, uint16_t dport,
                                const uint8_t* payload, size_t plen, bool corrupt_csum = false, bool zero_csum = false) {
    std::memcpy(f, dst_mac, 6);
    std::memcpy(f + 6, src_mac, 6);
    wr_be16(f + 12, 0x86DD);
    uint8_t* ip = f + 14;
    std::memset(ip, 0, 40);
    ip[0] = 0x60;
    wr_be16(ip + 4, static_cast<uint16_t>(8 + plen));
    ip[6] = kProtoUdp;
    ip[7] = 64;
    std::memcpy(ip + 8, src.b, 16);
    std::memcpy(ip + 24, dst.b, 16);

    uint8_t* u = ip + 40;
    wr_be16(u, sport);
    wr_be16(u + 2, dport);
    wr_be16(u + 4, static_cast<uint16_t>(8 + plen));
    u[6] = u[7] = 0;
    if (plen) std::memcpy(u + 8, payload, plen);
    if (!zero_csum) {
        uint16_t sum = csum_end(csum_add(csum_pseudo(src, dst, kProtoUdp, 8 + plen), u, 8 + plen));
        if (!sum) sum = 0xFFFFu;
        if (corrupt_csum) sum ^= 0x1234u;
        csum_store(u + 6, sum);
    }
    return 14 + 40 + 8 + plen;
}

// Build Ethernet + IPv6 + ICMPv6 frame
static size_t build_eth_ip6_icmp6(uint8_t* f, const uint8_t dst_mac[6], const uint8_t src_mac[6],
                                  const Ip& src, const Ip& dst, uint8_t hop_limit,
                                  const uint8_t* icmp, size_t ilen) {
    std::memcpy(f, dst_mac, 6);
    std::memcpy(f + 6, src_mac, 6);
    wr_be16(f + 12, 0x86DD);
    uint8_t* ip = f + 14;
    std::memset(ip, 0, 40);
    ip[0] = 0x60;
    wr_be16(ip + 4, static_cast<uint16_t>(ilen));
    ip[6] = kProtoIcmp6;
    ip[7] = hop_limit;
    std::memcpy(ip + 8, src.b, 16);
    std::memcpy(ip + 24, dst.b, 16);

    uint8_t* m = ip + 40;
    std::memcpy(m, icmp, ilen);
    m[2] = m[3] = 0;
    csum_store(m + 2, csum_end(csum_add(csum_pseudo(src, dst, kProtoIcmp6, ilen), m, ilen)));
    return 14 + 40 + ilen;
}

struct OptBuf {
    uint8_t b[1024]{};
    size_t n = 0;
    void init(uint8_t type, uint32_t xid) {
        b[0] = type;
        b[1] = static_cast<uint8_t>((xid >> 16) & 0xFFu);
        b[2] = static_cast<uint8_t>((xid >> 8) & 0xFFu);
        b[3] = static_cast<uint8_t>(xid & 0xFFu);
        n = 4;
    }
    void opt(uint16_t code, const void* data, size_t len) {
        wr_be16(b + n, code);
        wr_be16(b + n + 2, static_cast<uint16_t>(len));
        if (len) std::memcpy(b + n + 4, data, len);
        n += 4 + len;
    }
};

// Parse outgoing DHCPv6 packet from a captured Ethernet frame
struct CaptDhcp6 {
    bool valid = false;
    uint8_t msg_type = 0;
    uint32_t xid = 0;
    uint8_t client_id[32]{};
    size_t client_id_len = 0;
    uint8_t server_id[32]{};
    size_t server_id_len = 0;
    bool has_rapid = false;
    bool has_ia_na = false;
    uint32_t iaid_na = 0;
    bool has_ia_pd = false;
    uint32_t iaid_pd = 0;
    uint8_t pd_hint_len = 0;
    Ip src, dst;
};

static CaptDhcp6 parse_tx_dhcp6(const uint8_t* f, size_t flen) {
    CaptDhcp6 c;
    if (flen < 14 + 40 + 8 + 4 || rd_be16(f + 12) != 0x86DD) return c;
    const uint8_t* ip = f + 14;
    if ((ip[0] >> 4) != 6 || ip[6] != kProtoUdp) return c;
    c.src = ip_from(ip + 8, false);
    c.dst = ip_from(ip + 24, false);
    const uint8_t* u = ip + 40;
    const uint16_t sport = rd_be16(u), dport = rd_be16(u + 2), ulen = rd_be16(u + 4);
    if (sport != 546 || dport != 547 || ulen < 12 || 14u + 40u + ulen > flen) return c;
    // Verify UDP checksum!
    CHECK((u[6] || u[7]) && csum_end(csum_add(csum_pseudo(c.src, c.dst, kProtoUdp, ulen), u, ulen)) == 0);
    const uint8_t* d = u + 8;
    const size_t dlen = ulen - 8;
    c.msg_type = d[0];
    c.xid = (static_cast<uint32_t>(d[1]) << 16) | (static_cast<uint32_t>(d[2]) << 8) | d[3];
    for (size_t i = 4; i + 4 <= dlen;) {
        const uint16_t code = rd_be16(d + i), olen = rd_be16(d + i + 2);
        i += 4;
        if (olen > dlen - i) return c;
        const uint8_t* v = d + i;
        i += olen;
        if (code == 1 && olen <= sizeof(c.client_id)) { std::memcpy(c.client_id, v, olen); c.client_id_len = olen; }
        else if (code == 2 && olen <= sizeof(c.server_id)) { std::memcpy(c.server_id, v, olen); c.server_id_len = olen; }
        else if (code == 14 && olen == 0) c.has_rapid = true;
        else if (code == 3 && olen >= 12) { c.has_ia_na = true; c.iaid_na = rd_be32(v); }
        else if (code == 25 && olen >= 12) {
            c.has_ia_pd = true;
            c.iaid_pd = rd_be32(v);
            for (size_t k = 12; k + 4 <= olen;) {
                const uint16_t sc = rd_be16(v + k), sl = rd_be16(v + k + 2);
                k += 4;
                if (sl > olen - k) break;
                if (sc == 26 && sl >= 25) c.pd_hint_len = v[k + 8];
                k += sl;
            }
        }
    }
    c.valid = true;
    return c;
}

static bool pop_dhcp6(TapPeer& peer, CaptDhcp6* out) {
    uint8_t buf[2048];
    for (;;) {
        const int n = peer.read_frame(buf, sizeof(buf));
        if (n <= 0) return false;
        CaptDhcp6 c = parse_tx_dhcp6(buf, static_cast<size_t>(n));
        if (c.valid) {
            *out = c;
            return true;
        }
    }
}

struct CaptRa {
    bool valid = false;
    Ip src, dst;
    uint8_t flags = 0;
    uint16_t lifetime = 0;
    uint32_t mtu = 0;
    Ip prefixes[8];
    uint8_t plen[8]{};
    uint32_t pvalid[8]{};
    uint32_t ppref[8]{};
    size_t nprefixes = 0;
    Ip dns[8];
    uint32_t dns_life = 0;
    size_t ndns = 0;
};

static CaptRa parse_tx_ra(const uint8_t* f, size_t flen) {
    CaptRa r;
    if (flen < 14 + 40 + 16 || rd_be16(f + 12) != 0x86DD) return r;
    const uint8_t* ip = f + 14;
    if ((ip[0] >> 4) != 6 || ip[6] != kProtoIcmp6 || ip[7] != 255) return r;
    const size_t plen = rd_be16(ip + 4);
    if (plen < 16 || 14u + 40u + plen > flen) return r;
    const uint8_t* m = ip + 40;
    if (m[0] != 134 || m[1] != 0) return r;
    r.src = ip_from(ip + 8, false);
    r.dst = ip_from(ip + 24, false);
    CHECK(csum_end(csum_add(csum_pseudo(r.src, r.dst, kProtoIcmp6, plen), m, plen)) == 0);
    r.flags = m[5];
    r.lifetime = rd_be16(m + 6);
    for (size_t at = 16; at + 8 <= plen && m[at + 1];) {
        const uint8_t* o = m + at;
        const size_t ol = o[1] * 8u;
        if (at + ol > plen) break;
        at += ol;
        if (o[0] == 5 && ol == 8) r.mtu = rd_be32(o + 4);
        else if (o[0] == 3 && ol == 32 && r.nprefixes < 8) {
            r.plen[r.nprefixes] = o[2];
            r.pvalid[r.nprefixes] = rd_be32(o + 4);
            r.ppref[r.nprefixes] = rd_be32(o + 8);
            r.prefixes[r.nprefixes] = ip_from(o + 16, false);
            ++r.nprefixes;
        } else if (o[0] == 25 && ol >= 24) {
            r.dns_life = rd_be32(o + 4);
            for (size_t k = 8; k + 16 <= ol && r.ndns < 8; k += 16)
                r.dns[r.ndns++] = ip_from(o + k, false);
        }
    }
    r.valid = true;
    return r;
}

static bool pop_ra(TapPeer& peer, CaptRa* out) {
    uint8_t buf[2048];
    for (;;) {
        const int n = peer.read_frame(buf, sizeof(buf));
        if (n <= 0) return false;
        CaptRa r = parse_tx_ra(buf, static_cast<size_t>(n));
        if (r.valid) {
            *out = r;
            return true;
        }
    }
}

static void add_ia_na_opt(OptBuf& ob, uint32_t iaid, uint32_t t1, uint32_t t2, const Ip& addr, uint32_t pref, uint32_t valid, uint16_t status = 0) {
    uint8_t tmp[64]{};
    wr_be32(tmp, iaid);
    wr_be32(tmp + 4, t1);
    wr_be32(tmp + 8, t2);
    size_t len = 12;
    if (status) {
        wr_be16(tmp + len, 13);
        wr_be16(tmp + len + 2, 2);
        wr_be16(tmp + len + 4, status);
        len += 6;
    } else if (!addr.any()) {
        wr_be16(tmp + len, 5);
        wr_be16(tmp + len + 2, 24);
        std::memcpy(tmp + len + 4, addr.b, 16);
        wr_be32(tmp + len + 20, pref);
        wr_be32(tmp + len + 24, valid);
        len += 28;
    }
    ob.opt(3, tmp, len);
}

static void add_ia_pd_opt(OptBuf& ob, uint32_t iaid, uint32_t t1, uint32_t t2, const Ip& pfx, uint8_t plen, uint32_t pref, uint32_t valid, uint16_t status = 0) {
    uint8_t tmp[64]{};
    wr_be32(tmp, iaid);
    wr_be32(tmp + 4, t1);
    wr_be32(tmp + 8, t2);
    size_t len = 12;
    if (status) {
        wr_be16(tmp + len, 13);
        wr_be16(tmp + len + 2, 2);
        wr_be16(tmp + len + 4, status);
        len += 6;
    } else if (plen) {
        wr_be16(tmp + len, 26);
        wr_be16(tmp + len + 2, 25);
        wr_be32(tmp + len + 4, pref);
        wr_be32(tmp + len + 8, valid);
        tmp[len + 12] = plen;
        std::memcpy(tmp + len + 13, pfx.b, 16);
        len += 29;
    }
    ob.opt(25, tmp, len);
}

static void inject_ra(TapPeer& peer, const uint8_t router_mac[6], const Ip& router_ll,
                      uint8_t flags, uint16_t lifetime, const Ip* pfx, uint8_t plen, uint32_t pvalid, const Ip* dns) {
    uint8_t m[128]{};
    m[0] = 134;
    m[4] = 64;
    m[5] = flags;
    wr_be16(m + 6, lifetime);
    size_t n = 16;
    m[n] = 1; m[n + 1] = 1; std::memcpy(m + n + 2, router_mac, 6); n += 8;
    if (pfx) {
        m[n] = 3; m[n + 1] = 4; m[n + 2] = plen; m[n + 3] = 0xC0;
        wr_be32(m + n + 4, pvalid);
        wr_be32(m + n + 8, pvalid / 2);
        std::memcpy(m + n + 16, pfx->b, 16);
        n += 32;
    }
    if (dns) {
        m[n] = 25; m[n + 1] = 3; wr_be32(m + n + 4, 600);
        std::memcpy(m + n + 8, dns->b, 16);
        n += 24;
    }
    uint8_t frame[256];
    const Ip dst = must_ip("ff02::1");
    const uint8_t dmac[6] = {0x33, 0x33, 0x00, 0x00, 0x00, 0x01};
    const size_t flen = build_eth_ip6_icmp6(frame, dmac, router_mac, router_ll, dst, 255, m, n);
    peer.inject_frame(frame, flen);
}

int main() {
    CHECK(ifaces_init());

    TapPeer wan, lan0, lan1, lan2;
    wan.create("tap0");
    lan0.create("tap1");
    lan1.create("tap2");
    lan2.create("tap3");

    const uint8_t srv_mac[6] = {0x02, 0xAA, 0xBB, 0xCC, 0xDD, 0x01};
    const Ip srv_ll = must_ip("fe80::1");
    const uint8_t srv_duid[10] = {0, 3, 0, 1, 0x02, 0xAA, 0xBB, 0xCC, 0xDD, 0x01};
    const uint8_t srv2_duid[10] = {0, 3, 0, 1, 0x02, 0xAA, 0xBB, 0xCC, 0xDD, 0x02};
    const Ip wan_ll = get_ll(wan.ifc);
    CHECK(!wan_ll.any());

    // Enable IPv6 forwarding AND strict default-drop firewall to test control-plane bypass too!
    g_forward = true;
    {
        Text why;
        const char* rules = "policy in drop\npolicy out drop\n";
        CHECK(fw_load(rules, std::strlen(rules), why) == abi::kErrOk);
    }

    // --- 1. Pre-bind downstream LAN interfaces before upstream lease exists ---
    CHECK(dhcp6_pd_bind(lan0.ifc, "tap0", 4, false, 0, false) == abi::kErrOk); // auto id 0
    CHECK(dhcp6_pd_bind(lan1.ifc, "tap0", 4, false, 0, false) == abi::kErrOk); // auto id 1
    CHECK(dhcp6_pd_bind(lan2.ifc, "tap0", 4, true, 0x0Au, true) == abi::kErrOk); // explicit id 0x0a, eui64

    // Enable downstream RA on lan0
    Vec<Ip> no_ra_dns;
    ndp_ra_start(lan0.ifc, 1800, 200, false, false, no_ra_dns);
    lan0.drain();

    // --- 2. Start DHCPv6 on WAN (IA_NA + IA_PD /56) ---
    Dhcp6Opts opts;
    opts.want_na = true;
    opts.want_pd = true;
    opts.pd_hint_len = 56;
    opts.rapid_commit = false; // exercise 4-message exchange first
    dhcp6_configure(wan.ifc, opts);
    ifaces_timers();

    CaptDhcp6 sol;
    CHECK(pop_dhcp6(wan, &sol));
    CHECK(sol.msg_type == 1); // SOLICIT
    CHECK(sol.has_ia_na && sol.has_ia_pd);
    CHECK(sol.pd_hint_len == 56);
    CHECK(sol.dst == must_ip("ff02::1:2"));
    CHECK(sol.src == wan_ll);
    CHECK(sol.client_id_len == 10 && sol.client_id[1] == 3 && sol.client_id[3] == 1);
    CHECK(std::memcmp(sol.client_id + 4, wan.ifc->mac, 6) == 0);

    // --- 3. Test malformed / hostile packets are ignored ---
    {
        uint8_t frame[512];
        // Zero UDP checksum (forbidden in IPv6)
        OptBuf bad;
        bad.init(2, sol.xid);
        bad.opt(1, sol.client_id, sol.client_id_len);
        bad.opt(2, srv_duid, sizeof(srv_duid));
        size_t flen = build_eth_ip6_udp(frame, wan.ifc->mac, srv_mac, srv_ll, wan_ll, 547, 546, bad.b, bad.n, false, true);
        wan.inject_frame(frame, flen);
        // Corrupt UDP checksum
        flen = build_eth_ip6_udp(frame, wan.ifc->mac, srv_mac, srv_ll, wan_ll, 547, 546, bad.b, bad.n, true, false);
        wan.inject_frame(frame, flen);
        // Wrong XID
        OptBuf wx;
        wx.init(2, sol.xid ^ 0x123456u);
        wx.opt(1, sol.client_id, sol.client_id_len);
        wx.opt(2, srv_duid, sizeof(srv_duid));
        add_ia_pd_opt(wx, sol.iaid_pd, 300, 500, must_ip("2001:db8:bad::"), 56, 600, 1200);
        flen = build_eth_ip6_udp(frame, wan.ifc->mac, srv_mac, srv_ll, wan_ll, 547, 546, wx.b, wx.n);
        wan.inject_frame(frame, flen);
        // Link-local prefix and pref > valid and T1 > T2
        OptBuf bogus;
        bogus.init(2, sol.xid);
        bogus.opt(1, sol.client_id, sol.client_id_len);
        bogus.opt(2, srv_duid, sizeof(srv_duid));
        add_ia_na_opt(bogus, sol.iaid_na, 500, 100, must_ip("2001:db8::99"), 600, 1200); // T1 > T2
        add_ia_pd_opt(bogus, sol.iaid_pd, 300, 500, must_ip("fe80::"), 64, 600, 1200);   // link-local
        flen = build_eth_ip6_udp(frame, wan.ifc->mac, srv_mac, srv_ll, wan_ll, 547, 546, bogus.b, bogus.n);
        wan.inject_frame(frame, flen);
        CHECK(!dhcp6_bound(wan.ifc));
    }

    // --- 4. Server preference selection: low-pref ADVERTISE waits, pref=255 triggers immediate REQUEST ---
    {
        uint8_t frame[512];
        // Server 2 sends pref=10
        OptBuf adv1;
        adv1.init(2, sol.xid);
        adv1.opt(1, sol.client_id, sol.client_id_len);
        adv1.opt(2, srv2_duid, sizeof(srv2_duid));
        uint8_t p10 = 10;
        adv1.opt(7, &p10, 1);
        add_ia_pd_opt(adv1, sol.iaid_pd, 300, 500, must_ip("2001:db8:1100::"), 56, 600, 1200);
        wan.inject_frame(frame, build_eth_ip6_udp(frame, wan.ifc->mac, srv_mac, srv_ll, wan_ll, 547, 546, adv1.b, adv1.n));
        CaptDhcp6 none;
        CHECK(!pop_dhcp6(wan, &none)); // waited for higher pref!

        // Server 1 sends pref=255 -> immediate REQUEST!
        OptBuf adv2;
        adv2.init(2, sol.xid);
        adv2.opt(1, sol.client_id, sol.client_id_len);
        adv2.opt(2, srv_duid, sizeof(srv_duid));
        uint8_t p255 = 255;
        adv2.opt(7, &p255, 1);
        add_ia_na_opt(adv2, sol.iaid_na, 300, 500, must_ip("2001:db8:ffff::10"), 600, 1200);
        add_ia_pd_opt(adv2, sol.iaid_pd, 300, 500, must_ip("2001:db8:4200::"), 56, 600, 1200);
        wan.inject_frame(frame, build_eth_ip6_udp(frame, wan.ifc->mac, srv_mac, srv_ll, wan_ll, 547, 546, adv2.b, adv2.n));
    }

    CaptDhcp6 req;
    CHECK(pop_dhcp6(wan, &req));
    CHECK(req.msg_type == 3); // REQUEST
    CHECK(req.server_id_len == sizeof(srv_duid) && std::memcmp(req.server_id, srv_duid, sizeof(srv_duid)) == 0);
    CHECK(req.has_ia_na && req.has_ia_pd);

    // Send REPLY with IA_NA + IA_PD /56 + DNS servers
    lan0.drain(); // clear any initial pre-lease RA from earlier timer tick
    const Ip dns1 = must_ip("2001:4860:4860::8888");
    const Ip dns2 = must_ip("2606:4700:4700::1111");
    {
        OptBuf rep;
        rep.init(7, req.xid);
        rep.opt(1, req.client_id, req.client_id_len);
        rep.opt(2, srv_duid, sizeof(srv_duid));
        add_ia_na_opt(rep, req.iaid_na, 300, 500, must_ip("2001:db8:ffff::10"), 600, 1200);
        add_ia_pd_opt(rep, req.iaid_pd, 300, 500, must_ip("2001:db8:4200::"), 56, 600, 1200);
        uint8_t dns_bytes[32];
        std::memcpy(dns_bytes, dns1.b, 16);
        std::memcpy(dns_bytes + 16, dns2.b, 16);
        rep.opt(23, dns_bytes, 32);
        uint8_t frame[512];
        wan.inject_frame(frame, build_eth_ip6_udp(frame, wan.ifc->mac, srv_mac, srv_ll, wan_ll, 547, 546, rep.b, rep.n));
    }

    CHECK(dhcp6_bound(wan.ifc));
    CHECK(has_addr(wan.ifc, must_ip("2001:db8:ffff::10"), 128, Origin::kDhcp6));
    CHECK(has_dns(wan.ifc, dns1) && has_dns(wan.ifc, dns2));

    // Verify carved /64 prefixes on all three LAN interfaces!
    CHECK(has_addr(lan0.ifc, must_ip("2001:db8:4200::1"), 64, Origin::kDhcp6));
    CHECK(has_addr(lan1.ifc, must_ip("2001:db8:4200:1::1"), 64, Origin::kDhcp6));
    const Ip lan2_expected = ndp_eui64(must_ip("2001:db8:4200:a::"), lan2.ifc->mac);
    CHECK(has_addr(lan2.ifc, lan2_expected, 64, Origin::kDhcp6));

    // Verify downstream RA was immediately emitted on lan0 with the delegated /64 + upstream DNS!
    CaptRa ra0;
    CHECK(pop_ra(lan0, &ra0));
    CHECK(ra0.lifetime == 1800);
    CHECK(ra0.nprefixes == 1);
    CHECK(ra0.prefixes[0] == must_ip("2001:db8:4200::") && ra0.plen[0] == 64);
    CHECK(ra0.pvalid[0] == 1200 && ra0.ppref[0] == 600);
    CHECK(ra0.ndns == 2 && ra0.dns[0] == dns1 && ra0.dns[1] == dns2);

    // --- 5. Upstream RA acceptance while g_forward == true (and firewall policy in drop!) ---
    const Ip ra_dns = must_ip("2001:db8:53::1");
    inject_ra(wan, srv_mac, srv_ll, 0x80, 1800, nullptr, 0, 0, &ra_dns);
    {
        Ip gw;
        Iface* gw_ifc = nullptr;
        CHECK(route_gateway(false, &gw, &gw_ifc));
        CHECK(gw == srv_ll && gw_ifc == wan.ifc);
        // RDNSS did NOT clobber DHCPv6 DNS!
        CHECK(has_dns(wan.ifc, dns1) && has_dns(wan.ifc, dns2) && has_dns(wan.ifc, ra_dns));
    }

    // --- 6. Verify loop-prevention unreachable route for unassigned subnets in /56 ---
    {
        Hop hop;
        // Assigned subnet -> lan1
        CHECK(route_find(must_ip("2001:db8:4200:1::42"), Ip{}, nullptr, &hop));
        CHECK(hop.ifc == lan1.ifc);
        // Unassigned subnet inside delegated /56 -> blocked (no routing loop to WAN default6!)
        CHECK(!route_find(must_ip("2001:db8:4200:fe::42"), Ip{}, nullptr, &hop));
        // External IPv6 -> WAN default gateway
        CHECK(route_find(must_ip("2606:4700::1"), Ip{}, nullptr, &hop));
        CHECK(hop.ifc == wan.ifc && hop.next == srv_ll);
    }

    // --- 7. Downstream Router Solicitation on lan0 (through default-drop firewall!) ---
    {
        lan0.drain();
        const uint8_t host_mac[6] = {0x02, 0x11, 0x22, 0x33, 0x44, 0x55};
        const Ip host_ll = must_ip("fe80::55");
        uint8_t rs[16]{};
        rs[0] = 133;
        rs[8] = 1; rs[9] = 1; std::memcpy(rs + 10, host_mac, 6);
        uint8_t frame[128];
        const uint8_t dmac[6] = {0x33, 0x33, 0x00, 0x00, 0x00, 0x02};
        lan0.inject_frame(frame, build_eth_ip6_icmp6(frame, dmac, host_mac, host_ll, must_ip("ff02::2"), 255, rs, sizeof(rs)));
        CaptRa rsol_ra;
        CHECK(pop_ra(lan0, &rsol_ra));
        CHECK(rsol_ra.dst == host_ll);
        CHECK(rsol_ra.nprefixes == 1 && rsol_ra.prefixes[0] == must_ip("2001:db8:4200::"));
    }

    // --- 8. RENEW at T1 + prefix renumbering (old prefix deprecated in RA, new prefix installed!) ---
    g_now += 305 * 1000u; // past T1=300s
    ifaces_timers();
    CaptDhcp6 ren;
    CHECK(pop_dhcp6(wan, &ren));
    CHECK(ren.msg_type == 5); // RENEW
    CHECK(ren.server_id_len == sizeof(srv_duid));

    lan0.drain();
    {
        OptBuf rep;
        rep.init(7, ren.xid);
        rep.opt(1, ren.client_id, ren.client_id_len);
        rep.opt(2, srv_duid, sizeof(srv_duid));
        add_ia_na_opt(rep, ren.iaid_na, 300, 500, must_ip("2001:db8:ffff::10"), 600, 1200);
        add_ia_pd_opt(rep, ren.iaid_pd, 300, 500, must_ip("2001:db8:9900::"), 56, 600, 1200);
        uint8_t frame[512];
        wan.inject_frame(frame, build_eth_ip6_udp(frame, wan.ifc->mac, srv_mac, srv_ll, wan_ll, 547, 546, rep.b, rep.n));
    }
    CHECK(!has_any_addr(lan0.ifc, must_ip("2001:db8:4200::1")));
    CHECK(has_addr(lan0.ifc, must_ip("2001:db8:9900::1"), 64, Origin::kDhcp6));
    CHECK(has_addr(lan1.ifc, must_ip("2001:db8:9900:1::1"), 64, Origin::kDhcp6));

    // Check deprecating RA (valid=0 for old 2001:db8:4200::/64) and fresh RA for 2001:db8:9900::/64
    {
        bool saw_dep = false, saw_new = false;
        CaptRa ra;
        while (pop_ra(lan0, &ra)) {
            for (size_t k = 0; k < ra.nprefixes; ++k) {
                if (ra.prefixes[k] == must_ip("2001:db8:4200::") && ra.pvalid[k] == 0 && ra.ppref[k] == 0) saw_dep = true;
                if (ra.prefixes[k] == must_ip("2001:db8:9900::") && ra.pvalid[k] == 1200) saw_new = true;
            }
        }
        CHECK(saw_dep && saw_new);
    }

    // --- 9. REBIND at T2 (no Server ID) + NoBinding recovery ---
    g_now += 505 * 1000u; // past T2=500s
    ifaces_timers();
    CaptDhcp6 reb;
    CHECK(pop_dhcp6(wan, &reb));
    CHECK(reb.msg_type == 6); // REBIND
    CHECK(reb.server_id_len == 0); // REBIND must NOT include Server ID

    // Server responds with NoBinding -> drops lease & withdraws PD & re-solicits
    {
        OptBuf rep;
        rep.init(7, reb.xid);
        rep.opt(1, reb.client_id, reb.client_id_len);
        rep.opt(2, srv_duid, sizeof(srv_duid));
        add_ia_pd_opt(rep, reb.iaid_pd, 0, 0, Ip{}, 0, 0, 0, 3); // NoBinding
        uint8_t frame[512];
        wan.inject_frame(frame, build_eth_ip6_udp(frame, wan.ifc->mac, srv_mac, srv_ll, wan_ll, 547, 546, rep.b, rep.n));
    }
    CHECK(!dhcp6_bound(wan.ifc));
    CHECK(!has_any_addr(lan0.ifc, must_ip("2001:db8:9900::1")));

    // --- 10. Rapid Commit (2-message exchange) ---
    opts.rapid_commit = true;
    dhcp6_configure(wan.ifc, opts);
    ifaces_timers();
    CaptDhcp6 rsol;
    CHECK(pop_dhcp6(wan, &rsol));
    CHECK(rsol.msg_type == 1 && rsol.has_rapid);
    {
        OptBuf rep;
        rep.init(7, rsol.xid);
        rep.opt(1, rsol.client_id, rsol.client_id_len);
        rep.opt(2, srv_duid, sizeof(srv_duid));
        rep.opt(14, nullptr, 0); // RAPID_COMMIT
        add_ia_pd_opt(rep, rsol.iaid_pd, 1800, 2880, must_ip("2001:db8:cafe::"), 60, 3600, 7200);
        uint8_t frame[512];
        wan.inject_frame(frame, build_eth_ip6_udp(frame, wan.ifc->mac, srv_mac, srv_ll, wan_ll, 547, 546, rep.b, rep.n));
    }
    CHECK(dhcp6_bound(wan.ifc));
    CHECK(has_addr(lan0.ifc, must_ip("2001:db8:cafe::1"), 64, Origin::kDhcp6));
    CHECK(has_addr(lan1.ifc, must_ip("2001:db8:cafe:1::1"), 64, Origin::kDhcp6));
    CHECK(has_addr(lan2.ifc, ndp_eui64(must_ip("2001:db8:cafe:a::"), lan2.ifc->mac), 64, Origin::kDhcp6));

    // --- 11. RELEASE on dhcp6_stop(wan, true) ---
    wan.drain();
    dhcp6_stop(wan.ifc, true);
    CaptDhcp6 rel;
    CHECK(pop_dhcp6(wan, &rel));
    CHECK(rel.msg_type == 8); // RELEASE
    CHECK(rel.server_id_len == sizeof(srv_duid));
    CHECK(!dhcp6_bound(wan.ifc));
    CHECK(!has_any_addr(lan0.ifc, must_ip("2001:db8:cafe::1")));

    // --- 12. Stateless INFORMATION-REQUEST triggered by RA O=1 in auto mode, then M=1 upgrades to IA_NA ---
    {
        wan.ifc->ra_managed = false;
        wan.ifc->ra_other = false;
        Dhcp6Opts auto_opts;
        auto_opts.auto_mode = true;
        dhcp6_configure(wan.ifc, auto_opts);
        wan.drain();
        // Send RA with M=0, O=1
        inject_ra(wan, srv_mac, srv_ll, 0x40, 1800, nullptr, 0, 0, nullptr);
        ifaces_timers();
        CaptDhcp6 inf;
        CHECK(pop_dhcp6(wan, &inf));
        CHECK(inf.msg_type == 11); // INFORMATION-REQUEST
        CHECK(!inf.has_ia_na && !inf.has_ia_pd);
        // Reply with DNS
        const Ip dns3 = must_ip("2620:fe::fe");
        OptBuf rep;
        rep.init(7, inf.xid);
        rep.opt(1, inf.client_id, inf.client_id_len);
        rep.opt(2, srv_duid, sizeof(srv_duid));
        rep.opt(23, dns3.b, 16);
        uint8_t frame[512];
        wan.inject_frame(frame, build_eth_ip6_udp(frame, wan.ifc->mac, srv_mac, srv_ll, wan_ll, 547, 546, rep.b, rep.n));
        CHECK(has_dns(wan.ifc, dns3));
        // Now RA with M=1 arrives -> upgrades auto mode to stateful IA_NA SOLICIT
        wan.drain();
        inject_ra(wan, srv_mac, srv_ll, 0x80, 1800, nullptr, 0, 0, nullptr);
        ifaces_timers();
        CaptDhcp6 msol;
        CHECK(pop_dhcp6(wan, &msol));
        CHECK(msol.msg_type == 1 && msol.has_ia_na && !msol.has_ia_pd);
    }

    // --- 13. accept_ra off ignores RA even when dhcp6 is configured ---
    {
        wan.ifc->accept_ra = AcceptRa::kOff;
        const Ip rogue_ll = must_ip("fe80::9999");
        const Ip rogue_dns = must_ip("2001:db8:bad::53");
        inject_ra(wan, srv_mac, rogue_ll, 0x80, 1800, nullptr, 0, 0, &rogue_dns);
        CHECK(!has_dns(wan.ifc, rogue_dns));
    }

    // --- 14. Stopping downstream RA sends lifetime=0 RA ---
    lan0.drain();
    ndp_ra_stop(lan0.ifc);
    CaptRa stop_ra;
    CHECK(pop_ra(lan0, &stop_ra));
    CHECK(stop_ra.lifetime == 0);

    // Verify status/summary text formatting works cleanly
    {
        Text summary;
        dhcp6_summary_text(summary);
        CHECK(summary.v.size() > 0);
    }

    wan.close();
    lan0.close();
    lan1.close();
    lan2.close();

    if (g_failures) {
        std::fprintf(stderr, "dhcp6_test: %d FAILED\n", g_failures);
        return 1;
    }
    std::printf("dhcp6_test: ALL PASSED\n");
    return 0;
}
