// Host unit test for the packet filter of net-srv: rules, connections, fragments, extension headers, memory bound
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
//
// Build & run (with -O2 instead of -fsanitize, --bench measures the cost of a packet):
//   mkdir -p objs && g++ -std=c++20 -g -O1 -Wall -Werror -fsanitize=address,undefined -Iinclude -Iuser -Inet scripts/test-firewall.cc net/net-srv/{firewall,conntrack,nat,ip,route,addr}.cc -o objs/test-firewall && objs/test-firewall

#include <chrono>
#include <map>
#include <random>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <string>
#include <vector>

#include "crypto/siphash.h"
#include "net-srv/net.h"

using Bytes = std::vector<uint8_t>;

namespace {

int g_failed = 0, g_passed = 0;

#define CHECK(cond) \
    do { \
        if (cond) ++g_passed; \
        else ++g_failed, printf("FAIL line %d: %s\n", __LINE__, #cond); \
    } while (0)

struct Sent {
    const net::Iface* ifc;
    Bytes pkt;
};
std::vector<Sent> g_sent;
std::vector<Bytes> g_delivered; // protocol, then the segment
int g_resets = 0;
bool g_known = false, g_quiet = false;
uint64_t g_ram = 256u << 20;
size_t g_heap = 0, g_heap_most = 0, g_blocks = 0;
std::mt19937 g_rng(1);

}

// --- What the tested files need from the rest of net-srv ---

namespace usr {
void* malloc(size_t n) {
    auto* p = static_cast<size_t*>(::malloc(n + 16));
    *p = n;
    g_heap += n, ++g_blocks;
    if (g_heap > g_heap_most) g_heap_most = g_heap;
    return p + 2;
}
void free(void* p) {
    if (!p) return;
    g_heap -= static_cast<size_t*>(p)[-2], --g_blocks;
    ::free(static_cast<size_t*>(p) - 2);
}
}

namespace net {

uint32_t g_now = 0xFFFF0000u; // the clock wraps around early in the test
Vec<Iface*> g_ifaces;

void wake_at(uint32_t) {}
uint32_t random32() { return g_rng(); }
bool secure_random(void*, size_t) { return false; }
uint64_t ram_bytes() { return g_ram; }

Iface* iface_of(const Ip& ip) {
    if (ip.loopback()) return g_ifaces[0];
    for (Iface* i : g_ifaces) for (const IfAddr& a : i->addrs) if (a.ip == ip) return i;
    return nullptr;
}
const IfAddr* iface_addr4(const Iface* ifc) {
    for (const IfAddr& a : ifc->addrs) if (a.ip.v4()) return &a;
    return nullptr;
}
bool link_broadcast(const Iface*, const Ip& ip) { return ip.broadcast(); }
bool link_output(Iface* ifc, const Ip&, uint8_t* pkt, size_t len, BondFlow) {
    if (!g_quiet) g_sent.push_back({ifc, Bytes(pkt, pkt + len)});
    return true;
}
bool link_output_iov(Iface* ifc, const Ip&, uint8_t* pkt, size_t n, const uint8_t* a, size_t an, const uint8_t* b, size_t bn, const TxOffload*) {
    Bytes v(pkt, pkt + n);
    v.insert(v.end(), a, a + an);
    v.insert(v.end(), b, b + bn);
    if (!g_quiet) g_sent.push_back({ifc, v});
    return true;
}
void take(const Rx& rx, const uint8_t* d, size_t n) {
    if (g_quiet) return;
    Bytes v{rx.proto};
    v.insert(v.end(), d, d + n);
    g_delivered.push_back(v);
}
void tcp_input(const Rx& rx, const uint8_t* d, size_t n) { take(rx, d, n); }
void udp_input(const Rx& rx, const uint8_t* d, size_t n) { take(rx, d, n); }
bool ndp_input(const Rx& rx, const uint8_t* d, size_t n) { return take(rx, d, n), true; }
bool ndp_accepts_ra(const Iface*) { return false; }
bool ndp_ra_enabled(const Iface*) { return false; }
void query_echo(const Rx& rx, uint16_t, uint16_t) { take(rx, nullptr, 0); }
void dhcp_input(Iface*, const uint8_t*, size_t) { g_delivered.push_back({}); }
void dhcp6_input(Iface*, const Ip&, const uint8_t*, size_t) {}
void tcp_icmp(const Ip&, uint16_t, const Ip&, uint16_t, uint32_t, IcmpErr, uint32_t) { g_delivered.push_back({kProtoIcmp}); }
void udp_error(const Ip&, uint16_t, const Ip&, uint16_t) { g_delivered.push_back({kProtoIcmp}); }
void tcp_refuse(const Rx&, const uint8_t*, size_t, bool) { ++g_resets; }
bool tcp_known(const Ip&, uint16_t, const Ip&, uint16_t) { return g_known; }
bool tcp_has_listener(const Ip&, uint16_t) { return false; }
bool udp_port_in_use(const Ip&, uint16_t) { return false; }

} // namespace net

namespace {

using namespace net;

Iface *g_lan, *g_wan, *g_tunnel;
NicDev g_nic;

Ip ip(const char* s) {
    Ip a;
    if (!parse_ip(s, strlen(s), &a)) abort();
    return a;
}

Iface* add_iface(const char* name, IfKind kind, NicDev* nic, std::vector<std::pair<const char*, int>> addrs) {
    auto* i = usr::make<Iface>();
    strcpy(i->name, name);
    i->kind = kind, i->nic = nic, i->link = true, i->unit = static_cast<uint32_t>(g_ifaces.size());
    g_ifaces.push(i);
    for (auto [text, bits] : addrs) {
        const Ip a = ip(text);
        const auto prefix = static_cast<uint8_t>(bits + (a.v4() ? 96 : 0));
        i->addrs.push(IfAddr{a, prefix, Origin::kStatic, false, 0, 0});
        route_add(a, prefix, Ip{}, i, i->metric(), Origin::kStatic, kForever);
    }
    return i;
}

// --- Packets ---

void put16(Bytes& b, uint32_t v) { b.push_back(static_cast<uint8_t>(v >> 8)), b.push_back(static_cast<uint8_t>(v)); }
void put32(Bytes& b, uint32_t v) { put16(b, v >> 16), put16(b, v); }

struct Packet4or6 {
    Ip src, dst;
    uint8_t proto = 0, ttl = 64;
    Bytes l4;
    uint32_t ident = 0;
    size_t offset = 0;
    bool more = false;
    Bytes ext; // IPv6: extension headers before a fragment header; the first byte is the type of the first
    Bytes wire() const {
        Bytes p;
        const bool piece = offset || more;
        if (src.v4()) {
            p = {0x45, 0};
            put16(p, static_cast<uint32_t>(20 + l4.size()));
            put16(p, ident);
            put16(p, static_cast<uint32_t>(offset / 8 | (more ? 0x2000 : 0)));
            p.push_back(ttl), p.push_back(proto);
            put16(p, 0);
            p.insert(p.end(), src.b + 12, src.b + 16);
            p.insert(p.end(), dst.b + 12, dst.b + 16);
            csum_store(p.data() + 10, csum_end(csum_add(0, p.data(), 20)));
        } else {
            put32(p, 6u << 28);
            put16(p, static_cast<uint32_t>(l4.size() + (piece ? 8 : 0) + (ext.empty() ? 0 : ext.size() - 1)));
            p.push_back(!ext.empty() ? ext[0] : piece ? 44 : proto);
            p.push_back(ttl);
            p.insert(p.end(), src.b, src.b + 16);
            p.insert(p.end(), dst.b, dst.b + 16);
            if (!ext.empty()) p.insert(p.end(), ext.begin() + 1, ext.end());
            if (piece) {
                p.push_back(proto), p.push_back(0);
                put16(p, static_cast<uint32_t>(offset | more));
                put32(p, ident);
            }
        }
        p.insert(p.end(), l4.begin(), l4.end());
        return p;
    }
    Packet4or6 piece(size_t from, size_t to, uint32_t id) const {
        Packet4or6 q = *this;
        q.l4.assign(l4.begin() + static_cast<long>(from), l4.begin() + static_cast<long>(to));
        q.offset = from, q.more = to < l4.size(), q.ident = id;
        return q;
    }
};
using Pkt = Packet4or6;

constexpr uint8_t kFin = 1, kSyn = 2, kRst = 4, kAck = 16;

void sum(Pkt& p, size_t at) {
    p.l4[at] = p.l4[at + 1] = 0;
    csum_store(p.l4.data() + at, csum_end(csum_add(p.proto == kProtoIcmp ? 0 : csum_pseudo(p.src, p.dst, p.proto, p.l4.size()), p.l4.data(), p.l4.size())));
}

Pkt tcp(const char* src, uint16_t sport, const char* dst, uint16_t dport, uint8_t flags, uint32_t seq, uint32_t ack, size_t data = 0, uint32_t window = 1000, int scale = -1) {
    Pkt p{ip(src), ip(dst), kProtoTcp, 64, {}, 0, 0, false, {}};
    put16(p.l4, sport), put16(p.l4, dport), put32(p.l4, seq), put32(p.l4, ack);
    p.l4.push_back(scale >= 0 ? 0x60 : 0x50), p.l4.push_back(flags);
    put16(p.l4, window), put32(p.l4, 0);
    if (scale >= 0) p.l4.insert(p.l4.end(), {1, 3, 3, static_cast<uint8_t>(scale)});
    p.l4.resize(p.l4.size() + data);
    sum(p, 16);
    return p;
}

Pkt udp(const char* src, uint16_t sport, const char* dst, uint16_t dport, size_t data = 10) {
    Pkt p{ip(src), ip(dst), kProtoUdp, 64, {}, 0, 0, false, {}};
    put16(p.l4, sport), put16(p.l4, dport), put16(p.l4, static_cast<uint32_t>(8 + data)), put16(p.l4, 0);
    for (size_t i = 0; i < data; ++i) p.l4.push_back(static_cast<uint8_t>(i));
    sum(p, 6);
    return p;
}

Pkt icmp(const char* src, const char* dst, uint8_t type, uint8_t code, uint32_t rest, const Bytes& data = Bytes(8)) {
    Pkt p{ip(src), ip(dst), kProtoIcmp, 64, {type, code, 0, 0}, 0, 0, false, {}};
    if (!p.src.v4()) p.proto = kProtoIcmp6;
    put32(p.l4, rest);
    p.l4.insert(p.l4.end(), data.begin(), data.end());
    sum(p, 2);
    return p;
}

Pkt echo(const char* src, const char* dst, uint16_t id, bool reply = false) {
    const bool v4 = ip(src).v4();
    return icmp(src, dst, v4 ? reply ? 0 : 8 : reply ? 129 : 128, 0, static_cast<uint32_t>(id) << 16 | 1);
}

// Hands it over in memory of its exact size. True if it was forwarded, delivered or an echo that was answered.
bool arrives(Iface* ifc, const Bytes& wire, bool group = false) {
    g_sent.clear(), g_delivered.clear();
    g_resets = 0;
    auto* p = static_cast<uint8_t*>(::malloc(wire.size() ? wire.size() : 1));
    if (!wire.empty()) memcpy(p, wire.data(), wire.size());
    ip_input(ifc, p, wire.size(), group);
    ::free(p);
    const bool relayed = !g_sent.empty() && g_sent[0].pkt.size() == wire.size() && !g_sent[0].pkt.empty() &&
                         !memcmp(g_sent[0].pkt.data() + (wire[0] >> 4 == 4 ? 12 : 8), wire.data() + (wire[0] >> 4 == 4 ? 12 : 8), 8);
    const bool echoed = !g_sent.empty() && (wire[0] >> 4 == 4 ? g_sent[0].pkt[9] == kProtoIcmp && !g_sent[0].pkt[20] : g_sent[0].pkt[6] == kProtoIcmp6 && g_sent[0].pkt[40] == 129);
    return relayed || echoed || !g_delivered.empty();
}
bool lan(const Pkt& p) { return arrives(g_lan, p.wire()); }
bool wan(const Pkt& p) { return arrives(g_wan, p.wire()); }

bool leaves(const Pkt& p) {
    g_sent.clear(), g_delivered.clear();
    g_resets = 0;
    Hop hop;
    if (!route_find(p.dst, p.src, nullptr, &hop)) return false;
    memcpy(tx_l4(p.src.v4()), p.l4.data(), p.l4.size());
    return ip_output(hop, p.dst, p.proto, p.l4.size());
}

std::string text() {
    Text t;
    fw_text(t);
    return std::string(t.v.data(), t.v.size());
}
std::string connections() {
    Text t;
    fw_connections(t);
    return std::string(t.v.data() ? t.v.data() : "", t.v.size());
}
std::string g_why;
bool load(const std::string& s) {
    Text why;
    const bool ok = fw_load(s.data(), s.size(), why) == abi::kErrOk;
    g_why.assign(why.v.data() ? why.v.data() : "", why.v.size());
    return ok;
}
bool has(const std::string& s, const char* part) { return s.find(part) != std::string::npos; }
void flush() { CHECK(load("\n") && !g_firewall); }
void pass_time(uint32_t ms) {
    g_now += ms;
    fw_timers();
    ip_timers();
}

// --- Tests ---

constexpr char kSet[] =
    "# a router\n"
    "policy in drop\n"
    "policy forward drop\n"
    "\n"
    "in accept state established,related   # comment\n"
    "in accept iif eth0 proto tcp from 10.1.0.0/16 dport 22 state new\n"
    "in accept proto icmp type 8\n"
    "in reject proto tcp dport 113\n"
    "forward drop state invalid\n"
    "forward accept state established,related\n"
    "forward accept iif eth0 oif eth1 from fd01::/16 state new\n"
    "forward accept proto udp to 10.2.0.7 sport 1000-2000 dport 53\n"
    "out drop oif wg0 proto 47\n";

std::string without_counts(const std::string& s) {
    std::string out;
    for (size_t at = 0; at < s.size();) {
        size_t e = s.find('\n', at);
        std::string line = s.substr(at, e - at);
        out += line.substr(0, line.find(" #")) + "\n";
        at = e + 1;
    }
    return out;
}

void test_hash() { // the vectors of the reference implementation
    const uint64_t key[2] = {0x0706050403020100u, 0x0F0E0D0C0B0A0908u}, word = key[0];
    CHECK((crypto::siphash<2, 4>(key, &word, 0) == 0x726FDB47DD0E0E31u) && (crypto::siphash<2, 4>(key, &word, 1) == 0x93F5F5799A932462u));
}

void test_parser() {
    CHECK(!g_firewall);
    CHECK(load(kSet) && g_firewall && g_why.empty());
    const std::string first = text();
    CHECK(has(first, "in accept iif eth0 proto tcp from 10.1.0.0/16 dport 22 state new # 0 packets 0 bytes\n"));
    CHECK(has(first, "policy out accept # 0"));
    CHECK(has(first, "forward accept proto udp to 10.2.0.7/32 sport 1000-2000 dport 53 #"));
    CHECK(load(first) && text() == first); // what is shown can be loaded
    const struct { const char *line, *why; } bad[] = {
        {"in accept port 22", "unknown word \"port\""}, {"input accept", "unknown chain \"input\""}, {"in allow", "unknown action \"allow\""},
        {"in", "no action after \"in\""}, {"in accept proto", "no value after \"proto\""}, {"in accept proto tcq", "unknown protocol \"tcq\""},
        {"in accept proto 256", "unknown protocol"}, {"in accept dport 22", "ports need proto"}, {"in accept proto icmp dport 1", "ports need proto"},
        {"in accept proto tcp dport 65536", "no port or range"}, {"in accept proto tcp dport 5-4", "no port or range"}, {"in accept proto tcp dport 5-", "no port or range"},
        {"in accept proto tcp dport -5", "no port or range"}, {"in accept type 8", "a type needs proto"}, {"in accept proto icmp type 256", "no ICMP type"},
        {"in accept from 10.0.0.0/33", "no address"}, {"in accept from 10.0.0", "no address"}, {"in accept to fd00::/129", "no address"},
        {"in accept from 10.0.0.1 to fd00::1", "IPv4 and IPv6"}, {"in accept proto icmp6 from 10.0.0.1", "IPv4 and IPv6"},
        {"in accept oif eth0", "have no oif"}, {"out accept iif eth0", "have no iif"}, {"in accept iif abcdefghijklmnop", "no interface name"},
        {"in accept state new,old", "unknown state \"old\""}, {"in accept state new,", "unknown state \"\""}, {"in accept from 1.1.1.1 from 1.1.1.2", "a second address"},
        {"in accept proto tcp proto udp", "a second protocol"}, {"policy in reject", "a policy is accept or drop"}, {"policy", "no chain after"},
        {"policy in accept now", "unexpected \"now\""}, {"in accept proto tcp dport 1 dport 2", "a second port"}, {"in accept state new state new", "a second state"},
    };
    for (const auto& b : bad) {
        const bool refused = !load("in drop\n# two\n" + std::string(b.line) + "\nout drop\n");
        CHECK(refused && has(g_why, "line 3: ") && has(g_why, b.why));
        if (!has(g_why, b.why)) printf("  %s: %s", b.line, g_why.c_str());
    }
    CHECK(!load("policy in drop\npolicy in drop\n") && has(g_why, "line 2: a second policy"));
    CHECK(!load("in accept\nin accept proto tcp dport 2") && has(g_why, "line 2: does not end"));
    CHECK(!load("") && text() == first);
    CHECK(load("policy in accept\n") && !g_firewall); // nothing to filter
    CHECK(load("in accept from 10.9.8.7/8 to 0.0.0.0/0\nin drop from ::/0\n") && has(text(), "in accept from 10.0.0.0/8 to 0.0.0.0/0 #") && has(text(), "from ::/0"));
    flush();
}

void test_parser_fuzz() {
    static const char* const words[] = {"in", "out", "forward", "policy", "accept", "drop", "reject", "iif", "oif", "eth0", "proto", "tcp", "udp", "icmp", "icmp6",
        "47", "from", "to", "10.0.0.0/8", "fd00::/8", "::", "1.2.3.4", "sport", "dport", "22", "1-65535", "type", "8", "state", "new", "established,related", "invalid", "#", "\n", "\n", "\"", "\0"};
    CHECK(load(kSet));
    std::string valid = without_counts(text());
    size_t taken = 0, same = 0, wrong = 0;
    for (int round = 0; round < 60000; ++round) {
        std::string s;
        if (round % 3 == 0) {
            for (size_t n = g_rng() % 40; n--;) s += words[g_rng() % (sizeof(words) / sizeof(*words))], s += ' ';
        } else if (round % 3 == 1) {
            s = kSet;
            for (size_t n = 1 + g_rng() % 4; n--;) s[g_rng() % s.size()] = static_cast<char>(g_rng());
        } else {
            static const char* const chains[] = {"in", "out", "forward"};
            static const char* const actions[] = {"accept", "drop", "reject"};
            static const char* const matches[] = {" proto tcp dport 22", " proto udp sport 1-9", " from 10.0.0.0/8", " to fd00::/8", " state new", " proto icmp type 8", " proto 47"};
            for (size_t n = g_rng() % 6; n--;) s += std::string(chains[g_rng() % 3]) + " " + actions[g_rng() % 3] + matches[g_rng() % 7] + (g_rng() % 4 ? "" : matches[g_rng() % 7]) + "\n";
        }
        s += '\n';
        if (load(s)) {
            ++taken;
            const std::string now = without_counts(text());
            if (!load(now) || without_counts(text()) != now) ++wrong;
            valid = now;
        } else if (without_counts(text()) == valid && has(g_why, "line ")) {
            ++same;
        } else {
            ++wrong;
        }
        valid = without_counts(text());
    }
    printf("  parser: %zu rule sets taken, %zu refused without a change\n", taken, same);
    CHECK(!wrong && taken > 1000 && same > 1000);
    flush();
}

void test_matching() {
    struct Case { const char* rule; Pkt p; bool hit; };
    const Case cases[] = {
        {"in drop proto tcp dport 22", tcp("10.1.0.2", 1000, "10.1.0.1", 22, kSyn, 1, 0), true},
        {"in drop proto tcp dport 22", tcp("10.1.0.2", 1000, "10.1.0.1", 23, kSyn, 1, 0), false},
        {"in drop proto tcp dport 20-22", tcp("fd01::2", 1000, "fd01::1", 20, kSyn, 1, 0), true},
        {"in drop proto tcp sport 1000", tcp("10.1.0.2", 1000, "10.1.0.1", 23, kSyn, 1, 0), true},
        {"in drop proto udp", tcp("10.1.0.2", 1000, "10.1.0.1", 23, kSyn, 1, 0), false},
        {"in drop proto udp dport 53", udp("10.1.0.2", 1000, "10.1.0.1", 53), true},
        {"in drop from 10.1.0.0/31", udp("10.1.0.2", 1000, "10.1.0.1", 53), false},
        {"in drop from 10.1.0.0/30", udp("10.1.0.2", 1000, "10.1.0.1", 53), true},
        {"in drop from 0.0.0.0/0", udp("10.1.0.2", 1000, "10.1.0.1", 53), true},
        {"in drop from ::/0", udp("10.1.0.2", 1000, "10.1.0.1", 53), false},
        {"in drop from 0.0.0.0/0", udp("fd01::2", 1000, "fd01::1", 53), false},
        {"in drop from ::/0", udp("fd01::2", 1000, "fd01::1", 53), true},
        {"in drop to fd01::1", udp("fd01::2", 1000, "fd01::1", 53), true},
        {"in drop to fd01::/127", udp("fd01::2", 1000, "fd02::1", 53), false},
        {"in drop proto icmp type 8", echo("10.1.0.2", "10.1.0.1", 7), true},
        {"in drop proto icmp type 0", echo("10.1.0.2", "10.1.0.1", 7), false},
        {"in drop proto icmp6 type 128", echo("fd01::2", "fd01::1", 7), true},
        {"in drop iif eth0", echo("10.1.0.2", "10.1.0.1", 7), true},
        {"in drop iif eth1", echo("10.1.0.2", "10.1.0.1", 7), false},
        {"in drop iif eth", echo("10.1.0.2", "10.1.0.1", 7), false},
        {"forward drop iif eth0 oif eth1", udp("10.1.0.2", 1, "10.2.0.2", 2), true},
        {"forward drop iif eth1", udp("10.1.0.2", 1, "10.2.0.2", 2), false},
        {"forward drop oif wg0", udp("10.1.0.2", 1, "10.9.0.2", 2), true},
        {"in drop", udp("10.1.0.2", 1, "10.2.0.2", 2), false},
        {"forward drop", udp("10.1.0.2", 1, "10.1.0.1", 2), false},
    };
    for (const Case& c : cases) {
        CHECK(load(std::string(c.rule) + "\n"));
        const bool passed = lan(c.p);
        CHECK(passed == !c.hit);
        if (passed == c.hit) printf("  %s\n", c.rule);
        CHECK(has(text(), c.hit ? "# 1 packets" : "drop"));
    }
    // The first rule that matches decides, and counts.
    CHECK(load("in accept proto udp dport 5\nin drop proto udp\nin accept\n"));
    CHECK(lan(udp("10.1.0.2", 1, "10.1.0.1", 5, 100)) && !lan(udp("10.1.0.2", 1, "10.1.0.1", 6)) && lan(echo("10.1.0.2", "10.1.0.1", 1)));
    CHECK(has(text(), "in accept proto udp dport 5 # 1 packets 128 bytes") && has(text(), "in drop proto udp # 1 packets 38 bytes"));
    // Tunnels are interfaces like others, and the loopback is free.
    CHECK(load("policy in drop\npolicy out drop\nin accept iif wg0\nout accept oif wg0\n"));
    CHECK(arrives(g_tunnel, udp("10.9.0.2", 1, "10.9.0.1", 2).wire()) && !lan(udp("10.9.0.2", 1, "10.9.0.1", 2)));
    CHECK(leaves(udp("10.9.0.1", 1, "10.9.0.2", 2)) && !leaves(udp("10.1.0.1", 1, "10.1.0.2", 2)));
    CHECK(arrives(g_ifaces[0], udp("127.0.0.1", 1, "127.0.0.1", 2).wire()) && leaves(udp("127.0.0.1", 1, "127.0.0.1", 2)));
    flush();
    CHECK(lan(udp("10.1.0.2", 1, "10.1.0.1", 5)) && connections().empty());
}

void test_reject() {
    CHECK(load("in reject\nforward reject\nout reject\n"));
    CHECK(!lan(tcp("10.1.0.2", 1000, "10.1.0.1", 22, kSyn, 1, 0)) && g_resets == 1 && g_sent.empty());
    CHECK(!lan(udp("10.1.0.2", 1000, "10.1.0.1", 22)) && !g_resets && g_sent.size() == 1);
    CHECK(g_sent.size() == 1 && g_sent[0].pkt[9] == kProtoIcmp && g_sent[0].pkt[20] == 3 && g_sent[0].pkt[21] == 3);
    CHECK(!lan(udp("fd01::2", 1000, "fd02::2", 22)) && g_sent.size() == 1 && g_sent[0].pkt[40] == 1 && g_sent[0].pkt[41] == 4);
    CHECK(!lan(echo("fd01::2", "fd02::2", 22)) && g_sent.size() == 1 && g_sent[0].pkt[40] == 1 && g_sent[0].pkt[41] == 1);
    CHECK(!lan(icmp("10.1.0.2", "10.1.0.1", 3, 3, 0, udp("10.1.0.1", 1, "10.1.0.2", 2).wire())) && g_sent.empty()); // nothing about an error
    // Our own sender hears it over the loopback, with the header that it sent.
    CHECK(!leaves(udp("10.1.0.1", 1234, "10.1.0.2", 2, 600)) && g_sent.size() == 1 && g_sent[0].ifc == g_ifaces[0]);
    CHECK(g_sent.size() == 1 && g_sent[0].pkt[20] == 3 && rd_be16(g_sent[0].pkt.data() + 48) == 1234 && rd_be16(g_sent[0].pkt.data() + 30) == 628);
    CHECK(!leaves(tcp("fd01::1", 1234, "fd01::2", 2, kSyn, 1, 0)) && g_resets == 1);
    flush();
}

constexpr char kStateful[] =
    "policy in drop\npolicy forward drop\n"
    "in accept state established,related\nin accept state new proto tcp dport 22\nin accept state new proto udp dport 53\nin accept state new proto icmp\nin accept state new proto icmp6\n"
    "forward drop state invalid\nforward accept state established,related\nforward accept iif eth0 state new\n";

void test_tcp(const char* a, const char* b) {
    pass_time(100000000);
    CHECK(load(kStateful));
    const uint32_t x = 0xFFFFFF00u, y = 5000; // the sequence numbers of a wrap around
    CHECK(!wan(tcp(b, 80, a, 4000, kSyn, 1, 0)));
    CHECK(!wan(tcp(b, 80, a, 4000, kSyn | kAck, y, x + 1)));
    CHECK(!lan(tcp(a, 4000, b, 80, kAck, x, y))); // no connection
    CHECK(connections().empty());
    CHECK(lan(tcp(a, 4000, b, 80, kSyn, x, 0, 0, 1000, 7)));
    CHECK(has(connections(), "port 4000 to ") && has(connections(), " port 80 opening expires 30\n"));
    CHECK(!wan(tcp(b, 80, a, 4001, kSyn | kAck, y, x + 1)));
    CHECK(!wan(tcp(b, 80, a, 4000, kSyn | kAck, y, x + 2))); // acknowledges what was not sent
    CHECK(wan(tcp(b, 80, a, 4000, kSyn | kAck, y, x + 1, 0, 2000, 3)));
    CHECK(has(connections(), "opening"));
    CHECK(lan(tcp(a, 4000, b, 80, kAck, x + 1, y + 1, 0, 100)));
    CHECK(has(connections(), " open expires 86400\n"));
    CHECK(lan(tcp(a, 4000, b, 80, kAck, x + 1, y + 1, 1400, 100)));
    CHECK(wan(tcp(b, 80, a, 4000, kAck, y + 1, x + 1401, 1400, 250)));
    CHECK(wan(tcp(b, 80, a, 4000, kAck, y + 1 + 12800 - 1400, x + 1401, 1400))); // up to the scaled window
    CHECK(!wan(tcp(b, 80, a, 4000, kAck, y + 1 + 12801, x + 1401, 1400)));
    CHECK(!wan(tcp(b, 80, a, 4000, kAck, y + 1, x + 1402)));
    CHECK(!wan(tcp(b, 80, a, 4000, kRst, y + 1000000, 0)) && has(connections(), " open "));
    CHECK(wan(tcp(b, 80, a, 4000, kRst, y + 1, 0)) && has(connections(), " open ")); // in the window, but not at its place
    CHECK(!wan(tcp(b, 80, a, 4000, kSyn | kFin | kAck, y + 12801, x + 1401)));
    CHECK(!wan(tcp(b, 80, a, 4000, 0, y + 12801, 0)));
    CHECK(lan(tcp(a, 4000, b, 80, kAck, x + 1401, y + 12801, 0, 100)) && wan(tcp(b, 80, a, 4000, kAck, y + 12800, x + 1401))); // keepalive
    // Rules that are replaced leave connections alone; with fewer rights only new ones suffer.
    CHECK(load("policy forward drop\nforward accept state established\n"));
    CHECK(lan(tcp(a, 4000, b, 80, kAck, x + 1401, y + 12801, 10, 100)) && !lan(tcp(a, 4009, b, 80, kSyn, x, 0)));
    CHECK(load(kStateful));
    CHECK(lan(tcp(a, 4000, b, 80, kAck | kFin, x + 1411, y + 12801, 0, 100)) && has(connections(), "half-closed expires 300\n"));
    CHECK(wan(tcp(b, 80, a, 4000, kAck, y + 12801, x + 1412, 500)) && has(connections(), "half-closed"));
    CHECK(wan(tcp(b, 80, a, 4000, kAck | kFin, y + 13301, x + 1412)) && has(connections(), " closing expires 60\n"));
    CHECK(lan(tcp(a, 4000, b, 80, kAck, x + 1412, y + 13302)));
    CHECK(lan(tcp(a, 4000, b, 80, kSyn, 77, 0)) && has(connections(), "opening")); // the same ports again
    CHECK(wan(tcp(b, 80, a, 4000, kRst | kAck, 0, 78)) && has(connections(), "closing"));
    pass_time(60001);
    CHECK(connections().empty());

    // Without window scaling on one side there is none on the other.
    CHECK(lan(tcp(a, 5000, b, 80, kSyn, 100, 0, 0, 1000, 7)) && wan(tcp(b, 80, a, 5000, kSyn | kAck, 200, 101, 0, 1000)));
    CHECK(lan(tcp(a, 5000, b, 80, kAck, 101, 201, 0, 1000)) && wan(tcp(b, 80, a, 5000, kAck, 1201, 101, 5)) && !wan(tcp(b, 80, a, 5000, kAck, 1207, 101, 5)));
    CHECK(lan(tcp(a, 5000, b, 80, kAck, 101, 1206, 0, 1000)));
    // One end forgets the connection and asks with the same ports: it gets through, and so do the answers.
    CHECK(lan(tcp(a, 5000, b, 80, kSyn, 900000000, 0, 0, 1000, 7)));
    CHECK(wan(tcp(b, 80, a, 5000, kAck, 1206, 101)));             // from the old connection
    CHECK(lan(tcp(a, 5000, b, 80, kRst, 101, 0)));
    CHECK(lan(tcp(a, 5000, b, 80, kSyn, 900000000, 0, 0, 1000, 7)));
    CHECK(wan(tcp(b, 80, a, 5000, kSyn | kAck, 700000000, 900000001, 0, 1000, 7)) && lan(tcp(a, 5000, b, 80, kAck, 900000001, 700000001)));
    CHECK(wan(tcp(b, 80, a, 5000, kAck, 700000001, 900000001, 1000)));
    pass_time(86400001);
    CHECK(connections().empty());

    // Unanswered attempts end after 30 s, also when only the last step is missing.
    CHECK(lan(tcp(a, 6000, b, 80, kSyn, 100, 0)) && lan(tcp(a, 6000, b, 80, kSyn, 100, 0)) && lan(tcp(a, 6001, b, 80, kSyn, 100, 0)));
    CHECK(wan(tcp(b, 80, a, 6001, kSyn | kAck, 200, 101)));
    pass_time(29000);
    CHECK(has(connections(), "6000") && has(connections(), "6001"));
    pass_time(1001);
    CHECK(connections().empty() && !wan(tcp(b, 80, a, 6000, kSyn | kAck, 200, 101)));
    flush();
}

void test_local() {
    pass_time(100000000);
    CHECK(load(kStateful));
    CHECK(lan(tcp("10.1.0.2", 9, "10.1.0.1", 22, kSyn, 1, 0)) && !lan(tcp("10.1.0.2", 9, "10.1.0.1", 23, kSyn, 1, 0)));
    CHECK(leaves(tcp("10.1.0.1", 22, "10.1.0.2", 9, kSyn | kAck, 1, 2)) && lan(tcp("10.1.0.2", 9, "10.1.0.1", 22, kAck, 2, 2)));
    CHECK(leaves(udp("fd01::1", 9, "fd01::2", 53)) && lan(udp("fd01::2", 53, "fd01::1", 9)) && !lan(udp("fd01::2", 54, "fd01::1", 9)));
    // A connection older than the rules is taken over if our TCP knows it.
    CHECK(!lan(tcp("10.1.0.2", 80, "10.1.0.1", 7, kAck, 1, 1, 10)));
    g_known = true;
    CHECK(lan(tcp("10.1.0.2", 80, "10.1.0.1", 7, kAck, 1, 1, 10)));
    g_known = false;
    CHECK(lan(tcp("10.1.0.2", 80, "10.1.0.1", 7, kAck, 90000000, 1, 10)) && !lan(tcp("10.1.0.2", 80, "10.1.0.1", 8, kAck, 1, 1, 10)));
    // Large segments are counted by their whole length even if only the header is at hand.
    const uint8_t data[4000]{};
    const Pkt big = tcp("10.1.0.1", 22, "10.1.0.2", 9, kAck, 2, 2);
    Hop hop;
    CHECK(route_find(big.dst, big.src, nullptr, &hop));
    hop.ifc->mtu4 = 9000;
    CHECK(ip_output_iov(hop, big.dst, kProtoTcp, big.l4.data(), 20, data, 900, data, 100) && lan(tcp("10.1.0.2", 9, "10.1.0.1", 22, kAck, 2, 1002)) &&
          !lan(tcp("10.1.0.2", 9, "10.1.0.1", 22, kAck, 2, 1003)));
    hop.ifc->mtu4 = 1500;
    // Our control traffic does not depend on the rules, but only from the link.
    CHECK(load("policy in drop\npolicy out drop\npolicy forward drop\n"));
    Pkt ns = icmp("fd01::2", "fd01::1", 135, 0, 0, Bytes(16));
    CHECK(!lan(ns));
    ns.ttl = 255;
    CHECK(lan(ns));
    ns = icmp("fd01::2", "fd01::1", 137, 0, 0, Bytes(32)), ns.ttl = 255;
    CHECK(!lan(ns)); // a redirect
    CHECK(!arrives(g_tunnel, ns.wire()));
    Pkt offer = udp("10.1.0.2", 67, "10.1.0.1", 68, 300);
    CHECK(lan(offer) && g_delivered[0].empty());
    CHECK(!lan(udp("10.1.0.2", 67, "10.1.0.1", 69)));
    hop.control = true;
    memcpy(tx_l4(true), offer.l4.data(), offer.l4.size());
    CHECK(ip_output(hop, big.dst, kProtoUdp, offer.l4.size()) && !leaves(udp("10.1.0.1", 68, "10.1.0.2", 67)));
    flush();
}

void test_datagrams(const char* a, const char* b) {
    pass_time(100000000);
    CHECK(load(kStateful));
    CHECK(!wan(udp(b, 53, a, 4000)) && lan(udp(a, 4000, b, 53)) && has(connections(), "unanswered expires 30\n"));
    // An identical tuple arriving through a different VLAN is a new flow.
    g_wan->vlan_zone = 1;
    CHECK(!wan(udp(b, 53, a, 4000)));
    CHECK(lan(udp(a, 4000, b, 53)) && wan(udp(b, 53, a, 4000)));
    g_wan->vlan_zone = 2;
    CHECK(!wan(udp(b, 53, a, 4000)));
    g_wan->vlan_zone = 0;
    CHECK(!wan(udp(b, 54, a, 4000)) && wan(udp(b, 53, a, 4000)) && has(connections(), " answered expires 180\n"));
    pass_time(179000);
    CHECK(lan(udp(a, 4000, b, 53)));
    pass_time(179000);
    CHECK(wan(udp(b, 53, a, 4000)));
    pass_time(180001);
    CHECK(connections().empty() && !wan(udp(b, 53, a, 4000)));
    CHECK(!wan(echo(b, a, 7, true)) && lan(echo(a, b, 7)) && !wan(echo(b, a, 8, true)) && !wan(echo(b, a, 7)) && wan(echo(b, a, 7, true)));
    CHECK(has(connections(), " id 7 answered expires 60\n") && !lan(echo(a, b, 9, true)));
    Pkt gre{ip(a), ip(b), 47, 64, Bytes(20), 0, 0, false, {}}, back = gre;
    std::swap(back.src, back.dst);
    CHECK(!wan(back) && lan(gre) && wan(back) && has(connections(), "47 "));

    // Errors belong to the connection of the packet they quote.
    const bool v4 = ip(a).v4();
    const uint8_t type = v4 ? 3 : 1;
    const char* const router = v4 ? "10.2.0.99" : "fd02::99";
    CHECK(lan(udp(a, 4000, b, 33434)));
    const Pkt sent = udp(a, 4000, b, 33434);
    Bytes quote = sent.wire();
    CHECK(wan(icmp(router, a, type, 3, 0, quote)));
    CHECK(!wan(icmp(router, a, type, 3, 0, udp(a, 4000, b, 33435).wire())));
    CHECK(!wan(icmp(router, v4 ? "10.1.0.3" : "fd01::3", type, 3, 0, quote))); // to someone else
    CHECK(!wan(icmp(router, a, v4 ? 5 : 137, 3, 0, quote)));
    Bytes brief(quote.begin(), quote.begin() + (v4 ? 28 : 48));
    CHECK(wan(icmp(router, a, v4 ? 11 : 3, 0, 0, brief)));
    brief.pop_back();
    CHECK(!wan(icmp(router, a, v4 ? 11 : 3, 0, 0, brief)));
    CHECK(!wan(icmp(router, a, type, 3, 0, sent.piece(8, 16, 5).wire())));
    CHECK(lan(echo(a, b, 77)) && wan(icmp(router, a, type, 3, 0, echo(a, b, 77).wire())) && !wan(icmp(router, a, type, 3, 0, echo(a, b, 78).wire())));
    CHECK(lan(tcp(a, 1, b, 2, kSyn, 1, 0)) && wan(icmp(router, a, type, 3, 0, tcp(a, 1, b, 2, kSyn, 1, 0).wire())));
    flush();
}

void test_fragments(const char* a, const char* b, const char* us) {
    pass_time(100000000);
    const bool v4 = ip(a).v4();
    CHECK(load("forward drop proto udp dport 53\nforward drop proto tcp dport 23\nin drop proto udp dport 53\nin drop proto tcp dport 23\n"));
    const Pkt good = udp(a, 9, b, 54, 3000), bad = udp(a, 9, b, 53, 3000);
    CHECK(lan(good.piece(0, 1400, 1)) && lan(good.piece(1400, 2800, 1)) && lan(good.piece(2800, 3008, 1)));
    g_lan->vlan_zone = 1;
    CHECK(!lan(good.piece(1400, 2800, 1))); // no first fragment on this VLAN
    g_lan->vlan_zone = 0;
    CHECK(!lan(bad.piece(0, 1400, 2)) && !lan(bad.piece(1400, 2800, 2)) && !lan(bad.piece(2800, 3008, 2)));
    // The others wait for the first and follow it, or go with it.
    CHECK(!lan(good.piece(2800, 3008, 3)) && !lan(good.piece(1400, 2800, 3)) && lan(good.piece(0, 1400, 3)) && g_sent.size() == 3);
    CHECK(!lan(bad.piece(2800, 3008, 4)) && !lan(bad.piece(1400, 2800, 4)) && !lan(bad.piece(0, 1400, 4)) && g_sent.empty());
    // A first fragment has to hold the header, and no other may lie on it.
    const Pkt shell = tcp(a, 9, b, 23, kSyn, 1, 0, 100), web = tcp(a, 9, b, 80, kSyn, 1, 0, 100);
    CHECK(!lan(shell.piece(0, 8, 5)) && !lan(web.piece(0, 8, 6)) && !lan(web.piece(8, 120, 6)));
    CHECK(lan(web.piece(0, 24, 7)) && !lan(shell.piece(8, 120, 7)) && !lan(shell.piece(16, 120, 7)) && lan(web.piece(24, 120, 7)));
    CHECK(!lan(shell.piece(0, 24, 7)) && !lan(shell.piece(24, 120, 7))); // a second first one decides anew
    pass_time(31000);
    CHECK(!lan(good.piece(1400, 2800, 1)) && g_sent.empty()); // forgotten
    if (!v4) { // the first of a pair names another protocol than the later one
        Pkt later = good.piece(1400, 2800, 8);
        later.proto = kProtoTcp;
        CHECK(lan(good.piece(0, 1400, 8)) && lan(later));
    }
    // Our own are put together first; no error tells about those that nobody has decided on.
    Pkt mine = udp(a, 9, us, 54, 3000), port53 = udp(a, 9, us, 53, 3000);
    CHECK(!lan(mine.piece(1400, 3008, 9)) && lan(mine.piece(0, 1400, 9)) && g_delivered[0].size() == 3009);
    CHECK(!lan(port53.piece(1400, 3008, 10)) && !lan(port53.piece(0, 1400, 10)));
    const Pkt own_shell = tcp(a, 9, us, 23, kSyn, 1, 0, 100);
    CHECK(!lan(own_shell.piece(0, 8, 11)) && !lan(own_shell.piece(8, 120, 11)));
    CHECK(!lan(mine.piece(0, 1400, 12)));
    g_sent.clear();
    pass_time(31000);
    CHECK(g_sent.empty());
    // Connections: a fragmented datagram and its fragmented answer
    CHECK(load(kStateful));
    const Pkt answer = udp(b, 54, a, 9, 3000);
    CHECK(!wan(answer.piece(0, 1400, 1)) && !wan(answer.piece(1400, 3008, 1)));
    CHECK(lan(good.piece(0, 1400, 13)) && lan(good.piece(1400, 2800, 13)) && wan(answer.piece(0, 1400, 2)) && wan(answer.piece(1400, 2800, 2)));
    const Pkt syn = tcp(a, 9, b, 80, kSyn, 1, 0), reply = tcp(b, 80, a, 9, kSyn | kAck, 1, 2), data = tcp(a, 9, b, 80, kAck, 2, 2, 3000);
    CHECK(lan(syn) && wan(reply) && lan(data.piece(0, 1400, 14)) && lan(data.piece(1400, 2800, 14)) && wan(tcp(b, 80, a, 9, kAck, 2, 3002)));
    // New rules count at once for what is still to come.
    CHECK(lan(good.piece(0, 1400, 15)) && load("policy forward drop\n") && !lan(good.piece(1400, 3008, 15)));
    flush();
}

Bytes ext(std::initializer_list<uint8_t> types, uint8_t last) { // options headers of 8 and 16 bytes in turn
    Bytes e;
    std::vector<uint8_t> t(types);
    e.push_back(t[0]);
    for (size_t i = 0; i < t.size(); ++i) {
        e.push_back(i + 1 < t.size() ? t[i + 1] : last);
        const uint8_t more = i & 1;
        e.push_back(more);
        e.push_back(1), e.push_back(static_cast<uint8_t>(4 + 8 * more));
        e.resize(e.size() + 4 + 8u * more);
    }
    return e;
}

void test_extension_headers() {
    CHECK(load("forward drop proto tcp dport 23\nin drop proto tcp dport 23\n"));
    for (const char* to : {"fd02::2", "fd01::1"}) {
        Pkt bad = tcp("fd01::2", 9, to, 23, kSyn, 1, 0), good = tcp("fd01::2", 9, to, 24, kSyn, 1, 0);
        for (auto types : {std::initializer_list<uint8_t>{0}, {60}, {0, 60}, {0, 60, 60, 60}}) {
            bad.ext = good.ext = ext(types, kProtoTcp);
            CHECK(!lan(bad) && lan(good));
        }
        // An atomic fragment, and one within the options
        const Bytes atom{44, kProtoTcp, 0, 0, 0, 0, 0, 0, 9}, mix{0, 44, 0, 1, 4, 0, 0, 0, 0, kProtoTcp, 0, 0, 0, 0, 0, 0, 9};
        bad.ext = good.ext = atom;
        CHECK(!lan(bad) && lan(good));
        bad.ext = good.ext = mix;
        CHECK(!lan(bad) && lan(good));
        // The end of the headers is missing.
        Bytes cut = good.wire();
        cut.resize(40 + 16 + 12);
        cut[4] = 0, cut[5] = 28;
        CHECK(!arrives(g_lan, cut));
        bad.ext = Bytes{60, kProtoTcp, 200, 1, 4, 0, 0, 0, 0};
        CHECK(!lan(bad));
    }
    // Options in the fragmented part: both in the first fragment, or nothing passes.
    Pkt p{ip("fd01::2"), ip("fd02::2"), 60, 64, {}, 0, 0, false, {}};
    const Bytes options = ext({60}, kProtoTcp), syn = tcp("fd01::2", 9, "fd02::2", 23, kSyn, 1, 0, 100).l4;
    p.l4.assign(options.begin() + 1, options.end());
    p.l4.insert(p.l4.end(), syn.begin(), syn.end());
    CHECK(!lan(p.piece(0, 8, 1)) && !lan(p.piece(8, 128, 1)) && !lan(p.piece(0, 32, 2)) && !lan(p.piece(32, 128, 2)));
    p.l4[8 + 3] = 24;
    CHECK(!lan(p.piece(0, 8, 3)) && lan(p.piece(0, 32, 4)) && !lan(p.piece(24, 128, 4)) && lan(p.piece(32, 128, 4)));
    Pkt routed = tcp("fd01::2", 9, "fd02::2", 24, kSyn, 1, 0);
    routed.ext = Bytes{43, kProtoTcp, 0, 0, 1, 0, 0, 0, 0};
    CHECK(!lan(routed)); // a source route that is not at its end
    flush();
}

void test_memory() {
    pass_time(100000000);
    g_ram = 16u << 20; // the table may use 256 KiB
    CHECK(load(kStateful));
    const size_t before = g_heap;
    g_heap_most = g_heap;
    auto open = [](uint32_t i) {
        ++g_now;
        const auto port = static_cast<uint16_t>(1024 + i);
        return lan(tcp("10.1.0.2", port, "10.2.0.2", 80, kSyn, 1, 0)) && wan(tcp("10.2.0.2", 80, "10.1.0.2", port, kSyn | kAck, 1, 2)) && lan(tcp("10.1.0.2", port, "10.2.0.2", 80, kAck, 2, 2));
    };
    auto alive = [](uint32_t i) { return wan(tcp("10.2.0.2", 80, "10.1.0.2", static_cast<uint16_t>(1024 + i), kAck, 2, 2, 1)); };
    bool ok = true;
    for (uint32_t i = 0; i < 500; ++i) ok &= open(i);
    CHECK(ok);
    for (uint32_t i = 0; i < 100000; ++i) {
        Pkt p = tcp("10.1.0.2", static_cast<uint16_t>(g_rng()), "10.2.0.2", 81, kSyn, 1, 0);
        wr_be16(p.src.b + 14, static_cast<uint16_t>(g_rng() | 0x100u));
        ok &= lan(p);
    }
    CHECK(ok); // a flood of attempts evicts attempts only
    size_t left = 0;
    for (uint32_t i = 0; i < 500; ++i) left += alive(i);
    CHECK(left == 500);
    printf("  memory: %zu bytes at most of %llu, %s", g_heap_most - before, static_cast<unsigned long long>(g_ram / 64), text().substr(text().find("\n# ") + 3).c_str());
    CHECK(g_heap_most - before < g_ram / 64 + 65536);
    pass_time(30001);
    CHECK(alive(0));
    // More connections than fit: those silent for longest go.
    for (uint32_t i = 500; i < 6000; ++i) ok &= open(i), alive(0);
    CHECK(ok && alive(0) && alive(5999) && !alive(1));
    CHECK(g_heap_most - before < g_ram / 64 + 65536);
    // Fragments that wait for a first one that never comes
    const Pkt d = udp("10.1.0.2", 9, "10.2.0.2", 54, 3000);
    for (uint32_t i = 0; i < 5000; ++i) (void)lan(d.piece(1400, 2800, i));
    CHECK(alive(5999) && alive(0) && g_heap_most - before < g_ram / 64 + 65536);
    for (uint32_t i = 0; i < 5000; ++i) (void)lan(d.piece(1400 + i % 100 * 8, 2800, 1));
    CHECK(g_heap_most - before < g_ram / 64 + 65536);
    flush();
    CHECK(connections().empty() && g_heap <= before);
    g_ram = 256u << 20;
}

// A bulk transfer with loss, duplicates and reordering on both sides of the router: no packet of it may be invalid.
void test_transfer(uint32_t seed, int scale_a, int scale_b) {
    std::mt19937 r(seed);
    pass_time(100000000);
    CHECK(load("policy forward drop\nforward accept state new,established\n"));
    const uint32_t x = r(), y = r(), total = 600000, buffer = scale_a < 0 || scale_b < 0 ? 60000 : 200000;
    const uint32_t shift_a = scale_a >= 0 && scale_b >= 0 ? static_cast<uint32_t>(scale_a) : 0, shift_b = scale_a >= 0 && scale_b >= 0 ? static_cast<uint32_t>(scale_b) : 0;
    CHECK(lan(tcp("10.1.0.2", 1, "10.2.0.2", 2, kSyn, x, 0, 0, 65535, scale_a)) && wan(tcp("10.2.0.2", 2, "10.1.0.2", 1, kSyn | kAck, y, x + 1, 0, buffer < 65535 ? buffer : 65535, scale_b)) &&
          lan(tcp("10.1.0.2", 1, "10.2.0.2", 2, kAck, x + 1, y + 1, 0, 65535u >> shift_a)));
    struct Piece { uint32_t from, to; };
    std::vector<Piece> to_b;
    std::vector<std::pair<uint32_t, uint32_t>> to_a; // acknowledgement, window
    std::map<uint32_t, uint32_t> later;
    uint32_t una = 0, nxt = 0, limit = buffer < 65535 ? buffer : 65535, rcv = 0, unread = 0, refused = 0, packets = 0, stuck = 0;
    auto lost = [&] { return r() % 100 < 3; };
    while (una < total && ++packets < 200000) {
        const uint32_t before_una = una;
        for (int k = 0; k < 8 && nxt < total && nxt < limit; ++k) {
            const uint32_t n = std::min({1400u, total - nxt, limit - nxt});
            to_b.push_back({nxt, nxt + n});
            if (!(r() % 50)) to_b.push_back({nxt, nxt + n});
            nxt += n;
        }
        for (size_t k = 0; k < 6 && !to_b.empty(); ++k) {
            const size_t i = r() % 10 ? 0 : r() % to_b.size();
            const Piece s = to_b[i];
            to_b.erase(to_b.begin() + static_cast<long>(i));
            if (lost()) continue; // before the router
            refused += !lan(tcp("10.1.0.2", 1, "10.2.0.2", 2, kAck, x + 1 + s.from, y + 1, s.to - s.from, 65535u >> shift_a));
            if (lost()) continue; // behind it
            if (s.to > rcv && s.from < rcv + buffer) later[s.from] = std::max(later[s.from], s.to);
            for (auto it = later.begin(); it != later.end() && it->first <= rcv; it = later.erase(it)) if (it->second > rcv) unread += it->second - rcv, rcv = it->second;
            to_a.push_back({rcv, (buffer - std::min(unread, buffer)) >> shift_b});
        }
        if (r() % 3) unread = 0;
        for (size_t k = 0; k < 6 && !to_a.empty(); ++k) {
            const auto [ack, window] = to_a.front();
            to_a.erase(to_a.begin());
            if (lost()) continue;
            refused += !wan(tcp("10.2.0.2", 2, "10.1.0.2", 1, kAck, y + 1, x + 1 + ack, 0, window));
            if (lost()) continue;
            una = std::max(una, ack);
            limit = std::max(limit, ack + (window << shift_b));
        }
        stuck = una == before_una ? stuck + 1 : 0;
        if (stuck > 20) nxt = una, stuck = 0, to_a.push_back({rcv, buffer >> shift_b}), limit = std::max(limit, una + 1);
        ++g_now;
    }
    CHECK(una >= total && !refused);
    if (una < total || refused) printf("  seed %u: %u of %u, %u refused\n", seed, una, total, refused);
    flush();
}

// Broken packets of all kinds; the sanitizers watch.
void test_packet_fuzz() {
    CHECK(load(std::string(kStateful) + "forward reject\nin reject\n"));
    size_t passed = 0;
    std::vector<Bytes> base;
    for (const char* b : {"10.2.0.2", "10.1.0.1"}) {
        base.push_back(tcp("10.1.0.2", 1, b, 22, kSyn, 1, 0, 40, 1000, 5).wire());
        base.push_back(udp("10.1.0.2", 1, b, 53, 100).wire());
        base.push_back(udp("10.1.0.2", 1, b, 53, 100).piece(0, 48, 1).wire());
        base.push_back(udp("10.1.0.2", 1, b, 53, 100).piece(48, 108, 1).wire());
        base.push_back(icmp("10.1.0.2", b, 3, 3, 0, udp(b, 53, "10.1.0.2", 1).wire()).wire());
    }
    for (const char* b : {"fd02::2", "fd01::1"}) {
        Pkt p = tcp("fd01::2", 1, b, 22, kSyn, 1, 0, 40, 1000, 5);
        base.push_back(p.wire());
        p.ext = ext({0, 60, 60}, kProtoTcp);
        base.push_back(p.wire());
        base.push_back(udp("fd01::2", 1, b, 53, 100).piece(0, 48, 1).wire());
        base.push_back(udp("fd01::2", 1, b, 53, 100).piece(48, 108, 1).wire());
        p.src = ip(b), p.dst = ip("fd01::2");
        base.push_back(icmp("fd01::2", b, 1, 4, 0, p.wire()).wire());
    }
    for (int round = 0; round < 400000; ++round) {
        Bytes p = base[g_rng() % base.size()];
        const bool v4 = p[0] >> 4 == 4;
        for (size_t n = g_rng() % 4; n--;) {
            const size_t at = g_rng() % 3 ? (v4 ? 20 : 40) + g_rng() % 40 : g_rng() % p.size();
            if (at < p.size()) p[at] = static_cast<uint8_t>(g_rng());
        }
        if (!(g_rng() % 3)) {
            p.resize(g_rng() % (p.size() + 1));
            if (p.size() >= 40 && g_rng() % 8) wr_be16(p.data() + (v4 ? 2 : 4), static_cast<uint16_t>(p.size() - (v4 ? 0 : 40)));
        }
        if (v4 && p.size() >= 20) {
            const size_t hl = (p[0] & 15u) * 4u;
            p[10] = p[11] = 0;
            if (hl >= 20 && hl <= p.size()) csum_store(p.data() + 10, csum_end(csum_add(0, p.data(), hl)));
        }
        passed += arrives(g_lan, p);
        if (!(round % 1000)) pass_time(100);
    }
    printf("  packets: %zu of 400000 altered ones passed\n", passed);
    CHECK(passed > 10000);
    flush();
}

double cost(const std::vector<Bytes>& packets, int rounds) {
    g_quiet = true;
    double best = 1e9;
    for (int k = 0; k < 7; ++k) {
        const auto t = std::chrono::steady_clock::now();
        for (int i = 0; i < rounds; ++i)
            for (const Bytes& p : packets) ip_input(g_lan, p.data(), p.size(), false);
        const std::chrono::duration<double, std::nano> d = std::chrono::steady_clock::now() - t;
        best = std::min(best, d.count() / (rounds * static_cast<double>(packets.size())));
    }
    g_quiet = false;
    return best;
}

void bench() {
    constexpr int kFlows = 1000, kRounds = 300;
    for (const char* family : {"IPv4", "IPv6"}) {
        const bool v4 = family[3] == '4';
        const char *a = v4 ? "10.1.0.2" : "fd01::2", *b = v4 ? "10.2.0.2" : "fd02::2", *us = v4 ? "10.1.0.1" : "fd01::1";
        for (const bool local : {false, true}) {
            std::vector<Bytes> data;
            const char* to = local ? us : b;
            for (uint16_t i = 0; i < kFlows; ++i) data.push_back(tcp(a, static_cast<uint16_t>(1024 + i), to, 80, kAck, 2, 2, 0).wire());
            auto measure = [&](const char* name, const std::string& rules) {
                if (!load(rules)) printf("%s", g_why.c_str()), abort();
                for (uint16_t i = 0; i < kFlows; ++i) {
                    const auto port = static_cast<uint16_t>(1024 + i);
                    (void)lan(tcp(a, port, to, 80, kSyn, 1, 0));
                    if (local) (void)leaves(tcp(to, 80, a, port, kSyn | kAck, 1, 2));
                    else (void)wan(tcp(to, 80, a, port, kSyn | kAck, 1, 2));
                }
                printf("%s %-9s %-44s %6.1f ns per packet\n", family, local ? "delivered" : "forwarded", name, cost(data, kRounds));
            };
            measure("no rules", "\n");
            measure("1 rule without state", "in accept\nforward accept\n");
            std::string many;
            for (int i = 0; i < 100; ++i) many += (local ? "in drop proto tcp from " : "forward drop proto tcp from ") + std::string(v4 ? "192.0.2." : "2001:db8::") + std::to_string(i) + " dport 80\n";
            measure("100 rules without state, none matches", many);
            measure("1000 connections, state is the first rule", "policy in drop\npolicy forward drop\nin accept state established\nforward accept state established\nforward accept state new\nin accept state new\n");
            measure("the same behind 100 rules", many + "policy in drop\npolicy forward drop\nin accept state established\nforward accept state established\nforward accept state new\nin accept state new\n");
        }
    }
    (void)load("\n");
}

}

int main(int argc, char** argv) {
    add_iface("lo", IfKind::kLoopback, nullptr, {{"127.0.0.1", 8}, {"::1", 128}});
    g_lan = add_iface("eth0", IfKind::kWired, &g_nic, {{"10.1.0.1", 16}, {"fd01::1", 16}});
    g_wan = add_iface("eth1", IfKind::kWired, &g_nic, {{"10.2.0.1", 16}, {"fd02::1", 16}});
    g_tunnel = add_iface("wg0", IfKind::kWireguard, nullptr, {{"10.9.0.1", 16}});
    g_forward = true;
    if (argc > 1 && !strcmp(argv[1], "--bench")) return bench(), 0;
    const size_t blocks = g_blocks;
    test_hash();
    test_parser();
    test_parser_fuzz();
    test_matching();
    test_reject();
    test_tcp("10.1.0.2", "10.2.0.2");
    test_tcp("fd01::2", "fd02::2");
    test_local();
    test_datagrams("10.1.0.2", "10.2.0.2");
    test_datagrams("fd01::2", "fd02::2");
    test_fragments("10.1.0.2", "10.2.0.2", "10.1.0.1");
    test_fragments("fd01::2", "fd02::2", "fd01::1");
    test_extension_headers();
    test_memory();
    for (uint32_t seed = 1; seed <= 12; ++seed) test_transfer(seed, seed % 3 ? 7 : -1, seed % 4 ? 5 : -1);
    test_packet_fuzz();
    pass_time(31000);
    CHECK(g_blocks <= blocks + 1); // the list of reassemblies stays
    printf("%d passed, %d failed\n", g_passed, g_failed);
    fflush(stdout);
    _exit(g_failed != 0); // the interfaces are not freed
}
