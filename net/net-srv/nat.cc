// NAT (SNAT, MASQUERADE, DNAT / port forwarding) integrated with conntrack
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "crypto/siphash.h"
#include "nat.h"

namespace net {

bool g_nat = false;

struct NatTuple {
    uint8_t src[16]{}, dst[16]{};
    uint16_t sport = 0, dport = 0;
    uint8_t proto = 0, sub = 0; // sub: 0 normal, 1 ICMP echo request, 2 ICMP echo reply
    uint16_t pad = 0;
    uint32_t zone = 0;
    uint32_t pad2 = 0;
    bool operator==(const NatTuple& o) const { return !__builtin_memcmp(this, &o, sizeof(NatTuple)); }
};
static_assert(sizeof(NatTuple) == 48);

struct NatState {
    Flow* flow = nullptr;
    NatState *orig_chain = nullptr, *reply_chain = nullptr;
    NatTuple orig_in{}, reply_in{};
    Ip orig_src, orig_dst;
    Ip nat_src, nat_dst;
    uint16_t orig_sport = 0, orig_dport = 0;
    uint16_t nat_sport = 0, nat_dport = 0;
    uint8_t proto = 0;
    bool is_echo = false;
    bool has_snat = false;
    bool has_dnat = false;
    bool in_orig = false;
    bool in_reply = false;
};

namespace {

constexpr uint16_t kAny = 0x100;
constexpr uint16_t kEphemeralLow = 1024, kEphemeralHigh = 65535;
constexpr struct { const char* name; uint8_t proto; } kProtoNames[] = {
    {"tcp", kProtoTcp}, {"udp", kProtoUdp}, {"icmp", kProtoIcmp}, {"icmp6", kProtoIcmp6}};

enum class NatKind : uint8_t { kSnat, kMasquerade, kDnat };

struct NatNet {
    Ip ip;
    uint8_t bits = 0;
    bool given = false;
    uint64_t want[2]{}, mask[2]{};
    bool holds(const uint64_t a[2]) const { return !given || !(((a[0] ^ want[0]) & mask[0]) | ((a[1] ^ want[1]) & mask[1])); }
    bool same(const NatNet& o) const { return given == o.given && (!given || (bits == o.bits && ip == o.ip)); }
};

struct NatPorts {
    uint16_t from = 0, to = 65535;
    bool given = false;
    bool holds(uint16_t p) const { return !given || (p >= from && p <= to); }
    bool same(const NatPorts& o) const { return given == o.given && (!given || (from == o.from && to == o.to)); }
};

struct NatCount {
    uint64_t packets = 0, bytes = 0;
};

struct NatRule {
    uint32_t id = 0;
    NatKind kind = NatKind::kSnat;
    uint8_t family = 0; // 4, 6, or 0 for both
    uint16_t proto = kAny;
    char iif[sizeof(Iface::name)]{}, oif[sizeof(Iface::name)]{};
    NatNet from, dst;
    NatPorts sport, dport;
    Ip target_ip;
    bool has_target_ip = false;
    NatPorts target_ports;
    NatCount count;

    bool same_spec(const NatRule& o) const {
        return kind == o.kind && family == o.family && proto == o.proto &&
               !__builtin_memcmp(iif, o.iif, sizeof(iif)) && !__builtin_memcmp(oif, o.oif, sizeof(oif)) &&
               from.same(o.from) && dst.same(o.dst) && sport.same(o.sport) && dport.same(o.dport) &&
               has_target_ip == o.has_target_ip && (!has_target_ip || target_ip == o.target_ip) &&
               target_ports.same(o.target_ports);
    }
};

struct PendingDnat {
    bool active = false;
    uint32_t rule_id = 0;
    uint32_t in_zone = 0;
    Ip orig_src, orig_dst, nat_dst;
    uint16_t orig_sport = 0, orig_dport = 0, nat_dport = 0;
    uint8_t proto = 0;
    bool is_echo = false;
    size_t bytes = 0;
};

Vec<NatRule> g_rules;
uint32_t g_next_id = 1;

Vec<NatState*> g_orig_table;
Vec<NatState*> g_reply_table;
size_t g_nat_count = 0;
uint64_t g_nat_key[2]{};
bool g_nat_keyed = false;

alignas(8) uint8_t g_nat_rx[65536 + 16];
PendingDnat g_pending;

void update_flag() { g_nat = !g_rules.empty() || g_nat_count > 0; }

// --- Hash tables ---

void ensure_key() {
    if (g_nat_keyed) return;
    if (!secure_random(g_nat_key, sizeof(g_nat_key)))
        for (uint64_t& k : g_nat_key) k = static_cast<uint64_t>(random32()) << 32 | random32();
    g_nat_keyed = true;
}

size_t hash_tuple(const NatTuple& t, size_t size) {
    ensure_key();
    uint64_t w[sizeof(NatTuple) / sizeof(uint64_t)];
    __builtin_memcpy(w, &t, sizeof(t));
    return static_cast<size_t>(crypto::siphash<1, 3>(g_nat_key, w, sizeof(w) / sizeof(w[0]))) & (size - 1u);
}

bool grow_tables() {
    if (g_nat_count < g_orig_table.size() && g_nat_count < g_reply_table.size()) return true;
    const size_t n = g_orig_table.size() ? g_orig_table.size() * 2u : 64u;
    Vec<NatState*> new_orig, new_reply;
    if (!new_orig.resize(n) || !new_reply.resize(n)) return !g_orig_table.empty();
    for (NatState* head : g_orig_table) {
        for (NatState* ns = head; ns;) {
            NatState* next = ns->orig_chain;
            NatState*& b = new_orig[hash_tuple(ns->orig_in, n)];
            ns->orig_chain = b;
            b = ns;
            ns = next;
        }
    }
    for (NatState* head : g_reply_table) {
        for (NatState* ns = head; ns;) {
            NatState* next = ns->reply_chain;
            NatState*& b = new_reply[hash_tuple(ns->reply_in, n)];
            ns->reply_chain = b;
            b = ns;
            ns = next;
        }
    }
    g_orig_table = static_cast<Vec<NatState*>&&>(new_orig);
    g_reply_table = static_cast<Vec<NatState*>&&>(new_reply);
    return true;
}

NatState* lookup_orig(const NatTuple& t) {
    if (!g_nat_count || g_orig_table.empty()) return nullptr;
    for (NatState* ns = g_orig_table[hash_tuple(t, g_orig_table.size())]; ns; ns = ns->orig_chain)
        if (ns->orig_in == t) return ns;
    return nullptr;
}

NatState* lookup_reply(const NatTuple& t) {
    if (!g_nat_count || g_reply_table.empty()) return nullptr;
    for (NatState* ns = g_reply_table[hash_tuple(t, g_reply_table.size())]; ns; ns = ns->reply_chain)
        if (ns->reply_in == t) return ns;
    return nullptr;
}

void link_orig(NatState* ns) {
    if (ns->in_orig || g_orig_table.empty()) return;
    NatState*& b = g_orig_table[hash_tuple(ns->orig_in, g_orig_table.size())];
    ns->orig_chain = b;
    b = ns;
    ns->in_orig = true;
}

void unlink_orig(NatState* ns) {
    if (!ns->in_orig || g_orig_table.empty()) return;
    NatState** p = &g_orig_table[hash_tuple(ns->orig_in, g_orig_table.size())];
    while (*p && *p != ns) p = &(*p)->orig_chain;
    if (*p == ns) *p = ns->orig_chain;
    ns->orig_chain = nullptr;
    ns->in_orig = false;
}

void link_reply(NatState* ns) {
    if (ns->in_reply || g_reply_table.empty()) return;
    NatState*& b = g_reply_table[hash_tuple(ns->reply_in, g_reply_table.size())];
    ns->reply_chain = b;
    b = ns;
    ns->in_reply = true;
}

void unlink_reply(NatState* ns) {
    if (!ns->in_reply || g_reply_table.empty()) return;
    NatState** p = &g_reply_table[hash_tuple(ns->reply_in, g_reply_table.size())];
    while (*p && *p != ns) p = &(*p)->reply_chain;
    if (*p == ns) *p = ns->reply_chain;
    ns->reply_chain = nullptr;
    ns->in_reply = false;
}

NatTuple make_tuple(const Ip& src, const Ip& dst, uint16_t sport, uint16_t dport, uint8_t proto, uint8_t sub, uint32_t zone = 0) {
    NatTuple t;
    __builtin_memcpy(t.src, src.b, 16);
    __builtin_memcpy(t.dst, dst.b, 16);
    t.sport = sport;
    t.dport = dport;
    t.proto = proto;
    t.sub = sub;
    t.zone = zone;
    return t;
}

bool tcp_syn_only(const Seen& p) {
    return p.proto != kProtoTcp || (p.have >= 20 && (p.l4[13] & (0x01u | 0x02u | 0x04u | 0x10u)) == 0x02u);
}

bool is_icmp_echo_req(bool v4, uint8_t proto, const uint8_t* l4, size_t l4_have) {
    return l4_have >= 8 && proto == (v4 ? kProtoIcmp : kProtoIcmp6) && l4[0] == (v4 ? 8 : 128);
}

bool is_icmp_echo_rep(bool v4, uint8_t proto, const uint8_t* l4, size_t l4_have) {
    return l4_have >= 8 && proto == (v4 ? kProtoIcmp : kProtoIcmp6) && l4[0] == (v4 ? 0 : 129);
}

uint8_t icmp_sub(const Seen& s) {
    if (!s.icmp() || s.have < 8) return 0;
    if (is_icmp_echo_req(s.v4, s.proto, s.l4, s.have)) return 1;
    if (is_icmp_echo_rep(s.v4, s.proto, s.l4, s.have)) return 2;
    return 0;
}

bool build_seen(Iface* in, Iface* out, const uint8_t* pkt, size_t have, size_t total, Headers* hout, Seen* pout) {
    Headers h;
    if (!h.read(pkt, have)) return false;
    const bool v4 = (pkt[0] >> 4) == 4;
    Seen p;
    p.in = in;
    p.out = out;
    p.v4 = v4;
    p.src = ip_from(v4 ? pkt + 12 : pkt + 8, v4);
    p.dst = ip_from(v4 ? pkt + 16 : pkt + 24, v4);
    p.proto = h.proto;
    p.partial = h.more;
    p.bytes = total;
    if (h.offset) {
        if (hout) *hout = h;
        *pout = p;
        return false; // non-first fragment: no L4 header
    }
    p.l4 = pkt + h.at;
    p.have = have - h.at;
    p.size = total - h.at;
    if (!p.read_ports()) return false;
    if (hout) *hout = h;
    *pout = p;
    return true;
}

bool rule_matches(const NatRule& r, NatKind kind, const Seen& p, const uint64_t src[2], const uint64_t dst[2]) {
    if (r.kind != kind) return false;
    if (r.family && (r.family == 4) != p.v4) return false;
    if (r.proto != kAny && r.proto != p.proto) return false;
    if (r.iif[0] && (!p.in || __builtin_memcmp(r.iif, p.in->name, sizeof(r.iif)) != 0)) return false;
    if (r.oif[0] && (!p.out || __builtin_memcmp(r.oif, p.out->name, sizeof(r.oif)) != 0)) return false;
    if (!r.from.holds(src) || !r.dst.holds(dst)) return false;
    if (!r.sport.holds(p.sport) || !r.dport.holds(p.dport)) return false;
    return true;
}

bool pick_masquerade_ip(const Iface* out, bool v4, const Ip& dst, Ip* ip_out) {
    if (!out) return false;
    if (v4) {
        const IfAddr* a = iface_addr4(out);
        if (!a) return false;
        *ip_out = a->ip;
        return true;
    }
    const IfAddr* fallback = nullptr;
    for (const IfAddr& a : out->addrs) {
        if (a.ip.v4()) continue;
        if (a.ip.link_local() == dst.link_local()) {
            *ip_out = a.ip;
            return true;
        }
        if (!a.ip.link_local() && !fallback) fallback = &a;
    }
    if (!fallback) return false;
    *ip_out = fallback->ip;
    return true;
}

bool allocate_snat_port(const Ip& nat_src, const Ip& nat_dst, uint16_t nat_dport, uint8_t proto, bool is_echo,
                        uint16_t orig_sport, uint32_t reply_zone, const NatPorts& range, uint16_t* out_port) {
    const bool has_ports = proto == kProtoTcp || proto == kProtoUdp || is_echo;
    if (!has_ports) {
        *out_port = 0;
        return true;
    }
    const uint16_t lo = range.given ? (range.from ? range.from : uint16_t{1}) : kEphemeralLow;
    const uint16_t hi = range.given ? range.to : kEphemeralHigh;
    const uint8_t rsub = is_echo ? uint8_t{2} : uint8_t{0};
    auto free_port = [&](uint16_t cand) {
        const uint16_t rdport = is_echo ? cand : nat_dport;
        if (lookup_reply(make_tuple(nat_dst, nat_src, rdport, cand, proto, rsub, reply_zone))) return false;
        if (proto == kProtoTcp && (tcp_known(nat_src, cand, nat_dst, nat_dport) || tcp_has_listener(nat_src, cand))) return false;
        if (proto == kProtoUdp && udp_port_in_use(nat_src, cand)) return false;
        return true;
    };
    if (orig_sport >= lo && orig_sport <= hi && free_port(orig_sport)) {
        *out_port = orig_sport;
        return true;
    }
    const uint32_t span = static_cast<uint32_t>(hi) - lo + 1u;
    const uint32_t start = random32() % span;
    const uint32_t tries = span < 4096u ? span : 4096u;
    for (uint32_t i = 0; i < tries; ++i) {
        const uint16_t cand = static_cast<uint16_t>(lo + (start + i) % span);
        if (free_port(cand)) {
            *out_port = cand;
            return true;
        }
    }
    return false;
}

// Rewrites an ICMPv4 or ICMPv6 error message (outer IP + inner quoted IP + inner L4 port/ID + checksums).
bool rewrite_icmp_error(uint8_t* pkt, size_t have, const Headers& h, bool outer_is_src, const Ip& outer_new_ip,
                        bool inner_is_src, const Ip& inner_new_ip, bool set_inner_port, uint16_t inner_new_port) {
    const bool v4 = (pkt[0] >> 4) == 4;
    if (v4 != outer_new_ip.v4() || v4 != inner_new_ip.v4() || h.offset || h.at + 8 >= have) return false;
    uint8_t* l4 = pkt + h.at;
    uint8_t* q = l4 + 8;
    const size_t qn = have - h.at - 8;
    Headers qh;
    if (!qh.read(q, qn) || qh.offset || ((q[0] >> 4) == 4) != v4) return false;

    const size_t ip_len = v4 ? 4u : 16u;
    uint16_t outer_icmp_csum = rd_be16(l4 + 2);

    // 1. Update outer IP address (+ outer IPv4 header checksum, or outer ICMPv6 pseudo-header checksum).
    uint8_t* outer_ip_field = v4 ? (outer_is_src ? pkt + 12 : pkt + 16) : (outer_is_src ? pkt + 8 : pkt + 24);
    uint8_t old_outer_ip[16];
    __builtin_memcpy(old_outer_ip, outer_ip_field, ip_len);
    if (__builtin_memcmp(old_outer_ip, outer_new_ip.wire(), ip_len) != 0) {
        __builtin_memcpy(outer_ip_field, outer_new_ip.wire(), ip_len);
        if (v4) {
            wr_be16(pkt + 10, csum_update_words(rd_be16(pkt + 10), old_outer_ip, outer_new_ip.wire(), 4));
        } else {
            outer_icmp_csum = csum_update_words(outer_icmp_csum, old_outer_ip, outer_new_ip.wire(), 16);
        }
    }

    // 2. Update quoted inner IP address (+ inner IPv4 header checksum) and reflect every changed word in outer ICMP checksum.
    uint8_t* inner_ip_field = v4 ? (inner_is_src ? q + 12 : q + 16) : (inner_is_src ? q + 8 : q + 24);
    uint8_t old_inner_ip[16];
    __builtin_memcpy(old_inner_ip, inner_ip_field, ip_len);
    if (__builtin_memcmp(old_inner_ip, inner_new_ip.wire(), ip_len) != 0) {
        __builtin_memcpy(inner_ip_field, inner_new_ip.wire(), ip_len);
        outer_icmp_csum = csum_update_words(outer_icmp_csum, old_inner_ip, inner_new_ip.wire(), ip_len);
        if (v4) {
            const uint16_t old_q_csum = rd_be16(q + 10);
            const uint16_t new_q_csum = csum_update_words(old_q_csum, old_inner_ip, inner_new_ip.wire(), 4);
            wr_be16(q + 10, new_q_csum);
            outer_icmp_csum = csum_update16(outer_icmp_csum, old_q_csum, new_q_csum);
        }
    }

    // 3. Update quoted inner L4 port or ICMP echo ID if present in the quoted slice.
    if (set_inner_port && qh.at + 8 <= qn) {
        uint8_t* ql4 = q + qh.at;
        uint8_t* port_field = nullptr;
        if (qh.proto == kProtoTcp || qh.proto == kProtoUdp) {
            port_field = inner_is_src ? ql4 : ql4 + 2;
        } else if (qh.proto == (v4 ? kProtoIcmp : kProtoIcmp6)) {
            const uint8_t qt = ql4[0];
            if (v4 ? (qt == 8 || qt == 0) : (qt == 128 || qt == 129)) port_field = ql4 + 4;
        }
        if (port_field) {
            const uint16_t old_port = rd_be16(port_field);
            if (old_port != inner_new_port) {
                wr_be16(port_field, inner_new_port);
                outer_icmp_csum = csum_update16(outer_icmp_csum, old_port, inner_new_port);
            }
        }
    }

    wr_be16(l4 + 2, outer_icmp_csum);
    return true;
}

bool parse_quoted_icmp_error(const Seen& p, Seen* out_q, uint8_t* out_qsub) {
    if (!p.icmp_error() || p.have <= 8) return false;
    const uint8_t* q = p.l4 + 8;
    const size_t qn = p.have - 8;
    Headers qh;
    if (!qh.read(q, qn) || qh.offset || ((q[0] >> 4) == 4) != p.v4) return false;
    Seen qs;
    qs.v4 = p.v4;
    qs.src = ip_from(q + (p.v4 ? 12 : 8), p.v4);
    qs.dst = ip_from(q + (p.v4 ? 16 : 24), p.v4);
    qs.proto = qh.proto;
    qs.l4 = q + qh.at;
    qs.have = qs.size = qn - qh.at;
    if (!qs.read_ports(true) || qs.icmp_error()) return false;
    *out_q = qs;
    *out_qsub = icmp_sub(qs);
    return true;
}

// --- Rule parser ---

struct NatOp {
    enum Kind : uint8_t { kAdd, kDelId, kDelSpec, kFlush } op = kAdd;
    uint32_t del_id = 0;
    NatRule rule;
};

struct NatParser {
    Vec<NatOp>& ops;
    Text& why;
    size_t line = 0;
    const char* w = nullptr;
    size_t n = 0;
    bool memory = true;

    bool fail(const char* what, bool word = true) {
        why.str("line ").num(line).str(": ").str(what);
        if (word && w) why.str(" \"").bytes(w, n).str("\"");
        why.str("\n");
        return false;
    }

    bool interface(char (&name)[sizeof(Iface::name)]) {
        if (name[0]) return fail("a second interface");
        if (!n || n >= sizeof(name)) return fail("invalid interface name");
        __builtin_memcpy(name, w, n);
        return true;
    }

    bool net(NatNet* out) {
        if (out->given) return fail("a second address");
        if (!parse_prefix(w, n, &out->ip, &out->bits)) return fail("invalid address");
        Ip ones;
        __builtin_memset(ones.b, 0xFF, sizeof(ones.b));
        out->ip = mask_ip(out->ip, out->bits);
        const Ip mask = mask_ip(ones, out->bits);
        __builtin_memcpy(out->want, out->ip.b, 16);
        __builtin_memcpy(out->mask, mask.b, 16);
        out->given = true;
        return true;
    }

    bool parse_port_range(const char* s, size_t len, NatPorts* out, bool nonzero = false) {
        size_t e = 0;
        while (e < len && s[e] != '-') ++e;
        uint32_t a = 0, b = 0;
        if (!parse_num(s, e, 65535, &a)) return false;
        b = a;
        if (e < len && !parse_num(s + e + 1, len - e - 1, 65535, &b)) return false;
        if (b < a || (nonzero && a == 0)) return false;
        *out = NatPorts{static_cast<uint16_t>(a), static_cast<uint16_t>(b), true};
        return true;
    }

    bool ports(NatPorts* out) {
        if (out->given) return fail("a second port");
        if (!parse_port_range(w, n, out, false)) return fail("invalid port or range");
        return true;
    }

    bool proto(NatRule* r) {
        if (r->proto != kAny) return fail("a second protocol");
        for (const auto& p : kProtoNames) if (word_is(w, n, p.name)) return r->proto = p.proto, true;
        uint32_t v = 0;
        if (!parse_num(w, n, 255, &v)) return fail("unknown protocol");
        r->proto = static_cast<uint16_t>(v);
        return true;
    }

    // Target format:
    //   IPv4: a.b.c.d | a.b.c.d:port | a.b.c.d:from-to
    //   IPv6: addr | [addr]:port | [addr]:from-to
    //   MASQUERADE ports-only: :port | :from-to
    bool target(NatRule* r) {
        if (r->has_target_ip || r->target_ports.given) return fail("a second target");
        if (!n) return fail("empty target");
        if (r->kind == NatKind::kMasquerade && w[0] == ':') {
            if (!parse_port_range(w + 1, n - 1, &r->target_ports, true)) return fail("invalid port range");
            return true;
        }
        const char* ip_s = w;
        size_t ip_n = n;
        const char* port_s = nullptr;
        size_t port_n = 0;
        if (w[0] == '[') {
            size_t close = 1;
            while (close < n && w[close] != ']') ++close;
            if (close == n) return fail("missing ']'");
            ip_s = w + 1;
            ip_n = close - 1;
            if (close + 1 < n) {
                if (w[close + 1] != ':') return fail("expected ':' after ']'");
                port_s = w + close + 2;
                port_n = n - close - 2;
            }
        } else {
            // Count colons: 1 colon means IPv4:port; >1 colons means bare IPv6.
            size_t colons = 0, last_colon = 0;
            for (size_t i = 0; i < n; ++i) if (w[i] == ':') ++colons, last_colon = i;
            if (colons == 1) {
                ip_n = last_colon;
                port_s = w + last_colon + 1;
                port_n = n - last_colon - 1;
            }
        }
        if (!parse_ip(ip_s, ip_n, &r->target_ip) || r->target_ip.any() || r->target_ip.multicast() || r->target_ip.broadcast())
            return fail("invalid target IP");
        r->has_target_ip = true;
        if (port_s) {
            if (!parse_port_range(port_s, port_n, &r->target_ports, true)) return fail("invalid target port");
        }
        return true;
    }

    bool parse_rule_body(NatKind kind, Words& words, NatRule* r) {
        r->kind = kind;
        while (words.next(&w, &n)) {
            const char* const key = w;
            const size_t size = n;
            auto is = [&](const char* name) { return word_is(key, size, name); };
            const bool known = is("iif") || is("oif") || is("proto") || is("from") || is("src") ||
                               is("dst") || is("sport") || is("dport") || is("to") || is("ports");
            if (!known) return fail("unknown keyword");
            if (!words.next(&w, &n)) return fail("missing value after");
            bool ok = false;
            if (is("iif")) ok = interface(r->iif);
            else if (is("oif")) ok = interface(r->oif);
            else if (is("proto")) ok = proto(r);
            else if (is("from") || is("src")) ok = net(&r->from);
            else if (is("dst")) ok = net(&r->dst);
            else if (is("sport")) ok = ports(&r->sport);
            else if (is("dport")) ok = ports(&r->dport);
            else if (is("ports")) {
                if (kind != NatKind::kMasquerade) return fail("ports is only valid for masquerade");
                if (r->target_ports.given) return fail("a second port range");
                ok = parse_port_range(w, n, &r->target_ports, true);
                if (!ok) return fail("invalid port range");
            } else { // "to"
                ok = target(r);
            }
            if (!ok) return false;
        }
        w = nullptr;
        if (r->kind == NatKind::kDnat && r->oif[0]) return fail("dnat rules cannot specify oif", false);
        if ((r->kind == NatKind::kSnat || r->kind == NatKind::kDnat) && !r->has_target_ip)
            return fail("snat and dnat require 'to <ip>[:<port>]'", false);
        if (r->kind == NatKind::kMasquerade && r->has_target_ip)
            return fail("masquerade takes interface IP automatically, not a target IP", false);
        if ((r->sport.given || r->dport.given) && r->proto != kProtoTcp && r->proto != kProtoUdp)
            return fail("sport/dport require proto tcp or udp", false);
        if (r->kind == NatKind::kDnat && r->target_ports.given && r->proto != kProtoTcp && r->proto != kProtoUdp)
            return fail("dnat target port requires proto tcp or udp", false);
        auto fam = [](const NatNet& a) -> uint8_t { return !a.given ? 0 : a.ip.v4() ? 4 : 6; };
        const uint8_t fams[] = {
            fam(r->from),
            fam(r->dst),
            static_cast<uint8_t>(r->has_target_ip ? (r->target_ip.v4() ? 4 : 6) : 0),
            static_cast<uint8_t>(r->proto == kProtoIcmp ? 4 : r->proto == kProtoIcmp6 ? 6 : 0),
        };
        for (uint8_t f : fams) {
            if (f && r->family && f != r->family) return fail("IPv4 and IPv6 mixed in one rule", false);
            if (f) r->family = f;
        }
        return true;
    }

    bool parse_kind(NatKind* out) const {
        if (word_is(w, n, "snat")) return *out = NatKind::kSnat, true;
        if (word_is(w, n, "masquerade")) return *out = NatKind::kMasquerade, true;
        if (word_is(w, n, "dnat")) return *out = NatKind::kDnat, true;
        return false;
    }

    bool parse_line(Words& words) {
        if (word_is(w, n, "flush")) {
            if (words.next(&w, &n)) return fail("unexpected argument after flush");
            NatOp op;
            op.op = NatOp::kFlush;
            return (memory = ops.push(op)) || fail("out of memory", false);
        }
        if (word_is(w, n, "del") || word_is(w, n, "delete")) {
            if (!words.next(&w, &n)) return fail("missing rule id or spec after del");
            uint32_t id = 0;
            if (parse_num(w, n, 0xFFFFFFFFu, &id) && id > 0) {
                if (words.next(&w, &n)) return fail("unexpected argument after rule id");
                NatOp op;
                op.op = NatOp::kDelId;
                op.del_id = id;
                return (memory = ops.push(op)) || fail("out of memory", false);
            }
            NatKind kind;
            if (!parse_kind(&kind)) return fail("expected rule id or snat/masquerade/dnat");
            NatOp op;
            op.op = NatOp::kDelSpec;
            if (!parse_rule_body(kind, words, &op.rule)) return false;
            return (memory = ops.push(op)) || fail("out of memory", false);
        }
        if (word_is(w, n, "add")) {
            if (!words.next(&w, &n)) return fail("missing rule type after add");
        }
        NatKind kind;
        if (!parse_kind(&kind)) return fail("unknown command");
        NatOp op;
        op.op = NatOp::kAdd;
        if (!parse_rule_body(kind, words, &op.rule)) return false;
        return (memory = ops.push(op)) || fail("out of memory", false);
    }

    bool all(const char* s, size_t size) {
        while (size) {
            ++line;
            size_t e = 0, end = 0;
            while (e < size && s[e] != '\n') ++e;
            while (end < e && s[end] != '#') ++end;
            Words words(s, end);
            w = nullptr;
            if (words.next(&w, &n) && !parse_line(words)) return false;
            const size_t adv = e < size ? e + 1 : size;
            s += adv;
            size -= adv;
        }
        return true;
    }
};

void ports_text(Text& out, const char* name, const NatPorts& p) {
    if (!p.given) return;
    out.str(name).num(p.from);
    if (p.to != p.from) out.str("-").num(p.to);
}

NatRule* find_rule_by_id(uint32_t id) {
    for (NatRule& r : g_rules) if (r.id == id) return &r;
    return nullptr;
}

void attach_dnat_state(Flow* f, const PendingDnat& pd, uint32_t out_zone) {
    if (!f || track_flow_nat(f) || !track_reserve_nat(sizeof(NatState)) || !grow_tables()) return;
    NatState* ns = make<NatState>();
    if (!ns) return;
    ns->flow = f;
    ns->orig_src = ns->nat_src = pd.orig_src;
    ns->orig_dst = pd.orig_dst;
    ns->nat_dst = pd.nat_dst;
    ns->orig_sport = ns->nat_sport = pd.orig_sport;
    ns->orig_dport = pd.orig_dport;
    ns->nat_dport = pd.nat_dport;
    ns->proto = pd.proto;
    ns->is_echo = pd.is_echo;
    ns->has_dnat = true;
    const uint8_t osub = pd.is_echo ? uint8_t{1} : uint8_t{0};
    const uint8_t rsub = pd.is_echo ? uint8_t{2} : uint8_t{0};
    ns->orig_in = make_tuple(ns->orig_src, ns->orig_dst, ns->orig_sport, ns->orig_dport, ns->proto, osub, pd.in_zone);
    ns->reply_in = make_tuple(ns->nat_dst, ns->nat_src, ns->nat_dport, ns->nat_sport, ns->proto, rsub, out_zone);
    link_orig(ns);
    link_reply(ns);
    track_set_flow_nat(f, ns);
    track_account_nat(sizeof(NatState), 0);
    ++g_nat_count;
    update_flag();
    if (NatRule* r = find_rule_by_id(pd.rule_id)) {
        ++r->count.packets;
        r->count.bytes += pd.bytes;
    }
}

} // namespace

// --- Packet rewrite ---

bool nat_rewrite_packet(uint8_t* pkt, size_t have, size_t total, bool is_src,
                        const Ip& new_ip, bool set_port, uint16_t new_port, bool l4_offload) {
    (void)total;
    Headers h;
    if (!h.read(pkt, have)) return false;
    const bool v4 = (pkt[0] >> 4) == 4;
    if (v4 != new_ip.v4()) return false;

    const size_t ip_len = v4 ? 4u : 16u;
    uint8_t* ip_field = v4 ? (is_src ? pkt + 12 : pkt + 16) : (is_src ? pkt + 8 : pkt + 24);
    uint8_t old_ip[16];
    __builtin_memcpy(old_ip, ip_field, ip_len);
    const bool ip_changed = __builtin_memcmp(old_ip, new_ip.wire(), ip_len) != 0;
    if (ip_changed) {
        __builtin_memcpy(ip_field, new_ip.wire(), ip_len);
        if (v4) wr_be16(pkt + 10, csum_update_words(rd_be16(pkt + 10), old_ip, new_ip.wire(), 4));
    }

    if (h.offset || h.at >= have) return true;
    uint8_t* l4 = pkt + h.at;
    const size_t l4_have = have - h.at;

    if (h.proto == kProtoTcp) {
        if (l4_have < 20) return true;
        uint8_t* port_field = is_src ? l4 : l4 + 2;
        const uint16_t old_port = rd_be16(port_field);
        const bool port_changed = set_port && old_port != new_port;
        if (port_changed) wr_be16(port_field, new_port);
        if (!l4_offload && (ip_changed || port_changed)) {
            uint16_t csum = rd_be16(l4 + 16);
            if (ip_changed) csum = csum_update_words(csum, old_ip, new_ip.wire(), ip_len);
            if (port_changed) csum = csum_update16(csum, old_port, new_port);
            wr_be16(l4 + 16, csum);
        }
    } else if (h.proto == kProtoUdp) {
        if (l4_have < 8) return true;
        uint8_t* port_field = is_src ? l4 : l4 + 2;
        const uint16_t old_port = rd_be16(port_field);
        const bool port_changed = set_port && old_port != new_port;
        if (port_changed) wr_be16(port_field, new_port);
        if (!l4_offload && (ip_changed || port_changed)) {
            uint16_t csum = rd_be16(l4 + 6);
            if (!v4 || csum != 0) {
                if (ip_changed) csum = csum_update_words(csum, old_ip, new_ip.wire(), ip_len);
                if (port_changed) csum = csum_update16(csum, old_port, new_port);
                if (csum == 0) csum = 0xFFFFu;
                wr_be16(l4 + 6, csum);
            }
        }
    } else if (h.proto == (v4 ? kProtoIcmp : kProtoIcmp6)) {
        if (l4_have < 8) return true;
        const uint8_t type = l4[0];
        const bool echo = v4 ? (type == 8 || type == 0) : (type == 128 || type == 129);
        uint16_t old_id = 0;
        bool id_changed = false;
        if (echo && set_port) {
            old_id = rd_be16(l4 + 4);
            id_changed = old_id != new_port;
            if (id_changed) wr_be16(l4 + 4, new_port);
        }
        if (!l4_offload && ((!v4 && ip_changed) || id_changed)) {
            uint16_t csum = rd_be16(l4 + 2);
            if (!v4 && ip_changed) csum = csum_update_words(csum, old_ip, new_ip.wire(), 16);
            if (id_changed) csum = csum_update16(csum, old_id, new_port);
            wr_be16(l4 + 2, csum);
        }
    }
    return true;
}

// --- Pipeline hooks ---

bool nat_prerouting(Iface* in, const uint8_t* pkt, size_t len, const uint8_t** out_pkt) {
    g_pending.active = false;
    if (!g_nat || !in || in->loopback() || len > sizeof(g_nat_rx)) return false;

    Headers h;
    Seen p;
    if (!build_seen(in, nullptr, pkt, len, len, &h, &p)) return false;

    const uint32_t in_zone = in->vlan_zone;

    // 1. ICMP error about an existing SNAT or DNAT connection.
    if (p.icmp_error()) {
        Seen qs;
        uint8_t qsub = 0;
        if (!parse_quoted_icmp_error(p, &qs, &qsub)) return false;
        // Quoted packet went (nat_src:nat_sport -> nat_dst:nat_dport); its reply key is (nat_dst:nat_dport -> nat_src:nat_sport).
        const uint8_t rsub = qsub == 1 ? uint8_t{2} : qsub == 2 ? uint8_t{1} : uint8_t{0};
        const NatTuple rkey = make_tuple(qs.dst, qs.src, qs.dport, qs.sport, qs.proto, rsub, in_zone);
        if (NatState* ns = lookup_reply(rkey); ns && ns->has_snat && p.dst == ns->nat_src) {
            copy_bytes(g_nat_rx, pkt, len);
            const bool has_port = qs.proto == kProtoTcp || qs.proto == kProtoUdp || qsub != 0;
            if (!rewrite_icmp_error(g_nat_rx, len, h, false, ns->orig_src, true, ns->orig_src, has_port, ns->orig_sport))
                return false;
            *out_pkt = g_nat_rx;
            return true;
        }
        // Or an ICMP error on the original side about a DNAT'd connection (e.g. Frag Needed from client side).
        const NatTuple okey = make_tuple(qs.dst, qs.src, qs.dport, qs.sport, qs.proto, rsub, in_zone);
        if (NatState* ns = lookup_orig(okey); ns && ns->has_dnat && p.dst == ns->orig_dst) {
            copy_bytes(g_nat_rx, pkt, len);
            const bool has_port = qs.proto == kProtoTcp || qs.proto == kProtoUdp;
            if (!rewrite_icmp_error(g_nat_rx, len, h, false, ns->nat_dst, true, ns->nat_dst, has_port, ns->nat_dport))
                return false;
            *out_pkt = g_nat_rx;
            return true;
        }
        return false;
    }

    const uint8_t sub = icmp_sub(p);
    const NatTuple key = make_tuple(p.src, p.dst, p.sport, p.dport, p.proto, sub, in_zone);

    // 2. Existing reply flow (un-SNAT dst if flow had SNAT).
    if (NatState* ns = lookup_reply(key)) {
        if (ns->has_snat) {
            copy_bytes(g_nat_rx, pkt, len);
            const bool set_port = p.proto == kProtoTcp || p.proto == kProtoUdp || ns->is_echo;
            if (!nat_rewrite_packet(g_nat_rx, len, len, false, ns->orig_src, set_port, ns->orig_sport)) return false;
            if (!fw_stateful() && ns->flow) {
                Seen post;
                if (build_seen(in, nullptr, g_nat_rx, len, len, nullptr, &post)) track_touch_flow(ns->flow, post, true);
            }
            *out_pkt = g_nat_rx;
            return true;
        }
        if (!fw_stateful() && ns->flow) track_touch_flow(ns->flow, p, true);
        return false;
    }

    // 3. Existing original flow (apply DNAT dst if flow had DNAT).
    if (NatState* ns = lookup_orig(key)) {
        if (ns->has_dnat) {
            copy_bytes(g_nat_rx, pkt, len);
            const bool set_port = p.proto == kProtoTcp || p.proto == kProtoUdp;
            if (!nat_rewrite_packet(g_nat_rx, len, len, false, ns->nat_dst, set_port, ns->nat_dport)) return false;
            if (!fw_stateful() && ns->flow) {
                Seen post;
                if (build_seen(in, nullptr, g_nat_rx, len, len, nullptr, &post)) track_touch_flow(ns->flow, post, false);
            }
            *out_pkt = g_nat_rx;
            return true;
        }
        return false;
    }

    // 4. New packet: check DNAT rules (require SYN for new TCP states).
    if (!tcp_syn_only(p)) return false;
    uint64_t src_w[2], dst_w[2];
    __builtin_memcpy(src_w, p.src.b, 16);
    __builtin_memcpy(dst_w, p.dst.b, 16);
    for (NatRule& r : g_rules) {
        if (!rule_matches(r, NatKind::kDnat, p, src_w, dst_w)) continue;
        const bool is_l4_port = p.proto == kProtoTcp || p.proto == kProtoUdp;
        const uint16_t nat_dport = (is_l4_port && r.target_ports.given) ? r.target_ports.from : p.dport;
        copy_bytes(g_nat_rx, pkt, len);
        if (!nat_rewrite_packet(g_nat_rx, len, len, false, r.target_ip, is_l4_port && r.target_ports.given, nat_dport))
            return false;
        g_pending.active = true;
        g_pending.rule_id = r.id;
        g_pending.in_zone = in_zone;
        g_pending.orig_src = p.src;
        g_pending.orig_dst = p.dst;
        g_pending.nat_dst = r.target_ip;
        g_pending.orig_sport = p.sport;
        g_pending.orig_dport = p.dport;
        g_pending.nat_dport = nat_dport;
        g_pending.proto = p.proto;
        g_pending.is_echo = sub == 1;
        g_pending.bytes = len;
        *out_pkt = g_nat_rx;
        return true;
    }
    return false;
}

void nat_commit_local(const Rx& rx) {
    if (!g_pending.active) return;
    const PendingDnat pd = g_pending;
    g_pending.active = false;
    Seen p;
    if (!build_seen(rx.ifc, nullptr, rx.pkt, rx.pkt_len, rx.pkt_len, nullptr, &p)) return;
    bool reply = false;
    Flow* f = track_get_or_create(p, &reply);
    if (f && !reply) attach_dnat_state(f, pd, 0);
}

void nat_clear_pending() { g_pending.active = false; }

bool nat_postrouting(Iface* in, Iface* out, uint8_t* pkt, size_t have, size_t total, bool l4_offload) {
    if (!g_nat || !out || out->loopback()) {
        g_pending.active = false;
        return true;
    }

    Headers h;
    Seen p;
    if (!build_seen(in, out, pkt, have, total, &h, &p)) {
        g_pending.active = false;
        return true;
    }

    // 1. ICMP error on egress (reply direction of a DNAT'd connection -> un-DNAT outer src + quoted inner dst).
    if (p.icmp_error()) {
        g_pending.active = false;
        Seen qs;
        uint8_t qsub = 0;
        if (!parse_quoted_icmp_error(p, &qs, &qsub)) return true;
        qs.in = out;
        qs.out = in;
        bool qreply = false;
        Flow* f = track_find_flow(qs, &qreply);
        NatState* ns = track_flow_nat(f);
        if (!ns || !ns->has_dnat || !(qs.dst == ns->nat_dst)) return true;
        const bool has_port = qs.proto == kProtoTcp || qs.proto == kProtoUdp || qsub != 0;
        const Ip outer_ip = (p.src == ns->nat_dst) ? ns->orig_dst : p.src;
        (void)rewrite_icmp_error(pkt, have, h, true, outer_ip, false, ns->orig_dst, has_port, ns->orig_dport);
        return true;
    }

    // 2. Commit pending DNAT onto the conntrack flow before SNAT evaluation.
    const uint32_t in_zone = in ? in->vlan_zone : 0;
    const uint32_t out_zone = out->vlan_zone;
    const bool just_committed_dnat = g_pending.active;
    if (g_pending.active) {
        const PendingDnat pd = g_pending;
        g_pending.active = false;
        bool reply = false;
        Flow* f = track_get_or_create(p, &reply);
        if (f && !reply) attach_dnat_state(f, pd, out_zone);
    }

    bool reply = false;
    Flow* f = track_find_flow(p, &reply);
    NatState* ns = track_flow_nat(f);

    // 3. Existing NAT flow: apply un-DNAT on reply, or existing SNAT on original direction.
    if (ns) {
        if (reply) {
            if (!fw_stateful() && f && !in) track_touch_flow(f, p, true);
            if (ns->has_dnat) {
                const bool set_port = p.proto == kProtoTcp || p.proto == kProtoUdp;
                (void)nat_rewrite_packet(pkt, have, total, true, ns->orig_dst, set_port, ns->orig_dport, l4_offload);
            }
            return true;
        }
        if (ns->has_snat) {
            if (!fw_stateful() && f && (!ns->has_dnat || !in)) track_touch_flow(f, p, false);
            const bool set_port = p.proto == kProtoTcp || p.proto == kProtoUdp || ns->is_echo;
            (void)nat_rewrite_packet(pkt, have, total, true, ns->nat_src, set_port, ns->nat_sport, l4_offload);
            return true;
        }
        // Only evaluate SNAT/MASQUERADE on an existing DNAT-only flow on its very first packet (hairpin/double NAT).
        if (!just_committed_dnat) return true;
    }

    if (reply || !tcp_syn_only(p)) return true; // Never apply new SNAT/MASQUERADE to reply or non-SYN TCP packets.

    // 4. Match SNAT / MASQUERADE rules.
    uint64_t src_w[2], dst_w[2];
    __builtin_memcpy(src_w, p.src.b, 16);
    __builtin_memcpy(dst_w, p.dst.b, 16);
    for (NatRule& r : g_rules) {
        if (r.kind != NatKind::kSnat && r.kind != NatKind::kMasquerade) continue;
        if (!rule_matches(r, r.kind, p, src_w, dst_w)) continue;

        Ip nat_src;
        if (r.kind == NatKind::kMasquerade) {
            if (!pick_masquerade_ip(out, p.v4, p.dst, &nat_src)) return false;
        } else {
            nat_src = r.target_ip;
        }

        const uint8_t sub = icmp_sub(p);
        const bool is_echo = sub == 1;
        uint16_t nat_sport = p.sport;
        if (!allocate_snat_port(nat_src, p.dst, p.dport, p.proto, is_echo, p.sport, out_zone, r.target_ports, &nat_sport))
            return false;

        if (!f) {
            bool created_reply = false;
            f = track_get_or_create(p, &created_reply);
            if (!f || created_reply) return false;
            ns = track_flow_nat(f);
        }
        if (!grow_tables()) return false;

        const uint8_t osub = is_echo ? uint8_t{1} : uint8_t{0};
        const uint8_t rsub = is_echo ? uint8_t{2} : uint8_t{0};
        if (ns) {
            // Augment existing DNAT state with SNAT (double NAT / hairpin).
            unlink_reply(ns);
            ns->nat_src = nat_src;
            ns->nat_sport = nat_sport;
            ns->has_snat = true;
            ns->reply_in = make_tuple(ns->nat_dst, ns->nat_src, is_echo ? ns->nat_sport : ns->nat_dport, ns->nat_sport, ns->proto, rsub, out_zone);
            link_reply(ns);
        } else {
            if (!track_reserve_nat(sizeof(NatState))) return false;
            ns = make<NatState>();
            if (!ns) return false;
            ns->flow = f;
            ns->orig_src = p.src;
            ns->orig_dst = ns->nat_dst = p.dst;
            ns->nat_src = nat_src;
            ns->orig_sport = p.sport;
            ns->orig_dport = ns->nat_dport = p.dport;
            ns->nat_sport = nat_sport;
            ns->proto = p.proto;
            ns->is_echo = is_echo;
            ns->has_snat = true;
            ns->orig_in = make_tuple(ns->orig_src, ns->orig_dst, ns->orig_sport, ns->orig_dport, ns->proto, osub, in_zone);
            ns->reply_in = make_tuple(ns->nat_dst, ns->nat_src, is_echo ? ns->nat_sport : ns->nat_dport, ns->nat_sport, ns->proto, rsub, out_zone);
            link_orig(ns);
            link_reply(ns);
            track_set_flow_nat(f, ns);
            track_account_nat(sizeof(NatState), 0);
            ++g_nat_count;
            update_flag();
        }

        ++r.count.packets;
        r.count.bytes += total;
        const bool set_port = p.proto == kProtoTcp || p.proto == kProtoUdp || is_echo;
        (void)nat_rewrite_packet(pkt, have, total, true, nat_src, set_port, nat_sport, l4_offload);
        return true;
    }
    return true;
}

// --- Conntrack lifecycle ---

void nat_flow_erase(NatState* ns) {
    if (!ns) return;
    unlink_orig(ns);
    unlink_reply(ns);
    track_account_nat(0, sizeof(NatState));
    if (g_nat_count) --g_nat_count;
    destroy(ns);
    update_flag();
}

void nat_flow_text(const NatState* ns, Text& out) {
    if (!ns) return;
    const bool ports = ns->proto == kProtoTcp || ns->proto == kProtoUdp;
    if (ns->has_snat) {
        out.str(" snat ").ip(ns->nat_src);
        if (ports || ns->is_echo) out.str(":").num(ns->nat_sport);
    }
    if (ns->has_dnat) {
        out.str(" dnat-from ").ip(ns->orig_dst);
        if (ports) out.str(":").num(ns->orig_dport);
    }
}

// --- /net/nat control interface ---

void nat_flush() {
    g_pending.active = false;
    g_rules.clear();
    g_next_id = 1;
    track_clear_nat();
    g_orig_table.reset();
    g_reply_table.reset();
    g_nat_count = 0;
    update_flag();
}

int32_t nat_write(const char* text, size_t n, Text& why) {
    if (!n) return abi::kErrInval;
    Vec<char> copy;
    if (!copy.append(text, n)) return abi::kErrNoMem;
    Vec<NatOp> ops;
    NatParser parser{ops, why};
    if (!parser.all(copy.data(), n)) return parser.memory ? abi::kErrInval : abi::kErrNoMem;

    for (const NatOp& op : ops) {
        if (op.op == NatOp::kFlush) {
            nat_flush();
        } else if (op.op == NatOp::kAdd) {
            NatRule r = op.rule;
            r.id = g_next_id++;
            if (!g_rules.push(r)) return abi::kErrNoMem;
            track_ensure_limit();
            update_flag();
        } else if (op.op == NatOp::kDelId) {
            bool found = false;
            for (size_t i = 0; i < g_rules.size(); ++i) {
                if (g_rules[i].id != op.del_id) continue;
                for (size_t k = i + 1; k < g_rules.size(); ++k) g_rules[k - 1] = g_rules[k];
                g_rules.pop();
                found = true;
                break;
            }
            if (!found) {
                why.str("rule id ").num(op.del_id).str(" not found\n");
                return abi::kErrNoEnt;
            }
            update_flag();
        } else if (op.op == NatOp::kDelSpec) {
            bool found = false;
            for (size_t i = 0; i < g_rules.size(); ++i) {
                if (!g_rules[i].same_spec(op.rule)) continue;
                for (size_t k = i + 1; k < g_rules.size(); ++k) g_rules[k - 1] = g_rules[k];
                g_rules.pop();
                found = true;
                break;
            }
            if (!found) {
                why.str("matching rule not found\n");
                return abi::kErrNoEnt;
            }
            update_flag();
        }
    }
    return abi::kErrOk;
}

void nat_text(Text& out) {
    static constexpr const char* kKindNames[] = {"snat", "masquerade", "dnat"};
    for (const NatRule& r : g_rules) {
        out.num(r.id).str(" ").str(kKindNames[static_cast<size_t>(r.kind)]);
        if (r.iif[0]) out.str(" iif ").str(r.iif);
        if (r.oif[0]) out.str(" oif ").str(r.oif);
        if (r.proto != kAny) {
            const char* name = nullptr;
            for (const auto& p : kProtoNames) if (p.proto == r.proto) name = p.name;
            out.str(" proto ");
            name ? out.str(name) : out.num(r.proto);
        }
        if (r.from.given) out.str(" from ").prefix(r.from.ip, r.from.bits);
        if (r.dst.given) out.str(" dst ").prefix(r.dst.ip, r.dst.bits);
        ports_text(out, " sport ", r.sport);
        ports_text(out, " dport ", r.dport);
        if (r.has_target_ip) {
            out.str(" to ");
            if (!r.target_ip.v4() && r.target_ports.given) out.str("[").ip(r.target_ip).str("]");
            else out.ip(r.target_ip);
            if (r.target_ports.given) {
                out.str(":").num(r.target_ports.from);
                if (r.target_ports.to != r.target_ports.from) out.str("-").num(r.target_ports.to);
            }
        } else if (r.target_ports.given) {
            ports_text(out, " ports ", r.target_ports);
        }
        out.str(" # ").num(r.count.packets).str(" packets ").num(r.count.bytes).str(" bytes\n");
    }
    out.str("# ").num(g_rules.size()).str(" nat rules, ").num(g_nat_count).str(" active translations\n");
}

} // namespace net
