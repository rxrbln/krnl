// Packet filter: rule sets for the chains in, out and forward
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "firewall.h"

namespace net {

bool g_firewall = false;

namespace {

enum Chain : uint8_t { kIn, kOut, kForward, kChains };
enum class Action : uint8_t { kAccept, kDrop, kReject };

constexpr const char* kChainNames[] = {"in", "out", "forward"};
constexpr const char* kActionNames[] = {"accept", "drop", "reject"};
constexpr const char* kStateNames[] = {"new", "established", "related", "invalid"};
constexpr struct { const char* name; uint8_t proto; } kProtoNames[] = {
    {"tcp", kProtoTcp}, {"udp", kProtoUdp}, {"icmp", kProtoIcmp}, {"icmp6", kProtoIcmp6}};
constexpr uint16_t kAny = 0x100; // protocol or ICMP type

struct Count {
    uint64_t packets = 0, bytes = 0;
};

struct Net {
    Ip ip;
    uint8_t bits = 0;
    bool given = false;
    uint64_t want[2]{}, mask[2]{};
    bool holds(const uint64_t a[2]) const { return !(((a[0] ^ want[0]) & mask[0]) | ((a[1] ^ want[1]) & mask[1])); }
};

struct Ports {
    uint16_t from = 0, to = 65535;
    bool given = false;
    bool holds(uint16_t p) const { return p >= from && p <= to; }
};

struct Rule {
    Action action = Action::kAccept;
    uint8_t states = 0; // 0 = every one
    uint8_t family = 0; // 4, 6 or 0 for both
    uint16_t proto = kAny, type = kAny;
    Ports sport, dport;
    char iif[sizeof(Iface::name)]{}, oif[sizeof(Iface::name)]{};
    Net from, to;
    Count count;
};

struct RuleSet {
    struct {
        Vec<Rule> rules;
        Action policy = Action::kAccept;
        bool given = false;
        Count count;
    } chains[kChains];
    bool stateful = false;
};

RuleSet g_set;
uint64_t g_unreadable = 0, g_unnoted = 0;

// --- Text ---

struct Parser {
    RuleSet& set;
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

    template <size_t N> bool one_of(const char* const (&names)[N], uint8_t* out) const {
        for (size_t i = 0; i < N; ++i) if (word_is(w, n, names[i])) return *out = static_cast<uint8_t>(i), true;
        return false;
    }

    bool interface(char (&name)[sizeof(Iface::name)]) {
        if (name[0]) return fail("a second interface");
        if (!n || n >= sizeof(name)) return fail("no interface name");
        __builtin_memcpy(name, w, n);
        return true;
    }

    bool net(Net* out) {
        if (out->given) return fail("a second address");
        if (!parse_prefix(w, n, &out->ip, &out->bits)) return fail("no address");
        Ip ones;
        __builtin_memset(ones.b, 0xFF, sizeof(ones.b));
        out->ip = mask_ip(out->ip, out->bits);
        const Ip mask = mask_ip(ones, out->bits);
        __builtin_memcpy(out->want, out->ip.b, 16);
        __builtin_memcpy(out->mask, mask.b, 16);
        out->given = true;
        return true;
    }

    bool ports(Ports* out) {
        if (out->given) return fail("a second port");
        size_t e = 0;
        while (e < n && w[e] != '-') ++e;
        uint32_t a = 0, b = 0;
        if (!parse_num(w, e, 65535, &a) || (b = a, e < n && !parse_num(w + e + 1, n - e - 1, 65535, &b)) || b < a) return fail("no port or range");
        *out = Ports{static_cast<uint16_t>(a), static_cast<uint16_t>(b), true};
        return true;
    }

    bool proto(Rule* r) {
        if (r->proto != kAny) return fail("a second protocol");
        for (const auto& p : kProtoNames) if (word_is(w, n, p.name)) return r->proto = p.proto, true;
        uint32_t v = 0;
        if (!parse_num(w, n, 255, &v)) return fail("unknown protocol");
        r->proto = static_cast<uint16_t>(v);
        return true;
    }

    bool type(Rule* r) {
        uint32_t v = 0;
        if (r->type != kAny) return fail("a second type");
        if (!parse_num(w, n, 255, &v)) return fail("no ICMP type");
        r->type = static_cast<uint16_t>(v);
        return true;
    }

    bool states(Rule* r) {
        if (r->states) return fail("a second state");
        const char* const all = w;
        const size_t size = n;
        for (size_t at = 0; at <= size; at += n + 1) {
            w = all + at;
            for (n = 0; at + n < size && w[n] != ',';) ++n;
            uint8_t i = 0;
            if (!one_of(kStateNames, &i)) return fail("unknown state");
            r->states |= static_cast<uint8_t>(1u << i);
        }
        return true;
    }

    bool consistent(uint8_t chain, Rule* r) {
        w = nullptr;
        if (chain == kIn && r->oif[0]) return fail("packets of the chain in have no oif");
        if (chain == kOut && r->iif[0]) return fail("packets of the chain out have no iif");
        if ((r->sport.given || r->dport.given) && r->proto != kProtoTcp && r->proto != kProtoUdp) return fail("ports need proto tcp or udp");
        if (r->type != kAny && r->proto != kProtoIcmp && r->proto != kProtoIcmp6) return fail("a type needs proto icmp or icmp6");
        auto family = [](const Net& a) { return static_cast<uint8_t>(!a.given ? 0 : a.ip.v4() ? 4 : 6); };
        const uint8_t families[] = {family(r->from), family(r->to), static_cast<uint8_t>(r->proto == kProtoIcmp ? 4 : r->proto == kProtoIcmp6 ? 6 : 0)};
        for (const uint8_t f : families) {
            if (f && r->family && f != r->family) return fail("IPv4 and IPv6 in one rule");
            if (f) r->family = f;
        }
        return true;
    }

    bool rule(Words& words) {
        uint8_t chain = 0, action = 0;
        const bool policy = word_is(w, n, "policy");
        if (policy && !words.next(&w, &n)) return fail("no chain after", true);
        if (!one_of(kChainNames, &chain)) return fail("unknown chain");
        auto& c = set.chains[chain];
        if (!words.next(&w, &n)) return fail("no action after");
        if (!one_of(kActionNames, &action) || (policy && action == static_cast<uint8_t>(Action::kReject))) return fail(policy ? "a policy is accept or drop, not" : "unknown action");
        if (policy) {
            if (c.given) return fail("a second policy of the chain", false);
            c.policy = static_cast<Action>(action);
            c.given = true;
            return !words.next(&w, &n) || fail("unexpected");
        }
        Rule r;
        r.action = static_cast<Action>(action);
        while (words.next(&w, &n)) {
            const char* const key = w;
            const size_t size = n;
            auto is = [&](const char* name) { return word_is(key, size, name); };
            const bool known = is("iif") || is("oif") || is("proto") || is("from") || is("to") || is("sport") || is("dport") || is("type") || is("state");
            if (!known) return fail("unknown word");
            if (!words.next(&w, &n)) return fail("no value after");
            const bool ok = is("iif") ? interface(r.iif) : is("oif") ? interface(r.oif) : is("proto") ? proto(&r) : is("from") ? net(&r.from)
                          : is("to") ? net(&r.to) : is("sport") ? ports(&r.sport) : is("dport") ? ports(&r.dport) : is("type") ? type(&r) : states(&r);
            if (!ok) return false;
        }
        if (!consistent(chain, &r)) return false;
        set.stateful |= r.states != 0;
        return (memory = c.rules.push(r)) || fail("out of memory", false);
    }

    bool all(const char* s, size_t size) {
        while (size) {
            ++line;
            size_t e = 0, end = 0;
            while (e < size && s[e] != '\n') ++e;
            w = nullptr;
            if (e == size) return fail("does not end, so the rule set may not be complete");
            while (end < e && s[end] != '#') ++end;
            Words words(s, end);
            if (words.next(&w, &n) && !rule(words)) return false;
            s += e + 1, size -= e + 1;
        }
        return true;
    }
};

void count_text(Text& out, const Count& c) { out.str(" # ").num(c.packets).str(" packets ").num(c.bytes).str(" bytes\n"); }

void ports_text(Text& out, const char* name, const Ports& p) {
    if (!p.given) return;
    out.str(name).num(p.from);
    if (p.to != p.from) out.str("-").num(p.to);
}

void rule_text(Text& out, const Rule& r) {
    if (r.iif[0]) out.str(" iif ").str(r.iif);
    if (r.oif[0]) out.str(" oif ").str(r.oif);
    if (r.proto != kAny) {
        const char* name = nullptr;
        for (const auto& p : kProtoNames) if (p.proto == r.proto) name = p.name;
        out.str(" proto ");
        name ? out.str(name) : out.num(r.proto);
    }
    if (r.from.given) out.str(" from ").prefix(r.from.ip, r.from.bits);
    if (r.to.given) out.str(" to ").prefix(r.to.ip, r.to.bits);
    ports_text(out, " sport ", r.sport);
    ports_text(out, " dport ", r.dport);
    if (r.type != kAny) out.str(" type ").num(r.type);
    for (size_t i = 0, any = 0; i < 4; ++i) if (r.states >> i & 1u) out.str(any++ ? "," : " state ").str(kStateNames[i]);
}

// --- Verdict ---

bool matches(const Rule& r, const Seen& p, const uint64_t src[2], const uint64_t dst[2], uint8_t state) {
    return (r.proto == kAny || r.proto == p.proto) && (!r.states || (r.states & state)) && r.dport.holds(p.dport) && r.sport.holds(p.sport) &&
           (!r.family || (r.family == 4) == p.v4) && r.from.holds(src) && r.to.holds(dst) && (r.type == kAny || r.type == p.l4[0]) &&
           (!r.iif[0] || !__builtin_memcmp(r.iif, p.in->name, sizeof(r.iif))) && (!r.oif[0] || !__builtin_memcmp(r.oif, p.out->name, sizeof(r.oif)));
}

Action judge(Chain chain, const Seen& p) {
    auto& c = g_set.chains[chain];
    Track t;
    if (g_set.stateful) t = track_find(p);
    uint64_t src[2], dst[2];
    __builtin_memcpy(src, p.src.b, 16);
    __builtin_memcpy(dst, p.dst.b, 16);
    Action action = c.policy;
    Count* count = &c.count;
    for (Rule& r : c.rules) {
        if (!matches(r, p, src, dst, t.state)) continue;
        action = r.action;
        count = &r.count;
        break;
    }
    ++count->packets;
    count->bytes += p.bytes;
    if (action == Action::kAccept && g_set.stateful && !track_accept(p, t)) {
        ++g_unnoted;
        return Action::kDrop;
    }
    return action;
}

bool unreadable() {
    ++g_unreadable;
    return false;
}

void refuse(const Rx& rx, const Seen& p) {
    if (p.icmp_error()) return;
    if (p.proto == kProtoTcp) tcp_refuse(rx, p.l4, p.size, true);
    else icmp_error(rx, p.proto == kProtoUdp ? IcmpErr::kNoPort : IcmpErr::kProhibited, 0, true);
}

// Neighbour discovery (NS/NA, RS/RA when enabled) and multicast listener queries for ourselves, with hop limits proving link-local origin
bool from_link(const Rx& rx, const Seen& p) {
    if (p.v4 || !p.icmp() || !rx.ifc->ether() || p.l4[1]) return false;
    if (rx.ttl == 255) {
        if (p.l4[0] == 135 || p.l4[0] == 136) return true;
        if (p.l4[0] == 133 && ndp_ra_enabled(rx.ifc)) return true;
        if (p.l4[0] == 134 && rx.src.link_local() && ndp_accepts_ra(rx.ifc)) return true;
    }
    return p.l4[0] == 130 && rx.ttl == 1 && rx.src.link_local();
}

}

bool Seen::icmp_error() const {
    if (!icmp() || have < 8) return false;
    const uint8_t t = l4[0];
    return v4 ? t == 3 || t == 4 || t == 11 || t == 12 : t >= 1 && t <= 4;
}

bool Seen::read_ports(bool quoted) {
    if (proto == kProtoTcp || proto == kProtoUdp) {
        const bool tcp = proto == kProtoTcp && !quoted;
        if (have < (tcp ? 20 : 8)) return false;
        const size_t hl = tcp ? (l4[12] >> 4) * 4u : 8u;
        if (hl < (tcp ? 20 : 8) || (hl > size && !partial)) return false;
        sport = rd_be16(l4), dport = rd_be16(l4 + 2);
    } else if (icmp()) {
        if (have < 8) return false;
        const uint8_t t = l4[0];
        if (v4 ? t == 0 || t == 8 : t == 128 || t == 129) sport = dport = rd_be16(l4 + 4);
    }
    return true;
}

bool Headers::read(const uint8_t* p, size_t len) {
    if (len < 20) return false;
    if ((p[0] >> 4) == 4) {
        const uint16_t field = rd_be16(p + 6);
        at = part = (p[0] & 15u) * 4u;
        proto = p[9];
        offset = (field & 0x1FFFu) * 8u, more = field & 0x2000u, fragment = field & 0x3FFFu;
        ident = rd_be16(p + 4);
        return at >= 20 && at <= len;
    }
    if ((p[0] >> 4) != 6 || len < 40) return false;
    proto = p[6], at = part = 40;
    while (proto == kNextHop || proto == kNextRouting || proto == kNextDest || proto == kNextFrag) {
        if (len - at < 8) return false;
        const uint8_t* h = p + at;
        if (proto == kNextFrag) {
            const uint16_t field = rd_be16(h + 2);
            if (fragment) return false;
            fragment = field & 0xFFF9u, more = field & 1u, offset = field & 0xFFF8u;
            ident = rd_be32(h + 4);
            proto = h[0], at += 8, part = at;
            if (offset) return true;
            continue;
        }
        const size_t ext = (h[1] + 1u) * 8u;
        // Source routes with remaining segments are not followed (RFC 5095 / matches ip.cc).
        if (ext > len - at || (proto == kNextRouting && h[3])) return false;
        proto = h[0], at += ext;
    }
    return true;
}

bool fw_stateful() { return g_firewall && g_set.stateful; }

bool fw_in(const Rx& rx, const uint8_t* d, size_t len) {
    Seen p;
    p.in = rx.ifc;
    p.src = rx.src, p.dst = rx.dst;
    p.v4 = rx.src.v4();
    p.proto = rx.proto;
    p.l4 = d, p.have = p.size = len;
    p.bytes = len + (p.v4 ? 20 : 40);
    if (!p.read_ports()) return unreadable();
    if (from_link(rx, p)) return true;
    const Action a = judge(kIn, p);
    if (a == Action::kReject) refuse(rx, p);
    return a == Action::kAccept;
}

bool fw_out(const Hop& hop, const Ip& dst, const uint8_t* pkt, size_t have, size_t len) {
    Seen p;
    p.out = hop.ifc;
    p.src = hop.src, p.dst = dst;
    p.v4 = dst.v4();
    const size_t hl = p.v4 ? 20 : 40;
    p.proto = p.v4 ? pkt[9] : pkt[6];
    p.l4 = pkt + hl, p.have = have - hl, p.size = len - hl;
    p.bytes = len;
    if (!p.read_ports()) return unreadable();
    const Action a = judge(kOut, p);
    if (a != Action::kReject) return a == Action::kAccept;
    // The answer goes to our own socket and is built where the packet may be.
    alignas(8) uint8_t quote[128];
    const size_t n = have < sizeof(quote) ? have : sizeof(quote);
    copy_bytes(quote, pkt, n);
    p.l4 = quote + hl;
    refuse(Rx{hop.ifc, hop.src, dst, p.proto, 64, dst.multicast() || link_broadcast(hop.ifc, dst), quote, n}, p);
    return false;
}

bool fw_forward(const Rx& rx, const Hop& hop) {
    Headers h;
    if (!h.read(rx.pkt, rx.pkt_len)) return unreadable();
    Seen p;
    p.in = rx.ifc, p.out = hop.ifc;
    p.src = rx.src, p.dst = rx.dst;
    p.v4 = rx.src.v4();
    p.proto = h.proto;
    p.partial = h.more;
    if (h.offset) return fragment_later(rx.pkt, rx.pkt_len, p, h);
    p.l4 = rx.pkt + h.at, p.have = p.size = rx.pkt_len - h.at;
    p.bytes = rx.pkt_len;
    Action a = Action::kDrop;
    if (p.read_ports()) a = judge(kForward, p);
    else (void)unreadable();
    if (h.fragment) fragment_first(p, h, a == Action::kAccept);
    if (a == Action::kReject) refuse(rx, p);
    return a == Action::kAccept;
}

int32_t fw_load(const char* text, size_t n, Text& why) {
    Vec<char> copy; // the writer could change its memory
    RuleSet set;
    if (!n) return abi::kErrInval;
    if (!copy.append(text, n)) return abi::kErrNoMem;
    Parser p{set, why};
    if (!p.all(copy.data(), n)) return p.memory ? abi::kErrInval : abi::kErrNoMem;
    bool any = false;
    for (size_t i = 0; i < kChains; ++i) {
        any |= !set.chains[i].rules.empty() || set.chains[i].policy != Action::kAccept;
        g_set.chains[i].rules = static_cast<Vec<Rule>&&>(set.chains[i].rules);
        g_set.chains[i].policy = set.chains[i].policy;
        g_set.chains[i].count = Count{};
    }
    g_set.stateful = set.stateful;
    g_firewall = any;
    const uint64_t ram = ram_bytes();
    track_limit(ram ? ram / 64u : (4ULL << 20));
    track_clear((!any || !set.stateful) && !g_nat);
    return abi::kErrOk;
}

void fw_text(Text& out) {
    for (size_t i = 0; i < kChains; ++i) {
        const auto& c = g_set.chains[i];
        count_text(out.str("policy ").str(kChainNames[i]).str(" ").str(kActionNames[static_cast<size_t>(c.policy)]), c.count);
    }
    for (size_t i = 0; i < kChains; ++i)
        for (const Rule& r : g_set.chains[i].rules) {
            rule_text(out.str(kChainNames[i]).str(" ").str(kActionNames[static_cast<size_t>(r.action)]), r);
            count_text(out, r.count);
        }
    if (!g_firewall) return;
    track_summary(out);
    out.str("# dropped: ").num(g_unreadable).str(" without complete headers, ").num(g_unnoted).str(" for lack of memory\n");
}

void fw_connections(Text& out) { track_text(out); }
void fw_timers() { track_timers(); }

} // namespace net
