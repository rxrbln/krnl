// Connection table of the packet filter: TCP, UDP, ICMP echo, other protocols by address, and forwarded fragments
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "crypto/siphash.h"
#include "nat.h"

namespace net {

// By how long an entry lives after its last packet; each class is a list in the order of last use.
enum Class : uint8_t { kFragments, kOpening, kClosing, kAnswered, kHalfClosed, kOpen, kClasses };

struct Key { // the end with the lower address and port first, so that both directions have the same key
    uint8_t a[16], b[16];
    uint16_t aport, bport;
    uint8_t proto, sub;
    uint16_t reserved = 0;
    uint32_t zone_a, zone_b;

    void zones(const Seen& p, bool swapped) {
        const uint32_t in = p.in ? p.in->vlan_zone : 0;
        const uint32_t out = p.out ? p.out->vlan_zone : 0;
        zone_a = swapped ? out : in;
        zone_b = swapped ? in : out;
    }
    bool operator==(const Key& o) const { return !__builtin_memcmp(this, &o, sizeof(Key)); }
};
static_assert(sizeof(Key) == 48);

struct Side { // of a TCP connection
    uint32_t end = 0;    // after the last byte sent
    uint32_t limit = 0;  // where the window of the other side ends
    uint32_t window = 0; // the largest offered; 0 = has not sent anything
    uint8_t scale = 0;
    bool scales = false, fin = false;
};

struct Flow {
    Flow *chain = nullptr, *older = nullptr, *newer = nullptr;
    Key key{};
    bool swapped = false; // the second end of the key began
    Class cls = kOpening;
    bool replied = false;
    bool open = false, reset = false;
    bool loose = false; // sequence numbers are not checked
    uint32_t until = 0;
    uint32_t retry = 0; // end of a SYN that does not fit: one side has forgotten the connection
    Side side[2];       // [0] began
    NatState* nat = nullptr;
};

struct Datagram : Flow {
    Packet* held = nullptr;
    size_t held_bytes = 0;
    bool decided = false, pass = false;
    uint32_t floor = 0; // later fragments begin behind the transport header
};

namespace {

constexpr uint8_t kFin = 1, kSyn = 2, kRst = 4, kAck = 16;
constexpr uint32_t kLifeMs[kClasses] = {30000, 30000, 60000, 180000, 300000, 86400000};
constexpr uint32_t kAckSpan = 66000; // how far an acknowledgement may lag at least

struct Age {
    Flow *oldest = nullptr, *newest = nullptr;
    size_t count = 0;
};

Age g_age[kClasses];
Vec<Flow*> g_table;
size_t g_count = 0, g_bytes = 0, g_limit = 0;
uint64_t g_key[2], g_evicted = 0;
Packet* g_released = nullptr;

bool before(uint32_t a, uint32_t b) { return static_cast<int32_t>(a - b) < 0; }

Flow*& bucket(const Key& k) {
    uint64_t w[sizeof(Key) / sizeof(uint64_t)];
    __builtin_memcpy(w, &k, sizeof(k));
    return g_table[static_cast<size_t>(crypto::siphash<1, 3>(g_key, w, sizeof(w) / sizeof(w[0]))) & (g_table.size() - 1)];
}

Flow* lookup(const Key& k) {
    if (!g_count) return nullptr;
    Flow* f = bucket(k);
    while (f && !(f->key == k)) f = f->chain;
    return f;
}

void unlist(Flow* f) {
    Age& a = g_age[f->cls];
    (f->older ? f->older->newer : a.oldest) = f->newer;
    (f->newer ? f->newer->older : a.newest) = f->older;
    --a.count;
}

void enlist(Flow* f, Class c) {
    Age& a = g_age[f->cls = c];
    f->until = g_now + kLifeMs[c];
    f->newer = nullptr;
    f->older = a.newest;
    (a.newest ? a.newest->newer : a.oldest) = f;
    a.newest = f;
    ++a.count;
}

void touch(Flow* f, Class c) {
    if (f->cls == c && f->until == g_now + kLifeMs[c]) return;
    unlist(f);
    enlist(f, c);
}

void free_packets(Packet*& p) {
    while (Packet* q = p) p = q->next, usr::free(q);
}

void erase(Flow* f) {
    Flow** p = &bucket(f->key);
    while (*p != f) p = &(*p)->chain;
    *p = f->chain;
    unlist(f);
    --g_count;
    if (f->cls != kFragments) {
        if (f->nat) {
            NatState* ns = f->nat;
            f->nat = nullptr;
            nat_flow_erase(ns);
        }
        g_bytes -= sizeof(Flow);
        return destroy(f);
    }
    auto* d = static_cast<Datagram*>(f);
    g_bytes -= sizeof(Datagram) + d->held_bytes;
    free_packets(d->held);
    destroy(d);
}

// Unanswered attempts and fragment state always go before established flows.
bool evict(const Flow* protect = nullptr) {
    static constexpr Class kOrder[] = {kFragments, kOpening, kClosing, kAnswered, kHalfClosed, kOpen};
    for (Class c : kOrder) {
        const Age& a = g_age[c];
        if (!a.count) continue;
        Flow* victim = a.oldest;
        while (victim == protect) victim = victim->newer;
        if (!victim) continue;
        erase(victim);
        ++g_evicted;
        return true;
    }
    return false;
}

bool make_room(size_t bytes, const Flow* protect = nullptr) {
    while (g_bytes + g_table.size() * sizeof(Flow*) + bytes > g_limit)
        if (!evict(protect)) return false;
    return true;
}

// A larger table gets a new key, so that nobody can learn it over time.
bool grow() {
    if (g_count < g_table.size()) return true;
    Vec<Flow*> bigger;
    if (!bigger.resize(g_table.size() ? 2 * g_table.size() : 64)) return !g_table.empty();
    (void)init_siphash_key(g_key);
    g_table = static_cast<Vec<Flow*>&&>(bigger);
    for (const Age& a : g_age)
        for (Flow* f = a.oldest; f; f = f->newer) {
            Flow*& head = bucket(f->key);
            f->chain = head;
            head = f;
        }
    return true;
}

template <class T> T* insert(const Key& k, Class c) {
    if (!make_room(sizeof(T)) || !grow()) return nullptr;
    T* f = make<T>();
    if (!f) return nullptr;
    f->key = k;
    Flow*& head = bucket(k);
    f->chain = head;
    head = f;
    enlist(f, c);
    ++g_count;
    g_bytes += sizeof(T);
    return f;
}

bool asks(const Seen& p) { return p.l4[0] == (p.v4 ? 8 : 128); }
bool answers(const Seen& p) { return p.l4[0] == (p.v4 ? 0 : 129); }

// True if the source of `p` is the second end of the key.
bool key_of(const Seen& p, Key* k) {
    const int order = __builtin_memcmp(p.src.b, p.dst.b, 16);
    const bool swapped = order > 0 || (!order && p.sport > p.dport);
    __builtin_memcpy(k->a, swapped ? p.dst.b : p.src.b, 16);
    __builtin_memcpy(k->b, swapped ? p.src.b : p.dst.b, 16);
    k->aport = swapped ? p.dport : p.sport;
    k->bport = swapped ? p.sport : p.dport;
    k->zones(p, swapped);
    k->proto = p.proto;
    k->sub = p.icmp() ? asks(p) != swapped ? 1 : 2 : 0; // which end asks
    return swapped;
}

Key fragment_key(const Seen& p, const Headers& h) {
    Key k;
    __builtin_memcpy(k.a, p.src.b, 16);
    __builtin_memcpy(k.b, p.dst.b, 16);
    k.aport = static_cast<uint16_t>(h.ident >> 16), k.bport = static_cast<uint16_t>(h.ident);
    k.zones(p, false);
    k.proto = kNextFrag;
    k.sub = p.v4 ? p.proto : 0; // of IPv6 only the first fragment tells the protocol
    return k;
}

Flow* find(const Key& k) {
    Flow* f = lookup(k);
    if (!f || !due(f->until)) return f;
    erase(f);
    return nullptr;
}

// --- TCP ---

struct Segment {
    uint32_t seq, ack, end, window;
    uint8_t flags;
    explicit Segment(const Seen& p)
        : seq(rd_be32(p.l4 + 4)), ack(rd_be32(p.l4 + 8)), end(0), window(rd_be16(p.l4 + 14)), flags(p.l4[13]) {
        const size_t hl = (p.l4[12] >> 4) * 4u;
        const uint32_t data = p.size > hl ? static_cast<uint32_t>(p.size - hl) : 0u;
        end = seq + data + (flags & kSyn ? 1u : 0u) + (flags & kFin ? 1u : 0u);
    }
    bool starts() const { return (flags & (kSyn | kAck | kFin | kRst)) == kSyn; }
    bool sane() const { return flags & kSyn ? !(flags & (kFin | kRst)) : flags & (kAck | kRst); }
};

// The window check of van Rooij, "Real stateful TCP packet filtering in IP Filter" (2001)
bool in_window(const Flow* f, bool reply, const Segment& t) {
    const Side &s = f->side[reply], &r = f->side[!reply];
    if (f->loose || !r.window) return true;
    const uint32_t ack = t.flags & kAck && !(t.flags & kRst && !t.ack) ? t.ack : r.end;
    const uint32_t span = s.window > kAckSpan ? s.window : kAckSpan;
    if (before(r.end, ack) || before(ack, r.end - span)) return false;
    return !s.window || (!before(s.limit, t.seq) && !before(t.end, s.end - r.window));
}

void read_scale(const Seen& p, Side* s) {
    const size_t hl = (p.l4[12] >> 4) * 4u, n = hl < p.have ? hl : p.have;
    for (size_t i = 20; i < n && p.l4[i];) {
        const uint8_t* o = p.l4 + i;
        if (*o == 1) {
            ++i;
            continue;
        }
        if (i + 2 > n || o[1] < 2 || i + o[1] > n) return;
        if (o[0] == 3 && o[1] == 3) s->scales = true, s->scale = o[2] < 14 ? o[2] : 14;
        i += o[1];
    }
}

void note_window(Flow* f, bool reply, const Seen& p, const Segment& t) {
    Side &s = f->side[reply], &r = f->side[!reply];
    uint32_t window = t.window;
    if (t.flags & kSyn && !s.window) {
        read_scale(p, &s);
        if (r.window && !(s.scales && r.scales)) s.scale = r.scale = 0;
    } else if (!(t.flags & kSyn)) {
        window <<= s.scale;
    }
    if (!s.window) s.end = t.end, s.limit = t.end + r.window, s.window = 1;
    if (before(s.end, t.end)) s.end = t.end;
    if (t.flags & kRst) return;
    if (window > s.window) s.window = window;
    if (t.flags & kAck && (!r.window || before(r.limit, t.ack + window))) r.limit = t.ack + window;
}

Track find_segment(const Seen& p, Track t) {
    const Segment g(p);
    t.state = kInvalid;
    if (!g.sane()) return t;
    Flow* f = t.flow;
    if (!f) {
        if (g.starts()) t.state = kNew;
        else if (!p.out ? tcp_known(p.dst, p.dport, p.src, p.sport) : !p.in && tcp_known(p.src, p.sport, p.dst, p.dport))
            t.state = kEstablished, t.adopted = true;
        return t;
    }
    if (g.starts() && (f->cls == kClosing || (f->cls == kOpening && !f->replied && !t.reply))) {
        t.fresh = true;
        t.state = kNew;
        return t;
    }
    t.noted = in_window(f, t.reply, g);
    // Either end may have lost the connection: then its SYN and the answers to it have to get through.
    // Do not allow a reverse-direction bare SYN to slip through as kEstablished on an opening flow.
    const bool answers_retry = f->retry && (g.flags & kAck) && g.ack == f->retry;
    if (t.noted || (g.starts() && (f->open || !t.reply)) || answers_retry) t.state = kEstablished;
    if (answers_retry && g.flags & (kSyn | kRst)) t.noted = true;
    // An answer without SYN to the first SYN is about an older connection.
    if (t.reply && !f->side[1].window && !(g.flags & (kSyn | kRst)) && !f->loose) t.noted = false;
    return t;
}

void note_segment(const Seen& p, const Track& t) {
    Flow* f = t.flow;
    const Segment g(p);
    if (!t.noted) {
        if (t.state == kEstablished && g.starts()) f->retry = g.end;
        return;
    }
    Side& s = f->side[t.reply];
    if (f->retry && g.flags & kAck && g.flags & (kSyn | kRst) && g.ack == f->retry) f->loose = f->open = true, f->retry = 0;
    if (g.flags & kRst && (f->loose || !f->open || g.seq == s.end)) f->reset = true;
    if (!f->loose) note_window(f, t.reply, p, g);
    if (p.partial) f->loose = true; // the end of the segment is not known
    if (g.flags & kFin) s.fin = true;
    if (t.reply) f->replied = true;
    else if (f->replied && !(g.flags & (kSyn | kRst))) f->open = true;
    const Side &a = f->side[0], &b = f->side[1];
    touch(f, f->reset || (a.fin && b.fin) ? kClosing : a.fin || b.fin ? kHalfClosed : f->open ? kOpen : kOpening);
}

} // namespace

// --- Connections ---

void track_limit(uint64_t bytes) {
    constexpr uint64_t kMost = SIZE_MAX / 8;
    g_limit = static_cast<size_t>(bytes < kMost ? bytes : kMost);
}

void track_ensure_limit() {
    if (!g_limit) {
        const uint64_t ram = ram_bytes();
        track_limit(ram ? ram / 64 : 4u * 1024u * 1024u);
    }
}

Flow* track_find_flow(const Seen& p, bool* reply) {
    if (p.proto == kNextFrag || p.icmp_error() || (p.icmp() && !asks(p) && !answers(p))) return nullptr;
    Key k;
    const bool swapped = key_of(p, &k);
    Flow* f = find(k);
    if (reply) *reply = f && f->swapped != swapped;
    return f;
}

Flow* track_get_or_create(const Seen& p, bool* reply) {
    if (p.proto == kNextFrag || p.icmp_error() || (p.icmp() && !asks(p) && !answers(p))) return nullptr;
    track_ensure_limit();
    Key k;
    const bool swapped = key_of(p, &k);
    if (Flow* f = find(k)) {
        if (reply) *reply = f->swapped != swapped;
        return f;
    }
    Flow* f = insert<Flow>(k, kOpening);
    if (!f) return nullptr;
    f->swapped = swapped;
    if (p.proto == kProtoTcp) {
        note_window(f, false, p, Segment(p));
        f->loose = p.partial;
    }
    if (reply) *reply = false;
    return f;
}

void track_touch_flow(Flow* f, const Seen& p, bool reply) {
    if (!f) return;
    if (p.proto == kProtoTcp) {
        Track t;
        t.flow = f;
        t.reply = reply;
        t = find_segment(p, t);
        if (t.fresh) {
            f->side[0] = Side{};
            f->side[1] = Side{};
            f->replied = f->open = f->reset = f->loose = false;
            f->retry = 0;
            note_window(f, false, p, Segment(p));
            f->loose = p.partial;
            touch(f, kOpening);
        } else if (t.state != kInvalid) {
            note_segment(p, t);
        }
        return;
    }
    f->replied |= reply;
    touch(f, !f->replied ? kOpening : p.icmp() ? kClosing : kAnswered);
}

NatState* track_flow_nat(const Flow* f) { return f ? f->nat : nullptr; }
void track_set_flow_nat(Flow* f, NatState* ns) { if (f) f->nat = ns; }
bool track_reserve_nat(size_t bytes, const Flow* protect) { return make_room(bytes, protect); }
void track_account_nat(size_t add, size_t sub) {
    g_bytes += add;
    g_bytes = g_bytes > sub ? g_bytes - sub : 0;
}

void track_clear_nat() {
    const bool keep_flows = fw_stateful();
    for (size_t c = kOpening; c < kClasses; ++c) {
        for (Flow* f = g_age[c].oldest; f;) {
            Flow* next = f->newer;
            if (f->nat) {
                NatState* ns = f->nat;
                f->nat = nullptr;
                nat_flow_erase(ns);
                if (!keep_flows) erase(f);
            }
            f = next;
        }
    }
}

Track track_find(const Seen& p) {
    Track t;
    Key k;
    if (p.icmp_error()) { // about a packet of a connection that the receiver has sent
        const uint8_t* q = p.l4 + 8;
        const size_t n = p.have - 8;
        Headers h;
        if (!h.read(q, n) || h.offset || ((q[0] >> 4) == 4) != p.v4) return t;
        Seen s;
        s.in = p.out, s.out = p.in; // the quoted packet went the other way
        s.v4 = p.v4;
        s.src = ip_from(q + (p.v4 ? 12 : 8), p.v4), s.dst = ip_from(q + (p.v4 ? 16 : 24), p.v4);
        s.proto = h.proto;
        s.l4 = q + h.at, s.have = s.size = n - h.at;
        if (!s.read_ports(true) || s.icmp_error() || !(s.src == p.dst)) return t;
        const bool qswapped = key_of(s, &k);
        if (Flow* f = find(k)) {
            if (s.proto == kProtoTcp && !f->loose) {
                if (s.have < 8) return t;
                const uint32_t qseq = rd_be32(s.l4 + 4);
                const bool qreply = f->swapped != qswapped;
                const Side& qs = f->side[qreply];
                const Side& qr = f->side[!qreply];
                const uint32_t span = qr.window > kAckSpan ? qr.window : kAckSpan;
                if (qs.window && (before(qs.end, qseq) || before(qseq, qs.end - span))) return t;
            }
            t.state = kRelated;
        }
        return t;
    }
    if (p.proto == kNextFrag || (p.icmp() && !asks(p) && !answers(p))) return t;
    const bool swapped = key_of(p, &k);
    Flow* f = t.flow = find(k);
    t.reply = f && f->swapped != swapped;
    if (p.proto == kProtoTcp) return find_segment(p, t);
    if (f) t.state = f->replied || t.reply ? kEstablished : kNew;
    else if (!p.icmp() || asks(p)) t.state = kNew;
    return t;
}

bool track_accept(const Seen& p, const Track& t) {
    if (t.flow && !t.fresh) {
        if (p.proto == kProtoTcp) {
            note_segment(p, t);
        } else {
            t.flow->replied |= t.reply;
            touch(t.flow, !t.flow->replied ? kOpening : p.icmp() ? kClosing : kAnswered);
        }
        return true;
    }
    if (t.state != kNew && !t.adopted) return true;
    if (t.flow) erase(t.flow);
    Key k;
    const bool swapped = key_of(p, &k);
    Flow* f = insert<Flow>(k, t.adopted ? kOpen : kOpening);
    if (!f) return false;
    f->swapped = swapped;
    if (t.adopted) f->loose = f->open = f->replied = true;
    else if (p.proto == kProtoTcp) note_window(f, false, p, Segment(p)), f->loose = p.partial;
    return true;
}

void track_clear(bool all) {
    for (size_t c = 0; c < (all ? size_t{kClasses} : size_t{kFragments} + 1); ++c)
        while (g_age[c].oldest) erase(g_age[c].oldest);
    if (all) g_table.reset();
}

void track_timers() {
    for (const Age& a : g_age) while (a.oldest && due(a.oldest->until)) erase(a.oldest);
}

void track_text(Text& out) {
    static constexpr const char* kTcp[] = {"", "opening", "closing", "", "half-closed", "open"};
    for (size_t c = kOpening; c < kClasses; ++c)
        for (const Flow* f = g_age[c].newest; f; f = f->older) {
            const Key& k = f->key;
            Ip from, to;
            __builtin_memcpy(from.b, f->swapped ? k.b : k.a, 16);
            __builtin_memcpy(to.b, f->swapped ? k.a : k.b, 16);
            const uint16_t sport = f->swapped ? k.bport : k.aport, dport = f->swapped ? k.aport : k.bport;
            const bool ports = k.proto == kProtoTcp || k.proto == kProtoUdp;
            if (ports) out.str(k.proto == kProtoTcp ? "tcp " : "udp ");
            else if (k.proto == (from.v4() ? kProtoIcmp : kProtoIcmp6)) out.str(from.v4() ? "icmp " : "icmp6 ");
            else out.num(k.proto).str(" ");
            out.ip(from);
            if (ports) out.str(" port ").num(sport);
            out.str(" to ").ip(to);
            if (ports) out.str(" port ").num(dport);
            else if (sport) out.str(" id ").num(sport);
            out.str(" ").str(k.proto == kProtoTcp ? kTcp[c] : f->replied ? "answered" : "unanswered");
            if (f->nat) nat_flow_text(f->nat, out);
            out.str(" expires ").num(due(f->until) ? 0 : (f->until - g_now + 999) / 1000u).str("\n");
        }
}

void track_summary(Text& out) {
    out.str("# ").num(g_count - g_age[kFragments].count).str(" connections, ").num(g_bytes + g_table.size() * sizeof(Flow*));
    out.str(" of ").num(g_limit).str(" bytes, ").num(g_evicted).str(" evicted\n");
}

// --- Forwarded fragments ---

void fragment_first(const Seen& p, const Headers& h, bool pass) {
    const Key k = fragment_key(p, h);
    auto* d = static_cast<Datagram*>(find(k));
    if (!d && !(d = insert<Datagram>(k, kFragments))) return; // the others wait and expire
    d->decided = true;
    d->pass = pass;
    size_t l4_min = 0;
    if (p.proto == kProtoTcp) {
        const size_t hl = p.have >= 20 ? static_cast<size_t>((p.l4[12] >> 4) * 4u) : 20u;
        l4_min = hl >= 20u ? hl : 20u;
    } else if (p.proto == kProtoUdp || p.icmp()) {
        l4_min = 8u;
    }
    d->floor = static_cast<uint32_t>(h.at - h.part + l4_min);
    touch(d, kFragments);
    if (pass) {
        free_packets(g_released);
        g_released = d->held;
    } else {
        free_packets(d->held);
    }
    d->held = nullptr;
    g_bytes -= d->held_bytes;
    d->held_bytes = 0;
}

bool fragment_later(const uint8_t* pkt, size_t len, const Seen& p, const Headers& h) {
    const Key k = fragment_key(p, h);
    auto* d = static_cast<Datagram*>(find(k));
    if (d && d->decided) return d->pass && h.offset >= d->floor;
    const size_t bytes = sizeof(Packet) + kEthHdr + len;
    if (!make_room(sizeof(Datagram) + bytes)) return false;
    d = static_cast<Datagram*>(find(k)); // it may have made room itself
    if (!d && !(d = insert<Datagram>(k, kFragments))) return false;
    if (d->held_bytes + bytes > 2 * 65535u) { // more than one datagram and its headers
        d->decided = true;
        free_packets(d->held);
        g_bytes -= d->held_bytes;
        d->held_bytes = 0;
        return false;
    }
    auto* q = static_cast<Packet*>(usr::malloc(bytes));
    if (!q) return false;
    q->next = d->held, q->len = len;
    copy_bytes(q->frame + kEthHdr, pkt, len);
    d->held = q;
    d->held_bytes += bytes;
    g_bytes += bytes;
    return false;
}

Packet* fw_released() {
    Packet* p = g_released;
    g_released = nullptr;
    return p;
}

} // namespace net
