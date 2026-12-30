// WireGuard interfaces: configuration, cryptokey routing, timers and packets
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "crypto/key_text.h"
#include "net.h"
#include "noise.h"

namespace net {

using namespace wg;

namespace {

constexpr uint32_t kMtu = 1420, kMaxMtu = 65535 - 80 - 16; // 80 = headers around a packet over IPv6
constexpr size_t kMaxStaged = 256u * 1024u; // per peer, until there is a session
constexpr uint32_t kRetries = kRekeyAttemptMs / kRekeyTimeoutMs, kJitterMs = 333, kNoRandomMs = 250;
constexpr uint32_t kEraseMs = 3 * kRejectAfterMs, kInitiationGapMs = 20;
constexpr uint32_t kLoadUs = 250000, kVisitMs = 50, kVisitBurst = 5; // a quarter of the time in handshakes is a high load

struct Peer;
struct Keys;

struct Entry { // who a receiver index stands for
    uint32_t index = 0;
    Entry* chain = nullptr;
    Peer* peer = nullptr;
    Keys* keys = nullptr; // null: the handshake that goes on
};

struct Keys {
    Entry entry;
    Session s;
};

enum Timer : uint8_t { kRetry, kKeepalive, kSilence, kPersistent, kErase, kTimers };

struct Peer {
    WgTunnel* dev = nullptr;
    Handshake hs;
    Macs macs;
    Entry entry; // of the handshake, while its index is not 0
    Keys *previous = nullptr, *current = nullptr, *next = nullptr;
    Ip ip, src; // endpoint, and our address that it uses
    uint16_t port = 0; // 0 = not known
    Iface* scope = nullptr; // of a link-local endpoint
    Packet *head = nullptr, *tail = nullptr; // wait for a session
    size_t staged = 0;
    uint32_t at[kTimers]{};
    uint8_t armed = 0, tries = 0;
    bool urged = false; // asked for new keys shortly before the end of the old ones
    bool again = false; // another keepalive is due after this one
    bool asked = false, opened = false;
    uint32_t asked_at = 0, opened_at = 0; // last handshake sent and received
    uint16_t interval = 0; // persistent keepalive, seconds
    uint64_t rx = 0, tx = 0, refused = 0;
    uint64_t shaken = 0; // UTC
};

struct Allowed {
    Ip net;
    uint8_t bits;
    Peer* peer;
};

struct Visitor { // a sender of handshakes under load
    Ip net;
    uint32_t ready;
};

}

struct WgTunnel {
    Iface* ifc = nullptr;
    Identity me;
    bool keyed = false;
    uint16_t port = 0;
    Udp* sock = nullptr;
    Vec<Peer*> peers;
    Vec<Allowed> allowed; // longest prefix first, then by address
    Vec<Entry*> buckets;  // by the low bits of the index
    size_t entries = 0;
    CookieJar jar;
    uint32_t work_since = 0, busy_until = 0;
    uint64_t work_us = 0;
    bool busy = false;
    Vec<Visitor> visitors;
    uint64_t stamp_sec = 0; // of the last initiation, so that none has an older one
    uint32_t stamp_nsec = 0;
};

namespace {

Vec<uint8_t> g_out, g_in;
Packet* g_refused = nullptr; // no peer takes them: the sender is told from the timers

uint32_t jitter() { return random32() % (kJitterMs + 1); }

// --- Indices ---

Entry* entry_of(const WgTunnel* t, uint32_t index) {
    if (t->buckets.empty() || !index) return nullptr;
    Entry* e = t->buckets[index & (t->buckets.size() - 1)];
    while (e && e->index != index) e = e->chain;
    return e;
}

void drop_entry(WgTunnel* t, Entry* e) {
    if (!e->index) return;
    Entry** at = &t->buckets[e->index & (t->buckets.size() - 1)];
    while (*at != e) at = &(*at)->chain;
    *at = e->chain;
    e->index = 0;
    --t->entries;
}

bool add_entry(WgTunnel* t, Entry* e, uint32_t index) {
    if (t->entries >= t->buckets.size()) {
        Vec<Entry*> more;
        if (!more.resize(t->buckets.size() ? 2 * t->buckets.size() : 16)) return false;
        for (Entry* b : t->buckets) {
            while (Entry* m = b) {
                b = m->chain;
                Entry*& to = more[m->index & (more.size() - 1)];
                m->chain = to, to = m;
            }
        }
        t->buckets.swap(more);
    }
    e->index = index;
    Entry*& to = t->buckets[index & (t->buckets.size() - 1)];
    e->chain = to, to = e;
    ++t->entries;
    return true;
}

uint32_t new_index(const WgTunnel* t) {
    uint32_t index;
    do index = random32();
    while (!index || entry_of(t, index));
    return index;
}

// --- Allowed IPs ---

// The first entry that is not before `net`/`bits`.
size_t allowed_at(const WgTunnel* t, const Ip& net, uint8_t bits, size_t from = 0) {
    size_t lo = from, hi = t->allowed.size();
    while (lo < hi) {
        const size_t mid = (lo + hi) / 2;
        const Allowed& a = t->allowed[mid];
        if (a.bits != bits ? a.bits > bits : __builtin_memcmp(a.net.b, net.b, 16) < 0) lo = mid + 1;
        else hi = mid;
    }
    return lo;
}

Peer* peer_for(const WgTunnel* t, const Ip& ip) {
    const uint8_t least = ip.v4() ? kV4Bits : 0;
    for (size_t i = 0; i < t->allowed.size() && t->allowed[i].bits >= least;) {
        const uint8_t bits = t->allowed[i].bits;
        const Ip net = mask_ip(ip, bits);
        i = allowed_at(t, net, bits, i);
        if (i < t->allowed.size() && t->allowed[i].bits == bits && t->allowed[i].net == net) return t->allowed[i].peer;
        if (!bits) break;
        Ip none;
        i = allowed_at(t, none, static_cast<uint8_t>(bits - 1), i);
    }
    return nullptr;
}

bool allow(WgTunnel* t, const Allowed& n) { // takes it from another peer
    const size_t i = allowed_at(t, n.net, n.bits);
    if (i < t->allowed.size() && t->allowed[i].bits == n.bits && t->allowed[i].net == n.net) {
        t->allowed[i].peer = n.peer;
        return true;
    }
    if (!route_add(n.net, n.bits, Ip{}, t->ifc, t->ifc->metric(), Origin::kPeer, kForever) || !t->allowed.push(n)) return false;
    for (size_t k = t->allowed.size() - 1; k > i; --k) t->allowed[k] = t->allowed[k - 1];
    t->allowed[i] = n;
    return true;
}

void disallow(WgTunnel* t, const Peer* p) {
    const Origin origin = Origin::kPeer;
    size_t k = 0;
    for (size_t i = 0; i < t->allowed.size(); ++i) {
        const Allowed a = t->allowed[i];
        if (a.peer != p) t->allowed[k++] = a;
        else (void)route_del(a.net, a.bits, t->ifc, nullptr, &origin);
    }
    while (t->allowed.size() > k) t->allowed.pop();
}

// --- Timers and sessions ---

bool is_armed(const Peer* p, Timer t) { return p->armed & (1u << t); }
void disarm(Peer* p, Timer t) { p->armed &= static_cast<uint8_t>(~(1u << t)); }

void arm(Peer* p, Timer t, uint32_t ms) {
    p->at[t] = g_now + ms;
    p->armed |= static_cast<uint8_t>(1u << t);
    wake_at(p->at[t]);
}

// Any authenticated packet, handshakes included
void traversed(Peer* p) {
    if (p->interval) arm(p, kPersistent, p->interval * 1000u);
}

void note_sent(Peer* p) {
    disarm(p, kKeepalive);
    traversed(p);
}

void note_received(Peer* p) {
    disarm(p, kSilence);
    traversed(p);
}

void drop_keys(WgTunnel* t, Keys*& k) {
    if (k) drop_entry(t, &k->entry);
    destroy(k);
    k = nullptr;
}

void drop_staged(Peer* p) {
    while (Packet* q = p->head) {
        p->head = q->next;
        usr::free(q);
    }
    p->tail = nullptr;
    p->staged = 0;
}

void erase_keys(Peer* p) {
    drop_keys(p->dev, p->previous);
    drop_keys(p->dev, p->current);
    drop_keys(p->dev, p->next);
    drop_entry(p->dev, &p->entry);
    p->hs.forget();
    p->asked = false;
}

void shaken(Peer* p) {
    uint32_t nsec;
    disarm(p, kRetry);
    p->tries = 0;
    p->urged = false;
    if (!utc_time(&p->shaken, &nsec)) p->shaken = 0;
}

// Room for `n` bytes with the headers of UDP and below in front.
uint8_t* out_buffer(size_t n) {
    static constexpr size_t kRoom = (kUdpRoom + 15) & ~size_t{15};
    if (g_out.size() < kRoom + n && !g_out.resize(kRoom + n)) return nullptr;
    return g_out.data() + kRoom;
}

bool send_to_peer(Peer* p, uint8_t* msg, size_t n) {
    if (!p->port || !p->dev->sock) return false;
    if (!p->src.any() && !iface_of(p->src)) p->src = Ip{}; // the address has gone
    p->tx += n;
    return udp_send_in_place(p->dev->sock, p->src, p->ip, p->port, p->scope, msg, n) >= 0;
}

// Sends an initiation unless one went out within the last seconds.
void ask(Peer* p, bool retry) {
    WgTunnel* t = p->dev;
    if (!retry) p->tries = 0;
    if (!t->sock || !p->port || !p->hs.usable || (p->asked && g_now - p->asked_at < kRekeyTimeoutMs)) return;
    uint8_t eph[kKey], stamp[kStamp];
    uint64_t sec = 0;
    uint32_t nsec = 0;
    uint8_t* msg = out_buffer(kInitiationSize);
    if (!msg || !utc_time(&sec, &nsec) || !secure_random(eph, sizeof(eph))) {
        if (retry && p->tries) --p->tries;
        return arm(p, kRetry, kNoRandomMs);
    }
    nsec &= ~((1u << 24) - 1); // tells less about our clock
    if (sec < t->stamp_sec || (sec == t->stamp_sec && nsec <= t->stamp_nsec)) {
        sec = t->stamp_sec, nsec = t->stamp_nsec + (1u << 24);
        if (nsec >= 1000000000u) ++sec, nsec = 0;
    }
    t->stamp_sec = sec, t->stamp_nsec = nsec;
    tai64n(stamp, sec, nsec);
    drop_entry(t, &p->entry);
    const uint32_t index = new_index(t);
    if (p->hs.initiate(t->me, eph, stamp, index, msg) && add_entry(t, &p->entry, index)) {
        p->macs.seal(msg, kInitiationSize, g_now);
        p->asked = true, p->asked_at = g_now;
        note_sent(p);
        arm(p, kRetry, kRekeyTimeoutMs + jitter());
        (void)send_to_peer(p, msg, kInitiationSize);
    }
    crypto::wipe(eph, sizeof(eph));
}

bool can_send(const Keys* k) { return k && g_now - k->s.born < kRejectAfterMs && k->s.sent < kRejectAfterMessages; }

// An empty packet is a keepalive.
bool transmit(Peer* p, const uint8_t* pkt, size_t n) {
    Keys* k = p->current;
    if (!can_send(k)) return false;
    uint8_t* msg = out_buffer(n + Session::kOverhead);
    if (!msg) return false;
    (void)send_to_peer(p, msg, k->s.seal(msg, pkt, n, p->dev->ifc->mtu4));
    note_sent(p);
    if (n && !is_armed(p, kSilence)) arm(p, kSilence, kKeepaliveMs + kRekeyTimeoutMs + jitter());
    if (k->s.sent > kRekeyAfterMessages || (k->s.initiator && g_now - k->s.born > kRekeyAfterMs)) ask(p, false);
    return true;
}

void send_staged(Peer* p) {
    while (Packet* q = p->head) {
        if (!transmit(p, q->frame + kEthHdr, q->len)) return ask(p, false);
        p->head = q->next;
        if (!p->head) p->tail = nullptr;
        p->staged -= q->len;
        usr::free(q);
    }
}

void keepalive(Peer* p) {
    if (p->head) return send_staged(p);
    if (!transmit(p, nullptr, 0)) ask(p, false);
}

// The finished handshake becomes a session.
bool begin_session(Peer* p) {
    WgTunnel* t = p->dev;
    Keys* k = make<Keys>();
    if (!k || !p->hs.derive(&k->s, g_now)) {
        destroy(k);
        return false;
    }
    drop_entry(t, &p->entry);
    k->entry.peer = p, k->entry.keys = k;
    if (!add_entry(t, &k->entry, k->s.local)) {
        destroy(k);
        return false;
    }
    if (!k->s.initiator) { // the peer uses it first, which proves that it has the keys
        drop_keys(t, p->next);
        drop_keys(t, p->previous);
        p->next = k;
    } else {
        drop_keys(t, p->previous);
        if (p->next) {
            p->previous = p->next, p->next = nullptr;
            drop_keys(t, p->current);
        } else {
            p->previous = p->current;
        }
        p->current = k;
    }
    arm(p, kErase, kEraseMs);
    return true;
}

void fire(Peer* p, Timer timer) {
    disarm(p, timer);
    switch (timer) {
    case kRetry:
        if (p->tries >= kRetries) { // the next packet tries again
            disarm(p, kKeepalive);
            drop_staged(p);
            if (!is_armed(p, kErase)) arm(p, kErase, kEraseMs);
            return;
        }
        ++p->tries;
        p->src = Ip{};
        return ask(p, true);
    case kKeepalive:
        keepalive(p);
        if (p->again) p->again = false, arm(p, kKeepalive, kKeepaliveMs);
        return;
    case kSilence:
        p->src = Ip{};
        return ask(p, false);
    case kPersistent:
        if (!p->interval) return;
        arm(p, kPersistent, p->interval * 1000u);
        return keepalive(p);
    default:
        return erase_keys(p);
    }
}

// --- Input ---

void set_endpoint(Peer* p, const Rx& rx, uint16_t port) {
    p->ip = rx.src, p->src = rx.dst;
    p->port = port;
    p->scope = rx.src.link_local() ? rx.ifc : nullptr;
}

bool under_load(WgTunnel* t) {
    if (g_now - t->work_since >= 1000) t->work_since = g_now, t->work_us = 0;
    if (t->work_us >= kLoadUs) t->busy = true, t->busy_until = g_now + 1000;
    if (t->busy && due(t->busy_until)) t->busy = false, t->visitors.reset();
    return t->busy;
}

// Under load an address gets 20 handshakes a second, in bursts of 5; IPv6 is counted by /64.
bool may_visit(WgTunnel* t, const Ip& ip) {
    const Ip net = ip.v4() ? ip : mask_ip(ip, 64);
    size_t k = 0;
    Visitor* found = nullptr;
    for (size_t i = 0; i < t->visitors.size(); ++i) {
        if (due(t->visitors[i].ready)) continue;
        t->visitors[k] = t->visitors[i];
        if (t->visitors[k].net == net) found = &t->visitors[k];
        ++k;
    }
    while (t->visitors.size() > k) t->visitors.pop();
    if (!found) {
        constexpr size_t kMaxVisitors = 4096u;
        if (t->visitors.size() >= kMaxVisitors) return false;
        return t->visitors.push(Visitor{net, g_now + kVisitMs});
    }
    if (found->ready - g_now > (kVisitBurst - 1) * kVisitMs) return false;
    found->ready += kVisitMs;
    return true;
}

void answer_initiation(WgTunnel* t, const Rx& rx, uint16_t port, const uint8_t* msg) {
    Opened o;
    if (!open_initiation(t->me, msg, &o)) return;
    Peer* p = nullptr;
    for (Peer* q : t->peers) if (!__builtin_memcmp(q->hs.peer, o.sender, kKey)) p = q;
    if (!p || (p->opened && g_now - p->opened_at < kInitiationGapMs) || !p->hs.accept(msg, o)) return;
    drop_entry(t, &p->entry); // of our own initiation, if there is one
    p->opened = true, p->opened_at = g_now;
    set_endpoint(p, rx, port);
    p->rx += kInitiationSize;
    note_received(p);
    uint8_t eph[kKey];
    uint8_t* out = out_buffer(kResponseSize);
    if (out && secure_random(eph, sizeof(eph)) && p->hs.respond(eph, new_index(t), out)) {
        p->macs.seal(out, kResponseSize, g_now);
        if (begin_session(p)) {
            p->asked = true, p->asked_at = g_now;
            note_sent(p);
            (void)send_to_peer(p, out, kResponseSize);
        }
    }
    crypto::wipe(eph, sizeof(eph));
}

void take_response(WgTunnel* t, const Rx& rx, uint16_t port, const uint8_t* msg) {
    const Entry* e = entry_of(t, abi::rd_le32(msg + 8));
    Peer* p = e && !e->keys ? e->peer : nullptr;
    if (!p || !p->hs.finish(t->me, msg) || !begin_session(p)) return;
    set_endpoint(p, rx, port);
    p->rx += kResponseSize;
    note_received(p);
    shaken(p);
    keepalive(p); // or what waits: the peer needs a packet before it can send
}

void handshake_input(WgTunnel* t, const Rx& rx, uint16_t port, const uint8_t* msg, size_t n) {
    if (!CookieJar::mac1_ok(t->me, msg, n)) return;
    if (under_load(t)) {
        uint8_t from[18], random[kKey];
        __builtin_memcpy(from, rx.src.b, 16);
        wr_be16(from + 16, port);
        if (t->jar.stale(g_now)) {
            if (!secure_random(random, sizeof(random))) return;
            t->jar.renew(random, g_now);
        }
        if (!t->jar.mac2_ok(msg, n, from, sizeof(from), g_now)) {
            uint8_t* out = out_buffer(kCookieSize);
            if (!out || !secure_random(random, 24)) return;
            t->jar.reply(t->me, out, msg, n, random, from, sizeof(from));
            (void)udp_send_in_place(t->sock, rx.dst, rx.src, port, rx.src.link_local() ? rx.ifc : nullptr, out, kCookieSize);
            return;
        }
        if (!may_visit(t, rx.src)) return;
    }
    const uint64_t begin = usr::clock_us(g_ring);
    if (msg[0] == kInitiation) answer_initiation(t, rx, port, msg);
    else take_response(t, rx, port, msg);
    t->work_us += usr::clock_us(g_ring) - begin;
}

// The length of the IP packet in `n` bytes, 0 for none; `src` is its sender.
size_t inner_packet(const uint8_t* p, size_t n, Ip* src) {
    const bool v4 = n >= 20 && (p[0] >> 4) == 4;
    if (!v4 && (n < 40 || (p[0] >> 4) != 6)) return 0;
    *src = ip_from(v4 ? p + 12 : p + 8, v4);
    const size_t len = v4 ? rd_be16(p + 2) : 40u + rd_be16(p + 4);
    return len <= n && len >= (v4 ? 20u : 40u) ? len : 0;
}

void data_input(WgTunnel* t, const Rx& rx, uint16_t port, const uint8_t* msg, size_t n) {
    const Entry* e = entry_of(t, abi::rd_le32(msg + 4));
    Keys* k = e ? e->keys : nullptr;
    if (!k || g_now - k->s.born >= kRejectAfterMs) return;
    if (g_in.size() < n && !g_in.resize(n)) return;
    Peer* p = e->peer;
    if (!k->s.open(g_in.data(), msg, n)) return;
    set_endpoint(p, rx, port);
    p->rx += n;
    note_received(p);
    if (k == p->next) {
        drop_keys(t, p->previous);
        p->previous = p->current;
        p->current = k;
        p->next = nullptr;
        shaken(p);
        send_staged(p);
    }
    if (!p->urged && k->s.initiator && k == p->current && g_now - k->s.born > kRejectAfterMs - kKeepaliveMs - kRekeyTimeoutMs) {
        p->urged = true;
        ask(p, false);
    }
    if (n == kDataHeader + kTag) return;
    if (is_armed(p, kKeepalive)) p->again = true;
    else arm(p, kKeepalive, kKeepaliveMs);
    Ip src;
    const size_t len = inner_packet(g_in.data(), n - kDataHeader - kTag, &src);
    if (!len || peer_for(t, src) != p) {
        ++p->refused;
        return;
    }
    Iface* ifc = t->ifc;
    ++ifc->rx_frames;
    ifc->rx_bytes += len;
    if (ifc->captures) capture_packet(ifc, g_in.data(), len, abi::CaptureDirection::kRx);
    ip_input(ifc, g_in.data(), len, false);
}

void wg_input(void* ctx, const Rx& rx, uint16_t port, const uint8_t* msg, size_t n) {
    auto* t = static_cast<WgTunnel*>(ctx);
    if (n < kDataHeader + kTag || rx.group || rx.ifc->tunnel) return; // no tunnel in a tunnel
    const uint32_t type = abi::rd_le32(msg);
    if (type == kTransport) return data_input(t, rx, port, msg, n);
    if ((type == kInitiation && n == kInitiationSize) || (type == kResponse && n == kResponseSize)) return handshake_input(t, rx, port, msg, n);
    if (type != kCookieReply || n != kCookieSize) return;
    if (const Entry* e = entry_of(t, abi::rd_le32(msg + 4))) (void)e->peer->macs.take_cookie(msg, g_now);
}

// --- Configuration ---

void quiet(Peer* p) {
    erase_keys(p);
    drop_staged(p);
    p->armed = 0;
}

void remove_peer(WgTunnel* t, size_t i) {
    Peer* p = t->peers[i];
    quiet(p);
    disallow(t, p);
    t->peers[i] = t->peers.back();
    t->peers.pop();
    destroy(p);
}

// The socket is open while the interface is up and has a key.
int32_t refresh(WgTunnel* t) {
    const bool want = t->ifc->up && t->keyed;
    if (!want) {
        for (Peer* p : t->peers) quiet(p);
        udp_free(t->sock);
        t->sock = nullptr;
    } else if (!t->sock) {
        Udp* u = udp_create();
        if (!u) return abi::kErrNoMem;
        if (const int32_t e = udp_bind(u, Ip{}, t->port); e < 0) {
            udp_free(u);
            return e;
        }
        u->sink = wg_input, u->ctx = t;
        t->sock = u;
        for (Peer* p : t->peers) if (p->interval) keepalive(p);
    }
    t->ifc->link = t->sock != nullptr;
    return abi::kErrOk;
}

int32_t set_port(WgTunnel* t, uint16_t port) {
    if (t->sock && port && port != t->sock->lport)
        if (const int32_t e = udp_bind(t->sock, Ip{}, port); e < 0) return e;
    t->port = port;
    return abi::kErrOk;
}

int32_t set_key(WgTunnel* t, const uint8_t key[kKey]) {
    Identity me;
    if (!me.set(key)) return abi::kErrInval;
    if (t->keyed && crypto::equal(me.secret, t->me.secret, kKey)) return refresh(t);
    t->me = me;
    t->keyed = true;
    for (size_t i = t->peers.size(); i-- > 0;) {
        Peer* p = t->peers[i];
        if (!__builtin_memcmp(p->hs.peer, t->me.pub, kKey)) { // ourselves
            remove_peer(t, i);
            continue;
        }
        erase_keys(p);
        p->hs.meet(t->me, p->hs.peer);
    }
    return refresh(t);
}

// "1.2.3.4:51820", "[fd00::1]:51820" or "[fe80::1%eth0]:51820"
bool parse_wg_endpoint(const char* s, size_t n, Ip* ip, uint16_t* port, Iface** scope) {
    size_t e = n;
    while (e && s[e - 1] != ':') --e;
    uint32_t v = 0;
    if (!e || !parse_num(s + e, n - e, 65535, &v) || !v) return false;
    *port = static_cast<uint16_t>(v);
    size_t a = 0, b = e - 1;
    const bool v6 = b > 1 && s[0] == '[' && s[b - 1] == ']';
    if (v6) ++a, --b;
    size_t z = a;
    while (z < b && s[z] != '%') ++z;
    if (z < b && !(*scope = iface_named(s + z + 1, b - z - 1))) return false;
    return parse_ip(s + a, z - a, ip) && ip->v4() != v6 && !ip->any() && !ip->multicast() && !ip->broadcast();
}

struct PeerChange {
    bool remove = false, psk = false, endpoint = false, interval = false, nets = false, more = false;
    uint8_t psk_key[kKey]{};
    Ip ip;
    uint16_t port = 0, seconds = 0;
    Iface* scope = nullptr;
    Vec<Allowed> allowed;
    ~PeerChange() { crypto::wipe(psk_key, sizeof(psk_key)); }
};

// A list with commas; "+" in front adds to the old one.
bool parse_nets(const char* s, size_t n, PeerChange* c) {
    c->nets = true;
    if (n && s[0] == '+') c->more = true, ++s, --n;
    while (n) {
        size_t e = 0;
        while (e < n && s[e] != ',') ++e;
        Allowed a{};
        if (e) {
            if (!parse_prefix(s, e, &a.net, &a.bits)) return false;
            a.net = mask_ip(a.net, a.bits);
            if (!c->allowed.push(a)) return false;
        }
        if (e < n) ++e;
        s += e, n -= e;
    }
    return true;
}

bool parse_peer(Words& w, PeerChange* c) {
    const char* p;
    size_t n;
    uint32_t v = 0;
    while (w.p < w.end) {
        if (w.next_is("remove")) {
            c->remove = true;
        } else if (w.next_is("preshared-key")) { // all zeros: none
            if (!w.next(&p, &n) || !crypto::key_from_text(c->psk_key, p, n)) return false;
            c->psk = true;
        } else if (w.next_is("endpoint")) {
            if (!w.next(&p, &n) || !parse_wg_endpoint(p, n, &c->ip, &c->port, &c->scope)) return false;
            c->endpoint = true;
        } else if (w.next_is("persistent-keepalive")) {
            if (!w.next(&p, &n) || (!word_is(p, n, "off") && !parse_num(p, n, 65535, &v))) return false;
            c->interval = true;
            c->seconds = static_cast<uint16_t>(v);
        } else if (w.next_is("allowed-ips")) {
            if (!w.next(&p, &n) || !parse_nets(p, n, c)) return false;
        } else {
            return !w.next(&p, &n);
        }
    }
    return true;
}

int32_t change_peer(WgTunnel* t, const uint8_t key[kKey], const PeerChange& c) {
    size_t i = 0;
    while (i < t->peers.size() && __builtin_memcmp(t->peers[i]->hs.peer, key, kKey)) ++i;
    Peer* p = i < t->peers.size() ? t->peers[i] : nullptr;
    if (c.remove) {
        if (p) remove_peer(t, i);
        return abi::kErrOk;
    }
    if (!p) {
        if (t->keyed && !__builtin_memcmp(t->me.pub, key, kKey)) return abi::kErrInval;
        p = make<Peer>();
        if (!p || !t->peers.push(p)) {
            destroy(p);
            return abi::kErrNoMem;
        }
        p->dev = t;
        p->entry.peer = p;
        p->hs.meet(t->me, key);
        p->macs.meet(key);
    }
    if (c.psk) __builtin_memcpy(p->hs.psk, c.psk_key, kKey);
    if (c.endpoint) p->ip = c.ip, p->port = c.port, p->scope = c.scope, p->src = Ip{};
    if (c.nets) {
        if (!c.more) disallow(t, p);
        bool ok = true;
        for (const Allowed& a : c.allowed) ok &= allow(t, Allowed{a.net, a.bits, p});
        if (!ok) return abi::kErrNoMem;
    }
    if (c.interval) {
        p->interval = c.seconds;
        disarm(p, kPersistent);
    }
    if (p->interval && t->sock) keepalive(p);
    else if (p->head) send_staged(p);
    return abi::kErrOk;
}

void key_text(Text& t, const uint8_t key[kKey]) {
    char s[crypto::kKeyText];
    crypto::key_to_text(s, key);
    t.bytes(s, sizeof(s));
}

}

int32_t wg_add(const char* name, size_t n) {
    uint32_t unit = 0;
    if (!starts_with(name, n, "wg") || n > 7 || !parse_num(name + 2, n - 2, 65535, &unit) || (n > 3 && name[2] == '0')) return abi::kErrInval;
    if (iface_named(name, n)) return abi::kErrExists;
    Iface* ifc = make<Iface>();
    WgTunnel* t = make<WgTunnel>();
    if (!ifc || !t || !g_ifaces.push(ifc)) {
        destroy(ifc);
        destroy(t);
        return abi::kErrNoMem;
    }
    __builtin_memcpy(ifc->name, name, n);
    ifc->kind = IfKind::kWireguard;
    ifc->unit = unit;
    ifc->tunnel = t;
    ifc->mtu = kMaxMtu;
    ifc->mtu4 = ifc->mtu6 = kMtu;
    ifc->use_dhcp = false;
    ifc->created = g_now;
    t->ifc = ifc;
    return abi::kErrOk;
}

void wg_free(Iface* ifc) {
    WgTunnel* t = ifc->tunnel;
    if (!t) return;
    udp_free(t->sock);
    while (t->peers.size()) remove_peer(t, t->peers.size() - 1);
    destroy(t);
    ifc->tunnel = nullptr;
}

void wg_detach(const Iface* ifc) {
    for (const Iface* i : g_ifaces) {
        if (!i->tunnel) continue;
        for (Peer* p : i->tunnel->peers) if (p->scope == ifc) p->scope = nullptr, p->port = 0;
    }
}

int32_t wg_set_up(Iface* ifc, bool up) {
    ifc->up = up;
    return refresh(ifc->tunnel);
}

// "private-key <key>", "listen-port <port>", "replace-peers", in one command if wanted, or
// "peer <key> [remove] [preshared-key <key>] [endpoint <ip>:<port>] [persistent-keepalive <s>] [allowed-ips <a>/<n>,...]"
int32_t wg_command(Iface* ifc, Words& w) {
    WgTunnel* t = ifc->tunnel;
    const char* p;
    size_t n;
    uint8_t key[kKey]{};
    if (w.next_is("peer")) {
        PeerChange c;
        if (!w.next(&p, &n) || !crypto::key_from_text(key, p, n) || !parse_peer(w, &c)) return abi::kErrInval;
        return change_peer(t, key, c);
    }
    bool keyed = false, listen = false, replace = false;
    uint32_t port = 0;
    int32_t e = abi::kErrOk;
    while (e == abi::kErrOk && w.p < w.end) {
        if (w.next_is("private-key")) e = (keyed = w.next(&p, &n) && crypto::key_from_text(key, p, n)) ? abi::kErrOk : abi::kErrInval;
        else if (w.next_is("listen-port")) e = (listen = w.next(&p, &n) && parse_num(p, n, 65535, &port)) ? abi::kErrOk : abi::kErrInval;
        else if (w.next_is("replace-peers")) replace = true;
        else if (w.next(&p, &n)) e = abi::kErrInval;
    }
    if (!keyed && !listen && !replace) e = abi::kErrInval;
    if (e == abi::kErrOk && listen) e = set_port(t, static_cast<uint16_t>(port));
    if (e == abi::kErrOk && replace) {
        while (t->peers.size()) remove_peer(t, t->peers.size() - 1);
    }
    if (e == abi::kErrOk && keyed) e = set_key(t, key);
    crypto::wipe(key, sizeof(key));
    return e;
}

bool wg_output(Iface* ifc, const uint8_t* pkt, size_t len) {
    WgTunnel* t = ifc->tunnel;
    if (!ifc->online()) return false;
    const bool v4 = (pkt[0] >> 4) == 4;
    if (!v4) ++ifc->tx6;
    ++ifc->tx_frames;
    ifc->tx_bytes += len;
    if (ifc->captures) capture_packet(ifc, pkt, len, abi::CaptureDirection::kTx);
    Peer* p = peer_for(t, ip_from(v4 ? pkt + 16 : pkt + 24, v4));
    if (p && p->port && !p->head && transmit(p, pkt, len)) return true;
    Packet* q = keep_packet(pkt, len);
    if (!q) return false;
    if (!p || !p->port) {
        q->next = g_refused, g_refused = q;
        wake_at(g_now);
        return false;
    }
    (p->tail ? p->tail->next : p->head) = q;
    p->tail = q;
    p->staged += len;
    while (p->staged > kMaxStaged && p->head != q) { // new ones are worth more
        Packet* old = p->head;
        p->head = old->next;
        p->staged -= old->len;
        usr::free(old);
    }
    ask(p, false);
    return true;
}

void wg_timers() {
    while (Packet* q = g_refused) {
        g_refused = q->next;
        ip_undeliverable(q->frame + kEthHdr, q->len);
        usr::free(q);
    }
    for (const Iface* i : g_ifaces) {
        if (!i->tunnel || !i->tunnel->sock) continue;
        for (Peer* p : i->tunnel->peers) {
            for (uint8_t k = 0; k < kTimers; ++k) {
                const Timer timer = static_cast<Timer>(k);
                if (!is_armed(p, timer)) continue;
                if (due(p->at[k])) fire(p, timer);
                else wake_at(p->at[k]);
            }
        }
    }
}

// In the form of wg(8). The secret keys are never shown.
void wg_text(const Iface* ifc, Text& out) {
    const WgTunnel* t = ifc->tunnel;
    uint64_t now = 0;
    uint32_t nsec = 0;
    (void)utc_time(&now, &nsec);
    out.str("interface: ").str(ifc->name).str("\n");
    if (t->keyed) {
        out.str("  public key: ");
        key_text(out, t->me.pub);
        out.str("\n  private key: (hidden)\n");
    }
    if (t->sock || t->port) out.str("  listening port: ").num(t->sock ? t->sock->lport : t->port).str("\n");
    static constexpr uint8_t kNone[kKey]{};
    for (const Peer* p : t->peers) {
        out.str("\npeer: ");
        key_text(out, p->hs.peer);
        out.str("\n");
        if (!crypto::equal(p->hs.psk, kNone, kKey)) out.str("  preshared key: (hidden)\n");
        if (p->port) {
            out.str(p->ip.v4() ? "  endpoint: " : "  endpoint: [").ip(p->ip);
            if (p->scope) out.str("%").str(p->scope->name);
            out.str(p->ip.v4() ? ":" : "]:").num(p->port).str("\n");
        }
        out.str("  allowed ips: ");
        bool any = false;
        for (const Allowed& a : t->allowed) if (a.peer == p) out.str(any ? ", " : "").prefix(a.net, a.bits), any = true;
        out.str(any ? "\n" : "(none)\n");
        if (p->shaken) out.str("  latest handshake: ").num(now > p->shaken ? now - p->shaken : 0).str(" seconds ago\n");
        if (p->rx || p->tx) out.str("  transfer: ").num(p->rx).str(" B received, ").num(p->tx).str(" B sent\n");
        if (p->refused) out.str("  refused: ").num(p->refused).str(" packets from other than the allowed ips\n");
        if (p->interval) out.str("  persistent keepalive: every ").num(p->interval).str(" seconds\n");
    }
}

} // namespace net
