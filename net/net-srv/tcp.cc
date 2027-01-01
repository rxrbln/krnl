// TCP (RFC 9293) with window scaling, RFC 5681/6582 congestion control and RFC 6298 retransmission
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "crypto/siphash.h"
#include "net.h"

namespace net {

struct Conn {
    TcpState state = TcpState::kClosed;
    int32_t err = abi::kErrOk;
    bool single_family = false;
    bool used = false;     // connected or announced before
    bool released = false; // no files: what arrives is discarded
#if !defined(KRNL_INTERACTIVE)
    bool builtin = false;  // selftest responder on 127.0.0.1:80 (non-interactive test builds only)
#endif
    bool hashed = false, dirty = false;
    Ip local, remote;
    uint16_t lport = 0, rport = 0;
    Iface* ifc = nullptr; // for link-local peers
    Conn* next = nullptr; // in the hash chain

    // Sending: the ring holds everything from `una` on.
    uint8_t* sbuf = nullptr;
    uint32_t scap = 0, sat = 0, slen = 0;
    uint32_t iss = 0, una = 0, nxt = 0, max = 0;
    uint32_t wnd = 0, wl1 = 0, wl2 = 0, max_wnd = 0;
    uint32_t cwnd = 0, ssthresh = 0x7FFFFFFFu, grown = 0, recover = 0, dupacks = 0;
    uint32_t mss = 536;
    uint8_t peer_ws = 0, our_ws = 0;
    bool scaled = false, recovering = false, fin_queued = false, fin_sent = false;

    uint32_t srtt = 0, rttvar = 0, rto = 1000; // milliseconds, srtt times 8, rttvar times 4
    bool timing = false, timer = false;
    uint32_t timed_seq = 0, timed_at = 0, timer_at = 0, tries = 0, progress = 0;

    // Receiving: in-order data at `rat`, later data behind it at its distance from `rcv`.
    uint8_t* rbuf = nullptr;
    uint32_t rcap = 0, want_rcap = 0, rat = 0, rlen = 0;
    uint32_t irs = 0, rcv = 0, adv = 0; // `adv` = end of the window told to the peer
    Spans later;
    bool fin_known = false, peer_fin = false, ack_due = false;
    uint8_t ack_segs = 0; // unacknowledged in-order segments
    uint32_t ack_at = 0;
    uint32_t fin_seq = 0;
    uint32_t die_at = 0; // of a released connection
    bool dying = false;

    // Listening
    Conn* parent = nullptr;
    Vec<Conn*> ready;
    uint32_t half_open = 0;

    uint64_t tx = 0, rx = 0;
    uint32_t segs = 0, dups = 0, ooo = 0, resent = 0, acks = 0;
};

namespace {

constexpr uint8_t kFin = 1, kSyn = 2, kRst = 4, kPsh = 8, kAck = 16;
constexpr size_t kHdr = 20;
constexpr uint32_t kMinRto = 50, kMaxRto = 60000, kGiveUp = 120000, kLinger = 30000, kTimeWait = 5000;
constexpr uint32_t kSynTries = 4, kBacklog = 128, kMaxHalfOpen = 256;
constexpr bool kSmall = sizeof(void*) == 4;
constexpr uint32_t kMaxRecv = kSmall ? 131072u : 1048576u;
constexpr uint32_t kSendLimit = kSmall ? 131072u : 1048576u; // a blocking write returns at this backlog
constexpr uint32_t kSendMax = kSendLimit * 16u;
constexpr uint16_t kFirstPort = 32768, kPorts = 28232;

Vec<Conn*> g_all, g_listen, g_dirty, g_hash;
size_t g_hashed = 0;
uint64_t g_hash_key[2]{}, g_isn_key[2]{};
bool g_hash_keyed = false, g_isn_keyed = false;
uint32_t g_chal_tokens = 100, g_chal_at = 0;

bool before(uint32_t a, uint32_t b) { return static_cast<int32_t>(a - b) < 0; }
bool synchronized(const Conn* c) { return c->state >= TcpState::kEstablished; }

void pack_tuple(uint64_t w[5], const Ip& local, uint16_t lport, const Ip& remote, uint16_t rport) {
    __builtin_memcpy(w, local.b, 16);
    __builtin_memcpy(w + 2, remote.b, 16);
    w[4] = (static_cast<uint64_t>(lport) << 16) | rport;
}

uint32_t tuple_hash(const Ip& local, uint16_t lport, const Ip& remote, uint16_t rport) {
    if (!g_hash_keyed) (void)init_siphash_key(g_hash_key), g_hash_keyed = true;
    uint64_t w[5];
    pack_tuple(w, local, lport, remote, rport);
    return static_cast<uint32_t>(crypto::siphash<1, 3>(g_hash_key, w, 5));
}

// RFC 6528: cryptographic ISN with separate secret key + 4us monotonic clock.
uint32_t isn_for(const Ip& local, uint16_t lport, const Ip& remote, uint16_t rport) {
    if (!g_isn_keyed) g_isn_keyed = init_siphash_key(g_isn_key); // a guessed key serves one connection
    uint64_t w[5];
    pack_tuple(w, local, lport, remote, rport);
    return static_cast<uint32_t>(crypto::siphash<2, 4>(g_isn_key, w, 5)) + g_now * 250u;
}

void chain(Conn* c) {
    Conn*& head = g_hash[tuple_hash(c->local, c->lport, c->remote, c->rport) & (g_hash.size() - 1)];
    c->next = head;
    head = c;
}

bool hash_add(Conn* c) {
    if (g_hashed >= g_hash.size()) {
        Vec<Conn*> old;
        const size_t n = g_hash.size() ? 2 * g_hash.size() : 64;
        Vec<Conn*> bigger;
        if (!bigger.resize(n)) return false;
        old = static_cast<Vec<Conn*>&&>(g_hash);
        g_hash = static_cast<Vec<Conn*>&&>(bigger);
        for (Conn* h : old)
            while (h) {
                Conn* following = h->next;
                chain(h);
                h = following;
            }
    }
    chain(c);
    c->hashed = true;
    ++g_hashed;
    return true;
}

void hash_del(Conn* c) {
    if (!c->hashed) return;
    Conn** p = &g_hash[tuple_hash(c->local, c->lport, c->remote, c->rport) & (g_hash.size() - 1)];
    while (*p != c) p = &(*p)->next;
    *p = c->next;
    c->hashed = false;
    --g_hashed;
}

Conn* lookup(const Ip& local, uint16_t lport, const Ip& remote, uint16_t rport) {
    if (g_hash.empty()) return nullptr;
    Conn* c = g_hash[tuple_hash(local, lport, remote, rport) & (g_hash.size() - 1)];
    while (c && (c->lport != lport || c->rport != rport || !(c->local == local) || !(c->remote == remote))) c = c->next;
    return c;
}

Conn* listener(const Ip& ip, uint16_t port) {
    for (Conn* c : g_listen) if (c->lport == port && (!c->single_family || c->local.v4() == ip.v4()) && (c->local.any() || c->local == ip)) return c;
    return nullptr;
}

template <class T> void erase(Vec<T>& v, const T& x) {
    for (size_t i = 0; i < v.size(); ++i) {
        if (v[i] != x) continue;
        for (size_t k = i + 1; k < v.size(); ++k) v[k - 1] = v[k];
        v.pop();
        return;
    }
}

template <class T> void erase_fast(Vec<T>& v, const T& x) {
    for (size_t i = 0; i < v.size(); ++i) {
        if (v[i] != x) continue;
        v[i] = v.back();
        v.pop();
        return;
    }
}

void unmap(uint8_t*& p, uint32_t bytes) {
    if (p) usr::ring_call(g_ring, usr::make_sqe(abi::OpCode::kUnmap, 0, reinterpret_cast<uintptr_t>(p), bytes, 0, 0));
    p = nullptr;
}

// Pages are allocated when data first reaches them.
uint8_t* map(uint32_t bytes) {
    uint64_t va = 0;
    abi::Sqe sqe = usr::make_sqe(abi::OpCode::kMap, 0, 0, bytes, abi::kProtRead | abi::kProtWrite | abi::kMapLazy, 0);
    sqe.aux[0] = reinterpret_cast<uintptr_t>(&va);
    return usr::ring_call(g_ring, sqe) == 0 ? reinterpret_cast<uint8_t*>(static_cast<uintptr_t>(va)) : nullptr;
}

void drop_buffers(Conn* c) {
    unmap(c->rbuf, c->rcap);
    unmap(c->sbuf, c->scap);
    c->rcap = c->rlen = c->rat = c->scap = c->slen = c->sat = 0;
    c->later.clear();
}

void mark(Conn* c) {
    if (!c->dirty && g_dirty.push(c)) c->dirty = true;
}

void free_conn(Conn* c) {
    hash_del(c);
    if (c->dirty) erase(g_dirty, c);
    erase(g_listen, c);
    erase_fast(g_all, c);
    drop_buffers(c);
    if (c->parent) {
        if (c->state == TcpState::kSynReceived) --c->parent->half_open;
        else erase(c->parent->ready, c);
    }
    destroy(c);
}

void closed(Conn* c, int32_t err) {
    if (c->state == TcpState::kClosed) return;
    if (c->state == TcpState::kSynReceived && c->parent) return free_conn(c); // nobody has seen it yet
    c->state = TcpState::kClosed;
    c->err = err;
    c->timer = false;
    hash_del(c);
    if (c->released) free_conn(c);
}

void set_timer(Conn* c, uint32_t ms) {
    c->timer = true;
    c->timer_at = g_now + ms;
    wake_at(c->timer_at);
}

// --- Output ---

void ring_out(const uint8_t* ring, uint32_t cap, uint32_t at, uint8_t* dst, uint32_t n) {
    at &= cap - 1;
    const uint32_t first = n < cap - at ? n : cap - at;
    copy_bytes(dst, ring + at, first);
    copy_bytes(dst + first, ring, n - first);
}

void ring_in(uint8_t* ring, uint32_t cap, uint32_t at, const uint8_t* src, uint32_t n) {
    at &= cap - 1;
    const uint32_t first = n < cap - at ? n : cap - at;
    copy_bytes(ring + at, src, first);
    copy_bytes(ring, src + first, n - first);
}

void finish(const Hop& hop, const Ip& dst, uint8_t* t, size_t len) {
    t[16] = t[17] = t[18] = t[19] = 0;
    // Nothing can alter a packet on the loopback interface.
    if (!hop.ifc->loopback()) csum_store(t + 16, csum_end(csum_add(csum_pseudo(hop.src, dst, kProtoTcp, len), t, len)));
    (void)ip_output(hop, dst, kProtoTcp, len, 64, true);
}

void send_reset(const Rx& rx, uint16_t lport, uint16_t rport, uint32_t seq, uint32_t ack, uint8_t flags, bool control = false) {
    Hop hop;
    if (!route_find(rx.src, rx.dst, rx.src.link_local() ? rx.ifc : nullptr, &hop)) return;
    hop.control = control;
    uint8_t* t = tx_l4(rx.src.v4());
    wr_be16(t, lport);
    wr_be16(t + 2, rport);
    wr_be32(t + 4, seq);
    wr_be32(t + 8, ack);
    t[12] = 5u << 4;
    t[13] = flags;
    wr_be16(t + 14, 0);
    finish(hop, rx.src, t, kHdr);
}

uint32_t free_space(const Conn* c) {
    if (!c->rbuf) return c->want_rcap;
    if (c->released) return c->rcap;
    return c->rcap > c->rlen ? c->rcap - c->rlen : 0u;
}

// The window never shrinks, and grows only by steps worth announcing.
uint16_t window(Conn* c, bool syn) {
    const uint32_t cap = c->rbuf ? c->rcap : c->want_rcap;
    const uint32_t edge = c->rcv + free_space(c);
    const uint32_t step = cap / 2 < c->mss ? cap / 2 : c->mss;
    const uint32_t end = syn || edge - c->adv >= step ? edge : c->adv;
    uint32_t w = before(c->rcv, end) ? end - c->rcv : 0;
    const uint8_t shift = syn || !c->scaled ? 0 : c->our_ws;
    w >>= shift;
    if (w > 0xFFFFu) w = 0xFFFFu;
    if (syn || before(c->adv, c->rcv + (w << shift))) c->adv = c->rcv + (w << shift);
    return static_cast<uint16_t>(w);
}

bool hop_of(const Conn* c, Hop* hop) { return route_find(c->remote, c->local, c->ifc, hop); }

bool send(Conn* c, uint32_t seq, uint32_t n, uint8_t flags, const Hop* pre_hop = nullptr, uint32_t gso_mss = 0) {
    Hop hop;
    if (pre_hop) hop = *pre_hop;
    else if (!hop_of(c, &hop)) return false;
    const bool v4 = c->remote.v4();
    alignas(8) uint8_t t[60];
    size_t hl = kHdr;
    if (flags & kSyn) {
        const uint32_t mtu = hop.ifc->ip_mtu(v4) - (v4 ? 40u : 60u);
        t[20] = 2, t[21] = 4;
        wr_be16(t + 22, static_cast<uint16_t>(mtu));
        hl += 4;
        if (c->scaled) {
            t[24] = 1, t[25] = 3, t[26] = 3, t[27] = c->our_ws;
            hl += 4;
        }
    }
    wr_be16(t, c->lport);
    wr_be16(t + 2, c->rport);
    wr_be32(t + 4, seq);
    wr_be32(t + 8, flags & kAck ? c->rcv : 0);
    t[12] = static_cast<uint8_t>((hl / 4u) << 4);
    t[13] = flags;
    wr_be16(t + 14, window(c, flags & kSyn));
    t[16] = t[17] = t[18] = t[19] = 0;

    const uint8_t* p1 = nullptr;
    const uint8_t* p2 = nullptr;
    uint32_t len1 = 0, len2 = 0;
    if (n) {
        const uint32_t at = (c->sat + (seq - c->una)) & (c->scap - 1u);
        len1 = n < c->scap - at ? n : c->scap - at;
        p1 = c->sbuf + at;
        len2 = n - len1;
        p2 = len2 ? c->sbuf : nullptr;
    }

    NicDev* nic = hop.ifc->nic;
    const bool can_sg = nic && !hop.ifc->watched() && nic->tx_frame_iov &&
                        (link_broadcast(hop.ifc, hop.next) || hop.next.multicast() || neigh_mac(hop.ifc, hop.next) != nullptr);
    const bool can_csum = can_sg && (nic->offloads & (v4 ? kNicOffloadTxCsum4 : kNicOffloadTxCsum6)) != 0u;
    const bool do_tso = can_csum && gso_mss > 0u && n > gso_mss &&
                        (nic->offloads & (v4 ? kNicOffloadTso4 : kNicOffloadTso6)) != 0u;
    bool queued = false;

    if (can_csum) {
        const size_t pseudo_len = do_tso ? 0u : (hl + n);
        csum_store(t + 16, static_cast<uint16_t>(~csum_end(csum_pseudo(hop.src, c->remote, kProtoTcp, pseudo_len))));
        TxOffload off;
        off.flags = static_cast<uint8_t>(TxOffload::kCsumL4 | (do_tso ? TxOffload::kTso : 0u) | (v4 ? 0u : TxOffload::kIpv6));
        off.l2_len = kEthHdr;
        off.l3_len = v4 ? 20u : 40u;
        off.l4_len = static_cast<uint16_t>(hl);
        off.gso_size = do_tso ? static_cast<uint16_t>(gso_mss) : 0u;
        off.csum_start = static_cast<uint16_t>(kEthHdr + off.l3_len);
        off.csum_offset = 16u;
        queued = ip_output_iov(hop, c->remote, kProtoTcp, t, hl, p1, len1, p2, len2, 64, true, &off);
    } else if (can_sg) {
        uint32_t sum = csum_add(csum_pseudo(hop.src, c->remote, kProtoTcp, hl + n), t, hl);
        if (len1 && len2 && (len1 & 1u)) {
            sum = csum_add(sum, p1, len1 - 1u);
            const uint8_t bridge[2] = {p1[len1 - 1u], p2[0]};
            sum = csum_add(sum, bridge, 2u);
            if (len2 > 1u) sum = csum_add(sum, p2 + 1, len2 - 1u);
        } else {
            if (len1) sum = csum_add(sum, p1, len1);
            if (len2) sum = csum_add(sum, p2, len2);
        }
        csum_store(t + 16, csum_end(sum));
        queued = ip_output_iov(hop, c->remote, kProtoTcp, t, hl, p1, len1, p2, len2, 64, true, nullptr);
    } else {
        // Fallback: loopback, unresolved neighbour, packet capture, or legacy NIC driver.
        uint8_t* dst = tx_l4(v4);
        copy_bytes(dst, t, hl);
        if (len1) copy_bytes(dst + hl, p1, len1);
        if (len2) copy_bytes(dst + hl + len1, p2, len2);
        finish(hop, c->remote, dst, hl + n);
        queued = true;
    }
    if (!queued) {
        if (flags == kAck && !n) { // nothing else would repeat it: the timer of delayed ones does
            c->ack_due = false, c->ack_segs = c->ack_segs ? c->ack_segs : 1, c->ack_at = (g_now + 10u) | 1u;
            wake_at(c->ack_at);
        }
        return false;
    }
    if (flags & kFin) c->fin_sent = true;
    if (flags & kAck) c->ack_due = false, c->ack_segs = 0, c->ack_at = 0, ++c->acks;
    return true;
}

void send_ack(Conn* c) { send(c, c->nxt, 0, kAck); }

void send_challenge_ack(Conn* c) {
    const uint32_t gained = (g_now - g_chal_at) / 10u; // max 100 challenge ACKs/s (RFC 5961)
    if (gained) {
        g_chal_tokens = gained > 100u || g_chal_tokens + gained > 100u ? 100u : g_chal_tokens + gained;
        g_chal_at = g_now;
    }
    if (!g_chal_tokens) return;
    --g_chal_tokens;
    send_ack(c);
}

bool sending(const Conn* c) {
    return c->state == TcpState::kEstablished || c->state == TcpState::kCloseWait || c->state == TcpState::kFinWait1 ||
           c->state == TcpState::kClosing || c->state == TcpState::kLastAck;
}

void sent_to(Conn* c, uint32_t end) {
    if (!c->timing && before(c->max, end)) c->timing = true, c->timed_seq = end, c->timed_at = g_now;
    if (before(c->max, end)) c->max = end;
}

void output(Conn* c) {
    if (!sending(c)) return;
    Hop hop;
    if (!hop_of(c, &hop)) return;
    const bool v4 = c->remote.v4();
    const NicDev* nic = hop.ifc->nic;
    const bool can_tso = nic && !hop.ifc->watched() && nic->tx_frame_iov &&
                         nic->max_tso > c->mss &&
                         (nic->offloads & (v4 ? kNicOffloadTso4 : kNicOffloadTso6)) != 0u &&
                         neigh_mac(hop.ifc, hop.next) != nullptr;
    const uint32_t tso_cap = can_tso ? (nic->max_tso < 65000u ? nic->max_tso : 65000u) : c->mss;
    const uint32_t limit = c->wnd < c->cwnd ? c->wnd : c->cwnd;
    const uint32_t fin_at = c->una + c->slen; // sequence number of our FIN
    for (;;) {
        const uint32_t off = c->nxt - c->una;
        const uint32_t avail = c->slen > off ? c->slen - off : 0;
        const uint32_t room = limit > off ? limit - off : 0;
        const bool retx = before(c->nxt, c->max);
        const uint32_t max_n = (can_tso && !retx) ? tso_cap : c->mss;
        uint32_t n = avail < room ? avail : room;
        if (n > max_n) n = max_n;
        // Wait for a larger window rather than sending small pieces (RFC 1122 4.2.3.4).
        if (n && n < avail && n < c->mss && off && n < c->max_wnd / 2) break;
        const bool fin = c->fin_queued && off + n == c->slen && c->nxt != fin_at + 1 && n <= c->mss;
        if (!n && !fin) break;
        // ACK processing will resume output. Keep the first segment and
        // retransmissions eligible so progress never depends on a new ACK.
        if (n && off && !retx && nic && nic->tx_congested && nic->tx_congested(nic)) break;
        const uint32_t end = c->nxt + n + (fin ? 1 : 0);
        // With nothing in flight a segment the NIC did not take counts as a lost one: its timer repeats it, or gives up.
        const bool sent = send(c, c->nxt, n, static_cast<uint8_t>(kAck | (n == avail && n ? kPsh : 0) | (fin ? kFin : 0)), &hop,
                               n > c->mss ? c->mss : 0u);
        if (!sent && c->nxt != c->una) break;
        if (retx) c->resent += 1;
        if (c->nxt == c->una) c->progress = g_now;
        c->nxt = end;
        if (sent) sent_to(c, end);
        else if (before(c->max, end)) c->max = end;
        if (!c->timer) set_timer(c, c->rto);
        if (!sent) break;
    }
    // Data waits for a closed window: probe it.
    if (c->nxt == c->una && (c->slen || (c->fin_queued && before(c->nxt, fin_at + 1))) && !c->timer) c->progress = g_now, set_timer(c, c->rto);
}

void set_mss(Conn* c, uint32_t peer) {
    Hop hop;
    const uint32_t hdr = c->remote.v4() ? 40u : 60u;
    uint32_t mss = hop_of(c, &hop) ? hop.ifc->ip_mtu(c->remote.v4()) - hdr : 536u;
    if (peer && peer < mss) mss = peer;
    c->mss = mss < 88 ? 88 : mss;
    const uint32_t most = 2u * c->mss > 14600u ? 2u * c->mss : 14600u; // RFC 6928
    c->cwnd = 10u * c->mss < most ? 10u * c->mss : most;
}

uint32_t choose_rcap(const Hop& hop) {
    uint32_t want = kMaxRecv;
    if (hop.ifc->nic) {
        want = hop.ifc->nic->defer_bulk_ack && !kSmall ? 524288u : 32768u;
        while (want < kMaxRecv && want < hop.ifc->nic->rx_ring_size * 4096u) want *= 2;
    }
    return want;
}

bool alloc_recv_buf(Conn* c) {
    const uint32_t min_need = before(c->rcv, c->adv) ? (c->adv - c->rcv) : 4096u;
    uint32_t floor_cap = 4096u;
    while (floor_cap < min_need && floor_cap <= kMaxRecv / 2u) floor_cap *= 2u;
    const uint32_t target = c->want_rcap ? c->want_rcap : 32768u;
    uint32_t want = floor_cap;
    while (want < target && want <= kMaxRecv / 2u) want *= 2u;
    for (; want >= floor_cap; want /= 2u) {
        if (!(c->rbuf = map(want))) continue;
        c->rcap = want;
        return true;
    }
    return false;
}

bool start(Conn* c, const Hop& hop, bool defer_rx = false) {
    c->want_rcap = choose_rcap(hop);
    for (c->our_ws = 0; (c->want_rcap >> c->our_ws) > 0xFFFFu; ++c->our_ws) {}
    if ((!defer_rx && !alloc_recv_buf(c)) || !hash_add(c)) return false;
    c->iss = isn_for(c->local, c->lport, c->remote, c->rport);
    c->una = c->nxt = c->max = c->iss;
    c->scaled = true;
    c->progress = g_now;
    return true;
}

// --- Input ---

void parse_options(Conn* c, const uint8_t* o, size_t n, uint32_t* mss) {
    bool scale = false;
    for (size_t i = 0; i < n && o[i];) {
        if (o[i] == 1) {
            ++i;
            continue;
        }
        if (i + 2 > n || o[i + 1] < 2 || i + o[i + 1] > n) break;
        if (o[i] == 2 && o[i + 1] == 4) *mss = rd_be16(o + i + 2);
        if (o[i] == 3 && o[i + 1] == 3) scale = true, c->peer_ws = o[i + 2] < 14 ? o[i + 2] : 14;
        i += o[i + 1];
    }
    c->scaled &= scale;
    if (!c->scaled) c->peer_ws = c->our_ws = 0;
}

void update_window(Conn* c, uint32_t seq, uint32_t ack, uint32_t wnd) {
    c->wnd = wnd;
    c->wl1 = seq;
    c->wl2 = ack;
    if (wnd > c->max_wnd) c->max_wnd = wnd;
}

void reset_rto(Conn* c) { // without backoff
    const uint32_t rto = c->srtt ? c->srtt / 8u + (c->rttvar < 10 ? 10 : c->rttvar) : 1000u;
    c->rto = rto < kMinRto ? kMinRto : rto > kMaxRto ? kMaxRto : rto;
}

void rtt_sample(Conn* c, uint32_t ms) {
    if (!ms) ms = 1;
    if (!c->srtt) {
        c->srtt = ms * 8u;
        c->rttvar = ms * 2u;
    } else {
        const int32_t delta = static_cast<int32_t>(ms) - static_cast<int32_t>(c->srtt / 8u);
        c->srtt = static_cast<uint32_t>(static_cast<int32_t>(c->srtt) + delta);
        c->rttvar = static_cast<uint32_t>(static_cast<int32_t>(c->rttvar) + (delta < 0 ? -delta : delta) - static_cast<int32_t>(c->rttvar / 4u));
    }
    reset_rto(c);
}

void resend_first(Conn* c) {
    const uint32_t n = c->slen < c->mss ? c->slen : c->mss;
    const bool fin = c->fin_queued && n == c->slen;
    if (!n && !fin) return;
    ++c->resent;
    c->timing = false;
    send(c, c->una, n, static_cast<uint8_t>(kAck | (fin ? kFin : 0)));
    set_timer(c, c->rto);
}

void shrink(Conn* c) {
    const uint32_t flight = c->max - c->una;
    c->ssthresh = flight / 2 > 2 * c->mss ? flight / 2 : 2 * c->mss;
}

void ack_input(Conn* c, uint32_t ack, bool pure, bool same_window) {
    if (!before(c->una, ack)) {
        if (ack != c->una || !pure || !same_window || c->max == c->una) return;
        if (!c->wnd) return void(c->progress = g_now); // the answer to a probe of the closed window
        ++c->dupacks;
        if (c->recovering) {
            if (c->cwnd < 0x3FFFFFFFu - c->mss) c->cwnd += c->mss;
        } else if (c->dupacks == 3) {
            shrink(c);
            c->recovering = true;
            c->recover = c->max;
            resend_first(c);
            c->cwnd = c->ssthresh + 3 * c->mss;
        }
        return;
    }
    const uint32_t acked = ack - c->una;
    const uint32_t data = acked < c->slen ? acked : c->slen;
    c->sat += data;
    c->slen -= data;
    c->una = ack;
    if (before(c->nxt, ack)) c->nxt = ack;
    c->dupacks = 0;
    c->tries = 0;
    c->progress = g_now;
    if (c->dying) c->die_at = g_now + kLinger;
    if (c->timing && !before(ack, c->timed_seq)) c->timing = false, rtt_sample(c, g_now - c->timed_at);
    else reset_rto(c);
    if (c->recovering) {
        if (!before(ack, c->recover)) {
            c->recovering = false;
            c->cwnd = c->ssthresh;
        } else { // the next hole
            resend_first(c);
            c->cwnd = (c->cwnd > acked ? c->cwnd - acked : 0) + c->mss;
        }
    } else if (c->cwnd < c->ssthresh) {
        c->cwnd += acked;
    } else if ((c->grown += acked) >= c->cwnd) {
        c->grown = 0;
        c->cwnd += c->mss;
    }
    if (c->cwnd > 0x3FFFFFFFu) c->cwnd = 0x3FFFFFFFu;
    c->timer = false;
    if (c->max != c->una) set_timer(c, c->rto);
}

void time_wait(Conn* c) {
    c->state = TcpState::kTimeWait;
    if (c->released) drop_buffers(c);
    set_timer(c, c->local.loopback() ? 0 : kTimeWait);
}

void data_input(Conn* c, uint32_t seq, const uint8_t* d, uint32_t n, const NicDev* nic) {
    // Coalesce across polls only during sustained, in-order Wi-Fi downloads.
    const bool bulk = nic && nic->defer_bulk_ack && seq == c->rcv && c->rx >= 65536u && n >= 1200u &&
                      nic->defer_bulk_ack(nic);
    c->rx += n;
    if (before(seq, c->rcv)) {
        const uint32_t old = c->rcv - seq;
        ++c->dups;
        if (old >= n) return send_ack(c);
        seq += old, d += old, n -= old;
    }
    uint32_t room = before(c->rcv, c->adv) ? c->adv - c->rcv : 0;
    if (!c->released && c->rbuf) {
        const uint32_t cap_room = c->rcap > c->rlen ? c->rcap - c->rlen : 0u;
        if (room > cap_room) room = cap_room;
    }
    const uint32_t off = seq - c->rcv;
    if (off >= room) return send_ack(c);
    if (n > room - off) n = room - off;
    if (!c->released && c->rbuf) ring_in(c->rbuf, c->rcap, c->rat + c->rlen + off, d, n);
    if (off) { // tells the sender about the hole at once
        ++c->ooo;
        if (!c->released) (void)c->later.add(c->rcv, seq, seq + n);
        return send_ack(c);
    }
    uint32_t end = seq + n;
    const bool filled = c->later.size() != 0;
    while (c->later.size() && !before(end, c->later[0].from)) {
        uint32_t at = c->later[0].from;
        (void)c->later.take(&at);
        if (before(end, at)) end = at;
    }
    if (!c->released) c->rlen += end - c->rcv;
    c->rcv = end;
    if (filled) return send_ack(c);
    // Leave startup, short segments and tight windows on the normal policy.
    // Never slide the deadline of an existing batch.
    const uint32_t delay = bulk ? nic->bulk_ack_ms : 0u;
    const bool batch = bulk && room - n >= 16384u && (!c->ack_segs || (!due(c->ack_at) && c->ack_at - g_now <= delay));
    if (++c->ack_segs >= (batch ? 64u : 2u)) {
        c->ack_due = true;
    } else if (!c->ack_at) {
        c->ack_at = g_now + (batch ? delay : 40u);
        if (!c->ack_at) c->ack_due = true; // zero denotes an unarmed timer
        else wake_at(c->ack_at);
    }
}

#if !defined(KRNL_INTERACTIVE)
void serve_builtin(Conn* c) {
    static constexpr char kPage[] = "HTTP/1.0 200 OK\r\n\r\nkrnl-net-tcp!";
    if (!c->rlen && !c->peer_fin) return;
    if (c->rlen) (void)tcp_write(c, kPage, sizeof(kPage) - 1, false);
    c->builtin = false;
    tcp_release(c);
}
#endif

void established(Conn* c) {
    c->state = c->fin_queued ? TcpState::kFinWait1 : TcpState::kEstablished;
    if (c->timing) c->timing = false, rtt_sample(c, g_now - c->timed_at);
    c->timer = false;
    c->tries = 0;
    c->progress = g_now;
    mark(c);
}

void fin_input(Conn* c) {
    if (!c->fin_known || c->peer_fin || c->fin_seq != c->rcv) return;
    c->peer_fin = true;
    ++c->rcv;
    c->ack_due = true;
    if (c->state == TcpState::kEstablished) {
        c->state = TcpState::kCloseWait;
    } else if (c->state == TcpState::kFinWait1) {
        c->state = TcpState::kClosing;
    } else if (c->state == TcpState::kFinWait2) {
        send_ack(c);
        time_wait(c);
    }
}

// Our FIN was acknowledged.
void fin_acked(Conn* c) {
    if (c->state == TcpState::kFinWait1) {
        c->state = TcpState::kFinWait2;
    } else if (c->state == TcpState::kClosing) {
        time_wait(c);
    } else if (c->state == TcpState::kLastAck) {
        closed(c, abi::kErrOk);
    }
}

// A listener's answer to a SYN.
void accept_syn(Conn* l, const Rx& rx, const uint8_t* t, size_t hl) {
    if (l && l->ready.size() >= kBacklog) return;
    if (l && l->half_open >= kMaxHalfOpen) {
        // Evict the oldest half-open SYN child of this listener so floods cannot wedge accept.
        Conn* oldest = nullptr;
        for (Conn* x : g_all) {
            if (x->parent == l && x->state == TcpState::kSynReceived) {
                if (!oldest || static_cast<int32_t>(x->progress - oldest->progress) < 0) oldest = x;
            }
        }
        if (oldest) free_conn(oldest);
        else return;
    }
    Hop hop;
    Iface* const bound = rx.src.link_local() ? rx.ifc : nullptr;
    Conn* c = route_find(rx.src, rx.dst, bound, &hop) ? tcp_create() : nullptr;
    if (!c) return;
    c->used = true;
    c->local = rx.dst, c->remote = rx.src;
    c->lport = rd_be16(t + 2), c->rport = rd_be16(t);
    c->ifc = bound;
    if (!start(c, hop, true)) return free_conn(c);
    uint32_t mss = 0;
    parse_options(c, t + kHdr, hl - kHdr, &mss);
    set_mss(c, mss ? mss : 536);
    c->irs = rd_be32(t + 4);
    c->rcv = c->adv = c->irs + 1;
    c->state = TcpState::kSynReceived;
#if !defined(KRNL_INTERACTIVE)
    c->builtin = !l;
#endif
    if ((c->parent = l)) ++l->half_open;
    update_window(c, c->irs, c->iss, rd_be16(t + 14));
    send(c, c->iss, 0, kSyn | kAck);
    c->nxt = c->iss + 1;
    sent_to(c, c->nxt);
    set_timer(c, c->rto);
}

void syn_sent_input(Conn* c, const Rx& rx, const uint8_t* t, size_t hl, uint32_t seq, uint32_t ack, uint8_t flags) {
    if ((flags & kAck) && ack != c->iss + 1) {
        if (!(flags & kRst)) send_reset(rx, c->lport, c->rport, ack, 0, kRst);
        return;
    }
    if (flags & kRst) return flags & kAck ? closed(c, abi::kErrReset) : void();
    if (!(flags & kSyn)) return;
    uint32_t mss = 0;
    parse_options(c, t + kHdr, hl - kHdr, &mss);
    set_mss(c, mss ? mss : 536);
    c->irs = seq;
    c->rcv = c->adv = seq + 1;
    update_window(c, seq, c->iss + 1, rd_be16(t + 14));
    if (flags & kAck) {
        c->una = c->nxt = c->max = c->iss + 1;
        established(c);
        c->ack_due = true;
    } else { // both sides opened at once
        c->state = TcpState::kSynReceived;
        send(c, c->iss, 0, kSyn | kAck);
    }
}

void segment(Conn* c, const Rx& rx, uint32_t seq, uint32_t ack, uint8_t flags, uint32_t wnd, const uint8_t* d, uint32_t n) {
    const uint32_t room = before(c->rcv, c->adv) ? c->adv - c->rcv : 0;
    const uint32_t len = n + (flags & kFin ? 1u : 0u);
    const bool fits = !before(c->rcv + (room ? room - 1 : 0), seq) && !before(seq + len, c->rcv) &&
                      (before(c->rcv, seq + len) || !len || seq == c->rcv);
    if (flags & kRst) {
        if (seq == c->rcv) closed(c, abi::kErrReset);
        else if (fits) send_challenge_ack(c); // RFC 5961 §3
        return;
    }
    if (c->state == TcpState::kSynReceived && (flags & kSyn) && seq == c->irs) {
        send(c, c->iss, 0, kSyn | kAck);
        return;
    }
    if (flags & kSyn) return send_challenge_ack(c); // RFC 5961 §4
    if (!fits) return send_ack(c);
    if (!(flags & kAck)) return;
    if (c->state == TcpState::kSynReceived) {
        if (ack != c->iss + 1) return send_reset(rx, c->lport, c->rport, ack, 0, kRst);
        if (!c->rbuf && !alloc_recv_buf(c)) {
            if (Conn* l = c->parent) {
                --l->half_open;
                c->parent = nullptr;
            }
            c->released = true;
            return tcp_abort(c);
        }
        c->una = ack;
        established(c);
        if (Conn* l = c->parent) {
            --l->half_open;
            if (!l->ready.push(c)) {
                c->parent = nullptr;
                c->released = true;
                return tcp_abort(c);
            }
        }
        update_window(c, seq, ack, wnd);
    }
    const uint32_t ack_win = c->max_wnd > 65536u ? c->max_wnd : 65536u;
    if (before(c->max, ack) || before(ack, c->una - ack_win)) return send_challenge_ack(c); // RFC 5961 §5
    const bool same_window = wnd == c->wnd;
    if (before(c->wl1, seq) || (c->wl1 == seq && !before(ack, c->wl2))) {
        if (!c->wnd && wnd) c->timer = false, reset_rto(c); // probing ends
        update_window(c, seq, ack, wnd);
    }
    ack_input(c, ack, !len, same_window);
    if (c->max != c->una && !c->timer) set_timer(c, c->rto);
    if (c->fin_sent && c->una == c->max && !c->slen) {
        const bool last = c->state == TcpState::kLastAck;
        fin_acked(c);
        if (last) return; // gone
    }
    if (c->state == TcpState::kTimeWait) {
        if (len) send_ack(c);
        return;
    }
    if (n && !c->peer_fin) data_input(c, seq, d, n, rx.ifc->nic);
    else if (n) send_ack(c);
    if (flags & kFin) {
        if (c->peer_fin) return send_ack(c);
        const uint32_t fin_pos = seq + n;
        if (!before(c->adv, fin_pos) && (!c->fin_known || before(fin_pos, c->fin_seq))) {
            c->fin_known = true;
            c->fin_seq = fin_pos;
        }
    }
    fin_input(c);
    mark(c);
#if !defined(KRNL_INTERACTIVE)
    if (c->builtin) serve_builtin(c);
#endif
}

}

Conn* tcp_create() {
    Conn* c = make<Conn>();
    if (c && g_all.push(c)) return c;
    destroy(c);
    return nullptr;
}

void tcp_release(Conn* c) {
    if (!c) return;
    c->released = true;
    if (c->parent) erase(c->parent->ready, c), c->parent = nullptr;
    if (c->state == TcpState::kListen) {
        while (Conn* r = tcp_accept(c)) tcp_abort(r), tcp_release(r);
        for (size_t i = g_all.size(); i-- > 0;) if (i < g_all.size() && g_all[i]->parent == c) free_conn(g_all[i]);
        return free_conn(c);
    }
    if (c->state == TcpState::kClosed || (c->state == TcpState::kSynSent && !c->slen)) return free_conn(c);
    if (c->state == TcpState::kTimeWait) return drop_buffers(c);
    c->rlen = 0;
    c->dying = true;
    c->die_at = g_now + kLinger;
    wake_at(c->die_at);
    if (c->state != TcpState::kFinWait2) tcp_shutdown(c);
}

int32_t tcp_connect(Conn* c, const Ip& ip, uint16_t port, uint16_t lport, Iface* ifc, const Ip& local) {
    if (c->state != TcpState::kClosed) return abi::kErrBusy;
    if (!port || ip.any() || ip.multicast() || ip.broadcast()) return abi::kErrInval;
    Hop hop;
    if (!local.any() && (local.v4() != ip.v4() || !iface_of(local))) return abi::kErrInval;
    if (!route_find(ip, local, ifc, &hop)) return abi::kErrNoEnt;
    drop_buffers(c);
    Conn fresh;
    fresh.dirty = c->dirty;
    fresh.used = true;
    fresh.local = hop.src, fresh.remote = ip;
    fresh.rport = port;
    fresh.ifc = ifc ? ifc : ip.link_local() ? hop.ifc : nullptr;
    if (lport) {
        Conn* old = lookup(hop.src, lport, ip, port);
        if (old && old->state == TcpState::kTimeWait) closed(old, abi::kErrOk);
        else if (old) return abi::kErrExists;
        fresh.lport = lport;
    } else {
        const uint32_t start_off = random32() % kPorts;
        bool found = false;
        for (uint32_t i = 0; i < kPorts; ++i) {
            const uint16_t cand = static_cast<uint16_t>(kFirstPort + (start_off + i) % kPorts);
            if (!lookup(hop.src, cand, ip, port) && !listener(hop.src, cand)) {
                fresh.lport = cand;
                found = true;
                break;
            }
        }
        if (!found) return abi::kErrExists;
    }
    *c = static_cast<Conn&&>(fresh);
    if (!start(c, hop)) {
        drop_buffers(c);
        return abi::kErrNoMem;
    }
    c->state = TcpState::kSynSent;
    send(c, c->iss, 0, kSyn);
    c->nxt = c->iss + 1;
    sent_to(c, c->nxt);
    set_timer(c, c->rto);
    return abi::kErrOk;
}

int32_t tcp_listen(Conn* c, const Ip& ip, uint16_t port, bool single_family) {
    if (c->state != TcpState::kClosed) return abi::kErrBusy;
    if (!ip.any() && !iface_of(ip)) return abi::kErrInval;
    const auto taken = [&](uint16_t p) {
        for (const Conn* l : g_listen) if (l->lport == p &&
            !(single_family && l->single_family && l->local.v4() != ip.v4()) && (l->local.any() || ip.any() || l->local == ip)) return true;
        return false;
    };
    if (!port) {
        const uint32_t start_off = random32() % kPorts;
        for (uint32_t i = 0; i < kPorts; ++i) {
            const uint16_t p = static_cast<uint16_t>(kFirstPort + (start_off + i) % kPorts);
            if (!taken(p)) {
                port = p;
                break;
            }
        }
    }
    if (!port || taken(port)) return abi::kErrExists;
    if (!g_listen.push(c)) return abi::kErrNoMem;
    c->used = true;
    c->err = abi::kErrOk;
    c->local = ip;
    c->lport = port;
    c->single_family = single_family;
    c->state = TcpState::kListen;
    return abi::kErrOk;
}

Conn* tcp_accept(Conn* c) {
    if (c->ready.empty()) return nullptr;
    Conn* r = c->ready[0];
    erase(c->ready, r);
    r->parent = nullptr;
    return r;
}

void tcp_shutdown(Conn* c) {
    if (c->fin_queued) return;
    if (tcp_connecting(c)) { // follows once connected
        c->fin_queued = true;
        return;
    }
    if (c->state == TcpState::kEstablished) c->state = TcpState::kFinWait1;
    else if (c->state == TcpState::kCloseWait) c->state = TcpState::kLastAck;
    else return;
    c->fin_queued = true;
    output(c);
}

void tcp_abort(Conn* c) {
    if (synchronized(c) && c->state != TcpState::kTimeWait) send(c, c->nxt, 0, kRst | kAck);
    if (c->state == TcpState::kListen) return;
    closed(c, abi::kErrReset);
}

int32_t tcp_write(Conn* c, const void* data, size_t len, bool nonblock) {
    if (c->fin_queued || c->state == TcpState::kListen || c->state == TcpState::kTimeWait || !c->used) return abi::kErrReset;
    if (c->state == TcpState::kClosed) return c->err ? c->err : static_cast<int32_t>(abi::kErrReset);
    if (nonblock) {
        if (tcp_connecting(c) || c->slen >= kSendLimit) return abi::kErrAgain;
        if (len > kSendLimit - c->slen) len = kSendLimit - c->slen;
    }
    if (!len) return 0;
    if (len > kSendMax - c->slen) { // the writer ignores that its writes have to wait
        tcp_abort(c);
        return abi::kErrNoMem;
    }
    if (c->slen + len > c->scap) {
        uint32_t cap = c->scap ? c->scap : 16384u;
        while (cap < c->slen + len) cap *= 2;
        uint8_t* bigger = map(cap);
        if (!bigger) return abi::kErrNoMem;
        if (c->slen) ring_out(c->sbuf, c->scap, c->sat, bigger, c->slen);
        unmap(c->sbuf, c->scap);
        c->sbuf = bigger, c->scap = cap, c->sat = 0;
    }
    ring_in(c->sbuf, c->scap, c->sat + c->slen, static_cast<const uint8_t*>(data), static_cast<uint32_t>(len));
    c->slen += static_cast<uint32_t>(len);
    c->tx += len;
    output(c);
    return static_cast<int32_t>(len);
}

int32_t tcp_read(Conn* c, void* dst, size_t len) {
    const uint32_t n = c->rlen < len ? c->rlen : static_cast<uint32_t>(len);
    if (!n) return 0;
    ring_out(c->rbuf, c->rcap, c->rat, static_cast<uint8_t*>(dst), n);
    c->rat += n;
    c->rlen -= n;
    if (!synchronized(c) || c->peer_fin) return static_cast<int32_t>(n);
    const uint32_t gain = c->rcv + free_space(c) - c->adv, left = before(c->rcv, c->adv) ? c->adv - c->rcv : 0;
    if (gain >= c->rcap / 4 || (left < c->mss && gain >= c->mss)) c->ack_due = true, mark(c);
    return static_cast<int32_t>(n);
}

bool tcp_connecting(const Conn* c) { return c->state == TcpState::kSynSent || c->state == TcpState::kSynReceived; }
bool tcp_listening(const Conn* c) { return c->state == TcpState::kListen; }
bool tcp_pending(const Conn* c) { return !c->ready.empty(); }
bool tcp_writable(const Conn* c) { return !tcp_connecting(c) && c->slen < kSendLimit; }
int32_t tcp_error(const Conn* c) { return c->state != TcpState::kClosed ? abi::kErrOk : c->err ? c->err : static_cast<int32_t>(abi::kErrReset); }
bool tcp_readable(const Conn* c) { return c->rlen || c->peer_fin || c->state == TcpState::kClosed || c->state == TcpState::kTimeWait; }
bool tcp_peer_fin(const Conn* c) { return c->peer_fin; }
bool tcp_clean_eof(const Conn* c) { return c->peer_fin && (c->state != TcpState::kClosed || c->err == abi::kErrOk); }
bool tcp_congested(const Conn* c) { return c->state != TcpState::kClosed && c->slen > kSendLimit; }

void tcp_input(const Rx& rx, const uint8_t* t, size_t len) {
    if (len < kHdr) return;
    const size_t hl = (t[12] >> 4) * 4u;
    if (hl < kHdr || hl > len) return;
    if (!rx.ifc->loopback() && !rx.csum_ok && csum_end(csum_add(csum_pseudo(rx.src, rx.dst, kProtoTcp, len), t, len))) return;
    const uint16_t sport = rd_be16(t), dport = rd_be16(t + 2);
    const uint32_t seq = rd_be32(t + 4), ack = rd_be32(t + 8);
    const uint8_t flags = t[13];
    const uint32_t n = static_cast<uint32_t>(len - hl);
    Conn* c = lookup(rx.dst, dport, rx.src, sport);
    if (c && c->state == TcpState::kTimeWait && (flags & (kSyn | kAck | kRst)) == kSyn && before(c->rcv, seq)) { // the port is used again
        closed(c, abi::kErrOk);
        c = nullptr;
    }
    if (c) {
        ++c->segs;
        if (c->state == TcpState::kSynSent) return syn_sent_input(c, rx, t, hl, seq, ack, flags);
        const uint32_t wnd = static_cast<uint32_t>(rd_be16(t + 14)) << (flags & kSyn ? 0 : c->peer_ws);
        return segment(c, rx, seq, ack, flags, wnd, t + hl, n);
    }
    if (flags & kRst) return;
    Conn* l = listener(rx.dst, dport);
#if !defined(KRNL_INTERACTIVE)
    if ((flags & (kSyn | kAck)) == kSyn && (l || (dport == 80 && rx.dst.loopback()))) return accept_syn(l, rx, t, hl);
#else
    if ((flags & (kSyn | kAck)) == kSyn && l) return accept_syn(l, rx, t, hl);
#endif
    tcp_refuse(rx, t, len);
}

void tcp_refuse(const Rx& rx, const uint8_t* t, size_t len, bool control) {
    const size_t hl = (t[12] >> 4) * 4u;
    const uint8_t flags = t[13];
    if (hl > len || (flags & kRst) || rx.group || rx.src.any() || rx.src.multicast()) return;
    const uint16_t sport = rd_be16(t), dport = rd_be16(t + 2);
    const uint32_t end = rd_be32(t + 4) + static_cast<uint32_t>(len - hl) + (flags & kSyn ? 1u : 0u) + (flags & kFin ? 1u : 0u);
    if (flags & kAck) send_reset(rx, dport, sport, rd_be32(t + 8), 0, kRst, control);
    else send_reset(rx, dport, sport, 0, end, kRst | kAck, control);
}

bool tcp_known(const Ip& local, uint16_t lport, const Ip& remote, uint16_t rport) { return lookup(local, lport, remote, rport); }
bool tcp_has_listener(const Ip& ip, uint16_t port) { return listener(ip, port) != nullptr; }

void tcp_icmp(const Ip& local, uint16_t lport, const Ip& remote, uint16_t rport, uint32_t seq, IcmpErr err, uint32_t mtu) {
    Conn* c = lookup(local, lport, remote, rport);
    if (!c || before(seq, c->una) || before(c->max, seq)) return;
    if (err == IcmpErr::kTooBig) {
        const uint32_t hdr = remote.v4() ? 40u : 60u;
        if (mtu < (remote.v4() ? 576u : 1280u)) mtu = remote.v4() ? 576u : 1280u;
        if (mtu - hdr >= c->mss || !synchronized(c)) return;
        c->mss = mtu - hdr;
        c->nxt = c->una;
        c->timing = false;
        mark(c);
    } else if (c->state == TcpState::kSynSent) {
        closed(c, err == IcmpErr::kNoPort || err == IcmpErr::kProhibited ? abi::kErrReset : abi::kErrNoEnt);
    }
}

void tcp_detach(const Iface* ifc) {
    for (size_t i = g_all.size(); i-- > 0;) {
        if (i >= g_all.size() || g_all[i]->ifc != ifc) continue;
        g_all[i]->ifc = nullptr;
        closed(g_all[i], abi::kErrReset);
    }
}

void tcp_flush() {
    // The connection that has waited longest comes first.
    for (size_t i = 0, k = g_dirty.size(); i + 1 < k; ++i) {
        Conn* const c = g_dirty[i];
        g_dirty[i] = g_dirty[--k];
        g_dirty[k] = c;
    }
    while (!g_dirty.empty()) {
        Conn* c = g_dirty.back();
        g_dirty.pop();
        c->dirty = false;
        output(c);
        if (c->ack_due && c->state >= TcpState::kEstablished) send_ack(c);
    }
}

void tcp_timers() {
    for (size_t i = g_all.size(); i-- > 0;) {
        if (i >= g_all.size()) continue;
        Conn* c = g_all[i];
        if (c->dying && c->state != TcpState::kTimeWait) {
            if (due(c->die_at)) {
                tcp_abort(c); // frees it
                continue;
            }
            wake_at(c->die_at);
        }
        if (c->ack_segs && c->ack_at && !c->ack_due) {
            if (due(c->ack_at)) c->ack_due = true, c->ack_at = 0, mark(c);
            else wake_at(c->ack_at);
        }
        if (!c->timer) continue;
        if (!due(c->timer_at)) {
            wake_at(c->timer_at);
            continue;
        }
        c->timer = false;
        if (c->state == TcpState::kTimeWait) {
            closed(c, abi::kErrOk);
            continue;
        }
        ++c->tries;
        c->rto = c->rto * 2 > kMaxRto ? kMaxRto : c->rto * 2;
        c->timing = false;
        if (tcp_connecting(c)) {
            if (c->tries >= kSynTries) {
                closed(c, abi::kErrTimedOut);
                continue;
            }
            ++c->resent;
            send(c, c->iss, 0, static_cast<uint8_t>(c->state == TcpState::kSynSent ? kSyn : kSyn | kAck));
            set_timer(c, c->rto);
            continue;
        }
        if (!c->wnd && c->slen) { // the peer answers every probe while it lives
            if (g_now - c->progress > kGiveUp) {
                tcp_abort(c);
                continue;
            }
            send(c, c->una, 1, kAck);
            if (before(c->max, c->una + 1)) c->max = c->una + 1;
            c->nxt = c->una; // the peer may have dropped the byte
            set_timer(c, c->rto);
            continue;
        }
        if (c->max == c->una) {
            output(c);
            continue;
        }
        if (g_now - c->progress > kGiveUp) {
            closed(c, abi::kErrTimedOut);
            continue;
        }
        shrink(c);
        c->recovering = false;
        c->dupacks = 0;
        c->grown = 0;
        c->cwnd = c->mss;
        c->nxt = c->una; // everything from the first hole on is sent again
        const uint32_t started = c->progress;
        output(c);
        c->progress = started;
        if (!c->timer) set_timer(c, c->rto);
    }
}

const char* tcp_state_name(const Conn* c) {
    static constexpr const char* kNames[] = {"CLOSED", "LISTEN", "SYN_SENT", "SYN_RECEIVED", "ESTABLISHED", "FIN_WAIT1",
                                             "FIN_WAIT2", "CLOSE_WAIT", "CLOSING", "LAST_ACK", "TIME_WAIT"};
    return c->state == TcpState::kClosed && !c->used ? "ALLOCATED" : kNames[static_cast<size_t>(c->state)];
}

void tcp_text(const Conn* c, Text& out) {
    out.str("state=").str(tcp_state_name(c));
    if (!c->used || c->state == TcpState::kListen) return;
    if (!c->local.loopback()) out.str(" wire_tcp=1");
    out.str(" tx=").num(c->tx).str(" rx=").num(c->rx).str(" segs=").num(c->segs).str(" acks=").num(c->acks);
    out.str(" resent=").num(c->resent).str(" ooo=").num(c->ooo).str(" dup=").num(c->dups);
    out.str(" mss=").num(c->mss).str(" cwnd=").num(c->cwnd).str(" wnd=").num(c->wnd).str(" rwnd=").num(c->rcap);
    out.str(" queued=").num(c->slen).str(" ready=").num(c->rlen).str(" rtt=").num(c->srtt / 8u).str(" rto=").num(c->rto);
}

void tcp_remote(const Conn* c, Ip* ip, uint16_t* port) { *ip = c->remote, *port = c->rport; }
void tcp_local(const Conn* c, Ip* ip, uint16_t* port) { *ip = c->local, *port = c->lport; }

} // namespace net
