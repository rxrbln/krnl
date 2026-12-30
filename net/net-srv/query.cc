// Queries of the control files: ping, DNS, SNTP and TFTP
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "net.h"

namespace net {

constexpr uint32_t kConfigMs = 8000, kPingMs = 1000, kDnsMs = 1500, kNtpMs = 1500, kTftpMs = 1000;
constexpr uint32_t kPingTries = 3, kDnsRounds = 2, kNtpTries = 3, kTftpTries = 5;
constexpr uint16_t kTypeA = 1, kTypeAaaa = 28;

enum class Stage : uint8_t { kWaiting, kResolving, kRunning, kDone };

struct Query {
    QueryKind kind = QueryKind::kPing;
    Stage stage = Stage::kWaiting;
    bool check = false; // nobody asked for anything in particular
    bool want6 = false;
    uint32_t refs = 1;
    int32_t status = 0;
    uint32_t at = 0, until = 0, tries = 0;
    uint16_t id = 0;
    uint64_t sent_us[kPingTries]{};
    Vec<char> name;  // host to look up
    Vec<char> file;
    Ip target;
    Text result;
    // DNS
    Vec<Ip> servers;
    Udp* sock = nullptr;
    // TFTP
    uint16_t peer = 0;
    uint16_t block = 0;
    uint32_t block_size = 512;
};

namespace {

Vec<Query*> g_running;
uint16_t g_next_id = 0;

void finish(Query* q, int32_t status) {
    q->stage = Stage::kDone;
    q->status = status;
    udp_free(q->sock);
    q->sock = nullptr;
}

void again(Query* q, uint32_t ms) {
    q->at = g_now + ms;
    wake_at(q->at);
}

// --- Ping ---

void append_rtt_ms(Text& out, uint64_t rtt_us) {
    const uint64_t ms = rtt_us / 1000u;
    const uint32_t rem = static_cast<uint32_t>(rtt_us % 1000u);
    const uint32_t hund = rem / 10u; // 0..99
    out.str(" time=").num(static_cast<uint32_t>(ms)).str(".");
    if (hund < 10u) out.str("0");
    out.num(hund).str(" ms");
}

void ping_result(Query* q, const char* what, uint32_t seq, uint8_t ttl) {
    const uint64_t now_us = seq ? usr::clock_us(g_ring) : 0u;
    const uint64_t start_us = (seq >= 1u && seq <= kPingTries) ? q->sent_us[seq - 1u] : 0u;
    const uint64_t rtt_us = (start_us && now_us >= start_us) ? (now_us - start_us) : 0u;
    if (q->kind == QueryKind::kPing6) {
        if (seq) {
            q->result.str("pong6 ").ip(q->target).str(" seq=").num(seq).str(" hop=").num(ttl);
            append_rtt_ms(q->result, rtt_us);
            q->result.str("\n");
        } else {
            q->result.str("ping6").str(what).str("\n");
        }
    } else {
        q->result.ip(q->target);
        if (seq) {
            q->result.str(" icmp_echo_reply seq=").num(seq);
            append_rtt_ms(q->result, rtt_us);
            q->result.str(" ok");
        } else {
            q->result.str(what);
        }
    }
    finish(q, 0);
}

void ping_step(Query* q) {
    Hop hop;
    if (!route_find(q->target, Ip{}, nullptr, &hop)) return ping_result(q, " no_route", 0, 0);
    if (q->tries == kPingTries) {
        const bool deaf = hop.ifc->ether() && !neigh_mac(hop.ifc, hop.next);
        return ping_result(q, q->kind == QueryKind::kPing6 ? " timeout" : deaf ? " no_arp" : " icmp_timeout", 0, 0);
    }
    const uint32_t seq = ++q->tries;
    q->sent_us[seq - 1u] = usr::clock_us(g_ring);
    icmp_echo(hop, q->target, q->id, static_cast<uint16_t>(seq));
    again(q, kPingMs);
}

// --- DNS ---

void resolved(Query* q, const Ip* ip);

size_t put_name(uint8_t* m, size_t room, const Vec<char>& name) {
    size_t n = 0;
    for (size_t i = 0; i < name.size();) {
        size_t e = i;
        while (e < name.size() && name[e] != '.') ++e;
        const size_t label = e - i;
        if (!label || label > 63 || n + label + 2 > room) return 0;
        m[n++] = static_cast<uint8_t>(label);
        for (; i < e; ++i) m[n++] = static_cast<uint8_t>(name[i]);
        ++i;
    }
    m[n++] = 0;
    return n;
}

size_t skip_name(const uint8_t* m, size_t len, size_t at) {
    while (at < len) {
        if (!m[at]) return at + 1;
        if (m[at] >= 0xC0u) return at + 2;
        at += m[at] + 1u;
    }
    return len + 1;
}

void dns_check_result(Query* q, const Ip& server, const Ip* a, int rcode) {
    const Iface* main = iface_main();
    q->result.ip(server).str(rcode >= 0 ? " dns_rx=1 rcode=" : " dns_tx=1");
    if (rcode >= 0) q->result.num(static_cast<uint32_t>(rcode));
    if (a) q->result.str(" a=").ip(*a);
    if (main && main->nic) q->result.str(" rx_repost=").num(main->nic->rx_reposted).str(" irq=").num(main->nic->irq_wakeups);
    finish(q, 0);
}

void dns_reply(void* ctx, const Rx& rx, uint16_t port, const uint8_t* m, size_t len) {
    auto* q = static_cast<Query*>(ctx);
    if (q->stage != Stage::kResolving || port != 53 || len < 12 || rd_be16(m) != q->id || !(m[2] & 0x80u)) return;
    bool asked = false;
    for (const Ip& s : q->servers) asked |= s == rx.src;
    if (!asked) return;
    const uint16_t qdcount = rd_be16(m + 4);
    if (qdcount != 1u) return;
    uint8_t expect_q[256]{};
    const size_t qn = put_name(expect_q, sizeof(expect_q), q->name);
    if (!qn || 12u + qn + 4u > len) return;
    for (size_t k = 0; k < qn; ++k) {
        const uint8_t a = m[12u + k], b = expect_q[k];
        const uint8_t la = (a >= 'A' && a <= 'Z') ? static_cast<uint8_t>(a + 32) : a;
        const uint8_t lb = (b >= 'A' && b <= 'Z') ? static_cast<uint8_t>(b + 32) : b;
        if (la != lb) return;
    }
    const uint16_t want = q->want6 ? kTypeAaaa : kTypeA;
    if (rd_be16(m + 12u + qn) != want || rd_be16(m + 12u + qn + 2u) != 1u) return;
    size_t at = 12u + qn + 4u;
    const int rcode = m[3] & 15;
    for (uint32_t i = rd_be16(m + 6); i; --i) {
        at = skip_name(m, len, at);
        if (at + 10 > len) break;
        const uint16_t type = rd_be16(m + at), size = rd_be16(m + at + 8);
        at += 10;
        if (at + size > len) break;
        if (type == want && size == (q->want6 ? 16 : 4)) {
            const Ip ip = ip_from(m + at, !q->want6);
            return q->check ? dns_check_result(q, rx.src, &ip, rcode) : resolved(q, &ip);
        }
        at += size;
    }
    if (q->check) return dns_check_result(q, rx.src, nullptr, rcode);
    if (rcode == 2 || rcode == 5) { // this server cannot tell: ask the next one
        q->at = g_now;
        return wake_at(g_now);
    }
    resolved(q, nullptr);
}

void dns_step(Query* q) {
    if (!q->sock && !(q->sock = udp_create())) return resolved(q, nullptr);
    q->sock->sink = dns_reply;
    q->sock->ctx = q;
    if (q->tries >= kDnsRounds * q->servers.size()) {
        if (q->check && q->servers.size()) return dns_check_result(q, q->servers[0], nullptr, -1);
        return resolved(q, nullptr);
    }
    const Ip server = q->servers[q->tries++ % q->servers.size()];
    uint8_t m[12 + 256 + 4]{};
    wr_be16(m, q->id);
    m[2] = 1; // recursion desired
    m[5] = 1;
    const size_t n = put_name(m + 12, 256, q->name);
    if (!n) return resolved(q, nullptr);
    wr_be16(m + 12 + n, q->want6 ? kTypeAaaa : kTypeA);
    wr_be16(m + 14 + n, 1);
    again(q, udp_send(q->sock, server, 53, m, 16 + n) < 0 ? 0 : kDnsMs);
}

void find_servers(Query* q) {
    static constexpr IfKind kOrder[] = {IfKind::kWireguard, IfKind::kWired, IfKind::kWifi, IfKind::kWwan};
    for (const IfKind kind : kOrder) {
        for (const Iface* i : g_ifaces) {
            if (i->kind != kind || !i->online()) continue;
            for (const Ip& s : i->static_dns) (void)q->servers.push(s);
            for (const Ip& s : i->dns) (void)q->servers.push(s);
        }
    }
}

void start_lookup(Query* q) {
    Iface* ifc = nullptr;
    const char* n = q->name.data();
    const size_t len = q->name.size();
    Ip ip;
    if (word_is(n, len, "localhost") && !q->check) {
        if (!q->want6) ip = ip4(0x7F000001u);
        else ip.b[15] = 1;
        return resolved(q, &ip);
    }
    if (word_is(n, len, "gateway")) return resolved(q, route_gateway(!q->want6, &ip, &ifc) ? &ip : nullptr);
    if (parse_ip(n, len, &ip)) return resolved(q, q->want6 && ip.v4() ? nullptr : &ip);
    find_servers(q);
    q->stage = Stage::kResolving;
    q->id = static_cast<uint16_t>(random32());
    q->tries = 0;
    dns_step(q);
}

// --- SNTP (RFC 4330) ---

int32_t set_clock(uint64_t seconds) {
    const int32_t fd = usr::p9_open(g_ring, "/dev/rtc", abi::kOpenWrite);
    if (fd < 0) return fd;
    char t[24];
    size_t n = usr::append_uint(t, 0, seconds);
    t[n++] = '\n';
    const int32_t r = usr::ring_call(g_ring, usr::make_sqe(abi::OpCode::kWrite, static_cast<uint32_t>(fd), reinterpret_cast<uintptr_t>(t), static_cast<uint32_t>(n), 0, 0));
    usr::ring_call(g_ring, usr::make_sqe(abi::OpCode::kClose, static_cast<uint32_t>(fd), 0, 0, 0, 0));
    return r;
}

void ntp_reply(void* ctx, const Rx& rx, uint16_t port, const uint8_t* m, size_t len) {
    auto* q = static_cast<Query*>(ctx);
    if (q->stage != Stage::kRunning || port != 123 || len < 48 || !(rx.src == q->target)) return;
    if ((m[0] & 7u) != 4 || !m[1] || rd_be32(m + 24) != q->block_size) return; // mode, stratum, our transmit time
    const uint32_t s = rd_be32(m + 40);
    if (m[0] >> 6 == 3 || m[1] > 15 || !s) return; // the server has no time itself (RFC 4330, 5)
    const uint64_t unix_time = static_cast<uint64_t>(s) + (s & 0x80000000u ? 0 : 1ULL << 32) - 2208988800ULL;
    q->result.str("ntp=").num(unix_time).str(set_clock(unix_time) < 0 ? " clock not set\n" : " synced\n");
    finish(q, 0);
}

void ntp_step(Query* q) {
    if ((!q->sock && !(q->sock = udp_create())) || q->tries++ == kNtpTries) {
        q->result.str("ntp timeout\n");
        return finish(q, 0);
    }
    q->sock->sink = ntp_reply;
    q->sock->ctx = q;
    uint8_t m[48]{};
    m[0] = 0x23; // version 4, client
    q->block_size = random32(); // echoed by the server
    wr_be32(m + 40, q->block_size);
    (void)udp_send(q->sock, q->target, 123, m, sizeof(m));
    again(q, kNtpMs);
}

// --- TFTP (RFC 1350, block size option of RFC 2348) ---

void tftp_ack(Query* q) {
    uint8_t m[4];
    wr_be16(m, 4);
    wr_be16(m + 2, q->block);
    (void)udp_send(q->sock, q->target, q->peer, m, 4);
    again(q, kTftpMs);
}

void tftp_reply(void* ctx, const Rx& rx, uint16_t port, const uint8_t* m, size_t len) {
    auto* q = static_cast<Query*>(ctx);
    if (q->stage != Stage::kRunning || len < 4 || !(rx.src == q->target) || (q->peer && port != q->peer)) return;
    const uint16_t op = rd_be16(m), block = rd_be16(m + 2);
    if (op == 5) return finish(q, abi::kErrNoEnt);
    if (op == 6 && !q->peer) { // options accepted
        q->peer = port;
        for (size_t i = 2; i < len;) {
            size_t k = i;
            while (k < len && m[k]) ++k;
            size_t v = k + 1;
            while (v < len && m[v]) ++v;
            if (v >= len) break;
            uint32_t size = 0;
            if (word_is(reinterpret_cast<const char*>(m + i), k - i, "blksize") && parse_num(reinterpret_cast<const char*>(m + k + 1), v - k - 1, 65464, &size) && size >= 8)
                q->block_size = size;
            i = v + 1;
        }
        q->tries = 0;
        return tftp_ack(q);
    }
    if (op != 3) return;
    q->peer = port;
    if (block != static_cast<uint16_t>(q->block + 1u)) return block == q->block ? tftp_ack(q) : void();
    const size_t n = len - 4;
    constexpr size_t kMaxTftpBytes = 16u * 1024u * 1024u;
    if (n > kMaxTftpBytes || q->result.v.size() > kMaxTftpBytes - n) {
        q->result.v.reset();
        return finish(q, abi::kErrTooBig);
    }
    if (!q->result.v.append(reinterpret_cast<const char*>(m + 4), n)) return finish(q, abi::kErrNoMem);
    ++q->block;
    q->tries = 0;
    tftp_ack(q);
    if (n < q->block_size) finish(q, static_cast<int32_t>(q->result.v.size()));
}

void tftp_step(Query* q) {
    if ((!q->sock && !(q->sock = udp_create())) || q->tries++ == kTftpTries) {
        q->result.v.reset();
        return finish(q, abi::kErrTimedOut);
    }
    q->sock->sink = tftp_reply;
    q->sock->ctx = q;
    if (q->peer) return tftp_ack(q);
    Hop hop;
    if (!route_find(q->target, Ip{}, nullptr, &hop)) return finish(q, abi::kErrNoEnt);
    Text m;
    m.bytes("\0\1", 2).bytes(q->file.data(), q->file.size()).bytes("\0octet\0blksize\0", 15);
    m.num(hop.ifc->ip_mtu(q->target.v4()) - (q->target.v4() ? 32u : 52u)).bytes("\0", 1);
    (void)udp_send(q->sock, q->target, 69, m.v.data(), m.v.size());
    again(q, kTftpMs);
}

// --- Common ---

void step(Query* q) {
    if (q->stage == Stage::kWaiting) {
        if (!due(q->until) && iface_configuring()) return again(q, 50);
        return start_lookup(q);
    }
    if (q->stage == Stage::kResolving) return dns_step(q);
    switch (q->kind) {
    case QueryKind::kPing:
    case QueryKind::kPing6: return ping_step(q);
    case QueryKind::kNtp: return ntp_step(q);
    case QueryKind::kTftp: return tftp_step(q);
    default: return;
    }
}

// The address of the host is known, or will not be.
void resolved(Query* q, const Ip* ip) {
    udp_free(q->sock);
    q->sock = nullptr;
    if (q->kind == QueryKind::kDns) {
        if (ip) q->result.ip(*ip).str("\n");
        else if (q->check) q->result.str("no_server");
        else q->result.str(q->want6 ? "::\n" : "0.0.0.0\n");
        return finish(q, 0);
    }
    if (!ip) {
        if (q->kind == QueryKind::kTftp) return finish(q, abi::kErrNoEnt);
        q->result.str(q->kind == QueryKind::kNtp ? "ntp " : q->kind == QueryKind::kPing6 ? "ping6 " : "ping ");
        q->result.str(q->check ? "no_gateway\n" : "unknown host\n");
        return finish(q, 0);
    }
    q->target = *ip;
    q->stage = Stage::kRunning;
    q->tries = 0;
    q->id = ++g_next_id;
    step(q);
}

}

Query* query_start(QueryKind kind, const char* cmd, size_t len) {
    Query* q = make<Query>();
    if (!q) return nullptr;
    q->kind = kind;
    q->check = !cmd;
    q->want6 = kind == QueryKind::kPing6;
    Words w(cmd ? cmd : "", len);
    const char* p = "gateway";
    size_t n = 7;
    if (!cmd) {
        if (kind == QueryKind::kDns) p = "localhost", n = 9;
        if (kind == QueryKind::kNtp) q->result.str("ntp ready\n");
        if (kind == QueryKind::kNtp || kind == QueryKind::kTftp) {
            finish(q, 0);
            return q;
        }
    } else {
        if (kind == QueryKind::kDns) {
            if (w.next_is("resolve6") || w.next_is("aaaa")) q->want6 = true;
            else (void)w.next_is("resolve");
        }
        bool ok = w.next(&p, &n);
        if (ok && kind == QueryKind::kTftp) { // [server] file
            const char* f;
            size_t fl;
            if (w.next(&f, &fl)) (void)q->file.append(f, fl);
            else (void)q->file.append(p, n), p = "gateway", n = 7;
        }
        if (!ok) {
            destroy(q);
            return nullptr;
        }
    }
    if (!q->name.append(p, n) || !g_running.push(q)) {
        destroy(q);
        return nullptr;
    }
    ++q->refs;
    q->until = g_now + kConfigMs;
    step(q);
    wake_at(g_now); // leaves the list there
    return q;
}

void query_ref(Query* q) { ++q->refs; }

void query_unref(Query* q) {
    if (q && !--q->refs) {
        udp_free(q->sock);
        destroy(q);
    }
}

bool query_done(const Query* q) { return q->stage == Stage::kDone; }
int32_t query_status(const Query* q) { return q->status; }
const Vec<char>& query_result(const Query* q) { return q->result.v; }

void query_echo(const Rx& rx, uint16_t id, uint16_t seq) {
    for (Query* q : g_running) {
        if (q->stage != Stage::kRunning || (q->kind != QueryKind::kPing && q->kind != QueryKind::kPing6)) continue;
        if (q->id == id && q->target == rx.src) return ping_result(q, "", seq, rx.ttl);
    }
}

void queries_timers() {
    for (size_t i = g_running.size(); i-- > 0;) {
        Query* q = g_running[i];
        if (!query_done(q)) {
            if (due(q->at)) step(q);
            else wake_at(q->at);
        }
        if (!query_done(q)) continue;
        g_running[i] = g_running.back();
        g_running.pop();
        query_unref(q);
    }
}

} // namespace net
