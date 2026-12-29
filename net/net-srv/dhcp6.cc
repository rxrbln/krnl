// DHCPv6 client (RFC 8415) with IA_NA, IA_PD prefix delegation, Rapid Commit and DNS (RFC 3646)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "net.h"

namespace net {

enum class Dhcp6State : uint8_t {
    kOff,
    kSoliciting,
    kRequesting,
    kBound,
    kRenewing,
    kRebinding,
    kInfoReq,
    kInfoBound,
};

struct Dhcp6Addr {
    Ip ip;
    uint32_t pref_s = 0;
    uint32_t valid_s = 0;
    uint32_t at = 0;
};

struct Dhcp6Prefix {
    Ip prefix;
    uint8_t len = 0;
    uint32_t pref_s = 0;
    uint32_t valid_s = 0;
    uint32_t at = 0;
};

struct Dhcp6Lease {
    Dhcp6Opts cfg;
    Dhcp6State state = Dhcp6State::kOff;
    uint32_t xid = 0;
    uint32_t tries = 0;
    uint32_t rt_ms = 0;
    uint32_t at = 0;        // next retransmission or state step
    uint32_t started = 0;   // start of current transaction (for ELAPSED_TIME)
    uint32_t bound_at = 0;  // when current lease was obtained/renewed
    uint32_t t1_s = 0;
    uint32_t t2_s = 0;
    uint32_t valid_s = 0;
    uint32_t sol_max_rt_s = 120;
    uint32_t inf_max_rt_s = 3600;
    uint32_t iaid_na = 0;
    uint32_t iaid_pd = 0;

    Ip server_ip;
    uint8_t server_id[128]{};
    uint8_t server_id_len = 0;

    // Best ADVERTISE collected during SOLICIT when preference < 255
    bool has_offer = false;
    uint8_t offer_pref = 0;
    Ip offer_server_ip;
    uint8_t offer_server_id[128]{};
    uint8_t offer_server_id_len = 0;
    Vec<Dhcp6Addr> offer_addrs;
    Vec<Dhcp6Prefix> offer_prefixes;

    // Active bound state
    Vec<Dhcp6Addr> addrs;
    Vec<Dhcp6Prefix> prefixes;
    Vec<Ip> dns;
};

struct PdBind {
    char from[sizeof(Iface::name)]{};
    uint32_t id = 0;
    bool eui64 = false;
    Vec<Ip> applied_addrs;
    Vec<Ip> applied_prefixes;
};

namespace {

constexpr uint16_t kClientPort = 546, kServerPort = 547;
constexpr uint8_t kMsgSolicit = 1, kMsgAdvertise = 2, kMsgRequest = 3, kMsgRenew = 5,
                  kMsgRebind = 6, kMsgReply = 7, kMsgRelease = 8, kMsgInfoReq = 11;

constexpr uint16_t kOptClientId = 1, kOptServerId = 2, kOptIaNa = 3, kOptIaAddr = 5,
                   kOptOro = 6, kOptPreference = 7, kOptElapsedTime = 8, kOptStatusCode = 13,
                   kOptRapidCommit = 14, kOptDnsServers = 23, kOptIaPd = 25, kOptIaPrefix = 26,
                   kOptSolMaxRt = 82, kOptInfMaxRt = 83;

constexpr uint16_t kStatusSuccess = 0, kStatusNoBinding = 3;

constexpr size_t kMaxDuid = 128;
constexpr size_t kMaxAddrs = 16;
constexpr size_t kMaxPrefixes = 16;
constexpr size_t kMaxDns = 8;
constexpr uint32_t kLongestS = 0x7FFFFFFFu / 1000u;

Ip all_dhcp_servers() {
    Ip a;
    a.b[0] = 0xFF, a.b[1] = 0x02, a.b[13] = 0x01, a.b[15] = 0x02; // ff02::1:2
    return a;
}

Ip link_local_of(const Iface* ifc) {
    for (const IfAddr& a : ifc->addrs) if (!a.ip.v4() && a.ip.link_local()) return a.ip;
    return Ip{};
}

void make_duid_ll(const Iface* ifc, uint8_t out[10]) {
    wr_be16(out, 3); // DUID-LL
    wr_be16(out + 2, 1); // Ethernet
    __builtin_memcpy(out + 4, ifc->mac, 6);
}

uint32_t clamp_s(uint32_t s) {
    if (s == kForever) return kForever;
    return s > kLongestS ? kLongestS : s;
}

uint32_t remaining_s(uint32_t at, uint32_t life_s) {
    if (life_s == kForever) return kForever;
    const uint32_t elapsed = (g_now - at) / 1000u;
    return elapsed >= life_s ? 0u : life_s - elapsed;
}

bool valid_global_ip6(const Ip& ip) {
    return !ip.v4() && !ip.any() && !ip.loopback() && !ip.multicast() && !ip.link_local();
}

bool carve_prefix64(const Ip& base, uint8_t base_len, uint32_t subnet_id, Ip* out) {
    if (base_len == 0 || base_len > 64) return false;
    const uint32_t avail = 64u - base_len;
    if (avail < 32u && subnet_id >= (1u << avail)) return false;
    const Ip masked = mask_ip(base, base_len);
    uint64_t hi = (static_cast<uint64_t>(rd_be32(masked.b)) << 32) | rd_be32(masked.b + 4);
    hi |= static_cast<uint64_t>(subnet_id);
    Ip r;
    wr_be32(r.b, static_cast<uint32_t>(hi >> 32));
    wr_be32(r.b + 4, static_cast<uint32_t>(hi & 0xFFFFFFFFu));
    *out = r;
    return true;
}

// --- Packet builder ---

struct Builder {
    uint8_t buf[1024]{};
    size_t n = 0;
    bool ok = true;

    void init(uint8_t msg_type, uint32_t xid) {
        buf[0] = msg_type;
        buf[1] = static_cast<uint8_t>((xid >> 16) & 0xFFu);
        buf[2] = static_cast<uint8_t>((xid >> 8) & 0xFFu);
        buf[3] = static_cast<uint8_t>(xid & 0xFFu);
        n = 4;
        ok = true;
    }

    bool put_opt(uint16_t code, const void* data, size_t len) {
        if (!ok || len > 0xFFFFu || n + 4u + len > sizeof(buf)) {
            ok = false;
            return false;
        }
        wr_be16(buf + n, code);
        wr_be16(buf + n + 2, static_cast<uint16_t>(len));
        if (len) __builtin_memcpy(buf + n + 4, data, len);
        n += 4u + len;
        return true;
    }
};

void put_ia_na(Builder& b, uint32_t iaid, const Vec<Dhcp6Addr>& addrs) {
    uint8_t tmp[12 + kMaxAddrs * 28];
    wr_be32(tmp, iaid);
    wr_be32(tmp + 4, 0);
    wr_be32(tmp + 8, 0);
    size_t len = 12;
    for (const Dhcp6Addr& a : addrs) {
        if (len + 28 > sizeof(tmp)) break;
        wr_be16(tmp + len, kOptIaAddr);
        wr_be16(tmp + len + 2, 24);
        __builtin_memcpy(tmp + len + 4, a.ip.b, 16);
        wr_be32(tmp + len + 20, a.pref_s);
        wr_be32(tmp + len + 24, a.valid_s);
        len += 28;
    }
    b.put_opt(kOptIaNa, tmp, len);
}

void put_ia_pd(Builder& b, uint32_t iaid, const Vec<Dhcp6Prefix>& prefixes, uint8_t hint_len, const Ip& hint_prefix) {
    uint8_t tmp[12 + kMaxPrefixes * 29];
    wr_be32(tmp, iaid);
    wr_be32(tmp + 4, 0);
    wr_be32(tmp + 8, 0);
    size_t len = 12;
    if (!prefixes.empty()) {
        for (const Dhcp6Prefix& p : prefixes) {
            if (len + 29 > sizeof(tmp)) break;
            wr_be16(tmp + len, kOptIaPrefix);
            wr_be16(tmp + len + 2, 25);
            wr_be32(tmp + len + 4, p.pref_s);
            wr_be32(tmp + len + 8, p.valid_s);
            tmp[len + 12] = p.len;
            __builtin_memcpy(tmp + len + 13, p.prefix.b, 16);
            len += 29;
        }
    } else if (hint_len > 0 && hint_len <= 128) {
        wr_be16(tmp + len, kOptIaPrefix);
        wr_be16(tmp + len + 2, 25);
        wr_be32(tmp + len + 4, 0);
        wr_be32(tmp + len + 8, 0);
        tmp[len + 12] = hint_len;
        const Ip masked = mask_ip(hint_prefix, hint_len);
        __builtin_memcpy(tmp + len + 13, masked.b, 16);
        len += 29;
    }
    b.put_opt(kOptIaPd, tmp, len);
}

void send_msg(Iface* ifc, uint8_t msg_type) {
    Dhcp6Lease& d = *ifc->dhcp6;
    const Ip ll = link_local_of(ifc);
    if (ll.any()) return;

    Builder b;
    b.init(msg_type, d.xid);

    uint8_t duid[10];
    make_duid_ll(ifc, duid);
    b.put_opt(kOptClientId, duid, sizeof(duid));

    const bool with_server = (msg_type == kMsgRequest || msg_type == kMsgRenew || msg_type == kMsgRelease);
    if (with_server) {
        const uint8_t* sid = msg_type == kMsgRequest ? d.offer_server_id : d.server_id;
        const uint8_t sid_len = msg_type == kMsgRequest ? d.offer_server_id_len : d.server_id_len;
        if (!sid_len) return;
        b.put_opt(kOptServerId, sid, sid_len);
    }

    uint32_t elapsed_cs = (g_now - d.started) / 10u;
    if (elapsed_cs > 0xFFFFu) elapsed_cs = 0xFFFFu;
    uint8_t elapsed_be[2];
    wr_be16(elapsed_be, static_cast<uint16_t>(elapsed_cs));
    b.put_opt(kOptElapsedTime, elapsed_be, 2);

    if (msg_type == kMsgSolicit && d.cfg.rapid_commit) b.put_opt(kOptRapidCommit, nullptr, 0);

    if (msg_type != kMsgRelease) {
        uint8_t oro[6];
        wr_be16(oro, kOptDnsServers);
        wr_be16(oro + 2, kOptSolMaxRt);
        wr_be16(oro + 4, kOptInfMaxRt);
        b.put_opt(kOptOro, oro, sizeof(oro));
    }

    if (msg_type != kMsgInfoReq) {
        const Vec<Dhcp6Addr> no_addrs;
        const Vec<Dhcp6Prefix> no_prefixes;
        const Vec<Dhcp6Addr>& req_addrs = msg_type == kMsgRequest ? d.offer_addrs
                                        : (msg_type == kMsgSolicit ? no_addrs : d.addrs);
        const Vec<Dhcp6Prefix>& req_pd = msg_type == kMsgRequest ? d.offer_prefixes
                                       : (msg_type == kMsgSolicit ? no_prefixes : d.prefixes);
        if (d.cfg.want_na) put_ia_na(b, d.iaid_na, req_addrs);
        if (d.cfg.want_pd) put_ia_pd(b, d.iaid_pd, req_pd, d.cfg.pd_hint_len, d.cfg.pd_hint_prefix);
    }

    if (!b.ok) return;
    udp_raw(ifc, ll, kClientPort, all_dhcp_servers(), kServerPort, b.buf, b.n);
}

// --- Downstream PD synchronization ---

void sync_pd_one(Iface* down, const Iface* up) {
    if (!down->pd || !word_is(down->pd->from, usr::cstr_len(down->pd->from), up->name)) return;
    PdBind& pd = *down->pd;

    Vec<Ip> want_prefixes;
    Vec<Ip> want_addrs;
    Vec<uint32_t> want_valids;

    if (up->dhcp6 && up->dhcp6->state >= Dhcp6State::kBound && up->dhcp6->state <= Dhcp6State::kRebinding) {
        for (const Dhcp6Prefix& p : up->dhcp6->prefixes) {
            const uint32_t rem = remaining_s(p.at, p.valid_s);
            if (!rem) continue;
            Ip sub;
            if (!carve_prefix64(p.prefix, p.len, pd.id, &sub)) continue;
            Ip host = pd.eui64 ? ndp_eui64(sub, down->mac) : sub;
            if (!pd.eui64) host.b[15] = 1;
            bool dup = false;
            for (const Ip& x : want_addrs) if (x == host) { dup = true; break; }
            if (dup) continue;
            (void)want_prefixes.push(sub);
            (void)want_addrs.push(host);
            (void)want_valids.push(rem);
        }
    }

    bool changed = false;

    // Remove previously delegated addresses/prefixes that are no longer valid
    for (size_t i = pd.applied_addrs.size(); i-- > 0;) {
        bool still = false;
        for (const Ip& w : want_addrs) if (w == pd.applied_addrs[i]) { still = true; break; }
        if (still) continue;
        const Ip old_pfx = pd.applied_prefixes[i];
        iface_del_addr(down, pd.applied_addrs[i]);
        if (ndp_ra_enabled(down)) ndp_ra_deprecate(down, old_pfx, 64);
        changed = true;
    }

    pd.applied_addrs.clear();
    pd.applied_prefixes.clear();

    // Install or refresh active delegated /64 prefixes
    for (size_t i = 0; i < want_addrs.size(); ++i) {
        bool had = false;
        for (const IfAddr& a : down->addrs) if (a.ip == want_addrs[i] && a.origin == Origin::kDhcp6) { had = true; break; }
        if (iface_add_addr(down, want_addrs[i], 64, Origin::kDhcp6, want_valids[i])) {
            (void)pd.applied_addrs.push(want_addrs[i]);
            (void)pd.applied_prefixes.push(want_prefixes[i]);
            if (!had) changed = true;
        }
    }

    if (changed && ndp_ra_enabled(down)) ndp_ra_notify(down);
}

void sync_pd_all(const Iface* up) {
    for (Iface* d : g_ifaces) {
        if (d != up && d->pd) sync_pd_one(d, up);
    }
}

void withdraw_pd_all(const Iface* up) {
    for (Iface* d : g_ifaces) {
        if (!d->pd || !word_is(d->pd->from, usr::cstr_len(d->pd->from), up->name)) continue;
        PdBind& pd = *d->pd;
        for (size_t i = 0; i < pd.applied_addrs.size(); ++i) {
            iface_del_addr(d, pd.applied_addrs[i]);
            if (ndp_ra_enabled(d)) ndp_ra_deprecate(d, pd.applied_prefixes[i], 64);
        }
        pd.applied_addrs.clear();
        pd.applied_prefixes.clear();
    }
}

// --- DNS helpers ---

void clear_dhcp6_dns(Iface* ifc) {
    Dhcp6Lease* d = ifc->dhcp6;
    if (!d) return;
    for (const Ip& old : d->dns) {
        for (size_t i = ifc->dns.size(); i-- > 0;) {
            if (ifc->dns[i] == old) {
                ifc->dns[i] = ifc->dns.back();
                ifc->dns.pop();
            }
        }
    }
    d->dns.clear();
}

void apply_dhcp6_dns(Iface* ifc, const Vec<Ip>& servers) {
    Dhcp6Lease* d = ifc->dhcp6;
    if (!d) return;
    clear_dhcp6_dns(ifc);
    for (const Ip& s : servers) {
        if (d->dns.size() >= kMaxDns) break;
        if (!valid_global_ip6(s) && !s.link_local()) continue;
        bool dup = false;
        for (const Ip& x : d->dns) if (x == s) { dup = true; break; }
        if (dup) continue;
        (void)d->dns.push(s);
        bool in_ifc = false;
        for (const Ip& x : ifc->dns) if (x == s) { in_ifc = true; break; }
        if (!in_ifc) (void)ifc->dns.push(s);
    }
}

// --- State transitions ---

void drop_lease(Iface* ifc) {
    Dhcp6Lease* d = ifc->dhcp6;
    if (!d) return;
    iface_drop(ifc, Origin::kDhcp6);
    clear_dhcp6_dns(ifc);
    d->addrs.clear();
    d->prefixes.clear();
    d->server_id_len = 0;
    d->server_ip = Ip{};
    d->t1_s = d->t2_s = d->valid_s = 0;
    withdraw_pd_all(ifc);
}

void clear_offer(Dhcp6Lease& d) {
    d.has_offer = false;
    d.offer_pref = 0;
    d.offer_server_ip = Ip{};
    d.offer_server_id_len = 0;
    d.offer_addrs.clear();
    d.offer_prefixes.clear();
}

void enter(Iface* ifc, Dhcp6State s) {
    Dhcp6Lease& d = *ifc->dhcp6;
    d.state = s;
    d.xid = random32() & 0xFFFFFFu;
    d.tries = 0;
    d.rt_ms = 0;
    d.started = g_now;
    d.at = g_now;
    if (s == Dhcp6State::kSoliciting) clear_offer(d);
    wake_at(g_now);
}

uint32_t jitter_ms(uint32_t base_ms) {
    // RFC 8415 §15: +/- 10% RAND
    const uint32_t span = base_ms / 5u + 1u;
    return base_ms - base_ms / 10u + (random32() % span);
}

// --- Option parser ---

struct ParsedMsg {
    bool has_client_id = false;
    bool client_id_match = false;
    uint8_t server_id[kMaxDuid]{};
    uint8_t server_id_len = 0;
    uint8_t pref = 0;
    bool rapid_commit = false;
    uint16_t status = kStatusSuccess;

    bool has_ia_na = false;
    uint16_t na_status = kStatusSuccess;
    uint32_t na_t1 = 0, na_t2 = 0;
    Vec<Dhcp6Addr> addrs;

    bool has_ia_pd = false;
    uint16_t pd_status = kStatusSuccess;
    uint32_t pd_t1 = 0, pd_t2 = 0;
    Vec<Dhcp6Prefix> prefixes;

    Vec<Ip> dns;
    uint32_t sol_max_rt_s = 0;
    uint32_t inf_max_rt_s = 0;
};

void parse_ia_na(const uint8_t* v, size_t len, uint32_t want_iaid, ParsedMsg& r) {
    if (len < 12) return;
    if (rd_be32(v) != want_iaid) return;
    const uint32_t t1 = rd_be32(v + 4);
    const uint32_t t2 = rd_be32(v + 8);
    if (t1 && t2 && t1 > t2) return; // RFC 8415 §18.2.9
    r.has_ia_na = true;
    r.na_t1 = t1;
    r.na_t2 = t2;
    for (size_t i = 12; i + 4 <= len;) {
        const uint16_t opt = rd_be16(v + i);
        const uint16_t olen = rd_be16(v + i + 2);
        i += 4;
        if (olen > len - i) return;
        const uint8_t* ov = v + i;
        i += olen;
        if (opt == kOptStatusCode && olen >= 2) {
            r.na_status = rd_be16(ov);
        } else if (opt == kOptIaAddr && olen >= 24 && r.addrs.size() < kMaxAddrs) {
            const Ip ip = ip_from(ov, false);
            const uint32_t pref = rd_be32(ov + 16);
            const uint32_t valid = rd_be32(ov + 20);
            if (!valid_global_ip6(ip) || pref > valid) continue;
            // Check nested IAADDR status code if present
            uint16_t st = kStatusSuccess;
            for (size_t k = 24; k + 4 <= olen;) {
                const uint16_t sopt = rd_be16(ov + k);
                const uint16_t slen = rd_be16(ov + k + 2);
                k += 4;
                if (slen > olen - k) break;
                if (sopt == kOptStatusCode && slen >= 2) st = rd_be16(ov + k);
                k += slen;
            }
            if (st != kStatusSuccess) continue;
            (void)r.addrs.push(Dhcp6Addr{ip, clamp_s(pref), clamp_s(valid), g_now});
        }
    }
}

void parse_ia_pd(const uint8_t* v, size_t len, uint32_t want_iaid, ParsedMsg& r) {
    if (len < 12) return;
    if (rd_be32(v) != want_iaid) return;
    const uint32_t t1 = rd_be32(v + 4);
    const uint32_t t2 = rd_be32(v + 8);
    if (t1 && t2 && t1 > t2) return; // RFC 8415 §18.2.9
    r.has_ia_pd = true;
    r.pd_t1 = t1;
    r.pd_t2 = t2;
    for (size_t i = 12; i + 4 <= len;) {
        const uint16_t opt = rd_be16(v + i);
        const uint16_t olen = rd_be16(v + i + 2);
        i += 4;
        if (olen > len - i) return;
        const uint8_t* ov = v + i;
        i += olen;
        if (opt == kOptStatusCode && olen >= 2) {
            r.pd_status = rd_be16(ov);
        } else if (opt == kOptIaPrefix && olen >= 25 && r.prefixes.size() < kMaxPrefixes) {
            const uint32_t pref = rd_be32(ov);
            const uint32_t valid = rd_be32(ov + 4);
            const uint8_t plen = ov[8];
            const Ip raw = ip_from(ov + 9, false);
            if (plen == 0 || plen > 128 || pref > valid) continue;
            const Ip pfx = mask_ip(raw, plen);
            if (!valid_global_ip6(pfx)) continue;
            uint16_t st = kStatusSuccess;
            for (size_t k = 25; k + 4 <= olen;) {
                const uint16_t sopt = rd_be16(ov + k);
                const uint16_t slen = rd_be16(ov + k + 2);
                k += 4;
                if (slen > olen - k) break;
                if (sopt == kOptStatusCode && slen >= 2) st = rd_be16(ov + k);
                k += slen;
            }
            if (st != kStatusSuccess) continue;
            (void)r.prefixes.push(Dhcp6Prefix{pfx, plen, clamp_s(pref), clamp_s(valid), g_now});
        }
    }
}

bool parse_msg(const Iface* ifc, const uint8_t* opts, size_t len, ParsedMsg& r) {
    const Dhcp6Lease& d = *ifc->dhcp6;
    uint8_t my_duid[10];
    make_duid_ll(ifc, my_duid);

    for (size_t i = 0; i + 4 <= len;) {
        const uint16_t opt = rd_be16(opts + i);
        const uint16_t olen = rd_be16(opts + i + 2);
        i += 4;
        if (olen > len - i) return false;
        const uint8_t* v = opts + i;
        i += olen;

        if (opt == kOptClientId) {
            r.has_client_id = true;
            r.client_id_match = (olen == sizeof(my_duid) && __builtin_memcmp(v, my_duid, sizeof(my_duid)) == 0);
        } else if (opt == kOptServerId && olen >= 1 && olen <= kMaxDuid) {
            __builtin_memcpy(r.server_id, v, olen);
            r.server_id_len = static_cast<uint8_t>(olen);
        } else if (opt == kOptPreference && olen == 1) {
            r.pref = v[0];
        } else if (opt == kOptRapidCommit && olen == 0) {
            r.rapid_commit = true;
        } else if (opt == kOptStatusCode && olen >= 2) {
            r.status = rd_be16(v);
        } else if (opt == kOptIaNa) {
            parse_ia_na(v, olen, d.iaid_na, r);
        } else if (opt == kOptIaPd) {
            parse_ia_pd(v, olen, d.iaid_pd, r);
        } else if (opt == kOptDnsServers) {
            for (size_t k = 0; k + 16 <= olen && r.dns.size() < kMaxDns; k += 16)
                (void)r.dns.push(ip_from(v + k, false));
        } else if (opt == kOptSolMaxRt && olen == 4) {
            const uint32_t v32 = rd_be32(v);
            if (v32 >= 60 && v32 <= 86400) r.sol_max_rt_s = v32;
        } else if (opt == kOptInfMaxRt && olen == 4) {
            const uint32_t v32 = rd_be32(v);
            if (v32 >= 60 && v32 <= 86400) r.inf_max_rt_s = v32;
        }
    }
    return r.has_client_id && r.client_id_match && r.server_id_len > 0;
}

bool has_usable_grant(const Dhcp6Lease& d, const ParsedMsg& r) {
    bool ok_na = false, ok_pd = false;
    if (d.cfg.want_na && r.has_ia_na && r.na_status == kStatusSuccess) {
        for (const Dhcp6Addr& a : r.addrs) if (a.valid_s > 0) { ok_na = true; break; }
    }
    if (d.cfg.want_pd && r.has_ia_pd && r.pd_status == kStatusSuccess) {
        for (const Dhcp6Prefix& p : r.prefixes) if (p.valid_s > 0) { ok_pd = true; break; }
    }
    return ok_na || ok_pd;
}

void bind_lease(Iface* ifc, const Ip& server_ip, const ParsedMsg& r) {
    Dhcp6Lease& d = *ifc->dhcp6;

    if (r.sol_max_rt_s) d.sol_max_rt_s = r.sol_max_rt_s;
    if (r.inf_max_rt_s) d.inf_max_rt_s = r.inf_max_rt_s;

    // Remove previous IA_NA addresses that were revoked or replaced
    for (const Dhcp6Addr& old : d.addrs) {
        bool kept = false;
        for (const Dhcp6Addr& nw : r.addrs) {
            if (nw.ip == old.ip && nw.valid_s > 0) { kept = true; break; }
        }
        if (!kept) iface_del_addr(ifc, old.ip);
    }

    // Remove previous unreachable PD loop-prevention routes that are gone
    for (const Dhcp6Prefix& old : d.prefixes) {
        bool kept = false;
        for (const Dhcp6Prefix& nw : r.prefixes) {
            if (nw.prefix == old.prefix && nw.len == old.len && nw.valid_s > 0) { kept = true; break; }
        }
        if (!kept) {
            const Ip none{};
            const Origin orig = Origin::kDhcp6;
            (void)route_del(old.prefix, old.len, ifc, &none, &orig);
        }
    }

    d.addrs.clear();
    d.prefixes.clear();

    uint32_t min_pref = kForever, min_valid = kForever;
    uint32_t max_valid = 0;

    if (d.cfg.want_na && r.has_ia_na && r.na_status == kStatusSuccess) {
        for (const Dhcp6Addr& a : r.addrs) {
            if (!a.valid_s) continue;
            if (!iface_add_addr(ifc, a.ip, 128, Origin::kDhcp6, a.valid_s)) continue;
            (void)d.addrs.push(a);
            if (a.pref_s && a.pref_s < min_pref) min_pref = a.pref_s;
            if (a.valid_s < min_valid) min_valid = a.valid_s;
            if (a.valid_s > max_valid) max_valid = a.valid_s;
        }
    }

    if (d.cfg.want_pd && r.has_ia_pd && r.pd_status == kStatusSuccess) {
        for (const Dhcp6Prefix& p : r.prefixes) {
            if (!p.valid_s) continue;
            (void)d.prefixes.push(p);
            // RFC 7084 WPD-5: install loop-prevention unreachable route for the full delegated prefix
            // (any assigned /64 on a LAN wins via longer prefix or lower metric)
            if (p.len < 128) (void)route_add(p.prefix, p.len, Ip{}, ifc, 4096, Origin::kDhcp6, p.valid_s, true);
            if (p.pref_s && p.pref_s < min_pref) min_pref = p.pref_s;
            if (p.valid_s < min_valid) min_valid = p.valid_s;
            if (p.valid_s > max_valid) max_valid = p.valid_s;
        }
    }

    if (d.addrs.empty() && d.prefixes.empty()) {
        // Server revoked everything (valid_lifetime == 0)
        drop_lease(ifc);
        enter(ifc, Dhcp6State::kSoliciting);
        return;
    }

    d.server_ip = server_ip;
    __builtin_memcpy(d.server_id, r.server_id, r.server_id_len);
    d.server_id_len = r.server_id_len;
    clear_offer(d);

    d.state = Dhcp6State::kBound;
    d.tries = 0;
    d.bound_at = g_now;
    d.valid_s = max_valid ? clamp_s(max_valid) : kForever;

    // Choose earliest non-zero T1 and T2 across active IAs; default to 0.5 / 0.8 of min_pref (RFC 8415 §14.2)
    uint32_t t1 = 0, t2 = 0;
    auto pick_min = [](uint32_t& cur, uint32_t v) { if (v && (!cur || v < cur)) cur = v; };
    if (!d.addrs.empty()) { pick_min(t1, r.na_t1); pick_min(t2, r.na_t2); }
    if (!d.prefixes.empty()) { pick_min(t1, r.pd_t1); pick_min(t2, r.pd_t2); }

    const uint32_t ref_s = min_pref != kForever ? min_pref : min_valid;
    if (!t1) t1 = ref_s == kForever ? kForever : (ref_s / 2u ? ref_s / 2u : 1u);
    if (!t2) t2 = ref_s == kForever ? kForever : (ref_s - ref_s / 5u ? ref_s - ref_s / 5u : 1u);
    d.t1_s = clamp_s(t1);
    d.t2_s = clamp_s(t2);
    if (d.t1_s != kForever && d.t2_s != kForever && d.t1_s > d.t2_s) d.t1_s = d.t2_s;
    if (d.valid_s != kForever) {
        if (d.t2_s > d.valid_s) d.t2_s = d.valid_s;
        if (d.t1_s > d.t2_s) d.t1_s = d.t2_s;
    }

    if (!r.dns.empty()) apply_dhcp6_dns(ifc, r.dns);
    sync_pd_all(ifc);
    dhcp6_timers(ifc);
}

bool lease_age(const Dhcp6Lease& d, uint32_t at_s) {
    return at_s != kForever && (g_now - d.bound_at) / 1000u >= at_s;
}

void ensure_lease(Iface* ifc) {
    if (ifc->dhcp6) return;
    ifc->dhcp6 = make<Dhcp6Lease>();
    if (!ifc->dhcp6) return;
    const uint32_t base = rd_be32(ifc->mac + 2);
    ifc->dhcp6->iaid_na = base ? base : (ifc->unit + 1u);
    ifc->dhcp6->iaid_pd = ifc->dhcp6->iaid_na ^ 0x80000001u;
}

} // namespace

void dhcp6_configure(Iface* ifc, const Dhcp6Opts& opts) {
    ensure_lease(ifc);
    if (!ifc->dhcp6) return;
    Dhcp6Lease& d = *ifc->dhcp6;
    if (dhcp6_bound(ifc)) dhcp6_stop(ifc, false);
    d.cfg = opts;
    ifc->use_dhcp6 = true;
    if (ifc->online()) dhcp6_start(ifc);
}

void dhcp6_start(Iface* ifc) {
    if (!ifc->use_dhcp6 || !ifc->dhcp6) return;
    Dhcp6Lease& d = *ifc->dhcp6;
    if (d.cfg.info_only) {
        enter(ifc, Dhcp6State::kInfoReq);
        return;
    }
    if (d.cfg.auto_mode && !d.cfg.want_na && !d.cfg.want_pd) {
        // Wait for RA M/O flags (or trigger immediately if we already saw them)
        if (ifc->ra_managed) {
            d.cfg.want_na = true;
            enter(ifc, Dhcp6State::kSoliciting);
        } else if (ifc->ra_other) {
            enter(ifc, Dhcp6State::kInfoReq);
        } else {
            d.state = Dhcp6State::kOff;
        }
        return;
    }
    if (d.cfg.want_na || d.cfg.want_pd) enter(ifc, Dhcp6State::kSoliciting);
}

void dhcp6_stop(Iface* ifc, bool disable) {
    if (!ifc->dhcp6) {
        if (disable) ifc->use_dhcp6 = false;
        return;
    }
    Dhcp6Lease& d = *ifc->dhcp6;
    const bool bound = (d.state >= Dhcp6State::kBound && d.state <= Dhcp6State::kRebinding);
    if (bound && ifc->online() && d.server_id_len && (!d.addrs.empty() || !d.prefixes.empty())) {
        d.xid = random32() & 0xFFFFFFu;
        d.started = g_now;
        send_msg(ifc, kMsgRelease);
    }
    d.state = Dhcp6State::kOff;
    clear_offer(d);
    drop_lease(ifc);
    if (disable) {
        ifc->use_dhcp6 = false;
        d.cfg = Dhcp6Opts{};
    }
}

void dhcp6_free(Iface* ifc) {
    destroy(ifc->dhcp6);
    ifc->dhcp6 = nullptr;
    dhcp6_pd_unbind(ifc);
}

void dhcp6_detach(const Iface* ifc) {
    withdraw_pd_all(ifc);
}

void dhcp6_on_ra(Iface* ifc, bool managed, bool other) {
    if (!ifc->use_dhcp6 || !ifc->dhcp6) return;
    Dhcp6Lease& d = *ifc->dhcp6;
    if (!d.cfg.auto_mode) return;
    if (managed && !d.cfg.want_na) {
        d.cfg.want_na = true;
        if (d.state == Dhcp6State::kOff || d.state == Dhcp6State::kInfoReq || d.state == Dhcp6State::kInfoBound)
            enter(ifc, Dhcp6State::kSoliciting);
    } else if (other && !d.cfg.want_na && !d.cfg.want_pd && d.state == Dhcp6State::kOff) {
        enter(ifc, Dhcp6State::kInfoReq);
    }
}

bool dhcp6_bound(const Iface* ifc) {
    return ifc->dhcp6 && ifc->dhcp6->state >= Dhcp6State::kBound && ifc->dhcp6->state <= Dhcp6State::kRebinding;
}

bool dhcp6_has_dns(const Iface* ifc, const Ip& ip) {
    if (!ifc->dhcp6) return false;
    for (const Ip& s : ifc->dhcp6->dns) if (s == ip) return true;
    return false;
}

void dhcp6_input(Iface* ifc, const Ip& src, const uint8_t* m, size_t len) {
    if (!ifc->dhcp6 || len < 4) return;
    Dhcp6Lease& d = *ifc->dhcp6;
    if (d.state == Dhcp6State::kOff || d.state == Dhcp6State::kBound || d.state == Dhcp6State::kInfoBound) return;

    const uint8_t type = m[0];
    const uint32_t xid = (static_cast<uint32_t>(m[1]) << 16) | (static_cast<uint32_t>(m[2]) << 8) | m[3];
    if (xid != d.xid) return;

    ParsedMsg r;
    if (!parse_msg(ifc, m + 4, len - 4, r)) return;

    if (d.state == Dhcp6State::kInfoReq) {
        if (type != kMsgReply || r.status != kStatusSuccess) return;
        if (r.inf_max_rt_s) d.inf_max_rt_s = r.inf_max_rt_s;
        if (!r.dns.empty()) apply_dhcp6_dns(ifc, r.dns);
        d.server_ip = src;
        __builtin_memcpy(d.server_id, r.server_id, r.server_id_len);
        d.server_id_len = r.server_id_len;
        d.state = Dhcp6State::kInfoBound;
        d.bound_at = g_now;
        dhcp6_timers(ifc);
        return;
    }

    if (d.state == Dhcp6State::kSoliciting) {
        if (type == kMsgReply && d.cfg.rapid_commit && r.rapid_commit && r.status == kStatusSuccess && has_usable_grant(d, r)) {
            bind_lease(ifc, src, r);
            return;
        }
        if (type != kMsgAdvertise || r.status != kStatusSuccess || !has_usable_grant(d, r)) return;
        if (r.sol_max_rt_s) d.sol_max_rt_s = r.sol_max_rt_s;
        if (!d.has_offer || r.pref > d.offer_pref) {
            d.has_offer = true;
            d.offer_pref = r.pref;
            d.offer_server_ip = src;
            __builtin_memcpy(d.offer_server_id, r.server_id, r.server_id_len);
            d.offer_server_id_len = r.server_id_len;
            d.offer_addrs = static_cast<Vec<Dhcp6Addr>&&>(r.addrs);
            d.offer_prefixes = static_cast<Vec<Dhcp6Prefix>&&>(r.prefixes);
        }
        // RFC 8415 §18.2.1: preference 255 or after first retransmit -> immediately REQUEST
        if (d.offer_pref == 255 || d.tries > 1) {
            enter(ifc, Dhcp6State::kRequesting);
            dhcp6_timers(ifc);
        }
        return;
    }

    if (type != kMsgReply) return;

    // Verify Server ID matches during REQUEST and RENEW
    if (d.state == Dhcp6State::kRequesting) {
        if (r.server_id_len != d.offer_server_id_len || __builtin_memcmp(r.server_id, d.offer_server_id, r.server_id_len) != 0)
            return;
    } else if (d.state == Dhcp6State::kRenewing) {
        if (r.server_id_len != d.server_id_len || __builtin_memcmp(r.server_id, d.server_id, r.server_id_len) != 0)
            return;
    }

    const bool no_binding = (r.status == kStatusNoBinding) ||
                            (d.cfg.want_na && r.has_ia_na && r.na_status == kStatusNoBinding) ||
                            (d.cfg.want_pd && r.has_ia_pd && r.pd_status == kStatusNoBinding);
    if (no_binding) {
        drop_lease(ifc);
        enter(ifc, Dhcp6State::kSoliciting);
        return;
    }

    if (r.status != kStatusSuccess) {
        if (d.state == Dhcp6State::kRequesting) enter(ifc, Dhcp6State::kSoliciting);
        return;
    }

    bind_lease(ifc, src, r);
}

void dhcp6_timers(Iface* ifc) {
    if (!ifc->dhcp6) return;
    Dhcp6Lease& d = *ifc->dhcp6;

    switch (d.state) {
    case Dhcp6State::kOff:
        return;
    case Dhcp6State::kBound:
        if (!lease_age(d, d.t1_s)) {
            if (d.t1_s != kForever) wake_at(g_now + 1000);
            return;
        }
        enter(ifc, lease_age(d, d.t2_s) ? Dhcp6State::kRebinding : Dhcp6State::kRenewing);
        break;
    case Dhcp6State::kInfoBound:
        if (!lease_age(d, d.inf_max_rt_s)) {
            wake_at(g_now + 1000);
            return;
        }
        enter(ifc, Dhcp6State::kInfoReq);
        break;
    case Dhcp6State::kRenewing:
        if (lease_age(d, d.t2_s)) enter(ifc, Dhcp6State::kRebinding);
        break;
    default:
        break;
    }

    const bool extending = (d.state == Dhcp6State::kRenewing || d.state == Dhcp6State::kRebinding);
    if (extending && lease_age(d, d.valid_s)) {
        drop_lease(ifc);
        enter(ifc, Dhcp6State::kSoliciting);
    }

    if (!due(d.at)) {
        wake_at(d.at);
        return;
    }

    // If soliciting and we collected an ADVERTISE (pref < 255) during the first RT window, advance to REQUEST now
    if (d.state == Dhcp6State::kSoliciting && d.has_offer) {
        enter(ifc, Dhcp6State::kRequesting);
    }

    if (d.state == Dhcp6State::kRequesting && d.tries >= 5) {
        clear_offer(d);
        enter(ifc, Dhcp6State::kSoliciting);
    }

    uint8_t msg = kMsgSolicit;
    uint32_t irt = 1000, mrt = d.sol_max_rt_s * 1000u;
    switch (d.state) {
    case Dhcp6State::kSoliciting: msg = kMsgSolicit; irt = 1000; mrt = d.sol_max_rt_s * 1000u; break;
    case Dhcp6State::kRequesting: msg = kMsgRequest; irt = 1000; mrt = 30000; break;
    case Dhcp6State::kRenewing:   msg = kMsgRenew;   irt = 10000; mrt = 600000; break;
    case Dhcp6State::kRebinding:  msg = kMsgRebind;  irt = 10000; mrt = 600000; break;
    case Dhcp6State::kInfoReq:    msg = kMsgInfoReq; irt = 1000; mrt = d.inf_max_rt_s * 1000u; break;
    default: return;
    }

    send_msg(ifc, msg);
    ++d.tries;
    uint32_t next_rt = d.rt_ms ? (d.rt_ms <= mrt / 2u ? d.rt_ms * 2u : mrt) : irt;
    next_rt = jitter_ms(next_rt);
    if (next_rt > mrt) next_rt = mrt;
    d.rt_ms = next_rt;
    d.at = g_now + next_rt;
    wake_at(d.at);
}

void dhcp6_text(const Iface* ifc, Text& out) {
    static constexpr const char* kNames[] = {"off", "soliciting", "requesting", "bound", "renewing", "rebinding", "inforeq", "infobound"};
    if (!ifc->dhcp6 || !ifc->use_dhcp6) {
        out.str("off");
        return;
    }
    const Dhcp6Lease& d = *ifc->dhcp6;
    out.str(kNames[static_cast<size_t>(d.state)]);
    if (d.cfg.want_na) out.str(" na");
    if (d.cfg.want_pd) {
        out.str(" pd");
        if (d.cfg.pd_hint_len) out.str("/").num(d.cfg.pd_hint_len);
    }
    if (d.cfg.auto_mode) out.str(" auto");
    if (d.cfg.info_only) out.str(" info");
    if (d.state < Dhcp6State::kBound || d.state == Dhcp6State::kInfoReq) return;
    if (!d.server_ip.any()) out.str(" server ").ip(d.server_ip);
    for (const Dhcp6Prefix& p : d.prefixes) {
        out.str(" prefix ").prefix(p.prefix, p.len);
        const uint32_t rem = remaining_s(p.at, p.valid_s);
        if (rem == kForever) out.str("(unlimited)");
        else out.str("(").num(rem).str("s)");
    }
    if (d.state <= Dhcp6State::kRebinding) {
        out.str(" t1 ").num(d.t1_s).str(" t2 ").num(d.t2_s).str(" age ").num((g_now - d.bound_at) / 1000u);
    }
}

void dhcp6_summary_text(Text& out) {
    bool any = false;
    for (const Iface* i : g_ifaces) {
        if (!i->dhcp6 && !i->pd) continue;
        if (i->use_dhcp6 && i->dhcp6) {
            out.str(i->name).str(" dhcp6 ");
            dhcp6_text(i, out);
            out.str("\n");
            any = true;
        }
        if (i->pd) {
            out.str(i->name).str(" ");
            dhcp6_pd_text(i, out);
            out.str("\n");
            any = true;
        }
    }
    if (!any) out.str("dhcp6=off\n");
}

int32_t dhcp6_pd_bind(Iface* ifc, const char* upstream, size_t upstream_len, bool has_id, uint32_t id, bool eui64) {
    if (!ifc || !ifc->ether() || !upstream_len || upstream_len >= sizeof(PdBind::from)) return abi::kErrInval;
    if (word_is(upstream, upstream_len, ifc->name)) return abi::kErrInval;

    // Auto-select lowest unused subnet ID on this upstream if not explicitly specified
    if (!has_id) {
        id = 0;
        for (;;) {
            bool used = false;
            for (const Iface* o : g_ifaces) {
                if (o != ifc && o->pd && usr::cstr_len(o->pd->from) == upstream_len &&
                    __builtin_memcmp(o->pd->from, upstream, upstream_len) == 0 && o->pd->id == id) {
                    used = true;
                    break;
                }
            }
            if (!used) break;
            ++id;
        }
    }

    if (ifc->pd) dhcp6_pd_unbind(ifc);
    if (!ifc->pd && !(ifc->pd = make<PdBind>())) return abi::kErrNoMem;
    __builtin_memset(ifc->pd->from, 0, sizeof(ifc->pd->from));
    __builtin_memcpy(ifc->pd->from, upstream, upstream_len);
    ifc->pd->id = id;
    ifc->pd->eui64 = eui64;

    if (Iface* up = iface_named(upstream, upstream_len)) sync_pd_one(ifc, up);
    return abi::kErrOk;
}

void dhcp6_pd_unbind(Iface* ifc) {
    if (!ifc || !ifc->pd) return;
    PdBind& pd = *ifc->pd;
    for (size_t i = 0; i < pd.applied_addrs.size(); ++i) {
        iface_del_addr(ifc, pd.applied_addrs[i]);
        if (ndp_ra_enabled(ifc)) ndp_ra_deprecate(ifc, pd.applied_prefixes[i], 64);
    }
    pd.applied_addrs.clear();
    pd.applied_prefixes.clear();
    destroy(ifc->pd);
    ifc->pd = nullptr;
}

void dhcp6_pd_text(const Iface* ifc, Text& out) {
    if (!ifc || !ifc->pd) return;
    const PdBind& pd = *ifc->pd;
    out.str("pd from ").str(pd.from).str(" id ").num(pd.id);
    if (pd.eui64) out.str(" eui64");
    for (const Ip& p : pd.applied_prefixes) out.str(" prefix ").prefix(p, 64);
}

void dhcp6_pd_dns(const Iface* ifc, Vec<Ip>& out) {
    if (!ifc || !ifc->pd) return;
    const Iface* up = iface_named(ifc->pd->from, usr::cstr_len(ifc->pd->from));
    if (!up) return;
    auto push_v6 = [&](const Ip& s) {
        if (s.v4() || out.size() >= kMaxDns) return;
        for (const Ip& x : out) if (x == s) return;
        (void)out.push(s);
    };
    for (const Ip& s : up->static_dns) push_v6(s);
    if (up->dhcp6) for (const Ip& s : up->dhcp6->dns) push_v6(s);
    for (const Ip& s : up->dns) push_v6(s);
}

bool dhcp6_pd_preferred_s(const Iface* ifc, const Ip& prefix, uint32_t* out_pref_s) {
    if (!ifc || !ifc->pd) return false;
    const Iface* up = iface_named(ifc->pd->from, usr::cstr_len(ifc->pd->from));
    if (!up || !up->dhcp6) return false;
    for (const Dhcp6Prefix& p : up->dhcp6->prefixes) {
        Ip sub;
        if (carve_prefix64(p.prefix, p.len, ifc->pd->id, &sub) && sub == prefix) {
            *out_pref_s = remaining_s(p.at, p.pref_s);
            return true;
        }
    }
    return false;
}

} // namespace net
