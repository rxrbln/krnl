// IPv6 neighbour discovery, address autoconfiguration and multicast listener reports
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "net.h"

namespace net {

struct RaAdvert {
    uint16_t lifetime_s = 1800;
    uint16_t interval_s = 200;
    bool managed = false;
    bool other = false;
    uint8_t initial_left = 3;
    uint32_t next_at = 0;
    Vec<Ip> dns;
};

namespace {

constexpr uint8_t kRouterSolicit = 133, kRouterAdvert = 134, kNeighSolicit = 135, kNeighAdvert = 136;
constexpr uint8_t kListenerQuery = 130, kListenerReport = 131;
constexpr uint8_t kOptSource = 1, kOptTarget = 2, kOptPrefix = 3, kOptMtu = 5, kOptDns = 25;
constexpr uint32_t kDefaultValidS = 86400, kDefaultPrefS = 14400;

Ip all_nodes(bool routers) {
    Ip a;
    a.b[0] = 0xFF, a.b[1] = 0x02;
    a.b[15] = routers ? 2 : 1;
    return a;
}

Ip solicited_node(const Ip& ip) {
    Ip a = all_nodes(false);
    a.b[11] = 1, a.b[12] = 0xFF;
    __builtin_memcpy(a.b + 13, ip.b + 13, 3);
    return a;
}

Ip link_local_of(const Iface* ifc) {
    for (const IfAddr& a : ifc->addrs) if (!a.ip.v4() && a.ip.link_local()) return a.ip;
    return Ip{};
}

// Sends the message of `len` bytes at tx_l4() with the hop limit that proves it came from the link.
void send(Iface* ifc, const Ip& src, const Ip& dst, size_t len) {
    uint8_t* m = tx_l4(false);
    m[2] = m[3] = 0;
    csum_store(m + 2, csum_end(csum_add(csum_pseudo(src, dst, kProtoIcmp6, len), m, len)));
    (void)ip_output(Hop{ifc, dst, src, true}, dst, kProtoIcmp6, len, 255);
}

size_t put_mac(uint8_t* m, uint8_t option, const Iface* ifc) {
    m[0] = option, m[1] = 1;
    __builtin_memcpy(m + 2, ifc->mac, 6);
    return 8;
}

void advertise(Iface* ifc, const Ip& target, const Ip& to, bool solicited) {
    uint8_t* m = tx_l4(false);
    m[0] = kNeighAdvert, m[1] = 0;
    wr_be32(m + 4, (solicited ? 1u << 30 : 0u) | 1u << 29 | (g_forward ? 1u << 31 : 0u));
    __builtin_memcpy(m + 8, target.b, 16);
    send(ifc, target, to, 24 + put_mac(m + 24, kOptTarget, ifc));
}

IfAddr* own(Iface* ifc, const Ip& ip) {
    for (IfAddr& a : ifc->addrs) if (a.ip == ip) return &a;
    return nullptr;
}

void router_advert(const Rx& rx, const uint8_t* m, size_t len) {
    Iface* ifc = rx.ifc;
    if (len < 16 || !rx.src.link_local() || !ndp_accepts_ra(ifc)) return;
    ifc->ra_managed = (m[5] & 0x80u) != 0;
    ifc->ra_other = (m[5] & 0x40u) != 0;
    const uint32_t lifetime = rd_be16(m + 6);
    if (lifetime) (void)route_add(Ip{}, 0, rx.src, ifc, ifc->metric(), Origin::kRouter, lifetime);
    else (void)route_del(Ip{}, 0, ifc, &rx.src);
    bool dns_seen = false;
    for (size_t at = 16; at + 8 <= len && m[at + 1];) {
        const uint8_t* o = m + at;
        const size_t ol = o[1] * 8u;
        if (at + ol > len) break;
        at += ol;
        if (o[0] == kOptSource) {
            neigh_learn(ifc, rx.src, o + 2, false, true, false);
        } else if (o[0] == kOptMtu) {
            const uint32_t mtu = rd_be32(o + 4);
            if (mtu >= 1280 && mtu <= ifc->mtu) ifc->mtu6 = mtu;
        } else if (o[0] == kOptPrefix && ol == 32) {
            const uint8_t bits = o[2];
            const uint32_t valid = rd_be32(o + 4);
            const Ip prefix = ip_from(o + 16, false);
            if (bits > 128 || prefix.v4() || prefix.any() || prefix.loopback() ||
                prefix.link_local() || prefix.multicast()) continue;
            if (o[3] & 0x80u) {
                const Ip none{};
                if (valid) (void)route_add(prefix, bits, none, ifc, ifc->metric(), Origin::kRouter, valid);
                else (void)route_del(prefix, bits, ifc, &none);
            }
            if (!(o[3] & 0x40u) || bits != 64) continue;
            const Ip addr = ndp_eui64(prefix, ifc->mac);
            if (!valid) {
                iface_del_addr(ifc, addr);
            } else {
                size_t ra_addrs = 0;
                bool exists = false;
                for (const auto& a : ifc->addrs) {
                    if (a.ip == addr) exists = true;
                    if (a.origin == Origin::kRouter) ++ra_addrs;
                }
                if ((exists || ra_addrs < 16u) && iface_add_addr(ifc, addr, 128, Origin::kRouter, valid)) ifc->slaac = true;
            }
        } else if (o[0] == kOptDns && ol >= 24 && rd_be32(o + 4)) {
            if (!dns_seen) // replaces RA-learned IPv6 servers without clobbering DHCPv6 DNS
                for (size_t i = ifc->dns.size(); i-- > 0;)
                    if (!ifc->dns[i].v4() && !dhcp6_has_dns(ifc, ifc->dns[i])) ifc->dns[i] = ifc->dns.back(), ifc->dns.pop();
            dns_seen = true;
            for (size_t k = 8; k + 16 <= ol && ifc->dns.size() < 8u; k += 16) {
                const Ip s = ip_from(o + k, false);
                bool dup = false;
                for (const Ip& x : ifc->dns) if (x == s) { dup = true; break; }
                if (!dup) (void)ifc->dns.push(s);
            }
        }
    }
    ifc->rs_left = 0;
    dhcp6_on_ra(ifc, ifc->ra_managed, ifc->ra_other);
}

void send_ra(Iface* ifc, const Ip& dst, bool stopping, const Ip* deprecate_pfx = nullptr, uint8_t deprecate_bits = 0) {
    if (!ifc->ra || !ifc->online() || !ifc->ether()) return;
    const Ip src = link_local_of(ifc);
    if (src.any()) return;
    const RaAdvert& ra = *ifc->ra;
    const size_t limit = ifc->mtu6 > 40 ? ifc->mtu6 - 40 : 1240;

    uint8_t* m = tx_l4(false);
    __builtin_memset(m, 0, 16);
    m[0] = kRouterAdvert;
    m[1] = 0;
    m[4] = 64; // Cur Hop Limit
    m[5] = static_cast<uint8_t>((ra.managed ? 0x80u : 0u) | (ra.other ? 0x40u : 0u));
    const uint16_t life = (stopping || !g_forward) ? 0u : ra.lifetime_s;
    wr_be16(m + 6, life);
    size_t n = 16;

    if (n + 8 <= limit) n += put_mac(m + n, kOptSource, ifc);

    if (n + 8 <= limit) {
        m[n] = kOptMtu;
        m[n + 1] = 1;
        m[n + 2] = m[n + 3] = 0;
        wr_be32(m + n + 4, ifc->mtu6);
        n += 8;
    }

    auto put_prefix = [&](const Ip& pfx, uint8_t bits, uint32_t valid_s, uint32_t pref_s) {
        if (n + 32 > limit) return;
        uint8_t* o = m + n;
        __builtin_memset(o, 0, 32);
        o[0] = kOptPrefix;
        o[1] = 4;
        o[2] = bits;
        o[3] = 0xC0u; // L (on-link) | A (autonomous SLAAC)
        wr_be32(o + 4, valid_s);
        wr_be32(o + 8, pref_s > valid_s ? valid_s : pref_s);
        __builtin_memcpy(o + 16, pfx.b, 16);
        n += 32;
    };

    if (deprecate_pfx) {
        put_prefix(mask_ip(*deprecate_pfx, deprecate_bits), deprecate_bits, 0, 0);
    }

    // Advertise all global /64 prefixes configured on this interface (static or delegated via DHCPv6-PD)
    Vec<Ip> seen;
    for (const IfAddr& a : ifc->addrs) {
        if (a.ip.v4() || a.prefix != 64 || a.ip.link_local() || a.ip.loopback() || a.ip.multicast() || a.ip.any()) continue;
        const Ip pfx = mask_ip(a.ip, 64);
        if (deprecate_pfx && pfx == mask_ip(*deprecate_pfx, deprecate_bits)) continue;
        bool dup = false;
        for (const Ip& s : seen) if (s == pfx) { dup = true; break; }
        if (dup) continue;
        (void)seen.push(pfx);
        uint32_t valid_s = kDefaultValidS;
        if (a.expires) valid_s = due(a.until) ? 0u : (a.until - g_now) / 1000u;
        uint32_t pref_s = valid_s < kDefaultPrefS ? valid_s : kDefaultPrefS;
        if (a.origin == Origin::kDhcp6) {
            uint32_t pd_pref = 0;
            if (dhcp6_pd_preferred_s(ifc, pfx, &pd_pref)) pref_s = pd_pref;
        }
        if (stopping) valid_s = pref_s = 0;
        put_prefix(pfx, 64, valid_s, pref_s);
    }

    // RDNSS (RFC 8106): explicit RA DNS > interface static v6 DNS > upstream PD v6 DNS > interface dynamic v6 DNS
    Vec<Ip> dns_list;
    auto push_v6 = [&](const Ip& s) {
        if (s.v4() || s.any() || dns_list.size() >= 4) return;
        for (const Ip& x : dns_list) if (x == s) return;
        (void)dns_list.push(s);
    };
    if (!ra.dns.empty()) {
        for (const Ip& s : ra.dns) push_v6(s);
    } else {
        for (const Ip& s : ifc->static_dns) push_v6(s);
        if (dns_list.empty()) dhcp6_pd_dns(ifc, dns_list);
        if (dns_list.empty()) for (const Ip& s : ifc->dns) push_v6(s);
    }
    if (!dns_list.empty()) {
        const size_t opt_len = 8u + dns_list.size() * 16u;
        if (n + opt_len <= limit) {
            uint8_t* o = m + n;
            o[0] = kOptDns;
            o[1] = static_cast<uint8_t>(opt_len / 8u);
            o[2] = o[3] = 0;
            const uint32_t rdnss_life = stopping ? 0u : (ra.lifetime_s > ra.interval_s * 2u ? ra.lifetime_s : static_cast<uint32_t>(ra.interval_s) * 2u);
            wr_be32(o + 4, rdnss_life);
            for (size_t k = 0; k < dns_list.size(); ++k) __builtin_memcpy(o + 8u + k * 16u, dns_list[k].b, 16);
            n += opt_len;
        }
    }

    send(ifc, src, dst, n);
}

const uint8_t* find_option(const uint8_t* m, size_t len, size_t at, uint8_t type) {
    for (; at + 8 <= len && m[at + 1]; at += m[at + 1] * 8u) if (m[at] == type) return m + at + 2;
    return nullptr;
}

}

Ip ndp_eui64(const Ip& prefix, const uint8_t mac[6]) {
    Ip a = prefix;
    const uint8_t id[8] = {static_cast<uint8_t>(mac[0] ^ 2u), mac[1], mac[2], 0xFF, 0xFE, mac[3], mac[4], mac[5]};
    __builtin_memcpy(a.b + 8, id, 8);
    return a;
}

void ndp_solicit(Iface* ifc, const Ip& target, const uint8_t* mac) {
    Hop hop;
    if (!route_find(target, Ip{}, ifc, &hop)) return;
    uint8_t* m = tx_l4(false);
    m[0] = kNeighSolicit, m[1] = 0;
    wr_be32(m + 4, 0);
    __builtin_memcpy(m + 8, target.b, 16);
    send(ifc, hop.src, mac ? target : solicited_node(target), 24 + put_mac(m + 24, kOptSource, ifc));
}

void ndp_probe(Iface* ifc, const Ip& ip) {
    uint8_t* m = tx_l4(false);
    m[0] = kNeighSolicit, m[1] = 0;
    wr_be32(m + 4, 0);
    __builtin_memcpy(m + 8, ip.b, 16);
    send(ifc, Ip{}, solicited_node(ip), 24);
}

void ndp_solicit_router(Iface* ifc) {
    const Ip src = link_local_of(ifc);
    uint8_t* m = tx_l4(false);
    m[0] = kRouterSolicit, m[1] = 0;
    wr_be32(m + 4, 0);
    send(ifc, src, all_nodes(true), 8 + (src.any() ? 0 : put_mac(m + 8, kOptSource, ifc)));
}

// Tells switches and routers that this link listens to `group` (MLD, RFC 2710).
void ndp_report_group(Iface* ifc, const Ip& group) {
    const Ip src = link_local_of(ifc);
    uint8_t* h = tx_l4(false); // hop-by-hop header with the router alert option
    static constexpr uint8_t kAlert[8] = {kProtoIcmp6, 0, 5, 2, 0, 0, 1, 0};
    __builtin_memcpy(h, kAlert, 8);
    uint8_t* m = h + 8;
    __builtin_memset(m, 0, 24);
    m[0] = kListenerReport;
    __builtin_memcpy(m + 8, group.b, 16);
    csum_store(m + 2, csum_end(csum_add(csum_pseudo(src, group, kProtoIcmp6, 24), m, 24)));
    (void)ip_output(Hop{ifc, group, src, true}, group, 0, 32, 1);
}

// Tells switches and routers that this link listens to the solicited-node group of `ip` (MLD, RFC 2710).
void ndp_report(Iface* ifc, const Ip& ip) {
    ndp_report_group(ifc, solicited_node(ip));
}

bool ndp_accepts_ra(const Iface* ifc) {
    if (!ifc) return false;
    if (ifc->accept_ra == AcceptRa::kOn) return true;
    if (ifc->accept_ra == AcceptRa::kOff) return false;
    return !g_forward || ifc->use_dhcp6;
}

bool ndp_ra_enabled(const Iface* ifc) { return ifc && ifc->ra != nullptr; }

void ndp_ra_start(Iface* ifc, uint16_t lifetime_s, uint16_t interval_s, bool managed, bool other, const Vec<Ip>& dns) {
    if (!ifc || !ifc->ether()) return;
    if (!ifc->ra && !(ifc->ra = make<RaAdvert>())) return;
    RaAdvert& ra = *ifc->ra;
    ra.lifetime_s = lifetime_s;
    ra.interval_s = interval_s < 4 ? 4 : interval_s;
    ra.managed = managed;
    ra.other = other;
    ra.dns.clear();
    for (const Ip& s : dns) if (!s.v4()) (void)ra.dns.push(s);
    ra.initial_left = 3;
    ra.next_at = g_now;
    if (ifc->online()) {
        ndp_report_group(ifc, all_nodes(true));
        wake_at(g_now);
    }
}

void ndp_ra_stop(Iface* ifc) {
    if (!ifc || !ifc->ra) return;
    if (ifc->online()) send_ra(ifc, all_nodes(false), true);
    destroy(ifc->ra);
    ifc->ra = nullptr;
}

void ndp_ra_free(Iface* ifc) {
    if (!ifc || !ifc->ra) return;
    destroy(ifc->ra);
    ifc->ra = nullptr;
}

void ndp_ra_notify(Iface* ifc) {
    if (!ifc || !ifc->ra) return;
    ifc->ra->initial_left = 3;
    ifc->ra->next_at = g_now;
    if (ifc->online()) {
        send_ra(ifc, all_nodes(false), false);
        if (ifc->ra->initial_left) --ifc->ra->initial_left;
        const uint32_t step_s = ifc->ra->interval_s < 16 ? ifc->ra->interval_s : 16u;
        ifc->ra->next_at = g_now + step_s * 1000u;
        wake_at(ifc->ra->next_at);
    }
}

void ndp_ra_deprecate(Iface* ifc, const Ip& prefix, uint8_t bits) {
    if (!ifc || !ifc->ra || !ifc->online()) return;
    send_ra(ifc, all_nodes(false), false, &prefix, bits);
}

void ndp_ra_timers(Iface* ifc) {
    if (!ifc || !ifc->ra || !ifc->online() || !ifc->ether()) return;
    RaAdvert& ra = *ifc->ra;
    if (!due(ra.next_at)) {
        wake_at(ra.next_at);
        return;
    }
    send_ra(ifc, all_nodes(false), false);
    uint32_t wait_s = ra.interval_s;
    if (ra.initial_left) {
        --ra.initial_left;
        if (wait_s > 16u) wait_s = 16u;
    }
    ra.next_at = g_now + wait_s * 1000u;
    wake_at(ra.next_at);
}

void ndp_ra_text(const Iface* ifc, Text& out) {
    if (!ifc || !ifc->ra) return;
    const RaAdvert& ra = *ifc->ra;
    out.str("ra on lifetime ").num(ra.lifetime_s).str(" interval ").num(ra.interval_s);
    if (ra.managed) out.str(" managed");
    if (ra.other) out.str(" other");
    if (!ra.dns.empty()) {
        out.str(" dns");
        for (const Ip& s : ra.dns) out.str(" ").ip(s);
    }
}

bool ndp_input(const Rx& rx, const uint8_t* m, size_t len) {
    Iface* ifc = rx.ifc;
    if (!ifc->ether()) return false;
    if (m[0] == kListenerQuery) {
        if (rx.ttl != 1 || !rx.src.link_local()) return false;
        for (const IfAddr& a : ifc->addrs) if (!a.ip.v4()) ndp_report(ifc, a.ip);
        if (ifc->ra) ndp_report_group(ifc, all_nodes(true));
        return true;
    }
    if (rx.ttl != 255 || m[1]) return false; // not from this link
    ++ifc->ndp;
    if (m[0] == kRouterAdvert) {
        router_advert(rx, m, len);
        return true;
    }
    if (m[0] == kRouterSolicit) {
        if (len < 8 || !ifc->ra) return true;
        if (!rx.src.any()) {
            if (const uint8_t* mac = find_option(m, len, 8, kOptSource))
                neigh_learn(ifc, rx.src, mac, false, true, false);
        }
        const Ip dst = (!rx.src.any() && rx.src.link_local()) ? rx.src : all_nodes(false);
        send_ra(ifc, dst, false);
        return true;
    }
    if (len < 24 || (m[0] != kNeighSolicit && m[0] != kNeighAdvert)) return false;
    const Ip target = ip_from(m + 8, false);
    if (target.multicast() || target.v4() || target.any() || target.loopback()) return false;
    const IfAddr* mine = own(ifc, target);
    if (m[0] == kNeighSolicit) {
        const uint8_t* mac = find_option(m, len, 24, kOptSource);
        if (!mine) return true;
        if (rx.src.any()) { // another host probes the address
            if (due(mine->verified)) advertise(ifc, target, all_nodes(false), false);
            else iface_del_addr(ifc, target);
            return true;
        }
        if (mac) neigh_learn(ifc, rx.src, mac, false, true, false);
        advertise(ifc, target, rx.src, true);
        return true;
    }
    if (mine) { // duplicate address
        if (!due(mine->verified)) iface_del_addr(ifc, target);
        return true;
    }
    const bool solicited = (m[4] & 0x40u) != 0;
    const bool override_mac = (m[4] & 0x20u) != 0;
    if (const uint8_t* mac = find_option(m, len, 24, kOptTarget)) neigh_learn(ifc, target, mac, solicited, false, override_mac);
    else if (const uint8_t* known = neigh_mac(ifc, target)) {
        uint8_t same[6];
        __builtin_memcpy(same, known, 6);
        neigh_learn(ifc, target, same, solicited, false, override_mac);
    }
    return true;
}

} // namespace net
