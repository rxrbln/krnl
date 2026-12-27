// IPv6 neighbour discovery, address autoconfiguration and multicast listener reports
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "net.h"

namespace net {
namespace {

constexpr uint8_t kRouterSolicit = 133, kRouterAdvert = 134, kNeighSolicit = 135, kNeighAdvert = 136;
constexpr uint8_t kListenerQuery = 130, kListenerReport = 131;
constexpr uint8_t kOptSource = 1, kOptTarget = 2, kOptPrefix = 3, kOptMtu = 5, kOptDns = 25;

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
    if (len < 16 || !rx.src.link_local() || g_forward) return;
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
            if (bits > 128 || prefix.link_local() || prefix.multicast()) continue;
            if (o[3] & 0x80u) {
                const Ip none{};
                if (valid) (void)route_add(prefix, bits, none, ifc, ifc->metric(), Origin::kRouter, valid);
                else (void)route_del(prefix, bits, ifc, &none);
            }
            if (!(o[3] & 0x40u) || bits != 64) continue;
            const Ip addr = ndp_eui64(prefix, ifc->mac);
            if (!valid) iface_del_addr(ifc, addr);
            else if (iface_add_addr(ifc, addr, 128, Origin::kRouter, valid)) ifc->slaac = true;
        } else if (o[0] == kOptDns && ol >= 24 && rd_be32(o + 4)) {
            if (!dns_seen) // replaces the IPv6 servers known so far
                for (size_t i = ifc->dns.size(); i-- > 0;) if (!ifc->dns[i].v4()) ifc->dns[i] = ifc->dns.back(), ifc->dns.pop();
            dns_seen = true;
            for (size_t k = 8; k + 16 <= ol; k += 16) (void)ifc->dns.push(ip_from(o + k, false));
        }
    }
    ifc->rs_left = 0;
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

// Tells switches and routers that this link listens to the solicited-node group of `ip` (MLD, RFC 2710).
void ndp_report(Iface* ifc, const Ip& ip) {
    const Ip group = solicited_node(ip), src = link_local_of(ifc);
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

bool ndp_input(const Rx& rx, const uint8_t* m, size_t len) {
    Iface* ifc = rx.ifc;
    if (!ifc->ether()) return false;
    if (m[0] == kListenerQuery) {
        if (rx.ttl != 1 || !rx.src.link_local()) return false;
        for (const IfAddr& a : ifc->addrs) if (!a.ip.v4()) ndp_report(ifc, a.ip);
        return true;
    }
    if (rx.ttl != 255 || m[1]) return false; // not from this link
    ++ifc->ndp;
    if (m[0] == kRouterAdvert) {
        router_advert(rx, m, len);
        return true;
    }
    if (len < 24 || (m[0] != kNeighSolicit && m[0] != kNeighAdvert)) return false;
    const Ip target = ip_from(m + 8, false);
    if (target.multicast()) return false;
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
