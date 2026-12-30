// DHCP client (RFC 2131), one state machine per interface
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "net.h"

namespace net {

enum class DhcpState : uint8_t { kOff, kSelecting, kRequesting, kRebooting, kBound, kRenewing, kRebinding };

struct DhcpRoute {
    Ip dst;
    uint8_t prefix;
    Ip via;
};

struct DhcpLease {
    DhcpState state = DhcpState::kOff;
    uint32_t xid = 0;
    uint32_t tries = 0;
    uint32_t at = 0; // next transmission or state change
    uint32_t started = 0;
    uint32_t requested = 0; // when the current lease was asked for
    uint32_t sent = 0;
    Ip ip = ip4(0), server = ip4(0);
    uint8_t prefix = 0;
    uint32_t lease_s = 0, renew_s = 0, rebind_s = 0;
    bool bound_before = false;
};

namespace {

constexpr uint8_t kDiscover = 1, kOffer = 2, kRequest = 3, kAck = 5, kNak = 6, kRelease = 7;
constexpr uint8_t kOptMask = 1, kOptRouter = 3, kOptDns = 6, kOptMtu = 26, kOptRequested = 50, kOptLease = 51,
                  kOptOverload = 52, kOptType = 53, kOptServer = 54, kOptParams = 55, kOptRenew = 58, kOptRebind = 59, kOptClient = 61,
                  kOptRoutes = 121, kOptEnd = 255;
constexpr size_t kFixed = 236, kOptions = kFixed + 4, kMinMessage = 300;
constexpr uint32_t kMagic = 0x63825363;

struct Reply {
    uint8_t type = 0;
    Ip server = ip4(0);
    uint8_t prefix = 0;
    uint32_t lease_s = 0, renew_s = 0, rebind_s = 0, mtu = 0;
    Vec<Ip> dns;
    Vec<DhcpRoute> routers, routes;
};

void send(Iface* ifc, uint8_t type) {
    DhcpLease& d = *ifc->dhcp;
    d.sent = g_now;
    uint8_t m[kMinMessage + 64]{};
    m[0] = 1, m[1] = 1, m[2] = 6;
    wr_be32(m + 4, d.xid);
    const uint32_t secs = (g_now - d.started) / 1000u;
    wr_be16(m + 8, static_cast<uint16_t>(secs > 0xFFFFu ? 0xFFFFu : secs));
    __builtin_memcpy(m + 28, ifc->mac, 6);
    wr_be32(m + kFixed, kMagic);
    size_t n = kOptions;
    auto put = [&](uint8_t opt, const void* v, size_t len) {
        m[n++] = opt;
        m[n++] = static_cast<uint8_t>(len);
        __builtin_memcpy(m + n, v, len);
        n += len;
    };
    put(kOptType, &type, 1);
    uint8_t client[7] = {1};
    __builtin_memcpy(client + 1, ifc->mac, 6);
    put(kOptClient, client, 7);
    const bool renew = d.state == DhcpState::kRenewing || d.state == DhcpState::kRebinding;
    if (renew || type == kRelease) __builtin_memcpy(m + 12, d.ip.b + 12, 4);
    else if (d.state == DhcpState::kRequesting || d.state == DhcpState::kRebooting) put(kOptRequested, d.ip.b + 12, 4);
    if (d.state == DhcpState::kRequesting || type == kRelease) put(kOptServer, d.server.b + 12, 4);
    static constexpr uint8_t kWanted[] = {kOptMask, kOptRoutes, kOptRouter, kOptDns, kOptMtu, kOptLease, kOptRenew, kOptRebind};
    if (type != kRelease) put(kOptParams, kWanted, sizeof(kWanted));
    m[n++] = kOptEnd;
    if (n < kMinMessage) n = kMinMessage;
    const bool direct = d.state == DhcpState::kRenewing || type == kRelease;
    udp_raw(ifc, renew || type == kRelease ? d.ip : ip4(0), 68, direct ? d.server : ip4(0xFFFFFFFFu), 67, m, n);
}

void enter(Iface* ifc, DhcpState s) {
    DhcpLease& d = *ifc->dhcp;
    if (s != DhcpState::kRequesting) d.xid = random32(); // the request answers the offer
    d.state = s;
    d.tries = 0;
    d.at = g_now;
    wake_at(g_now);
}

void drop_lease(Iface* ifc) {
    iface_drop(ifc, Origin::kDhcp);
    for (size_t i = ifc->dns.size(); i-- > 0;) if (ifc->dns[i].v4()) ifc->dns[i] = ifc->dns.back(), ifc->dns.pop();
    ifc->mtu4 = ifc->mtu;
}

void parse_options(const uint8_t* o, size_t n, Reply& r, uint8_t* overload) {
    for (size_t i = 0; i < n && o[i] != kOptEnd;) {
        if (!o[i]) {
            ++i;
            continue;
        }
        if (i + 2 > n || i + 2u + o[i + 1] > n) return;
        const uint8_t opt = o[i], len = o[i + 1];
        const uint8_t* v = o + i + 2;
        i += 2u + len;
        if (opt == kOptType && len == 1) r.type = v[0];
        else if (opt == kOptOverload && len == 1) *overload = v[0];
        else if (opt == kOptServer && len == 4) r.server = ip_from(v, true);
        else if (opt == kOptLease && len == 4) r.lease_s = rd_be32(v);
        else if (opt == kOptRenew && len == 4) r.renew_s = rd_be32(v);
        else if (opt == kOptRebind && len == 4) r.rebind_s = rd_be32(v);
        else if (opt == kOptMtu && len == 2) r.mtu = rd_be16(v);
        else if (opt == kOptMask && len == 4) {
            const uint32_t mask = rd_be32(v);
            uint8_t bits = 0;
            while (bits < 32 && (mask & (0x80000000u >> bits))) ++bits;
            r.prefix = static_cast<uint8_t>(kV4Bits + bits);
        } else if (opt == kOptRouter) {
            for (size_t k = 0; k + 4 <= len; k += 4) (void)r.routers.push({ip4(0), kV4Bits, ip_from(v + k, true)});
        } else if (opt == kOptDns) {
            for (size_t k = 0; k + 4 <= len; k += 4) (void)r.dns.push(ip_from(v + k, true));
        } else if (opt == kOptRoutes) { // classless routes (RFC 3442): significant octets only
            for (size_t k = 0; k < len;) {
                const uint8_t bits = v[k++];
                const size_t octets = (bits + 7u) / 8u;
                if (bits > 32 || k + octets + 4 > len) break;
                Ip dst = ip4(0);
                __builtin_memcpy(dst.b + 12, v + k, octets);
                (void)r.routes.push({dst, static_cast<uint8_t>(kV4Bits + bits), ip_from(v + k + octets, true)});
                k += octets + 4;
            }
        }
    }
}

void bind_lease(Iface* ifc, const Reply& r) {
    DhcpLease& d = *ifc->dhcp;
    const IfAddr* old = iface_addr4(ifc);
    if (old && old->origin == Origin::kDhcp && !(old->ip == d.ip)) drop_lease(ifc);
    d.state = DhcpState::kBound;
    d.tries = 0;
    d.bound_before = true;
    d.requested = d.sent;
    constexpr uint32_t kLongest = 0x7FFFFFFFu / 1000u; // the clock covers 49 days
    const uint32_t raw_lease = r.lease_s ? r.lease_s : 3600u;
    d.lease_s = raw_lease == kForever ? kForever : raw_lease < 60u ? 60u : raw_lease < kLongest ? raw_lease : kLongest;
    d.renew_s = r.renew_s && r.renew_s < d.lease_s ? r.renew_s : d.lease_s / 2u;
    d.rebind_s = r.rebind_s > d.renew_s && r.rebind_s < d.lease_s ? r.rebind_s : d.lease_s - d.lease_s / 8u;
    if (!r.server.any()) d.server = r.server;
    const uint32_t host = d.ip.host4();
    d.prefix = r.prefix ? r.prefix : static_cast<uint8_t>(kV4Bits + (host >> 31 == 0 ? 8 : host >> 30 == 2 ? 16 : 24));
    ifc->mtu4 = r.mtu >= 576 && r.mtu <= ifc->mtu ? r.mtu : ifc->mtu;
    (void)iface_add_addr(ifc, d.ip, d.prefix, Origin::kDhcp, d.lease_s);
    const Vec<DhcpRoute>& routes = r.routes.empty() ? r.routers : r.routes;
    for (const DhcpRoute& t : routes) {
        // A router outside the subnet is reached on the link, as with /32 leases.
        if (!t.via.any() && !in_prefix(t.via, d.ip, d.prefix)) (void)route_add(t.via, 128, Ip{}, ifc, ifc->metric(), Origin::kDhcp, d.lease_s);
        (void)route_add(t.dst, t.prefix, t.via.any() ? Ip{} : t.via, ifc, ifc->metric(), Origin::kDhcp, d.lease_s);
    }
    for (size_t i = ifc->dns.size(); i-- > 0;) if (ifc->dns[i].v4()) ifc->dns[i] = ifc->dns.back(), ifc->dns.pop();
    for (const Ip& s : r.dns) (void)ifc->dns.push(s);
    dhcp_timers(ifc);
}

// Seconds since the lease was requested, and when the next step is due.
bool lease_age(const DhcpLease& d, uint32_t at_s) { return at_s != kForever && (g_now - d.requested) / 1000u >= at_s; }

void retry_in(DhcpLease& d, uint32_t ms) {
    d.at = g_now + ms - ms / 8u + random32() % (ms / 4u + 1u); // spread out clients that start together
    wake_at(d.at);
}

}

void dhcp_start(Iface* ifc) {
    if (!ifc->dhcp && !(ifc->dhcp = make<DhcpLease>())) return;
    ifc->use_dhcp = true;
    DhcpLease& d = *ifc->dhcp;
    d.started = g_now;
    // After a new link, ask whether the address is still right there.
    enter(ifc, d.bound_before ? DhcpState::kRebooting : DhcpState::kSelecting);
}

void dhcp_stop(Iface* ifc) {
    if (!ifc->dhcp) return;
    DhcpLease& d = *ifc->dhcp;
    const bool bound = dhcp_bound(ifc);
    d.state = DhcpState::kOff;
    if (bound && ifc->online()) d.xid = random32(), send(ifc, kRelease);
    d.bound_before = false;
    drop_lease(ifc);
}

void dhcp_free(Iface* ifc) {
    destroy(ifc->dhcp);
    ifc->dhcp = nullptr;
}

bool dhcp_bound(const Iface* ifc) { return ifc->dhcp && ifc->dhcp->state >= DhcpState::kBound; }

bool dhcp_waiting(const Iface* ifc) {
    const DhcpLease* d = ifc->dhcp;
    return d && d->state != DhcpState::kOff && d->state < DhcpState::kBound && g_now - d->started < 8000u;
}

void dhcp_input(Iface* ifc, const uint8_t* m, size_t len) {
    if (!ifc->dhcp || len < kOptions || m[0] != 2 || rd_be32(m + kFixed) != kMagic) return;
    DhcpLease& d = *ifc->dhcp;
    if (d.state == DhcpState::kOff || d.state == DhcpState::kBound || rd_be32(m + 4) != d.xid || __builtin_memcmp(m + 28, ifc->mac, 6) != 0) return;
    Reply r;
    uint8_t overload = 0;
    parse_options(m + kOptions, len - kOptions, r, &overload);
    if (overload & 1u) parse_options(m + 108, 128, r, &overload);
    if (overload & 2u) parse_options(m + 44, 64, r, &overload);
    const Ip yours = ip_from(m + 16, true);
    const uint32_t yh = yours.host4();
    const bool valid_yours = !yours.any() && !yours.loopback() && !yours.multicast() && yh != 0xFFFFFFFFu && (yh >> 24) != 0u;
    if (r.type == kOffer && d.state == DhcpState::kSelecting && valid_yours && !r.server.any()) {
        d.ip = yours;
        d.server = r.server;
        enter(ifc, DhcpState::kRequesting);
        dhcp_timers(ifc);
    } else if (r.type == kAck && d.state != DhcpState::kSelecting && valid_yours &&
               (d.state != DhcpState::kRequesting || d.server.any() || r.server.any() || r.server == d.server)) {
        d.ip = yours;
        bind_lease(ifc, r);
    } else if (r.type == kNak && d.state != DhcpState::kSelecting) {
        drop_lease(ifc);
        d.bound_before = false;
        enter(ifc, DhcpState::kSelecting);
    }
}

void dhcp_timers(Iface* ifc) {
    if (!ifc->dhcp) return;
    DhcpLease& d = *ifc->dhcp;
    switch (d.state) {
    case DhcpState::kOff:
        return;
    case DhcpState::kBound:
        if (!lease_age(d, d.renew_s)) {
            if (d.renew_s != kForever) wake_at(g_now + 1000);
            return;
        }
        enter(ifc, DhcpState::kRenewing);
        break;
    case DhcpState::kRenewing:
        if (lease_age(d, d.rebind_s)) enter(ifc, DhcpState::kRebinding);
        break;
    default:
        break;
    }
    const bool extending = d.state == DhcpState::kRenewing || d.state == DhcpState::kRebinding;
    if (extending && lease_age(d, d.lease_s)) {
        drop_lease(ifc);
        d.bound_before = false;
        d.started = g_now;
        enter(ifc, DhcpState::kSelecting);
    }
    if (!due(d.at)) return wake_at(d.at);
    if ((d.state == DhcpState::kRequesting || d.state == DhcpState::kRebooting) && d.tries >= 4) {
        drop_lease(ifc); // no server confirms the address
        d.bound_before = false;
        enter(ifc, DhcpState::kSelecting);
    }
    send(ifc, d.state == DhcpState::kSelecting ? kDiscover : kRequest);
    const uint32_t step = d.tries < 5 ? d.tries : 5;
    ++d.tries;
    retry_in(d, extending ? 60000u : 1000u << step);
}

void dhcp_text(Iface* ifc, Text& out) {
    static constexpr const char* kNames[] = {"off", "selecting", "requesting", "rebooting", "bound", "renewing", "rebinding"};
    if (!ifc->dhcp) {
        out.str("off");
        return;
    }
    const DhcpLease& d = *ifc->dhcp;
    out.str(kNames[static_cast<size_t>(d.state)]);
    if (d.state < DhcpState::kBound) return;
    out.str(" server ").ip(d.server).str(" lease ");
    if (d.lease_s == kForever) out.str("unlimited");
    else out.num(d.lease_s).str(" age ").num((g_now - d.requested) / 1000u);
}

} // namespace net
