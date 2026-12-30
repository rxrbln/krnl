// Routing table and source address selection
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "net.h"

namespace net {
namespace {

Vec<Route> g_routes;

bool owns(const Iface* ifc, const Ip& ip) {
    for (const IfAddr& a : ifc->addrs) if (a.ip == ip) return true;
    return false;
}

// An address of `ifc` in the subnet of the next hop, else one of the same scope, else any of the family.
bool pick_source(const Iface* ifc, const Ip& dst, const Ip& next, Ip* out) {
    int best = -1;
    for (const IfAddr& a : ifc->addrs) {
        if (a.ip.v4() != dst.v4()) continue;
        const int score = (a.ip.link_local() == dst.link_local() ? 2 : 0) + (in_prefix(next, a.ip, a.prefix) ? 1 : 0);
        if (score > best) best = score, *out = a.ip;
    }
    return best >= 0;
}

bool set_source(const Iface* ifc, const Ip& dst, const Ip& src, Hop* h, bool tunnels) {
    if (!src.any()) h->src = src;
    else if (!pick_source(ifc, dst, h->next, &h->src)) { // an address of another interface reaches us, too
        if (ifc->parent) return false;
        for (const Iface* i : g_ifaces) if (!i->parent && !i->loopback() && (tunnels || !i->tunnel) && i->online() && pick_source(i, dst, h->next, &h->src)) return true;
        return false;
    }
    return true;
}

}

bool route_find(const Ip& dst, const Ip& src, Iface* ifc, Hop* out, bool tunnels) {
    Hop h;
    h.next = dst;
    if (iface_of(dst)) {
        h.ifc = g_ifaces[0];
        h.src = src.any() ? dst : src;
        *out = h;
        return true;
    }
    if (src.loopback()) return false;
    const Route* best = nullptr;
    bool best_own = false;
    for (const Route& r : g_routes) {
        if (r.ifc->loopback() || (r.ifc->tunnel && !tunnels) || !r.ifc->online() || (ifc && r.ifc != ifc) || !in_prefix(dst, r.dst, r.prefix)) continue;
        const bool own = !r.unreachable && !src.any() && owns(r.ifc, src);
        const bool better = !best || (r.prefix != best->prefix ? r.prefix > best->prefix
                                      : own != best_own ? own : r.metric < best->metric);
        if (better) best = &r, best_own = own;
    }
    if (best) {
        if (best->unreachable) return false;
        h.ifc = best->ifc;
        if (!best->via.any()) h.next = best->via;
    } else if (dst.multicast() || dst.broadcast()) { // stays on one link: that of the source or the preferred one
        for (Iface* i : g_ifaces) {
            if ((!i->ether() && i->kind != IfKind::kTun && i->kind != IfKind::kWwan) || !i->online() || (ifc && i != ifc)) continue;
            const bool own = !src.any() && owns(i, src);
            if (!h.ifc || (own != best_own ? own : i->metric() < h.ifc->metric())) h.ifc = i, best_own = own;
        }
    }
    if (dst.broadcast() || dst.multicast()) h.next = dst;
    if (!h.ifc || !set_source(h.ifc, dst, src, &h, tunnels)) return false;
    *out = h;
    return true;
}

bool route_gateway(bool v4, Ip* via, Iface** ifc) {
    const Route* best = nullptr;
    for (const Route& r : g_routes)
        if (!r.unreachable && r.prefix == (v4 ? kV4Bits : 0) && r.dst.v4() == v4 && (!r.via.any() || r.ifc->kind == IfKind::kWwan) && r.ifc->online() && (!best || r.metric < best->metric))
            best = &r;
    if (!best) return false;
    *via = best->via;
    *ifc = best->ifc;
    return true;
}

bool route_add(const Ip& dst, uint8_t prefix, const Ip& via, Iface* ifc, uint32_t metric, Origin origin, uint32_t valid_s, bool unreachable) {
    const bool expires = valid_s != kForever;
    if (valid_s > 0x7FFFFFFFu / 1000u) valid_s = 0x7FFFFFFFu / 1000u;
    const Route n{mask_ip(dst, prefix), prefix, via, ifc, metric, origin, expires, g_now + valid_s * 1000u, unreachable};
    if (expires) wake_at(n.until);
    for (Route& r : g_routes) {
        if (r.ifc != ifc || r.prefix != prefix || r.origin != origin || r.unreachable != unreachable || !(r.dst == n.dst) || !(r.via == via)) continue;
        r = n;
        return true;
    }
    if (origin == Origin::kRouter) {
        size_t ra_routes = 0;
        for (const Route& r : g_routes) if (r.ifc == ifc && r.origin == Origin::kRouter) ++ra_routes;
        if (ra_routes >= 16u) return false;
    }
    return g_routes.push(n);
}

bool route_del(const Ip& dst, uint8_t prefix, const Iface* ifc, const Ip* via, const Origin* origin) {
    bool found = false;
    for (size_t i = g_routes.size(); i-- > 0;) {
        const Route& r = g_routes[i];
        if (r.prefix != prefix || !(r.dst == mask_ip(dst, prefix)) || (ifc && r.ifc != ifc) || (via && !(r.via == *via)) || (origin && r.origin != *origin)) continue;
        g_routes[i] = g_routes.back();
        g_routes.pop();
        found = true;
    }
    return found;
}

void route_drop(const Iface* ifc, const Origin* origin) {
    for (size_t i = g_routes.size(); i-- > 0;) {
        if (g_routes[i].ifc != ifc || (origin && g_routes[i].origin != *origin)) continue;
        g_routes[i] = g_routes.back();
        g_routes.pop();
    }
}

void routes_timers() {
    for (size_t i = g_routes.size(); i-- > 0;) {
        if (!g_routes[i].expires) continue;
        if (!due(g_routes[i].until)) {
            wake_at(g_routes[i].until);
            continue;
        }
        g_routes[i] = g_routes.back();
        g_routes.pop();
    }
}

void routes_text(Text& out) {
    static constexpr const char* kOrigin[] = {"kernel", "static", "dhcp", "dhcp6", "router", "peer"};
    for (const Route& r : g_routes) {
        if (r.prefix == (r.dst.v4() ? kV4Bits : 0)) out.str(r.dst.v4() ? "default" : "default6");
        else out.prefix(r.dst, r.prefix);
        if (!r.via.any()) out.str(" via ").ip(r.via);
        out.str(" dev ").str(r.ifc->name).str(" metric ").num(r.metric).str(" origin ").str(kOrigin[static_cast<size_t>(r.origin)]);
        if (r.unreachable) out.str(" unreachable");
        if (r.expires) out.str(" expires ").num(due(r.until) ? 0 : (r.until - g_now) / 1000u);
        if (!r.ifc->online()) out.str(" linkdown");
        out.str("\n");
    }
}

} // namespace net
