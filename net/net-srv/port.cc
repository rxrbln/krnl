// Bridges and their Ethernet ports: stations of this computer with addresses of their own, as virtual machines have
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "abi/net_port.h"
#include "byte_ring.h"
#include "crypto/siphash.h"

namespace net {

struct Port {
    static constexpr size_t kBuffer = 512 * 1024; // some large TCP windows

    Iface* ifc = nullptr;
    Port* next = nullptr;
    uint32_t dropped = 0;
    ByteRing<kBuffer> ring;
};

namespace {

constexpr uint32_t kAgeMs = 300'000; // without a frame from it a station is forgotten, as IEEE 802.1D has it
constexpr size_t kFirstSlots = 64;
constexpr size_t kMaxStations = 4096;

uint64_t g_station_key[2]{};
bool g_station_keyed = false;

bool same(const uint8_t* a, const uint8_t* b) { return __builtin_memcmp(a, b, 6) == 0; }

// --- Stations: open addressing, with a table of at least twice their number ---

size_t slot_of(const Iface* sw, const uint8_t* mac) {
    if (!g_station_keyed) {
        if (!secure_random(g_station_key, sizeof(g_station_key))) {
            g_station_key[0] = (static_cast<uint64_t>(random32()) << 32) | random32();
            g_station_key[1] = (static_cast<uint64_t>(random32()) << 32) | random32();
        }
        g_station_keyed = true;
    }
    uint64_t w = 0;
    __builtin_memcpy(&w, mac, 6);
    return static_cast<size_t>(crypto::siphash<1, 3>(g_station_key, &w, 1)) & (sw->stations.size() - 1u);
}

Station* find(Iface* sw, const uint8_t* mac) {
    if (sw->stations.empty()) return nullptr;
    for (size_t i = slot_of(sw, mac);; i = (i + 1u) & (sw->stations.size() - 1u)) {
        Station& s = sw->stations[i];
        if (!s.used) return nullptr;
        if (same(s.mac, mac)) return &s;
    }
}

void put(Iface* sw, const Station& station) {
    size_t i = slot_of(sw, station.mac);
    while (sw->stations[i].used) i = (i + 1u) & (sw->stations.size() - 1u);
    sw->stations[i] = station;
    ++sw->station_count;
}

// A table of `slots` with the stations that `keep` wants
template <class Keep> bool rebuild(Iface* sw, size_t slots, Keep keep) {
    Vec<Station> old;
    if (!old.resize(sw->stations.size())) return false;
    for (size_t i = 0; i < old.size(); ++i) old[i] = sw->stations[i];
    if (!sw->stations.resize(slots)) return false;
    for (Station& s : sw->stations) s = Station{};
    sw->station_count = 0;
    for (const Station& s : old)
        if (s.used && keep(s)) put(sw, s);
    return true;
}

void learn(Iface* sw, const uint8_t* mac, Port* port, Iface* wire) {
    if (Station* const s = find(sw, mac)) {
        s->port = port, s->wire = wire, s->seen = g_now;
        return;
    }
    if (sw->stations.empty() && !rebuild(sw, kFirstSlots, [](const Station&) { return false; })) return;
    if ((sw->station_count + 1u) * 2u > sw->stations.size()) { // first without the old ones, then larger
        const auto fresh = [](const Station& s) { return g_now - s.seen < kAgeMs; };
        if (!rebuild(sw, sw->stations.size(), fresh)) return;
        if ((sw->station_count + 1u) * 2u > sw->stations.size()) {
            if (sw->stations.size() < kMaxStations * 2u) {
                if (!rebuild(sw, sw->stations.size() * 2u, fresh)) return;
            } else {
                // Table at cap: drop oldest entries to prevent MAC-flood OOM.
                uint32_t oldest_age = 0;
                for (const Station& e : sw->stations)
                    if (e.used && g_now - e.seen > oldest_age) oldest_age = g_now - e.seen;
                const uint32_t cutoff = oldest_age > 1000u ? oldest_age / 2u : 1u;
                if (!rebuild(sw, sw->stations.size(), [&](const Station& e) { return g_now - e.seen < cutoff; })) return;
                if ((sw->station_count + 1u) * 2u > sw->stations.size()) return;
            }
        }
    }
    Station s;
    __builtin_memcpy(s.mac, mac, 6);
    s.used = true, s.port = port, s.wire = wire, s.seen = g_now;
    put(sw, s);
}

void forget(Iface* sw, const Port* port, const Iface* wire) {
    if (!sw->stations.empty()) (void)rebuild(sw, sw->stations.size(), [&](const Station& s) { return port ? s.port != port : s.wire != wire; });
}

// --- Frames ---

void deliver(Port* p, const uint8_t* frame, size_t len) {
    const abi::NetPortFrame h{static_cast<uint32_t>(len)};
    if (p->ring.room() < sizeof(h) + len) {
        ++p->dropped;
        return;
    }
    p->ring.append(&h, sizeof(h));
    p->ring.append(frame, len);
}

// The hardware may change the frame, and wants a whole one.
void to_wire(Iface* wire, const uint8_t* frame, size_t len) {
    static Vec<uint8_t> copy;
    if (!wire->online() || !copy.resize(len < kMinFrame ? kMinFrame : len)) return;
    copy_bytes(copy.data(), frame, len);
    for (size_t i = len; i < copy.size(); ++i) copy[i] = 0;
    iface_output(wire, copy.data(), copy.size());
}

bool forward(Iface* sw, const uint8_t* frame, size_t len, Port* from_port, Iface* from_wire, bool from_host) {
    const bool group = frame[0] & 1u;
    if (!from_host && !(frame[6] & 1u) && !same(frame + 6, sw->mac)) learn(sw, frame + 6, from_port, from_wire);
    if (!group) {
        if (same(frame, sw->mac)) return !from_host;
        const Station* const s = find(sw, frame);
        if (s && g_now - s->seen < kAgeMs) {
            if (s->port && s->port != from_port) deliver(s->port, frame, len);
            if (s->wire && s->wire != from_wire) to_wire(s->wire, frame, len);
            return false;
        }
    }
    for (Port* p = sw->ports; p; p = p->next)
        if (p != from_port) deliver(p, frame, len);
    if (sw->nic && from_wire != sw) to_wire(sw, frame, len);
    for (Iface* wire : g_ifaces)
        if (wire->master == sw && wire != from_wire) to_wire(wire, frame, len);
    return group && !from_host;
}

int32_t listen_to_all(Iface* ifc, bool on) { return ifc->nic ? iface_promisc(ifc, on) : static_cast<int32_t>(abi::kErrOk); }

} // namespace

bool bridge_forward(Iface* sw, const uint8_t* frame, size_t len, Port* from_port, Iface* from_wire) {
    return forward(sw, frame, len, from_port, from_wire, false);
}

void bridge_output(Iface* sw, const uint8_t* frame, size_t len) {
    if (!sw->nic) { // else the interface counts what goes to its hardware
        ++sw->tx_frames;
        sw->tx_bytes += len;
        if (sw->captures) capture_packet(sw, frame, len, abi::CaptureDirection::kTx);
    }
    (void)forward(sw, frame, len, nullptr, nullptr, true);
}

// --- Bridges as interfaces ---

int32_t bridge_add(const char* name, size_t n) {
    uint32_t unit = 0;
    if (!starts_with(name, n, "br") || n > 7 || !parse_num(name + 2, n - 2, 65535, &unit) || (n > 3 && name[2] == '0')) return abi::kErrInval;
    if (iface_named(name, n)) return abi::kErrExists;
    Iface* ifc = make<Iface>();
    if (!ifc || !g_ifaces.push(ifc)) {
        destroy(ifc);
        return abi::kErrNoMem;
    }
    const uint32_t low = random32(), high = random32();
    __builtin_memcpy(ifc->mac, &low, 4);
    __builtin_memcpy(ifc->mac + 4, &high, 2);
    ifc->mac[0] = static_cast<uint8_t>((ifc->mac[0] & 0xFCu) | 2u); // of this computer's own choice, for one station
    __builtin_memcpy(ifc->name, name, n);
    ifc->kind = IfKind::kBridge;
    ifc->unit = unit;
    ifc->use_dhcp = false;
    ifc->created = g_now;
    ifc->link = true;
    link_changed(ifc);
    return abi::kErrOk;
}

int32_t bridge_join(Iface* wire, Iface* sw) {
    const bool wire_ok = wire->kind == IfKind::kWired || wire->kind == IfKind::kTap || wire->kind == IfKind::kVeth;
    if (!wire_ok || sw->kind != IfKind::kBridge || wire->ports) return abi::kErrInval;
    if (wire->vlans) return abi::kErrBusy;
    if (wire->master == sw) return abi::kErrOk;
    if (wire->master || wire->bond_master || wire->bond) return abi::kErrBusy;
    const int32_t rc = iface_promisc(wire, true);
    if (rc != abi::kErrOk) return rc;
    dhcp_stop(wire);
    dhcp6_stop(wire, true);
    wire->use_dhcp = false;
    wire->master = sw;
    return abi::kErrOk;
}

void bridge_leave(Iface* wire) {
    if (!wire->master) return;
    forget(wire->master, nullptr, wire);
    wire->master = nullptr;
    (void)iface_promisc(wire, false);
}

void bridge_free(Iface* ifc) {
    bridge_leave(ifc);
    for (Iface* wire : g_ifaces)
        if (wire->master == ifc) bridge_leave(wire);
}

void bridge_text(const Iface* ifc, Text& out) {
    if (ifc->master) out.str("  master ").str(ifc->master->name).str("\n");
    if (!ifc->bridges()) return;
    size_t ports = 0, stations = 0;
    for (const Port* p = ifc->ports; p; p = p->next) ++ports;
    for (const Station& s : ifc->stations) stations += s.used && g_now - s.seen < kAgeMs;
    out.str("  bridge ports ").num(ports).str(" stations ").num(stations);
    if (ifc->kind == IfKind::kBridge) {
        out.str(" wires");
        for (const Iface* wire : g_ifaces)
            if (wire->master == ifc) out.str(" ").str(wire->name);
    }
    out.str("\n");
}

// --- Ports ---

int32_t port_open(Iface* ifc, Port** out) {
    if (ifc->vlans) return abi::kErrBusy;
    // An access point takes only the address that associated; a wire of a bridge has its ports there.
    if (!ifc->allows_ports()) return abi::kErrNotImpl;
    Port* p = make<Port>();
    if (!p) return abi::kErrNoMem;
    const int32_t rc = listen_to_all(ifc, true);
    if (rc != abi::kErrOk) {
        destroy(p);
        return rc;
    }
    p->ifc = ifc;
    p->next = ifc->ports;
    ifc->ports = p;
    *out = p;
    return abi::kErrOk;
}

void port_close(Port* p) {
    if (p->ifc) {
        Port** link = &p->ifc->ports;
        while (*link != p) link = &(*link)->next;
        *link = p->next;
        forget(p->ifc, p, nullptr);
        (void)listen_to_all(p->ifc, false);
    }
    destroy(p);
}

void port_detach(Iface* ifc) {
    while (Port* p = ifc->ports) {
        ifc->ports = p->next;
        p->next = nullptr;
        p->ifc = nullptr;
        (void)listen_to_all(ifc, false);
    }
    ifc->stations.clear(), ifc->station_count = 0;
}

uint32_t port_events(const Port* p) { return (p->ring.used() ? abi::kPollIn : 0u) | (p->ifc ? abi::kPollOut : abi::kPollHup); }

int32_t port_read(Port* p, uint8_t* dst, size_t n) {
    size_t done = 0;
    while (p->ring.used()) {
        abi::NetPortFrame h;
        p->ring.peek(0, &h, sizeof(h));
        const size_t all = sizeof(h) + h.bytes;
        if (n - done < all) return done ? static_cast<int32_t>(done) : static_cast<int32_t>(abi::kErrInval);
        p->ring.peek(0, dst + done, all);
        p->ring.consume(all);
        done += all;
    }
    return static_cast<int32_t>(done);
}

int32_t port_write(Port* p, const uint8_t* src, size_t n) {
    if (!p->ifc) return abi::kErrReset;
    static Vec<uint8_t> frame; // the writer may change its memory meanwhile
    for (size_t at = 0; at < n;) {
        abi::NetPortFrame h;
        if (n - at < sizeof(h)) return abi::kErrInval;
        copy_bytes(&h, src + at, sizeof(h));
        at += sizeof(h);
        if (h.bytes < kEthHdr || h.bytes > kEthHdr + p->ifc->mtu || h.bytes > n - at) return abi::kErrInval;
        if (!frame.resize(h.bytes < kMinFrame ? kMinFrame : h.bytes)) return abi::kErrNoMem;
        copy_bytes(frame.data(), src + at, h.bytes);
        for (size_t i = h.bytes; i < frame.size(); ++i) frame[i] = 0;
        if (p->ifc->online() && bridge_forward(p->ifc, frame.data(), frame.size(), p, nullptr)) iface_input(p->ifc, frame.data(), frame.size());
        at += h.bytes;
    }
    return static_cast<int32_t>(n);
}

} // namespace net
