// Packet filter internals: what rules see of a packet, and the connection table
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "net.h"

namespace net {

constexpr uint8_t kNextHop = 0, kNextRouting = 43, kNextFrag = 44, kNextNone = 59, kNextDest = 60;

struct Seen {
    const Iface *in = nullptr, *out = nullptr; // both: forwarded
    Ip src, dst;
    uint8_t proto = 0;
    bool v4 = false;
    bool partial = false; // the first of several fragments
    const uint8_t* l4 = nullptr;
    size_t have = 0;  // bytes at l4
    size_t size = 0;  // of the segment, of which only the headers may be at l4
    size_t bytes = 0; // of the IP packet
    uint16_t sport = 0, dport = 0; // both the identifier of an echo
    bool icmp() const { return proto == (v4 ? kProtoIcmp : kProtoIcmp6); }
    bool icmp_error() const;
    bool read_ports(bool quoted = false); // false if the header is not complete
};

// The headers of an IP packet up to the transport protocol, or up to the data of a later fragment.
struct Headers {
    uint8_t proto = 0;
    size_t at = 0;       // of the transport header
    size_t part = 0;     // of what is fragmented
    bool fragment = false, more = false;
    uint32_t offset = 0, ident = 0;
    bool read(const uint8_t* pkt, size_t len);
};

// --- Connections (conntrack.cc) ---

enum ConnState : uint8_t { kNew = 1, kEstablished = 2, kRelated = 4, kInvalid = 8 };

struct Flow;
struct NatState;
struct Track {
    Flow* flow = nullptr;
    ConnState state = kInvalid;
    bool reply = false;   // against the direction of the first packet
    bool fresh = false;   // begins a connection in place of `flow`
    bool adopted = false; // our own TCP knows it, the table does not
    bool noted = false;   // a TCP segment that counts for the state of `flow`
};

void track_limit(uint64_t bytes);
void track_ensure_limit();
Track track_find(const Seen& p);
bool track_accept(const Seen& p, const Track& t); // false without memory for a new connection
Flow* track_find_flow(const Seen& p, bool* reply = nullptr);
Flow* track_get_or_create(const Seen& p, bool* reply = nullptr);
void track_touch_flow(Flow* f, const Seen& p, bool reply);
NatState* track_flow_nat(const Flow* f);
void track_set_flow_nat(Flow* f, NatState* ns);
bool track_reserve_nat(size_t bytes, const Flow* protect = nullptr);
void track_account_nat(size_t add, size_t sub);
void track_clear_nat();
void track_clear(bool all); // or only what is known about fragments
void track_timers();
void track_text(Text& out);    // one line for each connection
void track_summary(Text& out);

// Forwarded fragments share the fate of the first one. Those that come before it wait.
void fragment_first(const Seen& p, const Headers& h, bool pass);
bool fragment_later(const uint8_t* pkt, size_t len, const Seen& p, const Headers& h);

} // namespace net
