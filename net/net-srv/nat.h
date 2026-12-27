// NAT (SNAT, MASQUERADE, DNAT / port forwarding) and RFC 1624 incremental checksums
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "firewall.h"

namespace net {

extern bool g_nat;

// RFC 1624 Eq. 3 incremental checksum update on 16-bit big-endian checksum values.
inline uint16_t csum_update16(uint16_t old_csum, uint16_t old_val, uint16_t new_val) {
    uint32_t sum = static_cast<uint16_t>(~old_csum);
    sum += static_cast<uint16_t>(~old_val);
    sum += new_val;
    while (sum >> 16) sum = (sum & 0xFFFFu) + (sum >> 16);
    return static_cast<uint16_t>(~sum);
}

inline uint16_t csum_update_words(uint16_t old_csum, const uint8_t* old_bytes, const uint8_t* new_bytes, size_t n_bytes) {
    uint32_t sum = static_cast<uint16_t>(~old_csum);
    for (size_t i = 0; i < n_bytes; i += 2) {
        sum += static_cast<uint16_t>(~rd_be16(old_bytes + i));
        sum += rd_be16(new_bytes + i);
    }
    while (sum >> 16) sum = (sum & 0xFFFFu) + (sum >> 16);
    return static_cast<uint16_t>(~sum);
}

// Rewrites an IP packet's source or destination address (and optional L4 port/ID) with RFC 1624 checksum updates.
// If `l4_offload` is true, the caller will re-seed the L4 pseudo-header checksum for hardware TX offload.
bool nat_rewrite_packet(uint8_t* pkt, size_t have, size_t total, bool is_src,
                        const Ip& new_ip, bool set_port, uint16_t new_port, bool l4_offload = false);

// Pre-routing hook on ingress (before `for_us` and routing).
// If translated, copies and rewrites the packet into an internal buffer and writes its pointer to `*out_pkt`.
// Returns true if the packet was modified.
bool nat_prerouting(Iface* in, const uint8_t* pkt, size_t len, const uint8_t** out_pkt);

// Commits a pending DNAT translation for a packet accepted for local delivery (after `fw_in`).
void nat_commit_local(const Rx& rx);

// Clears any uncommitted pending DNAT state at the end of packet ingress.
void nat_clear_pending();

// Post-routing hook on egress (forwarded or locally originated).
// Returns false if the packet must be dropped (e.g., MASQUERADE on an interface without an IP of that family).
bool nat_postrouting(Iface* in, Iface* out, uint8_t* pkt, size_t have, size_t total, bool l4_offload = false);

// Lifecycle hooks called by `conntrack.cc`.
void nat_flow_erase(NatState* ns);
void nat_flow_text(const NatState* ns, Text& out);

// Control interface for `/net/nat`.
int32_t nat_write(const char* text, size_t n, Text& why);
void nat_text(Text& out);
void nat_flush();

} // namespace net
