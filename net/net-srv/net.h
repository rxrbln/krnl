// Network server internals: addresses, interfaces, routes and transports
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "abi/capture.h"
#include "abi/endian.h"
#include "common/mem.h"
#include "common/ring_client.h"
#include "common/vec.h"
#include "drivers/nic.h"
#include "bond_hash.h"

namespace net {

using abi::rd_be16;
using abi::rd_be32;
using abi::wr_be16;
using abi::wr_be32;
using usr::destroy;
using usr::make;
using usr::Vec;

extern abi::IoRing g_ring;
extern uint32_t g_now; // milliseconds, wraps around
extern uint32_t g_pid;

inline bool due(uint32_t t) { return static_cast<int32_t>(g_now - t) >= 0; }
void wake_at(uint32_t t); // the timers run again at `t` or earlier
uint32_t random32();
bool secure_random(void* p, size_t n); // for keys; false while the kernel has no good seed
// False: the kernel has no good seed yet, the key is a guess
inline bool init_siphash_key(uint64_t key[2]) {
    if (secure_random(key, sizeof(uint64_t) * 2u)) return true;
    key[0] = (static_cast<uint64_t>(random32()) << 32) | random32();
    key[1] = (static_cast<uint64_t>(random32()) << 32) | random32();
    return false;
}
bool utc_time(uint64_t* sec, uint32_t* nsec);
uint64_t ram_bytes();

// --- Addresses and text (addr.cc) ---

// IPv6 address; IPv4 addresses are IPv4-mapped (::ffff:a.b.c.d), with prefix lengths 96 to 128.
struct Ip {
    uint8_t b[16]{};
    bool operator==(const Ip&) const = default;
    bool v4() const;
    bool any() const; // 0.0.0.0 or ::
    bool loopback() const;
    bool broadcast() const;
    bool multicast() const;
    bool link_local() const;
    uint32_t host4() const { return rd_be32(b + 12); }
    const uint8_t* wire() const { return v4() ? b + 12 : b; }
    size_t wire_len() const { return v4() ? 4u : 16u; }
};
constexpr uint8_t kV4Bits = 96;

Ip ip4(uint32_t host);
Ip ip_from(const uint8_t* wire, bool v4);
bool in_prefix(const Ip& a, const Ip& net, uint8_t bits);
Ip mask_ip(const Ip& a, uint8_t bits);

struct Text {
    Vec<char> v;
    Text& str(const char* s);
    Text& bytes(const void* p, size_t n);
    Text& num(uint64_t n);
    Text& hex(uint32_t n, int digits);
    Text& ip(const Ip& a);
    Text& prefix(const Ip& a, uint8_t bits);
    Text& mac(const uint8_t m[6]);
};

// Words of a command; a word in double quotes may contain blanks.
struct Words {
    const char* p;
    const char* end;
    Words(const char* s, size_t n) : p(s), end(s + n) {}
    bool next(const char** w, size_t* n);
    bool next_is(const char* word); // consumes the next word if it is `word`
};

bool word_is(const char* s, size_t n, const char* word);
bool starts_with(const char* s, size_t n, const char* prefix);
bool parse_num(const char* s, size_t n, uint32_t max, uint32_t* out);
bool parse_ip(const char* s, size_t n, Ip* out);
bool parse_prefix(const char* s, size_t n, Ip* out, uint8_t* bits); // without "/n": the host itself

void copy_bytes(void* dst, const void* src, size_t n);
// Internet checksum in memory byte order; all parts but the last have an even length.
uint32_t csum_add(uint32_t sum, const void* p, size_t n);
uint16_t csum_end(uint32_t sum);
uint32_t csum_pseudo(const Ip& src, const Ip& dst, uint8_t proto, size_t len);
inline void csum_store(uint8_t* p, uint16_t c) { __builtin_memcpy(p, &c, 2); }

// Sorted, disjoint ranges of sequence numbers or offsets, all at or after a moving base.
struct Span {
    uint32_t from, to;
};
class Spans {
public:
    static constexpr size_t kMax = 128;
    bool add(uint32_t base, uint32_t from, uint32_t to);
    bool overlaps(uint32_t from, uint32_t to) const;
    bool take(uint32_t* base); // advances `base` over a range that starts there
    void clear() { v_.reset(); }
    size_t size() const { return v_.size(); }
    Vec<Span>& list() { return v_; }
    const Span& operator[](size_t i) const { return v_[i]; }

private:
    Vec<Span> v_;
};

// --- Interfaces and neighbours (iface.cc) ---

enum class IfKind : uint8_t { kLoopback, kWired, kWifi, kWwan, kWireguard, kBridge, kVlan, kTun, kTap, kVeth };
enum class Origin : uint8_t { kKernel, kStatic, kDhcp, kDhcp6, kRouter, kPeer };
enum class AcceptRa : uint8_t { kAuto, kOn, kOff };

struct IfAddr {
    Ip ip;
    uint8_t prefix;
    Origin origin;
    bool expires;
    uint32_t until;
    uint32_t verified; // duplicate address detection ends
};

struct DhcpLease;
struct Dhcp6Lease;
struct PdBind;
struct RaAdvert;
struct Capture;
struct Port;
struct Iface;

// Where a bridge has seen an Ethernet address last: on a port, or on the wire of an interface
struct Station {
    uint8_t mac[6]{};
    bool used = false;
    Port* port = nullptr;
    Iface* wire = nullptr;
    uint32_t seen = 0;
};
struct WgTunnel;
struct Vdev;

struct Iface;
// The 14 identity bytes of an LACP information TLV, in network order, then state.
struct LacpInfo {
    uint8_t id[14]{};
    uint8_t state = 0;
};

enum class LacpRx : uint8_t { kDisabled, kExpired, kDefaulted, kCurrent };

struct LacpPort {
    LacpInfo actor, partner;
    LacpRx rx = LacpRx::kDisabled;
    uint32_t expires = 0, periodic = 0, tx_after = 0, attach_at = 0;
    bool matched = false, attached = false, pending = false;
};

struct Bond : NicDev {
    bool lacp = false, passive = false, fast = true;
    BondHash hash = BondHash::kLayer23;
    uint32_t min_links = 1, distributing = 0;
    Vec<Iface*> ports;
    Iface* selected = nullptr;
    bool initialized = false;
};

struct Iface {
    char name[16]{};
    IfKind kind = IfKind::kWired;
    uint32_t unit = 0;
    NicDev* nic = nullptr;       // null for the loopback and tunnels
    WgTunnel* tunnel = nullptr;
    Vdev* vdev = nullptr;        // tun, tap, or veth state
    Bond* bond = nullptr; // virtual NIC, owned by this interface
    LacpPort lacp;
    uint64_t bond_tx_frames = 0, bond_tx_bytes = 0; // data since joining, excluding slow protocols
    bool was_up = false;
    uint32_t saved_mtu4 = 0, saved_mtu6 = 0;
    bool restore_mac = false;
    uint8_t mac[6]{};
    uint32_t mtu = 1500;  // of the hardware
    uint32_t mtu4 = 1500; // as configured by DHCP or a command
    uint32_t mtu6 = 1500; // as announced by routers
    bool up = true;       // wanted
    bool link = false;    // carrier or association
    bool use_dhcp = true;
    bool use_dhcp6 = false;
    AcceptRa accept_ra = AcceptRa::kAuto;
    bool ra_managed = false;
    bool ra_other = false;
    Vec<IfAddr> addrs;
    Vec<Ip> dns;
    Vec<Ip> static_dns;
    DhcpLease* dhcp = nullptr;
    Dhcp6Lease* dhcp6 = nullptr;
    PdBind* pd = nullptr;
    RaAdvert* ra = nullptr;
    Capture* captures = nullptr;
    Port* ports = nullptr;
    Iface* bond_master = nullptr; // member of this bond
    Iface* parent = nullptr; // VLAN lower interface
    Iface* vlans = nullptr;
    Iface* vlan_next = nullptr;
    uint16_t vid = 0;
    Iface* master = nullptr; // the bridge this interface is the wire of
    Vec<Station> stations;   // of a bridge: a hash table by the address
    size_t station_count = 0;
    uint32_t promisc_readers = 0;
    bool restore_filter = false; // retry an unacknowledged reset on the next link poll
    uint8_t rs_left = 0; // router solicitations to send
    uint32_t rs_at = 0;
    bool slaac = false;
    uint32_t link_at = 0; // next carrier check
    uint32_t wwan_ip_gen = 0; // last applied WwanIpConfig::generation
    uint32_t created = 0;
    uint32_t vlan_zone = 0; // distinct across parents and interface recreation
    uint32_t active = 0;  // last frame received
    uint64_t rx_frames = 0, rx_bytes = 0, tx_frames = 0, tx_bytes = 0, dropped = 0;
    uint32_t rx6 = 0, tx6 = 0, ndp = 0;
    bool allows_ports() const {
        return (kind == IfKind::kWired || kind == IfKind::kBridge) && !vlans && !master && !bond_master && !bond;
    }
    bool online() const { return up && link; }
    bool watched() const { return captures || ports || master; } // whole frames with checksums are needed
    bool ether() const { return (nic && !nic->raw_ip) || parent || kind == IfKind::kBridge || kind == IfKind::kTap || kind == IfKind::kVeth; } // has Ethernet frames and neighbors
    bool bridges() const { return ports || kind == IfKind::kBridge; }
    bool loopback() const { return kind == IfKind::kLoopback; }
    uint32_t metric() const { return loopback() ? 0u : (tunnel ? 50u : kind == IfKind::kWwan ? 700u : kind == IfKind::kWifi ? 600u : 100u) + unit; }
    uint32_t ip_mtu(bool v4) const { return v4 ? mtu4 : mtu6; }
};

int32_t iface_promisc(Iface* ifc, bool on); // counts its users
void iface_input(Iface* ifc, const uint8_t* frame, size_t len);
void iface_frame_input(Iface* ifc, const uint8_t* frame, size_t len);
void iface_output(Iface* ifc, uint8_t* frame, size_t len, BondFlow flow = {}); // to its hardware as it is, at least kMinFrame
void link_changed(Iface* ifc);
void wwan_sync(Iface* ifc);
int32_t vlan_command(Words& w);
void vlan_link(Iface* parent);
void vlan_detach(Iface* i);
void vlan_input(Iface* parent, const uint8_t* frame, size_t len);
uint8_t* vlan_tag(Iface* i, const uint8_t* frame, size_t len);

// --- Ethernet ports, one for each open file (port.cc) ---

int32_t port_open(Iface* ifc, Port** out);
void port_close(Port* p);
void port_detach(Iface* ifc);

// --- Bridges (port.cc): an interface of its own (br0) with ports and the wires of other interfaces, or a wired interface
// with ports. The frames of the host's stack, of each port and of each wire go where their address was seen, else to all.

// A frame that came in by a port or a wire; true if the stack of the bridge shall have it, too
bool bridge_forward(Iface* sw, const uint8_t* frame, size_t len, Port* from_port, Iface* from_wire);
void bridge_output(Iface* sw, const uint8_t* frame, size_t len); // of the stack
int32_t bridge_add(const char* name, size_t n);                  // "br0"
int32_t bridge_join(Iface* wire, Iface* sw);                     // a wired interface becomes a wire of the bridge
void bridge_leave(Iface* wire);
void bridge_free(Iface* ifc); // before an interface goes
void bridge_text(const Iface* ifc, Text& out);
uint32_t port_events(const Port* p);
int32_t port_read(Port* p, uint8_t* dst, size_t n);
int32_t port_write(Port* p, const uint8_t* src, size_t n);

int32_t bond_create(const char* name, size_t n, bool lacp);
void lacp_update(Iface* master);
void lacp_withdraw(Iface* port);
Iface* lacp_tx_port(const Bond* b, const uint8_t* frame, size_t len, BondFlow flow);
void bond_tx(const Bond* b, const uint8_t* frame, size_t len, BondFlow flow);
void lacp_input(Iface* port, const uint8_t* frame, size_t len);
void lacp_status(const Iface* master, Text& t);
bool lacp_collecting(const Iface* port);
void port_tx(Iface* port, const uint8_t* frame, size_t len);
int32_t bond_port(Iface* master, Iface* port, bool add);
void bond_select(Iface* master);
void bond_changed(Iface* master, bool carrier);

// --- Per-open capture streams (capture.cc) ---

int32_t capture_open(Iface* ifc, Capture** out);
void capture_close(Capture* c);
void capture_detach(Iface* ifc);
void capture_packet(Iface* ifc, const uint8_t* data, size_t len, abi::CaptureDirection direction);
uint32_t capture_events(const Capture* c);
int32_t capture_configure(Capture* c, const char* cmd, size_t n);
int32_t capture_read(Capture* c, uint8_t* dst, size_t n);

struct Packet { // a packet kept for later
    Packet* next;
    size_t len;
    BondFlow flow;
    alignas(8) uint8_t frame[];
};
Packet* keep_packet(const uint8_t* pkt, size_t len, BondFlow flow = {}); // a copy of an IP packet, at frame + kEthHdr

extern Vec<Iface*> g_ifaces; // [0] is the loopback interface
constexpr size_t kEthHdr = 14;
constexpr size_t kMinFrame = 60;

bool ifaces_init();
void scan_nics(const char* pci_slot = nullptr);
void check_hotplug(); // USB adapters that came or went
bool iface_remove(Iface* ifc);
Iface* iface_named(const char* s, size_t n); // by name or PCI address
Iface* iface_of(const Ip& ip);               // the interface with that address
const IfAddr* iface_addr4(const Iface* ifc);
bool iface_add_addr(Iface* ifc, const Ip& ip, uint8_t prefix, Origin origin, uint32_t valid_s); // ~0u = unlimited
void iface_del_addr(Iface* ifc, const Ip& ip);
void iface_drop(Iface* ifc, Origin origin); // addresses and routes of that origin
void iface_set_up(Iface* ifc, bool up);
bool iface_configuring(); // an interface with a link waits for its first address
void ifaces_timers();
bool poll_all(); // receives what has arrived; true if there may be more
void tx_kick_all(); // flushes batched TX doorbells on all NICs
bool arm_wait(abi::Sqe& recv, uint32_t timeout); // false: poll again at once
void note_wakeup(bool expired, uint32_t timeout); // after a wait without a message

// `pkt` is an IP packet with kEthHdr writable bytes before it and room for a minimum frame.
bool link_broadcast(const Iface* ifc, const Ip& ip); // all hosts, or all of a subnet of the link
bool link_output(Iface* ifc, const Ip& next, uint8_t* pkt, size_t len, BondFlow flow = {});
// Zero-copy scatter-gather TX; `pkt_hdr` has kEthHdr writable bytes before it and >= kMinFrame total buffer room.
bool link_output_iov(Iface* ifc, const Ip& next, uint8_t* pkt_hdr, size_t hdr_len,
                     const uint8_t* p1, size_t len1, const uint8_t* p2, size_t len2,
                     const TxOffload* offload);
void neigh_learn(Iface* ifc, const Ip& ip, const uint8_t mac[6], bool solicited, bool create, bool override_mac = true);
const uint8_t* neigh_mac(const Iface* ifc, const Ip& ip); // null while unresolved
void neigh_resolve(Iface* ifc, const Ip& ip);
Iface* iface_main(); // the one with the default route, else the first NIC; null without any
void neigh_text(Text& out);

// --- Routes (route.cc) ---

struct Route {
    Ip dst;
    uint8_t prefix;
    Ip via; // unspecified = on the link
    Iface* ifc;
    uint32_t metric;
    Origin origin;
    bool expires;
    uint32_t until;
    bool unreachable = false;
};
struct Hop {
    Iface* ifc = nullptr;
    Ip next, src;
    bool control = false; // DHCP, neighbour discovery and refusals of the packet filter, which it lets through
};
constexpr uint32_t kForever = 0xFFFFFFFFu;

// Way to `dst`; `src` (or unspecified) and `ifc` (or null) restrict the choice. The packets of tunnels do not use tunnels.
bool route_find(const Ip& dst, const Ip& src, Iface* ifc, Hop* out, bool tunnels = true);
bool route_gateway(bool v4, Ip* via, Iface** ifc);
bool route_add(const Ip& dst, uint8_t prefix, const Ip& via, Iface* ifc, uint32_t metric, Origin origin, uint32_t valid_s, bool unreachable = false);
bool route_del(const Ip& dst, uint8_t prefix, const Iface* ifc, const Ip* via, const Origin* origin = nullptr);
void route_drop(const Iface* ifc, const Origin* origin); // null = every origin
void routes_timers();
void routes_text(Text& out);

// --- Internet protocols (ip.cc, ndp.cc) ---

constexpr uint8_t kProtoIcmp = 1, kProtoTcp = 6, kProtoUdp = 17, kProtoIcmp6 = 58;

struct Rx {
    Iface* ifc;
    Ip src, dst;
    uint8_t proto, ttl;
    bool group;         // to a multicast or broadcast address
    const uint8_t* pkt; // whole IP packet, or its first fragment's headers
    size_t pkt_len;
    bool csum_ok = false; // hardware already verified L4 checksum
};

extern bool g_forward;

uint8_t* tx_l4(bool v4); // where the transport header of the next packet is built
bool ip_output(const Hop& hop, const Ip& dst, uint8_t proto, size_t len, uint8_t ttl = 64, bool dont_fragment = false);
// The same with the transport header anywhere, behind kEthHdr + 40 writable bytes.
bool ip_output_at(const Hop& hop, const Ip& dst, uint8_t proto, uint8_t* l4, size_t len, uint8_t ttl, bool dont_fragment);
bool ip_output_iov(const Hop& hop, const Ip& dst, uint8_t proto,
                   const uint8_t* l4_hdr, size_t l4_hdr_len,
                   const uint8_t* p1, size_t len1, const uint8_t* p2, size_t len2,
                   uint8_t ttl = 64, bool dont_fragment = false, const TxOffload* offload = nullptr);
void ip_input(Iface* ifc, const uint8_t* pkt, size_t len, bool group, bool csum_ok = false);
void ip_timers();
void ip_text(Text& out);
void ip_detach(const Iface* ifc);
void ip_undeliverable(const uint8_t* pkt, size_t len); // the next hop of a queued packet does not answer

enum class IcmpErr : uint8_t { kNoRoute, kNoHost, kNoPort, kTooBig, kExpired, kReassembly, kProhibited, kNoProto };
void icmp_error(const Rx& rx, IcmpErr err, uint32_t mtu = 0, bool control = false);
void icmp_echo(const Hop& hop, const Ip& dst, uint16_t id, uint16_t seq);

bool ndp_input(const Rx& rx, const uint8_t* m, size_t len);
void ndp_solicit(Iface* ifc, const Ip& target, const uint8_t* mac); // unicast with `mac`
void ndp_probe(Iface* ifc, const Ip& ip);
void ndp_solicit_router(Iface* ifc);
void ndp_report(Iface* ifc, const Ip& ip);
void ndp_report_group(Iface* ifc, const Ip& group);
Ip ndp_eui64(const Ip& prefix, const uint8_t mac[6]);
bool ndp_accepts_ra(const Iface* ifc);
void ndp_ra_start(Iface* ifc, uint16_t lifetime_s, uint16_t interval_s, bool managed, bool other, const Vec<Ip>& dns);
void ndp_ra_stop(Iface* ifc);
void ndp_ra_free(Iface* ifc);
void ndp_ra_timers(Iface* ifc);
void ndp_ra_notify(Iface* ifc);
void ndp_ra_deprecate(Iface* ifc, const Ip& prefix, uint8_t bits);
void ndp_ra_text(const Iface* ifc, Text& out);
bool ndp_ra_enabled(const Iface* ifc);

// --- DHCP client (dhcp.cc) ---

void dhcp_start(Iface* ifc);
void dhcp_stop(Iface* ifc); // releases the address
void dhcp_free(Iface* ifc);
bool dhcp_bound(const Iface* ifc);
bool dhcp_waiting(const Iface* ifc);
void dhcp_input(Iface* ifc, const uint8_t* m, size_t len);
void dhcp_timers(Iface* ifc);
void dhcp_text(Iface* ifc, Text& out);

// --- DHCPv6 client & prefix delegation (dhcp6.cc) ---

struct Dhcp6Opts {
    bool want_na = false;
    bool want_pd = false;
    bool rapid_commit = true;
    bool auto_mode = false;
    bool info_only = false;
    uint8_t pd_hint_len = 0;
    Ip pd_hint_prefix;
};

void dhcp6_configure(Iface* ifc, const Dhcp6Opts& opts);
void dhcp6_start(Iface* ifc);
void dhcp6_stop(Iface* ifc, bool disable = false);
void dhcp6_free(Iface* ifc);
void dhcp6_detach(const Iface* ifc);
void dhcp6_on_ra(Iface* ifc, bool managed, bool other);
bool dhcp6_bound(const Iface* ifc);
bool dhcp6_has_dns(const Iface* ifc, const Ip& ip);
void dhcp6_input(Iface* ifc, const Ip& src, const uint8_t* m, size_t len);
void dhcp6_timers(Iface* ifc);
void dhcp6_text(const Iface* ifc, Text& out);
void dhcp6_summary_text(Text& out);
int32_t dhcp6_pd_bind(Iface* ifc, const char* upstream, size_t upstream_len, bool has_id, uint32_t id, bool eui64);
void dhcp6_pd_unbind(Iface* ifc);
void dhcp6_pd_text(const Iface* ifc, Text& out);
void dhcp6_pd_dns(const Iface* ifc, Vec<Ip>& out);
bool dhcp6_pd_preferred_s(const Iface* ifc, const Ip& prefix, uint32_t* out_pref_s);

// --- UDP (udp.cc) ---

struct Dgram {
    Dgram* next;
    Ip src;
    uint16_t port;
    uint32_t len;
    uint8_t data[];
};

struct Udp {
    uint32_t id = 0;
    uint32_t owner_uid = 0;
    uint16_t open[10]{}; // per-leaf open refcounts
    bool any_open() const {
        for (uint16_t c : open) if (c) return true;
        return false;
    }
    bool records = false; // family-specific /net/udp/datagram or datagram6
    bool broadcast = false;
    bool nonblock = false;
    bool connected = false;
    bool refused = false; // the peer has no such port
    Ip local, remote;
    uint16_t lport = 0, rport = 0;
    Iface* ifc = nullptr;
    Dgram *head = nullptr, *tail = nullptr;
    size_t queued = 0;
    uint64_t tx = 0, rx = 0, lost = 0;
    void (*sink)(void* ctx, const Rx& rx, uint16_t port, const uint8_t* data, size_t len) = nullptr;
    void* ctx = nullptr;
};

Udp* udp_create(); // with an unused port
void udp_free(Udp* u);
int32_t udp_bind(Udp* u, const Ip& ip, uint16_t port);
int32_t udp_send(Udp* u, const Ip& dst, uint16_t port, const void* data, size_t len);
// Sends `data`, behind kUdpRoom writable bytes for the headers, from `src` or an address that suits; not through tunnels.
constexpr size_t kUdpRoom = kEthHdr + 40 + 8;
int32_t udp_send_in_place(Udp* u, const Ip& src, const Ip& dst, uint16_t port, Iface* ifc, uint8_t* data, size_t len);
void udp_pop(Udp* u);
void udp_input(const Rx& rx, const uint8_t* d, size_t len);
void udp_error(const Ip& local, uint16_t lport, const Ip& remote, uint16_t rport);
void udp_detach(const Iface* ifc);
bool udp_port_in_use(const Ip& ip, uint16_t port);
// Sends one datagram of the DHCP client, also before the link has an address.
void udp_raw(Iface* ifc, const Ip& src, uint16_t sport, const Ip& dst, uint16_t dport, const void* data, size_t len);

// --- TCP (tcp.cc) ---

struct Conn;
enum class TcpState : uint8_t {
    kClosed, kListen, kSynSent, kSynReceived, kEstablished, kFinWait1, kFinWait2, kCloseWait, kClosing, kLastAck, kTimeWait,
};

Conn* tcp_create();
void tcp_release(Conn* c); // the files are closed: sends what is queued, then goes away
int32_t tcp_connect(Conn* c, const Ip& ip, uint16_t port, uint16_t lport, Iface* ifc, const Ip& local);
int32_t tcp_listen(Conn* c, const Ip& ip, uint16_t port, bool single_family);
Conn* tcp_accept(Conn* c);
void tcp_shutdown(Conn* c);
void tcp_abort(Conn* c);
int32_t tcp_write(Conn* c, const void* data, size_t len, bool nonblock); // bytes taken
int32_t tcp_read(Conn* c, void* dst, size_t len);                        // 0 = nothing yet
bool tcp_connecting(const Conn* c);
bool tcp_listening(const Conn* c);
bool tcp_pending(const Conn* c); // a connection can be accepted
bool tcp_writable(const Conn* c); // a write would take data or fail at once
int32_t tcp_error(const Conn* c); // kErrOk while usable
bool tcp_readable(const Conn* c); // data, or the end of the stream
bool tcp_peer_fin(const Conn* c); // peer sent a clean FIN
bool tcp_clean_eof(const Conn* c); // clean EOF after peer FIN (no reset/timeout error)
bool tcp_congested(const Conn* c); // more is queued than a writer may leave behind
void tcp_input(const Rx& rx, const uint8_t* seg, size_t len);
void tcp_refuse(const Rx& rx, const uint8_t* seg, size_t len, bool control = false); // with a reset
bool tcp_known(const Ip& local, uint16_t lport, const Ip& remote, uint16_t rport);
bool tcp_has_listener(const Ip& ip, uint16_t port);
void tcp_icmp(const Ip& local, uint16_t lport, const Ip& remote, uint16_t rport, uint32_t seq, IcmpErr err, uint32_t mtu);
void tcp_detach(const Iface* ifc);
void tcp_flush(); // acknowledgements of what poll_all() received
void tcp_timers();
const char* tcp_state_name(const Conn* c);
void tcp_text(const Conn* c, Text& out);
void tcp_remote(const Conn* c, Ip* ip, uint16_t* port);
void tcp_local(const Conn* c, Ip* ip, uint16_t* port);

// --- WireGuard (wg.cc) ---

int32_t wg_add(const char* name, size_t n); // "wg0", ...
void wg_free(Iface* ifc);
void wg_detach(const Iface* ifc); // forgets endpoints that are on that link
int32_t wg_set_up(Iface* ifc, bool up);
int32_t wg_command(Iface* ifc, Words& w);
bool wg_output(Iface* ifc, const uint8_t* pkt, size_t len);
void wg_timers();
void wg_text(const Iface* ifc, Text& out);

// --- Queries of /net/{dns,ping,ping6,ntp,tftp} (query.cc) ---

enum class QueryKind : uint8_t { kPing, kPing6, kDns, kNtp, kTftp, kCount };

struct Query;
// Starts a query for a command written to the file; without one, the check done for a plain read.
Query* query_start(QueryKind kind, const char* cmd, size_t len);
void query_ref(Query* q);
void query_unref(Query* q);
bool query_done(const Query* q);
int32_t query_status(const Query* q); // for the writer: length of a file, or an error
const Vec<char>& query_result(const Query* q);
void query_echo(const Rx& rx, uint16_t id, uint16_t seq);
void queries_timers();

// --- Virtual interfaces: tun, tap, veth (vdev.cc) ---

int32_t tun_add(const char* name, size_t n);
int32_t tap_add(const char* name, size_t n);
int32_t veth_add(const char* name_a, size_t na, const char* name_b, size_t nb);
void vdev_detach(Iface* ifc);
void vdev_veth_link(Iface* ifc);
bool vdev_tun_tx(Iface* ifc, const uint8_t* pkt, size_t len);
void vdev_l2_tx(Iface* ifc, const uint8_t* frame, size_t len);
bool veth_poll();
bool veth_pending();
void vdev_text(const Iface* ifc, Text& out);

int32_t vdev_open(Iface* ifc, Vdev** out);
void vdev_close(Vdev* d);
uint32_t vdev_events(const Vdev* d);
int32_t vdev_read(Vdev* d, uint8_t* dst, size_t n);
int32_t vdev_write(Vdev* d, const uint8_t* src, size_t n);

// --- Packet filter and NAT (firewall.cc, conntrack.cc, nat.cc) ---

extern bool g_firewall; // there are rules; the functions for packets are called only then
extern bool g_nat;      // NAT rules or active NAT translations exist
bool fw_stateful();
bool fw_in(const Rx& rx, const uint8_t* d, size_t len); // the whole datagram; false = drop
bool fw_out(const Hop& hop, const Ip& dst, const uint8_t* pkt, size_t have, size_t len); // `have` of `len` bytes are at `pkt`
bool fw_forward(const Rx& rx, const Hop& hop);
Packet* fw_released(); // fragments that waited for the one just forwarded
int32_t fw_load(const char* text, size_t n, Text& why); // replaces all rules or none
void fw_text(Text& out);
void fw_connections(Text& out);
void fw_timers();
int32_t nat_write(const char* text, size_t n, Text& why);
void nat_text(Text& out);

// --- Files (files.cc) ---

bool files_init();
void files_message(abi::IpcMsg& msg);
void files_retry(); // answers waiting requests that can go on
void files_timers();

} // namespace net
