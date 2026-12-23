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
    bool add(uint32_t base, uint32_t from, uint32_t to);
    bool overlaps(uint32_t from, uint32_t to) const;
    bool take(uint32_t* base); // advances `base` over a range that starts there
    void clear() { v_.reset(); }
    size_t size() const { return v_.size(); }
    const Span& operator[](size_t i) const { return v_[i]; }

private:
    Vec<Span> v_;
};

// --- Interfaces and neighbours (iface.cc) ---

enum class IfKind : uint8_t { kLoopback, kWired, kWifi };
enum class Origin : uint8_t { kKernel, kStatic, kDhcp, kRouter };

struct IfAddr {
    Ip ip;
    uint8_t prefix;
    Origin origin;
    bool expires;
    uint32_t until;
    uint32_t verified; // duplicate address detection ends
};

struct DhcpLease;
struct Capture;

struct Iface {
    char name[16]{};
    IfKind kind = IfKind::kWired;
    uint32_t unit = 0;
    NicDev* nic = nullptr;
    uint8_t mac[6]{};
    uint32_t mtu = 1500;  // of the hardware
    uint32_t mtu4 = 1500; // as configured by DHCP or a command
    uint32_t mtu6 = 1500; // as announced by routers
    bool up = true;       // wanted
    bool link = false;    // carrier or association
    bool use_dhcp = true;
    Vec<IfAddr> addrs;
    Vec<Ip> dns;
    Vec<Ip> static_dns;
    DhcpLease* dhcp = nullptr;
    Capture* captures = nullptr;
    uint8_t promisc_readers = 0;
    bool restore_filter = false; // retry an unacknowledged reset on the next link poll
    uint8_t rs_left = 0; // router solicitations to send
    uint32_t rs_at = 0;
    bool slaac = false;
    uint32_t link_at = 0; // next carrier check
    uint32_t created = 0;
    uint32_t active = 0;  // last frame received
    uint64_t rx_frames = 0, rx_bytes = 0, tx_frames = 0, tx_bytes = 0, dropped = 0;
    uint32_t rx6 = 0, tx6 = 0, ndp = 0;
    bool online() const { return up && link; }
    uint32_t metric() const { return kind == IfKind::kLoopback ? 0u : (kind == IfKind::kWifi ? 600u : 100u) + unit; }
    uint32_t ip_mtu(bool v4) const { return v4 ? mtu4 : mtu6; }
};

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
    alignas(8) uint8_t frame[];
};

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
bool arm_wait(abi::Sqe& recv, uint32_t timeout); // false: poll again at once
void note_wakeup(bool expired, uint32_t timeout); // after a wait without a message

// `pkt` is an IP packet with kEthHdr writable bytes before it and room for a minimum frame.
bool link_broadcast(const Iface* ifc, const Ip& ip); // all hosts, or all of a subnet of the link
bool link_output(Iface* ifc, const Ip& next, uint8_t* pkt, size_t len);
void neigh_learn(Iface* ifc, const Ip& ip, const uint8_t mac[6], bool solicited, bool create);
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
};
struct Hop {
    Iface* ifc = nullptr;
    Ip next, src;
};
constexpr uint32_t kForever = 0xFFFFFFFFu;

// Way to `dst`; `src` (or unspecified) and `ifc` (or null) restrict the choice.
bool route_find(const Ip& dst, const Ip& src, Iface* ifc, Hop* out);
bool route_gateway(bool v4, Ip* via, Iface** ifc);
bool route_add(const Ip& dst, uint8_t prefix, const Ip& via, Iface* ifc, uint32_t metric, Origin origin, uint32_t valid_s);
bool route_del(const Ip& dst, uint8_t prefix, const Iface* ifc, const Ip* via);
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
};

extern bool g_forward;

uint8_t* tx_l4(bool v4); // where the transport header of the next packet is built
bool ip_output(const Hop& hop, const Ip& dst, uint8_t proto, size_t len, uint8_t ttl = 64, bool dont_fragment = false);
void ip_input(Iface* ifc, const uint8_t* pkt, size_t len, bool group);
void ip_timers();
void ip_text(Text& out);
void ip_detach(const Iface* ifc);
void ip_undeliverable(const uint8_t* pkt, size_t len); // the next hop of a queued packet does not answer

enum class IcmpErr : uint8_t { kNoRoute, kNoHost, kNoPort, kTooBig, kExpired, kReassembly, kProhibited, kNoProto };
void icmp_error(const Rx& rx, IcmpErr err, uint32_t mtu = 0);
void icmp_echo(const Hop& hop, const Ip& dst, uint16_t id, uint16_t seq);

bool ndp_input(const Rx& rx, const uint8_t* m, size_t len);
void ndp_solicit(Iface* ifc, const Ip& target, const uint8_t* mac); // unicast with `mac`
void ndp_probe(Iface* ifc, const Ip& ip);
void ndp_solicit_router(Iface* ifc);
void ndp_report(Iface* ifc, const Ip& ip);
Ip ndp_eui64(const Ip& prefix, const uint8_t mac[6]);

// --- DHCP client (dhcp.cc) ---

void dhcp_start(Iface* ifc);
void dhcp_stop(Iface* ifc); // releases the address
void dhcp_free(Iface* ifc);
bool dhcp_bound(const Iface* ifc);
bool dhcp_waiting(const Iface* ifc);
void dhcp_input(Iface* ifc, const uint8_t* m, size_t len);
void dhcp_timers(Iface* ifc);
void dhcp_text(Iface* ifc, Text& out);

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
    uint32_t open = 0; // files, one bit per kind
    bool records = false; // /net/udp/datagram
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
void udp_pop(Udp* u);
void udp_input(const Rx& rx, const uint8_t* d, size_t len);
void udp_error(const Ip& local, uint16_t lport, const Ip& remote, uint16_t rport);
void udp_detach(const Iface* ifc);
// Sends one datagram to a link before it has an address.
void udp_raw(Iface* ifc, const Ip& src, uint16_t sport, const Ip& dst, uint16_t dport, const void* data, size_t len);

// --- TCP (tcp.cc) ---

struct Conn;
enum class TcpState : uint8_t {
    kClosed, kListen, kSynSent, kSynReceived, kEstablished, kFinWait1, kFinWait2, kCloseWait, kClosing, kLastAck, kTimeWait,
};

Conn* tcp_create();
void tcp_release(Conn* c); // the files are closed: sends what is queued, then goes away
int32_t tcp_connect(Conn* c, const Ip& ip, uint16_t port, uint16_t lport, Iface* ifc);
int32_t tcp_listen(Conn* c, const Ip& ip, uint16_t port);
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
bool tcp_congested(const Conn* c); // more is queued than a writer may leave behind
void tcp_input(const Rx& rx, const uint8_t* seg, size_t len);
void tcp_icmp(const Ip& local, uint16_t lport, const Ip& remote, uint16_t rport, uint32_t seq, IcmpErr err, uint32_t mtu);
void tcp_detach(const Iface* ifc);
void tcp_flush(); // acknowledgements of what poll_all() received
void tcp_timers();
void tcp_text(const Conn* c, Text& out);
void tcp_remote(const Conn* c, Ip* ip, uint16_t* port);
void tcp_local(const Conn* c, Ip* ip, uint16_t* port);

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

// --- Files (files.cc) ---

bool files_init();
void files_message(const abi::IpcMsg& msg);
void files_retry(); // answers waiting requests that can go on
void files_timers();

} // namespace net
