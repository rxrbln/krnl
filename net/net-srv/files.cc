// The /net file tree: requests are tried at once and again after every event until they can be answered
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "common/pci_client.h"
#include "common/ready_files.h"
#include "crypto/wipe.h"
#include "net.h"
#include "wifi/wifi.h"

namespace net {
namespace {

constexpr int32_t kPend = INT32_MIN; // not an answer: the request waits
constexpr uint32_t kReadMs = 1000, kConfigMs = 8000, kUnopenedMs = 60000;
constexpr size_t kMaxIds = 1u << 16;
constexpr uint32_t kMaxSocketsPerUid = 1024;

enum Class : uint32_t { kTcp = 1, kUdp = 2, kSession = 3 };
enum Leaf : uint32_t { kClone = 1, kCtl, kData, kListen, kRemote, kLocal, kRecords, kRecords6, kLeafCount };

constexpr uint32_t make_fid(Class c, uint32_t id, uint32_t leaf) { return (c << 24) | (id << 8) | leaf; }

// A conversation directory /net/tcp/<id>; without `c` the connection was closed by command.
struct TcpDir {
    uint32_t owner_uid = 0;
    uint16_t open[kLeafCount]{};
    bool any_open() const {
        for (uint16_t c : open) if (c) return true;
        return false;
    }
    bool in_use = false, nonblock = false;
    bool waiting = false; // a connect waits for an address of ours
    uint32_t accepted = 0;
    Conn* c = nullptr;
};

enum class File : uint8_t {
    kRoot, kTcpDir, kUdpDir, kConvDir, kIfDir, // directories
    kMac, kArp, kIp, kIp6, kDhcp, kDhcp6, kRoute, kCtl, kStats, kInterfaces, kFirewall, kConnections, kNat, kSockets,
    kPing, kPing6, kDns, kNtp, kTftp, // in the order of QueryKind
    kIfAddr, kIfCapture, kIfCtl, kIfStatus, kIfScan, kIfPeers, kIfPort, kIfDev,
};

struct Entry {
    const char* name;
    File file;
};
constexpr Entry kRootFiles[] = {
    {"arp", File::kArp}, {"connections", File::kConnections}, {"ctl", File::kCtl}, {"dhcp", File::kDhcp}, {"dhcp6", File::kDhcp6}, {"dns", File::kDns},
    {"firewall", File::kFirewall}, {"interfaces", File::kInterfaces},
    {"ip", File::kIp}, {"ip6", File::kIp6}, {"mac", File::kMac}, {"nat", File::kNat}, {"ntp", File::kNtp}, {"ping", File::kPing},
    {"ping6", File::kPing6}, {"route", File::kRoute}, {"sockets", File::kSockets}, {"stats", File::kStats}, {"tftp", File::kTftp},
};
constexpr Entry kIfFiles[] = {
    {"addr", File::kIfAddr}, {"capture", File::kIfCapture}, {"ctl", File::kIfCtl}, {"dev", File::kIfDev},
    {"status", File::kIfStatus}, {"scan", File::kIfScan}, {"peers", File::kIfPeers}, {"port", File::kIfPort},
};

struct Session { // an open file or directory outside the TCP and UDP conversations
    File file = File::kRoot;
    uint32_t owner_uid = 0;
    char name[16]{};  // of the interface
    bool tcp = false; // kConvDir
    bool filled = false;
    bool refused = false; // the text says why, until the next write
    Text text;
    Capture* capture = nullptr;
    Port* port = nullptr;
    Vdev* vdev = nullptr;
    Query* query = nullptr;
    bool own = false; // the query was started here
};

struct Request {
    abi::IpcMsg msg;
    uint32_t until;
    int32_t taken; // a write that was accepted and waits for its effect
    bool started;
};

Vec<TcpDir*> g_tcp;
Vec<Udp*> g_udp;
Vec<Session*> g_sessions;
Vec<uint32_t> g_tcp_free, g_udp_free, g_session_free;
Vec<Request> g_waiting;
usr::ReadyFiles g_polled;
Query* g_last[static_cast<size_t>(QueryKind::kCount)];
uint32_t g_last_uid[static_cast<size_t>(QueryKind::kCount)];

constexpr size_t kWindows = sizeof(void*) == 4 ? 2 : 64; // cache active client SHM windows
struct Window : usr::ClientShmWindow {
    constexpr Window() { if (window < usr::kSocketShm) window = usr::kSocketShm; } // a socket reads into all of its buffer
} g_windows[kWindows];
uint32_t g_window_used[kWindows];
uint32_t g_window_clock = 0;

void evict_window(uint32_t shm_id) {
    if (!shm_id) return;
    for (size_t i = 0; i < kWindows; ++i) {
        if (g_windows[i].id == shm_id) {
            g_windows[i].reset(g_ring);
            g_window_used[i] = 0;
        }
    }
}

uint8_t* payload(const abi::IpcMsg& m) {
    if (!m.shm_id) return nullptr;
    size_t at = 0;
    for (size_t i = 0; i < kWindows; ++i) {
        if (g_windows[i].id == m.shm_id) {
            at = i;
            break;
        }
        if (g_window_used[i] < g_window_used[at]) at = i;
    }
    g_window_used[at] = ++g_window_clock;
    char* p = g_windows[at].map(g_ring, m.shm_id, m.shm_offset, m.len);
    return p ? reinterpret_cast<uint8_t*>(p) + m.shm_offset : nullptr;
}

const char* source(const abi::IpcMsg& m, size_t* n) {
    *n = m.len;
    if (m.shm_id) return reinterpret_cast<const char*>(payload(m));
    if (*n > sizeof(m.data)) *n = sizeof(m.data);
    return m.data;
}

template <class T> int32_t take_slot(Vec<T*>& v, Vec<uint32_t>& free_list, T* x) {
    while (!free_list.empty()) {
        const uint32_t id = free_list.back();
        free_list.pop();
        if (id < v.size() && !v[id]) {
            v[id] = x;
            return static_cast<int32_t>(id);
        }
    }
    for (size_t i = 0; i < v.size(); ++i)
        if (!v[i]) {
            v[i] = x;
            return static_cast<int32_t>(i);
        }
    if (v.size() >= kMaxIds || !v.push(x)) return -1;
    return static_cast<int32_t>(v.size() - 1);
}

template <class T> void release_slot(Vec<T*>& v, Vec<uint32_t>& free_list, uint32_t id) {
    v[id] = nullptr;
    (void)free_list.push(id);
}

uint32_t count_uid_sockets(uint32_t uid) {
    uint32_t n = 0;
    for (const TcpDir* d : g_tcp) if (d && d->owner_uid == uid) ++n;
    for (const Udp* u : g_udp) if (u && u->owner_uid == uid) ++n;
    return n;
}

template <class T> T* slot(const Vec<T*>& v, uint32_t id) { return id < v.size() ? v[id] : nullptr; }

int32_t reply_text(const abi::IpcMsg& m, const char* text, size_t n, uint64_t off) {
    uint8_t* dst = payload(m);
    if (!dst) return abi::kErrInval;
    return static_cast<int32_t>(usr::read_slice(text, n, off, reinterpret_cast<char*>(dst), m.len));
}

// Reading or writing would have to wait.
int32_t again(const abi::IpcMsg& m) { return usr::msg_nonblock(m) ? abi::kErrWouldBlock : abi::kErrAgain; }

// Waits up to `ms` from the first try.
bool waits(Request& r, uint32_t ms) {
    if (!r.started) r.started = true, r.until = g_now + ms;
    if (due(r.until)) return false;
    wake_at(r.until);
    return true;
}

// "addr!port[!local port]", "[addr%interface]!port", "*!port" or "port".
bool parse_endpoint(const char* s, size_t n, Ip* ip, uint16_t* port, uint16_t* lport, Iface** ifc) {
    size_t e = 0;
    while (e < n && s[e] != '!') ++e;
    uint32_t v = 0;
    if (e == n) {
        if (!parse_num(s, n, 65535, &v)) return false;
        *port = static_cast<uint16_t>(v);
        return true;
    }
    size_t a = 0, b = e;
    if (b > 1 && s[0] == '[' && s[b - 1] == ']') ++a, --b;
    size_t z = a;
    while (z < b && s[z] != '%') ++z;
    if (z < b && !(*ifc = iface_named(s + z + 1, b - z - 1))) return false;
    if (!word_is(s, e, "*") && !parse_ip(s + a, z - a, ip)) return false;
    size_t p = ++e;
    while (e < n && s[e] != '!') ++e;
    if (!parse_num(s + p, e - p, 65535, &v)) return false;
    *port = static_cast<uint16_t>(v);
    if (e == n) return true;
    if (!parse_num(s + e + 1, n - e - 1, 65535, &v)) return false;
    *lport = static_cast<uint16_t>(v);
    return true;
}

// --- /net/tcp ---

void close_tcp(uint32_t id) {
    TcpDir* d = g_tcp[id];
    tcp_release(d->c);
    destroy(d);
    release_slot(g_tcp, g_tcp_free, id);
}

int32_t new_tcp(Conn* c, uint32_t owner_uid) {
    TcpDir* d = c ? make<TcpDir>() : nullptr;
    const int32_t id = d ? take_slot(g_tcp, g_tcp_free, d) : -1;
    if (id < 0) {
        destroy(d);
        tcp_release(c);
        return -1;
    }
    d->owner_uid = owner_uid;
    d->c = c;
    return id;
}

int32_t tcp_command(Request& r, TcpDir* d) {
    const abi::IpcMsg& m = r.msg;
    size_t n = 0;
    const char* s = source(m, &n);
    if (!s) return abi::kErrInval;
    if (r.taken) { // connecting
        if (!d->c) return abi::kErrReset;
        if (tcp_connecting(d->c)) return kPend;
        return tcp_error(d->c) < 0 ? tcp_error(d->c) : r.taken;
    }
    Words w(s, n);
    const char* p;
    size_t pn;
    Ip ip;
    uint16_t port = 0, lport = 0;
    Iface* ifc = nullptr;
    const int32_t done = static_cast<int32_t>(n);
    if (w.next_is("connect")) {
        if (!w.next(&p, &pn) || !parse_endpoint(p, pn, &ip, &port, &lport, &ifc) || !port) return abi::kErrInval;
        if (lport && lport < 1024u && !abi::client_root(m)) return abi::kErrPerm;
        if (!d->c && !(d->c = tcp_create())) return abi::kErrNoMem;
        Ip local;
        if (w.next_is("local") && (!w.next(&p, &pn) || !parse_ip(p, pn, &local))) return abi::kErrInval;
        const int32_t e = tcp_connect(d->c, ip, port, lport, ifc, local);
        d->waiting = e == abi::kErrNoEnt && !d->nonblock && !usr::msg_nonblock(m) &&
                     iface_configuring() && waits(r, kConfigMs);
        if (d->waiting) return kPend;
        if (e < 0) return e;
        r.taken = done;
        return d->nonblock || usr::msg_nonblock(m) ? done : kPend;
    }
    if (w.next_is("announce")) {
        if (!w.next(&p, &pn) || !parse_endpoint(p, pn, &ip, &port, &lport, &ifc)) return abi::kErrInval;
        if (port && port < 1024u && !abi::client_root(m)) return abi::kErrPerm;
        if (!d->c && !(d->c = tcp_create())) return abi::kErrNoMem;
        const int32_t e = tcp_listen(d->c, ip, port, w.next_is("single-family"));
        return e < 0 ? e : done;
    }
    if (w.next_is("nonblock")) {
        d->nonblock = true;
        return done;
    }
    if (w.next_is("block")) {
        d->nonblock = false;
        return done;
    }
    if (w.next_is("shutdown")) {
        if (d->c) tcp_shutdown(d->c);
        return done;
    }
    if (w.next_is("close")) {
        tcp_release(d->c);
        d->c = nullptr;
        d->in_use = true; // freed with the last open file
        return done;
    }
    return abi::kErrInval;
}

int32_t tcp_data_write(Request& r, TcpDir* d) {
    const bool nonblock = d->nonblock || usr::msg_nonblock(r.msg);
    if (!r.taken) {
        if (!r.msg.len) return d->c && tcp_writable(d->c) ? 1 : 0;
        if (!d->c) return d->waiting ? again(r.msg) : static_cast<int32_t>(abi::kErrReset);
        size_t n = 0;
        const char* s = source(r.msg, &n);
        if (!s) return abi::kErrInval;
        const int32_t e = tcp_write(d->c, s, n, nonblock);
        if (e <= 0) return e == abi::kErrAgain ? again(r.msg) : e;
        r.taken = e;
    }
    return d->c && !nonblock && tcp_congested(d->c) ? kPend : r.taken;
}

int32_t tcp_data_read(Request& r, TcpDir* d) {
    const abi::IpcMsg& m = r.msg;
    if (!d->c) return m.len ? abi::kErrReset : 1;
    const bool ready = !d->waiting && tcp_readable(d->c);
    if (!m.len) return ready ? 1 : 0;
    if (!ready) return !d->nonblock && !usr::msg_nonblock(m) && waits(r, kReadMs) ? kPend : again(m);
    uint8_t* dst = payload(m);
    if (!dst) return abi::kErrInval;
    const int32_t n = tcp_read(d->c, dst, m.len);
    if (n > 0) {
        if (static_cast<uint32_t>(n) < m.len) dst[n] = '\0';
        return n;
    }
    if (tcp_clean_eof(d->c)) return 0;
    return tcp_error(d->c) < 0 ? tcp_error(d->c) : static_cast<int32_t>(abi::kErrReset);
}

int32_t tcp_file(Request& r, uint32_t id, uint32_t leaf) {
    TcpDir* d = slot(g_tcp, id);
    if (!d) return abi::kErrBadFd;
    const abi::IpcMsg& m = r.msg;
    if (m.op == static_cast<uint32_t>(abi::OpCode::kClose)) {
        if (leaf < kLeafCount && d->open[leaf]) --d->open[leaf];
        if (!d->any_open() && d->in_use) close_tcp(id);
        return abi::kErrOk;
    }
    if (m.op == static_cast<uint32_t>(abi::OpCode::kWrite))
        return leaf == kCtl ? tcp_command(r, d) : leaf == kData ? tcp_data_write(r, d) : static_cast<int32_t>(abi::kErrPerm);
    if (m.op != static_cast<uint32_t>(abi::OpCode::kRead)) return abi::kErrNotImpl;
    Text t;
    Ip ip;
    uint16_t port = 0;
    switch (leaf) {
    case kData:
        return tcp_data_read(r, d);
    case kClone:
        t.num(id);
        break;
    case kListen: { // each read takes one connection
        if (!m.len) return d->c && tcp_pending(d->c) ? 1 : 0;
        const bool listening = d->c && tcp_listening(d->c);
        Conn* c = listening ? tcp_accept(d->c) : nullptr;
        if (listening && !c && usr::msg_nonblock(m)) return abi::kErrWouldBlock;
        if (listening && !c && !d->nonblock && waits(r, kReadMs)) return kPend;
        const int32_t a = c ? new_tcp(c, m.client_uid) : -1;
        if (a >= 0) {
            g_tcp[static_cast<uint32_t>(a)]->accepted = g_now;
            wake_at(g_now + kUnopenedMs);
            t.num(static_cast<uint32_t>(a));
        }
        return reply_text(m, t.v.data(), t.v.size(), 0);
    }
    case kCtl:
        if ((d->waiting || (d->c && tcp_connecting(d->c))) && !d->nonblock && !usr::msg_nonblock(m)) return kPend;
        if (d->c) tcp_text(d->c, t);
        else t.str("state=CLOSED");
        break;
    case kRemote:
    case kLocal:
        if (d->c) leaf == kRemote ? tcp_remote(d->c, &ip, &port) : tcp_local(d->c, &ip, &port);
        t.ip(ip).str("!").num(port).str("\n");
        break;
    default:
        return abi::kErrInval;
    }
    return reply_text(m, t.v.data(), t.v.size(), m.file_offset);
}

uint32_t tcp_events(uint32_t id, uint32_t leaf) {
    constexpr uint32_t kAll = abi::kPollIn | abi::kPollOut;
    const TcpDir* d = slot(g_tcp, id);
    if (!d) return abi::kPollHup;
    const bool connecting = d->waiting || (d->c && tcp_connecting(d->c));
    switch (leaf) {
    case kData:
        if (connecting) return 0;
        if (!d->c || tcp_error(d->c) < 0) return kAll | abi::kPollHup;
        return (tcp_readable(d->c) ? uint32_t{abi::kPollIn} : 0u) | (tcp_writable(d->c) ? uint32_t{abi::kPollOut} : 0u);
    case kListen:
        if (!d->c || !tcp_listening(d->c)) return abi::kPollHup;
        return tcp_pending(d->c) ? abi::kPollIn : 0u;
    case kClone: return kAll | abi::kPollHup; // not connected
    case kCtl: return connecting ? uint32_t{abi::kPollOut} : kAll;
    default: return kAll;
    }
}

// --- /net/udp ---

int32_t udp_command(const abi::IpcMsg& m, Udp* u) {
    size_t n = 0;
    const char* s = source(m, &n);
    if (!s) return abi::kErrInval;
    Words w(s, n);
    const char* p;
    size_t pn;
    Ip ip;
    uint16_t port = 0, lport = 0;
    Iface* ifc = nullptr;
    const int32_t done = static_cast<int32_t>(n);
    if (w.next_is("connect")) {
        if (!w.next(&p, &pn) || !parse_endpoint(p, pn, &ip, &port, &lport, &ifc) || !port || ip.any()) return abi::kErrInval;
        if (lport && lport < 1024u && !abi::client_root(m)) return abi::kErrPerm;
        if (lport)
            if (const int32_t e = udp_bind(u, u->local, lport); e < 0) return e;
        u->remote = ip;
        u->rport = port;
        u->ifc = ifc;
        u->connected = true;
        return done;
    }
    if (w.next_is("announce")) {
        if (!w.next(&p, &pn) || !parse_endpoint(p, pn, &ip, &port, &lport, &ifc)) return abi::kErrInval;
        if (port && port < 1024u && !abi::client_root(m)) return abi::kErrPerm;
        const int32_t e = udp_bind(u, ip, port);
        u->ifc = ifc;
        return e < 0 ? e : done;
    }
    if (w.next_is("nonblock")) u->nonblock = true;
    else if (w.next_is("broadcast")) u->broadcast = true;
    else if (w.next_is("close")) u->connected = false, u->rport = 0;
    else return abi::kErrInval;
    return done;
}

// datagram / datagram6 use 4 / 16 address bytes, then a big-endian port.
// Data records append a big-endian length and one payload.
int32_t write_record(const abi::IpcMsg& m, Udp* u) {
    size_t n = 0;
    auto* d = reinterpret_cast<const uint8_t*>(source(m, &n));
    if (!d) return abi::kErrInval;
    if (n == 1) {
        u->broadcast = d[0] != 0;
        return 1;
    }
    const bool v4 = u->local.v4();
    const size_t bytes = u->local.wire_len();
    if (n < bytes + 2) return abi::kErrInval;
    const Ip ip = ip_from(d, v4);
    if (ip.v4() != v4) return abi::kErrInval;
    const uint16_t port = rd_be16(d + bytes);
    if (n == bytes + 2) {
        if (port && port < 1024u && !abi::client_root(m)) return abi::kErrPerm;
        const int32_t e = udp_bind(u, ip, port);
        return e < 0 ? e : static_cast<int32_t>(n);
    }
    const size_t header = bytes + 4;
    if (n < header || n - header != rd_be16(d + bytes + 2)) return abi::kErrInval;
    const int32_t e = udp_send(u, ip, port, d + header, n - header);
    return e < 0 ? e : static_cast<int32_t>(n);
}

int32_t read_record(const abi::IpcMsg& m, Udp* u) {
    uint8_t* out = payload(m);
    if (!out) return abi::kErrInval;
    const uint32_t bytes = static_cast<uint32_t>(u->local.wire_len());
    if (m.len == bytes + 2) {
        copy_bytes(out, u->local.wire(), bytes);
        wr_be16(out + bytes, u->lport);
        return static_cast<int32_t>(m.len);
    }
    const Dgram* g = u->head;
    if (!g) return usr::msg_nonblock(m) ? int32_t{abi::kErrWouldBlock} : 0;
    if (m.len == 1) {
        out[0] = 1;
        return 1;
    }
    const uint32_t header = bytes + 4;
    if (m.len < header) return abi::kErrInval;
    const uint32_t n = g->len < m.len - header ? g->len : m.len - header;
    copy_bytes(out, g->src.wire(), bytes);
    wr_be16(out + bytes, g->port);
    wr_be16(out + bytes + 2, static_cast<uint16_t>(n));
    copy_bytes(out + header, g->data, n);
    udp_pop(u);
    return static_cast<int32_t>(header + n);
}

int32_t udp_file(Request& r, uint32_t id, uint32_t leaf) {
    Udp* u = slot(g_udp, id);
    if (!u) return abi::kErrBadFd;
    const abi::IpcMsg& m = r.msg;
    if (m.op == static_cast<uint32_t>(abi::OpCode::kClose)) {
        if (leaf < kLeafCount && u->open[leaf]) --u->open[leaf];
        if (!u->any_open()) udp_free(u), release_slot(g_udp, g_udp_free, id);
        return abi::kErrOk;
    }
    if (m.op == static_cast<uint32_t>(abi::OpCode::kWrite)) {
        if (leaf == kRecords || leaf == kRecords6) return write_record(m, u);
        if (leaf == kCtl) return udp_command(m, u);
        if (leaf != kData) return abi::kErrPerm;
        size_t n = 0;
        const char* s = source(m, &n);
        return s ? udp_send(u, u->remote, u->rport, s, n) : static_cast<int32_t>(abi::kErrInval);
    }
    if (m.op != static_cast<uint32_t>(abi::OpCode::kRead)) return abi::kErrNotImpl;
    Text t;
    switch (leaf) {
    case kRecords:
    case kRecords6:
        return read_record(m, u);
    case kData: {
        if (!m.len) return u->head || u->refused ? 1 : 0;
        if (u->refused) {
            u->refused = false;
            return abi::kErrReset;
        }
        const Dgram* g = u->head;
        if (!g) return !u->nonblock && !usr::msg_nonblock(m) && waits(r, kReadMs) ? kPend : again(m);
        uint8_t* dst = payload(m);
        if (!dst) return abi::kErrInval;
        const uint32_t n = g->len < m.len ? g->len : m.len;
        copy_bytes(dst, g->data, n);
        if (n < m.len) dst[n] = '\0';
        if (!u->connected) u->remote = g->src, u->rport = g->port; // a write answers it
        udp_pop(u);
        return static_cast<int32_t>(n);
    }
    case kClone:
        t.num(id);
        break;
    case kCtl:
        t.str(u->connected ? "state=ESTABLISHED" : "state=OPEN").str(" tx=").num(u->tx).str(" rx=").num(u->rx).str(" lost=").num(u->lost);
        break;
    case kRemote:
        t.ip(u->remote).str("!").num(u->rport).str("\n");
        break;
    case kLocal:
        t.ip(u->local).str("!").num(u->lport).str("\n");
        break;
    default:
        return abi::kErrInval;
    }
    return reply_text(m, t.v.data(), t.v.size(), m.file_offset);
}

// --- Texts ---

void status_text(Iface* i, Text& t) {
    static constexpr const char* kKinds[] = {"loopback", "wired", "wifi", "wwan", "wireguard", "bridge", "vlan", "tun", "tap", "veth"};
    static constexpr const char* kOrigins[] = {"kernel", "static", "dhcp", "dhcp6", "router", "peer"};
    t.str(i->name).str(" ").str(kKinds[static_cast<size_t>(i->kind)]);
    if (i->nic) {
        if (i->ether()) t.str(" mac ").mac(i->mac);
        t.str(" driver ").str(i->nic->name);
        if (i->nic->bus == NicBus::kPci) {
            char row[8];
            usr::pci_format_bdf(row, i->nic->unit);
            t.str(" pci ").bytes(row, 7);
        }
        if (i->nic->bus == NicBus::kUsb) t.str(" usb ").num(i->nic->unit);
    }
    if (i->kind == IfKind::kBridge || i->kind == IfKind::kTap || i->kind == IfKind::kVeth) t.str(" mac ").mac(i->mac);
    t.str(" mtu ").num(i->mtu4).str(i->up ? " up" : " down").str(i->link ? " link\n" : " no link\n");
    if (i->parent) t.str("  vlan ").num(i->vid).str(" parent ").str(i->parent->name).str(" mac ").mac(i->mac).str("\n");
    bridge_text(i, t);
    vdev_text(i, t);

    if (i->bond && i->bond->lacp) lacp_status(i, t);
    else if (i->bond) {
        t.str("  active ").str(i->bond->selected ? i->bond->selected->name : "none").str(" ports");
        for (Iface* port : i->bond->ports) t.str(" ").str(port->name);
        t.str("\n");
    }
    if (i->bond_master) t.str("  member of ").str(i->bond_master->name).str("\n");
    if (i->restore_mac) t.str("  mac reset pending\n");
    if (i->link && i->nic && i->nic->link_mode) {
        const LinkMode mode = i->nic->link_mode(i->nic);
        if (mode.mbps) t.str("  speed ").num(mode.mbps).str(mode.full_duplex ? " Mbps full\n" : " Mbps half\n");
    }
    if (i->promisc_readers) t.str("  promisc readers ").num(i->promisc_readers).str("\n");
    if (i->restore_filter) t.str("  promisc reset pending\n");
    for (const IfAddr& a : i->addrs) {
        t.str(a.ip.v4() ? "  inet " : "  inet6 ").prefix(a.ip, a.prefix).str(" ").str(kOrigins[static_cast<size_t>(a.origin)]);
        if (a.expires) t.str(" expires ").num(due(a.until) ? 0 : (a.until - g_now) / 1000u);
        t.str("\n");
    }
    if (i->ether()) {
        t.str("  dhcp ");
        dhcp_text(i, t);
        t.str("\n");
        if (i->use_dhcp6 && i->dhcp6) {
            t.str("  dhcp6 ");
            dhcp6_text(i, t);
            t.str("\n");
        }
        if (i->pd) {
            t.str("  ");
            dhcp6_pd_text(i, t);
            t.str("\n");
        }
        if (ndp_ra_enabled(i)) {
            t.str("  ");
            ndp_ra_text(i, t);
            t.str("\n");
        }
        if (i->accept_ra != AcceptRa::kAuto)
            t.str("  accept_ra ").str(i->accept_ra == AcceptRa::kOn ? "on\n" : "off\n");
    }
    if (!i->static_dns.empty() || !i->dns.empty()) {
        t.str("  dns");
        for (const Ip& s : i->static_dns) t.str(" ").ip(s);
        for (const Ip& s : i->dns) t.str(" ").ip(s);
        t.str("\n");
    }
    if (i->dropped) t.str("  dropped ").num(i->dropped).str("\n");
    t.str("  rx ").num(i->rx_frames).str(" frames ").num(i->rx_bytes).str(" bytes, tx ").num(i->tx_frames).str(" frames ");
    t.num(i->tx_bytes).str(" bytes");
    if (i->nic && !i->bond) t.str(", overflows ").num(i->nic->rx_overflows);
    t.str("\n");
    if (i->nic && !i->bond) {
        t.str("  irq ").num(i->nic->irq_id).str(" wakeups ").num(i->nic->irq_wakeups).str(" missed ").num(i->nic->irq_timeouts);
        t.str(i->nic->irq_wait_broken ? " polled\n" : "\n");
    }
}

void summary_text(Text& t) { // of the interface with the default route
    const Iface* i = iface_main();
    const IfAddr* a = i ? iface_addr4(i) : nullptr;
    if (!a) {
        t.str("ip=127.0.0.1/8");
        return;
    }
    t.str("ip=").prefix(a->ip, a->prefix);
    Ip gw;
    Iface* via = nullptr;
    if (route_gateway(true, &gw, &via) && !gw.any()) t.str(" gw=").ip(gw);
    if (!i->static_dns.empty() || !i->dns.empty()) t.str(" dns=").ip(i->static_dns.empty() ? i->dns[0] : i->static_dns[0]);
}

void ip6_text(const Iface* i, Text& t) {
    Ip ll, global;
    if (i)
        for (const IfAddr& a : i->addrs) if (!a.ip.v4()) (a.ip.link_local() ? ll : global) = a.ip;
    t.str("ll=").ip(ll).str(" global=").ip(global).str(" slaac=").num(i && i->slaac ? 1 : 0);
    t.str(" tx6=").num(i ? i->tx6 : 0).str(" rx6=").num(i ? i->rx6 : 0).str(" ndp=").num(i ? i->ndp : 0).str("\n");
}

void signed_num(Text& t, int32_t v) {
    if (v < 0) t.str("-").num(static_cast<uint32_t>(-v));
    else t.num(static_cast<uint32_t>(v));
}

void scan_text(Iface* i, Text& t) {
    const WifiOps* w = (i && i->nic) ? i->nic->wifi : nullptr;
    WifiBss b;
    for (uint32_t k = 0; w && w->bss && w->bss(i->nic, k, &b); ++k) {
        const uint8_t ch = b.channel ? b.channel : wifi::freq_to_channel(b.freq_mhz);
        t.str("bssid=").mac(b.bssid)
         .str(" freq=").num(b.freq_mhz)
         .str(" ch=").num(ch)
         .str(" rssi=");
        signed_num(t, b.signal_dbm);
        t.str(" sec=").str(wifi::wifi_sec_str(b.sec))
         .str(" cipher=").str(wifi::wifi_cipher_str(b.cipher))
         .str(" ssid=").bytes(b.ssid, b.ssid_len).str("\n");
    }
}

void wifi_status_text(Iface* i, Text& t) {
    if (!i || !i->nic || !i->nic->wifi) {
        t.str("state=none\n");
        return;
    }
    WifiStatus st{};
    if (i->nic->wifi->status) (void)i->nic->wifi->status(i->nic, &st);
    const uint8_t ch = st.channel ? st.channel : wifi::freq_to_channel(st.freq_mhz);
    t.str("iface=").str(i->name).str("\n")
     .str("driver=").str(i->nic->name ? i->nic->name : "wifi").str("\n")
     .str("mac=").mac(i->mac).str("\n")
     .str("state=").str(wifi::wifi_state_str(st.state)).str("\n")
     .str("error=").str(st.error ? st.error : "none").str("\n")
     .str("ssid=").bytes(st.ssid, st.ssid_len).str("\n")
     .str("bssid=").mac(st.bssid).str("\n")
     .str("freq=").num(st.freq_mhz).str("\n")
     .str("channel=").num(ch).str("\n")
     .str("band=").str(wifi::band_name(wifi::freq_to_band(st.freq_mhz))).str("\n")
     .str("rssi=");
    signed_num(t, st.rssi_dbm);
    t.str("\n")
     .str("security=").str(wifi::wifi_sec_str(st.sec)).str("\n")
     .str("cipher=").str(wifi::wifi_cipher_str(st.cipher)).str("\n")
     .str("tx_rate=").num(st.tx_rate_mbps).str("\n")
     .str("radio=").str(st.radio_on ? "on\n" : "off\n")
     .str("auto_reconnect=").str(st.auto_reconnect ? "on\n" : "off\n")
     .str("tx=").num(st.tx_frames).str("\n")
     .str("rx=").num(st.rx_frames).str("\n")
     .str("tx_mgmt=").num(st.tx_mgmt).str("\n")
     .str("rx_mgmt=").num(st.rx_mgmt).str("\n")
     .str("tx_crypto_err=").num(st.tx_crypto_err).str("\n")
     .str("rx_crypto_err=").num(st.rx_crypto_err).str("\n");
    if (st.rx_crypto_err) {
        t.str("rx_group_ok=").num(st.rx_group_ok).str("\n");
        t.str("rx_replay_group=").num(st.rx_group_pn).str(" replay_unicast=").num(st.rx_unicast_pn)
         .str(" invalid_group=").num(st.rx_group_invalid).str(" invalid_unicast=").num(st.rx_unicast_invalid).str("\n");
    }
    if (st.hw_diag[0]) t.str("hw_diag=").str(st.hw_diag).str("\n");
}

void wwan_status_text(Iface* i, Text& t) {
    if (!i || !i->nic || !i->nic->wwan) {
        t.str("state=none\n");
        return;
    }
    static constexpr const char* kStates[] = {"idle", "locked", "searching", "registered", "connecting", "connected", "error"};
    WwanStatus st{};
    if (i->nic->wwan->status) (void)i->nic->wwan->status(i->nic, &st);
    const size_t idx = static_cast<size_t>(st.state) < 7u ? static_cast<size_t>(st.state) : 0u;
    t.str("iface=").str(i->name).str("\n")
     .str("driver=").str(i->nic->name ? i->nic->name : "wwan").str("\n")
     .str("state=").str(kStates[idx]).str("\n")
     .str("error=").str(st.error ? st.error : "none").str("\n")
     .str("sim=").str(st.pin_required ? "pin_required\n" : st.sim_ready ? "ready\n" : "not_ready\n")
     .str("radio=").str(st.radio_on ? "on\n" : "off\n");
    if (st.model[0]) t.str("model=").str(st.model).str("\n");
    if (st.imei[0]) t.str("imei=").str(st.imei).str("\n");
    if (st.operator_name[0]) t.str("operator=").str(st.operator_name).str("\n");
    if (st.tech) t.str("tech=").str(st.tech).str("\n");
    if (st.rssi_dbm) {
        t.str("rssi=");
        signed_num(t, st.rssi_dbm);
        t.str(" dBm\n");
    }
    if (st.apn[0]) t.str("apn=").str(st.apn).str("\n");
    if (st.gps_supported) t.str("gps=").str(st.gps_on ? "on\n" : "off\n");
    if (st.gps_nmea[0]) t.str("gps_nmea=").str(st.gps_nmea).str("\n");
    if (st.last_at[0]) t.str("last_at=").str(st.last_at).str("\n");
}

void listing(const Session* s, Text& t) {
    // Directory reads use NUL separators, including between numbered conversations.
    auto entry = [&](const char* name) -> Text& {
        if (t.v.size()) t.bytes("\0", 1);
        return t.str(name);
    };
    if (s->file == File::kRoot) {
        for (const Entry& e : kRootFiles) entry(e.name);
        for (const Iface* i : g_ifaces) entry(i->name).str("/");
        entry("tcp/");
        entry("udp/");
    } else if (s->file == File::kIfDir) {
        const Iface* i = iface_named(s->name, usr::cstr_len(s->name));
        entry("addr");
        entry("capture");
        entry("ctl");
        if (i && (i->kind == IfKind::kTun || i->kind == IfKind::kTap)) entry("dev");
        if (i && i->tunnel) entry("peers");
        if (i && i->allows_ports()) entry("port");
        if (i && i->kind == IfKind::kWifi) entry("scan");
        entry("status");
    } else if (s->file == File::kConvDir) {
        entry("ctl");
        entry("data");
        if (s->tcp) entry("listen");
        entry("local");
        entry("remote");
    } else {
        const bool tcp = s->file == File::kTcpDir;
        entry("clone");
        if (!tcp) { entry("datagram"); entry("datagram6"); }
        const size_t n = tcp ? g_tcp.size() : g_udp.size();
        for (size_t k = 0; k < n; ++k) {
            if (tcp) {
                if (g_tcp[k] && (!s->owner_uid || g_tcp[k]->owner_uid == s->owner_uid)) t.bytes("\0", 1).num(k).str("/");
            } else {
                if (g_udp[k] && (!s->owner_uid || g_udp[k]->owner_uid == s->owner_uid)) t.bytes("\0", 1).num(k).str("/");
            }
        }
    }
}

// Take one snapshot without opening or consuming any conversation files.
void sockets_text(Text& t, uint32_t viewer_uid) {
    auto row = [&](const char* proto, const char* state, Ip local, uint16_t port, Ip remote, uint16_t peer) {
        if (!port) return;
        if (local.any() && remote.v4()) local = ip4(0);
        if (remote.any() && local.v4()) remote = ip4(0);
        t.str(proto).str(local.v4() ? "4 " : "6 ").str(state).str(" ").ip(local).str(" ").num(port)
            .str(" ").ip(remote).str(" ").num(peer).str("\n");
    };
    for (size_t i = 0; i < g_tcp.size(); ++i) {
        const TcpDir* d = g_tcp[i];
        if (!d || !d->c || (viewer_uid && d->owner_uid != viewer_uid)) continue;
        Ip local, remote;
        uint16_t port, peer;
        tcp_local(d->c, &local, &port);
        tcp_remote(d->c, &remote, &peer);
        row("tcp", tcp_state_name(d->c), local, port, remote, peer);
    }
    for (size_t i = 0; i < g_udp.size(); ++i) {
        const Udp* u = g_udp[i];
        if (!u || (viewer_uid && u->owner_uid != viewer_uid)) continue;
        row("udp", u->connected ? "ESTABLISHED" : "UNCONN", u->local, u->lport,
            u->connected ? u->remote : Ip{}, u->connected ? u->rport : 0);
    }
}

// The text of a file as it is now, or kPend while it is being found out.
int32_t fill(Request& r, Session* s) {
    Text& t = s->text;
    Iface* i = s->name[0] ? iface_named(s->name, usr::cstr_len(s->name)) : iface_main();
    const bool config = s->file == File::kIp || s->file == File::kDhcp || s->file == File::kArp || s->file == File::kMac;
    if (config && (s->file == File::kMac ? !i : true) && iface_configuring() && waits(r, kConfigMs)) return kPend;
    Ip gw;
    Iface* via = nullptr;
    switch (s->file) {
    case File::kMac:
        if (!i) t.str("no network interface");
        else t.mac(i->mac).str(" (tx=").num(i->tx_frames).str(" rx=").num(i->rx_frames).str(")");
        break;
    case File::kArp:
        if (route_gateway(true, &gw, &via) && via->ether() && !gw.any()) {
            if (!neigh_mac(via, gw)) neigh_resolve(via, gw);
            if (!neigh_mac(via, gw) && !due(r.started ? r.until : g_now + 1) && waits(r, kReadMs)) return kPend;
            if (!neigh_mac(via, gw) && !r.started && waits(r, kReadMs)) return kPend;
            t.str("gw=").ip(gw).str(" mac=");
            if (const uint8_t* mac = neigh_mac(via, gw)) t.mac(mac);
            else t.str("timeout");
            t.str("\n");
        }
        neigh_text(t);
        break;
    case File::kIp:
        summary_text(t);
        if (i && iface_addr4(i)) t.str(" mac=").mac(i->mac);
        else t.str(" loopback");
        break;
    case File::kDhcp:
        t.str("dhcp=");
        if (!i || i->loopback()) t.str("loopback ");
        else if (dhcp_bound(i)) t.str("OK(lease) ");
        else dhcp_text(i, t), t.str(" ");
        summary_text(t);
        break;
    case File::kDhcp6:
        dhcp6_summary_text(t);
        break;
    case File::kIp6:
        if (i && i->online() && !i->slaac && i->rs_left && waits(r, kReadMs)) return kPend;
        ip6_text(i, t);
        break;
    case File::kRoute:
        routes_text(t);
        break;
    case File::kCtl:
        t.str("forward ").str(g_forward ? "on\n" : "off\n");
        break;
    case File::kStats:
        ip_text(t);
        break;
    case File::kFirewall:
        fw_text(t);
        break;
    case File::kNat:
        nat_text(t);
        break;
    case File::kSockets:
        sockets_text(t, s->owner_uid);
        break;
    case File::kConnections:
        fw_connections(t);
        break;
    case File::kInterfaces:
        for (Iface* k : g_ifaces) status_text(k, t);
        break;
    case File::kIfAddr:
        if (!i) return abi::kErrNoEnt;
        t.mac(i->mac);
        break;
    case File::kIfCtl:
    case File::kIfStatus:
        if (!i) return abi::kErrNoEnt;
        status_text(i, t);
        if (i->kind == IfKind::kWifi && i->nic && i->nic->wifi) wifi_status_text(i, t);
        if (i->kind == IfKind::kWwan && i->nic && i->nic->wwan) wwan_status_text(i, t);
        break;
    case File::kIfScan:
        if (!i) return abi::kErrNoEnt;
        scan_text(i, t);
        break;
    case File::kIfPeers:
        if (!i || !i->tunnel) return abi::kErrNoEnt;
        wg_text(i, t);
        break;
    default:
        listing(s, t);
        break;
    }
    if (t.v.failed()) return abi::kErrNoMem;
    s->filled = true;
    return abi::kErrOk;
}

// --- Commands ---

int32_t route_command(Words& w) {
    const bool add = w.next_is("add");
    if (!add && !w.next_is("del")) return abi::kErrInval;
    const char* p;
    size_t n;
    Ip dst, via;
    uint8_t bits = 0;
    bool any4 = false;
    if (!w.next(&p, &n)) return abi::kErrInval;
    if (word_is(p, n, "default")) any4 = true;
    else if (!word_is(p, n, "default6") && !parse_prefix(p, n, &dst, &bits)) return abi::kErrInval;
    if (any4) dst = ip4(0), bits = kV4Bits;
    Iface* ifc = nullptr;
    uint32_t metric = kForever;
    while (w.next(&p, &n)) {
        const bool is_via = word_is(p, n, "via"), is_dev = word_is(p, n, "dev"), is_metric = word_is(p, n, "metric");
        if (!w.next(&p, &n)) return abi::kErrInval;
        if (is_via ? !parse_ip(p, n, &via) : is_dev ? !(ifc = iface_named(p, n)) : !is_metric || !parse_num(p, n, kForever - 1, &metric)) return abi::kErrInval;
    }
    if (ifc && ifc->bond_master) return abi::kErrBusy;
    if (!add) return route_del(dst, bits, ifc, via.any() ? nullptr : &via) ? abi::kErrOk : abi::kErrNoEnt;
    if (!via.any()) {
        if (via.v4() != dst.v4()) return abi::kErrInval;
        Hop hop; // the gateway has to be a neighbour
        if (!route_find(via, Ip{}, ifc, &hop) || hop.ifc->loopback() || !(hop.next == via)) return abi::kErrInval;
        ifc = hop.ifc;
    }
    if (!ifc || ifc->loopback()) return abi::kErrInval;
    return route_add(dst, bits, via, ifc, metric == kForever ? ifc->metric() : metric, Origin::kStatic, kForever) ? abi::kErrOk : abi::kErrNoMem;
}

int32_t net_command(Words& w) {
    const char* p;
    size_t n;
    if (w.next_is("vlan")) return vlan_command(w);
    if (w.next_is("scan")) {
        if (w.next(&p, &n)) {
            if (n != 7 || p[2] != ':' || p[5] != '.') return abi::kErrInval;
            scan_nics(p);
        } else scan_nics();
        return abi::kErrOk;
    }
    if (w.next_is("wg")) {
        const bool add = w.next_is("add");
        if ((!add && !w.next_is("del")) || !w.next(&p, &n)) return abi::kErrInval;
        if (add) return wg_add(p, n);
        Iface* i = iface_named(p, n);
        return !i ? abi::kErrNoEnt : i->tunnel && iface_remove(i) ? abi::kErrOk : abi::kErrInval;
    }
    if (w.next_is("bridge")) {
        const bool add = w.next_is("add");
        if ((!add && !w.next_is("del")) || !w.next(&p, &n)) return abi::kErrInval;
        if (add) return bridge_add(p, n);
        Iface* i = iface_named(p, n);
        return !i ? abi::kErrNoEnt : i->kind == IfKind::kBridge && iface_remove(i) ? abi::kErrOk : abi::kErrInval;
    }
    if (w.next_is("tun")) {
        const bool add = w.next_is("add");
        if ((!add && !w.next_is("del")) || !w.next(&p, &n)) return abi::kErrInval;
        const char* extra;
        size_t en;
        if (w.next(&extra, &en)) return abi::kErrInval;
        if (add) return tun_add(p, n);
        Iface* i = iface_named(p, n);
        return !i ? abi::kErrNoEnt : i->kind == IfKind::kTun && iface_remove(i) ? abi::kErrOk : abi::kErrInval;
    }
    if (w.next_is("tap")) {
        const bool add = w.next_is("add");
        if ((!add && !w.next_is("del")) || !w.next(&p, &n)) return abi::kErrInval;
        const char* extra;
        size_t en;
        if (w.next(&extra, &en)) return abi::kErrInval;
        if (add) return tap_add(p, n);
        Iface* i = iface_named(p, n);
        return !i ? abi::kErrNoEnt : i->kind == IfKind::kTap && iface_remove(i) ? abi::kErrOk : abi::kErrInval;
    }
    if (w.next_is("veth")) {
        const bool add = w.next_is("add");
        if ((!add && !w.next_is("del")) || !w.next(&p, &n)) return abi::kErrInval;
        if (add) {
            const char* p2;
            size_t n2;
            if (!w.next(&p2, &n2)) return abi::kErrInval;
            const char* extra;
            size_t en;
            if (w.next(&extra, &en)) return abi::kErrInval;
            return veth_add(p, n, p2, n2);
        }
        const char* extra;
        size_t en;
        if (w.next(&extra, &en)) return abi::kErrInval;
        Iface* i = iface_named(p, n);
        return !i ? abi::kErrNoEnt : i->kind == IfKind::kVeth && iface_remove(i) ? abi::kErrOk : abi::kErrInval;
    }
    if (w.next_is("bond")) {
        const bool create = w.next_is("create");
        if (!create && !w.next_is("destroy")) return abi::kErrInval;
        if (!w.next(&p, &n)) return abi::kErrInval;
        const bool lacp = create && w.next_is("802.3ad");
        if (create && !lacp && !w.next_is("active-backup")) return abi::kErrInval;
        const char* extra;
        size_t len;
        if (w.next(&extra, &len)) return abi::kErrInval;
        if (create) return bond_create(p, n, lacp);
        Iface* i = iface_named(p, n);
        return i && i->bond && iface_remove(i) ? abi::kErrOk : abi::kErrInval;
    }
    if (w.next_is("detach")) {
        Iface* i = w.next(&p, &n) ? iface_named(p, n) : nullptr;
        return !i ? abi::kErrNoEnt : iface_remove(i) ? abi::kErrOk : abi::kErrInval;
    }
    if (w.next_is("forward")) {
        if (w.next_is("on")) g_forward = true;
        else if (w.next_is("off")) g_forward = false;
        else return abi::kErrInval;
        return abi::kErrOk;
    }
    return w.next_is("route") ? route_command(w) : static_cast<int32_t>(abi::kErrInval);
}

bool parse_wep_key(const char* s, size_t n, uint8_t out[13], size_t* out_len) {
    if (n == 5 || n == 13) {
        __builtin_memcpy(out, s, n);
        *out_len = n;
        return true;
    }
    if (n == 10 || n == 26) {
        const size_t bytes = n / 2u;
        for (size_t i = 0; i < bytes; ++i) {
            auto nib = [](char c) -> int {
                if (c >= '0' && c <= '9') return c - '0';
                if (c >= 'a' && c <= 'f') return 10 + (c - 'a');
                if (c >= 'A' && c <= 'F') return 10 + (c - 'A');
                return -1;
            };
            const int hi = nib(s[i * 2u]), lo = nib(s[i * 2u + 1u]);
            if (hi < 0 || lo < 0) return false;
            out[i] = static_cast<uint8_t>((hi << 4) | lo);
        }
        *out_len = bytes;
        return true;
    }
    return false;
}

int32_t wifi_command(Iface* i, Words& w) {
    if (!i || !i->nic || !i->nic->wifi) return abi::kErrNoEnt;
    const WifiOps* ops = i->nic->wifi;
    if (w.next_is("scan")) {
        wake_at(g_now);
        return ops->scan ? ops->scan(i->nic, g_ring) : static_cast<int32_t>(abi::kErrNotImpl);
    }
    if (w.next_is("disconnect") || w.next_is("leave")) {
        dhcp_stop(i);
        dhcp6_stop(i, false);
        wake_at(g_now);
        return ops->leave ? ops->leave(i->nic, g_ring) : static_cast<int32_t>(abi::kErrNotImpl);
    }
    if (w.next_is("radio")) {
        if (!ops->set_radio) return abi::kErrNotImpl;
        if (w.next_is("on")) return ops->set_radio(i->nic, g_ring, true);
        if (w.next_is("off")) return ops->set_radio(i->nic, g_ring, false);
        return abi::kErrInval;
    }
    if (w.next_is("auto_reconnect")) {
        if (!ops->set_auto_reconnect) return abi::kErrNotImpl;
        if (w.next_is("on")) return ops->set_auto_reconnect(i->nic, true);
        if (w.next_is("off")) return ops->set_auto_reconnect(i->nic, false);
        return abi::kErrInval;
    }
    if (w.next_is("channel") || w.next_is("freq")) {
        if (!ops->set_freq) return abi::kErrNotImpl;
        const char* p;
        size_t n;
        uint32_t v = 0;
        if (!w.next(&p, &n) || !parse_num(p, n, 7125, &v) || !v) return abi::kErrInval;
        const uint16_t freq = v <= 233 ? wifi::channel_to_freq(static_cast<uint8_t>(v)) : static_cast<uint16_t>(v);
        return freq ? ops->set_freq(i->nic, g_ring, freq) : static_cast<int32_t>(abi::kErrInval);
    }
    if (w.next_is("connect")) {
        const char* tok = nullptr;
        size_t tn = 0;
        if (!w.next(&tok, &tn) || !tn) return abi::kErrInval;
        // Support declarative key=value form: connect sec=<open|wep|wpa> [key=<...>] ssid=<...>
        if (starts_with(tok, tn, "sec=") || starts_with(tok, tn, "ssid=") || starts_with(tok, tn, "key=")) {
            const char *ssid = nullptr, *key = nullptr, *sec = "open";
            size_t sn = 0, kn = 0, secn = 4;
            bool ok = true;
            do {
                if (starts_with(tok, tn, "sec=")) sec = tok + 4, secn = tn - 4;
                else if (starts_with(tok, tn, "key=")) key = tok + 4, kn = tn - 4;
                else if (starts_with(tok, tn, "ssid=")) {
                    ssid = tok + 5;
                    sn = tn - 5;
                    // If ssid= is unquoted and followed by trailing text on the same line, keep it clean
                    while (w.p < w.end && (*w.p == ' ' || *w.p == '\t')) {
                        // Only absorb remaining line if no further key=value tokens follow
                        const char* rem = w.p;
                        while (rem < w.end && (*rem == ' ' || *rem == '\t')) ++rem;
                        if (rem < w.end && *rem != '\n' && *rem != '\r') {
                            const char* eol = rem;
                            while (eol < w.end && *eol != '\n' && *eol != '\r') ++eol;
                            sn = static_cast<size_t>(eol - ssid);
                            w.p = eol;
                        }
                        break;
                    }
                } else ok = false;
            } while (ok && w.next(&tok, &tn));
            if (!ok || !ssid || !sn || sn > 32) return abi::kErrInval;
            wake_at(g_now);
            if (word_is(sec, secn, "open")) {
                return ops->join ? ops->join(i->nic, g_ring, reinterpret_cast<const uint8_t*>(ssid), sn, nullptr, 0) : static_cast<int32_t>(abi::kErrNotImpl);
            }
            if (word_is(sec, secn, "wep")) {
                uint8_t kbuf[13];
                size_t klen = 0;
                if (!key || !parse_wep_key(key, kn, kbuf, &klen)) return abi::kErrInval;
                return ops->join_wep ? ops->join_wep(i->nic, g_ring, reinterpret_cast<const uint8_t*>(ssid), sn, kbuf, klen) : static_cast<int32_t>(abi::kErrNotImpl);
            }
            if (word_is(sec, secn, "wpa") || word_is(sec, secn, "wpa2")) {
                if (!key || kn < 8 || kn > 64) return abi::kErrInval;
                return ops->join ? ops->join(i->nic, g_ring, reinterpret_cast<const uint8_t*>(ssid), sn, key, kn) : static_cast<int32_t>(abi::kErrNotImpl);
            }
            return abi::kErrInval;
        }
        // Simple positional form: connect <ssid> [wep <key> | wpa <passphrase> | <passphrase>]
        if (tn > 32) return abi::kErrInval;
        const char* ssid = tok;
        const size_t sn = tn;
        wake_at(g_now);
        if (w.next_is("wep")) {
            const char* kstr = nullptr;
            size_t kn = 0;
            uint8_t kbuf[13];
            size_t klen = 0;
            if (!w.next(&kstr, &kn) || !parse_wep_key(kstr, kn, kbuf, &klen)) return abi::kErrInval;
            return ops->join_wep ? ops->join_wep(i->nic, g_ring, reinterpret_cast<const uint8_t*>(ssid), sn, kbuf, klen) : static_cast<int32_t>(abi::kErrNotImpl);
        }
        if (w.next_is("wpa") || w.next_is("wpa2")) {
            const char* pass = nullptr;
            size_t pn = 0;
            if (!w.next(&pass, &pn) || pn < 8 || pn > 64) return abi::kErrInval;
            return ops->join ? ops->join(i->nic, g_ring, reinterpret_cast<const uint8_t*>(ssid), sn, pass, pn) : static_cast<int32_t>(abi::kErrNotImpl);
        }
        const char* pass = nullptr;
        size_t pn = 0;
        if (w.next(&pass, &pn)) {
            if (pn < 8 || pn > 64) return abi::kErrInval;
            return ops->join ? ops->join(i->nic, g_ring, reinterpret_cast<const uint8_t*>(ssid), sn, pass, pn) : static_cast<int32_t>(abi::kErrNotImpl);
        }
        return ops->join ? ops->join(i->nic, g_ring, reinterpret_cast<const uint8_t*>(ssid), sn, nullptr, 0) : static_cast<int32_t>(abi::kErrNotImpl);
    }
    const char *ssid, *pass = nullptr;
    size_t sn, pn = 0;
    if (!w.next_is("join") || !w.next(&ssid, &sn) || !sn || sn > 32) return abi::kErrInval;
    if (w.next(&pass, &pn) && (pn < 8 || pn > 64)) return abi::kErrInval;
    wake_at(g_now);
    return ops->join ? ops->join(i->nic, g_ring, reinterpret_cast<const uint8_t*>(ssid), sn, pass, pn) : static_cast<int32_t>(abi::kErrNotImpl);
}

int32_t wwan_command(Iface* i, Words& w) {
    if (!i || !i->nic || !i->nic->wwan) return abi::kErrNoEnt;
    const WwanOps* ops = i->nic->wwan;
    int32_t rc = abi::kErrInval;
    if (w.next_is("disconnect")) {
        rc = ops->disconnect ? ops->disconnect(i->nic, g_ring) : static_cast<int32_t>(abi::kErrNotImpl);
    } else if (w.next_is("radio")) {
        if (!ops->set_radio) return abi::kErrNotImpl;
        if (w.next_is("on")) rc = ops->set_radio(i->nic, g_ring, true);
        else if (w.next_is("off")) rc = ops->set_radio(i->nic, g_ring, false);
        else return abi::kErrInval;
    } else if (w.next_is("gps")) {
        if (!ops->set_gps) return abi::kErrNotImpl;
        if (w.next_is("on")) rc = ops->set_gps(i->nic, g_ring, true);
        else if (w.next_is("off")) rc = ops->set_gps(i->nic, g_ring, false);
        else return abi::kErrInval;
    } else if (w.next_is("pin")) {
        const char* pin = nullptr;
        size_t pn = 0;
        if (!ops->unlock_pin) return abi::kErrNotImpl;
        if (!w.next(&pin, &pn) || !pn) return abi::kErrInval;
        rc = ops->unlock_pin(i->nic, g_ring, pin, pn);
    } else if (w.next_is("at")) {
        if (!ops->at_cmd) return abi::kErrNotImpl;
        while (w.p < w.end && (*w.p == ' ' || *w.p == '\t')) ++w.p;
        const char* end = w.end;
        while (end > w.p && (end[-1] == '\n' || end[-1] == '\r' || end[-1] == ' ' || end[-1] == '\t')) --end;
        if (end <= w.p) return abi::kErrInval;
        rc = ops->at_cmd(i->nic, g_ring, w.p, static_cast<size_t>(end - w.p));
    } else if (w.next_is("connect")) {
        if (!ops->connect) return abi::kErrNotImpl;
        const char *apn = nullptr, *user = nullptr, *pass = nullptr;
        size_t an = 0, un = 0, pn = 0;
        WwanAuth auth = WwanAuth::kNone;
        const char* tok = nullptr;
        size_t tn = 0;
        if (!w.next(&tok, &tn) || !tn) return abi::kErrInval;
        if (starts_with(tok, tn, "apn=") || starts_with(tok, tn, "user=") || starts_with(tok, tn, "pass=") || starts_with(tok, tn, "auth=")) {
            do {
                if (starts_with(tok, tn, "apn=")) apn = tok + 4, an = tn - 4;
                else if (starts_with(tok, tn, "user=")) user = tok + 5, un = tn - 5;
                else if (starts_with(tok, tn, "pass=")) pass = tok + 5, pn = tn - 5;
                else if (starts_with(tok, tn, "auth=")) {
                    const char* a = tok + 5;
                    const size_t al = tn - 5;
                    if (word_is(a, al, "pap")) auth = WwanAuth::kPap;
                    else if (word_is(a, al, "chap")) auth = WwanAuth::kChap;
                    else if (word_is(a, al, "none")) auth = WwanAuth::kNone;
                    else return abi::kErrInval;
                } else return abi::kErrInval;
            } while (w.next(&tok, &tn));
        } else {
            apn = tok, an = tn;
            while (w.next(&tok, &tn)) {
                if (word_is(tok, tn, "user") && w.next(&user, &un)) continue;
                if (word_is(tok, tn, "pass") && w.next(&pass, &pn)) continue;
                if (word_is(tok, tn, "pap")) auth = WwanAuth::kPap;
                else if (word_is(tok, tn, "chap")) auth = WwanAuth::kChap;
                else if (word_is(tok, tn, "none")) auth = WwanAuth::kNone;
                else return abi::kErrInval;
            }
        }
        if (!apn || !an) return abi::kErrInval;
        if (auth == WwanAuth::kNone && (un || pn)) auth = WwanAuth::kPap;
        rc = ops->connect(i->nic, g_ring, apn, an, user, un, pass, pn, auth);
    } else {
        return abi::kErrInval;
    }
    wwan_sync(i);
    wake_at(g_now);
    return rc;
}

int32_t iface_command(Iface* i, Words& w) {
    if (!i) return abi::kErrNoEnt;
    if (i->loopback()) return abi::kErrPerm;
    if (i->bond_master) return abi::kErrBusy;
    if (i->bond && i->bond->lacp) {
        const bool hash = w.next_is("hash");
        if (hash || w.next_is("minlinks")) {
            const char* value;
            size_t len;
            if (!w.next(&value, &len)) return abi::kErrInval;
            const char* extra;
            size_t n;
            if (w.next(&extra, &n)) return abi::kErrInval;
            if (i->up) return abi::kErrBusy;
            if (hash) {
                if (word_is(value, len, "layer2")) i->bond->hash = BondHash::kLayer2;
                else if (word_is(value, len, "layer2+3")) i->bond->hash = BondHash::kLayer23;
                else if (word_is(value, len, "layer3+4")) i->bond->hash = BondHash::kLayer34;
                else return abi::kErrInval;
            } else {
                uint32_t count;
                if (!parse_num(value, len, 65535, &count) || !count) return abi::kErrInval;
                i->bond->min_links = count;
            }
            return abi::kErrOk;
        }
        const bool rate = w.next_is("lacprate");
        if (rate || w.next_is("lacp")) {
            const bool value = w.next_is(rate ? "fast" : "passive");
            if (!value && !w.next_is(rate ? "slow" : "active")) return abi::kErrInval;
            const char* extra;
            size_t len;
            if (w.next(&extra, &len)) return abi::kErrInval;
            if (i->up) return abi::kErrBusy;
            (rate ? i->bond->fast : i->bond->passive) = value;
            return abi::kErrOk;
        }
    }
    if (i->bond) {
        const bool add = w.next_is("addport");
        if (add || w.next_is("delport")) {
            const char* name;
            size_t len;
            if (!w.next(&name, &len)) return abi::kErrInval;
            Iface* port = iface_named(name, len);
            if (w.next(&name, &len)) return abi::kErrInval;
            return bond_port(i, port, add);
        }
    }
    const char* p;
    size_t n;
    Ip ip;
    uint8_t bits = 0;
    uint32_t v = 0;
    if (i->tunnel && w.next_is("up")) return wg_set_up(i, true);
    else if (i->tunnel && w.next_is("down")) return wg_set_up(i, false);
    else if (w.next_is("up")) iface_set_up(i, true);
    else if (w.next_is("down")) iface_set_up(i, false);
    else if (w.next_is("master")) { // the bridge whose wire this interface is, or none
        if (!w.next(&p, &n)) return abi::kErrInval;
        if (word_is(p, n, "none")) return bridge_leave(i), abi::kErrOk;
        Iface* const sw = iface_named(p, n);
        return sw ? bridge_join(i, sw) : static_cast<int32_t>(abi::kErrNoEnt);
    } else if (i->ether() && w.next_is("dhcp")) {
        i->use_dhcp = true;
        if (i->online()) dhcp_start(i);
    } else if (i->ether() && w.next_is("dhcp6")) {
        if (w.next_is("off")) {
            dhcp6_stop(i, true);
        } else {
            Dhcp6Opts opts;
            bool any = false;
            while (w.next(&p, &n)) {
                if (word_is(p, n, "na")) {
                    opts.want_na = true;
                    any = true;
                } else if (word_is(p, n, "pd")) {
                    opts.want_pd = true;
                    any = true;
                } else if (word_is(p, n, "auto")) {
                    opts.auto_mode = true;
                    any = true;
                } else if (word_is(p, n, "info")) {
                    opts.info_only = true;
                    any = true;
                } else if (word_is(p, n, "norapid")) {
                    opts.rapid_commit = false;
                } else if (word_is(p, n, "rapid")) {
                    opts.rapid_commit = true;
                } else if (word_is(p, n, "prefix")) {
                    if (!w.next(&p, &n) || !parse_prefix(p, n, &ip, &bits) || ip.v4() || !bits || bits > 128) return abi::kErrInval;
                    opts.want_pd = true;
                    opts.pd_hint_prefix = mask_ip(ip, bits);
                    opts.pd_hint_len = bits;
                    any = true;
                } else if (opts.want_pd && n >= 2 && p[0] == '/' && parse_num(p + 1, n - 1, 128, &v) && v >= 1) {
                    opts.pd_hint_len = static_cast<uint8_t>(v);
                } else if (opts.want_pd && parse_num(p, n, 128, &v) && v >= 1) {
                    opts.pd_hint_len = static_cast<uint8_t>(v);
                } else {
                    return abi::kErrInval;
                }
            }
            if (!any) opts.want_na = true;
            if (opts.info_only && (opts.want_na || opts.want_pd)) return abi::kErrInval;
            dhcp6_configure(i, opts);
            if (i->online() && ndp_accepts_ra(i)) {
                i->rs_left = 3;
                i->rs_at = g_now;
                wake_at(g_now);
            }
        }
    } else if (i->ether() && w.next_is("pd")) {
        if (w.next_is("off")) {
            dhcp6_pd_unbind(i);
        } else if (w.next_is("from")) {
            const char* up = nullptr;
            size_t up_len = 0;
            if (!w.next(&up, &up_len) || !up_len) return abi::kErrInval;
            bool has_id = false, eui64 = false;
            uint32_t id = 0;
            while (w.next(&p, &n)) {
                if (word_is(p, n, "id")) {
                    if (!w.next(&p, &n) || !n) return abi::kErrInval;
                    if (n > 2 && p[0] == '0' && (p[1] == 'x' || p[1] == 'X')) {
                        uint32_t hv = 0;
                        if (n - 2 > 8) return abi::kErrInval;
                        for (size_t k = 2; k < n; ++k) {
                            const char c = p[k];
                            uint32_t d = 0;
                            if (c >= '0' && c <= '9') d = static_cast<uint32_t>(c - '0');
                            else if (c >= 'a' && c <= 'f') d = static_cast<uint32_t>(10 + c - 'a');
                            else if (c >= 'A' && c <= 'F') d = static_cast<uint32_t>(10 + c - 'A');
                            else return abi::kErrInval;
                            hv = (hv << 4) | d;
                        }
                        id = hv;
                    } else if (!parse_num(p, n, 0xFFFFFFFFu, &id)) {
                        return abi::kErrInval;
                    }
                    has_id = true;
                } else if (word_is(p, n, "eui64")) {
                    eui64 = true;
                } else {
                    return abi::kErrInval;
                }
            }
            return dhcp6_pd_bind(i, up, up_len, has_id, id, eui64);
        } else {
            return abi::kErrInval;
        }
    } else if (i->ether() && w.next_is("accept_ra")) {
        if (w.next_is("on")) {
            i->accept_ra = AcceptRa::kOn;
            if (i->online()) {
                i->rs_left = 3;
                i->rs_at = g_now;
                wake_at(g_now);
            }
        } else if (w.next_is("off")) {
            i->accept_ra = AcceptRa::kOff;
            i->rs_left = 0;
        } else if (w.next_is("auto")) {
            i->accept_ra = AcceptRa::kAuto;
        } else {
            return abi::kErrInval;
        }
    } else if (i->ether() && w.next_is("ra")) {
        if (w.next_is("off")) {
            ndp_ra_stop(i);
        } else if (w.next_is("on")) {
            uint16_t lifetime_s = 1800, interval_s = 200;
            bool managed = false, other = false;
            Vec<Ip> ra_dns;
            bool reading_dns = false;
            while (w.next(&p, &n)) {
                if (word_is(p, n, "lifetime")) {
                    reading_dns = false;
                    if (!w.next(&p, &n) || !parse_num(p, n, 9000, &v)) return abi::kErrInval;
                    lifetime_s = static_cast<uint16_t>(v);
                } else if (word_is(p, n, "interval")) {
                    reading_dns = false;
                    if (!w.next(&p, &n) || !parse_num(p, n, 1800, &v) || v < 4) return abi::kErrInval;
                    interval_s = static_cast<uint16_t>(v);
                } else if (word_is(p, n, "managed")) {
                    reading_dns = false;
                    managed = true;
                } else if (word_is(p, n, "other")) {
                    reading_dns = false;
                    other = true;
                } else if (word_is(p, n, "dns")) {
                    reading_dns = true;
                } else if (reading_dns && parse_ip(p, n, &ip) && !ip.v4()) {
                    if (!ra_dns.push(ip)) return abi::kErrNoMem;
                } else {
                    return abi::kErrInval;
                }
            }
            ndp_ra_start(i, lifetime_s, interval_s, managed, other, ra_dns);
        } else {
            return abi::kErrInval;
        }
    } else if (w.next_is("static")) {
        i->use_dhcp = false;
        dhcp_stop(i);
        dhcp6_stop(i, true);
    } else if (w.next_is("add")) {
        if (!w.next(&p, &n) || !parse_prefix(p, n, &ip, &bits) || ip.any() || ip.multicast() || ip.loopback()) return abi::kErrInval;
        if (!iface_add_addr(i, ip, bits, Origin::kStatic, kForever)) return abi::kErrNoMem;
        if (!ip.v4() && bits == 64 && ndp_ra_enabled(i)) ndp_ra_notify(i);
        return abi::kErrOk;
    } else if (w.next_is("del")) {
        if (!w.next(&p, &n) || !parse_prefix(p, n, &ip, &bits)) return abi::kErrInval;
        bool has = false;
        uint8_t old_bits = 0;
        for (const IfAddr& a : i->addrs) if (a.ip == ip) { has = true; old_bits = a.prefix; break; }
        if (!has) return abi::kErrNoEnt;
        iface_del_addr(i, ip);
        if (!ip.v4() && old_bits == 64 && ndp_ra_enabled(i)) ndp_ra_deprecate(i, ip, 64);
    } else if (w.next_is("dns")) {
        i->static_dns.clear();
        while (w.next(&p, &n)) if (!parse_ip(p, n, &ip) || !i->static_dns.push(ip)) return abi::kErrInval;
    } else if (w.next_is("mtu")) {
        if (!w.next(&p, &n) || !parse_num(p, n, i->mtu, &v) || v < 576) return abi::kErrInval;
        i->mtu4 = v;
        i->mtu6 = v < 1280 ? 1280 : v;
    } else {
        return i->tunnel ? wg_command(i, w) : i->kind == IfKind::kWwan ? wwan_command(i, w) : wifi_command(i, w);
    }
    return abi::kErrOk;
}

bool is_query(File f) { return f >= File::kPing && f <= File::kTftp; }
size_t query_index(File f) { return static_cast<size_t>(f) - static_cast<size_t>(File::kPing); }

// Replaces the rules. After an error the text of the open file tells the line.
int32_t firewall_write(const abi::IpcMsg& m, Session* s) {
    usr::ClientShmWindow whole{0};
    size_t n = m.len;
    const bool large = m.shm_id && uint64_t{m.shm_offset} + n > usr::kClientShmWindow;
    if (large) evict_window(m.shm_id);
    const char* text = large ? whole.map(g_ring, m.shm_id, m.shm_offset, m.len) : source(m, &n);
    if (large && text) text += m.shm_offset;
    s->text.v.clear();
    int32_t e = abi::kErrInval;
    if (m.file_offset) s->text.str("all rules have to come in one write\n");
    else if (text) e = fw_load(text, n, s->text);
    if (whole.id) (void)usr::shm_unmap(g_ring, whole.id);
    s->filled = s->refused = e < 0;
    return e < 0 ? e : static_cast<int32_t>(n);
}

int32_t nat_file_write(const abi::IpcMsg& m, Session* s) {
    usr::ClientShmWindow whole{0};
    size_t n = m.len;
    const bool large = m.shm_id && uint64_t{m.shm_offset} + n > usr::kClientShmWindow;
    if (large) evict_window(m.shm_id);
    const char* text = large ? whole.map(g_ring, m.shm_id, m.shm_offset, m.len) : source(m, &n);
    if (large && text) text += m.shm_offset;
    s->text.v.clear();
    int32_t e = abi::kErrInval;
    if (text) e = nat_write(text, n, s->text);
    if (whole.id) (void)usr::shm_unmap(g_ring, whole.id);
    s->filled = s->refused = e < 0;
    return e < 0 ? e : static_cast<int32_t>(n);
}

int32_t session_write(Request& r, Session* s) {
    const abi::IpcMsg& m = r.msg;
    size_t n = 0;
    const bool admin = s->file == File::kCtl || s->file == File::kIfCtl || s->file == File::kFirewall ||
                       s->file == File::kNat || s->file == File::kNtp || s->file == File::kTftp;
    if (admin && !abi::client_root(m)) return abi::kErrPerm;
    if (s->file == File::kFirewall) return firewall_write(m, s);
    if (s->file == File::kNat) return nat_file_write(m, s);
    if (is_query(s->file)) {
        if (!r.taken) {
            const char* cmd = source(m, &n);
            Query* q = cmd ? query_start(static_cast<QueryKind>(query_index(s->file)), cmd, n) : nullptr;
            if (!q) return abi::kErrInval;
            query_unref(s->query);
            s->query = q;
            s->own = true;
            s->filled = false;
            const size_t qi = query_index(s->file);
            Query*& last = g_last[qi];
            query_unref(last);
            query_ref(last = q);
            g_last_uid[qi] = s->owner_uid;
            r.taken = static_cast<int32_t>(n);
        }
        if (!query_done(s->query)) return kPend;
        const int32_t status = query_status(s->query);
        return status ? status : r.taken;
    }
    const bool global = s->file == File::kCtl;
    if (!global && s->file != File::kIfCtl) return abi::kErrPerm;
    const char* cmd = source(m, &n);
    if (!cmd) return abi::kErrInval;
    Words w(cmd, n);
    const int32_t e = global ? net_command(w)
                             : iface_command(iface_named(s->name, usr::cstr_len(s->name)), w);
    s->filled = false;
    s->text.v.clear();
    return e < 0 ? e : static_cast<int32_t>(n);
}

int32_t session_read(Request& r, Session* s) {
    const abi::IpcMsg& m = r.msg;
    if (is_query(s->file)) {
        const size_t qi = query_index(s->file);
        Query*& last = g_last[qi];
        if (!s->query) { // the answer to what another process asked (same uid or root), else a check
            if (last && (s->owner_uid == 0u || g_last_uid[qi] == s->owner_uid)) query_ref(s->query = last);
            else if (!(s->query = query_start(static_cast<QueryKind>(qi), nullptr, 0))) return abi::kErrNoMem;
        }
        if (!query_done(s->query)) return kPend;
        if (query_status(s->query) < 0) return query_status(s->query);
        const Vec<char>& v = query_result(s->query);
        const int32_t n = reply_text(m, v.data(), v.size(), m.file_offset);
        if (n >= 0 && m.file_offset + static_cast<uint32_t>(n) >= v.size() && last == s->query) { // read to its end
            query_unref(last);
            last = nullptr;
        }
        return n;
    }
    if (!m.file_offset && s->filled && !r.started && !s->refused) s->filled = false, s->text.v.clear(); // a new look from the start
    if (!s->filled)
        if (const int32_t e = fill(r, s); e < 0) return e;
    return reply_text(m, s->text.v.data(), s->text.v.size(), m.file_offset);
}

int32_t session_file(Request& r, uint32_t id) {
    Session* s = slot(g_sessions, id);
    if (!s) return abi::kErrBadFd;
    switch (static_cast<abi::OpCode>(r.msg.op)) {
    case abi::OpCode::kRead: {
        if (!s->capture && !s->port && !s->vdev) return session_read(r, s);
        const abi::IpcMsg& m = r.msg;
        if (!m.len) return 0;
        const uint32_t events = s->vdev ? vdev_events(s->vdev) : s->port ? port_events(s->port) : capture_events(s->capture);
        if (!(events & abi::kPollIn)) {
            if (events & abi::kPollHup) return 0;
            return usr::msg_nonblock(m) ? abi::kErrWouldBlock : kPend;
        }
        uint8_t* dst = payload(m);
        if (!dst) return abi::kErrInval;
        return s->vdev ? vdev_read(s->vdev, dst, m.len) : s->port ? port_read(s->port, dst, m.len) : capture_read(s->capture, dst, m.len);
    }
    case abi::OpCode::kWrite: {
        if (!s->capture && !s->port && !s->vdev) return session_write(r, s);
        size_t n = 0;
        const char* cmd = source(r.msg, &n);
        if (s->vdev) return cmd ? vdev_write(s->vdev, reinterpret_cast<const uint8_t*>(cmd), n) : abi::kErrInval;
        if (s->port) return cmd ? port_write(s->port, reinterpret_cast<const uint8_t*>(cmd), n) : abi::kErrInval;
        return cmd ? capture_configure(s->capture, cmd, n) : abi::kErrInval;
    }
    case abi::OpCode::kClose:
        if (s->capture) capture_close(s->capture);
        if (s->port) port_close(s->port);
        if (s->vdev) vdev_close(s->vdev);
        query_unref(s->query);
        destroy(s);
        release_slot(g_sessions, g_session_free, id);
        return abi::kErrOk;
    default: return abi::kErrNotImpl;
    }
}

// --- Names ---

struct Name {
    bool text;
    File file;
    Iface* ifc;
    Class cls;    // of other files
    uint32_t id, leaf;
};

bool lookup(const char* p, size_t n, Name* out) {
    *out = Name{true, File::kRoot, nullptr, kSession, 0, 0};
    while (n && p[0] == '/') ++p, --n;
    while (n && p[n - 1] == '/') --n;
    if (!n || word_is(p, n, ".")) return true;
    size_t e = 0;
    while (e < n && p[e] != '/') ++e;
    const char* rest = p + e + (e < n);
    const size_t rn = n - e - (e < n);
    const bool tcp = word_is(p, e, "tcp");
    if (tcp || word_is(p, e, "udp")) {
        if (!rn) {
            out->file = tcp ? File::kTcpDir : File::kUdpDir;
            return true;
        }
        out->text = false;
        out->cls = tcp ? kTcp : kUdp;
        out->leaf = word_is(rest, rn, "clone") ? kClone : !tcp && word_is(rest, rn, "datagram") ? kRecords : 0;
        if (!tcp && word_is(rest, rn, "datagram6")) out->leaf = kRecords6;
        if (out->leaf) return true;
        size_t k = 0;
        while (k < rn && rest[k] != '/') ++k;
        if (!parse_num(rest, k, kMaxIds - 1, &out->id) || (tcp ? !slot(g_tcp, out->id) : !slot(g_udp, out->id))) return false;
        if (k == rn) {
            out->text = true;
            out->file = File::kConvDir;
            return true;
        }
        static constexpr struct { const char* name; Leaf leaf; } kLeaves[] = {
            {"ctl", kCtl}, {"data", kData}, {"listen", kListen}, {"remote", kRemote}, {"local", kLocal}};
        for (const auto& l : kLeaves) if (word_is(rest + k + 1, rn - k - 1, l.name)) out->leaf = l.leaf;
        return out->leaf && (tcp || out->leaf != kListen);
    }
    if (!rn)
        for (const Entry& f : kRootFiles) if (word_is(p, n, f.name)) return out->file = f.file, true;
    if (!(out->ifc = iface_named(p, e)) || !word_is(p, e, out->ifc->name)) return false;
    out->file = File::kIfDir;
    if (!rn) return true;
    for (const Entry& f : kIfFiles) if (word_is(rest, rn, f.name)) return out->file = f.file, true;
    return false;
}

int32_t open_clone(const abi::IpcMsg& m, Class cls, uint32_t leaf) {
    if (!abi::client_root(m) && count_uid_sockets(m.client_uid) >= kMaxSocketsPerUid) return abi::kErrNoMem;
    int32_t id = -1;
    if (cls == kTcp) {
        id = new_tcp(tcp_create(), m.client_uid);
        if (id >= 0) {
            g_tcp[static_cast<uint32_t>(id)]->open[leaf] = 1;
            g_tcp[static_cast<uint32_t>(id)]->in_use = true;
        }
    } else if (Udp* u = udp_create()) {
        u->owner_uid = m.client_uid;
        u->records = leaf == kRecords || leaf == kRecords6;
        if (leaf == kRecords) u->local = ip4(0);
        id = take_slot(g_udp, g_udp_free, u);
        if (id < 0) udp_free(u);
        else u->open[leaf] = 1;
    }
    return id < 0 ? static_cast<int32_t>(abi::kErrNoMem) : static_cast<int32_t>(make_fid(cls, static_cast<uint32_t>(id), leaf));
}

int32_t open_file(const abi::IpcMsg& m) {
    const usr::IpcPathView path(g_ring, m);
    Name f;
    if (!path.ok() || !lookup(path.data(), path.len(), &f)) return abi::kErrNoEnt;
    if (f.text) {
        if (f.file == File::kConvDir && !abi::client_root(m)) {
            const uint32_t owner = f.cls == kTcp ? g_tcp[f.id]->owner_uid : g_udp[f.id]->owner_uid;
            if (owner != m.client_uid) return abi::kErrPerm;
        }
        const bool admin = f.file == File::kCtl || f.file == File::kIfCtl || f.file == File::kFirewall || f.file == File::kNat ||
                           f.file == File::kNtp || f.file == File::kTftp;
        if (!abi::client_root(m) && (f.file == File::kIfCapture || f.file == File::kIfPort || f.file == File::kIfDev || f.file == File::kConnections || (admin && (m.file_offset & abi::kOpenWrite)))) return abi::kErrPerm;
        Session* s = make<Session>();
        const int32_t id = s ? take_slot(g_sessions, g_session_free, s) : -1;
        if (id < 0) {
            destroy(s);
            return abi::kErrNoMem;
        }
        if (f.file == File::kIfCapture || f.file == File::kIfPort || f.file == File::kIfDev) {
            const int32_t err = f.file == File::kIfDev ? vdev_open(f.ifc, &s->vdev)
                              : f.file == File::kIfPort ? port_open(f.ifc, &s->port) : capture_open(f.ifc, &s->capture);
            if (err < 0) {
                release_slot(g_sessions, g_session_free, static_cast<uint32_t>(id));
                destroy(s);
                return err;
            }
        }
        s->file = f.file;
        s->owner_uid = abi::client_root(m) ? 0u : m.client_uid;
        s->tcp = (f.cls == kTcp);
        if (f.ifc) __builtin_memcpy(s->name, f.ifc->name, sizeof(s->name));
        return static_cast<int32_t>(make_fid(kSession, static_cast<uint32_t>(id), 1));
    }
    if (f.leaf == kClone || f.leaf == kRecords || f.leaf == kRecords6) return open_clone(m, f.cls, f.leaf);
    if (f.cls == kTcp) {
        TcpDir* d = g_tcp[f.id];
        if (!abi::client_root(m) && d->owner_uid != m.client_uid) return abi::kErrPerm;
        if (d->open[f.leaf] == 0xFFFFu) return abi::kErrNoMem;
        ++d->open[f.leaf];
        d->in_use |= f.leaf == kData;
    } else {
        Udp* u = g_udp[f.id];
        if (!abi::client_root(m) && u->owner_uid != m.client_uid) return abi::kErrPerm;
        if (u->open[f.leaf] == 0xFFFFu) return abi::kErrNoMem;
        ++u->open[f.leaf];
    }
    return static_cast<int32_t>(make_fid(f.cls, f.id, f.leaf));
}

int32_t stat_file(const abi::IpcMsg& m) {
    const usr::IpcPathView path(g_ring, m);
    Name f;
    if (!path.ok() || !lookup(path.data(), path.len(), &f)) return abi::kErrNoEnt;
    if (!abi::client_root(m) && ((!f.text && f.leaf != kClone && f.leaf != kRecords && f.leaf != kRecords6) || (f.text && f.file == File::kConvDir))) {
        const uint32_t owner = f.cls == kTcp ? g_tcp[f.id]->owner_uid : g_udp[f.id]->owner_uid;
        if (owner != m.client_uid) return abi::kErrPerm;
    }
    return (f.text && f.file <= File::kIfDir ? 2 : 4) << 28;
}

int32_t handle(Request& r) {
    const abi::IpcMsg& m = r.msg;
    if (m.op == static_cast<uint32_t>(abi::OpCode::kOpen)) return open_file(m);
    if (m.op == static_cast<uint32_t>(abi::OpCode::kStat)) return stat_file(m);
    const uint32_t id = (m.fid >> 8) & 0xFFFFu, leaf = m.fid & 0xFFu;
    switch (m.fid >> 24) {
    case kTcp: return tcp_file(r, id, leaf);
    case kUdp: return udp_file(r, id, leaf);
    case kSession: return session_file(r, id);
    default: return abi::kErrPerm; // creating, renaming or removing files
    }
}

uint32_t events_of(uint32_t /*endpoint*/, uint32_t fid) {
    const uint32_t id = (fid >> 8) & 0xFFFFu, leaf = fid & 0xFFu;
    uint32_t events = abi::kPollIn | abi::kPollOut;
    switch (fid >> 24) {
    case kTcp: return tcp_events(id, leaf);
    case kUdp: {
        Udp* u = slot(g_udp, id);
        if (!u) return abi::kPollHup;
        if ((leaf == kRecords || leaf == kRecords6) ? !u->head : leaf == kData && !u->head && !u->refused) events = abi::kPollOut;
        return events;
    }
    case kSession: {
        const Session* s = slot(g_sessions, id);
        if (s && s->vdev) return vdev_events(s->vdev);
        if (s && s->port) return port_events(s->port);
        if (s && s->capture) return capture_events(s->capture);
        return !s ? uint32_t{abi::kPollHup} : s->query && !query_done(s->query) ? 0u : events;
    }
    default: return events;
    }
}

void answer(const abi::IpcMsg& m, int32_t status) {
    // A poll after the answer must not see what the request took away.
    if (m.fid) g_polled.update(g_ring, events_of, [&](uint32_t, uint32_t fid) { return (fid ^ m.fid) >> 8 == 0; });
    usr::ring_call(g_ring, usr::make_sqe(abi::OpCode::kIpcReply, m.req_id, 0, 0, static_cast<uint32_t>(status), 0));
}

}

bool files_init() {
    static constexpr char kPath[] = "/dev/net";
    return usr::ring_call(g_ring, usr::make_sqe(abi::OpCode::kServe, 0, reinterpret_cast<uintptr_t>(kPath), sizeof(kPath) - 1,
                                                abi::kServePrefix | abi::kServePoll, 0)) >= 0;
}

void files_message(abi::IpcMsg& msg) {
    if (msg.op == static_cast<uint32_t>(abi::OpCode::kPoll)) return g_polled.add(g_ring, msg, events_of(0, msg.fid));
    if (msg.op == static_cast<uint32_t>(abi::OpCode::kClose)) { // nobody waits for this file any more
        size_t k = 0;
        for (size_t i = 0; i < g_waiting.size(); ++i) if (g_waiting[i].msg.fid != msg.fid) g_waiting[k++] = g_waiting[i];
        while (g_waiting.size() > k) g_waiting.pop();
        g_polled.closed(msg);
    }
    Request r{msg, 0, 0, false};
    const int32_t status = handle(r);
    if (status != kPend && msg.op == static_cast<uint32_t>(abi::OpCode::kWrite) && msg.fid >> 24 == kSession) { // may be a key
        crypto::wipe(r.msg.data, sizeof(r.msg.data));
        crypto::wipe(msg.data, sizeof(msg.data));
    }
    if (status != kPend) answer(msg, status);
    else if (!g_waiting.push(r)) answer(msg, abi::kErrNoMem);
}

void files_retry() {
    size_t k = 0;
    const size_t n = g_waiting.size();
    for (size_t i = 0; i < n; ++i) {
        Request r = g_waiting[i];
        const int32_t status = handle(r);
        if (status == kPend) g_waiting[k++] = r;
        else answer(r.msg, status);
    }
    while (g_waiting.size() > k) g_waiting.pop();
    g_polled.update(g_ring, events_of);
}

void files_timers() {
    for (const Request& r : g_waiting) if (r.started) wake_at(r.until);
    for (uint32_t i = 0; i < g_tcp.size(); ++i) { // accepted, but never opened
        TcpDir* d = g_tcp[i];
        if (!d || d->in_use || d->any_open()) continue;
        if (g_now - d->accepted >= kUnopenedMs) close_tcp(i);
        else wake_at(d->accepted + kUnopenedMs);
    }
}

} // namespace net
