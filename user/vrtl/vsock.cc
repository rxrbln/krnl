// vrtl: the connections of a guest's vsock, which lead to TCP sockets and pipes of the host
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "vsock.h"
#include "nat_packet.h"

#include "libc/errno.h"
#include "libc/fcntl.h"
#include "libc/unistd.h"

namespace vrtl {

using namespace hw;

Vsock::Connection::~Connection() {
    if (in >= 0) close(in);
    if (out >= 0 && out != in) close(out);
}

Vsock::~Vsock() {
    for (const PublishedPort& p : _ports)
        if (p.fd >= 0) close(p.fd);
    for (const Service& s : _services) {
        if (s.in >= 0) close(s.in);
        if (s.out >= 0 && s.out != s.in) close(s.out);
    }
}

bool Vsock::publish(PublishedPort port) {
    if (!port.open()) return false;
    _ports.push_back(port);
    return true;
}

Vsock::Connection* Vsock::find(uint32_t guest_port, uint32_t host_port) {
    const auto it = _conn_map.find(conn_key(guest_port, host_port));
    return it == _conn_map.end() ? nullptr : it->second;
}

void Vsock::add_connection(std::unique_ptr<Connection> c) {
    _conn_map[conn_key(c->guest_port, c->host_port)] = c.get();
    _connections.push_back(std::move(c));
}

void Vsock::refuse(const VirtioVsockHdr& h) {
    if (_refused.size() < kMaxRefused) _refused.push_back(h);
}

void Vsock::end(Connection& c) {
    c.state = Connection::kDone;
    c.reply = kVirtioVsockReset;
    c.readable = c.shuts = c.tells = false;
}

void Vsock::reap_done() {
    for (size_t i = 0; i < _connections.size();) {
        if (_connections[i]->state != Connection::kDone || _connections[i]->reply) {
            ++i;
            continue;
        }
        const uint64_t key = conn_key(_connections[i]->guest_port, _connections[i]->host_port);
        if (const auto it = _conn_map.find(key); it != _conn_map.end() && it->second == _connections[i].get()) _conn_map.erase(it);
        std::swap(_connections[i], _connections.back());
        _connections.pop_back();
    }
}

void Vsock::connect(const VirtioVsockHdr& h) {
    if (_connections.size() >= kMaxConnections) reap_done();
    if (_connections.size() >= kMaxConnections) return refuse(h);
    std::unique_ptr<Connection> c(new Connection{.guest_port = h.src_port, .host_port = h.dst_port, .state = Connection::kOpen, .reply = kVirtioVsockResponse});
    for (size_t i = 0; i < _services.size() && c->in < 0; ++i) {
        if (_services[i].port != h.dst_port) continue;
        c->in = _services[i].in, c->out = _services[i].out;
        _services.erase(_services.begin() + static_cast<ptrdiff_t>(i));
        const int in_fl = fcntl(c->in, F_GETFL, 0);
        if (in_fl >= 0) fcntl(c->in, F_SETFL, in_fl | O_NONBLOCK);
        if (c->out != c->in) {
            const int out_fl = fcntl(c->out, F_GETFL, 0);
            if (out_fl >= 0) fcntl(c->out, F_SETFL, out_fl | O_NONBLOCK);
        }
    }
    if (c->in < 0) {
        bool allowed = _connects;
        for (const PublishedPort& p : _ports) allowed |= p.host == h.dst_port && (p.address == 0 || p.address == kLoopback);
        if (!allowed || !h.dst_port || h.dst_port > 0xFFFF) return refuse(h);
        c->in = c->out = socket(AF_INET, SOCK_STREAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
        const sockaddr_in a = address(kLoopback, static_cast<uint16_t>(h.dst_port));
        if (c->in < 0) return refuse(h);
        if (::connect(c->in, reinterpret_cast<const sockaddr*>(&a), sizeof(a)) != 0) {
            if (errno != EINPROGRESS) return refuse(h);
            c->state = Connection::kConnecting, c->reply = 0;
        }
    }
    c->peer_buffer = h.buf_alloc, c->peer_forwarded = h.fwd_cnt;
    add_connection(std::move(c));
}

void Vsock::close_out(Connection& c) {
    if (c.out == c.in) shutdown(c.out, SHUT_WR);
    else close(c.out);
    c.out = -1;
}

// Writes what the host takes.
void Vsock::drain(Connection& c) {
    while (c.data.size() && c.out >= 0) {
        ssize_t n;
        do {
            n = write(c.out, c.data.data(), c.data.size());
        } while (n < 0 && errno == EINTR);
        if (n <= 0) {
            if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) return;
            return end(c);
        }
        c.data.consume(static_cast<size_t>(n));
        c.forwarded += static_cast<uint32_t>(n);
    }
    c.tells |= c.forwarded - c.told >= kBuffer / 4u;
    if (!c.guest_sends && !c.guest_receives) end(c);
    else if (!c.guest_sends && c.out >= 0) close_out(c);
}

void Vsock::input(const VirtioVsockHdr& h, const Chain& chain) {
    Connection* c = find(h.src_port, h.dst_port);
    if (h.src_cid != kGuest || h.dst_cid != kVirtioVsockHostCid || h.type != kVirtioVsockStream || !c || c->state == Connection::kDone) {
        if (h.op == kVirtioVsockReset) return;
        if (h.op == kVirtioVsockRequest && !c && h.src_cid == kGuest && h.dst_cid == kVirtioVsockHostCid && h.type == kVirtioVsockStream) return connect(h);
        refuse(h);
        return;
    }
    if (h.op == kVirtioVsockReset) {
        c->state = Connection::kDone, c->reply = 0;
        c->readable = c->shuts = c->tells = false;
        return;
    }
    c->peer_buffer = h.buf_alloc, c->peer_forwarded = h.fwd_cnt;
    if (c->sent - c->peer_forwarded > c->peer_buffer) return end(*c);
    switch (h.op) {
    case kVirtioVsockResponse:
        if (c->state != Connection::kAsked) return end(*c);
        c->state = Connection::kOpen;
        return;
    case kVirtioVsockShutdown:
        if (h.flags & kVirtioVsockNoReceive) c->guest_receives = false;
        if (h.flags & kVirtioVsockNoSend) c->guest_sends = false;
        return drain(*c);
    case kVirtioVsockData:
        if (c->state != Connection::kOpen || !c->guest_sends || h.len > chain.readable() - sizeof(h) || h.len > kBuffer || c->data.size() > kBuffer - h.len) return end(*c);
        if (!chain.each(false, sizeof(h), h.len, [&](const uint8_t* p, size_t n) { return c->data.append(p, n); })) return end(*c);
        return drain(*c);
    case kVirtioVsockCreditRequest: c->tells = true; return;
    case kVirtioVsockCreditUpdate: return;
    default: return end(*c);
    }
}

size_t Vsock::put_header(Chain& chain, uint32_t guest_port, uint32_t host_port, uint16_t op, uint32_t flags, uint32_t size, uint32_t forwarded) {
    chain.put(0, VirtioVsockHdr{kVirtioVsockHostCid, kGuest, host_port, guest_port, size, kVirtioVsockStream, op, flags, kBuffer, forwarded});
    return sizeof(VirtioVsockHdr) + size;
}

size_t Vsock::put(Chain& chain, Connection& c, uint16_t op, uint32_t flags) {
    c.told = c.forwarded, c.tells = false;
    return put_header(chain, c.guest_port, c.host_port, op, flags, 0, c.forwarded);
}

size_t Vsock::put_data(Chain& chain, Connection& c) {
    if (chain.writable() <= sizeof(VirtioVsockHdr)) return 0;
    const size_t room = chain.writable() - sizeof(VirtioVsockHdr), credit = c.credit();
    size_t done = 0;
    bool ended = false;
    chain.each(true, sizeof(VirtioVsockHdr), room < credit ? room : credit, [&](uint8_t* p, size_t n) {
        ssize_t r;
        do {
            r = read(c.in, p, n);
        } while (r < 0 && errno == EINTR);
        if (r > 0) {
            done += static_cast<size_t>(r);
            if (static_cast<size_t>(r) < n) c.readable = false;
        } else {
            c.readable = false;
            ended = r == 0 || (errno != EAGAIN && errno != EWOULDBLOCK);
        }
        return r == static_cast<ssize_t>(n);
    });
    if (ended) {
        if (c.in != c.out) close(c.in);
        c.in = -1, c.shuts = true;
    }
    if (!done) return 0;
    c.sent += static_cast<uint32_t>(done);
    c.told = c.forwarded, c.tells = false;
    return put_header(chain, c.guest_port, c.host_port, kVirtioVsockData, 0, static_cast<uint32_t>(done), c.forwarded);
}

bool Vsock::has_output() const {
    if (!_refused.empty()) return true;
    for (const auto& c : _connections) {
        if (c->reply) return true;
        if (c->state != Connection::kDone && (c->shuts || c->tells || (c->readable && c->credit()))) return true;
    }
    return false;
}

size_t Vsock::output(Chain& chain) {
    if (chain.writable() < sizeof(VirtioVsockHdr)) return 0;
    if (!_refused.empty()) {
        const VirtioVsockHdr h = _refused.back();
        _refused.pop_back();
        return put_header(chain, h.src_port, h.dst_port, kVirtioVsockReset, 0, 0, 0);
    }
    for (size_t i = 0; i < _connections.size(); ++i) {
        Connection& c = *_connections[i];
        size_t n = 0;
        if (c.reply) {
            n = put(chain, c, c.reply);
            c.reply = 0;
        } else if (c.state != Connection::kDone) {
            if (c.readable && c.credit()) n = put_data(chain, c);
            if (!n && c.shuts) {
                c.shuts = false;
                // Nobody reads from a closed pipe either: with both flags the guest ends the connection.
                n = put(chain, c, kVirtioVsockShutdown, kVirtioVsockNoSend | (c.guest_sends ? 0u : kVirtioVsockNoReceive));
            } else if (!n && c.tells) {
                n = put(chain, c, kVirtioVsockCreditUpdate);
            }
        }
        if (!n) continue;
        std::swap(_connections[i], _connections.back()); // others are next
        return n;
    }
    return 0;
}

void Vsock::reset() {
    _conn_map.clear();
    _connections.clear();
    _refused.clear();
}

void Vsock::add_fds(usr::Vec<pollfd>& fds) {
    reap_done();
    for (const PublishedPort& p : _ports) fds.push({p.fd, POLLIN, 0});
    for (const auto& c : _connections) {
        const bool writes = c->state == Connection::kConnecting || c->data.size();
        fds.push({c->reads() ? c->in : -1, POLLIN, 0});
        fds.push({writes ? c->out : -1, POLLOUT, 0});
    }
}

// The connections are those of add_fds().
void Vsock::service(const pollfd* fds) {
    const pollfd* const listeners = fds;
    fds += _ports.size();
    for (const auto& c : _connections) {
        const bool readable = fds[0].revents, writable = fds[1].revents;
        fds += 2;
        if (c->state == Connection::kConnecting && writable) {
            int error = 0;
            socklen_t size = sizeof(error);
            if (getsockopt(c->out, SOL_SOCKET, SO_ERROR, &error, &size) != 0 || error) end(*c);
            else c->state = Connection::kOpen, c->reply = kVirtioVsockResponse;
        } else if (writable) {
            drain(*c);
        }
        if (c->state != Connection::kDone) c->readable |= readable;
    }
    for (size_t i = 0; i < _ports.size(); ++i) {
        uint32_t peer = 0;
        uint16_t peer_port = 0;
        for (int fd; listeners[i].revents && (fd = _ports[i].accept(peer, peer_port)) >= 0;) {
            if (_connections.size() >= kMaxConnections) {
                close(fd);
                continue;
            }
            do {
                if (++_next_port <= 0xFFFFu) _next_port = 0x10000u; // above those that services of the host have
            } while (find(_ports[i].guest, _next_port));
            add_connection(std::unique_ptr<Connection>(new Connection{.guest_port = _ports[i].guest, .host_port = _next_port, .in = fd, .out = fd, .state = Connection::kAsked, .reply = kVirtioVsockRequest}));
        }
    }
}

} // namespace vrtl
