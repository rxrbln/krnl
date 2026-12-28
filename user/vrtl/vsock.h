// vrtl: the connections of a guest's vsock, which lead to TCP sockets and pipes of the host
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "publish.h"
#include "virtio.h"

#include "common/byte_queue.h"

#include <memory>
#include <unordered_map>
#include <vector>

namespace vrtl {

// One thread at a time uses it.
class Vsock {
public:
    static constexpr uint32_t kGuest = 3; // its CID

    ~Vsock();

    // The guest reaches the TCP port of the same number at 127.0.0.1, if that is allowed.
    void allow_connections() { _connects = true; }
    // Connections to a TCP port of the host go to one of the guest.
    bool publish(PublishedPort port);
    // The next connection of the guest to this port has these instead, which are closed at its end.
    void serve(uint32_t port, int in, int out) { _services.push_back({port, in, out}); }

    // A packet of the guest
    void input(const hw::VirtioVsockHdr& h, const Chain& chain);
    // The next packet for the guest; returns its size, or 0 if there is none.
    size_t output(Chain& chain);
    bool has_output() const;
    void reset();

    void add_fds(usr::Vec<pollfd>& fds);
    void service(const pollfd* fds);

private:
    static constexpr uint32_t kBuffer = 256 * 1024; // of data for the host, for each connection
    static constexpr size_t kMaxConnections = 256, kMaxRefused = 256;

    struct Service {
        uint32_t port;
        int in, out;
    };
    struct Connection {
        ~Connection();
        size_t credit() const {
            const uint32_t inflight = sent - peer_forwarded;
            return peer_buffer > inflight ? peer_buffer - inflight : 0u;
        }
        bool reads() const { return state == kOpen && in >= 0 && !readable && credit(); }

        uint32_t guest_port, host_port;
        int in = -1, out = -1; // the same for a socket
        enum : uint8_t { kConnecting, kAsked, kOpen, kDone } state;
        bool readable = false, guest_sends = true, guest_receives = true;
        uint16_t reply = 0;           // operation to send: a request, response or reset
        bool shuts = false, tells = false; // so does the end of the host's data, and the state of the buffer
        uint32_t peer_buffer = 0, peer_forwarded = 0, sent = 0;
        uint32_t forwarded = 0, told = 0;
        usr::ByteQueue data = {}; // for the host
    };

    static uint64_t conn_key(uint32_t guest_port, uint32_t host_port) { return static_cast<uint64_t>(guest_port) << 32 | host_port; }
    Connection* find(uint32_t guest_port, uint32_t host_port);
    void add_connection(std::unique_ptr<Connection> c);
    void reap_done();
    void refuse(const hw::VirtioVsockHdr& h);
    void connect(const hw::VirtioVsockHdr& h);
    void end(Connection& c); // with a reset for the guest
    void drain(Connection& c);
    void close_out(Connection& c);
    size_t put(Chain& chain, Connection& c, uint16_t op, uint32_t flags = 0);
    size_t put_data(Chain& chain, Connection& c);
    static size_t put_header(Chain& chain, uint32_t guest_port, uint32_t host_port, uint16_t op, uint32_t flags, uint32_t size, uint32_t forwarded);

    bool _connects = false;
    std::vector<PublishedPort> _ports;
    std::vector<Service> _services;
    std::vector<std::unique_ptr<Connection>> _connections;
    std::unordered_map<uint64_t, Connection*> _conn_map;
    std::vector<hw::VirtioVsockHdr> _refused; // packets without a connection
    uint32_t _next_port = 0x10000;
};

} // namespace vrtl
