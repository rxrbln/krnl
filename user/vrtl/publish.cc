// vrtl: ports of the host that lead to the guest
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "publish.h"
#include "nat_packet.h"

#include "libc/errno.h"
#include "libc/stdio.h"
#include "libc/stdlib.h"
#include "libc/string.h"

namespace vrtl {

bool PublishedPort::parse(const char* text) {
    auto number = [&text](unsigned long max, char end, unsigned long& v) {
        char* after = nullptr;
        v = strtoul(text, &after, 10);
        if (after == text || v > max || (end && *after != end)) return false;
        text = after + (end ? 1 : 0);
        return true;
    };
    unsigned long v = 0;
    if (strchr(text, '.')) {
        for (int i = 0; i < 4; ++i) {
            if (!number(255, i < 3 ? '.' : ':', v)) return false;
            address = address << 8 | static_cast<uint32_t>(v);
        }
    }
    unsigned long inner = 0;
    if (!number(0xFFFF, ':', v) || !number(0xFFFF, 0, inner) || !v || !inner) return false;
    host = static_cast<uint16_t>(v), guest = static_cast<uint16_t>(inner);
    udp = !strcmp(text, "/udp");
    return udp || !*text || !strcmp(text, "/tcp");
}

bool PublishedPort::open() {
    fd = socket(AF_INET, (udp ? SOCK_DGRAM : SOCK_STREAM) | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
    if (fd >= 0) {
        const int one = 1;
        (void)setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
    }
    const sockaddr_in a = vrtl::address(address, host);
    if (fd >= 0 && bind(fd, reinterpret_cast<const sockaddr*>(&a), sizeof(a)) == 0 && (udp || listen(fd, 64) == 0)) return true;
    const int err = errno;
    if (fd >= 0) close(fd), fd = -1;
    fprintf(stderr, "vrtl: cannot use port %u of the host: %s\n", host, strerror(err));
    return false;
}

int PublishedPort::accept(uint32_t& peer, uint16_t& peer_port) const {
    sockaddr_in from{};
    socklen_t size = sizeof(from);
    const int connection = accept4(fd, reinterpret_cast<sockaddr*>(&from), &size, SOCK_NONBLOCK | SOCK_CLOEXEC);
    peer = be32_to_cpu(from.sin_addr.s_addr), peer_port = be16_to_cpu(from.sin_port);
    return connection;
}

} // namespace vrtl
