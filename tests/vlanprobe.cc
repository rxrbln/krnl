// POSIX datagrams across the test VLAN to the Linux echo peer.
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#include <arpa/inet.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>

static bool probe(int family, sockaddr* peer, socklen_t len) {
    const int fd = socket(family, SOCK_DGRAM, 0);
    char payload[3000]{};
    payload[0] = 'v';
    payload[sizeof(payload) - 1] = 'q';
    char reply[sizeof(payload)]{};
    sockaddr_storage src{};
    socklen_t n = sizeof(src);
    const bool ok = fd >= 0 &&
        sendto(fd, payload, sizeof(payload), 0, peer, len) == sizeof(payload) &&
        recvfrom(fd, reply, sizeof(reply), 0, reinterpret_cast<sockaddr*>(&src), &n) == sizeof(reply) &&
        !memcmp(payload, reply, sizeof(reply)) && n == len && !memcmp(&src, peer, n);
    close(fd);
    return ok;
}

extern "C" int main(int, char**) {
    sockaddr_in v4{AF_INET, htons(9101), {htonl(0xc0000202u)}, {}};
    if (!probe(AF_INET, reinterpret_cast<sockaddr*>(&v4), sizeof(v4))) return 1;
#ifdef INET6_ADDRSTRLEN
    sockaddr_in6 v6{AF_INET6, htons(9101), 0, {}, 0};
    if (inet_pton(AF_INET6, "2001:db8:1::2", &v6.sin6_addr) != 1 ||
        !probe(AF_INET6, reinterpret_cast<sockaddr*>(&v6), sizeof(v6))) return 2;
#endif
    puts("VLAN datagrams passed");
    return 0;
}
