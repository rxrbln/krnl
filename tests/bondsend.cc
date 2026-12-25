// UDP sender and TCP echo client for scripts/test-bond-linux.py
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#include "libc/netinet/in.h"
#include "libc/stdio.h"
#include "libc/sys/socket.h"
#include "libc/string.h"
#include "libc/unistd.h"

// A single connection for the entire fault sequence. The peer checks each byte.
static int echo(int fd, sockaddr_in dest) {
    dest.sin_port = htons(9100);
    if (connect(fd, reinterpret_cast<const sockaddr*>(&dest), sizeof(dest))) return 3;
    char buffer[4096];
    for (;;) {
        const ssize_t n = recv(fd, buffer, sizeof(buffer), 0);
        if (n < 0) return 4;
        if (!n) break;
        for (ssize_t off = 0; off < n;) {
            const ssize_t sent = send(fd, buffer + off, n - off, 0);
            if (sent <= 0) return 5;
            off += sent;
        }
    }
    close(fd);
    puts("echo complete");
    return 0;
}

extern "C" int main(int argc, char** argv) {
    const bool tcp = argc == 2 && !strcmp(argv[1], "tcp");
    const int fd = socket(AF_INET, tcp ? SOCK_STREAM : SOCK_DGRAM, 0);
    if (fd < 0) return 1;
    sockaddr_in dest{};
    dest.sin_family = AF_INET;
    dest.sin_addr.s_addr = htonl(0xc0000202u);
    if (tcp) return echo(fd, dest);
    if (argc == 2 && !strcmp(argv[1], "udp")) {
        dest.sin_port = htons(9101);
        const char probe[] = "udp probe";
        if (sendto(fd, probe, sizeof(probe), 0, reinterpret_cast<const sockaddr*>(&dest), sizeof(dest)) != sizeof(probe)) return 6;
        sockaddr_in src{};
        socklen_t size = sizeof(src);
        char reply[32]{};
        if (recvfrom(fd, reply, sizeof(reply), 0, reinterpret_cast<sockaddr*>(&src), &size) != sizeof(probe) ||
            src.sin_addr.s_addr != dest.sin_addr.s_addr || src.sin_port != dest.sin_port ||
            memcmp(reply, probe, sizeof(probe))) return 7;
        close(fd);
        puts("datagram complete");
        return 0;
    }
    uint32_t payload[750]{};
    const bool mixed = argc > 1;
    for (unsigned i = 0; i < (mixed ? 128u : 12000u); ++i) {
        dest.sin_port = htons(9000 + i % 16);
        payload[0] = htonl(i);
        const int len = mixed && (i / 16) % 2 ? 3000 : 1400;
        if (sendto(fd, payload, len, 0, reinterpret_cast<const sockaddr*>(&dest), sizeof(dest)) != len) return 2;
        if (mixed) usleep(2000);
    }
    close(fd);
    puts("sent");
    return 0;
}
