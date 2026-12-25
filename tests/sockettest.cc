// POSIX scatter/gather and family isolation on loopback
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include <arpa/inet.h>
#include <errno.h>
#include <ifaddrs.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>

#define CHECK(expr) do { if (!(expr)) { printf("line %d: %s (errno %d)\n", __LINE__, #expr, errno); return 1; } } while (0)

extern "C" int main(int, char**) {
    in6_addr ip{};
    char text[INET6_ADDRSTRLEN];
    CHECK(inet_pton(AF_INET6, "2001:0db8::1234:0:1", &ip) == 1);
    CHECK(inet_ntop(AF_INET6, &ip, text, sizeof(text)) && !strcmp(text, "2001:db8::1234:0:1"));
    CHECK(!inet_ntop(AF_INET6, &ip, text, 4) && errno == ENOSPC);
    CHECK(inet_pton(AF_INET6, "::ffff:192.0.2.1", &ip) == 1 && ip.s6_addr[15] == 1);
    CHECK(!inet_pton(AF_INET6, "1::2::3", &ip));
    CHECK(!inet_pton(AF_INET6, "1:2:3:4:5:6:7:8::", &ip));

    ifaddrs* list = nullptr;
    CHECK(!getifaddrs(&list));
    bool loopback = false;
    for (auto* i = list; i; i = i->ifa_next) {
        if (i->ifa_addr->sa_family != AF_INET6) continue;
        const auto* local = reinterpret_cast<const sockaddr_in6*>(i->ifa_addr);
        if (memcmp(&local->sin6_addr, &in6addr_loopback, 16)) continue;
        CHECK(i->ifa_netmask->sa_family == AF_INET6 && !i->ifa_broadaddr);
        loopback = true;
    }
    freeifaddrs(list);
    CHECK(loopback);
    sockaddr_in6 addr{AF_INET6, htons(19001), 0, in6addr_any, 0};
    sockaddr_in v4{AF_INET, addr.sin6_port, {}, {}};
    auto* dest = reinterpret_cast<sockaddr*>(&addr);
    auto* dest4 = reinterpret_cast<sockaddr*>(&v4);
    const int udp = socket(AF_INET6, SOCK_DGRAM, IPPROTO_UDP);
    const int udp4 = socket(AF_INET, SOCK_DGRAM, 0);
    int only = 0;
    socklen_t optlen = sizeof(only);
    CHECK(!getsockopt(udp, IPPROTO_IPV6, IPV6_V6ONLY, &only, &optlen) && only == 1);
    CHECK(!bind(udp, dest, sizeof(addr)));
    CHECK(!bind(udp4, dest4, sizeof(v4)));
    const int listener = socket(AF_INET6, SOCK_STREAM, 0);
    const int listener4 = socket(AF_INET, SOCK_STREAM, 0);
    CHECK(!bind(listener, dest, sizeof(addr)) && !listen(listener, 1));
    CHECK(!bind(listener4, dest4, sizeof(v4)) && !listen(listener4, 1));
    addr.sin6_addr = in6addr_loopback;
    v4.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    const int sender = socket(AF_INET6, SOCK_DGRAM, 0);
    CHECK(connect(sender, dest4, sizeof(v4)) < 0 && errno == EAFNOSUPPORT);
    CHECK(connect(sender, dest, sizeof(addr)-1) < 0 && errno == EINVAL);
    char a[] = "ab", b[] = "cdef";
    iovec out[] = {{a, 2}, {nullptr, 0}, {b, 4}};
    msghdr tx{dest, sizeof(addr), out, 3, nullptr, 0, 0};
    char buf[8]{};
    iovec in[] = {{buf, 1}, {buf+1, 3}};
    sockaddr_in6 src{};
    auto* source = reinterpret_cast<sockaddr*>(&src);
    msghdr rx{source, sizeof(src), in, 2, nullptr, 0, 0};
    CHECK(recvmsg(udp, &rx, MSG_DONTWAIT) < 0 && errno == EAGAIN);
    CHECK(sendmsg(sender, &tx, 0) == 6);
    CHECK(recvmsg(udp, &rx, 0) == 4 && rx.msg_flags == MSG_TRUNC && !memcmp(buf, "abcd", 4));
    CHECK(rx.msg_namelen == sizeof(src) && src.sin6_family == AF_INET6 && src.sin6_port);
    CHECK(!memcmp(&src.sin6_addr, &in6addr_loopback, 16));
    CHECK(!connect(sender, dest, sizeof(addr)));
    tx.msg_name = nullptr;
    CHECK(sendmsg(sender, &tx, 0) == 6 && recvmsg(udp, &rx, MSG_TRUNC) == 6);
    CHECK(sendto(udp, a, 2, 0, source, sizeof(src)) == 2);
    CHECK(recv(sender, buf, sizeof(buf), 0) == 2 && !memcmp(buf, a, 2));
    CHECK(send(sender, nullptr, 0, 0) == 0 && recvmsg(udp, &rx, 0) == 0 && !rx.msg_flags);
    CHECK(sendto(udp4, b, 4, 0, dest4, sizeof(v4)) == 4);
    CHECK(recvmsg(udp4, &rx, 0) == 4 && rx.msg_namelen == sizeof(v4) && !memcmp(buf, b, 4));
    CHECK(sendto(sender, a, 2, 0, dest, sizeof(addr)) == 2);
    socklen_t shortlen = sizeof(sa_family_t);
    CHECK(recvfrom(udp, buf, sizeof(buf), 0, source, &shortlen) == 2);
    CHECK(shortlen == sizeof(src) && src.sin6_family == AF_INET6);
    out[2].iov_len = SSIZE_MAX;
    CHECK(sendmsg(sender, &tx, 0) < 0 && errno == EMSGSIZE);
    out[2].iov_len = 4;
    tx.msg_iovlen = IOV_MAX + 1;
    CHECK(sendmsg(sender, &tx, 0) < 0 && errno == EMSGSIZE);
    tx.msg_iovlen = 3;
    tx.msg_controllen = 1;
    CHECK(sendmsg(sender, &tx, 0) < 0 && errno == EOPNOTSUPP);
    tx.msg_controllen = 0;
    puts("UDP passed");
    const int client = socket(AF_INET6, SOCK_STREAM, IPPROTO_TCP);
    sockaddr_in6 bound = addr;
    bound.sin6_port = htons(19002);
    CHECK(!bind(client, reinterpret_cast<sockaddr*>(&bound), sizeof(bound)));
    CHECK(!connect(client, dest, sizeof(addr)));
    socklen_t len = sizeof(src);
    const int child = accept(listener, source, &len);
    CHECK(child >= 0 && len == sizeof(src) && src.sin6_family == AF_INET6 && src.sin6_port == bound.sin6_port);
    CHECK(!memcmp(&src.sin6_addr, &in6addr_loopback, 16));
    CHECK(!getsockname(child, source, &len) && src.sin6_port == addr.sin6_port);
    CHECK(!getpeername(client, source, &len) && !memcmp(&src, &addr, sizeof(src)));
    CHECK(sendmsg(client, &tx, 0) == 6);
    in[1].iov_len = 5;
    CHECK(recvmsg(child, &rx, 0) == 6 && !rx.msg_flags && !memcmp(buf, "abcdef", 6));
    const int client4 = socket(AF_INET, SOCK_STREAM, 0);
    CHECK(!connect(client4, dest4, sizeof(v4)));
    const int child4 = accept(listener4, source, &len);
    CHECK(child4 >= 0 && len == sizeof(v4) && source->sa_family == AF_INET);
    CHECK(sendmsg(client4, &tx, 0) == 6 && recv(child4, buf, sizeof(buf), 0) == 6);
    CHECK(!memcmp(buf, "abcdef", 6));
    close(child4);
    close(client4);
    close(child);
    close(client);
    close(listener4);
    close(listener);
    close(sender);
    close(udp4);
    close(udp);
    puts("sockettest passed");
    return 0;
}
