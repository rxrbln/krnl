// Minimal POSIX BSD socket types and function declarations
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stddef.h>
#include <stdint.h>
#include "libc/unistd.h"
#include "libc/sys/uio.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef uint32_t socklen_t;
typedef uint16_t sa_family_t;

#define AF_UNSPEC   0
#define AF_UNIX     1
#define AF_LOCAL    AF_UNIX
#define AF_INET     2
#define AF_INET6    10
#define PF_INET     AF_INET
#define PF_INET6    AF_INET6

#define SOCK_STREAM 1
#define SOCK_DGRAM  2
#define SOCK_NONBLOCK 0x40
#define SOCK_CLOEXEC  0x100

#define SOL_SOCKET   1
#define SO_REUSEADDR 2
#define SO_ERROR     4
#define SO_BROADCAST 6
#define SO_RCVBUF    8
#define SO_SNDBUF    7
#define SO_RCVTIMEO  20
#define SO_SNDTIMEO  21

#define MSG_PEEK     0x02
#define MSG_TRUNC    0x20
#define MSG_DONTWAIT 0x40
#define MSG_NOSIGNAL 0x4000

#define SHUT_RD   0
#define SHUT_WR   1
#define SHUT_RDWR 2

struct sockaddr {
    uint16_t sa_family;
    char     sa_data[14];
};

struct sockaddr_storage {
    uint16_t ss_family;
    char     __ss_pad[122];
    uint32_t __ss_align;
};

struct in_addr {
    uint32_t s_addr; // network byte order (big-endian IPv4)
};

struct sockaddr_in {
    uint16_t       sin_family;
    uint16_t       sin_port; // network byte order
    struct in_addr sin_addr;
    uint8_t        sin_zero[8];
};

struct msghdr {
    void* msg_name;
    socklen_t msg_namelen;
    struct iovec* msg_iov;
    int msg_iovlen;
    void* msg_control;
    socklen_t msg_controllen;
    int msg_flags;
};

ssize_t sendmsg(int sockfd, const struct msghdr* msg, int flags);
ssize_t recvmsg(int sockfd, struct msghdr* msg, int flags);
int     socket(int domain, int type, int protocol);
int     bind(int sockfd, const struct sockaddr* addr, socklen_t addrlen);
int     listen(int sockfd, int backlog);
int     accept(int sockfd, struct sockaddr* addr, socklen_t* addrlen);
int     accept4(int sockfd, struct sockaddr* addr, socklen_t* addrlen, int flags); // SOCK_CLOEXEC, SOCK_NONBLOCK
int     connect(int sockfd, const struct sockaddr* addr, socklen_t addrlen);
ssize_t send(int sockfd, const void* buf, size_t len, int flags);
ssize_t recv(int sockfd, void* buf, size_t len, int flags);
ssize_t sendto(int sockfd, const void* buf, size_t len, int flags,
               const struct sockaddr* dest_addr, socklen_t addrlen);
ssize_t recvfrom(int sockfd, void* buf, size_t len, int flags,
                 struct sockaddr* src_addr, socklen_t* addrlen);
int     getsockname(int sockfd, struct sockaddr* addr, socklen_t* addrlen);
int     getpeername(int sockfd, struct sockaddr* addr, socklen_t* addrlen);
int     setsockopt(int sockfd, int level, int optname, const void* optval, socklen_t optlen);
int     getsockopt(int sockfd, int level, int optname, void* optval, socklen_t* optlen);
int     shutdown(int sockfd, int how);
int     dns_resolve(const char* host, uint32_t* ipv4_be_out);

#ifdef __cplusplus
}
#endif
