// Standard POSIX network host database declarations
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <netinet/in.h>

#ifdef __cplusplus
extern "C" {
#endif

struct hostent {
    char*  h_name;
    char** h_aliases;
    int    h_addrtype;
    int    h_length;
    char** h_addr_list;
};
#define h_addr h_addr_list[0]

extern int h_errno;

struct hostent* gethostbyname(const char* name);
struct hostent* gethostbyaddr(const void* addr, socklen_t len, int type);

struct addrinfo {
    int              ai_flags;
    int              ai_family;
    int              ai_socktype;
    int              ai_protocol;
    socklen_t        ai_addrlen;
    struct sockaddr* ai_addr;
    char*            ai_canonname;
    struct addrinfo* ai_next;
};

#define AI_PASSIVE     0x0001
#define AI_CANONNAME   0x0002
#define AI_NUMERICHOST 0x0004
#define AI_NUMERICSERV 0x0400

#define EAI_AGAIN      -3
#define EAI_BADFLAGS   -1
#define EAI_FAIL       -4
#define EAI_FAMILY     -6
#define EAI_MEMORY     -10
#define EAI_NONAME     -2
#define EAI_SERVICE    -8
#define EAI_SOCKTYPE   -7
#define EAI_SYSTEM     -11

#define NI_MAXHOST     1025
#define NI_MAXSERV     32
#define NI_NUMERICHOST 0x01
#define NI_NUMERICSERV 0x02
#define NI_NAMEREQD    0x08

int         getaddrinfo(const char* node, const char* service,
                        const struct addrinfo* hints, struct addrinfo** res);
void        freeaddrinfo(struct addrinfo* res);
const char* gai_strerror(int errcode);
int         getnameinfo(const struct sockaddr* sa, socklen_t salen,
                        char* host, socklen_t hostlen,
                        char* serv, socklen_t servlen, int flags);

#ifdef __cplusplus
}
#endif
