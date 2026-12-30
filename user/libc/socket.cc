// BSD sockets and interface addresses over the /net file tree
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "libc/sys/socket.h"
#include "libc/errno.h"
#include "libc/arpa/inet.h"
#include "libc/fcntl.h"
#include "libc/ifaddrs.h"
#include "libc/net/if.h"
#include "libc/netinet/in.h"
#include "libc/poll.h"
#include "libc/stdio.h"
#include "libc/stdlib.h"
#include "libc/string.h"
#include "libc/unistd.h"
#include "abi/endian.h"
#include "../common/ring_client.h"
#include "internal.h"

namespace {
struct Endpoint {
    sa_family_t family;
    uint16_t port;
    uint8_t ip[16];

    size_t bytes() const { return family == AF_INET ? 4u : 16u; }
    void pack(char* p) const {
        memcpy(p, ip, bytes());
        memcpy(p + bytes(), &port, 2);
    }
    void unpack(const char* p) {
        memcpy(ip, p, bytes());
        memcpy(&port, p + bytes(), 2);
    }
};
}

struct krnl_libc::Sock {
    bool udp, connecting;
    uint32_t id; // of the TCP conversation
    enum : uint8_t { kIdle, kListening, kOpen } state; // what fd refers to: a TCP clone, listen or data file
    int error;
    Endpoint local, peer;
};

namespace {

using krnl_libc::ring;
using krnl_libc::Sock;

constexpr uint32_t kShmSize = 69632; // holds the largest IPv6 UDP record (20 + 65527)
__thread uint32_t t_shm;
__thread char* t_buf;

bool shm() {
    if (t_buf) return true;
    const int32_t id = usr::ring_call(ring(), usr::make_sqe(abi::OpCode::kShmCreate, 0, 0, kShmSize, 0, 0));
    if (id <= 0) return false;
    t_buf = reinterpret_cast<char*>(usr::shm_map(ring(), static_cast<uint32_t>(id), kShmSize));
    if (!t_buf) {
        usr::shm_unmap(ring(), static_cast<uint32_t>(id));
        return false;
    }
    t_shm = static_cast<uint32_t>(id);
    return true;
}

int fail(int e) {
    errno = e;
    return -1;
}

int fail_status(int32_t status) {
    switch (status) {
    case abi::kErrInval: return fail(EINVAL);
    case abi::kErrNoEnt: return fail(ENETUNREACH);
    case abi::kErrBadFd: return fail(EBADF);
    case abi::kErrPerm: return fail(EACCES);
    case abi::kErrNoMem: return fail(ENOBUFS);
    case abi::kErrWouldBlock: return fail(EAGAIN);
    case abi::kErrReset: return fail(ECONNRESET);
    case abi::kErrExists: return fail(EADDRINUSE);
    case abi::kErrBusy: return fail(EISCONN);
    case abi::kErrTimedOut: return fail(ETIMEDOUT);
    default: return fail(EIO);
    }
}

// The socket of a descriptor for the time of a call
class SockRef {
    krnl_libc::FileRef file_;

public:
    const int fd;
    explicit SockRef(int d) : file_(d), fd(d) {
        if (!*this) errno = EBADF;
    }
    explicit operator bool() const { return file_ && file_->sock; }
    Sock* operator->() const { return file_->sock; }
    Sock& operator*() const { return *file_->sock; }
};

Sock* new_sock(sa_family_t family) {
    auto* s = static_cast<Sock*>(calloc(1, sizeof(Sock)));
    if (!s) return nullptr;
    s->local.family = s->peer.family = family;
    return s;
}

int drop_sock(Sock* s, int fd, int e) {
    free(s);
    if (fd >= 0) close(fd);
    return fail(e);
}

void close_fd(int& fd) {
    if (fd >= 0) close(fd);
    fd = -1;
}

// One transfer through the shared buffer; with `nonblock`, or on a non-blocking file, kErrWouldBlock instead of waiting.
int32_t transfer(abi::OpCode op, int fd, size_t len, bool nonblock = false) {
    abi::Sqe q = usr::make_sqe(op, static_cast<uint32_t>(fd), 0, static_cast<uint32_t>(len), 0, 0);
    q.flags = abi::kSqeFlagShm | abi::kSqeFlagWaitReply | (nonblock ? abi::kSqeFlagNonBlock : 0);
    q.aux[0] = t_shm;
    return krnl_libc::file_call(q);
}

// The descriptor flags of socket() and accept4() as those of open()
constexpr int kSockFlags = SOCK_NONBLOCK | SOCK_CLOEXEC;
static_assert(SOCK_NONBLOCK == O_NONBLOCK && SOCK_CLOEXEC == O_CLOEXEC);

bool is_nonblock(int fd) {
    const int32_t status = krnl_libc::file_status(fd, abi::kStatusGet);
    return status >= 0 && (static_cast<uint32_t>(status) & abi::kStatusNonBlock);
}

int open_leaf(const Sock& s, const char* leaf, int flags) {
    char path[40];
    snprintf(path, sizeof(path), "/dev/net/tcp/%u/%s", s.id, leaf);
    return open(path, flags);
}

// The socket's descriptor moves on to another file of its conversation.
bool switch_to(const SockRef& s, const char* leaf, int flags, decltype(Sock::state) state) {
    const bool nonblock = is_nonblock(s.fd);
    const int by = open_leaf(*s, leaf, flags | O_CLOEXEC);
    if (by < 0 || !krnl_libc::replace_fd(s.fd, by)) return fail(EMFILE), false;
    if (nonblock) (void)krnl_libc::file_status(s.fd, abi::kStatusSet | abi::kStatusNonBlock);
    s->state = state;
    return true;
}

int32_t command(const Sock& s, const char* cmd, bool nonblock = false) {
    int fd = open_leaf(s, "ctl", O_WRONLY | O_CLOEXEC);
    if (fd < 0) return abi::kErrNoMem;
    if (!shm()) { close_fd(fd); return abi::kErrNoMem; }
    const size_t n = strlen(cmd);
    if (n > kShmSize) { close_fd(fd); return abi::kErrInval; }
    memcpy(t_buf, cmd, n);
    const int32_t r = transfer(abi::OpCode::kWrite, fd, n, nonblock);
    close_fd(fd);
    return r;
}

bool read_leaf(const Sock& s, const char* leaf, char* text, size_t cap, bool nonblock = false) {
    if (!text || cap == 0) return false;
    int fd = open_leaf(s, leaf, O_RDONLY | O_CLOEXEC);
    if (fd < 0) return false;
    if (!shm()) { close_fd(fd); return false; }
    const int32_t n = transfer(abi::OpCode::kRead, fd, cap - 1, nonblock);
    close_fd(fd);
    if (n <= 0) return false;
    size_t got = static_cast<size_t>(n);
    if (got >= cap) got = cap - 1;
    memcpy(text, t_buf, got);
    text[got] = '\0';
    return true;
}

const char* format(const Endpoint& a, char* out, size_t cap) {
    char ip[INET6_ADDRSTRLEN];
    inet_ntop(a.family, a.ip, ip, sizeof(ip));
    snprintf(out, cap, "%s!%u", ip, static_cast<unsigned>(ntohs(a.port)));
    return out;
}

bool parse(char* text, Endpoint* a) {
    char* sep = strchr(text, '!');
    if (!sep) return false;
    *sep++ = 0;
    if (inet_pton(a->family, text, a->ip) != 1) return false;
    a->port = htons(static_cast<uint16_t>(atoi(sep)));
    return true;
}

int give(const Endpoint& a, sockaddr* addr, socklen_t* len) {
    if (!addr || !len) return 0;
    const auto copy = [&](const auto& value) {
        memcpy(addr, &value, *len < sizeof(value) ? *len : sizeof(value));
        *len = sizeof(value);
    };
    if (a.family == AF_INET) {
        sockaddr_in v{AF_INET, a.port, {}, {}};
        memcpy(&v.sin_addr, a.ip, 4);
        copy(v);
    } else {
        sockaddr_in6 v{AF_INET6, a.port, 0, {}, 0};
        memcpy(&v.sin6_addr, a.ip, 16);
        copy(v);
    }
    return 0;
}

bool take(const sockaddr* addr, socklen_t len, Endpoint* a) {
    if (!addr || len < sizeof(sa_family_t)) return fail(EINVAL), false;
    sa_family_t family;
    memcpy(&family, addr, sizeof(family));
    if (family != a->family) return fail(EAFNOSUPPORT), false;
    if (family == AF_INET) {
        sockaddr_in v;
        if (len < sizeof(v)) return fail(EINVAL), false;
        memcpy(&v, addr, sizeof(v));
        memcpy(a->ip, &v.sin_addr, 4);
        a->port = v.sin_port;
    } else {
        sockaddr_in6 v;
        if (len < sizeof(v)) return fail(EINVAL), false;
        memcpy(&v, addr, sizeof(v));
        if (v.sin6_scope_id || v.sin6_flowinfo) return fail(EOPNOTSUPP), false;
        // net-srv uses the mapped prefix internally for IPv4.
        static constexpr uint8_t mapped[12] = {0,0,0,0,0,0,0,0,0,0,255,255};
        if (!memcmp(v.sin6_addr.s6_addr, mapped, sizeof(mapped))) return fail(EAFNOSUPPORT), false;
        memcpy(a->ip, &v.sin6_addr, 16);
        a->port = v.sin6_port;
    }
    return true;
}

// The outcome of a connect that was not waited for; false while it is open.
bool settled(Sock& s) {
    if (!s.connecting) return true;
    char text[32]{};
    const bool ok = read_leaf(s, "ctl", text, sizeof(text), true);
    if (ok && strncmp(text, "state=SYN_", 10) == 0) return false;
    s.connecting = false;
    if (ok && strncmp(text, "state=CLOSED", 12) == 0) s.error = ECONNREFUSED;
    return true;
}

// Walk the vectors without modifying them. TCP may accept only part of a chunk.
struct Vectors {
    const iovec* vec;
    int count;
    size_t offset = 0, length = 0;

    bool validate() {
        if (count < 0 || count > IOV_MAX) return fail(EMSGSIZE), false;
        if (count && !vec) return fail(EFAULT), false;
        for (int i = 0; i < count; ++i) {
            if (vec[i].iov_len > SSIZE_MAX - length) return fail(EMSGSIZE), false;
            if (vec[i].iov_len && !vec[i].iov_base) return fail(EFAULT), false;
            length += vec[i].iov_len;
        }
        return true;
    }

    void copy(char* p, size_t n, bool sending) {
        while (n) {
            const size_t left = vec->iov_len - offset;
            const size_t chunk = n < left ? n : left;
            if (chunk) {
                auto* data = static_cast<char*>(vec->iov_base) + offset;
                if (sending) memcpy(p, data, chunk);
                else memcpy(data, p, chunk);
                p += chunk;
                n -= chunk;
                offset += chunk;
            }
            if (offset == vec->iov_len) ++vec, offset = 0;
        }
    }
};
}

namespace krnl_libc {

void sock_release_buffer(bool unmap) {
    if (t_buf && unmap) usr::shm_unmap(ring(), t_shm);
    t_buf = nullptr;
}

} // namespace krnl_libc

extern "C" {

int socket(int domain, int type, int /*protocol*/) {
    if (domain != AF_INET && domain != AF_INET6) return fail(EAFNOSUPPORT);
    const int flags = type & kSockFlags;
    type &= ~kSockFlags;
    if (type != SOCK_STREAM && type != SOCK_DGRAM) return fail(EINVAL);
    if (!shm()) return fail(ENOMEM);
    Sock* const s = new_sock(static_cast<sa_family_t>(domain));
    if (!s) return fail(ENOMEM);
    s->udp = type == SOCK_DGRAM;
    const int fd = s->udp ? open(domain == AF_INET ? "/dev/net/udp/datagram" : "/dev/net/udp/datagram6", O_RDWR | flags) : open("/dev/net/tcp/clone", O_RDONLY | flags);
    if (fd < 0) return drop_sock(s, fd, EMFILE);
    if (s->udp) {
        s->state = Sock::kOpen;
    } else {
        const int32_t n = transfer(abi::OpCode::kRead, fd, 15);
        if (n <= 0) return drop_sock(s, fd, EMFILE);
        t_buf[n < 16 ? n : 15] = '\0';
        s->id = static_cast<uint32_t>(atoi(t_buf));
    }
    return krnl_libc::set_sock(fd, s) ? fd : drop_sock(nullptr, fd, ENOMEM);
}

int bind(int sockfd, const struct sockaddr* addr, socklen_t addrlen) {
    const SockRef s(sockfd);
    if (!s) return -1;
    Endpoint a = s->local;
    if (!take(addr, addrlen, &a)) return -1;
    if (s->udp) {
        if (!shm()) return fail(ENOMEM);
        a.pack(t_buf);
        const int32_t r = transfer(abi::OpCode::kWrite, s.fd, a.bytes() + 2);
        if (r < 0) return r == abi::kErrInval ? fail(EADDRNOTAVAIL) : fail_status(r);
    }
    s->local = a; // TCP takes the port with listen or connect
    return 0;
}

int listen(int sockfd, int /*backlog*/) {
    const SockRef s(sockfd);
    if (!s) return -1;
    if (s->udp) return fail(EOPNOTSUPP);
    if (s->state != Sock::kIdle) return s->state == Sock::kListening ? 0 : fail(EINVAL);
    char where[56], cmd[96];
    snprintf(cmd, sizeof(cmd), "announce %s single-family", format(s->local, where, sizeof(where)));
    const int32_t r = command(*s, cmd);
    if (r < 0) return r == abi::kErrInval ? fail(EADDRNOTAVAIL) : fail_status(r);
    return switch_to(s, "listen", O_RDONLY, Sock::kListening) ? 0 : -1;
}

int accept(int sockfd, struct sockaddr* addr, socklen_t* addrlen) { return accept4(sockfd, addr, addrlen, 0); }

int accept4(int sockfd, struct sockaddr* addr, socklen_t* addrlen, int flags) {
    if (flags & ~kSockFlags) return fail(EINVAL);
    const SockRef l(sockfd);
    if (!l) return -1;
    if (l->state != Sock::kListening || !shm()) return fail(EINVAL);
    int32_t n = 0;
    for (;;) {
        n = transfer(abi::OpCode::kRead, l.fd, 15);
        if (n > 0) break;
        if (n < 0) return fail_status(n);
        uint16_t events = 0; // nothing yet, or the socket does not listen any more
        (void)krnl_libc::wait_ready(l.fd, abi::kPollIn, &events);
        if (!(events & abi::kPollIn)) return fail(EINVAL);
    }
    t_buf[n < 16 ? n : 15] = '\0';
    const uint32_t id = static_cast<uint32_t>(atoi(t_buf));
    Sock* const s = new_sock(l->local.family);
    if (!s) return fail(ENOMEM);
    s->id = id;
    const int fd = open_leaf(*s, "data", O_RDWR | flags);
    if (fd < 0) return drop_sock(s, fd, EMFILE);
    s->state = Sock::kOpen;
    if (addr && addrlen) {
        char text[64];
        if (read_leaf(*s, "remote", text, sizeof(text))) (void)parse(text, &s->peer);
        give(s->peer, addr, addrlen);
    }
    return krnl_libc::set_sock(fd, s) ? fd : drop_sock(nullptr, fd, ENOMEM);
}

int connect(int sockfd, const struct sockaddr* addr, socklen_t addrlen) {
    const SockRef s(sockfd);
    if (!s) return -1;
    Endpoint a = s->local;
    if (!take(addr, addrlen, &a)) return -1;
    if (s->udp) {
        s->peer = a;
        return 0;
    }
    if (s->connecting) return settled(*s) ? (s->error ? fail(s->error) : 0) : fail(EINPROGRESS);
    if (s->state != Sock::kIdle) return fail(EISCONN);
    char where[56], local[INET6_ADDRSTRLEN], cmd[128];
    inet_ntop(s->local.family, s->local.ip, local, sizeof(local));
    snprintf(cmd, sizeof(cmd), "connect %s!%u local %s", format(a, where, sizeof(where)),
             static_cast<unsigned>(ntohs(s->local.port)), local);
    const bool nonblock = is_nonblock(s.fd);
    const int32_t r = command(*s, cmd, nonblock);
    if (r == abi::kErrInval) return fail(EADDRNOTAVAIL);
    if (r < 0) return r == abi::kErrReset ? fail(ECONNREFUSED) : fail_status(r);
    s->peer = a;
    if (!switch_to(s, "data", O_RDWR, Sock::kOpen)) return -1;
    s->connecting = nonblock;
    return nonblock ? fail(EINPROGRESS) : 0;
}

ssize_t sendmsg(int sockfd, const msghdr* msg, int flags) {
    const SockRef s(sockfd);
    if (!s) return -1;
    if (!msg) return fail(EFAULT);
    if (msg->msg_controllen || (flags & ~MSG_DONTWAIT)) return fail(EOPNOTSUPP);
    Vectors v{msg->msg_iov, msg->msg_iovlen};
    if (!v.validate()) return -1;
    if (!shm()) return fail(ENOMEM);
    const bool nonblock = flags & MSG_DONTWAIT;
    if (s->udp) {
        Endpoint to = s->peer;
        if (msg->msg_name && !take(static_cast<const sockaddr*>(msg->msg_name), msg->msg_namelen, &to)) return -1;
        if (!to.port) return fail(ENOTCONN);
        if (v.length > 65535u - 48u) return fail(EMSGSIZE);
        const size_t header = to.bytes() + 4;
        to.pack(t_buf);
        const uint16_t n = htons(static_cast<uint16_t>(v.length));
        memcpy(t_buf + header - 2, &n, 2);
        v.copy(t_buf + header, v.length, true);
        const int32_t r = transfer(abi::OpCode::kWrite, s.fd, header + v.length, nonblock);
        return r < 0 ? fail_status(r) : static_cast<ssize_t>(v.length);
    }
    if (s->state != Sock::kOpen) return fail(ENOTCONN);
    size_t done = 0;
    while (done < v.length) {
        const size_t n = v.length - done < kShmSize ? v.length - done : kShmSize;
        v.copy(t_buf, n, true);
        const int32_t r = transfer(abi::OpCode::kWrite, s.fd, n, nonblock);
        if (r < 0) return done ? static_cast<ssize_t>(done) : r == abi::kErrReset ? fail(EPIPE) : fail_status(r);
        done += static_cast<size_t>(r);
        if (static_cast<size_t>(r) < n) break;
    }
    return static_cast<ssize_t>(done);
}

ssize_t sendto(int sockfd, const void* buf, size_t len, int flags, const sockaddr* dest_addr, socklen_t addrlen) {
    iovec v{const_cast<void*>(buf), len};
    const msghdr msg{const_cast<sockaddr*>(dest_addr), addrlen, &v, 1, nullptr, 0, 0};
    return sendmsg(sockfd, &msg, flags);
}

ssize_t send(int sockfd, const void* buf, size_t len, int flags) { return sendto(sockfd, buf, len, flags, nullptr, 0); }

ssize_t recvmsg(int sockfd, msghdr* msg, int flags) {
    const SockRef s(sockfd);
    if (!s) return -1;
    if (!msg) return fail(EFAULT);
    if (flags & ~(MSG_DONTWAIT | MSG_TRUNC)) return fail(EOPNOTSUPP);
    if (!s->udp && (flags & MSG_TRUNC)) return fail(EOPNOTSUPP);
    Vectors v{msg->msg_iov, msg->msg_iovlen};
    if (!v.validate()) return -1;
    if (!shm()) return fail(ENOMEM);
    const bool nonblock = flags & MSG_DONTWAIT;
    Endpoint from = s->peer;
    size_t header = 0, available = 0;
    if (s->udp) {
        header = from.bytes() + 4;
        for (;;) {
            const int32_t r = transfer(abi::OpCode::kRead, s.fd, kShmSize, nonblock);
            if (r < 0) return fail_status(r);
            if (!r) {
                if (nonblock) return fail(EAGAIN);
                (void)krnl_libc::wait_ready(s.fd, abi::kPollIn);
                continue;
            }
            if (static_cast<size_t>(r) < header) return fail(EIO);
            from.unpack(t_buf);
            if (s->peer.port && (s->peer.port != from.port || memcmp(s->peer.ip, from.ip, from.bytes()))) continue;
            available = static_cast<size_t>(r) - header;
            break;
        }
    } else {
        if (s->state != Sock::kOpen) return fail(ENOTCONN);
        const size_t want = v.length < kShmSize ? v.length : kShmSize;
        const int32_t r = want ? transfer(abi::OpCode::kRead, s.fd, want, nonblock) : 0;
        if (r < 0 && r != abi::kErrReset) return fail_status(r);
        if (r > 0) available = static_cast<size_t>(r);
    }
    const size_t n = available < v.length ? available : v.length;
    v.copy(t_buf + header, n, false);
    msg->msg_flags = n < available ? MSG_TRUNC : 0;
    msg->msg_controllen = 0;
    if (msg->msg_name) give(from, static_cast<sockaddr*>(msg->msg_name), &msg->msg_namelen);
    else msg->msg_namelen = 0;
    return static_cast<ssize_t>(flags & MSG_TRUNC ? available : n);
}

ssize_t recvfrom(int sockfd, void* buf, size_t len, int flags, sockaddr* src_addr, socklen_t* addrlen) {
    iovec v{buf, len};
    msghdr msg{src_addr, src_addr && addrlen ? *addrlen : 0, &v, 1, nullptr, 0, 0};
    const ssize_t n = recvmsg(sockfd, &msg, flags);
    if (n >= 0 && src_addr && addrlen) *addrlen = msg.msg_namelen;
    return n;
}

ssize_t recv(int sockfd, void* buf, size_t len, int flags) { return recvfrom(sockfd, buf, len, flags, nullptr, nullptr); }

int getsockname(int sockfd, struct sockaddr* addr, socklen_t* addrlen) {
    const SockRef s(sockfd);
    if (!s) return -1;
    if (!shm()) return fail(ENOMEM);
    char text[64];
    if (!s->udp) {
        if (s->state != Sock::kIdle && read_leaf(*s, "local", text, sizeof(text))) (void)parse(text, &s->local);
    } else {
        const size_t size = s->local.bytes() + 2;
        const int32_t r = transfer(abi::OpCode::kRead, s.fd, size);
        if (r < 0) return fail_status(r);
        if (static_cast<size_t>(r) != size) return fail(EIO);
        s->local.unpack(t_buf);
    }
    return give(s->local, addr, addrlen);
}

int getpeername(int sockfd, struct sockaddr* addr, socklen_t* addrlen) {
    const SockRef s(sockfd);
    if (!s) return -1;
    if (!s->peer.port && !s->udp && s->state == Sock::kOpen) {
        char text[64];
        if (read_leaf(*s, "remote", text, sizeof(text))) (void)parse(text, &s->peer);
    }
    return s->peer.port ? give(s->peer, addr, addrlen) : fail(ENOTCONN);
}

int setsockopt(int sockfd, int level, int optname, const void* optval, socklen_t optlen) {
    const SockRef s(sockfd);
    if (!s) return -1;
    if (level == IPPROTO_IPV6 && optname == IPV6_V6ONLY) {
        if (s->local.family != AF_INET6 || !optval || optlen < sizeof(int)) return fail(EINVAL);
        int on;
        memcpy(&on, optval, sizeof(on));
        return on ? 0 : fail(EOPNOTSUPP);
    }
    if (level != SOL_SOCKET || optname != SO_BROADCAST || !s->udp) return 0; // the others change nothing here
    if (!optval || optlen < sizeof(int) || !shm()) return fail(EINVAL);
    int on;
    memcpy(&on, optval, sizeof(on));
    t_buf[0] = on != 0;
    const int32_t r = transfer(abi::OpCode::kWrite, s.fd, 1);
    return r < 0 ? fail_status(r) : 0;
}

int getsockopt(int sockfd, int level, int optname, void* optval, socklen_t* optlen) {
    const SockRef s(sockfd);
    if (!s) return -1;
    if (!optval || !optlen || *optlen < sizeof(int)) return fail(EINVAL);
    int v = 0;
    if (level == IPPROTO_IPV6 && optname == IPV6_V6ONLY) {
        if (s->local.family != AF_INET6) return fail(EINVAL);
        v = 1;
    } else if (level == SOL_SOCKET && optname == SO_ERROR) {
        (void)settled(*s);
        v = s->error;
        s->error = 0;
    }
    memcpy(optval, &v, sizeof(v));
    *optlen = sizeof(v);
    return 0;
}

int shutdown(int sockfd, int how) {
    const SockRef s(sockfd);
    if (!s) return -1;
    if (s->state != Sock::kOpen || s->udp) return fail(ENOTCONN);
    if (how == SHUT_RD) return 0;
    const int32_t r = command(*s, "shutdown");
    return r < 0 ? fail_status(r) : 0;
}

void freeifaddrs(struct ifaddrs* ifa) {
    while (ifa) {
        struct ifaddrs* next = ifa->ifa_next;
        free(ifa);
        ifa = next;
    }
}

int getifaddrs(struct ifaddrs** ifap) {
    struct Entry {
        struct ifaddrs ifa;
        union Address { sockaddr_in v4; sockaddr_in6 v6; } addr, mask;
        sockaddr_in broadcast;
        char name[IFNAMSIZ];
    };
    if (!ifap) return fail(EINVAL);
    *ifap = nullptr;
    int fd = open("/dev/net/interfaces", O_RDONLY);
    if (fd < 0) return -1;
    char* text = nullptr;
    size_t len = 0, cap = 0;
    for (;;) {
        if (len + 1024 > cap) {
            char* bigger = static_cast<char*>(realloc(text, cap += 4096));
            if (!bigger) break;
            text = bigger;
        }
        const ssize_t n = pread(fd, text + len, cap - len - 1, len);
        if (n <= 0) break;
        len += static_cast<size_t>(n);
    }
    close_fd(fd);
    if (!text) return fail(ENOMEM);
    text[len] = '\0';
    struct ifaddrs** tail = ifap;
    char name[IFNAMSIZ]{};
    unsigned flags = 0;
    // "eth0 wired … up link", then its addresses as "  inet 10.0.2.15/24 dhcp".
    for (char* line = text; *line;) {
        char* end = strchr(line, '\n');
        char* next = end ? end + 1 : line + strlen(line);
        if (end) *end = '\0';
        if (*line != ' ') {
            const size_t n = strcspn(line, " ");
            snprintf(name, sizeof(name), "%.*s", static_cast<int>(n), line);
            flags = strstr(line, " up ") ? IFF_UP : 0;
            if (!strstr(line, " no link")) flags |= IFF_RUNNING;
            flags |= strncmp(line + n, " loopback", 9) ? IFF_BROADCAST : IFF_LOOPBACK;
        } else if (!strncmp(line, "  inet ", 7) || !strncmp(line, "  inet6 ", 8)) {
            const bool v6 = line[6] == '6';
            char* ip = line + (v6 ? 8 : 7);
            char* slash = strchr(ip, '/');
            const int bits = slash ? atoi(slash + 1) : -1;
            if (slash) *slash = 0;
            auto* e = bits >= 0 && bits <= (v6 ? 128 : 32) ? static_cast<Entry*>(calloc(1, sizeof(Entry))) : nullptr;
            if (e) {
                if (v6) {
                    e->addr.v6.sin6_family = e->mask.v6.sin6_family = AF_INET6;
                    if (inet_pton(AF_INET6, ip, &e->addr.v6.sin6_addr) != 1) { free(e); line = next; continue; }
                    for (int i = 0; i < bits; ++i)
                        e->mask.v6.sin6_addr.s6_addr[i / 8] |= static_cast<uint8_t>(128u >> (i % 8));
                } else {
                    e->addr.v4.sin_family = e->mask.v4.sin_family = e->broadcast.sin_family = AF_INET;
                    if (inet_pton(AF_INET, ip, &e->addr.v4.sin_addr) != 1) { free(e); line = next; continue; }
                    const uint32_t mask = bits ? htonl(~0u << (32 - bits)) : 0;
                    e->mask.v4.sin_addr.s_addr = mask;
                    e->broadcast.sin_addr.s_addr = e->addr.v4.sin_addr.s_addr | ~mask;
                    if (flags & IFF_BROADCAST) e->ifa.ifa_broadaddr = reinterpret_cast<sockaddr*>(&e->broadcast);
                }
                memcpy(e->name, name, sizeof(name));
                e->ifa.ifa_name = e->name;
                e->ifa.ifa_flags = flags;
                e->ifa.ifa_addr = reinterpret_cast<struct sockaddr*>(&e->addr);
                e->ifa.ifa_netmask = reinterpret_cast<struct sockaddr*>(&e->mask);
                *tail = &e->ifa;
                tail = &e->ifa.ifa_next;
            }
        }
        line = next;
    }
    free(text);
    return 0;
}

} // extern "C"
