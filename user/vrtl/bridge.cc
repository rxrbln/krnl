// vrtl: the network of the host's interface, on which the guest is a station of its own
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "bridge.h"

#include "abi/net_port.h"
#include "common/ring_client.h"
#include "common/shm_map.h"
#include "libc/errno.h"
#include "libc/fcntl.h"
#include "libc/sched.h"
#include "libc/stdio.h"
#include "libc/string.h"
#include "libc/unistd.h"

namespace vrtl {

Bridge::Bridge(Link& link, int fd) : _link(link), _fd(fd) {
    usr::ring_init(_ring);
    const int32_t id = usr::ring_call(_ring, usr::make_sqe(abi::OpCode::kShmCreate, 0, 0, 2 * kBatch, 0, 0));
    if (id <= 0) return;
    _shm = static_cast<uint32_t>(id);
    _memory = reinterpret_cast<uint8_t*>(usr::shm_map(_ring, _shm, 2 * kBatch));
}

Bridge* Bridge::open(Link& link, const char* interface) {
    if (!interface || !*interface || strchr(interface, '/') || !strcmp(interface, ".") || !strcmp(interface, "..")) {
        fprintf(stderr, "vrtl: cannot bridge to %s: invalid interface\n", interface ? interface : "");
        return nullptr;
    }
    usr::Vec<char> path;
    path.fmt("/dev/net/%s/port", interface);
    path.push(0);
    const int fd = ::open(path.data(), O_RDWR | O_NONBLOCK | O_CLOEXEC);
    if (fd >= 0) {
        Bridge* bridge = new Bridge(link, fd);
        if (bridge->_memory) return bridge;
        delete bridge;
        errno = ENOMEM;
    }
    fprintf(stderr, "vrtl: cannot bridge to %s: %s\n", interface, strerror(errno));
    return nullptr;
}

Bridge::~Bridge() {
    if (_shm) (void)usr::shm_unmap(_ring, _shm);
    close(_fd);
}

int32_t Bridge::transfer(abi::OpCode op, uint32_t bytes) {
    abi::Sqe sq = usr::make_sqe(op, static_cast<uint32_t>(_fd), 0, bytes, 0, 0);
    sq.flags = abi::kSqeFlagShm | abi::kSqeFlagWaitReply | abi::kSqeFlagNonBlock;
    sq.aux[0] = _shm;
    sq.offset = op == abi::OpCode::kRead ? kBatch : 0;
    int32_t r = abi::kErrAgain;
    for (uint32_t tries = 0; tries < 1024u && (r = usr::ring_call(_ring, sq)) == abi::kErrAgain; ++tries) sched_yield();
    return r;
}

void Bridge::input(const uint8_t* frame, size_t n) {
    const abi::NetPortFrame h{static_cast<uint32_t>(n)};
    if (sizeof(h) + n > kBatch) return;
    if (_out + sizeof(h) + n > kBatch) flush();
    memcpy(sent() + _out, &h, sizeof(h));
    memcpy(sent() + _out + sizeof(h), frame, n);
    _out += static_cast<uint32_t>(sizeof(h) + n);
}

void Bridge::flush() {
    if (_out) (void)transfer(abi::OpCode::kWrite, _out);
    _out = 0;
    deliver();
}

bool Bridge::deliver() {
    while (_at < _in) {
        abi::NetPortFrame h;
        if (_in - _at < sizeof(h)) {
            _at = _in;
            break;
        }
        memcpy(&h, received() + _at, sizeof(h));
        if (h.bytes > _in - _at - sizeof(h)) {
            _at = _in;
            break;
        }
        if (!_link.room()) return false;
        _link.send({received() + _at + sizeof(h), h.bytes, nullptr, 0});
        _at += static_cast<uint32_t>(sizeof(h)) + h.bytes;
    }
    return true;
}

// While the guest has no room, nothing more is read.
void Bridge::add_fds(usr::Vec<pollfd>& fds) { fds.push({_fd, static_cast<short>(_at < _in ? 0 : POLLIN), 0}); }

void Bridge::service(const pollfd*& fds, uint64_t) {
    if (!(fds++->revents & POLLIN)) return;
    while (deliver()) {
        const int32_t n = transfer(abi::OpCode::kRead, kBatch);
        _at = 0;
        _in = n > 0 ? (static_cast<uint32_t>(n) <= kBatch ? static_cast<uint32_t>(n) : kBatch) : 0u;
        if (n <= 0) break;
    }
}

} // namespace vrtl
