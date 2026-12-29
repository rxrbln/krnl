// vrtl: the network of the host's interface, on which the guest is a station of its own
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "bridge.h"

#include "abi/endian.h"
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

namespace {

uint32_t csum_add(const uint8_t* p, size_t n, uint32_t s = 0) {
    uint64_t acc = 0;
    while (n >= 8u) {
        uint32_t w0, w1;
        __builtin_memcpy(&w0, p, 4u);
        __builtin_memcpy(&w1, p + 4u, 4u);
        acc += w0;
        acc += w1;
        p += 8u;
        n -= 8u;
    }
    if (n >= 4u) {
        uint32_t w;
        __builtin_memcpy(&w, p, 4u);
        acc += w;
        p += 4u;
        n -= 4u;
    }
    if (n >= 2u) {
        uint16_t h;
        __builtin_memcpy(&h, p, 2u);
        acc += h;
        p += 2u;
        n -= 2u;
    }
    if (n) {
#if __BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__
        acc += *p;
#else
        acc += static_cast<uint32_t>(*p) << 8;
#endif
    }
    while (acc >> 16) acc = (acc & 0xFFFFu) + (acc >> 16);
#if __BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__
    uint32_t t = s + __builtin_bswap16(static_cast<uint16_t>(acc));
#else
    uint32_t t = s + static_cast<uint16_t>(acc);
#endif
    while (t >> 16) t = (t & 0xFFFFu) + (t >> 16);
    return t;
}

uint16_t csum_fold(uint32_t s) { return static_cast<uint16_t>(~s); }

uint32_t csum_pseudo(uint32_t src, uint32_t dst, uint8_t proto, size_t n) {
    uint32_t t = (src >> 16) + (src & 0xFFFFu) + (dst >> 16) + (dst & 0xFFFFu) + proto + static_cast<uint16_t>(n);
    while (t >> 16) t = (t & 0xFFFFu) + (t >> 16);
    return t;
}

} // namespace

void Bridge::input(const uint8_t* frame, size_t n) {
    const abi::NetPortFrame h{static_cast<uint32_t>(n)};
    if (sizeof(h) + n > kBatch) return;
    if (_out + sizeof(h) + n > kBatch) flush();
    memcpy(sent() + _out, &h, sizeof(h));
    memcpy(sent() + _out + sizeof(h), frame, n);
    _out += static_cast<uint32_t>(sizeof(h) + n);
}

void Bridge::input_offload(const uint8_t* frame, size_t n, const hw::VirtioNetHdr& hdr) {
    const uint8_t gso = hdr.gso_type & 0x7Fu;
    if (gso == 0 && !(hdr.flags & hw::kVirtioNetHdrNeedsCsum)) {
        input(frame, n);
        return;
    }
    if (gso == hw::kVirtioNetGsoTcp4) {
        if (n < 14u + 20u + 20u) return;
        size_t l2 = 14u;
        uint16_t etype = abi::rd_be16(frame + 12u);
        if (etype == 0x8100u && n >= 18u + 20u + 20u) {
            l2 = 18u;
            etype = abi::rd_be16(frame + 16u);
        }
        if (etype != 0x0800u) return;
        const uint8_t ver_ihl = frame[l2];
        if ((ver_ihl >> 4) != 4u) return;
        const size_t ihl = static_cast<size_t>(ver_ihl & 0x0Fu) * 4u;
        if (ihl < 20u || l2 + ihl + 20u > n) return;
        if (frame[l2 + 9u] != 6u) return; // TCP
        const size_t tcp_hlen = static_cast<size_t>(frame[l2 + ihl + 12u] >> 4) * 4u;
        const size_t hdr_len = l2 + ihl + tcp_hlen;
        if (tcp_hlen < 20u || hdr_len > n || hdr_len > 256u) return;
        uint8_t base_hdr[256];
        memcpy(base_hdr, frame, hdr_len);
        uint16_t ip_id = abi::rd_be16(base_hdr + l2 + 4u);
        const uint32_t src_ip = abi::rd_be32(base_hdr + l2 + 12u);
        const uint32_t dst_ip = abi::rd_be32(base_hdr + l2 + 16u);
        const uint32_t seq = abi::rd_be32(base_hdr + l2 + ihl + 4u);
        const uint8_t orig_flags = base_hdr[l2 + ihl + 13u];
        const size_t payload_len = n - hdr_len;
        size_t mss = hdr.gso_size;
        if (mss == 0 || sizeof(abi::NetPortFrame) + hdr_len + mss > kBatch) {
            if (1500u <= ihl + tcp_hlen) return;
            mss = 1500u - ihl - tcp_hlen;
        }
        for (size_t off = 0;;) {
            const size_t seg_len = payload_len - off < mss ? payload_len - off : mss;
            const bool is_first = (off == 0);
            const bool is_last = (off + seg_len >= payload_len);
            const size_t seg_frame_len = hdr_len + seg_len;
            const abi::NetPortFrame h{static_cast<uint32_t>(seg_frame_len)};
            if (sizeof(h) + seg_frame_len > kBatch) return;
            if (_out + sizeof(h) + seg_frame_len > kBatch) flush();
            uint8_t* dst = sent() + _out + sizeof(h);
            memcpy(dst, base_hdr, hdr_len);
            if (seg_len) memcpy(dst + hdr_len, frame + hdr_len + off, seg_len);
            abi::wr_be16(dst + l2 + 2u, static_cast<uint16_t>(ihl + tcp_hlen + seg_len));
            abi::wr_be16(dst + l2 + 4u, ip_id++);
            abi::wr_be16(dst + l2 + 10u, 0);
            abi::wr_be16(dst + l2 + 10u, csum_fold(csum_add(dst + l2, ihl)));
            abi::wr_be32(dst + l2 + ihl + 4u, seq + static_cast<uint32_t>(off));
            uint8_t fl = orig_flags;
            if (!is_last) fl = static_cast<uint8_t>(fl & ~(0x01u | 0x08u)); // FIN | PSH only on last segment
            if (!is_first) fl = static_cast<uint8_t>(fl & ~0x80u);          // CWR only on first segment
            dst[l2 + ihl + 13u] = fl;
            abi::wr_be16(dst + l2 + ihl + 16u, 0);
            const uint32_t ps = csum_pseudo(src_ip, dst_ip, 6u, tcp_hlen + seg_len);
            abi::wr_be16(dst + l2 + ihl + 16u, csum_fold(csum_add(dst + l2 + ihl, tcp_hlen + seg_len, ps)));
            memcpy(sent() + _out, &h, sizeof(h));
            _out += static_cast<uint32_t>(sizeof(h) + seg_frame_len);
            if (is_last) break;
            off += seg_len;
        }
        return;
    }
    const abi::NetPortFrame h{static_cast<uint32_t>(n)};
    if (sizeof(h) + n > kBatch) return;
    if (_out + sizeof(h) + n > kBatch) flush();
    uint8_t* dst = sent() + _out + sizeof(h);
    memcpy(dst, frame, n);
    if (hdr.flags & hw::kVirtioNetHdrNeedsCsum) {
        const size_t csum_start = hdr.csum_start;
        const size_t csum_off = hdr.csum_offset;
        if (csum_start <= n && n - csum_start >= 2u && csum_off <= n - csum_start - 2u) {
            uint16_t csum = csum_fold(csum_add(dst + csum_start, n - csum_start));
            if (csum == 0 && n >= 14u) {
                size_t l2 = 14u;
                uint16_t etype = abi::rd_be16(dst + 12u);
                if (etype == 0x8100u && n >= 18u) {
                    l2 = 18u;
                    etype = abi::rd_be16(dst + 16u);
                }
                const bool is_udp = (etype == 0x0800u && n >= l2 + 20u && dst[l2 + 9u] == 17u) ||
                                    (etype == 0x86DDu && n >= l2 + 40u && dst[l2 + 6u] == 17u);
                if (is_udp) csum = 0xFFFFu;
            }
            abi::wr_be16(dst + csum_start + csum_off, csum);
        }
    }
    memcpy(sent() + _out, &h, sizeof(h));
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
        if (!_link.send({received() + _at + sizeof(h), h.bytes, nullptr, 0})) return false;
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
