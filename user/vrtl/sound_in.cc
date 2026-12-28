// vrtl: what the host records, for a device that takes its samples by the clock
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "sound_in.h"

#include "libc/errno.h"
#include "libc/fcntl.h"
#include "libc/poll.h"
#include "libc/stdlib.h"
#include "libc/string.h"
#include "libc/unistd.h"

namespace vrtl {

SoundIn::~SoundIn() {
    __atomic_store_n(&_stopping, true, __ATOMIC_SEQ_CST);
    if (_waker.fd() >= 0) _waker.wake();
    int fd = -1;
    {
        Guard guard(_mutex);
        fd = _fd;
        _fd = -1;
    }
    if (fd >= 0) close(fd);
    _thread.join();
    {
        Guard guard(_mutex);
        fd = _fd;
        _fd = -1;
    }
    if (fd >= 0) close(fd);
}

// The card says in which format it records.
bool SoundIn::open() {
    if (__atomic_load_n(&_stopping, __ATOMIC_ACQUIRE)) return false;
    snd::PcmFormat format{};
    constexpr char kState[] = "/dev/snd/controlC0", kDevice[] = "/dev/snd/pcmC0D0c", kFormat[] = "capture=";
    char text[1024] = {};
    const int state = ::open(kState, O_RDONLY | O_CLOEXEC);
    if (state >= 0) (void)!read(state, text, sizeof(text) - 1u), close(state);
    const char* at = strstr(text, kFormat);
    char* end = nullptr;
    if (at) format.rate = static_cast<uint32_t>(strtoul(at + sizeof(kFormat) - 1u, &end, 10));
    if (at && *end == '/') format.channels = static_cast<uint32_t>(strtoul(end + 1, &end, 10));
    if (at && *end == '/') format.bits = static_cast<uint32_t>(strtoul(end + 1, &end, 10));
    if (!at || !format.rate || !format.channels || !format.frame() || format.frame() > 64u) return false;
    const int fd = ::open(kDevice, O_RDONLY | O_CLOEXEC | O_NONBLOCK);
    if (fd < 0) return false;
    Guard guard(_mutex);
    if (__atomic_load_n(&_stopping, __ATOMIC_ACQUIRE)) {
        close(fd);
        return false;
    }
    _fd = fd;
    _format = format;
    _ready = true;
    return true;
}

void SoundIn::work() {
    if (!open()) return;
    int fd = -1;
    size_t frame = 1u;
    {
        Guard guard(_mutex);
        fd = _fd;
        frame = _format.frame();
    }
    if (fd < 0 || !frame) return;
    uint8_t bytes[4096];
    const size_t read_max = (sizeof(bytes) / frame) * frame;
    while (!__atomic_load_n(&_stopping, __ATOMIC_ACQUIRE)) {
        pollfd fds[2] = {{fd, POLLIN, 0}, {_waker.fd(), POLLIN, 0}};
        const nfds_t nfds = _waker.fd() >= 0 ? 2u : 1u;
        const int rc = poll(fds, nfds, _waker.fd() >= 0 ? -1 : 20);
        if (__atomic_load_n(&_stopping, __ATOMIC_ACQUIRE)) break;
        if (rc <= 0) continue;
        if (nfds == 2u && (fds[1].revents & POLLIN)) {
            _waker.clear(true);
            continue;
        }
        if (fds[0].revents & (POLLHUP | POLLNVAL)) break;
        if (!(fds[0].revents & POLLIN)) continue;
        const ssize_t n = read(fd, bytes, read_max);
        if (n == 0) break;
        if (n < 0) {
            if (errno == EAGAIN || errno == EINTR) continue;
            break;
        }
        const size_t got = static_cast<size_t>(n);
        Guard guard(_mutex);
        const size_t most = _format.bytes(1000); // what nobody takes within a second is lost
        if (_recorded.size() + got > most) {
            const size_t excess = _recorded.size() + got - most;
            size_t drop = ((excess + frame - 1u) / frame) * frame;
            const size_t whole = (_recorded.size() / frame) * frame;
            if (drop > whole) drop = whole;
            _recorded.consume(drop);
        }
        (void)_recorded.append(bytes, got);
    }
    int close_fd = -1;
    {
        Guard guard(_mutex);
        close_fd = _fd;
        _fd = -1;
    }
    if (close_fd >= 0) close(close_fd);
}

void SoundIn::fill(uint32_t rate) {
    _count = _next = 0;
    if (!_started) {
        _started = true;
        (void)_waker.open();
        (void)_thread.start<SoundIn, &SoundIn::work>(*this);
    }
    {
        Guard guard(_mutex);
        if (rate != _rate && _ready) _rate = rate, (void)_reader.set(_format, rate, 2);
        const size_t n = _recorded.size() < sizeof(_raw) - _have ? _recorded.size() : sizeof(_raw) - _have;
        if (n) memcpy(_raw + _have, _recorded.data(), n), _recorded.consume(n);
        _have += n;
    }
    if (!_rate) {
        _wait = rate / 200u;
        return;
    }
    memset(_made, 0, sizeof(_made));
    size_t used = 0;
    _count = _reader.add(_raw, _have, 100, _made, kFrames, used);
    memmove(_raw, _raw + used, _have - used);
    _have -= used;
    if (!_count) _wait = rate / 200u; // 5 ms
}

void SoundIn::frame(uint32_t rate, int16_t (&sides)[2]) {
    if (_next == _count && (!_wait || !--_wait)) fill(rate);
    const bool any = _next < _count;
    for (size_t side = 0; side < 2; ++side) sides[side] = any ? static_cast<int16_t>(_made[_next * 2u + side] >> (snd::kSumBits - 16u)) : 0;
    _next += any;
}

} // namespace vrtl
