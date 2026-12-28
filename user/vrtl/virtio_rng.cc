// vrtl: random numbers of the host for the guest
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "virtio_rng.h"

#include "libc/errno.h"
#include "libc/fcntl.h"
#include "libc/stdio.h"
#include "libc/unistd.h"

namespace vrtl {

VirtioRng* VirtioRng::open(Vm& vm) {
    constexpr char kSource[] = "/dev/urandom";
    const int fd = ::open(kSource, O_RDONLY | O_CLOEXEC);
    if (fd >= 0) return new VirtioRng(vm, fd);
    perror(kSource);
    return nullptr;
}

VirtioRng::VirtioRng(Vm& vm, int fd) : VirtioWorkers(vm, {hw::kVirtioPciVendor, hw::kVirtioPciRng, hw::kVirtioIdRng, 0x00, 0xFF}, 0, 1, 1), _fd(fd) {}

VirtioRng::~VirtioRng() {
    stop();
    if (_fd >= 0) close(_fd);
}

size_t VirtioRng::request(uint32_t, Chain& chain) {
    constexpr size_t kMaxBytes = 65536u;
    const size_t want = chain.writable() < kMaxBytes ? chain.writable() : kMaxBytes;
    size_t done = 0;
    chain.each(true, 0, want, [&](uint8_t* data, size_t n) {
        ssize_t r;
        do {
            r = read(_fd, data, n);
        } while (r < 0 && errno == EINTR);
        if (r > 0) done += static_cast<size_t>(r);
        return r == static_cast<ssize_t>(n);
    });
    return done;
}

} // namespace vrtl
