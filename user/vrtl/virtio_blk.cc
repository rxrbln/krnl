// vrtl: the VirtIO disk, on an image or block device
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "virtio_blk.h"

#include "abi/ring.h"
#include "common/disk_size.h"
#include "libc/errno.h"
#include "libc/fcntl.h"
#include "libc/stdio.h"
#include "libc/string.h"
#include "libc/sys/uio.h"
#include "libc/unistd.h"

namespace vrtl {

using namespace hw;

namespace {

constexpr uint32_t kMaxClear = 65536u; // 32 MiB max sectors per write-zeroes/discard request

// Only a block device can discard: a file has no holes to make. No range at all tells whether the drive does.
bool discard(int fd, const abi::BlkDiscardRange& range) {
    const size_t at = static_cast<size_t>(abi::kBlkDiscard);
    return at == abi::kBlkDiscard && pwrite(fd, &range, sizeof(range), at) >= 0;
}

} // namespace

VirtioBlk::VirtioBlk(Vm& vm, int fd, uint64_t bytes, bool read_only, bool discards, uint32_t queues)
    : VirtioWorkers(vm, {kVirtioPciVendor, kVirtioPciBlk, kVirtioIdBlk, 0x01, 0x00}, kVirtioBlkFSegMax | kVirtioBlkFFlush | kVirtioBlkFMultiQueue | (read_only ? kVirtioBlkFReadOnly : kVirtioBlkFWriteZeroes) | (discards ? kVirtioBlkFDiscard : 0u),
                    queues ? (queues > kMaxQueues ? kMaxQueues : queues) : 1u,
                    (queues < 4u ? 4u : (queues > 8u ? 8u : queues))),
      _fd(fd), _read_only(read_only), _discards(discards) {
    const uint32_t nq = queues ? (queues > kMaxQueues ? kMaxQueues : queues) : 1u;
    _config.capacity = bytes / kVirtioBlkSector;
    _config.seg_max = Virtqueue::kMax - 2u; // header and status
    _config.num_queues = static_cast<uint16_t>(nq);
    if (discards) _config.max_discard_sectors = kMaxClear, _config.max_discard_seg = 1, _config.discard_alignment = 1;
    if (!read_only) _config.max_zeroes_sectors = kMaxClear, _config.max_zeroes_seg = 1;
}

VirtioBlk::~VirtioBlk() {
    stop();
    if (_fd >= 0) close(_fd);
}

VirtioBlk* VirtioBlk::open(Vm& vm, const char* path, bool read_only, uint32_t queues) {
    if (!queues) queues = 1u;
    if (queues > kMaxQueues) queues = kMaxQueues;
    const int fd = ::open(path, (read_only ? O_RDONLY : O_RDWR) | O_CLOEXEC);
    const bool device = !strncmp(path, "/dev/blk", 8);
    const off_t bytes = fd < 0 ? -1 : device ? static_cast<off_t>(usr::disk_bytes(path)) : lseek(fd, 0, SEEK_END);
    const bool discards = !read_only && device && fd >= 0 && discard(fd, {0, 0});
    if (bytes >= static_cast<off_t>(kVirtioBlkSector)) return new VirtioBlk(vm, fd, static_cast<uint64_t>(bytes), read_only, discards, queues);
    fprintf(stderr, "vrtl: cannot use %s as a disk: %s\n", path, bytes < 0 ? strerror(errno) : device ? "its size is unknown" : "it is empty");
    if (fd >= 0) close(fd);
    return nullptr;
}

// The last byte takes the status.
size_t VirtioBlk::request(uint32_t, Chain& chain) {
    if (!chain.writable()) return 0;
    size_t written = 0;
    const uint8_t status = carry_out(chain, written);
    chain.write(chain.writable() - 1u, &status, sizeof(status));
    return written + sizeof(status);
}

uint8_t VirtioBlk::transfer(const Chain& chain, bool in, uint64_t sector, size_t from, size_t n) {
    constexpr size_t kMaxTransfer = 4u << 20;
    if (n > kMaxTransfer || n % kVirtioBlkSector || !holds(sector, n) || (!in && _read_only)) return kVirtioBlkIoError;
    if (sector > static_cast<uint64_t>(INT64_MAX) / kVirtioBlkSector) return kVirtioBlkIoError;
    off_t at = static_cast<off_t>(sector * kVirtioBlkSector);
    if (at < 0 || static_cast<uint64_t>(n) > static_cast<uint64_t>(INT64_MAX - at)) return kVirtioBlkIoError;
#if defined(__linux__)
    constexpr int kMaxIov = 64;
    iovec iov[kMaxIov]{};
    int count = 0;
    size_t queued = 0;
    auto flush = [&]() -> bool {
        int idx = 0;
        while (idx < count) {
            ssize_t r;
            do {
                r = in ? preadv(_fd, iov + idx, count - idx, at) : pwritev(_fd, iov + idx, count - idx, at);
            } while (r < 0 && errno == EINTR);
            if (r <= 0) return false;
            at += r;
            size_t left = static_cast<size_t>(r);
            while (idx < count && left >= iov[idx].iov_len) left -= iov[idx++].iov_len;
            if (idx < count && left) {
                iov[idx].iov_base = static_cast<uint8_t*>(iov[idx].iov_base) + left;
                iov[idx].iov_len -= left;
            }
        }
        count = 0, queued = 0;
        return true;
    };
    const bool ok = chain.each(in, from, n, [&](uint8_t* data, size_t part) {
        if (count && static_cast<uint8_t*>(iov[count - 1].iov_base) + iov[count - 1].iov_len == data) {
            iov[count - 1].iov_len += part;
            queued += part;
            return true;
        }
        if (count == kMaxIov && !flush()) return false;
        iov[count++] = {data, part};
        queued += part;
        return true;
    }) && (!queued || flush());
    return ok ? kVirtioBlkOk : kVirtioBlkIoError;
#else
    uint8_t* run_ptr = nullptr;
    size_t run_len = 0;
    auto flush = [&]() -> bool {
        while (run_len) {
            ssize_t done;
            do {
                done = in ? pread(_fd, run_ptr, run_len, at) : pwrite(_fd, run_ptr, run_len, at);
            } while (done < 0 && errno == EINTR);
            if (done <= 0) return false;
            run_ptr += done, run_len -= static_cast<size_t>(done), at += done;
        }
        return true;
    };
    const bool ok = chain.each(in, from, n, [&](uint8_t* data, size_t part) {
        if (run_len && run_ptr + run_len == data) {
            run_len += part;
            return true;
        }
        if (run_len && !flush()) return false;
        run_ptr = data, run_len = part;
        return true;
    }) && (!run_len || flush());
    return ok ? kVirtioBlkOk : kVirtioBlkIoError;
#endif
}

uint8_t VirtioBlk::clear(const Chain& chain, bool discard) {
    alignas(4096) static constexpr uint8_t kZeroes[64 * 1024]{};
    VirtioBlkRange r{};
    if (_read_only || (discard && !_discards) || !accepted(discard ? kVirtioBlkFDiscard : kVirtioBlkFWriteZeroes)) return kVirtioBlkUnsupported;
    if (chain.readable() != sizeof(VirtioBlkReqHdr) + sizeof(r) || !chain.get(sizeof(VirtioBlkReqHdr), r)) return kVirtioBlkIoError;
    if ((r.flags & ~(discard ? 0u : 1u)) != 0u || r.sectors > kMaxClear) return kVirtioBlkIoError;
    size_t left = static_cast<size_t>(r.sectors) * kVirtioBlkSector;
    if (!holds(r.sector, left) || r.sector > static_cast<uint64_t>(INT64_MAX) / kVirtioBlkSector) return kVirtioBlkIoError;
    uint64_t to = r.sector * kVirtioBlkSector;
    if (left > static_cast<uint64_t>(INT64_MAX) - to) return kVirtioBlkIoError;
    if (discard) return vrtl::discard(_fd, {to, left}) ? kVirtioBlkOk : kVirtioBlkIoError;
    for (ssize_t done = 0; left; left -= static_cast<size_t>(done), to += static_cast<uint64_t>(done)) {
        if (!running()) return kVirtioBlkIoError;
        do {
            done = pwrite(_fd, kZeroes, left < sizeof(kZeroes) ? left : sizeof(kZeroes), static_cast<off_t>(to));
        } while (done < 0 && errno == EINTR);
        if (done <= 0) return kVirtioBlkIoError;
    }
    return kVirtioBlkOk;
}

uint8_t VirtioBlk::carry_out(Chain& chain, size_t& written) {
    VirtioBlkReqHdr h{};
    if (!chain.get(0, h)) return kVirtioBlkIoError;
    switch (h.type) {
    case kVirtioBlkTIn: {
        const size_t n = chain.writable() - 1u;
        const uint8_t status = transfer(chain, true, h.sector, 0, n);
        if (status == kVirtioBlkOk) written = n;
        return status;
    }
    case kVirtioBlkTOut: return transfer(chain, false, h.sector, sizeof(h), chain.readable() - sizeof(h));
    case kVirtioBlkTFlush: return fsync(_fd) == 0 ? kVirtioBlkOk : kVirtioBlkIoError;
    case kVirtioBlkTGetId: {
        const char id[kVirtioBlkIdBytes] = "vrtl";
        written = chain.write(0, id, chain.writable() - 1u < sizeof(id) ? chain.writable() - 1u : sizeof(id));
        return kVirtioBlkOk;
    }
    case kVirtioBlkTDiscard: return clear(chain, true);
    case kVirtioBlkTWriteZeroes: return clear(chain, false);
    default: return kVirtioBlkUnsupported;
    }
}

} // namespace vrtl
