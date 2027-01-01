// vrtl: the VirtIO disk, on an image or block device
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "virtio_blk.h"

#include "abi/ring.h"
#include "common/disk_size.h"
#if !defined(__linux__)
#include "common/ring_client.h"
#include "common/shm_map.h"
#endif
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

VirtioBlk::VirtioBlk(Vm& vm, int fd, uint64_t bytes, bool read_only, bool discards, uint32_t queues, bool device)
    : VirtioWorkers(vm, {kVirtioPciVendor, kVirtioPciBlk, kVirtioIdBlk, 0x01, 0x00}, kVirtioBlkFSegMax | kVirtioBlkFFlush | kVirtioBlkFMultiQueue | (read_only ? kVirtioBlkFReadOnly : kVirtioBlkFWriteZeroes) | (discards ? kVirtioBlkFDiscard : 0u),
                    queues ? (queues > kMaxQueues ? kMaxQueues : queues) : 1u,
                    (queues < 4u ? 4u : (queues > 8u ? 8u : queues))),
      _fd(fd), _read_only(read_only), _discards(discards), _device(device) {
    const uint32_t nq = queues ? (queues > kMaxQueues ? kMaxQueues : queues) : 1u;
    _config.capacity = bytes / kVirtioBlkSector;
    _config.seg_max = Virtqueue::kMax - 2u; // header and status
    _config.num_queues = static_cast<uint16_t>(nq);
    if (discards) _config.max_discard_sectors = kMaxClear, _config.max_discard_seg = 1, _config.discard_alignment = 1;
    if (!read_only) _config.max_zeroes_sectors = kMaxClear, _config.max_zeroes_seg = 1;
#if !defined(__linux__)
    if (_fd >= 0) {
        abi::IoRing probe{};
        usr::ring_init(probe);
        const int32_t st = usr::ring_call(probe, usr::make_sqe(abi::OpCode::kFileStatus, static_cast<uint32_t>(_fd), 0, 0, abi::kStatusGet, 1));
        _service_fd = st >= 0 && (static_cast<uint32_t>(st) & (abi::kStatusServer | abi::kStatusPipe | abi::kStatusTerminal)) == abi::kStatusServer;
    }
#endif
}

VirtioBlk::~VirtioBlk() {
    stop();
#if !defined(__linux__)
    for (IoSlot& s : _slots) {
        if (s.shm_id) {
            (void)usr::shm_unmap(s.ring, s.shm_id);
            s.shm_id = 0;
            s.shm_buf = nullptr;
            s.shm_bytes = 0;
        }
    }
#endif
    if (_fd >= 0) close(_fd);
}

VirtioBlk* VirtioBlk::open(Vm& vm, const char* path, bool read_only, uint32_t queues) {
    if (!queues) queues = 1u;
    if (queues > kMaxQueues) queues = kMaxQueues;
    const int fd = ::open(path, (read_only ? O_RDONLY : O_RDWR) | O_CLOEXEC);
    const bool device = !strncmp(path, "/dev/blk", 8);
    const off_t bytes = fd < 0 ? -1 : device ? static_cast<off_t>(usr::disk_bytes(path)) : lseek(fd, 0, SEEK_END);
    const bool discards = !read_only && device && fd >= 0 && discard(fd, {0, 0});
    if (bytes >= static_cast<off_t>(kVirtioBlkSector)) return new VirtioBlk(vm, fd, static_cast<uint64_t>(bytes), read_only, discards, queues, device);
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

#if !defined(__linux__)
VirtioBlk::IoSlot* VirtioBlk::acquire_slot() {
    for (uint32_t i = 0; i < kIoSlots; ++i) {
        uint32_t expected = 0;
        if (!__atomic_compare_exchange_n(&_slots[i].busy, &expected, 1u, false, __ATOMIC_ACQUIRE, __ATOMIC_RELAXED)) continue;
        IoSlot& s = _slots[i];
        if (!s.shm_buf) {
            usr::ring_init(s.ring);
            uint32_t want = _device ? (sizeof(void*) == 8 ? (1024u * 1024u) : (256u * 1024u)) : usr::kClientShmWindow;
            int32_t sid = usr::shm_create(s.ring, want);
            if (sid <= 0 && want > usr::kClientShmWindow) {
                want = usr::kClientShmWindow;
                sid = usr::shm_create(s.ring, want);
            }
            if (sid > 0) {
                const uintptr_t va = usr::shm_map(s.ring, static_cast<uint32_t>(sid), want);
                if (va) {
                    s.shm_id = static_cast<uint32_t>(sid);
                    s.shm_buf = reinterpret_cast<uint8_t*>(va);
                    s.shm_bytes = want;
                } else {
                    (void)usr::shm_unmap(s.ring, static_cast<uint32_t>(sid));
                }
            }
            if (!s.shm_buf) {
                __atomic_store_n(&s.busy, 0u, __ATOMIC_RELEASE);
                return nullptr;
            }
        }
        return &s;
    }
    return nullptr;
}

void VirtioBlk::release_slot(IoSlot* slot) {
    if (slot) __atomic_store_n(&slot->busy, 0u, __ATOMIC_RELEASE);
}

bool VirtioBlk::io_shm_batch(IoSlot& slot, bool in, uint64_t file_off, uint32_t total_len) {
    constexpr uint32_t kMaxBatch = abi::kRingCapacity - 1u;
    constexpr uint32_t kTagBase = 0x56420000u;
    const uint32_t max_req = _device ? 262144u : usr::kClientShmWindow;
    const abi::OpCode op = in ? abi::OpCode::kRead : abi::OpCode::kWrite;

    auto finish_single = [&](uint32_t shm_off, uint64_t foff, uint32_t len) -> bool {
        while (len > 0) {
            abi::Sqe sq = usr::make_sqe(op, static_cast<uint32_t>(_fd), 0, len, 0, kTagBase);
            sq.flags = abi::kSqeFlagShm | abi::kSqeFlagWaitReply;
            sq.offset = shm_off;
            sq.aux[0] = slot.shm_id;
            sq.aux[1] = foff;
            const int32_t r = usr::call_service(slot.ring, sq);
            if (r <= 0) return false;
            const uint32_t got = static_cast<uint32_t>(r) < len ? static_cast<uint32_t>(r) : len;
            shm_off += got;
            foff += got;
            len -= got;
        }
        return true;
    };

    uint32_t off = 0;
    while (off < total_len) {
        uint32_t offs[kMaxBatch]{};
        uint32_t lens[kMaxBatch]{};
        uint32_t n = 0;
        while (off < total_len && n < kMaxBatch) {
            const uint32_t rem = total_len - off;
            const uint32_t chunk = rem < max_req ? rem : max_req;
            offs[n] = off;
            lens[n] = chunk;
            off += chunk;
            ++n;
        }
        if (n == 1u) {
            if (!finish_single(offs[0], file_off + offs[0], lens[0])) return false;
            continue;
        }
        for (uint32_t i = 0; i < n; ++i) {
            abi::Sqe sq = usr::make_sqe(op, static_cast<uint32_t>(_fd), 0, lens[i], 0, kTagBase + i);
            sq.flags = abi::kSqeFlagShm | abi::kSqeFlagWaitReply;
            sq.offset = offs[i];
            sq.aux[0] = slot.shm_id;
            sq.aux[1] = file_off + offs[i];
            usr::ring_push(slot.ring, sq);
        }
        int32_t results[kMaxBatch]{};
        uint32_t got = 0;
        while (got < n) {
            if (usr::ring_enter(slot.ring) < 0) return false;
            abi::Cqe cqe;
            while (usr::ring_pop_cqe(slot.ring, cqe)) {
                if (cqe.user_data >= kTagBase && cqe.user_data < kTagBase + n) {
                    results[static_cast<uint32_t>(cqe.user_data - kTagBase)] = cqe.result;
                    ++got;
                }
            }
        }
        for (uint32_t i = 0; i < n; ++i) {
            const int32_t r = results[i];
            if (r == abi::kErrAgain) {
                if (!finish_single(offs[i], file_off + offs[i], lens[i])) return false;
            } else if (r <= 0) {
                return false;
            } else if (static_cast<uint32_t>(r) < lens[i]) {
                const uint32_t done = static_cast<uint32_t>(r);
                if (!finish_single(offs[i] + done, file_off + offs[i] + done, lens[i] - done)) return false;
            }
        }
    }
    return true;
}
#endif

uint8_t VirtioBlk::transfer(Chain& chain, bool in, uint64_t sector, size_t from, size_t n) {
    constexpr size_t kMaxTransfer = 4u << 20;
    if (n > kMaxTransfer || n % kVirtioBlkSector || !holds(sector, n) || (!in && _read_only)) return kVirtioBlkIoError;
    if (n == 0) return kVirtioBlkOk;
    if (sector > static_cast<uint64_t>(INT64_MAX) / kVirtioBlkSector) return kVirtioBlkIoError;
    off_t at = static_cast<off_t>(sector * kVirtioBlkSector);
    if (at < 0 || static_cast<uint64_t>(n) > static_cast<uint64_t>(INT64_MAX - at)) return kVirtioBlkIoError;
#if defined(__linux__)
    constexpr int kMaxIov = 256;
    iovec iov[kMaxIov]{};
    int count = 0;
    size_t queued = 0;
    auto flush = [&]() -> bool {
        int idx = 0;
        while (idx < count) {
            ssize_t r;
            do {
                if (count - idx == 1) r = in ? pread(_fd, iov[idx].iov_base, iov[idx].iov_len, at) : pwrite(_fd, iov[idx].iov_base, iov[idx].iov_len, at);
                else r = in ? preadv(_fd, iov + idx, count - idx, at) : pwritev(_fd, iov + idx, count - idx, at);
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
        if (count == kMaxIov && !flush()) return false;
        iov[count++] = {data, part};
        queued += part;
        return true;
    }) && (!queued || flush());
    return ok ? kVirtioBlkOk : kVirtioBlkIoError;
#else
    if (_service_fd) {
        if (IoSlot* slot = acquire_slot()) {
            bool ok = true;
            const uint64_t base_off = static_cast<uint64_t>(at);
            for (size_t done = 0; done < n;) {
                const uint32_t batch = (n - done) < slot->shm_bytes ? static_cast<uint32_t>(n - done) : slot->shm_bytes;
                if (!in && chain.read(from + done, slot->shm_buf, batch) != batch) {
                    ok = false;
                    break;
                }
                if (!io_shm_batch(*slot, in, base_off + done, batch)) {
                    ok = false;
                    break;
                }
                if (in && chain.write(from + done, slot->shm_buf, batch) != batch) {
                    ok = false;
                    break;
                }
                done += batch;
            }
            release_slot(slot);
            return ok ? kVirtioBlkOk : kVirtioBlkIoError;
        }
    }
    const bool ok = chain.each(in, from, n, [&](uint8_t* data, size_t part) {
        while (part) {
            ssize_t done;
            do {
                done = in ? pread(_fd, data, part, at) : pwrite(_fd, data, part, at);
            } while (done < 0 && errno == EINTR);
            if (done <= 0) return false;
            data += done, part -= static_cast<size_t>(done), at += done;
        }
        return true;
    });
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
#if !defined(__linux__)
    if (left && _service_fd) {
        if (IoSlot* slot = acquire_slot()) {
            const uint32_t zero_len = left < slot->shm_bytes ? static_cast<uint32_t>(left) : slot->shm_bytes;
            memset(slot->shm_buf, 0, zero_len);
            bool ok = true;
            while (left) {
                if (!running()) {
                    ok = false;
                    break;
                }
                const uint32_t batch = left < zero_len ? static_cast<uint32_t>(left) : zero_len;
                if (!io_shm_batch(*slot, false, to, batch)) {
                    ok = false;
                    break;
                }
                to += batch;
                left -= batch;
            }
            release_slot(slot);
            return ok ? kVirtioBlkOk : kVirtioBlkIoError;
        }
    }
#endif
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
