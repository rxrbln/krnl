// Block devices of blk-srv for programs that make or check a file system
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "common/blk_link.h"
#include "common/disk_size.h"
#include "common/parse_num.h"
#include "common/ring_client.h"
#include "fs/volume.h"
#include "common/volume_io.h"
#include "libc/stdio.h"

namespace usr {

inline bool read_entropy(void* out, size_t len) {
    const int fd = ::open("/dev/urandom", O_RDONLY);
    size_t got = 0;
    if (fd < 0) return false;
    for (ssize_t r; got < len && (r = ::read(fd, static_cast<uint8_t*>(out) + got, len - got)) > 0;) got += static_cast<size_t>(r);
    ::close(fd);
    return got == len;
}

struct BlockDev {
    static constexpr uint32_t kXferBytes = 65536; // limit of blk-srv for a request

    abi::IoRing ring;
    int32_t  fd = -1;
    uint32_t shm_id = 0;
    uint8_t* shm = nullptr;
    uint64_t bytes = 0; // 0: unknown
    uint64_t start = 0; // first sector of a partition
    uint32_t sector = 512;
    BlkLink link; // a new blk-srv gets the writes its predecessor may have lost

    // Exclusive: blk-srv refuses while a mounted file system has this or an overlapping disk or partition. Otherwise an error of the ABI
    int32_t open(const char* path, bool writable) {
        ring_init(ring);
        const int32_t id = ring_call(ring, make_sqe(abi::OpCode::kShmCreate, 0, 0, kXferBytes, 0, 3));
        if (id <= 0) return abi::kErrNoMem;
        shm_id = static_cast<uint32_t>(id);
        shm = reinterpret_cast<uint8_t*>(shm_map(ring, shm_id, kXferBytes));
        if (!shm) return abi::kErrNoMem;
        const uint32_t flags = abi::kOpenRead | (writable ? abi::kOpenWrite : 0u) | abi::kOpenExclusive;
        fd = p9_open(ring, path, flags);
        if (fd < 0) return fd;
        if (!link.init(ring, path, flags, fd)) return abi::kErrNoMem;
        bytes = disk_bytes(path, &start, &sector);
        return 0;
    }

    bool open_or_tell(const char* program, const char* path, bool writable) {
        const int32_t r = open(path, writable);
        if (r != 0) fprintf(stderr, "%s: %s %s\n", program, path, r == abi::kErrBusy ? "is in use (mounted?)" : r == abi::kErrNoMem ? "needs more memory" : "cannot be opened");
        return r == 0;
    }

    int32_t transfer(abi::OpCode op, uint64_t off, uint32_t len) {
        abi::Sqe sq = make_sqe(op, static_cast<uint32_t>(fd), 0, len, 0, 1);
        sq.flags = abi::kSqeFlagShm | abi::kSqeFlagWaitReply;
        sq.aux[0] = shm_id;
        sq.offset = 0;
        sq.aux[1] = off;
        return link.io(sq, op == abi::OpCode::kWrite ? shm : nullptr);
    }

    // Whole sectors
    bool read(uint64_t off, void* buf, size_t len) {
        for (uint32_t n = 0; len > 0; off += n, buf = static_cast<uint8_t*>(buf) + n, len -= n) {
            n = len < kXferBytes ? static_cast<uint32_t>(len) : kXferBytes;
            if ((off & 511u) != 0 || transfer(abi::OpCode::kRead, off, n) != static_cast<int32_t>(n)) return false;
            memcpy(buf, shm, n);
        }
        return true;
    }
    bool write(uint64_t off, const void* buf, size_t len) {
        for (uint32_t n = 0; len > 0; off += n, buf = static_cast<const uint8_t*>(buf) + n, len -= n) {
            n = len < kXferBytes ? static_cast<uint32_t>(len) : kXferBytes;
            if ((off & 511u) != 0) return false;
            memcpy(shm, buf, n);
            if (transfer(abi::OpCode::kWrite, off, n) != static_cast<int32_t>(n)) return false;
        }
        return true;
    }

    // Everything on the drive, then closed
    bool finish() {
        abi::Sqe sync = make_sqe(abi::OpCode::kRead, static_cast<uint32_t>(fd), 0, 0, 0, 8);
        sync.flags = abi::kSqeFlagShm;
        sync.aux[0] = shm_id;
        sync.aux[1] = abi::kBlkSyncDrive;
        const int32_t r = link.flush(sync);
        ring_call(ring, make_sqe(abi::OpCode::kClose, static_cast<uint32_t>(fd), 0, 0, 0, 7));
        fd = -1;
        return r >= 0;
    }

    VolumeIo io() {
        return VolumeIo{this, [](void* c, uint64_t off, void* buf, size_t len) { return static_cast<BlockDev*>(c)->read(off, buf, len); },
                        [](void* c, uint64_t off, const void* buf, size_t len) { return static_cast<BlockDev*>(c)->write(off, buf, len); },
                        [](void*, const char* line, size_t len) { printf("%.*s\n", static_cast<int>(len), line); }};
    }

    // What is on the volume now, nullptr if that is unknown
    const char* content() {
        Vec<uint8_t> b;
        if (!b.resize(volume::kProbeBytes)) return nullptr;
        for (size_t at = 0; at < b.size(); at += 4096u) { // a small one ends before
            if (!read(at, b.data() + at, 4096u)) memset(b.data() + at, 0, 4096u);
        }
        return volume::content(b.data());
    }

    bool may_overwrite(const char* program, const char* path, const char* force) {
        const char* const there = content();
        if (there) fprintf(stderr, "%s: %s has %s, use %s to overwrite it\n", program, path, there, force);
        return !there;
    }
};

// Shared open -> check/repair -> finish -> damaged-hint driver for fsck.* utilities.
template <class Fn>
inline int run_fsck_dev(const char* program, const char* path, bool repair, const char* damaged_hint, Fn&& fn) {
    BlockDev d;
    if (!d.open_or_tell(program, path, repair)) return kFsckFailed;
    int status = fn(d.io());
    if (!d.finish() && repair) status = kFsckFailed;
    if (status == kFsckDamaged && !repair && damaged_hint) printf("%s\n", damaged_hint);
    return status;
}

} // namespace usr
