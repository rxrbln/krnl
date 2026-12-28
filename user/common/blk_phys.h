// Physical byte-offset block-device I/O over BlkLink + SHM bounce buffer for filesystem servers
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "common/blk_link.h"
#include "common/klog.h"
#include "common/ring_client.h"

namespace usr {

struct BlkPhysIo {
#if __SIZEOF_POINTER__ == 8 && !defined(__sparc__) && !defined(__mips__)
    static constexpr size_t kShmSize = 262144u;
#else
    static constexpr size_t kShmSize = 65536u;
#endif

    abi::IoRing* ring = nullptr;
    int32_t      blk_fd = -1;
    uint32_t     blk_shm_id = 0;
    uint8_t*     blk_shm = nullptr;
    BlkLink      link;

    bool init(abi::IoRing& r, const char* dev_path, uint32_t open_flags, int32_t fd) {
        ring = &r;
        blk_fd = fd;
        const int32_t sid = ring_call(r, make_sqe(abi::OpCode::kShmCreate, 0, 0, static_cast<uint32_t>(kShmSize), 0, 102));
        if (sid <= 0) return false;
        blk_shm_id = static_cast<uint32_t>(sid);
        blk_shm = reinterpret_cast<uint8_t*>(shm_map(r, blk_shm_id, static_cast<uint32_t>(kShmSize)));
        if (!blk_shm) return false;
        return link.init(r, dev_path, open_flags, fd);
    }

    bool read_phys(uint64_t phys_off, uint8_t* out, size_t len) {
        if (blk_fd < 0 || !blk_shm) return false;
        size_t done = 0;
        while (done < len) {
            const uint64_t cur = phys_off + done;
            const uint64_t sec_off = cur & ~511ULL;
            const size_t in_sec = static_cast<size_t>(cur & 511ULL);
            const size_t want = len - done;
            size_t read_len = (in_sec + want + 511u) & ~static_cast<size_t>(511u);
            if (read_len > kShmSize) read_len = kShmSize;

            const BlkBatchReq req{false, 0u, sec_off, static_cast<uint32_t>(read_len)};
            if (!link.batch(blk_shm_id, blk_shm, &req, 1u)) return false;

            size_t take = read_len - in_sec;
            if (take > want) take = want;
            __builtin_memcpy(out + done, blk_shm + in_sec, take);
            done += take;
        }
        return true;
    }

    bool write_phys(uint64_t phys_off, const uint8_t* src, size_t len) {
        if (blk_fd < 0 || !blk_shm) return false;
        size_t done = 0;
        while (done < len) {
            const uint64_t cur = phys_off + done;
            const uint64_t sec_off = cur & ~511ULL;
            const size_t in_sec = static_cast<size_t>(cur & 511ULL);
            const size_t want = len - done;
            size_t io_len = (in_sec + want + 511u) & ~static_cast<size_t>(511u);
            if (io_len > kShmSize) io_len = kShmSize;
            size_t take = io_len - in_sec;
            if (take > want) take = want;

            // Preserve unaligned head/tail bytes via RMW when not 512-byte aligned.
            if (in_sec != 0u || (in_sec + take) != io_len) {
                const BlkBatchReq rreq{false, 0u, sec_off, static_cast<uint32_t>(io_len)};
                if (!link.batch(blk_shm_id, blk_shm, &rreq, 1u)) return false;
            }
            __builtin_memcpy(blk_shm + in_sec, src + done, take);
            const BlkBatchReq wreq{true, 0u, sec_off, static_cast<uint32_t>(io_len)};
            if (!link.batch(blk_shm_id, blk_shm, &wreq, 1u)) return false;
            done += take;
        }
        return true;
    }

    bool sync() {
        if (blk_fd < 0) return false;
        abi::Sqe sq = make_sqe(abi::OpCode::kRead, static_cast<uint32_t>(blk_fd), 0, 0, 0, 302);
        sq.flags = abi::kSqeFlagShm;
        sq.aux[0] = blk_shm_id;
        sq.aux[1] = abi::kBlkSyncDrive;
        const int32_t r = link.flush(sq);
        return r >= 0 || r == abi::kErrNotImpl;
    }

    uint64_t now_sec() const {
        return ring ? realtime_sec(*ring) : 0ULL;
    }

    void log(const char* msg) const {
        if (ring && msg) KlogLine(*ring).s(msg);
    }

    static bool read_cb(void* ctx, uint64_t off, uint8_t* out, size_t len) {
        return ctx && static_cast<BlkPhysIo*>(ctx)->read_phys(off, out, len);
    }
    static bool write_cb(void* ctx, uint64_t off, const uint8_t* src, size_t len) {
        return ctx && static_cast<BlkPhysIo*>(ctx)->write_phys(off, src, len);
    }
    static bool sync_cb(void* ctx) {
        return ctx && static_cast<BlkPhysIo*>(ctx)->sync();
    }
    static uint64_t now_cb(void* ctx) {
        return ctx ? static_cast<BlkPhysIo*>(ctx)->now_sec() : 0ULL;
    }
    static void log_cb(void* ctx, const char* msg) {
        if (ctx) static_cast<BlkPhysIo*>(ctx)->log(msg);
    }
};

} // namespace usr
