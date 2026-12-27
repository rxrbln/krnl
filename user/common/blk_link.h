// A block device whose server may end and be started again: the descriptor gets the new server under its old number,
// and the writes the old one acknowledged since the last flush, which its cache may have held, are written again.
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "common/klog.h"
#include "common/ring_client.h"
#include "common/shm_map.h"
#include "common/vec.h"

namespace usr {

class BlkLink {
public:
    static constexpr uint32_t kXferBytes = 65536;     // of a replayed write
    static constexpr size_t kLogLimit = 4u << 20;     // a flush of our own empties the log before it grows past it
    static constexpr uint32_t kServeWaitMs = 30000;   // for a new server of the path
    static constexpr uint32_t kStepMs = 50;

    // fd is open on path with flags; a reader only finds the new server
    bool init(abi::IoRing& ring, const char* path, uint32_t flags, int32_t fd) {
        ring_ = &ring, flags_ = flags, fd_ = fd;
        path_.clear();
        for (const char* p = path; *p; ++p) if (!path_.push(*p)) return false;
        if (!path_.push('\0')) return false;
        if (!(flags & abi::kOpenWrite)) return true; // nothing to write again
        const int32_t id = ring_call(ring, make_sqe(abi::OpCode::kShmCreate, 0, 0, kXferBytes, 0, 0x424f));
        if (id <= 0) return false;
        xfer_id_ = static_cast<uint32_t>(id);
        xfer_ = reinterpret_cast<uint8_t*>(shm_map(ring, xfer_id_, kXferBytes));
        return xfer_ != nullptr;
    }
    int32_t fd() const { return fd_; }
    uint32_t reconnects() const { return reconnects_; }

    // One bounded resume attempt. Never replay writes during a health check.
    template<class Check>
    bool reconnect_clean(Check check) {
        if (!log_.empty()) return false;
        const int32_t fd = p9_open(*ring_, path_.data(), flags_);
        if (fd < 0) return false;
        const bool ok = check(fd) && ring_call(*ring_, make_sqe(abi::OpCode::kDup2, static_cast<uint32_t>(fd),
            0, 0, static_cast<uint32_t>(fd_), 0x424d)) == fd_;
        close(*ring_, fd);
        if (ok) ++reconnects_;
        return ok;
    }

    // One read or write of shared memory; data: the bytes of a write as the caller has them, logged once accepted
    int32_t io(const abi::Sqe& sq, const uint8_t* data) {
        for (uint32_t servers = 0;; ++servers) {
            const int32_t r = call_service(*ring_, sq);
            if (r >= 0) {
                if (data && sq.opcode == static_cast<uint8_t>(abi::OpCode::kWrite) && !note(sq.aux[1], data, static_cast<uint32_t>(r)))
                    return abi::kErrNoMem;
                return r;
            }
            if (servers >= kServers || !recover(r)) return r;
        }
    }

    // Requests on shm_id, which the caller has mapped at shm_base
    bool batch(uint32_t shm_id, const uint8_t* shm_base, const BlkBatchReq* reqs, size_t n) {
        for (uint32_t servers = 0;; ++servers) {
            int32_t err = 0;
            if (blk_batch_io(*ring_, fd_, shm_id, reqs, n, &err)) {
                for (size_t i = 0; i < n; ++i)
                    if (reqs[i].is_write && !note(reqs[i].file_offset, shm_base + reqs[i].shm_offset, reqs[i].len)) return false;
                return true;
            }
            if (servers >= kServers || !recover(err)) return false;
        }
    }

    // A flush (kRead of length 0); once it succeeded the server holds nothing of ours that the disk does not have
    int32_t flush(const abi::Sqe& sync) {
        const int32_t r = io(sync, nullptr);
        if (r >= 0) clear();
        return r;
    }

private:
    struct Entry {
        uint64_t off;
        uint32_t len;
        size_t at;
    };
    static constexpr uint32_t kServers = 16; // successors that may end before a request is done

    bool note(uint64_t off, const uint8_t* data, uint32_t len) {
        if (!xfer_) return true; // opened without kOpenWrite
        if (log_bytes_.size() + len > kLogLimit && own_flush() >= 0) clear();
        const size_t at = log_bytes_.size();
        if (!log_bytes_.resize(at + len) || !log_.push(Entry{off, len, at})) return false;
        __builtin_memcpy(log_bytes_.data() + at, data, len);
        return true;
    }
    void clear() {
        log_.clear();
        log_bytes_.clear();
    }
    int32_t own_flush() {
        abi::Sqe sync = make_sqe(abi::OpCode::kRead, static_cast<uint32_t>(fd_), 0, 0, 0, 0x424c);
        sync.flags = abi::kSqeFlagShm;
        sync.aux[0] = xfer_id_;
        return call_service(*ring_, sync);
    }

    // Whether the error came from a server that ended, and a successor took over the descriptor with our writes
    bool recover(int32_t err) {
        if (err != abi::kErrReset && err != abi::kErrInval) return false;
        for (uint32_t servers = 0; servers < kServers; ++servers) {
            int32_t nfd = p9_open(*ring_, path_.data(), flags_);
            // An exclusive descriptor the server still knows: the error was the request's own
            if (err == abi::kErrInval && nfd == abi::kErrBusy) return false;
            for (uint32_t ms = 0; nfd < 0 && ms < kServeWaitMs; ms += kStepMs) {
                sleep_ms(*ring_, kStepMs);
                nfd = p9_open(*ring_, path_.data(), flags_);
            }
            if (nfd < 0) return false;
            const int32_t r = ring_call(*ring_, make_sqe(abi::OpCode::kDup2, static_cast<uint32_t>(nfd), 0, 0, static_cast<uint32_t>(fd_), 0x424d));
            (void)ring_call(*ring_, make_sqe(abi::OpCode::kClose, static_cast<uint32_t>(nfd), 0, 0, 0, 0x424e));
            if (r != fd_) return false;
            ++reconnects_;
            KlogLine(*ring_).s("[blk] ").s(path_.data()).s(": new server, writing ").u(static_cast<uint32_t>(log_.size())).s(" writes again");
            err = replay();
            if (err >= 0) return true;
            if (err != abi::kErrReset && err != abi::kErrInval) return false;
            err = abi::kErrReset; // the successor ended too
        }
        return false;
    }

    int32_t replay() {
        for (const Entry& e : log_) {
            for (uint32_t done = 0; done < e.len;) {
                const uint32_t n = e.len - done < kXferBytes ? e.len - done : kXferBytes;
                __builtin_memcpy(xfer_, log_bytes_.data() + e.at + done, n);
                abi::Sqe wr = make_sqe(abi::OpCode::kWrite, static_cast<uint32_t>(fd_), 0, n, 0, 0x4250);
                wr.flags = abi::kSqeFlagShm | abi::kSqeFlagWaitReply;
                wr.aux[0] = xfer_id_;
                wr.aux[1] = e.off + done;
                const int32_t r = call_service(*ring_, wr);
                if (r != static_cast<int32_t>(n)) return r < 0 ? r : abi::kErrIo;
                done += n;
            }
        }
        if (log_.empty()) return 0;
        const int32_t r = own_flush();
        if (r >= 0) clear();
        return r;
    }

    abi::IoRing* ring_ = nullptr;
    Vec<char> path_;
    uint32_t flags_ = 0;
    int32_t fd_ = -1;
    Vec<Entry> log_;
    Vec<uint8_t> log_bytes_;
    uint32_t xfer_id_ = 0;
    uint8_t* xfer_ = nullptr;
    uint32_t reconnects_ = 0;
};

} // namespace usr
