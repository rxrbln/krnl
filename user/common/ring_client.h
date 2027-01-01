// Header-only IoRing client, Plan 9 VFS, SHM mapping, and IPC helpers
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "abi/fmt.h"
#include "abi/ring.h"
#include "abi/syscall.h"
#include "abi/vdso.h"

namespace usr {

using abi::fmt_append;
using abi::fmt_buf;

inline void ring_init(abi::IoRing& ring) {
    ring.sq_head = 0;
    ring.sq_tail = 0;
    ring.cq_head = 0;
    ring.cq_tail = 0;
    ring.capacity = abi::kRingCapacity;
    ring.mask = abi::kRingMask;
}

// Enters the kernel. On an error the calls it did not take are dropped, so none runs later unasked.
inline intptr_t ring_enter(abi::IoRing& ring) {
    const intptr_t r = abi::sys_ring_enter(&ring, 0);
    if (r < 0) ring.sq_tail = ring.sq_head;
    return r;
}

// 0, or why there is no room for sqe
inline intptr_t ring_push_result(abi::IoRing& ring, const abi::Sqe& sqe) {
    if (ring.sq_tail - abi::atomic_load_acq(&ring.sq_head) > ring.mask) {
        const intptr_t r = ring_enter(ring);
        if (r < 0) return r;
        if (ring.sq_tail - abi::atomic_load_acq(&ring.sq_head) > ring.mask) return abi::kErrWouldBlock;
    }
    const uint32_t tail = ring.sq_tail;
    abi::Sqe& dst = ring.sq[tail & ring.mask];
    dst.opcode    = sqe.opcode;
    dst.flags     = sqe.flags;
    dst.reserved  = sqe.reserved;
    dst.handle    = sqe.handle;
    dst.offset    = sqe.offset;
    dst.addr      = sqe.addr;
    dst.len       = sqe.len;
    dst.op_flags  = sqe.op_flags;
    dst.user_data = sqe.user_data;
    dst.aux[0]    = sqe.aux[0];
    dst.aux[1]    = sqe.aux[1];
    dst.aux[2]    = sqe.aux[2];
    abi::atomic_store_rel(&ring.sq_tail, tail + 1);
    return 0;
}

inline bool ring_push(abi::IoRing& ring, const abi::Sqe& sqe) { return ring_push_result(ring, sqe) >= 0; }

inline bool ring_pop_cqe(abi::IoRing& ring, abi::Cqe& out) {
    const uint32_t head = ring.cq_head;
    const uint32_t tail = abi::atomic_load_acq(&ring.cq_tail);
    if (head == tail) {
        return false;
    }
    out = ring.cq[head & ring.mask];
    abi::atomic_store_rel(&ring.cq_head, head + 1);
    return true;
}

// Takes the newest completion with user_data: an older one belongs to the call that a signal handler interrupted.
inline bool ring_pop_cqe_for(abi::IoRing& ring, uint32_t user_data, abi::Cqe& out) {
    const uint32_t head = ring.cq_head;
    for (uint32_t at = abi::atomic_load_acq(&ring.cq_tail); at-- != head;) {
        const abi::Cqe candidate = ring.cq[at & ring.mask];
        if (candidate.user_data != user_data) continue;
        for (uint32_t move = at; move != head; --move) ring.cq[move & ring.mask] = ring.cq[(move - 1) & ring.mask];
        abi::atomic_store_rel(&ring.cq_head, head + 1);
        out = candidate;
        return true;
    }
    return false;
}

inline size_t cstr_len(const char* s) {
    size_t n = 0;
    while (s[n] != '\0') {
        ++n;
    }
    return n;
}

inline void set_serve_fstype(abi::Sqe& sq, const char* name) {
    sq.aux[0] = reinterpret_cast<uintptr_t>(name);
    sq.aux[1] = name ? cstr_len(name) : 0u;
}

inline abi::Sqe make_sqe(abi::OpCode op,
                         uint32_t handle,
                         uint64_t addr,
                         uint64_t len,
                         uint32_t op_flags,
                         uint32_t user_data) {
    abi::Sqe sqe;
    sqe.opcode = static_cast<uint8_t>(op);
    sqe.flags = 0;
    sqe.reserved = 0;
    sqe.handle = handle;
    sqe.offset = 0;
    sqe.addr = addr;
    sqe.len = len;
    sqe.op_flags = op_flags;
    sqe.user_data = user_data;
    sqe.aux[0] = 0;
    sqe.aux[1] = 0;
    sqe.aux[2] = 0;
    return sqe;
}

// kServe of a path that others than root may open, by its permissions
inline abi::Sqe with_mode(abi::Sqe serve, uint32_t mode, uint32_t gid = 0) {
    serve.offset = abi::kServeMode | mode | static_cast<uint64_t>(gid) << 16;
    return serve;
}

inline int32_t ring_call_cqe(abi::IoRing& ring, const abi::Sqe& sqe, uint32_t* out_flags) {
    if (const intptr_t r = ring_push_result(ring, sqe); r < 0) return static_cast<int32_t>(r);
    do {
        // Only calls that handlers left by siglongjmp() leave so many: the oldest goes.
        if (abi::atomic_load_acq(&ring.cq_tail) - ring.cq_head > ring.mask) abi::atomic_store_rel(&ring.cq_head, ring.cq_head + 1);
        if (const intptr_t r = ring_enter(ring); r < 0) return static_cast<int32_t>(r);
    } while (ring.sq_head != ring.sq_tail);
    abi::Cqe cqe;
    if (!ring_pop_cqe_for(ring, sqe.user_data, cqe)) return abi::kErrInval;
    if (out_flags) *out_flags = cqe.flags;
    return cqe.result;
}

inline int32_t ring_call(abi::IoRing& ring, const abi::Sqe& sqe) {
    return ring_call_cqe(ring, sqe, nullptr);
}

inline int32_t cap_mint(abi::IoRing& ring, uint64_t tag, uint32_t rights = 0) {
    abi::Sqe s = make_sqe(abi::OpCode::kCap, 0, 0, 0, abi::kCapMint, 210);
    s.aux[0] = tag;
    s.aux[1] = rights;
    return ring_call(ring, s);
}

inline int32_t cap_inspect(abi::IoRing& ring, uint32_t fd, uint64_t* out_tag) {
    abi::Sqe s = make_sqe(abi::OpCode::kCap, fd, reinterpret_cast<uintptr_t>(out_tag), 0, abi::kCapInspect, 211);
    return ring_call(ring, s);
}

// A kIpcRecv that blocked returns kErrAgain whatever ended the wait; the second call tells. The result is the size of
// a message, 0 for an interrupt, log text or a changed word, and kErrAgain after the timeout.
inline int32_t ipc_recv(abi::IoRing& ring, const abi::Sqe& recv) {
    const int32_t r = ring_call(ring, recv);
    return r == abi::kErrAgain && (recv.op_flags & abi::kIpcRecvNoWait) == 0 ? ring_call(ring, recv) : r;
}

// For a server that answers nobody for seconds: its clients go on waiting (abi::kReplyWorking)
inline void still_working(abi::IoRing& ring) {
    abi::Sqe s = make_sqe(abi::OpCode::kIpcReply, 0, 0, 0, 0, 0);
    s.aux[0] = abi::kReplyWorking;
    ring_call(ring, s);
}

// A new SHM object of any size the address space holds; returns its id, or an error (<= 0)
inline int32_t shm_create(abi::IoRing& ring, size_t bytes, uint32_t flags = 0) {
    return ring_call(ring, make_sqe(abi::OpCode::kShmCreate, 0, 0, bytes, flags, 199));
}

// Maps SHM object id at a kernel-chosen VA (len 0 = whole object); returns the VA or 0.
// bytes_out receives the mapped length: len capped to the object size.
inline uintptr_t shm_map(abi::IoRing& ring, uint32_t id, size_t len = 0, uint32_t flags = 0,
                         uint64_t* bytes_out = nullptr) {
    uint64_t va = 0;
    abi::Sqe sqe = make_sqe(abi::OpCode::kShmMap, id, 0, len, flags, 200);
    sqe.aux[0] = reinterpret_cast<uintptr_t>(&va);
    sqe.aux[1] = reinterpret_cast<uintptr_t>(bytes_out);
    return ring_call(ring, sqe) == 0 ? static_cast<uintptr_t>(va) : 0;
}

inline int32_t shm_unmap(abi::IoRing& ring, uint32_t id, uint32_t flags = 0) {
    return ring_call(ring, make_sqe(abi::OpCode::kShmUnmap, id, 0, 0, flags, 201));
}

// Scoped view over a single subpath carried by an IpcMsg (either inline in
// msg.data for short paths or via a kernel-owned SHM object when kIpcFlagPathShm
// is set). Unmaps any temporary path SHM on destruction so servers never leak slots.
class IpcPathView {
public:
    IpcPathView(abi::IoRing& ring, const abi::IpcMsg& msg) : ring_(ring) {
        if ((msg.reserved & abi::kIpcFlagPathShm) != 0) {
            if (msg.shm_id == 0 || msg.len >= abi::kPathMax) return;
            uint64_t mapped_size = 0;
            const uintptr_t va = shm_map(ring_, msg.shm_id, 0, 0, &mapped_size);
            if (va == 0) return;
            mapped_id_ = msg.shm_id;
            if (static_cast<uint64_t>(msg.shm_offset) > mapped_size ||
                static_cast<uint64_t>(msg.len) > mapped_size - msg.shm_offset) {
                return;
            }
            ptr_ = reinterpret_cast<const char*>(va) + msg.shm_offset;
            len_ = msg.len;
            ok_ = true;
        } else {
            ptr_ = msg.data;
            len_ = (msg.len < sizeof(msg.data)) ? msg.len : (sizeof(msg.data) - 1u);
            ok_ = true;
        }
    }

    ~IpcPathView() {
        if (mapped_id_ != 0) {
            shm_unmap(ring_, mapped_id_);
        }
    }

    IpcPathView(const IpcPathView&) = delete;
    IpcPathView& operator=(const IpcPathView&) = delete;

    bool ok() const { return ok_; }
    const char* data() const { return ptr_; }
    size_t len() const { return len_; }

private:
    abi::IoRing& ring_;
    uint32_t mapped_id_ = 0;
    const char* ptr_ = "";
    size_t len_ = 0;
    bool ok_ = false;
};

// Scoped view over (src, dst) subpaths carried by a kRename IpcMsg.
class IpcRenamePaths {
public:
    IpcRenamePaths(abi::IoRing& ring, const abi::IpcMsg& msg) : ring_(ring) {
        const size_t sl = msg.len;
        const size_t dl = static_cast<size_t>(msg.file_offset);
        if (sl == 0 || sl >= abi::kPathMax || dl == 0 || dl >= abi::kPathMax) return;
        if ((msg.reserved & abi::kIpcFlagPathShm) != 0) {
            if (msg.shm_id == 0) return;
            uint64_t mapped_size = 0;
            const uintptr_t va = shm_map(ring_, msg.shm_id, 0, 0, &mapped_size);
            if (va == 0) return;
            mapped_id_ = msg.shm_id;
            if (static_cast<uint64_t>(msg.shm_offset) > mapped_size ||
                sl + 1u + dl > mapped_size - msg.shm_offset) {
                return;
            }
            const char* base = reinterpret_cast<const char*>(va) + msg.shm_offset;
            src_ = base;
            slen_ = sl;
            dst_ = base + sl + 1u;
            dlen_ = dl;
            ok_ = true;
        } else {
            if (sl + 1u + dl >= sizeof(msg.data)) return;
            src_ = msg.data;
            slen_ = sl;
            dst_ = msg.data + sl + 1u;
            dlen_ = dl;
            ok_ = true;
        }
    }

    ~IpcRenamePaths() {
        if (mapped_id_ != 0) {
            shm_unmap(ring_, mapped_id_);
        }
    }

    IpcRenamePaths(const IpcRenamePaths&) = delete;
    IpcRenamePaths& operator=(const IpcRenamePaths&) = delete;

    bool ok() const { return ok_; }
    const char* src() const { return src_; }
    size_t slen() const { return slen_; }
    const char* dst() const { return dst_; }
    size_t dlen() const { return dlen_; }

private:
    abi::IoRing& ring_;
    uint32_t mapped_id_ = 0;
    const char* src_ = "";
    size_t slen_ = 0;
    const char* dst_ = "";
    size_t dlen_ = 0;
    bool ok_ = false;
};

// Batched server Reply+Recv in a single sys_ring_enter (L4 ReplyWait equivalent):
// submits optional kIpcReply + kIpcRecv together, cutting server traps per RPC in half
// and enabling immediate direct IPC handoff when the receive queue is empty.
inline int32_t ipc_reply_and_recv(abi::IoRing& ring, const abi::Sqe& recv, const abi::Sqe* reply,
                                  uint32_t* out_flags = nullptr) {
    if (reply) ring_push(ring, *reply);
    ring_push(ring, recv);
    if (const intptr_t r = ring_enter(ring); r < 0) return static_cast<int32_t>(r);
    int32_t recv_res = abi::kErrAgain;
    abi::Cqe cqe;
    while (ring_pop_cqe(ring, cqe)) {
        if (cqe.user_data == recv.user_data) {
            recv_res = cqe.result;
            if (out_flags) *out_flags = cqe.flags;
        }
    }
    return recv_res;
}

inline int32_t ipc_reply_and_recv(abi::IoRing& ring, const abi::Sqe& recv, bool has_reply, uint32_t reply_req_id, uint32_t reply_status,
                                  uintptr_t reply_addr = 0, uint32_t reply_len = 0, uint32_t* out_flags = nullptr) {
    const abi::Sqe reply = make_sqe(abi::OpCode::kIpcReply, reply_req_id, reply_addr, reply_len, reply_status, 240);
    return ipc_reply_and_recv(ring, recv, has_reply ? &reply : nullptr, out_flags);
}

inline int32_t ipc_reply_and_recv(abi::IoRing& ring, uint32_t recv_ep, abi::IpcMsg* msg_out, const abi::Sqe* reply) {
    return ipc_reply_and_recv(ring, make_sqe(abi::OpCode::kIpcRecv, recv_ep, reinterpret_cast<uintptr_t>(msg_out), sizeof(*msg_out), 0, 241), reply);
}

inline int32_t ipc_reply_and_recv(abi::IoRing& ring, uint32_t recv_ep, abi::IpcMsg* msg_out,
                                  bool has_reply, uint32_t reply_req_id, uint32_t reply_status,
                                  uintptr_t reply_addr = 0, uint32_t reply_len = 0) {
    return ipc_reply_and_recv(ring, make_sqe(abi::OpCode::kIpcRecv, recv_ep, reinterpret_cast<uintptr_t>(msg_out), sizeof(*msg_out), 0, 241),
                              has_reply, reply_req_id, reply_status, reply_addr, reply_len);
}

// Contiguous zeroed DMA memory, mapped write-combining, of at most abi::kDmaAllocMaxPages pages that end at or below
// `below` (0: anywhere)
inline bool dma_alloc_wc(abi::IoRing& ring, uint64_t bytes, uint64_t below, uint8_t*& cpu, uint64_t& bus) {
    bytes = (bytes + 4095) & ~uint64_t{4095};
    if (!bytes || bytes > uint64_t{abi::kDmaAllocMaxPages} * 4096) return false;
    uint64_t pa = 0, va = 0;
    abi::Sqe q = make_sqe(abi::OpCode::kDmaAlloc, 0, 0, static_cast<uint32_t>(bytes), abi::kDmaWc, 0);
    q.aux[0] = reinterpret_cast<uintptr_t>(&pa), q.aux[1] = reinterpret_cast<uintptr_t>(&va), q.aux[2] = below;
    if (ring_call(ring, q) != 0 || !pa || !va || (below && pa + bytes > below)) return false;
    cpu = reinterpret_cast<uint8_t*>(static_cast<uintptr_t>(va)), bus = pa;
    __builtin_memset(cpu, 0, bytes);
    return true;
}

// The call that sleeps returns kErrAgain; unless it is repeated, the next sleep finds its deadline passed and ends at once
inline void sleep_ms(abi::IoRing& ring, uint32_t ms) {
    const abi::Sqe sqe = make_sqe(abi::OpCode::kSleep, 0, 0, 0, ms, 0);
    while (ring_call(ring, sqe) == abi::kErrAgain) {}
}

// A call answered by a service returns kErrAgain until reissued after the reply (or a full queue drains).
inline int32_t call_service(abi::IoRing& ring, const abi::Sqe& sqe) {
    int32_t r = ring_call(ring, sqe);
    for (uint32_t i = 0; r == abi::kErrAgain; ++i) {
        if (i) (void)ring_call(ring, make_sqe(abi::OpCode::kYield, 0, 0, 0, 0, 0)); // the reply is usually ready
        r = ring_call(ring, sqe);
    }
    return r;
}

struct BlkBatchReq {
    bool     is_write;
    uint32_t shm_offset;
    uint64_t file_offset;
    uint32_t len;
};

// Submits 1..count SHM kRead/kWrite SQEs on an open block/service fd in chunks of up to
// (abi::kRingCapacity - 1) SQEs per sys_ring_enter using kernel try_open_fd_io_batch().
// Returns true iff every request completed with result == len; err gets the result of a failed one.
inline bool blk_batch_io(abi::IoRing& ring, int32_t fd, uint32_t shm_id,
                         const BlkBatchReq* reqs, size_t count, int32_t* err = nullptr) {
    if (!reqs || count == 0) return true;
    constexpr size_t kMaxChunk = abi::kRingCapacity - 1u;
    constexpr uint64_t kTagBase = 0x52420000ULL;
    size_t pos = 0;
    while (pos < count) {
        const size_t n = (count - pos < kMaxChunk) ? (count - pos) : kMaxChunk;
        if (n == 1u) {
            const BlkBatchReq& r = reqs[pos];
            abi::Sqe sq = make_sqe(r.is_write ? abi::OpCode::kWrite : abi::OpCode::kRead,
                                   static_cast<uint32_t>(fd), 0, r.len, 0, kTagBase);
            sq.flags = abi::kSqeFlagShm | abi::kSqeFlagWaitReply;
            sq.offset = r.shm_offset;
            sq.aux[0] = shm_id;
            sq.aux[1] = r.file_offset;
            if (const int32_t res = call_service(ring, sq); res != static_cast<int32_t>(r.len)) {
                if (err) *err = res;
                return false;
            }
            ++pos;
            continue;
        }
        // Loop devices translate these requests individually, so reads also need in-place retries.
        for (size_t i = 0; i < n; ++i) {
            const BlkBatchReq& r = reqs[pos + i];
            abi::Sqe sq = make_sqe(r.is_write ? abi::OpCode::kWrite : abi::OpCode::kRead,
                                   static_cast<uint32_t>(fd), 0, r.len, 0, kTagBase + i);
            sq.flags = abi::kSqeFlagShm | abi::kSqeFlagWaitReply;
            sq.offset = r.shm_offset;
            sq.aux[0] = shm_id;
            sq.aux[1] = r.file_offset;
            ring_push(ring, sq);
        }
        size_t got = 0;
        bool ok = true;
        while (got < n) {
            if (const intptr_t r = ring_enter(ring); r < 0) {
                if (err) *err = static_cast<int32_t>(r);
                return false;
            }
            abi::Cqe cqe;
            while (ring_pop_cqe(ring, cqe)) {
                if (cqe.user_data >= kTagBase && cqe.user_data < kTagBase + n) {
                    const size_t idx = static_cast<size_t>(cqe.user_data - kTagBase);
                    if (cqe.result != static_cast<int32_t>(reqs[pos + idx].len)) {
                        if (err && ok) *err = cqe.result;
                        ok = false;
                    }
                    ++got;
                }
            }
        }
        if (!ok) return false;
        pos += n;
    }
    return true;
}

inline int32_t p9_open(abi::IoRing& ring, const char* path, uint32_t flags) {
    return call_service(ring, make_sqe(abi::OpCode::kOpen, 0, reinterpret_cast<uintptr_t>(path),
                                       static_cast<uint32_t>(cstr_len(path)), flags, 1));
}

// Opens the program that `start`, a kSpawn or kExec, is to run, and sets its operands. The caller closes the
// descriptor after the call.
inline int32_t open_program(abi::IoRing& ring, const char* path, abi::Sqe& start) {
    const int32_t fd = p9_open(ring, path, abi::kOpenRead | abi::kOpenExec | abi::kOpenCloseOnExec);
    if (fd < 0) return fd;
    abi::StatInfo st{};
    abi::Sqe sq = make_sqe(abi::OpCode::kStat, static_cast<uint32_t>(fd), 0, 0, 0, 1);
    sq.aux[0] = reinterpret_cast<uintptr_t>(&st);
    int32_t r = call_service(ring, sq);
    if (r >= 0 && (st.kind != 1 || st.size < 52u)) r = abi::kErrInval;
    if (r < 0) {
        ring_call(ring, make_sqe(abi::OpCode::kClose, static_cast<uint32_t>(fd), 0, 0, 0, 1));
        return r;
    }
    start.addr = static_cast<uint32_t>(fd);
    start.len = static_cast<uint32_t>(st.size);
    start.op_flags |= abi::kSpawnElfFile;
    return fd;
}

// Swaps a probed device fd for an exclusive claim, as a mounted filesystem: blk-srv then refuses mkfs and other
// exclusive opens of overlapping disks and partitions. Returns the new fd, or an error with probe_fd still open.
inline int32_t claim_device(abi::IoRing& ring, const char* path, uint32_t flags, int32_t probe_fd) {
    const int32_t fd = p9_open(ring, path, flags | abi::kOpenExclusive);
    if (fd >= 0) ring_call(ring, make_sqe(abi::OpCode::kClose, static_cast<uint32_t>(probe_fd), 0, 0, 0, 1));
    return fd;
}

inline int32_t p9_read(abi::IoRing& ring, int32_t fd, void* buf, size_t len) {
    return ring_call(ring, make_sqe(abi::OpCode::kRead, static_cast<uint32_t>(fd),
                                    reinterpret_cast<uintptr_t>(buf),
                                    static_cast<uint32_t>(len), 0, 2));
}

inline void queue_write(abi::IoRing& ring, int32_t fd, const char* msg, uint64_t tag) {
    ring_push(ring, make_sqe(abi::OpCode::kWrite, static_cast<uint32_t>(fd),
                             reinterpret_cast<uintptr_t>(msg),
                             static_cast<uint32_t>(cstr_len(msg)), 0, tag));
}

inline void queue_close(abi::IoRing& ring, int32_t fd, uint64_t tag) {
    ring_push(ring, make_sqe(abi::OpCode::kClose, static_cast<uint32_t>(fd),
                             0, 0, 0, tag));
}

inline void queue_exit(abi::IoRing& ring, uint32_t code) {
    ring_push(ring, make_sqe(abi::OpCode::kExit, 0, 0, 0, code, 0));
}

// The part of a server-generated text at a read's file offset; NUL-terminated when it fits, so a
// reader that loops over the offset ends at the text's end.
inline size_t read_slice(const char* text, size_t len, uint64_t off, char* dst, size_t cap) {
    const size_t avail = off < len ? len - static_cast<size_t>(off) : 0;
    const size_t n = avail < cap ? avail : cap;
    for (size_t i = 0; i < n; ++i) dst[i] = text[off + i];
    if (n < cap) dst[n] = '\0';
    return n;
}

// Offset and length of that part, for replies that carry the bytes inline.
inline size_t read_window(size_t len, uint64_t off, size_t cap, size_t* start) {
    *start = off < len ? static_cast<size_t>(off) : len;
    return len - *start < cap ? len - *start : cap;
}

inline size_t append_str(char* out, size_t pos, const char* s) {
    while (*s != '\0') {
        out[pos++] = *s++;
    }
    return pos;
}

inline size_t append_uint(char* out, size_t pos, uint64_t value) {
    char tmp[21];
    size_t n = 0;
    // PIDs and most service counters fit in 32 bits. Only use software
    // division while the remaining digits actually need the wider type.
    while (value > UINT32_MAX) {
        tmp[n++] = static_cast<char>('0' + (value % 10u));
        value /= 10u;
    }
    uint32_t rest = static_cast<uint32_t>(value);
    do {
        tmp[n++] = static_cast<char>('0' + rest % 10u);
        rest /= 10u;
    } while (rest != 0);
    for (size_t i = 0; i < n; ++i) {
        out[pos++] = tmp[n - 1 - i];
    }
    return pos;
}

// The stack pointer a thread starts with on this memory
inline uintptr_t stack_start(void* stack, size_t size) {
#if defined(__hppa__) // grows upward, a frame begins with the 64 bytes below its sp
    (void)size;
    return (reinterpret_cast<uintptr_t>(stack) + 127u) & ~uintptr_t{63};
#else
    return (reinterpret_cast<uintptr_t>(stack) + size) & ~uintptr_t{63};
#endif
}

// tid, if given, receives the thread's id before it runs; thread_exit() clears and wakes it.
inline int32_t thread_spawn(abi::IoRing& ring, uintptr_t entry, uintptr_t stack_top, uintptr_t arg0,
                            uintptr_t tls = 0, volatile uint32_t* tid = nullptr) {
    abi::Sqe sqe = make_sqe(abi::OpCode::kThreadSpawn, 0, entry, 0, 0, 150);
    sqe.offset = reinterpret_cast<uintptr_t>(tid);
    sqe.aux[0] = stack_top;
    sqe.aux[1] = arg0;
    sqe.aux[2] = tls;
    return ring_call(ring, sqe);
}

[[noreturn]] inline void thread_exit(abi::IoRing& ring, volatile uint32_t* tid = nullptr) {
    for (;;) ring_call(ring, make_sqe(abi::OpCode::kThreadExit, 0, reinterpret_cast<uintptr_t>(tid), 0, 0, 153));
}

// Returns after a wake, when *addr is not `expected`, after ms (0 = no limit), or for no reason.
inline int32_t futex_wait(abi::IoRing& ring, volatile uint32_t* addr, uint32_t expected, uint32_t ms = 0) {
    abi::Sqe sqe = make_sqe(abi::OpCode::kFutexWait, 0, reinterpret_cast<uintptr_t>(addr), sizeof(uint32_t), expected, 151);
    sqe.aux[0] = ms;
    return ring_call(ring, sqe);
}

inline int32_t futex_wake(abi::IoRing& ring, volatile uint32_t* addr, uint32_t max_wake = 1) {
    return ring_call(ring, make_sqe(abi::OpCode::kFutexWake, 0,
                                    reinterpret_cast<uintptr_t>(addr), sizeof(uint32_t), max_wake, 152));
}

// Without contention it takes no system call.
struct Mutex {
    volatile uint32_t state{0}; // 0 free, 1 held, 2 held and waited for

    bool try_lock() {
        uint32_t is = 0;
        return __atomic_compare_exchange_n(&state, &is, 1u, false, __ATOMIC_ACQUIRE, __ATOMIC_RELAXED);
    }
    void lock(abi::IoRing& ring) {
        if (try_lock()) return;
        while (__atomic_exchange_n(&state, 2u, __ATOMIC_ACQUIRE) != 0u) futex_wait(ring, &state, 2u);
    }
    void unlock(abi::IoRing& ring) {
        if (__atomic_exchange_n(&state, 0u, __ATOMIC_RELEASE) == 2u) futex_wake(ring, &state, 1u);
    }
    void reset() { state = 0; } // in a fork child: the holder is not there
};

// Microseconds since boot from fd, an open /dev/time ("uptime_ms=... ticks=... us=<n>"), 0 without a clock
inline bool clock_monotonic(abi::IoRing& ring, uint64_t* out_sec, uint32_t* out_nsec) {
    if (abi::vdso_monotonic_timespec(out_sec, out_nsec)) return true;
    abi::ClockTime ct{};
    if (ring_call(ring, make_sqe(abi::OpCode::kClock, 0, reinterpret_cast<uintptr_t>(&ct), sizeof(ct), 0, 0)) == abi::kErrOk) {
        *out_sec = ct.sec;
        *out_nsec = ct.nsec;
        return true;
    }
    return false;
}

inline uint64_t clock_us_of(abi::IoRing& ring, int32_t fd) {
    uint64_t sec = 0;
    uint32_t nsec = 0;
    if (clock_monotonic(ring, &sec, &nsec)) return sec * 1000000ULL + (nsec / 1000u);
    char buf[96]{};
    const int32_t n = p9_read(ring, fd, buf, sizeof(buf) - 1u);
    uint64_t us = 0;
    for (int32_t i = 0; i + 3 < n; ++i) {
        if (buf[i] != 'u' || buf[i + 1] != 's' || buf[i + 2] != '=' || (i && buf[i - 1] != ' ')) continue;
        for (int32_t j = i + 3; j < n && buf[j] >= '0' && buf[j] <= '9'; ++j) us = us * 10u + static_cast<uint64_t>(buf[j] - '0');
        break;
    }
    return us;
}

inline uint64_t clock_us(abi::IoRing& ring) {
    uint64_t sec = 0;
    uint32_t nsec = 0;
    if (clock_monotonic(ring, &sec, &nsec)) return sec * 1000000ULL + (nsec / 1000u);
    const int32_t fd = p9_open(ring, "/dev/time", abi::kOpenRead);
    if (fd < 0) return 0;
    const uint64_t us = clock_us_of(ring, fd);
    ring_call(ring, make_sqe(abi::OpCode::kClose, static_cast<uint32_t>(fd), 0, 0, 0, 0));
    return us;
}

inline uint64_t realtime_sec(abi::IoRing& ring) {
    abi::ClockTime now{};
    (void)ring_call(ring, make_sqe(abi::OpCode::kClock, 0, reinterpret_cast<uintptr_t>(&now), sizeof(now), abi::kClockRealtime, 0));
    return now.sec;
}

// Resolve the mountpoint serving `path` via kStatMount.
inline int32_t find_mount(abi::IoRing& ring, const char* path, char (&mount)[abi::kPathMax]) {
    auto sq = make_sqe(abi::OpCode::kStat, 0, reinterpret_cast<uintptr_t>(path),
                       static_cast<uint32_t>(cstr_len(path)), abi::kStatMount, 1);
    sq.aux[0] = reinterpret_cast<uintptr_t>(mount);
    sq.aux[1] = sizeof(mount);
    return call_service(ring, sq);
}

} // namespace usr

#include "shm_map.h"
