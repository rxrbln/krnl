// File-backed loop block device server exposing /dev/loop.ctl, /dev/loop<n>, /dev/loop<n>.parts, /dev/loop<n>p<m>
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "abi/endian.h"
#include "abi/modinfo.h"
#include "blk-srv/partitions.h"
#include "common/klog.h"
#include "common/ring_client.h"
#include "common/shm_map.h"
#include "common/stop.h"
#include "common/vec.h"
#include "drivers/blk_drv.h"
#include "usr/usr.h"

KRNL_MOD_NAME("loop-srv");
KRNL_MOD_ROLE("blk");

namespace {

constexpr uint32_t kMaxLoops     = 32u;
constexpr uint32_t kIoChunk      = 262144u;  // 256 KiB backing-file transfer SHM
constexpr uint32_t kRequestBytes = 262144u;  // largest single client IPC read/write (256 KiB)
constexpr uint32_t kSectorSize   = 512u;

abi::IoRing g_ring;
usr::ShmVaMap g_shm;
uint32_t g_io_shm_id = 0;
uint8_t* g_io_buf = nullptr;

// Open sector ranges per loop slot: exclusive holders (mounted FS, mkfs, fsck) exclude overlapping ranges.
class OpenTable {
public:
    int32_t claim(uint32_t slot, uint64_t lo, uint64_t hi, bool excl) {
        for (const Open& o : v_) {
            if (excl && o.excl && o.slot == slot && o.lo < hi && lo < o.hi) return abi::kErrBusy;
        }
        do next_ = (next_ + 1u) & 0x7fffffffu; while (!next_ || find(next_) < v_.size());
        return v_.push(Open{next_, slot, lo, hi, excl}) ? static_cast<int32_t>(next_) : static_cast<int32_t>(abi::kErrNoMem);
    }

    bool in_use(uint32_t slot) const {
        for (const Open& o : v_) if (o.slot == slot) return true;
        return false;
    }

    void release(uint32_t fid) {
        const size_t i = find(fid);
        if (i < v_.size()) {
            v_[i] = v_.back();
            v_.pop();
        }
    }

private:
    struct Open {
        uint32_t fid;
        uint32_t slot;
        uint64_t lo, hi;
        bool excl;
    };

    size_t find(uint32_t fid) const {
        size_t i = 0;
        while (i < v_.size() && v_[i].fid != fid) ++i;
        return i;
    }

    usr::Vec<Open> v_;
    uint32_t next_ = 0;
};

OpenTable g_opens;

struct LoopDev {
    bool     used = false;
    uint32_t number = 0;
    int32_t  fd = -1;
    uint64_t offset = 0;
    uint64_t bytes = 0;
    uint64_t sectors = 0;
    uint32_t backing_dev = 0;
    uint64_t backing_ino = 0;
    uint64_t owner = 0;
    bool     ro = true;
    bool     written = false;
    int32_t  ep = -1;
    int32_t  ep_parts = -1;
    const char* scheme = "none";
    usr::Vec<blk::Partition> parts{};
    usr::Vec<char> path{};
};

LoopDev g_loops[kMaxLoops]{};

char* client_data(const abi::IpcMsg& msg) {
    char* base = msg.shm_id ? g_shm.map(g_ring, msg.shm_id, 0) : nullptr;
    const uint64_t size = base ? g_shm.entry(msg.shm_id)->size : 0u;
    return msg.shm_offset <= size && msg.len <= size - msg.shm_offset ? base + msg.shm_offset : nullptr;
}

class Text {
public:
    Text& s(const char* t) {
        if (t && !v_.append(t, usr::cstr_len(t))) failed_ = true;
        return *this;
    }
    Text& u(uint64_t n) {
        char buf[24];
        const size_t len = usr::append_uint(buf, 0, n);
        if (!v_.append(buf, len)) failed_ = true;
        return *this;
    }
    int32_t read(const abi::IpcMsg& msg) const {
        if (failed_) return abi::kErrNoMem;
        char* dst = msg.len ? client_data(msg) : nullptr;
        return dst ? static_cast<int32_t>(usr::read_slice(v_.data(), v_.size(), msg.file_offset, dst, msg.len))
                   : static_cast<int32_t>(abi::kErrInval);
    }

private:
    usr::Vec<char> v_;
    bool failed_ = false;
};

int32_t serve(const char* path, uint32_t flags) {
    return usr::ring_call(g_ring, usr::make_sqe(abi::OpCode::kServe, 0, reinterpret_cast<uintptr_t>(path),
                                                usr::cstr_len(path), flags, 102));
}

void unserve(int32_t& ep) {
    if (ep >= 0) {
        (void)usr::ring_call(g_ring, usr::make_sqe(abi::OpCode::kUnserve, static_cast<uint32_t>(ep), 0, 0, 0, 102));
        ep = -1;
    }
}

int32_t backing_read_shm(int32_t fd, uint64_t off, uint32_t shm_id, uint64_t shm_off, uint32_t len, uint32_t* got_out = nullptr) {
    uint32_t done = 0;
    while (done < len) {
        const uint32_t chunk = (len - done) > kIoChunk ? kIoChunk : (len - done);
        abi::Sqe sq = usr::make_sqe(abi::OpCode::kRead, static_cast<uint32_t>(fd), 0, chunk, 0, 201);
        sq.flags = abi::kSqeFlagShm;
        sq.aux[0] = shm_id;
        sq.offset = shm_off + done;
        sq.aux[1] = off + done;
        const int32_t r = usr::call_service(g_ring, sq);
        if (r < 0) return (done == 0 && r == abi::kErrInval) ? abi::kErrInval : abi::kErrIo;
        if (r == 0) break;
        const uint32_t n = static_cast<uint32_t>(r) > chunk ? chunk : static_cast<uint32_t>(r);
        done += n;
        if (n < chunk) break;
    }
    if (got_out) *got_out = done;
    return abi::kErrOk;
}

int32_t backing_write_shm(int32_t fd, uint64_t off, uint32_t shm_id, uint64_t shm_off, uint32_t len) {
    uint32_t done = 0;
    while (done < len) {
        const uint32_t chunk = (len - done) > kIoChunk ? kIoChunk : (len - done);
        abi::Sqe sq = usr::make_sqe(abi::OpCode::kWrite, static_cast<uint32_t>(fd), 0, chunk, 0, 202);
        sq.flags = abi::kSqeFlagShm | abi::kSqeFlagWaitReply;
        sq.aux[0] = shm_id;
        sq.offset = shm_off + done;
        sq.aux[1] = off + done;
        const int32_t r = usr::call_service(g_ring, sq);
        if (r != static_cast<int32_t>(chunk)) {
            return (done == 0 && r == abi::kErrInval) ? abi::kErrInval : abi::kErrIo;
        }
        done += chunk;
    }
    return abi::kErrOk;
}

bool backing_read(int32_t fd, uint64_t off, uint8_t* dst, uint32_t len, uint32_t* got_out = nullptr) {
    uint32_t done = 0;
    while (done < len) {
        const uint32_t chunk = (len - done) > kIoChunk ? kIoChunk : (len - done);
        abi::Sqe sq = usr::make_sqe(abi::OpCode::kRead, static_cast<uint32_t>(fd), 0, chunk, 0, 201);
        sq.flags = abi::kSqeFlagShm;
        sq.aux[0] = g_io_shm_id;
        sq.offset = 0;
        sq.aux[1] = off + done;
        const int32_t r = usr::call_service(g_ring, sq);
        if (r < 0) return false;
        if (r == 0) break;
        const uint32_t n = static_cast<uint32_t>(r) > chunk ? chunk : static_cast<uint32_t>(r);
        __builtin_memcpy(dst + done, g_io_buf, n);
        done += n;
        if (n < chunk) break;
    }
    if (got_out) *got_out = done;
    return true;
}

bool backing_write(int32_t fd, uint64_t off, const uint8_t* src, uint32_t len) {
    uint32_t done = 0;
    while (done < len) {
        const uint32_t chunk = (len - done) > kIoChunk ? kIoChunk : (len - done);
        __builtin_memcpy(g_io_buf, src + done, chunk);
        abi::Sqe sq = usr::make_sqe(abi::OpCode::kWrite, static_cast<uint32_t>(fd), 0, chunk, 0, 202);
        sq.flags = abi::kSqeFlagShm | abi::kSqeFlagWaitReply;
        sq.aux[0] = g_io_shm_id;
        sq.offset = 0;
        sq.aux[1] = off + done;
        const int32_t r = usr::call_service(g_ring, sq);
        if (r != static_cast<int32_t>(chunk)) return false;
        done += chunk;
    }
    return true;
}

int32_t backing_control(int32_t fd, abi::FileControl op) {
    abi::Sqe sq = usr::make_sqe(abi::OpCode::kFileControl, static_cast<uint32_t>(fd), 0, 0, static_cast<uint32_t>(op), 203);
    sq.aux[0] = g_io_shm_id;
    return usr::call_service(g_ring, sq);
}

bool backing_sync(LoopDev& d) {
    if (!d.written || d.ro || d.fd < 0) return true;
    const int32_t r = backing_control(d.fd, abi::FileControl::kSync);
    if (r == abi::kErrOk || r == abi::kErrNotImpl) {
        d.written = false;
        return true;
    }
    return false;
}

// Adapter for blk::read_partitions so partitioned disk images expose /dev/loop<n>p<m>.
struct ProbeDev {
    blk::BlkDev dev{};
    int32_t fd = -1;
    uint64_t offset = 0;
};

bool probe_read_sector(blk::BlkDev* self, abi::IoRing&, uint64_t sector, char* out_buf, size_t len) {
    auto* p = reinterpret_cast<ProbeDev*>(self);
    if (sector >= p->dev.sectors || sector > (~uint64_t{0} - p->offset) / kSectorSize) return false;
    uint32_t got = 0;
    if (!backing_read(p->fd, p->offset + sector * kSectorSize, reinterpret_cast<uint8_t*>(out_buf), static_cast<uint32_t>(len), &got))
        return false;
    if (got < len) return false;
    return true;
}

void cleanup_loop(LoopDev& d) {
    for (blk::Partition& p : d.parts) unserve(p.ep);
    d.parts.clear();
    unserve(d.ep_parts);
    unserve(d.ep);
    if (d.fd >= 0) {
        (void)backing_sync(d);
        (void)usr::close(g_ring, d.fd);
        d.fd = -1;
    }
    d.path.clear();
    d.offset = 0;
    d.bytes = 0;
    d.sectors = 0;
    d.backing_dev = 0;
    d.backing_ino = 0;
    d.owner = 0;
    d.ro = true;
    d.written = false;
    d.scheme = "none";
    d.used = false;
}

int32_t attach_loop(const char* path, size_t path_len, bool force_ro, int32_t want_slot = -1,
                    uint64_t offset = 0, uint64_t owner = 0, bool fallback = false) {
    if (!path || path_len == 0 || path[0] != '/') return abi::kErrInval;
    int32_t slot = -1;
    if (want_slot >= 0) {
        if (want_slot >= static_cast<int32_t>(kMaxLoops)) return abi::kErrInval;
        if (g_loops[static_cast<uint32_t>(want_slot)].used) return abi::kErrBusy;
        slot = want_slot;
    } else {
        for (uint32_t i = 0; i < kMaxLoops; ++i) {
            if (!g_loops[i].used) { slot = static_cast<int32_t>(i); break; }
        }
    }
    if (slot < 0) return abi::kErrNoMem;

    usr::Vec<char> pcopy;
    if (!pcopy.append(path, path_len) || !pcopy.push('\0')) return abi::kErrNoMem;

    bool ro = force_ro;
    int32_t fd = -1;
    if (!ro) {
        fd = usr::p9_open(g_ring, pcopy.data(), abi::kOpenRead | abi::kOpenWrite);
        if (fallback && (fd == abi::kErrPerm || fd == abi::kErrNotImpl)) {
            ro = true;
        } else if (fd < 0) {
            return fd;
        }
    }
    if (ro) {
        fd = usr::p9_open(g_ring, pcopy.data(), abi::kOpenRead);
        if (fd < 0) return fd;
    }

    // Stat the opened descriptor to avoid TOCTOU swaps and obtain (dev, inode, mode, size).
    bool is_reg = false;
    uint64_t file_size = 0;
    uint32_t backing_dev = 0;
    uint64_t backing_ino = 0;

    abi::Sqe fsq = usr::make_sqe(abi::OpCode::kFileControl, static_cast<uint32_t>(fd),
                                 0, 0, static_cast<uint32_t>(abi::FileControl::kStat), 204);
    fsq.aux[0] = g_io_shm_id;
    int32_t sr = usr::call_service(g_ring, fsq);
    if (sr > 0) {
        abi::FileAttributes attr{};
        __builtin_memcpy(&attr, g_io_buf, sizeof(attr));
        is_reg = (attr.mode & 0170000u) == 0100000u;
        file_size = attr.size;
        backing_dev = static_cast<uint32_t>(sr);
        backing_ino = attr.inode;
    } else if (sr == abi::kErrNotImpl) {
        // Filesystem does not implement kFileControl (e.g. fat-srv, p9-srv): fstat via kStat on fd.
        abi::StatInfo st{};
        abi::Sqe ssq = usr::make_sqe(abi::OpCode::kStat, static_cast<uint32_t>(fd), 0, 0, 0, 204);
        ssq.aux[0] = reinterpret_cast<uintptr_t>(&st);
        sr = usr::call_service(g_ring, ssq);
        if (sr >= 0) {
            is_reg = st.kind == 1u;
            file_size = st.size;
            backing_ino = st.inode;
        }
    } else if (sr == 0) {
        sr = abi::kErrIo;
    }
    if (sr < 0 || !is_reg || offset >= file_size || (want_slot < 0 && file_size < kSectorSize)) {
        (void)usr::close(g_ring, fd);
        return sr < 0 ? sr : abi::kErrInval;
    }
    // Readers may share a range only with other readers. Distinguish a busy image from a busy slot.
    const int32_t conflict = owner ? abi::kErrWouldBlock : abi::kErrBusy;
    const uint64_t new_bytes = file_size - offset;
    for (uint32_t i = 0; i < kMaxLoops; ++i) {
        if (!g_loops[i].used || (ro && g_loops[i].ro)) continue;
        const bool same_file = (backing_ino != 0u && g_loops[i].backing_ino == backing_ino &&
                                g_loops[i].backing_dev == backing_dev) ||
                               (backing_ino == 0u && g_loops[i].path.size() == path_len + 1u &&
                                __builtin_memcmp(g_loops[i].path.data(), pcopy.data(), path_len) == 0);
        if (same_file && offset < g_loops[i].offset + g_loops[i].bytes &&
            g_loops[i].offset < offset + new_bytes) {
            (void)usr::close(g_ring, fd);
            return conflict;
        }
    }

    // Serialize attachment with the repair lock and the /dev/loop.ids snapshot.
    // Filesystems without descriptor attributes cannot be repaired through this protocol.
    if (backing_dev) {
        abi::FileLock lock{offset, file_size - 1u, ro ? 0u : 1u, 0};
        __builtin_memcpy(g_io_buf, &lock, sizeof(lock));
        const int32_t rc = backing_control(fd, abi::FileControl::kGetLock);
        if (rc != abi::kErrNotImpl) {
            __builtin_memcpy(&lock, g_io_buf, sizeof(lock));
            if (rc < 0 || lock.type != 2) {
                (void)usr::close(g_ring, fd);
                return rc < 0 ? rc : conflict;
            }
        }
    }

    LoopDev& d = g_loops[static_cast<uint32_t>(slot)];
    d.used = true;
    d.number = static_cast<uint32_t>(slot);
    d.fd = fd;
    d.offset = offset;
    d.bytes = new_bytes;
    d.sectors = d.bytes / kSectorSize;
    d.backing_dev = backing_dev;
    d.backing_ino = backing_ino;
    d.owner = owner;
    d.ro = ro;
    d.written = false;
    d.path.clear();
    if (!d.path.append(pcopy.data(), path_len + 1u)) {
        cleanup_loop(d);
        return abi::kErrNoMem;
    }

    char dev_path[48]{};
    (void)usr::fmt_buf(dev_path, "/dev/loop%u", d.number);
    d.ep = serve(dev_path, abi::kServeOpenNotify | abi::kServeBlock | abi::kServeFileControl);
    if (d.ep < 0) {
        cleanup_loop(d);
        return abi::kErrIo;
    }

    char parts_path[48]{};
    (void)usr::fmt_buf(parts_path, "/dev/loop%u.parts", d.number);
    d.ep_parts = serve(parts_path, 0);
    if (d.ep_parts < 0) {
        cleanup_loop(d);
        return abi::kErrIo;
    }

    // Probe optional MBR/GPT/APM partition table so partitioned disk images also get /dev/loop<n>p<m>.
    d.parts.clear();
    d.scheme = "none";
    if (d.sectors > 0) {
        ProbeDev probe{};
        probe.dev.sector_size = kSectorSize;
        probe.dev.max_copy_bytes = kSectorSize;
        probe.dev.sectors = d.sectors;
        probe.dev.read_sector = probe_read_sector;
        probe.fd = d.fd;
        probe.offset = d.offset;
        d.scheme = blk::read_partitions(&probe.dev, g_ring, &d.parts);
        for (blk::Partition& p : d.parts) {
            char ppath[48]{};
            (void)usr::fmt_buf(ppath, "/dev/loop%up%u", d.number, p.number);
            p.ep = serve(ppath, abi::kServeOpenNotify | abi::kServeBlock | abi::kServeFileControl);
            if (p.ep < 0) {
                cleanup_loop(d);
                return abi::kErrIo;
            }
        }
    }

    usr::KlogLine(g_ring).s("[loop] ").s(dev_path).s(" -> ").s(d.path.data())
                         .s(d.ro ? " (ro, " : " (rw, ").u(d.bytes).s(" bytes)");
    return abi::kErrOk;
}

int32_t detach_loop(uint32_t num, uint64_t owner = 0) {
    if (num >= kMaxLoops || !g_loops[num].used) return abi::kErrNoEnt;
    if (g_loops[num].owner != owner) return owner ? abi::kErrNoEnt : abi::kErrBusy;
    if (g_opens.in_use(num)) return abi::kErrBusy;
    if (!backing_sync(g_loops[num])) return abi::kErrIo;
    usr::KlogLine(g_ring).s("[loop] detached /dev/loop").u(num);
    cleanup_loop(g_loops[num]);
    return abi::kErrOk;
}

int32_t read_ctl(const abi::IpcMsg& msg) {
    Text t;
    for (uint32_t i = 0; i < kMaxLoops; ++i) {
        const LoopDev& d = g_loops[i];
        if (!d.used) continue;
        t.s("/dev/loop").u(d.number).s(d.ro ? " ro " : " rw ").u(d.bytes).s(" ").s(d.path.data()).s("\n");
    }
    return t.read(msg);
}

int32_t read_ino(const abi::IpcMsg& msg) {
    Text t;
    for (uint32_t i = 0; i < kMaxLoops; ++i) {
        const LoopDev& d = g_loops[i];
        if (d.used && d.backing_ino) t.u(d.backing_ino).s("\n");
    }
    return t.read(msg);
}

int32_t read_ids(const abi::IpcMsg& msg) {
    Text t;
    t.s("loop-ino 1\n");
    for (const LoopDev& d : g_loops) {
        if (d.used) t.u(d.backing_dev).s(" ").u(d.backing_ino).s("\n");
    }
    t.s("end\n");
    return t.read(msg);
}

bool number(const char*& p, const char* end, uint64_t& value) {
    if (p == end || *p < '0' || *p > '9') return false;
    value = 0;
    while (p < end && *p >= '0' && *p <= '9') {
        const unsigned digit = *p++ - '0';
        if (value > (UINT64_MAX - digit) / 10u) return false;
        value = value * 10u + digit;
    }
    return true;
}

int32_t write_ctl(const abi::IpcMsg& msg) {
    if (!abi::client_root(msg)) return abi::kErrPerm;
    const char* text = msg.shm_id ? client_data(msg) : (msg.len <= sizeof(msg.data) ? msg.data : nullptr);
    if (!text || !msg.len) return abi::kErrInval;
    size_t len = msg.len;
    while (len > 0 && (text[len - 1u] == '\n' || text[len - 1u] == '\r' || text[len - 1u] == '\0')) --len;
    if (!len) return abi::kErrInval;

    const auto has_pfx = [&](const char* pfx) {
        const size_t n = usr::cstr_len(pfx);
        return len > n && __builtin_memcmp(text, pfx, n) == 0;
    };

    int32_t r = abi::kErrInval;
    const bool owned = has_pfx("attach_owned ") || has_pfx("detach_owned ");
    if (has_pfx("attach_at ") || owned) {
        const char* p = text + (owned ? 13u : 10u);
        const char* const end = text + len;
        uint64_t num, owner = 0;
        if (!number(p, end, num) || num >= kMaxLoops || p == end || *p++ != ' ') return abi::kErrInval;
        if (owned && (!number(p, end, owner) || !owner)) return abi::kErrInval;
        if (owned && text[0] == 'd') {
            if (p != end) return abi::kErrInval;
            r = detach_loop(static_cast<uint32_t>(num), owner);
        } else {
            if (owned && (p == end || *p++ != ' ')) return abi::kErrInval;
            if (end - p < 3 || p[0] != 'r' || (p[1] != 'o' && p[1] != 'w') || p[2] != ' ') return abi::kErrInval;
            const bool ro = p[1] == 'o';
            p += 3;
            uint64_t off;
            if (!number(p, end, off) || p == end || *p++ != ' ') return abi::kErrInval;
            r = attach_loop(p, static_cast<size_t>(end - p), ro, static_cast<int32_t>(num), off, owner);
        }
    } else if (has_pfx("attach_ro ")) {
        r = attach_loop(text + 10u, len - 10u, true);
    } else if (has_pfx("attach_rw ")) {
        r = attach_loop(text + 10u, len - 10u, false);
    } else if (has_pfx("attach ")) {
        r = attach_loop(text + 7u, len - 7u, false, -1, 0, 0, true);
    } else if (has_pfx("detach ")) {
        const char* p = text + 7u;
        size_t rem = len - 7u;
        static constexpr char kDevPfx[] = "/dev/loop";
        constexpr size_t kDevLen = sizeof(kDevPfx) - 1u;
        if (rem > kDevLen && __builtin_memcmp(p, kDevPfx, kDevLen) == 0) {
            p += kDevLen;
            rem -= kDevLen;
        }
        if (rem == 0) return abi::kErrInval;
        uint32_t num = 0;
        for (size_t i = 0; i < rem; ++i) {
            if (p[i] < '0' || p[i] > '9' || num >= 1000u) return abi::kErrInval;
            num = num * 10u + static_cast<uint32_t>(p[i] - '0');
        }
        r = detach_loop(num);
    }
    return r == abi::kErrOk ? static_cast<int32_t>(msg.len) : r;
}

int32_t read_parts(const LoopDev& d, const abi::IpcMsg& msg) {
    Text t;
    t.s("scheme=").s(d.scheme).s(" sectors=").u(d.sectors).s(" bs=").u(kSectorSize).s(" bytes=").u(d.bytes).s("\n");
    for (const blk::Partition& p : d.parts) {
        char ppath[48]{};
        (void)usr::fmt_buf(ppath, "/dev/loop%up%u", d.number, p.number);
        t.s(ppath).s(" lba=").u(p.start).s(" sectors=").u(p.count)
         .s(" type=").s(p.label[0] ? p.label : "part");
        if (p.uuid[0]) t.s(" partuuid=").s(p.uuid);
        t.s("\n");
    }
    return t.read(msg);
}

int32_t handle_rw(LoopDev& d, uint64_t base_byte, uint64_t range_bytes, const abi::IpcMsg& msg) {
    const bool write = msg.op == static_cast<uint32_t>(abi::OpCode::kWrite);
    if (write && d.ro) return abi::kErrPerm;
    if (write && msg.file_offset == abi::kBlkDiscard) return abi::kErrNotImpl;
    if (!write && !msg.len) return backing_sync(d) ? 0 : static_cast<int32_t>(abi::kErrIo);
    if (!msg.len || msg.len > kRequestBytes) return abi::kErrInval;
    if (msg.file_offset >= range_bytes) return 0;
    const uint64_t avail = range_bytes - msg.file_offset;
    const uint32_t len = msg.len < avail ? msg.len : static_cast<uint32_t>(avail);
    const uint64_t off = d.offset + base_byte + msg.file_offset;
    if (write) {
        if (msg.shm_id != 0) {
            const int32_t r = backing_write_shm(d.fd, off, msg.shm_id, msg.shm_offset, len);
            if (r != abi::kErrInval) d.written = true; // A later chunk can fail after an earlier one reached the backing file.
            return r == abi::kErrOk ? static_cast<int32_t>(len) : r;
        }
        const uint8_t* src = len <= sizeof(msg.data) ? reinterpret_cast<const uint8_t*>(msg.data) : nullptr;
        if (!src) return abi::kErrInval;
        d.written = true; // A later chunk can fail after an earlier one reached the backing file.
        if (!backing_write(d.fd, off, src, len)) return abi::kErrIo;
        return static_cast<int32_t>(len);
    }
    if (msg.shm_id == 0) return abi::kErrInval;
    uint32_t got = 0;
    const int32_t r = backing_read_shm(d.fd, off, msg.shm_id, msg.shm_offset, len, &got);
    return r == abi::kErrOk ? static_cast<int32_t>(got) : r;
}

int32_t handle_msg(const abi::IpcMsg& msg, int32_t ep_ctl, int32_t ep_ino, int32_t ep_ids) {
    const auto ep = static_cast<int32_t>(msg.reserved & 0xFFFFu);
    const auto op = static_cast<abi::OpCode>(msg.op);
    const bool read = op == abi::OpCode::kRead;
    const bool write = op == abi::OpCode::kWrite;
    const bool close = op == abi::OpCode::kClose;

    if (ep == ep_ctl) {
        return read ? read_ctl(msg) : write ? write_ctl(msg) : close ? abi::kErrOk : abi::kErrInval;
    }
    if (ep == ep_ids) {
        return read ? read_ids(msg) : close ? abi::kErrOk : abi::kErrInval;
    }
    if (ep == ep_ino) {
        return read ? read_ino(msg) : close ? abi::kErrOk : abi::kErrInval;
    }

    for (uint32_t i = 0; i < kMaxLoops; ++i) {
        LoopDev& d = g_loops[i];
        if (!d.used) continue;
        if (ep == d.ep_parts) {
            return read ? read_parts(d, msg) : close ? abi::kErrOk : abi::kErrInval;
        }
        uint64_t first_sec = 0;
        uint64_t count_sec = d.sectors;
        uint64_t base_byte = 0;
        uint64_t range_bytes = d.bytes;
        bool found = (ep == d.ep);
        for (size_t pi = 0; !found && pi < d.parts.size(); ++pi) {
            if (ep != d.parts[pi].ep) continue;
            found = true;
            first_sec = d.parts[pi].start;
            count_sec = d.parts[pi].count;
            if (first_sec >= d.sectors || count_sec == 0u || count_sec > d.sectors - first_sec) return abi::kErrInval;
            base_byte = first_sec * kSectorSize;
            range_bytes = count_sec * kSectorSize;
            if (base_byte >= d.bytes || range_bytes > d.bytes - base_byte) return abi::kErrInval;
        }
        if (!found) continue;

        if (op == abi::OpCode::kOpen) {
            if (d.ro && (msg.file_offset & abi::kOpenWrite)) return abi::kErrPerm;
            return g_opens.claim(d.number, first_sec, first_sec + count_sec, (msg.file_offset & abi::kOpenExclusive) != 0);
        }
        if (op == abi::OpCode::kFileControl) {
            if (static_cast<uint32_t>(msg.file_offset) != static_cast<uint32_t>(abi::FileControl::kSync))
                return abi::kErrNotImpl;
            return backing_sync(d) ? abi::kErrOk : static_cast<int32_t>(abi::kErrIo);
        }
        if (close) {
            g_opens.release(msg.fid);
            if (!g_opens.in_use(d.number)) (void)backing_sync(d);
            return abi::kErrOk;
        }
        return (read || write) ? handle_rw(d, base_byte, range_bytes, msg) : abi::kErrInval;
    }
    return abi::kErrInval;
}

} // namespace

extern "C" [[gnu::section(".text.user_entry")]] void _start(uintptr_t) {
    usr::ring_init(g_ring);
    usr::init_heap(&g_ring);
    (void)usr::take_stop_requests(g_ring);

    const int32_t sid = usr::ring_call(g_ring, usr::make_sqe(abi::OpCode::kShmCreate, 0, 0, kIoChunk, 0, 100));
    if (sid <= 0) usr::exit(g_ring, 1);
    g_io_shm_id = static_cast<uint32_t>(sid);
    g_io_buf = reinterpret_cast<uint8_t*>(usr::shm_map(g_ring, g_io_shm_id, kIoChunk));
    if (!g_io_buf) usr::exit(g_ring, 1);

    const int32_t ep_ctl = serve("/dev/loop.ctl", 0);
    if (ep_ctl < 0) usr::exit(g_ring, 1);
    int32_t ep_ids = serve("/dev/loop.ids", 0);
    const int32_t ep_ino = serve("/dev/loop.ino", 0);

    abi::IpcMsg msg{};
    uint32_t pending_req = 0;
    int32_t pending_rc = 0;
    while (!usr::stop_requested()) {
        abi::Sqe recv = usr::make_sqe(abi::OpCode::kIpcRecv, abi::kIpcRecvAny,
                                      reinterpret_cast<uintptr_t>(&msg), sizeof(msg), 0, 101);
        usr::stop_ends_wait(recv);
        const int32_t r = pending_req
            ? usr::ipc_reply_and_recv(g_ring, recv, true, pending_req, static_cast<uint32_t>(pending_rc))
            : usr::ipc_recv(g_ring, recv);
        pending_req = 0;
        if (r <= 0) continue;
        pending_rc = handle_msg(msg, ep_ctl, ep_ino, ep_ids);
        pending_req = msg.req_id;
    }
    if (pending_req != 0) {
        (void)usr::ring_call(g_ring, usr::make_sqe(abi::OpCode::kIpcReply, pending_req, 0, 0, static_cast<uint32_t>(pending_rc), 103));
    }

    for (uint32_t i = 0; i < kMaxLoops; ++i) {
        if (g_loops[i].used) cleanup_loop(g_loops[i]);
    }
    int32_t ino = ep_ino;
    unserve(ino);
    unserve(ep_ids);
    int32_t ctl = ep_ctl;
    unserve(ctl);
    usr::exit(g_ring, 0);
}
