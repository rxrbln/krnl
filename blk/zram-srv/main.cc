// Userspace compressed RAM block & swap device server (/dev/zram.ctl, /dev/zram<n>, /dev/zram<n>.ctl)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "abi/endian.h"
#include "abi/modinfo.h"
#include "abi/ring.h"
#include "common/klog.h"
#include "common/ring_client.h"
#include "common/shm_map.h"
#include "common/stop.h"
#include "common/vec.h"
#include "usr/usr.h"
#include "zram_store.h"

KRNL_MOD_NAME("zram-srv");
KRNL_MOD_ROLE("blk");

namespace {

constexpr uint32_t kMaxZrams     = 8u;
constexpr uint32_t kRequestBytes = 262144u; // 256 KiB max single IPC transfer

abi::IoRing g_ring;
usr::ShmVaMap g_shm;

class OpenTable {
public:
    int32_t claim(uint32_t slot, bool excl) {
        for (const Open& o : v_) {
            if (o.slot == slot && (excl || o.excl)) return abi::kErrBusy;
        }
        do next_ = (next_ + 1u) & 0x7fffffffu; while (!next_ || find(next_) < v_.size());
        return v_.push(Open{next_, slot, excl}) ? static_cast<int32_t>(next_) : static_cast<int32_t>(abi::kErrNoMem);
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
    struct Open { uint32_t fid, slot; bool excl; };
    size_t find(uint32_t fid) const {
        size_t i = 0;
        while (i < v_.size() && v_[i].fid != fid) ++i;
        return i;
    }
    usr::Vec<Open> v_;
    uint32_t next_ = 0;
};

OpenTable g_opens;

struct ZramDev {
    bool      used = false;
    uint32_t  number = 0;
    int32_t   ep = -1;
    int32_t   ep_ctl = -1;
    zram::ZramStore* store = nullptr;
};

ZramDev g_zrams[kMaxZrams]{};

char* client_data(const abi::IpcMsg& msg) {
    char* base = msg.shm_id ? g_shm.map(g_ring, msg.shm_id, 0) : nullptr;
    const uint64_t size = base ? g_shm.entry(msg.shm_id)->size : 0u;
    return msg.shm_offset <= size && msg.len <= size - msg.shm_offset ? base + msg.shm_offset : nullptr;
}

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
    usr::Vec<char> v_{};
    bool failed_ = false;
};

void format_dev_stats(Text& t, const ZramDev& d) {
    const zram::ZramStats st = d.store->stats();
    const uint64_t orig_bytes = (st.same_pages + st.comp_pages + st.raw_pages) * zram::kPageSize;
    t.s("/dev/zram").u(d.number)
     .s(" size=").u(st.disk_bytes)
     .s(" algo=").s(zram::algo_name(d.store->algo()))
     .s(" orig=").u(orig_bytes)
     .s(" compr=").u(st.compr_bytes)
     .s(" mem_used=").u(st.mem_used)
     .s(" mem_limit=").u(st.mem_limit)
     .s(" same=").u(st.same_pages)
     .s(" comp=").u(st.comp_pages)
     .s(" raw=").u(st.raw_pages)
     .s(" reads=").u(st.reads)
     .s(" writes=").u(st.writes)
     .s(" discards=").u(st.discards)
     .s("\n");
}

int32_t create_zram(uint64_t disk_bytes, zram::Algo algo, uint64_t mem_limit, int32_t want_num = -1) {
    uint32_t slot = kMaxZrams;
    if (want_num >= 0) {
        if (static_cast<uint32_t>(want_num) >= kMaxZrams) return abi::kErrInval;
        if (g_zrams[want_num].used) return abi::kErrExists;
        slot = static_cast<uint32_t>(want_num);
    } else {
        for (uint32_t i = 0; i < kMaxZrams; ++i) {
            if (!g_zrams[i].used) { slot = i; break; }
        }
        if (slot == kMaxZrams) return abi::kErrNoMem;
    }

    auto* store = usr::make<zram::ZramStore>();
    if (!store || !store->init(disk_bytes, algo, mem_limit)) {
        usr::destroy(store);
        return abi::kErrNoMem;
    }

    char dev_path[32]{}, ctl_path[32]{};
    (void)usr::fmt_buf(dev_path, "/dev/zram%u", slot);
    (void)usr::fmt_buf(ctl_path, "/dev/zram%u.ctl", slot);
    const int32_t ep = serve(dev_path, abi::kServeOpenNotify | abi::kServeBlock | abi::kServeFileControl);
    if (ep < 0) {
        usr::destroy(store);
        return ep;
    }
    const int32_t ep_ctl = serve(ctl_path, 0);
    if (ep_ctl < 0) {
        int32_t tmp = ep;
        unserve(tmp);
        usr::destroy(store);
        return ep_ctl;
    }

    g_zrams[slot].used = true;
    g_zrams[slot].number = slot;
    g_zrams[slot].ep = ep;
    g_zrams[slot].ep_ctl = ep_ctl;
    g_zrams[slot].store = store;

    usr::KlogLine(g_ring).s("zram").u(slot).s(": ")
        .u(store->disk_bytes() / 1024u).s(" KiB (")
        .s(zram::algo_name(algo)).s(")");
    return abi::kErrOk;
}

int32_t remove_zram(uint32_t num) {
    if (num >= kMaxZrams || !g_zrams[num].used) return abi::kErrNoEnt;
    if (g_opens.in_use(num)) return abi::kErrBusy;
    ZramDev& d = g_zrams[num];
    unserve(d.ep);
    unserve(d.ep_ctl);
    usr::destroy(d.store);
    d = ZramDev{};
    usr::KlogLine(g_ring).s("zram").u(num).s(": removed");
    return abi::kErrOk;
}

bool parse_size_tok(const char* s, size_t n, uint64_t* out) {
    if (!s || !n || s[0] < '0' || s[0] > '9') return false;
    uint64_t val = 0;
    size_t i = 0;
    while (i < n && s[i] >= '0' && s[i] <= '9') {
        const uint64_t d = static_cast<uint64_t>(s[i] - '0');
        if (val > (~uint64_t{0} - d) / 10u) return false;
        val = val * 10u + d;
        ++i;
    }
    uint64_t shift = 0;
    if (i < n) {
        char u = s[i++];
        if (u >= 'a' && u <= 'z') u = static_cast<char>(u - 'a' + 'A');
        if (u == 'K') shift = 10u;
        else if (u == 'M') shift = 20u;
        else if (u == 'G') shift = 30u;
        else if (u == 'B') shift = 0u;
        else return false;
        if (i < n && (s[i] == 'i' || s[i] == 'I')) ++i;
        if (i < n && (s[i] == 'b' || s[i] == 'B')) ++i;
        if (i != n) return false;
    }
    if (shift && val > (~uint64_t{0} >> shift)) return false;
    *out = val << shift;
    return true;
}

int32_t read_root_ctl(const abi::IpcMsg& msg) {
    Text t;
    bool any = false;
    for (uint32_t i = 0; i < kMaxZrams; ++i) {
        if (!g_zrams[i].used) continue;
        format_dev_stats(t, g_zrams[i]);
        any = true;
    }
    if (!any) t.s("# create <size> [algo=lz4|lzo|zstd] [limit=<size>] | remove <n>\n");
    return t.read(msg);
}

int32_t write_root_ctl(const abi::IpcMsg& msg) {
    if (!abi::client_root(msg)) return abi::kErrPerm;
    const char* text = msg.shm_id ? client_data(msg) : (msg.len <= sizeof(msg.data) ? msg.data : nullptr);
    if (!text || !msg.len) return abi::kErrInval;
    size_t len = msg.len;
    while (len && (text[len - 1u] == '\n' || text[len - 1u] == '\r' || text[len - 1u] == ' ')) --len;
    while (len && (*text == ' ' || *text == '\t')) { ++text; --len; }
    if (!len) return abi::kErrInval;

    auto next_tok = [&](size_t& pos, const char*& tok, size_t& tlen) -> bool {
        while (pos < len && (text[pos] == ' ' || text[pos] == '\t')) ++pos;
        if (pos >= len) return false;
        tok = text + pos;
        const size_t start = pos;
        while (pos < len && text[pos] != ' ' && text[pos] != '\t') ++pos;
        tlen = pos - start;
        return true;
    };

    size_t pos = 0;
    const char* cmd = nullptr;
    size_t clen = 0;
    if (!next_tok(pos, cmd, clen)) return abi::kErrInval;

    int32_t rc = abi::kErrInval;
    if ((clen == 6u && __builtin_memcmp(cmd, "create", 6) == 0) ||
        (clen == 3u && __builtin_memcmp(cmd, "add", 3) == 0)) {
        const char* stok = nullptr;
        size_t slen = 0;
        uint64_t disk_bytes = 0;
        if (!next_tok(pos, stok, slen) || !parse_size_tok(stok, slen, &disk_bytes)) return abi::kErrInval;
        zram::Algo algo = zram::Algo::kLz4;
        uint64_t limit = 0;
        const char* opt = nullptr;
        size_t olen = 0;
        while (next_tok(pos, opt, olen)) {
            if (olen > 5u && __builtin_memcmp(opt, "algo=", 5) == 0) {
                if (!zram::parse_algo(opt + 5u, olen - 5u, &algo)) return abi::kErrInval;
            } else if (olen > 6u && __builtin_memcmp(opt, "limit=", 6) == 0) {
                if (!parse_size_tok(opt + 6u, olen - 6u, &limit)) return abi::kErrInval;
            } else if (zram::parse_algo(opt, olen, &algo)) {
                // also allow bare "lz4" / "lzo" / "zstd"
            } else {
                return abi::kErrInval;
            }
        }
        rc = create_zram(disk_bytes, algo, limit);
    } else if ((clen == 6u && __builtin_memcmp(cmd, "remove", 6) == 0) ||
               (clen == 6u && __builtin_memcmp(cmd, "detach", 6) == 0)) {
        const char* ntok = nullptr;
        size_t nlen = 0;
        if (!next_tok(pos, ntok, nlen)) return abi::kErrInval;
        if (nlen > 9u && __builtin_memcmp(ntok, "/dev/zram", 9) == 0) { ntok += 9u; nlen -= 9u; }
        uint32_t num = 0;
        for (size_t i = 0; i < nlen; ++i) {
            if (ntok[i] < '0' || ntok[i] > '9' || num >= 100u) return abi::kErrInval;
            num = num * 10u + static_cast<uint32_t>(ntok[i] - '0');
        }
        rc = remove_zram(num);
    }
    return rc == abi::kErrOk ? static_cast<int32_t>(msg.len) : rc;
}

int32_t handle_dev_ctl(ZramDev& d, const abi::IpcMsg& msg) {
    const auto op = static_cast<abi::OpCode>(msg.op);
    if (op == abi::OpCode::kClose) return abi::kErrOk;
    if (op == abi::OpCode::kRead) {
        Text t;
        format_dev_stats(t, d);
        return t.read(msg);
    }
    if (op != abi::OpCode::kWrite) return abi::kErrInval;
    if (!abi::client_root(msg)) return abi::kErrPerm;
    const char* text = msg.shm_id ? client_data(msg) : (msg.len <= sizeof(msg.data) ? msg.data : nullptr);
    if (!text || !msg.len) return abi::kErrInval;
    size_t len = msg.len;
    while (len && (text[len - 1u] == '\n' || text[len - 1u] == '\r' || text[len - 1u] == ' ')) --len;
    if (len == 5u && __builtin_memcmp(text, "reset", 5) == 0) {
        if (g_opens.in_use(d.number)) return abi::kErrBusy;
        d.store->reset();
        return static_cast<int32_t>(msg.len);
    }
    if (len > 5u && __builtin_memcmp(text, "algo ", 5) == 0) {
        zram::Algo a = zram::Algo::kLz4;
        if (!zram::parse_algo(text + 5u, len - 5u, &a)) return abi::kErrInval;
        return d.store->set_algo(a) ? static_cast<int32_t>(msg.len) : static_cast<int32_t>(abi::kErrBusy);
    }
    if (len > 6u && __builtin_memcmp(text, "limit ", 6) == 0) {
        uint64_t lim = 0;
        if (!parse_size_tok(text + 6u, len - 6u, &lim)) return abi::kErrInval;
        d.store->set_mem_limit(lim);
        return static_cast<int32_t>(msg.len);
    }
    return abi::kErrInval;
}

int32_t handle_rw(ZramDev& d, const abi::IpcMsg& msg) {
    const bool write = msg.op == static_cast<uint32_t>(abi::OpCode::kWrite);
    if (write && msg.file_offset == abi::kBlkDiscard) {
        const char* payload = msg.shm_id ? client_data(msg) : (msg.len <= sizeof(msg.data) ? msg.data : nullptr);
        if (!payload || !msg.len || (msg.len % sizeof(abi::BlkDiscardRange)) != 0u) return abi::kErrInval;
        const size_t n = msg.len / sizeof(abi::BlkDiscardRange);
        for (size_t i = 0; i < n; ++i) {
            abi::BlkDiscardRange r{};
            __builtin_memcpy(&r, payload + i * sizeof(r), sizeof(r));
            (void)d.store->discard(r.offset, r.length);
        }
        return static_cast<int32_t>(msg.len);
    }
    if (!write && !msg.len) return abi::kErrOk; // flush/sync no-op on RAM device
    if (!msg.len || msg.len > kRequestBytes) return abi::kErrInval;
    const uint64_t disk_bytes = d.store->disk_bytes();
    if (msg.file_offset >= disk_bytes) return 0;
    const uint64_t avail = disk_bytes - msg.file_offset;
    const uint32_t len = msg.len < avail ? msg.len : static_cast<uint32_t>(avail);

    if (write) {
        const char* src = msg.shm_id ? client_data(msg) : (len <= sizeof(msg.data) ? msg.data : nullptr);
        if (!src) return abi::kErrInval;
        return d.store->write(msg.file_offset, reinterpret_cast<const uint8_t*>(src), len)
            ? static_cast<int32_t>(len) : static_cast<int32_t>(abi::kErrNoMem);
    }
    char* dst = msg.shm_id ? client_data(msg) : nullptr;
    if (!dst) return abi::kErrInval;
    return d.store->read(msg.file_offset, reinterpret_cast<uint8_t*>(dst), len)
        ? static_cast<int32_t>(len) : static_cast<int32_t>(abi::kErrIo);
}

int32_t handle_msg(const abi::IpcMsg& msg, int32_t ep_ctl) {
    const auto ep = static_cast<int32_t>(msg.reserved & 0xFFFFu);
    const auto op = static_cast<abi::OpCode>(msg.op);
    if (ep == ep_ctl) {
        if (op == abi::OpCode::kRead) return read_root_ctl(msg);
        if (op == abi::OpCode::kWrite) return write_root_ctl(msg);
        return op == abi::OpCode::kClose ? abi::kErrOk : abi::kErrInval;
    }

    for (uint32_t i = 0; i < kMaxZrams; ++i) {
        ZramDev& d = g_zrams[i];
        if (!d.used) continue;
        if (ep == d.ep_ctl) return handle_dev_ctl(d, msg);
        if (ep != d.ep) continue;

        if (op == abi::OpCode::kOpen) {
            return g_opens.claim(d.number, (msg.file_offset & abi::kOpenExclusive) != 0);
        }
        if (op == abi::OpCode::kClose) {
            g_opens.release(msg.fid);
            return abi::kErrOk;
        }
        if (op == abi::OpCode::kFileControl) {
            const auto fc = static_cast<abi::FileControl>(static_cast<uint32_t>(msg.file_offset));
            if (fc == abi::FileControl::kSync) return abi::kErrOk;
            if (fc == abi::FileControl::kStat) {
                char* dst = client_data(msg);
                if (!dst || msg.len < sizeof(abi::FileAttributes)) return abi::kErrInval;
                abi::FileAttributes attr{};
                attr.mode = 0060660u; // S_IFBLK | rw-rw----
                attr.size = d.store->disk_bytes();
                attr.inode = d.number + 1u;
                __builtin_memcpy(dst, &attr, sizeof(attr));
                return static_cast<int32_t>(d.number + 1u);
            }
            return abi::kErrNotImpl;
        }
        if (op == abi::OpCode::kRead || op == abi::OpCode::kWrite) return handle_rw(d, msg);
        return abi::kErrInval;
    }
    return abi::kErrInval;
}

} // namespace

extern "C" [[gnu::section(".text.user_entry")]] void _start(uintptr_t) {
    usr::ring_init(g_ring);
    usr::init_heap(&g_ring);
    (void)usr::take_stop_requests(g_ring);

    const int32_t ep_ctl = serve("/dev/zram.ctl", 0);
    if (ep_ctl < 0) usr::exit(g_ring, 1);

    abi::IpcMsg msg{};
    for (;;) {
        abi::Sqe recv = usr::make_sqe(abi::OpCode::kIpcRecv, abi::kIpcRecvAny,
                                      reinterpret_cast<uintptr_t>(&msg), sizeof(msg), 0, 200);
        usr::stop_ends_wait(recv);
        const int32_t r = usr::ipc_recv(g_ring, recv);
        if (r <= 0) {
            if (usr::stop_requested()) break;
            continue;
        }
        const int32_t res = handle_msg(msg, ep_ctl);
        if (msg.req_id != 0) {
            (void)usr::ring_call(g_ring, usr::make_sqe(abi::OpCode::kIpcReply, msg.req_id,
                                                       0, 0, static_cast<uint32_t>(res), 201));
        }
    }
    for (uint32_t i = 0; i < kMaxZrams; ++i) {
        if (g_zrams[i].used) {
            unserve(g_zrams[i].ep);
            unserve(g_zrams[i].ep_ctl);
            usr::destroy(g_zrams[i].store);
            g_zrams[i] = ZramDev{};
        }
    }
    usr::exit(g_ring, 0);
}
