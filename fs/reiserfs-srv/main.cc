// ReiserFS v3.5/v3.6 file system server
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "reiserfs.h"

#include "abi/ring.h"
#include "common/blk_link.h"
#include "common/fs_space.h"
#include "common/klog.h"
#include "common/lru_cache.h"
#include "common/mount_args.h"
#include "common/open_files.h"
#include "common/path_walk.h"
#include "common/pm_hook.h"
#include "common/record_lock.h"
#include "common/ring_client.h"
#include "common/stop.h"

namespace {

#if __SIZEOF_POINTER__ == 8 && !defined(__sparc__) && !defined(__mips__)
constexpr size_t kBlkShmSize = 262144u;
#else
constexpr size_t kBlkShmSize = 65536u;
#endif

constexpr size_t kMostCache = 8u << 20;
constexpr uint64_t kCommitUs = 5000000ULL;

char* map_client_shm(abi::IoRing& ring, uint32_t shm_id, uint32_t off = 0, uint32_t len = 0) {
    static usr::ClientShmWindow w{};
    return w.map(ring, shm_id, off, len);
}

struct BlkCtx {
    abi::IoRing* ring = nullptr;
    int32_t      blk_fd = -1;
    uint32_t     blk_shm_id = 0;
    uint8_t*     blk_shm = nullptr;
    usr::BlkLink link;
};

bool blk_read_phys(void* ctx, uint64_t phys_off, uint8_t* out, size_t len) {
    auto* c = static_cast<BlkCtx*>(ctx);
    if (!c || c->blk_fd < 0 || !c->blk_shm) return false;
    size_t done = 0;
    while (done < len) {
        const uint64_t cur = phys_off + done;
        const uint64_t sec_off = cur & ~511ULL;
        const size_t in_sec = static_cast<size_t>(cur & 511ULL);
        const size_t want = len - done;
        size_t read_len = (in_sec + want + 511u) & ~static_cast<size_t>(511u);
        if (read_len > kBlkShmSize) read_len = kBlkShmSize;

        const usr::BlkBatchReq req{false, 0u, sec_off, static_cast<uint32_t>(read_len)};
        if (!c->link.batch(c->blk_shm_id, c->blk_shm, &req, 1u)) return false;

        size_t take = read_len - in_sec;
        if (take > want) take = want;
        __builtin_memcpy(out + done, c->blk_shm + in_sec, take);
        done += take;
    }
    return true;
}

bool blk_write_phys(void* ctx, uint64_t phys_off, const uint8_t* src, size_t len) {
    auto* c = static_cast<BlkCtx*>(ctx);
    if (!c || c->blk_fd < 0 || !c->blk_shm) return false;
    size_t done = 0;
    while (done < len) {
        const uint64_t cur = phys_off + done;
        const uint64_t sec_off = cur & ~511ULL;
        const size_t in_sec = static_cast<size_t>(cur & 511ULL);
        const size_t want = len - done;
        size_t io_len = (in_sec + want + 511u) & ~static_cast<size_t>(511u);
        if (io_len > kBlkShmSize) io_len = kBlkShmSize;
        size_t take = io_len - in_sec;
        if (take > want) take = want;

        if (in_sec != 0u || (in_sec + take) != io_len) {
            const usr::BlkBatchReq rreq{false, 0u, sec_off, static_cast<uint32_t>(io_len)};
            if (!c->link.batch(c->blk_shm_id, c->blk_shm, &rreq, 1u)) return false;
        }
        __builtin_memcpy(c->blk_shm + in_sec, src + done, take);
        const usr::BlkBatchReq wreq{true, 0u, sec_off, static_cast<uint32_t>(io_len)};
        if (!c->link.batch(c->blk_shm_id, c->blk_shm, &wreq, 1u)) return false;
        done += take;
    }
    return true;
}

bool blk_sync(void* ctx) {
    auto* c = static_cast<BlkCtx*>(ctx);
    if (!c || c->blk_fd < 0) return false;
    abi::Sqe sq = usr::make_sqe(abi::OpCode::kRead, static_cast<uint32_t>(c->blk_fd), 0, 0, 0, 302);
    sq.flags = abi::kSqeFlagShm;
    sq.aux[0] = c->blk_shm_id;
    sq.aux[1] = abi::kBlkSyncDrive;
    const int32_t r = c->link.flush(sq);
    return r >= 0 || r == abi::kErrNotImpl;
}

uint64_t blk_now_sec(void* ctx) {
    auto* c = static_cast<BlkCtx*>(ctx);
    if (!c || !c->ring) return 0;
    abi::ClockTime now{};
    (void)usr::ring_call(*c->ring, usr::make_sqe(abi::OpCode::kClock, 0, reinterpret_cast<uintptr_t>(&now), sizeof(now), abi::kClockRealtime, 303));
    return now.sec;
}

void blk_log(void* ctx, const char* msg) {
    auto* c = static_cast<BlkCtx*>(ctx);
    if (c && c->ring && msg) usr::KlogLine(*c->ring).s(msg);
}

void skip_mount(const char* mount_at, const char*& sub, size_t& len) {
    const size_t mlen = usr::cstr_len(mount_at);
    if (mlen > 0 && len >= mlen && __builtin_memcmp(sub, mount_at, mlen) == 0 &&
        (len == mlen || sub[mlen] == '/')) {
        sub += mlen;
        len -= mlen;
    }
    while (len > 0 && sub[0] == '/') { ++sub; --len; }
}

struct Tree {
    using Node = reiserfs::Inode;
    reiserfs::ReiserFs& fs;
    const char* at;

    Node root() const { return fs.root_inode; }
    static bool same(const Node& a, const Node& b) { return a.dir_id == b.dir_id && a.objectid == b.objectid; }
    static bool is_dir(const Node& n) { return n.is_dir; }
    static bool is_link(const Node& n) { return n.is_symlink; }
    static usr::Owner owner(const Node& n) { return {n.uid, n.gid, static_cast<uint16_t>(n.mode & 07777u)}; }
    static uint32_t number(const Node& n) { return n.objectid ? n.objectid : 1u; }
    const char* mount_point() const { return at; }

    int32_t lookup(const Node& dir, const char* name, size_t len, Node& out) const {
        if (fs.lookup(dir, name, len, &out)) return abi::kErrOk;
        return fs.dir_lookup(dir, name, len, nullptr, nullptr) ? abi::kErrIo : abi::kErrNoEnt;
    }

    bool read_link(const Node& n, usr::Vec<char>& out) const {
        size_t got = 0;
        return n.size < abi::kPathMax && out.resize(static_cast<size_t>(n.size)) &&
               fs.read_file(n, 0, reinterpret_cast<uint8_t*>(out.data()), out.size(), &got) && got == out.size();
    }
};
using Walked = usr::Walked<reiserfs::Inode>;

struct OpenFid {
    bool            used = false;
    bool            is_ctl = false;
    bool            readable = false;
    bool            writable = false;
    bool            lost = false;
    bool            has_ctl_reply = false;
    reiserfs::Inode inode{};
};

usr::OpenFiles<OpenFid> g_fids;
usr::ClientChains g_chains;
usr::RecordLocks g_locks;
usr::Vec<char> g_ctl_reply;

bool is_inode_open(const reiserfs::Inode& ino) {
    for (size_t i = 0; i < g_fids.size(); ++i) {
        if (g_fids[i].used && !g_fids[i].is_ctl && Tree::same(g_fids[i].inode, ino)) return true;
    }
    return false;
}

void refresh_open_inodes(const reiserfs::Inode& updated) {
    for (size_t i = 0; i < g_fids.size(); ++i) {
        if (g_fids[i].used && !g_fids[i].is_ctl && Tree::same(g_fids[i].inode, updated)) {
            g_fids[i].inode = updated;
        }
    }
}

void reload_open_inodes(reiserfs::ReiserFs& fs) {
    for (size_t i = 0; i < g_fids.size(); ++i) {
        OpenFid& f = g_fids[i];
        if (f.used && !f.is_ctl) {
            f.lost = !fs.read_inode(f.inode.dir_id, f.inode.objectid, &f.inode);
        }
    }
}

void close_fid(reiserfs::ReiserFs& fs, uint32_t fid, uint32_t client_id) {
    if (!g_fids.open(fid)) return;
    const OpenFid f = g_fids[fid - 1u];
    if (!f.is_ctl) usr::drop_locks(g_locks, Tree::number(f.inode), client_id);
    g_fids.close(fid);
    if (f.is_ctl || f.lost || fs.read_only) return;
    if (!is_inode_open(f.inode)) {
        reiserfs::Inode cur{};
        if (fs.read_inode(f.inode.dir_id, f.inode.objectid, &cur)) {
            if (cur.nlink == 0u) (void)fs.destroy_inode(cur);
            else if (f.writable) (void)fs.pack_tail(cur);
        }
    }
}

struct CtlWord {
    const char* text;
    size_t      len;
};

int32_t run_ctl_command(Tree& tree, const usr::Client& who, OpenFid& ctl, const char* text, size_t size) {
    reiserfs::ReiserFs& fs = tree.fs;
    usr::Vec<char> line;
    usr::Vec<CtlWord> words;
    if (!line.append(text, size)) return abi::kErrNoMem;
    for (size_t start = 0, i = 0; i <= line.size(); ++i) {
        if (i < line.size() && line[i] != '\0') continue;
        if ((i < line.size() || i > start) && !words.push(CtlWord{line.data() + start, i - start})) return abi::kErrNoMem;
        start = i + 1;
    }
    if (words.size() < 2u) return abi::kErrInval;
    const auto is = [&](const auto& cmd) { return usr::str_eq(words[0].text, words[0].len, cmd); };
    const char* sub = words[1].text;
    size_t slen = words[1].len;
    skip_mount(tree.at, sub, slen);
    Walked at;
    const int32_t st = usr::walk(tree, who, sub, slen, true, at);
    if (st < 0) return st;

    ctl.has_ctl_reply = false;
    g_ctl_reply.clear();

    if (is("xattr-set")) {
        if (fs.read_only || !who.may(Tree::owner(at.node), usr::kMayWrite)) return abi::kErrPerm;
        if (words.size() != 4u || words[2].len == 0u) return abi::kErrInval;
        return fs.set_xattr(at.node, words[2].text, words[2].len,
                            reinterpret_cast<const uint8_t*>(words[3].text), words[3].len) ? abi::kErrOk : abi::kErrIo;
    }
    if (is("xattr-get")) {
        if (words.size() != 3u || words[2].len == 0u) return abi::kErrInval;
        usr::Vec<uint8_t> val;
        if (!fs.get_xattr(at.node, words[2].text, words[2].len, val)) return abi::kErrNoEnt;
        if (!val.empty() && !g_ctl_reply.append(reinterpret_cast<const char*>(val.data()), val.size())) return abi::kErrNoMem;
        ctl.has_ctl_reply = true;
        return abi::kErrOk;
    }
    if (is("xattr-del")) {
        if (fs.read_only || !who.may(Tree::owner(at.node), usr::kMayWrite)) return abi::kErrPerm;
        if (words.size() != 3u || words[2].len == 0u) return abi::kErrInval;
        return fs.remove_xattr(at.node, words[2].text, words[2].len) ? abi::kErrOk : abi::kErrNoEnt;
    }
    if (is("xattr-list")) {
        if (words.size() != 2u) return abi::kErrInval;
        if (!fs.list_xattrs(at.node, [&](const char* nm, size_t nlen) {
                (void)g_ctl_reply.append(nm, nlen);
                (void)g_ctl_reply.push('\n');
            })) return abi::kErrIo;
        ctl.has_ctl_reply = true;
        return abi::kErrOk;
    }
    return abi::kErrInval;
}

bool describe(const reiserfs::ReiserFs& fs, usr::Vec<char>& out) {
    char line[256];
    const char* hash = fs.hash_code == reiserfs::kHashTea ? "tea"
                     : fs.hash_code == reiserfs::kHashYura ? "rupasov" : "r5";
    const size_t n = usr::fmt_buf(line, "reiserfs v3.%u rw=%u bsz=%u blocks=%u free=%u height=%u hash=%s journal=%u\n",
                                  fs.version == reiserfs::kVersion1 ? 5u : 6u,
                                  fs.read_only ? 0u : 1u, fs.blocksize, fs.block_count, fs.free_blocks,
                                  fs.tree_height, hash, fs.has_internal_journal() ? fs.j_size : 0u);
    return out.append(line, n);
}

int32_t file_control(Tree& tree, abi::IoRing& ring, const abi::IpcMsg& msg, abi::FileControl op) {
    using Op = abi::FileControl;
    char* const page = map_client_shm(ring, static_cast<uint32_t>(msg.file_offset >> 32), 0, 4096);
    if (!page) return abi::kErrInval;
    const usr::Client who(ring, msg);

    if (op == Op::kGetLock || op == Op::kSetLock) {
        if (msg.fid == 0 || !g_fids.open(msg.fid)) return abi::kErrBadFd;
        const OpenFid& f = g_fids[msg.fid - 1u];
        if (f.is_ctl) return abi::kErrNotImpl;
        if (f.lost) return abi::kErrIo;
        return usr::file_lock(g_locks, Tree::number(f.inode), msg.client_id, op, page, f.readable, f.writable);
    }

    if (op == Op::kMkfifo) {
        if (tree.fs.read_only) return usr::refuse_change<reiserfs::Inode>(tree, ring, msg);
        if (msg.fid != 0) return abi::kErrInval;
        const usr::IpcPathView pv(ring, msg);
        if (!pv.ok()) return abi::kErrInval;
        const char* sub = pv.data();
        size_t slen = pv.len();
        skip_mount(tree.at, sub, slen);
        Walked at;
        const int32_t st = usr::may_create(tree, who, usr::walk(tree, who, sub, slen, false, at), at);
        if (st < 0) return st;
        abi::FileAttributes a{};
        __builtin_memcpy(&a, page, sizeof(a));
        const usr::Owner f = who.creates(Tree::owner(at.dir), a.mode & 0777u, false);
        if (!tree.fs.create_entry(at.dir, at.name, at.len, static_cast<uint16_t>(0010000u | f.mode), f.uid, f.gid, nullptr)) {
            return abi::kErrIo;
        }
        if (Tree::same(at.dir, tree.fs.root_inode)) tree.fs.root_inode = at.dir;
        return abi::kErrOk;
    }

    if (op == Op::kSymlink) {
        if (tree.fs.read_only) return usr::refuse_change<reiserfs::Inode>(tree, ring, msg);
        if (msg.fid != 0) return abi::kErrInval;
        const usr::IpcPathView pv(ring, msg);
        if (!pv.ok()) return abi::kErrInval;
        const char* sub = pv.data();
        size_t slen = pv.len();
        skip_mount(tree.at, sub, slen);
        size_t tlen = 0;
        while (tlen < 4096 && page[tlen]) ++tlen;
        if (tlen == 0 || tlen == 4096) return abi::kErrInval;
        Walked at;
        const int32_t st = usr::may_create(tree, who, usr::walk(tree, who, sub, slen, false, at), at);
        if (st < 0) return st;
        const usr::Owner f = who.creates(Tree::owner(at.dir), 0777u, false);
        if (!tree.fs.create_entry(at.dir, at.name, at.len, static_cast<uint16_t>(0120000u | f.mode),
                                  f.uid, f.gid, nullptr, page, tlen)) return abi::kErrIo;
        if (Tree::same(at.dir, tree.fs.root_inode)) tree.fs.root_inode = at.dir;
        return abi::kErrOk;
    }

    Walked at;
    reiserfs::Inode& n = at.node;
    if (msg.fid != 0) {
        if (!g_fids.open(msg.fid)) return abi::kErrBadFd;
        if (g_fids[msg.fid - 1u].is_ctl) return abi::kErrNotImpl;
        if (g_fids[msg.fid - 1u].lost) return abi::kErrIo;
        n = g_fids[msg.fid - 1u].inode;
        if (!tree.fs.read_inode(n.dir_id, n.objectid, &n)) return abi::kErrIo;
    } else {
        const usr::IpcPathView pv(ring, msg);
        if (!pv.ok()) return abi::kErrInval;
        const char* sub = pv.data();
        size_t len = pv.len();
        skip_mount(tree.at, sub, len);
        const int32_t status = usr::walk(tree, who, sub, len, op != Op::kLstat && op != Op::kReadlink, at);
        if (status < 0) return status;
    }

    if (op == Op::kReadlink) {
        usr::Vec<char> target;
        if (!n.is_symlink || !tree.read_link(n, target)) return abi::kErrInval;
        const size_t len = target.size() < 4096u ? target.size() : 4096u;
        __builtin_memcpy(page, target.data(), len);
        return static_cast<int32_t>(len);
    }

    usr::Owner f = Tree::owner(n);
    abi::FileAttributes a{};
    if (op == Op::kStat || op == Op::kLstat) {
        const auto size = static_cast<uint32_t>(n.size > UINT32_MAX ? UINT32_MAX : n.size);
        a = {Tree::number(n), n.mode, size, n.blocks, tree.fs.blocksize,
             n.nlink, f.uid, f.gid, n.atime, n.mtime, n.ctime};
        __builtin_memcpy(page, &a, sizeof(a));
        return abi::kErrOk;
    }

    __builtin_memcpy(&a, page, sizeof(a));
    const int32_t status = tree.fs.read_only ? static_cast<int32_t>(abi::kErrPerm) : who.change(f, op, a);
    if (status < 0) return status;
    n.uid = f.uid;
    n.gid = f.gid;
    n.mode = static_cast<uint16_t>((n.mode & ~07777u) | f.mode);
    if (op == Op::kSetTimes) {
        n.atime = a.atime;
        n.mtime = a.mtime;
    }
    n.ctime = tree.fs.now_sec();
    if (!tree.fs.write_inode(n)) return abi::kErrIo;
    refresh_open_inodes(n);
    if (Tree::same(n, tree.fs.root_inode)) tree.fs.root_inode = n;
    return abi::kErrOk;
}

} // namespace

extern "C" [[gnu::section(".text.user_entry")]] void _start(uintptr_t task_id) {
    abi::IoRing ring;
    usr::ring_init(ring);
    usr::init_heap(&ring);
    (void)usr::take_stop_requests(ring);

    const int32_t shm_id = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kShmCreate, 0, 0, kBlkShmSize, 0, 100));
    uint8_t* shm_buf = shm_id > 0
        ? reinterpret_cast<uint8_t*>(usr::shm_map(ring, static_cast<uint32_t>(shm_id), kBlkShmSize))
        : nullptr;

    const usr::MountArgs args(ring);
    const char* const at = args.at ? args.at : "/reiserfs";
    char dev_path[usr::kDevicePath]{};
    const int32_t dev = args.open(ring, &dev_path);
    if (dev < 0 || !shm_buf) usr::exit(ring, 1);

    static BlkCtx blk{};
    blk.ring = &ring;
    blk.blk_fd = dev;
    blk.blk_shm_id = static_cast<uint32_t>(shm_id);
    blk.blk_shm = shm_buf;
    if (!blk.link.init(ring, dev_path, args.open_flags(), dev)) usr::exit(ring, 1);

    static reiserfs::ReiserFs fs{};
    fs.io = reiserfs::BlockIo{
        &blk,
        blk_read_phys,
        args.rw ? blk_write_phys : nullptr,
        blk_sync,
        blk_now_sec,
        blk_log,
    };

    const uint64_t ram = usr::query_system_ram_bytes(ring);
    fs.cache_bytes = static_cast<size_t>(ram / 32u < kMostCache ? ram / 32u : kMostCache);
    if (!fs.probe_and_mount(args.rw)) usr::exit(ring, 1);

    const uint32_t serve_flags = abi::kServePrefix | abi::kServeBatch | abi::kServeFiles |
                                 abi::kServeFsSpace | abi::kServeFileControl | (fs.read_only ? abi::kServeReadOnly : 0u);
    auto serve = usr::make_sqe(abi::OpCode::kServe, 0, reinterpret_cast<uintptr_t>(at),
                               static_cast<uint32_t>(usr::cstr_len(at)), serve_flags, 103);
    usr::set_serve_fstype(serve, "reiserfs");
    (void)usr::ring_call(ring, serve);

    usr::PmHook pm;
    {
        char pm_name[28]{};
        size_t pn = usr::append_str(pm_name, 0, "05-reiserfs-");
        pn = usr::append_uint(pm_name, pn, static_cast<uint64_t>(task_id));
        pm_name[pn] = '\0';
        (void)pm.init(ring, pm_name);
    }

    Tree tree{fs, at};
    abi::IpcMsg msg{};
    bool ending = false, was_aborted = false;
    uint64_t commit_at = 0;

    for (;;) {
        if (usr::stop_requested()) {
            if (fs.dirty) (void)fs.commit_transaction();
            usr::exit(ring, 0);
        }

        uint32_t wait_ms = 0;
        if (fs.dirty) {
            const uint64_t now = usr::clock_us(ring);
            if (commit_at == 0) commit_at = now + kCommitUs;
            if (now >= commit_at) (void)fs.commit_transaction();
            else wait_ms = static_cast<uint32_t>((commit_at - now) / 1000u) + 1u;
        }
        if (!fs.dirty) commit_at = 0;
        if (fs.aborted && !was_aborted) reload_open_inodes(fs), was_aborted = true;

        abi::Sqe recv_sq = usr::make_sqe(abi::OpCode::kIpcRecv, abi::kIpcRecvAny, reinterpret_cast<uintptr_t>(&msg), sizeof(msg),
                                         wait_ms ? abi::kIpcRecvTimeout : 0u, 104);
        recv_sq.aux[1] = wait_ms;
        usr::stop_ends_wait(recv_sq);
        const int32_t r = usr::ipc_recv(ring, recv_sq);
        if (r <= 0) continue;
        if (pm.handle(
                ring, msg,
                [&]() -> int32_t {
                    if (!fs.read_only) (void)fs.commit_transaction();
                    return abi::kErrOk;
                },
                [&]() -> int32_t { return abi::kErrOk; })) {
            continue;
        }

        int32_t reply_status = abi::kErrOk;
        abi::Sqe reply_sq = usr::make_sqe(abi::OpCode::kIpcReply, msg.req_id, 0, 0, 0, 105);
        const uint32_t op = msg.op;
        const bool is_linked = (msg.reserved & abi::kIpcFlagLink) != 0;
        const bool use_last_fid = (msg.reserved & abi::kIpcFlagLastFid) != 0;
        usr::ClientChain* ch = (is_linked || use_last_fid) ? g_chains.get(msg.client_id) : nullptr;
        if (use_last_fid) msg.fid = ch ? ch->fid : 0u;

        if (!fs.mounted) {
            reply_status = abi::kErrNoEnt;
        } else if (ch && ch->err < 0) {
            if (op == static_cast<uint32_t>(abi::OpCode::kClose) && use_last_fid && g_fids.open(ch->fid)) {
                close_fid(fs, ch->fid, msg.client_id);
                ch->fid = 0;
            }
            reply_status = ch->err;
        } else if (op == static_cast<uint32_t>(abi::OpCode::kOpen)) {
            usr::IpcPathView pv(ring, msg);
            if (!pv.ok()) {
                reply_status = abi::kErrInval;
            } else if (usr::is_fs_space(pv)) {
                reply_status = usr::open_fs_space(msg.file_offset);
            } else {
                const char* sub = pv.data();
                size_t slen = pv.len();
                skip_mount(at, sub, slen);
                if (usr::str_eq(sub, slen, ".ctl")) {
                    const int32_t slot = g_fids.free_slot();
                    if (slot < 0) reply_status = abi::kErrNoMem;
                    else {
                        g_fids[slot] = OpenFid{true, true, true, (msg.file_offset & abi::kOpenWrite) != 0, false, false, reiserfs::Inode{}};
                        reply_status = slot + 1;
                    }
                } else {
                    const auto flags = static_cast<uint32_t>(msg.file_offset);
                    const bool want_write = (flags & abi::kOpenWrite) != 0;
                    const bool want_read = (flags & abi::kOpenRead) != 0 || !want_write;
                    const bool want_create = (flags & abi::kOpenCreate) != 0;
                    const bool want_trunc = (flags & abi::kOpenTrunc) != 0;
                    reiserfs::Inode unused{};
                    if ((want_write || want_create || want_trunc) && fs.read_only) {
                        reply_status = usr::open_read_only(tree, usr::Client(ring, msg), sub, slen, msg.file_offset, unused);
                        if (reply_status == abi::kErrOk) reply_status = abi::kErrPerm;
                    } else {
                        const usr::Client who(ring, msg);
                        Walked w;
                        const int32_t found = usr::walk(tree, who, sub, slen, abi::follow_open(flags), w);
                        reiserfs::Inode& ent = w.node;
                        reply_status = usr::may_open(tree, who, found, w, flags);
                        if (reply_status == abi::kErrOk && found == abi::kErrOk && ent.is_fifo && is_linked) {
                            reply_status = abi::kErrNoBatch;
                        } else if (reply_status == abi::kErrOk && found < 0) {
                            const usr::Owner f = who.creates(Tree::owner(w.dir), abi::creation_mode(flags, 0644u), false);
                            if (!fs.create_entry(w.dir, w.name, w.len, static_cast<uint16_t>(0100000u | f.mode), f.uid, f.gid, &ent)) {
                                reply_status = abi::kErrIo;
                            } else if (Tree::same(w.dir, fs.root_inode)) {
                                fs.root_inode = w.dir;
                            }
                        } else if (reply_status == abi::kErrOk && ent.is_dir && want_write) {
                            reply_status = abi::kErrPerm;
                        } else if (reply_status == abi::kErrOk && !ent.is_dir && !ent.is_fifo && want_trunc) {
                            if (!fs.truncate_file(ent, 0)) reply_status = abi::kErrIo;
                            else refresh_open_inodes(ent);
                        }
                        const int32_t slot = reply_status == abi::kErrOk ? g_fids.free_slot() : 0;
                        if (slot < 0) reply_status = abi::kErrNoMem;
                        else if (reply_status == abi::kErrOk) {
                            g_fids[slot] = OpenFid{true, false, want_read, want_write, false, false, ent};
                            reply_status = slot + 1;
                            if (ent.is_fifo) {
                                reply_sq.aux[0] = abi::kReplyFifo;
                                reply_sq.aux[1] = Tree::number(ent);
                            }
                        }
                    }
                }
            }
        } else if (op == static_cast<uint32_t>(abi::OpCode::kRead)) {
            const uint32_t fid = msg.fid;
            if (fid == usr::kFsSpaceFid) {
                char* dst = msg.shm_id ? map_client_shm(ring, msg.shm_id, msg.shm_offset, msg.len) : nullptr;
                reply_status = usr::read_fs_space(
                    msg, dst,
                    {.blocks = fs.block_count, .free_blocks = fs.free_blocks,
                     .available_blocks = fs.free_blocks, .block_size = fs.blocksize},
                    args.dev);
            } else if (!g_fids.open(fid)) {
                reply_status = abi::kErrBadFd;
            } else if (msg.shm_id == 0 || msg.len == 0) {
                reply_status = abi::kErrInval;
            } else {
                char* dst = map_client_shm(ring, msg.shm_id, msg.shm_offset, msg.len);
                if (!dst) {
                    reply_status = abi::kErrInval;
                } else if (g_fids[fid - 1u].is_ctl) {
                    if (g_fids[fid - 1u].has_ctl_reply) {
                        reply_status = static_cast<int32_t>(usr::read_slice(g_ctl_reply.data(), g_ctl_reply.size(),
                                                                            msg.file_offset, dst + msg.shm_offset, msg.len));
                    } else {
                        usr::Vec<char> info;
                        reply_status = describe(fs, info)
                            ? static_cast<int32_t>(usr::read_slice(info.data(), info.size(), msg.file_offset, dst + msg.shm_offset, msg.len))
                            : static_cast<int32_t>(abi::kErrNoMem);
                    }
                } else if (g_fids[fid - 1u].lost) {
                    reply_status = abi::kErrIo;
                } else if (g_fids[fid - 1u].inode.is_dir) {
                    const bool is_root_dir = Tree::same(g_fids[fid - 1u].inode, fs.root_inode);
                    reply_status = g_fids.read_dir(fid, msg.file_offset, dst + msg.shm_offset, msg.len, [&](usr::DirText& out) {
                        return fs.list_dir(g_fids[fid - 1u].inode, [&](const char* name, size_t len, uint32_t td, uint32_t to) {
                            if (is_root_dir && len == sizeof(reiserfs::kPrivDirName) - 1u &&
                                __builtin_memcmp(name, reiserfs::kPrivDirName, len) == 0) return;
                            reiserfs::Inode child{};
                            const bool is_dir = fs.read_inode(td, to, &child) && child.is_dir;
                            out.add(name, len, is_dir);
                        }) ? abi::kErrOk : abi::kErrIo;
                    });
                } else {
                    size_t got = 0;
                    if (!fs.read_file(g_fids[fid - 1u].inode, msg.file_offset,
                                      reinterpret_cast<uint8_t*>(dst + msg.shm_offset), msg.len, &got)) {
                        reply_status = abi::kErrIo;
                    } else {
                        if (got < msg.len) dst[msg.shm_offset + got] = '\0';
                        reply_status = static_cast<int32_t>(got);
                    }
                }
            }
        } else if (op == static_cast<uint32_t>(abi::OpCode::kWrite)) {
            const uint32_t fid = msg.fid;
            if (!g_fids.open(fid)) {
                reply_status = abi::kErrBadFd;
            } else {
                const char* src = msg.data;
                size_t wlen = msg.len;
                bool bad_shm = false;
                if (msg.shm_id != 0) {
                    const char* cbuf = map_client_shm(ring, msg.shm_id, msg.shm_offset, msg.len);
                    if (!cbuf) bad_shm = true;
                    else src = cbuf + msg.shm_offset;
                } else if (wlen > sizeof(msg.data)) {
                    wlen = sizeof(msg.data);
                }
                if (bad_shm) {
                    reply_status = abi::kErrInval;
                } else if (g_fids[fid - 1u].is_ctl) {
                    if (usr::starts_with(src, wlen, "sync")) {
                        if (!abi::client_root(msg)) reply_status = abi::kErrPerm;
                        else reply_status = fs.commit_transaction() ? static_cast<int32_t>(wlen) : abi::kErrIo;
                    } else if (usr::starts_with(src, wlen, "unmount")) {
                        bool in_use = false;
                        for (size_t i = 0; i < g_fids.size(); ++i) {
                            if (g_fids[i].used && (i + 1u) != fid) in_use = true;
                        }
                        if (!abi::client_root(msg)) reply_status = abi::kErrPerm;
                        else if (in_use) reply_status = abi::kErrBusy;
                        else if (!fs.read_only && !fs.commit_transaction()) reply_status = abi::kErrIo;
                        else {
                            ending = true;
                            reply_status = static_cast<int32_t>(wlen);
                        }
                    } else {
                        reply_status = run_ctl_command(tree, usr::Client(ring, msg), g_fids[fid - 1u], src, wlen);
                        if (reply_status == abi::kErrOk) reply_status = static_cast<int32_t>(wlen);
                    }
                } else if (g_fids[fid - 1u].lost) {
                    reply_status = abi::kErrIo;
                } else if (fs.read_only || !g_fids[fid - 1u].writable || g_fids[fid - 1u].inode.is_dir) {
                    reply_status = abi::kErrPerm;
                } else {
                    OpenFid& f = g_fids[fid - 1u];
                    const uint64_t foff = (msg.reserved & abi::kIpcFlagAppend) ? f.inode.size : msg.file_offset;
                    size_t written = 0;
                    if (!fs.write_file(f.inode, foff, reinterpret_cast<const uint8_t*>(src), wlen, &written)) {
                        reply_status = abi::kErrIo;
                    } else {
                        refresh_open_inodes(f.inode);
                        reply_status = static_cast<int32_t>(written);
                    }
                }
            }
        } else if (op == static_cast<uint32_t>(abi::OpCode::kFtruncate)) {
            if (fs.read_only) reply_status = abi::kErrPerm;
            else if (!g_fids.open(msg.fid) || !g_fids[msg.fid - 1u].writable) reply_status = abi::kErrBadFd;
            else if (g_fids[msg.fid - 1u].lost) reply_status = abi::kErrIo;
            else if (g_fids[msg.fid - 1u].is_ctl || g_fids[msg.fid - 1u].inode.is_dir) reply_status = abi::kErrInval;
            else {
                OpenFid& f = g_fids[msg.fid - 1u];
                if (!fs.truncate_file(f.inode, msg.file_offset)) reply_status = abi::kErrIo;
                else {
                    refresh_open_inodes(f.inode);
                    reply_status = abi::kErrOk;
                }
            }
        } else if (op == static_cast<uint32_t>(abi::OpCode::kMkdir)) {
            if (fs.read_only) {
                reply_status = usr::refuse_change<reiserfs::Inode>(tree, ring, msg);
            } else {
                usr::IpcPathView pv(ring, msg);
                if (!pv.ok()) reply_status = abi::kErrInval;
                else {
                    const char* sub = pv.data();
                    size_t slen = pv.len();
                    skip_mount(at, sub, slen);
                    const usr::Client who(ring, msg);
                    Walked w;
                    reply_status = usr::may_create(tree, who, usr::walk(tree, who, sub, slen, false, w), w);
                    if (reply_status == abi::kErrOk) {
                        const usr::Owner f = who.creates(Tree::owner(w.dir), abi::creation_mode(static_cast<uint32_t>(msg.file_offset), 0755u), true);
                        if (!fs.create_entry(w.dir, w.name, w.len, static_cast<uint16_t>(0040000u | f.mode), f.uid, f.gid, nullptr)) {
                            reply_status = abi::kErrIo;
                        } else if (Tree::same(w.dir, fs.root_inode)) {
                            fs.root_inode = w.dir;
                        }
                    }
                }
            }
        } else if (op == static_cast<uint32_t>(abi::OpCode::kUnlink)) {
            if (fs.read_only) {
                reply_status = usr::refuse_change<reiserfs::Inode>(tree, ring, msg);
            } else {
                usr::IpcPathView pv(ring, msg);
                if (!pv.ok()) reply_status = abi::kErrInval;
                else {
                    const char* sub = pv.data();
                    size_t slen = pv.len();
                    skip_mount(at, sub, slen);
                    const usr::Client who(ring, msg);
                    Walked w;
                    reply_status = usr::may_remove(tree, who, usr::walk(tree, who, sub, slen, false, w), w, msg.file_offset);
                    if (reply_status == abi::kErrOk) {
                        if (w.node.is_dir && !fs.dir_is_empty(w.node)) {
                            reply_status = abi::kErrNotEmpty;
                        } else {
                            reiserfs::Inode updated{};
                            const bool defer = !w.node.is_dir && is_inode_open(w.node);
                            if (!fs.unlink_in(w.dir, w.name, w.len, defer, &updated)) {
                                reply_status = abi::kErrIo;
                            } else {
                                if (Tree::same(w.dir, fs.root_inode)) fs.root_inode = w.dir;
                                refresh_open_inodes(updated);
                            }
                        }
                    }
                }
            }
        } else if (op == static_cast<uint32_t>(abi::OpCode::kLink)) {
            const usr::IpcRenamePaths rp(ring, msg);
            if (fs.read_only) reply_status = usr::refuse_change<reiserfs::Inode>(tree, ring, msg);
            else if (!rp.ok()) reply_status = abi::kErrInval;
            else {
                const char *src = rp.src(), *dst = rp.dst();
                size_t slen = rp.slen(), dlen = rp.dlen();
                skip_mount(at, src, slen);
                skip_mount(at, dst, dlen);
                const usr::Client who(ring, msg);
                Walked from, to;
                int32_t to_found = 0;
                reply_status = usr::walk_rename(tree, who, src, slen, dst, dlen, from, to, to_found);
                if (reply_status == abi::kErrOk) reply_status = usr::may_create(tree, who, to_found, to);
                if (reply_status == abi::kErrOk) {
                    if (from.node.is_dir) reply_status = abi::kErrPerm;
                    else if (!who.may_link(Tree::owner(from.node), (from.node.mode & 0170000u) == 0100000u)) reply_status = abi::kErrPerm;
                    else if (!fs.link_entry(from.node, to.dir, to.name, to.len)) reply_status = abi::kErrIo;
                    else {
                        if (Tree::same(to.dir, fs.root_inode)) fs.root_inode = to.dir;
                        refresh_open_inodes(from.node);
                    }
                }
            }
        } else if (op == static_cast<uint32_t>(abi::OpCode::kRename)) {
            if (fs.read_only) {
                reply_status = usr::refuse_change<reiserfs::Inode>(tree, ring, msg);
            } else {
                usr::IpcRenamePaths rp(ring, msg);
                if (!rp.ok()) reply_status = abi::kErrInval;
                else {
                    const char *src = rp.src(), *dst = rp.dst();
                    size_t slen = rp.slen(), dlen = rp.dlen();
                    skip_mount(at, src, slen);
                    skip_mount(at, dst, dlen);
                    const usr::Client who(ring, msg);
                    Walked from, to;
                    int32_t to_found = 0;
                    const int32_t found = usr::walk_rename(tree, who, src, slen, dst, dlen, from, to, to_found);
                    reply_status = usr::may_rename(tree, who, found, from, to_found, to);
                    if (reply_status == abi::kErrOk) {
                        const bool replaces = to_found == abi::kErrOk && !Tree::same(to.node, from.node);
                        if ((from.node.is_dir && fs.is_within(to.dir, from.node)) || (replaces && to.node.is_dir != from.node.is_dir)) {
                            reply_status = abi::kErrInval;
                        } else if (replaces && to.node.is_dir && !fs.dir_is_empty(to.node)) {
                            reply_status = abi::kErrNotEmpty;
                        } else {
                            const bool defer = replaces && !to.node.is_dir && is_inode_open(to.node);
                            reiserfs::Inode replaced{};
                            if (!fs.rename_in(from.dir, from.name, from.len, to.dir, to.name, to.len, defer, &replaced)) {
                                reply_status = abi::kErrIo;
                            } else {
                                if (Tree::same(from.dir, fs.root_inode)) fs.root_inode = from.dir;
                                if (Tree::same(to.dir, fs.root_inode)) fs.root_inode = to.dir;
                                if (replaces) refresh_open_inodes(replaced);
                            }
                        }
                    }
                }
            }
        } else if (op == static_cast<uint32_t>(abi::OpCode::kFileControl)) {
            const auto fop = static_cast<abi::FileControl>(static_cast<uint32_t>(msg.file_offset));
            reply_status = fop == abi::FileControl::kSync
                ? (fs.commit_transaction() ? abi::kErrOk : abi::kErrIo)
                : file_control(tree, ring, msg, fop);
        } else if (op == static_cast<uint32_t>(abi::OpCode::kDropLocks)) {
            if (g_fids.open(msg.fid) && !g_fids[msg.fid - 1u].is_ctl) {
                usr::drop_locks(g_locks, Tree::number(g_fids[msg.fid - 1u].inode), msg.client_id);
            }
        } else if (op == static_cast<uint32_t>(abi::OpCode::kClose)) {
            close_fid(fs, msg.fid, msg.client_id);
            if (use_last_fid && ch) ch->fid = 0;
        } else if (op == static_cast<uint32_t>(abi::OpCode::kStat)) {
            usr::IpcPathView pv(ring, msg);
            reiserfs::Inode ent{};
            bool is_ctl = false;
            bool found = g_fids.open(msg.fid);
            if (found) {
                is_ctl = g_fids[msg.fid - 1u].is_ctl;
                ent = g_fids[msg.fid - 1u].inode;
                if (!is_ctl) (void)fs.read_inode(ent.dir_id, ent.objectid, &ent);
            } else if (msg.fid == 0 && pv.ok()) {
                const char* sub = pv.data();
                size_t slen = pv.len();
                skip_mount(at, sub, slen);
                if (usr::str_eq(sub, slen, ".ctl")) {
                    is_ctl = true;
                    found = true;
                } else {
                    Walked w;
                    reply_status = usr::walk(tree, usr::Client(ring, msg), sub, slen, !(msg.file_offset & abi::kStatNoFollow), w);
                    found = reply_status == abi::kErrOk;
                    ent = w.node;
                }
            }
            if (!found) {
                if (reply_status == abi::kErrOk) reply_status = abi::kErrNoEnt;
            } else {
                const uint32_t kind = is_ctl ? 4u : (ent.is_dir ? 2u : (ent.is_symlink ? 3u : (ent.is_fifo ? 5u : 1u)));
                const uint64_t size64 = (is_ctl || ent.is_dir) ? 0ULL : ent.size;
                const uint32_t size32 = size64 > 0xFFFFFFFFULL ? 0xFFFFFFFFu : static_cast<uint32_t>(size64);
                abi::StatInfo st{};
                st.inode = is_ctl ? 0u : Tree::number(ent);
                st.kind = kind;
                st.size = size32;
                st.blocks = ent.blocks;
                if (msg.shm_id != 0 && (msg.reserved & abi::kIpcFlagPathShm) == 0) {
                    char* dst = map_client_shm(ring, msg.shm_id, msg.shm_offset, sizeof(st));
                    if (dst) __builtin_memcpy(dst + msg.shm_offset, &st, sizeof(st));
                }
                reply_status = static_cast<int32_t>((kind << 28) | (size32 & 0x0FFFFFFFu));
                if (!is_ctl) {
                    reply_sq.aux[0] = abi::kReplyStat;
                    reply_sq.aux[1] = static_cast<uint64_t>(((size32 >> 28) & 0xFu) | abi::kReplyStatMtime);
                    reply_sq.aux[2] = abi::kStatModeValid | (ent.mode & 0xFFFu);
                    reply_sq.offset = ent.mtime;
                    reply_sq.len = 0u;
                }
            }
        } else {
            reply_status = abi::kErrNotImpl;
        }

        if (ch && ch->err == 0 && is_linked) {
            if (op == static_cast<uint32_t>(abi::OpCode::kOpen)) {
                if (reply_status >= 0) ch->fid = static_cast<uint32_t>(reply_status);
                else ch->err = reply_status;
            } else if (reply_status < 0) {
                ch->err = reply_status;
            }
        }
        if (ch && !is_linked) {
            ch->fid = 0;
            ch->err = 0;
        }

        reply_sq.op_flags = static_cast<uint32_t>(reply_status);
        usr::reply_link(reply_sq);
        usr::ring_call(ring, reply_sq);
        if (ending) usr::exit(ring, 0);
    }
}
