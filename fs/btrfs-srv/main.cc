// Copy-on-Write Btrfs filesystem server (single-device; native multi-device Btrfs pools are intentionally unsupported — use LVM2)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "btrfs.h"
#include "scrub.h"

#include "abi/ring.h"
#include "common/blk_link.h"
#include "common/fs_space.h"
#include "common/klog.h"
#include "common/lru_cache.h"
#include "common/mount_args.h"
#include "common/open_files.h"
#include "common/path_walk.h"
#include "common/pm_hook.h"
#include "common/random.h"
#include "common/ring_client.h"
#include "common/stop.h"

namespace {

#if __SIZEOF_POINTER__ == 8 && !defined(__sparc__) && !defined(__mips__)
constexpr size_t kBlkShmSize = 262144u;
#else
constexpr size_t kBlkShmSize = 65536u;
#endif

constexpr size_t kMostCache = 8u << 20;
constexpr uint64_t kCommitUs = 5000000; // as the journal of ext2-srv
constexpr uint64_t kDropUs = 20000; // of removing old subvolumes between two requests
constexpr uint64_t kScrubUs = 4000; // of scrub without a look at the requests
constexpr uint64_t kScrubEveryUs = 50000; // while there is always another request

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

        // Preserve unaligned head/tail bytes via RMW when not 512-byte aligned.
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

bool blk_random(void* ctx, uint8_t* out, size_t len) {
    auto* c = static_cast<BlkCtx*>(ctx);
    return c && c->ring && usr::wait_random(*c->ring, out, len);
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

// The file system as usr::walk() sees it
struct Tree {
    using Node = btrfs::BtrfsInode;
    btrfs::BtrfsFs& fs;
    const char* at;

    Node root() const { return fs.root_inode; }
    static bool same(const Node& a, const Node& b) { return a.ino == b.ino && a.root == b.root; }
    static bool is_dir(const Node& n) { return n.is_dir; }
    static bool is_link(const Node& n) { return n.is_symlink; }
    static usr::Owner owner(const Node& n) { return {n.uid, n.gid, static_cast<uint16_t>(n.mode & 07777u)}; }

    int32_t lookup(const Node& dir, const char* name, size_t len, Node& out) const {
        btrfs::DirEntry e{};
        if (fs.lookup(dir, name, len, &out)) return abi::kErrOk;
        return fs.dir_lookup(fs.tree_of(dir), dir.ino, name, len, &e) ? abi::kErrIo : abi::kErrNoEnt;
    }
    const char* mount_point() const { return at; }
    bool is_subvol(const Node& n) const { return n.ino == fs.tree_of(n).dirid; }

    // Every subvolume has the same inode numbers, but programs tell files by them.
    static uint32_t number(const Node& n) {
        const auto id = static_cast<uint32_t>(n.root == btrfs::kFsTreeObjectId ? n.ino : n.ino + n.root * 0x9E3779B1u);
        return id ? id : 1u;
    }
    bool read_link(const Node& n, usr::Vec<char>& out) const {
        size_t got = 0;
        return n.size < abi::kPathMax && out.resize(static_cast<size_t>(n.size)) &&
               fs.read_file(n, 0, reinterpret_cast<uint8_t*>(out.data()), out.size(), &got) && got == out.size();
    }
};
using Walked = usr::Walked<btrfs::BtrfsInode>;

struct OpenFid {
    bool              used = false;
    bool              is_ctl = false;
    bool              writable = false;
    bool              lost = false; // with the transaction that made it
    bool              asks = false; // .ctl: about the property of the inode
    btrfs::BtrfsInode inode{};
};

usr::OpenFiles<OpenFid> g_fids;
usr::ClientChains g_chains;

void refresh_open_inodes(const btrfs::BtrfsInode& updated) {
    for (size_t i = 0; i < g_fids.size(); ++i) {
        if (g_fids[i].used && !g_fids[i].is_ctl && Tree::same(g_fids[i].inode, updated)) {
            g_fids[i].inode = updated;
        }
    }
}

// After a failed transaction the volume is as the last commit left it.
void reload_open_inodes(btrfs::BtrfsFs& fs) {
    for (size_t i = 0; i < g_fids.size(); ++i) {
        OpenFid& f = g_fids[i];
        if (f.used && !f.is_ctl) f.lost = !fs.read_again(f.inode);
    }
}

bool is_open(void* /*ctx*/, uint64_t root, uint64_t ino) {
    for (size_t i = 0; i < g_fids.size(); ++i) {
        if (g_fids[i].used && !g_fids[i].is_ctl && g_fids[i].inode.ino == ino && g_fids[i].inode.root == root) return true;
    }
    return false;
}

int32_t remove_subvol(btrfs::BtrfsFs& fs, const Walked& w) {
    const uint64_t id = w.node.root;
    if (!fs.can_change(w.dir)) return abi::kErrPerm;
    if (fs.has_subvols(id)) return abi::kErrNotEmpty;
    if (fs.is_default_subvol(id)) return abi::kErrBusy;
    for (size_t i = 0; i < g_fids.size(); ++i) {
        if (g_fids[i].used && !g_fids[i].is_ctl && g_fids[i].inode.root == id) return abi::kErrBusy;
    }
    return fs.delete_subvol(w.dir, w.name, w.len) ? abi::kErrOk : abi::kErrIo;
}

int32_t make_hard_link(btrfs::BtrfsFs& fs, const usr::Client& who, Walked& file, const Walked& to) {
    btrfs::BtrfsInode& n = file.node;
    if (n.is_dir) return abi::kErrPerm;
    if (n.root != to.dir.root) return abi::kErrXDev;
    if (!who.may_link(Tree::owner(n), (n.mode & 0170000u) == 0100000u) || !fs.can_change(n) || !fs.can_link(n, to.dir, to.name, to.len)) return abi::kErrPerm;
    if (!fs.link_in(n, to.dir, to.name, to.len)) return abi::kErrIo;
    refresh_open_inodes(n);
    return abi::kErrOk;
}

void close_fid(btrfs::BtrfsFs& fs, uint32_t fid) {
    if (!g_fids.open(fid)) return;
    const OpenFid f = g_fids[fid - 1u];
    g_fids.close(fid);
    if (f.is_ctl) return;
    if (!is_open(nullptr, f.inode.root, f.inode.ino)) (void)fs.closed(f.inode);
}

struct Word {
    const char* text;
    size_t      len;
};

// "subvolume", "delete", "snapshot" and "snapshot-ro" (read only) with the paths, each after a NUL,
// "scrub" with "start", "start-ro" (only checks) or "cancel", "compression" with a path and what the file gets, "zstd", "none" or nothing, and "get-compression", after which .ctl has the answer
int32_t run_command(Tree& tree, btrfs::Scrub& scrub, const usr::Client& who, OpenFid& ctl, const char* text, size_t size) {
    btrfs::BtrfsFs& fs = tree.fs;
    usr::Vec<char> line; // the client may change what it sent
    usr::Vec<Word> words;
    if (!line.append(text, size)) return abi::kErrNoMem;
    for (size_t start = 0, i = 0; i <= line.size(); ++i) {
        if (i < line.size() && line[i] != '\0') continue;
        if ((i < line.size() || i > start) && !words.push(Word{line.data() + start, i - start})) return abi::kErrNoMem;
        start = i + 1;
    }
    const auto is = [&](const auto& name) { return usr::str_eq(words[0].text, words[0].len, name); };
    const auto find = [&](Word path, bool follow, Walked& at) {
        skip_mount(tree.at, path.text, path.len);
        return usr::walk_inside(tree, who, path.text, path.len, follow, at);
    };
    if (words.size() < 2) return abi::kErrInval;
    if (is("scrub")) {
        const auto asks = [&](const auto& what) { return words.size() == 2u && usr::str_eq(words[1].text, words[1].len, what); };
        if (who.uid() != 0) return abi::kErrPerm;
        if (asks("cancel")) return scrub.running() ? (scrub.end(btrfs::Scrub::State::kCanceled), abi::kErrOk) : abi::kErrNoEnt;
        if (!asks("start") && !asks("start-ro")) return abi::kErrInval;
        if (scrub.running()) return abi::kErrBusy;
        if (!scrub.can_check()) return abi::kErrNotImpl;
        scrub.start(asks("start-ro"));
        return abi::kErrOk;
    }
    Walked at;
    if (is("compression") || is("get-compression")) {
        const int32_t status = find(words[1], true, at);
        if (status < 0) return status;
        ctl.asks = is("get-compression");
        ctl.inode = at.node;
        if (ctl.asks) return words.size() == 2u ? abi::kErrOk : abi::kErrInval;
        const Word value = words.size() == 3u ? words[2] : Word{"", 0};
        const uint8_t algo = btrfs::BtrfsFs::parse_compression(value.text, value.len);
        const bool is_none = usr::str_eq(value.text, value.len, "none");
        if (words.size() > 3u || (value.len != 0 && algo == btrfs::kCompressionNone && !is_none)) return abi::kErrInval;
        if (!who.may(Tree::owner(at.node), usr::kMayWrite) || !fs.can_change(at.node)) return abi::kErrPerm;
        if (at.node.is_symlink || (algo != btrfs::kCompressionNone && !fs.may_compress(at.node))) return abi::kErrInval;
        if (!fs.set_compression(at.node, value.text, value.len)) return abi::kErrIo;
        refresh_open_inodes(at.node);
        return abi::kErrOk;
    }
    if (is("set-default")) {
        if (who.uid() != 0 || fs.read_only) return abi::kErrPerm;
        if (words.size() != 2u || words[1].len == 0u) return abi::kErrInval;
        uint64_t id = 0;
        for (size_t i = 0; i < words[1].len; ++i) {
            const char c = words[1].text[i];
            if (c < '0' || c > '9') return abi::kErrInval;
            if (id > (UINT64_MAX - static_cast<uint64_t>(c - '0')) / 10u) return abi::kErrInval;
            id = id * 10u + static_cast<uint64_t>(c - '0');
        }
        return fs.set_default_subvol(id) ? abi::kErrOk : abi::kErrInval;
    }
    const bool is_snapshot = is("snapshot"), is_read_only = is("snapshot-ro");
    if (words.size() != (is_snapshot || is_read_only ? 3u : 2u)) return abi::kErrInval;
    if (fs.read_only) return abi::kErrPerm;
    if (is("delete")) {
        const int32_t status = usr::may_remove(tree, who, find(words[1], false, at), at);
        if (status < 0) return status;
        if (!tree.is_subvol(at.node)) return abi::kErrInval;
        if (who.uid() != 0 && !fs.dir_is_empty(at.node)) return abi::kErrPerm; // it may hold files of others
        return remove_subvol(fs, at);
    }
    if (!is("subvolume") && !is_snapshot && !is_read_only) return abi::kErrInval;
    Walked from;
    if (words.size() == 3u) {
        const int32_t status = find(words[1], true, from);
        if (status < 0) return status;
        if (!tree.is_subvol(from.node)) return abi::kErrInval;
        if (!who.owns(Tree::owner(from.node))) return abi::kErrPerm;
    }
    const int32_t status = usr::may_create(tree, who, find(words[words.size() - 1u], false, at), at);
    if (status < 0) return status;
    if (!fs.can_change(at.dir)) return abi::kErrPerm;
    if (words.size() == 3u) return fs.create_snapshot(from.node.root, at.dir, at.name, at.len, is_read_only) ? abi::kErrOk : abi::kErrIo;
    const usr::Owner f = who.creates(Tree::owner(at.dir), 0755u, true);
    return fs.create_subvol(at.dir, at.name, at.len, f.mode, f.uid, f.gid) ? abi::kErrOk : abi::kErrIo;
}

// The first line is about the volume, the second one about scrub. Only root gets the paths of the subvolumes.
bool describe(btrfs::BtrfsFs& fs, const btrfs::Scrub& scrub, bool is_root, usr::Vec<char>& out) {
    char line[640];
    size_t n = usr::fmt_buf(line, "btrfs rw=%u gen=%llu sectorsize=%u nodesize=%u chunks=%u total=%llu used=%llu subvol=%llu default=%llu\n", fs.read_only ? 0u : 1u,
                            static_cast<unsigned long long>(fs.generation), fs.sectorsize, fs.nodesize, static_cast<unsigned>(fs.chunks.size()),
                            static_cast<unsigned long long>(fs.total_bytes), static_cast<unsigned long long>(fs.bytes_used),
                            static_cast<unsigned long long>(fs.mounted_subvol), static_cast<unsigned long long>(fs.default_subvol_id()));
    if (!out.append(line, n)) return false;
    const auto num = [](uint64_t v) { return static_cast<unsigned long long>(v); };
    const btrfs::Scrub::Counts& c = scrub.counts;
    n = usr::fmt_buf(line, "scrub state=%s check=%u started=%llu seconds=%llu data_extents=%llu tree_extents=%llu data_bytes=%llu tree_bytes=%llu read=%llu csum=%llu verify=%llu super=%llu "
                     "no_csum=%llu unverified=%llu corrected=%llu correctable=%llu uncorrectable=%llu\n", btrfs::Scrub::name_of(scrub.state), scrub.only_check ? 1u : 0u,
                     num(scrub.started), num((scrub.running() ? fs.now_sec() : scrub.ended) - scrub.started), num(c.data_extents), num(c.tree_extents),
                     num(c.data_bytes), num(c.tree_bytes), num(c.read_errors), num(c.csum_errors), num(c.verify_errors), num(c.super_errors),
                     num(c.no_csum), num(c.unverified), num(c.corrected), num(c.correctable), num(c.uncorrectable));
    if (!out.append(line, n)) return false;
    for (size_t i = 0; is_root && i < fs.subvols.size(); ++i) {
        const btrfs::TreeRoot& t = fs.subvols[i];
        usr::Vec<char> path;
        if (t.objectid == btrfs::kFsTreeObjectId) continue;
        const char* const state = t.refs == 0 ? "deleted" : (t.flags & btrfs::kSubvolReadOnly) != 0 ? "ro" : "rw";
        n = usr::fmt_buf(line, "subvolume %llu gen=%llu %s ", static_cast<unsigned long long>(t.objectid), static_cast<unsigned long long>(t.generation), state);
        if (t.refs != 0) (void)fs.subvol_path(t.objectid, path);
        if (!out.append(line, n) || !out.append(path.data(), path.size()) || !out.push('\n')) return false;
    }
    return true;
}

int32_t file_control(Tree& tree, abi::IoRing& ring, const abi::IpcMsg& msg, abi::FileControl op) {
    using Op = abi::FileControl;
    if (op == Op::kGetLock || op == Op::kSetLock || op == Op::kSymlink) return abi::kErrNotImpl;
    char* const page = map_client_shm(ring, static_cast<uint32_t>(msg.file_offset >> 32), 0, 4096);
    if (!page) return abi::kErrInval;
    const usr::Client who(ring, msg);
    Walked at;
    btrfs::BtrfsInode& n = at.node;
    if (msg.fid != 0) {
        if (!g_fids.open(msg.fid)) return abi::kErrBadFd;
        if (g_fids[msg.fid - 1u].is_ctl) return abi::kErrNotImpl;
        n = g_fids[msg.fid - 1u].inode;
        if (g_fids[msg.fid - 1u].lost || !tree.fs.read_again(n)) return abi::kErrIo;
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
        const auto time = static_cast<uint32_t>(n.mtime_sec);
        a = {Tree::number(n), n.mode & 0xFFFFu, size, static_cast<uint32_t>((n.nbytes + 511u) / 512u), tree.fs.sectorsize,
             n.nlink, f.uid, f.gid, time, time, static_cast<uint32_t>(n.ctime_sec)};
        __builtin_memcpy(page, &a, sizeof(a));
        return abi::kErrOk;
    }
    __builtin_memcpy(&a, page, sizeof(a));
    const int32_t status = !tree.fs.can_change(n) ? static_cast<int32_t>(abi::kErrPerm) : who.change(f, op, a);
    if (status < 0) return status;
    n.uid = f.uid;
    n.gid = f.gid;
    n.mode = (n.mode & ~07777u) | f.mode;
    if (op == Op::kSetTimes) n.mtime_sec = a.mtime, n.mtime_nsec = 0;
    n.ctime_sec = tree.fs.now_sec();
    ++n.sequence;
    if (!tree.fs.write_inode_item(n)) return abi::kErrIo;
    refresh_open_inodes(n);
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
    const char* const at = args.at ? args.at : "/btrfs";
    char dev_path[usr::kDevicePath]{};
    const int32_t dev = args.open(ring, &dev_path);
    if (dev < 0 || !shm_buf) usr::exit(ring, 1);

    static BlkCtx blk{};
    blk.ring = &ring;
    blk.blk_fd = dev;
    blk.blk_shm_id = static_cast<uint32_t>(shm_id);
    blk.blk_shm = shm_buf;
    if (!blk.link.init(ring, dev_path, args.open_flags(), dev)) usr::exit(ring, 1);

    static btrfs::BtrfsFs fs{};
    fs.io = btrfs::BtrfsBlockIo{
        &blk,
        blk_read_phys,
        args.rw ? blk_write_phys : nullptr,
        blk_sync,
        blk_now_sec,
        blk_log,
        is_open,
        blk_random,
    };

    const uint64_t ram = usr::query_system_ram_bytes(ring);
    fs.cache_bytes = static_cast<size_t>(ram / 32u < kMostCache ? ram / 32u : kMostCache);
    if (!fs.probe_and_mount(args.rw, btrfs::BtrfsFs::MountOpts{args.subvol, args.subvolid, args.has_subvolid})) usr::exit(ring, 1);

    const bool ro_mount = fs.read_only || (fs.tree_of(fs.mounted_subvol).flags & btrfs::kSubvolReadOnly) != 0;
    const uint32_t serve_flags = abi::kServePrefix | abi::kServeBatch | abi::kServeFiles |
                                 abi::kServeFsSpace | abi::kServeFileControl | (ro_mount ? abi::kServeReadOnly : 0u);
    auto serve = usr::make_sqe(abi::OpCode::kServe, 0, reinterpret_cast<uintptr_t>(at),
                               static_cast<uint32_t>(usr::cstr_len(at)), serve_flags, 103);
    usr::set_serve_fstype(serve, "btrfs");
    (void)usr::ring_call(ring, serve);

    usr::PmHook pm;
    {
        char pm_name[24]{};
        size_t pn = usr::append_str(pm_name, 0, "05-btrfs-");
        pn = usr::append_uint(pm_name, pn, static_cast<uint64_t>(task_id));
        pm_name[pn] = '\0';
        (void)pm.init(ring, pm_name);
    }

    Tree tree{fs, at};
    abi::IpcMsg msg{};
    bool ending = false, was_aborted = false;
    uint64_t commit_at = 0; // the end of the running transaction, if there is one
    uint64_t drop_at = 0; // no more of removed subvolumes before
    static btrfs::Scrub scrub{fs};
    uint64_t scrub_at = 0; // the last time
    bool is_idle = false; // no request came

    for (;;) {
        if (usr::stop_requested()) {
            if (fs.dirty) (void)fs.commit_transaction();
            usr::exit(ring, 0);
        }

        bool dropping = false;
        if (!fs.read_only && fs.dead_subvol()) {
            const uint64_t start = usr::clock_us(ring);
            while (start >= drop_at && fs.dead_subvol() && usr::clock_us(ring) - start < kDropUs) {
                if (!fs.drop_some(16)) drop_at = start + kCommitUs; // no space until something is removed or committed
            }
            dropping = fs.dead_subvol() && !fs.read_only;
        }

        if (scrub.running()) {
            const uint64_t start = usr::clock_us(ring);
            if (is_idle || start - scrub_at >= kScrubEveryUs) {
                do scrub.step();
                while (scrub.running() && usr::clock_us(ring) - start < kScrubUs);
                scrub_at = usr::clock_us(ring);
            }
        }

        uint32_t wait_ms = 0;
        if (fs.dirty) {
            const uint64_t now = usr::clock_us(ring);
            if (commit_at == 0) commit_at = now + kCommitUs;
            if (now >= commit_at) (void)fs.commit_transaction();
            else wait_ms = static_cast<uint32_t>((commit_at - now) / 1000u) + 1u;
        }
        if (!fs.dirty) commit_at = 0;
        if (dropping) {
            const uint64_t now = usr::clock_us(ring);
            const uint32_t next_ms = now < drop_at ? static_cast<uint32_t>((drop_at - now) / 1000u) + 1u : 1u;
            if (wait_ms == 0 || next_ms < wait_ms) wait_ms = next_ms;
        }
        if (scrub.running()) wait_ms = 1u;
        if (fs.aborted && !was_aborted) reload_open_inodes(fs), was_aborted = true;

        abi::Sqe recv_sq = usr::make_sqe(abi::OpCode::kIpcRecv, abi::kIpcRecvAny, reinterpret_cast<uintptr_t>(&msg), sizeof(msg),
                                         wait_ms ? abi::kIpcRecvTimeout : 0u, 104);
        recv_sq.aux[1] = wait_ms;
        usr::stop_ends_wait(recv_sq);
        const int32_t r = usr::ipc_recv(ring, recv_sq);
        is_idle = r <= 0;
        if (is_idle) continue;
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
            if (op == static_cast<uint32_t>(abi::OpCode::kClose) && use_last_fid &&
                g_fids.open(ch->fid)) {
                close_fid(fs, ch->fid);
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
                    if (slot < 0) {
                        reply_status = abi::kErrNoMem;
                    } else {
                        g_fids[slot] = OpenFid{true, true, (msg.file_offset & abi::kOpenWrite) != 0, false, false, btrfs::BtrfsInode{}};
                        reply_status = slot + 1;
                    }
                } else {
                    const bool want_write = (msg.file_offset & abi::kOpenWrite) != 0;
                    const bool want_create = (msg.file_offset & abi::kOpenCreate) != 0;
                    const bool want_trunc = (msg.file_offset & abi::kOpenTrunc) != 0;
                    btrfs::BtrfsInode unused;
                    if ((want_write || want_create || want_trunc) && fs.read_only) {
                        reply_status = usr::open_read_only(tree, usr::Client(ring, msg), sub, slen, msg.file_offset, unused);
                        if (reply_status == abi::kErrOk) reply_status = abi::kErrPerm;
                    } else {
                        const usr::Client who(ring, msg);
                        const auto flags = static_cast<uint32_t>(msg.file_offset);
                        Walked w;
                        const int32_t found = usr::walk(tree, who, sub, slen, abi::follow_open(flags), w);
                        btrfs::BtrfsInode& ent = w.node;
                        reply_status = usr::may_open(tree, who, found, w, flags);
                        if (reply_status == abi::kErrOk && (found < 0 || want_write || want_trunc) && !fs.can_change(found < 0 ? w.dir : ent)) {
                            reply_status = abi::kErrPerm; // in a read-only snapshot
                        } else if (reply_status == abi::kErrOk && found < 0) {
                            const usr::Owner f = who.creates(Tree::owner(w.dir), abi::creation_mode(flags, 0644u), false);
                            if (!fs.create_entry(w.dir, w.name, w.len, 0100000u | f.mode, f.uid, f.gid, &ent)) reply_status = abi::kErrIo;
                        } else if (reply_status == abi::kErrOk && ent.is_dir && want_write) {
                            reply_status = abi::kErrPerm;
                        } else if (reply_status == abi::kErrOk && !ent.is_dir && want_trunc) {
                            if (!fs.truncate_file(ent, 0)) reply_status = abi::kErrIo;
                            else refresh_open_inodes(ent);
                        }
                        const int32_t slot = reply_status == abi::kErrOk ? g_fids.free_slot() : 0;
                        if (slot < 0) {
                            reply_status = abi::kErrNoMem;
                        } else if (reply_status == abi::kErrOk) {
                            g_fids[slot] = OpenFid{true, false, want_write, false, false, ent};
                            reply_status = slot + 1;
                        }
                    }
                }
            }
        } else if (op == static_cast<uint32_t>(abi::OpCode::kRead)) {
            const uint32_t fid = msg.fid;
            if (fid == usr::kFsSpaceFid) {
                char* dst = msg.shm_id ? map_client_shm(ring, msg.shm_id, msg.shm_offset, msg.len) : nullptr;
                const uint64_t total_blks = fs.total_bytes / fs.sectorsize;
                const uint64_t used_blks = fs.bytes_used / fs.sectorsize;
                const uint64_t free_blks = (total_blks > used_blks) ? (total_blks - used_blks) : 0ULL;
                reply_status = usr::read_fs_space(
                    msg, dst,
                    {.blocks = total_blks, .free_blocks = free_blks,
                     .available_blocks = free_blks, .block_size = fs.sectorsize},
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
                    usr::Vec<char> info;
                    OpenFid& f = g_fids[fid - 1u];
                    reply_status = (f.asks ? fs.read_compression(f.inode, info) && info.push('\n') : describe(fs, scrub, abi::client_root(msg), info))
                        ? static_cast<int32_t>(usr::read_slice(info.data(), info.size(), msg.file_offset, dst + msg.shm_offset, msg.len))
                        : static_cast<int32_t>(abi::kErrNoMem);
                } else if (g_fids[fid - 1u].lost) {
                    reply_status = abi::kErrIo;
                } else if (g_fids[fid - 1u].inode.is_dir) {
                    reply_status = g_fids.read_dir(fid, msg.file_offset, dst + msg.shm_offset, msg.len, [&](usr::DirText& out) {
                        auto add = [&](const char* name, size_t len, bool is_dir) { out.add(name, len, is_dir); };
                        return fs.list_dir(g_fids[fid - 1u].inode, add) ? abi::kErrOk : abi::kErrIo;
                    });
                } else {
                    size_t got = 0;
                    if (!fs.read_file(g_fids[fid - 1u].inode, msg.file_offset,
                                      reinterpret_cast<uint8_t*>(dst + msg.shm_offset),
                                      msg.len, &got)) {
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
                        if (!abi::client_root(msg)) {
                            reply_status = abi::kErrPerm;
                        } else if (in_use) {
                            reply_status = abi::kErrBusy;
                        } else if (!fs.read_only && !fs.commit_transaction()) {
                            reply_status = abi::kErrIo;
                        } else {
                            ending = true;
                            reply_status = static_cast<int32_t>(wlen);
                        }
                    } else {
                        reply_status = run_command(tree, scrub, usr::Client(ring, msg), g_fids[fid - 1u], src, wlen);
                        if (reply_status == abi::kErrOk) reply_status = static_cast<int32_t>(wlen);
                    }
                } else if (g_fids[fid - 1u].lost) {
                    reply_status = abi::kErrIo;
                } else if (!fs.can_change(g_fids[fid - 1u].inode) || !g_fids[fid - 1u].writable || g_fids[fid - 1u].inode.is_dir) {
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
            if (fs.read_only) {
                reply_status = abi::kErrPerm;
            } else if (!g_fids.open(msg.fid) || !g_fids[msg.fid - 1u].writable) {
                reply_status = abi::kErrBadFd;
            } else if (g_fids[msg.fid - 1u].lost) {
                reply_status = abi::kErrIo;
            } else if (g_fids[msg.fid - 1u].is_ctl || g_fids[msg.fid - 1u].inode.is_dir) {
                reply_status = abi::kErrInval;
            } else if (!fs.can_change(g_fids[msg.fid - 1u].inode)) {
                reply_status = abi::kErrPerm;
            } else {
                OpenFid& f = g_fids[msg.fid - 1u];
                if (!fs.truncate_file(f.inode, msg.file_offset)) {
                    reply_status = abi::kErrIo;
                } else {
                    refresh_open_inodes(f.inode);
                    reply_status = abi::kErrOk;
                }
            }
        } else if (op == static_cast<uint32_t>(abi::OpCode::kMkdir)) {
            if (fs.read_only) {
                reply_status = usr::refuse_change<btrfs::BtrfsInode>(tree, ring, msg);
            } else {
                usr::IpcPathView pv(ring, msg);
                if (!pv.ok()) {
                    reply_status = abi::kErrInval;
                } else {
                    const char* sub = pv.data();
                    size_t slen = pv.len();
                    skip_mount(at, sub, slen);
                    const usr::Client who(ring, msg);
                    Walked w;
                    reply_status = usr::may_create(tree, who, usr::walk(tree, who, sub, slen, false, w), w);
                    if (reply_status == abi::kErrOk && !fs.can_change(w.dir)) reply_status = abi::kErrPerm;
                    if (reply_status == abi::kErrOk) {
                        const usr::Owner f = who.creates(Tree::owner(w.dir), abi::creation_mode(static_cast<uint32_t>(msg.file_offset), 0755u), true);
                        if (!fs.create_entry(w.dir, w.name, w.len, 0040000u | f.mode, f.uid, f.gid, nullptr)) reply_status = abi::kErrIo;
                    }
                }
            }
        } else if (op == static_cast<uint32_t>(abi::OpCode::kUnlink)) {
            if (fs.read_only) {
                reply_status = usr::refuse_change<btrfs::BtrfsInode>(tree, ring, msg);
            } else {
                usr::IpcPathView pv(ring, msg);
                if (!pv.ok()) {
                    reply_status = abi::kErrInval;
                } else {
                    const char* sub = pv.data();
                    size_t slen = pv.len();
                    skip_mount(at, sub, slen);
                    const usr::Client who(ring, msg);
                    Walked w;
                    reply_status = usr::may_remove(tree, who, usr::walk(tree, who, sub, slen, false, w), w, msg.file_offset);
                    if (reply_status < 0) {
                        // not there, or not for this client
                    } else if (w.node.is_dir && !fs.dir_is_empty(w.node)) {
                        reply_status = abi::kErrNotEmpty;
                    } else if (!fs.can_change(w.dir)) {
                        reply_status = abi::kErrPerm;
                    } else if (w.node.root != w.dir.root) {
                        reply_status = remove_subvol(fs, w);
                    } else if (!fs.unlink_in(w.dir, w.name, w.len)) {
                        reply_status = abi::kErrIo;
                    } else if (fs.read_again(w.node)) {
                        refresh_open_inodes(w.node); // one link less
                    }
                }
            }
        } else if (op == static_cast<uint32_t>(abi::OpCode::kLink)) {
            const usr::IpcRenamePaths rp(ring, msg);
            if (fs.read_only) {
                reply_status = usr::refuse_change<btrfs::BtrfsInode>(tree, ring, msg);
            } else if (!rp.ok()) {
                reply_status = abi::kErrInval;
            } else {
                const char *src = rp.src(), *dst = rp.dst();
                size_t slen = rp.slen(), dlen = rp.dlen();
                skip_mount(at, src, slen);
                skip_mount(at, dst, dlen);
                const usr::Client who(ring, msg);
                Walked from, to;
                int32_t to_found = 0;
                reply_status = usr::walk_rename(tree, who, src, slen, dst, dlen, from, to, to_found);
                if (reply_status == abi::kErrOk) reply_status = usr::may_create(tree, who, to_found, to);
                if (reply_status == abi::kErrOk) reply_status = make_hard_link(fs, who, from, to);
            }
        } else if (op == static_cast<uint32_t>(abi::OpCode::kRename)) {
            if (fs.read_only) {
                reply_status = usr::refuse_change<btrfs::BtrfsInode>(tree, ring, msg);
            } else {
                usr::IpcRenamePaths rp(ring, msg);
                if (!rp.ok()) {
                    reply_status = abi::kErrInval;
                } else {
                    const char* src = rp.src();
                    size_t slen = rp.slen();
                    const char* dst = rp.dst();
                    size_t dlen = rp.dlen();
                    skip_mount(at, src, slen);
                    skip_mount(at, dst, dlen);
                    const usr::Client who(ring, msg);
                    Walked from, to;
                    int32_t to_found = 0;
                    const int32_t found = usr::walk_rename(tree, who, src, slen, dst, dlen, from, to, to_found);
                    reply_status = usr::may_rename(tree, who, found, from, to_found, to);
                    if (reply_status == abi::kErrOk) {
                        const bool replaces = to_found == abi::kErrOk && !Tree::same(to.node, from.node);
                        if ((from.node.is_dir && fs.is_within(to.dir, from.node)) || (replaces && to.node.is_dir != from.node.is_dir))
                            reply_status = abi::kErrInval;
                        else if (replaces && to.node.is_dir && !fs.dir_is_empty(to.node)) reply_status = abi::kErrNotEmpty;
                        else if (from.dir.root != to.dir.root && from.node.root == from.dir.root) reply_status = abi::kErrXDev;
                        else if (!fs.can_change(from.dir) || !fs.can_change(to.dir)) reply_status = abi::kErrPerm;
                        else if (replaces && to.node.root != to.dir.root) reply_status = remove_subvol(fs, to);
                    }
                    if (reply_status == abi::kErrOk &&
                        !fs.rename_in(from.dir, from.name, from.len, to.dir, to.name, to.len))
                        reply_status = abi::kErrIo;
                    else if (reply_status == abi::kErrOk && to_found == abi::kErrOk && fs.read_again(to.node))
                        refresh_open_inodes(to.node);
                }
            }
        } else if (op == static_cast<uint32_t>(abi::OpCode::kFileControl)) {
            const auto fop = static_cast<abi::FileControl>(static_cast<uint32_t>(msg.file_offset));
            reply_status = fop == abi::FileControl::kSync
                ? fs.commit_transaction() ? abi::kErrOk : abi::kErrIo
                : file_control(tree, ring, msg, fop);
        } else if (op == static_cast<uint32_t>(abi::OpCode::kDropLocks)) {
            // there are none
        } else if (op == static_cast<uint32_t>(abi::OpCode::kClose)) {
            const uint32_t fid = msg.fid;
            close_fid(fs, fid);
            if (use_last_fid && ch) ch->fid = 0;
        } else if (op == static_cast<uint32_t>(abi::OpCode::kStat)) {
            usr::IpcPathView pv(ring, msg);
            btrfs::BtrfsInode ent{};
            bool is_ctl = false;
            bool found = g_fids.open(msg.fid);
            if (found) {
                is_ctl = g_fids[msg.fid - 1u].is_ctl;
                ent = g_fids[msg.fid - 1u].inode;
                if (!is_ctl) (void)fs.read_again(ent);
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
                const uint32_t kind = is_ctl ? 4u : (ent.is_dir ? 2u : (ent.is_symlink ? 3u : 1u));
                const uint64_t size64 = (is_ctl || ent.is_dir) ? 0ULL : ent.size;
                const uint32_t size32 = (size64 > 0xFFFFFFFFULL) ? 0xFFFFFFFFu : static_cast<uint32_t>(size64);
                abi::StatInfo st{};
                st.inode = is_ctl ? 0u : Tree::number(ent);
                st.kind = kind;
                st.size = size32;
                st.blocks = static_cast<uint32_t>((size64 + 511ULL) / 512ULL);
                if (msg.shm_id != 0 && (msg.reserved & abi::kIpcFlagPathShm) == 0) {
                    char* dst = map_client_shm(ring, msg.shm_id, msg.shm_offset, sizeof(st));
                    if (dst) {
                        __builtin_memcpy(dst + msg.shm_offset, &st, sizeof(st));
                    }
                }
                reply_status = static_cast<int32_t>((kind << 28) | (size32 & 0x0FFFFFFFu));
                if (!is_ctl) {
                    reply_sq.aux[0] = abi::kReplyStat;
                    reply_sq.aux[1] = static_cast<uint64_t>(((size32 >> 28) & 0xFu) | abi::kReplyStatMtime);
                    reply_sq.aux[2] = abi::kStatModeValid | (ent.mode & 0xFFFu);
                    reply_sq.offset = ent.mtime_sec;
                    reply_sq.len = ent.mtime_nsec;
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
